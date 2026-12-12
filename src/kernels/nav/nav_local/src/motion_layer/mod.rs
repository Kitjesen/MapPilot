//! Real-time 3D LiDAR dynamic obstacle engine (`MotionLayer`).
//!
//! Preserves 100% behavioral and numerical parity with C++
//! `lingtu::nav::endpoint::MotionLayer`:
//! - Sparse 3x21-bit packed open-addressed voxel maps (`FlatVoxelMap`, `FlatVoxelSet`,
//!   `FreeVoxelMap`) with O(1) generation clear and out-of-21-bit coordinate overflow
//! - Bounded 3D `LocalBitGrid3D` window for O(1) +/-1 hit dilation and ray-free dedup
//! - Multi-frame `Free` / `Occupied` / `Static` / `Cleared` voxel state machine
//! - 5x5x5 bitset-accelerated BFS connected-component clustering
//! - 16-direction support profile rigid-shift verification, track matching, EMA
//!   velocity filtering, direction cosine gating, height-anomaly TTL preservation,
//!   and 2D disk-inflated / coarse-reduced / nearest-hazard ranked snapshots.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::Mutex;

use crate::worker_pool;

mod clusters;
mod maps;
#[cfg(test)]
mod tests;

use maps::*;

pub const DYNAMIC_PREDICTION_HORIZON_S: f64 = 1.0;
pub const MAX_DYNAMIC_PREDICTION_POINTS: usize = 800;

use std::f64::consts::{FRAC_1_SQRT_2, PI};

const PREDICTION_STEP_S: f64 = 0.25;
const MAX_PREDICTED_CLUSTERS: usize = 32;
const MAX_RAY_WINDOW_HALF_XY: i32 = 192;
const MAX_RAY_WINDOW_HALF_Z: i32 = 48;
const MAX_CAND_GRID_XY: i32 = 256;
const MAX_CAND_GRID_Z: i32 = 80;
const SAFE_WINDOW_COORD_LIMIT: i32 = 1_000_000;
const PRUNE_INTERVAL_S: f64 = 0.05;

const SUPPORT_DIRECTIONS: [[f64; 2]; 16] = [
    [1.0, 0.0],
    [0.9238795325112867, 0.3826834323650898],
    [FRAC_1_SQRT_2, FRAC_1_SQRT_2],
    [0.38268343236508984, 0.9238795325112867],
    [0.00000000000000006123233995736766, 1.0],
    [-0.3826834323650897, 0.9238795325112868],
    [-FRAC_1_SQRT_2, FRAC_1_SQRT_2],
    [-0.9238795325112867, 0.3826834323650899],
    [-1.0, 0.00000000000000012246467991473532],
    [-0.9238795325112868, -0.38268343236508967],
    [-FRAC_1_SQRT_2, -FRAC_1_SQRT_2],
    [-0.38268343236509034, -0.9238795325112865],
    [-0.00000000000000018369701987210297, -1.0],
    [0.38268343236509, -0.9238795325112866],
    [FRAC_1_SQRT_2, -FRAC_1_SQRT_2],
    [0.9238795325112865, -0.3826834323650904],
];

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMotionLayerConfig {
    pub voxel_size_m: f64,
    pub decay_s: f64,
    pub inflation_radius_m: f64,
    pub ray_clear_max_range_m: f64,
    pub ray_clearing_interval_s: f64,
    pub max_clearing_rays: usize,
    pub min_hits: i32,
    pub static_min_frames: u32,
    pub free_min_frames: u32,
    pub static_free_min_frames: u32,
    pub dynamic_min_cells: usize,
    pub dynamic_free_min_frames: u32,
    pub dynamic_min_speed_mps: f64,
    pub dynamic_max_speed_mps: f64,
    pub dynamic_max_z_speed_mps: f64,
    pub dynamic_min_dir_cos: f64,
    pub dynamic_min_height_m: f64,
    pub dynamic_max_height_m: f64,
    pub dynamic_confirm_frames: u32,
    pub dynamic_track_ttl_s: f64,
    pub dynamic_match_distance_m: f64,
    pub ray_clearing_enabled: u8,
}

impl Default for LtMotionLayerConfig {
    fn default() -> Self {
        Self {
            voxel_size_m: 0.08,
            decay_s: 0.45,
            inflation_radius_m: 0.12,
            ray_clear_max_range_m: 3.5,
            ray_clearing_interval_s: 0.0,
            max_clearing_rays: 512,
            min_hits: 1,
            static_min_frames: 3,
            free_min_frames: 2,
            static_free_min_frames: 4,
            dynamic_min_cells: 8,
            dynamic_free_min_frames: 3,
            dynamic_min_speed_mps: 0.25,
            dynamic_max_speed_mps: 2.50,
            dynamic_max_z_speed_mps: 0.75,
            dynamic_min_dir_cos: 0.30,
            dynamic_min_height_m: 0.10,
            dynamic_max_height_m: 2.20,
            dynamic_confirm_frames: 4,
            dynamic_track_ttl_s: 0.60,
            dynamic_match_distance_m: 0.50,
            ray_clearing_enabled: 1,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMotionLayerStats {
    pub cells: usize,
    pub unknown_cells: usize,
    pub free_cells: usize,
    pub occupied_cells: usize,
    pub static_cells: usize,
    pub dynamic_cells: usize,
    pub cleared_cells: usize,
    pub obstacle_cells: usize,
    pub raycast_rays: usize,
    pub raycast_voxels: usize,
    pub ray_cleared_cells: usize,
    pub prune_passes: usize,
    pub predicted_points: usize,
    pub prediction_clusters: usize,
    pub prediction_horizon_s: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtSensorOrigin {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub valid: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMotionCellQuery {
    /// 0 = Unknown, 1 = Free, 2 = Occupied, 3 = Static, 4 = Cleared
    pub state: i32,
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub height: f32,
    pub hits: i32,
    pub hit_frames: u32,
    pub free_frames: u32,
    pub last_hit_s: f64,
    pub last_free_s: f64,
}

impl Default for LtMotionCellQuery {
    fn default() -> Self {
        Self {
            state: 0,
            x: 0.0,
            y: 0.0,
            z: 0.0,
            height: 0.0,
            hits: 0,
            hit_frames: 0,
            free_frames: 0,
            last_hit_s: -1.0,
            last_free_s: -1.0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtDynamicCluster {
    pub id: u32,
    pub cells: usize,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub vx: f64,
    pub vy: f64,
    pub vz: f64,
    pub age_s: f64,
    pub confidence: f64,
    pub radius_xy: f64,
    pub min_z: f64,
    pub max_z: f64,
    pub height: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtPredictedVolume {
    pub start: [f64; 3],
    pub end: [f64; 3],
    pub radius: f64,
    pub min_z: f64,
    pub max_z: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
enum CellState {
    #[allow(dead_code)]
    Unknown = 0,
    Free = 1,
    Occupied = 2,
    Static = 3,
    Cleared = 4,
}

#[inline]
fn positive_or(value: f64, fallback: f64) -> f64 {
    if value.is_finite() && value > 0.0 {
        value
    } else {
        fallback
    }
}

#[inline(always)]
fn same_frame(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-9
}

#[inline(always)]
fn fast_floor_i32(x: f64) -> i32 {
    let i = x as i32;
    i.saturating_sub(i32::from(x < (i as f64)))
}

#[allow(dead_code)]
#[inline(always)]
fn fast_round_i64(x: f64) -> i64 {
    if x >= 0.0 {
        (x + 0.5) as i64
    } else {
        (x - 0.5) as i64
    }
}

#[inline]
fn is_obstacle(state: CellState) -> bool {
    matches!(state, CellState::Occupied | CellState::Static)
}

#[inline(always)]
fn make_key_for_inv(x: f32, y: f32, z: f32, inv_voxel_size: f64) -> VoxelKey {
    VoxelKey {
        x: fast_floor_i32((x as f64) * inv_voxel_size),
        y: fast_floor_i32((y as f64) * inv_voxel_size),
        z: fast_floor_i32((z as f64) * inv_voxel_size),
    }
}

// Compact 56-byte Cell so FlatEntry<Cell> (packed: u64 + Cell) is exactly 64 bytes (1 cache line).
#[derive(Clone, Copy)]
struct Cell {
    last_hit_s: f64,
    last_free_s: f64,
    x: f32,
    y: f32,
    z: f32,
    height: f32,
    dynamic_height: f32,
    hits: i32,
    hit_frames: u32,
    free_frames: u32,
    state: CellState,
    had_free_obs: bool,
    strong_free_obs: bool,
    entered_free_on_last_hit: bool,
}

impl Default for Cell {
    fn default() -> Self {
        Self {
            last_hit_s: -1.0,
            last_free_s: -1.0,
            x: 0.0,
            y: 0.0,
            z: 0.0,
            height: 0.0,
            dynamic_height: 0.0,
            hits: 0,
            hit_frames: 0,
            free_frames: 0,
            state: CellState::Free,
            had_free_obs: false,
            strong_free_obs: false,
            entered_free_on_last_hit: false,
        }
    }
}

#[derive(Clone, Copy, Default)]
struct OutputPoint {
    x: f32,
    y: f32,
    z: f32,
    height: f32,
}

#[derive(Clone, Copy, Default)]
struct InflationOffset {
    ix: i32,
    iy: i32,
    dx_m: f64,
    dy_m: f64,
    packed_delta: u64,
    half_r2: f64,
}

#[derive(Clone, Copy)]
struct SupportProfile {
    max_proj: [f64; 16],
    cx: f64,
    cy: f64,
    cz: f64,
}

impl Default for SupportProfile {
    fn default() -> Self {
        Self {
            max_proj: [f64::NEG_INFINITY; 16],
            cx: 0.0,
            cy: 0.0,
            cz: 0.0,
        }
    }
}

const CP_TRACK_HIST: usize = 6;
const CP_WINDOW: usize = 48;
const DEFAULT_CONFORMAL_MAX_PAD_M: f64 = 0.24;

#[derive(Clone, Default)]
struct ClusterTrack {
    id: u32,
    x: f64,
    y: f64,
    z: f64,
    vx: f64,
    vy: f64,
    vz: f64,
    last_seen_s: f64,
    age_s: f64,
    observations: u32,
    moving_frames: u32,
    free_evidence_frames: u32,
    free_hist_cells: [usize; 3],
    free_hist_strong: [usize; 3],
    free_hist_total: [usize; 3],
    free_hist_len: u8,
    confirmed: bool,
    confidence: f64,
    cells: usize,
    radius_xy: f64,
    height: f32,
    min_z: f64,
    max_z: f64,
    support_history: VecDeque<SupportProfile>,
    /// Fixed-size ring of recent `(stamp_s, x, y, vx, vy)` observations for online
    /// multi-step conformal prediction residuals (arXiv:2601.02948).
    pred_hist: [(f64, f64, f64, f64, f64); CP_TRACK_HIST],
    pred_hist_len: u8,
    pred_hist_head: u8,
    conformal_pad_m: f64,
}

#[derive(Clone, Copy)]
struct RankedPoint {
    pt: OutputPoint,
    distance_squared: f64,
}

#[derive(Clone, Copy)]
struct CandidateNode {
    key: VoxelKey,
    x: f32,
    y: f32,
    z: f32,
    dynamic_height: f32,
    next_in_col: u32,
    strong_free: bool,
    entered_free_this_frame: bool,
    visited: bool,
    in_grid: bool,
}

pub fn filter_predicted_cloud(
    predicted_xyzh: &[f32],
    max_prediction_points: usize,
    out: &mut [f32],
) -> usize {
    let prediction_points = max_prediction_points
        .min(predicted_xyzh.len() / 4)
        .min(out.len() / 4);
    let mut appended = 0usize;
    for index in 0..prediction_points {
        let base = index * 4;
        let x = predicted_xyzh[base];
        let y = predicted_xyzh[base + 1];
        let z = predicted_xyzh[base + 2];
        let h = predicted_xyzh[base + 3];
        if !x.is_finite() || !y.is_finite() || !z.is_finite() || !h.is_finite() {
            continue;
        }
        let dst = appended * 4;
        out[dst] = x;
        out[dst + 1] = y;
        out[dst + 2] = z;
        out[dst + 3] = h;
        appended += 1;
    }
    appended
}

#[derive(Clone, Copy)]
struct IngestAgg {
    packed: u64,
    x: f32,
    y: f32,
    z: f32,
    height: f32,
    dyn_h: f32,
    hits: u32,
}

#[derive(Clone, Copy)]
struct IngestOverflow {
    key: VoxelKey,
    x: f32,
    y: f32,
    z: f32,
    height: f32,
    dyn_h: f32,
}

#[derive(Clone)]
struct ScatterLane {
    buckets: [Vec<IngestAgg>; HIT_SHARDS],
    overflow: Vec<IngestOverflow>,
}

impl Default for ScatterLane {
    fn default() -> Self {
        Self {
            buckets: std::array::from_fn(|_| Vec::new()),
            overflow: Vec::new(),
        }
    }
}

impl ScatterLane {
    fn clear(&mut self) {
        for b in &mut self.buckets {
            b.clear();
        }
        self.overflow.clear();
    }
}

#[derive(Clone)]
pub struct MotionLayer {
    config: LtMotionLayerConfig,
    inv_voxel_size: f64,
    inflation_steps: i32,
    inflation_offsets: Vec<InflationOffset>,
    hit_cells: ShardedVoxelMap<Cell>,
    free_cells: FreeVoxelMap,
    output_cells_scratch: FlatVoxelMap<OutputPoint>,
    reduced_cells_scratch: FlatVoxelMap<OutputPoint>,
    out_grid_scratch: DenseIndexGrid3D,
    out_pts_scratch: Vec<OutputPoint>,
    red_grid_scratch: DenseIndexGrid3D,
    red_pts_scratch: Vec<OutputPoint>,
    ranked_scratch: Vec<RankedPoint>,
    stats: LtMotionLayerStats,
    last_ray_clearing_s: f64,
    last_prune_s: f64,
    current_stamp_s: f64,
    current_stamp_repeated: bool,
    current_hit_packed: Vec<u64>,
    current_hit_indices: Vec<u32>,
    hit_entries_compacted: bool,
    current_hit_overflow: Vec<VoxelKey>,
    ray_scratch: Vec<[f64; 4]>,
    hit_dilated_grid: LocalBitGrid3D,
    hit_raw_words: Vec<u64>,
    hit_tmp_plane: Vec<u64>,
    free_seen_grid: LocalBitGrid3D,
    free_seen_lanes: Vec<Vec<u64>>,
    ingest_lanes: Vec<ScatterLane>,
    free_keys_scratch: Vec<VoxelKey>,
    current_dynamic_keys: FlatVoxelSet,
    candidate_nodes_scratch: Vec<CandidateNode>,
    candidate_index_scratch: FlatVoxelMap<u32>,
    candidate_grid: LocalBitGrid3D,
    col_z_mask: Vec<u64>,
    col_head: Vec<u32>,
    col_touched: Vec<u32>,
    seg_queue_scratch: Vec<(u16, u16, u64)>,
    cluster_queue_scratch: Vec<u32>,
    cluster_members_scratch: Vec<u32>,
    cluster_tracks: Vec<ClusterTrack>,
    last_dynamic_clusters: Vec<LtDynamicCluster>,
    last_observed_clusters: Vec<LtDynamicCluster>,
    last_cluster_update_s: f64,
    next_cluster_id: u32,
    scan_frame_count: usize,
    sensor_min_elev_rad: f64,
    sensor_max_elev_rad: f64,
    observed_min_elev_rad: f64,
    observed_max_elev_rad: f64,
    last_sensor_origin: LtSensorOrigin,
    pub last_points_scratch: Vec<f32>,
    pub last_clusters_scratch: Vec<LtDynamicCluster>,
    last_observed_scratch: Vec<LtDynamicCluster>,
    pub last_volumes_scratch: Vec<LtPredictedVolume>,
    /// Rolling online conformal prediction nonconformity score window (zero heap alloc).
    cp_scores: [f64; CP_WINDOW],
    cp_len: usize,
    cp_head: usize,
    cp_quantile_m: f64,
    cp_max_pad_m: f64,
    last_cp_score_s: f64,
}

impl MotionLayer {
    pub fn new(config: LtMotionLayerConfig) -> Self {
        let mut layer = Self {
            config: LtMotionLayerConfig::default(),
            inv_voxel_size: 1.0 / 0.08,
            inflation_steps: 0,
            inflation_offsets: Vec::new(),
            hit_cells: ShardedVoxelMap::default(),
            free_cells: FreeVoxelMap::default(),
            output_cells_scratch: FlatVoxelMap::default(),
            reduced_cells_scratch: FlatVoxelMap::default(),
            out_grid_scratch: DenseIndexGrid3D::default(),
            out_pts_scratch: Vec::new(),
            red_grid_scratch: DenseIndexGrid3D::default(),
            red_pts_scratch: Vec::new(),
            ranked_scratch: Vec::new(),
            stats: LtMotionLayerStats::default(),
            last_ray_clearing_s: -1.0,
            last_prune_s: -1.0,
            current_stamp_s: -1.0,
            current_stamp_repeated: false,
            current_hit_packed: Vec::new(),
            current_hit_indices: Vec::new(),
            hit_entries_compacted: false,
            current_hit_overflow: Vec::new(),
            ray_scratch: Vec::new(),
            hit_dilated_grid: LocalBitGrid3D::default(),
            hit_raw_words: Vec::new(),
            hit_tmp_plane: Vec::new(),
            free_seen_grid: LocalBitGrid3D::default(),
            free_seen_lanes: Vec::new(),
            ingest_lanes: Vec::new(),
            free_keys_scratch: Vec::new(),
            current_dynamic_keys: FlatVoxelSet::default(),
            candidate_nodes_scratch: Vec::new(),
            candidate_index_scratch: FlatVoxelMap::default(),
            candidate_grid: LocalBitGrid3D::default(),
            col_z_mask: Vec::new(),
            col_head: Vec::new(),
            col_touched: Vec::new(),
            seg_queue_scratch: Vec::new(),
            cluster_queue_scratch: Vec::new(),
            cluster_members_scratch: Vec::new(),
            cluster_tracks: Vec::new(),
            last_dynamic_clusters: Vec::new(),
            last_observed_clusters: Vec::new(),
            last_cluster_update_s: -1.0,
            next_cluster_id: 1,
            scan_frame_count: 0,
            sensor_min_elev_rad: -7.0 * PI / 180.0,
            sensor_max_elev_rad: 52.0 * PI / 180.0,
            observed_min_elev_rad: f64::INFINITY,
            observed_max_elev_rad: f64::NEG_INFINITY,
            last_sensor_origin: LtSensorOrigin::default(),
            last_points_scratch: Vec::new(),
            last_clusters_scratch: Vec::new(),
            last_observed_scratch: Vec::new(),
            last_volumes_scratch: Vec::new(),
            cp_scores: [0.0; CP_WINDOW],
            cp_len: 0,
            cp_head: 0,
            cp_quantile_m: 0.0,
            cp_max_pad_m: DEFAULT_CONFORMAL_MAX_PAD_M,
            last_cp_score_s: -1.0,
        };
        layer.configure(config);
        layer
    }

    pub fn configure(&mut self, mut config: LtMotionLayerConfig) {
        config.voxel_size_m = positive_or(config.voxel_size_m, 0.08);
        config.decay_s = config.decay_s.max(0.0);
        config.inflation_radius_m = config.inflation_radius_m.max(0.0);
        config.ray_clear_max_range_m = config.ray_clear_max_range_m.max(0.0);
        config.ray_clearing_interval_s = config.ray_clearing_interval_s.max(0.0);
        config.max_clearing_rays = config.max_clearing_rays.max(1);
        config.min_hits = config.min_hits.max(1);
        config.static_min_frames = config.static_min_frames.max(1);
        config.free_min_frames = config.free_min_frames.max(1);
        config.static_free_min_frames = config.static_free_min_frames.max(config.free_min_frames);
        config.dynamic_min_cells = config.dynamic_min_cells.max(1);
        config.dynamic_free_min_frames = config.dynamic_free_min_frames.max(1);
        config.dynamic_min_speed_mps = config.dynamic_min_speed_mps.max(0.0);
        config.dynamic_max_speed_mps = config
            .dynamic_max_speed_mps
            .max(config.dynamic_min_speed_mps);
        config.dynamic_max_z_speed_mps = config.dynamic_max_z_speed_mps.max(0.0);
        config.dynamic_min_dir_cos = config.dynamic_min_dir_cos.clamp(-1.0, 1.0);
        config.dynamic_min_height_m = config.dynamic_min_height_m.max(0.0);
        config.dynamic_max_height_m = config.dynamic_max_height_m.max(config.dynamic_min_height_m);
        config.dynamic_confirm_frames = config.dynamic_confirm_frames.max(2);
        config.dynamic_track_ttl_s = config.dynamic_track_ttl_s.max(0.0);
        config.dynamic_match_distance_m = positive_or(config.dynamic_match_distance_m, 0.75);
        self.inv_voxel_size = 1.0 / config.voxel_size_m;
        self.config = config;

        self.inflation_offsets.clear();
        self.inflation_steps =
            (self.config.inflation_radius_m / self.config.voxel_size_m).ceil() as i32;
        if self.inflation_steps > 0 {
            for ix in -self.inflation_steps..=self.inflation_steps {
                for iy in -self.inflation_steps..=self.inflation_steps {
                    let dx_m = (ix as f64) * self.config.voxel_size_m;
                    let dy_m = (iy as f64) * self.config.voxel_size_m;
                    if dx_m.hypot(dy_m) <= self.config.inflation_radius_m + 1e-9 {
                        let packed_delta = (((ix as i64) << 42) as u64)
                            .wrapping_add(((iy as i64) << 21) as u64);
                        self.inflation_offsets.push(InflationOffset {
                            ix,
                            iy,
                            dx_m,
                            dy_m,
                            packed_delta,
                            half_r2: 0.5 * (dx_m * dx_m + dy_m * dy_m),
                        });
                    }
                }
            }
        }
        self.refresh_stats();
    }

    #[inline(always)]
    fn make_key(&self, x: f32, y: f32, z: f32) -> VoxelKey {
        make_key_for_inv(x, y, z, self.inv_voxel_size)
    }

    #[inline]
    fn is_stale(&self, cell: &Cell, now_s: f64) -> bool {
        if self.config.decay_s <= 0.0 {
            return false;
        }
        let age_source = if matches!(cell.state, CellState::Free | CellState::Cleared) {
            cell.last_free_s
        } else {
            cell.last_hit_s
        };
        age_source >= 0.0 && now_s - age_source > self.config.decay_s
    }

    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn apply_hit_to_cell(
        cell: &mut Cell,
        prior_free: Option<FreeCell>,
        x: f32,
        y: f32,
        z: f32,
        height: f32,
        dyn_h: f32,
        hit_count: i32,
        stamp_s: f64,
        static_min_frames: u32,
        decay_s: f64,
    ) -> bool {
        if let Some(prior) = prior_free {
            cell.last_free_s = prior.last_free_s;
            cell.free_frames = prior.free_frames;
            // Fresh void (<= decay_s) keeps 1-frame voxel recall; long-lived void (> decay_s)
            // requires >=2 clearing frames. Track multi-frame strong void separately so cluster
            // confirmation rejects stray single-ray foliage/wall noise without shrinking objects.
            let fresh_void = decay_s <= 0.0
                || prior.last_free_s < 0.0
                || (stamp_s - prior.last_free_s) <= decay_s;
            cell.had_free_obs = prior.free_frames >= if fresh_void { 1 } else { 2 };
            cell.strong_free_obs = prior.free_frames >= 2;
            cell.state = CellState::Free;
        }
        let new_hit_frame = !same_frame(cell.last_hit_s, stamp_s);
        if new_hit_frame {
            cell.entered_free_on_last_hit = cell.had_free_obs && !is_obstacle(cell.state);
        }
        if cell.hits <= 0
            || height > cell.height
            || cell.state == CellState::Free
            || cell.state == CellState::Cleared
        {
            cell.x = x;
            cell.y = y;
            cell.z = z;
            cell.height = height;
        }
        cell.last_hit_s = stamp_s;
        cell.dynamic_height = dyn_h;
        cell.hits = cell.hits.saturating_add(hit_count).min(1_000_000);
        if new_hit_frame {
            cell.hit_frames = (cell.hit_frames + 1).min(1_000_000);
        }
        cell.free_frames = 0;
        cell.state = if cell.hit_frames >= static_min_frames {
            CellState::Static
        } else {
            CellState::Occupied
        };
        new_hit_frame
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    fn mark_hit_packed(
        &mut self,
        key: VoxelKey,
        packed: u64,
        x: f32,
        y: f32,
        z: f32,
        height: f32,
        dyn_h: f32,
        hit_count: i32,
        stamp_s: f64,
    ) -> (usize, usize) {
        let sh = shard_for_packed(packed);
        let (entry_idx, inserted) = self.hit_cells.shards[sh]
            .map
            .emplace_packed_index_with(packed, Cell::default);
        let prior = if inserted {
            self.free_cells.take_if_present(key)
        } else {
            None
        };
        let cell = &mut self.hit_cells.shards[sh].map.entries[entry_idx].value;
        if Self::apply_hit_to_cell(
            cell,
            prior,
            x,
            y,
            z,
            height,
            dyn_h,
            hit_count,
            stamp_s,
            self.config.static_min_frames,
            self.config.decay_s,
        ) {
            self.current_hit_packed.push(packed);
        }
        (sh, entry_idx)
    }

    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    fn mark_hit_overflow(
        &mut self,
        key: VoxelKey,
        x: f32,
        y: f32,
        z: f32,
        height: f32,
        dyn_h: f32,
        stamp_s: f64,
    ) {
        let (cell, inserted) = self.hit_cells.emplace_overflow(key, Cell::default());
        let prior = if inserted {
            self.free_cells.take_if_present(key)
        } else {
            None
        };
        if Self::apply_hit_to_cell(
            cell,
            prior,
            x,
            y,
            z,
            height,
            dyn_h,
            1,
            stamp_s,
            self.config.static_min_frames,
            self.config.decay_s,
        ) {
            self.current_hit_overflow.push(key);
        }
    }

    fn mark_free(&mut self, key: VoxelKey, stamp_s: f64) {
        let Some(cell) = self.hit_cells.find_mut(key) else {
            self.free_cells.mark_free(key, stamp_s);
            return;
        };
        if Self::apply_free_to_hit_cell(&self.config, cell, stamp_s) {
            self.stats.ray_cleared_cells += 1;
        }
    }

    #[inline]
    fn apply_free_to_hit_cell(
        config: &LtMotionLayerConfig,
        cell: &mut Cell,
        stamp_s: f64,
    ) -> bool {
        let had_obstacle = is_obstacle(cell.state);
        if cell.hits <= 0 {
            if !same_frame(cell.last_free_s, stamp_s) {
                cell.free_frames = (cell.free_frames + 1).min(1_000_000);
                cell.had_free_obs = true;
                if cell.free_frames >= 2 {
                    cell.strong_free_obs = true;
                }
            }
            cell.last_free_s = stamp_s;
            cell.state = CellState::Free;
            return false;
        }
        if same_frame(cell.last_hit_s, stamp_s) {
            return false;
        }
        if !same_frame(cell.last_free_s, stamp_s) {
            cell.free_frames = (cell.free_frames + 1).min(1_000_000);
        }
        cell.last_free_s = stamp_s;
        let required_free = if cell.state == CellState::Static {
            config.static_free_min_frames
        } else {
            config.free_min_frames
        };
        if cell.free_frames >= required_free && cell.last_free_s >= cell.last_hit_s {
            cell.state = CellState::Cleared;
            cell.had_free_obs = true;
            if cell.free_frames >= 2 {
                cell.strong_free_obs = true;
            }
            return had_obstacle;
        } else if !had_obstacle {
            cell.had_free_obs = true;
            if cell.free_frames >= 2 {
                cell.strong_free_obs = true;
            }
        }
        false
    }

    fn has_neighbor_hit(&self, key: VoxelKey) -> bool {
        let stamp_s = self.current_stamp_s;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if self
                        .hit_cells
                        .find(VoxelKey {
                            x: key.x + dx,
                            y: key.y + dy,
                            z: key.z + dz,
                        })
                        .is_some_and(|c| same_frame(c.last_hit_s, stamp_s))
                    {
                        return true;
                    }
                }
            }
        }
        false
    }

    pub fn update(&mut self, xyzh: &[f32], stamp_s: f64) {
        let count = xyzh.len() / 4;
        self.current_stamp_repeated = same_frame(self.current_stamp_s, stamp_s);
        self.current_hit_packed.clear();
        self.current_hit_indices.clear();
        self.hit_entries_compacted = false;
        self.current_hit_overflow.clear();
        self.current_dynamic_keys.clear();
        self.current_stamp_s = stamp_s;
        self.ingest_hits(xyzh, count, None, stamp_s);
        self.prune(stamp_s);
    }

    fn ingest_hits(
        &mut self,
        xyzh: &[f32],
        count: usize,
        dynamic_heights: Option<&[f32]>,
        stamp_s: f64,
    ) {
        let inv_voxel = self.inv_voxel_size;
        let threads = worker_pool::worker_threads();
        // Two-stage parallel sharded ingest for dense scans:
        // 1) Parallel chunk scatter with 512-slot L1 coalescing into 16 shard buckets.
        // 2) Parallel L2-resident upsert across all 16 `hit_cells` shards (zero locks).
        if count >= 4096 && threads > 1 {
            let n_lanes = threads.min(count / 2048).max(2);
            let mut lanes = std::mem::take(&mut self.ingest_lanes);
            if lanes.len() < n_lanes {
                lanes.resize_with(n_lanes, ScatterLane::default);
            }
            worker_pool::parallel_for_lanes(&mut lanes[..n_lanes], |lane_idx, total, lane| {
                lane.clear();
                let chunk = count.div_ceil(total);
                let start = (lane_idx * chunk).min(count);
                let end = (start + chunk).min(count);
                const L1_SIZE: usize = 2048;
                const L1_MASK: usize = L1_SIZE - 1;
                let mut cache_keys = [u64::MAX; L1_SIZE];
                let mut cache_sh = [0u8; L1_SIZE];
                let mut cache_idx = [0u32; L1_SIZE];
                let mut prev_packed = u64::MAX;
                let mut prev_sh = 0usize;
                let mut prev_idx = 0usize;
                for i in start..end {
                    let base = i * 4;
                    let x = xyzh[base];
                    let y = xyzh[base + 1];
                    let z = xyzh[base + 2];
                    let height = xyzh[base + 3];
                    if !x.is_finite() || !y.is_finite() || !z.is_finite() || !height.is_finite() {
                        continue;
                    }
                    let key = make_key_for_inv(x, y, z, inv_voxel);
                    let dyn_h = dynamic_heights
                        .and_then(|dh| dh.get(i).copied())
                        .unwrap_or(height);
                    if can_pack_key(key) {
                        let packed = pack_key(key);
                        if packed == prev_packed {
                            let e = &mut lane.buckets[prev_sh][prev_idx];
                            if height > e.height {
                                e.x = x;
                                e.y = y;
                                e.z = z;
                                e.height = height;
                            }
                            e.dyn_h = dyn_h;
                            e.hits = e.hits.saturating_add(1).min(1_000_000);
                            continue;
                        }
                        let slot =
                            ((packed ^ (packed >> 19) ^ (packed >> 38)) as usize) & L1_MASK;
                        if cache_keys[slot] == packed {
                            let sh = cache_sh[slot] as usize;
                            let idx = cache_idx[slot] as usize;
                            let e = &mut lane.buckets[sh][idx];
                            if height > e.height {
                                e.x = x;
                                e.y = y;
                                e.z = z;
                                e.height = height;
                            }
                            e.dyn_h = dyn_h;
                            e.hits = e.hits.saturating_add(1).min(1_000_000);
                            prev_packed = packed;
                            prev_sh = sh;
                            prev_idx = idx;
                            continue;
                        }
                        let sh = shard_for_packed(packed);
                        let b = &mut lane.buckets[sh];
                        let idx = b.len();
                        b.push(IngestAgg {
                            packed,
                            x,
                            y,
                            z,
                            height,
                            dyn_h,
                            hits: 1,
                        });
                        cache_keys[slot] = packed;
                        cache_sh[slot] = sh as u8;
                        cache_idx[slot] = idx as u32;
                        prev_packed = packed;
                        prev_sh = sh;
                        prev_idx = idx;
                    } else {
                        lane.overflow.push(IngestOverflow {
                            key,
                            x,
                            y,
                            z,
                            height,
                            dyn_h,
                        });
                    }
                }
            });

            let static_min_frames = self.config.static_min_frames;
            let decay_s = self.config.decay_s;
            let lanes_ro = &lanes[..n_lanes];
            worker_pool::parallel_for_lanes(&mut self.hit_cells.shards, |sh, _, shard| {
                shard.new_cells.clear();
                shard.cur_hits.clear();
                let mut total_in = 0usize;
                for lane in lanes_ro {
                    total_in += lane.buckets[sh].len();
                }
                if total_in == 0 {
                    return;
                }
                let est_new = (total_in / 2).min(512);
                if shard.map.slots.is_empty()
                    || (shard.map.entries.len() + est_new) * 10 >= shard.map.slots.len() * 6
                {
                    shard.map.reserve(shard.map.entries.len() + est_new);
                }
                for lane in lanes_ro {
                    for agg in &lane.buckets[sh] {
                        let (entry_idx, inserted) = shard
                            .map
                            .emplace_packed_index_with(agg.packed, Cell::default);
                        let cell = &mut shard.map.entries[entry_idx].value;
                        let new_frame = Self::apply_hit_to_cell(
                            cell,
                            None,
                            agg.x,
                            agg.y,
                            agg.z,
                            agg.height,
                            agg.dyn_h,
                            agg.hits as i32,
                            stamp_s,
                            static_min_frames,
                            decay_s,
                        );
                        if inserted {
                            shard.new_cells.push((entry_idx, agg.packed));
                        }
                        if new_frame {
                            shard.cur_hits.push(agg.packed);
                        }
                    }
                }
            });

            // Apply prior free-space evidence strictly on brand-new cells (~10% of hits).
            for shard in &mut self.hit_cells.shards {
                for &(entry_idx, packed) in &shard.new_cells {
                    if let Some(prior) = self.free_cells.take_if_present(unpack_key(packed)) {
                        let cell = &mut shard.map.entries[entry_idx].value;
                        cell.last_free_s = prior.last_free_s;
                        let fresh_void = decay_s <= 0.0
                            || prior.last_free_s < 0.0
                            || (stamp_s - prior.last_free_s) <= decay_s;
                        cell.had_free_obs = prior.free_frames >= if fresh_void { 1 } else { 2 };
                        cell.strong_free_obs = prior.free_frames >= 2;
                        cell.entered_free_on_last_hit = cell.had_free_obs;
                    }
                }
                self.current_hit_packed.extend_from_slice(&shard.cur_hits);
            }
            for lane in &lanes[..n_lanes] {
                for ov in &lane.overflow {
                    self.mark_hit_overflow(
                        ov.key, ov.x, ov.y, ov.z, ov.height, ov.dyn_h, stamp_s,
                    );
                }
            }
            self.ingest_lanes = lanes;
            return;
        }

        // Small-cloud direct sequential path (L1-hot direct-mapped cache + 1-register run-length).
        const CACHE_SIZE: usize = 2048;
        const CACHE_MASK: usize = CACHE_SIZE - 1;
        let mut cache_keys = [u64::MAX; CACHE_SIZE];
        let mut cache_sh = [0u8; CACHE_SIZE];
        let mut cache_idx = [0u32; CACHE_SIZE];
        let mut prev_packed = u64::MAX;
        let mut prev_sh = 0usize;
        let mut prev_idx = 0usize;
        for i in 0..count {
            let base = i * 4;
            let x = xyzh[base];
            let y = xyzh[base + 1];
            let z = xyzh[base + 2];
            let height = xyzh[base + 3];
            if !x.is_finite() || !y.is_finite() || !z.is_finite() || !height.is_finite() {
                continue;
            }
            let key = make_key_for_inv(x, y, z, inv_voxel);
            let dyn_h = dynamic_heights
                .and_then(|dh| dh.get(i).copied())
                .unwrap_or(height);
            if can_pack_key(key) {
                let packed = pack_key(key);
                if packed == prev_packed {
                    let cell = &mut self.hit_cells.shards[prev_sh].map.entries[prev_idx].value;
                    if height > cell.height {
                        cell.x = x;
                        cell.y = y;
                        cell.z = z;
                        cell.height = height;
                    }
                    cell.dynamic_height = dyn_h;
                    cell.hits = (cell.hits + 1).min(1_000_000);
                    continue;
                }
                let slot = ((packed ^ (packed >> 19) ^ (packed >> 38)) as usize) & CACHE_MASK;
                if cache_keys[slot] == packed {
                    let sh = cache_sh[slot] as usize;
                    let eidx = cache_idx[slot] as usize;
                    let cell = &mut self.hit_cells.shards[sh].map.entries[eidx].value;
                    if height > cell.height {
                        cell.x = x;
                        cell.y = y;
                        cell.z = z;
                        cell.height = height;
                    }
                    cell.dynamic_height = dyn_h;
                    cell.hits = (cell.hits + 1).min(1_000_000);
                    prev_packed = packed;
                    prev_sh = sh;
                    prev_idx = eidx;
                    continue;
                }
                let (sh, entry_idx) =
                    self.mark_hit_packed(key, packed, x, y, z, height, dyn_h, 1, stamp_s);
                cache_keys[slot] = packed;
                cache_sh[slot] = sh as u8;
                cache_idx[slot] = entry_idx as u32;
                prev_packed = packed;
                prev_sh = sh;
                prev_idx = entry_idx;
            } else {
                self.mark_hit_overflow(key, x, y, z, height, dyn_h, stamp_s);
            }
        }
    }

    pub fn update_from_scan(
        &mut self,
        origin: LtSensorOrigin,
        xyzh: &[f32],
        stamp_s: f64,
        dynamic_heights: Option<&[f32]>,
    ) {
        if origin.valid != 0 && origin.x.is_finite() && origin.y.is_finite() && origin.z.is_finite()
        {
            self.last_sensor_origin = origin;
        }
        let count = xyzh.len() / 4;
        self.current_stamp_repeated = same_frame(self.current_stamp_s, stamp_s);
        self.current_hit_packed.clear();
        self.current_hit_indices.clear();
        self.hit_entries_compacted = false;
        self.current_hit_overflow.clear();
        self.current_dynamic_keys.clear();
        self.current_stamp_s = stamp_s;
        if count == 0 {
            self.prune(stamp_s);
            return;
        }

        self.ingest_hits(xyzh, count, dynamic_heights, stamp_s);

        let ray_stride = if count > self.config.max_clearing_rays {
            ((count as f64) / (self.config.max_clearing_rays as f64)).ceil() as usize
        } else {
            1
        };
        let run_clearing = self.config.ray_clearing_enabled != 0
            && origin.valid != 0
            && (self.last_ray_clearing_s < 0.0
                || stamp_s - self.last_ray_clearing_s + 1e-6 >= self.config.ray_clearing_interval_s);

        if run_clearing {
            self.free_keys_scratch.clear();
            self.ray_scratch.clear();
            let voxel_size = self.config.voxel_size_m;
            let inv_voxel = self.inv_voxel_size;
            let max_range = self.config.ray_clear_max_range_m;
            let step = (voxel_size * 0.75).max(0.04);

            let mut use_window = max_range > 0.0
                && origin.x.is_finite()
                && origin.y.is_finite()
                && origin.z.is_finite();
            let mut origin_key = VoxelKey::default();
            if use_window {
                origin_key = self.make_key(origin.x as f32, origin.y as f32, origin.z as f32);
                if origin_key.x.abs() > SAFE_WINDOW_COORD_LIMIT
                    || origin_key.y.abs() > SAFE_WINDOW_COORD_LIMIT
                    || origin_key.z.abs() > SAFE_WINDOW_COORD_LIMIT
                {
                    use_window = false;
                }
            }

            let cap_xy = ((max_range * inv_voxel).ceil() + 2.0)
                .min(MAX_RAY_WINDOW_HALF_XY as f64) as i32;
            let cap_z = cap_xy.min(MAX_RAY_WINDOW_HALF_Z);
            let min_allowed_x = origin_key.x - cap_xy;
            let max_allowed_x = origin_key.x + cap_xy;
            let min_allowed_y = origin_key.y - cap_xy;
            let max_allowed_y = origin_key.y + cap_xy;
            let min_allowed_z = origin_key.z - cap_z;
            let max_allowed_z = origin_key.z + cap_z;
            let mut min_rx = origin_key.x;
            let mut max_rx = origin_key.x;
            let mut min_ry = origin_key.y;
            let mut max_ry = origin_key.y;
            let mut min_rz = origin_key.z;
            let mut max_rz = origin_key.z;

            // Single scan over clearing rays: rotate start phase across frames when strided so
            // dense 64-beam clouds sweep all azimuth/elevation beams across the 3D free-space ring.
            self.scan_frame_count = self.scan_frame_count.wrapping_add(1);
            let mut min_uz = f64::INFINITY;
            let mut max_uz = f64::NEG_INFINITY;
            let mut i = if ray_stride > 1 {
                self.scan_frame_count % ray_stride
            } else {
                0
            };
            while i < count {
                let base = i * 4;
                let ex = xyzh[base];
                let ey = xyzh[base + 1];
                let ez = xyzh[base + 2];
                let eh = xyzh[base + 3];
                i += ray_stride;
                if !ex.is_finite() || !ey.is_finite() || !ez.is_finite() || !eh.is_finite() {
                    continue;
                }
                self.stats.raycast_rays += 1;
                if max_range <= 0.0 {
                    continue;
                }
                let dx = (ex as f64) - origin.x;
                let dy = (ey as f64) - origin.y;
                let dz = (ez as f64) - origin.z;
                let range = (dx * dx + dy * dy + dz * dz).sqrt();
                if !range.is_finite() || range <= voxel_size {
                    continue;
                }
                let inv_range = 1.0 / range;
                let ux = dx * inv_range;
                let uy = dy * inv_range;
                let uz = dz * inv_range;
                // Track monotonic uz bounds in the hot loop; defer asin() to 2 calls after.
                if uz < min_uz {
                    min_uz = uz;
                }
                if uz > max_uz {
                    max_uz = uz;
                }
                // Back off shallow descending ground/sidewalk rays so they stop ~1.5 voxels
                // vertically above the ground plane instead of clearing inter-ring road gaps.
                let backoff = if (eh as f64) < 0.60 && dz < -0.50 && uz < -0.04 && range > 3.0 {
                    (1.5 * voxel_size / (-uz))
                        .min(0.35 * range)
                        .min(2.5)
                        .max(voxel_size)
                } else {
                    voxel_size
                };
                let clear_range = max_range.min(range - backoff);
                if clear_range <= 0.0 {
                    continue;
                }
                if use_window {
                    let fk_x = fast_floor_i32((origin.x + ux * clear_range) * inv_voxel);
                    let fk_y = fast_floor_i32((origin.y + uy * clear_range) * inv_voxel);
                    let fk_z = fast_floor_i32((origin.z + uz * clear_range) * inv_voxel);
                    min_rx = min_rx.min(fk_x.clamp(min_allowed_x, max_allowed_x));
                    max_rx = max_rx.max(fk_x.clamp(min_allowed_x, max_allowed_x));
                    min_ry = min_ry.min(fk_y.clamp(min_allowed_y, max_allowed_y));
                    max_ry = max_ry.max(fk_y.clamp(min_allowed_y, max_allowed_y));
                    min_rz = min_rz.min(fk_z.clamp(min_allowed_z, max_allowed_z));
                    max_rz = max_rz.max(fk_z.clamp(min_allowed_z, max_allowed_z));
                }
                self.ray_scratch.push([ux, uy, uz, clear_range]);
            }
            if min_uz <= max_uz {
                // Adapt observed sensor vertical FoV envelope beyond Mid-360 defaults (-7/+52 deg)
                // so downward-scanning LiDARs (Velodyne/Ouster/Hesai -25 deg) do not misclassify
                // mid-FoV actors at -4..-10 deg as lower-FoV-edge phantoms.
                let min_elev = min_uz.clamp(-1.0, 1.0).asin();
                let max_elev = max_uz.clamp(-1.0, 1.0).asin();
                if min_elev < self.sensor_min_elev_rad {
                    self.sensor_min_elev_rad = min_elev;
                }
                if max_elev > self.sensor_max_elev_rad {
                    self.sensor_max_elev_rad = max_elev;
                }
                if min_elev < self.observed_min_elev_rad {
                    self.observed_min_elev_rad = min_elev;
                }
                if max_elev > self.observed_max_elev_rad {
                    self.observed_max_elev_rad = max_elev;
                }
            }

            if use_window {
                self.free_cells.prepare_ring(origin_key, cap_xy, cap_z);
                let win_x0 = (min_rx - 1).max(min_allowed_x);
                let win_x1 = (max_rx + 1).min(max_allowed_x);
                let win_y0 = (min_ry - 1).max(min_allowed_y);
                let win_y1 = (max_ry + 1).min(max_allowed_y);
                let win_z0 = (min_rz - 1).max(min_allowed_z);
                let win_z1 = (max_rz + 1).min(max_allowed_z);

                self.hit_dilated_grid
                    .reset(win_x0, win_x1, win_y0, win_y1, win_z0, win_z1);
                self.free_seen_grid
                    .reset(win_x0, win_x1, win_y0, win_y1, win_z0, win_z1);

                let row_words = self.hit_dilated_grid.row_words;
                let sy_u = self.hit_dilated_grid.sy as usize;
                let sz_u = self.hit_dilated_grid.sz as usize;
                let plane_words = row_words * sy_u;
                let total_words = plane_words * sz_u;
                if self.hit_raw_words.len() < total_words {
                    self.hit_raw_words.resize(total_words, 0);
                }
                let raw_words = &mut self.hit_raw_words[..total_words];
                if total_words >= 32_768 && worker_pool::worker_threads() > 1 {
                    const CHUNK: usize = 4096;
                    let full = (total_words / CHUNK) * CHUNK;
                    worker_pool::parallel_for_chunks_mut(&mut raw_words[..full], CHUNK, 1, |_, sub| {
                        sub.fill(0);
                    });
                    raw_words[full..total_words].fill(0);
                } else {
                    raw_words.fill(0);
                }
                if self.hit_tmp_plane.len() < plane_words {
                    self.hit_tmp_plane.resize(plane_words, 0);
                }
                let mut z_has_raw = [0u64; 2];
                debug_assert!(sz_u <= 128);

                let stamp_halo = |words: &mut [u64], hk: VoxelKey| {
                    let dx0 = (win_x0 as i64).max((hk.x as i64) - 1);
                    let dx1 = (win_x1 as i64).min((hk.x as i64) + 1);
                    if dx0 > dx1 {
                        return;
                    }
                    let dy0 = (win_y0 as i64).max((hk.y as i64) - 1);
                    let dy1 = (win_y1 as i64).min((hk.y as i64) + 1);
                    if dy0 > dy1 {
                        return;
                    }
                    let dz0 = (win_z0 as i64).max((hk.z as i64) - 1);
                    let dz1 = (win_z1 as i64).min((hk.z as i64) + 1);
                    if dz0 > dz1 {
                        return;
                    }
                    let bx0 = (dx0 - (win_x0 as i64)) as usize;
                    let x_cnt = (dx1 - dx0 + 1) as u32;
                    let wx = bx0 >> 6;
                    let bo = (bx0 & 63) as u32;
                    let mask = (1u64 << x_cnt) - 1;
                    let m0 = mask << bo;
                    let m1 = if bo + x_cnt > 64 { mask >> (64 - bo) } else { 0 };
                    for z in (dz0 as i32)..=(dz1 as i32) {
                        let z_w = ((z - win_z0) as usize) * plane_words + wx;
                        for y in (dy0 as i32)..=(dy1 as i32) {
                            let w = z_w + ((y - win_y0) as usize) * row_words;
                            words[w] |= m0;
                            if m1 != 0 {
                                words[w + 1] |= m1;
                            }
                        }
                    }
                };

                let dilated_words = self.hit_dilated_grid.words.as_mut_slice();
                let sx_u64 = self.hit_dilated_grid.sx as u64;
                let sy_u64 = sy_u as u64;
                let sz_u64 = sz_u as u64;
                for &packed in &self.current_hit_packed {
                    let hk = unpack_key(packed);
                    let lx = (hk.x as i64 - win_x0 as i64) as u64;
                    let ly = (hk.y as i64 - win_y0 as i64) as u64;
                    let lz = (hk.z as i64 - win_z0 as i64) as u64;
                    if lx < sx_u64 && ly < sy_u64 && lz < sz_u64 {
                        let lxu = lx as usize;
                        let lzu = lz as usize;
                        raw_words[lzu * plane_words + (ly as usize) * row_words + (lxu >> 6)] |=
                            1u64 << (lxu & 63);
                        z_has_raw[lzu >> 6] |= 1u64 << (lzu & 63);
                    } else {
                        stamp_halo(dilated_words, hk);
                    }
                }
                for &hk in &self.current_hit_overflow {
                    let lx = (hk.x as i64 - win_x0 as i64) as u64;
                    let ly = (hk.y as i64 - win_y0 as i64) as u64;
                    let lz = (hk.z as i64 - win_z0 as i64) as u64;
                    if lx < sx_u64 && ly < sy_u64 && lz < sz_u64 {
                        let lxu = lx as usize;
                        let lzu = lz as usize;
                        raw_words[lzu * plane_words + (ly as usize) * row_words + (lxu >> 6)] |=
                            1u64 << (lxu & 63);
                        z_has_raw[lzu >> 6] |= 1u64 << (lzu & 63);
                    } else {
                        stamp_halo(dilated_words, hk);
                    }
                }

                // Gather-based separable SWAR 3x3x3 dilation: OR_Z -> dilate_X -> dilate_Y.
                // Each output slice `nz` is disjoint, enabling lock-free multi-core scaling.
                let z_dil_dirty = [
                    z_has_raw[0] | (z_has_raw[0] << 1) | (z_has_raw[0] >> 1) | (z_has_raw[1] << 63),
                    z_has_raw[1] | (z_has_raw[1] << 1) | (z_has_raw[1] >> 1) | (z_has_raw[0] >> 63),
                ];
                let dirty_out_z = (z_dil_dirty[0].count_ones() + z_dil_dirty[1].count_ones()) as usize;
                let dilate_slice = |nz: usize, dst_slice: &mut [u64], z_buf: &mut [u64], x_buf: &mut [u64]| {
                    let lo = nz.saturating_sub(1);
                    let hi = (nz + 1).min(sz_u - 1);
                    let mut first = true;
                    for lz in lo..=hi {
                        if (z_has_raw[lz >> 6] & (1u64 << (lz & 63))) == 0 {
                            continue;
                        }
                        let src = &raw_words[lz * plane_words..(lz + 1) * plane_words];
                        if first {
                            z_buf.copy_from_slice(src);
                            first = false;
                        } else {
                            for (d, &s) in z_buf.iter_mut().zip(src.iter()) {
                                *d |= s;
                            }
                        }
                    }
                    if first {
                        return;
                    }
                    if row_words == 2 {
                        for ly in 0..sy_u {
                            let r = ly * 2;
                            let a0 = z_buf[r];
                            let a1 = z_buf[r + 1];
                            x_buf[r] = a0 | (a0 << 1) | (a0 >> 1) | (a1 << 63);
                            x_buf[r + 1] = a1 | (a1 << 1) | (a0 >> 63) | (a1 >> 1);
                        }
                    } else if row_words == 1 {
                        for ly in 0..sy_u {
                            let a0 = z_buf[ly];
                            x_buf[ly] = a0 | (a0 << 1) | (a0 >> 1);
                        }
                    } else {
                        for ly in 0..sy_u {
                            let r = ly * row_words;
                            let mut any = 0u64;
                            for k in 0..row_words {
                                any |= z_buf[r + k];
                            }
                            if any == 0 {
                                for k in 0..row_words {
                                    x_buf[r + k] = 0;
                                }
                                continue;
                            }
                            let a0 = z_buf[r];
                            x_buf[r] = a0 | (a0 << 1) | (a0 >> 1) | (z_buf[r + 1] << 63);
                            for k in 1..row_words - 1 {
                                let a = z_buf[r + k];
                                x_buf[r + k] = a
                                    | (a << 1)
                                    | (z_buf[r + k - 1] >> 63)
                                    | (a >> 1)
                                    | (z_buf[r + k + 1] << 63);
                            }
                            let last = row_words - 1;
                            let a = z_buf[r + last];
                            x_buf[r + last] =
                                a | (a << 1) | (z_buf[r + last - 1] >> 63) | (a >> 1);
                        }
                    }
                    for ly in 0..sy_u {
                        let r = ly * row_words;
                        for k in 0..row_words {
                            let mut v = x_buf[r + k];
                            if ly > 0 {
                                v |= x_buf[r - row_words + k];
                            }
                            if ly + 1 < sy_u {
                                v |= x_buf[r + row_words + k];
                            }
                            if v != 0 {
                                dst_slice[r + k] |= v;
                            }
                        }
                    }
                };
                if dirty_out_z >= 6 && plane_words >= 512 && worker_pool::worker_threads() > 1 {
                    let dil_all = &mut dilated_words[..total_words];
                    worker_pool::parallel_for_chunks_mut(dil_all, plane_words, 1, |nz_start, sub| {
                        let n_slices = sub.len() / plane_words;
                        let mut z_buf: Vec<u64> = Vec::new();
                        let mut x_buf: Vec<u64> = Vec::new();
                        for off in 0..n_slices {
                            let nz = nz_start + off;
                            if (z_dil_dirty[nz >> 6] & (1u64 << (nz & 63))) == 0 {
                                continue;
                            }
                            if z_buf.is_empty() {
                                z_buf.resize(plane_words, 0);
                                x_buf.resize(plane_words, 0);
                            }
                            dilate_slice(
                                nz,
                                &mut sub[off * plane_words..(off + 1) * plane_words],
                                &mut z_buf,
                                &mut x_buf,
                            );
                        }
                    });
                } else {
                    let mut z_buf = vec![0u64; plane_words];
                    let tmp_plane = &mut self.hit_tmp_plane[..plane_words];
                    for nz in 0..sz_u {
                        if (z_dil_dirty[nz >> 6] & (1u64 << (nz & 63))) == 0 {
                            continue;
                        }
                        dilate_slice(
                            nz,
                            &mut dilated_words[nz * plane_words..(nz + 1) * plane_words],
                            &mut z_buf,
                            tmp_plane,
                        );
                    }
                }
            }

            // Phase 1: ray marching into L1/L2-hot free_seen_grid with multi-core lane reduction.
            let orig_vx = origin.x * inv_voxel;
            let orig_vy = origin.y * inv_voxel;
            let orig_vz = origin.z * inv_voxel;
            let step_vox = step * inv_voxel;
            let inv_step = 1.0 / step;
            let ray_count = self.ray_scratch.len();
            let win_x0_f = self.free_seen_grid.x0 as f64;
            let win_y0_f = self.free_seen_grid.y0 as f64;
            let win_z0_f = self.free_seen_grid.z0 as f64;
            let win_sx_lim = (self.free_seen_grid.sx as f64) - 1e-4;
            let win_sy_lim = (self.free_seen_grid.sy as f64) - 1e-4;
            let win_sz_lim = (self.free_seen_grid.sz as f64) - 1e-4;
            let stride_y = self.free_seen_grid.stride_y;
            let stride_z = self.free_seen_grid.stride_z;
            let sz_grid = self.free_seen_grid.sz.max(0) as usize;
            let mut free_z_dirty = [0u64; 2];

            let threads = worker_pool::worker_threads();
            let ray_threads = if self.free_seen_grid.words.len() > 32_768 {
                threads.min(4)
            } else {
                threads
            };
            if use_window && ray_count >= 1024 && ray_threads > 1 {
                let words_len = self.free_seen_grid.words.len();
                let plane_words =
                    self.free_seen_grid.row_words * (self.free_seen_grid.sy.max(0) as usize);
                if self.free_seen_lanes.len() < ray_threads {
                    self.free_seen_lanes.resize_with(ray_threads, Vec::new);
                }
                self.free_seen_lanes[0] = std::mem::take(&mut self.free_seen_grid.words);
                for lane in &mut self.free_seen_lanes[1..ray_threads] {
                    if lane.len() < words_len {
                        lane.resize(words_len, 0);
                    }
                }
                let grid_x0 = self.free_seen_grid.x0;
                let grid_y0 = self.free_seen_grid.y0;
                let grid_z0 = self.free_seen_grid.z0;
                let grid_sx_u = self.free_seen_grid.sx as u64;
                let grid_sy_u = self.free_seen_grid.sy as u64;
                let grid_sz_u = self.free_seen_grid.sz as u64;
                let rays: &[[f64; 4]] = &self.ray_scratch;
                let next_ray = AtomicUsize::new(0);
                let z_dirty_atom = [AtomicU64::new(0), AtomicU64::new(0)];
                let overflow_mu: Mutex<Vec<VoxelKey>> = Mutex::new(Vec::new());
                const RAY_CHUNK: usize = 64;

                let lanes = &mut self.free_seen_lanes[..ray_threads];
                worker_pool::parallel_for_lanes(lanes, |_, _, lane_words| {
                    let words = lane_words.as_mut_slice();
                    let mut local_z = [0u64; 2];
                    let mut local_overflow: Vec<VoxelKey> = Vec::new();
                    loop {
                        let start = next_ray.fetch_add(RAY_CHUNK, Ordering::Relaxed);
                        if start >= ray_count {
                            break;
                        }
                        let end = (start + RAY_CHUNK).min(ray_count);
                        for &[ux, uy, uz, clear_range] in &rays[start..end] {
                            let dfx = ux * step_vox;
                            let dfy = uy * step_vox;
                            let dfz = uz * step_vox;
                            let sx0 = (orig_vx + ux) - win_x0_f;
                            let sy0 = (orig_vy + uy) - win_y0_f;
                            let sz0 = (orig_vz + uz) - win_z0_f;
                            let mut n_steps =
                                ((clear_range - voxel_size) * inv_step).max(0.0) as usize;
                            while n_steps > 0
                                && voxel_size + ((n_steps - 1) as f64) * step >= clear_range
                            {
                                n_steps -= 1;
                            }
                            while voxel_size + (n_steps as f64) * step < clear_range {
                                n_steps += 1;
                            }
                            if n_steps == 0 {
                                continue;
                            }
                            let last_f = (n_steps - 1) as f64;
                            let ex = sx0 + last_f * dfx;
                            let ey = sy0 + last_f * dfy;
                            let ez = sz0 + last_f * dfz;
                            if sx0 >= 1e-6
                                && sx0 < win_sx_lim
                                && sy0 >= 1e-6
                                && sy0 < win_sy_lim
                                && sz0 >= 1e-6
                                && sz0 < win_sz_lim
                                && ex >= 1e-6
                                && ex < win_sx_lim
                                && ey >= 1e-6
                                && ey < win_sy_lim
                                && ez >= 1e-6
                                && ez < win_sz_lim
                            {
                                let mut fx = sx0;
                                let mut fy = sy0;
                                let mut fz = sz0;
                                for _ in 0..n_steps {
                                    let bit = (fz as usize) * stride_z
                                        + (fy as usize) * stride_y
                                        + (fx as usize);
                                    words[bit >> 6] |= 1u64 << (bit & 63);
                                    fx += dfx;
                                    fy += dfy;
                                    fz += dfz;
                                }
                                if sz_grid > 0 {
                                    let za = (sz0 as usize).min(sz_grid - 1);
                                    let zb = (ez as usize).min(sz_grid - 1);
                                    let klo = za.min(zb).saturating_sub(1);
                                    let khi = (za.max(zb) + 1).min(sz_grid - 1);
                                    for kz in klo..=khi {
                                        local_z[kz >> 6] |= 1u64 << (kz & 63);
                                    }
                                }
                                continue;
                            }
                            let mut fx = orig_vx + ux;
                            let mut fy = orig_vy + uy;
                            let mut fz = orig_vz + uz;
                            let mut prev_kx = i32::MIN;
                            let mut prev_ky = i32::MIN;
                            let mut prev_kz = i32::MIN;
                            let mut r = voxel_size;
                            while r < clear_range {
                                let kx = fast_floor_i32(fx);
                                let ky = fast_floor_i32(fy);
                                let kz = fast_floor_i32(fz);
                                fx += dfx;
                                fy += dfy;
                                fz += dfz;
                                r += step;
                                if kx == prev_kx && ky == prev_ky && kz == prev_kz {
                                    continue;
                                }
                                prev_kx = kx;
                                prev_ky = ky;
                                prev_kz = kz;
                                let rx_u = (kx as i64 - grid_x0 as i64) as u64;
                                let ry_u = (ky as i64 - grid_y0 as i64) as u64;
                                let rz_u = (kz as i64 - grid_z0 as i64) as u64;
                                if rx_u < grid_sx_u && ry_u < grid_sy_u && rz_u < grid_sz_u {
                                    let rel_z = rz_u as usize;
                                    let bit = rel_z * stride_z
                                        + (ry_u as usize) * stride_y
                                        + (rx_u as usize);
                                    words[bit >> 6] |= 1u64 << (bit & 63);
                                    local_z[rel_z >> 6] |= 1u64 << (rel_z & 63);
                                } else {
                                    local_overflow.push(VoxelKey {
                                        x: kx,
                                        y: ky,
                                        z: kz,
                                    });
                                }
                            }
                        }
                    }
                    if local_z[0] != 0 {
                        z_dirty_atom[0].fetch_or(local_z[0], Ordering::Relaxed);
                    }
                    if local_z[1] != 0 {
                        z_dirty_atom[1].fetch_or(local_z[1], Ordering::Relaxed);
                    }
                    if !local_overflow.is_empty() {
                        overflow_mu
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .extend(local_overflow);
                    }
                });

                free_z_dirty = [
                    z_dirty_atom[0].load(Ordering::Relaxed),
                    z_dirty_atom[1].load(Ordering::Relaxed),
                ];
                if plane_words > 0 && sz_grid > 0 {
                    let mut kz0 = usize::MAX;
                    let mut kz1 = 0usize;
                    for (wi, &w) in free_z_dirty.iter().enumerate() {
                        if w != 0 {
                            let first = (wi << 6) + w.trailing_zeros() as usize;
                            let last = (wi << 6) + (63 - w.leading_zeros() as usize);
                            if first < sz_grid {
                                kz0 = kz0.min(first);
                                kz1 = kz1.max(last.min(sz_grid - 1) + 1);
                            }
                        }
                    }
                    if kz0 < kz1 {
                        worker_pool::parallel_merge_clear_lanes(
                            lanes,
                            plane_words,
                            kz0,
                            kz1,
                            &free_z_dirty,
                        );
                    }
                }
                self.free_seen_grid.words = std::mem::take(&mut self.free_seen_lanes[0]);
                let ov = overflow_mu.into_inner().unwrap_or_else(|e| e.into_inner());
                if !ov.is_empty() {
                    self.free_keys_scratch.extend(ov);
                }
            } else {
                for ri in 0..ray_count {
                    let [ux, uy, uz, clear_range] = self.ray_scratch[ri];
                    let dfx = ux * step_vox;
                    let dfy = uy * step_vox;
                    let dfz = uz * step_vox;
                    if use_window {
                        let sx0 = (orig_vx + ux) - win_x0_f;
                        let sy0 = (orig_vy + uy) - win_y0_f;
                        let sz0 = (orig_vz + uz) - win_z0_f;
                        let mut n_steps =
                            ((clear_range - voxel_size) * inv_step).max(0.0) as usize;
                        while n_steps > 0
                            && voxel_size + ((n_steps - 1) as f64) * step >= clear_range
                        {
                            n_steps -= 1;
                        }
                        while voxel_size + (n_steps as f64) * step < clear_range {
                            n_steps += 1;
                        }
                        if n_steps == 0 {
                            continue;
                        }
                        let last_f = (n_steps - 1) as f64;
                        let ex = sx0 + last_f * dfx;
                        let ey = sy0 + last_f * dfy;
                        let ez = sz0 + last_f * dfz;
                        if sx0 >= 1e-6
                            && sx0 < win_sx_lim
                            && sy0 >= 1e-6
                            && sy0 < win_sy_lim
                            && sz0 >= 1e-6
                            && sz0 < win_sz_lim
                            && ex >= 1e-6
                            && ex < win_sx_lim
                            && ey >= 1e-6
                            && ey < win_sy_lim
                            && ez >= 1e-6
                            && ez < win_sz_lim
                        {
                            let words = self.free_seen_grid.words.as_mut_slice();
                            let mut fx = sx0;
                            let mut fy = sy0;
                            let mut fz = sz0;
                            for _ in 0..n_steps {
                                let bit = (fz as usize) * stride_z
                                    + (fy as usize) * stride_y
                                    + (fx as usize);
                                words[bit >> 6] |= 1u64 << (bit & 63);
                                fx += dfx;
                                fy += dfy;
                                fz += dfz;
                            }
                            if sz_grid > 0 {
                                let za = (sz0 as usize).min(sz_grid - 1);
                                let zb = (ez as usize).min(sz_grid - 1);
                                let klo = za.min(zb).saturating_sub(1);
                                let khi = (za.max(zb) + 1).min(sz_grid - 1);
                                for kz in klo..=khi {
                                    free_z_dirty[kz >> 6] |= 1u64 << (kz & 63);
                                }
                            }
                            continue;
                        }
                    }
                    let mut fx = orig_vx + ux;
                    let mut fy = orig_vy + uy;
                    let mut fz = orig_vz + uz;
                    let mut prev_kx = i32::MIN;
                    let mut prev_ky = i32::MIN;
                    let mut prev_kz = i32::MIN;
                    let mut r = voxel_size;
                    while r < clear_range {
                        let kx = fast_floor_i32(fx);
                        let ky = fast_floor_i32(fy);
                        let kz = fast_floor_i32(fz);
                        fx += dfx;
                        fy += dfy;
                        fz += dfz;
                        r += step;
                        if kx == prev_kx && ky == prev_ky && kz == prev_kz {
                            continue;
                        }
                        prev_kx = kx;
                        prev_ky = ky;
                        prev_kz = kz;
                        if use_window && self.free_seen_grid.contains(kx, ky, kz) {
                            let bit = self.free_seen_grid.bit_index(kx, ky, kz);
                            self.free_seen_grid.set(bit);
                            let rel_z = (kz - self.free_seen_grid.z0) as usize;
                            free_z_dirty[rel_z >> 6] |= 1u64 << (rel_z & 63);
                        } else {
                            self.free_keys_scratch.push(VoxelKey {
                                x: kx,
                                y: ky,
                                z: kz,
                            });
                        }
                    }
                }
            }

            // Phase 2: first update retained prior-frame hit_cells in-place (zero hash probes)
            // and mask them out of hit_dilated_grid, then sweep pure free words straight into
            // the 3D free ring.
            if use_window {
                let config = &self.config;
                let seen_grid = &self.free_seen_grid;
                if threads > 1 && self.hit_cells.packed_len() >= 2048 {
                    let dilated_words: &[u64] = &self.hit_dilated_grid.words;
                    worker_pool::parallel_for_lanes(&mut self.hit_cells.shards, |_, _, shard| {
                        shard.cleared_bits.clear();
                        let mut local_cleared = 0usize;
                        for entry in &mut shard.map.entries {
                            if same_frame(entry.value.last_hit_s, stamp_s) {
                                continue;
                            }
                            let hk = unpack_key(entry.packed);
                            if seen_grid.contains(hk.x, hk.y, hk.z) {
                                let bit = seen_grid.bit_index(hk.x, hk.y, hk.z);
                                let wi = bit >> 6;
                                let mask = 1u64 << (bit & 63);
                                if ((seen_grid.words[wi] & !dilated_words[wi]) & mask) != 0 {
                                    if Self::apply_free_to_hit_cell(
                                        config,
                                        &mut entry.value,
                                        stamp_s,
                                    ) {
                                        local_cleared += 1;
                                    }
                                    shard.cleared_bits.push((wi, mask));
                                }
                            }
                        }
                        shard.cleared_count = local_cleared;
                    });
                    let dilated_mut = &mut self.hit_dilated_grid.words;
                    for shard in &self.hit_cells.shards {
                        self.stats.ray_cleared_cells += shard.cleared_count;
                        for &(wi, mask) in &shard.cleared_bits {
                            dilated_mut[wi] |= mask;
                        }
                    }
                } else {
                    let dilated_grid = &mut self.hit_dilated_grid;
                    let mut cleared = 0usize;
                    for shard in &mut self.hit_cells.shards {
                        for entry in &mut shard.map.entries {
                            if same_frame(entry.value.last_hit_s, stamp_s) {
                                continue;
                            }
                            let hk = unpack_key(entry.packed);
                            if seen_grid.contains(hk.x, hk.y, hk.z) {
                                let bit = seen_grid.bit_index(hk.x, hk.y, hk.z);
                                let wi = bit >> 6;
                                let mask = 1u64 << (bit & 63);
                                if ((seen_grid.words[wi] & !dilated_grid.words[wi]) & mask) != 0 {
                                    if Self::apply_free_to_hit_cell(
                                        config,
                                        &mut entry.value,
                                        stamp_s,
                                    ) {
                                        cleared += 1;
                                    }
                                    dilated_grid.words[wi] |= mask;
                                }
                            }
                        }
                    }
                    self.stats.ray_cleared_cells += cleared;
                }

                let row_words = self.free_seen_grid.row_words;
                let sx_u = self.free_seen_grid.sx as usize;
                let sy_u = self.free_seen_grid.sy as usize;
                let sz_u = self.free_seen_grid.sz as usize;
                let x0 = self.free_seen_grid.x0;
                let y0 = self.free_seen_grid.y0;
                let z0 = self.free_seen_grid.z0;
                let stamp_id = self.free_cells.begin_frame_stamp(stamp_s);
                let dirty_z_cnt =
                    (free_z_dirty[0].count_ones() + free_z_dirty[1].count_ones()) as usize;
                let mut swept_parallel = false;
                if threads > 1 && dirty_z_cnt >= 8 {
                    if let Some(sid) = stamp_id {
                        if let Some(rv) = self.free_cells.mark_free_grid_parallel(
                            &self.free_seen_grid.words,
                            &self.hit_dilated_grid.words,
                            free_z_dirty,
                            x0,
                            y0,
                            z0,
                            sx_u,
                            sy_u,
                            sz_u,
                            row_words,
                            sid,
                            stamp_s,
                        ) {
                            self.stats.raycast_voxels += rv;
                            swept_parallel = true;
                        }
                    }
                }
                if !swept_parallel {
                    let plane_w = sy_u * row_words;
                    let mut wi = 0usize;
                    for kz in 0..sz_u {
                        if (free_z_dirty[kz >> 6] & (1u64 << (kz & 63))) == 0 {
                            wi += plane_w;
                            continue;
                        }
                        let gz = z0 + kz as i32;
                        for ky in 0..sy_u {
                            let gy = y0 + ky as i32;
                            for wx in 0..row_words {
                                let w_seen = self.free_seen_grid.words[wi];
                                if w_seen != 0 {
                                    self.stats.raycast_voxels += w_seen.count_ones() as usize;
                                    let w_pure = w_seen & !self.hit_dilated_grid.words[wi];
                                    if w_pure != 0 {
                                        let gx_base = x0 + ((wx << 6) as i32);
                                        self.free_cells.mark_free_row_word(
                                            gx_base, gy, gz, w_pure, stamp_id, stamp_s,
                                        );
                                    }
                                }
                                wi += 1;
                            }
                        }
                    }
                }
            }

            if !self.free_keys_scratch.is_empty() {
                self.free_keys_scratch.sort_unstable_by(|a, b| {
                    a.x.cmp(&b.x).then_with(|| a.y.cmp(&b.y)).then_with(|| a.z.cmp(&b.z))
                });
                self.free_keys_scratch.dedup();
                let n_free = self.free_keys_scratch.len();
                self.stats.raycast_voxels += n_free;
                for idx in 0..n_free {
                    let key = self.free_keys_scratch[idx];
                    if !self.has_neighbor_hit(key) {
                        self.mark_free(key, stamp_s);
                    }
                }
            }
            self.last_ray_clearing_s = stamp_s;
        }

        self.prune(stamp_s);
    }

    pub fn prune(&mut self, now_s: f64) {
        if self.last_prune_s >= 0.0
            && now_s >= self.last_prune_s
            && now_s - self.last_prune_s < PRUNE_INTERVAL_S
        {
            return;
        }
        self.last_prune_s = now_s;
        self.stats.prune_passes += 1;
        if self.config.decay_s <= 0.0 {
            self.refresh_stats();
            return;
        }
        let decay_s = self.config.decay_s;
        // Retain verified free-space void evidence longer than short obstacle decay (DUFOMap/
        // Dynablox principle) so objects entering previously cleared air are recalled reliably.
        let free_decay_s = (decay_s * 5.0).max(2.5);
        self.free_cells.prune(now_s, free_decay_s);
        let mut s = LtMotionLayerStats {
            raycast_rays: self.stats.raycast_rays,
            raycast_voxels: self.stats.raycast_voxels,
            ray_cleared_cells: self.stats.ray_cleared_cells,
            prune_passes: self.stats.prune_passes,
            free_cells: self.free_cells.size(),
            dynamic_cells: self.current_dynamic_keys.size(),
            ..LtMotionLayerStats::default()
        };
        let prune_shard = |shard: &mut HitShard<Cell>| {
            let mut ls = ShardPruneStats::default();
            shard.map.erase_if_and_visit(
                |cell| {
                    let age_source = if matches!(cell.state, CellState::Free | CellState::Cleared) {
                        cell.last_free_s
                    } else {
                        cell.last_hit_s
                    };
                    age_source >= 0.0 && now_s - age_source > decay_s
                },
                |cell| match cell.state {
                    CellState::Free => ls.free_cells += 1,
                    CellState::Occupied => {
                        ls.occupied_cells += 1;
                        ls.obstacle_cells += 1;
                    }
                    CellState::Static => {
                        ls.static_cells += 1;
                        ls.obstacle_cells += 1;
                    }
                    CellState::Cleared => ls.cleared_cells += 1,
                    CellState::Unknown => ls.unknown_cells += 1,
                },
            );
            shard.prune_stats = ls;
        };
        if worker_pool::worker_threads() > 1 && self.hit_cells.packed_len() >= 2048 {
            worker_pool::parallel_for_lanes(&mut self.hit_cells.shards, |_, _, shard| {
                prune_shard(shard);
            });
        } else {
            for shard in &mut self.hit_cells.shards {
                prune_shard(shard);
            }
        }
        for shard in &self.hit_cells.shards {
            let ls = shard.prune_stats;
            s.free_cells += ls.free_cells;
            s.occupied_cells += ls.occupied_cells;
            s.static_cells += ls.static_cells;
            s.obstacle_cells += ls.obstacle_cells;
            s.cleared_cells += ls.cleared_cells;
            s.unknown_cells += ls.unknown_cells;
        }
        if !self.hit_cells.overflow.is_empty() {
            self.hit_cells.overflow.retain(|_, cell| {
                let age_source = if matches!(cell.state, CellState::Free | CellState::Cleared) {
                    cell.last_free_s
                } else {
                    cell.last_hit_s
                };
                if age_source >= 0.0 && now_s - age_source > decay_s {
                    false
                } else {
                    match cell.state {
                        CellState::Free => s.free_cells += 1,
                        CellState::Occupied => {
                            s.occupied_cells += 1;
                            s.obstacle_cells += 1;
                        }
                        CellState::Static => {
                            s.static_cells += 1;
                            s.obstacle_cells += 1;
                        }
                        CellState::Cleared => s.cleared_cells += 1,
                        CellState::Unknown => s.unknown_cells += 1,
                    }
                    true
                }
            });
        }
        s.cells = self.hit_cells.size() + self.free_cells.size();
        self.stats = s;
    }

    pub fn query(&self, x: f32, y: f32, z: f32, now_s: f64) -> LtMotionCellQuery {
        let key = self.make_key(x, y, z);
        if let Some(cell) = self.hit_cells.find(key) {
            if self.is_stale(cell, now_s) {
                return LtMotionCellQuery::default();
            }
            return LtMotionCellQuery {
                state: cell.state as i32,
                x: cell.x,
                y: cell.y,
                z: cell.z,
                height: cell.height,
                hits: cell.hits,
                hit_frames: cell.hit_frames,
                free_frames: cell.free_frames,
                last_hit_s: cell.last_hit_s,
                last_free_s: cell.last_free_s,
            };
        }
        if let Some(free_cell) = self.free_cells.find(key) {
            let free_decay_s = (self.config.decay_s * 5.0).max(2.5);
            if self.config.decay_s > 0.0
                && free_cell.last_free_s >= 0.0
                && now_s - free_cell.last_free_s > free_decay_s
            {
                return LtMotionCellQuery::default();
            }
            let voxel = self.config.voxel_size_m as f32;
            return LtMotionCellQuery {
                state: CellState::Free as i32,
                x: ((key.x as f32) + 0.5) * voxel,
                y: ((key.y as f32) + 0.5) * voxel,
                z: ((key.z as f32) + 0.5) * voxel,
                height: 0.0,
                hits: 0,
                hit_frames: 0,
                free_frames: free_cell.free_frames,
                last_hit_s: -1.0,
                last_free_s: free_cell.last_free_s,
            };
        }
        LtMotionCellQuery::default()
    }

    pub fn clear(&mut self) {
        self.hit_cells.clear();
        self.free_cells.clear();
        self.output_cells_scratch.clear();
        self.reduced_cells_scratch.clear();
        self.out_grid_scratch.clear();
        self.out_pts_scratch.clear();
        self.red_grid_scratch.clear();
        self.red_pts_scratch.clear();
        self.ranked_scratch.clear();
        self.current_hit_packed.clear();
        self.current_hit_indices.clear();
        self.hit_entries_compacted = false;
        self.current_hit_overflow.clear();
        self.ray_scratch.clear();
        self.hit_dilated_grid.clear();
        self.hit_raw_words.clear();
        self.hit_tmp_plane.clear();
        self.free_seen_grid.clear();
        self.free_seen_lanes.clear();
        for lane in &mut self.ingest_lanes {
            lane.clear();
        }
        self.free_keys_scratch.clear();
        self.current_dynamic_keys.clear();
        self.candidate_nodes_scratch.clear();
        self.candidate_index_scratch.clear();
        self.candidate_grid.clear();
        self.col_z_mask.clear();
        self.col_head.clear();
        self.col_touched.clear();
        self.seg_queue_scratch.clear();
        self.cluster_queue_scratch.clear();
        self.cluster_members_scratch.clear();
        self.cluster_tracks.clear();
        self.last_dynamic_clusters.clear();
        self.last_observed_clusters.clear();
        self.last_points_scratch.clear();
        self.last_clusters_scratch.clear();
        self.last_observed_scratch.clear();
        self.last_volumes_scratch.clear();
        self.cp_scores = [0.0; CP_WINDOW];
        self.cp_len = 0;
        self.cp_head = 0;
        self.cp_quantile_m = 0.0;
        self.last_cp_score_s = -1.0;
        self.last_ray_clearing_s = -1.0;
        self.last_prune_s = -1.0;
        self.current_stamp_s = -1.0;
        self.current_stamp_repeated = false;
        self.last_cluster_update_s = -1.0;
        self.next_cluster_id = 1;
        self.scan_frame_count = 0;
        self.sensor_min_elev_rad = -7.0 * PI / 180.0;
        self.sensor_max_elev_rad = 52.0 * PI / 180.0;
        self.observed_min_elev_rad = f64::INFINITY;
        self.observed_max_elev_rad = f64::NEG_INFINITY;
        self.last_sensor_origin = LtSensorOrigin::default();
        self.stats = LtMotionLayerStats::default();
    }

    #[inline]
    pub fn size(&self) -> usize {
        self.stats.obstacle_cells
    }

    #[inline]
    pub fn stats(&self) -> LtMotionLayerStats {
        self.stats
    }

    #[inline]
    pub fn dynamic_clusters(&self) -> &[LtDynamicCluster] {
        &self.last_clusters_scratch
    }

    /// Confirmed dynamic clusters actively matched on the latest scan
    /// (excludes unmatched/coasted TTL tracks so static map clearing never carves walls).
    #[inline]
    pub fn observed_dynamic_clusters(&self) -> &[LtDynamicCluster] {
        &self.last_observed_scratch
    }

    #[inline]
    pub fn predicted_volumes(&self) -> &[LtPredictedVolume] {
        &self.last_volumes_scratch
    }

    /// Current online finite-sample (1 - alpha = 0.90) conformal prediction radius padding [m].
    #[inline]
    pub fn conformal_quantile_m(&self) -> f64 {
        self.cp_quantile_m
    }

    /// Configure the upper bound for online conformal dynamic radius padding (`0.0` disables).
    #[inline]
    pub fn set_conformal_max_pad_m(&mut self, max_pad_m: f64) {
        self.cp_max_pad_m = if max_pad_m.is_finite() {
            max_pad_m.clamp(0.0, 0.50)
        } else {
            DEFAULT_CONFORMAL_MAX_PAD_M
        };
        if self.cp_max_pad_m == 0.0 {
            self.cp_quantile_m = 0.0;
        } else {
            self.cp_quantile_m = self.cp_quantile_m.min(self.cp_max_pad_m);
        }
    }

    /// Record one nonconformity residual into the rolling conformal window and recompute the
    /// finite-sample 90% quantile `q_{1-alpha}` with zero heap allocations.
    pub(super) fn push_conformal_score(&mut self, score_m: f64, stamp_s: f64) {
        if self.cp_max_pad_m <= 0.0 || !score_m.is_finite() {
            return;
        }
        if stamp_s.is_finite() {
            self.last_cp_score_s = stamp_s;
        }
        let s = score_m.clamp(0.0, self.cp_max_pad_m * 1.5);
        self.cp_scores[self.cp_head] = s;
        self.cp_head = (self.cp_head + 1) % CP_WINDOW;
        if self.cp_len < CP_WINDOW {
            self.cp_len += 1;
        }
        let n = self.cp_len;
        let mut buf = [0.0_f64; CP_WINDOW];
        buf[..n].copy_from_slice(&self.cp_scores[..n]);
        // Finite-sample conformal quantile index: ceil((n + 1) * (1 - alpha)), alpha = 0.10.
        let k = (((n + 1) as f64 * 0.90).ceil() as usize).clamp(1, n) - 1;
        let (_, nth, _) = buf[..n].select_nth_unstable_by(k, |a, b| a.total_cmp(b));
        self.cp_quantile_m = (*nth).clamp(0.0, self.cp_max_pad_m);
    }

    fn refresh_stats(&mut self) {
        let raycast_rays = self.stats.raycast_rays;
        let raycast_voxels = self.stats.raycast_voxels;
        let ray_cleared_cells = self.stats.ray_cleared_cells;
        let prune_passes = self.stats.prune_passes;
        let mut s = LtMotionLayerStats {
            raycast_rays,
            raycast_voxels,
            ray_cleared_cells,
            prune_passes,
            free_cells: self.free_cells.size(),
            cells: self.hit_cells.size() + self.free_cells.size(),
            dynamic_cells: self.current_dynamic_keys.size(),
            ..LtMotionLayerStats::default()
        };
        let mut tally = |cell: &Cell| match cell.state {
            CellState::Free => s.free_cells += 1,
            CellState::Occupied => {
                s.occupied_cells += 1;
                s.obstacle_cells += 1;
            }
            CellState::Static => {
                s.static_cells += 1;
                s.obstacle_cells += 1;
            }
            CellState::Cleared => s.cleared_cells += 1,
            CellState::Unknown => s.unknown_cells += 1,
        };
        for shard in &self.hit_cells.shards {
            for entry in &shard.map.entries {
                tally(&entry.value);
            }
        }
        for cell in self.hit_cells.overflow.values() {
            tally(cell);
        }
        self.stats = s;
    }
}

