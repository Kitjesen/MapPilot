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
const MAX_RAY_WINDOW_HALF_XY: i32 = 80;
const MAX_RAY_WINDOW_HALF_Z: i32 = 40;
const MAX_CAND_GRID_XY: i32 = 160;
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
#[repr(i32)]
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

#[inline]
fn same_frame(a: f64, b: f64) -> bool {
    a.is_finite() && b.is_finite() && (a - b).abs() <= 1e-9
}

#[inline]
fn is_obstacle(state: CellState) -> bool {
    matches!(state, CellState::Occupied | CellState::Static)
}

#[inline(always)]
fn make_key_for_inv(x: f32, y: f32, z: f32, inv_voxel_size: f64) -> VoxelKey {
    VoxelKey {
        x: ((x as f64) * inv_voxel_size).floor() as i32,
        y: ((y as f64) * inv_voxel_size).floor() as i32,
        z: ((z as f64) * inv_voxel_size).floor() as i32,
    }
}

#[derive(Clone, Copy)]
struct Cell {
    x: f32,
    y: f32,
    z: f32,
    height: f32,
    last_hit_s: f64,
    last_free_s: f64,
    last_update_s: f64,
    hits: i32,
    hit_frames: u32,
    free_frames: u32,
    state: CellState,
    free_observations: u32,
    entered_free_space_s: f64,
    dynamic_height: f32,
}

impl Default for Cell {
    fn default() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            height: 0.0,
            last_hit_s: -1.0,
            last_free_s: -1.0,
            last_update_s: 0.0,
            hits: 0,
            hit_frames: 0,
            free_frames: 0,
            state: CellState::Free,
            free_observations: 0,
            entered_free_space_s: -1.0,
            dynamic_height: 0.0,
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
}

#[derive(Clone, Copy)]
struct SupportProfile {
    max_proj: [f64; 16],
    cx: f64,
    cy: f64,
}

impl Default for SupportProfile {
    fn default() -> Self {
        Self {
            max_proj: [f64::NEG_INFINITY; 16],
            cx: 0.0,
            cy: 0.0,
        }
    }
}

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
    confirmed: bool,
    confidence: f64,
    cells: usize,
    radius_xy: f64,
    height: f32,
    min_z: f64,
    max_z: f64,
    support_history: VecDeque<SupportProfile>,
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

#[derive(Clone)]
pub struct MotionLayer {
    config: LtMotionLayerConfig,
    inv_voxel_size: f64,
    inflation_steps: i32,
    inflation_offsets: Vec<InflationOffset>,
    hit_cells: FlatVoxelMap<Cell>,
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
    current_hit_packed: Vec<u64>,
    current_hit_indices: Vec<u32>,
    hit_entries_compacted: bool,
    current_hit_overflow: Vec<VoxelKey>,
    ray_scratch: Vec<[f64; 4]>,
    hit_dilated_grid: LocalBitGrid3D,
    free_seen_grid: LocalBitGrid3D,
    free_keys_scratch: Vec<VoxelKey>,
    current_dynamic_keys: FlatVoxelSet,
    candidate_nodes_scratch: Vec<CandidateNode>,
    candidate_index_scratch: FlatVoxelMap<u32>,
    candidate_grid: LocalBitGrid3D,
    cand_node_grid: Vec<u32>,
    cluster_queue_scratch: Vec<u32>,
    cluster_members_scratch: Vec<u32>,
    cluster_tracks: Vec<ClusterTrack>,
    last_dynamic_clusters: Vec<LtDynamicCluster>,
    last_cluster_update_s: f64,
    next_cluster_id: u32,
    last_sensor_origin: LtSensorOrigin,
    pub last_points_scratch: Vec<f32>,
    pub last_clusters_scratch: Vec<LtDynamicCluster>,
    pub last_volumes_scratch: Vec<LtPredictedVolume>,
}

impl MotionLayer {
    pub fn new(config: LtMotionLayerConfig) -> Self {
        let mut layer = Self {
            config: LtMotionLayerConfig::default(),
            inv_voxel_size: 1.0 / 0.08,
            inflation_steps: 0,
            inflation_offsets: Vec::new(),
            hit_cells: FlatVoxelMap::default(),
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
            current_hit_packed: Vec::new(),
            current_hit_indices: Vec::new(),
            hit_entries_compacted: false,
            current_hit_overflow: Vec::new(),
            ray_scratch: Vec::new(),
            hit_dilated_grid: LocalBitGrid3D::default(),
            free_seen_grid: LocalBitGrid3D::default(),
            free_keys_scratch: Vec::new(),
            current_dynamic_keys: FlatVoxelSet::default(),
            candidate_nodes_scratch: Vec::new(),
            candidate_index_scratch: FlatVoxelMap::default(),
            candidate_grid: LocalBitGrid3D::default(),
            cand_node_grid: Vec::new(),
            cluster_queue_scratch: Vec::new(),
            cluster_members_scratch: Vec::new(),
            cluster_tracks: Vec::new(),
            last_dynamic_clusters: Vec::new(),
            last_cluster_update_s: -1.0,
            next_cluster_id: 1,
            last_sensor_origin: LtSensorOrigin::default(),
            last_points_scratch: Vec::new(),
            last_clusters_scratch: Vec::new(),
            last_volumes_scratch: Vec::new(),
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
                        self.inflation_offsets
                            .push(InflationOffset { ix, iy, dx_m, dy_m });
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

    #[inline]
    fn mark_hit(
        &mut self,
        key: VoxelKey,
        x: f32,
        y: f32,
        z: f32,
        height: f32,
        dyn_h: f32,
        stamp_s: f64,
        last_packed: &mut u64,
        last_entry_idx: &mut u32,
    ) {
        let packable = can_pack_key(key);
        let packed = if packable { pack_key(key) } else { EMPTY_PACKED_KEY };
        let (cell, entry_idx, inserted) = if packable && packed == *last_packed {
            (&mut self.hit_cells.entries[*last_entry_idx as usize].value, *last_entry_idx, false)
        } else if packable {
            let (eidx, ins) = self.hit_cells.emplace_packed_index(packed, Cell::default());
            *last_packed = packed;
            *last_entry_idx = eidx;
            (&mut self.hit_cells.entries[eidx as usize].value, eidx, ins)
        } else {
            let (c, ins) = self.hit_cells.emplace(key, Cell::default());
            (c, u32::MAX, ins)
        };
        if inserted {
            let prior = if packable {
                self.free_cells.take_if_present_packed(packed)
            } else {
                self.free_cells.take_if_present(key)
            };
            if let Some(prior) = prior {
                cell.last_free_s = prior.last_free_s;
                cell.free_frames = prior.free_frames;
                cell.free_observations = prior.free_frames;
                cell.state = CellState::Free;
            }
        }
        let new_hit_frame = !same_frame(cell.last_hit_s, stamp_s);
        if new_hit_frame {
            if packable {
                self.current_hit_packed.push(packed);
                self.current_hit_indices.push(entry_idx);
            } else {
                self.current_hit_overflow.push(key);
            }
            if cell.free_observations > 0 && !is_obstacle(cell.state) {
                cell.entered_free_space_s = stamp_s;
            }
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
        cell.last_update_s = stamp_s;
        cell.hits = (cell.hits + 1).min(1_000_000);
        if new_hit_frame {
            cell.hit_frames = (cell.hit_frames + 1).min(1_000_000);
        }
        cell.free_frames = 0;
        cell.state = if cell.hit_frames >= self.config.static_min_frames {
            CellState::Static
        } else {
            CellState::Occupied
        };
    }

    #[inline]
    fn mark_free_packed(&mut self, packed: u64, stamp_s: f64) {
        let Some(cell) = self.hit_cells.find_packed_mut(packed) else {
            self.free_cells.mark_free_packed(packed, stamp_s);
            return;
        };
        Self::apply_free_to_hit_cell(&self.config, &mut self.stats, cell, stamp_s);
    }

    fn mark_free(&mut self, key: VoxelKey, stamp_s: f64) {
        if can_pack_key(key) {
            self.mark_free_packed(pack_key(key), stamp_s);
            return;
        }
        let Some(cell) = self.hit_cells.find_mut(key) else {
            self.free_cells.mark_free(key, stamp_s);
            return;
        };
        Self::apply_free_to_hit_cell(&self.config, &mut self.stats, cell, stamp_s);
    }

    #[inline]
    fn apply_free_to_hit_cell(
        config: &LtMotionLayerConfig,
        stats: &mut LtMotionLayerStats,
        cell: &mut Cell,
        stamp_s: f64,
    ) {
        let had_obstacle = is_obstacle(cell.state);
        if !same_frame(cell.last_free_s, stamp_s) {
            cell.free_frames = (cell.free_frames + 1).min(1_000_000);
            cell.free_observations = (cell.free_observations + 1).min(1_000_000);
        }
        cell.last_free_s = stamp_s;
        cell.last_update_s = stamp_s;
        if cell.hits <= 0 {
            cell.state = CellState::Free;
            return;
        }
        if same_frame(cell.last_hit_s, stamp_s) {
            return;
        }
        let required_free = if cell.state == CellState::Static {
            config.static_free_min_frames
        } else {
            config.free_min_frames
        };
        if cell.free_frames >= required_free && cell.last_free_s >= cell.last_hit_s {
            cell.state = CellState::Cleared;
            if had_obstacle {
                stats.ray_cleared_cells += 1;
            }
        }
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
        self.current_hit_packed.clear();
        self.current_hit_indices.clear();
        self.hit_entries_compacted = false;
        self.current_hit_overflow.clear();
        self.current_dynamic_keys.clear();
        self.current_stamp_s = stamp_s;
        self.hit_cells.reserve(self.hit_cells.size() + count);
        let mut last_packed = EMPTY_PACKED_KEY;
        let mut last_entry_idx = 0u32;
        for i in 0..count {
            let base = i * 4;
            let x = xyzh[base];
            let y = xyzh[base + 1];
            let z = xyzh[base + 2];
            let height = xyzh[base + 3];
            if !x.is_finite() || !y.is_finite() || !z.is_finite() || !height.is_finite() {
                continue;
            }
            let key = self.make_key(x, y, z);
            self.mark_hit(
                key,
                x,
                y,
                z,
                height,
                height,
                stamp_s,
                &mut last_packed,
                &mut last_entry_idx,
            );
        }
        self.prune(stamp_s);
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

        self.hit_cells.reserve(self.hit_cells.size() + count);
        let mut last_packed = EMPTY_PACKED_KEY;
        let mut last_entry_idx = 0u32;
        for i in 0..count {
            let base = i * 4;
            let x = xyzh[base];
            let y = xyzh[base + 1];
            let z = xyzh[base + 2];
            let height = xyzh[base + 3];
            if !x.is_finite() || !y.is_finite() || !z.is_finite() || !height.is_finite() {
                continue;
            }
            let key = self.make_key(x, y, z);
            let dyn_h = dynamic_heights
                .and_then(|dh| dh.get(i).copied())
                .unwrap_or(height);
            self.mark_hit(
                key,
                x,
                y,
                z,
                height,
                dyn_h,
                stamp_s,
                &mut last_packed,
                &mut last_entry_idx,
            );
        }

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

            // Single scan over clearing rays: validate, normalize once, and cache unit directions.
            let mut i = 0usize;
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
                let clear_range = max_range.min(range - voxel_size);
                if clear_range <= 0.0 {
                    continue;
                }
                let inv_range = 1.0 / range;
                let ux = dx * inv_range;
                let uy = dy * inv_range;
                let uz = dz * inv_range;
                if use_window {
                    let fk_x = ((origin.x + ux * clear_range) * inv_voxel).floor() as i32;
                    let fk_y = ((origin.y + uy * clear_range) * inv_voxel).floor() as i32;
                    let fk_z = ((origin.z + uz * clear_range) * inv_voxel).floor() as i32;
                    min_rx = min_rx.min(fk_x.clamp(min_allowed_x, max_allowed_x));
                    max_rx = max_rx.max(fk_x.clamp(min_allowed_x, max_allowed_x));
                    min_ry = min_ry.min(fk_y.clamp(min_allowed_y, max_allowed_y));
                    max_ry = max_ry.max(fk_y.clamp(min_allowed_y, max_allowed_y));
                    min_rz = min_rz.min(fk_z.clamp(min_allowed_z, max_allowed_z));
                    max_rz = max_rz.max(fk_z.clamp(min_allowed_z, max_allowed_z));
                }
                self.ray_scratch.push([ux, uy, uz, clear_range]);
            }

            if use_window {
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

                let stamp_hit = |grid: &mut LocalBitGrid3D, hk: VoxelKey| {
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
                    let bx1_end = ((dx1 - (win_x0 as i64)) as usize) + 1;
                    for z in (dz0 as i32)..=(dz1 as i32) {
                        let z_off = ((z - win_z0) as usize) * grid.stride_z;
                        for y in (dy0 as i32)..=(dy1 as i32) {
                            let row = z_off + ((y - win_y0) as usize) * grid.stride_y;
                            grid.set_range(row + bx0, row + bx1_end);
                        }
                    }
                };

                for &packed in &self.current_hit_packed {
                    stamp_hit(&mut self.hit_dilated_grid, unpack_key(packed));
                }
                for &overflow_key in &self.current_hit_overflow {
                    stamp_hit(&mut self.hit_dilated_grid, overflow_key);
                }
            }

            // Phase 1: exact f64 voxel-space ray marching into L1/L2-hot free_seen_grid
            // with register-buffered 64-bit word flush (zero Q32.32 truncation drift).
            let orig_vx = origin.x * inv_voxel;
            let orig_vy = origin.y * inv_voxel;
            let orig_vz = origin.z * inv_voxel;
            let step_vox = step * inv_voxel;
            let ray_count = self.ray_scratch.len();
            let wx0 = self.free_seen_grid.x0;
            let wy0 = self.free_seen_grid.y0;
            let wz0 = self.free_seen_grid.z0;
            let wsx = self.free_seen_grid.sx;
            let wsy = self.free_seen_grid.sy;
            let wsz = self.free_seen_grid.sz;
            let stride_y = self.free_seen_grid.stride_y;
            let stride_z = self.free_seen_grid.stride_z;
            for ri in 0..ray_count {
                let [ux, uy, uz, clear_range] = self.ray_scratch[ri];
                if clear_range <= voxel_size {
                    continue;
                }
                let sx0 = orig_vx + ux;
                let sy0 = orig_vy + uy;
                let sz0 = orig_vz + uz;
                let dfx = ux * step_vox;
                let dfy = uy * step_vox;
                let dfz = uz * step_vox;
                let est_steps = (((clear_range - voxel_size) / step).ceil() as usize).max(1);
                let ex0 = sx0 + dfx * (est_steps as f64);
                let ey0 = sy0 + dfy * (est_steps as f64);
                let ez0 = sz0 + dfz * (est_steps as f64);

                let start_in = use_window
                    && self.free_seen_grid.contains(
                        sx0.floor() as i32,
                        sy0.floor() as i32,
                        sz0.floor() as i32,
                    );
                let end_in = start_in
                    && self.free_seen_grid.contains(
                        ex0.floor() as i32,
                        ey0.floor() as i32,
                        ez0.floor() as i32,
                    );

                if end_in {
                    // Exact f64 stepping matching reference `while r < clear_range` with
                    // register-buffered 64-bit word flush inside the L1/L2-hot window.
                    let mut fx = sx0;
                    let mut fy = sy0;
                    let mut fz = sz0;
                    let mut r = voxel_size;
                    let mut cur_wi = usize::MAX;
                    let mut cur_bits = 0u64;
                    let words = &mut self.free_seen_grid.words;
                    let sx_lim = wsx as u32;
                    let sy_lim = wsy as u32;
                    let sz_lim = wsz as u32;
                    while r < clear_range {
                        let lx = (fx.floor() as i32 - wx0) as u32;
                        let ly = (fy.floor() as i32 - wy0) as u32;
                        let lz = (fz.floor() as i32 - wz0) as u32;
                        fx += dfx;
                        fy += dfy;
                        fz += dfz;
                        r += step;
                        if lx < sx_lim && ly < sy_lim && lz < sz_lim {
                            let bit =
                                (lz as usize) * stride_z + (ly as usize) * stride_y + (lx as usize);
                            let wi = bit >> 6;
                            let m = 1u64 << (bit & 63);
                            if wi != cur_wi {
                                if cur_wi != usize::MAX {
                                    let w = words[cur_wi];
                                    if (w & cur_bits) != cur_bits {
                                        words[cur_wi] = w | cur_bits;
                                    }
                                }
                                cur_wi = wi;
                                cur_bits = m;
                            } else {
                                cur_bits |= m;
                            }
                        }
                    }
                    if cur_wi != usize::MAX {
                        let w = words[cur_wi];
                        if (w & cur_bits) != cur_bits {
                            words[cur_wi] = w | cur_bits;
                        }
                    }
                    continue;
                }

                let mut fx = sx0;
                let mut fy = sy0;
                let mut fz = sz0;
                let mut prev_kx = i32::MIN;
                let mut prev_ky = i32::MIN;
                let mut prev_kz = i32::MIN;
                let mut r = voxel_size;
                while r < clear_range {
                    let kx = fx.floor() as i32;
                    let ky = fy.floor() as i32;
                    let kz = fz.floor() as i32;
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
                    } else {
                        self.free_keys_scratch.push(VoxelKey {
                            x: kx,
                            y: ky,
                            z: kz,
                        });
                    }
                }
            }

            // Phase 2: word-level ANDN mask (64 voxels/op) against dilated current-frame hits,
            // then bulk-mark unmasked free voxels.
            if use_window {
                let n_words = self.free_seen_grid.words.len();
                let sx = self.free_seen_grid.sx as usize;
                let sy = self.free_seen_grid.sy as usize;
                let x0 = self.free_seen_grid.x0;
                let y0 = self.free_seen_grid.y0;
                let z0 = self.free_seen_grid.z0;
                let mut last_bit = 0usize;
                let mut kx = 0usize;
                let mut ky = 0usize;
                let mut kz = 0usize;
                let mut packed_yz = ((((y0 as i64) + PACKED_BIAS) as u64) << 21)
                    | (((z0 as i64) + PACKED_BIAS) as u64);
                let x0_biased = (x0 as i64 + PACKED_BIAS) as u64;
                for wi in 0..n_words {
                    let w_seen = self.free_seen_grid.words[wi];
                    if w_seen == 0 {
                        continue;
                    }
                    self.stats.raycast_voxels += w_seen.count_ones() as usize;
                    let mut w_free = w_seen & !self.hit_dilated_grid.words[wi];
                    let base_bit = wi << 6;
                    while w_free != 0 {
                        let tz = w_free.trailing_zeros() as usize;
                        w_free &= w_free - 1;
                        let bit = base_bit + tz;
                        kx += bit - last_bit;
                        last_bit = bit;
                        if kx >= sx {
                            if kx < sx * 2 {
                                kx -= sx;
                                ky += 1;
                                if ky >= sy {
                                    ky -= sy;
                                    kz += 1;
                                }
                            } else {
                                let dy = kx / sx;
                                kx -= dy * sx;
                                ky += dy;
                                if ky >= sy {
                                    let dz = ky / sy;
                                    ky -= dz * sy;
                                    kz += dz;
                                }
                            }
                            packed_yz = ((((y0 + ky as i32) as i64 + PACKED_BIAS) as u64) << 21)
                                | (((z0 + kz as i32) as i64 + PACKED_BIAS) as u64);
                        }
                        let packed = ((x0_biased + kx as u64) << 42) | packed_yz;
                        self.mark_free_packed(packed, stamp_s);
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
        if self.hit_cells.erase_if(|cell| {
            let age_source = if matches!(cell.state, CellState::Free | CellState::Cleared) {
                cell.last_free_s
            } else {
                cell.last_hit_s
            };
            age_source >= 0.0 && now_s - age_source > decay_s
        }) {
            self.hit_entries_compacted = true;
        }
        self.free_cells.prune(now_s, decay_s);
        self.refresh_stats();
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
            if self.config.decay_s > 0.0
                && free_cell.last_free_s >= 0.0
                && now_s - free_cell.last_free_s > self.config.decay_s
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
        self.free_seen_grid.clear();
        self.free_keys_scratch.clear();
        self.current_dynamic_keys.clear();
        self.candidate_nodes_scratch.clear();
        self.candidate_index_scratch.clear();
        self.candidate_grid.clear();
        self.cand_node_grid.clear();
        self.cluster_queue_scratch.clear();
        self.cluster_members_scratch.clear();
        self.cluster_tracks.clear();
        self.last_dynamic_clusters.clear();
        self.last_points_scratch.clear();
        self.last_clusters_scratch.clear();
        self.last_volumes_scratch.clear();
        self.last_ray_clearing_s = -1.0;
        self.last_prune_s = -1.0;
        self.current_stamp_s = -1.0;
        self.last_cluster_update_s = -1.0;
        self.next_cluster_id = 1;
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

    #[inline]
    pub fn predicted_volumes(&self) -> &[LtPredictedVolume] {
        &self.last_volumes_scratch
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
        for entry in &self.hit_cells.entries {
            tally(&entry.value);
        }
        for cell in self.hit_cells.overflow.values() {
            tally(cell);
        }
        self.stats = s;
    }
}

