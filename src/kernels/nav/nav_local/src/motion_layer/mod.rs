//! Real-time 3D LiDAR dynamic obstacle engine (`MotionLayer`).

use std::collections::{HashSet, VecDeque};
use std::f64::consts::{FRAC_1_SQRT_2, PI};

mod clusters;
mod maps;
#[cfg(test)]
mod tests;

use maps::*;

pub const DYNAMIC_PREDICTION_HORIZON_S: f64 = 1.0;

const MAX_PREDICTED_CLUSTERS: usize = 32;
const MAX_RAY_WINDOW_HALF_XY: i32 = 192;
const MAX_RAY_WINDOW_HALF_Z: i32 = 48;
const SAFE_WINDOW_COORD_LIMIT: i32 = 1_000_000;
const PRUNE_INTERVAL_S: f64 = 0.05;

const C22: f64 = 0.9238795325112867;
const S22: f64 = 0.3826834323650898;
const SUPPORT_DIRECTIONS: [[f64; 2]; 16] = [
    [1.0, 0.0], [C22, S22], [FRAC_1_SQRT_2, FRAC_1_SQRT_2], [S22, C22],
    [0.0, 1.0], [-S22, C22], [-FRAC_1_SQRT_2, FRAC_1_SQRT_2], [-C22, S22],
    [-1.0, 0.0], [-C22, -S22], [-FRAC_1_SQRT_2, -FRAC_1_SQRT_2], [-S22, -C22],
    [0.0, -1.0], [S22, -C22], [FRAC_1_SQRT_2, -FRAC_1_SQRT_2], [C22, -S22],
];

#[derive(Clone, Copy, Debug)]
pub struct LtMotionLayerConfig {
    pub voxel_size_m: f64,
    pub decay_s: f64,
    pub ray_clear_max_range_m: f64,
    pub ray_clearing_interval_s: f64,
    pub max_clearing_rays: usize,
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
            ray_clear_max_range_m: 3.5,
            ray_clearing_interval_s: 0.0,
            max_clearing_rays: 512,
            static_min_frames: 3,
            free_min_frames: 2,
            static_free_min_frames: 4,
            dynamic_min_cells: 8,
            dynamic_free_min_frames: 3,
            dynamic_min_speed_mps: 0.25,
            dynamic_max_speed_mps: 5.00,
            dynamic_max_z_speed_mps: 0.75,
            dynamic_min_dir_cos: 0.30,
            dynamic_min_height_m: 0.10,
            dynamic_max_height_m: 2.20,
            dynamic_confirm_frames: 4,
            dynamic_track_ttl_s: 0.60,
            dynamic_match_distance_m: 0.65,
            ray_clearing_enabled: 1,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct LtSensorOrigin {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub valid: u8,
}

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
    Free = 1,
    Occupied = 2,
    Static = 3,
    Cleared = 4,
}

#[inline]
fn positive_or(value: f64, fallback: f64) -> f64 {
    if value.is_finite() && value > 0.0 { value } else { fallback }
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

#[derive(Clone, Copy)]
struct Cell {
    last_hit_s: f64,
    last_free_s: f64,
    x: f32,
    y: f32,
    z: f32,
    height: f32,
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

#[derive(Clone, Copy, Default)]
struct FreeHistSample {
    free: usize,
    strong: usize,
    total: usize,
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
    free_hist: [FreeHistSample; 3],
    free_hist_len: u8,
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
struct CandidateNode {
    key: VoxelKey,
    x: f32,
    y: f32,
    z: f32,
    height: f32,
    next_in_col: u32,
    strong_free: bool,
    entered_free_this_frame: bool,
}

#[derive(Clone, Copy)]
struct MotionIngestItem {
    packed: u64,
    h: u64,
    x: f32,
    y: f32,
    z: f32,
    height: f32,
}

#[derive(Clone)]
struct MotionIngestLane {
    buckets: [Vec<MotionIngestItem>; HIT_SHARDS],
}

impl MotionIngestLane {
    fn new() -> Self {
        Self {
            buckets: std::array::from_fn(|_| Vec::new()),
        }
    }
}

#[derive(Clone, Default)]
struct MotionShardOut {
    hit_packed: Vec<u64>,
    free_hit_packed: Vec<u64>,
    taken_free_keys: Vec<VoxelKey>,
    dilate_bits: Vec<usize>,
}

#[derive(Clone)]
pub struct MotionLayer {
    config: LtMotionLayerConfig,
    inv_voxel_size: f64,
    hit_cells: ShardedVoxelMap<Cell>,
    free_cells: FreeVoxelMap,
    last_ray_clearing_s: f64,
    last_prune_s: f64,
    current_stamp_s: f64,
    current_stamp_repeated: bool,
    current_hit_packed: Vec<u64>,
    current_free_hit_packed: Vec<u64>,
    hit_cache_keys: Vec<u64>,
    hit_cache_vals: Vec<u64>,
    hit_cache_gen: u16,
    ingest_lanes: Vec<MotionIngestLane>,
    shard_out: [MotionShardOut; HIT_SHARDS],
    ray_worker_words: Vec<Vec<u64>>,
    ray_scratch: Vec<[f64; 4]>,
    hit_dilated_grid: LocalBitGrid3D,
    hit_raw_words: Vec<u64>,
    hit_z_buf: Vec<u64>,
    hit_tmp_plane: Vec<u64>,
    free_seen_grid: LocalBitGrid3D,
    free_keys_scratch: Vec<VoxelKey>,
    current_dynamic_keys: HashSet<VoxelKey>,
    candidate_nodes_scratch: Vec<CandidateNode>,
    col_z_mask: Vec<u128>,
    col_head: Vec<u32>,
    col_touched: Vec<u32>,
    seg_queue_scratch: Vec<(u16, u16, u128)>,
    cluster_members_scratch: Vec<u32>,
    rim_queue_scratch: Vec<(VoxelKey, u8, u8)>,
    rim_pts_scratch: Vec<(f64, f64)>,
    cluster_tracks: Vec<ClusterTrack>,
    last_cluster_update_s: f64,
    next_cluster_id: u32,
    scan_frame_count: usize,
    sensor_min_elev_rad: f64,
    sensor_max_elev_rad: f64,
    observed_min_elev_rad: f64,
    observed_max_elev_rad: f64,
    last_sensor_origin: LtSensorOrigin,
    pub last_clusters_scratch: Vec<LtDynamicCluster>,
    last_clusters_keep: usize,
    last_observed_scratch: Vec<LtDynamicCluster>,
    last_observed_keep: usize,
    pub last_volumes_scratch: Vec<LtPredictedVolume>,
}

impl MotionLayer {
    pub fn new(mut config: LtMotionLayerConfig) -> Self {
        config.voxel_size_m = positive_or(config.voxel_size_m, 0.08);
        config.decay_s = config.decay_s.max(0.0);
        config.ray_clear_max_range_m = config.ray_clear_max_range_m.max(0.0);
        config.ray_clearing_interval_s = config.ray_clearing_interval_s.max(0.0);
        config.max_clearing_rays = config.max_clearing_rays.max(1);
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
        Self {
            inv_voxel_size: 1.0 / config.voxel_size_m,
            config,
            hit_cells: ShardedVoxelMap::default(),
            free_cells: FreeVoxelMap::default(),
            last_ray_clearing_s: -1.0,
            last_prune_s: -1.0,
            current_stamp_s: -1.0,
            current_stamp_repeated: false,
            current_hit_packed: Vec::new(),
            current_free_hit_packed: Vec::new(),
            hit_cache_keys: vec![0; 2048],
            hit_cache_vals: vec![0; 2048],
            hit_cache_gen: 0,
            ingest_lanes: Vec::new(),
            shard_out: std::array::from_fn(|_| MotionShardOut::default()),
            ray_worker_words: Vec::new(),
            ray_scratch: Vec::new(),
            hit_dilated_grid: LocalBitGrid3D::default(),
            hit_raw_words: Vec::new(),
            hit_z_buf: Vec::new(),
            hit_tmp_plane: Vec::new(),
            free_seen_grid: LocalBitGrid3D::default(),
            free_keys_scratch: Vec::new(),
            current_dynamic_keys: HashSet::new(),
            candidate_nodes_scratch: Vec::new(),
            col_z_mask: Vec::new(),
            col_head: Vec::new(),
            col_touched: Vec::new(),
            seg_queue_scratch: Vec::new(),
            cluster_members_scratch: Vec::new(),
            rim_queue_scratch: Vec::new(),
            rim_pts_scratch: Vec::new(),
            cluster_tracks: Vec::new(),
            last_cluster_update_s: -1.0,
            next_cluster_id: 1,
            scan_frame_count: 0,
            sensor_min_elev_rad: -7.0 * PI / 180.0,
            sensor_max_elev_rad: 52.0 * PI / 180.0,
            observed_min_elev_rad: f64::INFINITY,
            observed_max_elev_rad: f64::NEG_INFINITY,
            last_sensor_origin: LtSensorOrigin::default(),
            last_clusters_scratch: Vec::new(),
            last_clusters_keep: 0,
            last_observed_scratch: Vec::new(),
            last_observed_keep: 0,
            last_volumes_scratch: Vec::new(),
        }
    }

    #[inline(always)]
    fn make_key(&self, x: f32, y: f32, z: f32) -> VoxelKey {
        make_key_for_inv(x, y, z, self.inv_voxel_size)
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
        stamp_s: f64,
        static_min_frames: u32,
        decay_s: f64,
    ) -> bool {
        if let Some(prior) = prior_free {
            cell.last_free_s = prior.last_free_s;
            cell.free_frames = prior.free_frames;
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
        cell.hits = cell.hits.saturating_add(1).min(1_000_000);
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
        stamp_s: f64,
    ) -> (usize, usize) {
        let h = hash_packed_key_u64(packed);
        let sh = shard_from_hash(h);
        let (entry_idx, inserted) = self.hit_cells.shards[sh]
            .emplace_packed_index_hashed(packed, h, Cell::default);
        let prior = if inserted {
            self.free_cells.take_if_present(key)
        } else {
            None
        };
        let cell = &mut self.hit_cells.shards[sh].entries[entry_idx].value;
        let old_h = cell.height;
        let new_frame = Self::apply_hit_to_cell(
            cell,
            prior,
            x,
            y,
            z,
            height,
            stamp_s,
            self.config.static_min_frames,
            self.config.decay_s,
        );
        let dyn_min_h = self.config.dynamic_min_height_m;
        if new_frame {
            self.current_hit_packed.push(packed);
            if cell.had_free_obs && (cell.height as f64) >= dyn_min_h {
                self.current_free_hit_packed.push(packed);
            }
        } else if cell.had_free_obs
            && (old_h as f64) < dyn_min_h
            && (cell.height as f64) >= dyn_min_h
        {
            self.current_free_hit_packed.push(packed);
        }
        (sh, entry_idx)
    }

    fn mark_free(&mut self, key: VoxelKey, stamp_s: f64) {
        let Some(cell) = self.hit_cells.find_mut(key) else {
            self.free_cells.mark_free(key, stamp_s);
            return;
        };
        Self::apply_free_to_hit_cell(&self.config, cell, stamp_s);
    }

    #[inline]
    fn apply_free_to_hit_cell(config: &LtMotionLayerConfig, cell: &mut Cell, stamp_s: f64) {
        if cell.hits > 0 && same_frame(cell.last_hit_s, stamp_s) {
            return;
        }
        let had_obstacle = is_obstacle(cell.state);
        if !same_frame(cell.last_free_s, stamp_s) {
            cell.free_frames = (cell.free_frames + 1).min(1_000_000);
        }
        cell.last_free_s = stamp_s;
        let mark_free_obs = if cell.hits <= 0 {
            cell.state = CellState::Free;
            true
        } else {
            let required_free = if cell.state == CellState::Static {
                config.static_free_min_frames
            } else {
                config.free_min_frames
            };
            if cell.free_frames >= required_free && cell.last_free_s >= cell.last_hit_s {
                cell.state = CellState::Cleared;
                cell.hit_frames = 0;
                cell.hits = 0;
                true
            } else {
                !had_obstacle
            }
        };
        if mark_free_obs {
            cell.had_free_obs = true;
            if cell.free_frames >= 2 {
                cell.strong_free_obs = true;
            }
        }
    }

    #[inline]
    fn count_hit_cells_box(
        &self,
        base: VoxelKey,
        dx_r: std::ops::RangeInclusive<i32>,
        dy_r: std::ops::RangeInclusive<i32>,
        dz_r: std::ops::RangeInclusive<i32>,
        stop_at: usize,
        mut pred: impl FnMut(&Cell) -> bool,
    ) -> usize {
        let mut count = 0usize;
        for dz in dz_r {
            for dy in dy_r.clone() {
                for dx in dx_r.clone() {
                    if self
                        .hit_cells
                        .find(VoxelKey { x: base.x + dx, y: base.y + dy, z: base.z + dz })
                        .is_some_and(&mut pred)
                    {
                        count += 1;
                        if count >= stop_at {
                            return count;
                        }
                    }
                }
            }
        }
        count
    }

    fn has_neighbor_hit(&self, key: VoxelKey) -> bool {
        let stamp_s = self.current_stamp_s;
        self.count_hit_cells_box(key, -1..=1, -1..=1, -1..=1, 1, |c| {
            same_frame(c.last_hit_s, stamp_s)
        }) > 0
    }

    fn ingest_hits(&mut self, xyzh: &[f32], count: usize, stamp_s: f64) {
        let inv_voxel = self.inv_voxel_size;
        let dyn_min_h = self.config.dynamic_min_height_m;
        let n_threads = crate::worker_pool::worker_threads();
        if n_threads > 1 && count >= 4_096 {
            let n_lanes = n_threads.min(4);
            while self.ingest_lanes.len() < n_lanes {
                self.ingest_lanes.push(MotionIngestLane::new());
            }
            let chunk_pts = count.div_ceil(n_lanes);
            let lanes = &mut self.ingest_lanes[..n_lanes];
            crate::worker_pool::parallel_for_lanes(lanes, |li, _, lane| {
                for b in &mut lane.buckets {
                    b.clear();
                }
                let p0 = li * chunk_pts;
                let p1 = (p0 + chunk_pts).min(count);
                for i in p0..p1 {
                    let base = i * 4;
                    let (x, y, z, height) =
                        (xyzh[base], xyzh[base + 1], xyzh[base + 2], xyzh[base + 3]);
                    if !x.is_finite() || !y.is_finite() || !z.is_finite() || !height.is_finite() {
                        continue;
                    }
                    let key = make_key_for_inv(x, y, z, inv_voxel);
                    if !can_pack_key(key) {
                        continue;
                    }
                    let packed = pack_key(key);
                    let h = hash_packed_key_u64(packed);
                    let sh = shard_from_hash(h);
                    lane.buckets[sh].push(MotionIngestItem { packed, h, x, y, z, height });
                }
            });

            let lanes_ro: &[MotionIngestLane] = &self.ingest_lanes[..n_lanes];
            let free_ro = &self.free_cells;
            let static_min_frames = self.config.static_min_frames;
            let decay_s = self.config.decay_s;
            let mut shard_jobs: Vec<(usize, &mut FlatVoxelMap<Cell>, &mut MotionShardOut)> = self
                .hit_cells
                .shards
                .iter_mut()
                .zip(self.shard_out.iter_mut())
                .enumerate()
                .map(|(sh, (s, o))| (sh, s, o))
                .collect();
            crate::worker_pool::parallel_for_lanes(
                &mut shard_jobs,
                |_, _, (sh, shard, out)| {
                    let sh_idx = *sh;
                    out.hit_packed.clear();
                    out.free_hit_packed.clear();
                    out.taken_free_keys.clear();
                    let (mut prev_packed, mut prev_idx) = (u64::MAX, usize::MAX);
                    for lane in lanes_ro {
                        for item in &lane.buckets[sh_idx] {
                            if item.packed == prev_packed && prev_idx != usize::MAX {
                                let cell = &mut shard.entries[prev_idx].value;
                                let old_h = cell.height;
                                if item.height > old_h {
                                    (cell.x, cell.y, cell.z, cell.height) =
                                        (item.x, item.y, item.z, item.height);
                                    if cell.had_free_obs
                                        && (old_h as f64) < dyn_min_h
                                        && (item.height as f64) >= dyn_min_h
                                    {
                                        out.free_hit_packed.push(item.packed);
                                    }
                                }
                                cell.hits = (cell.hits + 1).min(1_000_000);
                                continue;
                            }
                            let (entry_idx, inserted) =
                                shard.emplace_packed_index_hashed(item.packed, item.h, Cell::default);
                            let prior = if inserted {
                                let key = unpack_key(item.packed);
                                let p = free_ro.find(key);
                                if p.is_some() {
                                    out.taken_free_keys.push(key);
                                }
                                p
                            } else {
                                None
                            };
                            let cell = &mut shard.entries[entry_idx].value;
                            let old_h = cell.height;
                            let new_frame = Self::apply_hit_to_cell(
                                cell,
                                prior,
                                item.x,
                                item.y,
                                item.z,
                                item.height,
                                stamp_s,
                                static_min_frames,
                                decay_s,
                            );
                            if new_frame {
                                out.hit_packed.push(item.packed);
                                if cell.had_free_obs && (cell.height as f64) >= dyn_min_h {
                                    out.free_hit_packed.push(item.packed);
                                }
                            } else if cell.had_free_obs
                                && (old_h as f64) < dyn_min_h
                                && (cell.height as f64) >= dyn_min_h
                            {
                                out.free_hit_packed.push(item.packed);
                            }
                            (prev_packed, prev_idx) = (item.packed, entry_idx);
                        }
                    }
                },
            );

            for out in &self.shard_out {
                self.current_hit_packed.extend_from_slice(&out.hit_packed);
                self.current_free_hit_packed.extend_from_slice(&out.free_hit_packed);
                for &key in &out.taken_free_keys {
                    let _ = self.free_cells.take_if_present(key);
                }
            }
            return;
        }

        const CACHE_SIZE: usize = 2048;
        const CACHE_MASK: usize = CACHE_SIZE - 1;
        self.hit_cache_gen = self.hit_cache_gen.wrapping_add(1);
        if self.hit_cache_gen == 0 {
            self.hit_cache_vals.fill(0);
            self.hit_cache_gen = 1;
        }
        let gen_hi = (self.hit_cache_gen as u64) << 48;
        let (mut prev_packed, mut prev_sh, mut prev_idx) = (u64::MAX, 0usize, 0usize);
        for i in 0..count {
            let base = i * 4;
            let (x, y, z, height) = (xyzh[base], xyzh[base + 1], xyzh[base + 2], xyzh[base + 3]);
            if !x.is_finite() || !y.is_finite() || !z.is_finite() || !height.is_finite() {
                continue;
            }
            let key = make_key_for_inv(x, y, z, inv_voxel);
            if !can_pack_key(key) {
                continue;
            }
            let packed = pack_key(key);
            let slot = ((packed ^ (packed >> 19) ^ (packed >> 38)) as usize) & CACHE_MASK;
            let cached = if packed == prev_packed {
                Some((prev_sh, prev_idx))
            } else {
                let cv = self.hit_cache_vals[slot];
                if (cv & 0xFFFF_0000_0000_0000) == gen_hi && self.hit_cache_keys[slot] == packed {
                    Some((((cv >> 32) & 0xFFFF) as usize, (cv as u32) as usize))
                } else {
                    None
                }
            };
            if let Some((sh, eidx)) = cached {
                let cell = &mut self.hit_cells.shards[sh].entries[eidx].value;
                let old_h = cell.height;
                if height > old_h {
                    (cell.x, cell.y, cell.z, cell.height) = (x, y, z, height);
                    if cell.had_free_obs
                        && (old_h as f64) < dyn_min_h
                        && (height as f64) >= dyn_min_h
                    {
                        self.current_free_hit_packed.push(packed);
                    }
                }
                cell.hits = (cell.hits + 1).min(1_000_000);
                (prev_packed, prev_sh, prev_idx) = (packed, sh, eidx);
                continue;
            }
            let (sh, entry_idx) = self.mark_hit_packed(key, packed, x, y, z, height, stamp_s);
            self.hit_cache_keys[slot] = packed;
            self.hit_cache_vals[slot] = gen_hi | ((sh as u64) << 32) | (entry_idx as u64);
            (prev_packed, prev_sh, prev_idx) = (packed, sh, entry_idx);
        }
    }

    pub fn update_from_scan(
        &mut self,
        origin: LtSensorOrigin,
        xyzh: &[f32],
        stamp_s: f64,
        _dynamic_heights: Option<&[f32]>,
    ) {
        if origin.valid != 0 && origin.x.is_finite() && origin.y.is_finite() && origin.z.is_finite()
        {
            self.last_sensor_origin = origin;
        }
        let count = xyzh.len() / 4;
        self.current_stamp_repeated = same_frame(self.current_stamp_s, stamp_s);
        self.current_hit_packed.clear();
        self.current_free_hit_packed.clear();
        self.current_dynamic_keys.clear();
        self.current_stamp_s = stamp_s;
        if count == 0 {
            self.prune(stamp_s);
            return;
        }

        self.ingest_hits(xyzh, count, stamp_s);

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
            let (min_allowed_x, max_allowed_x) = (origin_key.x - cap_xy, origin_key.x + cap_xy);
            let (min_allowed_y, max_allowed_y) = (origin_key.y - cap_xy, origin_key.y + cap_xy);
            let (min_allowed_z, max_allowed_z) = (origin_key.z - cap_z, origin_key.z + cap_z);
            let (mut min_rx, mut max_rx) = (origin_key.x, origin_key.x);
            let (mut min_ry, mut max_ry) = (origin_key.y, origin_key.y);
            let (mut min_rz, mut max_rz) = (origin_key.z, origin_key.z);

            self.scan_frame_count = self.scan_frame_count.wrapping_add(1);
            let (mut min_uz, mut max_uz) = (f64::INFINITY, f64::NEG_INFINITY);
            let mut i = if ray_stride > 1 { self.scan_frame_count % ray_stride } else { 0 };
            while i < count {
                let base = i * 4;
                let (ex, ey, ez, eh) = (xyzh[base], xyzh[base + 1], xyzh[base + 2], xyzh[base + 3]);
                i += ray_stride;
                if !ex.is_finite() || !ey.is_finite() || !ez.is_finite() || !eh.is_finite() || max_range <= 0.0 {
                    continue;
                }
                let (dx, dy, dz) = ((ex as f64) - origin.x, (ey as f64) - origin.y, (ez as f64) - origin.z);
                let range = (dx * dx + dy * dy + dz * dz).sqrt();
                if !range.is_finite() || range <= voxel_size {
                    continue;
                }
                let inv_range = 1.0 / range;
                let (ux, uy, uz) = (dx * inv_range, dy * inv_range, dz * inv_range);
                min_uz = min_uz.min(uz);
                max_uz = max_uz.max(uz);
                let backoff = if (eh as f64) < 0.60 && dz < -0.50 && uz < -0.04 && range > 3.0 {
                    (1.5 * voxel_size / (-uz)).min(0.35 * range).min(2.5).max(voxel_size)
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
                let min_elev = min_uz.clamp(-1.0, 1.0).asin();
                let max_elev = max_uz.clamp(-1.0, 1.0).asin();
                self.sensor_min_elev_rad = self.sensor_min_elev_rad.min(min_elev);
                self.sensor_max_elev_rad = self.sensor_max_elev_rad.max(max_elev);
                self.observed_min_elev_rad = self.observed_min_elev_rad.min(min_elev);
                self.observed_max_elev_rad = self.observed_max_elev_rad.max(max_elev);
            }

            if use_window {
                self.free_cells.prepare_ring(origin_key, cap_xy, cap_z);
                let win_x0 = (min_rx - 1).max(min_allowed_x);
                let win_x1 = (max_rx + 1).min(max_allowed_x);
                let win_y0 = (min_ry - 1).max(min_allowed_y);
                let win_y1 = (max_ry + 1).min(max_allowed_y);
                let win_z0 = (min_rz - 1).max(min_allowed_z);
                let win_z1 = (max_rz + 1).min(max_allowed_z);

                self.hit_dilated_grid.reset(win_x0, win_x1, win_y0, win_y1, win_z0, win_z1);
                self.free_seen_grid.reset(win_x0, win_x1, win_y0, win_y1, win_z0, win_z1);

                let row_words = self.hit_dilated_grid.row_words;
                let sy_u = self.hit_dilated_grid.sy as usize;
                let sz_u = self.hit_dilated_grid.sz as usize;
                let plane_words = row_words * sy_u;
                let total_words = plane_words * sz_u;
                if self.hit_raw_words.len() < total_words {
                    self.hit_raw_words.resize(total_words, 0);
                }
                let raw_words = &mut self.hit_raw_words[..total_words];
                if self.hit_tmp_plane.len() < plane_words {
                    self.hit_tmp_plane.resize(plane_words, 0);
                }
                let mut z_has_raw = [0u64; 2];
                debug_assert!(sz_u <= 128);

                let dilated_words = self.hit_dilated_grid.words.as_mut_slice();
                let (sx_u64, sy_u64, sz_u64) = (self.hit_dilated_grid.sx as u64, sy_u as u64, sz_u as u64);
                for &packed in &self.current_hit_packed {
                    let hk = unpack_key(packed);
                    let lx = (hk.x as i64 - win_x0 as i64) as u64;
                    let ly = (hk.y as i64 - win_y0 as i64) as u64;
                    let lz = (hk.z as i64 - win_z0 as i64) as u64;
                    if lx < sx_u64 && ly < sy_u64 && lz < sz_u64 {
                        let (lxu, lzu) = (lx as usize, lz as usize);
                        raw_words[lzu * plane_words + (ly as usize) * row_words + (lxu >> 6)] |=
                            1u64 << (lxu & 63);
                        z_has_raw[lzu >> 6] |= 1u64 << (lzu & 63);
                    } else {
                        let dx0 = (win_x0 as i64).max((hk.x as i64) - 1);
                        let dx1 = (win_x1 as i64).min((hk.x as i64) + 1);
                        let dy0 = (win_y0 as i64).max((hk.y as i64) - 1);
                        let dy1 = (win_y1 as i64).min((hk.y as i64) + 1);
                        let dz0 = (win_z0 as i64).max((hk.z as i64) - 1);
                        let dz1 = (win_z1 as i64).min((hk.z as i64) + 1);
                        if dx0 <= dx1 && dy0 <= dy1 && dz0 <= dz1 {
                            let bx0 = (dx0 - (win_x0 as i64)) as usize;
                            let x_cnt = (dx1 - dx0 + 1) as u32;
                            let (wx, bo) = (bx0 >> 6, (bx0 & 63) as u32);
                            let mask = (1u64 << x_cnt) - 1;
                            let m0 = mask << bo;
                            let m1 = if bo + x_cnt > 64 { mask >> (64 - bo) } else { 0 };
                            for z in (dz0 as i32)..=(dz1 as i32) {
                                let z_w = ((z - win_z0) as usize) * plane_words + wx;
                                for y in (dy0 as i32)..=(dy1 as i32) {
                                    let w = z_w + ((y - win_y0) as usize) * row_words;
                                    dilated_words[w] |= m0;
                                    if m1 != 0 {
                                        dilated_words[w + 1] |= m1;
                                    }
                                }
                            }
                        }
                    }
                }

                // Separable SWAR 3x3x3 dilation: OR_Z -> dilate_X -> dilate_Y.
                let z_dil_dirty = [
                    z_has_raw[0] | (z_has_raw[0] << 1) | (z_has_raw[0] >> 1) | (z_has_raw[1] << 63),
                    z_has_raw[1] | (z_has_raw[1] << 1) | (z_has_raw[1] >> 1) | (z_has_raw[0] >> 63),
                ];
                if self.hit_z_buf.len() < plane_words {
                    self.hit_z_buf.resize(plane_words, 0);
                }
                let z_buf = &mut self.hit_z_buf[..plane_words];
                let x_buf = &mut self.hit_tmp_plane[..plane_words];
                for nz in 0..sz_u {
                    if (z_dil_dirty[nz >> 6] & (1u64 << (nz & 63))) == 0 {
                        continue;
                    }
                    let mut first = true;
                    for lz in nz.saturating_sub(1)..=(nz + 1).min(sz_u - 1) {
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
                        continue;
                    }
                    for ly in 0..sy_u {
                        let r = ly * row_words;
                        for k in 0..row_words {
                            let a = z_buf[r + k];
                            let prev = if k > 0 { z_buf[r + k - 1] >> 63 } else { 0 };
                            let next = if k + 1 < row_words { z_buf[r + k + 1] << 63 } else { 0 };
                            x_buf[r + k] = a | (a << 1) | (a >> 1) | prev | next;
                        }
                    }
                    let dst_slice = &mut dilated_words[nz * plane_words..(nz + 1) * plane_words];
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
                }
                // Clear only the Z-slices written this frame so `hit_raw_words` stays all-zero.
                for (wi, &mask) in z_has_raw.iter().enumerate() {
                    let mut m = mask;
                    while m != 0 {
                        let lz = (wi << 6) + m.trailing_zeros() as usize;
                        m &= m - 1;
                        raw_words[lz * plane_words..(lz + 1) * plane_words].fill(0);
                    }
                }
            }

            // Phase 1: ray marching into L1/L2-hot free_seen_grid.
            let (orig_vx, orig_vy, orig_vz) = (origin.x * inv_voxel, origin.y * inv_voxel, origin.z * inv_voxel);
            let step_vox = step * inv_voxel;
            let inv_step = 1.0 / step;
            let (win_x0_f, win_y0_f, win_z0_f) = (
                self.free_seen_grid.x0 as f64,
                self.free_seen_grid.y0 as f64,
                self.free_seen_grid.z0 as f64,
            );
            let (win_sx_lim, win_sy_lim, win_sz_lim) = (
                (self.free_seen_grid.sx as f64) - 1e-4,
                (self.free_seen_grid.sy as f64) - 1e-4,
                (self.free_seen_grid.sz as f64) - 1e-4,
            );
            let (stride_y, stride_z) = (self.free_seen_grid.stride_y, self.free_seen_grid.stride_z);
            let sz_grid = self.free_seen_grid.sz.max(0) as usize;
            let mut free_z_dirty = [0u64; 2];

            let n_rays = self.ray_scratch.len();
            let n_ray_threads = crate::worker_pool::worker_threads();
            if use_window && n_ray_threads > 1 && n_rays >= 1_024 {
                let n_lanes = n_ray_threads.min(4);
                let grid_words_len = self.free_seen_grid.words.len();
                let need_extra = n_lanes - 1;
                while self.ray_worker_words.len() < need_extra {
                    self.ray_worker_words.push(Vec::new());
                }
                for buf in &mut self.ray_worker_words[..need_extra] {
                    if buf.len() < grid_words_len {
                        buf.resize(grid_words_len, 0);
                    } else {
                        buf.truncate(grid_words_len);
                    }
                    buf.fill(0);
                }
                let rays_ro: &[[f64; 4]] = &self.ray_scratch;
                let ray_chunk = n_rays.div_ceil(n_lanes);
                let mut r_lanes: Vec<(usize, &mut [u64], [u64; 2], Vec<usize>)> =
                    Vec::with_capacity(n_lanes);
                r_lanes.push((0, self.free_seen_grid.words.as_mut_slice(), [0u64; 2], Vec::new()));
                for (i, buf) in self.ray_worker_words[..need_extra].iter_mut().enumerate() {
                    r_lanes.push((i + 1, buf.as_mut_slice(), [0u64; 2], Vec::new()));
                }
                crate::worker_pool::parallel_for_lanes(
                    &mut r_lanes,
                    |_, _, (li, words, z_dirty, fallback_ris)| {
                        let r0 = (*li) * ray_chunk;
                        let r1 = (r0 + ray_chunk).min(n_rays);
                        for ri in r0..r1 {
                            let [ux, uy, uz, clear_range] = rays_ro[ri];
                            let (dfx, dfy, dfz) = (ux * step_vox, uy * step_vox, uz * step_vox);
                            let (sx0, sy0, sz0) = (
                                (orig_vx + ux) - win_x0_f,
                                (orig_vy + uy) - win_y0_f,
                                (orig_vz + uz) - win_z0_f,
                            );
                            let mut n_steps = ((clear_range - voxel_size) * inv_step).max(0.0) as usize;
                            while n_steps > 0 && voxel_size + ((n_steps - 1) as f64) * step >= clear_range {
                                n_steps -= 1;
                            }
                            while voxel_size + (n_steps as f64) * step < clear_range {
                                n_steps += 1;
                            }
                            if n_steps == 0 {
                                continue;
                            }
                            let last_f = (n_steps - 1) as f64;
                            let (ex, ey, ez) = (sx0 + last_f * dfx, sy0 + last_f * dfy, sz0 + last_f * dfz);
                            if sx0 >= 1e-6 && sx0 < win_sx_lim && sy0 >= 1e-6 && sy0 < win_sy_lim
                                && sz0 >= 1e-6 && sz0 < win_sz_lim && ex >= 1e-6 && ex < win_sx_lim
                                && ey >= 1e-6 && ey < win_sy_lim && ez >= 1e-6 && ez < win_sz_lim
                            {
                                let (mut fx, mut fy, mut fz) = (sx0, sy0, sz0);
                                for _ in 0..n_steps {
                                    let bit = (fz as usize) * stride_z + (fy as usize) * stride_y + (fx as usize);
                                    words[bit >> 6] |= 1u64 << (bit & 63);
                                    fx += dfx;
                                    fy += dfy;
                                    fz += dfz;
                                }
                                if sz_grid > 0 {
                                    let (za, zb) = ((sz0 as usize).min(sz_grid - 1), (ez as usize).min(sz_grid - 1));
                                    for kz in za.min(zb).saturating_sub(1)..=(za.max(zb) + 1).min(sz_grid - 1) {
                                        z_dirty[kz >> 6] |= 1u64 << (kz & 63);
                                    }
                                }
                            } else {
                                fallback_ris.push(ri);
                            }
                        }
                    },
                );
                let mut fallback_all: Vec<usize> = Vec::new();
                for (_, _, zd, fb) in &r_lanes {
                    free_z_dirty[0] |= zd[0];
                    free_z_dirty[1] |= zd[1];
                    fallback_all.extend_from_slice(fb);
                }
                drop(r_lanes);
                let primary = self.free_seen_grid.words.as_mut_slice();
                let plane_w = (self.free_seen_grid.sy as usize) * self.free_seen_grid.row_words;
                for buf in &self.ray_worker_words[..need_extra] {
                    for kz in 0..sz_grid {
                        if (free_z_dirty[kz >> 6] & (1u64 << (kz & 63))) == 0 {
                            continue;
                        }
                        let off = kz * plane_w;
                        for (d, &s) in primary[off..off + plane_w].iter_mut().zip(&buf[off..off + plane_w]) {
                            *d |= s;
                        }
                    }
                }
                for ri in fallback_all {
                    let [ux, uy, uz, clear_range] = self.ray_scratch[ri];
                    let (dfx, dfy, dfz) = (ux * step_vox, uy * step_vox, uz * step_vox);
                    let (mut fx, mut fy, mut fz) = (orig_vx + ux, orig_vy + uy, orig_vz + uz);
                    let (mut prev_kx, mut prev_ky, mut prev_kz) = (i32::MIN, i32::MIN, i32::MIN);
                    let mut r = voxel_size;
                    while r < clear_range {
                        let (kx, ky, kz) = (fast_floor_i32(fx), fast_floor_i32(fy), fast_floor_i32(fz));
                        fx += dfx;
                        fy += dfy;
                        fz += dfz;
                        r += step;
                        if kx == prev_kx && ky == prev_ky && kz == prev_kz {
                            continue;
                        }
                        (prev_kx, prev_ky, prev_kz) = (kx, ky, kz);
                        if self.free_seen_grid.contains(kx, ky, kz) {
                            let bit = self.free_seen_grid.bit_index(kx, ky, kz);
                            self.free_seen_grid.set(bit);
                            let rel_z = (kz - self.free_seen_grid.z0) as usize;
                            free_z_dirty[rel_z >> 6] |= 1u64 << (rel_z & 63);
                        } else {
                            self.free_keys_scratch.push(VoxelKey { x: kx, y: ky, z: kz });
                        }
                    }
                }
            } else {
                for ri in 0..n_rays {
                    let [ux, uy, uz, clear_range] = self.ray_scratch[ri];
                    let (dfx, dfy, dfz) = (ux * step_vox, uy * step_vox, uz * step_vox);
                    if use_window {
                        let (sx0, sy0, sz0) = ((orig_vx + ux) - win_x0_f, (orig_vy + uy) - win_y0_f, (orig_vz + uz) - win_z0_f);
                        let mut n_steps = ((clear_range - voxel_size) * inv_step).max(0.0) as usize;
                        while n_steps > 0 && voxel_size + ((n_steps - 1) as f64) * step >= clear_range {
                            n_steps -= 1;
                        }
                        while voxel_size + (n_steps as f64) * step < clear_range {
                            n_steps += 1;
                        }
                        if n_steps == 0 {
                            continue;
                        }
                        let last_f = (n_steps - 1) as f64;
                        let (ex, ey, ez) = (sx0 + last_f * dfx, sy0 + last_f * dfy, sz0 + last_f * dfz);
                        if sx0 >= 1e-6 && sx0 < win_sx_lim && sy0 >= 1e-6 && sy0 < win_sy_lim
                            && sz0 >= 1e-6 && sz0 < win_sz_lim && ex >= 1e-6 && ex < win_sx_lim
                            && ey >= 1e-6 && ey < win_sy_lim && ez >= 1e-6 && ez < win_sz_lim
                        {
                            let words = self.free_seen_grid.words.as_mut_slice();
                            let (mut fx, mut fy, mut fz) = (sx0, sy0, sz0);
                            for _ in 0..n_steps {
                                let bit = (fz as usize) * stride_z + (fy as usize) * stride_y + (fx as usize);
                                words[bit >> 6] |= 1u64 << (bit & 63);
                                fx += dfx;
                                fy += dfy;
                                fz += dfz;
                            }
                            if sz_grid > 0 {
                                let (za, zb) = ((sz0 as usize).min(sz_grid - 1), (ez as usize).min(sz_grid - 1));
                                for kz in za.min(zb).saturating_sub(1)..=(za.max(zb) + 1).min(sz_grid - 1) {
                                    free_z_dirty[kz >> 6] |= 1u64 << (kz & 63);
                                }
                            }
                            continue;
                        }
                    }
                    let (mut fx, mut fy, mut fz) = (orig_vx + ux, orig_vy + uy, orig_vz + uz);
                    let (mut prev_kx, mut prev_ky, mut prev_kz) = (i32::MIN, i32::MIN, i32::MIN);
                    let mut r = voxel_size;
                    while r < clear_range {
                        let (kx, ky, kz) = (fast_floor_i32(fx), fast_floor_i32(fy), fast_floor_i32(fz));
                        fx += dfx;
                        fy += dfy;
                        fz += dfz;
                        r += step;
                        if kx == prev_kx && ky == prev_ky && kz == prev_kz {
                            continue;
                        }
                        (prev_kx, prev_ky, prev_kz) = (kx, ky, kz);
                        if use_window && self.free_seen_grid.contains(kx, ky, kz) {
                            let bit = self.free_seen_grid.bit_index(kx, ky, kz);
                            self.free_seen_grid.set(bit);
                            let rel_z = (kz - self.free_seen_grid.z0) as usize;
                            free_z_dirty[rel_z >> 6] |= 1u64 << (rel_z & 63);
                        } else {
                            self.free_keys_scratch.push(VoxelKey { x: kx, y: ky, z: kz });
                        }
                    }
                }
            }

            // Phase 2: update prior-frame hit_cells in-place, then sweep pure free words into the 3D ring.
            if use_window {
                let config = &self.config;
                let seen_grid = &self.free_seen_grid;
                let dilated_grid = &mut self.hit_dilated_grid;
                if n_ray_threads > 1 && self.current_hit_packed.len() >= 1_024 {
                    let dilated_ro: &[u64] = &dilated_grid.words;
                    let mut p2_jobs: Vec<(&mut FlatVoxelMap<Cell>, &mut MotionShardOut)> = self
                        .hit_cells
                        .shards
                        .iter_mut()
                        .zip(self.shard_out.iter_mut())
                        .collect();
                    crate::worker_pool::parallel_for_lanes(&mut p2_jobs, |_, _, (shard, out)| {
                        out.dilate_bits.clear();
                        for entry in &mut shard.entries {
                            if same_frame(entry.value.last_hit_s, stamp_s) {
                                continue;
                            }
                            let hk = unpack_key(entry.packed);
                            if seen_grid.contains(hk.x, hk.y, hk.z) {
                                let bit = seen_grid.bit_index(hk.x, hk.y, hk.z);
                                let wi = bit >> 6;
                                let mask = 1u64 << (bit & 63);
                                if ((seen_grid.words[wi] & !dilated_ro[wi]) & mask) != 0 {
                                    Self::apply_free_to_hit_cell(config, &mut entry.value, stamp_s);
                                    out.dilate_bits.push(bit);
                                }
                            }
                        }
                    });
                    for out in &self.shard_out {
                        for &bit in &out.dilate_bits {
                            dilated_grid.words[bit >> 6] |= 1u64 << (bit & 63);
                        }
                    }
                } else {
                    for shard in &mut self.hit_cells.shards {
                        for entry in &mut shard.entries {
                            if same_frame(entry.value.last_hit_s, stamp_s) {
                                continue;
                            }
                            let hk = unpack_key(entry.packed);
                            if seen_grid.contains(hk.x, hk.y, hk.z) {
                                let bit = seen_grid.bit_index(hk.x, hk.y, hk.z);
                                let wi = bit >> 6;
                                let mask = 1u64 << (bit & 63);
                                if ((seen_grid.words[wi] & !dilated_grid.words[wi]) & mask) != 0 {
                                    Self::apply_free_to_hit_cell(config, &mut entry.value, stamp_s);
                                    dilated_grid.words[wi] |= mask;
                                }
                            }
                        }
                    }
                }

                let row_words = self.free_seen_grid.row_words;
                let (sy_u, sz_u) = (self.free_seen_grid.sy as usize, self.free_seen_grid.sz as usize);
                let (x0, y0, z0) = (self.free_seen_grid.x0, self.free_seen_grid.y0, self.free_seen_grid.z0);
                let stamp_id = self.free_cells.begin_frame_stamp(stamp_s);
                self.free_cells.mark_free_grid_parallel(
                    &self.free_seen_grid.words,
                    &self.hit_dilated_grid.words,
                    x0,
                    y0,
                    z0,
                    sy_u,
                    sz_u,
                    row_words,
                    free_z_dirty,
                    stamp_id,
                );
            }

            if !self.free_keys_scratch.is_empty() {
                self.free_keys_scratch.sort_unstable_by(|a, b| {
                    a.x.cmp(&b.x).then_with(|| a.y.cmp(&b.y)).then_with(|| a.z.cmp(&b.z))
                });
                self.free_keys_scratch.dedup();
                for idx in 0..self.free_keys_scratch.len() {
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

    fn prune(&mut self, now_s: f64) {
        if self.last_prune_s >= 0.0
            && now_s >= self.last_prune_s
            && now_s - self.last_prune_s < PRUNE_INTERVAL_S
        {
            return;
        }
        self.last_prune_s = now_s;
        if self.config.decay_s <= 0.0 {
            return;
        }
        let decay_s = self.config.decay_s;
        let free_decay_s = (decay_s * 5.0).max(2.5);
        self.free_cells.prune(now_s, free_decay_s);
        let is_expired = |cell: &Cell| {
            let age_source = if matches!(cell.state, CellState::Free | CellState::Cleared) {
                cell.last_free_s
            } else {
                cell.last_hit_s
            };
            age_source >= 0.0 && now_s - age_source > decay_s
        };
        for shard in &mut self.hit_cells.shards {
            shard.erase_if(is_expired);
        }
    }

    pub fn clear(&mut self) {
        self.hit_cells.clear();
        self.free_cells.clear();
        self.current_hit_packed.clear();
        self.current_free_hit_packed.clear();
        self.hit_cache_vals.fill(0);
        self.hit_cache_gen = 0;
        self.ray_scratch.clear();
        self.hit_dilated_grid.clear();
        self.hit_raw_words.clear();
        self.hit_z_buf.clear();
        self.hit_tmp_plane.clear();
        self.free_seen_grid.clear();
        self.free_keys_scratch.clear();
        self.current_dynamic_keys.clear();
        self.candidate_nodes_scratch.clear();
        self.col_z_mask.clear();
        self.col_head.clear();
        self.col_touched.clear();
        self.seg_queue_scratch.clear();
        self.cluster_members_scratch.clear();
        self.rim_queue_scratch.clear();
        self.rim_pts_scratch.clear();
        self.cluster_tracks.clear();
        self.last_clusters_scratch.clear();
        self.last_clusters_keep = 0;
        self.last_observed_scratch.clear();
        self.last_observed_keep = 0;
        self.last_volumes_scratch.clear();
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
    }

    #[inline]
    pub fn dynamic_clusters(&self) -> &[LtDynamicCluster] {
        &self.last_clusters_scratch[..self.last_clusters_keep]
    }

    /// Confirmed dynamic clusters actively matched on the latest scan
    /// (excludes unmatched/coasted TTL tracks so static map clearing never carves walls).
    #[inline]
    pub fn observed_dynamic_clusters(&self) -> &[LtDynamicCluster] {
        &self.last_observed_scratch[..self.last_observed_keep]
    }

    #[inline]
    pub fn predicted_volumes(&self) -> &[LtPredictedVolume] {
        &self.last_volumes_scratch
    }
}
