//! In-process 3D rolling occupancy grid with shifted-Minkowski body-window inflation.

use std::sync::Mutex;

use lingtu_nav_geom::body::{LtNavAabb, LtNavVec3, NavTerrain};
use crate::worker_pool;

mod bitops;
mod hit_bounds;
mod pack;
mod raycast;
mod roll;
#[cfg(test)]
mod tests;

use bitops::*;
use hit_bounds::*;
use pack::record_fov_point;
use raycast::*;

// Quantized log-odds (1 byte/cell): frame-1 hits block immediately; fresh wall hits survive
// 1 grazing miss before clearing on the 2nd; single hits in saturated free space clear on 1 miss;
// static L_MAX saturation takes 9 consecutive hits (~0.9 s at 10 Hz).
const L_HIT: i8 = 12;
const L_MISS: i8 = -8;
const L_MIN: i8 = -32;
const L_MAX: i8 = 100;
const L_EVER_FREE_MAX: i8 = 36;
const L_OCC_EXIT: i8 = 4;

// Spherical min-range buffer for STVL/M-detector FOV open-sky ghost decay:
// 72 azimuth bins (5 deg) x 16 elevation bins (3 deg, covering [-8 deg, +40 deg]).
const FOV_AZ_BINS: usize = 72;
const FOV_EL_BINS: usize = 16;
const FOV_BINS: usize = FOV_AZ_BINS * FOV_EL_BINS;
const FOV_CLEAR_MARGIN_M: f32 = 0.35;

// Downward cliff/drop evidence thresholds.
const DROP_MIN_SIN_PITCH: f64 = 0.173_648_177_666_930_33; // sin(10 deg)
const DROP_MIN_SIN_SQ: f64 = DROP_MIN_SIN_PITCH * DROP_MIN_SIN_PITCH;
const DROP_STEP_MARGIN_M: f64 = 0.25;
const DROP_FREE_DECAY_STRIDE: u64 = 15;

const _: () = assert!(L_MIN + L_HIT > L_MIN && 0 > L_MIN);
const _: () = assert!(L_HIT + L_MISS >= L_OCC_EXIT && L_HIT + 2 * L_MISS < L_OCC_EXIT);
const _: () = assert!(L_MIN + L_HIT + L_MISS < L_OCC_EXIT);
const _: () = assert!(L_HIT * 6 < L_MAX && L_HIT * 9 >= L_MAX);
const _: () = assert!(L_EVER_FREE_MAX > L_OCC_EXIT && L_EVER_FREE_MAX < L_MAX);

#[derive(Clone, Copy, Debug)]
pub struct LocalMapConfig {
    pub resolution_m: f64,
    pub size_x: usize,
    pub size_y: usize,
    pub size_z: usize,
    pub max_ray_range_m: f64,
    pub min_range_m: f64,
    pub inflation_radius_m: f64,
    pub inflate_z_min_m: f64,
    pub inflate_z_max_m: f64,
    pub roll_slide_m: f64,
}

impl Default for LocalMapConfig {
    fn default() -> Self {
        Self {
            resolution_m: 0.05,
            size_x: 200,
            size_y: 200,
            size_z: 100,
            max_ray_range_m: 5.0,
            min_range_m: 0.25,
            inflation_radius_m: 0.40,
            inflate_z_min_m: -0.80,
            inflate_z_max_m: -0.20,
            roll_slide_m: 0.20,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LocalMapMeta {
    pub size_x: usize,
    pub size_y: usize,
    pub size_z: usize,
    pub resolution_m: f64,
    pub min_xyz: [f64; 3],
    pub max_xyz: [f64; 3],
    pub generation: u64,
    pub occupied_cells: usize,
    pub inflated_cells: usize,
    pub known_free_cells: usize,
    pub bitmap_bytes: usize,
    pub hit_bounds_count: usize,
}

#[derive(Clone, Copy, Debug)]
struct InflationSpan {
    dy: i32,
    x_min: i32,
    x_max: i32,
}

#[derive(Clone, Copy, Debug)]
struct RayTarget {
    p: u32,
    ex: f64,
    ey: f64,
    ez: f64,
    lx: i32,
    ly: i32,
    lz: i32,
}

#[derive(Clone, Copy)]
struct IngestItem {
    phys: u32,
    h: u32,
    fx: f32,
    fy: f32,
    fz: f32,
    packed_lxyz: u32,
}

struct IngestLane {
    shard_buckets: [Vec<IngestItem>; HIT_BOUNDS_SHARDS],
    far_targets: Vec<RayTarget>,
    fov_min_sq: Vec<f32>,
    fov_az_hits: u128,
}

impl IngestLane {
    fn new() -> Self {
        Self {
            shard_buckets: std::array::from_fn(|_| Vec::new()),
            far_targets: Vec::new(),
            fov_min_sq: vec![f32::INFINITY; FOV_BINS],
            fov_az_hits: 0,
        }
    }
}

struct ShardIngestOut {
    hit_cells: Vec<u32>,
    ray_targets: Vec<RayTarget>,
    bounds_changed: bool,
}

impl ShardIngestOut {
    fn new() -> Self {
        Self {
            hit_cells: Vec::new(),
            ray_targets: Vec::new(),
            bounds_changed: false,
        }
    }
}

struct RenderCache {
    measured_row_bits: Vec<u64>,
    measured_slice_nonempty: Vec<bool>,
    inflated_row_bits: Vec<u64>,
    z_inf_counts: Vec<u32>,
    inflated_count: usize,
    meas_z_dirty: Vec<u64>,
    meas_all_dirty: bool,
    inf_dirty: bool,
}

pub struct LocalObstacleMap {
    cfg: LocalMapConfig,
    inv_res: f64,
    sx: usize,
    sy: usize,
    sz: usize,
    plane_xy: usize,
    div_plane: FastDivU32,
    div_sx: FastDivU32,
    row_words: usize,
    row_tail_mask: u64,
    plane_words_padded: usize,
    bitmap_bytes: usize,
    origin_cell: [i32; 3],
    ring: [usize; 3],
    initialized: bool,
    generation: u64,
    scan_seq: u64,
    scan_epoch_base: u64,
    occupied_count: usize,
    known_free_count: usize,
    dz_min: i32,
    dz_max: i32,
    roll_threshold_cells: i32,
    max_span_x: usize,
    spans: Vec<InflationSpan>,

    // Physical-indexed ring storage: phys = (pz * sy + py) * sx + px
    log_odds: Vec<i8>,
    occupied_bits: Vec<u64>,
    ray_free_bits: Vec<u64>,
    known_free_bits: Vec<u64>,
    drop_fresh_bits: Vec<u64>,
    saturated_free_bits: Vec<u64>,
    ever_free_bits: Vec<u64>,
    fov_min_range: Vec<f32>,
    fov_az_hits: u128,
    z_occ_counts: Vec<u32>,
    z_has_rf: Vec<bool>,
    z_has_kf: Vec<bool>,

    occ_z_dirty: Vec<u64>,
    all_slices_dirty: bool,
    render_cache: Mutex<RenderCache>,

    hit_bounds: HitBoundsSharded,

    ray_seen_words: usize,
    ray_seen_mask_len: usize,
    ray_worker_masks: Vec<Vec<u64>>,
    ray_z_dirty: Vec<u64>,
    hit_cells: Vec<u32>,
    ray_targets: Vec<RayTarget>,
    far_targets: Vec<RayTarget>,
    dedup_slots: Vec<u64>,
    dedup_gen: u16,
    dedup_ray_targets: Vec<RayTarget>,
    dedup_far_targets: Vec<RayTarget>,
    dedup_ray_dists: Vec<f32>,
    drop_targets: Vec<RayTarget>,
    ingest_lanes: Vec<IngestLane>,
    shard_ingest_out: [ShardIngestOut; HIT_BOUNDS_SHARDS],

    min_hits: u32,
}

impl LocalObstacleMap {
    pub fn new(cfg: LocalMapConfig) -> Option<Self> {
        if !cfg.resolution_m.is_finite()
            || cfg.resolution_m <= 0.0
            || cfg.size_x == 0
            || cfg.size_y == 0
            || cfg.size_z == 0
            || !cfg.max_ray_range_m.is_finite()
            || cfg.max_ray_range_m <= 0.0
            || !cfg.min_range_m.is_finite()
            || cfg.min_range_m < 0.0
            || !cfg.inflation_radius_m.is_finite()
            || cfg.inflation_radius_m < 0.0
            || !cfg.inflate_z_min_m.is_finite()
            || !cfg.inflate_z_max_m.is_finite()
            || cfg.inflate_z_min_m > cfg.inflate_z_max_m
            || !cfg.roll_slide_m.is_finite()
            || cfg.roll_slide_m < 0.0
        {
            return None;
        }
        let (sx, sy, sz) = (cfg.size_x, cfg.size_y, cfg.size_z);
        let plane_xy = sx.checked_mul(sy)?;
        let total_cells = plane_xy.checked_mul(sz)?;
        if total_cells > (u32::MAX as usize) {
            return None;
        }
        let words = total_cells.div_ceil(64);
        let bitmap_bytes = total_cells.div_ceil(8);

        let res = cfg.resolution_m;
        let r_cells = ((cfg.inflation_radius_m / res) - 1e-9).ceil().max(0.0) as i32;
        let r_sq = (cfg.inflation_radius_m / res + 1e-6).powi(2);
        let mut spans = Vec::new();
        for dy in -r_cells..=r_cells {
            let rem_sq = r_sq - (dy as f64) * (dy as f64);
            if rem_sq >= 0.0 {
                let x_max = rem_sq.sqrt().floor() as i32;
                spans.push(InflationSpan { dy, x_min: -x_max, x_max });
            }
        }
        if spans.is_empty() {
            spans.push(InflationSpan { dy: 0, x_min: 0, x_max: 0 });
        }
        let max_span_x = spans.iter().map(|s| s.x_max.max(0) as usize).max().unwrap_or(0);

        let row_words = sx.div_ceil(64);
        let row_tail_mask = if (sx & 63) == 0 { u64::MAX } else { (1u64 << (sx & 63)) - 1 };
        let plane_words_padded = sy * row_words;
        let z_words = sz.div_ceil(64);

        let dz_min = ((cfg.inflate_z_min_m / res) + 1e-9).floor() as i32;
        let dz_max = ((cfg.inflate_z_max_m / res) - 1e-9).ceil() as i32;
        let roll_threshold_cells = if cfg.roll_slide_m <= 0.0 {
            1
        } else {
            ((cfg.roll_slide_m / res) - 1e-9).ceil().max(1.0) as i32
        };

        Some(Self {
            cfg,
            inv_res: 1.0 / res,
            sx,
            sy,
            sz,
            plane_xy,
            div_plane: FastDivU32::new(plane_xy),
            div_sx: FastDivU32::new(sx),
            row_words,
            row_tail_mask,
            plane_words_padded,
            bitmap_bytes,
            origin_cell: [0, 0, 0],
            ring: [0, 0, 0],
            initialized: false,
            generation: 0,
            scan_seq: 0,
            scan_epoch_base: 0,
            occupied_count: 0,
            known_free_count: 0,
            dz_min,
            dz_max,
            roll_threshold_cells,
            max_span_x,
            spans,
            log_odds: vec![0; total_cells],
            // +2 trailing sentinel words allow branchless 64-bit funnel loads across every row.
            occupied_bits: vec![0; words + 2],
            ray_free_bits: vec![0; words + 2],
            known_free_bits: vec![0; words + 2],
            drop_fresh_bits: vec![0; words + 2],
            saturated_free_bits: vec![0; words + 2],
            ever_free_bits: vec![0; words + 2],
            fov_min_range: vec![f32::INFINITY; FOV_BINS],
            fov_az_hits: 0,
            z_occ_counts: vec![0; sz],
            z_has_rf: vec![false; sz],
            z_has_kf: vec![false; sz],
            occ_z_dirty: vec![0; z_words],
            all_slices_dirty: false,
            render_cache: Mutex::new(RenderCache {
                measured_row_bits: vec![0; sz * plane_words_padded],
                measured_slice_nonempty: vec![false; sz],
                inflated_row_bits: Vec::new(),
                z_inf_counts: vec![0; sz],
                inflated_count: 0,
                meas_z_dirty: vec![0; z_words],
                meas_all_dirty: false,
                inf_dirty: false,
            }),
            hit_bounds: HitBoundsSharded::with_capacity(8192),
            ray_seen_words: words,
            ray_seen_mask_len: words.next_power_of_two(),
            ray_worker_masks: vec![vec![0u64; words.next_power_of_two()]],
            ray_z_dirty: vec![0; z_words],
            hit_cells: Vec::with_capacity(4096),
            ray_targets: Vec::with_capacity(4096),
            far_targets: Vec::with_capacity(512),
            dedup_slots: Vec::new(),
            dedup_gen: 0,
            dedup_ray_targets: Vec::new(),
            dedup_far_targets: Vec::new(),
            dedup_ray_dists: Vec::new(),
            drop_targets: Vec::with_capacity(1024),
            ingest_lanes: Vec::new(),
            shard_ingest_out: std::array::from_fn(|_| ShardIngestOut::new()),
            min_hits: 1,
        })
    }

    pub fn set_min_hits(&mut self, min_hits: u32) {
        self.min_hits = min_hits.clamp(1, 4);
    }

    fn defer_isolated_single_hits(&mut self) {
        if self.ray_targets.is_empty() {
            return;
        }
        let (sx, sy, sz, plane) = (self.sx, self.sy, self.sz, self.plane_xy);
        let (rx, ry, rz) = (self.ring[0], self.ring[1], self.ring[2]);
        let mut to_defer: Vec<(usize, usize)> = Vec::new();
        for t in &self.ray_targets {
            let p = t.p as usize;
            if !test_bit(&self.occupied_bits, p) || self.log_odds[p] > L_HIT {
                continue;
            }
            let (lx, ly, lz) = (t.lx as usize, t.ly as usize, t.lz as usize);
            let dn_occupied = lz > 0
                && test_bit(
                    &self.occupied_bits,
                    wrap_add(rz, lz - 1, sz) * plane
                        + wrap_add(ry, ly, sy) * sx
                        + wrap_add(rx, lx, sx),
                );
            let (x0, x1) = (lx.saturating_sub(1), (lx + 1).min(sx - 1));
            let (y0, y1) = (ly.saturating_sub(1), (ly + 1).min(sy - 1));
            let (z0, z1) = (if dn_occupied { lz } else { lz.saturating_sub(1) }, (lz + 1).min(sz - 1));
            let mut has_nb = false;
            'nb: for nz in z0..=z1 {
                let pz_off = wrap_add(rz, nz, sz) * plane;
                for ny in y0..=y1 {
                    let py_off = pz_off + wrap_add(ry, ny, sy) * sx;
                    for nx in x0..=x1 {
                        if (nx != lx || ny != ly || nz != lz)
                            && test_bit(&self.occupied_bits, py_off + wrap_add(rx, nx, sx))
                        {
                            has_nb = true;
                            break 'nb;
                        }
                    }
                }
            }
            if !has_nb {
                to_defer.push((p, lz));
            }
        }
        for (p, lz) in to_defer {
            self.clear_occupied_cell(p, lz);
        }
    }

    pub fn clear(&mut self) {
        self.log_odds.fill(0);
        self.occupied_bits.fill(0);
        self.ray_free_bits.fill(0);
        self.known_free_bits.fill(0);
        self.drop_fresh_bits.fill(0);
        self.saturated_free_bits.fill(0);
        self.ever_free_bits.fill(0);
        self.fov_min_range.fill(f32::INFINITY);
        self.fov_az_hits = 0;
        self.z_occ_counts.fill(0);
        self.z_has_rf.fill(false);
        self.z_has_kf.fill(false);
        self.occ_z_dirty.fill(0);
        self.all_slices_dirty = false;
        let cache = self.render_cache.get_mut().unwrap_or_else(|e| e.into_inner());
        cache.measured_row_bits.fill(0);
        cache.measured_slice_nonempty.fill(false);
        cache.inflated_row_bits.fill(0);
        cache.z_inf_counts.fill(0);
        cache.inflated_count = 0;
        cache.meas_z_dirty.fill(0);
        cache.meas_all_dirty = false;
        cache.inf_dirty = false;
        self.hit_bounds.clear();
        self.origin_cell = [0, 0, 0];
        self.ring = [0, 0, 0];
        self.initialized = false;
        self.scan_seq = 0;
        self.scan_epoch_base = 0;
        self.occupied_count = 0;
        self.known_free_count = 0;
        if self.generation > 0 {
            self.generation = self.generation.wrapping_add(1);
        }
    }

    pub fn clear_occupied_box(&mut self, min_xyz: [f64; 3], max_xyz: [f64; 3]) -> usize {
        self.clear_occupied_box_impl(min_xyz, max_xyz, false)
    }

    #[inline]
    pub fn clear_occupied_box_deferred(&mut self, min_xyz: [f64; 3], max_xyz: [f64; 3]) -> usize {
        self.clear_occupied_box(min_xyz, max_xyz)
    }

    pub fn clear_transient_occupied_box_deferred(
        &mut self,
        min_xyz: [f64; 3],
        max_xyz: [f64; 3],
    ) -> usize {
        self.clear_occupied_box_impl(min_xyz, max_xyz, true)
    }

    fn clear_occupied_box_impl(
        &mut self,
        min_xyz: [f64; 3],
        max_xyz: [f64; 3],
        preserve_saturated: bool,
    ) -> usize {
        if !self.initialized
            || !min_xyz.iter().all(|v| v.is_finite())
            || !max_xyz.iter().all(|v| v.is_finite())
            || min_xyz[0] > max_xyz[0]
            || min_xyz[1] > max_xyz[1]
            || min_xyz[2] > max_xyz[2]
        {
            return 0;
        }
        let res = self.cfg.resolution_m;
        let x0 = (cell_floor(min_xyz[0], res) - self.origin_cell[0]).max(0);
        let x1 = (cell_floor(max_xyz[0], res) - self.origin_cell[0]).min(self.sx as i32 - 1);
        let y0 = (cell_floor(min_xyz[1], res) - self.origin_cell[1]).max(0);
        let y1 = (cell_floor(max_xyz[1], res) - self.origin_cell[1]).min(self.sy as i32 - 1);
        let z0 = (cell_floor(min_xyz[2], res) - self.origin_cell[2]).max(0);
        let z1 = (cell_floor(max_xyz[2], res) - self.origin_cell[2]).min(self.sz as i32 - 1);
        if x0 > x1 || y0 > y1 || z0 > z1 {
            return 0;
        }
        let mut cleared = 0usize;
        for lz in z0 as usize..=z1 as usize {
            let pz = wrap_add(self.ring[2], lz, self.sz);
            if self.z_occ_counts[pz] == 0 {
                continue;
            }
            let z_base = pz * self.plane_xy;
            for ly in y0 as usize..=y1 as usize {
                let row = z_base + wrap_add(self.ring[1], ly, self.sy) * self.sx;
                for lx in x0 as usize..=x1 as usize {
                    let p = row + wrap_add(self.ring[0], lx, self.sx);
                    if preserve_saturated && self.log_odds[p] >= L_MAX {
                        continue;
                    }
                    if self.clear_occupied_cell(p, lz) {
                        self.log_odds[p] = 0;
                        cleared += 1;
                    } else if self.log_odds[p] > 0 {
                        self.log_odds[p] = 0;
                    }
                }
            }
        }
        if cleared > 0 {
            self.mark_render_dirty();
            self.generation = self.generation.wrapping_add(1);
        }
        cleared
    }

    pub fn hit_bounds_count(&self) -> usize {
        self.hit_bounds.len()
    }

    #[inline]
    pub fn hit_z_bounds_m(&self, lx: usize, ly: usize, lz: usize) -> Option<(f32, f32)> {
        if lx >= self.sx || ly >= self.sy || lz >= self.sz {
            return None;
        }
        let p = self.phys_index(lx, ly, lz);
        if !test_bit(&self.occupied_bits, p) {
            return None;
        }
        self.hit_bounds
            .get_z_bounds(p as u32)
            .filter(|(lo, hi)| lo.is_finite() && hi.is_finite() && hi >= lo)
    }

    pub fn for_each_hit_bounds<F: FnMut([f32; 6])>(&self, mut f: F) {
        for sh in &self.hit_bounds.shards {
            for (&m, &b) in sh.map.meta.iter().zip(sh.map.bounds.iter()) {
                if test_bit(&self.occupied_bits, hit_meta_phys(m) as usize) {
                    f(b);
                }
            }
        }
    }

    pub fn meta(&self) -> LocalMapMeta {
        let res = self.cfg.resolution_m;
        let min_xyz = [
            self.origin_cell[0] as f64 * res,
            self.origin_cell[1] as f64 * res,
            self.origin_cell[2] as f64 * res,
        ];
        let max_xyz = [
            (self.origin_cell[0] + self.sx as i32) as f64 * res,
            (self.origin_cell[1] + self.sy as i32) as f64 * res,
            (self.origin_cell[2] + self.sz as i32) as f64 * res,
        ];
        let inflated_cells = self
            .render_cache
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .inflated_count;
        LocalMapMeta {
            size_x: self.sx,
            size_y: self.sy,
            size_z: self.sz,
            resolution_m: res,
            min_xyz,
            max_xyz,
            generation: self.generation,
            occupied_cells: self.occupied_count,
            inflated_cells,
            known_free_cells: self.known_free_count,
            bitmap_bytes: self.bitmap_bytes,
            hit_bounds_count: self.hit_bounds.len(),
        }
    }

    #[inline(always)]
    fn phys_index(&self, lx: usize, ly: usize, lz: usize) -> usize {
        (wrap_add(self.ring[2], lz, self.sz) * self.sy + wrap_add(self.ring[1], ly, self.sy))
            * self.sx
            + wrap_add(self.ring[0], lx, self.sx)
    }

    #[cfg(test)]
    #[inline(always)]
    fn logical_index(&self, lx: usize, ly: usize, lz: usize) -> usize {
        (lz * self.sy + ly) * self.sx + lx
    }

    #[inline(always)]
    fn world_to_logical(&self, x: f64, y: f64, z: f64) -> Option<(usize, usize, usize)> {
        let res = self.cfg.resolution_m;
        let lx = cell_floor(x, res) - self.origin_cell[0];
        let ly = cell_floor(y, res) - self.origin_cell[1];
        let lz = cell_floor(z, res) - self.origin_cell[2];
        if (lx as u32) < (self.sx as u32)
            && (ly as u32) < (self.sy as u32)
            && (lz as u32) < (self.sz as u32)
        {
            Some((lx as usize, ly as usize, lz as usize))
        } else {
            None
        }
    }

    pub fn update(&mut self, sensor_origin: [f64; 3], points_xyzh: &[f32]) -> LocalMapMeta {
        if !sensor_origin.iter().all(|v| v.is_finite()) {
            return self.meta();
        }
        let res = self.cfg.resolution_m;
        let target_origin = [
            cell_floor(sensor_origin[0], res) - (self.sx as i32) / 2,
            cell_floor(sensor_origin[1], res) - (self.sy as i32) / 2,
            cell_floor(sensor_origin[2], res) - (self.sz as i32) / 2,
        ];
        self.roll_to_origin(target_origin);

        self.hit_cells.clear();
        self.ray_targets.clear();
        self.far_targets.clear();
        let prev_kf = self.known_free_count;

        let min_r_sq = (self.cfg.min_range_m * self.cfg.min_range_m).max(1e-12);
        let fov_min_r = self.cfg.min_range_m.max(0.15);
        let fov_min_r_sq = fov_min_r * fov_min_r;
        let mut fov_min_sq = [f32::INFINITY; FOV_BINS];
        let mut fov_az_hits = 0u128;
        let max_r = self.cfg.max_ray_range_m;
        let max_r_sq = max_r * max_r;
        let (ox, oy, oz) = (sensor_origin[0], sensor_origin[1], sensor_origin[2]);
        let (orig_x, orig_y, orig_z) = (self.origin_cell[0], self.origin_cell[1], self.origin_cell[2]);
        let (sx, sy, sz, plane) = (self.sx, self.sy, self.sz, self.plane_xy);
        let (sx_i, sy_i, sz_i) = (sx as i32, sy as i32, sz as i32);
        let (rx, ry, rz) = (self.ring[0], self.ring[1], self.ring[2]);
        let phys_of = |lx: usize, ly: usize, lz: usize| -> u32 {
            (wrap_add(rz, lz, sz) * plane + wrap_add(ry, ly, sy) * sx + wrap_add(rx, lx, sx)) as u32
        };
        let (dp_bx, dn_bx) = ((orig_x + sx_i) as f64 * res - ox, orig_x as f64 * res - ox);
        let (dp_by, dn_by) = ((orig_y + sy_i) as f64 * res - oy, orig_y as f64 * res - oy);
        let (dp_bz, dn_bz) = ((orig_z + sz_i) as f64 * res - oz, orig_z as f64 * res - oz);
        let clip_ray = |rdx: f64, rdy: f64, rdz: f64| -> Option<(f64, f64, f64)> {
            let mut exit_t = f64::MAX;
            for &(d, dp, dn) in &[(rdx, dp_bx, dn_bx), (rdy, dp_by, dn_by), (rdz, dp_bz, dn_bz)] {
                if d.abs() > 1e-12 {
                    for t in [dp / d, dn / d] {
                        if t > 0.0 && t < exit_t { exit_t = t; }
                    }
                }
            }
            if !exit_t.is_finite() || exit_t >= f64::MAX * 0.5 || exit_t <= 1e-3 {
                return None;
            }
            let t = (exit_t - 1e-3).clamp(0.0, 1.0);
            Some((ox + rdx * t, oy + rdy * t, oz + rdz * t))
        };
        let make_far_target = |ex: f64, ey: f64, ez: f64| -> Option<RayTarget> {
            let (lx_i, ly_i, lz_i) = (cell_floor(ex, res) - orig_x, cell_floor(ey, res) - orig_y, cell_floor(ez, res) - orig_z);
            ((lx_i as u32) < (sx_i as u32) && (ly_i as u32) < (sy_i as u32) && (lz_i as u32) < (sz_i as u32)).then(|| RayTarget {
                p: phys_of(lx_i as usize, ly_i as usize, lz_i as usize), ex, ey, ez, lx: lx_i, ly: ly_i, lz: lz_i,
            })
        };
        let classify_far_ray = |dx: f64, dy: f64, dz: f64, dist_sq: f64| -> Option<RayTarget> {
            if dist_sq <= max_r_sq {
                let (cx, cy, cz) = clip_ray(dx, dy, dz)?;
                make_far_target(cx, cy, cz)
            } else if dist_sq.is_finite() {
                let scale = max_r / dist_sq.sqrt();
                let (ex, ey, ez) = (ox + dx * scale, oy + dy * scale, oz + dz * scale);
                make_far_target(ex, ey, ez).or_else(|| {
                    let (cx, cy, cz) = clip_ray(ex - ox, ey - oy, ez - oz)?;
                    make_far_target(cx, cy, cz)
                })
            } else {
                None
            }
        };

        let next_scan = self.scan_seq + 1;
        if next_scan - self.scan_epoch_base >= HIT_SCAN_REBASE_AT {
            for sh in &mut self.hit_bounds.shards {
                for m in &mut sh.map.meta {
                    let phys = hit_meta_phys(*m);
                    let off = hit_meta_scan_off(*m).saturating_sub(HIT_SCAN_REBASE_STEP as u32);
                    let mask = hit_meta_free_mask(*m);
                    *m = hit_meta_pack(phys, off | ((mask as u32) << HIT_FREE_SHIFT));
                }
            }
            self.scan_epoch_base += HIT_SCAN_REBASE_STEP;
        }
        let next_scan_off = (next_scan - self.scan_epoch_base) as u32;
        let mut hit_bounds_changed = false;
        let n_points = points_xyzh.len() / 4;
        let n_ing_threads = worker_pool::worker_threads();
        let use_parallel_ingest = n_ing_threads > 1
            && n_points >= 4_096
            && sx <= 2048
            && sy <= 2048
            && sz <= 1024;

        if use_parallel_ingest {
            let n_lanes = n_ing_threads.min(4);
            while self.ingest_lanes.len() < n_lanes {
                self.ingest_lanes.push(IngestLane::new());
            }
            let chunk_pts = n_points.div_ceil(n_lanes);
            let lanes = &mut self.ingest_lanes[..n_lanes];
            worker_pool::parallel_for_lanes(lanes, |li, _, lane| {
                for b in &mut lane.shard_buckets {
                    b.clear();
                }
                lane.far_targets.clear();
                let mut local_fov_sq = [f32::INFINITY; FOV_BINS];
                let mut local_az_hits = 0u128;
                let mut prev_far_p = u32::MAX;
                let p0 = li * chunk_pts;
                let p1 = (p0 + chunk_pts).min(n_points);
                if p0 < p1 {
                    for chunk in points_xyzh[p0 * 4..p1 * 4].chunks_exact(4) {
                        let (fx, fy, fz) = (chunk[0], chunk[1], chunk[2]);
                        let (px, py, pz) = (fx as f64, fy as f64, fz as f64);
                        let (dx, dy, dz) = (px - ox, py - oy, pz - oz);
                        let r_xy_sq = dx * dx + dy * dy;
                        let dist_sq = r_xy_sq + dz * dz;
                        if dist_sq.is_nan() || dist_sq < min_r_sq {
                            continue;
                        }
                        if dist_sq >= fov_min_r_sq && r_xy_sq >= 0.0225 && dist_sq.is_finite() {
                            record_fov_point(
                                dx, dy, dz, r_xy_sq, dist_sq, &mut local_az_hits, &mut local_fov_sq,
                            );
                        }
                        if dist_sq <= max_r_sq {
                            let lx_i = cell_floor(px, res) - orig_x;
                            let ly_i = cell_floor(py, res) - orig_y;
                            let lz_i = cell_floor(pz, res) - orig_z;
                            if (lx_i as u32) < (sx_i as u32)
                                && (ly_i as u32) < (sy_i as u32)
                                && (lz_i as u32) < (sz_i as u32)
                            {
                                let phys_u32 = (wrap_add(rz, lz_i as usize, sz) * plane
                                    + wrap_add(ry, ly_i as usize, sy) * sx
                                    + wrap_add(rx, lx_i as usize, sx)) as u32;
                                let h = hit_hash(phys_u32);
                                let sh = hit_shard_from_hash(h);
                                let packed_lxyz = (lx_i as u32)
                                    | ((ly_i as u32) << 11)
                                    | ((lz_i as u32) << 22);
                                lane.shard_buckets[sh].push(IngestItem {
                                    phys: phys_u32,
                                    h,
                                    fx,
                                    fy,
                                    fz,
                                    packed_lxyz,
                                });
                                continue;
                            }
                        }
                        if let Some(target) = classify_far_ray(dx, dy, dz, dist_sq) {
                            if target.p != prev_far_p {
                                prev_far_p = target.p;
                                lane.far_targets.push(target);
                            }
                        }
                    }
                }
                lane.fov_min_sq.copy_from_slice(&local_fov_sq);
                lane.fov_az_hits = local_az_hits;
            });

            let lanes_ro: &[IngestLane] = &self.ingest_lanes[..n_lanes];
            let occ_bits = &self.occupied_bits;
            let mut shard_jobs: Vec<(usize, &mut HitBoundsShard, &mut ShardIngestOut)> = self
                .hit_bounds
                .shards
                .iter_mut()
                .zip(self.shard_ingest_out.iter_mut())
                .enumerate()
                .map(|(sh, (s, o))| (sh, s, o))
                .collect();
            worker_pool::parallel_for_lanes(&mut shard_jobs, |_, _, (sh, shard, out)| {
                let sh_idx = *sh;
                out.hit_cells.clear();
                out.ray_targets.clear();
                let mut changed = false;
                let (mut prev_phys, mut prev_idx) = (u32::MAX, usize::MAX);
                for lane in lanes_ro {
                    for item in &lane.shard_buckets[sh_idx] {
                        if item.phys == prev_phys && prev_idx != usize::MAX {
                            if merge_point_bounds(
                                &mut shard.map.bounds[prev_idx], item.fx, item.fy, item.fz,
                            ) && !changed
                                && test_bit(occ_bits, item.phys as usize)
                            {
                                changed = true;
                            }
                            continue;
                        }
                        let (idx, first_this_scan, expanded) = shard.map.upsert_bounds_hashed(
                            item.phys,
                            item.h,
                            [item.fx, item.fy, item.fz, item.fx, item.fy, item.fz],
                            next_scan_off,
                        );
                        if expanded && !changed && test_bit(occ_bits, item.phys as usize) {
                            changed = true;
                        }
                        (prev_phys, prev_idx) = (item.phys, idx);
                        if first_this_scan {
                            let lx = (item.packed_lxyz & 0x7FF) as i32;
                            let ly = ((item.packed_lxyz >> 11) & 0x7FF) as i32;
                            let lz = (item.packed_lxyz >> 22) as i32;
                            out.hit_cells.push(item.phys);
                            out.ray_targets.push(RayTarget {
                                p: item.phys,
                                ex: item.fx as f64,
                                ey: item.fy as f64,
                                ez: item.fz as f64,
                                lx,
                                ly,
                                lz,
                            });
                        }
                    }
                }
                out.bounds_changed = changed;
            });

            for lane in &self.ingest_lanes[..n_lanes] {
                fov_az_hits |= lane.fov_az_hits;
                for (dst, &s) in fov_min_sq.iter_mut().zip(lane.fov_min_sq.iter()) {
                    if s < *dst {
                        *dst = s;
                    }
                }
                self.far_targets.extend_from_slice(&lane.far_targets);
            }
            for out in &self.shard_ingest_out {
                hit_bounds_changed |= out.bounds_changed;
                self.hit_cells.extend_from_slice(&out.hit_cells);
                self.ray_targets.extend_from_slice(&out.ray_targets);
            }
            self.finish_fov_sq(fov_az_hits, &fov_min_sq);
        } else {
            let (mut prev_phys, mut prev_sh, mut prev_idx, mut prev_far_p) =
                (u32::MAX, 0usize, usize::MAX, u32::MAX);
            for chunk in points_xyzh.chunks_exact(4) {
                let (fx, fy, fz) = (chunk[0], chunk[1], chunk[2]);
                let (px, py, pz) = (fx as f64, fy as f64, fz as f64);
                let (dx, dy, dz) = (px - ox, py - oy, pz - oz);
                let r_xy_sq = dx * dx + dy * dy;
                let dist_sq = r_xy_sq + dz * dz;
                if dist_sq.is_nan() || dist_sq < min_r_sq {
                    continue;
                }
                if dist_sq >= fov_min_r_sq && r_xy_sq >= 0.0225 && dist_sq.is_finite() {
                    record_fov_point(dx, dy, dz, r_xy_sq, dist_sq, &mut fov_az_hits, &mut fov_min_sq);
                }
                if dist_sq <= max_r_sq {
                    let lx_i = cell_floor(px, res) - orig_x;
                    let ly_i = cell_floor(py, res) - orig_y;
                    let lz_i = cell_floor(pz, res) - orig_z;
                    if (lx_i as u32) < (sx_i as u32)
                        && (ly_i as u32) < (sy_i as u32)
                        && (lz_i as u32) < (sz_i as u32)
                    {
                        let phys_u32 = (wrap_add(rz, lz_i as usize, sz) * plane
                            + wrap_add(ry, ly_i as usize, sy) * sx
                            + wrap_add(rx, lx_i as usize, sx)) as u32;
                        if phys_u32 == prev_phys && prev_idx != usize::MAX {
                            if merge_point_bounds(
                                &mut self.hit_bounds.shards[prev_sh].map.bounds[prev_idx], fx, fy, fz,
                            ) && !hit_bounds_changed
                                && test_bit(&self.occupied_bits, phys_u32 as usize)
                            {
                                hit_bounds_changed = true;
                            }
                            continue;
                        }
                        let (sh, idx, first_this_scan, expanded) =
                            self.hit_bounds.upsert_point(phys_u32, fx, fy, fz, next_scan_off);
                        if expanded
                            && !hit_bounds_changed
                            && test_bit(&self.occupied_bits, phys_u32 as usize)
                        {
                            hit_bounds_changed = true;
                        }
                        (prev_phys, prev_sh, prev_idx) = (phys_u32, sh, idx);
                        if first_this_scan {
                            self.hit_cells.push(phys_u32);
                            self.ray_targets.push(RayTarget {
                                p: phys_u32, ex: px, ey: py, ez: pz, lx: lx_i, ly: ly_i, lz: lz_i,
                            });
                        }
                        continue;
                    }
                }
                if let Some(target) = classify_far_ray(dx, dy, dz, dist_sq) {
                    if target.p != prev_far_p {
                        prev_far_p = target.p;
                        self.far_targets.push(target);
                    }
                }
            }
            self.finish_fov_sq(fov_az_hits, &fov_min_sq);
        }

        let dedup_rays = self.ray_targets.len() + self.far_targets.len() > 1500
            && sx <= 2048
            && sy <= 2048
            && sz <= 2048
            && self.ray_targets.len() <= 262_140
            && self.far_targets.len() <= 262_140;
        if !dedup_rays && self.far_targets.len() > 1 {
            self.far_targets.sort_unstable_by_key(|t| t.p);
            self.far_targets.dedup_by_key(|t| t.p);
        }

        // Phase 1: L2-hot bitset ray marking with Q58 3D DDA.
        self.ray_z_dirty.fill(0);
        self.drop_targets.clear();
        let ray_ctx = self.world_to_logical(ox, oy, oz).map(|(start_lx, start_ly, start_lz)| {
            let (gx0, gy0, gz0) = (ox / res, oy / res, oz / res);
            let gx0_fl = (orig_x + start_lx as i32) as f64;
            let gy0_fl = (orig_y + start_ly as i32) as f64;
            let gz0_fl = (orig_z + start_lz as i32) as f64;
            let start_px = wrap_add(rx, start_lx, sx);
            let start_py = wrap_add(ry, start_ly, sy);
            let start_pz = wrap_add(rz, start_lz, sz);
            let ctx = RayCtx {
                sx, sy, sz, rx, ry, rz, plane, orig_x, orig_y, orig_z,
                x0: start_lx as i32, y0: start_ly as i32, z0: start_lz as i32,
                start_px, start_py, start_pz,
                start_p: (start_pz * sy + start_py) * sx + start_px,
                ox, oy, oz, res, inv_res: self.inv_res,
                frac_pos_x: gx0_fl + 1.0 - gx0, frac_neg_x: gx0 - gx0_fl,
                frac_pos_y: gy0_fl + 1.0 - gy0, frac_neg_y: gy0 - gy0_fl,
                frac_pos_z: gz0_fl + 1.0 - gz0, frac_neg_z: gz0 - gz0_fl,
            };
            let near_targets: &[RayTarget] = if dedup_rays {
                dedup_rays_by_coarse_bucket(
                    ox, oy, oz, &self.ray_targets, &mut self.dedup_slots, &mut self.dedup_gen,
                    &mut self.dedup_ray_targets, &mut self.dedup_ray_dists,
                );
                &self.dedup_ray_targets
            } else {
                &self.ray_targets
            };
            for &t in near_targets {
                let dz = t.ez - oz;
                if dz >= -DROP_STEP_MARGIN_M {
                    continue;
                }
                let (dx, dy) = (t.ex - ox, t.ey - oy);
                if dz * dz <= DROP_MIN_SIN_SQ * (dx * dx + dy * dy + dz * dz) {
                    continue;
                }
                let z_cut = (t.ez + DROP_STEP_MARGIN_M - 0.5 * res).max(t.ez);
                if oz <= z_cut + 1e-6 {
                    continue;
                }
                let scale = ((oz - z_cut) / (-dz)).clamp(0.0, 1.0);
                let (ex, ey, ez) = (ox + dx * scale, oy + dy * scale, z_cut);
                let lx = (cell_floor(ex, res) - orig_x).clamp(0, sx_i - 1);
                let ly = (cell_floor(ey, res) - orig_y).clamp(0, sy_i - 1);
                let lz = (cell_floor(ez, res) - orig_z).clamp(0, sz_i - 1);
                if lx == ctx.x0 && ly == ctx.y0 && lz == ctx.z0 {
                    continue;
                }
                let p = (wrap_add(rz, lz as usize, sz) * plane
                    + wrap_add(ry, ly as usize, sy) * sx
                    + wrap_add(rx, lx as usize, sx)) as u32;
                self.drop_targets.push(RayTarget { p, ex, ey, ez, lx, ly, lz });
            }
            let far_targets: &[RayTarget] = if dedup_rays && self.far_targets.len() > 1 {
                dedup_rays_by_coarse_bucket(
                    ox, oy, oz, &self.far_targets, &mut self.dedup_slots, &mut self.dedup_gen,
                    &mut self.dedup_far_targets, &mut self.dedup_ray_dists,
                );
                &self.dedup_far_targets
            } else {
                &self.far_targets
            };
            trace_rays_batches(
                &mut self.ray_worker_masks, self.ray_seen_mask_len, self.ray_seen_words,
                self.ray_z_dirty.as_mut_slice(), &ctx, near_targets, far_targets, true,
            );
            ctx
        });

        // Exclude this scan's hit endpoints before Phase 2 so hit cells never receive a miss.
        let ray_mask_mut = self.ray_worker_masks[0].as_mut_slice();
        for &p in &self.hit_cells {
            clear_bit(ray_mask_mut, p as usize);
        }

        // Phase 2: dirty-Z-slice miss sweep + post-hit orthogonal free-neighbor mask stamping.
        if ray_ctx.is_some() {
            let n_words = self.ray_seen_words;
            let total_cells = self.log_odds.len();
            let ray_z_dirty = std::mem::take(&mut self.ray_z_dirty);
            let n_p2_threads = worker_pool::worker_threads();
            if n_p2_threads > 1 && (plane & 63) == 0 && sz >= 8 {
                let sw = plane >> 6;
                let n_lanes = n_p2_threads.min(sz / 4).max(1);
                let z_chunk = sz.div_ceil(n_lanes);
                let slice_words = sz * sw;
                let mut lanes: Vec<(
                    usize,
                    &mut [i8],
                    &mut [u64],
                    &mut [u64],
                    &mut [u64],
                    &mut [u64],
                    &mut [u64],
                    &mut [u32],
                    &mut [bool],
                    Vec<(usize, u32)>,
                )> = Vec::with_capacity(n_lanes);
                for (li, (((((((lo_c, occ_c), rf_c), sat_c), ever_c), ray_c), zocc_c), zrf_c)) in
                    self.log_odds
                        .chunks_mut(z_chunk * plane)
                        .zip(self.occupied_bits[..slice_words].chunks_mut(z_chunk * sw))
                        .zip(self.ray_free_bits[..slice_words].chunks_mut(z_chunk * sw))
                        .zip(self.saturated_free_bits[..slice_words].chunks_mut(z_chunk * sw))
                        .zip(self.ever_free_bits[..slice_words].chunks_mut(z_chunk * sw))
                        .zip(self.ray_worker_masks[0][..slice_words].chunks_mut(z_chunk * sw))
                        .zip(self.z_occ_counts.chunks_mut(z_chunk))
                        .zip(self.z_has_rf.chunks_mut(z_chunk))
                        .enumerate()
                {
                    lanes.push((
                        li * z_chunk, lo_c, occ_c, rf_c, sat_c, ever_c, ray_c, zocc_c, zrf_c,
                        Vec::new(),
                    ));
                }
                let dirty_ro = &ray_z_dirty;
                worker_pool::parallel_for_lanes(
                    &mut lanes,
                    |_, _, (pz_start, lo_c, occ_c, rf_c, sat_c, ever_c, ray_c, zocc_c, zrf_c, cleared)| {
                        let pz0 = *pz_start;
                        let n_z = zocc_c.len();
                        for rel_z in 0..n_z {
                            let pz = pz0 + rel_z;
                            if !test_bit(dirty_ro, pz) {
                                continue;
                            }
                            let w_off = rel_z * sw;
                            let lo_z_off = rel_z * plane;
                            let p_z_base = pz * plane;
                            let mut has_rf = zrf_c[rel_z];
                            for w_rel in 0..sw {
                                let wi = w_off + w_rel;
                                let w_seen = ray_c[wi];
                                if w_seen == 0 {
                                    continue;
                                }
                                let mut w = w_seen & !sat_c[wi];
                                if w == 0 {
                                    continue;
                                }
                                let base_local = lo_z_off + (w_rel << 6);
                                if (occ_c[wi] & w) == 0 {
                                    let rf_w = rf_c[wi];
                                    if (w & !rf_w) != 0 {
                                        rf_c[wi] = rf_w | w;
                                        has_rf = true;
                                    }
                                    let sat_set = apply_miss_word_free(
                                        &mut lo_c[base_local..base_local + 64],
                                        w,
                                    );
                                    if sat_set != 0 {
                                        sat_c[wi] |= sat_set;
                                        ever_c[wi] |= sat_set;
                                    }
                                } else {
                                    let base_global = p_z_base + (w_rel << 6);
                                    let (mut occ_w, mut rf_w, mut sat_w, mut ever_w) =
                                        (occ_c[wi], rf_c[wi], sat_c[wi], ever_c[wi]);
                                    while w != 0 {
                                        let tz = w.trailing_zeros() as usize;
                                        w &= w - 1;
                                        let bit = 1u64 << tz;
                                        let lp = base_local + tz;
                                        let next = lo_c[lp].saturating_add(L_MISS).max(L_MIN);
                                        lo_c[lp] = next;
                                        if next >= L_OCC_EXIT {
                                            continue;
                                        }
                                        if next == L_MIN {
                                            sat_w |= bit;
                                            ever_w |= bit;
                                        }
                                        if (occ_w & bit) != 0 {
                                            occ_w &= !bit;
                                            zocc_c[rel_z] -= 1;
                                            cleared.push((pz, (base_global + tz) as u32));
                                        }
                                        if (rf_w & bit) == 0 {
                                            rf_w |= bit;
                                            has_rf = true;
                                        }
                                    }
                                    occ_c[wi] = occ_w;
                                    rf_c[wi] = rf_w;
                                    sat_c[wi] = sat_w;
                                    ever_c[wi] = ever_w;
                                    ray_c[wi] &= rf_w;
                                }
                            }
                            zrf_c[rel_z] = has_rf;
                        }
                    },
                );
                let mut total_cleared = 0usize;
                for (_, _, _, _, _, _, _, _, _, cleared) in &lanes {
                    total_cleared += cleared.len();
                    for &(pz, p_u32) in cleared {
                        self.hit_bounds.remove(p_u32);
                        let lz = unwrap_sub(pz, rz, sz);
                        set_bit(&mut self.occ_z_dirty, lz);
                    }
                }
                self.occupied_count -= total_cleared;
            } else {
                for_each_dirty_z_word_range(&ray_z_dirty, sz, plane, n_words, |pz, wi0, wi1| {
                    for wi in wi0..wi1 {
                        let w_seen = self.ray_worker_masks[0][wi];
                        if w_seen == 0 {
                            continue;
                        }
                        let mut w = w_seen & !self.saturated_free_bits[wi];
                        if w == 0 {
                            continue;
                        }
                        let base = wi << 6;
                        if (self.occupied_bits[wi] & w) == 0 {
                            let rf_w = self.ray_free_bits[wi];
                            if (w & !rf_w) != 0 {
                                self.ray_free_bits[wi] = rf_w | w;
                                mark_word_z_flags(&mut self.z_has_rf, base, pz, plane, sz);
                            }
                            let sat_set = apply_miss_word_free(
                                &mut self.log_odds[base..(base + 64).min(total_cells)],
                                w,
                            );
                            if sat_set != 0 {
                                self.saturated_free_bits[wi] |= sat_set;
                                self.ever_free_bits[wi] |= sat_set;
                            }
                        } else {
                            while w != 0 {
                                let tz = w.trailing_zeros() as usize;
                                w &= w - 1;
                                self.apply_miss_phys_deferred(base + tz);
                            }
                            self.ray_worker_masks[0][wi] &= self.ray_free_bits[wi];
                        }
                    }
                });
            }

            let ray_mask: &[u64] = &self.ray_worker_masks[0];
            let (z_wrap, y_wrap, x_wrap) = ((sz - 1) * plane, plane - sx, sx - 1);
            let rx_last = if rx == 0 { sx - 1 } else { rx - 1 };
            let ry_last = if ry == 0 { sy - 1 } else { ry - 1 };
            let rz_last = if rz == 0 { sz - 1 } else { rz - 1 };
            let (div_plane, div_sx) = (self.div_plane, self.div_sx);
            let z_dirty_small = sz <= 128;
            let z_dirty_u128 = if z_dirty_small {
                (ray_z_dirty[0] as u128)
                    | ((*ray_z_dirty.get(1).unwrap_or(&0) as u128) << 64)
            } else {
                0
            };
            let z_is_dirty = |pz_idx: usize| -> bool {
                if z_dirty_small {
                    (z_dirty_u128 & (1u128 << pz_idx)) != 0
                } else {
                    test_bit(&ray_z_dirty, pz_idx)
                }
            };
            let update_shard_meta = |shard: &mut HitBoundsShard| {
                for meta_slot in &mut shard.map.meta {
                    let mv = *meta_slot;
                    let old_m = hit_meta_free_mask(mv);
                    if hit_meta_scan_off(mv) == next_scan_off || old_m == 0b0011_1111 {
                        continue;
                    }
                    let mut m = old_m;
                    let p = hit_meta_phys(mv) as usize;
                    let pz = div_plane.div(p);
                    if (m & 0x0F) != 0x0F && z_is_dirty(pz) {
                        let rem = p - pz * plane;
                        let py = div_sx.div(rem);
                        let px = rem - py * sx;
                        if (m & 1) == 0 && px != rx && test_bit(ray_mask, if px == 0 { p + x_wrap } else { p - 1 }) { m |= 1; }
                        if (m & 2) == 0 && px != rx_last && test_bit(ray_mask, if px + 1 == sx { p - x_wrap } else { p + 1 }) { m |= 2; }
                        if (m & 4) == 0 && py != ry && test_bit(ray_mask, if py == 0 { p + y_wrap } else { p - sx }) { m |= 4; }
                        if (m & 8) == 0 && py != ry_last && test_bit(ray_mask, if py + 1 == sy { p - y_wrap } else { p + sx }) { m |= 8; }
                    }
                    if (m & 16) == 0 && pz != rz {
                        let pz_dn = if pz == 0 { sz - 1 } else { pz - 1 };
                        if z_is_dirty(pz_dn) && test_bit(ray_mask, if pz == 0 { p + z_wrap } else { p - plane }) {
                            m |= 16;
                        }
                    }
                    if (m & 32) == 0 && pz != rz_last {
                        let pz_up = if pz + 1 == sz { 0 } else { pz + 1 };
                        if z_is_dirty(pz_up) && test_bit(ray_mask, if pz + 1 == sz { p - z_wrap } else { p + plane }) {
                            m |= 32;
                        }
                    }
                    if m != old_m {
                        *meta_slot = (mv & !((0x3Fu64) << HIT_FREE_SHIFT)) | ((m as u64) << HIT_FREE_SHIFT);
                    }
                }
            };
            if n_p2_threads > 1 && self.hit_bounds.len() >= 2048 {
                worker_pool::parallel_for_lanes(&mut self.hit_bounds.shards, |_, _, shard| {
                    update_shard_meta(shard);
                });
            } else {
                for shard in &mut self.hit_bounds.shards {
                    update_shard_meta(shard);
                }
            }

            for_each_dirty_z_word_range(&ray_z_dirty, sz, plane, n_words, |_, wi0, wi1| {
                self.ray_worker_masks[0][wi0..wi1].fill(0);
            });
            self.ray_z_dirty = ray_z_dirty;
        }

        // Phase 3: apply scan hits.
        for i in 0..self.ray_targets.len() {
            let t = self.ray_targets[i];
            self.apply_hit_phys_deferred(t.p as usize, t.lz as usize);
        }
        if self.min_hits >= 2 {
            self.defer_isolated_single_hits();
        }

        // Phase 4: decay stale drop-evidence `known_free_bits` and stamp fresh downward drop rays.
        let mut drop_changed = false;
        if next_scan.is_multiple_of(DROP_FREE_DECAY_STRIDE) && self.known_free_count > 0 {
            drop_changed |= self.decay_drop_free_bits();
        }
        if let Some(ctx) = ray_ctx {
            if !self.drop_targets.is_empty() {
                self.ray_z_dirty.fill(0);
                trace_rays_batches(
                    &mut self.ray_worker_masks, self.ray_seen_mask_len, self.ray_seen_words,
                    self.ray_z_dirty.as_mut_slice(), &ctx, &self.drop_targets, &[], false,
                );
                let ray_mask_mut = self.ray_worker_masks[0].as_mut_slice();
                for &p in &self.hit_cells {
                    clear_bit(ray_mask_mut, p as usize);
                }
                let n_words = self.ray_seen_words;
                let ray_z_dirty = std::mem::take(&mut self.ray_z_dirty);
                for_each_dirty_z_word_range(&ray_z_dirty, sz, plane, n_words, |pz, wi0, wi1| {
                    for wi in wi0..wi1 {
                        let w_seen = self.ray_worker_masks[0][wi];
                        if w_seen == 0 {
                            continue;
                        }
                        self.ray_worker_masks[0][wi] = 0;
                        let w = w_seen & !self.occupied_bits[wi];
                        if w == 0 {
                            continue;
                        }
                        let kf_w = self.known_free_bits[wi];
                        let newly = w & !kf_w;
                        if newly != 0 {
                            self.known_free_bits[wi] = kf_w | newly;
                            self.known_free_count += newly.count_ones() as usize;
                            drop_changed = true;
                            mark_word_z_flags(&mut self.z_has_kf, wi << 6, pz, plane, sz);
                        }
                        self.drop_fresh_bits[wi] |= w;
                    }
                });
                self.ray_z_dirty = ray_z_dirty;
            }
        }

        let geom_changed = self.generation < 2
            || self.all_slices_dirty
            || self.occ_z_dirty.iter().any(|&w| w != 0)
            || drop_changed
            || hit_bounds_changed
            || self.known_free_count != prev_kf;
        self.mark_render_dirty();

        self.scan_seq = next_scan;
        if geom_changed {
            self.generation = self.generation.wrapping_add(1);
        }
        self.meta()
    }
}
