//! In-process 3D rolling occupancy grid with shifted-Minkowski body-window inflation.
//!
//! Preserves all measured 3D occupied voxels (including ground and stairs) and
//! known-free evidence while inflating each occupied cell `z_occ` strictly into
//! `[z_occ + inflate_z_min_m, z_occ + inflate_z_max_m]`. In ground-hugging mode
//! (`[-body_height, -step_clearance]`), ground voxels never collide with a
//! ground-level query while obstacles above `step_clearance` and overhangs below
//! `body_height` are conservatively blocked.

use std::sync::atomic::{AtomicI32, AtomicU32, AtomicU64, AtomicUsize, Ordering};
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
use raycast::*;

// Quantized log-odds (1 byte/cell = 4 MB for 200x200x100 vs 16 MB for f32).
// Frame-1 hits block immediately; fresh wall hits (0 -> +12) survive 1 grazing miss
// (+4 >= L_OCC_EXIT) before clearing on the 2nd miss (-4), single hits in saturated
// free space (-32 -> -20) clear on 1 miss (-28), and static L_MAX saturation takes
// 9 consecutive hits (~0.9 s at 10 Hz) so slow pedestrians stay transient past MotionLayer confirm.
const L_HIT: i8 = 12;
const L_MISS: i8 = -8;
const L_MIN: i8 = -32;
const L_MAX: i8 = 100;
// Dynablox ever-free cap: voxels previously confirmed saturated-free (L_MIN, >=4 misses)
// still block immediately when hit (>= L_OCC_EXIT) but never lock as permanent L_MAX walls,
// so a pedestrian stopping in an aisle clears quickly once they walk away.
const L_EVER_FREE_MAX: i8 = 36;
const L_OCC_EXIT: i8 = 4;
// Spherical min-range buffer for STVL/M-detector FOV open-sky ghost decay:
// 72 azimuth bins (5 deg) x 16 elevation bins (3 deg, covering [-8 deg, +40 deg]).
const FOV_AZ_BINS: usize = 72;
const FOV_EL_BINS: usize = 16;
const FOV_BINS: usize = FOV_AZ_BINS * FOV_EL_BINS;
const FOV_EL_MIN_RAD: f64 = -8.0 * std::f64::consts::PI / 180.0;
const FOV_EL_STEP_RAD: f64 = 3.0 * std::f64::consts::PI / 180.0;
const FOV_AZ_STEP_RAD: f64 = (2.0 * std::f64::consts::PI) / (FOV_AZ_BINS as f64);
const FOV_CLEAR_MARGIN_M: f32 = 0.35;
// Downward cliff/drop evidence thresholds: only non-truncated rays steeper than -10 deg
// write drop-evidence `known_free_bits` strictly > DROP_STEP_MARGIN_M above the hit point,
// decaying every DROP_FREE_DECAY_STRIDE scans (~1.5-3.0 s TTL at 10 Hz).
const DROP_MIN_SIN_PITCH: f64 = 0.173_648_177_666_930_33; // sin(10 deg)
const DROP_MIN_SIN_SQ: f64 = DROP_MIN_SIN_PITCH * DROP_MIN_SIN_PITCH;
const DROP_STEP_MARGIN_M: f64 = 0.25;
const DROP_FREE_DECAY_STRIDE: u64 = 15;
// Guarantees log_odds == L_MIN implies cell was last updated by a miss (never an
// unresolved hit or untouched cell), so trace_ray_clear only needs `log_odds > L_MIN`.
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
struct NearAgg {
    phys: u32,
    bounds: [f32; 6],
    ex: f32,
    ey: f32,
    ez: f32,
    lx: i16,
    ly: i16,
    lz: i16,
}

struct LocalIngestLane {
    buckets: [Vec<NearAgg>; HIT_BOUNDS_SHARDS],
    far_targets: Vec<RayTarget>,
}

impl Default for LocalIngestLane {
    fn default() -> Self {
        Self {
            buckets: std::array::from_fn(|_| Vec::new()),
            far_targets: Vec::new(),
        }
    }
}

impl LocalIngestLane {
    fn clear(&mut self) {
        for b in &mut self.buckets {
            b.clear();
        }
        self.far_targets.clear();
    }
}

// Fast unsigned integer division by constant runtime divisor via 64-bit reciprocal.
#[derive(Clone, Copy, Debug)]
struct FastDiv {
    div: usize,
    mul: u64,
    shift: u32,
}

impl FastDiv {
    fn new(d: usize) -> Self {
        debug_assert!(d > 0);
        if d.is_power_of_two() {
            Self { div: d, mul: 0, shift: d.trailing_zeros() }
        } else {
            let sh = (usize::BITS - 1) - d.leading_zeros();
            let mul = (1u128 << (64 + sh)).div_ceil(d as u128) as u64;
            Self { div: d, mul, shift: sh }
        }
    }

    #[inline(always)]
    fn div_rem(self, n: usize) -> (usize, usize) {
        if self.mul == 0 {
            let q = n >> self.shift;
            return (q, n & (self.div - 1));
        }
        let q = (((n as u128) * (self.mul as u128)) >> (64 + self.shift)) as usize;
        (q, n - q * self.div)
    }
}

// Precomputed horizontal symmetric shift-OR step (`dst = src | (src << d) | (src >> d)`).

// disk dilation on ticks that only consume raw `u128` column bitmasks.
struct RenderCache {
    measured_row_bits: Vec<u64>,
    measured_slice_nonempty: Vec<bool>,
    inflated_row_bits: Vec<u64>,
    z_inf_counts: Vec<u32>,
    inflated_count: usize,
    measured_packed: Vec<u8>,
    inflated_packed: Vec<u8>,
    meas_z_dirty: Vec<u64>,
    meas_all_dirty: bool,
    inf_src_z_dirty: Vec<u64>,
    inf_all_dirty: bool,
    inf_z_dirty: Vec<u64>,
    tmp_z_plane: Vec<u64>,
    dilate_scratch: Vec<u64>,
}

pub struct LocalObstacleMap {
    cfg: LocalMapConfig,
    inv_res: f64,
    sx: usize,
    sy: usize,
    sz: usize,
    plane_xy: usize,
    row_words: usize,
    row_tail_mask: u64,
    plane_words_padded: usize,
    pack_cached: bool,
    div_plane: FastDiv,
    div_sx: FastDiv,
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
    spans: Vec<InflationSpan>,
    dilate_plan: Vec<DilateStep>,
    span_slots: Vec<(i32, usize)>,
    dilate_slots: usize,

    // Physical-indexed ring storage: phys = (pz * sy + py) * sx + px
    log_odds: Vec<i8>,
    occupied_bits: Vec<u64>,
    // General ray-cleared air (all ray directions) used for occupancy clearing, clear-column
    // extraction, and ghost pruning.
    ray_free_bits: Vec<u64>,
    // Directional downward drop/cliff evidence (uz < -sin(10 deg), strictly > max_step above hit)
    // with periodic epoch decay via `drop_fresh_bits`, exported via `pack_known_free`/`pack_z_cols_u128`.
    known_free_bits: Vec<u64>,
    drop_fresh_bits: Vec<u64>,
    // Bit p is 1 iff log_odds[p] == L_MIN (guarantees !occupied && ray_free).
    saturated_free_bits: Vec<u64>,
    // Dynablox ever-free bitmask: set once a voxel reaches L_MIN (saturated free air) and
    // cleared only on ring-slide eviction or full map reset.
    ever_free_bits: Vec<u64>,
    // Per-scan spherical min-range depth buffer and active azimuth bitmask for FOV open-sky decay.
    fov_min_range: Vec<f32>,
    fov_az_hits: u128,
    // Per-physical-Z occupied counts and conservative free flags (skip empty slices).
    z_occ_counts: Vec<u32>,
    z_has_rf: Vec<bool>,
    z_has_kf: Vec<bool>,

    // Pending dirty flags from the current mutation, transferred into `render_cache` lazily.
    occ_z_dirty: Vec<u64>,
    all_slices_dirty: bool,
    render_cache: Mutex<RenderCache>,

    // Per-occupied-cell actual LiDAR hit AABB, last-hit scan sequence, and 6-neighbor free mask.
    hit_bounds: HitBoundsSharded,

    // Reusable per-scan scratch (zero allocations after first scan)
    // ray_seen_mask (physical-indexed, power-of-2 len for bounds-check-free masked writes)
    // deduplicates hits during ingest, then collects all cleared ray voxels in Phase 1.
    ray_seen_words: usize,
    ray_seen_mask_len: usize,
    ray_worker_masks: Vec<Vec<u64>>,
    ingest_lanes: Vec<LocalIngestLane>,
    ray_z_dirty: Vec<u64>,
    hit_cells: Vec<u32>,
    ray_targets: Vec<RayTarget>,
    far_targets: Vec<RayTarget>,
    hit_z_counts: Vec<u32>,
    hit_z_offsets: Vec<usize>,
    hit_z_sorted: Vec<u32>,
    // Packed 8-byte coarse dedup slots: (gen: u16 << 48) | (key30 << 18) | out_idx18.
    dedup_slots: Vec<u64>,
    dedup_gen: u16,
    dedup_ray_targets: Vec<RayTarget>,
    dedup_far_targets: Vec<RayTarget>,
    dedup_ray_dists: Vec<f32>,
    drop_targets: Vec<RayTarget>,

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
        let sx = cfg.size_x;
        let sy = cfg.size_y;
        let sz = cfg.size_z;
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
            if rem_sq < 0.0 {
                continue;
            }
            let x_max = rem_sq.sqrt().floor() as i32;
            spans.push(InflationSpan {
                dy,
                x_min: -x_max,
                x_max,
            });
        }
        if spans.is_empty() {
            spans.push(InflationSpan {
                dy: 0,
                x_min: 0,
                x_max: 0,
            });
        }

        let (dilate_plan, span_slots, dilate_slots) = build_dilate_plan(&spans);
        let row_words = sx.div_ceil(64);
        let row_tail_mask = if (sx & 63) == 0 {
            u64::MAX
        } else {
            (1u64 << (sx & 63)) - 1
        };
        let plane_words_padded = sy * row_words;
        let pack_cached = (plane_xy & 7) == 0;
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
            row_words,
            row_tail_mask,
            plane_words_padded,
            pack_cached,
            div_plane: FastDiv::new(plane_xy),
            div_sx: FastDiv::new(sx),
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
            spans,
            dilate_plan,
            span_slots,
            dilate_slots,
            log_odds: vec![0; total_cells],
            // +2 trailing sentinel words allow branchless 4-word row loads across every row.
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
                // Legacy 3D inflation buffers are allocated lazily only if `pack_inflated`
                // or `is_inflated_occupied_logical` is explicitly requested (navd skips it).
                inflated_row_bits: Vec::new(),
                z_inf_counts: vec![0; sz],
                inflated_count: 0,
                measured_packed: if pack_cached { vec![0; bitmap_bytes] } else { Vec::new() },
                inflated_packed: Vec::new(),
                meas_z_dirty: vec![0; z_words],
                meas_all_dirty: false,
                inf_src_z_dirty: vec![0; z_words],
                inf_all_dirty: false,
                inf_z_dirty: vec![0; z_words],
                tmp_z_plane: Vec::new(),
                dilate_scratch: Vec::new(),
            }),
            hit_bounds: HitBoundsSharded::with_capacity(8192),
            ray_seen_words: words,
            ray_seen_mask_len: words.next_power_of_two(),
            ray_worker_masks: vec![vec![0u64; words.next_power_of_two()]],
            ingest_lanes: Vec::new(),
            ray_z_dirty: vec![0; z_words],
            hit_cells: Vec::with_capacity(4096),
            ray_targets: Vec::with_capacity(4096),
            far_targets: Vec::with_capacity(512),
            hit_z_counts: vec![0; sz],
            hit_z_offsets: vec![0; sz + 1],
            hit_z_sorted: Vec::with_capacity(4096),
            dedup_slots: Vec::new(),
            dedup_gen: 0,
            dedup_ray_targets: Vec::new(),
            dedup_far_targets: Vec::new(),
            dedup_ray_dists: Vec::new(),
            drop_targets: Vec::with_capacity(1024),
            min_hits: 1,
        })
    }

    /// Require >= `min_hits` hits before an isolated 1-voxel glint becomes occupied.
    /// Multi-voxel surfaces and obstacles (any occupied 26-neighbor) always confirm on frame 1.
    pub fn set_min_hits(&mut self, min_hits: u32) {
        self.min_hits = min_hits.clamp(1, 4);
    }

    fn defer_isolated_single_hits(&mut self) {
        if self.ray_targets.is_empty() {
            return;
        }
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let mut to_defer: Vec<(usize, usize)> = Vec::new();
        for t in &self.ray_targets {
            let p = t.p as usize;
            if !test_bit(&self.occupied_bits, p) || self.log_odds[p] > L_HIT {
                continue;
            }
            let lx = t.lx as usize;
            let ly = t.ly as usize;
            let lz = t.lz as usize;
            // If this voxel sits directly atop an occupied floor cell (`lz - 1`), require at
            // least one same-layer or upper (`nz >= lz`) neighbor so single hovering floor-skirt
            // noise glints defer instead of confirming on frame 1; diagonal stair treads where
            // `(lx, ly, lz - 1)` is empty still accept `nz = lz - 1` support.
            let dn_occupied = lz > 0
                && test_bit(
                    &self.occupied_bits,
                    wrap_add(rz, lz - 1, sz) * plane
                        + wrap_add(ry, ly, sy) * sx
                        + wrap_add(rx, lx, sx),
                );
            let x0 = lx.saturating_sub(1);
            let x1 = (lx + 1).min(sx - 1);
            let y0 = ly.saturating_sub(1);
            let y1 = (ly + 1).min(sy - 1);
            let z0 = if dn_occupied { lz } else { lz.saturating_sub(1) };
            let z1 = (lz + 1).min(sz - 1);
            let mut has_nb = false;
            'nb: for nz in z0..=z1 {
                let pz_off = wrap_add(rz, nz, sz) * plane;
                for ny in y0..=y1 {
                    let py_off = pz_off + wrap_add(ry, ny, sy) * sx;
                    for nx in x0..=x1 {
                        if nx == lx && ny == ly && nz == lz {
                            continue;
                        }
                        if test_bit(&self.occupied_bits, py_off + wrap_add(rx, nx, sx)) {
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
            if test_bit(&self.occupied_bits, p) {
                clear_bit(&mut self.occupied_bits, p);
                self.hit_bounds.remove(p as u32);
                self.occupied_count = self.occupied_count.saturating_sub(1);
                let pz = wrap_add(rz, lz, sz);
                self.z_occ_counts[pz] = self.z_occ_counts[pz].saturating_sub(1);
                set_bit(&mut self.occ_z_dirty, lz);
            }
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
        cache.measured_packed.fill(0);
        cache.inflated_packed.fill(0);
        cache.meas_z_dirty.fill(0);
        cache.meas_all_dirty = false;
        cache.inf_src_z_dirty.fill(0);
        cache.inf_all_dirty = false;
        cache.inf_z_dirty.fill(0);
        self.hit_bounds.clear();
        for lane in &mut self.ingest_lanes {
            lane.clear();
        }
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

    pub fn clear_occupied_box_deferred(&mut self, min_xyz: [f64; 3], max_xyz: [f64; 3]) -> usize {
        self.clear_occupied_box_impl(min_xyz, max_xyz, false)
    }

    /// Clear transient occupied voxels inside `[min_xyz, max_xyz]` while preserving saturated
    /// static wall/structure cells (`log_odds >= L_MAX`) so dynamic wakes near walls do not carve them.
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
            let mut slice_cleared = 0usize;
            for ly in y0 as usize..=y1 as usize {
                let row = z_base + wrap_add(self.ring[1], ly, self.sy) * self.sx;
                for lx in x0 as usize..=x1 as usize {
                    let p = row + wrap_add(self.ring[0], lx, self.sx);
                    if preserve_saturated && self.log_odds[p] >= L_MAX {
                        continue;
                    }
                    let was_occ = test_bit(&self.occupied_bits, p);
                    if !was_occ && self.log_odds[p] <= 0 {
                        continue;
                    }
                    if was_occ {
                        clear_bit(&mut self.occupied_bits, p);
                        self.occupied_count -= 1;
                        self.z_occ_counts[pz] -= 1;
                        self.hit_bounds.remove(p as u32);
                        self.log_odds[p] = 0;
                        cleared += 1;
                        slice_cleared += 1;
                    } else if self.log_odds[p] > 0 {
                        self.log_odds[p] = 0;
                    }
                }
            }
            if slice_cleared > 0 {
                set_bit(&mut self.occ_z_dirty, lz);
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

    /// Return exact metric `(min_z, max_z)` hit bounds (world meters) for logical voxel
    /// `(lx, ly, lz)`, or `None` when unoccupied or absent from `hit_bounds`.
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
        let px = wrap_add(self.ring[0], lx, self.sx);
        let py = wrap_add(self.ring[1], ly, self.sy);
        let pz = wrap_add(self.ring[2], lz, self.sz);
        (pz * self.sy + py) * self.sx + px
    }

    #[cfg(test)]
    #[inline(always)]
    fn logical_index(&self, lx: usize, ly: usize, lz: usize) -> usize {
        (lz * self.sy + ly) * self.sx + lx
    }

    #[inline(always)]
    fn world_to_logical(&self, x: f64, y: f64, z: f64) -> Option<(usize, usize, usize)> {
        let res = self.cfg.resolution_m;
        let gx = cell_floor(x, res);
        let gy = cell_floor(y, res);
        let gz = cell_floor(z, res);
        let lx = gx - self.origin_cell[0];
        let ly = gy - self.origin_cell[1];
        let lz = gz - self.origin_cell[2];
        if lx < 0
            || ly < 0
            || lz < 0
            || lx >= self.sx as i32
            || ly >= self.sy as i32
            || lz >= self.sz as i32
        {
            return None;
        }
        Some((lx as usize, ly as usize, lz as usize))
    }


    pub fn update(&mut self, sensor_origin: [f64; 3], points_xyzh: &[f32]) -> LocalMapMeta {
        if !sensor_origin[0].is_finite()
            || !sensor_origin[1].is_finite()
            || !sensor_origin[2].is_finite()
        {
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
        self.record_fov_scan(sensor_origin, points_xyzh);
        let prev_kf = self.known_free_count;

        let min_r_sq = (self.cfg.min_range_m * self.cfg.min_range_m).max(1e-12);
        let max_r = self.cfg.max_ray_range_m;
        let max_r_sq = max_r * max_r;
        let ox = sensor_origin[0];
        let oy = sensor_origin[1];
        let oz = sensor_origin[2];
        let inv_res = self.inv_res;
        let orig_x = self.origin_cell[0];
        let orig_y = self.origin_cell[1];
        let orig_z = self.origin_cell[2];
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let sx_i = sx as i32;
        let sy_i = sy as i32;
        let sz_i = sz as i32;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let plane = self.plane_xy;
        let dp_bx = (orig_x + sx_i) as f64 * res - ox;
        let dn_bx = orig_x as f64 * res - ox;
        let dp_by = (orig_y + sy_i) as f64 * res - oy;
        let dn_by = orig_y as f64 * res - oy;
        let dp_bz = (orig_z + sz_i) as f64 * res - oz;
        let dn_bz = orig_z as f64 * res - oz;
        let clip_ray = |rdx: f64, rdy: f64, rdz: f64| -> Option<(f64, f64, f64)> {
            let mut exit_t = f64::MAX;
            for &(d, dp, dn) in &[(rdx, dp_bx, dn_bx), (rdy, dp_by, dn_by), (rdz, dp_bz, dn_bz)] {
                if d.abs() > 1e-12 {
                    let t1 = dp / d;
                    let t2 = dn / d;
                    if t1 > 0.0 && t1 < exit_t { exit_t = t1; }
                    if t2 > 0.0 && t2 < exit_t { exit_t = t2; }
                }
            }
            if !exit_t.is_finite() || exit_t >= f64::MAX * 0.5 || exit_t <= 1e-3 {
                return None;
            }
            let t = (exit_t - 1e-3).clamp(0.0, 1.0);
            Some((ox + rdx * t, oy + rdy * t, oz + rdz * t))
        };
        let make_far_target = |ex: f64, ey: f64, ez: f64| -> Option<RayTarget> {
            let lx_i = cell_floor(ex, res) - orig_x;
            let ly_i = cell_floor(ey, res) - orig_y;
            let lz_i = cell_floor(ez, res) - orig_z;
            if (lx_i as u32) < (sx_i as u32)
                && (ly_i as u32) < (sy_i as u32)
                && (lz_i as u32) < (sz_i as u32)
            {
                let phys = (wrap_add(rz, lz_i as usize, sz) * plane
                    + wrap_add(ry, ly_i as usize, sy) * sx
                    + wrap_add(rx, lx_i as usize, sx)) as u32;
                Some(RayTarget { p: phys, ex, ey, ez, lx: lx_i, ly: ly_i, lz: lz_i })
            } else {
                None
            }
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
        let mut prev_phys: u32 = u32::MAX;
        let mut prev_sh: usize = 0;
        let mut prev_idx: usize = usize::MAX;
        let mut prev_far_p: u32 = u32::MAX;
        let mut hit_bounds_changed = false;
        let n_pts = points_xyzh.len() / 4;
        let threads = worker_pool::worker_threads();

        if n_pts >= 4096 && threads > 1 {
            let n_lanes = threads.min(n_pts / 2048).max(2);
            let mut lanes = std::mem::take(&mut self.ingest_lanes);
            if lanes.len() < n_lanes {
                lanes.resize_with(n_lanes, LocalIngestLane::default);
            }
            worker_pool::parallel_for_lanes(&mut lanes[..n_lanes], |lane_idx, total, lane| {
                lane.clear();
                let chunk_pts = n_pts.div_ceil(total);
                let start = (lane_idx * chunk_pts).min(n_pts);
                let end = (start + chunk_pts).min(n_pts);
                const L1_SIZE: usize = 4096;
                const L1_MASK: usize = L1_SIZE - 1;
                let mut cache_phys = [u32::MAX; L1_SIZE];
                let mut cache_sh = [0u8; L1_SIZE];
                let mut cache_idx = [0u32; L1_SIZE];
                let mut l_prev_phys: u32 = u32::MAX;
                let mut l_prev_sh: usize = 0;
                let mut l_prev_idx: usize = usize::MAX;
                let mut l_prev_far_p: u32 = u32::MAX;
                for chunk in points_xyzh[start * 4..end * 4].chunks_exact(4) {
                    let (fx, fy, fz) = (chunk[0], chunk[1], chunk[2]);
                    let (px, py, pz) = (fx as f64, fy as f64, fz as f64);
                    let (dx, dy, dz) = (px - ox, py - oy, pz - oz);
                    let dist_sq = dx * dx + dy * dy + dz * dz;
                    if dist_sq.is_nan() || dist_sq < min_r_sq {
                        continue;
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
                            if phys_u32 == l_prev_phys && l_prev_idx != usize::MAX {
                                merge_point_bounds(
                                    &mut lane.buckets[l_prev_sh][l_prev_idx].bounds, fx, fy, fz,
                                );
                                continue;
                            }
                            let h = hit_hash(phys_u32);
                            let slot = (h as usize) & L1_MASK;
                            if cache_phys[slot] == phys_u32 {
                                let sh = cache_sh[slot] as usize;
                                let idx = cache_idx[slot] as usize;
                                merge_point_bounds(&mut lane.buckets[sh][idx].bounds, fx, fy, fz);
                                l_prev_phys = phys_u32;
                                l_prev_sh = sh;
                                l_prev_idx = idx;
                                continue;
                            }
                            let sh = ((h >> 16) as usize) & (HIT_BOUNDS_SHARDS - 1);
                            let bvec = &mut lane.buckets[sh];
                            let idx = bvec.len();
                            bvec.push(NearAgg {
                                phys: phys_u32,
                                bounds: [fx, fy, fz, fx, fy, fz],
                                ex: fx,
                                ey: fy,
                                ez: fz,
                                lx: lx_i as i16,
                                ly: ly_i as i16,
                                lz: lz_i as i16,
                            });
                            cache_phys[slot] = phys_u32;
                            cache_sh[slot] = sh as u8;
                            cache_idx[slot] = idx as u32;
                            l_prev_phys = phys_u32;
                            l_prev_sh = sh;
                            l_prev_idx = idx;
                            continue;
                        }
                    }
                    if let Some(target) = classify_far_ray(dx, dy, dz, dist_sq) {
                        if target.p != l_prev_far_p {
                            l_prev_far_p = target.p;
                            lane.far_targets.push(target);
                        }
                    }
                }
            });

            let lanes_ro = &lanes[..n_lanes];
            let occ_bits = &self.occupied_bits;
            worker_pool::parallel_for_lanes(&mut self.hit_bounds.shards, |sh, _, shard| {
                shard.out_hit_cells.clear();
                shard.out_ray_targets.clear();
                shard.out_bounds_changed = false;
                for lane in lanes_ro {
                    for agg in &lane.buckets[sh] {
                        let (_, first_this_scan, expanded) =
                            shard.map.upsert_bounds(agg.phys, agg.bounds, next_scan_off);
                        if expanded && test_bit(occ_bits, agg.phys as usize) {
                            shard.out_bounds_changed = true;
                        }
                        if first_this_scan {
                            shard.out_hit_cells.push(agg.phys);
                            shard.out_ray_targets.push(RayTarget {
                                p: agg.phys,
                                ex: agg.ex as f64,
                                ey: agg.ey as f64,
                                ez: agg.ez as f64,
                                lx: agg.lx as i32,
                                ly: agg.ly as i32,
                                lz: agg.lz as i32,
                            });
                        }
                    }
                }
            });

            for shard in &self.hit_bounds.shards {
                hit_bounds_changed |= shard.out_bounds_changed;
                self.hit_cells.extend_from_slice(&shard.out_hit_cells);
                self.ray_targets.extend_from_slice(&shard.out_ray_targets);
            }
            for lane in &lanes[..n_lanes] {
                if !lane.far_targets.is_empty() {
                    let skip = usize::from(lane.far_targets[0].p == prev_far_p);
                    if skip < lane.far_targets.len() {
                        self.far_targets
                            .extend_from_slice(&lane.far_targets[skip..]);
                        prev_far_p = lane.far_targets[lane.far_targets.len() - 1].p;
                    }
                }
            }
            self.ingest_lanes = lanes;
        } else {
            for chunk in points_xyzh.chunks_exact(4) {
                let (fx, fy, fz) = (chunk[0], chunk[1], chunk[2]);
                let (px, py, pz) = (fx as f64, fy as f64, fz as f64);
                let (dx, dy, dz) = (px - ox, py - oy, pz - oz);
                let dist_sq = dx * dx + dy * dy + dz * dz;
                if dist_sq.is_nan() || dist_sq < min_r_sq {
                    continue;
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
                                &mut self.hit_bounds.shards[prev_sh].map.bounds[prev_idx],
                                fx, fy, fz,
                            ) && test_bit(&self.occupied_bits, phys_u32 as usize) {
                                hit_bounds_changed = true;
                            }
                            continue;
                        }
                        let (sh, idx, first_this_scan, expanded) = self
                            .hit_bounds
                            .upsert_point(phys_u32, fx, fy, fz, next_scan_off);
                        if expanded && test_bit(&self.occupied_bits, phys_u32 as usize) {
                            hit_bounds_changed = true;
                        }
                        prev_phys = phys_u32;
                        prev_sh = sh;
                        prev_idx = idx;
                        if first_this_scan {
                            self.hit_cells.push(phys_u32);
                            self.ray_targets.push(RayTarget {
                                p: phys_u32,
                                ex: px,
                                ey: py,
                                ez: pz,
                                lx: lx_i,
                                ly: ly_i,
                                lz: lz_i,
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

        // Phase 1: L2-hot bitset ray marking with branchless Q58 3D DDA.
        self.ray_z_dirty.fill(0);
        self.drop_targets.clear();
        let ray_origin_ctx = self.world_to_logical(ox, oy, oz).map(|(start_lx, start_ly, start_lz)| {
            let gx0 = ox / res;
            let gy0 = oy / res;
            let gz0 = oz / res;
            let gx0_fl = (orig_x + start_lx as i32) as f64;
            let gy0_fl = (orig_y + start_ly as i32) as f64;
            let gz0_fl = (orig_z + start_lz as i32) as f64;
            let frac_pos_x = gx0_fl + 1.0 - gx0;
            let frac_neg_x = gx0 - gx0_fl;
            let frac_pos_y = gy0_fl + 1.0 - gy0;
            let frac_neg_y = gy0 - gy0_fl;
            let frac_pos_z = gz0_fl + 1.0 - gz0;
            let frac_neg_z = gz0 - gz0_fl;
            let start_px = wrap_add(rx, start_lx, sx);
            let start_py = wrap_add(ry, start_ly, sy);
            let start_pz = wrap_add(rz, start_lz, sz);
            let start_p = (start_pz * sy + start_py) * sx + start_px;
            let x0 = start_lx as i32;
            let y0 = start_ly as i32;
            let z0 = start_lz as i32;
            // On dense scans (>1500 rays), deduplicate clearing rays to one nearest endpoint
            // per 2x2x2 coarse bucket while keeping 100% of hit endpoints in `self.ray_targets`.
            let near_targets: &[RayTarget] = if dedup_rays {
                dedup_rays_by_coarse_bucket(
                    ox,
                    oy,
                    oz,
                    &self.ray_targets,
                    &mut self.dedup_slots,
                    &mut self.dedup_gen,
                    &mut self.dedup_ray_targets,
                    &mut self.dedup_ray_dists,
                );
                &self.dedup_ray_targets
            } else {
                &self.ray_targets
            };
            // Collect genuine downward non-truncated drop-evidence rays (uz < -sin(10 deg))
            // truncated at z_cut so every marked voxel lies strictly > max_step above the hit.
            for &t in near_targets {
                let dz = t.ez - oz;
                if dz >= -DROP_STEP_MARGIN_M {
                    continue;
                }
                let dx = t.ex - ox;
                let dy = t.ey - oy;
                let dist_sq = dx * dx + dy * dy + dz * dz;
                if dz * dz <= DROP_MIN_SIN_SQ * dist_sq {
                    continue;
                }
                let z_cut = (t.ez + DROP_STEP_MARGIN_M - 0.5 * res).max(t.ez);
                if oz <= z_cut + 1e-6 {
                    continue;
                }
                let scale = ((oz - z_cut) / (-dz)).clamp(0.0, 1.0);
                let ex = ox + dx * scale;
                let ey = oy + dy * scale;
                let ez = z_cut;
                let lx = (cell_floor(ex, res) - orig_x).clamp(0, sx_i - 1);
                let ly = (cell_floor(ey, res) - orig_y).clamp(0, sy_i - 1);
                let lz = (cell_floor(ez, res) - orig_z).clamp(0, sz_i - 1);
                if lx == x0 && ly == y0 && lz == z0 {
                    continue;
                }
                let p = (wrap_add(rz, lz as usize, sz) * plane
                    + wrap_add(ry, ly as usize, sy) * sx
                    + wrap_add(rx, lx as usize, sx)) as u32;
                self.drop_targets.push(RayTarget { p, ex, ey, ez, lx, ly, lz });
            }
            let far_targets: &[RayTarget] = if dedup_rays && self.far_targets.len() > 1 {
                dedup_rays_by_coarse_bucket(
                    ox,
                    oy,
                    oz,
                    &self.far_targets,
                    &mut self.dedup_slots,
                    &mut self.dedup_gen,
                    &mut self.dedup_far_targets,
                    &mut self.dedup_ray_dists,
                );
                &self.dedup_far_targets
            } else {
                &self.far_targets
            };
            trace_rays_batches(
                &mut self.ray_worker_masks,
                self.ray_seen_mask_len,
                self.ray_seen_words,
                self.ray_z_dirty.as_mut_slice(),
                sx,
                sy,
                sz,
                rx,
                ry,
                rz,
                plane,
                orig_x,
                orig_y,
                orig_z,
                x0,
                y0,
                z0,
                start_px,
                start_py,
                start_pz,
                start_p,
                ox,
                oy,
                oz,
                res,
                inv_res,
                frac_pos_x,
                frac_neg_x,
                frac_pos_y,
                frac_neg_y,
                frac_pos_z,
                frac_neg_z,
                near_targets,
                far_targets,
                true,
            );
            (
                x0, y0, z0, start_px, start_py, start_pz, start_p, frac_pos_x, frac_neg_x,
                frac_pos_y, frac_neg_y, frac_pos_z, frac_neg_z,
            )
        });
        let traced_rays = ray_origin_ctx.is_some();

        // Exclude this scan's hit endpoints before Phase 2 so hit cells never receive a miss.
        let ray_mask_mut = self.ray_worker_masks[0].as_mut_slice();
        for &p in &self.hit_cells {
            clear_bit(ray_mask_mut, p as usize);
        }

        // Phase 2: dirty-Z-slice sweep with word-level ANDN skipping already-saturated-free
        // cells, updating log_odds/occupancy/ray_free_bits only for unsaturated cells, then
        // stamping post-hit free neighbor bits on unhit occupied cells before zeroing slices.
        if traced_rays {
            let n_words = self.ray_seen_words;
            let total_cells = self.log_odds.len();
            let dirty_z_cnt: usize = self
                .ray_z_dirty
                .iter()
                .map(|w| w.count_ones() as usize)
                .sum();
            if (plane & 63) == 0
                && dirty_z_cnt >= 4
                && sz <= 256
                && worker_pool::worker_threads() > 1
            {
                let (pz0, pz1) = active_bit_span(&self.ray_z_dirty, sz).unwrap_or((0, 0));
                let span = pz1 - pz0;
                let slice_words = plane >> 6;
                let ray_mask: &[u64] = &self.ray_worker_masks[0];
                let ray_z_dirty = &self.ray_z_dirty;
                let occ_bits = &self.occupied_bits;
                let z_rf_mask = [
                    AtomicU64::new(0),
                    AtomicU64::new(0),
                    AtomicU64::new(0),
                    AtomicU64::new(0),
                ];
                let occ_miss_words: Mutex<Vec<(usize, u64)>> = Mutex::new(Vec::new());

                worker_pool::parallel_for_chunks_mut4(
                    span,
                    &mut self.log_odds[pz0 * plane..pz1 * plane],
                    plane,
                    &mut self.ray_free_bits[pz0 * slice_words..pz1 * slice_words],
                    slice_words,
                    &mut self.saturated_free_bits[pz0 * slice_words..pz1 * slice_words],
                    slice_words,
                    &mut self.ever_free_bits[pz0 * slice_words..pz1 * slice_words],
                    slice_words,
                    1,
                    |rel_start, rel_end, lo_sub, rf_sub, sat_sub, ef_sub| {
                        let mut local_z_rf = [0u64; 4];
                        let mut local_occ: Vec<(usize, u64)> = Vec::new();
                        for off in 0..(rel_end - rel_start) {
                            let pz = pz0 + rel_start + off;
                            if !test_bit(ray_z_dirty, pz) {
                                continue;
                            }
                            let wi_base = pz * slice_words;
                            let lo_slice = &mut lo_sub[off * plane..(off + 1) * plane];
                            let rf_slice = &mut rf_sub[off * slice_words..(off + 1) * slice_words];
                            let sat_slice =
                                &mut sat_sub[off * slice_words..(off + 1) * slice_words];
                            let ef_slice = &mut ef_sub[off * slice_words..(off + 1) * slice_words];
                            let mut slice_rf = false;
                            for local_wi in 0..slice_words {
                                let wi = wi_base + local_wi;
                                let w_seen = ray_mask[wi];
                                if w_seen == 0 {
                                    continue;
                                }
                                let w = w_seen & !sat_slice[local_wi];
                                if w == 0 {
                                    continue;
                                }
                                let occ_w = occ_bits[wi];
                                let w_occ = w & occ_w;
                                if w_occ != 0 {
                                    local_occ.push((wi, w_occ));
                                }
                                let w_free = w & !occ_w;
                                if w_free != 0 {
                                    let rf_w = rf_slice[local_wi];
                                    let newly_free = w_free & !rf_w;
                                    if newly_free != 0 {
                                        rf_slice[local_wi] = rf_w | newly_free;
                                        slice_rf = true;
                                    }
                                    let base = local_wi << 6;
                                    let sat_set = apply_miss_word_free(&mut lo_slice[base..base + 64], w_free);
                                    if sat_set != 0 {
                                        sat_slice[local_wi] |= sat_set;
                                        ef_slice[local_wi] |= sat_set;
                                    }
                                }
                            }
                            if slice_rf {
                                local_z_rf[pz >> 6] |= 1u64 << (pz & 63);
                            }
                        }
                        for i in 0..4 {
                            if local_z_rf[i] != 0 {
                                z_rf_mask[i].fetch_or(local_z_rf[i], Ordering::Relaxed);
                            }
                        }
                        if !local_occ.is_empty() {
                            occ_miss_words
                                .lock()
                                .unwrap_or_else(|e| e.into_inner())
                                .extend(local_occ);
                        }
                    },
                );

                for pz in pz0..pz1 {
                    if (z_rf_mask[pz >> 6].load(Ordering::Relaxed) & (1u64 << (pz & 63))) != 0 {
                        self.z_has_rf[pz] = true;
                    }
                }
                let mut occ_words = occ_miss_words.into_inner().unwrap_or_else(|e| e.into_inner());
                if !occ_words.is_empty() {
                    occ_words.sort_unstable_by_key(|&(wi, _)| wi);
                    for (wi, mut w_occ) in occ_words {
                        let base = wi << 6;
                        while w_occ != 0 {
                            let tz = w_occ.trailing_zeros() as usize;
                            w_occ &= w_occ - 1;
                            self.apply_miss_phys_deferred(base + tz);
                        }
                        self.ray_worker_masks[0][wi] &= self.ray_free_bits[wi];
                    }
                }
            } else {
                let mut prev_end_wi = 0usize;
                for pz in 0..sz {
                    if !test_bit(&self.ray_z_dirty, pz) {
                        continue;
                    }
                    let wi0 = ((pz * plane) >> 6).max(prev_end_wi);
                    let wi1 = (((pz + 1) * plane + 63) >> 6).min(n_words);
                    prev_end_wi = wi1;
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
                        let occ_w = self.occupied_bits[wi];
                        if (occ_w & w) == 0 {
                            let rf_w = self.ray_free_bits[wi];
                            let newly_free = w & !rf_w;
                            if newly_free != 0 {
                                self.ray_free_bits[wi] = rf_w | newly_free;
                                if base < pz * plane && pz > 0 {
                                    self.z_has_rf[pz - 1] = true;
                                }
                                self.z_has_rf[pz] = true;
                                if base + 64 > (pz + 1) * plane && pz + 1 < sz {
                                    self.z_has_rf[pz + 1] = true;
                                }
                            }
                            let sat_set = if base + 64 <= total_cells {
                                apply_miss_word_free(&mut self.log_odds[base..base + 64], w)
                            } else {
                                let mut sat = 0u64;
                                while w != 0 {
                                    let tz = w.trailing_zeros() as usize;
                                    w &= w - 1;
                                    let p = base + tz;
                                    let next = self.log_odds[p].saturating_add(L_MISS).max(L_MIN);
                                    self.log_odds[p] = next;
                                    if next == L_MIN {
                                        sat |= 1u64 << tz;
                                    }
                                }
                                sat
                            };
                            if sat_set != 0 {
                                self.saturated_free_bits[wi] |= sat_set;
                                self.ever_free_bits[wi] |= sat_set;
                            }
                        } else {
                            while w != 0 {
                                let tz = w.trailing_zeros() as usize;
                                w &= w - 1;
                                let p = base + tz;
                                self.apply_miss_phys_deferred(p);
                            }
                            // Leave only ray-cleared free cells so neighbor probes need one bitset.
                            self.ray_worker_masks[0][wi] &= self.ray_free_bits[wi];
                        }
                    }
                }
            }

            // Record post-hit orthogonal free-ray neighbors for unhit occupied cells so
            // prune_ray_adjacent_ghosts stays exact without a 6-8 MB per-voxel timestamp grid.
            let ray_mask: &[u64] = &self.ray_worker_masks[0];
            let ray_z_dirty = &self.ray_z_dirty;
            let div_plane = self.div_plane;
            let div_sx = self.div_sx;
            let z_wrap = (sz - 1) * plane;
            let y_wrap = plane - sx;
            let x_wrap = sx - 1;
            let rx_last = if rx == 0 { sx - 1 } else { rx - 1 };
            let ry_last = if ry == 0 { sy - 1 } else { ry - 1 };
            let rz_last = if rz == 0 { sz - 1 } else { rz - 1 };
            let scan_shard = |shard: &mut HitBoundsShard| {
                for meta_slot in &mut shard.map.meta {
                    let mv = *meta_slot;
                    let old_m = hit_meta_free_mask(mv);
                    let mut m = old_m;
                    if hit_meta_scan_off(mv) == next_scan_off || m == 0b0011_1111 {
                        continue;
                    }
                    let p = hit_meta_phys(mv) as usize;
                    let (pz, rem) = div_plane.div_rem(p);
                    let z_cur_dirty = test_bit(ray_z_dirty, pz);
                    let z_dn_dirty =
                        pz != rz && test_bit(ray_z_dirty, if pz == 0 { sz - 1 } else { pz - 1 });
                    let z_up_dirty = pz != rz_last
                        && test_bit(ray_z_dirty, if pz + 1 == sz { 0 } else { pz + 1 });
                    if !z_cur_dirty && !z_dn_dirty && !z_up_dirty {
                        continue;
                    }
                    if z_cur_dirty && (m & 0x0F) != 0x0F {
                        let (py, px) = div_sx.div_rem(rem);
                        let bit_off = p & 63;
                        if (m & 3) != 3 && px > 0 && px + 1 < sx && bit_off > 0 && bit_off < 63 {
                            let w = ray_mask[p >> 6];
                            if (m & 1) == 0 && px != rx && (w & (1u64 << (bit_off - 1))) != 0 {
                                m |= 1;
                            }
                            if (m & 2) == 0 && px != rx_last && (w & (1u64 << (bit_off + 1))) != 0 {
                                m |= 2;
                            }
                        } else {
                            if (m & 1) == 0 && px != rx {
                                let np = if px == 0 { p + x_wrap } else { p - 1 };
                                if test_bit(ray_mask, np) {
                                    m |= 1;
                                }
                            }
                            if (m & 2) == 0 && px != rx_last {
                                let np = if px + 1 == sx { p - x_wrap } else { p + 1 };
                                if test_bit(ray_mask, np) {
                                    m |= 2;
                                }
                            }
                        }
                        if (m & 4) == 0 && py != ry {
                            let np = if py == 0 { p + y_wrap } else { p - sx };
                            if test_bit(ray_mask, np) {
                                m |= 4;
                            }
                        }
                        if (m & 8) == 0 && py != ry_last {
                            let np = if py + 1 == sy { p - y_wrap } else { p + sx };
                            if test_bit(ray_mask, np) {
                                m |= 8;
                            }
                        }
                    }
                    if (m & 16) == 0 && z_dn_dirty {
                        let np = if pz == 0 { p + z_wrap } else { p - plane };
                        if test_bit(ray_mask, np) {
                            m |= 16;
                        }
                    }
                    if (m & 32) == 0 && z_up_dirty {
                        let np = if pz + 1 == sz { p - z_wrap } else { p + plane };
                        if test_bit(ray_mask, np) {
                            m |= 32;
                        }
                    }
                    if m != old_m {
                        *meta_slot =
                            (mv & !((0x3Fu64) << HIT_FREE_SHIFT)) | ((m as u64) << HIT_FREE_SHIFT);
                    }
                }
            };
            if threads > 1 && self.hit_bounds.len() >= 4096 {
                worker_pool::parallel_for_lanes(&mut self.hit_bounds.shards, |_, _, shard| {
                    scan_shard(shard);
                });
            } else {
                for shard in &mut self.hit_bounds.shards {
                    scan_shard(shard);
                }
            }
            if (plane & 63) == 0 && dirty_z_cnt >= 4 && threads > 1 {
                if let Some((pz0, pz1)) = active_bit_span(&self.ray_z_dirty, sz) {
                    let slice_words = plane >> 6;
                    let ray_z_dirty = &self.ray_z_dirty;
                    worker_pool::parallel_for_chunks_mut(
                        &mut self.ray_worker_masks[0][pz0 * slice_words..pz1 * slice_words],
                        slice_words,
                        2,
                        |rel_start, sub| {
                            let n_slices = sub.len() / slice_words;
                            for off in 0..n_slices {
                                if test_bit(ray_z_dirty, pz0 + rel_start + off) {
                                    sub[off * slice_words..(off + 1) * slice_words].fill(0);
                                }
                            }
                        },
                    );
                }
            } else {
                let mut clear_prev = 0usize;
                for pz in 0..sz {
                    if !test_bit(&self.ray_z_dirty, pz) {
                        continue;
                    }
                    let wi0 = ((pz * plane) >> 6).max(clear_prev);
                    let wi1 = (((pz + 1) * plane + 63) >> 6).min(n_words);
                    clear_prev = wi1;
                    self.ray_worker_masks[0][wi0..wi1].fill(0);
                }
            }
        }

        if self.ray_targets.len() >= 4096
            && (plane & 63) == 0
            && sz <= 256
            && threads > 1
            && worker_pool::is_uncontended()
        {
            self.hit_z_counts.fill(0);
            for t in &self.ray_targets {
                let pz = wrap_add(rz, t.lz as usize, sz);
                self.hit_z_counts[pz] += 1;
            }
            let mut pz0 = usize::MAX;
            let mut pz1 = 0usize;
            let mut acc = 0usize;
            for pz in 0..sz {
                self.hit_z_offsets[pz] = acc;
                let c = self.hit_z_counts[pz] as usize;
                if c > 0 {
                    pz0 = pz0.min(pz);
                    pz1 = pz + 1;
                    acc += c;
                }
            }
            self.hit_z_offsets[sz] = acc;
            if pz0 < pz1 {
                self.hit_z_sorted.resize(acc, 0);
                let mut cursors = [0usize; 256];
                cursors[pz0..pz1].copy_from_slice(&self.hit_z_offsets[pz0..pz1]);
                for t in &self.ray_targets {
                    let pz = wrap_add(rz, t.lz as usize, sz);
                    let idx = cursors[pz];
                    cursors[pz] = idx + 1;
                    self.hit_z_sorted[idx] = t.p;
                }

                let span = pz1 - pz0;
                let slice_words = plane >> 6;
                let offsets = &self.hit_z_offsets;
                let sorted = &self.hit_z_sorted;
                let ef_bits: &[u64] = &self.ever_free_bits;
                let occ_added = AtomicUsize::new(0);
                let z_occ_add: [AtomicU32; 256] = std::array::from_fn(|_| AtomicU32::new(0));
                let occ_dirty_atom = [
                    AtomicU64::new(0),
                    AtomicU64::new(0),
                    AtomicU64::new(0),
                    AtomicU64::new(0),
                ];

                worker_pool::parallel_for_chunks_mut4(
                    span,
                    &mut self.log_odds[pz0 * plane..pz1 * plane],
                    plane,
                    &mut self.occupied_bits[pz0 * slice_words..pz1 * slice_words],
                    slice_words,
                    &mut self.ray_free_bits[pz0 * slice_words..pz1 * slice_words],
                    slice_words,
                    &mut self.saturated_free_bits[pz0 * slice_words..pz1 * slice_words],
                    slice_words,
                    1,
                    |rel_start, rel_end, lo_sub, occ_sub, rf_sub, sat_sub| {
                        let mut local_occ = 0usize;
                        let mut local_dirty = [0u64; 4];
                        for off in 0..(rel_end - rel_start) {
                            let pz = pz0 + rel_start + off;
                            let s0 = offsets[pz];
                            let s1 = offsets[pz + 1];
                            if s0 == s1 {
                                continue;
                            }
                            let lo_s = &mut lo_sub[off * plane..(off + 1) * plane];
                            let occ_s = &mut occ_sub[off * slice_words..(off + 1) * slice_words];
                            let rf_s = &mut rf_sub[off * slice_words..(off + 1) * slice_words];
                            let sat_s = &mut sat_sub[off * slice_words..(off + 1) * slice_words];
                            let z_base = pz * plane;
                            let mut slice_occ = 0u32;
                            for &p_u32 in &sorted[s0..s1] {
                                let p_idx = p_u32 as usize;
                                let rel_p = p_idx - z_base;
                                let cur = lo_s[rel_p];
                                if cur == L_MAX {
                                    continue;
                                }
                                if cur == L_MIN {
                                    clear_bit(sat_s, rel_p);
                                }
                                let cap = if test_bit(ef_bits, p_idx) {
                                    L_EVER_FREE_MAX
                                } else {
                                    L_MAX
                                };
                                lo_s[rel_p] = cur.saturating_add(L_HIT).min(cap);
                                if !test_bit(occ_s, rel_p) {
                                    set_bit(occ_s, rel_p);
                                    slice_occ += 1;
                                }
                                if test_bit(rf_s, rel_p) {
                                    clear_bit(rf_s, rel_p);
                                }
                            }
                            if slice_occ > 0 {
                                z_occ_add[pz].store(slice_occ, Ordering::Relaxed);
                                local_occ += slice_occ as usize;
                                let lz = unwrap_sub(pz, rz, sz);
                                local_dirty[lz >> 6] |= 1u64 << (lz & 63);
                            }
                        }
                        if local_occ > 0 {
                            occ_added.fetch_add(local_occ, Ordering::Relaxed);
                            for i in 0..4 {
                                if local_dirty[i] != 0 {
                                    occ_dirty_atom[i].fetch_or(local_dirty[i], Ordering::Relaxed);
                                }
                            }
                        }
                    },
                );

                self.occupied_count += occ_added.load(Ordering::Relaxed);
                for pz in pz0..pz1 {
                    let d = z_occ_add[pz].load(Ordering::Relaxed);
                    if d != 0 {
                        self.z_occ_counts[pz] += d;
                    }
                }
                for (dst, src) in self.occ_z_dirty.iter_mut().zip(occ_dirty_atom.iter()) {
                    *dst |= src.load(Ordering::Relaxed);
                }
                if self.known_free_count > 0 {
                    for &t in &self.ray_targets {
                        let p = t.p as usize;
                        if test_bit(&self.known_free_bits, p) {
                            clear_bit(&mut self.known_free_bits, p);
                            clear_bit(&mut self.drop_fresh_bits, p);
                            self.known_free_count -= 1;
                        }
                    }
                }
            }
        } else {
            for i in 0..self.ray_targets.len() {
                let t = self.ray_targets[i];
                self.apply_hit_phys_deferred(t.p as usize, t.lz as usize);
            }
        }
        if self.min_hits >= 2 {
            self.defer_isolated_single_hits();
        }

        // Phase 4: decay stale drop-evidence `known_free_bits` and stamp fresh downward drop rays
        // (uz < -sin(10 deg), strictly > max_step above hit endpoint, never from far_targets).
        let mut drop_changed = false;
        if next_scan.is_multiple_of(DROP_FREE_DECAY_STRIDE) && self.known_free_count > 0 {
            drop_changed |= self.decay_drop_free_bits();
        }
        if let Some((
            x0, y0, z0, start_px, start_py, start_pz, start_p, frac_pos_x, frac_neg_x, frac_pos_y,
            frac_neg_y, frac_pos_z, frac_neg_z,
        )) = ray_origin_ctx
        {
            if !self.drop_targets.is_empty() {
                self.ray_z_dirty.fill(0);
                trace_rays_batches(
                    &mut self.ray_worker_masks,
                    self.ray_seen_mask_len,
                    self.ray_seen_words,
                    self.ray_z_dirty.as_mut_slice(),
                    sx,
                    sy,
                    sz,
                    rx,
                    ry,
                    rz,
                    plane,
                    orig_x,
                    orig_y,
                    orig_z,
                    x0,
                    y0,
                    z0,
                    start_px,
                    start_py,
                    start_pz,
                    start_p,
                    ox,
                    oy,
                    oz,
                    res,
                    inv_res,
                    frac_pos_x,
                    frac_neg_x,
                    frac_pos_y,
                    frac_neg_y,
                    frac_pos_z,
                    frac_neg_z,
                    &self.drop_targets,
                    &[],
                    false,
                );
                let ray_mask_mut = self.ray_worker_masks[0].as_mut_slice();
                for &p in &self.hit_cells {
                    clear_bit(ray_mask_mut, p as usize);
                }
                let n_words = self.ray_seen_words;
                let mut prev_end_wi = 0usize;
                for pz in 0..sz {
                    if !test_bit(&self.ray_z_dirty, pz) {
                        continue;
                    }
                    let wi0 = ((pz * plane) >> 6).max(prev_end_wi);
                    let wi1 = (((pz + 1) * plane + 63) >> 6).min(n_words);
                    prev_end_wi = wi1;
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
                            let base = wi << 6;
                            if base < pz * plane && pz > 0 {
                                self.z_has_kf[pz - 1] = true;
                            }
                            self.z_has_kf[pz] = true;
                            if base + 64 > (pz + 1) * plane && pz + 1 < sz {
                                self.z_has_kf[pz + 1] = true;
                            }
                        }
                        self.drop_fresh_bits[wi] |= w;
                    }
                }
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
