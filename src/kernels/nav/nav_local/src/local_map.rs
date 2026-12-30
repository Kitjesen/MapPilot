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

const HIT_SCAN_MASK: u32 = (1u32 << 26) - 1;
const HIT_FREE_SHIFT: u32 = 26;
const HIT_SCAN_REBASE_AT: u64 = 60_000_000;
const HIT_SCAN_REBASE_STEP: u64 = 30_000_000;

#[inline(always)]
fn hit_hash(phys: u32) -> u32 {
    let h = phys.wrapping_mul(0x9e37_79b1);
    h ^ (h >> 16)
}

#[inline(always)]
fn hit_meta_pack(phys: u32, scan_and_mask: u32) -> u64 {
    ((phys as u64) << 32) | (scan_and_mask as u64)
}

#[inline(always)]
fn hit_meta_phys(meta: u64) -> u32 {
    (meta >> 32) as u32
}

#[inline(always)]
fn hit_meta_scan_off(meta: u64) -> u32 {
    (meta as u32) & HIT_SCAN_MASK
}

#[inline(always)]
fn merge_aabb(b: &mut [f32; 6], nb: [f32; 6]) {
    if nb[0] < b[0] { b[0] = nb[0]; }
    if nb[1] < b[1] { b[1] = nb[1]; }
    if nb[2] < b[2] { b[2] = nb[2]; }
    if nb[3] > b[3] { b[3] = nb[3]; }
    if nb[4] > b[4] { b[4] = nb[4]; }
    if nb[5] > b[5] { b[5] = nb[5]; }
}

#[inline(always)]
fn merge_point_bounds(b: &mut [f32; 6], fx: f32, fy: f32, fz: f32) {
    merge_aabb(b, [fx, fy, fz, fx, fy, fz]);
}

#[inline(always)]
fn hit_meta_free_mask(meta: u64) -> u8 {
    ((meta as u32) >> HIT_FREE_SHIFT) as u8
}

// Compact SoA open-addressed map keyed by physical voxel index `u32`.
// Separates 8-byte `meta` (`(phys << 32) | scan_and_mask`) from 24-byte `bounds`
// so ghost/prune passes scan 4x less memory, while 4-byte tagged slots stay L2-hot.
struct HitBoundsMap {
    meta: Vec<u64>,
    bounds: Vec<[f32; 6]>,
    // 0 = empty; else (hash_tag8 << 24) | (entry_idx + 1).
    slots: Vec<u32>,
}

impl HitBoundsMap {
    fn with_capacity(min_entries: usize) -> Self {
        let cap = (min_entries.saturating_mul(10) / 6 + 2)
            .next_power_of_two()
            .max(2048);
        Self {
            meta: Vec::with_capacity(min_entries),
            bounds: Vec::with_capacity(min_entries),
            slots: vec![0; cap],
        }
    }

    #[inline(always)]
    fn len(&self) -> usize {
        self.meta.len()
    }

    #[inline(always)]
    fn is_empty(&self) -> bool {
        self.meta.is_empty()
    }

    fn clear(&mut self) {
        self.meta.clear();
        self.bounds.clear();
        self.slots.fill(0);
    }

    fn rehash(&mut self, new_cap: usize) {
        self.slots.clear();
        self.slots.resize(new_cap, 0);
        let mask = new_cap - 1;
        for (idx, &m) in self.meta.iter().enumerate() {
            let phys = hit_meta_phys(m);
            let h = hit_hash(phys);
            let val = (h & 0xFF00_0000) | ((idx as u32) + 1);
            let mut s = (h as usize) & mask;
            while self.slots[s] != 0 {
                s = (s + 1) & mask;
            }
            self.slots[s] = val;
        }
    }

    #[inline(always)]
    fn upsert_bounds(
        &mut self,
        phys: u32,
        nb: [f32; 6],
        scan_off: u32,
    ) -> (usize, bool) {
        if (self.meta.len() + 1) * 10 >= self.slots.len() * 6 {
            self.rehash(self.slots.len() * 2);
        }
        let scan_masked = scan_off & HIT_SCAN_MASK;
        let h = hit_hash(phys);
        let tag = h & 0xFF00_0000;
        let mask = self.slots.len() - 1;
        let mut s = (h as usize) & mask;
        loop {
            let sv = self.slots[s];
            if sv == 0 {
                let idx = self.meta.len();
                if idx >= 0x00FF_FFFF {
                    return (usize::MAX, false);
                }
                self.meta.push(hit_meta_pack(phys, scan_masked));
                self.bounds.push(nb);
                self.slots[s] = tag | ((idx as u32) + 1);
                return (idx, true);
            }
            if (sv & 0xFF00_0000) == tag {
                let idx = ((sv & 0x00FF_FFFF) - 1) as usize;
                let mv = self.meta[idx];
                if hit_meta_phys(mv) == phys {
                    let first_this_scan = hit_meta_scan_off(mv) != scan_masked;
                    if first_this_scan {
                        self.meta[idx] = hit_meta_pack(phys, scan_masked);
                    }
                    merge_aabb(&mut self.bounds[idx], nb);
                    return (idx, first_this_scan);
                }
            }
            s = (s + 1) & mask;
        }
    }

    #[inline(always)]
    fn upsert_point(&mut self, phys: u32, fx: f32, fy: f32, fz: f32, scan_off: u32) -> (usize, bool) {
        self.upsert_bounds(phys, [fx, fy, fz, fx, fy, fz], scan_off)
    }

    #[inline(always)]
    fn get_z_bounds(&self, phys: u32) -> Option<(f32, f32)> {
        if self.meta.is_empty() {
            return None;
        }
        let h = hit_hash(phys);
        let tag = h & 0xFF00_0000;
        let mask = self.slots.len() - 1;
        let mut s = (h as usize) & mask;
        loop {
            let sv = self.slots[s];
            if sv == 0 {
                return None;
            }
            if (sv & 0xFF00_0000) == tag {
                let idx = ((sv & 0x00FF_FFFF) - 1) as usize;
                if hit_meta_phys(self.meta[idx]) == phys {
                    let b = self.bounds[idx];
                    return Some((b[2], b[5]));
                }
            }
            s = (s + 1) & mask;
        }
    }

    #[inline(always)]
    fn remove(&mut self, phys: u32) {
        if self.meta.is_empty() {
            return;
        }
        let h = hit_hash(phys);
        let tag = h & 0xFF00_0000;
        let mask = self.slots.len() - 1;
        let mut s = (h as usize) & mask;
        loop {
            let sv = self.slots[s];
            if sv == 0 {
                return;
            }
            if (sv & 0xFF00_0000) == tag {
                let idx = ((sv & 0x00FF_FFFF) - 1) as usize;
                if hit_meta_phys(self.meta[idx]) == phys {
                    // Linear-probing backshift deletion (zero tombstones).
                    let mut hole = s;
                    let mut cur = (hole + 1) & mask;
                    loop {
                        let cs = self.slots[cur];
                        if cs == 0 {
                            break;
                        }
                        let c_idx = ((cs & 0x00FF_FFFF) - 1) as usize;
                        let c_phys = hit_meta_phys(self.meta[c_idx]);
                        let home = (hit_hash(c_phys) as usize) & mask;
                        if (hole.wrapping_sub(home) & mask) < (cur.wrapping_sub(home) & mask) {
                            self.slots[hole] = cs;
                            hole = cur;
                        }
                        cur = (cur + 1) & mask;
                    }
                    self.slots[hole] = 0;

                    let last = self.meta.len() - 1;
                    self.meta.swap_remove(idx);
                    self.bounds.swap_remove(idx);
                    if idx < last {
                        let moved_phys = hit_meta_phys(self.meta[idx]);
                        let mh = hit_hash(moved_phys);
                        let mtag = mh & 0xFF00_0000;
                        let old_val = mtag | ((last as u32) + 1);
                        let new_val = mtag | ((idx as u32) + 1);
                        let mut ms = (mh as usize) & mask;
                        loop {
                            let msv = self.slots[ms];
                            if msv == old_val {
                                self.slots[ms] = new_val;
                                break;
                            }
                            debug_assert!(msv != 0);
                            ms = (ms + 1) & mask;
                        }
                    }
                    return;
                }
            }
            s = (s + 1) & mask;
        }
    }
}

const HIT_BOUNDS_SHARDS: usize = 8;

#[inline(always)]
fn hit_bounds_shard(phys: u32) -> usize {
    // Bits [18..16] are disjoint from both low slot indices and high 8-bit tags [31..24].
    ((hit_hash(phys) >> 16) as usize) & (HIT_BOUNDS_SHARDS - 1)
}

struct HitBoundsShard {
    map: HitBoundsMap,
    out_hit_cells: Vec<u32>,
    out_ray_targets: Vec<RayTarget>,
}

/// 8-shard L2-resident hit-bounds table enabling lock-free parallel ingest and
/// neighbor-mask scans without per-scan single-threaded hash contention.
struct HitBoundsSharded {
    shards: [HitBoundsShard; HIT_BOUNDS_SHARDS],
}

impl HitBoundsSharded {
    fn with_capacity(min_entries: usize) -> Self {
        let per = (min_entries / HIT_BOUNDS_SHARDS).max(256);
        Self {
            shards: std::array::from_fn(|_| HitBoundsShard {
                map: HitBoundsMap::with_capacity(per),
                out_hit_cells: Vec::new(),
                out_ray_targets: Vec::new(),
            }),
        }
    }

    #[inline]
    fn len(&self) -> usize {
        self.shards.iter().map(|s| s.map.len()).sum()
    }

    #[inline]
    fn is_empty(&self) -> bool {
        self.shards.iter().all(|s| s.map.is_empty())
    }

    fn clear(&mut self) {
        for s in &mut self.shards {
            s.map.clear();
            s.out_hit_cells.clear();
            s.out_ray_targets.clear();
        }
    }

    #[inline(always)]
    fn upsert_point(
        &mut self,
        phys: u32,
        fx: f32,
        fy: f32,
        fz: f32,
        scan_off: u32,
    ) -> (usize, usize, bool) {
        let sh = hit_bounds_shard(phys);
        let (idx, first) = self.shards[sh].map.upsert_point(phys, fx, fy, fz, scan_off);
        (sh, idx, first)
    }

    #[inline(always)]
    fn get_z_bounds(&self, phys: u32) -> Option<(f32, f32)> {
        self.shards[hit_bounds_shard(phys)].map.get_z_bounds(phys)
    }

    #[inline(always)]
    fn remove(&mut self, phys: u32) {
        self.shards[hit_bounds_shard(phys)].map.remove(phys);
    }
}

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
#[derive(Clone, Copy, Debug)]
struct DilateStep {
    src: usize,
    dst: usize,
    d: u32,
}

// Build minimal boundary-exact symmetric shift-OR chain covering every span half-width.
// Invariant: each step uses `1 <= d <= min(src_radius + 1, 63)` so boundary-clipped bits
// at `0` and `sx - 1` never create interior gaps on subsequent inward shifts.
fn build_dilate_plan(spans: &[InflationSpan]) -> (Vec<DilateStep>, Vec<(i32, usize)>, usize) {
    let mut needed: Vec<usize> = spans.iter().map(|s| s.x_max.max(0) as usize).collect();
    needed.sort_unstable();
    needed.dedup();

    let mut radii: Vec<usize> = vec![0];
    let mut plan: Vec<DilateStep> = Vec::new();
    for target in needed {
        while !radii.contains(&target) {
            if let Some(src) = radii
                .iter()
                .position(|&r| r < target && target - r <= (r + 1).min(63))
            {
                let dst = radii.len();
                plan.push(DilateStep {
                    src,
                    dst,
                    d: (target - radii[src]) as u32,
                });
                radii.push(target);
            } else {
                let src = radii.len() - 1;
                let step = (radii[src] + 1).min(63).min(target - radii[src]);
                let dst = radii.len();
                plan.push(DilateStep {
                    src,
                    dst,
                    d: step as u32,
                });
                radii.push(radii[src] + step);
            }
        }
    }
    let span_slots: Vec<(i32, usize)> = spans
        .iter()
        .map(|s| {
            let h = s.x_max.max(0) as usize;
            let slot = radii.iter().position(|&r| r == h).unwrap_or(0);
            (s.dy, slot)
        })
        .collect();
    (plan, span_slots, radii.len())
}

// Lazily-materialized logical measured/inflated caches guarded by an uncontended Mutex
// so `&self` pack/query methods stay backward-compatible while `update()` skips 2D SWAR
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

// Branchless SSE2-inline floor to i32 (bit-identical to x.floor() as i32 for all f64,
// avoiding slow external libm `floor` calls on targets without SSE4.1 `roundsd`).
#[inline(always)]
fn fast_floor_i32(x: f64) -> i32 {
    let i = x as i32;
    i.saturating_sub(i32::from(x < (i as f64)))
}

// Unified world-to-grid-cell floor matching SCAN's GridAxis (`x / res`).
#[inline(always)]
fn cell_floor(x: f64, res: f64) -> i32 {
    fast_floor_i32(x / res)
}

#[inline(always)]
fn wrap_add(a: usize, b: usize, n: usize) -> usize {
    let s = a + b;
    if s >= n {
        s - n
    } else {
        s
    }
}

#[inline(always)]
fn unwrap_sub(p: usize, r: usize, n: usize) -> usize {
    if p >= r {
        p - r
    } else {
        p + n - r
    }
}

#[inline(always)]
fn apply_miss_word_free(lo: &mut [i8], mut w_free: u64) -> u64 {
    let mut sat_set = 0u64;
    if w_free == u64::MAX {
        for k in (0..64).step_by(8) {
            let mut byte = 0u8;
            for j in 0..8 {
                let next = lo[k + j].saturating_add(L_MISS).max(L_MIN);
                lo[k + j] = next;
                byte |= u8::from(next == L_MIN) << j;
            }
            sat_set |= (byte as u64) << k;
        }
    } else if w_free.count_ones() >= 24 {
        let orig = w_free;
        for k in (0..64).step_by(8) {
            let mut byte = 0u8;
            for j in 0..8 {
                let add = if ((orig >> (k + j)) & 1) != 0 { L_MISS } else { 0 };
                let next = lo[k + j].saturating_add(add).max(L_MIN);
                lo[k + j] = next;
                byte |= u8::from(next == L_MIN) << j;
            }
            sat_set |= (byte as u64) << k;
        }
        sat_set &= orig;
    } else {
        while w_free != 0 {
            let tz = w_free.trailing_zeros() as usize;
            w_free &= w_free - 1;
            let next = lo[tz].saturating_add(L_MISS).max(L_MIN);
            lo[tz] = next;
            if next == L_MIN {
                sat_set |= 1u64 << tz;
            }
        }
    }
    sat_set
}

#[inline(always)]
fn test_bit(words: &[u64], idx: usize) -> bool {
    (words[idx >> 6] & (1u64 << (idx & 63))) != 0
}

#[inline(always)]
fn set_bit(words: &mut [u64], idx: usize) {
    words[idx >> 6] |= 1u64 << (idx & 63);
}

#[inline(always)]
fn clear_bit(words: &mut [u64], idx: usize) {
    words[idx >> 6] &= !(1u64 << (idx & 63));
}

#[inline]
fn active_bit_span(words: &[u64], limit: usize) -> Option<(usize, usize)> {
    let mut lo = usize::MAX;
    let mut hi = 0usize;
    for (wi, &w) in words.iter().enumerate() {
        if w != 0 {
            let first = (wi << 6) + w.trailing_zeros() as usize;
            let last = (wi << 6) + (63 - w.leading_zeros() as usize);
            if first < limit {
                lo = lo.min(first);
                hi = hi.max(last.min(limit - 1));
            }
        }
    }
    if lo == usize::MAX {
        None
    } else {
        Some((lo, hi + 1))
    }
}

#[inline(always)]
fn set_byte_bit_range(out: &mut [u8], start: usize, len: usize) {
    if len == 0 {
        return;
    }
    let end = start + len;
    let first_byte = start >> 3;
    let last_byte = (end - 1) >> 3;
    let start_mask = 0xFFu8 << (start & 7);
    let end_off = end & 7;
    let end_mask = if end_off == 0 {
        0xFFu8
    } else {
        (1u8 << end_off) - 1
    };
    if first_byte == last_byte {
        out[first_byte] |= start_mask & end_mask;
        return;
    }
    out[first_byte] |= start_mask;
    if first_byte + 1 < last_byte {
        out[first_byte + 1..last_byte].fill(0xFF);
    }
    out[last_byte] |= end_mask;
}

#[inline(always)]
fn dilate_step_row<const RW: usize>(a: [u64; RW], d: u32, tail_mask: u64) -> [u64; RW] {
    let mut out = [0u64; RW];
    if RW == 1 {
        out[0] = (a[0] | (a[0] << d) | (a[0] >> d)) & tail_mask;
        return out;
    }
    let sh = 64 - d;
    out[0] = a[0] | (a[0] << d) | (a[0] >> d) | (a[1] << sh);
    let mut k = 1;
    while k + 1 < RW {
        out[k] = a[k] | (a[k] << d) | (a[k - 1] >> sh) | (a[k] >> d) | (a[k + 1] << sh);
        k += 1;
    }
    out[RW - 1] =
        (a[RW - 1] | (a[RW - 1] << d) | (a[RW - 2] >> sh) | (a[RW - 1] >> d)) & tail_mask;
    out
}

#[allow(clippy::too_many_arguments)]
#[inline(always)]
fn dilate_rows_fixed<const RW: usize>(
    src: &[u64],
    dst: &mut [u64],
    sy: usize,
    y_lo: usize,
    y_hi: usize,
    tail_mask: u64,
    plan: &[DilateStep],
    span_slots: &[(i32, usize)],
) {
    let mut sbuf = [[0u64; RW]; 16];
    let sy_u = sy as u32;
    for ly in y_lo..=y_hi {
        let r = ly * RW;
        let mut row = [0u64; RW];
        let mut any = 0u64;
        for k in 0..RW {
            let v = src[r + k];
            row[k] = v;
            any |= v;
        }
        if any == 0 {
            continue;
        }
        sbuf[0] = row;
        for step in plan {
            sbuf[step.dst] = dilate_step_row::<RW>(sbuf[step.src], step.d, tail_mask);
        }
        let ly_i = ly as i32;
        for &(dy, slot) in span_slots {
            let ny = ly_i + dy;
            if (ny as u32) < sy_u {
                let base = (ny as usize) * RW;
                let b = sbuf[slot];
                for k in 0..RW {
                    dst[base + k] |= b[k];
                }
            }
        }
    }
}

// Bit-parallel SWAR 2D disk dilation on a logical row-aligned Z-slice (`sy * row_words`).
// Returns exact count of inflated bits set in `dst`.
#[allow(clippy::too_many_arguments)]
fn dilate_plane_2d(
    src: &[u64],
    dst: &mut [u64],
    sy: usize,
    row_words: usize,
    tail_mask: u64,
    plan: &[DilateStep],
    span_slots: &[(i32, usize)],
    num_slots: usize,
    scratch: &mut Vec<u64>,
) -> usize {
    dst.fill(0);
    if row_words == 4 && num_slots <= 16 {
        dilate_rows_fixed::<4>(src, dst, sy, 0, sy - 1, tail_mask, plan, span_slots);
    } else if row_words == 1 && num_slots <= 16 {
        dilate_rows_fixed::<1>(src, dst, sy, 0, sy - 1, tail_mask, plan, span_slots);
    } else {
        let needed = num_slots * row_words;
        if scratch.len() < needed {
            scratch.resize(needed, 0);
        }
        let sbuf = &mut scratch[..needed];
        let sy_u = sy as u32;
        for ly in 0..sy {
            let r = ly * row_words;
            let src_row = &src[r..r + row_words];
            if src_row.iter().all(|&w| w == 0) {
                continue;
            }
            sbuf[..row_words].copy_from_slice(src_row);
            for step in plan {
                let s0 = step.src * row_words;
                let d0 = step.dst * row_words;
                let d = step.d;
                let sh = 64 - d;
                if row_words == 1 {
                    let a = sbuf[s0];
                    sbuf[d0] = (a | (a << d) | (a >> d)) & tail_mask;
                } else {
                    sbuf[d0] = sbuf[s0] | (sbuf[s0] << d) | (sbuf[s0] >> d) | (sbuf[s0 + 1] << sh);
                    for k in 1..row_words - 1 {
                        let a = sbuf[s0 + k];
                        sbuf[d0 + k] = a
                            | (a << d)
                            | (sbuf[s0 + k - 1] >> sh)
                            | (a >> d)
                            | (sbuf[s0 + k + 1] << sh);
                    }
                    let last = row_words - 1;
                    let a = sbuf[s0 + last];
                    sbuf[d0 + last] =
                        (a | (a << d) | (sbuf[s0 + last - 1] >> sh) | (a >> d)) & tail_mask;
                }
            }
            let ly_i = ly as i32;
            for &(dy, slot) in span_slots {
                let ny = ly_i + dy;
                if (ny as u32) < sy_u {
                    let s0 = slot * row_words;
                    let base = (ny as usize) * row_words;
                    for k in 0..row_words {
                        dst[base + k] |= sbuf[s0 + k];
                    }
                }
            }
        }
    }
    dst.iter().map(|w| w.count_ones() as usize).sum()
}

// Unpack one physical X-row from ring-wrapped `bits` into logical `out[..row_words]`.
// Returns true iff any bit in the unpacked logical row is set.
#[inline(always)]
fn unpack_phys_row_words(
    bits: &[u64],
    p_row: usize,
    sx: usize,
    rx: usize,
    row_words: usize,
    tail_mask: u64,
    out: &mut [u64],
) -> bool {
    if sx == 200 || sx == 220 || sx == 224 {
        let wi = p_row >> 6;
        let bo = (p_row & 63) as u32;
        let w = &bits[wi..wi + 4];
        let (w0, w1, w2, w3) = (w[0], w[1], w[2], w[3]);
        // sx=220 spans a 5th word when bit offset exceeds 36 (256 - 220).
        let w4 = if sx == 220 && bo > 36 { bits[wi + 4] } else { 0 };
        if (w0 | w1 | w2 | w3 | w4) == 0 {
            out[0] = 0;
            out[1] = 0;
            out[2] = 0;
            out[3] = 0;
            return false;
        }
        let k = rx >> 6;
        let sh = (rx & 63) as u32;
        let tail_bits = (sx & 63) as u32;
        let rem_shift = 64 - tail_bits;
        let t_mask = (1u64 << tail_bits) - 1;
        let r0 = shrd64(w0, w1, bo);
        let r1 = shrd64(w1, w2, bo);
        let r2 = shrd64(w2, w3, bo);
        let r3 = shrd64(w3, w4, bo) & t_mask;
        if (r0 | r1 | r2 | r3) == 0 {
            out[0] = 0;
            out[1] = 0;
            out[2] = 0;
            out[3] = 0;
            return false;
        }
        let dup = [
            r0,
            r1,
            r2,
            r3 | (r0 << tail_bits),
            (r0 >> rem_shift) | (r1 << tail_bits),
            (r1 >> rem_shift) | (r2 << tail_bits),
            (r2 >> rem_shift) | (r3 << tail_bits),
            0,
        ];
        out[0] = shrd64(dup[k], dup[k + 1], sh);
        out[1] = shrd64(dup[k + 1], dup[k + 2], sh);
        out[2] = shrd64(dup[k + 2], dup[k + 3], sh);
        out[3] = shrd64(dup[k + 3], dup[k + 4], sh) & t_mask;
        return true;
    }

    let first_x = sx - rx;
    let mut any = 0u64;
    for (wk, dst) in out.iter_mut().enumerate().take(row_words) {
        let b = wk << 6;
        let mut val = if b + 64 <= first_x {
            read_u64_shrd(bits, p_row + rx + b)
        } else if b >= first_x {
            read_u64_shrd(bits, p_row + (b - first_x))
        } else {
            let n1 = first_x - b;
            let mask1 = (1u64 << n1) - 1;
            (read_u64_shrd(bits, p_row + rx + b) & mask1)
                | (read_u64_shrd(bits, p_row) << n1)
        };
        if wk + 1 == row_words {
            val &= tail_mask;
        }
        *dst = val;
        any |= val;
    }
    any != 0
}

// Unpack one physical Z-slice from ring-wrapped `bits` into logical row-aligned `u64` words.
#[allow(clippy::too_many_arguments)]
fn unpack_phys_slice_to_rows(
    bits: &[u64],
    p_plane: usize,
    sx: usize,
    sy: usize,
    rx: usize,
    ry: usize,
    row_words: usize,
    tail_mask: u64,
    dst_rows: &mut [u64],
) {
    let y_split = sy - ry;
    for ly in 0..y_split {
        let off = ly * row_words;
        let _ = unpack_phys_row_words(
            bits,
            p_plane + (ry + ly) * sx,
            sx,
            rx,
            row_words,
            tail_mask,
            &mut dst_rows[off..off + row_words],
        );
    }
    for py in 0..ry {
        let off = (y_split + py) * row_words;
        let _ = unpack_phys_row_words(
            bits,
            p_plane + py * sx,
            sx,
            rx,
            row_words,
            tail_mask,
            &mut dst_rows[off..off + row_words],
        );
    }
}

// Pack one logical row-aligned Z-slice into byte-packed `out_slice` (precondition: `(sx*sy)&7 == 0`).
fn pack_rows_slice_to_bytes(
    rows: &[u64],
    sx: usize,
    sy: usize,
    row_words: usize,
    out_slice: &mut [u8],
) {
    if sx == 200 {
        for ly in 0..sy {
            let r = ly * 4;
            let o = ly * 25;
            out_slice[o..o + 8].copy_from_slice(&rows[r].to_le_bytes());
            out_slice[o + 8..o + 16].copy_from_slice(&rows[r + 1].to_le_bytes());
            out_slice[o + 16..o + 24].copy_from_slice(&rows[r + 2].to_le_bytes());
            out_slice[o + 24] = rows[r + 3] as u8;
        }
        return;
    }
    if sx == 220 && (sy & 1) == 0 {
        // Pair two 220-bit rows into 55 exact bytes (7 zero-branch LE stores).
        let pairs = sy >> 1;
        for p in 0..pairs {
            let ra = p * 8;
            let rb = ra + 4;
            let o = p * 55;
            let (a0, a1, a2, a3) = (rows[ra], rows[ra + 1], rows[ra + 2], rows[ra + 3]);
            let (b0, b1, b2, b3) = (rows[rb], rows[rb + 1], rows[rb + 2], rows[rb + 3]);
            out_slice[o..o + 8].copy_from_slice(&a0.to_le_bytes());
            out_slice[o + 8..o + 16].copy_from_slice(&a1.to_le_bytes());
            out_slice[o + 16..o + 24].copy_from_slice(&a2.to_le_bytes());
            out_slice[o + 24..o + 32].copy_from_slice(&(a3 | (b0 << 28)).to_le_bytes());
            out_slice[o + 32..o + 40].copy_from_slice(&((b0 >> 36) | (b1 << 28)).to_le_bytes());
            out_slice[o + 40..o + 48].copy_from_slice(&((b1 >> 36) | (b2 << 28)).to_le_bytes());
            let tail7 = ((b2 >> 36) | (b3 << 28)).to_le_bytes();
            out_slice[o + 48..o + 55].copy_from_slice(&tail7[..7]);
        }
        return;
    }
    if sx == 224 {
        for ly in 0..sy {
            let r = ly * 4;
            let o = ly * 28;
            out_slice[o..o + 8].copy_from_slice(&rows[r].to_le_bytes());
            out_slice[o + 8..o + 16].copy_from_slice(&rows[r + 1].to_le_bytes());
            out_slice[o + 16..o + 24].copy_from_slice(&rows[r + 2].to_le_bytes());
            out_slice[o + 24..o + 28].copy_from_slice(&(rows[r + 3] as u32).to_le_bytes());
        }
        return;
    }
    if (sx & 7) == 0 {
        let row_bytes = sx >> 3;
        let full_w = row_bytes >> 3;
        let rem_b = row_bytes & 7;
        for ly in 0..sy {
            let r = ly * row_words;
            let o = ly * row_bytes;
            for k in 0..full_w {
                out_slice[o + k * 8..o + k * 8 + 8].copy_from_slice(&rows[r + k].to_le_bytes());
            }
            if rem_b > 0 {
                let bytes = rows[r + full_w].to_le_bytes();
                out_slice[o + full_w * 8..o + row_bytes].copy_from_slice(&bytes[..rem_b]);
            }
        }
        return;
    }
    let (mut acc, mut acc_bits, mut out_byte) = (0u64, 0u32, 0usize);
    push_rows_to_stream(rows, sx, sy, row_words, &mut acc, &mut acc_bits, out_slice, &mut out_byte);
    finish_rows_stream(acc, out_slice, out_byte);
}

#[allow(clippy::too_many_arguments)]
#[inline(always)]
fn push_rows_to_stream(
    rows: &[u64],
    sx: usize,
    num_rows: usize,
    row_words: usize,
    acc: &mut u64,
    acc_bits: &mut u32,
    out: &mut [u8],
    out_byte: &mut usize,
) {
    let full_w = sx >> 6;
    let tail_bits = (sx & 63) as u32;
    for row_idx in 0..num_rows {
        let r = row_idx * row_words;
        for k in 0..full_w {
            let chunk = rows[r + k];
            let ab = *acc_bits;
            let combined = *acc | (chunk << ab);
            out[*out_byte..*out_byte + 8].copy_from_slice(&combined.to_le_bytes());
            *out_byte += 8;
            *acc = if ab == 0 { 0 } else { chunk >> (64 - ab) };
        }
        if tail_bits > 0 {
            let chunk = rows[r + full_w];
            let ab = *acc_bits;
            let combined = *acc | (chunk << ab);
            let total = ab + tail_bits;
            if total >= 64 {
                out[*out_byte..*out_byte + 8].copy_from_slice(&combined.to_le_bytes());
                *out_byte += 8;
                *acc = if ab == 0 { 0 } else { chunk >> (64 - ab) };
                *acc_bits = total - 64;
            } else {
                *acc = combined;
                *acc_bits = total;
            }
        }
    }
}

#[inline(always)]
fn finish_rows_stream(acc: u64, out: &mut [u8], out_byte: usize) {
    if out_byte < out.len() {
        let bytes = acc.to_le_bytes();
        let rem = out.len() - out_byte;
        out[out_byte..].copy_from_slice(&bytes[..rem]);
    }
}

// Stream all logical row-aligned slices into `out` when `(sx*sy) % 8 != 0`.
fn pack_all_rows_to_bytes(
    rows: &[u64],
    sx: usize,
    sy: usize,
    sz: usize,
    row_words: usize,
    out: &mut [u8],
) {
    let (mut acc, mut acc_bits, mut out_byte) = (0u64, 0u32, 0usize);
    push_rows_to_stream(rows, sx, sz * sy, row_words, &mut acc, &mut acc_bits, out, &mut out_byte);
    finish_rows_stream(acc, out, out_byte);
}

#[inline(always)]
fn shrd64(lo: u64, hi: u64, sh: u32) -> u64 {
    let wide = (lo as u128) | ((hi as u128) << 64);
    (wide >> sh) as u64
}

// Branchless 64-bit funnel load (compiles to a single x86 `shrd` instruction).
// Callers guarantee `bits` has at least 1 trailing sentinel word beyond `(bit_pos >> 6)`.
#[inline(always)]
fn read_u64_shrd(words: &[u64], bit_pos: usize) -> u64 {
    let wi = bit_pos >> 6;
    let bo = (bit_pos & 63) as u32;
    shrd64(words[wi], words[wi + 1], bo)
}

const EPS_Q: i64 = 256; // 4 * f64::EPSILON * 2^58
const INF_Q: i64 = 1i64 << 62;

#[inline(always)]
fn dda_axis_f64(rem: i32, step: i32, dg: f64, frac_pos: f64, frac_neg: f64) -> (f64, f64) {
    if rem > 0 && step != 0 {
        let inv = 1.0 / dg.abs();
        (inv, (if step > 0 { frac_pos } else { frac_neg }) * inv)
    } else {
        (f64::INFINITY, f64::INFINITY)
    }
}

#[inline(always)]
fn dda_axis_q58(rem: i32, t_max: f64, t_delta: f64) -> (i64, i64, i64) {
    const Q58_SCALE: f64 = 288_230_376_151_711_744.0; // 2^58
    const ONE_Q: i64 = 1i64 << 58;
    if rem > 0 {
        let t0 = (t_max * Q58_SCALE + 0.5) as i64;
        let td = if rem == 1 { ONE_Q } else { (t_delta * Q58_SCALE + 0.5) as i64 };
        (t0, td, t0 + (rem as i64) * td)
    } else {
        (INF_Q, 0, INF_Q)
    }
}

#[allow(clippy::too_many_arguments)]
#[inline(always)]
fn dda_axis_wrap(
    wrap: bool,
    step: i32,
    start_p: usize,
    dim: usize,
    stride: usize,
    t0: i64,
    td: i64,
    dp: isize,
) -> (i64, isize) {
    if wrap {
        let steps = if step > 0 { dim - 1 - start_p } else { start_p } as i64;
        let span = ((dim - 1) * stride) as isize;
        let wdp = if step > 0 { -span } else { span };
        (t0 + steps * td, wdp)
    } else {
        (INF_Q, dp)
    }
}

#[allow(clippy::too_many_arguments)]
#[inline(always)]
fn trace_q58_loop<const WRAP: bool, const NO_STOP: bool>(
    mask: &mut [u64],
    mut p: usize,
    p_end: usize,
    mut tx: i64,
    mut ty: i64,
    mut tz: i64,
    tdx: i64,
    tdy: i64,
    tdz: i64,
    tx_stop: i64,
    ty_stop: i64,
    tz_stop: i64,
    dp_x: isize,
    dp_y: isize,
    dp_z: isize,
    tx_wrap: i64,
    ty_wrap: i64,
    tz_wrap: i64,
    wrap_dp_x: isize,
    wrap_dp_y: isize,
    wrap_dp_z: isize,
    stop_before_end: bool,
) {
    let wi_mask = mask.len() - 1;
    while p != p_end {
        mask[(p >> 6) & wi_mask] |= 1u64 << (p & 63);
        let (nx, ny, nz) = (tx + tdx, ty + tdy, tz + tdz);
        let thresh = tx.min(ty).min(tz) + EPS_Q;
        let (hx, hy, hz) = (tx <= thresh, ty <= thresh, tz <= thresh);
        let (ddx, ddy, ddz) = if WRAP {
            (
                if tx == tx_wrap { wrap_dp_x } else { dp_x },
                if ty == ty_wrap { wrap_dp_y } else { dp_y },
                if tz == tz_wrap { wrap_dp_z } else { dp_z },
            )
        } else {
            (dp_x, dp_y, dp_z)
        };
        p = p.wrapping_add_signed(
            (if hx { ddx } else { 0 }) + (if hy { ddy } else { 0 }) + (if hz { ddz } else { 0 }),
        );
        if NO_STOP {
            tx = if hx { nx } else { tx };
            ty = if hy { ny } else { ty };
            tz = if hz { nz } else { tz };
        } else {
            tx = if !hx { tx } else if nx == tx_stop { INF_Q } else { nx };
            ty = if !hy { ty } else if ny == ty_stop { INF_Q } else { ny };
            tz = if !hz { tz } else if nz == tz_stop { INF_Q } else { nz };
        }
    }
    if !stop_before_end {
        mask[(p_end >> 6) & wi_mask] |= 1u64 << (p_end & 63);
    }
}

// Branchless 1.58 fixed-point 3D DDA with t_stop elimination on 99.99% of rays.
#[allow(clippy::too_many_arguments)]
#[inline(always)]
fn trace_ray_fast(
    mask: &mut [u64],
    sx: usize,
    sy: usize,
    sz: usize,
    plane: usize,
    x0: i32,
    y0: i32,
    z0: i32,
    start_px: usize,
    start_py: usize,
    start_pz: usize,
    start_p: usize,
    frac_pos_x: f64,
    frac_neg_x: f64,
    frac_pos_y: f64,
    frac_neg_y: f64,
    frac_pos_z: f64,
    frac_neg_z: f64,
    x1: i32,
    y1: i32,
    z1: i32,
    p_end: usize,
    dgx: f64,
    dgy: f64,
    dgz: f64,
    stop_before_end: bool,
) {
    let rem_x = (x1 - x0).abs();
    let rem_y = (y1 - y0).abs();
    let rem_z = (z1 - z0).abs();
    let max_steps = rem_x + rem_y + rem_z;
    if max_steps == 0 {
        return;
    }

    let step_x = if dgx > 0.0 { 1 } else if dgx < 0.0 { -1 } else { 0 };
    let step_y = if dgy > 0.0 { 1 } else if dgy < 0.0 { -1 } else { 0 };
    let step_z = if dgz > 0.0 { 1 } else if dgz < 0.0 { -1 } else { 0 };

    let (t_delta_x, t_max_x) = dda_axis_f64(rem_x, step_x, dgx, frac_pos_x, frac_neg_x);
    let (t_delta_y, t_max_y) = dda_axis_f64(rem_y, step_y, dgy, frac_pos_y, frac_neg_y);
    let (t_delta_z, t_max_z) = dda_axis_f64(rem_z, step_z, dgz, frac_pos_z, frac_neg_z);

    let dp_x = step_x as isize;
    let dp_y = (step_y as isize) * (sx as isize);
    let dp_z = (step_z as isize) * (plane as isize);
    let mut p = start_p;

    let axis_wraps = |step: i32, start: usize, rem: i32, dim: usize| {
        if step > 0 {
            start + (rem as usize) >= dim
        } else if step < 0 {
            start < (rem as usize)
        } else {
            false
        }
    };
    let wrap_x = axis_wraps(step_x, start_px, rem_x, sx);
    let wrap_y = axis_wraps(step_y, start_py, rem_y, sy);
    let wrap_z = axis_wraps(step_z, start_pz, rem_z, sz);

    let axis_q_ok = |rem: i32, delta: i32, step: i32, tmax: f64, tdelta: f64| {
        rem == 0
            || (delta.signum() == step
                && (0.0..=2.0).contains(&tmax)
                && (rem == 1 || tdelta <= 2.0))
    };
    if axis_q_ok(rem_x, x1 - x0, step_x, t_max_x, t_delta_x)
        && axis_q_ok(rem_y, y1 - y0, step_y, t_max_y, t_delta_y)
        && axis_q_ok(rem_z, z1 - z0, step_z, t_max_z, t_delta_z)
    {
        let (tx, tdx, tx_stop) = dda_axis_q58(rem_x, t_max_x, t_delta_x);
        let (ty, tdy, ty_stop) = dda_axis_q58(rem_y, t_max_y, t_delta_y);
        let (tz, tdz, tz_stop) = dda_axis_q58(rem_z, t_max_z, t_delta_z);

        // When every axis's exit crossing strictly exceeds every axis's last entry crossing
        // by > EPS_Q, no finished axis can fire before `p == p_end`, eliminating t_stop checks.
        let t_enter_max = (if rem_x > 0 { tx_stop - tdx } else { 0 })
            .max(if rem_y > 0 { ty_stop - tdy } else { 0 })
            .max(if rem_z > 0 { tz_stop - tdz } else { 0 });
        let no_stop = tx_stop.min(ty_stop).min(tz_stop) > t_enter_max + EPS_Q;
        let any_wrap = wrap_x || wrap_y || wrap_z;

        let (tx_wrap, wrap_dp_x) = dda_axis_wrap(wrap_x, step_x, start_px, sx, 1, tx, tdx, dp_x);
        let (ty_wrap, wrap_dp_y) = dda_axis_wrap(wrap_y, step_y, start_py, sy, sx, ty, tdy, dp_y);
        let (tz_wrap, wrap_dp_z) =
            dda_axis_wrap(wrap_z, step_z, start_pz, sz, plane, tz, tdz, dp_z);

        match (any_wrap, no_stop) {
            (false, true) => trace_q58_loop::<false, true>(
                mask, p, p_end, tx, ty, tz, tdx, tdy, tdz, tx_stop, ty_stop, tz_stop, dp_x, dp_y,
                dp_z, tx_wrap, ty_wrap, tz_wrap, wrap_dp_x, wrap_dp_y, wrap_dp_z, stop_before_end,
            ),
            (false, false) => trace_q58_loop::<false, false>(
                mask, p, p_end, tx, ty, tz, tdx, tdy, tdz, tx_stop, ty_stop, tz_stop, dp_x, dp_y,
                dp_z, tx_wrap, ty_wrap, tz_wrap, wrap_dp_x, wrap_dp_y, wrap_dp_z, stop_before_end,
            ),
            (true, true) => trace_q58_loop::<true, true>(
                mask, p, p_end, tx, ty, tz, tdx, tdy, tdz, tx_stop, ty_stop, tz_stop, dp_x, dp_y,
                dp_z, tx_wrap, ty_wrap, tz_wrap, wrap_dp_x, wrap_dp_y, wrap_dp_z, stop_before_end,
            ),
            (true, false) => trace_q58_loop::<true, false>(
                mask, p, p_end, tx, ty, tz, tdx, tdy, tdz, tx_stop, ty_stop, tz_stop, dp_x, dp_y,
                dp_z, tx_wrap, ty_wrap, tz_wrap, wrap_dp_x, wrap_dp_y, wrap_dp_z, stop_before_end,
            ),
        }
        return;
    }

    // Rare degenerate f64 fallback (e.g., sub-voxel boundary rounding).
    const EPS: f64 = 4.0 * f64::EPSILON;
    let mut rx_rem = rem_x;
    let mut ry_rem = rem_y;
    let mut rz_rem = rem_z;
    let mut ftx = t_max_x;
    let mut fty = t_max_y;
    let mut ftz = t_max_z;
    let mut px = start_px;
    let mut py = start_py;
    let mut pz = start_pz;
    for _ in 0..max_steps {
        if p == p_end {
            break;
        }
        mask[p >> 6] |= 1u64 << (p & 63);
        let crossing = ftx.min(fty).min(ftz);
        if !crossing.is_finite() {
            break;
        }
        let thresh = crossing + EPS * crossing.max(1.0);
        if rx_rem > 0 && step_x != 0 && ftx <= thresh {
            if step_x > 0 {
                if px + 1 == sx { px = 0; p -= sx - 1; } else { px += 1; p += 1; }
            } else if px == 0 { px = sx - 1; p += sx - 1; } else { px -= 1; p -= 1; }
            rx_rem -= 1;
            ftx = if rx_rem == 0 { f64::INFINITY } else { ftx + t_delta_x };
        }
        if ry_rem > 0 && step_y != 0 && fty <= thresh {
            if step_y > 0 {
                if py + 1 == sy { py = 0; p -= plane - sx; } else { py += 1; p += sx; }
            } else if py == 0 { py = sy - 1; p += plane - sx; } else { py -= 1; p -= sx; }
            ry_rem -= 1;
            fty = if ry_rem == 0 { f64::INFINITY } else { fty + t_delta_y };
        }
        if rz_rem > 0 && step_z != 0 && ftz <= thresh {
            if step_z > 0 {
                if pz + 1 == sz { pz = 0; p -= (sz - 1) * plane; } else { pz += 1; p += plane; }
            } else if pz == 0 { pz = sz - 1; p += (sz - 1) * plane; } else { pz -= 1; p -= plane; }
            rz_rem -= 1;
            ftz = if rz_rem == 0 { f64::INFINITY } else { ftz + t_delta_z };
        }
    }
    if !stop_before_end {
        mask[p_end >> 6] |= 1u64 << (p_end & 63);
    }
}

// Compact dense clearing rays to one nearest endpoint per 2x2x2 coarse voxel bucket
// (10 cm at 5 cm grid) so front stair treads/edges are never pierced by a farther riser hit.
#[allow(clippy::too_many_arguments)]
fn dedup_rays_by_coarse_bucket(
    ox: f64,
    oy: f64,
    oz: f64,
    src: &[RayTarget],
    slots: &mut Vec<u64>,
    gen: &mut u16,
    out: &mut Vec<RayTarget>,
    out_dists: &mut Vec<f32>,
) {
    out.clear();
    out_dists.clear();
    if src.is_empty() {
        return;
    }
    let needed = (src.len().saturating_mul(10) / 7 + 1)
        .next_power_of_two()
        .max(4096);
    if slots.len() < needed {
        slots.resize(needed, 0);
    }
    *gen = gen.wrapping_add(1);
    if *gen == 0 {
        slots.fill(0);
        *gen = 1;
    }
    let mask = slots.len() - 1;
    let gen_hi = (*gen as u64) << 48;
    const GEN_KEY_MASK: u64 = !((1u64 << 18) - 1);
    const IDX_MASK: u64 = (1u64 << 18) - 1;
    for &t in src {
        let bx = ((t.lx as u32) >> 1) as u64;
        let by = ((t.ly as u32) >> 1) as u64;
        let bz = ((t.lz as u32) >> 1) as u64;
        let key30 = (bz << 20) | (by << 10) | bx;
        let gen_key = gen_hi | (key30 << 18);
        let dx = t.ex - ox;
        let dy = t.ey - oy;
        let dz = t.ez - oz;
        let dist_sq = (dx * dx + dy * dy + dz * dz) as f32;
        let h = (key30 as u32).wrapping_mul(0x9e37_79b1);
        let mut idx = ((h ^ (h >> 16)) as usize) & mask;
        loop {
            let sv = slots[idx];
            if (sv >> 48) != (*gen as u64) {
                let out_idx = out.len() as u64;
                slots[idx] = gen_key | out_idx;
                out.push(t);
                out_dists.push(dist_sq);
                break;
            }
            if (sv & GEN_KEY_MASK) == gen_key {
                let oi = (sv & IDX_MASK) as usize;
                if dist_sq < out_dists[oi] {
                    out_dists[oi] = dist_sq;
                    out[oi] = t;
                }
                break;
            }
            idx = (idx + 1) & mask;
        }
    }
}

// Pull back near-horizontal grazing ray endpoints (|elevation| < 15 deg) by 1.5 voxels so
// shallow floor/stair-tread rays do not carve out the surface right in front of the hit point.
#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn pullback_grazing_ray(
    ox: f64,
    oy: f64,
    oz: f64,
    target: &RayTarget,
    res: f64,
    orig_x: i32,
    orig_y: i32,
    orig_z: i32,
    sx: usize,
    sy: usize,
    sz: usize,
    rx: usize,
    ry: usize,
    rz: usize,
    plane: usize,
) -> (i32, i32, i32, usize, f64, f64, f64) {
    const GRAZING_MAX_SIN_SQ: f64 = 0.258_819_045_102_520_74 * 0.258_819_045_102_520_74; // sin(15 deg)^2
    let dx = target.ex - ox;
    let dy = target.ey - oy;
    let dz = target.ez - oz;
    let dist_sq = dx * dx + dy * dy + dz * dz;
    let min_dist = if dz.abs() <= 1e-6 { 1.5 } else { 2.5 * res };
    if dist_sq > min_dist * min_dist && dz * dz < GRAZING_MAX_SIN_SQ * dist_sq {
        let dist = dist_sq.sqrt();
        // Pull back 1.5 voxels only on downward floor/tread-grazing rays; level/upward rays
        // use 0.5 voxel pullback so low noise glints right in front of walls still clear.
        let pull_cells = if dz < -0.02 { 1.5 } else { 0.5 };
        let pull = (pull_cells * res).min(0.35 * dist);
        let scale = (dist - pull) / dist;
        let ex = ox + dx * scale;
        let ey = oy + dy * scale;
        let ez = oz + dz * scale;
        let lx = (cell_floor(ex, res) - orig_x).clamp(0, sx as i32 - 1);
        let ly = (cell_floor(ey, res) - orig_y).clamp(0, sy as i32 - 1);
        let lz = (cell_floor(ez, res) - orig_z).clamp(0, sz as i32 - 1);
        let p = wrap_add(rz, lz as usize, sz) * plane
            + wrap_add(ry, ly as usize, sy) * sx
            + wrap_add(rx, lx as usize, sx);
        return (lx, ly, lz, p, ex, ey, ez);
    }
    (target.lx, target.ly, target.lz, target.p as usize, target.ex, target.ey, target.ez)
}

#[allow(clippy::too_many_arguments)]
fn trace_rays_batches(
    worker_masks: &mut Vec<Vec<u64>>,
    mask_len: usize,
    n_words: usize,
    z_dirty: &mut [u64],
    sx: usize,
    sy: usize,
    sz: usize,
    rx: usize,
    ry: usize,
    rz: usize,
    plane: usize,
    orig_x: i32,
    orig_y: i32,
    orig_z: i32,
    x0: i32,
    y0: i32,
    z0: i32,
    start_px: usize,
    start_py: usize,
    start_pz: usize,
    start_p: usize,
    ox: f64,
    oy: f64,
    oz: f64,
    res: f64,
    inv_res: f64,
    frac_pos_x: f64,
    frac_neg_x: f64,
    frac_pos_y: f64,
    frac_neg_y: f64,
    frac_pos_z: f64,
    frac_neg_z: f64,
    near_targets: &[RayTarget],
    far_targets: &[RayTarget],
    pullback_grazing: bool,
) {
    let near_len = near_targets.len();
    let total = near_len + far_targets.len();
    if total == 0 {
        return;
    }

    let threads = worker_pool::worker_threads();
    let ray_threads = if mask_len > 16_384 {
        threads.min(4)
    } else {
        threads
    };
    let n_lanes = ray_threads.min(total / 512).max(2).min(ray_threads);
    if total >= 512 && n_lanes > 1 {
        while worker_masks.len() < n_lanes {
            worker_masks.push(vec![0u64; mask_len]);
        }
        let lanes = &mut worker_masks[..n_lanes];
        let min_lz_atom = AtomicI32::new(z0);
        let max_lz_atom = AtomicI32::new(z0);
        let next_ray = AtomicUsize::new(0);
        const RAY_CHUNK: usize = 64;

        // Each worker steals 64-ray batches into its own private L2-hot bitmask (zero atomics
        // inside DDA, zero cache-line bouncing, balanced across near/wall/far ray lengths).
        worker_pool::parallel_for_lanes(lanes, |_, _, lane_mask| {
            let mut local_min = z0;
            let mut local_max = z0;
            let buf = lane_mask.as_mut_slice();
            loop {
                let start = next_ray.fetch_add(RAY_CHUNK, Ordering::Relaxed);
                if start >= total {
                    break;
                }
                let end = (start + RAY_CHUNK).min(total);
                for idx in start..end {
                    let (target, stop_before_end) = if idx < near_len {
                        (&near_targets[idx], true)
                    } else {
                        (&far_targets[idx - near_len], false)
                    };
                    let (lx, ly, lz, p_end, ex, ey, ez) = if stop_before_end && pullback_grazing {
                        pullback_grazing_ray(
                            ox, oy, oz, target, res, orig_x, orig_y, orig_z, sx, sy, sz, rx, ry,
                            rz, plane,
                        )
                    } else {
                        (target.lx, target.ly, target.lz, target.p as usize, target.ex, target.ey, target.ez)
                    };
                    local_min = local_min.min(lz);
                    local_max = local_max.max(lz);
                    trace_ray_fast(
                        buf,
                        sx,
                        sy,
                        sz,
                        plane,
                        x0,
                        y0,
                        z0,
                        start_px,
                        start_py,
                        start_pz,
                        start_p,
                        frac_pos_x,
                        frac_neg_x,
                        frac_pos_y,
                        frac_neg_y,
                        frac_pos_z,
                        frac_neg_z,
                        lx,
                        ly,
                        lz,
                        p_end,
                        (ex - ox) * inv_res,
                        (ey - oy) * inv_res,
                        (ez - oz) * inv_res,
                        stop_before_end,
                    );
                }
            }
            min_lz_atom.fetch_min(local_min, Ordering::Relaxed);
            max_lz_atom.fetch_max(local_max, Ordering::Relaxed);
        });

        let min_lz = min_lz_atom.load(Ordering::Relaxed);
        let max_lz = max_lz_atom.load(Ordering::Relaxed);
        for lz in (min_lz as usize)..=(max_lz as usize) {
            set_bit(z_dirty, wrap_add(rz, lz, sz));
        }

        // Merge lanes 1..threads into lane 0 and clear lanes 1..threads in one parallel pass.
        if (plane & 63) == 0 {
            if let Some((pz0, pz1)) = active_bit_span(z_dirty, sz) {
                worker_pool::parallel_merge_clear_lanes(lanes, plane >> 6, pz0, pz1, z_dirty);
            }
        } else {
            let (first, rest) = lanes.split_at_mut(1);
            let primary = &mut first[0];
            for other in rest.iter_mut() {
                let mut prev = 0usize;
                for pz in 0..sz {
                    if !test_bit(z_dirty, pz) {
                        continue;
                    }
                    let wi0 = ((pz * plane) >> 6).max(prev);
                    let wi1 = (((pz + 1) * plane + 63) >> 6).min(n_words);
                    prev = wi1;
                    for wi in wi0..wi1 {
                        primary[wi] |= other[wi];
                        other[wi] = 0;
                    }
                }
            }
        }
        return;
    }

    let mask = worker_masks[0].as_mut_slice();
    let mut min_lz = z0;
    let mut max_lz = z0;
    for &(targets, stop_before_end) in &[(near_targets, true), (far_targets, false)] {
        for target in targets {
            let (lx, ly, lz, p_end, ex, ey, ez) = if stop_before_end && pullback_grazing {
                pullback_grazing_ray(
                    ox, oy, oz, target, res, orig_x, orig_y, orig_z, sx, sy, sz, rx, ry, rz, plane,
                )
            } else {
                (target.lx, target.ly, target.lz, target.p as usize, target.ex, target.ey, target.ez)
            };
            min_lz = min_lz.min(lz);
            max_lz = max_lz.max(lz);
            trace_ray_fast(
                mask,
                sx,
                sy,
                sz,
                plane,
                x0,
                y0,
                z0,
                start_px,
                start_py,
                start_pz,
                start_p,
                frac_pos_x,
                frac_neg_x,
                frac_pos_y,
                frac_neg_y,
                frac_pos_z,
                frac_neg_z,
                lx,
                ly,
                lz,
                p_end,
                (ex - ox) * inv_res,
                (ey - oy) * inv_res,
                (ez - oz) * inv_res,
                stop_before_end,
            );
        }
    }
    for lz in (min_lz as usize)..=(max_lz as usize) {
        set_bit(z_dirty, wrap_add(rz, lz, sz));
    }
}

#[inline(always)]
fn clear_bit_range(a: &mut [u64], rel_start: usize, run_len: usize) {
    if run_len == 0 {
        return;
    }
    let rel_end = rel_start + run_len;
    let first_wi = rel_start >> 6;
    let last_wi = (rel_end - 1) >> 6;
    let start_mask = u64::MAX << (rel_start & 63);
    let end_off = rel_end & 63;
    let end_mask = if end_off == 0 {
        u64::MAX
    } else {
        (1u64 << end_off) - 1
    };
    for wi in first_wi..=last_wi {
        let mut mask = u64::MAX;
        if wi == first_wi {
            mask &= start_mask;
        }
        if wi == last_wi {
            mask &= end_mask;
        }
        a[wi] &= !mask;
    }
}

#[inline(always)]
fn clear_bit_range_pair(a: &mut [u64], b: &mut [u64], rel_start: usize, run_len: usize) -> usize {
    if run_len == 0 {
        return 0;
    }
    let rel_end = rel_start + run_len;
    let first_wi = rel_start >> 6;
    let last_wi = (rel_end - 1) >> 6;
    let start_mask = u64::MAX << (rel_start & 63);
    let end_off = rel_end & 63;
    let end_mask = if end_off == 0 {
        u64::MAX
    } else {
        (1u64 << end_off) - 1
    };
    let mut cleared = 0usize;
    for wi in first_wi..=last_wi {
        let mut mask = u64::MAX;
        if wi == first_wi {
            mask &= start_mask;
        }
        if wi == last_wi {
            mask &= end_mask;
        }
        let aw = a[wi] & mask;
        if aw != 0 {
            cleared += aw.count_ones() as usize;
            a[wi] &= !mask;
        }
        b[wi] &= !mask;
    }
    cleared
}

#[allow(clippy::too_many_arguments)]
#[inline(always)]
fn evict_word_range<F: FnMut(u32)>(
    lo: &mut [i8],
    occ: &mut [u64],
    kf: &mut [u64],
    sat: &mut [u64],
    rel_start: usize,
    run_len: usize,
    z_base: usize,
    has_occ: bool,
    has_kf: bool,
    clear_deferred_lo: bool,
    occ_dec: &mut u32,
    kf_dec: &mut usize,
    mut on_occ_evict: F,
) {
    if run_len == 0 {
        return;
    }
    let rel_end = rel_start + run_len;
    let first_wi = rel_start >> 6;
    let last_wi = (rel_end - 1) >> 6;
    let start_mask = u64::MAX << (rel_start & 63);
    let end_off = rel_end & 63;
    let end_mask = if end_off == 0 {
        u64::MAX
    } else {
        (1u64 << end_off) - 1
    };

    let mut had_any = false;
    if has_occ {
        for wi in first_wi..=last_wi {
            let mut mask = u64::MAX;
            if wi == first_wi {
                mask &= start_mask;
            }
            if wi == last_wi {
                mask &= end_mask;
            }
            let mut w = occ[wi] & mask;
            if w != 0 {
                had_any = true;
                occ[wi] &= !w;
                *occ_dec += w.count_ones();
                let word_base = z_base + (wi << 6);
                while w != 0 {
                    let p = (word_base + w.trailing_zeros() as usize) as u32;
                    w &= w - 1;
                    on_occ_evict(p);
                }
            }
        }
    }
    if has_kf {
        for wi in first_wi..=last_wi {
            let mut mask = u64::MAX;
            if wi == first_wi {
                mask &= start_mask;
            }
            if wi == last_wi {
                mask &= end_mask;
            }
            let kf_w = kf[wi] & mask;
            if kf_w != 0 {
                had_any = true;
                *kf_dec += kf_w.count_ones() as usize;
                kf[wi] &= !mask;
                sat[wi] &= !mask;
            }
        }
    }
    // Invariant: log_odds[p] != 0 implies occupied_bits[p] || known_free_bits[p]
    // (or a deferred 1-hit cell when min_hits >= 2).
    if had_any || clear_deferred_lo {
        lo[rel_start..rel_end].fill(0);
    }
}

#[allow(clippy::too_many_arguments)]
#[inline(always)]
fn evict_slice_range(
    lo_slice: &mut [i8],
    occ_slice: &mut [u64],
    kf_slice: &mut [u64],
    sat_slice: &mut [u64],
    rel_start: usize,
    run_len: usize,
    z_base: usize,
    has_occ: bool,
    has_kf: bool,
    clear_deferred_lo: bool,
    evicted_shards: &mut [Vec<u32>; HIT_BOUNDS_SHARDS],
    occ_dec: &mut u32,
    kf_dec: &mut usize,
) {
    evict_word_range(
        lo_slice,
        occ_slice,
        kf_slice,
        sat_slice,
        rel_start,
        run_len,
        z_base,
        has_occ,
        has_kf,
        clear_deferred_lo,
        occ_dec,
        kf_dec,
        |p| evicted_shards[hit_bounds_shard(p)].push(p),
    );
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
                inflated_row_bits: vec![0; sz * plane_words_padded],
                z_inf_counts: vec![0; sz],
                inflated_count: 0,
                measured_packed: if pack_cached { vec![0; bitmap_bytes] } else { Vec::new() },
                inflated_packed: if pack_cached { vec![0; bitmap_bytes] } else { Vec::new() },
                meas_z_dirty: vec![0; z_words],
                meas_all_dirty: false,
                inf_src_z_dirty: vec![0; z_words],
                inf_all_dirty: false,
                inf_z_dirty: vec![0; z_words],
                tmp_z_plane: vec![0; plane_words_padded],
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

    /// Clear occupied voxels inside `[min_xyz, max_xyz]` without flushing inflation yet.
    /// Callers batching multiple box clears right before `update()` defer inflation until pack.
    pub fn clear_occupied_box_deferred(&mut self, min_xyz: [f64; 3], max_xyz: [f64; 3]) -> usize {
        self.clear_occupied_box_impl(min_xyz, max_xyz, false)
    }

    /// Clear transient occupied voxels inside `[min_xyz, max_xyz]` while preserving saturated
    /// static wall/structure cells (`log_odds >= L_MAX`) so dynamic wakes near walls do not carve them.
    pub fn clear_transient_occupied_box(&mut self, min_xyz: [f64; 3], max_xyz: [f64; 3]) -> usize {
        self.clear_occupied_box_impl(min_xyz, max_xyz, true)
    }

    /// Deferred variant of `clear_transient_occupied_box` for batching right before `update()`.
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

    #[inline]
    fn mark_render_dirty(&mut self) {
        let cache = self.render_cache.get_mut().unwrap_or_else(|e| e.into_inner());
        if self.all_slices_dirty {
            cache.meas_all_dirty = true;
            cache.inf_all_dirty = true;
            cache.meas_z_dirty.fill(0);
            cache.inf_src_z_dirty.fill(0);
            self.all_slices_dirty = false;
            self.occ_z_dirty.fill(0);
        } else {
            for wi in 0..self.occ_z_dirty.len() {
                let w = self.occ_z_dirty[wi];
                if w != 0 {
                    cache.meas_z_dirty[wi] |= w;
                    cache.inf_src_z_dirty[wi] |= w;
                    self.occ_z_dirty[wi] = 0;
                }
            }
        }
    }

    // Rebuild logical measured row cache ONLY for dirty Z-slices (skips 2D disk dilation).
    fn flush_measured_locked(&self, cache: &mut RenderCache) {
        if !cache.meas_all_dirty && cache.meas_z_dirty.iter().all(|&w| w == 0) {
            return;
        }
        let (sx, sy, sz) = (self.sx, self.sy, self.sz);
        let (rx, ry, rz) = (self.ring[0], self.ring[1], self.ring[2]);
        let plane = self.plane_xy;
        let row_words = self.row_words;
        let tail_mask = self.row_tail_mask;
        let pwp = self.plane_words_padded;
        let pack_cached = self.pack_cached;
        let slice_bytes = plane >> 3;
        let full_rebuild = cache.meas_all_dirty;
        let meas_pack_unit = if pack_cached { slice_bytes } else { 0 };
        let occ_bits = &self.occupied_bits;
        let z_occ = &self.z_occ_counts;

        let refresh_slice = |pz: usize, dst: &mut [u64], packed: &mut [u8], nonempty: &mut bool| {
            if z_occ[pz] == 0 {
                if *nonempty {
                    dst.fill(0);
                    if pack_cached {
                        packed.fill(0);
                    }
                    *nonempty = false;
                }
            } else {
                unpack_phys_slice_to_rows(
                    occ_bits, pz * plane, sx, sy, rx, ry, row_words, tail_mask, dst,
                );
                if pack_cached {
                    pack_rows_slice_to_bytes(dst, sx, sy, row_words, packed);
                }
                *nonempty = true;
            }
        };

        let dirty_meas_cnt: usize = if full_rebuild {
            sz
        } else {
            cache.meas_z_dirty.iter().map(|w| w.count_ones() as usize).sum()
        };

        if dirty_meas_cnt >= 6 && worker_pool::worker_threads() > 1 {
            let (lz0, lz1) = if full_rebuild {
                (0, sz)
            } else {
                active_bit_span(&cache.meas_z_dirty, sz).unwrap_or((0, 0))
            };
            let meas_z_dirty = &cache.meas_z_dirty;
            let pack_slice = if pack_cached {
                &mut cache.measured_packed[lz0 * slice_bytes..lz1 * slice_bytes]
            } else {
                &mut []
            };
            worker_pool::parallel_for_chunks_mut3(
                lz1 - lz0,
                &mut cache.measured_row_bits[lz0 * pwp..lz1 * pwp],
                pwp,
                pack_slice,
                meas_pack_unit,
                &mut cache.measured_slice_nonempty[lz0..lz1],
                1,
                1,
                |rel_start, rel_end, meas_rows_sub, meas_pack_sub, nonempty_sub| {
                    for off in 0..(rel_end - rel_start) {
                        let lz = lz0 + rel_start + off;
                        if !full_rebuild && !test_bit(meas_z_dirty, lz) {
                            continue;
                        }
                        let packed = if pack_cached {
                            &mut meas_pack_sub[off * slice_bytes..(off + 1) * slice_bytes]
                        } else {
                            &mut []
                        };
                        refresh_slice(
                            wrap_add(rz, lz, sz),
                            &mut meas_rows_sub[off * pwp..(off + 1) * pwp],
                            packed,
                            &mut nonempty_sub[off],
                        );
                    }
                },
            );
        } else {
            for lz in 0..sz {
                if !full_rebuild && !test_bit(&cache.meas_z_dirty, lz) {
                    continue;
                }
                let packed = if pack_cached {
                    &mut cache.measured_packed[lz * slice_bytes..(lz + 1) * slice_bytes]
                } else {
                    &mut []
                };
                refresh_slice(
                    wrap_add(rz, lz, sz),
                    &mut cache.measured_row_bits[lz * pwp..(lz + 1) * pwp],
                    packed,
                    &mut cache.measured_slice_nonempty[lz],
                );
            }
        }
        cache.meas_all_dirty = false;
        cache.meas_z_dirty.fill(0);
    }

    // Rebuild logical inflated caches ONLY for dirty Z-slices via SWAR 2D dilation.
    fn flush_inflation_locked(&self, cache: &mut RenderCache) {
        self.flush_measured_locked(cache);
        if !cache.inf_all_dirty && cache.inf_src_z_dirty.iter().all(|&w| w == 0) {
            return;
        }
        let (sx, sy, sz) = (self.sx, self.sy, self.sz);
        let plane = self.plane_xy;
        let row_words = self.row_words;
        let tail_mask = self.row_tail_mask;
        let pwp = self.plane_words_padded;
        let pack_cached = self.pack_cached;
        let slice_bytes = plane >> 3;
        let full_rebuild = cache.inf_all_dirty;
        let meas_pack_unit = if pack_cached { slice_bytes } else { 0 };
        let (dz_min, dz_max) = (self.dz_min, self.dz_max);

        if !full_rebuild {
            cache.inf_z_dirty.fill(0);
            for wi in 0..cache.inf_src_z_dirty.len() {
                let mut w = cache.inf_src_z_dirty[wi];
                while w != 0 {
                    let lz = (wi << 6) + w.trailing_zeros() as usize;
                    w &= w - 1;
                    let nz0 = (lz as i32 + dz_min).max(0);
                    let nz1 = (lz as i32 + dz_max).min(sz as i32 - 1);
                    if nz0 <= nz1 {
                        for nz in nz0 as usize..=nz1 as usize {
                            set_bit(&mut cache.inf_z_dirty, nz);
                        }
                    }
                }
            }
        }
        cache.inf_all_dirty = false;
        cache.inf_src_z_dirty.fill(0);

        let dirty_inf_cnt: usize = if full_rebuild {
            sz
        } else {
            cache.inf_z_dirty.iter().map(|w| w.count_ones() as usize).sum()
        };
        let meas_rows = &cache.measured_row_bits;
        let meas_nonempty = &cache.measured_slice_nonempty;
        let dilate_plan = &self.dilate_plan;
        let span_slots = &self.span_slots;
        let dilate_slots = self.dilate_slots;

        let inflate_slice = |nz: usize,
                             dst_slice: &mut [u64],
                             packed: &mut [u8],
                             z_cnt: &mut u32,
                             tmp_plane: &mut Vec<u64>,
                             scratch: &mut Vec<u64>| {
            let lo_i = (nz as i32 - dz_max).max(0);
            let hi_i = (nz as i32 - dz_min).min(sz as i32 - 1);
            let (mut active_cnt, mut first_lz) = (0usize, 0usize);
            if lo_i <= hi_i {
                for lz in lo_i as usize..=hi_i as usize {
                    if meas_nonempty[lz] {
                        if active_cnt == 0 {
                            first_lz = lz;
                        }
                        active_cnt += 1;
                    }
                }
            }
            if active_cnt == 0 {
                if *z_cnt > 0 {
                    *z_cnt = 0;
                    dst_slice.fill(0);
                    if pack_cached {
                        packed.fill(0);
                    }
                }
                return;
            }
            let src_2d: &[u64] = if active_cnt == 1 {
                &meas_rows[first_lz * pwp..(first_lz + 1) * pwp]
            } else {
                if tmp_plane.len() != pwp {
                    tmp_plane.resize(pwp, 0);
                }
                tmp_plane.copy_from_slice(&meas_rows[first_lz * pwp..(first_lz + 1) * pwp]);
                for lz in (first_lz + 1)..=(hi_i as usize) {
                    if !meas_nonempty[lz] {
                        continue;
                    }
                    let slice = &meas_rows[lz * pwp..(lz + 1) * pwp];
                    for (dst, &s) in tmp_plane.iter_mut().zip(slice.iter()) {
                        *dst |= s;
                    }
                }
                tmp_plane
            };
            let new_cnt = dilate_plane_2d(
                src_2d, dst_slice, sy, row_words, tail_mask, dilate_plan, span_slots, dilate_slots,
                scratch,
            );
            *z_cnt = new_cnt as u32;
            if pack_cached {
                pack_rows_slice_to_bytes(dst_slice, sx, sy, row_words, packed);
            }
        };

        if dirty_inf_cnt >= 6 && worker_pool::worker_threads() > 1 {
            let (nz0, nz1) = if full_rebuild {
                (0, sz)
            } else {
                active_bit_span(&cache.inf_z_dirty, sz).unwrap_or((0, 0))
            };
            let inf_z_dirty = &cache.inf_z_dirty;
            let pack_slice = if pack_cached {
                &mut cache.inflated_packed[nz0 * slice_bytes..nz1 * slice_bytes]
            } else {
                &mut []
            };
            worker_pool::parallel_for_chunks_mut3(
                nz1 - nz0,
                &mut cache.inflated_row_bits[nz0 * pwp..nz1 * pwp],
                pwp,
                pack_slice,
                meas_pack_unit,
                &mut cache.z_inf_counts[nz0..nz1],
                1,
                1,
                |rel_start, rel_end, inf_rows_sub, inf_pack_sub, counts_sub| {
                    let mut tmp_plane = Vec::new();
                    let mut scratch = Vec::new();
                    for off in 0..(rel_end - rel_start) {
                        let nz = nz0 + rel_start + off;
                        if !full_rebuild && !test_bit(inf_z_dirty, nz) {
                            continue;
                        }
                        let packed = if pack_cached {
                            &mut inf_pack_sub[off * slice_bytes..(off + 1) * slice_bytes]
                        } else {
                            &mut []
                        };
                        inflate_slice(
                            nz,
                            &mut inf_rows_sub[off * pwp..(off + 1) * pwp],
                            packed,
                            &mut counts_sub[off],
                            &mut tmp_plane,
                            &mut scratch,
                        );
                    }
                },
            );
            cache.inflated_count = cache.z_inf_counts.iter().map(|&c| c as usize).sum();
            return;
        }

        for nz in 0..sz {
            if !full_rebuild && !test_bit(&cache.inf_z_dirty, nz) {
                continue;
            }
            let prev = cache.z_inf_counts[nz] as usize;
            let packed = if pack_cached {
                &mut cache.inflated_packed[nz * slice_bytes..(nz + 1) * slice_bytes]
            } else {
                &mut []
            };
            inflate_slice(
                nz,
                &mut cache.inflated_row_bits[nz * pwp..(nz + 1) * pwp],
                packed,
                &mut cache.z_inf_counts[nz],
                &mut cache.tmp_z_plane,
                &mut cache.dilate_scratch,
            );
            cache.inflated_count = cache.inflated_count - prev + cache.z_inf_counts[nz] as usize;
        }
    }

    #[inline(always)]
    fn phys_to_coords(&self, p: usize) -> (usize, usize, usize) {
        let (pz, rem) = self.div_plane.div_rem(p);
        let (py, px) = self.div_sx.div_rem(rem);
        (px, py, pz)
    }

    // A measured endpoint blocks immediately even when prior free-space log-odds
    // dominate; only a subsequent ray passing through the cell resolves it.
    #[inline(always)]
    fn apply_hit_phys_deferred(&mut self, p: usize, lz: usize) {
        let cur = self.log_odds[p];
        let cap = if test_bit(&self.ever_free_bits, p) {
            L_EVER_FREE_MAX
        } else {
            L_MAX
        };
        // Saturated L_MAX cells are guaranteed occupied, non-free, and non-saturated-free.
        if cur == L_MAX {
            return;
        }
        if cur == L_MIN {
            clear_bit(&mut self.saturated_free_bits, p);
        }
        let next = cur.saturating_add(L_HIT).min(cap);
        self.log_odds[p] = next;
        if !test_bit(&self.occupied_bits, p) {
            set_bit(&mut self.occupied_bits, p);
            self.occupied_count += 1;
            let pz = wrap_add(self.ring[2], lz, self.sz);
            self.z_occ_counts[pz] += 1;
            set_bit(&mut self.occ_z_dirty, lz);
        }
        if test_bit(&self.ray_free_bits, p) {
            clear_bit(&mut self.ray_free_bits, p);
        }
        if test_bit(&self.known_free_bits, p) {
            clear_bit(&mut self.known_free_bits, p);
            clear_bit(&mut self.drop_fresh_bits, p);
            self.known_free_count -= 1;
        }
    }

    #[inline(always)]
    fn apply_miss_phys_deferred(&mut self, p: usize) {
        let next = self.log_odds[p].saturating_add(L_MISS).max(L_MIN);
        self.log_odds[p] = next;
        if next >= L_OCC_EXIT {
            return;
        }
        if next == L_MIN {
            set_bit(&mut self.saturated_free_bits, p);
            set_bit(&mut self.ever_free_bits, p);
        }
        let (pz, _) = self.div_plane.div_rem(p);
        if test_bit(&self.occupied_bits, p) {
            clear_bit(&mut self.occupied_bits, p);
            self.occupied_count -= 1;
            self.z_occ_counts[pz] -= 1;
            self.hit_bounds.remove(p as u32);
            let lz = unwrap_sub(pz, self.ring[2], self.sz);
            set_bit(&mut self.occ_z_dirty, lz);
        }
        if !test_bit(&self.ray_free_bits, p) {
            set_bit(&mut self.ray_free_bits, p);
            self.z_has_rf[pz] = true;
        }
    }

    fn decay_drop_free_bits(&mut self) -> bool {
        let sz = self.sz;
        let plane = self.plane_xy;
        let n_words = self.ray_seen_words;
        let mut removed = 0usize;
        if (plane & 63) == 0 {
            let slice_words = plane >> 6;
            for pz in 0..sz {
                if !self.z_has_kf[pz] {
                    continue;
                }
                let wi0 = pz * slice_words;
                let wi1 = wi0 + slice_words;
                let mut any_left = false;
                for wi in wi0..wi1 {
                    let active = self.known_free_bits[wi];
                    if active == 0 {
                        self.drop_fresh_bits[wi] = 0;
                        continue;
                    }
                    let next_active = active & self.drop_fresh_bits[wi];
                    let expired = active & !next_active;
                    if expired != 0 {
                        self.known_free_bits[wi] = next_active;
                        removed += expired.count_ones() as usize;
                    }
                    self.drop_fresh_bits[wi] = 0;
                    if next_active != 0 {
                        any_left = true;
                    }
                }
                if !any_left {
                    self.z_has_kf[pz] = false;
                }
            }
        } else {
            for wi in 0..n_words {
                let active = self.known_free_bits[wi];
                if active == 0 {
                    self.drop_fresh_bits[wi] = 0;
                    continue;
                }
                let next_active = active & self.drop_fresh_bits[wi];
                let expired = active & !next_active;
                if expired != 0 {
                    self.known_free_bits[wi] = next_active;
                    removed += expired.count_ones() as usize;
                }
                self.drop_fresh_bits[wi] = 0;
            }
            if self.known_free_count == removed {
                self.z_has_kf.fill(false);
            }
        }
        self.known_free_count -= removed;
        removed > 0
    }

    #[inline(always)]
    fn evict_row_range(&mut self, run_start: usize, run_len: usize, pz: usize) {
        let mut occ_dec = 0u32;
        let mut rf_dec = 0usize;
        evict_word_range(
            &mut self.log_odds,
            &mut self.occupied_bits,
            &mut self.ray_free_bits,
            &mut self.saturated_free_bits,
            run_start,
            run_len,
            0,
            self.z_occ_counts[pz] > 0,
            self.z_has_rf[pz],
            self.min_hits >= 2,
            &mut occ_dec,
            &mut rf_dec,
            |p| self.hit_bounds.remove(p),
        );
        self.occupied_count -= occ_dec as usize;
        self.z_occ_counts[pz] -= occ_dec;
        if self.z_has_rf[pz] {
            clear_bit_range(&mut self.ever_free_bits, run_start, run_len);
        }
        if self.z_has_kf[pz] {
            self.known_free_count -= clear_bit_range_pair(
                &mut self.known_free_bits,
                &mut self.drop_fresh_bits,
                run_start,
                run_len,
            );
        }
    }

    fn roll_to_origin(&mut self, target_origin: [i32; 3]) {
        if !self.initialized {
            self.origin_cell = target_origin;
            self.initialized = true;
            return;
        }
        let dx = target_origin[0] - self.origin_cell[0];
        let dy = target_origin[1] - self.origin_cell[1];
        let dz = target_origin[2] - self.origin_cell[2];
        let thresh = self.roll_threshold_cells;
        if dx.abs() < thresh && dy.abs() < thresh && dz.abs() < thresh {
            return;
        }
        if dx.unsigned_abs() as usize >= self.sx
            || dy.unsigned_abs() as usize >= self.sy
            || dz.unsigned_abs() as usize >= self.sz
        {
            self.clear();
            self.origin_cell = target_origin;
            self.initialized = true;
            return;
        }

        if dx != 0 {
            self.roll_axis_x(dx);
        }
        if dy != 0 {
            self.roll_axis_y(dy);
        }
        if dz != 0 {
            self.roll_axis_z(dz);
        }
        self.all_slices_dirty = true;
    }

    fn evict_slices_parallel<F>(&mut self, clear_deferred_lo: bool, evict_slice: F)
    where
        F: Fn(
                &mut [i8],
                &mut [u64],
                &mut [u64],
                &mut [u64],
                usize,
                bool,
                bool,
                &mut [Vec<u32>; HIT_BOUNDS_SHARDS],
                &mut u32,
                &mut usize,
            ) + Sync,
    {
        let sz = self.sz;
        let plane = self.plane_xy;
        let slice_words = plane >> 6;
        let z_occ_counts = &self.z_occ_counts;
        let z_has_rf = &self.z_has_rf;
        let occ_removed = AtomicUsize::new(0);
        let z_occ_dec: [AtomicU32; 256] = std::array::from_fn(|_| AtomicU32::new(0));
        let shard_evicts: [Mutex<Vec<u32>>; HIT_BOUNDS_SHARDS] =
            std::array::from_fn(|_| Mutex::new(Vec::new()));

        worker_pool::parallel_for_chunks_mut4(
            sz,
            &mut self.log_odds[..sz * plane],
            plane,
            &mut self.occupied_bits[..sz * slice_words],
            slice_words,
            &mut self.ray_free_bits[..sz * slice_words],
            slice_words,
            &mut self.saturated_free_bits[..sz * slice_words],
            slice_words,
            2,
            |pz_start, pz_end, lo_sub, occ_sub, rf_sub, sat_sub| {
                let mut local_occ = 0usize;
                let mut local_rf = 0usize;
                let mut local_shards: [Vec<u32>; HIT_BOUNDS_SHARDS] =
                    std::array::from_fn(|_| Vec::new());
                for off in 0..(pz_end - pz_start) {
                    let pz = pz_start + off;
                    let has_occ = z_occ_counts[pz] > 0;
                    let has_rf = z_has_rf[pz];
                    if !clear_deferred_lo && !has_occ && !has_rf {
                        continue;
                    }
                    let lo_s = &mut lo_sub[off * plane..(off + 1) * plane];
                    let occ_s = &mut occ_sub[off * slice_words..(off + 1) * slice_words];
                    let rf_s = &mut rf_sub[off * slice_words..(off + 1) * slice_words];
                    let sat_s = &mut sat_sub[off * slice_words..(off + 1) * slice_words];
                    let mut slice_occ_dec = 0u32;
                    evict_slice(
                        lo_s,
                        occ_s,
                        rf_s,
                        sat_s,
                        pz * plane,
                        has_occ,
                        has_rf,
                        &mut local_shards,
                        &mut slice_occ_dec,
                        &mut local_rf,
                    );
                    if slice_occ_dec > 0 {
                        z_occ_dec[pz].store(slice_occ_dec, Ordering::Relaxed);
                        local_occ += slice_occ_dec as usize;
                    }
                }
                if local_occ > 0 {
                    occ_removed.fetch_add(local_occ, Ordering::Relaxed);
                    for sh in 0..HIT_BOUNDS_SHARDS {
                        if !local_shards[sh].is_empty() {
                            shard_evicts[sh]
                                .lock()
                                .unwrap_or_else(|e| e.into_inner())
                                .extend_from_slice(&local_shards[sh]);
                        }
                    }
                }
            },
        );

        let total_occ = occ_removed.load(Ordering::Relaxed);
        self.occupied_count -= total_occ;
        if total_occ > 0 {
            for pz in 0..sz {
                let d = z_occ_dec[pz].load(Ordering::Relaxed);
                if d != 0 {
                    self.z_occ_counts[pz] -= d;
                }
            }
            let evicts: [Vec<u32>; HIT_BOUNDS_SHARDS] =
                shard_evicts.map(|m| m.into_inner().unwrap_or_else(|e| e.into_inner()));
            if total_occ >= 256 {
                worker_pool::parallel_for_lanes(&mut self.hit_bounds.shards, |sh, _, shard| {
                    for &p in &evicts[sh] {
                        shard.map.remove(p);
                    }
                });
            } else {
                for (sh, shard) in self.hit_bounds.shards.iter_mut().enumerate() {
                    for &p in &evicts[sh] {
                        shard.map.remove(p);
                    }
                }
            }
        }
    }

    fn roll_axis_x(&mut self, dx: i32) {
        let count = dx.unsigned_abs() as usize;
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        let evict_start = if dx > 0 { 0 } else { sx - count };
        let px_start = wrap_add(self.ring[0], evict_start, sx);
        let first = count.min(sx - px_start);
        let second = count - first;

        let clear_deferred_lo = self.min_hits >= 2;
        if (plane & 63) == 0
            && (16..=256).contains(&sz)
            && worker_pool::worker_threads() > 1
            && worker_pool::is_uncontended()
        {
            self.evict_slices_parallel(
                clear_deferred_lo,
                |lo_s, occ_s, rf_s, sat_s, z_base, has_occ, has_rf, shards, occ_dec, rf_dec| {
                    for py in 0..sy {
                        let row = py * sx;
                        evict_slice_range(
                            lo_s,
                            occ_s,
                            rf_s,
                            sat_s,
                            row + px_start,
                            first,
                            z_base,
                            has_occ,
                            has_rf,
                            clear_deferred_lo,
                            shards,
                            occ_dec,
                            rf_dec,
                        );
                        if second > 0 {
                            evict_slice_range(
                                lo_s, occ_s, rf_s, sat_s, row, second, z_base, has_occ, has_rf,
                                clear_deferred_lo, shards, occ_dec, rf_dec,
                            );
                        }
                    }
                },
            );
            for pz in 0..sz {
                let has_ef = self.z_has_rf[pz];
                let has_kf = self.z_has_kf[pz];
                if !has_ef && !has_kf {
                    continue;
                }
                let z_base = pz * plane;
                for py in 0..sy {
                    let row = z_base + py * sx;
                    if has_ef {
                        clear_bit_range(&mut self.ever_free_bits, row + px_start, first);
                        if second > 0 {
                            clear_bit_range(&mut self.ever_free_bits, row, second);
                        }
                    }
                    if has_kf {
                        self.known_free_count -= clear_bit_range_pair(
                            &mut self.known_free_bits,
                            &mut self.drop_fresh_bits,
                            row + px_start,
                            first,
                        );
                        if second > 0 {
                            self.known_free_count -= clear_bit_range_pair(
                                &mut self.known_free_bits,
                                &mut self.drop_fresh_bits,
                                row,
                                second,
                            );
                        }
                    }
                }
            }
        } else {
            for pz in 0..sz {
                if !clear_deferred_lo
                    && self.z_occ_counts[pz] == 0
                    && !self.z_has_rf[pz]
                    && !self.z_has_kf[pz]
                {
                    continue;
                }
                let z_base = pz * plane;
                for py in 0..sy {
                    let row = z_base + py * sx;
                    self.evict_row_range(row + px_start, first, pz);
                    if second > 0 {
                        self.evict_row_range(row, second, pz);
                    }
                }
            }
        }
        self.origin_cell[0] += dx;
        self.ring[0] = ((self.ring[0] as isize + dx as isize).rem_euclid(sx as isize)) as usize;
    }

    fn roll_axis_y(&mut self, dy: i32) {
        let count = dy.unsigned_abs() as usize;
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        let ry_old = self.ring[1];
        let (evict_start, evict_end) = if dy > 0 { (0, count) } else { (sy - count, sy) };

        let clear_deferred_lo = self.min_hits >= 2;
        if (plane & 63) == 0
            && (16..=256).contains(&sz)
            && worker_pool::worker_threads() > 1
            && worker_pool::is_uncontended()
        {
            self.evict_slices_parallel(
                clear_deferred_lo,
                |lo_s, occ_s, rf_s, sat_s, z_base, has_occ, has_rf, shards, occ_dec, rf_dec| {
                    for ly in evict_start..evict_end {
                        let py = wrap_add(ry_old, ly, sy);
                        evict_slice_range(
                            lo_s,
                            occ_s,
                            rf_s,
                            sat_s,
                            py * sx,
                            sx,
                            z_base,
                            has_occ,
                            has_rf,
                            clear_deferred_lo,
                            shards,
                            occ_dec,
                            rf_dec,
                        );
                    }
                },
            );
            for pz in 0..sz {
                let has_ef = self.z_has_rf[pz];
                let has_kf = self.z_has_kf[pz];
                if !has_ef && !has_kf {
                    continue;
                }
                let z_base = pz * plane;
                for ly in evict_start..evict_end {
                    let py = wrap_add(ry_old, ly, sy);
                    if has_ef {
                        clear_bit_range(&mut self.ever_free_bits, z_base + py * sx, sx);
                    }
                    if has_kf {
                        self.known_free_count -= clear_bit_range_pair(
                            &mut self.known_free_bits,
                            &mut self.drop_fresh_bits,
                            z_base + py * sx,
                            sx,
                        );
                    }
                }
            }
        } else {
            for pz in 0..sz {
                if !clear_deferred_lo
                    && self.z_occ_counts[pz] == 0
                    && !self.z_has_rf[pz]
                    && !self.z_has_kf[pz]
                {
                    continue;
                }
                let z_base = pz * plane;
                for ly in evict_start..evict_end {
                    let py = wrap_add(ry_old, ly, sy);
                    let row = z_base + py * sx;
                    self.evict_row_range(row, sx, pz);
                }
            }
        }
        self.origin_cell[1] += dy;
        self.ring[1] = ((ry_old as isize + dy as isize).rem_euclid(sy as isize)) as usize;
    }

    fn roll_axis_z(&mut self, dz: i32) {
        let count = dz.unsigned_abs() as usize;
        let sz = self.sz;
        let plane = self.plane_xy;
        let rz_old = self.ring[2];
        let (evict_start, evict_end) = if dz > 0 { (0, count) } else { (sz - count, sz) };

        for lz in evict_start..evict_end {
            let pz = wrap_add(rz_old, lz, sz);
            if self.min_hits < 2
                && self.z_occ_counts[pz] == 0
                && !self.z_has_rf[pz]
                && !self.z_has_kf[pz]
            {
                continue;
            }
            let slice_start = pz * plane;
            self.evict_row_range(slice_start, plane, pz);
            self.z_occ_counts[pz] = 0;
            self.z_has_rf[pz] = false;
            self.z_has_kf[pz] = false;
        }
        self.origin_cell[2] += dz;
        self.ring[2] = ((rz_old as isize + dz as isize).rem_euclid(sz as isize)) as usize;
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
            worker_pool::parallel_for_lanes(&mut self.hit_bounds.shards, |sh, _, shard| {
                shard.out_hit_cells.clear();
                shard.out_ray_targets.clear();
                for lane in lanes_ro {
                    for agg in &lane.buckets[sh] {
                        let (_, first_this_scan) =
                            shard.map.upsert_bounds(agg.phys, agg.bounds, next_scan_off);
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
                            merge_point_bounds(
                                &mut self.hit_bounds.shards[prev_sh].map.bounds[prev_idx],
                                fx, fy, fz,
                            );
                            continue;
                        }
                        let (sh, idx, first_this_scan) = self
                            .hit_bounds
                            .upsert_point(phys_u32, fx, fy, fz, next_scan_off);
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
            || self.known_free_count != prev_kf;
        self.mark_render_dirty();

        self.scan_seq = next_scan;
        if geom_changed {
            self.generation = self.generation.wrapping_add(1);
        }
        self.meta()
    }

    pub fn pack_inflated(&self, out: &mut [u8]) {
        let out = &mut out[..self.bitmap_bytes];
        let mut cache = self.render_cache.lock().unwrap_or_else(|e| e.into_inner());
        self.flush_inflation_locked(&mut cache);
        if self.pack_cached {
            out.copy_from_slice(&cache.inflated_packed);
        } else {
            pack_all_rows_to_bytes(
                &cache.inflated_row_bits,
                self.sx,
                self.sy,
                self.sz,
                self.row_words,
                out,
            );
        }
    }

    pub fn pack_measured(&self, out: &mut [u8]) {
        let out = &mut out[..self.bitmap_bytes];
        let mut cache = self.render_cache.lock().unwrap_or_else(|e| e.into_inner());
        self.flush_measured_locked(&mut cache);
        if self.pack_cached {
            out.copy_from_slice(&cache.measured_packed);
        } else {
            pack_all_rows_to_bytes(
                &cache.measured_row_bits,
                self.sx,
                self.sy,
                self.sz,
                self.row_words,
                out,
            );
        }
    }

    /// Pack `measured` (`occupied_bits`) and `known_free` (`known_free_bits`) directly into
    /// per-column `u128` Z-bitmasks (`col = ly * sx + lx`, bit `lz`), bypassing intermediate
    /// Z-major byte bitmaps, per-thread scratch heap allocations, and lazy 2D inflation.
    pub fn pack_z_cols_u128(&self, meas_cols: &mut Vec<u128>, kf_cols: &mut Vec<u128>) {
        let (sx, sy, sz) = (self.sx, self.sy, self.sz);
        let plane = self.plane_xy;
        if plane == 0 || sz == 0 || sz > 128 {
            meas_cols.clear();
            kf_cols.clear();
            return;
        }
        meas_cols.resize(plane, 0);
        kf_cols.resize(plane, 0);

        let (rx, ry, rz) = (self.ring[0], self.ring[1], self.ring[2]);
        let row_words = self.row_words;
        let tail_mask = self.row_tail_mask;
        let occ_bits = &self.occupied_bits;
        let kf_bits = &self.known_free_bits;
        let z_occ = &self.z_occ_counts;
        let z_kf = &self.z_has_kf;

        let mut occ_z_list = [(0usize, 0u128); 128];
        let mut occ_z_len = 0usize;
        let mut kf_z_list = [(0usize, 0u128); 128];
        let mut kf_z_len = 0usize;
        for lz in 0..sz {
            let pz = wrap_add(rz, lz, sz);
            let z_bit = 1u128 << lz;
            if z_occ[pz] > 0 {
                occ_z_list[occ_z_len] = (pz * plane, z_bit);
                occ_z_len += 1;
            }
            if z_kf[pz] {
                kf_z_list[kf_z_len] = (pz * plane, z_bit);
                kf_z_len += 1;
            }
        }
        let occ_active = &occ_z_list[..occ_z_len];
        let kf_active = &kf_z_list[..kf_z_len];

        let mut empty_b: [u8; 0] = [];
        worker_pool::parallel_for_chunks_mut3(
            sy,
            meas_cols,
            sx,
            &mut empty_b,
            0,
            kf_cols,
            sx,
            4,
            |y_start, y_end, meas_sub, _, kf_sub| {
                meas_sub.fill(0);
                kf_sub.fill(0);
                let mut row_stack = [0u64; 16];
                let mut row_heap = if row_words > 16 {
                    vec![0u64; row_words]
                } else {
                    Vec::new()
                };
                let row_buf: &mut [u64] = if row_words <= 16 {
                    &mut row_stack[..row_words]
                } else {
                    &mut row_heap
                };

                for &(p_plane, z_bit) in occ_active {
                    for off in 0..(y_end - y_start) {
                        let py = wrap_add(ry, y_start + off, sy);
                        if unpack_phys_row_words(
                            occ_bits,
                            p_plane + py * sx,
                            sx,
                            rx,
                            row_words,
                            tail_mask,
                            row_buf,
                        ) {
                            let col_row = &mut meas_sub[off * sx..(off + 1) * sx];
                            for (wk, &word) in row_buf.iter().enumerate() {
                                let mut w = word;
                                let base = wk << 6;
                                while w != 0 {
                                    let b = w.trailing_zeros() as usize;
                                    w &= w - 1;
                                    col_row[base + b] |= z_bit;
                                }
                            }
                        }
                    }
                }

                for &(p_plane, z_bit) in kf_active {
                    for off in 0..(y_end - y_start) {
                        let py = wrap_add(ry, y_start + off, sy);
                        if unpack_phys_row_words(
                            kf_bits,
                            p_plane + py * sx,
                            sx,
                            rx,
                            row_words,
                            tail_mask,
                            row_buf,
                        ) {
                            let col_row = &mut kf_sub[off * sx..(off + 1) * sx];
                            for (wk, &word) in row_buf.iter().enumerate() {
                                let mut w = word;
                                let base = wk << 6;
                                while w != 0 {
                                    let b = w.trailing_zeros() as usize;
                                    w &= w - 1;
                                    col_row[base + b] |= z_bit;
                                }
                            }
                        }
                    }
                }
            },
        );
    }

    /// Pack true 3D ray-cleared air (`ray_free_bits`) into per-column `u128` Z-bitmasks
    /// (`col = ly * sx + lx`, bit `lz`) for mid-air speckle and overhead gap filtering
    /// without altering downward cliff evidence in `known_free_bits`.
    pub fn pack_ray_free_z_cols_u128(&self, rf_cols: &mut Vec<u128>) {
        let (sx, sy, sz) = (self.sx, self.sy, self.sz);
        let plane = self.plane_xy;
        if plane == 0 || sz == 0 || sz > 128 {
            rf_cols.clear();
            return;
        }
        rf_cols.resize(plane, 0);

        let (rx, ry, rz) = (self.ring[0], self.ring[1], self.ring[2]);
        let row_words = self.row_words;
        let tail_mask = self.row_tail_mask;
        let rf_bits = &self.ray_free_bits;
        let z_rf = &self.z_has_rf;

        let mut rf_z_list = [(0usize, 0u128); 128];
        let mut rf_z_len = 0usize;
        for lz in 0..sz {
            let pz = wrap_add(rz, lz, sz);
            if z_rf[pz] {
                rf_z_list[rf_z_len] = (pz * plane, 1u128 << lz);
                rf_z_len += 1;
            }
        }
        if rf_z_len == 0 {
            rf_cols.fill(0);
            return;
        }
        let rf_active = &rf_z_list[..rf_z_len];

        let mut empty_a: [u8; 0] = [];
        let mut empty_b: [u8; 0] = [];
        worker_pool::parallel_for_chunks_mut3(
            sy,
            rf_cols,
            sx,
            &mut empty_a,
            0,
            &mut empty_b,
            0,
            4,
            |y_start, y_end, rf_sub, _, _| {
                rf_sub.fill(0);
                let mut row_stack = [0u64; 16];
                let mut row_heap = if row_words > 16 {
                    vec![0u64; row_words]
                } else {
                    Vec::new()
                };
                let row_buf: &mut [u64] = if row_words <= 16 {
                    &mut row_stack[..row_words]
                } else {
                    &mut row_heap
                };
                for &(p_plane, z_bit) in rf_active {
                    for off in 0..(y_end - y_start) {
                        let py = wrap_add(ry, y_start + off, sy);
                        if unpack_phys_row_words(
                            rf_bits,
                            p_plane + py * sx,
                            sx,
                            rx,
                            row_words,
                            tail_mask,
                            row_buf,
                        ) {
                            let col_row = &mut rf_sub[off * sx..(off + 1) * sx];
                            for (wk, &word) in row_buf.iter().enumerate() {
                                let mut w = word;
                                let base = wk << 6;
                                while w != 0 {
                                    let b = w.trailing_zeros() as usize;
                                    w &= w - 1;
                                    col_row[base + b] |= z_bit;
                                }
                            }
                        }
                    }
                }
            },
        );
    }

    // Overwrites every byte in out[..self.bitmap_bytes] (zeroing unused tail bits when
    // total_cells % 8 != 0) so callers can pass uninitialized or recycled buffers safely.
    pub fn pack_known_free(&self, out: &mut [u8]) {
        let out = &mut out[..self.bitmap_bytes];
        let (sx, sy, sz) = (self.sx, self.sy, self.sz);
        let (rx, ry, rz) = (self.ring[0], self.ring[1], self.ring[2]);
        let plane = self.plane_xy;
        let row_words = self.row_words;
        let tail_mask = self.row_tail_mask;
        let pwp = self.plane_words_padded;
        let bits = &self.known_free_bits;
        let z_has_kf = &self.z_has_kf;

        if self.pack_cached {
            let plane_bytes = plane >> 3;
            let pack_slice = |lz: usize, rows_tmp: &mut [u64], dst: &mut [u8]| {
                let pz = wrap_add(rz, lz, sz);
                if !z_has_kf[pz] {
                    dst.fill(0);
                    return;
                }
                unpack_phys_slice_to_rows(
                    bits, pz * plane, sx, sy, rx, ry, row_words, tail_mask, rows_tmp,
                );
                pack_rows_slice_to_bytes(rows_tmp, sx, sy, row_words, dst);
            };
            if sz >= 16 && worker_pool::worker_threads() > 1 {
                worker_pool::parallel_for_chunks_mut(out, plane_bytes, 2, |lz_start, out_sub| {
                    let mut rows_tmp = vec![0u64; pwp];
                    let n_slices = out_sub.len() / plane_bytes;
                    for off in 0..n_slices {
                        let dst = &mut out_sub[off * plane_bytes..(off + 1) * plane_bytes];
                        pack_slice(lz_start + off, &mut rows_tmp, dst);
                    }
                });
            } else {
                let mut rows_tmp = vec![0u64; pwp];
                for lz in 0..sz {
                    pack_slice(
                        lz,
                        &mut rows_tmp,
                        &mut out[lz * plane_bytes..(lz + 1) * plane_bytes],
                    );
                }
            }
            return;
        }

        let mut rows_tmp = vec![0u64; pwp];
        let (mut acc, mut acc_bits, mut out_byte) = (0u64, 0u32, 0usize);
        for lz in 0..sz {
            let pz = wrap_add(rz, lz, sz);
            if !z_has_kf[pz] {
                rows_tmp.fill(0);
            } else {
                unpack_phys_slice_to_rows(
                    bits, pz * plane, sx, sy, rx, ry, row_words, tail_mask, &mut rows_tmp,
                );
            }
            push_rows_to_stream(
                &rows_tmp, sx, sy, row_words, &mut acc, &mut acc_bits, out, &mut out_byte,
            );
        }
        finish_rows_stream(acc, out, out_byte);
    }

    /// Overlay extra 3D points (e.g. near-field depth supplement) onto freshly packed
    /// `inflated_out` and `measured_out` bitmaps without mutating internal log-odds or
    /// known-free state. Uses the exact same XY `spans` and `[dz_min, dz_max]` inflation
    /// geometry as `flush_inflation_locked`. Returns newly marked measured cell count.
    pub fn overlay_points(
        &self,
        points_xyz: &[[f64; 3]],
        inflated_out: &mut [u8],
        measured_out: &mut [u8],
    ) -> usize {
        if !self.initialized
            || points_xyz.is_empty()
            || inflated_out.len() < self.bitmap_bytes
            || measured_out.len() < self.bitmap_bytes
        {
            return 0;
        }
        // Batched dirty-slice SWAR 2D dilation for 4-bit-aligned rows (`sx % 4 == 0`, `(sx*sy) % 8 == 0`):
        // dilates each unique Z-slice once via 64-bit word shifts and ORs non-zero words into `inflated_out`.
        if points_xyz.len() >= 8
            && (self.sx & 3) == 0
            && (self.plane_xy & 7) == 0
            && self.row_words <= 4
            && self.dilate_slots <= 16
        {
            let mut pts: Vec<(u16, u16, u16)> = Vec::with_capacity(points_xyz.len());
            let mut added = 0usize;
            for p in points_xyz {
                if !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
                    continue;
                }
                let Some((lx, ly, lz)) = self.world_to_logical(p[0], p[1], p[2]) else {
                    continue;
                };
                let lin = (lz * self.sy + ly) * self.sx + lx;
                let byte = lin >> 3;
                let mask = 1u8 << (lin & 7);
                if (measured_out[byte] & mask) == 0 {
                    measured_out[byte] |= mask;
                    added += 1;
                }
                pts.push((lz as u16, ly as u16, lx as u16));
            }
            if pts.is_empty() {
                return added;
            }
            pts.sort_unstable_by_key(|p| p.0);

            let rw = self.row_words;
            let sx = self.sx;
            let sy = self.sy;
            let plane_bytes = self.plane_xy >> 3;
            let full_w = sx >> 6;
            let tail_bits = sx & 63;
            let rem_b_even = (tail_bits + 7) >> 3;
            let rem_b_odd = (tail_bits + 4 + 7) >> 3;
            let row_aligned_8 = (sx & 7) == 0;
            let tail_mask = self.row_tail_mask;
            let max_dy = self
                .span_slots
                .iter()
                .map(|&(dy, _)| dy.unsigned_abs() as usize)
                .max()
                .unwrap_or(0);
            let mut src_plane = vec![0u64; sy * rw];
            let mut dst_plane = vec![0u64; sy * rw];

            let mut idx = 0usize;
            while idx < pts.len() {
                let lz = pts[idx].0 as usize;
                let mut ly_min = sy;
                let mut ly_max = 0usize;
                while idx < pts.len() && pts[idx].0 as usize == lz {
                    let ly = pts[idx].1 as usize;
                    let lx = pts[idx].2 as usize;
                    src_plane[ly * rw + (lx >> 6)] |= 1u64 << (lx & 63);
                    if ly < ly_min {
                        ly_min = ly;
                    }
                    if ly > ly_max {
                        ly_max = ly;
                    }
                    idx += 1;
                }

                let z0 = (lz as i32 + self.dz_min).max(0);
                let z1 = (lz as i32 + self.dz_max).min(self.sz as i32 - 1);
                if z0 <= z1 {
                    let y_lo = ly_min.saturating_sub(max_dy);
                    let y_hi = (ly_max + max_dy).min(sy - 1);
                    dst_plane[y_lo * rw..(y_hi + 1) * rw].fill(0);
                    match rw {
                        1 => dilate_rows_fixed::<1>(
                            &src_plane, &mut dst_plane, sy, ly_min, ly_max, tail_mask,
                            &self.dilate_plan, &self.span_slots,
                        ),
                        2 => dilate_rows_fixed::<2>(
                            &src_plane, &mut dst_plane, sy, ly_min, ly_max, tail_mask,
                            &self.dilate_plan, &self.span_slots,
                        ),
                        3 => dilate_rows_fixed::<3>(
                            &src_plane, &mut dst_plane, sy, ly_min, ly_max, tail_mask,
                            &self.dilate_plan, &self.span_slots,
                        ),
                        4 => dilate_rows_fixed::<4>(
                            &src_plane, &mut dst_plane, sy, ly_min, ly_max, tail_mask,
                            &self.dilate_plan, &self.span_slots,
                        ),
                        _ => unreachable!(),
                    }

                    for nz in z0 as usize..=z1 as usize {
                        let slice_off = nz * plane_bytes;
                        for ly in y_lo..=y_hi {
                            let r = ly * rw;
                            let bit_off = ly * sx;
                            let o = slice_off + (bit_off >> 3);
                            if row_aligned_8 || (bit_off & 7) == 0 {
                                for k in 0..full_w {
                                    let w = dst_plane[r + k];
                                    if w != 0 {
                                        let dst_b = &mut inflated_out[o + k * 8..o + k * 8 + 8];
                                        let cur = u64::from_le_bytes(dst_b.try_into().unwrap());
                                        dst_b.copy_from_slice(&(cur | w).to_le_bytes());
                                    }
                                }
                                if rem_b_even > 0 {
                                    let w = dst_plane[r + full_w];
                                    if w != 0 {
                                        let wb = w.to_le_bytes();
                                        let dst_tail =
                                            &mut inflated_out[o + full_w * 8..o + full_w * 8 + rem_b_even];
                                        for bi in 0..rem_b_even {
                                            dst_tail[bi] |= wb[bi];
                                        }
                                    }
                                }
                            } else {
                                // Half-byte aligned row (`bit_off & 7 == 4`, e.g. odd rows of sx=220):
                                // shift left by 4 bits so low nibble of byte 0 stays untouched.
                                let mut carry = 0u64;
                                for k in 0..full_w {
                                    let w = dst_plane[r + k];
                                    let shifted = carry | (w << 4);
                                    carry = w >> 60;
                                    if shifted != 0 {
                                        let dst_b = &mut inflated_out[o + k * 8..o + k * 8 + 8];
                                        let cur = u64::from_le_bytes(dst_b.try_into().unwrap());
                                        dst_b.copy_from_slice(&(cur | shifted).to_le_bytes());
                                    }
                                }
                                let tail_w = if tail_bits > 0 { dst_plane[r + full_w] } else { 0 };
                                let shifted_tail = carry | (tail_w << 4);
                                if shifted_tail != 0 {
                                    let wb = shifted_tail.to_le_bytes();
                                    let dst_tail =
                                        &mut inflated_out[o + full_w * 8..o + full_w * 8 + rem_b_odd];
                                    for bi in 0..rem_b_odd {
                                        dst_tail[bi] |= wb[bi];
                                    }
                                }
                            }
                        }
                    }
                }
                src_plane[ly_min * rw..(ly_max + 1) * rw].fill(0);
            }
            return added;
        }
        let mut added = 0usize;
        for p in points_xyz {
            if !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
                continue;
            }
            let Some((lx, ly, lz)) = self.world_to_logical(p[0], p[1], p[2]) else {
                continue;
            };
            let lin = (lz * self.sy + ly) * self.sx + lx;
            let byte = lin >> 3;
            let mask = 1u8 << (lin & 7);
            if (measured_out[byte] & mask) == 0 {
                measured_out[byte] |= mask;
                added += 1;
            }
            let z0 = (lz as i32 + self.dz_min).max(0);
            let z1 = (lz as i32 + self.dz_max).min(self.sz as i32 - 1);
            if z0 > z1 {
                continue;
            }
            for span in &self.spans {
                let ny = ly as i32 + span.dy;
                if ny < 0 || ny >= self.sy as i32 {
                    continue;
                }
                let x0 = (lx as i32 + span.x_min).max(0);
                let x1 = (lx as i32 + span.x_max).min(self.sx as i32 - 1);
                if x0 > x1 {
                    continue;
                }
                let row_len = (x1 - x0 + 1) as usize;
                let ny_u = ny as usize;
                let x0_u = x0 as usize;
                for nz in z0 as usize..=z1 as usize {
                    let start = (nz * self.sy + ny_u) * self.sx + x0_u;
                    set_byte_bit_range(inflated_out, start, row_len);
                }
            }
        }
        added
    }

    /// Build a `NavTerrain` spatial index directly from retained per-cell hit
    /// bounds without copying through C++ intermediate buffers.
    pub fn build_terrain(&self) -> Option<NavTerrain> {
        self.build_terrain_with_overlays(&[], &[])
    }

    /// Build a `NavTerrain` spatial index combining per-cell LiDAR hit bounds with
    /// conservative full-voxel boxes for any virtual overlay points (depth/glass) so
    /// distant LiDAR hits sharing a cell never weaken virtual obstacles while all other
    /// cells retain sub-voxel precision.
    pub fn build_terrain_with_overlays(
        &self,
        depth_points: &[[f64; 3]],
        glass_points: &[[f64; 3]],
    ) -> Option<NavTerrain> {
        if self.hit_bounds.is_empty() && depth_points.is_empty() && glass_points.is_empty() {
            return None;
        }
        let mut samples = Vec::with_capacity(
            self.hit_bounds.len() + depth_points.len() + glass_points.len(),
        );
        for shard in &self.hit_bounds.shards {
            for (&mv, b) in shard.map.meta.iter().zip(shard.map.bounds.iter()) {
                if !test_bit(&self.occupied_bits, hit_meta_phys(mv) as usize) {
                    continue;
                }
                let min_x = b[0] as f64;
                let min_y = b[1] as f64;
                let min_z = b[2] as f64;
                let max_x = b[3] as f64;
                let max_y = b[4] as f64;
                let max_z = b[5] as f64;
                if !min_x.is_finite()
                    || !min_y.is_finite()
                    || !min_z.is_finite()
                    || !max_x.is_finite()
                    || !max_y.is_finite()
                    || !max_z.is_finite()
                    || max_x < min_x
                    || max_y < min_y
                    || max_z < min_z
                {
                    continue;
                }
                samples.push(LtNavAabb {
                    center: LtNavVec3 {
                        x: (min_x + max_x) * 0.5,
                        y: (min_y + max_y) * 0.5,
                        z: (min_z + max_z) * 0.5,
                    },
                    half_size: LtNavVec3 {
                        x: (max_x - min_x) * 0.5,
                        y: (max_y - min_y) * 0.5,
                        z: (max_z - min_z) * 0.5,
                    },
                });
            }
        }
        if self.initialized && (!depth_points.is_empty() || !glass_points.is_empty()) {
            let res = self.cfg.resolution_m;
            let half = 0.5 * res;
            for pts in [depth_points, glass_points] {
                for p in pts {
                    if !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
                        continue;
                    }
                    let Some((lx, ly, lz)) = self.world_to_logical(p[0], p[1], p[2]) else {
                        continue;
                    };
                    samples.push(LtNavAabb {
                        center: LtNavVec3 {
                            x: ((self.origin_cell[0] + lx as i32) as f64 + 0.5) * res,
                            y: ((self.origin_cell[1] + ly as i32) as f64 + 0.5) * res,
                            z: ((self.origin_cell[2] + lz as i32) as f64 + 0.5) * res,
                        },
                        half_size: LtNavVec3 { x: half, y: half, z: half },
                    });
                }
            }
        }
        if samples.is_empty() {
            return None;
        }
        NavTerrain::from_owned_hit_bounds(samples, self.cfg.resolution_m)
    }

    /// Clear stale above-ground speckle ghosts (e.g. dynamic actor wakes missed by
    /// sparse non-repetitive LiDAR rays) that have gone unhit for `min_age_scans`
    /// while sitting directly adjacent to at least two orthogonal known-free rays.
    /// Real obstacles in unseen blind spots have no adjacent known-free rays and remain.
    pub fn prune_ray_adjacent_ghosts(
        &mut self,
        min_age_scans: u64,
        min_z_world: f64,
        max_range_m: f64,
        sensor_origin: [f64; 3],
    ) -> usize {
        if !self.initialized
            || min_age_scans == 0
            || !min_z_world.is_finite()
            || !max_range_m.is_finite()
            || max_range_m <= 0.0
            || !sensor_origin.iter().all(|v| v.is_finite())
        {
            return 0;
        }
        let res = self.cfg.resolution_m;
        let max_r_sq = max_range_m * max_range_m;
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let z_wrap = (sz - 1) * plane;
        let y_wrap = plane - sx;
        let x_wrap = sx - 1;
        let min_above_cells = ((0.14 / res).ceil() as usize).max(1);
        let below_search_cells = ((1.50 / res).ceil() as usize).max(min_above_cells);
        let mut to_clear: Vec<(usize, usize, usize, usize)> = Vec::new();

        for shard in &self.hit_bounds.shards {
            for &mv in &shard.map.meta {
                let m = hit_meta_free_mask(mv);
                let last_scan = self.scan_epoch_base + (hit_meta_scan_off(mv) as u64);
                if m.count_ones() < 2 || self.scan_seq.saturating_sub(last_scan) < min_age_scans {
                    continue;
                }
                let p = hit_meta_phys(mv) as usize;
                if !test_bit(&self.occupied_bits, p) {
                    continue;
                }
                let (px, py, pz) = self.phys_to_coords(p);
                let lx = unwrap_sub(px, rx, sx);
                let ly = unwrap_sub(py, ry, sy);
                let lz = unwrap_sub(pz, rz, sz);
                let cx = ((self.origin_cell[0] + lx as i32) as f64 + 0.5) * res;
                let cy = ((self.origin_cell[1] + ly as i32) as f64 + 0.5) * res;
                let dx = cx - sensor_origin[0];
                let dy = cy - sensor_origin[1];
                if dx * dx + dy * dy > max_r_sq {
                    continue;
                }
                let p_z_dn = if pz == 0 { p + z_wrap } else { p - plane };
                let p_z_up = if pz + 1 == sz { p - z_wrap } else { p + plane };
                let dn_is_occ = lz > 0 && test_bit(&self.occupied_bits, p_z_dn);
                let up_is_occ = lz + 1 < sz && test_bit(&self.occupied_bits, p_z_up);
                let dn_is_free = lz > 0 && test_bit(&self.ray_free_bits, p_z_dn);
                // Use local column surface elevation instead of a single flat `ground_z` guard:
                // downhill ghosts floating above a lower surface still prune, while flat ground
                // below `min_z_world` with no lower surface or free air underneath stays protected.
                let cz = ((self.origin_cell[2] + lz as i32) as f64 + 0.5) * res;
                if cz < min_z_world && !dn_is_free {
                    let mut has_lower_surface = false;
                    if lz >= min_above_cells {
                        let z_lo = lz.saturating_sub(below_search_cells);
                        let z_hi = lz - min_above_cells;
                        let col_xy = py * sx + px;
                        for nz in (z_lo..=z_hi).rev() {
                            let npz = wrap_add(rz, nz, sz);
                            if self.z_occ_counts[npz] > 0
                                && test_bit(&self.occupied_bits, npz * plane + col_xy)
                            {
                                has_lower_surface = true;
                                break;
                            }
                        }
                    }
                    if !has_lower_surface {
                        continue;
                    }
                }
                // Protect real ascending/level/descending stair treads, ramps, and landings via
                // horizontal surface continuity so upper stair treads are never pruned as ghosts.
                let mut horiz_surf_nb = 0u8;
                let mut coplanar_nb = 0u8;
                let nx0 = lx.saturating_sub(1);
                let nx1 = (lx + 1).min(sx - 1);
                let ny0 = ly.saturating_sub(1);
                let ny1 = (ly + 1).min(sy - 1);
                let nz0 = lz.saturating_sub(1);
                let nz1 = (lz + 1).min(sz - 1);
                for ny in ny0..=ny1 {
                    let npy = wrap_add(ry, ny, sy) * sx;
                    for nx in nx0..=nx1 {
                        if nx == lx && ny == ly {
                            continue;
                        }
                        let col_nb = npy + wrap_add(rx, nx, sx);
                        if test_bit(&self.occupied_bits, pz * plane + col_nb) {
                            coplanar_nb += 1;
                            horiz_surf_nb += 1;
                            continue;
                        }
                        for nz in nz0..=nz1 {
                            if nz == lz {
                                continue;
                            }
                            let npz = wrap_add(rz, nz, sz);
                            if test_bit(&self.occupied_bits, npz * plane + col_nb) {
                                horiz_surf_nb += 1;
                                break;
                            }
                        }
                    }
                }
                if (horiz_surf_nb >= 2 && !dn_is_free) || (coplanar_nb >= 3 && !up_is_occ) {
                    continue;
                }
                // Protect real thin vertical poles / table legs / doorway jambs with >=2-hit
                // occupancy evidence (> L_HIT) and vertical support; do not let flat floor
                // directly underneath (`dn_is_occ` with >=2 coplanar floor neighbors and no
                // `up_is_occ`) freeze a 1-voxel floor-skirt noise pimple surrounded by free rays.
                if self.log_odds[p] > L_HIT {
                    if up_is_occ {
                        continue;
                    }
                    if dn_is_occ {
                        let pz_dn = if pz == 0 { sz - 1 } else { pz - 1 };
                        let mut dn_floor_nb = 0u8;
                        for ny in ny0..=ny1 {
                            let npy = wrap_add(ry, ny, sy) * sx;
                            for nx in nx0..=nx1 {
                                if nx == lx && ny == ly {
                                    continue;
                                }
                                if test_bit(
                                    &self.occupied_bits,
                                    pz_dn * plane + npy + wrap_add(rx, nx, sx),
                                ) {
                                    dn_floor_nb += 1;
                                }
                            }
                        }
                        if dn_floor_nb < 2 {
                            continue;
                        }
                    }
                }
                let mut free_neighbors = 0u8;
                let mut check_nb = |bit: u8, cond: bool, np: usize| {
                    if (m & bit) != 0
                        && cond
                        && test_bit(&self.ray_free_bits, np)
                        && !test_bit(&self.occupied_bits, np)
                    {
                        free_neighbors += 1;
                    }
                };
                check_nb(1, lx > 0, if px == 0 { p + x_wrap } else { p - 1 });
                check_nb(2, lx + 1 < sx, if px + 1 == sx { p - x_wrap } else { p + 1 });
                check_nb(4, ly > 0, if py == 0 { p + y_wrap } else { p - sx });
                check_nb(8, ly + 1 < sy, if py + 1 == sy { p - y_wrap } else { p + sx });
                check_nb(16, lz > 0, p_z_dn);
                check_nb(32, lz + 1 < sz, p_z_up);
                if free_neighbors >= 2 {
                    to_clear.push((lx, ly, lz, p));
                }
            }
        }

        if to_clear.is_empty() {
            return 0;
        }
        for &(_lx, _ly, lz, p) in &to_clear {
            if test_bit(&self.occupied_bits, p) {
                clear_bit(&mut self.occupied_bits, p);
                self.occupied_count -= 1;
                let pz = wrap_add(self.ring[2], lz, self.sz);
                self.z_occ_counts[pz] -= 1;
                self.hit_bounds.remove(p as u32);
                set_bit(&mut self.occ_z_dirty, lz);
            }
            // Return pruned cells to unknown instead of known-free so pruning cannot cascade.
            self.log_odds[p] = 0;
        }
        self.mark_render_dirty();
        self.generation = self.generation.wrapping_add(1);
        to_clear.len()
    }

    /// Refresh the per-scan spherical min-range depth buffer used by `prune_fov_open_sky_ghosts`.
    /// Call with the unfiltered raw scan when dynamic points were stripped before `update()` so
    /// moving actors still register as foreground occluders protecting static walls behind them.
    pub fn record_fov_scan(&mut self, sensor_origin: [f64; 3], points_xyzh: &[f32]) {
        self.fov_min_range.fill(f32::INFINITY);
        self.fov_az_hits = 0;
        if !sensor_origin.iter().all(|v| v.is_finite()) {
            return;
        }
        let ox = sensor_origin[0];
        let oy = sensor_origin[1];
        let oz = sensor_origin[2];
        let min_r = self.cfg.min_range_m.max(0.15);
        let min_r_sq = min_r * min_r;
        let inv_az = 1.0 / FOV_AZ_STEP_RAD;
        let inv_el = 1.0 / FOV_EL_STEP_RAD;
        for chunk in points_xyzh.chunks_exact(4) {
            let dx = chunk[0] as f64 - ox;
            let dy = chunk[1] as f64 - oy;
            let dz = chunk[2] as f64 - oz;
            let r_xy_sq = dx * dx + dy * dy;
            let dist_sq = r_xy_sq + dz * dz;
            if !dist_sq.is_finite() || dist_sq < min_r_sq || r_xy_sq < 0.0225 {
                continue;
            }
            let r_xy = r_xy_sq.sqrt();
            let dist = dist_sq.sqrt() as f32;
            let az = dy.atan2(dx) + std::f64::consts::PI;
            let az_bin = ((az * inv_az).floor() as isize).rem_euclid(FOV_AZ_BINS as isize) as usize;
            self.fov_az_hits |= 1u128 << az_bin;
            let el = dz.atan2(r_xy);
            let el_f = (el - FOV_EL_MIN_RAD) * inv_el;
            if el_f >= 0.0 && el_f < FOV_EL_BINS as f64 {
                let idx = (el_f as usize) * FOV_AZ_BINS + az_bin;
                if dist < self.fov_min_range[idx] {
                    self.fov_min_range[idx] = dist;
                }
            }
        }
    }

    /// Decay unrefreshed above-ground voxels staring into confirmed-empty open sky within the
    /// sensor's active angular FoV (STVL/M-detector depth-map occlusion guard).
    /// - Protects unseen/blind azimuth sectors (`fov_az_hits == 0` in 3-bin band).
    /// - Protects walls/poles/occluded objects whenever any 3x3 angular neighbor has a return
    ///   at or closer than `dist + 0.35 m`.
    /// - Protects floor and continuous stair treads/ramps.
    /// - Decays toward Unknown (`0`), never fabricating `ray_free` evidence on open sky.
    pub fn prune_fov_open_sky_ghosts(
        &mut self,
        min_age_scans: u64,
        min_z_world: f64,
        max_range_m: f64,
        sensor_origin: [f64; 3],
    ) -> usize {
        if !self.initialized
            || self.fov_az_hits == 0
            || min_age_scans == 0
            || !min_z_world.is_finite()
            || !max_range_m.is_finite()
            || max_range_m <= 0.0
            || !sensor_origin.iter().all(|v| v.is_finite())
        {
            return 0;
        }
        let res = self.cfg.resolution_m;
        let max_r_sq = max_range_m * max_range_m;
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let z_wrap = (sz - 1) * plane;
        let min_above_cells = ((0.16 / res).ceil() as usize).max(1);
        let below_search_cells = ((1.50 / res).ceil() as usize).max(min_above_cells);
        let inv_az = 1.0 / FOV_AZ_STEP_RAD;
        let inv_el = 1.0 / FOV_EL_STEP_RAD;
        let ever_free_min_age = min_age_scans.min(8);
        let mut to_decay: Vec<(usize, usize)> = Vec::new();

        for shard in &self.hit_bounds.shards {
            for &mv in &shard.map.meta {
                let p = hit_meta_phys(mv) as usize;
                if !test_bit(&self.occupied_bits, p) {
                    continue;
                }
                let last_scan = self.scan_epoch_base + (hit_meta_scan_off(mv) as u64);
                let age = self.scan_seq.saturating_sub(last_scan);
                let req_age = if test_bit(&self.ever_free_bits, p) {
                    ever_free_min_age
                } else {
                    min_age_scans
                };
                if age < req_age {
                    continue;
                }
                let (px, py, pz) = self.phys_to_coords(p);
                let lx = unwrap_sub(px, rx, sx);
                let ly = unwrap_sub(py, ry, sy);
                let lz = unwrap_sub(pz, rz, sz);
                let cx = ((self.origin_cell[0] + lx as i32) as f64 + 0.5) * res;
                let cy = ((self.origin_cell[1] + ly as i32) as f64 + 0.5) * res;
                let cz = ((self.origin_cell[2] + lz as i32) as f64 + 0.5) * res;
                let dx = cx - sensor_origin[0];
                let dy = cy - sensor_origin[1];
                let dz = cz - sensor_origin[2];
                let r_xy_sq = dx * dx + dy * dy;
                let dist_sq = r_xy_sq + dz * dz;
                if dist_sq < 0.25 || dist_sq > max_r_sq || r_xy_sq < 0.09 {
                    continue;
                }
                let r_xy = r_xy_sq.sqrt();
                let el = dz.atan2(r_xy);
                let el_f = (el - FOV_EL_MIN_RAD) * inv_el;
                // Strictly interior elevation bins [1, FOV_EL_BINS - 2] ensure a complete 3x3
                // angular neighborhood and never clip at lower/upper sensor FoV limits.
                if !(el_f >= 1.0 && el_f < (FOV_EL_BINS - 1) as f64) {
                    continue;
                }
                let el_bin = el_f as usize;
                let az = dy.atan2(dx) + std::f64::consts::PI;
                let az_bin =
                    ((az * inv_az).floor() as isize).rem_euclid(FOV_AZ_BINS as isize) as usize;
                let az_prev = if az_bin == 0 { FOV_AZ_BINS - 1 } else { az_bin - 1 };
                let az_next = if az_bin + 1 == FOV_AZ_BINS { 0 } else { az_bin + 1 };
                let az_mask = (1u128 << az_prev) | (1u128 << az_bin) | (1u128 << az_next);
                if (self.fov_az_hits & az_mask) == 0 {
                    continue;
                }
                let clear_thresh = dist_sq.sqrt() as f32 + FOV_CLEAR_MARGIN_M;
                let mut occluded_or_present = false;
                'ang: for eb in (el_bin - 1)..=(el_bin + 1) {
                    let row_off = eb * FOV_AZ_BINS;
                    for ab in [az_prev, az_bin, az_next] {
                        if self.fov_min_range[row_off + ab] <= clear_thresh {
                            occluded_or_present = true;
                            break 'ang;
                        }
                    }
                }
                if occluded_or_present {
                    continue;
                }

                let p_z_dn = if pz == 0 { p + z_wrap } else { p - plane };
                let p_z_up = if pz + 1 == sz { p - z_wrap } else { p + plane };
                let up_is_occ = lz + 1 < sz && test_bit(&self.occupied_bits, p_z_up);
                let dn_is_occ = lz > 0 && test_bit(&self.occupied_bits, p_z_dn);
                let dn_is_free = lz > 0 && test_bit(&self.ray_free_bits, p_z_dn);
                if cz < min_z_world && !dn_is_free {
                    let mut has_lower_surface = false;
                    if lz >= min_above_cells {
                        let z_lo = lz.saturating_sub(below_search_cells);
                        let z_hi = lz - min_above_cells;
                        let col_xy = py * sx + px;
                        for nz in (z_lo..=z_hi).rev() {
                            let npz = wrap_add(rz, nz, sz);
                            if self.z_occ_counts[npz] > 0
                                && test_bit(&self.occupied_bits, npz * plane + col_xy)
                            {
                                has_lower_surface = true;
                                break;
                            }
                        }
                    }
                    if !has_lower_surface {
                        continue;
                    }
                }
                // Preserve flat floors, landings, and wide stair treads (coplanar horizontal
                // slabs with nothing stacked above), while allowing multi-voxel vertical
                // pedestrian/vehicle torsos in open sky to dissolve back to Unknown.
                let mut coplanar_nb = 0u8;
                let nx0 = lx.saturating_sub(1);
                let nx1 = (lx + 1).min(sx - 1);
                let ny0 = ly.saturating_sub(1);
                let ny1 = (ly + 1).min(sy - 1);
                for ny in ny0..=ny1 {
                    let npy = wrap_add(ry, ny, sy) * sx;
                    for nx in nx0..=nx1 {
                        if nx == lx && ny == ly {
                            continue;
                        }
                        let col_nb = npy + wrap_add(rx, nx, sx);
                        if test_bit(&self.occupied_bits, pz * plane + col_nb) {
                            coplanar_nb += 1;
                        }
                    }
                }
                // Preserve thin horizontal slabs (floors, landings, open stair treads:
                // coplanar >= 3 with nothing stacked above or directly below), while allowing
                // full multi-voxel vertical pedestrian/vehicle bodies in open sky to dissolve.
                if coplanar_nb >= 3 && !up_is_occ && !dn_is_occ {
                    continue;
                }
                to_decay.push((lz, p));
            }
        }

        if to_decay.is_empty() {
            return 0;
        }
        let mut cleared = 0usize;
        for &(lz, p) in &to_decay {
            let next = self.log_odds[p].saturating_add(L_MISS).max(0);
            self.log_odds[p] = next;
            if next < L_OCC_EXIT && test_bit(&self.occupied_bits, p) {
                clear_bit(&mut self.occupied_bits, p);
                self.occupied_count -= 1;
                let pz = wrap_add(self.ring[2], lz, self.sz);
                self.z_occ_counts[pz] -= 1;
                self.hit_bounds.remove(p as u32);
                set_bit(&mut self.occ_z_dirty, lz);
                cleared += 1;
            }
        }
        if cleared > 0 {
            self.mark_render_dirty();
            self.generation = self.generation.wrapping_add(1);
        }
        cleared
    }

    pub fn is_ever_free_at(&self, x: f64, y: f64, z: f64) -> bool {
        self.world_to_logical(x, y, z)
            .is_some_and(|(lx, ly, lz)| test_bit(&self.ever_free_bits, self.phys_index(lx, ly, lz)))
    }

    /// Extract coarse columns confirmed free of live obstacles across the body band
    /// by live LiDAR rays, for in-memory static-map ghost clearing (`mls_core`).
    /// Returns `[wx, wy, floor_z_or_nan, clear_min_z, clear_max_z]`.
    pub fn extract_observed_clear_columns(
        &self,
        col_res_m: f64,
        sensor_origin: [f64; 3],
        max_range_m: f64,
        ground_z: f64,
        body_height_m: f64,
    ) -> Vec<[f64; 5]> {
        if !self.initialized
            || !col_res_m.is_finite()
            || col_res_m <= 0.0
            || !max_range_m.is_finite()
            || max_range_m <= 0.0
            || !ground_z.is_finite()
            || !body_height_m.is_finite()
            || body_height_m <= 0.0
            || !sensor_origin.iter().all(|v| v.is_finite())
        {
            return Vec::new();
        }
        let res = self.cfg.resolution_m;
        let clear_min_z = ground_z + 0.22;
        let clear_max_z = ground_z + body_height_m + 0.25;
        let floor_min_z = ground_z - 0.16;
        let floor_max_z = ground_z + 0.12;

        let z_clear_lo = ((clear_min_z / res).floor() as i32 - self.origin_cell[2]).max(0);
        let z_clear_hi =
            ((clear_max_z / res).floor() as i32 - self.origin_cell[2]).min(self.sz as i32 - 1);
        if z_clear_lo > z_clear_hi {
            return Vec::new();
        }
        let z_floor_lo = ((floor_min_z / res).floor() as i32 - self.origin_cell[2]).max(0);
        let z_floor_hi =
            ((floor_max_z / res).floor() as i32 - self.origin_cell[2]).min(self.sz as i32 - 1);

        let min_wx = (sensor_origin[0] - max_range_m).max(self.origin_cell[0] as f64 * res);
        let max_wx =
            (sensor_origin[0] + max_range_m).min((self.origin_cell[0] + self.sx as i32) as f64 * res);
        let min_wy = (sensor_origin[1] - max_range_m).max(self.origin_cell[1] as f64 * res);
        let max_wy =
            (sensor_origin[1] + max_range_m).min((self.origin_cell[1] + self.sy as i32) as f64 * res);

        let gx0 = (min_wx / col_res_m).floor() as i32;
        let gx1 = (max_wx / col_res_m).floor() as i32;
        let gy0 = (min_wy / col_res_m).floor() as i32;
        let gy1 = (max_wy / col_res_m).floor() as i32;
        if gx0 > gx1 || gy0 > gy1 {
            return Vec::new();
        }
        let max_r_sq = max_range_m * max_range_m;

        #[inline(always)]
        fn bit_span_mask(bo: usize, take: usize) -> u64 {
            if take == 64 {
                u64::MAX
            } else {
                ((1u64 << take) - 1) << bo
            }
        }

        #[cold]
        fn span_any_set_multi(bits: &[u64], mut s: usize, mut rem: usize) -> bool {
            while rem > 0 {
                let bo = s & 63;
                let take = (64 - bo).min(rem);
                if (bits[s >> 6] & bit_span_mask(bo, take)) != 0 {
                    return true;
                }
                s += take;
                rem -= take;
            }
            false
        }

        #[inline(always)]
        fn span_any_set(bits: &[u64], start: usize, len: usize) -> bool {
            let bo = start & 63;
            if bo + len <= 64 {
                return (bits[start >> 6] & bit_span_mask(bo, len)) != 0;
            }
            span_any_set_multi(bits, start, len)
        }

        #[cold]
        fn span_count_ones_multi(bits: &[u64], mut s: usize, mut rem: usize) -> usize {
            let mut acc = 0usize;
            while rem > 0 {
                let bo = s & 63;
                let take = (64 - bo).min(rem);
                acc += (bits[s >> 6] & bit_span_mask(bo, take)).count_ones() as usize;
                s += take;
                rem -= take;
            }
            acc
        }

        #[inline(always)]
        fn span_count_ones(bits: &[u64], start: usize, len: usize) -> usize {
            let bo = start & 63;
            if bo + len <= 64 {
                return (bits[start >> 6] & bit_span_mask(bo, len)).count_ones() as usize;
            }
            span_count_ones_multi(bits, start, len)
        }

        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let n_gx = (gx1 - gx0 + 1) as usize;
        let n_gy = (gy1 - gy0 + 1) as usize;

        #[derive(Clone, Copy)]
        struct XSpan {
            wx: f64,
            px_start: usize,
            x_first: usize,
            x_second: usize,
        }
        #[inline(always)]
        fn xspan_any(bits: &[u64], py_row: usize, xs: XSpan) -> bool {
            span_any_set(bits, py_row + xs.px_start, xs.x_first)
                || (xs.x_second > 0 && span_any_set(bits, py_row, xs.x_second))
        }
        #[inline(always)]
        fn xspan_count(bits: &[u64], py_row: usize, xs: XSpan) -> usize {
            let mut c = span_count_ones(bits, py_row + xs.px_start, xs.x_first);
            if xs.x_second > 0 {
                c += span_count_ones(bits, py_row, xs.x_second);
            }
            c
        }

        let mut x_spans = Vec::with_capacity(n_gx);
        for gx in gx0..=gx1 {
            let wx = (gx as f64 + 0.5) * col_res_m;
            let mut lx0 =
                (((gx as f64 * col_res_m) / res).floor() as i32 - self.origin_cell[0]).max(0);
            let mut lx1 = ((((gx + 1) as f64 * col_res_m) / res).floor() as i32
                - 1
                - self.origin_cell[0])
                .min(sx as i32 - 1);
            if lx0 > lx1 {
                let lc = (wx / res).floor() as i32 - self.origin_cell[0];
                if (0..sx as i32).contains(&lc) {
                    lx0 = lc;
                    lx1 = lc;
                }
            }
            if lx0 > lx1 {
                x_spans.push(XSpan { wx, px_start: 0, x_first: 0, x_second: 0 });
            } else {
                let nx = (lx1 - lx0 + 1) as usize;
                let px_start = wrap_add(rx, lx0 as usize, sx);
                let x_first = nx.min(sx - px_start);
                x_spans.push(XSpan { wx, px_start, x_first, x_second: nx - x_first });
            }
        }

        #[derive(Clone, Copy)]
        struct YRow {
            wy: f64,
            py_start: usize,
            y_first: usize,
            y_second: usize,
            ix_lo: usize,
            ix_hi: usize,
        }
        #[inline(always)]
        fn for_each_yrow(yr: YRow, pz_base: usize, sx: usize, mut f: impl FnMut(usize)) {
            let mut py_row = pz_base + yr.py_start * sx;
            for _ in 0..yr.y_first {
                f(py_row);
                py_row += sx;
            }
            if yr.y_second > 0 {
                py_row = pz_base;
                for _ in 0..yr.y_second {
                    f(py_row);
                    py_row += sx;
                }
            }
        }

        const BLOCKED_OR_SKIP: u8 = u8::MAX;
        const MAX_MIN_FREE: u8 = 12;
        let mut free_hits = vec![BLOCKED_OR_SKIP; n_gx * n_gy];
        let mut free_z_mask = vec![0u64; n_gx * n_gy];
        let mut y_rows = Vec::with_capacity(n_gy);
        for (iy, gy) in (gy0..=gy1).enumerate() {
            let wy = (gy as f64 + 0.5) * col_res_m;
            let dy = wy - sensor_origin[1];
            let dy2 = dy * dy;
            let mut ly0 =
                (((gy as f64 * col_res_m) / res).floor() as i32 - self.origin_cell[1]).max(0);
            let mut ly1 = ((((gy + 1) as f64 * col_res_m) / res).floor() as i32
                - 1
                - self.origin_cell[1])
                .min(sy as i32 - 1);
            if ly0 > ly1 {
                let lc = (wy / res).floor() as i32 - self.origin_cell[1];
                if (0..sy as i32).contains(&lc) {
                    ly0 = lc;
                    ly1 = lc;
                }
            }
            if dy2 > max_r_sq || ly0 > ly1 {
                y_rows.push(YRow { wy, py_start: 0, y_first: 0, y_second: 0, ix_lo: 1, ix_hi: 0 });
                continue;
            }
            let ny = (ly1 - ly0 + 1) as usize;
            let py_start = wrap_add(ry, ly0 as usize, sy);
            let y_first = ny.min(sy - py_start);
            let y_second = ny - y_first;
            let mut ix_lo = n_gx;
            let mut ix_hi = 0usize;
            let row_base = iy * n_gx;
            for (ix, xs) in x_spans.iter().enumerate() {
                if xs.x_first == 0 {
                    continue;
                }
                let dx = xs.wx - sensor_origin[0];
                if dx * dx + dy2 <= max_r_sq {
                    free_hits[row_base + ix] = 0;
                    if ix < ix_lo {
                        ix_lo = ix;
                    }
                    ix_hi = ix;
                }
            }
            y_rows.push(YRow { wy, py_start, y_first, y_second, ix_lo, ix_hi });
        }

        let occ_bits = &self.occupied_bits;
        let free_bits = &self.ray_free_bits;
        let z_clear_base = z_clear_lo as usize;
        let mark_occ_plane = |bits: &[u64], pz_base: usize, hits: &mut [u8]| {
            for (iy, &yr) in y_rows.iter().enumerate() {
                if yr.ix_lo > yr.ix_hi {
                    continue;
                }
                let col_row = &mut hits[iy * n_gx..iy * n_gx + n_gx];
                for_each_yrow(yr, pz_base, sx, |py_row| {
                    for ix in yr.ix_lo..=yr.ix_hi {
                        if col_row[ix] != BLOCKED_OR_SKIP && xspan_any(bits, py_row, x_spans[ix]) {
                            col_row[ix] = BLOCKED_OR_SKIP;
                        }
                    }
                });
            }
        };
        if (plane & 63) == 0 {
            let plane_words = plane >> 6;
            let mut occ_2d = vec![0u64; plane_words];
            for lz in z_clear_base..=z_clear_hi as usize {
                let src_w = (wrap_add(rz, lz, sz) * plane) >> 6;
                for w in 0..plane_words {
                    occ_2d[w] |= occ_bits[src_w + w];
                }
            }
            mark_occ_plane(&occ_2d, 0, &mut free_hits);
        } else {
            for lz in z_clear_base..=z_clear_hi as usize {
                mark_occ_plane(occ_bits, wrap_add(rz, lz, sz) * plane, &mut free_hits);
            }
        }

        let mut active_ix_flat: Vec<u16> = Vec::with_capacity(n_gx * n_gy);
        let mut row_active_span: Vec<(usize, usize)> = Vec::with_capacity(n_gy);
        for (iy, yr) in y_rows.iter().enumerate() {
            let start = active_ix_flat.len();
            if yr.ix_lo <= yr.ix_hi {
                let col_row = &free_hits[iy * n_gx..iy * n_gx + n_gx];
                for ix in yr.ix_lo..=yr.ix_hi {
                    if col_row[ix] != BLOCKED_OR_SKIP {
                        active_ix_flat.push(ix as u16);
                    }
                }
            }
            row_active_span.push((start, active_ix_flat.len()));
        }

        let active_z: Vec<(usize, u64)> = (z_clear_base..=z_clear_hi as usize)
            .filter_map(|lz| {
                let pz = wrap_add(rz, lz, sz);
                if !self.z_has_rf[pz] {
                    return None;
                }
                let z_rel = lz - z_clear_base;
                let z_bit = if z_rel < 64 { 1u64 << z_rel } else { 0u64 };
                Some((pz * plane, z_bit))
            })
            .collect();

        if !active_z.is_empty() {
            let sweep_row = |iy: usize, col_row: &mut [u8], mask_row: &mut [u64]| {
                let (a0, a1) = row_active_span[iy];
                if a0 == a1 {
                    return;
                }
                let yr = y_rows[iy];
                let active_cols = &active_ix_flat[a0..a1];
                for &(pz_base, z_bit) in &active_z {
                    for_each_yrow(yr, pz_base, sx, |py_row| {
                        if !span_any_set(free_bits, py_row, sx) {
                            return;
                        }
                        for &ix_u16 in active_cols {
                            let ix = ix_u16 as usize;
                            let fh = col_row[ix];
                            let xs = x_spans[ix];
                            if fh < MAX_MIN_FREE {
                                let c = xspan_count(free_bits, py_row, xs);
                                if c > 0 {
                                    col_row[ix] = fh
                                        .saturating_add(c.min(MAX_MIN_FREE as usize) as u8)
                                        .min(MAX_MIN_FREE);
                                    mask_row[ix] |= z_bit;
                                }
                            } else if (mask_row[ix] & z_bit) == 0 && xspan_any(free_bits, py_row, xs)
                            {
                                mask_row[ix] |= z_bit;
                            }
                        }
                    });
                }
            };
            if n_gy >= 16 && worker_pool::worker_threads() > 1 {
                let mut empty: [u8; 0] = [];
                worker_pool::parallel_for_chunks_mut3(
                    n_gy,
                    &mut free_hits,
                    n_gx,
                    &mut empty,
                    0,
                    &mut free_z_mask,
                    n_gx,
                    2,
                    |iy_start, iy_end, fh_sub, _, fm_sub| {
                        for off in 0..(iy_end - iy_start) {
                            let iy = iy_start + off;
                            sweep_row(
                                iy,
                                &mut fh_sub[off * n_gx..(off + 1) * n_gx],
                                &mut fm_sub[off * n_gx..(off + 1) * n_gx],
                            );
                        }
                    },
                );
            } else {
                for iy in 0..n_gy {
                    sweep_row(
                        iy,
                        &mut free_hits[iy * n_gx..(iy + 1) * n_gx],
                        &mut free_z_mask[iy * n_gx..(iy + 1) * n_gx],
                    );
                }
            }
        }

        let n_z_slices = ((z_clear_hi - z_clear_lo + 1) as usize).min(64);
        let mut survivors: Vec<(usize, usize)> = Vec::new();
        for (iy, yr) in y_rows.iter().enumerate() {
            if yr.ix_lo > yr.ix_hi {
                continue;
            }
            let row_base = iy * n_gx;
            let ny = yr.y_first + yr.y_second;
            for ix in yr.ix_lo..=yr.ix_hi {
                let fh = free_hits[row_base + ix];
                if fh == BLOCKED_OR_SKIP {
                    continue;
                }
                let xs = x_spans[ix];
                let col_xy = (xs.x_first + xs.x_second) * ny;
                let col_voxels = col_xy * n_z_slices;
                // Scale threshold to actual column voxel count so 1x1 columns at 0.08 m / 0.10 m
                // are not impossible to clear under the legacy 4x4 threshold of 12.
                let min_free = (col_voxels / 3).clamp(3, MAX_MIN_FREE as usize) as u8;
                if fh >= min_free {
                    survivors.push((iy, ix));
                }
            }
        }
        if survivors.is_empty() {
            return Vec::new();
        }

        let mut floor_sum = vec![0.0_f64; survivors.len()];
        let mut floor_cnt = vec![0u32; survivors.len()];
        if z_floor_lo <= z_floor_hi {
            for lz in z_floor_lo as usize..=z_floor_hi as usize {
                let cz = ((self.origin_cell[2] + lz as i32) as f64 + 0.5) * res;
                let pz_base = wrap_add(rz, lz, sz) * plane;
                for (si, &(iy, ix)) in survivors.iter().enumerate() {
                    let mut slice_cnt = 0usize;
                    for_each_yrow(y_rows[iy], pz_base, sx, |py_row| {
                        slice_cnt += xspan_count(occ_bits, py_row, x_spans[ix]);
                    });
                    if slice_cnt > 0 {
                        floor_sum[si] += cz * (slice_cnt as f64);
                        floor_cnt[si] += slice_cnt as u32;
                    }
                }
            }
        }

        let mut out = Vec::with_capacity(survivors.len());
        for (si, &(iy, ix)) in survivors.iter().enumerate() {
            let mask = free_z_mask[iy * n_gx + ix];
            // Report only the longest contiguous ray-observed free Z span so rays
            // passing under an overhang never clear unobserved static voxels above it.
            let (mut best_lo, mut best_len) = (0usize, 0usize);
            let mut cur_lo = 0usize;
            let mut cur_len = 0usize;
            for b in 0..n_z_slices {
                if (mask & (1u64 << b)) != 0 {
                    if cur_len == 0 {
                        cur_lo = b;
                    }
                    cur_len += 1;
                    if cur_len > best_len {
                        best_lo = cur_lo;
                        best_len = cur_len;
                    }
                } else {
                    cur_len = 0;
                }
            }
            if best_len == 0 {
                continue;
            }
            let obs_min_z =
                ((self.origin_cell[2] + z_clear_lo + best_lo as i32) as f64 * res).max(clear_min_z);
            let obs_max_z = ((self.origin_cell[2] + z_clear_lo + (best_lo + best_len) as i32)
                as f64
                * res)
                .min(clear_max_z);
            if obs_max_z <= obs_min_z {
                continue;
            }
            let xs = x_spans[ix];
            let yr = y_rows[iy];
            let col_xy = (xs.x_first + xs.x_second) * (yr.y_first + yr.y_second);
            // A flat floor inside a 1x1 XY column spans a single voxel; keep >= 2 for wider columns.
            let floor_z = if floor_cnt[si] >= if col_xy <= 1 { 1 } else { 2 } {
                floor_sum[si] / (floor_cnt[si] as f64)
            } else {
                f64::NAN
            };
            out.push([xs.wx, yr.wy, floor_z, obs_min_z, obs_max_z]);
        }
        out
    }

    /// Aggregate confirmed live obstacle voxels above `ground_z + 0.22` into
    /// coarse XY columns `[wx, wy, min_z, max_z]` for initial static-map overlay filtering.
    pub fn extract_live_obstacle_columns(
        &self,
        col_res_m: f64,
        sensor_origin: [f64; 3],
        max_range_m: f64,
        ground_z: f64,
        body_height_m: f64,
    ) -> Vec<[f64; 4]> {
        self.extract_live_obstacle_columns_masked(
            col_res_m,
            sensor_origin,
            max_range_m,
            ground_z,
            body_height_m,
            None,
        )
    }

    /// Same as `extract_live_obstacle_columns`, optionally restricting obstacle counts to voxels
    /// classified as `obstacle_bits` by `LocalSurfaceClassifier` so stair treads/risers are never
    /// injected as hard `blocked_aabbs` into global planning.
    pub fn extract_live_obstacle_columns_masked(
        &self,
        col_res_m: f64,
        sensor_origin: [f64; 3],
        max_range_m: f64,
        ground_z: f64,
        body_height_m: f64,
        obstacle_bits: Option<&[u8]>,
    ) -> Vec<[f64; 4]> {
        let obs_mask = obstacle_bits.filter(|b| b.len() >= self.bitmap_bytes);
        let plane = self.sx * self.sy;
        let obs_has = |obs: &[u8], lx: usize, ly: usize, lz: usize| -> bool {
            let lin = lz * plane + ly * self.sx + lx;
            (obs[lin >> 3] & (1u8 << (lin & 7))) != 0
        };
        if !self.initialized
            || !col_res_m.is_finite()
            || col_res_m <= 0.0
            || !max_range_m.is_finite()
            || max_range_m <= 0.0
            || !ground_z.is_finite()
            || !body_height_m.is_finite()
            || body_height_m <= 0.0
            || !sensor_origin.iter().all(|v| v.is_finite())
        {
            return Vec::new();
        }
        let res = self.cfg.resolution_m;
        let inv_col_res = 1.0 / col_res_m;
        let max_r_sq = max_range_m * max_range_m;
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let orig_x = self.origin_cell[0];
        let orig_y = self.origin_cell[1];
        let orig_z = self.origin_cell[2];
        // When `LocalSurfaceClassifier` already separated walkable ground/ramps/stairs from
        // `obstacle_bits`, widen the Z band so live obstacles on >= 10 deg ramps and stairs
        // are never dropped by a flat `ground_z + body_height` ceiling.
        let grid_z_min = (orig_z as f64) * res;
        let grid_z_max = ((orig_z + sz as i32) as f64) * res;
        let (z_lo, z_hi, surf_z_lo) = if obs_mask.is_some() {
            let lo = (ground_z - 1.8).max(grid_z_min);
            let hi = (ground_z + 1.8).min(grid_z_max);
            (lo, hi, lo)
        } else {
            (ground_z + 0.22, ground_z + body_height_m, ground_z - 0.15)
        };
        if z_lo > z_hi {
            return Vec::new();
        }

        // Precompute conservative integer logical-Z bounds to reject floor/ceiling voxels
        // before computing XY coordinates or probing occupied_bits.
        let lz_lo = (((surf_z_lo / res - 0.5).floor() as i32) - orig_z - 1).max(0) as usize;
        let lz_hi = (((z_hi / res - 0.5).ceil() as i32) - orig_z + 1).min(sz as i32 - 1);
        if lz_hi < lz_lo as i32 {
            return Vec::new();
        }
        let lz_hi = lz_hi as usize;

        #[derive(Clone, Copy)]
        struct LiveCol {
            obs_cnt: u32,
            obs_min_z: f64,
            obs_max_z: f64,
            surf_min_z: f64,
            surf_max_z: f64,
            present: bool,
            walkable: bool,
        }
        const EMPTY_COL: LiveCol = LiveCol {
            obs_cnt: 0,
            obs_min_z: f64::INFINITY,
            obs_max_z: f64::NEG_INFINITY,
            surf_min_z: f64::INFINITY,
            surf_max_z: f64::NEG_INFINITY,
            present: false,
            walkable: false,
        };

        // Intersect query circle AABB with local map bounds so dense grid stays bounded.
        let min_x = (sensor_origin[0] - max_range_m).max((orig_x as f64) * res);
        let max_x = (sensor_origin[0] + max_range_m).min(((orig_x + sx as i32) as f64) * res);
        let min_y = (sensor_origin[1] - max_range_m).max((orig_y as f64) * res);
        let max_y = (sensor_origin[1] + max_range_m).min(((orig_y + sy as i32) as f64) * res);
        if min_x > max_x || min_y > max_y {
            return Vec::new();
        }
        let gx0 = (min_x * inv_col_res).floor() as i32 - 1;
        let gx1 = (max_x * inv_col_res).floor() as i32 + 1;
        let gy0 = (min_y * inv_col_res).floor() as i32 - 1;
        let gy1 = (max_y * inv_col_res).floor() as i32 + 1;
        let n_gx = (gx1 as i64 - gx0 as i64 + 1).max(0) as usize;
        let n_gy = (gy1 as i64 - gy0 as i64 + 1).max(0) as usize;
        if n_gx == 0 || n_gy == 0 || n_gx.saturating_mul(n_gy) > 65_536 {
            return Vec::new();
        }

        // Exclude unrefreshed transient trails from global pre-blocking while keeping
        // saturated static walls (`L_MAX`) visible behind a forward LiDAR FoV during U-trap escapes.
        const MAX_LIVE_OBS_AGE_SCANS: u64 = 30;
        const MAX_STATIC_LIVE_OBS_AGE_SCANS: u64 = 180;
        const MAX_STAIR_STEP_M: f64 = 0.23;

        let mut grid = vec![EMPTY_COL; n_gx * n_gy];
        let mut touched: Vec<u32> = Vec::new();
        let mut has_obs_col = false;
        for shard in &self.hit_bounds.shards {
            for &mv in &shard.map.meta {
                let p = hit_meta_phys(mv) as usize;
                let last_scan = self.scan_epoch_base + (hit_meta_scan_off(mv) as u64);
                let age = self.scan_seq.saturating_sub(last_scan);
                if age > MAX_LIVE_OBS_AGE_SCANS
                    && (age > MAX_STATIC_LIVE_OBS_AGE_SCANS || self.log_odds[p] < L_MAX)
                {
                    continue;
                }
                let (pz, rem) = self.div_plane.div_rem(p);
                let lz = unwrap_sub(pz, rz, sz);
                if lz < lz_lo || lz > lz_hi {
                    continue;
                }
                let cz = ((orig_z + lz as i32) as f64 + 0.5) * res;
                if cz < surf_z_lo || cz > z_hi {
                    continue;
                }
                if !test_bit(&self.occupied_bits, p) {
                    continue;
                }
                let (py, px) = self.div_sx.div_rem(rem);
                let lx = unwrap_sub(px, rx, sx);
                let ly = unwrap_sub(py, ry, sy);
                let cx = ((orig_x + lx as i32) as f64 + 0.5) * res;
                let cy = ((orig_y + ly as i32) as f64 + 0.5) * res;
                let dx = cx - sensor_origin[0];
                let dy = cy - sensor_origin[1];
                if dx * dx + dy * dy > max_r_sq {
                    continue;
                }
                let gx = (cx * inv_col_res).floor() as i32;
                let gy = (cy * inv_col_res).floor() as i32;
                let ix = (gx - gx0) as usize;
                let iy = (gy - gy0) as usize;
                if ix >= n_gx || iy >= n_gy {
                    continue;
                }
                let idx = iy * n_gx + ix;
                let entry = &mut grid[idx];
                if !entry.present {
                    entry.present = true;
                    entry.surf_min_z = cz;
                    entry.surf_max_z = cz;
                    touched.push(idx as u32);
                } else {
                    if cz < entry.surf_min_z {
                        entry.surf_min_z = cz;
                    }
                    if cz > entry.surf_max_z {
                        entry.surf_max_z = cz;
                    }
                }
                if cz >= z_lo && obs_mask.is_none_or(|obs| obs_has(obs, lx, ly, lz)) {
                    entry.obs_cnt += 1;
                    if cz < entry.obs_min_z {
                        entry.obs_min_z = cz;
                    }
                    if cz > entry.obs_max_z {
                        entry.obs_max_z = cz;
                    }
                    if entry.obs_cnt >= 2 {
                        has_obs_col = true;
                    }
                }
            }
        }
        if !has_obs_col {
            return Vec::new();
        }

        // Suppress walkable ascending stair treads / ramps connected smoothly to ground_z
        // when no surface-classifier obstacle mask is supplied.
        if obs_mask.is_none() {
            let mut queue: Vec<(usize, usize, f64)> = Vec::new();
            for &idx_u32 in &touched {
                let idx = idx_u32 as usize;
                let c = &mut grid[idx];
                if c.surf_max_z <= z_lo && (c.surf_max_z - c.surf_min_z) <= MAX_STAIR_STEP_M {
                    c.walkable = true;
                    queue.push((idx % n_gx, idx / n_gx, c.surf_max_z));
                }
            }
            let mut head = 0usize;
            while head < queue.len() {
                let (ix, iy, uz) = queue[head];
                head += 1;
                let x_lo = ix.saturating_sub(1);
                let x_hi = (ix + 1).min(n_gx - 1);
                let y_lo = iy.saturating_sub(1);
                let y_hi = (iy + 1).min(n_gy - 1);
                for ny in y_lo..=y_hi {
                    let row = ny * n_gx;
                    for nx in x_lo..=x_hi {
                        if nx == ix && ny == iy {
                            continue;
                        }
                        let nc = &mut grid[row + nx];
                        if nc.present
                            && !nc.walkable
                            && (nc.surf_max_z - nc.surf_min_z) <= MAX_STAIR_STEP_M
                            && (nc.surf_max_z - uz).abs() <= MAX_STAIR_STEP_M
                        {
                            nc.walkable = true;
                            queue.push((nx, ny, nc.surf_max_z));
                        }
                    }
                }
            }
        }

        let mut out = Vec::with_capacity(touched.len());
        for idx_u32 in touched {
            let idx = idx_u32 as usize;
            let c = grid[idx];
            if c.obs_cnt >= 2 && !c.walkable {
                let gx = gx0 + (idx % n_gx) as i32;
                let gy = gy0 + (idx / n_gx) as i32;
                out.push([
                    ((gx as f64) + 0.5) * col_res_m,
                    ((gy as f64) + 0.5) * col_res_m,
                    c.obs_min_z,
                    c.obs_max_z,
                ]);
            }
        }
        out
    }

    #[inline(always)]
    fn logical_inflated_bit(&self, lx: usize, ly: usize, lz: usize) -> bool {
        let mut cache = self.render_cache.lock().unwrap_or_else(|e| e.into_inner());
        self.flush_inflation_locked(&mut cache);
        let off = lz * self.plane_words_padded + ly * self.row_words + (lx >> 6);
        (cache.inflated_row_bits[off] & (1u64 << (lx & 63))) != 0
    }

    pub fn is_inflated_at(&self, x: f64, y: f64, z: f64) -> bool {
        self.world_to_logical(x, y, z)
            .map(|(lx, ly, lz)| self.logical_inflated_bit(lx, ly, lz))
            .unwrap_or(false)
    }

    pub fn is_measured_at(&self, x: f64, y: f64, z: f64) -> bool {
        self.world_to_logical(x, y, z)
            .map(|(lx, ly, lz)| test_bit(&self.occupied_bits, self.phys_index(lx, ly, lz)))
            .unwrap_or(false)
    }

    /// True if `(x, y, z)` or an adjacent cell at the same Z or +1 Z holds saturated
    /// static occupancy (`log_odds >= L_MAX`). Never checks `dz = -1` so ground under
    /// a low moving actor cannot falsely register as static occupancy.
    pub fn is_saturated_static_near(&self, x: f64, y: f64, z: f64) -> bool {
        if !self.initialized {
            return false;
        }
        let Some((lx, ly, lz)) = self.world_to_logical(x, y, z) else {
            return false;
        };
        let x0 = lx.saturating_sub(1);
        let x1 = (lx + 1).min(self.sx - 1);
        let y0 = ly.saturating_sub(1);
        let y1 = (ly + 1).min(self.sy - 1);
        let z1 = (lz + 1).min(self.sz - 1);
        for nz in lz..=z1 {
            let pz = wrap_add(self.ring[2], nz, self.sz);
            if self.z_occ_counts[pz] == 0 {
                continue;
            }
            let z_base = pz * self.plane_xy;
            for ny in y0..=y1 {
                let row = z_base + wrap_add(self.ring[1], ny, self.sy) * self.sx;
                for nx in x0..=x1 {
                    let p = row + wrap_add(self.ring[0], nx, self.sx);
                    if self.log_odds[p] >= L_MAX {
                        return true;
                    }
                }
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    fn ground_mode_config() -> LocalMapConfig {
        LocalMapConfig {
            resolution_m: 0.05,
            size_x: 200,
            size_y: 200,
            size_z: 100,
            max_ray_range_m: 5.0,
            min_range_m: 0.20,
            inflation_radius_m: 0.40,
            inflate_z_min_m: -0.80,
            inflate_z_max_m: -0.20,
            roll_slide_m: 0.20,
        }
    }

    fn push_pt(cloud: &mut Vec<f32>, x: f64, y: f64, z: f64) {
        cloud.push(x as f32);
        cloud.push(y as f32);
        cloud.push(z as f32);
        cloud.push(0.0);
    }

    fn raw_cfg(res: f64, sx: usize, sy: usize, sz: usize) -> LocalMapConfig {
        LocalMapConfig {
            resolution_m: res,
            size_x: sx,
            size_y: sy,
            size_z: sz,
            max_ray_range_m: 4.0,
            min_range_m: 0.0,
            inflation_radius_m: 0.0,
            inflate_z_min_m: 0.0,
            inflate_z_max_m: 0.0,
            roll_slide_m: 0.0,
        }
    }

    fn verify_exact_inflation_invariant(map: &LocalObstacleMap) {
        let mut cache = map.render_cache.lock().unwrap_or_else(|e| e.into_inner());
        map.flush_inflation_locked(&mut cache);
        let total = map.sx * map.sy * map.sz;
        let mut expected_3d = vec![false; total];
        let mut occ_cells = 0usize;
        let mut expected_z_occ = vec![0u32; map.sz];
        for lz in 0..map.sz {
            let pz = wrap_add(map.ring[2], lz, map.sz);
            for ly in 0..map.sy {
                for lx in 0..map.sx {
                    let is_occ = test_bit(&map.occupied_bits, map.phys_index(lx, ly, lz));
                    let row_bit = (cache.measured_row_bits
                        [lz * map.plane_words_padded + ly * map.row_words + (lx >> 6)]
                        & (1u64 << (lx & 63)))
                        != 0;
                    assert_eq!(row_bit, is_occ, "measured_row_bits mismatch at ({lx},{ly},{lz})");
                    if !is_occ {
                        continue;
                    }
                    occ_cells += 1;
                    expected_z_occ[pz] += 1;
                    let z0 = (lz as i32 + map.dz_min).max(0);
                    let z1 = (lz as i32 + map.dz_max).min(map.sz as i32 - 1);
                    for span in &map.spans {
                        let ny = ly as i32 + span.dy;
                        if ny < 0 || ny >= map.sy as i32 {
                            continue;
                        }
                        let x0 = (lx as i32 + span.x_min).max(0);
                        let x1 = (lx as i32 + span.x_max).min(map.sx as i32 - 1);
                        for nz in z0..=z1 {
                            for nx in x0..=x1 {
                                let lin = map.logical_index(nx as usize, ny as usize, nz as usize);
                                expected_3d[lin] = true;
                            }
                        }
                    }
                }
            }
        }
        assert_eq!(occ_cells, map.occupied_count);
        assert_eq!(expected_z_occ, map.z_occ_counts);
        let mut exp_inf = 0usize;
        for lz in 0..map.sz {
            let mut slice_inf = 0u32;
            for ly in 0..map.sy {
                for lx in 0..map.sx {
                    let lin = map.logical_index(lx, ly, lz);
                    let off = lz * map.plane_words_padded + ly * map.row_words + (lx >> 6);
                    let bit = (cache.inflated_row_bits[off] & (1u64 << (lx & 63))) != 0;
                    assert_eq!(
                        bit, expected_3d[lin],
                        "3D inflation bit mismatch at ({lx},{ly},{lz})"
                    );
                    if bit {
                        exp_inf += 1;
                        slice_inf += 1;
                    }
                }
            }
            assert_eq!(slice_inf, cache.z_inf_counts[lz], "z_inf_counts mismatch at lz={lz}");
        }
        assert_eq!(exp_inf, cache.inflated_count);
    }

    #[test]
    fn flat_floor_retained_in_measured_but_never_collides_at_ground_z() {
        let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
        let mut cloud = Vec::new();
        for ix in -20..=20 {
            for iy in -20..=20 {
                let x = ix as f64 * 0.15;
                let y = iy as f64 * 0.15;
                push_pt(&mut cloud, x, y, 0.01);
            }
        }
        let meta = map.update([0.0, 0.0, 0.50], &cloud);
        assert!(meta.occupied_cells > 500, "raw floor evidence must be preserved");
        // Ground-level queries across the floor must be 100% collision-free!
        for ix in -10..=10 {
            for iy in -10..=10 {
                let x = ix as f64 * 0.2;
                let y = iy as f64 * 0.2;
                assert!(
                    !map.is_inflated_at(x, y, 0.02),
                    "floor must not collide at ground_z ({x}, {y})"
                );
            }
        }
        assert!(map.is_measured_at(1.5, 0.0, 0.01));
    }

    #[test]
    fn stairs_pass_while_crate_overhang_block_and_ceiling_clears() {
        let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
        let mut cloud = Vec::new();
        // Flat floor + 16 cm stair step at x = 1.5 m (below 0.20 m step_clearance)
        push_pt(&mut cloud, 1.5, 0.0, 0.16);
        // 25 cm crate at x = 2.5 m (above 0.20 m step_clearance)
        push_pt(&mut cloud, 2.5, 0.0, 0.25);
        // 75 cm low overhang beam at y = 2.0 m (below 0.80 m body_height)
        push_pt(&mut cloud, 0.0, 2.0, 0.75);
        // 2.20 m high ceiling at y = -2.0 m (well above 0.80 m body_height)
        push_pt(&mut cloud, 0.0, -2.0, 2.20);

        map.update([0.0, 0.0, 0.50], &cloud);

        assert!(
            !map.is_inflated_at(1.5, 0.0, 0.01),
            "16 cm stair tread must not block ground_z = 0"
        );
        assert!(
            map.is_inflated_at(2.5, 0.0, 0.01),
            "25 cm crate must block ground_z = 0"
        );
        assert!(
            map.is_inflated_at(0.0, 2.0, 0.01),
            "75 cm low overhang must block ground_z = 0"
        );
        assert!(
            !map.is_inflated_at(0.0, -2.0, 0.01),
            "2.2 m ceiling must not block ground_z = 0"
        );
    }

    #[test]
    fn pedestrian_blocked_then_ray_cleared_by_background_floor_rays() {
        let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
        // Frame 1: pedestrian standing inside voxels around (2.025, 0.025, 0.275..0.975)
        let mut frame1 = Vec::new();
        for iz in 0..8 {
            push_pt(&mut frame1, 2.025, 0.025, 0.275 + iz as f64 * 0.10);
        }
        map.update([0.025, 0.025, 0.525], &frame1);
        assert!(map.is_inflated_at(2.025, 0.025, 0.025));

        // Frames 2..4: pedestrian walked away; rays from sensor through voxel centers to wall at x=4.525
        let mut clear_frame = Vec::new();
        for iz in 0..8 {
            let z = 0.275 + iz as f64 * 0.10;
            let z_far = 0.525 + (z - 0.525) * ((4.525 - 0.025) / (2.025 - 0.025));
            push_pt(&mut clear_frame, 4.525, 0.025, z_far);
        }
        for _ in 0..3 {
            map.update([0.025, 0.025, 0.525], &clear_frame);
        }
        assert!(
            !map.is_inflated_at(2.025, 0.025, 0.025),
            "moving pedestrian must clear after background rays pass through"
        );
    }

    #[test]
    fn free_cell_blocks_on_first_hit_survives_unrelated_scan_and_clears_on_first_ray() {
        let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
        let origin = [0.025, 0.025, 0.525];
        // Saturate (2.025, 0.025, 0.525) to L_MIN via repeated background hits at x = 4.525.
        let mut bg = Vec::new();
        push_pt(&mut bg, 4.525, 0.025, 0.525);
        for _ in 0..5 {
            map.update(origin, &bg);
        }
        assert!(!map.is_measured_at(2.025, 0.025, 0.525));

        // First hit on a dynamic obstacle entering that previously-free cell must block immediately.
        let mut ped = Vec::new();
        push_pt(&mut ped, 2.025, 0.025, 0.525);
        map.update(origin, &ped);
        assert!(
            map.is_measured_at(2.025, 0.025, 0.525),
            "first hit in free space must block immediately"
        );
        assert!(map.is_inflated_at(2.025, 0.025, 0.025));

        // An unrelated scan looking in another direction must NOT expire the unresolved hit.
        let mut sideways = Vec::new();
        push_pt(&mut sideways, 0.025, 3.025, 0.525);
        map.update(origin, &sideways);
        assert!(
            map.is_measured_at(2.025, 0.025, 0.525),
            "unrelated scan must retain unresolved hit"
        );

        // One clearing ray passing through resolves the single hit immediately.
        map.update(origin, &bg);
        assert!(
            !map.is_measured_at(2.025, 0.025, 0.525),
            "single ray through previously-free single-hit cell must clear it"
        );
        assert!(!map.is_inflated_at(2.025, 0.025, 0.025));
    }

    #[test]
    fn body_center_mode_allows_standing_height_and_blocks_body_overlap() {
        let cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: 120,
            size_y: 120,
            size_z: 80,
            max_ray_range_m: 4.0,
            min_range_m: 0.20,
            inflation_radius_m: 0.35,
            // Transitional body-center mode (Phase 1B): robot body center at z=0.45 m.
            // Floor at z=0.01 inflates up to 0.01 + 0.25 = 0.26 m (safely below 0.45 m).
            // Obstacle at z=0.45 inflates across [0.10, 0.70] (blocks z=0.45 m).
            inflate_z_min_m: -0.35,
            inflate_z_max_m: 0.25,
            roll_slide_m: 0.20,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let mut cloud = Vec::new();
        for ix in -10..=10 {
            push_pt(&mut cloud, ix as f64 * 0.2, 0.0, 0.01);
        }
        push_pt(&mut cloud, 2.0, 0.0, 0.45);
        map.update([0.0, 0.0, 0.45], &cloud);

        assert!(!map.is_inflated_at(1.0, 0.0, 0.45));
        assert!(map.is_inflated_at(2.0, 0.0, 0.45));
    }

    #[test]
    fn roll_preserves_exact_inflation_invariant_and_packed_bitmap() {
        let cfg = LocalMapConfig {
            resolution_m: 0.10,
            size_x: 32,
            size_y: 32,
            size_z: 24,
            max_ray_range_m: 3.0,
            min_range_m: 0.10,
            inflation_radius_m: 0.30,
            inflate_z_min_m: -0.60,
            inflate_z_max_m: -0.20,
            roll_slide_m: 0.0,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let mut cloud = Vec::new();
        for &(x, y, z) in &[
            (1.15, 0.25, 0.35),
            (-1.25, -0.85, 0.55),
            (0.05, 1.35, 0.45),
            (0.85, -1.15, 0.75),
            (-0.95, 0.95, 0.25),
        ] {
            push_pt(&mut cloud, x, y, z);
        }
        map.update([0.0, 0.0, 0.50], &cloud);
        verify_exact_inflation_invariant(&map);

        // Roll across +X, -Y, +Z, -X, +Y, -Z
        for origin in [
            [0.35, 0.0, 0.50],
            [0.35, -0.45, 0.50],
            [0.35, -0.45, 0.85],
            [-0.25, 0.25, 0.25],
            [0.15, 0.55, 0.65],
        ] {
            map.update(origin, &[]);
            verify_exact_inflation_invariant(&map);
        }

        // Verify pack_inflated matches logical cell queries bit-for-bit
        let mut packed = vec![0u8; map.meta().bitmap_bytes];
        map.pack_inflated(&mut packed);
        let meta = map.meta();
        for lz in 0..map.sz {
            for ly in 0..map.sy {
                for lx in 0..map.sx {
                    let lin = map.logical_index(lx, ly, lz);
                    let packed_bit = (packed[lin >> 3] & (1u8 << (lin & 7))) != 0;
                    let log_bit = map.logical_inflated_bit(lx, ly, lz);
                    assert_eq!(packed_bit, log_bit, "pack mismatch at ({lx},{ly},{lz})");
                    let wx = meta.min_xyz[0] + (lx as f64 + 0.5) * meta.resolution_m;
                    let wy = meta.min_xyz[1] + (ly as f64 + 0.5) * meta.resolution_m;
                    let wz = meta.min_xyz[2] + (lz as f64 + 0.5) * meta.resolution_m;
                    assert_eq!(packed_bit, map.is_inflated_at(wx, wy, wz));
                }
            }
        }
    }

    #[test]
    fn four_thousand_point_scan_performance_smoke() {
        let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
        let mut cloud = Vec::with_capacity(4000 * 4);
        for i in 0..4000 {
            let angle = (i as f64) * 0.0174533;
            let ring = (i % 16) as f64;
            let r = 1.0 + (ring / 15.0) * 4.0;
            let z = if i % 5 == 0 { 0.35 + (i % 7) as f64 * 0.1 } else { 0.01 };
            push_pt(&mut cloud, r * angle.cos(), r * angle.sin(), z);
        }
        let mut inf = vec![0u8; map.meta().bitmap_bytes];
        let mut meas = vec![0u8; map.meta().bitmap_bytes];
        let mut free = vec![0u8; map.meta().bitmap_bytes];
        // Warmup
        map.update([0.0, 0.0, 0.50], &cloud);
        let iters = 10;
        let mut update_ms = 0.0;
        let mut pack_inf_ms = 0.0;
        let mut pack_meas_ms = 0.0;
        let mut pack_free_ms = 0.0;
        for step in 0..iters {
            let x = step as f64 * 0.08;
            let t0 = Instant::now();
            map.update([x, 0.0, 0.50], &cloud);
            let t1 = Instant::now();
            map.pack_inflated(&mut inf);
            let t2 = Instant::now();
            map.pack_measured(&mut meas);
            let t3 = Instant::now();
            map.pack_known_free(&mut free);
            let t4 = Instant::now();
            update_ms += (t1 - t0).as_secs_f64() * 1000.0;
            pack_inf_ms += (t2 - t1).as_secs_f64() * 1000.0;
            pack_meas_ms += (t3 - t2).as_secs_f64() * 1000.0;
            pack_free_ms += (t4 - t3).as_secs_f64() * 1000.0;
        }
        eprintln!(
            "nav_core 4000-pt avg: update={:.2}ms pack_inf={:.2}ms pack_meas={:.2}ms pack_free={:.2}ms total={:.2}ms (occ={}, inf={})",
            update_ms / iters as f64,
            pack_inf_ms / iters as f64,
            pack_meas_ms / iters as f64,
            pack_free_ms / iters as f64,
            (update_ms + pack_inf_ms + pack_meas_ms + pack_free_ms) / iters as f64,
            map.occupied_count,
            map.meta().inflated_cells
        );
    }

    #[test]
    fn clear_occupied_box_clears_open_sky_dynamic_ghosts_preserving_floor_and_invariants() {
        let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
        let origin = [0.025, 0.025, 0.525];
        let mut cloud = Vec::new();
        // Flat floor plus open-sky pedestrian torso hits (no background wall beyond x=2.0).
        for ix in -10..=15 {
            push_pt(&mut cloud, ix as f64 * 0.2, 0.025, 0.01);
        }
        for iz in 0..10 {
            push_pt(&mut cloud, 2.025, 0.025, 0.675 + iz as f64 * 0.10);
        }
        map.update(origin, &cloud);
        assert!(map.is_measured_at(2.025, 0.025, 1.075));
        assert!(map.is_measured_at(2.025, 0.025, 0.01));
        assert!(map.is_inflated_at(2.025, 0.025, 0.025));

        let cleared = map.clear_occupied_box([1.70, -0.30, 0.20], [2.30, 0.30, 1.80]);
        assert!(cleared > 0);
        verify_exact_inflation_invariant(&map);
        assert!(
            !map.is_measured_at(2.025, 0.025, 1.075),
            "upper-torso voxels inside clear box must be cleared without sky rays"
        );
        assert!(
            !map.is_inflated_at(2.025, 0.025, 0.025),
            "cleared torso ghost must remove ground-level inflation"
        );
        assert!(
            map.is_measured_at(2.025, 0.025, 0.01),
            "floor hits below clear box z_min must stay intact"
        );

        // Live obstacle at shifted position immediately blocks after clearing its wake.
        let mut next_cloud = Vec::new();
        push_pt(&mut next_cloud, 2.025, 0.025, 0.01);
        push_pt(&mut next_cloud, 2.425, 0.025, 0.775);
        map.clear_occupied_box([1.70, -0.30, 0.20], [2.70, 0.30, 1.80]);
        map.update(origin, &next_cloud);
        verify_exact_inflation_invariant(&map);
        assert!(!map.is_measured_at(2.025, 0.025, 1.075));
        assert!(map.is_measured_at(2.425, 0.025, 0.775));
        assert!(map.is_inflated_at(2.425, 0.025, 0.025));
    }

    #[test]
    fn world_to_logical_and_clear_box_match_grid_axis_division_at_boundary() {
        let cfg = LocalMapConfig {
            min_range_m: 0.10,
            max_ray_range_m: 3.0,
            roll_slide_m: 0.20,
            ..raw_cfg(0.05, 60, 60, 40)
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        // At res=0.05, x/res differs from x*(1/res) at 0.15, 0.30, 0.35, 0.60, 0.70.
        // Sensor origin at (0.15, 1.025, 0.35) must derive origin_cell using x/res.
        let origin = [0.15, 1.025, 0.35];
        let mut cloud = Vec::new();
        let boundary_cases = [
            (0.125_f64, 0.15_f64, 0.175_f64),
            (0.275_f64, 0.30_f64, 0.325_f64),
            (0.575_f64, 0.60_f64, 0.625_f64),
            (0.675_f64, 0.70_f64, 0.725_f64),
        ];
        for &(hit_x, _, _) in &boundary_cases {
            push_pt(&mut cloud, hit_x, 0.025, 0.525);
        }
        let meta = map.update(origin, &cloud);
        assert_eq!(
            map.origin_cell[0],
            (origin[0] / cfg.resolution_m).floor() as i32 - (cfg.size_x as i32) / 2
        );
        assert_eq!(
            map.origin_cell[2],
            (origin[2] / cfg.resolution_m).floor() as i32 - (cfg.size_z as i32) / 2
        );

        let mut packed = vec![0u8; meta.bitmap_bytes];
        map.pack_measured(&mut packed);
        for &(hit_x, boundary_x, next_x) in &boundary_cases {
            assert!(map.is_measured_at(hit_x, 0.025, 0.525));
            assert!(
                map.is_measured_at(boundary_x, 0.025, 0.525),
                "boundary x={boundary_x} must map to the same floor(x/res) cell as GridAxis"
            );
            assert!(!map.is_measured_at(next_x, 0.025, 0.525));

            // Cross-check packed bit position using SCAN's GridAxis arithmetic.
            let gx = (boundary_x / cfg.resolution_m).floor() as i32 - map.origin_cell[0];
            let gy = (0.025_f64 / cfg.resolution_m).floor() as i32 - map.origin_cell[1];
            let gz = (0.525_f64 / cfg.resolution_m).floor() as i32 - map.origin_cell[2];
            let lin = map.logical_index(gx as usize, gy as usize, gz as usize);
            assert_ne!(packed[lin >> 3] & (1u8 << (lin & 7)), 0);
        }

        // clear_occupied_box at [0.15, ...] must clear the floor(0.15 / 0.05) = 2 cell.
        let cleared = map.clear_occupied_box([0.15, 0.0, 0.50], [0.15, 0.04, 0.54]);
        assert_eq!(cleared, 1);
        assert!(!map.is_measured_at(0.125, 0.025, 0.525));
        assert!(map.is_measured_at(0.275, 0.025, 0.525));
    }

    #[test]
    fn diagonal_ray_clearing_preserves_corner_adjacent_obstacles() {
        // Case 1: exact symmetric 45-degree diagonal at res = 0.05 (t_max_x == t_max_y).
        {
            let cfg = LocalMapConfig {
                max_ray_range_m: 3.0,
                min_range_m: 0.05,
                roll_slide_m: 1.0,
                ..raw_cfg(0.05, 40, 40, 20)
            };
            let mut map = LocalObstacleMap::new(cfg).unwrap();
            let seed_origin = [0.025, 0.025, 0.725];
            let mut seed = Vec::new();
            for step in 1..=3 {
                let d = 0.025 + step as f64 * 0.05;
                push_pt(&mut seed, d, d, 0.525);
                push_pt(&mut seed, d, d - 0.05, 0.525);
                push_pt(&mut seed, d - 0.05, d, 0.525);
            }
            map.update(seed_origin, &seed);

            let mut clear_ray = Vec::new();
            push_pt(&mut clear_ray, 0.225, 0.225, 0.525);
            for _ in 0..3 {
                map.update([0.025, 0.025, 0.525], &clear_ray);
            }
            for step in 1..=3 {
                let d = 0.025 + step as f64 * 0.05;
                assert!(
                    !map.is_measured_at(d, d, 0.525),
                    "diagonal cell ({d}, {d}) must clear"
                );
                assert!(
                    map.is_measured_at(d, d - 0.05, 0.525),
                    "corner-adjacent obstacle ({d}, {}) must survive diagonal ray",
                    d - 0.05
                );
                assert!(
                    map.is_measured_at(d - 0.05, d, 0.525),
                    "corner-adjacent obstacle ({}, {d}) must survive diagonal ray",
                    d - 0.05
                );
            }
        }

        // Case 2: offset 45-degree diagonal at res = 0.15 where f32 endpoints are exact
        // yet (gx0, gy0) produces a 1-ULP difference between t_max_x and t_max_y.
        {
            let cfg = LocalMapConfig {
                min_range_m: 0.05,
                roll_slide_m: 2.0,
                ..raw_cfg(0.15, 32, 32, 16)
            };
            let mut map = LocalObstacleMap::new(cfg).unwrap();
            let ox = 0.03125_f64;
            let oy = 0.78125_f64; // ox + 5 * 0.15
            let ex = 0.78125_f64; // ox + 5 * 0.15
            let ey = 1.53125_f64; // oy + 5 * 0.15
            let z = 0.525_f64;

            let mut seed = Vec::new();
            for step in 1..=4 {
                let cx = (step as f64 + 0.5) * 0.15;
                let cy = ((step + 5) as f64 + 0.5) * 0.15;
                push_pt(&mut seed, cx, cy, z);
                push_pt(&mut seed, cx, cy - 0.15, z);
                push_pt(&mut seed, cx - 0.15, cy, z);
            }
            map.update([ox, oy, z + 0.45], &seed);

            let mut clear_ray = Vec::new();
            push_pt(&mut clear_ray, ex, ey, z);
            for _ in 0..3 {
                map.update([ox, oy, z], &clear_ray);
            }
            for step in 1..=4 {
                let cx = (step as f64 + 0.5) * 0.15;
                let cy = ((step + 5) as f64 + 0.5) * 0.15;
                assert!(!map.is_measured_at(cx, cy, z), "diagonal step {step} must clear");
                assert!(
                    map.is_measured_at(cx, cy - 0.15, z),
                    "corner obstacle (x={cx}, y={}) must not clear under 1-ULP tie",
                    cy - 0.15
                );
                assert!(
                    map.is_measured_at(cx - 0.15, cy, z),
                    "corner obstacle (x={}, y={cy}) must not clear under 1-ULP tie",
                    cx - 0.15
                );
            }
        }
    }

    // Stress separable Z-then-XY inflation across vertical walls, multi-axis rolls,
    // clear_occupied_box, negative/mixed/positive Z kernels, and tall Z spans > 255.
    #[test]
    fn separable_inflation_stress_walls_rolls_and_clear_box() {
        for &(dz_min_m, dz_max_m) in &[(-0.60, -0.20), (-0.40, 0.30), (0.10, 0.50)] {
            let cfg = LocalMapConfig {
                resolution_m: 0.10,
                size_x: 24,
                size_y: 24,
                size_z: 20,
                max_ray_range_m: 3.0,
                min_range_m: 0.10,
                inflation_radius_m: 0.30,
                inflate_z_min_m: dz_min_m,
                inflate_z_max_m: dz_max_m,
                roll_slide_m: 0.0,
            };
            let mut map = LocalObstacleMap::new(cfg).unwrap();
            let mut cloud = Vec::new();
            // Dense vertical walls so z_inflated_counts exceeds 1 in every column.
            for iz in 0..14 {
                let z = -0.35 + iz as f64 * 0.10;
                for iy in -5..=5 {
                    push_pt(&mut cloud, 0.85, iy as f64 * 0.10 + 0.05, z);
                }
                push_pt(&mut cloud, -0.75, 0.55, z);
                push_pt(&mut cloud, 0.25, -0.85, z);
            }
            map.update([0.05, 0.05, 0.35], &cloud);
            verify_exact_inflation_invariant(&map);

            // Multi-axis rolls wrapping all three ring indices across boundaries.
            for origin in [
                [0.45, 0.05, 0.35],
                [0.45, -0.55, 0.35],
                [0.45, -0.55, 0.85],
                [-0.35, 0.45, -0.15],
                [0.95, 0.85, 0.55],
                [-0.15, -0.25, 0.25],
            ] {
                map.update(origin, &[]);
                verify_exact_inflation_invariant(&map);
            }

            // Clear a partial slice through the vertical wall and re-verify.
            map.clear_occupied_box([0.50, -0.60, -0.10], [1.10, 0.60, 0.50]);
            verify_exact_inflation_invariant(&map);

            // Re-insert hits, roll again, and clear again.
            map.update([0.05, 0.05, 0.35], &cloud);
            verify_exact_inflation_invariant(&map);
            map.update([0.55, -0.45, 0.75], &[]);
            verify_exact_inflation_invariant(&map);
            map.clear();
            verify_exact_inflation_invariant(&map);
        }

        // Verify tall Z kernels (> 255 slices) stay exact and clear cleanly to zero.
        let tall_cfg = LocalMapConfig {
            resolution_m: 0.10,
            size_x: 8,
            size_y: 8,
            size_z: 270,
            max_ray_range_m: 50.0,
            min_range_m: 0.05,
            inflation_radius_m: 0.10,
            inflate_z_min_m: -14.0,
            inflate_z_max_m: 14.0,
            roll_slide_m: 0.0,
        };
        let mut tall = LocalObstacleMap::new(tall_cfg).unwrap();
        let mut col = Vec::new();
        for iz in 0..265 {
            push_pt(&mut col, 0.25, 0.05, (iz as f64 + 0.5) * 0.10 - 13.4);
        }
        tall.update([0.05, 0.05, 0.05], &col);
        verify_exact_inflation_invariant(&tall);
        let (mid_lx, mid_ly, _) = tall.world_to_logical(0.25, 0.05, 0.05).unwrap();
        assert!(
            tall.logical_inflated_bit(mid_lx, mid_ly, 135),
            "mid-column slice must be inflated cleanly across 265-cell Z kernel"
        );
        tall.clear_occupied_box([0.20, 0.0, -14.0], [0.30, 0.10, 14.0]);
        verify_exact_inflation_invariant(&tall);
        assert_eq!(tall.meta().inflated_cells, 0);
    }

    // Verify pack_bitset overwrites every byte (and zeroes tail bits) across all ring alignments.
    #[test]
    fn pack_bitset_overwrites_dirty_buffer_across_alignments() {
        let verify_pack_all = |map: &LocalObstacleMap| {
            let meta = map.meta();
            let total_cells = map.sx * map.sy * map.sz;
            let mut inf = vec![0xFFu8; meta.bitmap_bytes];
            let mut meas = vec![0xA5u8; meta.bitmap_bytes];
            let mut free = vec![0x5Au8; meta.bitmap_bytes];
            map.pack_inflated(&mut inf);
            map.pack_measured(&mut meas);
            map.pack_known_free(&mut free);

            for lz in 0..map.sz {
                for ly in 0..map.sy {
                    for lx in 0..map.sx {
                        let lin = map.logical_index(lx, ly, lz);
                        let p = map.phys_index(lx, ly, lz);
                        let bit = 1u8 << (lin & 7);
                        assert_eq!(
                            (inf[lin >> 3] & bit) != 0,
                            map.logical_inflated_bit(lx, ly, lz),
                            "inf mismatch at ({lx},{ly},{lz}) ring={:?}",
                            map.ring
                        );
                        assert_eq!(
                            (meas[lin >> 3] & bit) != 0,
                            test_bit(&map.occupied_bits, p),
                            "meas mismatch at ({lx},{ly},{lz}) ring={:?}",
                            map.ring
                        );
                        assert_eq!(
                            (free[lin >> 3] & bit) != 0,
                            test_bit(&map.known_free_bits, p),
                            "free mismatch at ({lx},{ly},{lz}) ring={:?}",
                            map.ring
                        );
                    }
                }
            }
            let rem = total_cells & 7;
            if rem != 0 {
                let tail_mask = !((1u8 << rem) - 1);
                let last = meta.bitmap_bytes - 1;
                assert_eq!(inf[last] & tail_mask, 0, "inf tail bits must be zeroed");
                assert_eq!(meas[last] & tail_mask, 0, "meas tail bits must be zeroed");
                assert_eq!(free[last] & tail_mask, 0, "free tail bits must be zeroed");
            }
        };

        // Case 1: sx % 8 == 0 exercising rx == 0 (ry == 0 & ry > 0), rx % 8 == 0, and rx % 8 != 0.
        let cfg_aligned = LocalMapConfig {
            resolution_m: 0.10,
            size_x: 80,
            size_y: 24,
            size_z: 10,
            max_ray_range_m: 4.0,
            min_range_m: 0.10,
            inflation_radius_m: 0.20,
            inflate_z_min_m: -0.20,
            inflate_z_max_m: 0.10,
            roll_slide_m: 0.0,
        };
        let mut map = LocalObstacleMap::new(cfg_aligned).unwrap();
        let mut cloud = Vec::new();
        for i in 0..20 {
            push_pt(
                &mut cloud,
                -3.5 + i as f64 * 0.35,
                -0.8 + (i % 5) as f64 * 0.35,
                0.05 + (i % 4) as f64 * 0.15,
            );
        }
        // Include downward drop rays (> 0.25 m below origin.z=0.25) so drop-evidence kf is non-empty.
        push_pt(&mut cloud, 0.45, 0.05, -0.25);
        push_pt(&mut cloud, -0.45, 0.25, -0.25);
        map.update([0.05, 0.05, 0.25], &cloud);
        verify_pack_all(&map); // rx=0, ry=0, rz=0
        for origin in [
            [0.05, 0.35, 0.45],  // rx=0, ry=3, rz=2
            [0.85, 0.35, 0.45],  // rx=8 (byte-aligned), ry=3, rz=2
            [1.25, 0.35, 0.45],  // rx=12 (unaligned)
            [1.35, 0.65, 0.55],  // rx=13 (unaligned odd)
            [1.25, 0.65, 0.55],  // rx=12
            [-0.05, 0.65, 0.55], // rx=79 (first_x=1)
        ] {
            map.update(origin, &[]);
            verify_pack_all(&map);
        }

        // Case 2: sx % 8 != 0 and total_cells % 8 != 0 (13 * 7 * 5 = 455 -> 1 unused tail bit).
        let cfg_odd = LocalMapConfig {
            resolution_m: 0.10,
            size_x: 13,
            size_y: 7,
            size_z: 5,
            max_ray_range_m: 2.0,
            min_range_m: 0.05,
            inflation_radius_m: 0.10,
            inflate_z_min_m: -0.10,
            inflate_z_max_m: 0.10,
            roll_slide_m: 0.0,
        };
        let mut odd = LocalObstacleMap::new(cfg_odd).unwrap();
        let mut odd_cloud = Vec::new();
        push_pt(&mut odd_cloud, 0.35, 0.15, 0.15);
        push_pt(&mut odd_cloud, -0.25, -0.15, 0.05);
        odd.update([0.05, 0.05, 0.05], &odd_cloud);
        verify_pack_all(&odd);
        odd.update([0.25, -0.15, 0.15], &[]);
        verify_pack_all(&odd);
    }

    // Zero-copy build_terrain preserves sub-voxel hit bounds for flat floor cells.
    #[test]
    fn build_terrain_preserves_sub_voxel_hit_bounds() {
        let cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: 80,
            size_y: 80,
            size_z: 60,
            max_ray_range_m: 4.0,
            min_range_m: 0.15,
            inflation_radius_m: 0.25,
            inflate_z_min_m: -0.35,
            inflate_z_max_m: 0.25,
            roll_slide_m: 0.0,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let mut cloud = Vec::new();
        for ix in -10..=10 {
            for iy in -10..=10 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
        map.update([0.0, 0.0, 0.55], &cloud);
        let terrain = map.build_terrain().expect("terrain from local map");
        let floor_voxel = LtNavAabb {
            center: LtNavVec3 { x: 0.025, y: 0.025, z: 0.025 },
            half_size: LtNavVec3 { x: 0.025, y: 0.025, z: 0.025 },
        };
        let high_box = lingtu_nav_geom::body::ObbBox {
            center: [0.0, 0.0, 0.04],
            half_size: [0.02, 0.02, 0.02],
        };
        assert!(terrain.hit_bounds_clear_obb(&high_box, [0.025, 0.025, 0.0], 1.0, 0.0, 0.0, &floor_voxel));
        let touching_box = lingtu_nav_geom::body::ObbBox {
            center: [0.0, 0.0, 0.0],
            half_size: [0.02, 0.02, 0.02],
        };
        assert!(!terrain.hit_bounds_clear_obb(&touching_box, [0.0, 0.0, 0.0], 1.0, 0.0, 0.0, &floor_voxel));
    }

    // Stale speckle adjacent to live rays clears while unseen blind-spot obstacles stay intact.
    #[test]
    fn prune_ghosts_keeps_blind_wall() {
        let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
        let origin = [0.025, 0.025, 0.525];
        let mut init = Vec::new();
        // Transient ghost at x=1.525, y=0.025, z=0.525 and blind-spot wall behind robot at x=-2.025.
        push_pt(&mut init, 1.525, 0.025, 0.525);
        push_pt(&mut init, -2.025, 0.025, 0.525);
        // Floor point below min_z_world must never be pruned.
        push_pt(&mut init, 1.525, 0.025, 0.025);
        map.update(origin, &init);
        assert!(map.is_measured_at(1.525, 0.025, 0.525));
        assert!(map.is_measured_at(-2.025, 0.025, 0.525));

        // 10 scans shoot rays right past the ghost (y=+/-0.05) without hitting it or the rear wall.
        let mut sweep = Vec::new();
        push_pt(&mut sweep, 2.825, 0.075, 0.525);
        push_pt(&mut sweep, 2.825, -0.025, 0.525);
        push_pt(&mut sweep, 2.825, 0.025, 0.575);
        for _ in 0..10 {
            map.update(origin, &sweep);
        }

        let pruned = map.prune_ray_adjacent_ghosts(10, 0.14, 4.5, origin);
        assert!(pruned >= 1, "expected ghost speckle pruned, got {pruned}");
        verify_exact_inflation_invariant(&map);
        assert!(!map.is_measured_at(1.525, 0.025, 0.525));
        assert!(map.is_measured_at(1.525, 0.025, 0.025), "floor must stay");
        assert!(
            map.is_measured_at(-2.025, 0.025, 0.525),
            "unseen blind-spot wall must stay"
        );
    }

    // Blind-spot wall/corner with prior front known-free neighbors never erodes or cascades,
    // while a genuine ghost surrounded by post-hit free rays (even in L_MIN air) still prunes.
    #[test]
    fn blind_wall_never_erodes() {
        let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
        let origin = [0.025, 0.025, 0.525];

        // Pre-saturate air around the future ghost at (1.525, 0.025, 0.525) to L_MIN.
        let mut pre_sweep = Vec::new();
        push_pt(&mut pre_sweep, 2.825, 0.075, 0.525);
        push_pt(&mut pre_sweep, 2.825, -0.025, 0.525);
        push_pt(&mut pre_sweep, 2.825, 0.025, 0.575);
        for _ in 0..4 {
            map.update(origin, &pre_sweep);
        }

        // Scan hits a real corner wall at (-1.525, 0.025..0.125, 0.525) plus adjacent wall cells
        // so the corner cell gets >=2 orthogonal known-free neighbors from the same scan's rays,
        // and also hits a transient ghost at (1.525, 0.025, 0.525).
        let mut init = Vec::new();
        // Front-viewed L-corner behind/beside robot: rays to (-1.525, 0.025) and (-1.575, 0.075)
        // mark air in front (+X) and beside (-Y) of the corner known-free on this scan.
        push_pt(&mut init, -1.525, 0.025, 0.525);
        push_pt(&mut init, -1.575, 0.025, 0.525);
        push_pt(&mut init, -1.525, 0.075, 0.525);
        push_pt(&mut init, -1.575, 0.075, 0.525);
        push_pt(&mut init, -2.025, -0.025, 0.525); // ray passes (-1.525, -0.025) adjacent to corner
        // Ghost in front (plus an adjacent un-swept voxel that must not cascade-erode).
        push_pt(&mut init, 1.525, 0.025, 0.525);
        map.update(origin, &init);
        assert!(map.is_measured_at(-1.525, 0.025, 0.525));
        assert!(map.is_measured_at(1.525, 0.025, 0.525));

        // 20 subsequent scans only sweep in front (+X); the rear corner sits in a LiDAR blind spot.
        for i in 0..20 {
            map.update(origin, &pre_sweep);
            if i % 2 == 1 {
                let _ = map.prune_ray_adjacent_ghosts(10, 0.14, 4.5, origin);
            }
        }
        verify_exact_inflation_invariant(&map);
        // Genuine ghost in L_MIN air swept by newer rays must be pruned, and NOT marked known-free.
        assert!(!map.is_measured_at(1.525, 0.025, 0.525));
        let (glx, gly, glz) = map.world_to_logical(1.525, 0.025, 0.525).unwrap();
        let gp = map.phys_index(glx, gly, glz);
        assert!(
            !test_bit(&map.ray_free_bits, gp) && !test_bit(&map.known_free_bits, gp),
            "pruned ghost must not become known_free and cascade"
        );
        // All 4 corner/wall voxels in the blind spot must remain completely intact.
        for &(wx, wy) in &[
            (-1.525, 0.025),
            (-1.575, 0.025),
            (-1.525, 0.075),
            (-1.575, 0.075),
        ] {
            assert!(
                map.is_measured_at(wx, wy, 0.525),
                "blind-spot corner/wall voxel ({wx}, {wy}) must never erode"
            );
        }
    }

    // Ray-cleared column emits clear entry; column with a live obstacle is skipped.
    #[test]
    fn extract_clear_columns_respects_live_obs() {
        let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
        let origin = [0.025, 0.025, 0.525];
        let mut cloud = Vec::new();
        // Shoot rays across x in [0.4..2.4], y in [-0.2..0.2], z in [0.25..0.75] hitting a wall at x=3.0.
        for iy in -4..=4 {
            for iz in 4..=14 {
                push_pt(&mut cloud, 3.025, iy as f64 * 0.05 + 0.025, iz as f64 * 0.05 + 0.025);
            }
            for ix in 8..=36 {
                push_pt(&mut cloud, ix as f64 * 0.05 + 0.025, iy as f64 * 0.05 + 0.025, 0.025);
            }
        }
        // Live obstacle inside column gx=7, gy=0 (center (1.50, +0.10), y in [0.0, 0.20)).
        push_pt(&mut cloud, 1.50, 0.08, 0.45);
        map.update(origin, &cloud);

        let cols = map.extract_observed_clear_columns(0.20, origin, 4.0, 0.0, 0.65);
        assert!(
            cols.iter().any(|c| (c[0] - 1.1).abs() <= 0.15 && (c[1] - 0.1).abs() <= 0.05 && c[2].is_finite()),
            "expected open column around (1.1, 0.1) with observed floor"
        );
        assert!(
            !cols.iter().any(|c| (c[0] - 1.5).abs() <= 0.05 && (c[1] - 0.1).abs() <= 0.05),
            "column (1.5, 0.1) containing live obstacle must not be emitted as clear"
        );
    }

    // Fresh live obstacle columns are emitted while stale unrefreshed trails are skipped from
    // global pre-blocking yet remain measured in LocalObstacleMap.
    #[test]
    fn extract_live_cols_skips_stale() {
        let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
        let origin = [0.025, 0.025, 0.525];
        let mut init = Vec::new();
        // 3 obstacle hits in column (1.50, 0.10) at z=0.40..0.50.
        push_pt(&mut init, 1.48, 0.08, 0.42);
        push_pt(&mut init, 1.52, 0.08, 0.47);
        push_pt(&mut init, 1.52, 0.12, 0.52);
        map.update(origin, &init);

        let fresh = map.extract_live_obstacle_columns(0.20, origin, 4.0, 0.0, 0.75);
        assert_eq!(fresh.len(), 1, "fresh live obstacle column must be emitted");

        // Advance 31 scans looking elsewhere so the old obstacle is never re-hit (not ray-cleared).
        let mut other = Vec::new();
        push_pt(&mut other, -1.50, 0.08, 0.42);
        push_pt(&mut other, -1.52, 0.08, 0.47);
        for _ in 0..31 {
            map.update(origin, &other);
        }
        assert!(
            map.is_measured_at(1.48, 0.08, 0.42),
            "LocalObstacleMap must still retain blind-spot cell for local collision safety"
        );
        let after = map.extract_live_obstacle_columns(0.20, origin, 4.0, 0.0, 0.75);
        assert!(
            !after.iter().any(|c| (c[0] - 1.50).abs() <= 0.15 && (c[1] - 0.10).abs() <= 0.15),
            "stale unrefreshed obstacle must be excluded from global live overlay: {after:?}"
        );
        assert!(
            after.iter().any(|c| (c[0] - (-1.50)).abs() <= 0.15),
            "actively observed obstacle must still be emitted: {after:?}"
        );
    }

    // Saturated static walls (`L_MAX`, observed across multiple scans) stay in live global
    // columns after sliding behind a forward LiDAR FoV for >30 scans, until ray-cleared.
    #[test]
    fn extract_live_cols_keeps_saturated_wall() {
        let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
        let origin = [0.025, 0.025, 0.525];
        let mut wall = Vec::new();
        push_pt(&mut wall, 1.48, 0.08, 0.42);
        push_pt(&mut wall, 1.52, 0.08, 0.47);
        push_pt(&mut wall, 1.52, 0.12, 0.52);
        for _ in 0..10 {
            map.update(origin, &wall);
        }

        let mut other = Vec::new();
        push_pt(&mut other, -1.50, 0.08, 0.42);
        push_pt(&mut other, -1.52, 0.08, 0.47);
        for _ in 0..45 {
            map.update(origin, &other);
        }
        let after = map.extract_live_obstacle_columns(0.20, origin, 4.0, 0.0, 0.75);
        assert!(
            after.iter().any(|c| (c[0] - 1.50).abs() <= 0.15 && (c[1] - 0.10).abs() <= 0.15),
            "saturated static wall behind FoV must remain in global live columns: {after:?}"
        );
    }

    // Fresh wall-boundary hit survives 1 grazing ray miss (no 10 Hz edge flicker)
    // and clears cleanly on the 2nd consecutive clearing ray.
    #[test]
    fn wall_edge_survives_single_miss() {
        let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
        let origin = [0.025, 0.025, 0.525];
        let mut wall = Vec::new();
        push_pt(&mut wall, 2.025, 0.025, 0.525);
        map.update(origin, &wall);
        assert!(map.is_measured_at(2.025, 0.025, 0.525));

        let mut bg = Vec::new();
        push_pt(&mut bg, 4.525, 0.025, 0.525);
        map.update(origin, &bg);
        assert!(
            map.is_measured_at(2.025, 0.025, 0.525),
            "fresh wall boundary cell must survive 1 grazing miss"
        );
        map.update(origin, &bg);
        assert!(
            !map.is_measured_at(2.025, 0.025, 0.525),
            "cell must clear on the 2nd consecutive clearing ray"
        );
    }

    #[test]
    fn bench_20k_mid360_local_map() {
        let cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: 200,
            size_y: 200,
            size_z: 80,
            max_ray_range_m: 6.0,
            min_range_m: 0.22,
            inflation_radius_m: 0.35,
            inflate_z_min_m: -0.35,
            inflate_z_max_m: 0.15,
            roll_slide_m: 0.15,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let make_scan = |rx: f64, ped_x: f64| -> Vec<f32> {
            let mut cloud = Vec::with_capacity(20_000 * 4);
            // Realistic Mid-360 20,000-pt scan of a world-fixed warehouse corridor (y=+-2.4m,
            // floor z=0.0, racks/pillars at fixed world coords, open far end >6m, moving actor).
            // 1) 10,000 floor points quantized near world-fixed floor rays (2-3 pts/voxel).
            for i in 0..10_000 {
                let ring = (i / 250) as f64;
                let az = ((i % 250) as f64) * (std::f64::consts::TAU / 250.0);
                let r = 0.65 + (ring / 40.0) * 5.2;
                let wx = rx + r * az.cos();
                let wy = (r * az.sin()).clamp(-2.35, 2.35);
                // Snap slightly to world floor grid so adjacent rays hit consistent voxels
                let px = (wx * 40.0).round() * 0.025 + ((i & 1) as f64) * 0.005;
                let py = (wy * 40.0).round() * 0.025 + (((i >> 1) & 1) as f64) * 0.005;
                push_pt(&mut cloud, px, py, 0.01);
            }
            // 2) 6,500 world-fixed wall & rack points (consecutive points along vertical columns)
            for i in 0..6_500 {
                let col = i / 25;
                let row = i % 25;
                let side = if col % 2 == 0 { 1.0 } else { -1.0 };
                let x_slot = ((rx / 0.08).floor() as i32) - 45 + (col / 2) as i32;
                let wx = x_slot as f64 * 0.08 + ((row & 1) as f64) * 0.01;
                let wy = side * 2.40 + ((row % 3) as f64) * 0.005;
                let wz = 0.12 + (row as f64) * 0.065;
                push_pt(&mut cloud, wx, wy, wz);
            }
            // 3) 2,500 far corridor returns (>6m) exercising far_targets clipping & dedup
            for i in 0..2_500 {
                let az = ((i % 250) as f64) * (std::f64::consts::TAU / 250.0);
                let r = 6.4 + ((i / 250) as f64) * 0.25;
                let z = 0.25 + ((i / 250) as f64) * 0.15;
                push_pt(&mut cloud, rx + r * az.cos(), r * az.sin(), z);
            }
            // 4) 1,000 points on a moving pedestrian box
            for i in 0..1_000 {
                let dx = ((i % 10) as f64 - 5.0) * 0.025;
                let dy = (((i / 10) % 10) as f64 - 5.0) * 0.025;
                let dz = 0.20 + ((i / 100) as f64) * 0.12;
                push_pt(&mut cloud, ped_x + dx, 0.35 + dy, dz);
            }
            cloud
        };

        let mut inf = vec![0u8; map.meta().bitmap_bytes];
        let mut meas = vec![0u8; map.meta().bitmap_bytes];
        let mut free = vec![0u8; map.meta().bitmap_bytes];

        for f in 0..5 {
            let rx = f as f64 * 0.08;
            let cloud = make_scan(rx, 2.5 + f as f64 * 0.10);
            map.update([rx, 0.0, 0.55], &cloud);
        }

        let frames = 20usize;
        let mut update_us = 0.0;
        let mut prune_us = 0.0;
        let mut pack_inf_us = 0.0;
        let mut pack_meas_us = 0.0;
        let mut pack_free_us = 0.0;
        for f in 0..frames {
            let rx = (f + 5) as f64 * 0.08;
            let ped_x = 3.0 + f as f64 * 0.10;
            let cloud = make_scan(rx, ped_x);
            let origin = [rx, 0.0, 0.55];
            let t0 = Instant::now();
            map.update(origin, &cloud);
            let t1 = Instant::now();
            if f % 2 == 0 {
                let _ = map.prune_ray_adjacent_ghosts(10, 0.14, 6.0, origin);
            }
            let t2 = Instant::now();
            map.pack_inflated(&mut inf);
            let t3 = Instant::now();
            map.pack_measured(&mut meas);
            let t4 = Instant::now();
            map.pack_known_free(&mut free);
            let t5 = Instant::now();
            update_us += (t1 - t0).as_secs_f64() * 1e6;
            prune_us += (t2 - t1).as_secs_f64() * 1e6;
            pack_inf_us += (t3 - t2).as_secs_f64() * 1e6;
            pack_meas_us += (t4 - t3).as_secs_f64() * 1e6;
            pack_free_us += (t5 - t4).as_secs_f64() * 1e6;
        }
        let nf = frames as f64;
        eprintln!(
            "[local_map 20k 200x200x80] update={:.1}us prune/2={:.1}us pack_inf={:.1}us pack_meas={:.1}us pack_free={:.1}us | occ={} inf={} free={}",
            update_us / nf,
            prune_us / nf,
            pack_inf_us / nf,
            pack_meas_us / nf,
            pack_free_us / nf,
            map.occupied_count,
            map.meta().inflated_cells,
            map.known_free_count,
        );
        // Nearest-endpoint dedup + grazing pullback + ~0.9 s static lock-in preserve real
        // floor/wall structure while letting transient moving-pedestrian wakes clear.
        assert!(map.occupied_count > 10_000, "expected dense floor/wall occupancy, got {}", map.occupied_count);
        assert!(map.meta().inflated_cells > 100_000, "expected inflated cells > 100k");
    }

    // clear_occupied_box must zero negative log_odds (-5) on cleared occupied cells so rolling
    // eviction never leaks non-zero log_odds into newly wrapped space.
    #[test]
    fn clear_occupied_box_resets_negative_log_odds_invariant() {
        let cfg = LocalMapConfig {
            resolution_m: 0.10,
            size_x: 24,
            size_y: 24,
            size_z: 16,
            max_ray_range_m: 3.0,
            min_range_m: 0.10,
            inflation_radius_m: 0.10,
            inflate_z_min_m: -0.20,
            inflate_z_max_m: 0.10,
            roll_slide_m: 0.0,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let origin = [0.05, 0.05, 0.45];
        let mut bg = Vec::new();
        push_pt(&mut bg, 1.05, 0.05, 0.45);
        for _ in 0..5 {
            map.update(origin, &bg);
        }
        let mut hit = Vec::new();
        push_pt(&mut hit, 0.55, 0.05, 0.45);
        map.update(origin, &hit);
        let (lx, ly, lz) = map.world_to_logical(0.55, 0.05, 0.45).unwrap();
        let p = map.phys_index(lx, ly, lz);
        assert_eq!(map.log_odds[p], L_MIN + L_HIT);
        assert!(map.is_measured_at(0.55, 0.05, 0.45));

        let cleared = map.clear_occupied_box([0.50, 0.0, 0.40], [0.60, 0.10, 0.50]);
        assert_eq!(cleared, 1);
        assert!(!map.is_measured_at(0.55, 0.05, 0.45));
        assert_eq!(map.log_odds[p], 0, "cleared -5 occupied cell must reset log_odds to 0");

        // Roll across wrap and verify the eviction invariant holds everywhere.
        for step in 1..=6 {
            map.update([0.05 + step as f64 * 0.40, 0.05, 0.45], &[]);
            for idx in 0..map.log_odds.len() {
                if map.log_odds[idx] != 0 {
                    assert!(
                        test_bit(&map.occupied_bits, idx) || test_bit(&map.ray_free_bits, idx),
                        "eviction invariant broken at phys={idx} log_odds={}",
                        map.log_odds[idx]
                    );
                }
            }
        }
        verify_exact_inflation_invariant(&map);
    }

    // Thin vertical poles with vertical occupancy support stay intact during ghost pruning,
    // while isolated speckles and 1-hit free-air dynamic wakes still prune cleanly.
    #[test]
    fn prune_ghosts_preserves_thin_vertical_pole() {
        let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
        let origin = [0.025, 0.025, 0.525];

        // Pre-saturate air around the future dynamic wake at (1.525, -0.525) to L_MIN.
        let mut pre = Vec::new();
        for iz in 0..4 {
            let tz = 0.425 + iz as f64 * 0.05;
            push_pt(
                &mut pre,
                origin[0] + 2.0 * (1.525 - origin[0]),
                origin[1] + 2.0 * (-0.525 - origin[1]),
                origin[2] + 2.0 * (tz - origin[2]),
            );
        }
        for _ in 0..4 {
            map.update(origin, &pre);
        }

        // Hit a thin 1-voxel vertical pole at (1.525, 0.025), an isolated speckle at (1.525, 0.525),
        // and a 1-hit vertical dynamic wake in known-free air at (1.525, -0.525).
        let mut pole_scan = Vec::new();
        for iz in 0..6 {
            push_pt(&mut pole_scan, 1.525, 0.025, 0.375 + iz as f64 * 0.05);
        }
        map.update(origin, &pole_scan);
        let mut full_scan = pole_scan;
        push_pt(&mut full_scan, 1.525, 0.525, 0.525);
        for iz in 0..3 {
            push_pt(&mut full_scan, 1.525, -0.525, 0.475 + iz as f64 * 0.05);
        }
        map.update(origin, &full_scan);

        // Shoot rays past all three on both Y sides for 10 scans without hitting them.
        let mut sweep = Vec::new();
        for &y_base in &[0.025_f64, 0.525, -0.525] {
            for &dy in &[-0.05_f64, 0.05] {
                for iz in 0..6 {
                    let tz = 0.375 + iz as f64 * 0.05;
                    push_pt(
                        &mut sweep,
                        origin[0] + 2.0 * (1.525 - origin[0]),
                        origin[1] + 2.0 * (y_base + dy - origin[1]),
                        origin[2] + 2.0 * (tz - origin[2]),
                    );
                }
            }
        }
        for _ in 0..10 {
            map.update(origin, &sweep);
        }

        let pruned = map.prune_ray_adjacent_ghosts(10, 0.14, 4.5, origin);
        assert!(pruned >= 2, "speckle and 1-hit wake should prune, got {pruned}");
        verify_exact_inflation_invariant(&map);
        assert!(
            map.is_measured_at(1.525, 0.025, 0.525),
            "thin vertical pole must be protected from ghost pruning"
        );
        assert!(
            !map.is_measured_at(1.525, 0.525, 0.525),
            "isolated floating speckle must still prune"
        );
        assert!(
            !map.is_measured_at(1.525, -0.525, 0.525),
            "1-hit free-air dynamic wake must still prune"
        );

        // A 1-hit vertical smear into unvisited space (log_odds == L_HIT) must also prune.
        let mut smear_map = LocalObstacleMap::new(ground_mode_config()).unwrap();
        let mut smear_scan = Vec::new();
        for iz in 0..4 {
            push_pt(&mut smear_scan, 1.525, 0.025, 0.425 + iz as f64 * 0.05);
        }
        smear_map.update(origin, &smear_scan);
        assert!(smear_map.is_measured_at(1.525, 0.025, 0.475));
        for _ in 0..10 {
            smear_map.update(origin, &sweep);
        }
        let smear_pruned = smear_map.prune_ray_adjacent_ghosts(10, 0.14, 4.5, origin);
        assert!(smear_pruned >= 2, "1-hit unvisited vertical smear should prune, got {smear_pruned}");
        assert!(!smear_map.is_measured_at(1.525, 0.025, 0.475));
    }

    // Ascending stairs ahead are suppressed from live obstacle columns while a >=0.25 m box stays.
    #[test]
    fn extract_live_cols_skips_ascending_stairs_keeps_box() {
        let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
        let origin = [0.025, 0.025, 0.525];
        let mut cloud = Vec::new();
        for ix in 8..=16 {
            for iy in -4..=4 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.02);
            }
        }
        for step in 1..=4 {
            let x0 = 0.80 + (step - 1) as f64 * 0.30;
            let z = step as f64 * 0.17;
            for ix in 0..6 {
                for iy in -4..=4 {
                    push_pt(&mut cloud, x0 + ix as f64 * 0.05, iy as f64 * 0.05, z);
                }
            }
        }
        // Real 0.35 m tall box sitting beside the stairs at x in [1.0, 1.3], y in [0.8, 1.1].
        for ix in 20..=26 {
            for iy in 16..=22 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.02);
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.27);
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.37);
            }
        }
        map.update(origin, &cloud);
        let cols = map.extract_live_obstacle_columns(0.20, origin, 4.0, 0.0, 0.85);
        assert!(
            !cols.iter().any(|c| c[1].abs() <= 0.35),
            "ascending stair treads must not be reported as blocking obstacle columns: {cols:?}"
        );
        assert!(
            cols.iter().any(|c| (c[0] - 1.10).abs() <= 0.25 && (c[1] - 0.90).abs() <= 0.25),
            "real 0.35 m box must still be reported: {cols:?}"
        );
    }

    // Passing rays on both sides of a multi-voxel thin vertical pole must not erase the pole.
    #[test]
    fn thin_pole_survives_side_rays() {
        let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
        let origin = [0.025, 0.025, 0.525];
        let mut init = Vec::new();
        for iz in 0..=8 {
            push_pt(&mut init, 1.525, 0.025, 0.225 + iz as f64 * 0.05);
        }
        map.update(origin, &init);
        let mut sweep = Vec::new();
        push_pt(&mut sweep, 2.825, 0.075, 0.425);
        push_pt(&mut sweep, 2.825, -0.025, 0.425);
        for _ in 0..12 {
            map.update(origin, &sweep);
        }
        let _ = map.prune_ray_adjacent_ghosts(10, 0.14, 4.5, origin);
        assert!(
            map.is_measured_at(1.525, 0.025, 0.425),
            "connected thin pole voxel must not be pruned by adjacent rays"
        );
    }

    // Rays sweeping only under an overhang must report only the observed lower Z band.
    #[test]
    fn clear_columns_bound_z_to_rays() {
        let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
        let origin = [0.025, 0.025, 0.30];
        let mut cloud = Vec::new();
        for iy in -4..=4 {
            for iz in 0..=2 {
                push_pt(&mut cloud, 2.5, iy as f64 * 0.05, 0.25 + iz as f64 * 0.05);
            }
        }
        map.update(origin, &cloud);
        let cols = map.extract_observed_clear_columns(0.20, origin, 2.2, 0.0, 0.60);
        assert!(!cols.is_empty(), "expected lower-band clear columns");
        for c in &cols {
            assert!(
                c[4] <= 0.45,
                "clear_max_z={} exceeded ray-covered lower band (unobserved overhang risk)",
                c[4]
            );
        }
    }

    #[test]
    fn overlay_points_matches_inflation() {
        let mut cfg = ground_mode_config();
        cfg.roll_slide_m = 0.05;
        let mut direct_map = LocalObstacleMap::new(cfg).unwrap();
        let mut direct_cloud = Vec::new();
        push_pt(&mut direct_cloud, 1.23, -0.47, 0.32);
        let direct_meta = direct_map.update([0.0, 0.0, 0.45], &direct_cloud);
        let mut expected_inf = vec![0u8; direct_meta.bitmap_bytes];
        let mut expected_meas = vec![0u8; direct_meta.bitmap_bytes];
        direct_map.pack_inflated(&mut expected_inf);
        direct_map.pack_measured(&mut expected_meas);

        let mut base_map = LocalObstacleMap::new(cfg).unwrap();
        let base_meta = base_map.update([0.0, 0.0, 0.45], &[]);
        let log_odds_before = base_map.log_odds.clone();
        let known_free_before = base_map.known_free_bits.clone();
        let occ_before = base_map.occupied_count;

        let mut overlay_inf = vec![0u8; base_meta.bitmap_bytes];
        let mut overlay_meas = vec![0u8; base_meta.bitmap_bytes];
        base_map.pack_inflated(&mut overlay_inf);
        base_map.pack_measured(&mut overlay_meas);

        let added = base_map.overlay_points(
            &[[1.23, -0.47, 0.32], [f64::NAN, 0.0, 0.3]],
            &mut overlay_inf,
            &mut overlay_meas,
        );
        assert_eq!(added, 1);
        assert_eq!(overlay_meas, expected_meas);
        assert_eq!(overlay_inf, expected_inf);
        assert_eq!(base_map.occupied_count, occ_before);
        assert_eq!(base_map.log_odds, log_odds_before);
        assert_eq!(base_map.known_free_bits, known_free_before);
    }

    // Exact (22, 2, 0) diagonal corner must not mark untraversed (11, 0, 0) free.
    #[test]
    fn dda_exact_corner_no_false_free() {
        let mut map = LocalObstacleMap::new(raw_cfg(0.0625, 64, 32, 16)).unwrap();
        let cloud = [1.375_f32, 0.125, 0.0, 0.0];
        map.update([0.0, 0.0, 0.0], &cloud);
        let is_free = |ix: i32, iy: i32, iz: i32| {
            let (lx, ly, lz) = map
                .world_to_logical(
                    (ix as f64 + 0.5) * 0.0625,
                    (iy as f64 + 0.5) * 0.0625,
                    (iz as f64 + 0.5) * 0.0625,
                )
                .unwrap();
            test_bit(&map.ray_free_bits, map.phys_index(lx, ly, lz))
        };
        assert!(is_free(10, 0, 0), "(10,0,0) should be free");
        assert!(is_free(11, 1, 0), "(11,1,0) should be free");
        assert!(!is_free(11, 0, 0), "(11,0,0) must not be marked free on exact corner");
    }

    // Near-corner ray (0, 2^-48, 0) -> (1, 1, 0) at res=0.5 must visit (0, 1, 0).
    #[test]
    fn dda_near_corner_visits_distinct_cell() {
        let mut map = LocalObstacleMap::new(raw_cfg(0.5, 16, 16, 8)).unwrap();
        let cloud = [1.0_f32, 1.0, 0.0, 0.0];
        map.update([0.0, 2.0_f64.powi(-48), 0.0], &cloud);
        let (lx, ly, lz) = map.world_to_logical(0.25, 0.75, 0.25).unwrap();
        assert!(
            test_bit(&map.ray_free_bits, map.phys_index(lx, ly, lz)),
            "(0,1,0) must be marked free when Y crosses before X by > 4*eps"
        );
    }

    // Ghost pruning must collect all 6 neighbor directions even after X bits set.
    #[test]
    fn ghost_prune_collects_y_after_x_cleared() {
        let mut map = LocalObstacleMap::new(raw_cfg(0.125, 32, 32, 32)).unwrap();
        let c = [0.0625, 0.0625, 0.0625];
        map.update([0.0625, 0.0625, 0.5625], &[c[0] as f32, c[1] as f32, c[2] as f32, 0.0]);
        assert!(map.is_measured_at(c[0], c[1], c[2]));
        map.update([-0.0625, 0.0625, 0.0625], &[-0.0625, 0.0625, 0.5625, 0.0]);
        map.update([0.1875, 0.0625, 0.0625], &[0.1875, 0.0625, 0.5625, 0.0]);
        map.update(
            [0.0625, 0.0625, 0.5625],
            &[-0.0625, 0.0625, 0.0625, 0.0, 0.1875, 0.0625, 0.0625, 0.0],
        );
        map.clear_occupied_box([-0.0625, 0.0625, 0.0625], [-0.0625, 0.0625, 0.0625]);
        map.clear_occupied_box([0.1875, 0.0625, 0.0625], [0.1875, 0.0625, 0.0625]);
        map.update([0.0625, -0.0625, 0.0625], &[0.0625, -0.0625, 0.5625, 0.0]);
        map.update([0.0625, 0.1875, 0.0625], &[0.0625, 0.1875, 0.5625, 0.0]);

        let pruned = map.prune_ray_adjacent_ghosts(1, 0.0, 2.0, c);
        assert_eq!(pruned, 1, "C must be pruned using live -Y/+Y free neighbors");
        assert!(!map.is_measured_at(c[0], c[1], c[2]));
    }

    // Transient dynamic wake clearing removes single-hit ghosts while preserving saturated walls.
    #[test]
    fn transient_clear_keeps_walls() {
        let cfg = LocalMapConfig {
            resolution_m: 0.10,
            size_x: 40,
            size_y: 40,
            size_z: 24,
            max_ray_range_m: 4.0,
            min_range_m: 0.0,
            inflation_radius_m: 0.0,
            inflate_z_min_m: 0.0,
            inflate_z_max_m: 0.0,
            roll_slide_m: 0.0,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let wall = [1.05_f32, 0.55, 0.45, 0.0];
        let ghost = [1.05_f32, 0.25, 0.45, 0.0];
        // Confirm static wall to L_MAX over ~1.0 s (10 scans at 10 Hz).
        for _ in 0..10 {
            map.update([0.0, 0.0, 0.45], &wall);
        }
        // Single-hit transient pedestrian cell adjacent to wall.
        map.update([0.0, 0.0, 0.45], &ghost);
        assert!(map.is_measured_at(1.05, 0.55, 0.45));
        assert!(map.is_measured_at(1.05, 0.25, 0.45));

        let cleared = map.clear_transient_occupied_box([0.95, 0.15, 0.35], [1.15, 0.65, 0.55]);
        assert_eq!(cleared, 1, "only transient ghost cell should clear");
        assert!(map.is_measured_at(1.05, 0.55, 0.45), "saturated static wall must survive wake clear");
        assert!(!map.is_measured_at(1.05, 0.25, 0.45), "transient ghost must be cleared");
    }

    // Verify 224-wide 4-word ring pack/unpack across non-byte-aligned shifts + batched overlay_points.
    #[test]
    fn pack_224_and_overlay_exact() {
        let cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: 224,
            size_y: 224,
            size_z: 32,
            max_ray_range_m: 4.0,
            min_range_m: 0.15,
            inflation_radius_m: 0.25,
            inflate_z_min_m: -0.15,
            inflate_z_max_m: 0.15,
            roll_slide_m: 0.0,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        // Roll across multiple unaligned rx/ry offsets (1, 3, 7, 13, 33, 67 cells).
        let pts_scan: Vec<f32> = vec![
            1.22, 0.13, 0.42, 0.0,
            -0.83, 1.44, 0.37, 0.0,
            2.11, -0.77, 0.52, 0.0,
        ];
        for step in 0..8 {
            let ox = step as f64 * 0.15 + 0.05 * (step % 3) as f64;
            let oy = step as f64 * 0.10;
            map.update([ox, oy, 0.40], &pts_scan);
        }
        let meta = map.meta();
        let mut inf = vec![0u8; meta.bitmap_bytes];
        let mut meas = vec![0u8; meta.bitmap_bytes];
        let mut kf = vec![0u8; meta.bitmap_bytes];
        map.pack_inflated(&mut inf);
        map.pack_measured(&mut meas);
        map.pack_known_free(&mut kf);
        let bit_at = |buf: &[u8], lx: usize, ly: usize, lz: usize| -> bool {
            let lin = (lz * 224 + ly) * 224 + lx;
            (buf[lin >> 3] & (1u8 << (lin & 7))) != 0
        };
        for p in pts_scan.chunks_exact(4) {
            if let Some((lx, ly, lz)) = map.world_to_logical(p[0] as f64, p[1] as f64, p[2] as f64) {
                assert_eq!(bit_at(&meas, lx, ly, lz), map.is_measured_at(p[0] as f64, p[1] as f64, p[2] as f64));
                assert!(bit_at(&inf, lx, ly, lz), "occupied voxel must be inflated in 224-wide pack");
            }
        }
        // Verify batched SWAR overlay_points (>= 8 pts) matches single-point scalar overlay bit-for-bit.
        let ov_pts: Vec<[f64; 3]> = (0..40)
            .map(|i| [1.5 + (i % 10) as f64 * 0.07, -0.3 + (i / 10) as f64 * 0.14, 0.25 + (i % 5) as f64 * 0.10])
            .collect();
        let mut inf_batch = inf.clone();
        let mut meas_batch = meas.clone();
        let added_batch = map.overlay_points(&ov_pts, &mut inf_batch, &mut meas_batch);
        let mut inf_ref = inf.clone();
        let mut meas_ref = meas.clone();
        let mut added_ref = 0usize;
        for p in &ov_pts {
            added_ref += map.overlay_points(&[*p], &mut inf_ref, &mut meas_ref);
        }
        assert_eq!(added_batch, added_ref);
        assert_eq!(meas_batch, meas_ref, "batched overlay measured bitmap mismatch");
        assert_eq!(inf_batch, inf_ref, "batched overlay inflated bitmap mismatch");

        // Compare 220x220x60 vs 224x224x60 across repeated rolling stair updates + negative overlay.
        let mut stair_pts = Vec::new();
        let floor_z = |x: f64| -> f64 {
            if x < 0.80 {
                0.0
            } else if x >= 2.20 {
                6.0 * 0.16
            } else {
                (((x - 0.80) / 0.28).floor() as usize + 1) as f64 * 0.16
            }
        };
        let mut prev_z = 0.0_f64;
        for ix in -12..=72 {
            let x = ix as f64 * 0.05;
            let z = floor_z(x);
            for iy in -24..=24 {
                let y = iy as f64 * 0.05;
                stair_pts.extend_from_slice(&[x as f32, y as f32, z as f32, 0.0]);
                if z > prev_z + 0.01 {
                    let mut rz = prev_z;
                    while rz < z {
                        stair_pts.extend_from_slice(&[x as f32, y as f32, rz as f32, 0.0]);
                        rz += 0.05;
                    }
                }
            }
            prev_z = z;
        }
        let mk = |sxy: usize| {
            LocalObstacleMap::new(LocalMapConfig {
                resolution_m: 0.05,
                size_x: sxy,
                size_y: sxy,
                size_z: 60,
                max_ray_range_m: 5.0,
                min_range_m: 0.20,
                inflation_radius_m: 0.25,
                inflate_z_min_m: -0.25,
                inflate_z_max_m: 0.10,
                roll_slide_m: 0.15,
            })
            .unwrap()
        };
        let mut m220 = mk(220);
        let mut m224 = mk(224);
        for step in (0..=30).step_by(5) {
            let x = 0.20 + step as f64 * 0.045;
            let z = 0.5 * (floor_z(x + 0.19) + floor_z(x - 0.19)) + 0.35;
            m220.update([x, 0.0, z], &stair_pts);
            m224.update([x, 0.0, z], &stair_pts);
        }
        let meta220 = m220.meta();
        let meta224 = m224.meta();
        let mut inf220 = vec![0u8; meta220.bitmap_bytes];
        let mut meas220 = vec![0u8; meta220.bitmap_bytes];
        let mut inf224 = vec![0u8; meta224.bitmap_bytes];
        let mut meas224 = vec![0u8; meta224.bitmap_bytes];
        m220.pack_inflated(&mut inf220);
        m220.pack_measured(&mut meas220);
        m224.pack_inflated(&mut inf224);
        m224.pack_measured(&mut meas224);
        // Check packed bits of m224 match internal bitsets identically.
        let mut raw_mismatch = 0usize;
        for lz in 0..60 {
            for ly in 0..224 {
                for lx in 0..224 {
                    let lin = (lz * 224 + ly) * 224 + lx;
                    let p = m224.phys_index(lx, ly, lz);
                    let pm = (meas224[lin >> 3] & (1u8 << (lin & 7))) != 0;
                    let rm = test_bit(&m224.occupied_bits, p);
                    if pm != rm {
                        raw_mismatch += 1;
                    }
                }
            }
        }
        assert_eq!(raw_mismatch, 0, "m224 pack_measured diverged from occupied_bits");
        // Check world-coord equivalence between 220 and 224 BEFORE negative overlay.
        let mut pre_meas_diff = 0usize;
        let mut pre_inf_diff = 0usize;
        for iz in -10..=36 {
            let wz = iz as f64 * 0.05 + 0.025;
            for iy in -30..=30 {
                let wy = iy as f64 * 0.05 + 0.025;
                for ix in -20..=80 {
                    let wx = ix as f64 * 0.05 + 0.025;
                    let (l20, l24) = (
                        m220.world_to_logical(wx, wy, wz).unwrap(),
                        m224.world_to_logical(wx, wy, wz).unwrap(),
                    );
                    let lin20 = (l20.2 * 220 + l20.1) * 220 + l20.0;
                    let lin24 = (l24.2 * 224 + l24.1) * 224 + l24.0;
                    let a_m = (meas220[lin20 >> 3] & (1u8 << (lin20 & 7))) != 0;
                    let b_m = (meas224[lin24 >> 3] & (1u8 << (lin24 & 7))) != 0;
                    let a_i = (inf220[lin20 >> 3] & (1u8 << (lin20 & 7))) != 0;
                    let b_i = (inf224[lin24 >> 3] & (1u8 << (lin24 & 7))) != 0;
                    if a_m != b_m {
                        pre_meas_diff += 1;
                    }
                    if a_i != b_i {
                        pre_inf_diff += 1;
                    }
                }
            }
        }
        assert_eq!(
            (pre_meas_diff, pre_inf_diff),
            (0, 0),
            "220 vs 224 diverged BEFORE negative overlay: meas={pre_meas_diff} inf={pre_inf_diff}"
        );
        // Verify batched SWAR overlay_points matches scalar overlay on sx=220 (half-byte rows) too.
        let mut inf220_b = inf220.clone();
        let mut meas220_b = meas220.clone();
        let mut inf220_s = inf220.clone();
        let mut meas220_s = meas220.clone();
        let add220_b = m220.overlay_points(&ov_pts, &mut inf220_b, &mut meas220_b);
        let mut add220_s = 0usize;
        for p in &ov_pts {
            add220_s += m220.overlay_points(&[*p], &mut inf220_s, &mut meas220_s);
        }
        assert_eq!(add220_b, add220_s);
        assert_eq!(meas220_b, meas220_s, "sx=220 batched overlay measured mismatch");
        assert_eq!(inf220_b, inf220_s, "sx=220 batched overlay inflated mismatch");

        // Deferred box clear flushes cleanly on next update() and maintains exact inflation invariants.
        let mut dmap = LocalObstacleMap::new(raw_cfg(0.10, 40, 40, 24)).unwrap();
        let wall = [1.05_f32, 0.55, 0.45, 0.0];
        let ghost = [1.05_f32, 0.25, 0.45, 0.0];
        for _ in 0..10 {
            dmap.update([0.0, 0.0, 0.45], &wall);
        }
        dmap.update([0.0, 0.0, 0.45], &ghost);
        assert_eq!(dmap.clear_transient_occupied_box_deferred([0.95, 0.15, 0.35], [1.15, 0.65, 0.55]), 1);
        dmap.update([0.0, 0.0, 0.45], &[]);
        verify_exact_inflation_invariant(&dmap);
        assert!(dmap.is_measured_at(1.05, 0.55, 0.45));
        assert!(!dmap.is_measured_at(1.05, 0.25, 0.45));
        assert_eq!(dmap.clear_occupied_box_deferred([0.95, 0.45, 0.35], [1.15, 0.65, 0.55]), 1);
        dmap.update([0.0, 0.0, 0.45], &[]);
        verify_exact_inflation_invariant(&dmap);
        assert!(!dmap.is_measured_at(1.05, 0.55, 0.45));
    }

    // With min_hits=2, an isolated 1-voxel glint waits for a 2nd hit while adjacent solid
    // voxels confirm immediately on frame 1.
    #[test]
    fn min_hits_defers_isolated_glint() {
        let mut map = LocalObstacleMap::new(raw_cfg(0.05, 80, 80, 40)).unwrap();
        map.set_min_hits(2);
        // Frame 1: isolated glint at (1.52, 0.02, 0.42) + 2-voxel wall at (1.52, 0.52..0.57, 0.42)
        // + diagonal uphill slope/stair pair above sensor_z at (1.52..1.57, -0.52, 0.62..0.67).
        let frame1 = [
            1.52_f32, 0.02, 0.42, 0.0,
            1.52, 0.52, 0.42, 0.0,
            1.52, 0.57, 0.42, 0.0,
            1.52, -0.52, 0.62, 0.0,
            1.57, -0.52, 0.67, 0.0,
        ];
        map.update([0.0, 0.0, 0.42], &frame1);
        assert!(!map.is_measured_at(1.52, 0.02, 0.42), "isolated 1-hit glint must defer");
        assert!(map.is_measured_at(1.52, 0.52, 0.42), "multi-voxel obstacle must confirm on frame 1");
        assert!(map.is_measured_at(1.52, 0.57, 0.42), "multi-voxel obstacle must confirm on frame 1");
        assert!(map.is_measured_at(1.52, -0.52, 0.62), "diagonal uphill tread must confirm on frame 1");
        assert!(map.is_measured_at(1.57, -0.52, 0.67), "diagonal uphill tread must confirm on frame 1");
        verify_exact_inflation_invariant(&map);

        // Frame 2: same isolated voxel hit a 2nd time confirms immediately.
        let frame2 = [1.52_f32, 0.02, 0.42, 0.0];
        map.update([0.0, 0.0, 0.42], &frame2);
        assert!(map.is_measured_at(1.52, 0.02, 0.42), "2nd hit must confirm isolated voxel");
        verify_exact_inflation_invariant(&map);
    }

    // Parallel ring eviction must clear deferred 1-hit log_odds on slices with !has_occ && !has_kf.
    #[test]
    fn parallel_evict_clears_deferred() {
        let cfg = LocalMapConfig {
            min_range_m: 0.10,
            max_ray_range_m: 3.0,
            roll_slide_m: 0.05,
            ..raw_cfg(0.05, 64, 64, 32)
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        map.set_min_hits(2);
        // Vertical ray puts a deferred 1-hit on an upper Z-slice that has zero occ and zero kf.
        let origin = [0.025, 0.025, 0.025];
        let pt = [0.025_f32, 0.025, 0.425, 0.0];
        map.update(origin, &pt);
        let (lx, ly, lz) = map.world_to_logical(0.025, 0.025, 0.425).unwrap();
        let pz = wrap_add(map.ring[2], lz, map.sz);
        let p = map.phys_index(lx, ly, lz);
        assert_eq!(map.z_occ_counts[pz], 0);
        assert!(!map.z_has_kf[pz]);
        assert!(map.log_odds[p] > 0, "expected deferred 1-hit log_odds > 0");

        // Exercise evict_slices_parallel directly (immune to test-runner pool contention).
        let sx = map.sx;
        let px_evict = wrap_add(map.ring[0], lx, sx);
        let sy = map.sy;
        map.evict_slices_parallel(
            true,
            |lo_s, occ_s, kf_s, sat_s, z_base, has_occ, has_kf, shards, occ_dec, kf_dec| {
                for py in 0..sy {
                    evict_slice_range(
                        lo_s, occ_s, kf_s, sat_s, py * sx + px_evict, 1, z_base, has_occ, has_kf,
                        true, shards, occ_dec, kf_dec,
                    );
                }
            },
        );
        assert_eq!(map.log_odds[p], 0, "parallel eviction leaked deferred 1-hit log_odds");

        // Also verify full roll_axis_x wrap leaves wrapped physical voxel clean.
        map.update(origin, &pt);
        assert!(map.log_odds[p] > 0);
        map.update([origin[0] + 2.0, origin[1], origin[2]], &[]);
        assert_eq!(map.log_odds[p], 0, "roll_axis_x leaked deferred 1-hit log_odds");
        verify_exact_inflation_invariant(&map);
    }

    // Masked live obstacle extraction preserves uphill/downhill >=10 deg ramp obstacles.
    #[test]
    fn masked_cols_keep_ramp_obstacles() {
        let cfg = LocalMapConfig {
            min_range_m: 0.10,
            max_ray_range_m: 5.0,
            roll_slide_m: 0.50,
            ..raw_cfg(0.08, 80, 80, 64)
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let origin = [0.0, 0.0, 0.40];
        let mut cloud = Vec::new();
        // Uphill ramp obstacle at x=2.0, z=1.10..1.42 (+1.1 m above ground_z=0.0)
        // and downhill ramp obstacle at x=-2.0, z=-1.30..-0.98 (-1.1 m below ground_z=0.0).
        for k in 0..5 {
            push_pt(&mut cloud, 2.04, 0.04, 1.08 + k as f64 * 0.08);
            push_pt(&mut cloud, -2.04, 0.04, -1.32 + k as f64 * 0.08);
        }
        let meta = map.update(origin, &cloud);
        let mut obs_mask = vec![0u8; meta.bitmap_bytes];
        map.pack_measured(&mut obs_mask);

        let unmasked = map.extract_live_obstacle_columns_masked(0.20, origin, 4.0, 0.0, 0.75, None);
        assert!(unmasked.is_empty(), "flat unmasked band should exclude +-1.2 m ramp obstacles");

        let masked = map.extract_live_obstacle_columns_masked(
            0.20, origin, 4.0, 0.0, 0.75, Some(&obs_mask),
        );
        assert!(masked.iter().any(|c| c[0] > 1.8 && c[2] > 0.9), "missing uphill ramp obstacle: {masked:?}");
        assert!(masked.iter().any(|c| c[0] < -1.8 && c[3] < -0.9), "missing downhill ramp obstacle: {masked:?}");
    }

    // At large +-500 m coordinates and 8 cm resolution, ingest, lookup, and box-clear agree on exact voxels.
    #[test]
    fn cell_floor_matches_at_500m() {
        let cfg = LocalMapConfig {
            min_range_m: 0.10,
            max_ray_range_m: 4.0,
            roll_slide_m: 0.40,
            ..raw_cfg(0.08, 64, 64, 32)
        };
        for target_x in [500.0_f64, -500.0_f64] {
            let mut map = LocalObstacleMap::new(cfg).unwrap();
            let origin = [target_x - 1.0, 0.04, 0.44];
            let mut cloud = Vec::new();
            push_pt(&mut cloud, target_x, 0.04, 0.44);
            map.update(origin, &cloud);
            assert!(
                map.is_measured_at(target_x, 0.04, 0.44),
                "ingest and world_to_logical disagreed at x={target_x}"
            );
            let cleared = map.clear_occupied_box(
                [target_x, 0.04, 0.44],
                [target_x, 0.04, 0.44],
            );
            assert_eq!(cleared, 1, "clear_occupied_box missed voxel at x={target_x}");
            assert!(!map.is_measured_at(target_x, 0.04, 0.44));
        }
    }

    // Verify `pack_z_cols_u128` matches `pack_measured`/`pack_known_free` + `build_z_cols_u128`
    // bit-for-bit across fast-path widths (200/220/224), generic widths (80), and odd widths (13)
    // including after multi-axis ring rolling, while keeping inflation lazy until read.
    #[test]
    fn pack_z_cols_u128_parity_and_lazy_inflation() {
        use lingtu_nav_geom::scan_grid::build_z_cols_u128;

        let cases = [
            (200usize, 40usize, 32usize, 0.08_f64),
            (220, 32, 24, 0.08),
            (224, 32, 24, 0.08),
            (80, 24, 20, 0.10),
            (13, 7, 12, 0.10),
        ];
        for (sx, sy, sz, res) in cases {
            let cfg = LocalMapConfig {
                resolution_m: res,
                size_x: sx,
                size_y: sy,
                size_z: sz,
                max_ray_range_m: 4.0,
                min_range_m: 0.05,
                inflation_radius_m: 0.20,
                inflate_z_min_m: -0.20,
                inflate_z_max_m: 0.10,
                roll_slide_m: 0.0,
            };
            let mut map = LocalObstacleMap::new(cfg).unwrap();
            let mut cloud = Vec::new();
            for i in 0..30 {
                let fx = -0.45 + (i % 10) as f64 * 0.13;
                let fy = -0.25 + (i / 10) as f64 * 0.21;
                let fz = 0.05 + (i % 5) as f64 * 0.12;
                push_pt(&mut cloud, fx, fy, fz);
            }
            // Add steep downward hits so drop-evidence kf_cols is populated during parity checks.
            push_pt(&mut cloud, 0.35, 0.05, -0.35);
            push_pt(&mut cloud, -0.35, 0.15, -0.35);
            let meta0 = map.update([0.05, 0.05, 0.25], &cloud);
            // Lazy inflation: update() alone must NOT run 2D SWAR disk dilation yet.
            assert_eq!(meta0.inflated_cells, 0, "update() must defer 2D inflation lazily");

            let mut meas_cols = Vec::new();
            let mut kf_cols = Vec::new();
            let mut ref_meas_cols = Vec::new();
            let mut ref_kf_cols = Vec::new();
            let mut meas_buf = vec![0u8; meta0.bitmap_bytes];
            let mut kf_buf = vec![0u8; meta0.bitmap_bytes];

            // Verify parity before rolling AND after multi-axis rolls (non-zero rx, ry, rz).
            for origin in [
                [0.05, 0.05, 0.25],
                [0.05 + 3.0 * res, 0.05 + 2.0 * res, 0.25 + 1.0 * res],
                [0.05 + 11.0 * res, 0.05 - 3.0 * res, 0.25 + 3.0 * res],
                [0.05 - 1.0 * res, 0.05 + 4.0 * res, 0.25 - 1.0 * res],
            ] {
                map.update(origin, &cloud);
                map.pack_z_cols_u128(&mut meas_cols, &mut kf_cols);
                // Neither update() nor pack_z_cols_u128() nor pack_measured() flushes inflation.
                map.pack_measured(&mut meas_buf);
                assert_eq!(
                    map.meta().inflated_cells,
                    0,
                    "pack_z_cols_u128/pack_measured must not trigger 2D inflation"
                );
                map.pack_known_free(&mut kf_buf);
                build_z_cols_u128(&meas_buf, sx, sy, sz, &mut ref_meas_cols);
                build_z_cols_u128(&kf_buf, sx, sy, sz, &mut ref_kf_cols);
                assert_eq!(
                    meas_cols, ref_meas_cols,
                    "meas_cols parity mismatch for {sx}x{sy}x{sz} ring={:?}",
                    map.ring
                );
                assert_eq!(
                    kf_cols, ref_kf_cols,
                    "kf_cols parity mismatch for {sx}x{sy}x{sz} ring={:?}",
                    map.ring
                );
            }

            // First pack_inflated() lazily flushes all accumulated dirty slices accurately.
            let mut inf_buf = vec![0u8; meta0.bitmap_bytes];
            map.pack_inflated(&mut inf_buf);
            assert!(map.meta().inflated_cells > 0, "pack_inflated must flush lazily");
            verify_exact_inflation_invariant(&map);
        }
    }

    // Verify `hit_z_bounds_m` tracks exact sub-voxel (min_z, max_z) across ring rolls and clearing.
    #[test]
    fn hit_z_bounds_roll_and_clear() {
        let cfg = LocalMapConfig {
            resolution_m: 0.08,
            size_x: 32,
            size_y: 32,
            size_z: 24,
            max_ray_range_m: 4.0,
            min_range_m: 0.10,
            inflation_radius_m: 0.16,
            inflate_z_min_m: -0.20,
            inflate_z_max_m: 0.10,
            roll_slide_m: 0.0,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let mut cloud = Vec::new();
        push_pt(&mut cloud, 0.50, 0.02, 0.015);
        push_pt(&mut cloud, 0.51, 0.02, 0.062);
        let meta = map.update([0.0, 0.0, 0.40], &cloud);
        let lx = ((0.50 - meta.min_xyz[0]) / meta.resolution_m).floor() as usize;
        let ly = ((0.02 - meta.min_xyz[1]) / meta.resolution_m).floor() as usize;
        let lz = ((0.015 - meta.min_xyz[2]) / meta.resolution_m).floor() as usize;
        let (lo, hi) = map.hit_z_bounds_m(lx, ly, lz).expect("occupied voxel must have z bounds");
        assert!((lo - 0.015).abs() < 1e-4 && (hi - 0.062).abs() < 1e-4);
        assert_eq!(map.hit_z_bounds_m(lx, ly, lz + 1), None);

        // Roll origin and re-verify lookup translates ring coordinates accurately.
        let meta2 = map.update([0.24, 0.16, 0.48], &[]);
        let lx2 = ((0.50 - meta2.min_xyz[0]) / meta2.resolution_m).floor() as usize;
        let ly2 = ((0.02 - meta2.min_xyz[1]) / meta2.resolution_m).floor() as usize;
        let lz2 = ((0.015 - meta2.min_xyz[2]) / meta2.resolution_m).floor() as usize;
        let (lo2, hi2) = map.hit_z_bounds_m(lx2, ly2, lz2).expect("rolled voxel retains z bounds");
        assert!((lo2 - 0.015).abs() < 1e-4 && (hi2 - 0.062).abs() < 1e-4);

        // Clearing box removes bounds.
        map.clear_occupied_box([0.40, -0.10, -0.10], [0.60, 0.10, 0.20]);
        assert_eq!(map.hit_z_bounds_m(lx2, ly2, lz2), None);
    }

    // Upward (+45 deg), shallow grazing, and max-range truncated rays must never write
    // drop-evidence `known_free_bits`, while genuine downward drop rays write strictly
    // > max_step above their hit endpoint and decay after unrefreshed epochs.
    #[test]
    fn upward_far_rays_clean_and_drop_decays() {
        let cfg = LocalMapConfig {
            resolution_m: 0.08,
            size_x: 64,
            size_y: 64,
            size_z: 48,
            max_ray_range_m: 3.5,
            min_range_m: 0.15,
            inflation_radius_m: 0.20,
            inflate_z_min_m: -0.20,
            inflate_z_max_m: 0.10,
            roll_slide_m: 0.16,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let origin = [0.04, 0.04, 0.84];
        let mut non_drop = Vec::new();
        // +45 deg upward ray toward upper stair/ceiling.
        push_pt(&mut non_drop, 1.54, 0.04, 2.34);
        // Shallow downward grazing ray (-5 deg, uz ~ -0.087 > -sin(10 deg)).
        push_pt(&mut non_drop, 2.54, 0.54, 0.62);
        // Max-range truncated downward ray (r = 6.0 m > max_ray_range_m = 3.5 m).
        push_pt(&mut non_drop, 5.24, -0.54, -2.16);
        // Downward ray dropping only 0.20 m (<= 0.25 m max_step, e.g. legal descending stair).
        push_pt(&mut non_drop, 0.64, -0.04, 0.64);
        let meta = map.update(origin, &non_drop);
        assert_eq!(
            meta.known_free_cells, 0,
            "upward, shallow, truncated, and <=max_step rays must write zero drop known_free"
        );

        // Genuine steep downward ray into a cliff drop (oz=0.84 -> ez=-0.12, drop=0.96 m).
        let mut drop_scan = Vec::new();
        push_pt(&mut drop_scan, 1.24, 0.04, -0.12);
        let meta_drop = map.update(origin, &drop_scan);
        assert!(meta_drop.known_free_cells > 0, "steep cliff drop ray must mark drop known_free");

        // Mid-ray voxel at z=0.44 (> -0.12 + 0.25 = 0.13) must be marked; voxel at z=0.04
        // (<= 0.13, within max_step of hit endpoint) must NOT be marked.
        let mut kf_buf = vec![0u8; meta_drop.bitmap_bytes];
        map.pack_known_free(&mut kf_buf);
        let kf_at = |x: f64, y: f64, z: f64| -> bool {
            let (lx, ly, lz) = map.world_to_logical(x, y, z).unwrap();
            let lin = map.logical_index(lx, ly, lz);
            (kf_buf[lin >> 3] & (1u8 << (lin & 7))) != 0
        };
        assert!(kf_at(0.54, 0.04, 0.44), "voxel > max_step above drop hit must be marked in kf");
        assert!(!kf_at(1.04, 0.04, 0.04), "voxel <= max_step above drop hit must not be marked");

        // Without re-observing the drop, stale known_free_bits decay cleanly after 2 epochs.
        for _ in 0..(2 * DROP_FREE_DECAY_STRIDE) {
            map.update(origin, &non_drop);
        }
        assert_eq!(
            map.meta().known_free_cells,
            0,
            "stale drop known_free must decay to 0 so historical rays cannot poison stairs"
        );
    }

    // Coarse-bucket dedup keeps the NEAREST endpoint so a farther riser return in the same
    // 2x2x2 bucket never pierces/clears the front stair tread edge.
    #[test]
    fn dedup_nearest_keeps_front_tread() {
        let cfg = LocalMapConfig {
            resolution_m: 0.08,
            size_x: 64,
            size_y: 64,
            size_z: 32,
            max_ray_range_m: 4.5,
            min_range_m: 0.15,
            inflation_radius_m: 0.16,
            inflate_z_min_m: -0.20,
            inflate_z_max_m: 0.10,
            roll_slide_m: 0.40,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let origin = [0.04, 0.04, 0.44];
        // Seed front stair tread edge at x=1.00 (lx in even cell of 2x2x2 bucket).
        let tread_pt = [1.00_f32, 0.04, 0.20, 0.0];
        map.update(origin, &tread_pt);
        assert!(map.is_measured_at(1.00, 0.04, 0.20));

        // Build a dense >1500-ray scan triggering coarse dedup, containing BOTH the near tread
        // edge (x=1.00) and a farther riser hit (x=1.08) in the SAME 2x2x2 bucket, then repeat
        // with only filler + riser on a second bucket sharing the same ray line.
        let mut dense = Vec::with_capacity(2000 * 4);
        // Filler points spread around to cross the >1500 unique-ray dedup threshold.
        for iy in -20..=20 {
            for ix in -20..=20 {
                if iy == 0 && ix >= 10 {
                    continue;
                }
                push_pt(&mut dense, ix as f64 * 0.09, iy as f64 * 0.09, -0.20);
            }
        }
        // Directly test dedup_rays_by_coarse_bucket selects nearest target in same 2x2x2 bucket.
        let near_t = RayTarget { p: 1, ex: 1.00, ey: 0.04, ez: 0.20, lx: 20, ly: 20, lz: 10 };
        let far_t = RayTarget { p: 2, ex: 1.08, ey: 0.04, ez: 0.20, lx: 21, ly: 20, lz: 10 };
        let mut slots = Vec::new();
        let mut gen = 0u16;
        let mut out = Vec::new();
        let mut dists = Vec::new();
        dedup_rays_by_coarse_bucket(
            origin[0], origin[1], origin[2], &[far_t, near_t], &mut slots, &mut gen, &mut out, &mut dists,
        );
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].p, near_t.p, "coarse bucket dedup must keep nearest endpoint");

        // Also run full dense update with the front tread + behind riser: front tread survives.
        push_pt(&mut dense, 1.08, 0.04, 0.20);
        push_pt(&mut dense, 1.00, 0.04, 0.20);
        for _ in 0..3 {
            map.update(origin, &dense);
        }
        assert!(map.is_measured_at(1.00, 0.04, 0.20), "front stair tread edge must stay occupied");
    }

    // Slow-moving pedestrian (hit for 2-5 frames = 0.2-0.5 s) blocks immediately on frame 1
    // without saturating static L_MAX, so MotionLayer/wake clear removes it cleanly; only
    // ~1.0 s (9-10 frames) of static hits locks L_MAX.
    #[test]
    fn slow_mover_avoids_early_static_lock() {
        let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
        let origin = [0.025, 0.025, 0.525];
        let ped = [1.525_f32, 0.025, 0.525, 0.0];

        // Frame 1: immediate obstacle visibility for local safety.
        map.update(origin, &ped);
        assert!(map.is_measured_at(1.525, 0.025, 0.525), "frame 1 must block immediately");
        assert!(map.is_inflated_at(1.525, 0.025, 0.025), "frame 1 must inflate immediately");
        assert!(!map.is_saturated_static_near(1.525, 0.025, 0.525));

        // Frames 2..=5 (0.2-0.5 s, past MotionLayer frame-4 confirmation): still NOT L_MAX.
        for frame in 2..=5 {
            map.update(origin, &ped);
            assert!(
                !map.is_saturated_static_near(1.525, 0.025, 0.525),
                "slow mover must not lock L_MAX static wall at frame {frame}"
            );
        }
        // Transient wake clearing removes the slow mover cleanly before 1.0 s lock-in.
        let cleared = map.clear_transient_occupied_box([1.40, -0.10, 0.40], [1.65, 0.15, 0.65]);
        assert_eq!(cleared, 1, "transient clear must remove slow mover wake");
        assert!(!map.is_measured_at(1.525, 0.025, 0.525));

        // Genuine static wall observed for 10 frames (~1.0 s) locks L_MAX and resists wake clear.
        let wall = [1.525_f32, 0.525, 0.525, 0.0];
        for _ in 0..10 {
            map.update(origin, &wall);
        }
        assert!(map.is_saturated_static_near(1.525, 0.525, 0.525), "static wall must lock at ~1.0 s");
        assert_eq!(map.clear_transient_occupied_box([1.40, 0.40, 0.40], [1.65, 0.65, 0.65]), 0);
        assert!(map.is_measured_at(1.525, 0.525, 0.525));
    }

    // Ghost pruning protects ascending stair treads above scalar `ground_z + 0.14` while still
    // pruning floating downhill ghosts below the robot's ground plane.
    #[test]
    fn prune_ghosts_keeps_stairs_prunes_downhill() {
        let cfg = LocalMapConfig {
            resolution_m: 0.08,
            size_x: 64,
            size_y: 64,
            size_z: 48,
            max_ray_range_m: 4.5,
            min_range_m: 0.15,
            inflation_radius_m: 0.16,
            inflate_z_min_m: -0.20,
            inflate_z_max_m: 0.10,
            roll_slide_m: 0.40,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let origin = [0.04, 0.04, 0.44];
        let mut init = Vec::new();
        // Ascending stair tread at z = 0.52 m (well above min_z_world = 0.14 m), 4x5 voxels.
        for ix in 0..4 {
            for iy in -2..=2 {
                push_pt(&mut init, 1.24 + ix as f64 * 0.08, 0.04 + iy as f64 * 0.08, 0.52);
            }
        }
        // Downhill lower floor at z = -0.84 m + floating downhill ghost at z = -0.36 m
        // (below min_z_world = 0.14 m, yet 0.48 m above the local downhill surface).
        for ix in 0..4 {
            for iy in -2..=2 {
                push_pt(&mut init, -1.24 - ix as f64 * 0.08, 0.04 + iy as f64 * 0.08, -0.84);
            }
        }
        push_pt(&mut init, -1.32, 0.04, -0.36);
        map.update(origin, &init);
        assert!(map.is_measured_at(1.32, 0.04, 0.52));
        assert!(map.is_measured_at(-1.32, 0.04, -0.36));

        // 12 scans shoot rays past BOTH the ascending tread (+Z & -X air) and downhill ghost
        // (+-Y neighbor columns without passing through the ghost voxel itself).
        let mut sweep = Vec::new();
        // Rays skimming above and in front of the ascending tread (strictly inside grid).
        push_pt(&mut sweep, 2.20, 0.04, 0.72);
        push_pt(&mut sweep, 1.16, 0.04, 0.52);
        // Rays passing strictly through +-Y neighbors (-1.32, +0.12/-0.04, -0.36) of ghost.
        push_pt(&mut sweep, -2.136, 0.168, -0.84);
        push_pt(&mut sweep, -2.136, -0.088, -0.84);
        for _ in 0..12 {
            map.update(origin, &sweep);
        }
        assert!(
            map.is_measured_at(-1.32, 0.04, -0.36),
            "test setup: downhill ghost must survive side-ray sweep until prune runs"
        );

        let pruned = map.prune_ray_adjacent_ghosts(10, 0.14, 4.5, origin);
        assert!(pruned >= 1, "downhill floating ghost must prune, got {pruned}");
        assert!(
            map.is_measured_at(1.32, 0.04, 0.52),
            "ascending stair tread above min_z_world must never be pruned"
        );
        assert!(
            !map.is_measured_at(-1.32, 0.04, -0.36),
            "floating downhill ghost above lower tread must prune even below scalar min_z_world"
        );
    }

    // Production 0.08 m voxel grid sampled at 0.10 m columns (Thunder 0.74 m & Go2 0.59 m)
    // must emit 100% of ray-cleared columns (including 1x1 XY columns) with finite floor_z,
    // and coarser voxels (res > col_res_m) must fall back to column center cells cleanly.
    #[test]
    fn clear_cols_008m_voxel_010m_grid() {
        let cfg = LocalMapConfig {
            resolution_m: 0.08,
            size_x: 136,
            size_y: 136,
            size_z: 48,
            max_ray_range_m: 5.0,
            min_range_m: 0.20,
            inflation_radius_m: 0.25,
            inflate_z_min_m: -0.25,
            inflate_z_max_m: 0.10,
            roll_slide_m: 0.16,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let origin = [0.04, 0.20, 0.52];
        let mut cloud = Vec::new();
        // 1-voxel-thick flat floor at z = 0.02 m (iz = 0, center = 0.04 m).
        for ix in 8..=22 {
            for iy in -2..=7 {
                push_pt(&mut cloud, (ix as f64 + 0.5) * 0.08, (iy as f64 + 0.5) * 0.08, 0.02);
            }
        }
        // Dense back wall at x = 2.44 m sweeping rays across x in [0.80, 1.60), y in [0.00, 0.40).
        for wy_i in 0..=20 {
            let wy = -0.60 + wy_i as f64 * 0.08;
            for wz_i in 0..=22 {
                let wz = 0.12 + wz_i as f64 * 0.08;
                push_pt(&mut cloud, 2.44, wy, wz);
            }
        }
        map.update(origin, &cloud);

        for (label, body_height) in [("thunder", 0.74_f64), ("go2", 0.59_f64)] {
            let cols = map.extract_observed_clear_columns(0.10, origin, 4.0, 0.0, body_height);
            for gx in 8..=15 {
                let wx = (gx as f64 + 0.5) * 0.10;
                for gy in 0..=3 {
                    let wy = (gy as f64 + 0.5) * 0.10;
                    let col = cols
                        .iter()
                        .find(|c| (c[0] - wx).abs() < 1e-6 && (c[1] - wy).abs() < 1e-6)
                        .unwrap_or_else(|| {
                            panic!(
                                "{label}: missing ray-cleared column ({wx:.2}, {wy:.2}); emitted={}",
                                cols.len()
                            )
                        });
                    assert!(
                        col[2].is_finite() && (col[2] - 0.04).abs() < 0.05,
                        "{label}: expected finite floor_z near 0.04 at ({wx:.2}, {wy:.2}), got {}",
                        col[2]
                    );
                    assert!(col[4] > col[3], "{label}: invalid clear Z span at ({wx:.2}, {wy:.2})");
                }
            }
        }

        // Coarser voxel (res = 0.12 m > col_res_m = 0.10 m) resolves center cell when lx0 > lx1.
        let cfg12 = LocalMapConfig {
            resolution_m: 0.12,
            size_x: 96,
            size_y: 96,
            size_z: 40,
            ..cfg
        };
        let mut map12 = LocalObstacleMap::new(cfg12).unwrap();
        let origin12 = [0.06, 0.20, 0.52];
        let mut cloud12 = Vec::new();
        for ix in 6..=15 {
            for iy in -2..=5 {
                push_pt(&mut cloud12, (ix as f64 + 0.5) * 0.12, (iy as f64 + 0.5) * 0.12, 0.02);
            }
        }
        for wy_i in 0..=20 {
            let wy = -0.60 + wy_i as f64 * 0.08;
            for wz_i in 0..=22 {
                let wz = 0.12 + wz_i as f64 * 0.08;
                push_pt(&mut cloud12, 2.44, wy, wz);
            }
        }
        map12.update(origin12, &cloud12);
        let cols12 = map12.extract_observed_clear_columns(0.10, origin12, 4.0, 0.0, 0.74);
        for gx in 8..=15 {
            let wx = (gx as f64 + 0.5) * 0.10;
            for gy in 0..=3 {
                let wy = (gy as f64 + 0.5) * 0.10;
                let col = cols12
                    .iter()
                    .find(|c| (c[0] - wx).abs() < 1e-6 && (c[1] - wy).abs() < 1e-6)
                    .unwrap_or_else(|| {
                        panic!("res=0.12: missing center-mapped column ({wx:.2}, {wy:.2})")
                    });
                assert!(col[2].is_finite() && (col[2] - 0.06).abs() < 0.07);
            }
        }
    }

    // Dynablox ever-free protection: a pedestrian stopping in a previously-clear aisle stays
    // occupied while present but never locks L_MAX, whereas a never-free wall locks L_MAX.
    #[test]
    fn ever_free_aisle_never_locks_lmax() {
        let mut map = LocalObstacleMap::new(LocalMapConfig {
            resolution_m: 0.05,
            size_x: 128,
            size_y: 128,
            size_z: 48,
            max_ray_range_m: 5.0,
            min_range_m: 0.2,
            inflation_radius_m: 0.20,
            inflate_z_min_m: -0.60,
            inflate_z_max_m: 0.15,
            roll_slide_m: 0.5,
        })
        .unwrap();
        let origin = [0.025, 0.025, 0.525];
        // 6 scans clear aisle at (1.525, 0.025, 0.525) down to L_MIN -> sets ever_free_bits.
        let back_wall = [3.525_f32, 0.025, 0.525, 0.0];
        for _ in 0..6 {
            map.update(origin, &back_wall);
        }
        assert!(map.is_ever_free_at(1.525, 0.025, 0.525));

        // Pedestrian stops in the cleared aisle for 20 scans (~2.0 s) while a fresh side wall
        // (never saturated-free) is observed simultaneously.
        let ped_and_wall = [
            1.525_f32, 0.025, 0.525, 0.0,
            1.525_f32, 1.025, 0.525, 0.0,
        ];
        for _ in 0..20 {
            map.update(origin, &ped_and_wall);
        }
        assert!(map.is_measured_at(1.525, 0.025, 0.525), "stopped pedestrian must block while present");
        assert!(
            !map.is_saturated_static_near(1.525, 0.025, 0.525),
            "ever-free aisle cell must never lock L_MAX static wall"
        );
        assert!(
            map.is_saturated_static_near(1.525, 1.025, 0.525),
            "never-free side wall must still lock L_MAX"
        );
        // Transient wake clear removes the stopped pedestrian while leaving the L_MAX wall intact.
        let cleared = map.clear_transient_occupied_box([1.40, -0.10, 0.40], [1.65, 1.15, 0.65]);
        assert_eq!(cleared, 1);
        assert!(!map.is_measured_at(1.525, 0.025, 0.525));
        assert!(map.is_measured_at(1.525, 1.025, 0.525));
    }

    // STVL/M-detector FOV open-sky decay: clears a departed open-sky pedestrian with zero
    // background wall while preserving blind-sector walls, occluded obstacles, and stair treads.
    #[test]
    fn fov_open_sky_clears_ghost_keeps_blind_and_occluded() {
        let mut map = LocalObstacleMap::new(LocalMapConfig {
            resolution_m: 0.05,
            size_x: 128,
            size_y: 128,
            size_z: 48,
            max_ray_range_m: 6.0,
            min_range_m: 0.2,
            inflation_radius_m: 0.20,
            inflate_z_min_m: -0.60,
            inflate_z_max_m: 0.15,
            roll_slide_m: 0.5,
        })
        .unwrap();
        let origin = [0.025, 0.025, 0.425];
        // Frame 1..5: open-sky ghost at (+2.0, 0.0, 0.72), rear blind-sector wall at (-2.0, 0.0, 0.72),
        // occluded chair at (0.0, +2.5, 0.72), foreground occluder at (0.0, +1.5, 0.72),
        // plus ground hits in +X and +Y active sectors (never in -X blind sector).
        let mut init_pts = Vec::new();
        // Open-sky multi-voxel pedestrian torso (3x3x5, no wall behind +X)
        for dx in -1..=1 {
            for dy in -1..=1 {
                for iz in 0..=4 {
                    init_pts.extend_from_slice(&[
                        2.025_f32 + dx as f32 * 0.05,
                        0.025 + dy as f32 * 0.05,
                        0.525 + iz as f32 * 0.05,
                        0.0,
                    ]);
                }
            }
        }
        // Blind-sector wall in -X (only visible during setup, later absent from front-only sensor)
        init_pts.extend_from_slice(&[-2.025_f32, 0.025, 0.725, 0.0]);
        // Occluded chair in +Y at z=0.725 (ray passes z=0.605 at y=1.525) behind a vertical pole.
        init_pts.extend_from_slice(&[0.025_f32, 2.525, 0.725, 0.0]);
        for iz in 0..=8 {
            init_pts.extend_from_slice(&[0.025_f32, 1.525, 0.475 + iz as f32 * 0.05, 0.0]);
        }
        // Stair tread patch in +X/+Y (3x3 coplanar slab)
        for ix in 0..=2 {
            for iy in 0..=2 {
                init_pts.extend_from_slice(&[
                    1.525 + ix as f32 * 0.05,
                    1.525 + iy as f32 * 0.05,
                    0.725,
                    0.0,
                ]);
            }
        }
        for _ in 0..3 {
            map.update(origin, &init_pts);
        }

        // Next 25 scans: front/right ground points + foreground vertical pole at y=1.525 only;
        // open-sky ghost at (+2.0, 0, 0.72) is gone with NO wall behind it; -X sector has NO rays.
        let mut open_sky_scan = Vec::new();
        open_sky_scan.extend_from_slice(&[2.025_f32, 0.025, 0.025, 0.0]); // ground in +X azimuth
        open_sky_scan.extend_from_slice(&[1.625_f32, 1.625, 0.025, 0.0]); // ground in +X/+Y azimuth
        for iz in 0..=8 {
            open_sky_scan.extend_from_slice(&[0.025_f32, 1.525, 0.475 + iz as f32 * 0.05, 0.0]);
        }
        for _ in 0..25 {
            map.update(origin, &open_sky_scan);
            let _ = map.prune_fov_open_sky_ghosts(14, 0.16, 6.0, origin);
        }

        assert!(
            !map.is_measured_at(2.025, 0.025, 0.725),
            "departed open-sky ghost must dissolve even without background wall"
        );
        assert!(
            !map.is_ever_free_at(2.025, 0.025, 0.725),
            "open-sky decay must return to unknown, never fabricate ray-free evidence"
        );
        assert!(
            map.is_measured_at(-2.025, 0.025, 0.725),
            "blind-sector wall with no returns in its azimuth must stay intact"
        );
        assert!(
            map.is_measured_at(0.025, 2.525, 0.725),
            "obstacle occluded behind closer pole must stay intact"
        );
        assert!(
            map.is_measured_at(1.575, 1.575, 0.725),
            "continuous horizontal stair tread slab must stay intact"
        );
    }
}
