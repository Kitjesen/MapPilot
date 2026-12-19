//! In-process 3D rolling occupancy grid with shifted-Minkowski body-window inflation.
//!
//! Preserves all measured 3D occupied voxels (including ground and stairs) and
//! known-free evidence while inflating each occupied cell `z_occ` strictly into
//! `[z_occ + inflate_z_min_m, z_occ + inflate_z_max_m]`. In ground-hugging mode
//! (`[-body_height, -step_clearance]`), ground voxels never collide with a
//! ground-level query while obstacles above `step_clearance` and overhangs below
//! `body_height` are conservatively blocked.

use std::collections::HashMap;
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
                    let b = &mut self.bounds[idx];
                    if nb[0] < b[0] { b[0] = nb[0]; }
                    if nb[1] < b[1] { b[1] = nb[1]; }
                    if nb[2] < b[2] { b[2] = nb[2]; }
                    if nb[3] > b[3] { b[3] = nb[3]; }
                    if nb[4] > b[4] { b[4] = nb[4]; }
                    if nb[5] > b[5] { b[5] = nb[5]; }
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
    fn remove(&mut self, phys: u32) {
        self.shards[hit_bounds_shard(phys)].map.remove(phys);
    }
}

// Quantized log-odds (scale = 20, 1 byte/cell = 4 MB for 200x200x100 vs 16 MB for f32).
// Asymmetric hysteresis: 1 hit blocks immediately, a fresh wall hit (0 -> +35) survives
// 1 grazing miss (+18 >= L_OCC_EXIT) before clearing on the 2nd miss (+1), a single hit
// in known-free space (-40 -> -5) still clears on 1 miss (-22), and saturated L_MAX
// clears on 3 misses (65 -> 48 -> 31 -> 14).
const L_HIT: i8 = 35; // ~ln(0.85 / 0.15) * 20
const L_MISS: i8 = -17; // ~ln(0.30 / 0.70) * 20
const L_MIN: i8 = -40; // ~ln(0.12 / 0.88) * 20
const L_MAX: i8 = 65; // ~ln(0.96 / 0.04) * 20
const L_OCC_EXIT: i8 = 16; // ~ln(0.69 / 0.31) * 20
// Guarantees log_odds == L_MIN implies cell was last updated by a miss (never an
// unresolved hit or untouched cell), so trace_ray_clear only needs `log_odds > L_MIN`.
const _: () = assert!(L_MIN + L_HIT > L_MIN && 0 > L_MIN);
const _: () = assert!(L_HIT + L_MISS >= L_OCC_EXIT && L_HIT + 2 * L_MISS < L_OCC_EXIT);
const _: () = assert!(L_MIN + L_HIT + L_MISS < L_OCC_EXIT);
const _: () = assert!(L_MAX + 2 * L_MISS >= L_OCC_EXIT && L_MAX + 3 * L_MISS < L_OCC_EXIT);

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
    inflated_count: usize,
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
    known_free_bits: Vec<u64>,
    // Bit p is 1 iff log_odds[p] == L_MIN (guarantees !occupied && known_free).
    saturated_free_bits: Vec<u64>,
    // Per-physical-Z occupied counts and conservative known-free flags (skip empty slices).
    z_occ_counts: Vec<u32>,
    z_has_kf: Vec<bool>,

    // Logical row-aligned bitset caches `[lz][ly][row_words]` and byte-packed snapshots
    // maintained incrementally per dirty Z-slice via bit-parallel SWAR 2D cylinder dilation.
    measured_row_bits: Vec<u64>,
    measured_slice_nonempty: Vec<bool>,
    inflated_row_bits: Vec<u64>,
    z_inf_counts: Vec<u32>,
    measured_packed: Vec<u8>,
    inflated_packed: Vec<u8>,
    occ_z_dirty: Vec<u64>,
    inf_z_dirty: Vec<u64>,
    all_slices_dirty: bool,
    tmp_z_plane: Vec<u64>,
    dilate_scratch: Vec<u64>,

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

    // Reusable scratch for overlay_negative_obstacles (lazy-sized, zero alloc per frame).
    neg_floor_z: Vec<i16>,
    neg_horiz_z: Vec<i16>,
    neg_dilated_z: Vec<i16>,
    neg_raw: Vec<u8>,
    neg_confirmed: Vec<u8>,
    neg_cand_bits: Vec<u64>,
    neg_inflated_2d: Vec<u64>,
    neg_list: Vec<(usize, usize)>,
    neg_shadow: Vec<(usize, usize)>,
    neg_mapped_z: Vec<i16>,
    neg_mapped_dist2: Vec<f32>,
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
fn for_each_set_bit(words: &[u64], start: usize, len: usize, mut f: impl FnMut(usize)) {
    if len == 0 {
        return;
    }
    let end = start + len;
    let mut wi = start >> 6;
    let last_wi = (end - 1) >> 6;
    let start_mask = u64::MAX << (start & 63);
    let end_off = end & 63;
    let end_mask = if end_off == 0 {
        u64::MAX
    } else {
        (1u64 << end_off) - 1
    };

    let mut w = words[wi] & start_mask;
    if wi == last_wi {
        w &= end_mask;
        while w != 0 {
            f((wi << 6) + w.trailing_zeros() as usize);
            w &= w - 1;
        }
        return;
    }
    while w != 0 {
        f((wi << 6) + w.trailing_zeros() as usize);
        w &= w - 1;
    }
    wi += 1;
    while wi < last_wi {
        let mut w = words[wi];
        while w != 0 {
            f((wi << 6) + w.trailing_zeros() as usize);
            w &= w - 1;
        }
        wi += 1;
    }
    let mut w = words[last_wi] & end_mask;
    while w != 0 {
        f((last_wi << 6) + w.trailing_zeros() as usize);
        w &= w - 1;
    }
}

#[inline(always)]
fn clear_bit_range(words: &mut [u64], start: usize, len: usize) -> usize {
    if len == 0 {
        return 0;
    }
    let end = start + len;
    let mut wi = start >> 6;
    let last_wi = (end - 1) >> 6;
    let start_mask = u64::MAX << (start & 63);
    let end_off = end & 63;
    let end_mask = if end_off == 0 {
        u64::MAX
    } else {
        (1u64 << end_off) - 1
    };

    if wi == last_wi {
        let mask = start_mask & end_mask;
        let removed = (words[wi] & mask).count_ones() as usize;
        words[wi] &= !mask;
        return removed;
    }
    let mut removed = (words[wi] & start_mask).count_ones() as usize;
    words[wi] &= !start_mask;
    wi += 1;
    while wi < last_wi {
        let w = words[wi];
        if w != 0 {
            removed += w.count_ones() as usize;
            words[wi] = 0;
        }
        wi += 1;
    }
    removed += (words[last_wi] & end_mask).count_ones() as usize;
    words[last_wi] &= !end_mask;
    removed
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
        let mut sbuf = [[0u64; 4]; 16];
        for ly in 0..sy {
            let r = ly * 4;
            let (w0, w1, w2, w3) = (src[r], src[r + 1], src[r + 2], src[r + 3]);
            if (w0 | w1 | w2 | w3) == 0 {
                continue;
            }
            sbuf[0] = [w0, w1, w2, w3];
            for step in plan {
                let [a0, a1, a2, a3] = sbuf[step.src];
                let d = step.d;
                let sh = 64 - d;
                sbuf[step.dst] = [
                    a0 | (a0 << d) | (a0 >> d) | (a1 << sh),
                    a1 | (a1 << d) | (a0 >> sh) | (a1 >> d) | (a2 << sh),
                    a2 | (a2 << d) | (a1 >> sh) | (a2 >> d) | (a3 << sh),
                    (a3 | (a3 << d) | (a2 >> sh) | (a3 >> d)) & tail_mask,
                ];
            }
            let ly_i = ly as i32;
            let sy_u = sy as u32;
            for &(dy, slot) in span_slots {
                let ny = ly_i + dy;
                if (ny as u32) < sy_u {
                    let base = (ny as usize) * 4;
                    let [b0, b1, b2, b3] = sbuf[slot];
                    dst[base] |= b0;
                    dst[base + 1] |= b1;
                    dst[base + 2] |= b2;
                    dst[base + 3] |= b3;
                }
            }
        }
    } else if row_words == 1 && num_slots <= 16 {
        let mut sbuf = [0u64; 16];
        for ly in 0..sy {
            let w0 = src[ly];
            if w0 == 0 {
                continue;
            }
            sbuf[0] = w0;
            for step in plan {
                let a = sbuf[step.src];
                let d = step.d;
                sbuf[step.dst] = (a | (a << d) | (a >> d)) & tail_mask;
            }
            let ly_i = ly as i32;
            let sy_u = sy as u32;
            for &(dy, slot) in span_slots {
                let ny = ly_i + dy;
                if (ny as u32) < sy_u {
                    dst[ny as usize] |= sbuf[slot];
                }
            }
        }
    } else {
        let needed = num_slots * row_words;
        if scratch.len() < needed {
            scratch.resize(needed, 0);
        }
        let sbuf = &mut scratch[..needed];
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
                    sbuf[d0] = sbuf[s0]
                        | (sbuf[s0] << d)
                        | (sbuf[s0] >> d)
                        | (sbuf[s0 + 1] << sh);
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
            let sy_u = sy as u32;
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
    let mut count = 0usize;
    for &w in dst.iter() {
        count += w.count_ones() as usize;
    }
    count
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
    if sx == 200 || sx == 220 || sx == 224 {
        let k = rx >> 6;
        let sh = (rx & 63) as u32;
        let tail_bits = (sx & 63) as u32;
        let rem_shift = 64 - tail_bits;
        let t_mask = (1u64 << tail_bits) - 1;
        let unpack_4w = |p_row: usize, out: &mut [u64]| {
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
                return;
            }
            let r0 = shrd64(w0, w1, bo);
            let r1 = shrd64(w1, w2, bo);
            let r2 = shrd64(w2, w3, bo);
            let r3 = shrd64(w3, w4, bo) & t_mask;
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
        };
        for ly in 0..y_split {
            unpack_4w(p_plane + (ry + ly) * sx, &mut dst_rows[ly * 4..ly * 4 + 4]);
        }
        for py in 0..ry {
            let ly = y_split + py;
            unpack_4w(p_plane + py * sx, &mut dst_rows[ly * 4..ly * 4 + 4]);
        }
        return;
    }

    let first_x = sx - rx;
    let unpack_row = |p_row: usize, out: &mut [u64]| {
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
        }
    };
    for ly in 0..y_split {
        let off = ly * row_words;
        unpack_row(p_plane + (ry + ly) * sx, &mut dst_rows[off..off + row_words]);
    }
    for py in 0..ry {
        let off = (y_split + py) * row_words;
        unpack_row(p_plane + py * sx, &mut dst_rows[off..off + row_words]);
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
    let full_w = sx >> 6;
    let tail_bits = (sx & 63) as u32;
    let mut acc = 0u64;
    let mut acc_bits = 0u32;
    let mut out_byte = 0usize;
    for ly in 0..sy {
        let r = ly * row_words;
        for k in 0..full_w {
            let chunk = rows[r + k];
            let ab = acc_bits;
            let combined = acc | (chunk << ab);
            out_slice[out_byte..out_byte + 8].copy_from_slice(&combined.to_le_bytes());
            out_byte += 8;
            acc = if ab == 0 { 0 } else { chunk >> (64 - ab) };
        }
        if tail_bits > 0 {
            let chunk = rows[r + full_w];
            let ab = acc_bits;
            let combined = acc | (chunk << ab);
            let total = ab + tail_bits;
            if total >= 64 {
                out_slice[out_byte..out_byte + 8].copy_from_slice(&combined.to_le_bytes());
                out_byte += 8;
                acc = if ab == 0 { 0 } else { chunk >> (64 - ab) };
                acc_bits = total - 64;
            } else {
                acc = combined;
                acc_bits = total;
            }
        }
    }
    if out_byte < out_slice.len() {
        let bytes = acc.to_le_bytes();
        let rem = out_slice.len() - out_byte;
        out_slice[out_byte..].copy_from_slice(&bytes[..rem]);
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
    let full_w = sx >> 6;
    let tail_bits = (sx & 63) as u32;
    let mut acc = 0u64;
    let mut acc_bits = 0u32;
    let mut out_byte = 0usize;
    for row_idx in 0..(sz * sy) {
        let r = row_idx * row_words;
        for k in 0..full_w {
            let chunk = rows[r + k];
            let ab = acc_bits;
            let combined = acc | (chunk << ab);
            out[out_byte..out_byte + 8].copy_from_slice(&combined.to_le_bytes());
            out_byte += 8;
            acc = if ab == 0 { 0 } else { chunk >> (64 - ab) };
        }
        if tail_bits > 0 {
            let chunk = rows[r + full_w];
            let ab = acc_bits;
            let combined = acc | (chunk << ab);
            let total = ab + tail_bits;
            if total >= 64 {
                out[out_byte..out_byte + 8].copy_from_slice(&combined.to_le_bytes());
                out_byte += 8;
                acc = if ab == 0 { 0 } else { chunk >> (64 - ab) };
                acc_bits = total - 64;
            } else {
                acc = combined;
                acc_bits = total;
            }
        }
    }
    if out_byte < out.len() {
        let bytes = acc.to_le_bytes();
        let rem = out.len() - out_byte;
        out[out_byte..].copy_from_slice(&bytes[..rem]);
    }
}


#[inline(always)]
fn shrd64(lo: u64, hi: u64, sh: u32) -> u64 {
    let wide = (lo as u128) | ((hi as u128) << 64);
    (wide >> sh) as u64
}

// Zero-branch, zero-unsafe 224-bit (28-byte) circular row packer using 4 register loads.
#[inline(always)]
fn pack_row_224_u64(bits: &[u64], p_row: usize, k: usize, sh: u32, out_row: &mut [u8]) {
    let wi = p_row >> 6;
    let bo = (p_row & 63) as u32;
    let w = &bits[wi..wi + 4];
    let (w0, w1, w2, w3) = (w[0], w[1], w[2], w[3]);
    if (w0 | w1 | w2 | w3) == 0 {
        out_row[0..8].copy_from_slice(&[0u8; 8]);
        out_row[8..16].copy_from_slice(&[0u8; 8]);
        out_row[16..24].copy_from_slice(&[0u8; 8]);
        out_row[24..28].copy_from_slice(&[0u8; 4]);
        return;
    }
    let r0 = shrd64(w0, w1, bo);
    let r1 = shrd64(w1, w2, bo);
    let r2 = shrd64(w2, w3, bo);
    let r3 = (w3 >> bo) & 0xFFFF_FFFF;
    let dup = [
        r0,
        r1,
        r2,
        r3 | (r0 << 32),
        (r0 >> 32) | (r1 << 32),
        (r1 >> 32) | (r2 << 32),
        (r2 >> 32) | (r3 << 32),
        0,
    ];
    let o0 = shrd64(dup[k], dup[k + 1], sh);
    let o1 = shrd64(dup[k + 1], dup[k + 2], sh);
    let o2 = shrd64(dup[k + 2], dup[k + 3], sh);
    let o3 = shrd64(dup[k + 3], dup[k + 4], sh) as u32;
    out_row[0..8].copy_from_slice(&o0.to_le_bytes());
    out_row[8..16].copy_from_slice(&o1.to_le_bytes());
    out_row[16..24].copy_from_slice(&o2.to_le_bytes());
    out_row[24..28].copy_from_slice(&o3.to_le_bytes());
}

// Zero-branch, zero-unsafe 200-bit (25-byte) circular row packer using 4 register loads.
#[inline(always)]
fn pack_row_200_u64(bits: &[u64], p_row: usize, k: usize, sh: u32, out_row: &mut [u8]) {
    let wi = p_row >> 6;
    let bo = (p_row & 63) as u32;
    let w = &bits[wi..wi + 4];
    let (w0, w1, w2, w3) = (w[0], w[1], w[2], w[3]);
    if (w0 | w1 | w2 | w3) == 0 {
        out_row[0..8].copy_from_slice(&[0u8; 8]);
        out_row[8..16].copy_from_slice(&[0u8; 8]);
        out_row[16..24].copy_from_slice(&[0u8; 8]);
        out_row[24] = 0;
        return;
    }
    let r0 = shrd64(w0, w1, bo);
    let r1 = shrd64(w1, w2, bo);
    let r2 = shrd64(w2, w3, bo);
    let r3 = (w3 >> bo) & 0xFF;
    let dup = [
        r0,
        r1,
        r2,
        r3 | (r0 << 8),
        (r0 >> 56) | (r1 << 8),
        (r1 >> 56) | (r2 << 8),
        (r2 >> 56) | (r3 << 8),
        0,
    ];
    let o0 = shrd64(dup[k], dup[k + 1], sh);
    let o1 = shrd64(dup[k + 1], dup[k + 2], sh);
    let o2 = shrd64(dup[k + 2], dup[k + 3], sh);
    let o3 = shrd64(dup[k + 3], dup[k + 4], sh) as u8;
    out_row[0..8].copy_from_slice(&o0.to_le_bytes());
    out_row[8..16].copy_from_slice(&o1.to_le_bytes());
    out_row[16..24].copy_from_slice(&o2.to_le_bytes());
    out_row[24] = o3;
}

// Branchless 64-bit funnel load (compiles to a single x86 `shrd` instruction).
// Callers guarantee `bits` has at least 1 trailing sentinel word beyond `(bit_pos >> 6)`.
#[inline(always)]
fn read_u64_shrd(words: &[u64], bit_pos: usize) -> u64 {
    let wi = bit_pos >> 6;
    let bo = (bit_pos & 63) as u32;
    shrd64(words[wi], words[wi + 1], bo)
}

#[inline(always)]
fn copy_bytes_from_u64(src: &[u64], src_byte: usize, dst: &mut [u8]) {
    let len = dst.len();
    if len == 0 {
        return;
    }
    let mut sb = src_byte;
    let mut db = 0usize;
    let rem_align = sb & 7;
    if rem_align != 0 {
        let take = (8 - rem_align).min(len);
        let bytes = src[sb >> 3].to_le_bytes();
        dst[..take].copy_from_slice(&bytes[rem_align..rem_align + take]);
        sb += take;
        db += take;
    }
    let mut wi = sb >> 3;
    while db + 8 <= len {
        dst[db..db + 8].copy_from_slice(&src[wi].to_le_bytes());
        wi += 1;
        db += 8;
    }
    if db < len {
        let bytes = src[wi].to_le_bytes();
        dst[db..len].copy_from_slice(&bytes[..len - db]);
    }
}

// Branchless 64-bit row packer with hoisted wrap split and fixed-width 8-byte stores.
#[allow(clippy::too_many_arguments)]
#[inline(always)]
fn pack_row_unaligned_u64(
    bits: &[u64],
    p_row: usize,
    sx: usize,
    rx: usize,
    first_x: usize,
    full_before: usize,
    wrap_n1: usize,
    wrap_mask1: u64,
    out_row: &mut [u8],
) {
    let row_bytes = out_row.len();
    if row_bytes >= 8 {
        let mut off = 0usize;
        let mut b = 0usize;
        // Chunks strictly before the row wrap
        for _ in 0..full_before {
            let val = read_u64_shrd(bits, p_row + rx + b);
            out_row[off..off + 8].copy_from_slice(&val.to_le_bytes());
            off += 8;
            b += 64;
        }
        // Single chunk straddling the row wrap (if any full 8-byte chunk remains at b)
        if off + 8 <= row_bytes {
            let val = if wrap_n1 == 0 {
                read_u64_shrd(bits, p_row)
            } else {
                (read_u64_shrd(bits, p_row + rx + b) & wrap_mask1)
                    | (read_u64_shrd(bits, p_row) << wrap_n1)
            };
            out_row[off..off + 8].copy_from_slice(&val.to_le_bytes());
            off += 8;
            b += 64;
        }
        // Chunks strictly after the row wrap
        while off + 8 <= row_bytes {
            let val = read_u64_shrd(bits, p_row + (b - first_x));
            out_row[off..off + 8].copy_from_slice(&val.to_le_bytes());
            off += 8;
            b += 64;
        }
        // Overlapping fixed 8-byte tail store (zero dynamic memcpy)
        if off < row_bytes {
            let tail_off = row_bytes - 8;
            let tb = tail_off << 3;
            let val = if tb + 64 <= first_x {
                read_u64_shrd(bits, p_row + rx + tb)
            } else if tb >= first_x {
                read_u64_shrd(bits, p_row + (tb - first_x))
            } else {
                let n1 = first_x - tb;
                let mask1 = (1u64 << n1) - 1;
                (read_u64_shrd(bits, p_row + rx + tb) & mask1)
                    | (read_u64_shrd(bits, p_row) << n1)
            };
            out_row[tail_off..row_bytes].copy_from_slice(&val.to_le_bytes());
        }
        return;
    }
    let val = if sx <= first_x {
        read_u64_shrd(bits, p_row + rx)
    } else {
        let mask1 = (1u64 << first_x) - 1;
        (read_u64_shrd(bits, p_row + rx) & mask1) | (read_u64_shrd(bits, p_row) << first_x)
    };
    let bytes = val.to_le_bytes();
    out_row[..row_bytes].copy_from_slice(&bytes[..row_bytes]);
}

#[inline(always)]
fn push_bits_to_stream(
    bits: &[u64],
    mut src_bit: usize,
    mut count: usize,
    acc: &mut u64,
    acc_bits: &mut u32,
    out: &mut [u8],
    out_byte: &mut usize,
) {
    while count > 0 {
        let take = count.min(64);
        let mut chunk = read_u64_shrd(bits, src_bit);
        if take < 64 {
            chunk &= (1u64 << take) - 1;
        }
        let ab = *acc_bits;
        let combined = *acc | (chunk << ab);
        let total = ab + (take as u32);
        if total >= 64 {
            out[*out_byte..*out_byte + 8].copy_from_slice(&combined.to_le_bytes());
            *out_byte += 8;
            *acc = if ab == 0 { 0 } else { chunk >> (64 - ab) };
            *acc_bits = total - 64;
        } else {
            *acc = combined;
            *acc_bits = total;
        }
        src_bit += take;
        count -= take;
    }
}

const EPS_Q: i64 = 256; // 4 * f64::EPSILON * 2^58
const INF_Q: i64 = 1i64 << 62;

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

    let (t_delta_x, t_max_x) = if rem_x > 0 && step_x != 0 {
        let inv = 1.0 / dgx.abs();
        (inv, (if step_x > 0 { frac_pos_x } else { frac_neg_x }) * inv)
    } else {
        (f64::INFINITY, f64::INFINITY)
    };
    let (t_delta_y, t_max_y) = if rem_y > 0 && step_y != 0 {
        let inv = 1.0 / dgy.abs();
        (inv, (if step_y > 0 { frac_pos_y } else { frac_neg_y }) * inv)
    } else {
        (f64::INFINITY, f64::INFINITY)
    };
    let (t_delta_z, t_max_z) = if rem_z > 0 && step_z != 0 {
        let inv = 1.0 / dgz.abs();
        (inv, (if step_z > 0 { frac_pos_z } else { frac_neg_z }) * inv)
    } else {
        (f64::INFINITY, f64::INFINITY)
    };

    let dp_x = step_x as isize;
    let dp_y = (step_y as isize) * (sx as isize);
    let dp_z = (step_z as isize) * (plane as isize);
    let mut p = start_p;

    let wrap_x = if step_x > 0 {
        start_px + (rem_x as usize) >= sx
    } else if step_x < 0 {
        start_px < (rem_x as usize)
    } else {
        false
    };
    let wrap_y = if step_y > 0 {
        start_py + (rem_y as usize) >= sy
    } else if step_y < 0 {
        start_py < (rem_y as usize)
    } else {
        false
    };
    let wrap_z = if step_z > 0 {
        start_pz + (rem_z as usize) >= sz
    } else if step_z < 0 {
        start_pz < (rem_z as usize)
    } else {
        false
    };

    const Q58_SCALE: f64 = 288_230_376_151_711_744.0; // 2^58
    const ONE_Q: i64 = 1i64 << 58;
    let wi_mask = mask.len() - 1;

    let q_ok = (rem_x == 0 || ((x1 - x0).signum() == step_x && (0.0..=2.0).contains(&t_max_x) && (rem_x == 1 || t_delta_x <= 2.0)))
        && (rem_y == 0 || ((y1 - y0).signum() == step_y && (0.0..=2.0).contains(&t_max_y) && (rem_y == 1 || t_delta_y <= 2.0)))
        && (rem_z == 0 || ((z1 - z0).signum() == step_z && (0.0..=2.0).contains(&t_max_z) && (rem_z == 1 || t_delta_z <= 2.0)));

    if q_ok {
        let (mut tx, tdx, tx_stop) = if rem_x > 0 {
            let t0 = (t_max_x * Q58_SCALE + 0.5) as i64;
            let td = if rem_x == 1 { ONE_Q } else { (t_delta_x * Q58_SCALE + 0.5) as i64 };
            (t0, td, t0 + (rem_x as i64) * td)
        } else {
            (INF_Q, 0, INF_Q)
        };
        let (mut ty, tdy, ty_stop) = if rem_y > 0 {
            let t0 = (t_max_y * Q58_SCALE + 0.5) as i64;
            let td = if rem_y == 1 { ONE_Q } else { (t_delta_y * Q58_SCALE + 0.5) as i64 };
            (t0, td, t0 + (rem_y as i64) * td)
        } else {
            (INF_Q, 0, INF_Q)
        };
        let (mut tz, tdz, tz_stop) = if rem_z > 0 {
            let t0 = (t_max_z * Q58_SCALE + 0.5) as i64;
            let td = if rem_z == 1 { ONE_Q } else { (t_delta_z * Q58_SCALE + 0.5) as i64 };
            (t0, td, t0 + (rem_z as i64) * td)
        } else {
            (INF_Q, 0, INF_Q)
        };

        // When every axis's exit crossing strictly exceeds every axis's last entry crossing
        // by > EPS_Q, no finished axis can fire before `p == p_end`, eliminating t_stop checks.
        let t_enter_max = (if rem_x > 0 { tx_stop - tdx } else { 0 })
            .max(if rem_y > 0 { ty_stop - tdy } else { 0 })
            .max(if rem_z > 0 { tz_stop - tdz } else { 0 });
        let t_exit_min = tx_stop.min(ty_stop).min(tz_stop);
        let no_stop = t_exit_min > t_enter_max + EPS_Q;

        if !wrap_x && !wrap_y && !wrap_z {
            if no_stop {
                while p != p_end {
                    mask[(p >> 6) & wi_mask] |= 1u64 << (p & 63);
                    let (nx, ny, nz) = (tx + tdx, ty + tdy, tz + tdz);
                    let thresh = tx.min(ty).min(tz) + EPS_Q;
                    let (hx, hy, hz) = (tx <= thresh, ty <= thresh, tz <= thresh);
                    p = p.wrapping_add_signed(
                        (if hx { dp_x } else { 0 })
                            + (if hy { dp_y } else { 0 })
                            + (if hz { dp_z } else { 0 }),
                    );
                    tx = if hx { nx } else { tx };
                    ty = if hy { ny } else { ty };
                    tz = if hz { nz } else { tz };
                }
            } else {
                while p != p_end {
                    mask[(p >> 6) & wi_mask] |= 1u64 << (p & 63);
                    let (nx, ny, nz) = (tx + tdx, ty + tdy, tz + tdz);
                    let thresh = tx.min(ty).min(tz) + EPS_Q;
                    let (hx, hy, hz) = (tx <= thresh, ty <= thresh, tz <= thresh);
                    p = p.wrapping_add_signed(
                        (if hx { dp_x } else { 0 })
                            + (if hy { dp_y } else { 0 })
                            + (if hz { dp_z } else { 0 }),
                    );
                    tx = if !hx { tx } else if nx == tx_stop { INF_Q } else { nx };
                    ty = if !hy { ty } else if ny == ty_stop { INF_Q } else { ny };
                    tz = if !hz { tz } else if nz == tz_stop { INF_Q } else { nz };
                }
            }
            if !stop_before_end {
                mask[(p_end >> 6) & wi_mask] |= 1u64 << (p_end & 63);
            }
            return;
        }

        let (tx_wrap, wrap_dp_x) = if wrap_x {
            let steps = if step_x > 0 { sx - 1 - start_px } else { start_px } as i64;
            let wdp = if step_x > 0 { -(sx as isize - 1) } else { sx as isize - 1 };
            (tx + steps * tdx, wdp)
        } else {
            (INF_Q, dp_x)
        };
        let (ty_wrap, wrap_dp_y) = if wrap_y {
            let steps = if step_y > 0 { sy - 1 - start_py } else { start_py } as i64;
            let wdp = if step_y > 0 { -((plane - sx) as isize) } else { (plane - sx) as isize };
            (ty + steps * tdy, wdp)
        } else {
            (INF_Q, dp_y)
        };
        let (tz_wrap, wrap_dp_z) = if wrap_z {
            let steps = if step_z > 0 { sz - 1 - start_pz } else { start_pz } as i64;
            let wdp = if step_z > 0 {
                -(((sz - 1) * plane) as isize)
            } else {
                ((sz - 1) * plane) as isize
            };
            (tz + steps * tdz, wdp)
        } else {
            (INF_Q, dp_z)
        };

        if no_stop {
            while p != p_end {
                mask[(p >> 6) & wi_mask] |= 1u64 << (p & 63);
                let (nx, ny, nz) = (tx + tdx, ty + tdy, tz + tdz);
                let thresh = tx.min(ty).min(tz) + EPS_Q;
                let (hx, hy, hz) = (tx <= thresh, ty <= thresh, tz <= thresh);
                let ddx = if tx == tx_wrap { wrap_dp_x } else { dp_x };
                let ddy = if ty == ty_wrap { wrap_dp_y } else { dp_y };
                let ddz = if tz == tz_wrap { wrap_dp_z } else { dp_z };
                p = p.wrapping_add_signed(
                    (if hx { ddx } else { 0 }) + (if hy { ddy } else { 0 }) + (if hz { ddz } else { 0 }),
                );
                tx = if hx { nx } else { tx };
                ty = if hy { ny } else { ty };
                tz = if hz { nz } else { tz };
            }
        } else {
            while p != p_end {
                mask[(p >> 6) & wi_mask] |= 1u64 << (p & 63);
                let (nx, ny, nz) = (tx + tdx, ty + tdy, tz + tdz);
                let thresh = tx.min(ty).min(tz) + EPS_Q;
                let (hx, hy, hz) = (tx <= thresh, ty <= thresh, tz <= thresh);
                let ddx = if tx == tx_wrap { wrap_dp_x } else { dp_x };
                let ddy = if ty == ty_wrap { wrap_dp_y } else { dp_y };
                let ddz = if tz == tz_wrap { wrap_dp_z } else { dp_z };
                p = p.wrapping_add_signed(
                    (if hx { ddx } else { 0 }) + (if hy { ddy } else { 0 }) + (if hz { ddz } else { 0 }),
                );
                tx = if !hx { tx } else if nx == tx_stop { INF_Q } else { nx };
                ty = if !hy { ty } else if ny == ty_stop { INF_Q } else { ny };
                tz = if !hz { tz } else if nz == tz_stop { INF_Q } else { nz };
            }
        }
        if !stop_before_end {
            mask[(p_end >> 6) & wi_mask] |= 1u64 << (p_end & 63);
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

// Compact dense clearing rays to one farthest endpoint per 2x2x2 coarse voxel bucket
// (10 cm at 5 cm grid) using an 8-byte generation-cleared scratch table (L2-resident).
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
                if dist_sq > out_dists[oi] {
                    out_dists[oi] = dist_sq;
                    out[oi] = t;
                }
                break;
            }
            idx = (idx + 1) & mask;
        }
    }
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
    rz: usize,
    plane: usize,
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
    inv_res: f64,
    frac_pos_x: f64,
    frac_neg_x: f64,
    frac_pos_y: f64,
    frac_neg_y: f64,
    frac_pos_z: f64,
    frac_neg_z: f64,
    near_targets: &[RayTarget],
    far_targets: &[RayTarget],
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
                    local_min = local_min.min(target.lz);
                    local_max = local_max.max(target.lz);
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
                        target.lx,
                        target.ly,
                        target.lz,
                        target.p as usize,
                        (target.ex - ox) * inv_res,
                        (target.ey - oy) * inv_res,
                        (target.ez - oz) * inv_res,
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
            min_lz = min_lz.min(target.lz);
            max_lz = max_lz.max(target.lz);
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
                target.lx,
                target.ly,
                target.lz,
                target.p as usize,
                (target.ex - ox) * inv_res,
                (target.ey - oy) * inv_res,
                (target.ez - oz) * inv_res,
                stop_before_end,
            );
        }
    }
    for lz in (min_lz as usize)..=(max_lz as usize) {
        set_bit(z_dirty, wrap_add(rz, lz, sz));
    }
}

// Trace Pass-2 `dilated_z` radially outward from `robot_xy` to `(target_x, target_y)`.
// Returns `Some(support_z)` when measured floor heights step down continuously
// (walkable descending stairs / steep ramps up to ~43.8 deg) without a shear drop
// (>0.26 m + 1 voxel quantization) or excessive unmeasured gap (>0.42 m); returns `None` for real cliffs/pits.
#[allow(clippy::too_many_arguments)]
fn walkable_descent_support_z(
    dilated_z: &[i16],
    bx0: usize,
    by0: usize,
    bw: usize,
    bh: usize,
    min_x: f64,
    min_y: f64,
    min_z: f64,
    res: f64,
    robot_xy: [f64; 2],
    ground_z: f64,
    ground_plane: Option<GroundPlane>,
    target_x: f64,
    target_y: f64,
    target_dist: f64,
) -> Option<f64> {
    if target_dist <= 1e-6 {
        return Some(ground_z);
    }
    const MAX_STEP_DROP_M: f64 = 0.26;
    const MAX_STEP_GAP_M: f64 = 0.42;
    const MAX_DESCENT_SLOPE: f64 = 0.96; // ~43.8 deg envelope for 24x28 stairs
    const ROBOT_SUPPORT_R_M: f64 = 0.30;
    let max_step_drop_m = MAX_STEP_DROP_M + res;

    let ux = (target_x - robot_xy[0]) / target_dist;
    let uy = (target_y - robot_xy[1]) / target_dist;
    let target_step = (target_dist / res).ceil().max(1.0) as usize;
    let extra_steps = (MAX_STEP_GAP_M / res).ceil() as usize;

    let mut last_s = 0.0_f64;
    let mut last_z = ground_z;
    let mut peak_z = ground_z;
    let mut lip_s = 0.0_f64;
    let mut lip_z = ground_z;
    let mut descending = false;

    for step in 1..=(target_step + extra_steps) {
        let s = if step < target_step {
            (step as f64) * res
        } else if step == target_step {
            target_dist
        } else {
            target_dist + ((step - target_step) as f64) * res
        };
        let sx_w = robot_xy[0] + ux * s;
        let sy_w = robot_xy[1] + uy * s;
        let lx = cell_floor(sx_w - min_x, res);
        let ly = cell_floor(sy_w - min_y, res);
        if lx < bx0 as i32 || ly < by0 as i32 {
            return None;
        }
        let cx = (lx - bx0 as i32) as usize;
        let cy = (ly - by0 as i32) as usize;
        if cx >= bw || cy >= bh {
            return None;
        }
        let dz_i = dilated_z[cy * bw + cx];
        if dz_i == i16::MIN {
            if !descending && s <= ROBOT_SUPPORT_R_M {
                last_s = s;
                lip_s = s;
            } else if s - last_s > MAX_STEP_GAP_M {
                return None;
            }
            continue;
        }
        if s - last_s > MAX_STEP_GAP_M {
            return None;
        }
        let z_s = min_z + (dz_i as f64 + 0.5) * res;
        let ref_z = ground_plane.map_or(ground_z, |gp| {
            gp.z_at(sx_w - robot_xy[0], sy_w - robot_xy[1]).max(ground_z)
        });
        // On uphill slopes, a drop below the lip across a lip-shadow gap is a ditch, not a crest.
        if ref_z > ground_z + 0.12 && s - last_s > 0.15 && z_s < last_z - 0.10 {
            return None;
        }
        if last_z - z_s > max_step_drop_m {
            return None;
        }
        if !descending {
            if z_s < peak_z - 0.06 {
                descending = true;
                lip_s = last_s;
                lip_z = last_z.min(peak_z);
            } else {
                let clamped = z_s.min(ref_z);
                peak_z = peak_z.max(clamped);
                lip_s = s;
                lip_z = clamped;
            }
        }
        if descending {
            let total_drop = lip_z - z_s;
            let total_run = (s - lip_s).max(0.0);
            if total_drop > max_step_drop_m + MAX_DESCENT_SLOPE * total_run {
                return None;
            }
            if z_s >= peak_z - 0.04 {
                descending = false;
                let clamped = z_s.min(ref_z);
                peak_z = peak_z.max(clamped);
                lip_s = s;
                lip_z = clamped;
            }
        }
        last_s = s;
        // Keep descent envelope monotone so a single dilated spike above a tread cannot manufacture a cliff.
        last_z = if descending {
            last_z.min(z_s)
        } else {
            z_s.min(ref_z)
        };
        if step >= target_step {
            return Some(z_s);
        }
    }
    None
}

const MAX_PLANE_SLOPE: f64 = 0.7812856265067174; // tan(38 deg)

#[derive(Clone, Copy)]
struct GroundPlane {
    z0: f64,
    gx: f64,
    gy: f64,
    ground_z: f64,
    has_uphill: bool,
    clamp_floor: bool,
    area_m2: f64,
    inliers: usize,
    candidates: usize,
}

impl GroundPlane {
    #[inline(always)]
    fn z_at(self, dx: f64, dy: f64) -> f64 {
        let z = self.z0 + self.gx * dx + self.gy * dy;
        if self.clamp_floor {
            z.max(self.ground_z)
        } else if self.has_uphill {
            z
        } else {
            z.min(self.ground_z)
        }
    }
}

// Fit a tilted ground plane `z0 + gx*dx + gy*dy` over near-field floor cells
// (radius 0.45..2.20 m, or up to 2.60 m when fitting an uphill ramp ahead of a flat landing),
// clamped to <= 38 deg slope, with one outlier-trim refit.
#[allow(clippy::too_many_arguments)]
fn fit_near_ground_plane(
    floor_z: &[i16],
    bx0: usize,
    by0: usize,
    bw: usize,
    bh: usize,
    min_x: f64,
    min_y: f64,
    min_z: f64,
    res: f64,
    robot_xy: [f64; 2],
    ground_z: f64,
    skip_z_i: i16,
    uphill_min_z_i: Option<i16>,
) -> Option<GroundPlane> {
    const MIN_R2: f64 = 0.45 * 0.45;
    const MAX_R: f64 = 2.20;
    const UPHILL_MAX_R: f64 = 2.60;
    const TRIM_TOL_M: f64 = 0.18;
    const INLIER_TOL_M: f64 = 0.10;
    const MAX_Z0_ERR_M: f64 = 0.15;

    let max_r = if uphill_min_z_i.is_some() { UPHILL_MAX_R } else { MAX_R };
    let max_r2 = max_r * max_r;
    let cell_area = res * res;
    let r0_i = (((robot_xy[1] - max_r - min_y) / res).floor() as isize - by0 as isize).max(0);
    let r1_i = (((robot_xy[1] + max_r - min_y) / res).ceil() as isize - by0 as isize)
        .min(bh as isize - 1);
    let c0_i = (((robot_xy[0] - max_r - min_x) / res).floor() as isize - bx0 as isize).max(0);
    let c1_i = (((robot_xy[0] + max_r - min_x) / res).ceil() as isize - bx0 as isize)
        .min(bw as isize - 1);
    if r0_i > r1_i || c0_i > c1_i {
        return None;
    }
    let (r0, r1, c0, c1) = (r0_i as usize, r1_i as usize, c0_i as usize, c1_i as usize);

    let solve = |prev: Option<(f64, f64, f64)>| -> Option<(f64, f64, f64)> {
        let mut n = 0.0_f64;
        let (mut sx, mut sy, mut sz) = (0.0, 0.0, 0.0);
        let (mut sxx, mut sxy, mut syy) = (0.0, 0.0, 0.0);
        let (mut sxz, mut syz) = (0.0, 0.0);
        for r in r0..=r1 {
            let dy = min_y + ((by0 + r) as f64 + 0.5) * res - robot_xy[1];
            let dy2 = dy * dy;
            if dy2 > max_r2 {
                continue;
            }
            let row = r * bw;
            for c in c0..=c1 {
                let z_i = floor_z[row + c];
                if let Some(min_up_i) = uphill_min_z_i {
                    if z_i <= min_up_i {
                        continue;
                    }
                } else if z_i == i16::MIN || z_i == skip_z_i {
                    continue;
                }
                let dx = min_x + ((bx0 + c) as f64 + 0.5) * res - robot_xy[0];
                let d2 = dx * dx + dy2;
                if !(MIN_R2..=max_r2).contains(&d2) {
                    continue;
                }
                let dz = (min_z + (z_i as f64 + 0.5) * res) - ground_z;
                if dz.abs() > TRIM_TOL_M + MAX_PLANE_SLOPE * d2.sqrt() {
                    continue;
                }
                if let Some((pz0, pgx, pgy)) = prev {
                    if (dz - (pz0 + pgx * dx + pgy * dy)).abs() > TRIM_TOL_M {
                        continue;
                    }
                }
                n += 1.0;
                sx += dx;
                sy += dy;
                sz += dz;
                sxx += dx * dx;
                sxy += dx * dy;
                syy += dy * dy;
                sxz += dx * dz;
                syz += dy * dz;
            }
        }
        if n < 6.0 || n * cell_area < 0.35 {
            return None;
        }
        let mx = sx / n;
        let my = sy / n;
        let mz = sz / n;
        let cxx = sxx - n * mx * mx;
        let cxy = sxy - n * mx * my;
        let cyy = syy - n * my * my;
        let cxz = sxz - n * mx * mz;
        let cyz = syz - n * my * mz;
        let det = cxx * cyy - cxy * cxy;
        if det <= 1e-3 * n * n {
            return None;
        }
        let mut gx = (cyy * cxz - cxy * cyz) / det;
        let mut gy = (cxx * cyz - cxy * cxz) / det;
        let slope = gx.hypot(gy);
        if !slope.is_finite() {
            return None;
        }
        if slope > MAX_PLANE_SLOPE {
            let s = MAX_PLANE_SLOPE / slope;
            gx *= s;
            gy *= s;
        }
        let dz0 = mz - gx * mx - gy * my;
        if !dz0.is_finite() {
            return None;
        }
        Some((dz0, gx, gy))
    };

    let pass1 = solve(None)?;
    let (dz0, gx, gy) = solve(Some(pass1))?;
    let slope = gx.hypot(gy);
    if uphill_min_z_i.is_some() {
        // Reject flat slabs, overhead slanted planes above ground_z, and planes whose toe
        // intersects ground_z >2.0 m away.
        if slope < 0.18 || dz0 > MAX_Z0_ERR_M || (-dz0).max(0.0) > slope * 2.0 {
            return None;
        }
    } else if dz0.abs() > MAX_Z0_ERR_M {
        return None;
    }

    let mut inliers = 0usize;
    let mut uphill_inliers = 0usize;
    let mut candidates = 0usize;
    let mut min_inlier_dz = f64::INFINITY;
    for r in r0..=r1 {
        let dy = min_y + ((by0 + r) as f64 + 0.5) * res - robot_xy[1];
        let dy2 = dy * dy;
        if dy2 > max_r2 {
            continue;
        }
        let row = r * bw;
        for c in c0..=c1 {
            let z_i = floor_z[row + c];
            if let Some(min_up_i) = uphill_min_z_i {
                if z_i <= min_up_i {
                    continue;
                }
            } else if z_i == i16::MIN || z_i == skip_z_i {
                continue;
            }
            let dx = min_x + ((bx0 + c) as f64 + 0.5) * res - robot_xy[0];
            let d2 = dx * dx + dy2;
            if !(MIN_R2..=max_r2).contains(&d2) {
                continue;
            }
            let dz = (min_z + (z_i as f64 + 0.5) * res) - ground_z;
            if dz.abs() > TRIM_TOL_M + MAX_PLANE_SLOPE * d2.sqrt() {
                continue;
            }
            candidates += 1;
            if (dz - (dz0 + gx * dx + gy * dy)).abs() <= INLIER_TOL_M {
                inliers += 1;
                min_inlier_dz = min_inlier_dz.min(dz);
                if dz > 0.18 {
                    uphill_inliers += 1;
                }
            }
        }
    }
    let area_m2 = (inliers as f64) * cell_area;
    if area_m2 < 0.50 {
        return None;
    }
    if uphill_min_z_i.is_some() && (inliers * 2 < candidates || min_inlier_dz > 0.55) {
        return None;
    }
    Some(GroundPlane {
        z0: ground_z + dz0,
        gx,
        gy,
        ground_z,
        has_uphill: uphill_min_z_i.is_some() || (uphill_inliers as f64) * cell_area >= 0.15,
        clamp_floor: uphill_min_z_i.is_some(),
        area_m2,
        inliers,
        candidates,
    })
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
    evicted_shards: &mut [Vec<u32>; HIT_BOUNDS_SHARDS],
    occ_dec: &mut u32,
    kf_dec: &mut usize,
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

    if first_wi == last_wi {
        let mask = start_mask & end_mask;
        let mut had_any = false;
        if has_occ {
            let mut w = occ_slice[first_wi] & mask;
            if w != 0 {
                had_any = true;
                occ_slice[first_wi] &= !w;
                *occ_dec += w.count_ones();
                let word_base = z_base + (first_wi << 6);
                while w != 0 {
                    let p = (word_base + w.trailing_zeros() as usize) as u32;
                    w &= w - 1;
                    evicted_shards[hit_bounds_shard(p)].push(p);
                }
            }
        }
        if has_kf {
            let kf = kf_slice[first_wi] & mask;
            if kf != 0 {
                had_any = true;
                *kf_dec += kf.count_ones() as usize;
                kf_slice[first_wi] &= !mask;
                sat_slice[first_wi] &= !mask;
            }
        }
        if had_any {
            lo_slice[rel_start..rel_end].fill(0);
        }
        return;
    }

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
            let mut w = occ_slice[wi] & mask;
            if w != 0 {
                had_any = true;
                occ_slice[wi] &= !w;
                *occ_dec += w.count_ones();
                let word_base = z_base + (wi << 6);
                while w != 0 {
                    let p = (word_base + w.trailing_zeros() as usize) as u32;
                    w &= w - 1;
                    evicted_shards[hit_bounds_shard(p)].push(p);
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
            let kf = kf_slice[wi] & mask;
            if kf != 0 {
                had_any = true;
                *kf_dec += kf.count_ones() as usize;
                kf_slice[wi] &= !mask;
                sat_slice[wi] &= !mask;
            }
        }
    }
    if had_any {
        lo_slice[rel_start..rel_end].fill(0);
    }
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
            inflated_count: 0,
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
            known_free_bits: vec![0; words + 2],
            saturated_free_bits: vec![0; words + 2],
            z_occ_counts: vec![0; sz],
            z_has_kf: vec![false; sz],
            measured_row_bits: vec![0; sz * plane_words_padded],
            measured_slice_nonempty: vec![false; sz],
            inflated_row_bits: vec![0; sz * plane_words_padded],
            z_inf_counts: vec![0; sz],
            measured_packed: if pack_cached { vec![0; bitmap_bytes] } else { Vec::new() },
            inflated_packed: if pack_cached { vec![0; bitmap_bytes] } else { Vec::new() },
            occ_z_dirty: vec![0; z_words],
            inf_z_dirty: vec![0; z_words],
            all_slices_dirty: false,
            tmp_z_plane: vec![0; plane_words_padded],
            dilate_scratch: Vec::new(),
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
            neg_floor_z: Vec::new(),
            neg_horiz_z: Vec::new(),
            neg_dilated_z: Vec::new(),
            neg_raw: Vec::new(),
            neg_confirmed: Vec::new(),
            neg_cand_bits: Vec::new(),
            neg_inflated_2d: Vec::new(),
            neg_list: Vec::new(),
            neg_shadow: Vec::new(),
            neg_mapped_z: Vec::new(),
            neg_mapped_dist2: Vec::new(),
        })
    }

    pub fn clear(&mut self) {
        self.log_odds.fill(0);
        self.occupied_bits.fill(0);
        self.known_free_bits.fill(0);
        self.saturated_free_bits.fill(0);
        self.z_occ_counts.fill(0);
        self.z_has_kf.fill(false);
        self.measured_row_bits.fill(0);
        self.measured_slice_nonempty.fill(false);
        self.inflated_row_bits.fill(0);
        self.z_inf_counts.fill(0);
        self.measured_packed.fill(0);
        self.inflated_packed.fill(0);
        self.occ_z_dirty.fill(0);
        self.inf_z_dirty.fill(0);
        self.all_slices_dirty = false;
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
        self.inflated_count = 0;
        self.known_free_count = 0;
        if self.generation > 0 {
            self.generation = self.generation.wrapping_add(1);
        }
    }

    pub fn clear_occupied_box(&mut self, min_xyz: [f64; 3], max_xyz: [f64; 3]) -> usize {
        self.clear_occupied_box_impl(min_xyz, max_xyz, false, true)
    }

    /// Clear occupied voxels inside `[min_xyz, max_xyz]` without flushing inflation yet.
    /// Callers batching multiple box clears right before `update()` avoid redundant `flush_inflation()`.
    pub fn clear_occupied_box_deferred(&mut self, min_xyz: [f64; 3], max_xyz: [f64; 3]) -> usize {
        self.clear_occupied_box_impl(min_xyz, max_xyz, false, false)
    }

    /// Clear transient occupied voxels inside `[min_xyz, max_xyz]` while preserving saturated
    /// static wall/structure cells (`log_odds >= L_MAX`) so dynamic wakes near walls do not carve them.
    pub fn clear_transient_occupied_box(&mut self, min_xyz: [f64; 3], max_xyz: [f64; 3]) -> usize {
        self.clear_occupied_box_impl(min_xyz, max_xyz, true, true)
    }

    /// Deferred variant of `clear_transient_occupied_box` for batching right before `update()`.
    pub fn clear_transient_occupied_box_deferred(
        &mut self,
        min_xyz: [f64; 3],
        max_xyz: [f64; 3],
    ) -> usize {
        self.clear_occupied_box_impl(min_xyz, max_xyz, true, false)
    }

    fn clear_occupied_box_impl(
        &mut self,
        min_xyz: [f64; 3],
        max_xyz: [f64; 3],
        preserve_saturated: bool,
        flush: bool,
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
            if flush {
                self.flush_inflation();
            }
            self.generation = self.generation.wrapping_add(1);
        }
        cleared
    }

    pub fn hit_bounds_count(&self) -> usize {
        self.hit_bounds.len()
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
        LocalMapMeta {
            size_x: self.sx,
            size_y: self.sy,
            size_z: self.sz,
            resolution_m: res,
            min_xyz,
            max_xyz,
            generation: self.generation,
            occupied_cells: self.occupied_count,
            inflated_cells: self.inflated_count,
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

    // Rebuild logical measured/inflated caches ONLY for dirty Z-slices via SWAR 2D dilation.
    fn flush_inflation(&mut self) {
        if !self.all_slices_dirty && self.occ_z_dirty.iter().all(|&w| w == 0) {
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
        let full_rebuild = self.all_slices_dirty;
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
            self.occ_z_dirty.iter().map(|w| w.count_ones() as usize).sum()
        };

        if !full_rebuild {
            self.inf_z_dirty.fill(0);
            for wi in 0..self.occ_z_dirty.len() {
                let mut w = self.occ_z_dirty[wi];
                while w != 0 {
                    let lz = (wi << 6) + w.trailing_zeros() as usize;
                    w &= w - 1;
                    let nz0 = (lz as i32 + self.dz_min).max(0);
                    let nz1 = (lz as i32 + self.dz_max).min(sz as i32 - 1);
                    if nz0 <= nz1 {
                        for nz in nz0 as usize..=nz1 as usize {
                            set_bit(&mut self.inf_z_dirty, nz);
                        }
                    }
                }
            }
        }

        if dirty_meas_cnt >= 6 && worker_pool::worker_threads() > 1 {
            let (lz0, lz1) = if full_rebuild {
                (0, sz)
            } else {
                active_bit_span(&self.occ_z_dirty, sz).unwrap_or((0, 0))
            };
            let occ_z_dirty = &self.occ_z_dirty;
            let pack_slice = if pack_cached {
                &mut self.measured_packed[lz0 * slice_bytes..lz1 * slice_bytes]
            } else {
                &mut []
            };
            worker_pool::parallel_for_chunks_mut3(
                lz1 - lz0,
                &mut self.measured_row_bits[lz0 * pwp..lz1 * pwp],
                pwp,
                pack_slice,
                meas_pack_unit,
                &mut self.measured_slice_nonempty[lz0..lz1],
                1,
                1,
                |rel_start, rel_end, meas_rows_sub, meas_pack_sub, nonempty_sub| {
                    for off in 0..(rel_end - rel_start) {
                        let lz = lz0 + rel_start + off;
                        if !full_rebuild && !test_bit(occ_z_dirty, lz) {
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
                if !full_rebuild && !test_bit(&self.occ_z_dirty, lz) {
                    continue;
                }
                let packed = if pack_cached {
                    &mut self.measured_packed[lz * slice_bytes..(lz + 1) * slice_bytes]
                } else {
                    &mut []
                };
                refresh_slice(
                    wrap_add(rz, lz, sz),
                    &mut self.measured_row_bits[lz * pwp..(lz + 1) * pwp],
                    packed,
                    &mut self.measured_slice_nonempty[lz],
                );
            }
        }
        self.all_slices_dirty = false;
        self.occ_z_dirty.fill(0);

        let (dz_min, dz_max) = (self.dz_min, self.dz_max);
        let dirty_inf_cnt: usize = if full_rebuild {
            sz
        } else {
            self.inf_z_dirty.iter().map(|w| w.count_ones() as usize).sum()
        };
        let meas_rows = &self.measured_row_bits;
        let meas_nonempty = &self.measured_slice_nonempty;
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
                active_bit_span(&self.inf_z_dirty, sz).unwrap_or((0, 0))
            };
            let inf_z_dirty = &self.inf_z_dirty;
            let pack_slice = if pack_cached {
                &mut self.inflated_packed[nz0 * slice_bytes..nz1 * slice_bytes]
            } else {
                &mut []
            };
            worker_pool::parallel_for_chunks_mut3(
                nz1 - nz0,
                &mut self.inflated_row_bits[nz0 * pwp..nz1 * pwp],
                pwp,
                pack_slice,
                meas_pack_unit,
                &mut self.z_inf_counts[nz0..nz1],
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
            self.inflated_count = self.z_inf_counts.iter().map(|&c| c as usize).sum();
            return;
        }

        for nz in 0..sz {
            if !full_rebuild && !test_bit(&self.inf_z_dirty, nz) {
                continue;
            }
            let prev = self.z_inf_counts[nz] as usize;
            let packed = if pack_cached {
                &mut self.inflated_packed[nz * slice_bytes..(nz + 1) * slice_bytes]
            } else {
                &mut []
            };
            inflate_slice(
                nz,
                &mut self.inflated_row_bits[nz * pwp..(nz + 1) * pwp],
                packed,
                &mut self.z_inf_counts[nz],
                &mut self.tmp_z_plane,
                &mut self.dilate_scratch,
            );
            self.inflated_count = self.inflated_count - prev + self.z_inf_counts[nz] as usize;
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
        // Saturated L_MAX cells are guaranteed occupied, non-free, and non-saturated-free.
        if cur == L_MAX {
            return;
        }
        if cur == L_MIN {
            clear_bit(&mut self.saturated_free_bits, p);
        }
        let next = cur.saturating_add(L_HIT).min(L_MAX);
        self.log_odds[p] = next;
        if !test_bit(&self.occupied_bits, p) {
            set_bit(&mut self.occupied_bits, p);
            self.occupied_count += 1;
            let pz = wrap_add(self.ring[2], lz, self.sz);
            self.z_occ_counts[pz] += 1;
            set_bit(&mut self.occ_z_dirty, lz);
        }
        if test_bit(&self.known_free_bits, p) {
            clear_bit(&mut self.known_free_bits, p);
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
        if !test_bit(&self.known_free_bits, p) {
            set_bit(&mut self.known_free_bits, p);
            self.known_free_count += 1;
            self.z_has_kf[pz] = true;
        }
    }

    #[inline(always)]
    fn evict_row_range(&mut self, run_start: usize, run_len: usize, pz: usize) {
        if run_len == 0 {
            return;
        }
        let end = run_start + run_len;
        let first_wi = run_start >> 6;
        let last_wi = (end - 1) >> 6;
        let start_mask = u64::MAX << (run_start & 63);
        let end_off = end & 63;
        let end_mask = if end_off == 0 {
            u64::MAX
        } else {
            (1u64 << end_off) - 1
        };

        if first_wi == last_wi {
            let mask = start_mask & end_mask;
            let mut had_any = false;
            if self.z_occ_counts[pz] > 0 {
                let mut w = self.occupied_bits[first_wi] & mask;
                if w != 0 {
                    had_any = true;
                    self.occupied_bits[first_wi] &= !w;
                    let cnt = w.count_ones() as usize;
                    self.occupied_count -= cnt;
                    self.z_occ_counts[pz] -= cnt as u32;
                    while w != 0 {
                        let p = (first_wi << 6) + w.trailing_zeros() as usize;
                        w &= w - 1;
                        self.hit_bounds.remove(p as u32);
                    }
                }
            }
            if self.z_has_kf[pz] {
                let kf = self.known_free_bits[first_wi] & mask;
                if kf != 0 {
                    had_any = true;
                    self.known_free_count -= kf.count_ones() as usize;
                    self.known_free_bits[first_wi] &= !mask;
                    self.saturated_free_bits[first_wi] &= !mask;
                }
            }
            // Invariant: log_odds[p] != 0 implies occupied_bits[p] || known_free_bits[p].
            if had_any {
                self.log_odds[run_start..end].fill(0);
            }
            return;
        }

        let mut had_any = false;
        if self.z_occ_counts[pz] > 0 {
            let mut wi = first_wi;
            loop {
                let mut mask = u64::MAX;
                if wi == first_wi {
                    mask &= start_mask;
                }
                if wi == last_wi {
                    mask &= end_mask;
                }
                let mut w = self.occupied_bits[wi] & mask;
                if w != 0 {
                    had_any = true;
                    self.occupied_bits[wi] &= !w;
                    let cnt = w.count_ones() as usize;
                    self.occupied_count -= cnt;
                    self.z_occ_counts[pz] -= cnt as u32;
                    while w != 0 {
                        let p = (wi << 6) + w.trailing_zeros() as usize;
                        w &= w - 1;
                        self.hit_bounds.remove(p as u32);
                    }
                }
                if wi == last_wi {
                    break;
                }
                wi += 1;
            }
        }
        if self.z_has_kf[pz] {
            let removed = clear_bit_range(&mut self.known_free_bits, run_start, run_len);
            if removed > 0 {
                had_any = true;
                self.known_free_count -= removed;
                clear_bit_range(&mut self.saturated_free_bits, run_start, run_len);
            }
        }
        if had_any {
            self.log_odds[run_start..end].fill(0);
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

    fn evict_slices_parallel<F>(&mut self, evict_slice: F)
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
        let z_has_kf = &self.z_has_kf;
        let occ_removed = AtomicUsize::new(0);
        let kf_removed = AtomicUsize::new(0);
        let z_occ_dec: [AtomicU32; 256] = std::array::from_fn(|_| AtomicU32::new(0));
        let shard_evicts: [Mutex<Vec<u32>>; HIT_BOUNDS_SHARDS] =
            std::array::from_fn(|_| Mutex::new(Vec::new()));

        worker_pool::parallel_for_chunks_mut4(
            sz,
            &mut self.log_odds[..sz * plane],
            plane,
            &mut self.occupied_bits[..sz * slice_words],
            slice_words,
            &mut self.known_free_bits[..sz * slice_words],
            slice_words,
            &mut self.saturated_free_bits[..sz * slice_words],
            slice_words,
            2,
            |pz_start, pz_end, lo_sub, occ_sub, kf_sub, sat_sub| {
                let mut local_occ = 0usize;
                let mut local_kf = 0usize;
                let mut local_shards: [Vec<u32>; HIT_BOUNDS_SHARDS] =
                    std::array::from_fn(|_| Vec::new());
                for off in 0..(pz_end - pz_start) {
                    let pz = pz_start + off;
                    let has_occ = z_occ_counts[pz] > 0;
                    let has_kf = z_has_kf[pz];
                    if !has_occ && !has_kf {
                        continue;
                    }
                    let lo_s = &mut lo_sub[off * plane..(off + 1) * plane];
                    let occ_s = &mut occ_sub[off * slice_words..(off + 1) * slice_words];
                    let kf_s = &mut kf_sub[off * slice_words..(off + 1) * slice_words];
                    let sat_s = &mut sat_sub[off * slice_words..(off + 1) * slice_words];
                    let mut slice_occ_dec = 0u32;
                    evict_slice(
                        lo_s,
                        occ_s,
                        kf_s,
                        sat_s,
                        pz * plane,
                        has_occ,
                        has_kf,
                        &mut local_shards,
                        &mut slice_occ_dec,
                        &mut local_kf,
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
                if local_kf > 0 {
                    kf_removed.fetch_add(local_kf, Ordering::Relaxed);
                }
            },
        );

        let total_occ = occ_removed.load(Ordering::Relaxed);
        self.occupied_count -= total_occ;
        self.known_free_count -= kf_removed.load(Ordering::Relaxed);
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

        if (plane & 63) == 0
            && (16..=256).contains(&sz)
            && worker_pool::worker_threads() > 1
            && worker_pool::is_uncontended()
        {
            self.evict_slices_parallel(
                |lo_s, occ_s, kf_s, sat_s, z_base, has_occ, has_kf, shards, occ_dec, kf_dec| {
                    for py in 0..sy {
                        let row = py * sx;
                        evict_slice_range(
                            lo_s,
                            occ_s,
                            kf_s,
                            sat_s,
                            row + px_start,
                            first,
                            z_base,
                            has_occ,
                            has_kf,
                            shards,
                            occ_dec,
                            kf_dec,
                        );
                        if second > 0 {
                            evict_slice_range(
                                lo_s, occ_s, kf_s, sat_s, row, second, z_base, has_occ, has_kf,
                                shards, occ_dec, kf_dec,
                            );
                        }
                    }
                },
            );
        } else {
            for pz in 0..sz {
                if self.z_occ_counts[pz] == 0 && !self.z_has_kf[pz] {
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

        if (plane & 63) == 0
            && (16..=256).contains(&sz)
            && worker_pool::worker_threads() > 1
            && worker_pool::is_uncontended()
        {
            self.evict_slices_parallel(
                |lo_s, occ_s, kf_s, sat_s, z_base, has_occ, has_kf, shards, occ_dec, kf_dec| {
                    for ly in evict_start..evict_end {
                        let py = wrap_add(ry_old, ly, sy);
                        evict_slice_range(
                            lo_s,
                            occ_s,
                            kf_s,
                            sat_s,
                            py * sx,
                            sx,
                            z_base,
                            has_occ,
                            has_kf,
                            shards,
                            occ_dec,
                            kf_dec,
                        );
                    }
                },
            );
        } else {
            for pz in 0..sz {
                if self.z_occ_counts[pz] == 0 && !self.z_has_kf[pz] {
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
            if self.z_occ_counts[pz] == 0 && !self.z_has_kf[pz] {
                continue;
            }
            let slice_start = pz * plane;
            self.evict_row_range(slice_start, plane, pz);
            self.z_occ_counts[pz] = 0;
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
        let origin_in_box = dn_bx <= 0.0
            && dp_bx >= 0.0
            && dn_by <= 0.0
            && dp_by >= 0.0
            && dn_bz <= 0.0
            && dp_bz >= 0.0;
        let clip_ray = |rdx: f64, rdy: f64, rdz: f64| -> Option<(f64, f64, f64)> {
            let mut exit_t = f64::MAX;
            if origin_in_box {
                if rdx > 1e-12 {
                    let t = dp_bx / rdx;
                    if t > 0.0 && t < exit_t { exit_t = t; }
                } else if rdx < -1e-12 {
                    let t = dn_bx / rdx;
                    if t > 0.0 && t < exit_t { exit_t = t; }
                }
                if rdy > 1e-12 {
                    let t = dp_by / rdy;
                    if t > 0.0 && t < exit_t { exit_t = t; }
                } else if rdy < -1e-12 {
                    let t = dn_by / rdy;
                    if t > 0.0 && t < exit_t { exit_t = t; }
                }
                if rdz > 1e-12 {
                    let t = dp_bz / rdz;
                    if t > 0.0 && t < exit_t { exit_t = t; }
                } else if rdz < -1e-12 {
                    let t = dn_bz / rdz;
                    if t > 0.0 && t < exit_t { exit_t = t; }
                }
            } else {
                for &(d, dp, dn) in &[(rdx, dp_bx, dn_bx), (rdy, dp_by, dn_by), (rdz, dp_bz, dn_bz)] {
                    if d.abs() > 1e-12 {
                        let t1 = dp / d;
                        let t2 = dn / d;
                        if t1 > 0.0 && t1 < exit_t { exit_t = t1; }
                        if t2 > 0.0 && t2 < exit_t { exit_t = t2; }
                    }
                }
            }
            if !exit_t.is_finite() || exit_t >= f64::MAX * 0.5 || exit_t <= 1e-3 {
                return None;
            }
            let t = (exit_t - 1e-3).clamp(0.0, 1.0);
            Some((ox + rdx * t, oy + rdy * t, oz + rdz * t))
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
                const L1_SIZE: usize = 2048;
                const L1_MASK: usize = L1_SIZE - 1;
                let mut cache_phys = [u32::MAX; L1_SIZE];
                let mut cache_sh = [0u8; L1_SIZE];
                let mut cache_idx = [0u32; L1_SIZE];
                let mut l_prev_phys: u32 = u32::MAX;
                let mut l_prev_sh: usize = 0;
                let mut l_prev_idx: usize = usize::MAX;
                let mut l_prev_far_p: u32 = u32::MAX;
                for chunk in points_xyzh[start * 4..end * 4].chunks_exact(4) {
                    let fx = chunk[0];
                    let fy = chunk[1];
                    let fz = chunk[2];
                    let px = fx as f64;
                    let py = fy as f64;
                    let pz = fz as f64;
                    let dx = px - ox;
                    let dy = py - oy;
                    let dz = pz - oz;
                    let dist_sq = dx * dx + dy * dy + dz * dz;
                    if dist_sq.is_nan() || dist_sq < min_r_sq {
                        continue;
                    }
                    if dist_sq <= max_r_sq {
                        let lx_i = fast_floor_i32(px * inv_res) - orig_x;
                        let ly_i = fast_floor_i32(py * inv_res) - orig_y;
                        let lz_i = fast_floor_i32(pz * inv_res) - orig_z;
                        if (lx_i as u32) < (sx_i as u32)
                            && (ly_i as u32) < (sy_i as u32)
                            && (lz_i as u32) < (sz_i as u32)
                        {
                            let ppx = wrap_add(rx, lx_i as usize, sx);
                            let ppy = wrap_add(ry, ly_i as usize, sy);
                            let ppz = wrap_add(rz, lz_i as usize, sz);
                            let phys_u32 = (ppz * plane + ppy * sx + ppx) as u32;
                            if phys_u32 == l_prev_phys && l_prev_idx != usize::MAX {
                                let b = &mut lane.buckets[l_prev_sh][l_prev_idx].bounds;
                                if fx < b[0] { b[0] = fx; }
                                if fy < b[1] { b[1] = fy; }
                                if fz < b[2] { b[2] = fz; }
                                if fx > b[3] { b[3] = fx; }
                                if fy > b[4] { b[4] = fy; }
                                if fz > b[5] { b[5] = fz; }
                                continue;
                            }
                            let h = hit_hash(phys_u32);
                            let slot = (h as usize) & L1_MASK;
                            if cache_phys[slot] == phys_u32 {
                                let sh = cache_sh[slot] as usize;
                                let idx = cache_idx[slot] as usize;
                                let b = &mut lane.buckets[sh][idx].bounds;
                                if fx < b[0] { b[0] = fx; }
                                if fy < b[1] { b[1] = fy; }
                                if fz < b[2] { b[2] = fz; }
                                if fx > b[3] { b[3] = fx; }
                                if fy > b[4] { b[4] = fy; }
                                if fz > b[5] { b[5] = fz; }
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
                        } else if let Some((cx, cy, cz)) = clip_ray(dx, dy, dz) {
                            let clx = fast_floor_i32(cx * inv_res) - orig_x;
                            let cly = fast_floor_i32(cy * inv_res) - orig_y;
                            let clz = fast_floor_i32(cz * inv_res) - orig_z;
                            if (clx as u32) < (sx_i as u32)
                                && (cly as u32) < (sy_i as u32)
                                && (clz as u32) < (sz_i as u32)
                            {
                                let phys = (wrap_add(rz, clz as usize, sz) * plane
                                    + wrap_add(ry, cly as usize, sy) * sx
                                    + wrap_add(rx, clx as usize, sx)) as u32;
                                if phys != l_prev_far_p {
                                    l_prev_far_p = phys;
                                    lane.far_targets.push(RayTarget {
                                        p: phys,
                                        ex: cx,
                                        ey: cy,
                                        ez: cz,
                                        lx: clx,
                                        ly: cly,
                                        lz: clz,
                                    });
                                }
                            }
                        }
                    } else {
                        if !dist_sq.is_finite() {
                            continue;
                        }
                        let scale = max_r / dist_sq.sqrt();
                        let mut ex = ox + dx * scale;
                        let mut ey = oy + dy * scale;
                        let mut ez = oz + dz * scale;
                        let mut lx_i = fast_floor_i32(ex * inv_res) - orig_x;
                        let mut ly_i = fast_floor_i32(ey * inv_res) - orig_y;
                        let mut lz_i = fast_floor_i32(ez * inv_res) - orig_z;
                        let in_box = (lx_i as u32) < (sx_i as u32)
                            && (ly_i as u32) < (sy_i as u32)
                            && (lz_i as u32) < (sz_i as u32);
                        let ok = if in_box {
                            true
                        } else if let Some((cx, cy, cz)) = clip_ray(ex - ox, ey - oy, ez - oz) {
                            ex = cx;
                            ey = cy;
                            ez = cz;
                            lx_i = fast_floor_i32(ex * inv_res) - orig_x;
                            ly_i = fast_floor_i32(ey * inv_res) - orig_y;
                            lz_i = fast_floor_i32(ez * inv_res) - orig_z;
                            (lx_i as u32) < (sx_i as u32)
                                && (ly_i as u32) < (sy_i as u32)
                                && (lz_i as u32) < (sz_i as u32)
                        } else {
                            false
                        };
                        if ok {
                            let phys = (wrap_add(rz, lz_i as usize, sz) * plane
                                + wrap_add(ry, ly_i as usize, sy) * sx
                                + wrap_add(rx, lx_i as usize, sx)) as u32;
                            if phys != l_prev_far_p {
                                l_prev_far_p = phys;
                                lane.far_targets.push(RayTarget {
                                    p: phys,
                                    ex,
                                    ey,
                                    ez,
                                    lx: lx_i,
                                    ly: ly_i,
                                    lz: lz_i,
                                });
                            }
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
                let fx = chunk[0];
                let fy = chunk[1];
                let fz = chunk[2];
                let px = fx as f64;
                let py = fy as f64;
                let pz = fz as f64;
                let dx = px - ox;
                let dy = py - oy;
                let dz = pz - oz;
                let dist_sq = dx * dx + dy * dy + dz * dz;
                if dist_sq.is_nan() || dist_sq < min_r_sq {
                    continue;
                }
                if dist_sq <= max_r_sq {
                    let lx_i = fast_floor_i32(px * inv_res) - orig_x;
                    let ly_i = fast_floor_i32(py * inv_res) - orig_y;
                    let lz_i = fast_floor_i32(pz * inv_res) - orig_z;
                    if (lx_i as u32) < (sx_i as u32)
                        && (ly_i as u32) < (sy_i as u32)
                        && (lz_i as u32) < (sz_i as u32)
                    {
                        let lx = lx_i as usize;
                        let ly = ly_i as usize;
                        let lz = lz_i as usize;
                        let ppx = wrap_add(rx, lx, sx);
                        let ppy = wrap_add(ry, ly, sy);
                        let ppz = wrap_add(rz, lz, sz);
                        let phys = ppz * plane + ppy * sx + ppx;
                        let phys_u32 = phys as u32;
                        if phys_u32 == prev_phys && prev_idx != usize::MAX {
                            let b = &mut self.hit_bounds.shards[prev_sh].map.bounds[prev_idx];
                            if fx < b[0] { b[0] = fx; }
                            if fy < b[1] { b[1] = fy; }
                            if fz < b[2] { b[2] = fz; }
                            if fx > b[3] { b[3] = fx; }
                            if fy > b[4] { b[4] = fy; }
                            if fz > b[5] { b[5] = fz; }
                            continue;
                        }
                        let (sh, idx, first_this_scan) =
                            self.hit_bounds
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
                    } else if let Some((cx, cy, cz)) = clip_ray(dx, dy, dz) {
                        let clx = fast_floor_i32(cx * inv_res) - orig_x;
                        let cly = fast_floor_i32(cy * inv_res) - orig_y;
                        let clz = fast_floor_i32(cz * inv_res) - orig_z;
                        if (clx as u32) < (sx_i as u32)
                            && (cly as u32) < (sy_i as u32)
                            && (clz as u32) < (sz_i as u32)
                        {
                            let phys = (wrap_add(rz, clz as usize, sz) * plane
                                + wrap_add(ry, cly as usize, sy) * sx
                                + wrap_add(rx, clx as usize, sx)) as u32;
                            if phys != prev_far_p {
                                prev_far_p = phys;
                                self.far_targets.push(RayTarget {
                                    p: phys,
                                    ex: cx,
                                    ey: cy,
                                    ez: cz,
                                    lx: clx,
                                    ly: cly,
                                    lz: clz,
                                });
                            }
                        }
                    }
                } else {
                    if !dist_sq.is_finite() {
                        continue;
                    }
                    let scale = max_r / dist_sq.sqrt();
                    let mut ex = ox + dx * scale;
                    let mut ey = oy + dy * scale;
                    let mut ez = oz + dz * scale;
                    let mut lx_i = fast_floor_i32(ex * inv_res) - orig_x;
                    let mut ly_i = fast_floor_i32(ey * inv_res) - orig_y;
                    let mut lz_i = fast_floor_i32(ez * inv_res) - orig_z;
                    let in_box = (lx_i as u32) < (sx_i as u32)
                        && (ly_i as u32) < (sy_i as u32)
                        && (lz_i as u32) < (sz_i as u32);
                    let ok = if in_box {
                        true
                    } else if let Some((cx, cy, cz)) = clip_ray(ex - ox, ey - oy, ez - oz) {
                        ex = cx;
                        ey = cy;
                        ez = cz;
                        lx_i = fast_floor_i32(ex * inv_res) - orig_x;
                        ly_i = fast_floor_i32(ey * inv_res) - orig_y;
                        lz_i = fast_floor_i32(ez * inv_res) - orig_z;
                        (lx_i as u32) < (sx_i as u32)
                            && (ly_i as u32) < (sy_i as u32)
                            && (lz_i as u32) < (sz_i as u32)
                    } else {
                        false
                    };
                    if ok {
                        let phys = (wrap_add(rz, lz_i as usize, sz) * plane
                            + wrap_add(ry, ly_i as usize, sy) * sx
                            + wrap_add(rx, lx_i as usize, sx)) as u32;
                        if phys != prev_far_p {
                            prev_far_p = phys;
                            self.far_targets.push(RayTarget {
                                p: phys,
                                ex,
                                ey,
                                ez,
                                lx: lx_i,
                                ly: ly_i,
                                lz: lz_i,
                            });
                        }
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
        let traced_rays =
            if let Some((start_lx, start_ly, start_lz)) = self.world_to_logical(ox, oy, oz) {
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
                // On dense scans (>1500 rays), deduplicate clearing rays to one farthest
                // endpoint per 2x2x2 coarse bucket while keeping 100% of 5 cm hit endpoints
                // in `self.ray_targets` for `apply_hit_phys_deferred`.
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
                    rz,
                    plane,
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
                    inv_res,
                    frac_pos_x,
                    frac_neg_x,
                    frac_pos_y,
                    frac_neg_y,
                    frac_pos_z,
                    frac_neg_z,
                    near_targets,
                    far_targets,
                );
                true
            } else {
                false
            };

        // Exclude this scan's hit endpoints before Phase 2 so hit cells never receive a miss.
        let ray_mask_mut = self.ray_worker_masks[0].as_mut_slice();
        for &p in &self.hit_cells {
            clear_bit(ray_mask_mut, p as usize);
        }

        // Phase 2: dirty-Z-slice sweep with word-level ANDN skipping already-saturated-free
        // cells, updating log_odds/occupancy only for unsaturated cells, then stamping
        // post-hit free neighbor bits on unhit occupied cells before zeroing dirty slices.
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
                let kf_added = AtomicUsize::new(0);
                let z_kf_mask = [
                    AtomicU64::new(0),
                    AtomicU64::new(0),
                    AtomicU64::new(0),
                    AtomicU64::new(0),
                ];
                let occ_miss_words: Mutex<Vec<(usize, u64)>> = Mutex::new(Vec::new());

                worker_pool::parallel_for_chunks_mut3(
                    span,
                    &mut self.log_odds[pz0 * plane..pz1 * plane],
                    plane,
                    &mut self.known_free_bits[pz0 * slice_words..pz1 * slice_words],
                    slice_words,
                    &mut self.saturated_free_bits[pz0 * slice_words..pz1 * slice_words],
                    slice_words,
                    1,
                    |rel_start, rel_end, lo_sub, kf_sub, sat_sub| {
                        let mut local_kf = 0usize;
                        let mut local_z_kf = [0u64; 4];
                        let mut local_occ: Vec<(usize, u64)> = Vec::new();
                        for off in 0..(rel_end - rel_start) {
                            let pz = pz0 + rel_start + off;
                            if !test_bit(ray_z_dirty, pz) {
                                continue;
                            }
                            let wi_base = pz * slice_words;
                            let lo_slice = &mut lo_sub[off * plane..(off + 1) * plane];
                            let kf_slice = &mut kf_sub[off * slice_words..(off + 1) * slice_words];
                            let sat_slice =
                                &mut sat_sub[off * slice_words..(off + 1) * slice_words];
                            let mut slice_kf = false;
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
                                    let kf_w = kf_slice[local_wi];
                                    let newly_free = w_free & !kf_w;
                                    if newly_free != 0 {
                                        kf_slice[local_wi] = kf_w | newly_free;
                                        local_kf += newly_free.count_ones() as usize;
                                        slice_kf = true;
                                    }
                                    let base = local_wi << 6;
                                    let sat_set = apply_miss_word_free(&mut lo_slice[base..base + 64], w_free);
                                    if sat_set != 0 {
                                        sat_slice[local_wi] |= sat_set;
                                    }
                                }
                            }
                            if slice_kf {
                                local_z_kf[pz >> 6] |= 1u64 << (pz & 63);
                            }
                        }
                        if local_kf != 0 {
                            kf_added.fetch_add(local_kf, Ordering::Relaxed);
                        }
                        for i in 0..4 {
                            if local_z_kf[i] != 0 {
                                z_kf_mask[i].fetch_or(local_z_kf[i], Ordering::Relaxed);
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

                self.known_free_count += kf_added.load(Ordering::Relaxed);
                for pz in pz0..pz1 {
                    if (z_kf_mask[pz >> 6].load(Ordering::Relaxed) & (1u64 << (pz & 63))) != 0 {
                        self.z_has_kf[pz] = true;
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
                        self.ray_worker_masks[0][wi] &= self.known_free_bits[wi];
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
                            let kf_w = self.known_free_bits[wi];
                            let newly_free = w & !kf_w;
                            if newly_free != 0 {
                                self.known_free_bits[wi] = kf_w | newly_free;
                                self.known_free_count += newly_free.count_ones() as usize;
                                if base < pz * plane && pz > 0 {
                                    self.z_has_kf[pz - 1] = true;
                                }
                                self.z_has_kf[pz] = true;
                                if base + 64 > (pz + 1) * plane && pz + 1 < sz {
                                    self.z_has_kf[pz + 1] = true;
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
                            }
                        } else {
                            while w != 0 {
                                let tz = w.trailing_zeros() as usize;
                                w &= w - 1;
                                let p = base + tz;
                                self.apply_miss_phys_deferred(p);
                            }
                            // Leave only known-free ray cells so neighbor probes need one bitset.
                            self.ray_worker_masks[0][wi] &= self.known_free_bits[wi];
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
                let occ_added = AtomicUsize::new(0);
                let kf_subbed = AtomicUsize::new(0);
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
                    &mut self.known_free_bits[pz0 * slice_words..pz1 * slice_words],
                    slice_words,
                    &mut self.saturated_free_bits[pz0 * slice_words..pz1 * slice_words],
                    slice_words,
                    1,
                    |rel_start, rel_end, lo_sub, occ_sub, kf_sub, sat_sub| {
                        let mut local_occ = 0usize;
                        let mut local_kf = 0usize;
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
                            let kf_s = &mut kf_sub[off * slice_words..(off + 1) * slice_words];
                            let sat_s = &mut sat_sub[off * slice_words..(off + 1) * slice_words];
                            let z_base = pz * plane;
                            let mut slice_occ = 0u32;
                            for &p_u32 in &sorted[s0..s1] {
                                let rel_p = (p_u32 as usize) - z_base;
                                let cur = lo_s[rel_p];
                                if cur == L_MAX {
                                    continue;
                                }
                                if cur == L_MIN {
                                    clear_bit(sat_s, rel_p);
                                }
                                lo_s[rel_p] = cur.saturating_add(L_HIT).min(L_MAX);
                                if !test_bit(occ_s, rel_p) {
                                    set_bit(occ_s, rel_p);
                                    slice_occ += 1;
                                }
                                if test_bit(kf_s, rel_p) {
                                    clear_bit(kf_s, rel_p);
                                    local_kf += 1;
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
                        if local_kf > 0 {
                            kf_subbed.fetch_add(local_kf, Ordering::Relaxed);
                        }
                    },
                );

                self.occupied_count += occ_added.load(Ordering::Relaxed);
                self.known_free_count -= kf_subbed.load(Ordering::Relaxed);
                for pz in pz0..pz1 {
                    let d = z_occ_add[pz].load(Ordering::Relaxed);
                    if d != 0 {
                        self.z_occ_counts[pz] += d;
                    }
                }
                for (dst, src) in self.occ_z_dirty.iter_mut().zip(occ_dirty_atom.iter()) {
                    *dst |= src.load(Ordering::Relaxed);
                }
            }
        } else {
            for i in 0..self.ray_targets.len() {
                let t = self.ray_targets[i];
                self.apply_hit_phys_deferred(t.p as usize, t.lz as usize);
            }
        }
        let geom_changed = self.generation < 2
            || self.all_slices_dirty
            || self.occ_z_dirty.iter().any(|&w| w != 0)
            || self.known_free_count != prev_kf;
        self.flush_inflation();

        self.scan_seq = next_scan;
        if geom_changed {
            self.generation = self.generation.wrapping_add(1);
        }
        self.meta()
    }

    // Overwrites every byte in out[..self.bitmap_bytes] (zeroing unused tail bits when
    // total_cells % 8 != 0) so callers can pass uninitialized or recycled buffers safely.
    fn pack_bitset(&self, bits: &[u64], out: &mut [u8]) {
        let out = &mut out[..self.bitmap_bytes];
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let plane = self.plane_xy;

        if sx & 7 == 0 {
            let row_bytes = sx >> 3;
            let plane_bytes = plane >> 3;
            if rx == 0 {
                if ry == 0 {
                    let first_bytes = (sz - rz) * plane_bytes;
                    copy_bytes_from_u64(bits, rz * plane_bytes, &mut out[..first_bytes]);
                    if rz > 0 {
                        copy_bytes_from_u64(bits, 0, &mut out[first_bytes..]);
                    }
                } else {
                    let first_y_bytes = (sy - ry) * row_bytes;
                    let second_y_bytes = ry * row_bytes;
                    for lz in 0..sz {
                        let p_plane_byte = wrap_add(rz, lz, sz) * plane_bytes;
                        let l_plane_byte = lz * plane_bytes;
                        copy_bytes_from_u64(
                            bits,
                            p_plane_byte + second_y_bytes,
                            &mut out[l_plane_byte..l_plane_byte + first_y_bytes],
                        );
                        copy_bytes_from_u64(
                            bits,
                            p_plane_byte,
                            &mut out[l_plane_byte + first_y_bytes..l_plane_byte + plane_bytes],
                        );
                    }
                }
                return;
            }
            if rx & 7 == 0 {
                let rx_bytes = rx >> 3;
                let first_bytes = row_bytes - rx_bytes;
                let y_split = sy - ry;
                for lz in 0..sz {
                    let p_plane_byte = wrap_add(rz, lz, sz) * plane_bytes;
                    let l_plane_byte = lz * plane_bytes;
                    for ly in 0..y_split {
                        let p_row = p_plane_byte + (ry + ly) * row_bytes;
                        let l_row = l_plane_byte + ly * row_bytes;
                        copy_bytes_from_u64(
                            bits,
                            p_row + rx_bytes,
                            &mut out[l_row..l_row + first_bytes],
                        );
                        copy_bytes_from_u64(
                            bits,
                            p_row,
                            &mut out[l_row + first_bytes..l_row + row_bytes],
                        );
                    }
                    for py in 0..ry {
                        let p_row = p_plane_byte + py * row_bytes;
                        let l_row = l_plane_byte + (y_split + py) * row_bytes;
                        copy_bytes_from_u64(
                            bits,
                            p_row + rx_bytes,
                            &mut out[l_row..l_row + first_bytes],
                        );
                        copy_bytes_from_u64(
                            bits,
                            p_row,
                            &mut out[l_row + first_bytes..l_row + row_bytes],
                        );
                    }
                }
                return;
            }
            let y_split = sy - ry;
            if sx == 224 {
                let k = rx >> 6;
                let sh = (rx & 63) as u32;
                for lz in 0..sz {
                    let p_plane = wrap_add(rz, lz, sz) * plane;
                    let l_plane_byte = lz * plane_bytes;
                    for ly in 0..y_split {
                        let p_row = p_plane + (ry + ly) * 224;
                        let l_row = l_plane_byte + ly * 28;
                        pack_row_224_u64(bits, p_row, k, sh, &mut out[l_row..l_row + 28]);
                    }
                    for py in 0..ry {
                        let p_row = p_plane + py * 224;
                        let l_row = l_plane_byte + (y_split + py) * 28;
                        pack_row_224_u64(bits, p_row, k, sh, &mut out[l_row..l_row + 28]);
                    }
                }
                return;
            }
            if sx == 200 {
                let k = rx >> 6;
                let sh = (rx & 63) as u32;
                for lz in 0..sz {
                    let p_plane = wrap_add(rz, lz, sz) * plane;
                    let l_plane_byte = lz * plane_bytes;
                    for ly in 0..y_split {
                        let p_row = p_plane + (ry + ly) * 200;
                        let l_row = l_plane_byte + ly * 25;
                        pack_row_200_u64(bits, p_row, k, sh, &mut out[l_row..l_row + 25]);
                    }
                    for py in 0..ry {
                        let p_row = p_plane + py * 200;
                        let l_row = l_plane_byte + (y_split + py) * 25;
                        pack_row_200_u64(bits, p_row, k, sh, &mut out[l_row..l_row + 25]);
                    }
                }
                return;
            }
            let first_x = sx - rx;
            let full_before = first_x >> 6;
            let wrap_n1 = first_x & 63;
            let wrap_mask1 = if wrap_n1 == 0 { 0 } else { (1u64 << wrap_n1) - 1 };
            for lz in 0..sz {
                let p_plane = wrap_add(rz, lz, sz) * plane;
                let l_plane_byte = lz * plane_bytes;
                for ly in 0..y_split {
                    let p_row = p_plane + (ry + ly) * sx;
                    let l_row = l_plane_byte + ly * row_bytes;
                    pack_row_unaligned_u64(
                        bits,
                        p_row,
                        sx,
                        rx,
                        first_x,
                        full_before,
                        wrap_n1,
                        wrap_mask1,
                        &mut out[l_row..l_row + row_bytes],
                    );
                }
                for py in 0..ry {
                    let p_row = p_plane + py * sx;
                    let l_row = l_plane_byte + (y_split + py) * row_bytes;
                    pack_row_unaligned_u64(
                        bits,
                        p_row,
                        sx,
                        rx,
                        first_x,
                        full_before,
                        wrap_n1,
                        wrap_mask1,
                        &mut out[l_row..l_row + row_bytes],
                    );
                }
            }
            return;
        }

        // General non-byte-aligned sx (e.g. sx=220 in navd): 64-bit streaming accumulator
        // overwrites out directly at word width and zeroes unused tail bits.
        let first_x = sx - rx;
        let mut acc = 0u64;
        let mut acc_bits = 0u32;
        let mut out_byte = 0usize;
        for lz in 0..sz {
            let p_plane = wrap_add(rz, lz, sz) * plane;
            for ly in 0..sy {
                let p_row = p_plane + wrap_add(ry, ly, sy) * sx;
                push_bits_to_stream(
                    bits,
                    p_row + rx,
                    first_x,
                    &mut acc,
                    &mut acc_bits,
                    out,
                    &mut out_byte,
                );
                if rx > 0 {
                    push_bits_to_stream(
                        bits,
                        p_row,
                        rx,
                        &mut acc,
                        &mut acc_bits,
                        out,
                        &mut out_byte,
                    );
                }
            }
        }
        if out_byte < out.len() {
            let bytes = acc.to_le_bytes();
            let rem = out.len() - out_byte;
            out[out_byte..].copy_from_slice(&bytes[..rem]);
        }
    }

    pub fn pack_inflated(&self, out: &mut [u8]) {
        let out = &mut out[..self.bitmap_bytes];
        if self.pack_cached {
            out.copy_from_slice(&self.inflated_packed);
        } else {
            pack_all_rows_to_bytes(
                &self.inflated_row_bits,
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
        if self.pack_cached {
            out.copy_from_slice(&self.measured_packed);
        } else {
            pack_all_rows_to_bytes(
                &self.measured_row_bits,
                self.sx,
                self.sy,
                self.sz,
                self.row_words,
                out,
            );
        }
    }

    pub fn pack_known_free(&self, out: &mut [u8]) {
        let out = &mut out[..self.bitmap_bytes];
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let plane = self.plane_xy;
        if (sx & 7) == 0 && sz >= 16 && worker_pool::worker_threads() > 1 {
            let row_bytes = sx >> 3;
            let plane_bytes = plane >> 3;
            let y_split = sy - ry;
            let bits = &self.known_free_bits;
            let z_has_kf = &self.z_has_kf;
            let first_x = sx - rx;
            let full_before = first_x >> 6;
            let wrap_n1 = first_x & 63;
            let wrap_mask1 = if wrap_n1 == 0 { 0 } else { (1u64 << wrap_n1) - 1 };
            let k200 = rx >> 6;
            let sh200 = (rx & 63) as u32;
            let rx_bytes = rx >> 3;
            let first_bytes = row_bytes - rx_bytes;
            let first_y_bytes = y_split * row_bytes;
            let second_y_bytes = ry * row_bytes;
            worker_pool::parallel_for_chunks_mut(out, plane_bytes, 2, |lz_start, out_sub| {
                let n_slices = out_sub.len() / plane_bytes;
                for off in 0..n_slices {
                    let lz = lz_start + off;
                    let pz = wrap_add(rz, lz, sz);
                    let dst = &mut out_sub[off * plane_bytes..(off + 1) * plane_bytes];
                    if !z_has_kf[pz] {
                        dst.fill(0);
                        continue;
                    }
                    if rx == 0 {
                        let p_plane_byte = pz * plane_bytes;
                        if ry == 0 {
                            copy_bytes_from_u64(bits, p_plane_byte, dst);
                        } else {
                            copy_bytes_from_u64(
                                bits,
                                p_plane_byte + second_y_bytes,
                                &mut dst[..first_y_bytes],
                            );
                            copy_bytes_from_u64(bits, p_plane_byte, &mut dst[first_y_bytes..]);
                        }
                    } else if (rx & 7) == 0 {
                        let p_plane_byte = pz * plane_bytes;
                        for ly in 0..y_split {
                            let p_row = p_plane_byte + (ry + ly) * row_bytes;
                            let l_row = ly * row_bytes;
                            copy_bytes_from_u64(
                                bits,
                                p_row + rx_bytes,
                                &mut dst[l_row..l_row + first_bytes],
                            );
                            copy_bytes_from_u64(
                                bits,
                                p_row,
                                &mut dst[l_row + first_bytes..l_row + row_bytes],
                            );
                        }
                        for py in 0..ry {
                            let p_row = p_plane_byte + py * row_bytes;
                            let l_row = (y_split + py) * row_bytes;
                            copy_bytes_from_u64(
                                bits,
                                p_row + rx_bytes,
                                &mut dst[l_row..l_row + first_bytes],
                            );
                            copy_bytes_from_u64(
                                bits,
                                p_row,
                                &mut dst[l_row + first_bytes..l_row + row_bytes],
                            );
                        }
                    } else if sx == 224 {
                        let p_plane = pz * plane;
                        for ly in 0..y_split {
                            let p_row = p_plane + (ry + ly) * 224;
                            let l_row = ly * 28;
                            pack_row_224_u64(bits, p_row, k200, sh200, &mut dst[l_row..l_row + 28]);
                        }
                        for py in 0..ry {
                            let p_row = p_plane + py * 224;
                            let l_row = (y_split + py) * 28;
                            pack_row_224_u64(bits, p_row, k200, sh200, &mut dst[l_row..l_row + 28]);
                        }
                    } else if sx == 200 {
                        let p_plane = pz * plane;
                        for ly in 0..y_split {
                            let p_row = p_plane + (ry + ly) * 200;
                            let l_row = ly * 25;
                            pack_row_200_u64(bits, p_row, k200, sh200, &mut dst[l_row..l_row + 25]);
                        }
                        for py in 0..ry {
                            let p_row = p_plane + py * 200;
                            let l_row = (y_split + py) * 25;
                            pack_row_200_u64(bits, p_row, k200, sh200, &mut dst[l_row..l_row + 25]);
                        }
                    } else {
                        let p_plane = pz * plane;
                        for ly in 0..y_split {
                            let p_row = p_plane + (ry + ly) * sx;
                            let l_row = ly * row_bytes;
                            pack_row_unaligned_u64(
                                bits,
                                p_row,
                                sx,
                                rx,
                                first_x,
                                full_before,
                                wrap_n1,
                                wrap_mask1,
                                &mut dst[l_row..l_row + row_bytes],
                            );
                        }
                        for py in 0..ry {
                            let p_row = p_plane + py * sx;
                            let l_row = (y_split + py) * row_bytes;
                            pack_row_unaligned_u64(
                                bits,
                                p_row,
                                sx,
                                rx,
                                first_x,
                                full_before,
                                wrap_n1,
                                wrap_mask1,
                                &mut dst[l_row..l_row + row_bytes],
                            );
                        }
                    }
                }
            });
            return;
        }
        self.pack_bitset(&self.known_free_bits, out);
    }

    /// Overlay extra 3D points (e.g. near-field depth supplement) onto freshly packed
    /// `inflated_out` and `measured_out` bitmaps without mutating internal log-odds or
    /// known-free state. Uses the exact same XY `spans` and `[dz_min, dz_max]` inflation
    /// geometry as `flush_inflation`. Returns newly marked measured cell count.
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
            let mut sbuf = [[0u64; 4]; 16];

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
                    let sy_u = sy as u32;
                    for ly in ly_min..=ly_max {
                        let r = ly * rw;
                        let mut any = 0u64;
                        let mut row4 = [0u64; 4];
                        for k in 0..rw {
                            let v = src_plane[r + k];
                            row4[k] = v;
                            any |= v;
                        }
                        if any == 0 {
                            continue;
                        }
                        sbuf[0] = row4;
                        for step in &self.dilate_plan {
                            let a = sbuf[step.src];
                            let d = step.d;
                            let sh = 64 - d;
                            let mut out4 = [0u64; 4];
                            if rw == 1 {
                                out4[0] = (a[0] | (a[0] << d) | (a[0] >> d)) & tail_mask;
                            } else {
                                out4[0] = a[0] | (a[0] << d) | (a[0] >> d) | (a[1] << sh);
                                for k in 1..(rw - 1) {
                                    out4[k] = a[k]
                                        | (a[k] << d)
                                        | (a[k - 1] >> sh)
                                        | (a[k] >> d)
                                        | (a[k + 1] << sh);
                                }
                                let last = rw - 1;
                                out4[last] = (a[last]
                                    | (a[last] << d)
                                    | (a[last - 1] >> sh)
                                    | (a[last] >> d))
                                    & tail_mask;
                            }
                            sbuf[step.dst] = out4;
                        }
                        let ly_i = ly as i32;
                        for &(dy, slot) in &self.span_slots {
                            let ny = ly_i + dy;
                            if (ny as u32) < sy_u {
                                let base = (ny as usize) * rw;
                                let b = sbuf[slot];
                                for k in 0..rw {
                                    dst_plane[base + k] |= b[k];
                                }
                            }
                        }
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
        if self.hit_bounds.is_empty() {
            return None;
        }
        let mut samples = Vec::with_capacity(self.hit_bounds.len());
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
        if samples.is_empty() {
            return None;
        }
        NavTerrain::from_owned_hit_bounds(samples, self.cfg.resolution_m)
    }

    /// Overlay confirmed negative-obstacle barriers (pits/cliffs) onto freshly
    /// Zero-copy negative-obstacle overlay reading `self.known_free_bits` directly inside the
    /// 3.0 m ROI (without mutating internal log-odds or hit bounds).
    pub fn overlay_negative_obstacles_live(
        &mut self,
        ground_z: f64,
        robot_xy: [f64; 2],
        inflated_out: &mut [u8],
        measured_out: &mut [u8],
    ) -> usize {
        self.overlay_negative_obstacles_live_with_path(
            ground_z,
            robot_xy,
            &[],
            0.0,
            inflated_out,
            measured_out,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn overlay_negative_obstacles_live_with_path(
        &mut self,
        ground_z: f64,
        robot_xy: [f64; 2],
        mapped_path: &[[f64; 3]],
        support_height_m: f64,
        inflated_out: &mut [u8],
        measured_out: &mut [u8],
    ) -> usize {
        self.overlay_negative_obstacles_live_with_support(
            ground_z,
            robot_xy,
            mapped_path,
            support_height_m,
            None,
            inflated_out,
            measured_out,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn overlay_negative_obstacles_live_with_support(
        &mut self,
        ground_z: f64,
        robot_xy: [f64; 2],
        mapped_path: &[[f64; 3]],
        support_height_m: f64,
        support_bits: Option<&[u8]>,
        inflated_out: &mut [u8],
        measured_out: &mut [u8],
    ) -> usize {
        if !self.initialized
            || !ground_z.is_finite()
            || !robot_xy[0].is_finite()
            || !robot_xy[1].is_finite()
            || inflated_out.len() < self.bitmap_bytes
            || measured_out.len() < self.bitmap_bytes
        {
            return 0;
        }
        let res = self.cfg.resolution_m;
        let min_x = self.origin_cell[0] as f64 * res;
        let min_y = self.origin_cell[1] as f64 * res;
        let min_z = self.origin_cell[2] as f64 * res;
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        if sz > (i16::MAX as usize) {
            return 0;
        }

        const MAX_NEG_RANGE_M: f64 = 3.0;
        const MIN_NEG_RANGE_SQ: f64 = 0.30 * 0.30;
        const MAX_NEG_RANGE_SQ: f64 = MAX_NEG_RANGE_M * MAX_NEG_RANGE_M;

        let z_idx = |z: f64| -> i32 { fast_floor_i32((z - min_z) / res) };
        let sup_z1 = z_idx(ground_z + 0.18).clamp(0, sz as i32 - 1) as usize;
        let up_z1 = z_idx(ground_z + (MAX_PLANE_SLOPE * MAX_NEG_RANGE_M + 0.18).min(2.20))
            .clamp(0, sz as i32 - 1) as usize;
        let drop_z0 = z_idx(ground_z - 2.00).clamp(0, sz as i32 - 1) as usize;
        let flat_drop_z = ground_z - 0.30;
        let flat_drop_z1 = z_idx(flat_drop_z).clamp(0, sz as i32 - 1) as usize;
        let flat_bar_z = z_idx(ground_z + 0.35);
        if drop_z0 > flat_drop_z1 {
            return 0;
        }
        // Fast exact early-exit on flat floors with no uphill slope occupancy: when neither
        // sub-ground evidence nor above-ground slope surfaces exist, zero negative obstacles exist.
        let any_flat_sub = {
            let rz = self.ring[2];
            let mut found = false;
            for lz in drop_z0..=flat_drop_z1 {
                let pz = wrap_add(rz, lz, sz);
                if self.measured_slice_nonempty[lz]
                    || (self.z_has_kf[pz] && (min_z + (lz as f64 + 0.5) * res) <= flat_drop_z)
                {
                    found = true;
                    break;
                }
            }
            found
        };
        let any_uphill_meas = (sup_z1 + 1..=up_z1).any(|lz| self.measured_slice_nonempty[lz]);
        if !any_flat_sub && !any_uphill_meas {
            return 0;
        }

        // Restrict scan and 3x3 floor dilation to the 3.0 m braking/local horizon
        // around robot_xy (+1 cell halo for 3x3 dilation).
        let pad_r = MAX_NEG_RANGE_M + res;
        let bx0 = (((robot_xy[0] - pad_r - min_x) / res).floor() as isize)
            .clamp(0, sx as isize - 1) as usize;
        let bx1 = (((robot_xy[0] + pad_r - min_x) / res).ceil() as isize)
            .clamp(0, sx as isize - 1) as usize;
        let by0 = (((robot_xy[1] - pad_r - min_y) / res).floor() as isize)
            .clamp(0, sy as isize - 1) as usize;
        let by1 = (((robot_xy[1] + pad_r - min_y) / res).ceil() as isize)
            .clamp(0, sy as isize - 1) as usize;
        if bx0 > bx1 || by0 > by1 {
            return 0;
        }
        let bw = bx1 - bx0 + 1;
        let bh = by1 - by0 + 1;
        let bplane = bw * bh;

        if self.neg_floor_z.len() < bplane {
            self.neg_floor_z.resize(bplane, i16::MIN);
            self.neg_horiz_z.resize(bplane, i16::MIN);
            self.neg_dilated_z.resize(bplane, i16::MIN);
            self.neg_raw.resize(bplane, 0);
            self.neg_confirmed.resize(bplane, 0);
        }
        let floor_z = &mut self.neg_floor_z[..bplane];
        floor_z.fill(i16::MIN);

        // Pass 1: word-accelerated scan of highest measured ground-band Z per column.
        for lz in drop_z0..=sup_z1 {
            if !self.measured_slice_nonempty[lz] {
                continue;
            }
            let z_val = lz as i16;
            let z_off = lz * plane;
            for ly in by0..=by1 {
                let row_lin = z_off + ly * sx;
                let sub_row = (ly - by0) * bw;
                let first_bit = row_lin + bx0;
                let last_bit = row_lin + bx1;
                let first_byte = first_bit >> 3;
                let last_byte = last_bit >> 3;
                let mut byte_i = first_byte;
                while byte_i <= last_byte {
                    if byte_i > first_byte && byte_i + 8 <= last_byte {
                        let w = u64::from_le_bytes(
                            measured_out[byte_i..byte_i + 8].try_into().unwrap(),
                        );
                        if w != 0 {
                            let mut rem = w;
                            while rem != 0 {
                                let tz = rem.trailing_zeros() as usize;
                                rem &= rem - 1;
                                let lx = (byte_i << 3) + tz - row_lin;
                                floor_z[sub_row + (lx - bx0)] = z_val;
                            }
                        }
                        byte_i += 8;
                        continue;
                    }
                    let mut b = measured_out[byte_i];
                    if b != 0 {
                        if byte_i == first_byte {
                            b &= 0xFFu8 << (first_bit & 7);
                        }
                        if byte_i == last_byte {
                            let end_off = last_bit & 7;
                            if end_off < 7 {
                                b &= (1u8 << (end_off + 1)) - 1;
                            }
                        }
                        while b != 0 {
                            let tz = b.trailing_zeros() as usize;
                            b &= b - 1;
                            let lx = (byte_i << 3) + tz - row_lin;
                            floor_z[sub_row + (lx - bx0)] = z_val;
                        }
                    }
                    byte_i += 1;
                }
            }
        }

        // Self-calibrate near-field flat floor observability from Pass 1 measured hits only
        // (before merging synthetic underbody support discs), excluding walls at `sup_z1`.
        let mut near_deck_cells = 0usize;
        let sup_z1_i = sup_z1 as i16;
        let deck_lo_i = z_idx(ground_z - 0.08).max(0) as i16;
        let deck_hi_i = z_idx(ground_z + 0.08)
            .min((sup_z1 as i32) - 1)
            .max(deck_lo_i as i32) as i16;
        for r in 0..bh {
            let cy = min_y + ((by0 + r) as f64 + 0.5) * res;
            let dy = cy - robot_xy[1];
            if dy.abs() > 2.20 {
                continue;
            }
            let dy_sq = dy * dy;
            let row = r * bw;
            for c in 0..bw {
                let z_i = floor_z[row + c];
                if z_i < deck_lo_i || z_i > deck_hi_i {
                    continue;
                }
                let cx = min_x + ((bx0 + c) as f64 + 0.5) * res;
                let dx = cx - robot_xy[0];
                let d2 = dx * dx + dy_sq;
                if (0.45 * 0.45..=2.20 * 2.20).contains(&d2) {
                    near_deck_cells += 1;
                }
            }
        }
        // 0.50 m^2 physical floor threshold (200 cells at 5 cm, 50 cells at 10 cm).
        let flat_area_m2 = (near_deck_cells as f64) * res * res;
        let has_flat_floor = flat_area_m2 >= 0.50;

        // Incorporate BFS-verified 3D walkable support within symmetric ascending/descending
        // stair slope envelopes so intact ascending or descending stairs never trigger phantom
        // cliffs, while disconnected ceilings, missing treads, and side drops remain protected.
        let has_support_bits = support_bits.is_some_and(|s| s.len() >= self.bitmap_bytes);
        if let Some(sup) = support_bits.filter(|s| s.len() >= self.bitmap_bytes) {
            let sup_lo = z_idx(ground_z - 2.00).clamp(0, sz as i32 - 1) as usize;
            let sup_hi = z_idx(ground_z + 2.20).clamp(0, sz as i32 - 1) as usize;
            for lz in sup_lo..=sup_hi {
                let z_w = min_z + (lz as f64 + 0.5) * res;
                let excess = ((z_w - ground_z).abs() - 0.25).max(0.0);
                let slope_lim = if z_w < ground_z { 0.96 } else { 0.85 };
                let min_d2 = excess * excess * (1.0 / (slope_lim * slope_lim));
                let z_val = lz as i16;
                let z_off = lz * plane;
                for ly in by0..=by1 {
                    let cy = min_y + (ly as f64 + 0.5) * res;
                    let dy = cy - robot_xy[1];
                    let dy2 = dy * dy;
                    let row_lin = z_off + ly * sx;
                    let sub_row = (ly - by0) * bw;
                    let first_bit = row_lin + bx0;
                    let last_bit = row_lin + bx1;
                    let first_byte = first_bit >> 3;
                    let last_byte = last_bit >> 3;
                    // Intersect with `measured_out` so synthetic unmeasured bridge/disc fills in
                    // `support_bits` cannot overwrite a real lower ditch floor on sloped terrain.
                    for byte_i in first_byte..=last_byte {
                        let mut b = sup[byte_i] & measured_out[byte_i];
                        if b == 0 {
                            continue;
                        }
                        if byte_i == first_byte {
                            b &= 0xFFu8 << (first_bit & 7);
                        }
                        if byte_i == last_byte {
                            let end_off = last_bit & 7;
                            if end_off < 7 {
                                b &= (1u8 << (end_off + 1)) - 1;
                            }
                        }
                        while b != 0 {
                            let tz = b.trailing_zeros() as usize;
                            b &= b - 1;
                            let lx = (byte_i << 3) + tz - row_lin;
                            if min_d2 > 0.0 {
                                let cx = min_x + (lx as f64 + 0.5) * res;
                                let dx = cx - robot_xy[0];
                                if dx * dx + dy2 < min_d2 {
                                    continue;
                                }
                            }
                            let slot = &mut floor_z[sub_row + (lx - bx0)];
                            if z_val > *slot {
                                *slot = z_val;
                            }
                        }
                    }
                }
            }
        } else if any_uphill_meas {
            // Without `support_bits`, record the lowest measured surface above `sup_z1` inside
            // the uphill slope envelope for empty columns so uphill ramps fit GroundPlane
            // without walls or overhead ceilings overwriting lower ground.
            for lz in (sup_z1 + 1)..=up_z1 {
                if !self.measured_slice_nonempty[lz] {
                    continue;
                }
                let z_w = min_z + (lz as f64 + 0.5) * res;
                let excess = (z_w - ground_z - 0.18).max(0.0);
                let min_d2 = excess * excess * (1.0 / (MAX_PLANE_SLOPE * MAX_PLANE_SLOPE));
                let z_val = lz as i16;
                let z_off = lz * plane;
                for ly in by0..=by1 {
                    let cy = min_y + (ly as f64 + 0.5) * res;
                    let dy = cy - robot_xy[1];
                    let dy2 = dy * dy;
                    let row_lin = z_off + ly * sx;
                    let sub_row = (ly - by0) * bw;
                    let first_bit = row_lin + bx0;
                    let last_bit = row_lin + bx1;
                    let first_byte = first_bit >> 3;
                    let last_byte = last_bit >> 3;
                    for byte_i in first_byte..=last_byte {
                        let mut b = measured_out[byte_i];
                        if b == 0 {
                            continue;
                        }
                        if byte_i == first_byte {
                            b &= 0xFFu8 << (first_bit & 7);
                        }
                        if byte_i == last_byte {
                            let end_off = last_bit & 7;
                            if end_off < 7 {
                                b &= (1u8 << (end_off + 1)) - 1;
                            }
                        }
                        while b != 0 {
                            let tz = b.trailing_zeros() as usize;
                            b &= b - 1;
                            let lx = (byte_i << 3) + tz - row_lin;
                            let slot = &mut floor_z[sub_row + (lx - bx0)];
                            if *slot != i16::MIN {
                                continue;
                            }
                            if min_d2 > 0.0 {
                                let cx = min_x + (lx as f64 + 0.5) * res;
                                let dx = cx - robot_xy[0];
                                if dx * dx + dy2 < min_d2 {
                                    continue;
                                }
                            }
                            *slot = z_val;
                        }
                    }
                }
            }
        }

        // Count sloped near-field candidates after uphill floor cells are populated.
        let mut near_slope_cells = 0usize;
        let mut near_uphill_cells = 0usize;
        let skip_z_i = if has_support_bits { i16::MIN } else { sup_z1_i };
        if has_flat_floor {
            let check_uphill = any_uphill_meas || has_support_bits;
            let scan_r = if check_uphill { 2.60 } else { 2.20 };
            let scan_r2 = scan_r * scan_r;
            for r in 0..bh {
                let cy = min_y + ((by0 + r) as f64 + 0.5) * res;
                let dy = cy - robot_xy[1];
                if dy.abs() > scan_r {
                    continue;
                }
                let dy_sq = dy * dy;
                let row = r * bw;
                for c in 0..bw {
                    let z_i = floor_z[row + c];
                    if z_i == i16::MIN || z_i == skip_z_i {
                        continue;
                    }
                    let cx = min_x + ((bx0 + c) as f64 + 0.5) * res;
                    let dx = cx - robot_xy[0];
                    let d2 = dx * dx + dy_sq;
                    if !(0.45 * 0.45..=scan_r2).contains(&d2) {
                        continue;
                    }
                    let dz = (min_z + (z_i as f64 + 0.5) * res) - ground_z;
                    if dz.abs() <= 0.18 + MAX_PLANE_SLOPE * d2.sqrt() {
                        if d2 <= 2.20 * 2.20 {
                            near_slope_cells += 1;
                        }
                        if check_uphill && z_i > sup_z1_i {
                            near_uphill_cells += 1;
                        }
                    }
                }
            }
        }

        // On steep sloped trails, flat `|z - ground_z| <= 0.08` under-counts the observed ground;
        // fit a <= 38 deg plane so real ditches keep sharp drop thresholds while flat floors stay
        // on the original `ground_z` path. When approaching an uphill ramp from a flat landing,
        // fit the uphill ramp plane separately (clamped >= ground_z) so surrounding flat cells
        // cannot suppress ditch detection on the ramp ahead.
        let full_plane = if !has_flat_floor || near_deck_cells * 2 < near_slope_cells {
            fit_near_ground_plane(
                floor_z, bx0, by0, bw, bh, min_x, min_y, min_z, res, robot_xy, ground_z, skip_z_i,
                None,
            )
            .filter(|gp| {
                !has_flat_floor
                    || (gp.gx.hypot(gp.gy) >= 0.18
                        && gp.area_m2 >= flat_area_m2 * 2.0
                        && gp.inliers * 2 >= gp.candidates)
            })
        } else {
            None
        };
        let ground_plane = full_plane.or_else(|| {
            if has_flat_floor && (near_uphill_cells as f64) * res * res >= 0.50 {
                fit_near_ground_plane(
                    floor_z,
                    bx0,
                    by0,
                    bw,
                    bh,
                    min_x,
                    min_y,
                    min_z,
                    res,
                    robot_xy,
                    ground_z,
                    skip_z_i,
                    Some(sup_z1_i),
                )
            } else {
                None
            }
        });
        // Strip tentative uphill cells above `sup_z1` that are not supported by a fitted slope
        // plane (e.g. ceilings/overhangs over flat floors or high above a sloped ramp).
        if !has_support_bits && any_uphill_meas {
            for r in 0..bh {
                let cy = min_y + ((by0 + r) as f64 + 0.5) * res;
                let dy = cy - robot_xy[1];
                let row = r * bw;
                for c in 0..bw {
                    let z_i = floor_z[row + c];
                    if z_i > sup_z1_i {
                        let keep = ground_plane.is_some_and(|gp| {
                            let cx = min_x + ((bx0 + c) as f64 + 0.5) * res;
                            let z_w = min_z + (z_i as f64 + 0.5) * res;
                            z_w <= gp.z_at(cx - robot_xy[0], dy) + 0.25
                        });
                        if !keep {
                            floor_z[row + c] = i16::MIN;
                        }
                    }
                }
            }
        }
        if ground_plane.is_none() && (!any_flat_sub || flat_bar_z < 0 || flat_bar_z >= sz as i32) {
            return 0;
        }
        let mut max_drop_z = if let Some(gp) = ground_plane {
            if gp.has_uphill {
                flat_drop_z.max(gp.z0 + gp.gx.hypot(gp.gy) * MAX_NEG_RANGE_M - 0.28)
            } else {
                flat_drop_z
            }
        } else {
            flat_drop_z
        };
        let has_near_floor = has_flat_floor || ground_plane.is_some();

        // Pass 2: separable 3x3 (1-cell) max dilation so sparse LiDAR floor rings
        // on bridges/elevated decks suppress under-slab rays without hiding pits.
        let horiz_z = &mut self.neg_horiz_z[..bplane];
        for r in 0..bh {
            let row = r * bw;
            for c in 0..bw {
                let mut v = floor_z[row + c];
                if c > 0 {
                    v = v.max(floor_z[row + c - 1]);
                }
                if c + 1 < bw {
                    v = v.max(floor_z[row + c + 1]);
                }
                horiz_z[row + c] = v;
            }
        }
        {
            let dilated_z_mut = &mut self.neg_dilated_z[..bplane];
            for r in 0..bh {
                let row = r * bw;
                for c in 0..bw {
                    let mut v = horiz_z[row + c];
                    if r > 0 {
                        v = v.max(horiz_z[row - bw + c]);
                    }
                    if r + 1 < bh {
                        v = v.max(horiz_z[row + bw + c]);
                    }
                    dilated_z_mut[row + c] = v;
                }
            }
        }
        let dilated_z = &self.neg_dilated_z[..bplane];

        // Rasterize mapped global-path floor elevation (inside verified robot width only)
        // so sensor blind-zone rays beneath steep stairs do not create phantom barriers,
        // while keeping unmapped side cliffs and real deep pits protected.
        let has_mapped_path =
            !mapped_path.is_empty() && support_height_m > 0.0 && support_height_m.is_finite();
        if has_mapped_path {
            if self.neg_mapped_z.len() < bplane {
                self.neg_mapped_z.resize(bplane, i16::MIN);
                self.neg_mapped_dist2.resize(bplane, f32::MAX);
            }
            let mapped_z_mut = &mut self.neg_mapped_z[..bplane];
            mapped_z_mut.fill(i16::MIN);
            let mapped_d2 = &mut self.neg_mapped_dist2[..bplane];
            mapped_d2.fill(f32::MAX);
            let max_step_connect = 0.225 + 0.5 * res;
            let r_map = (self.cfg.inflation_radius_m + 0.08).clamp(0.35, 0.42);
            let sample_bound_sq = (MAX_NEG_RANGE_M + 0.35) * (MAX_NEG_RANGE_M + 0.35);
            let mut stamp_mapped = |sx_w: f64, sy_w: f64, sz_w: f64| {
                if !sx_w.is_finite() || !sy_w.is_finite() || !sz_w.is_finite() {
                    return;
                }
                let rdx = sx_w - robot_xy[0];
                let rdy = sy_w - robot_xy[1];
                if rdx * rdx + rdy * rdy > sample_bound_sq {
                    return;
                }
                let z_floor = sz_w - support_height_m;
                let max_up_z = ground_z + (max_step_connect + 0.85 * rdx.hypot(rdy)).min(2.20);
                if z_floor > max_up_z || z_floor < ground_z - 2.00 {
                    return;
                }
                if ground_plane.is_some() {
                    max_drop_z = max_drop_z.max(z_floor - 0.22);
                }
                let z_cell = z_idx(z_floor).clamp(0, sz as i32 - 1) as i16;
                let eff_r = if (z_floor - ground_z).abs() > 0.12 {
                    r_map.max(0.55)
                } else {
                    r_map
                };
                let eff_r_sq = (eff_r * eff_r) as f32;
                let cx0 = (((sx_w - eff_r - min_x) / res).floor() as isize).max(bx0 as isize);
                let cx1 = (((sx_w + eff_r - min_x) / res).ceil() as isize).min(bx1 as isize);
                let cy0 = (((sy_w - eff_r - min_y) / res).floor() as isize).max(by0 as isize);
                let cy1 = (((sy_w + eff_r - min_y) / res).ceil() as isize).min(by1 as isize);
                if cx0 > cx1 || cy0 > cy1 {
                    return;
                }
                for ly in (cy0 as usize)..=(cy1 as usize) {
                    let cy_w = min_y + (ly as f64 + 0.5) * res;
                    let dy = cy_w - sy_w;
                    let dy2 = dy * dy;
                    let sub_row = (ly - by0) * bw;
                    for lx in (cx0 as usize)..=(cx1 as usize) {
                        let cx_w = min_x + (lx as f64 + 0.5) * res;
                        let dx = cx_w - sx_w;
                        let d2 = (dx * dx + dy2) as f32;
                        if d2 <= eff_r_sq {
                            let sub_xy = sub_row + (lx - bx0);
                            if d2 < mapped_d2[sub_xy] {
                                mapped_d2[sub_xy] = d2;
                                mapped_z_mut[sub_xy] = z_cell;
                            }
                        }
                    }
                }
            };
            if mapped_path.len() == 1 {
                stamp_mapped(mapped_path[0][0], mapped_path[0][1], mapped_path[0][2]);
            } else {
                for seg in mapped_path.windows(2) {
                    let a = seg[0];
                    let b = seg[1];
                    let len_xy = (b[0] - a[0]).hypot(b[1] - a[1]);
                    let n_sub = (len_xy / 0.05).ceil().max(1.0) as usize;
                    for k in 0..=n_sub {
                        let t = (k as f64) / (n_sub as f64);
                        stamp_mapped(
                            a[0] + (b[0] - a[0]) * t,
                            a[1] + (b[1] - a[1]) * t,
                            a[2] + (b[2] - a[2]) * t,
                        );
                    }
                }
            }
        }
        let mapped_z: &[i16] = if has_mapped_path {
            &self.neg_mapped_z[..bplane]
        } else {
            &[]
        };

        // Pre-Pass 3: build 2D candidate mask of unsupported columns inside [MIN, MAX] range.
        // On continuous flat floors (< 3 candidates), skip all sub-ground Z slices immediately.
        let cand_rw = bw.div_ceil(64);
        let cand_words = bh * cand_rw;
        if self.neg_cand_bits.len() < cand_words {
            self.neg_cand_bits.resize(cand_words, 0);
        }
        let cand_bits = &mut self.neg_cand_bits[..cand_words];
        cand_bits.fill(0);
        let mut cand_count = 0usize;
        let flat_support_z = ground_z - 0.25;
        for r in 0..bh {
            let cy = min_y + ((by0 + r) as f64 + 0.5) * res;
            let dy = cy - robot_xy[1];
            if dy.abs() > MAX_NEG_RANGE_M {
                continue;
            }
            let dy_sq = dy * dy;
            let row = r * bw;
            let cw_row = r * cand_rw;
            for c in 0..bw {
                let cx = min_x + ((bx0 + c) as f64 + 0.5) * res;
                let dx = cx - robot_xy[0];
                let d2 = dx * dx + dy_sq;
                if !(MIN_NEG_RANGE_SQ..=MAX_NEG_RANGE_SQ).contains(&d2) {
                    continue;
                }
                let dz_i = dilated_z[row + c];
                if dz_i != i16::MIN {
                    let mut support_min_z = if let Some(gp) = ground_plane {
                        gp.z_at(dx, dy) - 0.25
                    } else if has_near_floor {
                        flat_support_z
                    } else {
                        flat_support_z - 0.28 * (d2.sqrt() - 0.5).max(0.0)
                    };
                    if has_mapped_path && ground_plane.is_some() {
                        let mz = mapped_z[row + c];
                        if mz != i16::MIN {
                            support_min_z =
                                support_min_z.max(min_z + (mz as f64 + 0.5) * res - 0.22);
                        }
                    }
                    if (min_z + (dz_i as f64 + 0.5) * res) >= support_min_z {
                        continue;
                    }
                }
                cand_bits[cw_row + (c >> 6)] |= 1u64 << (c & 63);
                cand_count += 1;
            }
        }
        if cand_count < 3 {
            return 0;
        }

        // Pass 3: sparse scan for sub-ground drop-off evidence (0 = unchecked,
        // 1 = raw drop, 2 = suppressed continuous descending stair/steep ramp).
        let drop_z1 = z_idx(max_drop_z).clamp(0, sz as i32 - 1) as usize;
        if drop_z0 > drop_z1 {
            return 0;
        }
        let raw_drop = &mut self.neg_raw[..bplane];
        raw_drop.fill(0);
        let mut raw_count = 0usize;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let kf_bits = &self.known_free_bits;
        let px0 = wrap_add(rx, bx0, sx);
        let first_run = bw.min(sx - px0);

        'z_drop: for lz in drop_z0..=drop_z1 {
            let z_center = min_z + (lz as f64 + 0.5) * res;
            let free_ok = z_center <= max_drop_z;
            let pz = wrap_add(rz, lz, sz);
            if !self.measured_slice_nonempty[lz] && (!free_ok || !self.z_has_kf[pz]) {
                continue;
            }
            let z_off = lz * plane;
            let pz_base = pz * plane;
            for ly in by0..=by1 {
                let r = ly - by0;
                let cw_row = r * cand_rw;
                if cand_bits[cw_row..cw_row + cand_rw].iter().all(|&w| w == 0) {
                    continue;
                }
                let cy = min_y + (ly as f64 + 0.5) * res;
                let dy = cy - robot_xy[1];
                let dy_sq = dy * dy;
                let row_lin = z_off + ly * sx;
                let sub_row = r * bw;
                let first_bit = row_lin + bx0;
                let last_bit = row_lin + bx1;
                let first_byte = first_bit >> 3;
                let last_byte = last_bit >> 3;

                let mut eval_cell = |c: usize, is_free: bool, is_occ: bool| -> bool {
                    let sub_xy = sub_row + c;
                    if raw_drop[sub_xy] != 0 {
                        return false;
                    }
                    let lx = bx0 + c;
                    let cx = min_x + (lx as f64 + 0.5) * res;
                    let dx = cx - robot_xy[0];
                    let dist = (dx * dx + dy_sq).sqrt();
                    let mz = if has_mapped_path {
                        mapped_z[sub_xy]
                    } else {
                        i16::MIN
                    };
                    let drop_thresh_z = if mz != i16::MIN && ground_plane.is_some() {
                        min_z + (mz as f64 + 0.5) * res - 0.22
                    } else if let Some(gp) = ground_plane {
                        gp.z_at(dx, dy) - 0.28
                    } else if has_near_floor {
                        ground_z - 0.28
                    } else {
                        flat_support_z - 0.28 * (dist - 0.5).max(0.0)
                    };
                    let cell_free_ok = if mz != i16::MIN && ground_plane.is_some() {
                        z_center < drop_thresh_z
                    } else if let Some(gp) = ground_plane {
                        z_center <= gp.z_at(dx, dy) - 0.30
                    } else {
                        z_center <= flat_drop_z
                    };
                    if z_center < drop_thresh_z && ((is_free && cell_free_ok) || is_occ) {
                        if mz != i16::MIN {
                            let map_floor_z = min_z + (mz as f64 + 0.5) * res;
                            if z_center >= map_floor_z - 0.22 {
                                return false;
                            }
                            raw_drop[sub_xy] = 1;
                            raw_count += 1;
                            return true;
                        }
                        let dz_i = dilated_z[sub_xy];
                        if let Some(support_z) = walkable_descent_support_z(
                            dilated_z, bx0, by0, bw, bh, min_x, min_y, min_z, res, robot_xy,
                            ground_z, ground_plane, cx, cy, dist,
                        ) {
                            if dz_i != i16::MIN || z_center >= support_z - 0.15 {
                                raw_drop[sub_xy] = 2;
                                return true;
                            }
                        }
                        raw_drop[sub_xy] = 1;
                        raw_count += 1;
                        return true;
                    }
                    false
                };

                if free_ok {
                    let p_row = pz_base + wrap_add(ry, ly, sy) * sx;
                    for wk in 0..cand_rw {
                        let cw = cand_bits[cw_row + wk];
                        if cw == 0 {
                            continue;
                        }
                        let c0 = wk << 6;
                        let kf_w = if c0 + 64 <= first_run {
                            read_u64_shrd(kf_bits, p_row + px0 + c0)
                        } else if c0 >= first_run {
                            read_u64_shrd(kf_bits, p_row + (c0 - first_run))
                        } else {
                            let n1 = first_run - c0;
                            let m1 = (1u64 << n1) - 1;
                            (read_u64_shrd(kf_bits, p_row + px0 + c0) & m1)
                                | (read_u64_shrd(kf_bits, p_row) << n1)
                        };
                        let mut hit = kf_w & cw;
                        let mut cleared = 0u64;
                        while hit != 0 {
                            let tz = hit.trailing_zeros() as usize;
                            hit &= hit - 1;
                            if eval_cell(c0 + tz, true, false) {
                                cleared |= 1u64 << tz;
                            }
                        }
                        if cleared != 0 {
                            cand_bits[cw_row + wk] &= !cleared;
                            cand_count -= cleared.count_ones() as usize;
                        }
                    }
                }
                if cand_bits[cw_row..cw_row + cand_rw].iter().any(|&w| w != 0) {
                    for byte_i in first_byte..=last_byte {
                        let mut ob = measured_out[byte_i];
                        if ob == 0 {
                            continue;
                        }
                        if byte_i == first_byte {
                            ob &= 0xFFu8 << (first_bit & 7);
                        }
                        if byte_i == last_byte {
                            let end_off = last_bit & 7;
                            if end_off < 7 {
                                ob &= (1u8 << (end_off + 1)) - 1;
                            }
                        }
                        while ob != 0 {
                            let tz = ob.trailing_zeros() as usize;
                            ob &= ob - 1;
                            let c = (byte_i << 3) + tz - row_lin - bx0;
                            let w_idx = cw_row + (c >> 6);
                            let cbit = 1u64 << (c & 63);
                            if (cand_bits[w_idx] & cbit) == 0 {
                                continue;
                            }
                            if eval_cell(c, false, true) {
                                cand_bits[w_idx] &= !cbit;
                                cand_count -= 1;
                            }
                        }
                    }
                }
                if cand_count == 0 {
                    break 'z_drop;
                }
            }
        }
        if raw_count < 3 {
            return 0;
        }

        // Pass 4: 3x3 neighborhood consensus rejects single-ray multipath outliers.
        let confirmed_mask = &mut self.neg_confirmed[..bplane];
        confirmed_mask.fill(0);
        self.neg_list.clear();
        for r in 0..bh {
            let y_lo = r.saturating_sub(1);
            let y_hi = (r + 1).min(bh - 1);
            let row = r * bw;
            for c in 0..bw {
                let sub_xy = row + c;
                if raw_drop[sub_xy] != 1 {
                    continue;
                }
                let x_lo = c.saturating_sub(1);
                let x_hi = (c + 1).min(bw - 1);
                let mut nb = 0u8;
                for ny in y_lo..=y_hi {
                    let nrow = ny * bw;
                    for nx in x_lo..=x_hi {
                        nb += u8::from(raw_drop[nrow + nx] == 1);
                    }
                }
                if nb >= 3 {
                    confirmed_mask[sub_xy] = 1;
                    self.neg_list.push((bx0 + c, by0 + r));
                }
            }
        }
        if self.neg_list.is_empty() {
            return 0;
        }

        // Pass 5: back-trace across lip-shadow triangle toward robot until floor support.
        // Side cliffs outside `mapped_z` stop at the mapped stair corridor, while deep holes
        // confirmed inside `mapped_z` (e.g. a missing tread) back-trace to real observed floor.
        self.neg_shadow.clear();
        for &(lx, ly) in &self.neg_list {
            let src_in_mapped =
                has_mapped_path && mapped_z[(ly - by0) * bw + (lx - bx0)] != i16::MIN;
            let cx = min_x + (lx as f64 + 0.5) * res;
            let cy = min_y + (ly as f64 + 0.5) * res;
            let dx = robot_xy[0] - cx;
            let dy = robot_xy[1] - cy;
            let dist = dx.hypot(dy);
            if dist <= 0.35 {
                continue;
            }
            let ux = dx / dist;
            let uy = dy / dist;
            let max_steps = ((dist * 0.65 / res).ceil() as usize).min(if has_near_floor {
                28
            } else {
                16
            });
            for step in 1..=max_steps {
                let s = step as f64 * res;
                if dist - s < 0.42 {
                    break;
                }
                let tx = cx + ux * s;
                let ty = cy + uy * s;
                let nlx = ((tx - min_x) / res).floor() as isize;
                let nly = ((ty - min_y) / res).floor() as isize;
                if nlx < bx0 as isize
                    || nly < by0 as isize
                    || nlx > bx1 as isize
                    || nly > by1 as isize
                {
                    break;
                }
                let ulx = nlx as usize;
                let uly = nly as usize;
                let sub_nxy = (uly - by0) * bw + (ulx - bx0);
                if !src_in_mapped && has_mapped_path && mapped_z[sub_nxy] != i16::MIN {
                    break;
                }
                let tdx = tx - robot_xy[0];
                let tdy = ty - robot_xy[1];
                let ndist = tdx.hypot(tdy);
                let deck_min_z = if let Some(gp) = ground_plane {
                    gp.z_at(tdx, tdy) - 0.25
                } else if has_near_floor {
                    ground_z - 0.25
                } else {
                    ground_z - 0.25 - 0.28 * (ndist - 0.5).max(0.0)
                };
                let dz_i = dilated_z[sub_nxy];
                if dz_i != i16::MIN
                    && ((min_z + (dz_i as f64 + 0.5) * res) >= deck_min_z
                        || walkable_descent_support_z(
                            dilated_z, bx0, by0, bw, bh, min_x, min_y, min_z, res, robot_xy,
                            ground_z, ground_plane, tx, ty, ndist,
                        )
                        .is_some())
                {
                    break;
                }
                if confirmed_mask[sub_nxy] == 0 {
                    confirmed_mask[sub_nxy] = 1;
                    self.neg_shadow.push((ulx, uly));
                }
            }
        }
        self.neg_list.extend_from_slice(&self.neg_shadow);

        // Pass 6: stamp measured barrier and inflate ONCE in 2D per barrier Z slice before
        // word-wise OR into all vertical inflation slices (replaces O(N*spans*nz) bit loops).
        let confirmed = self.neg_list.len();
        let plane_words = plane.div_ceil(64);
        if self.neg_inflated_2d.len() < plane_words {
            self.neg_inflated_2d.resize(plane_words, 0);
        }
        let spans = &self.spans;
        let dz_min = self.dz_min;
        let dz_max = self.dz_max;
        let inf_2d = &mut self.neg_inflated_2d[..plane_words];
        let mut stamp_slice = |bz: i32, cells: &[(usize, usize)]| {
            if bz < 0 || bz >= sz as i32 || cells.is_empty() {
                return;
            }
            let bar_z_u = bz as usize;
            let meas_z0 = bar_z_u.saturating_sub(1);
            let meas_z1 = (bar_z_u + 1).min(sz - 1);
            for &(lx, ly) in cells {
                let xy = ly * sx + lx;
                for mz in meas_z0..=meas_z1 {
                    let lin = mz * plane + xy;
                    measured_out[lin >> 3] |= 1u8 << (lin & 7);
                }
            }
            let inf_z0_i = (bz + dz_min).max(0);
            let inf_z1_i = (bz + dz_max).min(sz as i32 - 1);
            if inf_z0_i > inf_z1_i {
                return;
            }
            let inf_z0 = inf_z0_i as usize;
            let inf_z1 = inf_z1_i as usize;
            inf_2d.fill(0);
            for &(lx, ly) in cells {
                for span in spans {
                    let ty = ly as i32 + span.dy;
                    if ty < 0 || ty >= sy as i32 {
                        continue;
                    }
                    let tx0_i = (lx as i32 + span.x_min).max(0);
                    let tx1_i = (lx as i32 + span.x_max).min(sx as i32 - 1);
                    if tx0_i > tx1_i {
                        continue;
                    }
                    let tx0 = tx0_i as usize;
                    let tx1 = tx1_i as usize;
                    let row = (ty as usize) * sx;
                    let start = row + tx0;
                    let end = row + tx1;
                    let wi0 = start >> 6;
                    let wi1 = end >> 6;
                    let m0 = u64::MAX << (start & 63);
                    let end_off = end & 63;
                    let m1 = if end_off == 63 {
                        u64::MAX
                    } else {
                        (1u64 << (end_off + 1)) - 1
                    };
                    if wi0 == wi1 {
                        inf_2d[wi0] |= m0 & m1;
                    } else {
                        inf_2d[wi0] |= m0;
                        for w in &mut inf_2d[wi0 + 1..wi1] {
                            *w = u64::MAX;
                        }
                        inf_2d[wi1] |= m1;
                    }
                }
            }

            if (plane & 7) == 0 {
                let slice_bytes = plane >> 3;
                let chunks = slice_bytes >> 3;
                let tail_start = chunks << 3;
                let tail_bytes = if tail_start < slice_bytes {
                    inf_2d[chunks].to_le_bytes()
                } else {
                    [0u8; 8]
                };
                for nz in inf_z0..=inf_z1 {
                    let dst = &mut inflated_out[nz * slice_bytes..(nz + 1) * slice_bytes];
                    for c in 0..chunks {
                        let s = inf_2d[c];
                        if s != 0 {
                            let off = c << 3;
                            let d = u64::from_le_bytes(dst[off..off + 8].try_into().unwrap());
                            dst[off..off + 8].copy_from_slice(&(d | s).to_le_bytes());
                        }
                    }
                    for i in tail_start..slice_bytes {
                        dst[i] |= tail_bytes[i - tail_start];
                    }
                }
            } else {
                for nz in inf_z0..=inf_z1 {
                    let z_off = nz * plane;
                    for_each_set_bit(inf_2d, 0, plane, |xy| {
                        let lin = z_off + xy;
                        inflated_out[lin >> 3] |= 1u8 << (lin & 7);
                    });
                }
            }
        };
        if let Some(gp) = ground_plane {
            let mut by_z: Vec<(i32, usize, usize)> = Vec::with_capacity(self.neg_list.len());
            for &(lx, ly) in &self.neg_list {
                let dx = min_x + (lx as f64 + 0.5) * res - robot_xy[0];
                let dy = min_y + (ly as f64 + 0.5) * res - robot_xy[1];
                let local_bz = z_idx(gp.z_at(dx, dy) + 0.35).clamp(0, sz as i32 - 1);
                by_z.push((local_bz, lx, ly));
                // On downhill slopes, also stamp flat robot body height so near-crest flat
                // checks see the drop-off while 3D terrain-following sees `local_bz`.
                if local_bz < flat_bar_z && flat_bar_z >= 0 && flat_bar_z < sz as i32 {
                    by_z.push((flat_bar_z, lx, ly));
                }
            }
            by_z.sort_unstable_by_key(|p| p.0);
            let mut run_cells: Vec<(usize, usize)> = Vec::new();
            let mut i = 0usize;
            while i < by_z.len() {
                let bz = by_z[i].0;
                run_cells.clear();
                while i < by_z.len() && by_z[i].0 == bz {
                    run_cells.push((by_z[i].1, by_z[i].2));
                    i += 1;
                }
                stamp_slice(bz, &run_cells);
            }
        } else {
            stamp_slice(flat_bar_z, &self.neg_list);
        }
        confirmed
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
                let cz = ((self.origin_cell[2] + lz as i32) as f64 + 0.5) * res;
                if cz < min_z_world {
                    continue;
                }
                let cx = ((self.origin_cell[0] + lx as i32) as f64 + 0.5) * res;
                let cy = ((self.origin_cell[1] + ly as i32) as f64 + 0.5) * res;
                let dx = cx - sensor_origin[0];
                let dy = cy - sensor_origin[1];
                if dx * dx + dy * dy > max_r_sq {
                    continue;
                }
                let p_z_dn = if pz == 0 { p + z_wrap } else { p - plane };
                let p_z_up = if pz + 1 == sz { p - z_wrap } else { p + plane };
                // Protect real thin vertical poles / table legs / doorway jambs with >=2-hit
                // occupancy evidence (> L_HIT) and vertical support; 1-hit turn/drift smears prune.
                if self.log_odds[p] > L_HIT
                    && ((lz > 0 && test_bit(&self.occupied_bits, p_z_dn))
                        || (lz + 1 < sz && test_bit(&self.occupied_bits, p_z_up)))
                {
                    continue;
                }
                let mut free_neighbors = 0u8;
                let mut check_nb = |bit: u8, cond: bool, np: usize| {
                    if (m & bit) != 0
                        && cond
                        && test_bit(&self.known_free_bits, np)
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
        self.flush_inflation();
        self.generation = self.generation.wrapping_add(1);
        to_clear.len()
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

        #[cold]
        fn span_any_set_multi(bits: &[u64], mut s: usize, mut rem: usize) -> bool {
            while rem > 0 {
                let wi = s >> 6;
                let bo = s & 63;
                let take = (64 - bo).min(rem);
                let mask = if take == 64 {
                    u64::MAX
                } else {
                    ((1u64 << take) - 1) << bo
                };
                if (bits[wi] & mask) != 0 {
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
                let mask = if len == 64 {
                    u64::MAX
                } else {
                    ((1u64 << len) - 1) << bo
                };
                return (bits[start >> 6] & mask) != 0;
            }
            span_any_set_multi(bits, start, len)
        }

        #[cold]
        fn span_count_ones_multi(bits: &[u64], mut s: usize, mut rem: usize) -> usize {
            let mut acc = 0usize;
            while rem > 0 {
                let wi = s >> 6;
                let bo = s & 63;
                let take = (64 - bo).min(rem);
                let mask = if take == 64 {
                    u64::MAX
                } else {
                    ((1u64 << take) - 1) << bo
                };
                acc += (bits[wi] & mask).count_ones() as usize;
                s += take;
                rem -= take;
            }
            acc
        }

        #[inline(always)]
        fn span_count_ones(bits: &[u64], start: usize, len: usize) -> usize {
            let bo = start & 63;
            if bo + len <= 64 {
                let mask = if len == 64 {
                    u64::MAX
                } else {
                    ((1u64 << len) - 1) << bo
                };
                return (bits[start >> 6] & mask).count_ones() as usize;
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
        let mut x_spans = Vec::with_capacity(n_gx);
        for gx in gx0..=gx1 {
            let wx = (gx as f64 + 0.5) * col_res_m;
            let lx0 =
                (((gx as f64 * col_res_m) / res).floor() as i32 - self.origin_cell[0]).max(0);
            let lx1 = ((((gx + 1) as f64 * col_res_m) / res).floor() as i32
                - 1
                - self.origin_cell[0])
                .min(sx as i32 - 1);
            if lx0 > lx1 {
                x_spans.push(XSpan {
                    wx,
                    px_start: 0,
                    x_first: 0,
                    x_second: 0,
                });
            } else {
                let nx = (lx1 - lx0 + 1) as usize;
                let px_start = wrap_add(rx, lx0 as usize, sx);
                let x_first = nx.min(sx - px_start);
                x_spans.push(XSpan {
                    wx,
                    px_start,
                    x_first,
                    x_second: nx - x_first,
                });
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
        const BLOCKED_OR_SKIP: u8 = u8::MAX;
        let mut free_hits = vec![BLOCKED_OR_SKIP; n_gx * n_gy];
        let mut free_z_mask = vec![0u64; n_gx * n_gy];
        let mut y_rows = Vec::with_capacity(n_gy);
        for (iy, gy) in (gy0..=gy1).enumerate() {
            let wy = (gy as f64 + 0.5) * col_res_m;
            let dy = wy - sensor_origin[1];
            let dy2 = dy * dy;
            if dy2 > max_r_sq {
                y_rows.push(YRow {
                    wy,
                    py_start: 0,
                    y_first: 0,
                    y_second: 0,
                    ix_lo: 1,
                    ix_hi: 0,
                });
                continue;
            }
            let ly0 =
                (((gy as f64 * col_res_m) / res).floor() as i32 - self.origin_cell[1]).max(0);
            let ly1 = ((((gy + 1) as f64 * col_res_m) / res).floor() as i32
                - 1
                - self.origin_cell[1])
                .min(sy as i32 - 1);
            if ly0 > ly1 {
                y_rows.push(YRow {
                    wy,
                    py_start: 0,
                    y_first: 0,
                    y_second: 0,
                    ix_lo: 1,
                    ix_hi: 0,
                });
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
            y_rows.push(YRow {
                wy,
                py_start,
                y_first,
                y_second,
                ix_lo,
                ix_hi,
            });
        }

        let occ_bits = &self.occupied_bits;
        let free_bits = &self.known_free_bits;
        let z_clear_base = z_clear_lo as usize;
        if (plane & 63) == 0 {
            let plane_words = plane >> 6;
            let mut occ_2d = vec![0u64; plane_words];
            for lz in z_clear_base..=z_clear_hi as usize {
                let src_w = (wrap_add(rz, lz, sz) * plane) >> 6;
                for w in 0..plane_words {
                    occ_2d[w] |= occ_bits[src_w + w];
                }
            }
            for (iy, yr) in y_rows.iter().enumerate() {
                if yr.ix_lo > yr.ix_hi {
                    continue;
                }
                let col_row = &mut free_hits[iy * n_gx..iy * n_gx + n_gx];
                let mut check_occ_row = |py_row: usize| {
                    for ix in yr.ix_lo..=yr.ix_hi {
                        if col_row[ix] == BLOCKED_OR_SKIP {
                            continue;
                        }
                        let xs = x_spans[ix];
                        if span_any_set(&occ_2d, py_row + xs.px_start, xs.x_first)
                            || (xs.x_second > 0 && span_any_set(&occ_2d, py_row, xs.x_second))
                        {
                            col_row[ix] = BLOCKED_OR_SKIP;
                        }
                    }
                };
                let mut py_row = yr.py_start * sx;
                for _ in 0..yr.y_first {
                    check_occ_row(py_row);
                    py_row += sx;
                }
                if yr.y_second > 0 {
                    py_row = 0;
                    for _ in 0..yr.y_second {
                        check_occ_row(py_row);
                        py_row += sx;
                    }
                }
            }
        } else {
            for lz in z_clear_base..=z_clear_hi as usize {
                let pz_base = wrap_add(rz, lz, sz) * plane;
                for (iy, yr) in y_rows.iter().enumerate() {
                    if yr.ix_lo > yr.ix_hi {
                        continue;
                    }
                    let col_row = &mut free_hits[iy * n_gx..iy * n_gx + n_gx];
                    let mut check_occ_row = |py_row: usize| {
                        for ix in yr.ix_lo..=yr.ix_hi {
                            if col_row[ix] == BLOCKED_OR_SKIP {
                                continue;
                            }
                            let xs = x_spans[ix];
                            if span_any_set(occ_bits, py_row + xs.px_start, xs.x_first)
                                || (xs.x_second > 0
                                    && span_any_set(occ_bits, py_row, xs.x_second))
                            {
                                col_row[ix] = BLOCKED_OR_SKIP;
                            }
                        }
                    };
                    let mut py_row = pz_base + yr.py_start * sx;
                    for _ in 0..yr.y_first {
                        check_occ_row(py_row);
                        py_row += sx;
                    }
                    if yr.y_second > 0 {
                        py_row = pz_base;
                        for _ in 0..yr.y_second {
                            check_occ_row(py_row);
                            py_row += sx;
                        }
                    }
                }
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
                if !self.z_has_kf[pz] {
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
                    let mut scan_free_row = |py_row: usize| {
                        if !span_any_set(free_bits, py_row, sx) {
                            return;
                        }
                        for &ix_u16 in active_cols {
                            let ix = ix_u16 as usize;
                            let fh = col_row[ix];
                            let xs = x_spans[ix];
                            if fh < 12 {
                                let mut c =
                                    span_count_ones(free_bits, py_row + xs.px_start, xs.x_first);
                                if xs.x_second > 0 {
                                    c += span_count_ones(free_bits, py_row, xs.x_second);
                                }
                                if c > 0 {
                                    col_row[ix] = fh.saturating_add(c.min(12) as u8).min(12);
                                    mask_row[ix] |= z_bit;
                                }
                            } else if (mask_row[ix] & z_bit) == 0
                                && (span_any_set(free_bits, py_row + xs.px_start, xs.x_first)
                                    || (xs.x_second > 0
                                        && span_any_set(free_bits, py_row, xs.x_second)))
                            {
                                mask_row[ix] |= z_bit;
                            }
                        }
                    };
                    let mut py_row = pz_base + yr.py_start * sx;
                    for _ in 0..yr.y_first {
                        scan_free_row(py_row);
                        py_row += sx;
                    }
                    if yr.y_second > 0 {
                        py_row = pz_base;
                        for _ in 0..yr.y_second {
                            scan_free_row(py_row);
                            py_row += sx;
                        }
                    }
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

        let mut survivors: Vec<(usize, usize)> = Vec::new();
        for (iy, yr) in y_rows.iter().enumerate() {
            if yr.ix_lo > yr.ix_hi {
                continue;
            }
            let row_base = iy * n_gx;
            for ix in yr.ix_lo..=yr.ix_hi {
                let fh = free_hits[row_base + ix];
                if fh != BLOCKED_OR_SKIP && fh >= 12 {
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
                    let yr = y_rows[iy];
                    let xs = x_spans[ix];
                    let mut slice_cnt = 0usize;
                    let mut py_row = pz_base + yr.py_start * sx;
                    for _ in 0..yr.y_first {
                        slice_cnt += span_count_ones(occ_bits, py_row + xs.px_start, xs.x_first);
                        if xs.x_second > 0 {
                            slice_cnt += span_count_ones(occ_bits, py_row, xs.x_second);
                        }
                        py_row += sx;
                    }
                    if yr.y_second > 0 {
                        py_row = pz_base;
                        for _ in 0..yr.y_second {
                            slice_cnt +=
                                span_count_ones(occ_bits, py_row + xs.px_start, xs.x_first);
                            if xs.x_second > 0 {
                                slice_cnt += span_count_ones(occ_bits, py_row, xs.x_second);
                            }
                            py_row += sx;
                        }
                    }
                    if slice_cnt > 0 {
                        floor_sum[si] += cz * (slice_cnt as f64);
                        floor_cnt[si] += slice_cnt as u32;
                    }
                }
            }
        }

        let mut out = Vec::with_capacity(survivors.len());
        let n_z_slices = ((z_clear_hi - z_clear_lo + 1) as usize).min(64);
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
            let floor_z = if floor_cnt[si] >= 2 {
                floor_sum[si] / (floor_cnt[si] as f64)
            } else {
                f64::NAN
            };
            out.push([x_spans[ix].wx, y_rows[iy].wy, floor_z, obs_min_z, obs_max_z]);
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
        let z_lo = ground_z + 0.22;
        let z_hi = ground_z + body_height_m;
        if z_lo > z_hi {
            return Vec::new();
        }
        let surf_z_lo = ground_z - 0.15;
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

        let gx0 = ((sensor_origin[0] - max_range_m) * inv_col_res).floor() as i32 - 1;
        let gx1 = ((sensor_origin[0] + max_range_m) * inv_col_res).floor() as i32 + 1;
        let gy0 = ((sensor_origin[1] - max_range_m) * inv_col_res).floor() as i32 - 1;
        let gy1 = ((sensor_origin[1] + max_range_m) * inv_col_res).floor() as i32 + 1;
        let n_gx = (gx1 as i64 - gx0 as i64 + 1).max(0) as usize;
        let n_gy = (gy1 as i64 - gy0 as i64 + 1).max(0) as usize;
        let use_dense = n_gx > 0 && n_gy > 0 && n_gx.saturating_mul(n_gy) <= 65_536;

        // Exclude unrefreshed transient trails from global pre-blocking while keeping
        // saturated static walls (`L_MAX`) visible behind a forward LiDAR FoV during U-trap escapes.
        const MAX_LIVE_OBS_AGE_SCANS: u64 = 30;
        const MAX_STATIC_LIVE_OBS_AGE_SCANS: u64 = 180;
        const MAX_STAIR_STEP_M: f64 = 0.23;

        if use_dense {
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
                    if cz >= z_lo {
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
            // while keeping vertical walls, overhangs, and boxes >= 0.25 m tall.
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
            return out;
        }

        let mut cols: HashMap<(i32, i32), LiveCol> = HashMap::new();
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
                let entry = cols.entry((gx, gy)).or_insert(LiveCol {
                    surf_min_z: cz,
                    surf_max_z: cz,
                    present: true,
                    ..EMPTY_COL
                });
                entry.surf_min_z = entry.surf_min_z.min(cz);
                entry.surf_max_z = entry.surf_max_z.max(cz);
                if cz >= z_lo {
                    entry.obs_cnt += 1;
                    entry.obs_min_z = entry.obs_min_z.min(cz);
                    entry.obs_max_z = entry.obs_max_z.max(cz);
                    if entry.obs_cnt >= 2 {
                        has_obs_col = true;
                    }
                }
            }
        }
        if !has_obs_col {
            return Vec::new();
        }

        let mut queue: Vec<(i32, i32, f64)> = Vec::new();
        for (&(gx, gy), c) in &mut cols {
            if c.surf_max_z <= z_lo && (c.surf_max_z - c.surf_min_z) <= MAX_STAIR_STEP_M {
                c.walkable = true;
                queue.push((gx, gy, c.surf_max_z));
            }
        }
        let mut head = 0usize;
        while head < queue.len() {
            let (gx, gy, uz) = queue[head];
            head += 1;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    if dx == 0 && dy == 0 {
                        continue;
                    }
                    let nk = (gx + dx, gy + dy);
                    if let Some(nc) = cols.get_mut(&nk) {
                        if !nc.walkable
                            && (nc.surf_max_z - nc.surf_min_z) <= MAX_STAIR_STEP_M
                            && (nc.surf_max_z - uz).abs() <= MAX_STAIR_STEP_M
                        {
                            nc.walkable = true;
                            queue.push((nk.0, nk.1, nc.surf_max_z));
                        }
                    }
                }
            }
        }

        cols.into_iter()
            .filter_map(|((gx, gy), c)| {
                (c.obs_cnt >= 2 && !c.walkable).then_some([
                    ((gx as f64) + 0.5) * col_res_m,
                    ((gy as f64) + 0.5) * col_res_m,
                    c.obs_min_z,
                    c.obs_max_z,
                ])
            })
            .collect()
    }

    #[inline(always)]
    fn logical_inflated_bit(&self, lx: usize, ly: usize, lz: usize) -> bool {
        let off = lz * self.plane_words_padded + ly * self.row_words + (lx >> 6);
        (self.inflated_row_bits[off] & (1u64 << (lx & 63))) != 0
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

    fn neg_cfg(res: f64, sx: usize, sy: usize, sz: usize, max_r: f64) -> LocalMapConfig {
        LocalMapConfig {
            resolution_m: res,
            size_x: sx,
            size_y: sy,
            size_z: sz,
            max_ray_range_m: max_r,
            min_range_m: 0.15,
            inflation_radius_m: 0.25,
            inflate_z_min_m: -0.35,
            inflate_z_max_m: 0.25,
            roll_slide_m: 0.0,
        }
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

    fn bit_at(map: &LocalObstacleMap, buf: &[u8], wx: f64, wy: f64, wz: f64) -> bool {
        let (lx, ly, lz) = map.world_to_logical(wx, wy, wz).unwrap();
        let lin = (lz * map.sy + ly) * map.sx + lx;
        (buf[lin >> 3] & (1u8 << (lin & 7))) != 0
    }

    fn pack_neg(
        map: &mut LocalObstacleMap,
        origin: [f64; 3],
        cloud: &[f32],
        ground_z: f64,
        robot_xy: [f64; 2],
    ) -> (Vec<u8>, Vec<u8>, usize) {
        let meta = map.update(origin, cloud);
        let mut inf = vec![0u8; meta.bitmap_bytes];
        let mut meas = vec![0u8; meta.bitmap_bytes];
        map.pack_inflated(&mut inf);
        map.pack_measured(&mut meas);
        let confirmed = map.overlay_negative_obstacles_live(ground_z, robot_xy, &mut inf, &mut meas);
        (inf, meas, confirmed)
    }

    fn verify_exact_inflation_invariant(map: &LocalObstacleMap) {
        let total = map.sx * map.sy * map.sz;
        let mut expected_3d = vec![false; total];
        let mut occ_cells = 0usize;
        let mut expected_z_occ = vec![0u32; map.sz];
        for lz in 0..map.sz {
            let pz = wrap_add(map.ring[2], lz, map.sz);
            for ly in 0..map.sy {
                for lx in 0..map.sx {
                    let is_occ = test_bit(&map.occupied_bits, map.phys_index(lx, ly, lz));
                    let row_bit = (map.measured_row_bits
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
                    let bit = map.logical_inflated_bit(lx, ly, lz);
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
            assert_eq!(slice_inf, map.z_inf_counts[lz], "z_inf_counts mismatch at lz={lz}");
        }
        assert_eq!(exp_inf, map.inflated_count);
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
            map.inflated_count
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
        assert_eq!(tall.inflated_count, 0);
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

    // Sub-ground rays over a pit trigger negative obstacles while unknown space
    // and flat ground never produce false positives.
    #[test]
    fn negative_obstacle_blacklist() {
        let cfg = neg_cfg(0.05, 80, 80, 60, 4.0);
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let mut cloud = Vec::new();
        // Flat floor on the left (x in [-1.5, 0.5]) and deep pit at x in [0.8, 1.4], y in [-0.4, 0.4].
        for ix in -20..=10 {
            for iy in -10..=10 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
        // Rays punching down to pit bottom z = -0.90 m (no floor at z = 0).
        for ix in 16..=28 {
            for iy in -8..=8 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, -0.90);
            }
        }
        let (inflated, measured, confirmed) = pack_neg(&mut map, [0.0, 0.0, 0.55], &cloud, 0.0, [0.0, 0.0]);
        assert!(confirmed > 10, "expected pit columns flagged, got {confirmed}");

        // Pit center at body height is blocked in both measured and inflated bitmaps.
        assert!(bit_at(&map, &measured, 1.05, 0.0, 0.35));
        assert!(bit_at(&map, &inflated, 1.05, 0.0, 0.35));
        // Flat observed floor has zero false negative-obstacle barrier.
        assert!(!bit_at(&map, &measured, -0.50, 0.0, 0.35));
        // Completely unobserved area behind robot (unknown space) stays unblocked.
        assert!(!bit_at(&map, &measured, -1.60, 1.60, 0.35));
        assert!(!bit_at(&map, &inflated, -1.60, 1.60, 0.35));

        // Elevated deck with 0.10 m sparse floor hits over under-slab void rays must stay clear.
        let mut deck_cloud = Vec::new();
        for ix in -6..=30 {
            for iy in -10..=10 {
                if ix % 2 == 0 && iy % 2 == 0 {
                    push_pt(&mut deck_cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
                }
            }
        }
        for ix in 12..=28 {
            for iy in -6..=6 {
                push_pt(&mut deck_cloud, ix as f64 * 0.05, iy as f64 * 0.05, -1.10);
            }
        }
        let mut deck_map = LocalObstacleMap::new(cfg).unwrap();
        let (_, _, deck_fp) = pack_neg(&mut deck_map, [0.0, 0.0, 0.55], &deck_cloud, 0.0, [0.0, 0.0]);
        assert_eq!(deck_fp, 0, "sparse floor on elevated deck must not false-block");

        // Zero-copy build_terrain preserves sub-voxel hit bounds for the flat floor.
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

    // Smoke benchmark for 200x200x100 negative-obstacle overlay and zero-copy terrain build.
    #[test]
    fn neg_overlay_and_terrain_perf() {
        let cfg = LocalMapConfig::default();
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let mut cloud = Vec::with_capacity(4000 * 4);
        // Simulate cliffside walkway: floor on right (x >= 0), deep void on left (x < 0).
        for ix in 0..80 {
            for iy in -40..=40 {
                if (ix + iy) % 2 == 0 {
                    push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
                }
            }
        }
        for ix in -60..-4 {
            for iy in -30..=30 {
                if (ix + iy) % 3 == 0 {
                    push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, -2.0);
                }
            }
        }
        let meta = map.update([0.5, 0.0, 0.50], &cloud);
        let mut inflated = vec![0u8; meta.bitmap_bytes];
        let mut measured = vec![0u8; meta.bitmap_bytes];
        let mut known_free = vec![0u8; meta.bitmap_bytes];
        map.pack_inflated(&mut inflated);
        map.pack_measured(&mut measured);
        map.pack_known_free(&mut known_free);

        // Warm up scratch buffers once, then time 10 iterations.
        let confirmed = map.overlay_negative_obstacles_live(
            0.0,
            [0.5, 0.0],
            &mut inflated,
            &mut measured,
        );
        assert!(confirmed > 500, "expected cliff cells, got {confirmed}");

        let t0 = std::time::Instant::now();
        for _ in 0..10 {
            map.pack_inflated(&mut inflated);
            map.pack_measured(&mut measured);
            let c = map.overlay_negative_obstacles_live(
                0.0,
                [0.5, 0.0],
                &mut inflated,
                &mut measured,
            );
            assert_eq!(c, confirmed);
        }
        let neg_ms = t0.elapsed().as_secs_f64() * 100.0;

        let t1 = std::time::Instant::now();
        for _ in 0..10 {
            let terrain = map.build_terrain().expect("terrain");
            assert!(terrain.resolution() > 0.0);
        }
        let ter_ms = t1.elapsed().as_secs_f64() * 100.0;
        eprintln!(
            "[perf] 200x200x100 pack+neg_overlay={neg_ms:.3} ms (confirmed={confirmed}), build_terrain={ter_ms:.3} ms (hits={})",
            meta.hit_bounds_count
        );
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
            !test_bit(&map.known_free_bits, gp),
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
        for _ in 0..3 {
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
            map.inflated_count,
            map.known_free_count,
        );
        // Matches the `> L_HIT` 1-hit smear pruning threshold merged from autonomy-p1.
        assert_eq!(map.occupied_count, 17744);
        assert_eq!(map.inflated_count, 463598);
    }

    // Descending 30 deg stairs must not be walled off by overlay_negative_obstacles_live,
    // while a real shear pit after ring wrap matches packed overlay bit-for-bit.
    #[test]
    fn neg_overlay_live_allows_descending_stairs_and_matches_packed_pit() {
        let cfg = neg_cfg(0.05, 120, 80, 80, 4.0);
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let mut stair_cloud = Vec::new();
        for ix in -10..=10 {
            for iy in -10..=10 {
                push_pt(&mut stair_cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
        // 5 descending 30 deg stair treads (0.17 m riser, 0.30 m tread) with 0.10 m lip shadow.
        for step in 1..=5 {
            let x0 = 0.50 + (step - 1) as f64 * 0.30;
            let z = -(step as f64) * 0.17;
            for ix in 2..=6 {
                let wx = x0 + ix as f64 * 0.05;
                for iy in -10..=10 {
                    push_pt(&mut stair_cloud, wx, iy as f64 * 0.05, z);
                }
            }
        }
        let (_, _, confirmed) = pack_neg(&mut map, [0.0, 0.0, 0.50], &stair_cloud, 0.0, [0.0, 0.0]);
        assert_eq!(confirmed, 0, "descending 30 deg stairs must not be walled off");

        // Real shear pit after rolling the ring buffer: live and packed overlays must agree bit-for-bit.
        let mut pit_map = LocalObstacleMap::new(cfg).unwrap();
        pit_map.update([0.0, 0.0, 0.50], &[]);
        let mut pit_cloud = Vec::new();
        for ix in -12..=10 {
            for iy in -10..=10 {
                push_pt(&mut pit_cloud, 0.35 + ix as f64 * 0.05, -0.25 + iy as f64 * 0.05, 0.0);
            }
        }
        for ix in 16..=28 {
            for iy in -8..=8 {
                push_pt(&mut pit_cloud, 0.35 + ix as f64 * 0.05, -0.25 + iy as f64 * 0.05, -0.90);
            }
        }
        let (_, _, c_live) = pack_neg(&mut pit_map, [0.35, -0.25, 0.55], &pit_cloud, 0.0, [0.35, -0.25]);
        assert_ne!(pit_map.ring, [0, 0, 0], "ring should be wrapped before live overlay check");
        assert!(c_live > 10, "real shear pit must still be detected, got {c_live}");
    }

    // Gentle 10 deg downhill slope with sparse LiDAR rings must not trigger false cliffs.
    #[test]
    fn neg_overlay_live_allows_gentle_downhill_slope() {
        let mut map = LocalObstacleMap::new(neg_cfg(0.05, 140, 80, 80, 4.0)).unwrap();
        let mut cloud = Vec::new();
        for ix in -10..=5 {
            for iy in -12..=12 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
        // Sparse rings spaced 0.25 m apart down a 10 deg slope (tan 10 deg ~= 0.1763),
        // leaving unmeasured gaps where known-free rays pass below ground_z - 0.30.
        let slope = 10.0_f64.to_radians().tan();
        for ring in 1..=10 {
            let wx = 0.25 + ring as f64 * 0.25;
            let wz = -(wx - 0.25) * slope;
            for iy in -12..=12 {
                push_pt(&mut cloud, wx, iy as f64 * 0.05, wz);
            }
        }
        let (_, _, confirmed) = pack_neg(&mut map, [0.0, 0.0, 0.50], &cloud, 0.0, [0.0, 0.0]);
        assert_eq!(confirmed, 0, "10 deg downhill slope with sparse rings must not false-cliff");
    }

    // bar_z == 0 and bar_z + dz_max < 0 must not underflow usize or panic in Pass 6.
    #[test]
    fn neg_overlay_negative_inf_z_no_panic() {
        let cfg = LocalMapConfig {
            inflate_z_min_m: -1.30,
            inflate_z_max_m: -1.00,
            ..neg_cfg(0.05, 80, 80, 24, 4.0)
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let mut cloud = Vec::new();
        for ix in -10..=10 {
            for iy in -8..=8 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
        for ix in 16..=26 {
            for iy in -6..=6 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, -0.55);
            }
        }
        // bar_z = 19, dz_max = -20 -> bar_z + dz_max = -1 < 0; must stamp measured without panic.
        let (mut inf, mut meas, confirmed) = pack_neg(&mut map, [0.0, 0.0, 0.0], &cloud, 0.0, [0.0, 0.0]);
        assert!(confirmed > 10, "expected pit confirmed without panic, got {confirmed}");

        // Also check bar_z == 0 with negative dz_max.
        let c0 = map.overlay_negative_obstacles_live(-0.94, [0.0, 0.0], &mut inf, &mut meas);
        assert_eq!(c0, 0);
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
                        test_bit(&map.occupied_bits, idx) || test_bit(&map.known_free_bits, idx),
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

    // Real 0.55 m loading-dock pit at dist 2.0..2.7 m with a 0.95 m occluded near-lip shadow
    // must still be detected and shadow-backfilled right up to the physical deck lip.
    #[test]
    fn neg_overlay_detects_half_meter_pit_with_lip_shadow() {
        let mut map = LocalObstacleMap::new(neg_cfg(0.05, 160, 120, 80, 5.0)).unwrap();
        let mut cloud = Vec::new();
        // Elevated deck at z=0.55 from x in [-0.50, 1.15], y in [-0.80, +0.80].
        for ix in -10..=23 {
            for iy in -16..=16 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.55);
            }
        }
        // Occluded shadow gap x in (1.15, 2.05) has zero returns; pit floor at z=0.00..0.05 visible at x in [2.10, 2.75].
        for ix in 42..=55 {
            for iy in -12..=12 {
                let pz = if ix == 44 { 0.06 } else { 0.00 };
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, pz);
            }
        }
        let (inf, meas, confirmed) = pack_neg(&mut map, [0.0, 0.0, 1.05], &cloud, 0.55, [0.0, 0.0]);
        assert!(
            confirmed > 30,
            "0.55 m pit at dist 2.1..2.75 m must be detected and shadow-backfilled, got {confirmed}"
        );
        // Physical pit lip at x=1.20 (shadow side) must be blocked at barrier height (0.55 + 0.35 = 0.90),
        // while solid deck at x=0.60 remains completely clear.
        assert!(
            bit_at(&map, &meas, 1.22, 0.02, 0.90),
            "lip shadow at x=1.22 must be back-filled as negative obstacle"
        );
        assert!(
            !bit_at(&map, &inf, 0.60, 0.02, 0.90),
            "solid deck well before lip (x=0.60) must remain clear"
        );
    }

    // Level-LiDAR downhill staircase: intermediate steps lie inside the near-field blind zone
    // while a mid-landing 0.36 m lower is visible at dist 2.2..2.8 m -> must not emit false cliffs.
    #[test]
    fn neg_overlay_level_lidar_downhill_stairs_clear() {
        let mut map = LocalObstacleMap::new(neg_cfg(0.05, 160, 120, 80, 5.0)).unwrap();
        let mut cloud = Vec::new();
        // Zero floor returns in blind zone x in [0.0, 2.1]; mid-landing visible at x in [2.15, 2.80], z=0.36.
        for ix in 43..=56 {
            for iy in -12..=12 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.36);
            }
        }
        let (_, _, confirmed) = pack_neg(&mut map, [0.0, 0.0, 1.32], &cloud, 0.72, [0.0, 0.0]);
        assert_eq!(
            confirmed, 0,
            "gentle downhill landing behind level-LiDAR blind zone must not trigger false cliff"
        );
    }

    // Physical area calibration must keep 0.55 m pit detection active at 10 cm voxel resolution.
    #[test]
    fn neg_overlay_pit_10cm_grid() {
        let mut map = LocalObstacleMap::new(neg_cfg(0.10, 80, 60, 40, 5.0)).unwrap();
        let mut cloud = Vec::new();
        for ix in -5..=11 {
            for iy in -8..=8 {
                push_pt(&mut cloud, ix as f64 * 0.10, iy as f64 * 0.10, 0.55);
            }
        }
        for ix in 21..=27 {
            for iy in -6..=6 {
                push_pt(&mut cloud, ix as f64 * 0.10, iy as f64 * 0.10, 0.00);
            }
        }
        let (_, _, confirmed) = pack_neg(&mut map, [0.0, 0.0, 1.05], &cloud, 0.55, [0.0, 0.0]);
        assert!(
            confirmed > 8,
            "0.55 m pit must still be detected at 10 cm resolution, got {confirmed}"
        );
    }

    // Level-LiDAR downhill staircase at 10 cm resolution must also stay free of false cliffs.
    #[test]
    fn neg_overlay_level_lidar_stairs_10cm_grid() {
        let mut map = LocalObstacleMap::new(neg_cfg(0.10, 80, 60, 40, 5.0)).unwrap();
        let mut cloud = Vec::new();
        for ix in 22..=28 {
            for iy in -6..=6 {
                push_pt(&mut cloud, ix as f64 * 0.10, iy as f64 * 0.10, 0.36);
            }
        }
        let (_, _, confirmed) = pack_neg(&mut map, [0.0, 0.0, 1.32], &cloud, 0.72, [0.0, 0.0]);
        assert_eq!(
            confirmed, 0,
            "gentle downhill landing behind blind zone at 10 cm must not trigger false cliff"
        );
    }

    // Steep descending stairs with riser shadows stay clear while unguarded side cliffs block.
    #[test]
    fn negative_obstacle_steep_stairs_and_side_cliff() {
        let mut map = LocalObstacleMap::new(neg_cfg(0.05, 120, 80, 80, 5.0)).unwrap();
        let mut cloud = Vec::new();
        for ix in -12..=6 {
            for iy in -13..=13 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
        for s in 1..=8 {
            let x_start = 0.30 + (s as f64 - 1.0) * 0.28 + 0.10;
            let x_end = 0.30 + (s as f64) * 0.28;
            let z = -(s as f64) * 0.17;
            let mut wx = x_start;
            while wx <= x_end + 1e-4 {
                for iy in -13..=13 {
                    push_pt(&mut cloud, wx, iy as f64 * 0.05, z);
                }
                wx += 0.05;
            }
        }
        for ix in -10..=50 {
            for iy in 16..=36 {
                let wx = ix as f64 * 0.05;
                let wy = iy as f64 * 0.05;
                push_pt(&mut cloud, wx, wy, -1.60);
                push_pt(&mut cloud, wx, -wy, -1.60);
            }
        }

        let (inflated, measured, confirmed) = pack_neg(&mut map, [0.0, 0.0, 0.45], &cloud, 0.0, [0.0, 0.0]);
        assert!(confirmed > 20, "side cliffs should still raise negative obstacles, got {confirmed}");

        for ix in 7..=43 {
            let wx = ix as f64 * 0.05;
            for &wy in &[-0.30, 0.0, 0.30] {
                assert!(
                    !bit_at(&map, &measured, wx, wy, 0.35) && !bit_at(&map, &inflated, wx, wy, 0.35),
                    "steep descending stair blocked at ({wx:.2}, {wy:.2})"
                );
            }
        }
        assert!(bit_at(&map, &measured, 1.00, 0.90, 0.35), "left cliff missing");
        assert!(bit_at(&map, &measured, 1.00, -0.90, 0.35), "right cliff missing");
    }

    // Steep 24x28 descending stairs stay clear while unguarded side cliffs remain blocked.
    #[test]
    fn negative_obstacle_24x28_stairs_clear_cliff_blocks() {
        let cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: 120,
            size_y: 80,
            size_z: 80,
            max_ray_range_m: 5.0,
            min_range_m: 0.15,
            inflation_radius_m: 0.25,
            inflate_z_min_m: -0.35,
            inflate_z_max_m: 0.25,
            roll_slide_m: 0.0,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let mut cloud = Vec::new();
        for ix in -12..=6 {
            for iy in -13..=13 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
        for s in 1..=6 {
            let x_start = 0.30 + (s as f64 - 1.0) * 0.28 + 0.06;
            let x_end = 0.30 + (s as f64) * 0.28;
            let z = -(s as f64) * 0.24;
            let mut wx = x_start;
            while wx <= x_end + 1e-4 {
                for iy in -13..=13 {
                    push_pt(&mut cloud, wx, iy as f64 * 0.05, z);
                }
                wx += 0.05;
            }
        }
        for ix in -10..=45 {
            for iy in 16..=36 {
                let wx = ix as f64 * 0.05;
                let wy = iy as f64 * 0.05;
                push_pt(&mut cloud, wx, wy, -1.60);
                push_pt(&mut cloud, wx, -wy, -1.60);
            }
        }

        let meta = map.update([0.0, 0.0, 0.45], &cloud);
        let mut inflated = vec![0u8; meta.bitmap_bytes];
        let mut measured = vec![0u8; meta.bitmap_bytes];
        map.pack_inflated(&mut inflated);
        map.pack_measured(&mut measured);

        let confirmed = map.overlay_negative_obstacles_live(
            0.0,
            [0.0, 0.0],
            &mut inflated,
            &mut measured,
        );
        assert!(confirmed > 20, "side cliffs must still raise negative obstacles, got {confirmed}");

        let bit_at = |buf: &[u8], wx: f64, wy: f64, wz: f64| -> bool {
            let (lx, ly, lz) = map.world_to_logical(wx, wy, wz).unwrap();
            let lin = (lz * map.sy + ly) * map.sx + lx;
            (buf[lin >> 3] & (1u8 << (lin & 7))) != 0
        };
        for ix in 7..=39 {
            let wx = ix as f64 * 0.05;
            for &wy in &[-0.30, 0.0, 0.30] {
                assert!(
                    !bit_at(&measured, wx, wy, 0.35) && !bit_at(&inflated, wx, wy, 0.35),
                    "24x28 descending stair blocked at ({wx:.2}, {wy:.2})"
                );
            }
        }
        assert!(bit_at(&measured, 1.00, 0.90, 0.35), "left cliff missing");
        assert!(bit_at(&measured, 1.00, -0.90, 0.35), "right cliff missing");
    }

    // Quantized 24x32 descending stairs with a +7 cm noisy riser voxel stay clear while side cliffs and 0.40 m drops block.
    #[test]
    fn neg_obs_24x32_noisy_riser_clear() {
        let cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: 120,
            size_y: 80,
            size_z: 80,
            max_ray_range_m: 5.0,
            min_range_m: 0.15,
            inflation_radius_m: 0.25,
            inflate_z_min_m: -0.35,
            inflate_z_max_m: 0.25,
            roll_slide_m: 0.0,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let mut cloud = Vec::new();
        // Step 2 (x in [1.12, 1.44], z = 0.48)
        let mut wx = 1.12;
        while wx <= 1.44 + 1e-4 {
            for iy in -13..=13 {
                push_pt(&mut cloud, wx, iy as f64 * 0.05, 0.48);
            }
            wx += 0.05;
        }
        // Noisy +7 cm riser voxels on Step 2 lip.
        push_pt(&mut cloud, 1.13, -0.25, 0.551);
        push_pt(&mut cloud, 1.13, -0.20, 0.551);
        // Step 1 (x in [0.80, 1.12], z = 0.225)
        let mut wx = 0.80;
        while wx <= 1.12 + 1e-4 {
            for iy in -13..=13 {
                push_pt(&mut cloud, wx, iy as f64 * 0.05, 0.225);
            }
            wx += 0.05;
        }
        // Floor (x in [-0.20, 0.80], z = 0.0)
        let mut wx = -0.20;
        while wx <= 0.80 + 1e-4 {
            for iy in -13..=13 {
                push_pt(&mut cloud, wx, iy as f64 * 0.05, 0.0);
            }
            wx += 0.05;
        }
        // Side cliffs (x in [-0.20, 1.50], |y| in [0.85, 1.60], z = -1.60)
        for ix in -4..=30 {
            let x = ix as f64 * 0.05;
            for iy in 17..=32 {
                let y = iy as f64 * 0.05;
                push_pt(&mut cloud, x, y, -1.60);
                push_pt(&mut cloud, x, -y, -1.60);
            }
        }
        let meta = map.update([1.55, 0.0, 1.18], &cloud);
        let mut inflated = vec![0u8; meta.bitmap_bytes];
        let mut measured = vec![0u8; meta.bitmap_bytes];
        map.pack_inflated(&mut inflated);
        map.pack_measured(&mut measured);

        let confirmed = map.overlay_negative_obstacles_live(
            0.525,
            [1.36, 0.0],
            &mut inflated,
            &mut measured,
        );
        assert!(confirmed > 10, "side cliffs should trigger negative obstacles, got {confirmed}");

        let bit_at = |buf: &[u8], wx: f64, wy: f64, wz: f64| -> bool {
            let (lx, ly, lz) = map.world_to_logical(wx, wy, wz).unwrap();
            let lin = (lz * map.sy + ly) * map.sx + lx;
            (buf[lin >> 3] & (1u8 << (lin & 7))) != 0
        };
        for ix in 4..=21 {
            let x = ix as f64 * 0.05;
            for &y in &[-0.30, -0.20, 0.0, 0.30] {
                assert!(
                    !bit_at(&measured, x, y, 0.875) && !bit_at(&inflated, x, y, 0.875),
                    "24x32 noisy riser stair blocked at ({x:.2}, {y:.2})"
                );
            }
        }
        assert!(bit_at(&measured, 0.80, 0.95, 0.875), "left cliff missing");
        assert!(bit_at(&measured, 0.80, -0.95, 0.875), "right cliff missing");

        // Case B: flat floor dropping sheerly to -0.40 m must still block.
        let mut drop_map = LocalObstacleMap::new(cfg).unwrap();
        let mut drop_cloud = Vec::new();
        for ix in -12..=12 {
            for iy in -12..=12 {
                push_pt(&mut drop_cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
        for ix in 15..=28 {
            for iy in -10..=10 {
                push_pt(&mut drop_cloud, ix as f64 * 0.05, iy as f64 * 0.05, -0.40);
            }
        }
        let dmeta = drop_map.update([0.0, 0.0, 0.45], &drop_cloud);
        let mut dinf = vec![0u8; dmeta.bitmap_bytes];
        let mut dmeas = vec![0u8; dmeta.bitmap_bytes];
        drop_map.pack_inflated(&mut dinf);
        drop_map.pack_measured(&mut dmeas);
        let dconfirmed = drop_map.overlay_negative_obstacles_live(
            0.0,
            [0.0, 0.0],
            &mut dinf,
            &mut dmeas,
        );
        assert!(dconfirmed > 5, "0.40 m sheer drop must still block, got {dconfirmed}");
    }

    // A narrow flat-floor trench must still be flagged as a negative obstacle (never bridged).
    #[test]
    fn negative_obstacle_flat_trench_blocks() {
        let mut map = LocalObstacleMap::new(neg_cfg(0.05, 80, 80, 60, 4.0)).unwrap();
        let mut cloud = Vec::new();
        for ix in -16..=14 {
            for iy in -16..=16 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
        for ix in 21..=45 {
            for iy in -16..=16 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
        for ix in 15..=20 {
            for iy in -10..=10 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, -0.80);
            }
        }
        let (_, measured, confirmed) = pack_neg(&mut map, [0.0, 0.0, 0.45], &cloud, 0.0, [0.0, 0.0]);
        assert!(confirmed > 5, "flat trench must trigger negative obstacle");
        assert!(bit_at(&map, &measured, 0.875, 0.0, 0.35));
    }

    // Blind-zone rays on steep descent stay clear along mapped stair path while keeping -Y cliff and pits blocked.
    #[test]
    fn negative_obstacle_blind_steep_descent_with_mapped_path() {
        let mut cfg = LocalMapConfig::default();
        cfg.resolution_m = 0.05;
        cfg.size_x = 160;
        cfg.size_y = 120;
        cfg.size_z = 80;
        cfg.inflation_radius_m = 0.31;
        cfg.inflate_z_min_m = -0.35;
        cfg.inflate_z_max_m = 0.05;
        let mut map = LocalObstacleMap::new(cfg).unwrap();

        let mut cloud = Vec::new();
        for ix in 23..=28 {
            for iy in -13..=13 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.80);
            }
        }
        for ix in -16..=0 {
            for iy in -13..=13 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
        for ix in -4..=28 {
            for iy in -32..=-16 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }

        let meta = map.update([1.26, 0.0, 1.22], &cloud);
        let mut inflated = vec![0u8; meta.bitmap_bytes];
        let mut measured = vec![0u8; meta.bitmap_bytes];
        let mut known_free = vec![0u8; meta.bitmap_bytes];
        map.pack_inflated(&mut inflated);
        map.pack_measured(&mut measured);
        map.pack_known_free(&mut known_free);

        let mapped_path = [
            [1.60, 0.0, 1.35],
            [1.26, 0.0, 1.21],
            [0.86, 0.0, 0.99],
            [0.30, 0.0, 0.67],
            [0.02, 0.0, 0.51],
            [-0.80, 0.0, 0.43],
        ];
        let confirmed = map.overlay_negative_obstacles_live_with_path(
            0.80,
            [1.26, 0.0],
            &mapped_path,
            0.39,
            &mut inflated,
            &mut measured,
        );
        assert!(confirmed > 10, "expected -Y open cliff to still raise barrier, got {confirmed}");

        let bit_at = |buf: &[u8], wx: f64, wy: f64, wz: f64| -> bool {
            let (lx, ly, lz) = map.world_to_logical(wx, wy, wz).unwrap();
            let lin = (lz * map.sy + ly) * map.sx + lx;
            (buf[lin >> 3] & (1u8 << (lin & 7))) != 0
        };
        for &cx in &[0.30, 0.60, 0.90] {
            assert!(
                !bit_at(&inflated, cx, 0.0, 1.15),
                "blind-zone stair centerline at x={cx} must stay clear"
            );
        }
        assert!(
            bit_at(&measured, 0.60, -0.90, 1.15) || bit_at(&inflated, 0.60, -0.68, 1.15),
            "expected open -Y cliff edge to stay blocked"
        );

        let mut pit_cloud = cloud.clone();
        for ix in 8..=13 {
            for iy in -4..=4 {
                push_pt(&mut pit_cloud, ix as f64 * 0.05, iy as f64 * 0.05, -0.20);
            }
        }
        let mut pit_map = LocalObstacleMap::new(cfg).unwrap();
        let pmeta = pit_map.update([1.26, 0.0, 1.22], &pit_cloud);
        let mut pinf = vec![0u8; pmeta.bitmap_bytes];
        let mut pmeas = vec![0u8; pmeta.bitmap_bytes];
        let mut pfree = vec![0u8; pmeta.bitmap_bytes];
        pit_map.pack_inflated(&mut pinf);
        pit_map.pack_measured(&mut pmeas);
        pit_map.pack_known_free(&mut pfree);
        let pit_cnt = pit_map.overlay_negative_obstacles_live_with_path(
            0.80,
            [1.26, 0.0],
            &mapped_path,
            0.39,
            &mut pinf,
            &mut pmeas,
        );
        assert!(pit_cnt > 0 && bit_at(&pinf, 0.55, 0.0, 1.15), "deep unmapped pit on stair must block");
    }

    // A sudden -0.60 m pit at 2.0 m distance with pit-floor hits must not be exempted as a ramp.
    #[test]
    fn pit_dropoff_not_exempt_by_ramp() {
        let mut map = LocalObstacleMap::new(neg_cfg(0.05, 120, 80, 60, 4.0)).unwrap();
        let mut cloud = Vec::new();
        for ix in -10..=28 {
            for iy in -10..=10 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
        for ix in 35..=47 {
            for iy in -8..=8 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, -0.60);
            }
        }
        let (_, _, confirmed) = pack_neg(&mut map, [0.0, 0.0, 0.50], &cloud, 0.0, [0.0, 0.0]);
        assert!(confirmed > 10, "expected 0.60 m vertical pit flagged, got {confirmed}");
    }

    // A 0.50 m ditch on a 30 deg mountain slope must be detected while a continuous
    // 30 deg slope (cross-slope or downhill) and descending stairs remain passable.
    #[test]
    fn neg_obs_sloped_ditch() {
        let slope = 30.0_f64.to_radians().tan();
        let cfg = neg_cfg(0.05, 140, 100, 100, 5.0);

        // 1) 30 deg cross-slope trail with a 0.50 m ditch at x in [1.70, 2.20].
        let mut cross_ditch = Vec::new();
        let mut cross_clear = Vec::new();
        for ix in -4..=52 {
            let x = ix as f64 * 0.05;
            for iy in -16..=16 {
                let y = iy as f64 * 0.05;
                let z = slope * y;
                push_pt(&mut cross_clear, x, y, z);
                let in_ditch = (1.70..=2.20).contains(&x) && (-0.50..=0.25).contains(&y);
                push_pt(&mut cross_ditch, x, y, if in_ditch { z - 0.50 } else { z });
            }
        }
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let (_, meas, ditch_cnt) = pack_neg(&mut map, [0.0, 0.0, 0.50], &cross_ditch, 0.0, [0.0, 0.0]);
        assert!(ditch_cnt > 15, "0.50 m ditch on 30 deg cross-slope must block, got {ditch_cnt}");
        assert!(bit_at(&map, &meas, 1.95, 0.0, 0.35), "ditch center on 30 deg slope must block");
        assert!(!bit_at(&map, &meas, 0.90, 0.0, 0.35), "intact 30 deg slope ahead must stay clear");

        let mut clear_cross = LocalObstacleMap::new(cfg).unwrap();
        let (_, _, clear_cross_cnt) =
            pack_neg(&mut clear_cross, [0.0, 0.0, 0.50], &cross_clear, 0.0, [0.0, 0.0]);
        assert_eq!(clear_cross_cnt, 0, "continuous 30 deg cross-slope must remain passable");

        // 2) Continuous 30 deg downhill slope vs 0.50 m ditch on that downhill slope.
        let mut down_clear = Vec::new();
        let mut down_ditch = Vec::new();
        for ix in -12..=52 {
            let x = ix as f64 * 0.05;
            let z = -slope * x;
            for iy in -16..=16 {
                let y = iy as f64 * 0.05;
                push_pt(&mut down_clear, x, y, z);
                let in_ditch = (1.40..=1.95).contains(&x) && y.abs() <= 0.50;
                push_pt(&mut down_ditch, x, y, if in_ditch { z - 0.50 } else { z });
            }
        }
        let mut down_map = LocalObstacleMap::new(cfg).unwrap();
        let (_, _, down_clear_cnt) =
            pack_neg(&mut down_map, [0.0, 0.0, 0.50], &down_clear, 0.0, [0.0, 0.0]);
        assert_eq!(down_clear_cnt, 0, "continuous 30 deg downhill slope must remain passable");

        let mut down_ditch_map = LocalObstacleMap::new(cfg).unwrap();
        let (_, dmeas, down_ditch_cnt) =
            pack_neg(&mut down_ditch_map, [0.0, 0.0, 0.50], &down_ditch, 0.0, [0.0, 0.0]);
        assert!(
            down_ditch_cnt > 10 && bit_at(&down_ditch_map, &dmeas, 1.65, 0.0, 0.35),
            "0.50 m ditch on 30 deg downhill slope must block, got {down_ditch_cnt}"
        );

        // 3) 30 deg descending stairs must still remain passable.
        let mut stair_cloud = Vec::new();
        for ix in -10..=8 {
            for iy in -12..=12 {
                push_pt(&mut stair_cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
        for step in 1..=6 {
            let x0 = 0.45 + (step - 1) as f64 * 0.30;
            let z = -(step as f64) * 0.17;
            for ix in 2..=6 {
                for iy in -12..=12 {
                    push_pt(&mut stair_cloud, x0 + ix as f64 * 0.05, iy as f64 * 0.05, z);
                }
            }
        }
        let mut stair_map = LocalObstacleMap::new(cfg).unwrap();
        let (_, _, stair_cnt) =
            pack_neg(&mut stair_map, [0.0, 0.0, 0.50], &stair_cloud, 0.0, [0.0, 0.0]);
        assert_eq!(stair_cnt, 0, "30 deg descending stairs must remain passable");
    }

    // A 0.60 m ditch on a 20 deg uphill ramp (CL2_slope20_ditch60) must stamp barriers
    // at local uphill body height with and without support_bits, leaving intact ramp clear.
    #[test]
    fn neg_obs_uphill_ditch_20deg() {
        let slope = 20.0_f64.to_radians().tan();
        let cfg = neg_cfg(0.05, 140, 100, 100, 5.0);
        let mut cloud = Vec::new();
        for ix in -8..=54 {
            let x = ix as f64 * 0.05;
            let z = slope * x;
            for iy in -24..=24 {
                let y = iy as f64 * 0.05;
                let in_ditch = (1.20..=1.80).contains(&x) && y.abs() <= 0.80;
                push_pt(&mut cloud, x, y, if in_ditch { z - 0.60 } else { z });
            }
        }
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let (_, meas, cnt) = pack_neg(&mut map, [0.0, 0.0, 0.50], &cloud, 0.0, [0.0, 0.0]);
        let z_bar = slope * 1.50 + 0.35;
        assert!(cnt > 15, "0.60 m ditch on 20 deg uphill ramp must block, got {cnt}");
        assert!(
            bit_at(&map, &meas, 1.50, 0.0, z_bar),
            "20 deg uphill ditch barrier must be stamped at local slope height z={z_bar:.2}"
        );
        assert!(
            !bit_at(&map, &meas, 0.80, 0.0, slope * 0.80 + 0.35),
            "intact 20 deg uphill ramp before ditch must stay clear"
        );

        // Also verify live surface-classified path (`overlay_negative_obstacles_live_with_support`).
        let mut smap = LocalObstacleMap::new(cfg).unwrap();
        let meta = smap.update([0.0, 0.0, 0.48], &cloud);
        let mut inf = vec![0u8; meta.bitmap_bytes];
        let mut smeas = vec![0u8; meta.bitmap_bytes];
        let mut kf = vec![0u8; meta.bitmap_bytes];
        let mut sup = vec![0u8; meta.bitmap_bytes];
        let mut obs = vec![0u8; meta.bitmap_bytes];
        smap.pack_inflated(&mut inf);
        smap.pack_measured(&mut smeas);
        smap.pack_known_free(&mut kf);
        use crate::surface_classify::{LocalSurfaceClassifier, LocalSurfaceConfig};
        let mut clf = LocalSurfaceClassifier::default();
        let scfg = LocalSurfaceConfig::default();
        assert!(clf.classify(
            meta.size_x, meta.size_y, meta.size_z, meta.resolution_m, meta.min_xyz,
            &smeas, &kf, [0.0, 0.0, 0.48], scfg, &mut sup, &mut obs,
        ));
        let scnt = smap.overlay_negative_obstacles_live_with_support(
            0.0, [0.0, 0.0], &[], scfg.support_height_m, Some(&sup), &mut inf, &mut smeas,
        );
        assert!(scnt > 15, "20 deg uphill ditch with support_bits must block, got {scnt}");
        assert!(
            bit_at(&smap, &smeas, 1.50, 0.0, z_bar),
            "20 deg uphill ditch with support_bits must stamp barrier at z={z_bar:.2}"
        );
    }

    // A 0.50 m ditch on a 30 deg uphill ramp (whose ditch floor lies above flat ground_z)
    // must stamp barriers at local slope height (~1.22 m at x=1.50 m).
    #[test]
    fn neg_obs_uphill_ditch_30deg() {
        let slope = 30.0_f64.to_radians().tan();
        let cfg = neg_cfg(0.05, 140, 100, 120, 5.0);
        let mut cloud = Vec::new();
        for ix in -6..=54 {
            let x = ix as f64 * 0.05;
            let z = slope * x;
            for iy in -16..=16 {
                let y = iy as f64 * 0.05;
                let in_ditch = (1.30..=1.85).contains(&x) && y.abs() <= 0.55;
                push_pt(&mut cloud, x, y, if in_ditch { z - 0.50 } else { z });
            }
        }
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let (_, meas, cnt) = pack_neg(&mut map, [0.0, 0.0, 0.50], &cloud, 0.0, [0.0, 0.0]);
        let z_bar = slope * 1.55 + 0.35;
        assert!(cnt > 15, "0.50 m ditch on 30 deg uphill ramp must block, got {cnt}");
        assert!(
            bit_at(&map, &meas, 1.55, 0.0, z_bar),
            "30 deg uphill ditch barrier must be stamped at local slope height z={z_bar:.2}"
        );
        assert!(
            !bit_at(&map, &meas, 0.85, 0.0, slope * 0.85 + 0.35),
            "intact 30 deg uphill ramp before ditch must stay clear"
        );

        // Known-free-only uphill opening (no ditch-floor hits inside x in [1.30, 1.85], only
        // rays hitting a recessed far wall at x=1.90 below the ramp plane) must also block.
        let mut kf_cloud = Vec::new();
        for ix in -6..=54 {
            let x = ix as f64 * 0.05;
            let z = slope * x;
            for iy in -16..=16 {
                let y = iy as f64 * 0.05;
                if (1.30..=1.85).contains(&x) && y.abs() <= 0.55 {
                    continue;
                }
                push_pt(&mut kf_cloud, x, y, z);
            }
        }
        for iy in -11..=11 {
            let y = iy as f64 * 0.05;
            push_pt(&mut kf_cloud, 1.90, y, slope * 1.90 - 0.55);
        }
        let mut kf_map = LocalObstacleMap::new(cfg).unwrap();
        let (_, kf_meas, kf_cnt) = pack_neg(&mut kf_map, [0.0, 0.0, 0.50], &kf_cloud, 0.0, [0.0, 0.0]);
        assert!(kf_cnt > 10, "known-free-only 30 deg uphill ditch must block, got {kf_cnt}");
        assert!(
            bit_at(&kf_map, &kf_meas, 1.55, 0.0, z_bar),
            "known-free-only 30 deg uphill ditch must stamp barrier at z={z_bar:.2}"
        );
    }

    // Clean 20 deg and 30 deg uphill ramps (including cresting onto flat Floor 2)
    // and ascending stairs without ditches must emit zero false negative-obstacle barriers.
    #[test]
    fn neg_obs_clean_uphill_ramp() {
        let cfg = neg_cfg(0.05, 140, 100, 120, 5.0);
        for &deg in &[20.0_f64, 30.0] {
            let slope = deg.to_radians().tan();
            let mut ramp = Vec::new();
            for ix in -8..=56 {
                let x = ix as f64 * 0.05;
                let z = slope * x;
                for iy in -24..=24 {
                    push_pt(&mut ramp, x, iy as f64 * 0.05, z);
                }
            }
            let mut map = LocalObstacleMap::new(cfg).unwrap();
            let (_, _, cnt) = pack_neg(&mut map, [0.0, 0.0, 0.50], &ramp, 0.0, [0.0, 0.0]);
            assert_eq!(cnt, 0, "clean {deg} deg uphill ramp must emit zero barriers, got {cnt}");
        }

        // 30 deg uphill ramp cresting smoothly onto flat Floor 2 at x = 1.50 m.
        let slope30 = 30.0_f64.to_radians().tan();
        let mut crest = Vec::new();
        for ix in -8..=56 {
            let x = ix as f64 * 0.05;
            let z = slope30 * x.min(1.50);
            for iy in -20..=20 {
                push_pt(&mut crest, x, iy as f64 * 0.05, z);
            }
        }
        let mut crest_map = LocalObstacleMap::new(cfg).unwrap();
        let (_, _, crest_cnt) = pack_neg(&mut crest_map, [0.0, 0.0, 0.50], &crest, 0.0, [0.0, 0.0]);
        assert_eq!(crest_cnt, 0, "30 deg uphill ramp cresting onto flat Floor 2 must stay clear");

        // Intact ascending staircase without ditches must emit zero barriers.
        let mut stair = Vec::new();
        for ix in -8..=6 {
            for iy in -14..=14 {
                push_pt(&mut stair, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
        for s in 1..=8 {
            let x0 = 0.35 + (s - 1) as f64 * 0.30;
            let z = s as f64 * 0.16;
            for kx in 0..6 {
                for iy in -14..=14 {
                    push_pt(&mut stair, x0 + kx as f64 * 0.05, iy as f64 * 0.05, z);
                }
            }
        }
        let mut stair_map = LocalObstacleMap::new(cfg).unwrap();
        let (_, _, stair_cnt) = pack_neg(&mut stair_map, [0.0, 0.0, 0.50], &stair, 0.0, [0.0, 0.0]);
        assert_eq!(stair_cnt, 0, "clean ascending staircase must stay clear");
    }

    // Approaching a 30 deg uphill ramp (starting at x=0.60) from a dominant flat landing (~65%+
    // of the annulus) must still detect a 0.50 m ditch at x=1.65 (floor +0.106 m > -0.30 m)
    // and stamp virtual barriers at local ramp height.
    #[test]
    fn neg_obs_flat_to_30deg_ditch() {
        let slope = 30.0_f64.to_radians().tan();
        let cfg = neg_cfg(0.05, 140, 120, 120, 5.0);
        let mut cloud = Vec::new();
        for ix in -44..=56 {
            let x = ix as f64 * 0.05;
            let z = if x <= 0.60 { 0.0 } else { slope * (x - 0.60) };
            for iy in -44..=44 {
                let y = iy as f64 * 0.05;
                let in_ditch = (1.40..=1.90).contains(&x) && y.abs() <= 0.55;
                push_pt(&mut cloud, x, y, if in_ditch { z - 0.50 } else { z });
            }
        }
        let z_ramp_ditch = slope * (1.65 - 0.60);
        assert!(z_ramp_ditch - 0.50 > 0.10, "ditch floor must lie above +0.10 m (> -0.30 m)");
        let z_bar = z_ramp_ditch + 0.35;

        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let (_, meas, cnt) = pack_neg(&mut map, [0.0, 0.0, 0.50], &cloud, 0.0, [0.0, 0.0]);
        assert!(cnt > 15, "0.50 m ditch on flat-to-30deg ramp must block, got {cnt}");
        assert!(
            bit_at(&map, &meas, 1.65, 0.0, z_bar),
            "flat-to-30deg ditch barrier must stamp at local ramp height z={z_bar:.2}"
        );
        assert!(
            !bit_at(&map, &meas, 1.00, 0.0, slope * (1.00 - 0.60) + 0.35),
            "intact 30 deg ramp before ditch must stay clear"
        );
        assert!(
            !bit_at(&map, &meas, -0.80, 0.0, 0.35),
            "flat landing behind robot must stay clear"
        );

        // Also verify surface-classified support_bits path.
        let mut smap = LocalObstacleMap::new(cfg).unwrap();
        let meta = smap.update([0.0, 0.0, 0.48], &cloud);
        let mut inf = vec![0u8; meta.bitmap_bytes];
        let mut smeas = vec![0u8; meta.bitmap_bytes];
        let mut kf = vec![0u8; meta.bitmap_bytes];
        let mut sup = vec![0u8; meta.bitmap_bytes];
        let mut obs = vec![0u8; meta.bitmap_bytes];
        smap.pack_inflated(&mut inf);
        smap.pack_measured(&mut smeas);
        smap.pack_known_free(&mut kf);
        use crate::surface_classify::{LocalSurfaceClassifier, LocalSurfaceConfig};
        let mut clf = LocalSurfaceClassifier::default();
        let scfg = LocalSurfaceConfig::default();
        assert!(clf.classify(
            meta.size_x, meta.size_y, meta.size_z, meta.resolution_m, meta.min_xyz,
            &smeas, &kf, [0.0, 0.0, 0.48], scfg, &mut sup, &mut obs,
        ));
        let scnt = smap.overlay_negative_obstacles_live_with_support(
            0.0, [0.0, 0.0], &[], scfg.support_height_m, Some(&sup), &mut inf, &mut smeas,
        );
        assert!(scnt > 15, "flat-to-30deg ditch with support_bits must block, got {scnt}");
        assert!(
            bit_at(&smap, &smeas, 1.65, 0.0, z_bar),
            "flat-to-30deg ditch with support_bits must stamp barrier at z={z_bar:.2}"
        );
    }

    // Identical flat-to-30deg uphill ramp transition without a ditch must stamp zero barriers.
    #[test]
    fn neg_obs_flat_to_30deg_clean() {
        let slope = 30.0_f64.to_radians().tan();
        let cfg = neg_cfg(0.05, 140, 120, 120, 5.0);
        let mut cloud = Vec::new();
        for ix in -44..=56 {
            let x = ix as f64 * 0.05;
            let z = if x <= 0.60 { 0.0 } else { slope * (x - 0.60) };
            for iy in -44..=44 {
                push_pt(&mut cloud, x, iy as f64 * 0.05, z);
            }
        }
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let (_, _, cnt) = pack_neg(&mut map, [0.0, 0.0, 0.50], &cloud, 0.0, [0.0, 0.0]);
        assert_eq!(cnt, 0, "clean flat-to-30deg ramp must emit zero barriers, got {cnt}");

        let mut smap = LocalObstacleMap::new(cfg).unwrap();
        let meta = smap.update([0.0, 0.0, 0.48], &cloud);
        let mut inf = vec![0u8; meta.bitmap_bytes];
        let mut smeas = vec![0u8; meta.bitmap_bytes];
        let mut kf = vec![0u8; meta.bitmap_bytes];
        let mut sup = vec![0u8; meta.bitmap_bytes];
        let mut obs = vec![0u8; meta.bitmap_bytes];
        smap.pack_inflated(&mut inf);
        smap.pack_measured(&mut smeas);
        smap.pack_known_free(&mut kf);
        use crate::surface_classify::{LocalSurfaceClassifier, LocalSurfaceConfig};
        let mut clf = LocalSurfaceClassifier::default();
        let scfg = LocalSurfaceConfig::default();
        assert!(clf.classify(
            meta.size_x, meta.size_y, meta.size_z, meta.resolution_m, meta.min_xyz,
            &smeas, &kf, [0.0, 0.0, 0.48], scfg, &mut sup, &mut obs,
        ));
        let scnt = smap.overlay_negative_obstacles_live_with_support(
            0.0, [0.0, 0.0], &[], scfg.support_height_m, Some(&sup), &mut inf, &mut smeas,
        );
        assert_eq!(
            scnt, 0,
            "clean flat-to-30deg ramp with support_bits must emit zero barriers, got {scnt}"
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

    // Paired mapped-stair check: intact downhill steps stay clear while removing one tread
    // with deep void rays through the gap raises a barrier back-traced to the upper step lip.
    #[test]
    fn mapped_stair_intact_vs_missing_tread() {
        let mut cfg = LocalMapConfig::default();
        cfg.resolution_m = 0.05;
        cfg.size_x = 120;
        cfg.size_y = 80;
        cfg.size_z = 80;
        cfg.max_ray_range_m = 5.0;
        cfg.inflation_radius_m = 0.25;
        cfg.inflate_z_min_m = -0.35;
        cfg.inflate_z_max_m = 0.25;
        cfg.roll_slide_m = 0.0;

        let build_stair = |omit_step: Option<usize>| -> Vec<f32> {
            let mut cloud = Vec::new();
            for ix in -12..=6 {
                for iy in -13..=13 {
                    push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
                }
            }
            for s in 1..=6usize {
                let x_start = 0.30 + (s as f64 - 1.0) * 0.28 + 0.10;
                let x_end = 0.30 + (s as f64) * 0.28;
                let z = -(s as f64) * 0.17;
                let mut wx = x_start;
                while wx <= x_end + 1e-4 {
                    for iy in -13..=13 {
                        if omit_step == Some(s) {
                            if wx >= x_start + 0.06 {
                                push_pt(&mut cloud, wx, iy as f64 * 0.05, z - 0.65);
                            }
                        } else {
                            push_pt(&mut cloud, wx, iy as f64 * 0.05, z);
                        }
                    }
                    wx += 0.05;
                }
            }
            cloud
        };

        let mut mapped_path = vec![[-0.30, 0.0, 0.45], [0.30, 0.0, 0.45]];
        for s in 1..=6usize {
            let x_mid = 0.30 + (s as f64 - 0.5) * 0.28;
            let z_body = -(s as f64) * 0.17 + 0.45;
            mapped_path.push([x_mid, 0.0, z_body]);
        }

        let run_case = |omit_step: Option<usize>| -> (LocalObstacleMap, Vec<u8>, Vec<u8>, usize) {
            let mut map = LocalObstacleMap::new(cfg).unwrap();
            let cloud = build_stair(omit_step);
            let meta = map.update([0.0, 0.0, 0.45], &cloud);
            let mut inf = vec![0u8; meta.bitmap_bytes];
            let mut meas = vec![0u8; meta.bitmap_bytes];
            let mut free = vec![0u8; meta.bitmap_bytes];
            map.pack_inflated(&mut inf);
            map.pack_measured(&mut meas);
            map.pack_known_free(&mut free);
            let n = map.overlay_negative_obstacles_live_with_path(
                0.0,
                [0.0, 0.0],
                &mapped_path,
                0.45,
                &mut inf,
                &mut meas,
            );
            (map, inf, meas, n)
        };

        let bit_at = |map: &LocalObstacleMap, buf: &[u8], wx: f64, wy: f64, wz: f64| -> bool {
            let (lx, ly, lz) = map.world_to_logical(wx, wy, wz).unwrap();
            let lin = (lz * map.sy + ly) * map.sx + lx;
            (buf[lin >> 3] & (1u8 << (lin & 7))) != 0
        };

        let (intact_map, intact_inf, intact_meas, _) = run_case(None);
        for ix in 7..=36 {
            let wx = ix as f64 * 0.05;
            assert!(
                !bit_at(&intact_map, &intact_meas, wx, 0.0, 0.35)
                    && !bit_at(&intact_map, &intact_inf, wx, 0.0, 0.35),
                "intact mapped stair should stay clear at x={wx:.2}"
            );
        }

        let (broken_map, broken_inf, broken_meas, broken_cnt) = run_case(Some(3));
        assert!(broken_cnt > 5, "missing stair tread must raise negative obstacle, got {broken_cnt}");
        assert!(
            bit_at(&broken_map, &broken_meas, 1.05, 0.0, 0.35)
                && bit_at(&broken_map, &broken_inf, 0.90, 0.0, 0.35),
            "missing tread must block both gap (x=1.05) and back-traced lip shadow (x=0.90)"
        );

        let mut shallow_cloud = Vec::new();
        for ix in -12..=6 {
            for iy in -13..=13 {
                push_pt(&mut shallow_cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
        for s in 1..=6usize {
            let x_start = 0.30 + (s as f64 - 1.0) * 0.28 + 0.10;
            let x_end = 0.30 + (s as f64) * 0.28;
            let z = -(s as f64) * 0.17;
            let mut wx = x_start;
            while wx <= x_end + 1e-4 {
                for iy in -13..=13 {
                    if s == 3 {
                        if wx >= x_start + 0.06 {
                            push_pt(&mut shallow_cloud, wx, iy as f64 * 0.05, z - 0.26);
                        }
                    } else {
                        push_pt(&mut shallow_cloud, wx, iy as f64 * 0.05, z);
                    }
                }
                wx += 0.05;
            }
        }
        let mut smap = LocalObstacleMap::new(cfg).unwrap();
        let smeta = smap.update([0.0, 0.0, 0.45], &shallow_cloud);
        let mut sinf = vec![0u8; smeta.bitmap_bytes];
        let mut smeas = vec![0u8; smeta.bitmap_bytes];
        let mut sfree = vec![0u8; smeta.bitmap_bytes];
        smap.pack_inflated(&mut sinf);
        smap.pack_measured(&mut smeas);
        smap.pack_known_free(&mut sfree);
        let scnt = smap.overlay_negative_obstacles_live_with_path(
            0.0, [0.0, 0.0], &mapped_path, 0.45, &mut sinf, &mut smeas,
        );
        assert!(
            scnt > 5 && bit_at(&smap, &sinf, 0.90, 0.0, 0.35),
            "shallow -0.26 m missing-tread pit below z_map must still block lip (cnt={scnt})"
        );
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
            test_bit(&map.known_free_bits, map.phys_index(lx, ly, lz))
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
            test_bit(&map.known_free_bits, map.phys_index(lx, ly, lz)),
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
        // Confirm static wall to L_MAX over 3 scans.
        for _ in 0..3 {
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

    // Intact ascending stairs over a lower floor slab stay clear when 3D support is supplied,
    // while an open side drop and a pit under an overhead ceiling still raise negative barriers.
    #[test]
    fn ascending_stair_over_lower_floor_stays_clear() {
        use crate::surface_classify::{LocalSurfaceClassifier, LocalSurfaceConfig};

        let cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: 120,
            size_y: 80,
            size_z: 64,
            max_ray_range_m: 5.0,
            min_range_m: 0.15,
            inflation_radius_m: 0.25,
            inflate_z_min_m: -0.35,
            inflate_z_max_m: 0.10,
            roll_slide_m: 0.0,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        // Scan 1 (on 1F): observe lower floor slab at z=0.0 beneath the open staircase.
        let mut floor1_cloud = Vec::new();
        for ix in -10..=64 {
            for iy in -28..=28 {
                push_pt(&mut floor1_cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
        map.update([-0.30, 0.0, 0.48], &floor1_cloud);

        // Scan 2 (mid-stair on step 4): observe intact ascending 10-step staircase + side floor.
        let mut stair_cloud = Vec::new();
        for ix in -10..=64 {
            for iy in -28..=28 {
                let wy = iy as f64 * 0.05;
                if wy.abs() > 0.72 {
                    push_pt(&mut stair_cloud, ix as f64 * 0.05, wy, 0.0);
                }
            }
        }
        for s in 1..=10usize {
            let x0 = (s - 1) as f64 * 0.30;
            let z = s as f64 * 0.1125;
            for kx in 0..6 {
                let wx = x0 + kx as f64 * 0.05;
                for iy in -14..=14 {
                    push_pt(&mut stair_cloud, wx, iy as f64 * 0.05, z);
                }
            }
        }
        let robot_pos = [1.05, 0.0, 0.93]; // standing on step 4 (ground_z = 0.45 m)
        let meta = map.update(robot_pos, &stair_cloud);
        let mut inf = vec![0u8; meta.bitmap_bytes];
        let mut meas = vec![0u8; meta.bitmap_bytes];
        let mut kf = vec![0u8; meta.bitmap_bytes];
        let mut sup = vec![0u8; meta.bitmap_bytes];
        let mut obs = vec![0u8; meta.bitmap_bytes];
        map.pack_inflated(&mut inf);
        map.pack_measured(&mut meas);
        map.pack_known_free(&mut kf);
        let mut clf = LocalSurfaceClassifier::default();
        let scfg = LocalSurfaceConfig {
            support_height_m: 0.48,
            headroom_m: 0.80,
            max_step_height_m: 0.23,
            min_tread_depth_m: 0.20,
            max_climb_pitch_rad: 0.75,
            max_occluded_bridge_m: 0.40,
        };
        assert!(clf.classify(
            meta.size_x, meta.size_y, meta.size_z, meta.resolution_m, meta.min_xyz,
            &meas, &kf, robot_pos, scfg, &mut sup, &mut obs,
        ));
        let raw_meas = meas.clone();
        let _ = map.overlay_negative_obstacles_live_with_support(
            0.45,
            [robot_pos[0], robot_pos[1]],
            &[],
            0.48,
            Some(&sup),
            &mut inf,
            &mut meas,
        );
        let added_at = |wx: f64, wy: f64, wz: f64| -> bool {
            let Some((lx, ly, lz)) = map.world_to_logical(wx, wy, wz) else { return false; };
            let lin = (lz * map.sy + ly) * map.sx + lx;
            let bit = 1u8 << (lin & 7);
            (meas[lin >> 3] & bit) != 0 && (raw_meas[lin >> 3] & bit) == 0
        };
        for ix in 28..=56 {
            let wx = ix as f64 * 0.05;
            assert!(
                !added_at(wx, 0.0, 0.80),
                "ascending stair tread at x={wx:.2} must not receive phantom cliff barrier"
            );
        }
        // Open side drop directly off the unrailed stair edge (y=0.90, dist=0.90 m, z=0.00) stays guarded.
        assert!(added_at(1.05, 0.90, 0.80), "open side drop outside stair must stay blocked");

        // Overhead ceiling directly above a real pit must NOT suppress the pit barrier.
        let mut pit_map = LocalObstacleMap::new(cfg).unwrap();
        let mut pit_cloud = Vec::new();
        for ix in -12..=36 {
            for iy in -16..=16 {
                let wx = ix as f64 * 0.05;
                let wy = iy as f64 * 0.05;
                let z = if (1.00..=1.60).contains(&wx) && wy.abs() <= 0.60 { -0.55 } else { 0.0 };
                push_pt(&mut pit_cloud, wx, wy, z);
                if (0.80..=1.80).contains(&wx) {
                    push_pt(&mut pit_cloud, wx, wy, 1.80); // overhead ceiling
                }
            }
        }
        let pmeta = pit_map.update([0.0, 0.0, 0.48], &pit_cloud);
        let mut pinf = vec![0u8; pmeta.bitmap_bytes];
        let mut pmeas = vec![0u8; pmeta.bitmap_bytes];
        let mut pkf = vec![0u8; pmeta.bitmap_bytes];
        let mut psup = vec![0u8; pmeta.bitmap_bytes];
        let mut pobs = vec![0u8; pmeta.bitmap_bytes];
        pit_map.pack_inflated(&mut pinf);
        pit_map.pack_measured(&mut pmeas);
        pit_map.pack_known_free(&mut pkf);
        assert!(clf.classify(
            pmeta.size_x, pmeta.size_y, pmeta.size_z, pmeta.resolution_m, pmeta.min_xyz,
            &pmeas, &pkf, [0.0, 0.0, 0.48], scfg, &mut psup, &mut pobs,
        ));
        let pit_cnt = pit_map.overlay_negative_obstacles_live_with_support(
            0.0, [0.0, 0.0], &[], 0.48, Some(&psup), &mut pinf, &mut pmeas,
        );
        assert!(pit_cnt > 10, "real pit under ceiling must still raise negative barrier, got {pit_cnt}");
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

        // Now apply negative overlay on both and compare again.
        let gz = 0.91 - 0.35;
        let n20 = m220.overlay_negative_obstacles_live_with_path(gz, [1.64, 0.0], &[], 0.35, &mut inf220, &mut meas220);
        let n24 = m224.overlay_negative_obstacles_live_with_path(gz, [1.64, 0.0], &[], 0.35, &mut inf224, &mut meas224);
        assert_eq!(n20, n24, "negative overlay count diverged: 220={n20} 224={n24}");

        // Deferred box clear flushes cleanly on next update() and maintains exact inflation invariants.
        let mut dmap = LocalObstacleMap::new(raw_cfg(0.10, 40, 40, 24)).unwrap();
        let wall = [1.05_f32, 0.55, 0.45, 0.0];
        let ghost = [1.05_f32, 0.25, 0.45, 0.0];
        for _ in 0..3 {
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
}
