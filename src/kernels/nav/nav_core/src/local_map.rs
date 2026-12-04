//! In-process 3D rolling occupancy grid with shifted-Minkowski body-window inflation.
//!
//! Preserves all measured 3D occupied voxels (including ground and stairs) and
//! known-free evidence while inflating each occupied cell `z_occ` strictly into
//! `[z_occ + inflate_z_min_m, z_occ + inflate_z_max_m]`. In ground-hugging mode
//! (`[-body_height, -step_clearance]`), ground voxels never collide with a
//! ground-level query while obstacles above `step_clearance` and overhangs below
//! `body_height` are conservatively blocked.

#![forbid(unsafe_code)]

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

use crate::body::{LtNavAabb, LtNavVec3, NavTerrain};

// Zero-dependency multiplicative hash for u32 physical voxel indices.
// Mixes both low bits (bucket) and top 7 bits (SwissTable h2 tag).
#[derive(Default)]
struct FxHasher {
    hash: u64,
}

impl Hasher for FxHasher {
    #[inline(always)]
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.hash = (self.hash.rotate_left(5) ^ (b as u64)).wrapping_mul(0x517cc1b727220a95);
        }
    }

    #[inline(always)]
    fn write_u32(&mut self, i: u32) {
        self.hash = (self.hash.rotate_left(5) ^ (i as u64)).wrapping_mul(0x517cc1b727220a95);
    }

    #[inline(always)]
    fn finish(&self) -> u64 {
        self.hash
    }
}

type FxHashMap<K, V> = HashMap<K, V, BuildHasherDefault<FxHasher>>;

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

#[derive(Clone, Copy, Debug, Default)]
struct RayDedupSlot {
    key: u64,
    out_idx: u32,
    gen: u32,
}

#[derive(Clone, Copy, Debug)]
struct HitCell {
    bounds: [f32; 6],
    // Low 26 bits: scan_seq offset from scan_epoch_base; top 6 bits: post-hit free neighbor mask.
    scan_and_mask: u32,
}

const HIT_SCAN_MASK: u32 = (1u32 << 26) - 1;
const HIT_FREE_SHIFT: u32 = 26;
const HIT_SCAN_REBASE_AT: u64 = 60_000_000;
const HIT_SCAN_REBASE_STEP: u64 = 30_000_000;

impl HitCell {
    #[inline(always)]
    fn new(bounds: [f32; 6], scan_off: u32) -> Self {
        Self {
            bounds,
            scan_and_mask: scan_off & HIT_SCAN_MASK,
        }
    }

    #[inline(always)]
    fn scan_off(self) -> u32 {
        self.scan_and_mask & HIT_SCAN_MASK
    }

    #[inline(always)]
    fn free_mask(self) -> u8 {
        (self.scan_and_mask >> HIT_FREE_SHIFT) as u8
    }

    #[inline(always)]
    fn set_free_mask(&mut self, mask: u8) {
        self.scan_and_mask = (self.scan_and_mask & HIT_SCAN_MASK) | ((mask as u32) << HIT_FREE_SHIFT);
    }

    #[inline(always)]
    fn set_hit(&mut self, scan_off: u32) {
        self.scan_and_mask = scan_off & HIT_SCAN_MASK;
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
            let mul = (((1u128 << (64 + sh)) + (d as u128) - 1) / (d as u128)) as u64;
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

// Compact inflation refcount buffer: u8 halves memory (3.2 MB vs 6.4 MB for 200x200x80)
// whenever the kernel area/height is <= 255; u16 handles arbitrarily large kernels safely.
enum CountStorage {
    U8(Vec<u8>),
    U16(Vec<u16>),
}

impl CountStorage {
    fn new(len: usize, max_possible: usize) -> Self {
        if max_possible <= (u8::MAX as usize) {
            Self::U8(vec![0; len])
        } else {
            Self::U16(vec![0; len])
        }
    }

    #[inline]
    fn fill_zero(&mut self) {
        match self {
            Self::U8(v) => v.fill(0),
            Self::U16(v) => v.fill(0),
        }
    }

    #[inline(always)]
    fn fill_range_zero(&mut self, start: usize, len: usize) {
        match self {
            Self::U8(v) => v[start..start + len].fill(0),
            Self::U16(v) => v[start..start + len].fill(0),
        }
    }

    #[cfg(test)]
    #[inline(always)]
    fn get(&self, idx: usize) -> u16 {
        match self {
            Self::U8(v) => v[idx] as u16,
            Self::U16(v) => v[idx],
        }
    }
}

pub struct LocalObstacleMap {
    cfg: LocalMapConfig,
    inv_res: f64,
    sx: usize,
    sy: usize,
    sz: usize,
    plane_xy: usize,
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
    z_inflated_count: usize,
    inflated_count: usize,
    known_free_count: usize,
    inflate_xy_cells: i32,
    dz_min: i32,
    dz_max: i32,
    roll_threshold_cells: i32,
    spans: Vec<InflationSpan>,

    // Physical-indexed ring storage: phys = (pz * sy + py) * sx + px
    log_odds: Vec<i8>,
    occupied_bits: Vec<u64>,
    known_free_bits: Vec<u64>,
    // Bit p is 1 iff log_odds[p] == L_MIN (guarantees !occupied && known_free).
    saturated_free_bits: Vec<u64>,
    // Separable Z-then-XY inflation: z_inflated_* tracks per-column vertical
    // support count/mask; inflated_* tracks 2D XY disks of Z-inflated cells.
    z_inflated_counts: CountStorage,
    z_inflated_bits: Vec<u64>,
    inflated_counts: CountStorage,
    inflated_bits: Vec<u64>,
    // Per-occupied-cell actual LiDAR hit AABB [min_x, min_y, min_z, max_x, max_y, max_z],
    // last-hit scan sequence, and 6-neighbor post-hit free mask (28 bytes total).
    hit_bounds: FxHashMap<u32, HitCell>,

    // Reusable per-scan scratch (zero allocations after first scan)
    // ray_seen_mask (physical-indexed, power-of-2 len for bounds-check-free masked writes)
    // deduplicates hits during ingest, then collects all cleared ray voxels in Phase 1.
    ray_seen_words: usize,
    ray_seen_mask: Vec<u64>,
    ray_z_dirty: Vec<u64>,
    hit_cells: Vec<u32>,
    ray_targets: Vec<RayTarget>,
    far_targets: Vec<RayTarget>,
    dedup_slots: Vec<RayDedupSlot>,
    dedup_gen: u32,
    dedup_ray_targets: Vec<RayTarget>,
    dedup_ray_dists: Vec<f32>,
    // Deferred per-Z-slice inflation transition scratch (keeps XY disk ops L2-hot).
    z_dirty_slices: Vec<Vec<(u32, u32)>>,
    z_emit_scratch: Vec<(u32, u32, i8)>,

    // Reusable scratch for overlay_negative_obstacles (lazy-sized, zero alloc per frame).
    neg_floor_z: Vec<i16>,
    neg_horiz_z: Vec<i16>,
    neg_dilated_z: Vec<i16>,
    neg_raw: Vec<u8>,
    neg_confirmed: Vec<u8>,
    neg_inflated_2d: Vec<u64>,
    neg_list: Vec<(usize, usize)>,
    neg_shadow: Vec<(usize, usize)>,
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

trait InflateCount: Copy {
    fn is_zero(self) -> bool;
    fn is_one(self) -> bool;
    fn sat_inc(self) -> Self;
    fn sat_dec(self) -> Self;
}

impl InflateCount for u8 {
    #[inline(always)]
    fn is_zero(self) -> bool {
        self == 0
    }
    #[inline(always)]
    fn is_one(self) -> bool {
        self == 1
    }
    #[inline(always)]
    fn sat_inc(self) -> Self {
        self.saturating_add(1)
    }
    #[inline(always)]
    fn sat_dec(self) -> Self {
        self.saturating_sub(1)
    }
}

impl InflateCount for u16 {
    #[inline(always)]
    fn is_zero(self) -> bool {
        self == 0
    }
    #[inline(always)]
    fn is_one(self) -> bool {
        self == 1
    }
    #[inline(always)]
    fn sat_inc(self) -> Self {
        self.saturating_add(1)
    }
    #[inline(always)]
    fn sat_dec(self) -> Self {
        self.saturating_sub(1)
    }
}

#[inline(always)]
fn add_count_run<T: InflateCount>(
    counts: &mut [T],
    bits: &mut [u64],
    start: usize,
    len: usize,
    inf_count: &mut usize,
) {
    let mut pos = start;
    let end = start + len;
    while pos < end {
        let wi = pos >> 6;
        let chunk_end = end.min((wi + 1) << 6);
        let chunk_len = chunk_end - pos;
        let range_mask = if chunk_len == 64 {
            u64::MAX
        } else {
            ((1u64 << chunk_len) - 1) << (pos & 63)
        };
        if (bits[wi] & range_mask) == range_mask {
            for c in &mut counts[pos..chunk_end] {
                *c = c.sat_inc();
            }
        } else {
            let mut mask = 0u64;
            let mut bit = 1u64 << (pos & 63);
            for c in &mut counts[pos..chunk_end] {
                let prev = *c;
                if prev.is_zero() {
                    mask |= bit;
                }
                *c = prev.sat_inc();
                bit <<= 1;
            }
            if mask != 0 {
                bits[wi] |= mask;
                *inf_count += mask.count_ones() as usize;
            }
        }
        pos = chunk_end;
    }
}

#[inline(always)]
fn sub_count_run<T: InflateCount>(
    counts: &mut [T],
    bits: &mut [u64],
    start: usize,
    len: usize,
    inf_count: &mut usize,
) {
    let mut pos = start;
    let end = start + len;
    while pos < end {
        let wi = pos >> 6;
        let chunk_end = end.min((wi + 1) << 6);
        let mut mask = 0u64;
        let mut bit = 1u64 << (pos & 63);
        for c in &mut counts[pos..chunk_end] {
            let prev = *c;
            if prev.is_one() {
                mask |= bit;
            }
            *c = prev.sat_dec();
            bit <<= 1;
        }
        if mask != 0 {
            bits[wi] &= !mask;
            *inf_count -= mask.count_ones() as usize;
        }
        pos = chunk_end;
    }
}

#[allow(clippy::too_many_arguments)]
#[inline(always)]
fn apply_xy_disk_typed<T: InflateCount, const ADD: bool>(
    spans: &[InflationSpan],
    sx: usize,
    sy: usize,
    plane: usize,
    rx: usize,
    ry: usize,
    counts: &mut [T],
    bits: &mut [u64],
    inf_count: &mut usize,
    lx: usize,
    ly: usize,
    pz: usize,
    clip_x: (i32, i32),
    clip_y: (i32, i32),
) {
    let lxi = lx as i32;
    let lyi = ly as i32;
    let z_base = pz * plane;
    for span in spans {
        let ny = lyi + span.dy;
        if ny < clip_y.0 || ny > clip_y.1 {
            continue;
        }
        let x0 = (lxi + span.x_min).max(clip_x.0);
        let x1 = (lxi + span.x_max).min(clip_x.1);
        if x0 > x1 {
            continue;
        }
        let py = wrap_add(ry, ny as usize, sy);
        let base = z_base + py * sx;
        let px_start = wrap_add(rx, x0 as usize, sx);
        let run = (x1 - x0 + 1) as usize;
        let first = run.min(sx - px_start);
        let second = run - first;

        if ADD {
            add_count_run(counts, bits, base + px_start, first, inf_count);
            if second > 0 {
                add_count_run(counts, bits, base, second, inf_count);
            }
        } else {
            sub_count_run(counts, bits, base + px_start, first, inf_count);
            if second > 0 {
                sub_count_run(counts, bits, base, second, inf_count);
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
#[inline(always)]
fn apply_xy_disk<const ADD: bool>(
    spans: &[InflationSpan],
    sx: usize,
    sy: usize,
    plane: usize,
    rx: usize,
    ry: usize,
    counts: &mut CountStorage,
    bits: &mut [u64],
    inf_count: &mut usize,
    lx: usize,
    ly: usize,
    pz: usize,
    clip_x: (i32, i32),
    clip_y: (i32, i32),
) {
    match counts {
        CountStorage::U8(c) => apply_xy_disk_typed::<u8, ADD>(
            spans, sx, sy, plane, rx, ry, c, bits, inf_count, lx, ly, pz, clip_x, clip_y,
        ),
        CountStorage::U16(c) => apply_xy_disk_typed::<u16, ADD>(
            spans, sx, sy, plane, rx, ry, c, bits, inf_count, lx, ly, pz, clip_x, clip_y,
        ),
    }
}

#[inline(always)]
fn flush_hit_bounds(hit_bounds: &mut FxHashMap<u32, HitCell>, phys: u32, pb: [f32; 6], scan_off: u32) {
    hit_bounds
        .entry(phys)
        .and_modify(|cell| {
            cell.set_hit(scan_off);
            let b = &mut cell.bounds;
            for i in 0..3 {
                if pb[i] < b[i] { b[i] = pb[i]; }
                if pb[i + 3] > b[i + 3] { b[i + 3] = pb[i + 3]; }
            }
        })
        .or_insert_with(|| HitCell::new(pb, scan_off));
}

#[inline(always)]
fn shrd64(lo: u64, hi: u64, sh: u32) -> u64 {
    let wide = (lo as u128) | ((hi as u128) << 64);
    (wide >> sh) as u64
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
    for i in 0..row_bytes {
        out_row[i] = bytes[i];
    }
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

// Branchless 1.58 fixed-point 3D DDA: replaces unpredictable `t_max_x < t_max_y`
// branches and f64 arithmetic with 1-cycle integer min/cmov steps while preserving
// exact 4*f64::EPSILON diagonal-tie semantics.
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

    let q_ok = (rem_x == 0 || ((x1 - x0).signum() == step_x && t_max_x >= 0.0 && t_max_x <= 2.0 && (rem_x == 1 || t_delta_x <= 2.0)))
        && (rem_y == 0 || ((y1 - y0).signum() == step_y && t_max_y >= 0.0 && t_max_y <= 2.0 && (rem_y == 1 || t_delta_y <= 2.0)))
        && (rem_z == 0 || ((z1 - z0).signum() == step_z && t_max_z >= 0.0 && t_max_z <= 2.0 && (rem_z == 1 || t_delta_z <= 2.0)));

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

        // One branchless step per voxel: every axis within EPS_Q of the earliest crossing
        // advances, wraps exactly once (t == wrap), and stops after its rem steps.
        while p != p_end {
            mask[(p >> 6) & wi_mask] |= 1u64 << (p & 63);
            let thresh = tx.min(ty).min(tz) + EPS_Q;
            let (hx, hy, hz) = (tx <= thresh, ty <= thresh, tz <= thresh);
            let ddx = if tx == tx_wrap { wrap_dp_x } else { dp_x };
            let ddy = if ty == ty_wrap { wrap_dp_y } else { dp_y };
            let ddz = if tz == tz_wrap { wrap_dp_z } else { dp_z };
            p = p.wrapping_add_signed(
                (if hx { ddx } else { 0 }) + (if hy { ddy } else { 0 }) + (if hz { ddz } else { 0 }),
            );
            let (nx, ny, nz) = (tx + tdx, ty + tdy, tz + tdz);
            tx = if !hx { tx } else if nx == tx_stop { INF_Q } else { nx };
            ty = if !hy { ty } else if ny == ty_stop { INF_Q } else { ny };
            tz = if !hz { tz } else if nz == tz_stop { INF_Q } else { nz };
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
// (10 cm at 5 cm grid) using a generation-cleared scratch table (zero per-frame alloc).
#[allow(clippy::too_many_arguments)]
fn dedup_rays_by_coarse_bucket(
    ox: f64,
    oy: f64,
    oz: f64,
    src: &[RayTarget],
    slots: &mut Vec<RayDedupSlot>,
    gen: &mut u32,
    out: &mut Vec<RayTarget>,
    out_dists: &mut Vec<f32>,
) {
    out.clear();
    out_dists.clear();
    if src.is_empty() {
        return;
    }
    let needed = src.len().saturating_mul(2).next_power_of_two().max(4096);
    if slots.len() < needed {
        slots.resize(needed, RayDedupSlot::default());
    }
    *gen = gen.wrapping_add(1);
    if *gen == 0 {
        slots.fill(RayDedupSlot::default());
        *gen = 1;
    }
    let mask = slots.len() - 1;
    let cur_gen = *gen;
    for &t in src {
        let bx = (t.lx as u32 >> 1) as u64;
        let by = (t.ly as u32 >> 1) as u64;
        let bz = (t.lz as u32 >> 1) as u64;
        let key = (bz << 42) | (by << 21) | bx;
        let dx = t.ex - ox;
        let dy = t.ey - oy;
        let dz = t.ez - oz;
        let dist_sq = (dx * dx + dy * dy + dz * dz) as f32;
        let mut idx =
            (((key ^ (key >> 27)).wrapping_mul(0x9e37_79b9_7f4a_7c15) >> 32) as usize) & mask;
        loop {
            let s = &mut slots[idx];
            if s.gen != cur_gen {
                let out_idx = out.len() as u32;
                *s = RayDedupSlot {
                    key,
                    out_idx,
                    gen: cur_gen,
                };
                out.push(t);
                out_dists.push(dist_sq);
                break;
            }
            if s.key == key {
                let oi = s.out_idx as usize;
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
fn trace_rays_batch(
    mask: &mut [u64],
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
    targets: &[RayTarget],
    stop_before_end: bool,
) {
    assert!(mask.len().is_power_of_two());
    let mut min_lz = z0;
    let mut max_lz = z0;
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
    if !targets.is_empty() {
        for lz in (min_lz as usize)..=(max_lz as usize) {
            set_bit(z_dirty, wrap_add(rz, lz, sz));
        }
    }
}

// Trace Pass-2 `dilated_z` radially outward from `robot_xy` to `(target_x, target_y)`.
// Returns `Some(support_z)` when measured floor heights step down continuously
// (walkable descending stairs / steep ramps up to ~38 deg) without a shear drop (>0.26 m)
// or excessive unmeasured gap (>0.42 m); returns `None` for real cliffs/pits.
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
    target_x: f64,
    target_y: f64,
    target_dist: f64,
) -> Option<f64> {
    if target_dist <= 1e-6 {
        return Some(ground_z);
    }
    const MAX_STEP_DROP_M: f64 = 0.26; // allows 0.24 m riser with 5 cm voxel quantization; rejects >=0.30 m cliffs
    const MAX_STEP_GAP_M: f64 = 0.42;
    const MAX_DESCENT_SLOPE: f64 = 0.82; // ~39.3 deg envelope
    const ROBOT_SUPPORT_R_M: f64 = 0.30;

    let ux = (target_x - robot_xy[0]) / target_dist;
    let uy = (target_y - robot_xy[1]) / target_dist;
    let target_step = (target_dist / res).ceil().max(1.0) as usize;
    let extra_steps = (MAX_STEP_GAP_M / res).ceil() as usize;

    let mut last_s = 0.0_f64;
    let mut last_z = ground_z;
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
        if last_z - z_s > MAX_STEP_DROP_M {
            return None;
        }
        if !descending {
            if z_s < ground_z - 0.06 {
                descending = true;
                lip_s = last_s;
                lip_z = last_z;
            } else {
                lip_s = s;
                lip_z = z_s.min(ground_z + 0.18);
            }
        }
        if descending {
            let total_drop = lip_z - z_s;
            let total_run = (s - lip_s).max(0.0);
            if total_drop > MAX_STEP_DROP_M + MAX_DESCENT_SLOPE * total_run {
                return None;
            }
            if z_s >= ground_z - 0.04 {
                descending = false;
                lip_s = s;
                lip_z = z_s.min(ground_z + 0.18);
            }
        }
        last_s = s;
        last_z = z_s;
        if step >= target_step {
            return Some(z_s);
        }
    }
    None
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
        let words = (total_cells + 63) / 64;
        let bitmap_bytes = (total_cells + 7) / 8;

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

        let disk_area: usize = spans.iter().map(|s| (s.x_max - s.x_min + 1) as usize).sum();

        let dz_min = ((cfg.inflate_z_min_m / res) + 1e-9).floor() as i32;
        let dz_max = ((cfg.inflate_z_max_m / res) - 1e-9).ceil() as i32;
        let z_kernel_len = (dz_max - dz_min + 1).max(0) as usize;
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
            z_inflated_count: 0,
            inflated_count: 0,
            known_free_count: 0,
            inflate_xy_cells: r_cells,
            dz_min,
            dz_max,
            roll_threshold_cells,
            spans,
            log_odds: vec![0; total_cells],
            // +2 trailing sentinel words allow branchless 4-word row loads across every row.
            occupied_bits: vec![0; words + 2],
            known_free_bits: vec![0; words + 2],
            saturated_free_bits: vec![0; words + 2],
            z_inflated_counts: CountStorage::new(total_cells, z_kernel_len),
            z_inflated_bits: vec![0; words + 2],
            inflated_counts: CountStorage::new(total_cells, disk_area),
            inflated_bits: vec![0; words + 2],
            hit_bounds: FxHashMap::with_capacity_and_hasher(4096, Default::default()),
            ray_seen_words: words,
            ray_seen_mask: vec![0; words.next_power_of_two()],
            ray_z_dirty: vec![0; (sz + 63) / 64],
            hit_cells: Vec::with_capacity(4096),
            ray_targets: Vec::with_capacity(4096),
            far_targets: Vec::with_capacity(512),
            dedup_slots: Vec::new(),
            dedup_gen: 0,
            dedup_ray_targets: Vec::new(),
            dedup_ray_dists: Vec::new(),
            z_dirty_slices: (0..sz).map(|_| Vec::new()).collect(),
            z_emit_scratch: Vec::new(),
            neg_floor_z: Vec::new(),
            neg_horiz_z: Vec::new(),
            neg_dilated_z: Vec::new(),
            neg_raw: Vec::new(),
            neg_confirmed: Vec::new(),
            neg_inflated_2d: Vec::new(),
            neg_list: Vec::new(),
            neg_shadow: Vec::new(),
        })
    }

    pub fn clear(&mut self) {
        self.log_odds.fill(0);
        self.occupied_bits.fill(0);
        self.known_free_bits.fill(0);
        self.saturated_free_bits.fill(0);
        self.z_inflated_counts.fill_zero();
        self.z_inflated_bits.fill(0);
        self.inflated_counts.fill_zero();
        self.inflated_bits.fill(0);
        self.hit_bounds.clear();
        self.origin_cell = [0, 0, 0];
        self.ring = [0, 0, 0];
        self.initialized = false;
        self.scan_seq = 0;
        self.scan_epoch_base = 0;
        self.occupied_count = 0;
        self.z_inflated_count = 0;
        self.inflated_count = 0;
        self.known_free_count = 0;
    }

    pub fn clear_occupied_box(&mut self, min_xyz: [f64; 3], max_xyz: [f64; 3]) -> usize {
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
            let z_base = wrap_add(self.ring[2], lz, self.sz) * self.plane_xy;
            for ly in y0 as usize..=y1 as usize {
                let row = z_base + wrap_add(self.ring[1], ly, self.sy) * self.sx;
                for lx in x0 as usize..=x1 as usize {
                    let p = row + wrap_add(self.ring[0], lx, self.sx);
                    let was_occ = test_bit(&self.occupied_bits, p);
                    if !was_occ && self.log_odds[p] <= 0 {
                        continue;
                    }
                    if was_occ {
                        clear_bit(&mut self.occupied_bits, p);
                        self.occupied_count -= 1;
                        self.hit_bounds.remove(&(p as u32));
                        self.queue_z_inflation(lx, ly, lz, -1);
                        self.log_odds[p] = 0;
                        cleared += 1;
                    } else if self.log_odds[p] > 0 {
                        self.log_odds[p] = 0;
                    }
                }
            }
        }
        if cleared > 0 {
            self.flush_deferred_inflation();
            self.generation = self.generation.wrapping_add(1);
        }
        cleared
    }

    pub fn hit_bounds_count(&self) -> usize {
        self.hit_bounds.len()
    }

    pub fn for_each_hit_bounds<F: FnMut([f32; 6])>(&self, mut f: F) {
        for (&phys, cell) in &self.hit_bounds {
            if test_bit(&self.occupied_bits, phys as usize) {
                f(cell.bounds);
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

    // Deferred Z-count update: adjusts z_inflated_counts immediately and queues any
    // 0 <-> 1 transition candidate into z_dirty_slices[pz] so flush_deferred_inflation
    // cancels opposing transitions and sweeps each Z-slice L2-hot.
    #[inline(always)]
    fn queue_z_inflation(&mut self, lx: usize, ly: usize, lz: usize, delta: i32) {
        let z0 = (lz as i32 + self.dz_min).max(0);
        let z1 = (lz as i32 + self.dz_max).min(self.sz as i32 - 1);
        if z0 > z1 {
            return;
        }
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let rz = self.ring[2];
        let plane = self.plane_xy;
        let px = wrap_add(self.ring[0], lx, sx);
        let py = wrap_add(self.ring[1], ly, sy);
        let xy_off = py * sx + px;
        let lxu = lx as u32;
        let lyu = ly as u32;

        #[inline(always)]
        fn step_z<T: InflateCount>(
            zc: &mut [T],
            dirty: &mut [Vec<(u32, u32)>],
            z0: i32,
            z1: i32,
            rz: usize,
            sz: usize,
            plane: usize,
            xy_off: usize,
            lxu: u32,
            lyu: u32,
            add: bool,
        ) {
            if add {
                for nz in z0..=z1 {
                    let pz = wrap_add(rz, nz as usize, sz);
                    let p_z = pz * plane + xy_off;
                    let prev = zc[p_z];
                    zc[p_z] = prev.sat_inc();
                    if prev.is_zero() {
                        dirty[pz].push((lxu, lyu));
                    }
                }
            } else {
                for nz in z0..=z1 {
                    let pz = wrap_add(rz, nz as usize, sz);
                    let p_z = pz * plane + xy_off;
                    let prev = zc[p_z];
                    if prev.is_one() {
                        zc[p_z] = prev.sat_dec();
                        dirty[pz].push((lxu, lyu));
                    } else if !prev.is_zero() {
                        zc[p_z] = prev.sat_dec();
                    }
                }
            }
        }

        match &mut self.z_inflated_counts {
            CountStorage::U8(zc) => step_z(
                zc,
                &mut self.z_dirty_slices,
                z0,
                z1,
                rz,
                sz,
                plane,
                xy_off,
                lxu,
                lyu,
                delta > 0,
            ),
            CountStorage::U16(zc) => step_z(
                zc,
                &mut self.z_dirty_slices,
                z0,
                z1,
                rz,
                sz,
                plane,
                xy_off,
                lxu,
                lyu,
                delta > 0,
            ),
        }
    }

    fn flush_deferred_inflation(&mut self) {
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let plane = self.plane_xy;
        let clip_x = (0, sx as i32 - 1);
        let clip_y = (0, sy as i32 - 1);

        for pz in 0..sz {
            if self.z_dirty_slices[pz].is_empty() {
                continue;
            }
            let z_base = pz * plane;
            self.z_emit_scratch.clear();
            for &(lxu, lyu) in &self.z_dirty_slices[pz] {
                let lx = lxu as usize;
                let ly = lyu as usize;
                let px = wrap_add(rx, lx, sx);
                let py = wrap_add(ry, ly, sy);
                let p_z = z_base + py * sx + px;
                let now_on = match &self.z_inflated_counts {
                    CountStorage::U8(zc) => zc[p_z] > 0,
                    CountStorage::U16(zc) => zc[p_z] > 0,
                };
                let was_on = test_bit(&self.z_inflated_bits, p_z);
                if now_on == was_on {
                    continue;
                }
                if now_on {
                    set_bit(&mut self.z_inflated_bits, p_z);
                    self.z_inflated_count += 1;
                    self.z_emit_scratch.push((lxu, lyu, 1));
                } else {
                    clear_bit(&mut self.z_inflated_bits, p_z);
                    self.z_inflated_count -= 1;
                    self.z_emit_scratch.push((lxu, lyu, -1));
                }
            }
            self.z_dirty_slices[pz].clear();

            if self.z_emit_scratch.is_empty() {
                continue;
            }

            let spans = &self.spans;
            let bits = &mut self.inflated_bits;
            let inf_count = &mut self.inflated_count;
            match &mut self.inflated_counts {
                CountStorage::U8(counts) => {
                    for &(lxu, lyu, delta) in &self.z_emit_scratch {
                        let lx = lxu as usize;
                        let ly = lyu as usize;
                        if delta > 0 {
                            apply_xy_disk_typed::<u8, true>(
                                spans, sx, sy, plane, rx, ry, counts, bits, inf_count, lx, ly,
                                pz, clip_x, clip_y,
                            );
                        } else {
                            apply_xy_disk_typed::<u8, false>(
                                spans, sx, sy, plane, rx, ry, counts, bits, inf_count, lx, ly,
                                pz, clip_x, clip_y,
                            );
                        }
                    }
                }
                CountStorage::U16(counts) => {
                    for &(lxu, lyu, delta) in &self.z_emit_scratch {
                        let lx = lxu as usize;
                        let ly = lyu as usize;
                        if delta > 0 {
                            apply_xy_disk_typed::<u16, true>(
                                spans, sx, sy, plane, rx, ry, counts, bits, inf_count, lx, ly,
                                pz, clip_x, clip_y,
                            );
                        } else {
                            apply_xy_disk_typed::<u16, false>(
                                spans, sx, sy, plane, rx, ry, counts, bits, inf_count, lx, ly,
                                pz, clip_x, clip_y,
                            );
                        }
                    }
                }
            }
        }
    }

    #[inline(always)]
    fn phys_to_coords(&self, p: usize) -> (usize, usize, usize) {
        let (pz, rem) = self.div_plane.div_rem(p);
        let (py, px) = self.div_sx.div_rem(rem);
        (px, py, pz)
    }

    #[inline(always)]
    fn phys_to_logical(&self, p: usize) -> (usize, usize, usize) {
        let (px, py, pz) = self.phys_to_coords(p);
        (
            unwrap_sub(px, self.ring[0], self.sx),
            unwrap_sub(py, self.ring[1], self.sy),
            unwrap_sub(pz, self.ring[2], self.sz),
        )
    }

    // A measured endpoint blocks immediately even when prior free-space log-odds
    // dominate; only a subsequent ray passing through the cell resolves it.
    #[inline(always)]
    fn apply_hit_phys_deferred(&mut self, p: usize, lx: usize, ly: usize, lz: usize) {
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
            self.queue_z_inflation(lx, ly, lz, 1);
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
        if test_bit(&self.occupied_bits, p) {
            clear_bit(&mut self.occupied_bits, p);
            self.occupied_count -= 1;
            self.hit_bounds.remove(&(p as u32));
            let (lx, ly, lz) = self.phys_to_logical(p);
            self.queue_z_inflation(lx, ly, lz, -1);
        }
        if !test_bit(&self.known_free_bits, p) {
            set_bit(&mut self.known_free_bits, p);
            self.known_free_count += 1;
        }
    }

    #[inline(always)]
    fn evict_row_range(
        &mut self,
        row_base: usize,
        run_start: usize,
        run_len: usize,
        py: usize,
        pz: usize,
    ) {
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
            if self.occupied_count > 0 {
                let mut w = self.occupied_bits[first_wi] & mask;
                if w != 0 {
                    had_any = true;
                    self.occupied_bits[first_wi] &= !w;
                    let rx = self.ring[0];
                    let sx = self.sx;
                    let ly = unwrap_sub(py, self.ring[1], self.sy);
                    let lz = unwrap_sub(pz, self.ring[2], self.sz);
                    while w != 0 {
                        let p = (first_wi << 6) + w.trailing_zeros() as usize;
                        w &= w - 1;
                        self.occupied_count -= 1;
                        self.hit_bounds.remove(&(p as u32));
                        let lx = unwrap_sub(p - row_base, rx, sx);
                        self.queue_z_inflation(lx, ly, lz, -1);
                    }
                }
            }
            if self.known_free_count > 0 {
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
        if self.occupied_count > 0 {
            let rx = self.ring[0];
            let sx = self.sx;
            let ly = unwrap_sub(py, self.ring[1], self.sy);
            let lz = unwrap_sub(pz, self.ring[2], self.sz);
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
                    while w != 0 {
                        let p = (wi << 6) + w.trailing_zeros() as usize;
                        w &= w - 1;
                        self.occupied_count -= 1;
                        self.hit_bounds.remove(&(p as u32));
                        let lx = unwrap_sub(p - row_base, rx, sx);
                        self.queue_z_inflation(lx, ly, lz, -1);
                    }
                }
                if wi == last_wi {
                    break;
                }
                wi += 1;
            }
        }
        if self.known_free_count > 0 {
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

    #[inline(always)]
    fn clear_inflated_range(&mut self, start: usize, len: usize) {
        let removed = clear_bit_range(&mut self.inflated_bits, start, len);
        if removed > 0 {
            self.inflated_count -= removed;
            self.inflated_counts.fill_range_zero(start, len);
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

        // Roll axis-by-axis so boundary re-inflation stays exact and simple.
        if dx != 0 {
            self.roll_axis_x(dx);
        }
        if dy != 0 {
            self.roll_axis_y(dy);
        }
        if dz != 0 {
            self.roll_axis_z(dz);
        }
    }

    fn roll_axis_x(&mut self, dx: i32) {
        let count = dx.unsigned_abs() as usize;
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        let ry = self.ring[1];
        let evict_start = if dx > 0 { 0 } else { sx - count };
        let px_start = wrap_add(self.ring[0], evict_start, sx);
        let first = count.min(sx - px_start);
        let second = count - first;

        // Traverse in physical order so bitset/log_odds streams stay hardware-prefetched.
        for pz in 0..sz {
            let z_base = pz * plane;
            for py in 0..sy {
                let row = z_base + py * sx;
                self.evict_row_range(row, row + px_start, first, py, pz);
                if second > 0 {
                    self.evict_row_range(row, row, second, py, pz);
                }
            }
        }
        self.flush_deferred_inflation();
        self.origin_cell[0] += dx;
        let rx = ((self.ring[0] as isize + dx as isize).rem_euclid(sx as isize)) as usize;
        self.ring[0] = rx;

        // Newly entered slab occupies the exact same physical X slots as the evicted slab.
        // Its z_inflated_* entries are already 0 because every column in the slab was evicted.
        if self.inflated_count > 0 {
            for pz in 0..sz {
                let z_base = pz * plane;
                for py in 0..sy {
                    let row = z_base + py * sx;
                    self.clear_inflated_range(row + px_start, first);
                    if second > 0 {
                        self.clear_inflated_range(row, second);
                    }
                }
            }
        }

        // Project 2D XY disks from surviving Z-inflated border cells into the newly entered X slab.
        let r = self.inflate_xy_cells as usize;
        if r == 0 || self.z_inflated_count == 0 {
            return;
        }
        let (new_start, new_end) = if dx > 0 { (sx - count, sx) } else { (0, count) };
        let (b_start, b_end) = if dx > 0 {
            (new_start.saturating_sub(r), new_start)
        } else {
            (new_end, (new_end + r).min(sx))
        };
        let b_len = b_end - b_start;
        if b_len == 0 {
            return;
        }
        let b_px_start = wrap_add(rx, b_start, sx);
        let b_first = b_len.min(sx - b_px_start);
        let b_second = b_len - b_first;
        let clip_x = (new_start as i32, new_end as i32 - 1);
        let clip_y = (0, sy as i32 - 1);

        let spans = &self.spans;
        let z_bits = &self.z_inflated_bits;
        let counts = &mut self.inflated_counts;
        let bits = &mut self.inflated_bits;
        let inf_count = &mut self.inflated_count;
        for pz in 0..sz {
            let z_base = pz * plane;
            for py in 0..sy {
                let row = z_base + py * sx;
                for_each_set_bit(z_bits, row + b_px_start, b_first, |p| {
                    let lx = unwrap_sub(p - row, rx, sx);
                    let ly = unwrap_sub(py, ry, sy);
                    apply_xy_disk::<true>(
                        spans, sx, sy, plane, rx, ry, counts, bits, inf_count, lx, ly, pz, clip_x,
                        clip_y,
                    );
                });
                if b_second > 0 {
                    for_each_set_bit(z_bits, row, b_second, |p| {
                        let lx = unwrap_sub(p - row, rx, sx);
                        let ly = unwrap_sub(py, ry, sy);
                        apply_xy_disk::<true>(
                            spans, sx, sy, plane, rx, ry, counts, bits, inf_count, lx, ly, pz,
                            clip_x, clip_y,
                        );
                    });
                }
            }
        }
    }

    fn roll_axis_y(&mut self, dy: i32) {
        let count = dy.unsigned_abs() as usize;
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        let rx = self.ring[0];
        let ry_old = self.ring[1];
        let (evict_start, evict_end) = if dy > 0 { (0, count) } else { (sy - count, sy) };

        for pz in 0..sz {
            let z_base = pz * plane;
            for ly in evict_start..evict_end {
                let py = wrap_add(ry_old, ly, sy);
                let row = z_base + py * sx;
                self.evict_row_range(row, row, sx, py, pz);
            }
        }
        self.flush_deferred_inflation();
        self.origin_cell[1] += dy;
        let ry = ((ry_old as isize + dy as isize).rem_euclid(sy as isize)) as usize;
        self.ring[1] = ry;

        let (new_start, new_end) = if dy > 0 { (sy - count, sy) } else { (0, count) };
        let py_start = wrap_add(ry, new_start, sy);
        let y_first = count.min(sy - py_start);
        let y_second = count - y_first;
        if self.inflated_count > 0 {
            for pz in 0..sz {
                let z_base = pz * plane;
                self.clear_inflated_range(z_base + py_start * sx, y_first * sx);
                if y_second > 0 {
                    self.clear_inflated_range(z_base, y_second * sx);
                }
            }
        }

        let r = self.inflate_xy_cells as usize;
        if r == 0 || self.z_inflated_count == 0 {
            return;
        }
        let (b_start, b_end) = if dy > 0 {
            (new_start.saturating_sub(r), new_start)
        } else {
            (new_end, (new_end + r).min(sy))
        };
        let clip_x = (0, sx as i32 - 1);
        let clip_y = (new_start as i32, new_end as i32 - 1);

        let spans = &self.spans;
        let z_bits = &self.z_inflated_bits;
        let counts = &mut self.inflated_counts;
        let bits = &mut self.inflated_bits;
        let inf_count = &mut self.inflated_count;
        for pz in 0..sz {
            let z_base = pz * plane;
            for ly in b_start..b_end {
                let row = z_base + wrap_add(ry, ly, sy) * sx;
                for_each_set_bit(z_bits, row, sx, |p| {
                    let lx = unwrap_sub(p - row, rx, sx);
                    apply_xy_disk::<true>(
                        spans, sx, sy, plane, rx, ry, counts, bits, inf_count, lx, ly, pz, clip_x,
                        clip_y,
                    );
                });
            }
        }
    }

    fn roll_axis_z(&mut self, dz: i32) {
        let count = dz.unsigned_abs() as usize;
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz_old = self.ring[2];
        let (evict_start, evict_end) = if dz > 0 { (0, count) } else { (sz - count, sz) };

        for lz in evict_start..evict_end {
            let slice_start = wrap_add(rz_old, lz, sz) * plane;
            if self.occupied_count > 0 {
                let end = slice_start + plane;
                let first_wi = slice_start >> 6;
                let last_wi = (end - 1) >> 6;
                let start_mask = u64::MAX << (slice_start & 63);
                let end_off = end & 63;
                let end_mask = if end_off == 0 {
                    u64::MAX
                } else {
                    (1u64 << end_off) - 1
                };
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
                        self.occupied_bits[wi] &= !w;
                        while w != 0 {
                            let p = (wi << 6) + w.trailing_zeros() as usize;
                            w &= w - 1;
                            self.occupied_count -= 1;
                            self.hit_bounds.remove(&(p as u32));
                            let off = p - slice_start;
                            let py = off / sx;
                            let px = off - py * sx;
                            let lx = unwrap_sub(px, rx, sx);
                            let ly = unwrap_sub(py, ry, sy);
                            self.queue_z_inflation(lx, ly, lz, -1);
                        }
                    }
                    if wi == last_wi {
                        break;
                    }
                    wi += 1;
                }
            }
            if self.known_free_count > 0 {
                let removed = clear_bit_range(&mut self.known_free_bits, slice_start, plane);
                if removed > 0 {
                    self.known_free_count -= removed;
                    clear_bit_range(&mut self.saturated_free_bits, slice_start, plane);
                }
            }
            self.log_odds[slice_start..slice_start + plane].fill(0);
        }
        self.flush_deferred_inflation();
        self.origin_cell[2] += dz;
        let rz = ((rz_old as isize + dz as isize).rem_euclid(sz as isize)) as usize;
        self.ring[2] = rz;

        // Unlike X/Y rolls, surviving occupied cells can leave stale z_inflated_*
        // entries inside evicted Z slices, so clear both z_inflated_* and inflated_*.
        let (new_start, new_end) = if dz > 0 { (sz - count, sz) } else { (0, count) };
        for lz in new_start..new_end {
            let slice_start = wrap_add(rz, lz, sz) * plane;
            let z_rem = clear_bit_range(&mut self.z_inflated_bits, slice_start, plane);
            if z_rem > 0 {
                self.z_inflated_count -= z_rem;
                self.z_inflated_counts.fill_range_zero(slice_start, plane);
            }
            self.clear_inflated_range(slice_start, plane);
        }

        if self.occupied_count == 0 {
            return;
        }
        // Any surviving occupied cell whose vertical kernel [lz + dz_min, lz + dz_max]
        // overlaps [new_start, new_end - 1] must inflate into the newly entered Z slab.
        let (b_start, b_end) = if dz > 0 {
            let lo = (new_start as i32 - self.dz_max).clamp(0, new_start as i32) as usize;
            let hi = (new_end as i32 - 1 - self.dz_min + 1).clamp(0, new_start as i32) as usize;
            (lo, hi)
        } else {
            let lo = (new_start as i32 - self.dz_max).clamp(new_end as i32, sz as i32) as usize;
            let hi = (new_end as i32 - 1 - self.dz_min + 1).clamp(new_end as i32, sz as i32) as usize;
            (lo, hi)
        };
        if b_start >= b_end {
            return;
        }
        let clip_x = (0, sx as i32 - 1);
        let clip_y = (0, sy as i32 - 1);
        let dz_min = self.dz_min;
        let dz_max = self.dz_max;

        let occ_bits = &self.occupied_bits;
        let spans = &self.spans;
        let z_counts = &mut self.z_inflated_counts;
        let z_bits = &mut self.z_inflated_bits;
        let z_inf_count = &mut self.z_inflated_count;
        let counts = &mut self.inflated_counts;
        let bits = &mut self.inflated_bits;
        let inf_count = &mut self.inflated_count;
        for lz in b_start..b_end {
            let z0 = (lz as i32 + dz_min).max(new_start as i32);
            let z1 = (lz as i32 + dz_max).min(new_end as i32 - 1);
            if z0 > z1 {
                continue;
            }
            let slice_start = wrap_add(rz, lz, sz) * plane;
            for_each_set_bit(occ_bits, slice_start, plane, |p| {
                let off = p - slice_start;
                let py = off / sx;
                let px = off - py * sx;
                let lx = unwrap_sub(px, rx, sx);
                let ly = unwrap_sub(py, ry, sy);
                for nz in z0..=z1 {
                    let pz_nz = wrap_add(rz, nz as usize, sz);
                    let p_z = pz_nz * plane + off;
                    let became_on = match &mut *z_counts {
                        CountStorage::U8(zc) => {
                            let prev = zc[p_z];
                            zc[p_z] = prev.saturating_add(1);
                            prev == 0
                        }
                        CountStorage::U16(zc) => {
                            let prev = zc[p_z];
                            zc[p_z] = prev.saturating_add(1);
                            prev == 0
                        }
                    };
                    if became_on {
                        set_bit(z_bits, p_z);
                        *z_inf_count += 1;
                        apply_xy_disk::<true>(
                            spans, sx, sy, plane, rx, ry, counts, bits, inf_count, lx, ly, pz_nz,
                            clip_x, clip_y,
                        );
                    }
                }
            });
        }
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
            for cell in self.hit_bounds.values_mut() {
                let off = cell.scan_off().saturating_sub(HIT_SCAN_REBASE_STEP as u32);
                let mask = cell.free_mask();
                cell.scan_and_mask = off | ((mask as u32) << HIT_FREE_SHIFT);
            }
            self.scan_epoch_base += HIT_SCAN_REBASE_STEP;
        }
        let next_scan_off = (next_scan - self.scan_epoch_base) as u32;
        let mut prev_phys: u32 = u32::MAX;
        let mut prev_b: [f32; 6] = [0.0; 6];
        let mut prev_far_p: u32 = u32::MAX;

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
            if !(dist_sq >= min_r_sq) {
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
                    let lx = lx_i as usize;
                    let ly = ly_i as usize;
                    let lz = lz_i as usize;
                    let ppx = wrap_add(rx, lx, sx);
                    let ppy = wrap_add(ry, ly, sy);
                    let ppz = wrap_add(rz, lz, sz);
                    let phys = ppz * plane + ppy * sx + ppx;
                    let phys_u32 = phys as u32;
                    if phys_u32 == prev_phys {
                        if fx < prev_b[0] { prev_b[0] = fx; }
                        if fy < prev_b[1] { prev_b[1] = fy; }
                        if fz < prev_b[2] { prev_b[2] = fz; }
                        if fx > prev_b[3] { prev_b[3] = fx; }
                        if fy > prev_b[4] { prev_b[4] = fy; }
                        if fz > prev_b[5] { prev_b[5] = fz; }
                        continue;
                    }
                    if prev_phys != u32::MAX {
                        flush_hit_bounds(&mut self.hit_bounds, prev_phys, prev_b, next_scan_off);
                    }
                    prev_phys = phys_u32;
                    prev_b = [fx, fy, fz, fx, fy, fz];

                    let wi = phys >> 6;
                    let bit = 1u64 << (phys & 63);
                    if (self.ray_seen_mask[wi] & bit) == 0 {
                        self.ray_seen_mask[wi] |= bit;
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
                    let clx = cell_floor(cx, res) - orig_x;
                    let cly = cell_floor(cy, res) - orig_y;
                    let clz = cell_floor(cz, res) - orig_z;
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
                let mut lx_i = cell_floor(ex, res) - orig_x;
                let mut ly_i = cell_floor(ey, res) - orig_y;
                let mut lz_i = cell_floor(ez, res) - orig_z;
                let in_box = (lx_i as u32) < (sx_i as u32)
                    && (ly_i as u32) < (sy_i as u32)
                    && (lz_i as u32) < (sz_i as u32);
                let ok = if in_box {
                    true
                } else if let Some((cx, cy, cz)) = clip_ray(ex - ox, ey - oy, ez - oz) {
                    ex = cx;
                    ey = cy;
                    ez = cz;
                    lx_i = cell_floor(ex, res) - orig_x;
                    ly_i = cell_floor(ey, res) - orig_y;
                    lz_i = cell_floor(ez, res) - orig_z;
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
        if prev_phys != u32::MAX {
            flush_hit_bounds(&mut self.hit_bounds, prev_phys, prev_b, next_scan_off);
        }

        if self.far_targets.len() > 1 {
            self.far_targets.sort_unstable_by_key(|t| t.p);
            self.far_targets.dedup_by_key(|t| t.p);
        }

        // Phase 1: L2-hot bitset ray marking with branchless Q58 + span-accelerated 3D DDA.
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
                let dedup_rays = self.ray_targets.len() + self.far_targets.len() > 1500;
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
                trace_rays_batch(
                    self.ray_seen_mask.as_mut_slice(),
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
                    true,
                );
                let far_targets: &[RayTarget] = if dedup_rays && self.far_targets.len() > 1 {
                    dedup_rays_by_coarse_bucket(
                        ox,
                        oy,
                        oz,
                        &self.far_targets,
                        &mut self.dedup_slots,
                        &mut self.dedup_gen,
                        &mut self.dedup_ray_targets,
                        &mut self.dedup_ray_dists,
                    );
                    &self.dedup_ray_targets
                } else {
                    &self.far_targets
                };
                trace_rays_batch(
                    self.ray_seen_mask.as_mut_slice(),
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
                    far_targets,
                    false,
                );
                true
            } else {
                false
            };

        // Exclude this scan's hit endpoints before Phase 2 so hit cells never receive a miss.
        for &p in &self.hit_cells {
            clear_bit(&mut self.ray_seen_mask, p as usize);
        }

        // Phase 2: dirty-Z-slice sweep with word-level ANDN skipping already-saturated-free
        // cells, updating log_odds/occupancy only for unsaturated cells, then stamping
        // post-hit free neighbor bits on unhit occupied cells before zeroing dirty slices.
        if traced_rays {
            let n_words = self.ray_seen_words;
            let total_cells = self.log_odds.len();
            let mut prev_end_wi = 0usize;
            for pz in 0..sz {
                if !test_bit(&self.ray_z_dirty, pz) {
                    continue;
                }
                let wi0 = ((pz * plane) >> 6).max(prev_end_wi);
                let wi1 = (((pz + 1) * plane + 63) >> 6).min(n_words);
                prev_end_wi = wi1;
                for wi in wi0..wi1 {
                    let w_seen = self.ray_seen_mask[wi];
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
                        }
                        let mut sat_set = 0u64;
                        if w == u64::MAX && base + 64 <= total_cells {
                            let lo = &mut self.log_odds[base..base + 64];
                            let mut k = 0usize;
                            while k < 64 {
                                let mut byte = 0u8;
                                for j in 0..8 {
                                    let next = lo[k + j].saturating_add(L_MISS).max(L_MIN);
                                    lo[k + j] = next;
                                    byte |= u8::from(next == L_MIN) << j;
                                }
                                sat_set |= (byte as u64) << k;
                                k += 8;
                            }
                        } else {
                            while w != 0 {
                                let tz = w.trailing_zeros() as usize;
                                w &= w - 1;
                                let p = base + tz;
                                let next = self.log_odds[p].saturating_add(L_MISS).max(L_MIN);
                                self.log_odds[p] = next;
                                if next == L_MIN {
                                    sat_set |= 1u64 << tz;
                                }
                            }
                        }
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
                        self.ray_seen_mask[wi] &= self.known_free_bits[wi];
                    }
                }
            }

            // Record post-hit orthogonal free-ray neighbors for unhit occupied cells so
            // prune_ray_adjacent_ghosts stays exact without a 6-8 MB per-voxel timestamp grid.
            let ray_mask = &self.ray_seen_mask;
            let ray_z_dirty = &self.ray_z_dirty;
            let div_plane = self.div_plane;
            let div_sx = self.div_sx;
            let z_wrap = (sz - 1) * plane;
            let y_wrap = plane - sx;
            let x_wrap = sx - 1;
            let rx_last = if rx == 0 { sx - 1 } else { rx - 1 };
            let ry_last = if ry == 0 { sy - 1 } else { ry - 1 };
            let rz_last = if rz == 0 { sz - 1 } else { rz - 1 };
            for (&phys_u32, cell) in &mut self.hit_bounds {
                let mut m = cell.free_mask();
                if cell.scan_off() == next_scan_off || m == 0b0011_1111 {
                    continue;
                }
                let p = phys_u32 as usize;
                let (pz, rem) = div_plane.div_rem(p);
                let z_cur_dirty = test_bit(ray_z_dirty, pz);
                let z_dn_dirty =
                    pz != rz && test_bit(ray_z_dirty, if pz == 0 { sz - 1 } else { pz - 1 });
                let z_up_dirty =
                    pz != rz_last && test_bit(ray_z_dirty, if pz + 1 == sz { 0 } else { pz + 1 });
                if !z_cur_dirty && !z_dn_dirty && !z_up_dirty {
                    continue;
                }
                if z_cur_dirty {
                    let (py, px) = div_sx.div_rem(rem);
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
                cell.set_free_mask(m);
            }
            let mut clear_prev = 0usize;
            for pz in 0..sz {
                if !test_bit(&self.ray_z_dirty, pz) {
                    continue;
                }
                let wi0 = ((pz * plane) >> 6).max(clear_prev);
                let wi1 = (((pz + 1) * plane + 63) >> 6).min(n_words);
                clear_prev = wi1;
                self.ray_seen_mask[wi0..wi1].fill(0);
            }
        }

        for i in 0..self.ray_targets.len() {
            let t = self.ray_targets[i];
            self.apply_hit_phys_deferred(t.p as usize, t.lx as usize, t.ly as usize, t.lz as usize);
        }
        self.flush_deferred_inflation();

        self.scan_seq = next_scan;
        self.generation += 1;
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
        self.pack_bitset(&self.inflated_bits, out);
    }

    pub fn pack_measured(&self, out: &mut [u8]) {
        self.pack_bitset(&self.occupied_bits, out);
    }

    pub fn pack_known_free(&self, out: &mut [u8]) {
        self.pack_bitset(&self.known_free_bits, out);
    }

    /// Build a `NavTerrain` spatial index directly from retained per-cell hit
    /// bounds without copying through C++ intermediate buffers.
    pub fn build_terrain(&self) -> Option<NavTerrain> {
        if self.hit_bounds.is_empty() {
            return None;
        }
        let mut samples = Vec::with_capacity(self.hit_bounds.len());
        for (&phys, cell) in &self.hit_bounds {
            if !test_bit(&self.occupied_bits, phys as usize) {
                continue;
            }
            let b = &cell.bounds;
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
        if samples.is_empty() {
            return None;
        }
        NavTerrain::from_owned_hit_bounds(samples, self.cfg.resolution_m)
    }

    /// Overlay confirmed negative-obstacle barriers (pits/cliffs) onto freshly
    /// packed `inflated_out` and `measured_out` bitmaps without mutating
    /// internal log-odds or hit bounds. Unknown/occluded flat ground is never
    /// flagged because only columns with sub-ground ray evidence and zero
    /// ground support qualify.
    pub fn overlay_negative_obstacles(
        &mut self,
        ground_z: f64,
        robot_xy: [f64; 2],
        inflated_out: &mut [u8],
        measured_out: &mut [u8],
        known_free: &[u8],
    ) -> usize {
        if known_free.len() < self.bitmap_bytes {
            return 0;
        }
        self.overlay_negative_obstacles_impl(
            ground_z,
            robot_xy,
            inflated_out,
            measured_out,
            Some(known_free),
        )
    }

    /// Zero-copy variant of `overlay_negative_obstacles` that reads
    /// `self.known_free_bits` directly inside the 3.0 m ROI (avoiding a full
    /// `pack_known_free` copy on every frame).
    pub fn overlay_negative_obstacles_live(
        &mut self,
        ground_z: f64,
        robot_xy: [f64; 2],
        inflated_out: &mut [u8],
        measured_out: &mut [u8],
    ) -> usize {
        self.overlay_negative_obstacles_impl(ground_z, robot_xy, inflated_out, measured_out, None)
    }

    fn overlay_negative_obstacles_impl(
        &mut self,
        ground_z: f64,
        robot_xy: [f64; 2],
        inflated_out: &mut [u8],
        measured_out: &mut [u8],
        known_free: Option<&[u8]>,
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

        let z_idx = |z: f64| -> i32 { fast_floor_i32((z - min_z) / res) };
        let sup_z1 = z_idx(ground_z + 0.18).clamp(0, sz as i32 - 1) as usize;
        let drop_z0 = z_idx(ground_z - 2.00).clamp(0, sz as i32 - 1) as usize;
        let drop_z1 = z_idx(ground_z - 0.30).clamp(0, sz as i32 - 1) as usize;
        let bar_z = z_idx(ground_z + 0.35);
        if drop_z0 > drop_z1 || bar_z < 0 || bar_z >= sz as i32 {
            return 0;
        }

        // Restrict scan and 3x3 floor dilation to the 3.0 m braking/local horizon
        // around robot_xy (+1 cell halo for 3x3 dilation).
        const MAX_NEG_RANGE_M: f64 = 3.0;
        const MIN_NEG_RANGE_SQ: f64 = 0.30 * 0.30;
        const MAX_NEG_RANGE_SQ: f64 = MAX_NEG_RANGE_M * MAX_NEG_RANGE_M;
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

        // Pass 1: sparse byte-skipping scan of highest measured ground-band Z per column.
        for lz in drop_z0..=sup_z1 {
            let z_val = lz as i16;
            let z_off = lz * plane;
            for ly in by0..=by1 {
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
                        floor_z[sub_row + (lx - bx0)] = z_val;
                    }
                }
            }
        }

        // Self-calibrate near-field floor observability from Pass 1: a nose-down LiDAR measures
        // a broad flat standing deck (`|z - ground_z| <= 0.08`, >= 0.50 m^2 / 200 cells, excluding
        // taller walls at `sup_z1` and thin single-step riser strips) inside `0.45..2.20 m`,
        // whereas a level 0-deg LiDAR has a wide near-field floor blind zone.
        let mut near_deck_cells = 0usize;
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
                if z_i >= deck_lo_i && z_i <= deck_hi_i {
                    let cx = min_x + ((bx0 + c) as f64 + 0.5) * res;
                    let dx = cx - robot_xy[0];
                    let d2 = dx * dx + dy_sq;
                    if (0.45 * 0.45..=2.20 * 2.20).contains(&d2) {
                        near_deck_cells += 1;
                    }
                }
            }
        }
        // 0.50 m^2 physical floor threshold (200 cells at 5 cm, 50 cells at 10 cm).
        let has_near_floor = (near_deck_cells as f64) * res * res >= 0.50;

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

        // Pass 3: sparse scan for sub-ground drop-off evidence (0 = unchecked,
        // 1 = raw drop, 2 = suppressed continuous descending stair/steep ramp).
        let raw_drop = &mut self.neg_raw[..bplane];
        raw_drop.fill(0);
        let mut raw_count = 0usize;
        let ground_drop_z = ground_z - 0.30;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let kf_bits = &self.known_free_bits;
        let px0 = wrap_add(rx, bx0, sx);
        let first_run = bw.min(sx - px0);
        let second_run = bw - first_run;

        for lz in drop_z0..=drop_z1 {
            let z_center = min_z + (lz as f64 + 0.5) * res;
            let free_ok = z_center <= ground_drop_z;
            let z_off = lz * plane;
            let pz_base = wrap_add(rz, lz, sz) * plane;
            for ly in by0..=by1 {
                let cy = min_y + (ly as f64 + 0.5) * res;
                let dy = cy - robot_xy[1];
                if dy.abs() > MAX_NEG_RANGE_M {
                    continue;
                }
                let dy_sq = dy * dy;
                let row_lin = z_off + ly * sx;
                let sub_row = (ly - by0) * bw;
                let first_bit = row_lin + bx0;
                let last_bit = row_lin + bx1;
                let first_byte = first_bit >> 3;
                let last_byte = last_bit >> 3;

                let mut eval_cell = |lx: usize, sub_xy: usize, is_free: bool, is_occ: bool| {
                    if raw_drop[sub_xy] != 0 {
                        return;
                    }
                    let cx = min_x + (lx as f64 + 0.5) * res;
                    let dx = cx - robot_xy[0];
                    let dist_sq = dx * dx + dy_sq;
                    if !(MIN_NEG_RANGE_SQ..=MAX_NEG_RANGE_SQ).contains(&dist_sq) {
                        return;
                    }
                    let dist = dist_sq.sqrt();
                    // When the sensor observes near-field deck floor (`has_near_floor`), use a
                    // flat drop threshold so 0.5 m pits are caught across the full 3 m horizon
                    // (continuous downhill stairs/ramps are cleared by `walkable_descent_support_z`).
                    // With a level-mounted LiDAR blind zone (`!has_near_floor`), retain the ~15 deg
                    // ramp cone so unmeasured intermediate downhill steps do not emit false cliffs.
                    let support_min_z = if has_near_floor {
                        ground_z - 0.25
                    } else {
                        ground_z - 0.25 - 0.28 * (dist - 0.5).max(0.0)
                    };
                    let dz_i = dilated_z[sub_xy];
                    if dz_i != i16::MIN && (min_z + (dz_i as f64 + 0.5) * res) >= support_min_z {
                        return;
                    }
                    let drop_thresh_z = if has_near_floor {
                        ground_z - 0.28
                    } else {
                        support_min_z
                    };
                    if z_center < drop_thresh_z && ((is_free && free_ok) || is_occ) {
                        if let Some(support_z) = walkable_descent_support_z(
                            dilated_z, bx0, by0, bw, bh, min_x, min_y, min_z, res, robot_xy,
                            ground_z, cx, cy, dist,
                        ) {
                            if dz_i != i16::MIN || z_center >= support_z - 0.15 {
                                raw_drop[sub_xy] = 2;
                                return;
                            }
                        }
                        raw_drop[sub_xy] = 1;
                        raw_count += 1;
                    }
                };

                if let Some(kf) = known_free {
                    for byte_i in first_byte..=last_byte {
                        let fb = kf[byte_i];
                        let ob = measured_out[byte_i];
                        let mut m = if free_ok { fb | ob } else { ob };
                        if m == 0 {
                            continue;
                        }
                        if byte_i == first_byte {
                            m &= 0xFFu8 << (first_bit & 7);
                        }
                        if byte_i == last_byte {
                            let end_off = last_bit & 7;
                            if end_off < 7 {
                                m &= (1u8 << (end_off + 1)) - 1;
                            }
                        }
                        while m != 0 {
                            let tz = m.trailing_zeros() as usize;
                            m &= m - 1;
                            let lx = (byte_i << 3) + tz - row_lin;
                            let bit = 1u8 << tz;
                            eval_cell(lx, sub_row + (lx - bx0), (fb & bit) != 0, (ob & bit) != 0);
                        }
                    }
                } else {
                    if free_ok {
                        let p_row = pz_base + wrap_add(ry, ly, sy) * sx;
                        let p_start1 = p_row + px0;
                        for_each_set_bit(kf_bits, p_start1, first_run, |p| {
                            let off = p - p_start1;
                            eval_cell(bx0 + off, sub_row + off, true, false);
                        });
                        if second_run > 0 {
                            for_each_set_bit(kf_bits, p_row, second_run, |p| {
                                let off = first_run + (p - p_row);
                                eval_cell(bx0 + off, sub_row + off, true, false);
                            });
                        }
                    }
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
                            let lx = (byte_i << 3) + tz - row_lin;
                            eval_cell(lx, sub_row + (lx - bx0), false, true);
                        }
                    }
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
        self.neg_shadow.clear();
        for &(lx, ly) in &self.neg_list {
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
                let ndist = (tx - robot_xy[0]).hypot(ty - robot_xy[1]);
                let deck_min_z = if has_near_floor {
                    ground_z - 0.25
                } else {
                    ground_z - 0.25 - 0.28 * (ndist - 0.5).max(0.0)
                };
                let dz_i = dilated_z[sub_nxy];
                if dz_i != i16::MIN
                    && ((min_z + (dz_i as f64 + 0.5) * res) >= deck_min_z
                        || walkable_descent_support_z(
                            dilated_z, bx0, by0, bw, bh, min_x, min_y, min_z, res, robot_xy,
                            ground_z, tx, ty, ndist,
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

        // Pass 6: stamp measured barrier and inflate ONCE in 2D before word-wise
        // OR into all vertical inflation slices (replaces O(N*spans*nz) bit loops).
        let bar_z_u = bar_z as usize;
        let meas_z0 = bar_z_u.saturating_sub(1);
        let meas_z1 = (bar_z_u + 1).min(sz - 1);
        let inf_z0_i = (bar_z + self.dz_min).max(0);
        let inf_z1_i = (bar_z + self.dz_max).min(sz as i32 - 1);
        let confirmed = self.neg_list.len();

        for &(lx, ly) in &self.neg_list {
            let xy = ly * sx + lx;
            for mz in meas_z0..=meas_z1 {
                let lin = mz * plane + xy;
                measured_out[lin >> 3] |= 1u8 << (lin & 7);
            }
        }
        if inf_z0_i <= inf_z1_i {
            let inf_z0 = inf_z0_i as usize;
            let inf_z1 = inf_z1_i as usize;
            let plane_words = (plane + 63) / 64;
            if self.neg_inflated_2d.len() < plane_words {
                self.neg_inflated_2d.resize(plane_words, 0);
            }
            let inf_2d = &mut self.neg_inflated_2d[..plane_words];
            inf_2d.fill(0);
            for &(lx, ly) in &self.neg_list {
                for span in &self.spans {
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

        for (&phys_u32, cell) in &self.hit_bounds {
            let m = cell.free_mask();
            let last_scan = self.scan_epoch_base + (cell.scan_off() as u64);
            if m.count_ones() < 2 || self.scan_seq.saturating_sub(last_scan) < min_age_scans {
                continue;
            }
            let p = phys_u32 as usize;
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
            // Protect real thin vertical poles / table legs / doorway jambs with strong
            // occupancy evidence and vertical support; isolated speckles and 1-hit wakes prune.
            if self.log_odds[p] >= L_OCC_EXIT + 12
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

        if to_clear.is_empty() {
            return 0;
        }
        for &(lx, ly, lz, p) in &to_clear {
            if test_bit(&self.occupied_bits, p) {
                clear_bit(&mut self.occupied_bits, p);
                self.occupied_count -= 1;
                self.hit_bounds.remove(&(p as u32));
                self.queue_z_inflation(lx, ly, lz, -1);
            }
            // Return pruned cells to unknown instead of known-free so pruning cannot cascade.
            self.log_odds[p] = 0;
        }
        self.flush_deferred_inflation();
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
        let max_r_sq = max_range_m * max_range_m;

        let mut out = Vec::new();
        for gy in gy0..=gy1 {
            let wy = (gy as f64 + 0.5) * col_res_m;
            let dy = wy - sensor_origin[1];
            if dy * dy > max_r_sq {
                continue;
            }
            let ly0 = (((gy as f64 * col_res_m) / res).floor() as i32 - self.origin_cell[1]).max(0);
            let ly1 = ((((gy + 1) as f64 * col_res_m) / res).floor() as i32
                - 1
                - self.origin_cell[1])
                .min(self.sy as i32 - 1);
            if ly0 > ly1 {
                continue;
            }
            for gx in gx0..=gx1 {
                let wx = (gx as f64 + 0.5) * col_res_m;
                let dx = wx - sensor_origin[0];
                if dx * dx + dy * dy > max_r_sq {
                    continue;
                }
                let lx0 =
                    (((gx as f64 * col_res_m) / res).floor() as i32 - self.origin_cell[0]).max(0);
                let lx1 = ((((gx + 1) as f64 * col_res_m) / res).floor() as i32
                    - 1
                    - self.origin_cell[0])
                    .min(self.sx as i32 - 1);
                if lx0 > lx1 {
                    continue;
                }

                let mut blocked = false;
                let mut free_hits = 0usize;
                'band: for lz in z_clear_lo as usize..=z_clear_hi as usize {
                    let pz = wrap_add(self.ring[2], lz, self.sz) * self.plane_xy;
                    for ly in ly0 as usize..=ly1 as usize {
                        let row = pz + wrap_add(self.ring[1], ly, self.sy) * self.sx;
                        for lx in lx0 as usize..=lx1 as usize {
                            let p = row + wrap_add(self.ring[0], lx, self.sx);
                            if test_bit(&self.occupied_bits, p) {
                                blocked = true;
                                break 'band;
                            }
                            if test_bit(&self.known_free_bits, p) {
                                free_hits += 1;
                            }
                        }
                    }
                }
                if blocked || free_hits < 12 {
                    continue;
                }

                // Only report finite live floor_z when measured floor hits exist in this column;
                // otherwise NaN tells mls_core to keep existing floor and never fabricate over pits.
                let mut floor_sum = 0.0_f64;
                let mut floor_cnt = 0usize;
                if z_floor_lo <= z_floor_hi {
                    for lz in z_floor_lo as usize..=z_floor_hi as usize {
                        let cz = ((self.origin_cell[2] + lz as i32) as f64 + 0.5) * res;
                        let pz = wrap_add(self.ring[2], lz, self.sz) * self.plane_xy;
                        for ly in ly0 as usize..=ly1 as usize {
                            let row = pz + wrap_add(self.ring[1], ly, self.sy) * self.sx;
                            for lx in lx0 as usize..=lx1 as usize {
                                let p = row + wrap_add(self.ring[0], lx, self.sx);
                                if test_bit(&self.occupied_bits, p) {
                                    floor_sum += cz;
                                    floor_cnt += 1;
                                }
                            }
                        }
                    }
                }
                let floor_z = if floor_cnt >= 2 {
                    floor_sum / (floor_cnt as f64)
                } else {
                    f64::NAN
                };
                out.push([wx, wy, floor_z, clear_min_z, clear_max_z]);
            }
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
        let max_r_sq = max_range_m * max_range_m;
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        struct LiveCol {
            obs_cnt: u32,
            obs_min_z: f64,
            obs_max_z: f64,
            surf_min_z: f64,
            surf_max_z: f64,
            walkable: bool,
        }
        let mut cols: HashMap<(i32, i32), LiveCol> = HashMap::new();
        let mut has_obs_col = false;

        // Exclude unrefreshed transient trails from global pre-blocking while keeping them in
        // LocalObstacleMap for local collision avoidance.
        const MAX_LIVE_OBS_AGE_SCANS: u64 = 30;
        for (&phys_u32, cell) in &self.hit_bounds {
            let p = phys_u32 as usize;
            if !test_bit(&self.occupied_bits, p) {
                continue;
            }
            let last_scan = self.scan_epoch_base + (cell.scan_off() as u64);
            if self.scan_seq.saturating_sub(last_scan) > MAX_LIVE_OBS_AGE_SCANS {
                continue;
            }
            let pz = p / plane;
            let rem = p - pz * plane;
            let py = rem / sx;
            let px = rem - py * sx;
            let lx = (px + sx - self.ring[0]) % sx;
            let ly = (py + sy - self.ring[1]) % sy;
            let lz = (pz + sz - self.ring[2]) % sz;
            let cx = ((self.origin_cell[0] + lx as i32) as f64 + 0.5) * res;
            let cy = ((self.origin_cell[1] + ly as i32) as f64 + 0.5) * res;
            let cz = ((self.origin_cell[2] + lz as i32) as f64 + 0.5) * res;
            if cz < surf_z_lo || cz > z_hi {
                continue;
            }
            let dx = cx - sensor_origin[0];
            let dy = cy - sensor_origin[1];
            if dx * dx + dy * dy > max_r_sq {
                continue;
            }
            let gx = (cx / col_res_m).floor() as i32;
            let gy = (cy / col_res_m).floor() as i32;
            let in_obs_band = cz >= z_lo;
            let entry = cols.entry((gx, gy)).or_insert(LiveCol {
                obs_cnt: 0,
                obs_min_z: f64::INFINITY,
                obs_max_z: f64::NEG_INFINITY,
                surf_min_z: cz,
                surf_max_z: cz,
                walkable: false,
            });
            entry.surf_min_z = entry.surf_min_z.min(cz);
            entry.surf_max_z = entry.surf_max_z.max(cz);
            if in_obs_band {
                entry.obs_cnt += 1;
                entry.obs_min_z = entry.obs_min_z.min(cz);
                entry.obs_max_z = entry.obs_max_z.max(cz);
                if entry.obs_cnt >= 2 {
                    has_obs_col = true;
                }
            }
        }
        if !has_obs_col {
            return Vec::new();
        }

        // Suppress walkable ascending stair treads / ramps connected smoothly to ground_z
        // while keeping vertical walls, overhangs, and boxes >= 0.25 m tall.
        const MAX_STAIR_STEP_M: f64 = 0.23;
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

    pub fn is_inflated_at(&self, x: f64, y: f64, z: f64) -> bool {
        self.world_to_logical(x, y, z)
            .map(|(lx, ly, lz)| test_bit(&self.inflated_bits, self.phys_index(lx, ly, lz)))
            .unwrap_or(false)
    }

    pub fn is_measured_at(&self, x: f64, y: f64, z: f64) -> bool {
        self.world_to_logical(x, y, z)
            .map(|(lx, ly, lz)| test_bit(&self.occupied_bits, self.phys_index(lx, ly, lz)))
            .unwrap_or(false)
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

    fn verify_exact_inflation_invariant(map: &LocalObstacleMap) {
        let total = map.sx * map.sy * map.sz;
        let mut expected_z = vec![0u16; total];
        let mut expected_xy = vec![0u16; total];
        let mut expected_3d = vec![0u16; total];
        let mut occ_cells = 0usize;
        for lz in 0..map.sz {
            for ly in 0..map.sy {
                for lx in 0..map.sx {
                    if !test_bit(&map.occupied_bits, map.phys_index(lx, ly, lz)) {
                        continue;
                    }
                    occ_cells += 1;
                    let z0 = (lz as i32 + map.dz_min).max(0);
                    let z1 = (lz as i32 + map.dz_max).min(map.sz as i32 - 1);
                    for nz in z0..=z1 {
                        let p_z = map.phys_index(lx, ly, nz as usize);
                        expected_z[p_z] += 1;
                    }
                    for span in &map.spans {
                        let ny = ly as i32 + span.dy;
                        if ny < 0 || ny >= map.sy as i32 {
                            continue;
                        }
                        let x0 = (lx as i32 + span.x_min).max(0);
                        let x1 = (lx as i32 + span.x_max).min(map.sx as i32 - 1);
                        for nz in z0..=z1 {
                            for nx in x0..=x1 {
                                let p = map.phys_index(nx as usize, ny as usize, nz as usize);
                                expected_3d[p] += 1;
                            }
                        }
                    }
                }
            }
        }
        assert_eq!(occ_cells, map.occupied_count);
        let mut exp_z_inf = 0usize;
        for lz in 0..map.sz {
            for ly in 0..map.sy {
                for lx in 0..map.sx {
                    let p_z = map.phys_index(lx, ly, lz);
                    assert_eq!(
                        map.z_inflated_counts.get(p_z), expected_z[p_z],
                        "z_inflated_counts mismatch at ({lx},{ly},{lz}) phys={p_z}"
                    );
                    assert_eq!(
                        test_bit(&map.z_inflated_bits, p_z),
                        expected_z[p_z] > 0,
                        "z_inflated_bits mismatch at ({lx},{ly},{lz}) phys={p_z}"
                    );
                    if expected_z[p_z] == 0 {
                        continue;
                    }
                    exp_z_inf += 1;
                    for span in &map.spans {
                        let ny = ly as i32 + span.dy;
                        if ny < 0 || ny >= map.sy as i32 {
                            continue;
                        }
                        let x0 = (lx as i32 + span.x_min).max(0);
                        let x1 = (lx as i32 + span.x_max).min(map.sx as i32 - 1);
                        for nx in x0..=x1 {
                            let p = map.phys_index(nx as usize, ny as usize, lz);
                            expected_xy[p] += 1;
                        }
                    }
                }
            }
        }
        assert_eq!(exp_z_inf, map.z_inflated_count);
        let mut exp_inf = 0usize;
        for p in 0..total {
            assert_eq!(map.inflated_counts.get(p), expected_xy[p], "xy count mismatch at phys={p}");
            let bit = test_bit(&map.inflated_bits, p);
            assert_eq!(bit, expected_xy[p] > 0, "xy bit mismatch at phys={p}");
            assert_eq!(bit, expected_3d[p] > 0, "3D equivalence bit mismatch at phys={p}");
            if bit {
                exp_inf += 1;
            }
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
                    let phys_bit = test_bit(&map.inflated_bits, map.phys_index(lx, ly, lz));
                    assert_eq!(packed_bit, phys_bit, "pack mismatch at ({lx},{ly},{lz})");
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
            resolution_m: 0.05,
            size_x: 60,
            size_y: 60,
            size_z: 40,
            max_ray_range_m: 3.0,
            min_range_m: 0.10,
            inflation_radius_m: 0.0,
            inflate_z_min_m: 0.0,
            inflate_z_max_m: 0.0,
            roll_slide_m: 0.20,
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
                resolution_m: 0.05,
                size_x: 40,
                size_y: 40,
                size_z: 20,
                max_ray_range_m: 3.0,
                min_range_m: 0.05,
                inflation_radius_m: 0.0,
                inflate_z_min_m: 0.0,
                inflate_z_max_m: 0.0,
                roll_slide_m: 1.0,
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
                resolution_m: 0.15,
                size_x: 32,
                size_y: 32,
                size_z: 16,
                max_ray_range_m: 4.0,
                min_range_m: 0.05,
                inflation_radius_m: 0.0,
                inflate_z_min_m: 0.0,
                inflate_z_max_m: 0.0,
                roll_slide_m: 2.0,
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

        // Verify u16 z_inflated_counts never overflows when Z kernel height > 255.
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
        let p_mid = tall.phys_index(mid_lx, mid_ly, 135);
        assert!(
            tall.z_inflated_counts.get(p_mid) > 255,
            "z_inflated_counts={} must exceed u8::MAX cleanly",
            tall.z_inflated_counts.get(p_mid)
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
                            test_bit(&map.inflated_bits, p),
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
        let meta = map.update([0.0, 0.0, 0.55], &cloud);
        let mut inflated = vec![0u8; meta.bitmap_bytes];
        let mut measured = vec![0u8; meta.bitmap_bytes];
        let mut known_free = vec![0u8; meta.bitmap_bytes];
        map.pack_inflated(&mut inflated);
        map.pack_measured(&mut measured);
        map.pack_known_free(&mut known_free);

        let confirmed = map.overlay_negative_obstacles(
            0.0,
            [0.0, 0.0],
            &mut inflated,
            &mut measured,
            &known_free,
        );
        assert!(confirmed > 10, "expected pit columns flagged, got {confirmed}");

        let bit_at = |buf: &[u8], wx: f64, wy: f64, wz: f64| -> bool {
            let (lx, ly, lz) = map.world_to_logical(wx, wy, wz).unwrap();
            let lin = (lz * map.sy + ly) * map.sx + lx;
            (buf[lin >> 3] & (1u8 << (lin & 7))) != 0
        };
        // Pit center at body height is blocked in both measured and inflated bitmaps.
        assert!(bit_at(&measured, 1.05, 0.0, 0.35));
        assert!(bit_at(&inflated, 1.05, 0.0, 0.35));
        // Flat observed floor has zero false negative-obstacle barrier.
        assert!(!bit_at(&measured, -0.50, 0.0, 0.35));
        // Completely unobserved area behind robot (unknown space) stays unblocked.
        assert!(!bit_at(&measured, -1.60, 1.60, 0.35));
        assert!(!bit_at(&inflated, -1.60, 1.60, 0.35));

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
        let dmeta = deck_map.update([0.0, 0.0, 0.55], &deck_cloud);
        let mut d_inf = vec![0u8; dmeta.bitmap_bytes];
        let mut d_meas = vec![0u8; dmeta.bitmap_bytes];
        let mut d_free = vec![0u8; dmeta.bitmap_bytes];
        deck_map.pack_inflated(&mut d_inf);
        deck_map.pack_measured(&mut d_meas);
        deck_map.pack_known_free(&mut d_free);
        let deck_fp = deck_map.overlay_negative_obstacles(
            0.0,
            [0.0, 0.0],
            &mut d_inf,
            &mut d_meas,
            &d_free,
        );
        assert_eq!(deck_fp, 0, "sparse floor on elevated deck must not false-block");

        // Zero-copy build_terrain matches hit_bounds count and fits the flat floor.
        let terrain = map.build_terrain().expect("terrain from local map");
        let surf = terrain
            .fit_surface(LtNavVec3 { x: 0.0, y: 0.0, z: 0.0 }, 0.15, 0.40, false)
            .expect("flat floor surface");
        assert!(surf.offset_m.abs() < 0.05);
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
        let confirmed = map.overlay_negative_obstacles(
            0.0,
            [0.5, 0.0],
            &mut inflated,
            &mut measured,
            &known_free,
        );
        assert!(confirmed > 500, "expected cliff cells, got {confirmed}");

        let t0 = std::time::Instant::now();
        for _ in 0..10 {
            map.pack_inflated(&mut inflated);
            map.pack_measured(&mut measured);
            let c = map.overlay_negative_obstacles(
                0.0,
                [0.5, 0.0],
                &mut inflated,
                &mut measured,
                &known_free,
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
            "[local_map 20k 200x200x80] update={:.1}us prune/2={:.1}us pack_inf={:.1}us pack_meas={:.1}us pack_free={:.1}us | occ={} inf={}",
            update_us / nf,
            prune_us / nf,
            pack_inf_us / nf,
            pack_meas_us / nf,
            pack_free_us / nf,
            map.occupied_count,
            map.inflated_count,
        );
    }

    // Descending 30 deg stairs must not be walled off by overlay_negative_obstacles_live,
    // while a real shear pit after ring wrap matches packed overlay bit-for-bit.
    #[test]
    fn neg_overlay_live_allows_descending_stairs_and_matches_packed_pit() {
        let cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: 120,
            size_y: 80,
            size_z: 80,
            max_ray_range_m: 4.0,
            min_range_m: 0.15,
            inflation_radius_m: 0.25,
            inflate_z_min_m: -0.35,
            inflate_z_max_m: 0.25,
            roll_slide_m: 0.0,
        };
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
        let meta = map.update([0.0, 0.0, 0.50], &stair_cloud);
        let mut inf = vec![0u8; meta.bitmap_bytes];
        let mut meas = vec![0u8; meta.bitmap_bytes];
        map.pack_inflated(&mut inf);
        map.pack_measured(&mut meas);
        let confirmed = map.overlay_negative_obstacles_live(0.0, [0.0, 0.0], &mut inf, &mut meas);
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
        let pmeta = pit_map.update([0.35, -0.25, 0.55], &pit_cloud);
        assert_ne!(pit_map.ring, [0, 0, 0], "ring should be wrapped before live overlay check");
        let mut inf_live = vec![0u8; pmeta.bitmap_bytes];
        let mut meas_live = vec![0u8; pmeta.bitmap_bytes];
        pit_map.pack_inflated(&mut inf_live);
        pit_map.pack_measured(&mut meas_live);
        let c_live =
            pit_map.overlay_negative_obstacles_live(0.0, [0.35, -0.25], &mut inf_live, &mut meas_live);

        let mut inf_pack = vec![0u8; pmeta.bitmap_bytes];
        let mut meas_pack = vec![0u8; pmeta.bitmap_bytes];
        let mut free_pack = vec![0u8; pmeta.bitmap_bytes];
        pit_map.pack_inflated(&mut inf_pack);
        pit_map.pack_measured(&mut meas_pack);
        pit_map.pack_known_free(&mut free_pack);
        let c_pack = pit_map.overlay_negative_obstacles(
            0.0,
            [0.35, -0.25],
            &mut inf_pack,
            &mut meas_pack,
            &free_pack,
        );
        assert!(c_live > 10, "real shear pit must still be detected, got {c_live}");
        assert_eq!(c_live, c_pack);
        assert_eq!(inf_live, inf_pack);
        assert_eq!(meas_live, meas_pack);
    }

    // Gentle 10 deg downhill slope with sparse LiDAR rings must not trigger false cliffs.
    #[test]
    fn neg_overlay_live_allows_gentle_downhill_slope() {
        let cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: 140,
            size_y: 80,
            size_z: 80,
            max_ray_range_m: 4.0,
            min_range_m: 0.15,
            inflation_radius_m: 0.25,
            inflate_z_min_m: -0.35,
            inflate_z_max_m: 0.25,
            roll_slide_m: 0.0,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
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
        let meta = map.update([0.0, 0.0, 0.50], &cloud);
        let mut inf = vec![0u8; meta.bitmap_bytes];
        let mut meas = vec![0u8; meta.bitmap_bytes];
        map.pack_inflated(&mut inf);
        map.pack_measured(&mut meas);
        let confirmed = map.overlay_negative_obstacles_live(0.0, [0.0, 0.0], &mut inf, &mut meas);
        assert_eq!(confirmed, 0, "10 deg downhill slope with sparse rings must not false-cliff");
    }

    // bar_z == 0 and bar_z + dz_max < 0 must not underflow usize or panic in Pass 6.
    #[test]
    fn neg_overlay_negative_inf_z_no_panic() {
        let cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: 80,
            size_y: 80,
            size_z: 24,
            max_ray_range_m: 4.0,
            min_range_m: 0.15,
            inflation_radius_m: 0.25,
            inflate_z_min_m: -1.30,
            inflate_z_max_m: -1.00,
            roll_slide_m: 0.0,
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
        let meta = map.update([0.0, 0.0, 0.0], &cloud);
        let mut inf = vec![0u8; meta.bitmap_bytes];
        let mut meas = vec![0u8; meta.bitmap_bytes];
        map.pack_inflated(&mut inf);
        map.pack_measured(&mut meas);
        // bar_z = 19, dz_max = -20 -> bar_z + dz_max = -1 < 0; must stamp measured without panic.
        let confirmed = map.overlay_negative_obstacles_live(0.0, [0.0, 0.0], &mut inf, &mut meas);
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
        let cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: 160,
            size_y: 120,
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
        let meta = map.update([0.0, 0.0, 1.05], &cloud);
        let mut inf = vec![0u8; meta.bitmap_bytes];
        let mut meas = vec![0u8; meta.bitmap_bytes];
        map.pack_inflated(&mut inf);
        map.pack_measured(&mut meas);
        let confirmed = map.overlay_negative_obstacles_live(0.55, [0.0, 0.0], &mut inf, &mut meas);
        assert!(
            confirmed > 30,
            "0.55 m pit at dist 2.1..2.75 m must be detected and shadow-backfilled, got {confirmed}"
        );
        // Physical pit lip at x=1.20 (shadow side) must be blocked at barrier height (0.55 + 0.35 = 0.90),
        // while solid deck at x=0.60 remains completely clear.
        let (lx_lip, ly_lip, lz_bar) = map.world_to_logical(1.22, 0.02, 0.90).unwrap();
        let lin_lip = (lz_bar * meta.size_y + ly_lip) * meta.size_x + lx_lip;
        assert_ne!(
            meas[lin_lip >> 3] & (1u8 << (lin_lip & 7)),
            0,
            "lip shadow at x=1.22 must be back-filled as negative obstacle"
        );
        let (lx_deck, ly_deck, _) = map.world_to_logical(0.60, 0.02, 0.90).unwrap();
        let lin_deck = (lz_bar * meta.size_y + ly_deck) * meta.size_x + lx_deck;
        assert_eq!(
            inf[lin_deck >> 3] & (1u8 << (lin_deck & 7)),
            0,
            "solid deck well before lip (x=0.60) must remain clear"
        );
    }

    // Level-LiDAR downhill staircase: intermediate steps lie inside the near-field blind zone
    // while a mid-landing 0.36 m lower is visible at dist 2.2..2.8 m -> must not emit false cliffs.
    #[test]
    fn neg_overlay_level_lidar_downhill_stairs_clear() {
        let cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: 160,
            size_y: 120,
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
        // Zero floor returns in blind zone x in [0.0, 2.1]; mid-landing visible at x in [2.15, 2.80], z=0.36.
        for ix in 43..=56 {
            for iy in -12..=12 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.36);
            }
        }
        let meta = map.update([0.0, 0.0, 1.32], &cloud);
        let mut inf = vec![0u8; meta.bitmap_bytes];
        let mut meas = vec![0u8; meta.bitmap_bytes];
        map.pack_inflated(&mut inf);
        map.pack_measured(&mut meas);
        let confirmed = map.overlay_negative_obstacles_live(0.72, [0.0, 0.0], &mut inf, &mut meas);
        assert_eq!(
            confirmed, 0,
            "gentle downhill landing behind level-LiDAR blind zone must not trigger false cliff"
        );
    }

    // Physical area calibration must keep 0.55 m pit detection active at 10 cm voxel resolution.
    #[test]
    fn neg_overlay_pit_10cm_grid() {
        let cfg = LocalMapConfig {
            resolution_m: 0.10,
            size_x: 80,
            size_y: 60,
            size_z: 40,
            max_ray_range_m: 5.0,
            min_range_m: 0.15,
            inflation_radius_m: 0.25,
            inflate_z_min_m: -0.35,
            inflate_z_max_m: 0.25,
            roll_slide_m: 0.0,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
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
        let meta = map.update([0.0, 0.0, 1.05], &cloud);
        let mut inf = vec![0u8; meta.bitmap_bytes];
        let mut meas = vec![0u8; meta.bitmap_bytes];
        map.pack_inflated(&mut inf);
        map.pack_measured(&mut meas);
        let confirmed = map.overlay_negative_obstacles_live(0.55, [0.0, 0.0], &mut inf, &mut meas);
        assert!(
            confirmed > 8,
            "0.55 m pit must still be detected at 10 cm resolution, got {confirmed}"
        );
    }
}
