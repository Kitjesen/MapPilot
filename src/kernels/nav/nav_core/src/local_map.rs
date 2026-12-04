//! In-process 3D rolling occupancy grid with shifted-Minkowski body-window inflation.
//!
//! Preserves all measured 3D occupied voxels (including ground and stairs) and
//! known-free evidence while inflating each occupied cell `z_occ` strictly into
//! `[z_occ + inflate_z_min_m, z_occ + inflate_z_max_m]`. In ground-hugging mode
//! (`[-body_height, -step_clearance]`), ground voxels never collide with a
//! ground-level query while obstacles above `step_clearance` and overhangs below
//! `body_height` are conservatively blocked.

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

use crate::body::{LtNavAabb, LtNavVec3, NavTerrain};


mod negative_obstacles;
#[cfg(test)]
mod tests;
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

#[derive(Clone, Copy, Debug)]
struct HitCell {
    bounds: [f32; 6],
    last_scan: u64,
}

pub struct LocalObstacleMap {
    cfg: LocalMapConfig,
    sx: usize,
    sy: usize,
    sz: usize,
    plane_xy: usize,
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
    // Scan sequence offset from `scan_epoch_base` of the last free-ray miss (0 = never free).
    // Stored as u16 (half the DRAM footprint of u32) and rebased every 60k scans.
    last_free_scan: Vec<u16>,
    // Separable Z-then-XY inflation: z_inflated_* tracks per-column vertical
    // support count/mask; inflated_* tracks 2D XY disks of Z-inflated cells.
    z_inflated_counts: Vec<u16>,
    z_inflated_bits: Vec<u64>,
    inflated_counts: Vec<u16>,
    inflated_bits: Vec<u64>,
    // Per-occupied-cell actual LiDAR hit AABB [min_x, min_y, min_z, max_x, max_y, max_z]
    // and last-hit scan sequence for exact body/terrain checks and transient ghost pruning.
    hit_bounds: FxHashMap<u32, HitCell>,

    // Reusable per-scan scratch (zero allocations after first scan)
    // ray_seen_mask (physical-indexed) deduplicates hits during ingest, then collects
    // all cleared ray voxels in L2-hot bitset Phase 1 before linear Phase 2 miss updates.
    ray_seen_mask: Vec<u64>,
    hit_cells: Vec<u32>,
    ray_targets: Vec<RayTarget>,
    far_targets: Vec<RayTarget>,

    // Reusable scratch for overlay_negative_obstacles (lazy-sized, zero alloc per frame).
    neg_floor_z: Vec<i16>,
    neg_horiz_z: Vec<i16>,
    neg_dilated_z: Vec<i16>,
    neg_raw: Vec<u8>,
    neg_confirmed: Vec<u8>,
    neg_inflated_2d: Vec<u64>,
    neg_list: Vec<(usize, usize)>,
    neg_shadow: Vec<(usize, usize)>,
    neg_support: Vec<u8>,
    neg_queue: Vec<u32>,
    neg_mapped_z: Vec<i16>,
    neg_mapped_dist2: Vec<f32>,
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

#[inline(always)]
fn add_count_run(
    counts: &mut [u16],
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
            if prev == 0 {
                mask |= bit;
            }
            *c = prev.saturating_add(1);
            bit <<= 1;
        }
        if mask != 0 {
            bits[wi] |= mask;
            *inf_count += mask.count_ones() as usize;
        }
        pos = chunk_end;
    }
}

#[inline(always)]
fn sub_count_run(
    counts: &mut [u16],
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
            if prev == 1 {
                mask |= bit;
            }
            *c = prev.saturating_sub(1);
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
fn apply_xy_disk<const ADD: bool>(
    spans: &[InflationSpan],
    sx: usize,
    sy: usize,
    plane: usize,
    rx: usize,
    ry: usize,
    counts: &mut [u16],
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

#[cfg(target_endian = "little")]
#[inline(always)]
fn words_as_le_bytes(words: &[u64]) -> &[u8] {
    // SAFETY: u64 has stricter alignment than u8, all bit patterns are valid u8,
    // and on little-endian platforms byte order matches to_le_bytes() bit indexing.
    unsafe { std::slice::from_raw_parts(words.as_ptr() as *const u8, words.len() * 8) }
}

#[cfg(target_endian = "little")]
#[inline(always)]
fn copy_bytes_inline(src: &[u8], dst: &mut [u8]) {
    let n = dst.len();
    debug_assert_eq!(src.len(), n);
    if n >= 8 {
        let mut i = 0usize;
        while i + 8 <= n {
            dst[i..i + 8].copy_from_slice(&src[i..i + 8]);
            i += 8;
        }
        if i < n {
            let tail = n - 8;
            dst[tail..n].copy_from_slice(&src[tail..n]);
        }
        return;
    }
    if n >= 4 {
        dst[..4].copy_from_slice(&src[..4]);
        dst[n - 4..n].copy_from_slice(&src[n - 4..n]);
        return;
    }
    dst[..n].copy_from_slice(&src[..n]);
}

#[cfg(target_endian = "little")]
#[inline(always)]
fn shift_copy_bytes(src: &[u8], dst: &mut [u8], sh: u32) {
    let n = dst.len();
    debug_assert_eq!(src.len(), n + 1);
    let inv = 8 - sh;
    if n >= 8 {
        let inv64 = 64 - sh;
        let mut i = 0usize;
        while i + 8 <= n {
            let lo = u64::from_le_bytes(src[i..i + 8].try_into().unwrap());
            let hi = src[i + 8] as u64;
            let val = (lo >> sh) | (hi << inv64);
            dst[i..i + 8].copy_from_slice(&val.to_le_bytes());
            i += 8;
        }
        if i < n {
            let tail = n - 8;
            let lo = u64::from_le_bytes(src[tail..tail + 8].try_into().unwrap());
            let hi = src[tail + 8] as u64;
            let val = (lo >> sh) | (hi << inv64);
            dst[tail..n].copy_from_slice(&val.to_le_bytes());
        }
        return;
    }
    if n >= 4 {
        let inv32 = 32 - sh;
        let lo0 = u32::from_le_bytes(src[..4].try_into().unwrap());
        let hi0 = src[4] as u32;
        dst[..4].copy_from_slice(&((lo0 >> sh) | (hi0 << inv32)).to_le_bytes());
        if n > 4 {
            let tail = n - 4;
            let lo1 = u32::from_le_bytes(src[tail..tail + 4].try_into().unwrap());
            let hi1 = src[tail + 4] as u32;
            dst[tail..n].copy_from_slice(&((lo1 >> sh) | (hi1 << inv32)).to_le_bytes());
        }
        return;
    }
    for i in 0..n {
        dst[i] = (src[i] >> sh) | (src[i + 1] << inv);
    }
}

#[cfg(not(target_endian = "little"))]
#[inline(always)]
fn read_u64_at_bit(words: &[u64], bit_pos: usize) -> u64 {
    let wi = bit_pos >> 6;
    let bo = bit_pos & 63;
    let lo = words[wi] >> bo;
    if bo == 0 || wi + 1 >= words.len() {
        lo
    } else {
        lo | (words[wi + 1] << (64 - bo))
    }
}

#[cfg(not(target_endian = "little"))]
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

#[inline(always)]
fn copy_bit_span(src: &[u64], src_bit: usize, dst: &mut [u8], dst_bit: usize, count: usize) {
    let mut s = src_bit;
    let mut d = dst_bit;
    let mut rem = count;
    while rem > 0 {
        let sw = s >> 6;
        let sb = s & 63;
        let take = (64 - sb).min(rem);
        let mask = if take == 64 {
            u64::MAX
        } else {
            (1u64 << take) - 1
        };
        let mut chunk = (src[sw] >> sb) & mask;
        if chunk != 0 {
            let byte_idx = d >> 3;
            let bit_off = d & 7;
            if bit_off == 0 && byte_idx + 8 <= dst.len() {
                let bytes = chunk.to_le_bytes();
                let nbytes = (take + 7) >> 3;
                for i in 0..nbytes {
                    dst[byte_idx + i] |= bytes[i];
                }
            } else {
                let mut db = d;
                let mut bits = take;
                while bits > 0 && chunk != 0 {
                    let bi = db >> 3;
                    let bo = db & 7;
                    let b_take = (8 - bo).min(bits);
                    let b_mask = ((1u16 << b_take) - 1) as u8;
                    let val = (chunk as u8) & b_mask;
                    if val != 0 {
                        dst[bi] |= val << bo;
                    }
                    chunk >>= b_take;
                    db += b_take;
                    bits -= b_take;
                }
            }
        }
        s += take;
        d += take;
        rem -= take;
    }
}

#[allow(clippy::too_many_arguments)]
#[inline]
fn trace_ray_mark(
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
    gx0: f64,
    gy0: f64,
    gz0: f64,
    x1: i32,
    y1: i32,
    z1: i32,
    p_end: usize,
    dgx: f64,
    dgy: f64,
    dgz: f64,
    stop_before_end: bool,
) {
    let mut rem_x = (x1 - x0).abs();
    let mut rem_y = (y1 - y0).abs();
    let mut rem_z = (z1 - z0).abs();
    let max_steps = rem_x + rem_y + rem_z;
    if max_steps == 0 {
        return;
    }

    let step_x = if dgx > 0.0 { 1 } else if dgx < 0.0 { -1 } else { 0 };
    let step_y = if dgy > 0.0 { 1 } else if dgy < 0.0 { -1 } else { 0 };
    let step_z = if dgz > 0.0 { 1 } else if dgz < 0.0 { -1 } else { 0 };

    let (t_delta_x, mut t_max_x) = if rem_x > 0 && step_x > 0 {
        (1.0 / dgx, (gx0.floor() + 1.0 - gx0) / dgx)
    } else if rem_x > 0 && step_x < 0 {
        (-1.0 / dgx, (gx0.floor() - gx0) / dgx)
    } else {
        (f64::INFINITY, f64::INFINITY)
    };
    let (t_delta_y, mut t_max_y) = if rem_y > 0 && step_y > 0 {
        (1.0 / dgy, (gy0.floor() + 1.0 - gy0) / dgy)
    } else if rem_y > 0 && step_y < 0 {
        (-1.0 / dgy, (gy0.floor() - gy0) / dgy)
    } else {
        (f64::INFINITY, f64::INFINITY)
    };
    let (t_delta_z, mut t_max_z) = if rem_z > 0 && step_z > 0 {
        (1.0 / dgz, (gz0.floor() + 1.0 - gz0) / dgz)
    } else if rem_z > 0 && step_z < 0 {
        (-1.0 / dgz, (gz0.floor() - gz0) / dgz)
    } else {
        (f64::INFINITY, f64::INFINITY)
    };

    let mut px = start_px;
    let mut py = start_py;
    let mut pz = start_pz;
    let mut p = start_p;

    // Fast path when the entire ray segment stays inside the non-wrapping physical box
    // (zero ring-wrap branches, zero logical coords, L2-hot bitset marking only).
    let no_wrap = (if step_x >= 0 {
        px + (rem_x as usize) < sx
    } else {
        px >= (rem_x as usize)
    }) && (if step_y >= 0 {
        py + (rem_y as usize) < sy
    } else {
        py >= (rem_y as usize)
    }) && (if step_z >= 0 {
        pz + (rem_z as usize) < sz
    } else {
        pz >= (rem_z as usize)
    });

    if no_wrap {
        let dp_x = step_x as isize;
        let dp_y = (step_y as isize) * (sx as isize);
        let dp_z = (step_z as isize) * (plane as isize);
        for _ in 0..max_steps {
            if p == p_end {
                break;
            }
            mask[p >> 6] |= 1u64 << (p & 63);
            let c_xy = if t_max_x < t_max_y { t_max_x } else { t_max_y };
            let crossing = if c_xy < t_max_z { c_xy } else { t_max_z };
            let scale = if crossing > 1.0 { crossing } else { 1.0 };
            let thresh = crossing + (4.0 * f64::EPSILON) * scale;
            if t_max_x <= thresh {
                p = p.wrapping_add_signed(dp_x);
                rem_x -= 1;
                t_max_x = if rem_x == 0 {
                    f64::INFINITY
                } else {
                    t_max_x + t_delta_x
                };
            }
            if t_max_y <= thresh {
                p = p.wrapping_add_signed(dp_y);
                rem_y -= 1;
                t_max_y = if rem_y == 0 {
                    f64::INFINITY
                } else {
                    t_max_y + t_delta_y
                };
            }
            if t_max_z <= thresh {
                p = p.wrapping_add_signed(dp_z);
                rem_z -= 1;
                t_max_z = if rem_z == 0 {
                    f64::INFINITY
                } else {
                    t_max_z + t_delta_z
                };
            }
        }
        if !stop_before_end {
            mask[p_end >> 6] |= 1u64 << (p_end & 63);
        }
        return;
    }

    for _ in 0..max_steps {
        if p == p_end {
            break;
        }
        mask[p >> 6] |= 1u64 << (p & 63);
        let c_xy = if t_max_x < t_max_y { t_max_x } else { t_max_y };
        let crossing = if c_xy < t_max_z { c_xy } else { t_max_z };
        let scale = if crossing > 1.0 { crossing } else { 1.0 };
        let thresh = crossing + (4.0 * f64::EPSILON) * scale;
        if t_max_x <= thresh {
            if step_x > 0 {
                if px + 1 == sx {
                    px = 0;
                    p -= sx - 1;
                } else {
                    px += 1;
                    p += 1;
                }
            } else if px == 0 {
                px = sx - 1;
                p += sx - 1;
            } else {
                px -= 1;
                p -= 1;
            }
            rem_x -= 1;
            t_max_x = if rem_x == 0 {
                f64::INFINITY
            } else {
                t_max_x + t_delta_x
            };
        }
        if t_max_y <= thresh {
            if step_y > 0 {
                if py + 1 == sy {
                    py = 0;
                    p -= plane - sx;
                } else {
                    py += 1;
                    p += sx;
                }
            } else if py == 0 {
                py = sy - 1;
                p += plane - sx;
            } else {
                py -= 1;
                p -= sx;
            }
            rem_y -= 1;
            t_max_y = if rem_y == 0 {
                f64::INFINITY
            } else {
                t_max_y + t_delta_y
            };
        }
        if t_max_z <= thresh {
            if step_z > 0 {
                if pz + 1 == sz {
                    pz = 0;
                    p -= (sz - 1) * plane;
                } else {
                    pz += 1;
                    p += plane;
                }
            } else if pz == 0 {
                pz = sz - 1;
                p += (sz - 1) * plane;
            } else {
                pz -= 1;
                p -= plane;
            }
            rem_z -= 1;
            t_max_z = if rem_z == 0 {
                f64::INFINITY
            } else {
                t_max_z + t_delta_z
            };
        }
    }
    if !stop_before_end {
        mask[p_end >> 6] |= 1u64 << (p_end & 63);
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

        let dz_min = ((cfg.inflate_z_min_m / res) + 1e-9).floor() as i32;
        let dz_max = ((cfg.inflate_z_max_m / res) - 1e-9).ceil() as i32;
        let roll_threshold_cells = if cfg.roll_slide_m <= 0.0 {
            1
        } else {
            ((cfg.roll_slide_m / res) - 1e-9).ceil().max(1.0) as i32
        };

        Some(Self {
            cfg,
            sx,
            sy,
            sz,
            plane_xy,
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
            occupied_bits: vec![0; words],
            known_free_bits: vec![0; words],
            last_free_scan: vec![0; total_cells],
            z_inflated_counts: vec![0; total_cells],
            z_inflated_bits: vec![0; words],
            inflated_counts: vec![0; total_cells],
            inflated_bits: vec![0; words],
            hit_bounds: FxHashMap::with_capacity_and_hasher(4096, Default::default()),
            ray_seen_mask: vec![0; words],
            hit_cells: Vec::with_capacity(4096),
            ray_targets: Vec::with_capacity(4096),
            far_targets: Vec::with_capacity(512),
            neg_floor_z: Vec::new(),
            neg_horiz_z: Vec::new(),
            neg_dilated_z: Vec::new(),
            neg_raw: Vec::new(),
            neg_confirmed: Vec::new(),
            neg_inflated_2d: Vec::new(),
            neg_list: Vec::new(),
            neg_shadow: Vec::new(),
            neg_support: Vec::new(),
            neg_queue: Vec::new(),
            neg_mapped_z: Vec::new(),
            neg_mapped_dist2: Vec::new(),
        })
    }

    pub fn clear(&mut self) {
        self.log_odds.fill(0);
        self.occupied_bits.fill(0);
        self.known_free_bits.fill(0);
        self.last_free_scan.fill(0);
        self.z_inflated_counts.fill(0);
        self.z_inflated_bits.fill(0);
        self.inflated_counts.fill(0);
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
        let x0 = ((min_xyz[0] / res).floor() as i32 - self.origin_cell[0]).max(0);
        let x1 = ((max_xyz[0] / res).floor() as i32 - self.origin_cell[0])
            .min(self.sx as i32 - 1);
        let y0 = ((min_xyz[1] / res).floor() as i32 - self.origin_cell[1]).max(0);
        let y1 = ((max_xyz[1] / res).floor() as i32 - self.origin_cell[1])
            .min(self.sy as i32 - 1);
        let z0 = ((min_xyz[2] / res).floor() as i32 - self.origin_cell[2]).max(0);
        let z1 = ((max_xyz[2] / res).floor() as i32 - self.origin_cell[2])
            .min(self.sz as i32 - 1);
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
                        self.update_inflation(lx, ly, lz, -1);
                        cleared += 1;
                    }
                    if self.log_odds[p] > 0 {
                        self.log_odds[p] = 0;
                    }
                }
            }
        }
        if cleared > 0 {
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
        let gx = (x / res).floor() as i32;
        let gy = (y / res).floor() as i32;
        let gz = (z / res).floor() as i32;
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

    // Separable Z-then-XY inflation: update per-column Z counts across [dz_min, dz_max],
    // applying the 2D XY disk only on 0 <-> 1 transitions of each Z slice.
    fn update_inflation(&mut self, lx: usize, ly: usize, lz: usize, delta: i32) {
        let z0 = (lz as i32 + self.dz_min).max(0);
        let z1 = (lz as i32 + self.dz_max).min(self.sz as i32 - 1);
        if z0 > z1 {
            return;
        }
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let plane = self.plane_xy;
        let px = wrap_add(rx, lx, sx);
        let py = wrap_add(ry, ly, sy);
        let xy_off = py * sx + px;
        let clip_x = (0, sx as i32 - 1);
        let clip_y = (0, sy as i32 - 1);

        if delta > 0 {
            for nz in z0..=z1 {
                let pz = wrap_add(rz, nz as usize, sz);
                let p_z = pz * plane + xy_off;
                let prev = self.z_inflated_counts[p_z];
                self.z_inflated_counts[p_z] = prev.saturating_add(1);
                if prev == 0 {
                    set_bit(&mut self.z_inflated_bits, p_z);
                    self.z_inflated_count += 1;
                    apply_xy_disk::<true>(
                        &self.spans,
                        sx,
                        sy,
                        plane,
                        rx,
                        ry,
                        &mut self.inflated_counts,
                        &mut self.inflated_bits,
                        &mut self.inflated_count,
                        lx,
                        ly,
                        pz,
                        clip_x,
                        clip_y,
                    );
                }
            }
        } else {
            for nz in z0..=z1 {
                let pz = wrap_add(rz, nz as usize, sz);
                let p_z = pz * plane + xy_off;
                let prev = self.z_inflated_counts[p_z];
                if prev == 1 {
                    self.z_inflated_counts[p_z] = 0;
                    clear_bit(&mut self.z_inflated_bits, p_z);
                    self.z_inflated_count -= 1;
                    apply_xy_disk::<false>(
                        &self.spans,
                        sx,
                        sy,
                        plane,
                        rx,
                        ry,
                        &mut self.inflated_counts,
                        &mut self.inflated_bits,
                        &mut self.inflated_count,
                        lx,
                        ly,
                        pz,
                        clip_x,
                        clip_y,
                    );
                } else if prev > 1 {
                    self.z_inflated_counts[p_z] = prev - 1;
                }
            }
        }
    }

    #[inline(always)]
    fn phys_to_logical(&self, p: usize) -> (usize, usize, usize) {
        let pz = p / self.plane_xy;
        let rem = p - pz * self.plane_xy;
        let py = rem / self.sx;
        let px = rem - py * self.sx;
        (
            unwrap_sub(px, self.ring[0], self.sx),
            unwrap_sub(py, self.ring[1], self.sy),
            unwrap_sub(pz, self.ring[2], self.sz),
        )
    }

    // A measured endpoint blocks immediately even when prior free-space log-odds
    // dominate; only a subsequent ray passing through the cell resolves it.
    #[inline(always)]
    fn apply_hit_phys(&mut self, p: usize) {
        let cur = self.log_odds[p];
        // Saturated L_MAX cells are guaranteed occupied, non-free, and last_free_scan == 0.
        if cur == L_MAX {
            return;
        }
        let next = cur.saturating_add(L_HIT).min(L_MAX);
        self.log_odds[p] = next;
        if !test_bit(&self.occupied_bits, p) {
            set_bit(&mut self.occupied_bits, p);
            self.occupied_count += 1;
            let (lx, ly, lz) = self.phys_to_logical(p);
            self.update_inflation(lx, ly, lz, 1);
        }
        if test_bit(&self.known_free_bits, p) {
            clear_bit(&mut self.known_free_bits, p);
            self.known_free_count -= 1;
        }
        self.last_free_scan[p] = 0;
    }

    #[inline(always)]
    fn apply_miss_phys(&mut self, p: usize, scan_seq: u16) {
        let next = self.log_odds[p].saturating_add(L_MISS).max(L_MIN);
        self.log_odds[p] = next;
        if next >= L_OCC_EXIT {
            return;
        }
        if test_bit(&self.occupied_bits, p) {
            clear_bit(&mut self.occupied_bits, p);
            self.occupied_count -= 1;
            self.hit_bounds.remove(&(p as u32));
            let (lx, ly, lz) = self.phys_to_logical(p);
            self.update_inflation(lx, ly, lz, -1);
        }
        if !test_bit(&self.known_free_bits, p) {
            set_bit(&mut self.known_free_bits, p);
            self.known_free_count += 1;
        }
        self.last_free_scan[p] = scan_seq;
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
            if self.occupied_count > 0 {
                let mut w = self.occupied_bits[first_wi] & mask;
                if w != 0 {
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
                        self.update_inflation(lx, ly, lz, -1);
                    }
                }
            }
            if self.known_free_count > 0 {
                let kf = self.known_free_bits[first_wi] & mask;
                if kf != 0 {
                    self.known_free_count -= kf.count_ones() as usize;
                    self.known_free_bits[first_wi] &= !mask;
                }
            }
            self.log_odds[run_start..end].fill(0);
            self.last_free_scan[run_start..end].fill(0);
            return;
        }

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
                    self.occupied_bits[wi] &= !w;
                    while w != 0 {
                        let p = (wi << 6) + w.trailing_zeros() as usize;
                        w &= w - 1;
                        self.occupied_count -= 1;
                        self.hit_bounds.remove(&(p as u32));
                        let lx = unwrap_sub(p - row_base, rx, sx);
                        self.update_inflation(lx, ly, lz, -1);
                    }
                }
                if wi == last_wi {
                    break;
                }
                wi += 1;
            }
        }
        if self.known_free_count > 0 {
            self.known_free_count -= clear_bit_range(&mut self.known_free_bits, run_start, run_len);
        }
        self.log_odds[run_start..end].fill(0);
        self.last_free_scan[run_start..end].fill(0);
    }

    #[inline(always)]
    fn clear_inflated_range(&mut self, start: usize, len: usize) {
        let removed = clear_bit_range(&mut self.inflated_bits, start, len);
        if removed > 0 {
            self.inflated_count -= removed;
            self.inflated_counts[start..start + len].fill(0);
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
                            self.update_inflation(lx, ly, lz, -1);
                        }
                    }
                    if wi == last_wi {
                        break;
                    }
                    wi += 1;
                }
            }
            if self.known_free_count > 0 {
                self.known_free_count -=
                    clear_bit_range(&mut self.known_free_bits, slice_start, plane);
            }
            self.log_odds[slice_start..slice_start + plane].fill(0);
            self.last_free_scan[slice_start..slice_start + plane].fill(0);
        }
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
                self.z_inflated_counts[slice_start..slice_start + plane].fill(0);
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
                    let prev = z_counts[p_z];
                    z_counts[p_z] = prev.saturating_add(1);
                    if prev == 0 {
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
            (sensor_origin[0] / res).floor() as i32 - (self.sx as i32) / 2,
            (sensor_origin[1] / res).floor() as i32 - (self.sy as i32) / 2,
            (sensor_origin[2] / res).floor() as i32 - (self.sz as i32) / 2,
        ];
        self.roll_to_origin(target_origin);

        self.hit_cells.clear();
        self.ray_targets.clear();
        self.far_targets.clear();

        let min_r_sq = self.cfg.min_range_m * self.cfg.min_range_m;
        let max_r = self.cfg.max_ray_range_m;
        let max_r_sq = max_r * max_r;
        let ox = sensor_origin[0];
        let oy = sensor_origin[1];
        let oz = sensor_origin[2];

        let next_scan = self.scan_seq + 1;
        if next_scan - self.scan_epoch_base >= 60_000 {
            for s in &mut self.last_free_scan {
                *s = s.saturating_sub(30_000);
            }
            self.scan_epoch_base += 30_000;
        }
        let scan_seq16 = (next_scan - self.scan_epoch_base) as u16;
        for chunk in points_xyzh.chunks_exact(4) {
            let px = chunk[0] as f64;
            let py = chunk[1] as f64;
            let pz = chunk[2] as f64;
            if !px.is_finite() || !py.is_finite() || !pz.is_finite() {
                continue;
            }
            let dx = px - ox;
            let dy = py - oy;
            let dz = pz - oz;
            let dist_sq = dx * dx + dy * dy + dz * dz;
            if dist_sq < min_r_sq || dist_sq <= 1e-12 {
                continue;
            }
            if dist_sq <= max_r_sq {
                if let Some((lx, ly, lz)) = self.world_to_logical(px, py, pz) {
                    let phys = self.phys_index(lx, ly, lz);
                    let phys_u32 = phys as u32;
                    let fx = chunk[0];
                    let fy = chunk[1];
                    let fz = chunk[2];
                    self.hit_bounds
                        .entry(phys_u32)
                        .and_modify(|cell| {
                            cell.last_scan = next_scan;
                            let b = &mut cell.bounds;
                            if fx < b[0] {
                                b[0] = fx;
                            }
                            if fy < b[1] {
                                b[1] = fy;
                            }
                            if fz < b[2] {
                                b[2] = fz;
                            }
                            if fx > b[3] {
                                b[3] = fx;
                            }
                            if fy > b[4] {
                                b[4] = fy;
                            }
                            if fz > b[5] {
                                b[5] = fz;
                            }
                        })
                        .or_insert(HitCell {
                            bounds: [fx, fy, fz, fx, fy, fz],
                            last_scan: next_scan,
                        });
                    if !test_bit(&self.ray_seen_mask, phys) {
                        set_bit(&mut self.ray_seen_mask, phys);
                        self.hit_cells.push(phys_u32);
                        self.ray_targets.push(RayTarget {
                            p: phys_u32,
                            ex: px,
                            ey: py,
                            ez: pz,
                            lx: lx as i32,
                            ly: ly as i32,
                            lz: lz as i32,
                        });
                    }
                } else if let Some((cx, cy, cz)) = self.clip_ray_to_window(ox, oy, oz, px, py, pz) {
                    if let Some((lx, ly, lz)) = self.world_to_logical(cx, cy, cz) {
                        let phys = self.phys_index(lx, ly, lz) as u32;
                        self.far_targets.push(RayTarget {
                            p: phys,
                            ex: cx,
                            ey: cy,
                            ez: cz,
                            lx: lx as i32,
                            ly: ly as i32,
                            lz: lz as i32,
                        });
                    }
                }
            } else {
                let scale = max_r / dist_sq.sqrt();
                let mut ex = ox + dx * scale;
                let mut ey = oy + dy * scale;
                let mut ez = oz + dz * scale;
                let logical = match self.world_to_logical(ex, ey, ez) {
                    Some(pos) => Some(pos),
                    None => {
                        if let Some((cx, cy, cz)) = self.clip_ray_to_window(ox, oy, oz, ex, ey, ez)
                        {
                            ex = cx;
                            ey = cy;
                            ez = cz;
                            self.world_to_logical(ex, ey, ez)
                        } else {
                            None
                        }
                    }
                };
                if let Some((lx, ly, lz)) = logical {
                    let phys = self.phys_index(lx, ly, lz) as u32;
                    self.far_targets.push(RayTarget {
                        p: phys,
                        ex,
                        ey,
                        ez,
                        lx: lx as i32,
                        ly: ly as i32,
                        lz: lz as i32,
                    });
                }
            }
        }

        if self.far_targets.len() > 1 {
            self.far_targets.sort_unstable_by_key(|t| t.p);
            self.far_targets.dedup_by_key(|t| t.p);
        }

        // Phase 1: L2-hot 500 KB bitset ray marking (zero log_odds / last_free_scan random misses).
        let traced_rays =
            if let Some((start_lx, start_ly, start_lz)) = self.world_to_logical(ox, oy, oz) {
                let inv_res = 1.0 / res;
                let gx0 = ox * inv_res;
                let gy0 = oy * inv_res;
                let gz0 = oz * inv_res;
                let sx = self.sx;
                let sy = self.sy;
                let sz = self.sz;
                let plane = self.plane_xy;
                let start_px = wrap_add(self.ring[0], start_lx, sx);
                let start_py = wrap_add(self.ring[1], start_ly, sy);
                let start_pz = wrap_add(self.ring[2], start_lz, sz);
                let start_p = (start_pz * sy + start_py) * sx + start_px;
                let x0 = start_lx as i32;
                let y0 = start_ly as i32;
                let z0 = start_lz as i32;
                let mask = self.ray_seen_mask.as_mut_slice();
                for target in &self.ray_targets {
                    trace_ray_mark(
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
                        gx0,
                        gy0,
                        gz0,
                        target.lx,
                        target.ly,
                        target.lz,
                        target.p as usize,
                        (target.ex - ox) * inv_res,
                        (target.ey - oy) * inv_res,
                        (target.ez - oz) * inv_res,
                        true,
                    );
                }
                for target in &self.far_targets {
                    trace_ray_mark(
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
                        gx0,
                        gy0,
                        gz0,
                        target.lx,
                        target.ly,
                        target.lz,
                        target.p as usize,
                        (target.ex - ox) * inv_res,
                        (target.ey - oy) * inv_res,
                        (target.ez - oz) * inv_res,
                        false,
                    );
                }
                true
            } else {
                false
            };

        // Exclude this scan's hit endpoints before Phase 2 so hit cells never receive a miss.
        for &p in &self.hit_cells {
            clear_bit(&mut self.ray_seen_mask, p as usize);
        }

        // Phase 2: strictly ascending linear sweep over marked free voxels (hardware-prefetched
        // sequential memory access on log_odds & last_free_scan; clears ray_seen_mask in-place).
        if traced_rays {
            let n_words = self.ray_seen_mask.len();
            let total_cells = self.log_odds.len();
            for wi in 0..n_words {
                let mut w = self.ray_seen_mask[wi];
                if w == 0 {
                    continue;
                }
                self.ray_seen_mask[wi] = 0;
                let base = wi << 6;
                if w == u64::MAX
                    && base + 64 <= total_cells
                    && self.log_odds[base..base + 64].iter().all(|&lo| lo == L_MIN)
                {
                    self.last_free_scan[base..base + 64].fill(scan_seq16);
                    continue;
                }
                while w != 0 {
                    let tz = w.trailing_zeros() as usize;
                    w &= w - 1;
                    let p = base + tz;
                    if self.log_odds[p] == L_MIN {
                        self.last_free_scan[p] = scan_seq16;
                    } else {
                        self.apply_miss_phys(p, scan_seq16);
                    }
                }
            }
        }

        for i in 0..self.hit_cells.len() {
            let p = self.hit_cells[i] as usize;
            self.apply_hit_phys(p);
        }

        self.scan_seq = next_scan;
        self.generation += 1;
        self.meta()
    }

    fn clip_ray_to_window(
        &self,
        ox: f64,
        oy: f64,
        oz: f64,
        ex: f64,
        ey: f64,
        ez: f64,
    ) -> Option<(f64, f64, f64)> {
        let res = self.cfg.resolution_m;
        let min_b = [
            self.origin_cell[0] as f64 * res,
            self.origin_cell[1] as f64 * res,
            self.origin_cell[2] as f64 * res,
        ];
        let max_b = [
            (self.origin_cell[0] + self.sx as i32) as f64 * res,
            (self.origin_cell[1] + self.sy as i32) as f64 * res,
            (self.origin_cell[2] + self.sz as i32) as f64 * res,
        ];
        let orig = [ox, oy, oz];
        let dir = [ex - ox, ey - oy, ez - oz];
        let mut exit_t = f64::MAX;
        for a in 0..3 {
            if dir[a].abs() > 1e-12 {
                let t1 = (max_b[a] - orig[a]) / dir[a];
                let t2 = (min_b[a] - orig[a]) / dir[a];
                if t1 > 0.0 && t1 < exit_t {
                    exit_t = t1;
                }
                if t2 > 0.0 && t2 < exit_t {
                    exit_t = t2;
                }
            }
        }
        if !exit_t.is_finite() || exit_t >= f64::MAX * 0.5 || exit_t <= 1e-3 {
            return None;
        }
        let t = (exit_t - 1e-3).clamp(0.0, 1.0);
        Some((ox + dir[0] * t, oy + dir[1] * t, oz + dir[2] * t))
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

        #[cfg(target_endian = "little")]
        if sx & 7 == 0 {
            let src = words_as_le_bytes(bits);
            let row_bytes = sx >> 3;
            let plane_bytes = plane >> 3;
            if rx == 0 {
                if ry == 0 {
                    let first_bytes = (sz - rz) * plane_bytes;
                    let start = rz * plane_bytes;
                    out[..first_bytes].copy_from_slice(&src[start..start + first_bytes]);
                    if rz > 0 {
                        out[first_bytes..].copy_from_slice(&src[..start]);
                    }
                } else {
                    let first_y_bytes = (sy - ry) * row_bytes;
                    let second_y_bytes = ry * row_bytes;
                    for lz in 0..sz {
                        let p_plane = wrap_add(rz, lz, sz) * plane_bytes;
                        let l_plane = lz * plane_bytes;
                        out[l_plane..l_plane + first_y_bytes].copy_from_slice(
                            &src[p_plane + second_y_bytes..p_plane + plane_bytes],
                        );
                        out[l_plane + first_y_bytes..l_plane + plane_bytes]
                            .copy_from_slice(&src[p_plane..p_plane + second_y_bytes]);
                    }
                }
                return;
            }
            if rx & 7 == 0 {
                let rx_bytes = rx >> 3;
                let first_bytes = row_bytes - rx_bytes;
                let y_split = sy - ry;
                for lz in 0..sz {
                    let p_plane = wrap_add(rz, lz, sz) * plane_bytes;
                    let l_plane = lz * plane_bytes;
                    for ly in 0..y_split {
                        let p_row = p_plane + (ry + ly) * row_bytes;
                        let l_row = l_plane + ly * row_bytes;
                        copy_bytes_inline(
                            &src[p_row + rx_bytes..p_row + row_bytes],
                            &mut out[l_row..l_row + first_bytes],
                        );
                        copy_bytes_inline(
                            &src[p_row..p_row + rx_bytes],
                            &mut out[l_row + first_bytes..l_row + row_bytes],
                        );
                    }
                    for py in 0..ry {
                        let p_row = p_plane + py * row_bytes;
                        let l_row = l_plane + (y_split + py) * row_bytes;
                        copy_bytes_inline(
                            &src[p_row + rx_bytes..p_row + row_bytes],
                            &mut out[l_row..l_row + first_bytes],
                        );
                        copy_bytes_inline(
                            &src[p_row..p_row + rx_bytes],
                            &mut out[l_row + first_bytes..l_row + row_bytes],
                        );
                    }
                }
                return;
            }

            // Byte-aligned rows with unaligned ring[0]: split into zero-modulo shifted segments.
            let rx_bytes = rx >> 3;
            let sh = (rx & 7) as u32;
            let inv = 8 - sh;
            let split = row_bytes - rx_bytes - 1;
            let y_split = sy - ry;
            for lz in 0..sz {
                let p_plane = wrap_add(rz, lz, sz) * plane_bytes;
                let l_plane = lz * plane_bytes;
                for ly in 0..y_split {
                    let p_row = p_plane + (ry + ly) * row_bytes;
                    let l_row = l_plane + ly * row_bytes;
                    let s = &src[p_row..p_row + row_bytes];
                    let d = &mut out[l_row..l_row + row_bytes];
                    if split > 0 {
                        shift_copy_bytes(&s[rx_bytes..row_bytes], &mut d[..split], sh);
                    }
                    d[split] = (s[row_bytes - 1] >> sh) | (s[0] << inv);
                    if rx_bytes > 0 {
                        shift_copy_bytes(&s[..rx_bytes + 1], &mut d[split + 1..row_bytes], sh);
                    }
                }
                for py in 0..ry {
                    let p_row = p_plane + py * row_bytes;
                    let l_row = l_plane + (y_split + py) * row_bytes;
                    let s = &src[p_row..p_row + row_bytes];
                    let d = &mut out[l_row..l_row + row_bytes];
                    if split > 0 {
                        shift_copy_bytes(&s[rx_bytes..row_bytes], &mut d[..split], sh);
                    }
                    d[split] = (s[row_bytes - 1] >> sh) | (s[0] << inv);
                    if rx_bytes > 0 {
                        shift_copy_bytes(&s[..rx_bytes + 1], &mut d[split + 1..row_bytes], sh);
                    }
                }
            }
            return;
        }

        #[cfg(not(target_endian = "little"))]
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
                for lz in 0..sz {
                    let p_plane_byte = wrap_add(rz, lz, sz) * plane_bytes;
                    let l_plane_byte = lz * plane_bytes;
                    for ly in 0..sy {
                        let p_row_byte = p_plane_byte + wrap_add(ry, ly, sy) * row_bytes;
                        let l_row_byte = l_plane_byte + ly * row_bytes;
                        copy_bytes_from_u64(
                            bits,
                            p_row_byte + rx_bytes,
                            &mut out[l_row_byte..l_row_byte + first_bytes],
                        );
                        copy_bytes_from_u64(
                            bits,
                            p_row_byte,
                            &mut out[l_row_byte + first_bytes..l_row_byte + row_bytes],
                        );
                    }
                }
                return;
            }
            let first_x = sx - rx;
            for lz in 0..sz {
                let p_plane = wrap_add(rz, lz, sz) * plane;
                let l_plane_byte = lz * plane_bytes;
                for ly in 0..sy {
                    let p_row = p_plane + wrap_add(ry, ly, sy) * sx;
                    let l_row_byte = l_plane_byte + ly * row_bytes;
                    let out_row = &mut out[l_row_byte..l_row_byte + row_bytes];
                    let mut b = 0usize;
                    let mut byte_off = 0usize;
                    while b < sx {
                        let chunk_bits = (sx - b).min(64);
                        let val = if b + chunk_bits <= first_x {
                            read_u64_at_bit(bits, p_row + rx + b)
                        } else if b >= first_x {
                            read_u64_at_bit(bits, p_row + (b - first_x))
                        } else {
                            let n1 = first_x - b;
                            let mask1 = (1u64 << n1) - 1;
                            (read_u64_at_bit(bits, p_row + rx + b) & mask1)
                                | (read_u64_at_bit(bits, p_row) << n1)
                        };
                        if chunk_bits == 64 {
                            out_row[byte_off..byte_off + 8].copy_from_slice(&val.to_le_bytes());
                        } else {
                            let bytes = val.to_le_bytes();
                            out_row[byte_off..row_bytes]
                                .copy_from_slice(&bytes[..row_bytes - byte_off]);
                        }
                        b += 64;
                        byte_off += 8;
                    }
                }
            }
            return;
        }

        // General non-byte-aligned sx fallback (also zeroes unused tail bits).
        out.fill(0);
        let first_x = sx - rx;
        for lz in 0..sz {
            let pz = wrap_add(rz, lz, sz);
            let p_plane = pz * plane;
            let l_plane = lz * plane;
            for ly in 0..sy {
                let py = wrap_add(ry, ly, sy);
                let p_row = p_plane + py * sx;
                let l_row = l_plane + ly * sx;
                copy_bit_span(bits, p_row + rx, out, l_row, first_x);
                if rx > 0 {
                    copy_bit_span(bits, p_row, out, l_row + first_x, rx);
                }
            }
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

