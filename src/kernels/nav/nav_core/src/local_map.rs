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
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;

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
    fn write_i32(&mut self, i: i32) {
        self.hash = (self.hash.rotate_left(5) ^ (i as u32 as u64)).wrapping_mul(0x517cc1b727220a95);
    }

    #[inline(always)]
    fn finish(&self) -> u64 {
        self.hash ^ (self.hash >> 32)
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
    // 6-bit mask of face neighbors (+-X, +-Y, +-Z) observed known-free on a scan after `last_scan`.
    adj_free_mask: u8,
}

pub struct LocalObstacleMap {
    cfg: LocalMapConfig,
    inv_res: f64,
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
    occupied_count: usize,
    inflated_count: usize,
    known_free_count: usize,
    inflate_xy_cells: i32,
    dz_min: i32,
    dz_max: i32,
    roll_threshold_cells: i32,
    spans: Vec<InflationSpan>,
    inflation_dirty: bool,

    // Physical-indexed ring storage: phys = (pz * sy + py) * sx + px
    log_odds: Vec<i8>,
    occupied_bits: Vec<u64>,
    known_free_bits: Vec<u64>,
    // Bit = 1 iff log_odds[p] == L_MIN, letting Phase 2 skip saturated-free words 64 voxels at a time.
    saturated_free_bits: Vec<u64>,
    // Hierarchical 8x8x4 brick summary (1.96 KB L1-hot for 200x200x100):
    // bit = 1 iff all 256 physical cells in the brick are saturated L_MIN free.
    brick_dims: [usize; 3],
    sat_block_bits: Vec<u64>,
    sat_block_count: Vec<u16>,
    sat_block_total: usize,
    sat_cell_total: usize,
    frame_skip_blocks: Vec<u64>,
    #[cfg(test)]
    force_disable_brick_skip: bool,
    // Logical-indexed inflated bitmap: lin = (lz * sy + ly) * sx + lx.
    // Rebuilt via 64-bit word-parallel bitwise separable dilation only when occupied_bits or ring changes.
    inflated_bits: Vec<u64>,
    // Per-occupied-cell actual LiDAR hit AABB [min_x, min_y, min_z, max_x, max_y, max_z]
    // and last-hit scan sequence for exact body/terrain checks and transient ghost pruning.
    hit_bounds: FxHashMap<u32, HitCell>,

    // Reusable per-scan scratch (zero allocations after first scan)
    ray_seen_mask: Vec<u64>,
    ray_pool: Option<LocalRayPool>,
    dirty_ray_words: Vec<u32>,
    hit_cells: Vec<u32>,
    ray_targets: Vec<RayTarget>,
    far_targets: Vec<RayTarget>,

    // Reusable scratch for word-parallel separable 3D inflation (lazy-sized).
    inf_occ_planes: Vec<u64>,
    inf_occ_z_nonempty: Vec<bool>,
    inf_occ_z_dirty: Vec<bool>,
    inf_all_dirty: bool,
    inf_lz_counts: Vec<u32>,
    inf_z_suffix: Vec<u64>,
    inf_z_suffix_nonempty: Vec<bool>,
    inf_z_prefix: Vec<u64>,
    inf_out_plane: Vec<u64>,
    inf_hx: Vec<u64>,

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
    neg_bridge_z: Vec<i16>,
    neg_queue: Vec<u32>,
    neg_mapped_z: Vec<i16>,
    neg_mapped_dist2: Vec<f32>,
    neg_max_free_z: Vec<i16>,
    neg_max_occ_z: Vec<i16>,
    neg_active_row_words: Vec<u64>,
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

#[inline(always)]
fn any_bit_in_range(words: &[u64], start: usize, len: usize) -> bool {
    if len == 0 {
        return false;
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
        return (words[wi] & start_mask & end_mask) != 0;
    }
    if (words[wi] & start_mask) != 0 {
        return true;
    }
    wi += 1;
    while wi < last_wi {
        if words[wi] != 0 {
            return true;
        }
        wi += 1;
    }
    (words[last_wi] & end_mask) != 0
}

#[inline(always)]
fn read_u64_bits(words: &[u64], bit_pos: usize, n: usize) -> u64 {
    let wi = bit_pos >> 6;
    let bo = bit_pos & 63;
    let mut val = words[wi] >> bo;
    if bo + n > 64 {
        val |= words[wi + 1] << (64 - bo);
    }
    if n < 64 {
        val & ((1u64 << n) - 1)
    } else {
        val
    }
}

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
    let words = (len - db) >> 3;
    if words > 0 {
        let wi = sb >> 3;
        for (d, &w) in dst[db..db + words * 8]
            .chunks_exact_mut(8)
            .zip(&src[wi..wi + words])
        {
            d.copy_from_slice(&w.to_le_bytes());
        }
        db += words * 8;
        sb += words * 8;
    }
    if db < len {
        let bytes = src[sb >> 3].to_le_bytes();
        dst[db..len].copy_from_slice(&bytes[..len - db]);
    }
}

#[inline]
fn overwrite_plane_from_rows(
    dst: &mut [u64],
    plane_bit: usize,
    sx: usize,
    sy: usize,
    out_slice: &[u64],
    row_words: usize,
    all_dirty: bool,
) {
    let plane = sx * sy;
    if (plane_bit & 63) == 0 && (plane & 63) == 0 {
        let mut wi = plane_bit >> 6;
        let mut acc = 0u64;
        let mut bits = 0u32;
        for ly in 0..sy {
            let src_row = &out_slice[ly * row_words..(ly + 1) * row_words];
            let mut rem = sx;
            for &val in src_row {
                let take = rem.min(64) as u32;
                let v = if take == 64 {
                    val
                } else {
                    val & ((1u64 << take) - 1)
                };
                if bits == 0 {
                    if take == 64 {
                        dst[wi] = v;
                        wi += 1;
                    } else {
                        acc = v;
                        bits = take;
                    }
                } else {
                    acc |= v << bits;
                    if bits + take >= 64 {
                        dst[wi] = acc;
                        wi += 1;
                        let overflow = bits + take - 64;
                        acc = if overflow == 0 {
                            0
                        } else {
                            v >> (64 - bits)
                        };
                        bits = overflow;
                    } else {
                        bits += take;
                    }
                }
                rem -= take as usize;
            }
        }
        debug_assert_eq!(bits, 0);
        return;
    }

    if !all_dirty {
        clear_bit_range(dst, plane_bit, plane);
    }
    for ly in 0..sy {
        let src_row = &out_slice[ly * row_words..(ly + 1) * row_words];
        let mut db = plane_bit + ly * sx;
        let mut rem = sx;
        for &val in src_row {
            let take = rem.min(64);
            if val != 0 {
                let wi = db >> 6;
                let bo = db & 63;
                dst[wi] |= val << bo;
                if bo != 0 && bo + take > 64 {
                    dst[wi + 1] |= val >> (64 - bo);
                }
            }
            db += take;
            rem -= take;
        }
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

#[inline(always)]
fn mark_ray_word(mask: &mut [u64], dirty: Option<&mut Vec<u32>>, wi: usize, bits: u64) {
    let prev = mask[wi];
    if (prev & bits) != bits {
        if prev == 0 {
            if let Some(d) = dirty {
                d.push(wi as u32);
            }
        }
        mask[wi] = prev | bits;
    }
}

#[allow(clippy::too_many_arguments)]
#[inline]
fn trace_ray_mark(
    mask: &mut [u64],
    mut dirty: Option<&mut Vec<u32>>,
    skip_blocks: Option<&[u64]>,
    brick_dims: [usize; 3],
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
    frac_x_pos: f64,
    frac_x_neg: f64,
    frac_y_pos: f64,
    frac_y_neg: f64,
    frac_z_pos: f64,
    frac_z_neg: f64,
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
        let inv = 1.0 / dgx;
        (inv, frac_x_pos * inv)
    } else if rem_x > 0 && step_x < 0 {
        let inv = 1.0 / dgx;
        (-inv, frac_x_neg * inv)
    } else {
        (f64::INFINITY, f64::INFINITY)
    };
    let (t_delta_y, mut t_max_y) = if rem_y > 0 && step_y > 0 {
        let inv = 1.0 / dgy;
        (inv, frac_y_pos * inv)
    } else if rem_y > 0 && step_y < 0 {
        let inv = 1.0 / dgy;
        (-inv, frac_y_neg * inv)
    } else {
        (f64::INFINITY, f64::INFINITY)
    };
    let (t_delta_z, mut t_max_z) = if rem_z > 0 && step_z > 0 {
        let inv = 1.0 / dgz;
        (inv, frac_z_pos * inv)
    } else if rem_z > 0 && step_z < 0 {
        let inv = 1.0 / dgz;
        (-inv, frac_z_neg * inv)
    } else {
        (f64::INFINITY, f64::INFINITY)
    };

    let mut px = start_px;
    let mut py = start_py;
    let mut pz = start_pz;
    let mut p = start_p;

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
        let mut cur_wi = usize::MAX;
        let mut cur_bits = 0u64;
        if let Some(sb) = skip_blocks {
            let [bx_cnt, by_cnt, bz_cnt] = brick_dims;
            let b_plane = bx_cnt * by_cnt;
            let mut last_bi = usize::MAX;
            for _ in 0..max_steps {
                if p == p_end {
                    break;
                }
                let bx = px >> 3;
                let by = py >> 3;
                let bz = pz >> 2;
                let bi = if bx < bx_cnt && by < by_cnt && bz < bz_cnt {
                    bz * b_plane + by * bx_cnt + bx
                } else {
                    usize::MAX
                };
                let mut skip_mark = false;
                if bi != last_bi {
                    last_bi = bi;
                    if bi != usize::MAX && test_bit(sb, bi) {
                        // All 256 cells in this 8x8x4 brick are saturated L_MIN free and not
                        // adjacent to any stale cell needing ghost evidence: skip mask writes
                        // and jump in closed-form f64 to the last voxel before the exit face.
                        skip_mark = true;
                        let kx = if rem_x > 0 {
                            (if step_x > 0 { 8 - (px & 7) } else { (px & 7) + 1 })
                                .min(rem_x as usize)
                        } else {
                            0
                        };
                        let ky = if rem_y > 0 {
                            (if step_y > 0 { 8 - (py & 7) } else { (py & 7) + 1 })
                                .min(rem_y as usize)
                        } else {
                            0
                        };
                        let kz = if rem_z > 0 {
                            (if step_z > 0 { 4 - (pz & 3) } else { (pz & 3) + 1 })
                                .min(rem_z as usize)
                        } else {
                            0
                        };
                        let tx_e = if kx > 0 {
                            t_max_x + ((kx - 1) as f64) * t_delta_x
                        } else {
                            f64::INFINITY
                        };
                        let ty_e = if ky > 0 {
                            t_max_y + ((ky - 1) as f64) * t_delta_y
                        } else {
                            f64::INFINITY
                        };
                        let tz_e = if kz > 0 {
                            t_max_z + ((kz - 1) as f64) * t_delta_z
                        } else {
                            f64::INFINITY
                        };
                        let t_exit = tx_e.min(ty_e).min(tz_e);
                        if t_exit.is_finite() {
                            let t_safe = t_exit - (64.0 * f64::EPSILON) * t_exit.max(1.0);
                            let nx = if kx > 1 && t_max_x < t_safe {
                                (((t_safe - t_max_x) / t_delta_x).floor() + 1.0)
                                    .min((kx - 1) as f64) as usize
                            } else {
                                0
                            };
                            let ny = if ky > 1 && t_max_y < t_safe {
                                (((t_safe - t_max_y) / t_delta_y).floor() + 1.0)
                                    .min((ky - 1) as f64) as usize
                            } else {
                                0
                            };
                            let nz = if kz > 1 && t_max_z < t_safe {
                                (((t_safe - t_max_z) / t_delta_z).floor() + 1.0)
                                    .min((kz - 1) as f64) as usize
                            } else {
                                0
                            };
                            if nx > 0 {
                                px = px.wrapping_add_signed((step_x as isize) * (nx as isize));
                                p = p.wrapping_add_signed(dp_x * (nx as isize));
                                rem_x -= nx as i32;
                                t_max_x += (nx as f64) * t_delta_x;
                            }
                            if ny > 0 {
                                py = py.wrapping_add_signed((step_y as isize) * (ny as isize));
                                p = p.wrapping_add_signed(dp_y * (ny as isize));
                                rem_y -= ny as i32;
                                t_max_y += (ny as f64) * t_delta_y;
                            }
                            if nz > 0 {
                                pz = pz.wrapping_add_signed((step_z as isize) * (nz as isize));
                                p = p.wrapping_add_signed(dp_z * (nz as isize));
                                rem_z -= nz as i32;
                                t_max_z += (nz as f64) * t_delta_z;
                            }
                        }
                    }
                } else if bi != usize::MAX && test_bit(sb, bi) {
                    skip_mark = true;
                }
                if !skip_mark {
                    let wi = p >> 6;
                    let m = 1u64 << (p & 63);
                    if wi != cur_wi {
                        if cur_wi != usize::MAX {
                            mark_ray_word(mask, dirty.as_deref_mut(), cur_wi, cur_bits);
                        }
                        cur_wi = wi;
                        cur_bits = m;
                    } else {
                        cur_bits |= m;
                    }
                }
                let c_xy = if t_max_x < t_max_y { t_max_x } else { t_max_y };
                let crossing = if c_xy < t_max_z { c_xy } else { t_max_z };
                let scale = if crossing > 1.0 { crossing } else { 1.0 };
                let thresh = crossing + (4.0 * f64::EPSILON) * scale;
                if t_max_x <= thresh {
                    px = px.wrapping_add_signed(step_x as isize);
                    p = p.wrapping_add_signed(dp_x);
                    rem_x -= 1;
                    t_max_x = if rem_x == 0 {
                        f64::INFINITY
                    } else {
                        t_max_x + t_delta_x
                    };
                }
                if t_max_y <= thresh {
                    py = py.wrapping_add_signed(step_y as isize);
                    p = p.wrapping_add_signed(dp_y);
                    rem_y -= 1;
                    t_max_y = if rem_y == 0 {
                        f64::INFINITY
                    } else {
                        t_max_y + t_delta_y
                    };
                }
                if t_max_z <= thresh {
                    pz = pz.wrapping_add_signed(step_z as isize);
                    p = p.wrapping_add_signed(dp_z);
                    rem_z -= 1;
                    t_max_z = if rem_z == 0 {
                        f64::INFINITY
                    } else {
                        t_max_z + t_delta_z
                    };
                }
            }
        } else {
            for _ in 0..max_steps {
                if p == p_end {
                    break;
                }
                let wi = p >> 6;
                let m = 1u64 << (p & 63);
                if wi != cur_wi {
                    if cur_wi != usize::MAX {
                        mark_ray_word(mask, dirty.as_deref_mut(), cur_wi, cur_bits);
                    }
                    cur_wi = wi;
                    cur_bits = m;
                } else {
                    cur_bits |= m;
                }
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
        }
        if cur_wi != usize::MAX {
            mark_ray_word(mask, dirty.as_deref_mut(), cur_wi, cur_bits);
        }
        if !stop_before_end {
            mark_ray_word(mask, dirty, p_end >> 6, 1u64 << (p_end & 63));
        }
        return;
    }

    for _ in 0..max_steps {
        if p == p_end {
            break;
        }
        mark_ray_word(mask, dirty.as_deref_mut(), p >> 6, 1u64 << (p & 63));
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
        mark_ray_word(mask, dirty, p_end >> 6, 1u64 << (p_end & 63));
    }
}

/// Exact safe f64 forward DDA over a slice of ray targets with optional L1-hot 8x8x4 brick skipping.
#[allow(clippy::too_many_arguments)]
fn trace_rays_exact(
    mask: &mut [u64],
    mut dirty: Option<&mut Vec<u32>>,
    skip_blocks: Option<&[u64]>,
    brick_dims: [usize; 3],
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
    ox: f64,
    oy: f64,
    oz: f64,
    inv_res: f64,
    frac_x_pos: f64,
    frac_x_neg: f64,
    frac_y_pos: f64,
    frac_y_neg: f64,
    frac_z_pos: f64,
    frac_z_neg: f64,
    targets: &[RayTarget],
    stop_before_end: bool,
) {
    for t in targets {
        let dgx = (t.ex - ox) * inv_res;
        let dgy = (t.ey - oy) * inv_res;
        let dgz = (t.ez - oz) * inv_res;
        trace_ray_mark(
            mask,
            dirty.as_deref_mut(),
            skip_blocks,
            brick_dims,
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
            frac_x_pos,
            frac_x_neg,
            frac_y_pos,
            frac_y_neg,
            frac_z_pos,
            frac_z_neg,
            t.lx,
            t.ly,
            t.lz,
            t.p as usize,
            dgx,
            dgy,
            dgz,
            stop_before_end,
        );
    }
}

struct LocalRayBatch {
    targets: Vec<RayTarget>,
    skip_blocks: Vec<u64>,
    use_skip_blocks: bool,
    brick_dims: [usize; 3],
    chunk_size: usize,
    n_words: usize,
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
    ox: f64,
    oy: f64,
    oz: f64,
    inv_res: f64,
    frac_x_pos: f64,
    frac_x_neg: f64,
    frac_y_pos: f64,
    frac_y_neg: f64,
    frac_z_pos: f64,
    frac_z_neg: f64,
    stop_before_end: bool,
}

struct LocalRayWorkerOut {
    mask: Vec<u64>,
    dirty: Vec<u32>,
}

struct LocalRayPoolState {
    gen: u64,
    shutdown: bool,
    active_workers: usize,
    remaining: usize,
    batch: Option<Arc<LocalRayBatch>>,
}

struct LocalRayPoolShared {
    state: Mutex<LocalRayPoolState>,
    cv_work: Condvar,
    cv_done: Condvar,
    outputs: Vec<Mutex<LocalRayWorkerOut>>,
}

/// Persistent lazy worker pool for large-frame parallel ray tracing (`Drop`-joined,
/// zero per-frame OS thread creation, sparse dirty-word merge/clear, zero `Vec` copies).
struct LocalRayPool {
    num_workers: usize,
    shared: Arc<LocalRayPoolShared>,
    handles: Vec<JoinHandle<()>>,
}

impl LocalRayPool {
    fn new(num_workers: usize) -> Self {
        let mut outputs = Vec::with_capacity(num_workers);
        for _ in 0..num_workers {
            outputs.push(Mutex::new(LocalRayWorkerOut {
                mask: Vec::new(),
                dirty: Vec::new(),
            }));
        }
        let shared = Arc::new(LocalRayPoolShared {
            state: Mutex::new(LocalRayPoolState {
                gen: 0,
                shutdown: false,
                active_workers: 0,
                remaining: 0,
                batch: None,
            }),
            cv_work: Condvar::new(),
            cv_done: Condvar::new(),
            outputs,
        });
        let mut handles = Vec::with_capacity(num_workers);
        for id in 0..num_workers {
            let s = Arc::clone(&shared);
            handles.push(std::thread::spawn(move || {
                let mut seen_gen = 0u64;
                loop {
                    let batch = {
                        let mut st = s.state.lock().unwrap();
                        while st.gen == seen_gen && !st.shutdown {
                            st = s.cv_work.wait(st).unwrap();
                        }
                        if st.shutdown {
                            return;
                        }
                        seen_gen = st.gen;
                        if id < st.active_workers {
                            st.batch.clone()
                        } else {
                            None
                        }
                    };
                    if let Some(b) = batch {
                        let start = (id + 1) * b.chunk_size;
                        let end = (start + b.chunk_size).min(b.targets.len());
                        {
                            let mut out = s.outputs[id].lock().unwrap();
                            if out.mask.len() < b.n_words {
                                out.mask.resize(b.n_words, 0);
                            }
                            if start < end {
                                let out_ref = &mut *out;
                                let sb = b.use_skip_blocks.then_some(b.skip_blocks.as_slice());
                                trace_rays_exact(
                                    &mut out_ref.mask[..b.n_words],
                                    Some(&mut out_ref.dirty),
                                    sb,
                                    b.brick_dims,
                                    b.sx, b.sy, b.sz, b.plane, b.x0, b.y0, b.z0, b.start_px,
                                    b.start_py, b.start_pz, b.start_p, b.ox, b.oy, b.oz, b.inv_res,
                                    b.frac_x_pos, b.frac_x_neg, b.frac_y_pos, b.frac_y_neg,
                                    b.frac_z_pos, b.frac_z_neg, &b.targets[start..end],
                                    b.stop_before_end,
                                );
                            }
                        }
                        drop(b);
                        let mut st = s.state.lock().unwrap();
                        st.remaining -= 1;
                        if st.remaining == 0 {
                            st.batch = None;
                            s.cv_done.notify_one();
                        }
                    }
                }
            }));
        }
        Self {
            num_workers,
            shared,
            handles,
        }
    }

    fn run(
        &self,
        batch: LocalRayBatch,
        active_workers: usize,
        main_mask: &mut [u64],
    ) -> (Vec<RayTarget>, Vec<u64>) {
        let active = active_workers.min(self.num_workers);
        let arc = Arc::new(batch);
        {
            let mut st = self.shared.state.lock().unwrap();
            st.batch = Some(Arc::clone(&arc));
            st.active_workers = active;
            st.remaining = active;
            st.gen = st.gen.wrapping_add(1);
            self.shared.cv_work.notify_all();
        }
        let end0 = arc.chunk_size.min(arc.targets.len());
        let sb0 = arc.use_skip_blocks.then_some(arc.skip_blocks.as_slice());
        trace_rays_exact(
            main_mask,
            None,
            sb0,
            arc.brick_dims,
            arc.sx, arc.sy, arc.sz, arc.plane, arc.x0, arc.y0, arc.z0, arc.start_px, arc.start_py,
            arc.start_pz, arc.start_p, arc.ox, arc.oy, arc.oz, arc.inv_res, arc.frac_x_pos,
            arc.frac_x_neg, arc.frac_y_pos, arc.frac_y_neg, arc.frac_z_pos, arc.frac_z_neg,
            &arc.targets[..end0], arc.stop_before_end,
        );
        {
            let mut st = self.shared.state.lock().unwrap();
            while st.remaining > 0 {
                st = self.shared.cv_done.wait(st).unwrap();
            }
        }
        for id in 0..active {
            let mut out = self.shared.outputs[id].lock().unwrap();
            let out_ref = &mut *out;
            for &wi_u32 in &out_ref.dirty {
                let wi = wi_u32 as usize;
                main_mask[wi] |= out_ref.mask[wi];
                out_ref.mask[wi] = 0;
            }
            out_ref.dirty.clear();
        }
        let owned = Arc::try_unwrap(arc)
            .ok()
            .expect("all local ray workers drop batch Arc before completion");
        (owned.targets, owned.skip_blocks)
    }
}

impl Drop for LocalRayPool {
    fn drop(&mut self) {
        {
            let mut st = self.shared.state.lock().unwrap();
            st.shutdown = true;
            self.shared.cv_work.notify_all();
        }
        for h in self.handles.drain(..) {
            let _ = h.join();
        }
    }
}

/// Parallel wrapper around `trace_rays_exact` for large scans (>= 2048 rays):
/// caps workers to half the host cores (3 on S100P, 4 on Orin NX, 8 on 16-core x86_64)
/// via a persistent `Drop`-joined worker pool (zero per-frame thread creation, 100% bit-exact).
#[allow(clippy::too_many_arguments)]
fn trace_rays_parallel(
    mask: &mut [u64],
    pool: &mut Option<LocalRayPool>,
    skip_blocks: &mut Vec<u64>,
    use_skip_blocks: bool,
    brick_dims: [usize; 3],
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
    ox: f64,
    oy: f64,
    oz: f64,
    inv_res: f64,
    frac_x_pos: f64,
    frac_x_neg: f64,
    frac_y_pos: f64,
    frac_y_neg: f64,
    frac_z_pos: f64,
    frac_z_neg: f64,
    targets: &mut Vec<RayTarget>,
    stop_before_end: bool,
) {
    let n_threads = if targets.len() >= 2048 {
        let cores = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1);
        (cores / 2).clamp(1, 8).min(targets.len() / 1024).max(1)
    } else {
        1
    };
    if n_threads <= 1 {
        let sb = use_skip_blocks.then_some(skip_blocks.as_slice());
        trace_rays_exact(
            mask, None, sb, brick_dims, sx, sy, sz, plane, x0, y0, z0, start_px, start_py,
            start_pz, start_p, ox, oy, oz, inv_res, frac_x_pos, frac_x_neg, frac_y_pos, frac_y_neg,
            frac_z_pos, frac_z_neg, targets, stop_before_end,
        );
        return;
    }

    let extra = n_threads - 1;
    let p = pool.get_or_insert_with(|| {
        let cores = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1);
        let max_extra = (cores / 2).clamp(1, 8).saturating_sub(1).max(1);
        LocalRayPool::new(max_extra)
    });
    let active_extra = extra.min(p.num_workers);
    let active_total = active_extra + 1;
    let chunk_size = targets.len().div_ceil(active_total);
    let taken = std::mem::take(targets);
    let taken_sb = if use_skip_blocks {
        std::mem::take(skip_blocks)
    } else {
        Vec::new()
    };
    let batch = LocalRayBatch {
        targets: taken,
        skip_blocks: taken_sb,
        use_skip_blocks,
        brick_dims,
        chunk_size,
        n_words: mask.len(),
        sx, sy, sz, plane, x0, y0, z0, start_px, start_py, start_pz, start_p, ox, oy, oz, inv_res,
        frac_x_pos, frac_x_neg, frac_y_pos, frac_y_neg, frac_z_pos, frac_z_neg, stop_before_end,
    };
    let (targets_back, sb_back) = p.run(batch, active_extra, mask);
    *targets = targets_back;
    if use_skip_blocks {
        *skip_blocks = sb_back;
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

        let brick_dims = [sx >> 3, sy >> 3, sz >> 2];
        let brick_count = brick_dims[0] * brick_dims[1] * brick_dims[2];
        let brick_words = brick_count.div_ceil(64);
        Some(Self {
            cfg,
            inv_res: 1.0 / res,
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
            occupied_count: 0,
            inflated_count: 0,
            known_free_count: 0,
            inflate_xy_cells: r_cells,
            dz_min,
            dz_max,
            roll_threshold_cells,
            spans,
            inflation_dirty: false,
            log_odds: vec![0; total_cells],
            occupied_bits: vec![0; words],
            known_free_bits: vec![0; words],
            saturated_free_bits: vec![0; words],
            brick_dims,
            sat_block_bits: vec![0; brick_words],
            sat_block_count: vec![0; brick_count],
            sat_block_total: 0,
            sat_cell_total: 0,
            frame_skip_blocks: vec![0; brick_words],
            #[cfg(test)]
            force_disable_brick_skip: false,
            inflated_bits: vec![0; words],
            hit_bounds: FxHashMap::with_capacity_and_hasher(4096, Default::default()),
            ray_seen_mask: vec![0; words],
            ray_pool: None,
            dirty_ray_words: Vec::with_capacity(8192),
            hit_cells: Vec::with_capacity(4096),
            ray_targets: Vec::with_capacity(4096),
            far_targets: Vec::with_capacity(512),
            inf_occ_planes: Vec::new(),
            inf_occ_z_nonempty: Vec::new(),
            inf_occ_z_dirty: vec![true; sz],
            inf_all_dirty: true,
            inf_lz_counts: vec![0; sz],
            inf_z_suffix: Vec::new(),
            inf_z_suffix_nonempty: Vec::new(),
            inf_z_prefix: Vec::new(),
            inf_out_plane: Vec::new(),
            inf_hx: Vec::new(),
            neg_floor_z: Vec::new(),
            neg_horiz_z: Vec::new(),
            neg_dilated_z: Vec::new(),
            neg_raw: Vec::new(),
            neg_confirmed: Vec::new(),
            neg_inflated_2d: Vec::new(),
            neg_list: Vec::new(),
            neg_shadow: Vec::new(),
            neg_support: Vec::new(),
            neg_bridge_z: Vec::new(),
            neg_queue: Vec::new(),
            neg_mapped_z: Vec::new(),
            neg_mapped_dist2: Vec::new(),
            neg_max_free_z: Vec::new(),
            neg_max_occ_z: Vec::new(),
            neg_active_row_words: Vec::new(),
        })
    }

    pub fn clear(&mut self) {
        self.log_odds.fill(0);
        self.occupied_bits.fill(0);
        self.known_free_bits.fill(0);
        self.saturated_free_bits.fill(0);
        self.sat_block_bits.fill(0);
        self.sat_block_count.fill(0);
        self.sat_block_total = 0;
        self.sat_cell_total = 0;
        self.inflated_bits.fill(0);
        self.hit_bounds.clear();
        self.origin_cell = [0, 0, 0];
        self.ring = [0, 0, 0];
        self.initialized = false;
        self.scan_seq = 0;
        self.occupied_count = 0;
        self.inflated_count = 0;
        self.known_free_count = 0;
        self.inflation_dirty = false;
        self.inf_all_dirty = true;
        self.inf_occ_z_dirty.fill(true);
        self.inf_lz_counts.fill(0);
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
                        self.inf_occ_z_dirty[lz] = true;
                        cleared += 1;
                    }
                    if self.log_odds[p] > 0 {
                        self.log_odds[p] = 0;
                    }
                }
            }
        }
        if cleared > 0 {
            self.inflation_dirty = true;
            self.rebuild_inflated();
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

    // 64-bit word-parallel bitwise separable 3D circular inflation directly into logical
    // `inflated_bits`:
    //   1. Dirty-Z tracking only re-dilates 2D XY on Z slices whose `occupied_bits` changed.
    //   2. Van Herk / Gil-Werman prefix-suffix 1D Z-dilation computes arbitrary vertical
    //      window ORs in O(1) (at most 1 plane OR per output slice instead of O(dz_span)).
    fn rebuild_inflated(&mut self) {
        self.inflation_dirty = false;
        if self.occupied_count == 0 {
            if self.inflated_count > 0 {
                self.inflated_bits.fill(0);
                self.inflated_count = 0;
                self.inf_lz_counts.fill(0);
            }
            self.inf_occ_z_nonempty.fill(false);
            self.inf_occ_z_dirty.fill(false);
            self.inf_all_dirty = false;
            return;
        }
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let row_words = sx.div_ceil(64);
        let plane_rw = sy * row_words;
        let r_max = self.inflate_xy_cells.max(0) as usize;
        let last_word_mask = if sx & 63 == 0 {
            u64::MAX
        } else {
            (1u64 << (sx & 63)) - 1
        };

        let xy_planes_len = sz * plane_rw;
        if self.inf_occ_planes.len() < xy_planes_len {
            self.inf_occ_planes.resize(xy_planes_len, 0);
            self.inf_all_dirty = true;
        }
        if self.inf_occ_z_nonempty.len() < sz {
            self.inf_occ_z_nonempty.resize(sz, false);
            self.inf_all_dirty = true;
        }
        if self.inf_occ_z_dirty.len() < sz {
            self.inf_occ_z_dirty.resize(sz, true);
            self.inf_all_dirty = true;
        }
        if self.inf_lz_counts.len() < sz {
            self.inf_lz_counts.resize(sz, 0);
            self.inf_all_dirty = true;
        }
        if self.inf_out_plane.len() < plane_rw {
            self.inf_out_plane.resize(plane_rw, 0);
        }
        if self.inf_z_prefix.len() < plane_rw {
            self.inf_z_prefix.resize(plane_rw, 0);
        }
        let hx_len = (r_max + 1) * row_words;
        if self.inf_hx.len() < hx_len {
            self.inf_hx.resize(hx_len, 0);
        }

        let all_dirty = self.inf_all_dirty;
        let mut dirty_oz_min = usize::MAX;
        let mut dirty_oz_max = 0usize;

        // Pass A: unwrap and apply exact 2D circular XY dilation ONLY for dirty Z slices.
        let first_x = sx - rx;
        let spans = &self.spans;
        for oz in 0..sz {
            if !all_dirty && !self.inf_occ_z_dirty[oz] {
                continue;
            }
            self.inf_occ_z_dirty[oz] = false;
            if oz < dirty_oz_min {
                dirty_oz_min = oz;
            }
            if oz > dirty_oz_max {
                dirty_oz_max = oz;
            }
            let p_plane = wrap_add(rz, oz, sz) * plane;
            if !any_bit_in_range(&self.occupied_bits, p_plane, plane) {
                self.inf_occ_z_nonempty[oz] = false;
                continue;
            }
            self.inf_occ_z_nonempty[oz] = true;
            let xy_plane = &mut self.inf_occ_planes[oz * plane_rw..(oz + 1) * plane_rw];
            xy_plane.fill(0);

            if row_words <= 4 && r_max <= 16 {
                // Fast register-unrolled path for standard grids (sx <= 256, r <= 16).
                let mut hx_reg = [[0u64; 4]; 17];
                for ly in 0..sy {
                    let py = wrap_add(ry, ly, sy);
                    let p_row = p_plane + py * sx;
                    let mut r0 = [0u64; 4];
                    let mut any = 0u64;
                    for rw in 0..row_words {
                        let b = rw * 64;
                        let take = (sx - b).min(64);
                        let wv = if b + take <= first_x {
                            read_u64_bits(&self.occupied_bits, p_row + rx + b, take)
                        } else if b >= first_x {
                            read_u64_bits(&self.occupied_bits, p_row + (b - first_x), take)
                        } else {
                            let n1 = first_x - b;
                            let n2 = take - n1;
                            read_u64_bits(&self.occupied_bits, p_row + rx + b, n1)
                                | (read_u64_bits(&self.occupied_bits, p_row, n2) << n1)
                        };
                        r0[rw] = wv;
                        any |= wv;
                    }
                    if any == 0 {
                        continue;
                    }
                    hx_reg[0] = r0;
                    for r in 1..=r_max {
                        let prev = hx_reg[r - 1];
                        let mut cur = [0u64; 4];
                        cur[0] = prev[0] | (prev[0] << 1) | (prev[0] >> 1);
                        if row_words > 1 {
                            cur[0] |= prev[1] << 63;
                            cur[1] = prev[1] | (prev[1] << 1) | (prev[1] >> 1) | (prev[0] >> 63);
                            if row_words > 2 {
                                cur[1] |= prev[2] << 63;
                                cur[2] =
                                    prev[2] | (prev[2] << 1) | (prev[2] >> 1) | (prev[1] >> 63);
                                if row_words > 3 {
                                    cur[2] |= prev[3] << 63;
                                    cur[3] = prev[3]
                                        | (prev[3] << 1)
                                        | (prev[3] >> 1)
                                        | (prev[2] >> 63);
                                }
                            }
                        }
                        cur[row_words - 1] &= last_word_mask;
                        hx_reg[r] = cur;
                    }
                    for span in spans {
                        let ny = ly as i32 + span.dy;
                        if ny < 0 || ny >= sy as i32 {
                            continue;
                        }
                        let src = hx_reg[span.x_max as usize];
                        let dst_off = (ny as usize) * row_words;
                        for w in 0..row_words {
                            xy_plane[dst_off + w] |= src[w];
                        }
                    }
                }
            } else {
                let hx = &mut self.inf_hx[..hx_len];
                for ly in 0..sy {
                    let py = wrap_add(ry, ly, sy);
                    let p_row = p_plane + py * sx;
                    let mut any = 0u64;
                    for rw in 0..row_words {
                        let b = rw * 64;
                        let take = (sx - b).min(64);
                        let wv = if b + take <= first_x {
                            read_u64_bits(&self.occupied_bits, p_row + rx + b, take)
                        } else if b >= first_x {
                            read_u64_bits(&self.occupied_bits, p_row + (b - first_x), take)
                        } else {
                            let n1 = first_x - b;
                            let n2 = take - n1;
                            read_u64_bits(&self.occupied_bits, p_row + rx + b, n1)
                                | (read_u64_bits(&self.occupied_bits, p_row, n2) << n1)
                        };
                        hx[rw] = wv;
                        any |= wv;
                    }
                    if any == 0 {
                        continue;
                    }
                    for r in 1..=r_max {
                        let prev_off = (r - 1) * row_words;
                        let cur_off = r * row_words;
                        for w in 0..row_words {
                            let v = hx[prev_off + w];
                            let mut d = v | (v << 1) | (v >> 1);
                            if w > 0 {
                                d |= hx[prev_off + w - 1] >> 63;
                            }
                            if w + 1 < row_words {
                                d |= hx[prev_off + w + 1] << 63;
                            }
                            hx[cur_off + w] = d;
                        }
                        hx[cur_off + row_words - 1] &= last_word_mask;
                    }
                    for span in spans {
                        let ny = ly as i32 + span.dy;
                        if ny < 0 || ny >= sy as i32 {
                            continue;
                        }
                        let src_off = (span.x_max as usize) * row_words;
                        let dst_off = (ny as usize) * row_words;
                        for w in 0..row_words {
                            xy_plane[dst_off + w] |= hx[src_off + w];
                        }
                    }
                }
            }
        }
        self.inf_all_dirty = false;
        if dirty_oz_min > dirty_oz_max {
            return;
        }

        let dz_min = self.dz_min;
        let dz_max = self.dz_max;
        let lz_start = if all_dirty {
            0usize
        } else {
            (dirty_oz_min as i32 + dz_min).clamp(0, sz as i32) as usize
        };
        let lz_end_excl = if all_dirty {
            sz
        } else {
            (dirty_oz_max as i32 + dz_max + 1).clamp(0, sz as i32) as usize
        };
        if lz_start >= lz_end_excl {
            return;
        }

        if all_dirty {
            self.inflated_bits.fill(0);
            self.inf_lz_counts.fill(0);
            self.inflated_count = 0;
        }

        // Pass B: Van Herk / Gil-Werman O(1)-per-slice 1D sliding-window Z-OR using one
        // L2-hot suffix block of width W and one L1-hot running prefix plane.
        let win_w = (dz_max - dz_min + 1).max(1) as usize;
        if self.inf_z_suffix.len() < win_w * plane_rw {
            self.inf_z_suffix.resize(win_w * plane_rw, 0);
        }
        if self.inf_z_suffix_nonempty.len() < win_w {
            self.inf_z_suffix_nonempty.resize(win_w, false);
        }

        let mut loaded_suffix_block = usize::MAX;
        let mut loaded_prefix_oz = usize::MAX;
        let mut prefix_nonempty = false;

        for lz in lz_start..lz_end_excl {
            let oz_lo_i = (lz as i32 - dz_max).max(0);
            let oz_hi_i = (lz as i32 - dz_min).min(sz as i32 - 1);
            if oz_lo_i > oz_hi_i {
                if !all_dirty && self.inf_lz_counts[lz] > 0 {
                    clear_bit_range(&mut self.inflated_bits, lz * plane, plane);
                    self.inflated_count -= self.inf_lz_counts[lz] as usize;
                    self.inf_lz_counts[lz] = 0;
                }
                continue;
            }
            let oz_lo = oz_lo_i as usize;
            let oz_hi = oz_hi_i as usize;
            let b_lo = oz_lo / win_w;
            let b_hi = oz_hi / win_w;
            let lo_block_start = b_lo * win_w;
            let hi_block_start = b_hi * win_w;

            // Update L1-hot running prefix for `oz_hi` inside block `b_hi`.
            let need_prefix = b_lo != b_hi || oz_lo == lo_block_start;
            if need_prefix && loaded_prefix_oz != oz_hi {
                let prefix = &mut self.inf_z_prefix[..plane_rw];
                if oz_hi == hi_block_start {
                    if self.inf_occ_z_nonempty[oz_hi] {
                        let src = &self.inf_occ_planes[oz_hi * plane_rw..(oz_hi + 1) * plane_rw];
                        prefix.copy_from_slice(src);
                        prefix_nonempty = true;
                    } else {
                        prefix_nonempty = false;
                    }
                } else if loaded_prefix_oz != usize::MAX
                    && loaded_prefix_oz + 1 == oz_hi
                    && loaded_prefix_oz >= hi_block_start
                {
                    if self.inf_occ_z_nonempty[oz_hi] {
                        let src = &self.inf_occ_planes[oz_hi * plane_rw..(oz_hi + 1) * plane_rw];
                        if !prefix_nonempty {
                            prefix.copy_from_slice(src);
                            prefix_nonempty = true;
                        } else {
                            for w in 0..plane_rw {
                                prefix[w] |= src[w];
                            }
                        }
                    }
                } else {
                    prefix_nonempty = false;
                    for oz in hi_block_start..=oz_hi {
                        if self.inf_occ_z_nonempty[oz] {
                            let src = &self.inf_occ_planes[oz * plane_rw..(oz + 1) * plane_rw];
                            if !prefix_nonempty {
                                prefix.copy_from_slice(src);
                                prefix_nonempty = true;
                            } else {
                                for w in 0..plane_rw {
                                    prefix[w] |= src[w];
                                }
                            }
                        }
                    }
                }
                loaded_prefix_oz = oz_hi;
            }

            // Build L2-hot suffix block for `b_lo` once per block transition.
            let need_suffix = b_lo != b_hi || oz_lo != lo_block_start;
            if need_suffix && loaded_suffix_block != b_lo {
                let lo_block_end = (lo_block_start + win_w - 1).min(sz - 1);
                let blk_len = lo_block_end - lo_block_start + 1;
                let mut acc_nonempty = false;
                for k in (0..blk_len).rev() {
                    let oz = lo_block_start + k;
                    let dst_off = k * plane_rw;
                    if !acc_nonempty {
                        if self.inf_occ_z_nonempty[oz] {
                            let src = &self.inf_occ_planes[oz * plane_rw..(oz + 1) * plane_rw];
                            self.inf_z_suffix[dst_off..dst_off + plane_rw].copy_from_slice(src);
                            acc_nonempty = true;
                        }
                    } else if self.inf_occ_z_nonempty[oz] {
                        let src = &self.inf_occ_planes[oz * plane_rw..(oz + 1) * plane_rw];
                        let prev_off = (k + 1) * plane_rw;
                        for w in 0..plane_rw {
                            self.inf_z_suffix[dst_off + w] =
                                self.inf_z_suffix[prev_off + w] | src[w];
                        }
                    } else {
                        let prev_off = (k + 1) * plane_rw;
                        self.inf_z_suffix
                            .copy_within(prev_off..prev_off + plane_rw, dst_off);
                    }
                    self.inf_z_suffix_nonempty[k] = acc_nonempty;
                }
                loaded_suffix_block = b_lo;
            }

            let suf_k = oz_lo - lo_block_start;
            let use_suf = need_suffix && self.inf_z_suffix_nonempty[suf_k];
            let use_pre = need_prefix && prefix_nonempty;

            if !use_suf && !use_pre {
                if !all_dirty && self.inf_lz_counts[lz] > 0 {
                    clear_bit_range(&mut self.inflated_bits, lz * plane, plane);
                    self.inflated_count -= self.inf_lz_counts[lz] as usize;
                    self.inf_lz_counts[lz] = 0;
                }
                continue;
            }

            let out_slice: &[u64] = if use_suf && use_pre {
                let suf = &self.inf_z_suffix[suf_k * plane_rw..(suf_k + 1) * plane_rw];
                let pre = &self.inf_z_prefix[..plane_rw];
                let out = &mut self.inf_out_plane[..plane_rw];
                for w in 0..plane_rw {
                    out[w] = suf[w] | pre[w];
                }
                out
            } else if use_suf {
                &self.inf_z_suffix[suf_k * plane_rw..(suf_k + 1) * plane_rw]
            } else {
                &self.inf_z_prefix[..plane_rw]
            };

            let mut slice_ones = 0usize;
            for &w in out_slice.iter() {
                slice_ones += w.count_ones() as usize;
            }
            if !all_dirty {
                self.inflated_count -= self.inf_lz_counts[lz] as usize;
            }
            self.inflated_count += slice_ones;
            self.inf_lz_counts[lz] = slice_ones as u32;

            overwrite_plane_from_rows(
                &mut self.inflated_bits,
                lz * plane,
                sx,
                sy,
                out_slice,
                row_words,
                all_dirty,
            );
        }
    }

    #[inline(always)]
    fn brick_id_of_phys(&self, p: usize) -> Option<usize> {
        let [bx_cnt, by_cnt, bz_cnt] = self.brick_dims;
        if bx_cnt == 0 || by_cnt == 0 || bz_cnt == 0 {
            return None;
        }
        let pz = p / self.plane_xy;
        let rem = p - pz * self.plane_xy;
        let py = rem / self.sx;
        let px = rem - py * self.sx;
        let bx = px >> 3;
        let by = py >> 3;
        let bz = pz >> 2;
        if bx < bx_cnt && by < by_cnt && bz < bz_cnt {
            Some((bz * by_cnt + by) * bx_cnt + bx)
        } else {
            None
        }
    }

    #[inline(always)]
    fn dec_sat_block_count(&mut self, bi: usize, delta: u16) {
        let prev = self.sat_block_count[bi];
        let next = prev - delta;
        self.sat_block_count[bi] = next;
        if prev == 256 && next < 256 {
            clear_bit(&mut self.sat_block_bits, bi);
            self.sat_block_total -= 1;
        }
    }

    // A measured endpoint blocks immediately even when prior free-space log-odds
    // dominate; only a subsequent ray passing through the cell resolves it.
    #[inline(always)]
    fn apply_hit_phys(&mut self, p: usize) {
        let cur = self.log_odds[p];
        // Saturated L_MAX cells are guaranteed occupied, non-free, and non-saturated-free.
        if cur == L_MAX {
            return;
        }
        let next = cur.saturating_add(L_HIT).min(L_MAX);
        self.log_odds[p] = next;
        if cur == L_MIN {
            clear_bit(&mut self.saturated_free_bits, p);
            self.sat_cell_total = self.sat_cell_total.saturating_sub(1);
            if let Some(bi) = self.brick_id_of_phys(p) {
                self.dec_sat_block_count(bi, 1);
            }
        }
        if !test_bit(&self.occupied_bits, p) {
            set_bit(&mut self.occupied_bits, p);
            self.occupied_count += 1;
            self.inflation_dirty = true;
            if !self.inf_all_dirty {
                let oz = unwrap_sub(p / self.plane_xy, self.ring[2], self.sz);
                self.inf_occ_z_dirty[oz] = true;
            }
        }
        if test_bit(&self.known_free_bits, p) {
            clear_bit(&mut self.known_free_bits, p);
            self.known_free_count -= 1;
        }
    }

    #[inline(always)]
    fn apply_miss_phys(&mut self, p: usize) {
        let next = self.log_odds[p].saturating_add(L_MISS).max(L_MIN);
        self.log_odds[p] = next;
        if next == L_MIN && !test_bit(&self.saturated_free_bits, p) {
            set_bit(&mut self.saturated_free_bits, p);
            self.sat_cell_total += 1;
            if let Some(bi) = self.brick_id_of_phys(p) {
                let c = self.sat_block_count[bi] + 1;
                self.sat_block_count[bi] = c;
                if c == 256 {
                    set_bit(&mut self.sat_block_bits, bi);
                    self.sat_block_total += 1;
                }
            }
        }
        if next >= L_OCC_EXIT {
            return;
        }
        if test_bit(&self.occupied_bits, p) {
            clear_bit(&mut self.occupied_bits, p);
            self.occupied_count -= 1;
            self.hit_bounds.remove(&(p as u32));
            self.inflation_dirty = true;
            if !self.inf_all_dirty {
                let oz = unwrap_sub(p / self.plane_xy, self.ring[2], self.sz);
                self.inf_occ_z_dirty[oz] = true;
            }
        }
        if !test_bit(&self.known_free_bits, p) {
            set_bit(&mut self.known_free_bits, p);
            self.known_free_count += 1;
        }
    }

    #[inline(always)]
    fn evict_row_range(&mut self, run_start: usize, run_len: usize) {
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

        // Maintain exact O(1) per-brick saturated-free counts before clearing `saturated_free_bits`.
        if self.sat_cell_total > 0 && !self.sat_block_count.is_empty() {
            let [bx_cnt, by_cnt, bz_cnt] = self.brick_dims;
            let b_plane = bx_cnt * by_cnt;
            let pz = run_start / self.plane_xy;
            let bz = pz >> 2;
            if bz < bz_cnt {
                if run_len == self.plane_xy {
                    let sy_lim = by_cnt << 3;
                    for py in 0..sy_lim {
                        let row_base = run_start + py * self.sx;
                        if !any_bit_in_range(&self.saturated_free_bits, row_base, bx_cnt << 3) {
                            continue;
                        }
                        let b_row = bz * b_plane + (py >> 3) * bx_cnt;
                        for bx in 0..bx_cnt {
                            let c = read_u64_bits(
                                &self.saturated_free_bits,
                                row_base + (bx << 3),
                                8,
                            )
                            .count_ones() as u16;
                            if c > 0 {
                                self.dec_sat_block_count(b_row + bx, c);
                            }
                        }
                    }
                } else {
                    let rem = run_start - pz * self.plane_xy;
                    let py = rem / self.sx;
                    let by = py >> 3;
                    if by < by_cnt && any_bit_in_range(&self.saturated_free_bits, run_start, run_len)
                    {
                        let px = rem - py * self.sx;
                        let row_base = pz * self.plane_xy + py * self.sx;
                        let bx0 = px >> 3;
                        let bx1 = ((px + run_len - 1) >> 3).min(bx_cnt.saturating_sub(1));
                        let b_row = bz * b_plane + by * bx_cnt;
                        for bx in bx0..=bx1 {
                            let x_lo = px.max(bx << 3);
                            let x_hi = (px + run_len).min((bx + 1) << 3);
                            if x_lo < x_hi {
                                let c = read_u64_bits(
                                    &self.saturated_free_bits,
                                    row_base + x_lo,
                                    x_hi - x_lo,
                                )
                                .count_ones() as u16;
                                if c > 0 {
                                    self.dec_sat_block_count(b_row + bx, c);
                                }
                            }
                        }
                    }
                }
            }
        }
        if first_wi == last_wi {
            let mask = start_mask & end_mask;
            if self.occupied_count > 0 {
                let mut w = self.occupied_bits[first_wi] & mask;
                if w != 0 {
                    self.occupied_bits[first_wi] &= !w;
                    while w != 0 {
                        let p = (first_wi << 6) + w.trailing_zeros() as usize;
                        w &= w - 1;
                        self.occupied_count -= 1;
                        self.hit_bounds.remove(&(p as u32));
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
            if self.sat_cell_total > 0 {
                let sf = self.saturated_free_bits[first_wi] & mask;
                if sf != 0 {
                    self.sat_cell_total = self.sat_cell_total.saturating_sub(sf.count_ones() as usize);
                    self.saturated_free_bits[first_wi] &= !mask;
                }
            }
            self.log_odds[run_start..end].fill(0);
            return;
        }

        if self.occupied_count > 0 {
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
        if self.sat_cell_total > 0 {
            let cleared = clear_bit_range(&mut self.saturated_free_bits, run_start, run_len);
            self.sat_cell_total = self.sat_cell_total.saturating_sub(cleared);
        }
        self.log_odds[run_start..end].fill(0);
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
        self.inflation_dirty = true;
        self.inf_all_dirty = true;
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

        for pz in 0..sz {
            let z_base = pz * plane;
            for py in 0..sy {
                let row = z_base + py * sx;
                self.evict_row_range(row + px_start, first);
                if second > 0 {
                    self.evict_row_range(row, second);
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

        for pz in 0..sz {
            let z_base = pz * plane;
            for ly in evict_start..evict_end {
                let py = wrap_add(ry_old, ly, sy);
                self.evict_row_range(z_base + py * sx, sx);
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
            let slice_start = wrap_add(rz_old, lz, sz) * plane;
            self.evict_row_range(slice_start, plane);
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
        let inv_res = self.inv_res;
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
        let mut prev_phys = u32::MAX;
        let mut prev_bounds = [0.0f32; 6];
        let mut prev_dirty = false;
        for chunk in points_xyzh.chunks_exact(4) {
            let fx = chunk[0];
            let fy = chunk[1];
            let fz = chunk[2];
            let px = fx as f64;
            let py = fy as f64;
            let pz = fz as f64;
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
                    if phys_u32 == prev_phys {
                        if fx < prev_bounds[0] { prev_bounds[0] = fx; }
                        if fy < prev_bounds[1] { prev_bounds[1] = fy; }
                        if fz < prev_bounds[2] { prev_bounds[2] = fz; }
                        if fx > prev_bounds[3] { prev_bounds[3] = fx; }
                        if fy > prev_bounds[4] { prev_bounds[4] = fy; }
                        if fz > prev_bounds[5] { prev_bounds[5] = fz; }
                        prev_dirty = true;
                        continue;
                    }
                    if prev_dirty {
                        if let Some(cell) = self.hit_bounds.get_mut(&prev_phys) {
                            let b = &mut cell.bounds;
                            if prev_bounds[0] < b[0] { b[0] = prev_bounds[0]; }
                            if prev_bounds[1] < b[1] { b[1] = prev_bounds[1]; }
                            if prev_bounds[2] < b[2] { b[2] = prev_bounds[2]; }
                            if prev_bounds[3] > b[3] { b[3] = prev_bounds[3]; }
                            if prev_bounds[4] > b[4] { b[4] = prev_bounds[4]; }
                            if prev_bounds[5] > b[5] { b[5] = prev_bounds[5]; }
                        }
                        prev_dirty = false;
                    }
                    prev_phys = phys_u32;
                    prev_bounds = [fx, fy, fz, fx, fy, fz];
                    self.hit_bounds
                        .entry(phys_u32)
                        .and_modify(|cell| {
                            cell.last_scan = next_scan;
                            cell.adj_free_mask = 0;
                            let b = &mut cell.bounds;
                            if fx < b[0] { b[0] = fx; }
                            if fy < b[1] { b[1] = fy; }
                            if fz < b[2] { b[2] = fz; }
                            if fx > b[3] { b[3] = fx; }
                            if fy > b[4] { b[4] = fy; }
                            if fz > b[5] { b[5] = fz; }
                        })
                        .or_insert(HitCell {
                            bounds: [fx, fy, fz, fx, fy, fz],
                            last_scan: next_scan,
                            adj_free_mask: 0,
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
        if prev_dirty {
            if let Some(cell) = self.hit_bounds.get_mut(&prev_phys) {
                let b = &mut cell.bounds;
                if prev_bounds[0] < b[0] { b[0] = prev_bounds[0]; }
                if prev_bounds[1] < b[1] { b[1] = prev_bounds[1]; }
                if prev_bounds[2] < b[2] { b[2] = prev_bounds[2]; }
                if prev_bounds[3] > b[3] { b[3] = prev_bounds[3]; }
                if prev_bounds[4] > b[4] { b[4] = prev_bounds[4]; }
                if prev_bounds[5] > b[5] { b[5] = prev_bounds[5]; }
            }
        }

        if self.far_targets.len() > 1 {
            self.far_targets.sort_unstable_by_key(|t| t.p);
            self.far_targets.dedup_by_key(|t| t.p);
        }

        // Clear hit-dedup bits before Phase 1 so `ray_seen_mask` starts clean for ray tracing;
        // cleared again after Phase 1 so endpoints never receive a miss.
        for &p in &self.hit_cells {
            clear_bit(&mut self.ray_seen_mask, p as usize);
        }

        // Phase 1: exact safe f64 forward DDA with L1-hot 8x8x4 empty-space brick skipping
        // (persistent parallel pool for large scans).
        let track_stale = self.hit_bounds.len() > self.hit_cells.len();
        #[cfg(test)]
        let skip_allowed = !self.force_disable_brick_skip;
        #[cfg(not(test))]
        let skip_allowed = true;
        let use_skip_blocks = skip_allowed && self.sat_block_total > 0 && !self.sat_block_bits.is_empty();
        if use_skip_blocks {
            self.frame_skip_blocks.copy_from_slice(&self.sat_block_bits);
            if track_stale {
                // Only bricks 6-adjacent to a stale occupied boundary cell can be saturated
                // (a brick containing an occupied cell already has `sat_block_count < 256`).
                let [bx_cnt, by_cnt, bz_cnt] = self.brick_dims;
                let b_plane = bx_cnt * by_cnt;
                let sx = self.sx;
                let sy = self.sy;
                let sz = self.sz;
                let plane = self.plane_xy;
                let occ_bits = &self.occupied_bits;
                let mut clear_cell_brick = |p: usize| {
                    let pz = p / plane;
                    let rem = p - pz * plane;
                    let py = rem / sx;
                    let px = rem - py * sx;
                    let bx = px >> 3;
                    let by = py >> 3;
                    let bz = pz >> 2;
                    if bx < bx_cnt && by < by_cnt && bz < bz_cnt {
                        clear_bit(&mut self.frame_skip_blocks, bz * b_plane + by * bx_cnt + bx);
                    }
                };
                for (&phys_u32, cell) in &self.hit_bounds {
                    if cell.last_scan >= next_scan || cell.adj_free_mask == 0b0011_1111 {
                        continue;
                    }
                    let p = phys_u32 as usize;
                    if !test_bit(occ_bits, p) {
                        continue;
                    }
                    let pz = p / plane;
                    let rem = p - pz * plane;
                    let py = rem / sx;
                    let px = rem - py * sx;
                    let lx8 = px & 7;
                    let ly8 = py & 7;
                    let lz4 = pz & 3;
                    if lx8 == 0 {
                        clear_cell_brick((pz * sy + py) * sx + if px == 0 { sx - 1 } else { px - 1 });
                    } else if lx8 == 7 {
                        clear_cell_brick((pz * sy + py) * sx + if px + 1 == sx { 0 } else { px + 1 });
                    }
                    if ly8 == 0 {
                        let py_m = if py == 0 { sy - 1 } else { py - 1 };
                        clear_cell_brick((pz * sy + py_m) * sx + px);
                    } else if ly8 == 7 {
                        let py_p = if py + 1 == sy { 0 } else { py + 1 };
                        clear_cell_brick((pz * sy + py_p) * sx + px);
                    }
                    if lz4 == 0 {
                        let pz_m = if pz == 0 { sz - 1 } else { pz - 1 };
                        clear_cell_brick((pz_m * sy + py) * sx + px);
                    } else if lz4 == 3 {
                        let pz_p = if pz + 1 == sz { 0 } else { pz + 1 };
                        clear_cell_brick((pz_p * sy + py) * sx + px);
                    }
                }
            }
        }
        let traced_rays =
            if let Some((start_lx, start_ly, start_lz)) = self.world_to_logical(ox, oy, oz) {
                let gx0 = ox / res;
                let gy0 = oy / res;
                let gz0 = oz / res;
                let frac_x_neg =
                    ((self.origin_cell[0] + start_lx as i32) as f64 - gx0).clamp(-1.0, 0.0);
                let frac_x_pos = (frac_x_neg + 1.0).clamp(0.0, 1.0);
                let frac_y_neg =
                    ((self.origin_cell[1] + start_ly as i32) as f64 - gy0).clamp(-1.0, 0.0);
                let frac_y_pos = (frac_y_neg + 1.0).clamp(0.0, 1.0);
                let frac_z_neg =
                    ((self.origin_cell[2] + start_lz as i32) as f64 - gz0).clamp(-1.0, 0.0);
                let frac_z_pos = (frac_z_neg + 1.0).clamp(0.0, 1.0);
                let sx = self.sx;
                let sy = self.sy;
                let sz = self.sz;
                let plane = self.plane_xy;
                let brick_dims = self.brick_dims;
                let start_px = wrap_add(self.ring[0], start_lx, sx);
                let start_py = wrap_add(self.ring[1], start_ly, sy);
                let start_pz = wrap_add(self.ring[2], start_lz, sz);
                let start_p = (start_pz * sy + start_py) * sx + start_px;
                let x0 = start_lx as i32;
                let y0 = start_ly as i32;
                let z0 = start_lz as i32;
                let mask = self.ray_seen_mask.as_mut_slice();
                let ray_pool = &mut self.ray_pool;
                let skip_blocks = &mut self.frame_skip_blocks;
                if !self.far_targets.is_empty() {
                    trace_rays_parallel(
                        mask,
                        ray_pool,
                        skip_blocks,
                        use_skip_blocks,
                        brick_dims,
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
                        ox,
                        oy,
                        oz,
                        inv_res,
                        frac_x_pos,
                        frac_x_neg,
                        frac_y_pos,
                        frac_y_neg,
                        frac_z_pos,
                        frac_z_neg,
                        &mut self.far_targets,
                        false,
                    );
                }
                if !self.ray_targets.is_empty() {
                    trace_rays_parallel(
                        mask,
                        ray_pool,
                        skip_blocks,
                        use_skip_blocks,
                        brick_dims,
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
                        ox,
                        oy,
                        oz,
                        inv_res,
                        frac_x_pos,
                        frac_x_neg,
                        frac_y_pos,
                        frac_y_neg,
                        frac_z_pos,
                        frac_z_neg,
                        &mut self.ray_targets,
                        true,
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

        // Phase 2: word-parallel ANDN skips saturated L_MIN cells 64 at a time (zero log_odds
        // reads in steady state). Only stale hit_bounds cells inspect ray_seen_mask for ghost pruning.
        if traced_rays {
            let n_words = self.ray_seen_mask.len();
            if !track_stale {
                for wi in 0..n_words {
                    let w = self.ray_seen_mask[wi];
                    if w == 0 {
                        continue;
                    }
                    self.ray_seen_mask[wi] = 0;
                    let mut w_dirty = w & !self.saturated_free_bits[wi];
                    let base = wi << 6;
                    while w_dirty != 0 {
                        let tz = w_dirty.trailing_zeros() as usize;
                        w_dirty &= w_dirty - 1;
                        self.apply_miss_phys(base + tz);
                    }
                }
            } else {
                self.dirty_ray_words.clear();
                for wi in 0..n_words {
                    let w = self.ray_seen_mask[wi];
                    if w == 0 {
                        continue;
                    }
                    self.dirty_ray_words.push(wi as u32);
                    let mut w_dirty = w & !self.saturated_free_bits[wi];
                    let base = wi << 6;
                    while w_dirty != 0 {
                        let tz = w_dirty.trailing_zeros() as usize;
                        w_dirty &= w_dirty - 1;
                        self.apply_miss_phys(base + tz);
                    }
                }
                // Update 6-neighbor free flags only for stale occupied cells that haven't yet
                // observed >= 2 free neighbors since their last hit.
                let sx = self.sx;
                let sy = self.sy;
                let sz = self.sz;
                let plane = self.plane_xy;
                let rx = self.ring[0];
                let ry = self.ring[1];
                let rz = self.ring[2];
                let occ_bits = &self.occupied_bits;
                let ray_mask = &self.ray_seen_mask;
                let free_bits = &self.known_free_bits;
                for (&phys_u32, cell) in self.hit_bounds.iter_mut() {
                    if cell.last_scan >= next_scan || cell.adj_free_mask == 0b0011_1111 {
                        continue;
                    }
                    let p = phys_u32 as usize;
                    if !test_bit(occ_bits, p) {
                        continue;
                    }
                    let pz = p / plane;
                    let rem = p - pz * plane;
                    let py = rem / sx;
                    let px = rem - py * sx;
                    let lx = unwrap_sub(px, rx, sx);
                    let ly = unwrap_sub(py, ry, sy);
                    let lz = unwrap_sub(pz, rz, sz);
                    let mut adj = cell.adj_free_mask;
                    if (adj & 1) == 0 && lx > 0 {
                        let np = (pz * sy + py) * sx + if px == 0 { sx - 1 } else { px - 1 };
                        if test_bit(ray_mask, np) && test_bit(free_bits, np) {
                            adj |= 1;
                        }
                    }
                    if (adj & 2) == 0 && lx + 1 < sx {
                        let np = (pz * sy + py) * sx + if px + 1 == sx { 0 } else { px + 1 };
                        if test_bit(ray_mask, np) && test_bit(free_bits, np) {
                            adj |= 2;
                        }
                    }
                    if (adj & 4) == 0 && ly > 0 {
                        let npy = if py == 0 { sy - 1 } else { py - 1 };
                        let np = (pz * sy + npy) * sx + px;
                        if test_bit(ray_mask, np) && test_bit(free_bits, np) {
                            adj |= 4;
                        }
                    }
                    if (adj & 8) == 0 && ly + 1 < sy {
                        let npy = if py + 1 == sy { 0 } else { py + 1 };
                        let np = (pz * sy + npy) * sx + px;
                        if test_bit(ray_mask, np) && test_bit(free_bits, np) {
                            adj |= 8;
                        }
                    }
                    if (adj & 16) == 0 && lz > 0 {
                        let npz = if pz == 0 { sz - 1 } else { pz - 1 };
                        let np = (npz * sy + py) * sx + px;
                        if test_bit(ray_mask, np) && test_bit(free_bits, np) {
                            adj |= 16;
                        }
                    }
                    if (adj & 32) == 0 && lz + 1 < sz {
                        let npz = if pz + 1 == sz { 0 } else { pz + 1 };
                        let np = (npz * sy + py) * sx + px;
                        if test_bit(ray_mask, np) && test_bit(free_bits, np) {
                            adj |= 32;
                        }
                    }
                    cell.adj_free_mask = adj;
                }
                for &wi in &self.dirty_ray_words {
                    self.ray_seen_mask[wi as usize] = 0;
                }
            }
        }

        for i in 0..self.hit_cells.len() {
            let p = self.hit_cells[i] as usize;
            self.apply_hit_phys(p);
        }

        if self.inflation_dirty {
            self.rebuild_inflated();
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
                        let p_row_byte = p_plane_byte + (ry + ly) * row_bytes;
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
                    for py in 0..ry {
                        let p_row_byte = p_plane_byte + py * row_bytes;
                        let l_row_byte = l_plane_byte + (y_split + py) * row_bytes;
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
        assert!(out.len() >= self.bitmap_bytes);
        copy_bytes_from_u64(&self.inflated_bits, 0, &mut out[..self.bitmap_bytes]);
    }

    pub fn pack_measured(&self, out: &mut [u8]) {
        self.pack_bitset(&self.occupied_bits, out);
    }

    pub fn pack_known_free(&self, out: &mut [u8]) {
        self.pack_bitset(&self.known_free_bits, out);
    }

    /// Overlay extra 3D points (e.g. near-field depth supplement) onto freshly packed
    /// `inflated_out` and `measured_out` bitmaps without mutating internal log-odds or
    /// known-free state. Uses the exact same XY `spans` and `[dz_min, dz_max]` inflation
    /// geometry as `rebuild_inflated`. Returns newly marked measured cell count.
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
            .map(|(lx, ly, lz)| test_bit(&self.inflated_bits, (lz * self.sy + ly) * self.sx + lx))
            .unwrap_or(false)
    }

    pub fn is_measured_at(&self, x: f64, y: f64, z: f64) -> bool {
        self.world_to_logical(x, y, z)
            .map(|(lx, ly, lz)| test_bit(&self.occupied_bits, self.phys_index(lx, ly, lz)))
            .unwrap_or(false)
    }
}

