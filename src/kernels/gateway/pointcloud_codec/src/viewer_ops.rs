#![forbid(unsafe_code)]
//! Pure-Rust Gateway cloud viewer raster and semantic LUT hot loops.
//!
//! Matches `gateway.services.cloud_viewer`:
//! - `_grid_downsample_factor`
//! - `_downsample_min_observed_z` + min/max/valid_count stats
//! - `_occupancy_grid_contract` validation, coarsening, and cell counts
//! - `_semantic_colors` deterministic HSV-like fallback LUT + palette overrides

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};
use std::sync::OnceLock;

#[derive(Default)]
struct FastI32Hasher(u64);

impl Hasher for FastI32Hasher {
    #[inline]
    fn finish(&self) -> u64 {
        self.0 ^ (self.0 >> 32)
    }

    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 = (self.0.rotate_left(5) ^ (b as u64)).wrapping_mul(0x517cc1b727220a95);
        }
    }

    #[inline]
    fn write_i32(&mut self, v: i32) {
        self.0 = (self.0.rotate_left(5) ^ (v as u32 as u64)).wrapping_mul(0x517cc1b727220a95);
    }
}

type FastI32Map<V> = HashMap<i32, V, BuildHasherDefault<FastI32Hasher>>;

/// Output statistics for `downsample_min_observed_z_f32` (24 bytes, zero padding).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMinZDownsampleStats {
    pub out_rows: u32,
    pub out_cols: u32,
    pub valid_count: u32,
    pub has_valid: u32,
    pub min_z: f32,
    pub max_z: f32,
}

/// Output summary for occupancy grid validation and coarsening (24 bytes, zero padding).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LtOccupancyGridSummary {
    pub out_rows: u32,
    pub out_cols: u32,
    pub factor: u32,
    pub unknown_count: u32,
    pub free_count: u32,
    pub occupied_count: u32,
}

/// Smallest integer factor >= 1 such that `ceil(rows/f) * ceil(cols/f) <= max_cells`.
pub fn grid_downsample_factor(rows: u32, cols: u32, max_cells: u32) -> u32 {
    if rows == 0 || cols == 0 || max_cells == 0 {
        return 1;
    }
    let r = rows as u64;
    let c = cols as u64;
    let mc = max_cells as u64;
    if r * c <= mc {
        return 1;
    }
    let mut low = 1u64;
    let mut high = r.max(c);
    while low < high {
        let candidate = (low + high) / 2;
        let sampled_rows = (r + candidate - 1) / candidate;
        let sampled_cols = (c + candidate - 1) / candidate;
        if sampled_rows * sampled_cols <= mc {
            high = candidate;
        } else {
            low = candidate + 1;
        }
    }
    low as u32
}

/// Coarsens a row-major `rows x cols` min-observed-Z float32 raster by `factor`,
/// preserving the minimum finite observation per block and writing NaN where none exist.
pub fn downsample_min_observed_z_f32(
    src: &[f32],
    rows: usize,
    cols: usize,
    factor: usize,
    out: &mut [f32],
) -> Result<LtMinZDownsampleStats, i32> {
    if rows == 0 || cols == 0 || factor == 0 {
        return Err(-3);
    }
    let src_len = rows.checked_mul(cols).ok_or(-4)?;
    if src.len() < src_len {
        return Err(-9);
    }
    let out_rows = rows.div_ceil(factor);
    let out_cols = cols.div_ceil(factor);
    let out_len = out_rows.checked_mul(out_cols).ok_or(-4)?;
    if out.len() < out_len {
        return Err(-10);
    }

    let out_slice = &mut out[..out_len];
    let mut valid_count = 0u32;
    let mut min_z = f32::INFINITY;
    let mut max_z = f32::NEG_INFINITY;

    if factor == 1 {
        for (dst, &v) in out_slice.iter_mut().zip(&src[..src_len]) {
            if v.is_finite() {
                *dst = v;
                valid_count += 1;
                if v < min_z {
                    min_z = v;
                }
                if v > max_z {
                    max_z = v;
                }
            } else {
                *dst = f32::NAN;
            }
        }
    } else {
        out_slice.fill(f32::INFINITY);
        for r in 0..rows {
            let or = r / factor;
            let src_row = &src[r * cols..(r + 1) * cols];
            let out_row = &mut out_slice[or * out_cols..(or + 1) * out_cols];
            for (oc, dst) in out_row.iter_mut().enumerate() {
                let c0 = oc * factor;
                let c1 = (c0 + factor).min(cols);
                let mut acc = *dst;
                for &v in &src_row[c0..c1] {
                    let clean = if v.is_finite() { v } else { f32::INFINITY };
                    if clean < acc {
                        acc = clean;
                    }
                }
                *dst = acc;
            }
        }
        for slot in out_slice.iter_mut() {
            let v = *slot;
            if v.is_finite() {
                valid_count += 1;
                if v < min_z {
                    min_z = v;
                }
                if v > max_z {
                    max_z = v;
                }
            } else {
                *slot = f32::NAN;
            }
        }
    }

    Ok(LtMinZDownsampleStats {
        out_rows: out_rows as u32,
        out_cols: out_cols as u32,
        valid_count,
        has_valid: u32::from(valid_count > 0),
        min_z: if valid_count > 0 { min_z } else { f32::NAN },
        max_z: if valid_count > 0 { max_z } else { f32::NAN },
    })
}

pub trait OccupancyCell: Copy {
    /// Branchlessly encodes cell state as `(state_bits, is_valid)` where
    /// `state_bits`: `0` = free (`0`), `1` = unknown (`-1`), `2` = occupied (`100`).
    fn classify_bits(self) -> (u8, u8);
}

impl OccupancyCell for i8 {
    #[inline]
    fn classify_bits(self) -> (u8, u8) {
        let is_zero = u8::from(self == 0);
        let is_unk = u8::from(self == -1);
        let is_occ = u8::from(self == 100);
        ((is_occ << 1) | is_unk, is_zero | is_unk | is_occ)
    }
}

impl OccupancyCell for f32 {
    #[inline]
    fn classify_bits(self) -> (u8, u8) {
        let is_zero = u8::from(self == 0.0);
        let is_unk = u8::from(self == -1.0);
        let is_occ = u8::from(self == 100.0);
        ((is_occ << 1) | is_unk, is_zero | is_unk | is_occ)
    }
}

impl OccupancyCell for f64 {
    #[inline]
    fn classify_bits(self) -> (u8, u8) {
        let is_zero = u8::from(self == 0.0);
        let is_unk = u8::from(self == -1.0);
        let is_occ = u8::from(self == 100.0);
        ((is_occ << 1) | is_unk, is_zero | is_unk | is_occ)
    }
}

/// Validates every cell is strictly in `{-1, 0, 100}` and coarsens to `<= max_cells`
/// without promoting unknown or partial edge blocks to free space.
pub fn downsample_occupancy_grid<T: OccupancyCell>(
    src: &[T],
    rows: usize,
    cols: usize,
    max_cells: u32,
    out: &mut [i8],
) -> Result<LtOccupancyGridSummary, i32> {
    if rows == 0 || cols == 0 || max_cells == 0 {
        return Err(-3);
    }
    let src_len = rows.checked_mul(cols).ok_or(-4)?;
    if src.len() < src_len {
        return Err(-9);
    }
    let factor_u32 = grid_downsample_factor(rows as u32, cols as u32, max_cells);
    let factor = factor_u32 as usize;
    let out_rows = rows.div_ceil(factor);
    let out_cols = cols.div_ceil(factor);
    let out_len = out_rows.checked_mul(out_cols).ok_or(-4)?;
    if out.len() < out_len {
        return Err(-10);
    }

    const DECODE: [i8; 4] = [0, -1, 100, 100];
    let out_slice = &mut out[..out_len];
    let mut counts = [0u32; 4];

    if factor == 1 {
        let mut valid = 1u8;
        for (dst, &raw) in out_slice.iter_mut().zip(&src[..src_len]) {
            let (st, ok) = raw.classify_bits();
            valid &= ok;
            let idx = (st & 3) as usize;
            counts[idx] += 1;
            *dst = DECODE[idx];
        }
        if valid == 0 {
            return Err(-5);
        }
    } else {
        // Branchless 2-bit lattice in out_slice: bit0=saw_unknown/partial_edge, bit1=saw_occupied.
        out_slice.fill(0i8);
        if rows % factor != 0 {
            let last_start = (out_rows - 1) * out_cols;
            out_slice[last_start..out_len].fill(1i8);
        }
        if cols % factor != 0 {
            for or in 0..out_rows {
                out_slice[or * out_cols + (out_cols - 1)] = 1i8;
            }
        }

        let mut valid = 1u8;
        for r in 0..rows {
            let or = r / factor;
            let src_row = &src[r * cols..(r + 1) * cols];
            let out_row = &mut out_slice[or * out_cols..(or + 1) * out_cols];
            for (oc, dst) in out_row.iter_mut().enumerate() {
                let c0 = oc * factor;
                let c1 = (c0 + factor).min(cols);
                let mut state = *dst as u8;
                for &raw in &src_row[c0..c1] {
                    let (st, ok) = raw.classify_bits();
                    valid &= ok;
                    state |= st;
                }
                *dst = state as i8;
            }
            if valid == 0 {
                return Err(-5);
            }
        }

        for slot in out_slice.iter_mut() {
            let idx = ((*slot as u8) & 3) as usize;
            counts[idx] += 1;
            *slot = DECODE[idx];
        }
    }

    Ok(LtOccupancyGridSummary {
        out_rows: out_rows as u32,
        out_cols: out_cols as u32,
        factor: factor_u32,
        unknown_count: counts[1],
        free_count: counts[0],
        occupied_count: counts[2] + counts[3],
    })
}

fn compute_fallback_color_idx(label_mod_360: usize) -> [u8; 3] {
    let hue = (((label_mod_360 * 47) % 360) as f64) / 360.0;
    let x = (1.0 - ((hue * 6.0) % 2.0 - 1.0).abs()) * 0.75;
    let (r, g, b) = if hue < 1.0 / 6.0 {
        (0.75, x, 0.18)
    } else if hue < 2.0 / 6.0 {
        (x, 0.75, 0.18)
    } else if hue < 3.0 / 6.0 {
        (0.18, 0.75, x)
    } else if hue < 4.0 / 6.0 {
        (0.18, x, 0.75)
    } else if hue < 5.0 / 6.0 {
        (x, 0.18, 0.75)
    } else {
        (0.75, 0.18, x)
    };
    [(r * 255.0) as u8, (g * 255.0) as u8, (b * 255.0) as u8]
}

fn fallback_color_lut() -> &'static [[u8; 3]; 360] {
    static LUT: OnceLock<[[u8; 3]; 360]> = OnceLock::new();
    LUT.get_or_init(|| {
        let mut table = [[0u8; 3]; 360];
        for (i, slot) in table.iter_mut().enumerate() {
            *slot = compute_fallback_color_idx(i);
        }
        table
    })
}

fn fallback_color_lut_u32() -> &'static [u32; 512] {
    static LUT: OnceLock<[u32; 512]> = OnceLock::new();
    LUT.get_or_init(|| {
        let mut table = [0u32; 512];
        for i in 0..360 {
            let [r, g, b] = compute_fallback_color_idx(i);
            table[i] = (r as u32) | ((g as u32) << 8) | ((b as u32) << 16);
        }
        table
    })
}

#[inline(always)]
fn write_4_rgb_packed(dst12: &mut [u8], c0: u32, c1: u32, c2: u32, c3: u32) {
    let w0 = (c0 as u64) | ((c1 as u64) << 24) | ((c2 as u64) << 48);
    let w1 = (c2 >> 16) | (c3 << 8);
    dst12[0..8].copy_from_slice(&w0.to_le_bytes());
    dst12[8..12].copy_from_slice(&w1.to_le_bytes());
}

#[inline(always)]
fn write_1_rgb_packed(dst3: &mut [u8], c: u32) {
    dst3[0] = c as u8;
    dst3[1] = (c >> 8) as u8;
    dst3[2] = (c >> 16) as u8;
}

#[inline]
fn fallback_idx(label: i32) -> usize {
    if (label as u32) < 360 {
        label as usize
    } else if label >= 0 {
        ((label as u32) % 360) as usize
    } else {
        (label as i64).rem_euclid(360) as usize
    }
}

#[inline]
pub fn fallback_label_color(label: i32) -> [u8; 3] {
    fallback_color_lut()[fallback_idx(label)]
}

/// Maps `labels` to contiguous `(N, 3)` RGB bytes using `palette_labels` / `palette_rgb`
/// overrides with deterministic 360-entry fallback coloring.
pub fn map_semantic_colors_i32(
    labels: &[i32],
    palette_labels: &[i32],
    palette_rgb: &[u8],
    out_rgb: &mut [u8],
) -> Result<(), i32> {
    let n = labels.len();
    let expected_out = n.checked_mul(3).ok_or(-4)?;
    if out_rgb.len() < expected_out {
        return Err(-10);
    }
    let expected_pal = palette_labels.len().checked_mul(3).ok_or(-4)?;
    if palette_rgb.len() < expected_pal {
        return Err(-9);
    }

    let fb32 = fallback_color_lut_u32();
    let dst = &mut out_rgb[..expected_out];
    let n4 = n / 4;

    if palette_labels.is_empty() {
        for (lbl4, dst12) in labels[..n4 * 4]
            .chunks_exact(4)
            .zip(dst[..n4 * 12].chunks_exact_mut(12))
        {
            let (u0, u1, u2, u3) = (
                lbl4[0] as u32,
                lbl4[1] as u32,
                lbl4[2] as u32,
                lbl4[3] as u32,
            );
            let (c0, c1, c2, c3) = if (u0 | u1 | u2 | u3) < 256
                || u0.max(u1).max(u2).max(u3) < 360
            {
                (
                    fb32[(u0 as usize) & 511],
                    fb32[(u1 as usize) & 511],
                    fb32[(u2 as usize) & 511],
                    fb32[(u3 as usize) & 511],
                )
            } else {
                (
                    fb32[fallback_idx(lbl4[0])],
                    fb32[fallback_idx(lbl4[1])],
                    fb32[fallback_idx(lbl4[2])],
                    fb32[fallback_idx(lbl4[3])],
                )
            };
            write_4_rgb_packed(dst12, c0, c1, c2, c3);
        }
        for (&lbl, rgb_out) in labels[n4 * 4..].iter().zip(dst[n4 * 12..].chunks_exact_mut(3)) {
            write_1_rgb_packed(rgb_out, fb32[fallback_idx(lbl)]);
        }
        return Ok(());
    }

    // Fast path: merge palette overrides and fallback colors into one branchless L1 table.
    let mut min_pal = palette_labels[0];
    let mut max_pal = palette_labels[0];
    for &k in &palette_labels[1..] {
        if k < min_pal {
            min_pal = k;
        }
        if k > max_pal {
            max_pal = k;
        }
    }
    let ext_lo = (min_pal.min(0)) as i64;
    let ext_hi = (max_pal.max(359)) as i64;
    let ext_span = ext_hi - ext_lo;
    let pal_span = (max_pal as i64) - (min_pal as i64);

    if ext_span <= 511 {
        // Stack-allocated 512-entry power-of-2 table: zero heap alloc and zero bounds checks.
        let lo_i32 = ext_lo as i32;
        let table_len = (ext_span as usize) + 1;
        let mut table = [0u32; 512];
        for (i, slot) in table[..table_len].iter_mut().enumerate() {
            let k = lo_i32.wrapping_add(i as i32);
            *slot = fb32[fallback_idx(k)];
        }
        for (&k, rgb) in palette_labels.iter().zip(palette_rgb.chunks_exact(3)) {
            let idx = k.wrapping_sub(lo_i32) as u32 as usize;
            let slot = &mut table[idx & 511];
            if (*slot & 0x0100_0000) == 0 {
                *slot = (rgb[0] as u32)
                    | ((rgb[1] as u32) << 8)
                    | ((rgb[2] as u32) << 16)
                    | 0x0100_0000;
            }
        }
        for slot in &mut table[..table_len] {
            *slot &= 0x00ff_ffff;
        }
        let table_len_u32 = table_len as u32;
        for (lbl4, dst12) in labels[..n4 * 4]
            .chunks_exact(4)
            .zip(dst[..n4 * 12].chunks_exact_mut(12))
        {
            let (l0, l1, l2, l3) = (lbl4[0], lbl4[1], lbl4[2], lbl4[3]);
            let o0 = l0.wrapping_sub(lo_i32) as u32;
            let o1 = l1.wrapping_sub(lo_i32) as u32;
            let o2 = l2.wrapping_sub(lo_i32) as u32;
            let o3 = l3.wrapping_sub(lo_i32) as u32;
            let (c0, c1, c2, c3) = if (o0 | o1 | o2 | o3) < 256
                || o0.max(o1).max(o2).max(o3) < table_len_u32
            {
                (
                    table[(o0 as usize) & 511],
                    table[(o1 as usize) & 511],
                    table[(o2 as usize) & 511],
                    table[(o3 as usize) & 511],
                )
            } else {
                (
                    if o0 < table_len_u32 { table[(o0 as usize) & 511] } else { fb32[fallback_idx(l0)] },
                    if o1 < table_len_u32 { table[(o1 as usize) & 511] } else { fb32[fallback_idx(l1)] },
                    if o2 < table_len_u32 { table[(o2 as usize) & 511] } else { fb32[fallback_idx(l2)] },
                    if o3 < table_len_u32 { table[(o3 as usize) & 511] } else { fb32[fallback_idx(l3)] },
                )
            };
            write_4_rgb_packed(dst12, c0, c1, c2, c3);
        }
        for (&lbl, rgb_out) in labels[n4 * 4..].iter().zip(dst[n4 * 12..].chunks_exact_mut(3)) {
            let o = lbl.wrapping_sub(lo_i32) as u32;
            let c = if o < table_len_u32 {
                table[(o as usize) & 511]
            } else {
                fb32[fallback_idx(lbl)]
            };
            write_1_rgb_packed(rgb_out, c);
        }
    } else if ext_span <= 4095 || pal_span <= 4095 {
        let (lo, table_len) = if ext_span <= 4095 {
            (ext_lo, (ext_span as usize) + 1)
        } else {
            (min_pal as i64, (pal_span as usize) + 1)
        };
        let mut table = vec![0u32; table_len];
        for (i, slot) in table.iter_mut().enumerate() {
            let k = (lo + i as i64) as i32;
            *slot = fb32[fallback_idx(k)];
        }
        for (&k, rgb) in palette_labels.iter().zip(palette_rgb.chunks_exact(3)) {
            let slot = &mut table[((k as i64) - lo) as usize];
            if (*slot & 0x0100_0000) == 0 {
                *slot = (rgb[0] as u32)
                    | ((rgb[1] as u32) << 8)
                    | ((rgb[2] as u32) << 16)
                    | 0x0100_0000;
            }
        }
        for slot in &mut table {
            *slot &= 0x00ff_ffff;
        }
        let table_len_u64 = table_len as u64;
        for (lbl4, dst12) in labels[..n4 * 4]
            .chunks_exact(4)
            .zip(dst[..n4 * 12].chunks_exact_mut(12))
        {
            let (l0, l1, l2, l3) = (lbl4[0], lbl4[1], lbl4[2], lbl4[3]);
            let o0 = (l0 as i64).wrapping_sub(lo) as u64;
            let o1 = (l1 as i64).wrapping_sub(lo) as u64;
            let o2 = (l2 as i64).wrapping_sub(lo) as u64;
            let o3 = (l3 as i64).wrapping_sub(lo) as u64;
            let (c0, c1, c2, c3) = if o0.max(o1).max(o2).max(o3) < table_len_u64 {
                (
                    table[o0 as usize],
                    table[o1 as usize],
                    table[o2 as usize],
                    table[o3 as usize],
                )
            } else {
                (
                    if o0 < table_len_u64 { table[o0 as usize] } else { fb32[fallback_idx(l0)] },
                    if o1 < table_len_u64 { table[o1 as usize] } else { fb32[fallback_idx(l1)] },
                    if o2 < table_len_u64 { table[o2 as usize] } else { fb32[fallback_idx(l2)] },
                    if o3 < table_len_u64 { table[o3 as usize] } else { fb32[fallback_idx(l3)] },
                )
            };
            write_4_rgb_packed(dst12, c0, c1, c2, c3);
        }
        for (&lbl, rgb_out) in labels[n4 * 4..].iter().zip(dst[n4 * 12..].chunks_exact_mut(3)) {
            let o = (lbl as i64).wrapping_sub(lo) as u64;
            let c = if o < table_len_u64 {
                table[o as usize]
            } else {
                fb32[fallback_idx(lbl)]
            };
            write_1_rgb_packed(rgb_out, c);
        }
    } else {
        let mut map: FastI32Map<u32> =
            FastI32Map::with_capacity_and_hasher(palette_labels.len(), Default::default());
        for (&k, rgb) in palette_labels.iter().zip(palette_rgb.chunks_exact(3)) {
            let packed = (rgb[0] as u32) | ((rgb[1] as u32) << 8) | ((rgb[2] as u32) << 16);
            map.entry(k).or_insert(packed);
        }
        for (lbl4, dst12) in labels[..n4 * 4]
            .chunks_exact(4)
            .zip(dst[..n4 * 12].chunks_exact_mut(12))
        {
            let c0 = map.get(&lbl4[0]).copied().unwrap_or_else(|| fb32[fallback_idx(lbl4[0])]);
            let c1 = map.get(&lbl4[1]).copied().unwrap_or_else(|| fb32[fallback_idx(lbl4[1])]);
            let c2 = map.get(&lbl4[2]).copied().unwrap_or_else(|| fb32[fallback_idx(lbl4[2])]);
            let c3 = map.get(&lbl4[3]).copied().unwrap_or_else(|| fb32[fallback_idx(lbl4[3])]);
            write_4_rgb_packed(dst12, c0, c1, c2, c3);
        }
        for (&lbl, rgb_out) in labels[n4 * 4..].iter().zip(dst[n4 * 12..].chunks_exact_mut(3)) {
            let c = map.get(&lbl).copied().unwrap_or_else(|| fb32[fallback_idx(lbl)]);
            write_1_rgb_packed(rgb_out, c);
        }
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grid_factor_matches_budget() {
        assert_eq!(grid_downsample_factor(256, 512, 131_072), 1);
        assert_eq!(grid_downsample_factor(513, 513, 131_072), 2);
        assert_eq!(grid_downsample_factor(1000, 1000, 131_072), 3);
    }

    #[test]
    fn min_z_downsample_handles_nonfinite_blocks() {
        let src = [
            2.0f32,
            f32::NAN,
            f32::INFINITY,
            f32::NEG_INFINITY,
            -7.0,
            5.0,
            f32::NAN,
            f32::NAN,
            1.5,
            3.0,
            4.0,
            -0.5,
        ];
        let mut out = [0.0f32; 4];
        let stats = downsample_min_observed_z_f32(&src, 3, 4, 2, &mut out).unwrap();
        assert_eq!(stats.out_rows, 2);
        assert_eq!(stats.out_cols, 2);
        assert_eq!(stats.valid_count, 3);
        assert_eq!(stats.has_valid, 1);
        assert_eq!(out[0], -7.0);
        assert!(out[1].is_nan());
        assert_eq!(out[2], 1.5);
        assert_eq!(out[3], -0.5);
        assert_eq!(stats.min_z, -7.0);
        assert_eq!(stats.max_z, 1.5);
    }

    #[test]
    fn occupancy_preserves_unknown_edges_and_rejects_invalid_values() {
        let mut grid = vec![0.0f32; 5 * 5];
        grid[0] = 100.0;
        grid[5] = -1.0;
        grid[2] = -1.0;
        grid[24] = 100.0;
        let mut out = vec![0i8; 9];
        // max_cells = 9 forces factor = 2 on 5x5 -> 3x3 with partial bottom/right edge blocks.
        let summary = downsample_occupancy_grid(&grid, 5, 5, 9, &mut out).unwrap();
        assert_eq!(summary.factor, 2);
        assert_eq!((summary.out_rows, summary.out_cols), (3, 3));
        assert_eq!(out[0], 100);
        assert_eq!(out[1], -1);
        assert_eq!(out[2], -1);
        assert_eq!(out[3], 0);
        assert_eq!(out[4], 0);
        assert_eq!(out[5], -1);
        assert_eq!(out[6], -1);
        assert_eq!(out[7], -1);
        assert_eq!(out[8], 100);
        assert_eq!(
            (
                summary.unknown_count,
                summary.free_count,
                summary.occupied_count
            ),
            (5, 2, 2)
        );

        let bad = [0.0f32, 1.0, 100.0, -1.0];
        let mut bad_out = [0i8; 4];
        assert_eq!(downsample_occupancy_grid(&bad, 2, 2, 16, &mut bad_out), Err(-5));
    }

    #[test]
    fn semantic_colors_overrides_and_negative_labels() {
        let labels = [-1, 0, 1, 2, 360, 70_000];
        let pal_labels = [1, 2, -1];
        let pal_rgb = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0xaa, 0xbb, 0xcc];
        let mut out = [0u8; 18];
        map_semantic_colors_i32(&labels, &pal_labels, &pal_rgb, &mut out).unwrap();
        assert_eq!(&out[0..3], &[0xaa, 0xbb, 0xcc]);
        assert_eq!(&out[3..6], &fallback_label_color(0));
        assert_eq!(&out[6..9], &[0x11, 0x22, 0x33]);
        assert_eq!(&out[9..12], &[0x44, 0x55, 0x66]);
        assert_eq!(&out[12..15], &fallback_label_color(0));
        assert_eq!(&out[15..18], &fallback_label_color(70_000));
    }
}
