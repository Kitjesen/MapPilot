//! Single-pass appearance feature extraction (dominant colour, Lab histogram, Sobel+Lab patches).

use std::cmp::Ordering;
use std::sync::OnceLock;

#[cfg(feature = "extension-module")]
use pyo3::buffer::{ElementType, PyUntypedBuffer};
#[cfg(feature = "extension-module")]
use pyo3::exceptions::PyValueError;
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;

use crate::image_ops::{bgr_to_gray_u8, reflect_101, BytePixelSource};
#[cfg(feature = "extension-module")]
use crate::py_array::{make_f32_array1, make_f32_array2, mask_u8_buffer, read_u8_vec};

static SRGB_LUT: OnceLock<[f32; 256]> = OnceLock::new();
static LAB_CBRT_LUT: OnceLock<[f32; 4098]> = OnceLock::new();
const LAB_LUT_MAX: f32 = 1.05;
const LAB_LUT_INV_STEP: f32 = 4096.0 / LAB_LUT_MAX;

#[inline]
fn srgb_to_linear_lut() -> &'static [f32; 256] {
    SRGB_LUT.get_or_init(|| {
        let mut lut = [0.0_f32; 256];
        for (i, slot) in lut.iter_mut().enumerate() {
            let u = (i as f32) / 255.0;
            *slot = if u <= 0.04045 {
                u / 12.92
            } else {
                ((u + 0.055) / 1.055).powf(2.4)
            };
        }
        lut
    })
}

#[inline]
fn cbrt_lut_table() -> &'static [f32; 4098] {
    LAB_CBRT_LUT.get_or_init(|| {
        let mut lut = [0.0_f32; 4098];
        let step = (LAB_LUT_MAX as f64) / 4096.0;
        for (i, slot) in lut.iter_mut().enumerate() {
            let t = (i as f64) * step;
            *slot = t.cbrt() as f32;
        }
        lut
    })
}

#[inline(always)]
fn lab_f_fast(t: f32, cbrt_lut: &[f32; 4098]) -> f32 {
    if t > 0.008856 {
        if t < LAB_LUT_MAX {
            let scaled = t * LAB_LUT_INV_STEP;
            let idx = scaled as usize;
            let frac = scaled - (idx as f32);
            let v0 = cbrt_lut[idx];
            v0 + frac * (cbrt_lut[idx + 1] - v0)
        } else {
            t.cbrt()
        }
    } else {
        7.787 * t + (16.0 / 116.0)
    }
}

#[inline(always)]
fn bgr_to_lab_u8(b: u8, g: u8, r: u8, lut: &[f32; 256], cbrt_lut: &[f32; 4098]) -> [u8; 3] {
    let rf = lut[r as usize];
    let gf = lut[g as usize];
    let bf = lut[b as usize];

    let x = (0.412453 * rf + 0.357580 * gf + 0.180423 * bf) / 0.950456;
    let y = 0.212671 * rf + 0.715160 * gf + 0.072169 * bf;
    let z = (0.019334 * rf + 0.119193 * gf + 0.950227 * bf) / 1.088754;

    let fx = lab_f_fast(x, cbrt_lut);
    let fy = lab_f_fast(y, cbrt_lut);
    let fz = lab_f_fast(z, cbrt_lut);

    let l_val = if y > 0.008856 {
        116.0 * fy - 16.0
    } else {
        903.3 * y
    };
    let a_val = 500.0 * (fx - fy);
    let b_val = 200.0 * (fy - fz);

    let l_u8 = (l_val * (255.0 / 100.0)).round_ties_even().clamp(0.0, 255.0) as u8;
    let a_u8 = (a_val + 128.0).round_ties_even().clamp(0.0, 255.0) as u8;
    let b_u8 = (b_val + 128.0).round_ties_even().clamp(0.0, 255.0) as u8;
    [l_u8, a_u8, b_u8]
}

pub(crate) trait DepthPixelSource {
    fn depth_m(&self, idx: usize) -> f32;
}

impl DepthPixelSource for [f32] {
    #[inline(always)]
    fn depth_m(&self, idx: usize) -> f32 {
        self[idx]
    }
}

#[cfg(feature = "extension-module")]
struct PyDepthF32<'a>(&'a [pyo3::buffer::ReadOnlyCell<f32>], f32);

#[cfg(feature = "extension-module")]
impl DepthPixelSource for PyDepthF32<'_> {
    #[inline(always)]
    fn depth_m(&self, idx: usize) -> f32 {
        self.0[idx].get() * self.1
    }
}

#[cfg(feature = "extension-module")]
struct PyDepthU16<'a>(&'a [pyo3::buffer::ReadOnlyCell<u16>], f32);

#[cfg(feature = "extension-module")]
impl DepthPixelSource for PyDepthU16<'_> {
    #[inline(always)]
    fn depth_m(&self, idx: usize) -> f32 {
        (self.0[idx].get() as f32) * self.1
    }
}

#[cfg(feature = "extension-module")]
struct PyDepthF64<'a>(&'a [pyo3::buffer::ReadOnlyCell<f64>], f64);

#[cfg(feature = "extension-module")]
impl DepthPixelSource for PyDepthF64<'_> {
    #[inline(always)]
    fn depth_m(&self, idx: usize) -> f32 {
        (self.0[idx].get() * self.1) as f32
    }
}

#[inline]
fn percentile_pos(n: usize, pct: f64) -> (usize, usize, f64) {
    let pos = (pct.clamp(0.0, 100.0) / 100.0) * ((n - 1) as f64);
    let lo = pos.floor() as usize;
    let hi = pos.ceil() as usize;
    (lo, hi, pos - (lo as f64))
}

#[inline]
fn median_u8(vals: &mut [u8]) -> f64 {
    let n = vals.len();
    if n == 0 {
        return 0.0;
    }
    let (lower, mid, _) = vals.select_nth_unstable(n / 2);
    if n % 2 == 1 {
        *mid as f64
    } else {
        let m_lo = *lower.iter().max().unwrap_or(mid);
        0.5 * ((m_lo as f64) + (*mid as f64))
    }
}

fn fill_center_fallback(mask: &mut [u8], h: usize, w: usize) -> usize {
    mask.fill(0);
    let y0 = (0.15 * h as f64).round_ties_even() as usize;
    let y1 = ((0.85 * h as f64).round_ties_even() as usize).max(1).min(h);
    let x0 = (0.15 * w as f64).round_ties_even() as usize;
    let x1 = ((0.85 * w as f64).round_ties_even() as usize).max(1).min(w);
    if y1 <= y0 || x1 <= x0 {
        return 0;
    }
    for y in y0..y1 {
        mask[y * w + x0..y * w + x1].fill(1);
    }
    (y1 - y0) * (x1 - x0)
}

/// Compute `depth_foreground_mask` matching `identity.py:depth_foreground_mask` in O(N).
pub(crate) fn compute_roi_fg_mask<D: DepthPixelSource + ?Sized>(
    depth: &D,
    frame_w: usize,
    x0: usize,
    y0: usize,
    roi_h: usize,
    roi_w: usize,
) -> (Vec<u8>, usize) {
    let n_pix = roi_h * roi_w;
    let mut mask = vec![0_u8; n_pix];
    let mut vals: Vec<f32> = Vec::with_capacity(n_pix);
    for ry in 0..roi_h {
        let base = (y0 + ry) * frame_w + x0;
        let m_off = ry * roi_w;
        for rx in 0..roi_w {
            let d = depth.depth_m(base + rx);
            if d.is_finite() && (0.15..=20.0).contains(&d) {
                vals.push(d);
                mask[m_off + rx] = 1;
            }
        }
    }
    let n_valid = vals.len();
    if n_valid < 5 {
        let cnt = fill_center_fallback(&mut mask, roi_h, roi_w);
        return (mask, cnt);
    }

    let (lo75, hi75, frac75) = percentile_pos(n_valid, 75.0);
    let (left75, mid75, right75) = vals.select_nth_unstable_by(lo75, f32::total_cmp);
    let v_lo75 = *mid75 as f64;
    let v_hi75 = if hi75 == lo75 {
        v_lo75
    } else {
        right75.iter().copied().fold(f32::INFINITY, f32::min) as f64
    };
    let p75 = v_lo75 + frac75 * (v_hi75 - v_lo75);

    let (lo20, hi20, frac20) = percentile_pos(n_valid, 20.0);
    let (left20, mid20, right20) = left75.select_nth_unstable_by(lo20, f32::total_cmp);
    let v_lo20 = *mid20 as f64;
    let v_hi20 = if hi20 == lo20 {
        v_lo20
    } else if hi20 >= lo75 {
        v_lo75
    } else {
        right20.iter().copied().fold(f32::INFINITY, f32::min) as f64
    };
    let p20 = v_lo20 + frac20 * (v_hi20 - v_lo20);

    let (lo15, hi15, frac15) = percentile_pos(n_valid, 15.0);
    let (left15, mid15, right15) = left20.select_nth_unstable_by(lo15, f32::total_cmp);
    let v_lo15 = *mid15 as f64;
    let v_hi15 = if hi15 == lo15 {
        v_lo15
    } else if hi15 >= lo20 {
        v_lo20
    } else {
        right15.iter().copied().fold(f32::INFINITY, f32::min) as f64
    };
    let p15 = v_lo15 + frac15 * (v_hi15 - v_lo15);

    let cutoff = if (p75 - p20) > 0.70 {
        (p15 + 0.60) as f32
    } else {
        let (lo10, hi10, frac10) = percentile_pos(n_valid, 10.0);
        let (_, mid10, right10) = left15.select_nth_unstable_by(lo10, f32::total_cmp);
        let v_lo10 = *mid10 as f64;
        let v_hi10 = if hi10 == lo10 {
            v_lo10
        } else if hi10 >= lo15 {
            v_lo15
        } else {
            right10.iter().copied().fold(f32::INFINITY, f32::min) as f64
        };
        let p10 = v_lo10 + frac10 * (v_hi10 - v_lo10);
        if (p75 - p10) > 0.70 {
            (p10 + 0.60) as f32
        } else {
            (p75 + 0.60) as f32
        }
    };

    let mut fg_cnt = 0usize;
    for ry in 0..roi_h {
        let base = (y0 + ry) * frame_w + x0;
        let m_off = ry * roi_w;
        for rx in 0..roi_w {
            if mask[m_off + rx] != 0 {
                if depth.depth_m(base + rx) <= cutoff {
                    fg_cnt += 1;
                } else {
                    mask[m_off + rx] = 0;
                }
            }
        }
    }
    if fg_cnt < 9 {
        let cnt = fill_center_fallback(&mut mask, roi_h, roi_w);
        return (mask, cnt);
    }
    (mask, fg_cnt)
}

pub(crate) fn dominant_colour_core<S: BytePixelSource + ?Sized>(
    bgr: &S,
    frame_w: usize,
    x0: usize,
    y0: usize,
    roi_h: usize,
    roi_w: usize,
) -> String {
    let dx = roi_w / 3;
    let dy = roi_h / 3;
    let sx0 = dx;
    let sx1 = roi_w.saturating_sub(dx);
    let sy0 = dy;
    let sy1 = roi_h.saturating_sub(dy);
    if sy1 <= sy0 || sx1 <= sx0 {
        return String::new();
    }
    let step_y = (dy / 5).max(1);
    let step_x = (dx / 5).max(1);
    let est = ((sy1 - sy0) / step_y + 1) * ((sx1 - sx0) / step_x + 1);
    let mut bs = Vec::with_capacity(est);
    let mut gs = Vec::with_capacity(est);
    let mut rs = Vec::with_capacity(est);
    for ry in (sy0..sy1).step_by(step_y) {
        let row_base = (y0 + ry) * frame_w + x0;
        for rx in (sx0..sx1).step_by(step_x) {
            let p = (row_base + rx) * 3;
            bs.push(bgr.px_u8(p));
            gs.push(bgr.px_u8(p + 1));
            rs.push(bgr.px_u8(p + 2));
        }
    }
    if bs.is_empty() {
        return String::new();
    }
    let mb = median_u8(&mut bs);
    let mg = median_u8(&mut gs);
    let mr = median_u8(&mut rs);
    let sum = mb + mg + mr;
    let ch = [mb, mg, mr];
    let (best_idx, &best_val) = ch
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.partial_cmp(b.1).unwrap_or(Ordering::Equal))
        .unwrap();
    if best_val * 2.0 > sum {
        match best_idx {
            0 => "blue".to_owned(),
            1 => "green".to_owned(),
            _ => "red".to_owned(),
        }
    } else {
        String::new()
    }
}

/// Extract normalized Lab histogram (`3 * bins` floats) and optional `(K, 10)` patch descriptors
/// in a single BGR -> Lab + gray pass over `[x0..x1, y0..y1]`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn extract_roi_features_core<S: BytePixelSource + ?Sized>(
    bgr: &S,
    frame_w: usize,
    x0: usize,
    y0: usize,
    roi_h: usize,
    roi_w: usize,
    fg_mask: Option<(&[u8], usize)>,
    grid: usize,
    bins: usize,
) -> (Vec<f32>, Option<(usize, Vec<f32>)>) {
    let lut = srgb_to_linear_lut();
    let cbrt_lut = cbrt_lut_table();
    let n_pix = roi_h * roi_w;

    let fb_storage: Vec<u8>;
    let fb_cnt: usize;
    let (hist_mask, hist_cnt): (&[u8], usize) = match fg_mask {
        Some((m, cnt)) if cnt >= 4 => (m, cnt),
        _ => {
            let mut m = vec![0_u8; n_pix];
            fb_cnt = fill_center_fallback(&mut m, roi_h, roi_w);
            fb_storage = m;
            (&fb_storage, fb_cnt)
        }
    };

    let want_patches = grid >= 1 && roi_h >= grid && roi_w >= grid;
    let pfb_storage: Vec<u8>;
    let pfb_cnt: usize;
    let (patch_mask, patch_cnt): (&[u8], usize) = if !want_patches {
        (&[], 0)
    } else {
        match fg_mask {
            Some((m, cnt)) if cnt >= 16 => (m, cnt),
            _ => {
                if fg_mask.is_none() && hist_cnt >= 16 {
                    (hist_mask, hist_cnt)
                } else {
                    let mut m = vec![0_u8; n_pix];
                    pfb_cnt = fill_center_fallback(&mut m, roi_h, roi_w);
                    pfb_storage = m;
                    (&pfb_storage, pfb_cnt)
                }
            }
        }
    };
    let compute_patches = want_patches && patch_cnt >= 16;

    let mut lab = if compute_patches { vec![0_u8; n_pix * 3] } else { Vec::new() };
    let mut gray = if compute_patches { vec![0_u8; n_pix] } else { Vec::new() };
    let hist_len = 3 * bins.max(1);
    let mut hist = vec![0.0_f32; hist_len];
    let mut counts = vec![0_u32; hist_len];
    let bins_scale = (bins as f32) / 256.0;
    let fast_16 = bins == 16;

    let mut sum_c = [0.0_f64; 3];
    let mut sum2_c = [0.0_f64; 3];
    let mut by0 = roi_h;
    let mut by1 = 0usize;
    let mut bx0 = roi_w;
    let mut bx1 = 0usize;

    for ry in 0..roi_h {
        let src_row = (y0 + ry) * frame_w + x0;
        let dst_row = ry * roi_w;
        for rx in 0..roi_w {
            let idx = dst_row + rx;
            let hm = hist_mask[idx] != 0;
            let pm = compute_patches && patch_mask[idx] != 0;
            let p = (src_row + rx) * 3;
            let b = bgr.px_u8(p);
            let g = bgr.px_u8(p + 1);
            let r = bgr.px_u8(p + 2);
            if compute_patches {
                gray[idx] = bgr_to_gray_u8(b, g, r);
            }
            if hm || pm {
                let l = bgr_to_lab_u8(b, g, r, lut, cbrt_lut);
                if hm && bins > 0 {
                    if fast_16 {
                        counts[(l[0] >> 4) as usize] += 1;
                        counts[16 + (l[1] >> 4) as usize] += 1;
                        counts[32 + (l[2] >> 4) as usize] += 1;
                    } else {
                        for ch in 0..3 {
                            let bin = (((l[ch] as f32) * bins_scale) as usize).min(bins - 1);
                            counts[ch * bins + bin] += 1;
                        }
                    }
                }
                if pm {
                    let lp = idx * 3;
                    lab[lp] = l[0];
                    lab[lp + 1] = l[1];
                    lab[lp + 2] = l[2];
                    for ch in 0..3 {
                        let v = l[ch] as f64;
                        sum_c[ch] += v;
                        sum2_c[ch] += v * v;
                    }
                    by0 = by0.min(ry);
                    by1 = by1.max(ry + 1);
                    bx0 = bx0.min(rx);
                    bx1 = bx1.max(rx + 1);
                }
            }
        }
    }

    if hist_cnt > 0 && bins > 0 {
        let mut total = 0.0_f32;
        for ch in 0..3 {
            let off = ch * bins;
            let ch_sum: u32 = counts[off..off + bins].iter().sum();
            if ch_sum > 0 {
                let inv = 1.0_f32 / (3.0_f32 * ch_sum as f32);
                for k in 0..bins {
                    let v = (counts[off + k] as f32) * inv;
                    hist[off + k] = v;
                    total += v;
                }
            }
        }
        if total > 0.0 {
            let inv_t = 1.0_f32 / total;
            for v in &mut hist {
                *v *= inv_t;
            }
        }
    }

    if !compute_patches {
        return (hist, None);
    }

    let cnt_f = patch_cnt as f64;
    let mut crop_mean = [0.0_f32; 3];
    let mut max_std = 0.0_f64;
    for ch in 0..3 {
        let mean = sum_c[ch] / cnt_f;
        let var = (sum2_c[ch] / cnt_f - mean * mean).max(0.0);
        max_std = max_std.max(var.sqrt());
        crop_mean[ch] = mean as f32;
    }
    if max_std < 2.0 || (by1 - by0) < grid || (bx1 - bx0) < grid {
        return (hist, None);
    }

    // 3x3 Sobel on gray (`BORDER_REFLECT_101`), gradient magnitude and branchless 4 orientation bins.
    // tan(22.5 deg) = sqrt(2) - 1, tan(67.5 deg) = sqrt(2) + 1.
    const TAN22_5: f32 = 0.41421356;
    const TAN67_5: f32 = 2.4142137;
    let mut mag = vec![0.0_f32; n_pix];
    let mut bin_idx = vec![0_u8; n_pix];
    for ry in by0..by1 {
        let ym1 = reflect_101(ry as isize - 1, roi_h) * roi_w;
        let y0r = ry * roi_w;
        let yp1 = reflect_101(ry as isize + 1, roi_h) * roi_w;
        for rx in bx0..bx1 {
            let idx = y0r + rx;
            if patch_mask[idx] == 0 {
                continue;
            }
            let xm1 = reflect_101(rx as isize - 1, roi_w);
            let xp1 = reflect_101(rx as isize + 1, roi_w);

            let p00 = gray[ym1 + xm1] as i32;
            let p01 = gray[ym1 + rx] as i32;
            let p02 = gray[ym1 + xp1] as i32;
            let p10 = gray[y0r + xm1] as i32;
            let p12 = gray[y0r + xp1] as i32;
            let p20 = gray[yp1 + xm1] as i32;
            let p21 = gray[yp1 + rx] as i32;
            let p22 = gray[yp1 + xp1] as i32;

            let gx = (-p00 + p02 - 2 * p10 + 2 * p12 - p20 + p22) as f32;
            let gy = (-p00 - 2 * p01 - p02 + p20 + 2 * p21 + p22) as f32;

            mag[idx] = gx.hypot(gy);
            let agx = gx.abs();
            let agy = gy.abs();
            bin_idx[idx] = if agy <= TAN22_5 * agx {
                0
            } else if agy >= TAN67_5 * agx {
                2
            } else if (gx >= 0.0) == (gy >= 0.0) {
                1
            } else {
                3
            };
        }
    }

    let mut row_edges = Vec::with_capacity(grid + 1);
    let mut col_edges = Vec::with_capacity(grid + 1);
    for i in 0..=grid {
        let r_edge = if i == grid {
            by1
        } else {
            (by0 as f64 + (i as f64) * ((by1 - by0) as f64) / (grid as f64)) as usize
        };
        let c_edge = if i == grid {
            bx1
        } else {
            (bx0 as f64 + (i as f64) * ((bx1 - bx0) as f64) / (grid as f64)) as usize
        };
        row_edges.push(r_edge);
        col_edges.push(c_edge);
    }

    let mut patches = Vec::with_capacity(grid * grid * 10);
    let mut n_patches = 0usize;
    for r in 0..grid {
        let r0 = row_edges[r];
        let r1 = row_edges[r + 1];
        if r1 <= r0 {
            continue;
        }
        for c in 0..grid {
            let c0 = col_edges[c];
            let c1 = col_edges[c + 1];
            if c1 <= c0 {
                continue;
            }
            let mut cell_cnt = 0usize;
            let mut cell_sum = [0.0_f64; 3];
            let mut oh = [0.0_f32; 4];
            for ry in r0..r1 {
                let row = ry * roi_w;
                for rx in c0..c1 {
                    let idx = row + rx;
                    if patch_mask[idx] != 0 {
                        cell_cnt += 1;
                        let p = idx * 3;
                        cell_sum[0] += lab[p] as f64;
                        cell_sum[1] += lab[p + 1] as f64;
                        cell_sum[2] += lab[p + 2] as f64;
                        oh[bin_idx[idx] as usize] += mag[idx];
                    }
                }
            }
            if cell_cnt < 4 {
                continue;
            }
            let n_cell = cell_cnt as f32;
            let cm0 = (cell_sum[0] as f32) / n_cell;
            let cm1 = (cell_sum[1] as f32) / n_cell;
            let cm2 = (cell_sum[2] as f32) / n_cell;

            let oh_sum = oh[0] + oh[1] + oh[2] + oh[3];
            if oh_sum > 1e-6 {
                let inv_o = 1.0_f32 / oh_sum;
                for v in &mut oh {
                    *v *= inv_o;
                }
            }
            let edge_strength = (oh_sum / (20.0_f32 * n_cell)).min(1.0_f32);

            let feat = [
                ((cm0 - 128.0) / 64.0).clamp(-2.0, 2.0),
                ((cm1 - 128.0) / 64.0).clamp(-2.0, 2.0),
                ((cm2 - 128.0) / 64.0).clamp(-2.0, 2.0),
                ((cm0 - crop_mean[0]) / 32.0).clamp(-2.0, 2.0),
                ((cm1 - crop_mean[1]) / 32.0).clamp(-2.0, 2.0),
                ((cm2 - crop_mean[2]) / 32.0).clamp(-2.0, 2.0),
                (oh[0] - 0.25) * 2.0 * edge_strength,
                (oh[1] - 0.25) * 2.0 * edge_strength,
                (oh[2] - 0.25) * 2.0 * edge_strength,
                (oh[3] - 0.25) * 2.0 * edge_strength,
            ];
            let sq: f32 = feat.iter().map(|&v| v * v).sum();
            let norm = sq.sqrt();
            if norm > 1e-6 {
                let inv_n = 1.0_f32 / norm;
                for v in feat {
                    patches.push(v * inv_n);
                }
                n_patches += 1;
            }
        }
    }

    if n_patches < 4 {
        (hist, None)
    } else {
        (hist, Some((n_patches, patches)))
    }
}

#[cfg(feature = "extension-module")]
fn box_clamped(box_xyxy: [i64; 4], h: usize, w: usize) -> Option<(usize, usize, usize, usize)> {
    let x0 = box_xyxy[0].max(0).min(w as i64) as usize;
    let y0 = box_xyxy[1].max(0).min(h as i64) as usize;
    let x1 = box_xyxy[2].max(0).min(w as i64) as usize;
    let y1 = box_xyxy[3].max(0).min(h as i64) as usize;
    if x1.saturating_sub(x0) < 4 || y1.saturating_sub(y0) < 4 {
        return None;
    }
    Some((x0, y0, x1 - x0, y1 - y0))
}

#[cfg(feature = "extension-module")]
fn process_boxes_with_depth<S: BytePixelSource + ?Sized, D: DepthPixelSource + ?Sized>(
    bgr: &S,
    depth: Option<(&D, usize)>,
    frame_h: usize,
    frame_w: usize,
    boxes: &[[i64; 4]],
    grid: usize,
    bins: usize,
) -> Vec<(String, Vec<f32>, Option<(usize, Vec<f32>)>)> {
    let mut out = Vec::with_capacity(boxes.len());
    for &b in boxes {
        let Some((x0, y0, roi_w, roi_h)) = box_clamped(b, frame_h, frame_w) else {
            out.push((String::new(), Vec::new(), None));
            continue;
        };
        let colour = dominant_colour_core(bgr, frame_w, x0, y0, roi_h, roi_w);
        let fg_storage;
        let fg_arg = match depth {
            Some((d_src, dw)) if dw >= x0 + roi_w => {
                fg_storage = compute_roi_fg_mask(d_src, dw, x0, y0, roi_h, roi_w);
                Some((fg_storage.0.as_slice(), fg_storage.1))
            }
            _ => None,
        };
        let (hist, patches) = extract_roi_features_core(bgr, frame_w, x0, y0, roi_h, roi_w, fg_arg, grid, bins);
        out.push((colour, hist, patches));
    }
    out
}

#[cfg(feature = "extension-module")]
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn run_with_bgr_src<S: BytePixelSource + ?Sized>(
    py: Python<'_>,
    bgr_src: &S,
    depth: Option<&Bound<'_, PyAny>>,
    d_dims: Option<(usize, usize)>,
    depth_scale: f64,
    h_lim: usize,
    w_lim: usize,
    boxes: &[[i64; 4]],
    grid: usize,
    bins: usize,
) -> PyResult<Vec<(String, Vec<f32>, Option<(usize, Vec<f32>)>)>> {
    match (depth, d_dims) {
        (Some(d_obj), Some((dh, dw))) if !d_obj.is_none() => {
            let scale_f32 = depth_scale as f32;
            #[allow(deprecated)]
            if let Ok(untyped) = PyUntypedBuffer::get(d_obj) {
                if untyped.dimensions() == 2 {
                    match ElementType::from_format(untyped.format()) {
                        ElementType::Float { bytes: 4 } => {
                            if let Ok(buf) = untyped.into_typed::<f32>() {
                                if let Some(s) = buf.as_slice(py) {
                                    if s.len() >= dh * dw {
                                        let ds = PyDepthF32(s, scale_f32);
                                        return Ok(process_boxes_with_depth(
                                            bgr_src,
                                            Some((&ds, dw)),
                                            h_lim,
                                            w_lim,
                                            boxes,
                                            grid,
                                            bins,
                                        ));
                                    }
                                }
                            }
                        }
                        ElementType::Float { bytes: 8 } => {
                            if let Ok(buf) = untyped.into_typed::<f64>() {
                                if let Some(s) = buf.as_slice(py) {
                                    if s.len() >= dh * dw {
                                        let ds = PyDepthF64(s, depth_scale);
                                        return Ok(process_boxes_with_depth(
                                            bgr_src,
                                            Some((&ds, dw)),
                                            h_lim,
                                            w_lim,
                                            boxes,
                                            grid,
                                            bins,
                                        ));
                                    }
                                }
                            }
                        }
                        ElementType::UnsignedInteger { bytes: 2 } => {
                            if let Ok(buf) = untyped.into_typed::<u16>() {
                                if let Some(s) = buf.as_slice(py) {
                                    if s.len() >= dh * dw {
                                        let ds = PyDepthU16(s, scale_f32);
                                        return Ok(process_boxes_with_depth(
                                            bgr_src,
                                            Some((&ds, dw)),
                                            h_lim,
                                            w_lim,
                                            boxes,
                                            grid,
                                            bins,
                                        ));
                                    }
                                }
                            }
                        }
                        _ => {}
                    }
                }
            }
            let d_vec = crate::py_array::read_f32_vec(d_obj)?;
            let scaled: Vec<f32> = if (scale_f32 - 1.0).abs() > 1e-12 {
                d_vec.into_iter().map(|v| v * scale_f32).collect()
            } else {
                d_vec
            };
            Ok(process_boxes_with_depth(
                bgr_src,
                Some((scaled.as_slice(), dw)),
                h_lim,
                w_lim,
                boxes,
                grid,
                bins,
            ))
        }
        _ => Ok(process_boxes_with_depth(
            bgr_src,
            None::<(&[f32], usize)>,
            h_lim,
            w_lim,
            boxes,
            grid,
            bins,
        )),
    }
}

#[cfg(feature = "extension-module")]
fn run_batch_appearance<'py>(
    py: Python<'py>,
    bgr: &Bound<'py, PyAny>,
    depth: Option<&Bound<'py, PyAny>>,
    depth_scale: f64,
    boxes: &[[i64; 4]],
    grid: usize,
    bins: usize,
) -> PyResult<Vec<(String, Py<PyAny>, Option<Py<PyAny>>)>> {
    let shape: Vec<usize> = bgr.getattr("shape")?.extract()?;
    if shape.len() != 3 || shape[2] != 3 || shape[0] == 0 || shape[1] == 0 {
        return Err(PyValueError::new_err("bgr must have shape (H, W, 3)"));
    }
    let (h, w) = (shape[0], shape[1]);

    // Check optional depth buffer dims.
    let d_dims: Option<(usize, usize)> = match depth {
        Some(d_obj) if !d_obj.is_none() => {
            let ds: Vec<usize> = d_obj.getattr("shape")?.extract()?;
            if ds.len() != 2 {
                return Err(PyValueError::new_err("depth must be a 2D array"));
            }
            Some((ds[0], ds[1]))
        }
        _ => None,
    };
    let h_lim = d_dims.map_or(h, |(dh, _)| h.min(dh));
    let w_lim = d_dims.map_or(w, |(_, dw)| w.min(dw));

    // Try fast zero-copy contiguous BGR view first; keep PyBuffer alive for slice borrow.
    #[allow(deprecated)]
    let bgr_buf = PyUntypedBuffer::get(bgr).ok().and_then(|u| {
        if ElementType::from_format(u.format()) == (ElementType::UnsignedInteger { bytes: 1 }) {
            u.into_typed::<u8>().ok()
        } else {
            None
        }
    });
    #[allow(deprecated)]
    let results = if let Some(s) = bgr_buf.as_ref().and_then(|b| b.as_slice(py)).filter(|s| s.len() >= h * w * 3) {
        run_with_bgr_src(py, s, depth, d_dims, depth_scale, h_lim, w_lim, boxes, grid, bins)?
    } else {
        let raw_bgr_vec = read_u8_vec(bgr)?;
        if raw_bgr_vec.len() < h * w * 3 {
            return Err(PyValueError::new_err("bgr buffer shorter than H*W*3"));
        }
        run_with_bgr_src(
            py,
            raw_bgr_vec.as_slice(),
            depth,
            d_dims,
            depth_scale,
            h_lim,
            w_lim,
            boxes,
            grid,
            bins,
        )?
    };

    let mut py_out = Vec::with_capacity(results.len());
    for (colour, hist, patches) in results {
        let h_arr = make_f32_array1(py, &hist)?;
        let p_arr = match patches {
            Some((n_p, p_data)) => Some(make_f32_array2(py, n_p, 10, &p_data)?),
            None => None,
        };
        py_out.push((colour, h_arr, p_arr));
    }
    Ok(py_out)
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (bgr, depth=None, depth_scale=1.0, box_xyxy=None, grid=4, bins=16))]
pub fn extract_crop_appearance<'py>(
    py: Python<'py>,
    bgr: &Bound<'py, PyAny>,
    depth: Option<&Bound<'py, PyAny>>,
    depth_scale: f64,
    box_xyxy: Option<[i64; 4]>,
    grid: usize,
    bins: usize,
) -> PyResult<(String, Py<PyAny>, Option<Py<PyAny>>)> {
    let bx = match box_xyxy {
        Some(b) => b,
        None => {
            let shape: Vec<usize> = bgr.getattr("shape")?.extract()?;
            if shape.len() < 2 {
                return Err(PyValueError::new_err("bgr must be 3D"));
            }
            [0, 0, shape[1] as i64, shape[0] as i64]
        }
    };
    let mut rows = run_batch_appearance(py, bgr, depth, depth_scale, &[bx], grid, bins)?;
    Ok(rows.pop().unwrap())
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (bgr, depth=None, depth_scale=1.0, boxes=vec![], grid=4, bins=16))]
pub fn extract_crop_appearances_batch<'py>(
    py: Python<'py>,
    bgr: &Bound<'py, PyAny>,
    depth: Option<&Bound<'py, PyAny>>,
    depth_scale: f64,
    boxes: Vec<[i64; 4]>,
    grid: usize,
    bins: usize,
) -> PyResult<Vec<(String, Py<PyAny>, Option<Py<PyAny>>)>> {
    run_batch_appearance(py, bgr, depth, depth_scale, &boxes, grid, bins)
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (crop_bgr, fg_mask=None, grid=4, bins=16))]
pub fn extract_crop_features<'py>(
    py: Python<'py>,
    crop_bgr: &Bound<'py, PyAny>,
    fg_mask: Option<&Bound<'py, PyAny>>,
    grid: usize,
    bins: usize,
) -> PyResult<(Py<PyAny>, Option<Py<PyAny>>)> {
    let shape: Vec<usize> = crop_bgr.getattr("shape")?.extract()?;
    if shape.len() != 3 || shape[2] != 3 || shape[0] == 0 || shape[1] == 0 {
        return Err(PyValueError::new_err("crop_bgr must be nonempty (H, W, 3)"));
    }
    let (h, w) = (shape[0], shape[1]);
    let fg_vec: Vec<u8>;
    let fg_cnt: usize;
    let fg_opt = match fg_mask {
        Some(m_obj) if !m_obj.is_none() => {
            let ms: Vec<usize> = m_obj.getattr("shape")?.extract()?;
            if ms != [h, w] {
                return Err(PyValueError::new_err("fg_mask shape must match crop_bgr"));
            }
            let mb = mask_u8_buffer(m_obj)?;
            let mut cnt = 0usize;
            #[allow(deprecated)]
            let mb_slice = mb.as_slice(py);
            if let Some(s) = mb_slice {
                fg_vec = s
                    .iter()
                    .map(|c| {
                        let v = u8::from(c.get() != 0);
                        cnt += v as usize;
                        v
                    })
                    .collect();
            } else {
                fg_vec = mb
                    .to_vec(py)?
                    .into_iter()
                    .map(|raw| {
                        let v = u8::from(raw != 0);
                        cnt += v as usize;
                        v
                    })
                    .collect();
            }
            fg_cnt = cnt;
            Some((fg_vec.as_slice(), fg_cnt))
        }
        _ => None,
    };

    #[allow(deprecated)]
    let bgr_buf = PyUntypedBuffer::get(crop_bgr).ok().and_then(|u| {
        if ElementType::from_format(u.format()) == (ElementType::UnsignedInteger { bytes: 1 }) {
            u.into_typed::<u8>().ok()
        } else {
            None
        }
    });
    #[allow(deprecated)]
    let (hist, patches) = if let Some(s) = bgr_buf.as_ref().and_then(|b| b.as_slice(py)).filter(|s| s.len() >= h * w * 3) {
        extract_roi_features_core(s, w, 0, 0, h, w, fg_opt, grid, bins)
    } else {
        let bgr_raw = read_u8_vec(crop_bgr)?;
        py.detach(|| extract_roi_features_core(bgr_raw.as_slice(), w, 0, 0, h, w, fg_opt, grid, bins))
    };

    let h_arr = make_f32_array1(py, &hist)?;
    let p_arr = match patches {
        Some((n_p, p_data)) => Some(make_f32_array2(py, n_p, 10, &p_data)?),
        None => None,
    };
    Ok((h_arr, p_arr))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::patch_match::patch_mnn_similarity_core;

    fn make_badge_crop(h: usize, w: usize, badge: bool) -> Vec<u8> {
        let mut bgr = vec![0_u8; h * w * 3];
        for y in 0..h {
            for x in 0..w {
                let p = (y * w + x) * 3;
                let shade = if (x / 8) % 2 == 0 { 175 } else { 210 };
                bgr[p] = 25;
                bgr[p + 1] = 35;
                bgr[p + 2] = shade;
                if badge && (24..44).contains(&y) && (12..28).contains(&x) {
                    bgr[p] = 245;
                    bgr[p + 1] = 245;
                    bgr[p + 2] = 245;
                }
            }
        }
        bgr
    }

    #[test]
    fn flat_crop_skips_patches_and_badge_matches() {
        let (h, w) = (48usize, 36usize);
        let mut flat = vec![0_u8; h * w * 3];
        for px in flat.chunks_exact_mut(3) {
            px.copy_from_slice(&[10, 20, 200]);
        }
        let (hist, patches) = extract_roi_features_core(flat.as_slice(), w, 0, 0, h, w, None, 4, 16);
        assert_eq!(hist.len(), 48);
        assert!((hist.iter().sum::<f32>() - 1.0).abs() < 1e-5);
        assert!(patches.is_none());
        assert_eq!(dominant_colour_core(flat.as_slice(), w, 0, 0, h, w), "red");

        let marked = make_badge_crop(64, 48, true);
        let plain = make_badge_crop(64, 48, false);
        let (_, pm) = extract_roi_features_core(marked.as_slice(), 48, 0, 0, 64, 48, None, 4, 16);
        let (_, pp) = extract_roi_features_core(plain.as_slice(), 48, 0, 0, 64, 48, None, 4, 16);
        let (nm, dm) = pm.unwrap();
        let (np, dp) = pp.unwrap();
        let (_, sim_self, _) = patch_mnn_similarity_core(&dm, nm, &dm, nm, 10, 0.35);
        let (_, sim_other, _) = patch_mnn_similarity_core(&dm, nm, &dp, np, 10, 0.35);
        assert!(sim_self > 0.999);
        assert!(sim_self > sim_other);
    }

    #[test]
    fn depth_fg_mask_isolates_foreground_patch() {
        let (h, w) = (60usize, 60usize);
        let mut depth = vec![3.6_f32; h * w];
        for y in 18..42 {
            for x in 20..40 {
                depth[y * w + x] = 1.15;
            }
        }
        let (mask, cnt) = compute_roi_fg_mask(depth.as_slice(), w, 0, 0, h, w);
        assert_eq!(cnt, 24 * 20);
        assert_eq!(mask[30 * w + 30], 1);
        assert_eq!(mask[5 * w + 5], 0);
    }
}
