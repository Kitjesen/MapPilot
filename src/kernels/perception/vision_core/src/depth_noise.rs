//! Single-pass stereo-IR RGB-D depth degradation kernel (`orbbec_355`, `d435i`, `harsh`).

#[cfg(feature = "extension-module")]
use pyo3::buffer::{ElementType, PyUntypedBuffer, ReadOnlyCell};
#[cfg(feature = "extension-module")]
use pyo3::exceptions::PyValueError;
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;
#[cfg(feature = "extension-module")]
use pyo3::types::PyDict;

#[cfg(feature = "extension-module")]
use crate::py_array::{make_f32_array2, mask_u8_buffer, read_f32_vec, read_u8_vec};

#[derive(Clone, Copy)]
struct NoiseParams {
    shift_x: f32,
    shift_y: f32,
    shift_jitter: f32,
    edge_span_m: f32,
    edge_drop_prob: f32,
    edge_fly_prob: f32,
    dark_luma: f32,
    dark_drop_prob: f32,
    patch_drop_prob: f32,
    quad_a: f32,
    lin_b: f32,
    disparity_fb: f32,
    disparity_step_px: f32,
    disparity_jitter_px: f32,
    outlier_prob: f32,
    far_outlier_prob: f32,
    far_drop_prob: f32,
    min_range: f32,
    optimal_range: f32,
    max_range: f32,
    glass_drop_prob: f32,
    glass_pass_prob: f32,
}

/// Normalize canonical profile names and hardware aliases (e.g. `gemini_335` -> `orbbec_355`).
pub fn normalize_profile(profile: &str) -> Result<&'static str, &'static str> {
    let key: String = profile
        .trim()
        .to_lowercase()
        .chars()
        .map(|ch| if ch == '-' || ch == ' ' { '_' } else { ch })
        .collect();
    match key.as_str() {
        "none" => Ok("none"),
        "orbbec_355"
        | "orbbec355"
        | "orbbec"
        | "orbbec_335"
        | "orbbec335"
        | "orbbec_gemini_335"
        | "orbbec_gemini_355"
        | "gemini_335"
        | "gemini335"
        | "gemini_355"
        | "gemini355"
        | "335"
        | "355"
        | "奥比中光355"
        | "奥比中光_355" => Ok("orbbec_355"),
        "d435i" => Ok("d435i"),
        "harsh" => Ok("harsh"),
        _ => Err("Unsupported depth noise profile"),
    }
}

fn profile_params(profile: &str) -> Result<Option<NoiseParams>, &'static str> {
    match normalize_profile(profile)? {
        "none" => Ok(None),
        "orbbec_355" => Ok(Some(NoiseParams {
            shift_x: 0.8,
            shift_y: -0.4,
            shift_jitter: 0.4,
            edge_span_m: 0.25,
            edge_drop_prob: 0.42,
            edge_fly_prob: 0.14,
            dark_luma: 40.0,
            dark_drop_prob: 0.05,
            patch_drop_prob: 0.025,
            quad_a: 0.0028,
            lin_b: 0.0016,
            disparity_fb: 28.0,
            disparity_step_px: 0.0625,
            disparity_jitter_px: 0.075,
            outlier_prob: 0.0,
            far_outlier_prob: 0.004,
            far_drop_prob: 0.14,
            min_range: 0.25,
            optimal_range: 6.0,
            max_range: 10.0,
            glass_drop_prob: 0.68,
            glass_pass_prob: 0.18,
        })),
        "d435i" => Ok(Some(NoiseParams {
            shift_x: 2.0,
            shift_y: -1.0,
            shift_jitter: 1.0,
            edge_span_m: 0.25,
            edge_drop_prob: 0.65,
            edge_fly_prob: 0.20,
            dark_luma: 65.0,
            dark_drop_prob: 0.18,
            patch_drop_prob: 0.07,
            quad_a: 0.0045,
            lin_b: 0.0030,
            disparity_fb: 0.0,
            disparity_step_px: 0.0,
            disparity_jitter_px: 0.0,
            outlier_prob: 0.005,
            far_outlier_prob: 0.0,
            far_drop_prob: 0.0,
            min_range: 0.30,
            optimal_range: 6.5,
            max_range: 6.5,
            glass_drop_prob: 0.78,
            glass_pass_prob: 0.12,
        })),
        "harsh" => Ok(Some(NoiseParams {
            shift_x: 4.0,
            shift_y: -2.0,
            shift_jitter: 2.0,
            edge_span_m: 0.25,
            edge_drop_prob: 0.82,
            edge_fly_prob: 0.25,
            dark_luma: 65.0,
            dark_drop_prob: 0.38,
            patch_drop_prob: 0.18,
            quad_a: 0.0090,
            lin_b: 0.0060,
            disparity_fb: 0.0,
            disparity_step_px: 0.0,
            disparity_jitter_px: 0.0,
            outlier_prob: 0.020,
            far_outlier_prob: 0.0,
            far_drop_prob: 0.0,
            min_range: 0.30,
            optimal_range: 5.5,
            max_range: 5.5,
            glass_drop_prob: 0.84,
            glass_pass_prob: 0.08,
        })),
        _ => Err("Unsupported depth noise profile"),
    }
}

#[inline(always)]
fn imax_bits(a: i32, b: i32) -> i32 {
    let m = -((a > b) as i32);
    (a & m) | (b & !m)
}

#[inline(always)]
fn imin_bits(a: i32, b: i32) -> i32 {
    let m = -((a < b) as i32);
    (a & m) | (b & !m)
}

#[inline(always)]
fn iselect(cond: bool, t_val: i32, f_val: i32) -> i32 {
    let m = -(cond as i32);
    (t_val & m) | (f_val & !m)
}

#[inline(always)]
fn f32_select(cond: bool, t_val: f32, f_val: f32) -> f32 {
    let m = (cond as i32).wrapping_neg() as u32;
    f32::from_bits((t_val.to_bits() & m) | (f_val.to_bits() & !m))
}

#[inline(always)]
fn f32_mask(cond: bool, val: f32) -> f32 {
    let m = (cond as i32).wrapping_neg() as u32;
    f32::from_bits(val.to_bits() & m)
}

#[inline(always)]
fn fclamp_bits(x: f32, lo: f32, hi: f32) -> f32 {
    let x1 = f32_select(x > lo, x, lo);
    f32_select(x1 < hi, x1, hi)
}

#[inline]
fn splitmix64(state: &mut u64) -> u64 {
    *state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut z = *state;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// Fast deterministic 4-lane Xorshift32+Weyl PRNG (zero multiplies, vectorizable).
struct FastRng {
    xs: [u32; 4],
    weyl: [u32; 4],
}

impl FastRng {
    fn new(seed: u64) -> Self {
        let mut s = seed ^ 0x9E37_79B9_7F4A_7C15;
        let mut xs = [0_u32; 4];
        let mut weyl = [0_u32; 4];
        for i in 0..4 {
            let r = splitmix64(&mut s);
            xs[i] = ((r as u32) | 1).wrapping_add((i as u32).wrapping_mul(0x6D2B_79F5));
            weyl[i] = (r >> 32) as u32;
        }
        Self { xs, weyl }
    }

    #[inline(always)]
    fn next_u32_lane(&mut self, lane: usize) -> u32 {
        let mut x = self.xs[lane];
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.xs[lane] = x;
        let w = self.weyl[lane].wrapping_add(0x9E37_79B9);
        self.weyl[lane] = w;
        x.wrapping_add(w)
    }

    #[inline(always)]
    fn next_u01(&mut self, lane: usize) -> f32 {
        ((self.next_u32_lane(lane) >> 8) as f32) * (1.0_f32 / 16_777_216.0_f32)
    }

    #[inline(always)]
    fn next4(xs: &mut [u32; 4], weyl: &mut [u32; 4]) -> [u32; 4] {
        for i in 0..4 {
            let mut x = xs[i];
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            xs[i] = x;
            weyl[i] = weyl[i].wrapping_add(0x9E37_79B9);
        }
        [
            xs[0].wrapping_add(weyl[0]),
            xs[1].wrapping_add(weyl[1]),
            xs[2].wrapping_add(weyl[2]),
            xs[3].wrapping_add(weyl[3]),
        ]
    }
}

#[inline(always)]
fn quantize_mm(val: f32) -> f32 {
    // IEEE-754 magic rounding to nearest millimeter for positive depths without float-to-int casts.
    const MAGIC_F32: f32 = 12_582_912.0_f32;
    let rounded = (val * 1000.0_f32 + MAGIC_F32) - MAGIC_F32;
    rounded * 0.001_f32
}

/// Exact zero-mean unit-variance 4-byte Irwin-Hall Gaussian approximation (`[-3.45, +3.45]` sigma).
#[inline(always)]
fn irwin_hall4_u32(r: u32) -> f32 {
    let sum = (r & 0xFF) + ((r >> 8) & 0xFF) + ((r >> 16) & 0xFF) + ((r >> 24) & 0xFF);
    ((sum as f32) - 510.0_f32) * (1.0_f32 / 147.8005_f32)
}

struct BilinearXTable {
    x0: Vec<usize>,
    x1: Vec<usize>,
    wx0: Vec<f32>,
    wx1: Vec<f32>,
}

fn build_bilinear_x(src_w: usize, dst_w: usize) -> BilinearXTable {
    let mut x0 = Vec::with_capacity(dst_w);
    let mut x1 = Vec::with_capacity(dst_w);
    let mut wx0 = Vec::with_capacity(dst_w);
    let mut wx1 = Vec::with_capacity(dst_w);
    let sx_scale = (src_w as f32) / (dst_w as f32);
    let last_x = src_w.saturating_sub(1) as isize;
    for dx in 0..dst_w {
        let fx = (dx as f32 + 0.5) * sx_scale - 0.5;
        let ix = fx.floor() as isize;
        let frac = if ix < 0 || ix >= last_x {
            0.0
        } else {
            fx - (ix as f32)
        };
        x0.push(ix.clamp(0, last_x) as usize);
        x1.push((ix + 1).clamp(0, last_x) as usize);
        wx0.push(1.0 - frac);
        wx1.push(frac);
    }
    BilinearXTable { x0, x1, wx0, wx1 }
}

#[inline]
fn fill_bilinear_row(
    src: &[f32],
    src_h: usize,
    src_w: usize,
    xtab: &BilinearXTable,
    dy: usize,
    dst_h: usize,
    row_y: &mut [f32],
    dst_row: &mut [f32],
) {
    let sy_scale = (src_h as f32) / (dst_h as f32);
    let last_y = src_h.saturating_sub(1) as isize;
    let fy = (dy as f32 + 0.5) * sy_scale - 0.5;
    let iy = fy.floor() as isize;
    let frac_y = if iy < 0 || iy >= last_y {
        0.0
    } else {
        fy - (iy as f32)
    };
    let wy0 = 1.0 - frac_y;
    let wy1 = frac_y;
    let r0 = &src[(iy.clamp(0, last_y) as usize) * src_w..];
    let r1 = &src[((iy + 1).clamp(0, last_y) as usize) * src_w..];
    for sx in 0..src_w {
        row_y[sx] = r0[sx] * wy0 + r1[sx] * wy1;
    }
    for (dx, dst) in dst_row.iter_mut().enumerate() {
        *dst = row_y[xtab.x0[dx]] * xtab.wx0[dx] + row_y[xtab.x1[dx]] * xtab.wx1[dx];
    }
}

fn estimate_bilinear_quantile(
    src: &[f32],
    src_h: usize,
    src_w: usize,
    xtab: &BilinearXTable,
    h: usize,
    w: usize,
    q: f32,
) -> f32 {
    let sy = (h / 120).max(1);
    let sx = (w / 160).max(1);
    const BINS: usize = 1024;
    let mut hist = [0_u32; BINS];
    let sy_scale = (src_h as f32) / (h as f32);
    let last_y = src_h.saturating_sub(1) as isize;
    let mut n_samples = 0usize;
    for dy in (0..h).step_by(sy) {
        let fy = (dy as f32 + 0.5) * sy_scale - 0.5;
        let iy = fy.floor() as isize;
        let frac_y = if iy < 0 || iy >= last_y {
            0.0
        } else {
            fy - (iy as f32)
        };
        let wy0 = 1.0 - frac_y;
        let wy1 = frac_y;
        let r0 = &src[(iy.clamp(0, last_y) as usize) * src_w..];
        let r1 = &src[((iy + 1).clamp(0, last_y) as usize) * src_w..];
        for dx in (0..w).step_by(sx) {
            let x0 = xtab.x0[dx];
            let x1 = xtab.x1[dx];
            let h0 = r0[x0] * xtab.wx0[dx] + r0[x1] * xtab.wx1[dx];
            let h1 = r1[x0] * xtab.wx0[dx] + r1[x1] * xtab.wx1[dx];
            let v = h0 * wy0 + h1 * wy1;
            let b = ((v * (BINS as f32)) as usize).min(BINS - 1);
            hist[b] += 1;
            n_samples += 1;
        }
    }
    if n_samples == 0 {
        return 0.0;
    }
    let target = (q.clamp(0.0, 1.0) as f64) * (n_samples as f64);
    let mut acc = 0usize;
    for (b, &c) in hist.iter().enumerate() {
        let next = acc + (c as usize);
        if (next as f64) >= target {
            let frac = if c > 0 {
                ((target - acc as f64) / (c as f64)).clamp(0.0, 1.0)
            } else {
                0.0
            };
            return ((b as f64 + frac) / (BINS as f64)) as f32;
        }
        acc = next;
    }
    1.0
}

#[allow(clippy::too_many_arguments)]
fn prepare_shifted_row(
    depth: &[f32],
    h: usize,
    w: usize,
    r: usize,
    row_src: &[isize],
    col_src: &[isize],
    uniform_shift_x: Option<isize>,
    ring_val: &mut [f32],
    ring_hmax: &mut [i32],
    ring_hmin: &mut [i32],
    row_pos: &mut [i32],
    row_neg: &mut [i32],
) {
    let slot_off = (r % 5) * w;
    let val_dst = &mut ring_val[slot_off..slot_off + w];
    let sr = row_src[r];
    if sr >= 0 && (sr as usize) < h {
        let src_row = &depth[(sr as usize) * w..(sr as usize) * w + w];
        if let Some(sx) = uniform_shift_x {
            let c_lo = sx.max(0) as usize;
            let c_hi = ((w as isize) + sx).clamp(0, w as isize) as usize;
            for c in 0..c_lo.min(w) {
                val_dst[c] = 0.0;
                row_pos[c] = 0;
                row_neg[c] = i32::MAX;
            }
            if c_lo < c_hi {
                let src_start = ((c_lo as isize) - sx) as usize;
                let src_slice = &src_row[src_start..src_start + (c_hi - c_lo)];
                for (i, &raw) in src_slice.iter().enumerate() {
                    let c = c_lo + i;
                    let valid = raw.is_finite() & (raw > 0.0);
                    let v = f32_mask(valid, raw);
                    let bits = v.to_bits() as i32;
                    val_dst[c] = v;
                    row_pos[c] = iselect(valid, bits, 0);
                    row_neg[c] = iselect(valid, bits, i32::MAX);
                }
            }
            for c in c_hi.min(w)..w {
                val_dst[c] = 0.0;
                row_pos[c] = 0;
                row_neg[c] = i32::MAX;
            }
        } else {
            for c in 0..w {
                let sc = col_src[c];
                let raw = if sc >= 0 && (sc as usize) < w {
                    src_row[sc as usize]
                } else {
                    0.0
                };
                let valid = raw.is_finite() & (raw > 0.0);
                let v = f32_mask(valid, raw);
                let bits = v.to_bits() as i32;
                val_dst[c] = v;
                row_pos[c] = iselect(valid, bits, 0);
                row_neg[c] = iselect(valid, bits, i32::MAX);
            }
        }
    } else {
        val_dst.fill(0.0);
        row_pos.fill(0);
        row_neg.fill(i32::MAX);
    }

    let mx_dst = &mut ring_hmax[slot_off..slot_off + w];
    let mn_dst = &mut ring_hmin[slot_off..slot_off + w];
    if w >= 5 {
        for c in 0..2 {
            let mut mx = 0_i32;
            let mut mn = i32::MAX;
            for cc in 0..=(c + 2) {
                mx = imax_bits(mx, row_pos[cc]);
                mn = imin_bits(mn, row_neg[cc]);
            }
            mx_dst[c] = mx;
            mn_dst[c] = mn;
        }
        for c in 2..(w - 2) {
            mx_dst[c] = imax_bits(
                imax_bits(
                    imax_bits(row_pos[c - 2], row_pos[c - 1]),
                    imax_bits(row_pos[c], row_pos[c + 1]),
                ),
                row_pos[c + 2],
            );
            mn_dst[c] = imin_bits(
                imin_bits(
                    imin_bits(row_neg[c - 2], row_neg[c - 1]),
                    imin_bits(row_neg[c], row_neg[c + 1]),
                ),
                row_neg[c + 2],
            );
        }
        for c in (w - 2)..w {
            let mut mx = 0_i32;
            let mut mn = i32::MAX;
            for cc in (c - 2)..w {
                mx = imax_bits(mx, row_pos[cc]);
                mn = imin_bits(mn, row_neg[cc]);
            }
            mx_dst[c] = mx;
            mn_dst[c] = mn;
        }
    } else {
        for c in 0..w {
            let c0 = c.saturating_sub(2);
            let c1 = (c + 2).min(w - 1);
            let mut mx = 0_i32;
            let mut mn = i32::MAX;
            for cc in c0..=c1 {
                mx = imax_bits(mx, row_pos[cc]);
                mn = imin_bits(mn, row_neg[cc]);
            }
            mx_dst[c] = mx;
            mn_dst[c] = mn;
        }
    }
}

struct ExtraFields<'a> {
    glass_mask: Option<&'a [u8]>,
    sp_noise: &'a [f32],
    sp_h: usize,
    sp_w: usize,
    sp_xtab: Option<&'a BilinearXTable>,
    g_noise: &'a [f32],
    g_h: usize,
    g_w: usize,
    g_xtab: Option<&'a BilinearXTable>,
}

#[allow(clippy::too_many_arguments)]
fn degrade_row_band(
    depth: &[f32],
    h: usize,
    w: usize,
    rgb_u8: Option<(&[u8], usize)>,
    dark_mask: Option<&[u8]>,
    cfg: NoiseParams,
    row_src: &[isize],
    col_src: &[isize],
    uniform_shift_x: Option<isize>,
    low_noise: &[f32],
    low_h: usize,
    low_w: usize,
    xtab: &BilinearXTable,
    patch_thresh: f32,
    extra: &ExtraFields<'_>,
    r_start: usize,
    r_end: usize,
    out_band: &mut [f32],
    band_seed: u64,
) -> (usize, usize, usize) {
    let has_disp = cfg.disparity_fb > 0.0 && extra.sp_xtab.is_some();
    let has_far = cfg.max_range > cfg.optimal_range;
    let has_glass = extra.glass_mask.is_some() && extra.g_xtab.is_some();

    // 5-row L1-resident ring buffers (~38 KB at width=640) fit cleanly per core.
    let mut ring_val = vec![0.0_f32; 5 * w];
    let mut ring_hmax = vec![0_i32; 5 * w];
    let mut ring_hmin = vec![i32::MAX; 5 * w];
    let mut row_pos = vec![0_i32; w];
    let mut row_neg = vec![i32::MAX; w];
    let mut row_max = vec![0_i32; w];
    let mut row_min = vec![i32::MAX; w];
    let mut row_y = vec![0.0_f32; low_w];
    let mut row_patch = vec![0.0_f32; w];
    let mut row_dark = vec![0_u8; w];
    let mut sp_y = vec![0.0_f32; if has_disp { extra.sp_w } else { 0 }];
    let mut row_sp = vec![0.0_f32; if has_disp { w } else { 0 }];
    let mut gb_y = vec![0.0_f32; if has_glass { extra.g_w } else { 0 }];
    let mut row_gb = vec![0.0_f32; if has_glass { w } else { 0 }];
    let mut row_glass = vec![0_u8; if has_glass { w } else { 0 }];
    let mut uniform = vec![0_u32; w];
    let mut gaussian = vec![0_u32; w];

    let prime_lo = r_start.saturating_sub(2);
    let prime_hi = (r_start + 2).min(h);
    for rr in prime_lo..prime_hi {
        prepare_shifted_row(
            depth,
            h,
            w,
            rr,
            row_src,
            col_src,
            uniform_shift_x,
            &mut ring_val,
            &mut ring_hmax,
            &mut ring_hmin,
            &mut row_pos,
            &mut row_neg,
        );
    }

    const INV_U16: f32 = 1.0_f32 / 65_536.0_f32;
    let out_span = (cfg.max_range - 0.35) * INV_U16;
    let inv_far_span = 1.0_f32 / (cfg.max_range - cfg.optimal_range).max(1e-3_f32);
    let dark_thr_u16 = (cfg.dark_drop_prob * 65_536.0) as u32;
    let edge_drop_u16 = (cfg.edge_drop_prob * 65_536.0) as u32;
    let edge_fly_u16 = ((cfg.edge_drop_prob + cfg.edge_fly_prob) * 65_536.0) as u32;
    let out_thr_u16 = (cfg.outlier_prob * 65_536.0) as u32;
    let dark_luma_512 = (cfg.dark_luma * 512.0) as u32;
    let band_rng = FastRng::new(band_seed);
    let mut xs = band_rng.xs;
    let mut weyl = band_rng.weyl;
    let mut edge_count = 0usize;
    let mut valid_count = 0usize;
    let mut glass_count = 0usize;

    for r in r_start..r_end {
        if r + 2 < h {
            prepare_shifted_row(
                depth,
                h,
                w,
                r + 2,
                row_src,
                col_src,
                uniform_shift_x,
                &mut ring_val,
                &mut ring_hmax,
                &mut ring_hmin,
                &mut row_pos,
                &mut row_neg,
            );
        }

        if r >= 2 && r + 2 < h {
            let m0 = &ring_hmax[((r - 2) % 5) * w..((r - 2) % 5) * w + w];
            let m1 = &ring_hmax[((r - 1) % 5) * w..((r - 1) % 5) * w + w];
            let m2 = &ring_hmax[(r % 5) * w..(r % 5) * w + w];
            let m3 = &ring_hmax[((r + 1) % 5) * w..((r + 1) % 5) * w + w];
            let m4 = &ring_hmax[((r + 2) % 5) * w..((r + 2) % 5) * w + w];
            for c in 0..w {
                row_max[c] = imax_bits(
                    imax_bits(imax_bits(m0[c], m1[c]), imax_bits(m2[c], m3[c])),
                    m4[c],
                );
            }
            let n0 = &ring_hmin[((r - 2) % 5) * w..((r - 2) % 5) * w + w];
            let n1 = &ring_hmin[((r - 1) % 5) * w..((r - 1) % 5) * w + w];
            let n2 = &ring_hmin[(r % 5) * w..(r % 5) * w + w];
            let n3 = &ring_hmin[((r + 1) % 5) * w..((r + 1) % 5) * w + w];
            let n4 = &ring_hmin[((r + 2) % 5) * w..((r + 2) % 5) * w + w];
            for c in 0..w {
                row_min[c] = imin_bits(
                    imin_bits(imin_bits(n0[c], n1[c]), imin_bits(n2[c], n3[c])),
                    n4[c],
                );
            }
        } else {
            let r0 = r.saturating_sub(2);
            let r1 = (r + 2).min(h - 1);
            let s0 = (r0 % 5) * w;
            row_max.copy_from_slice(&ring_hmax[s0..s0 + w]);
            row_min.copy_from_slice(&ring_hmin[s0..s0 + w]);
            for rr in (r0 + 1)..=r1 {
                let off = (rr % 5) * w;
                let src_mx = &ring_hmax[off..off + w];
                let src_mn = &ring_hmin[off..off + w];
                for c in 0..w {
                    row_max[c] = imax_bits(row_max[c], src_mx[c]);
                    row_min[c] = imin_bits(row_min[c], src_mn[c]);
                }
            }
        }

        fill_bilinear_row(
            low_noise,
            low_h,
            low_w,
            xtab,
            r,
            h,
            &mut row_y,
            &mut row_patch,
        );
        if has_disp {
            if let Some(sp_xtab) = extra.sp_xtab {
                fill_bilinear_row(
                    extra.sp_noise,
                    extra.sp_h,
                    extra.sp_w,
                    sp_xtab,
                    r,
                    h,
                    &mut sp_y,
                    &mut row_sp,
                );
            }
        }
        if has_glass {
            if let Some(g_xtab) = extra.g_xtab {
                fill_bilinear_row(
                    extra.g_noise,
                    extra.g_h,
                    extra.g_w,
                    g_xtab,
                    r,
                    h,
                    &mut gb_y,
                    &mut row_gb,
                );
            }
            row_glass.fill(0);
            if let Some(gm) = extra.glass_mask {
                let sr = row_src[r];
                if sr >= 0 && (sr as usize) < h {
                    let src_row = &gm[(sr as usize) * w..((sr as usize) + 1) * w];
                    if let Some(sx) = uniform_shift_x {
                        if sx >= 0 {
                            let s = sx as usize;
                            if s < w {
                                for c in 0..(w - s) {
                                    row_glass[c] = (src_row[c + s] != 0) as u8;
                                }
                            }
                        } else {
                            let d = (-sx) as usize;
                            if d < w {
                                for c in d..w {
                                    row_glass[c] = (src_row[c - d] != 0) as u8;
                                }
                            }
                        }
                    } else {
                        for c in 0..w {
                            let sc = col_src[c];
                            if sc >= 0 && (sc as usize) < w {
                                row_glass[c] = (src_row[sc as usize] != 0) as u8;
                            }
                        }
                    }
                }
            }
        }

        let row_off = r * w;
        if let Some((rgb, ch)) = rgb_u8 {
            let rgb_row = &rgb[row_off * ch..row_off * ch + w * ch];
            if ch == 3 {
                for (dst, px) in row_dark.iter_mut().zip(rgb_row.chunks_exact(3)) {
                    let luma_512 =
                        153 * (px[0] as u32) + 301 * (px[1] as u32) + 58 * (px[2] as u32);
                    *dst = (luma_512 < dark_luma_512) as u8;
                }
            } else {
                for (c, dst) in row_dark.iter_mut().enumerate() {
                    let b = c * ch;
                    let luma_512 = 153 * (rgb_row[b] as u32)
                        + 301 * (rgb_row[b + 1] as u32)
                        + 58 * (rgb_row[b + 2] as u32);
                    *dst = (luma_512 < dark_luma_512) as u8;
                }
            }
        } else if let Some(dm) = dark_mask {
            row_dark.copy_from_slice(&dm[row_off..row_off + w]);
        }

        let cur_val = &ring_val[(r % 5) * w..(r % 5) * w + w];
        let local_off = (r - r_start) * w;
        let out_row = &mut out_band[local_off..local_off + w];
        // Preserve the four-lane RNG stream while allowing the pixel loop to vectorize.
        for (u, g) in uniform
            .chunks_exact_mut(4)
            .zip(gaussian.chunks_exact_mut(4))
        {
            u.copy_from_slice(&FastRng::next4(&mut xs, &mut weyl));
            g.copy_from_slice(&FastRng::next4(&mut xs, &mut weyl));
        }
        for c in (w / 4 * 4)..w {
            uniform[c] = FastRng::next4(&mut xs, &mut weyl)[0];
            gaussian[c] = FastRng::next4(&mut xs, &mut weyl)[0];
        }
        for c in 0..w {
            let base_v = cur_val[c];
            let valid = base_v > 0.0;
            let range_ok = if has_disp || has_far {
                (base_v >= cfg.min_range) & (base_v <= cfg.max_range)
            } else {
                true
            };
            let lmax_b = row_max[c];
            let lmin_b = row_min[c];
            let lmax = f32::from_bits(lmax_b as u32);
            let lmin = f32::from_bits(lmin_b as u32);
            let is_edge =
                valid & (lmax_b > 0) & (lmin_b < 0x7F80_0000) & ((lmax - lmin) > cfg.edge_span_m);

            let ru = uniform[c];
            let rg = gaussian[c];
            let rw = ru.wrapping_mul(0x9E37_79B1) ^ rg;
            let dark_hole = (row_dark[c] != 0) & ((ru & 0xFFFF) < dark_thr_u16);
            let patch_hole = row_patch[c] < patch_thresh;
            let e_draw = ru >> 16;
            let edge_drop = is_edge & (e_draw < edge_drop_u16);
            let edge_fly = is_edge & !edge_drop & (e_draw < edge_fly_u16);

            let u_fly = ((rw & 0xFFFF) as f32) * INV_U16;
            let gauss = irwin_hall4_u32(rg);
            let mut val = f32_select(edge_fly, lmin + u_fly * (lmax - lmin), base_v);
            if has_disp {
                let z_sp = fclamp_bits(val, cfg.min_range, cfg.max_range.max(12.0));
                let raw_disp =
                    cfg.disparity_fb / z_sp + (row_sp[c] * 1.45_f32) * cfg.disparity_jitter_px;
                let disp = if cfg.disparity_step_px > 0.0 {
                    (raw_disp / cfg.disparity_step_px).round_ties_even() * cfg.disparity_step_px
                } else {
                    raw_disp
                }
                .max(0.25);
                val = f32_select(valid & range_ok, cfg.disparity_fb / disp, val);
            }

            let z_safe = fclamp_bits(val, cfg.min_range, cfg.max_range.max(12.0));
            let far_t = if has_far {
                ((z_safe - cfg.optimal_range) * inv_far_span).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let sigma = cfg.quad_a * (z_safe * z_safe)
                + cfg.lin_b * z_safe
                + if has_far { far_t * 0.025 * z_safe } else { 0.0 };
            val += gauss * sigma;

            let eff_out_u16 = if has_far {
                out_thr_u16.saturating_add((far_t * cfg.far_outlier_prob * 65_536.0) as u32)
            } else {
                out_thr_u16
            };
            let is_out = (rw >> 16) < eff_out_u16;
            let out_val = 0.35 + ((rw.rotate_right(7)) & 0xFFFF) as f32 * out_span;
            val = f32_select(is_out, out_val, val);

            let far_hole = has_far
                && (far_t > 0.0)
                && ((rw.rotate_right(11) & 0xFFFF)
                    < ((far_t * cfg.far_drop_prob * 65_536.0) as u32));

            let mut keep = valid
                & range_ok
                & !patch_hole
                & !dark_hole
                & !edge_drop
                & !far_hole
                & (val >= cfg.min_range)
                & (val <= cfg.max_range);

            if has_glass && row_glass[c] != 0 {
                glass_count += 1;
                if valid & range_ok {
                    let blob_s = ((row_gb[c] - 0.5_f32) * 1.75_f32 + 0.5_f32).clamp(0.0_f32, 1.0);
                    let u_g = ((rw.rotate_right(3) & 0xFFFF) as f32) * INV_U16;
                    let g_draw = 0.65_f32 * blob_s + 0.35_f32 * u_g;
                    if g_draw <= cfg.glass_drop_prob {
                        keep = false;
                    } else if g_draw <= (cfg.glass_drop_prob + cfg.glass_pass_prob).min(1.0_f32) {
                        let mut deeper = 0.0_f32;
                        for off in [-12_isize, -6, 6, 12] {
                            let nc_i = (c as isize) + off;
                            if nc_i >= 0 && (nc_i as usize) < w {
                                let nc = nc_i as usize;
                                let nv = cur_val[nc];
                                if row_glass[nc] == 0
                                    && nv > base_v + 0.35_f32
                                    && nv <= cfg.max_range
                                {
                                    deeper = deeper.max(nv);
                                }
                            }
                        }
                        let u_s = ((rw.rotate_right(19) & 0xFFFF) as f32) * INV_U16;
                        let synth_lo = (base_v + 0.45_f32).min(cfg.max_range - 0.1_f32);
                        let synth =
                            (base_v * (1.45_f32 + 1.30_f32 * u_s)).clamp(synth_lo, cfg.max_range);
                        let pass_z = if deeper > 0.0_f32 { deeper } else { synth } + gauss * 0.12;
                        val = pass_z.clamp(cfg.min_range, cfg.max_range);
                        keep = true;
                    } else {
                        let mode = ((rw.rotate_right(23) & 0xFFFF) as f32) * INV_U16;
                        let u_m = ((rw.rotate_right(13) & 0xFFFF) as f32) * INV_U16;
                        let spike_z = if mode < 0.40_f32 {
                            let near_hi = (base_v * 0.85_f32).max(cfg.min_range + 0.25_f32);
                            cfg.min_range + u_m * (near_hi - cfg.min_range)
                        } else if mode < 0.75_f32 {
                            let far_lo = (base_v + 0.15_f32).min(cfg.max_range - 0.2_f32);
                            far_lo + u_m * (cfg.max_range - far_lo)
                        } else {
                            base_v + gauss * 0.35_f32
                        };
                        val = spike_z.clamp(cfg.min_range, cfg.max_range);
                        keep = true;
                    }
                } else {
                    keep = false;
                }
            }

            let val_q = quantize_mm(val);
            let keep_q = keep & (val_q > 0.0);
            out_row[c] = f32_mask(keep_q, val_q);
            valid_count += keep_q as usize;
            edge_count += is_edge as usize;
        }
    }

    (valid_count, edge_count, glass_count)
}

/// Core pure-Rust slice kernel free of `UnsafeCell` aliasing so LLVM auto-vectorizes loops.
pub fn degrade_depth_slices(
    depth: &[f32],
    h: usize,
    w: usize,
    rgb_u8: Option<(&[u8], usize)>,
    dark_mask: Option<&[u8]>,
    profile: &str,
    seed: u64,
) -> Result<(Vec<f32>, f64, f64, f64), &'static str> {
    let (out, vf, hf, ef, _) =
        degrade_depth_slices_with_glass(depth, h, w, rgb_u8, dark_mask, None, profile, seed)?;
    Ok((out, vf, hf, ef))
}

/// Extended slice kernel supporting `orbbec_355` and material-aware glass IR degradation.
#[allow(clippy::too_many_arguments)]
pub fn degrade_depth_slices_with_glass(
    depth: &[f32],
    h: usize,
    w: usize,
    rgb_u8: Option<(&[u8], usize)>,
    dark_mask: Option<&[u8]>,
    glass_mask: Option<&[u8]>,
    profile: &str,
    seed: u64,
) -> Result<(Vec<f32>, f64, f64, f64, Option<f64>), &'static str> {
    let total = h * w;
    if depth.len() < total {
        return Err("depth buffer smaller than h * w");
    }
    if let Some(gm) = glass_mask {
        if gm.len() < total {
            return Err("glass_mask buffer smaller than h * w");
        }
    }
    let Some(cfg) = profile_params(profile)? else {
        if total == 0 {
            let gf = glass_mask.map(|_| 0.0);
            return Ok((Vec::new(), 0.0, 0.0, 0.0, gf));
        }
        let mut valid_cnt = 0usize;
        let out: Vec<f32> = depth[..total].to_vec();
        for &v in &out {
            valid_cnt += (v > 0.0) as usize;
        }
        let vf = (valid_cnt as f64) / (total as f64);
        let gf = glass_mask.map(|gm| {
            let cnt = gm[..total].iter().filter(|&&v| v != 0).count();
            (cnt as f64) / (total as f64)
        });
        return Ok((out, vf, 1.0 - vf, 0.0, gf));
    };

    if total == 0 {
        let gf = glass_mask.map(|_| 0.0);
        return Ok((Vec::new(), 0.0, 0.0, 0.0, gf));
    }

    let mut rng = FastRng::new(seed);
    let dx = cfg.shift_x + (rng.next_u01(0) * 2.0 - 1.0) * cfg.shift_jitter;
    let dy = cfg.shift_y + (rng.next_u01(1) * 2.0 - 1.0) * cfg.shift_jitter;

    let col_src: Vec<isize> = (0..w)
        .map(|c| ((c as f64) - (dx as f64)).round_ties_even() as isize)
        .collect();
    let row_src: Vec<isize> = (0..h)
        .map(|r| ((r as f64) - (dy as f64)).round_ties_even() as isize)
        .collect();
    let uniform_shift_x = if col_src.windows(2).all(|win| win[1] == win[0] + 1) {
        Some(-col_src[0])
    } else {
        None
    };

    let low_h = (h / 12).max(8);
    let low_w = (w / 12).max(8);
    let mut low_noise = Vec::with_capacity(low_h * low_w);
    for i in 0..(low_h * low_w) {
        low_noise.push(rng.next_u01(i & 3));
    }
    let xtab = build_bilinear_x(low_w, w);
    let patch_thresh =
        estimate_bilinear_quantile(&low_noise, low_h, low_w, &xtab, h, w, cfg.patch_drop_prob);

    let (sp_h, sp_w, sp_noise, sp_xtab) = if cfg.disparity_fb > 0.0 {
        let sh = (h / 8).max(8);
        let sw = (w / 8).max(8);
        let mut sn = Vec::with_capacity(sh * sw);
        for i in 0..(sh * sw) {
            sn.push(irwin_hall4_u32(rng.next_u32_lane(i & 3)));
        }
        (sh, sw, sn, Some(build_bilinear_x(sw, w)))
    } else {
        (0, 0, Vec::new(), None)
    };

    let (g_h, g_w, g_noise, g_xtab) = if glass_mask.is_some() {
        let gh = (h / 10).max(8);
        let gw = (w / 10).max(8);
        let mut gn = Vec::with_capacity(gh * gw);
        for i in 0..(gh * gw) {
            gn.push(rng.next_u01(i & 3));
        }
        (gh, gw, gn, Some(build_bilinear_x(gw, w)))
    } else {
        (0, 0, Vec::new(), None)
    };

    let extra = ExtraFields {
        glass_mask,
        sp_noise: &sp_noise,
        sp_h,
        sp_w,
        sp_xtab: sp_xtab.as_ref(),
        g_noise: &g_noise,
        g_h,
        g_w,
        g_xtab: g_xtab.as_ref(),
    };

    let mut out = vec![0.0_f32; total];
    let n_threads = if total >= 65_536 {
        std::thread::available_parallelism()
            .map(|n| n.get().min(4))
            .unwrap_or(1)
            .min(h)
    } else {
        1
    };

    let rows_per = h.div_ceil(n_threads);
    let run_band = |index: usize, chunk: &mut [f32]| {
        let start = index * rows_per;
        let band_seed = seed ^ ((index as u64 + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15));
        degrade_row_band(
            depth,
            h,
            w,
            rgb_u8,
            dark_mask,
            cfg,
            &row_src,
            &col_src,
            uniform_shift_x,
            &low_noise,
            low_h,
            low_w,
            &xtab,
            patch_thresh,
            &extra,
            start,
            start + chunk.len() / w,
            chunk,
            band_seed,
        )
    };

    let (valid_count, edge_count, glass_count) = if n_threads == 1 {
        run_band(0, &mut out)
    } else {
        // Keep band boundaries and RNG streams fixed while the caller handles band zero.
        let (first, rest) = out.split_at_mut(rows_per * w);
        std::thread::scope(|scope| {
            let mut handles = Vec::with_capacity(n_threads - 1);
            for (i, chunk) in rest.chunks_mut(rows_per * w).enumerate() {
                handles.push(scope.spawn(move || run_band(i + 1, chunk)));
            }
            let (mut vc, mut ec, mut gc) = run_band(0, first);
            for handle in handles {
                let (v, e, g) = handle.join().unwrap_or((0, 0, 0));
                vc += v;
                ec += e;
                gc += g;
            }
            (vc, ec, gc)
        })
    };

    let valid_frac = (valid_count as f64) / (total as f64);
    let edge_frac = (edge_count as f64) / (total as f64);
    let glass_frac = glass_mask.map(|_| (glass_count as f64) / (total as f64));
    Ok((out, valid_frac, 1.0 - valid_frac, edge_frac, glass_frac))
}

#[inline]
pub fn degrade_depth_core<D: Fn(usize) -> f32, F: Fn(usize) -> f32>(
    depth_at: D,
    depth_len: usize,
    h: usize,
    w: usize,
    luma_at: Option<F>,
    profile: &str,
    seed: u64,
) -> Result<(Vec<f32>, f64, f64, f64), &'static str> {
    let total = h * w;
    if depth_len < total {
        return Err("depth buffer smaller than h * w");
    }
    let depth_vec: Vec<f32> = (0..total).map(depth_at).collect();
    let dark_mask = match (luma_at, profile_params(profile)?) {
        (Some(f), Some(cfg)) => Some(
            (0..total)
                .map(|i| (f(i) < cfg.dark_luma) as u8)
                .collect::<Vec<u8>>(),
        ),
        _ => None,
    };
    degrade_depth_slices(&depth_vec, h, w, None, dark_mask.as_deref(), profile, seed)
}

#[cfg(feature = "extension-module")]
fn build_dark_mask_from_rgb(
    py: Python<'_>,
    rgb_obj: &Bound<'_, PyAny>,
    h: usize,
    w: usize,
    dark_luma: f32,
) -> PyResult<Option<Vec<u8>>> {
    if rgb_obj.is_none() {
        return Ok(None);
    }
    let rgb_shape: Vec<usize> = rgb_obj.getattr("shape")?.extract()?;
    if rgb_shape.len() != 3 || rgb_shape[0] != h || rgb_shape[1] != w || rgb_shape[2] < 3 {
        return Ok(None);
    }
    let total = h * w;
    let ch = rgb_shape[2];
    let dark_luma_512 = (dark_luma * 512.0) as u32;
    let mut mask = vec![0_u8; total];

    #[allow(deprecated)]
    if let Ok(untyped) = PyUntypedBuffer::get(rgb_obj) {
        if untyped.dimensions() == 3
            && ElementType::from_format(untyped.format())
                == (ElementType::UnsignedInteger { bytes: 1 })
        {
            if let Ok(buf) = untyped.into_typed::<u8>() {
                if let Some(s) = buf.as_slice(py) {
                    if s.len() >= total * ch {
                        if ch == 3 {
                            for (dst, px) in mask.iter_mut().zip(s[..total * 3].chunks_exact(3)) {
                                let luma_512 = 153 * (px[0].get() as u32)
                                    + 301 * (px[1].get() as u32)
                                    + 58 * (px[2].get() as u32);
                                *dst = (luma_512 < dark_luma_512) as u8;
                            }
                        } else {
                            for (dst, px) in mask.iter_mut().zip(s[..total * ch].chunks_exact(ch)) {
                                let luma_512 = 153 * (px[0].get() as u32)
                                    + 301 * (px[1].get() as u32)
                                    + 58 * (px[2].get() as u32);
                                *dst = (luma_512 < dark_luma_512) as u8;
                            }
                        }
                        return Ok(Some(mask));
                    }
                }
            }
        }
    }

    let raw = read_u8_vec(rgb_obj)?;
    if raw.len() < total * ch {
        return Ok(None);
    }
    for (dst, px) in mask.iter_mut().zip(raw[..total * ch].chunks_exact(ch)) {
        let luma_512 = 153 * (px[0] as u32) + 301 * (px[1] as u32) + 58 * (px[2] as u32);
        *dst = (luma_512 < dark_luma_512) as u8;
    }
    Ok(Some(mask))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (depth_m, rgb=None, profile="d435i", seed=0, glass_mask=None))]
pub fn apply_depth_degradation(
    py: Python<'_>,
    depth_m: &Bound<'_, PyAny>,
    rgb: Option<&Bound<'_, PyAny>>,
    profile: &str,
    seed: i64,
    glass_mask: Option<&Bound<'_, PyAny>>,
) -> PyResult<(Py<PyAny>, Py<PyDict>)> {
    let shape: Vec<usize> = depth_m.getattr("shape")?.extract()?;
    if shape.len() < 2 {
        return Err(PyValueError::new_err("depth_m must be at least 2D"));
    }
    let (h, w) = (shape[0], shape[1]);
    let total = h * w;
    let mut depth_vec_opt: Option<Vec<f32>> = None;
    #[allow(deprecated)]
    if let Ok(untyped) = PyUntypedBuffer::get(depth_m) {
        if untyped.dimensions() >= 2
            && ElementType::from_format(untyped.format()) == (ElementType::Float { bytes: 4 })
        {
            if let Ok(buf) = untyped.into_typed::<f32>() {
                if let Some(s) = buf.as_slice(py) {
                    if s.len() >= total {
                        depth_vec_opt = Some(s[..total].iter().map(ReadOnlyCell::get).collect());
                    }
                }
            }
        }
    }
    let depth_vec = match depth_vec_opt {
        Some(v) => v,
        None => read_f32_vec(depth_m)?,
    };

    let cfg_opt = profile_params(profile).map_err(PyValueError::new_err)?;
    let dark_mask = match (cfg_opt, rgb) {
        (Some(cfg), Some(rgb_obj)) => build_dark_mask_from_rgb(py, rgb_obj, h, w, cfg.dark_luma)?,
        _ => None,
    };
    let glass_vec: Option<Vec<u8>> = match glass_mask {
        Some(gm_obj) if !gm_obj.is_none() => {
            let gm_arr = crate::py_array::ensure_array(py, gm_obj)?;
            let gm_shape: Vec<usize> = gm_arr.getattr("shape")?.extract()?;
            if gm_shape.len() < 2 || gm_shape[0] != h || gm_shape[1] != w {
                return Err(PyValueError::new_err(format!(
                    "glass_mask shape {:?} does not match depth shape ({h}, {w})",
                    &gm_shape[..gm_shape.len().min(2)]
                )));
            }
            let buf = mask_u8_buffer(&gm_arr)?;
            let raw = buf.to_vec(py)?;
            if raw.len() < total {
                return Err(PyValueError::new_err("glass_mask buffer smaller than h * w"));
            }
            Some(raw)
        }
        _ => None,
    };

    let (out, valid_frac, hole_frac, edge_frac, glass_frac) = degrade_depth_slices_with_glass(
        &depth_vec,
        h,
        w,
        None,
        dark_mask.as_deref(),
        glass_vec.as_deref(),
        profile,
        seed as u64,
    )
    .map_err(PyValueError::new_err)?;

    let out_arr = make_f32_array2(py, h, w, &out)?;
    let stats = PyDict::new(py);
    stats.set_item("valid_fraction", valid_frac)?;
    stats.set_item("hole_fraction", hole_frac)?;
    stats.set_item("edge_fraction", edge_frac)?;
    if let Some(gf) = glass_frac {
        stats.set_item("glass_fraction", gf)?;
    }
    Ok((out_arr, stats.unbind()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn seeded_row_tail() {
        // With three pixels left, each draws from lane zero. Check the next row's stream as well.
        let (depth, ..) = degrade_depth_slices(&[2.0; 63], 9, 7, None, None, "d435i", 7).unwrap();
        let mm = |i: usize| (depth[i] * 1000.0).round() as u16;
        assert_eq!([mm(4), mm(5), mm(6)], [0, 2009, 1979]);
        assert_eq!(
            [mm(9), mm(10), mm(11), mm(12), mm(13)],
            [1987, 1997, 1949, 1999, 2025]
        );
    }

    #[test]
    fn depth_degradation_injects_holes_and_is_deterministic() {
        let (h, w) = (120, 160);
        let mut clean = vec![5.2_f32; h * w];
        let mut rgb = vec![180_u8; h * w * 3];
        for r in 20..100 {
            for c in 60..100 {
                clean[r * w + c] = 2.4;
                let base = (r * w + c) * 3;
                rgb[base] = 35;
                rgb[base + 1] = 35;
                rgb[base + 2] = 35;
            }
        }

        let (none_out, vf_n, hf_n, ef_n) = degrade_depth_core(
            |idx| clean[idx],
            clean.len(),
            h,
            w,
            None::<fn(usize) -> f32>,
            "none",
            7,
        )
        .unwrap();
        assert_eq!(none_out, clean);
        assert!((vf_n - 1.0).abs() < 1e-12 && hf_n == 0.0 && ef_n == 0.0);

        let luma = |idx: usize| -> f32 {
            let b = idx * 3;
            0.299 * (rgb[b] as f32) + 0.587 * (rgb[b + 1] as f32) + 0.114 * (rgb[b + 2] as f32)
        };
        let (d1, vf1, hf1, ef1) =
            degrade_depth_core(|idx| clean[idx], clean.len(), h, w, Some(luma), "d435i", 7)
                .unwrap();
        let (d2, vf2, hf2, ef2) =
            degrade_depth_core(|idx| clean[idx], clean.len(), h, w, Some(luma), "d435i", 7)
                .unwrap();
        assert_eq!(d1, d2);
        assert_eq!((vf1, hf1, ef1), (vf2, hf2, ef2));
        assert!(hf1 > 0.05 && ef1 > 0.0 && vf1 < 0.95);

        let (_, _, hf_h, _) =
            degrade_depth_core(|idx| clean[idx], clean.len(), h, w, Some(luma), "harsh", 7)
                .unwrap();
        assert!(hf_h > hf1);
    }

    #[test]
    fn orbbec_355_calibration_range_and_glass_ir() {
        assert_eq!(normalize_profile("Gemini-335").unwrap(), "orbbec_355");
        assert_eq!(normalize_profile("355").unwrap(), "orbbec_355");
        assert!(normalize_profile("bad_profile").is_err());

        // 2.0 m planar target: RMSE <= 1.5% (30 mm) and high valid rate.
        let (h, w) = (120, 160);
        let plane_2m = vec![2.0_f32; h * w];
        let (out_2m, vf_2m, _, _, gf_none) = degrade_depth_slices_with_glass(
            &plane_2m,
            h,
            w,
            None,
            None,
            None,
            "orbbec_355",
            42,
        )
        .unwrap();
        assert!(gf_none.is_none());
        assert!(vf_2m > 0.90, "expected high valid fraction at 2m, got {vf_2m}");
        let mut sq_err = 0.0_f64;
        let mut n_val = 0usize;
        for &v in &out_2m {
            if v > 0.0 {
                let d = (v - 2.0_f32) as f64;
                sq_err += d * d;
                n_val += 1;
            }
        }
        let rmse = (sq_err / (n_val.max(1) as f64)).sqrt();
        assert!(rmse <= 0.03, "expected 2m RMSE <= 0.03m, got {rmse}");

        // Blind zone < 0.25m drops out; 8.5m far-field remains mostly measurable.
        let near = vec![0.22_f32; h * w];
        let (out_near, vf_near, ..) = degrade_depth_slices_with_glass(
            &near,
            h,
            w,
            None,
            None,
            None,
            "orbbec_355",
            42,
        )
        .unwrap();
        assert_eq!(vf_near, 0.0);
        assert!(out_near.iter().all(|&v| v == 0.0));

        let far = vec![8.5_f32; h * w];
        let (_, vf_far, ..) = degrade_depth_slices_with_glass(
            &far,
            h,
            w,
            None,
            None,
            None,
            "orbbec_355",
            42,
        )
        .unwrap();
        assert!(vf_far > 0.70, "expected 8.5m pass-rate > 0.70, got {vf_far}");

        // Glass mask injects substantial IR dropout + pass-through/specular scatter.
        let mut glass = vec![0_u8; h * w];
        for r in 20..100 {
            for c in 30..130 {
                glass[r * w + c] = 1;
            }
        }
        let (out_glass, _, _, _, gf) = degrade_depth_slices_with_glass(
            &plane_2m,
            h,
            w,
            None,
            None,
            Some(&glass),
            "gemini_355",
            7,
        )
        .unwrap();
        let gf_val = gf.expect("glass_fraction should be Some");
        assert!((gf_val - (80.0 * 100.0) / ((h * w) as f64)).abs() < 0.05);

        let mut g_holes = 0usize;
        let mut g_pass_or_spike = 0usize;
        let g_total = 80 * 96;
        for r in 20..100 {
            for c in 34..130 {
                let v = out_glass[r * w + c];
                if v == 0.0 {
                    g_holes += 1;
                } else if (v - 2.0_f32).abs() > 0.15 {
                    g_pass_or_spike += 1;
                }
            }
        }
        let hole_ratio = (g_holes as f64) / (g_total as f64);
        assert!(
            (0.45..=0.85).contains(&hole_ratio),
            "glass hole ratio out of range: {hole_ratio}"
        );
        assert!(g_pass_or_spike > 50, "expected glass pass/spike pixels, got {g_pass_or_spike}");
    }
}
