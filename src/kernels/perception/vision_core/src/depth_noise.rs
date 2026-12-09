//! Single-pass stereo-IR RGB-D depth degradation kernel (`d435i` and `harsh` profiles).

#[cfg(feature = "extension-module")]
use pyo3::buffer::{ElementType, PyUntypedBuffer, ReadOnlyCell};
#[cfg(feature = "extension-module")]
use pyo3::exceptions::PyValueError;
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;
#[cfg(feature = "extension-module")]
use pyo3::types::PyDict;

#[cfg(feature = "extension-module")]
use crate::py_array::{make_f32_array2, read_f32_vec, read_u8_vec};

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
    outlier_prob: f32,
    max_range: f32,
}

fn profile_params(profile: &str) -> Result<Option<NoiseParams>, &'static str> {
    match profile {
        "none" => Ok(None),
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
            outlier_prob: 0.005,
            max_range: 6.5,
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
            outlier_prob: 0.020,
            max_range: 5.5,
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
                imax_bits(imax_bits(row_pos[c - 2], row_pos[c - 1]), imax_bits(row_pos[c], row_pos[c + 1])),
                row_pos[c + 2],
            );
            mn_dst[c] = imin_bits(
                imin_bits(imin_bits(row_neg[c - 2], row_neg[c - 1]), imin_bits(row_neg[c], row_neg[c + 1])),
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
    r_start: usize,
    r_end: usize,
    out_band: &mut [f32],
    band_seed: u64,
) -> (usize, usize) {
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
                row_max[c] = imax_bits(imax_bits(imax_bits(m0[c], m1[c]), imax_bits(m2[c], m3[c])), m4[c]);
            }
            let n0 = &ring_hmin[((r - 2) % 5) * w..((r - 2) % 5) * w + w];
            let n1 = &ring_hmin[((r - 1) % 5) * w..((r - 1) % 5) * w + w];
            let n2 = &ring_hmin[(r % 5) * w..(r % 5) * w + w];
            let n3 = &ring_hmin[((r + 1) % 5) * w..((r + 1) % 5) * w + w];
            let n4 = &ring_hmin[((r + 2) % 5) * w..((r + 2) % 5) * w + w];
            for c in 0..w {
                row_min[c] = imin_bits(imin_bits(imin_bits(n0[c], n1[c]), imin_bits(n2[c], n3[c])), n4[c]);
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

        fill_bilinear_row(low_noise, low_h, low_w, xtab, r, h, &mut row_y, &mut row_patch);

        let row_off = r * w;
        if let Some((rgb, ch)) = rgb_u8 {
            let rgb_row = &rgb[row_off * ch..row_off * ch + w * ch];
            if ch == 3 {
                for (dst, px) in row_dark.iter_mut().zip(rgb_row.chunks_exact(3)) {
                    let luma_512 = 153 * (px[0] as u32) + 301 * (px[1] as u32) + 58 * (px[2] as u32);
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
        let mut row_valid = [0_u32; 4];
        let mut row_edge = [0_u32; 4];
        let mut c = 0usize;
        while c + 4 <= w {
            let r_u = FastRng::next4(&mut xs, &mut weyl);
            let r_g = FastRng::next4(&mut xs, &mut weyl);
            for lane in 0..4 {
                let cc = c + lane;
                let base_v = cur_val[cc];
                let valid = base_v > 0.0;
                let lmax_b = row_max[cc];
                let lmin_b = row_min[cc];
                let lmax = f32::from_bits(lmax_b as u32);
                let lmin = f32::from_bits(lmin_b as u32);
                let is_edge =
                    valid & (lmax_b > 0) & (lmin_b < 0x7F80_0000) & ((lmax - lmin) > cfg.edge_span_m);

                let ru = r_u[lane];
                let rg = r_g[lane];
                let rw = ru.wrapping_mul(0x9E37_79B1) ^ rg;
                let dark_hole = (row_dark[cc] != 0) & ((ru & 0xFFFF) < dark_thr_u16);
                let patch_hole = row_patch[cc] < patch_thresh;
                let e_draw = ru >> 16;
                let edge_drop = is_edge & (e_draw < edge_drop_u16);
                let edge_fly = is_edge & !edge_drop & (e_draw < edge_fly_u16);

                let u_fly = ((rw & 0xFFFF) as f32) * INV_U16;
                let gauss = irwin_hall4_u32(rg);
                let mut val = f32_select(edge_fly, lmin + u_fly * (lmax - lmin), base_v);
                let z_safe = fclamp_bits(val, 0.3, 12.0);
                let sigma = cfg.quad_a * (z_safe * z_safe) + cfg.lin_b * z_safe;
                val += gauss * sigma;

                let is_out = (rw >> 16) < out_thr_u16;
                let out_val = 0.35 + ((rw.rotate_right(7)) & 0xFFFF) as f32 * out_span;
                val = f32_select(is_out, out_val, val);

                let keep = valid
                    & !patch_hole
                    & !dark_hole
                    & !edge_drop
                    & (val >= 0.30)
                    & (val <= cfg.max_range);
                let val_q = quantize_mm(val);
                let keep_q = keep & (val_q > 0.0);
                out_row[cc] = f32_mask(keep_q, val_q);
                row_valid[lane] += keep_q as u32;
                row_edge[lane] += is_edge as u32;
            }
            c += 4;
        }
        valid_count += (row_valid[0] + row_valid[1] + row_valid[2] + row_valid[3]) as usize;
        edge_count += (row_edge[0] + row_edge[1] + row_edge[2] + row_edge[3]) as usize;
        while c < w {
            let base_v = cur_val[c];
            let valid = base_v > 0.0;
            let lmax_b = row_max[c];
            let lmin_b = row_min[c];
            let lmax = f32::from_bits(lmax_b as u32);
            let lmin = f32::from_bits(lmin_b as u32);
            let is_edge =
                valid & (lmax_b > 0) & (lmin_b < 0x7F80_0000) & ((lmax - lmin) > cfg.edge_span_m);

            let ru = FastRng::next4(&mut xs, &mut weyl)[0];
            let rg = FastRng::next4(&mut xs, &mut weyl)[0];
            let rw = ru.wrapping_mul(0x9E37_79B1) ^ rg;
            let dark_hole = (row_dark[c] != 0) & ((ru & 0xFFFF) < dark_thr_u16);
            let patch_hole = row_patch[c] < patch_thresh;
            let e_draw = ru >> 16;
            let edge_drop = is_edge & (e_draw < edge_drop_u16);
            let edge_fly = is_edge & !edge_drop & (e_draw < edge_fly_u16);

            let u_fly = ((rw & 0xFFFF) as f32) * INV_U16;
            let gauss = irwin_hall4_u32(rg);
            let mut val = f32_select(edge_fly, lmin + u_fly * (lmax - lmin), base_v);
            let z_safe = fclamp_bits(val, 0.3, 12.0);
            let sigma = cfg.quad_a * (z_safe * z_safe) + cfg.lin_b * z_safe;
            val += gauss * sigma;

            let is_out = (rw >> 16) < out_thr_u16;
            let out_val = 0.35 + ((rw.rotate_right(7)) & 0xFFFF) as f32 * out_span;
            val = f32_select(is_out, out_val, val);

            let keep = valid
                & !patch_hole
                & !dark_hole
                & !edge_drop
                & (val >= 0.30)
                & (val <= cfg.max_range);
            let val_q = quantize_mm(val);
            let keep_q = keep & (val_q > 0.0);
            out_row[c] = f32_mask(keep_q, val_q);
            valid_count += keep_q as usize;
            edge_count += is_edge as usize;
            c += 1;
        }
    }

    (valid_count, edge_count)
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
    let total = h * w;
    if depth.len() < total {
        return Err("depth buffer smaller than h * w");
    }
    let Some(cfg) = profile_params(profile)? else {
        if total == 0 {
            return Ok((Vec::new(), 0.0, 0.0, 0.0));
        }
        let mut valid_cnt = 0usize;
        let out: Vec<f32> = depth[..total].to_vec();
        for &v in &out {
            valid_cnt += (v > 0.0) as usize;
        }
        let vf = (valid_cnt as f64) / (total as f64);
        return Ok((out, vf, 1.0 - vf, 0.0));
    };

    if total == 0 {
        return Ok((Vec::new(), 0.0, 0.0, 0.0));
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
    let patch_thresh = estimate_bilinear_quantile(&low_noise, low_h, low_w, &xtab, h, w, cfg.patch_drop_prob);

    let mut out = vec![0.0_f32; total];
    let n_threads = if total >= 65_536 {
        std::thread::available_parallelism()
            .map(|n| n.get().min(4))
            .unwrap_or(1)
            .min(h)
    } else {
        1
    };

    let (valid_count, edge_count) = if n_threads <= 1 {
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
            0,
            h,
            &mut out,
            seed ^ 0x9E37_79B9_7F4A_7C15,
        )
    } else {
        let rows_per = h.div_ceil(n_threads);
        std::thread::scope(|scope| {
            let mut handles = Vec::with_capacity(n_threads);
            let mut r_cursor = 0usize;
            for (bi, chunk) in out.chunks_mut(rows_per * w).enumerate() {
                let band_rows = chunk.len() / w;
                let r_start = r_cursor;
                let r_end = r_start + band_rows;
                r_cursor = r_end;
                let row_src_ref = &row_src;
                let col_src_ref = &col_src;
                let low_ref = &low_noise;
                let xtab_ref = &xtab;
                let band_seed = seed ^ ((bi as u64 + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15));
                handles.push(scope.spawn(move || {
                    degrade_row_band(
                        depth,
                        h,
                        w,
                        rgb_u8,
                        dark_mask,
                        cfg,
                        row_src_ref,
                        col_src_ref,
                        uniform_shift_x,
                        low_ref,
                        low_h,
                        low_w,
                        xtab_ref,
                        patch_thresh,
                        r_start,
                        r_end,
                        chunk,
                        band_seed,
                    )
                }));
            }
            let mut vc = 0usize;
            let mut ec = 0usize;
            for handle in handles {
                let (v, e) = handle.join().unwrap_or((0, 0));
                vc += v;
                ec += e;
            }
            (vc, ec)
        })
    };

    let valid_frac = (valid_count as f64) / (total as f64);
    let edge_frac = (edge_count as f64) / (total as f64);
    Ok((out, valid_frac, 1.0 - valid_frac, edge_frac))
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
        (Some(f), Some(cfg)) => Some((0..total).map(|i| (f(i) < cfg.dark_luma) as u8).collect::<Vec<u8>>()),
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
            && ElementType::from_format(untyped.format()) == (ElementType::UnsignedInteger { bytes: 1 })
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
#[pyo3(signature = (depth_m, rgb=None, profile="d435i", seed=0))]
pub fn apply_depth_degradation(
    py: Python<'_>,
    depth_m: &Bound<'_, PyAny>,
    rgb: Option<&Bound<'_, PyAny>>,
    profile: &str,
    seed: i64,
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

    let (out, valid_frac, hole_frac, edge_frac) = degrade_depth_slices(
        &depth_vec,
        h,
        w,
        None,
        dark_mask.as_deref(),
        profile,
        seed as u64,
    )
    .map_err(PyValueError::new_err)?;

    let out_arr = make_f32_array2(py, h, w, &out)?;
    let stats = PyDict::new(py);
    stats.set_item("valid_fraction", valid_frac)?;
    stats.set_item("hole_fraction", hole_frac)?;
    stats.set_item("edge_fraction", edge_frac)?;
    Ok((out_arr, stats.unbind()))
}

#[cfg(test)]
mod tests {
    use super::*;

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
}
