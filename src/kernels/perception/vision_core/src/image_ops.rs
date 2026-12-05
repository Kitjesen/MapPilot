//! Pure-Rust image compute kernels: Laplacian blur variance and bilinear letterbox/NV12 resize.

#[cfg(feature = "extension-module")]
use pyo3::exceptions::PyValueError;
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;
#[cfg(feature = "extension-module")]
use pyo3::types::{PySlice, PyTuple};

#[cfg(feature = "extension-module")]
use crate::py_array::{
    ensure_array, make_f32_array4, make_u8_array_shape, read_f64_vec, read_u8_vec,
};

/// Exact 15-bit BT.601 BGR -> grayscale conversion matching OpenCV `COLOR_BGR2GRAY`.
#[inline]
fn bgr_to_gray_u8(b: u8, g: u8, r: u8) -> u8 {
    ((3735_u32 * b as u32 + 19235_u32 * g as u32 + 9798_u32 * r as u32 + 16384_u32) >> 15) as u8
}

#[inline]
fn reflect_101(idx: isize, len: usize) -> usize {
    if len <= 1 {
        return 0;
    }
    if idx < 0 {
        1
    } else if idx as usize >= len {
        len - 2
    } else {
        idx as usize
    }
}

/// Population variance of the 3x3 4-neighbor Laplacian (`[0,1,0; 1,-4,1; 0,1,0]`, BORDER_REFLECT_101)
/// on an `h x w` grayscale `u8` image. Matches `cv2.Laplacian(gray, cv2.CV_64F).var()` exactly.
pub fn laplacian_variance_gray_u8_core(gray: &[u8], h: usize, w: usize) -> f64 {
    if h == 0 || w == 0 || gray.len() < h * w {
        return 0.0;
    }
    if h == 1 && w == 1 {
        return 0.0;
    }

    let n = (h as i128) * (w as i128);
    let mut sum_l: i128 = 0;
    let mut sum_l2: i128 = 0;

    for y in 0..h {
        let y_up = reflect_101(y as isize - 1, h) * w;
        let y_mid = y * w;
        let y_dn = reflect_101(y as isize + 1, h) * w;

        // Left border (x = 0)
        {
            let x_l = reflect_101(-1, w);
            let x_r = reflect_101(1, w);
            let c = gray[y_mid] as i64;
            let l = gray[y_up] as i64
                + gray[y_dn] as i64
                + gray[y_mid + x_l] as i64
                + gray[y_mid + x_r] as i64
                - 4 * c;
            sum_l += l as i128;
            sum_l2 += (l * l) as i128;
        }

        // Interior columns (zero branch, SIMD-friendly)
        if w > 2 {
            let up_row = &gray[y_up..y_up + w];
            let mid_row = &gray[y_mid..y_mid + w];
            let dn_row = &gray[y_dn..y_dn + w];
            let mut row_s: i64 = 0;
            let mut row_s2: i64 = 0;
            for x in 1..(w - 1) {
                let l = up_row[x] as i64
                    + dn_row[x] as i64
                    + mid_row[x - 1] as i64
                    + mid_row[x + 1] as i64
                    - 4 * (mid_row[x] as i64);
                row_s += l;
                row_s2 += l * l;
            }
            sum_l += row_s as i128;
            sum_l2 += row_s2 as i128;
        }

        // Right border (x = w - 1)
        if w > 1 {
            let x = w - 1;
            let x_l = reflect_101(x as isize - 1, w);
            let x_r = reflect_101(x as isize + 1, w);
            let c = gray[y_mid + x] as i64;
            let l = gray[y_up + x] as i64
                + gray[y_dn + x] as i64
                + gray[y_mid + x_l] as i64
                + gray[y_mid + x_r] as i64
                - 4 * c;
            sum_l += l as i128;
            sum_l2 += (l * l) as i128;
        }
    }

    let numer = (n * sum_l2 - sum_l * sum_l) as f64;
    let denom = (n as f64) * (n as f64);
    (numer / denom).max(0.0)
}

/// Fused BGR -> grayscale (exact OpenCV 15-bit BT.601) + 3x3 Laplacian variance with 3-row ring buffer.
pub fn laplacian_variance_bgr_u8_core(bgr: &[u8], h: usize, w: usize) -> f64 {
    if h == 0 || w == 0 || bgr.len() < h * w * 3 {
        return 0.0;
    }
    if h == 1 && w == 1 {
        return 0.0;
    }

    let convert_row = |y: usize, dst: &mut [u8]| {
        let row = &bgr[y * w * 3..(y + 1) * w * 3];
        for (x, px) in row.chunks_exact(3).enumerate() {
            dst[x] = bgr_to_gray_u8(px[0], px[1], px[2]);
        }
    };

    if h == 1 {
        let mut r0 = vec![0u8; w];
        convert_row(0, &mut r0);
        return laplacian_variance_gray_u8_core(&r0, 1, w);
    }

    let mut ring = [vec![0u8; w], vec![0u8; w], vec![0u8; w]];
    convert_row(0, &mut ring[0]);
    convert_row(1, &mut ring[1]);

    let n = (h as i128) * (w as i128);
    let mut sum_l: i128 = 0;
    let mut sum_l2: i128 = 0;

    for y in 0..h {
        if y + 1 < h && y >= 1 {
            convert_row(y + 1, &mut ring[(y + 1) % 3]);
        }
        let up_idx = reflect_101(y as isize - 1, h) % 3;
        let mid_idx = y % 3;
        let dn_idx = reflect_101(y as isize + 1, h) % 3;

        let up_row = &ring[up_idx];
        let mid_row = &ring[mid_idx];
        let dn_row = &ring[dn_idx];

        let mut row_s: i64 = 0;
        let mut row_s2: i64 = 0;

        {
            let x_l = reflect_101(-1, w);
            let x_r = reflect_101(1, w);
            let l = up_row[0] as i64 + dn_row[0] as i64 + mid_row[x_l] as i64 + mid_row[x_r] as i64
                - 4 * (mid_row[0] as i64);
            row_s += l;
            row_s2 += l * l;
        }
        if w > 2 {
            for x in 1..(w - 1) {
                let l = up_row[x] as i64
                    + dn_row[x] as i64
                    + mid_row[x - 1] as i64
                    + mid_row[x + 1] as i64
                    - 4 * (mid_row[x] as i64);
                row_s += l;
                row_s2 += l * l;
            }
        }
        if w > 1 {
            let x = w - 1;
            let x_l = reflect_101(x as isize - 1, w);
            let x_r = reflect_101(x as isize + 1, w);
            let l = up_row[x] as i64 + dn_row[x] as i64 + mid_row[x_l] as i64 + mid_row[x_r] as i64
                - 4 * (mid_row[x] as i64);
            row_s += l;
            row_s2 += l * l;
        }

        sum_l += row_s as i128;
        sum_l2 += row_s2 as i128;
    }

    let numer = (n * sum_l2 - sum_l * sum_l) as f64;
    let denom = (n as f64) * (n as f64);
    (numer / denom).max(0.0)
}

/// Population variance of the 3x3 4-neighbor Laplacian on a generic `f64` grayscale image.
pub fn laplacian_variance_gray_f64_core(gray: &[f64], h: usize, w: usize) -> f64 {
    if h == 0 || w == 0 || gray.len() < h * w {
        return 0.0;
    }
    let n = h * w;
    let mut lap = Vec::with_capacity(n);
    let mut sum = 0.0_f64;

    for y in 0..h {
        let y_up = reflect_101(y as isize - 1, h) * w;
        let y_mid = y * w;
        let y_dn = reflect_101(y as isize + 1, h) * w;
        for x in 0..w {
            let x_l = reflect_101(x as isize - 1, w);
            let x_r = reflect_101(x as isize + 1, w);
            let l = gray[y_up + x] + gray[y_dn + x] + gray[y_mid + x_l] + gray[y_mid + x_r]
                - 4.0 * gray[y_mid + x];
            sum += l;
            lap.push(l);
        }
    }

    let mean = sum / (n as f64);
    let mut sq = 0.0_f64;
    for &l in &lap {
        let d = l - mean;
        sq += d * d;
    }
    sq / (n as f64)
}

struct BilinearAxis {
    i0: Vec<usize>,
    i1: Vec<usize>,
    w0: Vec<u32>,
    w1: Vec<u32>,
}

/// Build half-pixel-centered 11-bit fixed-point bilinear interpolation tables (matching OpenCV geometry).
fn build_bilinear_axis(src_len: usize, dst_len: usize) -> BilinearAxis {
    let mut i0 = Vec::with_capacity(dst_len);
    let mut i1 = Vec::with_capacity(dst_len);
    let mut w0 = Vec::with_capacity(dst_len);
    let mut w1 = Vec::with_capacity(dst_len);
    let scale = (src_len as f64) / (dst_len as f64);
    let last = src_len.saturating_sub(1);

    for d in 0..dst_len {
        let f = ((d as f64) + 0.5) * scale - 0.5;
        let idx = f.floor() as isize;
        let frac = if idx < 0 || idx as usize >= last {
            0.0
        } else {
            f - (idx as f64)
        };
        let c0 = idx.clamp(0, last as isize) as usize;
        let c1 = (idx + 1).clamp(0, last as isize) as usize;
        let a1 = (frac * 2048.0).round() as u32;
        let a0 = 2048_u32 - a1;
        i0.push(c0);
        i1.push(c1);
        w0.push(a0);
        w1.push(a1);
    }

    BilinearAxis { i0, i1, w0, w1 }
}

/// Bilinear resize of an interleaved `u8` image `(src_h, src_w, ch)` into `dst` `(dst_h, dst_w, ch)`
/// with destination row stride `dst_row_stride` bytes and starting byte offset `dst_offset`.
#[allow(clippy::too_many_arguments)]
pub fn bilinear_resize_u8_into(
    src: &[u8],
    src_h: usize,
    src_w: usize,
    ch: usize,
    dst: &mut [u8],
    dst_h: usize,
    dst_w: usize,
    dst_row_stride: usize,
    dst_offset: usize,
) {
    if src_h == 0 || src_w == 0 || dst_h == 0 || dst_w == 0 || ch == 0 {
        return;
    }

    let row_bytes = dst_w * ch;
    if src_h == dst_h && src_w == dst_w {
        for y in 0..dst_h {
            let s_off = y * src_w * ch;
            let d_off = dst_offset + y * dst_row_stride;
            dst[d_off..d_off + row_bytes].copy_from_slice(&src[s_off..s_off + row_bytes]);
        }
        return;
    }

    let ax_x = build_bilinear_axis(src_w, dst_w);
    let ax_y = build_bilinear_axis(src_h, dst_h);
    let src_stride = src_w * ch;

    match ch {
        1 => {
            for y in 0..dst_h {
                let r0 = &src[ax_y.i0[y] * src_stride..(ax_y.i0[y] + 1) * src_stride];
                let r1 = &src[ax_y.i1[y] * src_stride..(ax_y.i1[y] + 1) * src_stride];
                let wy0 = ax_y.w0[y];
                let wy1 = ax_y.w1[y];
                let d_row = &mut dst[dst_offset + y * dst_row_stride..dst_offset + y * dst_row_stride + dst_w];
                for x in 0..dst_w {
                    let x0 = ax_x.i0[x];
                    let x1 = ax_x.i1[x];
                    let wx0 = ax_x.w0[x];
                    let wx1 = ax_x.w1[x];
                    let h0 = r0[x0] as u32 * wx0 + r0[x1] as u32 * wx1;
                    let h1 = r1[x0] as u32 * wx0 + r1[x1] as u32 * wx1;
                    let val = ((h0 as u64 * wy0 as u64 + h1 as u64 * wy1 as u64 + (1 << 21)) >> 22) as u8;
                    d_row[x] = val;
                }
            }
        }
        2 => {
            for y in 0..dst_h {
                let r0 = &src[ax_y.i0[y] * src_stride..(ax_y.i0[y] + 1) * src_stride];
                let r1 = &src[ax_y.i1[y] * src_stride..(ax_y.i1[y] + 1) * src_stride];
                let wy0 = ax_y.w0[y] as u64;
                let wy1 = ax_y.w1[y] as u64;
                let d_row =
                    &mut dst[dst_offset + y * dst_row_stride..dst_offset + y * dst_row_stride + dst_w * 2];
                for x in 0..dst_w {
                    let x0 = ax_x.i0[x] * 2;
                    let x1 = ax_x.i1[x] * 2;
                    let wx0 = ax_x.w0[x];
                    let wx1 = ax_x.w1[x];
                    for c in 0..2 {
                        let h0 = r0[x0 + c] as u32 * wx0 + r0[x1 + c] as u32 * wx1;
                        let h1 = r1[x0 + c] as u32 * wx0 + r1[x1 + c] as u32 * wx1;
                        d_row[x * 2 + c] =
                            ((h0 as u64 * wy0 + h1 as u64 * wy1 + (1 << 21)) >> 22) as u8;
                    }
                }
            }
        }
        3 => {
            for y in 0..dst_h {
                let r0 = &src[ax_y.i0[y] * src_stride..(ax_y.i0[y] + 1) * src_stride];
                let r1 = &src[ax_y.i1[y] * src_stride..(ax_y.i1[y] + 1) * src_stride];
                let wy0 = ax_y.w0[y] as u64;
                let wy1 = ax_y.w1[y] as u64;
                let d_row =
                    &mut dst[dst_offset + y * dst_row_stride..dst_offset + y * dst_row_stride + dst_w * 3];
                for x in 0..dst_w {
                    let x0 = ax_x.i0[x] * 3;
                    let x1 = ax_x.i1[x] * 3;
                    let wx0 = ax_x.w0[x];
                    let wx1 = ax_x.w1[x];
                    for c in 0..3 {
                        let h0 = r0[x0 + c] as u32 * wx0 + r0[x1 + c] as u32 * wx1;
                        let h1 = r1[x0 + c] as u32 * wx0 + r1[x1 + c] as u32 * wx1;
                        d_row[x * 3 + c] =
                            ((h0 as u64 * wy0 + h1 as u64 * wy1 + (1 << 21)) >> 22) as u8;
                    }
                }
            }
        }
        _ => {
            for y in 0..dst_h {
                let r0 = &src[ax_y.i0[y] * src_stride..(ax_y.i0[y] + 1) * src_stride];
                let r1 = &src[ax_y.i1[y] * src_stride..(ax_y.i1[y] + 1) * src_stride];
                let wy0 = ax_y.w0[y] as u64;
                let wy1 = ax_y.w1[y] as u64;
                let d_row =
                    &mut dst[dst_offset + y * dst_row_stride..dst_offset + y * dst_row_stride + row_bytes];
                for x in 0..dst_w {
                    let x0 = ax_x.i0[x] * ch;
                    let x1 = ax_x.i1[x] * ch;
                    let wx0 = ax_x.w0[x];
                    let wx1 = ax_x.w1[x];
                    for c in 0..ch {
                        let h0 = r0[x0 + c] as u32 * wx0 + r0[x1 + c] as u32 * wx1;
                        let h1 = r1[x0 + c] as u32 * wx0 + r1[x1 + c] as u32 * wx1;
                        d_row[x * ch + c] =
                            ((h0 as u64 * wy0 + h1 as u64 * wy1 + (1 << 21)) >> 22) as u8;
                    }
                }
            }
        }
    }
}

/// Bilinear letterbox resize of an `h0 x w0 x ch` `u8` image onto a `target_size x target_size x ch` canvas.
/// Returns `(canvas, scale, pad_x, pad_y)`.
pub fn letterbox_resize_u8_core(
    src: &[u8],
    h0: usize,
    w0: usize,
    ch: usize,
    target_size: usize,
    pad_value: u8,
) -> Result<(Vec<u8>, f64, usize, usize), &'static str> {
    if h0 == 0 || w0 == 0 || ch == 0 || target_size == 0 {
        return Err("image dimensions and target_size must be positive");
    }
    if src.len() < h0 * w0 * ch {
        return Err("source buffer smaller than h0 * w0 * ch");
    }

    let scale = ((target_size as f64) / (h0 as f64)).min((target_size as f64) / (w0 as f64));
    let nh = ((h0 as f64) * scale) as usize;
    let nw = ((w0 as f64) * scale) as usize;
    let nh = nh.clamp(1, target_size);
    let nw = nw.clamp(1, target_size);
    let pad_x = (target_size - nw) / 2;
    let pad_y = (target_size - nh) / 2;

    let mut canvas = vec![pad_value; target_size * target_size * ch];
    let dst_stride = target_size * ch;
    let dst_offset = (pad_y * target_size + pad_x) * ch;
    bilinear_resize_u8_into(src, h0, w0, ch, &mut canvas, nh, nw, dst_stride, dst_offset);
    Ok((canvas, scale, pad_x, pad_y))
}

/// Bilinear letterbox resize for packed NV12 `(h0 * 3 / 2, w0)` into `(y_plane, uv_plane, scale, pad_x, pad_y)`.
/// Output Y has layout `(1, sz, sz, 1)` and UV has layout `(1, sz/2, sz/2, 2)`.
pub fn letterbox_nv12_core(
    nv12: &[u8],
    h0: usize,
    w0: usize,
    target_size: usize,
    pad_y_val: u8,
    pad_uv_val: u8,
) -> Result<(Vec<u8>, Vec<u8>, f64, usize, usize), &'static str> {
    if h0 < 2 || w0 < 2 || target_size < 2 || target_size % 2 != 0 {
        return Err("NV12 dimensions must be >= 2 and target_size must be even");
    }
    if h0 % 2 != 0 || w0 % 2 != 0 {
        return Err("NV12 source height and width must be even");
    }
    let y_bytes = h0 * w0;
    let uv_bytes = (h0 / 2) * w0;
    if nv12.len() < y_bytes + uv_bytes {
        return Err("NV12 source buffer smaller than h0 * w0 * 3 / 2");
    }

    let half = target_size / 2;
    let scale = ((target_size as f64) / (h0 as f64)).min((target_size as f64) / (w0 as f64));
    let nw = ((((w0 as f64) * scale) as usize) & !1).clamp(2, target_size);
    let nh = ((((h0 as f64) * scale) as usize) & !1).clamp(2, target_size);
    let pad_x = ((target_size - nw) / 2) & !1;
    let pad_y = ((target_size - nh) / 2) & !1;

    let mut y_out = vec![pad_y_val; target_size * target_size];
    let mut uv_out = vec![pad_uv_val; half * half * 2];

    let y_src = &nv12[..y_bytes];
    let uv_src = &nv12[y_bytes..y_bytes + uv_bytes];

    bilinear_resize_u8_into(
        y_src,
        h0,
        w0,
        1,
        &mut y_out,
        nh,
        nw,
        target_size,
        pad_y * target_size + pad_x,
    );
    bilinear_resize_u8_into(
        uv_src,
        h0 / 2,
        w0 / 2,
        2,
        &mut uv_out,
        nh / 2,
        nw / 2,
        half * 2,
        (pad_y / 2) * (half * 2) + pad_x,
    );

    Ok((y_out, uv_out, scale, pad_x, pad_y))
}

/// Fused BGR `(h0, w0, 3)` bilinear letterbox + BT.601 studio-range NV12 conversion
/// matching OpenCV `COLOR_BGR2YUV_I420` + UV interleave for BPU inference.
pub fn letterbox_bgr_to_nv12_core(
    bgr: &[u8],
    h0: usize,
    w0: usize,
    target_size: usize,
    pad_value: u8,
) -> Result<(Vec<u8>, Vec<u8>, f64, usize, usize), &'static str> {
    if target_size < 2 || target_size % 2 != 0 {
        return Err("target_size must be positive and even");
    }
    let (canvas, scale, pad_x, pad_y) =
        letterbox_resize_u8_core(bgr, h0, w0, 3, target_size, pad_value)?;

    let half = target_size / 2;
    let mut y_out = vec![0u8; target_size * target_size];
    let mut uv_out = vec![0u8; half * half * 2];

    // Studio-range BT.601 matching OpenCV BGR2YUV_I420 (top-left 2x2 chroma subsampling).
    for y in 0..target_size {
        let row_bgr = &canvas[y * target_size * 3..(y + 1) * target_size * 3];
        let row_y = &mut y_out[y * target_size..(y + 1) * target_size];
        if y % 2 == 0 {
            let row_uv = &mut uv_out[(y / 2) * half * 2..(y / 2 + 1) * half * 2];
            for x in 0..target_size {
                let off = x * 3;
                let b = row_bgr[off] as i32;
                let g = row_bgr[off + 1] as i32;
                let r = row_bgr[off + 2] as i32;
                let yv = (((4211 * r + 8258 * g + 1606 * b + 8192) >> 14) + 16).clamp(0, 255) as u8;
                row_y[x] = yv;
                if x % 2 == 0 {
                    let u = (((-2425 * r - 4768 * g + 7193 * b + 8192) >> 14) + 128).clamp(0, 255)
                        as u8;
                    let v = (((7193 * r - 6029 * g - 1164 * b + 8192) >> 14) + 128).clamp(0, 255)
                        as u8;
                    row_uv[x] = u;
                    row_uv[x + 1] = v;
                }
            }
        } else {
            for x in 0..target_size {
                let off = x * 3;
                let b = row_bgr[off] as i32;
                let g = row_bgr[off + 1] as i32;
                let r = row_bgr[off + 2] as i32;
                row_y[x] =
                    (((4211 * r + 8258 * g + 1606 * b + 8192) >> 14) + 16).clamp(0, 255) as u8;
            }
        }
    }

    Ok((y_out, uv_out, scale, pad_x, pad_y))
}

#[inline]
fn py_round_usize(val: f64) -> usize {
    val.round_ties_even().max(0.0) as usize
}

/// Fused BGR `(h0, w0, 3)` bilinear letterbox + BGR->RGB + `/255.0` + NCHW `(1, 3, sz, sz)` `f32`
/// matching `YoloTensorRTDetector._letterbox`.
pub fn letterbox_bgr_to_nchw_f32_core(
    bgr: &[u8],
    h0: usize,
    w0: usize,
    target_size: usize,
    pad_value: u8,
) -> Result<(Vec<f32>, f64, usize, usize), &'static str> {
    if h0 == 0 || w0 == 0 || target_size == 0 {
        return Err("image dimensions and target_size must be positive");
    }
    if bgr.len() < h0 * w0 * 3 {
        return Err("source buffer smaller than h0 * w0 * 3");
    }

    let scale = ((target_size as f64) / (h0 as f64)).min((target_size as f64) / (w0 as f64));
    let nw = py_round_usize((w0 as f64) * scale).clamp(1, target_size);
    let nh = py_round_usize((h0 as f64) * scale).clamp(1, target_size);
    let horizontal = ((target_size - nw) as f64) / 2.0;
    let vertical = ((target_size - nh) as f64) / 2.0;
    let left = py_round_usize(horizontal - 0.1).min(target_size - nw);
    let top = py_round_usize(vertical - 0.1).min(target_size - nh);

    let mut canvas = vec![pad_value; target_size * target_size * 3];
    bilinear_resize_u8_into(
        bgr,
        h0,
        w0,
        3,
        &mut canvas,
        nh,
        nw,
        target_size * 3,
        (top * target_size + left) * 3,
    );

    let plane = target_size * target_size;
    let mut nchw = vec![0.0_f32; 3 * plane];
    let (ch_r, rest) = nchw.split_at_mut(plane);
    let (ch_g, ch_b) = rest.split_at_mut(plane);
    let inv255 = 1.0_f32 / 255.0_f32;
    for (idx, px) in canvas.chunks_exact(3).enumerate() {
        ch_b[idx] = (px[0] as f32) * inv255;
        ch_g[idx] = (px[1] as f32) * inv255;
        ch_r[idx] = (px[2] as f32) * inv255;
    }

    Ok((nchw, scale, left, top))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
pub fn laplacian_variance(py: Python<'_>, image: &Bound<'_, PyAny>) -> PyResult<f64> {
    let arr = ensure_array(py, image)?;
    let ndim: usize = arr.getattr("ndim")?.extract()?;
    let shape: Vec<usize> = arr.getattr("shape")?.extract()?;
    let dtype_str: String = arr.getattr("dtype")?.getattr("str")?.extract()?;

    match ndim {
        2 => {
            let (h, w) = (shape[0], shape[1]);
            if h == 0 || w == 0 {
                return Ok(0.0);
            }
            if dtype_str == "|u1" {
                let data = read_u8_vec(&arr)?;
                Ok(laplacian_variance_gray_u8_core(&data, h, w))
            } else {
                let data = read_f64_vec(&arr)?;
                Ok(laplacian_variance_gray_f64_core(&data, h, w))
            }
        }
        3 => {
            let (h, w, ch) = (shape[0], shape[1], shape[2]);
            if h == 0 || w == 0 {
                return Ok(0.0);
            }
            if ch != 3 {
                return Err(PyValueError::new_err(
                    "3D image for laplacian_variance must have 3 BGR channels",
                ));
            }
            let data = read_u8_vec(&arr)?;
            Ok(laplacian_variance_bgr_u8_core(&data, h, w))
        }
        _ => Err(PyValueError::new_err(
            "laplacian_variance expects a 2D grayscale or 3D BGR image",
        )),
    }
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (image, target_size, pad_value=114))]
pub fn letterbox_resize(
    py: Python<'_>,
    image: &Bound<'_, PyAny>,
    target_size: usize,
    pad_value: u8,
) -> PyResult<(Py<PyAny>, f64, usize, usize)> {
    let arr = ensure_array(py, image)?;
    let ndim: usize = arr.getattr("ndim")?.extract()?;
    let shape: Vec<usize> = arr.getattr("shape")?.extract()?;
    let (h0, w0, ch, is_2d) = match ndim {
        2 => (shape[0], shape[1], 1usize, true),
        3 => (shape[0], shape[1], shape[2], false),
        _ => {
            return Err(PyValueError::new_err(
                "letterbox_resize expects a 2D or 3D uint8 array",
            ))
        }
    };
    let data = read_u8_vec(&arr)?;
    let (canvas, scale, pad_x, pad_y) =
        letterbox_resize_u8_core(&data, h0, w0, ch, target_size, pad_value)
            .map_err(PyValueError::new_err)?;
    let out_arr = if is_2d {
        make_u8_array_shape(py, &[target_size, target_size], &canvas)?
    } else {
        make_u8_array_shape(py, &[target_size, target_size, ch], &canvas)?
    };
    Ok((out_arr, scale, pad_x, pad_y))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (nv12, h0, w0, target_size, pad_y_val=114, pad_uv_val=128))]
pub fn letterbox_nv12(
    py: Python<'_>,
    nv12: &Bound<'_, PyAny>,
    h0: usize,
    w0: usize,
    target_size: usize,
    pad_y_val: u8,
    pad_uv_val: u8,
) -> PyResult<(Py<PyAny>, Py<PyAny>, f64, usize, usize)> {
    let arr = ensure_array(py, nv12)?;
    let ndim: usize = arr.getattr("ndim")?.extract()?;
    let total_rows = h0 + h0 / 2;
    let sub = if ndim == 2 {
        let shape: Vec<usize> = arr.getattr("shape")?.extract()?;
        if shape[0] == total_rows && shape[1] == w0 {
            arr
        } else {
            let sy = PySlice::new(py, 0, total_rows as isize, 1);
            let sx = PySlice::new(py, 0, w0 as isize, 1);
            arr.get_item(PyTuple::new(py, &[&sy, &sx])?)?
        }
    } else if ndim == 1 {
        arr
    } else {
        return Err(PyValueError::new_err(
            "letterbox_nv12 expects a 1D or 2D uint8 NV12 buffer",
        ));
    };
    let raw = read_u8_vec(&sub)?;
    let (y_out, uv_out, scale, pad_x, pad_y) =
        letterbox_nv12_core(&raw, h0, w0, target_size, pad_y_val, pad_uv_val)
            .map_err(PyValueError::new_err)?;
    let half = target_size / 2;
    let y_arr = make_u8_array_shape(py, &[1, target_size, target_size, 1], &y_out)?;
    let uv_arr = make_u8_array_shape(py, &[1, half, half, 2], &uv_out)?;
    Ok((y_arr, uv_arr, scale, pad_x, pad_y))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (bgr, target_size, pad_value=114))]
pub fn letterbox_bgr_to_nv12(
    py: Python<'_>,
    bgr: &Bound<'_, PyAny>,
    target_size: usize,
    pad_value: u8,
) -> PyResult<(Py<PyAny>, Py<PyAny>, f64, usize, usize)> {
    let arr = ensure_array(py, bgr)?;
    let ndim: usize = arr.getattr("ndim")?.extract()?;
    let shape: Vec<usize> = arr.getattr("shape")?.extract()?;
    if ndim != 3 || shape[2] != 3 {
        return Err(PyValueError::new_err(
            "letterbox_bgr_to_nv12 expects an HxWx3 uint8 BGR image",
        ));
    }
    let raw = read_u8_vec(&arr)?;
    let (y_out, uv_out, scale, pad_x, pad_y) =
        letterbox_bgr_to_nv12_core(&raw, shape[0], shape[1], target_size, pad_value)
            .map_err(PyValueError::new_err)?;
    let half = target_size / 2;
    let y_arr = make_u8_array_shape(py, &[1, target_size, target_size, 1], &y_out)?;
    let uv_arr = make_u8_array_shape(py, &[1, half, half, 2], &uv_out)?;
    Ok((y_arr, uv_arr, scale, pad_x, pad_y))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (bgr, target_size, pad_value=114))]
pub fn letterbox_bgr_to_nchw_f32(
    py: Python<'_>,
    bgr: &Bound<'_, PyAny>,
    target_size: usize,
    pad_value: u8,
) -> PyResult<(Py<PyAny>, f64, usize, usize)> {
    let arr = ensure_array(py, bgr)?;
    let ndim: usize = arr.getattr("ndim")?.extract()?;
    let shape: Vec<usize> = arr.getattr("shape")?.extract()?;
    if ndim != 3 || shape[2] != 3 {
        return Err(PyValueError::new_err(
            "letterbox_bgr_to_nchw_f32 expects an HxWx3 uint8 BGR image",
        ));
    }
    let raw = read_u8_vec(&arr)?;
    let (nchw, scale, left, top) =
        letterbox_bgr_to_nchw_f32_core(&raw, shape[0], shape[1], target_size, pad_value)
            .map_err(PyValueError::new_err)?;
    let out_arr = make_f32_array4(py, 1, 3, target_size, target_size, &nchw)?;
    Ok((out_arr, scale, left, top))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn laplacian_uniform_is_zero_and_checkerboard_is_high() {
        let uniform = vec![128u8; 64 * 64];
        assert_eq!(laplacian_variance_gray_u8_core(&uniform, 64, 64), 0.0);

        let mut checker = vec![0u8; 64 * 64];
        for y in 0..64 {
            for x in 0..64 {
                if (x + y) % 2 == 0 {
                    checker[y * 64 + x] = 255;
                }
            }
        }
        let var = laplacian_variance_gray_u8_core(&checker, 64, 64);
        assert!(var > 100_000.0, "expected high checkerboard variance, got {var}");
    }

    #[test]
    fn laplacian_bgr_matches_preconverted_gray_exactly() {
        let (h, w) = (17, 23);
        let mut bgr = Vec::with_capacity(h * w * 3);
        let mut gray = Vec::with_capacity(h * w);
        for i in 0..(h * w) {
            let b = ((i * 37) % 256) as u8;
            let g = ((i * 73 + 11) % 256) as u8;
            let r = ((i * 131 + 29) % 256) as u8;
            bgr.extend_from_slice(&[b, g, r]);
            gray.push(bgr_to_gray_u8(b, g, r));
        }
        let v_bgr = laplacian_variance_bgr_u8_core(&bgr, h, w);
        let v_gray = laplacian_variance_gray_u8_core(&gray, h, w);
        assert!((v_bgr - v_gray).abs() < 1e-12);
    }

    #[test]
    fn laplacian_handles_degenerate_dimensions() {
        assert_eq!(laplacian_variance_gray_u8_core(&[], 0, 0), 0.0);
        assert_eq!(laplacian_variance_gray_u8_core(&[42], 1, 1), 0.0);
        let row = [0u8, 100, 0, 100];
        let v_u8 = laplacian_variance_gray_u8_core(&row, 1, 4);
        let v_f64 = laplacian_variance_gray_f64_core(&[0.0, 100.0, 0.0, 100.0], 1, 4);
        assert!((v_u8 - v_f64).abs() < 1e-12);
        assert!(v_u8 > 0.0);
    }

    #[test]
    fn letterbox_resize_preserves_border_and_exact_1to1_copy() {
        let (h0, w0, sz) = (48, 64, 64);
        let src: Vec<u8> = (0..(h0 * w0 * 3)).map(|i| (i % 251) as u8).collect();
        let (canvas, scale, pad_x, pad_y) =
            letterbox_resize_u8_core(&src, h0, w0, 3, sz, 114).unwrap();
        assert_eq!(scale, 1.0);
        assert_eq!((pad_x, pad_y), (0, 8));
        // Top and bottom letterbox borders stay 114.
        assert!(canvas[..8 * sz * 3].iter().all(|&v| v == 114));
        assert!(canvas[(8 + h0) * sz * 3..].iter().all(|&v| v == 114));
        // Interior matches source byte-for-byte.
        assert_eq!(&canvas[8 * sz * 3..(8 + h0) * sz * 3], &src[..]);
    }

    #[test]
    fn letterbox_nv12_copies_1to1_and_downscales_cleanly() {
        let (h0, w0, sz) = (48, 64, 64);
        let mut nv12 = vec![0u8; h0 * w0 * 3 / 2];
        for i in 0..(h0 * w0) {
            nv12[i] = (i % 256) as u8;
        }
        nv12[h0 * w0..].fill(90);

        let (y, uv, scale, px, py) = letterbox_nv12_core(&nv12, h0, w0, sz, 114, 128).unwrap();
        assert_eq!((scale, px, py), (1.0, 0, 8));
        assert!(y[..8 * sz].iter().all(|&v| v == 114));
        assert_eq!(&y[8 * sz..(8 + h0) * sz], &nv12[..h0 * w0]);
        assert!(uv[..4 * sz].iter().all(|&v| v == 128));
        assert!(uv[4 * sz..(4 + h0 / 2) * sz].iter().all(|&v| v == 90));

        // Downscale 128x64 -> 64x64 (nw=32, nh=64, pad_x=16, pad_y=0)
        let tall = vec![200u8; 128 * 64 * 3 / 2];
        let (y2, uv2, s2, px2, py2) = letterbox_nv12_core(&tall, 128, 64, 64, 114, 128).unwrap();
        assert_eq!((s2, px2, py2), (0.5, 16, 0));
        assert_eq!(y2[0], 114);
        assert_eq!(y2[16], 200);
        assert_eq!(uv2[0], 128);
        assert_eq!(uv2[16], 200);
    }

    #[test]
    fn letterbox_bgr_to_nv12_maps_pad_gray_to_114_128_128() {
        let src = vec![114u8; 48 * 64 * 3];
        let (y, uv, scale, px, py) = letterbox_bgr_to_nv12_core(&src, 48, 64, 64, 114).unwrap();
        assert_eq!((scale, px, py), (1.0, 0, 8));
        assert!(y.iter().all(|&v| v == 114));
        assert!(uv.iter().all(|&v| v == 128));
    }

    #[test]
    fn letterbox_bgr_to_nchw_f32_swaps_bgr_to_rgb_and_normalizes() {
        let mut src = Vec::with_capacity(48 * 64 * 3);
        for _ in 0..(48 * 64) {
            src.extend_from_slice(&[10u8, 20u8, 30u8]);
        }
        let (nchw, scale, left, top) =
            letterbox_bgr_to_nchw_f32_core(&src, 48, 64, 64, 114).unwrap();
        assert_eq!((scale, left, top), (1.0, 0, 8));
        let plane = 64 * 64;
        // Pad border pixel (0, 0)
        assert!((nchw[0] - 114.0 / 255.0).abs() < 1e-6);
        assert!((nchw[plane] - 114.0 / 255.0).abs() < 1e-6);
        assert!((nchw[2 * plane] - 114.0 / 255.0).abs() < 1e-6);
        // Interior pixel (y=10, x=10): BGR (10,20,30) -> RGB (30,20,10)/255
        let idx = 10 * 64 + 10;
        assert!((nchw[idx] - 30.0 / 255.0).abs() < 1e-6);
        assert!((nchw[plane + idx] - 20.0 / 255.0).abs() < 1e-6);
        assert!((nchw[2 * plane + idx] - 10.0 / 255.0).abs() < 1e-6);
    }
}
