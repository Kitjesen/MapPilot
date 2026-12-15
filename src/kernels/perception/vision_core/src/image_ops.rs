//! Pure-Rust image compute kernels: Laplacian blur variance and bilinear letterbox/NV12 resize.

#[cfg(feature = "extension-module")]
use pyo3::buffer::{PyUntypedBuffer, ReadOnlyCell};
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
pub(crate) fn bgr_to_gray_u8(b: u8, g: u8, r: u8) -> u8 {
    ((3735_u32 * b as u32 + 19235_u32 * g as u32 + 9798_u32 * r as u32 + 16384_u32) >> 15) as u8
}

#[inline]
pub(crate) fn reflect_101(idx: isize, len: usize) -> usize {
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

pub(crate) struct BilinearAxis {
    i0: Vec<usize>,
    i1: Vec<usize>,
    w0: Vec<u32>,
    w1: Vec<u32>,
}

pub(crate) trait BytePixelSource {
    fn px_len(&self) -> usize;
    fn px_u8(&self, idx: usize) -> u8;
}

impl BytePixelSource for [u8] {
    #[inline(always)]
    fn px_len(&self) -> usize {
        self.len()
    }

    #[inline(always)]
    fn px_u8(&self, idx: usize) -> u8 {
        self[idx]
    }
}

#[cfg(feature = "extension-module")]
impl BytePixelSource for [ReadOnlyCell<u8>] {
    #[inline(always)]
    fn px_len(&self) -> usize {
        self.len()
    }

    #[inline(always)]
    fn px_u8(&self, idx: usize) -> u8 {
        self[idx].get()
    }
}

/// Build half-pixel-centered 11-bit fixed-point bilinear interpolation tables (matching OpenCV geometry).
pub(crate) fn build_bilinear_axis(src_len: usize, dst_len: usize) -> BilinearAxis {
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

/// Bilinear resize of a 3-channel BGR pixel source using precomputed axes (32-bit math, zero `u64` casts).
#[allow(clippy::too_many_arguments)]
pub(crate) fn bilinear_resize_bgr_axes<S: BytePixelSource + ?Sized>(
    src: &S,
    src_h: usize,
    src_w: usize,
    ax_x: &BilinearAxis,
    ax_y: &BilinearAxis,
    dst: &mut [u8],
    dst_h: usize,
    dst_w: usize,
    dst_row_stride: usize,
    dst_offset: usize,
) {
    if src_h == 0 || src_w == 0 || dst_h == 0 || dst_w == 0 || src.px_len() < src_h * src_w * 3 {
        return;
    }
    let row_bytes = dst_w * 3;
    if src_h == dst_h && src_w == dst_w {
        for y in 0..dst_h {
            let s_off = y * src_w * 3;
            let d_off = dst_offset + y * dst_row_stride;
            let d_row = &mut dst[d_off..d_off + row_bytes];
            for (i, slot) in d_row.iter_mut().enumerate() {
                *slot = src.px_u8(s_off + i);
            }
        }
        return;
    }
    let src_stride = src_w * 3;
    for y in 0..dst_h {
        let r0 = ax_y.i0[y] * src_stride;
        let r1 = ax_y.i1[y] * src_stride;
        let wy0 = ax_y.w0[y];
        let wy1 = ax_y.w1[y];
        let d_row = &mut dst[dst_offset + y * dst_row_stride..dst_offset + y * dst_row_stride + row_bytes];
        for x in 0..dst_w {
            let x0 = ax_x.i0[x] * 3;
            let x1 = ax_x.i1[x] * 3;
            let wx0 = ax_x.w0[x];
            let wx1 = ax_x.w1[x];
            let p00 = r0 + x0;
            let p01 = r0 + x1;
            let p10 = r1 + x0;
            let p11 = r1 + x1;
            let dx = x * 3;

            let h0_0 = src.px_u8(p00) as u32 * wx0 + src.px_u8(p01) as u32 * wx1;
            let h1_0 = src.px_u8(p10) as u32 * wx0 + src.px_u8(p11) as u32 * wx1;
            d_row[dx] = ((h0_0 * wy0 + h1_0 * wy1 + (1 << 21)) >> 22) as u8;

            let h0_1 = src.px_u8(p00 + 1) as u32 * wx0 + src.px_u8(p01 + 1) as u32 * wx1;
            let h1_1 = src.px_u8(p10 + 1) as u32 * wx0 + src.px_u8(p11 + 1) as u32 * wx1;
            d_row[dx + 1] = ((h0_1 * wy0 + h1_1 * wy1 + (1 << 21)) >> 22) as u8;

            let h0_2 = src.px_u8(p00 + 2) as u32 * wx0 + src.px_u8(p01 + 2) as u32 * wx1;
            let h1_2 = src.px_u8(p10 + 2) as u32 * wx0 + src.px_u8(p11 + 2) as u32 * wx1;
            d_row[dx + 2] = ((h0_2 * wy0 + h1_2 * wy1 + (1 << 21)) >> 22) as u8;
        }
    }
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
    if ch == 3 {
        bilinear_resize_bgr_axes(
            src,
            src_h,
            src_w,
            &ax_x,
            &ax_y,
            dst,
            dst_h,
            dst_w,
            dst_row_stride,
            dst_offset,
        );
        return;
    }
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

/// Count overlapping chromatic bands in one pass over an OpenCV HSV crop.
#[cfg(feature = "extension-module")]
#[pyfunction]
pub fn count_hues(
    py: Python<'_>,
    hsv: &Bound<'_, PyAny>,
    bands: [(u8, u8, u8, u8); 5],
) -> PyResult<[usize; 5]> {
    let buf = PyUntypedBuffer::get(hsv)?.into_typed::<u8>()?;
    if buf.dimensions() != 3 || buf.shape()[2] != 3 {
        return Err(PyValueError::new_err("expected an HxWx3 HSV crop"));
    }
    // One bit per band preserves overlapping colors, including red across hue zero.
    let mut hue = [0u8; 256];
    let mut sat = [0u8; 256];
    let mut val = [0u8; 256];
    for (i, &(lo, hi, min_s, min_v)) in bands.iter().enumerate() {
        let bit = 1 << i;
        for offset in 0..=hi.wrapping_sub(lo) {
            hue[lo.wrapping_add(offset) as usize] |= bit;
        }
        for entry in &mut sat[min_s as usize..] {
            *entry |= bit;
        }
        for entry in &mut val[min_v as usize..] {
            *entry |= bit;
        }
    }
    let mut histogram = [0usize; 32];
    for pixel in buf.to_vec(py)?.chunks_exact(3) {
        let mask = hue[pixel[0] as usize] & sat[pixel[1] as usize] & val[pixel[2] as usize];
        histogram[mask as usize] += 1;
    }
    let mut counts = [0; 5];
    for (mask, n) in histogram.into_iter().enumerate() {
        for (i, count) in counts.iter_mut().enumerate() {
            if mask & (1 << i) != 0 {
                *count += n;
            }
        }
    }
    Ok(counts)
}

#[inline]
fn hue_bucket_matches(h_ocv: u8, bucket: &str) -> bool {
    match bucket {
        "orange_red" => h_ocv <= 18 || h_ocv >= 165,
        "yellow" => (19..=38).contains(&h_ocv),
        "green" => (39..=85).contains(&h_ocv),
        "blue_cyan" => (86..=135).contains(&h_ocv),
        "purple" => (136..=164).contains(&h_ocv),
        _ => false,
    }
}

fn morph_3x3_sep(src: &[u8], tmp: &mut [u8], dst: &mut [u8], h: usize, w: usize, dilate: bool) {
    if h == 0 || w == 0 {
        return;
    }
    if w == 1 {
        tmp[..h].copy_from_slice(&src[..h]);
    } else if dilate {
        for y in 0..h {
            let s = &src[y * w..(y + 1) * w];
            let t = &mut tmp[y * w..(y + 1) * w];
            t[0] = s[0] | s[1];
            for x in 1..(w - 1) {
                t[x] = s[x - 1] | s[x] | s[x + 1];
            }
            t[w - 1] = s[w - 2] | s[w - 1];
        }
    } else {
        for y in 0..h {
            let s = &src[y * w..(y + 1) * w];
            let t = &mut tmp[y * w..(y + 1) * w];
            t[0] = s[0] & s[1];
            for x in 1..(w - 1) {
                t[x] = s[x - 1] & s[x] & s[x + 1];
            }
            t[w - 1] = s[w - 2] & s[w - 1];
        }
    }

    if dilate {
        for y in 0..h {
            let r0 = &tmp[y.saturating_sub(1) * w..y.saturating_sub(1) * w + w];
            let r1 = &tmp[y * w..(y + 1) * w];
            let y2 = (y + 1).min(h - 1);
            let r2 = &tmp[y2 * w..(y2 + 1) * w];
            let d = &mut dst[y * w..(y + 1) * w];
            for x in 0..w {
                d[x] = r0[x] | r1[x] | r2[x];
            }
        }
    } else {
        for y in 0..h {
            let r0 = &tmp[y.saturating_sub(1) * w..y.saturating_sub(1) * w + w];
            let r1 = &tmp[y * w..(y + 1) * w];
            let y2 = (y + 1).min(h - 1);
            let r2 = &tmp[y2 * w..(y2 + 1) * w];
            let d = &mut dst[y * w..(y + 1) * w];
            for x in 0..w {
                d[x] = r0[x] & r1[x] & r2[x];
            }
        }
    }
}

fn extract_hue_proposals_from<S: BytePixelSource + ?Sized>(
    bgr: &S,
    h: usize,
    w: usize,
    hue_bucket: &str,
) -> Vec<(i32, i32, i32, i32, i32)> {
    if h < 4 || w < 4 || bgr.px_len() < h * w * 3 {
        return Vec::new();
    }
    let h2 = h / 2;
    let w2 = w / 2;
    let n2 = h2 * w2;
    let mut mask = vec![0_u8; n2];
    for y2 in 0..h2 {
        let row_src = (y2 * 2) * w * 3;
        let row_dst = y2 * w2;
        for x2 in 0..w2 {
            let off = row_src + (x2 * 2) * 3;
            let b = bgr.px_u8(off);
            let g = bgr.px_u8(off + 1);
            let r = bgr.px_u8(off + 2);
            let v = b.max(g).max(r);
            if v <= 40 {
                continue;
            }
            let mn = b.min(g).min(r);
            let diff = v - mn;
            if (diff as u32) * 255 <= 85 * (v as u32) || diff == 0 {
                continue;
            }
            let diff_i = diff as i32;
            let mut h2_num = if v == r {
                60 * (g as i32 - b as i32)
            } else if v == g {
                120 * diff_i + 60 * (b as i32 - r as i32)
            } else {
                240 * diff_i + 60 * (r as i32 - g as i32)
            };
            if h2_num < 0 {
                h2_num += 360 * diff_i;
            }
            let h_ocv = ((h2_num + diff_i) / (2 * diff_i)) as u8;
            if hue_bucket_matches(h_ocv, hue_bucket) {
                mask[row_dst + x2] = 1;
            }
        }
    }

    // Separable open (erode -> dilate) then close (dilate -> erode) reusing 2 ping-pong buffers.
    let mut buf_a = vec![0_u8; n2];
    let mut buf_b = vec![0_u8; n2];
    morph_3x3_sep(&mask, &mut buf_b, &mut buf_a, h2, w2, false);
    morph_3x3_sep(&buf_a, &mut mask, &mut buf_b, h2, w2, true);
    morph_3x3_sep(&buf_b, &mut mask, &mut buf_a, h2, w2, true);
    morph_3x3_sep(&buf_a, &mut mask, &mut buf_b, h2, w2, false);
    let closed = &buf_b;

    let mut visited = vec![0_u8; n2];
    let mut stack: Vec<(usize, usize)> = Vec::with_capacity(256);
    let mut out: Vec<(i32, i32, i32, i32, i32)> = Vec::new();
    let wi = w as i32;
    let hi = h as i32;

    for sy in 0..h2 {
        let row_s = sy * w2;
        if !closed[row_s..row_s + w2].iter().any(|&v| v != 0) {
            continue;
        }
        for sx in 0..w2 {
            let s_idx = row_s + sx;
            if closed[s_idx] == 0 || visited[s_idx] != 0 {
                continue;
            }
            visited[s_idx] = 1;
            stack.clear();
            stack.push((sx, sy));
            let (mut x_min, mut x_max, mut y_min, mut y_max) = (sx, sx, sy, sy);
            let mut count = 0usize;
            while let Some((cx, cy)) = stack.pop() {
                count += 1;
                x_min = x_min.min(cx);
                x_max = x_max.max(cx);
                y_min = y_min.min(cy);
                y_max = y_max.max(cy);
                let ny0 = cy.saturating_sub(1);
                let ny1 = (cy + 1).min(h2 - 1);
                let nx0 = cx.saturating_sub(1);
                let nx1 = (cx + 1).min(w2 - 1);
                for ny in ny0..=ny1 {
                    let r_off = ny * w2;
                    for nx in nx0..=nx1 {
                        let n_idx = r_off + nx;
                        if closed[n_idx] != 0 && visited[n_idx] == 0 {
                            visited[n_idx] = 1;
                            stack.push((nx, ny));
                        }
                    }
                }
            }
            let area = (count * 4) as i32;
            let bx = (x_min * 2) as i32;
            let by = (y_min * 2) as i32;
            let bx1 = ((x_max + 1) * 2).min(w) as i32;
            let by1 = ((y_max + 1) * 2).min(h) as i32;
            let bw = bx1 - bx;
            let bh = by1 - by;
            if area < 600 || bw < 24 || bh < 24 {
                continue;
            }
            let px = ((bw as f64 * 0.12) as i32).max(4);
            let py = ((bh as f64 * 0.12) as i32).max(4);
            out.push((
                0.max(bx - px),
                0.max(by - py),
                wi.min(bx1 + px),
                hi.min(by1 + py),
                area,
            ));
        }
    }
    out.sort_by(|a, b| b.4.cmp(&a.4));
    out
}

/// Extract HSV hue-bucket proposals at stride 2, returning sorted `(x0, y0, x1, y1, area)`.
pub fn extract_hue_proposals_core(
    bgr: &[u8],
    h: usize,
    w: usize,
    hue_bucket: &str,
) -> Vec<(i32, i32, i32, i32, i32)> {
    extract_hue_proposals_from(bgr, h, w, hue_bucket)
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (bgr, hue_bucket))]
pub fn extract_hue_proposals(
    py: Python<'_>,
    bgr: &Bound<'_, PyAny>,
    hue_bucket: &str,
) -> PyResult<Vec<(i32, i32, i32, i32, i32)>> {
    let shape: Vec<usize> = bgr.getattr("shape")?.extract()?;
    if shape.len() != 3 || shape[2] != 3 {
        return Err(PyValueError::new_err("image must have shape (H, W, 3)"));
    }
    let (h, w) = (shape[0], shape[1]);
    #[allow(deprecated)]
    if let Ok(untyped) = PyUntypedBuffer::get(bgr) {
        if untyped.is_c_contiguous() {
            if let Ok(buf) = untyped.into_typed::<u8>() {
                if let Some(cells) = buf.as_slice(py) {
                    if cells.len() >= h * w * 3 {
                        return Ok(extract_hue_proposals_from(cells, h, w, hue_bucket));
                    }
                }
            }
        }
    }
    let raw = read_u8_vec(bgr)?;
    Ok(extract_hue_proposals_from(raw.as_slice(), h, w, hue_bucket))
}

/// Append proposals in input order, suppressing overlap with any earlier accepted box.
#[cfg(feature = "extension-module")]
#[pyfunction]
pub fn merge_proposals(
    targets: Vec<(i32, i32, i32, i32)>,
    agnostic: Vec<(i32, i32, i32, i32)>,
    hues: Vec<(i32, i32, i32, i32)>,
    tiles: Vec<(i32, i32, i32, i32)>,
) -> Vec<(i32, i32, i32, i32, f64, &'static str)> {
    let mut kept = targets;
    let mut merged = Vec::new();
    for (group, limit, threshold, source) in [
        (agnostic, 4, 0.65, "agnostic"),
        (hues, 4, 0.70, "hue"),
        (tiles, usize::MAX, 0.65, "tile"),
    ] {
        let mut added = 0;
        for (x0, y0, x1, y1) in group {
            let area = (f64::from(x1) - f64::from(x0)) * (f64::from(y1) - f64::from(y0));
            let duplicate = kept.iter().any(|&(kx0, ky0, kx1, ky1)| {
                let width = f64::from(x1.min(kx1)) - f64::from(x0.max(kx0));
                let height = f64::from(y1.min(ky1)) - f64::from(y0.max(ky0));
                if width <= 0.0 || height <= 0.0 {
                    return false;
                }
                let overlap = width * height;
                let kept_area =
                    (f64::from(kx1) - f64::from(kx0)) * (f64::from(ky1) - f64::from(ky0));
                overlap / (area + kept_area - overlap) > threshold
            });
            if duplicate {
                continue;
            }
            kept.push((x0, y0, x1, y1));
            merged.push((x0, y0, x1, y1, 0.0, source));
            added += 1;
            if added == limit {
                break;
            }
        }
    }
    merged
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

    #[test]
    fn extract_hue_proposals_detects_blue_block() {
        let (h, w) = (120usize, 160usize);
        let mut bgr = vec![180_u8; h * w * 3];
        for y in 20..80 {
            for x in 30..100 {
                let off = (y * w + x) * 3;
                bgr[off] = 220;
                bgr[off + 1] = 80;
                bgr[off + 2] = 20;
            }
        }
        let boxes = extract_hue_proposals_core(&bgr, h, w, "blue_cyan");
        assert_eq!(boxes.len(), 1);
        let (x0, y0, x1, y1, area) = boxes[0];
        assert!(x0 <= 30 && x1 >= 100 && y0 <= 20 && y1 >= 80);
        assert!(area >= 3500);
    }
}
