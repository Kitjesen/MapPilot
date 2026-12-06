//! Image preprocessing, format conversion, and JPEG encoding.

mod jpeg;

#[cfg(test)]
pub(crate) use jpeg::jfdctint_2d;
pub use jpeg::{encode_bgr_data_url, encode_bgr_jpeg};

use crate::types::ImageBgr;

pub fn crop_bgr(img: &ImageBgr, bbox: [f64; 4], min_px: u32) -> Option<ImageBgr> {
    if !img.is_valid() || !bbox.iter().all(|v| v.is_finite()) {
        return None;
    }
    let w = img.width as i64;
    let h = img.height as i64;
    let x1 = (bbox[0] as i64).clamp(0, w);
    let y1 = (bbox[1] as i64).clamp(0, h);
    let x2 = (bbox[2] as i64).clamp(0, w);
    let y2 = (bbox[3] as i64).clamp(0, h);
    let min_side = min_px as i64;
    if x2 - x1 < min_side || y2 - y1 < min_side {
        return None;
    }
    let cw = (x2 - x1) as usize;
    let ch = (y2 - y1) as usize;
    let src_stride = (img.width as usize) * 3;
    let mut data = Vec::with_capacity(cw * ch * 3);
    for row in (y1 as usize)..(y2 as usize) {
        let start = row * src_stride + (x1 as usize) * 3;
        data.extend_from_slice(&img.data[start..start + cw * 3]);
    }
    Some(ImageBgr {
        width: cw as u32,
        height: ch as u32,
        data,
    })
}

/// Exact normalized 8x8 BGR area downsample matching `cv2.resize(..., (8, 8), INTER_AREA) / 255.0`.
pub fn area_resize_8x8_f64(
    bgr: &[u8],
    width: usize,
    height: usize,
    x1: usize,
    y1: usize,
    x2: usize,
    y2: usize,
) -> [f64; 192] {
    let mut out = [0.0_f64; 192];
    let rw = x2.saturating_sub(x1);
    let rh = y2.saturating_sub(y1);
    if rw == 0 || rh == 0 || width == 0 || height == 0 || bgr.len() < height * width * 3 {
        return out;
    }
    let scale_x = rw as f64 / 8.0;
    let scale_y = rh as f64 / 8.0;
    let stride = width * 3;
    let mut x_bins = [(0usize, 0usize, 0.0_f64, 0.0_f64); 8];
    for (dx, bin) in x_bins.iter_mut().enumerate() {
        let sx0 = dx as f64 * scale_x;
        let sx1 = (dx + 1) as f64 * scale_x;
        let ix0 = (sx0.floor() as usize).min(rw - 1);
        let ix1 = (sx1.ceil() as usize).min(rw);
        let w_first = (sx1.min((ix0 + 1) as f64) - sx0.max(ix0 as f64)).max(0.0);
        let w_last = if ix1 > ix0 + 1 {
            (sx1.min(ix1 as f64) - sx0.max((ix1 - 1) as f64)).max(0.0)
        } else {
            0.0
        };
        *bin = (ix0, ix1, w_first, w_last);
    }

    for dy in 0..8usize {
        let sy0 = dy as f64 * scale_y;
        let sy1 = (dy + 1) as f64 * scale_y;
        let iy0 = (sy0.floor() as usize).min(rh - 1);
        let iy1 = (sy1.ceil() as usize).min(rh);
        let mut sums = [[0.0_f64; 3]; 8];
        let mut wsums = [0.0_f64; 8];
        for sy in iy0..iy1 {
            let wy = (sy1.min((sy + 1) as f64) - sy0.max(sy as f64)).max(0.0);
            if wy == 0.0 {
                continue;
            }
            let row_off = (y1 + sy) * stride;
            for dx in 0..8usize {
                let (ix0, ix1, w_first, w_last) = x_bins[dx];
                let p0 = row_off + (x1 + ix0) * 3;
                let mut rs0 = (bgr[p0] as f64) * w_first;
                let mut rs1 = (bgr[p0 + 1] as f64) * w_first;
                let mut rs2 = (bgr[p0 + 2] as f64) * w_first;
                let mut rw_acc = w_first;
                if ix1 > ix0 + 2 {
                    let mid_start = row_off + (x1 + ix0 + 1) * 3;
                    let mid_end = row_off + (x1 + ix1 - 1) * 3;
                    let mut m0 = 0u32;
                    let mut m1 = 0u32;
                    let mut m2 = 0u32;
                    for px in bgr[mid_start..mid_end].chunks_exact(3) {
                        m0 += px[0] as u32;
                        m1 += px[1] as u32;
                        m2 += px[2] as u32;
                    }
                    rs0 += m0 as f64;
                    rs1 += m1 as f64;
                    rs2 += m2 as f64;
                    rw_acc += (ix1 - ix0 - 2) as f64;
                }
                if ix1 > ix0 + 1 {
                    let plast = row_off + (x1 + ix1 - 1) * 3;
                    rs0 += (bgr[plast] as f64) * w_last;
                    rs1 += (bgr[plast + 1] as f64) * w_last;
                    rs2 += (bgr[plast + 2] as f64) * w_last;
                    rw_acc += w_last;
                }
                sums[dx][0] += rs0 * wy;
                sums[dx][1] += rs1 * wy;
                sums[dx][2] += rs2 * wy;
                wsums[dx] += rw_acc * wy;
            }
        }
        for dx in 0..8usize {
            let wsum = wsums[dx];
            if wsum > 0.0 {
                let inv = 1.0 / (wsum * 255.0);
                let base = (dy * 8 + dx) * 3;
                out[base] = sums[dx][0] * inv;
                out[base + 1] = sums[dx][1] * inv;
                out[base + 2] = sums[dx][2] * inv;
            }
        }
    }
    out
}

struct BilinearAxis {
    i0: Vec<usize>,
    i1: Vec<usize>,
    w0: Vec<u32>,
    w1: Vec<u32>,
}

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
        i0.push(c0);
        i1.push(c1);
        w0.push(2048 - a1);
        w1.push(a1);
    }
    BilinearAxis { i0, i1, w0, w1 }
}

#[allow(clippy::too_many_arguments, reason = "public image buffer interface")]
pub fn bilinear_resize_bgr_into(
    src: &[u8],
    src_h: usize,
    src_w: usize,
    dst: &mut [u8],
    dst_h: usize,
    dst_w: usize,
    dst_row_stride: usize,
    dst_offset: usize,
) {
    if src_h == 0 || src_w == 0 || dst_h == 0 || dst_w == 0 {
        return;
    }
    let row_bytes = dst_w * 3;
    if src_h == dst_h && src_w == dst_w {
        for y in 0..dst_h {
            let s_off = y * src_w * 3;
            let d_off = dst_offset + y * dst_row_stride;
            dst[d_off..d_off + row_bytes].copy_from_slice(&src[s_off..s_off + row_bytes]);
        }
        return;
    }
    let ax_x = build_bilinear_axis(src_w, dst_w);
    let ax_y = build_bilinear_axis(src_h, dst_h);
    let src_stride = src_w * 3;
    for y in 0..dst_h {
        let r0 = &src[ax_y.i0[y] * src_stride..(ax_y.i0[y] + 1) * src_stride];
        let r1 = &src[ax_y.i1[y] * src_stride..(ax_y.i1[y] + 1) * src_stride];
        let wy0 = ax_y.w0[y] as u64;
        let wy1 = ax_y.w1[y] as u64;
        let d_row =
            &mut dst[dst_offset + y * dst_row_stride..dst_offset + y * dst_row_stride + row_bytes];
        for x in 0..dst_w {
            let x0 = ax_x.i0[x] * 3;
            let x1 = ax_x.i1[x] * 3;
            let wx0 = ax_x.w0[x];
            let wx1 = ax_x.w1[x];
            for c in 0..3 {
                let h0 = r0[x0 + c] as u32 * wx0 + r0[x1 + c] as u32 * wx1;
                let h1 = r1[x0 + c] as u32 * wx0 + r1[x1 + c] as u32 * wx1;
                d_row[x * 3 + c] = ((h0 as u64 * wy0 + h1 as u64 * wy1 + (1 << 21)) >> 22) as u8;
            }
        }
    }
}

#[inline]
fn py_round_usize(val: f64) -> usize {
    val.round_ties_even().max(0.0) as usize
}

/// Fused BGR `(h0, w0, 3)` bilinear letterbox + BGR->RGB + `/255.0` + NCHW `(1, 3, sz, sz)` `f32`.
pub fn letterbox_bgr_to_nchw_f32(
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

    const INV_255: f32 = 1.0 / 255.0;
    let plane = target_size * target_size;
    let pad_f32 = (pad_value as f32) * INV_255;
    let mut nchw = vec![0.0_f32; 3 * plane];
    let (ch_r, rest) = nchw.split_at_mut(plane);
    let (ch_g, ch_b) = rest.split_at_mut(plane);

    // Fill only border padding strips when active ROI does not cover the full square canvas.
    let fill_border = |plane_buf: &mut [f32]| {
        if top > 0 {
            plane_buf[..top * target_size].fill(pad_f32);
        }
        let bottom_start = (top + nh) * target_size;
        if bottom_start < plane {
            plane_buf[bottom_start..].fill(pad_f32);
        }
        if left > 0 || left + nw < target_size {
            for y in top..top + nh {
                let row = y * target_size;
                if left > 0 {
                    plane_buf[row..row + left].fill(pad_f32);
                }
                if left + nw < target_size {
                    plane_buf[row + left + nw..row + target_size].fill(pad_f32);
                }
            }
        }
    };
    fill_border(ch_r);
    fill_border(ch_g);
    fill_border(ch_b);

    let src_stride = w0 * 3;
    if h0 == nh && w0 == nw {
        for y in 0..nh {
            let s_off = y * src_stride;
            let d_off = (top + y) * target_size + left;
            let dst_r = &mut ch_r[d_off..d_off + nw];
            let dst_g = &mut ch_g[d_off..d_off + nw];
            let dst_b = &mut ch_b[d_off..d_off + nw];
            for (x, px) in bgr[s_off..s_off + nw * 3].chunks_exact(3).enumerate() {
                dst_b[x] = (px[0] as f32) * INV_255;
                dst_g[x] = (px[1] as f32) * INV_255;
                dst_r[x] = (px[2] as f32) * INV_255;
            }
        }
        return Ok((nchw, scale, left, top));
    }

    let ax_x = build_bilinear_axis(w0, nw);
    let ax_y = build_bilinear_axis(h0, nh);
    let x_entries: Vec<(usize, usize, u32, u32)> = (0..nw)
        .map(|x| (ax_x.i0[x] * 3, ax_x.i1[x] * 3, ax_x.w0[x], ax_x.w1[x]))
        .collect();

    for y in 0..nh {
        let r0 = &bgr[ax_y.i0[y] * src_stride..(ax_y.i0[y] + 1) * src_stride];
        let r1 = &bgr[ax_y.i1[y] * src_stride..(ax_y.i1[y] + 1) * src_stride];
        let wy0 = ax_y.w0[y];
        let wy1 = ax_y.w1[y];
        let d_off = (top + y) * target_size + left;
        let dst_r = &mut ch_r[d_off..d_off + nw];
        let dst_g = &mut ch_g[d_off..d_off + nw];
        let dst_b = &mut ch_b[d_off..d_off + nw];
        for (x, &(x0, x1, wx0, wx1)) in x_entries.iter().enumerate() {
            let hb0 = r0[x0] as u32 * wx0 + r0[x1] as u32 * wx1;
            let hb1 = r1[x0] as u32 * wx0 + r1[x1] as u32 * wx1;
            let hg0 = r0[x0 + 1] as u32 * wx0 + r0[x1 + 1] as u32 * wx1;
            let hg1 = r1[x0 + 1] as u32 * wx0 + r1[x1 + 1] as u32 * wx1;
            let hr0 = r0[x0 + 2] as u32 * wx0 + r0[x1 + 2] as u32 * wx1;
            let hr1 = r1[x0 + 2] as u32 * wx0 + r1[x1 + 2] as u32 * wx1;
            let b = ((hb0 * wy0 + hb1 * wy1 + (1 << 21)) >> 22) as f32;
            let g = ((hg0 * wy0 + hg1 * wy1 + (1 << 21)) >> 22) as f32;
            let r = ((hr0 * wy0 + hr1 * wy1 + (1 << 21)) >> 22) as f32;
            dst_b[x] = b * INV_255;
            dst_g[x] = g * INV_255;
            dst_r[x] = r * INV_255;
        }
    }
    Ok((nchw, scale, left, top))
}

/// DINOv3 crop preprocessing: BGR -> RGB bilinear resize to `input_size x input_size`, ImageNet norm, NCHW.
pub fn preprocess_dino_crop(crop: &ImageBgr, input_size: usize) -> Result<Vec<f32>, &'static str> {
    if !crop.is_valid() || input_size == 0 {
        return Err("invalid BGR crop for DINO preprocessing");
    }
    const MEAN: [f32; 3] = [0.485, 0.456, 0.406];
    const STD: [f32; 3] = [0.229, 0.224, 0.225];
    const SCALE: [f32; 3] = [
        1.0 / (255.0 * STD[0]),
        1.0 / (255.0 * STD[1]),
        1.0 / (255.0 * STD[2]),
    ];
    const BIAS: [f32; 3] = [-MEAN[0] / STD[0], -MEAN[1] / STD[1], -MEAN[2] / STD[2]];

    let plane = input_size * input_size;
    let mut nchw = vec![0.0_f32; 3 * plane];
    let (ch_r, rest) = nchw.split_at_mut(plane);
    let (ch_g, ch_b) = rest.split_at_mut(plane);

    let sh = crop.height as usize;
    let sw = crop.width as usize;
    let src_stride = sw * 3;
    if sh == input_size && sw == input_size {
        for (idx, px) in crop.data[..plane * 3].chunks_exact(3).enumerate() {
            ch_b[idx] = (px[0] as f32) * SCALE[2] + BIAS[2];
            ch_g[idx] = (px[1] as f32) * SCALE[1] + BIAS[1];
            ch_r[idx] = (px[2] as f32) * SCALE[0] + BIAS[0];
        }
        return Ok(nchw);
    }

    let ax_x = build_bilinear_axis(sw, input_size);
    let ax_y = build_bilinear_axis(sh, input_size);
    let x_entries: Vec<(usize, usize, u32, u32)> = (0..input_size)
        .map(|x| (ax_x.i0[x] * 3, ax_x.i1[x] * 3, ax_x.w0[x], ax_x.w1[x]))
        .collect();

    for y in 0..input_size {
        let r0 = &crop.data[ax_y.i0[y] * src_stride..(ax_y.i0[y] + 1) * src_stride];
        let r1 = &crop.data[ax_y.i1[y] * src_stride..(ax_y.i1[y] + 1) * src_stride];
        let wy0 = ax_y.w0[y];
        let wy1 = ax_y.w1[y];
        let d_off = y * input_size;
        let dst_r = &mut ch_r[d_off..d_off + input_size];
        let dst_g = &mut ch_g[d_off..d_off + input_size];
        let dst_b = &mut ch_b[d_off..d_off + input_size];
        for (x, &(x0, x1, wx0, wx1)) in x_entries.iter().enumerate() {
            let hb0 = r0[x0] as u32 * wx0 + r0[x1] as u32 * wx1;
            let hb1 = r1[x0] as u32 * wx0 + r1[x1] as u32 * wx1;
            let hg0 = r0[x0 + 1] as u32 * wx0 + r0[x1 + 1] as u32 * wx1;
            let hg1 = r1[x0 + 1] as u32 * wx0 + r1[x1 + 1] as u32 * wx1;
            let hr0 = r0[x0 + 2] as u32 * wx0 + r0[x1 + 2] as u32 * wx1;
            let hr1 = r1[x0 + 2] as u32 * wx0 + r1[x1 + 2] as u32 * wx1;
            let b = ((hb0 * wy0 + hb1 * wy1 + (1 << 21)) >> 22) as f32;
            let g = ((hg0 * wy0 + hg1 * wy1 + (1 << 21)) >> 22) as f32;
            let r = ((hr0 * wy0 + hr1 * wy1 + (1 << 21)) >> 22) as f32;
            dst_b[x] = b * SCALE[2] + BIAS[2];
            dst_g[x] = g * SCALE[1] + BIAS[1];
            dst_r[x] = r * SCALE[0] + BIAS[0];
        }
    }
    Ok(nchw)
}

pub fn rgb_to_bgr(rgb: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8; rgb.len()];
    for (dst, src) in out.chunks_exact_mut(3).zip(rgb.chunks_exact(3)) {
        dst[0] = src[2];
        dst[1] = src[1];
        dst[2] = src[0];
    }
    out
}

#[inline(always)]
fn clip_u8(v: i32) -> u8 {
    if (v as u32) <= 255 {
        v as u8
    } else if v < 0 {
        0
    } else {
        255
    }
}

pub fn nv12_to_bgr(nv12: &[u8], width: usize, height: usize, stride: usize) -> Option<Vec<u8>> {
    if width == 0 || height == 0 || (width & 1) != 0 || (height & 1) != 0 || stride < width {
        return None;
    }
    let y_bytes = stride.checked_mul(height)?;
    let uv_bytes = stride.checked_mul(height / 2)?;
    if nv12.len() < y_bytes + uv_bytes {
        return None;
    }
    let y_plane = &nv12[..y_bytes];
    let uv_plane = &nv12[y_bytes..y_bytes + uv_bytes];
    let mut bgr = vec![0u8; width * height * 3];
    for y in 0..height {
        let y_row = &y_plane[y * stride..y * stride + width];
        let uv_row = &uv_plane[(y >> 1) * stride..(y >> 1) * stride + width];
        let out_row = &mut bgr[y * width * 3..(y + 1) * width * 3];
        for ((y_pair, uv_pair), out_pair) in y_row
            .chunks_exact(2)
            .zip(uv_row.chunks_exact(2))
            .zip(out_row.chunks_exact_mut(6))
        {
            let u = uv_pair[0] as i32 - 128;
            let v = uv_pair[1] as i32 - 128;
            let r_uv = 409 * v + 128;
            let g_uv = -100 * u - 208 * v + 128;
            let b_uv = 516 * u + 128;

            let y0 = (y_pair[0] as i32 - 16).max(0) * 298;
            out_pair[0] = clip_u8((y0 + b_uv) >> 8);
            out_pair[1] = clip_u8((y0 + g_uv) >> 8);
            out_pair[2] = clip_u8((y0 + r_uv) >> 8);

            let y1 = (y_pair[1] as i32 - 16).max(0) * 298;
            out_pair[3] = clip_u8((y1 + b_uv) >> 8);
            out_pair[4] = clip_u8((y1 + g_uv) >> 8);
            out_pair[5] = clip_u8((y1 + r_uv) >> 8);
        }
    }
    Some(bgr)
}
