//! Image preprocessing, format conversion, and JPEG encoding.

mod jpeg;

#[cfg(test)]
pub(crate) use jpeg::{aan_dct_2d_orthonormal, jfdctint_2d};
pub use jpeg::{encode_bgr_data_url, encode_bgr_jpeg};

use crate::types::{BBox2D, ImageBgr};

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

const INV_255: f32 = 1.0 / 255.0;
const DINO_SCALE_R: f32 = 1.0 / (255.0 * 0.229);
const DINO_SCALE_G: f32 = 1.0 / (255.0 * 0.224);
const DINO_SCALE_B: f32 = 1.0 / (255.0 * 0.225);
const DINO_BIAS_R: f32 = -0.485 / 0.229;
const DINO_BIAS_G: f32 = -0.456 / 0.224;
const DINO_BIAS_B: f32 = -0.406 / 0.225;

fn fill_bilinear_y_f32(src_len: usize, dst_len: usize, out: &mut Vec<(usize, usize, f32)>) {
    out.clear();
    out.reserve(dst_len.saturating_sub(out.capacity()));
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
        out.push((c0, c1, frac as f32));
    }
}

fn fill_bilinear_x_f32(
    src_len: usize,
    dst_len: usize,
    out_x0: &mut Vec<usize>,
    out_wx1: &mut Vec<f32>,
) {
    out_x0.clear();
    out_wx1.clear();
    out_x0.reserve(dst_len.saturating_sub(out_x0.capacity()));
    out_wx1.reserve(dst_len.saturating_sub(out_wx1.capacity()));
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
        out_x0.push(c0);
        out_wx1.push(frac as f32);
    }
}

/// Vertically blend two BGR rows into `[R, G, B, 0]` `f32` quads with channel scale & bias folded in.
/// Because bilinear weights sum to 1, folding `scale * p + bias` here removes all normalization
/// from the larger horizontal output loop while fitting `[R, G, B, 0]` in one 128-bit SIMD register.
#[inline]
fn blend_vertical_row_rgba_f32(
    r0: &[u8],
    r1: &[u8],
    wy1: f32,
    scale_rgb: [f32; 3],
    bias_rgb: [f32; 3],
    out: &mut Vec<[f32; 4]>,
) {
    let pixels = r0.len() / 3;
    out.resize(pixels + 1, [0.0; 4]);
    let [sr, sg, sb] = scale_rgb;
    let [br, bg, bb] = bias_rgb;
    if wy1 == 0.0 {
        for (p0, dst) in r0.chunks_exact(3).zip(out[..pixels].iter_mut()) {
            *dst = [
                (p0[2] as f32) * sr + br,
                (p0[1] as f32) * sg + bg,
                (p0[0] as f32) * sb + bb,
                0.0,
            ];
        }
    } else {
        let wy0 = 1.0 - wy1;
        let (w0r, w1r) = (wy0 * sr, wy1 * sr);
        let (w0g, w1g) = (wy0 * sg, wy1 * sg);
        let (w0b, w1b) = (wy0 * sb, wy1 * sb);
        for ((p0, p1), dst) in r0
            .chunks_exact(3)
            .zip(r1.chunks_exact(3))
            .zip(out[..pixels].iter_mut())
        {
            *dst = [
                (p0[2] as f32) * w0r + (p1[2] as f32) * w1r + br,
                (p0[1] as f32) * w0g + (p1[1] as f32) * w1g + bg,
                (p0[0] as f32) * w0b + (p1[0] as f32) * w1b + bb,
                0.0,
            ];
        }
    }
    if pixels > 0 {
        out[pixels] = out[pixels - 1];
    }
}

#[inline]
fn py_round_usize(val: f64) -> usize {
    val.round_ties_even().max(0.0) as usize
}

fn fill_letterbox_borders(
    buf: &mut [f32],
    target_size: usize,
    left: usize,
    top: usize,
    nw: usize,
    nh: usize,
    pad_f32: f32,
) {
    let plane = target_size * target_size;
    let (ch_r, rest) = buf.split_at_mut(plane);
    let (ch_g, ch_b) = rest.split_at_mut(plane);
    for plane_buf in [ch_r, ch_g, ch_b] {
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
    }
}

/// Reusable zero-allocation-per-frame scratch workspace for YOLO BGR->NCHW letterboxing.
#[derive(Debug, Default)]
pub struct YoloLetterboxScratch {
    buf: Vec<f32>,
    x0: Vec<usize>,
    wx1: Vec<f32>,
    y_entries: Vec<(usize, usize, f32)>,
    v_rgb: Vec<[f32; 4]>,
    cached_key: Option<(usize, usize, usize, u8)>,
    ext_key: Option<(usize, usize, usize, usize, u8)>,
    scale: f64,
    nw: usize,
    nh: usize,
    left: usize,
    top: usize,
}

impl YoloLetterboxScratch {
    pub fn new() -> Self {
        Self::default()
    }

    /// Letterbox `img` into the reusable NCHW `f32` buffer (pad value 114).
    /// Returns `(nchw_slice, scale, pad_x, pad_y)`.
    pub fn letterbox_into(&mut self, img: &ImageBgr, target_size: u32) -> (&[f32], f32, f32, f32) {
        if !img.is_valid() || target_size == 0 {
            return (&[], 1.0, 0.0, 0.0);
        }
        match self.letterbox_raw_into(
            &img.data,
            img.height as usize,
            img.width as usize,
            target_size as usize,
            114,
        ) {
            Ok((slice, scale, left, top)) => (slice, scale as f32, left as f32, top as f32),
            Err(_) => (&[], 1.0, 0.0, 0.0),
        }
    }

    /// Letterbox `img` directly into a caller-provided NCHW `f32` buffer (e.g. CUDA pinned memory).
    /// Returns `Some((scale, pad_x, pad_y))` when `dst.len() >= 3 * target_size * target_size`.
    pub fn letterbox_into_slice(
        &mut self,
        img: &ImageBgr,
        target_size: u32,
        dst: &mut [f32],
    ) -> Option<(f32, f32, f32)> {
        if !img.is_valid() || target_size == 0 {
            return None;
        }
        let target = target_size as usize;
        let plane = target.checked_mul(target)?;
        let total = plane.checked_mul(3)?;
        if dst.len() < total {
            return None;
        }
        let h0 = img.height as usize;
        let w0 = img.width as usize;
        let pad_value = 114u8;
        self.prepare_geometry(w0, h0, target, pad_value);
        let ext_k = (dst.as_ptr() as usize, w0, h0, target, pad_value);
        if self.ext_key != Some(ext_k) {
            fill_letterbox_borders(
                &mut dst[..total],
                target,
                self.left,
                self.top,
                self.nw,
                self.nh,
                (pad_value as f32) * INV_255,
            );
            self.ext_key = Some(ext_k);
        }
        self.fill_pixels(&img.data, h0, w0, target, &mut dst[..total]);
        Some((self.scale as f32, self.left as f32, self.top as f32))
    }

    fn prepare_geometry(&mut self, w0: usize, h0: usize, target_size: usize, pad_value: u8) -> bool {
        let key = (w0, h0, target_size, pad_value);
        if self.cached_key == Some(key) {
            return false;
        }
        let scale = ((target_size as f64) / (h0 as f64)).min((target_size as f64) / (w0 as f64));
        let nw = py_round_usize((w0 as f64) * scale).clamp(1, target_size);
        let nh = py_round_usize((h0 as f64) * scale).clamp(1, target_size);
        let horizontal = ((target_size - nw) as f64) / 2.0;
        let vertical = ((target_size - nh) as f64) / 2.0;
        let left = py_round_usize(horizontal - 0.1).min(target_size - nw);
        let top = py_round_usize(vertical - 0.1).min(target_size - nh);
        if h0 != nh || w0 != nw {
            fill_bilinear_x_f32(w0, nw, &mut self.x0, &mut self.wx1);
            fill_bilinear_y_f32(h0, nh, &mut self.y_entries);
        }
        self.scale = scale;
        self.nw = nw;
        self.nh = nh;
        self.left = left;
        self.top = top;
        self.cached_key = Some(key);
        true
    }

    fn fill_pixels(&mut self, bgr: &[u8], h0: usize, w0: usize, target_size: usize, dst: &mut [f32]) {
        let plane = target_size * target_size;
        let (nw, nh, left, top) = (self.nw, self.nh, self.left, self.top);
        let (ch_r, rest) = dst.split_at_mut(plane);
        let (ch_g, ch_b) = rest.split_at_mut(plane);
        let src_stride = w0 * 3;

        if h0 == nh && w0 == nw {
            // Write one plane row at a time per source row (src_row is 1920 B, stays hot in L1D)
            // to avoid 3-way 64 KB L1D cache-set aliasing between R/G/B planes at 640x640.
            for y in 0..nh {
                let s_off = y * src_stride;
                let d_off = (top + y) * target_size + left;
                let src_row = &bgr[s_off..s_off + nw * 3];
                let dst_r = &mut ch_r[d_off..d_off + nw];
                let dst_g = &mut ch_g[d_off..d_off + nw];
                let dst_b = &mut ch_b[d_off..d_off + nw];

                for (px, dr) in src_row.chunks_exact(3).zip(dst_r.iter_mut()) {
                    *dr = (px[2] as f32) * INV_255;
                }
                for (px, dg) in src_row.chunks_exact(3).zip(dst_g.iter_mut()) {
                    *dg = (px[1] as f32) * INV_255;
                }
                for (px, db) in src_row.chunks_exact(3).zip(dst_b.iter_mut()) {
                    *db = (px[0] as f32) * INV_255;
                }
            }
            return;
        }

        for (y, &(y0, y1, wy1)) in self.y_entries.iter().enumerate() {
            let r0 = &bgr[y0 * src_stride..(y0 + 1) * src_stride];
            let r1 = &bgr[y1 * src_stride..(y1 + 1) * src_stride];
            blend_vertical_row_rgba_f32(
                r0,
                r1,
                wy1,
                [INV_255, INV_255, INV_255],
                [0.0, 0.0, 0.0],
                &mut self.v_rgb,
            );
            let d_off = (top + y) * target_size + left;
            let dst_r = &mut ch_r[d_off..d_off + nw];
            let dst_g = &mut ch_g[d_off..d_off + nw];
            let dst_b = &mut ch_b[d_off..d_off + nw];
            let v = &self.v_rgb;
            for ((((&ix, &w1), dr), dg), db) in self
                .x0
                .iter()
                .zip(self.wx1.iter())
                .zip(dst_r.iter_mut())
                .zip(dst_g.iter_mut())
                .zip(dst_b.iter_mut())
            {
                let a = v[ix];
                let b = v[ix + 1];
                *dr = a[0] + (b[0] - a[0]) * w1;
                *dg = a[1] + (b[1] - a[1]) * w1;
                *db = a[2] + (b[2] - a[2]) * w1;
            }
        }
    }

    fn letterbox_raw_into(
        &mut self,
        bgr: &[u8],
        h0: usize,
        w0: usize,
        target_size: usize,
        pad_value: u8,
    ) -> Result<(&[f32], f64, usize, usize), &'static str> {
        if h0 == 0 || w0 == 0 || target_size == 0 {
            return Err("image dimensions and target_size must be positive");
        }
        let needed = h0
            .checked_mul(w0)
            .and_then(|px| px.checked_mul(3))
            .ok_or("source buffer dimensions overflow")?;
        if bgr.len() < needed {
            return Err("source buffer smaller than h0 * w0 * 3");
        }

        let plane = target_size * target_size;
        let changed = self.prepare_geometry(w0, h0, target_size, pad_value);
        let pad_f32 = (pad_value as f32) * INV_255;
        if changed || self.buf.len() != 3 * plane {
            let fresh = self.buf.is_empty();
            self.buf.resize(3 * plane, pad_f32);
            if !fresh {
                fill_letterbox_borders(
                    &mut self.buf,
                    target_size,
                    self.left,
                    self.top,
                    self.nw,
                    self.nh,
                    pad_f32,
                );
            }
        }
        let mut buf = std::mem::take(&mut self.buf);
        self.fill_pixels(bgr, h0, w0, target_size, &mut buf);
        self.buf = buf;
        Ok((&self.buf, self.scale, self.left, self.top))
    }
}

/// Fused BGR `(h0, w0, 3)` bilinear letterbox + BGR->RGB + `/255.0` + NCHW `(1, 3, sz, sz)` `f32`.
pub fn letterbox_bgr_to_nchw_f32(
    bgr: &[u8],
    h0: usize,
    w0: usize,
    target_size: usize,
    pad_value: u8,
) -> Result<(Vec<f32>, f64, usize, usize), &'static str> {
    let mut scratch = YoloLetterboxScratch::new();
    let (_, scale, left, top) =
        scratch.letterbox_raw_into(bgr, h0, w0, target_size, pad_value)?;
    Ok((scratch.buf, scale, left, top))
}

/// Allocate and return a YOLO NCHW `f32` letterboxed tensor (`pad = 114`) with `(scale, pad_x, pad_y)`.
pub fn letterbox_yolo(img: &ImageBgr, target_size: u32) -> (Vec<f32>, f32, f32, f32) {
    let mut scratch = YoloLetterboxScratch::new();
    let (slice, scale, pad_x, pad_y) = scratch.letterbox_into(img, target_size);
    if slice.is_empty() {
        return (Vec::new(), scale, pad_x, pad_y);
    }
    (scratch.buf, scale, pad_x, pad_y)
}

/// Reusable zero-allocation-per-frame scratch workspace for DINO crop preprocessing.
#[derive(Debug, Default)]
pub struct DinoPreprocessScratch {
    buf: Vec<f32>,
    x0: Vec<usize>,
    wx1: Vec<f32>,
    y_entries: Vec<(usize, usize, f32)>,
    v_rgb: Vec<[f32; 4]>,
    cached_key: Option<(usize, usize, usize)>,
}

impl DinoPreprocessScratch {
    pub fn new() -> Self {
        Self::default()
    }

    /// Preprocess the `bbox` ROI of `img` directly into a caller-provided NCHW `f32` buffer.
    pub fn preprocess_into_slice(
        &mut self,
        img: &ImageBgr,
        bbox: BBox2D,
        target_size: u32,
        dst: &mut [f32],
    ) -> bool {
        if !img.is_valid() || target_size == 0 || !bbox.iter().all(|v| v.is_finite()) {
            return false;
        }
        let w = img.width as i64;
        let h = img.height as i64;
        let x1 = (bbox[0] as i64).clamp(0, w) as usize;
        let y1 = (bbox[1] as i64).clamp(0, h) as usize;
        let x2 = (bbox[2] as i64).clamp(0, w) as usize;
        let y2 = (bbox[3] as i64).clamp(0, h) as usize;
        if x2 <= x1 || y2 <= y1 {
            return false;
        }

        let input_size = target_size as usize;
        let plane = input_size * input_size;
        if dst.len() < 3 * plane {
            return false;
        }
        let (ch_r, rest) = dst[..3 * plane].split_at_mut(plane);
        let (ch_g, ch_b) = rest.split_at_mut(plane);

        let cw = x2 - x1;
        let ch = y2 - y1;
        let src_stride = (img.width as usize) * 3;
        let x_byte_off = x1 * 3;
        let roi_row_bytes = cw * 3;

        if ch == input_size && cw == input_size {
            for y in 0..input_size {
                let s_off = (y1 + y) * src_stride + x_byte_off;
                let d_off = y * input_size;
                let src_row = &img.data[s_off..s_off + roi_row_bytes];
                let dst_r = &mut ch_r[d_off..d_off + input_size];
                let dst_g = &mut ch_g[d_off..d_off + input_size];
                let dst_b = &mut ch_b[d_off..d_off + input_size];
                for (px, dr) in src_row.chunks_exact(3).zip(dst_r.iter_mut()) {
                    *dr = (px[2] as f32) * DINO_SCALE_R + DINO_BIAS_R;
                }
                for (px, dg) in src_row.chunks_exact(3).zip(dst_g.iter_mut()) {
                    *dg = (px[1] as f32) * DINO_SCALE_G + DINO_BIAS_G;
                }
                for (px, db) in src_row.chunks_exact(3).zip(dst_b.iter_mut()) {
                    *db = (px[0] as f32) * DINO_SCALE_B + DINO_BIAS_B;
                }
            }
            return true;
        }

        let key = (cw, ch, input_size);
        if self.cached_key != Some(key) {
            fill_bilinear_x_f32(cw, input_size, &mut self.x0, &mut self.wx1);
            fill_bilinear_y_f32(ch, input_size, &mut self.y_entries);
            self.cached_key = Some(key);
        }

        let scale_rgb = [DINO_SCALE_R, DINO_SCALE_G, DINO_SCALE_B];
        let bias_rgb = [DINO_BIAS_R, DINO_BIAS_G, DINO_BIAS_B];
        for (y, &(ry0, ry1, wy1)) in self.y_entries.iter().enumerate() {
            let s0 = (y1 + ry0) * src_stride + x_byte_off;
            let s1 = (y1 + ry1) * src_stride + x_byte_off;
            let r0 = &img.data[s0..s0 + roi_row_bytes];
            let r1 = &img.data[s1..s1 + roi_row_bytes];
            blend_vertical_row_rgba_f32(r0, r1, wy1, scale_rgb, bias_rgb, &mut self.v_rgb);
            let d_off = y * input_size;
            let dst_r = &mut ch_r[d_off..d_off + input_size];
            let dst_g = &mut ch_g[d_off..d_off + input_size];
            let dst_b = &mut ch_b[d_off..d_off + input_size];
            let v = &self.v_rgb;
            for ((((&ix, &w1), dr), dg), db) in self
                .x0
                .iter()
                .zip(self.wx1.iter())
                .zip(dst_r.iter_mut())
                .zip(dst_g.iter_mut())
                .zip(dst_b.iter_mut())
            {
                let a = v[ix];
                let b = v[ix + 1];
                *dr = a[0] + (b[0] - a[0]) * w1;
                *dg = a[1] + (b[1] - a[1]) * w1;
                *db = a[2] + (b[2] - a[2]) * w1;
            }
        }
        true
    }

    /// Preprocess the `bbox` ROI of `img` directly into the reusable ImageNet-normalized NCHW buffer.
    pub fn preprocess_into(
        &mut self,
        img: &ImageBgr,
        bbox: BBox2D,
        target_size: u32,
    ) -> Option<&[f32]> {
        let input_size = target_size as usize;
        let total = input_size.checked_mul(input_size)?.checked_mul(3)?;
        if total == 0 {
            return None;
        }
        self.buf.resize(total, 0.0);
        let mut buf = std::mem::take(&mut self.buf);
        let ok = self.preprocess_into_slice(img, bbox, target_size, &mut buf);
        self.buf = buf;
        ok.then_some(self.buf.as_slice())
    }
}

/// DINOv3 crop preprocessing: BGR -> RGB bilinear resize to `input_size x input_size`, ImageNet norm, NCHW.
pub fn preprocess_dino_crop(crop: &ImageBgr, input_size: usize) -> Result<Vec<f32>, &'static str> {
    if !crop.is_valid() || input_size == 0 || input_size > u32::MAX as usize {
        return Err("invalid BGR crop for DINO preprocessing");
    }
    let mut scratch = DinoPreprocessScratch::new();
    let full = [0.0, 0.0, crop.width as f32, crop.height as f32];
    scratch
        .preprocess_into(crop, full, input_size as u32)
        .ok_or("invalid BGR crop for DINO preprocessing")?;
    Ok(scratch.buf)
}

#[inline(always)]
fn clip_u8(v: i32) -> u8 {
    v.clamp(0, 255) as u8
}

#[inline(always)]
fn nv12_row16_to_bgr(
    y_chunk: &[u8],
    b_uv: &[i32; 16],
    g_uv: &[i32; 16],
    r_uv: &[i32; 16],
    out: &mut [u8],
) {
    let mut b = [0u8; 16];
    let mut g = [0u8; 16];
    let mut r = [0u8; 16];
    for k in 0..16 {
        let c = (y_chunk[k] as i32 - 16).max(0) * 298;
        b[k] = ((c + b_uv[k]) >> 8).clamp(0, 255) as u8;
        g[k] = ((c + g_uv[k]) >> 8).clamp(0, 255) as u8;
        r[k] = ((c + r_uv[k]) >> 8).clamp(0, 255) as u8;
    }
    for k in 0..16 {
        out[k * 3] = b[k];
        out[k * 3 + 1] = g[k];
        out[k * 3 + 2] = r[k];
    }
}

/// Convert NV12 into a caller-owned BGR buffer, reusing capacity and decoding 2 rows per UV load.
pub fn nv12_to_bgr_into(
    nv12: &[u8],
    width: usize,
    height: usize,
    stride: usize,
    dst: &mut Vec<u8>,
) -> bool {
    if width == 0 || height == 0 || (width & 1) != 0 || (height & 1) != 0 || stride < width {
        return false;
    }
    let Some(y_bytes) = stride.checked_mul(height) else {
        return false;
    };
    let Some(uv_bytes) = stride.checked_mul(height >> 1) else {
        return false;
    };
    let Some(total_src) = y_bytes.checked_add(uv_bytes) else {
        return false;
    };
    if nv12.len() < total_src {
        return false;
    }
    let Some(out_len) = width.checked_mul(height).and_then(|n| n.checked_mul(3)) else {
        return false;
    };
    dst.resize(out_len, 0);

    let y_plane = &nv12[..y_bytes];
    let uv_plane = &nv12[y_bytes..y_bytes + uv_bytes];
    let row_bytes = width * 3;
    let rem_px = width - (width & 15);
    let rem_out = rem_px * 3;

    for (pair_idx, out_two_rows) in dst.chunks_exact_mut(row_bytes * 2).enumerate() {
        let y_top = pair_idx * 2;
        let y0_row = &y_plane[y_top * stride..y_top * stride + width];
        let y1_row = &y_plane[(y_top + 1) * stride..(y_top + 1) * stride + width];
        let uv_row = &uv_plane[pair_idx * stride..pair_idx * stride + width];
        let (out0, out1) = out_two_rows.split_at_mut(row_bytes);

        // 16-pixel SIMD blocks (8 UV pairs shared across 2 rows -> 32 BGR pixels per UV load).
        for ((((y0c, y1c), uvc), o0c), o1c) in y0_row
            .chunks_exact(16)
            .zip(y1_row.chunks_exact(16))
            .zip(uv_row.chunks_exact(16))
            .zip(out0.chunks_exact_mut(48))
            .zip(out1.chunks_exact_mut(48))
        {
            let mut d = [0i32; 8];
            let mut e = [0i32; 8];
            for k in 0..8 {
                d[k] = uvc[k * 2] as i32 - 128;
                e[k] = uvc[k * 2 + 1] as i32 - 128;
            }
            let mut b8 = [0i32; 8];
            let mut g8 = [0i32; 8];
            let mut r8 = [0i32; 8];
            for k in 0..8 {
                b8[k] = 516 * d[k] + 128;
                g8[k] = -100 * d[k] - 208 * e[k] + 128;
                r8[k] = 409 * e[k] + 128;
            }
            let mut b_uv = [0i32; 16];
            let mut g_uv = [0i32; 16];
            let mut r_uv = [0i32; 16];
            for k in 0..8 {
                b_uv[k * 2] = b8[k];
                b_uv[k * 2 + 1] = b8[k];
                g_uv[k * 2] = g8[k];
                g_uv[k * 2 + 1] = g8[k];
                r_uv[k * 2] = r8[k];
                r_uv[k * 2 + 1] = r8[k];
            }
            nv12_row16_to_bgr(y0c, &b_uv, &g_uv, &r_uv, o0c);
            nv12_row16_to_bgr(y1c, &b_uv, &g_uv, &r_uv, o1c);
        }

        if rem_px < width {
            for ((((yp0, yp1), uv), o0), o1) in y0_row[rem_px..]
                .chunks_exact(2)
                .zip(y1_row[rem_px..].chunks_exact(2))
                .zip(uv_row[rem_px..].chunks_exact(2))
                .zip(out0[rem_out..].chunks_exact_mut(6))
                .zip(out1[rem_out..].chunks_exact_mut(6))
            {
                let d = uv[0] as i32 - 128;
                let e = uv[1] as i32 - 128;
                let r_uv = 409 * e + 128;
                let g_uv = -100 * d - 208 * e + 128;
                let b_uv = 516 * d + 128;

                let y00 = (yp0[0] as i32 - 16).max(0) * 298;
                o0[0] = clip_u8((y00 + b_uv) >> 8);
                o0[1] = clip_u8((y00 + g_uv) >> 8);
                o0[2] = clip_u8((y00 + r_uv) >> 8);

                let y01 = (yp0[1] as i32 - 16).max(0) * 298;
                o0[3] = clip_u8((y01 + b_uv) >> 8);
                o0[4] = clip_u8((y01 + g_uv) >> 8);
                o0[5] = clip_u8((y01 + r_uv) >> 8);

                let y10 = (yp1[0] as i32 - 16).max(0) * 298;
                o1[0] = clip_u8((y10 + b_uv) >> 8);
                o1[1] = clip_u8((y10 + g_uv) >> 8);
                o1[2] = clip_u8((y10 + r_uv) >> 8);

                let y11 = (yp1[1] as i32 - 16).max(0) * 298;
                o1[3] = clip_u8((y11 + b_uv) >> 8);
                o1[4] = clip_u8((y11 + g_uv) >> 8);
                o1[5] = clip_u8((y11 + r_uv) >> 8);
            }
        }
    }
    true
}

pub fn nv12_to_bgr(nv12: &[u8], width: usize, height: usize, stride: usize) -> Option<Vec<u8>> {
    let mut bgr = Vec::new();
    nv12_to_bgr_into(nv12, width, height, stride, &mut bgr).then_some(bgr)
}
