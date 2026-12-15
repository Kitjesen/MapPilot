//! BPU detector post-processing kernels: class-aware NMS and YOLOE row decoding.

use std::collections::HashSet;

#[cfg(feature = "extension-module")]
use pyo3::buffer::{ElementType, PyUntypedBuffer};
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;
#[cfg(feature = "extension-module")]
use pyo3::types::{PyBytes, PySlice, PyTuple};

#[cfg(feature = "extension-module")]
use crate::py_array::{
    ensure_array, make_f32_array1, make_f32_array2, make_i64_array1, read_f32_vec, read_f64_vec,
    read_i64_vec,
};

pub type YoloeCandidate = (f64, i64, i64, f64, f64, f64, f64);
pub type ProtoBound = Option<(i64, i64, i64, i64)>;
pub type UnionBound = (i64, i64, i64, i64);

#[inline]
pub fn iou_f32(a: [f32; 4], b: [f32; 4]) -> f32 {
    let ix1 = a[0].max(b[0]);
    let iy1 = a[1].max(b[1]);
    let ix2 = a[2].min(b[2]);
    let iy2 = a[3].min(b[3]);
    let inter = (ix2 - ix1).max(0.0_f32) * (iy2 - iy1).max(0.0_f32);
    let a1 = (a[2] - a[0]) * (a[3] - a[1]);
    let a2 = (b[2] - b[0]) * (b[3] - b[1]);
    let denom = (a1 + a2 - inter).max(1e-6_f32);
    inter / denom
}

/// Greedy class-aware NMS ordered by ascending class id and descending score.
pub fn nms_by_class_core(
    b_arr: &[[f32; 4]],
    s_vec: &[f32],
    c_vec: &[i64],
    iou_thr: f64,
) -> Vec<i64> {
    let n = b_arr.len().min(s_vec.len()).min(c_vec.len());
    if n == 0 {
        return Vec::new();
    }
    if !b_arr[..n]
        .iter()
        .all(|b| b.iter().all(|v| v.is_finite()))
        || !s_vec[..n].iter().all(|v| v.is_finite())
    {
        return Vec::new();
    }

    let mut by_class: Vec<(i64, usize)> = (0..n).map(|i| (c_vec[i], i)).collect();
    by_class.sort_unstable();

    // Matches NumPy 1.x float32 comparison `ious (float32) < iou_thr (float)`.
    let thr_f32 = iou_thr as f32;
    let mut keep: Vec<i64> = Vec::with_capacity(n.min(128));
    let mut order: Vec<usize> = Vec::new();
    let mut suppressed: Vec<bool> = Vec::new();

    let mut start = 0usize;
    while start < n {
        let cid = by_class[start].0;
        let mut end = start + 1;
        while end < n && by_class[end].0 == cid {
            end += 1;
        }

        order.clear();
        order.extend(by_class[start..end].iter().map(|&(_, idx)| idx));
        order.sort_unstable_by(|&a, &b| s_vec[b].total_cmp(&s_vec[a]).then_with(|| a.cmp(&b)));

        let m = order.len();
        suppressed.clear();
        suppressed.resize(m, false);

        for i in 0..m {
            if suppressed[i] {
                continue;
            }
            let pivot_idx = order[i];
            let pivot_box = b_arr[pivot_idx];
            keep.push(pivot_idx as i64);
            for j in (i + 1)..m {
                if !suppressed[j] {
                    let iou = iou_f32(pivot_box, b_arr[order[j]]);
                    if !(iou < thr_f32) {
                        suppressed[j] = true;
                    }
                }
            }
        }

        start = end;
    }

    keep
}

/// Rank decoded YOLOE candidates and compute per-detection and union proto crop bounds.
#[allow(clippy::too_many_arguments)]
pub fn finalize_yoloe_candidates(
    mut candidates: Vec<YoloeCandidate>,
    scale: f64,
    pad_x: i64,
    pad_y: i64,
    max_detections: i64,
    proto_h: i64,
    proto_w: i64,
) -> (Vec<YoloeCandidate>, Vec<ProtoBound>, UnionBound) {
    if candidates.is_empty() {
        return (Vec::new(), Vec::new(), (0, 0, 0, 0));
    }

    candidates.sort_by(|a, b| b.0.total_cmp(&a.0));
    if max_detections > 0 && (candidates.len() as i64) > max_detections {
        candidates.truncate(max_detections as usize);
    }

    let mut proto_bounds: Vec<ProtoBound> = vec![None; candidates.len()];
    if proto_h <= 0 || proto_w <= 0 {
        return (candidates, proto_bounds, (0, 0, 0, 0));
    }

    let pad_x_f = pad_x as f64;
    let pad_y_f = pad_y as f64;
    let pw_f = proto_w as f64;
    let ph_f = proto_h as f64;
    let mut min_x = proto_w;
    let mut min_y = proto_h;
    let mut max_x = 0i64;
    let mut max_y = 0i64;

    for (idx, &(_, _, _, x1, y1, x2, y2)) in candidates.iter().enumerate() {
        let fx1 = (x1 * scale + pad_x_f) * 0.25;
        let fy1 = (y1 * scale + pad_y_f) * 0.25;
        let fx2 = (x2 * scale + pad_x_f) * 0.25;
        let fy2 = (y2 * scale + pad_y_f) * 0.25;
        if !(fx1.is_finite() && fy1.is_finite() && fx2.is_finite() && fy2.is_finite()) {
            continue;
        }
        let bx1 = if fx1 <= 0.0 {
            0
        } else if fx1 >= pw_f {
            proto_w
        } else {
            fx1 as i64
        };
        let by1 = if fy1 <= 0.0 {
            0
        } else if fy1 >= ph_f {
            proto_h
        } else {
            fy1 as i64
        };
        let bx2 = if fx2 <= -1.0 {
            0
        } else if fx2 >= pw_f {
            proto_w
        } else {
            proto_w.min((fx2 as i64) + 1)
        };
        let by2 = if fy2 <= -1.0 {
            0
        } else if fy2 >= ph_f {
            proto_h
        } else {
            proto_h.min((fy2 as i64) + 1)
        };

        if bx2 > bx1 && by2 > by1 {
            proto_bounds[idx] = Some((bx1, by1, bx2, by2));
            if bx1 < min_x {
                min_x = bx1;
            }
            if by1 < min_y {
                min_y = by1;
            }
            if bx2 > max_x {
                max_x = bx2;
            }
            if by2 > max_y {
                max_y = by2;
            }
        }
    }

    if max_x > min_x && max_y > min_y {
        (candidates, proto_bounds, (min_x, min_y, max_x, max_y))
    } else {
        (candidates, proto_bounds, (0, 0, 0, 0))
    }
}

/// Pure-Rust YOLOE row decode over a flat row-major `f64` matrix (`rows x cols`, `cols >= 6`).
#[allow(clippy::too_many_arguments)]
pub fn decode_yoloe_rows_f64(
    vals: &[f64],
    rows: usize,
    cols: usize,
    allowed: &HashSet<i64>,
    scale: f64,
    pad_x: i64,
    pad_y: i64,
    h0: i64,
    w0: i64,
    threshold: f64,
    min_box_size_px: i64,
    max_detections: i64,
    proto_h: i64,
    proto_w: i64,
) -> (Vec<YoloeCandidate>, Vec<ProtoBound>, UnionBound) {
    if rows == 0 || cols < 6 || h0 <= 0 || w0 <= 0 || !(scale.is_finite() && scale > 0.0) {
        return (Vec::new(), Vec::new(), (0, 0, 0, 0));
    }

    let h0_f = h0 as f64;
    let w0_f = w0 as f64;
    let pad_x_f = pad_x as f64;
    let pad_y_f = pad_y as f64;
    let min_sz = min_box_size_px as f64;
    let has_allowed = !allowed.is_empty();
    let mut candidates: Vec<YoloeCandidate> = Vec::with_capacity(rows.min(64));

    for i in 0..rows {
        let b = i * cols;
        let score = vals[b + 4];
        if !(score >= threshold) {
            continue;
        }
        let (r0, r1, r2, r3, r5) = (vals[b], vals[b + 1], vals[b + 2], vals[b + 3], vals[b + 5]);
        if !(r0.is_finite()
            && r1.is_finite()
            && r2.is_finite()
            && r3.is_finite()
            && score.is_finite()
            && r5.is_finite()
            && r5.abs() <= 1e9)
        {
            continue;
        }
        let cid = r5 as i64;
        let x1 = ((r0 - pad_x_f) / scale).min(w0_f).max(0.0);
        let y1 = ((r1 - pad_y_f) / scale).min(h0_f).max(0.0);
        let x2 = ((r2 - pad_x_f) / scale).min(w0_f).max(0.0);
        let y2 = ((r3 - pad_y_f) / scale).min(h0_f).max(0.0);

        if (x2 - x1) < min_sz || (y2 - y1) < min_sz {
            continue;
        }
        if has_allowed && !allowed.contains(&cid) {
            continue;
        }
        candidates.push((score, i as i64, cid, x1, y1, x2, y2));
    }

    finalize_yoloe_candidates(
        candidates,
        scale,
        pad_x,
        pad_y,
        max_detections,
        proto_h,
        proto_w,
    )
}

#[cfg(feature = "extension-module")]
#[pyfunction]
pub fn nms_by_class(
    py: Python<'_>,
    boxes: &Bound<'_, PyAny>,
    scores: &Bound<'_, PyAny>,
    classes: &Bound<'_, PyAny>,
    iou_thr: f64,
) -> PyResult<Vec<i64>> {
    if boxes.is_none() || scores.is_none() || classes.is_none() {
        return Ok(Vec::new());
    }

    let b_ndim: usize = boxes.getattr("ndim")?.extract()?;
    let s_ndim: usize = scores.getattr("ndim")?.extract()?;
    let c_ndim: usize = classes.getattr("ndim")?.extract()?;
    if b_ndim != 2 || s_ndim != 1 || c_ndim != 1 {
        return Ok(Vec::new());
    }

    let b_shape: Vec<usize> = boxes.getattr("shape")?.extract()?;
    let s_shape: Vec<usize> = scores.getattr("shape")?.extract()?;
    let c_shape: Vec<usize> = classes.getattr("shape")?.extract()?;
    if b_shape[1] < 4 {
        return Ok(Vec::new());
    }

    let n = b_shape[0].min(s_shape[0]).min(c_shape[0]);
    if n == 0 {
        return Ok(Vec::new());
    }

    let b_sub = if b_shape[0] == n && b_shape[1] == 4 {
        boxes.clone()
    } else {
        let s0 = PySlice::new(py, 0, n as isize, 1);
        let s1 = PySlice::new(py, 0, 4, 1);
        boxes.get_item(PyTuple::new(py, &[&s0, &s1])?)?
    };
    let s_sub = if s_shape[0] == n {
        scores.clone()
    } else {
        scores.get_item(PySlice::new(py, 0, n as isize, 1))?
    };
    let c_sub = if c_shape[0] == n {
        classes.clone()
    } else {
        classes.get_item(PySlice::new(py, 0, n as isize, 1))?
    };

    let b_flat = read_f32_vec(&b_sub)?;
    let s_vec = read_f32_vec(&s_sub)?;
    let c_vec = read_i64_vec(&c_sub)?;
    if b_flat.len() < n * 4 || s_vec.len() < n || c_vec.len() < n {
        return Ok(Vec::new());
    }

    let mut b_arr: Vec<[f32; 4]> = Vec::with_capacity(n);
    for chunk in b_flat[..n * 4].chunks_exact(4) {
        b_arr.push([chunk[0], chunk[1], chunk[2], chunk[3]]);
    }

    Ok(nms_by_class_core(&b_arr, &s_vec[..n], &c_vec[..n], iou_thr))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn decode_yoloe_detections(
    det_out: &Bound<'_, PyAny>,
    allowed: HashSet<i64>,
    scale: f64,
    pad_x: i64,
    pad_y: i64,
    h0: i64,
    w0: i64,
    threshold: f64,
    min_box_size_px: i64,
    max_detections: i64,
    proto_h: i64,
    proto_w: i64,
) -> PyResult<(Vec<YoloeCandidate>, Vec<ProtoBound>, UnionBound)> {
    if det_out.is_none() || h0 <= 0 || w0 <= 0 || !(scale.is_finite() && scale > 0.0) {
        return Ok((Vec::new(), Vec::new(), (0, 0, 0, 0)));
    }

    let ndim: usize = det_out.getattr("ndim")?.extract()?;
    if ndim != 2 {
        return Ok((Vec::new(), Vec::new(), (0, 0, 0, 0)));
    }
    let shape: Vec<usize> = det_out.getattr("shape")?.extract()?;
    let (rows, cols) = (shape[0], shape[1]);
    if cols < 6 || rows == 0 {
        return Ok((Vec::new(), Vec::new(), (0, 0, 0, 0)));
    }

    let py = det_out.py();
    if let Ok(untyped) = PyUntypedBuffer::get(det_out) {
        if ElementType::from_format(untyped.format()) == (ElementType::Float { bytes: 4 }) {
            if let Ok(buf) = untyped.into_typed::<f32>() {
                #[allow(deprecated)]
                if let Some(slice) = buf.as_slice(py) {
                    if slice.len() >= rows * cols {
                        let h0_f = h0 as f64;
                        let w0_f = w0 as f64;
                        let pad_x_f = pad_x as f64;
                        let pad_y_f = pad_y as f64;
                        let min_sz = min_box_size_px as f64;
                        let has_allowed = !allowed.is_empty();
                        let mut candidates: Vec<YoloeCandidate> =
                            Vec::with_capacity(rows.min(64));
                        for i in 0..rows {
                            let b = i * cols;
                            let score = slice[b + 4].get() as f64;
                            if !(score >= threshold) {
                                continue;
                            }
                            let r0 = slice[b].get() as f64;
                            let r1 = slice[b + 1].get() as f64;
                            let r2 = slice[b + 2].get() as f64;
                            let r3 = slice[b + 3].get() as f64;
                            let r5 = slice[b + 5].get() as f64;
                            if !(r0.is_finite()
                                && r1.is_finite()
                                && r2.is_finite()
                                && r3.is_finite()
                                && score.is_finite()
                                && r5.is_finite()
                                && r5.abs() <= 1e9)
                            {
                                continue;
                            }
                            let cid = r5 as i64;
                            let x1 = ((r0 - pad_x_f) / scale).min(w0_f).max(0.0);
                            let y1 = ((r1 - pad_y_f) / scale).min(h0_f).max(0.0);
                            let x2 = ((r2 - pad_x_f) / scale).min(w0_f).max(0.0);
                            let y2 = ((r3 - pad_y_f) / scale).min(h0_f).max(0.0);
                            if (x2 - x1) < min_sz || (y2 - y1) < min_sz {
                                continue;
                            }
                            if has_allowed && !allowed.contains(&cid) {
                                continue;
                            }
                            candidates.push((score, i as i64, cid, x1, y1, x2, y2));
                        }
                        return Ok(finalize_yoloe_candidates(
                            candidates,
                            scale,
                            pad_x,
                            pad_y,
                            max_detections,
                            proto_h,
                            proto_w,
                        ));
                    }
                }
            }
        }
    }

    let dtype_str: String = det_out.getattr("dtype")?.getattr("str")?.extract()?;
    if dtype_str == "<f4" {
        let h0_f = h0 as f64;
        let w0_f = w0 as f64;
        let pad_x_f = pad_x as f64;
        let pad_y_f = pad_y as f64;
        let min_sz = min_box_size_px as f64;
        let has_allowed = !allowed.is_empty();
        let mut candidates: Vec<YoloeCandidate> = Vec::with_capacity(rows.min(64));

        let b_obj = det_out.call_method0("tobytes")?;
        let pb: Bound<'_, PyBytes> = b_obj.extract()?;
        let raw = pb.as_bytes();
        let row_bytes = cols * 4;
        for (i, row_raw) in raw.chunks_exact(row_bytes).take(rows).enumerate() {
            let score =
                f32::from_le_bytes([row_raw[16], row_raw[17], row_raw[18], row_raw[19]]) as f64;
            if !(score >= threshold) {
                continue;
            }
            let r0 = f32::from_le_bytes([row_raw[0], row_raw[1], row_raw[2], row_raw[3]]) as f64;
            let r1 = f32::from_le_bytes([row_raw[4], row_raw[5], row_raw[6], row_raw[7]]) as f64;
            let r2 = f32::from_le_bytes([row_raw[8], row_raw[9], row_raw[10], row_raw[11]]) as f64;
            let r3 =
                f32::from_le_bytes([row_raw[12], row_raw[13], row_raw[14], row_raw[15]]) as f64;
            let r5 =
                f32::from_le_bytes([row_raw[20], row_raw[21], row_raw[22], row_raw[23]]) as f64;

            if !(r0.is_finite()
                && r1.is_finite()
                && r2.is_finite()
                && r3.is_finite()
                && score.is_finite()
                && r5.is_finite()
                && r5.abs() <= 1e9)
            {
                continue;
            }
            let cid = r5 as i64;
            let x1 = ((r0 - pad_x_f) / scale).min(w0_f).max(0.0);
            let y1 = ((r1 - pad_y_f) / scale).min(h0_f).max(0.0);
            let x2 = ((r2 - pad_x_f) / scale).min(w0_f).max(0.0);
            let y2 = ((r3 - pad_y_f) / scale).min(h0_f).max(0.0);

            if (x2 - x1) < min_sz || (y2 - y1) < min_sz {
                continue;
            }
            if has_allowed && !allowed.contains(&cid) {
                continue;
            }
            candidates.push((score, i as i64, cid, x1, y1, x2, y2));
        }
        return Ok(finalize_yoloe_candidates(
            candidates,
            scale,
            pad_x,
            pad_y,
            max_detections,
            proto_h,
            proto_w,
        ));
    }

    let vals = read_f64_vec(det_out)?;
    Ok(decode_yoloe_rows_f64(
        &vals,
        rows,
        cols,
        &allowed,
        scale,
        pad_x,
        pad_y,
        h0,
        w0,
        threshold,
        min_box_size_px,
        max_detections,
        proto_h,
        proto_w,
    ))
}

/// Pure-Rust single-stride DFL softmax + box decode appending into output buffers.
#[allow(clippy::too_many_arguments)]
pub fn decode_dfl_head_f32(
    cls_logits: &[f32],
    bbox_raw: &[f32],
    bbox_scale: Option<&[f32]>,
    mask_coeffs: Option<&[f32]>,
    h: usize,
    w: usize,
    num_classes: usize,
    mask_ch: usize,
    stride: i64,
    scale: f64,
    pad_x: i64,
    pad_y: i64,
    orig_h: i64,
    orig_w: i64,
    threshold: f64,
    out_boxes: &mut Vec<f32>,
    out_scores: &mut Vec<f32>,
    out_classes: &mut Vec<i64>,
    out_masks: &mut Vec<f32>,
) {
    if !(threshold < 1.0)
        || h == 0
        || w == 0
        || num_classes == 0
        || cls_logits.len() < h * w * num_classes
        || bbox_raw.len() < h * w * 64
    {
        return;
    }

    let logit_thr = if threshold <= 1e-37 {
        f32::NEG_INFINITY
    } else {
        let thr_safe = threshold.min(1.0 - 1e-6);
        ((thr_safe / (1.0 - thr_safe)).ln() - 1e-4) as f32
    };
    let thr_f32 = threshold as f32;
    let stride_f = stride as f32;
    let pad_x_f = pad_x as f32;
    let pad_y_f = pad_y as f32;
    let scale_f = scale as f32;
    let orig_w_f = orig_w as f32;
    let orig_h_f = orig_h as f32;

    let mut bbox_f = [0.0_f32; 64];
    for y in 0..h {
        for x in 0..w {
            let cell = y * w + x;
            let cls_row = &cls_logits[cell * num_classes..(cell + 1) * num_classes];
            let mut max_logit = cls_row[0];
            let mut max_cid = 0i64;
            let mut has_nan = max_logit.is_nan();
            for (c, &v) in cls_row.iter().enumerate().skip(1) {
                if v.is_nan() {
                    has_nan = true;
                    break;
                }
                if v > max_logit {
                    max_logit = v;
                    max_cid = c as i64;
                }
            }
            if has_nan || !(max_logit > logit_thr) {
                continue;
            }

            // Sigmoid is strictly monotonic below f32 saturation (~16.63); only scan
            // all classes when max_logit is near saturation to preserve first-argmax tiebreak.
            let (best_score, best_cid) = if max_logit < 15.0_f32 {
                (1.0_f32 / (1.0_f32 + (-max_logit).exp()), max_cid)
            } else {
                let mut bs = f32::NEG_INFINITY;
                let mut bc = 0i64;
                for (c, &v) in cls_row.iter().enumerate() {
                    let s = 1.0_f32 / (1.0_f32 + (-v).exp());
                    if s > bs {
                        bs = s;
                        bc = c as i64;
                    }
                }
                (bs, bc)
            };
            if !(best_score > thr_f32) {
                continue;
            }

            let b_slice = &bbox_raw[cell * 64..(cell + 1) * 64];
            if let Some(sc) = bbox_scale {
                if sc.len() >= 64 {
                    for k in 0..64 {
                        bbox_f[k] = b_slice[k] * sc[k];
                    }
                } else if sc.len() == 1 {
                    let s0 = sc[0];
                    for k in 0..64 {
                        bbox_f[k] = b_slice[k] * s0;
                    }
                } else {
                    bbox_f.copy_from_slice(b_slice);
                }
            } else {
                bbox_f.copy_from_slice(b_slice);
            }

            let mut dist = [0.0_f32; 4];
            for side in 0..4 {
                let base = side * 16;
                let mut max_v = bbox_f[base];
                for k in 1..16 {
                    let v = bbox_f[base + k];
                    if v > max_v || v.is_nan() {
                        max_v = v;
                    }
                }
                let mut exps = [0.0_f32; 16];
                let mut sum_e = 0.0_f32;
                for k in 0..16 {
                    let e = (bbox_f[base + k] - max_v).exp();
                    exps[k] = e;
                    sum_e += e;
                }
                let mut d = 0.0_f32;
                for k in 0..16 {
                    d += (exps[k] / sum_e) * (k as f32);
                }
                dist[side] = d;
            }

            let cx = (x as f32 + 0.5_f32) * stride_f;
            let cy = (y as f32 + 0.5_f32) * stride_f;
            let x1 = ((cx - dist[0] * stride_f - pad_x_f) / scale_f).clamp(0.0_f32, orig_w_f);
            let y1 = ((cy - dist[1] * stride_f - pad_y_f) / scale_f).clamp(0.0_f32, orig_h_f);
            let x2 = ((cx + dist[2] * stride_f - pad_x_f) / scale_f).clamp(0.0_f32, orig_w_f);
            let y2 = ((cy + dist[3] * stride_f - pad_y_f) / scale_f).clamp(0.0_f32, orig_h_f);

            out_boxes.extend_from_slice(&[x1, y1, x2, y2]);
            out_scores.push(best_score);
            out_classes.push(best_cid);
            if let Some(mc) = mask_coeffs {
                if mask_ch > 0 && mc.len() >= (cell + 1) * mask_ch {
                    out_masks.extend_from_slice(&mc[cell * mask_ch..(cell + 1) * mask_ch]);
                }
            }
        }
    }
}

/// Pure-Rust prototype mask crop matmul + clip([-50, 50]) + sigmoid for HWC or CHW proto tensors.
#[allow(clippy::too_many_arguments)]
pub fn decode_proto_masks_core(
    proto: &[f32],
    ph: usize,
    pw: usize,
    ch: usize,
    is_chw: bool,
    coeffs: &[f32],
    boxes: &[f64],
    n_boxes: usize,
    scale: f64,
    pad_x: i64,
    pad_y: i64,
) -> Vec<Option<(usize, usize, Vec<f32>)>> {
    let mut results: Vec<Option<(usize, usize, Vec<f32>)>> = vec![None; n_boxes];
    if n_boxes == 0
        || ph == 0
        || pw == 0
        || ch == 0
        || proto.len() < ph * pw * ch
        || coeffs.len() < n_boxes * ch
        || boxes.len() < n_boxes * 4
        || !(scale.is_finite() && scale > 0.0)
    {
        return results;
    }

    let pad_x_f = pad_x as f64;
    let pad_y_f = pad_y as f64;
    let pw_i = pw as i64;
    let ph_i = ph as i64;
    let pw_f = pw as f64;
    let ph_f = ph as f64;

    let mut bounds: Vec<Option<(usize, usize, usize, usize)>> = vec![None; n_boxes];
    let mut min_x = pw;
    let mut min_y = ph;
    let mut max_x = 0usize;
    let mut max_y = 0usize;

    for idx in 0..n_boxes {
        let b = &boxes[idx * 4..idx * 4 + 4];
        let fx1 = (b[0] * scale + pad_x_f) * 0.25;
        let fy1 = (b[1] * scale + pad_y_f) * 0.25;
        let fx2 = (b[2] * scale + pad_x_f) * 0.25;
        let fy2 = (b[3] * scale + pad_y_f) * 0.25;
        if !(fx1.is_finite() && fy1.is_finite() && fx2.is_finite() && fy2.is_finite()) {
            continue;
        }
        let bx1 = if fx1 <= 0.0 {
            0
        } else if fx1 >= pw_f {
            pw_i
        } else {
            fx1 as i64
        };
        let by1 = if fy1 <= 0.0 {
            0
        } else if fy1 >= ph_f {
            ph_i
        } else {
            fy1 as i64
        };
        let bx2 = if fx2 <= -1.0 {
            0
        } else if fx2 >= pw_f {
            pw_i
        } else {
            pw_i.min((fx2 as i64) + 1)
        };
        let by2 = if fy2 <= -1.0 {
            0
        } else if fy2 >= ph_f {
            ph_i
        } else {
            ph_i.min((fy2 as i64) + 1)
        };
        if bx2 > bx1 && by2 > by1 {
            let (ux1, uy1, ux2, uy2) = (bx1 as usize, by1 as usize, bx2 as usize, by2 as usize);
            bounds[idx] = Some((ux1, uy1, ux2, uy2));
            if ux1 < min_x {
                min_x = ux1;
            }
            if uy1 < min_y {
                min_y = uy1;
            }
            if ux2 > max_x {
                max_x = ux2;
            }
            if uy2 > max_y {
                max_y = uy2;
            }
        }
    }

    if max_x <= min_x || max_y <= min_y {
        return results;
    }

    if is_chw {
        // Direct CHW plane accumulation: zero transpose copy and SIMD-friendly contiguous row FMA.
        let plane = ph * pw;
        for idx in 0..n_boxes {
            let Some((bx1, by1, bx2, by2)) = bounds[idx] else {
                continue;
            };
            let cw = bx2 - bx1;
            let ch_h = by2 - by1;
            let coeff = &coeffs[idx * ch..(idx + 1) * ch];
            let mut acc = vec![0.0_f32; ch_h * cw];

            let mut c = 0usize;
            while c + 4 <= ch {
                let (w0, w1, w2, w3) = (coeff[c], coeff[c + 1], coeff[c + 2], coeff[c + 3]);
                let p0 = c * plane;
                let p1 = (c + 1) * plane;
                let p2 = (c + 2) * plane;
                let p3 = (c + 3) * plane;
                for r in 0..ch_h {
                    let y_off = (by1 + r) * pw + bx1;
                    let s0 = &proto[p0 + y_off..p0 + y_off + cw];
                    let s1 = &proto[p1 + y_off..p1 + y_off + cw];
                    let s2 = &proto[p2 + y_off..p2 + y_off + cw];
                    let s3 = &proto[p3 + y_off..p3 + y_off + cw];
                    let dst = &mut acc[r * cw..(r + 1) * cw];
                    for x in 0..cw {
                        dst[x] += s0[x] * w0 + s1[x] * w1 + s2[x] * w2 + s3[x] * w3;
                    }
                }
                c += 4;
            }
            while c < ch {
                let w = coeff[c];
                let pc = c * plane;
                for r in 0..ch_h {
                    let y_off = (by1 + r) * pw + bx1;
                    let sc = &proto[pc + y_off..pc + y_off + cw];
                    let dst = &mut acc[r * cw..(r + 1) * cw];
                    for x in 0..cw {
                        dst[x] += sc[x] * w;
                    }
                }
                c += 1;
            }

            for v in &mut acc {
                let clamped = v.clamp(-50.0_f32, 50.0_f32);
                *v = 1.0_f32 / (1.0_f32 + (-clamped).exp());
            }
            results[idx] = Some((ch_h, cw, acc));
        }
        return results;
    }

    // HWC layout: 4-way unrolled dot product with zero union copy.
    for idx in 0..n_boxes {
        let Some((bx1, by1, bx2, by2)) = bounds[idx] else {
            continue;
        };
        let cw = bx2 - bx1;
        let ch_h = by2 - by1;
        let coeff = &coeffs[idx * ch..(idx + 1) * ch];
        let mut crop = Vec::with_capacity(ch_h * cw);

        for y in by1..by2 {
            let row_base = (y * pw + bx1) * ch;
            for x in 0..cw {
                let p_vec = &proto[row_base + x * ch..row_base + (x + 1) * ch];
                let mut a0 = 0.0_f32;
                let mut a1 = 0.0_f32;
                let mut a2 = 0.0_f32;
                let mut a3 = 0.0_f32;
                let mut k = 0usize;
                while k + 4 <= ch {
                    a0 += p_vec[k] * coeff[k];
                    a1 += p_vec[k + 1] * coeff[k + 1];
                    a2 += p_vec[k + 2] * coeff[k + 2];
                    a3 += p_vec[k + 3] * coeff[k + 3];
                    k += 4;
                }
                let mut acc = (a0 + a1) + (a2 + a3);
                while k < ch {
                    acc += p_vec[k] * coeff[k];
                    k += 1;
                }
                let clamped = acc.clamp(-50.0_f32, 50.0_f32);
                crop.push(1.0_f32 / (1.0_f32 + (-clamped).exp()));
            }
        }

        results[idx] = Some((ch_h, cw, crop));
    }

    results
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn decode_dfl_heads(
    py: Python<'_>,
    heads: &Bound<'_, PyAny>,
    scale: f64,
    pad_x: i64,
    pad_y: i64,
    orig_h: i64,
    orig_w: i64,
    threshold: f64,
) -> PyResult<(Py<PyAny>, Py<PyAny>, Py<PyAny>, Py<PyAny>)> {
    if !(threshold < 1.0) || !(scale.is_finite() && scale > 0.0) {
        return Ok((
            make_f32_array2(py, 0, 4, &[])?,
            make_f32_array1(py, &[])?,
            make_i64_array1(py, &[])?,
            py.None(),
        ));
    }

    let mut out_boxes: Vec<f32> = Vec::new();
    let mut out_scores: Vec<f32> = Vec::new();
    let mut out_classes: Vec<i64> = Vec::new();
    let mut out_masks: Vec<f32> = Vec::new();
    let mut mask_ch: usize = 0;
    let mut has_masks = false;

    for item in heads.try_iter()? {
        let tup = item?;
        let stride: i64 = tup.get_item(0)?.extract()?;
        let cls_obj = tup.get_item(1)?;
        let bbox_obj = tup.get_item(2)?;
        let scale_obj = tup.get_item(3)?;
        let mask_obj = tup.get_item(4)?;

        let cls_shape: Vec<usize> = cls_obj.getattr("shape")?.extract()?;
        if cls_shape.len() != 3 {
            continue;
        }
        let (h, w, num_classes) = (cls_shape[0], cls_shape[1], cls_shape[2]);
        if h == 0 || w == 0 || num_classes == 0 {
            continue;
        }

        let logit_thr = if threshold <= 1e-37 {
            f32::NEG_INFINITY
        } else {
            let thr_safe = threshold.min(1.0 - 1e-6);
            ((thr_safe / (1.0 - thr_safe)).ln() - 1e-4) as f32
        };
        let thr_f32 = threshold as f32;

        // Single-pass prefilter directly on raw f32 bytes when contiguous <f4 (zero Vec<f32> copy).
        let cls_dtype: String = cls_obj.getattr("dtype")?.getattr("str")?.extract()?;
        let mut surviving: Vec<(usize, usize, usize, f32, i64)> = Vec::new();
        if cls_dtype == "<f4" {
            let b_obj = cls_obj.call_method0("tobytes")?;
            let pb: Bound<'_, PyBytes> = b_obj.extract()?;
            let raw = pb.as_bytes();
            let row_bytes = num_classes * 4;
            if raw.len() >= h * w * row_bytes {
                for cell in 0..(h * w) {
                    let row = &raw[cell * row_bytes..(cell + 1) * row_bytes];
                    let mut max_logit =
                        f32::from_le_bytes([row[0], row[1], row[2], row[3]]);
                    let mut max_cid = 0i64;
                    let mut has_nan = max_logit.is_nan();
                    for c in 1..num_classes {
                        let off = c * 4;
                        let v = f32::from_le_bytes([
                            row[off],
                            row[off + 1],
                            row[off + 2],
                            row[off + 3],
                        ]);
                        if v.is_nan() {
                            has_nan = true;
                            break;
                        }
                        if v > max_logit {
                            max_logit = v;
                            max_cid = c as i64;
                        }
                    }
                    if has_nan || !(max_logit > logit_thr) {
                        continue;
                    }
                    let (best_score, best_cid) = if max_logit < 15.0_f32 {
                        (1.0_f32 / (1.0_f32 + (-max_logit).exp()), max_cid)
                    } else {
                        let mut bs = f32::NEG_INFINITY;
                        let mut bc = 0i64;
                        for c in 0..num_classes {
                            let off = c * 4;
                            let v = f32::from_le_bytes([
                                row[off],
                                row[off + 1],
                                row[off + 2],
                                row[off + 3],
                            ]);
                            let s = 1.0_f32 / (1.0_f32 + (-v).exp());
                            if s > bs {
                                bs = s;
                                bc = c as i64;
                            }
                        }
                        (bs, bc)
                    };
                    if best_score > thr_f32 {
                        surviving.push((cell / w, cell % w, cell, best_score, best_cid));
                    }
                }
            }
        } else {
            let cls_vec = read_f32_vec(&cls_obj)?;
            if cls_vec.len() >= h * w * num_classes {
                for cell in 0..(h * w) {
                    let row = &cls_vec[cell * num_classes..(cell + 1) * num_classes];
                    let mut max_logit = row[0];
                    let mut max_cid = 0i64;
                    let mut has_nan = max_logit.is_nan();
                    for (c, &v) in row.iter().enumerate().skip(1) {
                        if v.is_nan() {
                            has_nan = true;
                            break;
                        }
                        if v > max_logit {
                            max_logit = v;
                            max_cid = c as i64;
                        }
                    }
                    if has_nan || !(max_logit > logit_thr) {
                        continue;
                    }
                    let (best_score, best_cid) = if max_logit < 15.0_f32 {
                        (1.0_f32 / (1.0_f32 + (-max_logit).exp()), max_cid)
                    } else {
                        let mut bs = f32::NEG_INFINITY;
                        let mut bc = 0i64;
                        for (c, &v) in row.iter().enumerate() {
                            let s = 1.0_f32 / (1.0_f32 + (-v).exp());
                            if s > bs {
                                bs = s;
                                bc = c as i64;
                            }
                        }
                        (bs, bc)
                    };
                    if best_score > thr_f32 {
                        surviving.push((cell / w, cell % w, cell, best_score, best_cid));
                    }
                }
            }
        }

        if surviving.is_empty() {
            continue;
        }

        let bbox_scale_vec = if scale_obj.is_none() {
            None
        } else {
            Some(read_f32_vec(&scale_obj)?)
        };

        // Avoid copying multi-MB bbox/mask tensors when few cells survive: gather only surviving rows.
        let use_sparse_gather = surviving.len() <= 512;
        let (bbox_sparse, bbox_full): (Vec<f32>, Vec<f32>) = if use_sparse_gather {
            let ys: Vec<usize> = surviving.iter().map(|&(y, _, _, _, _)| y).collect();
            let xs: Vec<usize> = surviving.iter().map(|&(_, x, _, _, _)| x).collect();
            let idx_tup = PyTuple::new(py, &[ys.into_pyobject(py)?, xs.into_pyobject(py)?])?;
            let sub = bbox_obj.get_item(idx_tup)?;
            (read_f32_vec(&sub)?, Vec::new())
        } else {
            (Vec::new(), read_f32_vec(&bbox_obj)?)
        };

        let mut cur_mc = 0usize;
        let (mc_sparse, mc_full): (Vec<f32>, Vec<f32>) = if mask_obj.is_none() {
            (Vec::new(), Vec::new())
        } else {
            let m_shape: Vec<usize> = mask_obj.getattr("shape")?.extract()?;
            if m_shape.len() == 3 && m_shape[0] == h && m_shape[1] == w && m_shape[2] > 0 {
                has_masks = true;
                mask_ch = m_shape[2];
                cur_mc = m_shape[2];
                if use_sparse_gather {
                    let ys: Vec<usize> = surviving.iter().map(|&(y, _, _, _, _)| y).collect();
                    let xs: Vec<usize> = surviving.iter().map(|&(_, x, _, _, _)| x).collect();
                    let idx_tup = PyTuple::new(py, &[ys.into_pyobject(py)?, xs.into_pyobject(py)?])?;
                    let sub = mask_obj.get_item(idx_tup)?;
                    (read_f32_vec(&sub)?, Vec::new())
                } else {
                    (Vec::new(), read_f32_vec(&mask_obj)?)
                }
            } else {
                (Vec::new(), Vec::new())
            }
        };

        let stride_f = stride as f32;
        let pad_x_f = pad_x as f32;
        let pad_y_f = pad_y as f32;
        let scale_f = scale as f32;
        let orig_w_f = orig_w as f32;
        let orig_h_f = orig_h as f32;
        let mut bbox_f = [0.0_f32; 64];

        for (s_idx, &(y, x, cell, best_score, best_cid)) in surviving.iter().enumerate() {
            if use_sparse_gather {
                let base_b = s_idx * 64;
                if base_b + 64 > bbox_sparse.len() {
                    continue;
                }
                bbox_f.copy_from_slice(&bbox_sparse[base_b..base_b + 64]);
            } else {
                let base_b = cell * 64;
                if base_b + 64 > bbox_full.len() {
                    continue;
                }
                bbox_f.copy_from_slice(&bbox_full[base_b..base_b + 64]);
            }

            if let Some(ref sc) = bbox_scale_vec {
                if sc.len() >= 64 {
                    for k in 0..64 {
                        bbox_f[k] *= sc[k];
                    }
                } else if sc.len() == 1 {
                    let s0 = sc[0];
                    for k in 0..64 {
                        bbox_f[k] *= s0;
                    }
                }
            }

            let mut dist = [0.0_f32; 4];
            for side in 0..4 {
                let base = side * 16;
                let mut max_v = bbox_f[base];
                for k in 1..16 {
                    let v = bbox_f[base + k];
                    if v > max_v || v.is_nan() {
                        max_v = v;
                    }
                }
                let mut exps = [0.0_f32; 16];
                let mut sum_e = 0.0_f32;
                for k in 0..16 {
                    let e = (bbox_f[base + k] - max_v).exp();
                    exps[k] = e;
                    sum_e += e;
                }
                let inv_sum = 1.0_f32 / sum_e;
                let mut d = 0.0_f32;
                for k in 0..16 {
                    d += (exps[k] * inv_sum) * (k as f32);
                }
                dist[side] = d;
            }

            let cx = (x as f32 + 0.5_f32) * stride_f;
            let cy = (y as f32 + 0.5_f32) * stride_f;
            let x1 = ((cx - dist[0] * stride_f - pad_x_f) / scale_f).clamp(0.0_f32, orig_w_f);
            let y1 = ((cy - dist[1] * stride_f - pad_y_f) / scale_f).clamp(0.0_f32, orig_h_f);
            let x2 = ((cx + dist[2] * stride_f - pad_x_f) / scale_f).clamp(0.0_f32, orig_w_f);
            let y2 = ((cy + dist[3] * stride_f - pad_y_f) / scale_f).clamp(0.0_f32, orig_h_f);

            out_boxes.extend_from_slice(&[x1, y1, x2, y2]);
            out_scores.push(best_score);
            out_classes.push(best_cid);
            if cur_mc > 0 {
                if use_sparse_gather {
                    let mb = s_idx * cur_mc;
                    if mb + cur_mc <= mc_sparse.len() {
                        out_masks.extend_from_slice(&mc_sparse[mb..mb + cur_mc]);
                    }
                } else if (cell + 1) * cur_mc <= mc_full.len() {
                    out_masks.extend_from_slice(&mc_full[cell * cur_mc..(cell + 1) * cur_mc]);
                }
            }
        }
    }

    let n = out_scores.len();
    let boxes_py = make_f32_array2(py, n, 4, &out_boxes)?;
    let scores_py = make_f32_array1(py, &out_scores)?;
    let classes_py = make_i64_array1(py, &out_classes)?;
    let masks_py = if has_masks && mask_ch > 0 && out_masks.len() == n * mask_ch && n > 0 {
        make_f32_array2(py, n, mask_ch, &out_masks)?
    } else {
        py.None()
    };

    Ok((boxes_py, scores_py, classes_py, masks_py))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (proto, coeffs, boxes, scale, pad_x, pad_y, is_chw=None))]
#[allow(clippy::too_many_arguments)]
pub fn decode_proto_masks(
    py: Python<'_>,
    proto: &Bound<'_, PyAny>,
    coeffs: &Bound<'_, PyAny>,
    boxes: &Bound<'_, PyAny>,
    scale: f64,
    pad_x: i64,
    pad_y: i64,
    is_chw: Option<bool>,
) -> PyResult<Vec<Py<PyAny>>> {
    let boxes_arr = ensure_array(py, boxes)?;
    let coeffs_arr = ensure_array(py, coeffs)?;
    let proto_arr = ensure_array(py, proto)?;

    let b_shape: Vec<usize> = boxes_arr.getattr("shape")?.extract()?;
    let c_shape: Vec<usize> = coeffs_arr.getattr("shape")?.extract()?;
    let p_shape: Vec<usize> = proto_arr.getattr("shape")?.extract()?;

    if b_shape.len() != 2 || c_shape.len() != 2 || p_shape.len() != 3 || b_shape[1] < 4 {
        let k = if b_shape.is_empty() { 0 } else { b_shape[0] };
        return Ok((0..k).map(|_| py.None()).collect());
    }
    let k = b_shape[0].min(c_shape[0]);
    if k == 0 {
        return Ok(Vec::new());
    }

    let c_ch = c_shape[1];
    let chw = is_chw.unwrap_or_else(|| p_shape[0] == c_ch && p_shape[2] != c_ch);
    let (ph, pw, p_ch) = if chw {
        (p_shape[1], p_shape[2], p_shape[0])
    } else {
        (p_shape[0], p_shape[1], p_shape[2])
    };
    if p_ch != c_ch || !(scale.is_finite() && scale > 0.0) {
        return Ok((0..k).map(|_| py.None()).collect());
    }

    let coeffs_vec = read_f32_vec(&coeffs_arr)?;
    let boxes_raw = read_f64_vec(&boxes_arr)?;
    let boxes_4: Vec<f64> = if b_shape[1] == 4 {
        boxes_raw
    } else {
        boxes_raw
            .chunks_exact(b_shape[1])
            .take(k)
            .flat_map(|r| [r[0], r[1], r[2], r[3]])
            .collect()
    };

    // Compute union proto bounds BEFORE copying proto bytes so only the covered region crosses FFI.
    let pad_x_f = pad_x as f64;
    let pad_y_f = pad_y as f64;
    let pw_i = pw as i64;
    let ph_i = ph as i64;
    let pw_f = pw as f64;
    let ph_f = ph as f64;
    let mut min_x = pw;
    let mut min_y = ph;
    let mut max_x = 0usize;
    let mut max_y = 0usize;
    let mut shifted_boxes = vec![0.0_f64; k * 4];
    for idx in 0..k {
        let b = &boxes_4[idx * 4..idx * 4 + 4];
        let fx1 = (b[0] * scale + pad_x_f) * 0.25;
        let fy1 = (b[1] * scale + pad_y_f) * 0.25;
        let fx2 = (b[2] * scale + pad_x_f) * 0.25;
        let fy2 = (b[3] * scale + pad_y_f) * 0.25;
        if !(fx1.is_finite() && fy1.is_finite() && fx2.is_finite() && fy2.is_finite()) {
            continue;
        }
        let bx1 = if fx1 <= 0.0 { 0 } else if fx1 >= pw_f { pw_i } else { fx1 as i64 };
        let by1 = if fy1 <= 0.0 { 0 } else if fy1 >= ph_f { ph_i } else { fy1 as i64 };
        let bx2 = if fx2 <= -1.0 { 0 } else if fx2 >= pw_f { pw_i } else { pw_i.min((fx2 as i64) + 1) };
        let by2 = if fy2 <= -1.0 { 0 } else if fy2 >= ph_f { ph_i } else { ph_i.min((fy2 as i64) + 1) };
        if bx2 > bx1 && by2 > by1 {
            min_x = min_x.min(bx1 as usize);
            min_y = min_y.min(by1 as usize);
            max_x = max_x.max(bx2 as usize);
            max_y = max_y.max(by2 as usize);
        }
    }
    if max_x <= min_x || max_y <= min_y {
        return Ok((0..k).map(|_| py.None()).collect());
    }

    let uh = max_y - min_y;
    let uw = max_x - min_x;
    let s_all = PySlice::new(py, 0, p_ch as isize, 1);
    let sy = PySlice::new(py, min_y as isize, max_y as isize, 1);
    let sx = PySlice::new(py, min_x as isize, max_x as isize, 1);
    let proto_sub_obj = if chw {
        proto_arr.get_item(PyTuple::new(py, &[&s_all, &sy, &sx])?)?
    } else {
        proto_arr.get_item(PyTuple::new(py, &[&sy, &sx, &s_all])?)?
    };
    let proto_vec = read_f32_vec(&proto_sub_obj)?;

    // Shift box coordinates into union-cropped proto frame by subtracting (min_x*4, min_y*4) from pad.
    shifted_boxes.copy_from_slice(&boxes_4);
    let decoded = decode_proto_masks_core(
        &proto_vec,
        uh,
        uw,
        p_ch,
        chw,
        &coeffs_vec,
        &shifted_boxes,
        k,
        scale,
        pad_x - (min_x as i64) * 4,
        pad_y - (min_y as i64) * 4,
    );

    let mut out = Vec::with_capacity(k);
    for item in decoded {
        match item {
            Some((ch_h, cw, data)) => out.push(make_f32_array2(py, ch_h, cw, &data)?),
            None => out.push(py.None()),
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nms_suppresses_same_class_and_keeps_other_class() {
        let boxes = [
            [10.0, 10.0, 110.0, 110.0],
            [12.0, 12.0, 112.0, 112.0], // overlaps box 0, same class 0
            [11.0, 11.0, 111.0, 111.0], // overlaps box 0, different class 1
        ];
        let scores = [0.9, 0.8, 0.7];
        let classes = [0, 0, 1];
        let keep = nms_by_class_core(&boxes, &scores, &classes, 0.45);
        assert_eq!(keep, vec![0, 2]);
    }

    #[test]
    fn decode_yoloe_filters_ranks_and_computes_union_bounds() {
        let rows = [
            // [x1, y1, x2, y2, score, cls]
            40.0, 40.0, 200.0, 200.0, 0.6, 0.0, // valid class 0
            80.0, 80.0, 240.0, 240.0, 0.9, 2.0, // valid class 2 (higher score)
            10.0, 10.0, 15.0, 15.0, 0.95, 0.0, // too small (< 12px)
            100.0, 100.0, 300.0, 300.0, 0.1, 0.0, // below threshold
            f64::NAN, 10.0, 200.0, 200.0, 0.99, 0.0, // non-finite
        ];
        let allowed = HashSet::from([0, 2]);
        let (cands, pbounds, ubounds) = decode_yoloe_rows_f64(
            &rows, 5, 6, &allowed, 1.0, 0, 0, 480, 640, 0.25, 12, 10, 160, 160,
        );
        assert_eq!(cands.len(), 2);
        assert_eq!(cands[0].1, 1); // row 1 ranked first
        assert_eq!(cands[1].1, 0); // row 0 ranked second
        assert_eq!(pbounds[0], Some((20, 20, 61, 61)));
        assert_eq!(pbounds[1], Some((10, 10, 51, 51)));
        assert_eq!(ubounds, (10, 10, 61, 61));
    }

    #[test]
    fn decode_dfl_head_decodes_box_and_respects_saturated_tiebreak() {
        // 2x2 grid, 4 classes, stride 8
        let mut cls = vec![-10.0_f32; 2 * 2 * 4];
        // Cell (0, 1): classes 1 and 3 both saturate sigmoid to 1.0 -> class 1 wins.
        cls[1 * 4 + 1] = 30.0;
        cls[1 * 4 + 3] = 40.0;
        // Uniform bbox logits -> DFL expectation is 7.5 on all 4 sides.
        let bbox = vec![0.0_f32; 2 * 2 * 64];
        let mut out_b = Vec::new();
        let mut out_s = Vec::new();
        let mut out_c = Vec::new();
        let mut out_m = Vec::new();
        decode_dfl_head_f32(
            &cls, &bbox, None, None, 2, 2, 4, 0, 8, 1.0, 0, 0, 640, 640, 0.25, &mut out_b,
            &mut out_s, &mut out_c, &mut out_m,
        );
        assert_eq!(out_s.len(), 1);
        assert_eq!(out_c, vec![1]);
        assert!((out_s[0] - 1.0).abs() < 1e-6);
        // cx = 1.5*8 = 12, cy = 0.5*8 = 4, dist = 7.5*8 = 60 -> clamped [0, 0, 72, 64]
        assert_eq!(out_b, vec![0.0, 0.0, 72.0, 64.0]);
    }

    #[test]
    fn decode_proto_masks_matches_hwc_and_chw() {
        let (ph, pw, ch) = (8, 8, 4);
        let mut hwc = vec![0.0_f32; ph * pw * ch];
        let mut chw = vec![0.0_f32; ch * ph * pw];
        for y in 0..ph {
            for x in 0..pw {
                for c in 0..ch {
                    let v = ((y * 3 + x * 5 + c) as f32) * 0.1 - 1.0;
                    hwc[(y * pw + x) * ch + c] = v;
                    chw[c * ph * pw + y * pw + x] = v;
                }
            }
        }
        let coeffs = [0.5_f32, -0.3, 0.8, 0.1];
        let boxes = [4.0, 4.0, 20.0, 20.0];
        let r_hwc = decode_proto_masks_core(&hwc, ph, pw, ch, false, &coeffs, &boxes, 1, 1.0, 0, 0);
        let r_chw = decode_proto_masks_core(&chw, ph, pw, ch, true, &coeffs, &boxes, 1, 1.0, 0, 0);
        assert_eq!(r_hwc, r_chw);
        assert!(r_hwc[0].is_some());
    }
}
