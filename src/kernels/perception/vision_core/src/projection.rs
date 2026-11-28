//! 2D-to-3D mask projection and robust person-depth sampling kernels.

#[cfg(feature = "extension-module")]
use pyo3::exceptions::{PyIndexError, PyOverflowError, PyValueError};
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;
#[cfg(feature = "extension-module")]
use pyo3::types::{PyByteArray, PyBytes};

#[cfg(feature = "extension-module")]
use crate::py_array::{ensure_array, make_f64_array2, numpy, read_f64_vec, slice_2d};

#[cfg(feature = "extension-module")]
const POINTCLOUD_MAX_POINTS: i64 = 512;
#[cfg(feature = "extension-module")]
const POINTCLOUD_VOXEL_SIZE: f64 = 0.02;
#[cfg(feature = "extension-module")]
const POINTCLOUD_MIN_POINTS: usize = 10;

const PERSON_DEPTH_BIN_M: f64 = 0.12;
const PERSON_DEPTH_MIN_PIXELS: usize = 12;
const PERSON_DEPTH_MIN_FRACTION: f64 = 0.04;
const PERSON_DEPTH_ANCHOR_X: f64 = 0.50;
#[cfg(feature = "extension-module")]
const PERSON_DEPTH_ANCHOR_Y: f64 = 0.35;
const PERSON_DEPTH_PATCH_HALF_WIDTH: f64 = 0.12;
#[cfg(feature = "extension-module")]
const PERSON_DEPTH_PATCH_HALF_HEIGHT: f64 = 0.12;
#[cfg(feature = "extension-module")]
const PERSON_DEPTH_SHOULDER_ANCHOR_Y: f64 = 0.15;
#[cfg(feature = "extension-module")]
const PERSON_DEPTH_SHOULDER_HALF_HEIGHT: f64 = 0.07;
#[cfg(feature = "extension-module")]
const PERSON_DEPTH_SHOULDER_MIN_FRACTION: f64 = 0.15;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HistogramError {
    NonFiniteSpan,
    TooManyBins,
}

/// Exact median matching `numpy.median` on finite slices.
pub fn median(vals: &mut [f64]) -> f64 {
    vals.sort_unstable_by(f64::total_cmp);
    let n = vals.len();
    if n % 2 == 1 {
        vals[n / 2]
    } else {
        0.5 * (vals[n / 2 - 1] + vals[n / 2])
    }
}

/// Compute box-relative anchor coordinates and clamped integer patch bounds.
#[allow(clippy::too_many_arguments)]
pub fn anchor_patch_bounds(
    x1: usize,
    y1: usize,
    box_w: usize,
    box_h: usize,
    h: usize,
    w: usize,
    anchor_y: f64,
    half_height: f64,
) -> Option<((f64, f64), usize, usize, usize, usize)> {
    let anchor_u = (x1 as f64) + PERSON_DEPTH_ANCHOR_X * (box_w as f64);
    let anchor_v = (y1 as f64) + anchor_y * (box_h as f64);
    let half_w = (((box_w as f64) * PERSON_DEPTH_PATCH_HALF_WIDTH).round_ties_even() as isize).max(2);
    let half_h = (((box_h as f64) * half_height).round_ties_even() as isize).max(2);
    let centre_u = anchor_u.round_ties_even() as isize;
    let centre_v = anchor_v.round_ties_even() as isize;
    let px1 = (centre_u - half_w).max(0) as usize;
    let px2 = ((centre_u + half_w + 1).max(0) as usize).min(w);
    let py1 = (centre_v - half_h).max(0) as usize;
    let py2 = ((centre_v + half_h + 1).max(0) as usize).min(h);
    if px2 <= px1 || py2 <= py1 {
        return None;
    }
    Some(((anchor_u, anchor_v), px1, px2, py1, py2))
}

/// Find supported depth layers via 3-bin convolved histogram, nearest first.
pub fn histogram_layers(
    depths: &[f64],
    min_depth: f64,
    max_depth: f64,
    first_only: bool,
) -> Result<Vec<(f64, f64)>, HistogramError> {
    if depths.len() < PERSON_DEPTH_MIN_PIXELS {
        return Ok(Vec::new());
    }
    let span = max_depth - min_depth;
    if !span.is_finite() {
        return Err(HistogramError::NonFiniteSpan);
    }
    let bins_f = (span / PERSON_DEPTH_BIN_M).ceil().max(1.0);
    if bins_f > 50_000_000.0 {
        return Err(HistogramError::TooManyBins);
    }
    let bin_count = bins_f as usize;
    let step = span / (bin_count as f64);
    let mut edges = Vec::with_capacity(bin_count + 1);
    for k in 0..bin_count {
        edges.push(min_depth + (k as f64) * step);
    }
    edges.push(max_depth);

    let mut counts = vec![0i64; bin_count];
    for &d in depths {
        let mut idx = if span > 0.0 {
            (((d - min_depth) / span) * (bin_count as f64)).floor() as isize
        } else {
            0
        };
        idx = idx.clamp(0, (bin_count - 1) as isize);
        let mut b = idx as usize;
        while b > 0 && d < edges[b] {
            b -= 1;
        }
        while b + 1 < bin_count && d >= edges[b + 1] {
            b += 1;
        }
        counts[b] += 1;
    }

    let required = (PERSON_DEPTH_MIN_PIXELS as i64)
        .max(((depths.len() as f64) * PERSON_DEPTH_MIN_FRACTION).ceil() as i64);

    // Exact np.convolve(counts, [1, 1, 1], mode="same").
    let mut full = vec![0i64; bin_count + 2];
    for (i, &c) in counts.iter().enumerate() {
        full[i] += c;
        full[i + 1] += c;
        full[i + 2] += c;
    }
    let out_len = bin_count.max(3);
    let start = (full.len() - out_len) / 2;
    let support = &full[start..start + out_len];

    let mut bounds = Vec::new();
    let mut previous: Option<usize> = None;
    for (seed, &sup) in support.iter().enumerate() {
        if sup < required {
            continue;
        }
        if previous.is_some_and(|prev| seed <= prev + 2) {
            continue;
        }
        previous = Some(seed);
        let lo = edges[seed.saturating_sub(1).min(edges.len() - 1)];
        let hi = edges[(seed + 2).min(edges.len() - 1)];
        let cnt = depths.iter().filter(|&&d| d >= lo && d <= hi).count() as i64;
        if cnt < required {
            continue;
        }
        bounds.push((lo, hi));
        if first_only {
            break;
        }
    }
    Ok(bounds)
}

/// Quantize world points into integer voxels and keep the first point per lexicographically sorted voxel.
pub fn voxel_downsample_first(
    world_pts: &[[f64; 3]],
    m_rows: usize,
    vox_size: f64,
) -> Vec<[f64; 3]> {
    let mut keys: Vec<(i32, i32, i32, u32)> = Vec::with_capacity(world_pts.len());
    for (i, p) in world_pts.iter().enumerate() {
        let q0 = (p[0] / vox_size).floor() as i32;
        let q1 = if m_rows > 1 {
            (p[1] / vox_size).floor() as i32
        } else {
            0
        };
        let q2 = if m_rows > 2 {
            (p[2] / vox_size).floor() as i32
        } else {
            0
        };
        keys.push((q0, q1, q2, i as u32));
    }
    keys.sort_unstable();
    keys.dedup_by(|a, b| a.0 == b.0 && a.1 == b.1 && a.2 == b.2);
    keys.into_iter().map(|k| world_pts[k.3 as usize]).collect()
}

#[cfg(feature = "extension-module")]
fn random_choice_indices(py: Python<'_>, n: usize, k: usize) -> PyResult<Vec<usize>> {
    let np = numpy(py)?;
    let rng_mod = np.getattr("random")?;
    let kwargs = pyo3::types::PyDict::new(py);
    kwargs.set_item("replace", false)?;
    let idx_arr = rng_mod.call_method("choice", (n, k), Some(&kwargs))?;
    let idx_vals = read_f64_vec(&idx_arr)?;
    Ok(idx_vals.into_iter().map(|v| v as usize).collect())
}

#[cfg(feature = "extension-module")]
fn maybe_undistort(
    py: Python<'_>,
    us: &[f64],
    vs: &[f64],
    k_opt: Option<&Bound<'_, PyAny>>,
    d_opt: Option<&Bound<'_, PyAny>>,
) -> PyResult<Option<(Vec<f64>, Vec<f64>)>> {
    let (Some(k_arr), Some(d_arr)) = (k_opt, d_opt) else {
        return Ok(None);
    };
    if k_arr.is_none() || d_arr.is_none() {
        return Ok(None);
    }
    let np = numpy(py)?;
    let all_zero: bool = np.call_method1("allclose", (d_arr, 0.0))?.extract()?;
    if all_zero {
        return Ok(None);
    }
    let Ok(cv2) = py.import("cv2") else {
        return Ok(None);
    };
    let n = us.len();
    let mut interleaved = Vec::with_capacity(n * 16);
    for i in 0..n {
        interleaved.extend_from_slice(&us[i].to_le_bytes());
        interleaved.extend_from_slice(&vs[i].to_le_bytes());
    }
    let ba = PyByteArray::new(py, &interleaved);
    let pts = np
        .call_method1("frombuffer", (ba, "float64"))?
        .call_method1("reshape", ((n as isize, 1isize, 2isize),))?;
    let kwargs = pyo3::types::PyDict::new(py);
    kwargs.set_item("P", k_arr)?;
    let undist = cv2
        .call_method("undistortPoints", (pts, k_arr, d_arr), Some(&kwargs))?
        .call_method1("reshape", ((-1isize, 2isize),))?;
    let flat = read_f64_vec(&undist)?;
    let mut out_u = Vec::with_capacity(n);
    let mut out_v = Vec::with_capacity(n);
    for pair in flat.chunks_exact(2) {
        out_u.push(pair[0]);
        out_v.push(pair[1]);
    }
    Ok(Some((out_u, out_v)))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (mask, depth_image, intrinsics, tf_camera_to_world, depth_scale = 0.001, min_depth = 0.3, max_depth = 6.0, max_points = None, voxel_size = None, K = None, D = None))]
#[allow(non_snake_case, clippy::too_many_arguments)]
pub fn mask_to_pointcloud(
    py: Python<'_>,
    mask: &Bound<'_, PyAny>,
    depth_image: &Bound<'_, PyAny>,
    intrinsics: &Bound<'_, PyAny>,
    tf_camera_to_world: &Bound<'_, PyAny>,
    depth_scale: f64,
    min_depth: f64,
    max_depth: f64,
    max_points: Option<i64>,
    voxel_size: Option<f64>,
    K: Option<&Bound<'_, PyAny>>,
    D: Option<&Bound<'_, PyAny>>,
) -> PyResult<Py<PyAny>> {
    if mask.is_none() || depth_image.is_none() {
        return Ok(py.None());
    }

    let mask_shape: Vec<usize> = mask.getattr("shape")?.extract()?;
    let depth_shape: Vec<usize> = depth_image.getattr("shape")?.extract()?;
    if depth_shape.len() < 2 || mask_shape.as_slice() != &depth_shape[..2] {
        return Ok(py.None());
    }

    let fx: f64 = intrinsics.getattr("fx")?.extract()?;
    let fy: f64 = intrinsics.getattr("fy")?.extract()?;
    let cx: f64 = intrinsics.getattr("cx")?.extract()?;
    let cy: f64 = intrinsics.getattr("cy")?.extract()?;
    if !fx.is_finite() || !fy.is_finite() || fx <= 0.0 || fy <= 0.0 {
        return Err(PyValueError::new_err(
            "camera focal lengths must be finite and positive",
        ));
    }

    let max_pts = max_points.unwrap_or(POINTCLOUD_MAX_POINTS);
    let vox_size = voxel_size.unwrap_or(POINTCLOUD_VOXEL_SIZE);

    let (h, w) = (mask_shape[0], mask_shape[1]);
    let total_px = h * w;
    if total_px < POINTCLOUD_MIN_POINTS {
        return Ok(py.None());
    }

    let mask_dtype: String = mask.getattr("dtype")?.getattr("str")?.extract()?;
    let mask_b_obj = if mask_dtype == "|b1" {
        mask.call_method0("tobytes")?
    } else {
        mask.call_method1("astype", ("bool",))?
            .call_method0("tobytes")?
    };
    let mask_pb: Bound<'_, PyBytes> = mask_b_obj.extract()?;
    let mask_bytes = mask_pb.as_bytes();
    if mask_bytes.len() < total_px {
        return Ok(py.None());
    }

    let masked_total = mask_bytes[..total_px].iter().filter(|&&b| b != 0).count();
    if masked_total < POINTCLOUD_MIN_POINTS {
        return Ok(py.None());
    }

    let depth_dtype: String = depth_image.getattr("dtype")?.getattr("str")?.extract()?;
    let mut us = Vec::with_capacity(masked_total);
    let mut vs = Vec::with_capacity(masked_total);
    let mut depths = Vec::with_capacity(masked_total);

    if depth_dtype == "<u2" && depth_shape.len() == 2 {
        let db_obj = depth_image.call_method0("tobytes")?;
        let db_pb: Bound<'_, PyBytes> = db_obj.extract()?;
        let db = db_pb.as_bytes();
        for (idx, &m) in mask_bytes[..total_px].iter().enumerate() {
            if m != 0 {
                let raw_u16 = u16::from_le_bytes([db[idx * 2], db[idx * 2 + 1]]);
                let d = (raw_u16 as f64) * depth_scale;
                if d.is_finite() && d > min_depth && d < max_depth {
                    us.push((idx % w) as f64);
                    vs.push((idx / w) as f64);
                    depths.push(d);
                }
            }
        }
    } else if depth_dtype == "<f4" && depth_shape.len() == 2 {
        let db_obj = depth_image.call_method0("tobytes")?;
        let db_pb: Bound<'_, PyBytes> = db_obj.extract()?;
        let db = db_pb.as_bytes();
        for (idx, &m) in mask_bytes[..total_px].iter().enumerate() {
            if m != 0 {
                let o = idx * 4;
                let raw_f32 = f32::from_le_bytes([db[o], db[o + 1], db[o + 2], db[o + 3]]);
                let d = (raw_f32 as f64) * depth_scale;
                if d.is_finite() && d > min_depth && d < max_depth {
                    us.push((idx % w) as f64);
                    vs.push((idx / w) as f64);
                    depths.push(d);
                }
            }
        }
    } else {
        let depth_vals = read_f64_vec(depth_image)?;
        for (idx, &m) in mask_bytes[..total_px].iter().enumerate() {
            if m != 0 {
                let d = depth_vals[idx] * depth_scale;
                if d.is_finite() && d > min_depth && d < max_depth {
                    us.push((idx % w) as f64);
                    vs.push((idx / w) as f64);
                    depths.push(d);
                }
            }
        }
    }

    if depths.len() < POINTCLOUD_MIN_POINTS {
        return Ok(py.None());
    }

    if max_pts < 0 && (depths.len() as i64) > max_pts.saturating_mul(4) {
        return Err(PyValueError::new_err("negative dimensions are not allowed"));
    }
    if (max_pts as isize) < (POINTCLOUD_MIN_POINTS as isize) {
        return Ok(py.None());
    }
    let max_pts_usize = max_pts as usize;

    // Pre-cap dense masks via numpy RNG to preserve exact seeded parity with Python.
    if depths.len() > max_pts_usize.saturating_mul(4) {
        let cap = max_pts_usize * 4;
        let indices = random_choice_indices(py, depths.len(), cap)?;
        let mut sub_u = Vec::with_capacity(cap);
        let mut sub_v = Vec::with_capacity(cap);
        let mut sub_d = Vec::with_capacity(cap);
        for k in indices {
            sub_u.push(us[k]);
            sub_v.push(vs[k]);
            sub_d.push(depths[k]);
        }
        us = sub_u;
        vs = sub_v;
        depths = sub_d;
    }

    if let Some((und_u, und_v)) = maybe_undistort(py, &us, &vs, K, D)? {
        us = und_u;
        vs = und_v;
    }

    let tf_shape: Vec<usize> = tf_camera_to_world.getattr("shape")?.extract()?;
    if tf_shape.len() != 2 || tf_shape[1] < 4 {
        return Err(PyIndexError::new_err(
            "tf_camera_to_world must have >= 4 columns",
        ));
    }
    let m_rows = tf_shape[0].min(3);
    let tf_cols = tf_shape[1];
    let tf_vals = read_f64_vec(tf_camera_to_world)?;

    if m_rows == 0 {
        let n_pts = depths.len();
        if vox_size <= 0.0 || n_pts <= max_pts_usize {
            if n_pts < POINTCLOUD_MIN_POINTS {
                return Ok(py.None());
            }
            return make_f64_array2(py, n_pts, 0, &[]);
        }
        return Ok(py.None());
    }

    let mut world_pts: Vec<[f64; 3]> = Vec::with_capacity(depths.len());
    if m_rows == 3 {
        let (r00, r01, r02, tx) = (tf_vals[0], tf_vals[1], tf_vals[2], tf_vals[3]);
        let b1 = tf_cols;
        let (r10, r11, r12, ty) = (tf_vals[b1], tf_vals[b1 + 1], tf_vals[b1 + 2], tf_vals[b1 + 3]);
        let b2 = tf_cols * 2;
        let (r20, r21, r22, tz) = (tf_vals[b2], tf_vals[b2 + 1], tf_vals[b2 + 2], tf_vals[b2 + 3]);

        for i in 0..depths.len() {
            let d = depths[i];
            let xc = (us[i] - cx) * d / fx;
            let yc = (vs[i] - cy) * d / fy;
            let wx = (r00 * xc + r01 * yc + r02 * d) + tx;
            let wy = (r10 * xc + r11 * yc + r12 * d) + ty;
            let wz = (r20 * xc + r21 * yc + r22 * d) + tz;
            if wx.is_finite() && wy.is_finite() && wz.is_finite() {
                world_pts.push([wx, wy, wz]);
            }
        }
    } else {
        for i in 0..depths.len() {
            let d = depths[i];
            let xc = (us[i] - cx) * d / fx;
            let yc = (vs[i] - cy) * d / fy;
            let mut p = [0.0f64; 3];
            let mut ok = true;
            for r in 0..m_rows {
                let off = r * tf_cols;
                let w_coord = (tf_vals[off] * xc + tf_vals[off + 1] * yc + tf_vals[off + 2] * d)
                    + tf_vals[off + 3];
                if !w_coord.is_finite() {
                    ok = false;
                    break;
                }
                p[r] = w_coord;
            }
            if ok {
                world_pts.push(p);
            }
        }
    }

    if world_pts.len() < POINTCLOUD_MIN_POINTS {
        return Ok(py.None());
    }

    let final_pts: Vec<[f64; 3]> = if vox_size <= 0.0 || world_pts.len() <= max_pts_usize {
        if world_pts.len() > max_pts_usize {
            let indices = random_choice_indices(py, world_pts.len(), max_pts_usize)?;
            indices.into_iter().map(|k| world_pts[k]).collect()
        } else {
            world_pts
        }
    } else if !vox_size.is_finite() {
        voxel_downsample_first(&world_pts, m_rows, vox_size)
    } else {
        let mut ds = voxel_downsample_first(&world_pts, m_rows, vox_size);
        if ds.len() > max_pts_usize {
            let indices = random_choice_indices(py, ds.len(), max_pts_usize)?;
            ds = indices.into_iter().map(|k| ds[k]).collect();
        }
        ds
    };

    if final_pts.len() < POINTCLOUD_MIN_POINTS {
        return Ok(py.None());
    }

    let mut flat = Vec::with_capacity(final_pts.len() * m_rows);
    for p in &final_pts {
        for &coord in p.iter().take(m_rows) {
            flat.push(coord);
        }
    }
    make_f64_array2(py, final_pts.len(), m_rows, &flat)
}

#[cfg(feature = "extension-module")]
fn map_hist_err(err: HistogramError) -> PyErr {
    match err {
        HistogramError::NonFiniteSpan => {
            PyOverflowError::new_err("cannot convert float infinity to integer")
        }
        HistogramError::TooManyBins => PyValueError::new_err("Too many bins for data range"),
    }
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (depth_image, bbox, *, mask = None, depth_scale = 0.001, min_depth = 0.3, max_depth = 6.0))]
pub fn person_depth_sample(
    py: Python<'_>,
    depth_image: &Bound<'_, PyAny>,
    bbox: &Bound<'_, PyAny>,
    mask: Option<&Bound<'_, PyAny>>,
    depth_scale: f64,
    min_depth: f64,
    max_depth: f64,
) -> PyResult<Option<(f64, f64, f64)>> {
    if depth_image.is_none() {
        return Ok(None);
    }
    let depth_arr = ensure_array(py, depth_image)?;
    let ndim: usize = depth_arr.getattr("ndim")?.extract()?;
    if ndim != 2 {
        return Ok(None);
    }
    let (h, w): (usize, usize) = depth_arr.getattr("shape")?.extract()?;

    let bbox_arr = ensure_array(py, bbox)?;
    let box_vals = read_f64_vec(&bbox_arr)?;
    if box_vals.len() < 4 || !box_vals[..4].iter().all(|v| v.is_finite()) {
        return Ok(None);
    }

    let x1 = box_vals[0].floor().clamp(0.0, w as f64) as usize;
    let y1 = box_vals[1].floor().clamp(0.0, h as f64) as usize;
    let x2 = box_vals[2].ceil().clamp(0.0, w as f64) as usize;
    let y2 = box_vals[3].ceil().clamp(0.0, h as f64) as usize;
    if x2 <= x1 || y2 <= y1 {
        return Ok(None);
    }

    if let Some(mask_obj) = mask.filter(|m| !m.is_none()) {
        let mask_arr = ensure_array(py, mask_obj)?;
        let m_ndim: usize = mask_arr.getattr("ndim")?.extract()?;
        if m_ndim != 2 {
            return Ok(None);
        }
        let (mh, mw): (usize, usize) = mask_arr.getattr("shape")?.extract()?;
        if mh != h || mw != w {
            return Ok(None);
        }
        let mask_roi = slice_2d(py, &mask_arr, y1, y2, x1, x2)?;
        let mask_dtype: String = mask_roi.getattr("dtype")?.getattr("str")?.extract()?;
        let mask_b_obj = if mask_dtype == "|b1" {
            mask_roi.call_method0("tobytes")?
        } else {
            mask_roi
                .call_method1("astype", ("bool",))?
                .call_method0("tobytes")?
        };
        let mask_pb: Bound<'_, PyBytes> = mask_b_obj.extract()?;
        let mask_bytes = mask_pb.as_bytes();
        let total_true = mask_bytes.iter().filter(|&&b| b != 0).count();
        if total_true < PERSON_DEPTH_MIN_PIXELS {
            return Ok(None);
        }

        let depth_roi = slice_2d(py, &depth_arr, y1, y2, x1, x2)?;
        let roi_depths = read_f64_vec(&depth_roi)?;
        let roi_w = x2 - x1;

        let mut us = Vec::with_capacity(total_true);
        let mut vs = Vec::with_capacity(total_true);
        let mut depths = Vec::with_capacity(total_true);
        for (idx, &m_val) in mask_bytes.iter().enumerate() {
            if m_val != 0 {
                let d = roi_depths[idx] * depth_scale;
                if d.is_finite() && d >= min_depth && d <= max_depth {
                    let lr = idx / roi_w;
                    let lc = idx % roi_w;
                    us.push((x1 + lc) as f64);
                    vs.push((y1 + lr) as f64);
                    depths.push(d);
                }
            }
        }
        let bounds = histogram_layers(&depths, min_depth, max_depth, true).map_err(map_hist_err)?;
        let Some(&(lo, hi)) = bounds.first() else {
            return Ok(None);
        };
        let mut sel_u = Vec::new();
        let mut sel_v = Vec::new();
        let mut sel_d = Vec::new();
        for i in 0..depths.len() {
            let d = depths[i];
            if d >= lo && d <= hi {
                sel_u.push(us[i]);
                sel_v.push(vs[i]);
                sel_d.push(d);
            }
        }
        return Ok(Some((
            median(&mut sel_u),
            median(&mut sel_v),
            median(&mut sel_d),
        )));
    }

    let box_w = x2 - x1;
    let box_h = y2 - y1;
    let Some((torso_anchor, tx1, tx2, ty1, ty2)) = anchor_patch_bounds(
        x1,
        y1,
        box_w,
        box_h,
        h,
        w,
        PERSON_DEPTH_ANCHOR_Y,
        PERSON_DEPTH_PATCH_HALF_HEIGHT,
    ) else {
        return Ok(None);
    };
    let torso_pixels = (ty2 - ty1) * (tx2 - tx1);
    if torso_pixels < PERSON_DEPTH_MIN_PIXELS {
        return Ok(None);
    }

    let shoulder = anchor_patch_bounds(
        x1,
        y1,
        box_w,
        box_h,
        h,
        w,
        PERSON_DEPTH_SHOULDER_ANCHOR_Y,
        PERSON_DEPTH_SHOULDER_HALF_HEIGHT,
    );

    let (rx1, rx2, ry1, ry2) = if let Some((_, sx1, sx2, sy1, sy2)) = shoulder {
        (tx1.min(sx1), tx2.max(sx2), ty1.min(sy1), ty2.max(sy2))
    } else {
        (tx1, tx2, ty1, ty2)
    };
    let roi = slice_2d(py, &depth_arr, ry1, ry2, rx1, rx2)?;
    let roi_vals = read_f64_vec(&roi)?;
    let roi_w = rx2 - rx1;

    let extract_valid = |px1: usize, px2: usize, py1: usize, py2: usize| -> Vec<f64> {
        let mut valid = Vec::with_capacity((py2 - py1) * (px2 - px1));
        for r in py1..py2 {
            let row_off = (r - ry1) * roi_w;
            for c in px1..px2 {
                let d = roi_vals[row_off + (c - rx1)] * depth_scale;
                if d.is_finite() && d >= min_depth && d <= max_depth {
                    valid.push(d);
                }
            }
        }
        valid
    };

    let shoulder_depths: Option<Vec<f64>> = shoulder.and_then(|(_, sx1, sx2, sy1, sy2)| {
        if (sy2 - sy1) * (sx2 - sx1) < PERSON_DEPTH_MIN_PIXELS {
            return None;
        }
        let sd = extract_valid(sx1, sx2, sy1, sy2);
        if sd.len() < PERSON_DEPTH_MIN_PIXELS {
            None
        } else {
            Some(sd)
        }
    });

    let torso_valid = extract_valid(tx1, tx2, ty1, ty2);
    let torso_bounds =
        histogram_layers(&torso_valid, min_depth, max_depth, false).map_err(map_hist_err)?;
    if torso_bounds.is_empty() {
        return Ok(None);
    }

    let Some(ref s_depths) = shoulder_depths else {
        let (lo, hi) = torso_bounds[0];
        let mut layer: Vec<f64> = torso_valid
            .iter()
            .copied()
            .filter(|&d| d >= lo && d <= hi)
            .collect();
        return Ok(Some((torso_anchor.0, torso_anchor.1, median(&mut layer))));
    };

    let shoulder_required = (PERSON_DEPTH_MIN_PIXELS / 2)
        .max(((s_depths.len() as f64) * PERSON_DEPTH_SHOULDER_MIN_FRACTION).ceil() as usize);

    for &(t_lo, t_hi) in &torso_bounds {
        let mut layer: Vec<f64> = torso_valid
            .iter()
            .copied()
            .filter(|&d| d >= t_lo && d <= t_hi)
            .collect();
        let mut l_min = f64::INFINITY;
        let mut l_max = f64::NEG_INFINITY;
        for &v in &layer {
            if v < l_min {
                l_min = v;
            }
            if v > l_max {
                l_max = v;
            }
        }
        let band_lo = l_min - PERSON_DEPTH_BIN_M;
        let band_hi = l_max + PERSON_DEPTH_BIN_M;
        let support_cnt = s_depths
            .iter()
            .filter(|&&d| d >= band_lo && d <= band_hi)
            .count();
        if support_cnt >= shoulder_required {
            return Ok(Some((torso_anchor.0, torso_anchor.1, median(&mut layer))));
        }
    }

    let Some((shoulder_anchor, _, _, _, _)) = shoulder else {
        return Ok(None);
    };
    let shoulder_bounds =
        histogram_layers(s_depths, min_depth, max_depth, true).map_err(map_hist_err)?;
    let Some(&(s_lo, s_hi)) = shoulder_bounds.first() else {
        return Ok(None);
    };
    let mut s_layer: Vec<f64> = s_depths
        .iter()
        .copied()
        .filter(|&d| d >= s_lo && d <= s_hi)
        .collect();
    Ok(Some((
        shoulder_anchor.0,
        shoulder_anchor.1,
        median(&mut s_layer),
    )))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn median_handles_odd_and_even_slices() {
        let mut odd = [5.0, 1.0, 3.0];
        assert!((median(&mut odd) - 3.0).abs() < 1e-12);

        let mut even = [4.0, 1.0, 2.0, 3.0];
        assert!((median(&mut even) - 2.5).abs() < 1e-12);
    }

    #[test]
    fn anchor_patch_bounds_clamps_to_image() {
        let ((au, av), px1, px2, py1, py2) =
            anchor_patch_bounds(100, 50, 100, 200, 480, 640, 0.35, 0.12).unwrap();
        assert!((au - 150.0).abs() < 1e-12);
        assert!((av - 120.0).abs() < 1e-12);
        assert_eq!((px1, px2, py1, py2), (138, 163, 96, 145));
    }

    #[test]
    fn histogram_layers_separates_foreground_from_background() {
        let mut depths = Vec::new();
        // Isolated near noise below minimum support threshold.
        depths.extend_from_slice(&[0.5, 0.51, 0.52]);
        // Foreground person at 1.80m (20 pixels, single bin).
        depths.extend(std::iter::repeat_n(1.80, 20));
        // Background wall at 4.20m (60 pixels, single bin).
        depths.extend(std::iter::repeat_n(4.20, 60));

        let layers = histogram_layers(&depths, 0.3, 6.0, false).unwrap();
        assert_eq!(layers.len(), 2);
        assert!(layers[0].0 <= 1.80 && layers[0].1 >= 1.80);
        assert!(layers[1].0 <= 4.20 && layers[1].1 >= 4.20);
    }

    #[test]
    fn histogram_layers_rejects_non_finite_range() {
        let depths = vec![1.0; 20];
        assert_eq!(
            histogram_layers(&depths, 0.3, f64::INFINITY, true),
            Err(HistogramError::NonFiniteSpan)
        );
    }

    #[test]
    fn voxel_downsample_preserves_first_seen_in_each_voxel() {
        let pts = [
            [0.01, 0.01, 0.01],
            [0.015, 0.015, 0.015], // same 0.02m voxel as pt[0]
            [1.01, 2.01, 3.01],
        ];
        let ds = voxel_downsample_first(&pts, 3, 0.02);
        assert_eq!(ds.len(), 2);
        assert_eq!(ds[0], pts[0]);
        assert_eq!(ds[1], pts[2]);
    }
}
