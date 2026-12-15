//! 2D-to-3D mask projection and robust person-depth sampling kernels.

#[cfg(feature = "extension-module")]
use pyo3::buffer::{ElementType, PyUntypedBuffer, ReadOnlyCell};
#[cfg(feature = "extension-module")]
use pyo3::exceptions::{PyIndexError, PyOverflowError, PyValueError};
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;
#[cfg(feature = "extension-module")]
use pyo3::types::PyByteArray;

#[cfg(feature = "extension-module")]
use crate::py_array::{
    ensure_array, make_f64_array1, make_f64_array2, mask_u8_buffer, numpy, read_f32_vec,
    read_f64_vec, read_i64_vec, slice_2d,
};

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

/// Median of the valid ROI samples, with NumPy float32 scaling and inclusive bounds.
pub fn roi_stats(raw: Vec<f32>, scale: f32, low: f32, high: f32) -> Option<(f32, usize)> {
    let mut values = raw;
    values.retain_mut(|v| {
        *v *= scale;
        v.is_finite() && *v > 0.0 && *v >= low && *v <= high
    });
    let n = values.len();
    if n == 0 {
        return None;
    }
    let (lower, mid, _) = values.select_nth_unstable_by(n / 2, f32::total_cmp);
    let median = if n % 2 == 0 {
        (*mid + lower.iter().copied().fold(f32::NEG_INFINITY, f32::max)) * 0.5
    } else {
        *mid
    };
    Some((median, n))
}

/// Exact inclusive u16 bounds matching `v_f32 = (v as f32) * scale; v_f32 > 0 && low <= v_f32 <= high`.
#[inline]
fn u16_valid_bounds(scale: f32, low: f32, high: f32) -> Option<(u16, u16)> {
    let mut u_lo = (low / scale).floor().clamp(1.0, 65535.0) as u32;
    while u_lo > 1 && ((u_lo - 1) as f32) * scale >= low && ((u_lo - 1) as f32) * scale > 0.0 {
        u_lo -= 1;
    }
    while u_lo <= 65535 && !((u_lo as f32) * scale >= low && (u_lo as f32) * scale > 0.0) {
        u_lo += 1;
    }
    let mut u_hi = (high / scale).ceil().clamp(0.0, 65535.0) as u32;
    while u_hi < 65535 && ((u_hi + 1) as f32) * scale <= high {
        u_hi += 1;
    }
    while u_hi > 0 && !((u_hi as f32) * scale <= high) {
        u_hi -= 1;
    }
    if u_lo > u_hi || u_lo > 65535 {
        None
    } else {
        Some((u_lo as u16, u_hi as u16))
    }
}

/// Shared 2-level 256-bin radix histogram median over any u16 source.
#[inline]
fn roi_stats_u16_with<V: Fn(&mut dyn FnMut(u16))>(
    visit: V,
    scale: f32,
    low: f32,
    high: f32,
) -> Option<(f32, usize)> {
    if !(scale.is_finite() && scale > 0.0 && low.is_finite() && high.is_finite() && low <= high) {
        let mut vals = Vec::new();
        visit(&mut |v| vals.push(v as f32));
        return roi_stats(vals, scale, low, high);
    }

    let (lo_u16, hi_u16) = u16_valid_bounds(scale, low, high)?;
    let mut coarse = [0u32; 256];
    let mut n = 0usize;
    visit(&mut |v| {
        if v >= lo_u16 && v <= hi_u16 {
            coarse[(v >> 8) as usize] += 1;
            n += 1;
        }
    });
    if n == 0 {
        return None;
    }

    let rank_lo = (n - 1) / 2;
    let rank_hi = n / 2;
    let mut acc = 0usize;
    let mut b_lo = 0usize;
    let mut pref_lo = 0usize;
    let mut b_hi = 0usize;
    let mut pref_hi = 0usize;
    let mut found_lo = false;
    for (b, &cnt) in coarse.iter().enumerate() {
        let next = acc + cnt as usize;
        if !found_lo && rank_lo < next {
            b_lo = b;
            pref_lo = acc;
            found_lo = true;
        }
        if rank_hi < next {
            b_hi = b;
            pref_hi = acc;
            break;
        }
        acc = next;
    }

    let mut fine_lo = [0u32; 256];
    let mut fine_hi = [0u32; 256];
    let b_lo_u16 = b_lo as u16;
    let b_hi_u16 = b_hi as u16;
    if b_lo == b_hi {
        visit(&mut |v| {
            if v >= lo_u16 && v <= hi_u16 && (v >> 8) == b_lo_u16 {
                fine_lo[(v & 0xFF) as usize] += 1;
            }
        });
    } else {
        visit(&mut |v| {
            if v >= lo_u16 && v <= hi_u16 {
                let hi = v >> 8;
                if hi == b_lo_u16 {
                    fine_lo[(v & 0xFF) as usize] += 1;
                } else if hi == b_hi_u16 {
                    fine_hi[(v & 0xFF) as usize] += 1;
                }
            }
        });
    }

    let pick = |fine: &[u32; 256], target_offset: usize, bucket: usize| -> u16 {
        let mut s = 0usize;
        for (i, &c) in fine.iter().enumerate() {
            s += c as usize;
            if target_offset < s {
                return ((bucket as u16) << 8) | (i as u16);
            }
        }
        ((bucket as u16) << 8) | 255
    };

    let v_lo = pick(&fine_lo, rank_lo - pref_lo, b_lo);
    if rank_lo == rank_hi {
        return Some(((v_lo as f32) * scale, n));
    }
    let v_hi = if b_lo == b_hi {
        pick(&fine_lo, rank_hi - pref_hi, b_hi)
    } else {
        pick(&fine_hi, rank_hi - pref_hi, b_hi)
    };
    Some((((v_lo as f32) * scale + (v_hi as f32) * scale) * 0.5, n))
}

/// Exact bit-identical O(N) 2-level radix median for uint16 depth ROIs.
pub fn roi_stats_u16(raw: &[u16], scale: f32, low: f32, high: f32) -> Option<(f32, usize)> {
    roi_stats_u16_with(
        |cb| {
            for &v in raw {
                cb(v);
            }
        },
        scale,
        low,
        high,
    )
}

/// Exact u16 ROI median directly over a 2D slice of a contiguous `ReadOnlyCell<u16>` frame.
#[cfg(feature = "extension-module")]
#[allow(clippy::too_many_arguments)]
fn roi_stats_u16_window(
    frame: &[ReadOnlyCell<u16>],
    img_w: usize,
    y1: usize,
    y2: usize,
    x1: usize,
    x2: usize,
    scale: f32,
    low: f32,
    high: f32,
) -> Option<(f32, usize)> {
    roi_stats_u16_with(
        |cb| {
            for r in y1..y2 {
                for cell in &frame[r * img_w + x1..r * img_w + x2] {
                    cb(cell.get());
                }
            }
        },
        scale,
        low,
        high,
    )
}

/// Fused zero-copy bbox median depth + pinhole back-projection + world transform.
#[cfg(feature = "extension-module")]
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn bbox_depth_project(
    py: Python<'_>,
    depth_image: &Bound<'_, PyAny>,
    y1: usize,
    y2: usize,
    x1: usize,
    x2: usize,
    px: f64,
    py_coord: f64,
    bbox_w_px: f64,
    bbox_h_px: f64,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    tf_camera_to_world: &Bound<'_, PyAny>,
    depth_scale: f32,
    min_depth: f32,
    max_depth: f32,
    min_valid_pixels: usize,
) -> PyResult<Option<(Py<PyAny>, f64, f64, f64, f64)>> {
    if y2 <= y1 || x2 <= x1 {
        return Ok(None);
    }
    let total_pixels = (y2 - y1) * (x2 - x1);

    let mut stats: Option<(f32, usize)> = None;
    let mut computed = false;
    if let Ok(untyped) = PyUntypedBuffer::get(depth_image) {
        if untyped.dimensions() == 2
            && ElementType::from_format(untyped.format()) == (ElementType::UnsignedInteger { bytes: 2 })
        {
            let shape = untyped.shape();
            let (img_h, img_w) = (shape[0], shape[1]);
            if y2 <= img_h && x2 <= img_w {
                if let Ok(buf) = untyped.into_typed::<u16>() {
                    #[allow(deprecated)]
                    if let Some(slice) = buf.as_slice(py) {
                        stats = roi_stats_u16_window(
                            slice,
                            img_w,
                            y1,
                            y2,
                            x1,
                            x2,
                            depth_scale,
                            min_depth,
                            max_depth,
                        );
                        computed = true;
                    }
                }
            }
        }
    }
    if !computed {
        let roi = slice_2d(py, depth_image, y1, y2, x1, x2)?;
        stats = bbox_depth_stats(py, &roi, depth_scale, min_depth, max_depth)?;
    }

    let Some((d_med_f32, count)) = stats else {
        return Ok(None);
    };
    if count < min_valid_pixels {
        return Ok(None);
    }
    if !(fx.is_finite() && fy.is_finite() && fx > 0.0 && fy > 0.0) {
        return Err(PyValueError::new_err(
            "camera focal lengths must be finite and positive",
        ));
    }

    let d_median = d_med_f32 as f64;
    let confidence_3d = (count as f64) / (total_pixels as f64);
    let xc = (px - cx) * d_median / fx;
    let yc = (py_coord - cy) * d_median / fy;
    let zc = d_median;

    let tf_vals = read_f64_vec(tf_camera_to_world)?;
    let p_world = if tf_vals.len() >= 12 {
        [
            tf_vals[0] * xc + tf_vals[1] * yc + tf_vals[2] * zc + tf_vals[3],
            tf_vals[4] * xc + tf_vals[5] * yc + tf_vals[6] * zc + tf_vals[7],
            tf_vals[8] * xc + tf_vals[9] * yc + tf_vals[10] * zc + tf_vals[11],
        ]
    } else {
        return Err(PyIndexError::new_err(
            "tf_camera_to_world must have at least 3x4 elements",
        ));
    };

    let width_3d = bbox_w_px * d_median / fx;
    let height_3d = bbox_h_px * d_median / fy;
    let pos_arr = make_f64_array1(py, &p_world)?;
    Ok(Some((pos_arr, d_median, confidence_3d, width_3d, height_3d)))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
pub fn bbox_depth_stats(
    py: Python<'_>,
    roi: &Bound<'_, PyAny>,
    scale: f32,
    low: f32,
    high: f32,
) -> PyResult<Option<(f32, usize)>> {
    if let Ok(untyped) = PyUntypedBuffer::get(roi) {
        match ElementType::from_format(untyped.format()) {
            ElementType::UnsignedInteger { bytes: 2 } => {
                if let Ok(buf) = untyped.into_typed::<u16>() {
                    let vals = buf.to_vec(py)?;
                    return Ok(roi_stats_u16(&vals, scale, low, high));
                }
            }
            ElementType::Float { bytes: 4 } => {
                if let Ok(buf) = untyped.into_typed::<f32>() {
                    return Ok(roi_stats(buf.to_vec(py)?, scale, low, high));
                }
            }
            _ => {}
        }
    }
    Ok(roi_stats(read_f32_vec(roi)?, scale, low, high))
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
        let mut peak = seed;
        while peak + 1 < bin_count
            && (support[peak + 1] > support[peak]
                || (support[peak + 1] == support[peak] && counts[peak + 1] > counts[peak]))
        {
            peak += 1;
        }
        if previous.is_some_and(|prev| peak <= prev + 2) {
            continue;
        }
        previous = Some(peak);
        let lo = edges[peak.saturating_sub(1).min(edges.len() - 1)];
        let hi = edges[(peak + 2).min(edges.len() - 1)];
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
    let mut keys: Vec<([i32; 3], usize)> = Vec::with_capacity(world_pts.len());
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
        keys.push(([q0, q1, q2], i));
    }
    crate::geometry::first_in_voxels(keys)
        .map(|i| world_pts[i])
        .collect()
}

#[cfg(feature = "extension-module")]
pub(crate) fn random_choice_indices(py: Python<'_>, n: usize, k: usize) -> PyResult<Vec<usize>> {
    let np = numpy(py)?;
    let rng_mod = np.getattr("random")?;
    let kwargs = pyo3::types::PyDict::new(py);
    kwargs.set_item("replace", false)?;
    let idx_arr = rng_mod.call_method("choice", (n, k), Some(&kwargs))?;
    let idx_vals = read_i64_vec(&idx_arr)?;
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
#[inline]
#[allow(clippy::too_many_arguments)]
fn scan_mask_u8_depth_cells<T: Copy + pyo3::buffer::Element, F: Fn(T) -> f64>(
    mask: &[u8],
    depth: &[ReadOnlyCell<T>],
    h: usize,
    w: usize,
    min_depth: f64,
    max_depth: f64,
    to_depth: F,
    us: &mut Vec<f64>,
    vs: &mut Vec<f64>,
    depths: &mut Vec<f64>,
) -> usize {
    let mut masked_total = 0usize;
    let w32 = w & !31;
    let w8 = w & !7;
    for r in 0..h {
        let row_off = r * w;
        let m_row = &mask[row_off..row_off + w];
        let d_row = &depth[row_off..row_off + w];
        let r_f = r as f64;
        let mut c = 0usize;
        // 32-byte word-parallel zero-skip (LLVM widens to AVX2/NEON); touches depth only on active pixels.
        while c < w32 {
            let w0 = u64::from_ne_bytes(m_row[c..c + 8].try_into().unwrap());
            let w1 = u64::from_ne_bytes(m_row[c + 8..c + 16].try_into().unwrap());
            let w2 = u64::from_ne_bytes(m_row[c + 16..c + 24].try_into().unwrap());
            let w3 = u64::from_ne_bytes(m_row[c + 24..c + 32].try_into().unwrap());
            if (w0 | w1 | w2 | w3) != 0 {
                for (sub, &word) in [w0, w1, w2, w3].iter().enumerate() {
                    if word != 0 {
                        let base = c + sub * 8;
                        for k in 0..8 {
                            let col = base + k;
                            if m_row[col] != 0 {
                                masked_total += 1;
                                let d = to_depth(d_row[col].get());
                                if d.is_finite() && d > min_depth && d < max_depth {
                                    us.push(col as f64);
                                    vs.push(r_f);
                                    depths.push(d);
                                }
                            }
                        }
                    }
                }
            }
            c += 32;
        }
        while c < w8 {
            let word = u64::from_ne_bytes(m_row[c..c + 8].try_into().unwrap());
            if word != 0 {
                for k in 0..8 {
                    let col = c + k;
                    if m_row[col] != 0 {
                        masked_total += 1;
                        let d = to_depth(d_row[col].get());
                        if d.is_finite() && d > min_depth && d < max_depth {
                            us.push(col as f64);
                            vs.push(r_f);
                            depths.push(d);
                        }
                    }
                }
            }
            c += 8;
        }
        while c < w {
            if m_row[c] != 0 {
                masked_total += 1;
                let d = to_depth(d_row[c].get());
                if d.is_finite() && d > min_depth && d < max_depth {
                    us.push(c as f64);
                    vs.push(r_f);
                    depths.push(d);
                }
            }
            c += 1;
        }
    }
    masked_total
}

#[cfg(feature = "extension-module")]
#[inline]
fn scan_mask_rows_slice<T: Copy, F: Fn(T) -> f64>(
    mask: &[u8],
    depth: &[T],
    h: usize,
    w: usize,
    min_depth: f64,
    max_depth: f64,
    to_depth: F,
    us: &mut Vec<f64>,
    vs: &mut Vec<f64>,
    depths: &mut Vec<f64>,
) -> usize {
    let mut masked_total = 0usize;
    let w_chunks = w & !7;
    for r in 0..h {
        let row_off = r * w;
        let m_row = &mask[row_off..row_off + w];
        let d_row = &depth[row_off..row_off + w];
        let r_f = r as f64;
        let mut c = 0usize;
        while c < w_chunks {
            let chunk = u64::from_ne_bytes([
                m_row[c],
                m_row[c + 1],
                m_row[c + 2],
                m_row[c + 3],
                m_row[c + 4],
                m_row[c + 5],
                m_row[c + 6],
                m_row[c + 7],
            ]);
            if chunk != 0 {
                for k in 0..8 {
                    let col = c + k;
                    if m_row[col] != 0 {
                        masked_total += 1;
                        let d = to_depth(d_row[col]);
                        if d.is_finite() && d > min_depth && d < max_depth {
                            us.push(col as f64);
                            vs.push(r_f);
                            depths.push(d);
                        }
                    }
                }
            }
            c += 8;
        }
        while c < w {
            if m_row[c] != 0 {
                masked_total += 1;
                let d = to_depth(d_row[c]);
                if d.is_finite() && d > min_depth && d < max_depth {
                    us.push(c as f64);
                    vs.push(r_f);
                    depths.push(d);
                }
            }
            c += 1;
        }
    }
    masked_total
}

#[cfg(feature = "extension-module")]
#[inline]
#[allow(clippy::too_many_arguments)]
fn scan_mask_roi_cells<T: Copy + pyo3::buffer::Element, F: Fn(T) -> f64>(
    mask: &[ReadOnlyCell<u8>],
    depth: &[ReadOnlyCell<T>],
    w: usize,
    x1: usize,
    y1: usize,
    x2: usize,
    y2: usize,
    min_depth: f64,
    max_depth: f64,
    to_depth: F,
    us: &mut Vec<f64>,
    vs: &mut Vec<f64>,
    depths: &mut Vec<f64>,
) -> usize {
    let mut masked_total = 0usize;
    for r in y1..y2 {
        let row_off = r * w;
        let m_row = &mask[row_off + x1..row_off + x2];
        let d_row = &depth[row_off + x1..row_off + x2];
        let r_f = r as f64;
        for (i, m_cell) in m_row.iter().enumerate() {
            if m_cell.get() != 0 {
                masked_total += 1;
                let d = to_depth(d_row[i].get());
                if d.is_finite() && d > min_depth && d < max_depth {
                    us.push((x1 + i) as f64);
                    vs.push(r_f);
                    depths.push(d);
                }
            }
        }
    }
    masked_total
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (mask, depth_image, intrinsics, tf_camera_to_world, depth_scale = 0.001, min_depth = 0.3, max_depth = 6.0, max_points = None, voxel_size = None, K = None, D = None, roi = None))]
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
    roi: Option<(usize, usize, usize, usize)>,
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

    let mask_buf = mask_u8_buffer(mask)?;
    if mask_buf.item_count() < total_px {
        return Ok(py.None());
    }

    let init_cap = (max_pts.max(256) as usize).min(total_px);
    let mut us = Vec::with_capacity(init_cap);
    let mut vs = Vec::with_capacity(init_cap);
    let mut depths = Vec::with_capacity(init_cap);

    let mut scanned = false;
    let mut masked_total = 0usize;

    // Zero-copy ROI scan: touches only the bbox window without copying the full mask or depth frame.
    if let Some((rx1, ry1, rx2, ry2)) = roi {
        let x1 = rx1.min(w);
        let y1 = ry1.min(h);
        let x2 = rx2.min(w);
        let y2 = ry2.min(h);
        if x2 <= x1 || y2 <= y1 {
            return Ok(py.None());
        }
        #[allow(deprecated)]
        if depth_shape.len() == 2 {
            if let (Some(m_slice), Ok(untyped_d)) =
                (mask_buf.as_slice(py), PyUntypedBuffer::get(depth_image))
            {
                if m_slice.len() >= total_px {
                    match ElementType::from_format(untyped_d.format()) {
                        ElementType::UnsignedInteger { bytes: 2 } => {
                            if let Ok(d_buf) = untyped_d.into_typed::<u16>() {
                                if let Some(d_slice) = d_buf.as_slice(py) {
                                    if d_slice.len() >= total_px {
                                        masked_total = scan_mask_roi_cells(
                                            m_slice,
                                            d_slice,
                                            w,
                                            x1,
                                            y1,
                                            x2,
                                            y2,
                                            min_depth,
                                            max_depth,
                                            |raw| (raw as f64) * depth_scale,
                                            &mut us,
                                            &mut vs,
                                            &mut depths,
                                        );
                                        scanned = true;
                                    }
                                }
                            }
                        }
                        ElementType::Float { bytes: 4 } => {
                            if let Ok(d_buf) = untyped_d.into_typed::<f32>() {
                                if let Some(d_slice) = d_buf.as_slice(py) {
                                    if d_slice.len() >= total_px {
                                        masked_total = scan_mask_roi_cells(
                                            m_slice,
                                            d_slice,
                                            w,
                                            x1,
                                            y1,
                                            x2,
                                            y2,
                                            min_depth,
                                            max_depth,
                                            |raw| (raw as f64) * depth_scale,
                                            &mut us,
                                            &mut vs,
                                            &mut depths,
                                        );
                                        scanned = true;
                                    }
                                }
                            }
                        }
                        ElementType::Float { bytes: 8 } => {
                            if let Ok(d_buf) = untyped_d.into_typed::<f64>() {
                                if let Some(d_slice) = d_buf.as_slice(py) {
                                    if d_slice.len() >= total_px {
                                        masked_total = scan_mask_roi_cells(
                                            m_slice,
                                            d_slice,
                                            w,
                                            x1,
                                            y1,
                                            x2,
                                            y2,
                                            min_depth,
                                            max_depth,
                                            |raw| raw * depth_scale,
                                            &mut us,
                                            &mut vs,
                                            &mut depths,
                                        );
                                        scanned = true;
                                    }
                                }
                            }
                        }
                        _ => {}
                    }
                }
            }
        }
    }

    if !scanned {
        // Copy mask via single C memcpy so LLVM vectorizes 32-byte zero-skipping on &[u8],
        // while keeping the 2x larger depth frame zero-copy (read only at active mask pixels).
        let mask_vec = mask_buf.to_vec(py)?;
        if depth_shape.len() == 2 {
            #[allow(deprecated)]
            if let Ok(untyped_d) = PyUntypedBuffer::get(depth_image) {
                match ElementType::from_format(untyped_d.format()) {
                    ElementType::UnsignedInteger { bytes: 2 } => {
                        if let Ok(d_buf) = untyped_d.into_typed::<u16>() {
                            if let Some(d_slice) = d_buf.as_slice(py) {
                                if d_slice.len() >= total_px {
                                    masked_total = scan_mask_u8_depth_cells(
                                        &mask_vec,
                                        d_slice,
                                        h,
                                        w,
                                        min_depth,
                                        max_depth,
                                        |raw| (raw as f64) * depth_scale,
                                        &mut us,
                                        &mut vs,
                                        &mut depths,
                                    );
                                    scanned = true;
                                }
                            }
                        }
                    }
                    ElementType::Float { bytes: 4 } => {
                        if let Ok(d_buf) = untyped_d.into_typed::<f32>() {
                            if let Some(d_slice) = d_buf.as_slice(py) {
                                if d_slice.len() >= total_px {
                                    masked_total = scan_mask_u8_depth_cells(
                                        &mask_vec,
                                        d_slice,
                                        h,
                                        w,
                                        min_depth,
                                        max_depth,
                                        |raw| (raw as f64) * depth_scale,
                                        &mut us,
                                        &mut vs,
                                        &mut depths,
                                    );
                                    scanned = true;
                                }
                            }
                        }
                    }
                    ElementType::Float { bytes: 8 } => {
                        if let Ok(d_buf) = untyped_d.into_typed::<f64>() {
                            if let Some(d_slice) = d_buf.as_slice(py) {
                                if d_slice.len() >= total_px {
                                    masked_total = scan_mask_u8_depth_cells(
                                        &mask_vec,
                                        d_slice,
                                        h,
                                        w,
                                        min_depth,
                                        max_depth,
                                        |raw| raw * depth_scale,
                                        &mut us,
                                        &mut vs,
                                        &mut depths,
                                    );
                                    scanned = true;
                                }
                            }
                        }
                    }
                    _ => {}
                }
            }
        }

        if !scanned {
            let depth_vals = read_f64_vec(depth_image)?;
            masked_total = scan_mask_rows_slice(
                &mask_vec,
                &depth_vals,
                h,
                w,
                min_depth,
                max_depth,
                |raw| raw * depth_scale,
                &mut us,
                &mut vs,
                &mut depths,
            );
        }
    }

    if masked_total < POINTCLOUD_MIN_POINTS || depths.len() < POINTCLOUD_MIN_POINTS {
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
        let mask_bytes = mask_u8_buffer(&mask_roi)?.to_vec(py)?;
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
    fn valid_roi_median() {
        assert_eq!(roi_stats(vec![0., 1., 2., 3., 4., f32::NAN], 0.5, 1., 1.5), Some((1.25, 2)));
    }

    #[test]
    fn roi_stats_u16_matches_f32_exact() {
        let raw: Vec<u16> = (0u16..5000).map(|i| i.wrapping_mul(37) % 6500).collect();
        for &(scale, low, high) in &[
            (0.001f32, 0.3f32, 6.0f32),
            (0.001, 0.8, 3.5),
            (0.0005, 0.25, 1.75),
            (0.001, 9.0, 12.0),
            (0.0, 0.3, 6.0),
        ] {
            let expected = roi_stats(raw.iter().map(|&v| v as f32).collect(), scale, low, high);
            let got = roi_stats_u16(&raw, scale, low, high);
            assert_eq!(got, expected, "mismatch for scale={scale} [{low}, {high}]");
        }
        // Odd count + cross-coarse-bucket even count
        let split = [255u16, 256, 511, 512];
        assert_eq!(
            roi_stats_u16(&split, 0.001, 0.1, 1.0),
            roi_stats(split.iter().map(|&v| v as f32).collect(), 0.001, 0.1, 1.0)
        );
        let odd = [300u16, 1200, 900];
        assert_eq!(
            roi_stats_u16(&odd, 0.001, 0.1, 2.0),
            roi_stats(odd.iter().map(|&v| v as f32).collect(), 0.001, 0.1, 2.0)
        );
    }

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

    // Verify noisy foreground histogram aligns to distribution peak rather than left tail.
    #[test]
    fn histogram_layers_tracks_noisy_mode() {
        let mut depths = Vec::new();
        for i in 0..400 {
            let phase = ((i % 20) as f64 - 9.5) / 9.5;
            // Triangular/Gaussian-like concentration around 2.026 m with +/-0.14 m noisy tails.
            let offset = phase * phase * phase * 0.14;
            depths.push(2.026 + offset);
        }
        let layers = histogram_layers(&depths, 0.3, 8.0, true).unwrap();
        assert_eq!(layers.len(), 1);
        let (lo, hi) = layers[0];
        let mut selected: Vec<f64> = depths.into_iter().filter(|&d| d >= lo && d <= hi).collect();
        assert!((median(&mut selected) - 2.026).abs() < 0.015);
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
