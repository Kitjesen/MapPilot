//! Frame-local pinhole projection, voxel representatives and 3D box association.

#[cfg(feature = "extension-module")]
use crate::py_array::{make_f32_array2, make_f64_array2, read_f32_vec, read_f64_vec, read_i32_vec};
#[cfg(feature = "extension-module")]
use pyo3::{
    buffer::{ElementType, PyBuffer, PyUntypedBuffer},
    exceptions::PyValueError,
    intern,
    prelude::*,
};

pub fn project_ray(
    u: f64,
    v: f64,
    depth: f64,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
) -> Option<[f64; 3]> {
    if !(fx.is_finite() && fy.is_finite() && fx > 0.0 && fy > 0.0) {
        return None;
    }
    Some([(u - cx) * depth / fx, (v - cy) * depth / fy, depth])
}

#[cfg(feature = "extension-module")]
#[pyfunction]
pub fn pinhole_ray(
    u: f64,
    v: f64,
    depth: f64,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
) -> PyResult<[f64; 3]> {
    project_ray(u, v, depth, fx, fy, cx, cy)
        .ok_or_else(|| PyValueError::new_err("camera focal lengths must be finite and positive"))
}

/// NumPy unique(axis=0, return_index=True) ordering, including the first-row tie break.
pub fn first_in_voxels(mut cells: Vec<([i32; 3], usize)>) -> impl Iterator<Item = usize> {
    cells.sort_unstable();
    cells.dedup_by_key(|row| row.0);
    cells.into_iter().map(|row| row.1)
}

#[cfg(feature = "extension-module")]
#[pyfunction]
pub fn voxel_first_indices(keys: &Bound<'_, PyAny>) -> PyResult<Py<PyAny>> {
    let (_, cols): (usize, usize) = keys.getattr("shape")?.extract()?;
    if cols != 3 {
        return Err(PyValueError::new_err("voxel keys must have three columns"));
    }
    let data = read_i32_vec(keys)?;
    let indices = first_in_voxels(
        data.chunks_exact(3)
            .enumerate()
            .map(|(i, k)| ([k[0], k[1], k[2]], i))
            .collect(),
    );
    let indices: Vec<i64> = indices.map(|i| i as i64).collect();
    crate::py_array::make_i64_array1(keys.py(), &indices)
}

#[cfg(feature = "extension-module")]
#[allow(clippy::too_many_arguments)]
fn downsample_typed<T: Copy>(
    py: Python<'_>,
    points: &Bound<'_, PyAny>,
    flat: &[T],
    n: usize,
    cols: usize,
    voxel_size: f64,
    max_points: usize,
    is_finite: fn(T) -> bool,
    to_f64: fn(T) -> f64,
    make_array2: fn(Python<'_>, usize, usize, &[T]) -> PyResult<Py<PyAny>>,
) -> PyResult<Py<PyAny>> {
    if flat.len() < n * cols {
        return Ok(points.clone().unbind());
    }
    let mut finite_idx: Vec<usize> = Vec::with_capacity(n);
    for i in 0..n {
        if flat[i * cols..(i + 1) * cols].iter().all(|&v| is_finite(v)) {
            finite_idx.push(i);
        }
    }
    if finite_idx.is_empty() {
        return make_array2(py, 0, cols, &[]);
    }
    let nf = finite_idx.len();
    let emit_rows = |indices: &[usize]| -> PyResult<Py<PyAny>> {
        let mut out = Vec::with_capacity(indices.len() * cols);
        for &row_i in indices {
            out.extend_from_slice(&flat[row_i * cols..(row_i + 1) * cols]);
        }
        make_array2(py, indices.len(), cols, &out)
    };
    if voxel_size <= 0.0 || nf <= max_points {
        if nf > max_points {
            let pick = crate::projection::random_choice_indices(py, nf, max_points)?;
            let chosen: Vec<usize> = pick.into_iter().map(|k| finite_idx[k]).collect();
            return emit_rows(&chosen);
        }
        if nf == n {
            return Ok(points.clone().unbind());
        }
        return emit_rows(&finite_idx);
    }
    if cols != 3 {
        return Err(PyValueError::new_err("voxel points must have three columns"));
    }
    // NumPy `np.floor(points / voxel_size).astype(np.int32)` promotes f32 by f64 scalar.
    let mut keys: Vec<([i32; 3], u32)> = Vec::with_capacity(nf);
    for (local_i, &row_i) in finite_idx.iter().enumerate() {
        let p = &flat[row_i * 3..row_i * 3 + 3];
        keys.push((
            [
                (to_f64(p[0]) / voxel_size).floor() as i32,
                (to_f64(p[1]) / voxel_size).floor() as i32,
                (to_f64(p[2]) / voxel_size).floor() as i32,
            ],
            local_i as u32,
        ));
    }
    keys.sort_unstable();
    keys.dedup_by_key(|row| row.0);

    if keys.len() > max_points {
        let pick = crate::projection::random_choice_indices(py, keys.len(), max_points)?;
        let mut out = Vec::with_capacity(pick.len() * 3);
        for k in pick {
            let row_i = finite_idx[keys[k].1 as usize];
            out.extend_from_slice(&flat[row_i * 3..row_i * 3 + 3]);
        }
        return make_array2(py, out.len() / 3, 3, &out);
    }
    let mut out = Vec::with_capacity(keys.len() * 3);
    for (_, local_i) in keys {
        let row_i = finite_idx[local_i as usize];
        out.extend_from_slice(&flat[row_i * 3..row_i * 3 + 3]);
    }
    make_array2(py, out.len() / 3, 3, &out)
}

/// Fused finite-filter + voxel quantization + first-in-voxel dedup + max_points cap.
/// Preserves `float32` vs `float64` dtype to match NumPy `points[idx]` semantics.
#[cfg(feature = "extension-module")]
#[pyfunction]
pub fn voxel_downsample_points(
    py: Python<'_>,
    points: &Bound<'_, PyAny>,
    voxel_size: f64,
    max_points: usize,
) -> PyResult<Py<PyAny>> {
    let shape: Vec<usize> = points.getattr("shape")?.extract()?;
    if shape.len() != 2 || shape[0] == 0 {
        return Ok(points.clone().unbind());
    }
    let (n, cols) = (shape[0], shape[1]);
    let is_f32 = PyUntypedBuffer::get(points)
        .ok()
        .is_some_and(|u| ElementType::from_format(u.format()) == (ElementType::Float { bytes: 4 }));
    if is_f32 {
        let flat = read_f32_vec(points)?;
        downsample_typed(
            py, points, &flat, n, cols, voxel_size, max_points,
            f32::is_finite, |v| v as f64, make_f32_array2,
        )
    } else {
        let flat = read_f64_vec(points)?;
        downsample_typed(
            py, points, &flat, n, cols, voxel_size, max_points,
            f64::is_finite, |v| v, make_f64_array2,
        )
    }
}

/// Input rows contain world centre, half extents and isotropic track variance.
/// Within the metric gate, prefer boxes meeting the IoU threshold. Among those,
/// minimise squared Mahalanobis distance. Without overlap keep the nearest track.
pub fn choose_box(
    center: [f64; 3],
    half: [f64; 3],
    obs_var: f64,
    tracks: &[f64],
    radius: f64,
    min_iou: f64,
) -> Option<usize> {
    let mut nearest = None;
    let mut best_dist = radius;
    let mut overlap = None;
    let mut best_error = f64::INFINITY;
    let volume = 8.0 * half.iter().product::<f64>();
    for (i, row) in tracks.chunks_exact(7).enumerate() {
        let delta: [f64; 3] = std::array::from_fn(|k| (center[k] - row[k]).abs());
        let d2 = delta.iter().map(|d| d * d).sum::<f64>();
        let dist = d2.sqrt();
        if !(dist < radius) {
            continue;
        }
        if dist < best_dist {
            best_dist = dist;
            nearest = Some(i);
        }
        let ext = &row[3..6];
        let intersection = (0..3)
            .map(|k| {
                (half[k] + ext[k] - delta[k])
                    .min(2.0 * half[k].min(ext[k]))
                    .max(0.0)
            })
            .product::<f64>();
        let union = volume + 8.0 * ext.iter().product::<f64>() - intersection;
        if intersection > 0.0 && intersection >= min_iou * union {
            let error = d2 / (row[6] + obs_var);
            if error < best_error {
                best_error = error;
                overlap = Some(i);
            }
        }
    }
    overlap.or(nearest)
}

#[cfg(feature = "extension-module")]
#[pyfunction]
pub fn match_box_3d(
    center: [f64; 3],
    half: [f64; 3],
    obs_var: f64,
    tracks: &Bound<'_, PyAny>,
    radius: f64,
    min_iou: f64,
) -> PyResult<Option<usize>> {
    let (_, cols): (usize, usize) = tracks.getattr("shape")?.extract()?;
    if cols != 7 {
        return Err(PyValueError::new_err("track rows need seven columns"));
    }
    Ok(choose_box(
        center,
        half,
        obs_var,
        &read_f64_vec(tracks)?,
        radius,
        min_iou,
    ))
}

#[cfg(feature = "extension-module")]
#[inline]
fn read_vec3_fast(py: Python<'_>, obj: &Bound<'_, PyAny>) -> PyResult<[f64; 3]> {
    if let Ok(buf) = PyBuffer::<f64>::get(obj) {
        #[allow(deprecated)]
        if let Some(s) = buf.as_slice(py) {
            if s.len() >= 3 {
                return Ok([s[0].get(), s[1].get(), s[2].get()]);
            }
        }
    }
    let v = read_f64_vec(obj)?;
    if v.len() < 3 {
        return Err(PyValueError::new_err("expected 3D vector"));
    }
    Ok([v[0], v[1], v[2]])
}

/// Direct TrackedObject association skipping Python `eligible` and `np.column_stack`.
#[cfg(feature = "extension-module")]
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn match_box_objects(
    py: Python<'_>,
    center: [f64; 3],
    half: Option<[f64; 3]>,
    obs_var: f64,
    tracks: &Bound<'_, PyAny>,
    label_lower: &str,
    excluded: &Bound<'_, PyAny>,
    radius: f64,
    min_iou: f64,
) -> PyResult<Option<Py<PyAny>>> {
    let has_excluded = excluded.len().unwrap_or(0) > 0;
    let id_attr = intern!(py, "object_id");
    let label_attr = intern!(py, "label");
    let pos_attr = intern!(py, "position");
    let ext_attr = intern!(py, "extent");
    let var_attr = intern!(py, "position_variance");

    let mut nearest: Option<Py<PyAny>> = None;
    let mut best_dist = radius;
    let mut overlap: Option<Py<PyAny>> = None;
    let mut best_error = f64::INFINITY;
    let volume = half.map(|h| 8.0 * h[0] * h[1] * h[2]).unwrap_or(0.0);
    let label_is_ascii = label_lower.is_ascii();

    for item in tracks.try_iter()? {
        let obj = item?;
        if has_excluded {
            let oid = obj.getattr(id_attr)?;
            if excluded.contains(oid)? {
                continue;
            }
        }
        let lbl_obj = obj.getattr(label_attr)?;
        let lbl: &str = lbl_obj.extract()?;
        let label_matches = if label_is_ascii && lbl.is_ascii() {
            lbl.eq_ignore_ascii_case(label_lower)
        } else {
            lbl.to_lowercase() == label_lower
        };
        if !label_matches {
            continue;
        }

        let pos = read_vec3_fast(py, &obj.getattr(pos_attr)?)?;
        let d0 = (center[0] - pos[0]).abs();
        let d1 = (center[1] - pos[1]).abs();
        let d2_abs = (center[2] - pos[2]).abs();
        let d2 = d0 * d0 + d1 * d1 + d2_abs * d2_abs;
        let dist = d2.sqrt();
        if !(dist < radius) {
            continue;
        }
        if dist < best_dist {
            best_dist = dist;
            nearest = Some(obj.clone().unbind());
        }

        if let Some(h) = half {
            let ext = read_vec3_fast(py, &obj.getattr(ext_attr)?)?;
            let i0 = (h[0] + ext[0] - d0).min(2.0 * h[0].min(ext[0])).max(0.0);
            let i1 = (h[1] + ext[1] - d1).min(2.0 * h[1].min(ext[1])).max(0.0);
            let i2 = (h[2] + ext[2] - d2_abs)
                .min(2.0 * h[2].min(ext[2]))
                .max(0.0);
            let intersection = i0 * i1 * i2;
            let union = volume + 8.0 * ext[0] * ext[1] * ext[2] - intersection;
            if intersection > 0.0 && intersection >= min_iou * union {
                let track_var: f64 = obj.getattr(var_attr)?.extract()?;
                let error = d2 / (track_var + obs_var);
                if error < best_error {
                    best_error = error;
                    overlap = Some(obj.unbind());
                }
            }
        }
    }
    Ok(overlap.or(nearest))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn projected_ray() {
        assert_eq!(project_ray(4., 8., 2., 2., 4., 1., 2.), Some([3., 3., 2.]));
        assert!(project_ray(4., 8., 2., 0., 4., 1., 2.).is_none());
    }

    #[test]
    fn sorted_representatives() {
        assert_eq!(
            first_in_voxels(vec![([1, 0, 0], 0), ([-1, 0, 0], 1), ([1, 0, 0], 2)])
                .collect::<Vec<_>>(),
            [1, 0]
        );
    }

    #[test]
    fn box_association() {
        let rows = [
            0., 0., 0., 4., 4., 4., 1., 0.1, 0., 0., 1., 1., 1., 0.01, 0.2, 0., 0., 1., 1., 1., 1.,
        ];
        let pick = |radius, iou| choose_box([0.; 3], [1.; 3], 0.01, &rows, radius, iou);
        assert_eq!(pick(1., 0.5), Some(2));
        assert_eq!(pick(1., 1.), Some(0));
        assert_eq!(pick(0., 0.), None);
    }
}
