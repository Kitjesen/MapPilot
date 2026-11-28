//! Nearest-object semantic point-cloud labeling kernel (zero-`unsafe`, single-pass).

#[cfg(feature = "extension-module")]
use pyo3::prelude::*;
#[cfg(feature = "extension-module")]
use pyo3::types::PyBytes;

#[cfg(feature = "extension-module")]
use crate::py_array::{make_i32_array1, numpy, read_f64_vec};

/// Assign each 3D point the index of the closest object within its radius, or `-1`.
///
/// Exact ties preserve the earlier object index (strict `<` on squared distance).
pub fn label_cloud_nearest_core(
    pts_bytes: &[u8],
    stride_bytes: usize,
    is_f64: bool,
    centers: &[f64],
    radii: &[f64],
) -> Vec<i32> {
    let elem = if is_f64 { 8 } else { 4 };
    if stride_bytes < 3 * elem || pts_bytes.is_empty() {
        return Vec::new();
    }
    let n = pts_bytes.len() / stride_bytes;
    let m = radii.len().min(centers.len() / 3);
    if m == 0 {
        return vec![-1i32; n];
    }

    // Compact active objects into a cache-friendly slice (center, r, r^2, original index).
    let mut active: Vec<([f64; 3], f64, f64, i32)> = Vec::with_capacity(m);
    for i in 0..m {
        let r = radii[i];
        if r > 0.0 && r.is_finite() {
            let cx = centers[i * 3];
            let cy = centers[i * 3 + 1];
            let cz = centers[i * 3 + 2];
            active.push(([cx, cy, cz], r, r * r, i as i32));
        }
    }
    if active.is_empty() {
        return vec![-1i32; n];
    }

    let mut out = vec![-1i32; n];
    for (p_idx, chunk) in pts_bytes[..n * stride_bytes].chunks_exact(stride_bytes).enumerate() {
        let (px, py, pz) = if is_f64 {
            (
                f64::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3], chunk[4], chunk[5], chunk[6], chunk[7]]),
                f64::from_le_bytes([chunk[8], chunk[9], chunk[10], chunk[11], chunk[12], chunk[13], chunk[14], chunk[15]]),
                f64::from_le_bytes([chunk[16], chunk[17], chunk[18], chunk[19], chunk[20], chunk[21], chunk[22], chunk[23]]),
            )
        } else {
            (
                f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]) as f64,
                f32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]]) as f64,
                f32::from_le_bytes([chunk[8], chunk[9], chunk[10], chunk[11]]) as f64,
            )
        };

        let mut best_d2 = f64::INFINITY;
        let mut best_id = -1i32;
        for &(c, r, r2, oid) in &active {
            let dx = px - c[0];
            if dx.abs() > r {
                continue;
            }
            let dy = py - c[1];
            if dy.abs() > r {
                continue;
            }
            let dz = pz - c[2];
            if dz.abs() > r {
                continue;
            }
            let d2 = dx * dx + dy * dy + dz * dz;
            if d2 < r2 && d2 < best_d2 {
                best_d2 = d2;
                best_id = oid;
            }
        }
        out[p_idx] = best_id;
    }
    out
}

#[cfg(feature = "extension-module")]
#[pyfunction]
pub fn label_cloud_nearest(
    py: Python<'_>,
    points: &Bound<'_, PyAny>,
    obj_centers: &Bound<'_, PyAny>,
    obj_radii: &Bound<'_, PyAny>,
) -> PyResult<Py<PyAny>> {
    let np = numpy(py)?;
    let pts_arr = np.call_method1("ascontiguousarray", (points,))?;
    let shape: Vec<usize> = pts_arr.getattr("shape")?.extract()?;
    if shape.len() != 2 || shape[0] == 0 || shape[1] < 3 {
        return make_i32_array1(py, &[]);
    }
    let cols = shape[1];
    let dtype_str: String = pts_arr.getattr("dtype")?.getattr("str")?.extract()?;
    let (pts_pb, is_f64): (Bound<'_, PyBytes>, bool) = match dtype_str.as_str() {
        "<f4" => (pts_arr.call_method0("tobytes")?.extract()?, false),
        "<f8" => (pts_arr.call_method0("tobytes")?.extract()?, true),
        _ => (
            pts_arr
                .call_method1("astype", ("<f8",))?
                .call_method0("tobytes")?
                .extract()?,
            true,
        ),
    };

    let centers = read_f64_vec(&np.call_method1("ascontiguousarray", (obj_centers,))?)?;
    let radii = read_f64_vec(&np.call_method1("ascontiguousarray", (obj_radii,))?)?;
    let stride = cols * if is_f64 { 8 } else { 4 };
    let ids = label_cloud_nearest_core(pts_pb.as_bytes(), stride, is_f64, &centers, &radii);
    make_i32_array1(py, &ids)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nearest_label_respects_radius_and_tiebreak() {
        let pts_f32: [[f32; 3]; 5] = [
            [-1.2, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.2, 0.0, 0.0],
            [2.5, 0.0, 0.0],
            [10.0, 0.0, 0.0],
        ];
        let mut raw = Vec::new();
        for p in &pts_f32 {
            for &v in p {
                raw.extend_from_slice(&v.to_le_bytes());
            }
        }
        let centers = [-1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 2.4, 0.0, 0.0];
        let radii = [1.5, 1.5, 1.2];
        let got = label_cloud_nearest_core(&raw, 12, false, &centers, &radii);
        assert_eq!(got, vec![0, 0, 1, 2, -1]);
    }
}
