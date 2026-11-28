//! RGB-D subsampled world-voxel projection and 63-bit biased voxel unpacking kernels.

#[cfg(feature = "extension-module")]
use pyo3::prelude::*;
#[cfg(feature = "extension-module")]
use pyo3::types::{PyByteArray, PyBytes, PySlice, PyTuple};

#[cfg(feature = "extension-module")]
use crate::py_array::{numpy, read_f64_vec};

#[cfg(feature = "extension-module")]
const SUBSAMPLE_STEP: isize = 4;
#[cfg(feature = "extension-module")]
const MIN_DEPTH: f64 = 0.3;
#[cfg(feature = "extension-module")]
const MAX_DEPTH: f64 = 6.0;
const VOXEL_KEY_BIAS: i64 = 1 << 20;
const VOXEL_AXIS_MASK: i64 = (1 << 21) - 1;
const VOXEL_MIN_COORD: f64 = -(VOXEL_KEY_BIAS as f64);
const VOXEL_MAX_COORD: f64 = (VOXEL_KEY_BIAS - 1) as f64;

/// Pack a world-frame point into a 63-bit biased voxel key if within bounds.
#[inline]
pub fn pack_voxel_key(wx: f64, wy: f64, wz: f64, voxel_size: f64) -> Option<i64> {
    let fx_v = (wx / voxel_size).floor();
    let fy_v = (wy / voxel_size).floor();
    let fz_v = (wz / voxel_size).floor();
    if fx_v.is_finite()
        && fy_v.is_finite()
        && fz_v.is_finite()
        && (VOXEL_MIN_COORD..=VOXEL_MAX_COORD).contains(&fx_v)
        && (VOXEL_MIN_COORD..=VOXEL_MAX_COORD).contains(&fy_v)
        && (VOXEL_MIN_COORD..=VOXEL_MAX_COORD).contains(&fz_v)
    {
        let kx = (fx_v as i64) + VOXEL_KEY_BIAS;
        let ky = (fy_v as i64) + VOXEL_KEY_BIAS;
        let kz = (fz_v as i64) + VOXEL_KEY_BIAS;
        Some((kx << 42) | (ky << 21) | kz)
    } else {
        None
    }
}

/// Unpack a 63-bit biased voxel key into the voxel center `[x, y, z]` in metres.
#[inline]
pub fn unpack_voxel_xyz(k: i64, vs: f32) -> [f32; 3] {
    let x = ((((k >> 42) - VOXEL_KEY_BIAS) as f32) + 0.5_f32) * vs;
    let y = (((((k >> 21) & VOXEL_AXIS_MASK) - VOXEL_KEY_BIAS) as f32) + 0.5_f32) * vs;
    let z = ((((k & VOXEL_AXIS_MASK) - VOXEL_KEY_BIAS) as f32) + 0.5_f32) * vs;
    [x, y, z]
}

/// Stable-sort `(key, rgb)` pairs and keep the last pixel observed for each unique key.
pub fn dedup_last_pixel_wins(entries: &mut [(i64, [u8; 3])]) -> (Vec<i64>, Vec<[u8; 3]>) {
    entries.sort_by_key(|e| e.0);
    let mut keys = Vec::with_capacity(entries.len());
    let mut colors = Vec::with_capacity(entries.len());
    for i in 0..entries.len() {
        if i + 1 == entries.len() || entries[i + 1].0 != entries[i].0 {
            keys.push(entries[i].0);
            colors.push(entries[i].1);
        }
    }
    (keys, colors)
}

#[cfg(feature = "extension-module")]
fn empty_project_result(py: Python<'_>) -> PyResult<(Py<PyAny>, Py<PyAny>, i64)> {
    let np = numpy(py)?;
    let empty_ba = PyByteArray::new(py, &[]);
    let keys = np.call_method1("frombuffer", (&empty_ba, "int64"))?;
    let colors = np
        .call_method1("frombuffer", (&empty_ba, "uint8"))?
        .call_method1("reshape", ((0usize, 3usize),))?;
    Ok((keys.unbind(), colors.unbind(), 0))
}

#[cfg(feature = "extension-module")]
fn empty_cloud(py: Python<'_>) -> PyResult<Py<PyAny>> {
    let np = numpy(py)?;
    let ba = PyByteArray::new(py, &[]);
    let arr = np
        .call_method1("frombuffer", (ba, "float32"))?
        .call_method1("reshape", ((0usize, 6usize),))?;
    Ok(arr.unbind())
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (color_bgr, depth_mm, fx, fy, cx, cy, camera_to_world, voxel_size, exclude_boxes = None, depth_scale = 0.001))]
#[allow(clippy::too_many_arguments)]
pub fn project_rgbd_frame(
    py: Python<'_>,
    color_bgr: &Bound<'_, PyAny>,
    depth_mm: &Bound<'_, PyAny>,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    camera_to_world: &Bound<'_, PyAny>,
    voxel_size: f64,
    exclude_boxes: Option<&Bound<'_, PyAny>>,
    depth_scale: f64,
) -> PyResult<(Py<PyAny>, Py<PyAny>, i64)> {
    if depth_mm.is_none() || color_bgr.is_none() || camera_to_world.is_none() {
        return empty_project_result(py);
    }

    let d_ndim: usize = depth_mm.getattr("ndim")?.extract()?;
    let c_ndim: usize = color_bgr.getattr("ndim")?.extract()?;
    let tf_ndim: usize = camera_to_world.getattr("ndim")?.extract()?;
    if d_ndim != 2 || c_ndim != 3 || tf_ndim != 2 {
        return empty_project_result(py);
    }

    let d_shape: Vec<usize> = depth_mm.getattr("shape")?.extract()?;
    let c_shape: Vec<usize> = color_bgr.getattr("shape")?.extract()?;
    let tf_shape: Vec<usize> = camera_to_world.getattr("shape")?.extract()?;
    if c_shape[2] < 3
        || tf_shape[0] < 3
        || tf_shape[1] < 4
        || !(fx.is_finite()
            && fy.is_finite()
            && fx != 0.0
            && fy != 0.0
            && cx.is_finite()
            && cy.is_finite()
            && voxel_size.is_finite()
            && voxel_size > 0.0
            && depth_scale.is_finite()
            && depth_scale > 0.0)
    {
        return empty_project_result(py);
    }

    let h = d_shape[0].min(c_shape[0]);
    let w = d_shape[1].min(c_shape[1]);
    if h == 0 || w == 0 {
        return empty_project_result(py);
    }

    // Slice subsampled views [:h:4, :w:4] so only sampled pixels are materialized.
    let sy = PySlice::new(py, 0, h as isize, SUBSAMPLE_STEP);
    let sx = PySlice::new(py, 0, w as isize, SUBSAMPLE_STEP);
    let sc = PySlice::new(py, 0, 3, 1);

    let depth_sub = depth_mm.get_item(PyTuple::new(py, &[&sy, &sx])?)?;
    let color_sub = color_bgr.get_item(PyTuple::new(py, &[&sy, &sx, &sc])?)?;

    let tf_sy = PySlice::new(py, 0, 3, 1);
    let tf_sx = PySlice::new(py, 0, 4, 1);
    let tf_sub = camera_to_world.get_item(PyTuple::new(py, &[&tf_sy, &tf_sx])?)?;
    let c2w = read_f64_vec(&tf_sub)?;
    if c2w.len() < 12 || !c2w[..12].iter().all(|v| v.is_finite()) {
        return empty_project_result(py);
    }

    let mut boxes: Vec<[f64; 4]> = Vec::new();
    if let Some(eb) = exclude_boxes.filter(|eb| !eb.is_none()) {
        let eb_ndim: usize = eb.getattr("ndim")?.extract()?;
        if eb_ndim == 2 {
            let eb_shape: Vec<usize> = eb.getattr("shape")?.extract()?;
            if eb_shape[0] > 0 && eb_shape[1] >= 4 {
                let eb_vals = read_f64_vec(eb)?;
                let cols = eb_shape[1];
                for row in 0..eb_shape[0] {
                    let b = row * cols;
                    let (x1, y1, x2, y2) =
                        (eb_vals[b], eb_vals[b + 1], eb_vals[b + 2], eb_vals[b + 3]);
                    if x1.is_finite() && y1.is_finite() && x2.is_finite() && y2.is_finite() {
                        boxes.push([x1, y1, x2, y2]);
                    }
                }
            }
        }
    }

    let n_rows = (h - 1) / (SUBSAMPLE_STEP as usize) + 1;
    let n_cols = (w - 1) / (SUBSAMPLE_STEP as usize) + 1;
    let total_samples = n_rows * n_cols;

    let c_dtype: String = color_sub.getattr("dtype")?.getattr("str")?.extract()?;
    let c_bytes_obj = if c_dtype == "|u1" {
        color_sub.call_method0("tobytes")?
    } else {
        color_sub
            .call_method1("astype", ("uint8",))?
            .call_method0("tobytes")?
    };
    let c_pybytes: Bound<'_, PyBytes> = c_bytes_obj.extract()?;
    let bgr = c_pybytes.as_bytes();
    if bgr.len() < total_samples * 3 {
        return empty_project_result(py);
    }

    let d_dtype: String = depth_sub.getattr("dtype")?.getattr("str")?.extract()?;
    let (c00, c01, c02, c03) = (c2w[0], c2w[1], c2w[2], c2w[3]);
    let (c10, c11, c12, c13) = (c2w[4], c2w[5], c2w[6], c2w[7]);
    let (c20, c21, c22, c23) = (c2w[8], c2w[9], c2w[10], c2w[11]);

    let mut entries: Vec<(i64, [u8; 3])> = Vec::with_capacity(total_samples);

    let mut push_sample = |idx: usize, d: f64| {
        if !(d.is_finite() && d > MIN_DEPTH && d < MAX_DEPTH) {
            return;
        }
        let ri = idx / n_cols;
        let ci = idx % n_cols;
        let cc_f = (ci * (SUBSAMPLE_STEP as usize)) as f64;
        let rr_f = (ri * (SUBSAMPLE_STEP as usize)) as f64;

        for bx in &boxes {
            if cc_f >= bx[0] && cc_f <= bx[2] && rr_f >= bx[1] && rr_f <= bx[3] {
                return;
            }
        }

        let xc = (cc_f - cx) * d / fx;
        let yc = (rr_f - cy) * d / fy;
        let zc = d;

        let wx = (c00 * xc + c01 * yc + c02 * zc) + c03;
        let wy = (c10 * xc + c11 * yc + c12 * zc) + c13;
        let wz = (c20 * xc + c21 * yc + c22 * zc) + c23;

        if let Some(key) = pack_voxel_key(wx, wy, wz, voxel_size) {
            let c_off = idx * 3;
            entries.push((key, [bgr[c_off + 2], bgr[c_off + 1], bgr[c_off]]));
        }
    };

    if d_dtype == "<u2" {
        let db_obj = depth_sub.call_method0("tobytes")?;
        let db_pb: Bound<'_, PyBytes> = db_obj.extract()?;
        let raw = db_pb.as_bytes();
        for (idx, chunk) in raw.chunks_exact(2).take(total_samples).enumerate() {
            let d = (u16::from_le_bytes([chunk[0], chunk[1]]) as f64) * depth_scale;
            push_sample(idx, d);
        }
    } else if d_dtype == "<f4" {
        let db_obj = depth_sub.call_method0("tobytes")?;
        let db_pb: Bound<'_, PyBytes> = db_obj.extract()?;
        let raw = db_pb.as_bytes();
        for (idx, chunk) in raw.chunks_exact(4).take(total_samples).enumerate() {
            let d = (f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]) as f64)
                * depth_scale;
            push_sample(idx, d);
        }
    } else {
        let vals = read_f64_vec(&depth_sub)?;
        for (idx, &v) in vals.iter().take(total_samples).enumerate() {
            push_sample(idx, v * depth_scale);
        }
    }

    let n_valid = entries.len() as i64;
    if n_valid == 0 {
        return empty_project_result(py);
    }

    let (u_keys_vec, u_colors_vec) = dedup_last_pixel_wins(&mut entries);
    let mut key_bytes = Vec::with_capacity(u_keys_vec.len() * 8);
    let mut color_bytes = Vec::with_capacity(u_colors_vec.len() * 3);
    for (k, rgb) in u_keys_vec.iter().zip(u_colors_vec.iter()) {
        key_bytes.extend_from_slice(&k.to_le_bytes());
        color_bytes.extend_from_slice(rgb);
    }

    let u_len = u_keys_vec.len();
    let np = numpy(py)?;
    let k_ba = PyByteArray::new(py, &key_bytes);
    let c_ba = PyByteArray::new(py, &color_bytes);
    let u_keys = np.call_method1("frombuffer", (k_ba, "int64"))?;
    let u_colors = np
        .call_method1("frombuffer", (c_ba, "uint8"))?
        .call_method1("reshape", ((u_len, 3usize),))?;

    Ok((u_keys.unbind(), u_colors.unbind(), n_valid))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
pub fn unpack_colored_cloud(
    py: Python<'_>,
    keys: &Bound<'_, PyAny>,
    colors: &Bound<'_, PyAny>,
    voxel_size: f64,
) -> PyResult<Py<PyAny>> {
    if keys.is_none() || colors.is_none() || !(voxel_size.is_finite() && voxel_size > 0.0) {
        return empty_cloud(py);
    }

    let k_ndim: usize = keys.getattr("ndim")?.extract()?;
    let c_ndim: usize = colors.getattr("ndim")?.extract()?;
    if k_ndim != 1 || c_ndim != 2 {
        return empty_cloud(py);
    }

    let k_shape: Vec<usize> = keys.getattr("shape")?.extract()?;
    let c_shape: Vec<usize> = colors.getattr("shape")?.extract()?;
    if c_shape[1] < 3 {
        return empty_cloud(py);
    }

    let n = k_shape[0].min(c_shape[0]);
    if n == 0 {
        return empty_cloud(py);
    }

    let k_sub = if k_shape[0] == n {
        keys.clone()
    } else {
        keys.get_item(PySlice::new(py, 0, n as isize, 1))?
    };
    let k_dtype: String = k_sub.getattr("dtype")?.getattr("str")?.extract()?;
    let k_bytes_obj = if k_dtype == "<i8" {
        k_sub.call_method0("tobytes")?
    } else {
        k_sub
            .call_method1("astype", ("int64",))?
            .call_method0("tobytes")?
    };
    let k_pb: Bound<'_, PyBytes> = k_bytes_obj.extract()?;
    let k_raw = k_pb.as_bytes();

    let c_sub = if c_shape[0] == n && c_shape[1] == 3 {
        colors.clone()
    } else {
        let s0 = PySlice::new(py, 0, n as isize, 1);
        let s1 = PySlice::new(py, 0, 3, 1);
        colors.get_item(PyTuple::new(py, &[&s0, &s1])?)?
    };
    let c_dtype: String = c_sub.getattr("dtype")?.getattr("str")?.extract()?;
    let c_bytes_obj = if c_dtype == "|u1" {
        c_sub.call_method0("tobytes")?
    } else {
        c_sub
            .call_method1("astype", ("uint8",))?
            .call_method0("tobytes")?
    };
    let c_pb: Bound<'_, PyBytes> = c_bytes_obj.extract()?;
    let c_raw = c_pb.as_bytes();

    if k_raw.len() < n * 8 || c_raw.len() < n * 3 {
        return empty_cloud(py);
    }

    let vs = voxel_size as f32;
    let mut out_bytes = Vec::with_capacity(n * 24);
    for (idx, k_chunk) in k_raw.chunks_exact(8).take(n).enumerate() {
        let k = i64::from_le_bytes([
            k_chunk[0], k_chunk[1], k_chunk[2], k_chunk[3], k_chunk[4], k_chunk[5], k_chunk[6],
            k_chunk[7],
        ]);
        let [x, y, z] = unpack_voxel_xyz(k, vs);
        let c_off = idx * 3;
        let r = c_raw[c_off] as f32;
        let g = c_raw[c_off + 1] as f32;
        let b = c_raw[c_off + 2] as f32;

        out_bytes.extend_from_slice(&x.to_le_bytes());
        out_bytes.extend_from_slice(&y.to_le_bytes());
        out_bytes.extend_from_slice(&z.to_le_bytes());
        out_bytes.extend_from_slice(&r.to_le_bytes());
        out_bytes.extend_from_slice(&g.to_le_bytes());
        out_bytes.extend_from_slice(&b.to_le_bytes());
    }

    let np = numpy(py)?;
    let ba = PyByteArray::new(py, &out_bytes);
    let arr = np
        .call_method1("frombuffer", (ba, "float32"))?
        .call_method1("reshape", ((n, 6usize),))?;
    Ok(arr.unbind())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pack_and_unpack_voxel_roundtrip_positive_and_negative() {
        let vs = 0.05;
        let key = pack_voxel_key(-0.12, 0.27, 1.03, vs).unwrap();
        let xyz = unpack_voxel_xyz(key, vs as f32);
        // floor(-0.12/0.05) = -3 -> (-3 + 0.5) * 0.05 = -0.125
        // floor(0.27/0.05)  =  5 -> (5 + 0.5) * 0.05  = 0.275
        // floor(1.03/0.05)  = 20 -> (20 + 0.5) * 0.05 = 1.025
        assert!((xyz[0] - (-0.125)).abs() < 1e-6);
        assert!((xyz[1] - 0.275).abs() < 1e-6);
        assert!((xyz[2] - 1.025).abs() < 1e-6);
    }

    #[test]
    fn pack_voxel_key_rejects_out_of_range() {
        assert!(pack_voxel_key(1e9, 0.0, 0.0, 0.05).is_none());
        assert!(pack_voxel_key(f64::NAN, 0.0, 0.0, 0.05).is_none());
    }

    #[test]
    fn dedup_last_pixel_wins_sorts_and_keeps_latest_rgb() {
        let mut entries = vec![
            (20, [1, 2, 3]),
            (10, [10, 20, 30]),
            (20, [4, 5, 6]),
            (10, [40, 50, 60]),
        ];
        let (keys, colors) = dedup_last_pixel_wins(&mut entries);
        assert_eq!(keys, vec![10, 20]);
        assert_eq!(colors, vec![[40, 50, 60], [4, 5, 6]]);
    }
}
