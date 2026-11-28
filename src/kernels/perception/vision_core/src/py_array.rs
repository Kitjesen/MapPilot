//! Shared safe NumPy array conversion helpers for PyO3 entry points.

use pyo3::prelude::*;
use pyo3::sync::PyOnceLock;
use pyo3::types::{PyByteArray, PyBytes, PySlice, PyTuple};

static NUMPY_MOD: PyOnceLock<Py<PyModule>> = PyOnceLock::new();

pub(crate) fn numpy<'py>(py: Python<'py>) -> PyResult<&'py Bound<'py, PyModule>> {
    let m = NUMPY_MOD.get_or_try_init(py, || py.import("numpy").map(Bound::unbind))?;
    Ok(m.bind(py))
}

pub(crate) fn ensure_array<'py>(
    py: Python<'py>,
    obj: &Bound<'py, PyAny>,
) -> PyResult<Bound<'py, PyAny>> {
    if obj.hasattr("__array_interface__")? {
        Ok(obj.clone())
    } else {
        numpy(py)?.call_method1("asarray", (obj,))
    }
}

pub(crate) fn slice_2d<'py>(
    py: Python<'py>,
    arr: &Bound<'py, PyAny>,
    y1: usize,
    y2: usize,
    x1: usize,
    x2: usize,
) -> PyResult<Bound<'py, PyAny>> {
    let sy = PySlice::new(py, y1 as isize, y2 as isize, 1);
    let sx = PySlice::new(py, x1 as isize, x2 as isize, 1);
    let idx = PyTuple::new(py, &[sy, sx])?;
    arr.get_item(idx)
}

pub(crate) fn read_f64_vec(arr: &Bound<'_, PyAny>) -> PyResult<Vec<f64>> {
    let dtype_str: String = arr.getattr("dtype")?.getattr("str")?.extract()?;
    let b_obj = match dtype_str.as_str() {
        "<u2" | "<f4" | "<f8" | "<i4" | "<i8" | "<i2" | "|u1" | "|i1" => {
            arr.call_method0("tobytes")?
        }
        _ => arr
            .call_method1("astype", ("float64",))?
            .call_method0("tobytes")?,
    };
    let py_bytes: Bound<'_, PyBytes> = b_obj.extract()?;
    let raw = py_bytes.as_bytes();
    let out = match dtype_str.as_str() {
        "<u2" => raw
            .chunks_exact(2)
            .map(|b| u16::from_le_bytes([b[0], b[1]]) as f64)
            .collect(),
        "<f4" => raw
            .chunks_exact(4)
            .map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64)
            .collect(),
        "<f8" => raw
            .chunks_exact(8)
            .map(|b| f64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]))
            .collect(),
        "<i4" => raw
            .chunks_exact(4)
            .map(|b| i32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64)
            .collect(),
        "<i8" => raw
            .chunks_exact(8)
            .map(|b| i64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]) as f64)
            .collect(),
        "<i2" => raw
            .chunks_exact(2)
            .map(|b| i16::from_le_bytes([b[0], b[1]]) as f64)
            .collect(),
        "|u1" => raw.iter().map(|&b| b as f64).collect(),
        "|i1" => raw.iter().map(|&b| (b as i8) as f64).collect(),
        _ => raw
            .chunks_exact(8)
            .map(|b| f64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]))
            .collect(),
    };
    Ok(out)
}

pub(crate) fn read_f32_vec(arr: &Bound<'_, PyAny>) -> PyResult<Vec<f32>> {
    let dtype_str: String = arr.getattr("dtype")?.getattr("str")?.extract()?;
    let b_obj = match dtype_str.as_str() {
        "<f4" => arr.call_method0("tobytes")?,
        _ => arr
            .call_method1("astype", ("float32",))?
            .call_method0("tobytes")?,
    };
    let pb: Bound<'_, PyBytes> = b_obj.extract()?;
    let raw = pb.as_bytes();
    Ok(raw
        .chunks_exact(4)
        .map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        .collect())
}

pub(crate) fn read_i32_vec(arr: &Bound<'_, PyAny>) -> PyResult<Vec<i32>> {
    let dtype_str: String = arr.getattr("dtype")?.getattr("str")?.extract()?;
    let b_obj = match dtype_str.as_str() {
        "<i4" | "<i8" | "<i2" | "|i1" | "|u1" | "<u2" => arr.call_method0("tobytes")?,
        _ => arr
            .call_method1("astype", ("int32",))?
            .call_method0("tobytes")?,
    };
    let pb: Bound<'_, PyBytes> = b_obj.extract()?;
    let raw = pb.as_bytes();
    let out = match dtype_str.as_str() {
        "<i4" => raw
            .chunks_exact(4)
            .map(|b| i32::from_le_bytes([b[0], b[1], b[2], b[3]]))
            .collect(),
        "<i8" => raw
            .chunks_exact(8)
            .map(|b| i64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]) as i32)
            .collect(),
        "<i2" => raw
            .chunks_exact(2)
            .map(|b| i16::from_le_bytes([b[0], b[1]]) as i32)
            .collect(),
        "|i1" => raw.iter().map(|&b| (b as i8) as i32).collect(),
        "|u1" => raw.iter().map(|&b| b as i32).collect(),
        "<u2" => raw
            .chunks_exact(2)
            .map(|b| u16::from_le_bytes([b[0], b[1]]) as i32)
            .collect(),
        _ => raw
            .chunks_exact(4)
            .map(|b| i32::from_le_bytes([b[0], b[1], b[2], b[3]]))
            .collect(),
    };
    Ok(out)
}

pub(crate) fn read_i64_vec(arr: &Bound<'_, PyAny>) -> PyResult<Vec<i64>> {
    let dtype_str: String = arr.getattr("dtype")?.getattr("str")?.extract()?;
    let b_obj = match dtype_str.as_str() {
        "<i8" | "<i4" | "<i2" | "|i1" | "|u1" | "<u2" | "<u4" => arr.call_method0("tobytes")?,
        _ => arr
            .call_method1("astype", ("int64",))?
            .call_method0("tobytes")?,
    };
    let pb: Bound<'_, PyBytes> = b_obj.extract()?;
    let raw = pb.as_bytes();
    let out = match dtype_str.as_str() {
        "<i8" => raw
            .chunks_exact(8)
            .map(|b| i64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]))
            .collect(),
        "<i4" => raw
            .chunks_exact(4)
            .map(|b| i32::from_le_bytes([b[0], b[1], b[2], b[3]]) as i64)
            .collect(),
        "<i2" => raw
            .chunks_exact(2)
            .map(|b| i16::from_le_bytes([b[0], b[1]]) as i64)
            .collect(),
        "|i1" => raw.iter().map(|&b| (b as i8) as i64).collect(),
        "|u1" => raw.iter().map(|&b| b as i64).collect(),
        "<u2" => raw
            .chunks_exact(2)
            .map(|b| u16::from_le_bytes([b[0], b[1]]) as i64)
            .collect(),
        "<u4" => raw
            .chunks_exact(4)
            .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as i64)
            .collect(),
        _ => raw
            .chunks_exact(8)
            .map(|b| i64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]))
            .collect(),
    };
    Ok(out)
}

pub(crate) fn read_u8_vec(arr: &Bound<'_, PyAny>) -> PyResult<Vec<u8>> {
    let dtype_str: String = arr.getattr("dtype")?.getattr("str")?.extract()?;
    let b_obj = match dtype_str.as_str() {
        "|u1" | "|b1" | "|i1" => arr.call_method0("tobytes")?,
        _ => arr
            .call_method1("astype", ("uint8",))?
            .call_method0("tobytes")?,
    };
    let pb: Bound<'_, PyBytes> = b_obj.extract()?;
    Ok(pb.as_bytes().to_vec())
}

pub(crate) fn make_f64_array2(
    py: Python<'_>,
    rows: usize,
    cols: usize,
    data: &[f64],
) -> PyResult<Py<PyAny>> {
    let np = numpy(py)?;
    let mut raw = Vec::with_capacity(data.len() * 8);
    for &v in data {
        raw.extend_from_slice(&v.to_le_bytes());
    }
    let ba = PyByteArray::new(py, &raw);
    let arr = np
        .call_method1("frombuffer", (ba, "float64"))?
        .call_method1("reshape", ((rows, cols),))?;
    Ok(arr.unbind())
}

pub(crate) fn make_f32_array1(py: Python<'_>, data: &[f32]) -> PyResult<Py<PyAny>> {
    let np = numpy(py)?;
    let mut raw = Vec::with_capacity(data.len() * 4);
    for &v in data {
        raw.extend_from_slice(&v.to_le_bytes());
    }
    let ba = PyByteArray::new(py, &raw);
    let arr = np.call_method1("frombuffer", (ba, "float32"))?;
    Ok(arr.unbind())
}

pub(crate) fn make_f32_array2(
    py: Python<'_>,
    rows: usize,
    cols: usize,
    data: &[f32],
) -> PyResult<Py<PyAny>> {
    let np = numpy(py)?;
    let mut raw = Vec::with_capacity(data.len() * 4);
    for &v in data {
        raw.extend_from_slice(&v.to_le_bytes());
    }
    let ba = PyByteArray::new(py, &raw);
    let arr = np
        .call_method1("frombuffer", (ba, "float32"))?
        .call_method1("reshape", ((rows, cols),))?;
    Ok(arr.unbind())
}

pub(crate) fn make_i64_array1(py: Python<'_>, data: &[i64]) -> PyResult<Py<PyAny>> {
    let np = numpy(py)?;
    let mut raw = Vec::with_capacity(data.len() * 8);
    for &v in data {
        raw.extend_from_slice(&v.to_le_bytes());
    }
    let ba = PyByteArray::new(py, &raw);
    let arr = np.call_method1("frombuffer", (ba, "int64"))?;
    Ok(arr.unbind())
}

pub(crate) fn make_i32_array1(py: Python<'_>, data: &[i32]) -> PyResult<Py<PyAny>> {
    let np = numpy(py)?;
    let mut raw = Vec::with_capacity(data.len() * 4);
    for &v in data {
        raw.extend_from_slice(&v.to_le_bytes());
    }
    let ba = PyByteArray::new(py, &raw);
    let arr = np.call_method1("frombuffer", (ba, "int32"))?;
    Ok(arr.unbind())
}
