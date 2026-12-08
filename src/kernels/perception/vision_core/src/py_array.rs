//! Shared safe NumPy array conversion helpers for PyO3 entry points.
//!
//! Uses CPython's buffer protocol (`PyBuffer` / `PyUntypedBuffer`) for fast,
//! `#![forbid(unsafe_code)]` reads without allocating temporary Python `bytes`
//! copies, and single-copy `PyByteArray::new_with` for output array creation.

use pyo3::buffer::{ElementType, PyBuffer, PyUntypedBuffer};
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

/// Zero-copy `PyBuffer<u8>` view for bool or uint8 mask arrays (no `.tobytes()`).
pub(crate) fn mask_u8_buffer(arr: &Bound<'_, PyAny>) -> PyResult<PyBuffer<u8>> {
    if let Ok(untyped) = PyUntypedBuffer::get(arr) {
        match ElementType::from_format(untyped.format()) {
            ElementType::UnsignedInteger { bytes: 1 } => {
                if let Ok(buf) = untyped.into_typed::<u8>() {
                    return Ok(buf);
                }
            }
            ElementType::Bool => {
                // NumPy bool view("uint8") shares the exact same memory with 0 bytes copied.
                if let Ok(view) = arr.call_method1("view", ("uint8",)) {
                    if let Ok(buf) = PyBuffer::<u8>::get(&view) {
                        return Ok(buf);
                    }
                }
            }
            _ => {}
        }
    }
    let bool_arr = arr.call_method1("astype", ("bool",))?;
    let view = bool_arr.call_method1("view", ("uint8",))?;
    PyBuffer::<u8>::get(&view)
}

pub(crate) fn read_f64_vec(arr: &Bound<'_, PyAny>) -> PyResult<Vec<f64>> {
    let py = arr.py();
    if let Ok(untyped) = PyUntypedBuffer::get(arr) {
        match ElementType::from_format(untyped.format()) {
            ElementType::Float { bytes: 8 } => {
                if let Ok(b) = untyped.into_typed::<f64>() {
                    return b.to_vec(py);
                }
            }
            ElementType::Float { bytes: 4 } => {
                if let Ok(b) = untyped.into_typed::<f32>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as f64).collect());
                }
            }
            ElementType::UnsignedInteger { bytes: 2 } => {
                if let Ok(b) = untyped.into_typed::<u16>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as f64).collect());
                }
            }
            ElementType::SignedInteger { bytes: 8 } => {
                if let Ok(b) = untyped.into_typed::<i64>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as f64).collect());
                }
            }
            ElementType::SignedInteger { bytes: 4 } => {
                if let Ok(b) = untyped.into_typed::<i32>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as f64).collect());
                }
            }
            ElementType::SignedInteger { bytes: 2 } => {
                if let Ok(b) = untyped.into_typed::<i16>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as f64).collect());
                }
            }
            ElementType::UnsignedInteger { bytes: 1 } => {
                if let Ok(b) = untyped.into_typed::<u8>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as f64).collect());
                }
            }
            ElementType::SignedInteger { bytes: 1 } => {
                if let Ok(b) = untyped.into_typed::<i8>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as f64).collect());
                }
            }
            _ => {}
        }
    }
    let b_obj = arr
        .call_method1("astype", ("float64",))?
        .call_method0("tobytes")?;
    let py_bytes: Bound<'_, PyBytes> = b_obj.extract()?;
    Ok(py_bytes
        .as_bytes()
        .chunks_exact(8)
        .map(|b| f64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]))
        .collect())
}

pub(crate) fn read_f32_vec(arr: &Bound<'_, PyAny>) -> PyResult<Vec<f32>> {
    let py = arr.py();
    if let Ok(untyped) = PyUntypedBuffer::get(arr) {
        match ElementType::from_format(untyped.format()) {
            ElementType::Float { bytes: 4 } => {
                if let Ok(b) = untyped.into_typed::<f32>() {
                    return b.to_vec(py);
                }
            }
            ElementType::UnsignedInteger { bytes: 2 } => {
                if let Ok(b) = untyped.into_typed::<u16>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as f32).collect());
                }
            }
            ElementType::Float { bytes: 8 } => {
                if let Ok(b) = untyped.into_typed::<f64>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as f32).collect());
                }
            }
            ElementType::SignedInteger { bytes: 4 } => {
                if let Ok(b) = untyped.into_typed::<i32>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as f32).collect());
                }
            }
            ElementType::UnsignedInteger { bytes: 1 } => {
                if let Ok(b) = untyped.into_typed::<u8>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as f32).collect());
                }
            }
            _ => {}
        }
    }
    let b_obj = arr
        .call_method1("astype", ("float32",))?
        .call_method0("tobytes")?;
    let pb: Bound<'_, PyBytes> = b_obj.extract()?;
    Ok(pb
        .as_bytes()
        .chunks_exact(4)
        .map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        .collect())
}

pub(crate) fn read_i32_vec(arr: &Bound<'_, PyAny>) -> PyResult<Vec<i32>> {
    let py = arr.py();
    if let Ok(untyped) = PyUntypedBuffer::get(arr) {
        match ElementType::from_format(untyped.format()) {
            ElementType::SignedInteger { bytes: 4 } => {
                if let Ok(b) = untyped.into_typed::<i32>() {
                    return b.to_vec(py);
                }
            }
            ElementType::SignedInteger { bytes: 8 } => {
                if let Ok(b) = untyped.into_typed::<i64>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as i32).collect());
                }
            }
            ElementType::SignedInteger { bytes: 2 } => {
                if let Ok(b) = untyped.into_typed::<i16>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as i32).collect());
                }
            }
            ElementType::UnsignedInteger { bytes: 2 } => {
                if let Ok(b) = untyped.into_typed::<u16>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as i32).collect());
                }
            }
            ElementType::UnsignedInteger { bytes: 1 } => {
                if let Ok(b) = untyped.into_typed::<u8>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as i32).collect());
                }
            }
            ElementType::SignedInteger { bytes: 1 } => {
                if let Ok(b) = untyped.into_typed::<i8>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as i32).collect());
                }
            }
            _ => {}
        }
    }
    let b_obj = arr
        .call_method1("astype", ("int32",))?
        .call_method0("tobytes")?;
    let pb: Bound<'_, PyBytes> = b_obj.extract()?;
    Ok(pb
        .as_bytes()
        .chunks_exact(4)
        .map(|b| i32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        .collect())
}

pub(crate) fn read_i64_vec(arr: &Bound<'_, PyAny>) -> PyResult<Vec<i64>> {
    let py = arr.py();
    if let Ok(untyped) = PyUntypedBuffer::get(arr) {
        match ElementType::from_format(untyped.format()) {
            ElementType::SignedInteger { bytes: 8 } => {
                if let Ok(b) = untyped.into_typed::<i64>() {
                    return b.to_vec(py);
                }
            }
            ElementType::SignedInteger { bytes: 4 } => {
                if let Ok(b) = untyped.into_typed::<i32>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as i64).collect());
                }
            }
            ElementType::UnsignedInteger { bytes: 4 } => {
                if let Ok(b) = untyped.into_typed::<u32>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as i64).collect());
                }
            }
            ElementType::SignedInteger { bytes: 2 } => {
                if let Ok(b) = untyped.into_typed::<i16>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as i64).collect());
                }
            }
            ElementType::UnsignedInteger { bytes: 2 } => {
                if let Ok(b) = untyped.into_typed::<u16>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as i64).collect());
                }
            }
            ElementType::UnsignedInteger { bytes: 1 } => {
                if let Ok(b) = untyped.into_typed::<u8>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as i64).collect());
                }
            }
            ElementType::SignedInteger { bytes: 1 } => {
                if let Ok(b) = untyped.into_typed::<i8>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as i64).collect());
                }
            }
            _ => {}
        }
    }
    let b_obj = arr
        .call_method1("astype", ("int64",))?
        .call_method0("tobytes")?;
    let pb: Bound<'_, PyBytes> = b_obj.extract()?;
    Ok(pb
        .as_bytes()
        .chunks_exact(8)
        .map(|b| i64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]))
        .collect())
}

pub(crate) fn read_u8_vec(arr: &Bound<'_, PyAny>) -> PyResult<Vec<u8>> {
    let py = arr.py();
    if let Ok(untyped) = PyUntypedBuffer::get(arr) {
        match ElementType::from_format(untyped.format()) {
            ElementType::UnsignedInteger { bytes: 1 } => {
                if let Ok(b) = untyped.into_typed::<u8>() {
                    return b.to_vec(py);
                }
            }
            ElementType::SignedInteger { bytes: 1 } => {
                if let Ok(b) = untyped.into_typed::<i8>() {
                    return Ok(b.to_vec(py)?.into_iter().map(|v| v as u8).collect());
                }
            }
            ElementType::Bool => {
                if let Ok(view) = arr.call_method1("view", ("uint8",)) {
                    if let Ok(b) = PyBuffer::<u8>::get(&view) {
                        return b.to_vec(py);
                    }
                }
            }
            _ => {}
        }
    }
    let b_obj = arr
        .call_method1("astype", ("uint8",))?
        .call_method0("tobytes")?;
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
    let ba = PyByteArray::new_with(py, data.len() * 8, |dst| {
        for (chunk, &v) in dst.chunks_exact_mut(8).zip(data.iter()) {
            chunk.copy_from_slice(&v.to_le_bytes());
        }
        Ok(())
    })?;
    let arr = np
        .call_method1("frombuffer", (ba, "float64"))?
        .call_method1("reshape", ((rows, cols),))?;
    Ok(arr.unbind())
}

pub(crate) fn make_f32_array1(py: Python<'_>, data: &[f32]) -> PyResult<Py<PyAny>> {
    let np = numpy(py)?;
    let ba = PyByteArray::new_with(py, data.len() * 4, |dst| {
        for (chunk, &v) in dst.chunks_exact_mut(4).zip(data.iter()) {
            chunk.copy_from_slice(&v.to_le_bytes());
        }
        Ok(())
    })?;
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
    let ba = PyByteArray::new_with(py, data.len() * 4, |dst| {
        for (chunk, &v) in dst.chunks_exact_mut(4).zip(data.iter()) {
            chunk.copy_from_slice(&v.to_le_bytes());
        }
        Ok(())
    })?;
    let arr = np
        .call_method1("frombuffer", (ba, "float32"))?
        .call_method1("reshape", ((rows, cols),))?;
    Ok(arr.unbind())
}

pub(crate) fn make_i64_array1(py: Python<'_>, data: &[i64]) -> PyResult<Py<PyAny>> {
    let np = numpy(py)?;
    let ba = PyByteArray::new_with(py, data.len() * 8, |dst| {
        for (chunk, &v) in dst.chunks_exact_mut(8).zip(data.iter()) {
            chunk.copy_from_slice(&v.to_le_bytes());
        }
        Ok(())
    })?;
    let arr = np.call_method1("frombuffer", (ba, "int64"))?;
    Ok(arr.unbind())
}

pub(crate) fn make_i32_array1(py: Python<'_>, data: &[i32]) -> PyResult<Py<PyAny>> {
    let np = numpy(py)?;
    let ba = PyByteArray::new_with(py, data.len() * 4, |dst| {
        for (chunk, &v) in dst.chunks_exact_mut(4).zip(data.iter()) {
            chunk.copy_from_slice(&v.to_le_bytes());
        }
        Ok(())
    })?;
    let arr = np.call_method1("frombuffer", (ba, "int32"))?;
    Ok(arr.unbind())
}

pub(crate) fn make_f64_array1(py: Python<'_>, data: &[f64]) -> PyResult<Py<PyAny>> {
    let np = numpy(py)?;
    let ba = PyByteArray::new_with(py, data.len() * 8, |dst| {
        for (chunk, &v) in dst.chunks_exact_mut(8).zip(data.iter()) {
            chunk.copy_from_slice(&v.to_le_bytes());
        }
        Ok(())
    })?;
    let arr = np.call_method1("frombuffer", (ba, "float64"))?;
    Ok(arr.unbind())
}

pub(crate) fn make_bool_array1(py: Python<'_>, data: &[bool]) -> PyResult<Py<PyAny>> {
    let np = numpy(py)?;
    let ba = PyByteArray::new_with(py, data.len(), |dst| {
        for (d, &b) in dst.iter_mut().zip(data.iter()) {
            *d = u8::from(b);
        }
        Ok(())
    })?;
    let arr = np.call_method1("frombuffer", (ba, "bool"))?;
    Ok(arr.unbind())
}

pub(crate) fn make_u8_array_shape(
    py: Python<'_>,
    shape: &[usize],
    data: &[u8],
) -> PyResult<Py<PyAny>> {
    let np = numpy(py)?;
    let ba = PyByteArray::new(py, data);
    let shape_tuple = PyTuple::new(py, shape)?;
    let arr = np
        .call_method1("frombuffer", (ba, "uint8"))?
        .call_method1("reshape", (shape_tuple,))?;
    Ok(arr.unbind())
}

pub(crate) fn make_f32_array4(
    py: Python<'_>,
    d0: usize,
    d1: usize,
    d2: usize,
    d3: usize,
    data: &[f32],
) -> PyResult<Py<PyAny>> {
    let np = numpy(py)?;
    let ba = PyByteArray::new_with(py, data.len() * 4, |dst| {
        for (chunk, &v) in dst.chunks_exact_mut(4).zip(data.iter()) {
            chunk.copy_from_slice(&v.to_le_bytes());
        }
        Ok(())
    })?;
    let arr = np
        .call_method1("frombuffer", (ba, "float32"))?
        .call_method1("reshape", ((d0, d1, d2, d3),))?;
    Ok(arr.unbind())
}
