mod block_grid;
mod dufo;
mod exploration_edit;
mod grids;
mod no_go;
mod pcd;
pub(crate) mod rolling_occupancy;
mod semantic_occupancy;
mod spatial_chunks;
mod stairs;
mod surface;
mod voxel;

pub use block_grid::*;
pub use dufo::*;
pub use exploration_edit::*;
pub use grids::*;
pub use no_go::*;
pub use pcd::*;
pub use rolling_occupancy::*;
pub use semantic_occupancy::*;
pub use spatial_chunks::*;
pub use stairs::*;
pub use surface::*;
pub use voxel::*;

use std::cell::RefCell;
use std::ffi::c_char;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::slice;

use crate::common::{
    CloudSlice, LtMapBounds, LtMapPointXyz, MapError, LT_MAP_ERR_NULL_PTR, LT_MAP_ERR_PANIC,
    LT_MAP_OK,
};
use crate::LT_MAP_CORE_ABI_VERSION;

// ============================================================================
// Shared C ABI Types & Owned Buffer Handles
// ============================================================================

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapCloudView {
    pub point_count: usize,
    pub layout: u32,
    pub _pad: u32,
    pub interleaved: *const f32,
    pub interleaved_len: usize,
    pub x: *const f32,
    pub x_len: usize,
    pub y: *const f32,
    pub y_len: usize,
    pub z: *const f32,
    pub z_len: usize,
    pub precise_xyz: *const f64,
    pub precise_xyz_len: usize,
}

pub struct LtMapBytesHandle {
    pub(crate) data: Vec<u8>,
}

pub struct LtMapFloatVecHandle {
    pub(crate) data: Vec<f32>,
}

// ============================================================================
// Thread-Local Diagnostics & FFI Guard Utilities
// ============================================================================

thread_local! {
    static LAST_ERROR: RefCell<[u8; 512]> = const { RefCell::new([0u8; 512]) };
    static LAST_ERROR_CODE: RefCell<i32> = const { RefCell::new(LT_MAP_OK) };
}

pub(crate) fn set_last_error(code: i32, msg: &str) {
    LAST_ERROR_CODE.with(|c| *c.borrow_mut() = code);
    LAST_ERROR.with(|buf| {
        let mut arr = buf.borrow_mut();
        let bytes = msg.as_bytes();
        let n = bytes.len().min(arr.len() - 1);
        arr[..n].copy_from_slice(&bytes[..n]);
        arr[n] = 0;
    });
}

pub(crate) fn clear_last_error() {
    LAST_ERROR_CODE.with(|c| *c.borrow_mut() = LT_MAP_OK);
    LAST_ERROR.with(|buf| buf.borrow_mut()[0] = 0);
}

#[inline]
pub(crate) fn record_err(err: MapError) -> i32 {
    set_last_error(err.code, &err.message);
    err.code
}

#[inline]
pub(crate) fn ffi_guard<F: FnOnce() -> i32>(f: F) -> i32 {
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(rc) => rc,
        Err(_) => {
            set_last_error(LT_MAP_ERR_PANIC, "panic caught at lingtu_map_core_rs C ABI");
            LT_MAP_ERR_PANIC
        }
    }
}

#[inline]
pub(crate) fn ffi_ptr_guard<T, F: FnOnce() -> Result<*mut T, MapError>>(f: F) -> *mut T {
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(Ok(ptr)) => {
            clear_last_error();
            ptr
        }
        Ok(Err(err)) => {
            set_last_error(err.code, &err.message);
            std::ptr::null_mut()
        }
        Err(_) => {
            set_last_error(LT_MAP_ERR_PANIC, "panic caught at lingtu_map_core_rs C ABI");
            std::ptr::null_mut()
        }
    }
}

pub(crate) unsafe fn slice_from_raw_opt<'a, T>(
    ptr: *const T,
    len: usize,
) -> Result<&'a [T], MapError> {
    if len == 0 {
        return Ok(&[]);
    }
    if ptr.is_null() {
        return Err(MapError {
            code: LT_MAP_ERR_NULL_PTR,
            message: "null buffer pointer with non-zero length".to_string(),
        });
    }
    Ok(slice::from_raw_parts(ptr, len))
}

pub(crate) unsafe fn slice_mut_from_raw_opt<'a, T>(
    ptr: *mut T,
    len: usize,
) -> Result<&'a mut [T], MapError> {
    if len == 0 {
        return Ok(&mut []);
    }
    if ptr.is_null() {
        return Err(MapError {
            code: LT_MAP_ERR_NULL_PTR,
            message: "null mutable buffer pointer with non-zero length".to_string(),
        });
    }
    Ok(slice::from_raw_parts_mut(ptr, len))
}

pub(crate) unsafe fn str_from_raw<'a>(ptr: *const c_char, len: usize) -> Result<&'a str, MapError> {
    let bytes = slice_from_raw_opt(ptr as *const u8, len)?;
    std::str::from_utf8(bytes).map_err(|_| MapError::invalid_arg("input string is not valid UTF-8"))
}

pub(crate) unsafe fn cloud_slice_from_raw<'a>(
    view: &LtMapCloudView,
) -> Result<CloudSlice<'a>, MapError> {
    let interleaved = if view.interleaved.is_null() || view.interleaved_len == 0 {
        &[]
    } else {
        slice::from_raw_parts(view.interleaved, view.interleaved_len)
    };
    let x = if view.x.is_null() || view.x_len == 0 {
        &[]
    } else {
        slice::from_raw_parts(view.x, view.x_len)
    };
    let y = if view.y.is_null() || view.y_len == 0 {
        &[]
    } else {
        slice::from_raw_parts(view.y, view.y_len)
    };
    let z = if view.z.is_null() || view.z_len == 0 {
        &[]
    } else {
        slice::from_raw_parts(view.z, view.z_len)
    };
    let precise_xyz = if view.precise_xyz.is_null() {
        None
    } else {
        Some(slice::from_raw_parts(view.precise_xyz, view.precise_xyz_len))
    };
    Ok(CloudSlice {
        point_count: view.point_count,
        layout: view.layout,
        interleaved,
        x,
        y,
        z,
        precise_xyz,
    })
}

// ============================================================================
// ABI Version, Error Probes & Shared Struct Size Probes
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_map_core_abi_version() -> u32 {
    LT_MAP_CORE_ABI_VERSION
}

#[no_mangle]
pub extern "C" fn lt_map_last_error() -> *const c_char {
    LAST_ERROR.with(|buf| buf.borrow().as_ptr() as *const c_char)
}

#[no_mangle]
pub extern "C" fn lt_map_last_error_code() -> i32 {
    LAST_ERROR_CODE.with(|c| *c.borrow())
}

#[no_mangle]
pub extern "C" fn lt_map_clear_error() {
    let _ = catch_unwind(clear_last_error);
}

#[no_mangle]
pub extern "C" fn lt_map_point_xyz_size() -> usize {
    std::mem::size_of::<LtMapPointXyz>()
}

#[no_mangle]
pub extern "C" fn lt_map_bounds_size() -> usize {
    std::mem::size_of::<LtMapBounds>()
}

#[no_mangle]
pub extern "C" fn lt_map_cloud_view_size() -> usize {
    std::mem::size_of::<LtMapCloudView>()
}

// ============================================================================
// Owned Byte & Float Buffers
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_map_bytes_data(handle: *const LtMapBytesHandle) -> *const u8 {
    if handle.is_null() {
        return std::ptr::null();
    }
    unsafe { (*handle).data.as_ptr() }
}

#[no_mangle]
pub extern "C" fn lt_map_bytes_len(handle: *const LtMapBytesHandle) -> usize {
    if handle.is_null() {
        return 0;
    }
    unsafe { (*handle).data.len() }
}

#[no_mangle]
pub extern "C" fn lt_map_bytes_destroy(handle: *mut LtMapBytesHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_float_vec_data(handle: *const LtMapFloatVecHandle) -> *const f32 {
    if handle.is_null() {
        return std::ptr::null();
    }
    unsafe { (*handle).data.as_ptr() }
}

#[no_mangle]
pub extern "C" fn lt_map_float_vec_len(handle: *const LtMapFloatVecHandle) -> usize {
    if handle.is_null() {
        return 0;
    }
    unsafe { (*handle).data.len() }
}

#[no_mangle]
pub extern "C" fn lt_map_float_vec_destroy(handle: *mut LtMapFloatVecHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}
