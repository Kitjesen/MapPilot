use std::ffi::c_char;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::Path;

use crate::common::{LtMapPointXyz, MapError, LT_MAP_OK};
use crate::ffi::{
    clear_last_error, ffi_guard, ffi_ptr_guard, record_err, slice_from_raw_opt, str_from_raw,
    LtMapBytesHandle,
};
use crate::pcd::{self, LtMapPcdFilterOptions, PcdSampledOutput};

pub struct LtMapPcdPointsHandle {
    output: PcdSampledOutput,
}

#[no_mangle]
pub extern "C" fn lt_map_pcd_filter_options_size() -> usize {
    std::mem::size_of::<LtMapPcdFilterOptions>()
}

#[no_mangle]
pub extern "C" fn lt_map_pcd_load_file(
    path_utf8: *const c_char,
    path_len: usize,
) -> *mut LtMapPcdPointsHandle {
    ffi_ptr_guard(|| {
        let p = unsafe { str_from_raw(path_utf8, path_len)? };
        let points = pcd::load_pcd_file(Path::new(p))?;
        let total = points.len() as u64;
        Ok(Box::into_raw(Box::new(LtMapPcdPointsHandle {
            output: PcdSampledOutput {
                total_points: total,
                stride: 1,
                points,
            },
        })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_pcd_load_sampled_file(
    path_utf8: *const c_char,
    path_len: usize,
    max_points: u64,
) -> *mut LtMapPcdPointsHandle {
    ffi_ptr_guard(|| {
        let p = unsafe { str_from_raw(path_utf8, path_len)? };
        let output = pcd::load_pcd_sampled_file(Path::new(p), max_points)?;
        Ok(Box::into_raw(Box::new(LtMapPcdPointsHandle { output })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_pcd_parse_bytes(
    bytes: *const u8,
    len: usize,
) -> *mut LtMapPcdPointsHandle {
    ffi_ptr_guard(|| {
        let data = unsafe { slice_from_raw_opt(bytes, len)? };
        let points = pcd::parse_pcd_bytes(data)?;
        let total = points.len() as u64;
        Ok(Box::into_raw(Box::new(LtMapPcdPointsHandle {
            output: PcdSampledOutput {
                total_points: total,
                stride: 1,
                points,
            },
        })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_pcd_validate_file(
    path_utf8: *const c_char,
    path_len: usize,
) -> i32 {
    ffi_guard(|| {
        let p = match unsafe { str_from_raw(path_utf8, path_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        match pcd::validate_pcd_file(Path::new(p)) {
            Ok(()) => {
                clear_last_error();
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_pcd_read_point_count_file(
    path_utf8: *const c_char,
    path_len: usize,
    point_count_out: *mut u64,
) -> i32 {
    ffi_guard(|| {
        if point_count_out.is_null() {
            return record_err(MapError::invalid_arg("point_count output is null"));
        }
        let p = match unsafe { str_from_raw(path_utf8, path_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        match pcd::read_pcd_declared_point_count(Path::new(p)) {
            Ok(count) => {
                unsafe { *point_count_out = count };
                clear_last_error();
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_pcd_write_binary_file(
    path_utf8: *const c_char,
    path_len: usize,
    points: *const LtMapPointXyz,
    point_count: usize,
) -> i32 {
    ffi_guard(|| {
        let p = match unsafe { str_from_raw(path_utf8, path_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let pts = match unsafe { slice_from_raw_opt(points, point_count) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        match pcd::write_binary_xyz_pcd_file(Path::new(p), pts) {
            Ok(()) => {
                clear_last_error();
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_pcd_encode_binary(
    points: *const LtMapPointXyz,
    point_count: usize,
) -> *mut LtMapBytesHandle {
    ffi_ptr_guard(|| {
        let pts = unsafe { slice_from_raw_opt(points, point_count)? };
        let data = pcd::encode_binary_xyz_pcd(pts);
        Ok(Box::into_raw(Box::new(LtMapBytesHandle { data })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_pcd_filter_points(
    points: *const LtMapPointXyz,
    point_count: usize,
    options: *const LtMapPcdFilterOptions,
) -> *mut LtMapPcdPointsHandle {
    ffi_ptr_guard(|| {
        let pts = unsafe { slice_from_raw_opt(points, point_count)? };
        let opts = if options.is_null() {
            LtMapPcdFilterOptions::default()
        } else {
            unsafe { *options }
        };
        let out = pcd::filter_pcd_points(pts, &opts);
        let total = out.len() as u64;
        Ok(Box::into_raw(Box::new(LtMapPcdPointsHandle {
            output: PcdSampledOutput {
                total_points: total,
                stride: 1,
                points: out,
            },
        })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_pcd_points_data(handle: *const LtMapPcdPointsHandle) -> *const LtMapPointXyz {
    if handle.is_null() {
        return std::ptr::null();
    }
    unsafe { (*handle).output.points.as_ptr() }
}

#[no_mangle]
pub extern "C" fn lt_map_pcd_points_len(handle: *const LtMapPcdPointsHandle) -> usize {
    if handle.is_null() {
        return 0;
    }
    unsafe { (*handle).output.points.len() }
}

#[no_mangle]
pub extern "C" fn lt_map_pcd_points_total(handle: *const LtMapPcdPointsHandle) -> u64 {
    if handle.is_null() {
        return 0;
    }
    unsafe { (*handle).output.total_points }
}

#[no_mangle]
pub extern "C" fn lt_map_pcd_points_stride(handle: *const LtMapPcdPointsHandle) -> u64 {
    if handle.is_null() {
        return 1;
    }
    unsafe { (*handle).output.stride }
}

#[no_mangle]
pub extern "C" fn lt_map_pcd_points_destroy(handle: *mut LtMapPcdPointsHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}
