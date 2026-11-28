use std::ffi::{c_char, CStr};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::Path;
use std::slice;

use crate::{
    chunk_store, ffi_guard, set_last_error, ChunkStore, LtSlamChunkPoint, LtSlamChunkStoreHandle,
    LtSlamMapMetadata, LT_SLAM_ERR_CAPACITY, LT_SLAM_ERR_INVALID_ARG, LT_SLAM_ERR_NULL_PTR,
    LT_SLAM_OK,
};

pub const LT_SLAM_ERR_IO: i32 = -5;
pub const LT_SLAM_ERR_EMPTY: i32 = -6;

unsafe fn cstr_to_path<'a>(ptr: *const c_char) -> Option<&'a Path> {
    if ptr.is_null() {
        return None;
    }
    CStr::from_ptr(ptr).to_str().ok().map(Path::new)
}

#[no_mangle]
pub extern "C" fn lt_slam_chunk_store_create(max_cached_tiles: usize) -> *mut LtSlamChunkStoreHandle {
    match catch_unwind(|| {
        Box::into_raw(Box::new(LtSlamChunkStoreHandle {
            inner: ChunkStore::new(max_cached_tiles),
        }))
    }) {
        Ok(ptr) => ptr,
        Err(_) => std::ptr::null_mut(),
    }
}

#[no_mangle]
/// # Safety
/// `handle` must be null or returned by `lt_slam_chunk_store_create`.
pub unsafe extern "C" fn lt_slam_chunk_store_destroy(handle: *mut LtSlamChunkStoreHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// `points` must reference `count` valid `LtSlamChunkPoint` entries when `count > 0`.
pub unsafe extern "C" fn lt_slam_compute_cloud_bounds(
    points: *const LtSlamChunkPoint,
    count: usize,
    meta_out: *mut LtSlamMapMetadata,
) -> i32 {
    ffi_guard(|| {
        if meta_out.is_null() || (count > 0 && points.is_null()) {
            return LT_SLAM_ERR_NULL_PTR;
        }
        let pts = if count == 0 {
            &[]
        } else {
            slice::from_raw_parts(points, count)
        };
        *meta_out = chunk_store::compute_cloud_bounds(pts);
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `pcd_path_utf8`, and `meta_out` must be valid pointers.
/// Returns `1` on warm manifest hit, `0` on miss, or `< 0` on error.
pub unsafe extern "C" fn lt_slam_chunk_store_open_manifest(
    handle: *mut LtSlamChunkStoreHandle,
    pcd_path_utf8: *const c_char,
    chunk_size_m: f32,
    min_points_for_chunking: usize,
    meta_out: *mut LtSlamMapMetadata,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_mut() else {
            return LT_SLAM_ERR_NULL_PTR;
        };
        if meta_out.is_null() {
            return LT_SLAM_ERR_NULL_PTR;
        }
        let Some(path) = cstr_to_path(pcd_path_utf8) else {
            return LT_SLAM_ERR_INVALID_ARG;
        };
        match h.inner.try_open_manifest(path, chunk_size_m, min_points_for_chunking) {
            Ok(Some(meta)) => {
                *meta_out = meta;
                1
            }
            Ok(None) => 0,
            Err(msg) => {
                set_last_error(msg);
                LT_SLAM_ERR_IO
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `pcd_path_utf8`, `meta_out`, and `chunked_out` must be valid pointers.
/// `points` must point to `count` valid `LtSlamChunkPoint` entries when `count > 0`.
pub unsafe extern "C" fn lt_slam_chunk_store_build_from_points(
    handle: *mut LtSlamChunkStoreHandle,
    pcd_path_utf8: *const c_char,
    points: *const LtSlamChunkPoint,
    count: usize,
    chunk_size_m: f32,
    min_points_for_chunking: usize,
    meta_out: *mut LtSlamMapMetadata,
    chunked_out: *mut u8,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_mut() else {
            return LT_SLAM_ERR_NULL_PTR;
        };
        if meta_out.is_null() || chunked_out.is_null() || (count > 0 && points.is_null()) {
            return LT_SLAM_ERR_NULL_PTR;
        }
        let Some(path) = cstr_to_path(pcd_path_utf8) else {
            return LT_SLAM_ERR_INVALID_ARG;
        };
        let pts = if count == 0 {
            &[]
        } else {
            slice::from_raw_parts(points, count)
        };
        match h
            .inner
            .build_from_points(path, pts, chunk_size_m, min_points_for_chunking)
        {
            Ok((meta, chunked)) => {
                *meta_out = meta;
                *chunked_out = u8::from(chunked);
                LT_SLAM_OK
            }
            Err(msg) => {
                set_last_error(msg);
                LT_SLAM_ERR_EMPTY
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid `LtSlamChunkStoreHandle`.
pub unsafe extern "C" fn lt_slam_chunk_store_estimate_radius(
    handle: *const LtSlamChunkStoreHandle,
    center_x: f64,
    center_y: f64,
    radius_m: f64,
) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle
            .as_ref()
            .map_or(0, |h| h.inner.estimate_radius_points(center_x, center_y, radius_m))
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `handle` and `count_out` must be valid pointers; `points_out` must hold `capacity` entries when `capacity > 0`.
pub unsafe extern "C" fn lt_slam_chunk_store_load_radius(
    handle: *const LtSlamChunkStoreHandle,
    center_x: f64,
    center_y: f64,
    radius_m: f64,
    points_out: *mut LtSlamChunkPoint,
    capacity: usize,
    count_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            return LT_SLAM_ERR_NULL_PTR;
        };
        if count_out.is_null() || (capacity > 0 && points_out.is_null()) {
            return LT_SLAM_ERR_NULL_PTR;
        }
        let dst = if capacity == 0 {
            &mut []
        } else {
            slice::from_raw_parts_mut(points_out, capacity)
        };
        match h.inner.load_radius(center_x, center_y, radius_m, dst) {
            Ok(written) => {
                *count_out = written;
                LT_SLAM_OK
            }
            Err(needed) => {
                *count_out = needed;
                LT_SLAM_ERR_CAPACITY
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `out_x`, and `out_y` must be valid pointers. Returns `1` if found, `0` otherwise.
pub unsafe extern "C" fn lt_slam_chunk_store_nearest_tile_center(
    handle: *const LtSlamChunkStoreHandle,
    x: f64,
    y: f64,
    out_x: *mut f64,
    out_y: *mut f64,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            return LT_SLAM_ERR_NULL_PTR;
        };
        if out_x.is_null() || out_y.is_null() {
            return LT_SLAM_ERR_NULL_PTR;
        }
        match h.inner.nearest_tile_center(x, y) {
            Some((tx, ty)) => {
                *out_x = tx;
                *out_y = ty;
                1
            }
            None => 0,
        }
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be valid; any output pointer may be null if unused.
pub unsafe extern "C" fn lt_slam_chunk_store_stats(
    handle: *const LtSlamChunkStoreHandle,
    is_open_out: *mut u8,
    chunk_size_out: *mut f32,
    total_tiles_out: *mut usize,
    cached_tiles_out: *mut usize,
    meta_out: *mut LtSlamMapMetadata,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            return LT_SLAM_ERR_NULL_PTR;
        };
        if !is_open_out.is_null() {
            *is_open_out = u8::from(h.inner.is_open());
        }
        if !chunk_size_out.is_null() {
            *chunk_size_out = h.inner.chunk_size_m();
        }
        if !total_tiles_out.is_null() {
            *total_tiles_out = h.inner.total_tile_count();
        }
        if !cached_tiles_out.is_null() {
            *cached_tiles_out = h.inner.cached_tile_count();
        }
        if !meta_out.is_null() {
            *meta_out = h.inner.metadata();
        }
        LT_SLAM_OK
    })
}
