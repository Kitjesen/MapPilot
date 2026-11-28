use std::ffi::c_char;
use std::panic::{catch_unwind, AssertUnwindSafe};

use crate::common::{LtMapPointXyz, MapError, LT_MAP_ERR_NULL_PTR, LT_MAP_OK};
use crate::ffi::{
    clear_last_error, ffi_guard, ffi_ptr_guard, record_err, set_last_error, slice_from_raw_opt,
    str_from_raw, LtMapBytesHandle,
};
use crate::surface::{
    LtMapSurfaceBuildOptions, LtMapSurfaceCell, LtMapSurfacePreviewOptions, LtMapSurfaceStats,
    LtMapSurfaceVoxelSpan, SurfaceIndex,
};

pub struct LtMapSurfaceIndexHandle {
    inner: SurfaceIndex,
}

pub struct LtMapSurfaceCellVecHandle {
    cells: Vec<LtMapSurfaceCell>,
}

#[no_mangle]
pub extern "C" fn lt_map_surface_cell_size() -> usize {
    std::mem::size_of::<LtMapSurfaceCell>()
}

#[no_mangle]
pub extern "C" fn lt_map_surface_voxel_span_size() -> usize {
    std::mem::size_of::<LtMapSurfaceVoxelSpan>()
}

#[no_mangle]
pub extern "C" fn lt_map_surface_build_options_size() -> usize {
    std::mem::size_of::<LtMapSurfaceBuildOptions>()
}

#[no_mangle]
pub extern "C" fn lt_map_surface_stats_size() -> usize {
    std::mem::size_of::<LtMapSurfaceStats>()
}

#[no_mangle]
pub extern "C" fn lt_map_surface_preview_options_size() -> usize {
    std::mem::size_of::<LtMapSurfacePreviewOptions>()
}

#[no_mangle]
pub extern "C" fn lt_map_surface_build_from_points(
    points: *const LtMapPointXyz,
    point_count: usize,
    options: *const LtMapSurfaceBuildOptions,
) -> *mut LtMapSurfaceIndexHandle {
    ffi_ptr_guard(|| {
        if options.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null surface build options pointer".to_string(),
            });
        }
        let pts = unsafe { slice_from_raw_opt(points, point_count)? };
        let opts = unsafe { &*options };
        let inner = SurfaceIndex::build_from_points(pts, opts)?;
        Ok(Box::into_raw(Box::new(LtMapSurfaceIndexHandle { inner })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_surface_build_from_voxels(
    occupied_spans: *const LtMapSurfaceVoxelSpan,
    occupied_span_count: usize,
    free_spans: *const LtMapSurfaceVoxelSpan,
    free_span_count: usize,
    options: *const LtMapSurfaceBuildOptions,
) -> *mut LtMapSurfaceIndexHandle {
    ffi_ptr_guard(|| {
        if options.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null surface build options pointer".to_string(),
            });
        }
        let occ = unsafe { slice_from_raw_opt(occupied_spans, occupied_span_count)? };
        let free = unsafe { slice_from_raw_opt(free_spans, free_span_count)? };
        let opts = unsafe { &*options };
        let inner = SurfaceIndex::build_from_voxels(occ, free, opts)?;
        Ok(Box::into_raw(Box::new(LtMapSurfaceIndexHandle { inner })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_surface_destroy(handle: *mut LtMapSurfaceIndexHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_surface_stats(
    handle: *const LtMapSurfaceIndexHandle,
    out: *mut LtMapSurfaceStats,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || out.is_null() {
            set_last_error(LT_MAP_ERR_NULL_PTR, "null pointer in lt_map_surface_stats");
            return LT_MAP_ERR_NULL_PTR;
        }
        unsafe { *out = (*handle).inner.stats() };
        clear_last_error();
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_surface_below(
    handle: *const LtMapSurfaceIndexHandle,
    x: i32,
    y: i32,
    z: i32,
    z_out: *mut i32,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            set_last_error(LT_MAP_ERR_NULL_PTR, "null surface handle");
            return LT_MAP_ERR_NULL_PTR;
        }
        match unsafe { (*handle).inner.below(x, y, z) } {
            Some(found) => {
                if !z_out.is_null() {
                    unsafe { *z_out = found };
                }
                1
            }
            None => 0,
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_surface_occupied(
    handle: *const LtMapSurfaceIndexHandle,
    x: i32,
    y: i32,
    min_z: i32,
    max_z: i32,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            set_last_error(LT_MAP_ERR_NULL_PTR, "null surface handle");
            return LT_MAP_ERR_NULL_PTR;
        }
        i32::from(unsafe { (*handle).inner.occupied(x, y, min_z, max_z) })
    })
}

#[no_mangle]
pub extern "C" fn lt_map_surface_inferred(
    handle: *const LtMapSurfaceIndexHandle,
    x: i32,
    y: i32,
    min_z: i32,
    max_z: i32,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            set_last_error(LT_MAP_ERR_NULL_PTR, "null surface handle");
            return LT_MAP_ERR_NULL_PTR;
        }
        i32::from(unsafe { (*handle).inner.inferred(x, y, min_z, max_z) })
    })
}

#[no_mangle]
pub extern "C" fn lt_map_surface_region_occupied(
    handle: *const LtMapSurfaceIndexHandle,
    min_x: i32,
    min_y: i32,
    max_x: i32,
    max_y: i32,
    min_z: i32,
    max_z: i32,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            set_last_error(LT_MAP_ERR_NULL_PTR, "null surface handle");
            return LT_MAP_ERR_NULL_PTR;
        }
        i32::from(unsafe {
            (*handle)
                .inner
                .region_occupied(min_x, min_y, max_x, max_y, min_z, max_z)
        })
    })
}

#[no_mangle]
pub extern "C" fn lt_map_surface_height(
    handle: *const LtMapSurfaceIndexHandle,
    expected_xyz: *const f64,
    tolerance: f64,
    height_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || expected_xyz.is_null() {
            set_last_error(LT_MAP_ERR_NULL_PTR, "null pointer in lt_map_surface_height");
            return LT_MAP_ERR_NULL_PTR;
        }
        let expected = unsafe { [*expected_xyz, *expected_xyz.add(1), *expected_xyz.add(2)] };
        match unsafe { (*handle).inner.height(expected, tolerance) } {
            Ok(Some(h)) => {
                if !height_out.is_null() {
                    unsafe { *height_out = h };
                }
                1
            }
            Ok(None) => 0,
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_surface_surfaces(
    handle: *const LtMapSurfaceIndexHandle,
    headroom: f64,
) -> *mut LtMapSurfaceCellVecHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null surface handle".to_string(),
            });
        }
        let cells = unsafe { (*handle).inner.surfaces(headroom)? };
        Ok(Box::into_raw(Box::new(LtMapSurfaceCellVecHandle { cells })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_surface_inferred_points(
    handle: *const LtMapSurfaceIndexHandle,
) -> *mut LtMapSurfaceCellVecHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null surface handle".to_string(),
            });
        }
        let cells = unsafe { (*handle).inner.inferred_points() };
        Ok(Box::into_raw(Box::new(LtMapSurfaceCellVecHandle { cells })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_surface_cell_vec_data(
    handle: *const LtMapSurfaceCellVecHandle,
) -> *const LtMapSurfaceCell {
    if handle.is_null() {
        return std::ptr::null();
    }
    unsafe { (*handle).cells.as_ptr() }
}

#[no_mangle]
pub extern "C" fn lt_map_surface_cell_vec_len(handle: *const LtMapSurfaceCellVecHandle) -> usize {
    if handle.is_null() {
        return 0;
    }
    unsafe { (*handle).cells.len() }
}

#[no_mangle]
pub extern "C" fn lt_map_surface_cell_vec_destroy(handle: *mut LtMapSurfaceCellVecHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_surface_encode_binary(
    handle: *const LtMapSurfaceIndexHandle,
) -> *mut LtMapBytesHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null surface handle".to_string(),
            });
        }
        let data = unsafe { (*handle).inner.encode_binary() };
        Ok(Box::into_raw(Box::new(LtMapBytesHandle { data })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_surface_decode_binary(
    bytes: *const u8,
    len: usize,
) -> *mut LtMapSurfaceIndexHandle {
    ffi_ptr_guard(|| {
        let data = unsafe { slice_from_raw_opt(bytes, len)? };
        let inner = SurfaceIndex::decode_binary(data)?;
        Ok(Box::into_raw(Box::new(LtMapSurfaceIndexHandle { inner })))
    })
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn lt_map_surface_preview_json(
    handle: *const LtMapSurfaceIndexHandle,
    map_id: *const c_char,
    map_id_len: usize,
    source: *const c_char,
    source_len: usize,
    frame_id: *const c_char,
    frame_id_len: usize,
    options: *const LtMapSurfacePreviewOptions,
) -> *mut LtMapBytesHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() || options.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null pointer in lt_map_surface_preview_json".to_string(),
            });
        }
        let mid = unsafe { str_from_raw(map_id, map_id_len)? };
        let src = unsafe { str_from_raw(source, source_len)? };
        let fid = unsafe { str_from_raw(frame_id, frame_id_len)? };
        let opts = unsafe { &*options };
        let json = unsafe { (*handle).inner.preview_json(mid, src, fid, opts)? };
        Ok(Box::into_raw(Box::new(LtMapBytesHandle {
            data: json.into_bytes(),
        })))
    })
}
