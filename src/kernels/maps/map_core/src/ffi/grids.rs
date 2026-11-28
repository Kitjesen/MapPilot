use std::panic::{catch_unwind, AssertUnwindSafe};
use std::slice;

use crate::common::{MapError, LT_MAP_ERR_NULL_PTR, LT_MAP_OK};
use crate::ffi::{ffi_guard, ffi_ptr_guard, slice_from_raw_opt, LtMapBytesHandle};
use crate::grids::{
    self, EsdfArtifact, LtMapGridMeta, LtMapTraversabilityParams, OccupancyArtifact,
};

pub struct LtMapOccupancyArtifactHandle {
    artifact: OccupancyArtifact,
}

pub struct LtMapEsdfArtifactHandle {
    artifact: EsdfArtifact,
}

#[no_mangle]
pub extern "C" fn lt_map_grid_meta_size() -> usize {
    std::mem::size_of::<LtMapGridMeta>()
}

#[no_mangle]
pub extern "C" fn lt_map_traversability_params_size() -> usize {
    std::mem::size_of::<LtMapTraversabilityParams>()
}

#[no_mangle]
pub extern "C" fn lt_map_crc32(data: *const u8, len: usize) -> u32 {
    if data.is_null() || len == 0 {
        return 0;
    }
    match catch_unwind(AssertUnwindSafe(|| {
        let slice = unsafe { slice::from_raw_parts(data, len) };
        grids::crc32(slice)
    })) {
        Ok(v) => v,
        Err(_) => 0,
    }
}

#[no_mangle]
pub extern "C" fn lt_map_decode_occupancy_npz(
    bytes: *const u8,
    len: usize,
) -> *mut LtMapOccupancyArtifactHandle {
    ffi_ptr_guard(|| {
        let data = unsafe { slice_from_raw_opt(bytes, len)? };
        let artifact = grids::decode_occupancy_npz(data)?;
        Ok(Box::into_raw(Box::new(LtMapOccupancyArtifactHandle { artifact })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_occupancy_artifact_get(
    handle: *const LtMapOccupancyArtifactHandle,
    meta_out: *mut LtMapGridMeta,
    grid_out: *mut *const i8,
    len_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let a = unsafe { &(*handle).artifact };
        unsafe {
            if !meta_out.is_null() { *meta_out = a.meta; }
            if !grid_out.is_null() { *grid_out = a.grid.as_ptr(); }
            if !len_out.is_null() { *len_out = a.grid.len(); }
        }
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_occupancy_artifact_destroy(handle: *mut LtMapOccupancyArtifactHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_decode_esdf_npz(
    bytes: *const u8,
    len: usize,
) -> *mut LtMapEsdfArtifactHandle {
    ffi_ptr_guard(|| {
        let data = unsafe { slice_from_raw_opt(bytes, len)? };
        let artifact = grids::decode_esdf_npz(data)?;
        Ok(Box::into_raw(Box::new(LtMapEsdfArtifactHandle { artifact })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_compute_esdf_from_occupancy(
    occupancy_i8: *const i8,
    len: usize,
    meta: *const LtMapGridMeta,
    obstacle_threshold: f32,
) -> *mut LtMapEsdfArtifactHandle {
    ffi_ptr_guard(|| {
        if meta.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null grid metadata pointer".to_string(),
            });
        }
        let m = unsafe { *meta };
        let occ = unsafe { slice_from_raw_opt(occupancy_i8, len)? };
        let cost = grids::occupancy_to_cost_2d(occ);
        let (distance, grad_x, grad_y) =
            grids::compute_esdf_2d(&cost, m.rows, m.cols, m.resolution, obstacle_threshold)?;
        Ok(Box::into_raw(Box::new(LtMapEsdfArtifactHandle {
            artifact: EsdfArtifact {
                meta: m,
                distance,
                grad_x,
                grad_y,
            },
        })))
    })
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn lt_map_esdf_artifact_get(
    handle: *const LtMapEsdfArtifactHandle,
    meta_out: *mut LtMapGridMeta,
    distance_out: *mut *const f32,
    grad_x_out: *mut *const f32,
    grad_y_out: *mut *const f32,
    len_out: *mut usize,
    grad_x_len_out: *mut usize,
    grad_y_len_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let a = unsafe { &(*handle).artifact };
        unsafe {
            if !meta_out.is_null() { *meta_out = a.meta; }
            if !distance_out.is_null() { *distance_out = a.distance.as_ptr(); }
            if !grad_x_out.is_null() { *grad_x_out = a.grad_x.as_ptr(); }
            if !grad_y_out.is_null() { *grad_y_out = a.grad_y.as_ptr(); }
            if !len_out.is_null() { *len_out = a.distance.len(); }
            if !grad_x_len_out.is_null() { *grad_x_len_out = a.grad_x.len(); }
            if !grad_y_len_out.is_null() { *grad_y_len_out = a.grad_y.len(); }
        }
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_esdf_artifact_destroy(handle: *mut LtMapEsdfArtifactHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_encode_occupancy_npz(
    grid: *const i8,
    len: usize,
    meta: *const LtMapGridMeta,
) -> *mut LtMapBytesHandle {
    ffi_ptr_guard(|| {
        if meta.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null grid metadata pointer".to_string(),
            });
        }
        let g = unsafe { slice_from_raw_opt(grid, len)? };
        let data = grids::encode_occupancy_npz(g, unsafe { &*meta })?;
        Ok(Box::into_raw(Box::new(LtMapBytesHandle { data })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_encode_esdf_npz(
    distance: *const f32,
    grad_x: *const f32,
    grad_y: *const f32,
    len: usize,
    meta: *const LtMapGridMeta,
) -> *mut LtMapBytesHandle {
    ffi_ptr_guard(|| {
        if meta.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null grid metadata pointer".to_string(),
            });
        }
        let d = unsafe { slice_from_raw_opt(distance, len)? };
        let gx = unsafe { slice_from_raw_opt(grad_x, len)? };
        let gy = unsafe { slice_from_raw_opt(grad_y, len)? };
        let data = grids::encode_esdf_npz(d, gx, gy, unsafe { &*meta })?;
        Ok(Box::into_raw(Box::new(LtMapBytesHandle { data })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_encode_traversability_from_occ_esdf_npz(
    occupancy_i8: *const i8,
    esdf_distance: *const f32,
    len: usize,
    meta: *const LtMapGridMeta,
    params: *const LtMapTraversabilityParams,
) -> *mut LtMapBytesHandle {
    ffi_ptr_guard(|| {
        if meta.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null grid metadata pointer".to_string(),
            });
        }
        let occ = unsafe { slice_from_raw_opt(occupancy_i8, len)? };
        let esdf = unsafe { slice_from_raw_opt(esdf_distance, len)? };
        let p = if params.is_null() {
            LtMapTraversabilityParams::default()
        } else {
            unsafe { *params }
        };
        let costmap = grids::occupancy_to_cost_2d(occ);
        let fused = grids::fuse_traversability_2d(&costmap, None, Some(esdf), None, &p)?;
        let data = grids::encode_traversability_npz(&fused, unsafe { &*meta })?;
        Ok(Box::into_raw(Box::new(LtMapBytesHandle { data })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_encode_pgm_p5(
    grid: *const i8,
    rows: i32,
    cols: i32,
) -> *mut LtMapBytesHandle {
    ffi_ptr_guard(|| {
        let len = if rows > 0 && cols > 0 {
            (rows as usize)
                .checked_mul(cols as usize)
                .ok_or_else(|| MapError::overflow("pgm dimensions overflow"))?
        } else {
            0
        };
        let g = unsafe { slice_from_raw_opt(grid, len)? };
        let data = grids::encode_pgm_p5(g, rows, cols)?;
        Ok(Box::into_raw(Box::new(LtMapBytesHandle { data })))
    })
}
