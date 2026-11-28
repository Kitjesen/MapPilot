use std::panic::{catch_unwind, AssertUnwindSafe};

use crate::common::{LtMapPointXyz, MapError, LT_MAP_ERR_NULL_PTR, LT_MAP_OK};
use crate::ffi::{ffi_guard, ffi_ptr_guard, record_err, slice_from_raw_opt};
use crate::spatial_chunks::{self, LtMapChunkTileMeta, SpatialChunkPlan};

pub struct LtMapSpatialChunkPlanHandle {
    plan: SpatialChunkPlan,
}

#[no_mangle]
pub extern "C" fn lt_map_chunk_tile_meta_size() -> usize {
    std::mem::size_of::<LtMapChunkTileMeta>()
}

#[no_mangle]
pub extern "C" fn lt_map_spatial_chunks_plan_create(
    points: *const LtMapPointXyz,
    point_count: usize,
    chunk_size_m: f32,
    min_points_for_chunking: usize,
    pcd_size_bytes: u64,
    pcd_mtime_ns: i64,
) -> *mut LtMapSpatialChunkPlanHandle {
    ffi_ptr_guard(|| {
        let pts = unsafe { slice_from_raw_opt(points, point_count)? };
        let plan = spatial_chunks::build_spatial_chunk_plan(
            pts,
            chunk_size_m,
            min_points_for_chunking,
            pcd_size_bytes,
            pcd_mtime_ns,
        );
        Ok(Box::into_raw(Box::new(LtMapSpatialChunkPlanHandle { plan })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_spatial_chunks_plan_summary(
    handle: *const LtMapSpatialChunkPlanHandle,
    finite_points_out: *mut usize,
    should_write_out: *mut u8,
    tile_count_out: *mut usize,
    manifest_data_out: *mut *const u8,
    manifest_len_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let p = unsafe { &(*handle).plan };
        unsafe {
            if !finite_points_out.is_null() { *finite_points_out = p.finite_point_count; }
            if !should_write_out.is_null() { *should_write_out = u8::from(p.should_write); }
            if !tile_count_out.is_null() { *tile_count_out = p.tiles.len(); }
            if !manifest_data_out.is_null() { *manifest_data_out = p.manifest_bytes.as_ptr(); }
            if !manifest_len_out.is_null() { *manifest_len_out = p.manifest_bytes.len(); }
        }
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_spatial_chunks_plan_tile(
    handle: *const LtMapSpatialChunkPlanHandle,
    index: usize,
    meta_out: *mut LtMapChunkTileMeta,
    bytes_out: *mut *const u8,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let tiles = unsafe { &(*handle).plan.tiles };
        let Some(tile) = tiles.get(index) else {
            return record_err(MapError::out_of_range("spatial chunk tile index out of range"));
        };
        unsafe {
            if !meta_out.is_null() {
                *meta_out = LtMapChunkTileMeta {
                    cx: tile.cx,
                    cy: tile.cy,
                    point_count: tile.point_count,
                    byte_len: tile.payload_bytes.len(),
                };
            }
            if !bytes_out.is_null() {
                *bytes_out = tile.payload_bytes.as_ptr();
            }
        }
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_spatial_chunks_plan_destroy(handle: *mut LtMapSpatialChunkPlanHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}
