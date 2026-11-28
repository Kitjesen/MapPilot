use std::ffi::c_char;
use std::panic::{catch_unwind, AssertUnwindSafe};

use crate::block_grid::{
    BlockGridSnapshot, LtMapBlockGridConfig, LtMapBlockGridRoi, LtMapBlockGridStats,
    PersistentBlockGrid,
};
use crate::common::{MapError, LT_MAP_ERR_NULL_PTR, LT_MAP_OK};
use crate::ffi::{
    ffi_guard, ffi_ptr_guard, record_err, slice_from_raw_opt, str_from_raw, LtMapBytesHandle,
};

pub struct LtMapBlockGridHandle {
    inner: PersistentBlockGrid,
}

pub struct LtMapBlockGridSnapshotHandle {
    snap: BlockGridSnapshot,
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_config_size() -> usize {
    std::mem::size_of::<LtMapBlockGridConfig>()
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_stats_size() -> usize {
    std::mem::size_of::<LtMapBlockGridStats>()
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_roi_size() -> usize {
    std::mem::size_of::<LtMapBlockGridRoi>()
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_create(
    config: *const LtMapBlockGridConfig,
) -> *mut LtMapBlockGridHandle {
    ffi_ptr_guard(|| {
        if config.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null BlockGridConfig pointer".to_string(),
            });
        }
        let inner = PersistentBlockGrid::new(unsafe { *config })?;
        Ok(Box::into_raw(Box::new(LtMapBlockGridHandle { inner })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_destroy(handle: *mut LtMapBlockGridHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_reset(handle: *mut LtMapBlockGridHandle) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        unsafe { (*handle).inner.reset() };
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_set_frame(
    handle: *mut LtMapBlockGridHandle,
    frame_id: *const c_char,
    frame_id_len: usize,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let fid = match unsafe { str_from_raw(frame_id, frame_id_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        unsafe { (*handle).inner.set_frame(fid) };
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_set_stamp_ns(
    handle: *mut LtMapBlockGridHandle,
    stamp_ns: i64,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        unsafe { (*handle).inner.set_stamp_ns(stamp_ns) };
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_insert_hit(
    handle: *mut LtMapBlockGridHandle,
    x_m: f32,
    y_m: f32,
    z_m: f32,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        unsafe { (*handle).inner.insert_hit(x_m, y_m, z_m) };
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_insert_rays_multi(
    handle: *mut LtMapBlockGridHandle,
    origins_xyz: *const f32,
    hits_xyz: *const f32,
    ray_count: usize,
    max_range_m: f32,
    stats_out: *mut LtMapBlockGridStats,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let len = match ray_count.checked_mul(3) {
            Some(v) => v,
            None => return record_err(MapError::overflow("ray_count * 3 overflow")),
        };
        if ray_count > 0 && (origins_xyz.is_null() || hits_xyz.is_null()) {
            return record_err(MapError::invalid_arg(
                "InsertRays requires origin and hit arrays",
            ));
        }
        let origins = match unsafe { slice_from_raw_opt(origins_xyz, len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let hits = match unsafe { slice_from_raw_opt(hits_xyz, len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        match unsafe {
            (*handle)
                .inner
                .insert_rays(Some(origins), None, hits, ray_count, max_range_m)
        } {
            Ok(stats) => {
                if !stats_out.is_null() {
                    unsafe { *stats_out = stats };
                }
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn lt_map_block_grid_insert_rays_single(
    handle: *mut LtMapBlockGridHandle,
    origin_x_m: f32,
    origin_y_m: f32,
    origin_z_m: f32,
    hits_xyz: *const f32,
    ray_count: usize,
    max_range_m: f32,
    stats_out: *mut LtMapBlockGridStats,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let len = match ray_count.checked_mul(3) {
            Some(v) => v,
            None => return record_err(MapError::overflow("ray_count * 3 overflow")),
        };
        if ray_count > 0 && hits_xyz.is_null() {
            return record_err(MapError::invalid_arg("InsertRays requires hit array"));
        }
        let hits = match unsafe { slice_from_raw_opt(hits_xyz, len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        match unsafe {
            (*handle).inner.insert_rays(
                None,
                Some([origin_x_m, origin_y_m, origin_z_m]),
                hits,
                ray_count,
                max_range_m,
            )
        } {
            Ok(stats) => {
                if !stats_out.is_null() {
                    unsafe { *stats_out = stats };
                }
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_clear_columns(
    handle: *mut LtMapBlockGridHandle,
    columns_xy: *const f32,
    column_count: usize,
    min_z_m: f32,
    max_z_m: f32,
    cleared_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || cleared_out.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let len = match column_count.checked_mul(2) {
            Some(v) => v,
            None => return record_err(MapError::overflow("column_count * 2 overflow")),
        };
        if column_count > 0 && columns_xy.is_null() {
            return record_err(MapError::invalid_arg("ClearColumns arguments are invalid"));
        }
        let cols = match unsafe { slice_from_raw_opt(columns_xy, len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        match unsafe {
            (*handle)
                .inner
                .clear_columns(cols, column_count, min_z_m, max_z_m)
        } {
            Ok(n) => {
                unsafe { *cleared_out = n };
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_decay(
    handle: *mut LtMapBlockGridHandle,
    factor: f32,
    pruned_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || pruned_out.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        match unsafe { (*handle).inner.decay(factor) } {
            Ok(n) => {
                unsafe { *pruned_out = n };
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_contains(
    handle: *const LtMapBlockGridHandle,
    x_m: f32,
    y_m: f32,
    z_m: f32,
) -> i32 {
    if handle.is_null() {
        return 0;
    }
    i32::from(unsafe { (*handle).inner.contains(x_m, y_m, z_m) })
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_occupancy_probability(
    handle: *const LtMapBlockGridHandle,
    x_m: f32,
    y_m: f32,
    z_m: f32,
) -> f32 {
    if handle.is_null() {
        return 0.5;
    }
    unsafe { (*handle).inner.occupancy_probability(x_m, y_m, z_m) }
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_cell_count(handle: *const LtMapBlockGridHandle) -> usize {
    if handle.is_null() {
        return 0;
    }
    unsafe { (*handle).inner.cell_count() }
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_generation(handle: *const LtMapBlockGridHandle) -> u64 {
    if handle.is_null() {
        return 0;
    }
    unsafe { (*handle).inner.generation() }
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_last_stats(
    handle: *const LtMapBlockGridHandle,
    out: *mut LtMapBlockGridStats,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || out.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        unsafe { *out = (*handle).inner.last_stats() };
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_snapshot(
    handle: *const LtMapBlockGridHandle,
    roi: *const LtMapBlockGridRoi,
) -> *mut LtMapBlockGridSnapshotHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null block grid handle".to_string(),
            });
        }
        let r = if roi.is_null() {
            LtMapBlockGridRoi::default()
        } else {
            unsafe { *roi }
        };
        let snap = unsafe { (*handle).inner.snapshot(&r)? };
        Ok(Box::into_raw(Box::new(LtMapBlockGridSnapshotHandle { snap })))
    })
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn lt_map_block_grid_snapshot_get(
    handle: *const LtMapBlockGridSnapshotHandle,
    frame_id_out: *mut *const c_char,
    frame_id_len_out: *mut usize,
    stamp_ns_out: *mut i64,
    cell_size_m_out: *mut f32,
    generation_out: *mut u64,
    count_out: *mut usize,
    ix_out: *mut *const i32,
    iy_out: *mut *const i32,
    iz_out: *mut *const i32,
    cx_out: *mut *const f32,
    cy_out: *mut *const f32,
    cz_out: *mut *const f32,
    prob_out: *mut *const f32,
    hits_out: *mut *const u16,
    misses_out: *mut *const u16,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let s = unsafe { &(*handle).snap };
        unsafe {
            if !frame_id_out.is_null() { *frame_id_out = s.frame_id.as_ptr() as *const c_char; }
            if !frame_id_len_out.is_null() { *frame_id_len_out = s.frame_id.len(); }
            if !stamp_ns_out.is_null() { *stamp_ns_out = s.stamp_ns; }
            if !cell_size_m_out.is_null() { *cell_size_m_out = s.cell_size_m; }
            if !generation_out.is_null() { *generation_out = s.generation; }
            if !count_out.is_null() { *count_out = s.ix.len(); }
            if !ix_out.is_null() { *ix_out = s.ix.as_ptr(); }
            if !iy_out.is_null() { *iy_out = s.iy.as_ptr(); }
            if !iz_out.is_null() { *iz_out = s.iz.as_ptr(); }
            if !cx_out.is_null() { *cx_out = s.center_x_m.as_ptr(); }
            if !cy_out.is_null() { *cy_out = s.center_y_m.as_ptr(); }
            if !cz_out.is_null() { *cz_out = s.center_z_m.as_ptr(); }
            if !prob_out.is_null() { *prob_out = s.occupancy_probability.as_ptr(); }
            if !hits_out.is_null() { *hits_out = s.hit_count.as_ptr(); }
            if !misses_out.is_null() { *misses_out = s.miss_count.as_ptr(); }
        }
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_snapshot_destroy(handle: *mut LtMapBlockGridSnapshotHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_encode_binary(
    handle: *const LtMapBlockGridHandle,
) -> *mut LtMapBytesHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null block grid handle".to_string(),
            });
        }
        let data = unsafe { (*handle).inner.encode_binary()? };
        Ok(Box::into_raw(Box::new(LtMapBytesHandle { data })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_block_grid_decode_binary(
    bytes: *const u8,
    len: usize,
    limits: *const LtMapBlockGridConfig,
) -> *mut LtMapBlockGridHandle {
    ffi_ptr_guard(|| {
        if limits.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null BlockGridConfig limits pointer".to_string(),
            });
        }
        let data = unsafe { slice_from_raw_opt(bytes, len)? };
        let inner = PersistentBlockGrid::decode_binary(data, unsafe { &*limits })?;
        Ok(Box::into_raw(Box::new(LtMapBlockGridHandle { inner })))
    })
}
