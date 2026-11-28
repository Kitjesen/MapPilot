use std::ffi::c_char;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::RwLock;

use crate::common::{MapError, LT_MAP_ERR_NULL_PTR, LT_MAP_OK};
use crate::ffi::{
    clear_last_error, cloud_slice_from_raw, ffi_guard, ffi_ptr_guard, record_err, str_from_raw,
    LtMapBytesHandle, LtMapCloudView,
};
use crate::grids::LtMapGridMeta;
use crate::rolling_occupancy::{
    self, LtMapCollisionHitBounds, LtMapObservedFreeParams, LtMapRollingOccConfig,
    LtMapRollingOccFrameParams, LtMapRollingOccUpdateStats, RollingInflatedSnapshot,
    RollingOccupancyCellChunk, RollingOccupancyGrid, RollingOccupancySnapshot,
    RollingProject2DResult,
};

pub struct LtMapRollingOccHandle {
    pub(crate) inner: RwLock<RollingOccupancyGrid>,
}

pub struct LtMapRollingChunkHandle {
    chunk: RollingOccupancyCellChunk,
}

pub struct LtMapRollingSnapshotHandle {
    snap: RollingOccupancySnapshot,
}

pub struct LtMapRollingInflatedHandle {
    snap: RollingInflatedSnapshot,
}

pub struct LtMapRollingProject2DHandle {
    proj: RollingProject2DResult,
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_config_size() -> usize {
    std::mem::size_of::<LtMapRollingOccConfig>()
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_frame_params_size() -> usize {
    std::mem::size_of::<LtMapRollingOccFrameParams>()
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_update_stats_size() -> usize {
    std::mem::size_of::<LtMapRollingOccUpdateStats>()
}

#[no_mangle]
pub extern "C" fn lt_map_collision_hit_bounds_size() -> usize {
    std::mem::size_of::<LtMapCollisionHitBounds>()
}

#[no_mangle]
pub extern "C" fn lt_map_observed_free_params_size() -> usize {
    std::mem::size_of::<LtMapObservedFreeParams>()
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_validate_config(
    config: *const LtMapRollingOccConfig,
) -> i32 {
    ffi_guard(|| {
        if config.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        match RollingOccupancyGrid::validate_config(unsafe { &*config }) {
            Ok(_) => {
                clear_last_error();
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_create(
    config: *const LtMapRollingOccConfig,
) -> *mut LtMapRollingOccHandle {
    ffi_ptr_guard(|| {
        if config.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null RollingOccupancyConfig pointer".to_string(),
            });
        }
        let grid = RollingOccupancyGrid::new(unsafe { *config })?;
        Ok(Box::into_raw(Box::new(LtMapRollingOccHandle {
            inner: RwLock::new(grid),
        })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_destroy(handle: *mut LtMapRollingOccHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_reset(
    handle: *mut LtMapRollingOccHandle,
    frame_id: *const c_char,
    frame_id_len: usize,
    center_x_m: f64,
    center_y_m: f64,
    center_z_m: f64,
    stamp_ns: i64,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let fid = match unsafe { str_from_raw(frame_id, frame_id_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let mut guard = unsafe { (*handle).inner.write().unwrap_or_else(|e| e.into_inner()) };
        match guard.reset(fid, center_x_m, center_y_m, center_z_m, stamp_ns) {
            Ok(()) => LT_MAP_OK,
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_roll_to_center(
    handle: *mut LtMapRollingOccHandle,
    center_x_m: f64,
    center_y_m: f64,
    center_z_m: f64,
    stamp_ns: i64,
) -> *mut LtMapRollingChunkHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null rolling occupancy handle".to_string(),
            });
        }
        let mut guard = unsafe { (*handle).inner.write().unwrap_or_else(|e| e.into_inner()) };
        let chunk = guard.roll_to_center(center_x_m, center_y_m, center_z_m, stamp_ns)?;
        Ok(Box::into_raw(Box::new(LtMapRollingChunkHandle { chunk })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_update(
    handle: *mut LtMapRollingOccHandle,
    cloud: *const LtMapCloudView,
    frame_id: *const c_char,
    frame_id_len: usize,
    params: *const LtMapRollingOccFrameParams,
    stats_out: *mut LtMapRollingOccUpdateStats,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || cloud.is_null() || params.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let fid = match unsafe { str_from_raw(frame_id, frame_id_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let cs = match unsafe { cloud_slice_from_raw(&*cloud) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let mut guard = unsafe { (*handle).inner.write().unwrap_or_else(|e| e.into_inner()) };
        match guard.update(&cs, fid, unsafe { &*params }) {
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
pub extern "C" fn lt_map_rolling_occ_decay(
    handle: *mut LtMapRollingOccHandle,
    now_ns: i64,
    changed_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || changed_out.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let mut guard = unsafe { (*handle).inner.write().unwrap_or_else(|e| e.into_inner()) };
        match guard.decay(now_ns) {
            Ok(n) => {
                unsafe { *changed_out = n };
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_state_at(
    handle: *const LtMapRollingOccHandle,
    x_m: f64,
    y_m: f64,
    z_m: f64,
) -> u8 {
    if handle.is_null() {
        return rolling_occupancy::OCCUPANCY_UNKNOWN;
    }
    let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
    guard.state_at(x_m, y_m, z_m)
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_probability_at(
    handle: *const LtMapRollingOccHandle,
    x_m: f64,
    y_m: f64,
    z_m: f64,
) -> f64 {
    if handle.is_null() {
        return 0.5;
    }
    let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
    guard.occupancy_probability(x_m, y_m, z_m)
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_inflated_contains(
    handle: *const LtMapRollingOccHandle,
    x_m: f64,
    y_m: f64,
    z_m: f64,
) -> i32 {
    if handle.is_null() {
        return 1;
    }
    let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
    i32::from(guard.inflated_contains(x_m, y_m, z_m))
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_observed_free_params(
    handle: *const LtMapRollingOccHandle,
    voxel_size_m: f32,
    out: *mut LtMapObservedFreeParams,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || out.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
        match guard.observed_free_params(voxel_size_m) {
            Ok(p) => {
                unsafe { *out = p };
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_is_center_free(
    handle: *const LtMapRollingOccHandle,
    params: *const LtMapObservedFreeParams,
    x_m: f64,
    y_m: f64,
    z_m: f64,
) -> i32 {
    if handle.is_null() || params.is_null() {
        return 0;
    }
    let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
    i32::from(guard.is_center_free_with_params(unsafe { &*params }, x_m, y_m, z_m))
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_observed_free_voxels(
    handle: *const LtMapRollingOccHandle,
    centers: *const LtMapCloudView,
    voxel_size_m: f32,
) -> *mut LtMapBytesHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() || centers.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null pointer in lt_map_rolling_occ_observed_free_voxels".to_string(),
            });
        }
        let cs = unsafe { cloud_slice_from_raw(&*centers)? };
        let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
        let data = guard.observed_free_voxels(&cs, voxel_size_m)?;
        Ok(Box::into_raw(Box::new(LtMapBytesHandle { data })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_snapshot(
    handle: *const LtMapRollingOccHandle,
) -> *mut LtMapRollingSnapshotHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null rolling occupancy handle".to_string(),
            });
        }
        let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
        let snap = guard.snapshot();
        Ok(Box::into_raw(Box::new(LtMapRollingSnapshotHandle { snap })))
    })
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn lt_map_rolling_snapshot_get(
    handle: *const LtMapRollingSnapshotHandle,
    frame_id_out: *mut *const c_char,
    frame_id_len_out: *mut usize,
    stamp_ns_out: *mut i64,
    generation_out: *mut u64,
    resolution_m_out: *mut f64,
    size_xyz_out: *mut i32,
    origin_xyz_out: *mut f64,
    cell_count_out: *mut usize,
    state_out: *mut *const u8,
    log_odds_q8_out: *mut *const i16,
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
            if !generation_out.is_null() { *generation_out = s.generation; }
            if !resolution_m_out.is_null() { *resolution_m_out = s.resolution_m; }
            if !size_xyz_out.is_null() {
                *size_xyz_out = s.size_x;
                *size_xyz_out.add(1) = s.size_y;
                *size_xyz_out.add(2) = s.size_z;
            }
            if !origin_xyz_out.is_null() {
                *origin_xyz_out = s.origin_x_m;
                *origin_xyz_out.add(1) = s.origin_y_m;
                *origin_xyz_out.add(2) = s.origin_z_m;
            }
            if !cell_count_out.is_null() { *cell_count_out = s.state.len(); }
            if !state_out.is_null() { *state_out = s.state.as_ptr(); }
            if !log_odds_q8_out.is_null() { *log_odds_q8_out = s.log_odds_q8.as_ptr(); }
        }
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_snapshot_destroy(handle: *mut LtMapRollingSnapshotHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_project_2d(
    handle: *const LtMapRollingOccHandle,
    min_z_m: f64,
    max_z_m: f64,
) -> *mut LtMapRollingProject2DHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null rolling occupancy handle".to_string(),
            });
        }
        let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
        let proj = guard.project_2d(min_z_m, max_z_m)?;
        Ok(Box::into_raw(Box::new(LtMapRollingProject2DHandle { proj })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_project_2d_get(
    handle: *const LtMapRollingProject2DHandle,
    meta_out: *mut LtMapGridMeta,
    data_out: *mut *const f32,
    len_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let p = unsafe { &(*handle).proj };
        unsafe {
            if !meta_out.is_null() {
                *meta_out = LtMapGridMeta {
                    rows: p.rows,
                    cols: p.cols,
                    resolution: p.resolution,
                    origin_x: p.origin_x,
                    origin_y: p.origin_y,
                };
            }
            if !data_out.is_null() { *data_out = p.data.as_ptr(); }
            if !len_out.is_null() { *len_out = p.data.len(); }
        }
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_project_2d_destroy(handle: *mut LtMapRollingProject2DHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_inflated_snapshot(
    handle: *const LtMapRollingOccHandle,
) -> *mut LtMapRollingInflatedHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null rolling occupancy handle".to_string(),
            });
        }
        let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
        let snap = guard.inflated_snapshot();
        Ok(Box::into_raw(Box::new(LtMapRollingInflatedHandle { snap })))
    })
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn lt_map_rolling_inflated_get(
    handle: *const LtMapRollingInflatedHandle,
    frame_id_out: *mut *const c_char,
    frame_id_len_out: *mut usize,
    stamp_ns_out: *mut i64,
    generation_out: *mut u64,
    resolution_m_out: *mut f64,
    size_xyz_out: *mut i32,
    origin_xyz_out: *mut f64,
    occupied_cells_out: *mut usize,
    bitmap_bytes_out: *mut usize,
    occupied_bits_out: *mut *const u8,
    measured_bits_out: *mut *const u8,
    known_free_bits_out: *mut *const u8,
    hit_bounds_out: *mut *const LtMapCollisionHitBounds,
    hit_bounds_len_out: *mut usize,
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
            if !generation_out.is_null() { *generation_out = s.generation; }
            if !resolution_m_out.is_null() { *resolution_m_out = s.resolution_m; }
            if !size_xyz_out.is_null() {
                *size_xyz_out = s.size_x;
                *size_xyz_out.add(1) = s.size_y;
                *size_xyz_out.add(2) = s.size_z;
            }
            if !origin_xyz_out.is_null() {
                *origin_xyz_out = s.origin_x_m;
                *origin_xyz_out.add(1) = s.origin_y_m;
                *origin_xyz_out.add(2) = s.origin_z_m;
            }
            if !occupied_cells_out.is_null() { *occupied_cells_out = s.occupied_cells; }
            if !bitmap_bytes_out.is_null() { *bitmap_bytes_out = s.occupied_bits.len(); }
            if !occupied_bits_out.is_null() { *occupied_bits_out = s.occupied_bits.as_ptr(); }
            if !measured_bits_out.is_null() { *measured_bits_out = s.measured_occupied_bits.as_ptr(); }
            if !known_free_bits_out.is_null() { *known_free_bits_out = s.known_free_bits.as_ptr(); }
            if !hit_bounds_out.is_null() { *hit_bounds_out = s.hit_bounds.as_ptr(); }
            if !hit_bounds_len_out.is_null() { *hit_bounds_len_out = s.hit_bounds.len(); }
        }
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_inflated_destroy(handle: *mut LtMapRollingInflatedHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_observed_cells(
    handle: *const LtMapRollingOccHandle,
) -> *mut LtMapRollingChunkHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null rolling occupancy handle".to_string(),
            });
        }
        let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
        let chunk = guard.observed_cells();
        Ok(Box::into_raw(Box::new(LtMapRollingChunkHandle { chunk })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_last_rolled_out(
    handle: *const LtMapRollingOccHandle,
) -> *mut LtMapRollingChunkHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null rolling occupancy handle".to_string(),
            });
        }
        let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
        let chunk = guard.last_rolled_out();
        Ok(Box::into_raw(Box::new(LtMapRollingChunkHandle { chunk })))
    })
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn lt_map_rolling_chunk_get(
    handle: *const LtMapRollingChunkHandle,
    frame_id_out: *mut *const c_char,
    frame_id_len_out: *mut usize,
    stamp_ns_out: *mut i64,
    generation_out: *mut u64,
    resolution_m_out: *mut f32,
    count_out: *mut usize,
    cx_out: *mut *const f32,
    cy_out: *mut *const f32,
    cz_out: *mut *const f32,
    log_odds_q8_out: *mut *const i16,
    hits_out: *mut *const u16,
    misses_out: *mut *const u16,
    state_out: *mut *const u8,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let c = unsafe { &(*handle).chunk };
        unsafe {
            if !frame_id_out.is_null() { *frame_id_out = c.frame_id.as_ptr() as *const c_char; }
            if !frame_id_len_out.is_null() { *frame_id_len_out = c.frame_id.len(); }
            if !stamp_ns_out.is_null() { *stamp_ns_out = c.stamp_ns; }
            if !generation_out.is_null() { *generation_out = c.generation; }
            if !resolution_m_out.is_null() { *resolution_m_out = c.resolution_m; }
            if !count_out.is_null() { *count_out = c.state.len(); }
            if !cx_out.is_null() { *cx_out = c.center_x_m.as_ptr(); }
            if !cy_out.is_null() { *cy_out = c.center_y_m.as_ptr(); }
            if !cz_out.is_null() { *cz_out = c.center_z_m.as_ptr(); }
            if !log_odds_q8_out.is_null() { *log_odds_q8_out = c.log_odds_q8.as_ptr(); }
            if !hits_out.is_null() { *hits_out = c.hit_count.as_ptr(); }
            if !misses_out.is_null() { *misses_out = c.miss_count.as_ptr(); }
            if !state_out.is_null() { *state_out = c.state.as_ptr(); }
        }
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_chunk_destroy(handle: *mut LtMapRollingChunkHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_last_stats(
    handle: *const LtMapRollingOccHandle,
    out: *mut LtMapRollingOccUpdateStats,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || out.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
        unsafe { *out = guard.last_stats() };
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_config(
    handle: *const LtMapRollingOccHandle,
    out: *mut LtMapRollingOccConfig,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || out.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
        unsafe { *out = guard.config() };
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_occ_generation(handle: *const LtMapRollingOccHandle) -> u64 {
    if handle.is_null() {
        return 0;
    }
    let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
    guard.generation()
}
