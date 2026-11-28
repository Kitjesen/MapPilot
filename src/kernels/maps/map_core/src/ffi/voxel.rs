use std::ffi::c_char;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::Mutex;

use crate::common::{MapError, LT_MAP_ERR_NULL_PTR, LT_MAP_OK};
use crate::ffi::rolling_occupancy::LtMapRollingOccHandle;
use crate::ffi::{
    cloud_slice_from_raw, ffi_guard, ffi_ptr_guard, record_err, str_from_raw, LtMapCloudView,
    LtMapFloatVecHandle,
};
use crate::voxel::{
    LtMapVoxelConfig, LtMapVoxelFrameParams, LtMapVoxelSnapshotRequest, LtMapVoxelSnapshotStats,
    LtMapVoxelUpdateStats, VoxelCloudSnapshot, VoxelLayer,
};

pub struct LtMapVoxelLayerHandle {
    inner: Mutex<VoxelLayer>,
}

pub struct LtMapVoxelSnapshotHandle {
    snap: VoxelCloudSnapshot,
}

#[no_mangle]
pub extern "C" fn lt_map_voxel_config_size() -> usize {
    std::mem::size_of::<LtMapVoxelConfig>()
}

#[no_mangle]
pub extern "C" fn lt_map_voxel_update_stats_size() -> usize {
    std::mem::size_of::<LtMapVoxelUpdateStats>()
}

#[no_mangle]
pub extern "C" fn lt_map_voxel_snapshot_request_size() -> usize {
    std::mem::size_of::<LtMapVoxelSnapshotRequest>()
}

#[no_mangle]
pub extern "C" fn lt_map_voxel_snapshot_stats_size() -> usize {
    std::mem::size_of::<LtMapVoxelSnapshotStats>()
}

#[no_mangle]
pub extern "C" fn lt_map_voxel_frame_params_size() -> usize {
    std::mem::size_of::<LtMapVoxelFrameParams>()
}

#[no_mangle]
pub extern "C" fn lt_map_voxel_create(
    config: *const LtMapVoxelConfig,
) -> *mut LtMapVoxelLayerHandle {
    ffi_ptr_guard(|| {
        if config.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null VoxelLayerConfig pointer".to_string(),
            });
        }
        let layer = VoxelLayer::new(unsafe { *config })?;
        Ok(Box::into_raw(Box::new(LtMapVoxelLayerHandle {
            inner: Mutex::new(layer),
        })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_voxel_destroy(handle: *mut LtMapVoxelLayerHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_voxel_reset(handle: *mut LtMapVoxelLayerHandle) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let mut guard = unsafe { (*handle).inner.lock().unwrap_or_else(|e| e.into_inner()) };
        guard.reset();
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_voxel_update(
    handle: *mut LtMapVoxelLayerHandle,
    cloud: *const LtMapCloudView,
    frame_id: *const c_char,
    frame_id_len: usize,
    params: *const LtMapVoxelFrameParams,
    window: *const LtMapVoxelSnapshotRequest,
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
        let win = if window.is_null() {
            None
        } else {
            Some(unsafe { &*window })
        };
        let mut guard = unsafe { (*handle).inner.lock().unwrap_or_else(|e| e.into_inner()) };
        match guard.update(&cs, fid, unsafe { &*params }, win) {
            Ok(_) => LT_MAP_OK,
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_voxel_snapshot_all(
    handle: *const LtMapVoxelLayerHandle,
) -> *mut LtMapVoxelSnapshotHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null voxel layer handle".to_string(),
            });
        }
        let guard = unsafe { (*handle).inner.lock().unwrap_or_else(|e| e.into_inner()) };
        let snap = guard.snapshot_cloud_all();
        Ok(Box::into_raw(Box::new(LtMapVoxelSnapshotHandle { snap })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_voxel_snapshot_roi(
    handle: *const LtMapVoxelLayerHandle,
    request: *const LtMapVoxelSnapshotRequest,
) -> *mut LtMapVoxelSnapshotHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() || request.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null pointer in lt_map_voxel_snapshot_roi".to_string(),
            });
        }
        let guard = unsafe { (*handle).inner.lock().unwrap_or_else(|e| e.into_inner()) };
        let snap = guard.snapshot_cloud_roi(unsafe { &*request })?;
        Ok(Box::into_raw(Box::new(LtMapVoxelSnapshotHandle { snap })))
    })
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn lt_map_voxel_snapshot_get(
    handle: *const LtMapVoxelSnapshotHandle,
    frame_id_out: *mut *const c_char,
    frame_id_len_out: *mut usize,
    stamp_ns_out: *mut i64,
    x_out: *mut *const f32,
    y_out: *mut *const f32,
    z_out: *mut *const f32,
    count_out: *mut usize,
    stats_out: *mut LtMapVoxelSnapshotStats,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let s = unsafe { &(*handle).snap };
        unsafe {
            if !frame_id_out.is_null() {
                *frame_id_out = s.frame_id.as_ptr() as *const c_char;
            }
            if !frame_id_len_out.is_null() {
                *frame_id_len_out = s.frame_id.len();
            }
            if !stamp_ns_out.is_null() {
                *stamp_ns_out = s.stamp_ns;
            }
            if !x_out.is_null() {
                *x_out = s.x.as_ptr();
            }
            if !y_out.is_null() {
                *y_out = s.y.as_ptr();
            }
            if !z_out.is_null() {
                *z_out = s.z.as_ptr();
            }
            if !count_out.is_null() {
                *count_out = s.x.len();
            }
            if !stats_out.is_null() {
                *stats_out = s.stats;
            }
        }
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_voxel_snapshot_destroy(handle: *mut LtMapVoxelSnapshotHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_voxel_snapshot_xyz_window(
    handle: *const LtMapVoxelLayerHandle,
    origin_x: f64,
    origin_y: f64,
    resolution: f64,
    rows: i32,
    cols: i32,
) -> *mut LtMapFloatVecHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null voxel layer handle".to_string(),
            });
        }
        let guard = unsafe { (*handle).inner.lock().unwrap_or_else(|e| e.into_inner()) };
        let data = guard.snapshot_xyz_window(origin_x, origin_y, resolution, rows, cols)?;
        Ok(Box::into_raw(Box::new(LtMapFloatVecHandle { data })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_voxel_clear_observed_free(
    voxel_handle: *mut LtMapVoxelLayerHandle,
    rolling_occ_handle: *const LtMapRollingOccHandle,
    removed_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if voxel_handle.is_null() || rolling_occ_handle.is_null() || removed_out.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let mut v_guard =
            unsafe { (*voxel_handle).inner.lock().unwrap_or_else(|e| e.into_inner()) };
        let o_guard =
            unsafe { (*rolling_occ_handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
        match v_guard.clear_observed_free(&o_guard) {
            Ok(removed) => {
                unsafe { *removed_out = removed };
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_voxel_decay(handle: *mut LtMapVoxelLayerHandle) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let mut guard = unsafe { (*handle).inner.lock().unwrap_or_else(|e| e.into_inner()) };
        guard.decay();
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_voxel_count_at(
    handle: *const LtMapVoxelLayerHandle,
    x_m: f32,
    y_m: f32,
    z_m: f32,
) -> f32 {
    if handle.is_null() {
        return 0.0;
    }
    let guard = unsafe { (*handle).inner.lock().unwrap_or_else(|e| e.into_inner()) };
    guard.count_at(x_m, y_m, z_m)
}

#[no_mangle]
pub extern "C" fn lt_map_voxel_count(handle: *const LtMapVoxelLayerHandle) -> usize {
    if handle.is_null() {
        return 0;
    }
    let guard = unsafe { (*handle).inner.lock().unwrap_or_else(|e| e.into_inner()) };
    guard.voxel_count()
}

#[no_mangle]
pub extern "C" fn lt_map_voxel_last_stats(
    handle: *const LtMapVoxelLayerHandle,
    stats_out: *mut LtMapVoxelUpdateStats,
    frame_id_buf: *mut c_char,
    frame_id_cap: usize,
    frame_id_len_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || stats_out.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let guard = unsafe { (*handle).inner.lock().unwrap_or_else(|e| e.into_inner()) };
        let (stats, fid) = guard.last_stats();
        unsafe { *stats_out = stats };
        let bytes = fid.as_bytes();
        if !frame_id_len_out.is_null() {
            unsafe { *frame_id_len_out = bytes.len() };
        }
        if !frame_id_buf.is_null() && frame_id_cap > 0 {
            let n = bytes.len().min(frame_id_cap - 1);
            unsafe {
                std::ptr::copy_nonoverlapping(bytes.as_ptr(), frame_id_buf as *mut u8, n);
                *(frame_id_buf as *mut u8).add(n) = 0;
            }
        }
        LT_MAP_OK
    })
}
