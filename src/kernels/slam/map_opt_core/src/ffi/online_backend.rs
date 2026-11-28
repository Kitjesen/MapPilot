use std::panic::{catch_unwind, AssertUnwindSafe};
use std::slice;

use crate::{
    ffi_guard, set_last_error, LtMapOptOnlineBackendHandle, LtMapOptOnlineConfig,
    LtMapOptOnlineLoopResult, LtMapOptPoint, LtMapOptPose, LtMapOptPreviewGridHandle,
    OnlineBackend, OnlinePreviewGrid, LT_MAP_OPT_ERR_CAPACITY, LT_MAP_OPT_ERR_INVALID_ARG,
    LT_MAP_OPT_ERR_NULL_PTR, LT_MAP_OPT_OK,
};

// ============================================================================
// 5. Online Incremental Loop-Closure Backend & Adaptive Preview Grid (ABI v2)
// ============================================================================

#[no_mangle]
/// # Safety
/// `config` may be null (uses defaults) or point to a valid `LtMapOptOnlineConfig`.
pub unsafe extern "C" fn lt_map_opt_online_backend_create(
    config: *const LtMapOptOnlineConfig,
) -> *mut LtMapOptOnlineBackendHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        let cfg = config.as_ref().copied().unwrap_or_default();
        match OnlineBackend::new(cfg) {
            Ok(inner) => Box::into_raw(Box::new(LtMapOptOnlineBackendHandle { inner })),
            Err(msg) => {
                set_last_error(msg);
                std::ptr::null_mut()
            }
        }
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic in lt_map_opt_online_backend_create");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
/// # Safety
/// `handle` must be null or returned by `lt_map_opt_online_backend_create`.
pub unsafe extern "C" fn lt_map_opt_online_backend_destroy(
    handle: *mut LtMapOptOnlineBackendHandle,
) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid pointer returned by `lt_map_opt_online_backend_create`.
pub unsafe extern "C" fn lt_map_opt_online_backend_reset(
    handle: *mut LtMapOptOnlineBackendHandle,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null online backend handle");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        h.inner.reset();
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `config` must be valid non-null pointers.
pub unsafe extern "C" fn lt_map_opt_online_backend_configure(
    handle: *mut LtMapOptOnlineBackendHandle,
    config: *const LtMapOptOnlineConfig,
) -> i32 {
    ffi_guard(|| {
        let (Some(h), Some(cfg)) = (handle.as_mut(), config.as_ref()) else {
            set_last_error("null online backend handle or config");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        match h.inner.configure(*cfg) {
            Ok(()) => LT_MAP_OPT_OK,
            Err(msg) => {
                set_last_error(msg);
                LT_MAP_OPT_ERR_INVALID_ARG
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// All non-null pointers must reference valid memory for their declared counts.
pub unsafe extern "C" fn lt_map_opt_online_backend_append(
    handle: *mut LtMapOptOnlineBackendHandle,
    stamp_s: f64,
    odom: *const LtMapOptPose,
    points: *const LtMapOptPoint,
    point_count: usize,
    relocalized: u8,
    result_out: *mut LtMapOptOnlineLoopResult,
) -> i32 {
    ffi_guard(|| {
        let (Some(h), Some(odom_ref), Some(out)) =
            (handle.as_mut(), odom.as_ref(), result_out.as_mut())
        else {
            set_last_error("null pointer in lt_map_opt_online_backend_append");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if point_count > 0 && points.is_null() {
            set_last_error("null points with non-zero point_count");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let cloud = if point_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(points, point_count)
        };
        match h
            .inner
            .append(stamp_s, *odom_ref, cloud, relocalized != 0, None)
        {
            Ok(res) => {
                *out = res;
                LT_MAP_OPT_OK
            }
            Err(msg) => {
                set_last_error(msg);
                LT_MAP_OPT_ERR_INVALID_ARG
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// All non-null pointers must reference valid memory for their declared counts.
pub unsafe extern "C" fn lt_map_opt_online_backend_append_recorded(
    handle: *mut LtMapOptOnlineBackendHandle,
    stamp_s: f64,
    odom: *const LtMapOptPose,
    points: *const LtMapOptPoint,
    point_count: usize,
    relocalized: u8,
    recorded: *const LtMapOptOnlineLoopResult,
    target_frames: *const usize,
    target_frame_count: usize,
    result_out: *mut LtMapOptOnlineLoopResult,
) -> i32 {
    ffi_guard(|| {
        let (Some(h), Some(odom_ref), Some(rec_ref), Some(out)) = (
            handle.as_mut(),
            odom.as_ref(),
            recorded.as_ref(),
            result_out.as_mut(),
        ) else {
            set_last_error("null pointer in lt_map_opt_online_backend_append_recorded");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if (point_count > 0 && points.is_null())
            || (target_frame_count > 0 && target_frames.is_null())
        {
            set_last_error("null buffer in lt_map_opt_online_backend_append_recorded");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let cloud = if point_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(points, point_count)
        };
        let tfs = if target_frame_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(target_frames, target_frame_count)
        };
        match h
            .inner
            .append(stamp_s, *odom_ref, cloud, relocalized != 0, Some((rec_ref, tfs)))
        {
            Ok(res) => {
                *out = res;
                LT_MAP_OPT_OK
            }
            Err(msg) => {
                set_last_error(msg);
                LT_MAP_OPT_ERR_INVALID_ARG
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// `handle` may be null or a valid pointer.
pub unsafe extern "C" fn lt_map_opt_online_backend_pose_count(
    handle: *const LtMapOptOnlineBackendHandle,
) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle.as_ref().map_or(0, |h| h.inner.poses().len())
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `handle` and `out_count` must be valid; `poses_out` must hold `out_cap` elements.
pub unsafe extern "C" fn lt_map_opt_online_backend_copy_poses(
    handle: *const LtMapOptOnlineBackendHandle,
    poses_out: *mut LtMapOptPose,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let (Some(h), Some(cnt)) = (handle.as_ref(), out_count.as_mut()) else {
            set_last_error("null handle or out_count");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        let poses = h.inner.poses();
        *cnt = poses.len();
        if poses.len() > out_cap {
            set_last_error("poses_out capacity insufficient");
            return LT_MAP_OPT_ERR_CAPACITY;
        }
        if !poses.is_empty() {
            if poses_out.is_null() {
                set_last_error("null poses_out");
                return LT_MAP_OPT_ERR_NULL_PTR;
            }
            slice::from_raw_parts_mut(poses_out, poses.len()).copy_from_slice(poses);
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// `handle` may be null or a valid pointer.
pub unsafe extern "C" fn lt_map_opt_online_backend_loop_count(
    handle: *const LtMapOptOnlineBackendHandle,
) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle.as_ref().map_or(0, |h| h.inner.loops())
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `handle` may be null or a valid pointer.
pub unsafe extern "C" fn lt_map_opt_online_backend_error(
    handle: *const LtMapOptOnlineBackendHandle,
) -> f64 {
    match catch_unwind(AssertUnwindSafe(|| {
        handle.as_ref().map_or(f64::NAN, |h| h.inner.error())
    })) {
        Ok(e) => e,
        Err(_) => f64::NAN,
    }
}

#[no_mangle]
/// # Safety
/// `handle` may be null or a valid pointer.
pub unsafe extern "C" fn lt_map_opt_online_backend_filtered_point_bytes(
    handle: *const LtMapOptOnlineBackendHandle,
) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle.as_ref().map_or(0, |h| h.inner.filtered_point_bytes())
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `handle` and `out_count` must be valid; `frames_out` must hold `out_cap` elements.
pub unsafe extern "C" fn lt_map_opt_online_backend_record_target_frames(
    handle: *const LtMapOptOnlineBackendHandle,
    record_index: usize,
    frames_out: *mut usize,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let (Some(h), Some(cnt)) = (handle.as_ref(), out_count.as_mut()) else {
            set_last_error("null handle or out_count");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        let Some(tfs) = h.inner.record_target_frames(record_index) else {
            *cnt = 0;
            set_last_error("record_index out of range");
            return LT_MAP_OPT_ERR_INVALID_ARG;
        };
        *cnt = tfs.len();
        if tfs.len() > out_cap {
            set_last_error("frames_out capacity insufficient");
            return LT_MAP_OPT_ERR_CAPACITY;
        }
        if !tfs.is_empty() {
            if frames_out.is_null() {
                set_last_error("null frames_out");
                return LT_MAP_OPT_ERR_NULL_PTR;
            }
            slice::from_raw_parts_mut(frames_out, tfs.len()).copy_from_slice(tfs);
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// Creates an adaptive resolution-doubling preview voxel accumulator.
pub unsafe extern "C" fn lt_map_opt_preview_create(
    initial_voxel_m: f64,
    max_points: usize,
) -> *mut LtMapOptPreviewGridHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        match OnlinePreviewGrid::new(initial_voxel_m, max_points) {
            Ok(inner) => Box::into_raw(Box::new(LtMapOptPreviewGridHandle { inner })),
            Err(msg) => {
                set_last_error(msg);
                std::ptr::null_mut()
            }
        }
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic in lt_map_opt_preview_create");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
/// # Safety
/// `handle` must be null or returned by `lt_map_opt_preview_create`.
pub unsafe extern "C" fn lt_map_opt_preview_destroy(handle: *mut LtMapOptPreviewGridHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid pointer returned by `lt_map_opt_preview_create`.
pub unsafe extern "C" fn lt_map_opt_preview_reset(
    handle: *mut LtMapOptPreviewGridHandle,
    initial_voxel_m: f64,
    max_points: usize,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null preview handle");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        match h.inner.reset(initial_voxel_m, max_points) {
            Ok(()) => LT_MAP_OPT_OK,
            Err(msg) => {
                set_last_error(msg);
                LT_MAP_OPT_ERR_INVALID_ARG
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `pose`, and `body_points` (when `point_count > 0`) must be valid.
pub unsafe extern "C" fn lt_map_opt_preview_add_transformed(
    handle: *mut LtMapOptPreviewGridHandle,
    body_points: *const LtMapOptPoint,
    point_count: usize,
    pose: *const LtMapOptPose,
) -> i32 {
    ffi_guard(|| {
        let (Some(h), Some(p)) = (handle.as_mut(), pose.as_ref()) else {
            set_last_error("null handle or pose in lt_map_opt_preview_add_transformed");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if point_count > 0 && body_points.is_null() {
            set_last_error("null body_points with non-zero point_count");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let pts = if point_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(body_points, point_count)
        };
        h.inner.add_transformed_points(pts, *p);
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// `handle` may be null or a valid pointer.
pub unsafe extern "C" fn lt_map_opt_preview_point_count(
    handle: *const LtMapOptPreviewGridHandle,
) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle.as_ref().map_or(0, |h| h.inner.len())
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `handle` and `out_count` must be valid; `points_out` must hold `out_cap` elements.
pub unsafe extern "C" fn lt_map_opt_preview_copy_points(
    handle: *const LtMapOptPreviewGridHandle,
    points_out: *mut LtMapOptPoint,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let (Some(h), Some(cnt)) = (handle.as_ref(), out_count.as_mut()) else {
            set_last_error("null handle or out_count");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        *cnt = h.inner.len();
        if h.inner.len() > out_cap {
            set_last_error("points_out capacity insufficient");
            return LT_MAP_OPT_ERR_CAPACITY;
        }
        if h.inner.is_empty() {
            return LT_MAP_OPT_OK;
        }
        if points_out.is_null() {
            set_last_error("null points_out");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let dst = slice::from_raw_parts_mut(points_out, h.inner.len());
        match h.inner.copy_points_into(dst) {
            Ok(_) => LT_MAP_OPT_OK,
            Err(msg) => {
                set_last_error(msg);
                LT_MAP_OPT_ERR_CAPACITY
            }
        }
    })
}
