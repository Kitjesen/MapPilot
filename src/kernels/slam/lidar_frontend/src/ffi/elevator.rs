use std::panic::{catch_unwind, AssertUnwindSafe};

use crate::elevator::{
    apply_zupt_z, mode_exit, DoorDetector, LtSlamDoorConfig, LtSlamDoorOutput,
    LtSlamSelfExitConfig, LtSlamSelfExitFrame, LtSlamSelfExitOutput, SelfExitMachine,
};
use crate::esekf::LtSlamEskfState;
use crate::{
    ffi_guard, set_last_error, LtSlamDoorDetectorHandle, LtSlamSelfExitHandle,
    LT_SLAM_ERR_DEGENERATE, LT_SLAM_ERR_NULL_PTR, LT_SLAM_OK,
};

#[no_mangle]
pub extern "C" fn lt_slam_door_detector_create() -> *mut LtSlamDoorDetectorHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        Box::into_raw(Box::new(LtSlamDoorDetectorHandle {
            inner: DoorDetector::new(),
        }))
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic caught in lt_slam_door_detector_create");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_slam_door_detector_destroy(handle: *mut LtSlamDoorDetectorHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_slam_door_detector_process(
    handle: *mut LtSlamDoorDetectorHandle,
    points_xyz: *const f32,
    point_count: usize,
    timestamp: f64,
    state_p: *const f64,
    in_elevator: u8,
    elevator_trigger: u8,
    lidar_process_active: u8,
    config: *const LtSlamDoorConfig,
    out: *mut LtSlamDoorOutput,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null()
            || state_p.is_null()
            || config.is_null()
            || out.is_null()
            || (point_count > 0 && points_xyz.is_null())
        {
            set_last_error("lt_slam_door_detector_process: null pointer");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let detector = &mut (*handle).inner;
        let pts = if point_count == 0 {
            &[][..]
        } else {
            std::slice::from_raw_parts(points_xyz, point_count * 3)
        };
        let p_slice = std::slice::from_raw_parts(state_p, 3);
        let p = [p_slice[0], p_slice[1], p_slice[2]];
        *out = detector.process(
            pts,
            point_count,
            timestamp,
            p,
            in_elevator != 0,
            elevator_trigger != 0,
            lidar_process_active != 0,
            &*config,
        );
        LT_SLAM_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_slam_door_detector_last_distance(
    handle: *const LtSlamDoorDetectorHandle,
) -> f64 {
    if handle.is_null() {
        return -1.0;
    }
    (*handle).inner.last_filtered_max_distance()
}

#[no_mangle]
pub unsafe extern "C" fn lt_slam_elevator_mode_enter(
    handle: *mut LtSlamDoorDetectorHandle,
    state_inout: *mut LtSlamEskfState,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || state_inout.is_null() {
            set_last_error("lt_slam_elevator_mode_enter: null pointer");
            return LT_SLAM_ERR_NULL_PTR;
        }
        (*handle).inner.mode_enter(&mut *state_inout);
        LT_SLAM_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_slam_elevator_mode_exit(state_inout: *mut LtSlamEskfState) -> i32 {
    ffi_guard(|| {
        if state_inout.is_null() {
            set_last_error("lt_slam_elevator_mode_exit: null pointer");
            return LT_SLAM_ERR_NULL_PTR;
        }
        mode_exit(&mut *state_inout);
        LT_SLAM_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_slam_elevator_zupt_z(
    state_inout: *mut LtSlamEskfState,
    world_from_odom_col_major: *mut f64,
) -> i32 {
    ffi_guard(|| {
        if state_inout.is_null() {
            set_last_error("lt_slam_elevator_zupt_z: null pointer");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let wo_opt = if world_from_odom_col_major.is_null() {
            None
        } else {
            Some(&mut *(world_from_odom_col_major as *mut [f64; 16]))
        };
        match apply_zupt_z(&mut *state_inout, wo_opt) {
            Ok(()) => LT_SLAM_OK,
            Err(msg) => {
                set_last_error(msg);
                LT_SLAM_ERR_DEGENERATE
            }
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_slam_self_exit_create(window_size: usize) -> *mut LtSlamSelfExitHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        Box::into_raw(Box::new(LtSlamSelfExitHandle {
            inner: SelfExitMachine::new(window_size),
        }))
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic caught in lt_slam_self_exit_create");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_slam_self_exit_destroy(handle: *mut LtSlamSelfExitHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_slam_self_exit_process(
    handle: *mut LtSlamSelfExitHandle,
    frame: *const LtSlamSelfExitFrame,
    config: *const LtSlamSelfExitConfig,
    out: *mut LtSlamSelfExitOutput,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || frame.is_null() || config.is_null() || out.is_null() {
            set_last_error("lt_slam_self_exit_process: null pointer");
            return LT_SLAM_ERR_NULL_PTR;
        }
        *out = (*handle).inner.process(&*frame, &*config);
        LT_SLAM_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_slam_self_exit_invalidate_imu(
    handle: *mut LtSlamSelfExitHandle,
    out: *mut LtSlamSelfExitOutput,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            set_last_error("lt_slam_self_exit_invalidate_imu: null pointer");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let snap = (*handle).inner.invalidate_imu_continuity();
        if !out.is_null() {
            *out = snap;
        }
        LT_SLAM_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_slam_self_exit_reset(
    handle: *mut LtSlamSelfExitHandle,
    out: *mut LtSlamSelfExitOutput,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            set_last_error("lt_slam_self_exit_reset: null pointer");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let snap = (*handle).inner.reset();
        if !out.is_null() {
            *out = snap;
        }
        LT_SLAM_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_slam_self_exit_set_zupt_count(
    handle: *mut LtSlamSelfExitHandle,
    count: i32,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            set_last_error("lt_slam_self_exit_set_zupt_count: null pointer");
            return LT_SLAM_ERR_NULL_PTR;
        }
        (*handle).inner.set_stop_check_lidar_zupt_count(count);
        LT_SLAM_OK
    })
}
