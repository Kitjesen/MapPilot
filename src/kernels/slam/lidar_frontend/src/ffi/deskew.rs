use std::slice;

use crate::{
    deskew, ffi_guard, set_last_error, LtSlamDeskewConfig, LtSlamEndState, LtSlamExtrinsic,
    LtSlamImuPose, LtSlamPoint, LtSlamRawTimedPoint, LT_SLAM_ERR_CAPACITY,
    LT_SLAM_ERR_INVALID_ARG, LT_SLAM_ERR_NULL_PTR, LT_SLAM_OK,
};

// ============================================================================
// 1. Point Selection & IMU Motion Undistortion C ABI
// ============================================================================

#[no_mangle]
/// # Safety
/// All non-null pointers must reference valid memory for their declared counts.
pub unsafe extern "C" fn lt_slam_select_timed_points(
    raw_points: *const LtSlamRawTimedPoint,
    raw_count: usize,
    config: *const LtSlamDeskewConfig,
    points_out: *mut LtSlamPoint,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if config.is_null() || out_count.is_null() {
            set_last_error("null config or out_count");
            return LT_SLAM_ERR_NULL_PTR;
        }
        *out_count = 0;
        if raw_count > 0 && raw_points.is_null() {
            set_last_error("null raw_points with non-zero raw_count");
            return LT_SLAM_ERR_NULL_PTR;
        }
        if out_cap > 0 && points_out.is_null() {
            set_last_error("null points_out with non-zero out_cap");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let raw_slice = if raw_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(raw_points, raw_count)
        };
        let dst_slice = if out_cap == 0 {
            &mut []
        } else {
            slice::from_raw_parts_mut(points_out, out_cap)
        };
        match deskew::select_timed_points(raw_slice, &*config, dst_slice) {
            Ok(n) => {
                *out_count = n;
                LT_SLAM_OK
            }
            Err(msg) => {
                set_last_error(msg);
                if msg.contains("capacity") {
                    LT_SLAM_ERR_CAPACITY
                } else {
                    LT_SLAM_ERR_INVALID_ARG
                }
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// All non-null pointers must reference valid memory for their declared counts.
pub unsafe extern "C" fn lt_slam_undistort_scan_points(
    points_inout: *mut LtSlamPoint,
    point_count: usize,
    extrinsic: *const LtSlamExtrinsic,
    imu_poses: *const LtSlamImuPose,
    imu_pose_count: usize,
    end_state: *const LtSlamEndState,
) -> i32 {
    ffi_guard(|| {
        if extrinsic.is_null() || end_state.is_null() || (imu_pose_count > 0 && imu_poses.is_null())
        {
            set_last_error("null extrinsic, imu_poses, or end_state");
            return LT_SLAM_ERR_NULL_PTR;
        }
        if point_count > 0 && points_inout.is_null() {
            set_last_error("null points_inout with non-zero point_count");
            return LT_SLAM_ERR_NULL_PTR;
        }
        if imu_pose_count == 0 {
            set_last_error("imu_pose_count must be >= 1");
            return LT_SLAM_ERR_INVALID_ARG;
        }
        let pts = if point_count == 0 {
            &mut []
        } else {
            slice::from_raw_parts_mut(points_inout, point_count)
        };
        let poses = slice::from_raw_parts(imu_poses, imu_pose_count);
        match deskew::undistort_scan_points(pts, &*extrinsic, poses, &*end_state) {
            Ok(()) => LT_SLAM_OK,
            Err(msg) => {
                set_last_error(msg);
                LT_SLAM_ERR_INVALID_ARG
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// `points_buf` must point to at least `point_count * stride_floats` writable `f32`s.
pub unsafe extern "C" fn lt_slam_undistort_scan_strided(
    points_buf: *mut f32,
    point_count: usize,
    stride_floats: usize,
    xyz_offset_floats: usize,
    curvature_offset_floats: usize,
    extrinsic: *const LtSlamExtrinsic,
    imu_poses: *const LtSlamImuPose,
    imu_pose_count: usize,
    end_state: *const LtSlamEndState,
) -> i32 {
    ffi_guard(|| {
        if extrinsic.is_null() || end_state.is_null() || (imu_pose_count > 0 && imu_poses.is_null())
        {
            set_last_error("null extrinsic, imu_poses, or end_state");
            return LT_SLAM_ERR_NULL_PTR;
        }
        if point_count > 0 && points_buf.is_null() {
            set_last_error("null points_buf with non-zero point_count");
            return LT_SLAM_ERR_NULL_PTR;
        }
        if imu_pose_count == 0 {
            set_last_error("imu_pose_count must be >= 1");
            return LT_SLAM_ERR_INVALID_ARG;
        }
        let Some(total_floats) = point_count.checked_mul(stride_floats) else {
            set_last_error("point_count * stride_floats overflow");
            return LT_SLAM_ERR_INVALID_ARG;
        };
        let buf = if total_floats == 0 {
            &mut []
        } else {
            slice::from_raw_parts_mut(points_buf, total_floats)
        };
        let poses = slice::from_raw_parts(imu_poses, imu_pose_count);
        match deskew::undistort_scan_strided(
            buf,
            point_count,
            stride_floats,
            xyz_offset_floats,
            curvature_offset_floats,
            &*extrinsic,
            poses,
            &*end_state,
        ) {
            Ok(()) => LT_SLAM_OK,
            Err(msg) => {
                set_last_error(msg);
                LT_SLAM_ERR_INVALID_ARG
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// `raw_xyzit` must hold `raw_count * 5` readable `f32`s `(x, y, z, intensity, rel_time_s)`.
pub unsafe extern "C" fn lt_slam_undistort_scan_raw(
    raw_xyzit: *const f32,
    raw_count: usize,
    config: *const LtSlamDeskewConfig,
    extrinsic: *const LtSlamExtrinsic,
    imu_poses: *const LtSlamImuPose,
    imu_pose_count: usize,
    end_state: *const LtSlamEndState,
    points_out: *mut LtSlamPoint,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if config.is_null()
            || extrinsic.is_null()
            || end_state.is_null()
            || out_count.is_null()
            || (imu_pose_count > 0 && imu_poses.is_null())
        {
            set_last_error("null pointer in lt_slam_undistort_scan_raw");
            return LT_SLAM_ERR_NULL_PTR;
        }
        *out_count = 0;
        if raw_count > 0 && raw_xyzit.is_null() {
            set_last_error("null raw_xyzit with non-zero raw_count");
            return LT_SLAM_ERR_NULL_PTR;
        }
        if out_cap > 0 && points_out.is_null() {
            set_last_error("null points_out with non-zero out_cap");
            return LT_SLAM_ERR_NULL_PTR;
        }
        if imu_pose_count == 0 {
            set_last_error("imu_pose_count must be >= 1");
            return LT_SLAM_ERR_INVALID_ARG;
        }
        let Some(raw_floats) = raw_count.checked_mul(5) else {
            set_last_error("raw_count * 5 overflow");
            return LT_SLAM_ERR_INVALID_ARG;
        };
        let raw_slice = if raw_floats == 0 {
            &[]
        } else {
            slice::from_raw_parts(raw_xyzit, raw_floats)
        };
        let dst_slice = if out_cap == 0 {
            &mut []
        } else {
            slice::from_raw_parts_mut(points_out, out_cap)
        };
        let poses = slice::from_raw_parts(imu_poses, imu_pose_count);
        match deskew::undistort_scan_raw(
            raw_slice,
            raw_count,
            &*config,
            &*extrinsic,
            poses,
            &*end_state,
            dst_slice,
        ) {
            Ok(n) => {
                *out_count = n;
                LT_SLAM_OK
            }
            Err(msg) => {
                set_last_error(msg);
                if msg.contains("capacity") {
                    LT_SLAM_ERR_CAPACITY
                } else {
                    LT_SLAM_ERR_INVALID_ARG
                }
            }
        }
    })
}

