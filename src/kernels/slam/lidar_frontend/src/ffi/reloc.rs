use std::ffi::{c_char, CStr};
use std::path::Path;
use std::slice;

use crate::{
    ffi_guard, reloc_core, LtSlamPose3d, LtSlamSavedCandidateEval, LtSlamSavedSelectResult,
    LT_SLAM_ERR_CAPACITY, LT_SLAM_ERR_INVALID_ARG, LT_SLAM_ERR_NULL_PTR, LT_SLAM_OK,
};

#[no_mangle]
/// # Safety
/// `pose` and `mat_col_major_out` (16 `f32`s) must be valid pointers.
pub unsafe extern "C" fn lt_slam_reloc_pose_to_matrix(
    pose: *const LtSlamPose3d,
    mat_col_major_out: *mut f32,
) -> i32 {
    ffi_guard(|| {
        let Some(p) = pose.as_ref() else {
            return LT_SLAM_ERR_NULL_PTR;
        };
        if mat_col_major_out.is_null() {
            return LT_SLAM_ERR_NULL_PTR;
        }
        let dst = &mut *(mat_col_major_out as *mut [f32; 16]);
        *dst = reloc_core::pose_to_matrix(p);
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `mat_col_major` (16 `f32`s) and `pose_out` must be valid pointers.
pub unsafe extern "C" fn lt_slam_reloc_matrix_to_pose(
    mat_col_major: *const f32,
    pose_out: *mut LtSlamPose3d,
) -> i32 {
    ffi_guard(|| {
        if mat_col_major.is_null() || pose_out.is_null() {
            return LT_SLAM_ERR_NULL_PTR;
        }
        let m = &*(mat_col_major as *const [f32; 16]);
        *pose_out = reloc_core::matrix_to_pose(m);
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `odom_body` and `rot_row_major_out` (9 `f64`s) must be valid pointers.
pub unsafe extern "C" fn lt_slam_reloc_body_to_gravity(
    odom_body: *const LtSlamPose3d,
    rot_row_major_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        let Some(odom) = odom_body.as_ref() else {
            return LT_SLAM_ERR_NULL_PTR;
        };
        if rot_row_major_out.is_null() {
            return LT_SLAM_ERR_NULL_PTR;
        }
        let dst = &mut *(rot_row_major_out as *mut [f64; 9]);
        *dst = reloc_core::body_to_gravity_frame(odom);
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `map_body_col_major` (16 `f32`s), `odom_body`, and `out_col_major` (16 `f32`s) must be valid.
pub unsafe extern "C" fn lt_slam_reloc_with_measured_tilt(
    map_body_col_major: *const f32,
    odom_body: *const LtSlamPose3d,
    out_col_major: *mut f32,
) -> i32 {
    ffi_guard(|| {
        let Some(odom) = odom_body.as_ref() else {
            return LT_SLAM_ERR_NULL_PTR;
        };
        if map_body_col_major.is_null() || out_col_major.is_null() {
            return LT_SLAM_ERR_NULL_PTR;
        }
        let m = &*(map_body_col_major as *const [f32; 16]);
        let dst = &mut *(out_col_major as *mut [f32; 16]);
        *dst = reloc_core::with_measured_tilt(m, odom);
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// All pointers must be valid.
pub unsafe extern "C" fn lt_slam_reloc_compose_map_odom(
    map_body_col_major: *const f32,
    odom_body: *const LtSlamPose3d,
    map_body_out: *mut LtSlamPose3d,
    map_odom_out: *mut LtSlamPose3d,
) -> i32 {
    ffi_guard(|| {
        let Some(odom) = odom_body.as_ref() else {
            return LT_SLAM_ERR_NULL_PTR;
        };
        if map_body_col_major.is_null() || map_body_out.is_null() || map_odom_out.is_null() {
            return LT_SLAM_ERR_NULL_PTR;
        }
        let m = &*(map_body_col_major as *const [f32; 16]);
        let (mb, mo) = reloc_core::compose_map_odom(m, odom);
        *map_body_out = mb;
        *map_odom_out = mo;
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `map_pcd_path_utf8` and `count_out` must be valid; `poses_out` must hold `capacity` entries.
pub unsafe extern "C" fn lt_slam_reloc_load_saved_poses(
    map_pcd_path_utf8: *const c_char,
    poses_out: *mut LtSlamPose3d,
    capacity: usize,
    count_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if map_pcd_path_utf8.is_null() || count_out.is_null() {
            return LT_SLAM_ERR_NULL_PTR;
        }
        let Ok(path_str) = CStr::from_ptr(map_pcd_path_utf8).to_str() else {
            return LT_SLAM_ERR_INVALID_ARG;
        };
        let poses = reloc_core::load_saved_pose_candidates(Path::new(path_str));
        *count_out = poses.len();
        if poses.is_empty() {
            return LT_SLAM_OK;
        }
        if poses.len() > capacity {
            return LT_SLAM_ERR_CAPACITY;
        }
        if poses_out.is_null() {
            return LT_SLAM_ERR_NULL_PTR;
        }
        slice::from_raw_parts_mut(poses_out, poses.len()).copy_from_slice(&poses);
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `candidates` must point to `count` entries when `count > 0`; `odom_body` and `out` must be valid.
pub unsafe extern "C" fn lt_slam_reloc_select_saved_pose(
    candidates: *const LtSlamSavedCandidateEval,
    count: usize,
    odom_body: *const LtSlamPose3d,
    out: *mut LtSlamSavedSelectResult,
) -> i32 {
    ffi_guard(|| {
        let Some(odom) = odom_body.as_ref() else {
            return LT_SLAM_ERR_NULL_PTR;
        };
        if out.is_null() || (count > 0 && candidates.is_null()) {
            return LT_SLAM_ERR_NULL_PTR;
        }
        let slice_c = if count == 0 {
            &[]
        } else {
            slice::from_raw_parts(candidates, count)
        };
        *out = reloc_core::select_saved_pose_candidate(slice_c, odom);
        LT_SLAM_OK
    })
}
