use std::slice;

use crate::{
    ffi_guard, se3, set_last_error, LtMapOptPose, LT_MAP_OPT_ERR_INVALID_ARG,
    LT_MAP_OPT_ERR_NULL_PTR, LT_MAP_OPT_OK,
};

// ============================================================================
// 1. SE(3) Lie Algebra & Gravity Relative Factor Evaluation
// ============================================================================

#[no_mangle]
/// # Safety
/// `xi` must point to 6 readable `f64`s and `pose_out` to a valid `LtMapOptPose`.
pub unsafe extern "C" fn lt_map_opt_se3_exp(
    xi: *const f64,
    pose_out: *mut LtMapOptPose,
) -> i32 {
    ffi_guard(|| {
        if xi.is_null() || pose_out.is_null() {
            set_last_error("null pointer in lt_map_opt_se3_exp");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let s = slice::from_raw_parts(xi, 6);
        if !s.iter().all(|v| v.is_finite()) {
            set_last_error("non-finite xi in lt_map_opt_se3_exp");
            return LT_MAP_OPT_ERR_INVALID_ARG;
        }
        let arr = [s[0], s[1], s[2], s[3], s[4], s[5]];
        *pose_out = se3::se3_exp_pose(&arr);
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// `pose` must be a valid `LtMapOptPose` pointer and `xi_out` point to 6 writable `f64`s.
pub unsafe extern "C" fn lt_map_opt_se3_log(
    pose: *const LtMapOptPose,
    xi_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        let Some(p) = pose.as_ref() else {
            set_last_error("null pose in lt_map_opt_se3_log");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if xi_out.is_null() {
            set_last_error("null xi_out in lt_map_opt_se3_log");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        if !se3::is_valid_pose(*p) {
            set_last_error("invalid pose in lt_map_opt_se3_log");
            return LT_MAP_OPT_ERR_INVALID_ARG;
        }
        let xi = se3::se3_log_pose(*p);
        slice::from_raw_parts_mut(xi_out, 6).copy_from_slice(&xi);
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// `xi` must point to 6 readable `f64`s and `jr_inv_rm_out` to 36 writable `f64`s.
pub unsafe extern "C" fn lt_map_opt_se3_right_jacobian_inv(
    xi: *const f64,
    jr_inv_rm_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        if xi.is_null() || jr_inv_rm_out.is_null() {
            set_last_error("null pointer in lt_map_opt_se3_right_jacobian_inv");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let s = slice::from_raw_parts(xi, 6);
        if !s.iter().all(|v| v.is_finite()) {
            set_last_error("non-finite xi");
            return LT_MAP_OPT_ERR_INVALID_ARG;
        }
        let m = se3::se3_right_jacobian_inv(&[s[0], s[1], s[2], s[3], s[4], s[5]]);
        let dst = slice::from_raw_parts_mut(jr_inv_rm_out, 36);
        for r in 0..6 {
            dst[r * 6..(r + 1) * 6].copy_from_slice(&m[r]);
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// All non-null pointers must point to valid memory for their declared sizes.
pub unsafe extern "C" fn lt_map_opt_se3_between_eval(
    z_from_to: *const LtMapOptPose,
    from_pose: *const LtMapOptPose,
    to_pose: *const LtMapOptPose,
    err_out: *mut f64,
    h_from_rm_out: *mut f64,
    h_to_rm_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        let (Some(z), Some(f), Some(t)) = (z_from_to.as_ref(), from_pose.as_ref(), to_pose.as_ref())
        else {
            set_last_error("null pose in lt_map_opt_se3_between_eval");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if err_out.is_null() {
            set_last_error("null err_out in lt_map_opt_se3_between_eval");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        if !se3::is_valid_pose(*z) || !se3::is_valid_pose(*f) || !se3::is_valid_pose(*t) {
            set_last_error("invalid pose in lt_map_opt_se3_between_eval");
            return LT_MAP_OPT_ERR_INVALID_ARG;
        }
        let z_tf = se3::RigidTransform::from_pose(*z);
        let f_tf = se3::RigidTransform::from_pose(*f);
        let t_tf = se3::RigidTransform::from_pose(*t);
        let (err, hf, ht) = se3::se3_between_residual_and_jacobians(
            &z_tf.r, z_tf.t, &f_tf.r, f_tf.t, &t_tf.r, t_tf.t,
        );
        slice::from_raw_parts_mut(err_out, 6).copy_from_slice(&err);
        if !h_from_rm_out.is_null() {
            let dst = slice::from_raw_parts_mut(h_from_rm_out, 36);
            for r in 0..6 {
                dst[r * 6..(r + 1) * 6].copy_from_slice(&hf[r]);
            }
        }
        if !h_to_rm_out.is_null() {
            let dst = slice::from_raw_parts_mut(h_to_rm_out, 36);
            for r in 0..6 {
                dst[r * 6..(r + 1) * 6].copy_from_slice(&ht[r]);
            }
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// All pointers must be valid for their declared lengths (`from_state`/`to_state`: 4, `err_out`: 6,
/// `h_from_rm_out`/`h_to_rm_out`: 24 row-major 6x4).
pub unsafe extern "C" fn lt_map_opt_evaluate_gravity_relative(
    relative: *const LtMapOptPose,
    from_ref: *const LtMapOptPose,
    to_ref: *const LtMapOptPose,
    from_state: *const f64,
    to_state: *const f64,
    err_out: *mut f64,
    h_from_rm_out: *mut f64,
    h_to_rm_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        let (Some(rel), Some(fr), Some(tr)) =
            (relative.as_ref(), from_ref.as_ref(), to_ref.as_ref())
        else {
            set_last_error("null pose in lt_map_opt_evaluate_gravity_relative");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if from_state.is_null() || to_state.is_null() || err_out.is_null() {
            set_last_error("null state or err_out in lt_map_opt_evaluate_gravity_relative");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let fs = slice::from_raw_parts(from_state, 4);
        let ts = slice::from_raw_parts(to_state, 4);
        if !fs.iter().all(|v| v.is_finite()) || !ts.iter().all(|v| v.is_finite()) {
            set_last_error("non-finite state in lt_map_opt_evaluate_gravity_relative");
            return LT_MAP_OPT_ERR_INVALID_ARG;
        }
        let (err, hf, ht) = se3::evaluate_gravity_relative(
            *rel,
            *fr,
            *tr,
            [fs[0], fs[1], fs[2], fs[3]],
            [ts[0], ts[1], ts[2], ts[3]],
        );
        slice::from_raw_parts_mut(err_out, 6).copy_from_slice(&err);
        if !h_from_rm_out.is_null() {
            let dst = slice::from_raw_parts_mut(h_from_rm_out, 24);
            for r in 0..6 {
                dst[r * 4..(r + 1) * 4].copy_from_slice(&hf[r]);
            }
        }
        if !h_to_rm_out.is_null() {
            let dst = slice::from_raw_parts_mut(h_to_rm_out, 24);
            for r in 0..6 {
                dst[r * 4..(r + 1) * 4].copy_from_slice(&ht[r]);
            }
        }
        LT_MAP_OPT_OK
    })
}

