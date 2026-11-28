use std::slice;

use crate::{
    esekf, ffi_guard, set_last_error, LtSlamEskfNoise, LtSlamEskfState,
    LT_SLAM_ERR_DEGENERATE, LT_SLAM_ERR_INVALID_ARG, LT_SLAM_ERR_NULL_PTR, LT_SLAM_OK,
};

// ============================================================================
// 5. ESEKF 21-State Kinematics Propagation & IEKF / Joseph Update C ABI
// ============================================================================

#[no_mangle]
/// # Safety
/// `ang_vel` must point to 3 `f64`s; `r_out_rm` must point to 9 writable `f64`s.
pub unsafe extern "C" fn lt_slam_esekf_so3_exp(
    ang_vel: *const f64,
    dt: f64,
    r_out_rm: *mut f64,
) -> i32 {
    ffi_guard(|| {
        if ang_vel.is_null() || r_out_rm.is_null() {
            set_last_error("null pointer in lt_slam_esekf_so3_exp");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let w = [*ang_vel, *ang_vel.add(1), *ang_vel.add(2)];
        match esekf::so3_exp(w, dt) {
            Some(r) => {
                let dst = slice::from_raw_parts_mut(r_out_rm, 9);
                dst[0] = r[0][0];
                dst[1] = r[0][1];
                dst[2] = r[0][2];
                dst[3] = r[1][0];
                dst[4] = r[1][1];
                dst[5] = r[1][2];
                dst[6] = r[2][0];
                dst[7] = r[2][1];
                dst[8] = r[2][2];
                LT_SLAM_OK
            }
            None => {
                set_last_error("non-finite input in lt_slam_esekf_so3_exp");
                LT_SLAM_ERR_INVALID_ARG
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// `r_rm` must point to 9 `f64`s; `phi_out` must point to 3 writable `f64`s.
pub unsafe extern "C" fn lt_slam_esekf_so3_log(r_rm: *const f64, phi_out: *mut f64) -> i32 {
    ffi_guard(|| {
        if r_rm.is_null() || phi_out.is_null() {
            set_last_error("null pointer in lt_slam_esekf_so3_log");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let r = &*(r_rm as *const [f64; 9]);
        match esekf::so3_log_row_major(r) {
            Some(phi) => {
                let dst = slice::from_raw_parts_mut(phi_out, 3);
                dst.copy_from_slice(&phi);
                LT_SLAM_OK
            }
            None => {
                set_last_error("invalid rotation matrix in lt_slam_esekf_so3_log");
                LT_SLAM_ERR_INVALID_ARG
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// `s1`, `s2` must be valid pointers; `err_out` must point to 21 writable `f64`s.
pub unsafe extern "C" fn lt_slam_esekf_error_state(
    s1: *const LtSlamEskfState,
    s2: *const LtSlamEskfState,
    err_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        let (Some(a), Some(b)) = (s1.as_ref(), s2.as_ref()) else {
            set_last_error("null state pointer in lt_slam_esekf_error_state");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if err_out.is_null() {
            set_last_error("null err_out in lt_slam_esekf_error_state");
            return LT_SLAM_ERR_NULL_PTR;
        }
        match esekf::error_state(a, b) {
            Ok(es) => {
                let dst = slice::from_raw_parts_mut(err_out, esekf::STATE_DIM);
                dst.copy_from_slice(&es);
                LT_SLAM_OK
            }
            Err(msg) => {
                set_last_error(msg);
                LT_SLAM_ERR_INVALID_ARG
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// All pointers must be non-null and valid (`acc_b` and `gyr_b` hold 3 `f64`s).
pub unsafe extern "C" fn lt_slam_esekf_predict(
    prev: *const LtSlamEskfState,
    acc_b: *const f64,
    gyr_b: *const f64,
    dt: f64,
    stamp: f64,
    noise: *const LtSlamEskfNoise,
    next_out: *mut LtSlamEskfState,
) -> i32 {
    ffi_guard(|| {
        let (Some(p), Some(n), Some(dst)) = (prev.as_ref(), noise.as_ref(), next_out.as_mut())
        else {
            set_last_error("null state/noise pointer in lt_slam_esekf_predict");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if acc_b.is_null() || gyr_b.is_null() {
            set_last_error("null IMU vector in lt_slam_esekf_predict");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let acc = [*acc_b, *acc_b.add(1), *acc_b.add(2)];
        let gyr = [*gyr_b, *gyr_b.add(1), *gyr_b.add(2)];
        match esekf::predict(p, acc, gyr, dt, stamp, n) {
            Ok(nxt) => {
                *dst = nxt;
                LT_SLAM_OK
            }
            Err(msg) => {
                set_last_error(msg);
                LT_SLAM_ERR_INVALID_ARG
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// All pointers must reference valid contiguous arrays of their declared sizes.
pub unsafe extern "C" fn lt_slam_esekf_pose6_iter_step(
    prior: *const LtSlamEskfState,
    s_next_inout: *mut LtSlamEskfState,
    hth_rm: *const f64,
    htr: *const f64,
    lidar_prior_scale: f64,
    update_x_out: *mut f64,
    k_x_rm_out: *mut f64,
    p_iter_rm_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        let (Some(pr), Some(sn)) = (prior.as_ref(), s_next_inout.as_mut()) else {
            set_last_error("null state in lt_slam_esekf_pose6_iter_step");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if hth_rm.is_null()
            || htr.is_null()
            || update_x_out.is_null()
            || k_x_rm_out.is_null()
            || p_iter_rm_out.is_null()
        {
            set_last_error("null matrix pointer in lt_slam_esekf_pose6_iter_step");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let hth = &*(hth_rm as *const [f64; 36]);
        let hr = &*(htr as *const [f64; 6]);
        let ux = &mut *(update_x_out as *mut [f64; 21]);
        let kx = &mut *(k_x_rm_out as *mut [f64; 126]);
        let pi = &mut *(p_iter_rm_out as *mut [f64; 441]);
        match esekf::pose6_iter_step(pr, sn, hth, hr, lidar_prior_scale, ux, kx, pi) {
            Ok(()) => LT_SLAM_OK,
            Err(msg) => {
                set_last_error(msg);
                if msg.contains("singular") {
                    LT_SLAM_ERR_DEGENERATE
                } else {
                    LT_SLAM_ERR_INVALID_ARG
                }
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// All pointers must reference valid contiguous arrays (`21`, `441`, `126`, `441` `f64`s).
pub unsafe extern "C" fn lt_slam_esekf_pose6_finalize_cov(
    final_update_x: *const f64,
    final_iter_p_rm: *const f64,
    final_k_x_rm: *const f64,
    cov_out_rm: *mut f64,
) -> i32 {
    ffi_guard(|| {
        if final_update_x.is_null()
            || final_iter_p_rm.is_null()
            || final_k_x_rm.is_null()
            || cov_out_rm.is_null()
        {
            set_last_error("null pointer in lt_slam_esekf_pose6_finalize_cov");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let ux = &*(final_update_x as *const [f64; 21]);
        let pi = &*(final_iter_p_rm as *const [f64; 441]);
        let kx = &*(final_k_x_rm as *const [f64; 126]);
        let out = &mut *(cov_out_rm as *mut [f64; 441]);
        match esekf::pose6_finalize_cov(ux, pi, kx, out) {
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
/// All pointers must reference valid contiguous arrays for `meas_count` measurements.
pub unsafe extern "C" fn lt_slam_esekf_full21_iter_step(
    prior: *const LtSlamEskfState,
    s_next_inout: *mut LtSlamEskfState,
    h_rm: *const f64,
    z: *const f64,
    inv_var: *const f64,
    meas_count: usize,
    lidar_prior_scale: f64,
    update_x_out: *mut f64,
    p_post_rm_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        let (Some(pr), Some(sn)) = (prior.as_ref(), s_next_inout.as_mut()) else {
            set_last_error("null state in lt_slam_esekf_full21_iter_step");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if update_x_out.is_null() || p_post_rm_out.is_null() {
            set_last_error("null output in lt_slam_esekf_full21_iter_step");
            return LT_SLAM_ERR_NULL_PTR;
        }
        if meas_count > 0 && (h_rm.is_null() || z.is_null() || inv_var.is_null()) {
            set_last_error("null measurement array with non-zero meas_count");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let Some(h_len) = meas_count.checked_mul(esekf::STATE_DIM) else {
            set_last_error("meas_count * 21 overflow");
            return LT_SLAM_ERR_INVALID_ARG;
        };
        let h_slice = if h_len == 0 {
            &[]
        } else {
            slice::from_raw_parts(h_rm, h_len)
        };
        let z_slice = if meas_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(z, meas_count)
        };
        let iv_slice = if meas_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(inv_var, meas_count)
        };
        let ux = &mut *(update_x_out as *mut [f64; 21]);
        let pp = &mut *(p_post_rm_out as *mut [f64; 441]);
        match esekf::full21_iter_step(
            pr,
            sn,
            h_slice,
            z_slice,
            iv_slice,
            meas_count,
            lidar_prior_scale,
            ux,
            pp,
        ) {
            Ok(()) => LT_SLAM_OK,
            Err(msg) => {
                set_last_error(msg);
                if msg.contains("singular") {
                    LT_SLAM_ERR_DEGENERATE
                } else {
                    LT_SLAM_ERR_INVALID_ARG
                }
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// `state_inout`, `h_rm` (`meas_dim * 21`), `r_vec` (`meas_dim`), and `r_cov_rm` (`meas_dim * meas_dim`)
/// must be valid pointers for `1 <= meas_dim <= 6`.
pub unsafe extern "C" fn lt_slam_esekf_joseph_update(
    state_inout: *mut LtSlamEskfState,
    meas_dim: usize,
    h_rm: *const f64,
    r_vec: *const f64,
    r_cov_rm: *const f64,
) -> i32 {
    ffi_guard(|| {
        let Some(st) = state_inout.as_mut() else {
            set_last_error("null state_inout in lt_slam_esekf_joseph_update");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if meas_dim == 0 || meas_dim > 6 {
            set_last_error("meas_dim must be in 1..=6");
            return LT_SLAM_ERR_INVALID_ARG;
        }
        if h_rm.is_null() || r_vec.is_null() || r_cov_rm.is_null() {
            set_last_error("null measurement pointer in lt_slam_esekf_joseph_update");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let h_slice = slice::from_raw_parts(h_rm, meas_dim * esekf::STATE_DIM);
        let r_slice = slice::from_raw_parts(r_vec, meas_dim);
        let rcov_slice = slice::from_raw_parts(r_cov_rm, meas_dim * meas_dim);
        match esekf::joseph_update(st, meas_dim, h_slice, r_slice, rcov_slice) {
            Ok(()) => LT_SLAM_OK,
            Err(msg) => {
                set_last_error(msg);
                if msg.contains("singular") {
                    LT_SLAM_ERR_DEGENERATE
                } else {
                    LT_SLAM_ERR_INVALID_ARG
                }
            }
        }
    })
}

