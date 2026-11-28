use std::panic::{catch_unwind, AssertUnwindSafe};
use std::slice;

use crate::{
    correspondence, ffi_guard, set_last_error, LtSlamEskfState, LtSlamExtrinsic,
    LtSlamHybridMapPoint, LtSlamHybridPointBucketSpan, LtSlamHybridPointMatch,
    LtSlamIkdMapHandle, LtSlamLocalizabilityResult, LtSlamMatchCacheHandle, LtSlamMatchEvalResult,
    LtSlamMatchParams, LtSlamPoint, ScanMatchCache, LT_SLAM_ERR_CAPACITY,
    LT_SLAM_ERR_DEGENERATE, LT_SLAM_ERR_INVALID_ARG, LT_SLAM_ERR_NULL_PTR, LT_SLAM_ERR_PANIC,
    LT_SLAM_OK,
};

// ============================================================================
// 7. Localizability, Hybrid Correspondence & Batch Scan-to-Map Matching C ABI
// ============================================================================

#[no_mangle]
/// # Safety
/// `world_from_imu_rm` must hold 9 `f64`s; `pose_jacobian_rm` (`row_count * 6`) and
/// `inverse_variances` (`row_count`) must be valid when `row_count > 0`.
pub unsafe extern "C" fn lt_slam_analyze_localizability(
    pose_jacobian_rm: *const f64,
    inverse_variances: *const f64,
    row_count: usize,
    world_from_imu_rm: *const f64,
    out: *mut LtSlamLocalizabilityResult,
) -> i32 {
    ffi_guard(|| {
        let Some(dst) = out.as_mut() else {
            set_last_error("null out in lt_slam_analyze_localizability");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if world_from_imu_rm.is_null() {
            set_last_error("null world_from_imu_rm");
            return LT_SLAM_ERR_NULL_PTR;
        }
        if row_count > 0 && (pose_jacobian_rm.is_null() || inverse_variances.is_null()) {
            set_last_error("null jacobian or weights with non-zero row_count");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let Some(h_len) = row_count.checked_mul(6) else {
            set_last_error("row_count * 6 overflow");
            return LT_SLAM_ERR_INVALID_ARG;
        };
        let h_slice = if h_len == 0 {
            &[]
        } else {
            slice::from_raw_parts(pose_jacobian_rm, h_len)
        };
        let w_slice = if row_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(inverse_variances, row_count)
        };
        let r_wi = &*(world_from_imu_rm as *const [f64; 9]);
        *dst = correspondence::analyze_localizability(h_slice, w_slice, row_count, r_wi);
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `point_lidar` (3), `corr_q_wxyz` (4), and `corr_t` (3) must be valid pointers.
pub unsafe extern "C" fn lt_slam_hybrid_point_gate_squared(
    point_lidar: *const f64,
    corr_q_wxyz: *const f64,
    corr_t: *const f64,
    initial_threshold: f64,
) -> f64 {
    match catch_unwind(AssertUnwindSafe(|| {
        if point_lidar.is_null() || corr_q_wxyz.is_null() || corr_t.is_null() {
            return 0.0;
        }
        let p = &*(point_lidar as *const [f64; 3]);
        let q = &*(corr_q_wxyz as *const [f64; 4]);
        let t = &*(corr_t as *const [f64; 3]);
        correspondence::hybrid_point_gate_squared(*p, *q, *t, initial_threshold)
    })) {
        Ok(v) => v,
        Err(_) => 0.0,
    }
}

#[no_mangle]
pub extern "C" fn lt_slam_hybrid_discretization_variance(
    candidate_roots: usize,
    candidate_points: usize,
) -> f64 {
    correspondence::hybrid_discretization_variance(candidate_roots, candidate_points)
}

#[no_mangle]
/// # Safety
/// All pointers must reference valid memory for their declared sizes.
pub unsafe extern "C" fn lt_slam_linearize_hybrid_point(
    query: *const f64,
    target: *const LtSlamHybridMapPoint,
    sensor_cov_rm: *const f64,
    discretization_variance: f64,
    weight: f64,
    dir_out: *mut f64,
    residual_out: *mut f64,
    variance_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        if query.is_null()
            || target.is_null()
            || sensor_cov_rm.is_null()
            || dir_out.is_null()
            || residual_out.is_null()
            || variance_out.is_null()
        {
            set_last_error("null pointer in lt_slam_linearize_hybrid_point");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let q = &*(query as *const [f64; 3]);
        let sc = &*(sensor_cov_rm as *const [f64; 9]);
        match correspondence::linearize_hybrid_point(
            *q,
            &*target,
            sc,
            discretization_variance,
            weight,
        ) {
            correspondence::LinearizeResult::Valid {
                direction,
                residual,
                variance,
            } => {
                slice::from_raw_parts_mut(dir_out, 3).copy_from_slice(&direction);
                *residual_out = residual;
                *variance_out = variance;
                LT_SLAM_OK
            }
            correspondence::LinearizeResult::Rejected { residual, .. } => {
                *residual_out = residual;
                LT_SLAM_ERR_DEGENERATE
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// All array pointers must reference valid memory for their declared counts.
pub unsafe extern "C" fn lt_slam_find_hybrid_point_match(
    query: *const f64,
    buckets: *const LtSlamHybridPointBucketSpan,
    bucket_count: usize,
    bucket_points: *const LtSlamHybridMapPoint,
    bucket_point_count: usize,
    candidates: *const usize,
    candidate_count: usize,
    max_distance_squared: f64,
    prune: u8,
    out: *mut LtSlamHybridPointMatch,
) -> i32 {
    ffi_guard(|| {
        let Some(dst) = out.as_mut() else {
            set_last_error("null out in lt_slam_find_hybrid_point_match");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if query.is_null()
            || (bucket_count > 0 && buckets.is_null())
            || (bucket_point_count > 0 && bucket_points.is_null())
            || (candidate_count > 0 && candidates.is_null())
        {
            set_last_error("null input in lt_slam_find_hybrid_point_match");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let q = &*(query as *const [f64; 3]);
        let b_slice = if bucket_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(buckets, bucket_count)
        };
        let p_slice = if bucket_point_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(bucket_points, bucket_point_count)
        };
        let c_slice = if candidate_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(candidates, candidate_count)
        };
        match correspondence::find_hybrid_point_match_flat(
            *q,
            b_slice,
            p_slice,
            c_slice,
            max_distance_squared,
            prune != 0,
        ) {
            Ok(res) => {
                *dst = res;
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
pub extern "C" fn lt_slam_match_cache_create() -> *mut LtSlamMatchCacheHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        Box::into_raw(Box::new(LtSlamMatchCacheHandle {
            inner: ScanMatchCache::new(),
        }))
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic in lt_slam_match_cache_create");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
/// # Safety
/// `handle` must be null or returned by `lt_slam_match_cache_create`.
pub unsafe extern "C" fn lt_slam_match_cache_destroy(handle: *mut LtSlamMatchCacheHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// `cache` and `extrinsic` must be valid; `lidar_points` must hold `point_count` elements when non-zero.
pub unsafe extern "C" fn lt_slam_match_cache_prepare(
    cache: *mut LtSlamMatchCacheHandle,
    lidar_points: *const LtSlamPoint,
    point_count: usize,
    extrinsic: *const LtSlamExtrinsic,
) -> i32 {
    ffi_guard(|| {
        let (Some(c), Some(ext)) = (cache.as_mut(), extrinsic.as_ref()) else {
            set_last_error("null cache or extrinsic");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if point_count > 0 && lidar_points.is_null() {
            set_last_error("null lidar_points with non-zero point_count");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let pts = if point_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(lidar_points, point_count)
        };
        match c.inner.prepare(pts, ext) {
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
/// `cache` must be a valid handle returned by `lt_slam_match_cache_create`.
pub unsafe extern "C" fn lt_slam_match_cache_set_sensor_noise(
    cache: *mut LtSlamMatchCacheHandle,
    range_sigma_m: f64,
    angle_sigma_deg: f64,
) -> i32 {
    ffi_guard(|| {
        let Some(c) = cache.as_mut() else {
            set_last_error("null cache in lt_slam_match_cache_set_sensor_noise");
            return LT_SLAM_ERR_NULL_PTR;
        };
        match c.inner.set_sensor_noise(range_sigma_m, angle_sigma_deg) {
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
/// All pointers must be valid.
pub unsafe extern "C" fn lt_slam_ikdmap_evaluate_matches_and_accumulate_pose6(
    map: *mut LtSlamIkdMapHandle,
    cache: *mut LtSlamMatchCacheHandle,
    state: *const LtSlamEskfState,
    params: *const LtSlamMatchParams,
    result_out: *mut LtSlamMatchEvalResult,
) -> i32 {
    ffi_guard(|| {
        let (Some(m), Some(c), Some(st), Some(p), Some(dst)) = (
            map.as_ref(),
            cache.as_mut(),
            state.as_ref(),
            params.as_ref(),
            result_out.as_mut(),
        ) else {
            set_last_error("null pointer in lt_slam_ikdmap_evaluate_matches_and_accumulate_pose6");
            return LT_SLAM_ERR_NULL_PTR;
        };
        let Ok(mut map_guard) = m.inner.lock() else {
            set_last_error("poisoned ikdmap lock");
            return LT_SLAM_ERR_PANIC;
        };
        match c.inner.evaluate_and_accumulate_pose6(&mut map_guard, st, p) {
            Ok(res) => {
                *dst = res;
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
/// All pointers must reference valid arrays (`update_x_out`: 21, `p_post_rm_out`: 441).
pub unsafe extern "C" fn lt_slam_esekf_full21_iter_step_from_cache(
    cache: *mut LtSlamMatchCacheHandle,
    prior: *const LtSlamEskfState,
    s_next_inout: *mut LtSlamEskfState,
    lidar_prior_scale: f64,
    update_x_out: *mut f64,
    p_post_rm_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        let (Some(c), Some(pr), Some(sn)) = (cache.as_mut(), prior.as_ref(), s_next_inout.as_mut())
        else {
            set_last_error("null pointer in lt_slam_esekf_full21_iter_step_from_cache");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if update_x_out.is_null() || p_post_rm_out.is_null() {
            set_last_error("null output in lt_slam_esekf_full21_iter_step_from_cache");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let ux = &mut *(update_x_out as *mut [f64; 21]);
        let pp = &mut *(p_post_rm_out as *mut [f64; 441]);
        match c.inner.full21_iter_step(pr, sn, lidar_prior_scale, ux, pp) {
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
/// `cache`, `world_from_imu_rm` (9 `f64`s), and `out` must be valid pointers.
pub unsafe extern "C" fn lt_slam_match_cache_analyze_localizability(
    cache: *const LtSlamMatchCacheHandle,
    world_from_imu_rm: *const f64,
    out: *mut LtSlamLocalizabilityResult,
) -> i32 {
    ffi_guard(|| {
        let (Some(c), Some(dst)) = (cache.as_ref(), out.as_mut()) else {
            set_last_error("null cache or out in lt_slam_match_cache_analyze_localizability");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if world_from_imu_rm.is_null() {
            set_last_error("null world_from_imu_rm");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let r_wi = &*(world_from_imu_rm as *const [f64; 9]);
        *dst = c.inner.analyze_localizability(r_wi);
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// Non-null output buffers must hold `row_cap * 6` (`h_pose_rm_out`) and `row_cap` (`residuals_out`, `inv_var_out`).
pub unsafe extern "C" fn lt_slam_match_cache_read_packed(
    cache: *const LtSlamMatchCacheHandle,
    h_pose_rm_out: *mut f64,
    residuals_out: *mut f64,
    inv_var_out: *mut f64,
    row_cap: usize,
    row_count_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let Some(c) = cache.as_ref() else {
            set_last_error("null cache handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if row_count_out.is_null() {
            set_last_error("null row_count_out");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let (h_pose, res, inv_var, rows) = c.inner.valid_packed();
        *row_count_out = rows;
        if rows > row_cap {
            return LT_SLAM_ERR_CAPACITY;
        }
        if rows > 0 {
            if !h_pose_rm_out.is_null() {
                slice::from_raw_parts_mut(h_pose_rm_out, rows * 6)
                    .copy_from_slice(&h_pose[..rows * 6]);
            }
            if !residuals_out.is_null() {
                slice::from_raw_parts_mut(residuals_out, rows).copy_from_slice(&res[..rows]);
            }
            if !inv_var_out.is_null() {
                slice::from_raw_parts_mut(inv_var_out, rows).copy_from_slice(&inv_var[..rows]);
            }
        }
        LT_SLAM_OK
    })
}

unsafe fn map_point_covariances_impl(
    lidar_points: *const LtSlamPoint,
    point_count: usize,
    extrinsic: *const LtSlamExtrinsic,
    state: *const LtSlamEskfState,
    lidar_prior_scale: f64,
    range_sigma_m: f64,
    angle_sigma_deg: f64,
    covs_rm_out: *mut f64,
) -> i32 {
    let (Some(ext), Some(st)) = (extrinsic.as_ref(), state.as_ref()) else {
        set_last_error("null extrinsic or state in lt_slam_map_point_covariances");
        return LT_SLAM_ERR_NULL_PTR;
    };
    if point_count > 0 && (lidar_points.is_null() || covs_rm_out.is_null()) {
        set_last_error("null buffer in lt_slam_map_point_covariances");
        return LT_SLAM_ERR_NULL_PTR;
    }
    let Some(cov_len) = point_count.checked_mul(9) else {
        set_last_error("point_count * 9 overflow");
        return LT_SLAM_ERR_INVALID_ARG;
    };
    let pts = if point_count == 0 {
        &[]
    } else {
        slice::from_raw_parts(lidar_points, point_count)
    };
    let covs = if cov_len == 0 {
        &mut []
    } else {
        slice::from_raw_parts_mut(covs_rm_out, cov_len)
    };
    match correspondence::compute_map_point_covariances_aniso(
        pts,
        ext,
        st,
        lidar_prior_scale,
        range_sigma_m,
        angle_sigma_deg,
        covs,
    ) {
        Ok(()) => LT_SLAM_OK,
        Err(msg) => {
            set_last_error(msg);
            LT_SLAM_ERR_INVALID_ARG
        }
    }
}

#[no_mangle]
/// # Safety
/// `lidar_points` (`point_count`) and `covs_rm_out` (`point_count * 9`) must be valid when `point_count > 0`.
pub unsafe extern "C" fn lt_slam_map_point_covariances(
    lidar_points: *const LtSlamPoint,
    point_count: usize,
    extrinsic: *const LtSlamExtrinsic,
    state: *const LtSlamEskfState,
    lidar_prior_scale: f64,
    covs_rm_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        map_point_covariances_impl(
            lidar_points,
            point_count,
            extrinsic,
            state,
            lidar_prior_scale,
            0.0,
            0.0,
            covs_rm_out,
        )
    })
}

#[no_mangle]
/// # Safety
/// `lidar_points` (`point_count`) and `covs_rm_out` (`point_count * 9`) must be valid when `point_count > 0`.
pub unsafe extern "C" fn lt_slam_map_point_covariances_aniso(
    lidar_points: *const LtSlamPoint,
    point_count: usize,
    extrinsic: *const LtSlamExtrinsic,
    state: *const LtSlamEskfState,
    lidar_prior_scale: f64,
    range_sigma_m: f64,
    angle_sigma_deg: f64,
    covs_rm_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        map_point_covariances_impl(
            lidar_points,
            point_count,
            extrinsic,
            state,
            lidar_prior_scale,
            range_sigma_m,
            angle_sigma_deg,
            covs_rm_out,
        )
    })
}

