use std::ffi::c_void;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::slice;

use crate::{
    ffi_guard, icp_core, set_last_error, FlatKdTree, LtSlamIcpEvalResult,
    LtSlamIcpPlanarConfig, LtSlamIcpPlanarResult, LtSlamIcpSeedConfig, LtSlamIcpSeedResult,
    LtSlamKdTreeHandle, LtSlamPlaneFit, LtSlamProbabilityPlane, LtSlamVoxelIndexHandle,
    VoxelNearestIndex, LT_SLAM_ERR_DEGENERATE, LT_SLAM_ERR_INVALID_ARG, LT_SLAM_ERR_NULL_PTR,
    LT_SLAM_OK,
};

// ============================================================================
// 3. Plane Fitting, Spatial-Voxel / KD-Tree NN & ICP Normal Equations C ABI
// ============================================================================

#[no_mangle]
/// # Safety
/// `points_xyz` must point to 15 `f64`s (5 3D points); `out` must be valid.
pub unsafe extern "C" fn lt_slam_fit_plane_5pt(
    points_xyz: *const f64,
    max_rmse: f64,
    out: *mut LtSlamPlaneFit,
) -> i32 {
    ffi_guard(|| {
        if points_xyz.is_null() || out.is_null() {
            set_last_error("null pointer in lt_slam_fit_plane_5pt");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let pts = &*(points_xyz as *const [f64; 15]);
        match icp_core::fit_plane_5pt(pts, max_rmse) {
            Ok(res) => {
                *out = res;
                if res.valid != 0 {
                    LT_SLAM_OK
                } else {
                    LT_SLAM_ERR_DEGENERATE
                }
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
/// `points_xyz` must point to `point_count * 3` `f64`s; `out` must be valid.
pub unsafe extern "C" fn lt_slam_fit_plane_pca(
    points_xyz: *const f64,
    point_count: usize,
    max_rmse: f64,
    out: *mut LtSlamPlaneFit,
) -> i32 {
    ffi_guard(|| {
        if points_xyz.is_null() || out.is_null() {
            set_last_error("null pointer in lt_slam_fit_plane_pca");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let Some(len) = point_count.checked_mul(3) else {
            return LT_SLAM_ERR_INVALID_ARG;
        };
        let pts = slice::from_raw_parts(points_xyz, len);
        match icp_core::fit_plane_pca(pts, max_rmse) {
            Ok(res) => {
                *out = res;
                if res.valid != 0 {
                    LT_SLAM_OK
                } else {
                    LT_SLAM_ERR_DEGENERATE
                }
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
/// `points_xyz` must point to `point_count * 3` `f64`s; `point_covs_row_major` to `point_count * 9` `f64`s.
pub unsafe extern "C" fn lt_slam_fit_probability_plane(
    points_xyz: *const f64,
    point_covs_row_major: *const f64,
    point_count: usize,
    max_rmse: f64,
    out: *mut LtSlamProbabilityPlane,
) -> i32 {
    ffi_guard(|| {
        if points_xyz.is_null() || point_covs_row_major.is_null() || out.is_null() {
            set_last_error("null pointer in lt_slam_fit_probability_plane");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let (Some(plen), Some(clen)) = (point_count.checked_mul(3), point_count.checked_mul(9))
        else {
            return LT_SLAM_ERR_INVALID_ARG;
        };
        let pts = slice::from_raw_parts(points_xyz, plen);
        let covs = slice::from_raw_parts(point_covs_row_major, clen);
        match icp_core::fit_probability_plane(pts, covs, point_count, max_rmse) {
            Some(plane) => {
                *out = plane;
                LT_SLAM_OK
            }
            None => LT_SLAM_ERR_DEGENERATE,
        }
    })
}

#[no_mangle]
/// # Safety
/// `plane`, `point_world` (3 `f64`s), and `meas_cov_row_major` (9 `f64`s) must be valid pointers.
pub unsafe extern "C" fn lt_slam_plane_residual_variance(
    plane: *const LtSlamProbabilityPlane,
    point_world: *const f64,
    meas_cov_row_major: *const f64,
) -> f64 {
    match catch_unwind(AssertUnwindSafe(|| {
        let Some(pl) = plane.as_ref() else {
            return f64::NAN;
        };
        if point_world.is_null() || meas_cov_row_major.is_null() {
            return f64::NAN;
        }
        let pw = [*point_world, *point_world.add(1), *point_world.add(2)];
        let mc = &*(meas_cov_row_major as *const [f64; 9]);
        icp_core::plane_residual_variance(pl, pw, mc)
    })) {
        Ok(v) => v,
        Err(_) => f64::NAN,
    }
}

#[no_mangle]
pub extern "C" fn lt_slam_scaled_plane_information(
    prior_scale: f64,
    residual_variance: f64,
) -> f64 {
    icp_core::scaled_plane_information(prior_scale, residual_variance)
}

#[no_mangle]
/// # Safety
/// Input arrays must have `count` elements (`count * 3` for 3D vectors).
/// `h_pose_row_major_out` (`count * 6`) and `inv_var_out` (`count`) may be null if not needed.
pub unsafe extern "C" fn lt_slam_ieskf_pack_and_accumulate_pose6(
    r_wb_row_major: *const f64,
    prior_scale: f64,
    normals_xyz: *const f64,
    points_imu_xyz: *const f64,
    residuals: *const f64,
    residual_variances: *const f64,
    count: usize,
    h_pose_row_major_out: *mut f64,
    inv_var_out: *mut f64,
    hth_row_major_out: *mut f64,
    htr_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        if r_wb_row_major.is_null() || hth_row_major_out.is_null() || htr_out.is_null() {
            set_last_error("null output or rotation pointer in ieskf_pack_and_accumulate_pose6");
            return LT_SLAM_ERR_NULL_PTR;
        }
        if count > 0
            && (normals_xyz.is_null()
                || points_imu_xyz.is_null()
                || residuals.is_null()
                || residual_variances.is_null())
        {
            set_last_error("null input array with non-zero count");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let (Some(n3), Some(n6)) = (count.checked_mul(3), count.checked_mul(6)) else {
            return LT_SLAM_ERR_INVALID_ARG;
        };
        let r_wb = &*(r_wb_row_major as *const [f64; 9]);
        let normals = if count == 0 {
            &[]
        } else {
            slice::from_raw_parts(normals_xyz, n3)
        };
        let pts_imu = if count == 0 {
            &[]
        } else {
            slice::from_raw_parts(points_imu_xyz, n3)
        };
        let res = if count == 0 {
            &[]
        } else {
            slice::from_raw_parts(residuals, count)
        };
        let res_var = if count == 0 {
            &[]
        } else {
            slice::from_raw_parts(residual_variances, count)
        };
        let h_pose = if h_pose_row_major_out.is_null() || n6 == 0 {
            None
        } else {
            Some(slice::from_raw_parts_mut(h_pose_row_major_out, n6))
        };
        let inv_var = if inv_var_out.is_null() || count == 0 {
            None
        } else {
            Some(slice::from_raw_parts_mut(inv_var_out, count))
        };
        let hth = &mut *(hth_row_major_out as *mut [f64; 36]);
        let htr = &mut *(htr_out as *mut [f64; 6]);
        match icp_core::ieskf_pack_and_accumulate_pose6(
            r_wb, prior_scale, normals, pts_imu, res, res_var, count, h_pose, inv_var, hth, htr,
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
/// `points_xyz` must point to `point_count * 3` `f32`s when `point_count > 0`.
pub unsafe extern "C" fn lt_slam_voxel_index_create(
    points_xyz: *const f32,
    point_count: usize,
    voxel_size: f64,
) -> *mut LtSlamVoxelIndexHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        if point_count > 0 && points_xyz.is_null() {
            set_last_error("null points_xyz in lt_slam_voxel_index_create");
            return std::ptr::null_mut();
        }
        let Some(n3) = point_count.checked_mul(3) else {
            return std::ptr::null_mut();
        };
        let pts = if n3 == 0 {
            &[]
        } else {
            slice::from_raw_parts(points_xyz, n3)
        };
        match VoxelNearestIndex::build(pts, point_count, voxel_size) {
            Some(inner) => Box::into_raw(Box::new(LtSlamVoxelIndexHandle { inner })),
            None => {
                set_last_error("invalid voxel_size in lt_slam_voxel_index_create");
                std::ptr::null_mut()
            }
        }
    })) {
        Ok(ptr) => ptr,
        Err(_) => std::ptr::null_mut(),
    }
}

#[no_mangle]
/// # Safety
/// `handle` must be null or returned by `lt_slam_voxel_index_create`.
pub unsafe extern "C" fn lt_slam_voxel_index_destroy(handle: *mut LtSlamVoxelIndexHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// `handle`, `best_index_out`, and `best_distance_sq_out` must be valid pointers.
pub unsafe extern "C" fn lt_slam_voxel_index_nearest_within(
    handle: *const LtSlamVoxelIndexHandle,
    qx: f32,
    qy: f32,
    qz: f32,
    max_distance_sq: f64,
    best_index_out: *mut usize,
    best_distance_sq_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            return LT_SLAM_ERR_NULL_PTR;
        };
        if best_index_out.is_null() || best_distance_sq_out.is_null() {
            return LT_SLAM_ERR_NULL_PTR;
        }
        match h.inner.nearest_within(qx, qy, qz, max_distance_sq) {
            Some((idx, d2)) => {
                *best_index_out = idx;
                *best_distance_sq_out = d2;
                1
            }
            None => 0,
        }
    })
}

#[no_mangle]
/// # Safety
/// `indices_out` and `distances_sq_out` must point to at least `k` writable elements.
pub unsafe extern "C" fn lt_slam_voxel_index_knn(
    handle: *const LtSlamVoxelIndexHandle,
    qx: f32,
    qy: f32,
    qz: f32,
    k: usize,
    max_distance_sq: f64,
    indices_out: *mut usize,
    distances_sq_out: *mut f64,
) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        let Some(h) = handle.as_ref() else {
            return 0;
        };
        if k == 0 || indices_out.is_null() || distances_sq_out.is_null() {
            return 0;
        }
        let idx_dst = slice::from_raw_parts_mut(indices_out, k);
        let d2_dst = slice::from_raw_parts_mut(distances_sq_out, k);
        h.inner.knn(qx, qy, qz, k, max_distance_sq, idx_dst, d2_dst)
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `points_xyz` must point to `point_count * 3` `f32`s when `point_count > 0`.
pub unsafe extern "C" fn lt_slam_kdtree_create(
    points_xyz: *const f32,
    point_count: usize,
) -> *mut LtSlamKdTreeHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        if point_count > 0 && points_xyz.is_null() {
            set_last_error("null points_xyz in lt_slam_kdtree_create");
            return std::ptr::null_mut();
        }
        let Some(n3) = point_count.checked_mul(3) else {
            return std::ptr::null_mut();
        };
        let pts = if n3 == 0 {
            &[]
        } else {
            slice::from_raw_parts(points_xyz, n3)
        };
        let inner = FlatKdTree::build(pts, point_count);
        Box::into_raw(Box::new(LtSlamKdTreeHandle { inner }))
    })) {
        Ok(ptr) => ptr,
        Err(_) => std::ptr::null_mut(),
    }
}

#[no_mangle]
/// # Safety
/// `handle` must be null or returned by `lt_slam_kdtree_create`.
pub unsafe extern "C" fn lt_slam_kdtree_destroy(handle: *mut LtSlamKdTreeHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid `LtSlamKdTreeHandle` pointer.
pub unsafe extern "C" fn lt_slam_kdtree_empty(handle: *const LtSlamKdTreeHandle) -> u8 {
    match catch_unwind(AssertUnwindSafe(|| {
        handle.as_ref().map_or(1u8, |h| u8::from(h.inner.is_empty()))
    })) {
        Ok(v) => v,
        Err(_) => 1,
    }
}

#[no_mangle]
/// # Safety
/// `handle`, `best_index_out`, and `best_distance_sq_out` must be valid pointers.
/// Returns `1` when a neighbor within `max_distance_sq` is found, `0` when none is found,
/// and `< 0` on error.
pub unsafe extern "C" fn lt_slam_kdtree_nearest_within(
    handle: *const LtSlamKdTreeHandle,
    qx: f32,
    qy: f32,
    qz: f32,
    max_distance_sq: f64,
    best_index_out: *mut usize,
    best_distance_sq_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            return LT_SLAM_ERR_NULL_PTR;
        };
        if best_index_out.is_null() || best_distance_sq_out.is_null() {
            return LT_SLAM_ERR_NULL_PTR;
        }
        match h.inner.nearest_within(qx, qy, qz, max_distance_sq) {
            Some((idx, d2)) => {
                *best_index_out = idx;
                *best_distance_sq_out = d2;
                1
            }
            None => 0,
        }
    })
}

#[no_mangle]
/// # Safety
/// Pointers must reference valid contiguous arrays (`weights` may be null for unit weights).
pub unsafe extern "C" fn lt_slam_icp_accumulate_p2plane_6x6(
    r_st_row_major: *const f64,
    t_st: *const f64,
    src_xyz: *const f64,
    tgt_xyz: *const f64,
    tgt_normals_xyz: *const f64,
    weights: *const f64,
    count: usize,
    jtj_row_major_out: *mut f64,
    jtr_out: *mut f64,
    squared_error_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        if r_st_row_major.is_null()
            || t_st.is_null()
            || jtj_row_major_out.is_null()
            || jtr_out.is_null()
        {
            set_last_error("null pointer in lt_slam_icp_accumulate_p2plane_6x6");
            return LT_SLAM_ERR_NULL_PTR;
        }
        if count > 0 && (src_xyz.is_null() || tgt_xyz.is_null() || tgt_normals_xyz.is_null()) {
            set_last_error("null correspondence slice with non-zero count");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let Some(n3) = count.checked_mul(3) else {
            return LT_SLAM_ERR_INVALID_ARG;
        };
        let r = &*(r_st_row_major as *const [f64; 9]);
        let t = [*t_st, *t_st.add(1), *t_st.add(2)];
        let src = if n3 == 0 {
            &[]
        } else {
            slice::from_raw_parts(src_xyz, n3)
        };
        let tgt = if n3 == 0 {
            &[]
        } else {
            slice::from_raw_parts(tgt_xyz, n3)
        };
        let nrm = if n3 == 0 {
            &[]
        } else {
            slice::from_raw_parts(tgt_normals_xyz, n3)
        };
        let w = if weights.is_null() || count == 0 {
            None
        } else {
            Some(slice::from_raw_parts(weights, count))
        };
        let jtj = &mut *(jtj_row_major_out as *mut [f64; 36]);
        let jtr = &mut *(jtr_out as *mut [f64; 6]);
        match icp_core::accumulate_p2plane_6x6(r, t, src, tgt, nrm, w, count, jtj, jtr) {
            Ok(sq_err) => {
                if !squared_error_out.is_null() {
                    *squared_error_out = sq_err;
                }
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
/// Pointers must reference valid contiguous arrays.
pub unsafe extern "C" fn lt_slam_icp_accumulate_p2point_6x6(
    r_st_row_major: *const f64,
    t_st: *const f64,
    src_xyz: *const f64,
    tgt_xyz: *const f64,
    huber_delta: f64,
    count: usize,
    jtj_row_major_out: *mut f64,
    jtr_out: *mut f64,
    squared_error_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        if r_st_row_major.is_null()
            || t_st.is_null()
            || jtj_row_major_out.is_null()
            || jtr_out.is_null()
        {
            set_last_error("null pointer in lt_slam_icp_accumulate_p2point_6x6");
            return LT_SLAM_ERR_NULL_PTR;
        }
        if count > 0 && (src_xyz.is_null() || tgt_xyz.is_null()) {
            return LT_SLAM_ERR_NULL_PTR;
        }
        let Some(n3) = count.checked_mul(3) else {
            return LT_SLAM_ERR_INVALID_ARG;
        };
        let r = &*(r_st_row_major as *const [f64; 9]);
        let t = [*t_st, *t_st.add(1), *t_st.add(2)];
        let src = if n3 == 0 {
            &[]
        } else {
            slice::from_raw_parts(src_xyz, n3)
        };
        let tgt = if n3 == 0 {
            &[]
        } else {
            slice::from_raw_parts(tgt_xyz, n3)
        };
        let jtj = &mut *(jtj_row_major_out as *mut [f64; 36]);
        let jtr = &mut *(jtr_out as *mut [f64; 6]);
        match icp_core::accumulate_p2point_6x6(r, t, src, tgt, huber_delta, count, jtj, jtr) {
            Ok(sq_err) => {
                if !squared_error_out.is_null() {
                    *squared_error_out = sq_err;
                }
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
/// All pointers must reference valid contiguous memory for their declared counts.
pub unsafe extern "C" fn lt_slam_icp_evaluate_fixed(
    tree: *const LtSlamKdTreeHandle,
    source_xyz: *const f32,
    source_count: usize,
    target_xyz: *const f32,
    target_count: usize,
    source_to_target_col_major: *const f32,
    max_correspondence_distance_m: f64,
    target_min_bound: *const f32,
    target_max_bound: *const f32,
    compute_covariance: u8,
    out: *mut LtSlamIcpEvalResult,
) -> i32 {
    ffi_guard(|| {
        let Some(kd) = tree.as_ref() else {
            return LT_SLAM_ERR_NULL_PTR;
        };
        if source_to_target_col_major.is_null()
            || target_min_bound.is_null()
            || target_max_bound.is_null()
            || out.is_null()
            || (source_count > 0 && source_xyz.is_null())
            || (target_count > 0 && target_xyz.is_null())
        {
            return LT_SLAM_ERR_NULL_PTR;
        }
        let (Some(sn), Some(tn)) = (source_count.checked_mul(3), target_count.checked_mul(3))
        else {
            return LT_SLAM_ERR_INVALID_ARG;
        };
        let src = if sn == 0 {
            &[]
        } else {
            slice::from_raw_parts(source_xyz, sn)
        };
        let tgt = if tn == 0 {
            &[]
        } else {
            slice::from_raw_parts(target_xyz, tn)
        };
        let tf = &*(source_to_target_col_major as *const [f32; 16]);
        let bmin = [
            *target_min_bound,
            *target_min_bound.add(1),
            *target_min_bound.add(2),
        ];
        let bmax = [
            *target_max_bound,
            *target_max_bound.add(1),
            *target_max_bound.add(2),
        ];
        match icp_core::evaluate_fixed_transform(
            &kd.inner,
            src,
            source_count,
            tgt,
            target_count,
            tf,
            max_correspondence_distance_m,
            bmin,
            bmax,
            compute_covariance != 0,
        ) {
            Ok(res) => {
                *out = res;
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
/// All pointers must reference valid contiguous memory for their declared counts.
pub unsafe extern "C" fn lt_slam_icp_align_planar(
    tree: *const LtSlamKdTreeHandle,
    source_xyz: *const f32,
    source_count: usize,
    target_xyz: *const f32,
    target_count: usize,
    guess_col_major: *const f32,
    target_min_bound: *const f32,
    target_max_bound: *const f32,
    config: *const LtSlamIcpPlanarConfig,
    out: *mut LtSlamIcpPlanarResult,
) -> i32 {
    ffi_guard(|| {
        let (Some(kd), Some(cfg)) = (tree.as_ref(), config.as_ref()) else {
            return LT_SLAM_ERR_NULL_PTR;
        };
        if guess_col_major.is_null()
            || target_min_bound.is_null()
            || target_max_bound.is_null()
            || out.is_null()
            || (source_count > 0 && source_xyz.is_null())
            || (target_count > 0 && target_xyz.is_null())
        {
            return LT_SLAM_ERR_NULL_PTR;
        }
        let (Some(sn), Some(tn)) = (source_count.checked_mul(3), target_count.checked_mul(3))
        else {
            return LT_SLAM_ERR_INVALID_ARG;
        };
        let src = if sn == 0 {
            &[]
        } else {
            slice::from_raw_parts(source_xyz, sn)
        };
        let tgt = if tn == 0 {
            &[]
        } else {
            slice::from_raw_parts(target_xyz, tn)
        };
        let guess = &*(guess_col_major as *const [f32; 16]);
        let bmin = [
            *target_min_bound,
            *target_min_bound.add(1),
            *target_min_bound.add(2),
        ];
        let bmax = [
            *target_max_bound,
            *target_max_bound.add(1),
            *target_max_bound.add(2),
        ];
        match icp_core::align_planar(
            &kd.inner,
            src,
            source_count,
            tgt,
            target_count,
            guess,
            bmin,
            bmax,
            cfg,
        ) {
            Ok(res) => {
                *out = res;
                LT_SLAM_OK
            }
            Err(msg) => {
                set_last_error(msg);
                LT_SLAM_ERR_INVALID_ARG
            }
        }
    })
}

pub type LtSlamCancelFn = unsafe extern "C" fn(*const c_void) -> u8;

#[no_mangle]
/// # Safety
/// All non-null pointers must reference valid contiguous memory for their declared counts.
/// If `cancel_fn` is non-null, it must be thread-safe when `config.num_threads > 1`.
pub unsafe extern "C" fn lt_slam_icp_verify_seed_planar(
    tree: *const LtSlamKdTreeHandle,
    source_xyz: *const f32,
    source_count: usize,
    target_xyz: *const f32,
    target_count: usize,
    guess_col_major: *const f32,
    target_min_bound: *const f32,
    target_max_bound: *const f32,
    config: *const LtSlamIcpSeedConfig,
    cancel_fn: Option<LtSlamCancelFn>,
    cancel_ctx: *const c_void,
    out: *mut LtSlamIcpSeedResult,
) -> i32 {
    ffi_guard(|| {
        let (Some(kd), Some(cfg)) = (tree.as_ref(), config.as_ref()) else {
            return LT_SLAM_ERR_NULL_PTR;
        };
        if guess_col_major.is_null()
            || target_min_bound.is_null()
            || target_max_bound.is_null()
            || out.is_null()
            || (source_count > 0 && source_xyz.is_null())
            || (target_count > 0 && target_xyz.is_null())
        {
            return LT_SLAM_ERR_NULL_PTR;
        }
        let (Some(sn), Some(tn)) = (source_count.checked_mul(3), target_count.checked_mul(3))
        else {
            return LT_SLAM_ERR_INVALID_ARG;
        };
        let src = if sn == 0 {
            &[]
        } else {
            slice::from_raw_parts(source_xyz, sn)
        };
        let tgt = if tn == 0 {
            &[]
        } else {
            slice::from_raw_parts(target_xyz, tn)
        };
        let guess = &*(guess_col_major as *const [f32; 16]);
        let bmin = [
            *target_min_bound,
            *target_min_bound.add(1),
            *target_min_bound.add(2),
        ];
        let bmax = [
            *target_max_bound,
            *target_max_bound.add(1),
            *target_max_bound.add(2),
        ];
        let ctx_addr = cancel_ctx as usize;
        let is_cancelled = move || match cancel_fn {
            Some(cb) => cb(ctx_addr as *const c_void) != 0,
            None => false,
        };
        match icp_core::verify_seed_planar(
            &kd.inner,
            src,
            source_count,
            tgt,
            target_count,
            guess,
            bmin,
            bmax,
            cfg,
            &is_cancelled,
        ) {
            Ok(res) => {
                *out = res;
                LT_SLAM_OK
            }
            Err(msg) => {
                set_last_error(msg);
                LT_SLAM_ERR_INVALID_ARG
            }
        }
    })
}

