use std::panic::{catch_unwind, AssertUnwindSafe};
use std::slice;

use crate::{
    clear_last_error, ffi_guard, loop_icp, set_last_error, unpack_cloud_slices, FlatKdTree,
    LtMapOptCandidateDiag, LtMapOptEdge, LtMapOptIcp6Config, LtMapOptIcp6Result,
    LtMapOptKdTreeHandle, LtMapOptLoopBatchHandle, LtMapOptLoopOptions, LtMapOptPlaneInfo,
    LtMapOptPlaneSample, LtMapOptPoint, LtMapOptPose, LtMapOptPreparedCloudHandle,
    PreparedCloud, LT_MAP_OPT_ERR_CAPACITY, LT_MAP_OPT_ERR_INVALID_ARG,
    LT_MAP_OPT_ERR_NULL_PTR, LT_MAP_OPT_OK,
};

// ============================================================================
// 3. KD-Tree, PreparedCloud, Plane Information & Loop-Closure ICP
// ============================================================================

#[no_mangle]
/// # Safety
/// `points` must be null (only if `count == 0`) or point to `count` readable `LtMapOptPoint`s.
pub unsafe extern "C" fn lt_map_opt_kdtree_create(
    points: *const LtMapOptPoint,
    count: usize,
) -> *mut LtMapOptKdTreeHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        if count > 0 && points.is_null() {
            set_last_error("null points in lt_map_opt_kdtree_create");
            return std::ptr::null_mut();
        }
        let slice = if count == 0 {
            &[]
        } else {
            slice::from_raw_parts(points, count)
        };
        Box::into_raw(Box::new(LtMapOptKdTreeHandle {
            inner: FlatKdTree::build(slice),
        }))
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic in lt_map_opt_kdtree_create");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
/// # Safety
/// `handle` must be null or returned by `lt_map_opt_kdtree_create`.
pub unsafe extern "C" fn lt_map_opt_kdtree_destroy(handle: *mut LtMapOptKdTreeHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// `handle` must be null or valid.
pub unsafe extern "C" fn lt_map_opt_kdtree_size(handle: *const LtMapOptKdTreeHandle) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle.as_ref().map_or(0, |h| h.inner.len())
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `handle`, `best_index_out`, and `best_distance_sq_out` must be valid pointers.
pub unsafe extern "C" fn lt_map_opt_kdtree_nearest_within_strict(
    handle: *const LtMapOptKdTreeHandle,
    query: LtMapOptPoint,
    max_distance_sq: f64,
    best_index_out: *mut usize,
    best_distance_sq_out: *mut f64,
) -> u8 {
    match catch_unwind(AssertUnwindSafe(|| {
        let Some(h) = handle.as_ref() else {
            return 0u8;
        };
        if best_index_out.is_null() || best_distance_sq_out.is_null() {
            return 0u8;
        }
        match h.inner.nearest_within_strict(query, max_distance_sq) {
            Some((idx, d2)) => {
                *best_index_out = idx;
                *best_distance_sq_out = d2;
                1u8
            }
            None => 0u8,
        }
    })) {
        Ok(v) => v,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `handle` and `out_count` must be valid; `indices_out` must hold `out_cap` writable `usize`s.
pub unsafe extern "C" fn lt_map_opt_kdtree_radius_search(
    handle: *const LtMapOptKdTreeHandle,
    query: LtMapOptPoint,
    radius_squared: f64,
    indices_out: *mut usize,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null kdtree handle");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if out_count.is_null() || (out_cap > 0 && indices_out.is_null()) {
            set_last_error("null output pointer in lt_map_opt_kdtree_radius_search");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let mut found = Vec::new();
        h.inner.radius_search(query, radius_squared, &mut found);
        *out_count = found.len();
        if found.len() > out_cap {
            set_last_error("radius_search output capacity insufficient");
            return LT_MAP_OPT_ERR_CAPACITY;
        }
        if !found.is_empty() {
            slice::from_raw_parts_mut(indices_out, found.len()).copy_from_slice(&found);
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// All non-null pointers must reference valid memory for their declared counts.
pub unsafe extern "C" fn lt_map_opt_voxel_downsample(
    points_in: *const LtMapOptPoint,
    point_count: usize,
    voxel_size_m: f64,
    max_points: usize,
    points_out: *mut LtMapOptPoint,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if out_count.is_null() {
            set_last_error("null out_count");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        *out_count = 0;
        if (point_count > 0 && points_in.is_null()) || (out_cap > 0 && points_out.is_null()) {
            set_last_error("null points buffer");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        if !voxel_size_m.is_finite() || voxel_size_m <= 0.0 || max_points == 0 {
            set_last_error("invalid mapping cloud sampling limits");
            return LT_MAP_OPT_ERR_INVALID_ARG;
        }
        let src = if point_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(points_in, point_count)
        };
        let res = loop_icp::voxel_downsample(src, voxel_size_m, max_points);
        *out_count = res.len();
        if res.len() > out_cap {
            set_last_error("voxel_downsample output capacity insufficient");
            return LT_MAP_OPT_ERR_CAPACITY;
        }
        if !res.is_empty() {
            slice::from_raw_parts_mut(points_out, res.len()).copy_from_slice(&res);
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// `poses` (count `pose_count`) and `options` must be valid pointers.
/// Returns `0` if valid, `1` for invalid options, `2` for invalid keyframes, and sets `last_error`.
pub unsafe extern "C" fn lt_map_opt_validate_loop_inputs(
    poses: *const LtMapOptPose,
    pose_count: usize,
    options: *const LtMapOptLoopOptions,
) -> i32 {
    ffi_guard(|| {
        let Some(opts) = options.as_ref() else {
            set_last_error("null options");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if pose_count > 0 && poses.is_null() {
            set_last_error("null poses");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        if let Err(msg) = loop_icp::validate_loop_options(opts) {
            set_last_error(msg);
            return 1;
        }
        let p_slice = if pose_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(poses, pose_count)
        };
        if let Err(msg) = loop_icp::validate_keyframes(p_slice) {
            set_last_error(&msg);
            return 2;
        }
        clear_last_error();
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// `transformed_source`, `normal` point to 3 `f64`s; `jac_out` points to 4 writable `f64`s.
pub unsafe extern "C" fn lt_map_opt_point_to_plane_jacobian(
    transformed_source: *const f64,
    normal: *const f64,
    jac_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        if transformed_source.is_null() || normal.is_null() || jac_out.is_null() {
            set_last_error("null pointer in lt_map_opt_point_to_plane_jacobian");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let s = slice::from_raw_parts(transformed_source, 3);
        let n = slice::from_raw_parts(normal, 3);
        let j = loop_icp::point_to_plane_jacobian([s[0], s[1], s[2]], [n[0], n[1], n[2]]);
        slice::from_raw_parts_mut(jac_out, 4).copy_from_slice(&j);
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// All non-null pointers must be valid for their declared counts (`residuals_out` optional).
pub unsafe extern "C" fn lt_map_opt_refine_plane_information(
    samples: *const LtMapOptPlaneSample,
    sample_count: usize,
    initial: *const LtMapOptPose,
    iterations: usize,
    info_out: *mut LtMapOptPlaneInfo,
    residuals_out: *mut f64,
    residuals_cap: usize,
) -> i32 {
    ffi_guard(|| {
        let (Some(init), Some(out)) = (initial.as_ref(), info_out.as_mut()) else {
            set_last_error("null pointer in lt_map_opt_refine_plane_information");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if sample_count > 0 && samples.is_null() {
            set_last_error("null samples");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let s_slice = if sample_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(samples, sample_count)
        };
        let (info, residuals) = loop_icp::refine_plane_information(s_slice, *init, iterations);
        *out = info;
        if !residuals_out.is_null() && residuals_cap >= residuals.len() && !residuals.is_empty() {
            slice::from_raw_parts_mut(residuals_out, residuals.len()).copy_from_slice(&residuals);
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// All non-null pointers must be valid for their declared counts (`residuals_out` optional).
pub unsafe extern "C" fn lt_map_opt_measure_plane_information(
    samples: *const LtMapOptPlaneSample,
    sample_count: usize,
    transform: *const LtMapOptPose,
    info_out: *mut LtMapOptPlaneInfo,
    residuals_out: *mut f64,
    residuals_cap: usize,
) -> i32 {
    ffi_guard(|| {
        let (Some(tf), Some(out)) = (transform.as_ref(), info_out.as_mut()) else {
            set_last_error("null pointer in lt_map_opt_measure_plane_information");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if sample_count > 0 && samples.is_null() {
            set_last_error("null samples");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let s_slice = if sample_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(samples, sample_count)
        };
        let (info, residuals) = loop_icp::measure_plane_information(s_slice, *tf);
        *out = info;
        if !residuals_out.is_null() && residuals_cap >= residuals.len() && !residuals.is_empty() {
            slice::from_raw_parts_mut(residuals_out, residuals.len()).copy_from_slice(&residuals);
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// `jac_4x6_rm_out` must point to 24 writable `f64`s (row-major 4x6).
pub unsafe extern "C" fn lt_map_opt_gravity_left_to_body_right_jacobian(
    gravity_from_to: *const LtMapOptPose,
    gravity_body_to: *const LtMapOptPose,
    jac_4x6_rm_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        let (Some(gft), Some(gbt)) = (gravity_from_to.as_ref(), gravity_body_to.as_ref()) else {
            set_last_error("null pose");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if jac_4x6_rm_out.is_null() {
            set_last_error("null jac_4x6_rm_out");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let m = loop_icp::gravity_left_to_body_right_jacobian(*gft, *gbt);
        let dst = slice::from_raw_parts_mut(jac_4x6_rm_out, 24);
        for r in 0..4 {
            dst[r * 6..(r + 1) * 6].copy_from_slice(&m[r]);
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// `gravity_hessian_rm` points to 16 `f64`s; `upper21_out` points to 21 writable `f64`s.
pub unsafe extern "C" fn lt_map_opt_body_right_information_upper(
    gravity_hessian_rm: *const f64,
    sigma: f64,
    gravity_from_to: *const LtMapOptPose,
    gravity_body_to: *const LtMapOptPose,
    upper21_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        let (Some(gft), Some(gbt)) = (gravity_from_to.as_ref(), gravity_body_to.as_ref()) else {
            set_last_error("null pose");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if gravity_hessian_rm.is_null() || upper21_out.is_null() {
            set_last_error("null hessian or output");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let hs = slice::from_raw_parts(gravity_hessian_rm, 16);
        let mut flat = [0.0; 16];
        flat.copy_from_slice(hs);
        let h4 = loop_icp::unflatten_mat4(&flat);
        let upper = loop_icp::body_right_information_upper(&h4, sigma, *gft, *gbt);
        slice::from_raw_parts_mut(upper21_out, 21).copy_from_slice(&upper);
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// Creates a gravity-aligned `PreparedCloud` (KD-tree + PCA normals) from a body-local cloud.
pub unsafe extern "C" fn lt_map_opt_prepared_patch_create(
    body_cloud: *const LtMapOptPoint,
    point_count: usize,
    map_body_pose: *const LtMapOptPose,
    options: *const LtMapOptLoopOptions,
) -> *mut LtMapOptPreparedCloudHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        let (Some(pose), Some(opts)) = (map_body_pose.as_ref(), options.as_ref()) else {
            set_last_error("null pose or options in lt_map_opt_prepared_patch_create");
            return std::ptr::null_mut();
        };
        if point_count > 0 && body_cloud.is_null() {
            set_last_error("null body_cloud");
            return std::ptr::null_mut();
        }
        let slice = if point_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(body_cloud, point_count)
        };
        Box::into_raw(Box::new(LtMapOptPreparedCloudHandle {
            inner: PreparedCloud::from_body_patch(slice, *pose, opts),
        }))
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic in lt_map_opt_prepared_patch_create");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
/// # Safety
/// Creates a `PreparedCloud` directly from already-gravity-aligned points.
pub unsafe extern "C" fn lt_map_opt_prepared_cloud_create(
    points: *const LtMapOptPoint,
    point_count: usize,
    options: *const LtMapOptLoopOptions,
) -> *mut LtMapOptPreparedCloudHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        let Some(opts) = options.as_ref() else {
            set_last_error("null options in lt_map_opt_prepared_cloud_create");
            return std::ptr::null_mut();
        };
        if point_count > 0 && points.is_null() {
            set_last_error("null points");
            return std::ptr::null_mut();
        }
        let slice = if point_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(points, point_count)
        };
        Box::into_raw(Box::new(LtMapOptPreparedCloudHandle {
            inner: PreparedCloud::build(slice.to_vec(), opts),
        }))
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic in lt_map_opt_prepared_cloud_create");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
/// # Safety
/// `handle` must be null or returned by `lt_map_opt_prepared_*_create`.
pub unsafe extern "C" fn lt_map_opt_prepared_cloud_destroy(
    handle: *mut LtMapOptPreparedCloudHandle,
) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// `handle` must be null or valid.
pub unsafe extern "C" fn lt_map_opt_prepared_cloud_point_count(
    handle: *const LtMapOptPreparedCloudHandle,
) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle.as_ref().map_or(0, |h| h.inner.points.len())
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// Verify a sequential/bridge edge given pre-built target & source `PreparedCloud` handles.
pub unsafe extern "C" fn lt_map_opt_verify_sequential_prepared(
    from_index: usize,
    to_index: usize,
    poses: *const LtMapOptPose,
    pose_count: usize,
    prepared_target: *const LtMapOptPreparedCloudHandle,
    prepared_source: *const LtMapOptPreparedCloudHandle,
    options: *const LtMapOptLoopOptions,
    accepted_out: *mut u8,
    edge_out: *mut LtMapOptEdge,
    diag_out: *mut LtMapOptCandidateDiag,
) -> i32 {
    ffi_guard(|| {
        let (Some(tgt), Some(src), Some(opts)) = (
            prepared_target.as_ref(),
            prepared_source.as_ref(),
            options.as_ref(),
        ) else {
            set_last_error("null handle or options");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if poses.is_null() || accepted_out.is_null() || edge_out.is_null() || diag_out.is_null() {
            set_last_error("null pointer in lt_map_opt_verify_sequential_prepared");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        if from_index >= pose_count || to_index >= pose_count {
            set_last_error("from_index or to_index out of range");
            return LT_MAP_OPT_ERR_INVALID_ARG;
        }
        let pose_slice = slice::from_raw_parts(poses, pose_count);
        let (edge_opt, diag) = loop_icp::verify_sequential_prepared(
            from_index,
            to_index,
            pose_slice,
            &tgt.inner,
            &src.inner,
            opts,
        );
        *diag_out = diag;
        if let Some(edge) = edge_opt {
            *accepted_out = 1;
            *edge_out = edge;
        } else {
            *accepted_out = 0;
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// Verify a sequential edge from body-local target/source clouds with lazy source normal/KD-tree build.
pub unsafe extern "C" fn lt_map_opt_verify_sequential_body_clouds(
    from_index: usize,
    to_index: usize,
    poses: *const LtMapOptPose,
    pose_count: usize,
    target_body: *const LtMapOptPoint,
    target_count: usize,
    source_body: *const LtMapOptPoint,
    source_count: usize,
    options: *const LtMapOptLoopOptions,
    accepted_out: *mut u8,
    edge_out: *mut LtMapOptEdge,
    diag_out: *mut LtMapOptCandidateDiag,
) -> i32 {
    ffi_guard(|| {
        let Some(opts) = options.as_ref() else {
            set_last_error("null options");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if poses.is_null() || accepted_out.is_null() || edge_out.is_null() || diag_out.is_null() {
            set_last_error("null pointer in lt_map_opt_verify_sequential_body_clouds");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        if (target_count > 0 && target_body.is_null()) || (source_count > 0 && source_body.is_null())
        {
            set_last_error("null point buffer");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        if from_index >= pose_count || to_index >= pose_count {
            set_last_error("from_index or to_index out of range");
            return LT_MAP_OPT_ERR_INVALID_ARG;
        }
        let pose_slice = slice::from_raw_parts(poses, pose_count);
        let tgt_raw = if target_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(target_body, target_count)
        };
        let src_raw = if source_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(source_body, source_count)
        };
        let tgt_sampled =
            loop_icp::voxel_downsample(tgt_raw, opts.voxel_size_m, opts.max_points_per_submap);
        let src_sampled =
            loop_icp::voxel_downsample(src_raw, opts.voxel_size_m, opts.max_points_per_submap);
        let tgt_grav = loop_icp::gravity_aligned_cloud(&tgt_sampled, pose_slice[from_index]);
        let src_grav = loop_icp::gravity_aligned_cloud(&src_sampled, pose_slice[to_index]);
        let prep_tgt = PreparedCloud::build(tgt_grav, opts);
        let (edge_opt, diag) = loop_icp::verify_sequential_lazy(
            from_index,
            to_index,
            pose_slice,
            &prep_tgt,
            &src_grav,
            opts,
        );
        *diag_out = diag;
        if let Some(edge) = edge_opt {
            *accepted_out = 1;
            *edge_out = edge;
        } else {
            *accepted_out = 0;
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// Returns the sorted list of patch indices needed by spatial queries so callers avoid reading unused PCDs.
pub unsafe extern "C" fn lt_map_opt_collect_needed_patches(
    poses: *const LtMapOptPose,
    pose_count: usize,
    options: *const LtMapOptLoopOptions,
    patches_out: *mut usize,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let Some(opts) = options.as_ref() else {
            set_last_error("null options");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if out_count.is_null() {
            set_last_error("null out_count");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        *out_count = 0;
        if (pose_count > 0 && poses.is_null()) || (out_cap > 0 && patches_out.is_null()) {
            set_last_error("null pointer in lt_map_opt_collect_needed_patches");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let pose_slice = if pose_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(poses, pose_count)
        };
        let queries = loop_icp::collect_spatial_queries(pose_slice, opts);
        let (_, needed_patches) =
            loop_icp::collect_needed_indices(&queries, pose_count, opts.submap_half_window);
        *out_count = needed_patches.len();
        if needed_patches.len() > out_cap {
            set_last_error("patches_out capacity insufficient");
            return LT_MAP_OPT_ERR_CAPACITY;
        }
        if !needed_patches.is_empty() {
            slice::from_raw_parts_mut(patches_out, needed_patches.len())
                .copy_from_slice(&needed_patches);
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// Runs the full cached parallel loop-closure verification pipeline and returns an opaque handle.
/// `cloud_offsets` must have length `pose_count + 1`.
pub unsafe extern "C" fn lt_map_opt_verify_loops_cached(
    all_points: *const LtMapOptPoint,
    total_points: usize,
    cloud_offsets: *const usize,
    poses: *const LtMapOptPose,
    pose_count: usize,
    options: *const LtMapOptLoopOptions,
) -> *mut LtMapOptLoopBatchHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        let Some(opts) = options.as_ref() else {
            set_last_error("null options in lt_map_opt_verify_loops_cached");
            return std::ptr::null_mut();
        };
        if pose_count > 0 && poses.is_null() {
            set_last_error("null poses");
            return std::ptr::null_mut();
        }
        let clouds = match unpack_cloud_slices(all_points, total_points, cloud_offsets, pose_count)
        {
            Ok(v) => v,
            Err(msg) => {
                set_last_error(msg);
                return std::ptr::null_mut();
            }
        };
        let pose_slice = if pose_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(poses, pose_count)
        };
        match loop_icp::verify_loop_constraints_cached(&clouds, pose_slice, opts) {
            Ok(batch) => Box::into_raw(Box::new(LtMapOptLoopBatchHandle { inner: batch })),
            Err(msg) => {
                set_last_error(&msg);
                std::ptr::null_mut()
            }
        }
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic in lt_map_opt_verify_loops_cached");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
/// # Safety
/// `handle` must be null or returned by `lt_map_opt_verify_loops_cached`.
pub unsafe extern "C" fn lt_map_opt_loop_batch_destroy(handle: *mut LtMapOptLoopBatchHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// Query counts from a completed `LtMapOptLoopBatchHandle` (any output pointer may be null).
pub unsafe extern "C" fn lt_map_opt_loop_batch_counts(
    handle: *const LtMapOptLoopBatchHandle,
    candidate_count_out: *mut usize,
    verified_count_out: *mut usize,
    accepted_count_out: *mut usize,
    consensus_support_count_out: *mut usize,
    rejected_count_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null loop batch handle");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if !candidate_count_out.is_null() {
            *candidate_count_out = h.inner.candidate_count;
        }
        if !verified_count_out.is_null() {
            *verified_count_out = h.inner.geometrically_verified_count;
        }
        if !accepted_count_out.is_null() {
            *accepted_count_out = h.inner.accepted_constraint_count;
        }
        if !consensus_support_count_out.is_null() {
            *consensus_support_count_out = h.inner.consensus_support_count;
        }
        if !rejected_count_out.is_null() {
            *rejected_count_out = h.inner.rejected_count;
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// Copies accepted loop constraints and candidate diagnostics out of a `LtMapOptLoopBatchHandle`.
pub unsafe extern "C" fn lt_map_opt_loop_batch_copy(
    handle: *const LtMapOptLoopBatchHandle,
    constraints_out: *mut LtMapOptEdge,
    constraints_cap: usize,
    diagnostics_out: *mut LtMapOptCandidateDiag,
    diagnostics_cap: usize,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null loop batch handle");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if !h.inner.constraints.is_empty() {
            if constraints_out.is_null() {
                set_last_error("null constraints_out");
                return LT_MAP_OPT_ERR_NULL_PTR;
            }
            if constraints_cap < h.inner.constraints.len() {
                set_last_error("constraints_cap insufficient");
                return LT_MAP_OPT_ERR_CAPACITY;
            }
            slice::from_raw_parts_mut(constraints_out, h.inner.constraints.len())
                .copy_from_slice(&h.inner.constraints);
        }
        if !h.inner.diagnostics.is_empty() {
            if diagnostics_out.is_null() {
                set_last_error("null diagnostics_out");
                return LT_MAP_OPT_ERR_NULL_PTR;
            }
            if diagnostics_cap < h.inner.diagnostics.len() {
                set_last_error("diagnostics_cap insufficient");
                return LT_MAP_OPT_ERR_CAPACITY;
            }
            slice::from_raw_parts_mut(diagnostics_out, h.inner.diagnostics.len())
                .copy_from_slice(&h.inner.diagnostics);
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// 6-DoF Huber-weighted point-to-plane registration against a `PreparedCloud`.
pub unsafe extern "C" fn lt_map_opt_register_6dof(
    source: *const LtMapOptPoint,
    source_count: usize,
    prepared_target: *const LtMapOptPreparedCloudHandle,
    initial: *const LtMapOptPose,
    config: *const LtMapOptIcp6Config,
    result_out: *mut LtMapOptIcp6Result,
) -> i32 {
    ffi_guard(|| {
        let (Some(tgt), Some(init), Some(out)) =
            (prepared_target.as_ref(), initial.as_ref(), result_out.as_mut())
        else {
            set_last_error("null pointer in lt_map_opt_register_6dof");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if source_count > 0 && source.is_null() {
            set_last_error("null source");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let cfg = config.as_ref().copied().unwrap_or_default();
        let src = if source_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(source, source_count)
        };
        *out = loop_icp::register_6dof_p2plane(src, &tgt.inner, *init, &cfg);
        LT_MAP_OPT_OK
    })
}

