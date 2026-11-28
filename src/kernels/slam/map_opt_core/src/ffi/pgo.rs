use std::panic::{catch_unwind, AssertUnwindSafe};
use std::slice;

use crate::{
    ffi_guard, pgo, set_last_error, LtMapOptEdge, LtMapOptGravityPrior, LtMapOptPgoConfig,
    LtMapOptPgoReport, LtMapOptPgoSolverHandle, LtMapOptPose, LT_MAP_OPT_ERR_CAPACITY,
    LT_MAP_OPT_ERR_INVALID_ARG, LT_MAP_OPT_ERR_NULL_PTR, LT_MAP_OPT_OK, LT_MAP_OPT_PGO_OK,
};

// ============================================================================
// 2. Graph Validation, Connectivity & Sparse Pose-Graph Optimization
// ============================================================================

#[no_mangle]
/// # Safety
/// `upper21` must point to 21 readable `f64`s.
pub unsafe extern "C" fn lt_map_opt_valid_information_upper(upper21: *const f64) -> u8 {
    match catch_unwind(AssertUnwindSafe(|| {
        if upper21.is_null() {
            return 0u8;
        }
        let s = slice::from_raw_parts(upper21, 21);
        let mut arr = [0.0; 21];
        arr.copy_from_slice(s);
        u8::from(pgo::valid_information_upper(&arr))
    })) {
        Ok(v) => v,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `edge_pairs` holds `edge_count * 2` `usize` values `(from_i, to_i)`.
pub unsafe extern "C" fn lt_map_opt_connected_pose_indices(
    pose_count: usize,
    edge_pairs: *const usize,
    edge_count: usize,
    root: usize,
    indices_out: *mut usize,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if out_count.is_null() {
            set_last_error("null out_count");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        *out_count = 0;
        if edge_count > 0 && edge_pairs.is_null() {
            set_last_error("null edge_pairs with non-zero edge_count");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        if out_cap > 0 && indices_out.is_null() {
            set_last_error("null indices_out with non-zero out_cap");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let Some(pair_len) = edge_count.checked_mul(2) else {
            set_last_error("edge_count * 2 overflow");
            return LT_MAP_OPT_ERR_INVALID_ARG;
        };
        let raw_pairs = if pair_len == 0 {
            &[]
        } else {
            slice::from_raw_parts(edge_pairs, pair_len)
        };
        let mut pairs = Vec::with_capacity(edge_count);
        for chunk in raw_pairs.chunks_exact(2) {
            pairs.push((chunk[0], chunk[1]));
        }
        match pgo::connected_pose_indices(pose_count, &pairs, root) {
            Ok(indices) => {
                *out_count = indices.len();
                if indices.len() > out_cap {
                    set_last_error("indices_out capacity insufficient");
                    return LT_MAP_OPT_ERR_CAPACITY;
                }
                if !indices.is_empty() {
                    slice::from_raw_parts_mut(indices_out, indices.len()).copy_from_slice(&indices);
                }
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
/// `config` may be null (uses defaults) or a valid `LtMapOptPgoConfig` pointer.
pub unsafe extern "C" fn lt_map_opt_pgo_solver_create(
    config: *const LtMapOptPgoConfig,
) -> *mut LtMapOptPgoSolverHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        let cfg = config.as_ref().copied().unwrap_or_default();
        if cfg.max_iterations == 0
            || !cfg.lambda_initial.is_finite()
            || cfg.lambda_initial <= 0.0
            || !cfg.lambda_factor.is_finite()
            || cfg.lambda_factor <= 1.0
        {
            set_last_error("invalid LtMapOptPgoConfig");
            return std::ptr::null_mut();
        }
        Box::into_raw(Box::new(LtMapOptPgoSolverHandle {
            config: cfg,
            last_report: LtMapOptPgoReport::default(),
        }))
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic in lt_map_opt_pgo_solver_create");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
/// # Safety
/// `handle` must be null or returned by `lt_map_opt_pgo_solver_create`.
pub unsafe extern "C" fn lt_map_opt_pgo_solver_destroy(handle: *mut LtMapOptPgoSolverHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid `LtMapOptPgoSolverHandle` pointer.
pub unsafe extern "C" fn lt_map_opt_pgo_solver_reset(
    handle: *mut LtMapOptPgoSolverHandle,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null pgo solver handle");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        h.last_report = LtMapOptPgoReport::default();
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `config` must be valid pointers.
pub unsafe extern "C" fn lt_map_opt_pgo_solver_configure(
    handle: *mut LtMapOptPgoSolverHandle,
    config: *const LtMapOptPgoConfig,
) -> i32 {
    ffi_guard(|| {
        let (Some(h), Some(cfg)) = (handle.as_mut(), config.as_ref()) else {
            set_last_error("null handle or config");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if cfg.max_iterations == 0
            || !cfg.lambda_initial.is_finite()
            || cfg.lambda_initial <= 0.0
            || !cfg.lambda_factor.is_finite()
            || cfg.lambda_factor <= 1.0
        {
            set_last_error("invalid LtMapOptPgoConfig");
            return LT_MAP_OPT_ERR_INVALID_ARG;
        }
        h.config = *cfg;
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// All non-null pointers must reference valid memory for their declared counts.
pub unsafe extern "C" fn lt_map_opt_solve_gravity_pgo(
    initial_poses: *const LtMapOptPose,
    pose_count: usize,
    gravity_ref: *const LtMapOptPose,
    gravity_ref_count: usize,
    edges: *const LtMapOptEdge,
    edge_count: usize,
    config: *const LtMapOptPgoConfig,
    poses_out: *mut LtMapOptPose,
    report_out: *mut LtMapOptPgoReport,
) -> i32 {
    ffi_guard(|| {
        if report_out.is_null() {
            set_last_error("null report_out");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        if (pose_count > 0 && (initial_poses.is_null() || poses_out.is_null()))
            || (gravity_ref_count > 0 && gravity_ref.is_null())
            || (edge_count > 0 && edges.is_null())
        {
            set_last_error("null buffer pointer in lt_map_opt_solve_gravity_pgo");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let cfg = config.as_ref().copied().unwrap_or_default();
        let init_slice = if pose_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(initial_poses, pose_count)
        };
        let ref_slice = if gravity_ref_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(gravity_ref, gravity_ref_count)
        };
        let edge_slice = if edge_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(edges, edge_count)
        };
        let (solved, report) = pgo::solve_gravity_pgo(init_slice, ref_slice, edge_slice, &cfg);
        *report_out = report;
        if report.status == LT_MAP_OPT_PGO_OK && solved.len() == pose_count && pose_count > 0 {
            slice::from_raw_parts_mut(poses_out, pose_count).copy_from_slice(&solved);
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// All non-null pointers must reference valid memory for their declared counts.
pub unsafe extern "C" fn lt_map_opt_solve_se3_pgo(
    initial_poses: *const LtMapOptPose,
    pose_count: usize,
    edges: *const LtMapOptEdge,
    edge_count: usize,
    gravity_priors: *const LtMapOptGravityPrior,
    gravity_prior_count: usize,
    config: *const LtMapOptPgoConfig,
    poses_out: *mut LtMapOptPose,
    report_out: *mut LtMapOptPgoReport,
) -> i32 {
    ffi_guard(|| {
        if report_out.is_null() {
            set_last_error("null report_out");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        if (pose_count > 0 && (initial_poses.is_null() || poses_out.is_null()))
            || (edge_count > 0 && edges.is_null())
            || (gravity_prior_count > 0 && gravity_priors.is_null())
        {
            set_last_error("null buffer pointer in lt_map_opt_solve_se3_pgo");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let cfg = config.as_ref().copied().unwrap_or_default();
        let init_slice = if pose_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(initial_poses, pose_count)
        };
        let edge_slice = if edge_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(edges, edge_count)
        };
        let prior_slice = if gravity_prior_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(gravity_priors, gravity_prior_count)
        };
        let (solved, report) = pgo::solve_se3_pgo(init_slice, edge_slice, prior_slice, &cfg);
        *report_out = report;
        if report.status == LT_MAP_OPT_PGO_OK && solved.len() == pose_count && pose_count > 0 {
            slice::from_raw_parts_mut(poses_out, pose_count).copy_from_slice(&solved);
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// `handle` and all non-null buffer pointers must be valid for their declared counts.
pub unsafe extern "C" fn lt_map_opt_pgo_solver_step_se3(
    handle: *mut LtMapOptPgoSolverHandle,
    initial_poses: *const LtMapOptPose,
    pose_count: usize,
    edges: *const LtMapOptEdge,
    edge_count: usize,
    gravity_priors: *const LtMapOptGravityPrior,
    gravity_prior_count: usize,
    poses_out: *mut LtMapOptPose,
    report_out: *mut LtMapOptPgoReport,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null pgo solver handle");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        let mut rep = LtMapOptPgoReport::default();
        let rc = lt_map_opt_solve_se3_pgo(
            initial_poses,
            pose_count,
            edges,
            edge_count,
            gravity_priors,
            gravity_prior_count,
            &h.config,
            poses_out,
            &mut rep,
        );
        h.last_report = rep;
        if !report_out.is_null() {
            *report_out = rep;
        }
        rc
    })
}

