use std::ffi::{c_char, c_void};
use std::slice;

use crate::bspline::LtScanBsplineView;
use crate::bspline_opt::{
    self, AStarBackend, ClearanceSource, LtScanOptConstrainedInput, LtScanOptInitInput,
    LtScanOptInitOutput, LtScanOptMovingObj, LtScanOptReboundInput, LtScanOptRefineInput,
    LtScanOptSolveConstrainedInput, LtScanOptSolveOutput, LtScanOptSolveReboundInput,
    LtScanOptSolveRefineInput, OptWorkspace,
};
use crate::catch_c;
use crate::ffi::bspline::unpack_bspline;
use crate::ffi::dyn_astar::LtScanAStarHandle;
use crate::lbfgs::{self, LbfgsWorkspace, LtScanLbfgsParams};
use crate::scan_grid::LtScanClearanceSample;

pub struct LtScanLbfgsWorkspaceHandle {
    ws: LbfgsWorkspace,
}

pub struct LtScanOptWorkspaceHandle {
    pub(crate) ws: OptWorkspace,
    astar_path_flat: Vec<f64>,
}

pub type LtScanLbfgsEvalCallback =
    unsafe extern "C" fn(instance: *mut c_void, x: *const f64, g: *mut f64, n: i32) -> f64;
pub type LtScanLbfgsStepboundCallback =
    unsafe extern "C" fn(instance: *mut c_void, xp: *const f64, d: *const f64, n: i32) -> f64;
pub type LtScanLbfgsProgressCallback = unsafe extern "C" fn(
    instance: *mut c_void,
    x: *const f64,
    g: *const f64,
    fx: f64,
    xnorm: f64,
    gnorm: f64,
    step: f64,
    n: i32,
    k: i32,
    ls: i32,
) -> i32;

#[inline]
unsafe fn unpack_rebound_slices<'a>(
    inp: &'a LtScanOptReboundInput,
) -> Option<(
    &'a [f64],
    usize,
    usize,
    &'a [i32],
    &'a [f64],
    Option<&'a [f64]>,
    Option<&'a [f64]>,
    Option<&'a [u8]>,
)> {
    if inp.cols <= 0 || inp.order < 0 || inp.points.is_null() {
        return None;
    }
    let cols = inp.cols as usize;
    let order = inp.order as usize;
    let total = cols.checked_mul(3)?;
    let q = slice::from_raw_parts(inp.points, total);
    let pair_offsets: &[i32] = if inp.pair_offsets.is_null() {
        &[]
    } else {
        slice::from_raw_parts(inp.pair_offsets, cols.checked_add(1)?)
    };
    let base_dirs: &[f64] = if inp.base_dirs.is_null() || inp.base_dirs_len == 0 {
        &[]
    } else {
        slice::from_raw_parts(inp.base_dirs, inp.base_dirs_len)
    };
    let ry = if inp.rebound_yaws.is_null() {
        None
    } else {
        Some(slice::from_raw_parts(inp.rebound_yaws, cols))
    };
    let rpy = if inp.rebound_preview_yaws.is_null() {
        None
    } else {
        Some(slice::from_raw_parts(inp.rebound_preview_yaws, cols))
    };
    let rm = if inp.rebound_measured.is_null() {
        None
    } else {
        Some(slice::from_raw_parts(inp.rebound_measured, cols))
    };
    Some((q, cols, order, pair_offsets, base_dirs, ry, rpy, rm))
}

#[no_mangle]
/// # Safety
/// `points` (`3 * cols`), `cost_out`, and `grad_inout` (`3 * cols`) must be valid pointers.
pub unsafe extern "C" fn lt_scan_opt_calc_smoothness_cost(
    points: *const f64,
    cols: usize,
    use_jerk: u8,
    cost_out: *mut f64,
    grad_inout: *mut f64,
) -> i32 {
    catch_c(-1, || {
        if points.is_null() || cost_out.is_null() || grad_inout.is_null() {
            return -1;
        }
        let Some(total) = cols.checked_mul(3) else {
            return -1;
        };
        let q = slice::from_raw_parts(points, total);
        let grad = slice::from_raw_parts_mut(grad_inout, total);
        *cost_out = bspline_opt::calc_smoothness_cost(q, cols, use_jerk != 0, grad);
        0
    })
}

#[no_mangle]
/// # Safety
/// `points` (`3 * cols`), `cost_out`, and `grad_inout` (`3 * cols`) must be valid pointers.
pub unsafe extern "C" fn lt_scan_opt_calc_feasibility_cost(
    points: *const f64,
    cols: usize,
    bspline_interval: f64,
    max_vel: f64,
    max_acc: f64,
    cost_out: *mut f64,
    grad_inout: *mut f64,
) -> i32 {
    catch_c(-1, || {
        if points.is_null() || cost_out.is_null() || grad_inout.is_null() {
            return -1;
        }
        let Some(total) = cols.checked_mul(3) else {
            return -1;
        };
        let q = slice::from_raw_parts(points, total);
        let grad = slice::from_raw_parts_mut(grad_inout, total);
        *cost_out =
            bspline_opt::calc_feasibility_cost(q, cols, bspline_interval, max_vel, max_acc, grad);
        0
    })
}

#[no_mangle]
/// # Safety
/// `input`, `cost_out`, and `grad_inout` (`3 * input.cols`) must be valid pointers.
pub unsafe extern "C" fn lt_scan_opt_calc_distance_cost_rebound(
    input: *const LtScanOptReboundInput,
    cost_out: *mut f64,
    grad_inout: *mut f64,
) -> i32 {
    catch_c(-1, || {
        let Some(inp) = input.as_ref() else {
            return -1;
        };
        if cost_out.is_null() || grad_inout.is_null() {
            return -1;
        }
        let Some((q, cols, order, pair_offsets, base_dirs, ry, rpy, rm)) =
            unpack_rebound_slices(inp)
        else {
            return -1;
        };
        let cb_adapter =
            |pt: [f64; 3], yaw: f64, clearance_m: f64, hits: &mut [LtScanClearanceSample; 4]| {
                if let Some(func) = inp.clearance_cb {
                    func(
                        inp.clearance_ctx,
                        pt[0],
                        pt[1],
                        pt[2],
                        yaw,
                        clearance_m,
                        hits.as_mut_ptr(),
                    )
                } else {
                    0
                }
            };
        let clearance_src = if let Some(gh) = inp.grid_handle.as_ref() {
            ClearanceSource::Grid(gh.view())
        } else if inp.clearance_cb.is_some() {
            ClearanceSource::Fn(&cb_adapter)
        } else {
            ClearanceSource::None
        };
        let grad = slice::from_raw_parts_mut(grad_inout, 3 * cols);
        *cost_out = bspline_opt::calc_distance_cost_rebound(
            q,
            cols,
            order,
            inp.clearance,
            inp.lambda2,
            inp.new_lambda2,
            pair_offsets,
            base_dirs,
            ry,
            rpy,
            rm,
            &clearance_src,
            grad,
        );
        0
    })
}

#[no_mangle]
/// # Safety
/// `points` (`3 * cols`), `ref_pts` (`3 * ref_pts_count`), `cost_out`, and `grad_inout`
/// (`3 * cols`) must be valid pointers.
pub unsafe extern "C" fn lt_scan_opt_calc_fitness_cost(
    points: *const f64,
    cols: usize,
    order: i32,
    ref_pts: *const f64,
    ref_pts_count: usize,
    cost_out: *mut f64,
    grad_inout: *mut f64,
) -> i32 {
    catch_c(-1, || {
        if points.is_null() || cost_out.is_null() || grad_inout.is_null() || order < 0 {
            return -1;
        }
        let Some(total) = cols.checked_mul(3) else {
            return -1;
        };
        let Some(ref_len) = ref_pts_count.checked_mul(3) else {
            return -1;
        };
        let q = slice::from_raw_parts(points, total);
        let refs: &[f64] = if ref_pts.is_null() || ref_pts_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(ref_pts, ref_len)
        };
        let grad = slice::from_raw_parts_mut(grad_inout, total);
        *cost_out = bspline_opt::calc_fitness_cost(q, cols, order as usize, refs, grad);
        0
    })
}

#[no_mangle]
/// # Safety
/// `points` (`3 * cols`), `objs` (`obj_count`), `cost_out`, and `grad_inout` (`3 * cols`)
/// must be valid pointers.
pub unsafe extern "C" fn lt_scan_opt_calc_moving_obj_cost(
    points: *const f64,
    cols: usize,
    order: i32,
    bspline_interval: f64,
    start_time_s: f64,
    clearance: f64,
    objs: *const LtScanOptMovingObj,
    obj_count: usize,
    cost_out: *mut f64,
    grad_inout: *mut f64,
) -> i32 {
    catch_c(-1, || {
        if points.is_null() || cost_out.is_null() || grad_inout.is_null() || order < 0 {
            return -1;
        }
        let Some(total) = cols.checked_mul(3) else {
            return -1;
        };
        let q = slice::from_raw_parts(points, total);
        let obj_slice: &[LtScanOptMovingObj] = if objs.is_null() || obj_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(objs, obj_count)
        };
        let grad = slice::from_raw_parts_mut(grad_inout, total);
        *cost_out = bspline_opt::calc_moving_obj_cost(
            q,
            cols,
            order as usize,
            bspline_interval,
            start_time_s,
            clearance,
            obj_slice,
            grad,
        );
        0
    })
}

#[no_mangle]
/// # Safety
/// All pointers must be valid for `3 * input.cols` (`n_vars` for `grad_vars_out`).
pub unsafe extern "C" fn lt_scan_opt_combine_rebound_after_smoothness(
    input: *const LtScanOptReboundInput,
    f_smoothness: f64,
    g_smoothness: *const f64,
    g_distance_scratch: *mut f64,
    g_feasibility_scratch: *mut f64,
    f_combine_out: *mut f64,
    grad_vars_out: *mut f64,
    n_vars: usize,
) -> i32 {
    catch_c(-1, || {
        let Some(inp) = input.as_ref() else {
            return -1;
        };
        if g_smoothness.is_null()
            || g_distance_scratch.is_null()
            || g_feasibility_scratch.is_null()
            || f_combine_out.is_null()
            || (n_vars > 0 && grad_vars_out.is_null())
        {
            return -1;
        }
        let Some((q, cols, order, pair_offsets, base_dirs, ry, rpy, rm)) =
            unpack_rebound_slices(inp)
        else {
            return -1;
        };
        let cb_adapter =
            |pt: [f64; 3], yaw: f64, clearance_m: f64, hits: &mut [LtScanClearanceSample; 4]| {
                if let Some(func) = inp.clearance_cb {
                    func(
                        inp.clearance_ctx,
                        pt[0],
                        pt[1],
                        pt[2],
                        yaw,
                        clearance_m,
                        hits.as_mut_ptr(),
                    )
                } else {
                    0
                }
            };
        let clearance_src = if let Some(gh) = inp.grid_handle.as_ref() {
            ClearanceSource::Grid(gh.view())
        } else if inp.clearance_cb.is_some() {
            ClearanceSource::Fn(&cb_adapter)
        } else {
            ClearanceSource::None
        };
        let gs = slice::from_raw_parts(g_smoothness, 3 * cols);
        let gd = slice::from_raw_parts_mut(g_distance_scratch, 3 * cols);
        let gf = slice::from_raw_parts_mut(g_feasibility_scratch, 3 * cols);
        let gv = if n_vars == 0 {
            &mut [][..]
        } else {
            slice::from_raw_parts_mut(grad_vars_out, n_vars)
        };
        *f_combine_out = bspline_opt::combine_rebound_after_smoothness(
            q,
            cols,
            order,
            inp.bspline_interval,
            inp.clearance,
            inp.max_vel,
            inp.max_acc,
            inp.lambda1,
            inp.lambda2,
            inp.new_lambda2,
            inp.lambda3,
            pair_offsets,
            base_dirs,
            ry,
            rpy,
            rm,
            &clearance_src,
            f_smoothness,
            gs,
            gd,
            gf,
            gv,
        );
        0
    })
}

#[no_mangle]
/// # Safety
/// All pointers must be valid for `3 * input.cols` (`n_vars` for `grad_vars_out`).
pub unsafe extern "C" fn lt_scan_opt_combine_cost_rebound(
    input: *const LtScanOptReboundInput,
    g_smooth_scratch: *mut f64,
    g_distance_scratch: *mut f64,
    g_feasibility_scratch: *mut f64,
    f_combine_out: *mut f64,
    grad_vars_out: *mut f64,
    n_vars: usize,
) -> i32 {
    catch_c(-1, || {
        let Some(inp) = input.as_ref() else {
            return -1;
        };
        if g_smooth_scratch.is_null() || inp.cols <= 0 || inp.points.is_null() {
            return -1;
        }
        let cols = inp.cols as usize;
        let Some(total) = cols.checked_mul(3) else {
            return -1;
        };
        let q = slice::from_raw_parts(inp.points, total);
        let gs = slice::from_raw_parts_mut(g_smooth_scratch, total);
        gs.fill(0.0);
        let f_smooth = bspline_opt::calc_smoothness_cost(q, cols, true, gs);
        lt_scan_opt_combine_rebound_after_smoothness(
            input,
            f_smooth,
            g_smooth_scratch,
            g_distance_scratch,
            g_feasibility_scratch,
            f_combine_out,
            grad_vars_out,
            n_vars,
        )
    })
}

#[no_mangle]
/// # Safety
/// All pointers must be valid for `3 * input.cols` (`n_vars` for `grad_vars_out`).
pub unsafe extern "C" fn lt_scan_opt_combine_cost_refine(
    input: *const LtScanOptRefineInput,
    g_smooth_scratch: *mut f64,
    g_fitness_scratch: *mut f64,
    g_feasibility_scratch: *mut f64,
    f_combine_out: *mut f64,
    grad_vars_out: *mut f64,
    n_vars: usize,
) -> i32 {
    catch_c(-1, || {
        let Some(inp) = input.as_ref() else {
            return -1;
        };
        if inp.cols <= 0
            || inp.order < 0
            || inp.points.is_null()
            || g_smooth_scratch.is_null()
            || g_fitness_scratch.is_null()
            || g_feasibility_scratch.is_null()
            || f_combine_out.is_null()
            || (n_vars > 0 && grad_vars_out.is_null())
        {
            return -1;
        }
        let cols = inp.cols as usize;
        let Some(total) = cols.checked_mul(3) else {
            return -1;
        };
        let Some(ref_len) = inp.ref_pts_count.checked_mul(3) else {
            return -1;
        };
        let q = slice::from_raw_parts(inp.points, total);
        let refs: &[f64] = if inp.ref_pts.is_null() || inp.ref_pts_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(inp.ref_pts, ref_len)
        };
        let gs = slice::from_raw_parts_mut(g_smooth_scratch, total);
        let gfit = slice::from_raw_parts_mut(g_fitness_scratch, total);
        let gfeas = slice::from_raw_parts_mut(g_feasibility_scratch, total);
        let gv = if n_vars == 0 {
            &mut [][..]
        } else {
            slice::from_raw_parts_mut(grad_vars_out, n_vars)
        };
        *f_combine_out = bspline_opt::combine_cost_refine(
            q,
            cols,
            inp.order as usize,
            inp.bspline_interval,
            inp.max_vel,
            inp.max_acc,
            inp.lambda1,
            inp.lambda3,
            inp.lambda4,
            refs,
            gs,
            gfit,
            gfeas,
            gv,
        );
        0
    })
}

#[no_mangle]
/// # Safety
/// All pointers must be valid for their declared dimensions.
pub unsafe extern "C" fn lt_scan_opt_eval_constrained(
    input: *const LtScanOptConstrainedInput,
    g_smooth_scratch: *mut f64,
    g_fitness_scratch: *mut f64,
    g_feasibility_scratch: *mut f64,
    g_additional_scratch: *mut f64,
    constraints_out: *mut f64,
    f_combine_out: *mut f64,
    grad_vars_out: *mut f64,
    n_vars: usize,
) -> i32 {
    catch_c(-1, || {
        let Some(inp) = input.as_ref() else {
            return -1;
        };
        let ref_inp = &inp.refine;
        if ref_inp.cols <= 0
            || ref_inp.order < 0
            || ref_inp.points.is_null()
            || g_smooth_scratch.is_null()
            || g_fitness_scratch.is_null()
            || g_feasibility_scratch.is_null()
            || g_additional_scratch.is_null()
            || f_combine_out.is_null()
            || (inp.constraint_count > 0 && (inp.multipliers.is_null() || constraints_out.is_null()))
            || (n_vars > 0 && grad_vars_out.is_null())
        {
            return -1;
        }
        let cols = ref_inp.cols as usize;
        let Some(total) = cols.checked_mul(3) else {
            return -1;
        };
        let Some(ref_len) = ref_inp.ref_pts_count.checked_mul(3) else {
            return -1;
        };
        let q = slice::from_raw_parts(ref_inp.points, total);
        let refs: &[f64] = if ref_inp.ref_pts.is_null() || ref_inp.ref_pts_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(ref_inp.ref_pts, ref_len)
        };
        let mults: &[f64] = if inp.constraint_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(inp.multipliers, inp.constraint_count)
        };
        let cons: &mut [f64] = if inp.constraint_count == 0 {
            &mut [][..]
        } else {
            slice::from_raw_parts_mut(constraints_out, inp.constraint_count)
        };
        let gs = slice::from_raw_parts_mut(g_smooth_scratch, total);
        let gfit = slice::from_raw_parts_mut(g_fitness_scratch, total);
        let gfeas = slice::from_raw_parts_mut(g_feasibility_scratch, total);
        let gadd = slice::from_raw_parts_mut(g_additional_scratch, total);
        let gv = if n_vars == 0 {
            &mut [][..]
        } else {
            slice::from_raw_parts_mut(grad_vars_out, n_vars)
        };
        *f_combine_out = bspline_opt::eval_constrained_augmented(
            q,
            cols,
            ref_inp.order as usize,
            ref_inp.bspline_interval,
            ref_inp.max_vel,
            ref_inp.max_acc,
            ref_inp.lambda1,
            ref_inp.lambda3,
            ref_inp.lambda4,
            refs,
            inp.rho,
            inp.use_body_limits != 0,
            inp.body_cos_yaw,
            inp.body_sin_yaw,
            inp.max_body_vx,
            inp.max_body_vy,
            mults,
            gs,
            gfit,
            gfeas,
            gadd,
            cons,
            gv,
        );
        0
    })
}

#[no_mangle]
pub extern "C" fn lt_scan_lbfgs_strerror(err: i32) -> *const c_char {
    lbfgs::strerror_cstr(err).as_ptr() as *const c_char
}

#[no_mangle]
/// # Safety
/// `out` must be a valid writable pointer to `LtScanLbfgsParams`.
pub unsafe extern "C" fn lt_scan_lbfgs_default_params(out: *mut LtScanLbfgsParams) {
    catch_c((), || {
        if let Some(dst) = out.as_mut() {
            *dst = LtScanLbfgsParams::default();
        }
    });
}

#[no_mangle]
pub extern "C" fn lt_scan_lbfgs_workspace_create() -> *mut LtScanLbfgsWorkspaceHandle {
    catch_c(std::ptr::null_mut(), || {
        Box::into_raw(Box::new(LtScanLbfgsWorkspaceHandle {
            ws: LbfgsWorkspace::new(),
        }))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or previously returned by `lt_scan_lbfgs_workspace_create`.
pub unsafe extern "C" fn lt_scan_lbfgs_workspace_destroy(handle: *mut LtScanLbfgsWorkspaceHandle) {
    catch_c((), || {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    });
}

#[no_mangle]
/// # Safety
/// All pointer arguments must be valid non-null writable pointers.
pub unsafe extern "C" fn lt_scan_lbfgs_update_trial_interval(
    x: *mut f64,
    fx: *mut f64,
    dx: *mut f64,
    y: *mut f64,
    fy: *mut f64,
    dy: *mut f64,
    t: *mut f64,
    ft: *mut f64,
    dt: *mut f64,
    tmin: f64,
    tmax: f64,
    brackt: *mut i32,
) -> i32 {
    catch_c(lbfgs::LBFGSERR_INVALIDPARAMETERS, || {
        let (
            Some(x),
            Some(fx),
            Some(dx),
            Some(y),
            Some(fy),
            Some(dy),
            Some(t),
            Some(ft),
            Some(dt),
            Some(brackt),
        ) = (
            x.as_mut(),
            fx.as_mut(),
            dx.as_mut(),
            y.as_mut(),
            fy.as_mut(),
            dy.as_mut(),
            t.as_mut(),
            ft.as_mut(),
            dt.as_mut(),
            brackt.as_mut(),
        )
        else {
            return lbfgs::LBFGSERR_INVALIDPARAMETERS;
        };
        lbfgs::update_trial_interval(x, fx, dx, y, fy, dy, t, ft, dt, tmin, tmax, brackt)
    })
}

#[no_mangle]
/// # Safety
/// `x` must point to `n` writable `f64`s; `eval_cb` must be non-null; `ptr_fx`,
/// `stepbound_cb`, `progress_cb`, `params`, and `workspace` may be null.
pub unsafe extern "C" fn lt_scan_lbfgs_optimize(
    n: i32,
    x: *mut f64,
    ptr_fx: *mut f64,
    eval_cb: Option<LtScanLbfgsEvalCallback>,
    stepbound_cb: Option<LtScanLbfgsStepboundCallback>,
    progress_cb: Option<LtScanLbfgsProgressCallback>,
    instance: *mut c_void,
    params: *const LtScanLbfgsParams,
    workspace: *mut LtScanLbfgsWorkspaceHandle,
) -> i32 {
    catch_c(lbfgs::LBFGSERR_UNKNOWNERROR, || {
        if n <= 0 {
            return lbfgs::LBFGSERR_INVALID_N;
        }
        let Some(eval_fn) = eval_cb else {
            return lbfgs::LBFGSERR_INVALIDPARAMETERS;
        };
        if x.is_null() {
            return lbfgs::LBFGSERR_INVALIDPARAMETERS;
        }
        let param = params.as_ref().copied().unwrap_or_default();
        let x_slice = slice::from_raw_parts_mut(x, n as usize);

        let mut local_ws = LbfgsWorkspace::new();
        let ws: &mut LbfgsWorkspace = match workspace.as_mut() {
            Some(h) => &mut h.ws,
            None => &mut local_ws,
        };

        let mut eval = |xv: &[f64], g: &mut [f64]| -> f64 {
            eval_fn(instance, xv.as_ptr(), g.as_mut_ptr(), n)
        };
        let mut sb_adapter = |xp: &[f64], d: &[f64]| -> f64 {
            stepbound_cb.unwrap()(instance, xp.as_ptr(), d.as_ptr(), n)
        };
        let mut prog_adapter = |xv: &[f64],
                                g: &[f64],
                                fx: f64,
                                xnorm: f64,
                                gnorm: f64,
                                step: f64,
                                n_cb: i32,
                                k: i32,
                                ls: i32|
         -> i32 {
            progress_cb.unwrap()(
                instance,
                xv.as_ptr(),
                g.as_ptr(),
                fx,
                xnorm,
                gnorm,
                step,
                n_cb,
                k,
                ls,
            )
        };

        let (ret, fx) = lbfgs::lbfgs_optimize(
            x_slice,
            &param,
            ws,
            &mut eval,
            if stepbound_cb.is_some() {
                Some(&mut sb_adapter)
            } else {
                None
            },
            if progress_cb.is_some() {
                Some(&mut prog_adapter)
            } else {
                None
            },
        );
        if let Some(dst) = ptr_fx.as_mut() {
            *dst = fx;
        }
        ret
    })
}

#[no_mangle]
pub extern "C" fn lt_scan_opt_reason_str(code: i32) -> *const c_char {
    bspline_opt::opt_reason_cstr(code).as_ptr() as *const c_char
}

#[no_mangle]
pub extern "C" fn lt_scan_opt_workspace_create() -> *mut LtScanOptWorkspaceHandle {
    catch_c(std::ptr::null_mut(), || {
        Box::into_raw(Box::new(LtScanOptWorkspaceHandle {
            ws: OptWorkspace::new(),
            astar_path_flat: Vec::new(),
        }))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or previously returned by `lt_scan_opt_workspace_create`.
pub unsafe extern "C" fn lt_scan_opt_workspace_destroy(handle: *mut LtScanOptWorkspaceHandle) {
    catch_c((), || {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    });
}

#[no_mangle]
/// # Safety
/// `view`, `grid_handle`, and `out` must be valid pointers (`ws` may be null).
/// Returns `1` if collision-free, `0` if blocked, `-1` on invalid arguments.
pub unsafe extern "C" fn lt_scan_opt_check_trajectory_collision_free(
    view: *const LtScanBsplineView,
    grid_handle: *const crate::ffi::scan_grid::LtScanGridHandle,
    heading_preview_time_s: f64,
    check_full_span: u8,
    ws: *mut LtScanOptWorkspaceHandle,
    out: *mut LtScanOptSolveOutput,
) -> i32 {
    catch_c(-1, || {
        let (Some((v, controls, knots)), Some(gh), Some(dst)) =
            (unpack_bspline(view), grid_handle.as_ref(), out.as_mut())
        else {
            return -1;
        };
        if v.rows != 3 || v.last_knot < 0 || (v.last_knot as usize) >= knots.len() {
            return -1;
        }
        let mut local_scratch = Vec::new();
        let vel_buf = match ws.as_mut() {
            Some(h) => h.ws.vel_scratch(),
            None => &mut local_scratch,
        };
        let grid_view = gh.view();
        let ok = bspline_opt::check_trajectory_collision_free(
            controls,
            v.cols as usize,
            v.degree as usize,
            v.last_knot as usize,
            knots,
            v.uniform_knots != 0,
            v.uniform_step,
            heading_preview_time_s,
            check_full_span != 0,
            &grid_view,
            vel_buf,
            dst,
        );
        dst.success = u8::from(ok);
        i32::from(ok)
    })
}

#[no_mangle]
/// # Safety
/// `input`, `points_inout` (`3 * input.cols`), and `out` must be valid pointers (`ws` may be null).
pub unsafe extern "C" fn lt_scan_opt_solve_refine(
    ws: *mut LtScanOptWorkspaceHandle,
    input: *const LtScanOptSolveRefineInput,
    points_inout: *mut f64,
    out: *mut LtScanOptSolveOutput,
) -> i32 {
    catch_c(-1, || {
        let (Some(inp), Some(dst)) = (input.as_ref(), out.as_mut()) else {
            return -1;
        };
        if inp.cols <= 0 || inp.order < 0 || points_inout.is_null() {
            return -1;
        }
        let cols = inp.cols as usize;
        let Some(total) = cols.checked_mul(3) else {
            return -1;
        };
        if inp.ref_pts_count > 0 && inp.ref_pts.is_null() {
            return -1;
        }
        let Some(ref_len) = inp.ref_pts_count.checked_mul(3) else {
            return -1;
        };
        let pts = slice::from_raw_parts_mut(points_inout, total);
        let refs: &[f64] = if inp.ref_pts_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(inp.ref_pts, ref_len)
        };
        let grid_view = inp.grid_handle.as_ref().map(|gh| gh.view());
        let mut local_ws = OptWorkspace::new();
        let workspace = match ws.as_mut() {
            Some(h) => &mut h.ws,
            None => &mut local_ws,
        };
        *dst = bspline_opt::solve_refine(
            pts,
            cols,
            inp.order as usize,
            inp.bspline_interval,
            inp.max_vel,
            inp.max_acc,
            inp.lambda1,
            inp.lambda3,
            inp.lambda4,
            inp.heading_preview_time_s,
            refs,
            grid_view.as_ref(),
            inp.check_full_span != 0,
            workspace,
        );
        0
    })
}

#[no_mangle]
/// # Safety
/// `input`, `points_inout` (`3 * input.refine.cols`), and `out` must be valid pointers (`ws` may be null).
pub unsafe extern "C" fn lt_scan_opt_solve_constrained(
    ws: *mut LtScanOptWorkspaceHandle,
    input: *const LtScanOptSolveConstrainedInput,
    points_inout: *mut f64,
    out: *mut LtScanOptSolveOutput,
) -> i32 {
    catch_c(-1, || {
        let (Some(inp), Some(dst)) = (input.as_ref(), out.as_mut()) else {
            return -1;
        };
        let ref_inp = &inp.refine;
        if ref_inp.cols <= 0 || ref_inp.order < 0 || points_inout.is_null() {
            return -1;
        }
        let cols = ref_inp.cols as usize;
        let Some(total) = cols.checked_mul(3) else {
            return -1;
        };
        if ref_inp.ref_pts_count > 0 && ref_inp.ref_pts.is_null() {
            return -1;
        }
        let Some(ref_len) = ref_inp.ref_pts_count.checked_mul(3) else {
            return -1;
        };
        let pts = slice::from_raw_parts_mut(points_inout, total);
        let refs: &[f64] = if ref_inp.ref_pts_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(ref_inp.ref_pts, ref_len)
        };
        let grid_view = ref_inp.grid_handle.as_ref().map(|gh| gh.view());
        let mut local_ws = OptWorkspace::new();
        let workspace = match ws.as_mut() {
            Some(h) => &mut h.ws,
            None => &mut local_ws,
        };
        *dst = bspline_opt::solve_constrained(
            pts,
            cols,
            ref_inp.order as usize,
            ref_inp.bspline_interval,
            ref_inp.max_vel,
            ref_inp.max_acc,
            ref_inp.lambda1,
            ref_inp.lambda3,
            ref_inp.lambda4,
            ref_inp.heading_preview_time_s,
            refs,
            inp.use_body_limits != 0,
            inp.body_yaw,
            inp.max_body_vx,
            inp.max_body_vy,
            grid_view.as_ref(),
            workspace,
        );
        0
    })
}

#[no_mangle]
/// # Safety
/// `ws`, `input`, `input.grid_handle`, `input.init_points` (`3 * input.cols`), and `out`
/// must be valid non-null pointers. Returned slice pointers in `*out` borrow `ws`'s
/// reusable buffers and remain valid until the next mutating call on `ws`.
pub unsafe extern "C" fn lt_scan_opt_init_control_points(
    ws: *mut LtScanOptWorkspaceHandle,
    input: *const LtScanOptInitInput,
    out: *mut LtScanOptInitOutput,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(inp), Some(dst)) = (ws.as_mut(), input.as_ref(), out.as_mut()) else {
            return -1;
        };
        let Some(gh) = inp.grid_handle.as_ref() else {
            return -1;
        };
        if inp.cols <= 0 || inp.order < 0 || inp.init_points.is_null() {
            return -1;
        }
        let cols = inp.cols as usize;
        let Some(total) = cols.checked_mul(3) else {
            return -1;
        };
        let init_pts = slice::from_raw_parts(inp.init_points, total);
        let cps_pts = if inp.cps_points.is_null() {
            init_pts
        } else {
            slice::from_raw_parts(inp.cps_points, total)
        };
        let flag_first_init = inp.flag_first_init != 0;
        let existing_pair_offsets: &[i32] =
            if flag_first_init || inp.existing_pair_offsets.is_null() {
                &[]
            } else {
                let Some(off_len) = cols.checked_add(1) else {
                    return -1;
                };
                slice::from_raw_parts(inp.existing_pair_offsets, off_len)
            };
        let existing_base_dirs: &[f64] = if flag_first_init
            || inp.existing_base_dirs.is_null()
            || inp.existing_base_dirs_len == 0
        {
            &[]
        } else {
            slice::from_raw_parts(inp.existing_base_dirs, inp.existing_base_dirs_len)
        };

        let grid_view = gh.view();
        let workspace = &mut h.ws;
        if let Some(ah) = inp.astar_handle.as_mut() {
            bspline_opt::init_control_points(
                init_pts,
                cps_pts,
                cols,
                inp.order as usize,
                flag_first_init,
                existing_pair_offsets,
                existing_base_dirs,
                &grid_view,
                AStarBackend::Direct(&mut ah.astar),
                workspace,
            );
        } else if let Some(func) = inp.astar_cb {
            const ASTAR_PATH_CAP: usize = 8192;
            let path_flat = &mut h.astar_path_flat;
            if path_flat.len() < ASTAR_PATH_CAP * 3 {
                path_flat.resize(ASTAR_PATH_CAP * 3, 0.0);
            }
            let mut astar_adapter = |step_size: f64,
                                     start: [f64; 3],
                                     end: [f64; 3],
                                     out_path: &mut Vec<[f64; 3]>|
             -> i32 {
                let mut len = 0usize;
                let rc = func(
                    inp.astar_ctx,
                    step_size,
                    start.as_ptr(),
                    end.as_ptr(),
                    path_flat.as_mut_ptr(),
                    ASTAR_PATH_CAP,
                    &mut len,
                );
                if rc == 0 {
                    let count = len.min(ASTAR_PATH_CAP);
                    out_path.clear();
                    out_path.reserve(count);
                    for i in 0..count {
                        out_path.push([
                            path_flat[3 * i],
                            path_flat[3 * i + 1],
                            path_flat[3 * i + 2],
                        ]);
                    }
                }
                rc
            };
            bspline_opt::init_control_points(
                init_pts,
                cps_pts,
                cols,
                inp.order as usize,
                flag_first_init,
                existing_pair_offsets,
                existing_base_dirs,
                &grid_view,
                AStarBackend::Callback(&mut astar_adapter),
                workspace,
            );
        } else {
            bspline_opt::init_control_points(
                init_pts,
                cps_pts,
                cols,
                inp.order as usize,
                flag_first_init,
                existing_pair_offsets,
                existing_base_dirs,
                &grid_view,
                AStarBackend::Workspace,
                workspace,
            );
        }

        let pair_offsets = workspace.init_pair_offsets();
        let base_dirs = workspace.init_base_dirs();
        let flag_temp = workspace.init_flag_temp();
        let path_offsets = workspace.init_path_offsets();
        let path_pts = workspace.init_path_points();
        let path_count = path_offsets.len().saturating_sub(1);
        *dst = LtScanOptInitOutput {
            pair_offsets: if pair_offsets.is_empty() {
                std::ptr::null()
            } else {
                pair_offsets.as_ptr()
            },
            base_dirs: if base_dirs.is_empty() {
                std::ptr::null()
            } else {
                base_dirs.as_ptr()
            },
            base_dirs_len: base_dirs.len(),
            flag_temp: if flag_temp.is_empty() {
                std::ptr::null()
            } else {
                flag_temp.as_ptr()
            },
            path_count,
            path_offsets: if path_count == 0 {
                std::ptr::null()
            } else {
                path_offsets.as_ptr()
            },
            path_points_xyz: if path_pts.is_empty() {
                std::ptr::null()
            } else {
                path_pts.as_ptr() as *const f64
            },
        };
        0
    })
}

#[no_mangle]
/// # Safety
/// `input`, `input.grid_handle`, `points_inout` (`3 * input.cols`), and `out` must be valid
/// pointers (`ws`, `astar_handle`, and `input.astar_cb` may be null).
pub unsafe extern "C" fn lt_scan_opt_solve_rebound_with_astar(
    ws: *mut LtScanOptWorkspaceHandle,
    input: *const LtScanOptSolveReboundInput,
    astar_handle: *mut LtScanAStarHandle,
    points_inout: *mut f64,
    out: *mut LtScanOptSolveOutput,
) -> i32 {
    catch_c(-1, || {
        let (Some(inp), Some(dst)) = (input.as_ref(), out.as_mut()) else {
            return -1;
        };
        let Some(gh) = inp.grid_handle.as_ref() else {
            return -1;
        };
        if inp.cols <= 0 || inp.order < 0 || points_inout.is_null() {
            return -1;
        }
        let cols = inp.cols as usize;
        let Some(total) = cols.checked_mul(3) else {
            return -1;
        };
        let pts = slice::from_raw_parts_mut(points_inout, total);
        let pair_offsets: &[i32] = if inp.pair_offsets.is_null() {
            &[]
        } else {
            let Some(off_len) = cols.checked_add(1) else {
                return -1;
            };
            slice::from_raw_parts(inp.pair_offsets, off_len)
        };
        let base_dirs: &[f64] = if inp.base_dirs.is_null() || inp.base_dirs_len == 0 {
            &[]
        } else {
            slice::from_raw_parts(inp.base_dirs, inp.base_dirs_len)
        };
        let grid_view = gh.view();
        let mut local_ws = OptWorkspace::new();
        let mut local_path_flat: Vec<f64> = Vec::new();
        let (workspace, path_flat): (&mut OptWorkspace, &mut Vec<f64>) = match ws.as_mut() {
            Some(h) => (&mut h.ws, &mut h.astar_path_flat),
            None => (&mut local_ws, &mut local_path_flat),
        };

        if let Some(ah) = astar_handle.as_mut() {
            *dst = bspline_opt::solve_rebound(
                pts,
                cols,
                inp.order as usize,
                inp.bspline_interval,
                inp.clearance,
                inp.max_vel,
                inp.max_acc,
                inp.lambda1,
                inp.lambda2,
                inp.lambda3,
                inp.heading_preview_time_s,
                pair_offsets,
                base_dirs,
                &grid_view,
                AStarBackend::Direct(&mut ah.astar),
                workspace,
            );
        } else if let Some(func) = inp.astar_cb {
            const ASTAR_PATH_CAP: usize = 8192;
            if path_flat.len() < ASTAR_PATH_CAP * 3 {
                path_flat.resize(ASTAR_PATH_CAP * 3, 0.0);
            }
            let mut astar_adapter = |step_size: f64,
                                     start: [f64; 3],
                                     end: [f64; 3],
                                     out_path: &mut Vec<[f64; 3]>|
             -> i32 {
                let mut len = 0usize;
                let rc = func(
                    inp.astar_ctx,
                    step_size,
                    start.as_ptr(),
                    end.as_ptr(),
                    path_flat.as_mut_ptr(),
                    ASTAR_PATH_CAP,
                    &mut len,
                );
                if rc == 0 {
                    let count = len.min(ASTAR_PATH_CAP);
                    out_path.clear();
                    out_path.reserve(count);
                    for i in 0..count {
                        out_path.push([
                            path_flat[3 * i],
                            path_flat[3 * i + 1],
                            path_flat[3 * i + 2],
                        ]);
                    }
                }
                rc
            };
            *dst = bspline_opt::solve_rebound(
                pts,
                cols,
                inp.order as usize,
                inp.bspline_interval,
                inp.clearance,
                inp.max_vel,
                inp.max_acc,
                inp.lambda1,
                inp.lambda2,
                inp.lambda3,
                inp.heading_preview_time_s,
                pair_offsets,
                base_dirs,
                &grid_view,
                AStarBackend::Callback(&mut astar_adapter),
                workspace,
            );
        } else {
            *dst = bspline_opt::solve_rebound(
                pts,
                cols,
                inp.order as usize,
                inp.bspline_interval,
                inp.clearance,
                inp.max_vel,
                inp.max_acc,
                inp.lambda1,
                inp.lambda2,
                inp.lambda3,
                inp.heading_preview_time_s,
                pair_offsets,
                base_dirs,
                &grid_view,
                AStarBackend::Workspace,
                workspace,
            );
        }
        0
    })
}

#[no_mangle]
/// # Safety
/// `input`, `input.grid_handle`, `points_inout` (`3 * input.cols`), and `out` must be valid pointers
/// (`ws` and `input.astar_cb` may be null).
pub unsafe extern "C" fn lt_scan_opt_solve_rebound(
    ws: *mut LtScanOptWorkspaceHandle,
    input: *const LtScanOptSolveReboundInput,
    points_inout: *mut f64,
    out: *mut LtScanOptSolveOutput,
) -> i32 {
    lt_scan_opt_solve_rebound_with_astar(ws, input, std::ptr::null_mut(), points_inout, out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ffi::dyn_astar::{
        lt_scan_astar_create, lt_scan_astar_destroy, lt_scan_astar_init_pool,
    };
    use crate::ffi::scan_grid::{lt_scan_grid_create, lt_scan_grid_destroy};
    use crate::scan_grid::LtScanGridConfig;

    #[test]
    fn ffi_init_control_points_and_rebound_with_direct_astar() {
        unsafe {
            assert_eq!(
                lt_scan_opt_init_control_points(
                    std::ptr::null_mut(),
                    std::ptr::null(),
                    std::ptr::null_mut()
                ),
                -1
            );
            assert_eq!(
                lt_scan_opt_solve_rebound_with_astar(
                    std::ptr::null_mut(),
                    std::ptr::null(),
                    std::ptr::null_mut(),
                    std::ptr::null_mut(),
                    std::ptr::null_mut()
                ),
                -1
            );

            let (sx, sy, sz) = (120i32, 80i32, 20i32);
            let res = 0.10_f64;
            let bytes = ((sx * sy * sz) as usize + 7) / 8;
            let mut inf = vec![0u8; bytes];
            let mut meas = vec![0u8; bytes];
            for z in 2..=8 {
                for y in 37..=42 {
                    for x in 30..=36 {
                        let idx = ((z as usize) * (sy as usize) + (y as usize)) * (sx as usize)
                            + (x as usize);
                        inf[idx >> 3] |= 1u8 << (idx & 7);
                        meas[idx >> 3] |= 1u8 << (idx & 7);
                    }
                }
            }
            let cfg = LtScanGridConfig {
                valid: 1,
                check_obstacle: 1,
                collision_valid: 1,
                allow_boundary_departure: 0,
                configured_resolution: res,
                cylinder_offset: 0.0,
                cylinder_radius: 0.05,
                clearance_below: 0.1,
                clearance_above: 0.1,
                heading_align_threshold_rad: 0.8,
                max_departure_yaw_rate_rad_s: 1.0,
                heading_sweep_padding: 0.0,
                robot_yaw: 0.0,
                robot_pos: [-1.0, 0.0, 0.5],
                prediction_age_s: 0.0,
                prediction_horizon_s: 1.0,
                size_x: sx,
                size_y: sy,
                size_z: sz,
                resolution: res,
                aabb_min: [-2.0, -4.0, 0.0],
                aabb_max: [10.0, 4.0, 2.0],
                grid_from_planning_translation: [0.0; 3],
                grid_from_planning_yaw: 0.0,
                grid_from_planning_cos: 1.0,
                grid_from_planning_sin: 0.0,
                inflated_bits: inf.as_ptr(),
                inflated_bytes: inf.len(),
                measured_bits: meas.as_ptr(),
                measured_bytes: meas.len(),
                body_headings: std::ptr::null(),
                body_headings_count: 0,
                no_go_boxes: std::ptr::null(),
                no_go_count: 0,
                predictions: std::ptr::null(),
                prediction_count: 0,
            };
            let gh = lt_scan_grid_create(&cfg);
            let ah = lt_scan_astar_create();
            let ws = lt_scan_opt_workspace_create();
            assert!(!gh.is_null() && !ah.is_null() && !ws.is_null());
            lt_scan_astar_init_pool(ah, 100, 100, 10);

            let cols = 20i32;
            let mut pts = vec![0.0_f64; (3 * cols) as usize];
            for i in 0..(cols as usize) {
                pts[3 * i] = -1.0 + 0.35 * (i as f64);
                pts[3 * i + 2] = 0.5;
            }
            let init_inp = LtScanOptInitInput {
                init_points: pts.as_ptr(),
                cps_points: pts.as_ptr(),
                cols,
                order: 3,
                flag_first_init: 1,
                existing_pair_offsets: std::ptr::null(),
                existing_base_dirs: std::ptr::null(),
                existing_base_dirs_len: 0,
                grid_handle: gh,
                astar_handle: ah,
                astar_cb: None,
                astar_ctx: std::ptr::null_mut(),
            };
            let mut init_out = LtScanOptInitOutput::default();
            assert_eq!(lt_scan_opt_init_control_points(ws, &init_inp, &mut init_out), 0);
            assert_eq!(init_out.path_count, 1);
            assert!(!init_out.pair_offsets.is_null());
            assert!(init_out.base_dirs_len > 0);
            assert!(!init_out.path_offsets.is_null());
            assert!(!init_out.path_points_xyz.is_null());

            let pair_offsets = slice::from_raw_parts(init_out.pair_offsets, (cols + 1) as usize).to_vec();
            let base_dirs = slice::from_raw_parts(init_out.base_dirs, init_out.base_dirs_len).to_vec();

            let reb_inp = LtScanOptSolveReboundInput {
                cols,
                order: 3,
                bspline_interval: 0.25,
                clearance: 0.35,
                max_vel: 1.5,
                max_acc: 2.5,
                lambda1: 1.0,
                lambda2: 5.0,
                lambda3: 0.1,
                heading_preview_time_s: 0.8,
                pair_offsets: pair_offsets.as_ptr(),
                base_dirs: base_dirs.as_ptr(),
                base_dirs_len: base_dirs.len(),
                grid_handle: gh,
                astar_cb: None,
                astar_ctx: std::ptr::null_mut(),
            };
            let mut solve_out = LtScanOptSolveOutput::default();
            assert_eq!(
                lt_scan_opt_solve_rebound_with_astar(
                    ws,
                    &reb_inp,
                    ah,
                    pts.as_mut_ptr(),
                    &mut solve_out
                ),
                0
            );
            assert_eq!(solve_out.success, 1, "solve_out={solve_out:?}");

            lt_scan_opt_workspace_destroy(ws);
            lt_scan_astar_destroy(ah);
            lt_scan_grid_destroy(gh);
        }
    }
}
