use std::ffi::c_char;
use std::slice;

use crate::bspline::LtScanBsplineView;
use crate::bspline_opt::OptWorkspace;
use crate::catch_c;
use crate::ffi::bspline::unpack_bspline;
use crate::ffi::bspline_opt::LtScanOptWorkspaceHandle;
use crate::plan_manage::{
    self, ClosedLoopControllerCore, LtScanBoundedSeedInput, LtScanBoundedSeedOutput,
    LtScanControllerOutput, LtScanControllerParams, LtScanControllerState, LtScanDecelerateInput,
    LtScanDecelerateOutput, LtScanReboundContSeedInput, LtScanReboundPolySeedInput,
    LtScanRefSeedInput, LtScanRetimeInput, LtScanRetimeOutput,
};
use crate::poly_traj;

pub struct LtScanControllerHandle {
    controller: ClosedLoopControllerCore,
}

#[inline]
unsafe fn read_vec3(ptr: *const f64) -> [f64; 3] {
    [*ptr, *ptr.add(1), *ptr.add(2)]
}

#[inline]
fn flat_to_vec3s(flat: &[f64], count: usize) -> Vec<[f64; 3]> {
    let mut out = Vec::with_capacity(count);
    for i in 0..count {
        out.push([flat[3 * i], flat[3 * i + 1], flat[3 * i + 2]]);
    }
    out
}

#[inline]
fn write_vec3s(src: &[[f64; 3]], dst: &mut [f64]) {
    for (i, pt) in src.iter().enumerate() {
        dst[3 * i] = pt[0];
        dst[3 * i + 1] = pt[1];
        dst[3 * i + 2] = pt[2];
    }
}

// ============================================================================
// Polynomial Trajectory Solver C ABI (ABI v6)
// ============================================================================

#[no_mangle]
/// # Safety
/// All point/velocity/acceleration pointers must point to 3 `f64`s; `coeffs_out` to 18 `f64`s.
pub unsafe extern "C" fn lt_scan_poly_one_segment(
    start_pt: *const f64,
    start_vel: *const f64,
    start_acc: *const f64,
    end_pt: *const f64,
    end_vel: *const f64,
    end_acc: *const f64,
    duration: f64,
    coeffs_out: *mut f64,
) -> i32 {
    catch_c(-1, || {
        if start_pt.is_null()
            || start_vel.is_null()
            || start_acc.is_null()
            || end_pt.is_null()
            || end_vel.is_null()
            || end_acc.is_null()
            || coeffs_out.is_null()
        {
            return -1;
        }
        let c = poly_traj::compute_quintic_coeffs(
            read_vec3(start_pt),
            read_vec3(start_vel),
            read_vec3(start_acc),
            read_vec3(end_pt),
            read_vec3(end_vel),
            read_vec3(end_acc),
            duration,
        );
        let dst = slice::from_raw_parts_mut(coeffs_out, 18);
        for axis in 0..3 {
            dst[axis * 6..(axis + 1) * 6].copy_from_slice(&c[axis]);
        }
        0
    })
}

#[no_mangle]
/// # Safety
/// `positions_xyz` must point to `position_count * 3` `f64`s; `times` to `seg_count` `f64`s;
/// velocity/acceleration pointers to 3 `f64`s each; `coeffs_out` to `coeffs_cap` `f64`s.
/// Returns `0` on success, `1` on degenerate/invalid durations, `-2` if `coeffs_cap < seg_count * 18`, `-1` on null/invalid args.
pub unsafe extern "C" fn lt_scan_poly_min_snap(
    positions_xyz: *const f64,
    position_count: usize,
    start_vel: *const f64,
    end_vel: *const f64,
    start_acc: *const f64,
    end_acc: *const f64,
    times: *const f64,
    seg_count: usize,
    coeffs_out: *mut f64,
    coeffs_cap: usize,
) -> i32 {
    catch_c(-1, || {
        if positions_xyz.is_null()
            || start_vel.is_null()
            || end_vel.is_null()
            || start_acc.is_null()
            || end_acc.is_null()
            || times.is_null()
            || coeffs_out.is_null()
        {
            return -1;
        }
        if seg_count == 0 || position_count < seg_count.saturating_add(1) {
            return 1;
        }
        let Some(needed) = seg_count.checked_mul(18) else {
            return -1;
        };
        if coeffs_cap < needed {
            return -2;
        }
        let Some(pos_len) = position_count.checked_mul(3) else {
            return -1;
        };
        let raw_pos = slice::from_raw_parts(positions_xyz, pos_len);
        let positions = flat_to_vec3s(raw_pos, position_count);
        let times_slice = slice::from_raw_parts(times, seg_count);
        let dst = slice::from_raw_parts_mut(coeffs_out, needed);
        if poly_traj::min_snap_traj_into(
            &positions,
            read_vec3(start_vel),
            read_vec3(end_vel),
            read_vec3(start_acc),
            read_vec3(end_acc),
            times_slice,
            dst,
        ) {
            0
        } else {
            1
        }
    })
}

// ============================================================================
// Seed Construction C ABI (ABI v6)
// ============================================================================

#[no_mangle]
/// # Safety
/// `points_xyz` must point to `point_count * 3` `f64`s; `start_vel`/`end_vel` to 3 `f64`s;
/// `times_out` to at least `point_count - 1` `f64`s.
pub unsafe extern "C" fn lt_scan_seed_reference_durations(
    points_xyz: *const f64,
    point_count: usize,
    start_vel: *const f64,
    end_vel: *const f64,
    max_vel: f64,
    max_acc: f64,
    times_out: *mut f64,
    times_cap: usize,
) -> i32 {
    catch_c(-1, || {
        if points_xyz.is_null() || start_vel.is_null() || end_vel.is_null() || point_count < 2 {
            return -1;
        }
        let segs = point_count - 1;
        if times_out.is_null() {
            return -1;
        }
        if times_cap < segs {
            return -2;
        }
        let Some(pts_len) = point_count.checked_mul(3) else {
            return -1;
        };
        let pts = flat_to_vec3s(slice::from_raw_parts(points_xyz, pts_len), point_count);
        let dst = slice::from_raw_parts_mut(times_out, segs);
        if plan_manage::reference_durations(
            &pts,
            read_vec3(start_vel),
            read_vec3(end_vel),
            max_vel,
            max_acc,
            dst,
        ) {
            0
        } else {
            -1
        }
    })
}

#[no_mangle]
/// # Safety
/// `input` and `out` must be valid non-null pointers.
/// Returns `1` if bounded velocity seed succeeded, `0` if rejected, `-1` on invalid pointers.
pub unsafe extern "C" fn lt_scan_seed_bounded_velocity(
    input: *const LtScanBoundedSeedInput,
    out: *mut LtScanBoundedSeedOutput,
) -> i32 {
    catch_c(-1, || {
        let (Some(inp), Some(dst)) = (input.as_ref(), out.as_mut()) else {
            return -1;
        };
        match plan_manage::bounded_velocity_seed(inp) {
            Some((res, _)) => {
                *dst = res;
                1
            }
            None => 0,
        }
    })
}

#[no_mangle]
/// # Safety
/// If `point_count > 0`, `points_xyz_inout` must point to `point_count * 3` writable `f64`s.
pub unsafe extern "C" fn lt_scan_seed_apply_linear_z(
    points_xyz_inout: *mut f64,
    point_count: usize,
    start_z: f64,
    target_z: f64,
) -> i32 {
    catch_c(-1, || {
        if point_count == 0 {
            return 0;
        }
        if points_xyz_inout.is_null() {
            return -1;
        }
        let Some(total) = point_count.checked_mul(3) else {
            return -1;
        };
        let raw = slice::from_raw_parts_mut(points_xyz_inout, total);
        let mut pts = flat_to_vec3s(raw, point_count);
        plan_manage::apply_linear_z_reference(&mut pts, start_z, target_z);
        write_vec3s(&pts, raw);
        0
    })
}

#[no_mangle]
/// # Safety
/// `input`, `interval_inout`, `reference_progress_inout`, and `points_out_count` must be valid;
/// `points_out` must hold `points_out_cap * 3` writable `f64`s when `points_out_cap > 0`.
/// Returns `1` if applied, `0` if not applied, `-2` if buffer too small (`*points_out_count` = needed), `-1` on invalid args.
pub unsafe extern "C" fn lt_scan_seed_apply_reference(
    input: *const LtScanRefSeedInput,
    interval_inout: *mut f64,
    reference_progress_inout: *mut f64,
    points_out: *mut f64,
    points_out_cap: usize,
    points_out_count: *mut usize,
) -> i32 {
    catch_c(-1, || {
        let (Some(inp), Some(interval), Some(ref_prog), Some(out_count)) = (
            input.as_ref(),
            interval_inout.as_mut(),
            reference_progress_inout.as_mut(),
            points_out_count.as_mut(),
        ) else {
            return -1;
        };
        if inp.seed_point_count > 0 && inp.seed_points_xyz.is_null() {
            return -1;
        }
        if inp.planar_ref_count > 0 && inp.planar_ref_xyz.is_null() {
            return -1;
        }
        if inp.guide_sample_count > 0 && inp.guide_samples_xyz.is_null() {
            return -1;
        }
        let Some(seed_len) = inp.seed_point_count.checked_mul(3) else {
            return -1;
        };
        let seed_pts = if inp.seed_point_count == 0 {
            Vec::new()
        } else {
            flat_to_vec3s(
                slice::from_raw_parts(inp.seed_points_xyz, seed_len),
                inp.seed_point_count,
            )
        };
        let planar_pts = if inp.has_planar_ref != 0 && inp.planar_ref_count > 0 {
            let Some(pl_len) = inp.planar_ref_count.checked_mul(3) else {
                return -1;
            };
            Some(flat_to_vec3s(
                slice::from_raw_parts(inp.planar_ref_xyz, pl_len),
                inp.planar_ref_count,
            ))
        } else {
            None
        };
        let guide_pts = if inp.guide_sample_count > 0 {
            let Some(gl_len) = inp.guide_sample_count.checked_mul(3) else {
                return -1;
            };
            flat_to_vec3s(
                slice::from_raw_parts(inp.guide_samples_xyz, gl_len),
                inp.guide_sample_count,
            )
        } else {
            Vec::new()
        };
        let grid_view = inp.grid_handle.as_ref().map(|gh| gh.view());

        let outcome = plan_manage::apply_reference_seed(
            &seed_pts,
            *interval,
            planar_pts.as_deref(),
            inp.has_planar_ref != 0,
            &guide_pts,
            inp.start,
            inp.start_vel,
            inp.target,
            inp.spacing,
            grid_view.as_ref(),
            inp.random_retry != 0,
            *ref_prog,
        );
        if !outcome.applied {
            *ref_prog = outcome.reference_progress;
            *out_count = 0;
            return 0;
        }
        let needed = outcome.points.len();
        *out_count = needed;
        if points_out_cap < needed || points_out.is_null() {
            return -2;
        }
        let Some(out_floats) = needed.checked_mul(3) else {
            return -1;
        };
        write_vec3s(&outcome.points, slice::from_raw_parts_mut(points_out, out_floats));
        *interval = outcome.interval;
        *ref_prog = outcome.reference_progress;
        1
    })
}

// ============================================================================
// Retiming & Reparameterization C ABI (ABI v6)
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_scan_retime_stage_str(code: i32) -> *const c_char {
    plan_manage::retime_stage_cstr(code).as_ptr() as *const c_char
}

#[no_mangle]
pub extern "C" fn lt_scan_retime_reason_str(code: i32) -> *const c_char {
    plan_manage::retime_reason_cstr(code).as_ptr() as *const c_char
}

#[no_mangle]
/// # Safety
/// `view`, `derivs_xyz` (12 `f64`s), `out_cols`, and `out_dt` must be valid pointers.
/// `controls_out` must hold `controls_col_cap * 3` writable `f64`s.
pub unsafe extern "C" fn lt_scan_plan_reparam_bspline_3d(
    view: *const LtScanBsplineView,
    derivs_xyz: *const f64,
    ratio: f64,
    controls_out: *mut f64,
    controls_col_cap: usize,
    out_cols: *mut usize,
    out_dt: *mut f64,
) -> i32 {
    catch_c(-1, || {
        let (Some((v, controls, knots)), Some(cols_dst), Some(dt_dst)) =
            (unpack_bspline(view), out_cols.as_mut(), out_dt.as_mut())
        else {
            return -1;
        };
        if derivs_xyz.is_null() || v.rows != 3 || v.degree < 0 {
            return -1;
        }
        let d = slice::from_raw_parts(derivs_xyz, 12);
        let derivs = [
            [d[0], d[1], d[2]],
            [d[3], d[4], d[5]],
            [d[6], d[7], d[8]],
            [d[9], d[10], d[11]],
        ];
        let Some((ctrl, ncols, dt)) = plan_manage::reparam_bspline_3d(
            controls,
            v.cols as usize,
            v.degree as usize,
            knots,
            &derivs,
            ratio,
        ) else {
            return -1;
        };
        *cols_dst = ncols;
        *dt_dst = dt;
        if controls_col_cap < ncols || controls_out.is_null() {
            return -2;
        }
        let Some(total) = ncols.checked_mul(3) else {
            return -1;
        };
        slice::from_raw_parts_mut(controls_out, total).copy_from_slice(&ctrl[..total]);
        0
    })
}

#[no_mangle]
/// # Safety
/// `input`, `controls_in` (`3 * cols_in`), `knots_in` (`knots_len`), `out` must be valid;
/// `controls_out` must hold `controls_col_cap * 3` `f64`s (`ws` may be null).
/// Returns `0` on completion (see `out->success`), `-2` if `controls_col_cap < out->out_cols`, `-1` on invalid args.
pub unsafe extern "C" fn lt_scan_plan_retime(
    ws: *mut LtScanOptWorkspaceHandle,
    input: *const LtScanRetimeInput,
    controls_in: *const f64,
    cols_in: usize,
    knots_in: *const f64,
    knots_len: usize,
    interval_in: f64,
    controls_out: *mut f64,
    controls_col_cap: usize,
    out: *mut LtScanRetimeOutput,
) -> i32 {
    catch_c(-1, || {
        let (Some(inp), Some(dst)) = (input.as_ref(), out.as_mut()) else {
            return -1;
        };
        if controls_in.is_null() || knots_in.is_null() || cols_in < 4 {
            return -1;
        }
        let Some(in_len) = cols_in.checked_mul(3) else {
            return -1;
        };
        let ctrl_slice = slice::from_raw_parts(controls_in, in_len);
        let knot_slice = slice::from_raw_parts(knots_in, knots_len);
        let grid_view = inp.grid_handle.as_ref().map(|gh| gh.view());

        let mut local_ws = OptWorkspace::new();
        let workspace = match ws.as_mut() {
            Some(h) => &mut h.ws,
            None => &mut local_ws,
        };

        let (result_ctrl, result_meta) = plan_manage::retime_trajectory(
            inp,
            ctrl_slice,
            cols_in,
            knot_slice,
            interval_in,
            grid_view.as_ref(),
            workspace,
        );
        *dst = result_meta;
        if controls_col_cap < result_meta.out_cols || controls_out.is_null() {
            return -2;
        }
        let Some(out_len) = result_meta.out_cols.checked_mul(3) else {
            return -1;
        };
        slice::from_raw_parts_mut(controls_out, out_len).copy_from_slice(&result_ctrl[..out_len]);
        0
    })
}

// ============================================================================
// Closed-Loop Reference Tracking Controller C ABI (ABI v6)
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_scan_controller_create() -> *mut LtScanControllerHandle {
    catch_c(std::ptr::null_mut(), || {
        Box::into_raw(Box::new(LtScanControllerHandle {
            controller: ClosedLoopControllerCore::default(),
        }))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or previously returned by `lt_scan_controller_create`/`clone`.
pub unsafe extern "C" fn lt_scan_controller_clone(
    handle: *const LtScanControllerHandle,
) -> *mut LtScanControllerHandle {
    catch_c(std::ptr::null_mut(), || {
        let Some(src) = handle.as_ref() else {
            return std::ptr::null_mut();
        };
        Box::into_raw(Box::new(LtScanControllerHandle {
            controller: src.controller.clone(),
        }))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or previously returned by `lt_scan_controller_create`/`clone`.
pub unsafe extern "C" fn lt_scan_controller_destroy(handle: *mut LtScanControllerHandle) {
    catch_c((), || {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` must be null or valid.
pub unsafe extern "C" fn lt_scan_controller_reset(handle: *mut LtScanControllerHandle) {
    catch_c((), || {
        if let Some(h) = handle.as_mut() {
            h.controller.reset();
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` must be null or valid.
pub unsafe extern "C" fn lt_scan_controller_has_trajectory(
    handle: *const LtScanControllerHandle,
) -> i32 {
    catch_c(0, || {
        handle
            .as_ref()
            .map_or(0, |h| i32::from(h.controller.has_trajectory()))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or valid.
pub unsafe extern "C" fn lt_scan_controller_trajectory_id(
    handle: *const LtScanControllerHandle,
) -> i64 {
    catch_c(0, || {
        handle.as_ref().map_or(0, |h| h.controller.trajectory_id())
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be valid; `controls_xyz` must point to `3 * cols` `f64`s and `knots` to `knots_len` `f64`s.
pub unsafe extern "C" fn lt_scan_controller_set_trajectory(
    handle: *mut LtScanControllerHandle,
    controls_xyz: *const f64,
    cols: usize,
    knots: *const f64,
    knots_len: usize,
    order: i32,
    trajectory_id: i64,
    start_time_s: f64,
    now_s: f64,
) -> i32 {
    catch_c(-1, || {
        let Some(h) = handle.as_mut() else {
            return -1;
        };
        if (cols > 0 && controls_xyz.is_null()) || (knots_len > 0 && knots.is_null()) {
            h.controller.reset();
            return -1;
        }
        let Some(ctrl_len) = cols.checked_mul(3) else {
            h.controller.reset();
            return -1;
        };
        let ctrl = if cols == 0 {
            &[]
        } else {
            slice::from_raw_parts(controls_xyz, ctrl_len)
        };
        let k = if knots_len == 0 {
            &[]
        } else {
            slice::from_raw_parts(knots, knots_len)
        };
        if h.controller
            .set_trajectory(ctrl, cols, k, order, trajectory_id, start_time_s, now_s)
        {
            0
        } else {
            -1
        }
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `state`, `params`, and `out` must be valid non-null pointers.
pub unsafe extern "C" fn lt_scan_controller_step(
    handle: *mut LtScanControllerHandle,
    state: *const LtScanControllerState,
    params: *const LtScanControllerParams,
    out: *mut LtScanControllerOutput,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(st), Some(pm), Some(dst)) =
            (handle.as_mut(), state.as_ref(), params.as_ref(), out.as_mut())
        else {
            return -1;
        };
        *dst = h.controller.step(st, pm);
        0
    })
}

// ============================================================================
// PlannerManager Rebound / Decelerate / Waypoint Helpers C ABI (ABI v6)
// ============================================================================

#[no_mangle]
/// # Safety
/// `out_xyz` must point to 3 writable `i32`s.
pub unsafe extern "C" fn lt_scan_plan_search_pool_size(
    resolution: f64,
    out_xyz: *mut i32,
) -> i32 {
    catch_c(-1, || {
        if out_xyz.is_null() {
            return -1;
        }
        let sz = plan_manage::search_pool_size(resolution);
        *out_xyz = sz[0];
        *out_xyz.add(1) = sz[1];
        *out_xyz.add(2) = sz[2];
        0
    })
}

#[no_mangle]
/// # Safety
/// `input`, `points_count_out`, `derivs_out` (12 `f64`s), and `ts_out` must be valid;
/// `points_out` must hold `points_cap * 3` `f64`s.
pub unsafe extern "C" fn lt_scan_plan_rebound_poly_seed(
    input: *const LtScanReboundPolySeedInput,
    points_out: *mut f64,
    points_cap: usize,
    points_count_out: *mut usize,
    derivs_out: *mut f64,
    ts_out: *mut f64,
) -> i32 {
    catch_c(-1, || {
        let (Some(inp), Some(cnt_dst), Some(ts_dst)) =
            (input.as_ref(), points_count_out.as_mut(), ts_out.as_mut())
        else {
            return -1;
        };
        if derivs_out.is_null() {
            return -1;
        }
        let (pts, derivs, ts) = plan_manage::rebound_poly_seed(inp);
        *cnt_dst = pts.len();
        *ts_dst = ts;
        let d_dst = slice::from_raw_parts_mut(derivs_out, 12);
        for (i, d) in derivs.iter().enumerate() {
            d_dst[3 * i] = d[0];
            d_dst[3 * i + 1] = d[1];
            d_dst[3 * i + 2] = d[2];
        }
        if points_cap < pts.len() || (points_out.is_null() && !pts.is_empty()) {
            return -2;
        }
        if !pts.is_empty() {
            let Some(floats) = pts.len().checked_mul(3) else {
                return -1;
            };
            write_vec3s(&pts, slice::from_raw_parts_mut(points_out, floats));
        }
        0
    })
}

#[no_mangle]
/// # Safety
/// `input`, `points_count_out`, `derivs_out` (12 `f64`s), `force_poly_out` must be valid;
/// `points_out` must hold `points_cap * 3` `f64`s.
/// Returns `0` on success, `1` if `continuation_empty`, `-2` if buffer too small, `-1` on invalid args.
pub unsafe extern "C" fn lt_scan_plan_rebound_cont_seed(
    input: *const LtScanReboundContSeedInput,
    points_out: *mut f64,
    points_cap: usize,
    points_count_out: *mut usize,
    derivs_out: *mut f64,
    force_poly_out: *mut u8,
) -> i32 {
    catch_c(-1, || {
        let (Some(inp), Some(cnt_dst), Some(force_dst)) = (
            input.as_ref(),
            points_count_out.as_mut(),
            force_poly_out.as_mut(),
        ) else {
            return -1;
        };
        if derivs_out.is_null() {
            return -1;
        }
        let (
            Some((pv, p_ctrl, p_knots)),
            Some((vv, v_ctrl, v_knots)),
            Some((av, a_ctrl, a_knots)),
        ) = (
            unpack_bspline(&inp.pos_view),
            unpack_bspline(&inp.vel_view),
            unpack_bspline(&inp.acc_view),
        )
        else {
            return -1;
        };
        if pv.rows != 3 || vv.rows != 3 || av.rows != 3 {
            return -1;
        }
        let outcome = plan_manage::rebound_cont_seed(
            p_ctrl,
            pv.cols as usize,
            pv.degree as usize,
            pv.last_knot as usize,
            p_knots,
            pv.uniform_knots != 0,
            pv.uniform_step,
            v_ctrl,
            vv.cols as usize,
            vv.degree as usize,
            vv.last_knot as usize,
            v_knots,
            vv.uniform_knots != 0,
            vv.uniform_step,
            a_ctrl,
            av.cols as usize,
            av.degree as usize,
            av.last_knot as usize,
            a_knots,
            av.uniform_knots != 0,
            av.uniform_step,
            inp.t_cur,
            inp.duration,
            inp.ts,
            inp.target_pt,
            inp.target_vel,
            inp.max_vel,
            inp.ctrl_pt_dist,
            inp.planning_horizon,
        );
        if outcome.continuation_empty {
            *cnt_dst = 0;
            *force_dst = 0;
            return 1;
        }
        *cnt_dst = outcome.points.len();
        *force_dst = u8::from(outcome.force_polynomial);
        let d_dst = slice::from_raw_parts_mut(derivs_out, 12);
        for (i, d) in outcome.derivs.iter().enumerate() {
            d_dst[3 * i] = d[0];
            d_dst[3 * i + 1] = d[1];
            d_dst[3 * i + 2] = d[2];
        }
        if points_cap < outcome.points.len() || (points_out.is_null() && !outcome.points.is_empty())
        {
            return -2;
        }
        if !outcome.points.is_empty() {
            let Some(floats) = outcome.points.len().checked_mul(3) else {
                return -1;
            };
            write_vec3s(&outcome.points, slice::from_raw_parts_mut(points_out, floats));
        }
        0
    })
}

#[no_mangle]
/// # Safety
/// `pos_view`, `start_pt` (3 `f64`s), `target_pt` (3 `f64`s), and `ref_waypoints_xyz`
/// (`3 * ref_waypoint_count` `f64`s) must be valid.
/// Returns `1` if retreat detected, `0` if OK, `-1` on invalid args.
pub unsafe extern "C" fn lt_scan_plan_check_deadend_retreat(
    pos_view: *const LtScanBsplineView,
    start_pt: *const f64,
    target_pt: *const f64,
    ref_waypoints_xyz: *const f64,
    ref_waypoint_count: usize,
) -> i32 {
    catch_c(-1, || {
        let Some((v, controls, knots)) = unpack_bspline(pos_view) else {
            return -1;
        };
        if v.rows != 3 || start_pt.is_null() || target_pt.is_null() {
            return -1;
        }
        if ref_waypoint_count < 2 {
            return 0;
        }
        if ref_waypoints_xyz.is_null() {
            return -1;
        }
        let Some(ref_len) = ref_waypoint_count.checked_mul(3) else {
            return -1;
        };
        let refs = flat_to_vec3s(
            slice::from_raw_parts(ref_waypoints_xyz, ref_len),
            ref_waypoint_count,
        );
        i32::from(plan_manage::check_deadend_retreat(
            controls,
            v.cols as usize,
            v.degree as usize,
            v.last_knot as usize,
            knots,
            v.uniform_knots != 0,
            v.uniform_step,
            read_vec3(start_pt),
            read_vec3(target_pt),
            &refs,
        ))
    })
}

#[no_mangle]
/// # Safety
/// `pos_view` and `start_pt` (3 `f64`s) must be valid.
/// Returns `1` if motion intent reverses, `0` if OK, `-1` on invalid args.
pub unsafe extern "C" fn lt_scan_plan_check_motion_intent_reverses(
    pos_view: *const LtScanBsplineView,
    start_pt: *const f64,
    heading: f64,
    tolerance: f64,
) -> i32 {
    catch_c(-1, || {
        let Some((v, controls, knots)) = unpack_bspline(pos_view) else {
            return -1;
        };
        if v.rows != 3 || start_pt.is_null() {
            return -1;
        }
        i32::from(plan_manage::check_motion_intent_reverses(
            controls,
            v.cols as usize,
            v.degree as usize,
            v.last_knot as usize,
            knots,
            v.uniform_knots != 0,
            v.uniform_step,
            read_vec3(start_pt),
            heading,
            tolerance,
        ))
    })
}

#[no_mangle]
/// # Safety
/// `input`, `input.grid_handle`, and `out` must be valid; `controls_out` must hold `controls_col_cap * 3` `f64`s.
/// Returns `1` if valid & collision-free, `0` if rejected, `-2` if buffer too small (`out->cols` = needed), `-1` on invalid args.
pub unsafe extern "C" fn lt_scan_plan_decelerate(
    input: *const LtScanDecelerateInput,
    controls_out: *mut f64,
    controls_col_cap: usize,
    out: *mut LtScanDecelerateOutput,
) -> i32 {
    catch_c(-1, || {
        let (Some(inp), Some(dst)) = (input.as_ref(), out.as_mut()) else {
            return -1;
        };
        let Some(gh) = inp.grid_handle.as_ref() else {
            return 0;
        };
        let grid_view = gh.view();
        let Some((ctrl, meta)) = plan_manage::build_decelerate_bspline(inp, &grid_view) else {
            return 0;
        };
        *dst = meta;
        if controls_col_cap < meta.cols || controls_out.is_null() {
            return -2;
        }
        let Some(total) = meta.cols.checked_mul(3) else {
            return -1;
        };
        slice::from_raw_parts_mut(controls_out, total).copy_from_slice(&ctrl[..total]);
        1
    })
}

#[no_mangle]
/// # Safety
/// `points_xyz` (`3 * point_count`), `out_count` must be valid; `out_xyz` must hold `out_cap * 3` `f64`s.
/// Returns `0` on success, `-2` if `out_cap < needed` (`*out_count` = needed), `-1` on invalid args.
pub unsafe extern "C" fn lt_scan_plan_subdivide_waypoints(
    points_xyz: *const f64,
    point_count: usize,
    dist_thresh: f64,
    out_xyz: *mut f64,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    catch_c(-1, || {
        let Some(cnt_dst) = out_count.as_mut() else {
            return -1;
        };
        if point_count == 0 {
            *cnt_dst = 0;
            return 0;
        }
        if points_xyz.is_null() {
            return -1;
        }
        let Some(in_len) = point_count.checked_mul(3) else {
            return -1;
        };
        let pts = flat_to_vec3s(slice::from_raw_parts(points_xyz, in_len), point_count);
        let sub = plan_manage::subdivide_waypoints(&pts, dist_thresh);
        *cnt_dst = sub.len();
        if out_cap < sub.len() || out_xyz.is_null() {
            return -2;
        }
        let Some(out_len) = sub.len().checked_mul(3) else {
            return -1;
        };
        write_vec3s(&sub, slice::from_raw_parts_mut(out_xyz, out_len));
        0
    })
}
