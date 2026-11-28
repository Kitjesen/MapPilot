use std::ffi::c_char;
use std::slice;

use crate::catch_c;
use crate::control::{
    self, LtNavCmdSafetyConfig, LtNavCmdSafetyDecision, LtNavFinalEvalInput,
    LtNavFinalSafetyParams, LtNavFollowerDiagnostics, LtNavFollowerOutput, LtNavFollowerParams,
    LtNavFollowerState, LtNavSmootherConfig, LtNavSmootherOutput, LtNavSmootherState, LtNavTwist,
    SplineFollower,
};
use crate::ffi::scan_grid::LtScanGridHandle;

pub struct LtNavSmootherHandle {
    state: LtNavSmootherState,
}

pub struct LtNavFollowerHandle {
    follower: SplineFollower,
}

#[no_mangle]
pub extern "C" fn lt_nav_smoother_error_str(code: i32) -> *const c_char {
    control::smoother_error_cstr(code).as_ptr() as *const c_char
}

#[no_mangle]
pub extern "C" fn lt_nav_smoother_reason_str(code: i32) -> *const c_char {
    control::smoother_reason_cstr(code).as_ptr() as *const c_char
}

#[no_mangle]
/// # Safety
/// `config` may be null (uses default config) or a valid pointer to `LtNavSmootherConfig`.
pub unsafe extern "C" fn lt_nav_smoother_create(
    config: *const LtNavSmootherConfig,
) -> *mut LtNavSmootherHandle {
    catch_c(std::ptr::null_mut(), || {
        let mut state = LtNavSmootherState::default();
        let cfg = config.as_ref().copied().unwrap_or_default();
        if state.configure(&cfg) != control::LT_SMOOTHER_ERR_OK {
            return std::ptr::null_mut();
        }
        Box::into_raw(Box::new(LtNavSmootherHandle { state }))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or previously returned by `lt_nav_smoother_create`.
pub unsafe extern "C" fn lt_nav_smoother_destroy(handle: *mut LtNavSmootherHandle) {
    catch_c((), || {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` and `config` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_smoother_configure(
    handle: *mut LtNavSmootherHandle,
    config: *const LtNavSmootherConfig,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(c)) = (handle.as_mut(), config.as_ref()) else {
            return -1;
        };
        h.state.configure(c)
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_nav_smoother_reset(handle: *mut LtNavSmootherHandle) {
    catch_c((), || {
        if let Some(h) = handle.as_mut() {
            h.state.reset();
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` and `target` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_smoother_set_target(
    handle: *mut LtNavSmootherHandle,
    target: *const LtNavTwist,
    timestamp_s: f64,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(t)) = (handle.as_mut(), target.as_ref()) else {
            return -1;
        };
        h.state.set_target(*t, timestamp_s)
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `velocity` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_smoother_set_feedback(
    handle: *mut LtNavSmootherHandle,
    velocity: *const LtNavTwist,
    timestamp_s: f64,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(v)) = (handle.as_mut(), velocity.as_ref()) else {
            return -1;
        };
        h.state.set_feedback(*v, timestamp_s)
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `applied` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_smoother_commit_applied(
    handle: *mut LtNavSmootherHandle,
    applied: *const LtNavTwist,
    timestamp_s: f64,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(a)) = (handle.as_mut(), applied.as_ref()) else {
            return -1;
        };
        h.state.commit_applied(*a, timestamp_s)
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `out` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_smoother_step(
    handle: *mut LtNavSmootherHandle,
    now_s: f64,
    out: *mut LtNavSmootherOutput,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(dst)) = (handle.as_mut(), out.as_mut()) else {
            return -1;
        };
        *dst = h.state.step(now_s);
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `out` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_smoother_stop(
    handle: *mut LtNavSmootherHandle,
    now_s: f64,
    out: *mut LtNavSmootherOutput,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(dst)) = (handle.as_mut(), out.as_mut()) else {
            return -1;
        };
        *dst = h.state.stop(now_s);
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `out_twist` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_smoother_last_output(
    handle: *const LtNavSmootherHandle,
    out_twist: *mut LtNavTwist,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(dst)) = (handle.as_ref(), out_twist.as_mut()) else {
            return -1;
        };
        *dst = h.state.last_output;
        0
    })
}

#[no_mangle]
/// # Safety
/// `state` and `config` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_smoother_state_configure(
    state: *mut LtNavSmootherState,
    config: *const LtNavSmootherConfig,
) -> i32 {
    catch_c(-1, || {
        let (Some(s), Some(c)) = (state.as_mut(), config.as_ref()) else {
            return -1;
        };
        s.configure(c)
    })
}

#[no_mangle]
/// # Safety
/// `state` must be null or a valid pointer.
pub unsafe extern "C" fn lt_nav_smoother_state_reset(state: *mut LtNavSmootherState) {
    catch_c((), || {
        if let Some(s) = state.as_mut() {
            s.reset();
        }
    });
}

#[no_mangle]
/// # Safety
/// `state` and `target` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_smoother_state_set_target(
    state: *mut LtNavSmootherState,
    target: *const LtNavTwist,
    timestamp_s: f64,
) -> i32 {
    catch_c(-1, || {
        let (Some(s), Some(t)) = (state.as_mut(), target.as_ref()) else {
            return -1;
        };
        s.set_target(*t, timestamp_s)
    })
}

#[no_mangle]
/// # Safety
/// `state` and `velocity` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_smoother_state_set_feedback(
    state: *mut LtNavSmootherState,
    velocity: *const LtNavTwist,
    timestamp_s: f64,
) -> i32 {
    catch_c(-1, || {
        let (Some(s), Some(v)) = (state.as_mut(), velocity.as_ref()) else {
            return -1;
        };
        s.set_feedback(*v, timestamp_s)
    })
}

#[no_mangle]
/// # Safety
/// `state` and `applied` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_smoother_state_commit_applied(
    state: *mut LtNavSmootherState,
    applied: *const LtNavTwist,
    timestamp_s: f64,
) -> i32 {
    catch_c(-1, || {
        let (Some(s), Some(a)) = (state.as_mut(), applied.as_ref()) else {
            return -1;
        };
        s.commit_applied(*a, timestamp_s)
    })
}

#[no_mangle]
/// # Safety
/// `state` and `out` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_smoother_state_step(
    state: *mut LtNavSmootherState,
    now_s: f64,
    out: *mut LtNavSmootherOutput,
) -> i32 {
    catch_c(-1, || {
        let (Some(s), Some(dst)) = (state.as_mut(), out.as_mut()) else {
            return -1;
        };
        *dst = s.step(now_s);
        0
    })
}

#[no_mangle]
/// # Safety
/// `state` and `out` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_smoother_state_stop(
    state: *mut LtNavSmootherState,
    now_s: f64,
    out: *mut LtNavSmootherOutput,
) -> i32 {
    catch_c(-1, || {
        let (Some(s), Some(dst)) = (state.as_mut(), out.as_mut()) else {
            return -1;
        };
        *dst = s.stop(now_s);
        0
    })
}

#[no_mangle]
pub extern "C" fn lt_nav_follower_create() -> *mut LtNavFollowerHandle {
    catch_c(std::ptr::null_mut(), || {
        Box::into_raw(Box::new(LtNavFollowerHandle {
            follower: SplineFollower::default(),
        }))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or previously returned by `lt_nav_follower_create`.
pub unsafe extern "C" fn lt_nav_follower_destroy(handle: *mut LtNavFollowerHandle) {
    catch_c((), || {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_nav_follower_reset(handle: *mut LtNavFollowerHandle) {
    catch_c((), || {
        if let Some(h) = handle.as_mut() {
            h.follower.reset();
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_nav_follower_stop_linear(handle: *mut LtNavFollowerHandle) {
    catch_c((), || {
        if let Some(h) = handle.as_mut() {
            h.follower.stop_linear();
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_nav_follower_has_trajectory(
    handle: *const LtNavFollowerHandle,
) -> i32 {
    catch_c(0, || {
        handle
            .as_ref()
            .map_or(0, |h| i32::from(h.follower.has_trajectory()))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_nav_follower_trajectory_id(
    handle: *const LtNavFollowerHandle,
) -> i64 {
    catch_c(0, || {
        handle.as_ref().map_or(0, |h| h.follower.trajectory_id())
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be valid; `controls_xyz` must point to `3 * cols` `f64`s and `knots` to `knots_len` `f64`s.
pub unsafe extern "C" fn lt_nav_follower_set_trajectory(
    handle: *mut LtNavFollowerHandle,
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
            return -1;
        }
        let Some(ctrl_len) = cols.checked_mul(3) else {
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
        if h.follower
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
pub unsafe extern "C" fn lt_nav_follower_step(
    handle: *mut LtNavFollowerHandle,
    state: *const LtNavFollowerState,
    params: *const LtNavFollowerParams,
    out: *mut LtNavFollowerOutput,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(st), Some(pm), Some(dst)) =
            (handle.as_mut(), state.as_ref(), params.as_ref(), out.as_mut())
        else {
            return -1;
        };
        *dst = h.follower.step(st, pm);
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `out_diag` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_follower_diagnostics(
    handle: *const LtNavFollowerHandle,
    out_diag: *mut LtNavFollowerDiagnostics,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(dst)) = (handle.as_ref(), out_diag.as_mut()) else {
            return -1;
        };
        *dst = h.follower.diagnostics();
        0
    })
}

#[no_mangle]
pub extern "C" fn lt_nav_cmd_safety_reason_str(code: i32) -> *const c_char {
    control::cmd_safety_reason_cstr(code).as_ptr() as *const c_char
}

#[no_mangle]
/// # Safety
/// `cfg`, `raw_request`, and `out_decision` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_cmd_safety_evaluate(
    cfg: *const LtNavCmdSafetyConfig,
    raw_request: *const LtNavTwist,
    out_decision: *mut LtNavCmdSafetyDecision,
) -> i32 {
    catch_c(-1, || {
        let (Some(c), Some(req), Some(dst)) =
            (cfg.as_ref(), raw_request.as_ref(), out_decision.as_mut())
        else {
            return -1;
        };
        *dst = control::evaluate_command_safety(c, *req);
        0
    })
}

#[no_mangle]
/// # Safety
/// All pointers must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_cmd_safety_prepare_final(
    params: *const LtNavFinalSafetyParams,
    base_safety: *const LtNavCmdSafetyConfig,
    command: *const LtNavTwist,
    out_decision: *mut LtNavCmdSafetyDecision,
    out_needs_braking: *mut u8,
    out_reaction_s: *mut f64,
    out_linear_decel: *mut f64,
) -> i32 {
    catch_c(-1, || {
        let (Some(p), Some(bs), Some(cmd), Some(dec), Some(nb), Some(re), Some(ld)) = (
            params.as_ref(),
            base_safety.as_ref(),
            command.as_ref(),
            out_decision.as_mut(),
            out_needs_braking.as_mut(),
            out_reaction_s.as_mut(),
            out_linear_decel.as_mut(),
        ) else {
            return -1;
        };
        let (d, needs_braking, reaction_s, linear_decel) =
            control::prepare_final_safety(p, bs, *cmd);
        *dec = d;
        *nb = u8::from(needs_braking);
        *re = reaction_s;
        *ld = linear_decel;
        0
    })
}

#[no_mangle]
/// # Safety
/// `decision_inout` must be a valid non-null pointer.
pub unsafe extern "C" fn lt_nav_cmd_safety_apply_braking(
    decision_inout: *mut LtNavCmdSafetyDecision,
    measured_blocked: u8,
    braking_scale: f64,
) -> i32 {
    catch_c(-1, || {
        let Some(dec) = decision_inout.as_mut() else {
            return -1;
        };
        control::apply_braking_scale(dec, measured_blocked != 0, braking_scale);
        0
    })
}

#[no_mangle]
/// # Safety
/// `candidate_raw`, `out_wz`, and `out_yaw_limited` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_cmd_safety_clamp_direct_yaw(
    shaped_wz: f64,
    candidate_raw: *const LtNavTwist,
    direct_yaw_accel_rad_s2: f64,
    applied_yaw_rate: f64,
    has_applied_stamp: u8,
    applied_yaw_stamp_s: f64,
    now_s: f64,
    nominal_dt_s: f64,
    out_wz: *mut f64,
    out_yaw_limited: *mut u8,
) -> i32 {
    catch_c(-1, || {
        let (Some(raw), Some(wz_dst), Some(lim_dst)) =
            (candidate_raw.as_ref(), out_wz.as_mut(), out_yaw_limited.as_mut())
        else {
            return -1;
        };
        let (wz, limited) = control::clamp_direct_yaw(
            shaped_wz,
            *raw,
            direct_yaw_accel_rad_s2,
            applied_yaw_rate,
            has_applied_stamp != 0,
            applied_yaw_stamp_s,
            now_s,
            nominal_dt_s,
        );
        *wz_dst = wz;
        *lim_dst = u8::from(limited);
        0
    })
}

#[no_mangle]
/// # Safety
/// `input` and `out_decision` must be valid non-null pointers. `grid_handle` may be null when
/// braking is skipped (or triggers fail-closed `brake_blocked` when braking is required).
pub unsafe extern "C" fn lt_nav_cmd_safety_evaluate_final_with_grid(
    input: *const LtNavFinalEvalInput,
    grid_handle: *const LtScanGridHandle,
    out_decision: *mut LtNavCmdSafetyDecision,
) -> i32 {
    catch_c(-1, || {
        let (Some(inp), Some(dst)) = (input.as_ref(), out_decision.as_mut()) else {
            return -1;
        };
        let view = grid_handle.as_ref().map(|g| g.view());
        *dst = control::evaluate_final_safety_with_grid(inp, view.as_ref());
        0
    })
}
