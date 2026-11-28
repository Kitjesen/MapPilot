use std::ffi::c_char;
use std::slice;

use crate::catch_c;
use crate::ffi::scan_grid::LtScanGridHandle;
use crate::recovery::{
    self, BlockageGate, LtNavBlockageGateInput, LtNavBlockageGateOutput, LtNavRecoveryConfig,
    LtNavRecoveryStep, RotateRecovery,
};

pub struct LtNavRecoveryHandle {
    inner: RotateRecovery,
}

pub struct LtNavBlockageGateHandle {
    inner: BlockageGate,
}

#[no_mangle]
pub extern "C" fn lt_nav_recovery_reason_str(code: i32) -> *const c_char {
    recovery::recovery_reason_cstr(code).as_ptr() as *const c_char
}

#[no_mangle]
/// # Safety
/// `config` may be null (uses default config) or a valid pointer to `LtNavRecoveryConfig`.
pub unsafe extern "C" fn lt_nav_recovery_create(
    config: *const LtNavRecoveryConfig,
) -> *mut LtNavRecoveryHandle {
    catch_c(std::ptr::null_mut(), || {
        let cfg = config.as_ref().copied().unwrap_or_default();
        Box::into_raw(Box::new(LtNavRecoveryHandle {
            inner: RotateRecovery::new(cfg),
        }))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or previously returned by `lt_nav_recovery_create`/`lt_nav_recovery_clone`.
pub unsafe extern "C" fn lt_nav_recovery_clone(
    handle: *const LtNavRecoveryHandle,
) -> *mut LtNavRecoveryHandle {
    catch_c(std::ptr::null_mut(), || {
        let Some(src) = handle.as_ref() else {
            return std::ptr::null_mut();
        };
        Box::into_raw(Box::new(LtNavRecoveryHandle {
            inner: src.inner.clone(),
        }))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or previously returned by `lt_nav_recovery_create`.
pub unsafe extern "C" fn lt_nav_recovery_destroy(handle: *mut LtNavRecoveryHandle) {
    catch_c((), || {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_nav_recovery_reset(handle: *mut LtNavRecoveryHandle) {
    catch_c((), || {
        if let Some(h) = handle.as_mut() {
            h.inner.reset();
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_nav_recovery_reset_history(handle: *mut LtNavRecoveryHandle) {
    catch_c((), || {
        if let Some(h) = handle.as_mut() {
            h.inner.reset_history();
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_nav_recovery_active(handle: *const LtNavRecoveryHandle) -> u8 {
    catch_c(0, || {
        handle.as_ref().map_or(0, |h| u8::from(h.inner.active()))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_nav_recovery_phase(handle: *const LtNavRecoveryHandle) -> i32 {
    catch_c(0, || handle.as_ref().map_or(0, |h| h.inner.phase()))
}

#[no_mangle]
/// # Safety
/// `handle`, `pose_pos` (3 `f64`s), and `out_step` must be valid non-null pointers.
/// `grid_handle` may be null (treated as invalid grid).
pub unsafe extern "C" fn lt_nav_recovery_step(
    handle: *mut LtNavRecoveryHandle,
    grid_handle: *const LtScanGridHandle,
    pose_pos: *const f64,
    pose_yaw: f64,
    max_yaw_rate: f64,
    now_s: f64,
    max_linear_speed: f64,
    out_step: *mut LtNavRecoveryStep,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(dst)) = (handle.as_mut(), out_step.as_mut()) else {
            return -1;
        };
        if pose_pos.is_null() {
            return -1;
        }
        let pos = [*pose_pos, *pose_pos.add(1), *pose_pos.add(2)];
        let view = grid_handle.as_ref().map(|g| g.view());
        *dst = h.inner.step(
            view.as_ref(),
            pos,
            pose_yaw,
            max_yaw_rate,
            now_s,
            max_linear_speed,
        );
        0
    })
}

#[no_mangle]
pub extern "C" fn lt_nav_blockage_gate_create() -> *mut LtNavBlockageGateHandle {
    catch_c(std::ptr::null_mut(), || {
        Box::into_raw(Box::new(LtNavBlockageGateHandle {
            inner: BlockageGate::default(),
        }))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or previously returned by `lt_nav_blockage_gate_create`/`lt_nav_blockage_gate_clone`.
pub unsafe extern "C" fn lt_nav_blockage_gate_clone(
    handle: *const LtNavBlockageGateHandle,
) -> *mut LtNavBlockageGateHandle {
    catch_c(std::ptr::null_mut(), || {
        let Some(src) = handle.as_ref() else {
            return std::ptr::null_mut();
        };
        Box::into_raw(Box::new(LtNavBlockageGateHandle {
            inner: src.inner.clone(),
        }))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or previously returned by `lt_nav_blockage_gate_create`.
pub unsafe extern "C" fn lt_nav_blockage_gate_destroy(handle: *mut LtNavBlockageGateHandle) {
    catch_c((), || {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_nav_blockage_gate_reset(handle: *mut LtNavBlockageGateHandle) {
    catch_c((), || {
        if let Some(h) = handle.as_mut() {
            h.inner.reset();
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_nav_blockage_gate_clear_timer(handle: *mut LtNavBlockageGateHandle) {
    catch_c((), || {
        if let Some(h) = handle.as_mut() {
            h.inner.clear_blocked_timer();
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle`, `input`, and `out` must be valid non-null pointers.
/// `turn_grid` and `plan_grid` may be null.
/// When `route_point_count > 0`, `route_xyz` must point to `3 * route_point_count` readable `f64`s.
pub unsafe extern "C" fn lt_nav_blockage_gate_step(
    handle: *mut LtNavBlockageGateHandle,
    input: *const LtNavBlockageGateInput,
    turn_grid: *const LtScanGridHandle,
    plan_grid: *const LtScanGridHandle,
    route_xyz: *const f64,
    route_point_count: usize,
    out: *mut LtNavBlockageGateOutput,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(inp), Some(dst)) = (handle.as_mut(), input.as_ref(), out.as_mut())
        else {
            return -1;
        };
        if route_point_count > 0 && route_xyz.is_null() {
            return -1;
        }
        let Some(float_len) = route_point_count.checked_mul(3) else {
            return -1;
        };
        let route = if float_len == 0 {
            &[]
        } else {
            slice::from_raw_parts(route_xyz, float_len)
        };
        let turn_view = turn_grid.as_ref().map(|g| g.view());
        let plan_view = plan_grid.as_ref().map(|g| g.view());
        *dst = h
            .inner
            .step(inp, turn_view.as_ref(), plan_view.as_ref(), route);
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `input`, and `out` must be valid non-null pointers. `plan_grid` may be null.
/// When `route_point_count > 0`, `route_xyz` must point to `3 * route_point_count` readable `f64`s.
pub unsafe extern "C" fn lt_nav_blockage_gate_resolve_span(
    handle: *mut LtNavBlockageGateHandle,
    input: *const LtNavBlockageGateInput,
    plan_grid: *const LtScanGridHandle,
    route_xyz: *const f64,
    route_point_count: usize,
    out: *mut LtNavBlockageGateOutput,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(inp), Some(dst)) = (handle.as_mut(), input.as_ref(), out.as_mut())
        else {
            return -1;
        };
        if route_point_count > 0 && route_xyz.is_null() {
            return -1;
        }
        let Some(float_len) = route_point_count.checked_mul(3) else {
            return -1;
        };
        let route = if float_len == 0 {
            &[]
        } else {
            slice::from_raw_parts(route_xyz, float_len)
        };
        let plan_view = plan_grid.as_ref().map(|g| g.view());
        *dst = h.inner.resolve_span(inp, plan_view.as_ref(), route);
        0
    })
}
