use std::ffi::c_char;
use std::panic::{catch_unwind, AssertUnwindSafe};

use crate::common::{MotionError, LT_MOTION_ERR_NULL_PTR, LT_MOTION_OK};
use crate::core::{
    supported_body_frame, transfer_command_time, validate_limits, ActionReason, CoreState, Limits,
    MotionCore,
};
use crate::freshness::{
    evaluate_projected, validate_freshness_config, CommandFreshnessInput, CommandFreshnessReason,
};
use crate::writer_gate::{cmd_vel_writer_reason, CmdVelWriterGate};

use super::{
    clear_last_error, ffi_guard, ffi_ptr_guard, record_err, set_last_error, str_from_c,
    string_lossy_from_c, LtMotionAction, LtMotionCounters, LtMotionLimits, LtMotionStr,
    LtMotionVelocity,
};

// ============================================================================
// 1. Writer Exclusivity Gate
// ============================================================================

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMotionWriterDecision {
    pub ready: u8,
    pub requires_stop: u8,
    pub _pad: [u8; 2],
    pub matched_writers: u32,
    pub reason: u32,
}

#[no_mangle]
pub extern "C" fn lt_motion_writer_reason(matched_writers: u32) -> u32 {
    cmd_vel_writer_reason(matched_writers) as u32
}

#[no_mangle]
pub extern "C" fn lt_motion_writer_gate_update(
    ready_inout: *mut u8,
    matched_writers: u32,
    out: *mut LtMotionWriterDecision,
) -> i32 {
    ffi_guard(|| {
        if ready_inout.is_null() || out.is_null() {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null pointer in writer_gate_update");
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            let mut gate = CmdVelWriterGate::from_ready(*ready_inout != 0);
            let decision = gate.update(matched_writers);
            *ready_inout = u8::from(gate.ready());
            *out = LtMotionWriterDecision {
                ready: u8::from(decision.ready),
                requires_stop: u8::from(decision.requires_stop),
                _pad: [0; 2],
                matched_writers: decision.matched_writers,
                reason: decision.reason as u32,
            };
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_writer_gate_reset(ready_inout: *mut u8) -> i32 {
    ffi_guard(|| {
        if ready_inout.is_null() {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null pointer in writer_gate_reset");
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            *ready_inout = 0;
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

// ============================================================================
// 2. Command Freshness Gate
// ============================================================================

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMotionFreshnessConfig {
    pub max_age_ns: i64,
    pub expected_host_boot_id: LtMotionStr,
    pub cross_board_clock: u8,
    pub _pad: [u8; 7],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMotionFreshnessState {
    pub anchored_producer_boot_id: LtMotionStr,
    pub min_offset_ns: i64,
    pub last_source_boottime_ns: i64,
    pub has_offset: u8,
    pub update_anchored_producer: u8,
    pub _pad: [u8; 6],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMotionFreshnessInput {
    pub host_boot_id: LtMotionStr,
    pub producer_boot_id: LtMotionStr,
    pub source_boottime_ns: i64,
    pub receive_boottime_ns: i64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMotionFreshnessDecision {
    pub accepted: u8,
    pub _pad: [u8; 3],
    pub reason: u32,
}

#[no_mangle]
pub extern "C" fn lt_motion_freshness_validate_config(
    max_age_ns: i64,
    expected_host_boot_id: LtMotionStr,
) -> i32 {
    ffi_guard(|| {
        let host = match unsafe { str_from_c(expected_host_boot_id) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        match validate_freshness_config(max_age_ns, host) {
            Ok(()) => {
                clear_last_error();
                LT_MOTION_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_freshness_evaluate(
    cfg: *const LtMotionFreshnessConfig,
    state: *mut LtMotionFreshnessState,
    input: *const LtMotionFreshnessInput,
    out: *mut LtMotionFreshnessDecision,
) -> i32 {
    ffi_guard(|| {
        if cfg.is_null() || state.is_null() || input.is_null() || out.is_null() {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null pointer in freshness_evaluate");
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            let c = &*cfg;
            let st = &mut *state;
            let inp = &*input;
            let expected = string_lossy_from_c(c.expected_host_boot_id);
            let anchored = string_lossy_from_c(st.anchored_producer_boot_id);
            let host = string_lossy_from_c(inp.host_boot_id);
            let producer = string_lossy_from_c(inp.producer_boot_id);
            let rust_input = CommandFreshnessInput {
                host_boot_id: &host,
                producer_boot_id: &producer,
                source_boottime_ns: inp.source_boottime_ns,
                receive_boottime_ns: inp.receive_boottime_ns,
            };
            let res = evaluate_projected(
                c.max_age_ns,
                &expected,
                c.cross_board_clock != 0,
                &anchored,
                st.has_offset != 0,
                st.min_offset_ns,
                st.last_source_boottime_ns,
                &rust_input,
            );
            st.has_offset = u8::from(res.has_offset);
            st.update_anchored_producer = u8::from(res.update_anchored_producer);
            st.min_offset_ns = res.min_offset_ns;
            st.last_source_boottime_ns = res.last_source_boottime_ns;
            *out = LtMotionFreshnessDecision {
                accepted: u8::from(res.decision.accepted),
                _pad: [0; 3],
                reason: res.decision.reason as u32,
            };
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_freshness_reason_name(reason: u32) -> *const c_char {
    match CommandFreshnessReason::from_u32(reason) {
        Some(CommandFreshnessReason::Accepted) => c"accepted".as_ptr(),
        Some(CommandFreshnessReason::BootMismatch) => c"boot_mismatch".as_ptr(),
        Some(CommandFreshnessReason::ProducerBootMissing) => c"producer_boot_missing".as_ptr(),
        Some(CommandFreshnessReason::Future) => c"future".as_ptr(),
        Some(CommandFreshnessReason::Expired) => c"expired".as_ptr(),
        None => c"unknown".as_ptr(),
    }
}

// ============================================================================
// 3. Motion Safety Core
// ============================================================================

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMotionCoreState {
    pub limits: LtMotionLimits,
    pub counters: LtMotionCounters,
    pub last_velocity: LtMotionVelocity,
    pub last_command_ns: i64,
    pub active: u8,
    pub has_pending: u8,
    pub _pad: [u8; 6],
    pub pending: LtMotionAction,
}

impl LtMotionCoreState {
    fn to_rust(self) -> CoreState {
        CoreState {
            limits: self.limits.into(),
            counters: self.counters.into(),
            last_velocity: self.last_velocity.into(),
            last_command_ns: self.last_command_ns,
            active: self.active != 0,
            pending: if self.has_pending != 0 {
                Some(self.pending.to_action())
            } else {
                None
            },
        }
    }

    fn write_from(&mut self, s: &CoreState) {
        self.limits = s.limits.into();
        self.counters = s.counters.into();
        self.last_velocity = s.last_velocity.into();
        self.last_command_ns = s.last_command_ns;
        self.active = u8::from(s.active);
        if let Some(p) = s.pending {
            self.has_pending = 1;
            self.pending = p.into();
        } else {
            self.has_pending = 0;
            self.pending = LtMotionAction::default();
        }
    }
}

#[no_mangle]
pub extern "C" fn lt_motion_core_validate_limits(limits: *const LtMotionLimits) -> i32 {
    ffi_guard(|| {
        if limits.is_null() {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null limits pointer");
            return LT_MOTION_ERR_NULL_PTR;
        }
        let l: Limits = unsafe { (*limits).into() };
        match validate_limits(&l) {
            Ok(()) => {
                clear_last_error();
                LT_MOTION_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_core_accept_payload(
    state: *mut LtMotionCoreState,
    frame: LtMotionStr,
    vx: f64,
    vy: f64,
    wz: f64,
    now_ns: i64,
    has_action_out: *mut u8,
    action_out: *mut LtMotionAction,
) -> i32 {
    ffi_guard(|| {
        if state.is_null() || has_action_out.is_null() || action_out.is_null() {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null pointer in accept_payload");
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            let st = &mut *state;
            let frame_str = string_lossy_from_c(frame);
            let mut rust = st.to_rust();
            let action = rust.accept_payload(&frame_str, vx, vy, wz, now_ns);
            st.write_from(&rust);
            if let Some(a) = action {
                *has_action_out = 1;
                *action_out = a.into();
            } else {
                *has_action_out = 0;
                *action_out = LtMotionAction::default();
            }
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_core_poll(
    state: *mut LtMotionCoreState,
    now_ns: i64,
    has_action_out: *mut u8,
    action_out: *mut LtMotionAction,
) -> i32 {
    ffi_guard(|| {
        if state.is_null() || has_action_out.is_null() || action_out.is_null() {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null pointer in core_poll");
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            let st = &mut *state;
            let mut rust = st.to_rust();
            let action = rust.poll(now_ns);
            st.write_from(&rust);
            if let Some(a) = action {
                *has_action_out = 1;
                *action_out = a.into();
            } else {
                *has_action_out = 0;
                *action_out = LtMotionAction::default();
            }
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_core_take(
    state: *mut LtMotionCoreState,
    now_ns: i64,
    has_action_out: *mut u8,
    action_out: *mut LtMotionAction,
) -> i32 {
    ffi_guard(|| {
        if state.is_null() || has_action_out.is_null() || action_out.is_null() {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null pointer in core_take");
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            let st = &mut *state;
            let mut rust = st.to_rust();
            let action = rust.take(now_ns);
            st.write_from(&rust);
            if let Some(a) = action {
                *has_action_out = 1;
                *action_out = a.into();
            } else {
                *has_action_out = 0;
                *action_out = LtMotionAction::default();
            }
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_core_force_stop(
    state: *mut LtMotionCoreState,
    reason: u32,
    action_out: *mut LtMotionAction,
) -> i32 {
    ffi_guard(|| {
        if state.is_null() || action_out.is_null() {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null pointer in core_force_stop");
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            let st = &mut *state;
            let mut rust = st.to_rust();
            let r = ActionReason::from_u32(reason).unwrap_or(ActionReason::Fault);
            let action = rust.force_stop(r);
            st.write_from(&rust);
            *action_out = action.into();
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_core_reset(state: *mut LtMotionCoreState) -> i32 {
    ffi_guard(|| {
        if state.is_null() {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null pointer in core_reset");
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            let st = &mut *state;
            let mut rust = st.to_rust();
            rust.reset();
            st.write_from(&rust);
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_core_transfer_time(
    received_at_ns: i64,
    receive_boottime_ns: i64,
    source_boottime_ns: i64,
) -> i64 {
    transfer_command_time(received_at_ns, receive_boottime_ns, source_boottime_ns)
}

#[no_mangle]
pub extern "C" fn lt_motion_supported_body_frame(frame: LtMotionStr) -> u8 {
    let s = unsafe { string_lossy_from_c(frame) };
    u8::from(supported_body_frame(&s))
}

#[no_mangle]
pub extern "C" fn lt_motion_action_reason_name(reason: u32) -> *const c_char {
    match ActionReason::from_u32(reason) {
        Some(ActionReason::Command) => c"command".as_ptr(),
        Some(ActionReason::Watchdog) => c"watchdog".as_ptr(),
        Some(ActionReason::InvalidFrame) => c"invalid_frame".as_ptr(),
        Some(ActionReason::NonFinite) => c"nonfinite".as_ptr(),
        Some(ActionReason::ConnectProbe) => c"connect_probe".as_ptr(),
        Some(ActionReason::Fault) => c"fault".as_ptr(),
        Some(ActionReason::Shutdown) => c"shutdown".as_ptr(),
        None => c"unknown".as_ptr(),
    }
}

// ============================================================================
// Standalone Opaque Core Handle (CONTRACT.md create/destroy/reset/step)
// ============================================================================

pub struct LtMotionCoreHandle {
    inner: MotionCore,
}

#[no_mangle]
pub extern "C" fn lt_motion_core_create(
    limits: *const LtMotionLimits,
    expected_host_boot_id: LtMotionStr,
) -> *mut LtMotionCoreHandle {
    ffi_ptr_guard(|| {
        if limits.is_null() {
            return Err(MotionError {
                code: LT_MOTION_ERR_NULL_PTR,
                message: "null limits pointer".to_string(),
            });
        }
        let host = unsafe { str_from_c(expected_host_boot_id)? };
        let l: Limits = unsafe { (*limits).into() };
        let core = MotionCore::new(l, host)?;
        Ok(Box::into_raw(Box::new(LtMotionCoreHandle { inner: core })))
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_core_destroy(handle: *mut LtMotionCoreHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_motion_core_handle_reset(handle: *mut LtMotionCoreHandle) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null core handle");
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe { (*handle).inner.reset() };
        clear_last_error();
        LT_MOTION_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_core_handle_accept(
    handle: *mut LtMotionCoreHandle,
    frame: LtMotionStr,
    vx: f64,
    vy: f64,
    wz: f64,
    now_ns: i64,
    has_action_out: *mut u8,
    action_out: *mut LtMotionAction,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || has_action_out.is_null() || action_out.is_null() {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null pointer in core_handle_accept");
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            let f = string_lossy_from_c(frame);
            if let Some(a) = (*handle).inner.accept(&f, vx, vy, wz, now_ns) {
                *has_action_out = 1;
                *action_out = a.into();
            } else {
                *has_action_out = 0;
                *action_out = LtMotionAction::default();
            }
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_core_handle_accept_fresh(
    handle: *mut LtMotionCoreHandle,
    freshness: *const LtMotionFreshnessInput,
    frame: LtMotionStr,
    vx: f64,
    vy: f64,
    wz: f64,
    received_at_ns: i64,
    freshness_out: *mut LtMotionFreshnessDecision,
    has_action_out: *mut u8,
    action_out: *mut LtMotionAction,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null()
            || freshness.is_null()
            || freshness_out.is_null()
            || has_action_out.is_null()
            || action_out.is_null()
        {
            set_last_error(
                LT_MOTION_ERR_NULL_PTR,
                "null pointer in core_handle_accept_fresh",
            );
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            let inp = &*freshness;
            let host = string_lossy_from_c(inp.host_boot_id);
            let producer = string_lossy_from_c(inp.producer_boot_id);
            let f = string_lossy_from_c(frame);
            let fin = CommandFreshnessInput {
                host_boot_id: &host,
                producer_boot_id: &producer,
                source_boottime_ns: inp.source_boottime_ns,
                receive_boottime_ns: inp.receive_boottime_ns,
            };
            let res = (*handle)
                .inner
                .accept_fresh(&fin, &f, vx, vy, wz, received_at_ns);
            *freshness_out = LtMotionFreshnessDecision {
                accepted: u8::from(res.freshness.accepted),
                _pad: [0; 3],
                reason: res.freshness.reason as u32,
            };
            if let Some(a) = res.action {
                *has_action_out = 1;
                *action_out = a.into();
            } else {
                *has_action_out = 0;
                *action_out = LtMotionAction::default();
            }
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_core_handle_poll(
    handle: *mut LtMotionCoreHandle,
    now_ns: i64,
    has_action_out: *mut u8,
    action_out: *mut LtMotionAction,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || has_action_out.is_null() || action_out.is_null() {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null pointer in core_handle_poll");
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            if let Some(a) = (*handle).inner.poll(now_ns) {
                *has_action_out = 1;
                *action_out = a.into();
            } else {
                *has_action_out = 0;
                *action_out = LtMotionAction::default();
            }
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_core_handle_take(
    handle: *mut LtMotionCoreHandle,
    now_ns: i64,
    has_action_out: *mut u8,
    action_out: *mut LtMotionAction,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || has_action_out.is_null() || action_out.is_null() {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null pointer in core_handle_take");
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            if let Some(a) = (*handle).inner.take(now_ns) {
                *has_action_out = 1;
                *action_out = a.into();
            } else {
                *has_action_out = 0;
                *action_out = LtMotionAction::default();
            }
        }
        clear_last_error();
        LT_MOTION_OK
    })
}
