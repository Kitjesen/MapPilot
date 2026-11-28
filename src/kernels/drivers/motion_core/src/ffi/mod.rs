mod config;
mod gates;
mod posture;
mod profile_switch;
mod status;

pub use config::*;
pub use gates::*;
pub use posture::*;
pub use profile_switch::*;
pub use status::*;

use std::cell::RefCell;
use std::ffi::c_char;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::slice;

use crate::common::{
    BodyResult, BodyState, Capabilities, ControlState, ExternalState, MotionError, Posture,
    ProfileState, Velocity, LT_MOTION_ERR_NULL_PTR, LT_MOTION_ERR_PANIC, LT_MOTION_OK,
};
use crate::core::{Action, ActionReason, Counters, Limits};
use crate::LT_MOTION_CORE_ABI_VERSION;

// ============================================================================
// Shared C ABI Structs
// ============================================================================

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMotionStr {
    pub ptr: *const c_char,
    pub len: usize,
}

impl LtMotionStr {
    pub const fn empty() -> Self {
        Self {
            ptr: std::ptr::null(),
            len: 0,
        }
    }

    pub fn from_str(s: &str) -> Self {
        Self {
            ptr: s.as_ptr() as *const c_char,
            len: s.len(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMotionVelocity {
    pub vx_mps: f64,
    pub vy_mps: f64,
    pub yaw_rps: f64,
}

impl From<Velocity> for LtMotionVelocity {
    fn from(v: Velocity) -> Self {
        Self {
            vx_mps: v.vx_mps,
            vy_mps: v.vy_mps,
            yaw_rps: v.yaw_rps,
        }
    }
}

impl From<LtMotionVelocity> for Velocity {
    fn from(v: LtMotionVelocity) -> Self {
        Self {
            vx_mps: v.vx_mps,
            vy_mps: v.vy_mps,
            yaw_rps: v.yaw_rps,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMotionLimits {
    pub max_linear_mps: f64,
    pub max_angular_rps: f64,
    pub command_timeout_ns: i64,
}

impl From<Limits> for LtMotionLimits {
    fn from(v: Limits) -> Self {
        Self {
            max_linear_mps: v.max_linear_mps,
            max_angular_rps: v.max_angular_rps,
            command_timeout_ns: v.command_timeout_ns,
        }
    }
}

impl From<LtMotionLimits> for Limits {
    fn from(v: LtMotionLimits) -> Self {
        Self {
            max_linear_mps: v.max_linear_mps,
            max_angular_rps: v.max_angular_rps,
            command_timeout_ns: v.command_timeout_ns,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMotionAction {
    pub velocity: LtMotionVelocity,
    pub reason: u32,
    pub _pad: u32,
}

impl From<Action> for LtMotionAction {
    fn from(a: Action) -> Self {
        Self {
            velocity: a.velocity.into(),
            reason: a.reason as u32,
            _pad: 0,
        }
    }
}

impl LtMotionAction {
    pub fn to_action(self) -> Action {
        Action {
            velocity: self.velocity.into(),
            reason: ActionReason::from_u32(self.reason).unwrap_or(ActionReason::Command),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMotionCounters {
    pub received: u64,
    pub accepted: u64,
    pub rejected_frame: u64,
    pub rejected_nonfinite: u64,
    pub watchdog_stops: u64,
    pub invalid_stops: u64,
}

impl From<Counters> for LtMotionCounters {
    fn from(c: Counters) -> Self {
        Self {
            received: c.received,
            accepted: c.accepted,
            rejected_frame: c.rejected_frame,
            rejected_nonfinite: c.rejected_nonfinite,
            watchdog_stops: c.watchdog_stops,
            invalid_stops: c.invalid_stops,
        }
    }
}

impl From<LtMotionCounters> for Counters {
    fn from(c: LtMotionCounters) -> Self {
        Self {
            received: c.received,
            accepted: c.accepted,
            rejected_frame: c.rejected_frame,
            rejected_nonfinite: c.rejected_nonfinite,
            watchdog_stops: c.watchdog_stops,
            invalid_stops: c.invalid_stops,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMotionCapabilities {
    pub stand: u8,
    pub sit: u8,
    pub recover: u8,
    pub damp: u8,
    pub motor_power: u8,
    pub external_control: u8,
    pub _pad: [u8; 2],
}

impl From<LtMotionCapabilities> for Capabilities {
    fn from(c: LtMotionCapabilities) -> Self {
        Self {
            stand: c.stand != 0,
            sit: c.sit != 0,
            recover: c.recover != 0,
            damp: c.damp != 0,
            motor_power: c.motor_power != 0,
            external_control: c.external_control != 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMotionBodyState {
    pub fresh: u8,
    pub velocity_available: u8,
    pub odometry_position_available: u8,
    pub height_available: u8,
    pub posture: u32,
    pub observed_at_ns: i64,
    pub velocity: LtMotionVelocity,
    pub odometry_position_m: [f64; 3],
    pub height_m: f64,
}

impl From<LtMotionBodyState> for BodyState {
    fn from(b: LtMotionBodyState) -> Self {
        Self {
            fresh: b.fresh != 0,
            observed_at_ns: b.observed_at_ns,
            posture: Posture::from_u32(b.posture),
            velocity: b.velocity.into(),
            velocity_available: b.velocity_available != 0,
            odometry_position_m: b.odometry_position_m,
            odometry_position_available: b.odometry_position_available != 0,
            height_m: b.height_m,
            height_available: b.height_available != 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMotionControlStateView {
    pub connected: u8,
    pub ready: u8,
    pub motors_enabled: u8,
    pub critical_fault: u8,
    pub control_assured: u8,
    pub lease_valid: u8,
    pub initial_zero_acknowledged: u8,
    pub _pad: u8,
    pub lease_remaining_ms: u32,
    pub _pad2: u32,
    pub accepted_sequence: u64,
    pub fsm: LtMotionStr,
    pub reason: LtMotionStr,
    pub owner: LtMotionStr,
    pub owner_id: LtMotionStr,
}

impl LtMotionControlStateView {
    pub fn from_state(s: &ControlState) -> Self {
        Self {
            connected: u8::from(s.connected),
            ready: u8::from(s.ready),
            motors_enabled: u8::from(s.motors_enabled),
            critical_fault: u8::from(s.critical_fault),
            control_assured: u8::from(s.control_assured),
            lease_valid: u8::from(s.lease_valid),
            initial_zero_acknowledged: u8::from(s.initial_zero_acknowledged),
            _pad: 0,
            lease_remaining_ms: s.lease_remaining_ms,
            _pad2: 0,
            accepted_sequence: s.accepted_sequence,
            fsm: LtMotionStr::from_str(&s.fsm),
            reason: LtMotionStr::from_str(&s.reason),
            owner: LtMotionStr::from_str(&s.owner),
            owner_id: LtMotionStr::from_str(&s.owner_id),
        }
    }

    pub unsafe fn to_owned_state(&self) -> ControlState {
        ControlState {
            connected: self.connected != 0,
            ready: self.ready != 0,
            motors_enabled: self.motors_enabled != 0,
            critical_fault: self.critical_fault != 0,
            control_assured: self.control_assured != 0,
            lease_valid: self.lease_valid != 0,
            lease_remaining_ms: self.lease_remaining_ms,
            accepted_sequence: self.accepted_sequence,
            initial_zero_acknowledged: self.initial_zero_acknowledged != 0,
            fsm: string_lossy_from_c(self.fsm),
            reason: string_lossy_from_c(self.reason),
            owner: string_lossy_from_c(self.owner),
            owner_id: string_lossy_from_c(self.owner_id),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMotionBodyResultView {
    pub ok: u8,
    pub transport_ok: u8,
    pub accepted: u8,
    pub stop_confirmed: u8,
    pub calls: u32,
    pub error: LtMotionStr,
    pub state: LtMotionControlStateView,
}

impl LtMotionBodyResultView {
    pub fn from_result(r: &BodyResult) -> Self {
        Self {
            ok: u8::from(r.ok),
            transport_ok: u8::from(r.transport_ok),
            accepted: u8::from(r.accepted),
            stop_confirmed: u8::from(r.stop_confirmed),
            calls: r.calls,
            error: LtMotionStr::from_str(&r.error),
            state: LtMotionControlStateView::from_state(&r.state),
        }
    }

    pub unsafe fn to_owned_result(&self) -> BodyResult {
        BodyResult {
            ok: self.ok != 0,
            transport_ok: self.transport_ok != 0,
            accepted: self.accepted != 0,
            state: self.state.to_owned_state(),
            error: string_lossy_from_c(self.error),
            calls: self.calls,
            stop_confirmed: self.stop_confirmed != 0,
        }
    }
}

pub struct LtMotionBytesHandle {
    pub(crate) data: Vec<u8>,
}

// ============================================================================
// Callback Sinks for C++ Body Vtables
// ============================================================================

pub struct LtMotionBodyResultSink {
    pub(crate) value: BodyResult,
}

pub struct LtMotionProfileReadSink {
    pub(crate) value: ProfileState,
}

pub struct LtMotionExternalStateSink {
    pub(crate) value: ExternalState,
}

#[no_mangle]
pub extern "C" fn lt_motion_body_result_set(
    sink: *mut LtMotionBodyResultSink,
    result: *const LtMotionBodyResultView,
) {
    if sink.is_null() || result.is_null() {
        return;
    }
    let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
        (*sink).value = (*result).to_owned_result();
    }));
}

#[no_mangle]
pub extern "C" fn lt_motion_profile_read_set(
    sink: *mut LtMotionProfileReadSink,
    supported: u8,
    fresh: u8,
    grounded: u8,
    requires_grounded: u8,
    requires_disabled: u8,
    has_motors_enabled: u8,
    motors_enabled: u8,
    control_free: u8,
    critical_fault: u8,
    current: LtMotionStr,
    reason: LtMotionStr,
) {
    if sink.is_null() {
        return;
    }
    let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
        let s = &mut (*sink).value;
        s.supported = supported != 0;
        s.fresh = fresh != 0;
        s.grounded = grounded != 0;
        s.requires_grounded = requires_grounded != 0;
        s.requires_disabled = requires_disabled != 0;
        s.motors_enabled = if has_motors_enabled != 0 {
            Some(motors_enabled != 0)
        } else {
            None
        };
        s.control_free = control_free != 0;
        s.critical_fault = critical_fault != 0;
        s.current = string_lossy_from_c(current);
        s.reason = string_lossy_from_c(reason);
    }));
}

#[no_mangle]
pub extern "C" fn lt_motion_profile_read_push_avail(
    sink: *mut LtMotionProfileReadSink,
    name: LtMotionStr,
) {
    if sink.is_null() {
        return;
    }
    let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
        (*sink).value.available.push(string_lossy_from_c(name));
    }));
}

#[no_mangle]
pub extern "C" fn lt_motion_external_state_set(
    sink: *mut LtMotionExternalStateSink,
    session_id: LtMotionStr,
    selected: u8,
    active: u8,
    motors_enabled: u8,
    last_sequence: u64,
    reason: LtMotionStr,
    input_window: u64,
    fresh: u8,
    joint_count: u32,
    motor_disable_confirmed: u8,
) {
    if sink.is_null() {
        return;
    }
    let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
        (*sink).value = ExternalState {
            session_id: string_lossy_from_c(session_id),
            selected: selected != 0,
            active: active != 0,
            motors_enabled: motors_enabled != 0,
            last_sequence,
            reason: string_lossy_from_c(reason),
            input_window,
            fresh: fresh != 0,
            joint_count,
            motor_disable_confirmed: motor_disable_confirmed != 0,
        };
    }));
}

// ============================================================================
// Thread-Local Diagnostics & FFI Guard Utilities
// ============================================================================

thread_local! {
    static LAST_ERROR: RefCell<[u8; 512]> = const { RefCell::new([0u8; 512]) };
    static LAST_ERROR_CODE: RefCell<i32> = const { RefCell::new(LT_MOTION_OK) };
}

pub(crate) fn set_last_error(code: i32, msg: &str) {
    LAST_ERROR_CODE.with(|c| *c.borrow_mut() = code);
    LAST_ERROR.with(|buf| {
        let mut arr = buf.borrow_mut();
        let bytes = msg.as_bytes();
        let n = bytes.len().min(arr.len() - 1);
        arr[..n].copy_from_slice(&bytes[..n]);
        arr[n] = 0;
    });
}

pub(crate) fn clear_last_error() {
    LAST_ERROR_CODE.with(|c| *c.borrow_mut() = LT_MOTION_OK);
    LAST_ERROR.with(|buf| buf.borrow_mut()[0] = 0);
}

#[inline]
pub(crate) fn record_err(err: MotionError) -> i32 {
    set_last_error(err.code, &err.message);
    err.code
}

#[inline]
pub(crate) fn ffi_guard<F: FnOnce() -> i32>(f: F) -> i32 {
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(rc) => rc,
        Err(_) => {
            set_last_error(
                LT_MOTION_ERR_PANIC,
                "panic caught at lingtu_motion_core_rs C ABI",
            );
            LT_MOTION_ERR_PANIC
        }
    }
}

#[inline]
pub(crate) fn ffi_ptr_guard<T, F: FnOnce() -> Result<*mut T, MotionError>>(f: F) -> *mut T {
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(Ok(ptr)) => {
            clear_last_error();
            ptr
        }
        Ok(Err(err)) => {
            set_last_error(err.code, &err.message);
            std::ptr::null_mut()
        }
        Err(_) => {
            set_last_error(
                LT_MOTION_ERR_PANIC,
                "panic caught at lingtu_motion_core_rs C ABI",
            );
            std::ptr::null_mut()
        }
    }
}

pub(crate) unsafe fn str_from_c<'a>(s: LtMotionStr) -> Result<&'a str, MotionError> {
    if s.len == 0 {
        return Ok("");
    }
    if s.ptr.is_null() {
        return Err(MotionError {
            code: LT_MOTION_ERR_NULL_PTR,
            message: "null string pointer with non-zero length".to_string(),
        });
    }
    let bytes = slice::from_raw_parts(s.ptr as *const u8, s.len);
    std::str::from_utf8(bytes)
        .map_err(|_| MotionError::invalid_arg("input string is not valid UTF-8"))
}

pub(crate) unsafe fn string_lossy_from_c(s: LtMotionStr) -> String {
    if s.len == 0 || s.ptr.is_null() {
        return String::new();
    }
    let bytes = slice::from_raw_parts(s.ptr as *const u8, s.len);
    String::from_utf8_lossy(bytes).into_owned()
}

// ============================================================================
// ABI Version, Error Probes, Struct Size Probes & Bytes Handle
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_motion_core_abi_version() -> u32 {
    LT_MOTION_CORE_ABI_VERSION
}

#[no_mangle]
pub extern "C" fn lt_motion_last_error() -> *const c_char {
    LAST_ERROR.with(|buf| buf.borrow().as_ptr() as *const c_char)
}

#[no_mangle]
pub extern "C" fn lt_motion_last_error_code() -> i32 {
    LAST_ERROR_CODE.with(|c| *c.borrow())
}

#[no_mangle]
pub extern "C" fn lt_motion_clear_error() {
    let _ = catch_unwind(clear_last_error);
}

#[no_mangle]
pub extern "C" fn lt_motion_str_size() -> usize {
    std::mem::size_of::<LtMotionStr>()
}

#[no_mangle]
pub extern "C" fn lt_motion_limits_size() -> usize {
    std::mem::size_of::<LtMotionLimits>()
}

#[no_mangle]
pub extern "C" fn lt_motion_velocity_size() -> usize {
    std::mem::size_of::<LtMotionVelocity>()
}

#[no_mangle]
pub extern "C" fn lt_motion_action_size() -> usize {
    std::mem::size_of::<LtMotionAction>()
}

#[no_mangle]
pub extern "C" fn lt_motion_counters_size() -> usize {
    std::mem::size_of::<LtMotionCounters>()
}

#[no_mangle]
pub extern "C" fn lt_motion_core_state_size() -> usize {
    std::mem::size_of::<LtMotionCoreState>()
}

#[no_mangle]
pub extern "C" fn lt_motion_freshness_config_size() -> usize {
    std::mem::size_of::<LtMotionFreshnessConfig>()
}

#[no_mangle]
pub extern "C" fn lt_motion_freshness_state_size() -> usize {
    std::mem::size_of::<LtMotionFreshnessState>()
}

#[no_mangle]
pub extern "C" fn lt_motion_freshness_input_size() -> usize {
    std::mem::size_of::<LtMotionFreshnessInput>()
}

#[no_mangle]
pub extern "C" fn lt_motion_freshness_decision_size() -> usize {
    std::mem::size_of::<LtMotionFreshnessDecision>()
}

#[no_mangle]
pub extern "C" fn lt_motion_writer_decision_size() -> usize {
    std::mem::size_of::<LtMotionWriterDecision>()
}

#[no_mangle]
pub extern "C" fn lt_motion_config_view_size() -> usize {
    std::mem::size_of::<LtMotionConfigView>()
}

#[no_mangle]
pub extern "C" fn lt_motion_control_state_view_size() -> usize {
    std::mem::size_of::<LtMotionControlStateView>()
}

#[no_mangle]
pub extern "C" fn lt_motion_body_result_view_size() -> usize {
    std::mem::size_of::<LtMotionBodyResultView>()
}

#[no_mangle]
pub extern "C" fn lt_motion_profile_state_in_size() -> usize {
    std::mem::size_of::<LtMotionProfileStateIn>()
}

#[no_mangle]
pub extern "C" fn lt_motion_profile_body_ops_size() -> usize {
    std::mem::size_of::<LtMotionProfileBodyOps>()
}

#[no_mangle]
pub extern "C" fn lt_motion_posture_state_in_size() -> usize {
    std::mem::size_of::<LtMotionPostureStateIn>()
}

#[no_mangle]
pub extern "C" fn lt_motion_posture_body_ops_size() -> usize {
    std::mem::size_of::<LtMotionPostureBodyOps>()
}

#[no_mangle]
pub extern "C" fn lt_motion_status_input_size() -> usize {
    std::mem::size_of::<LtMotionStatusInput>()
}

#[no_mangle]
pub extern "C" fn lt_motion_bytes_data(handle: *const LtMotionBytesHandle) -> *const u8 {
    if handle.is_null() {
        return std::ptr::null();
    }
    unsafe { (*handle).data.as_ptr() }
}

#[no_mangle]
pub extern "C" fn lt_motion_bytes_len(handle: *const LtMotionBytesHandle) -> usize {
    if handle.is_null() {
        return 0;
    }
    unsafe { (*handle).data.len() }
}

#[no_mangle]
pub extern "C" fn lt_motion_bytes_destroy(handle: *mut LtMotionBytesHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}
