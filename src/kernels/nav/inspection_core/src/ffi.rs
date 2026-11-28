//! C ABI boundary for `lingtu_inspection_core_rs`.
//!
//! All `extern "C"` entry points catch panics, validate pointers/lengths once at
//! the boundary, preserve arbitrary byte strings (including embedded NUL bytes),
//! and never unwind across FFI.

use std::cell::RefCell;
use std::ffi::{c_char, c_void};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::PathBuf;
use std::ptr;
use std::slice;

use crate::executor::{reconcile_task_event_after_restart, Executor, TaskEventOutbox};
use crate::store::{
    atomic_publish_file, route_list_to_json, route_to_json, run_status_to_json,
    task_event_to_json, CheckpointLoadResult, Store,
};
use crate::types::{
    is_active_run_state, is_known_command_kind, is_terminal_run_state, validate_route,
    validate_task_event, ArrivalSample, OutboxDiagnostics, OutboxRecordResult, Point,
    RestartTaskEventResult, Route, RouteSummary, RunStatus, TaskEvent, TaskEventEnvelope,
};

pub const LT_INSPECTION_CORE_ABI_VERSION: u32 = 1;

pub const LT_INSPECTION_OK: i32 = 0;
pub const LT_INSPECTION_ERR_NULL_PTR: i32 = -1;
pub const LT_INSPECTION_ERR_INVALID_ARG: i32 = -2;
pub const LT_INSPECTION_ERR_PANIC: i32 = -255;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtInspectionStrView {
    pub data: *const c_char,
    pub len: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtInspectionBuf {
    pub data: *mut c_char,
    pub len: usize,
}

impl LtInspectionBuf {
    const fn empty() -> Self {
        Self {
            data: ptr::null_mut(),
            len: 0,
        }
    }

    fn from_bytes(value: Vec<u8>) -> Self {
        if value.is_empty() {
            return Self::empty();
        }
        let boxed: Box<[u8]> = value.into_boxed_slice();
        let len = boxed.len();
        let data = Box::into_raw(boxed) as *mut c_char;
        Self { data, len }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtInspectionPointView {
    pub id: LtInspectionStrView,
    pub frame_id: LtInspectionStrView,
    pub x_m: f64,
    pub y_m: f64,
    pub z_m: f64,
    pub yaw_rad: f64,
    pub has_yaw: u8,
    pub enabled: u8,
    pub _pad: [u8; 6],
    pub position_tolerance_m: f64,
    pub yaw_tolerance_rad: f64,
    pub dwell_s: f64,
    pub action: LtInspectionStrView,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtInspectionRouteView {
    pub id: LtInspectionStrView,
    pub name: LtInspectionStrView,
    pub map_id: LtInspectionStrView,
    pub map_content_epoch: i64,
    pub revision: u64,
    pub loop_count: u32,
    pub failure_policy: i32,
    pub max_retries: u32,
    pub _pad: u32,
    pub loop_interval_s: f64,
    pub points: *const LtInspectionPointView,
    pub point_count: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtInspectionRouteMetaView {
    pub id: LtInspectionStrView,
    pub name: LtInspectionStrView,
    pub map_id: LtInspectionStrView,
    pub map_content_epoch: i64,
    pub revision: u64,
    pub loop_count: u32,
    pub failure_policy: i32,
    pub max_retries: u32,
    pub _pad: u32,
    pub loop_interval_s: f64,
    pub point_count: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtInspectionRouteSummaryView {
    pub id: LtInspectionStrView,
    pub name: LtInspectionStrView,
    pub map_id: LtInspectionStrView,
    pub map_content_epoch: i64,
    pub revision: u64,
    pub point_count: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtInspectionArrivalSample {
    pub sample_time_s: f64,
    pub linear_speed_mps: f64,
    pub angular_speed_radps: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtInspectionActionRequestView {
    pub request_id: LtInspectionStrView,
    pub task_id: LtInspectionStrView,
    pub route_id: LtInspectionStrView,
    pub route_revision: u64,
    pub point_index: usize,
    pub action: LtInspectionStrView,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtInspectionRunStatusView {
    pub state: i32,
    pub _pad: u32,
    pub task_id: LtInspectionStrView,
    pub request_id: LtInspectionStrView,
    pub map_id: LtInspectionStrView,
    pub map_content_epoch: i64,
    pub route_id: LtInspectionStrView,
    pub route_revision: u64,
    pub point_index: usize,
    pub point_count: usize,
    pub loop_index: u32,
    pub retry_count: u32,
    pub action: LtInspectionStrView,
    pub action_request_id: LtInspectionStrView,
    pub evidence_id: LtInspectionStrView,
    pub phase_started_at_s: f64,
    pub stable_since_s: f64,
    pub deadline_s: f64,
    pub reason: LtInspectionStrView,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtInspectionTaskEventView {
    pub sequence: u64,
    pub timestamp_s: f64,
    pub kind: i32,
    pub _pad: u32,
    pub request_id: LtInspectionStrView,
    pub status: LtInspectionRunStatusView,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtInspectionTaskEventEnvelopeView {
    pub boot_id: LtInspectionStrView,
    pub sequence: u64,
    pub event: LtInspectionTaskEventView,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtInspectionOutboxDiagnostics {
    pub accepted: u64,
    pub rejected_invalid: u64,
    pub rejected_out_of_order: u64,
    pub rejected_backpressure: u64,
    pub delivered: u64,
    pub delivery_failures: u64,
    pub pending: usize,
}

pub type LtInspectionEventAcceptFn =
    Option<unsafe extern "C" fn(*const LtInspectionTaskEventView, *mut c_void) -> u8>;
pub type LtInspectionOutboxWriteFn =
    Option<unsafe extern "C" fn(*const LtInspectionTaskEventEnvelopeView, *mut c_void) -> u8>;

pub struct LtInspectionExecutorHandle {
    inner: Executor,
}

pub struct LtInspectionOutboxHandle {
    inner: TaskEventOutbox,
}

pub struct LtInspectionStoreHandle {
    inner: Store,
}

pub struct LtInspectionRouteHandle {
    inner: Route,
}

pub struct LtInspectionRouteListHandle {
    inner: Vec<RouteSummary>,
}

pub struct LtInspectionRestartResultHandle {
    inner: RestartTaskEventResult,
}

pub struct LtInspectionCheckpointResultHandle {
    inner: CheckpointLoadResult,
}

thread_local! {
    static LAST_ERROR: RefCell<[u8; 512]> = const { RefCell::new([0u8; 512]) };
}

fn set_last_error(msg: &str) {
    LAST_ERROR.with(|buf| {
        let mut arr = buf.borrow_mut();
        let bytes = msg.as_bytes();
        let n = bytes.len().min(arr.len() - 1);
        arr[..n].copy_from_slice(&bytes[..n]);
        arr[n] = 0;
    });
}

fn clear_last_error() {
    LAST_ERROR.with(|buf| buf.borrow_mut()[0] = 0);
}

fn ffi_i32<F: FnOnce() -> i32>(f: F) -> i32 {
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(rc) => rc,
        Err(_) => {
            set_last_error("panic caught at lingtu_inspection_core_rs C ABI");
            LT_INSPECTION_ERR_PANIC
        }
    }
}

fn ffi_ptr<T, F: FnOnce() -> *mut T>(f: F) -> *mut T {
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic caught at lingtu_inspection_core_rs C ABI");
            ptr::null_mut()
        }
    }
}

fn ffi_buf<F: FnOnce() -> LtInspectionBuf>(f: F) -> LtInspectionBuf {
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(buf) => buf,
        Err(_) => {
            set_last_error("panic caught at lingtu_inspection_core_rs C ABI");
            LtInspectionBuf::empty()
        }
    }
}

fn bytes_view(value: &[u8]) -> LtInspectionStrView {
    LtInspectionStrView {
        data: value.as_ptr() as *const c_char,
        len: value.len(),
    }
}

unsafe fn bytes_from_view<'a>(view: LtInspectionStrView) -> Result<&'a [u8], i32> {
    if view.len == 0 {
        return Ok(&[]);
    }
    if view.data.is_null() {
        set_last_error("null string pointer with non-zero length");
        return Err(LT_INSPECTION_ERR_NULL_PTR);
    }
    Ok(slice::from_raw_parts(view.data as *const u8, view.len))
}

unsafe fn point_from_view(view: &LtInspectionPointView) -> Result<Point, i32> {
    Ok(Point {
        id: bytes_from_view(view.id)?.to_vec(),
        frame_id: bytes_from_view(view.frame_id)?.to_vec(),
        x_m: view.x_m,
        y_m: view.y_m,
        z_m: view.z_m,
        yaw_rad: view.yaw_rad,
        has_yaw: view.has_yaw != 0,
        position_tolerance_m: view.position_tolerance_m,
        yaw_tolerance_rad: view.yaw_tolerance_rad,
        dwell_s: view.dwell_s,
        action: bytes_from_view(view.action)?.to_vec(),
        enabled: view.enabled != 0,
    })
}

fn point_to_view(point: &Point) -> LtInspectionPointView {
    LtInspectionPointView {
        id: bytes_view(&point.id),
        frame_id: bytes_view(&point.frame_id),
        x_m: point.x_m,
        y_m: point.y_m,
        z_m: point.z_m,
        yaw_rad: point.yaw_rad,
        has_yaw: u8::from(point.has_yaw),
        enabled: u8::from(point.enabled),
        _pad: [0; 6],
        position_tolerance_m: point.position_tolerance_m,
        yaw_tolerance_rad: point.yaw_tolerance_rad,
        dwell_s: point.dwell_s,
        action: bytes_view(&point.action),
    }
}

unsafe fn route_from_view(view: &LtInspectionRouteView) -> Result<Route, i32> {
    if view.point_count > 0 && view.points.is_null() {
        set_last_error("null points pointer with non-zero point_count");
        return Err(LT_INSPECTION_ERR_NULL_PTR);
    }
    let mut points = Vec::with_capacity(view.point_count);
    if view.point_count > 0 {
        for item in slice::from_raw_parts(view.points, view.point_count) {
            points.push(point_from_view(item)?);
        }
    }
    Ok(Route {
        id: bytes_from_view(view.id)?.to_vec(),
        name: bytes_from_view(view.name)?.to_vec(),
        map_id: bytes_from_view(view.map_id)?.to_vec(),
        map_content_epoch: view.map_content_epoch,
        revision: view.revision,
        loop_count: view.loop_count,
        loop_interval_s: view.loop_interval_s,
        failure_policy: view.failure_policy,
        max_retries: view.max_retries,
        points,
    })
}

fn route_meta_view(route: &Route) -> LtInspectionRouteMetaView {
    LtInspectionRouteMetaView {
        id: bytes_view(&route.id),
        name: bytes_view(&route.name),
        map_id: bytes_view(&route.map_id),
        map_content_epoch: route.map_content_epoch,
        revision: route.revision,
        loop_count: route.loop_count,
        failure_policy: route.failure_policy,
        max_retries: route.max_retries,
        _pad: 0,
        loop_interval_s: route.loop_interval_s,
        point_count: route.points.len(),
    }
}

unsafe fn status_from_view(view: &LtInspectionRunStatusView) -> Result<RunStatus, i32> {
    Ok(RunStatus {
        state: view.state,
        task_id: bytes_from_view(view.task_id)?.to_vec(),
        request_id: bytes_from_view(view.request_id)?.to_vec(),
        map_id: bytes_from_view(view.map_id)?.to_vec(),
        map_content_epoch: view.map_content_epoch,
        route_id: bytes_from_view(view.route_id)?.to_vec(),
        route_revision: view.route_revision,
        point_index: view.point_index,
        point_count: view.point_count,
        loop_index: view.loop_index,
        retry_count: view.retry_count,
        action: bytes_from_view(view.action)?.to_vec(),
        action_request_id: bytes_from_view(view.action_request_id)?.to_vec(),
        evidence_id: bytes_from_view(view.evidence_id)?.to_vec(),
        phase_started_at_s: view.phase_started_at_s,
        stable_since_s: view.stable_since_s,
        deadline_s: view.deadline_s,
        reason: bytes_from_view(view.reason)?.to_vec(),
    })
}

fn status_to_view(status: &RunStatus) -> LtInspectionRunStatusView {
    LtInspectionRunStatusView {
        state: status.state,
        _pad: 0,
        task_id: bytes_view(&status.task_id),
        request_id: bytes_view(&status.request_id),
        map_id: bytes_view(&status.map_id),
        map_content_epoch: status.map_content_epoch,
        route_id: bytes_view(&status.route_id),
        route_revision: status.route_revision,
        point_index: status.point_index,
        point_count: status.point_count,
        loop_index: status.loop_index,
        retry_count: status.retry_count,
        action: bytes_view(&status.action),
        action_request_id: bytes_view(&status.action_request_id),
        evidence_id: bytes_view(&status.evidence_id),
        phase_started_at_s: status.phase_started_at_s,
        stable_since_s: status.stable_since_s,
        deadline_s: status.deadline_s,
        reason: bytes_view(&status.reason),
    }
}

unsafe fn task_event_from_view(view: &LtInspectionTaskEventView) -> Result<TaskEvent, i32> {
    Ok(TaskEvent {
        sequence: view.sequence,
        timestamp_s: view.timestamp_s,
        kind: view.kind,
        request_id: bytes_from_view(view.request_id)?.to_vec(),
        status: status_from_view(&view.status)?,
    })
}

fn task_event_to_view(event: &TaskEvent) -> LtInspectionTaskEventView {
    LtInspectionTaskEventView {
        sequence: event.sequence,
        timestamp_s: event.timestamp_s,
        kind: event.kind,
        _pad: 0,
        request_id: bytes_view(&event.request_id),
        status: status_to_view(&event.status),
    }
}

fn envelope_to_view(envelope: &TaskEventEnvelope) -> LtInspectionTaskEventEnvelopeView {
    LtInspectionTaskEventEnvelopeView {
        boot_id: bytes_view(&envelope.boot_id),
        sequence: envelope.sequence,
        event: task_event_to_view(&envelope.event),
    }
}

fn diagnostics_to_c(diag: OutboxDiagnostics) -> LtInspectionOutboxDiagnostics {
    LtInspectionOutboxDiagnostics {
        accepted: diag.accepted,
        rejected_invalid: diag.rejected_invalid,
        rejected_out_of_order: diag.rejected_out_of_order,
        rejected_backpressure: diag.rejected_backpressure,
        delivered: diag.delivered,
        delivery_failures: diag.delivery_failures,
        pending: diag.pending,
    }
}

unsafe fn write_buf_out(out: *mut LtInspectionBuf, value: Vec<u8>) {
    if !out.is_null() {
        *out = LtInspectionBuf::from_bytes(value);
    }
}

// ============================================================================
// ABI Probes, Diagnostics & Buffer Ownership
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_inspection_core_abi_version() -> u32 {
    LT_INSPECTION_CORE_ABI_VERSION
}

#[no_mangle]
pub extern "C" fn lt_inspection_last_error() -> *const c_char {
    LAST_ERROR.with(|buf| buf.borrow().as_ptr() as *const c_char)
}

#[no_mangle]
pub extern "C" fn lt_inspection_buf_free(buf: LtInspectionBuf) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !buf.data.is_null() && buf.len > 0 {
            let raw = ptr::slice_from_raw_parts_mut(buf.data as *mut u8, buf.len);
            drop(unsafe { Box::from_raw(raw) });
        }
    }));
}

#[no_mangle]
pub extern "C" fn lt_inspection_str_view_size() -> usize {
    std::mem::size_of::<LtInspectionStrView>()
}
#[no_mangle]
pub extern "C" fn lt_inspection_buf_size() -> usize {
    std::mem::size_of::<LtInspectionBuf>()
}
#[no_mangle]
pub extern "C" fn lt_inspection_point_view_size() -> usize {
    std::mem::size_of::<LtInspectionPointView>()
}
#[no_mangle]
pub extern "C" fn lt_inspection_route_view_size() -> usize {
    std::mem::size_of::<LtInspectionRouteView>()
}
#[no_mangle]
pub extern "C" fn lt_inspection_route_meta_view_size() -> usize {
    std::mem::size_of::<LtInspectionRouteMetaView>()
}
#[no_mangle]
pub extern "C" fn lt_inspection_route_summary_view_size() -> usize {
    std::mem::size_of::<LtInspectionRouteSummaryView>()
}
#[no_mangle]
pub extern "C" fn lt_inspection_arrival_sample_size() -> usize {
    std::mem::size_of::<LtInspectionArrivalSample>()
}
#[no_mangle]
pub extern "C" fn lt_inspection_action_request_view_size() -> usize {
    std::mem::size_of::<LtInspectionActionRequestView>()
}
#[no_mangle]
pub extern "C" fn lt_inspection_run_status_view_size() -> usize {
    std::mem::size_of::<LtInspectionRunStatusView>()
}
#[no_mangle]
pub extern "C" fn lt_inspection_task_event_view_size() -> usize {
    std::mem::size_of::<LtInspectionTaskEventView>()
}
#[no_mangle]
pub extern "C" fn lt_inspection_task_event_envelope_view_size() -> usize {
    std::mem::size_of::<LtInspectionTaskEventEnvelopeView>()
}
#[no_mangle]
pub extern "C" fn lt_inspection_outbox_diagnostics_size() -> usize {
    std::mem::size_of::<LtInspectionOutboxDiagnostics>()
}

// ============================================================================
// Stateless Predicates, Naming, Validation & Formatting
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_inspection_is_known_command_kind(value: i32) -> u8 {
    u8::from(is_known_command_kind(value))
}

#[no_mangle]
pub extern "C" fn lt_inspection_command_kind_name(value: i32) -> *const c_char {
    match value {
        1 => c"start".as_ptr(),
        2 => c"pause".as_ptr(),
        3 => c"resume".as_ptr(),
        4 => c"cancel".as_ptr(),
        _ => c"unknown".as_ptr(),
    }
}

#[no_mangle]
pub extern "C" fn lt_inspection_failure_policy_name(value: i32) -> *const c_char {
    match value {
        0 => c"stop".as_ptr(),
        1 => c"retry".as_ptr(),
        2 => c"skip".as_ptr(),
        _ => c"unknown".as_ptr(),
    }
}

#[no_mangle]
pub extern "C" fn lt_inspection_run_state_name(value: i32) -> *const c_char {
    match value {
        0 => c"idle".as_ptr(),
        1 => c"validating".as_ptr(),
        2 => c"planning".as_ptr(),
        3 => c"navigating".as_ptr(),
        4 => c"dwelling".as_ptr(),
        5 => c"paused".as_ptr(),
        6 => c"recovering".as_ptr(),
        7 => c"succeeded".as_ptr(),
        8 => c"failed".as_ptr(),
        9 => c"cancelled".as_ptr(),
        10 => c"settling".as_ptr(),
        11 => c"action_pending".as_ptr(),
        12 => c"pausing".as_ptr(),
        13 => c"cancelling".as_ptr(),
        14 => c"waiting_next_loop".as_ptr(),
        _ => c"unknown".as_ptr(),
    }
}

#[no_mangle]
pub extern "C" fn lt_inspection_task_event_kind_name(value: i32) -> *const c_char {
    match value {
        1 => c"task_accepted".as_ptr(),
        2 => c"state_changed".as_ptr(),
        3 => c"milestone".as_ptr(),
        4 => c"stop_confirmation_failed".as_ptr(),
        5 => c"evidence_recorded".as_ptr(),
        _ => c"unknown".as_ptr(),
    }
}

#[no_mangle]
pub extern "C" fn lt_inspection_outbox_record_result_name(value: u8) -> *const c_char {
    match value {
        0 => c"accepted".as_ptr(),
        1 => c"invalid".as_ptr(),
        2 => c"out_of_order".as_ptr(),
        3 => c"backpressure".as_ptr(),
        _ => c"unknown".as_ptr(),
    }
}

#[no_mangle]
pub extern "C" fn lt_inspection_is_active_run_state(value: i32) -> u8 {
    u8::from(is_active_run_state(value))
}

#[no_mangle]
pub extern "C" fn lt_inspection_is_terminal_run_state(value: i32) -> u8 {
    u8::from(is_terminal_run_state(value))
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_validate_route(
    route: *const LtInspectionRouteView,
    enabled_points_out: *mut usize,
    reason_out: *mut LtInspectionBuf,
) -> i32 {
    ffi_i32(|| {
        if route.is_null() {
            set_last_error("null route pointer");
            return LT_INSPECTION_ERR_NULL_PTR;
        }
        let parsed = match route_from_view(&*route) {
            Ok(v) => v,
            Err(code) => return code,
        };
        let res = validate_route(&parsed);
        if !enabled_points_out.is_null() {
            *enabled_points_out = res.enabled_points;
        }
        write_buf_out(reason_out, res.reason.as_bytes().to_vec());
        clear_last_error();
        i32::from(res.ok)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_validate_task_event(
    event: *const LtInspectionTaskEventView,
    reason_out: *mut LtInspectionBuf,
) -> i32 {
    ffi_i32(|| {
        if event.is_null() {
            set_last_error("null task event pointer");
            return LT_INSPECTION_ERR_NULL_PTR;
        }
        let parsed = match task_event_from_view(&*event) {
            Ok(v) => v,
            Err(code) => return code,
        };
        let res = validate_task_event(&parsed);
        write_buf_out(reason_out, res.reason.as_bytes().to_vec());
        clear_last_error();
        i32::from(res.ok)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_reconcile_task_event(
    checkpoint: *const LtInspectionTaskEventView,
    timestamp_s: f64,
) -> *mut LtInspectionRestartResultHandle {
    ffi_ptr(|| {
        if checkpoint.is_null() {
            set_last_error("null checkpoint pointer");
            return ptr::null_mut();
        }
        let Ok(parsed) = task_event_from_view(&*checkpoint) else {
            return ptr::null_mut();
        };
        let res = reconcile_task_event_after_restart(&parsed, timestamp_s);
        clear_last_error();
        Box::into_raw(Box::new(LtInspectionRestartResultHandle { inner: res }))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_restart_result_read(
    handle: *const LtInspectionRestartResultHandle,
    ok_out: *mut u8,
    replayed_terminal_out: *mut u8,
    synthesized_transition_out: *mut u8,
    reason_out: *mut LtInspectionStrView,
    event_out: *mut LtInspectionTaskEventView,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null restart result handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        if !ok_out.is_null() {
            *ok_out = u8::from(h.inner.ok);
        }
        if !replayed_terminal_out.is_null() {
            *replayed_terminal_out = u8::from(h.inner.replayed_terminal);
        }
        if !synthesized_transition_out.is_null() {
            *synthesized_transition_out = u8::from(h.inner.synthesized_transition);
        }
        if !reason_out.is_null() {
            *reason_out = bytes_view(h.inner.reason.as_bytes());
        }
        if !event_out.is_null() {
            *event_out = task_event_to_view(&h.inner.event);
        }
        clear_last_error();
        LT_INSPECTION_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_restart_result_destroy(
    handle: *mut LtInspectionRestartResultHandle,
) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_route_to_json(
    route: *const LtInspectionRouteView,
) -> LtInspectionBuf {
    ffi_buf(|| {
        let Some(view) = route.as_ref() else {
            set_last_error("null route pointer");
            return LtInspectionBuf::empty();
        };
        let Ok(parsed) = route_from_view(view) else {
            return LtInspectionBuf::empty();
        };
        clear_last_error();
        LtInspectionBuf::from_bytes(route_to_json(&parsed))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_route_list_to_json(
    routes: *const LtInspectionRouteSummaryView,
    count: usize,
) -> LtInspectionBuf {
    ffi_buf(|| {
        if count > 0 && routes.is_null() {
            set_last_error("null routes pointer with non-zero count");
            return LtInspectionBuf::empty();
        }
        let mut items = Vec::with_capacity(count);
        if count > 0 {
            for item in slice::from_raw_parts(routes, count) {
                let (Ok(id), Ok(name), Ok(map_id)) = (
                    bytes_from_view(item.id),
                    bytes_from_view(item.name),
                    bytes_from_view(item.map_id),
                ) else {
                    return LtInspectionBuf::empty();
                };
                items.push(RouteSummary {
                    id: id.to_vec(),
                    name: name.to_vec(),
                    map_id: map_id.to_vec(),
                    map_content_epoch: item.map_content_epoch,
                    revision: item.revision,
                    point_count: item.point_count,
                });
            }
        }
        clear_last_error();
        LtInspectionBuf::from_bytes(route_list_to_json(&items))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_run_status_to_json(
    status: *const LtInspectionRunStatusView,
) -> LtInspectionBuf {
    ffi_buf(|| {
        let Some(view) = status.as_ref() else {
            set_last_error("null status pointer");
            return LtInspectionBuf::empty();
        };
        let Ok(parsed) = status_from_view(view) else {
            return LtInspectionBuf::empty();
        };
        clear_last_error();
        LtInspectionBuf::from_bytes(run_status_to_json(&parsed))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_task_event_to_json(
    event: *const LtInspectionTaskEventView,
) -> LtInspectionBuf {
    ffi_buf(|| {
        let Some(view) = event.as_ref() else {
            set_last_error("null task event pointer");
            return LtInspectionBuf::empty();
        };
        let Ok(parsed) = task_event_from_view(view) else {
            return LtInspectionBuf::empty();
        };
        clear_last_error();
        LtInspectionBuf::from_bytes(task_event_to_json(&parsed))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_atomic_publish_file(
    temporary_path: LtInspectionStrView,
    target_path: LtInspectionStrView,
    error_out: *mut LtInspectionBuf,
) -> i32 {
    ffi_i32(|| {
        let tmp_bytes = match bytes_from_view(temporary_path) {
            Ok(v) => v,
            Err(code) => return code,
        };
        let dst_bytes = match bytes_from_view(target_path) {
            Ok(v) => v,
            Err(code) => return code,
        };
        let tmp = PathBuf::from(String::from_utf8_lossy(tmp_bytes).as_ref());
        let dst = PathBuf::from(String::from_utf8_lossy(dst_bytes).as_ref());
        match atomic_publish_file(&tmp, &dst) {
            Ok(()) => {
                clear_last_error();
                1
            }
            Err(err) => {
                write_buf_out(error_out, err.into_bytes());
                0
            }
        }
    })
}

// ============================================================================
// TaskEventOutbox
// ============================================================================

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_outbox_create(
    boot_id: LtInspectionStrView,
    capacity: usize,
) -> *mut LtInspectionOutboxHandle {
    ffi_ptr(|| {
        let Ok(boot) = bytes_from_view(boot_id) else {
            return ptr::null_mut();
        };
        match TaskEventOutbox::new(boot.to_vec(), capacity) {
            Ok(inner) => {
                clear_last_error();
                Box::into_raw(Box::new(LtInspectionOutboxHandle { inner }))
            }
            Err(msg) => {
                set_last_error(msg);
                ptr::null_mut()
            }
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_outbox_destroy(handle: *mut LtInspectionOutboxHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_outbox_init_next_seq(
    handle: *mut LtInspectionOutboxHandle,
    next_sequence: u64,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null outbox handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        clear_last_error();
        i32::from(h.inner.initialize_next_sequence(next_sequence))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_outbox_record(
    handle: *mut LtInspectionOutboxHandle,
    event: *const LtInspectionTaskEventView,
) -> u8 {
    match catch_unwind(AssertUnwindSafe(|| {
        let (Some(h), Some(ev)) = (handle.as_mut(), event.as_ref()) else {
            set_last_error("null outbox handle or event");
            return OutboxRecordResult::Invalid as u8;
        };
        let Ok(parsed) = task_event_from_view(ev) else {
            return OutboxRecordResult::Invalid as u8;
        };
        clear_last_error();
        h.inner.record(&parsed) as u8
    })) {
        Ok(res) => res,
        Err(_) => {
            set_last_error("panic caught in lt_inspection_outbox_record");
            OutboxRecordResult::Invalid as u8
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_outbox_flush(
    handle: *mut LtInspectionOutboxHandle,
    max_events: usize,
    write_cb: LtInspectionOutboxWriteFn,
    ctx: *mut c_void,
) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        let (Some(h), Some(cb)) = (handle.as_mut(), write_cb) else {
            return 0;
        };
        h.inner.flush(max_events, |envelope| {
            let view = envelope_to_view(envelope);
            cb(&view, ctx) != 0
        })
    })) {
        Ok(n) => n,
        Err(_) => {
            set_last_error("panic caught in lt_inspection_outbox_flush");
            0
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_outbox_diagnostics(
    handle: *const LtInspectionOutboxHandle,
    out: *mut LtInspectionOutboxDiagnostics,
) -> i32 {
    ffi_i32(|| {
        let (Some(h), Some(dst)) = (handle.as_ref(), out.as_mut()) else {
            set_last_error("null outbox handle or diagnostics output");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        *dst = diagnostics_to_c(h.inner.diagnostics());
        clear_last_error();
        LT_INSPECTION_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_outbox_next_sequence(
    handle: *const LtInspectionOutboxHandle,
) -> u64 {
    match catch_unwind(AssertUnwindSafe(|| {
        handle.as_ref().map_or(0, |h| h.inner.next_sequence())
    })) {
        Ok(seq) => seq,
        Err(_) => 0,
    }
}

// ============================================================================
// Executor
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_inspection_executor_create() -> *mut LtInspectionExecutorHandle {
    ffi_ptr(|| {
        clear_last_error();
        Box::into_raw(Box::new(LtInspectionExecutorHandle {
            inner: Executor::new(),
        }))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_clone(
    handle: *const LtInspectionExecutorHandle,
) -> *mut LtInspectionExecutorHandle {
    ffi_ptr(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null executor handle");
            return ptr::null_mut();
        };
        clear_last_error();
        Box::into_raw(Box::new(LtInspectionExecutorHandle {
            inner: h.inner.clone(),
        }))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_destroy(handle: *mut LtInspectionExecutorHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_start(
    handle: *mut LtInspectionExecutorHandle,
    route: *const LtInspectionRouteView,
    task_id: LtInspectionStrView,
    request_id: LtInspectionStrView,
    active_map_id: LtInspectionStrView,
    active_map_content_epoch: i64,
    now_s: f64,
    error_out: *mut LtInspectionBuf,
) -> i32 {
    ffi_i32(|| {
        let (Some(h), Some(rview)) = (handle.as_mut(), route.as_ref()) else {
            set_last_error("null executor handle or route");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let parsed_route = match route_from_view(rview) {
            Ok(v) => v,
            Err(code) => return code,
        };
        let task = match bytes_from_view(task_id) {
            Ok(v) => v.to_vec(),
            Err(code) => return code,
        };
        let req = match bytes_from_view(request_id) {
            Ok(v) => v.to_vec(),
            Err(code) => return code,
        };
        let map = match bytes_from_view(active_map_id) {
            Ok(v) => v,
            Err(code) => return code,
        };
        match h
            .inner
            .start(parsed_route, task, req, map, active_map_content_epoch, now_s)
        {
            Ok(()) => {
                clear_last_error();
                1
            }
            Err(err) => {
                write_buf_out(error_out, err);
                0
            }
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_restore(
    handle: *mut LtInspectionExecutorHandle,
    route: *const LtInspectionRouteView,
    checkpoint: *const LtInspectionTaskEventView,
    now_s: f64,
) -> *mut LtInspectionRestartResultHandle {
    ffi_ptr(|| {
        let (Some(h), Some(rview), Some(cview)) =
            (handle.as_mut(), route.as_ref(), checkpoint.as_ref())
        else {
            set_last_error("null executor handle, route, or checkpoint");
            return ptr::null_mut();
        };
        let Ok(parsed_route) = route_from_view(rview) else {
            return ptr::null_mut();
        };
        let Ok(parsed_checkpoint) = task_event_from_view(cview) else {
            return ptr::null_mut();
        };
        let res = h.inner.restore(parsed_route, &parsed_checkpoint, now_s);
        clear_last_error();
        Box::into_raw(Box::new(LtInspectionRestartResultHandle { inner: res }))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_request_pause(
    handle: *mut LtInspectionExecutorHandle,
    reason: LtInspectionStrView,
    request_id: LtInspectionStrView,
    now_s: f64,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let reason_bytes = match bytes_from_view(reason) {
            Ok(v) => v,
            Err(code) => return code,
        };
        let req_bytes = match bytes_from_view(request_id) {
            Ok(v) => v,
            Err(code) => return code,
        };
        clear_last_error();
        i32::from(h.inner.request_pause(reason_bytes, req_bytes, now_s))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_commit_pause(
    handle: *mut LtInspectionExecutorHandle,
    now_s: f64,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        clear_last_error();
        i32::from(h.inner.commit_pause(now_s))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_request_cancel(
    handle: *mut LtInspectionExecutorHandle,
    reason: LtInspectionStrView,
    request_id: LtInspectionStrView,
    now_s: f64,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let reason_bytes = match bytes_from_view(reason) {
            Ok(v) => v,
            Err(code) => return code,
        };
        let req_bytes = match bytes_from_view(request_id) {
            Ok(v) => v,
            Err(code) => return code,
        };
        clear_last_error();
        i32::from(h.inner.request_cancel(reason_bytes, req_bytes, now_s))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_commit_cancel(
    handle: *mut LtInspectionExecutorHandle,
    now_s: f64,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        clear_last_error();
        i32::from(h.inner.commit_cancel(now_s))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_route_completion_pending(
    handle: *const LtInspectionExecutorHandle,
) -> u8 {
    match catch_unwind(AssertUnwindSafe(|| {
        handle
            .as_ref()
            .map_or(0, |h| u8::from(h.inner.route_completion_pending()))
    })) {
        Ok(v) => v,
        Err(_) => 0,
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_commit_route_completion(
    handle: *mut LtInspectionExecutorHandle,
    now_s: f64,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        clear_last_error();
        i32::from(h.inner.commit_route_completion(now_s))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_mark_stop_confirmation_failed(
    handle: *mut LtInspectionExecutorHandle,
    reason: LtInspectionStrView,
    now_s: f64,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let reason_bytes = match bytes_from_view(reason) {
            Ok(v) => v,
            Err(code) => return code,
        };
        h.inner.mark_stop_confirmation_failed(reason_bytes, now_s);
        clear_last_error();
        LT_INSPECTION_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_pause(
    handle: *mut LtInspectionExecutorHandle,
    reason: LtInspectionStrView,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let reason_bytes = match bytes_from_view(reason) {
            Ok(v) => v,
            Err(code) => return code,
        };
        clear_last_error();
        i32::from(h.inner.pause(reason_bytes))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_resume(
    handle: *mut LtInspectionExecutorHandle,
    active_map_id: LtInspectionStrView,
    active_map_content_epoch: i64,
    now_s: f64,
    request_id: LtInspectionStrView,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let map = match bytes_from_view(active_map_id) {
            Ok(v) => v,
            Err(code) => return code,
        };
        let req = match bytes_from_view(request_id) {
            Ok(v) => v,
            Err(code) => return code,
        };
        clear_last_error();
        i32::from(h.inner.resume(map, active_map_content_epoch, now_s, req))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_cancel(
    handle: *mut LtInspectionExecutorHandle,
    reason: LtInspectionStrView,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let reason_bytes = match bytes_from_view(reason) {
            Ok(v) => v,
            Err(code) => return code,
        };
        clear_last_error();
        i32::from(h.inner.cancel(reason_bytes))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_pending_goal(
    handle: *const LtInspectionExecutorHandle,
    out: *mut LtInspectionPointView,
) -> i32 {
    ffi_i32(|| {
        let (Some(h), Some(dst)) = (handle.as_ref(), out.as_mut()) else {
            set_last_error("null executor handle or point output");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        clear_last_error();
        match h.inner.pending_goal() {
            Some(point) => {
                *dst = point_to_view(point);
                1
            }
            None => 0,
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_on_planning_started(
    handle: *mut LtInspectionExecutorHandle,
    now_s: f64,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        clear_last_error();
        i32::from(h.inner.on_planning_started(now_s))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_on_plan_ready(
    handle: *mut LtInspectionExecutorHandle,
    now_s: f64,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        clear_last_error();
        i32::from(h.inner.on_plan_ready(now_s))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_on_leg_failed(
    handle: *mut LtInspectionExecutorHandle,
    reason: LtInspectionStrView,
    now_s: f64,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let reason_bytes = match bytes_from_view(reason) {
            Ok(v) => v,
            Err(code) => return code,
        };
        h.inner.on_leg_failed(reason_bytes, now_s);
        clear_last_error();
        LT_INSPECTION_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_on_navigation_failed(
    handle: *mut LtInspectionExecutorHandle,
    reason: LtInspectionStrView,
    now_s: f64,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let reason_bytes = match bytes_from_view(reason) {
            Ok(v) => v,
            Err(code) => return code,
        };
        clear_last_error();
        i32::from(h.inner.on_navigation_failed(reason_bytes, now_s))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_on_goal_reached(
    handle: *mut LtInspectionExecutorHandle,
    now_s: f64,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        h.inner.on_goal_reached(now_s);
        clear_last_error();
        LT_INSPECTION_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_on_arrival_sample(
    handle: *mut LtInspectionExecutorHandle,
    sample: *const LtInspectionArrivalSample,
    now_s: f64,
) -> i32 {
    ffi_i32(|| {
        let (Some(h), Some(s)) = (handle.as_mut(), sample.as_ref()) else {
            set_last_error("null executor handle or arrival sample");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let domain = ArrivalSample {
            sample_time_s: s.sample_time_s,
            linear_speed_mps: s.linear_speed_mps,
            angular_speed_radps: s.angular_speed_radps,
        };
        clear_last_error();
        i32::from(h.inner.on_arrival_sample(domain, now_s))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_pending_action(
    handle: *const LtInspectionExecutorHandle,
    out: *mut LtInspectionActionRequestView,
) -> i32 {
    ffi_i32(|| {
        let (Some(h), Some(dst)) = (handle.as_ref(), out.as_mut()) else {
            set_last_error("null executor handle or action output");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        clear_last_error();
        if h.inner.pending_action().is_some() {
            let status = h.inner.status();
            *dst = LtInspectionActionRequestView {
                request_id: bytes_view(&status.action_request_id),
                task_id: bytes_view(&status.task_id),
                route_id: bytes_view(&status.route_id),
                route_revision: status.route_revision,
                point_index: status.point_index,
                action: bytes_view(&status.action),
            };
            1
        } else {
            0
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_on_action_started(
    handle: *mut LtInspectionExecutorHandle,
    request_id: LtInspectionStrView,
    now_s: f64,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let req = match bytes_from_view(request_id) {
            Ok(v) => v,
            Err(code) => return code,
        };
        clear_last_error();
        i32::from(h.inner.on_action_started(req, now_s))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_on_action_result(
    handle: *mut LtInspectionExecutorHandle,
    request_id: LtInspectionStrView,
    success: u8,
    evidence_id: LtInspectionStrView,
    reason: LtInspectionStrView,
    now_s: f64,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let req = match bytes_from_view(request_id) {
            Ok(v) => v,
            Err(code) => return code,
        };
        let ev_id = match bytes_from_view(evidence_id) {
            Ok(v) => v,
            Err(code) => return code,
        };
        let reason_bytes = match bytes_from_view(reason) {
            Ok(v) => v,
            Err(code) => return code,
        };
        clear_last_error();
        i32::from(
            h.inner
                .on_action_result(req, success != 0, ev_id, reason_bytes, now_s),
        )
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_tick(
    handle: *mut LtInspectionExecutorHandle,
    now_s: f64,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        h.inner.tick(now_s);
        clear_last_error();
        LT_INSPECTION_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_on_map_changed(
    handle: *mut LtInspectionExecutorHandle,
    active_map_id: LtInspectionStrView,
    active_map_content_epoch: i64,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let map = match bytes_from_view(active_map_id) {
            Ok(v) => v,
            Err(code) => return code,
        };
        h.inner.on_map_changed(map, active_map_content_epoch);
        clear_last_error();
        LT_INSPECTION_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_active(
    handle: *const LtInspectionExecutorHandle,
) -> u8 {
    match catch_unwind(AssertUnwindSafe(|| {
        handle.as_ref().map_or(0, |h| u8::from(h.inner.active()))
    })) {
        Ok(v) => v,
        Err(_) => 0,
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_route_meta(
    handle: *const LtInspectionExecutorHandle,
    out: *mut LtInspectionRouteMetaView,
) -> i32 {
    ffi_i32(|| {
        let (Some(h), Some(dst)) = (handle.as_ref(), out.as_mut()) else {
            set_last_error("null executor handle or route meta output");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        clear_last_error();
        match h.inner.route() {
            Some(route) => {
                *dst = route_meta_view(route);
                1
            }
            None => 0,
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_route_point_at(
    handle: *const LtInspectionExecutorHandle,
    index: usize,
    out: *mut LtInspectionPointView,
) -> i32 {
    ffi_i32(|| {
        let (Some(h), Some(dst)) = (handle.as_ref(), out.as_mut()) else {
            set_last_error("null executor handle or point output");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let Some(route) = h.inner.route() else {
            return LT_INSPECTION_ERR_INVALID_ARG;
        };
        let Some(point) = route.points.get(index) else {
            return LT_INSPECTION_ERR_INVALID_ARG;
        };
        *dst = point_to_view(point);
        clear_last_error();
        LT_INSPECTION_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_status(
    handle: *const LtInspectionExecutorHandle,
    out: *mut LtInspectionRunStatusView,
) -> i32 {
    ffi_i32(|| {
        let (Some(h), Some(dst)) = (handle.as_ref(), out.as_mut()) else {
            set_last_error("null executor handle or status output");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        *dst = status_to_view(h.inner.status());
        clear_last_error();
        LT_INSPECTION_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_flush_task_events(
    handle: *mut LtInspectionExecutorHandle,
    accept_cb: LtInspectionEventAcceptFn,
    ctx: *mut c_void,
    max_events: usize,
) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        let (Some(h), Some(cb)) = (handle.as_mut(), accept_cb) else {
            return 0;
        };
        h.inner.flush_task_events(max_events, |ev| {
            let view = task_event_to_view(ev);
            cb(&view, ctx) != 0
        })
    })) {
        Ok(n) => n,
        Err(_) => {
            set_last_error("panic caught in lt_inspection_executor_flush_task_events");
            0
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_set_next_task_event_sequence(
    handle: *mut LtInspectionExecutorHandle,
    next_sequence: u64,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null executor handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        clear_last_error();
        i32::from(h.inner.set_next_task_event_sequence(next_sequence))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_next_task_event_sequence(
    handle: *const LtInspectionExecutorHandle,
) -> u64 {
    match catch_unwind(AssertUnwindSafe(|| {
        handle
            .as_ref()
            .map_or(0, |h| h.inner.next_task_event_sequence())
    })) {
        Ok(seq) => seq,
        Err(_) => 0,
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_executor_pending_task_event_count(
    handle: *const LtInspectionExecutorHandle,
) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle
            .as_ref()
            .map_or(0, |h| h.inner.pending_task_event_count())
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

// ============================================================================
// Store
// ============================================================================

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_store_create(
    data_dir: LtInspectionStrView,
) -> *mut LtInspectionStoreHandle {
    ffi_ptr(|| {
        let Ok(dir_bytes) = bytes_from_view(data_dir) else {
            return ptr::null_mut();
        };
        let dir = PathBuf::from(String::from_utf8_lossy(dir_bytes).as_ref());
        clear_last_error();
        Box::into_raw(Box::new(LtInspectionStoreHandle {
            inner: Store::new(dir),
        }))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_store_clone(
    handle: *const LtInspectionStoreHandle,
) -> *mut LtInspectionStoreHandle {
    ffi_ptr(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null store handle");
            return ptr::null_mut();
        };
        clear_last_error();
        Box::into_raw(Box::new(LtInspectionStoreHandle {
            inner: h.inner.clone(),
        }))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_store_destroy(handle: *mut LtInspectionStoreHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_store_put(
    handle: *mut LtInspectionStoreHandle,
    route: *const LtInspectionRouteView,
    reason_out: *mut LtInspectionBuf,
) -> i32 {
    ffi_i32(|| {
        let (Some(h), Some(rview)) = (handle.as_mut(), route.as_ref()) else {
            set_last_error("null store handle or route");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let parsed = match route_from_view(rview) {
            Ok(v) => v,
            Err(code) => return code,
        };
        let res = h.inner.put(&parsed);
        write_buf_out(reason_out, res.reason.into_bytes());
        clear_last_error();
        i32::from(res.ok)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_store_get(
    handle: *const LtInspectionStoreHandle,
    map_id: LtInspectionStrView,
    route_id: LtInspectionStrView,
) -> *mut LtInspectionRouteHandle {
    ffi_ptr(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null store handle");
            return ptr::null_mut();
        };
        let (Ok(map), Ok(rid)) = (bytes_from_view(map_id), bytes_from_view(route_id)) else {
            return ptr::null_mut();
        };
        clear_last_error();
        match h.inner.get(map, rid) {
            Some(route) => Box::into_raw(Box::new(LtInspectionRouteHandle { inner: route })),
            None => ptr::null_mut(),
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_store_get_json(
    handle: *const LtInspectionStoreHandle,
    map_id: LtInspectionStrView,
    route_id: LtInspectionStrView,
    json_out: *mut LtInspectionBuf,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null store handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let map = match bytes_from_view(map_id) {
            Ok(v) => v,
            Err(code) => return code,
        };
        let rid = match bytes_from_view(route_id) {
            Ok(v) => v,
            Err(code) => return code,
        };
        clear_last_error();
        match h.inner.get(map, rid) {
            Some(route) => {
                write_buf_out(json_out, route_to_json(&route));
                1
            }
            None => 0,
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_route_handle_meta(
    handle: *const LtInspectionRouteHandle,
    out: *mut LtInspectionRouteMetaView,
) -> i32 {
    ffi_i32(|| {
        let (Some(h), Some(dst)) = (handle.as_ref(), out.as_mut()) else {
            set_last_error("null route handle or meta output");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        *dst = route_meta_view(&h.inner);
        clear_last_error();
        LT_INSPECTION_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_route_handle_point_at(
    handle: *const LtInspectionRouteHandle,
    index: usize,
    out: *mut LtInspectionPointView,
) -> i32 {
    ffi_i32(|| {
        let (Some(h), Some(dst)) = (handle.as_ref(), out.as_mut()) else {
            set_last_error("null route handle or point output");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let Some(point) = h.inner.points.get(index) else {
            return LT_INSPECTION_ERR_INVALID_ARG;
        };
        *dst = point_to_view(point);
        clear_last_error();
        LT_INSPECTION_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_route_handle_destroy(handle: *mut LtInspectionRouteHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_store_delete(
    handle: *mut LtInspectionStoreHandle,
    map_id: LtInspectionStrView,
    route_id: LtInspectionStrView,
    reason_out: *mut LtInspectionBuf,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null store handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let map = match bytes_from_view(map_id) {
            Ok(v) => v,
            Err(code) => return code,
        };
        let rid = match bytes_from_view(route_id) {
            Ok(v) => v,
            Err(code) => return code,
        };
        let res = h.inner.delete(map, rid);
        write_buf_out(reason_out, res.reason.into_bytes());
        clear_last_error();
        i32::from(res.ok)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_store_list(
    handle: *const LtInspectionStoreHandle,
    map_id: LtInspectionStrView,
) -> *mut LtInspectionRouteListHandle {
    ffi_ptr(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null store handle");
            return ptr::null_mut();
        };
        let Ok(map) = bytes_from_view(map_id) else {
            return ptr::null_mut();
        };
        clear_last_error();
        Box::into_raw(Box::new(LtInspectionRouteListHandle {
            inner: h.inner.list(map),
        }))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_route_list_count(
    handle: *const LtInspectionRouteListHandle,
) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle.as_ref().map_or(0, |h| h.inner.len())
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_route_list_get(
    handle: *const LtInspectionRouteListHandle,
    index: usize,
    out: *mut LtInspectionRouteSummaryView,
) -> i32 {
    ffi_i32(|| {
        let (Some(h), Some(dst)) = (handle.as_ref(), out.as_mut()) else {
            set_last_error("null route list handle or summary output");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let Some(item) = h.inner.get(index) else {
            return LT_INSPECTION_ERR_INVALID_ARG;
        };
        *dst = LtInspectionRouteSummaryView {
            id: bytes_view(&item.id),
            name: bytes_view(&item.name),
            map_id: bytes_view(&item.map_id),
            map_content_epoch: item.map_content_epoch,
            revision: item.revision,
            point_count: item.point_count,
        };
        clear_last_error();
        LT_INSPECTION_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_route_list_destroy(handle: *mut LtInspectionRouteListHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_store_list_json(
    handle: *const LtInspectionStoreHandle,
    map_id: LtInspectionStrView,
) -> LtInspectionBuf {
    ffi_buf(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null store handle");
            return LtInspectionBuf::empty();
        };
        let Ok(map) = bytes_from_view(map_id) else {
            return LtInspectionBuf::empty();
        };
        clear_last_error();
        LtInspectionBuf::from_bytes(route_list_to_json(&h.inner.list(map)))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_store_status_json(
    handle: *const LtInspectionStoreHandle,
) -> LtInspectionBuf {
    ffi_buf(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null store handle");
            return LtInspectionBuf::empty();
        };
        clear_last_error();
        LtInspectionBuf::from_bytes(h.inner.status_json())
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_store_put_checkpoint(
    handle: *mut LtInspectionStoreHandle,
    event: *const LtInspectionTaskEventView,
    reason_out: *mut LtInspectionBuf,
) -> i32 {
    ffi_i32(|| {
        let (Some(h), Some(ev)) = (handle.as_mut(), event.as_ref()) else {
            set_last_error("null store handle or task event");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        let parsed = match task_event_from_view(ev) {
            Ok(v) => v,
            Err(code) => return code,
        };
        let res = h.inner.put_task_event_checkpoint(&parsed);
        write_buf_out(reason_out, res.reason.into_bytes());
        clear_last_error();
        i32::from(res.ok)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_store_load_checkpoint(
    handle: *const LtInspectionStoreHandle,
) -> *mut LtInspectionCheckpointResultHandle {
    ffi_ptr(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null store handle");
            return ptr::null_mut();
        };
        clear_last_error();
        Box::into_raw(Box::new(LtInspectionCheckpointResultHandle {
            inner: h.inner.load_task_event_checkpoint(),
        }))
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_checkpoint_result_read(
    handle: *const LtInspectionCheckpointResultHandle,
    state_out: *mut u8,
    has_event_out: *mut u8,
    reason_out: *mut LtInspectionStrView,
    event_out: *mut LtInspectionTaskEventView,
) -> i32 {
    ffi_i32(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null checkpoint result handle");
            return LT_INSPECTION_ERR_NULL_PTR;
        };
        if !state_out.is_null() {
            *state_out = h.inner.state as u8;
        }
        if !has_event_out.is_null() {
            *has_event_out = u8::from(h.inner.event.is_some());
        }
        if !reason_out.is_null() {
            *reason_out = bytes_view(h.inner.reason.as_bytes());
        }
        if !event_out.is_null() {
            if let Some(ev) = &h.inner.event {
                *event_out = task_event_to_view(ev);
            }
        }
        clear_last_error();
        LT_INSPECTION_OK
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_checkpoint_result_destroy(
    handle: *mut LtInspectionCheckpointResultHandle,
) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_store_checkpoint_path(
    handle: *const LtInspectionStoreHandle,
) -> LtInspectionBuf {
    ffi_buf(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null store handle");
            return LtInspectionBuf::empty();
        };
        clear_last_error();
        LtInspectionBuf::from_bytes(
            h.inner
                .task_event_checkpoint_path()
                .to_string_lossy()
                .into_owned()
                .into_bytes(),
        )
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_store_route_dir(
    handle: *const LtInspectionStoreHandle,
    map_id: LtInspectionStrView,
) -> LtInspectionBuf {
    ffi_buf(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null store handle");
            return LtInspectionBuf::empty();
        };
        let Ok(map_bytes) = bytes_from_view(map_id) else {
            return LtInspectionBuf::empty();
        };
        clear_last_error();
        LtInspectionBuf::from_bytes(
            h.inner
                .route_directory(String::from_utf8_lossy(map_bytes).as_ref())
                .to_string_lossy()
                .into_owned()
                .into_bytes(),
        )
    })
}

#[no_mangle]
pub unsafe extern "C" fn lt_inspection_store_route_path(
    handle: *const LtInspectionStoreHandle,
    map_id: LtInspectionStrView,
    route_id: LtInspectionStrView,
) -> LtInspectionBuf {
    ffi_buf(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null store handle");
            return LtInspectionBuf::empty();
        };
        let (Ok(map_bytes), Ok(rid_bytes)) = (bytes_from_view(map_id), bytes_from_view(route_id))
        else {
            return LtInspectionBuf::empty();
        };
        clear_last_error();
        LtInspectionBuf::from_bytes(
            h.inner
                .route_path(
                    String::from_utf8_lossy(map_bytes).as_ref(),
                    String::from_utf8_lossy(rid_bytes).as_ref(),
                )
                .to_string_lossy()
                .into_owned()
                .into_bytes(),
        )
    })
}
