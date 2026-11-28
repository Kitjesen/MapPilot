use std::ffi::{c_char, c_void, CStr, CString};
use std::path::{Path, PathBuf};

use crate::ffi::{put_raw, read_slice};
use crate::planner::{LtMlsExternalBlockedRegion, LtMlsPlanMeta, LtMlsPlannerConfig};
use crate::route_check::{LtMlsCancelCheck, LtMlsMetricRegion, LtMlsPoint, LtMlsPose};
use crate::session::{
    run_plan_once, LtMlsLiveClearResult, LtMlsObservedClearColumn, LtMlsSessionStats, MapIdentity,
    PlanRequest, PlanResult, PlannerSession, ProjectionResult, SessionError, TemporaryOverlay,
};

pub struct LtMlsSession {
    inner: PlannerSession,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMlsSessionRunRequest {
    pub start: LtMlsPose,
    pub goal: LtMlsPose,
    pub config: LtMlsPlannerConfig,
    pub overlay_revision: u64,
    pub overlay_frame_epoch: u64,
    pub overlay_obstacle_generation: u64,
    pub overlay_regions: *const LtMlsExternalBlockedRegion,
    pub overlay_regions_len: u64,
    pub no_go_regions: *const LtMlsMetricRegion,
    pub no_go_regions_len: u64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMlsSessionPlanResult {
    pub poses_ptr: *mut LtMlsPose,
    pub poses_len: u64,
    pub poses_cap: u64,
    pub meta: LtMlsPlanMeta,
    pub goal_error_m: f64,
    pub goal_xy_error_m: f64,
    pub goal_z_error_m: f64,
    pub elapsed_ms: f64,
    pub failure_reason: *mut c_char,
    pub rust_failure: *mut c_char,
    pub rust_failure_kind: *const c_char,
    pub rust_failure_stage: *const c_char,
    pub rust_query_failures: u32,
    pub rust_geometry_rejections: u32,
    pub rust_other_failures: u32,
    pub ok: u8,
    pub reached_goal: u8,
    pub cancelled: u8,
    pub rust_fallback: u8,
}

impl Default for LtMlsSessionPlanResult {
    fn default() -> Self {
        Self {
            poses_ptr: std::ptr::null_mut(),
            poses_len: 0,
            poses_cap: 0,
            meta: LtMlsPlanMeta {
                failure_segment: -1,
                ..LtMlsPlanMeta::default()
            },
            goal_error_m: -1.0,
            goal_xy_error_m: -1.0,
            goal_z_error_m: -1.0,
            elapsed_ms: 0.0,
            failure_reason: std::ptr::null_mut(),
            rust_failure: std::ptr::null_mut(),
            rust_failure_kind: static_cstr_kind("none"),
            rust_failure_stage: static_cstr_stage("none"),
            rust_query_failures: 0,
            rust_geometry_rejections: 0,
            rust_other_failures: 0,
            ok: 0,
            reached_goal: 0,
            cancelled: 0,
            rust_fallback: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMlsSessionProjection {
    pub cells_ptr: *mut u8,
    pub cells_len: u64,
    pub cells_cap: u64,
    pub origin: LtMlsPoint,
    pub resolution: f64,
    pub reference_z: f64,
    pub reason: *mut c_char,
    pub rows: i32,
    pub cols: i32,
    pub available: u8,
    pub _pad: [u8; 7],
}

impl Default for LtMlsSessionProjection {
    fn default() -> Self {
        Self {
            cells_ptr: std::ptr::null_mut(),
            cells_len: 0,
            cells_cap: 0,
            origin: LtMlsPoint::default(),
            resolution: 0.0,
            reference_z: 0.0,
            reason: std::ptr::null_mut(),
            rows: 0,
            cols: 0,
            available: 0,
            _pad: [0; 7],
        }
    }
}

fn static_cstr_kind(kind: &str) -> *const c_char {
    match kind {
        "query" => b"query\0".as_ptr() as *const c_char,
        _ => b"none\0".as_ptr() as *const c_char,
    }
}

fn static_cstr_stage(stage: &str) -> *const c_char {
    match stage {
        "goal_attach" => b"goal_attach\0".as_ptr() as *const c_char,
        "start_attach" => b"start_attach\0".as_ptr() as *const c_char,
        "endpoint_attach" => b"endpoint_attach\0".as_ptr() as *const c_char,
        "edge_search" => b"edge_search\0".as_ptr() as *const c_char,
        "route_geometry" => b"route_geometry\0".as_ptr() as *const c_char,
        "budget" => b"budget\0".as_ptr() as *const c_char,
        "cancelled" => b"cancelled\0".as_ptr() as *const c_char,
        _ => b"none\0".as_ptr() as *const c_char,
    }
}

fn alloc_cstring(value: &str) -> *mut c_char {
    if value.is_empty() {
        return std::ptr::null_mut();
    }
    let clean = match CString::new(value) {
        Ok(s) => s,
        Err(_) => CString::new(value.replace('\0', " ")).expect("NUL stripped"),
    };
    clean.into_raw()
}

unsafe fn set_error(error_out: *mut *mut c_char, message: &str) {
    if !error_out.is_null() {
        *error_out = alloc_cstring(message);
    }
}

unsafe fn clear_error(error_out: *mut *mut c_char) {
    if !error_out.is_null() {
        *error_out = std::ptr::null_mut();
    }
}

unsafe fn read_cstr<'a>(ptr: *const c_char) -> Result<&'a str, i32> {
    if ptr.is_null() {
        return Err(-1);
    }
    CStr::from_ptr(ptr).to_str().map_err(|_| -2)
}

unsafe fn write_plan_result(
    res: PlanResult,
    out: &mut LtMlsSessionPlanResult,
) -> Result<(), i32> {
    lt_mls_session_free_plan_result(out);
    if !res.path.is_empty() {
        put_raw(res.path, &mut out.poses_ptr, &mut out.poses_len, &mut out.poses_cap)
            .map_err(|_| -3)?;
    }
    out.meta = res.meta;
    out.goal_error_m = res.goal_error_m;
    out.goal_xy_error_m = res.goal_xy_error_m;
    out.goal_z_error_m = res.goal_z_error_m;
    out.elapsed_ms = res.elapsed_ms;
    out.failure_reason = alloc_cstring(&res.failure_reason);
    out.rust_failure = alloc_cstring(&res.rust_failure);
    out.rust_failure_kind = static_cstr_kind(res.rust_failure_kind);
    out.rust_failure_stage = static_cstr_stage(res.rust_failure_stage);
    out.rust_query_failures = res.rust_query_failures;
    out.rust_geometry_rejections = res.rust_geometry_rejections;
    out.rust_other_failures = res.rust_other_failures;
    out.ok = u8::from(res.ok);
    out.reached_goal = u8::from(res.reached_goal);
    out.cancelled = u8::from(res.cancelled);
    out.rust_fallback = u8::from(res.rust_fallback);
    Ok(())
}

unsafe fn write_projection(
    proj: ProjectionResult,
    out: &mut LtMlsSessionProjection,
) -> Result<(), i32> {
    lt_mls_session_free_projection(out);
    if !proj.cells.is_empty() {
        put_raw(
            proj.cells,
            &mut out.cells_ptr,
            &mut out.cells_len,
            &mut out.cells_cap,
        )
        .map_err(|_| -3)?;
    }
    out.origin = proj.origin;
    out.resolution = proj.resolution;
    out.reference_z = proj.reference_z;
    out.reason = alloc_cstring(&proj.reason);
    out.rows = proj.rows;
    out.cols = proj.cols;
    out.available = u8::from(proj.available);
    Ok(())
}

unsafe fn unpack_run_request<'a>(
    raw: &'a LtMlsSessionRunRequest,
) -> Result<(PlanRequest, &'a [LtMlsMetricRegion]), i32> {
    let overlay_regions = read_slice(raw.overlay_regions, raw.overlay_regions_len)?;
    let no_go = read_slice(raw.no_go_regions, raw.no_go_regions_len)?;
    let req = PlanRequest {
        start: raw.start,
        goal: raw.goal,
        options: raw.config,
        temporary_overlay: TemporaryOverlay {
            revision: raw.overlay_revision,
            frame_epoch: raw.overlay_frame_epoch,
            obstacle_generation: raw.overlay_obstacle_generation,
            blocked_regions: overlay_regions.to_vec(),
        },
    };
    Ok((req, no_go))
}

fn session_err_code(err: &SessionError) -> i32 {
    if err.0.starts_with("failed to read PCD") || err.0.starts_with("PCD ") {
        -5
    } else {
        -2
    }
}

// --- Struct-size ABI probes ---

#[no_mangle]
pub extern "C" fn lt_mls_observed_clear_column_size() -> u64 {
    std::mem::size_of::<LtMlsObservedClearColumn>() as u64
}

#[no_mangle]
pub extern "C" fn lt_mls_live_clear_result_size() -> u64 {
    std::mem::size_of::<LtMlsLiveClearResult>() as u64
}

#[no_mangle]
pub extern "C" fn lt_mls_session_stats_size() -> u64 {
    std::mem::size_of::<LtMlsSessionStats>() as u64
}

#[no_mangle]
pub extern "C" fn lt_mls_session_run_request_size() -> u64 {
    std::mem::size_of::<LtMlsSessionRunRequest>() as u64
}

#[no_mangle]
pub extern "C" fn lt_mls_session_plan_result_size() -> u64 {
    std::mem::size_of::<LtMlsSessionPlanResult>() as u64
}

#[no_mangle]
pub extern "C" fn lt_mls_session_projection_size() -> u64 {
    std::mem::size_of::<LtMlsSessionProjection>() as u64
}

// --- Session lifecycle & operations ---

#[no_mangle]
/// # Safety
///
/// `cache_dir` may be null or a valid NUL-terminated UTF-8 path string.
pub unsafe extern "C" fn lt_mls_session_create(cache_dir: *const c_char) -> *mut LtMlsSession {
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let dir = if cache_dir.is_null() {
            None
        } else {
            let s = CStr::from_ptr(cache_dir).to_str().ok()?;
            (!s.is_empty()).then(|| PathBuf::from(s))
        };
        Some(Box::into_raw(Box::new(LtMlsSession {
            inner: PlannerSession::new(dir),
        })))
    }));
    match result {
        Ok(Some(ptr)) => ptr,
        _ => std::ptr::null_mut(),
    }
}

#[no_mangle]
/// # Safety
///
/// `session` must be null or a handle returned by `lt_mls_session_create` and
/// must not be freed more than once.
pub unsafe extern "C" fn lt_mls_session_free(session: *mut LtMlsSession) {
    if !session.is_null() {
        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            drop(Box::from_raw(session));
        }));
    }
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
/// # Safety
///
/// `session`, `map_path`, `map_id`, `frame_id`, and `config` must be valid
/// pointers for the duration of the call. `error_out` is optional.
/// Returns `0` when prepared, `1` when cancelled, `< 0` on error.
pub unsafe extern "C" fn lt_mls_session_prepare(
    session: *mut LtMlsSession,
    map_path: *const c_char,
    map_id: *const c_char,
    content_epoch: i64,
    frame_id: *const c_char,
    config: *const LtMlsPlannerConfig,
    cancel: Option<LtMlsCancelCheck>,
    cancel_context: *mut c_void,
    error_out: *mut *mut c_char,
) -> i32 {
    clear_error(error_out);
    if session.is_null() || config.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let map_path = read_cstr(map_path)?;
        let map_id = read_cstr(map_id)?;
        let frame_id = read_cstr(frame_id)?;
        let identity = MapIdentity::new(map_id, content_epoch, frame_id);
        match (*session).inner.prepare(Path::new(map_path), &identity, &*config, || {
            cancel.is_some_and(|f| f(cancel_context) != 0)
        }) {
            Ok(true) => Ok(0),
            Ok(false) => Ok(1),
            Err(err) => {
                set_error(error_out, &err.0);
                Err(session_err_code(&err))
            }
        }
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => {
            set_error(error_out, "panic in lt_mls_session_prepare");
            -4
        }
    }
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
/// # Safety
///
/// `session`, `map_path`, `map_id`, `frame_id`, `request`, and `out_result`
/// must be valid pointers for the duration of the call. `error_out` is optional.
/// Caller owns `out_result` buffers and must free via `lt_mls_session_free_plan_result`.
pub unsafe extern "C" fn lt_mls_session_run(
    session: *mut LtMlsSession,
    map_path: *const c_char,
    map_id: *const c_char,
    content_epoch: i64,
    frame_id: *const c_char,
    request: *const LtMlsSessionRunRequest,
    cancel: Option<LtMlsCancelCheck>,
    cancel_context: *mut c_void,
    out_result: *mut LtMlsSessionPlanResult,
    error_out: *mut *mut c_char,
) -> i32 {
    clear_error(error_out);
    if session.is_null() || request.is_null() || out_result.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let map_path = read_cstr(map_path)?;
        let map_id = read_cstr(map_id)?;
        let frame_id = read_cstr(frame_id)?;
        let identity = MapIdentity::new(map_id, content_epoch, frame_id);
        let (req, no_go) = unpack_run_request(&*request)?;
        match (*session).inner.run(
            Path::new(map_path),
            &identity,
            &req,
            no_go,
            || cancel.is_some_and(|f| f(cancel_context) != 0),
        ) {
            Ok(plan_res) => {
                write_plan_result(plan_res, &mut *out_result)?;
                Ok(0)
            }
            Err(err) => {
                set_error(error_out, &err.0);
                Err(session_err_code(&err))
            }
        }
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => {
            set_error(error_out, "panic in lt_mls_session_run");
            -4
        }
    }
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
/// # Safety
///
/// `session`, `map_path`, `map_id`, `frame_id`, `config`, and `out_projection`
/// must be valid pointers for the duration of the call. `error_out` is optional.
/// Caller must release `out_projection` with `lt_mls_session_free_projection`.
pub unsafe extern "C" fn lt_mls_session_project(
    session: *mut LtMlsSession,
    map_path: *const c_char,
    map_id: *const c_char,
    content_epoch: i64,
    frame_id: *const c_char,
    config: *const LtMlsPlannerConfig,
    reference_z: f64,
    max_cells: u64,
    no_go_regions: *const LtMlsMetricRegion,
    no_go_regions_len: u64,
    cancel: Option<LtMlsCancelCheck>,
    cancel_context: *mut c_void,
    out_projection: *mut LtMlsSessionProjection,
    error_out: *mut *mut c_char,
) -> i32 {
    clear_error(error_out);
    if session.is_null() || config.is_null() || out_projection.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let map_path = read_cstr(map_path)?;
        let map_id = read_cstr(map_id)?;
        let frame_id = read_cstr(frame_id)?;
        let identity = MapIdentity::new(map_id, content_epoch, frame_id);
        let no_go = read_slice(no_go_regions, no_go_regions_len)?;
        match (*session).inner.project(
            Path::new(map_path),
            &identity,
            &*config,
            reference_z,
            max_cells,
            no_go,
            || cancel.is_some_and(|f| f(cancel_context) != 0),
        ) {
            Ok(proj) => {
                write_projection(proj, &mut *out_projection)?;
                Ok(0)
            }
            Err(err) => {
                set_error(error_out, &err.0);
                Err(session_err_code(&err))
            }
        }
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => {
            set_error(error_out, "panic in lt_mls_session_project");
            -4
        }
    }
}

#[no_mangle]
/// # Safety
///
/// `session`, `map_id`, and `out_result` must be valid pointers; `columns` must
/// point to `columns_len` readable entries when `columns_len > 0`.
pub unsafe extern "C" fn lt_mls_session_clear_observed(
    session: *mut LtMlsSession,
    map_id: *const c_char,
    content_epoch: i64,
    columns: *const LtMlsObservedClearColumn,
    columns_len: u64,
    out_result: *mut LtMlsLiveClearResult,
) -> i32 {
    if session.is_null() || out_result.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let map_id = read_cstr(map_id)?;
        let cols = read_slice(columns, columns_len)?;
        let res = (*session).inner.clear_observed(map_id, content_epoch, cols);
        *out_result = LtMlsLiveClearResult {
            cleared_cells: res.cleared_cells,
            resolution_m: res.resolution_m,
            applied: u8::from(res.applied),
            _pad: [0; 7],
        };
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `session` and `out_stats` must be valid pointers for the duration of the call.
pub unsafe extern "C" fn lt_mls_session_stats(
    session: *const LtMlsSession,
    out_stats: *mut LtMlsSessionStats,
) -> i32 {
    if session.is_null() || out_stats.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        *out_stats = (*session).inner.stats();
        0
    }));
    result.unwrap_or(-4)
}

#[no_mangle]
/// # Safety
///
/// `map_path`, `request`, and `out_result` must be valid pointers for the call.
/// `error_out` is optional. Caller must release `out_result` via
/// `lt_mls_session_free_plan_result`.
pub unsafe extern "C" fn lt_mls_run_plan_once(
    map_path: *const c_char,
    request: *const LtMlsSessionRunRequest,
    cancel: Option<LtMlsCancelCheck>,
    cancel_context: *mut c_void,
    out_result: *mut LtMlsSessionPlanResult,
    error_out: *mut *mut c_char,
) -> i32 {
    clear_error(error_out);
    if request.is_null() || out_result.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let map_path = read_cstr(map_path)?;
        let (req, no_go) = unpack_run_request(&*request)?;
        match run_plan_once(Path::new(map_path), &req, no_go, || {
            cancel.is_some_and(|f| f(cancel_context) != 0)
        }) {
            Ok(plan_res) => {
                write_plan_result(plan_res, &mut *out_result)?;
                Ok(0)
            }
            Err(err) => {
                set_error(error_out, &err.0);
                Err(session_err_code(&err))
            }
        }
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => {
            set_error(error_out, "panic in lt_mls_run_plan_once");
            -4
        }
    }
}

#[no_mangle]
/// # Safety
///
/// `result` must be null or initialized by `lt_mls_session_run`/`lt_mls_run_plan_once`
/// (or zero-initialized) and must not be freed twice.
pub unsafe extern "C" fn lt_mls_session_free_plan_result(result: *mut LtMlsSessionPlanResult) {
    if result.is_null() {
        return;
    }
    let result = &mut *result;
    if !result.poses_ptr.is_null() {
        let _ = Vec::from_raw_parts(
            result.poses_ptr,
            result.poses_len as usize,
            result.poses_cap as usize,
        );
    }
    if !result.failure_reason.is_null() {
        drop(CString::from_raw(result.failure_reason));
    }
    if !result.rust_failure.is_null() {
        drop(CString::from_raw(result.rust_failure));
    }
    *result = LtMlsSessionPlanResult::default();
}

#[no_mangle]
/// # Safety
///
/// `projection` must be null or initialized by `lt_mls_session_project` (or
/// zero-initialized) and must not be freed twice.
pub unsafe extern "C" fn lt_mls_session_free_projection(
    projection: *mut LtMlsSessionProjection,
) {
    if projection.is_null() {
        return;
    }
    let projection = &mut *projection;
    if !projection.cells_ptr.is_null() {
        let _ = Vec::from_raw_parts(
            projection.cells_ptr,
            projection.cells_len as usize,
            projection.cells_cap as usize,
        );
    }
    if !projection.reason.is_null() {
        drop(CString::from_raw(projection.reason));
    }
    *projection = LtMlsSessionProjection::default();
}

#[no_mangle]
/// # Safety
///
/// `str_ptr` must be null or a string allocated by `error_out` of a session FFI call.
pub unsafe extern "C" fn lt_mls_free_string(str_ptr: *mut c_char) {
    if !str_ptr.is_null() {
        drop(CString::from_raw(str_ptr));
    }
}
