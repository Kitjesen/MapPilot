//! C ABI boundary for `lingtu_recording_core_rs`.
//!
//! All `extern "C"` entry points catch panics, validate pointers/lengths once at
//! the boundary, and never unwind across FFI.

use std::cell::RefCell;
use std::ffi::{c_char, c_void, CStr, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::{Path, PathBuf};
use std::ptr;
use std::slice;
use std::time::Duration;

use crate::camera_recording::{
    camera_index_path, camera_segment_index_json, extract_camera_window,
    read_camera_segment_index, record_camera_segments, resolve_camera_segment_path,
    validate_camera_recorder_config, verify_camera_segments, CameraFrame, CameraFrameSource,
    CameraRecordingOptions, CameraSegment, CameraSegmentEncoder, CameraStreamDescription,
    CameraVerificationIssue,
};
use crate::inspection_timeline::{
    verify_inspection_task_timeline, DriverControlFact, FinalOutputFact, InspectionTaskEventFact,
    InspectionTimelineReport,
};
use crate::mcap_session::{read_text_file, ChannelDefinition, McapSessionWriter};
use crate::path_util::{RecError, RecResult};
use crate::recording_catalog::{
    inspect_recording_catalog, read_recording_manifest, recording_state_is_active,
    recording_state_is_terminal, RecordingCatalogSnapshot, RecordingManifestSnapshot,
};
use crate::recording_core::{
    dds_recording_plan, is_sensor_replay_topic, recording_executable_path, replay_offset_ns,
    resolve_recording_idl, validate_replay_domain, BoundedMessageQueue, DdsRecordingPlan,
    QueueAccounting, RecordedMessage,
};
use crate::recording_manager::{
    recording_state_from_i32, recording_state_name, DefaultStorageProbe, RecordingChildSpec,
    RecordingChildStatus, RecordingContext, RecordingManager, RecordingProcess,
    RecordingProcessFactory, RecordingProcessSnapshot, RecordingProcessSpec, RecordingSpec,
    RecordingStatus, RecordingStorageProbe,
};

pub const LT_RECORDING_CORE_ABI_VERSION: u32 = 1;

pub const LT_REC_OK: i32 = 0;
pub const LT_REC_ERR_NULL_PTR: i32 = -1;
pub const LT_REC_ERR_INVALID_ARG: i32 = -2;
pub const LT_REC_ERR_LOGIC: i32 = -3;
pub const LT_REC_ERR_RUNTIME: i32 = -4;
pub const LT_REC_ERR_CATALOG: i32 = -5;
pub const LT_REC_ERR_PANIC: i32 = -255;

thread_local! {
    static LAST_ERROR: RefCell<CString> = RefCell::new(CString::new("").unwrap());
    static LAST_ERROR_CODE: RefCell<CString> = RefCell::new(CString::new("").unwrap());
}

fn set_last_error(message: &str, code: &str) {
    let clean_msg = message.replace('\0', " ");
    let clean_code = code.replace('\0', " ");
    LAST_ERROR.with(|slot| {
        *slot.borrow_mut() = CString::new(clean_msg).unwrap_or_else(|_| CString::new("").unwrap());
    });
    LAST_ERROR_CODE.with(|slot| {
        *slot.borrow_mut() = CString::new(clean_code).unwrap_or_else(|_| CString::new("").unwrap());
    });
}

fn clear_last_error() {
    set_last_error("", "");
}

fn store_rec_error(err: &RecError) -> i32 {
    match err {
        RecError::InvalidArg(m) => {
            set_last_error(m, "");
            LT_REC_ERR_INVALID_ARG
        }
        RecError::Logic(m) => {
            set_last_error(m, "");
            LT_REC_ERR_LOGIC
        }
        RecError::Runtime(m) => {
            set_last_error(m, "");
            LT_REC_ERR_RUNTIME
        }
        RecError::Catalog { code, message } => {
            set_last_error(message, code);
            LT_REC_ERR_CATALOG
        }
    }
}

fn catch_i32<F: FnOnce() -> i32>(f: F) -> i32 {
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(rc) => rc,
        Err(_) => {
            set_last_error("Rust panic crossed recording_core FFI boundary", "");
            LT_REC_ERR_PANIC
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecStrView {
    pub data: *const c_char,
    pub len: usize,
}

impl LtRecStrView {
    const fn empty() -> Self {
        Self {
            data: ptr::null(),
            len: 0,
        }
    }

    fn from_str(s: &str) -> Self {
        if s.is_empty() {
            Self::empty()
        } else {
            Self {
                data: s.as_ptr() as *const c_char,
                len: s.len(),
            }
        }
    }

    unsafe fn to_str<'a>(self) -> Result<&'a str, RecError> {
        if self.len == 0 {
            return Ok("");
        }
        if self.data.is_null() {
            return Err(RecError::invalid_arg("null string pointer with non-zero length"));
        }
        let bytes = slice::from_raw_parts(self.data as *const u8, self.len);
        std::str::from_utf8(bytes)
            .map_err(|_| RecError::invalid_arg("invalid UTF-8 string across FFI"))
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecBytesView {
    pub data: *const u8,
    pub len: usize,
}

impl LtRecBytesView {
    const fn empty() -> Self {
        Self {
            data: ptr::null(),
            len: 0,
        }
    }

    fn from_slice(s: &[u8]) -> Self {
        if s.is_empty() {
            Self::empty()
        } else {
            Self {
                data: s.as_ptr(),
                len: s.len(),
            }
        }
    }

    unsafe fn to_slice<'a>(self) -> Result<&'a [u8], RecError> {
        if self.len == 0 {
            return Ok(&[]);
        }
        if self.data.is_null() {
            return Err(RecError::invalid_arg("null byte pointer with non-zero length"));
        }
        Ok(slice::from_raw_parts(self.data, self.len))
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecBuf {
    pub data: *mut c_char,
    pub len: usize,
}

impl LtRecBuf {
    const fn empty() -> Self {
        Self {
            data: ptr::null_mut(),
            len: 0,
        }
    }

    fn from_string(value: String) -> Self {
        if value.is_empty() {
            return Self::empty();
        }
        let boxed: Box<[u8]> = value.into_bytes().into_boxed_slice();
        let len = boxed.len();
        let data = Box::into_raw(boxed) as *mut c_char;
        Self { data, len }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecQueueAccounting {
    pub capacity_bytes: usize,
    pub queued_bytes: usize,
    pub high_watermark_bytes: usize,
    pub dropped_messages: u64,
    pub closed: u8,
    pub _pad: [u8; 7],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecChannelDefView {
    pub canonical_topic: LtRecStrView,
    pub wire_topic: LtRecStrView,
    pub idl_type: LtRecStrView,
    pub qos_profile: LtRecStrView,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecMessageView {
    pub wire_topic: LtRecStrView,
    pub log_time_ns: u64,
    pub publish_time_ns: u64,
    pub sequence: u32,
    pub _pad: u32,
    pub payload: LtRecBytesView,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecInspectionEventView {
    pub observed_time_ns: u64,
    pub boot_id: LtRecStrView,
    pub event_sequence: u64,
    pub kind: i32,
    pub _pad0: u32,
    pub task_id: LtRecStrView,
    pub request_id: LtRecStrView,
    pub map_id: LtRecStrView,
    pub map_content_epoch: i64,
    pub route_id: LtRecStrView,
    pub route_revision: u64,
    pub state: i32,
    pub point_index: u32,
    pub point_count: u32,
    pub loop_index: u32,
    pub retry_count: u32,
    pub _pad1: u32,
    pub action: LtRecStrView,
    pub action_request_id: LtRecStrView,
    pub evidence_id: LtRecStrView,
    pub reason: LtRecStrView,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecFinalOutputView {
    pub observed_time_ns: u64,
    pub output_sequence: u64,
    pub linear_x: f64,
    pub linear_y: f64,
    pub linear_z: f64,
    pub angular_x: f64,
    pub angular_y: f64,
    pub angular_z: f64,
    pub producer_boot_id: LtRecStrView,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecDriverControlView {
    pub observed_time_ns: u64,
    pub zero_output: u8,
    pub _pad: [u8; 7],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecManifestView {
    pub session_directory: LtRecStrView,
    pub manifest_json: LtRecStrView,
    pub session_id: LtRecStrView,
    pub state: LtRecStrView,
    pub manager_process_id: i64,
    pub modified_unix_secs: i64,
    pub modified_subsec_nanos: u32,
    pub _pad: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecCameraFrameView {
    pub sequence: u64,
    pub timestamp_ns: u64,
    pub width: u32,
    pub height: u32,
    pub stride: u32,
    pub _pad: u32,
    pub encoding: LtRecStrView,
    pub frame_id: LtRecStrView,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub depth_scale: f64,
    pub dist_k1: f64,
    pub dist_k2: f64,
    pub dist_p1: f64,
    pub dist_p2: f64,
    pub dist_k3: f64,
    pub payload: LtRecBytesView,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecCameraStreamDescView {
    pub width: u32,
    pub height: u32,
    pub stride: u32,
    pub _pad: u32,
    pub encoding: LtRecStrView,
    pub frame_id: LtRecStrView,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub depth_scale: f64,
    pub dist_k1: f64,
    pub dist_k2: f64,
    pub dist_p1: f64,
    pub dist_p2: f64,
    pub dist_k3: f64,
    pub nominal_fps: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecCameraSegmentView {
    pub index: u32,
    pub width: u32,
    pub height: u32,
    pub crc32: u32,
    pub camera_id: LtRecStrView,
    pub relative_path: LtRecStrView,
    pub codec: LtRecStrView,
    pub source_encoding: LtRecStrView,
    pub start_time_ns: u64,
    pub end_time_ns: u64,
    pub first_sequence: u64,
    pub last_sequence: u64,
    pub frame_count: u64,
    pub dropped_frames: u64,
    pub byte_size: u64,
    pub frame_id: LtRecStrView,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub depth_scale: f64,
    pub dist_k1: f64,
    pub dist_k2: f64,
    pub dist_p1: f64,
    pub dist_p2: f64,
    pub dist_k3: f64,
    pub nominal_fps: f64,
    pub frame_timestamps_ns: *const u64,
    pub frame_timestamps_count: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecCameraRecordingOptionsView {
    pub session_directory: LtRecStrView,
    pub camera_id: LtRecStrView,
    pub segment_duration_ns: u64,
    pub nominal_fps: f64,
}

pub type LtRecCameraNextFrameFn = Option<
    unsafe extern "C" fn(*mut c_void, *mut LtRecCameraFrameView, *mut c_char, usize) -> i32,
>;
pub type LtRecCameraEncoderBeginFn = Option<
    unsafe extern "C" fn(
        *mut c_void,
        LtRecStrView,
        *const LtRecCameraStreamDescView,
        *mut c_char,
        usize,
    ) -> i32,
>;
pub type LtRecCameraEncoderWriteFn = Option<
    unsafe extern "C" fn(*mut c_void, *const LtRecCameraFrameView, *mut c_char, usize) -> i32,
>;
pub type LtRecCameraEncoderFinishFn =
    Option<unsafe extern "C" fn(*mut c_void, *mut c_char, usize) -> i32>;
pub type LtRecCameraEncoderAbortFn = Option<unsafe extern "C" fn(*mut c_void)>;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtRecCameraCallbacks {
    pub source_ctx: *mut c_void,
    pub next_frame: LtRecCameraNextFrameFn,
    pub encoder_ctx: *mut c_void,
    pub codec: LtRecStrView,
    pub container_extension: LtRecStrView,
    pub begin: LtRecCameraEncoderBeginFn,
    pub write: LtRecCameraEncoderWriteFn,
    pub finish: LtRecCameraEncoderFinishFn,
    pub abort: LtRecCameraEncoderAbortFn,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecContextView {
    pub product: LtRecStrView,
    pub product_session_id: LtRecStrView,
    pub robot_id: LtRecStrView,
    pub task_id: LtRecStrView,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecChildSpecView {
    pub name: LtRecStrView,
    pub argv: *const LtRecStrView,
    pub argv_count: usize,
    pub required: u8,
    pub _pad: [u8; 7],
    pub artifacts: *const LtRecStrView,
    pub artifacts_count: usize,
    pub selected_topics: *const LtRecStrView,
    pub selected_topics_count: usize,
    pub required_topics: *const LtRecStrView,
    pub required_topics_count: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecSpecView {
    pub session_directory: LtRecStrView,
    pub session_id: LtRecStrView,
    pub context: LtRecContextView,
    pub minimum_free_bytes: u64,
    pub children: *const LtRecChildSpecView,
    pub children_count: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecProcessSpecView {
    pub name: LtRecStrView,
    pub argv: *const LtRecStrView,
    pub argv_count: usize,
    pub working_directory: LtRecStrView,
    pub stdout_log: LtRecStrView,
    pub stderr_log: LtRecStrView,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtRecProcessSnapshot {
    pub process_id: i64,
    pub running: u8,
    pub has_exit_code: u8,
    pub _pad: [u8; 2],
    pub exit_code: i32,
}

pub type LtRecProcessStartFn = Option<
    unsafe extern "C" fn(
        *mut c_void,
        *const LtRecProcessSpecView,
        *mut *mut c_void,
        *mut c_char,
        usize,
    ) -> i32,
>;
pub type LtRecProcessSnapshotFn = Option<
    unsafe extern "C" fn(*mut c_void, *mut LtRecProcessSnapshot, *mut c_char, usize) -> i32,
>;
pub type LtRecProcessRequestStopFn =
    Option<unsafe extern "C" fn(*mut c_void, *mut c_char, usize) -> i32>;
pub type LtRecProcessWaitFn =
    Option<unsafe extern "C" fn(*mut c_void, i64, *mut i32, *mut c_char, usize) -> i32>;
pub type LtRecProcessDestroyFn = Option<unsafe extern "C" fn(*mut c_void)>;
pub type LtRecStorageProbeFn = Option<
    unsafe extern "C" fn(*mut c_void, LtRecStrView, *mut u64, *mut c_char, usize) -> i32,
>;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtRecManagerCallbacks {
    pub factory_ctx: *mut c_void,
    pub start: LtRecProcessStartFn,
    pub snapshot: LtRecProcessSnapshotFn,
    pub request_stop: LtRecProcessRequestStopFn,
    pub wait: LtRecProcessWaitFn,
    pub destroy: LtRecProcessDestroyFn,
    pub storage_probe_ctx: *mut c_void,
    pub storage_probe: LtRecStorageProbeFn,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecChildStatusView {
    pub name: LtRecStrView,
    pub required: u8,
    pub running: u8,
    pub has_exit_code: u8,
    pub _pad: u8,
    pub exit_code: i32,
    pub process_id: i64,
    pub stdout_log: LtRecStrView,
    pub stderr_log: LtRecStrView,
    pub argv_count: usize,
    pub artifacts_count: usize,
    pub selected_topics_count: usize,
    pub required_topics_count: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtRecStatusView {
    pub session_id: LtRecStrView,
    pub session_directory: LtRecStrView,
    pub context: LtRecContextView,
    pub manager_process_id: i64,
    pub state: i32,
    pub _pad: u32,
    pub created_at_unix_ns: u64,
    pub started_at_unix_ns: u64,
    pub ended_at_unix_ns: u64,
    pub minimum_free_bytes: u64,
    pub available_bytes_at_start: u64,
    pub children_count: usize,
    pub error: LtRecStrView,
}

// ============================================================================
// Opaque Handles
// ============================================================================

pub struct LtRecQueueHandle(BoundedMessageQueue);
pub struct LtRecDdsPlanHandle(DdsRecordingPlan);

pub struct LtRecMcapSessionHandle {
    writer: McapSessionWriter,
    final_path_utf8: String,
    temporary_path_utf8: String,
}

pub struct LtRecTimelineReportHandle(InspectionTimelineReport);

struct ManifestBacking {
    session_dir_utf8: String,
    inner: RecordingManifestSnapshot,
}

impl ManifestBacking {
    fn from_snapshot(s: RecordingManifestSnapshot) -> Self {
        let session_dir_utf8 = s.session_directory.to_string_lossy().into_owned();
        Self {
            session_dir_utf8,
            inner: s,
        }
    }

    fn as_view(&self) -> LtRecManifestView {
        LtRecManifestView {
            session_directory: LtRecStrView::from_str(&self.session_dir_utf8),
            manifest_json: LtRecStrView::from_str(&self.inner.manifest_json),
            session_id: LtRecStrView::from_str(&self.inner.session_id),
            state: LtRecStrView::from_str(&self.inner.state),
            manager_process_id: self.inner.manager_process_id,
            modified_unix_secs: self.inner.modified_unix_secs,
            modified_subsec_nanos: self.inner.modified_subsec_nanos,
            _pad: 0,
        }
    }
}

pub struct LtRecManifestHandle(ManifestBacking);

pub struct LtRecCatalogHandle {
    root_utf8: String,
    sessions: Vec<ManifestBacking>,
    selected: Option<ManifestBacking>,
    selected_size_bytes: u64,
    selected_size_truncated: bool,
    disk_free_bytes: u64,
    disk_total_bytes: u64,
}

impl LtRecCatalogHandle {
    fn from_snapshot(snap: RecordingCatalogSnapshot) -> Self {
        Self {
            root_utf8: snap.root.to_string_lossy().into_owned(),
            sessions: snap
                .sessions
                .into_iter()
                .map(ManifestBacking::from_snapshot)
                .collect(),
            selected: snap.selected.map(ManifestBacking::from_snapshot),
            selected_size_bytes: snap.selected_size_bytes,
            selected_size_truncated: snap.selected_size_truncated,
            disk_free_bytes: snap.disk_free_bytes,
            disk_total_bytes: snap.disk_total_bytes,
        }
    }
}

pub struct LtRecCameraSegmentListHandle(Vec<CameraSegment>);

pub struct LtRecCameraIssueListHandle {
    items: Vec<(String, String)>,
}

impl LtRecCameraIssueListHandle {
    fn from_issues(issues: Vec<CameraVerificationIssue>) -> Self {
        Self {
            items: issues
                .into_iter()
                .map(|i| (i.path.to_string_lossy().into_owned(), i.message))
                .collect(),
        }
    }
}

pub struct LtRecPathListHandle(Vec<String>);

struct ChildStatusBacking {
    inner: RecordingChildStatus,
    stdout_utf8: String,
    stderr_utf8: String,
    artifacts_utf8: Vec<String>,
}

impl ChildStatusBacking {
    fn from_status(c: RecordingChildStatus) -> Self {
        let stdout_utf8 = c.stdout_log.to_string_lossy().into_owned();
        let stderr_utf8 = c.stderr_log.to_string_lossy().into_owned();
        let artifacts_utf8 = c
            .artifacts
            .iter()
            .map(|p| p.to_string_lossy().into_owned())
            .collect();
        Self {
            inner: c,
            stdout_utf8,
            stderr_utf8,
            artifacts_utf8,
        }
    }
}

pub struct LtRecStatusHandle {
    session_dir_utf8: String,
    inner: RecordingStatus,
    children: Vec<ChildStatusBacking>,
}

impl LtRecStatusHandle {
    fn from_status(s: RecordingStatus) -> Self {
        let session_dir_utf8 = s.session_directory.to_string_lossy().into_owned();
        let children = s
            .children
            .iter()
            .cloned()
            .map(ChildStatusBacking::from_status)
            .collect();
        Self {
            session_dir_utf8,
            inner: s,
            children,
        }
    }
}

fn callback_error_from_buf(rc: i32, err_buf: &[c_char]) -> RecError {
    let msg = unsafe { CStr::from_ptr(err_buf.as_ptr()) }
        .to_string_lossy()
        .into_owned();
    let msg = if msg.is_empty() {
        format!("callback failed with status {rc}")
    } else {
        msg
    };
    match rc {
        LT_REC_ERR_INVALID_ARG => RecError::invalid_arg(msg),
        LT_REC_ERR_LOGIC => RecError::logic(msg),
        _ => RecError::runtime(msg),
    }
}

struct FfiProcess {
    handle: *mut c_void,
    snapshot_fn: unsafe extern "C" fn(*mut c_void, *mut LtRecProcessSnapshot, *mut c_char, usize) -> i32,
    request_stop_fn: unsafe extern "C" fn(*mut c_void, *mut c_char, usize) -> i32,
    wait_fn: unsafe extern "C" fn(*mut c_void, i64, *mut i32, *mut c_char, usize) -> i32,
    destroy_fn: unsafe extern "C" fn(*mut c_void),
}

impl RecordingProcess for FfiProcess {
    fn snapshot(&mut self) -> RecResult<RecordingProcessSnapshot> {
        let mut out = LtRecProcessSnapshot::default();
        let mut err_buf = [0 as c_char; 512];
        let rc = unsafe { (self.snapshot_fn)(self.handle, &mut out, err_buf.as_mut_ptr(), err_buf.len()) };
        if rc != LT_REC_OK {
            return Err(callback_error_from_buf(rc, &err_buf));
        }
        Ok(RecordingProcessSnapshot {
            process_id: out.process_id,
            running: out.running != 0,
            exit_code: if out.has_exit_code != 0 {
                Some(out.exit_code)
            } else {
                None
            },
        })
    }

    fn request_stop(&mut self) -> RecResult<()> {
        let mut err_buf = [0 as c_char; 512];
        let rc = unsafe { (self.request_stop_fn)(self.handle, err_buf.as_mut_ptr(), err_buf.len()) };
        if rc != LT_REC_OK {
            return Err(callback_error_from_buf(rc, &err_buf));
        }
        Ok(())
    }

    fn wait(&mut self, timeout: Duration) -> RecResult<i32> {
        let mut exit_code: i32 = 0;
        let mut err_buf = [0 as c_char; 512];
        let timeout_ms = timeout.as_millis().min(i64::MAX as u128) as i64;
        let rc = unsafe {
            (self.wait_fn)(
                self.handle,
                timeout_ms,
                &mut exit_code,
                err_buf.as_mut_ptr(),
                err_buf.len(),
            )
        };
        if rc != LT_REC_OK {
            return Err(callback_error_from_buf(rc, &err_buf));
        }
        Ok(exit_code)
    }
}

impl Drop for FfiProcess {
    fn drop(&mut self) {
        if !self.handle.is_null() {
            unsafe { (self.destroy_fn)(self.handle) };
            self.handle = ptr::null_mut();
        }
    }
}

struct FfiProcessFactory {
    callbacks: LtRecManagerCallbacks,
}

impl RecordingProcessFactory for FfiProcessFactory {
    fn start(&mut self, spec: &RecordingProcessSpec) -> RecResult<Box<dyn RecordingProcess>> {
        let start_fn = self
            .callbacks
            .start
            .ok_or_else(|| RecError::invalid_arg("process factory start callback is null"))?;
        let snapshot_fn = self
            .callbacks
            .snapshot
            .ok_or_else(|| RecError::invalid_arg("process snapshot callback is null"))?;
        let request_stop_fn = self
            .callbacks
            .request_stop
            .ok_or_else(|| RecError::invalid_arg("process request_stop callback is null"))?;
        let wait_fn = self
            .callbacks
            .wait
            .ok_or_else(|| RecError::invalid_arg("process wait callback is null"))?;
        let destroy_fn = self
            .callbacks
            .destroy
            .ok_or_else(|| RecError::invalid_arg("process destroy callback is null"))?;

        let argv_views: Vec<LtRecStrView> =
            spec.argv.iter().map(|a| LtRecStrView::from_str(a)).collect();
        let working_dir = spec.working_directory.to_string_lossy().into_owned();
        let stdout_log = spec.stdout_log.to_string_lossy().into_owned();
        let stderr_log = spec.stderr_log.to_string_lossy().into_owned();
        let spec_view = LtRecProcessSpecView {
            name: LtRecStrView::from_str(&spec.name),
            argv: if argv_views.is_empty() {
                ptr::null()
            } else {
                argv_views.as_ptr()
            },
            argv_count: argv_views.len(),
            working_directory: LtRecStrView::from_str(&working_dir),
            stdout_log: LtRecStrView::from_str(&stdout_log),
            stderr_log: LtRecStrView::from_str(&stderr_log),
        };

        let mut proc_ptr: *mut c_void = ptr::null_mut();
        let mut err_buf = [0 as c_char; 512];
        let rc = unsafe {
            start_fn(
                self.callbacks.factory_ctx,
                &spec_view,
                &mut proc_ptr,
                err_buf.as_mut_ptr(),
                err_buf.len(),
            )
        };
        if rc != LT_REC_OK {
            return Err(callback_error_from_buf(rc, &err_buf));
        }
        if proc_ptr.is_null() {
            return Err(RecError::runtime(
                "recording process factory returned an empty process",
            ));
        }
        Ok(Box::new(FfiProcess {
            handle: proc_ptr,
            snapshot_fn,
            request_stop_fn,
            wait_fn,
            destroy_fn,
        }))
    }
}

struct FfiStorageProbe {
    ctx: *mut c_void,
    probe: LtRecStorageProbeFn,
}

impl RecordingStorageProbe for FfiStorageProbe {
    fn available_bytes(&mut self, directory: &Path) -> RecResult<u64> {
        let Some(probe_fn) = self.probe else {
            return DefaultStorageProbe.available_bytes(directory);
        };
        let dir_str = directory.to_string_lossy().into_owned();
        let mut avail: u64 = 0;
        let mut err_buf = [0 as c_char; 512];
        let rc = unsafe {
            probe_fn(
                self.ctx,
                LtRecStrView::from_str(&dir_str),
                &mut avail,
                err_buf.as_mut_ptr(),
                err_buf.len(),
            )
        };
        if rc != LT_REC_OK {
            return Err(callback_error_from_buf(rc, &err_buf));
        }
        Ok(avail)
    }
}

pub struct LtRecManagerHandle(RecordingManager<FfiProcessFactory, FfiStorageProbe>);

// ============================================================================
// ABI Probes, Diagnostics & Buffers
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_rec_core_abi_version() -> u32 {
    LT_RECORDING_CORE_ABI_VERSION
}

#[no_mangle]
pub extern "C" fn lt_rec_last_error() -> *const c_char {
    LAST_ERROR.with(|slot| slot.borrow().as_ptr())
}

#[no_mangle]
pub extern "C" fn lt_rec_last_error_code() -> *const c_char {
    LAST_ERROR_CODE.with(|slot| slot.borrow().as_ptr())
}

#[no_mangle]
pub extern "C" fn lt_rec_buf_free(buf: LtRecBuf) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !buf.data.is_null() && buf.len > 0 {
            unsafe {
                let slice_ptr = ptr::slice_from_raw_parts_mut(buf.data as *mut u8, buf.len);
                let _ = Box::from_raw(slice_ptr);
            }
        }
    }));
}

#[no_mangle]
pub extern "C" fn lt_rec_queue_accounting_size() -> usize {
    std::mem::size_of::<LtRecQueueAccounting>()
}

#[no_mangle]
pub extern "C" fn lt_rec_channel_def_view_size() -> usize {
    std::mem::size_of::<LtRecChannelDefView>()
}

#[no_mangle]
pub extern "C" fn lt_rec_message_view_size() -> usize {
    std::mem::size_of::<LtRecMessageView>()
}

#[no_mangle]
pub extern "C" fn lt_rec_inspection_event_view_size() -> usize {
    std::mem::size_of::<LtRecInspectionEventView>()
}

#[no_mangle]
pub extern "C" fn lt_rec_final_output_view_size() -> usize {
    std::mem::size_of::<LtRecFinalOutputView>()
}

#[no_mangle]
pub extern "C" fn lt_rec_driver_control_view_size() -> usize {
    std::mem::size_of::<LtRecDriverControlView>()
}

#[no_mangle]
pub extern "C" fn lt_rec_manifest_view_size() -> usize {
    std::mem::size_of::<LtRecManifestView>()
}

#[no_mangle]
pub extern "C" fn lt_rec_camera_frame_view_size() -> usize {
    std::mem::size_of::<LtRecCameraFrameView>()
}

#[no_mangle]
pub extern "C" fn lt_rec_camera_stream_desc_view_size() -> usize {
    std::mem::size_of::<LtRecCameraStreamDescView>()
}

#[no_mangle]
pub extern "C" fn lt_rec_camera_segment_view_size() -> usize {
    std::mem::size_of::<LtRecCameraSegmentView>()
}

#[no_mangle]
pub extern "C" fn lt_rec_spec_view_size() -> usize {
    std::mem::size_of::<LtRecSpecView>()
}

#[no_mangle]
pub extern "C" fn lt_rec_status_view_size() -> usize {
    std::mem::size_of::<LtRecStatusView>()
}

// ============================================================================
// Recording Core FFI
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_rec_queue_validate_capacity(capacity_bytes: usize) -> i32 {
    catch_i32(|| match QueueAccounting::new(capacity_bytes) {
        Ok(_) => {
            clear_last_error();
            LT_REC_OK
        }
        Err(err) => store_rec_error(&err),
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_queue_accounting_try_admit(
    accounting: *mut LtRecQueueAccounting,
    payload_bytes: usize,
) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if accounting.is_null() {
            return 0;
        }
        let acc = unsafe { &mut *accounting };
        let mut state = QueueAccounting {
            capacity_bytes: acc.capacity_bytes,
            queued_bytes: acc.queued_bytes,
            high_watermark_bytes: acc.high_watermark_bytes,
            dropped_messages: acc.dropped_messages,
            closed: acc.closed != 0,
        };
        let ok = state.try_admit(payload_bytes);
        acc.queued_bytes = state.queued_bytes;
        acc.high_watermark_bytes = state.high_watermark_bytes;
        acc.dropped_messages = state.dropped_messages;
        if ok { 1 } else { 0 }
    }));
    result.unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn lt_rec_queue_accounting_release(
    accounting: *mut LtRecQueueAccounting,
    payload_bytes: usize,
) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if accounting.is_null() {
            return;
        }
        let acc = unsafe { &mut *accounting };
        let mut state = QueueAccounting {
            capacity_bytes: acc.capacity_bytes,
            queued_bytes: acc.queued_bytes,
            high_watermark_bytes: acc.high_watermark_bytes,
            dropped_messages: acc.dropped_messages,
            closed: acc.closed != 0,
        };
        state.release(payload_bytes);
        acc.queued_bytes = state.queued_bytes;
    }));
}

#[no_mangle]
pub extern "C" fn lt_rec_queue_create(capacity_bytes: usize) -> *mut LtRecQueueHandle {
    match catch_unwind(AssertUnwindSafe(|| match BoundedMessageQueue::new(capacity_bytes) {
        Ok(q) => {
            clear_last_error();
            Box::into_raw(Box::new(LtRecQueueHandle(q)))
        }
        Err(err) => {
            store_rec_error(&err);
            ptr::null_mut()
        }
    })) {
        Ok(p) => p,
        Err(_) => ptr::null_mut(),
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_queue_destroy(handle: *mut LtRecQueueHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            unsafe {
                let _ = Box::from_raw(handle);
            }
        }
    }));
}

#[no_mangle]
pub extern "C" fn lt_rec_queue_try_push(
    handle: *mut LtRecQueueHandle,
    msg: *const LtRecMessageView,
) -> u8 {
    catch_unwind(AssertUnwindSafe(|| {
        if handle.is_null() || msg.is_null() {
            return 0;
        }
        let queue = unsafe { &(*handle).0 };
        let view = unsafe { &*msg };
        let Ok(wire_topic) = (unsafe { view.wire_topic.to_str() }) else {
            return 0;
        };
        let Ok(payload) = (unsafe { view.payload.to_slice() }) else {
            return 0;
        };
        let ok = queue.try_push(RecordedMessage {
            wire_topic: wire_topic.to_string(),
            log_time_ns: view.log_time_ns,
            publish_time_ns: view.publish_time_ns,
            sequence: view.sequence,
            payload: payload.to_vec(),
        });
        if ok { 1 } else { 0 }
    }))
    .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn lt_rec_queue_close(handle: *mut LtRecQueueHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            unsafe { (*handle).0.close() };
        }
    }));
}

#[no_mangle]
pub extern "C" fn lt_rec_queue_dropped_messages(handle: *const LtRecQueueHandle) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        if handle.is_null() {
            0
        } else {
            unsafe { (*handle).0.dropped_messages() }
        }
    }))
    .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn lt_rec_queue_high_watermark_bytes(handle: *const LtRecQueueHandle) -> usize {
    catch_unwind(AssertUnwindSafe(|| {
        if handle.is_null() {
            0
        } else {
            unsafe { (*handle).0.high_watermark_bytes() }
        }
    }))
    .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn lt_rec_queue_queued_bytes(handle: *const LtRecQueueHandle) -> usize {
    catch_unwind(AssertUnwindSafe(|| {
        if handle.is_null() {
            0
        } else {
            unsafe { (*handle).0.queued_bytes() }
        }
    }))
    .unwrap_or(0)
}

unsafe fn read_str_views(ptr: *const LtRecStrView, count: usize) -> RecResult<Vec<String>> {
    if count == 0 {
        return Ok(Vec::new());
    }
    if ptr.is_null() {
        return Err(RecError::invalid_arg("null string view array with non-zero count"));
    }
    let slice = slice::from_raw_parts(ptr, count);
    let mut out = Vec::with_capacity(count);
    for view in slice {
        out.push(view.to_str()?.to_string());
    }
    Ok(out)
}

#[no_mangle]
pub extern "C" fn lt_rec_dds_recording_plan(
    preset: LtRecStrView,
    explicit_topics: *const LtRecStrView,
    explicit_topics_count: usize,
    out: *mut *mut LtRecDdsPlanHandle,
) -> i32 {
    catch_i32(|| {
        if out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let res = (|| -> RecResult<DdsRecordingPlan> {
            let preset_str = unsafe { preset.to_str()? };
            let explicit = unsafe { read_str_views(explicit_topics, explicit_topics_count)? };
            dds_recording_plan(preset_str, &explicit)
        })();
        match res {
            Ok(plan) => {
                clear_last_error();
                unsafe {
                    *out = Box::into_raw(Box::new(LtRecDdsPlanHandle(plan)));
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_dds_plan_selected_count(handle: *const LtRecDdsPlanHandle) -> usize {
    if handle.is_null() {
        0
    } else {
        unsafe { (*handle).0.selected_topics.len() }
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_dds_plan_selected_at(
    handle: *const LtRecDdsPlanHandle,
    index: usize,
) -> LtRecStrView {
    if handle.is_null() {
        return LtRecStrView::empty();
    }
    let topics = unsafe { &(*handle).0.selected_topics };
    topics
        .get(index)
        .map(|s| LtRecStrView::from_str(s))
        .unwrap_or_else(LtRecStrView::empty)
}

#[no_mangle]
pub extern "C" fn lt_rec_dds_plan_required_count(handle: *const LtRecDdsPlanHandle) -> usize {
    if handle.is_null() {
        0
    } else {
        unsafe { (*handle).0.required_topics.len() }
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_dds_plan_required_at(
    handle: *const LtRecDdsPlanHandle,
    index: usize,
) -> LtRecStrView {
    if handle.is_null() {
        return LtRecStrView::empty();
    }
    let topics = unsafe { &(*handle).0.required_topics };
    topics
        .get(index)
        .map(|s| LtRecStrView::from_str(s))
        .unwrap_or_else(LtRecStrView::empty)
}

#[no_mangle]
pub extern "C" fn lt_rec_dds_plan_destroy(handle: *mut LtRecDdsPlanHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            unsafe {
                let _ = Box::from_raw(handle);
            }
        }
    }));
}

#[no_mangle]
pub extern "C" fn lt_rec_executable_path(invocation: LtRecStrView, out: *mut LtRecBuf) -> i32 {
    catch_i32(|| {
        if out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let res = (|| -> RecResult<PathBuf> {
            let inv = unsafe { invocation.to_str()? };
            recording_executable_path(Path::new(inv))
        })();
        match res {
            Ok(path) => {
                clear_last_error();
                unsafe {
                    *out = LtRecBuf::from_string(path.to_string_lossy().into_owned());
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_resolve_idl(
    executable_path: LtRecStrView,
    compile_time_fallback: LtRecStrView,
    out: *mut LtRecBuf,
) -> i32 {
    catch_i32(|| {
        if out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let res = (|| -> RecResult<PathBuf> {
            let exe = unsafe { executable_path.to_str()? };
            let fallback = unsafe { compile_time_fallback.to_str()? };
            resolve_recording_idl(Path::new(exe), Path::new(fallback))
        })();
        match res {
            Ok(path) => {
                clear_last_error();
                unsafe {
                    *out = LtRecBuf::from_string(path.to_string_lossy().into_owned());
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_is_sensor_replay_topic(topic: LtRecStrView) -> u8 {
    catch_unwind(AssertUnwindSafe(|| {
        let Ok(t) = (unsafe { topic.to_str() }) else {
            return 0;
        };
        if is_sensor_replay_topic(t) { 1 } else { 0 }
    }))
    .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn lt_rec_validate_replay_domain(
    domain_id: i32,
    allow_live_domain: u8,
) -> LtRecBuf {
    catch_unwind(AssertUnwindSafe(|| {
        LtRecBuf::from_string(validate_replay_domain(domain_id, allow_live_domain != 0))
    }))
    .unwrap_or_else(|_| LtRecBuf::empty())
}

#[no_mangle]
pub extern "C" fn lt_rec_replay_offset_ns(
    base_log_time_ns: u64,
    message_log_time_ns: u64,
    rate: f64,
    out: *mut u64,
) -> i32 {
    catch_i32(|| {
        if out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        match replay_offset_ns(base_log_time_ns, message_log_time_ns, rate) {
            Ok(ns) => {
                clear_last_error();
                unsafe {
                    *out = ns;
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

// ============================================================================
// MCAP Session Writer FFI
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_rec_mcap_session_open(
    final_path: LtRecStrView,
    idl_schema: LtRecStrView,
    channels: *const LtRecChannelDefView,
    channel_count: usize,
    chunk_size_bytes: u64,
    out: *mut *mut LtRecMcapSessionHandle,
) -> i32 {
    catch_i32(|| {
        if out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let res = (|| -> RecResult<LtRecMcapSessionHandle> {
            let final_p = PathBuf::from(unsafe { final_path.to_str()? });
            let idl = unsafe { idl_schema.to_str()? }.to_string();
            let mut defs = Vec::with_capacity(channel_count);
            if channel_count > 0 {
                if channels.is_null() {
                    return Err(RecError::invalid_arg("null channel definitions pointer"));
                }
                let slice = unsafe { slice::from_raw_parts(channels, channel_count) };
                for c in slice {
                    defs.push(ChannelDefinition {
                        canonical_topic: unsafe { c.canonical_topic.to_str()? }.to_string(),
                        wire_topic: unsafe { c.wire_topic.to_str()? }.to_string(),
                        idl_type: unsafe { c.idl_type.to_str()? }.to_string(),
                        qos_profile: unsafe { c.qos_profile.to_str()? }.to_string(),
                    });
                }
            }
            let writer = McapSessionWriter::open(final_p, idl, defs, chunk_size_bytes)?;
            let final_path_utf8 = writer.final_path().to_string_lossy().into_owned();
            let temporary_path_utf8 = writer.temporary_path().to_string_lossy().into_owned();
            Ok(LtRecMcapSessionHandle {
                writer,
                final_path_utf8,
                temporary_path_utf8,
            })
        })();
        match res {
            Ok(handle) => {
                clear_last_error();
                unsafe {
                    *out = Box::into_raw(Box::new(handle));
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_mcap_session_write(
    handle: *mut LtRecMcapSessionHandle,
    message: *const LtRecMessageView,
) -> i32 {
    catch_i32(|| {
        if handle.is_null() || message.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let res = (|| -> RecResult<()> {
            let session = unsafe { &mut (*handle).writer };
            let view = unsafe { &*message };
            let recorded = RecordedMessage {
                wire_topic: unsafe { view.wire_topic.to_str()? }.to_string(),
                log_time_ns: view.log_time_ns,
                publish_time_ns: view.publish_time_ns,
                sequence: view.sequence,
                payload: unsafe { view.payload.to_slice()? }.to_vec(),
            };
            session.write(&recorded)
        })();
        match res {
            Ok(()) => {
                clear_last_error();
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_mcap_session_commit(handle: *mut LtRecMcapSessionHandle) -> i32 {
    catch_i32(|| {
        if handle.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        match unsafe { (*handle).writer.commit() } {
            Ok(()) => {
                clear_last_error();
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_mcap_session_final_path(
    handle: *const LtRecMcapSessionHandle,
) -> LtRecStrView {
    if handle.is_null() {
        LtRecStrView::empty()
    } else {
        LtRecStrView::from_str(unsafe { &(*handle).final_path_utf8 })
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_mcap_session_temporary_path(
    handle: *const LtRecMcapSessionHandle,
) -> LtRecStrView {
    if handle.is_null() {
        LtRecStrView::empty()
    } else {
        LtRecStrView::from_str(unsafe { &(*handle).temporary_path_utf8 })
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_mcap_session_destroy(handle: *mut LtRecMcapSessionHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            unsafe {
                let _ = Box::from_raw(handle);
            }
        }
    }));
}

#[no_mangle]
pub extern "C" fn lt_rec_read_text_file(path: LtRecStrView, out: *mut LtRecBuf) -> i32 {
    catch_i32(|| {
        if out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let res = (|| -> RecResult<String> {
            let p = unsafe { path.to_str()? };
            read_text_file(Path::new(p))
        })();
        match res {
            Ok(text) => {
                clear_last_error();
                unsafe {
                    *out = LtRecBuf::from_string(text);
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

// ============================================================================
// Inspection Timeline Verifier FFI
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_rec_verify_inspection_timeline(
    task_id: LtRecStrView,
    events: *const LtRecInspectionEventView,
    event_count: usize,
    outputs: *const LtRecFinalOutputView,
    output_count: usize,
    driver_states: *const LtRecDriverControlView,
    driver_state_count: usize,
) -> *mut LtRecTimelineReportHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        let res = (|| -> RecResult<InspectionTimelineReport> {
            let tid = unsafe { task_id.to_str()? };
            let mut rust_events = Vec::with_capacity(event_count);
            if event_count > 0 {
                if events.is_null() {
                    return Err(RecError::invalid_arg("null events pointer"));
                }
                for e in unsafe { slice::from_raw_parts(events, event_count) } {
                    rust_events.push(InspectionTaskEventFact {
                        observed_time_ns: e.observed_time_ns,
                        boot_id: unsafe { e.boot_id.to_str()? }.to_string(),
                        event_sequence: e.event_sequence,
                        kind: e.kind,
                        task_id: unsafe { e.task_id.to_str()? }.to_string(),
                        request_id: unsafe { e.request_id.to_str()? }.to_string(),
                        map_id: unsafe { e.map_id.to_str()? }.to_string(),
                        map_content_epoch: e.map_content_epoch,
                        route_id: unsafe { e.route_id.to_str()? }.to_string(),
                        route_revision: e.route_revision,
                        state: e.state,
                        point_index: e.point_index,
                        point_count: e.point_count,
                        loop_index: e.loop_index,
                        retry_count: e.retry_count,
                        action: unsafe { e.action.to_str()? }.to_string(),
                        action_request_id: unsafe { e.action_request_id.to_str()? }.to_string(),
                        evidence_id: unsafe { e.evidence_id.to_str()? }.to_string(),
                        reason: unsafe { e.reason.to_str()? }.to_string(),
                    });
                }
            }
            let mut rust_outputs = Vec::with_capacity(output_count);
            if output_count > 0 {
                if outputs.is_null() {
                    return Err(RecError::invalid_arg("null outputs pointer"));
                }
                for o in unsafe { slice::from_raw_parts(outputs, output_count) } {
                    rust_outputs.push(FinalOutputFact {
                        observed_time_ns: o.observed_time_ns,
                        output_sequence: o.output_sequence,
                        linear_x: o.linear_x,
                        linear_y: o.linear_y,
                        linear_z: o.linear_z,
                        angular_x: o.angular_x,
                        angular_y: o.angular_y,
                        angular_z: o.angular_z,
                        producer_boot_id: unsafe { o.producer_boot_id.to_str()? }.to_string(),
                    });
                }
            }
            let mut rust_drivers = Vec::with_capacity(driver_state_count);
            if driver_state_count > 0 {
                if driver_states.is_null() {
                    return Err(RecError::invalid_arg("null driver_states pointer"));
                }
                for d in unsafe { slice::from_raw_parts(driver_states, driver_state_count) } {
                    rust_drivers.push(DriverControlFact {
                        observed_time_ns: d.observed_time_ns,
                        zero_output: d.zero_output != 0,
                    });
                }
            }
            Ok(verify_inspection_task_timeline(
                tid,
                &rust_events,
                &rust_outputs,
                &rust_drivers,
            ))
        })();
        match res {
            Ok(report) => Box::into_raw(Box::new(LtRecTimelineReportHandle(report))),
            Err(err) => {
                store_rec_error(&err);
                ptr::null_mut()
            }
        }
    })) {
        Ok(p) => p,
        Err(_) => ptr::null_mut(),
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_timeline_report_ok(handle: *const LtRecTimelineReportHandle) -> u8 {
    if handle.is_null() {
        0
    } else if unsafe { (*handle).0.ok } {
        1
    } else {
        0
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_timeline_report_event_count(
    handle: *const LtRecTimelineReportHandle,
) -> usize {
    if handle.is_null() {
        0
    } else {
        unsafe { (*handle).0.event_count }
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_timeline_report_terminal_state(
    handle: *const LtRecTimelineReportHandle,
) -> i32 {
    if handle.is_null() {
        -1
    } else {
        unsafe { (*handle).0.terminal_state }
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_timeline_report_final_output_seq(
    handle: *const LtRecTimelineReportHandle,
) -> u64 {
    if handle.is_null() {
        0
    } else {
        unsafe { (*handle).0.final_output_sequence }
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_timeline_report_error_count(
    handle: *const LtRecTimelineReportHandle,
) -> usize {
    if handle.is_null() {
        0
    } else {
        unsafe { (*handle).0.errors.len() }
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_timeline_report_error_at(
    handle: *const LtRecTimelineReportHandle,
    index: usize,
) -> LtRecStrView {
    if handle.is_null() {
        return LtRecStrView::empty();
    }
    unsafe { &(*handle).0.errors }
        .get(index)
        .map(|s| LtRecStrView::from_str(s))
        .unwrap_or_else(LtRecStrView::empty)
}

#[no_mangle]
pub extern "C" fn lt_rec_timeline_report_destroy(handle: *mut LtRecTimelineReportHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            unsafe {
                let _ = Box::from_raw(handle);
            }
        }
    }));
}

#[no_mangle]
pub extern "C" fn lt_rec_timeline_format_summary(
    ok: u8,
    errors: *const LtRecStrView,
    error_count: usize,
) -> LtRecBuf {
    catch_unwind(AssertUnwindSafe(|| {
        let errs = unsafe { read_str_views(errors, error_count) }.unwrap_or_default();
        let report = InspectionTimelineReport {
            ok: ok != 0,
            errors: errs,
            ..InspectionTimelineReport::default()
        };
        LtRecBuf::from_string(report.summary())
    }))
    .unwrap_or_else(|_| LtRecBuf::empty())
}

// ============================================================================
// Recording Catalog FFI
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_rec_state_is_active(state: LtRecStrView) -> u8 {
    catch_unwind(AssertUnwindSafe(|| {
        let Ok(s) = (unsafe { state.to_str() }) else {
            return 0;
        };
        if recording_state_is_active(s) { 1 } else { 0 }
    }))
    .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn lt_rec_state_is_terminal(state: LtRecStrView) -> u8 {
    catch_unwind(AssertUnwindSafe(|| {
        let Ok(s) = (unsafe { state.to_str() }) else {
            return 0;
        };
        if recording_state_is_terminal(s) { 1 } else { 0 }
    }))
    .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn lt_rec_read_manifest(
    session_directory: LtRecStrView,
    out: *mut *mut LtRecManifestHandle,
) -> i32 {
    catch_i32(|| {
        if out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let res = (|| -> RecResult<RecordingManifestSnapshot> {
            let dir = unsafe { session_directory.to_str()? };
            read_recording_manifest(Path::new(dir))
        })();
        match res {
            Ok(snap) => {
                clear_last_error();
                let backing = ManifestBacking::from_snapshot(snap);
                unsafe {
                    *out = Box::into_raw(Box::new(LtRecManifestHandle(backing)));
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_manifest_view(
    handle: *const LtRecManifestHandle,
    out: *mut LtRecManifestView,
) -> i32 {
    catch_i32(|| {
        if handle.is_null() || out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        unsafe {
            *out = (*handle).0.as_view();
        }
        LT_REC_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_manifest_destroy(handle: *mut LtRecManifestHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            unsafe {
                let _ = Box::from_raw(handle);
            }
        }
    }));
}

#[no_mangle]
pub extern "C" fn lt_rec_inspect_catalog(
    root: LtRecStrView,
    maximum_sessions: usize,
    maximum_files: usize,
    out: *mut *mut LtRecCatalogHandle,
) -> i32 {
    catch_i32(|| {
        if out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let res = (|| -> RecResult<RecordingCatalogSnapshot> {
            let r = unsafe { root.to_str()? };
            inspect_recording_catalog(Path::new(r), maximum_sessions, maximum_files)
        })();
        match res {
            Ok(snap) => {
                clear_last_error();
                unsafe {
                    *out = Box::into_raw(Box::new(LtRecCatalogHandle::from_snapshot(snap)));
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_catalog_root(handle: *const LtRecCatalogHandle) -> LtRecStrView {
    if handle.is_null() {
        LtRecStrView::empty()
    } else {
        LtRecStrView::from_str(unsafe { &(*handle).root_utf8 })
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_catalog_session_count(handle: *const LtRecCatalogHandle) -> usize {
    if handle.is_null() {
        0
    } else {
        unsafe { (*handle).sessions.len() }
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_catalog_session_at(
    handle: *const LtRecCatalogHandle,
    index: usize,
    out: *mut LtRecManifestView,
) -> i32 {
    catch_i32(|| {
        if handle.is_null() || out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let sessions = unsafe { &(*handle).sessions };
        let Some(item) = sessions.get(index) else {
            return LT_REC_ERR_INVALID_ARG;
        };
        unsafe {
            *out = item.as_view();
        }
        LT_REC_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_catalog_has_selected(handle: *const LtRecCatalogHandle) -> u8 {
    if handle.is_null() {
        0
    } else if unsafe { (*handle).selected.is_some() } {
        1
    } else {
        0
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_catalog_selected(
    handle: *const LtRecCatalogHandle,
    out: *mut LtRecManifestView,
) -> i32 {
    catch_i32(|| {
        if handle.is_null() || out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let Some(ref sel) = (unsafe { &(*handle).selected }) else {
            return LT_REC_ERR_INVALID_ARG;
        };
        unsafe {
            *out = sel.as_view();
        }
        LT_REC_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_catalog_selected_size_bytes(handle: *const LtRecCatalogHandle) -> u64 {
    if handle.is_null() {
        0
    } else {
        unsafe { (*handle).selected_size_bytes }
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_catalog_selected_size_truncated(handle: *const LtRecCatalogHandle) -> u8 {
    if handle.is_null() {
        0
    } else if unsafe { (*handle).selected_size_truncated } {
        1
    } else {
        0
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_catalog_disk_free_bytes(handle: *const LtRecCatalogHandle) -> u64 {
    if handle.is_null() {
        0
    } else {
        unsafe { (*handle).disk_free_bytes }
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_catalog_disk_total_bytes(handle: *const LtRecCatalogHandle) -> u64 {
    if handle.is_null() {
        0
    } else {
        unsafe { (*handle).disk_total_bytes }
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_catalog_destroy(handle: *mut LtRecCatalogHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            unsafe {
                let _ = Box::from_raw(handle);
            }
        }
    }));
}

// ============================================================================
// Camera Recording FFI
// ============================================================================

struct FfiCameraSource {
    ctx: *mut c_void,
    next_fn: unsafe extern "C" fn(*mut c_void, *mut LtRecCameraFrameView, *mut c_char, usize) -> i32,
}

impl CameraFrameSource for FfiCameraSource {
    fn next_frame(&mut self) -> RecResult<Option<CameraFrame>> {
        let mut view = LtRecCameraFrameView {
            sequence: 0,
            timestamp_ns: 0,
            width: 0,
            height: 0,
            stride: 0,
            _pad: 0,
            encoding: LtRecStrView::empty(),
            frame_id: LtRecStrView::empty(),
            fx: 0.0,
            fy: 0.0,
            cx: 0.0,
            cy: 0.0,
            depth_scale: 0.001,
            dist_k1: 0.0,
            dist_k2: 0.0,
            dist_p1: 0.0,
            dist_p2: 0.0,
            dist_k3: 0.0,
            payload: LtRecBytesView::empty(),
        };
        let mut err_buf = [0 as c_char; 512];
        let rc = unsafe { (self.next_fn)(self.ctx, &mut view, err_buf.as_mut_ptr(), err_buf.len()) };
        if rc == 0 {
            return Ok(None);
        }
        if rc < 0 {
            return Err(callback_error_from_buf(rc, &err_buf));
        }
        Ok(Some(CameraFrame {
            sequence: view.sequence,
            timestamp_ns: view.timestamp_ns,
            width: view.width,
            height: view.height,
            stride: view.stride,
            encoding: unsafe { view.encoding.to_str()? }.to_string(),
            frame_id: unsafe { view.frame_id.to_str()? }.to_string(),
            fx: view.fx,
            fy: view.fy,
            cx: view.cx,
            cy: view.cy,
            depth_scale: view.depth_scale,
            dist_k1: view.dist_k1,
            dist_k2: view.dist_k2,
            dist_p1: view.dist_p1,
            dist_p2: view.dist_p2,
            dist_k3: view.dist_k3,
            payload: unsafe { view.payload.to_slice()? }.to_vec(),
        }))
    }
}

struct FfiCameraEncoder {
    ctx: *mut c_void,
    codec: String,
    extension: String,
    begin_fn: unsafe extern "C" fn(
        *mut c_void,
        LtRecStrView,
        *const LtRecCameraStreamDescView,
        *mut c_char,
        usize,
    ) -> i32,
    write_fn: unsafe extern "C" fn(*mut c_void, *const LtRecCameraFrameView, *mut c_char, usize) -> i32,
    finish_fn: unsafe extern "C" fn(*mut c_void, *mut c_char, usize) -> i32,
    abort_fn: unsafe extern "C" fn(*mut c_void),
}

impl CameraSegmentEncoder for FfiCameraEncoder {
    fn codec(&self) -> String {
        self.codec.clone()
    }

    fn container_extension(&self) -> String {
        self.extension.clone()
    }

    fn begin(&mut self, temporary_path: &Path, stream: &CameraStreamDescription) -> RecResult<()> {
        let temp_utf8 = temporary_path.to_string_lossy().into_owned();
        let desc = LtRecCameraStreamDescView {
            width: stream.width,
            height: stream.height,
            stride: stream.stride,
            _pad: 0,
            encoding: LtRecStrView::from_str(&stream.encoding),
            frame_id: LtRecStrView::from_str(&stream.frame_id),
            fx: stream.fx,
            fy: stream.fy,
            cx: stream.cx,
            cy: stream.cy,
            depth_scale: stream.depth_scale,
            dist_k1: stream.dist_k1,
            dist_k2: stream.dist_k2,
            dist_p1: stream.dist_p1,
            dist_p2: stream.dist_p2,
            dist_k3: stream.dist_k3,
            nominal_fps: stream.nominal_fps,
        };
        let mut err_buf = [0 as c_char; 512];
        let rc = unsafe {
            (self.begin_fn)(
                self.ctx,
                LtRecStrView::from_str(&temp_utf8),
                &desc,
                err_buf.as_mut_ptr(),
                err_buf.len(),
            )
        };
        if rc != LT_REC_OK {
            return Err(callback_error_from_buf(rc, &err_buf));
        }
        Ok(())
    }

    fn write(&mut self, frame: &CameraFrame) -> RecResult<()> {
        let view = LtRecCameraFrameView {
            sequence: frame.sequence,
            timestamp_ns: frame.timestamp_ns,
            width: frame.width,
            height: frame.height,
            stride: frame.stride,
            _pad: 0,
            encoding: LtRecStrView::from_str(&frame.encoding),
            frame_id: LtRecStrView::from_str(&frame.frame_id),
            fx: frame.fx,
            fy: frame.fy,
            cx: frame.cx,
            cy: frame.cy,
            depth_scale: frame.depth_scale,
            dist_k1: frame.dist_k1,
            dist_k2: frame.dist_k2,
            dist_p1: frame.dist_p1,
            dist_p2: frame.dist_p2,
            dist_k3: frame.dist_k3,
            payload: LtRecBytesView::from_slice(&frame.payload),
        };
        let mut err_buf = [0 as c_char; 512];
        let rc = unsafe {
            (self.write_fn)(self.ctx, &view, err_buf.as_mut_ptr(), err_buf.len())
        };
        if rc != LT_REC_OK {
            return Err(callback_error_from_buf(rc, &err_buf));
        }
        Ok(())
    }

    fn finish(&mut self) -> RecResult<()> {
        let mut err_buf = [0 as c_char; 512];
        let rc = unsafe { (self.finish_fn)(self.ctx, err_buf.as_mut_ptr(), err_buf.len()) };
        if rc != LT_REC_OK {
            return Err(callback_error_from_buf(rc, &err_buf));
        }
        Ok(())
    }

    fn abort(&mut self) {
        unsafe { (self.abort_fn)(self.ctx) };
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_camera_index_path(
    session_directory: LtRecStrView,
    camera_id: LtRecStrView,
    out: *mut LtRecBuf,
) -> i32 {
    catch_i32(|| {
        if out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let res = (|| -> RecResult<PathBuf> {
            let dir = unsafe { session_directory.to_str()? };
            let cam = unsafe { camera_id.to_str()? };
            camera_index_path(Path::new(dir), cam)
        })();
        match res {
            Ok(p) => {
                clear_last_error();
                unsafe {
                    *out = LtRecBuf::from_string(p.to_string_lossy().into_owned());
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_camera_resolve_segment_path(
    index_path: LtRecStrView,
    relative_path: LtRecStrView,
    out: *mut LtRecBuf,
) -> i32 {
    catch_i32(|| {
        if out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let res = (|| -> RecResult<PathBuf> {
            let idx = unsafe { index_path.to_str()? };
            let rel = unsafe { relative_path.to_str()? };
            resolve_camera_segment_path(Path::new(idx), rel)
        })();
        match res {
            Ok(p) => {
                clear_last_error();
                unsafe {
                    *out = LtRecBuf::from_string(p.to_string_lossy().into_owned());
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_camera_validate_recorder(
    options: *const LtRecCameraRecordingOptionsView,
    codec: LtRecStrView,
    container_extension: LtRecStrView,
) -> i32 {
    catch_i32(|| {
        if options.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let res = (|| -> RecResult<()> {
            let opt = unsafe { &*options };
            let rust_opt = CameraRecordingOptions {
                session_directory: PathBuf::from(unsafe { opt.session_directory.to_str()? }),
                camera_id: unsafe { opt.camera_id.to_str()? }.to_string(),
                segment_duration_ns: opt.segment_duration_ns,
                nominal_fps: opt.nominal_fps,
            };
            validate_camera_recorder_config(
                &rust_opt,
                unsafe { codec.to_str()? },
                unsafe { container_extension.to_str()? },
            )
        })();
        match res {
            Ok(()) => {
                clear_last_error();
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_camera_record(
    options: *const LtRecCameraRecordingOptionsView,
    callbacks: *const LtRecCameraCallbacks,
    out: *mut *mut LtRecCameraSegmentListHandle,
) -> i32 {
    catch_i32(|| {
        if options.is_null() || callbacks.is_null() || out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let res = (|| -> RecResult<Vec<CameraSegment>> {
            let opt = unsafe { &*options };
            let cb = unsafe { &*callbacks };
            let rust_opt = CameraRecordingOptions {
                session_directory: PathBuf::from(unsafe { opt.session_directory.to_str()? }),
                camera_id: unsafe { opt.camera_id.to_str()? }.to_string(),
                segment_duration_ns: opt.segment_duration_ns,
                nominal_fps: opt.nominal_fps,
            };
            let mut source = FfiCameraSource {
                ctx: cb.source_ctx,
                next_fn: cb
                    .next_frame
                    .ok_or_else(|| RecError::invalid_arg("camera next_frame callback is null"))?,
            };
            let mut encoder = FfiCameraEncoder {
                ctx: cb.encoder_ctx,
                codec: unsafe { cb.codec.to_str()? }.to_string(),
                extension: unsafe { cb.container_extension.to_str()? }.to_string(),
                begin_fn: cb
                    .begin
                    .ok_or_else(|| RecError::invalid_arg("camera begin callback is null"))?,
                write_fn: cb
                    .write
                    .ok_or_else(|| RecError::invalid_arg("camera write callback is null"))?,
                finish_fn: cb
                    .finish
                    .ok_or_else(|| RecError::invalid_arg("camera finish callback is null"))?,
                abort_fn: cb
                    .abort
                    .ok_or_else(|| RecError::invalid_arg("camera abort callback is null"))?,
            };
            record_camera_segments(&rust_opt, &mut source, &mut encoder)
        })();
        match res {
            Ok(segments) => {
                clear_last_error();
                unsafe {
                    *out = Box::into_raw(Box::new(LtRecCameraSegmentListHandle(segments)));
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_camera_read_index(
    index_path: LtRecStrView,
    out: *mut *mut LtRecCameraSegmentListHandle,
) -> i32 {
    catch_i32(|| {
        if out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let res = (|| -> RecResult<Vec<CameraSegment>> {
            let p = unsafe { index_path.to_str()? };
            read_camera_segment_index(Path::new(p))
        })();
        match res {
            Ok(segments) => {
                clear_last_error();
                unsafe {
                    *out = Box::into_raw(Box::new(LtRecCameraSegmentListHandle(segments)));
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_camera_segment_list_count(
    handle: *const LtRecCameraSegmentListHandle,
) -> usize {
    if handle.is_null() {
        0
    } else {
        unsafe { (*handle).0.len() }
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_camera_segment_list_get(
    handle: *const LtRecCameraSegmentListHandle,
    index: usize,
    out: *mut LtRecCameraSegmentView,
) -> i32 {
    catch_i32(|| {
        if handle.is_null() || out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let list = unsafe { &(*handle).0 };
        let Some(seg) = list.get(index) else {
            return LT_REC_ERR_INVALID_ARG;
        };
        unsafe {
            *out = LtRecCameraSegmentView {
                index: seg.index,
                width: seg.width,
                height: seg.height,
                crc32: seg.crc32,
                camera_id: LtRecStrView::from_str(&seg.camera_id),
                relative_path: LtRecStrView::from_str(&seg.relative_path),
                codec: LtRecStrView::from_str(&seg.codec),
                source_encoding: LtRecStrView::from_str(&seg.source_encoding),
                start_time_ns: seg.start_time_ns,
                end_time_ns: seg.end_time_ns,
                first_sequence: seg.first_sequence,
                last_sequence: seg.last_sequence,
                frame_count: seg.frame_count,
                dropped_frames: seg.dropped_frames,
                byte_size: seg.byte_size,
                frame_id: LtRecStrView::from_str(&seg.frame_id),
                fx: seg.fx,
                fy: seg.fy,
                cx: seg.cx,
                cy: seg.cy,
                depth_scale: seg.depth_scale,
                dist_k1: seg.dist_k1,
                dist_k2: seg.dist_k2,
                dist_p1: seg.dist_p1,
                dist_p2: seg.dist_p2,
                dist_k3: seg.dist_k3,
                nominal_fps: seg.nominal_fps,
                frame_timestamps_ns: if seg.frame_timestamps_ns.is_empty() {
                    ptr::null()
                } else {
                    seg.frame_timestamps_ns.as_ptr()
                },
                frame_timestamps_count: seg.frame_timestamps_ns.len(),
            };
        }
        LT_REC_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_camera_segment_list_destroy(handle: *mut LtRecCameraSegmentListHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            unsafe {
                let _ = Box::from_raw(handle);
            }
        }
    }));
}

#[no_mangle]
pub extern "C" fn lt_rec_camera_index_json(
    index_path: LtRecStrView,
    has_selected: u8,
    selected: usize,
    out: *mut LtRecBuf,
) -> i32 {
    catch_i32(|| {
        if out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let res = (|| -> RecResult<String> {
            let p = unsafe { index_path.to_str()? };
            let sel = if has_selected != 0 { Some(selected) } else { None };
            camera_segment_index_json(Path::new(p), sel)
        })();
        match res {
            Ok(json) => {
                clear_last_error();
                unsafe {
                    *out = LtRecBuf::from_string(json);
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_camera_verify_segments(
    index_path: LtRecStrView,
    out: *mut *mut LtRecCameraIssueListHandle,
) -> i32 {
    catch_i32(|| {
        if out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let res = (|| -> RecResult<Vec<CameraVerificationIssue>> {
            let p = unsafe { index_path.to_str()? };
            verify_camera_segments(Path::new(p))
        })();
        match res {
            Ok(issues) => {
                clear_last_error();
                unsafe {
                    *out = Box::into_raw(Box::new(LtRecCameraIssueListHandle::from_issues(issues)));
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_camera_issue_list_count(
    handle: *const LtRecCameraIssueListHandle,
) -> usize {
    if handle.is_null() {
        0
    } else {
        unsafe { (*handle).items.len() }
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_camera_issue_list_get(
    handle: *const LtRecCameraIssueListHandle,
    index: usize,
    path_out: *mut LtRecStrView,
    message_out: *mut LtRecStrView,
) -> i32 {
    catch_i32(|| {
        if handle.is_null() || path_out.is_null() || message_out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let items = unsafe { &(*handle).items };
        let Some((p, m)) = items.get(index) else {
            return LT_REC_ERR_INVALID_ARG;
        };
        unsafe {
            *path_out = LtRecStrView::from_str(p);
            *message_out = LtRecStrView::from_str(m);
        }
        LT_REC_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_camera_issue_list_destroy(handle: *mut LtRecCameraIssueListHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            unsafe {
                let _ = Box::from_raw(handle);
            }
        }
    }));
}

#[no_mangle]
pub extern "C" fn lt_rec_camera_extract_window(
    index_path: LtRecStrView,
    output_directory: LtRecStrView,
    start_time_ns: u64,
    end_time_ns: u64,
    out: *mut *mut LtRecPathListHandle,
) -> i32 {
    catch_i32(|| {
        if out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let res = (|| -> RecResult<Vec<PathBuf>> {
            let idx = unsafe { index_path.to_str()? };
            let dir = unsafe { output_directory.to_str()? };
            extract_camera_window(Path::new(idx), Path::new(dir), start_time_ns, end_time_ns)
        })();
        match res {
            Ok(paths) => {
                clear_last_error();
                let strs = paths
                    .into_iter()
                    .map(|p| p.to_string_lossy().into_owned())
                    .collect();
                unsafe {
                    *out = Box::into_raw(Box::new(LtRecPathListHandle(strs)));
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_path_list_count(handle: *const LtRecPathListHandle) -> usize {
    if handle.is_null() {
        0
    } else {
        unsafe { (*handle).0.len() }
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_path_list_at(
    handle: *const LtRecPathListHandle,
    index: usize,
) -> LtRecStrView {
    if handle.is_null() {
        return LtRecStrView::empty();
    }
    unsafe { &(*handle).0 }
        .get(index)
        .map(|s| LtRecStrView::from_str(s))
        .unwrap_or_else(LtRecStrView::empty)
}

#[no_mangle]
pub extern "C" fn lt_rec_path_list_destroy(handle: *mut LtRecPathListHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            unsafe {
                let _ = Box::from_raw(handle);
            }
        }
    }));
}

// ============================================================================
// Recording Manager FFI
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_rec_state_name(state: i32) -> *const c_char {
    match recording_state_name(recording_state_from_i32(state)) {
        "idle" => c"idle".as_ptr(),
        "preparing" => c"preparing".as_ptr(),
        "recording" => c"recording".as_ptr(),
        "stopping" => c"stopping".as_ptr(),
        "completed" => c"completed".as_ptr(),
        _ => c"failed".as_ptr(),
    }
}

#[no_mangle]
pub extern "C" fn lt_rec_manager_create(
    callbacks: *const LtRecManagerCallbacks,
    storage_probe_interval_ms: i64,
    out: *mut *mut LtRecManagerHandle,
) -> i32 {
    catch_i32(|| {
        if callbacks.is_null() || out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let cb = unsafe { *callbacks };
        let factory = FfiProcessFactory { callbacks: cb };
        let probe = FfiStorageProbe {
            ctx: cb.storage_probe_ctx,
            probe: cb.storage_probe,
        };
        match RecordingManager::new(factory, probe, storage_probe_interval_ms) {
            Ok(mgr) => {
                clear_last_error();
                unsafe {
                    *out = Box::into_raw(Box::new(LtRecManagerHandle(mgr)));
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_manager_destroy(handle: *mut LtRecManagerHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            unsafe {
                let _ = Box::from_raw(handle);
            }
        }
    }));
}

#[no_mangle]
pub extern "C" fn lt_rec_manager_start(
    handle: *mut LtRecManagerHandle,
    spec: *const LtRecSpecView,
    out: *mut *mut LtRecStatusHandle,
) -> i32 {
    catch_i32(|| {
        if handle.is_null() || spec.is_null() || out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let res = (|| -> RecResult<RecordingStatus> {
            let view = unsafe { &*spec };
            let mut children = Vec::with_capacity(view.children_count);
            if view.children_count > 0 {
                if view.children.is_null() {
                    return Err(RecError::invalid_arg("null children pointer"));
                }
                for c in unsafe { slice::from_raw_parts(view.children, view.children_count) } {
                    let argv = unsafe { read_str_views(c.argv, c.argv_count)? };
                    let artifacts = unsafe { read_str_views(c.artifacts, c.artifacts_count)? }
                        .into_iter()
                        .map(PathBuf::from)
                        .collect();
                    let selected_topics =
                        unsafe { read_str_views(c.selected_topics, c.selected_topics_count)? };
                    let required_topics =
                        unsafe { read_str_views(c.required_topics, c.required_topics_count)? };
                    children.push(RecordingChildSpec {
                        name: unsafe { c.name.to_str()? }.to_string(),
                        argv,
                        required: c.required != 0,
                        artifacts,
                        selected_topics,
                        required_topics,
                    });
                }
            }
            let rust_spec = RecordingSpec {
                session_directory: PathBuf::from(unsafe { view.session_directory.to_str()? }),
                session_id: unsafe { view.session_id.to_str()? }.to_string(),
                context: RecordingContext {
                    product: unsafe { view.context.product.to_str()? }.to_string(),
                    product_session_id: unsafe { view.context.product_session_id.to_str()? }
                        .to_string(),
                    robot_id: unsafe { view.context.robot_id.to_str()? }.to_string(),
                    task_id: unsafe { view.context.task_id.to_str()? }.to_string(),
                },
                minimum_free_bytes: view.minimum_free_bytes,
                children,
            };
            unsafe { (*handle).0.start(&rust_spec) }
        })();
        match res {
            Ok(status) => {
                clear_last_error();
                unsafe {
                    *out = Box::into_raw(Box::new(LtRecStatusHandle::from_status(status)));
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_manager_status(
    handle: *mut LtRecManagerHandle,
    out: *mut *mut LtRecStatusHandle,
) -> i32 {
    catch_i32(|| {
        if handle.is_null() || out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        match unsafe { (*handle).0.status() } {
            Ok(status) => {
                clear_last_error();
                unsafe {
                    *out = Box::into_raw(Box::new(LtRecStatusHandle::from_status(status)));
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_manager_stop(
    handle: *mut LtRecManagerHandle,
    grace_period_ms: i64,
    out: *mut *mut LtRecStatusHandle,
) -> i32 {
    catch_i32(|| {
        if handle.is_null() || out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        match unsafe { (*handle).0.stop(grace_period_ms) } {
            Ok(status) => {
                clear_last_error();
                unsafe {
                    *out = Box::into_raw(Box::new(LtRecStatusHandle::from_status(status)));
                }
                LT_REC_OK
            }
            Err(err) => store_rec_error(&err),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_status_view(
    handle: *const LtRecStatusHandle,
    out: *mut LtRecStatusView,
) -> i32 {
    catch_i32(|| {
        if handle.is_null() || out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let h = unsafe { &*handle };
        unsafe {
            *out = LtRecStatusView {
                session_id: LtRecStrView::from_str(&h.inner.session_id),
                session_directory: LtRecStrView::from_str(&h.session_dir_utf8),
                context: LtRecContextView {
                    product: LtRecStrView::from_str(&h.inner.context.product),
                    product_session_id: LtRecStrView::from_str(&h.inner.context.product_session_id),
                    robot_id: LtRecStrView::from_str(&h.inner.context.robot_id),
                    task_id: LtRecStrView::from_str(&h.inner.context.task_id),
                },
                manager_process_id: h.inner.manager_process_id,
                state: h.inner.state as i32,
                _pad: 0,
                created_at_unix_ns: h.inner.created_at_unix_ns,
                started_at_unix_ns: h.inner.started_at_unix_ns,
                ended_at_unix_ns: h.inner.ended_at_unix_ns,
                minimum_free_bytes: h.inner.minimum_free_bytes,
                available_bytes_at_start: h.inner.available_bytes_at_start,
                children_count: h.children.len(),
                error: LtRecStrView::from_str(&h.inner.error),
            };
        }
        LT_REC_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_status_child_at(
    handle: *const LtRecStatusHandle,
    child_index: usize,
    out: *mut LtRecChildStatusView,
) -> i32 {
    catch_i32(|| {
        if handle.is_null() || out.is_null() {
            return LT_REC_ERR_NULL_PTR;
        }
        let h = unsafe { &*handle };
        let Some(c) = h.children.get(child_index) else {
            return LT_REC_ERR_INVALID_ARG;
        };
        unsafe {
            *out = LtRecChildStatusView {
                name: LtRecStrView::from_str(&c.inner.name),
                required: if c.inner.required { 1 } else { 0 },
                running: if c.inner.running { 1 } else { 0 },
                has_exit_code: if c.inner.exit_code.is_some() { 1 } else { 0 },
                _pad: 0,
                exit_code: c.inner.exit_code.unwrap_or(0),
                process_id: c.inner.process_id,
                stdout_log: LtRecStrView::from_str(&c.stdout_utf8),
                stderr_log: LtRecStrView::from_str(&c.stderr_utf8),
                argv_count: c.inner.argv.len(),
                artifacts_count: c.artifacts_utf8.len(),
                selected_topics_count: c.inner.selected_topics.len(),
                required_topics_count: c.inner.required_topics.len(),
            };
        }
        LT_REC_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_rec_status_child_argv_at(
    handle: *const LtRecStatusHandle,
    child_index: usize,
    index: usize,
) -> LtRecStrView {
    if handle.is_null() {
        return LtRecStrView::empty();
    }
    unsafe { &(*handle).children }
        .get(child_index)
        .and_then(|c| c.inner.argv.get(index))
        .map(|s| LtRecStrView::from_str(s))
        .unwrap_or_else(LtRecStrView::empty)
}

#[no_mangle]
pub extern "C" fn lt_rec_status_child_artifact_at(
    handle: *const LtRecStatusHandle,
    child_index: usize,
    index: usize,
) -> LtRecStrView {
    if handle.is_null() {
        return LtRecStrView::empty();
    }
    unsafe { &(*handle).children }
        .get(child_index)
        .and_then(|c| c.artifacts_utf8.get(index))
        .map(|s| LtRecStrView::from_str(s))
        .unwrap_or_else(LtRecStrView::empty)
}

#[no_mangle]
pub extern "C" fn lt_rec_status_child_selected_topic_at(
    handle: *const LtRecStatusHandle,
    child_index: usize,
    index: usize,
) -> LtRecStrView {
    if handle.is_null() {
        return LtRecStrView::empty();
    }
    unsafe { &(*handle).children }
        .get(child_index)
        .and_then(|c| c.inner.selected_topics.get(index))
        .map(|s| LtRecStrView::from_str(s))
        .unwrap_or_else(LtRecStrView::empty)
}

#[no_mangle]
pub extern "C" fn lt_rec_status_child_required_topic_at(
    handle: *const LtRecStatusHandle,
    child_index: usize,
    index: usize,
) -> LtRecStrView {
    if handle.is_null() {
        return LtRecStrView::empty();
    }
    unsafe { &(*handle).children }
        .get(child_index)
        .and_then(|c| c.inner.required_topics.get(index))
        .map(|s| LtRecStrView::from_str(s))
        .unwrap_or_else(LtRecStrView::empty)
}

#[no_mangle]
pub extern "C" fn lt_rec_status_destroy(handle: *mut LtRecStatusHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            unsafe {
                let _ = Box::from_raw(handle);
            }
        }
    }));
}
