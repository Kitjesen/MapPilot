//! Pure-Rust drop-in C ABI v2 for `liblingtu_inspection_evidence_bridge.so`
//! matching `src/perception/inspection/native_bridge.py`.

use std::ffi::{c_char, c_void, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::ptr;

use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, TypedPublisher, TypedSubscriber};

use crate::client::now_header;
use crate::nav_client_c_api::{stamp_to_s, write_fixed};

const EVIDENCE_BRIDGE_ABI_VERSION: u32 = 2;
const ID_CAP: usize = 128;
const ACTION_CAP: usize = 64;
const REASON_CAP: usize = 256;

#[repr(C)]
pub struct LingtuInspectionEvidenceRequest {
    pub requested_at_s: f64,
    pub request_id: [u8; ID_CAP],
    pub task_id: [u8; ID_CAP],
    pub route_id: [u8; ID_CAP],
    pub route_revision: u64,
    pub map_id: [u8; ID_CAP],
    pub map_content_epoch: i64,
    pub point_index: u32,
    pub action: [u8; ACTION_CAP],
    pub deadline_s: f64,
}

#[repr(C)]
pub struct LingtuInspectionEvidenceResult {
    pub result_at_s: f64,
    pub request_id: [u8; ID_CAP],
    pub evidence_id: [u8; ID_CAP],
    pub persisted: i32,
    pub reason: [u8; REASON_CAP],
    pub analysis_verdict: [u8; REASON_CAP],
}

struct EvidenceBridgeHandle {
    _session: BusSession,
    req_sub: TypedSubscriber<msg::InspectionEvidenceRequest>,
    res_pub: TypedPublisher<msg::InspectionEvidenceResult>,
    last_error: CString,
}

impl EvidenceBridgeHandle {
    fn set_error(&mut self, text: &str) {
        let cleaned: Vec<u8> = text.bytes().filter(|&b| b != 0).collect();
        self.last_error = CString::new(cleaned).unwrap_or_default();
    }
}

fn read_fixed<const N: usize>(src: &[u8; N]) -> String {
    let end = src.iter().position(|&b| b == 0).unwrap_or(N);
    String::from_utf8_lossy(&src[..end]).into_owned()
}

unsafe fn with_bridge<F>(handle: *mut c_void, valid_arg: bool, f: F) -> i32
where
    F: FnOnce(&mut EvidenceBridgeHandle) -> Result<i32, String>,
{
    if handle.is_null() || !valid_arg {
        return -1;
    }
    let state = &mut *(handle as *mut EvidenceBridgeHandle);
    catch_unwind(AssertUnwindSafe(|| match f(state) {
        Ok(code) => code,
        Err(e) => { state.set_error(&e); -1 }
    }))
    .unwrap_or(-1)
}

#[no_mangle]
pub extern "C" fn lingtu_inspection_evidence_bridge_abi_version() -> u32 {
    EVIDENCE_BRIDGE_ABI_VERSION
}

#[no_mangle]
pub extern "C" fn lingtu_inspection_evidence_bridge_create(domain_id: i32) -> *mut c_void {
    catch_unwind(AssertUnwindSafe(|| -> Result<*mut c_void, String> {
        let session = BusSession::open(domain_id, None)?;
        let req_sub = session.declare_typed_subscriber(
            topics::INSPECTION_EVIDENCE_REQUEST.wire_key, topics::INSPECTION_EVIDENCE_REQUEST.qos,
        )?;
        let res_pub = session.declare_typed_publisher(
            topics::INSPECTION_EVIDENCE_RESULT.wire_key, topics::INSPECTION_EVIDENCE_RESULT.qos,
        )?;
        Ok(Box::into_raw(Box::new(EvidenceBridgeHandle {
            _session: session, req_sub, res_pub, last_error: CString::default(),
        })) as *mut c_void)
    }))
    .ok().and_then(Result::ok).unwrap_or(ptr::null_mut())
}

/// # Safety
/// `handle` must be null or a valid pointer previously returned by `lingtu_inspection_evidence_bridge_create`.
#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_evidence_bridge_destroy(handle: *mut c_void) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| drop(Box::from_raw(handle as *mut EvidenceBridgeHandle))));
    }
}

/// # Safety
/// `handle` and `out` must be valid, non-aliasing pointers.
#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_evidence_bridge_take_request(
    handle: *mut c_void, out: *mut LingtuInspectionEvidenceRequest,
) -> i32 {
    with_bridge(handle, !out.is_null(), |state| {
        let Some((req, _)) = state.req_sub.take()? else { return Ok(0); };
        let dst = &mut *out;
        dst.requested_at_s = stamp_to_s(&req.header.stamp);
        write_fixed(&mut dst.request_id, &req.request_id);
        write_fixed(&mut dst.task_id, &req.task_id);
        write_fixed(&mut dst.route_id, &req.route_id);
        dst.route_revision = req.route_revision;
        write_fixed(&mut dst.map_id, &req.map_id);
        dst.map_content_epoch = req.map_content_epoch;
        dst.point_index = req.point_index;
        write_fixed(&mut dst.action, &req.action);
        dst.deadline_s = req.deadline_s;
        state.set_error("");
        Ok(1)
    })
}

/// # Safety
/// `handle` and `result` must be valid pointers.
#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_evidence_bridge_write_result(
    handle: *mut c_void, result: *const LingtuInspectionEvidenceResult,
) -> i32 {
    with_bridge(handle, !result.is_null(), |state| {
        let src = &*result;
        let mut header = now_header("map");
        if src.result_at_s.is_finite() && src.result_at_s > 0.0 {
            let sec = src.result_at_s.floor() as i32;
            let nsec = ((src.result_at_s - sec as f64) * 1e9).clamp(0.0, 999_999_999.0) as u32;
            header.stamp = msg::Time { sec, nanosec: nsec };
        }
        state.res_pub.publish(&msg::InspectionEvidenceResult {
            header,
            request_id: read_fixed(&src.request_id),
            evidence_id: read_fixed(&src.evidence_id),
            persisted: src.persisted != 0,
            reason: read_fixed(&src.reason),
            analysis_verdict: read_fixed(&src.analysis_verdict),
        })?;
        state.set_error("");
        Ok(0)
    })
}

/// # Safety
/// `handle` must be null or a valid bridge handle.
#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_evidence_bridge_last_error(handle: *mut c_void) -> *const c_char {
    if handle.is_null() {
        return c"invalid_inspection_evidence_bridge_handle".as_ptr();
    }
    (&*(handle as *const EvidenceBridgeHandle)).last_error.as_ptr()
}
