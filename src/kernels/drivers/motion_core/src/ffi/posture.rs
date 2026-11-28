use std::collections::VecDeque;
use std::ffi::c_void;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::slice;

use crate::common::{
    BodyAction, BodyResult, BodyState, Capabilities, ExternalState, MotionError, Posture,
    ProfileState, LT_MOTION_ERR_INVALID_ARG, LT_MOTION_ERR_NULL_PTR, LT_MOTION_OK,
};
use crate::posture::{PostureAck, PostureBody, PostureControl, PostureReply, PostureRequest};

use super::{
    clear_last_error, ffi_guard, ffi_ptr_guard, set_last_error, string_lossy_from_c,
    LtMotionBodyResultSink, LtMotionBodyResultView, LtMotionCapabilities,
    LtMotionExternalStateSink, LtMotionProfileReadSink, LtMotionStr,
};

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMotionPostureRequestView {
    pub producer_boot_id: LtMotionStr,
    pub client_id: LtMotionStr,
    pub request_id: LtMotionStr,
    pub profile_name: LtMotionStr,
    pub external_session_id: LtMotionStr,
    pub action: i32,
    pub phase: i32,
}

impl LtMotionPostureRequestView {
    fn from_req(r: &PostureRequest) -> Self {
        Self {
            producer_boot_id: LtMotionStr::from_str(&r.producer_boot_id),
            client_id: LtMotionStr::from_str(&r.client_id),
            request_id: LtMotionStr::from_str(&r.request_id),
            profile_name: LtMotionStr::from_str(&r.profile_name),
            external_session_id: LtMotionStr::from_str(&r.external_session_id),
            action: r.action,
            phase: r.phase,
        }
    }

    unsafe fn to_owned(&self) -> PostureRequest {
        PostureRequest {
            producer_boot_id: string_lossy_from_c(self.producer_boot_id),
            client_id: string_lossy_from_c(self.client_id),
            request_id: string_lossy_from_c(self.request_id),
            action: self.action,
            phase: self.phase,
            profile_name: string_lossy_from_c(self.profile_name),
            external_session_id: string_lossy_from_c(self.external_session_id),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMotionPostureAckView {
    pub request: LtMotionPostureRequestView,
    pub reason: LtMotionStr,
    pub final_result: u8,
    pub accepted: u8,
    pub _pad: [u8; 6],
}

impl LtMotionPostureAckView {
    fn from_ack(a: &PostureAck) -> Self {
        Self {
            request: LtMotionPostureRequestView::from_req(&a.request),
            reason: LtMotionStr::from_str(&a.reason),
            final_result: u8::from(a.final_result),
            accepted: u8::from(a.accepted),
            _pad: [0; 6],
        }
    }

    unsafe fn to_owned(&self) -> PostureAck {
        PostureAck {
            request: self.request.to_owned(),
            final_result: self.final_result != 0,
            accepted: self.accepted != 0,
            reason: string_lossy_from_c(self.reason),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMotionPostureStateIn {
    pub has_preparing: u8,
    pub hold: u8,
    pub resume_when_standing: u8,
    pub _pad: [u8; 5],
    pub accepted_at_ns: i64,
    pub preparing: LtMotionPostureRequestView,
    pub completed: *const LtMotionPostureAckView,
    pub completed_len: usize,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtMotionPostureBodyOps {
    pub ctx: *mut c_void,
    pub aborted: Option<extern "C" fn(ctx: *mut c_void) -> u8>,
    pub now_ns: Option<extern "C" fn(ctx: *mut c_void) -> i64>,
    pub capabilities: Option<extern "C" fn(ctx: *mut c_void, out: *mut LtMotionCapabilities)>,
    pub external_state:
        Option<extern "C" fn(ctx: *mut c_void, sink: *mut LtMotionExternalStateSink)>,
    pub external_selected: Option<extern "C" fn(ctx: *mut c_void) -> u8>,
    pub inspect_control:
        Option<extern "C" fn(ctx: *mut c_void, sink: *mut LtMotionBodyResultSink)>,
    pub stop: Option<extern "C" fn(ctx: *mut c_void, sink: *mut LtMotionBodyResultSink)>,
    pub act: Option<extern "C" fn(ctx: *mut c_void, action: u32, sink: *mut LtMotionBodyResultSink)>,
    pub motor_power:
        Option<extern "C" fn(ctx: *mut c_void, enabled: u8, sink: *mut LtMotionBodyResultSink)>,
    pub read_profile: Option<extern "C" fn(ctx: *mut c_void, sink: *mut LtMotionProfileReadSink)>,
    pub switch_profile: Option<
        extern "C" fn(ctx: *mut c_void, name: LtMotionStr, sink: *mut LtMotionBodyResultSink),
    >,
    pub enter_external: Option<
        extern "C" fn(ctx: *mut c_void, session: LtMotionStr, sink: *mut LtMotionBodyResultSink),
    >,
    pub enable_external:
        Option<extern "C" fn(ctx: *mut c_void, sink: *mut LtMotionBodyResultSink)>,
    pub exit_external: Option<extern "C" fn(ctx: *mut c_void, sink: *mut LtMotionBodyResultSink)>,
}

pub struct LtMotionPostureOutHandle {
    state: PostureControl,
    reply: PostureReply,
}

struct CPostureBody<'a> {
    ops: &'a LtMotionPostureBodyOps,
}

impl PostureBody for CPostureBody<'_> {
    fn aborted(&self) -> bool {
        self.ops.aborted.is_some_and(|f| f(self.ops.ctx) != 0)
    }

    fn now_ns(&self) -> i64 {
        self.ops.now_ns.map_or(0, |f| f(self.ops.ctx))
    }

    fn capabilities(&self) -> Capabilities {
        let mut raw = LtMotionCapabilities::default();
        if let Some(f) = self.ops.capabilities {
            f(self.ops.ctx, &mut raw);
        }
        raw.into()
    }

    fn external_state(&self) -> ExternalState {
        let mut sink = LtMotionExternalStateSink {
            value: ExternalState::default(),
        };
        if let Some(f) = self.ops.external_state {
            f(self.ops.ctx, &mut sink);
        }
        sink.value
    }

    fn external_selected(&self) -> bool {
        self.ops
            .external_selected
            .is_some_and(|f| f(self.ops.ctx) != 0)
    }

    fn inspect_control(&mut self) -> BodyResult {
        let mut sink = LtMotionBodyResultSink {
            value: BodyResult::default(),
        };
        if let Some(f) = self.ops.inspect_control {
            f(self.ops.ctx, &mut sink);
        }
        sink.value
    }

    fn stop(&mut self) -> BodyResult {
        let mut sink = LtMotionBodyResultSink {
            value: BodyResult::default(),
        };
        if let Some(f) = self.ops.stop {
            f(self.ops.ctx, &mut sink);
        }
        sink.value
    }

    fn act(&mut self, action: BodyAction) -> BodyResult {
        let mut sink = LtMotionBodyResultSink {
            value: BodyResult::default(),
        };
        if let Some(f) = self.ops.act {
            f(self.ops.ctx, action as u32, &mut sink);
        }
        sink.value
    }

    fn motor_power(&mut self, enabled: bool) -> BodyResult {
        let mut sink = LtMotionBodyResultSink {
            value: BodyResult::default(),
        };
        if let Some(f) = self.ops.motor_power {
            f(self.ops.ctx, u8::from(enabled), &mut sink);
        }
        sink.value
    }

    fn read_profile(&mut self) -> ProfileState {
        let mut sink = LtMotionProfileReadSink {
            value: ProfileState::default(),
        };
        if let Some(f) = self.ops.read_profile {
            f(self.ops.ctx, &mut sink);
        }
        sink.value
    }

    fn switch_profile(&mut self, profile: &str) -> BodyResult {
        let mut sink = LtMotionBodyResultSink {
            value: BodyResult::default(),
        };
        if let Some(f) = self.ops.switch_profile {
            f(self.ops.ctx, LtMotionStr::from_str(profile), &mut sink);
        }
        sink.value
    }

    fn enter_external(&mut self, session: &str) -> BodyResult {
        let mut sink = LtMotionBodyResultSink {
            value: BodyResult::default(),
        };
        if let Some(f) = self.ops.enter_external {
            f(self.ops.ctx, LtMotionStr::from_str(session), &mut sink);
        }
        sink.value
    }

    fn enable_external(&mut self) -> BodyResult {
        let mut sink = LtMotionBodyResultSink {
            value: BodyResult::default(),
        };
        if let Some(f) = self.ops.enable_external {
            f(self.ops.ctx, &mut sink);
        }
        sink.value
    }

    fn exit_external(&mut self) -> BodyResult {
        let mut sink = LtMotionBodyResultSink {
            value: BodyResult::default(),
        };
        if let Some(f) = self.ops.exit_external {
            f(self.ops.ctx, &mut sink);
        }
        sink.value
    }
}

#[no_mangle]
pub extern "C" fn lt_motion_posture_request(
    state: *const LtMotionPostureStateIn,
    request: *const LtMotionPostureRequestView,
    ops: *const LtMotionPostureBodyOps,
    zero_producer: LtMotionStr,
    fresh_zero: u8,
    profile_busy: u8,
) -> *mut LtMotionPostureOutHandle {
    ffi_ptr_guard(|| {
        if state.is_null() || request.is_null() || ops.is_null() {
            return Err(MotionError {
                code: LT_MOTION_ERR_NULL_PTR,
                message: "null pointer in posture_request".to_string(),
            });
        }
        let st = unsafe { &*state };
        let mut completed = VecDeque::with_capacity(st.completed_len);
        if st.completed_len > 0 {
            if st.completed.is_null() {
                return Err(MotionError {
                    code: LT_MOTION_ERR_NULL_PTR,
                    message: "null completed slice with non-zero length".to_string(),
                });
            }
            let slice = unsafe { slice::from_raw_parts(st.completed, st.completed_len) };
            for item in slice {
                completed.push_back(unsafe { item.to_owned() });
            }
        }
        let mut control = PostureControl {
            preparing: if st.has_preparing != 0 {
                Some(unsafe { st.preparing.to_owned() })
            } else {
                None
            },
            completed,
            hold: st.hold != 0,
            resume_when_standing: st.resume_when_standing != 0,
            accepted_at_ns: st.accepted_at_ns,
        };
        let req = unsafe { (*request).to_owned() };
        let zero_prod = unsafe { string_lossy_from_c(zero_producer) };
        let mut body = CPostureBody { ops: unsafe { &*ops } };
        let reply = control.request(&req, &mut body, &zero_prod, fresh_zero != 0, profile_busy != 0);
        Ok(Box::into_raw(Box::new(LtMotionPostureOutHandle {
            state: control,
            reply,
        })))
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_posture_out_reply(
    handle: *const LtMotionPostureOutHandle,
    ack_out: *mut LtMotionPostureAckView,
    new_request_out: *mut u8,
    has_result_out: *mut u8,
    result_out: *mut LtMotionBodyResultView,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null()
            || ack_out.is_null()
            || new_request_out.is_null()
            || has_result_out.is_null()
            || result_out.is_null()
        {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null pointer in posture_out_reply");
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            let h = &*handle;
            *ack_out = LtMotionPostureAckView::from_ack(&h.reply.ack);
            *new_request_out = u8::from(h.reply.new_request);
            if let Some(ref res) = h.reply.result {
                *has_result_out = 1;
                *result_out = LtMotionBodyResultView::from_result(res);
            } else {
                *has_result_out = 0;
            }
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_posture_out_state(
    handle: *const LtMotionPostureOutHandle,
    hold_out: *mut u8,
    resume_out: *mut u8,
    accepted_at_ns_out: *mut i64,
    has_preparing_out: *mut u8,
    preparing_out: *mut LtMotionPostureRequestView,
    completed_len_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null()
            || hold_out.is_null()
            || resume_out.is_null()
            || accepted_at_ns_out.is_null()
            || has_preparing_out.is_null()
            || preparing_out.is_null()
            || completed_len_out.is_null()
        {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null pointer in posture_out_state");
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            let st = &(*handle).state;
            *hold_out = u8::from(st.hold);
            *resume_out = u8::from(st.resume_when_standing);
            *accepted_at_ns_out = st.accepted_at_ns;
            if let Some(ref p) = st.preparing {
                *has_preparing_out = 1;
                *preparing_out = LtMotionPostureRequestView::from_req(p);
            } else {
                *has_preparing_out = 0;
            }
            *completed_len_out = st.completed.len();
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_posture_out_completed(
    handle: *const LtMotionPostureOutHandle,
    index: usize,
    ack_out: *mut LtMotionPostureAckView,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || ack_out.is_null() {
            set_last_error(
                LT_MOTION_ERR_NULL_PTR,
                "null pointer in posture_out_completed",
            );
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            let Some(ack) = (*handle).state.completed.get(index) else {
                set_last_error(LT_MOTION_ERR_INVALID_ARG, "completed index out of range");
                return LT_MOTION_ERR_INVALID_ARG;
            };
            *ack_out = LtMotionPostureAckView::from_ack(ack);
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_posture_out_destroy(handle: *mut LtMotionPostureOutHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_motion_posture_observe_body(
    hold_inout: *mut u8,
    resume_inout: *mut u8,
    accepted_at_ns: i64,
    fresh: u8,
    observed_at_ns: i64,
    posture: u32,
) -> i32 {
    ffi_guard(|| {
        if hold_inout.is_null() || resume_inout.is_null() {
            set_last_error(
                LT_MOTION_ERR_NULL_PTR,
                "null pointer in posture_observe_body",
            );
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            let mut ctrl = PostureControl {
                preparing: None,
                completed: VecDeque::new(),
                hold: *hold_inout != 0,
                resume_when_standing: *resume_inout != 0,
                accepted_at_ns,
            };
            let state = BodyState {
                fresh: fresh != 0,
                observed_at_ns,
                posture: Posture::from_u32(posture),
                ..BodyState::default()
            };
            ctrl.observe_body(&state);
            *hold_inout = u8::from(ctrl.hold);
            *resume_inout = u8::from(ctrl.resume_when_standing);
        }
        clear_last_error();
        LT_MOTION_OK
    })
}
