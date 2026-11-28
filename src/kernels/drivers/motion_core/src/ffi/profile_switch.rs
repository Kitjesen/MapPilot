use std::ffi::c_void;
use std::panic::{catch_unwind, AssertUnwindSafe};

use crate::common::{
    BodyAction, BodyResult, MotionError, Posture, ProfileState, LT_MOTION_ERR_NULL_PTR,
    LT_MOTION_OK,
};
use crate::profile_switch::{
    ProfileBody, ProfileRequest, ProfileStage, ProfileStatus, ProfileSwitch,
};

use super::{
    clear_last_error, ffi_guard, ffi_ptr_guard, set_last_error, string_lossy_from_c,
    LtMotionBodyResultSink, LtMotionProfileReadSink, LtMotionStr,
};

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMotionProfileStateIn {
    pub up: LtMotionStr,
    pub down: LtMotionStr,
    pub previous_profile: LtMotionStr,
    pub task_id: LtMotionStr,
    pub requirement: LtMotionStr,
    pub phase: LtMotionStr,
    pub requested_profile: LtMotionStr,
    pub active_profile: LtMotionStr,
    pub reason: LtMotionStr,
    pub stage: u32,
    pub posture_requested: u8,
    pub stopped: u8,
    pub motion_changed: u8,
    pub paused: u8,
    pub last_request_ns: i64,
    pub next_step_ns: i64,
    pub has_initial_motors_enabled: u8,
    pub initial_motors_enabled: u8,
    pub _pad: [u8; 6],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtMotionProfileBodyOps {
    pub ctx: *mut c_void,
    pub aborted: Option<extern "C" fn(ctx: *mut c_void) -> u8>,
    pub read_profile: Option<extern "C" fn(ctx: *mut c_void, sink: *mut LtMotionProfileReadSink)>,
    pub body_posture: Option<extern "C" fn(ctx: *mut c_void) -> u32>,
    pub stop: Option<extern "C" fn(ctx: *mut c_void, sink: *mut LtMotionBodyResultSink)>,
    pub act: Option<extern "C" fn(ctx: *mut c_void, action: u32, sink: *mut LtMotionBodyResultSink)>,
    pub motor_power:
        Option<extern "C" fn(ctx: *mut c_void, enabled: u8, sink: *mut LtMotionBodyResultSink)>,
    pub switch_profile: Option<
        extern "C" fn(ctx: *mut c_void, name: LtMotionStr, sink: *mut LtMotionBodyResultSink),
    >,
    pub refresh: Option<extern "C" fn(ctx: *mut c_void, sink: *mut LtMotionBodyResultSink)>,
}

pub struct LtMotionProfileOutHandle {
    state: ProfileSwitch,
}

struct CProfileBody<'a> {
    ops: &'a LtMotionProfileBodyOps,
}

impl ProfileBody for CProfileBody<'_> {
    fn aborted(&self) -> bool {
        self.ops.aborted.is_some_and(|f| f(self.ops.ctx) != 0)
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

    fn body_posture(&self) -> Posture {
        let raw = self.ops.body_posture.map_or(0, |f| f(self.ops.ctx));
        Posture::from_u32(raw)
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

    fn switch_profile(&mut self, profile: &str) -> BodyResult {
        let mut sink = LtMotionBodyResultSink {
            value: BodyResult::default(),
        };
        if let Some(f) = self.ops.switch_profile {
            f(self.ops.ctx, LtMotionStr::from_str(profile), &mut sink);
        }
        sink.value
    }

    fn refresh(&mut self) -> BodyResult {
        let mut sink = LtMotionBodyResultSink {
            value: BodyResult::default(),
        };
        if let Some(f) = self.ops.refresh {
            f(self.ops.ctx, &mut sink);
        }
        sink.value
    }
}

unsafe fn state_from_in(raw: &LtMotionProfileStateIn) -> ProfileSwitch {
    ProfileSwitch {
        up: string_lossy_from_c(raw.up),
        down: string_lossy_from_c(raw.down),
        previous_profile: string_lossy_from_c(raw.previous_profile),
        status: ProfileStatus {
            task_id: string_lossy_from_c(raw.task_id),
            requirement: string_lossy_from_c(raw.requirement),
            phase: string_lossy_from_c(raw.phase),
            requested_profile: string_lossy_from_c(raw.requested_profile),
            active_profile: string_lossy_from_c(raw.active_profile),
            reason: string_lossy_from_c(raw.reason),
        },
        stage: ProfileStage::from_u32(raw.stage).unwrap_or(ProfileStage::Idle),
        last_request_ns: raw.last_request_ns,
        next_step_ns: raw.next_step_ns,
        posture_requested: raw.posture_requested != 0,
        stopped: raw.stopped != 0,
        motion_changed: raw.motion_changed != 0,
        paused: raw.paused != 0,
        initial_motors_enabled: if raw.has_initial_motors_enabled != 0 {
            Some(raw.initial_motors_enabled != 0)
        } else {
            None
        },
    }
}

#[no_mangle]
pub extern "C" fn lt_motion_profile_request(
    state: *const LtMotionProfileStateIn,
    task_id: LtMotionStr,
    requirement: LtMotionStr,
    now_ns: i64,
) -> *mut LtMotionProfileOutHandle {
    ffi_ptr_guard(|| {
        if state.is_null() {
            return Err(MotionError {
                code: LT_MOTION_ERR_NULL_PTR,
                message: "null profile state".to_string(),
            });
        }
        let mut ps = unsafe { state_from_in(&*state) };
        let req = ProfileRequest {
            task_id: unsafe { string_lossy_from_c(task_id) },
            requirement: unsafe { string_lossy_from_c(requirement) },
        };
        ps.request(&req, now_ns);
        Ok(Box::into_raw(Box::new(LtMotionProfileOutHandle {
            state: ps,
        })))
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_profile_step(
    state: *const LtMotionProfileStateIn,
    ops: *const LtMotionProfileBodyOps,
    now_ns: i64,
    zero_command: u8,
) -> *mut LtMotionProfileOutHandle {
    ffi_ptr_guard(|| {
        if state.is_null() || ops.is_null() {
            return Err(MotionError {
                code: LT_MOTION_ERR_NULL_PTR,
                message: "null pointer in profile_step".to_string(),
            });
        }
        let mut ps = unsafe { state_from_in(&*state) };
        let mut body = CProfileBody { ops: unsafe { &*ops } };
        ps.step(&mut body, now_ns, zero_command != 0);
        Ok(Box::into_raw(Box::new(LtMotionProfileOutHandle {
            state: ps,
        })))
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_profile_cancel(
    state: *const LtMotionProfileStateIn,
    reason: LtMotionStr,
) -> *mut LtMotionProfileOutHandle {
    ffi_ptr_guard(|| {
        if state.is_null() {
            return Err(MotionError {
                code: LT_MOTION_ERR_NULL_PTR,
                message: "null profile state".to_string(),
            });
        }
        let mut ps = unsafe { state_from_in(&*state) };
        let r = unsafe { string_lossy_from_c(reason) };
        ps.cancel(r);
        Ok(Box::into_raw(Box::new(LtMotionProfileOutHandle {
            state: ps,
        })))
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_profile_reset_blocked(
    state: *const LtMotionProfileStateIn,
) -> *mut LtMotionProfileOutHandle {
    ffi_ptr_guard(|| {
        if state.is_null() {
            return Err(MotionError {
                code: LT_MOTION_ERR_NULL_PTR,
                message: "null profile state".to_string(),
            });
        }
        let mut ps = unsafe { state_from_in(&*state) };
        ps.reset_blocked();
        Ok(Box::into_raw(Box::new(LtMotionProfileOutHandle {
            state: ps,
        })))
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_profile_holds_motion(stage: u32, motion_changed: u8) -> u8 {
    let mut ps = ProfileSwitch::new("", "");
    ps.stage = ProfileStage::from_u32(stage).unwrap_or(ProfileStage::Idle);
    ps.motion_changed = motion_changed != 0;
    u8::from(ps.holds_motion())
}

#[no_mangle]
pub extern "C" fn lt_motion_profile_out_view(
    handle: *const LtMotionProfileOutHandle,
    out: *mut LtMotionProfileStateIn,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || out.is_null() {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null pointer in profile_out_view");
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            let ps = &(*handle).state;
            *out = LtMotionProfileStateIn {
                up: LtMotionStr::from_str(&ps.up),
                down: LtMotionStr::from_str(&ps.down),
                previous_profile: LtMotionStr::from_str(&ps.previous_profile),
                task_id: LtMotionStr::from_str(&ps.status.task_id),
                requirement: LtMotionStr::from_str(&ps.status.requirement),
                phase: LtMotionStr::from_str(&ps.status.phase),
                requested_profile: LtMotionStr::from_str(&ps.status.requested_profile),
                active_profile: LtMotionStr::from_str(&ps.status.active_profile),
                reason: LtMotionStr::from_str(&ps.status.reason),
                stage: ps.stage as u32,
                posture_requested: u8::from(ps.posture_requested),
                stopped: u8::from(ps.stopped),
                motion_changed: u8::from(ps.motion_changed),
                paused: u8::from(ps.paused),
                last_request_ns: ps.last_request_ns,
                next_step_ns: ps.next_step_ns,
                has_initial_motors_enabled: u8::from(ps.initial_motors_enabled.is_some()),
                initial_motors_enabled: u8::from(ps.initial_motors_enabled.unwrap_or(false)),
                _pad: [0; 6],
            };
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_profile_out_destroy(handle: *mut LtMotionProfileOutHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}
