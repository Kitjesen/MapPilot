use std::ffi::{c_char, CStr, CString};

use crate::catch_c;
use crate::nav_fsm::{
    self, GoalReplanIdentity, LtNavFsmBlockedRegion, LtNavFsmConfig, MapIdentity, NavDecision,
    NavFsm, NavGoal, NavTransitionLog, LT_FSM_CFG_OK,
};

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtNavFsmGoal {
    pub task_id: *const c_char,
    pub request_id: *const c_char,
    pub active_goal_epoch: u64,
    pub map_id: *const c_char,
    pub map_content_epoch: i64,
    pub map_frame_id: *const c_char,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtNavFsmDecision {
    pub action: i32,
    pub _pad: i32,
    pub reason: *const c_char,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtNavFsmTransition {
    pub prev_state: i32,
    pub next_state: i32,
    pub recoveries: i32,
    pub max_recoveries: i32,
    pub reason: *const c_char,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtNavFsmSnapshot {
    pub state: i32,
    pub backoff_pending: u8,
    pub replan_in_flight: u8,
    pub has_map_identity: u8,
    pub _pad0: u8,
    pub recoveries: i32,
    pub max_recoveries: i32,
    pub active_goal_epoch: u64,
    pub map_content_epoch: i64,
    pub deadline_s: f64,
    pub task_id: *const c_char,
    pub request_id: *const c_char,
    pub map_id: *const c_char,
    pub map_frame_id: *const c_char,
    pub reason: *const c_char,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtNavFsmOverlay {
    pub revision: u64,
    pub frame_epoch: u64,
    pub obstacle_generation: u64,
    pub regions: *const LtNavFsmBlockedRegion,
    pub region_count: usize,
}

pub struct LtNavFsmHandle {
    fsm: NavFsm,
    // CString caches keep returned `*const c_char` pointers valid until the next call on this handle.
    last_reason: CString,
    snap_task_id: CString,
    snap_request_id: CString,
    snap_map_id: CString,
    snap_map_frame_id: CString,
    snap_reason: CString,
    overlay_regions: Vec<LtNavFsmBlockedRegion>,
    last_transitions: Vec<(NavTransitionLog, CString)>,
}

fn cstr_to_string(ptr: *const c_char) -> String {
    if ptr.is_null() {
        return String::new();
    }
    unsafe { CStr::from_ptr(ptr) }
        .to_string_lossy()
        .into_owned()
}

fn to_cstring(s: &str) -> CString {
    CString::new(s).unwrap_or_else(|_| {
        let cleaned: Vec<u8> = s.bytes().filter(|&b| b != 0).collect();
        CString::new(cleaned).unwrap_or_default()
    })
}

fn unpack_goal(raw: &LtNavFsmGoal) -> NavGoal {
    NavGoal {
        task_id: cstr_to_string(raw.task_id),
        request_id: cstr_to_string(raw.request_id),
        active_goal_epoch: raw.active_goal_epoch,
        map_identity: MapIdentity {
            map_id: cstr_to_string(raw.map_id),
            content_epoch: raw.map_content_epoch,
            frame_id: cstr_to_string(raw.map_frame_id),
        },
    }
}

impl LtNavFsmHandle {
    fn store_decision(&mut self, dec: NavDecision) -> LtNavFsmDecision {
        let transitions = self.fsm.take_transitions();
        self.last_transitions = transitions
            .into_iter()
            .map(|t| {
                let cs = to_cstring(&t.reason);
                (t, cs)
            })
            .collect();
        self.last_reason = to_cstring(&dec.reason);
        LtNavFsmDecision {
            action: dec.action,
            _pad: 0,
            reason: self.last_reason.as_ptr(),
        }
    }

    fn store_transitions_only(&mut self) {
        let transitions = self.fsm.take_transitions();
        self.last_transitions = transitions
            .into_iter()
            .map(|t| {
                let cs = to_cstring(&t.reason);
                (t, cs)
            })
            .collect();
    }
}

#[no_mangle]
pub extern "C" fn lt_nav_fsm_state_name(state: i32) -> *const c_char {
    nav_fsm::nav_state_cstr(state).as_ptr() as *const c_char
}

#[no_mangle]
/// # Safety
/// `config` may be null (uses default config); `out_err` may be null.
pub unsafe extern "C" fn lt_nav_fsm_create(
    config: *const LtNavFsmConfig,
    out_err: *mut i32,
) -> *mut LtNavFsmHandle {
    catch_c(std::ptr::null_mut(), || {
        let cfg = config.as_ref().copied().unwrap_or_default();
        match NavFsm::new(cfg) {
            Ok(fsm) => {
                if let Some(err) = out_err.as_mut() {
                    *err = LT_FSM_CFG_OK;
                }
                Box::into_raw(Box::new(LtNavFsmHandle {
                    fsm,
                    last_reason: to_cstring("idle"),
                    snap_task_id: CString::default(),
                    snap_request_id: CString::default(),
                    snap_map_id: CString::default(),
                    snap_map_frame_id: CString::default(),
                    snap_reason: to_cstring("idle"),
                    overlay_regions: Vec::new(),
                    last_transitions: Vec::new(),
                }))
            }
            Err(code) => {
                if let Some(err) = out_err.as_mut() {
                    *err = code;
                }
                std::ptr::null_mut()
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or previously returned by `lt_nav_fsm_create`/`lt_nav_fsm_clone`.
pub unsafe extern "C" fn lt_nav_fsm_clone(
    handle: *const LtNavFsmHandle,
) -> *mut LtNavFsmHandle {
    catch_c(std::ptr::null_mut(), || {
        let Some(src) = handle.as_ref() else {
            return std::ptr::null_mut();
        };
        Box::into_raw(Box::new(LtNavFsmHandle {
            fsm: src.fsm.clone(),
            last_reason: src.last_reason.clone(),
            snap_task_id: src.snap_task_id.clone(),
            snap_request_id: src.snap_request_id.clone(),
            snap_map_id: src.snap_map_id.clone(),
            snap_map_frame_id: src.snap_map_frame_id.clone(),
            snap_reason: src.snap_reason.clone(),
            overlay_regions: src.overlay_regions.clone(),
            last_transitions: src.last_transitions.clone(),
        }))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or previously returned by `lt_nav_fsm_create`.
pub unsafe extern "C" fn lt_nav_fsm_destroy(handle: *mut LtNavFsmHandle) {
    catch_c((), || {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_nav_fsm_transition_count(handle: *const LtNavFsmHandle) -> usize {
    catch_c(0, || handle.as_ref().map_or(0, |h| h.last_transitions.len()))
}

#[no_mangle]
/// # Safety
/// `handle` and `out` must be valid non-null pointers; `index < lt_nav_fsm_transition_count(handle)`.
pub unsafe extern "C" fn lt_nav_fsm_transition_get(
    handle: *const LtNavFsmHandle,
    index: usize,
    out: *mut LtNavFsmTransition,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(dst)) = (handle.as_ref(), out.as_mut()) else {
            return -1;
        };
        let Some((t, cs)) = h.last_transitions.get(index) else {
            return -1;
        };
        *dst = LtNavFsmTransition {
            prev_state: t.prev_state,
            next_state: t.next_state,
            recoveries: t.recoveries,
            max_recoveries: t.max_recoveries,
            reason: cs.as_ptr(),
        };
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `goal`, and `out` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_fsm_observe_goal(
    handle: *mut LtNavFsmHandle,
    goal: *const LtNavFsmGoal,
    now_s: f64,
    out: *mut LtNavFsmDecision,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(g), Some(dst)) = (handle.as_mut(), goal.as_ref(), out.as_mut()) else {
            return -1;
        };
        let dec = h.fsm.observe_goal(&unpack_goal(g), now_s);
        *dst = h.store_decision(dec);
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `pos` (3 `f64`s) must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_fsm_observe_progress(
    handle: *mut LtNavFsmHandle,
    pos: *const f64,
) -> i32 {
    catch_c(-1, || {
        let Some(h) = handle.as_mut() else {
            return -1;
        };
        if pos.is_null() {
            return -1;
        }
        h.fsm.observe_progress([*pos, *pos.add(1), *pos.add(2)]);
        h.store_transitions_only();
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `goal`, and `out` must be valid non-null pointers. `pos` and `trigger_reason` may be null.
pub unsafe extern "C" fn lt_nav_fsm_on_trigger(
    handle: *mut LtNavFsmHandle,
    goal: *const LtNavFsmGoal,
    kind: i32,
    pos: *const f64,
    now_s: f64,
    stop_confirmed: u8,
    trigger_reason: *const c_char,
    out: *mut LtNavFsmDecision,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(g), Some(dst)) = (handle.as_mut(), goal.as_ref(), out.as_mut()) else {
            return -1;
        };
        let pos_opt = if pos.is_null() {
            None
        } else {
            Some([*pos, *pos.add(1), *pos.add(2)])
        };
        let reason_str = cstr_to_string(trigger_reason);
        let dec = h.fsm.on_trigger(
            &unpack_goal(g),
            kind,
            pos_opt,
            now_s,
            stop_confirmed != 0,
            &reason_str,
        );
        *dst = h.store_decision(dec);
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `goal`, and `out` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_fsm_arm_replan(
    handle: *mut LtNavFsmHandle,
    goal: *const LtNavFsmGoal,
    now_s: f64,
    stop_confirmed: u8,
    min_backoff_s: f64,
    out: *mut LtNavFsmDecision,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(g), Some(dst)) = (handle.as_mut(), goal.as_ref(), out.as_mut()) else {
            return -1;
        };
        let dec = h
            .fsm
            .arm_replan(&unpack_goal(g), now_s, stop_confirmed != 0, min_backoff_s);
        *dst = h.store_decision(dec);
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `goal`, and `out` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_fsm_tick_planning(
    handle: *mut LtNavFsmHandle,
    goal: *const LtNavFsmGoal,
    now_s: f64,
    out: *mut LtNavFsmDecision,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(g), Some(dst)) = (handle.as_mut(), goal.as_ref(), out.as_mut()) else {
            return -1;
        };
        let dec = h.fsm.tick_planning(&unpack_goal(g), now_s);
        *dst = h.store_decision(dec);
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `goal`, and `out` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_fsm_on_plan_done(
    handle: *mut LtNavFsmHandle,
    goal: *const LtNavFsmGoal,
    now_s: f64,
    success: u8,
    out: *mut LtNavFsmDecision,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(g), Some(dst)) = (handle.as_mut(), goal.as_ref(), out.as_mut()) else {
            return -1;
        };
        let dec = h.fsm.on_plan_done(&unpack_goal(g), now_s, success != 0);
        *dst = h.store_decision(dec);
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid non-null pointer.
pub unsafe extern "C" fn lt_nav_fsm_sync_paused(
    handle: *mut LtNavFsmHandle,
    has_goal: u8,
    now_s: f64,
    planner_busy: u8,
) -> u8 {
    catch_c(0, || {
        let Some(h) = handle.as_mut() else {
            return 0;
        };
        let was_rec = h.fsm.sync_paused(has_goal != 0, now_s, planner_busy != 0);
        h.store_transitions_only();
        u8::from(was_rec)
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `goal`, and `out` must be valid non-null pointers. `reason` may be null.
pub unsafe extern "C" fn lt_nav_fsm_cancel(
    handle: *mut LtNavFsmHandle,
    goal: *const LtNavFsmGoal,
    now_s: f64,
    reason: *const c_char,
    out: *mut LtNavFsmDecision,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(g), Some(dst)) = (handle.as_mut(), goal.as_ref(), out.as_mut()) else {
            return -1;
        };
        let r = cstr_to_string(reason);
        let dec = h.fsm.cancel(&unpack_goal(g), now_s, &r);
        *dst = h.store_decision(dec);
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_nav_fsm_reset(handle: *mut LtNavFsmHandle) {
    catch_c((), || {
        if let Some(h) = handle.as_mut() {
            h.fsm.reset();
            h.store_transitions_only();
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle`, `trigger_goal`, and `robot_pos` (3 `f64`s) must be valid non-null pointers.
/// `blocked_point` may be null; if non-null must point to 3 readable `f64`s.
pub unsafe extern "C" fn lt_nav_fsm_record_blockage(
    handle: *mut LtNavFsmHandle,
    trigger_goal: *const LtNavFsmGoal,
    blocked_point: *const f64,
    has_blocked_radius: u8,
    blocked_radius_m: f64,
    obstacle_generation: u64,
    robot_pos: *const f64,
    robot_radius_m: f64,
    body_offset_m: f64,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(tg)) = (handle.as_mut(), trigger_goal.as_ref()) else {
            return -1;
        };
        if robot_pos.is_null() {
            return -1;
        }
        let g = unpack_goal(tg);
        let id = GoalReplanIdentity {
            task_id: g.task_id,
            request_id: g.request_id,
            map_identity: g.map_identity,
        };
        let bp = if blocked_point.is_null() {
            None
        } else {
            Some([*blocked_point, *blocked_point.add(1), *blocked_point.add(2)])
        };
        let br = if has_blocked_radius != 0 {
            Some(blocked_radius_m)
        } else {
            None
        };
        let rpos = [*robot_pos, *robot_pos.add(1), *robot_pos.add(2)];
        h.fsm.record_blockage(
            &id,
            bp,
            br,
            obstacle_generation,
            rpos,
            robot_radius_m,
            body_offset_m,
        );
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `out` must be valid non-null pointers. Returned region slice stays valid until next
/// call to `lt_nav_fsm_build_overlay` or `lt_nav_fsm_destroy`.
pub unsafe extern "C" fn lt_nav_fsm_build_overlay(
    handle: *mut LtNavFsmHandle,
    frame_epoch: u64,
    obstacle_generation: u64,
    out: *mut LtNavFsmOverlay,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(dst)) = (handle.as_mut(), out.as_mut()) else {
            return -1;
        };
        let ov = h.fsm.build_overlay(frame_epoch, obstacle_generation);
        h.overlay_regions = ov.blocked_regions;
        *dst = LtNavFsmOverlay {
            revision: ov.revision,
            frame_epoch: ov.frame_epoch,
            obstacle_generation: ov.obstacle_generation,
            regions: if h.overlay_regions.is_empty() {
                std::ptr::null()
            } else {
                h.overlay_regions.as_ptr()
            },
            region_count: h.overlay_regions.len(),
        };
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_nav_fsm_recovering(handle: *const LtNavFsmHandle) -> u8 {
    catch_c(0, || {
        handle.as_ref().map_or(0, |h| u8::from(h.fsm.recovering()))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_nav_fsm_recovery_enabled(handle: *const LtNavFsmHandle) -> u8 {
    catch_c(0, || {
        handle
            .as_ref()
            .map_or(0, |h| u8::from(h.fsm.recovery_enabled()))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_nav_fsm_attempt_active(handle: *const LtNavFsmHandle) -> u8 {
    catch_c(0, || {
        handle
            .as_ref()
            .map_or(0, |h| u8::from(h.fsm.attempt_active()))
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `out` must be valid non-null pointers. Returned string pointers stay valid until
/// next call to `lt_nav_fsm_snapshot` or `lt_nav_fsm_destroy`.
pub unsafe extern "C" fn lt_nav_fsm_snapshot(
    handle: *mut LtNavFsmHandle,
    out: *mut LtNavFsmSnapshot,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(dst)) = (handle.as_mut(), out.as_mut()) else {
            return -1;
        };
        let snap = h.fsm.snapshot();
        h.snap_task_id = to_cstring(&snap.task_id);
        h.snap_request_id = to_cstring(&snap.request_id);
        h.snap_reason = to_cstring(&snap.reason);
        let (has_map, map_epoch) = if let Some(ref m) = snap.map_identity {
            h.snap_map_id = to_cstring(&m.map_id);
            h.snap_map_frame_id = to_cstring(&m.frame_id);
            (1u8, m.content_epoch)
        } else {
            h.snap_map_id = CString::default();
            h.snap_map_frame_id = CString::default();
            (0u8, 0)
        };
        *dst = LtNavFsmSnapshot {
            state: snap.state,
            backoff_pending: u8::from(snap.backoff_pending),
            replan_in_flight: u8::from(snap.replan_in_flight),
            has_map_identity: has_map,
            _pad0: 0,
            recoveries: snap.recoveries,
            max_recoveries: snap.max_recoveries,
            active_goal_epoch: snap.active_goal_epoch,
            map_content_epoch: map_epoch,
            deadline_s: snap.deadline_s,
            task_id: h.snap_task_id.as_ptr(),
            request_id: h.snap_request_id.as_ptr(),
            map_id: h.snap_map_id.as_ptr(),
            map_frame_id: h.snap_map_frame_id.as_ptr(),
            reason: h.snap_reason.as_ptr(),
        };
        0
    })
}
