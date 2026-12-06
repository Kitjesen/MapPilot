#![allow(clippy::too_many_arguments, clippy::missing_safety_doc)]

use std::ffi::{c_char, c_int, c_void};
use std::slice;
use std::time::Duration;

use lingtu_zenoh_bus::generated::{enums, messages as msg};

use crate::client::{make_request_id, now_boottime_ns, now_header, quat_from_yaw};

use super::types::*;
use super::{
    fill_nav_receipt, opt_cstr, stamp_to_s, with_handle, write_fixed,
    SEMANTIC_VIEW_MAX_CANDIDATES, SEMANTIC_VIEW_MAX_VIEWS,
};

// ============================================================================
// Navigation Command Exports
// ============================================================================

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_start_task(
    handle: *mut c_void,
    task_id: *const c_char,
    request_id: *const c_char,
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    map_id: *const c_char,
    map_content_epoch: i64,
    max_speed_mps: f64,
    acceptance_radius_m: f64,
    continue_motion: c_int,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::GOAL;
        req.task_id = opt_cstr(task_id);
        req.request_id = opt_cstr(request_id);
        req.goal = msg::Pose {
            position: msg::Point { x, y, z },
            orientation: quat_from_yaw(if yaw.is_finite() { yaw } else { 0.0 }),
        };
        req.map_id = opt_cstr(map_id);
        req.map_content_epoch = map_content_epoch;
        req.max_speed_mps = max_speed_mps;
        req.acceptance_radius_m = acceptance_radius_m;
        req.continue_motion = continue_motion != 0;
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        fill_nav_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_preview_plan(
    handle: *mut c_void,
    request_id: *const c_char,
    x: f64,
    y: f64,
    z: f64,
    acceptance_radius_m: f64,
    timeout_ms: c_int,
    result: *mut CPlanResult,
    points: *mut CPathPoint,
    point_capacity: u64,
) -> c_int {
    with_handle(handle, |c| {
        if result.is_null() {
            return Err("result pointer is null".to_owned());
        }
        let req_id = opt_cstr(request_id);
        if req_id.is_empty() {
            return Err("request_id is required".to_owned());
        }

        let cached = {
            let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
            st.pending_plans.remove(&req_id)
        };
        let pr = match cached {
            Some(found) => found,
            None => {
                let req = msg::PlanRequest {
                    header: now_header("map"),
                    request_id: req_id.clone(),
                    goal: msg::Point { x, y, z },
                    acceptance_radius_m,
                };
                c.plan_res_demux.exchange(
                    &req_id,
                    Duration::from_millis(timeout_ms.max(1) as u64),
                    Duration::from_millis(150),
                    Duration::from_millis(20),
                    || c.plan_req_pub.publish(&req),
                    |w| c.plan_res_sub.wait_take(w).map(|o| o.map(|(m, _)| m)),
                    || c.plan_res_sub.take().map(|o| o.map(|(m, _)| m)),
                    |res| res.request_id.as_str(),
                    format!("plan preview timed out (request_id={req_id})"),
                )?
            }
        };

        let dst = &mut *result;
        dst.timestamp_s = stamp_to_s(&pr.header.stamp);
        write_fixed(&mut dst.frame_id, &pr.header.frame_id);
        write_fixed(&mut dst.request_id, &pr.request_id);
        dst.feasible = i32::from(pr.feasible);
        dst.start_valid = i32::from(pr.start_valid);
        write_fixed(&mut dst.reason, &pr.reason);
        dst.elapsed_ms = pr.elapsed_ms;
        write_fixed(&mut dst.planner, &pr.planner);
        dst.start = CPathPoint {
            x: pr.start.x,
            y: pr.start.y,
            z: pr.start.z,
        };
        dst.goal = CPathPoint {
            x: pr.goal.x,
            y: pr.goal.y,
            z: pr.goal.z,
        };
        dst.point_count = pr.path.len() as u64;

        if pr.path.is_empty() {
            return Ok(1);
        }
        if points.is_null() || (point_capacity as usize) < pr.path.len() {
            let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
            st.pending_plans.insert(req_id, pr);
            return Ok(2);
        }
        let out_slice = slice::from_raw_parts_mut(points, pr.path.len());
        for (dst_p, src_p) in out_slice.iter_mut().zip(pr.path.iter()) {
            *dst_p = CPathPoint {
                x: src_p.x,
                y: src_p.y,
                z: src_p.z,
            };
        }
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_query_semantic_views(
    handle: *mut c_void,
    boot_id: *const c_char,
    map_id: *const c_char,
    map_content_epoch: i64,
    frame_id: *const c_char,
    frame_epoch: u64,
    reference_z: f64,
    camera_range_m: f64,
    camera_horizontal_fov_rad: f64,
    views: *const CSemanticCameraView,
    view_count: u32,
    timeout_ms: c_int,
    result: *mut CSemanticViewResult,
) -> c_int {
    with_handle(handle, |c| {
        if result.is_null() {
            return Err("result pointer is null".to_owned());
        }
        if view_count as usize > SEMANTIC_VIEW_MAX_VIEWS {
            return Err("view_count exceeds limit".to_owned());
        }
        let req_id = make_request_id("semview");
        let mut msg_views = Vec::with_capacity(view_count as usize);
        if view_count > 0 && !views.is_null() {
            for v in slice::from_raw_parts(views, view_count as usize) {
                msg_views.push(msg::SemanticCameraView {
                    x: v.x,
                    y: v.y,
                    yaw: v.yaw,
                    range_m: v.range_m,
                    horizontal_fov_rad: v.horizontal_fov_rad,
                });
            }
        }
        let req = msg::SemanticViewRequest {
            header: now_header(&opt_cstr(frame_id)),
            request_id: req_id.clone(),
            boot_id: opt_cstr(boot_id),
            map_id: opt_cstr(map_id),
            map_content_epoch,
            frame_epoch,
            reference_z,
            camera_range_m,
            camera_horizontal_fov_rad,
            views: msg_views,
        };
        let res = c.sem_res_demux.exchange(
            &req_id,
            Duration::from_millis(timeout_ms.max(1) as u64),
            Duration::from_millis(150),
            Duration::from_millis(20),
            || c.sem_req_pub.publish(&req),
            |w| c.sem_res_sub.wait_take(w).map(|o| o.map(|(m, _)| m)),
            || c.sem_res_sub.take().map(|o| o.map(|(m, _)| m)),
            |r| r.request_id.as_str(),
            format!("semantic view query timed out (request_id={req_id})"),
        )?;
        let dst = &mut *result;
        dst.timestamp_s = stamp_to_s(&res.header.stamp);
        write_fixed(&mut dst.frame_id, &res.header.frame_id);
        write_fixed(&mut dst.request_id, &res.request_id);
        write_fixed(&mut dst.boot_id, &res.boot_id);
        write_fixed(&mut dst.map_id, &res.map_id);
        dst.map_content_epoch = res.map_content_epoch;
        dst.frame_epoch = res.frame_epoch;
        dst.reference_z = res.reference_z;
        dst.available = i32::from(res.available);
        dst.geometry_exhausted = i32::from(res.geometry_exhausted);
        write_fixed(&mut dst.reason, &res.reason);
        let n = res.candidates.len().min(SEMANTIC_VIEW_MAX_CANDIDATES);
        dst.candidate_count = n as u32;
        for (slot, cand) in dst.candidates[..n].iter_mut().zip(res.candidates.iter()) {
            *slot = CSemanticViewCandidate {
                x: cand.position.x,
                y: cand.position.y,
                z: cand.position.z,
                yaw: cand.yaw,
                score: cand.score,
                route_cost_m: cand.route_cost_m,
                visible_cells: cand.visible_cells,
            };
        }
        Ok(0)
    })
}

unsafe fn task_lifecycle_cmd(
    handle: *mut c_void,
    kind: i32,
    task_id: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = kind;
        req.task_id = opt_cstr(task_id);
        req.request_id = opt_cstr(request_id);
        req.reason = opt_cstr(reason);
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        fill_nav_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_cancel_task(
    handle: *mut c_void,
    task_id: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    task_lifecycle_cmd(
        handle,
        enums::NavigationCommandKind::TASK_CANCEL,
        task_id,
        request_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_pause_task(
    handle: *mut c_void,
    task_id: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    task_lifecycle_cmd(
        handle,
        enums::NavigationCommandKind::PAUSE_TASK,
        task_id,
        request_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_resume_task(
    handle: *mut c_void,
    task_id: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    task_lifecycle_cmd(
        handle,
        enums::NavigationCommandKind::RESUME_TASK,
        task_id,
        request_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_select_planner(
    handle: *mut c_void,
    name: *const c_char,
    request_id: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::SELECT_PLANNER;
        req.local_planner = opt_cstr(name);
        req.request_id = opt_cstr(request_id);
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        fill_nav_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_configure_mode(
    handle: *mut c_void,
    control_mode: i32,
    teleop_local_planner: i32,
    map_path: *const c_char,
    map_id: *const c_char,
    map_content_epoch: i64,
    map_frame: *const c_char,
    mode_name: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::CONFIGURE_MODE;
        req.control_mode = control_mode;
        req.teleop_local_planner = teleop_local_planner != 0;
        req.map_path = opt_cstr(map_path);
        req.map_id = opt_cstr(map_id);
        req.map_content_epoch = map_content_epoch;
        req.map_frame = opt_cstr(map_frame);
        req.profile_name = opt_cstr(mode_name);
        req.request_id = opt_cstr(request_id);
        req.reason = opt_cstr(reason);
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        fill_nav_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_prewarm_map(
    handle: *mut c_void,
    map_path: *const c_char,
    map_id: *const c_char,
    map_content_epoch: i64,
    map_frame: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::PREWARM_MAP;
        req.map_path = opt_cstr(map_path);
        req.map_id = opt_cstr(map_id);
        req.map_content_epoch = map_content_epoch;
        req.map_frame = opt_cstr(map_frame);
        req.request_id = opt_cstr(request_id);
        req.reason = opt_cstr(reason);
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        fill_nav_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_slam_command(
    handle: *mut c_void,
    action: *const c_char,
    map_path: *const c_char,
    has_initial_pose: i32,
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    timeout_ms: c_int,
    request_id: *const c_char,
    response: *mut CSlamCommandResponse,
) -> c_int {
    with_handle(handle, |c| {
        if response.is_null() {
            return Err("response pointer is null".to_owned());
        }
        let mut req_id = opt_cstr(request_id);
        if req_id.is_empty() {
            req_id = make_request_id("slam");
        }
        let req = msg::RelocalizationRequest {
            request_id: req_id.clone(),
            action: opt_cstr(action),
            engine: String::new(),
            map_path: opt_cstr(map_path),
            has_initial_pose: has_initial_pose != 0,
            initial_pose: msg::Pose {
                position: msg::Point { x, y, z },
                orientation: quat_from_yaw(yaw),
            },
            timeout_s: (timeout_ms.max(100) as f64) * 1e-3,
        };
        let resp = c.slam_res_demux.exchange(
            &req_id,
            Duration::from_millis(timeout_ms.max(100) as u64),
            Duration::from_millis(200),
            Duration::from_millis(25),
            || c.slam_req_pub.publish(&req),
            |w| c.slam_res_sub.wait_take(w).map(|o| o.map(|(m, _)| m)),
            || c.slam_res_sub.take().map(|o| o.map(|(m, _)| m)),
            |r| r.request_id.as_str(),
            format!("slam command timed out (request_id={req_id})"),
        )?;
        let dst = &mut *response;
        dst.success = i32::from(resp.success);
        dst.map_loaded = i32::from(resp.map_loaded);
        write_fixed(&mut dst.request_id, &resp.request_id);
        write_fixed(&mut dst.action, &resp.action);
        write_fixed(&mut dst.engine, &resp.engine);
        write_fixed(&mut dst.state, &resp.state);
        write_fixed(&mut dst.message, &resp.message);
        dst.quality = resp.quality;
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_set_task_speed_limit(
    handle: *mut c_void,
    task_id: *const c_char,
    request_id: *const c_char,
    max_speed_mps: f64,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::TASK_SPEED_LIMIT;
        req.task_id = opt_cstr(task_id);
        req.request_id = opt_cstr(request_id);
        req.max_speed_mps = max_speed_mps;
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        fill_nav_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

unsafe fn simple_reason_cmd(
    handle: *mut c_void,
    kind: i32,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
) -> c_int {
    with_handle(handle, |c| {
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = kind;
        req.request_id = opt_cstr(request_id);
        req.reason = opt_cstr(reason);
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        if ack.accepted {
            Ok(0)
        } else {
            Err(if ack.reason.is_empty() {
                "command rejected".to_owned()
            } else {
                ack.reason
            })
        }
    })
}

unsafe fn reason_receipt_cmd(
    handle: *mut c_void,
    kind: i32,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = kind;
        req.request_id = opt_cstr(request_id);
        req.reason = opt_cstr(reason);
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        fill_nav_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_stop(
    handle: *mut c_void,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
) -> c_int {
    simple_reason_cmd(handle, enums::NavigationCommandKind::STOP, request_id, reason, timeout_ms)
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_estop(
    handle: *mut c_void,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
) -> c_int {
    simple_reason_cmd(handle, enums::NavigationCommandKind::ESTOP, request_id, reason, timeout_ms)
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_clear_estop(
    handle: *mut c_void,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
) -> c_int {
    simple_reason_cmd(
        handle,
        enums::NavigationCommandKind::CLEAR_ESTOP,
        request_id,
        reason,
        timeout_ms,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_resume_autonomy(
    handle: *mut c_void,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
) -> c_int {
    simple_reason_cmd(
        handle,
        enums::NavigationCommandKind::RESUME_AUTONOMY,
        request_id,
        reason,
        timeout_ms,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_resume_autonomy_with_receipt(
    handle: *mut c_void,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    reason_receipt_cmd(
        handle,
        enums::NavigationCommandKind::RESUME_AUTONOMY,
        request_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_stand(
    handle: *mut c_void,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    reason_receipt_cmd(
        handle,
        enums::NavigationCommandKind::STAND,
        request_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_sit(
    handle: *mut c_void,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    reason_receipt_cmd(
        handle,
        enums::NavigationCommandKind::SIT,
        request_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_enable_motors(
    handle: *mut c_void,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    reason_receipt_cmd(
        handle,
        enums::NavigationCommandKind::ENABLE_MOTORS,
        request_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_disable_motors(
    handle: *mut c_void,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    reason_receipt_cmd(
        handle,
        enums::NavigationCommandKind::DISABLE_MOTORS,
        request_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_switch_profile(
    handle: *mut c_void,
    request_id: *const c_char,
    name: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::SWITCH_PROFILE;
        req.request_id = opt_cstr(request_id);
        req.profile_name = opt_cstr(name);
        req.reason = opt_cstr(reason);
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        fill_nav_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_external_control(
    handle: *mut c_void,
    kind: i32,
    session_id: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = kind;
        req.external_session_id = opt_cstr(session_id);
        req.request_id = opt_cstr(request_id);
        req.reason = opt_cstr(reason);
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        fill_nav_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_external_frame(
    handle: *mut c_void,
    session_id: *const c_char,
    sequence: u64,
    input_window: u64,
    joints: *const CExternalJoint,
    count: u32,
) -> c_int {
    with_handle(handle, |c| {
        if joints.is_null() || count != 16 {
            return Err("external_frame requires 16 joints".to_owned());
        }
        let raw = slice::from_raw_parts(joints, 16);
        let mut out_joints: [msg::ExternalJointCommand; 16] = Default::default();
        for (dst, src) in out_joints.iter_mut().zip(raw.iter()) {
            *dst = msg::ExternalJointCommand {
                q: src.q,
                dq: src.dq,
                kp: src.kp,
                kd: src.kd,
                tau: src.tau,
            };
        }
        let cmd = msg::ExternalCommand {
            host_boot_id: c.host_boot_id.clone(),
            session_id: opt_cstr(session_id),
            frame_sequence: sequence,
            source_boottime_ns: now_boottime_ns(),
            input_window,
            heartbeat: false,
            joints: out_joints,
        };
        c.ext_cmd_pub.publish(&cmd)?;
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_external_heartbeat(
    handle: *mut c_void,
    session_id: *const c_char,
) -> c_int {
    with_handle(handle, |c| {
        let cmd = msg::ExternalCommand {
            host_boot_id: c.host_boot_id.clone(),
            session_id: opt_cstr(session_id),
            frame_sequence: 0,
            source_boottime_ns: now_boottime_ns(),
            input_window: 0,
            heartbeat: true,
            joints: Default::default(),
        };
        c.ext_cmd_pub.publish(&cmd)?;
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_external_status(
    handle: *mut c_void,
    state: *mut CExternalState,
) -> c_int {
    with_handle(handle, |c| {
        if state.is_null() {
            return Err("state pointer is null".to_owned());
        }
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        while let Ok(Some((es, _))) = c.ext_state_sub.take() {
            st.latest_ext_state = Some(es);
        }
        let Some(ref es) = st.latest_ext_state else {
            return Ok(0);
        };
        let dst = &mut *state;
        write_fixed(&mut dst.session_id, &es.session_id);
        dst.selected = u8::from(es.selected);
        dst.active = u8::from(es.active);
        dst.motors_enabled = u8::from(es.motors_enabled);
        dst.fresh = u8::from(es.fresh);
        dst.last_sequence = es.last_sequence;
        dst.joint_count = es.joint_count;
        write_fixed(&mut dst.reason, &es.reason);
        dst.input_window = es.input_window;
        dst.motor_disable_confirmed = u8::from(es.motor_disable_confirmed);
        Ok(1)
    })
}

