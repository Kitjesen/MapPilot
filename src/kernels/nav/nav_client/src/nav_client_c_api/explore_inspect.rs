#![allow(clippy::too_many_arguments, clippy::missing_safety_doc)]

use std::ffi::{c_char, c_int, c_uint, c_void};

use lingtu_zenoh_bus::generated::{enums, messages as msg};

use crate::client::{now_header, now_unix_ns};

use super::types::*;
use super::{fill_explore_receipt, fill_op_receipt, opt_cstr, with_handle};

// ============================================================================
// Exploration & Inspection Command Exports
// ============================================================================

unsafe fn simple_explore_cmd(
    handle: *mut c_void,
    kind: i32,
    request_id: *const c_char,
    exploration_run_id: *const c_char,
    product_session_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CExplorationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::ExplorationCommandRequest::default();
        req.kind = kind;
        req.request_id = opt_cstr(request_id);
        req.exploration_run_id = opt_cstr(exploration_run_id);
        req.product_session_id = opt_cstr(product_session_id);
        req.reason = opt_cstr(reason);
        let ack = c.send_explore_cmd(req, timeout_ms)?;
        fill_explore_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_start_exploration(
    handle: *mut c_void,
    request_id: *const c_char,
    exploration_run_id: *const c_char,
    product_session_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CExplorationCommandReceipt,
) -> c_int {
    simple_explore_cmd(
        handle,
        enums::ExplorationCommandKind::START,
        request_id,
        exploration_run_id,
        product_session_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_pause_exploration(
    handle: *mut c_void,
    request_id: *const c_char,
    exploration_run_id: *const c_char,
    product_session_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CExplorationCommandReceipt,
) -> c_int {
    simple_explore_cmd(
        handle,
        enums::ExplorationCommandKind::PAUSE,
        request_id,
        exploration_run_id,
        product_session_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_resume_exploration(
    handle: *mut c_void,
    request_id: *const c_char,
    exploration_run_id: *const c_char,
    product_session_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CExplorationCommandReceipt,
) -> c_int {
    simple_explore_cmd(
        handle,
        enums::ExplorationCommandKind::RESUME,
        request_id,
        exploration_run_id,
        product_session_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_stop_exploration(
    handle: *mut c_void,
    request_id: *const c_char,
    exploration_run_id: *const c_char,
    product_session_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CExplorationCommandReceipt,
) -> c_int {
    simple_explore_cmd(
        handle,
        enums::ExplorationCommandKind::STOP,
        request_id,
        exploration_run_id,
        product_session_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_set_directed_exploration_target(
    handle: *mut c_void,
    request_id: *const c_char,
    exploration_run_id: *const c_char,
    x: f64,
    y: f64,
    ttl_s: f64,
    product_session_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CExplorationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::ExplorationCommandRequest::default();
        req.kind = enums::ExplorationCommandKind::SET_DIRECTED_TARGET;
        req.request_id = opt_cstr(request_id);
        req.exploration_run_id = opt_cstr(exploration_run_id);
        req.product_session_id = opt_cstr(product_session_id);
        req.has_directed_target = true;
        req.directed_target_x = x;
        req.directed_target_y = y;
        req.directed_target_ttl_s = ttl_s;
        req.reason = opt_cstr(reason);
        let ack = c.send_explore_cmd(req, timeout_ms)?;
        fill_explore_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_clear_directed_exploration_target(
    handle: *mut c_void,
    request_id: *const c_char,
    exploration_run_id: *const c_char,
    product_session_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CExplorationCommandReceipt,
) -> c_int {
    simple_explore_cmd(
        handle,
        enums::ExplorationCommandKind::CLEAR_DIRECTED_TARGET,
        request_id,
        exploration_run_id,
        product_session_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_configure_exploration_route(
    handle: *mut c_void,
    request_id: *const c_char,
    route: *const c_char,
    product_session_id: *const c_char,
    map_id: *const c_char,
    map_content_epoch: i64,
    map_frame: *const c_char,
    occupancy_path: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CExplorationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::ExplorationCommandRequest::default();
        req.kind = enums::ExplorationCommandKind::CONFIGURE_ROUTE;
        req.request_id = opt_cstr(request_id);
        req.route = opt_cstr(route);
        req.product_session_id = opt_cstr(product_session_id);
        req.map_id = opt_cstr(map_id);
        req.map_content_epoch = map_content_epoch;
        req.map_frame = opt_cstr(map_frame);
        req.occupancy_path = opt_cstr(occupancy_path);
        req.reason = opt_cstr(reason);
        let ack = c.send_explore_cmd(req, timeout_ms)?;
        fill_explore_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_start_inspection_task(
    handle: *mut c_void,
    task_id: *const c_char,
    request_id: *const c_char,
    route_id: *const c_char,
    route_revision: u64,
    timeout_ms: c_int,
) -> c_int {
    with_handle(handle, |c| {
        let req = msg::InspectionTaskRequest {
            header: now_header("map"),
            task_id: opt_cstr(task_id),
            request_id: opt_cstr(request_id),
            kind: enums::InspectionCommandKind::START,
            route_id: opt_cstr(route_id),
            route_revision,
            reason: String::new(),
        };
        let ack = c.send_inspection_cmd(req, timeout_ms)?;
        if ack.accepted {
            Ok(0)
        } else {
            Err(ack.reason)
        }
    })
}

unsafe fn inspection_lifecycle_cmd(
    handle: *mut c_void,
    kind: i32,
    task_id: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
) -> c_int {
    with_handle(handle, |c| {
        let req = msg::InspectionTaskRequest {
            header: now_header("map"),
            task_id: opt_cstr(task_id),
            request_id: opt_cstr(request_id),
            kind,
            route_id: String::new(),
            route_revision: 0,
            reason: opt_cstr(reason),
        };
        let ack = c.send_inspection_cmd(req, timeout_ms)?;
        if ack.accepted {
            Ok(0)
        } else {
            Err(ack.reason)
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_pause_inspection_task(
    handle: *mut c_void,
    task_id: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
) -> c_int {
    inspection_lifecycle_cmd(
        handle,
        enums::InspectionCommandKind::PAUSE,
        task_id,
        request_id,
        reason,
        timeout_ms,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_resume_inspection_task(
    handle: *mut c_void,
    task_id: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
) -> c_int {
    inspection_lifecycle_cmd(
        handle,
        enums::InspectionCommandKind::RESUME,
        task_id,
        request_id,
        reason,
        timeout_ms,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_cancel_inspection_task(
    handle: *mut c_void,
    task_id: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
) -> c_int {
    inspection_lifecycle_cmd(
        handle,
        enums::InspectionCommandKind::CANCEL,
        task_id,
        request_id,
        reason,
        timeout_ms,
    )
}

// ============================================================================
// Operator Motion Exports
// ============================================================================

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_operator_motion_claim(
    handle: *mut c_void,
    request_id: *const c_char,
    source_id: *const c_char,
    source_epoch: u64,
    sequence: u64,
    lease_ttl_ms: c_uint,
    timeout_ms: c_int,
    receipt: *mut COperatorMotionReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let req = msg::OperatorMotionControl {
            header: now_header("map"),
            source_id: opt_cstr(source_id),
            source_epoch,
            source_sequence: sequence,
            request_id: opt_cstr(request_id),
            action: enums::OperatorMotionAction::CLAIM,
            lease_ttl_ms,
            reason: "claim".to_owned(),
        };
        let ack = c.send_op_ctrl(req, timeout_ms)?;
        fill_op_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_operator_motion_sample(
    handle: *mut c_void,
    request_id: *const c_char,
    source_id: *const c_char,
    source_epoch: u64,
    sequence: u64,
    deadman: c_int,
    manual_mode: c_int,
    vx: f64,
    vy: f64,
    wz: f64,
    freshness_budget_ms: c_uint,
    _timeout_ms: c_int,
) -> c_int {
    with_handle(handle, |c| {
        let sample = msg::OperatorMotionSample {
            header: now_header("map"),
            source_id: opt_cstr(source_id),
            source_epoch,
            source_sequence: sequence,
            request_id: opt_cstr(request_id),
            deadman: deadman != 0,
            manual_mode: manual_mode != 0,
            velocity: msg::Twist {
                linear: msg::Vector3 { x: vx, y: vy, z: 0.0 },
                angular: msg::Vector3 { x: 0.0, y: 0.0, z: wz },
            },
            freshness_budget_ms,
            source_stamp_ns: now_unix_ns(),
        };
        c.op_sample_pub.publish(&sample)?;
        Ok(0)
    })
}

unsafe fn op_reason_ctrl(
    handle: *mut c_void,
    action: i32,
    request_id: *const c_char,
    source_id: *const c_char,
    source_epoch: u64,
    sequence: u64,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut COperatorMotionReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let req = msg::OperatorMotionControl {
            header: now_header("map"),
            source_id: opt_cstr(source_id),
            source_epoch,
            source_sequence: sequence,
            request_id: opt_cstr(request_id),
            action,
            lease_ttl_ms: 0,
            reason: opt_cstr(reason),
        };
        let ack = c.send_op_ctrl(req, timeout_ms)?;
        fill_op_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_operator_motion_hold(
    handle: *mut c_void,
    request_id: *const c_char,
    source_id: *const c_char,
    source_epoch: u64,
    sequence: u64,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut COperatorMotionReceipt,
) -> c_int {
    op_reason_ctrl(
        handle,
        enums::OperatorMotionAction::HOLD,
        request_id,
        source_id,
        source_epoch,
        sequence,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_operator_motion_release(
    handle: *mut c_void,
    request_id: *const c_char,
    source_id: *const c_char,
    source_epoch: u64,
    sequence: u64,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut COperatorMotionReceipt,
) -> c_int {
    op_reason_ctrl(
        handle,
        enums::OperatorMotionAction::RELEASE,
        request_id,
        source_id,
        source_epoch,
        sequence,
        reason,
        timeout_ms,
        receipt,
    )
}

