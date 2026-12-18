//! Navigation goal/cancel/status and autonomous exploration control routes.

use std::fs;
use std::path::Path;
use std::sync::Arc;
use std::time::Instant;

use axum::extract::{Path as AxumPath, State};
use axum::response::Response;
use http::{HeaderMap, StatusCode};
use lingtu_zenoh_bus::generated::enums;
use serde::Deserialize;
use serde_json::{json, Value};

use crate::http_util::{
    caller_client_id, error_response, is_safe_id, json_response, unix_now_s,
    JsonBody, OptionalJsonBody,
};
use crate::state::{GatewayState, GoalDispatch, NavTaskRecord};
use crate::zenoh_bridge::{nav_status_file, traversability_status_file};

#[derive(Debug, Deserialize)]
pub struct GoalRequest {
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: Option<f64>,
    #[serde(default)]
    pub yaw: Option<f64>,
    #[serde(default)]
    pub task_id: Option<String>,
    #[serde(default)]
    pub acceptance_radius_m: Option<f64>,
    #[serde(default)]
    pub max_speed_mps: Option<f64>,
    #[serde(default)]
    pub continue_motion: bool,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct CancelRequest {
    #[serde(default)]
    pub task_id: Option<String>,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct ExplorationRequest {
    #[serde(default)]
    pub route: Option<String>,
    #[serde(default, alias = "map_name")]
    pub map_id: Option<String>,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

// Resolve omitted 2D goal/preview/waypoint Z to live robot elevation instead of forcing 0.0 underground.
pub(crate) fn resolve_goal_z(state: &GatewayState, z: Option<f64>) -> f64 {
    if let Some(v) = z {
        return v;
    }
    let tel = state.telemetry.read();
    if tel.odom.updated_at.is_some() {
        let (_, _, rz, _, _, _) = GatewayState::resolved_odom_pose(&tel);
        if rz.is_finite() {
            return rz;
        }
    }
    0.0
}

pub async fn post_nav_goal(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<GoalRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    if !req.x.is_finite()
        || !req.y.is_finite()
        || req.z.is_some_and(|v| !v.is_finite())
        || req.yaw.is_some_and(|y| !y.is_finite())
    {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_goal",
            "goal coordinates must be finite",
        );
    }
    let goal_z = resolve_goal_z(&state, req.z);
    if state.is_estop_latched() {
        return error_response(
            StatusCode::CONFLICT,
            "estop_latched",
            "Cannot dispatch goal while E-stop is latched",
        );
    }

    let task_id = match req.task_id.filter(|s| !s.trim().is_empty()) {
        Some(raw) => {
            let trimmed = raw.trim().to_owned();
            if !is_safe_id(&trimmed) {
                return error_response(
                    StatusCode::BAD_REQUEST,
                    "invalid_task_id",
                    "task_id must start with an ASCII alphanumeric character",
                );
            }
            trimmed
        }
        None => format!("goal-{}", uuid::Uuid::new_v4()),
    };
    let dispatch = GoalDispatch {
        x: req.x,
        y: req.y,
        z: goal_z,
        yaw: req.yaw,
        task_id: task_id.clone(),
        acceptance_radius_m: req.acceptance_radius_m.unwrap_or(0.0),
        max_speed_mps: req.max_speed_mps.unwrap_or(0.0),
        continue_motion: req.continue_motion,
    };

    let backend = Arc::clone(&state.backend);
    let dispatch_clone = dispatch.clone();
    let res = tokio::task::spawn_blocking(move || backend.send_nav_goal(&dispatch_clone)).await;

    match res {
        Ok(Ok(outcome)) if outcome.accepted => {
            let now = unix_now_s();
            {
                let mut tel = state.telemetry.write();
                tel.nav.lifecycle_state = enums::NavigationLifecycle::PLANNING;
                tel.nav.active_task_id = outcome.task_id.clone();
                tel.nav.active_request_id = outcome.request_id.clone();
                tel.nav.progress = 0.0;
                tel.nav.failure_code.clear();
                tel.nav.goal = Some([req.x, req.y, goal_z, req.yaw.unwrap_or(0.0)]);
                tel.nav.updated_at = Some(Instant::now());
            }
            record_nav_task(
                &state,
                NavTaskRecord {
                    task_id: outcome.task_id.clone(),
                    request_id: outcome.request_id.clone(),
                    state: "PLANNING".to_owned(),
                    goal: [req.x, req.y, goal_z, req.yaw.unwrap_or(0.0)],
                    acceptance_radius_m: dispatch.acceptance_radius_m,
                    max_speed_mps: dispatch.max_speed_mps,
                    created_at: now,
                    updated_at: now,
                    reason: outcome.reason.clone(),
                },
            );
            state.runtime_logs.record(
                &format!("Navigation goal dispatched: {}", outcome.task_id),
                "ok",
                "nav",
                &format!("({:.2}, {:.2}, {:.2})", req.x, req.y, goal_z),
                "navigation",
            );
            let nav_status = {
                let tel = state.telemetry.read();
                state.navigation_status_json_locked(&tel, now)
            };
            state.emit_event("navigation_status", nav_status);
            let payload = json!({
                "ok": true,
                "accepted": true,
                "task_id": outcome.task_id,
                "request_id": outcome.request_id,
                "command": {
                    "accepted": true,
                    "task_id": outcome.task_id,
                    "request_id": outcome.request_id,
                    "reason": outcome.reason,
                },
                "goal": {"x": req.x, "y": req.y, "z": goal_z, "yaw": req.yaw.unwrap_or(0.0)},
                "reason": outcome.reason,
            });
            state.emit_event("goal", payload.clone());
            json_response(StatusCode::OK, payload)
        }
        Ok(Ok(outcome)) => error_response(StatusCode::CONFLICT, "goal_rejected", outcome.reason),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "goal_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "goal_error",
            format!("goal dispatch failed: {err}"),
        ),
    }
}

pub async fn post_nav_cancel(
    State(state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<CancelRequest>,
) -> Response {
    let task_id = req.task_id.unwrap_or_default();
    let reason = req.reason.unwrap_or_else(|| "operator cancel".to_owned());
    let backend = Arc::clone(&state.backend);
    let tid_clone = task_id.clone();
    let reason_clone = reason.clone();
    let res = tokio::task::spawn_blocking(move || {
        backend.send_nav_simple(
            enums::NavigationCommandKind::TASK_CANCEL,
            &tid_clone,
            &reason_clone,
        )
    })
    .await;

    match res {
        Ok(Ok(outcome)) => {
            {
                let mut tel = state.telemetry.write();
                tel.nav.lifecycle_state = enums::NavigationLifecycle::CANCELLED;
                tel.nav.goal = None;
                tel.nav.updated_at = Some(Instant::now());
            }
            let payload = json!({
                "ok": true,
                "accepted": outcome.accepted,
                "request_id": outcome.request_id,
                "task_id": outcome.task_id,
                "reason": outcome.reason,
            });
            state.emit_event("navigation_cancelled", payload.clone());
            json_response(StatusCode::OK, payload)
        }
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "cancel_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "cancel_error",
            format!("cancel dispatch failed: {err}"),
        ),
    }
}

pub async fn post_nav_resume(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<CancelRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    if state.is_estop_latched() {
        return error_response(
            StatusCode::CONFLICT,
            "estop_latched",
            "Cannot resume navigation while E-stop is latched",
        );
    }
    let task_id = req.task_id.unwrap_or_default();
    let reason = req.reason.unwrap_or_else(|| "operator resume".to_owned());
    let backend = Arc::clone(&state.backend);
    let res = tokio::task::spawn_blocking(move || {
        backend.send_nav_simple(
            enums::NavigationCommandKind::RESUME_AUTONOMY,
            &task_id,
            &reason,
        )
    })
    .await;

    match res {
        Ok(Ok(outcome)) if outcome.accepted => json_response(
            StatusCode::OK,
            json!({
                "ok": true,
                "accepted": true,
                "request_id": outcome.request_id,
                "reason": outcome.reason,
            }),
        ),
        Ok(Ok(outcome)) => error_response(StatusCode::CONFLICT, "resume_rejected", outcome.reason),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "resume_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "resume_error",
            format!("resume dispatch failed: {err}"),
        ),
    }
}

pub async fn get_nav_status(State(state): State<Arc<GatewayState>>) -> Response {
    let tel = state.telemetry.read();
    json_response(
        StatusCode::OK,
        state.navigation_status_json_locked(&tel, unix_now_s()),
    )
}

pub async fn post_exploration_start(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<ExplorationRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    if state.is_estop_latched() {
        return error_response(
            StatusCode::CONFLICT,
            "estop_latched",
            "Cannot start exploration while E-stop is latched",
        );
    }
    let route = req.route.unwrap_or_else(|| "live".to_owned());
    let map_id = req.map_id.unwrap_or_default();
    let reason = req
        .reason
        .unwrap_or_else(|| "operator start exploration".to_owned());
    let run_id = format!("exp-run-{}", uuid::Uuid::new_v4().simple());
    let product_session_id = state.product_session_id.clone();
    let backend = Arc::clone(&state.backend);
    let route_c = route.clone();
    let map_c = map_id.clone();
    let run_c = run_id.clone();
    let sess_c = product_session_id.clone();
    let res = tokio::task::spawn_blocking(move || {
        backend.send_explore_start(&run_c, &sess_c, &route_c, &map_c, &reason)
    })
    .await;

    match res {
        Ok(Ok(outcome)) if outcome.accepted => {
            let effective_run_id = if outcome.task_id.is_empty() {
                run_id
            } else {
                outcome.task_id
            };
            {
                let mut tel = state.telemetry.write();
                tel.exploration.active = true;
                tel.exploration.run_id = effective_run_id.clone();
                tel.exploration.product_session_id = product_session_id.clone();
                tel.exploration.state = "running".to_owned();
                tel.exploration.route = route.clone();
                tel.exploration.map_id = map_id.clone();
                tel.exploration.reason = outcome.reason.clone();
                tel.exploration.updated_at = Some(Instant::now());
            }
            let payload = json!({
                "ok": true,
                "accepted": true,
                "active": true,
                "run_id": effective_run_id,
                "product_session_id": product_session_id,
                "state": "running",
                "route": route,
                "map_id": map_id,
                "request_id": outcome.request_id,
            });
            state.emit_event("exploration", payload.clone());
            json_response(StatusCode::OK, payload)
        }
        Ok(Ok(outcome)) => {
            error_response(StatusCode::CONFLICT, "exploration_rejected", outcome.reason)
        }
        Ok(Err(err)) => {
            error_response(StatusCode::SERVICE_UNAVAILABLE, "exploration_failed", err)
        }
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "exploration_error",
            format!("exploration start failed: {err}"),
        ),
    }
}

pub async fn post_exploration_stop(
    State(state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<ExplorationRequest>,
) -> Response {
    let reason = req
        .reason
        .unwrap_or_else(|| "operator stop exploration".to_owned());
    let Some((run_id, product_session_id)) = state.active_explore_identity() else {
        {
            let mut tel = state.telemetry.write();
            tel.exploration.active = false;
            tel.exploration.state = "idle".to_owned();
            tel.exploration.updated_at = Some(Instant::now());
        }
        return json_response(
            StatusCode::OK,
            json!({
                "ok": true,
                "accepted": true,
                "active": false,
                "state": "idle",
                "reason": "exploration_already_stopped",
            }),
        );
    };
    let backend = Arc::clone(&state.backend);
    let run_c = run_id.clone();
    let sess_c = product_session_id.clone();
    let res = tokio::task::spawn_blocking(move || {
        backend.send_explore_stop(&run_c, &sess_c, &reason)
    })
    .await;

    match res {
        Ok(Ok(outcome)) if outcome.accepted => {
            {
                let mut tel = state.telemetry.write();
                tel.exploration.active = false;
                tel.exploration.state = "cancelled".to_owned();
                tel.exploration.reason = outcome.reason.clone();
                tel.exploration.updated_at = Some(Instant::now());
            }
            let payload = json!({
                "ok": true,
                "accepted": true,
                "active": false,
                "run_id": run_id,
                "product_session_id": product_session_id,
                "state": "cancelled",
                "request_id": outcome.request_id,
                "reason": outcome.reason,
            });
            state.emit_event("exploration", payload.clone());
            json_response(StatusCode::OK, payload)
        }
        Ok(Ok(outcome)) => {
            error_response(StatusCode::CONFLICT, "exploration_stop_rejected", outcome.reason)
        }
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "exploration_stop_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "exploration_stop_error",
            format!("exploration stop failed: {err}"),
        ),
    }
}

pub async fn get_exploration_status(State(state): State<Arc<GatewayState>>) -> Response {
    let snap_path = crate::zenoh_bridge::explore_status_file();
    let live_snap = tokio::task::spawn_blocking(move || {
        crate::zenoh_bridge::read_fresh_status_file(&snap_path, "stamp_s", 6.0)
    })
    .await
    .ok()
    .flatten();

    let estop_latched = state.is_estop_latched();
    let tel = state.telemetry.read();

    let snap_frontier_clusters = live_snap
        .as_ref()
        .and_then(|s| {
            s.get("frontier_count")
                .and_then(Value::as_u64)
                .or_else(|| s.pointer("/planner/frontier_clusters").and_then(Value::as_u64))
        });
    let snap_frontier_cells = live_snap
        .as_ref()
        .and_then(|s| {
            s.get("frontier_cells")
                .and_then(Value::as_u64)
                .or_else(|| s.pointer("/planner/frontier_cells").and_then(Value::as_u64))
        });
    let snap_active = live_snap
        .as_ref()
        .map(crate::zenoh_bridge::explore_snapshot_active);
    let snap_ready = live_snap
        .as_ref()
        .and_then(|s| s.get("ready").and_then(Value::as_bool));
    let snap_reason = live_snap
        .as_ref()
        .and_then(|s| s.get("reason").and_then(Value::as_str))
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned);
    let snap_state = live_snap
        .as_ref()
        .and_then(|s| s.get("state").and_then(Value::as_str))
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned);

    let active = tel.exploration.active || snap_active.unwrap_or(false);
    let state_str = if tel.exploration.active || tel.exploration.state != "idle" {
        tel.exploration.state.clone()
    } else {
        snap_state.unwrap_or_else(|| tel.exploration.state.clone())
    };
    let reason = if !tel.exploration.reason.is_empty() {
        tel.exploration.reason.clone()
    } else {
        snap_reason.clone().unwrap_or_default()
    };
    let frontier_count = snap_frontier_clusters
        .or(tel.exploration.frontier_count)
        .unwrap_or(0);
    let frontier_cells = snap_frontier_cells
        .or(tel.exploration.frontier_cells)
        .unwrap_or(0);

    let mut blockers = tel.exploration.blockers.clone();
    if estop_latched && !blockers.iter().any(|b| b == "estop_latched") {
        blockers.push("estop_latched".to_owned());
    }
    if snap_ready == Some(false) {
        let b = snap_reason
            .filter(|r| !r.is_empty())
            .unwrap_or_else(|| "exploration_not_ready".to_owned());
        if !blockers.iter().any(|x| x == &b) {
            blockers.push(b);
        }
    }
    let can_start = tel
        .exploration
        .can_start
        .unwrap_or(!active && blockers.is_empty());

    json_response(
        StatusCode::OK,
        json!({
            "available": true,
            "backend": "tare",
            "exploring": active,
            "active": active,
            "run_id": tel.exploration.run_id,
            "state": state_str,
            "route": tel.exploration.route,
            "map_id": tel.exploration.map_id,
            "reason": reason,
            "frontier_count": frontier_count,
            "frontier_cells": frontier_cells,
            "can_start": can_start,
            "blockers": blockers,
            "tare": {
                "runtime": "native_dds",
                "active": active,
                "frontier_count": frontier_count,
                "frontier_cells": frontier_cells,
            },
        }),
    )
}

fn record_nav_task(state: &GatewayState, record: NavTaskRecord) {
    let mut tasks = state.nav_tasks.write();
    tasks.retain(|t| t.task_id != record.task_id);
    tasks.push(record);
    if tasks.len() > 200 {
        let excess = tasks.len() - 200;
        tasks.drain(0..excess);
    }
}

fn update_nav_task_state(state: &GatewayState, task_id: &str, new_state: &str, reason: &str) {
    let mut tasks = state.nav_tasks.write();
    if let Some(t) = tasks.iter_mut().find(|t| t.task_id == task_id) {
        t.state = new_state.to_owned();
        t.updated_at = unix_now_s();
        if !reason.is_empty() {
            t.reason = reason.to_owned();
        }
    }
}

#[derive(Debug, Deserialize)]
pub struct PlanPreviewRequest {
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: Option<f64>,
    #[serde(default)]
    pub acceptance_radius_m: Option<f64>,
    #[serde(default)]
    pub timeout_s: Option<f64>,
}

#[derive(Debug, Deserialize)]
pub struct GoalCandidateRequest {
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: Option<f64>,
    #[serde(default)]
    pub yaw: Option<f64>,
    #[serde(default)]
    pub label: Option<String>,
    #[serde(default)]
    pub preview: bool,
    #[serde(default)]
    pub acceptance_radius_m: Option<f64>,
}

#[derive(Debug, Default, Deserialize)]
pub struct TaskControlRequest {
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Deserialize)]
pub struct DirectedExploreRequest {
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: f64,
    #[serde(default)]
    pub ttl_s: Option<f64>,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

fn read_json_shm(path: &Path) -> Option<Value> {
    if !path.is_file() {
        return None;
    }
    fs::read_to_string(path)
        .ok()
        .and_then(|s| serde_json::from_str::<Value>(&s).ok())
}

pub async fn get_nav_dds_snapshot(State(state): State<Arc<GatewayState>>) -> Response {
    let nav_path = nav_status_file();
    let trav_path = traversability_status_file();
    let (mut nav_endpoint, trav_endpoint) = tokio::task::spawn_blocking(move || {
        (read_json_shm(&nav_path), read_json_shm(&trav_path))
    })
    .await
    .unwrap_or((None, None));
    if let Some(Value::Object(ref mut ep)) = nav_endpoint {
        ep.entry("planning_frame_id".to_owned())
            .or_insert_with(|| json!("map"));
        let active_local = ep
            .get("local_path_points")
            .and_then(Value::as_u64)
            .unwrap_or(0)
            >= 2;
        if let Some(Value::Object(ref mut ll)) = ep.get_mut("last_local") {
            ll.entry("tracking".to_owned())
                .or_insert_with(|| json!({"active": active_local}));
        }
    }

    let tel = state.telemetry.read();
    let global_pts: Vec<Value> = tel
        .nav
        .global_path
        .iter()
        .map(|p| json!({"x": p[0], "y": p[1], "z": p[2], "frame_id": "map"}))
        .collect();
    let local_pts: Vec<Value> = tel
        .nav
        .local_path
        .iter()
        .map(|p| json!({"x": p[0], "y": p[1], "z": p[2], "frame_id": "map"}))
        .collect();
    let nav_state = json!({
        "state": GatewayState::nav_lifecycle_name(tel.nav.lifecycle_state),
        "lifecycle_state": tel.nav.lifecycle_state,
        "control_mode": GatewayState::control_mode_name(tel.nav.control_mode),
        "active_task_id": tel.nav.active_task_id,
        "active_request_id": tel.nav.active_request_id,
        "map_id": tel.nav.map_id,
        "progress": tel.nav.progress,
        "authority": tel.nav.authority,
        "hold_reason": tel.nav.hold_reason,
        "failure_code": tel.nav.failure_code,
    });
    let cmd_vel = nav_endpoint
        .as_ref()
        .and_then(|ep| ep.get("final_cmd_vel"))
        .and_then(Value::as_object)
        .map(|c| {
            json!({
                "frame_id": "base_link",
                "linear": {
                    "x": c.get("vx").and_then(Value::as_f64).unwrap_or(0.0),
                    "y": c.get("vy").and_then(Value::as_f64).unwrap_or(0.0),
                    "z": 0.0,
                },
                "angular": {
                    "x": 0.0,
                    "y": 0.0,
                    "z": c.get("wz").and_then(Value::as_f64).unwrap_or(0.0),
                },
                "active_source": "native_nav_endpoint",
                "final_output_confirmed": nav_endpoint
                    .as_ref()
                    .and_then(|e| e.get("publish_cmd_vel"))
                    .and_then(Value::as_bool)
                    .unwrap_or(false),
            })
        });

    json_response(
        StatusCode::OK,
        json!({
            "schema_version": "lingtu.navigation.dds_snapshot.v1",
            "global_path": {"count": global_pts.len(), "points": global_pts, "frame_id": "map"},
            "local_path": {"count": local_pts.len(), "points": local_pts, "frame_id": "map"},
            "cmd_vel": cmd_vel,
            "nav_endpoint": nav_endpoint,
            "traversability_endpoint": trav_endpoint,
            "navigation_state": nav_state,
            "ts": unix_now_s(),
        }),
    )
}

fn plan_preview_json(
    plan: &crate::state::PlanPreviewOutcome,
    requested_goal: [f64; 3],
    ts: f64,
) -> Value {
    let distance_m: f64 = plan
        .path
        .windows(2)
        .map(|seg| {
            let dx = seg[1][0] - seg[0][0];
            let dy = seg[1][1] - seg[0][1];
            let dz = seg[1][2] - seg[0][2];
            (dx * dx + dy * dy + dz * dz).sqrt()
        })
        .sum();
    let path: Vec<Value> = plan
        .path
        .iter()
        .map(|p| json!({"x": p[0], "y": p[1], "z": p[2]}))
        .collect();
    let reasons = if plan.reason.is_empty() {
        json!([])
    } else {
        json!([plan.reason])
    };
    json!({
        "schema_version": 1,
        "ok": true,
        "read_only": true,
        "motion_published": false,
        "frame_id": "map",
        "feasible": plan.feasible,
        "start_valid": plan.start_valid,
        "reason": plan.reason,
        "reasons": reasons,
        "elapsed_ms": plan.elapsed_ms,
        "planner": plan.planner,
        "start": {"x": plan.start[0], "y": plan.start[1], "z": plan.start[2]},
        "goal": {"x": requested_goal[0], "y": requested_goal[1], "z": requested_goal[2]},
        "path": path,
        "path_points": plan.path.len(),
        "count": plan.path.len(),
        "distance_m": distance_m,
        "ts": ts,
    })
}

pub async fn post_nav_plan(
    State(state): State<Arc<GatewayState>>,
    JsonBody(req): JsonBody<PlanPreviewRequest>,
) -> Response {
    if !req.x.is_finite()
        || !req.y.is_finite()
        || req.z.is_some_and(|v| !v.is_finite())
        || req.acceptance_radius_m.is_some_and(|v| !v.is_finite() || v < 0.0)
        || req.timeout_s.is_some_and(|v| !v.is_finite() || v <= 0.0)
    {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_plan_request",
            "Plan preview coordinates must be finite",
        );
    }
    let backend = Arc::clone(&state.backend);
    let radius = req.acceptance_radius_m.unwrap_or(0.5);
    let timeout_s = req.timeout_s.unwrap_or(3.0).clamp(0.2, 15.0);
    let (x, y, z) = (req.x, req.y, resolve_goal_z(&state, req.z));
    let res = tokio::task::spawn_blocking(move || {
        backend.send_plan_preview(x, y, z, radius, timeout_s)
    })
    .await;

    match res {
        Ok(Ok(plan)) => json_response(
            StatusCode::OK,
            plan_preview_json(&plan, [x, y, z], unix_now_s()),
        ),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "plan_preview_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "plan_preview_error",
            format!("plan preview task failed: {err}"),
        ),
    }
}

pub async fn post_nav_goal_candidate(
    State(state): State<Arc<GatewayState>>,
    JsonBody(req): JsonBody<GoalCandidateRequest>,
) -> Response {
    let ts = unix_now_s();
    if !req.x.is_finite()
        || !req.y.is_finite()
        || req.z.is_some_and(|v| !v.is_finite())
        || req.yaw.is_some_and(|y| !y.is_finite())
    {
        return json_response(
            StatusCode::OK,
            json!({
                "schema_version": 1,
                "ok": false,
                "status": "invalid",
                "motion_published": false,
                "target": Value::Null,
                "preview": Value::Null,
                "reasons": ["goal candidate coordinates must be finite"],
                "error": "goal candidate coordinates must be finite",
                "ts": ts,
            }),
        );
    }
    let goal_z = resolve_goal_z(&state, req.z);

    let target = json!({
        "x": req.x,
        "y": req.y,
        "z": goal_z,
        "yaw": req.yaw.unwrap_or(0.0),
        "label": req.label,
        "frame_id": "map",
        "ts": ts,
    });

    if !req.preview {
        return json_response(
            StatusCode::OK,
            json!({
                "schema_version": 1,
                "ok": true,
                "status": "constructed",
                "motion_published": false,
                "target": target,
                "preview": Value::Null,
                "reasons": [],
                "error": Value::Null,
                "ts": ts,
            }),
        );
    }

    let backend = Arc::clone(&state.backend);
    let radius = req.acceptance_radius_m.unwrap_or(0.5);
    let (x, y, z) = (req.x, req.y, goal_z);
    let res =
        tokio::task::spawn_blocking(move || backend.send_plan_preview(x, y, z, radius, 3.0)).await;
    match res {
        Ok(Ok(plan)) => {
            let status = if plan.feasible {
                "preview_feasible"
            } else {
                "preview_infeasible"
            };
            let reasons = if plan.reason.is_empty() {
                Vec::<String>::new()
            } else {
                vec![plan.reason.clone()]
            };
            let preview = plan_preview_json(&plan, [x, y, z], ts);
            json_response(
                StatusCode::OK,
                json!({
                    "schema_version": 1,
                    "ok": true,
                    "status": status,
                    "motion_published": false,
                    "target": target,
                    "preview": preview,
                    "reasons": reasons,
                    "error": Value::Null,
                    "ts": ts,
                }),
            )
        }
        Ok(Err(err)) => json_response(
            StatusCode::OK,
            json!({
                "schema_version": 1,
                "ok": false,
                "status": "preview_unavailable",
                "motion_published": false,
                "target": target,
                "preview": Value::Null,
                "reasons": [err.clone()],
                "error": err,
                "ts": ts,
            }),
        ),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "goal_candidate_error",
            format!("goal candidate preview failed: {err}"),
        ),
    }
}

pub async fn get_nav_tasks(State(state): State<Arc<GatewayState>>) -> Response {
    let tasks: Vec<NavTaskRecord> = state.nav_tasks.read().iter().rev().cloned().collect();
    let active_task_id = state.telemetry.read().nav.active_task_id.clone();
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "active_task_id": if active_task_id.is_empty() { Value::Null } else { Value::String(active_task_id) },
            "count": tasks.len(),
            "tasks": tasks,
            "ts": unix_now_s(),
        }),
    )
}

pub async fn post_nav_tasks(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<GoalRequest>,
) -> Response {
    post_nav_goal(State(state), headers, JsonBody(req)).await
}

fn task_status_object(
    task_id: &str,
    request_id: &str,
    state_name: &str,
    reason: &str,
) -> Value {
    let code = match state_name {
        "PLANNING" => enums::NavigationLifecycle::PLANNING,
        "EXECUTING" => enums::NavigationLifecycle::EXECUTING,
        "PAUSED" => enums::NavigationLifecycle::PAUSED,
        "RECOVERING" => enums::NavigationLifecycle::RECOVERING,
        "SUCCESS" => enums::NavigationLifecycle::SUCCESS,
        "FAILED" => enums::NavigationLifecycle::FAILED,
        "CANCELLED" => enums::NavigationLifecycle::CANCELLED,
        _ => enums::NavigationLifecycle::IDLE,
    };
    json!({
        "task_id": task_id,
        "request_id": request_id,
        "lifecycle_state": code,
        "lifecycle_state_name": state_name,
        "state_name": state_name,
        "reason": reason,
    })
}

pub async fn get_nav_task(
    State(state): State<Arc<GatewayState>>,
    AxumPath(task_id): AxumPath<String>,
) -> Response {
    if !is_safe_id(&task_id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_task_id",
            "Invalid navigation task_id",
        );
    }
    if let Some(record) = state
        .nav_tasks
        .read()
        .iter()
        .find(|t| t.task_id == task_id)
        .cloned()
    {
        let status = task_status_object(
            &record.task_id,
            &record.request_id,
            &record.state,
            &record.reason,
        );
        return json_response(
            StatusCode::OK,
            json!({
                "ok": true,
                "found": true,
                "task_id": record.task_id,
                "request_id": record.request_id,
                "state": record.state,
                "status": status,
                "goal": {"x": record.goal[0], "y": record.goal[1], "z": record.goal[2], "yaw": record.goal[3]},
                "acceptance_radius_m": record.acceptance_radius_m,
                "max_speed_mps": record.max_speed_mps,
                "created_at": record.created_at,
                "updated_at": record.updated_at,
                "reason": record.reason,
                "task": record,
            }),
        );
    }
    let tel = state.telemetry.read();
    if !tel.nav.active_task_id.is_empty() && tel.nav.active_task_id == task_id {
        let state_name = GatewayState::nav_lifecycle_name(tel.nav.lifecycle_state);
        let status = task_status_object(
            &tel.nav.active_task_id,
            &tel.nav.active_request_id,
            state_name,
            &tel.nav.hold_reason,
        );
        return json_response(
            StatusCode::OK,
            json!({
                "ok": true,
                "found": true,
                "task_id": tel.nav.active_task_id,
                "request_id": tel.nav.active_request_id,
                "state": state_name,
                "status": status,
                "progress": tel.nav.progress,
                "goal": tel.nav.goal.map(|g| json!({"x": g[0], "y": g[1], "z": g[2], "yaw": g[3]})),
                "reason": tel.nav.hold_reason,
            }),
        );
    }
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "found": false,
            "task_id": task_id,
            "status": Value::Null,
        }),
    )
}

pub async fn get_nav_goal_status(
    State(state): State<Arc<GatewayState>>,
    AxumPath(request_id): AxumPath<String>,
) -> Response {
    let clean = request_id.trim();
    if clean.is_empty() || clean.len() > 128 {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_request_id",
            "Invalid navigation request_id",
        );
    }
    if let Some(record) = state
        .nav_tasks
        .read()
        .iter()
        .rev()
        .find(|t| t.request_id == clean)
        .cloned()
    {
        let status = task_status_object(
            &record.task_id,
            &record.request_id,
            &record.state,
            &record.reason,
        );
        return json_response(
            StatusCode::OK,
            json!({
                "ok": true,
                "found": true,
                "request_id": record.request_id,
                "task_id": record.task_id,
                "state": record.state,
                "status": status,
                "task": record,
            }),
        );
    }
    let tel = state.telemetry.read();
    if !tel.nav.active_request_id.is_empty() && tel.nav.active_request_id == clean {
        let state_name = GatewayState::nav_lifecycle_name(tel.nav.lifecycle_state);
        let status = task_status_object(
            &tel.nav.active_task_id,
            &tel.nav.active_request_id,
            state_name,
            &tel.nav.hold_reason,
        );
        return json_response(
            StatusCode::OK,
            json!({
                "ok": true,
                "found": true,
                "request_id": tel.nav.active_request_id,
                "task_id": tel.nav.active_task_id,
                "state": state_name,
                "status": status,
            }),
        );
    }
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "found": false,
            "request_id": clean,
            "status": Value::Null,
        }),
    )
}

#[derive(Debug, Deserialize)]
pub struct TaskSpeedLimitRequest {
    #[serde(alias = "speed", alias = "max_speed")]
    pub max_speed_mps: f64,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

pub async fn post_nav_task_speed_limit(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    AxumPath(task_id): AxumPath<String>,
    JsonBody(req): JsonBody<TaskSpeedLimitRequest>,
) -> Response {
    if !is_safe_id(&task_id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_task_id",
            "Invalid navigation task_id",
        );
    }
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    if !req.max_speed_mps.is_finite() || req.max_speed_mps <= 0.0 || req.max_speed_mps > 5.0 {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_speed",
            "max_speed_mps must be finite and within (0.0, 5.0]",
        );
    }
    let reason = req
        .reason
        .unwrap_or_else(|| format!("task {task_id} speed limit {:.2}", req.max_speed_mps));
    let backend = Arc::clone(&state.backend);
    let speed = req.max_speed_mps;
    let task_id_owned = task_id.clone();
    let res = tokio::task::spawn_blocking(move || {
        backend.set_task_speed_limit(&task_id_owned, speed, &reason)
    })
    .await;
    match res {
        Ok(Ok(outcome)) if outcome.accepted => {
            {
                let mut tasks = state.nav_tasks.write();
                if let Some(t) = tasks.iter_mut().find(|t| t.task_id == task_id) {
                    t.max_speed_mps = speed;
                    t.updated_at = unix_now_s();
                }
            }
            json_response(
                StatusCode::OK,
                json!({
                    "ok": true,
                    "accepted": true,
                    "task_id": task_id,
                    "max_speed_mps": speed,
                    "request_id": outcome.request_id,
                    "reason": outcome.reason,
                }),
            )
        }
        Ok(Ok(outcome)) => error_response(StatusCode::CONFLICT, "speed_limit_rejected", outcome.reason),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "speed_limit_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "speed_limit_error",
            format!("task speed limit failed: {err}"),
        ),
    }
}

pub async fn post_nav_task_cancel(
    State(state): State<Arc<GatewayState>>,
    AxumPath(task_id): AxumPath<String>,
    OptionalJsonBody(req): OptionalJsonBody<TaskControlRequest>,
) -> Response {
    if !is_safe_id(&task_id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_task_id",
            "Invalid navigation task_id",
        );
    }
    let reason = req.reason.unwrap_or_else(|| "operator task cancel".to_owned());
    let backend = Arc::clone(&state.backend);
    let tid_c = task_id.clone();
    let reason_c = reason.clone();
    let res = tokio::task::spawn_blocking(move || {
        backend.send_nav_simple(enums::NavigationCommandKind::TASK_CANCEL, &tid_c, &reason_c)
    })
    .await;

    match res {
        Ok(Ok(outcome)) if outcome.accepted => {
            update_nav_task_state(&state, &task_id, "CANCELLED", &reason);
            {
                let mut tel = state.telemetry.write();
                if tel.nav.active_task_id == task_id {
                    tel.nav.lifecycle_state = enums::NavigationLifecycle::CANCELLED;
                    tel.nav.goal = None;
                    tel.nav.updated_at = Some(Instant::now());
                }
            }
            let payload = json!({
                "ok": true,
                "accepted": outcome.accepted,
                "status": "cancel_requested",
                "task_id": task_id,
                "request_id": outcome.request_id,
                "state": "CANCELLED",
                "reason": outcome.reason,
            });
            state.emit_event("navigation_cancelled", payload.clone());
            json_response(StatusCode::OK, payload)
        }
        Ok(Ok(outcome)) => error_response(StatusCode::CONFLICT, "cancel_rejected", outcome.reason),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "cancel_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "cancel_error",
            format!("task cancel failed: {err}"),
        ),
    }
}

pub async fn post_nav_task_pause(
    State(state): State<Arc<GatewayState>>,
    AxumPath(task_id): AxumPath<String>,
    OptionalJsonBody(req): OptionalJsonBody<TaskControlRequest>,
) -> Response {
    if !is_safe_id(&task_id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_task_id",
            "Invalid navigation task_id",
        );
    }
    let reason = req.reason.unwrap_or_else(|| "operator task pause".to_owned());
    let backend = Arc::clone(&state.backend);
    let tid_c = task_id.clone();
    let reason_c = reason.clone();
    let res = tokio::task::spawn_blocking(move || {
        backend.send_nav_simple(enums::NavigationCommandKind::PAUSE_TASK, &tid_c, &reason_c)
    })
    .await;

    match res {
        Ok(Ok(outcome)) if outcome.accepted => {
            update_nav_task_state(&state, &task_id, "PAUSED", &reason);
            {
                let mut tel = state.telemetry.write();
                if tel.nav.active_task_id == task_id {
                    tel.nav.lifecycle_state = enums::NavigationLifecycle::PAUSED;
                    tel.nav.updated_at = Some(Instant::now());
                }
            }
            let payload = json!({
                "ok": true,
                "accepted": true,
                "status": "pause_requested",
                "task_id": task_id,
                "request_id": outcome.request_id,
                "state": "PAUSED",
                "reason": outcome.reason,
            });
            state.emit_event("navigation_paused", payload.clone());
            json_response(StatusCode::ACCEPTED, payload)
        }
        Ok(Ok(outcome)) => error_response(StatusCode::CONFLICT, "pause_rejected", outcome.reason),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "pause_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "pause_error",
            format!("task pause failed: {err}"),
        ),
    }
}

pub async fn post_nav_task_resume(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    AxumPath(task_id): AxumPath<String>,
    OptionalJsonBody(req): OptionalJsonBody<TaskControlRequest>,
) -> Response {
    if !is_safe_id(&task_id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_task_id",
            "Invalid navigation task_id",
        );
    }
    if let Err(resp) = state.check_control_lease(caller_client_id(req.client_id.as_deref(), &headers)) {
        return resp;
    }
    if state.is_estop_latched() {
        return error_response(
            StatusCode::CONFLICT,
            "estop_latched",
            "Cannot resume navigation task while E-stop is latched",
        );
    }
    let reason = req.reason.unwrap_or_else(|| "operator task resume".to_owned());
    let backend = Arc::clone(&state.backend);
    let tid_c = task_id.clone();
    let reason_c = reason.clone();
    let res = tokio::task::spawn_blocking(move || {
        backend.send_nav_simple(enums::NavigationCommandKind::RESUME_TASK, &tid_c, &reason_c)
    })
    .await;

    match res {
        Ok(Ok(outcome)) if outcome.accepted => {
            update_nav_task_state(&state, &task_id, "EXECUTING", &reason);
            {
                let mut tel = state.telemetry.write();
                if tel.nav.active_task_id == task_id {
                    tel.nav.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
                    tel.nav.updated_at = Some(Instant::now());
                }
            }
            let payload = json!({
                "ok": true,
                "accepted": true,
                "status": "resume_requested",
                "task_id": task_id,
                "request_id": outcome.request_id,
                "state": "EXECUTING",
                "reason": outcome.reason,
            });
            state.emit_event("navigation_resumed", payload.clone());
            json_response(StatusCode::ACCEPTED, payload)
        }
        Ok(Ok(outcome)) => error_response(StatusCode::CONFLICT, "resume_rejected", outcome.reason),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "resume_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "resume_error",
            format!("task resume failed: {err}"),
        ),
    }
}

pub async fn post_explore_directed(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<DirectedExploreRequest>,
) -> Response {
    if let Err(resp) = state.check_control_lease(caller_client_id(req.client_id.as_deref(), &headers)) {
        return resp;
    }
    if !req.x.is_finite()
        || !req.y.is_finite()
        || !req.z.is_finite()
        || req.ttl_s.is_some_and(|t| !t.is_finite() || t <= 0.0)
    {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_directed_target",
            "Directed exploration coordinates and ttl_s must be finite",
        );
    }
    if state.is_estop_latched() {
        return error_response(
            StatusCode::CONFLICT,
            "estop_latched",
            "Cannot dispatch directed exploration while E-stop is latched",
        );
    }
    let Some((run_id, product_session_id)) = state.active_explore_identity() else {
        return error_response(
            StatusCode::CONFLICT,
            "exploration_not_active",
            "No active exploration run for directed target",
        );
    };
    let ttl_s = req.ttl_s.unwrap_or(30.0).clamp(1.0, 600.0);
    let reason = req
        .reason
        .unwrap_or_else(|| "operator directed exploration".to_owned());
    let backend = Arc::clone(&state.backend);
    let (x, y) = (req.x, req.y);
    let res = tokio::task::spawn_blocking(move || {
        backend.send_directed_exploration(&run_id, &product_session_id, Some((x, y, ttl_s)), &reason)
    })
    .await;

    match res {
        Ok(Ok(outcome)) if outcome.accepted => {
            let payload = json!({
                "ok": true,
                "accepted": true,
                "request_id": outcome.request_id,
                "target": {"x": req.x, "y": req.y, "z": req.z, "ttl_s": ttl_s},
                "reason": outcome.reason,
                "ts": unix_now_s(),
            });
            state.emit_event("exploration_directed", payload.clone());
            json_response(StatusCode::OK, payload)
        }
        Ok(Ok(outcome)) => {
            error_response(StatusCode::CONFLICT, "directed_rejected", outcome.reason)
        }
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "directed_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "directed_error",
            format!("directed exploration failed: {err}"),
        ),
    }
}

pub async fn post_explore_directed_clear(
    State(state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<TaskControlRequest>,
) -> Response {
    let Some((run_id, product_session_id)) = state.active_explore_identity() else {
        return error_response(
            StatusCode::CONFLICT,
            "exploration_not_active",
            "No active exploration run to clear directed target",
        );
    };
    let reason = req
        .reason
        .unwrap_or_else(|| "operator clear directed exploration".to_owned());
    let backend = Arc::clone(&state.backend);
    let res = tokio::task::spawn_blocking(move || {
        backend.send_directed_exploration(&run_id, &product_session_id, None, &reason)
    })
    .await;
    match res {
        Ok(Ok(outcome)) if outcome.accepted => json_response(
            StatusCode::OK,
            json!({
                "ok": true,
                "accepted": true,
                "cleared": true,
                "request_id": outcome.request_id,
                "reason": outcome.reason,
                "ts": unix_now_s(),
            }),
        ),
        Ok(Ok(outcome)) => {
            error_response(StatusCode::CONFLICT, "directed_clear_rejected", outcome.reason)
        }
        Ok(Err(err)) => error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "directed_clear_failed",
            err,
        ),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "directed_clear_error",
            format!("directed clear failed: {err}"),
        ),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::PlanPreviewOutcome;

    #[test]
    fn plan_preview_includes_map_frame_and_endpoints() {
        let plan = PlanPreviewOutcome {
            feasible: true,
            start_valid: true,
            reason: "ok".to_owned(),
            elapsed_ms: 1.25,
            planner: "octoplanner3d_rs".to_owned(),
            start: [1.0, 2.0, 0.45],
            goal: [4.0, 6.0, 0.45],
            path: vec![[1.0, 2.0, 0.45], [4.0, 6.0, 0.45]],
        };
        let out = plan_preview_json(&plan, [4.0, 6.0, 0.45], 100.0);
        assert_eq!(out["frame_id"], "map");
        assert_eq!(out["feasible"], true);
        assert_eq!(out["start"]["x"], 1.0);
        assert_eq!(out["goal"]["y"], 6.0);
        assert_eq!(out["path"].as_array().map(Vec::len), Some(2));
        assert_eq!(out["count"], 2);
        assert!((out["distance_m"].as_f64().unwrap() - 5.0).abs() < 1e-6);
    }
}
