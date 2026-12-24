//! Native multi-point waypoint mission and multi-leg 3D path preview HTTP routes.

use std::sync::Arc;
use std::time::{Duration, Instant};

use axum::extract::State;
use axum::response::Response;
use http::{HeaderMap, StatusCode};
use lingtu_zenoh_bus::generated::enums;
use serde::Deserialize;
use serde_json::{json, Value};

use crate::http_util::{
    caller_client_id, error_response, is_safe_id, json_response, unix_now_s, JsonBody,
    OptionalJsonBody,
};
use crate::routes::navigation::resolve_goal_z;
use crate::state::{
    load_waypoint_checkpoint_file, waypoint_loop_mode_name, waypoint_state_name, GatewayState,
    WaypointDisconnectGuard, WaypointDisconnectPolicy, WaypointDispatchItem,
    WaypointMissionCommand, WaypointMissionSnapshot,
};

pub const MAX_API_WAYPOINTS: usize = 128;

#[derive(Debug, Clone, Deserialize)]
pub struct WaypointInput {
    #[serde(default)]
    pub id: String,
    #[serde(default)]
    pub label: String,
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: Option<f64>,
    #[serde(default)]
    pub yaw: Option<f64>,
    #[serde(default, alias = "tolerance")]
    pub acceptance_radius_m: Option<f64>,
    #[serde(default)]
    pub max_speed_mps: Option<f64>,
    #[serde(default, alias = "dwell")]
    pub dwell_s: Option<f64>,
    #[serde(default)]
    pub pass_through: Option<bool>,
}

#[derive(Debug, Deserialize)]
pub struct WaypointMissionStartRequest {
    pub waypoints: Vec<WaypointInput>,
    #[serde(default)]
    pub task_id: Option<String>,
    #[serde(default)]
    pub request_id: Option<String>,
    #[serde(default = "default_loop_mode")]
    pub loop_mode: String,
    #[serde(default = "default_loop_count")]
    pub loop_count: u32,
    #[serde(default)]
    pub loop_interval_s: f64,
    #[serde(default = "default_failure_policy")]
    pub failure_policy: String,
    #[serde(default)]
    pub max_retries: u32,
    #[serde(default, alias = "max_speed_mps")]
    pub default_speed_mps: Option<f64>,
    #[serde(default, alias = "acceptance_radius_m")]
    pub default_radius_m: Option<f64>,
    #[serde(default = "default_true")]
    pub pass_through: bool,
    #[serde(default)]
    pub optimize_order: bool,
    #[serde(default = "default_disconnect_policy")]
    pub disconnect_policy: String,
    #[serde(default)]
    pub disconnect_timeout_s: Option<f64>,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct ResumeCheckpointRequest {
    #[serde(default)]
    pub request_id: Option<String>,
    #[serde(default)]
    pub map_name: Option<String>,
    #[serde(default)]
    pub allow_map_mismatch: bool,
    #[serde(default)]
    pub disconnect_policy: Option<String>,
    #[serde(default)]
    pub disconnect_timeout_s: Option<f64>,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Deserialize)]
pub struct WaypointAppendRequest {
    pub waypoints: Vec<WaypointInput>,
    #[serde(default = "default_true")]
    pub pass_through: bool,
    #[serde(default)]
    pub request_id: Option<String>,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct WaypointControlRequest {
    #[serde(default)]
    pub task_id: Option<String>,
    #[serde(default)]
    pub request_id: Option<String>,
    #[serde(default)]
    pub target_index: Option<u32>,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Deserialize)]
pub struct MultiPlanPreviewRequest {
    pub waypoints: Vec<WaypointInput>,
    #[serde(default)]
    pub acceptance_radius_m: Option<f64>,
    #[serde(default)]
    pub optimize_order: bool,
    #[serde(default)]
    pub closed_loop: bool,
    #[serde(default)]
    pub timeout_s: Option<f64>,
}

fn default_loop_mode() -> String {
    "once".to_owned()
}
fn default_loop_count() -> u32 {
    1
}
fn default_failure_policy() -> String {
    "stop".to_owned()
}
fn default_disconnect_policy() -> String {
    "continue".to_owned()
}
fn default_true() -> bool {
    true
}

pub(crate) fn parse_loop_mode(raw: &str) -> Result<i32, &'static str> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "" | "once" => Ok(enums::WaypointLoopMode::ONCE),
        "loop" | "repeat" | "patrol" => Ok(enums::WaypointLoopMode::LOOP),
        "ping_pong" | "pingpong" | "shuttle" | "round_trip" => {
            Ok(enums::WaypointLoopMode::PING_PONG)
        }
        "return_home" | "return" | "home" => Ok(enums::WaypointLoopMode::RETURN_HOME),
        _ => Err("loop_mode must be one of once, loop, ping_pong, return_home"),
    }
}

pub(crate) fn parse_failure_policy(raw: &str) -> Result<i32, &'static str> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "" | "stop" => Ok(enums::WaypointFailurePolicy::STOP),
        "skip" => Ok(enums::WaypointFailurePolicy::SKIP),
        "retry" => Ok(enums::WaypointFailurePolicy::RETRY),
        _ => Err("failure_policy must be one of stop, skip, retry"),
    }
}

pub(crate) fn resolve_waypoints(
    state: &GatewayState,
    raw: &[WaypointInput],
    default_pass_through: bool,
    default_radius_m: f64,
    default_speed_mps: f64,
    id_offset: usize,
) -> Result<Vec<WaypointDispatchItem>, (StatusCode, &'static str, String)> {
    if raw.is_empty() {
        return Err((
            StatusCode::BAD_REQUEST,
            "waypoints_empty",
            "at least one waypoint is required".to_owned(),
        ));
    }
    if raw.len() > MAX_API_WAYPOINTS {
        return Err((
            StatusCode::BAD_REQUEST,
            "too_many_waypoints",
            format!("at most {MAX_API_WAYPOINTS} waypoints are allowed"),
        ));
    }
    let mut out = Vec::with_capacity(raw.len());
    for (idx, wp) in raw.iter().enumerate() {
        if !wp.x.is_finite()
            || !wp.y.is_finite()
            || wp.z.is_some_and(|v| !v.is_finite())
            || wp.yaw.is_some_and(|v| !v.is_finite())
            || wp.acceptance_radius_m.is_some_and(|v| !v.is_finite() || v < 0.0)
            || wp.max_speed_mps.is_some_and(|v| !v.is_finite() || v < 0.0)
            || wp.dwell_s.is_some_and(|v| !v.is_finite() || v < 0.0)
        {
            return Err((
                StatusCode::BAD_REQUEST,
                "invalid_waypoint",
                format!("waypoint[{idx}] has non-finite or negative parameters"),
            ));
        }
        let z = resolve_goal_z(state, wp.z).map_err(|code| {
            (
                StatusCode::CONFLICT,
                code,
                "Map localization transform is not ready for 2D waypoint".to_owned(),
            )
        })?;
        let id = {
            let t = wp.id.trim();
            if t.is_empty() {
                format!("wp-{}", id_offset + idx + 1)
            } else {
                t.to_owned()
            }
        };
        let dwell_s = wp.dwell_s.unwrap_or(0.0).clamp(0.0, 3600.0);
        let pass_through =
            wp.pass_through.unwrap_or(default_pass_through) && dwell_s <= 0.0 && wp.yaw.is_none();
        out.push(WaypointDispatchItem {
            id,
            label: wp.label.trim().to_owned(),
            x: wp.x,
            y: wp.y,
            z,
            yaw: wp.yaw,
            acceptance_radius_m: wp.acceptance_radius_m.unwrap_or(default_radius_m),
            max_speed_mps: wp.max_speed_mps.unwrap_or(default_speed_mps),
            dwell_s,
            pass_through,
        });
    }
    Ok(out)
}

pub async fn get_nav_waypoints(State(state): State<Arc<GatewayState>>) -> Response {
    let ts = unix_now_s();
    let snap = state.telemetry.read().nav.waypoint_mission.clone();
    match snap {
        Some(m) => json_response(
            StatusCode::OK,
            json!({
                "ok": true,
                "active": m.is_active(),
                "mission": m.to_json(),
                "ts": ts,
            }),
        ),
        None => json_response(
            StatusCode::OK,
            json!({
                "ok": true,
                "active": false,
                "mission": Value::Null,
                "ts": ts,
            }),
        ),
    }
}

pub async fn post_nav_waypoints(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<WaypointMissionStartRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    if state.is_estop_latched() {
        return error_response(
            StatusCode::CONFLICT,
            "estop_latched",
            "Cannot start waypoint mission while E-stop is latched",
        );
    }
    let loop_mode = match parse_loop_mode(&req.loop_mode) {
        Ok(m) => m,
        Err(msg) => return error_response(StatusCode::BAD_REQUEST, "invalid_loop_mode", msg),
    };
    let failure_policy = match parse_failure_policy(&req.failure_policy) {
        Ok(p) => p,
        Err(msg) => return error_response(StatusCode::BAD_REQUEST, "invalid_failure_policy", msg),
    };
    let disconnect_policy = match WaypointDisconnectPolicy::parse_name(&req.disconnect_policy) {
        Ok(p) => p,
        Err(msg) => {
            return error_response(StatusCode::BAD_REQUEST, "invalid_disconnect_policy", msg)
        }
    };
    if req
        .disconnect_timeout_s
        .is_some_and(|v| !v.is_finite() || v <= 0.0 || v > 3600.0)
    {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_disconnect_timeout_s",
            "disconnect_timeout_s must be finite and in (0, 3600]",
        );
    }
    if !req.loop_interval_s.is_finite() || req.loop_interval_s < 0.0 {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_loop_interval_s",
            "loop_interval_s must be non-negative and finite",
        );
    }
    let default_radius = req.default_radius_m.unwrap_or(0.0);
    let default_speed = req.default_speed_mps.unwrap_or(0.0);
    if !default_radius.is_finite()
        || default_radius < 0.0
        || !default_speed.is_finite()
        || default_speed < 0.0
    {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_mission_params",
            "speed and radius defaults must be non-negative and finite",
        );
    }

    let items = match resolve_waypoints(
        &state,
        &req.waypoints,
        req.pass_through,
        default_radius,
        default_speed,
        0,
    ) {
        Ok(v) => v,
        Err((status, code, msg)) => return error_response(status, code, msg),
    };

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
        None => format!("wp-{}", uuid::Uuid::new_v4()),
    };
    let request_id = req
        .request_id
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| format!("wpreq-{}", uuid::Uuid::new_v4().simple()));

    let cmd = WaypointMissionCommand {
        client_id: caller.unwrap_or("gateway").to_owned(),
        task_id: task_id.clone(),
        request_id: request_id.clone(),
        kind: enums::WaypointCommandKind::START,
        loop_mode,
        loop_count: req.loop_count,
        loop_interval_s: req.loop_interval_s,
        failure_policy,
        max_retries: req.max_retries,
        default_speed_mps: default_speed,
        default_radius_m: default_radius,
        optimize_order: req.optimize_order,
        target_index: 0,
        reason: req.reason.unwrap_or_else(|| "operator_start".to_owned()),
        waypoints: items.clone(),
    };
    let backend = Arc::clone(&state.backend);
    let cmd_clone = cmd.clone();
    let res = tokio::task::spawn_blocking(move || backend.send_waypoint_command(&cmd_clone)).await;

    match res {
        Ok(Ok(outcome)) if outcome.accepted => {
            let now = unix_now_s();
            let now_mono = Instant::now();
            let (home_xyz, home_yaw) = {
                let tel = state.telemetry.read();
                let (mx, my, mz, myaw, _, _) = GatewayState::resolved_odom_pose(&tel);
                let xyz = if mx.is_finite() && my.is_finite() && mz.is_finite() {
                    [mx, my, mz]
                } else {
                    [0.0, 0.0, 0.0]
                };
                let yaw = myaw.is_finite().then_some(myaw);
                (xyz, yaw)
            };
            let lease_was_active = state
                .control_lease
                .read()
                .as_ref()
                .is_some_and(|l| l.expires_at > now_mono);
            state.set_waypoint_disconnect_guard(Some(WaypointDisconnectGuard {
                task_id: outcome.task_id.clone(),
                policy: disconnect_policy,
                holder: caller.map(str::to_owned),
                home_xyz,
                home_yaw,
                started_at: now_mono,
                last_heartbeat_at: now_mono,
                heartbeat_timeout: req.disconnect_timeout_s.map(Duration::from_secs_f64),
                lease_was_active,
                triggered: false,
            }));
            let first = items.first();
            let snap = WaypointMissionSnapshot {
                task_id: outcome.task_id.clone(),
                state: enums::WaypointMissionState::PLANNING,
                state_name: waypoint_state_name(enums::WaypointMissionState::PLANNING).to_owned(),
                loop_mode: waypoint_loop_mode_name(loop_mode).to_owned(),
                current_index: outcome.current_index,
                waypoint_count: outcome.waypoint_count.max(items.len() as u32),
                completed_waypoints: 0,
                skipped_waypoints: 0,
                current_loop: 0,
                loop_count: req.loop_count,
                reverse_leg: false,
                returning_home: false,
                remaining_distance_m: 0.0,
                dwell_remaining_s: 0.0,
                current_waypoint_id: first.map(|w| w.id.clone()).unwrap_or_default(),
                current_waypoint_label: first.map(|w| w.label.clone()).unwrap_or_default(),
                reason: outcome.reason.clone(),
                disconnect_policy: disconnect_policy.as_str().to_owned(),
                waypoints: items,
                updated_at_s: now,
            };
            let snap_json = snap.to_json();
            state.persist_waypoint_checkpoint_full(
                &snap,
                &req.failure_policy,
                req.max_retries,
                req.loop_interval_s,
                (default_speed > 0.0).then_some(default_speed),
                default_radius,
                home_xyz,
                home_yaw,
            );
            {
                let mut tel = state.telemetry.write();
                tel.nav.lifecycle_state = enums::NavigationLifecycle::PLANNING;
                tel.nav.active_task_id = outcome.task_id.clone();
                tel.nav.active_request_id = outcome.request_id.clone();
                tel.nav.waypoint_mission = Some(snap);
                tel.nav.updated_at = Some(now_mono);
            }
            state.emit_event("waypoint_mission", snap_json.clone());
            state.runtime_logs.record(
                &format!(
                    "Waypoint mission started: {} ({} points, {}, disconnect={})",
                    outcome.task_id,
                    outcome.waypoint_count,
                    waypoint_loop_mode_name(loop_mode),
                    disconnect_policy.as_str()
                ),
                "ok",
                "nav",
                &outcome.reason,
                "navigation",
            );
            json_response(
                StatusCode::OK,
                json!({
                    "ok": true,
                    "accepted": true,
                    "duplicate": outcome.duplicate,
                    "task_id": outcome.task_id,
                    "request_id": outcome.request_id,
                    "waypoint_count": outcome.waypoint_count,
                    "current_index": outcome.current_index,
                    "disconnect_policy": disconnect_policy.as_str(),
                    "reason": outcome.reason,
                    "mission": snap_json,
                }),
            )
        }
        Ok(Ok(outcome)) => error_response(StatusCode::CONFLICT, "waypoints_rejected", outcome.reason),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "waypoints_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "waypoints_error",
            format!("waypoint dispatch failed: {err}"),
        ),
    }
}

pub async fn post_nav_waypoints_append(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<WaypointAppendRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    if state.is_estop_latched() {
        return error_response(
            StatusCode::CONFLICT,
            "estop_latched",
            "Cannot append waypoints while E-stop is latched",
        );
    }
    let existing_len = state
        .telemetry
        .read()
        .nav
        .waypoint_mission
        .as_ref()
        .map(|m| m.waypoints.len())
        .unwrap_or(0);
    let items = match resolve_waypoints(&state, &req.waypoints, req.pass_through, 0.0, 0.0, existing_len) {
        Ok(v) => v,
        Err((status, code, msg)) => return error_response(status, code, msg),
    };
    let request_id = req
        .request_id
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| format!("wpapp-{}", uuid::Uuid::new_v4().simple()));
    let cmd = WaypointMissionCommand {
        client_id: caller.unwrap_or("gateway").to_owned(),
        task_id: String::new(),
        request_id,
        kind: enums::WaypointCommandKind::APPEND,
        loop_mode: 0,
        loop_count: 0,
        loop_interval_s: 0.0,
        failure_policy: 0,
        max_retries: 0,
        default_speed_mps: 0.0,
        default_radius_m: 0.0,
        optimize_order: false,
        target_index: 0,
        reason: req.reason.unwrap_or_else(|| "operator_append".to_owned()),
        waypoints: items.clone(),
    };
    let backend = Arc::clone(&state.backend);
    let res = tokio::task::spawn_blocking(move || backend.send_waypoint_command(&cmd)).await;
    match res {
        Ok(Ok(outcome)) if outcome.accepted => {
            state.touch_waypoint_heartbeat(caller);
            let mut emit_json = None;
            let mut updated_snap = None;
            {
                let mut tel = state.telemetry.write();
                if let Some(m) = tel.nav.waypoint_mission.as_mut() {
                    m.waypoints.extend(items);
                    m.waypoint_count = outcome.waypoint_count.max(m.waypoints.len() as u32);
                    m.updated_at_s = unix_now_s();
                    emit_json = Some(m.to_json());
                    updated_snap = Some(m.clone());
                }
            }
            if let Some(ref snap) = updated_snap {
                state.sync_waypoint_checkpoint_from_snapshot(snap);
            }
            if let Some(ref j) = emit_json {
                state.emit_event("waypoint_mission", j.clone());
            }
            json_response(
                StatusCode::OK,
                json!({
                    "ok": true,
                    "accepted": true,
                    "task_id": outcome.task_id,
                    "request_id": outcome.request_id,
                    "waypoint_count": outcome.waypoint_count,
                    "current_index": outcome.current_index,
                    "reason": outcome.reason,
                    "mission": emit_json,
                }),
            )
        }
        Ok(Ok(outcome)) => error_response(StatusCode::CONFLICT, "append_rejected", outcome.reason),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "append_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "append_error",
            format!("append dispatch failed: {err}"),
        ),
    }
}

async fn handle_waypoint_control(
    state: Arc<GatewayState>,
    headers: HeaderMap,
    req: WaypointControlRequest,
    kind: i32,
    default_reason: &str,
    check_estop: bool,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if !matches!(
        kind,
        enums::WaypointCommandKind::CANCEL | enums::WaypointCommandKind::PAUSE
    ) {
        if let Err(resp) = state.check_control_lease(caller) {
            return resp;
        }
    }
    if check_estop && state.is_estop_latched() {
        return error_response(
            StatusCode::CONFLICT,
            "estop_latched",
            "Cannot execute waypoint action while E-stop is latched",
        );
    }
    let target_index = req.target_index.unwrap_or(0);
    if kind == enums::WaypointCommandKind::JUMP_TO && req.target_index.is_none() {
        return error_response(
            StatusCode::BAD_REQUEST,
            "missing_target_index",
            "target_index is required for jump",
        );
    }
    let request_id = req
        .request_id
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| format!("wpctl-{}", uuid::Uuid::new_v4().simple()));
    let cmd = WaypointMissionCommand {
        client_id: caller.unwrap_or("gateway").to_owned(),
        task_id: req.task_id.unwrap_or_default(),
        request_id,
        kind,
        loop_mode: 0,
        loop_count: 0,
        loop_interval_s: 0.0,
        failure_policy: 0,
        max_retries: 0,
        default_speed_mps: 0.0,
        default_radius_m: 0.0,
        optimize_order: false,
        target_index,
        reason: req.reason.unwrap_or_else(|| default_reason.to_owned()),
        waypoints: Vec::new(),
    };
    let backend = Arc::clone(&state.backend);
    let res = tokio::task::spawn_blocking(move || backend.send_waypoint_command(&cmd)).await;
    match res {
        Ok(Ok(outcome)) if outcome.accepted => {
            if kind == enums::WaypointCommandKind::CANCEL {
                state.set_waypoint_disconnect_guard(None);
            } else if kind == enums::WaypointCommandKind::RESUME {
                state.rearm_waypoint_disconnect_guard(caller);
            } else {
                state.touch_waypoint_heartbeat(caller);
            }
            let mut emit_json = None;
            let mut updated_snap = None;
            {
                let mut tel = state.telemetry.write();
                if let Some(m) = tel.nav.waypoint_mission.as_mut() {
                    m.current_index = outcome.current_index;
                    m.waypoint_count = outcome.waypoint_count;
                    m.reason = outcome.reason.clone();
                    match kind {
                        enums::WaypointCommandKind::PAUSE => {
                            m.state = enums::WaypointMissionState::PAUSED;
                            m.state_name = "PAUSED".to_owned();
                        }
                        enums::WaypointCommandKind::RESUME => {
                            m.state = enums::WaypointMissionState::PLANNING;
                            m.state_name = "PLANNING".to_owned();
                        }
                        enums::WaypointCommandKind::CANCEL => {
                            m.state = enums::WaypointMissionState::CANCELLED;
                            m.state_name = "CANCELLED".to_owned();
                        }
                        enums::WaypointCommandKind::SKIP_CURRENT => {
                            m.skipped_waypoints = m.skipped_waypoints.saturating_add(1);
                        }
                        _ => {}
                    }
                    m.updated_at_s = unix_now_s();
                    emit_json = Some(m.to_json());
                    updated_snap = Some(m.clone());
                }
            }
            if let Some(ref snap) = updated_snap {
                state.sync_waypoint_checkpoint_from_snapshot(snap);
            }
            if let Some(ref j) = emit_json {
                state.emit_event("waypoint_mission", j.clone());
            }
            json_response(
                StatusCode::OK,
                json!({
                    "ok": true,
                    "accepted": true,
                    "task_id": outcome.task_id,
                    "request_id": outcome.request_id,
                    "waypoint_count": outcome.waypoint_count,
                    "current_index": outcome.current_index,
                    "reason": outcome.reason,
                    "mission": emit_json,
                }),
            )
        }
        Ok(Ok(outcome)) => error_response(StatusCode::CONFLICT, "waypoint_cmd_rejected", outcome.reason),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "waypoint_cmd_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "waypoint_cmd_error",
            format!("waypoint command failed: {err}"),
        ),
    }
}

pub async fn post_nav_waypoints_skip(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<WaypointControlRequest>,
) -> Response {
    handle_waypoint_control(
        state,
        headers,
        req,
        enums::WaypointCommandKind::SKIP_CURRENT,
        "operator_skip",
        false,
    )
    .await
}

pub async fn post_nav_waypoints_jump(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<WaypointControlRequest>,
) -> Response {
    handle_waypoint_control(
        state,
        headers,
        req,
        enums::WaypointCommandKind::JUMP_TO,
        "operator_jump",
        true,
    )
    .await
}

pub async fn post_nav_waypoints_pause(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<WaypointControlRequest>,
) -> Response {
    handle_waypoint_control(
        state,
        headers,
        req,
        enums::WaypointCommandKind::PAUSE,
        "operator_pause",
        false,
    )
    .await
}

pub async fn post_nav_waypoints_resume(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<WaypointControlRequest>,
) -> Response {
    handle_waypoint_control(
        state,
        headers,
        req,
        enums::WaypointCommandKind::RESUME,
        "operator_resume",
        true,
    )
    .await
}

pub async fn post_nav_waypoints_cancel(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<WaypointControlRequest>,
) -> Response {
    handle_waypoint_control(
        state,
        headers,
        req,
        enums::WaypointCommandKind::CANCEL,
        "operator_cancel",
        false,
    )
    .await
}

pub async fn get_nav_waypoints_checkpoint(State(state): State<Arc<GatewayState>>) -> Response {
    let ts = unix_now_s();
    let path = state.waypoint_checkpoint_path();
    let res = tokio::task::spawn_blocking(move || load_waypoint_checkpoint_file(&path)).await;
    match res {
        Ok(Ok(Some(cp))) => {
            let resumable = cp.resumable && !cp.waypoints.is_empty();
            json_response(
                StatusCode::OK,
                json!({
                    "ok": true,
                    "available": true,
                    "resumable": resumable,
                    "checkpoint": cp,
                    "ts": ts,
                }),
            )
        }
        Ok(Ok(None)) => json_response(
            StatusCode::OK,
            json!({
                "ok": true,
                "available": false,
                "resumable": false,
                "checkpoint": Value::Null,
                "ts": ts,
            }),
        ),
        Ok(Err(err)) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "checkpoint_read_failed",
            err,
        ),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "checkpoint_read_error",
            format!("checkpoint load task failed: {err}"),
        ),
    }
}

pub async fn delete_nav_waypoints_checkpoint(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<WaypointControlRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    let path = state.waypoint_checkpoint_path();
    let res = tokio::task::spawn_blocking(move || match std::fs::remove_file(&path) {
        Ok(()) => Ok(true),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(false),
        Err(e) => Err(format!("failed to clear waypoint checkpoint: {e}")),
    })
    .await;
    match res {
        Ok(Ok(removed)) => json_response(
            StatusCode::OK,
            json!({
                "ok": true,
                "cleared": removed,
                "ts": unix_now_s(),
            }),
        ),
        Ok(Err(err)) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "checkpoint_clear_failed",
            err,
        ),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "checkpoint_clear_error",
            format!("checkpoint clear task failed: {err}"),
        ),
    }
}

pub async fn post_nav_waypoints_resume_checkpoint(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<ResumeCheckpointRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    if state.is_estop_latched() {
        return error_response(
            StatusCode::CONFLICT,
            "estop_latched",
            "Cannot resume waypoint checkpoint while E-stop is latched",
        );
    }
    if req
        .disconnect_timeout_s
        .is_some_and(|v| !v.is_finite() || v <= 0.0 || v > 3600.0)
    {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_disconnect_timeout_s",
            "disconnect_timeout_s must be finite and in (0, 3600]",
        );
    }

    let path = state.waypoint_checkpoint_path();
    let loaded = match tokio::task::spawn_blocking(move || load_waypoint_checkpoint_file(&path)).await
    {
        Ok(Ok(Some(cp))) => cp,
        Ok(Ok(None)) => {
            return error_response(
                StatusCode::NOT_FOUND,
                "checkpoint_not_found",
                "No resumable waypoint checkpoint found",
            );
        }
        Ok(Err(err)) => {
            return error_response(
                StatusCode::INTERNAL_SERVER_ERROR,
                "checkpoint_corrupt",
                err,
            );
        }
        Err(err) => {
            return error_response(
                StatusCode::INTERNAL_SERVER_ERROR,
                "checkpoint_read_error",
                format!("checkpoint read failed: {err}"),
            );
        }
    };

    if !loaded.resumable || loaded.waypoints.is_empty() {
        return error_response(
            StatusCode::CONFLICT,
            "checkpoint_not_resumable",
            "Stored waypoint checkpoint is already finished or empty",
        );
    }

    let active_map = req
        .map_name
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned)
        .unwrap_or_else(|| state.active_map_name_for_checkpoint());
    if !req.allow_map_mismatch
        && !loaded.map_name.is_empty()
        && !active_map.is_empty()
        && loaded.map_name != active_map
    {
        return error_response(
            StatusCode::CONFLICT,
            "checkpoint_map_mismatch",
            format!(
                "Checkpoint belongs to map '{}', active map is '{}'",
                loaded.map_name, active_map
            ),
        );
    }

    let loop_mode = match parse_loop_mode(&loaded.loop_mode) {
        Ok(m) => m,
        Err(msg) => return error_response(StatusCode::BAD_REQUEST, "invalid_loop_mode", msg),
    };
    let failure_policy = match parse_failure_policy(&loaded.failure_policy) {
        Ok(p) => p,
        Err(msg) => return error_response(StatusCode::BAD_REQUEST, "invalid_failure_policy", msg),
    };
    let disconnect_policy_raw = req
        .disconnect_policy
        .as_deref()
        .unwrap_or(&loaded.disconnect_policy);
    let disconnect_policy = match WaypointDisconnectPolicy::parse_name(disconnect_policy_raw) {
        Ok(p) => p,
        Err(msg) => {
            return error_response(StatusCode::BAD_REQUEST, "invalid_disconnect_policy", msg)
        }
    };

    let start_index = loaded
        .current_index
        .min(loaded.waypoints.len().saturating_sub(1) as u32);
    let remaining_loops = if loaded.loop_count == 0 {
        0
    } else {
        loaded.loop_count.saturating_sub(loaded.current_loop).max(1)
    };
    let request_id = req
        .request_id
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| format!("wpresume-{}", uuid::Uuid::new_v4().simple()));
    let base_reason = req
        .reason
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or("operator_resume_checkpoint");
    let clean_base = base_reason
        .split_once("|cp=")
        .map_or(base_reason, |(b, _)| b)
        .trim();
    let resume_meta = json!({
        "home_xyz": loaded.home_xyz,
        "home_yaw": loaded.home_yaw.filter(|y| y.is_finite()),
        "reverse_leg": loaded.reverse_leg,
        "returning_home": loaded.returning_home,
    });
    let reason = format!("{clean_base}|cp={resume_meta}");
    let cmd = WaypointMissionCommand {
        client_id: caller.unwrap_or("gateway").to_owned(),
        task_id: loaded.task_id.clone(),
        request_id: request_id.clone(),
        kind: enums::WaypointCommandKind::START,
        loop_mode,
        loop_count: remaining_loops,
        loop_interval_s: loaded.loop_interval_s,
        failure_policy,
        max_retries: loaded.max_retries,
        default_speed_mps: loaded.default_speed_mps.unwrap_or(0.0),
        default_radius_m: loaded.default_radius_m,
        optimize_order: false,
        target_index: start_index,
        reason,
        waypoints: loaded.waypoints.clone(),
    };

    let backend = Arc::clone(&state.backend);
    let cmd_clone = cmd.clone();
    let res = tokio::task::spawn_blocking(move || backend.send_waypoint_command(&cmd_clone)).await;

    match res {
        Ok(Ok(outcome)) if outcome.accepted => {
            let now = unix_now_s();
            let now_mono = Instant::now();
            let lease_was_active = state
                .control_lease
                .read()
                .as_ref()
                .is_some_and(|l| l.expires_at > now_mono);
            state.set_waypoint_disconnect_guard(Some(WaypointDisconnectGuard {
                task_id: outcome.task_id.clone(),
                policy: disconnect_policy,
                holder: caller.map(str::to_owned),
                home_xyz: loaded.home_xyz,
                home_yaw: loaded.home_yaw,
                started_at: now_mono,
                last_heartbeat_at: now_mono,
                heartbeat_timeout: req.disconnect_timeout_s.map(Duration::from_secs_f64),
                lease_was_active,
                triggered: false,
            }));
            let cur_wp = loaded.waypoints.get(start_index as usize);
            let snap = WaypointMissionSnapshot {
                task_id: outcome.task_id.clone(),
                state: enums::WaypointMissionState::PLANNING,
                state_name: "PLANNING".to_owned(),
                loop_mode: waypoint_loop_mode_name(loop_mode).to_owned(),
                current_index: start_index,
                waypoint_count: outcome.waypoint_count.max(loaded.waypoints.len() as u32),
                completed_waypoints: loaded.completed_waypoints,
                skipped_waypoints: loaded.skipped_waypoints,
                current_loop: loaded.current_loop,
                loop_count: loaded.loop_count,
                reverse_leg: loaded.reverse_leg,
                returning_home: loaded.returning_home,
                remaining_distance_m: 0.0,
                dwell_remaining_s: 0.0,
                current_waypoint_id: cur_wp.map(|w| w.id.clone()).unwrap_or_default(),
                current_waypoint_label: cur_wp.map(|w| w.label.clone()).unwrap_or_default(),
                reason: "resumed_from_checkpoint".to_owned(),
                disconnect_policy: disconnect_policy.as_str().to_owned(),
                waypoints: loaded.waypoints.clone(),
                updated_at_s: now,
            };
            let snap_json = snap.to_json();
            state.persist_waypoint_checkpoint_full(
                &snap,
                &loaded.failure_policy,
                loaded.max_retries,
                loaded.loop_interval_s,
                loaded.default_speed_mps,
                loaded.default_radius_m,
                loaded.home_xyz,
                loaded.home_yaw,
            );
            {
                let mut tel = state.telemetry.write();
                tel.nav.lifecycle_state = enums::NavigationLifecycle::PLANNING;
                tel.nav.active_task_id = outcome.task_id.clone();
                tel.nav.active_request_id = outcome.request_id.clone();
                tel.nav.waypoint_mission = Some(snap);
                tel.nav.updated_at = Some(now_mono);
            }
            state.emit_event("waypoint_mission", snap_json.clone());
            json_response(
                StatusCode::OK,
                json!({
                    "ok": true,
                    "accepted": true,
                    "resumed_from_checkpoint": true,
                    "task_id": outcome.task_id,
                    "request_id": outcome.request_id,
                    "waypoint_count": outcome.waypoint_count,
                    "current_index": start_index,
                    "current_loop": loaded.current_loop,
                    "loop_mode": loaded.loop_mode,
                    "disconnect_policy": disconnect_policy.as_str(),
                    "reason": outcome.reason,
                    "mission": snap_json,
                }),
            )
        }
        Ok(Ok(outcome)) => {
            error_response(StatusCode::CONFLICT, "checkpoint_resume_rejected", outcome.reason)
        }
        Ok(Err(err)) => error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "checkpoint_resume_failed",
            err,
        ),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "checkpoint_resume_error",
            format!("checkpoint resume failed: {err}"),
        ),
    }
}

pub async fn post_nav_waypoints_heartbeat(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<WaypointControlRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    state.touch_waypoint_heartbeat(caller);
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "disconnect_policy": state.current_waypoint_disconnect_policy_name(),
            "ts": unix_now_s(),
        }),
    )
}

pub async fn post_nav_plan_multi(
    State(state): State<Arc<GatewayState>>,
    JsonBody(req): JsonBody<MultiPlanPreviewRequest>,
) -> Response {
    if req.acceptance_radius_m.is_some_and(|v| !v.is_finite() || v < 0.0)
        || req.timeout_s.is_some_and(|v| !v.is_finite() || v <= 0.0)
    {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_plan_request",
            "Plan preview parameters must be finite and non-negative",
        );
    }
    let items = match resolve_waypoints(&state, &req.waypoints, true, 0.0, 0.0, 0) {
        Ok(v) => v,
        Err((status, code, msg)) => return error_response(status, code, msg),
    };
    let coords: Vec<[f64; 3]> = items.iter().map(|w| [w.x, w.y, w.z]).collect();
    let radius = req.acceptance_radius_m.unwrap_or(0.4);
    let optimize = req.optimize_order;
    let closed_loop = req.closed_loop;
    let timeout_s = req.timeout_s.unwrap_or(5.0).clamp(0.5, 20.0);
    let backend = Arc::clone(&state.backend);
    let res = tokio::task::spawn_blocking(move || {
        backend.send_multi_plan_preview(&coords, radius, optimize, closed_loop, timeout_s)
    })
    .await;

    match res {
        Ok(Ok(plan)) => {
            let path: Vec<Value> = plan
                .path
                .iter()
                .map(|p| json!({"x": p[0], "y": p[1], "z": p[2]}))
                .collect();
            json_response(
                StatusCode::OK,
                json!({
                    "ok": true,
                    "feasible": plan.feasible,
                    "start_valid": plan.start_valid,
                    "reason": plan.reason,
                    "elapsed_ms": plan.elapsed_ms,
                    "total_distance_m": plan.total_distance_m,
                    "planner": plan.planner,
                    "start": {"x": plan.start[0], "y": plan.start[1], "z": plan.start[2]},
                    "ordered_indices": plan.ordered_indices,
                    "legs": plan.legs,
                    "path": path,
                    "path_points": plan.path.len(),
                    "ts": unix_now_s(),
                }),
            )
        }
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "multi_plan_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "multi_plan_error",
            format!("multi-plan task failed: {err}"),
        ),
    }
}
