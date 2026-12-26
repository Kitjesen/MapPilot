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
    caller_client_id, error_response, is_safe_id, json_response, run_blocking_result, unix_now_s,
    JsonBody, OptionalJsonBody,
};
use crate::routes::navigation::resolve_goal_z_async;
use crate::state::{
    load_waypoint_checkpoint_file, waypoint_loop_mode_name, waypoint_state_name, GatewayState,
    WaypointCommandOutcome, WaypointDisconnectGuard, WaypointDisconnectPolicy,
    WaypointDispatchItem, WaypointMissionCommand, WaypointMissionSnapshot,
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

pub(crate) async fn resolve_waypoints(
    state: &Arc<GatewayState>,
    raw: &[WaypointInput],
    default_pass_through: bool,
    default_radius_m: f64,
    default_speed_mps: f64,
    id_offset: usize,
) -> Result<Vec<WaypointDispatchItem>, Response> {
    if raw.is_empty() {
        return Err(error_response(
            StatusCode::BAD_REQUEST,
            "waypoints_empty",
            "at least one waypoint is required",
        ));
    }
    if raw.len() > MAX_API_WAYPOINTS {
        return Err(error_response(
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
            return Err(error_response(
                StatusCode::BAD_REQUEST,
                "invalid_waypoint",
                format!("waypoint[{idx}] has non-finite or negative parameters"),
            ));
        }
        let z = resolve_goal_z_async(state, wp.x, wp.y, wp.z)
            .await
            .map_err(|err| err.into_response())?;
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
    let snap = state.telemetry.read().nav.waypoint_mission.clone();
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "active": snap.as_ref().is_some_and(WaypointMissionSnapshot::is_active),
            "mission": snap.as_ref().map(WaypointMissionSnapshot::to_json),
            "ts": unix_now_s(),
        }),
    )
}

async fn dispatch_waypoint_outcome(
    state: &GatewayState,
    cmd: WaypointMissionCommand,
    rej_code: &'static str,
    fail_code: &'static str,
    err_code: &'static str,
    err_label: &str,
) -> Result<WaypointCommandOutcome, Response> {
    let backend = Arc::clone(&state.backend);
    match tokio::task::spawn_blocking(move || backend.send_waypoint_command(&cmd)).await {
        Ok(Ok(outcome)) if outcome.accepted => Ok(outcome),
        Ok(Ok(outcome)) => Err(error_response(StatusCode::CONFLICT, rej_code, outcome.reason)),
        Ok(Err(err)) => Err(error_response(StatusCode::SERVICE_UNAVAILABLE, fail_code, err)),
        Err(err) => Err(error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            err_code,
            format!("{err_label} failed: {err}"),
        )),
    }
}

#[allow(clippy::too_many_arguments)]
fn activate_waypoint_mission(
    state: &GatewayState,
    outcome: &WaypointCommandOutcome,
    caller: Option<&str>,
    disconnect_policy: WaypointDisconnectPolicy,
    disconnect_timeout_s: Option<f64>,
    home_xyz: [f64; 3],
    home_yaw: Option<f64>,
    snap: WaypointMissionSnapshot,
    failure_policy: &str,
    max_retries: u32,
    loop_interval_s: f64,
    default_speed_mps: Option<f64>,
    default_radius_m: f64,
) -> Value {
    let now_mono = Instant::now();
    let lease_was_active = state
        .control_lease
        .read()
        .as_ref()
        .is_some_and(|l| l.expires_at > now_mono);
    // Only arm the heartbeat watchdog when the caller explicitly requests
    // `disconnect_timeout_s > 0`; omitting it must not self-abort outdoor patrols
    // after 20 s when no heartbeat client is attached.
    let heartbeat_timeout = match disconnect_policy {
        WaypointDisconnectPolicy::Continue => None,
        WaypointDisconnectPolicy::Pause | WaypointDisconnectPolicy::ReturnHome => {
            disconnect_timeout_s
                .filter(|v| v.is_finite() && *v > 0.0)
                .map(Duration::from_secs_f64)
        }
    };
    state.set_waypoint_disconnect_guard(Some(WaypointDisconnectGuard {
        task_id: outcome.task_id.clone(),
        policy: disconnect_policy,
        holder: caller.map(str::to_owned),
        home_xyz,
        home_yaw,
        started_at: now_mono,
        last_heartbeat_at: now_mono,
        heartbeat_timeout,
        lease_was_active,
        triggered: false,
    }));
    let snap_json = snap.to_json();
    state.persist_waypoint_checkpoint_full(
        &snap,
        failure_policy,
        max_retries,
        loop_interval_s,
        default_speed_mps,
        default_radius_m,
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
    snap_json
}

pub async fn post_nav_waypoints(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<WaypointMissionStartRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_motion_gate(caller, "start waypoint mission") {
        return resp;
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
    )
    .await
    {
        Ok(v) => v,
        Err(resp) => return resp,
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
        task_id,
        request_id,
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
    let outcome = match dispatch_waypoint_outcome(
        &state,
        cmd,
        "waypoints_rejected",
        "waypoints_failed",
        "waypoints_error",
        "waypoint dispatch",
    )
    .await
    {
        Ok(o) => o,
        Err(resp) => return resp,
    };

    let (home_xyz, home_yaw) = {
        let tel = state.telemetry.read();
        let (mx, my, mz, myaw, _, _) = GatewayState::resolved_odom_pose(&tel);
        let xyz = if mx.is_finite() && my.is_finite() && mz.is_finite() {
            [mx, my, mz]
        } else {
            [0.0, 0.0, 0.0]
        };
        (xyz, myaw.is_finite().then_some(myaw))
    };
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
        updated_at_s: unix_now_s(),
    };
    let snap_json = activate_waypoint_mission(
        &state,
        &outcome,
        caller,
        disconnect_policy,
        req.disconnect_timeout_s,
        home_xyz,
        home_yaw,
        snap,
        &req.failure_policy,
        req.max_retries,
        req.loop_interval_s,
        (default_speed > 0.0).then_some(default_speed),
        default_radius,
    );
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

pub async fn post_nav_waypoints_append(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<WaypointAppendRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_motion_gate(caller, "append waypoints") {
        return resp;
    }
    let existing_len = state
        .telemetry
        .read()
        .nav
        .waypoint_mission
        .as_ref()
        .map(|m| m.waypoints.len())
        .unwrap_or(0);
    let items = match resolve_waypoints(&state, &req.waypoints, req.pass_through, 0.0, 0.0, existing_len).await {
        Ok(v) => v,
        Err(resp) => return resp,
    };
    let request_id = req
        .request_id
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| format!("wpapp-{}", uuid::Uuid::new_v4().simple()));
    let cmd = WaypointMissionCommand {
        client_id: caller.unwrap_or("gateway").to_owned(),
        request_id,
        kind: enums::WaypointCommandKind::APPEND,
        reason: req.reason.unwrap_or_else(|| "operator_append".to_owned()),
        waypoints: items.clone(),
        ..Default::default()
    };
    let outcome = match dispatch_waypoint_outcome(
        &state,
        cmd,
        "append_rejected",
        "append_failed",
        "append_error",
        "append dispatch",
    )
    .await
    {
        Ok(o) => o,
        Err(resp) => return resp,
    };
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
    if check_estop {
        if let Err(resp) = state.check_estop_clear("execute waypoint action") {
            return resp;
        }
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
        target_index,
        reason: req.reason.unwrap_or_else(|| default_reason.to_owned()),
        ..Default::default()
    };
    let outcome = match dispatch_waypoint_outcome(
        &state,
        cmd,
        "waypoint_cmd_rejected",
        "waypoint_cmd_failed",
        "waypoint_cmd_error",
        "waypoint command",
    )
    .await
    {
        Ok(o) => o,
        Err(resp) => return resp,
    };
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

pub async fn post_nav_waypoints_skip(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<WaypointControlRequest>,
) -> Response {
    handle_waypoint_control(state, headers, req, enums::WaypointCommandKind::SKIP_CURRENT, "operator_skip", false).await
}

pub async fn post_nav_waypoints_jump(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<WaypointControlRequest>,
) -> Response {
    handle_waypoint_control(state, headers, req, enums::WaypointCommandKind::JUMP_TO, "operator_jump", true).await
}

pub async fn post_nav_waypoints_pause(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<WaypointControlRequest>,
) -> Response {
    handle_waypoint_control(state, headers, req, enums::WaypointCommandKind::PAUSE, "operator_pause", false).await
}

pub async fn post_nav_waypoints_resume(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<WaypointControlRequest>,
) -> Response {
    handle_waypoint_control(state, headers, req, enums::WaypointCommandKind::RESUME, "operator_resume", true).await
}

pub async fn post_nav_waypoints_cancel(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<WaypointControlRequest>,
) -> Response {
    handle_waypoint_control(state, headers, req, enums::WaypointCommandKind::CANCEL, "operator_cancel", false).await
}

pub async fn get_nav_waypoints_checkpoint(State(state): State<Arc<GatewayState>>) -> Response {
    let ts = unix_now_s();
    let path = state.waypoint_checkpoint_path();
    let cp = match run_blocking_result("checkpoint_read_error", "checkpoint load task", move || {
        load_waypoint_checkpoint_file(&path)
            .map_err(|e| (StatusCode::INTERNAL_SERVER_ERROR, "checkpoint_read_failed", e))
    })
    .await
    {
        Ok(v) => v,
        Err(resp) => return resp,
    };
    let available = cp.is_some();
    let resumable = cp.as_ref().is_some_and(|c| c.resumable && !c.waypoints.is_empty());
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "available": available,
            "resumable": resumable,
            "checkpoint": cp,
            "ts": ts,
        }),
    )
}

pub async fn delete_nav_waypoints_checkpoint(
    State(state): State<Arc<GatewayState>>,
) -> Response {
    let st_c = Arc::clone(&state);
    let removed = match run_blocking_result("checkpoint_clear_error", "checkpoint clear task", move || {
        st_c.clear_waypoint_checkpoint_file()
            .map_err(|e| (StatusCode::INTERNAL_SERVER_ERROR, "checkpoint_clear_failed", e))
    })
    .await
    {
        Ok(v) => v,
        Err(resp) => return resp,
    };
    json_response(StatusCode::OK, json!({"ok": true, "cleared": removed, "ts": unix_now_s()}))
}

pub async fn post_nav_waypoints_resume_checkpoint(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<ResumeCheckpointRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_motion_gate(caller, "resume waypoint checkpoint") {
        return resp;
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
    let loaded = match run_blocking_result("checkpoint_read_error", "checkpoint read", move || {
        load_waypoint_checkpoint_file(&path)
            .map_err(|e| (StatusCode::INTERNAL_SERVER_ERROR, "checkpoint_corrupt", e))?
            .ok_or_else(|| {
                (
                    StatusCode::NOT_FOUND,
                    "checkpoint_not_found",
                    "No resumable waypoint checkpoint found".to_owned(),
                )
            })
    })
    .await
    {
        Ok(cp) => cp,
        Err(resp) => return resp,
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
    let cmd = WaypointMissionCommand {
        client_id: caller.unwrap_or("gateway").to_owned(),
        task_id: loaded.task_id.clone(),
        request_id,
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
        reason: format!("{clean_base}|cp={resume_meta}"),
        waypoints: loaded.waypoints.clone(),
    };
    let outcome = match dispatch_waypoint_outcome(
        &state,
        cmd,
        "checkpoint_resume_rejected",
        "checkpoint_resume_failed",
        "checkpoint_resume_error",
        "checkpoint resume",
    )
    .await
    {
        Ok(o) => o,
        Err(resp) => return resp,
    };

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
        updated_at_s: unix_now_s(),
    };
    let snap_json = activate_waypoint_mission(
        &state,
        &outcome,
        caller,
        disconnect_policy,
        req.disconnect_timeout_s,
        loaded.home_xyz,
        loaded.home_yaw,
        snap,
        &loaded.failure_policy,
        loaded.max_retries,
        loaded.loop_interval_s,
        loaded.default_speed_mps,
        loaded.default_radius_m,
    );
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
    let items = match resolve_waypoints(&state, &req.waypoints, true, 0.0, 0.0, 0).await {
        Ok(v) => v,
        Err(resp) => return resp,
    };
    let coords: Vec<[f64; 3]> = items.iter().map(|w| [w.x, w.y, w.z]).collect();
    let radius = req.acceptance_radius_m.unwrap_or(0.4);
    let optimize = req.optimize_order;
    let closed_loop = req.closed_loop;
    let timeout_s = req.timeout_s.unwrap_or(5.0).clamp(0.5, 20.0);
    let backend = Arc::clone(&state.backend);
    let plan = match run_blocking_result("multi_plan_error", "multi-plan task", move || {
        backend
            .send_multi_plan_preview(&coords, radius, optimize, closed_loop, timeout_s)
            .map_err(|e| (StatusCode::SERVICE_UNAVAILABLE, "multi_plan_failed", e))
    })
    .await
    {
        Ok(p) => p,
        Err(resp) => return resp,
    };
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::GatewayConfig;
    use crate::zenoh_bridge::OfflineMockBackend;

    // Heartbeat watchdog is opt-in via explicit disconnect_timeout_s > 0 so outdoor
    // missions without a heartbeat client do not self-abort after 20 s.
    #[tokio::test]
    async fn disconnect_watchdog_opt_in() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu_gw_wp_disc_to_{}",
            uuid::Uuid::new_v4().simple()
        ));
        let mut cfg = GatewayConfig::default();
        cfg.no_zenoh = true;
        cfg.inspection_dir = dir.clone();
        let state = GatewayState::new(cfg, OfflineMockBackend::new());

        let req_pause: WaypointMissionStartRequest = serde_json::from_value(json!({
            "disconnect_policy": "pause",
            "waypoints": [{"x": 1.0, "y": 0.0, "z": 0.0}]
        }))
        .unwrap();
        let resp = post_nav_waypoints(State(Arc::clone(&state)), HeaderMap::new(), JsonBody(req_pause)).await;
        assert_eq!(resp.status(), StatusCode::OK);
        assert_eq!(
            state
                .waypoint_disconnect
                .lock()
                .as_ref()
                .and_then(|g| g.heartbeat_timeout),
            None
        );

        let req_explicit: WaypointMissionStartRequest = serde_json::from_value(json!({
            "disconnect_policy": "return_home",
            "disconnect_timeout_s": 15.0,
            "waypoints": [{"x": 1.0, "y": 0.0, "z": 0.0}]
        }))
        .unwrap();
        let resp_exp =
            post_nav_waypoints(State(Arc::clone(&state)), HeaderMap::new(), JsonBody(req_explicit))
                .await;
        assert_eq!(resp_exp.status(), StatusCode::OK);
        assert_eq!(
            state
                .waypoint_disconnect
                .lock()
                .as_ref()
                .and_then(|g| g.heartbeat_timeout),
            Some(Duration::from_secs(15))
        );

        let req_cont: WaypointMissionStartRequest = serde_json::from_value(json!({
            "disconnect_policy": "continue",
            "disconnect_timeout_s": 15.0,
            "waypoints": [{"x": 1.0, "y": 0.0, "z": 0.0}]
        }))
        .unwrap();
        let resp2 = post_nav_waypoints(State(Arc::clone(&state)), HeaderMap::new(), JsonBody(req_cont)).await;
        assert_eq!(resp2.status(), StatusCode::OK);
        assert_eq!(
            state
                .waypoint_disconnect
                .lock()
                .as_ref()
                .and_then(|g| g.heartbeat_timeout),
            None
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    // 2D waypoints resolve hill surface Z on single-layer maps and return 409 ambiguous_goal_floor
    // on overlapping multi-floor maps.
    #[tokio::test]
    async fn waypoint_goal_z_resolution() {
        use http_body_util::BodyExt as _;
        use lingtu_map_core_rs::common::LtMapPointXyz;
        use lingtu_map_core_rs::pcd::write_binary_xyz_pcd_file;

        let root = std::env::temp_dir().join(format!(
            "lingtu_gw_wp_gz_{}",
            uuid::Uuid::new_v4().simple()
        ));
        let maps_dir = root.join("maps");
        let robots_dir = root.join("robots");
        let robot_dir = robots_dir.join("doso").join("thunder_v4");
        std::fs::create_dir_all(&robot_dir).unwrap();
        std::fs::write(
            robot_dir.join("robot.yaml"),
            "geometry:\n  support_height: 0.39\n",
        )
        .unwrap();

        let mut pts = Vec::new();
        for ix in -10..=10 {
            for iy in -10..=10 {
                // Single-layer hill at (6, 0, z=2.5).
                pts.push(LtMapPointXyz {
                    x: 6.0 + ix as f32 * 0.1,
                    y: iy as f32 * 0.1,
                    z: 2.5,
                });
                // Two-floor overlap at (12, 0, z=0.0 & z=3.8).
                pts.push(LtMapPointXyz {
                    x: 12.0 + ix as f32 * 0.1,
                    y: iy as f32 * 0.1,
                    z: 0.0,
                });
                pts.push(LtMapPointXyz {
                    x: 12.0 + ix as f32 * 0.1,
                    y: iy as f32 * 0.1,
                    z: 3.8,
                });
            }
        }
        let map_dir = maps_dir.join("campus");
        std::fs::create_dir_all(&map_dir).unwrap();
        write_binary_xyz_pcd_file(&map_dir.join("map.pcd"), &pts).unwrap();
        std::fs::write(maps_dir.join("active_map.txt"), "campus\n").unwrap();

        let mut cfg = GatewayConfig::default();
        cfg.no_zenoh = true;
        cfg.maps_dir = maps_dir;
        cfg.robots_dir = robots_dir;
        cfg.robot_model = "doso/thunder_v4".to_owned();
        cfg.inspection_dir = root.join("inspection");
        let state = GatewayState::new(cfg, OfflineMockBackend::new());
        {
            let mut tel = state.telemetry.write();
            tel.odom.z = 0.39;
            tel.odom.updated_at = Some(Instant::now());
        }

        let req_hill: WaypointMissionStartRequest = serde_json::from_value(json!({
            "waypoints": [{"x": 6.0, "y": 0.0}]
        }))
        .unwrap();
        let resp_hill = post_nav_waypoints(
            State(Arc::clone(&state)),
            HeaderMap::new(),
            JsonBody(req_hill),
        )
        .await;
        assert_eq!(resp_hill.status(), StatusCode::OK);
        let hill_body: Value = serde_json::from_slice(
            &resp_hill.into_body().collect().await.unwrap().to_bytes(),
        )
        .unwrap();
        let wp_z = hill_body["mission"]["waypoints"][0]["z"].as_f64().unwrap();
        assert!((wp_z - 2.89).abs() < 0.02, "expected ~2.89, got {wp_z:.4}");

        let req_amb: WaypointMissionStartRequest = serde_json::from_value(json!({
            "waypoints": [{"x": 12.0, "y": 0.0}]
        }))
        .unwrap();
        let resp_amb = post_nav_waypoints(
            State(Arc::clone(&state)),
            HeaderMap::new(),
            JsonBody(req_amb),
        )
        .await;
        assert_eq!(resp_amb.status(), StatusCode::CONFLICT);
        let amb_body: Value = serde_json::from_slice(
            &resp_amb.into_body().collect().await.unwrap().to_bytes(),
        )
        .unwrap();
        assert_eq!(amb_body["code"], "ambiguous_goal_floor");
        assert_eq!(amb_body["floors"].as_array().map(Vec::len), Some(2));
        let _ = std::fs::remove_dir_all(&root);
    }
}
