//! Health, status, readiness, session, metrics, and app bootstrap routes.

use std::sync::Arc;
use std::time::Duration;

use axum::extract::State;
use axum::response::Response;
use http::StatusCode;
use serde_json::json;

use crate::http_util::{iso_now_utc, json_response, unix_now_s};
use crate::state::{GatewayState, DEFAULT_FRESHNESS_SECS};

pub async fn get_health(State(state): State<Arc<GatewayState>>) -> Response {
    let mode = state.mode_controller.current_status();
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "status": "ok",
            "service": "lingtu_gateway",
            "runtime": "rust",
            "version": env!("CARGO_PKG_VERSION"),
            "uptime_s": state.uptime_s(),
            "mode": mode.mode,
            "zenoh_live": state.backend.is_live_zenoh(),
            "timestamp": unix_now_s(),
            "iso_time": iso_now_utc(),
        }),
    )
}

pub async fn get_status(State(state): State<Arc<GatewayState>>) -> Response {
    json_response(StatusCode::OK, state.snapshot_json())
}

pub async fn get_session(State(state): State<Arc<GatewayState>>) -> Response {
    json_response(StatusCode::OK, state.session_json())
}

pub async fn get_readiness(State(state): State<Arc<GatewayState>>) -> Response {
    let tel = state.telemetry.read();
    let mode = state.mode_controller.current_status();
    let freshness = Duration::from_secs(DEFAULT_FRESHNESS_SECS);
    let odom_fresh = tel.odom.is_fresh(freshness);
    let nav_fresh = tel
        .nav
        .nav_state_updated_at
        .is_some_and(|t| t.elapsed() <= freshness);
    let safety_fresh = tel
        .safety
        .updated_at
        .is_some_and(|t| t.elapsed() <= freshness);
    let estop = tel.safety.estop_latched;
    let driver_ready = tel.safety.driver_motion_available();
    let ready = !state.is_shutting_down() && !estop && !mode.switching;
    let motion_ready = ready
        && driver_ready
        && (!state.backend.is_live_zenoh() || (odom_fresh && nav_fresh && safety_fresh));

    json_response(
        StatusCode::OK,
        json!({
            "ready": ready,
            "motion_ready": motion_ready,
            "startup_state": if !state.is_shutting_down() { "ready" } else { "stopping" },
            "status": if ready { "ready" } else { "not_ready" },
            "mode": mode.mode,
            "switching": mode.switching,
            "estop": estop,
            "zenoh_live": state.backend.is_live_zenoh(),
            "checks": {
                "gateway": !state.is_shutting_down(),
                "estop_clear": !estop,
                "mode_stable": !mode.switching,
                "odometry_fresh": odom_fresh,
                "nav_state_fresh": nav_fresh,
                "driver_ready": driver_ready,
            },
            "uptime_s": state.uptime_s(),
        }),
    )
}

pub async fn get_metrics(State(state): State<Arc<GatewayState>>) -> Response {
    let (http_requests, ws_connections) = state.metrics_counts();
    let cloud_points = state.cloud_map_points();
    json_response(
        StatusCode::OK,
        json!({
            "uptime_s": state.uptime_s(),
            "http_requests": http_requests,
            "ws_connections": ws_connections,
            "cloud_points": cloud_points,
            "sse_subscribers": state.event_tx.receiver_count(),
            "cloud_subscribers": state.cloud_tx.receiver_count(),
            "zenoh_live": state.backend.is_live_zenoh(),
        }),
    )
}

pub async fn get_app_bootstrap(State(state): State<Arc<GatewayState>>) -> Response {
    let resolved_model = if !state.config.robot_model.is_empty() {
        state.config.robot_model.clone()
    } else {
        state.telemetry.read().joints.robot_model.clone()
    };
    let robot_model = if resolved_model.is_empty() {
        serde_json::Value::Null
    } else {
        json!(resolved_model)
    };
    json_response(
        StatusCode::OK,
        json!({
            "version": env!("CARGO_PKG_VERSION"),
            "runtime": "rust",
            "profile": state.config.profile,
            "robot_name": state.config.robot_name,
            "robot": {
                "name": state.config.robot_name,
                "model": robot_model,
            },
            "media": {
                "teleop_ws": "/ws/teleop",
                "cloud_ws": "/ws/cloud",
                "scan_ws": "/ws/scan",
                "events_sse": "/api/v1/events",
                "whep_url": "/api/v1/webrtc/whep",
                "video_status": "/api/v1/video/status",
                "camera_snapshot": "/api/v1/camera/snapshot",
                "map_minimap": "/api/v1/maps/{name}/minimap",
            },
            "links": {
                "map_minimap": "/api/v1/maps/{name}/minimap",
                "visual_servo": "/api/v1/visual_servo",
                "follow_stop_active": "/api/v1/follow/stop_active",
            },
            "control": {
                "teleop": {
                    "ws_path": "/ws/teleop",
                    "deadman_timeout_ms": state.config.teleop_deadman_ms,
                    "limits": {
                        "linear_mps": state.config.teleop_max_linear_mps,
                        "lateral_mps": state.config.teleop_max_lateral_mps,
                        "yaw_rad_s": state.config.teleop_max_yaw_rps,
                        "max_vx_mps": state.config.teleop_max_linear_mps,
                        "max_vy_mps": state.config.teleop_max_lateral_mps,
                        "max_wz_rps": state.config.teleop_max_yaw_rps,
                    },
                },
            },
            "session": state.session_json(),
            "mode": state.mode_status_json(),
            "state": state.snapshot_json(),
            "auth_required": state.auth.enabled(),
        }),
    )
}

pub async fn get_app_capabilities(State(state): State<Arc<GatewayState>>) -> Response {
    let whep = state.whep_upstream.is_some();
    let agent = state.agent_upstream.is_some();
    json_response(
        StatusCode::OK,
        json!({
            "runtime": "lingtu_gateway_rs",
            "profile": state.config.profile,
            "teleop": true,
            "navigation": true,
            "mapping": true,
            "exploration": true,
            "video_whep": whep,
            "semantic_agent": agent,
            "auth_enabled": state.auth.enabled(),
            "modes": crate::mode_controller::SUPPORTED_MODES,
            "features": {
                "map_management": true,
                "teleop": true,
                "navigation": true,
                "mapping": true,
                "exploration": true,
                "video_whep": whep,
                "semantic_agent": agent,
            },
        }),
    )
}

pub async fn get_app_traffic(State(state): State<Arc<GatewayState>>) -> Response {
    let (http_requests, ws_connections) = state.metrics_counts();
    json_response(
        StatusCode::OK,
        json!({
            "http_requests": http_requests,
            "ws_connections": ws_connections,
            "sse_subscribers": state.event_tx.receiver_count(),
            "cloud_subscribers": state.cloud_tx.receiver_count(),
            "uptime_s": state.uptime_s(),
        }),
    )
}

pub async fn get_path(State(state): State<Arc<GatewayState>>) -> Response {
    let tel = state.telemetry.read();
    let path_points: Vec<serde_json::Value> = tel
        .nav
        .global_path
        .iter()
        .map(|p| json!({"x": p[0], "y": p[1], "z": p[2]}))
        .collect();
    json_response(
        StatusCode::OK,
        json!({
            "frame_id": "map",
            "ts": unix_now_s(),
            "path": path_points,
            "global_path": tel.nav.global_path,
            "local_path": tel.nav.local_path,
            "goal": tel.nav.goal.map(|g| json!({"x": g[0], "y": g[1], "z": g[2], "yaw": g[3]})),
        }),
    )
}

pub async fn get_scene_graph(State(state): State<Arc<GatewayState>>) -> Response {
    json_response(
        StatusCode::OK,
        json!({
            "available": state.agent_upstream.is_some(),
            "objects": [],
            "relations": [],
            "rooms": [],
        }),
    )
}

pub async fn get_services_status(State(state): State<Arc<GatewayState>>) -> Response {
    let tel = state.telemetry.read();
    let freshness = Duration::from_secs(DEFAULT_FRESHNESS_SECS);
    json_response(
        StatusCode::OK,
        json!({
            "gateway": {"running": true, "runtime": "rust", "uptime_s": state.uptime_s()},
            "zenoh": {"connected": state.backend.is_live_zenoh()},
            "navd": {"fresh": tel.nav.nav_state_updated_at.is_some_and(|t| t.elapsed() <= freshness)},
            "slamd": {"fresh": tel.odom.is_fresh(freshness), "state": tel.localization.state},
            "mapd": {"running": tel.map_runtime.running, "live": tel.map_runtime.live},
            "driver": {"connected": tel.safety.driver_connected, "ready": tel.safety.driver_motion_available()},
            "whep": {"configured": state.whep_upstream.is_some()},
            "agent": {"configured": state.agent_upstream.is_some()},
        }),
    )
}
