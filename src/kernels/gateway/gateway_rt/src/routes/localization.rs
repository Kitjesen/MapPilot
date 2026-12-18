//! Localization status, relocalization, initial-pose, and reset routes via direct Zenoh RPC.

use std::sync::Arc;
use std::time::Instant;

use axum::extract::State;
use axum::response::Response;
use http::{HeaderMap, StatusCode};
use serde::Deserialize;
use serde_json::json;

use crate::http_util::{
    caller_client_id, error_response, header_client_id, json_response, JsonBody, OptionalJsonBody,
};
use crate::mode_controller::{is_safe_map_name, InitialPoseInput};
use crate::state::GatewayState;

#[derive(Debug, Default, Deserialize)]
pub struct RelocalizeRequest {
    #[serde(default, alias = "map_id")]
    pub map_name: Option<String>,
    #[serde(default)]
    pub map_path: Option<String>,
    #[serde(default)]
    pub mode: Option<String>,
    #[serde(default)]
    pub initial_pose: Option<InitialPoseInput>,
    #[serde(default)]
    pub x: Option<f64>,
    #[serde(default)]
    pub y: Option<f64>,
    #[serde(default)]
    pub z: Option<f64>,
    #[serde(default)]
    pub yaw: Option<f64>,
    #[serde(default)]
    pub timeout_s: Option<f64>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Deserialize)]
pub struct InitialPoseRequest {
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: f64,
    #[serde(default)]
    pub yaw: f64,
    #[serde(default, alias = "map_id")]
    pub map_name: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

fn default_true() -> bool {
    true
}

#[derive(Debug, Deserialize)]
pub struct MapTrackingRequest {
    #[serde(default = "default_true")]
    pub enabled: bool,
    #[serde(default, alias = "map_id")]
    pub map_name: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

impl Default for MapTrackingRequest {
    fn default() -> Self {
        Self {
            enabled: true,
            map_name: None,
            client_id: None,
        }
    }
}

pub async fn get_localization_status(State(state): State<Arc<GatewayState>>) -> Response {
    json_response(StatusCode::OK, state.localization_status_json())
}

pub async fn post_relocalize(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<RelocalizeRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    let initial_pose = if let Some(pose_input) = &req.initial_pose {
        match pose_input.to_xyzyaw() {
            Ok(arr) => Some(arr),
            Err(msg) => return error_response(StatusCode::BAD_REQUEST, "invalid_pose", msg),
        }
    } else {
        match (req.x, req.y) {
            (Some(x), Some(y)) => {
                let z = req.z.unwrap_or(0.0);
                let yaw = req.yaw.unwrap_or(0.0);
                if !x.is_finite() || !y.is_finite() || !z.is_finite() || !yaw.is_finite() {
                    return error_response(
                        StatusCode::BAD_REQUEST,
                        "invalid_pose",
                        "relocalization pose coordinates must be finite",
                    );
                }
                Some([x, y, z, yaw])
            }
            _ => None,
        }
    };

    let mode = req
        .mode
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_ascii_lowercase);
    let action = match mode.as_deref() {
        Some("seeded") => {
            if initial_pose.is_none() {
                return error_response(
                    StatusCode::BAD_REQUEST,
                    "initial_pose_required",
                    "Seeded relocalization requires a finite initial_pose",
                );
            }
            "seeded_relocalize"
        }
        Some("global") => "global_relocalize",
        Some(other) => {
            return error_response(
                StatusCode::BAD_REQUEST,
                "invalid_relocalization_mode",
                format!("Unsupported relocalization mode '{other}'; expected 'seeded' or 'global'"),
            );
        }
        None => {
            if initial_pose.is_some() {
                "seeded_relocalize"
            } else {
                "global_relocalize"
            }
        }
    };

    let map_path = if let Some(p) = req.map_path.filter(|s| !s.trim().is_empty()) {
        p
    } else if let Some(name) = req.map_name.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
        if !is_safe_map_name(name) {
            return error_response(StatusCode::BAD_REQUEST, "invalid_map_name", "Invalid map_name");
        }
        state
            .config
            .maps_dir
            .join(name)
            .join("map.pcd")
            .to_string_lossy()
            .into_owned()
    } else {
        String::new()
    };

    let timeout_s = req.timeout_s.unwrap_or(35.0).clamp(0.5, 120.0);
    dispatch_slam_rpc(&state, action, &map_path, initial_pose, timeout_s).await
}

pub async fn post_initial_pose(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<InitialPoseRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    if !req.x.is_finite() || !req.y.is_finite() || !req.z.is_finite() || !req.yaw.is_finite() {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_pose",
            "initial pose coordinates must be finite",
        );
    }
    let map_path = req
        .map_name
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty() && is_safe_map_name(s))
        .map(|n| {
            state
                .config
                .maps_dir
                .join(n)
                .join("map.pcd")
                .to_string_lossy()
                .into_owned()
        })
        .unwrap_or_default();
    dispatch_slam_rpc(
        &state,
        "seeded_relocalize",
        &map_path,
        Some([req.x, req.y, req.z, req.yaw]),
        15.0,
    )
    .await
}

pub async fn post_localization_reset(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
) -> Response {
    if let Err(resp) = state.check_control_lease(header_client_id(&headers)) {
        return resp;
    }
    let mode = state.mode_controller.current_status();
    if mode.mode == "map" {
        return error_response(
            StatusCode::CONFLICT,
            "localization_reset_not_applicable",
            "Localization reset is not applicable while mapping is active",
        );
    }
    let (action, map_path) = match mode.map_name.as_deref() {
        Some(name)
            if !name.is_empty()
                && matches!(mode.mode.as_str(), "nav" | "explore")
                && is_safe_map_name(name) =>
        {
            (
                "start_localization",
                state
                    .config
                    .maps_dir
                    .join(name)
                    .join("map.pcd")
                    .to_string_lossy()
                    .into_owned(),
            )
        }
        _ => ("start_odometry", String::new()),
    };
    dispatch_slam_rpc(&state, action, &map_path, None, 15.0).await
}

pub async fn post_map_tracking(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<MapTrackingRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    let map_path = match req
        .map_name
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
    {
        Some(name) => {
            if !is_safe_map_name(name) {
                return error_response(
                    StatusCode::BAD_REQUEST,
                    "invalid_map_name",
                    "Invalid map_name",
                );
            }
            state
                .config
                .maps_dir
                .join(name)
                .join("map.pcd")
                .to_string_lossy()
                .into_owned()
        }
        None => String::new(),
    };
    let action = if req.enabled {
        "track_against_map"
    } else {
        "disable_map_tracking"
    };
    dispatch_slam_rpc(&state, action, &map_path, None, 10.0).await
}

async fn dispatch_slam_rpc(
    state: &Arc<GatewayState>,
    action: &str,
    map_path: &str,
    initial_pose: Option<[f64; 4]>,
    timeout_s: f64,
) -> Response {
    let backend = Arc::clone(&state.backend);
    let action_owned = action.to_owned();
    let map_path_owned = map_path.to_owned();
    let res = tokio::task::spawn_blocking(move || {
        backend.send_slam_relocalization(&action_owned, &map_path_owned, initial_pose, timeout_s)
    })
    .await;

    match res {
        Ok(Ok(outcome)) => {
            {
                let mut tel = state.telemetry.write();
                tel.localization.state = outcome.state.clone();
                tel.localization.quality = outcome.quality;
                tel.localization.map_loaded = outcome.map_loaded;
                tel.localization.message = outcome.message.clone();
                tel.localization.track_against_map_supported = outcome.track_against_map_supported;
                tel.localization.track_against_map_enabled = outcome.track_against_map_enabled;
                tel.localization.updated_at = Some(Instant::now());
            }
            let payload = json!({
                "ok": outcome.success,
                "success": outcome.success,
                "action": outcome.action,
                "state": outcome.state,
                "quality": outcome.quality,
                "map_loaded": outcome.map_loaded,
                "message": outcome.message,
                "track_against_map_supported": outcome.track_against_map_supported,
                "track_against_map_enabled": outcome.track_against_map_enabled,
            });
            state.emit_event("localization", payload.clone());
            if outcome.success {
                json_response(StatusCode::OK, payload)
            } else {
                json_response(StatusCode::CONFLICT, payload)
            }
        }
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "slam_rpc_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "slam_rpc_error",
            format!("slam RPC failed: {err}"),
        ),
    }
}
