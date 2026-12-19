//! Online mode control routes (`/api/v1/mode`, `/switch`, `/stop`) and lease compatibility.

use std::sync::Arc;

use axum::extract::State;
use axum::response::Response;
use http::{HeaderMap, StatusCode};
use serde::Deserialize;
use serde_json::json;

use crate::http_util::{caller_client_id, json_response, JsonBody, OptionalJsonBody};
use crate::mode_controller::ModeSwitchRequest;
use crate::state::GatewayState;

#[derive(Debug, Default, Deserialize)]
pub struct ModeStopRequest {
    #[serde(default)]
    pub reason: Option<String>,
}

pub async fn get_mode(State(state): State<Arc<GatewayState>>) -> Response {
    json_response(StatusCode::OK, state.mode_status_json())
}

pub async fn post_mode_switch(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<ModeSwitchRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    match state.mode_controller.switch(&state, req).await {
        Ok(payload) => json_response(StatusCode::OK, payload),
        Err(err) => json_response(
            err.status,
            json!({
                "ok": false,
                "error": err.code,
                "code": err.code,
                "detail": err.message,
                "message": err.message,
                "fallback_applied": err.fallback_applied,
                "mode": state.mode_status_json(),
            }),
        ),
    }
}

pub async fn post_mode_stop(
    State(state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<ModeStopRequest>,
) -> Response {
    let reason = req.reason.unwrap_or_else(|| "operator mode stop".to_owned());
    match state.mode_controller.stop(&state, &reason).await {
        Ok(payload) => json_response(StatusCode::OK, payload),
        Err(err) => json_response(
            err.status,
            json!({
                "ok": false,
                "error": err.code,
                "code": err.code,
                "detail": err.message,
                "message": err.message,
                "fallback_applied": err.fallback_applied,
                "mode": state.mode_status_json(),
            }),
        ),
    }
}

#[derive(Debug, Default, serde::Deserialize)]
pub struct LeaseRequest {
    #[serde(default)]
    pub action: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
    #[serde(default)]
    pub ttl: Option<f64>,
    #[serde(default)]
    pub ttl_ms: Option<u64>,
    #[serde(default)]
    pub force: Option<bool>,
}

pub async fn post_lease(
    State(state): State<Arc<GatewayState>>,
    crate::http_util::OptionalJsonBody(req): crate::http_util::OptionalJsonBody<LeaseRequest>,
) -> Response {
    let holder = req
        .client_id
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or(&state.session_id)
        .to_owned();
    let action = req
        .action
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or("acquire")
        .to_ascii_lowercase();
    let requested_ttl_ms = match (req.ttl, req.ttl_ms) {
        (Some(secs), _) if secs.is_finite() && secs > 0.0 => (secs * 1000.0).round() as u64,
        (_, Some(ms)) => ms,
        _ => 5000,
    };
    let ttl_ms = requested_ttl_ms.clamp(500, 300_000);
    let force = req.force.unwrap_or(false) || action == "takeover";
    let now = std::time::Instant::now();
    let mode = state.mode_controller.current_status();

    let mut lease_guard = state.control_lease.write();
    if let Some(existing) = lease_guard.as_ref() {
        if existing.expires_at <= now {
            *lease_guard = None;
        }
    }

    match action.as_str() {
        "release" => {
            if let Some(existing) = lease_guard.as_ref() {
                if existing.holder != holder && !force {
                    return crate::http_util::error_response(
                        StatusCode::CONFLICT,
                        "not_lease_holder",
                        format!("Control lease is held by {}", existing.holder),
                    );
                }
            }
            *lease_guard = None;
            drop(lease_guard);
            state.note_lease_released(&holder);
            let payload = json!({
                "ok": true,
                "status": "released",
                "holder": serde_json::Value::Null,
                "active": false,
                "remaining_s": 0.0,
                "mode": mode.mode,
            });
            state.emit_event("lease", payload.clone());
            json_response(StatusCode::OK, payload)
        }
        "renew" => {
            if let Some(existing) = lease_guard.as_ref() {
                if existing.holder != holder {
                    return crate::http_util::error_response(
                        StatusCode::CONFLICT,
                        "not_lease_holder",
                        format!("Control lease is held by {}", existing.holder),
                    );
                }
            } else {
                return crate::http_util::error_response(
                    StatusCode::CONFLICT,
                    "not_lease_holder",
                    "No active control lease to renew",
                );
            }
            let lease_id = lease_guard
                .as_ref()
                .map(|l| l.lease_id.clone())
                .unwrap_or_else(|| uuid::Uuid::new_v4().to_string());
            *lease_guard = Some(crate::state::ControlLease {
                lease_id: lease_id.clone(),
                holder: holder.clone(),
                expires_at: now + std::time::Duration::from_millis(ttl_ms),
                ttl_ms,
            });
            drop(lease_guard);
            state.touch_waypoint_heartbeat(Some(&holder));
            let payload = json!({
                "ok": true,
                "status": "renewed",
                "lease_id": lease_id,
                "holder": holder,
                "active": true,
                "remaining_s": (ttl_ms as f64) / 1000.0,
                "ttl_ms": ttl_ms,
                "mode": mode.mode,
            });
            state.emit_event("lease", payload.clone());
            json_response(StatusCode::OK, payload)
        }
        "acquire" | "takeover" => {
            let displaced = lease_guard.as_ref().map(|e| e.holder.clone());
            if let Some(existing) = lease_guard.as_ref() {
                if existing.holder != holder && !force {
                    return crate::http_util::error_response(
                        StatusCode::CONFLICT,
                        "lease_conflict",
                        format!("Control lease is held by {}", existing.holder),
                    );
                }
            }
            let lease_id = match lease_guard.as_ref() {
                Some(existing) if existing.holder == holder => existing.lease_id.clone(),
                _ => uuid::Uuid::new_v4().to_string(),
            };
            *lease_guard = Some(crate::state::ControlLease {
                lease_id: lease_id.clone(),
                holder: holder.clone(),
                expires_at: now + std::time::Duration::from_millis(ttl_ms),
                ttl_ms,
            });
            drop(lease_guard);
            state.touch_waypoint_heartbeat(Some(&holder));
            let status_label = if action == "takeover" {
                "taken_over"
            } else {
                "acquired"
            };
            let payload = json!({
                "ok": true,
                "status": status_label,
                "lease_id": lease_id,
                "holder": holder,
                "displaced_holder": if action == "takeover" { displaced } else { None },
                "active": true,
                "remaining_s": (ttl_ms as f64) / 1000.0,
                "ttl_ms": ttl_ms,
                "mode": mode.mode,
            });
            state.emit_event("lease", payload.clone());
            json_response(StatusCode::OK, payload)
        }
        other => crate::http_util::error_response(
            StatusCode::BAD_REQUEST,
            "invalid_lease_action",
            format!("Unsupported lease action '{other}'"),
        ),
    }
}
