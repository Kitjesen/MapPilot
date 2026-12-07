//! Online mode control routes (`/api/v1/mode`, `/switch`, `/stop`) and lease compatibility.

use std::sync::Arc;

use axum::extract::State;
use axum::response::Response;
use http::StatusCode;
use serde::Deserialize;
use serde_json::json;

use crate::http_util::{json_response, JsonBody, OptionalJsonBody};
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
    JsonBody(req): JsonBody<ModeSwitchRequest>,
) -> Response {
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
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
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
    let ttl_ms = req.ttl_ms.unwrap_or(5000).clamp(500, 60_000);
    let force = req.force.unwrap_or(false);
    let now = std::time::Instant::now();
    let mut lease_guard = state.control_lease.write();
    if let Some(existing) = lease_guard.as_ref() {
        if existing.expires_at > now && existing.holder != holder && !force {
            return crate::http_util::error_response(
                StatusCode::CONFLICT,
                "lease_held",
                format!("Control lease is held by {}", existing.holder),
            );
        }
    }
    let lease_id = match lease_guard.as_ref() {
        Some(existing) if existing.holder == holder && existing.expires_at > now => {
            existing.lease_id.clone()
        }
        _ => uuid::Uuid::new_v4().to_string(),
    };
    *lease_guard = Some(crate::state::ControlLease {
        lease_id: lease_id.clone(),
        holder: holder.clone(),
        expires_at: now + std::time::Duration::from_millis(ttl_ms),
        ttl_ms,
    });
    drop(lease_guard);
    let mode = state.mode_controller.current_status();
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "lease_id": lease_id,
            "holder": holder,
            "mode": mode.mode,
            "ttl_ms": ttl_ms,
        }),
    )
}
