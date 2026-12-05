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

pub async fn post_lease(State(state): State<Arc<GatewayState>>) -> Response {
    let mode = state.mode_controller.current_status();
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "lease_id": state.session_id,
            "mode": mode.mode,
            "ttl_ms": 5000,
        }),
    )
}
