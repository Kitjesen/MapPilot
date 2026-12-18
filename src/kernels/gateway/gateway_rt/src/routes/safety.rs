//! Safety status, E-stop latch/release, and immediate motion stop routes.

use std::sync::Arc;
use std::time::Instant;

use axum::extract::State;
use axum::response::Response;
use http::StatusCode;
use lingtu_zenoh_bus::generated::enums;
use serde::Deserialize;
use serde_json::json;

use crate::http_util::{error_response, json_response, OptionalJsonBody};
use crate::state::GatewayState;

fn spawn_async_explore_stop(
    state: &Arc<GatewayState>,
    target: Option<(String, String)>,
    reason: &str,
) {
    let Some((run_id, product_session_id)) = target else {
        return;
    };
    let backend = Arc::clone(&state.backend);
    let reason_owned = reason.to_owned();
    tokio::task::spawn_blocking(move || {
        let _ = backend.send_explore_stop(&run_id, &product_session_id, &reason_owned);
    });
}

#[derive(Debug, Default, Deserialize)]
pub struct EstopRequest {
    #[serde(default)]
    pub active: Option<bool>,
    #[serde(default)]
    pub enabled: Option<bool>,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default)]
    pub source: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct StopRequest {
    #[serde(default)]
    pub reason: Option<String>,
}

pub async fn get_safety(State(state): State<Arc<GatewayState>>) -> Response {
    json_response(StatusCode::OK, state.safety_json())
}

pub async fn post_estop(
    State(state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<EstopRequest>,
) -> Response {
    // Activate-only contract (matching `src/gateway/routes/safety.py`): release requires
    // `/api/v1/safety/estop/release` or `/api/v1/estop/reset`.
    if req.active == Some(false) || req.enabled == Some(false) {
        return json_response(
            StatusCode::CONFLICT,
            json!({
                "ok": false,
                "accepted": false,
                "error": "estop_release_not_allowed",
                "code": "estop_release_not_allowed",
                "detail": "This endpoint can activate E-STOP but cannot clear it.",
                "message": "This endpoint can activate E-STOP but cannot clear it.",
                "safety": state.safety_json(),
            }),
        );
    }
    let reason = req.reason.unwrap_or_else(|| "operator estop".to_owned());
    let source = req.source.unwrap_or_else(|| "gateway".to_owned());
    latch_estop_inner(&state, &reason, &source).await
}

pub async fn post_estop_release(
    State(state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<EstopRequest>,
) -> Response {
    let reason = req
        .reason
        .unwrap_or_else(|| "operator estop release".to_owned());
    release_estop_inner(&state, &reason).await
}

async fn latch_estop_inner(state: &Arc<GatewayState>, reason: &str, source: &str) -> Response {
    // Latch immediately in local state so concurrent teleop/goal requests are blocked at once,
    // while leaving `zero_output` / nav cancellation unconfirmed until backend ACK.
    {
        let mut tel = state.telemetry.write();
        tel.safety.estop_latched = true;
        tel.safety.estop_reason = reason.to_owned();
        tel.safety.estop_source = source.to_owned();
        tel.safety.updated_at = Some(Instant::now());
    }
    state.yunzhuo.notify_wake();

    let explore_target = state.active_explore_identity();
    let backend = Arc::clone(&state.backend);
    let reason_owned = reason.to_owned();
    // Send and await navd E-STOP first so neither Follow cancel nor Explore stop can delay braking,
    // then immediately dispatch hardware Damp through the driver channel.
    let backend_res = tokio::task::spawn_blocking(move || {
        let _ = backend.send_operator_sample(
            "gateway-estop",
            1,
            1,
            0.0,
            0.0,
            0.0,
            false,
            false,
            100,
        );
        let nav_res =
            backend.send_nav_simple(enums::NavigationCommandKind::ESTOP, "", &reason_owned);
        let damp_res = backend.send_driver_damp(&reason_owned);
        (nav_res, damp_res)
    })
    .await;

    // Cancel secondary tasks after ESTOP has been dispatched to navd so an unresponsive
    // explore daemon or follow cleanup never delays emergency braking.
    let _ = state.follow.cancel_for_estop(reason).await;
    state.mode_controller.clear_follow_lease();
    spawn_async_explore_stop(state, explore_target, reason);

    let (nav_res, damp_res) = match backend_res {
        Ok(pair) => pair,
        Err(err) => {
            return error_response(
                StatusCode::INTERNAL_SERVER_ERROR,
                "estop_dispatch_error",
                format!("estop dispatch failed: {err}"),
            );
        }
    };

    let (driver_damped, driver_damp_reason) = match damp_res {
        Ok(out) if out.accepted => (true, out.reason),
        Ok(out) => (false, out.reason),
        Err(err) => (false, err),
    };
    if !driver_damped
        && !driver_damp_reason.is_empty()
        && driver_damp_reason != "driver_damp_unavailable"
    {
        state.runtime_logs.record(
            "Driver damp dispatch warning",
            "warn",
            "safety",
            &driver_damp_reason,
            source,
        );
    }

    match nav_res {
        Ok(outcome) if outcome.accepted => {
            {
                let mut tel = state.telemetry.write();
                tel.safety.zero_output = true;
                if driver_damped {
                    tel.safety.fsm = "damping".to_owned();
                    tel.safety.motors_enabled = false;
                }
                tel.safety.updated_at = Some(Instant::now());
                tel.teleop.last_vx = 0.0;
                tel.teleop.last_vy = 0.0;
                tel.teleop.last_wz = 0.0;
                tel.teleop.deadman_active = false;
                tel.exploration.active = false;
                tel.exploration.state = "cancelled".to_owned();
                tel.nav.lifecycle_state = enums::NavigationLifecycle::CANCELLED;
            }
            state.runtime_logs.record("E-stop latched", "warn", "safety", reason, source);
            let safety = state.safety_json();
            state.emit_event("safety", safety.clone());
            state.emit_event("estop", safety.clone());
            json_response(
                StatusCode::OK,
                json!({
                    "ok": true,
                    "accepted": true,
                    "estop": true,
                    "estop_latched": true,
                    "driver_damped": driver_damped,
                    "driver_damp_reason": driver_damp_reason,
                    "reason": reason,
                    "safety": safety,
                }),
            )
        }
        Ok(outcome) => {
            let safety = state.safety_json();
            state.emit_event("safety", safety.clone());
            json_response(
                StatusCode::CONFLICT,
                json!({
                    "ok": false,
                    "accepted": false,
                    "estop": true,
                    "estop_latched": true,
                    "driver_damped": driver_damped,
                    "driver_damp_reason": driver_damp_reason,
                    "error": "estop_rejected",
                    "code": "estop_rejected",
                    "detail": outcome.reason,
                    "message": outcome.reason,
                    "safety": safety,
                }),
            )
        }
        Err(err) => {
            state.runtime_logs.record(
                "E-stop dispatch failed",
                "error",
                "safety",
                &err,
                source,
            );
            let safety = state.safety_json();
            state.emit_event("safety", safety.clone());
            json_response(
                StatusCode::SERVICE_UNAVAILABLE,
                json!({
                    "ok": false,
                    "accepted": false,
                    "estop": true,
                    "estop_latched": true,
                    "driver_damped": driver_damped,
                    "driver_damp_reason": driver_damp_reason,
                    "error": "estop_dispatch_failed",
                    "code": "estop_dispatch_failed",
                    "detail": err,
                    "message": err,
                    "safety": safety,
                }),
            )
        }
    }
}

async fn release_estop_inner(state: &Arc<GatewayState>, reason: &str) -> Response {
    {
        let tel = state.telemetry.read();
        let fresh = tel
            .safety
            .updated_at
            .is_some_and(|t| t.elapsed() <= std::time::Duration::from_secs(3));
        if fresh && tel.safety.driver_connected && tel.safety.hw_estop_active {
            return error_response(
                StatusCode::CONFLICT,
                "hw_estop_active",
                "Cannot release E-stop while hardware damping is active",
            );
        }
    }
    let backend = Arc::clone(&state.backend);
    let reason_owned = reason.to_owned();
    let res = tokio::task::spawn_blocking(move || {
        backend.send_nav_simple(enums::NavigationCommandKind::CLEAR_ESTOP, "", &reason_owned)
    })
    .await;

    match res {
        Ok(Ok(outcome)) if outcome.accepted => {
            {
                let mut tel = state.telemetry.write();
                tel.safety.estop_latched = false;
                tel.safety.estop_reason.clear();
                tel.safety.estop_source.clear();
                tel.safety.updated_at = Some(Instant::now());
            }
            let safety = state.safety_json();
            state.yunzhuo.notify_wake();
            state.runtime_logs.record(
                "E-stop released",
                "ok",
                "safety",
                reason,
                "gateway",
            );
            state.emit_event("safety", safety.clone());
            json_response(
                StatusCode::OK,
                json!({
                    "ok": true,
                    "accepted": true,
                    "estop": false,
                    "estop_latched": false,
                    "safety": safety,
                }),
            )
        }
        Ok(Ok(outcome)) => error_response(
            StatusCode::CONFLICT,
            "estop_release_rejected",
            outcome.reason,
        ),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "estop_release_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "estop_release_error",
            format!("estop release task failed: {err}"),
        ),
    }
}

pub async fn post_stop(
    State(state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<StopRequest>,
) -> Response {
    let reason = req.reason.unwrap_or_else(|| "operator stop".to_owned());
    let explore_target = state.active_explore_identity();
    let backend = Arc::clone(&state.backend);
    let reason_owned = reason.clone();
    // Dispatch navd STOP first before cancelling Follow or switching standby mode.
    let res = tokio::task::spawn_blocking(move || {
        let _ = backend.send_operator_sample(
            "gateway-stop",
            1,
            1,
            0.0,
            0.0,
            0.0,
            false,
            false,
            150,
        );
        backend.send_nav_simple(enums::NavigationCommandKind::STOP, "", &reason_owned)
    })
    .await;

    if let Some((active_id, active_sess)) = state.follow.active_follow_ref() {
        let _ = state
            .follow
            .cancel_follow_task(&active_id, &active_sess, &reason, "")
            .await;
        state
            .mode_controller
            .restore_follow_standby_mode(&state, None, Some(&active_id), &reason)
            .await;
    } else if state.follow.is_active_follow() {
        let _ = state.follow.stop_servo("", &state.session_id).await;
        state.mode_controller.clear_follow_lease();
    }
    spawn_async_explore_stop(&state, explore_target, &reason);

    match res {
        Ok(Ok(outcome)) if outcome.accepted => {
            {
                let mut tel = state.telemetry.write();
                tel.teleop.last_vx = 0.0;
                tel.teleop.last_vy = 0.0;
                tel.teleop.last_wz = 0.0;
                tel.teleop.deadman_active = false;
                tel.safety.zero_output = true;
                tel.exploration.active = false;
                tel.exploration.state = "idle".to_owned();
                if matches!(
                    tel.nav.lifecycle_state,
                    enums::NavigationLifecycle::PLANNING
                        | enums::NavigationLifecycle::EXECUTING
                        | enums::NavigationLifecycle::RECOVERING
                ) {
                    tel.nav.lifecycle_state = enums::NavigationLifecycle::CANCELLED;
                }
            }
            state.emit_event("stopped", json!({"reason": reason}));
            json_response(
                StatusCode::OK,
                json!({
                    "ok": true,
                    "accepted": outcome.accepted,
                    "request_id": outcome.request_id,
                    "reason": outcome.reason,
                }),
            )
        }
        Ok(Ok(outcome)) => error_response(StatusCode::CONFLICT, "stop_rejected", outcome.reason),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "stop_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "stop_error",
            format!("stop dispatch failed: {err}"),
        ),
    }
}
