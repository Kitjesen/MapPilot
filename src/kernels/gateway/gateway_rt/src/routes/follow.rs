//! Native Rust HTTP routes for person following and visual servoing (`/api/v1/follow*`, `/api/v1/visual_servo*`).

use std::sync::Arc;

use axum::extract::{Path as AxumPath, Request, State};
use axum::response::Response;
use http::{HeaderMap, StatusCode};
use serde::Deserialize;
use serde_json::{json, Value};

use crate::http_util::{
    caller_client_id, json_response, parse_query_map, JsonBody, OptionalJsonBody,
};
use crate::state::GatewayState;

#[derive(Debug, Default, Deserialize)]
pub struct VisualServoRequest {
    #[serde(default, alias = "action")]
    pub mode: Option<String>,
    #[serde(default, alias = "description", deserialize_with = "deserialize_null_default")]
    pub target: String,
    #[serde(default, deserialize_with = "deserialize_null_default")]
    pub target_id: String,
    #[serde(default)]
    pub follow_task_id: Option<String>,
    #[serde(default)]
    pub product_session_id: Option<String>,
    #[serde(default)]
    pub require_confirmation: bool,
    #[serde(default)]
    pub force_active: bool,
    #[serde(default, deserialize_with = "deserialize_null_default")]
    pub request_id: String,
    #[serde(default = "default_client_id", deserialize_with = "deserialize_null_client_id")]
    pub client_id: String,
    #[serde(default)]
    pub reason: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct FollowStopActiveRequest {
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default)]
    pub request_id: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct FollowTargetConfirmRequest {
    #[serde(default)]
    pub follow_task_id: Option<String>,
    #[serde(default)]
    pub product_session_id: Option<String>,
    #[serde(default, deserialize_with = "deserialize_null_default")]
    pub target_id: String,
    #[serde(default)]
    pub observation_sequence: u64,
    #[serde(default)]
    pub request_id: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct FollowTaskCancelRequest {
    #[serde(default)]
    pub product_session_id: Option<String>,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default)]
    pub request_id: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

fn deserialize_null_default<'de, D, T>(deserializer: D) -> Result<T, D::Error>
where
    T: Default + Deserialize<'de>,
    D: serde::Deserializer<'de>,
{
    Ok(Option::<T>::deserialize(deserializer)?.unwrap_or_default())
}

fn deserialize_null_client_id<'de, D>(deserializer: D) -> Result<String, D::Error>
where
    D: serde::Deserializer<'de>,
{
    Ok(Option::<String>::deserialize(deserializer)?
        .filter(|s| !s.is_empty())
        .unwrap_or_else(default_client_id))
}

fn default_client_id() -> String {
    "unknown".to_owned()
}

fn with_ok(mut body: Value) -> Value {
    let accepted = body.get("accepted").and_then(Value::as_bool).unwrap_or(false);
    if let Some(obj) = body.as_object_mut() {
        obj.entry("ok".to_owned()).or_insert_with(|| json!(accepted));
    }
    body
}

pub async fn get_follow_status(State(state): State<Arc<GatewayState>>) -> Response {
    json_response(StatusCode::OK, state.follow.status_json())
}

pub async fn get_visual_servo_target(State(state): State<Arc<GatewayState>>) -> Response {
    let status = state.follow.status_json();
    json_response(
        StatusCode::OK,
        json!({
            "mode": status.get("mode").cloned().unwrap_or(json!("idle")),
            "target": status.get("target").cloned().unwrap_or(Value::Null),
            "target_id": status.get("target_id").cloned().unwrap_or(Value::Null),
            "follow_task_id": status.get("follow_task_id").cloned().unwrap_or(Value::Null),
            "product_session_id": status.get("product_session_id").cloned().unwrap_or(json!(state.session_id)),
        }),
    )
}

pub async fn post_visual_servo(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<VisualServoRequest>,
) -> Response {
    let raw_mode = req.mode.as_deref().unwrap_or("status").trim().to_ascii_lowercase();
    if raw_mode != "status" && raw_mode != "stop" {
        let body_client = Some(req.client_id.as_str())
            .filter(|s| !s.trim().is_empty() && s.trim() != "unknown");
        let caller = caller_client_id(body_client, &headers);
        if let Err(resp) = state.check_control_lease(caller) {
            return resp;
        }
    }
    match raw_mode.as_str() {
        "status" => json_response(StatusCode::OK, state.follow.status_json()),
        "find" => {
            if state.is_estop_latched() {
                return json_response(
                    StatusCode::CONFLICT,
                    with_ok(json!({
                        "accepted": false,
                        "error": "estop_latched",
                        "reason": "estop_latched",
                    })),
                );
            }
            let (ok, reason) = state.follow.start_find(&req.target).await;
            let code = if ok { StatusCode::OK } else { StatusCode::CONFLICT };
            json_response(
                code,
                with_ok(json!({
                    "accepted": ok,
                    "mode": "find",
                    "visual_target": req.target,
                    "reason": reason,
                })),
            )
        }
        "follow" => handle_start_follow(&state, req).await,
        "stop" => handle_stop_servo(&state, req).await,
        other => json_response(
            StatusCode::BAD_REQUEST,
            with_ok(json!({
                "accepted": false,
                "error": "invalid_visual_servo_mode",
                "reason": format!("unsupported visual_servo mode '{other}'"),
            })),
        ),
    }
}

async fn handle_start_follow(state: &Arc<GatewayState>, req: VisualServoRequest) -> Response {
    if state.is_estop_latched() {
        return json_response(
            StatusCode::CONFLICT,
            with_ok(json!({
                "accepted": false,
                "status": "rejected",
                "stage": "rejected",
                "mode": "follow",
                "error": "estop_latched",
                "reason": "estop_latched",
            })),
        );
    }

    if let Some(early) = state.follow.precheck_start_follow(
        &req.target,
        &req.target_id,
        &req.request_id,
        &req.client_id,
        req.require_confirmation,
    ) {
        return json_response(StatusCode::OK, with_ok(early));
    }

    if !state.follow.detector_ready() {
        return json_response(
            StatusCode::SERVICE_UNAVAILABLE,
            with_ok(json!({
                "accepted": false,
                "status": "rejected",
                "stage": "rejected",
                "mode": "follow",
                "error": "detector_unavailable",
                "reason": "detector_unavailable",
            })),
        );
    }

    if let Some(blocker) = state.mode_controller.follow_mode_blocker() {
        return json_response(
            StatusCode::CONFLICT,
            with_ok(json!({
                "accepted": false,
                "status": "rejected",
                "stage": "rejected",
                "mode": "follow",
                "error": blocker,
                "reason": blocker,
            })),
        );
    }

    let lease_token = if !req.require_confirmation {
        match state
            .mode_controller
            .acquire_follow_autonomy_mode(state, None)
            .await
        {
            Ok(tok) => tok,
            Err(code) => {
                return json_response(
                    StatusCode::CONFLICT,
                    with_ok(json!({
                        "accepted": false,
                        "status": "rejected",
                        "stage": "rejected",
                        "mode": "follow",
                        "error": code,
                        "reason": code,
                    })),
                );
            }
        }
    } else {
        None
    };

    let receipt = state
        .follow
        .start_follow(
            &req.target,
            &req.target_id,
            &req.request_id,
            &req.client_id,
            req.require_confirmation,
        )
        .await;

    let accepted_active = receipt["accepted"].as_bool() == Some(true)
        && receipt["terminal"].as_bool() != Some(true)
        && receipt["reason"].as_str() != Some("replayed");
    if let Some(tok) = lease_token {
        if accepted_active {
            if let Some(tid) = receipt["follow_task_id"].as_str() {
                state.mode_controller.bind_follow_autonomy_task(&tok, tid);
            }
        } else {
            state
                .mode_controller
                .restore_follow_standby_mode(state, Some(&tok), None, "follow_start_rejected")
                .await;
        }
    }

    json_response(StatusCode::OK, with_ok(receipt))
}

async fn handle_stop_servo(state: &Arc<GatewayState>, req: VisualServoRequest) -> Response {
    let reason = req.reason.as_deref().unwrap_or("operator_cancel");
    if let Some(ref fid) = req.follow_task_id {
        let sess = req
            .product_session_id
            .as_deref()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or(&state.session_id);
        let res = state
            .follow
            .cancel_follow_task(fid, sess, reason, &req.request_id)
            .await;
        if res["accepted"].as_bool() == Some(true) || !state.follow.is_active_follow() {
            state
                .mode_controller
                .restore_follow_standby_mode(state, None, Some(fid), reason)
                .await;
        }
        return json_response(StatusCode::OK, with_ok(res));
    }

    if state.follow.is_active_follow() {
        if req.force_active {
            return stop_active_inner(state, reason, &req.request_id).await;
        }
        return json_response(
            StatusCode::CONFLICT,
            with_ok(json!({
                "accepted": false,
                "error": "follow_task_ref_required",
                "reason": "follow_task_ref_required",
                "message": "Stopping Follow requires follow_task_id and product_session_id.",
            })),
        );
    }

    let res = state.follow.stop_servo("", &state.session_id).await;
    json_response(StatusCode::OK, with_ok(res))
}

pub async fn post_follow_stop_active(
    State(state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<FollowStopActiveRequest>,
) -> Response {
    let reason = req.reason.as_deref().unwrap_or("operator_cancel");
    let request_id = req.request_id.as_deref().unwrap_or("");
    stop_active_inner(&state, reason, request_id).await
}

async fn stop_active_inner(
    state: &Arc<GatewayState>,
    reason: &str,
    request_id: &str,
) -> Response {
    if let Some((active_id, active_sess)) = state.follow.active_follow_ref() {
        let mut res = state
            .follow
            .cancel_follow_task(&active_id, &active_sess, reason, request_id)
            .await;
        if !state.follow.is_active_follow() {
            state
                .mode_controller
                .restore_follow_standby_mode(state, None, Some(&active_id), reason)
                .await;
        }
        if let Some(obj) = res.as_object_mut() {
            obj.insert("follow_task_id".to_owned(), json!(active_id));
            obj.insert("product_session_id".to_owned(), json!(active_sess));
        }
        return json_response(StatusCode::OK, with_ok(res));
    }

    let _ = state.follow.stop_servo("", &state.session_id).await;
    json_response(
        StatusCode::OK,
        with_ok(json!({
            "accepted": true,
            "status": "idle",
            "stage": "noop",
            "already_stopped": true,
            "mode": "stop",
            "servo_target": "stop",
        })),
    )
}

pub async fn get_follow_task(
    State(state): State<Arc<GatewayState>>,
    AxumPath(follow_task_id): AxumPath<String>,
    req: Request,
) -> Response {
    let query = parse_query_map(req.uri());
    let sess = query
        .get("product_session_id")
        .map(String::as_str)
        .filter(|s| !s.trim().is_empty())
        .unwrap_or(&state.session_id);
    let payload = state.follow.get_follow_task(&follow_task_id, sess);
    json_response(StatusCode::OK, payload)
}

pub async fn get_follow_selection(
    State(state): State<Arc<GatewayState>>,
    AxumPath(follow_task_id): AxumPath<String>,
    req: Request,
) -> Response {
    let query = parse_query_map(req.uri());
    let sess = query
        .get("product_session_id")
        .map(String::as_str)
        .filter(|s| !s.trim().is_empty())
        .unwrap_or(&state.session_id);
    let refresh = query
        .get("refresh")
        .is_some_and(|v| matches!(v.trim().to_ascii_lowercase().as_str(), "1" | "true" | "yes"));
    let payload = state
        .follow
        .get_follow_selection(&follow_task_id, sess, refresh)
        .await;
    json_response(StatusCode::OK, payload)
}

pub async fn post_follow_confirm(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    AxumPath(follow_task_id): AxumPath<String>,
    JsonBody(body): JsonBody<FollowTargetConfirmRequest>,
) -> Response {
    let caller = caller_client_id(body.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    if let Some(ref body_id) = body.follow_task_id {
        if body_id != &follow_task_id {
            return json_response(
                StatusCode::UNPROCESSABLE_ENTITY,
                with_ok(json!({
                    "accepted": false,
                    "reason": "follow_task_mismatch",
                })),
            );
        }
    }
    if state.is_estop_latched() {
        return json_response(
            StatusCode::CONFLICT,
            with_ok(json!({
                "accepted": false,
                "reason": "estop_latched",
            })),
        );
    }

    let sess = body
        .product_session_id
        .as_deref()
        .filter(|s| !s.trim().is_empty())
        .unwrap_or(&state.session_id);
    let req_id = body.request_id.as_deref().unwrap_or("");

    if let Some(early) = state.follow.precheck_confirm_follow(
        &follow_task_id,
        sess,
        &body.target_id,
        body.observation_sequence,
        req_id,
    ) {
        return json_response(StatusCode::OK, with_ok(early));
    }

    let lease_token = match state
        .mode_controller
        .acquire_follow_autonomy_mode(&state, Some(&follow_task_id))
        .await
    {
        Ok(tok) => tok,
        Err(code) => {
            return json_response(
                StatusCode::CONFLICT,
                with_ok(json!({
                    "accepted": false,
                    "reason": code,
                    "follow_task_id": follow_task_id,
                    "product_session_id": sess,
                })),
            );
        }
    };

    let receipt = state
        .follow
        .confirm_follow_target(
            &follow_task_id,
            sess,
            &body.target_id,
            body.observation_sequence,
            req_id,
        )
        .await;

    if let Some(tok) = lease_token {
        if receipt["accepted"].as_bool() != Some(true) {
            state
                .mode_controller
                .restore_follow_standby_mode(
                    &state,
                    Some(&tok),
                    Some(&follow_task_id),
                    "follow_confirm_rejected",
                )
                .await;
        }
    }

    json_response(StatusCode::OK, with_ok(receipt))
}

pub async fn post_follow_cancel(
    State(state): State<Arc<GatewayState>>,
    AxumPath(follow_task_id): AxumPath<String>,
    OptionalJsonBody(body): OptionalJsonBody<FollowTaskCancelRequest>,
) -> Response {
    let sess = body
        .product_session_id
        .as_deref()
        .filter(|s| !s.trim().is_empty())
        .unwrap_or(&state.session_id);
    let reason = body.reason.as_deref().unwrap_or("operator_cancel");
    let req_id = body.request_id.as_deref().unwrap_or("");
    let res = state
        .follow
        .cancel_follow_task(&follow_task_id, sess, reason, req_id)
        .await;
    if res["accepted"].as_bool() == Some(true) && !state.follow.is_active_follow() {
        state
            .mode_controller
            .restore_follow_standby_mode(&state, None, Some(&follow_task_id), reason)
            .await;
    }
    json_response(StatusCode::OK, with_ok(res))
}

#[cfg(test)]
mod tests {
    use std::time::{Duration, Instant};

    use super::*;
    use crate::state::{ControlLease, GatewayConfig};
    use crate::zenoh_bridge::OfflineMockBackend;

    // Non-holder operators must be able to stop visual servoing even while another
    // client holds the control lease, while start/find remains lease-gated.
    #[tokio::test]
    async fn visual_servo_stop_bypasses_lease() {
        let state = GatewayState::new(GatewayConfig::default(), OfflineMockBackend::new());
        *state.control_lease.write() = Some(ControlLease {
            lease_id: "lease-1".to_owned(),
            holder: "holder-a".to_owned(),
            expires_at: Instant::now() + Duration::from_secs(30),
            ttl_ms: 30_000,
        });

        let find_resp = post_visual_servo(
            State(Arc::clone(&state)),
            HeaderMap::new(),
            JsonBody(VisualServoRequest {
                mode: Some("find".to_owned()),
                target: "person".to_owned(),
                client_id: "operator-b".to_owned(),
                ..VisualServoRequest::default()
            }),
        )
        .await;
        assert_eq!(find_resp.status(), StatusCode::FORBIDDEN);

        let stop_resp = post_visual_servo(
            State(Arc::clone(&state)),
            HeaderMap::new(),
            JsonBody(VisualServoRequest {
                mode: Some("stop".to_owned()),
                client_id: "operator-b".to_owned(),
                ..VisualServoRequest::default()
            }),
        )
        .await;
        assert_eq!(stop_resp.status(), StatusCode::OK);
    }
}
