//! Pure-Rust native multi-turn Agent Conversations & Spatial Memory HTTP routes.
//!
//! Serves `/api/v1/agent/conversations/*`, `/api/v1/agent/memory`, `/api/v1/spatial-memory/*`,
//! `/api/v1/conversations`, and `/api/v1/observations` directly in Rust when `cloud_agent` is
//! configured and `--agent-upstream` is unset; transparently proxies to `--agent-upstream` if set.

use std::sync::Arc;
use std::time::Duration;

use axum::extract::{Path as AxumPath, Request, State};
use axum::response::Response;
use http::{header, StatusCode};
use lingtu_cloud_ai::{AgentLifecycleEvent, AgentRunState, SpatialSiteStatus, TurnSubmission};
use lingtu_zenoh_bus::generated::enums;
use serde::Deserialize;
use serde_json::json;

use crate::http_util::{error_response, json_response, parse_query_map, unix_now_s};
use crate::proxy::forward_request;
use crate::routes::maps::read_active_map_file;
use crate::state::GatewayState;

async fn maybe_proxy(state: &GatewayState, req: Request) -> Result<Request, Response> {
    if let Some(ref target) = state.agent_upstream {
        let path = req.uri().path().to_owned();
        let query = req.uri().query().map(str::to_owned);
        let full = match query {
            Some(q) if !q.is_empty() => format!("{path}?{q}"),
            _ => path,
        };
        return Err(forward_request(target, &full, req, Duration::from_secs(60), None).await);
    }
    Ok(req)
}

fn require_native_agent(state: &GatewayState) -> Result<(), Response> {
    if state.cloud_agent.is_some() {
        Ok(())
    } else {
        Err(error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "semantic_sidecar_unavailable",
            "Set DOSO_VOICE_GATEWAY_URL (--cloud-gateway-url) or LINGTU_AGENT_UPSTREAM_URL (--agent-upstream) to enable conversations",
        ))
    }
}

async fn read_json_body<T: for<'de> Deserialize<'de>>(req: Request) -> Result<T, Response> {
    let bytes = axum::body::to_bytes(req.into_body(), 1024 * 1024)
        .await
        .map_err(|_| error_response(StatusCode::BAD_REQUEST, "invalid_body", "failed to read body"))?;
    if bytes.is_empty() {
        serde_json::from_slice(b"{}")
            .map_err(|e| error_response(StatusCode::BAD_REQUEST, "invalid_json", e.to_string()))
    } else {
        serde_json::from_slice(&bytes)
            .map_err(|e| error_response(StatusCode::BAD_REQUEST, "invalid_json", e.to_string()))
    }
}

fn active_map_id(state: &GatewayState) -> String {
    read_active_map_file(&state.config.maps_dir).unwrap_or_else(|| "live".to_owned())
}

#[derive(Debug, Default, Deserialize)]
struct UpdateConversationBody {
    #[serde(default)]
    title: Option<String>,
    #[serde(default)]
    archived: Option<bool>,
}

#[derive(Debug, Default, Deserialize)]
struct ForkConversationBody {
    #[serde(default)]
    message_id: String,
}

#[derive(Debug, Default, Deserialize)]
struct PostMessageBody {
    #[serde(default)]
    message_id: String,
    #[serde(default)]
    text: String,
    #[serde(default)]
    model: Option<String>,
    #[serde(default)]
    reasoning: Option<String>,
    #[serde(default)]
    permission_mode: Option<String>,
    #[serde(default)]
    reply_to_message_id: Option<String>,
    #[serde(default)]
    reply_quote: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
struct RetireSiteBody {
    #[serde(default)]
    status: String,
    #[serde(default)]
    reason: String,
}

pub async fn post_create_conversation(
    State(state): State<Arc<GatewayState>>,
    req: Request,
) -> Response {
    let params = parse_query_map(req.uri());
    if let Err(resp) = maybe_proxy(&state, req).await {
        return resp;
    }
    if let Err(resp) = require_native_agent(&state) {
        return resp;
    }
    let bot_id = params
        .get("bot_id")
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty());
    let meta = state.conversations.create(bot_id);
    json_response(StatusCode::CREATED, json!(meta))
}

pub async fn get_list_conversations(
    State(state): State<Arc<GatewayState>>,
    req: Request,
) -> Response {
    let params = parse_query_map(req.uri());
    if let Err(resp) = maybe_proxy(&state, req).await {
        return resp;
    }
    if let Err(resp) = require_native_agent(&state) {
        return resp;
    }
    let archived = params
        .get("archived")
        .is_some_and(|v| v.eq_ignore_ascii_case("true") || v == "1");
    let bot_id = params.get("bot_id").map(String::as_str);
    let conversations = state.conversations.list(archived, bot_id);
    json_response(StatusCode::OK, json!({ "conversations": conversations }))
}

pub async fn get_search_conversations(
    State(state): State<Arc<GatewayState>>,
    req: Request,
) -> Response {
    let params = parse_query_map(req.uri());
    if let Err(resp) = maybe_proxy(&state, req).await {
        return resp;
    }
    if let Err(resp) = require_native_agent(&state) {
        return resp;
    }
    let q = params.get("q").map(String::as_str).unwrap_or("");
    let archived = params
        .get("archived")
        .is_some_and(|v| v.eq_ignore_ascii_case("true") || v == "1");
    let bot_id = params.get("bot_id").map(String::as_str);
    let results = state.conversations.search(q, archived, bot_id);
    json_response(StatusCode::OK, json!({ "results": results }))
}

pub async fn get_conversation(
    State(state): State<Arc<GatewayState>>,
    AxumPath(conversation_id): AxumPath<String>,
    req: Request,
) -> Response {
    let params = parse_query_map(req.uri());
    if let Err(resp) = maybe_proxy(&state, req).await {
        return resp;
    }
    if let Err(resp) = require_native_agent(&state) {
        return resp;
    }
    let before_seq = params.get("before_seq").and_then(|s| s.parse::<usize>().ok());
    match state.conversations.get_snapshot(&conversation_id, before_seq) {
        Some(snap) => json_response(StatusCode::OK, snap),
        None => error_response(
            StatusCode::NOT_FOUND,
            "conversation_not_found",
            format!("conversation '{conversation_id}' not found"),
        ),
    }
}

pub async fn patch_conversation(
    State(state): State<Arc<GatewayState>>,
    AxumPath(conversation_id): AxumPath<String>,
    req: Request,
) -> Response {
    let req = match maybe_proxy(&state, req).await {
        Ok(r) => r,
        Err(resp) => return resp,
    };
    if let Err(resp) = require_native_agent(&state) {
        return resp;
    }
    let body: UpdateConversationBody = match read_json_body(req).await {
        Ok(b) => b,
        Err(resp) => return resp,
    };
    match state
        .conversations
        .update(&conversation_id, body.title, body.archived)
    {
        Ok(meta) => json_response(StatusCode::OK, json!(meta)),
        Err(reason) => {
            let code = reason.clone();
            error_response(StatusCode::NOT_FOUND, &code, reason)
        }
    }
}

pub async fn post_fork_conversation(
    State(state): State<Arc<GatewayState>>,
    AxumPath(conversation_id): AxumPath<String>,
    req: Request,
) -> Response {
    let req = match maybe_proxy(&state, req).await {
        Ok(r) => r,
        Err(resp) => return resp,
    };
    if let Err(resp) = require_native_agent(&state) {
        return resp;
    }
    let body: ForkConversationBody = match read_json_body(req).await {
        Ok(b) => b,
        Err(resp) => return resp,
    };
    match state.conversations.fork(&conversation_id, &body.message_id) {
        Ok(meta) => json_response(StatusCode::CREATED, json!(meta)),
        Err(reason) => {
            let code = reason.clone();
            error_response(StatusCode::NOT_FOUND, &code, reason)
        }
    }
}

pub async fn post_conversation_message(
    State(state): State<Arc<GatewayState>>,
    AxumPath(conversation_id): AxumPath<String>,
    req: Request,
) -> Response {
    let req = match maybe_proxy(&state, req).await {
        Ok(r) => r,
        Err(resp) => return resp,
    };
    let Some(ref agent) = state.cloud_agent else {
        return error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "semantic_sidecar_unavailable",
            "Cloud AI agent is not configured",
        );
    };
    let body: PostMessageBody = match read_json_body(req).await {
        Ok(b) => b,
        Err(resp) => return resp,
    };
    let text = body.text.trim().to_owned();
    if text.is_empty() {
        return error_response(
            StatusCode::BAD_REQUEST,
            "empty_message",
            "message 'text' is required",
        );
    }

    let run_id = format!("conv-run-{}", uuid::Uuid::new_v4().simple());
    let model_override = body.model.clone();
    let (user_msg, turn, history) = match state.conversations.start_turn(
        &conversation_id,
        TurnSubmission {
            message_id: body.message_id,
            text: text.clone(),
            model: body.model,
            reasoning: body.reasoning,
            permission_mode: body.permission_mode,
            reply_to_message_id: body.reply_to_message_id,
            reply_quote: body.reply_quote,
        },
        &run_id,
    ) {
        Ok(v) => v,
        Err(reason) => {
            let status = match reason.as_str() {
                "conversation_not_found" => StatusCode::NOT_FOUND,
                "conversation_active" | "conversation_archived" => StatusCode::CONFLICT,
                _ => StatusCode::BAD_REQUEST,
            };
            return json_response(status, json!({ "ok": false, "reason": reason }));
        }
    };

    emit_conv_message_event(&state, &conversation_id, &user_msg);
    emit_conv_turn_event(&state, &conversation_id, &turn);

    let st_cb = Arc::clone(&state);
    let cid_cb = conversation_id.clone();
    let tid_cb = turn.turn_id.clone();
    let rid_cb = run_id.clone();
    let on_event: Arc<dyn Fn(AgentLifecycleEvent) + Send + Sync> = Arc::new(move |ev| match ev {
        AgentLifecycleEvent::ToolStep(step) => {
            if let Some(tmsg) = st_cb.conversations.append_tool_message(
                &cid_cb,
                &tid_cb,
                &rid_cb,
                &step.tool,
                &step.arguments,
                step.ok,
                &step.result,
            ) {
                emit_conv_message_event(&st_cb, &cid_cb, &tmsg);
            }
        }
        AgentLifecycleEvent::Finished(rec) => {
            let turn_state = match rec.state {
                AgentRunState::Completed => "completed",
                AgentRunState::Cancelled => "cancelled",
                AgentRunState::Failed => "failed",
                AgentRunState::Running => "running",
            };
            let reply = if !rec.reply.trim().is_empty() {
                Some(rec.reply)
            } else {
                rec.error.clone().map(|e| format!("执行失败：{e}"))
            };
            if let Some((amsg_opt, finished_turn)) = st_cb.conversations.finish_turn(
                &cid_cb,
                &tid_cb,
                &rid_cb,
                turn_state,
                reply,
                rec.error,
            ) {
                if let Some(amsg) = amsg_opt {
                    emit_conv_message_event(&st_cb, &cid_cb, &amsg);
                }
                emit_conv_turn_event(&st_cb, &cid_cb, &finished_turn);
            }
        }
    });

    let _receipt = agent.submit_with_context(
        text,
        Some(run_id),
        history,
        model_override,
        Some(on_event),
    );

    let mut payload = serde_json::to_value(&turn).unwrap_or_else(|_| json!({}));
    if let Some(obj) = payload.as_object_mut() {
        obj.insert("conversation_id".to_owned(), json!(conversation_id));
    }
    json_response(StatusCode::ACCEPTED, payload)
}

pub async fn post_cancel_conversation_turn(
    State(state): State<Arc<GatewayState>>,
    AxumPath((conversation_id, turn_id)): AxumPath<(String, String)>,
    req: Request,
) -> Response {
    if let Err(resp) = maybe_proxy(&state, req).await {
        return resp;
    }
    let Some(ref agent) = state.cloud_agent else {
        return error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "semantic_sidecar_unavailable",
            "Cloud AI agent is not configured",
        );
    };
    let run_id = state
        .conversations
        .find_turn_run_id(&conversation_id, &turn_id)
        .unwrap_or_default();
    if !run_id.is_empty() && agent.cancel_run(&run_id) {
        let backend = Arc::clone(&state.backend);
        let _ = tokio::task::spawn_blocking(move || {
            let _ = backend.send_nav_simple(
                enums::NavigationCommandKind::STOP,
                "",
                "conversation_turn_cancelled",
            );
        })
        .await;
    }
    match state.conversations.finish_turn(
        &conversation_id,
        &turn_id,
        &run_id,
        "cancelled",
        None,
        Some("cancelled_by_user".to_owned()),
    ) {
        Some((_, turn)) => {
            emit_conv_turn_event(&state, &conversation_id, &turn);
            let mut payload = serde_json::to_value(&turn).unwrap_or_else(|_| json!({}));
            if let Some(obj) = payload.as_object_mut() {
                obj.insert("conversation_id".to_owned(), json!(conversation_id));
            }
            json_response(StatusCode::OK, payload)
        }
        None => error_response(
            StatusCode::NOT_FOUND,
            "turn_not_found",
            format!("turn '{turn_id}' not found"),
        ),
    }
}

/// Pure-Rust spatial memory query & Web UI memory review endpoint.
pub async fn get_spatial_memory(
    State(state): State<Arc<GatewayState>>,
    req: Request,
) -> Response {
    let params = parse_query_map(req.uri());
    if let Err(resp) = maybe_proxy(&state, req).await {
        return resp;
    }
    let map_id = params
        .get("map_id")
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| active_map_id(&state));
    let query = params
        .get("q")
        .or_else(|| params.get("query"))
        .or_else(|| params.get("site"))
        .map(String::as_str)
        .unwrap_or("");
    let include_retired = params
        .get("include_retired")
        .is_some_and(|v| v.eq_ignore_ascii_case("true") || v == "1");
    let top_k = params
        .get("limit")
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(12);
    let matches = state
        .spatial_memory
        .query(&map_id, query, top_k, include_retired);
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "source": "rust_spatial_memory",
            "map_id": map_id,
            "count": matches.len(),
            "sites": matches,
        }),
    )
}

pub async fn get_spatial_memory_snapshot(
    State(state): State<Arc<GatewayState>>,
    AxumPath(site_id): AxumPath<String>,
    req: Request,
) -> Response {
    let params = parse_query_map(req.uri());
    let map_id = params
        .get("map_id")
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| active_map_id(&state));
    match state.spatial_memory.load_snapshot_jpeg(&map_id, &site_id) {
        Some(bytes) => {
            let mime = lingtu_cloud_ai::detect_image_mime(&bytes);
            Response::builder()
                .status(StatusCode::OK)
                .header(header::CONTENT_TYPE, mime)
                .header(header::CACHE_CONTROL, "no-store")
                .body(axum::body::Body::from(bytes))
                .unwrap()
        }
        None => error_response(
            StatusCode::NOT_FOUND,
            "snapshot_not_found",
            format!("no snapshot for spatial site '{site_id}'"),
        ),
    }
}

pub async fn post_retire_spatial_site(
    State(state): State<Arc<GatewayState>>,
    AxumPath(site_id): AxumPath<String>,
    req: Request,
) -> Response {
    let body: RetireSiteBody = match read_json_body(req).await {
        Ok(b) => b,
        Err(resp) => return resp,
    };
    let status = match body.status.trim().to_ascii_lowercase().as_str() {
        "" | "retired_empty" | "empty" | "relocated" => SpatialSiteStatus::RetiredEmpty,
        "blocked" => SpatialSiteStatus::Blocked,
        "active" => SpatialSiteStatus::Active,
        other => {
            return error_response(
                StatusCode::BAD_REQUEST,
                "invalid_status",
                format!("unsupported status '{other}'"),
            );
        }
    };
    let map_id = active_map_id(&state);
    match state
        .spatial_memory
        .update_site_status(&map_id, &site_id, status, &body.reason)
    {
        Ok(site) => json_response(StatusCode::OK, json!({ "ok": true, "site": site })),
        Err(err) => error_response(StatusCode::NOT_FOUND, "site_not_found", err),
    }
}

pub async fn get_observations(
    State(state): State<Arc<GatewayState>>,
    req: Request,
) -> Response {
    let params = parse_query_map(req.uri());
    if let Err(resp) = maybe_proxy(&state, req).await {
        return resp;
    }
    if let Err(resp) = require_native_agent(&state) {
        return resp;
    }
    let map_id = active_map_id(&state);
    let limit = params
        .get("limit")
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(20);
    let sites = state.spatial_memory.recent_summary(&map_id, limit);
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "source": "rust_spatial_memory",
            "map_id": map_id,
            "observations": sites,
        }),
    )
}

fn emit_conv_message_event(
    state: &GatewayState,
    cid: &str,
    msg: &lingtu_cloud_ai::ConversationMessage,
) {
    let mut val = serde_json::to_value(msg).unwrap_or_else(|_| json!({}));
    if let Some(obj) = val.as_object_mut() {
        obj.insert("type".to_owned(), json!("agent_message"));
        obj.insert("conversation_id".to_owned(), json!(cid));
    }
    state.emit_event("agent_message", val);
}

fn emit_conv_turn_event(
    state: &GatewayState,
    cid: &str,
    turn: &lingtu_cloud_ai::ConversationTurn,
) {
    state.emit_event(
        "agent_turn",
        json!({
            "type": "agent_turn",
            "conversation_id": cid,
            "turn": turn,
            "ts": unix_now_s(),
        }),
    );
}
