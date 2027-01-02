//! Async OpenAI-compatible client targeting `doso-voice-gateway` (`/v1/chat/completions` & `/healthz`).

use std::sync::Arc;
use std::time::{Duration, Instant};

use base64::engine::general_purpose::STANDARD as B64_STD;
use base64::Engine;
use bytes::Bytes;
use http::header::{self, HeaderMap, HeaderName, HeaderValue};
use http::Method;
use http_body_util::BodyExt;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use thiserror::Error;

use crate::auth::{DosoAuthConfig, GatewayTokenCache};
use crate::http_client::{normalize_gateway_urls, send_buffered, send_streaming, HttpEndpoint};

pub const DEFAULT_NAV_PURPOSE: &str = "nav_plan";
pub const DEFAULT_VISION_PURPOSE: &str = "vision";

#[derive(Debug, Error)]
pub enum CloudAiError {
    #[error("cloud gateway not configured: {0}")]
    Unconfigured(String),
    #[error("cloud gateway auth failed: {0}")]
    Auth(String),
    #[error("cloud gateway transport failed: {0}")]
    Transport(String),
    #[error("cloud gateway HTTP {status}: {body}")]
    HttpStatus { status: u16, body: String },
    #[error("cloud gateway invalid response: {0}")]
    InvalidResponse(String),
}

#[derive(Debug, Clone)]
pub struct DosoGatewayConfig {
    pub gateway_url: String,
    pub default_model: String,
    pub default_purpose: String,
    pub timeout: Duration,
    pub auth: DosoAuthConfig,
}

impl DosoGatewayConfig {
    /// Load configuration from standard DOSO environment variables.
    /// Returns `None` when `DOSO_VOICE_GATEWAY_URL` is unset or empty.
    pub fn from_env() -> Option<Self> {
        let gateway_url = std::env::var("DOSO_VOICE_GATEWAY_URL")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty())?;
        let default_model = std::env::var("DOSO_NAV_LLM_MODEL")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| DEFAULT_NAV_PURPOSE.to_owned());
        let default_purpose = std::env::var("DOSO_NAV_LLM_PURPOSE")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| DEFAULT_NAV_PURPOSE.to_owned());
        let timeout_sec = std::env::var("DOSO_NAV_LLM_TIMEOUT_SEC")
            .ok()
            .and_then(|s| s.trim().parse::<u64>().ok())
            .filter(|&v| v > 0)
            .unwrap_or(90);
        let mut auth = DosoAuthConfig::from_env();
        if auth.static_token.is_none() && gateway_url.contains("googleapis.com") {
            auth.static_token = std::env::var("GEMINI_API_KEY")
                .ok()
                .map(|s| s.trim().to_owned())
                .filter(|s| !s.is_empty());
        }
        Some(Self {
            gateway_url,
            default_model,
            default_purpose,
            timeout: Duration::from_secs(timeout_sec),
            auth,
        })
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
pub struct TokenUsage {
    pub prompt_tokens: u64,
    pub completion_tokens: u64,
    pub total_tokens: u64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
pub struct ChatMeta {
    pub provider: Option<String>,
    pub model: Option<String>,
    pub route_purpose: Option<String>,
    pub failover: bool,
    pub latency_ms: u64,
    pub usage: TokenUsage,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct ToolCall {
    pub id: String,
    pub name: String,
    pub arguments: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ChatRequest {
    #[serde(default)]
    pub model: Option<String>,
    pub messages: Vec<Value>,
    #[serde(default)]
    pub tools: Vec<Value>,
    #[serde(default)]
    pub temperature: Option<f64>,
    #[serde(default)]
    pub max_tokens: Option<u32>,
    #[serde(default)]
    pub turn_id: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ChatResponse {
    pub content: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reasoning_content: Option<String>,
    pub tool_calls: Vec<ToolCall>,
    pub finish_reason: Option<String>,
    pub meta: ChatMeta,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StreamEvent {
    TextDelta(String),
    Usage(TokenUsage),
    Done,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HealthzReport {
    pub ok: bool,
    pub latency_ms: u64,
    pub status: u16,
    pub payload: Value,
}

/// Detect image MIME type from magic header (supports PNG and JPEG).
pub fn detect_image_mime(bytes: &[u8]) -> &'static str {
    if bytes.starts_with(b"\x89PNG\r\n\x1a\n") {
        "image/png"
    } else {
        "image/jpeg"
    }
}

/// Build an OpenAI multimodal user message combining text + one JPEG/PNG image.
pub fn multimodal_user_message(prompt: &str, image_bytes: &[u8]) -> Value {
    multimodal_user_message_multi(prompt, &[image_bytes])
}

/// Build an OpenAI multimodal user message combining text + multiple JPEG/PNG images
/// (e.g. reference spatial-memory thumbnail + live camera frame).
pub fn multimodal_user_message_multi(prompt: &str, images: &[&[u8]]) -> Value {
    let mut parts = Vec::with_capacity(1 + images.len());
    parts.push(json!({ "type": "text", "text": prompt }));
    for img_bytes in images {
        if img_bytes.is_empty() {
            continue;
        }
        let mime = detect_image_mime(img_bytes);
        let data_url = format!("data:{mime};base64,{}", B64_STD.encode(img_bytes));
        parts.push(json!({ "type": "image_url", "image_url": { "url": data_url } }));
    }
    json!({
        "role": "user",
        "content": parts
    })
}

pub struct DosoGatewayClient {
    config: DosoGatewayConfig,
    chat_endpoint: HttpEndpoint,
    healthz_endpoint: HttpEndpoint,
    root_url: String,
    token_cache: Arc<GatewayTokenCache>,
}

impl DosoGatewayClient {
    pub fn new(config: DosoGatewayConfig) -> Result<Self, CloudAiError> {
        let urls =
            normalize_gateway_urls(&config.gateway_url).map_err(CloudAiError::Unconfigured)?;
        let chat_endpoint =
            HttpEndpoint::parse(&urls.chat_completions).map_err(CloudAiError::Unconfigured)?;
        let healthz_endpoint =
            HttpEndpoint::parse(&urls.healthz).map_err(CloudAiError::Unconfigured)?;
        let token_cache = Arc::new(GatewayTokenCache::new(config.auth.clone()));
        Ok(Self {
            config,
            chat_endpoint,
            healthz_endpoint,
            root_url: urls.root,
            token_cache,
        })
    }

    pub fn from_env() -> Result<Option<Self>, CloudAiError> {
        match DosoGatewayConfig::from_env() {
            Some(cfg) => Ok(Some(Self::new(cfg)?)),
            None => Ok(None),
        }
    }

    pub fn root_url(&self) -> &str {
        &self.root_url
    }

    pub fn device_id(&self) -> &str {
        self.token_cache.device_id()
    }

    pub fn default_purpose(&self) -> &str {
        &self.config.default_purpose
    }

    pub fn default_model(&self) -> &str {
        &self.config.default_model
    }

    pub fn has_credentials(&self) -> bool {
        self.token_cache.has_credentials()
    }

    async fn build_headers(
        &self,
        purpose: &str,
        turn_id: Option<&str>,
        accept: &'static str,
    ) -> Result<Vec<(HeaderName, HeaderValue)>, CloudAiError> {
        let token = self
            .token_cache
            .get_token(self.config.timeout.min(Duration::from_secs(10)))
            .await
            .map_err(CloudAiError::Auth)?;
        let mut headers = vec![
            (
                header::AUTHORIZATION,
                HeaderValue::from_str(&format!("Bearer {token}"))
                    .map_err(|_| CloudAiError::Auth("invalid token header".to_owned()))?,
            ),
            (
                header::CONTENT_TYPE,
                HeaderValue::from_static("application/json"),
            ),
            (header::ACCEPT, HeaderValue::from_static(accept)),
        ];
        // Attach DOSO routing headers unless calling a third-party OpenAI-compatible host directly.
        if !self.is_direct_external_provider() {
            headers.push((
                HeaderName::from_static("x-device-id"),
                HeaderValue::from_str(self.token_cache.device_id())
                    .map_err(|_| CloudAiError::Auth("invalid device_id header".to_owned()))?,
            ));
            headers.push((
                HeaderName::from_static("x-voice-purpose"),
                HeaderValue::from_str(purpose)
                    .map_err(|_| CloudAiError::Auth("invalid purpose header".to_owned()))?,
            ));
            if let Some(tid) = turn_id.map(str::trim).filter(|s| !s.is_empty()) {
                if let Ok(v) = HeaderValue::from_str(tid) {
                    headers.push((HeaderName::from_static("x-turn-id"), v));
                }
            }
        }
        Ok(headers)
    }

    fn is_direct_external_provider(&self) -> bool {
        let host = self.chat_endpoint.host.as_str();
        host.ends_with("googleapis.com")
            || host.ends_with("openai.com")
            || host.ends_with("dashscope.aliyuncs.com")
            || host.ends_with("moonshot.cn")
    }

    /// Raw OpenAI-compatible JSON request (convenient for VLM passthrough).
    pub async fn chat_raw(
        &self,
        purpose: &str,
        mut payload: Value,
        timeout: Option<Duration>,
    ) -> Result<(Value, ChatMeta), CloudAiError> {
        if payload
            .get("model")
            .and_then(Value::as_str)
            .map(str::trim)
            .unwrap_or("")
            .is_empty()
        {
            if let Some(obj) = payload.as_object_mut() {
                obj.insert("model".to_owned(), Value::String(purpose.to_owned()));
            }
        }
        let body = Bytes::from(
            serde_json::to_vec(&payload)
                .map_err(|e| CloudAiError::InvalidResponse(e.to_string()))?,
        );
        let headers = self
            .build_headers(purpose, None, "application/json")
            .await?;
        let started = Instant::now();
        let resp = send_buffered(
            &self.chat_endpoint,
            Method::POST,
            "",
            &headers,
            body,
            timeout.unwrap_or(self.config.timeout),
        )
        .await
        .map_err(CloudAiError::Transport)?;
        let latency_ms = started.elapsed().as_millis() as u64;
        if !resp.status.is_success() {
            let preview = String::from_utf8_lossy(&resp.body);
            return Err(CloudAiError::HttpStatus {
                status: resp.status.as_u16(),
                body: preview.chars().take(400).collect(),
            });
        }
        let val: Value = serde_json::from_slice(&resp.body)
            .map_err(|e| CloudAiError::InvalidResponse(format!("JSON parse failed: {e}")))?;
        let mut meta = parse_obs_headers(&resp.headers, latency_ms);
        meta.usage = parse_usage(&val);
        Ok((val, meta))
    }

    /// Non-streaming chat completion supporting native tool calling and multimodal messages.
    pub async fn chat(
        &self,
        purpose: &str,
        req: &ChatRequest,
    ) -> Result<ChatResponse, CloudAiError> {
        let payload = self.build_request_payload(purpose, req, false);
        let headers = self
            .build_headers(purpose, req.turn_id.as_deref(), "application/json")
            .await?;
        let body = Bytes::from(
            serde_json::to_vec(&payload)
                .map_err(|e| CloudAiError::InvalidResponse(e.to_string()))?,
        );
        let started = Instant::now();
        let resp = send_buffered(
            &self.chat_endpoint,
            Method::POST,
            "",
            &headers,
            body,
            self.config.timeout,
        )
        .await
        .map_err(CloudAiError::Transport)?;
        let latency_ms = started.elapsed().as_millis() as u64;
        if !resp.status.is_success() {
            let preview = String::from_utf8_lossy(&resp.body);
            return Err(CloudAiError::HttpStatus {
                status: resp.status.as_u16(),
                body: preview.chars().take(400).collect(),
            });
        }
        let val: Value = serde_json::from_slice(&resp.body)
            .map_err(|e| CloudAiError::InvalidResponse(format!("JSON parse failed: {e}")))?;
        let mut meta = parse_obs_headers(&resp.headers, latency_ms);
        meta.usage = parse_usage(&val);
        parse_chat_completion(&val, meta)
    }

    /// Zero-buffering SSE streaming chat completion supporting text deltas, tool calls & usage.
    pub async fn chat_stream<F>(
        &self,
        purpose: &str,
        req: &ChatRequest,
        mut on_event: F,
    ) -> Result<ChatResponse, CloudAiError>
    where
        F: FnMut(StreamEvent),
    {
        let payload = self.build_request_payload(purpose, req, true);
        let headers = self
            .build_headers(purpose, req.turn_id.as_deref(), "text/event-stream")
            .await?;
        let body = Bytes::from(
            serde_json::to_vec(&payload)
                .map_err(|e| CloudAiError::InvalidResponse(e.to_string()))?,
        );
        let started = Instant::now();
        let mut resp = send_streaming(
            &self.chat_endpoint,
            Method::POST,
            "",
            &headers,
            body,
            self.config.timeout,
        )
        .await
        .map_err(CloudAiError::Transport)?;

        if !resp.status.is_success() {
            let err_bytes = resp
                .body
                .collect()
                .await
                .map(|c| c.to_bytes())
                .unwrap_or_default();
            return Err(CloudAiError::HttpStatus {
                status: resp.status.as_u16(),
                body: String::from_utf8_lossy(&err_bytes)
                    .chars()
                    .take(400)
                    .collect(),
            });
        }

        let mut meta = parse_obs_headers(&resp.headers, 0);
        let mut content = String::new();
        let mut finish_reason: Option<String> = None;
        let mut tool_acc: Vec<ToolCall> = Vec::new();
        let mut line_buf = String::new();
        let deadline = tokio::time::Instant::now() + self.config.timeout;

        loop {
            let rem = deadline.saturating_duration_since(tokio::time::Instant::now());
            let frame_opt = tokio::time::timeout(rem, resp.body.frame())
                .await
                .map_err(|_| CloudAiError::Transport("sse_stream_timeout".to_owned()))?;
            let Some(frame_res) = frame_opt else {
                break;
            };
            let frame = frame_res.map_err(|e| CloudAiError::Transport(e.to_string()))?;
            let Ok(chunk) = frame.into_data() else {
                continue;
            };
            line_buf.push_str(&String::from_utf8_lossy(&chunk));
            while let Some(pos) = line_buf.find('\n') {
                let line = line_buf[..pos].trim().to_owned();
                line_buf.drain(..=pos);
                let Some(data) = line.strip_prefix("data:") else {
                    continue;
                };
                let trimmed = data.trim();
                if trimmed.is_empty() {
                    continue;
                }
                if trimmed == "[DONE]" {
                    on_event(StreamEvent::Done);
                    continue;
                }
                let Ok(val) = serde_json::from_str::<Value>(trimmed) else {
                    continue;
                };
                let usage = parse_usage(&val);
                if usage.total_tokens > 0 || usage.prompt_tokens > 0 {
                    meta.usage = usage.clone();
                    on_event(StreamEvent::Usage(usage));
                }
                if let Some(choice) = val
                    .get("choices")
                    .and_then(Value::as_array)
                    .and_then(|a| a.first())
                {
                    if let Some(fr) = choice.get("finish_reason").and_then(Value::as_str) {
                        finish_reason = Some(fr.to_owned());
                    }
                    if let Some(delta) = choice.get("delta") {
                        if let Some(text) = delta.get("content").and_then(Value::as_str) {
                            if !text.is_empty() {
                                content.push_str(text);
                                on_event(StreamEvent::TextDelta(text.to_owned()));
                            }
                        }
                        if let Some(tcs) = delta.get("tool_calls").and_then(Value::as_array) {
                            for tc in tcs {
                                let idx =
                                    tc.get("index").and_then(Value::as_u64).unwrap_or(0) as usize;
                                while tool_acc.len() <= idx {
                                    tool_acc.push(ToolCall {
                                        id: String::new(),
                                        name: String::new(),
                                        arguments: String::new(),
                                    });
                                }
                                let entry = &mut tool_acc[idx];
                                if let Some(id) = tc.get("id").and_then(Value::as_str) {
                                    entry.id.push_str(id);
                                }
                                if let Some(f) = tc.get("function") {
                                    if let Some(n) = f.get("name").and_then(Value::as_str) {
                                        entry.name.push_str(n);
                                    }
                                    if let Some(a) = f.get("arguments").and_then(Value::as_str) {
                                        entry.arguments.push_str(a);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        meta.latency_ms = started.elapsed().as_millis() as u64;
        tool_acc.retain(|t| !t.name.is_empty());
        Ok(ChatResponse {
            content,
            reasoning_content: None,
            tool_calls: tool_acc,
            finish_reason,
            meta,
        })
    }

    /// Probe `<gateway_root>/healthz` without credentials.
    pub async fn healthz(&self, timeout: Duration) -> Result<HealthzReport, CloudAiError> {
        let started = Instant::now();
        let resp = send_buffered(
            &self.healthz_endpoint,
            Method::GET,
            "",
            &[],
            Bytes::new(),
            timeout,
        )
        .await
        .map_err(CloudAiError::Transport)?;
        let latency_ms = started.elapsed().as_millis() as u64;
        let payload = serde_json::from_slice::<Value>(&resp.body).unwrap_or_else(|_| {
            json!({ "raw": String::from_utf8_lossy(&resp.body).chars().take(200).collect::<String>() })
        });
        let ok =
            resp.status.is_success() && payload.get("ok").and_then(Value::as_bool).unwrap_or(true);
        Ok(HealthzReport {
            ok,
            latency_ms,
            status: resp.status.as_u16(),
            payload,
        })
    }

    fn build_request_payload(&self, purpose: &str, req: &ChatRequest, stream: bool) -> Value {
        let model = req
            .model
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| {
                let def = self.config.default_model.trim();
                // Keep DOSO purpose routing (`vision` vs `nav_plan`) when default_model is a route name;
                // preserve explicit model IDs (e.g. `gemini-2.5-flash`) across all turns.
                if !def.is_empty() && (def != DEFAULT_NAV_PURPOSE || purpose == DEFAULT_NAV_PURPOSE) {
                    def
                } else {
                    purpose
                }
            });
        let mut obj = json!({
            "model": model,
            "messages": req.messages,
            "stream": stream,
        });
        if let Some(map) = obj.as_object_mut() {
            if !req.tools.is_empty() {
                map.insert("tools".to_owned(), Value::Array(req.tools.clone()));
                map.insert("tool_choice".to_owned(), Value::String("auto".to_owned()));
            }
            if let Some(t) = req.temperature {
                map.insert("temperature".to_owned(), json!(t));
            }
            if let Some(m) = req.max_tokens {
                map.insert("max_tokens".to_owned(), json!(m));
            }
            if stream {
                map.insert("stream_options".to_owned(), json!({"include_usage": true}));
            }
        }
        obj
    }
}

fn parse_obs_headers(headers: &HeaderMap, latency_ms: u64) -> ChatMeta {
    let get = |name: &str| {
        headers
            .get(name)
            .and_then(|v| v.to_str().ok())
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_owned)
    };
    let failover = get("x-doso-failover")
        .map(|v| matches!(v.as_str(), "true" | "1"))
        .unwrap_or(false);
    ChatMeta {
        provider: get("x-doso-provider"),
        model: get("x-doso-model"),
        route_purpose: get("x-doso-route-purpose"),
        failover,
        latency_ms,
        usage: TokenUsage::default(),
    }
}

fn parse_usage(val: &Value) -> TokenUsage {
    let Some(u) = val.get("usage").and_then(Value::as_object) else {
        return TokenUsage::default();
    };
    let pt = u
        .get("prompt_tokens")
        .or_else(|| u.get("input_tokens"))
        .and_then(Value::as_u64)
        .unwrap_or(0);
    let ct = u
        .get("completion_tokens")
        .or_else(|| u.get("output_tokens"))
        .and_then(Value::as_u64)
        .unwrap_or(0);
    let tt = u
        .get("total_tokens")
        .and_then(Value::as_u64)
        .unwrap_or(pt.saturating_add(ct));
    TokenUsage {
        prompt_tokens: pt,
        completion_tokens: ct,
        total_tokens: tt,
    }
}

fn parse_chat_completion(val: &Value, meta: ChatMeta) -> Result<ChatResponse, CloudAiError> {
    let choice = val
        .get("choices")
        .and_then(Value::as_array)
        .and_then(|a| a.first())
        .ok_or_else(|| CloudAiError::InvalidResponse("missing choices[0]".to_owned()))?;
    let finish_reason = choice
        .get("finish_reason")
        .and_then(Value::as_str)
        .map(str::to_owned);
    let msg = choice
        .get("message")
        .ok_or_else(|| CloudAiError::InvalidResponse("missing choices[0].message".to_owned()))?;
    let content = match msg.get("content") {
        Some(Value::String(s)) => s.clone(),
        Some(Value::Array(parts)) => parts
            .iter()
            .filter_map(|p| p.get("text").and_then(Value::as_str))
            .collect::<Vec<_>>()
            .join(""),
        _ => String::new(),
    };
    let mut tool_calls = Vec::new();
    if let Some(tcs) = msg.get("tool_calls").and_then(Value::as_array) {
        for tc in tcs {
            let id = tc
                .get("id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_owned();
            if let Some(f) = tc.get("function") {
                let name = f.get("name").and_then(Value::as_str).unwrap_or("").to_owned();
                let arguments = match f.get("arguments") {
                    Some(Value::String(s)) => s.clone(),
                    Some(other) => other.to_string(),
                    None => "{}".to_owned(),
                };
                if !name.is_empty() {
                    tool_calls.push(ToolCall {
                        id,
                        name,
                        arguments,
                    });
                }
            }
        }
    }
    let reasoning_content = msg
        .get("reasoning_content")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .map(str::to_owned);
    Ok(ChatResponse {
        content,
        reasoning_content,
        tool_calls,
        finish_reason,
        meta,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use axum::http::StatusCode;
    use axum::response::IntoResponse;
    use axum::routing::{get, post};
    use axum::{Json, Router};
    use tokio::net::TcpListener;

    #[tokio::test]
    async fn client_sends_purpose_headers_parses_sse_and_healthz() {
        let app = Router::new()
            .route(
                "/voice/healthz",
                get(|| async { Json(json!({"ok": true, "upstreams": {"chat": true}})) }),
            )
            .route(
                "/voice/v1/chat/completions",
                post(|headers: HeaderMap, Json(body): Json<Value>| async move {
                    assert_eq!(headers["authorization"], "Bearer dev-static-token");
                    assert_eq!(headers["x-device-id"], "dog-rust-01");
                    assert_eq!(headers["x-voice-purpose"], "nav_plan");
                    if body["stream"] == true {
                        return (
                            StatusCode::OK,
                            [
                                (header::CONTENT_TYPE, "text/event-stream"),
                                (HeaderName::from_static("x-doso-provider"), "dashscope"),
                                (HeaderName::from_static("x-doso-model"), "kimi-k3.1-pro"),
                                (HeaderName::from_static("x-doso-route-purpose"), "nav_plan"),
                                (HeaderName::from_static("x-doso-failover"), "false"),
                            ],
                            concat!(
                                "data: {\"choices\":[{\"delta\":{\"content\":\"前往\"},\"finish_reason\":null}]}\n\n",
                                "data: {\"choices\":[{\"delta\":{\"content\":\"厨房\"},\"finish_reason\":\"stop\"}],\"usage\":{\"prompt_tokens\":10,\"completion_tokens\":4,\"total_tokens\":14}}\n\n",
                                "data: [DONE]\n\n"
                            ),
                        )
                            .into_response();
                    }
                    (
                        StatusCode::OK,
                        [
                            (HeaderName::from_static("x-doso-provider"), "dashscope"),
                            (HeaderName::from_static("x-doso-model"), "qwen4-max"),
                            (HeaderName::from_static("x-doso-route-purpose"), "nav_plan"),
                            (HeaderName::from_static("x-doso-failover"), "true"),
                        ],
                        Json(json!({
                            "choices": [{
                                "finish_reason": "tool_calls",
                                "message": {
                                    "role": "assistant",
                                    "content": "",
                                    "tool_calls": [{
                                        "id": "call_1",
                                        "type": "function",
                                        "function": {
                                            "name": "navigate_to_poi",
                                            "arguments": "{\"name\":\"kitchen\"}"
                                        }
                                    }]
                                }
                            }],
                            "usage": {"prompt_tokens": 20, "completion_tokens": 8, "total_tokens": 28}
                        })),
                    )
                        .into_response()
                }),
            );

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        tokio::spawn(async move { axum::serve(listener, app).await.unwrap() });

        let client = DosoGatewayClient::new(DosoGatewayConfig {
            gateway_url: format!("http://{addr}/voice"),
            default_model: "nav_plan".to_owned(),
            default_purpose: "nav_plan".to_owned(),
            timeout: Duration::from_secs(10),
            auth: DosoAuthConfig {
                device_id: "dog-rust-01".to_owned(),
                static_token: Some("dev-static-token".to_owned()),
                token_url: None,
                token_apikey: None,
                signing_key_path: None,
            },
        })
        .unwrap();

        let hz = client.healthz(Duration::from_secs(3)).await.unwrap();
        assert!(hz.ok);

        let req = ChatRequest {
            model: None,
            messages: vec![json!({"role": "user", "content": "去厨房"})],
            tools: vec![],
            temperature: Some(0.2),
            max_tokens: Some(128),
            turn_id: Some("turn-1".to_owned()),
        };

        let resp = client.chat("nav_plan", &req).await.unwrap();
        assert_eq!(resp.tool_calls.len(), 1);
        assert_eq!(resp.tool_calls[0].name, "navigate_to_poi");
        assert_eq!(resp.meta.provider.as_deref(), Some("dashscope"));
        assert_eq!(resp.meta.model.as_deref(), Some("qwen4-max"));
        assert!(resp.meta.failover);
        assert_eq!(resp.meta.usage.total_tokens, 28);

        let mut deltas = Vec::new();
        let streamed = client
            .chat_stream("nav_plan", &req, |ev| {
                if let StreamEvent::TextDelta(d) = ev {
                    deltas.push(d);
                }
            })
            .await
            .unwrap();
        assert_eq!(streamed.content, "前往厨房");
        assert_eq!(deltas, vec!["前往", "厨房"]);
        assert_eq!(streamed.meta.model.as_deref(), Some("kimi-k3.1-pro"));
        assert!(!streamed.meta.failover);
        assert_eq!(streamed.meta.usage.total_tokens, 14);
    }
}
