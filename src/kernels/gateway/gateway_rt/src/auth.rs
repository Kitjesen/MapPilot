//! API-key authentication and CORS middleware matching `src/gateway/auth.py`.

use std::sync::Arc;

use axum::body::Body;
use axum::extract::{Request, State};
use axum::middleware::Next;
use axum::response::Response;
use http::{header, HeaderMap, HeaderValue, Method, StatusCode};

use crate::http_util::{error_response, parse_cookies, parse_query_map};

#[derive(Debug, Clone, Default)]
pub struct AuthConfig {
    pub api_key: Option<String>,
}

impl AuthConfig {
    pub fn from_env() -> Self {
        let key = std::env::var("LINGTU_API_KEY")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty());
        Self { api_key: key }
    }

    pub fn enabled(&self) -> bool {
        self.api_key.as_deref().is_some_and(|k| !k.is_empty())
    }
}

/// Constant-time comparison avoiding short-circuit timing leaks on secret keys.
pub fn constant_time_eq(a: &[u8], b: &[u8]) -> bool {
    let mut diff = a.len() ^ b.len();
    let shared = a.len().min(b.len());
    for i in 0..shared {
        diff |= usize::from(a[i] ^ b[i]);
    }
    // Fold any trailing bytes from the longer slice into an unused accumulator
    // so work stays proportional to max length.
    let mut tail = 0u8;
    for &byte in &a[shared..] {
        tail ^= byte;
    }
    for &byte in &b[shared..] {
        tail ^= byte;
    }
    std::hint::black_box(tail);
    diff == 0
}

fn is_auth_exempt(path: &str, method: &Method) -> bool {
    if *method == Method::OPTIONS {
        return true;
    }
    if matches!(path, "/api/v1/health" | "/health" | "/ready") {
        return true;
    }
    // Static UI assets and SPA routes outside `/api/` and `/ws/` are exempt.
    !(path.starts_with("/api/") || path == "/api" || path.starts_with("/ws/") || path == "/ws")
}

fn extract_api_key(req: &Request) -> Option<String> {
    if let Some(val) = req
        .headers()
        .get("x-api-key")
        .and_then(|v| v.to_str().ok())
        .map(str::trim)
        .filter(|s| !s.is_empty())
    {
        return Some(val.to_owned());
    }
    if let Some(auth) = req
        .headers()
        .get(header::AUTHORIZATION)
        .and_then(|v| v.to_str().ok())
        .map(str::trim)
    {
        if let Some(rest) = auth.strip_prefix("Bearer ").or_else(|| auth.strip_prefix("bearer ")) {
            let token = rest.trim();
            if !token.is_empty() {
                return Some(token.to_owned());
            }
        }
    }
    let query = parse_query_map(req.uri());
    if let Some(val) = query.get("api_key").map(|s| s.trim()).filter(|s| !s.is_empty()) {
        return Some(val.to_owned());
    }
    let cookies = parse_cookies(req.headers());
    if let Some(val) = cookies
        .get("lingtu_api_key")
        .map(|s| s.trim())
        .filter(|s| !s.is_empty())
    {
        return Some(val.to_owned());
    }
    None
}

pub async fn auth_middleware(
    State(auth): State<Arc<AuthConfig>>,
    req: Request,
    next: Next,
) -> Response {
    let Some(expected) = auth.api_key.as_deref().filter(|k| !k.is_empty()) else {
        return next.run(req).await;
    };

    if is_auth_exempt(req.uri().path(), req.method()) {
        return next.run(req).await;
    }

    match extract_api_key(&req) {
        None => error_response(StatusCode::UNAUTHORIZED, "unauthorized", "API key required"),
        Some(provided) if constant_time_eq(provided.as_bytes(), expected.as_bytes()) => {
            next.run(req).await
        }
        Some(_) => error_response(StatusCode::FORBIDDEN, "forbidden", "Invalid API key"),
    }
}

fn apply_cors_headers(origin: Option<&HeaderValue>, headers: &mut HeaderMap) {
    let allow_origin = origin
        .cloned()
        .unwrap_or_else(|| HeaderValue::from_static("*"));
    headers.insert(header::ACCESS_CONTROL_ALLOW_ORIGIN, allow_origin);
    headers.insert(
        header::ACCESS_CONTROL_ALLOW_METHODS,
        HeaderValue::from_static("GET, POST, PUT, PATCH, DELETE, OPTIONS"),
    );
    headers.insert(
        header::ACCESS_CONTROL_ALLOW_HEADERS,
        HeaderValue::from_static(
            "Authorization, Content-Type, X-API-Key, Accept, X-Client-Id, X-Operator-Id",
        ),
    );
    headers.insert(
        header::ACCESS_CONTROL_EXPOSE_HEADERS,
        HeaderValue::from_static(
            "Location, Content-Type, X-Recording-Time-S, X-Recording-Media-Time-S, X-Recording-Timing, X-Recording-Source-Time-Ns, X-Recording-Frame-Index, X-Recording-Frame-Id",
        ),
    );
}

pub async fn cors_middleware(req: Request, next: Next) -> Response {
    let origin = req.headers().get(header::ORIGIN).cloned();
    if req.method() == Method::OPTIONS {
        let mut resp = Response::new(Body::empty());
        *resp.status_mut() = StatusCode::NO_CONTENT;
        apply_cors_headers(origin.as_ref(), resp.headers_mut());
        return resp;
    }
    let mut resp = next.run(req).await;
    apply_cors_headers(origin.as_ref(), resp.headers_mut());
    resp
}
