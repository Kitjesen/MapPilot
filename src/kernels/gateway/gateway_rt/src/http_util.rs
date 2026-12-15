//! Lightweight HTTP JSON, query-string, and cookie helpers using only offline-cached crates.

use std::collections::HashMap;
use std::time::{SystemTime, UNIX_EPOCH};

use axum::body::Body;
use axum::extract::{FromRequest, Request};
use axum::response::{IntoResponse, Response};
use http::{header, HeaderMap, HeaderValue, StatusCode, Uri};
use http_body_util::{BodyExt, Limited};
use percent_encoding::percent_decode_str;
use serde::de::DeserializeOwned;
use serde::Serialize;
use serde_json::{json, Value};

const MAX_JSON_BODY_BYTES: usize = 8 * 1024 * 1024;

/// JSON extractor and responder backed directly by `serde_json`.
#[derive(Debug, Clone)]
pub struct JsonBody<T>(pub T);

impl<T: Serialize> IntoResponse for JsonBody<T> {
    fn into_response(self) -> Response {
        match serde_json::to_vec(&self.0) {
            Ok(bytes) => {
                let mut resp = Response::new(Body::from(bytes));
                *resp.status_mut() = StatusCode::OK;
                resp.headers_mut().insert(
                    header::CONTENT_TYPE,
                    HeaderValue::from_static("application/json"),
                );
                resp
            }
            Err(err) => error_response(
                StatusCode::INTERNAL_SERVER_ERROR,
                "json_encode_error",
                format!("failed to encode response: {err}"),
            ),
        }
    }
}

pub type HttpErr = (StatusCode, &'static str, String);

async fn read_body_bytes(req: Request) -> Result<bytes::Bytes, Response> {
    Limited::new(req.into_body(), MAX_JSON_BODY_BYTES)
        .collect()
        .await
        .map(|collected| collected.to_bytes())
        .map_err(|err| {
            error_response(
                StatusCode::BAD_REQUEST,
                "invalid_body",
                format!("failed to read request body: {err}"),
            )
        })
}

fn decode_json_bytes<T: DeserializeOwned>(bytes: &[u8]) -> Result<T, Response> {
    serde_json::from_slice::<T>(bytes).map_err(|err| {
        error_response(
            StatusCode::BAD_REQUEST,
            "invalid_json",
            format!("invalid JSON payload: {err}"),
        )
    })
}

/// Run a fallible blocking task and map `HttpErr` / join errors to HTTP responses.
pub async fn run_blocking_result<T, F>(
    err_code: &'static str,
    op_label: &str,
    f: F,
) -> Result<T, Response>
where
    T: Send + 'static,
    F: FnOnce() -> Result<T, HttpErr> + Send + 'static,
{
    match tokio::task::spawn_blocking(f).await {
        Ok(Ok(val)) => Ok(val),
        Ok(Err((st, code, msg))) => Err(error_response(st, code, msg)),
        Err(err) => Err(error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            err_code,
            format!("{op_label} failed: {err}"),
        )),
    }
}

impl<S, T> FromRequest<S> for JsonBody<T>
where
    S: Send + Sync,
    T: DeserializeOwned,
{
    type Rejection = Response;

    async fn from_request(req: Request, _state: &S) -> Result<Self, Self::Rejection> {
        let bytes = read_body_bytes(req).await?;
        Ok(Self(decode_json_bytes(&bytes)?))
    }
}

/// JSON extractor that treats an empty request body as `T::default()`.
#[derive(Debug, Clone)]
pub struct OptionalJsonBody<T>(pub T);

impl<S, T> FromRequest<S> for OptionalJsonBody<T>
where
    S: Send + Sync,
    T: DeserializeOwned + Default,
{
    type Rejection = Response;

    async fn from_request(req: Request, _state: &S) -> Result<Self, Self::Rejection> {
        let bytes = read_body_bytes(req).await?;
        if bytes.iter().all(|b| b.is_ascii_whitespace()) {
            return Ok(Self(T::default()));
        }
        Ok(Self(decode_json_bytes(&bytes)?))
    }
}

pub fn json_response(status: StatusCode, value: Value) -> Response {
    let body = serde_json::to_vec(&value).unwrap_or_else(|_| b"{}".to_vec());
    let mut resp = Response::new(Body::from(body));
    *resp.status_mut() = status;
    resp.headers_mut().insert(
        header::CONTENT_TYPE,
        HeaderValue::from_static("application/json"),
    );
    resp
}

pub fn error_response(status: StatusCode, code: &str, message: impl Into<String>) -> Response {
    let msg = message.into();
    json_response(
        status,
        json!({
            "ok": false,
            "error": code,
            "code": code,
            "detail": msg,
            "message": msg,
        }),
    )
}

pub fn parse_query_map(uri: &Uri) -> HashMap<String, String> {
    let mut out = HashMap::new();
    let Some(query) = uri.query() else {
        return out;
    };
    for pair in query.split('&') {
        if pair.is_empty() {
            continue;
        }
        let (raw_k, raw_v) = match pair.split_once('=') {
            Some((k, v)) => (k, v),
            None => (pair, ""),
        };
        let k = decode_form_component(raw_k);
        let v = decode_form_component(raw_v);
        if !k.is_empty() {
            out.insert(k, v);
        }
    }
    out
}

fn decode_form_component(raw: &str) -> String {
    let plus_fixed = raw.replace('+', " ");
    percent_decode_str(&plus_fixed)
        .decode_utf8_lossy()
        .into_owned()
}

pub fn parse_cookies(headers: &HeaderMap) -> HashMap<String, String> {
    let mut out = HashMap::new();
    for value in headers.get_all(header::COOKIE) {
        let Ok(raw) = value.to_str() else {
            continue;
        };
        for part in raw.split(';') {
            let trimmed = part.trim();
            if let Some((k, v)) = trimmed.split_once('=') {
                out.insert(k.trim().to_owned(), v.trim().to_owned());
            }
        }
    }
    out
}

/// Resolves caller client identity from `x-client-id`, falling back to `x-operator-id`.
pub fn header_client_id(headers: &HeaderMap) -> Option<&str> {
    for name in ["x-client-id", "x-operator-id"] {
        if let Some(val) = headers
            .get(name)
            .and_then(|v| v.to_str().ok())
            .map(str::trim)
            .filter(|s| !s.is_empty())
        {
            return Some(val);
        }
    }
    None
}

/// Prefers non-blank JSON `client_id` over `x-client-id` / `x-operator-id` headers.
pub fn caller_client_id<'a>(
    body_id: Option<&'a str>,
    headers: &'a HeaderMap,
) -> Option<&'a str> {
    body_id
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .or_else(|| header_client_id(headers))
}

pub fn unix_now_s() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

pub fn iso_now_utc() -> String {
    chrono::Utc::now().to_rfc3339()
}

/// Validates an external identifier used in filesystem paths or resource lookups.
/// Enforces a leading ASCII alphanumeric character, length 1..=128, no path
/// separators or `..`, and only `[A-Za-z0-9._-]`.
pub fn is_safe_id(value: &str) -> bool {
    let bytes = value.as_bytes();
    !bytes.is_empty()
        && bytes.len() <= 128
        && bytes[0].is_ascii_alphanumeric()
        && !value.contains("..")
        && !value.contains('/')
        && !value.contains('\\')
        && !value.contains('\0')
        && bytes
            .iter()
            .all(|&b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'-' | b'.'))
}
