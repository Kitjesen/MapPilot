//! Async HTTP/1.1 reverse proxy for local WHEP video server and optional semantic AI sidecar.

use std::time::Duration;

use axum::body::Body;
use axum::extract::Request;
use axum::response::Response;
use http::{header, HeaderMap, HeaderName, HeaderValue, StatusCode};
use http_body_util::{BodyExt, Full, Limited};
use hyper::client::conn::http1;
use hyper_util::rt::TokioIo;
use percent_encoding::percent_decode_str;
use tokio::net::TcpStream;

use crate::http_util::error_response;

const MAX_PROXY_BODY_BYTES: usize = 32 * 1024 * 1024;

#[derive(Debug, Clone)]
pub struct UpstreamTarget {
    pub authority: String,
    pub base_path: String,
}

impl UpstreamTarget {
    pub fn parse(raw: &str) -> Result<Self, String> {
        let trimmed = raw.trim().trim_end_matches('/');
        let rest = trimmed
            .strip_prefix("http://")
            .ok_or_else(|| format!("upstream URL must start with http:// (got {raw})"))?;
        let (authority, base_path) = match rest.split_once('/') {
            Some((auth, path)) => (auth.to_owned(), format!("/{}", path.trim_matches('/'))),
            None => (rest.to_owned(), String::new()),
        };
        if authority.is_empty() {
            return Err(format!("upstream URL missing host: {raw}"));
        }
        Ok(Self {
            authority,
            base_path,
        })
    }

    pub fn join_path(&self, path: &str, query: Option<&str>) -> String {
        let p = if path.starts_with('/') {
            path.to_owned()
        } else {
            format!("/{path}")
        };
        let combined = if self.base_path.is_empty() {
            p
        } else if p == "/" {
            self.base_path.clone()
        } else {
            format!("{}{}", self.base_path, p)
        };
        match query {
            Some(q) if !q.is_empty() => format!("{combined}?{q}"),
            _ => combined,
        }
    }

    /// Resolves `path` directly against the upstream origin (`http://authority`), ignoring `base_path`.
    pub fn origin_path(&self, path: &str, query: Option<&str>) -> String {
        let p = if path.starts_with('/') {
            path.to_owned()
        } else {
            format!("/{path}")
        };
        match query {
            Some(q) if !q.is_empty() => format!("{p}?{q}"),
            _ => p,
        }
    }
}

fn is_hop_by_hop(name: &HeaderName) -> bool {
    matches!(
        name.as_str(),
        "connection"
            | "keep-alive"
            | "proxy-authenticate"
            | "proxy-authorization"
            | "te"
            | "trailers"
            | "transfer-encoding"
            | "upgrade"
            | "host"
            | "content-length"
    )
}

fn copy_headers(src: &HeaderMap, dst: &mut HeaderMap) {
    for (name, value) in src {
        if !is_hop_by_hop(name) {
            dst.append(name.clone(), value.clone());
        }
    }
}

fn has_unsafe_proxy_path(raw: &str) -> Result<bool, ()> {
    let decoded = percent_decode_str(raw).decode_utf8().map_err(|_| ())?;
    for candidate in [raw, decoded.as_ref()] {
        if candidate.contains('\0') || candidate.contains('\\') {
            return Ok(true);
        }
        let lower = candidate.to_ascii_lowercase();
        if lower.contains("%2e%2e") || lower.contains("%2f") || lower.contains("%5c") {
            return Ok(true);
        }
        if candidate.split('/').any(|seg| seg == "..") {
            return Ok(true);
        }
    }
    Ok(false)
}

pub async fn forward_request(
    target: &UpstreamTarget,
    upstream_path: &str,
    req: Request,
    timeout: Duration,
    location_rewrite_prefix: Option<&str>,
) -> Response {
    forward_inner(target, upstream_path, false, req, timeout, location_rewrite_prefix).await
}

pub async fn forward_request_origin(
    target: &UpstreamTarget,
    upstream_path: &str,
    req: Request,
    timeout: Duration,
    location_rewrite_prefix: Option<&str>,
) -> Response {
    forward_inner(target, upstream_path, true, req, timeout, location_rewrite_prefix).await
}

async fn forward_inner(
    target: &UpstreamTarget,
    upstream_path: &str,
    origin_relative: bool,
    req: Request,
    timeout: Duration,
    location_rewrite_prefix: Option<&str>,
) -> Response {
    match has_unsafe_proxy_path(upstream_path) {
        Ok(false) => {}
        Ok(true) => {
            return error_response(
                StatusCode::FORBIDDEN,
                "path_forbidden",
                "path traversal denied",
            );
        }
        Err(()) => {
            return error_response(StatusCode::BAD_REQUEST, "invalid_path", "invalid UTF-8 path");
        }
    }

    let method = req.method().clone();
    let query = req.uri().query().map(str::to_owned);
    let mut out_headers = HeaderMap::new();
    copy_headers(req.headers(), &mut out_headers);

    let limited = Limited::new(req.into_body(), MAX_PROXY_BODY_BYTES);
    let body_bytes = match limited.collect().await {
        Ok(collected) => collected.to_bytes(),
        Err(err) => {
            return error_response(
                StatusCode::BAD_REQUEST,
                "invalid_body",
                format!("failed to read proxy request body: {err}"),
            );
        }
    };

    let target_uri = if origin_relative {
        target.origin_path(upstream_path, query.as_deref())
    } else {
        target.join_path(upstream_path, query.as_deref())
    };
    let fut = async {
        let stream = TcpStream::connect(&target.authority)
            .await
            .map_err(|e| format!("upstream connect failed ({}): {e}", target.authority))?;
        let (mut sender, conn) = http1::handshake(TokioIo::new(stream))
            .await
            .map_err(|e| format!("upstream HTTP handshake failed: {e}"))?;
        tokio::spawn(async move {
            let _ = conn.await;
        });

        let mut builder = hyper::Request::builder()
            .method(method)
            .uri(&target_uri)
            .header(header::HOST, &target.authority);
        if let Some(headers) = builder.headers_mut() {
            for (k, v) in &out_headers {
                headers.append(k.clone(), v.clone());
            }
        }
        let upstream_req = builder
            .body(Full::new(body_bytes))
            .map_err(|e| format!("failed to construct upstream request: {e}"))?;

        let upstream_resp = sender
            .send_request(upstream_req)
            .await
            .map_err(|e| format!("upstream request failed: {e}"))?;

        let status = upstream_resp.status();
        let mut resp_headers = HeaderMap::new();
        copy_headers(upstream_resp.headers(), &mut resp_headers);

        if let Some(prefix) = location_rewrite_prefix {
            if let Some(loc) = resp_headers
                .get(header::LOCATION)
                .and_then(|v| v.to_str().ok())
                .map(str::to_owned)
            {
                let rewritten = rewrite_whep_location(&loc, prefix);
                if let Ok(val) = HeaderValue::from_str(&rewritten) {
                    resp_headers.insert(header::LOCATION, val);
                }
            }
        }

        let limited_resp = Limited::new(upstream_resp.into_body(), MAX_PROXY_BODY_BYTES);
        let resp_bytes = limited_resp
            .collect()
            .await
            .map_err(|e| format!("upstream response body read failed: {e}"))?
            .to_bytes();

        let mut resp = Response::new(Body::from(resp_bytes));
        *resp.status_mut() = status;
        *resp.headers_mut() = resp_headers;
        Ok::<Response, String>(resp)
    };

    match tokio::time::timeout(timeout, fut).await {
        Ok(Ok(resp)) => resp,
        Ok(Err(msg)) => error_response(StatusCode::BAD_GATEWAY, "upstream_error", msg),
        Err(_) => error_response(
            StatusCode::GATEWAY_TIMEOUT,
            "upstream_timeout",
            "upstream request timed out",
        ),
    }
}

fn rewrite_whep_location(location: &str, prefix: &str) -> String {
    let trimmed = location.trim();
    if let Some(session_id) = trimmed
        .rsplit_once("/whep/session/")
        .map(|(_, tail)| tail)
        .or_else(|| trimmed.rsplit_once("/sessions/").map(|(_, tail)| tail))
    {
        return format!(
            "{}/{}",
            prefix.trim_end_matches('/'),
            session_id.trim_start_matches('/')
        );
    }
    trimmed.to_owned()
}

pub async fn probe_upstream_get(
    target: &UpstreamTarget,
    path: &str,
    timeout: Duration,
) -> Option<StatusCode> {
    let target_uri = target.origin_path(path, None);
    let fut = async {
        let stream = TcpStream::connect(&target.authority).await.ok()?;
        let (mut sender, conn) = http1::handshake(TokioIo::new(stream)).await.ok()?;
        tokio::spawn(async move {
            let _ = conn.await;
        });
        let req = hyper::Request::builder()
            .method(http::Method::GET)
            .uri(&target_uri)
            .header(header::HOST, &target.authority)
            .body(Full::new(bytes::Bytes::new()))
            .ok()?;
        let resp = sender.send_request(req).await.ok()?;
        Some(resp.status())
    };
    tokio::time::timeout(timeout, fut).await.ok().flatten()
}
