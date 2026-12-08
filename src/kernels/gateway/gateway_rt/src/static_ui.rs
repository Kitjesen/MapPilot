//! Static SPA file server for `web/dist/` with canonicalized path-traversal rejection.

use std::path::{Component, Path, PathBuf};

use axum::body::Body;
use axum::response::Response;
use http::{header, HeaderValue, Method, StatusCode, Uri};
use percent_encoding::percent_decode_str;

use crate::http_util::error_response;

#[derive(Debug, Clone)]
pub struct StaticUi {
    root: Option<PathBuf>,
}

impl StaticUi {
    pub fn new(root: Option<PathBuf>) -> Self {
        Self { root }
    }

    pub async fn serve(&self, method: &Method, uri: &Uri) -> Response {
        let raw_path = uri.path();
        if raw_path.starts_with("/api/")
            || raw_path == "/api"
            || raw_path.starts_with("/ws/")
            || raw_path == "/ws"
        {
            return error_response(StatusCode::NOT_FOUND, "not_found", "route not found");
        }

        if *method != Method::GET && *method != Method::HEAD {
            return error_response(
                StatusCode::METHOD_NOT_ALLOWED,
                "method_not_allowed",
                "method not allowed",
            );
        }

        // Reject traversal patterns before touching the filesystem, including percent-encoded
        // `..`, backslashes, and NUL bytes.
        let decoded = match percent_decode_str(raw_path).decode_utf8() {
            Ok(s) => s,
            Err(_) => {
                return error_response(StatusCode::BAD_REQUEST, "invalid_path", "invalid UTF-8 path");
            }
        };
        if has_traversal_segment(raw_path) || has_traversal_segment(&decoded) {
            return error_response(StatusCode::FORBIDDEN, "path_forbidden", "path traversal denied");
        }

        let Some(root) = &self.root else {
            return error_response(
                StatusCode::NOT_FOUND,
                "ui_not_configured",
                "static UI directory is not configured",
            );
        };

        let Ok(canonical_root) = tokio::fs::canonicalize(root).await else {
            return error_response(
                StatusCode::NOT_FOUND,
                "ui_not_found",
                "static UI directory not found",
            );
        };

        let rel = decoded.trim_start_matches('/');
        let rel_path = Path::new(rel);
        for comp in rel_path.components() {
            match comp {
                Component::Normal(_) | Component::CurDir => {}
                Component::ParentDir | Component::RootDir | Component::Prefix(_) => {
                    return error_response(
                        StatusCode::FORBIDDEN,
                        "path_forbidden",
                        "path traversal denied",
                    );
                }
            }
        }

        let candidate = if rel.is_empty() {
            canonical_root.join("index.html")
        } else {
            canonical_root.join(rel_path)
        };

        // Resolve existing target and enforce strict root containment (blocks symlink escapes).
        if let Ok(canon) = tokio::fs::canonicalize(&candidate).await {
            if !canon.starts_with(&canonical_root) {
                return error_response(
                    StatusCode::FORBIDDEN,
                    "path_forbidden",
                    "path escapes static root",
                );
            }
            if canon.is_file() {
                return serve_file(&canon, *method == Method::HEAD, rel.starts_with("assets/"))
                    .await;
            }
            if canon.is_dir() {
                let nested_index = canon.join("index.html");
                if let Ok(idx_canon) = tokio::fs::canonicalize(&nested_index).await {
                    if idx_canon.starts_with(&canonical_root) && idx_canon.is_file() {
                        return serve_file(&idx_canon, *method == Method::HEAD, false).await;
                    }
                }
            }
        }

        // Reject missing asset paths (with a file extension) as 404 instead of serving index.html.
        if rel_path.extension().is_some() {
            return error_response(StatusCode::NOT_FOUND, "not_found", "asset not found");
        }

        // SPA fallback to `index.html`.
        let index_path = canonical_root.join("index.html");
        match tokio::fs::canonicalize(&index_path).await {
            Ok(canon) if canon.starts_with(&canonical_root) && canon.is_file() => {
                serve_file(&canon, *method == Method::HEAD, false).await
            }
            _ => error_response(StatusCode::NOT_FOUND, "not_found", "index.html not found"),
        }
    }
}

fn has_traversal_segment(path: &str) -> bool {
    if path.contains('\0') || path.contains('\\') {
        return true;
    }
    let lower = path.to_ascii_lowercase();
    if lower.contains("%2e%2e") || lower.contains("%2f") || lower.contains("%5c") {
        return true;
    }
    path.split('/').any(|seg| seg == "..")
}

async fn serve_file(path: &Path, head_only: bool, immutable_asset: bool) -> Response {
    let bytes = match tokio::fs::read(path).await {
        Ok(b) => b,
        Err(_) => return error_response(StatusCode::NOT_FOUND, "not_found", "file unreadable"),
    };
    let content_type = mime_for_path(path);
    let len = bytes.len();
    let body = if head_only {
        Body::empty()
    } else {
        Body::from(bytes)
    };
    let mut resp = Response::new(body);
    *resp.status_mut() = StatusCode::OK;
    if let Ok(ct) = HeaderValue::from_str(content_type) {
        resp.headers_mut().insert(header::CONTENT_TYPE, ct);
    }
    if let Ok(cl) = HeaderValue::from_str(&len.to_string()) {
        resp.headers_mut().insert(header::CONTENT_LENGTH, cl);
    }
    resp.headers_mut().insert(
        header::CACHE_CONTROL,
        HeaderValue::from_static(if immutable_asset {
            "public, max-age=31536000, immutable"
        } else {
            "no-cache"
        }),
    );
    resp
}

pub fn mime_for_path(path: &Path) -> &'static str {
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .map(|s| s.to_ascii_lowercase());
    match ext.as_deref() {
        Some("html" | "htm") => mime::TEXT_HTML_UTF_8.as_ref(),
        Some("js" | "mjs") => "application/javascript; charset=utf-8",
        Some("css") => mime::TEXT_CSS_UTF_8.as_ref(),
        Some("json") => mime::APPLICATION_JSON.as_ref(),
        Some("svg") => mime::IMAGE_SVG.as_ref(),
        Some("png") => mime::IMAGE_PNG.as_ref(),
        Some("jpg" | "jpeg") => mime::IMAGE_JPEG.as_ref(),
        Some("gif") => mime::IMAGE_GIF.as_ref(),
        Some("webp") => "image/webp",
        Some("ico") => "image/x-icon",
        Some("wasm") => "application/wasm",
        Some("woff2") => "font/woff2",
        Some("woff") => "font/woff",
        Some("ttf") => "font/ttf",
        Some("txt" | "map") => mime::TEXT_PLAIN_UTF_8.as_ref(),
        _ => mime::APPLICATION_OCTET_STREAM.as_ref(),
    }
}
