//! Static SPA file server for `web/dist/` with canonicalized path-traversal rejection.

use std::path::{Component, Path, PathBuf};
use std::time::UNIX_EPOCH;

use axum::body::Body;
use axum::response::Response;
use http::{header, HeaderMap, HeaderValue, Method, StatusCode, Uri};
use percent_encoding::percent_decode_str;

use crate::http_util::error_response;

#[derive(Debug, Clone)]
pub struct StaticUi {
    root: Option<PathBuf>,
    canonical_root: Option<PathBuf>,
}

impl StaticUi {
    pub fn new(root: Option<PathBuf>) -> Self {
        let canonical_root = root
            .as_deref()
            .and_then(|p| std::fs::canonicalize(p).ok());
        Self {
            root,
            canonical_root,
        }
    }

    pub async fn serve(&self, method: &Method, uri: &Uri) -> Response {
        self.serve_with_headers(method, uri, &HeaderMap::new()).await
    }

    pub async fn serve_with_headers(
        &self,
        method: &Method,
        uri: &Uri,
        req_headers: &HeaderMap,
    ) -> Response {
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

        let canonical_root = if let Some(cached) = &self.canonical_root {
            cached.clone()
        } else {
            let Some(root) = &self.root else {
                return error_response(
                    StatusCode::NOT_FOUND,
                    "ui_not_configured",
                    "static UI directory is not configured",
                );
            };
            let Ok(resolved) = tokio::fs::canonicalize(root).await else {
                return error_response(
                    StatusCode::NOT_FOUND,
                    "ui_not_found",
                    "static UI directory not found",
                );
            };
            resolved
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
                return serve_file(
                    &canon,
                    &canonical_root,
                    *method == Method::HEAD,
                    rel.starts_with("assets/"),
                    req_headers,
                )
                .await;
            }
            if canon.is_dir() {
                let nested_index = canon.join("index.html");
                if let Ok(idx_canon) = tokio::fs::canonicalize(&nested_index).await {
                    if idx_canon.starts_with(&canonical_root) && idx_canon.is_file() {
                        return serve_file(
                            &idx_canon,
                            &canonical_root,
                            *method == Method::HEAD,
                            false,
                            req_headers,
                        )
                        .await;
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
                serve_file(&canon, &canonical_root, *method == Method::HEAD, false, req_headers)
                    .await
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

fn accepts_gzip(headers: &HeaderMap) -> bool {
    headers
        .get(header::ACCEPT_ENCODING)
        .and_then(|v| v.to_str().ok())
        .is_some_and(|enc| {
            enc.split(',').any(|part| {
                let mut segs = part.split(';');
                let coding = segs.next().map(str::trim).unwrap_or("");
                if !coding.eq_ignore_ascii_case("gzip") {
                    return false;
                }
                !segs.any(|p| p.trim().eq_ignore_ascii_case("q=0"))
            })
        })
}

fn make_weak_etag(meta: &std::fs::Metadata, gzip: bool) -> String {
    let mtime_ns = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    if gzip {
        format!("W/\"{:x}-{:x}-gz\"", meta.len(), mtime_ns)
    } else {
        format!("W/\"{:x}-{:x}\"", meta.len(), mtime_ns)
    }
}

fn etag_matches(headers: &HeaderMap, etag: &str) -> bool {
    let Some(raw) = headers.get(header::IF_NONE_MATCH).and_then(|v| v.to_str().ok()) else {
        return false;
    };
    fn strip_weak(s: &str) -> &str {
        let t = s.trim();
        t.strip_prefix("W/").unwrap_or(t)
    }
    let target = strip_weak(etag);
    raw.split(',').any(|cand| {
        let c = cand.trim();
        c == "*" || strip_weak(c) == target
    })
}

async fn serve_file(
    path: &Path,
    canonical_root: &Path,
    head_only: bool,
    immutable_asset: bool,
    req_headers: &HeaderMap,
) -> Response {
    let content_type = mime_for_path(path);
    let mut serve_path = path.to_path_buf();
    let mut is_gzip = false;
    if accepts_gzip(req_headers) {
        let mut gz_os = path.as_os_str().to_os_string();
        gz_os.push(".gz");
        let gz_cand = PathBuf::from(gz_os);
        if let Ok(gz_canon) = tokio::fs::canonicalize(&gz_cand).await {
            if gz_canon.starts_with(canonical_root) && gz_canon.is_file() {
                serve_path = gz_canon;
                is_gzip = true;
            }
        }
    }

    let meta = match tokio::fs::metadata(&serve_path).await {
        Ok(m) => m,
        Err(_) => return error_response(StatusCode::NOT_FOUND, "not_found", "file unreadable"),
    };
    let etag = make_weak_etag(&meta, is_gzip);
    let cache_ctrl = HeaderValue::from_static(if immutable_asset {
        "public, max-age=31536000, immutable"
    } else {
        "no-cache"
    });

    if etag_matches(req_headers, &etag) {
        let mut resp = Response::new(Body::empty());
        *resp.status_mut() = StatusCode::NOT_MODIFIED;
        if let Ok(ev) = HeaderValue::from_str(&etag) {
            resp.headers_mut().insert(header::ETAG, ev);
        }
        resp.headers_mut().insert(header::CACHE_CONTROL, cache_ctrl);
        resp.headers_mut()
            .insert(header::VARY, HeaderValue::from_static("Accept-Encoding"));
        return resp;
    }

    let len = meta.len() as usize;
    let body = if head_only {
        Body::empty()
    } else {
        match tokio::fs::read(&serve_path).await {
            Ok(b) => Body::from(b),
            Err(_) => return error_response(StatusCode::NOT_FOUND, "not_found", "file unreadable"),
        }
    };
    let mut resp = Response::new(body);
    *resp.status_mut() = StatusCode::OK;
    if let Ok(ct) = HeaderValue::from_str(content_type) {
        resp.headers_mut().insert(header::CONTENT_TYPE, ct);
    }
    if let Ok(cl) = HeaderValue::from_str(&len.to_string()) {
        resp.headers_mut().insert(header::CONTENT_LENGTH, cl);
    }
    if let Ok(ev) = HeaderValue::from_str(&etag) {
        resp.headers_mut().insert(header::ETAG, ev);
    }
    if is_gzip {
        resp.headers_mut()
            .insert(header::CONTENT_ENCODING, HeaderValue::from_static("gzip"));
    }
    resp.headers_mut()
        .insert(header::VARY, HeaderValue::from_static("Accept-Encoding"));
    resp.headers_mut().insert(header::CACHE_CONTROL, cache_ctrl);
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

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn static_etag_and_gzip() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu-static-ui-{}",
            std::time::SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos()
        ));
        let assets = dir.join("assets");
        std::fs::create_dir_all(&assets).unwrap();
        std::fs::write(dir.join("index.html"), b"<html>ok</html>").unwrap();
        std::fs::write(assets.join("app.js"), b"console.log(1);").unwrap();
        std::fs::write(assets.join("app.js.gz"), b"fake-gz-bytes").unwrap();

        let ui = StaticUi::new(Some(dir.clone()));
        assert!(ui.canonical_root.is_some());

        let uri: Uri = "/assets/app.js".parse().unwrap();
        let resp = ui.serve(&Method::GET, &uri).await;
        assert_eq!(resp.status(), StatusCode::OK);
        assert!(resp.headers().get(header::CONTENT_ENCODING).is_none());
        let etag = resp.headers().get(header::ETAG).unwrap().to_str().unwrap().to_owned();
        assert!(etag.starts_with("W/\""));
        assert_eq!(resp.headers().get(header::VARY).unwrap(), "Accept-Encoding");

        let mut inm = HeaderMap::new();
        inm.insert(header::IF_NONE_MATCH, HeaderValue::from_str(&etag).unwrap());
        let not_mod = ui.serve_with_headers(&Method::GET, &uri, &inm).await;
        assert_eq!(not_mod.status(), StatusCode::NOT_MODIFIED);

        let mut gz_hdr = HeaderMap::new();
        gz_hdr.insert(header::ACCEPT_ENCODING, HeaderValue::from_static("br, gzip"));
        let gz_resp = ui.serve_with_headers(&Method::GET, &uri, &gz_hdr).await;
        assert_eq!(gz_resp.status(), StatusCode::OK);
        assert_eq!(gz_resp.headers().get(header::CONTENT_ENCODING).unwrap(), "gzip");
        let gz_etag = gz_resp.headers().get(header::ETAG).unwrap().to_str().unwrap();
        assert!(gz_etag.ends_with("-gz\""));
        assert_ne!(gz_etag, etag);

        let _ = std::fs::remove_dir_all(&dir);
    }
}
