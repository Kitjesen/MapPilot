//! Minimal HTTP/1.1 RFC 8840 WHEP + health server built directly on Tokio TCP.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use tokio::io::{AsyncBufReadExt, AsyncReadExt, AsyncWriteExt, BufReader};
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::{watch, Semaphore};

use crate::hub::{HubError, WhepHubHandle};

const MAX_HEADER_LINE_BYTES: usize = 8192;
const MAX_HEADER_COUNT: usize = 64;
const MAX_BODY_BYTES: usize = 256 * 1024;
const MAX_CONCURRENT_CONNS: usize = 64;
const READ_TIMEOUT: Duration = Duration::from_secs(15);
const WRITE_TIMEOUT: Duration = Duration::from_secs(5);

#[derive(Debug, Clone)]
pub struct HttpConfig {
    pub endpoint_path: String,
    pub session_prefix: String,
}

impl Default for HttpConfig {
    fn default() -> Self {
        Self {
            endpoint_path: "/whep/endpoint".to_owned(),
            session_prefix: "/whep/session".to_owned(),
        }
    }
}

pub async fn serve_whep_http(
    listener: TcpListener,
    hub: WhepHubHandle,
    cfg: HttpConfig,
    mut shutdown: watch::Receiver<bool>,
) {
    let conn_limit = Arc::new(Semaphore::new(MAX_CONCURRENT_CONNS));
    loop {
        tokio::select! {
            _ = shutdown.changed() => {
                if *shutdown.borrow() {
                    break;
                }
            }
            accepted = listener.accept() => {
                let (stream, _peer) = match accepted {
                    Ok(pair) => pair,
                    Err(err) => {
                        eprintln!("lingtu_whep: HTTP accept error (retrying): {err}");
                        tokio::time::sleep(Duration::from_millis(50)).await;
                        continue;
                    }
                };
                let Ok(permit) = Arc::clone(&conn_limit).try_acquire_owned() else {
                    drop(stream);
                    continue;
                };
                let conn_hub = hub.clone();
                let conn_cfg = cfg.clone();
                tokio::spawn(async move {
                    let _permit = permit;
                    let _ = handle_connection(stream, conn_hub, conn_cfg).await;
                });
            }
        }
    }
}

async fn handle_connection(
    stream: TcpStream,
    hub: WhepHubHandle,
    cfg: HttpConfig,
) -> std::io::Result<()> {
    let (read_half, mut write_half) = stream.into_split();
    let mut reader = BufReader::new(read_half);

    loop {
        let req = match tokio::time::timeout(READ_TIMEOUT, read_request(&mut reader)).await {
            Ok(Ok(Some(r))) => r,
            Ok(Ok(None)) | Err(_) => break,
            Ok(Err(e)) => return Err(e),
        };
        let keep_alive = !req
            .headers
            .get("connection")
            .map(|v| v.eq_ignore_ascii_case("close"))
            .unwrap_or(false)
            && req.version == "HTTP/1.1";

        let resp = dispatch(&req, &hub, &cfg).await;
        match tokio::time::timeout(WRITE_TIMEOUT, async {
            write_response(&mut write_half, &resp, keep_alive).await?;
            write_half.flush().await
        })
        .await
        {
            Ok(Ok(())) => {}
            Ok(Err(e)) => return Err(e),
            Err(_) => break,
        }
        if !keep_alive {
            break;
        }
    }
    Ok(())
}

struct HttpRequest {
    method: String,
    path: String,
    version: String,
    headers: HashMap<String, String>,
    body: Vec<u8>,
}

struct HttpResponse {
    status_line: &'static str,
    headers: Vec<(String, String)>,
    body: Vec<u8>,
}

impl HttpResponse {
    fn text(status_line: &'static str, content_type: &str, body: impl Into<Vec<u8>>) -> Self {
        Self {
            status_line,
            headers: vec![("Content-Type".to_owned(), content_type.to_owned())],
            body: body.into(),
        }
    }

    fn from_hub_error(err: HubError) -> Self {
        match err {
            HubError::BadRequest(msg) => Self::text("400 Bad Request", "text/plain; charset=utf-8", msg),
            HubError::NotAcceptable(msg) => Self::text("406 Not Acceptable", "text/plain; charset=utf-8", msg),
            HubError::NotFound(msg) => Self::text("404 Not Found", "text/plain; charset=utf-8", msg),
            HubError::PreconditionFailed(msg) => {
                Self::text("412 Precondition Failed", "text/plain; charset=utf-8", msg)
            }
            HubError::Internal(msg) => {
                Self::text("500 Internal Server Error", "text/plain; charset=utf-8", msg)
            }
        }
    }
}

async fn read_request<R: tokio::io::AsyncRead + Unpin>(
    reader: &mut BufReader<R>,
) -> std::io::Result<Option<HttpRequest>> {
    let mut line = String::new();
    let n = reader.read_line(&mut line).await?;
    if n == 0 {
        return Ok(None);
    }
    if line.len() > MAX_HEADER_LINE_BYTES {
        return Ok(None);
    }
    let trimmed = line.trim_end_matches(&['\r', '\n'][..]);
    let mut parts = trimmed.split_whitespace();
    let Some(method_raw) = parts.next() else {
        return Ok(None);
    };
    let Some(target_raw) = parts.next() else {
        return Ok(None);
    };
    let method = method_raw.to_ascii_uppercase();
    let path = target_raw.split('?').next().unwrap_or(target_raw).to_owned();
    let version = parts.next().unwrap_or("HTTP/1.1").to_owned();

    let mut headers = HashMap::new();
    for _ in 0..MAX_HEADER_COUNT {
        line.clear();
        let bytes_read = reader.read_line(&mut line).await?;
        if bytes_read == 0 || line == "\r\n" || line == "\n" {
            break;
        }
        if line.len() > MAX_HEADER_LINE_BYTES {
            return Ok(None);
        }
        if let Some((k, v)) = line.trim_end_matches(&['\r', '\n'][..]).split_once(':') {
            headers.insert(k.trim().to_ascii_lowercase(), v.trim().to_owned());
        }
    }

    let content_length: usize = headers
        .get("content-length")
        .and_then(|v| v.parse().ok())
        .unwrap_or(0);
    if content_length > MAX_BODY_BYTES {
        return Ok(None);
    }
    let mut body = vec![0u8; content_length];
    if content_length > 0 {
        reader.read_exact(&mut body).await?;
    }

    Ok(Some(HttpRequest {
        method,
        path,
        version,
        headers,
        body,
    }))
}

async fn dispatch(req: &HttpRequest, hub: &WhepHubHandle, cfg: &HttpConfig) -> HttpResponse {
    let session_base = format!("{}/", cfg.session_prefix.trim_end_matches('/'));
    if req.method == "OPTIONS" {
        return HttpResponse {
            status_line: "204 No Content",
            headers: vec![
                ("Accept-Post".to_owned(), "application/sdp".to_owned()),
                (
                    "Accept-Patch".to_owned(),
                    "application/trickle-ice-sdpfrag".to_owned(),
                ),
            ],
            body: Vec::new(),
        };
    }

    if req.method == "GET"
        && (req.path == "/healthz" || req.path == "/status" || req.path == "/")
    {
        let status = hub.status();
        let body = serde_json::to_vec(&status).unwrap_or_else(|_| b"{}".to_vec());
        return HttpResponse::text("200 OK", "application/json", body);
    }

    if req.method == "POST" && req.path == cfg.endpoint_path {
        let Ok(offer_sdp) = std::str::from_utf8(&req.body) else {
            return HttpResponse::text("400 Bad Request", "text/plain", "non-UTF8 SDP offer");
        };
        if offer_sdp.trim().is_empty() {
            return HttpResponse::text("400 Bad Request", "text/plain", "empty SDP offer");
        }
        return match hub.create_session(offer_sdp.to_owned()).await {
            Ok(created) => HttpResponse {
                status_line: "201 Created",
                headers: vec![
                    ("Content-Type".to_owned(), "application/sdp".to_owned()),
                    (
                        "Location".to_owned(),
                        format!("{}{}", session_base, created.id),
                    ),
                    ("ETag".to_owned(), format!("\"{}\"", created.etag)),
                    (
                        "Accept-Patch".to_owned(),
                        "application/trickle-ice-sdpfrag".to_owned(),
                    ),
                    (
                        "Access-Control-Expose-Headers".to_owned(),
                        "Location, ETag, Accept-Patch".to_owned(),
                    ),
                ],
                body: created.answer_sdp.into_bytes(),
            },
            Err(err) => HttpResponse::from_hub_error(err),
        };
    }

    if let Some(session_id) = req.path.strip_prefix(&session_base) {
        if session_id.is_empty() || session_id.contains('/') {
            return HttpResponse::text("404 Not Found", "text/plain", "invalid session id");
        }
        let if_match = req.headers.get("if-match").cloned();
        if req.method == "PATCH" {
            let Ok(fragment) = std::str::from_utf8(&req.body) else {
                return HttpResponse::text("400 Bad Request", "text/plain", "non-UTF8 fragment");
            };
            return match hub
                .add_ice_fragment(session_id.to_owned(), if_match, fragment.to_owned())
                .await
            {
                Ok(etag) => HttpResponse {
                    status_line: "204 No Content",
                    headers: vec![("ETag".to_owned(), format!("\"{etag}\""))],
                    body: Vec::new(),
                },
                Err(err) => HttpResponse::from_hub_error(err),
            };
        }
        if req.method == "DELETE" {
            return match hub.close_session(session_id.to_owned(), if_match).await {
                Ok(()) => HttpResponse {
                    status_line: "200 OK",
                    headers: Vec::new(),
                    body: Vec::new(),
                },
                Err(err) => HttpResponse::from_hub_error(err),
            };
        }
    }

    HttpResponse::text("404 Not Found", "text/plain", "not found")
}

async fn write_response<W: tokio::io::AsyncWrite + Unpin>(
    writer: &mut W,
    resp: &HttpResponse,
    keep_alive: bool,
) -> std::io::Result<()> {
    let mut head = format!(
        "HTTP/1.1 {}\r\nContent-Length: {}\r\nConnection: {}\r\nAccess-Control-Allow-Origin: *\r\nAccess-Control-Allow-Methods: GET, POST, PATCH, DELETE, OPTIONS\r\nAccess-Control-Allow-Headers: Content-Type, If-Match, Authorization\r\n",
        resp.status_line,
        resp.body.len(),
        if keep_alive { "keep-alive" } else { "close" }
    );
    for (k, v) in &resp.headers {
        head.push_str(k);
        head.push_str(": ");
        head.push_str(v);
        head.push_str("\r\n");
    }
    head.push_str("\r\n");
    writer.write_all(head.as_bytes()).await?;
    if !resp.body.is_empty() {
        writer.write_all(&resp.body).await?;
    }
    Ok(())
}
