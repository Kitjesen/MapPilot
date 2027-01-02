//! Minimal pure-Rust HTTP/1.1 + rustls HTTPS transport for DOSO Cloud AI Gateway.

use std::io::ErrorKind;
use std::sync::{Arc, OnceLock};
use std::time::Duration;

use bytes::Bytes;
use http::header::{self, HeaderMap, HeaderName, HeaderValue};
use http::uri::Scheme;
use http::{Method, Request, StatusCode, Uri};
use http_body_util::{BodyExt, Full};
use hyper::body::Incoming;
use hyper::client::conn::http1;
use hyper_util::rt::TokioIo;
use rustls::RootCertStore;
use rustls_pki_types::ServerName;
use tokio::net::TcpStream;
use tokio_rustls::TlsConnector;

fn tls_client_config() -> Arc<rustls::ClientConfig> {
    static CFG: OnceLock<Arc<rustls::ClientConfig>> = OnceLock::new();
    Arc::clone(CFG.get_or_init(|| {
        let roots = RootCertStore::from_iter(webpki_roots::TLS_SERVER_ROOTS.iter().cloned());
        let provider = Arc::new(rustls::crypto::ring::default_provider());
        let cfg = rustls::ClientConfig::builder_with_provider(provider)
            .with_safe_default_protocol_versions()
            .expect("ring TLS protocol versions")
            .with_root_certificates(roots)
            .with_no_client_auth();
        Arc::new(cfg)
    }))
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HttpEndpoint {
    pub is_https: bool,
    pub host: String,
    pub port: u16,
    pub authority: String,
    pub base_path: String,
    pub query: Option<String>,
}

impl HttpEndpoint {
    pub fn parse(raw: &str) -> Result<Self, String> {
        let uri: Uri = raw
            .trim()
            .parse()
            .map_err(|e| format!("invalid URL '{raw}': {e}"))?;
        let is_https = match uri.scheme() {
            Some(s) if s == &Scheme::HTTP => false,
            Some(s) if s == &Scheme::HTTPS => true,
            _ => return Err(format!("URL requires http:// or https:// (got '{raw}')")),
        };
        let authority = uri
            .authority()
            .ok_or_else(|| format!("URL missing host: '{raw}'"))?;
        let host = authority.host().to_owned();
        let default_port = if is_https { 443 } else { 80 };
        let port = match authority.port_u16() {
            Some(p) => p,
            None => default_port,
        };
        let dial_host = if host.starts_with('[') || !host.contains(':') {
            host.clone()
        } else {
            format!("[{host}]")
        };
        Ok(Self {
            is_https,
            authority: format!("{dial_host}:{port}"),
            host,
            port,
            base_path: uri.path().trim_end_matches('/').to_owned(),
            query: uri.query().map(str::to_owned),
        })
    }

    pub fn host_header(&self) -> String {
        let default_port = if self.is_https { 443 } else { 80 };
        if self.port == default_port {
            self.host.clone()
        } else {
            self.authority.clone()
        }
    }

    pub fn target_uri(&self, extra_path: &str) -> String {
        let mut path = self.base_path.clone();
        let suffix = extra_path.trim_start_matches('/');
        if !suffix.is_empty() {
            path.push('/');
            path.push_str(suffix);
        } else if path.is_empty() {
            path.push('/');
        }
        if let Some(q) = &self.query {
            path.push('?');
            path.push_str(q);
        }
        path
    }
}

/// Normalized DOSO gateway endpoints derived from `DOSO_VOICE_GATEWAY_URL`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GatewayUrls {
    pub root: String,
    pub chat_completions: String,
    pub healthz: String,
}

/// Normalizes DOSO gateway and OpenAI-compatible provider URL forms:
/// - `https://api.dosorobotics.com/voice` -> `.../voice/v1/chat/completions`
/// - `https://api.dosorobotics.com/voice/v1` -> `.../voice/v1/chat/completions`
/// - `https://api.dosorobotics.com/voice/v1/chat/completions` -> preserved
/// - `https://generativelanguage.googleapis.com/v1beta/openai` -> `.../v1beta/openai/chat/completions`
pub fn normalize_gateway_urls(raw: &str) -> Result<GatewayUrls, String> {
    let mut clean = raw.trim().trim_end_matches('/').to_owned();
    if clean.is_empty() {
        return Err("DOSO_VOICE_GATEWAY_URL is empty".to_owned());
    }
    if let Some(stripped) = clean.strip_suffix("/chat/completions") {
        clean = stripped.trim_end_matches('/').to_owned();
    }
    // Preserve provider-specific OpenAI-compatible prefixes (e.g. Gemini `/v1beta/openai`).
    if clean.ends_with("/openai") || clean.ends_with("/v1beta") {
        let _ = HttpEndpoint::parse(&clean)?;
        return Ok(GatewayUrls {
            chat_completions: format!("{clean}/chat/completions"),
            healthz: format!("{clean}/models"),
            root: clean,
        });
    }
    let root = if let Some(stripped) = clean.strip_suffix("/v1") {
        stripped.trim_end_matches('/').to_owned()
    } else {
        clean
    };
    // Validate parseable HTTP(S) URL.
    let _ = HttpEndpoint::parse(&root)?;
    Ok(GatewayUrls {
        chat_completions: format!("{root}/v1/chat/completions"),
        healthz: format!("{root}/healthz"),
        root,
    })
}

pub struct RawHttpResponse {
    pub status: StatusCode,
    pub headers: HeaderMap,
    pub body: Bytes,
}

pub struct StreamingHttpResponse {
    pub status: StatusCode,
    pub headers: HeaderMap,
    pub body: Incoming,
}

async fn send_over_io<I>(
    io: I,
    method: Method,
    target_uri: &str,
    host_header: &str,
    headers: &[(HeaderName, HeaderValue)],
    payload: Bytes,
) -> Result<StreamingHttpResponse, String>
where
    I: hyper::rt::Read + hyper::rt::Write + Unpin + Send + 'static,
{
    let (mut sender, conn) = http1::handshake(io)
        .await
        .map_err(|e| format!("http_handshake_failed:{e}"))?;
    tokio::spawn(async move {
        let _ = conn.await;
    });

    let mut builder = Request::builder()
        .method(method)
        .uri(target_uri)
        .header(header::HOST, host_header);
    for (k, v) in headers {
        builder = builder.header(k, v);
    }
    let req = builder
        .body(Full::new(payload))
        .map_err(|e| format!("http_request_build_failed:{e}"))?;

    let resp = sender
        .send_request(req)
        .await
        .map_err(|e| format!("http_send_failed:{e}"))?;
    let status = resp.status();
    let resp_headers = resp.headers().clone();
    Ok(StreamingHttpResponse {
        status,
        headers: resp_headers,
        body: resp.into_body(),
    })
}

fn is_local_host(host: &str) -> bool {
    let h = host.trim_matches(['[', ']']).to_ascii_lowercase();
    matches!(h.as_str(), "127.0.0.1" | "localhost" | "::1")
}

fn host_matches_no_proxy(host: &str, no_proxy: &str) -> bool {
    let h = host.trim_matches(['[', ']']).to_ascii_lowercase();
    for entry in no_proxy.split(',') {
        let mut pat = entry.trim().to_ascii_lowercase();
        if pat.is_empty() {
            continue;
        }
        if pat == "*" {
            return true;
        }
        if let Some((before_port, _)) = pat.rsplit_once(':') {
            if !pat.starts_with('[') && !before_port.contains(':') {
                pat = before_port.to_owned();
            }
        }
        let clean = pat.trim_start_matches('.');
        if h == clean || h.ends_with(&format!(".{clean}")) {
            return true;
        }
    }
    false
}

fn parse_proxy_url(raw: &str) -> Option<HttpEndpoint> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return None;
    }
    if trimmed.contains("://") {
        let lower = trimmed.to_ascii_lowercase();
        if !lower.starts_with("http://") && !lower.starts_with("https://") {
            return None;
        }
        HttpEndpoint::parse(trimmed).ok()
    } else {
        HttpEndpoint::parse(&format!("http://{trimmed}")).ok()
    }
}

fn resolve_proxy(endpoint: &HttpEndpoint) -> Option<HttpEndpoint> {
    if is_local_host(&endpoint.host) {
        return None;
    }
    for key in ["NO_PROXY", "no_proxy"] {
        if let Ok(val) = std::env::var(key) {
            if host_matches_no_proxy(&endpoint.host, &val) {
                return None;
            }
        }
    }
    let vars: &[&str] = if endpoint.is_https {
        &[
            "HTTPS_PROXY",
            "https_proxy",
            "HTTP_PROXY",
            "http_proxy",
            "ALL_PROXY",
            "all_proxy",
        ]
    } else {
        &["HTTP_PROXY", "http_proxy", "ALL_PROXY", "all_proxy"]
    };
    for key in vars {
        if let Ok(val) = std::env::var(key) {
            if let Some(ep) = parse_proxy_url(&val) {
                return Some(ep);
            }
        }
    }
    None
}

async fn establish_connect_tunnel(
    proxy: &HttpEndpoint,
    target_authority: &str,
) -> Result<TcpStream, String> {
    let stream = TcpStream::connect(&proxy.authority)
        .await
        .map_err(|e| format!("proxy_connect_failed({}):{e}", proxy.authority))?;
    let _ = stream.set_nodelay(true);

    let req = format!(
        "CONNECT {target_authority} HTTP/1.1\r\nHost: {target_authority}\r\nProxy-Connection: Keep-Alive\r\n\r\n"
    );
    let bytes = req.as_bytes();
    let mut written = 0;
    while written < bytes.len() {
        stream
            .writable()
            .await
            .map_err(|e| format!("proxy_write_failed:{e}"))?;
        match stream.try_write(&bytes[written..]) {
            Ok(0) => return Err("proxy_closed_during_connect".to_owned()),
            Ok(n) => written += n,
            Err(e) if e.kind() == ErrorKind::WouldBlock => continue,
            Err(e) => return Err(format!("proxy_write_failed:{e}")),
        }
    }

    // Read 1 byte at a time so no bytes beyond the proxy response header are consumed before TLS.
    let mut header_buf = Vec::with_capacity(256);
    let mut byte = [0u8; 1];
    while !header_buf.ends_with(b"\r\n\r\n") {
        if header_buf.len() >= 8192 {
            return Err("proxy_header_too_large".to_owned());
        }
        stream
            .readable()
            .await
            .map_err(|e| format!("proxy_read_failed:{e}"))?;
        match stream.try_read(&mut byte) {
            Ok(0) => return Err("proxy_eof_during_connect".to_owned()),
            Ok(_) => header_buf.push(byte[0]),
            Err(e) if e.kind() == ErrorKind::WouldBlock => continue,
            Err(e) => return Err(format!("proxy_read_failed:{e}")),
        }
    }

    let head = String::from_utf8_lossy(&header_buf);
    let status_line = head.lines().next().unwrap_or("");
    let ok_200 = status_line
        .split_whitespace()
        .nth(1)
        .map(|code| code == "200")
        .unwrap_or(false);
    if !ok_200 {
        return Err(format!("proxy_connect_rejected:{status_line}"));
    }
    Ok(stream)
}

pub async fn send_streaming(
    endpoint: &HttpEndpoint,
    method: Method,
    extra_path: &str,
    headers: &[(HeaderName, HeaderValue)],
    payload: Bytes,
    connect_timeout: Duration,
) -> Result<StreamingHttpResponse, String> {
    let target_uri = endpoint.target_uri(extra_path);
    let authority = endpoint.authority.clone();
    let host_header = endpoint.host_header();
    let sni_host = endpoint.host.trim_matches(['[', ']']).to_owned();
    let is_https = endpoint.is_https;
    let proxy = resolve_proxy(endpoint);

    let fut = async move {
        if is_https {
            let stream = if let Some(p) = proxy {
                establish_connect_tunnel(&p, &authority).await?
            } else {
                let s = TcpStream::connect(&authority)
                    .await
                    .map_err(|e| format!("tcp_connect_failed({authority}):{e}"))?;
                let _ = s.set_nodelay(true);
                s
            };
            let server_name = ServerName::try_from(sni_host)
                .map_err(|_| "tls_invalid_server_name".to_owned())?;
            let connector = TlsConnector::from(tls_client_config());
            let tls_stream = connector
                .connect(server_name, stream)
                .await
                .map_err(|e| format!("tls_connect_failed:{e}"))?;
            send_over_io(
                TokioIo::new(tls_stream),
                method,
                &target_uri,
                &host_header,
                headers,
                payload,
            )
            .await
        } else if let Some(p) = proxy {
            let stream = TcpStream::connect(&p.authority)
                .await
                .map_err(|e| format!("proxy_connect_failed({}):{e}", p.authority))?;
            let _ = stream.set_nodelay(true);
            let abs_uri = format!("http://{host_header}{target_uri}");
            send_over_io(
                TokioIo::new(stream),
                method,
                &abs_uri,
                &host_header,
                headers,
                payload,
            )
            .await
        } else {
            let stream = TcpStream::connect(&authority)
                .await
                .map_err(|e| format!("tcp_connect_failed({authority}):{e}"))?;
            let _ = stream.set_nodelay(true);
            send_over_io(
                TokioIo::new(stream),
                method,
                &target_uri,
                &host_header,
                headers,
                payload,
            )
            .await
        }
    };

    tokio::time::timeout(connect_timeout, fut)
        .await
        .map_err(|_| "http_timeout".to_owned())?
}

pub async fn send_buffered(
    endpoint: &HttpEndpoint,
    method: Method,
    extra_path: &str,
    headers: &[(HeaderName, HeaderValue)],
    payload: Bytes,
    timeout: Duration,
) -> Result<RawHttpResponse, String> {
    let deadline = tokio::time::Instant::now() + timeout;
    let resp = send_streaming(endpoint, method, extra_path, headers, payload, timeout).await?;
    let remaining = deadline.saturating_duration_since(tokio::time::Instant::now());
    let collected = tokio::time::timeout(remaining, resp.body.collect())
        .await
        .map_err(|_| "http_read_timeout".to_owned())?
        .map_err(|e| format!("http_body_read_failed:{e}"))?;
    Ok(RawHttpResponse {
        status: resp.status,
        headers: resp.headers,
        body: collected.to_bytes(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use tokio::net::TcpListener;

    #[test]
    fn normalizes_gateway_url_variants() {
        for raw in [
            "https://api.dosorobotics.com/voice",
            "https://api.dosorobotics.com/voice/",
            "https://api.dosorobotics.com/voice/v1",
            "https://api.dosorobotics.com/voice/v1/chat/completions",
        ] {
            let urls = normalize_gateway_urls(raw).unwrap();
            assert_eq!(urls.root, "https://api.dosorobotics.com/voice");
            assert_eq!(
                urls.chat_completions,
                "https://api.dosorobotics.com/voice/v1/chat/completions"
            );
            assert_eq!(urls.healthz, "https://api.dosorobotics.com/voice/healthz");
        }
        let gemini = normalize_gateway_urls(
            "https://generativelanguage.googleapis.com/v1beta/openai/",
        )
        .unwrap();
        assert_eq!(
            gemini.chat_completions,
            "https://generativelanguage.googleapis.com/v1beta/openai/chat/completions"
        );
        let gemini_full = normalize_gateway_urls(
            "https://generativelanguage.googleapis.com/v1beta/openai/chat/completions",
        )
        .unwrap();
        assert_eq!(gemini_full.chat_completions, gemini.chat_completions);
    }

    #[test]
    fn parses_proxy_and_matches_no_proxy() {
        assert_eq!(
            parse_proxy_url("127.0.0.1:7890").unwrap().authority,
            "127.0.0.1:7890"
        );
        assert_eq!(
            parse_proxy_url("http://127.0.0.1:7890").unwrap().authority,
            "127.0.0.1:7890"
        );
        assert!(parse_proxy_url("socks5://127.0.0.1:1080").is_none());
        assert!(is_local_host("127.0.0.1"));
        assert!(is_local_host("localhost"));
        assert!(host_matches_no_proxy("api.internal.local", ".local,example.com"));
        assert!(!host_matches_no_proxy("nominatim.openstreetmap.org", ".local,example.com"));
    }

    #[tokio::test]
    async fn connect_tunnel_handles_200_and_407() {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let proxy = HttpEndpoint::parse(&format!("http://{addr}")).unwrap();

        let srv = tokio::spawn(async move {
            // First connection: accept CONNECT with 200.
            let (sock, _) = listener.accept().await.unwrap();
            let mut buf = [0u8; 256];
            sock.readable().await.unwrap();
            let _ = sock.try_read(&mut buf);
            let ok_resp = b"HTTP/1.1 200 Connection Established\r\n\r\n";
            sock.writable().await.unwrap();
            let _ = sock.try_write(ok_resp);

            // Second connection: reject CONNECT with 407.
            let (sock2, _) = listener.accept().await.unwrap();
            sock2.readable().await.unwrap();
            let _ = sock2.try_read(&mut buf);
            let err_resp = b"HTTP/1.1 407 Proxy Auth Required\r\n\r\n";
            sock2.writable().await.unwrap();
            let _ = sock2.try_write(err_resp);
        });

        let ok = establish_connect_tunnel(&proxy, "example.com:443").await;
        assert!(ok.is_ok());

        let err = establish_connect_tunnel(&proxy, "example.com:443")
            .await
            .unwrap_err();
        assert!(err.contains("407"));
        srv.await.unwrap();
    }
}
