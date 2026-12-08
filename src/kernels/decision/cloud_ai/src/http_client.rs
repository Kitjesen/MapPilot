//! Minimal pure-Rust HTTP/1.1 + rustls HTTPS transport for DOSO Cloud AI Gateway.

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

/// Normalizes any gateway URL form:
/// - `https://api.dosorobotics.com/voice`
/// - `https://api.dosorobotics.com/voice/v1`
/// - `https://api.dosorobotics.com/voice/v1/chat/completions`
pub fn normalize_gateway_urls(raw: &str) -> Result<GatewayUrls, String> {
    let mut clean = raw.trim().trim_end_matches('/').to_owned();
    if clean.is_empty() {
        return Err("DOSO_VOICE_GATEWAY_URL is empty".to_owned());
    }
    if let Some(stripped) = clean.strip_suffix("/chat/completions") {
        clean = stripped.trim_end_matches('/').to_owned();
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

    let fut = async move {
        let stream = TcpStream::connect(&authority)
            .await
            .map_err(|e| format!("tcp_connect_failed({authority}):{e}"))?;
        let _ = stream.set_nodelay(true);
        if is_https {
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
        } else {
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
    }
}
