use anyhow::{ensure, Context, Result};
use bytes::Bytes;
use http::{header, Request, Uri};
use http_body_util::{BodyExt, Full};
use hyper::client::conn::http1;
use hyper_util::rt::TokioIo;
use serde_json::Value;
use std::time::Duration;
use tokio::net::TcpStream;

pub struct Gateway {
    uri: Uri,
    key: Option<String>,
}

impl Gateway {
    pub fn new(url: &str) -> Result<Self> {
        let uri: Uri = url.trim_end_matches('/').parse()?;
        ensure!(
            uri.scheme_str() == Some("http") && uri.host().is_some(),
            "Gateway requires an http:// URL"
        );
        Ok(Self {
            uri,
            key: match std::env::var("LINGTU_API_KEY").ok() {
                Some(key) => Some(key),
                None => super::args::env_file(
                    &std::env::var_os("LINGTU_GATEWAY_ENV_FILE").map_or_else(
                        || std::path::PathBuf::from("/etc/lingtu/gateway.env"),
                        Into::into,
                    ),
                    "LINGTU_API_KEY",
                )?,
            },
        })
    }

    pub fn local(&self) -> bool {
        matches!(self.uri.host(), Some("127.0.0.1" | "[::1]" | "localhost"))
    }

    pub async fn call(&self, path: &str, body: Option<Value>, seconds: u64) -> Result<Value> {
        tokio::time::timeout(Duration::from_secs(seconds), self.request(path, body))
            .await
            .with_context(|| format!("Gateway timed out on {path}"))?
    }

    async fn request(&self, path: &str, body: Option<Value>) -> Result<Value> {
        let host = self.uri.host().unwrap().trim_matches(['[', ']']);
        let stream = TcpStream::connect((host, self.uri.port_u16().unwrap_or(80)))
            .await
            .with_context(|| format!("Gateway unreachable at {}", self.uri))?;
        let (mut client, conn) = http1::handshake(TokioIo::new(stream)).await?;
        tokio::spawn(conn);
        let path = format!("{}/api/v1/{path}", self.uri.path().trim_end_matches('/'));
        let mut req = Request::builder()
            .method(if body.is_some() { "POST" } else { "GET" })
            .uri(path)
            .header(header::HOST, self.uri.authority().unwrap().as_str());
        if let Some(key) = &self.key {
            req = req.header("X-API-Key", key.trim());
        }
        let bytes = if let Some(v) = body {
            req = req.header(header::CONTENT_TYPE, "application/json");
            Bytes::from(serde_json::to_vec(&v)?)
        } else {
            Bytes::new()
        };
        let res = client.send_request(req.body(Full::new(bytes))?).await?;
        let status = res.status();
        let raw = res.into_body().collect().await?.to_bytes();
        let value = serde_json::from_slice::<Value>(&raw);
        ensure!(
            status.is_success(),
            "HTTP {status}: {}",
            value
                .as_ref()
                .ok()
                .and_then(|v| v["message"].as_str().or(v["error"].as_str()))
                .map(str::to_owned)
                .unwrap_or_else(|| String::from_utf8_lossy(&raw).into_owned())
        );
        let value = value.context("invalid Gateway JSON")?;
        ensure!(value.is_object(), "Gateway returned a non-object");
        ensure!(value["ok"] != false, "Gateway rejected request: {value}");
        Ok(value)
    }
}
