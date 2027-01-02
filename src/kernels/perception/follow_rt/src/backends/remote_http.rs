//! HTTP/1.1 keep-alive clients (`hyper`) for the shared remote vision service and OpenAI/HTTP VLM endpoints.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, OnceLock};
use std::time::Duration;

use base64::engine::general_purpose::STANDARD as BASE64_STANDARD;
use base64::Engine;
use http::{header, uri::Scheme, Method, Request, Uri};
use http_body_util::{BodyExt, Full, Limited};
use hyper::body::Bytes;
use hyper::client::conn::http1;
use hyper_util::rt::TokioIo;
use lingtu_follow_core::codec::encode_bgr_jpeg;
use lingtu_follow_core::{Detection2D, ImageBgr};
use rustls::RootCertStore;
use rustls_pki_types::ServerName;
use serde_json::{json, Value};
use tokio::net::TcpStream;
use tokio_rustls::TlsConnector;

use super::{parse_vlm_text, AppearanceBackend, BoxFuture, DetectorBackend, VlmBackend};

const MAX_HTTP_RESPONSE_BYTES: usize = 16 * 1024 * 1024;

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

#[derive(Debug, Clone)]
pub(crate) struct HttpEndpoint {
    pub(crate) is_https: bool,
    pub(crate) host: String,
    pub(crate) port: u16,
    pub(crate) authority: String,
    base_path: String,
    query: Option<String>,
}

impl HttpEndpoint {
    pub(crate) fn parse(raw: &str) -> Result<Self, String> {
        let uri: Uri = raw
            .trim()
            .parse()
            .map_err(|e| format!("invalid endpoint URL: {e}"))?;
        let is_https = match uri.scheme() {
            Some(s) if s == &Scheme::HTTP => false,
            Some(s) if s == &Scheme::HTTPS => true,
            _ => return Err("endpoint URL requires http:// or https://".to_owned()),
        };
        let authority = uri.authority().ok_or("endpoint URL missing host")?;
        let host = authority.host().to_owned();
        let default_port = if is_https { 443 } else { 80 };
        let port = if authority.as_str() == host {
            default_port
        } else {
            authority.port_u16().ok_or("invalid endpoint port")?
        };
        Ok(Self {
            is_https,
            authority: format!("{host}:{port}"),
            host,
            port,
            base_path: uri.path().trim_end_matches('/').to_owned(),
            query: uri.query().map(str::to_owned),
        })
    }

    fn host_header(&self) -> String {
        let default_port = if self.is_https { 443 } else { 80 };
        if self.port == default_port {
            self.host.clone()
        } else {
            self.authority.clone()
        }
    }

    pub(crate) fn join_path(&self, path: &str) -> String {
        let mut result = self.base_path.clone();
        let suffix = path.trim_start_matches('/');
        if !suffix.is_empty() || result.is_empty() {
            result.push('/');
            result.push_str(suffix);
        }
        if let Some(query) = &self.query {
            result.push('?');
            result.push_str(query);
        }
        result
    }
}

async fn connect_http1(
    endpoint: &HttpEndpoint,
) -> Result<http1::SendRequest<Full<Bytes>>, String> {
    let stream = TcpStream::connect(&endpoint.authority)
        .await
        .map_err(|e| format!("http_connect_failed:{}:{e}", endpoint.authority))?;
    let _ = stream.set_nodelay(true);
    if endpoint.is_https {
        let sni_host = endpoint.host.trim_matches(['[', ']']).to_owned();
        let server_name =
            ServerName::try_from(sni_host).map_err(|e| format!("tls_server_name_failed:{e}"))?;
        let tls_stream = TlsConnector::from(tls_client_config())
            .connect(server_name, stream)
            .await
            .map_err(|e| format!("tls_handshake_failed:{}:{e}", endpoint.authority))?;
        let (sender, conn) = http1::handshake(TokioIo::new(tls_stream))
            .await
            .map_err(|e| format!("http_handshake_failed:{e}"))?;
        tokio::spawn(async move {
            let _ = conn.await;
        });
        Ok(sender)
    } else {
        let (sender, conn) = http1::handshake(TokioIo::new(stream))
            .await
            .map_err(|e| format!("http_handshake_failed:{e}"))?;
        tokio::spawn(async move {
            let _ = conn.await;
        });
        Ok(sender)
    }
}

struct KeepAliveClient {
    endpoint: HttpEndpoint,
    conn: tokio::sync::Mutex<Option<http1::SendRequest<Full<Bytes>>>>,
}

impl KeepAliveClient {
    fn new(endpoint: HttpEndpoint) -> Self {
        Self {
            endpoint,
            conn: tokio::sync::Mutex::new(None),
        }
    }

    fn build_request(
        &self,
        method: Method,
        target_path: &str,
        payload: Bytes,
        bearer: Option<&str>,
    ) -> Result<Request<Full<Bytes>>, String> {
        let mut builder = Request::builder()
            .method(method)
            .uri(target_path)
            .header(header::HOST, self.endpoint.host_header())
            .header(header::CONTENT_TYPE, "application/json");
        if let Some(tok) = bearer.filter(|t| !t.trim().is_empty()) {
            builder = builder.header(header::AUTHORIZATION, format!("Bearer {tok}"));
        }
        builder
            .body(Full::new(payload))
            .map_err(|e| format!("http_request_build_failed:{e}"))
    }

    async fn send_json(
        &self,
        method: Method,
        path: &str,
        body: Option<&Value>,
        bearer_token: Option<&str>,
        timeout: Duration,
    ) -> Result<Value, String> {
        let payload = match body {
            Some(v) => Bytes::from(
                serde_json::to_vec(v).map_err(|e| format!("json_encode_error:{e}"))?,
            ),
            None => Bytes::new(),
        };
        self.send_json_bytes(method, path, payload, bearer_token, timeout)
            .await
    }

    async fn send_json_bytes(
        &self,
        method: Method,
        path: &str,
        payload: Bytes,
        bearer_token: Option<&str>,
        timeout: Duration,
    ) -> Result<Value, String> {
        let target_path = self.endpoint.join_path(path);
        let timeout_path = target_path.clone();
        tokio::time::timeout(timeout, async {
            let mut guard = self.conn.lock().await;
            // Remove pooled sender before I/O so timeout cancellation never leaves a broken socket.
            let mut attempt_reused = false;
            let mut sender = match guard.take() {
                Some(mut s) if !s.is_closed() => {
                    if s.ready().await.is_ok() {
                        attempt_reused = true;
                        s
                    } else {
                        connect_http1(&self.endpoint).await?
                    }
                }
                _ => connect_http1(&self.endpoint).await?,
            };

            let req = self.build_request(
                method.clone(),
                &target_path,
                payload.clone(),
                bearer_token,
            )?;
            let resp = match sender.send_request(req).await {
                Ok(r) => r,
                Err(_) if attempt_reused => {
                    // Server closed the idle keep-alive socket; reconnect once and retry.
                    let mut fresh = connect_http1(&self.endpoint).await?;
                    fresh
                        .ready()
                        .await
                        .map_err(|e| format!("http_send_failed:{e}"))?;
                    let retry_req =
                        self.build_request(method, &target_path, payload, bearer_token)?;
                    let r = fresh
                        .send_request(retry_req)
                        .await
                        .map_err(|e| format!("http_send_failed:{e}"))?;
                    sender = fresh;
                    r
                }
                Err(err) => return Err(format!("http_send_failed:{err}")),
            };

            let status = resp.status();
            let peer_close = resp
                .headers()
                .get(header::CONNECTION)
                .and_then(|v| v.to_str().ok())
                .is_some_and(|v| v.eq_ignore_ascii_case("close"));
            let bytes = Limited::new(resp.into_body(), MAX_HTTP_RESPONSE_BYTES)
                .collect()
                .await
                .map_err(|e| format!("http_body_read_failed:{e}"))?
                .to_bytes();

            if !peer_close && !sender.is_closed() {
                *guard = Some(sender);
            }
            drop(guard);

            let text =
                std::str::from_utf8(&bytes).map_err(|e| format!("http_utf8_failed:{e}"))?;
            if !status.is_success() {
                return Err(format!("http_status_{}:{text}", status.as_u16()));
            }
            serde_json::from_str::<Value>(text)
                .map_err(|e| format!("http_json_decode_failed:{e}"))
        })
        .await
        .map_err(|_| format!("http_timeout:{timeout_path}"))?
    }
}

fn jpeg_b64(bgr: &ImageBgr) -> Result<String, String> {
    let jpg = encode_bgr_jpeg(&bgr.data, bgr.width, bgr.height, 80)?;
    Ok(BASE64_STANDARD.encode(&jpg))
}

async fn encode_image_b64_blocking_arc(bgr: Arc<ImageBgr>) -> Result<String, String> {
    tokio::task::spawn_blocking(move || jpeg_b64(&bgr))
        .await
        .map_err(|e| format!("jpeg_encode_join_error:{e}"))?
}

async fn encode_crops_b64_blocking(crops: &[ImageBgr]) -> Result<Vec<String>, String> {
    let owned = crops.to_vec();
    tokio::task::spawn_blocking(move || {
        let mut images = Vec::with_capacity(owned.len());
        for crop in &owned {
            images.push(jpeg_b64(crop)?);
        }
        Ok(images)
    })
    .await
    .map_err(|e| format!("jpeg_encode_join_error:{e}"))?
}

fn parse_feature_rows(resp: &Value) -> Result<Vec<Vec<f32>>, String> {
    let rows = resp
        .get("features")
        .and_then(Value::as_array)
        .ok_or_else(|| "remote_vision_invalid_features".to_owned())?;
    let mut out = Vec::with_capacity(rows.len());
    for row in rows {
        let arr = row
            .as_array()
            .ok_or_else(|| "remote_vision_invalid_feature".to_owned())?;
        if arr.is_empty() {
            return Err("remote_vision_invalid_feature".to_owned());
        }
        let mut vec = Vec::with_capacity(arr.len());
        for v in arr {
            let f = v
                .as_f64()
                .ok_or_else(|| "remote_vision_invalid_feature".to_owned())? as f32;
            if !f.is_finite() {
                return Err("remote_vision_invalid_feature".to_owned());
            }
            vec.push(f);
        }
        out.push(vec);
    }
    Ok(out)
}

fn parse_optional_dino_feature(row: &Value) -> Option<Vec<f32>> {
    let arr = row.get("dino_feature").and_then(Value::as_array)?;
    if arr.is_empty() {
        return None;
    }
    let mut vec = Vec::with_capacity(arr.len());
    for v in arr {
        let f = v.as_f64()? as f32;
        if !f.is_finite() {
            return None;
        }
        vec.push(f);
    }
    Some(vec)
}

/// Shared remote HTTP vision client (`/health`, `/observe`, `/embed`) for S100P BPU / sidecar.
pub struct RemoteVisionBackend {
    client: KeepAliveClient,
    timeout: Duration,
    ready: AtomicBool,
    internal_tracker: AtomicBool,
    has_dino: AtomicBool,
    has_clip: AtomicBool,
}

impl RemoteVisionBackend {
    pub fn new(server_url: &str, timeout: Duration) -> Result<Self, String> {
        Ok(Self {
            client: KeepAliveClient::new(HttpEndpoint::parse(server_url)?),
            timeout: timeout.max(Duration::from_millis(100)),
            ready: AtomicBool::new(false),
            internal_tracker: AtomicBool::new(true),
            has_dino: AtomicBool::new(false),
            has_clip: AtomicBool::new(false),
        })
    }

    pub fn set_capabilities(
        &self,
        ready: bool,
        has_dino: bool,
        has_clip: bool,
        internal_tracker: bool,
    ) {
        self.ready.store(ready, Ordering::Relaxed);
        self.has_dino.store(has_dino, Ordering::Relaxed);
        self.has_clip.store(has_clip, Ordering::Relaxed);
        self.internal_tracker
            .store(internal_tracker, Ordering::Relaxed);
    }

    pub async fn probe_health(&self) -> Result<Value, String> {
        let resp = self
            .client
            .send_json(Method::GET, "/health", None, None, self.timeout)
            .await?;
        let ready = resp.get("ready").and_then(Value::as_bool).unwrap_or(false);
        self.ready.store(ready, Ordering::Relaxed);
        let has_dino = resp
            .get("has_dino")
            .or_else(|| resp.pointer("/models/dino"))
            .and_then(Value::as_bool);
        if let Some(has_dino) = has_dino {
            self.has_dino.store(has_dino, Ordering::Relaxed);
        }
        let has_clip = resp
            .get("has_clip")
            .or_else(|| resp.pointer("/models/clip"))
            .and_then(Value::as_bool);
        if let Some(has_clip) = has_clip {
            self.has_clip.store(has_clip, Ordering::Relaxed);
        }
        if let Some(tracker) = resp.get("has_internal_tracker").and_then(Value::as_bool) {
            self.internal_tracker.store(tracker, Ordering::Relaxed);
        }
        Ok(resp)
    }
}

impl DetectorBackend for RemoteVisionBackend {
    fn ready(&self) -> bool {
        self.ready.load(Ordering::Relaxed)
    }

    fn has_internal_tracker(&self) -> bool {
        self.internal_tracker.load(Ordering::Relaxed)
    }

    fn detect<'a>(
        &'a self,
        bgr: &'a ImageBgr,
        prompt: &'a str,
        confidence: f32,
        source_ts: f64,
        stream_id: &'a str,
        source_generation: u64,
    ) -> BoxFuture<'a, Result<Vec<Detection2D>, String>> {
        self.detect_arc(
            Arc::new(bgr.clone()),
            prompt,
            confidence,
            source_ts,
            stream_id,
            source_generation,
        )
    }

    fn detect_arc<'a>(
        &'a self,
        bgr: Arc<ImageBgr>,
        prompt: &'a str,
        confidence: f32,
        source_ts: f64,
        stream_id: &'a str,
        source_generation: u64,
    ) -> BoxFuture<'a, Result<Vec<Detection2D>, String>> {
        Box::pin(async move {
            let img_b64 = encode_image_b64_blocking_arc(bgr).await?;
            let mut payload = json!({
                "image_b64": img_b64,
                "prompt": prompt,
                "confidence": confidence,
                "source_ts": source_ts,
            });
            if (!stream_id.is_empty() && stream_id != "default") || source_generation != 0 {
                payload["stream_id"] = json!(stream_id);
                payload["source_generation"] = json!(source_generation);
            }
            let resp = self
                .client
                .send_json(Method::POST, "/observe", Some(&payload), None, self.timeout)
                .await?;
            self.ready.store(true, Ordering::Relaxed);
            let rows = if let Some(arr) = resp.get("detections").and_then(Value::as_array) {
                arr
            } else if let Some(arr) = resp.as_array() {
                arr
            } else {
                return Err("remote_vision_invalid_detections".to_owned());
            };
            let mut out = Vec::with_capacity(rows.len());
            for row in rows {
                let Some(bbox_arr) = row.get("bbox_xyxy").and_then(Value::as_array) else {
                    return Err("remote_vision_invalid_detection".to_owned());
                };
                if bbox_arr.len() != 4 {
                    return Err("remote_vision_invalid_detection".to_owned());
                }
                let mut bbox = [0.0_f32; 4];
                for (i, v) in bbox_arr.iter().enumerate() {
                    let f = v
                        .as_f64()
                        .ok_or_else(|| "remote_vision_invalid_detection".to_owned())?
                        as f32;
                    if !f.is_finite() {
                        return Err("remote_vision_invalid_detection".to_owned());
                    }
                    bbox[i] = f;
                }
                let score = row.get("score").and_then(Value::as_f64).unwrap_or(0.0) as f32;
                if !score.is_finite() {
                    return Err("remote_vision_invalid_detection".to_owned());
                }
                let label = row
                    .get("label")
                    .and_then(Value::as_str)
                    .unwrap_or("person")
                    .to_owned();
                let track_id = row.get("track_id").and_then(Value::as_i64);
                let dino_feature = parse_optional_dino_feature(row);
                out.push(Detection2D {
                    bbox,
                    score,
                    label,
                    class_id: row.get("class_id").and_then(Value::as_i64).unwrap_or(0) as i32,
                    track_id,
                    dino_feature,
                });
            }
            Ok(out)
        })
    }
}

impl AppearanceBackend for RemoteVisionBackend {
    fn has_dino(&self) -> bool {
        self.has_dino.load(Ordering::Relaxed)
    }

    fn has_clip(&self) -> bool {
        self.has_clip.load(Ordering::Relaxed)
    }

    fn encode_dino<'a>(
        &'a self,
        crops_bgr: &'a [ImageBgr],
    ) -> BoxFuture<'a, Result<Vec<Vec<f32>>, String>> {
        Box::pin(async move {
            if crops_bgr.is_empty() {
                return Ok(Vec::new());
            }
            let images = encode_crops_b64_blocking(crops_bgr).await?;
            let payload = json!({
                "kind": "dino",
                "images": images,
                "texts": [],
            });
            let resp = self
                .client
                .send_json(Method::POST, "/embed", Some(&payload), None, self.timeout)
                .await?;
            let feats = parse_feature_rows(&resp)?;
            if feats.len() != crops_bgr.len() {
                return Err("remote_vision_feature_count_mismatch".to_owned());
            }
            Ok(feats)
        })
    }

    fn encode_clip_images<'a>(
        &'a self,
        crops_bgr: &'a [ImageBgr],
    ) -> BoxFuture<'a, Result<Vec<Vec<f32>>, String>> {
        Box::pin(async move {
            if crops_bgr.is_empty() {
                return Ok(Vec::new());
            }
            let images = encode_crops_b64_blocking(crops_bgr).await?;
            let payload = json!({
                "kind": "clip_image",
                "images": images,
                "texts": [],
            });
            let resp = self
                .client
                .send_json(Method::POST, "/embed", Some(&payload), None, self.timeout)
                .await?;
            let feats = parse_feature_rows(&resp)?;
            if feats.len() != crops_bgr.len() {
                return Err("remote_vision_feature_count_mismatch".to_owned());
            }
            Ok(feats)
        })
    }

    fn encode_clip_text<'a>(
        &'a self,
        texts: &'a [String],
    ) -> BoxFuture<'a, Result<Vec<Vec<f32>>, String>> {
        Box::pin(async move {
            if texts.is_empty() {
                return Ok(Vec::new());
            }
            let payload = json!({
                "kind": "clip_text",
                "images": [],
                "texts": texts,
            });
            let resp = self
                .client
                .send_json(Method::POST, "/embed", Some(&payload), None, self.timeout)
                .await?;
            let feats = parse_feature_rows(&resp)?;
            if feats.len() != texts.len() {
                return Err("remote_vision_feature_count_mismatch".to_owned());
            }
            Ok(feats)
        })
    }
}

/// Async VLM client speaking OpenAI `/v1/chat/completions` or sidecar `/chat`.
pub struct OpenAiVlmBackend {
    client: KeepAliveClient,
    model: String,
    api_key: Option<String>,
    timeout: Duration,
}

impl OpenAiVlmBackend {
    pub fn new(
        url: &str,
        model: impl Into<String>,
        api_key: Option<String>,
        timeout: Duration,
    ) -> Result<Self, String> {
        Ok(Self {
            client: KeepAliveClient::new(HttpEndpoint::parse(url)?),
            model: model.into(),
            api_key,
            timeout: timeout.max(Duration::from_millis(200)),
        })
    }
}

impl VlmBackend for OpenAiVlmBackend {
    fn is_available(&self) -> bool {
        true
    }

    fn chat<'a>(
        &'a self,
        messages: Value,
        temperature: f64,
    ) -> BoxFuture<'a, Result<String, String>> {
        Box::pin(async move {
            let base = self.client.endpoint.base_path.as_str();
            let (sub_path, payload) = if base.ends_with("/chat") {
                ("", json!({"messages": messages, "temperature": temperature}))
            } else if base.ends_with("/chat/completions") {
                (
                    "",
                    json!({
                        "model": self.model,
                        "messages": messages,
                        "temperature": temperature,
                    }),
                )
            } else if base.ends_with("/v1") || !self.model.trim().is_empty() {
                let p = if base.ends_with("/v1") {
                    "/chat/completions"
                } else {
                    "/v1/chat/completions"
                };
                (
                    p,
                    json!({
                        "model": self.model,
                        "messages": messages,
                        "temperature": temperature,
                    }),
                )
            } else {
                ("/chat", json!({"messages": messages, "temperature": temperature}))
            };

            let payload_bytes = tokio::task::spawn_blocking(move || {
                serde_json::to_vec(&payload).map_err(|e| format!("json_encode_error:{e}"))
            })
            .await
            .map_err(|e| format!("json_encode_join_error:{e}"))??;

            let resp = self
                .client
                .send_json_bytes(
                    Method::POST,
                    sub_path,
                    Bytes::from(payload_bytes),
                    self.api_key.as_deref(),
                    self.timeout,
                )
                .await?;

            parse_vlm_text(&resp)
        })
    }
}
