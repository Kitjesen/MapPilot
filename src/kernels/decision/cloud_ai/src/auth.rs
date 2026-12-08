//! Pure-Rust Ed25519 challenge signing & short-lived `doso1.*` token cache.
//!
//! Matches the Supabase `voice-token` Ed25519 challenge verifier and `doso-voice-gateway`
//! HMAC token payload format bit-for-bit, with zero external `openssl` subprocesses.

use std::path::{Path, PathBuf};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use base64::engine::general_purpose::{STANDARD as B64_STD, URL_SAFE_NO_PAD as B64_URL};
use base64::Engine;
use bytes::Bytes;
use http::header::{self, HeaderName, HeaderValue};
use http::Method;
use parking_lot::Mutex;
use ring::rand::{SecureRandom, SystemRandom};
use ring::signature::Ed25519KeyPair;
use serde_json::{json, Value};
use tracing::warn;

use crate::http_client::{send_buffered, HttpEndpoint};

const DEFAULT_SIGNING_KEY_CANDIDATES: &[&str] = &[
    "/etc/doso/device-signing-key.pem",
    "/etc/doso/robot-cloud/device.key",
];

fn env_first(names: &[&str]) -> Option<String> {
    for &name in names {
        if let Ok(val) = std::env::var(name) {
            let trimmed = val.trim();
            if !trimmed.is_empty() {
                return Some(trimmed.to_owned());
            }
        }
    }
    None
}

fn default_device_id() -> String {
    if let Some(id) = env_first(&["DOSO_DEVICE_ID", "DOSO_ROBOT_ID", "ASKME_DEVICE_ID"]) {
        return id;
    }
    std::env::var("HOSTNAME")
        .or_else(|_| std::env::var("COMPUTERNAME"))
        .ok()
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "lingtu-robot".to_owned())
}

#[derive(Debug, Clone)]
pub struct DosoAuthConfig {
    pub device_id: String,
    pub static_token: Option<String>,
    pub token_url: Option<String>,
    pub token_apikey: Option<String>,
    pub signing_key_path: Option<PathBuf>,
}

impl DosoAuthConfig {
    pub fn from_env() -> Self {
        Self {
            device_id: default_device_id(),
            static_token: env_first(&["DOSO_VOICE_GATEWAY_TOKEN", "DOSO_DEVICE_TOKEN"]),
            token_url: env_first(&["DOSO_VOICE_TOKEN_URL"]),
            token_apikey: env_first(&["DOSO_VOICE_TOKEN_APIKEY", "SUPABASE_ANON_KEY"]),
            signing_key_path: env_first(&[
                "DOSO_DEVICE_SIGNING_KEY_PATH",
                "DOSO_VOICE_SIGNING_KEY_PATH",
            ])
            .map(PathBuf::from),
        }
    }

    pub fn has_credentials(&self) -> bool {
        self.static_token
            .as_deref()
            .is_some_and(|s| !s.trim().is_empty())
            || self
                .token_url
                .as_deref()
                .is_some_and(|s| !s.trim().is_empty())
    }

    fn resolve_signing_key_path(&self) -> Option<PathBuf> {
        if let Some(ref p) = self.signing_key_path {
            return Some(p.clone());
        }
        for &cand in DEFAULT_SIGNING_KEY_CANDIDATES {
            let p = Path::new(cand);
            if p.is_file() {
                return Some(p.to_path_buf());
            }
        }
        None
    }
}

/// Canonical sorted-key JSON matching Supabase `voice-token` Ed25519 challenge verifier.
pub fn canonical_challenge_json(device_id: &str, ts_ms: i64, nonce: &str) -> String {
    // Serde json! macro uses BTreeMap by default (or we emit deterministic sorted keys explicitly).
    let d = serde_json::to_string(device_id).expect("string json");
    let n = serde_json::to_string(nonce).expect("string json");
    format!(r#"{{"device_id":{d},"nonce":{n},"ts_ms":{ts_ms}}}"#)
}

/// Extract Unix expiry timestamp (`exp`) from a `doso1.<b64url(json)>.<sig>` token.
pub fn decode_signed_token_exp(token: &str) -> f64 {
    let raw = token.trim();
    if !raw.starts_with("doso1.") {
        return 0.0;
    }
    let mut parts = raw.split('.');
    let _prefix = parts.next();
    let Some(payload_b64) = parts.next() else {
        return 0.0;
    };
    let Some(_sig) = parts.next() else {
        return 0.0;
    };
    if parts.next().is_some() {
        return 0.0;
    }
    let Ok(bytes) = B64_URL.decode(payload_b64.trim_end_matches('=')) else {
        return 0.0;
    };
    let Ok(val) = serde_json::from_slice::<Value>(&bytes) else {
        return 0.0;
    };
    val.get("exp").and_then(Value::as_f64).unwrap_or(0.0)
}

/// Decode a PKCS#8 PEM private key and sign `payload` with Ed25519 (`ring`),
/// returning an unpadded base64url signature string.
pub fn sign_ed25519_pkcs8_pem(pem_bytes: &[u8], payload: &[u8]) -> Result<String, String> {
    let pem_str = std::str::from_utf8(pem_bytes).map_err(|_| "signing key PEM is not UTF-8")?;
    let mut b64_lines = String::new();
    let mut in_block = false;
    for line in pem_str.lines() {
        let trimmed = line.trim();
        if trimmed.starts_with("-----BEGIN") && trimmed.ends_with("PRIVATE KEY-----") {
            in_block = true;
            continue;
        }
        if trimmed.starts_with("-----END") && trimmed.ends_with("PRIVATE KEY-----") {
            break;
        }
        if in_block {
            b64_lines.push_str(trimmed);
        }
    }
    if b64_lines.is_empty() {
        return Err("signing key PEM missing PRIVATE KEY block".to_owned());
    }
    let der = B64_STD
        .decode(b64_lines.as_bytes())
        .map_err(|e| format!("signing key PEM base64 decode failed: {e}"))?;
    let keypair = Ed25519KeyPair::from_pkcs8_maybe_unchecked(&der)
        .map_err(|e| format!("invalid Ed25519 PKCS#8 private key: {e}"))?;
    let sig = keypair.sign(payload);
    Ok(B64_URL.encode(sig.as_ref()))
}

fn unix_now_s() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs_f64()
}

fn random_hex_nonce() -> String {
    let rng = SystemRandom::new();
    let mut buf = [0u8; 12];
    if rng.fill(&mut buf).is_err() {
        let u = uuid::Uuid::new_v4();
        return u.simple().to_string()[..24].to_owned();
    }
    let mut out = String::with_capacity(24);
    for b in buf {
        out.push_str(&format!("{b:02x}"));
    }
    out
}

#[derive(Default)]
struct CachedTokenState {
    token: String,
    issued_at: f64,
    expires_at: f64,
    fail_until: f64,
    clock_offset_ms: i64,
}

/// Thread-safe short-lived `doso1.*` token cache with Ed25519 exchange & clock-skew sync.
pub struct GatewayTokenCache {
    auth: DosoAuthConfig,
    state: Mutex<CachedTokenState>,
}

impl GatewayTokenCache {
    pub fn new(auth: DosoAuthConfig) -> Self {
        Self {
            auth,
            state: Mutex::new(CachedTokenState::default()),
        }
    }

    pub fn device_id(&self) -> &str {
        &self.auth.device_id
    }

    pub fn has_credentials(&self) -> bool {
        self.auth.has_credentials()
    }

    pub fn clear(&self) {
        *self.state.lock() = CachedTokenState::default();
    }

    pub async fn get_token(&self, timeout: Duration) -> Result<String, String> {
        if let Some(ref tok) = self.auth.static_token {
            let cleaned = tok.trim();
            if !cleaned.is_empty() {
                return Ok(cleaned.to_owned());
            }
        }

        let Some(ref token_url) = self.auth.token_url else {
            return Err(
                "no DOSO gateway token available (set DOSO_VOICE_GATEWAY_TOKEN or DOSO_VOICE_TOKEN_URL)"
                    .to_owned(),
            );
        };

        let now = unix_now_s();
        {
            let guard = self.state.lock();
            if !guard.token.is_empty() && guard.expires_at > now + 30.0 {
                let ttl = (guard.expires_at - guard.issued_at).max(60.0);
                if (now - guard.issued_at) < ttl * 0.75 {
                    return Ok(guard.token.clone());
                }
            }
            if now < guard.fail_until {
                if !guard.token.is_empty() && guard.expires_at > now + 5.0 {
                    return Ok(guard.token.clone());
                }
                return Err("DOSO token exchange in cooldown after recent failure".to_owned());
            }
        }

        match self.exchange_token(token_url, timeout).await {
            Ok((fresh, exp)) => {
                let mut guard = self.state.lock();
                guard.token = fresh.clone();
                guard.issued_at = now;
                guard.expires_at = if exp > now { exp } else { now + 3600.0 };
                guard.fail_until = 0.0;
                Ok(fresh)
            }
            Err(err) => {
                let mut guard = self.state.lock();
                guard.fail_until = now + 10.0;
                if !guard.token.is_empty() && guard.expires_at > now + 5.0 {
                    Ok(guard.token.clone())
                } else {
                    Err(err)
                }
            }
        }
    }

    async fn exchange_token(
        &self,
        token_url: &str,
        timeout: Duration,
    ) -> Result<(String, f64), String> {
        let endpoint = HttpEndpoint::parse(token_url)?;
        let key_bytes = match self.auth.resolve_signing_key_path() {
            Some(path) => Some(
                tokio::fs::read(&path)
                    .await
                    .map_err(|e| format!("failed to read Ed25519 signing key {:?}: {e}", path))?,
            ),
            None => None,
        };

        for attempt in 0..2 {
            let offset_ms = self.state.lock().clock_offset_ms;
            let ts_ms = (unix_now_s() * 1000.0) as i64 + offset_ms;
            let nonce = random_hex_nonce();
            let mut body_obj = json!({
                "device_id": self.auth.device_id,
                "ts_ms": ts_ms,
                "nonce": nonce,
            });
            if let Some(ref pem) = key_bytes {
                let canonical = canonical_challenge_json(&self.auth.device_id, ts_ms, &nonce);
                let sig = sign_ed25519_pkcs8_pem(pem, canonical.as_bytes())?;
                body_obj["signature"] = Value::String(sig);
            }
            let payload = Bytes::from(
                serde_json::to_vec(&body_obj).map_err(|e| format!("json_encode_error:{e}"))?,
            );

            let mut headers = vec![
                (
                    header::CONTENT_TYPE,
                    HeaderValue::from_static("application/json"),
                ),
                (
                    HeaderName::from_static("x-device-id"),
                    HeaderValue::from_str(&self.auth.device_id)
                        .map_err(|_| "invalid device_id header")?,
                ),
            ];
            if let Some(ref apikey) = self.auth.token_apikey {
                if let Ok(v) = HeaderValue::from_str(apikey) {
                    headers.push((HeaderName::from_static("apikey"), v));
                }
                if let Ok(v) = HeaderValue::from_str(&format!("Bearer {apikey}")) {
                    headers.push((header::AUTHORIZATION, v));
                }
            }

            let resp = send_buffered(&endpoint, Method::POST, "", &headers, payload, timeout).await?;

            if resp.status == http::StatusCode::UNAUTHORIZED && attempt == 0 {
                if let Some(date_hdr) = resp.headers.get(header::DATE).and_then(|v| v.to_str().ok())
                {
                    if let Ok(dt) = chrono::DateTime::parse_from_rfc2822(date_hdr) {
                        let server_ts = dt.timestamp() as f64;
                        let skew_ms = ((server_ts - unix_now_s()) * 1000.0) as i64;
                        if skew_ms.abs() > 30_000 {
                            warn!(
                                skew_ms,
                                "doso token exchange detected RTC clock skew; calibrating and retrying"
                            );
                            self.state.lock().clock_offset_ms = skew_ms;
                            continue;
                        }
                    }
                }
            }

            if resp.status.is_success() {
                let data: Value = serde_json::from_slice(&resp.body)
                    .map_err(|e| format!("token response invalid JSON: {e}"))?;
                let tok = data
                    .get("token")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .unwrap_or("");
                if !tok.is_empty() {
                    let exp = data
                        .get("expires_at")
                        .and_then(Value::as_f64)
                        .filter(|v| *v > 0.0)
                        .unwrap_or_else(|| decode_signed_token_exp(tok));
                    return Ok((tok.to_owned(), exp));
                }
            }
            return Err(format!(
                "DOSO token exchange failed: HTTP {}",
                resp.status.as_u16()
            ));
        }

        Err("DOSO token exchange failed after clock-skew retry".to_owned())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use axum::http::StatusCode;
    use axum::response::IntoResponse;
    use axum::routing::post;
    use axum::{Json, Router};
    use ring::signature::{KeyPair, UnparsedPublicKey, ED25519};
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::sync::Arc;
    use tokio::net::TcpListener;

    fn generate_ed25519_pem() -> (Vec<u8>, Vec<u8>) {
        let rng = SystemRandom::new();
        let pkcs8 = Ed25519KeyPair::generate_pkcs8(&rng).unwrap();
        let kp = Ed25519KeyPair::from_pkcs8(pkcs8.as_ref()).unwrap();
        let pub_bytes = kp.public_key().as_ref().to_vec();
        let b64 = B64_STD.encode(pkcs8.as_ref());
        let pem = format!("-----BEGIN PRIVATE KEY-----\n{b64}\n-----END PRIVATE KEY-----\n");
        (pem.into_bytes(), pub_bytes)
    }

    #[test]
    fn canonical_json_and_ed25519_pem_sign_verify() {
        let (pem, pub_bytes) = generate_ed25519_pem();
        let msg = canonical_challenge_json("dog-001", 1_796_480_000_000, "abc123");
        assert_eq!(
            msg,
            r#"{"device_id":"dog-001","nonce":"abc123","ts_ms":1796480000000}"#
        );
        let sig_b64 = sign_ed25519_pkcs8_pem(&pem, msg.as_bytes()).unwrap();
        let sig_bytes = B64_URL.decode(&sig_b64).unwrap();
        UnparsedPublicKey::new(&ED25519, &pub_bytes)
            .verify(msg.as_bytes(), &sig_bytes)
            .expect("Ed25519 signature must verify");
    }

    #[test]
    fn decodes_doso1_exp() {
        let payload = B64_URL.encode(br#"{"did":"dog-1","exp":1899999999}"#);
        let tok = format!("doso1.{payload}.fakesig");
        assert_eq!(decode_signed_token_exp(&tok), 1_899_999_999.0);
        assert_eq!(decode_signed_token_exp("plain-token"), 0.0);
    }

    #[tokio::test]
    async fn token_exchange_signs_ed25519_and_recovers_from_clock_skew() {
        let (pem, pub_bytes) = generate_ed25519_pem();
        let dir = std::env::temp_dir().join(format!("cloud-ai-auth-{}", uuid::Uuid::new_v4()));
        std::fs::create_dir_all(&dir).unwrap();
        let key_path = dir.join("device.pem");
        std::fs::write(&key_path, &pem).unwrap();

        let attempts = Arc::new(AtomicUsize::new(0));
        let attempts_bg = Arc::clone(&attempts);
        let pub_bg = pub_bytes.clone();
        // Pretend server clock is 120 seconds ahead of local clock so first attempt triggers skew calibration.
        let future_dt = chrono::Utc::now() + chrono::Duration::seconds(120);
        let future_rfc2822 = future_dt.to_rfc2822();

        let app = Router::new().route(
            "/voice-token",
            post(move |Json(body): Json<Value>| {
                let attempts = Arc::clone(&attempts_bg);
                let pub_key = pub_bg.clone();
                let date_hdr = future_rfc2822.clone();
                async move {
                    let n = attempts.fetch_add(1, Ordering::SeqCst);
                    let dev = body["device_id"].as_str().unwrap();
                    let ts_ms = body["ts_ms"].as_i64().unwrap();
                    let nonce = body["nonce"].as_str().unwrap();
                    let sig_b64 = body["signature"].as_str().unwrap();
                    let canonical = canonical_challenge_json(dev, ts_ms, nonce);
                    let sig = B64_URL.decode(sig_b64).unwrap();
                    UnparsedPublicKey::new(&ED25519, &pub_key)
                        .verify(canonical.as_bytes(), &sig)
                        .expect("signature must verify on every attempt");
                    if n == 0 {
                        return (
                            StatusCode::UNAUTHORIZED,
                            [(header::DATE, date_hdr)],
                            Json(json!({"error": "clock_skew"})),
                        )
                            .into_response();
                    }
                    let exp = (unix_now_s() as u64) + 3600;
                    let payload = B64_URL.encode(format!(r#"{{"did":"{dev}","exp":{exp}}}"#));
                    (
                        StatusCode::OK,
                        Json(json!({"token": format!("doso1.{payload}.sig")})),
                    )
                        .into_response()
                }
            }),
        );

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        tokio::spawn(async move { axum::serve(listener, app).await.unwrap() });

        let cache = GatewayTokenCache::new(DosoAuthConfig {
            device_id: "thunder-001".to_owned(),
            static_token: None,
            token_url: Some(format!("http://{addr}/voice-token")),
            token_apikey: Some("anon-key".to_owned()),
            signing_key_path: Some(key_path),
        });

        let tok = cache.get_token(Duration::from_secs(5)).await.unwrap();
        assert!(tok.starts_with("doso1."));
        assert_eq!(attempts.load(Ordering::SeqCst), 2);
        // Second call hits cache without another HTTP exchange.
        let tok2 = cache.get_token(Duration::from_secs(5)).await.unwrap();
        assert_eq!(tok, tok2);
        assert_eq!(attempts.load(Ordering::SeqCst), 2);

        let _ = std::fs::remove_dir_all(&dir);
    }
}
