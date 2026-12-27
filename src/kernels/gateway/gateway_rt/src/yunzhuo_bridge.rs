//! Pure-Rust Yunzhuo RC obstacle-avoidance bridge matching
//! `src/gateway/services/yunzhuo_avoid_bridge.py` and `src/gateway/services/control_state.py`.
//!
//! In avoidance/autonomy modes (`teleop_avoid`, `map` with avoidance, `nav`, `explore`),
//! this bridge keeps Brainstem's TTL-guarded stick delegation active so physical Yunzhuo
//! sticks do not bypass `navd`, and forwards stick intent at 30 Hz as typed
//! `OperatorMotionSample` (`manual_mode=false`, `source_id="yunzhuo:rc"`) directly through
//! `GatewayState`'s pre-declared persistent Zenoh publishers.
//!
//! Switching to raw `teleop` or shutting down the gateway immediately disables delegation
//! so Brainstem restores direct manual RC control.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use bytes::Bytes;
use http::{header, Method, StatusCode};
use http_body_util::{BodyExt, Full, Limited};
use hyper::client::conn::http1;
use hyper_util::rt::TokioIo;
use lingtu_nav_client::client::now_unix_ns;
use lingtu_zenoh_bus::generated::enums;
use parking_lot::RwLock;
use serde::Serialize;
use serde_json::{json, Value};
use tokio::net::TcpStream;
use tokio::sync::{watch, Mutex as AsyncMutex, Notify};
use tokio::task::JoinHandle;

use crate::proxy::UpstreamTarget;
use crate::state::{GatewayConfig, GatewayState};

pub const SOURCE_ID: &str = "yunzhuo:rc";
pub const DEFAULT_ADMIN_URL: &str = "http://127.0.0.1:5054";
pub const DEFAULT_POLL_HZ: f64 = 30.0;
pub const DEFAULT_DELEGATION_TTL_MS: u32 = 1500;
pub const DEFAULT_HEARTBEAT_INTERVAL_S: f64 = 0.4;
pub const DEFAULT_REFUSED_RETRY_S: f64 = 1.0;
pub const DEFAULT_CENTER_RELEASE_S: f64 = 1.5;
pub const DELEGATION_DEGRADE_FAILURES: u32 = 3;
pub const COLD_BOOT_PROBE_INTERVAL_S: f64 = 1.0;
pub const COLD_BOOT_PROBE_MAX_ATTEMPTS: u32 = 30;

const MAX_BRAINSTEM_BODY_BYTES: usize = 256 * 1024;
const NON_BRAINSTEM_MODEL_TOKENS: &[&str] = &["go2", "b2", "unitree", "paxini", "tora"];

/// Returns `true` when `model` identifies a non-Brainstem platform (e.g. Unitree Go2/B2, Paxini).
pub fn is_non_brainstem_model(model: &str) -> bool {
    let lower = model.trim().to_ascii_lowercase();
    if lower.is_empty() {
        return false;
    }
    NON_BRAINSTEM_MODEL_TOKENS
        .iter()
        .any(|tok| lower.contains(tok))
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BridgeStartDecision {
    Start(String),
    ColdBootProbe(String),
    Disabled(&'static str),
}

fn env_bridge_disabled() -> bool {
    std::env::var("LINGTU_YUNZHUO_AVOID_BRIDGE")
        .ok()
        .map(|s| s.trim().to_ascii_lowercase())
        .is_some_and(|v| matches!(v.as_str(), "0" | "false" | "off" | "no"))
}

fn resolve_admin_token() -> Option<String> {
    for key in ["LINGTU_BRAINSTEM_ADMIN_TOKEN", "DOSO_POLICY_ADMIN_TOKEN"] {
        if let Ok(raw) = std::env::var(key) {
            let trimmed = raw.trim();
            if !trimmed.is_empty() {
                return Some(trimmed.to_owned());
            }
        }
    }
    None
}

/// Decides whether the Yunzhuo bridge should start, cold-boot probe, or stay disabled.
pub fn resolve_bridge_decision(cfg: &GatewayConfig) -> BridgeStartDecision {
    if env_bridge_disabled() {
        return BridgeStartDecision::Disabled("env_disabled");
    }
    if is_non_brainstem_model(&cfg.robot_model) {
        return BridgeStartDecision::Disabled("non_brainstem_model");
    }

    let explicit_url = cfg
        .brainstem_admin_url
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty() && *s != "-")
        .map(|s| s.trim_end_matches('/').to_owned());

    if cfg.no_zenoh {
        // Auto-disable in offline `--no-zenoh` mode unless a non-default explicit mock URL
        // was configured for testing.
        if let Some(url) = explicit_url {
            if url != DEFAULT_ADMIN_URL {
                return BridgeStartDecision::Start(url);
            }
        }
        return BridgeStartDecision::Disabled("no_zenoh");
    }

    if let Some(url) = explicit_url {
        return BridgeStartDecision::Start(url);
    }

    let lower_model = cfg.robot_model.trim().to_ascii_lowercase();
    if lower_model.contains("thunder") || lower_model.contains("doso") {
        return BridgeStartDecision::Start(DEFAULT_ADMIN_URL.to_owned());
    }

    BridgeStartDecision::ColdBootProbe(DEFAULT_ADMIN_URL.to_owned())
}

/// Returns `(want_delegation, mode_switching)` matching `yunzhuo_avoid_bridge.py`.
pub fn should_delegate_mode(state: &GatewayState) -> (bool, bool) {
    let st = state.mode_controller.current_status();
    if !st.synced {
        return (false, true);
    }
    let mode = st.mode.trim().to_ascii_lowercase();
    let switching = st.switching;
    let teleop_avoid = st.teleop_local_planner;
    if switching {
        let target = st
            .target_mode
            .as_deref()
            .unwrap_or("")
            .trim()
            .to_ascii_lowercase();
        if target == "teleop" {
            return (false, true);
        }
        return (mode != "teleop" && teleop_avoid, true);
    }
    (mode != "teleop" && teleop_avoid, false)
}

pub fn parse_finite(value: Option<&Value>) -> f64 {
    let Some(num) = value.and_then(|v| match v {
        Value::Number(n) => n.as_f64(),
        Value::String(s) => s.trim().parse::<f64>().ok(),
        _ => None,
    }) else {
        return 0.0;
    };
    if !num.is_finite() {
        return 0.0;
    }
    num
}

#[derive(Debug, Clone)]
pub struct YunzhuoBridgeConfig {
    pub poll_hz: f64,
    pub delegation_ttl_ms: u32,
    pub heartbeat_interval_s: f64,
    pub refused_retry_s: f64,
    pub center_release_s: f64,
    pub request_timeout_s: f64,
}

impl Default for YunzhuoBridgeConfig {
    fn default() -> Self {
        Self {
            poll_hz: DEFAULT_POLL_HZ,
            delegation_ttl_ms: DEFAULT_DELEGATION_TTL_MS,
            heartbeat_interval_s: DEFAULT_HEARTBEAT_INTERVAL_S,
            refused_retry_s: DEFAULT_REFUSED_RETRY_S,
            center_release_s: DEFAULT_CENTER_RELEASE_S,
            request_timeout_s: 0.25,
        }
    }
}

/// Snapshot exposed inside `/api/v1/safety`, `/api/v1/status`, and `/api/v1/mode`.
#[derive(Debug, Clone, Serialize)]
pub struct YunzhuoBridgeSnapshot {
    pub enabled: bool,
    pub available: bool,
    pub delegated: bool,
    pub delegation_degraded: bool,
    pub delegation_reason: String,
    pub active_profile: String,
    pub handstand_cmd: bool,
    pub claimed: bool,
    pub await_center_unlock: bool,
    pub remote_active: bool,
    pub stick_active: bool,
    pub brainstem_owner: String,
    pub cms_state: String,
    pub motor_output_enabled: Option<bool>,
    pub updated_mono: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub disabled_reason: Option<String>,
}

impl Default for YunzhuoBridgeSnapshot {
    fn default() -> Self {
        Self {
            enabled: false,
            available: false,
            delegated: false,
            delegation_degraded: false,
            delegation_reason: String::new(),
            active_profile: String::new(),
            handstand_cmd: false,
            claimed: false,
            await_center_unlock: false,
            remote_active: false,
            stick_active: false,
            brainstem_owner: "none".to_owned(),
            cms_state: String::new(),
            motor_output_enabled: None,
            updated_mono: 0.0,
            disabled_reason: None,
        }
    }
}

/// Shared handle owned by `GatewayState` to coordinate snapshot reads, mode wakes, and shutdown.
pub struct YunzhuoBridgeHandle {
    attached: AtomicBool,
    snapshot: RwLock<YunzhuoBridgeSnapshot>,
    wake: Arc<Notify>,
    stop_tx: watch::Sender<bool>,
    stop_rx: watch::Receiver<bool>,
    task: AsyncMutex<Option<JoinHandle<()>>>,
}

impl Default for YunzhuoBridgeHandle {
    fn default() -> Self {
        Self::new()
    }
}

impl YunzhuoBridgeHandle {
    pub fn new() -> Self {
        let (stop_tx, stop_rx) = watch::channel(false);
        Self {
            attached: AtomicBool::new(false),
            snapshot: RwLock::new(YunzhuoBridgeSnapshot::default()),
            wake: Arc::new(Notify::new()),
            stop_tx,
            stop_rx,
            task: AsyncMutex::new(None),
        }
    }

    pub fn is_attached(&self) -> bool {
        self.attached.load(Ordering::Acquire)
    }

    pub fn snapshot(&self) -> YunzhuoBridgeSnapshot {
        self.snapshot.read().clone()
    }

    pub fn set_snapshot(&self, snap: YunzhuoBridgeSnapshot) {
        *self.snapshot.write() = snap;
    }

    pub fn mark_disabled(&self, reason: &'static str) {
        self.attached.store(false, Ordering::Release);
        let mut guard = self.snapshot.write();
        guard.enabled = false;
        guard.disabled_reason = Some(reason.to_owned());
    }

    /// Wakes the bridge loop immediately (e.g. when mode switches to `teleop` or E-stop latches).
    pub fn notify_wake(&self) {
        self.wake.notify_one();
    }

    /// Signals the background bridge task to stop and awaits clean Brainstem delegation disable.
    pub async fn shutdown(&self) {
        let _ = self.stop_tx.send(true);
        self.wake.notify_waiters();
        let handle = self.task.lock().await.take();
        if let Some(h) = handle {
            let _ = tokio::time::timeout(Duration::from_secs(2), h).await;
        }
        self.attached.store(false, Ordering::Release);
    }
}

/// Keep-alive async HTTP/1.1 client for Brainstem's `/v1/remote/*` endpoints.
pub struct BrainstemRemoteClient {
    target: UpstreamTarget,
    timeout: Duration,
    admin_token: Option<String>,
    quiet: bool,
    sender: Option<http1::SendRequest<Full<Bytes>>>,
    last_warn_at: Option<Instant>,
    last_warn_key: Option<(String, String, String)>,
}

impl BrainstemRemoteClient {
    pub fn new(
        base_url: &str,
        timeout_s: f64,
        admin_token: Option<String>,
        quiet: bool,
    ) -> Result<Self, String> {
        let target = UpstreamTarget::parse(base_url)?;
        let token = admin_token
            .or_else(resolve_admin_token)
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty());
        Ok(Self {
            target,
            timeout: Duration::from_secs_f64(timeout_s.max(0.05)),
            admin_token: token,
            quiet,
            sender: None,
            last_warn_at: None,
            last_warn_key: None,
        })
    }

    fn warn_failure(&mut self, method: &str, path: &str, detail: &str) {
        if self.quiet {
            tracing::debug!(method, path, detail, "YunzhuoAvoidBridge probe failed");
            return;
        }
        let key = (method.to_owned(), path.to_owned(), detail.to_owned());
        let should_log = match (&self.last_warn_key, self.last_warn_at) {
            (Some(prev), Some(at)) if *prev == key && at.elapsed() < Duration::from_secs(30) => {
                false
            }
            _ => true,
        };
        if should_log {
            tracing::warn!(
                method,
                path,
                detail,
                "YunzhuoAvoidBridge Brainstem request failed; physical RC may bypass avoidance"
            );
            self.last_warn_key = Some(key);
            self.last_warn_at = Some(Instant::now());
        }
    }

    pub fn close(&mut self) {
        self.sender = None;
    }

    async fn ensure_sender(&mut self) -> Result<&mut http1::SendRequest<Full<Bytes>>, String> {
        if let Some(ref mut sender) = self.sender {
            if sender.ready().await.is_ok() {
                return Ok(self.sender.as_mut().unwrap());
            }
        }
        self.sender = None;
        let stream = TcpStream::connect(&self.target.authority)
            .await
            .map_err(|e| format!("connect:{e}"))?;
        let _ = stream.set_nodelay(true);
        let (mut sender, conn) = http1::handshake(TokioIo::new(stream))
            .await
            .map_err(|e| format!("handshake:{e}"))?;
        tokio::spawn(async move {
            let _ = conn.await;
        });
        sender
            .ready()
            .await
            .map_err(|e| format!("ready:{e}"))?;
        self.sender = Some(sender);
        Ok(self.sender.as_mut().unwrap())
    }

    async fn request_json(
        &mut self,
        method: Method,
        path: &str,
        payload: Option<&Value>,
    ) -> Option<Value> {
        let body = payload
            .and_then(|v| serde_json::to_vec(v).ok())
            .map(Bytes::from)
            .unwrap_or_default();
        let target_uri = self.target.origin_path(path, None);
        let method_str = method.as_str().to_owned();

        for attempt in 0..2 {
            let res = tokio::time::timeout(self.timeout, async {
                let authority = self.target.authority.clone();
                let token = self.admin_token.clone();
                let mut builder = hyper::Request::builder()
                    .method(method.clone())
                    .uri(&target_uri)
                    .header(header::HOST, &authority);
                if payload.is_some() {
                    builder = builder.header(header::CONTENT_TYPE, "application/json");
                }
                if let Some(tok) = token {
                    builder = builder.header(header::AUTHORIZATION, format!("Bearer {tok}"));
                }
                let req = builder
                    .body(Full::new(body.clone()))
                    .map_err(|e| format!("build:{e}"))?;

                let sender = self.ensure_sender().await?;
                let resp = sender
                    .send_request(req)
                    .await
                    .map_err(|e| format!("send:{e}"))?;
                let status = resp.status();
                let raw = Limited::new(resp.into_body(), MAX_BRAINSTEM_BODY_BYTES)
                    .collect()
                    .await
                    .map_err(|e| format!("body:{e}"))?
                    .to_bytes();
                Ok::<(StatusCode, Bytes), String>((status, raw))
            })
            .await;

            match res {
                Ok(Ok((status, raw))) => {
                    if status != StatusCode::OK {
                        self.warn_failure(&method_str, path, &format!("HTTP {}", status.as_u16()));
                        return None;
                    }
                    let parsed = match serde_json::from_slice::<Value>(&raw) {
                        Ok(Value::Object(map)) => Value::Object(map),
                        Ok(_) => {
                            self.warn_failure(&method_str, path, "non_object_json");
                            return None;
                        }
                        Err(_) => {
                            self.warn_failure(&method_str, path, "invalid_json");
                            return None;
                        }
                    };
                    if self.last_warn_key.is_some() {
                        tracing::info!(
                            method = %method_str,
                            path,
                            "YunzhuoAvoidBridge Brainstem endpoint recovered"
                        );
                        self.last_warn_key = None;
                    }
                    return Some(parsed);
                }
                Ok(Err(detail)) => {
                    self.close();
                    if attempt == 1 {
                        self.warn_failure(&method_str, path, &detail);
                        return None;
                    }
                }
                Err(_) => {
                    self.close();
                    if attempt == 1 {
                        self.warn_failure(&method_str, path, "timeout");
                        return None;
                    }
                }
            }
        }
        None
    }

    pub async fn set_delegation(&mut self, enabled: bool, ttl_ms: u32) -> Option<Value> {
        let body = json!({"enabled": enabled, "ttl_ms": ttl_ms});
        self.request_json(Method::POST, "/v1/remote/delegation", Some(&body))
            .await
    }

    pub async fn get_state(&mut self) -> Option<Value> {
        self.request_json(Method::GET, "/v1/remote/state", None)
            .await
    }

    pub async fn get_health(&mut self) -> Option<Value> {
        self.request_json(Method::GET, "/health", None).await
    }
}

/// Core state machine syncing Brainstem stick delegation with mode and routing sticks to `navd`.
pub struct YunzhuoAvoidBridge {
    client: BrainstemRemoteClient,
    cfg: YunzhuoBridgeConfig,
    delegated: bool,
    delegation_refused: bool,
    delegation_reason: String,
    active_profile: String,
    delegation_failures: u32,
    delegation_degraded: bool,
    last_heartbeat_mono: f64,
    claimed: bool,
    centered_since_mono: Option<f64>,
    await_center_unlock: bool,
    last_motion_allowed: bool,
    epoch: u64,
    seq: u64,
}

impl YunzhuoAvoidBridge {
    pub fn new(client: BrainstemRemoteClient, mut cfg: YunzhuoBridgeConfig) -> Self {
        cfg.poll_hz = cfg.poll_hz.max(5.0);
        cfg.delegation_ttl_ms = cfg.delegation_ttl_ms.max(200);
        cfg.heartbeat_interval_s = cfg.heartbeat_interval_s.max(0.1);
        cfg.refused_retry_s = cfg.refused_retry_s.max(cfg.heartbeat_interval_s);
        cfg.center_release_s = cfg.center_release_s.max(0.0);
        Self {
            client,
            cfg,
            delegated: false,
            delegation_refused: false,
            delegation_reason: String::new(),
            active_profile: String::new(),
            delegation_failures: 0,
            delegation_degraded: false,
            last_heartbeat_mono: -1e9,
            claimed: false,
            centered_since_mono: None,
            await_center_unlock: false,
            last_motion_allowed: false,
            epoch: now_unix_ns().max(1),
            seq: 0,
        }
    }

    pub fn poll_period(&self) -> Duration {
        Duration::from_secs_f64(1.0 / self.cfg.poll_hz)
    }

    fn next_seq(&mut self) -> u64 {
        self.seq = self.seq.saturating_add(1);
        self.seq
    }

    fn record_snapshot(
        &self,
        gw: &GatewayState,
        now: f64,
        bs_state: Option<&Value>,
        delegated: bool,
    ) {
        let remote = bs_state.and_then(|s| s.get("remote")).and_then(Value::as_object);
        let snap = YunzhuoBridgeSnapshot {
            enabled: true,
            available: bs_state.is_some(),
            delegated,
            delegation_degraded: self.delegation_degraded,
            delegation_reason: self.delegation_reason.clone(),
            active_profile: self.active_profile.clone(),
            handstand_cmd: bs_state
                .and_then(|s| s.get("handstand_cmd"))
                .and_then(Value::as_bool)
                .unwrap_or(false),
            claimed: self.claimed,
            await_center_unlock: self.await_center_unlock,
            remote_active: remote
                .and_then(|r| r.get("active"))
                .and_then(Value::as_bool)
                .unwrap_or(false),
            stick_active: remote
                .and_then(|r| r.get("stick_active"))
                .and_then(Value::as_bool)
                .unwrap_or(false),
            brainstem_owner: bs_state
                .and_then(|s| s.get("control_owner"))
                .and_then(Value::as_str)
                .map(|s| s.trim().to_ascii_lowercase())
                .filter(|s| !s.is_empty())
                .unwrap_or_else(|| "none".to_owned()),
            cms_state: bs_state
                .and_then(|s| s.get("cms_state"))
                .and_then(Value::as_str)
                .map(|s| s.trim().to_ascii_lowercase())
                .unwrap_or_default(),
            motor_output_enabled: bs_state
                .and_then(|s| s.get("motor_output_enabled"))
                .and_then(Value::as_bool),
            updated_mono: now,
            disabled_reason: None,
        };
        gw.yunzhuo.set_snapshot(snap);
    }

    async fn inspect_refusal(&mut self, bs_state: &Value) -> (String, String) {
        let profile = self
            .client
            .get_health()
            .await
            .and_then(|h| {
                h.get("active_profile")
                    .and_then(Value::as_str)
                    .map(|s| s.trim().to_owned())
            })
            .unwrap_or_default();
        let handstand_cmd = bs_state
            .get("handstand_cmd")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        if handstand_cmd || profile.to_ascii_lowercase().contains("handstand") {
            ("policy_disables_delegation".to_owned(), profile)
        } else {
            ("delegation_refused".to_owned(), profile)
        }
    }

    async fn release_navd(&mut self, gw: &GatewayState, reason: &str) {
        if !self.claimed {
            self.centered_since_mono = None;
            return;
        }
        let seq_zero = self.next_seq();
        let seq_rel = self.next_seq();
        let epoch = self.epoch;
        let reason_owned = reason.to_owned();
        let backend = Arc::clone(&gw.backend);
        let _ = tokio::task::spawn_blocking(move || {
            let _ = backend.send_operator_sample(
                SOURCE_ID,
                epoch,
                seq_zero,
                0.0,
                0.0,
                0.0,
                false,
                false,
                350,
            );
            let _ = backend.send_operator_control(
                SOURCE_ID,
                epoch,
                seq_rel,
                enums::OperatorMotionAction::RELEASE,
                500,
                &reason_owned,
            );
        })
        .await;
        {
            let mut tel = gw.telemetry.write();
            tel.teleop.authority_epoch = tel.teleop.authority_epoch.wrapping_add(1);
            if tel.teleop.active_source_id.as_deref() == Some(SOURCE_ID) {
                tel.teleop.active_source_id = None;
                tel.teleop.last_vx = 0.0;
                tel.teleop.last_vy = 0.0;
                tel.teleop.last_wz = 0.0;
                tel.teleop.deadman_active = false;
                tel.safety.zero_output = true;
            }
        }
        self.claimed = false;
        self.centered_since_mono = None;
        self.epoch = self.epoch.saturating_add(1).max(now_unix_ns());
    }

    /// Executes one deterministic tick of the Yunzhuo avoidance bridge state machine.
    pub async fn step_once(&mut self, gw: &GatewayState, now: f64) {
        let (want_delegated, switching) = should_delegate_mode(gw);

        if !want_delegated {
            if self.claimed {
                self.release_navd(gw, "mode_teleop").await;
            }
            self.await_center_unlock = false;
            self.last_motion_allowed = false;
            self.delegation_refused = false;
            self.delegation_reason.clear();
            self.active_profile.clear();
            self.delegation_failures = 0;
            let was_degraded = self.delegation_degraded;
            self.delegation_degraded = false;

            let mut bs_state: Option<Value> = None;
            if self.delegated {
                if let Some(resp) = self
                    .client
                    .set_delegation(false, self.cfg.delegation_ttl_ms)
                    .await
                {
                    self.delegated = false;
                    self.last_heartbeat_mono = now;
                    bs_state = Some(resp);
                }
            } else if (now - self.last_heartbeat_mono) >= self.cfg.heartbeat_interval_s {
                bs_state = self.client.get_state().await;
                self.last_heartbeat_mono = now;
            }

            if let Some(ref st) = bs_state {
                self.record_snapshot(gw, now, Some(st), self.delegated);
            } else if was_degraded {
                let mut snap = gw.yunzhuo.snapshot();
                snap.delegation_degraded = false;
                snap.delegation_reason.clear();
                snap.active_profile.clear();
                snap.delegated = self.delegated;
                snap.claimed = false;
                gw.yunzhuo.set_snapshot(snap);
            }
            return;
        }

        let was_delegated = self.delegated;
        let was_refused = self.delegation_refused;
        let need_heartbeat = if self.delegated {
            (now - self.last_heartbeat_mono) >= self.cfg.heartbeat_interval_s
        } else if self.delegation_refused {
            // Back off POST retries while Brainstem explicitly refuses delegation
            // (e.g. active handstand policy), keeping GET polling alive for state.
            (now - self.last_heartbeat_mono) >= self.cfg.refused_retry_s
        } else {
            true
        };

        let bs_state = if need_heartbeat {
            let Some(resp) = self
                .client
                .set_delegation(true, self.cfg.delegation_ttl_ms)
                .await
            else {
                self.delegated = false;
                self.delegation_refused = false;
                self.active_profile.clear();
                self.delegation_failures = self.delegation_failures.saturating_add(1);
                if was_delegated || self.delegation_failures >= DELEGATION_DEGRADE_FAILURES {
                    self.delegation_reason = "brainstem_unreachable".to_owned();
                    self.delegation_degraded = true;
                }
                if self.claimed {
                    self.release_navd(gw, "brainstem_unreachable").await;
                }
                self.record_snapshot(gw, now, None, false);
                return;
            };
            self.delegated = resp
                .get("delegated")
                .and_then(Value::as_bool)
                .unwrap_or(true);
            self.last_heartbeat_mono = now;
            if self.delegated {
                if was_refused {
                    tracing::info!("YunzhuoAvoidBridge Brainstem RC delegation recovered");
                }
                self.delegation_refused = false;
                self.delegation_reason.clear();
                self.active_profile.clear();
                self.delegation_failures = 0;
                self.delegation_degraded = false;
            } else {
                self.delegation_refused = true;
                self.delegation_failures = self.delegation_failures.saturating_add(1);
                if !was_refused {
                    let (reason, profile) = self.inspect_refusal(&resp).await;
                    self.delegation_reason = reason.clone();
                    self.active_profile = profile.clone();
                    tracing::warn!(
                        reason = %reason,
                        profile = %if profile.is_empty() { "unknown" } else { &profile },
                        handstand_cmd = resp.get("handstand_cmd").and_then(serde_json::Value::as_bool).unwrap_or(false),
                        "YunzhuoAvoidBridge Brainstem refused RC delegation; physical RC bypasses avoidance"
                    );
                }
                self.delegation_degraded = true;
            }
            resp
        } else {
            let Some(resp) = self.client.get_state().await else {
                self.delegation_refused = false;
                self.active_profile.clear();
                self.delegation_failures = self.delegation_failures.saturating_add(1);
                if self.delegation_failures >= DELEGATION_DEGRADE_FAILURES {
                    self.delegation_reason = "brainstem_unreachable".to_owned();
                    self.delegation_degraded = true;
                    if self.claimed {
                        self.release_navd(gw, "brainstem_unreachable").await;
                    }
                }
                self.record_snapshot(gw, now, None, self.delegated);
                return;
            };
            if resp.get("delegated") == Some(&Value::Bool(false)) {
                if self.delegation_refused {
                    if self.claimed {
                        self.release_navd(gw, "delegation_inactive").await;
                    }
                    self.record_snapshot(gw, now, Some(&resp), false);
                    return;
                }
                self.delegated = false;
                self.await_center_unlock = false;
                self.last_heartbeat_mono = -1e9;
                self.delegation_failures = self.delegation_failures.saturating_add(1);
                self.delegation_reason = "delegation_lost".to_owned();
                self.delegation_degraded = true;
                if self.claimed {
                    self.release_navd(gw, "delegation_lost").await;
                }
                self.record_snapshot(gw, now, Some(&resp), false);
                return;
            }
            if resp.get("delegated") == Some(&Value::Bool(true)) {
                self.delegated = true;
            }
            self.delegation_refused = false;
            self.delegation_reason.clear();
            self.active_profile.clear();
            self.delegation_failures = 0;
            self.delegation_degraded = false;
            resp
        };

        if switching {
            self.last_motion_allowed = false;
            if self.claimed {
                self.release_navd(gw, "mode_switching").await;
            }
            self.record_snapshot(gw, now, Some(&bs_state), self.delegated);
            return;
        }

        if gw.is_estop_latched() {
            self.last_motion_allowed = false;
            if self.claimed {
                self.release_navd(gw, "estop_latched").await;
            }
            self.record_snapshot(gw, now, Some(&bs_state), self.delegated);
            return;
        }

        if !bs_state
            .get("delegated")
            .and_then(Value::as_bool)
            .unwrap_or(true)
        {
            self.last_motion_allowed = false;
            if self.claimed {
                self.release_navd(gw, "delegation_inactive").await;
            }
            self.record_snapshot(gw, now, Some(&bs_state), false);
            return;
        }

        let remote = bs_state.get("remote").and_then(Value::as_object);
        let active = remote
            .and_then(|r| r.get("active"))
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let stick_active = remote
            .and_then(|r| r.get("stick_active"))
            .and_then(Value::as_bool)
            .unwrap_or(false);

        let motor_enabled = bs_state
            .get("motor_output_enabled")
            .and_then(Value::as_bool);
        let cms_state = bs_state
            .get("cms_state")
            .and_then(Value::as_str)
            .map(|s| s.trim().to_ascii_lowercase())
            .unwrap_or_default();
        let motion_allowed = motor_enabled != Some(false)
            && (cms_state.is_empty() || matches!(cms_state.as_str(), "standing" | "walking"));
        if !motion_allowed {
            self.last_motion_allowed = false;
            if self.claimed {
                self.release_navd(gw, "robot_not_ready").await;
            }
            self.record_snapshot(gw, now, Some(&bs_state), self.delegated);
            return;
        }

        // Require one centered-stick observation before forwarding velocity when
        // transitioning from grounded/damping/disabled, E-stop, or raw teleop into
        // standing/walking — not on transient delegation re-acquire while standing/walking.
        if !self.last_motion_allowed && active && stick_active {
            self.await_center_unlock = true;
        }
        self.last_motion_allowed = true;

        if self.await_center_unlock {
            if !active || !stick_active {
                self.await_center_unlock = false;
            } else {
                if self.claimed {
                    self.release_navd(gw, "await_center_unlock").await;
                }
                self.record_snapshot(gw, now, Some(&bs_state), self.delegated);
                return;
            }
        }

        if active && stick_active {
            self.centered_since_mono = None;
            if !self.claimed {
                let seq = self.next_seq();
                let epoch = self.epoch;
                let ttl_ms = self
                    .cfg
                    .delegation_ttl_ms
                    .max((self.cfg.center_release_s * 1000.0).ceil() as u32 + 500);
                let backend = Arc::clone(&gw.backend);
                let claim_res = tokio::task::spawn_blocking(move || {
                    backend.send_operator_control(
                        SOURCE_ID,
                        epoch,
                        seq,
                        enums::OperatorMotionAction::CLAIM,
                        ttl_ms,
                        "yunzhuo_rc_stick",
                    )
                })
                .await;
                match claim_res {
                    Ok(Ok(ack)) if ack.accepted => {
                        self.claimed = true;
                        gw.invalidate_teleop_claims();
                    }
                    Ok(Ok(ack)) => {
                        tracing::debug!(reason = %ack.reason, "YunzhuoAvoidBridge claim rejected");
                        self.claimed = false;
                        self.record_snapshot(gw, now, Some(&bs_state), self.delegated);
                        return;
                    }
                    Ok(Err(err)) => {
                        tracing::debug!(error = %err, "YunzhuoAvoidBridge claim failed");
                        self.claimed = false;
                        self.record_snapshot(gw, now, Some(&bs_state), self.delegated);
                        return;
                    }
                    Err(err) => {
                        tracing::debug!(error = %err, "YunzhuoAvoidBridge claim task failed");
                        self.claimed = false;
                        self.record_snapshot(gw, now, Some(&bs_state), self.delegated);
                        return;
                    }
                }
            }

            let vx = parse_finite(remote.and_then(|r| r.get("vx_mps")));
            let vy = parse_finite(remote.and_then(|r| r.get("vy_mps")));
            let wz = parse_finite(remote.and_then(|r| r.get("yaw_rps")));
            let seq = self.next_seq();
            if let Err(err) = gw.backend.send_operator_sample(
                SOURCE_ID,
                self.epoch,
                seq,
                vx,
                vy,
                wz,
                true,
                false, // manual_mode=false -> routes through navd SCAN obstacle avoidance
                350,
            ) {
                tracing::debug!(error = %err, "YunzhuoAvoidBridge sample submit failed");
                self.claimed = false;
            } else {
                let is_nonzero = vx.abs() > 1e-6 || vy.abs() > 1e-6 || wz.abs() > 1e-6;
                let mut tel = gw.telemetry.write();
                tel.teleop.active_source_id = Some(SOURCE_ID.to_owned());
                tel.teleop.last_vx = vx;
                tel.teleop.last_vy = vy;
                tel.teleop.last_wz = wz;
                tel.teleop.deadman_active = is_nonzero;
                tel.teleop.manual_mode = false;
                tel.teleop.last_cmd_at = Some(Instant::now());
                tel.safety.zero_output = !is_nonzero;
            }
        } else if self.claimed {
            if !active {
                self.release_navd(gw, "yunzhuo_inactive").await;
                self.record_snapshot(gw, now, Some(&bs_state), self.delegated);
                return;
            }
            if self.centered_since_mono.is_none() {
                self.centered_since_mono = Some(now);
                let seq = self.next_seq();
                // Keep navd's lease alive across center_release_s while commanding zero velocity.
                let center_freshness_ms =
                    (self.cfg.center_release_s * 1000.0).ceil().clamp(350.0, 5000.0) as u32;
                let _ = gw.backend.send_operator_sample(
                    SOURCE_ID,
                    self.epoch,
                    seq,
                    0.0,
                    0.0,
                    0.0,
                    false,
                    false,
                    center_freshness_ms,
                );
            }
            if let Some(since) = self.centered_since_mono {
                if (now - since) >= self.cfg.center_release_s {
                    self.release_navd(gw, "yunzhuo_centered").await;
                }
            }
        }

        self.record_snapshot(gw, now, Some(&bs_state), self.delegated);
    }

    /// Cleanly releases `navd` authority and immediately disables Brainstem delegation.
    pub async fn stop_and_release(&mut self, gw: &GatewayState) {
        self.release_navd(gw, "bridge_stop").await;
        if self.delegated {
            let _ = self
                .client
                .set_delegation(false, self.cfg.delegation_ttl_ms)
                .await;
            self.delegated = false;
        }
        self.delegation_refused = false;
        self.delegation_reason.clear();
        self.active_profile.clear();
        self.delegation_failures = 0;
        self.delegation_degraded = false;
        self.client.close();
        let mut snap = gw.yunzhuo.snapshot();
        snap.delegated = false;
        snap.claimed = false;
        snap.delegation_degraded = false;
        snap.delegation_reason.clear();
        snap.active_profile.clear();
        gw.yunzhuo.set_snapshot(snap);
    }
}

/// Starts the Yunzhuo bridge background task on the current Tokio runtime according to `state.config`.
pub async fn start_yunzhuo_bridge(state: Arc<GatewayState>) {
    let decision = resolve_bridge_decision(&state.config);
    match decision {
        BridgeStartDecision::Disabled(reason) => {
            state.yunzhuo.mark_disabled(reason);
            tracing::debug!(reason, "YunzhuoAvoidBridge disabled");
        }
        BridgeStartDecision::Start(url) => {
            attach_bridge_task(state, url, YunzhuoBridgeConfig::default(), false).await;
        }
        BridgeStartDecision::ColdBootProbe(url) => {
            attach_bridge_task(state, url, YunzhuoBridgeConfig::default(), true).await;
        }
    }
}

/// Starts the Yunzhuo bridge with explicit URL and custom timing configuration (used in tests).
pub async fn start_yunzhuo_bridge_with_config(
    state: Arc<GatewayState>,
    url: String,
    cfg: YunzhuoBridgeConfig,
) {
    attach_bridge_task(state, url, cfg, false).await;
}

async fn attach_bridge_task(
    state: Arc<GatewayState>,
    url: String,
    cfg: YunzhuoBridgeConfig,
    cold_boot_probe: bool,
) {
    let mut slot = state.yunzhuo.task.lock().await;
    if slot.is_some() {
        return;
    }
    let wake = Arc::clone(&state.yunzhuo.wake);
    let mut stop_rx = state.yunzhuo.stop_rx.clone();
    let state_run = Arc::clone(&state);

    let handle = tokio::spawn(async move {
        if cold_boot_probe {
            let Ok(mut probe) = BrainstemRemoteClient::new(&url, 0.2, None, true) else {
                state_run.yunzhuo.mark_disabled("invalid_admin_url");
                return;
            };
            let mut found = false;
            for _ in 0..COLD_BOOT_PROBE_MAX_ATTEMPTS {
                tokio::select! {
                    _ = stop_rx.changed() => {
                        if *stop_rx.borrow() {
                            return;
                        }
                    }
                    _ = tokio::time::sleep(Duration::from_secs_f64(COLD_BOOT_PROBE_INTERVAL_S)) => {}
                }
                if *stop_rx.borrow() || state_run.is_shutting_down() {
                    return;
                }
                if probe.get_state().await.is_some() {
                    found = true;
                    break;
                }
            }
            probe.close();
            if !found {
                state_run.yunzhuo.mark_disabled("cold_boot_probe_exhausted");
                return;
            }
            tracing::info!(url = %url, "YunzhuoAvoidBridge detected Brainstem after cold boot");
        }

        let client = match BrainstemRemoteClient::new(&url, cfg.request_timeout_s, None, false) {
            Ok(c) => c,
            Err(err) => {
                tracing::warn!(url = %url, error = %err, "YunzhuoAvoidBridge invalid admin URL");
                state_run.yunzhuo.mark_disabled("invalid_admin_url");
                return;
            }
        };

        state_run.yunzhuo.attached.store(true, Ordering::Release);
        {
            let mut snap = state_run.yunzhuo.snapshot();
            snap.enabled = true;
            snap.disabled_reason = None;
            state_run.yunzhuo.set_snapshot(snap);
        }
        tracing::info!(url = %url, poll_hz = cfg.poll_hz, "YunzhuoAvoidBridge started");

        let mut bridge = YunzhuoAvoidBridge::new(client, cfg);
        let origin = Instant::now();
        let period = bridge.poll_period();

        loop {
            if *stop_rx.borrow() || state_run.is_shutting_down() {
                break;
            }
            let tick_start = Instant::now();
            bridge
                .step_once(&state_run, tick_start.duration_since(origin).as_secs_f64())
                .await;
            if *stop_rx.borrow() || state_run.is_shutting_down() {
                break;
            }
            let elapsed = tick_start.elapsed();
            if elapsed < period {
                let remaining = period - elapsed;
                tokio::select! {
                    _ = stop_rx.changed() => {}
                    _ = wake.notified() => {}
                    _ = tokio::time::sleep(remaining) => {}
                }
            }
        }

        bridge.stop_and_release(&state_run).await;
        tracing::info!("YunzhuoAvoidBridge stopped cleanly");
    });

    *slot = Some(handle);
}

/// Builds the unified control-authority snapshot matching `src/gateway/services/control_state.py`
/// and `web/src/services/modeControl.ts`.
pub fn build_control_state(state: &GatewayState) -> Value {
    let mode_st = state.mode_controller.current_status();
    let has_bridge = state.yunzhuo.is_attached();
    let bridge = state.yunzhuo.snapshot();
    let yunzhuo_json = if has_bridge || bridge.available {
        serde_json::to_value(&bridge).unwrap_or(Value::Null)
    } else {
        Value::Null
    };
    let tel = state.telemetry.read();
    build_control_state_with(
        &mode_st,
        &tel,
        has_bridge,
        &bridge,
        &yunzhuo_json,
        state.backend.is_live_zenoh(),
    )
}

/// Shared lock-free projection used by `snapshot_json` to avoid repeated lock/serde passes.
pub fn build_control_state_with(
    mode_st: &crate::mode_controller::ModeStatus,
    tel: &crate::state::LiveTelemetry,
    has_bridge: bool,
    bridge: &YunzhuoBridgeSnapshot,
    yunzhuo_json: &Value,
    is_live_zenoh: bool,
) -> Value {
    let mode = mode_st.mode.trim().to_ascii_lowercase();
    let teleop_avoid = mode_st.teleop_local_planner;
    let want_delegated = mode != "teleop" && teleop_avoid;

    let delegated = if bridge.available {
        bridge.delegated
    } else if has_bridge {
        false
    } else {
        want_delegated
    };
    let delegation_degraded = if has_bridge {
        bridge.delegation_degraded
    } else {
        false
    };

    let nav_authority = tel.nav.authority.trim().to_ascii_lowercase();
    let active_source = tel
        .teleop
        .active_source_id
        .as_deref()
        .unwrap_or("")
        .trim()
        .to_ascii_lowercase();
    let estop = tel.safety.estop_latched || nav_authority == "estop";

    let bridge_motion_ok = !bridge.available || {
        let cms_state = bridge.cms_state.trim().to_ascii_lowercase();
        let motors_ok = bridge.motor_output_enabled.unwrap_or(true);
        motors_ok
            && (cms_state.is_empty()
                || matches!(cms_state.as_str(), "standing" | "walking" | "stand"))
    };
    let driver_motion_ok = if !is_live_zenoh
        && bridge.available
        && !tel.safety.driver_connected
        && !tel.safety.critical_fault
        && !tel.safety.hw_estop_active
    {
        true
    } else {
        tel.safety.driver_motion_available()
    };
    let motion_ready = !estop && driver_motion_ok && bridge_motion_ok;

    let owner = if estop {
        "estop"
    } else if bridge.brainstem_owner == "yunzhuo" || (!delegated && bridge.stick_active) {
        "yunzhuo_direct"
    } else if bridge.claimed || active_source.starts_with("yunzhuo:") {
        "yunzhuo_avoid"
    } else if tel.teleop.deadman_active || matches!(nav_authority.as_str(), "teleop" | "manual_hold") {
        "web_teleop"
    } else if nav_authority == "autonomy"
        || matches!(
            tel.nav.lifecycle_state,
            enums::NavigationLifecycle::PLANNING
                | enums::NavigationLifecycle::EXECUTING
                | enums::NavigationLifecycle::RECOVERING
        )
    {
        "autonomy"
    } else {
        "idle"
    };

    let mut result = json!({
        "effective_owner": owner,
        "delegated": delegated,
        "delegation_degraded": delegation_degraded,
        "await_center_unlock": bridge.await_center_unlock,
        "motion_ready": motion_ready,
        "mode": mode,
        "yunzhuo": if has_bridge || bridge.available {
            yunzhuo_json.clone()
        } else {
            Value::Null
        },
    });
    if delegation_degraded && !bridge.delegation_reason.is_empty() {
        result["delegation_reason"] = Value::String(bridge.delegation_reason.clone());
    }
    if delegation_degraded && !bridge.active_profile.is_empty() {
        result["active_profile"] = Value::String(bridge.active_profile.clone());
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicU8;
    use axum::extract::State as AxumState;
    use axum::routing::{get, post};
    use axum::Router;
    use tokio::net::TcpListener;

    use crate::http_util::json_response;
    use crate::zenoh_bridge::OfflineMockBackend;

    // 1-2 missed GET polls keep active navd RC claim alive; 3rd degrades & releases.
    // Transient delegation re-acquire while standing/walking must not latch await_center_unlock,
    // whereas transitioning out of grounded/damping with a deflected stick must latch it.
    #[tokio::test]
    async fn yunzhuo_poll_and_unlock() {
        // Response mode: 0=walking+stick, 1=walking+centered, 2=HTTP 503 miss, 3=grounded+stick.
        let resp_mode = Arc::new(AtomicU8::new(0));
        fn mock_brainstem_response(m: u8) -> axum::response::Response {
            match m {
                0 => json_response(
                    StatusCode::OK,
                    json!({
                        "delegated": true,
                        "cms_state": "walking",
                        "motor_output_enabled": true,
                        "remote": {"active": true, "stick_active": true, "vx_mps": 0.4, "vy_mps": 0.0, "yaw_rps": 0.0}
                    }),
                ),
                1 => json_response(
                    StatusCode::OK,
                    json!({
                        "delegated": true,
                        "cms_state": "walking",
                        "motor_output_enabled": true,
                        "remote": {"active": true, "stick_active": false, "vx_mps": 0.0, "vy_mps": 0.0, "yaw_rps": 0.0}
                    }),
                ),
                2 => json_response(StatusCode::SERVICE_UNAVAILABLE, json!({"error": "busy"})),
                _ => json_response(
                    StatusCode::OK,
                    json!({
                        "delegated": true,
                        "cms_state": "grounded",
                        "motor_output_enabled": true,
                        "remote": {"active": true, "stick_active": true, "vx_mps": 0.4, "vy_mps": 0.0, "yaw_rps": 0.0}
                    }),
                ),
            }
        }
        let app = Router::new()
            .route(
                "/v1/remote/state",
                get(|AxumState(m): AxumState<Arc<AtomicU8>>| async move {
                    mock_brainstem_response(m.load(Ordering::Relaxed))
                }),
            )
            .route(
                "/v1/remote/delegation",
                post(|AxumState(m): AxumState<Arc<AtomicU8>>| async move {
                    mock_brainstem_response(m.load(Ordering::Relaxed))
                }),
            )
            .with_state(Arc::clone(&resp_mode));

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let srv_task = tokio::spawn(async move {
            let _ = axum::serve(listener, app).await;
        });

        let state = GatewayState::new(GatewayConfig::default(), OfflineMockBackend::new());
        let client =
            BrainstemRemoteClient::new(&format!("http://{addr}"), 0.25, None, false).unwrap();
        let cfg = YunzhuoBridgeConfig {
            heartbeat_interval_s: 10.0,
            ..YunzhuoBridgeConfig::default()
        };
        let mut bridge = YunzhuoAvoidBridge::new(client, cfg);

        // Initial entry with centered stick -> claim on deflected stick.
        resp_mode.store(1, Ordering::Relaxed);
        bridge.step_once(&state, 0.0).await;
        assert!(bridge.delegated && bridge.last_motion_allowed && !bridge.await_center_unlock);

        resp_mode.store(0, Ordering::Relaxed);
        bridge.step_once(&state, 0.1).await;
        assert!(bridge.claimed && !bridge.await_center_unlock);

        // 1st & 2nd missed GET polls must NOT drop active RC claim or degrade.
        resp_mode.store(2, Ordering::Relaxed);
        bridge.step_once(&state, 0.2).await;
        assert!(bridge.claimed && !bridge.delegation_degraded);
        bridge.step_once(&state, 0.3).await;
        assert!(bridge.claimed && !bridge.delegation_degraded);

        // Poll recovers -> failure counter clears while keeping active claim.
        resp_mode.store(0, Ordering::Relaxed);
        bridge.step_once(&state, 0.4).await;
        assert!(bridge.claimed && bridge.delegation_failures == 0 && !bridge.delegation_degraded);

        // 3rd consecutive missed GET poll degrades and releases navd.
        resp_mode.store(2, Ordering::Relaxed);
        bridge.step_once(&state, 0.5).await;
        bridge.step_once(&state, 0.6).await;
        assert!(bridge.claimed);
        bridge.step_once(&state, 0.7).await;
        assert!(!bridge.claimed && bridge.delegation_degraded);
        assert_eq!(bridge.delegation_reason, "brainstem_unreachable");

        // Transient delegation re-acquire while cms_state stayed walking must not latch center-unlock.
        resp_mode.store(0, Ordering::Relaxed);
        bridge.delegated = false;
        bridge.step_once(&state, 0.8).await;
        assert!(bridge.delegated && !bridge.await_center_unlock && bridge.claimed);

        // Transitioning out of grounded into walking with deflected stick MUST latch center-unlock.
        resp_mode.store(3, Ordering::Relaxed);
        bridge.step_once(&state, 0.9).await;
        assert!(!bridge.last_motion_allowed && !bridge.claimed);

        resp_mode.store(0, Ordering::Relaxed);
        bridge.step_once(&state, 1.0).await;
        assert!(bridge.await_center_unlock && !bridge.claimed);

        srv_task.abort();
    }
}
