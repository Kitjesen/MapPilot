//! Teleop WebSocket (deadman watchdog + E-stop gate + disconnect zero-stop) and body command routes.

use std::sync::Arc;
use std::time::{Duration, Instant};

use axum::extract::{Request, State};
use axum::response::Response;
use http::StatusCode;
use hyper::upgrade::Upgraded;
use hyper_util::rt::TokioIo;
use lingtu_nav_client::client::now_unix_ns;
use lingtu_zenoh_bus::generated::enums;
use serde::Deserialize;
use serde_json::{json, Value};

use crate::http_util::{error_response, json_response, JsonBody, OptionalJsonBody};
use crate::state::GatewayState;
use crate::ws::{upgrade_websocket, WsMessage, WsStream};

const MAX_LINEAR_MPS: f64 = 3.0;
const MAX_ANGULAR_RPS: f64 = 4.0;

#[derive(Debug, Default, Deserialize)]
pub struct MotionCommandRequest {
    #[serde(default)]
    pub action: Option<String>,
    #[serde(default, alias = "vx_mps")]
    pub vx: Option<f64>,
    #[serde(default, alias = "vy_mps")]
    pub vy: Option<f64>,
    #[serde(default, alias = "wz_rps", alias = "yaw_rps")]
    pub wz: Option<f64>,
    #[serde(default)]
    pub deadman: Option<bool>,
    #[serde(default)]
    pub manual_mode: Option<bool>,
    #[serde(default)]
    pub reason: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct PostureRequest {
    #[serde(default, alias = "action")]
    pub posture: String,
    #[serde(default)]
    pub reason: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct GaitRequest {
    #[serde(default, alias = "profile", alias = "profile_name")]
    pub gait: String,
    #[serde(default)]
    pub reason: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct SpeedRequest {
    #[serde(default, alias = "max_speed", alias = "speed")]
    pub max_speed_mps: Option<f64>,
    #[serde(default)]
    pub scale: Option<f64>,
    #[serde(default)]
    pub reason: Option<String>,
}

pub async fn ws_teleop(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    upgrade_websocket(req, move |ws| handle_teleop_ws(state, ws))
}

struct TeleopCleanupGuard {
    state: Arc<GatewayState>,
    source_id: String,
    epoch: u64,
    seq: u64,
}

impl Drop for TeleopCleanupGuard {
    fn drop(&mut self) {
        self.seq = self.seq.saturating_add(1);
        let _ = self.state.backend.send_operator_sample(
            &self.source_id,
            self.epoch,
            self.seq,
            0.0,
            0.0,
            0.0,
            false,
            false,
            150,
        );
        let _ = self.state.backend.send_operator_control(
            &self.source_id,
            self.epoch,
            self.seq.saturating_add(1),
            enums::OperatorMotionAction::RELEASE,
            500,
            "teleop websocket disconnected",
        );
        {
            let mut tel = self.state.telemetry.write();
            tel.teleop.active_sessions = tel.teleop.active_sessions.saturating_sub(1);
            if tel.teleop.active_sessions == 0 {
                tel.teleop.active_source_id = None;
            }
            tel.teleop.last_vx = 0.0;
            tel.teleop.last_vy = 0.0;
            tel.teleop.last_wz = 0.0;
            tel.teleop.deadman_active = false;
            tel.safety.zero_output = true;
        }
        self.state.dec_ws_connections();
    }
}

async fn handle_teleop_ws(state: Arc<GatewayState>, ws: WsStream<TokioIo<Upgraded>>) {
    let source_id = format!("web-teleop-{}", uuid::Uuid::new_v4());
    let epoch = now_unix_ns().max(1);
    let deadman_timeout = Duration::from_millis(state.config.teleop_deadman_ms.max(50));

    state.inc_ws_connections();
    {
        let mut tel = state.telemetry.write();
        tel.teleop.active_sessions += 1;
        tel.teleop.active_source_id = Some(source_id.clone());
    }
    let _ = state.backend.send_operator_control(
        &source_id,
        epoch,
        1,
        enums::OperatorMotionAction::CLAIM,
        (state.config.teleop_deadman_ms.max(200) * 2) as u32,
        "teleop websocket connected",
    );

    let mut cleanup = TeleopCleanupGuard {
        state: Arc::clone(&state),
        source_id: source_id.clone(),
        epoch,
        seq: 1,
    };

    let (mut reader, mut writer) = ws.split();
    let mut input_window: u64 = 1;
    let mut motion_active = false;
    let claim_ttl_ms = (state.config.teleop_deadman_ms.max(500) * 3).min(5000) as u32;
    let claim_renew_interval = Duration::from_millis((claim_ttl_ms / 3).max(150) as u64);
    let mut last_claim_at = Instant::now();
    let mut watchdog_deadline = tokio::time::Instant::now() + Duration::from_secs(86_400);

    let _ = writer
        .send_text(
            &json!({
                "type": "ready",
                "source_id": source_id,
                "deadman_timeout_ms": state.config.teleop_deadman_ms,
                "estop": state.is_estop_latched(),
            })
            .to_string(),
        )
        .await;

    loop {
        tokio::select! {
            _ = tokio::time::sleep_until(watchdog_deadline), if motion_active => {
                // Deadman timeout elapsed without a fresh velocity frame: force zero speed.
                motion_active = false;
                watchdog_deadline = tokio::time::Instant::now() + Duration::from_secs(86_400);
                cleanup.seq = cleanup.seq.saturating_add(1);
                let _ = state.backend.send_operator_sample(
                    &source_id,
                    epoch,
                    cleanup.seq,
                    0.0,
                    0.0,
                    0.0,
                    false,
                    false,
                    150,
                );
                {
                    let mut tel = state.telemetry.write();
                    tel.teleop.last_vx = 0.0;
                    tel.teleop.last_vy = 0.0;
                    tel.teleop.last_wz = 0.0;
                    tel.teleop.deadman_active = false;
                    tel.safety.zero_output = true;
                }
                let _ = writer.send_text(&json!({
                    "type": "deadman_timeout",
                    "vx": 0.0,
                    "vy": 0.0,
                    "wz": 0.0,
                }).to_string()).await;
            }
            msg_res = reader.read_message() => {
                let msg = match msg_res {
                    Ok(Some(m)) => m,
                    Ok(None) | Err(_) => break,
                };
                match msg {
                    WsMessage::Ping(payload) => {
                        if writer.send_pong(&payload).await.is_err() {
                            break;
                        }
                    }
                    WsMessage::Pong(_) => {}
                    WsMessage::Close(_) => {
                        let _ = writer.send_close(1000, "bye").await;
                        break;
                    }
                    WsMessage::Binary(_) => {}
                    WsMessage::Text(text) => {
                        let Ok(val) = serde_json::from_str::<Value>(&text) else {
                            let _ = writer.send_text(&json!({
                                "type": "control_rejected",
                                "accepted": false,
                                "reason": "invalid_json",
                            }).to_string()).await;
                            continue;
                        };
                        let msg_type = val.get("type").and_then(Value::as_str).unwrap_or("velocity");
                        match msg_type {
                            "ping" => {
                                let _ = writer.send_text(&json!({"type": "pong"}).to_string()).await;
                            }
                            "input_request" => {
                                input_window = input_window.saturating_add(1);
                                let _ = writer.send_text(&json!({
                                    "type": "input_ack",
                                    "accepted": !state.is_estop_latched(),
                                    "input_window": input_window,
                                    "source_id": source_id,
                                    "reason": if state.is_estop_latched() { "estop_latched" } else { "ok" },
                                }).to_string()).await;
                            }
                            "stop" | "release" => {
                                motion_active = false;
                                watchdog_deadline = tokio::time::Instant::now() + Duration::from_secs(86_400);
                                cleanup.seq = cleanup.seq.saturating_add(1);
                                let _ = state.backend.send_operator_sample(
                                    &source_id,
                                    epoch,
                                    cleanup.seq,
                                    0.0,
                                    0.0,
                                    0.0,
                                    false,
                                    false,
                                    150,
                                );
                                {
                                    let mut tel = state.telemetry.write();
                                    tel.teleop.last_vx = 0.0;
                                    tel.teleop.last_vy = 0.0;
                                    tel.teleop.last_wz = 0.0;
                                    tel.teleop.deadman_active = false;
                                    tel.safety.zero_output = true;
                                }
                                let _ = writer.send_text(&json!({
                                    "type": "control_ack",
                                    "accepted": true,
                                    "vx": 0.0,
                                    "vy": 0.0,
                                    "wz": 0.0,
                                }).to_string()).await;
                            }
                            _ => {
                                let vx = val.get("vx").or_else(|| val.get("vx_mps")).and_then(Value::as_f64).unwrap_or(0.0);
                                let vy = val.get("vy").or_else(|| val.get("vy_mps")).and_then(Value::as_f64).unwrap_or(0.0);
                                let wz = val.get("wz").or_else(|| val.get("yaw_rps")).or_else(|| val.get("wz_rps")).and_then(Value::as_f64).unwrap_or(0.0);
                                if !vx.is_finite() || !vy.is_finite() || !wz.is_finite() {
                                    let _ = writer.send_text(&json!({
                                        "type": "control_rejected",
                                        "accepted": false,
                                        "reason": "non_finite_velocity",
                                    }).to_string()).await;
                                    continue;
                                }

                                let speed_scale = state.telemetry.read().safety.speed_scale.clamp(0.1, 2.0);
                                let clamped_vx = (vx * speed_scale).clamp(-MAX_LINEAR_MPS, MAX_LINEAR_MPS);
                                let clamped_vy = (vy * speed_scale).clamp(-MAX_LINEAR_MPS, MAX_LINEAR_MPS);
                                let clamped_wz = (wz * speed_scale).clamp(-MAX_ANGULAR_RPS, MAX_ANGULAR_RPS);
                                let deadman = val.get("deadman").and_then(Value::as_bool).unwrap_or(true);
                                let manual_mode = val.get("manual_mode").and_then(Value::as_bool).unwrap_or(false);

                                if state.is_estop_latched() {
                                    motion_active = false;
                                    cleanup.seq = cleanup.seq.saturating_add(1);
                                    let _ = state.backend.send_operator_sample(
                                        &source_id,
                                        epoch,
                                        cleanup.seq,
                                        0.0,
                                        0.0,
                                        0.0,
                                        false,
                                        false,
                                        150,
                                    );
                                    let _ = writer.send_text(&json!({
                                        "type": "control_rejected",
                                        "accepted": false,
                                        "reason": "estop_latched",
                                        "estop": true,
                                    }).to_string()).await;
                                    continue;
                                }

                                let (out_vx, out_vy, out_wz) = if deadman {
                                    (clamped_vx, clamped_vy, clamped_wz)
                                } else {
                                    (0.0, 0.0, 0.0)
                                };

                                // Renew navd operator lease before its TTL expires so sustained
                                // teleop is never silently dropped by OperatorAuthority.
                                if last_claim_at.elapsed() >= claim_renew_interval {
                                    cleanup.seq = cleanup.seq.saturating_add(1);
                                    let _ = state.backend.send_operator_control(
                                        &source_id,
                                        epoch,
                                        cleanup.seq,
                                        enums::OperatorMotionAction::CLAIM,
                                        claim_ttl_ms,
                                        "teleop websocket lease renew",
                                    );
                                    last_claim_at = Instant::now();
                                }

                                cleanup.seq = cleanup.seq.saturating_add(1);
                                let freshness_ms = state.config.teleop_deadman_ms.clamp(50, 5000) as u32;
                                let _ = state.backend.send_operator_sample(
                                    &source_id,
                                    epoch,
                                    cleanup.seq,
                                    out_vx,
                                    out_vy,
                                    out_wz,
                                    deadman,
                                    manual_mode,
                                    freshness_ms,
                                );

                                let is_nonzero = out_vx.abs() > 1e-6 || out_vy.abs() > 1e-6 || out_wz.abs() > 1e-6;
                                {
                                    let mut tel = state.telemetry.write();
                                    tel.teleop.last_vx = out_vx;
                                    tel.teleop.last_vy = out_vy;
                                    tel.teleop.last_wz = out_wz;
                                    tel.teleop.deadman_active = deadman && is_nonzero;
                                    tel.teleop.manual_mode = manual_mode;
                                    tel.teleop.last_cmd_at = Some(Instant::now());
                                    tel.safety.zero_output = !is_nonzero;
                                }

                                if is_nonzero {
                                    motion_active = true;
                                    watchdog_deadline = tokio::time::Instant::now() + deadman_timeout;
                                } else {
                                    motion_active = false;
                                    watchdog_deadline = tokio::time::Instant::now() + Duration::from_secs(86_400);
                                }

                                let _ = writer.send_text(&json!({
                                    "type": "control_ack",
                                    "accepted": true,
                                    "sequence": cleanup.seq,
                                    "input_window": input_window,
                                    "vx": out_vx,
                                    "vy": out_vy,
                                    "wz": out_wz,
                                    "deadman": deadman,
                                }).to_string()).await;
                            }
                        }
                    }
                }
            }
        }
    }
    // `cleanup` drop enforces zero-speed sample & RELEASE even on abrupt disconnect.
}

pub async fn post_command_motion(
    State(state): State<Arc<GatewayState>>,
    JsonBody(req): JsonBody<MotionCommandRequest>,
) -> Response {
    if let Some(action) = req.action.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
        return dispatch_posture_action(&state, action, req.reason.as_deref()).await;
    }

    let vx = req.vx.unwrap_or(0.0);
    let vy = req.vy.unwrap_or(0.0);
    let wz = req.wz.unwrap_or(0.0);
    if !vx.is_finite() || !vy.is_finite() || !wz.is_finite() {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_velocity",
            "vx, vy, wz must be finite numbers",
        );
    }
    let is_nonzero = vx.abs() > 1e-6 || vy.abs() > 1e-6 || wz.abs() > 1e-6;
    if is_nonzero && state.is_estop_latched() {
        return error_response(
            StatusCode::CONFLICT,
            "estop_latched",
            "Motion blocked while E-stop is latched",
        );
    }

    let clamped_vx = vx.clamp(-MAX_LINEAR_MPS, MAX_LINEAR_MPS);
    let clamped_vy = vy.clamp(-MAX_LINEAR_MPS, MAX_LINEAR_MPS);
    let clamped_wz = wz.clamp(-MAX_ANGULAR_RPS, MAX_ANGULAR_RPS);
    let deadman = req.deadman.unwrap_or(is_nonzero);
    let manual = req.manual_mode.unwrap_or(false);
    let backend = Arc::clone(&state.backend);
    let epoch = state.http_motion_epoch;
    let claim_seq = state
        .http_motion_seq
        .fetch_add(2, std::sync::atomic::Ordering::Relaxed);
    let sample_seq = claim_seq.saturating_add(1);
    let res = tokio::task::spawn_blocking(move || {
        backend.send_operator_control(
            "gateway-http-motion",
            epoch,
            claim_seq,
            enums::OperatorMotionAction::CLAIM,
            1500,
            "http motion command",
        )?;
        backend.send_operator_sample(
            "gateway-http-motion",
            epoch,
            sample_seq,
            clamped_vx,
            clamped_vy,
            clamped_wz,
            deadman,
            manual,
            500,
        )
    })
    .await;

    match res {
        Ok(Ok(())) => {
            {
                let mut tel = state.telemetry.write();
                tel.teleop.last_vx = clamped_vx;
                tel.teleop.last_vy = clamped_vy;
                tel.teleop.last_wz = clamped_wz;
                tel.teleop.last_cmd_at = Some(Instant::now());
                tel.safety.zero_output = !is_nonzero;
            }
            json_response(
                StatusCode::OK,
                json!({
                    "ok": true,
                    "accepted": true,
                    "vx": clamped_vx,
                    "vy": clamped_vy,
                    "wz": clamped_wz,
                }),
            )
        }
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "motion_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "motion_error",
            format!("motion task failed: {err}"),
        ),
    }
}

pub async fn post_command_posture(
    State(state): State<Arc<GatewayState>>,
    JsonBody(req): JsonBody<PostureRequest>,
) -> Response {
    dispatch_posture_action(&state, &req.posture, req.reason.as_deref()).await
}

pub async fn post_motion_stand(State(state): State<Arc<GatewayState>>) -> Response {
    dispatch_posture_action(&state, "stand", Some("operator stand")).await
}

pub async fn post_motion_sit(State(state): State<Arc<GatewayState>>) -> Response {
    dispatch_posture_action(&state, "sit", Some("operator sit")).await
}

pub async fn post_motors_enable(State(state): State<Arc<GatewayState>>) -> Response {
    dispatch_posture_action(&state, "enable_motors", Some("operator enable motors")).await
}

pub async fn post_motors_disable(State(state): State<Arc<GatewayState>>) -> Response {
    dispatch_posture_action(&state, "disable_motors", Some("operator disable motors")).await
}

async fn dispatch_posture_action(
    state: &Arc<GatewayState>,
    action: &str,
    reason: Option<&str>,
) -> Response {
    let norm = action.trim().to_ascii_lowercase();
    let (kind, blocks_on_estop, posture_label, motors_state) = match norm.as_str() {
        "stand" | "stand_up" | "recovery_stand" => (
            enums::NavigationCommandKind::STAND,
            true,
            Some("stand"),
            None,
        ),
        "sit" | "sit_down" | "lie" | "crouch" => {
            (enums::NavigationCommandKind::SIT, false, Some("sit"), None)
        }
        "enable_motors" | "motors_enable" | "enable" => (
            enums::NavigationCommandKind::ENABLE_MOTORS,
            true,
            None,
            Some(true),
        ),
        "disable_motors" | "motors_disable" | "disable" | "damp" => (
            enums::NavigationCommandKind::DISABLE_MOTORS,
            false,
            Some("damped"),
            Some(false),
        ),
        "stop" => (enums::NavigationCommandKind::STOP, false, None, None),
        _ => {
            return error_response(
                StatusCode::BAD_REQUEST,
                "invalid_posture",
                format!("Unsupported posture/action '{action}'"),
            );
        }
    };

    if blocks_on_estop && state.is_estop_latched() {
        return error_response(
            StatusCode::CONFLICT,
            "estop_latched",
            format!("Action '{norm}' blocked while E-stop is latched"),
        );
    }

    let backend = Arc::clone(&state.backend);
    let reason_owned = reason.unwrap_or(&norm).to_owned();
    let res = tokio::task::spawn_blocking(move || backend.send_nav_simple(kind, "", &reason_owned))
        .await;

    match res {
        Ok(Ok(outcome)) if outcome.accepted => {
            {
                let mut tel = state.telemetry.write();
                if let Some(p) = posture_label {
                    tel.safety.posture = p.to_owned();
                    tel.safety.fsm = p.to_owned();
                }
                if let Some(m) = motors_state {
                    tel.safety.motors_enabled = m;
                }
                tel.safety.updated_at = Some(Instant::now());
            }
            state.emit_event("safety", state.safety_json());
            json_response(
                StatusCode::OK,
                json!({
                    "ok": true,
                    "accepted": true,
                    "action": norm,
                    "request_id": outcome.request_id,
                    "reason": outcome.reason,
                }),
            )
        }
        Ok(Ok(outcome)) => error_response(StatusCode::CONFLICT, "posture_rejected", outcome.reason),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "posture_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "posture_error",
            format!("posture task failed: {err}"),
        ),
    }
}

pub async fn post_command_gait(
    State(state): State<Arc<GatewayState>>,
    JsonBody(req): JsonBody<GaitRequest>,
) -> Response {
    let gait = req.gait.trim().to_ascii_lowercase();
    if gait.is_empty() || gait.len() > 64 {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_gait",
            "gait/profile name is required",
        );
    }
    if state.is_estop_latched() {
        return error_response(
            StatusCode::CONFLICT,
            "estop_latched",
            "Cannot switch gait while E-stop is latched",
        );
    }
    let backend = Arc::clone(&state.backend);
    let reason = req.reason.unwrap_or_else(|| format!("switch gait to {gait}"));
    let gait_clone = gait.clone();
    let res = tokio::task::spawn_blocking(move || backend.switch_profile(&gait_clone, &reason)).await;

    match res {
        Ok(Ok(outcome)) if outcome.accepted => {
            state.telemetry.write().safety.gait = gait.clone();
            state.emit_event("safety", state.safety_json());
            json_response(
                StatusCode::OK,
                json!({
                    "ok": true,
                    "accepted": true,
                    "gait": gait,
                    "request_id": outcome.request_id,
                }),
            )
        }
        Ok(Ok(outcome)) => error_response(StatusCode::CONFLICT, "gait_rejected", outcome.reason),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "gait_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "gait_error",
            format!("gait task failed: {err}"),
        ),
    }
}

pub async fn post_command_speed(
    State(state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<SpeedRequest>,
) -> Response {
    let scale = req.scale.unwrap_or(1.0);
    let max_speed = req.max_speed_mps.unwrap_or(scale);
    if !scale.is_finite() || !max_speed.is_finite() || max_speed <= 0.0 || max_speed > 5.0 {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_speed",
            "speed limit must be finite and within (0.0, 5.0] m/s",
        );
    }
    let backend = Arc::clone(&state.backend);
    let reason = req
        .reason
        .unwrap_or_else(|| format!("set speed limit {max_speed:.2}"));
    let res = tokio::task::spawn_blocking(move || backend.set_speed_limit(max_speed, &reason)).await;

    match res {
        Ok(Ok(outcome)) if outcome.accepted => {
            {
                let mut tel = state.telemetry.write();
                tel.safety.speed_limit_mps = max_speed;
                if let Some(s) = req.scale {
                    tel.safety.speed_scale = s.clamp(0.1, 2.0);
                }
            }
            state.emit_event("safety", state.safety_json());
            json_response(
                StatusCode::OK,
                json!({
                    "ok": true,
                    "accepted": true,
                    "max_speed_mps": max_speed,
                    "speed_scale": state.telemetry.read().safety.speed_scale,
                    "request_id": outcome.request_id,
                }),
            )
        }
        Ok(Ok(outcome)) => error_response(StatusCode::CONFLICT, "speed_rejected", outcome.reason),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "speed_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "speed_error",
            format!("speed task failed: {err}"),
        ),
    }
}
