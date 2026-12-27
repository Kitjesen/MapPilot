//! Teleop WebSocket (deadman watchdog + E-stop gate + disconnect zero-stop) and body command routes.

use std::sync::Arc;
use std::time::{Duration, Instant};

use axum::extract::{Request, State};
use axum::response::Response;
use http::{HeaderMap, StatusCode};
use hyper::upgrade::Upgraded;
use hyper_util::rt::TokioIo;
use lingtu_nav_client::client::now_unix_ns;
use lingtu_zenoh_bus::generated::enums;
use serde::Deserialize;
use serde_json::{json, Value};

use crate::http_util::{
    caller_client_id, error_response, header_client_id, json_response, parse_query_map, JsonBody,
    OptionalJsonBody,
};
use crate::state::{ActiveTeleopSession, GatewayState};
use crate::ws::{upgrade_websocket, WsMessage, WsStream};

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
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct PostureRequest {
    #[serde(default, alias = "action")]
    pub posture: String,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct GaitRequest {
    #[serde(default, alias = "profile", alias = "profile_name")]
    pub gait: String,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct SpeedRequest {
    #[serde(default, alias = "max_speed", alias = "speed")]
    pub max_speed_mps: Option<f64>,
    #[serde(default)]
    pub scale: Option<f64>,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

pub async fn ws_teleop(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    let query = parse_query_map(req.uri());
    let client_id = query
        .get("client_id")
        .map(|s| s.trim())
        .filter(|s| !s.is_empty())
        .or_else(|| header_client_id(req.headers()))
        .map(str::to_owned);
    let takeover = matches!(
        query.get("takeover").map(|s| s.to_ascii_lowercase()).as_deref(),
        Some("1" | "true" | "yes")
    );
    upgrade_websocket(req, move |ws| handle_teleop_ws(state, ws, client_id, takeover))
}

struct TeleopCleanupGuard {
    state: Arc<GatewayState>,
    source_id: String,
    epoch: u64,
    seq: u64,
    claimed: bool,
}

impl Drop for TeleopCleanupGuard {
    fn drop(&mut self) {
        let is_active_owner = {
            let mut slot = self.state.active_teleop.lock();
            if slot.as_ref().is_some_and(|s| s.source_id == self.source_id) {
                *slot = None;
                true
            } else {
                false
            }
        };
        self.seq = self.seq.saturating_add(1);
        if is_active_owner && self.claimed {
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
        }
        if self.claimed {
            let _ = self.state.backend.send_operator_control(
                &self.source_id,
                self.epoch,
                self.seq.saturating_add(1),
                enums::OperatorMotionAction::RELEASE,
                500,
                if is_active_owner {
                    "teleop websocket disconnected"
                } else {
                    "teleop websocket displaced"
                },
            );
        }
        {
            let mut tel = self.state.telemetry.write();
            tel.teleop.active_sessions = tel.teleop.active_sessions.saturating_sub(1);
            if is_active_owner {
                if tel.teleop.active_source_id.as_deref() == Some(self.source_id.as_str()) {
                    tel.teleop.active_source_id = None;
                }
                if self.claimed {
                    tel.teleop.last_vx = 0.0;
                    tel.teleop.last_vy = 0.0;
                    tel.teleop.last_wz = 0.0;
                    tel.teleop.deadman_active = false;
                    tel.safety.zero_output = true;
                }
            }
        }
        self.state.dec_ws_connections();
    }
}

fn authority_holder_from_reason(reason: &str) -> Option<&str> {
    reason
        .strip_prefix("authority_held_by:")
        .filter(|s| !s.is_empty())
}

fn rejected_json(request_id: Option<&str>, code: &str, message: &str, estop: bool) -> String {
    let mut obj = serde_json::Map::new();
    obj.insert("type".to_owned(), json!("control_rejected"));
    obj.insert("accepted".to_owned(), json!(false));
    obj.insert("error".to_owned(), json!(code));
    obj.insert("reason".to_owned(), json!(code));
    obj.insert("message".to_owned(), json!(message));
    if estop {
        obj.insert("estop".to_owned(), json!(true));
    }
    if let Some(rid) = request_id {
        obj.insert("request_id".to_owned(), json!(rid));
    }
    Value::Object(obj).to_string()
}

fn authority_rejected_ws_json(request_id: Option<&str>, reason: &str, estop: bool) -> String {
    let mut obj = serde_json::Map::new();
    obj.insert("type".to_owned(), json!("control_rejected"));
    obj.insert("accepted".to_owned(), json!(false));
    if let Some(holder) = authority_holder_from_reason(reason) {
        obj.insert("error".to_owned(), json!("external_control_in_use"));
        obj.insert("authority_holder".to_owned(), json!(holder));
        obj.insert(
            "message".to_owned(),
            json!(format!("Operator control is currently held by {holder}")),
        );
    } else {
        obj.insert("error".to_owned(), json!("operator_authority_rejected"));
        obj.insert("message".to_owned(), json!(reason));
    }
    obj.insert("reason".to_owned(), json!(reason));
    if estop {
        obj.insert("estop".to_owned(), json!(true));
    }
    if let Some(rid) = request_id {
        obj.insert("request_id".to_owned(), json!(rid));
    }
    Value::Object(obj).to_string()
}

async fn handle_teleop_ws(
    state: Arc<GatewayState>,
    ws: WsStream<TokioIo<Upgraded>>,
    caller_client_id: Option<String>,
    takeover: bool,
) {
    let (mut reader, mut writer) = ws.split();

    if state.check_control_lease(caller_client_id.as_deref()).is_err() {
        let _ = writer
            .send_text(&rejected_json(
                None,
                "control_in_use",
                "Control lease is held by another client",
                false,
            ))
            .await;
        let _ = writer.send_close(4409, "control_in_use").await;
        return;
    }

    let source_id = format!("web-teleop-{}", uuid::Uuid::new_v4());
    let effective_client = caller_client_id
        .clone()
        .unwrap_or_else(|| source_id.clone());
    let (takeover_tx, mut takeover_rx) = tokio::sync::oneshot::channel::<()>();

    let slot_res = {
        let mut slot = state.active_teleop.lock();
        if let Some(existing) = slot.as_mut() {
            if !takeover {
                Err(())
            } else {
                let old = existing.takeover_tx.take();
                *slot = Some(ActiveTeleopSession {
                    source_id: source_id.clone(),
                    client_id: effective_client.clone(),
                    takeover_tx: Some(takeover_tx),
                });
                Ok(old)
            }
        } else {
            *slot = Some(ActiveTeleopSession {
                source_id: source_id.clone(),
                client_id: effective_client.clone(),
                takeover_tx: Some(takeover_tx),
            });
            Ok(None)
        }
    };
    let displaced_tx = match slot_res {
        Ok(old) => old,
        Err(()) => {
            let _ = writer
                .send_text(&rejected_json(
                    None,
                    "control_in_use",
                    "Teleop control is held by another operator",
                    false,
                ))
                .await;
            let _ = writer.send_close(4409, "control_in_use").await;
            return;
        }
    };
    if let Some(tx) = displaced_tx {
        let _ = tx.send(());
    }

    let epoch = now_unix_ns().max(1);
    let deadman_timeout = Duration::from_millis(state.config.teleop_deadman_ms.max(50));
    let claim_ttl_ms = (state.config.teleop_deadman_ms.max(500) * 3).min(5000) as u32;

    state.inc_ws_connections();
    let init_authority_epoch = state.telemetry.read().teleop.authority_epoch;
    let init_backend = Arc::clone(&state.backend);
    let init_source = source_id.clone();
    let init_claim = tokio::task::spawn_blocking(move || {
        init_backend.send_operator_control(
            &init_source,
            epoch,
            1,
            enums::OperatorMotionAction::CLAIM,
            claim_ttl_ms,
            "teleop websocket connected",
        )
    })
    .await;
    let (mut has_navd_claim, init_reject_reason) = match init_claim {
        Ok(Ok(outcome)) if outcome.accepted => (true, None),
        Ok(Ok(outcome)) => (false, Some(outcome.reason)),
        Ok(Err(err)) => (false, Some(err)),
        Err(err) => (false, Some(format!("claim_task_error: {err}"))),
    };
    let mut observed_authority_epoch = init_authority_epoch;
    {
        let mut tel = state.telemetry.write();
        tel.teleop.active_sessions += 1;
        if has_navd_claim {
            tel.teleop.active_source_id = Some(source_id.clone());
        }
    }

    let mut cleanup = TeleopCleanupGuard {
        state: Arc::clone(&state),
        source_id: source_id.clone(),
        epoch,
        seq: 1,
        claimed: has_navd_claim,
    };

    let mut input_window_seq: u64 = 0;
    let mut motion_active = false;
    // Track navd's lease horizon; handle_sample extends it on every velocity sample so
    // continuous driving never triggers a blocking CLAIM RPC.
    let mut lease_expires_at = if has_navd_claim {
        Instant::now() + Duration::from_millis(claim_ttl_ms as u64)
    } else {
        Instant::now()
    };
    let mut watchdog_deadline = tokio::time::Instant::now() + Duration::from_secs(86_400);

    let mut ready_obj = serde_json::Map::new();
    ready_obj.insert("type".to_owned(), json!("ready"));
    ready_obj.insert("source_id".to_owned(), json!(source_id));
    ready_obj.insert("client_id".to_owned(), json!(effective_client));
    ready_obj.insert(
        "deadman_timeout_ms".to_owned(),
        json!(state.config.teleop_deadman_ms),
    );
    ready_obj.insert("estop".to_owned(), json!(state.is_estop_latched()));
    ready_obj.insert("authority_accepted".to_owned(), json!(has_navd_claim));
    if let Some(ref rej) = init_reject_reason {
        ready_obj.insert("authority_reason".to_owned(), json!(rej));
        if let Some(holder) = authority_holder_from_reason(rej) {
            ready_obj.insert("authority_holder".to_owned(), json!(holder));
        }
    }
    let _ = writer.send_text(&Value::Object(ready_obj).to_string()).await;

    loop {
        tokio::select! {
            _ = &mut takeover_rx => {
                let _ = writer
                    .send_text(&rejected_json(
                        None,
                        "control_taken_over",
                        "Teleop control was taken over by another session",
                        false,
                    ))
                    .await;
                let _ = writer.send_close(4410, "control_taken_over").await;
                break;
            }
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
                            let _ = writer.send_text(&rejected_json(
                                None,
                                "invalid_json",
                                "Teleop message must be valid JSON",
                                false,
                            )).await;
                            continue;
                        };
                        let request_id = val.get("request_id").and_then(Value::as_str);
                        let msg_type = val.get("type").and_then(Value::as_str).unwrap_or("velocity");
                        match msg_type {
                            "ping" => {
                                let _ = writer.send_text(&json!({
                                    "type": "pong",
                                    "request_id": request_id,
                                }).to_string()).await;
                            }
                            "input_request" => {
                                if state.check_control_lease(caller_client_id.as_deref()).is_err() {
                                    let _ = writer.send_text(&rejected_json(
                                        request_id,
                                        "control_in_use",
                                        "Control lease is held by another client",
                                        false,
                                    )).await;
                                    continue;
                                }
                                if state.is_estop_latched() {
                                    let _ = writer.send_text(&rejected_json(
                                        request_id,
                                        "safety_stop",
                                        "E-stop is latched",
                                        true,
                                    )).await;
                                    continue;
                                }
                                input_window_seq = input_window_seq.saturating_add(1);
                                let token = format!("iw-{epoch}-{input_window_seq}");
                                let mut reply = serde_json::Map::new();
                                reply.insert("type".to_owned(), json!("input_ack"));
                                reply.insert("accepted".to_owned(), json!(true));
                                reply.insert("input_window".to_owned(), json!(token));
                                reply.insert("source_id".to_owned(), json!(source_id));
                                reply.insert("reason".to_owned(), json!("ok"));
                                if let Some(rid) = request_id {
                                    reply.insert("request_id".to_owned(), json!(rid));
                                }
                                let _ = writer.send_text(&Value::Object(reply).to_string()).await;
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
                                let mut reply = serde_json::Map::new();
                                reply.insert("type".to_owned(), json!("control_ack"));
                                reply.insert("accepted".to_owned(), json!(true));
                                reply.insert("vx".to_owned(), json!(0.0));
                                reply.insert("vy".to_owned(), json!(0.0));
                                reply.insert("wz".to_owned(), json!(0.0));
                                if let Some(rid) = request_id {
                                    reply.insert("request_id".to_owned(), json!(rid));
                                }
                                let _ = writer.send_text(&Value::Object(reply).to_string()).await;
                            }
                            _ => {
                                let vx = val.get("vx").or_else(|| val.get("vx_mps")).and_then(Value::as_f64).unwrap_or(0.0);
                                let vy = val.get("vy").or_else(|| val.get("vy_mps")).and_then(Value::as_f64).unwrap_or(0.0);
                                let wz = val.get("wz").or_else(|| val.get("yaw_rps")).or_else(|| val.get("wz_rps")).and_then(Value::as_f64).unwrap_or(0.0);
                                if !vx.is_finite() || !vy.is_finite() || !wz.is_finite() {
                                    let _ = writer.send_text(&rejected_json(
                                        request_id,
                                        "non_finite_velocity",
                                        "Velocity components must be finite",
                                        false,
                                    )).await;
                                    continue;
                                }

                                let deadman = val.get("deadman").and_then(Value::as_bool).unwrap_or(true);
                                let manual_mode = val.get("manual_mode").and_then(Value::as_bool).unwrap_or(false);

                                if deadman && state.check_control_lease(caller_client_id.as_deref()).is_err() {
                                    let _ = writer.send_text(&rejected_json(
                                        request_id,
                                        "control_in_use",
                                        "Control lease is held by another client",
                                        false,
                                    )).await;
                                    continue;
                                }

                                if state.is_estop_latched() {
                                    has_navd_claim = false;
                                    cleanup.claimed = false;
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
                                    let _ = writer.send_text(&rejected_json(
                                        request_id,
                                        "safety_stop",
                                        "E-stop is latched",
                                        true,
                                    )).await;
                                    continue;
                                }

                                let (out_vx, out_vy, out_wz) = if deadman {
                                    (vx, vy, wz)
                                } else {
                                    (0.0, 0.0, 0.0)
                                };

                                // Invalidate local claim cache whenever estop/stop/mode/posture or
                                // another operator changed navd's authority holder.
                                let (cur_authority_epoch, holder_mismatch) = {
                                    let tel = state.telemetry.read();
                                    let mismatch = tel
                                        .teleop
                                        .active_source_id
                                        .as_deref()
                                        .is_some_and(|id| id != source_id.as_str());
                                    (tel.teleop.authority_epoch, mismatch)
                                };
                                if cur_authority_epoch != observed_authority_epoch || holder_mismatch {
                                    has_navd_claim = false;
                                    cleanup.claimed = false;
                                }

                                // Re-claim only if initial CLAIM failed, authority was invalidated,
                                // or the session sat idle past navd's lease TTL.
                                if !has_navd_claim || Instant::now() >= lease_expires_at {
                                    let claim_epoch = state.telemetry.read().teleop.authority_epoch;
                                    cleanup.seq = cleanup.seq.saturating_add(1);
                                    let claim_seq = cleanup.seq;
                                    let claim_backend = Arc::clone(&state.backend);
                                    let claim_src = source_id.clone();
                                    let claim_res = tokio::task::spawn_blocking(move || {
                                        claim_backend.send_operator_control(
                                            &claim_src,
                                            epoch,
                                            claim_seq,
                                            enums::OperatorMotionAction::CLAIM,
                                            claim_ttl_ms,
                                            "teleop websocket claim",
                                        )
                                    })
                                    .await;
                                    match claim_res {
                                        Ok(Ok(outcome)) if outcome.accepted => {
                                            has_navd_claim = true;
                                            cleanup.claimed = true;
                                            observed_authority_epoch = claim_epoch;
                                            lease_expires_at = Instant::now()
                                                + Duration::from_millis(claim_ttl_ms as u64);
                                        }
                                        Ok(Ok(outcome)) => {
                                            has_navd_claim = false;
                                            cleanup.claimed = false;
                                            motion_active = false;
                                            watchdog_deadline =
                                                tokio::time::Instant::now() + Duration::from_secs(86_400);
                                            let _ = writer
                                                .send_text(&authority_rejected_ws_json(
                                                    request_id,
                                                    &outcome.reason,
                                                    state.is_estop_latched(),
                                                ))
                                                .await;
                                            continue;
                                        }
                                        Ok(Err(err)) => {
                                            has_navd_claim = false;
                                            cleanup.claimed = false;
                                            motion_active = false;
                                            watchdog_deadline =
                                                tokio::time::Instant::now() + Duration::from_secs(86_400);
                                            let _ = writer
                                                .send_text(&rejected_json(
                                                    request_id,
                                                    "authority_claim_failed",
                                                    &err,
                                                    state.is_estop_latched(),
                                                ))
                                                .await;
                                            continue;
                                        }
                                        Err(err) => {
                                            has_navd_claim = false;
                                            cleanup.claimed = false;
                                            motion_active = false;
                                            watchdog_deadline =
                                                tokio::time::Instant::now() + Duration::from_secs(86_400);
                                            let _ = writer
                                                .send_text(&rejected_json(
                                                    request_id,
                                                    "authority_claim_failed",
                                                    &format!("claim task failed: {err}"),
                                                    state.is_estop_latched(),
                                                ))
                                                .await;
                                            continue;
                                        }
                                    }
                                }

                                cleanup.seq = cleanup.seq.saturating_add(1);
                                let freshness_ms = state.config.teleop_deadman_ms.clamp(50, 5000) as u32;
                                if let Err(err) = state.backend.send_operator_sample(
                                    &source_id,
                                    epoch,
                                    cleanup.seq,
                                    out_vx,
                                    out_vy,
                                    out_wz,
                                    deadman,
                                    manual_mode,
                                    freshness_ms,
                                ) {
                                    has_navd_claim = false;
                                    motion_active = false;
                                    watchdog_deadline =
                                        tokio::time::Instant::now() + Duration::from_secs(86_400);
                                    let _ = writer
                                        .send_text(&rejected_json(
                                            request_id,
                                            "sample_publish_failed",
                                            &err,
                                            state.is_estop_latched(),
                                        ))
                                        .await;
                                    continue;
                                }
                                lease_expires_at = lease_expires_at.max(
                                    Instant::now()
                                        + Duration::from_millis(freshness_ms as u64 + 400),
                                );

                                let is_nonzero = out_vx.abs() > 1e-6 || out_vy.abs() > 1e-6 || out_wz.abs() > 1e-6;
                                {
                                    let mut tel = state.telemetry.write();
                                    tel.teleop.active_source_id = Some(source_id.clone());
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

                                let ack_type = if deadman { "ingress_ack" } else { "control_ack" };
                                let mut reply = serde_json::Map::new();
                                reply.insert("type".to_owned(), json!(ack_type));
                                reply.insert("accepted".to_owned(), json!(true));
                                reply.insert("sequence".to_owned(), json!(cleanup.seq));
                                reply.insert("vx".to_owned(), json!(out_vx));
                                reply.insert("vy".to_owned(), json!(out_vy));
                                reply.insert("wz".to_owned(), json!(out_wz));
                                reply.insert("deadman".to_owned(), json!(deadman));
                                if let Some(rid) = request_id {
                                    reply.insert("request_id".to_owned(), json!(rid));
                                }
                                let _ = writer.send_text(&Value::Object(reply).to_string()).await;
                            }
                        }
                    }
                }
            }
        }
    }
    // `cleanup` drop enforces zero-speed sample & RELEASE when still the active owner.
}

fn is_lease_exempt_posture(action: &str) -> bool {
    matches!(
        action.trim().to_ascii_lowercase().as_str(),
        "damp"
            | "disable_motors"
            | "motors_disable"
            | "disable"
            | "sit"
            | "sit_down"
            | "lie"
            | "crouch"
            | "stop"
    )
}

pub async fn post_command_motion(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<MotionCommandRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Some(action) = req.action.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
        if !is_lease_exempt_posture(action) {
            if let Err(resp) = state.check_control_lease(caller) {
                return resp;
            }
        }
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
    if is_nonzero {
        if let Err(resp) = state.check_control_lease(caller) {
            return resp;
        }
    }
    if is_nonzero && state.is_estop_latched() {
        return error_response(
            StatusCode::CONFLICT,
            "estop_latched",
            "Motion blocked while E-stop is latched",
        );
    }

    let deadman = req.deadman.unwrap_or(is_nonzero);
    let manual = req.manual_mode.unwrap_or(false);
    let backend = Arc::clone(&state.backend);
    let epoch = state.http_motion_epoch;
    let claim_seq = state
        .http_motion_seq
        .fetch_add(3, std::sync::atomic::Ordering::Relaxed);
    let sample_seq = claim_seq.saturating_add(1);
    let release_seq = claim_seq.saturating_add(2);
    let res = tokio::task::spawn_blocking(move || {
        let claim = backend.send_operator_control(
            "gateway-http-motion",
            epoch,
            claim_seq,
            enums::OperatorMotionAction::CLAIM,
            1500,
            "http motion command",
        )?;
        if !claim.accepted {
            return Ok::<_, String>(Some(claim));
        }
        backend.send_operator_sample(
            "gateway-http-motion",
            epoch,
            sample_seq,
            vx,
            vy,
            wz,
            deadman,
            manual,
            500,
        )?;
        if !is_nonzero {
            let _ = backend.send_operator_control(
                "gateway-http-motion",
                epoch,
                release_seq,
                enums::OperatorMotionAction::RELEASE,
                0,
                "http motion zero stop",
            );
        }
        Ok::<_, String>(None)
    })
    .await;

    match res {
        Ok(Ok(None)) => {
            {
                let mut tel = state.telemetry.write();
                tel.teleop.authority_epoch = tel.teleop.authority_epoch.wrapping_add(1);
                tel.teleop.active_source_id = if is_nonzero {
                    Some("gateway-http-motion".to_owned())
                } else {
                    None
                };
                tel.teleop.last_vx = vx;
                tel.teleop.last_vy = vy;
                tel.teleop.last_wz = wz;
                tel.teleop.last_cmd_at = Some(Instant::now());
                tel.safety.zero_output = !is_nonzero;
            }
            json_response(
                StatusCode::OK,
                json!({
                    "ok": true,
                    "accepted": true,
                    "vx": vx,
                    "vy": vy,
                    "wz": wz,
                }),
            )
        }
        Ok(Ok(Some(claim))) => {
            let holder = authority_holder_from_reason(&claim.reason);
            let msg = holder
                .map(|h| format!("Operator control is currently held by {h}"))
                .unwrap_or_else(|| claim.reason.clone());
            json_response(
                StatusCode::CONFLICT,
                json!({
                    "ok": false,
                    "accepted": false,
                    "error": "operator_authority_rejected",
                    "code": "operator_authority_rejected",
                    "reason": claim.reason,
                    "authority_holder": holder,
                    "detail": msg,
                    "message": msg,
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
    headers: HeaderMap,
    JsonBody(req): JsonBody<PostureRequest>,
) -> Response {
    if !is_lease_exempt_posture(&req.posture) {
        let caller = caller_client_id(req.client_id.as_deref(), &headers);
        if let Err(resp) = state.check_control_lease(caller) {
            return resp;
        }
    }
    dispatch_posture_action(&state, &req.posture, req.reason.as_deref()).await
}

pub async fn post_motion_stand(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
) -> Response {
    if let Err(resp) = state.check_control_lease(header_client_id(&headers)) {
        return resp;
    }
    dispatch_posture_action(&state, "stand", Some("operator stand")).await
}

pub async fn post_motion_sit(State(state): State<Arc<GatewayState>>) -> Response {
    dispatch_posture_action(&state, "sit", Some("operator sit")).await
}

pub async fn post_motors_enable(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
) -> Response {
    if let Err(resp) = state.check_control_lease(header_client_id(&headers)) {
        return resp;
    }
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
        "disable_motors" | "motors_disable" | "disable" => (
            enums::NavigationCommandKind::DISABLE_MOTORS,
            false,
            Some("damped"),
            Some(false),
        ),
        "damp" => (
            enums::NavigationCommandKind::DAMP,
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
    state.invalidate_teleop_claims();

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
    headers: HeaderMap,
    JsonBody(req): JsonBody<GaitRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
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
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<SpeedRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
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
                tel.safety.speed_scale = req.scale.map_or(1.0, |s| s.clamp(0.1, 2.0));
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::GatewayConfig;
    use crate::zenoh_bridge::OfflineMockBackend;

    // Posture "damp" must dispatch NavigationCommandKind::DAMP rather than DISABLE_MOTORS.
    #[tokio::test]
    async fn posture_damp_dispatches_damp_kind() {
        let mock = OfflineMockBackend::new();
        let state = GatewayState::new(GatewayConfig::default(), mock.clone());

        let damp_resp = post_command_posture(
            State(Arc::clone(&state)),
            HeaderMap::new(),
            JsonBody(PostureRequest {
                posture: "damp".to_owned(),
                reason: Some("operator damp".to_owned()),
                client_id: None,
            }),
        )
        .await;
        assert_eq!(damp_resp.status(), StatusCode::OK);
        let disable_resp = post_command_posture(
            State(Arc::clone(&state)),
            HeaderMap::new(),
            JsonBody(PostureRequest {
                posture: "disable_motors".to_owned(),
                reason: Some("operator disable".to_owned()),
                client_id: None,
            }),
        )
        .await;
        assert_eq!(disable_resp.status(), StatusCode::OK);

        let cmds = mock.recorded_nav_commands();
        assert_eq!(cmds.len(), 2);
        assert_eq!(cmds[0].0, enums::NavigationCommandKind::DAMP);
        assert_eq!(cmds[1].0, enums::NavigationCommandKind::DISABLE_MOTORS);
        let safety = &state.telemetry.read().safety;
        assert_eq!(safety.posture, "damped");
        assert!(!safety.motors_enabled);
    }

    // Emergency/de-energizing postures bypass HTTP control_lease; stand still enforces it.
    #[tokio::test]
    async fn emergency_postures_bypass_lease() {
        let mock = OfflineMockBackend::new();
        let state = GatewayState::new(GatewayConfig::default(), mock);
        *state.control_lease.write() = Some(crate::state::ControlLease {
            lease_id: "l-1".to_owned(),
            holder: "owner-a".to_owned(),
            expires_at: Instant::now() + Duration::from_secs(60),
            ttl_ms: 60_000,
        });

        for action in ["damp", "disable_motors", "motors_disable", "disable", "sit", "stop"] {
            let p_resp = post_command_posture(
                State(Arc::clone(&state)),
                HeaderMap::new(),
                JsonBody(PostureRequest {
                    posture: action.to_owned(),
                    reason: None,
                    client_id: Some("other-b".to_owned()),
                }),
            )
            .await;
            assert_eq!(p_resp.status(), StatusCode::OK, "posture '{action}' blocked by lease");

            let m_resp = post_command_motion(
                State(Arc::clone(&state)),
                HeaderMap::new(),
                JsonBody(MotionCommandRequest {
                    action: Some(action.to_owned()),
                    client_id: Some("other-b".to_owned()),
                    ..Default::default()
                }),
            )
            .await;
            assert_eq!(m_resp.status(), StatusCode::OK, "motion action '{action}' blocked by lease");
        }

        let sit_resp = post_motion_sit(State(Arc::clone(&state))).await;
        assert_eq!(sit_resp.status(), StatusCode::OK);

        let stand_resp = post_command_posture(
            State(Arc::clone(&state)),
            HeaderMap::new(),
            JsonBody(PostureRequest {
                posture: "stand".to_owned(),
                reason: None,
                client_id: Some("other-b".to_owned()),
            }),
        )
        .await;
        assert_eq!(stand_resp.status(), StatusCode::FORBIDDEN);
    }
}
