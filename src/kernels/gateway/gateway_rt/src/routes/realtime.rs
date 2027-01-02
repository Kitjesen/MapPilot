//! Realtime SSE, binary PCLD v2 cloud WebSocket, video/camera, and reverse-proxy routes.

use std::convert::Infallible;
use std::sync::Arc;
use std::time::Duration;

use axum::body::Body;
use axum::extract::{Path as AxumPath, Request, State};
use axum::response::sse::{Event, KeepAlive, Sse};
use axum::response::{IntoResponse, Response};
use futures_util::Stream;
use http::{header, HeaderValue, StatusCode};
use hyper::upgrade::Upgraded;
use hyper_util::rt::TokioIo;
use serde_json::{json, Value};
use tokio::sync::mpsc;
use tokio_stream::wrappers::ReceiverStream;

use crate::http_util::{error_response, json_response, parse_query_map, unix_now_s};
use crate::proxy::{forward_request, forward_request_origin, probe_upstream_get};
use crate::state::GatewayState;
use crate::ws::{upgrade_websocket, WsMessage, WsStream};

fn build_sse_snapshot_event(state: &GatewayState, event_id: u64, with_retry: bool) -> Event {
    let payload = json!({
        "type": "snapshot",
        "schema_version": 1,
        "event_id": event_id,
        "seq": event_id,
        "ts": unix_now_s(),
        "data": state.snapshot_json(),
    });
    let mut ev = Event::default()
        .id(event_id.to_string())
        .data(payload.to_string());
    if with_retry {
        ev = ev.retry(Duration::from_secs(3));
    }
    ev
}

/// SSE stream (`GET /api/v1/realtime/events` and `GET /api/v1/events`) delivering
/// unnamed JSON envelopes (matching browser `EventSource.onmessage`) with immediate
/// snapshot, lagged resync, and clean task shutdown on disconnect.
pub async fn sse_events(
    State(state): State<Arc<GatewayState>>,
) -> Sse<impl Stream<Item = Result<Event, Infallible>>> {
    let (tx, rx) = mpsc::channel::<Result<Event, Infallible>>(64);
    let mut sub = state.event_tx.subscribe();

    tokio::spawn(async move {
        let init_event = build_sse_snapshot_event(&state, 0, true);
        if tx.send(Ok(init_event)).await.is_err() {
            return;
        }
        loop {
            tokio::select! {
                _ = tx.closed() => break,
                ev = sub.recv() => {
                    match ev {
                        Ok(ev) => {
                            let sse = Event::default()
                                .id(ev.seq.to_string())
                                .data(ev.sse_json.as_ref());
                            if tx.send(Ok(sse)).await.is_err() {
                                break;
                            }
                        }
                        Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {
                            let resync = build_sse_snapshot_event(&state, 0, false);
                            if tx.send(Ok(resync)).await.is_err() {
                                break;
                            }
                        }
                        Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
                    }
                }
            }
        }
    });

    Sse::new(ReceiverStream::new(rx))
        .keep_alive(KeepAlive::new().interval(Duration::from_secs(15)).text("ping"))
}

pub async fn ws_events(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    upgrade_websocket(req, move |ws| handle_events_ws(state, ws))
}

async fn handle_events_ws(state: Arc<GatewayState>, ws: WsStream<TokioIo<Upgraded>>) {
    state.inc_ws_connections();
    let (mut reader, mut writer) = ws.split();
    let mut sub = state.event_tx.subscribe();

    let init = json!({"type": "snapshot", "data": state.snapshot_json()}).to_string();
    if writer.send_text(&init).await.is_err() {
        state.dec_ws_connections();
        return;
    }

    loop {
        tokio::select! {
            ev = sub.recv() => {
                match ev {
                    Ok(item) => {
                        if writer.send_text(&item.ws_json).await.is_err() {
                            break;
                        }
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {
                        let resync = json!({
                            "type": "snapshot",
                            "ts": unix_now_s(),
                            "data": state.snapshot_json(),
                        })
                        .to_string();
                        if writer.send_text(&resync).await.is_err() {
                            break;
                        }
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
                }
            }
            incoming = reader.read_message() => {
                match incoming {
                    Ok(Some(WsMessage::Ping(p))) => {
                        if writer.send_pong(&p).await.is_err() {
                            break;
                        }
                    }
                    Ok(Some(WsMessage::Close(_))) | Ok(None) | Err(_) => break,
                    _ => {}
                }
            }
        }
    }
    state.dec_ws_connections();
}

pub async fn ws_cloud(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    let query = parse_query_map(req.uri());
    let filter = match query.get("stream").map(String::as_str) {
        Some("scan") => Some(2u8),
        Some("all") => None,
        _ => Some(1u8),
    };
    upgrade_websocket(req, move |ws| handle_cloud_ws(state, ws, filter))
}

pub async fn ws_scan(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    upgrade_websocket(req, move |ws| handle_cloud_ws(state, ws, Some(2)))
}

pub async fn ws_map_keyframes(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    upgrade_websocket(req, move |ws| handle_keyframe_map_ws(state, ws))
}

pub async fn get_keyframe_poses(State(state): State<Arc<GatewayState>>) -> Response {
    let latest = state.kf_map.lock().latest_pose_table.clone();
    match latest {
        Some(bytes) => Response::builder()
            .status(StatusCode::OK)
            .header(header::CONTENT_TYPE, "application/octet-stream")
            .header(header::CACHE_CONTROL, "no-store")
            .body(Body::from(bytes))
            .unwrap_or_else(|_| StatusCode::INTERNAL_SERVER_ERROR.into_response()),
        None => StatusCode::NO_CONTENT.into_response(),
    }
}

async fn handle_keyframe_map_ws(state: Arc<GatewayState>, ws: WsStream<TokioIo<Upgraded>>) {
    state.inc_ws_connections();
    let (mut reader, mut writer) = ws.split();
    let mut sub = state.kf_map_tx.subscribe();

    let (initial_chunks, initial_table) = state.snapshot_keyframe_map();
    for chunk in initial_chunks {
        if writer.send_binary(&chunk).await.is_err() {
            state.dec_ws_connections();
            return;
        }
    }
    if let Some(table) = initial_table {
        if writer.send_binary(&table).await.is_err() {
            state.dec_ws_connections();
            return;
        }
    }

    loop {
        tokio::select! {
            pkt = sub.recv() => {
                match pkt {
                    Ok(frame) => {
                        if writer.send_binary(&frame).await.is_err() {
                            break;
                        }
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {
                        sub = state.kf_map_tx.subscribe();
                        let (chunks, table) = state.snapshot_keyframe_map();
                        let mut failed = false;
                        for chunk in chunks {
                            if writer.send_binary(&chunk).await.is_err() {
                                failed = true;
                                break;
                            }
                        }
                        if failed {
                            break;
                        }
                        if let Some(t) = table {
                            if writer.send_binary(&t).await.is_err() {
                                break;
                            }
                        }
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
                }
            }
            incoming = reader.read_message() => {
                match incoming {
                    Ok(Some(WsMessage::Ping(p))) => {
                        if writer.send_pong(&p).await.is_err() {
                            break;
                        }
                    }
                    Ok(Some(WsMessage::Close(_))) | Ok(None) | Err(_) => break,
                    _ => {}
                }
            }
        }
    }
    state.dec_ws_connections();
}

pub async fn ws_camera(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    upgrade_websocket(req, move |ws| handle_camera_ws(state, ws))
}

async fn handle_camera_ws(state: Arc<GatewayState>, ws: WsStream<TokioIo<Upgraded>>) {
    state.inc_ws_connections();
    let (mut reader, mut writer) = ws.split();
    let mut sub = state.camera_tx.subscribe();
    state.ensure_camera_pump();
    let mut last_sent: Option<bytes::Bytes> = None;

    let initial_frame = state.telemetry.read().camera.latest_jpeg.clone();
    if let Some(cached) = initial_frame {
        if !cached.is_empty() {
            if writer.send_binary(&cached).await.is_err() {
                state.dec_ws_connections();
                return;
            }
            last_sent = Some(cached);
        }
    }

    loop {
        tokio::select! {
            pkt = sub.recv() => {
                match pkt {
                    Ok(frame) => {
                        if !frame.is_empty() && last_sent.as_ref() != Some(&frame) {
                            if writer.send_binary(&frame).await.is_err() {
                                break;
                            }
                            last_sent = Some(frame);
                        }
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {
                        let latest = state.telemetry.read().camera.latest_jpeg.clone();
                        if let Some(frame) = latest {
                            if !frame.is_empty() && last_sent.as_ref() != Some(&frame) {
                                if writer.send_binary(&frame).await.is_err() {
                                    break;
                                }
                                last_sent = Some(frame);
                            }
                        }
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
                }
            }
            incoming = reader.read_message() => {
                match incoming {
                    Ok(Some(WsMessage::Ping(p))) => {
                        if writer.send_pong(&p).await.is_err() {
                            break;
                        }
                    }
                    Ok(Some(WsMessage::Close(_))) | Ok(None) | Err(_) => break,
                    _ => {}
                }
            }
        }
    }
    state.dec_ws_connections();
}

fn allow_cloud_frame(last_sent: &mut [(u32, u32); 4], frame: &[u8]) -> bool {
    if frame.len() < 45 {
        return true;
    }
    let code = (frame[44] & 3) as usize;
    let epoch = u32::from_le_bytes([frame[28], frame[29], frame[30], frame[31]]);
    let seq = u32::from_le_bytes([frame[32], frame[33], frame[34], frame[35]]);
    if code == 3 {
        *last_sent = [(0, 0); 4];
        return true;
    }
    let (prev_epoch, prev_seq) = last_sent[code];
    if epoch == prev_epoch && seq <= prev_seq {
        return false;
    }
    last_sent[code] = (epoch, seq);
    true
}

async fn handle_cloud_ws(
    state: Arc<GatewayState>,
    ws: WsStream<TokioIo<Upgraded>>,
    stream_filter: Option<u8>,
) {
    state.inc_ws_connections();
    let (mut reader, mut writer) = ws.split();
    let mut sub = state.cloud_tx.subscribe();
    let mut last_sent = [(0u32, 0u32); 4];

    // Send latest cached PCLD v2 binary frame immediately on connect if available.
    let initial_frames: Vec<bytes::Bytes> = {
        let mut out = Vec::new();
        if stream_filter != Some(2) {
            if let Some(f) = state.ensure_latest_map_frame() {
                out.push(f);
            }
        }
        if stream_filter != Some(1) {
            let guard = state.cloud.lock();
            if let Some(f) = &guard.latest_scan_frame {
                out.push(f.clone());
            }
        }
        out
    };
    for frame in initial_frames {
        if allow_cloud_frame(&mut last_sent, &frame) && writer.send_binary(&frame).await.is_err() {
            state.dec_ws_connections();
            return;
        }
    }

    loop {
        tokio::select! {
            pkt = sub.recv() => {
                match pkt {
                    Ok((code, frame)) => {
                        let allowed = match stream_filter {
                            Some(want) => code == want || code == 3,
                            None => true,
                        };
                        if allowed && allow_cloud_frame(&mut last_sent, &frame) && writer.send_binary(&frame).await.is_err() {
                            break;
                        }
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {
                        // Resubscribe at current broadcast head before sending latest snapshot so
                        // stale buffered frames cannot violate the client's monotonic sequence check.
                        sub = state.cloud_tx.subscribe();
                        let resync_frames: Vec<bytes::Bytes> = {
                            let mut out = Vec::new();
                            if stream_filter != Some(2) {
                                if let Some(f) = state.ensure_latest_map_frame() {
                                    out.push(f);
                                }
                            }
                            if stream_filter != Some(1) {
                                let guard = state.cloud.lock();
                                if let Some(f) = &guard.latest_scan_frame {
                                    out.push(f.clone());
                                }
                            }
                            out
                        };
                        let mut failed = false;
                        for frame in resync_frames {
                            if allow_cloud_frame(&mut last_sent, &frame) && writer.send_binary(&frame).await.is_err() {
                                failed = true;
                                break;
                            }
                        }
                        if failed {
                            break;
                        }
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
                }
            }
            incoming = reader.read_message() => {
                match incoming {
                    Ok(Some(WsMessage::Ping(p))) => {
                        if writer.send_pong(&p).await.is_err() {
                            break;
                        }
                    }
                    Ok(Some(WsMessage::Close(_))) | Ok(None) | Err(_) => break,
                    _ => {}
                }
            }
        }
    }
    state.dec_ws_connections();
}

pub async fn get_video_status(State(state): State<Arc<GatewayState>>) -> Response {
    let whep_reachable = match &state.whep_upstream {
        Some(target) => match probe_upstream_get(target, "/healthz", Duration::from_millis(500)).await {
            Some(code) if code.is_success() => true,
            Some(StatusCode::NOT_FOUND) => {
                probe_upstream_get(target, "/health", Duration::from_millis(500))
                    .await
                    .is_some_and(|code| code.is_success())
            }
            _ => false,
        },
        None => false,
    };

    let status_file: Option<Value> = tokio::task::spawn_blocking(|| {
        std::fs::read_to_string("/dev/shm/lingtu/video_status.json")
            .ok()
            .and_then(|s| serde_json::from_str(&s).ok())
    })
    .await
    .ok()
    .flatten();

    let status_file_ok = status_file.as_ref().is_none_or(|v| {
        v.get("ready")
            .or_else(|| v.get("ok"))
            .or_else(|| v.get("running"))
            .and_then(Value::as_bool)
            .unwrap_or(true)
    });
    let available = whep_reachable && status_file_ok;

    json_response(
        StatusCode::OK,
        json!({
            "available": available,
            "whep_url": "/api/v1/video/whep",
            "webrtc_whep_url": "/api/v1/webrtc/whep",
            "upstream": state.config.whep_url,
            "upstream_reachable": whep_reachable,
            "video_status": status_file,
        }),
    )
}

pub async fn proxy_whep_offer(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    let Some(target) = &state.whep_upstream else {
        return error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "whep_unconfigured",
            "WHEP upstream is not configured",
        );
    };
    let rewrite_prefix = if req.uri().path().contains("/webrtc/") {
        "/api/v1/webrtc/sessions"
    } else {
        "/api/v1/video/whep"
    };
    let upstream_path = if target.base_path.is_empty() {
        "/whep/endpoint"
    } else {
        "/"
    };
    forward_request(
        target,
        upstream_path,
        req,
        Duration::from_secs(35),
        Some(rewrite_prefix),
    )
    .await
}

pub async fn proxy_whep_session(
    State(state): State<Arc<GatewayState>>,
    AxumPath(tail): AxumPath<String>,
    req: Request,
) -> Response {
    let Some(target) = &state.whep_upstream else {
        return error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "whep_unconfigured",
            "WHEP upstream is not configured",
        );
    };
    let upstream_path = format!("/whep/session/{}", tail.trim_start_matches('/'));
    forward_request_origin(target, &upstream_path, req, Duration::from_secs(10), None).await
}

pub async fn get_camera_status(State(state): State<Arc<GatewayState>>) -> Response {
    let backend = Arc::clone(&state.backend);
    let snap = tokio::task::spawn_blocking(move || backend.read_camera_jpeg())
        .await
        .ok()
        .flatten();
    let (available, width, height) = match snap {
        Some((bytes, w, h)) => (!bytes.is_empty(), w, h),
        None => {
            let tel = state.telemetry.read();
            (
                tel.camera.latest_jpeg.is_some(),
                tel.camera.width,
                tel.camera.height,
            )
        }
    };
    json_response(
        StatusCode::OK,
        json!({
            "available": available,
            "status": if available { "streaming" } else { "not_loaded" },
            "width": width,
            "height": height,
            "color": { "fps": if available { 15.0 } else { 0.0 }, "frames": if available { 1 } else { 0 } },
            "depth": { "fps": 0.0, "frames": 0 },
            "shm_name": state.config.camera_shm_name,
            "snapshot_url": "/api/v1/camera/snapshot",
        }),
    )
}

pub async fn get_camera_snapshot(State(state): State<Arc<GatewayState>>) -> Response {
    let backend = Arc::clone(&state.backend);
    let live = tokio::task::spawn_blocking(move || backend.read_camera_jpeg())
        .await
        .ok()
        .flatten();

    let jpeg = if let Some((bytes, w, h)) = live {
        let b = bytes::Bytes::from(bytes);
        {
            let mut tel = state.telemetry.write();
            tel.camera.latest_jpeg = Some(b.clone());
            tel.camera.width = w;
            tel.camera.height = h;
            tel.camera.encoding = "jpeg".to_owned();
            tel.camera.sequence = tel.camera.sequence.wrapping_add(1);
            tel.camera.updated_at = Some(std::time::Instant::now());
        }
        Some(b)
    } else {
        state.telemetry.read().camera.latest_jpeg.clone()
    };

    match jpeg {
        Some(bytes) if !bytes.is_empty() => {
            let content_type = if bytes.starts_with(b"\x89PNG\r\n\x1a\n") {
                HeaderValue::from_static("image/png")
            } else {
                HeaderValue::from_static("image/jpeg")
            };
            let mut resp = Response::new(Body::from(bytes));
            *resp.status_mut() = StatusCode::OK;
            resp.headers_mut()
                .insert(header::CONTENT_TYPE, content_type);
            resp.headers_mut()
                .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
            resp
        }
        _ => error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "camera_unavailable",
            "No camera snapshot frame available",
        ),
    }
}

pub async fn proxy_agent_upstream(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    let Some(target) = &state.agent_upstream else {
        return error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "semantic_sidecar_unavailable",
            "Semantic AI sidecar is not configured (set LINGTU_AGENT_UPSTREAM_URL or --agent-upstream)",
        );
    };
    let path = req.uri().path().to_owned();
    forward_request(target, &path, req, Duration::from_secs(60), None).await
}
