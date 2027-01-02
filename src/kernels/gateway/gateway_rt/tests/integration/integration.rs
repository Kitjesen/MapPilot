//! End-to-end integration tests for `lingtu_gateway` over real loopback TCP sockets.

use std::fs;
use std::net::SocketAddr;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use axum::routing::{delete, get, post};
use axum::Router;
use bytes::Bytes;
use http::{header, Method, StatusCode};
use http_body_util::{BodyExt, Full};
use hyper::client::conn::http1;
use hyper_util::rt::TokioIo;
use lingtu_pointcloud_codec::codec::{decode_payload, parse_and_validate_frame};
use serde_json::{json, Value};
use tokio::io::{AsyncBufReadExt, AsyncReadExt, AsyncWriteExt, BufReader};
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::oneshot;

use lingtu_gateway::mode_controller::is_safe_map_name;
use lingtu_gateway::ws::{
    derive_accept_key, encode_frame, WsMessage, WsReader, OP_CLOSE, OP_TEXT,
};
use lingtu_gateway::zenoh_bridge::{
    apply_driver_state_to_telemetry, apply_nav_state_to_telemetry, check_recording_catalog_active,
    extract_active_save_map_job, extract_map_observation_scan_xyz_into,
};
use lingtu_gateway::state::{
    CommandOutcome, GoalDispatch, MapActivationOp, RuntimeBackend, SlamRelocOutcome,
};
use lingtu_gateway::{
    parse_cli_args, serve_listener, CliParseError, GatewayConfig, GatewayState, OfflineMockBackend,
};
use lingtu_zenoh_bus::generated::messages as msg;

struct TempWorkspace {
    root: PathBuf,
    web_dist: PathBuf,
    maps_dir: PathBuf,
    outside_secret: PathBuf,
}

impl TempWorkspace {
    fn new(tag: &str) -> Self {
        let root = std::env::temp_dir().join(format!(
            "lingtu_gw_test_{}_{}",
            tag,
            uuid::Uuid::new_v4()
        ));
        let web_dist = root.join("web_dist");
        let assets = web_dist.join("assets");
        let maps_dir = root.join("maps");
        fs::create_dir_all(&assets).unwrap();
        fs::create_dir_all(&maps_dir).unwrap();
        fs::write(web_dist.join("index.html"), "<html><body>LingTu SPA</body></html>").unwrap();
        fs::write(assets.join("app.js"), "console.log('lingtu');").unwrap();
        let outside_secret = root.join("secret.txt");
        fs::write(&outside_secret, "TOP_SECRET_VALUE").unwrap();
        Self {
            root,
            web_dist,
            maps_dir,
            outside_secret,
        }
    }
}

impl Drop for TempWorkspace {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.root);
    }
}

struct TestServer {
    addr: SocketAddr,
    state: Arc<GatewayState>,
    mock: Arc<OfflineMockBackend>,
    shutdown_tx: Option<oneshot::Sender<()>>,
    _workspace: TempWorkspace,
}

impl TestServer {
    /// Admission is PLANNING until the native lifecycle reports execution for this request.
    fn report_execution(&self, goal: &Value) {
        use lingtu_zenoh_bus::generated::enums::NavigationLifecycle;
        let task = goal["task_id"].as_str().unwrap();
        let request = goal["request_id"].as_str().unwrap();
        let sample = msg::NavigationState {
            active_task_id: task.to_owned(),
            active_request_id: request.to_owned(),
            lifecycle_state: NavigationLifecycle::EXECUTING,
            ..Default::default()
        };
        apply_nav_state_to_telemetry(&mut self.state.telemetry.write(), sample);
        self.state.sync_nav_task_from_nav_state(task, request, NavigationLifecycle::EXECUTING, "");
    }
}

impl Drop for TestServer {
    fn drop(&mut self) {
        if let Some(tx) = self.shutdown_tx.take() {
            let _ = tx.send(());
        }
    }
}

async fn spawn_server(
    tag: &str,
    configure: impl FnOnce(&mut GatewayConfig, &TempWorkspace),
) -> TestServer {
    let ws = TempWorkspace::new(tag);
    let mut cfg = GatewayConfig {
        host: "127.0.0.1".to_owned(),
        port: 0,
        web_dist: Some(ws.web_dist.clone()),
        maps_dir: ws.maps_dir.clone(),
        modes_dir: PathBuf::from("config/system/modes"),
        robots_dir: PathBuf::from("config/robots"),
        recording_root: ws.root.join("recordings"),
        inspection_dir: ws.root.join("inspection"),
        whep_url: "http://127.0.0.1:1".to_owned(),
        agent_upstream: None,
        cloud_gateway_url: None,
        cloud_gateway_token: None,
        brainstem_admin_url: None,
        robot_model: String::new(),
        no_zenoh: true,
        slam_status_path: None,
        domain_id: 0,
        api_key: None,
        camera_shm_name: "/lingtu_test_unused".to_owned(),
        depth_shm_name: "/lingtu_test_unused_depth".to_owned(),
        vision_service_url: None,
        yolo_trt_engine: None,
        dino_trt_engine: None,
        vlm_url: None,
        vlm_model: String::new(),
        vlm_api_key: None,
        follow_distance: 1.5,
        follow_lost_timeout_s: 5.0,
        teleop_deadman_ms: 150,
        teleop_max_linear_mps: 0.5,
        teleop_max_lateral_mps: 0.5,
        teleop_max_yaw_rps: 1.0,
        profile: "standard".to_owned(),
        robot_name: "testbot".to_owned(),
    };
    configure(&mut cfg, &ws);

    let mock = OfflineMockBackend::new();
    mock.set_stop_confirmed(true);
    let state = GatewayState::new(cfg, mock.clone());
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let (tx, rx) = oneshot::channel();
    let state_clone = Arc::clone(&state);
    tokio::spawn(async move {
        let _ = serve_listener(listener, state_clone, async move {
            let _ = rx.await;
        })
        .await;
    });

    TestServer {
        addr,
        state,
        mock,
        shutdown_tx: Some(tx),
        _workspace: ws,
    }
}

async fn http_req(
    addr: SocketAddr,
    method: Method,
    path: &str,
    headers: &[(&str, &str)],
    body: impl Into<Bytes>,
) -> (StatusCode, http::HeaderMap, Bytes) {
    let stream = TcpStream::connect(addr).await.unwrap();
    let (mut sender, conn) = http1::handshake(TokioIo::new(stream)).await.unwrap();
    tokio::spawn(async move {
        let _ = conn.await;
    });
    let mut builder = hyper::Request::builder()
        .method(method)
        .uri(path)
        .header(header::HOST, addr.to_string());
    for &(k, v) in headers {
        builder = builder.header(k, v);
    }
    let req = builder.body(Full::new(body.into())).unwrap();
    let resp = sender.send_request(req).await.unwrap();
    let status = resp.status();
    let resp_headers = resp.headers().clone();
    let resp_body = resp.into_body().collect().await.unwrap().to_bytes();
    (status, resp_headers, resp_body)
}

async fn http_json(
    addr: SocketAddr,
    method: Method,
    path: &str,
    headers: &[(&str, &str)],
    payload: Option<Value>,
) -> (StatusCode, Value) {
    let mut hdrs: Vec<(&str, &str)> = headers.to_vec();
    let body = match payload {
        Some(v) => {
            hdrs.push(("content-type", "application/json"));
            Bytes::from(serde_json::to_vec(&v).unwrap())
        }
        None => Bytes::new(),
    };
    let (status, _, raw) = http_req(addr, method, path, &hdrs, body).await;
    let parsed = serde_json::from_slice::<Value>(&raw)
        .unwrap_or_else(|e| panic!("non-JSON body ({status}): {e}: {}", String::from_utf8_lossy(&raw)));
    (status, parsed)
}

/// Opens a raw RFC 6455 WebSocket client connection over TCP and verifies the 101 handshake.
async fn ws_connect(addr: SocketAddr, path: &str, extra_headers: &str) -> (WsReader<tokio::io::ReadHalf<TcpStream>>, tokio::io::WriteHalf<TcpStream>) {
    let mut stream = TcpStream::connect(addr).await.unwrap();
    let sec_key = "dGhlIHNhbXBsZSBub25jZQ==";
    let req = format!(
        "GET {path} HTTP/1.1\r\nHost: {addr}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Version: 13\r\nSec-WebSocket-Key: {sec_key}\r\n{extra_headers}\r\n"
    );
    stream.write_all(req.as_bytes()).await.unwrap();

    let mut resp_buf = Vec::new();
    let mut byte = [0u8; 1];
    while !resp_buf.ends_with(b"\r\n\r\n") {
        stream.read_exact(&mut byte).await.unwrap();
        resp_buf.push(byte[0]);
    }
    let resp_text = String::from_utf8_lossy(&resp_buf);
    assert!(
        resp_text.starts_with("HTTP/1.1 101"),
        "expected 101 Switching Protocols, got: {resp_text}"
    );
    let expected_accept = derive_accept_key(sec_key);
    assert!(
        resp_text
            .to_ascii_lowercase()
            .contains(&format!("sec-websocket-accept: {}", expected_accept.to_ascii_lowercase())),
        "missing or mismatched Sec-WebSocket-Accept in: {resp_text}"
    );

    let (r, w) = tokio::io::split(stream);
    (WsReader::new(r, false), w)
}

#[tokio::test]
async fn auth_enforcement_and_exemptions() {
    let srv = spawn_server("auth", |cfg, _| {
        cfg.api_key = Some("super-secret-42".to_owned());
    })
    .await;

    // Health and static UI are exempt.
    let (st, health) = http_json(srv.addr, Method::GET, "/api/v1/health", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(health["ok"], true);

    let (st, _, body) = http_req(srv.addr, Method::GET, "/", &[], Bytes::new()).await;
    assert_eq!(st, StatusCode::OK);
    assert!(String::from_utf8_lossy(&body).contains("LingTu SPA"));

    // CORS preflight OPTIONS is exempt.
    let (st, hdrs, _) = http_req(srv.addr, Method::OPTIONS, "/api/v1/status", &[], Bytes::new()).await;
    assert_eq!(st, StatusCode::NO_CONTENT);
    assert!(hdrs.contains_key(header::ACCESS_CONTROL_ALLOW_ORIGIN));

    // Protected API without key -> 401.
    let (st, err) = http_json(srv.addr, Method::GET, "/api/v1/status", &[], None).await;
    assert_eq!(st, StatusCode::UNAUTHORIZED);
    assert_eq!(err["error"], "unauthorized");

    // Wrong key -> 403.
    let (st, err) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/status",
        &[("x-api-key", "wrong-key")],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::FORBIDDEN);
    assert_eq!(err["error"], "forbidden");

    // Valid key via X-API-Key, Bearer, query, and cookie -> 200.
    let (st, _) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/status",
        &[("x-api-key", "super-secret-42")],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let (st, _) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/session",
        &[("authorization", "Bearer super-secret-42")],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let (st, _) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/readiness?api_key=super-secret-42",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let (st, _) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/mode",
        &[("cookie", "lingtu_api_key=super-secret-42")],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
}

#[tokio::test]
async fn static_spa_serving_and_traversal_rejection() {
    let srv = spawn_server("static", |_, _| {}).await;
    assert!(srv._workspace.outside_secret.is_file());

    // Exact static asset with proper MIME type.
    let (st, hdrs, body) =
        http_req(srv.addr, Method::GET, "/assets/app.js", &[], Bytes::new()).await;
    assert_eq!(st, StatusCode::OK);
    assert!(hdrs[header::CONTENT_TYPE]
        .to_str()
        .unwrap()
        .contains("javascript"));
    assert_eq!(body.as_ref(), b"console.log('lingtu');");

    // SPA route falls back to index.html.
    let (st, hdrs, body) =
        http_req(srv.addr, Method::GET, "/console/nav", &[], Bytes::new()).await;
    assert_eq!(st, StatusCode::OK);
    assert!(hdrs[header::CONTENT_TYPE]
        .to_str()
        .unwrap()
        .contains("text/html"));
    assert!(String::from_utf8_lossy(&body).contains("LingTu SPA"));

    // Missing file with extension returns 404.
    let (st, _, _) =
        http_req(srv.addr, Method::GET, "/assets/missing.js", &[], Bytes::new()).await;
    assert_eq!(st, StatusCode::NOT_FOUND);

    // Path traversal variants must all be rejected and never leak outside_secret.
    for bad in [
        "/../secret.txt",
        "/%2e%2e/secret.txt",
        "/assets/..%2f..%2fsecret.txt",
        "/..\\secret.txt",
    ] {
        let (st, _, body) = http_req(srv.addr, Method::GET, bad, &[], Bytes::new()).await;
        assert_eq!(st, StatusCode::FORBIDDEN, "expected 403 for {bad}");
        assert!(
            !String::from_utf8_lossy(&body).contains("TOP_SECRET_VALUE"),
            "leaked secret on {bad}"
        );
    }
}

#[tokio::test]
async fn mode_controller_safety_gates_and_failure_fallback() {
    let srv = spawn_server("mode", |_, ws| {
        let map_dir = ws.maps_dir.join("office_a");
        fs::create_dir_all(&map_dir).unwrap();
        fs::write(map_dir.join("map.pcd"), b"PCD").unwrap();
    })
    .await;

    // Default boot mode is teleop_avoid.
    let (st, mode) = http_json(srv.addr, Method::GET, "/api/v1/mode", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(mode["mode"], "teleop_avoid");

    // nav without map_name is rejected.
    let (st, err) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "nav"})),
    )
    .await;
    assert_eq!(st, StatusCode::BAD_REQUEST);
    assert_eq!(err["code"], "map_name_required");

    // SaveMap active blocks mode switch with 409.
    srv.mock.set_active_save_job(Some("save-job-7".to_owned()));
    let (st, err) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "map"})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(err["code"], "map_save_in_progress");
    srv.mock.set_active_save_job(None);

    // Active recording blocks mode switch with 409.
    srv.mock.set_active_recording(Some("recording".to_owned()));
    let (st, err) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "map"})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(err["code"], "recording_in_progress");
    srv.mock.set_active_recording(None);

    // Valid transition to map -> nav -> explore -> stop.
    let (st, res) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "map"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(res["mode"], "map");
    assert_eq!(res["map_save_allowed"], true);

    let (st, res) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "nav", "map_name": "office_a"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(res["mode"], "nav");
    assert_eq!(res["map_name"], "office_a");

    let (st, res) = http_json(srv.addr, Method::POST, "/api/v1/mode/stop", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(res["mode"], "teleop_avoid");

    // Inject slamd failure during switch to map -> must fail safe back to teleop_avoid.
    srv.mock
        .set_fail_slam_action(Some("start-mapping".to_owned()));
    let (st, err) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "map"})),
    )
    .await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    assert_eq!(err["code"], "mode_switch_failed");
    assert_eq!(err["fallback_applied"], true);
    assert_eq!(err["mode"]["mode"], "teleop_avoid");
}

#[tokio::test]
async fn mode_requires_stop_confirmation() {
    let srv = spawn_server("unconfirmed-stop", |_, _| {}).await;
    srv.mock.set_stop_confirmed(false);
    srv.state.telemetry.write().safety.zero_output = false;

    for (path, body) in [
        ("/api/v1/mode/switch", Some(json!({"mode": "map"}))),
        ("/api/v1/mode/stop", None),
    ] {
        let (status, payload) = http_json(srv.addr, Method::POST, path, &[], body).await;
        assert_eq!(status, StatusCode::SERVICE_UNAVAILABLE);
        assert_eq!(payload["code"], "stop_confirmation_failed");
        assert_eq!(payload["fallback_applied"], false);
        assert_eq!(payload["mode"]["mode"], "teleop_avoid");
    }

    assert_eq!(srv.mock.recorded_nav_commands().len(), 2);
    assert!(srv.mock.recorded_map_activations().is_empty());
    assert!(srv.mock.recorded_slam_actions().is_empty());
    assert!(!srv.state.telemetry.read().safety.zero_output);
}

#[tokio::test]
async fn mode_fallback_reports_failure() {
    let srv = spawn_server("incomplete-fallback", |_, _| {}).await;
    let path = "/api/v1/mode/switch";
    let (status, _) =
        http_json(srv.addr, Method::POST, path, &[], Some(json!({"mode": "map"}))).await;
    assert_eq!(status, StatusCode::OK);

    srv.mock.set_fail_slam_action(Some("start-odometry".to_owned()));
    let (status, payload) =
        http_json(srv.addr, Method::POST, path, &[], Some(json!({"mode": "teleop"}))).await;

    assert_eq!(status, StatusCode::SERVICE_UNAVAILABLE);
    assert_eq!(payload["code"], "mode_switch_failed");
    assert_eq!(payload["fallback_applied"], false);
    assert_eq!(payload["mode"]["mode"], "map");
    assert_eq!(payload["mode"]["switching"], false);
    assert!(payload["detail"]
        .as_str()
        .unwrap()
        .contains("standby fallback incomplete"));
}

#[tokio::test]
async fn estop_latch_blocks_motion_and_teleop_until_released() {
    let srv = spawn_server("estop", |_, _| {}).await;

    // Latch E-stop.
    let (st, res) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/safety/estop",
        &[],
        Some(json!({"reason": "obstacle"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(res["estop_latched"], true);

    // Goal, motion, and mode switch are all blocked while latched.
    let (st, err) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/goal",
        &[],
        Some(json!({"x": 2.0, "y": 1.0})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(err["code"], "estop_latched");

    let (st, err) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/commands/motion",
        &[],
        Some(json!({"vx": 0.4, "vy": 0.0, "wz": 0.0})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(err["code"], "estop_latched");

    // WS teleop rejects velocity while E-stop is latched.
    let (mut ws_r, mut ws_w) = ws_connect(srv.addr, "/api/v1/teleop/ws", "").await;
    let ready = ws_r.read_message().await.unwrap().unwrap();
    assert!(matches!(ready, WsMessage::Text(_)));
    let cmd = encode_frame(
        OP_TEXT,
        br#"{"vx":0.5,"vy":0.0,"wz":0.0,"deadman":true}"#,
        true,
        Some([1, 2, 3, 4]),
    );
    ws_w.write_all(&cmd).await.unwrap();
    let reply = ws_r.read_message().await.unwrap().unwrap();
    let WsMessage::Text(txt) = reply else {
        panic!("expected text frame");
    };
    let parsed: Value = serde_json::from_str(&txt).unwrap();
    assert_eq!(parsed["type"], "control_rejected");
    assert_eq!(parsed["reason"], "safety_stop");
    assert_eq!(parsed["error"], "safety_stop");
    assert_eq!(parsed["estop"], true);
    assert_eq!(parsed["accepted"], false);
    drop(ws_w);
    drop(ws_r);

    // Release E-stop and verify goal & commands now succeed.
    let (st, res) =
        http_json(srv.addr, Method::POST, "/api/v1/safety/estop/release", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(res["estop_latched"], false);

    let (st, res) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/goal",
        &[],
        Some(json!({"x": 3.0, "y": -1.5, "yaw": 0.5})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(res["accepted"], true);

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/commands/posture",
        &[],
        Some(json!({"posture": "stand"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/commands/gait",
        &[],
        Some(json!({"gait": "trot"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/commands/speed",
        &[],
        Some(json!({"max_speed_mps": 0.8, "scale": 0.8})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
}

#[tokio::test]
async fn teleop_ws_deadman_timeout_and_disconnect_zero_stop() {
    let srv = spawn_server("teleop", |cfg, _| {
        cfg.teleop_deadman_ms = 120;
    })
    .await;

    // Part 1: deadman timeout triggers automatic zero-speed command.
    let (mut ws_r, mut ws_w) = ws_connect(srv.addr, "/api/v1/teleop/ws", "").await;
    let _ = ws_r.read_message().await.unwrap(); // ready
    let drive = encode_frame(
        OP_TEXT,
        br#"{"vx":0.5,"vy":0.1,"wz":-0.2,"deadman":true}"#,
        true,
        Some([7, 8, 9, 10]),
    );
    ws_w.write_all(&drive).await.unwrap();
    let ack = ws_r.read_message().await.unwrap().unwrap();
    let WsMessage::Text(ack_txt) = ack else {
        panic!("expected ack text");
    };
    let ack_json: Value = serde_json::from_str(&ack_txt).unwrap();
    assert_eq!(ack_json["accepted"], true);
    assert!((ack_json["vx"].as_f64().unwrap() - 0.5).abs() < 1e-6);

    // Wait for deadman watchdog notification without sending further frames.
    let timeout_msg = tokio::time::timeout(Duration::from_secs(2), ws_r.read_message())
        .await
        .expect("deadman timeout message arrived")
        .unwrap()
        .unwrap();
    let WsMessage::Text(t_txt) = timeout_msg else {
        panic!("expected deadman_timeout text");
    };
    let t_json: Value = serde_json::from_str(&t_txt).unwrap();
    assert_eq!(t_json["type"], "deadman_timeout");
    assert_eq!(t_json["vx"], 0.0);

    let vels = srv.mock.recorded_velocities();
    assert!(vels.len() >= 2);
    let last = vels.last().unwrap();
    assert_eq!(last.vx, 0.0);
    assert_eq!(last.vy, 0.0);
    assert_eq!(last.wz, 0.0);
    assert!(!last.deadman);

    // Part 2: send non-zero velocity then abruptly close socket -> cleanup must issue zero-speed.
    let drive2 = encode_frame(
        OP_TEXT,
        br#"{"vx":0.4,"vy":0.0,"wz":0.0,"deadman":true}"#,
        true,
        Some([1, 3, 5, 7]),
    );
    ws_w.write_all(&drive2).await.unwrap();
    let _ = ws_r.read_message().await.unwrap();
    let close = encode_frame(OP_CLOSE, &[0x03, 0xE8], true, Some([2, 4, 6, 8]));
    let _ = ws_w.write_all(&close).await;
    drop(ws_w);
    drop(ws_r);

    // Wait briefly for server task drop cleanup.
    tokio::time::sleep(Duration::from_millis(80)).await;
    let vels_after = srv.mock.recorded_velocities();
    let final_vel = vels_after.last().unwrap();
    assert_eq!(final_vel.vx, 0.0);
    assert_eq!(final_vel.vy, 0.0);
    assert_eq!(final_vel.wz, 0.0);
    assert!(!final_vel.deadman);
}

#[tokio::test]
async fn sse_delivers_initial_snapshot_and_live_events() {
    let srv = spawn_server("sse", |_, _| {}).await;

    let mut stream = TcpStream::connect(srv.addr).await.unwrap();
    let req = format!(
        "GET /api/v1/realtime/events HTTP/1.1\r\nHost: {}\r\nAccept: text/event-stream\r\n\r\n",
        srv.addr
    );
    stream.write_all(req.as_bytes()).await.unwrap();

    let mut reader = BufReader::new(stream);
    let mut headers_text = String::new();
    loop {
        let mut line = String::new();
        reader.read_line(&mut line).await.unwrap();
        headers_text.push_str(&line);
        if line == "\r\n" {
            break;
        }
    }
    assert!(headers_text.contains("200 OK"));
    assert!(headers_text.to_ascii_lowercase().contains("text/event-stream"));

    // Read until we observe the initial unnamed SSE snapshot envelope (matches EventSource.onmessage).
    let mut snapshot_block = String::new();
    let read_init = tokio::time::timeout(Duration::from_secs(2), async {
        loop {
            let mut line = String::new();
            let n = reader.read_line(&mut line).await.unwrap();
            assert!(n > 0);
            snapshot_block.push_str(&line);
            if snapshot_block.contains("\"type\":\"snapshot\"") && line == "\n" {
                break;
            }
        }
    })
    .await;
    assert!(read_init.is_ok(), "timed out waiting for SSE snapshot: {snapshot_block}");
    assert!(!snapshot_block.contains("event:"), "SSE must be unnamed for browser EventSource.onmessage");
    assert!(snapshot_block.contains("lingtu_gateway_rs"));
    assert!(snapshot_block.contains("\"visual_servo\""));

    // Emit a live event and verify SSE client receives it as an unnamed envelope.
    srv.state.emit_event("custom_ping", json!({"marker": 12345}));
    let mut live_block = String::new();
    let read_live = tokio::time::timeout(Duration::from_secs(2), async {
        loop {
            let mut line = String::new();
            let n = reader.read_line(&mut line).await.unwrap();
            assert!(n > 0);
            live_block.push_str(&line);
            if live_block.contains("12345") {
                break;
            }
        }
    })
    .await;
    assert!(read_live.is_ok(), "timed out waiting for live SSE event: {live_block}");
    assert!(!live_block.contains("event:"));
    assert!(live_block.contains("\"type\":\"custom_ping\""));

    // Ongoing telemetry broadcast ("state") must be delivered as "type":"snapshot".
    srv.state.telemetry.write().odom.x = 7.25;
    srv.state.emit_event("state", srv.state.snapshot_json());
    let mut second_snap = String::new();
    let read_second = tokio::time::timeout(Duration::from_secs(2), async {
        loop {
            let mut line = String::new();
            let n = reader.read_line(&mut line).await.unwrap();
            assert!(n > 0);
            second_snap.push_str(&line);
            if second_snap.contains("7.25") {
                break;
            }
        }
    })
    .await;
    assert!(read_second.is_ok(), "timed out waiting for second SSE snapshot: {second_snap}");
    assert!(second_snap.contains("\"type\":\"snapshot\""));
    assert!(!second_snap.contains("\"type\":\"state\""));
}

#[tokio::test]
async fn cloud_ws_streams_valid_pcld_v2_binary_frame() {
    let srv = spawn_server("cloud", |_, _| {}).await;

    let sample_pts = [[1.0f32, 2.0, 0.5], [-3.0, 4.5, 1.25], [0.0, 0.0, 2.0]];
    let encoded = srv
        .state
        .ingest_points_pcld_v2(1, "map", &sample_pts, true)
        .expect("PCLD v2 encode");
    assert!(encoded.starts_with(b"PCLD"));

    let (mut ws_r, _ws_w) = ws_connect(srv.addr, "/api/v1/cloud/ws", "").await;
    let first = tokio::time::timeout(Duration::from_secs(2), ws_r.read_message())
        .await
        .expect("cloud binary frame arrived")
        .unwrap()
        .unwrap();
    let WsMessage::Binary(frame) = first else {
        panic!("expected binary PCLD frame");
    };

    let layout = parse_and_validate_frame(&frame).expect("valid PCLD v2 frame");
    assert_eq!(layout.header.version, 2);
    assert_eq!(layout.header.stream_code, 1);
    assert_eq!(layout.header.count, 3);
    let mut out_xyz = vec![0.0f32; 9];
    decode_payload(&frame, &layout, &mut out_xyz, None);
    for (&actual, &expected) in out_xyz.iter().zip(sample_pts.as_flattened()) {
        assert!((actual - expected).abs() < 0.01);
    }

    let scan = &sample_pts[1..];
    let encoded = srv
        .state
        .ingest_points_pcld_v2(2, "body", scan, true)
        .expect("PCLD v2 scan encode");
    let layout = parse_and_validate_frame(&encoded).expect("valid PCLD v2 scan");
    assert_eq!(layout.header.stream_code, 2);
    assert_eq!(layout.header.count, 2);
    let mut out_xyz = [0.0f32; 6];
    decode_payload(&encoded, &layout, &mut out_xyz, None);
    for (&actual, &expected) in out_xyz.iter().zip(scan.as_flattened()) {
        assert!((actual - expected).abs() < 0.01);
    }
}

#[tokio::test]
async fn maps_and_pois_crud_and_localization_rpc() {
    let srv = spawn_server("maps", |_, _| {}).await;

    // Seed cloud so saved map has a real binary PCD.
    let _ = srv
        .state
        .ingest_points_pcld_v2(1, "map", &[[0.5, 1.0, 0.2], [2.0, 3.0, 0.4]], true);

    // Save map.
    let (st, saved) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/save",
        &[],
        Some(json!({"name": "floor1"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(saved["name"], "floor1");
    assert_eq!(saved["point_count"], 2);

    // List & active.
    let (st, listed) = http_json(srv.addr, Method::GET, "/api/v1/maps", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(listed["count"], 1);
    assert_eq!(listed["active_map"], "floor1");

    let (st, active) = http_json(srv.addr, Method::GET, "/api/v1/maps/active", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(active["active_map"], "floor1");

    // POI create, list, delete.
    let (st, poi) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/floor1/pois",
        &[],
        Some(json!({"id": "dock-1", "name": "dock", "x": 1.5, "y": -0.5, "yaw": 1.57})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(poi["poi"]["name"], "dock");

    let (st, pois) =
        http_json(srv.addr, Method::GET, "/api/v1/maps/floor1/pois", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(pois["count"], 1);

    let (st, _) = http_json(
        srv.addr,
        Method::DELETE,
        "/api/v1/maps/floor1/pois/dock-1",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    // Rename & load.
    let (st, renamed) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/floor1/rename",
        &[],
        Some(json!({"new_name": "floor1_v2"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(renamed["name"], "floor1_v2");

    let (st, loaded) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/load",
        &[],
        Some(json!({"name": "floor1_v2", "relocalize": true})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(loaded["active_map"], "floor1_v2");

    // Localization direct RPC routes.
    let (st, loc) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/localization/initial-pose",
        &[],
        Some(json!({"x": 1.0, "y": 2.0, "z": 0.0, "yaw": 0.5, "map_name": "floor1_v2"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(loc["state"], "LOCALIZED");

    let (st, status) =
        http_json(srv.addr, Method::GET, "/api/v1/localization/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(status["state"], "ready");
    assert_eq!(status["ready"], true);
    assert_eq!(status["reported_state"], "LOCALIZED");

    let (st, reset) =
        http_json(srv.addr, Method::POST, "/api/v1/localization/reset", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(reset["state"], "ODOMETRY");

    // Deleting the active map must be refused with 409; once deactivated, delete succeeds.
    let (st, del_active) = http_json(
        srv.addr,
        Method::DELETE,
        "/api/v1/maps/floor1_v2",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT, "del_active={del_active}");
    assert_eq!(del_active["error"], "map_active");

    let _ = fs::remove_file(srv._workspace.maps_dir.join("active_map.txt"));
    srv.state.telemetry.write().map_runtime.active_map_id = None;
    let (st, del) = http_json(
        srv.addr,
        Method::DELETE,
        "/api/v1/maps/floor1_v2",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(del["deleted"], "floor1_v2");
}

#[tokio::test]
async fn exploration_nav_cancel_stop_and_teleop_input_handshake() {
    let srv = spawn_server("explore_nav", |_, _| {}).await;

    // Exploration start -> status -> stop.
    let (st, exp) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/exploration/start",
        &[],
        Some(json!({"route": "live"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(exp["active"], true);

    let (st, exp_st) =
        http_json(srv.addr, Method::GET, "/api/v1/exploration/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(exp_st["active"], true);
    assert_eq!(exp_st["state"], "running");

    let (st, exp_stop) =
        http_json(srv.addr, Method::POST, "/api/v1/exploration/stop", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(exp_stop["active"], false);

    // Navigation goal -> status -> cancel -> global stop.
    let (st, goal) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/goal",
        &[],
        Some(json!({"x": 1.2, "y": 3.4})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let (st, planning) =
        http_json(srv.addr, Method::GET, "/api/v1/navigation/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(planning["state"], "PLANNING");
    assert_eq!(planning["active_request_id"], goal["request_id"]);
    srv.report_execution(&goal);
    let (st, nav_st) =
        http_json(srv.addr, Method::GET, "/api/v1/navigation/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(nav_st["state"], "EXECUTING");

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/cancel",
        &[],
        Some(json!({"reason": "test cancel"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let (st, stop_res) = http_json(srv.addr, Method::POST, "/api/v1/motion/stop", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(stop_res["ok"], true);
    assert!(!srv.state.is_estop_latched());

    // Web client teleop protocol: input_request -> input_ack + vx_mps/yaw_rps.
    let (mut ws_r, mut ws_w) = ws_connect(srv.addr, "/ws/teleop", "").await;
    let _ = ws_r.read_message().await.unwrap(); // ready
    let req_frame = encode_frame(
        OP_TEXT,
        br#"{"type":"input_request"}"#,
        true,
        Some([4, 3, 2, 1]),
    );
    ws_w.write_all(&req_frame).await.unwrap();
    let WsMessage::Text(ack_txt) = ws_r.read_message().await.unwrap().unwrap() else {
        panic!("expected input_ack");
    };
    let ack_val: Value = serde_json::from_str(&ack_txt).unwrap();
    assert_eq!(ack_val["type"], "input_ack");
    assert_eq!(ack_val["accepted"], true);
}

#[tokio::test]
async fn whep_agent_proxy_and_camera_snapshot() {
    // Spawn a lightweight mock upstream for both WHEP and semantic sidecar.
    let upstream_app = Router::new()
        .route(
            "/whep/endpoint",
            post(|| async {
                (
                    StatusCode::CREATED,
                    [
                        (header::CONTENT_TYPE, "application/sdp"),
                        (header::LOCATION, "/whep/session/sess-99"),
                    ],
                    "v=0\r\ns=mock-answer\r\n",
                )
            }),
        )
        .route(
            "/whep/session/sess-99",
            delete(|| async { StatusCode::NO_CONTENT }),
        )
        .route("/health", get(|| async { StatusCode::OK }))
        .route(
            "/api/v1/agent/chat",
            post(|| async {
                (
                    StatusCode::OK,
                    [(header::CONTENT_TYPE, "application/json")],
                    r#"{"reply":"hello from sidecar"}"#,
                )
            }),
        );
    let up_listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let up_addr = up_listener.local_addr().unwrap();
    tokio::spawn(async move {
        let _ = axum::serve(up_listener, upstream_app).await;
    });

    // Server without agent upstream returns 503 on /api/v1/agent/*.
    let srv_no_agent = spawn_server("no_agent", |cfg, _| {
        cfg.whep_url = format!("http://{up_addr}");
        cfg.agent_upstream = None;
    })
    .await;
    let (st, err) = http_json(
        srv_no_agent.addr,
        Method::POST,
        "/api/v1/agent/chat",
        &[],
        Some(json!({"prompt": "hi"})),
    )
    .await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    assert_eq!(err["error"], "semantic_sidecar_unavailable");

    // WHEP offer + Location rewrite + DELETE session through gateway.
    let (st, hdrs, body) = http_req(
        srv_no_agent.addr,
        Method::POST,
        "/api/v1/video/whep",
        &[("content-type", "application/sdp")],
        Bytes::from_static(b"v=0\r\ns=offer\r\n"),
    )
    .await;
    assert_eq!(st, StatusCode::CREATED);
    assert_eq!(hdrs[header::LOCATION], "/api/v1/video/whep/sess-99");
    assert!(String::from_utf8_lossy(&body).contains("mock-answer"));

    let (st, _, _) = http_req(
        srv_no_agent.addr,
        Method::DELETE,
        "/api/v1/video/whep/sess-99",
        &[],
        Bytes::new(),
    )
    .await;
    assert_eq!(st, StatusCode::NO_CONTENT);

    // Camera snapshot returns 503 until a frame is present, then 200 image/jpeg.
    let (st, _) =
        http_json(srv_no_agent.addr, Method::GET, "/api/v1/camera/snapshot", &[], None).await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);

    srv_no_agent
        .mock
        .set_camera_jpeg(vec![0xFF, 0xD8, 0xFF, 0xD9], 640, 480);
    let (st, hdrs, jpg) =
        http_req(srv_no_agent.addr, Method::GET, "/api/v1/camera/snapshot", &[], Bytes::new())
            .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(hdrs[header::CONTENT_TYPE], "image/jpeg");
    assert_eq!(jpg.as_ref(), &[0xFF, 0xD8, 0xFF, 0xD9]);

    // Server with agent upstream proxies cleanly.
    let srv_with_agent = spawn_server("with_agent", |cfg, _| {
        cfg.agent_upstream = Some(format!("http://{up_addr}"));
    })
    .await;
    let (st, reply) = http_json(
        srv_with_agent.addr,
        Method::POST,
        "/api/v1/agent/chat",
        &[],
        Some(json!({"prompt": "hi"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(reply["reply"], "hello from sidecar");
}

#[test]
fn cli_argument_parsing_covers_all_flags() {
    let args: Vec<String> = [
        "--host",
        "127.0.0.1",
        "--port",
        "5055",
        "--web-dist",
        "web/dist",
        "--maps-dir",
        "/tmp/maps",
        "--modes-dir",
        "config/system/modes",
        "--robots-dir",
        "config/robots",
        "--recording-root",
        "/tmp/recordings",
        "--inspection-dir",
        "/tmp/inspection",
        "--whep-url",
        "http://127.0.0.1:9090",
        "--agent-upstream",
        "http://127.0.0.1:5051",
        "--brainstem-admin-url",
        "http://127.0.0.1:5054",
        "--robot-model",
        "thunder_v4",
        "--no-zenoh",
        "--domain-id",
        "42",
        "--deadman-ms",
        "250",
    ]
    .iter()
    .map(|s| (*s).to_owned())
    .collect();

    let cfg = parse_cli_args(&args).expect("valid cli args");
    assert_eq!(cfg.host, "127.0.0.1");
    assert_eq!(cfg.port, 5055);
    assert_eq!(cfg.web_dist, Some(PathBuf::from("web/dist")));
    assert_eq!(cfg.maps_dir, PathBuf::from("/tmp/maps"));
    assert_eq!(cfg.modes_dir, PathBuf::from("config/system/modes"));
    assert_eq!(cfg.robots_dir, PathBuf::from("config/robots"));
    assert_eq!(cfg.recording_root, PathBuf::from("/tmp/recordings"));
    assert_eq!(cfg.inspection_dir, PathBuf::from("/tmp/inspection"));
    assert_eq!(cfg.whep_url, "http://127.0.0.1:9090");
    assert_eq!(cfg.agent_upstream.as_deref(), Some("http://127.0.0.1:5051"));
    assert_eq!(
        cfg.brainstem_admin_url.as_deref(),
        Some("http://127.0.0.1:5054")
    );
    assert_eq!(cfg.robot_model, "thunder_v4");
    assert!(cfg.no_zenoh);
    assert_eq!(cfg.domain_id, 42);
    assert_eq!(cfg.teleop_deadman_ms, 250);

    let help = parse_cli_args(&["--help".to_owned()]);
    assert!(matches!(help, Err(CliParseError::Help(_))));

    let bad = parse_cli_args(&["--port".to_owned(), "not-a-port".to_owned()]);
    assert!(matches!(bad, Err(CliParseError::Invalid(_))));
}

// Verifies P0/P1 security & motion-safety regressions flagged during verification review:
// - DELETE /api/v1/maps/. and %2e cannot wipe maps_dir
// - Activate-only E-stop rejects active=false / enabled=false with 409
// - External navd hold_reason=="estop_latched" syncs E-stop gate
// - SaveMap `state` field & recording catalog fail-closed gates
// - Proxy rejects percent-encoded traversal and resolves WHEP DELETE against origin
// - mode/stop propagates STOP rejection even when already in teleop_avoid
#[tokio::test]
async fn security_and_motion_safety_regressions() {
    let upstream_app = Router::new()
        .route(
            "/whep/endpoint",
            post(|| async {
                (
                    StatusCode::CREATED,
                    [
                        (header::CONTENT_TYPE, "application/sdp"),
                        (header::LOCATION, "/whep/session/sess-origin-1"),
                    ],
                    "v=0\r\ns=origin-ok\r\n",
                )
            }),
        )
        .route(
            "/whep/session/sess-origin-1",
            delete(|| async { StatusCode::NO_CONTENT }),
        )
        .route("/secret", get(|| async { (StatusCode::OK, "LEAKED") }));
    let up_listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let up_addr = up_listener.local_addr().unwrap();
    tokio::spawn(async move {
        let _ = axum::serve(up_listener, upstream_app).await;
    });

    let srv = spawn_server("sec_reg", |cfg, ws| {
        // Explicit /whep/endpoint suffix in LINGTU_WHEP_URL must not double-prefix DELETE.
        cfg.whep_url = format!("http://{up_addr}/whep/endpoint");
        cfg.agent_upstream = Some(format!("http://{up_addr}"));
        let map_dir = ws.maps_dir.join("keep_me");
        fs::create_dir_all(&map_dir).unwrap();
        fs::write(map_dir.join("map.pcd"), b"PCD").unwrap();
    })
    .await;

    // 1. P0 map name safety: "." and hidden names rejected; DELETE /api/v1/maps/. & %2e preserve maps_dir.
    assert!(!is_safe_map_name("."));
    assert!(!is_safe_map_name(".."));
    assert!(!is_safe_map_name(".save_jobs"));
    assert!(is_safe_map_name("office_1.v2"));

    for bad_path in ["/api/v1/maps/.", "/api/v1/maps/%2e", "/api/v1/maps/.save_jobs"] {
        let (st, _) = http_json(srv.addr, Method::DELETE, bad_path, &[], None).await;
        assert_eq!(st, StatusCode::BAD_REQUEST, "expected 400 on DELETE {bad_path}");
    }
    assert!(
        srv._workspace.maps_dir.join("keep_me").is_dir(),
        "existing map directory must survive DELETE /api/v1/maps/."
    );

    // 2a. SaveMap job parser reads mapd's `state` and `operation_id` fields.
    assert_eq!(
        extract_active_save_map_job(&json!({
            "jobs": [
                {"operation_id": "save-done", "state": "COMPLETED"},
                {"operation_id": "save-live-9", "state": "RUNNING"}
            ]
        })),
        Some("save-live-9".to_owned())
    );
    assert_eq!(
        extract_active_save_map_job(&json!({
            "jobs": [{"job_id": "save-wait", "state": "WAITING_SNAPSHOT"}]
        })),
        Some("save-wait".to_owned())
    );
    assert_eq!(
        extract_active_save_map_job(&json!({
            "jobs": [{"operation_id": "save-ok", "state": "COMPLETED"}]
        })),
        None
    );

    // 2b. Recording catalog inspection blocks on active session and fails closed on multiple active.
    let rec_root = srv._workspace.root.join("recordings");
    assert_eq!(check_recording_catalog_active(&rec_root), None);

    let s1 = rec_root.join("rec-1");
    fs::create_dir_all(&s1).unwrap();
    let s1_manifest = json!({
        "version": 1,
        "session_id": "rec-1",
        "state": "recording",
        "manager_pid": 1234,
        "session_directory": s1.to_string_lossy(),
    });
    fs::write(s1.join("session.json"), serde_json::to_vec(&s1_manifest).unwrap()).unwrap();
    assert_eq!(
        check_recording_catalog_active(&rec_root),
        Some("recording".to_owned())
    );

    let s2 = rec_root.join("rec-2");
    fs::create_dir_all(&s2).unwrap();
    let s2_manifest = json!({
        "version": 1,
        "session_id": "rec-2",
        "state": "preparing",
        "manager_pid": 1235,
        "session_directory": s2.to_string_lossy(),
    });
    fs::write(s2.join("session.json"), serde_json::to_vec(&s2_manifest).unwrap()).unwrap();
    assert_eq!(
        check_recording_catalog_active(&rec_root),
        Some("multiple_recordings_active".to_owned())
    );

    // 2c. External navd NavigationState hold_reason=="estop_latched" latches and clears gateway E-stop.
    {
        let mut tel = srv.state.telemetry.write();
        let mut nav = msg::NavigationState::default();
        nav.hold_reason = "estop_latched".to_owned();
        apply_nav_state_to_telemetry(&mut tel, nav);
    }
    assert!(srv.state.is_estop_latched());
    let (st, err) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/goal",
        &[],
        Some(json!({"x": 1.0, "y": 1.0})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(err["code"], "estop_latched");

    // 2d. Activate-only E-stop routes reject active=false and enabled=false with 409.
    let (st, err) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/safety/estop",
        &[],
        Some(json!({"active": false})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(err["code"], "estop_release_not_allowed");
    assert!(srv.state.is_estop_latched());

    let (st, err) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/safety/modes/estop",
        &[],
        Some(json!({"enabled": false})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(err["code"], "estop_release_not_allowed");
    assert!(srv.state.is_estop_latched());

    // Clear external navd estop.
    {
        let mut tel = srv.state.telemetry.write();
        let mut nav = msg::NavigationState::default();
        nav.hold_reason = String::new();
        apply_nav_state_to_telemetry(&mut tel, nav);
    }
    assert!(!srv.state.is_estop_latched());

    // 4. Proxy rejects percent-encoded traversal and resolves WHEP DELETE against origin.
    let (st, err) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/agent/%2e%2e/secret",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::FORBIDDEN);
    assert_eq!(err["code"], "path_forbidden");

    let (st, hdrs, _) = http_req(
        srv.addr,
        Method::POST,
        "/api/v1/video/whep",
        &[("content-type", "application/sdp")],
        Bytes::from_static(b"v=0\r\n"),
    )
    .await;
    assert_eq!(st, StatusCode::CREATED);
    assert_eq!(hdrs[header::LOCATION], "/api/v1/video/whep/sess-origin-1");

    let (st, _, _) = http_req(
        srv.addr,
        Method::DELETE,
        "/api/v1/video/whep/sess-origin-1",
        &[],
        Bytes::new(),
    )
    .await;
    assert_eq!(st, StatusCode::NO_CONTENT);

    // 5. mode/stop propagates navd STOP failure even when already in teleop_avoid.
    srv.mock.set_fail_stop(true);
    let (st, err) = http_json(srv.addr, Method::POST, "/api/v1/mode/stop", &[], None).await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    assert_eq!(err["code"], "stop_confirmation_failed");
    srv.mock.set_fail_stop(false);
}

#[derive(Default)]
struct MockBrainstemState {
    delegated: bool,
    refuse_delegation: bool,
    active_profile: String,
    handstand_cmd: bool,
    remote_active: bool,
    stick_active: bool,
    vx_mps: f64,
    vy_mps: f64,
    yaw_rps: f64,
    motor_output_enabled: bool,
    cms_state: String,
    delegation_calls: Vec<(bool, u32)>,
}

impl MockBrainstemState {
    fn snapshot(&self) -> Value {
        json!({
            "delegated": self.delegated,
            "control_owner": if self.delegated { "external" } else { "remote" },
            "cms_state": self.cms_state,
            "motor_output_enabled": self.motor_output_enabled,
            "handstand_cmd": self.handstand_cmd,
            "remote": {
                "active": self.remote_active,
                "stick_active": self.stick_active,
                "vx_mps": self.vx_mps,
                "vy_mps": self.vy_mps,
                "yaw_rps": self.yaw_rps,
            }
        })
    }
}

async fn wait_until(timeout_ms: u64, mut cond: impl FnMut() -> bool) -> bool {
    let deadline = tokio::time::Instant::now() + Duration::from_millis(timeout_ms);
    while tokio::time::Instant::now() < deadline {
        if cond() {
            return true;
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    cond()
}

// Verifies Wave 6 native Rust Yunzhuo obstacle-avoidance bridge end-to-end against a
// local mock Brainstem HTTP server:
// - Non-Brainstem robot models (Go2/B2/Unitree/Paxini/Tora) auto-skip
// - Delegation enabled in teleop_avoid & nav, disabled immediately in teleop and on shutdown
// - 30 Hz typed OperatorMotion forwarding (manual_mode=false, source_id="yunzhuo:rc")
// - Stick centering release after center_release_s
// - Refused delegation detection (policy_disables_delegation), retry backoff, and recovery
// - Bridge & control_state exposed in /api/v1/safety, /api/v1/status, and /api/v1/mode
#[tokio::test]
async fn yunzhuo_bridge_delegation_forwarding_refusal_and_shutdown() {
    use axum::extract::State as AxumState;
    use lingtu_gateway::http_util::{json_response, JsonBody};
    use lingtu_gateway::yunzhuo_bridge::{
        is_non_brainstem_model, resolve_bridge_decision, BridgeStartDecision, DEFAULT_ADMIN_URL,
        SOURCE_ID,
    };
    use lingtu_zenoh_bus::generated::enums;
    use parking_lot::Mutex;

    // 1. Non-Brainstem auto-skip & no_zenoh gating unit assertions.
    for model in ["go2", "unitree_go2", "B2-W", "paxini_gen3", "tora_one"] {
        assert!(is_non_brainstem_model(model), "expected non-brainstem for {model}");
        let mut cfg = GatewayConfig::default();
        cfg.no_zenoh = false;
        cfg.robot_model = model.to_owned();
        cfg.brainstem_admin_url = Some(DEFAULT_ADMIN_URL.to_owned());
        assert_eq!(
            resolve_bridge_decision(&cfg),
            BridgeStartDecision::Disabled("non_brainstem_model")
        );
    }
    {
        let mut cfg = GatewayConfig::default();
        cfg.no_zenoh = true;
        cfg.robot_model = "thunder_v4".to_owned();
        cfg.brainstem_admin_url = Some(DEFAULT_ADMIN_URL.to_owned());
        assert_eq!(
            resolve_bridge_decision(&cfg),
            BridgeStartDecision::Disabled("no_zenoh")
        );
    }

    // 2. Start local mock Brainstem HTTP server.
    let bs = Arc::new(Mutex::new(MockBrainstemState {
        motor_output_enabled: true,
        cms_state: "standing".to_owned(),
        active_profile: "trot".to_owned(),
        ..Default::default()
    }));
    let bs_app = Router::new()
        .route(
            "/v1/remote/state",
            get(|AxumState(s): AxumState<Arc<Mutex<MockBrainstemState>>>| async move {
                json_response(StatusCode::OK, s.lock().snapshot())
            }),
        )
        .route(
            "/v1/remote/delegation",
            post(
                |AxumState(s): AxumState<Arc<Mutex<MockBrainstemState>>>,
                 JsonBody(body): JsonBody<Value>| async move {
                    let enabled = body.get("enabled").and_then(Value::as_bool).unwrap_or(false);
                    let ttl_ms = body.get("ttl_ms").and_then(Value::as_u64).unwrap_or(0) as u32;
                    let mut guard = s.lock();
                    guard.delegation_calls.push((enabled, ttl_ms));
                    if enabled && !guard.refuse_delegation {
                        guard.delegated = true;
                    } else {
                        guard.delegated = false;
                    }
                    json_response(StatusCode::OK, guard.snapshot())
                },
            ),
        )
        .route(
            "/health",
            get(|AxumState(s): AxumState<Arc<Mutex<MockBrainstemState>>>| async move {
                let guard = s.lock();
                json_response(
                    StatusCode::OK,
                    json!({
                        "ok": true,
                        "active_profile": guard.active_profile,
                    }),
                )
            }),
        )
        .with_state(Arc::clone(&bs));

    let bs_listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let bs_addr = bs_listener.local_addr().unwrap();
    tokio::spawn(async move {
        let _ = axum::serve(bs_listener, bs_app).await;
    });

    // 3. Boot gateway pointing at mock Brainstem URL (non-default port activates in --no-zenoh).
    let mut srv = spawn_server("yunzhuo", |cfg, ws| {
        cfg.robot_model = "thunder_v4".to_owned();
        cfg.brainstem_admin_url = Some(format!("http://{bs_addr}"));
        let map_dir = ws.maps_dir.join("office_y");
        fs::create_dir_all(&map_dir).unwrap();
        fs::write(map_dir.join("map.pcd"), b"PCD").unwrap();
    })
    .await;

    // Wait for initial delegation in default teleop_avoid mode.
    assert!(
        wait_until(2000, || bs.lock().delegated).await,
        "bridge did not enable delegation in teleop_avoid"
    );
    assert!(
        bs.lock()
            .delegation_calls
            .iter()
            .any(|&(en, ttl)| en && ttl == 1500),
        "expected delegation enable with 1500ms TTL"
    );

    // Status exposed across /api/v1/safety, /api/v1/status, and /api/v1/mode.
    for path in ["/api/v1/safety", "/api/v1/status", "/api/v1/mode"] {
        let (st, body) = http_json(srv.addr, Method::GET, path, &[], None).await;
        assert_eq!(st, StatusCode::OK, "GET {path}");
        assert_eq!(body["yunzhuo"]["enabled"], true, "yunzhuo.enabled on {path}");
        assert_eq!(body["yunzhuo"]["delegated"], true, "yunzhuo.delegated on {path}");
        assert_eq!(body["control_state"]["delegated"], true, "control_state on {path}");
    }

    // 4. Deflect stick -> typed OperatorMotionSample (manual_mode=false, source_id="yunzhuo:rc").
    {
        let mut guard = bs.lock();
        guard.remote_active = true;
        guard.stick_active = true;
        guard.vx_mps = 0.6;
        guard.vy_mps = 0.0;
        guard.yaw_rps = -0.35;
    }
    assert!(
        wait_until(1500, || {
            srv.mock.recorded_velocities().iter().any(|v| {
                v.source_id == SOURCE_ID
                    && !v.manual_mode
                    && v.deadman
                    && (v.vx - 0.6).abs() < 1e-6
                    && (v.wz + 0.35).abs() < 1e-6
            })
        })
        .await,
        "expected 30 Hz typed OperatorMotionSample from yunzhuo:rc"
    );
    assert!(
        srv.mock
            .recorded_operator_controls()
            .iter()
            .any(|(src, act, _)| src == SOURCE_ID && *act == enums::OperatorMotionAction::CLAIM),
        "expected CLAIM control before forwarding stick intent"
    );

    // 5. Center stick -> wait past center_release_s (1.5s) -> RELEASE control emitted (no HOLD).
    {
        let mut guard = bs.lock();
        guard.stick_active = false;
        guard.vx_mps = 0.0;
        guard.yaw_rps = 0.0;
    }
    assert!(
        wait_until(2500, || {
            srv.mock.recorded_operator_controls().iter().any(|(src, act, _)| {
                src == SOURCE_ID && *act == enums::OperatorMotionAction::RELEASE
            })
        })
        .await,
        "expected RELEASE after stick centered past center_release_s"
    );
    assert!(
        !srv.mock.recorded_operator_controls().iter().any(|(src, act, _)| {
            src == SOURCE_ID && *act == enums::OperatorMotionAction::HOLD
        }),
        "release_navd should emit RELEASE directly without redundant HOLD"
    );

    // 5b. E-stop release while holding a deflected RC stick must enforce await_center_unlock
    // and withhold velocity until the stick returns to center.
    {
        let mut guard = bs.lock();
        guard.remote_active = true;
        guard.stick_active = true;
        guard.vx_mps = 0.45;
        guard.yaw_rps = 0.0;
    }
    assert!(
        wait_until(1500, || srv.state.yunzhuo.snapshot().claimed).await,
        "bridge should re-claim on fresh stick deflection"
    );
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/safety/estop",
        &[],
        Some(json!({"reason": "yunzhuo_center_unlock_test"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert!(
        wait_until(1500, || !srv.state.yunzhuo.snapshot().claimed).await,
        "E-stop must release navd claim"
    );
    let samples_before_release = srv.mock.recorded_velocities().len();
    let (st, _) =
        http_json(srv.addr, Method::POST, "/api/v1/safety/estop/release", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert!(
        wait_until(1500, || srv.state.yunzhuo.snapshot().await_center_unlock).await,
        "releasing E-stop with deflected stick must engage await_center_unlock"
    );
    tokio::time::sleep(Duration::from_millis(120)).await;
    assert_eq!(
        srv.mock
            .recorded_velocities()
            .iter()
            .skip(samples_before_release)
            .filter(|v| v.source_id == SOURCE_ID && v.vx.abs() > 1e-6)
            .count(),
        0,
        "no nonzero velocity may be forwarded before stick centers"
    );
    // Center stick to unlock, then verify fresh deflection resumes forwarding.
    {
        let mut guard = bs.lock();
        guard.stick_active = false;
        guard.vx_mps = 0.0;
    }
    assert!(
        wait_until(1500, || !srv.state.yunzhuo.snapshot().await_center_unlock).await,
        "centering stick must clear await_center_unlock"
    );

    // 6. Switch to nav mode -> delegation remains active.
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "nav", "map_name": "office_y"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    tokio::time::sleep(Duration::from_millis(120)).await;
    assert!(bs.lock().delegated, "delegation must stay enabled in nav mode");

    // 7. Switch to raw teleop -> delegation disabled immediately.
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "teleop"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert!(
        wait_until(1500, || !bs.lock().delegated).await,
        "delegation must disable immediately on switch to teleop"
    );

    // 8. Refused delegation + retry backoff + recovery.
    {
        let mut guard = bs.lock();
        guard.refuse_delegation = true;
        guard.active_profile = "handstand".to_owned();
        guard.handstand_cmd = true;
        guard.delegation_calls.clear();
    }
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "teleop_avoid"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert!(
        wait_until(1500, || {
            let snap = srv.state.yunzhuo.snapshot();
            snap.delegation_degraded && snap.delegation_reason == "policy_disables_delegation"
        })
        .await,
        "expected policy_disables_delegation refusal detection"
    );
    let calls_after_refusal = bs.lock().delegation_calls.len();
    tokio::time::sleep(Duration::from_millis(250)).await;
    let calls_during_backoff = bs.lock().delegation_calls.len();
    assert_eq!(
        calls_after_refusal, calls_during_backoff,
        "bridge must back off POST delegation retries while refused"
    );

    // Clear refusal -> bridge recovers delegation after retry backoff (~1.0s).
    {
        let mut guard = bs.lock();
        guard.refuse_delegation = false;
        guard.handstand_cmd = false;
        guard.active_profile = "trot".to_owned();
    }
    assert!(
        wait_until(2500, || {
            bs.lock().delegated && !srv.state.yunzhuo.snapshot().delegation_degraded
        })
        .await,
        "bridge did not recover delegation after refusal cleared"
    );

    // 9. Graceful gateway shutdown -> bridge disables Brainstem delegation.
    if let Some(tx) = srv.shutdown_tx.take() {
        let _ = tx.send(());
    }
    assert!(
        wait_until(2000, || !bs.lock().delegated).await,
        "gateway shutdown must disable Brainstem delegation"
    );
}

// Verifies Wave 6 recordings CRUD, blackbox lifecycle, mode-switch active recording gate,
// and strict leading-alphanumeric safe-ID rejection.
#[tokio::test]
async fn recordings_crud_blackbox_mode_gate_and_safe_ids() {
    let srv = spawn_server("recordings", |_, _| {}).await;

    let (st, cat) = http_json(srv.addr, Method::GET, "/api/v1/recordings/catalog", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(cat["ok"], true);
    assert!(cat["topics"].as_array().unwrap().len() >= 5);

    let (st, streams) = http_json(srv.addr, Method::GET, "/api/v1/recordings/streams", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(streams["ok"], true);

    let (st, status) = http_json(srv.addr, Method::GET, "/api/v1/recordings/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(status["recording"], false);

    // Argv hygiene: reject flag-like or unsafe task_id and topics before recorder invocation.
    let (st, err) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/recordings/start",
        &[],
        Some(json!({"prefix": "fieldrun", "task_id": "--evil"})),
    )
    .await;
    assert_eq!(st, StatusCode::UNPROCESSABLE_ENTITY);
    assert_eq!(err["code"], "invalid_recording_task_id");

    for bad_topic in ["--evil-flag", "/slam/odom bad", "/slam/odom\nfoo"] {
        let (st, err) = http_json(
            srv.addr,
            Method::POST,
            "/api/v1/recordings/start",
            &[],
            Some(json!({"prefix": "fieldrun", "topics": [bad_topic]})),
        )
        .await;
        assert_eq!(st, StatusCode::UNPROCESSABLE_ENTITY, "bad topic {bad_topic:?}");
        assert_eq!(err["code"], "invalid_recording_topic");
    }

    // Start recording.
    let (st, started) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/recordings/start",
        &[],
        Some(json!({"prefix": "fieldrun", "capture_profile": "debug"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let sid = started["session_id"].as_str().unwrap().to_owned();
    assert!(sid.starts_with("fieldrun_"));

    // Active recording blocks mode switch and DELETE with 409.
    let (st, err) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "teleop"})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(err["code"], "recording_in_progress");

    let (st, err) = http_json(
        srv.addr,
        Method::DELETE,
        &format!("/api/v1/recordings/{sid}"),
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(err["code"], "recording_in_progress");

    // Stop recording.
    let (st, stopped) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/recordings/stop",
        &[],
        Some(json!({"expected_session_id": sid})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(stopped["state"], "completed");

    // Detail returns sanitized manifest (no internal session_directory).
    let (st, detail) = http_json(
        srv.addr,
        Method::GET,
        &format!("/api/v1/recordings/{sid}"),
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(detail["session"]["session_id"], sid);
    assert!(detail["session"].get("session_directory").is_none());

    // List includes session.
    let (st, list) = http_json(srv.addr, Method::GET, "/api/v1/recordings", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert!(list["sessions"]
        .as_array()
        .unwrap()
        .iter()
        .any(|s| s["session_id"] == sid));

    // Safe-ID rejection on GET & DELETE.
    for bad in ["-bad", ".hidden", "%2e%2e"] {
        let (st, _) = http_json(
            srv.addr,
            Method::GET,
            &format!("/api/v1/recordings/{bad}"),
            &[],
            None,
        )
        .await;
        assert_eq!(st, StatusCode::UNPROCESSABLE_ENTITY, "GET bad id {bad}");

        let (st, _) = http_json(
            srv.addr,
            Method::DELETE,
            &format!("/api/v1/recordings/{bad}"),
            &[],
            None,
        )
        .await;
        assert_eq!(st, StatusCode::UNPROCESSABLE_ENTITY, "DELETE bad id {bad}");
    }

    // Delete completed session succeeds.
    let (st, del) = http_json(
        srv.addr,
        Method::DELETE,
        &format!("/api/v1/recordings/{sid}"),
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(del["deleted"], true);

    // Stale local recording flag must not deadlock mode switches once disk catalog is idle.
    {
        let mut tel = srv.state.telemetry.write();
        tel.recording.active = true;
        tel.recording.state = "recording".to_owned();
    }
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "teleop"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert!(
        !srv.state.telemetry.read().recording.active,
        "stale local recording.active flag should clear when catalog is idle"
    );

    // Blackbox start -> save exports incident recording.
    let (st, bb_err) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/recordings/blackbox/save",
        &[],
        Some(json!({"note": "too early"})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(bb_err["code"], "blackbox_inactive");

    let (st, bb_started) =
        http_json(srv.addr, Method::POST, "/api/v1/recordings/blackbox/start", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(bb_started["state"], "recording");

    let (st, bb_saved) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/recordings/blackbox/save",
        &[],
        Some(json!({"before_s": 30, "after_s": 10, "note": "bump"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(bb_saved["ok"], true);
    let incident_sid = bb_saved["session_id"].as_str().unwrap();
    assert!(incident_sid.starts_with("incident_"));
}

// Verifies Wave 6 inspection routes, tasks lifecycle, schedules CRUD, evidence listing,
// and strict safe-ID rejection using `lingtu_inspection_core_rs`.
#[tokio::test]
async fn inspection_routes_tasks_schedules_evidence_and_safe_ids() {
    use lingtu_zenoh_bus::generated::enums;

    let srv = spawn_server("inspection", |_, ws| {
        let map_dir = ws.maps_dir.join("campus_a");
        fs::create_dir_all(&map_dir).unwrap();
        fs::write(map_dir.join("map.pcd"), b"PCD").unwrap();
        fs::write(ws.maps_dir.join("active_map.txt"), "campus_a\n").unwrap();

        let ev_dir = ws.root.join("inspection").join("evidence").join("requests").join("ev-001");
        fs::create_dir_all(&ev_dir).unwrap();
        fs::write(
            ev_dir.join("manifest.json"),
            serde_json::to_vec(&json!({
                "request": {"task_id": "t-1", "point_id": "p1"},
                "analysis": {"status": "ok"},
                "persistence": {"artifacts": ["frame.jpg"]}
            }))
            .unwrap(),
        )
        .unwrap();
    })
    .await;

    // 1. Status + Route CRUD.
    let (st, status) = http_json(srv.addr, Method::GET, "/api/v1/inspection/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(status["ok"], true);

    let route_body = json!({
        "id": "patrol_1",
        "name": "Morning Patrol",
        "map_id": "campus_a",
        "loop_count": 2,
        "failure_policy": "retry_then_skip",
        "points": [
            {"id": "p1", "x": 1.0, "y": 2.0, "z": 0.0, "dwell_s": 2.0, "action": "photo"},
            {"id": "p2", "x": 4.0, "y": 5.0, "z": 0.0, "dwell_s": 1.0, "action": "none"}
        ]
    });
    let (st, created) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/routes",
        &[],
        Some(route_body.clone()),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(created["route"]["id"], "patrol_1");
    assert_eq!(created["route"]["revision"], 1);

    let (st, list) = http_json(srv.addr, Method::GET, "/api/v1/inspection/routes", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(list["count"], 1);

    let (st, updated) = http_json(
        srv.addr,
        Method::PUT,
        "/api/v1/inspection/routes/patrol_1",
        &[],
        Some(route_body),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(updated["route"]["revision"], 2);

    // 2. Inspection tasks lifecycle: start -> pause -> resume -> cancel -> report.
    let (st, task_start) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/tasks",
        &[],
        Some(json!({"route_id": "patrol_1", "map_id": "campus_a", "task_id": "insp_run_1"})),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED);
    assert_eq!(task_start["task_id"], "insp_run_1");

    let (st, task_get) =
        http_json(srv.addr, Method::GET, "/api/v1/inspection/tasks/insp_run_1", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(task_get["state"], "validating");

    let (st, paused) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/tasks/insp_run_1/pause",
        &[],
        Some(json!({"reason": "operator_check"})),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED);
    assert_eq!(paused["state"], "paused");

    let (st, resumed) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/tasks/insp_run_1/resume",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED);
    assert_eq!(resumed["state"], "navigating");

    let (st, cancelled) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/tasks/insp_run_1/cancel",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED);
    assert_eq!(cancelled["state"], "cancelled");

    let (st, report) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/inspection/tasks/insp_run_1/report",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(report["summary"]["total_points"], 2);
    assert_eq!(report["timeline"].as_array().unwrap().len(), 4);

    let cmds = srv.mock.recorded_inspection_commands();
    assert_eq!(cmds.len(), 4);
    assert_eq!(cmds[0].0, enums::InspectionCommandKind::START);
    assert_eq!(cmds[1].0, enums::InspectionCommandKind::PAUSE);
    assert_eq!(cmds[2].0, enums::InspectionCommandKind::RESUME);
    assert_eq!(cmds[3].0, enums::InspectionCommandKind::CANCEL);

    // 3. Schedules CRUD.
    let sched_body = json!({
        "name": "Daily 9AM",
        "route_id": "patrol_1",
        "map_id": "campus_a",
        "start_date": "2026-12-01",
        "end_date": "2026-12-31",
        "local_time": "09:00",
        "frequency": "daily",
        "enabled": true
    });
    let (st, sched_created) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/schedules",
        &[],
        Some(sched_body.clone()),
    )
    .await;
    assert_eq!(st, StatusCode::CREATED);
    let sched_id = sched_created["id"].as_str().unwrap().to_owned();

    let (st, sched_list) =
        http_json(srv.addr, Method::GET, "/api/v1/inspection/schedules", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(sched_list["count"], 1);

    let (st, sched_upd) = http_json(
        srv.addr,
        Method::PUT,
        &format!("/api/v1/inspection/schedules/{sched_id}"),
        &[],
        Some(sched_body),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(sched_upd["version"], 2);

    let (st, sched_del) = http_json(
        srv.addr,
        Method::DELETE,
        &format!("/api/v1/inspection/schedules/{sched_id}"),
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(sched_del["deleted"], true);

    // 4. Evidence & safe-ID rejection.
    let (st, ev_list) =
        http_json(srv.addr, Method::GET, "/api/v1/inspection/evidence", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(ev_list["count"], 1);
    assert_eq!(ev_list["evidence"][0]["evidence_id"], "ev-001");

    let (st, _) =
        http_json(srv.addr, Method::GET, "/api/v1/inspection/routes/-bad", &[], None).await;
    assert_eq!(st, StatusCode::BAD_REQUEST);
    let (st, _) =
        http_json(srv.addr, Method::GET, "/api/v1/inspection/tasks/%2e%2e", &[], None).await;
    assert_eq!(st, StatusCode::BAD_REQUEST);

    // 5. Delete route.
    let (st, _) = http_json(
        srv.addr,
        Method::DELETE,
        "/api/v1/inspection/routes/patrol_1",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
}

// Verifies Wave 6 navigation tasks, plan preview, goal_candidate, directed exploration,
// and map operations (global/points json+binary, operations CRUD, import_pcd traversal guard,
// crop, mark_zone, edit_preview, save_as, validate_plan, build_octomap).
#[tokio::test]
async fn navigation_tasks_plan_directed_and_map_operations() {
    use lingtu_map_core_rs::common::LtMapPointXyz;
    use lingtu_map_core_rs::pcd::write_binary_xyz_pcd_file;

    let srv = spawn_server("nav_maps", |_, ws| {
        let src_pts = vec![
            LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 1.0, y: 1.0, z: 0.2 },
            LtMapPointXyz { x: 50.0, y: 50.0, z: 0.5 },
        ];
        write_binary_xyz_pcd_file(&ws.maps_dir.join("source_cloud.pcd"), &src_pts).unwrap();
        write_binary_xyz_pcd_file(&ws.root.join("outside.pcd"), &src_pts).unwrap();
    })
    .await;

    // 1. Navigation SHM path contracts, dds_snapshot, plan preview, goal_candidate (read-only).
    assert!(
        lingtu_gateway::zenoh_bridge::nav_status_file()
            .to_string_lossy()
            .ends_with("nav_endpoint_status.json")
            || std::env::var("LINGTU_NAV_STATUS_FILE").is_ok()
    );
    assert!(
        lingtu_gateway::zenoh_bridge::traversability_status_file()
            .to_string_lossy()
            .ends_with("traversability_status.json")
            || std::env::var("LINGTU_TRAVERSABILITY_STATUS_FILE").is_ok()
    );
    let (st, snap) =
        http_json(srv.addr, Method::GET, "/api/v1/navigation/dds_snapshot", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(snap["schema_version"], "lingtu.navigation.dds_snapshot.v1");

    let (st, plan) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/plan",
        &[],
        Some(json!({"x": 3.0, "y": 4.0, "z": 0.0})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(plan["feasible"], true);
    assert_eq!(plan["motion_published"], false);

    let (st, cand) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/goal_candidate",
        &[],
        Some(json!({"x": 2.0, "y": 1.0, "preview": true})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(cand["status"], "preview_feasible");
    assert_eq!(cand["motion_published"], false);

    // 2. Navigation tasks lifecycle.
    let (st, created) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/tasks",
        &[],
        Some(json!({"x": 2.5, "y": -1.0, "task_id": "navtask_1"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(created["task_id"], "navtask_1");

    let (st, list) = http_json(srv.addr, Method::GET, "/api/v1/navigation/tasks", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(list["count"], 1);

    let (st, pending) =
        http_json(srv.addr, Method::GET, "/api/v1/navigation/tasks/navtask_1", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(pending["state"], "PLANNING");
    assert_eq!(pending["request_id"], created["request_id"]);
    srv.report_execution(&created);
    let (st, detail) =
        http_json(srv.addr, Method::GET, "/api/v1/navigation/tasks/navtask_1", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(detail["state"], "EXECUTING");

    let (st, paused) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/tasks/navtask_1/pause",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED);
    assert_eq!(paused["state"], "PAUSED");

    let (st, resumed) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/tasks/navtask_1/resume",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED);
    assert_eq!(resumed["state"], "EXECUTING");

    let (st, cancelled) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/tasks/navtask_1/cancel",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(cancelled["state"], "CANCELLED");

    // 3. Directed exploration requires an active exploration run and forwards its identity.
    let (st, idle_dir) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/explore/directed",
        &[],
        Some(json!({"x": 5.0, "y": -2.0, "ttl_s": 20.0})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(idle_dir["error"], "exploration_not_active");

    let (st, exp_started) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/exploration/start",
        &[],
        Some(json!({"route": "live"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let active_run_id = exp_started["run_id"].as_str().unwrap().to_owned();
    assert!(!active_run_id.is_empty());

    let (st, dir_resp) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/explore/directed",
        &[],
        Some(json!({"x": 5.0, "y": -2.0, "ttl_s": 20.0})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(dir_resp["accepted"], true);

    let (st, clr_resp) =
        http_json(srv.addr, Method::POST, "/api/v1/explore/directed/clear", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(clr_resp["cleared"], true);
    let directed = srv.mock.recorded_directed_targets();
    assert_eq!(directed.len(), 2);
    assert_eq!(directed[0], Some((5.0, -2.0, 20.0)));
    assert_eq!(directed[1], None);
    let dir_ids = srv.mock.recorded_directed_identities();
    assert_eq!(dir_ids[0].0, active_run_id);
    assert!(!dir_ids[0].1.is_empty());
    assert_eq!(dir_ids[1].0, active_run_id);
    assert_eq!(dir_ids[1].1, dir_ids[0].1);

    // 4. Global map points (JSON + PCLD v2 binary).
    srv.state
        .ingest_points_pcld_v2(1, "map", &[[0.0, 0.0, 0.0], [1.0, 2.0, 0.3]], true);
    let (st, gp_json) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/map/global/points?max_points=100&format=json",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(gp_json["count"], 2);

    let (st, hdrs, bin_body) = http_req(
        srv.addr,
        Method::GET,
        "/api/v1/map/global/points?format=binary",
        &[],
        Bytes::new(),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert!(hdrs.contains_key("x-lingtu-global-mapping"));
    let parsed_frame = parse_and_validate_frame(&bin_body).expect("valid PCLD v2 global frame");
    assert_eq!(parsed_frame.header.count, 2);

    // 5. Save map -> map operations GET & POST action.
    let (st, saved) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/save",
        &[],
        Some(json!({"name": "floor1"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let op_id = saved["operation_id"].as_str().unwrap().to_owned();

    let (st, op_get) = http_json(
        srv.addr,
        Method::GET,
        &format!("/api/v1/maps/operations/{op_id}"),
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(op_get["operation_id"], op_id);

    let (st, op_act) = http_json(
        srv.addr,
        Method::POST,
        &format!("/api/v1/maps/operations/{op_id}/cancel"),
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(op_act["operation"]["state"], "CANCELLED");

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        &format!("/api/v1/maps/operations/{op_id}/badaction"),
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::BAD_REQUEST);

    // 6. import_pcd (valid inside root vs traversal outside root).
    let (st, imp_bad) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/import_pcd",
        &[],
        Some(json!({"name": "escaped", "source_path": "../outside.pcd"})),
    )
    .await;
    assert_eq!(st, StatusCode::FORBIDDEN);
    assert_eq!(imp_bad["code"], "path_forbidden");

    let (st, imp_ok) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/import_pcd",
        &[],
        Some(json!({"name": "imported_1", "source_path": "source_cloud.pcd"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(imp_ok["point_count"], 3);

    // 7. crop, mark_zone, edit_preview, save_as, build_octomap, validate_plan.
    let (st, cropped) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/imported_1/crop",
        &[],
        Some(json!({"bounds": {"min_x": -5.0, "max_x": 5.0, "min_y": -5.0, "max_y": 5.0, "min_z": -1.0, "max_z": 2.0}})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(cropped["point_count"], 2);
    assert_eq!(cropped["removed_points"], 1);

    let (st, zone) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/imported_1/mark_zone",
        &[],
        Some(json!({"center": [1.0, 1.0, 0.0], "radius": 0.8, "mode": "occupied"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(zone["edit_count"], 1);

    let (st, preview) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/imported_1/edit_preview",
        &[],
        Some(json!({"expected_source_content_epoch": 1, "operations": []})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(preview["point_count"], 2);

    let (st, save_as) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/imported_1/save_as",
        &[],
        Some(json!({"name": "imported_copy", "expected_source_content_epoch": 1, "operations": []})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(save_as["map_id"], "imported_copy");

    let (st, octo) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/imported_copy/build_octomap",
        &[],
        Some(json!({"resolution": 0.1})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(octo["octomap_ok"], true);

    // validate_plan rejects inactive map with 409, succeeds on active map (`floor1`).
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/imported_copy/validate_plan",
        &[],
        Some(json!({"x": 1.0, "y": 1.0})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);

    let (st, vp) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/floor1/validate_plan",
        &[],
        Some(json!({"x": 1.0, "y": 1.0})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(vp["feasible"], true);
    assert_eq!(vp["motion_published"], false);
}

// Verifies Wave 6 diagnostics, robot capabilities/IMU/sensors, logs CRUD + JSONL export,
// runtime dataflow, geography, measurements, valid gzip diagnostic_pack, and semantic AI proxy.
#[tokio::test]
async fn diagnostics_robot_logs_dataflow_geo_measurements_and_ai_proxy() {
    use lingtu_gateway::state::ImuSample;
    use lingtu_recording_core_rs::crc32::crc32_bytes;

    // 1. Gateway without agent_upstream -> AI sidecar routes return clean 503 JSON,
    // while native Follow / VisualServo routes answer locally with 200 OK.
    let srv_no_agent = spawn_server("diag_no_agent", |_, _| {}).await;
    for (method, path) in [
        (Method::POST, "/api/v1/instruction"),
        (Method::GET, "/api/v1/observations"),
        (Method::GET, "/api/v1/agent"),
        (Method::GET, "/api/v1/conversations"),
    ] {
        let (st, err) = http_json(srv_no_agent.addr, method, path, &[], None).await;
        assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE, "expected 503 on {path}");
        assert_eq!(err["code"], "semantic_sidecar_unavailable");
    }
    for path in ["/api/v1/follow/status", "/api/v1/visual_servo/status"] {
        let (st, body) = http_json(srv_no_agent.addr, Method::GET, path, &[], None).await;
        assert_eq!(st, StatusCode::OK, "expected native 200 on {path}");
        assert_eq!(body["mode"], "idle");
    }

    // 2. Local mock semantic AI sidecar (`lt-agent`) for instruction proxy test.
    let agent_app = Router::new()
        .route(
            "/api/v1/instruction",
            post(|| async { (StatusCode::OK, r#"{"ok":true,"via":"lt-agent","kind":"instruction"}"#) }),
        );
    let agent_listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let agent_addr = agent_listener.local_addr().unwrap();
    tokio::spawn(async move {
        let _ = axum::serve(agent_listener, agent_app).await;
    });

    let srv = spawn_server("diag_full", |cfg, _| {
        cfg.agent_upstream = Some(format!("http://{agent_addr}"));
        cfg.robot_model = "thunder_v4".to_owned();
    })
    .await;

    // Populate live IMU & joints telemetry.
    {
        let mut tel = srv.state.telemetry.write();
        tel.imu.push(ImuSample {
            seq: 0,
            stamp_s: 1_700_000_000.0,
            frame_id: "imu_link".to_owned(),
            orientation: [0.0, 0.0, 0.0, 1.0],
            angular_velocity: [0.01, -0.02, 0.03],
            linear_acceleration: [0.0, 0.0, 9.81],
        });
        tel.joints.robot_model = "thunder_v4".to_owned();
        tel.joints.names = vec!["FL_hip".to_owned(), "FR_hip".to_owned()];
        tel.joints.position = vec![0.1, -0.1];
        tel.joints.velocity = vec![0.0, 0.0];
        tel.joints.effort = vec![1.2, 1.3];
        tel.joints.stamp_s = 1_700_000_000.0;
        tel.joints.updated_at = Some(std::time::Instant::now());
    }

    // Robot capabilities, IMU, sensors.
    let (st, caps) = http_json(srv.addr, Method::GET, "/api/v1/robot/capabilities", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(caps["success"], true);
    assert_eq!(caps["robot"], "thunder_v4");
    assert_eq!(caps["sensors"]["imu"]["configured"], true);
    assert_eq!(caps["sensors"]["joints"]["joint_count"], 2);

    let (st, imu) = http_json(srv.addr, Method::GET, "/api/v1/robot/imu", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(imu["available"], true);
    assert_eq!(imu["count"], 1);

    let (st, imu_s) =
        http_json(srv.addr, Method::GET, "/api/v1/robot/sensors/imu", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(imu_s["sensor"], "imu");

    let (st, j_s) = http_json(srv.addr, Method::GET, "/api/v1/sensors/joints", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(j_s["values"]["joints"].as_array().unwrap().len(), 2);

    let (st, _) =
        http_json(srv.addr, Method::GET, "/api/v1/robot/sensors/nonexistent", &[], None).await;
    assert_eq!(st, StatusCode::NOT_FOUND);

    // Diagnostics endpoints + valid gzip ustar diagnostic_pack.
    let (st, fc) =
        http_json(srv.addr, Method::GET, "/api/v1/diagnostics/field-check", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(fc["read_only"], true);
    assert_eq!(fc["motion_published"], false);

    let (st, rc) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/diagnostics/routecheck/latest",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert!(rc.get("schema_version").is_some());

    let (st, ev) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/diagnostics/real-runtime-evidence/latest",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert!(ev.get("schema_version").is_some());

    let (st, hdrs, gz) = http_req(srv.addr, Method::GET, "/api/v1/diagnostic_pack", &[], Bytes::new()).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(hdrs[header::CONTENT_TYPE], "application/gzip");
    assert!(gz.len() > 20);
    assert_eq!(&gz[..3], &[0x1f, 0x8b, 0x08]);
    // Reconstruct raw tar bytes from RFC 1951 stored blocks and verify CRC32 + ISIZE + ustar entries.
    let mut pos = 10usize;
    let mut tar_out = Vec::new();
    loop {
        let bfinal = gz[pos];
        let len = u16::from_le_bytes([gz[pos + 1], gz[pos + 2]]) as usize;
        let nlen = u16::from_le_bytes([gz[pos + 3], gz[pos + 4]]);
        assert_eq!(len as u16, !nlen, "invalid stored-block NLEN");
        pos += 5;
        tar_out.extend_from_slice(&gz[pos..pos + len]);
        pos += len;
        if bfinal == 1 {
            break;
        }
    }
    let crc = u32::from_le_bytes([gz[pos], gz[pos + 1], gz[pos + 2], gz[pos + 3]]);
    let isize_v = u32::from_le_bytes([gz[pos + 4], gz[pos + 5], gz[pos + 6], gz[pos + 7]]);
    assert_eq!(crc, crc32_bytes(&tar_out));
    assert_eq!(isize_v, tar_out.len() as u32);
    let tar_str = String::from_utf8_lossy(&tar_out);
    assert!(tar_str.contains("diag/health.json"));
    assert!(tar_str.contains("diag/status.json"));
    assert!(tar_str.contains("diag/logs.jsonl"));

    // Runtime logs CRUD + JSONL export.
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/logs",
        &[],
        Some(json!({"message": "wheel slip detected", "level": "warn", "category": "safety"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let (st, logs) =
        http_json(srv.addr, Method::GET, "/api/v1/logs?level=warn", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(logs["count"], 1);
    assert_eq!(logs["entries"][0]["message"], "wheel slip detected");

    let (st, hdrs, ndjson) =
        http_req(srv.addr, Method::GET, "/api/v1/logs/export", &[], Bytes::new()).await;
    assert_eq!(st, StatusCode::OK);
    assert!(hdrs[header::CONTENT_TYPE].to_str().unwrap().contains("x-ndjson"));
    assert!(String::from_utf8_lossy(&ndjson).contains("wheel slip detected"));

    let (st, _) = http_json(srv.addr, Method::DELETE, "/api/v1/logs", &[], None).await;
    assert_eq!(st, StatusCode::OK);

    // Runtime dataflow observability.
    let (st, df) = http_json(srv.addr, Method::GET, "/api/v1/runtime/dataflow", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert!(df["topic_count"].as_u64().unwrap() > 10);

    let (st, topic) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/runtime/dataflow/topic?topic=/slam/odometry",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(topic["topic"], "/slam/odometry");

    let (st, sub) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/runtime/dataflow/subscribe",
        &[],
        Some(json!({"topics": ["/slam/odometry", "/nav/state"]})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(sub["ok"], true);
    assert_eq!(sub["stream_path"], "/api/v1/realtime/events");

    // Geography & measurements.
    let (st, geo) = http_json(srv.addr, Method::GET, "/api/v1/geography/location", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(geo["datum"], "WGS84");

    let (st, map_cfg) =
        http_json(srv.addr, Method::GET, "/api/v1/geography/map-config", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(map_cfg["service_host"], "/_AMapService");

    let (st, meas) = http_json(srv.addr, Method::GET, "/api/v1/measurements", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(meas["count"], 3);

    let (st, meas_imu) =
        http_json(srv.addr, Method::GET, "/api/v1/measurements/imu", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(meas_imu["sensor_id"], "imu");
    assert_eq!(meas_imu["fresh"], true);

    let (st, _) =
        http_json(srv.addr, Method::GET, "/api/v1/measurements/unknown_id", &[], None).await;
    assert_eq!(st, StatusCode::NOT_FOUND);

    // Semantic AI proxy forwarding when agent_upstream is configured.
    let (st, instr) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/instruction",
        &[],
        Some(json!({"text": "go to kitchen"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(instr["via"], "lt-agent");
    assert_eq!(instr["kind"], "instruction");

    let (st, follow) = http_json(srv.addr, Method::GET, "/api/v1/follow/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(follow["mode"], "idle");

    let (st, vs) =
        http_json(srv.addr, Method::GET, "/api/v1/visual_servo/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(vs["mode"], "idle");
}

struct ConfigurableTestBackend {
    inner: Arc<OfflineMockBackend>,
    live_zenoh: bool,
    nav_simple_err: std::sync::Mutex<Option<String>>,
    reject_estop: std::sync::Mutex<bool>,
    mapd_result: std::sync::Mutex<Result<Option<Value>, String>>,
    mapd_queries: std::sync::Mutex<Vec<Value>>,
}

impl ConfigurableTestBackend {
    fn new(live_zenoh: bool) -> Arc<Self> {
        Arc::new(Self {
            inner: OfflineMockBackend::new(),
            live_zenoh,
            nav_simple_err: std::sync::Mutex::new(None),
            reject_estop: std::sync::Mutex::new(false),
            mapd_result: std::sync::Mutex::new(Ok(None)),
            mapd_queries: std::sync::Mutex::new(Vec::new()),
        })
    }
}

impl RuntimeBackend for ConfigurableTestBackend {
    fn is_live_zenoh(&self) -> bool {
        self.live_zenoh
    }
    fn send_nav_goal(&self, req: &GoalDispatch) -> Result<CommandOutcome, String> {
        self.inner.send_nav_goal(req)
    }
    fn send_nav_simple(
        &self,
        kind: i32,
        task_id: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        if let Some(err) = self.nav_simple_err.lock().unwrap().clone() {
            return Err(err);
        }
        if kind == lingtu_zenoh_bus::generated::enums::NavigationCommandKind::ESTOP
            && *self.reject_estop.lock().unwrap()
        {
            return Ok(CommandOutcome {
                accepted: false,
                request_id: "rej-estop".to_owned(),
                task_id: task_id.to_owned(),
                reason: "injected estop rejection".to_owned(),
            });
        }
        self.inner.send_nav_simple(kind, task_id, reason)
    }
    fn wait_for_stop(&self, request_id: &str) -> Result<(), String> {
        self.inner.wait_for_stop(request_id)
    }
    fn configure_nav_mode(
        &self,
        control_mode: i32,
        teleop_local_planner: bool,
        map_id: &str,
        map_path: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        self.inner
            .configure_nav_mode(control_mode, teleop_local_planner, map_id, map_path, reason)
    }
    fn set_speed_limit(&self, max_speed_mps: f64, reason: &str) -> Result<CommandOutcome, String> {
        self.inner.set_speed_limit(max_speed_mps, reason)
    }
    fn set_task_speed_limit(
        &self,
        task_id: &str,
        max_speed_mps: f64,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        self.inner.set_task_speed_limit(task_id, max_speed_mps, reason)
    }
    fn switch_profile(&self, profile: &str, reason: &str) -> Result<CommandOutcome, String> {
        self.inner.switch_profile(profile, reason)
    }
    fn send_operator_control(
        &self,
        source_id: &str,
        epoch: u64,
        seq: u64,
        action: i32,
        ttl_ms: u32,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        self.inner
            .send_operator_control(source_id, epoch, seq, action, ttl_ms, reason)
    }
    fn send_operator_sample(
        &self,
        source_id: &str,
        epoch: u64,
        seq: u64,
        vx: f64,
        vy: f64,
        wz: f64,
        deadman: bool,
        manual_mode: bool,
        freshness_ms: u32,
    ) -> Result<(), String> {
        self.inner.send_operator_sample(
            source_id,
            epoch,
            seq,
            vx,
            vy,
            wz,
            deadman,
            manual_mode,
            freshness_ms,
        )
    }
    fn send_explore_command(
        &self,
        kind: i32,
        exploration_run_id: &str,
        product_session_id: &str,
        route: &str,
        map_id: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        self.inner
            .send_explore_command(kind, exploration_run_id, product_session_id, route, map_id, reason)
    }
    fn send_slam_relocalization(
        &self,
        action: &str,
        map_path: &str,
        initial_pose: Option<[f64; 4]>,
        timeout_s: f64,
    ) -> Result<SlamRelocOutcome, String> {
        self.inner
            .send_slam_relocalization(action, map_path, initial_pose, timeout_s)
    }
    fn mapd_query(&self, request: Value) -> Result<Option<Value>, String> {
        self.mapd_queries.lock().unwrap().push(request);
        self.mapd_result.lock().unwrap().clone()
    }
    fn map_activation(
        &self,
        op: MapActivationOp,
        map_id: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        self.inner.map_activation(op, map_id, reason)
    }
    fn clear_cloud(&self) -> Result<(), String> {
        self.inner.clear_cloud()
    }
    fn read_camera_jpeg(&self) -> Option<(Vec<u8>, u32, u32)> {
        self.inner.read_camera_jpeg()
    }
}

async fn spawn_custom_server(
    tag: &str,
    backend: Arc<dyn RuntimeBackend>,
) -> (SocketAddr, Arc<GatewayState>, TempWorkspace, oneshot::Sender<()>) {
    let ws = TempWorkspace::new(tag);
    let cfg = GatewayConfig {
        host: "127.0.0.1".to_owned(),
        port: 0,
        web_dist: Some(ws.web_dist.clone()),
        maps_dir: ws.maps_dir.clone(),
        modes_dir: PathBuf::from("config/system/modes"),
        robots_dir: PathBuf::from("config/robots"),
        recording_root: ws.root.join("recordings"),
        inspection_dir: ws.root.join("inspection"),
        whep_url: "http://127.0.0.1:1".to_owned(),
        agent_upstream: None,
        cloud_gateway_url: None,
        cloud_gateway_token: None,
        brainstem_admin_url: None,
        robot_model: String::new(),
        no_zenoh: true,
        slam_status_path: None,
        domain_id: 0,
        api_key: None,
        camera_shm_name: "/lingtu_test_unused".to_owned(),
        depth_shm_name: "/lingtu_test_unused_depth".to_owned(),
        vision_service_url: None,
        yolo_trt_engine: None,
        dino_trt_engine: None,
        vlm_url: None,
        vlm_model: String::new(),
        vlm_api_key: None,
        follow_distance: 1.5,
        follow_lost_timeout_s: 5.0,
        teleop_deadman_ms: 150,
        teleop_max_linear_mps: 0.5,
        teleop_max_lateral_mps: 0.5,
        teleop_max_yaw_rps: 1.0,
        profile: "standard".to_owned(),
        robot_name: "testbot".to_owned(),
    };
    let state = GatewayState::new(cfg, backend);
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let (tx, rx) = oneshot::channel();
    let state_clone = Arc::clone(&state);
    tokio::spawn(async move {
        let _ = serve_listener(listener, state_clone, async move {
            let _ = rx.await;
        })
        .await;
    });
    (addr, state, ws, tx)
}

#[tokio::test]
async fn safety_endpoints_fail_closed_on_dispatch_error() {
    let backend = ConfigurableTestBackend::new(false);
    let (addr, state, _ws, tx) = spawn_custom_server("safety_fail", backend.clone()).await;

    // Establish active non-zero motion first so `zero_output` is false before stop/estop.
    let (st, _) = http_json(
        addr,
        Method::POST,
        "/api/v1/commands/motion",
        &[],
        Some(json!({"vx": 0.5, "vy": 0.0, "wz": 0.0, "deadman": true})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(state.safety_json()["zero_output"], false);

    *backend.nav_simple_err.lock().unwrap() = Some("zenoh transport offline".to_owned());
    let (st, stop_err) = http_json(addr, Method::POST, "/api/v1/motion/stop", &[], None).await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    assert_eq!(stop_err["code"], "stop_failed");
    assert_eq!(state.safety_json()["zero_output"], false);
    assert!(!state.is_estop_latched());
    let (st, emergency) = http_json(addr, Method::POST, "/api/v1/stop", &[], None).await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    assert_eq!(emergency["code"], "estop_dispatch_failed");
    assert!(!state.is_estop_latched());
    assert_eq!(state.safety_json()["zero_output"], false);

    let (st, estop_err) = http_json(addr, Method::POST, "/api/v1/safety/estop", &[], None).await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    assert_eq!(estop_err["ok"], false);
    assert_eq!(estop_err["accepted"], false);
    assert_eq!(estop_err["estop_latched"], false);
    assert_eq!(estop_err["code"], "estop_dispatch_failed");
    assert_eq!(state.safety_json()["zero_output"], false);
    assert!(!state.is_estop_latched());

    *backend.nav_simple_err.lock().unwrap() = None;
    *backend.reject_estop.lock().unwrap() = true;
    let (st, estop_rej) = http_json(addr, Method::POST, "/api/v1/safety/estop", &[], None).await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(estop_rej["code"], "estop_rejected");
    assert_eq!(estop_rej["estop_latched"], false);
    assert!(!state.is_estop_latched());
    assert_eq!(state.safety_json()["zero_output"], false);

    *backend.reject_estop.lock().unwrap() = false;
    backend.inner.set_fail_stop(true);
    let (st, stop_rej) = http_json(addr, Method::POST, "/api/v1/motion/stop", &[], None).await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(stop_rej["code"], "stop_rejected");
    assert_eq!(state.safety_json()["zero_output"], false);

    // Once backend accepts ESTOP, latch and zero_output flip to true cleanly.
    let (st, estop_ok) = http_json(addr, Method::POST, "/api/v1/safety/estop", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(estop_ok["accepted"], true);
    assert_eq!(estop_ok["estop_latched"], true);
    assert!(state.is_estop_latched());
    assert_eq!(state.safety_json()["zero_output"], true);

    let _ = tx.send(());
}

#[tokio::test]
async fn live_zenoh_maps_fail_closed_and_forward_auto_process() {
    let backend = ConfigurableTestBackend::new(true);
    let (addr, _state, ws, tx) = spawn_custom_server("live_maps", backend.clone()).await;

    let site_dir = ws.maps_dir.join("site");
    fs::create_dir_all(&site_dir).unwrap();
    fs::write(site_dir.join("map.pcd"), b"PCD").unwrap();

    // 1. Live Zenoh mapd error/None must never fall through to local writes or placeholder octomap.
    *backend.mapd_result.lock().unwrap() = Err("mapd query timeout".to_owned());
    let (st, _) = http_json(
        addr,
        Method::POST,
        "/api/v1/maps/save",
        &[],
        Some(json!({"name": "no_fallback", "auto_process": false})),
    )
    .await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    assert!(!ws.maps_dir.join("no_fallback").exists());
    let q_save = backend.mapd_queries.lock().unwrap().pop().unwrap();
    assert_eq!(q_save["action"], "save_map");
    assert_eq!(q_save["auto_process"], false);

    let (st, _) = http_json(addr, Method::GET, "/api/v1/maps/operations/op-123", &[], None).await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    let q_op = backend.mapd_queries.lock().unwrap().pop().unwrap();
    assert_eq!(q_op["action"], "get_save_map_status");
    assert_eq!(q_op["job_id"], "op-123");

    *backend.mapd_result.lock().unwrap() = Ok(None);
    let (st, _) = http_json(
        addr,
        Method::POST,
        "/api/v1/maps/site/build_octomap",
        &[],
        Some(json!({"resolution": 0.1})),
    )
    .await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    assert!(!site_dir.join("octomap.ot").exists());

    // 2. Accepted async SaveMap from mapd returns 202 with sanitized operation contract,
    //    GET status/list sanitize paths & project processing, and actions follow status semantics.
    *backend.mapd_result.lock().unwrap() = Ok(Some(json!({
        "action": "save_map",
        "accepted": true,
        "success": true,
        "status": {
            "job_id": "job-42",
            "operation_id": "job-42",
            "map_id": "live_site",
            "state": "WAITING_SNAPSHOT",
            "phase": "CAPTURE",
            "progress": 0.08,
            "source_saved": false,
            "capture_dir": "/home/sunrise/data/lingtu/maps/.save_jobs/job-42/capture",
        }
    })));
    let (st, accepted) = http_json(
        addr,
        Method::POST,
        "/api/v1/maps/save",
        &[],
        Some(json!({"name": "live_site", "auto_process": false, "request_id": "req-gw-1"})),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED);
    assert_eq!(accepted["accepted"], true);
    assert_eq!(accepted["operation_id"], "job-42");
    assert!(accepted["success"].is_null());
    assert!(accepted.get("status").is_none());
    assert_eq!(accepted["operation"]["state"], "WAITING_SNAPSHOT");
    assert_eq!(accepted["operation"]["source_saved"], false);
    let accepted_raw = accepted.to_string();
    assert!(!accepted_raw.contains("capture_dir"));
    assert!(!accepted_raw.contains("/home/sunrise"));
    let q_save2 = backend.mapd_queries.lock().unwrap().pop().unwrap();
    assert_eq!(q_save2["request_id"], "req-gw-1");

    *backend.mapd_result.lock().unwrap() = Ok(Some(json!({
        "action": "get_save_map_status",
        "success": true,
        "status": {
            "job_id": "job-42",
            "operation_id": "job-42",
            "map_id": "live_site",
            "state": "SUCCEEDED",
            "phase": "DONE",
            "progress": 1.0,
            "source_saved": true,
            "capture_dir": "/home/sunrise/data/lingtu/maps/.save_jobs/job-42/capture",
            "source_report": {
                "source": "/home/sunrise/raw.pcd",
                "optimization": {"performed": true, "code": "optimized"},
                "dynamic_filter": {"performed": true, "success": true, "reason_code": "cleaned"},
            }
        }
    })));
    let (st, polled) = http_json(
        addr,
        Method::GET,
        "/api/v1/maps/operations/job-42",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(polled["operation_id"], "job-42");
    assert_eq!(polled["operation"]["state"], "SUCCEEDED");
    assert_eq!(
        polled["operation"]["processing"],
        json!({
            "optimization": {"performed": true, "reason_code": "optimized"},
            "cleanup": {"performed": true, "success": true, "reason_code": "cleaned"},
        })
    );
    let polled_raw = polled.to_string();
    assert!(!polled_raw.contains("capture_dir"));
    assert!(!polled_raw.contains("/home/sunrise"));

    *backend.mapd_result.lock().unwrap() = Ok(Some(json!({
        "action": "list_save_map_jobs",
        "success": true,
        "jobs": [{
            "job_id": "job-42",
            "map_id": "live_site",
            "state": "SUCCEEDED",
            "capture_dir": "/home/sunrise/data/lingtu/maps/.save_jobs/job-42/capture",
        }],
    })));
    let (st, listed) = http_json(addr, Method::GET, "/api/v1/maps/operations", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(listed["count"], 1);
    assert_eq!(listed["operations"][0]["operation_id"], "job-42");
    assert!(!listed.to_string().contains("capture_dir"));

    *backend.mapd_result.lock().unwrap() = Ok(Some(json!({
        "action": "reoptimize_save_map",
        "accepted": true,
        "success": true,
        "status": {
            "job_id": "opt-1",
            "source_job_id": "job-42",
            "map_id": "live_site",
            "state": "QUEUED",
        }
    })));
    let (st, reopt) = http_json(
        addr,
        Method::POST,
        "/api/v1/maps/operations/job-42/reoptimize",
        &[],
        Some(json!({"request_id": "opt-1"})),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED);
    assert!(reopt["success"].is_null());
    assert_eq!(reopt["operation_id"], "opt-1");
    assert_eq!(reopt["operation"]["source_operation_id"], "job-42");

    *backend.mapd_result.lock().unwrap() = Ok(Some(json!({
        "action": "cancel_save_map",
        "accepted": true,
        "success": true,
        "status": {
            "job_id": "job-42",
            "map_id": "live_site",
            "state": "CANCELLED",
            "reason_code": "cancelled",
        }
    })));
    let (st, cancelled) = http_json(
        addr,
        Method::POST,
        "/api/v1/maps/operations/job-42/cancel",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(cancelled["success"], true);
    assert_eq!(cancelled["operation"]["state"], "CANCELLED");

    // Live Zenoh rename/delete/crop/save_as/edit_preview must fail closed on mapd timeout/error.
    *backend.mapd_result.lock().unwrap() = Err("mapd offline".to_owned());
    let (st, _) = http_json(
        addr,
        Method::POST,
        "/api/v1/maps/site/rename",
        &[],
        Some(json!({"new_name": "site_renamed"})),
    )
    .await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    assert!(ws.maps_dir.join("site").is_dir());

    let (st, _) = http_json(addr, Method::DELETE, "/api/v1/maps/site", &[], None).await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    assert!(ws.maps_dir.join("site").is_dir());

    let _ = tx.send(());
}

#[tokio::test]
async fn batch6c_contracts_teleop_lease_localization_and_missing_routes() {
    let srv = spawn_server("batch6c", |_, ws| {
        let map_dir = ws.maps_dir.join("hall");
        fs::create_dir_all(&map_dir).unwrap();
        fs::write(map_dir.join("map.pcd"), b"PCD-BYTES").unwrap();
        let rec_dir = ws.root.join("recordings").join("rec_01");
        fs::create_dir_all(rec_dir.join("camera")).unwrap();
        fs::write(rec_dir.join("camera/clip.mkv"), b"MKV").unwrap();
        {
            use lingtu_recording_core_rs::mcap_session::{ChannelDefinition, McapSessionWriter};
            use lingtu_recording_core_rs::recording_core::RecordedMessage;
            let mut writer = McapSessionWriter::open(
                rec_dir.join("dds/sensors.mcap"),
                "module lingtu {};".to_owned(),
                vec![ChannelDefinition {
                    canonical_topic: "/slam/odometry".to_owned(),
                    wire_topic: "rt/slam/odometry".to_owned(),
                    idl_type: "lingtu::Odometry".to_owned(),
                    qos_profile: "Reliable".to_owned(),
                }],
                64 * 1024,
            )
            .unwrap();
            writer
                .write(&RecordedMessage {
                    wire_topic: "rt/slam/odometry".to_owned(),
                    log_time_ns: 1_000_000_000,
                    publish_time_ns: 1_000_000_000,
                    sequence: 1,
                    payload: vec![0, 1, 0, 0, 1, 2, 3, 4],
                })
                .unwrap();
            writer.commit().unwrap();
        }
        fs::write(
            rec_dir.join("session.json"),
            serde_json::to_vec(&json!({
                "version": 1,
                "session_id": "rec_01",
                "state": "completed",
                "children": [
                    {"name": "cam", "artifacts": ["camera/clip.mkv"]},
                    {"name": "dds", "artifacts": ["dds/sensors.mcap"], "selected_topics": ["/slam/odometry"]}
                ]
            }))
            .unwrap(),
        )
        .unwrap();
        let ev_dir = ws.root.join("inspection").join("evidence").join("requests").join("ev_9");
        fs::create_dir_all(&ev_dir).unwrap();
        fs::write(ev_dir.join("frame.jpg"), b"\xff\xd8\xff\xd9").unwrap();
        fs::write(
            ev_dir.join("manifest.json"),
            serde_json::to_vec(&json!({
                "schema_version": "lingtu.inspection.evidence.v1",
                "evidence_id": "ev_9",
                "request": {"request_id": "ev_9", "action": "capture:overview"},
                "analysis": {"support": "none", "verdict": "inconclusive"},
                "persistence": {
                    "persisted": true,
                    "artifacts": [{
                        "kind": "rgb",
                        "path": "frame.jpg",
                        "media_type": "image/jpeg",
                        "bytes": 4
                    }]
                }
            }))
            .unwrap(),
        )
        .unwrap();
    })
    .await;

    // 1. Canonical bootstrap, state, path, mode, and nameless save + request_id echo.
    let (st, boot) = http_json(srv.addr, Method::GET, "/api/v1/app/bootstrap", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(boot["media"]["teleop_ws"], "/ws/teleop");
    assert_eq!(boot["media"]["map_minimap"], "/api/v1/maps/{name}/minimap");
    assert_eq!(boot["links"]["map_minimap"], "/api/v1/maps/{name}/minimap");
    assert!(boot["control"]["teleop"]["limits"]["max_vx_mps"].is_number());
    assert!(boot["robot"].is_object());

    let (st, state_v) = http_json(srv.addr, Method::GET, "/api/v1/state", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert!(state_v["ts"].is_number());
    assert!(state_v["localization"]["odometry"]["frame_id"].is_string());
    assert!(state_v["navigation"]["control"]["authority"].is_string());
    assert!(state_v["navigation"]["motion"]["permission"].is_string());
    assert!(state_v["navigation"]["goal_admission"]["state"].is_string());
    assert_eq!(state_v["lease"]["active"], false);

    let (st, mode_v) = http_json(srv.addr, Method::GET, "/api/v1/mode", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert!(mode_v.get("active_map").is_some());

    let (st, path_v) = http_json(srv.addr, Method::GET, "/api/v1/path", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert!(path_v["path"].is_array());

    let (st, save_v) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/map/save",
        &[],
        Some(json!({"request_id": "req-auto-1"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(save_v["request_id"], "req-auto-1");
    assert!(save_v["name"].as_str().unwrap().starts_with("map_"));

    // 2. Localization seeded mode validation + map-tracking default enabled=true.
    let (st, err) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/localization/relocalizations",
        &[],
        Some(json!({"map_name": "hall", "mode": "seeded"})),
    )
    .await;
    assert_eq!(st, StatusCode::BAD_REQUEST);
    assert_eq!(err["code"], "initial_pose_required");

    let (st, reloc) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/localization/relocalizations",
        &[],
        Some(json!({"map_name": "hall", "mode": "seeded", "initial_pose": {"x": 1.0, "y": 2.0, "z": 0.0, "yaw": 0.3}})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(reloc["action"], "seeded_relocalize");

    let (st, track) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/localization/map-tracking",
        &[],
        Some(json!({"map_name": "hall"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(track["action"], "track_against_map");

    // 3. Control lease enforcement (403 on non-holder, E-stop/Stop unblocked).
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/lease",
        &[],
        Some(json!({"action": "acquire", "client_id": "op-a", "ttl": 30})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let (st, err) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/goal",
        &[("x-client-id", "op-b")],
        Some(json!({"x": 1.0, "y": 2.0})),
    )
    .await;
    assert_eq!(st, StatusCode::FORBIDDEN);
    assert_eq!(err["code"], "control_lease");

    let (st, stopped) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/stop",
        &[("x-client-id", "op-b")],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(stopped["estop_latched"], true);
    let (st, blocked) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/goal",
        &[("x-client-id", "op-a")],
        Some(json!({"x": 1.0, "y": 2.0})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(blocked["code"], "estop_latched");
    let (st, release) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/safety/estop/release",
        &[("x-client-id", "op-a")],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(release["estop_latched"], false);

    let (st, goal_ok) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/goal",
        &[("x-client-id", "op-a")],
        Some(json!({"x": 1.0, "y": 2.0, "task_id": "t-lease-1"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let req_id = goal_ok["request_id"].as_str().unwrap();

    srv.report_execution(&goal_ok);
    let (st, t_det) =
        http_json(srv.addr, Method::GET, "/api/v1/navigation/tasks/t-lease-1", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(t_det["status"]["lifecycle_state_name"], "EXECUTING");

    let (st, g_det) = http_json(
        srv.addr,
        Method::GET,
        &format!("/api/v1/navigation/goals/{req_id}"),
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(g_det["found"], true);

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/tasks/t-lease-1/speed-limit",
        &[("x-client-id", "op-a")],
        Some(json!({"max_speed_mps": 0.7})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    // Release lease before teleop WS check.
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/lease",
        &[],
        Some(json!({"action": "release", "client_id": "op-a"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    // 4. Teleop WS: string input_window, request_id echo, ingress_ack/control_ack, single-operator + takeover.
    let (mut ws1_r, mut ws1_w) = ws_connect(srv.addr, "/ws/teleop?client_id=c1", "").await;
    let _ = ws1_r.read_message().await.unwrap(); // ready
    ws1_w
        .write_all(&encode_frame(
            OP_TEXT,
            br#"{"type":"input_request","request_id":"r-in-1"}"#,
            true,
            Some([1, 2, 3, 4]),
        ))
        .await
        .unwrap();
    let WsMessage::Text(in_ack_s) = ws1_r.read_message().await.unwrap().unwrap() else {
        panic!("expected input_ack");
    };
    let in_ack: Value = serde_json::from_str(&in_ack_s).unwrap();
    assert_eq!(in_ack["type"], "input_ack");
    assert_eq!(in_ack["request_id"], "r-in-1");
    let win = in_ack["input_window"].as_str().expect("string input_window");

    let vel_msg = json!({
        "type": "velocity", "request_id": "r-vel-1", "input_window": win,
        "deadman": true, "vx_mps": 0.3, "vy_mps": 0.0, "yaw_rps": 0.0
    })
    .to_string();
    ws1_w
        .write_all(&encode_frame(OP_TEXT, vel_msg.as_bytes(), true, Some([5, 6, 7, 8])))
        .await
        .unwrap();
    let WsMessage::Text(v_ack_s) = ws1_r.read_message().await.unwrap().unwrap() else {
        panic!("expected ingress_ack");
    };
    let v_ack: Value = serde_json::from_str(&v_ack_s).unwrap();
    assert_eq!(v_ack["type"], "ingress_ack");
    assert_eq!(v_ack["request_id"], "r-vel-1");

    // Second client without takeover is rejected with control_in_use.
    let (mut ws2_r, _ws2_w) = ws_connect(srv.addr, "/ws/teleop?client_id=c2", "").await;
    let WsMessage::Text(rej_s) = ws2_r.read_message().await.unwrap().unwrap() else {
        panic!("expected control_rejected");
    };
    let rej: Value = serde_json::from_str(&rej_s).unwrap();
    assert_eq!(rej["type"], "control_rejected");
    assert_eq!(rej["error"], "control_in_use");

    // Takeover succeeds and displaces ws1.
    let (mut ws3_r, _ws3_w) =
        ws_connect(srv.addr, "/ws/teleop?client_id=c3&takeover=true", "").await;
    let WsMessage::Text(r3_s) = ws3_r.read_message().await.unwrap().unwrap() else {
        panic!("expected ready for takeover");
    };
    assert_eq!(serde_json::from_str::<Value>(&r3_s).unwrap()["type"], "ready");
    let WsMessage::Text(disp_s) = ws1_r.read_message().await.unwrap().unwrap() else {
        panic!("expected displacement notice");
    };
    assert_eq!(
        serde_json::from_str::<Value>(&disp_s).unwrap()["error"],
        "control_taken_over"
    );

    // 5. Missing routes: maps PCD, no_go, locations PUT, recording files/validate, evidence artifact/review.
    let (st, _, pcd) = http_req(srv.addr, Method::GET, "/api/v1/maps/hall/pcd", &[], Bytes::new()).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(pcd.as_ref(), b"PCD-BYTES");

    let (st, _) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/maps/hall/no_go",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);

    let (st, _) = http_json(
        srv.addr,
        Method::PUT,
        "/api/v1/locations/charger",
        &[],
        Some(json!({"x": 0.5, "y": -0.5})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let (st, _, mkv) = http_req(
        srv.addr,
        Method::GET,
        "/api/v1/recordings/rec_01/files/camera/clip.mkv",
        &[],
        Bytes::new(),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(mkv.as_ref(), b"MKV");

    let (st, val_r) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/recordings/rec_01/validate",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(val_r["valid"], true);

    let (st, _, jpg) = http_req(
        srv.addr,
        Method::GET,
        "/api/v1/inspection/evidence/ev_9/artifacts/rgb",
        &[],
        Bytes::new(),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(jpg.as_ref(), b"\xff\xd8\xff\xd9");

    let (st, rev) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/evidence/ev_9/review",
        &[],
        Some(json!({"verdict": "anomaly", "note": "cable loose"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(rev["review"]["verdict"], "anomaly");

    // 6. Cloud cache reset clears latest_scan_frame and resets scan_sequence cleanly.
    let _ = srv.state.ingest_points_pcld_v2(2, "body", &[[1.0, 2.0, 0.5]], true);
    let reset_frame = srv.state.reset_cloud_cache();
    let reset_layout = parse_and_validate_frame(&reset_frame).unwrap();
    assert_eq!(reset_layout.header.stream_code, 3);
    assert_eq!(reset_layout.header.sequence, 1);
    let next_scan = srv
        .state
        .ingest_points_pcld_v2(2, "body", &[[2.0, 3.0, 0.5]], true)
        .unwrap();
    let next_layout = parse_and_validate_frame(&next_scan).unwrap();
    assert_eq!(next_layout.header.epoch, reset_layout.header.epoch);
    assert!(next_layout.header.sequence > reset_layout.header.sequence);
}

// Verify Step 2 Codex findings: teleop input window expiry, configured limits clamp,
// task-bound speed limits, terminal NavigationGoalStatus updates, navigation status
// projection (authority/motion/goal_admission), activation timeout fallback, and
// load_map rollback preserving prior active maps.
#[tokio::test]
async fn step2_control_safety_nav_contracts() {
    use lingtu_gateway::zenoh_bridge::{apply_nav_goal_status, apply_nav_state_to_telemetry};
    use lingtu_zenoh_bus::generated::{enums, messages as msg};

    let srv = spawn_server("step2_contracts", |cfg, ws| {
        cfg.teleop_deadman_ms = 80;
        cfg.teleop_max_linear_mps = 0.6;
        cfg.teleop_max_lateral_mps = 0.4;
        cfg.teleop_max_yaw_rps = 0.9;
        for name in ["map_a", "map_b"] {
            let dir = ws.maps_dir.join(name);
            fs::create_dir_all(&dir).unwrap();
            fs::write(dir.join("map.pcd"), b"PCD").unwrap();
        }
    })
    .await;

    // 1. Bootstrap publishes configured limits with yaw_rad_s (not hardcoded 1.2 / angular_rps).
    let (st, boot) = http_json(srv.addr, Method::GET, "/api/v1/app/bootstrap", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    let limits = &boot["control"]["teleop"]["limits"];
    assert_eq!(limits["linear_mps"], 0.6);
    assert_eq!(limits["lateral_mps"], 0.4);
    assert_eq!(limits["yaw_rad_s"], 0.9);
    assert!(limits.get("angular_rps").is_none());

    // 2. Navigation status projection before fresh navd sample reports UNKNOWN.
    let (st, st_init) = http_json(srv.addr, Method::GET, "/api/v1/state", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(st_init["navigation"]["goal_admission"]["state"], "UNKNOWN");
    assert_eq!(st_init["navigation"]["motion"]["permission"], "UNKNOWN");
    assert_eq!(st_init["navigation"]["control"]["authority"], "UNKNOWN");

    // 3. Fresh teleop navd state blocks goals; autonomy clears motion and accepts goals;
    // operator_takeover maps to OPERATOR authority and HELD motion permission.
    {
        let mut nav = msg::NavigationState::default();
        nav.control_mode = enums::NavigationControlMode::TELEOP;
        nav.authority = "teleop".to_owned();
        apply_nav_state_to_telemetry(&mut srv.state.telemetry.write(), nav);
    }
    let (_, st_teleop) = http_json(srv.addr, Method::GET, "/api/v1/state", &[], None).await;
    assert_eq!(st_teleop["navigation"]["goal_admission"]["state"], "BLOCKED");
    assert_eq!(st_teleop["navigation"]["motion"]["permission"], "CLEAR");
    assert_eq!(st_teleop["navigation"]["control"]["authority"], "OPERATOR");

    {
        let mut nav = msg::NavigationState::default();
        nav.control_mode = enums::NavigationControlMode::AUTONOMY;
        nav.authority = "autonomy".to_owned();
        apply_nav_state_to_telemetry(&mut srv.state.telemetry.write(), nav);
    }
    let (_, st_auto) = http_json(srv.addr, Method::GET, "/api/v1/state", &[], None).await;
    assert_eq!(st_auto["navigation"]["goal_admission"]["state"], "ACCEPTING");
    assert_eq!(st_auto["navigation"]["motion"]["permission"], "CLEAR");
    assert_eq!(st_auto["navigation"]["control"]["authority"], "AUTONOMY");

    {
        let mut nav = msg::NavigationState::default();
        nav.control_mode = enums::NavigationControlMode::AUTONOMY;
        nav.authority = "operator_takeover".to_owned();
        apply_nav_state_to_telemetry(&mut srv.state.telemetry.write(), nav);
    }
    let (_, st_takeover) = http_json(srv.addr, Method::GET, "/api/v1/state", &[], None).await;
    assert_eq!(st_takeover["navigation"]["control"]["authority"], "OPERATOR");
    assert_eq!(st_takeover["navigation"]["control"]["resume_required"], true);
    assert_eq!(st_takeover["navigation"]["motion"]["permission"], "HELD");
    assert_eq!(st_takeover["navigation"]["goal_admission"]["state"], "BLOCKED");

    // 4. Teleop ingress replies to input_request for Web compat, forwards finite speeds without
    // redundant Gateway clamping (navd/driver own platform limits), and accepts delayed tokens.
    let (mut ws_r, mut ws_w) = ws_connect(srv.addr, "/ws/teleop?client_id=t1", "").await;
    let _ = ws_r.read_message().await.unwrap();
    ws_w.write_all(&encode_frame(
        OP_TEXT,
        br#"{"type":"input_request","request_id":"req-clamp"}"#,
        true,
        Some([1, 2, 3, 4]),
    ))
    .await
    .unwrap();
    let WsMessage::Text(ack1) = ws_r.read_message().await.unwrap().unwrap() else {
        panic!("expected input_ack");
    };
    let tok1 = serde_json::from_str::<Value>(&ack1).unwrap()["input_window"]
        .as_str()
        .unwrap()
        .to_owned();
    let vel_hi = json!({
        "type": "velocity", "request_id": "req-hi", "input_window": tok1,
        "deadman": true, "vx_mps": 2.5, "vy_mps": -2.0, "yaw_rps": 3.0
    })
    .to_string();
    ws_w.write_all(&encode_frame(OP_TEXT, vel_hi.as_bytes(), true, Some([2, 3, 4, 5])))
        .await
        .unwrap();
    let WsMessage::Text(v_ack) = ws_r.read_message().await.unwrap().unwrap() else {
        panic!("expected ingress_ack");
    };
    let v_val: Value = serde_json::from_str(&v_ack).unwrap();
    assert_eq!(v_val["vx"], 2.5);
    assert_eq!(v_val["vy"], -2.0);
    assert_eq!(v_val["wz"], 3.0);

    ws_w.write_all(&encode_frame(
        OP_TEXT,
        br#"{"type":"input_request","request_id":"req-exp"}"#,
        true,
        Some([3, 4, 5, 6]),
    ))
    .await
    .unwrap();
    let WsMessage::Text(ack2) = ws_r.read_message().await.unwrap().unwrap() else {
        panic!("expected input_ack");
    };
    let tok2 = serde_json::from_str::<Value>(&ack2).unwrap()["input_window"]
        .as_str()
        .unwrap()
        .to_owned();
    tokio::time::sleep(Duration::from_millis(120)).await;
    let vel_late = json!({
        "type": "velocity", "request_id": "req-late", "input_window": tok2,
        "deadman": true, "vx_mps": 0.2, "vy_mps": 0.0, "yaw_rps": 0.0
    })
    .to_string();
    ws_w.write_all(&encode_frame(OP_TEXT, vel_late.as_bytes(), true, Some([4, 5, 6, 7])))
        .await
        .unwrap();
    let late_ack: Value = loop {
        let WsMessage::Text(msg_s) = ws_r.read_message().await.unwrap().unwrap() else {
            panic!("expected ingress_ack");
        };
        let v: Value = serde_json::from_str(&msg_s).unwrap();
        if v["type"] == "deadman_timeout" {
            continue;
        }
        break v;
    };
    assert_eq!(late_ack["type"], "ingress_ack");
    assert_eq!(late_ack["accepted"], true);
    assert_eq!(late_ack["vx"], 0.2);

    // 5. Task speed limit rejects mismatched/nonexistent task IDs; NavigationGoalStatus REACHED transitions goal history.
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/tasks/ghost-task/speed-limit",
        &[],
        Some(json!({"max_speed_mps": 0.5})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);

    let (st, goal_v) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/goal",
        &[],
        Some(json!({"x": 2.0, "y": 1.0, "task_id": "task-fin-1"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let req_id = goal_v["request_id"].as_str().unwrap().to_owned();

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/tasks/wrong-task/speed-limit",
        &[],
        Some(json!({"max_speed_mps": 0.5})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);

    apply_nav_goal_status(
        &srv.state,
        &msg::NavigationGoalStatus {
            task_id: "task-fin-1".to_owned(),
            request_id: req_id.clone(),
            state: enums::NavigationGoalState::REACHED,
            reason: "goal_reached".to_owned(),
            ..Default::default()
        },
    );
    let (st, g_after) = http_json(
        srv.addr,
        Method::GET,
        &format!("/api/v1/navigation/goals/{req_id}"),
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(g_after["state"], "SUCCESS");

    // 6. load_map relocalization failure restores previous active map (not Clear),
    // and reloading the already-active map never clears it on SLAM failure.
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/load",
        &[],
        Some(json!({"name": "map_a", "relocalize": false})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    srv.mock.set_fail_slam_action(Some("start-localization".to_owned()));
    let before_ops = srv.mock.recorded_map_activations().len();
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/load",
        &[],
        Some(json!({"name": "map_b", "relocalize": true})),
    )
    .await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    let ops = srv.mock.recorded_map_activations();
    assert_eq!(ops.last(), Some(&(lingtu_gateway::state::MapActivationOp::Restore, "map_a".to_owned())));
    assert!(ops.len() >= before_ops + 2);

    let before_reload = srv.mock.recorded_map_activations().len();
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/load",
        &[],
        Some(json!({"name": "map_a", "relocalize": true})),
    )
    .await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    let ops_reload = srv.mock.recorded_map_activations();
    assert_eq!(ops_reload.len(), before_reload + 1, "reloading already-active map must not rollback/clear it");
}

// Verify Step 3 Codex findings: live mapd wire actions for no_go, stairs, surface,
// build_occupancy, voxel edits, saved-points XYZ rows; PCD identity headers + preview LOD;
// chunks 404 fallback; location pose gating and LocationOperationResponse collection shape.
#[tokio::test]
async fn step3_maps_annotations_and_locations_parity() {
    use lingtu_map_core_rs::common::LtMapPointXyz;
    use lingtu_map_core_rs::pcd::write_binary_xyz_pcd_file;

    // A. Live Zenoh native mapd dispatcher contract checks.
    let live_backend = ConfigurableTestBackend::new(true);
    let (live_addr, _live_state, _live_ws, _live_tx) =
        spawn_custom_server("step3_live_mapd", live_backend.clone()).await;

    *live_backend.mapd_result.lock().unwrap() = Ok(Some(json!({
        "success": true,
        "map_id": "hall",
        "content_epoch": 3,
        "regions": [],
        "stairs": [],
        "edits": [{"op": "clear"}],
    })));

    // 1. no_go GET / PUT / DELETE -> get_no_go_regions / set_no_go_region / delete_no_go_region.
    let (st, _) = http_json(live_addr, Method::GET, "/api/v1/maps/hall/no_go", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    let (st, _) = http_json(
        live_addr,
        Method::PUT,
        "/api/v1/maps/hall/no_go",
        &[],
        Some(json!({
            "expected_content_epoch": 3,
            "region": {
                "id": "ng-drop",
                "label": "Drop",
                "kind": "no_go",
                "min": [0.0, 1.0, -0.5],
                "max": [2.0, 3.0, 1.5]
            }
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let (st, _) = http_json(
        live_addr,
        Method::DELETE,
        "/api/v1/maps/hall/no_go/ng-drop?expected_content_epoch=3",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    // 2. stairs GET / PUT {stair_id} / DELETE {stair_id} -> list_stairs / set_stair / delete_stair.
    let (st, _) = http_json(live_addr, Method::GET, "/api/v1/maps/hall/stairs", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    let (st, _) = http_json(
        live_addr,
        Method::PUT,
        "/api/v1/maps/hall/stairs/north_1",
        &[],
        Some(json!({"name": "North", "content_epoch": 3, "frame_id": "map"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let (st, _) = http_json(
        live_addr,
        Method::DELETE,
        "/api/v1/maps/hall/stairs/north_1?content_epoch=3",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    // 3. surface GET forwards options; build_occupancy empty POST sends build_occupancy_snapshot.
    let (st, _) = http_json(
        live_addr,
        Method::GET,
        "/api/v1/maps/hall/surface?headroom_m=0.8&radius_m=0.25&max_hole_area_m2=0.3&max_slope=0.5",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let (st, _) = http_json(
        live_addr,
        Method::POST,
        "/api/v1/maps/hall/build_occupancy",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    // 4. voxel edits uses get_voxel_edits and maps map_not_found to HTTP 404 (not 200).
    let (st, vox_ok) =
        http_json(live_addr, Method::GET, "/api/v1/maps/hall/voxels/edits", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(vox_ok["count"], 1);
    *live_backend.mapd_result.lock().unwrap() = Ok(Some(json!({
        "success": false,
        "reason_code": "map_not_found",
        "message": "missing map"
    })));
    let (st, _) =
        http_json(live_addr, Method::GET, "/api/v1/maps/hall/voxels/edits", &[], None).await;
    assert_eq!(st, StatusCode::NOT_FOUND);

    let queries = live_backend.mapd_queries.lock().unwrap().clone();
    assert_eq!(queries[0]["action"], "get_no_go_regions");
    assert_eq!(queries[1]["action"], "set_no_go_region");
    assert_eq!(queries[1]["region_id"], "ng-drop");
    assert_eq!(queries[1]["min_x"], 0.0);
    assert_eq!(queries[1]["max_z"], 1.5);
    assert_eq!(queries[1]["region_label"], "Drop");
    assert_eq!(queries[1]["expected_content_epoch"], 3);
    assert_eq!(queries[2]["action"], "delete_no_go_region");
    assert_eq!(queries[2]["region_id"], "ng-drop");
    assert_eq!(queries[3]["action"], "list_stairs");
    assert_eq!(queries[4]["action"], "set_stair");
    assert_eq!(queries[4]["stair_id"], "north_1");
    assert!(queries[4]["annotation_json"].as_str().unwrap().contains("North"));
    assert_eq!(queries[5]["action"], "delete_stair");
    assert_eq!(queries[5]["stair_id"], "north_1");
    assert_eq!(queries[5]["content_epoch"], 3);
    assert_eq!(queries[6]["action"], "get_surface_map");
    assert_eq!(queries[6]["headroom_m"], 0.8);
    assert_eq!(queries[6]["radius_m"], 0.25);
    assert_eq!(queries[6]["max_hole_area_m2"], 0.3);
    assert_eq!(queries[6]["max_slope"], 0.5);
    assert_eq!(queries[7]["action"], "build_occupancy_snapshot");
    assert_eq!(queries[7]["map_id"], "hall");
    assert_eq!(queries[8]["action"], "get_voxel_edits");

    // 4b. Live saved map points returns XYZ rows with mapd content_epoch/frame_id when active.
    *live_backend.mapd_result.lock().unwrap() = Ok(Some(json!({
        "success": true,
        "active": {"present": true, "map_id": "hall"},
        "map_id": "hall",
        "frame_id": "map",
        "content_epoch": 4,
        "point_count": 2,
        "points": [[0.0, 0.0, 0.0], [1.0, 2.0, 0.5]],
    })));
    let (st, pts_v) =
        http_json(live_addr, Method::GET, "/api/v1/maps/hall/points", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(pts_v["layout"], "xyz_rows");
    assert_eq!(pts_v["content_epoch"], 4);
    assert_eq!(pts_v["count"], 2);
    assert_eq!(pts_v["points"][1].as_array().unwrap().len(), 3);

    // P0-10: Inactive map without disk PCD returns 404 (not 409); when saved on disk,
    // /points serves read-only voxel-downsampled preview instead of 409 map_not_active.
    *live_backend.mapd_result.lock().unwrap() = Ok(Some(json!({
        "success": true,
        "active": {"present": true, "map_id": "other_map"},
    })));
    let (st, missing_err) =
        http_json(live_addr, Method::GET, "/api/v1/maps/hall/points", &[], None).await;
    assert_eq!(st, StatusCode::NOT_FOUND);
    assert_eq!(missing_err["error"], "map_not_found");

    let live_hall = _live_ws.maps_dir.join("hall");
    fs::create_dir_all(&live_hall).unwrap();
    write_binary_xyz_pcd_file(
        &live_hall.join("map.pcd"),
        &[
            LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 1.0, y: 0.5, z: 0.2 },
            LtMapPointXyz { x: 2.0, y: 1.0, z: 0.4 },
        ],
    )
    .unwrap();
    fs::write(
        live_hall.join("metadata.json"),
        serde_json::to_vec(&json!({"content_epoch": 4, "frame_id": "map"})).unwrap(),
    )
    .unwrap();
    let (st, disk_pts) =
        http_json(live_addr, Method::GET, "/api/v1/maps/hall/points", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(disk_pts["source"], "disk_preview");
    assert_eq!(disk_pts["is_active"], false);
    assert_eq!(disk_pts["read_only"], true);
    assert_eq!(disk_pts["count"], 3);
    assert_eq!(disk_pts["content_epoch"], 4);

    // 4c. Live minimap renders mapd points as PNG/JSON and rejects stale epochs.
    *live_backend.mapd_result.lock().unwrap() = Ok(Some(json!({
        "success": true,
        "map_id": "hall",
        "frame_id": "map",
        "content_epoch": 4,
        "points": [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 1.0, 0.8]],
    })));
    let (st, hdrs, png_bytes) = http_req(
        live_addr,
        Method::GET,
        "/api/v1/maps/hall/minimap?content_epoch=4",
        &[],
        Bytes::new(),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert!(png_bytes.starts_with(b"\x89PNG\r\n\x1a\n"));
    assert_eq!(hdrs.get("x-lingtu-content-epoch").unwrap(), "4");
    assert!(hdrs.get("x-lingtu-minimap-meta").is_some());
    let (st, mm) = http_json(
        live_addr,
        Method::GET,
        "/api/v1/maps/hall/minimap?format=json",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert!(mm["image_png_b64"].as_str().unwrap().len() > 16);
    assert_eq!(mm["rendered_points"], 3);
    let (st, _) = http_json(
        live_addr,
        Method::GET,
        "/api/v1/maps/hall/minimap?content_epoch=3",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);

    // B. Artifact headers, chunks 404 fallback, offline fail-closed, and locations.
    let srv = spawn_server("step3_artifacts", |_, ws| {
        let hall = ws.maps_dir.join("hall");
        fs::create_dir_all(&hall).unwrap();
        let pts = vec![
            LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 1.0, y: 0.0, z: 0.0 },
        ];
        write_binary_xyz_pcd_file(&hall.join("map.pcd"), &pts).unwrap();
        fs::write(hall.join("preview.pcd"), b"PREVIEW-PCD").unwrap();
        fs::write(
            hall.join("metadata.json"),
            serde_json::to_vec(&json!({"content_epoch": 4, "frame_id": "map"})).unwrap(),
        )
        .unwrap();
    })
    .await;

    // 5. PCD headers + lod=preview serves preview.pcd with immutable cache when epoch matches.
    let (st, hdrs, body) = http_req(
        srv.addr,
        Method::GET,
        "/api/v1/maps/hall/pcd?lod=preview&epoch=4",
        &[],
        Bytes::new(),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(body.as_ref(), b"PREVIEW-PCD");
    assert_eq!(hdrs.get("x-lingtu-map-id").unwrap(), "hall");
    assert_eq!(hdrs.get("x-lingtu-content-epoch").unwrap(), "4");
    assert_eq!(hdrs.get("x-lingtu-frame-id").unwrap(), "map");
    assert!(hdrs.get("cache-control").unwrap().to_str().unwrap().contains("immutable"));

    // 6. Chunks returns 404 chunks_not_available so Web falls back to /pcd.
    let (st, ch_404) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/maps/hall/chunks?format=binary&x=0&y=0&radius=10",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::NOT_FOUND);
    assert_eq!(ch_404["detail"]["reason_code"], "chunks_not_available");

    let chunk_pts = vec![
        LtMapPointXyz { x: 1.0, y: 1.0, z: 0.5 },
        LtMapPointXyz { x: 2.0, y: 1.0, z: 0.5 },
        LtMapPointXyz { x: 50.0, y: 50.0, z: 0.5 },
    ];
    let pcd_meta = fs::metadata(srv._workspace.maps_dir.join("hall").join("map.pcd")).unwrap();
    let pcd_mtime_ns = pcd_meta
        .modified()
        .unwrap()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap()
        .as_nanos()
        .min(i64::MAX as u128) as i64;
    let plan = lingtu_map_core_rs::spatial_chunks::build_spatial_chunk_plan(
        &chunk_pts,
        20.0,
        1,
        pcd_meta.len(),
        pcd_mtime_ns,
    );
    assert!(plan.should_write);
    let chunks_dir = srv._workspace.maps_dir.join("hall").join(".chunks");
    fs::create_dir_all(&chunks_dir).unwrap();
    fs::write(chunks_dir.join("manifest.bin"), &plan.manifest_bytes).unwrap();
    for tile in &plan.tiles {
        fs::write(
            chunks_dir.join(format!("c_{}_{}.bin", tile.cx, tile.cy)),
            &tile.payload_bytes,
        )
        .unwrap();
    }
    let (st, hdrs, ch_bin) = http_req(
        srv.addr,
        Method::GET,
        "/api/v1/maps/hall/chunks?format=binary&x=1&y=1&radius=5",
        &[],
        Bytes::new(),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let ch_meta: Value =
        serde_json::from_str(hdrs.get("x-lingtu-map-chunks").unwrap().to_str().unwrap()).unwrap();
    assert_eq!(ch_meta["count"], 2);
    assert_eq!(ch_bin.len(), 2 * 16);

    // 7. Offline mapd-owned routes fail closed (503) instead of competing with mapd.
    let (st, _) =
        http_json(srv.addr, Method::POST, "/api/v1/maps/hall/build_occupancy", &[], None).await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    let (st, _) =
        http_json(srv.addr, Method::GET, "/api/v1/maps/hall/surface", &[], None).await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    let (st, _) =
        http_json(srv.addr, Method::GET, "/api/v1/maps/hall/points", &[], None).await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);

    // 10. PUT /locations/{name} requires coords unless use_current_pose=true with fresh map-frame odom,
    // and returns LocationOperationResponse including locations.locations.
    let (st, _) =
        http_json(srv.addr, Method::PUT, "/api/v1/locations/dock", &[], Some(json!({}))).await;
    assert_eq!(st, StatusCode::BAD_REQUEST);

    let (st, _) = http_json(
        srv.addr,
        Method::PUT,
        "/api/v1/locations/dock",
        &[],
        Some(json!({"use_current_pose": true})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);

    {
        let mut tel = srv.state.telemetry.write();
        tel.odom.x = 3.5;
        tel.odom.y = -1.25;
        tel.odom.frame_id = "odom".to_owned();
        tel.odom.updated_at = Some(std::time::Instant::now());
    }
    let (st, _) = http_json(
        srv.addr,
        Method::PUT,
        "/api/v1/locations/dock",
        &[],
        Some(json!({"use_current_pose": true})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);

    srv.state.telemetry.write().odom.frame_id = "map".to_owned();
    let (st, loc_v) = http_json(
        srv.addr,
        Method::PUT,
        "/api/v1/locations/dock",
        &[],
        Some(json!({"use_current_pose": true})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(loc_v["location"]["x"], 3.5);
    assert_eq!(loc_v["locations"]["count"], 1);
    assert_eq!(loc_v["locations"]["locations"][0]["name"], "dock");
}

// Verify Step 4 Codex findings: streaming recording downloads/archives with
// terminal+declared manifest boundary, real MCAP summary/validation, and
// manifest-resolved inspection artifacts/measurements + append-only reviews.json.
#[tokio::test]
async fn step4_recordings_streaming_mcap_and_inspection_parity() {
    use lingtu_recording_core_rs::mcap_session::{ChannelDefinition, McapSessionWriter};
    use lingtu_recording_core_rs::recording_core::RecordedMessage;

    let large_payload: Vec<u8> = (0..(150 * 1024)).map(|i| (i % 251) as u8).collect();
    let large_payload_setup = large_payload.clone();
    let measurement_bytes = b"PK\x03\x04thermal-npz-frame".to_vec();
    let measurement_bytes_setup = measurement_bytes.clone();

    let srv = spawn_server("step4", move |_, ws| {
        // 1. Completed recording with real MCAP, large declared clip, undeclared file, and raw host fields.
        let rec_ok = ws.root.join("recordings").join("rec_done");
        fs::create_dir_all(rec_ok.join("camera")).unwrap();
        fs::write(rec_ok.join("camera/clip.mkv"), &large_payload_setup).unwrap();
        fs::write(rec_ok.join("undeclared.secret"), b"DO-NOT-EXPORT").unwrap();
        {
            let mut writer = McapSessionWriter::open(
                rec_ok.join("dds/sensors.mcap"),
                "module lingtu {};".to_owned(),
                vec![
                    ChannelDefinition {
                        canonical_topic: "/slam/odometry".to_owned(),
                        wire_topic: "rt/slam/odometry".to_owned(),
                        idl_type: "lingtu::Odometry".to_owned(),
                        qos_profile: "Reliable".to_owned(),
                    },
                    ChannelDefinition {
                        canonical_topic: "/nav/state".to_owned(),
                        wire_topic: "rt/nav/state".to_owned(),
                        idl_type: "lingtu::NavigationState".to_owned(),
                        qos_profile: "Reliable".to_owned(),
                    },
                ],
                64 * 1024,
            )
            .unwrap();
            writer
                .write(&RecordedMessage {
                    wire_topic: "rt/slam/odometry".to_owned(),
                    log_time_ns: 1_000_000_000,
                    publish_time_ns: 1_000_000_000,
                    sequence: 1,
                    payload: vec![0, 1, 0, 0, 10, 20],
                })
                .unwrap();
            writer
                .write(&RecordedMessage {
                    wire_topic: "rt/slam/odometry".to_owned(),
                    log_time_ns: 2_000_000_000,
                    publish_time_ns: 2_000_000_000,
                    sequence: 2,
                    payload: vec![0, 1, 0, 0, 30, 40],
                })
                .unwrap();
            writer
                .write(&RecordedMessage {
                    wire_topic: "rt/nav/state".to_owned(),
                    log_time_ns: 3_000_000_000,
                    publish_time_ns: 3_000_000_000,
                    sequence: 1,
                    payload: vec![0, 1, 0, 0, 50, 60],
                })
                .unwrap();
            writer.commit().unwrap();
        }
        fs::write(
            rec_ok.join("session.json"),
            serde_json::to_vec(&json!({
                "version": 1,
                "session_id": "rec_done",
                "state": "completed",
                "session_directory": "/secret/host/path/rec_done",
                "children": [
                    {
                        "name": "dds",
                        "argv": ["/opt/lingtu/bin/lingtu_dds_recorder", "--secret"],
                        "artifacts": ["dds/sensors.mcap"],
                        "selected_topics": ["/slam/odometry", "/nav/state", "/imu/raw"]
                    },
                    {
                        "name": "camera",
                        "argv": ["/opt/lingtu/bin/lingtu_camera_recorder"],
                        "artifacts": ["camera/clip.mkv"]
                    }
                ]
            }))
            .unwrap(),
        )
        .unwrap();

        // 2. Active (non-terminal) recording must reject downloads/archives/validation with 409.
        let rec_active = ws.root.join("recordings").join("rec_live");
        fs::create_dir_all(rec_active.join("camera")).unwrap();
        fs::write(rec_active.join("camera/clip.mkv"), b"PARTIAL").unwrap();
        fs::write(
            rec_active.join("session.json"),
            serde_json::to_vec(&json!({
                "version": 1,
                "session_id": "rec_live",
                "state": "recording",
                "children": [{"name": "camera", "artifacts": ["camera/clip.mkv"]}]
            }))
            .unwrap(),
        )
        .unwrap();

        // 3. Completed recording with NO declared DDS MCAP artifact.
        let rec_no_dds = ws.root.join("recordings").join("rec_nodds");
        fs::create_dir_all(&rec_no_dds).unwrap();
        fs::write(
            rec_no_dds.join("session.json"),
            serde_json::to_vec(&json!({
                "version": 1,
                "session_id": "rec_nodds",
                "state": "completed",
                "children": []
            }))
            .unwrap(),
        )
        .unwrap();

        // 4. Completed recording with truncated/corrupt MCAP.
        let rec_bad = ws.root.join("recordings").join("rec_corrupt");
        fs::create_dir_all(rec_bad.join("dds")).unwrap();
        fs::write(rec_bad.join("dds/sensors.mcap"), b"\x89MCAP0\r\ntruncated").unwrap();
        fs::write(
            rec_bad.join("session.json"),
            serde_json::to_vec(&json!({
                "version": 1,
                "session_id": "rec_corrupt",
                "state": "completed",
                "children": [{"name": "dds", "artifacts": ["dds/sensors.mcap"]}]
            }))
            .unwrap(),
        )
        .unwrap();

        // 5. Inspection evidence with committed manifest, rgb artifact, and measurement-<sensor>.npz.
        let ev_dir = ws
            .root
            .join("inspection")
            .join("evidence")
            .join("requests")
            .join("ev_step4");
        fs::create_dir_all(&ev_dir).unwrap();
        fs::write(ev_dir.join("capture.jpg"), b"\xff\xd8\xff\xe0jpg").unwrap();
        fs::write(ev_dir.join("measurement-thermal-0.npz"), &measurement_bytes_setup).unwrap();
        fs::write(
            ev_dir.join("manifest.json"),
            serde_json::to_vec(&json!({
                "schema_version": "lingtu.inspection.evidence.v1",
                "evidence_id": "ev_step4",
                "request": {"request_id": "ev_step4", "action": "capture:thermal"},
                "analysis": {"support": "supported", "verdict": "normal"},
                "persistence": {
                    "persisted": true,
                    "artifacts": [
                        {
                            "kind": "rgb",
                            "path": "capture.jpg",
                            "media_type": "image/jpeg",
                            "bytes": 7
                        },
                        {
                            "kind": "measurement",
                            "sensor_id": "thermal-0",
                            "modality": "thermal",
                            "path": "measurement-thermal-0.npz",
                            "media_type": "application/x-npz",
                            "bytes": measurement_bytes_setup.len(),
                            "metadata": {"unit": "celsius"}
                        }
                    ]
                }
            }))
            .unwrap(),
        )
        .unwrap();
    })
    .await;

    // Non-terminal session is blocked from file download and archive export.
    let (st, err) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/recordings/rec_live/files/camera/clip.mkv",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(err["code"], "recording_not_terminal");

    let (st, err) =
        http_json(srv.addr, Method::GET, "/api/v1/recordings/rec_live/archive", &[], None).await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(err["code"], "recording_not_terminal");

    // Undeclared files (including raw session.json) are rejected with 404.
    let (st, err) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/recordings/rec_done/files/undeclared.secret",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::NOT_FOUND);
    assert_eq!(err["code"], "recording_artifact_not_found");

    let (st, _) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/recordings/rec_done/files/session.json",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::NOT_FOUND);

    // Declared large file streams intact with exact Content-Length.
    let (st, hdrs, body) = http_req(
        srv.addr,
        Method::GET,
        "/api/v1/recordings/rec_done/files/camera/clip.mkv",
        &[],
        Bytes::new(),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(
        hdrs.get("content-length").and_then(|v| v.to_str().ok()),
        Some(large_payload.len().to_string().as_str())
    );
    assert_eq!(body.as_ref(), large_payload.as_slice());

    // Archive tar stream contains sanitized public manifest + declared files, never undeclared files or host paths.
    let (st, hdrs, tar_bytes) =
        http_req(srv.addr, Method::GET, "/api/v1/recordings/rec_done/archive", &[], Bytes::new())
            .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(
        hdrs.get("content-type").and_then(|v| v.to_str().ok()),
        Some("application/x-tar")
    );
    let mut tar_entries: std::collections::HashMap<String, Vec<u8>> =
        std::collections::HashMap::new();
    let mut off = 0usize;
    while off + 512 <= tar_bytes.len() {
        let block = &tar_bytes[off..off + 512];
        if block.iter().all(|&b| b == 0) {
            break;
        }
        let name_end = block[..100].iter().position(|&b| b == 0).unwrap_or(100);
        let name = String::from_utf8_lossy(&block[..name_end]).into_owned();
        let size_s = String::from_utf8_lossy(&block[124..136])
            .trim_matches(|c| c == '\0' || c == ' ')
            .to_owned();
        let size = usize::from_str_radix(&size_s, 8).unwrap();
        off += 512;
        tar_entries.insert(name, tar_bytes[off..off + size].to_vec());
        off += ((size + 511) / 512) * 512;
    }
    assert!(tar_entries.contains_key("rec_done/session.json"));
    assert!(tar_entries.contains_key("rec_done/dds/sensors.mcap"));
    assert_eq!(
        tar_entries.get("rec_done/camera/clip.mkv").unwrap().as_slice(),
        large_payload.as_slice()
    );
    assert!(!tar_entries.contains_key("rec_done/undeclared.secret"));
    let exported_manifest: Value =
        serde_json::from_slice(&tar_entries["rec_done/session.json"]).unwrap();
    assert!(exported_manifest.get("session_directory").is_none());
    assert!(exported_manifest["children"][0].get("argv").is_none());

    // Real MCAP summary matches RecordingSummaryResponse contract.
    let (st, sum) =
        http_json(srv.addr, Method::GET, "/api/v1/recordings/rec_done/summary", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(sum["ok"], true);
    assert_eq!(sum["summary"]["message_count"], 3);
    assert_eq!(sum["summary"]["start_time_ns"], 1_000_000_000u64);
    assert_eq!(sum["summary"]["end_time_ns"], 3_000_000_000u64);
    assert_eq!(sum["summary"]["duration_ns"], 2_000_000_000u64);
    assert_eq!(sum["summary"]["missing_topics"], json!(["/imu/raw"]));
    let topics = sum["summary"]["topics"].as_array().unwrap();
    assert_eq!(topics.len(), 2);
    assert_eq!(topics[0]["topic"], "/nav/state");
    assert_eq!(topics[0]["replayable"], false);
    assert_eq!(topics[1]["topic"], "/slam/odometry");
    assert_eq!(topics[1]["message_count"], 2);
    assert_eq!(topics[1]["replayable"], true);

    // Real MCAP validation matches RecordingValidationResponse contract.
    let (st, val) =
        http_json(srv.addr, Method::POST, "/api/v1/recordings/rec_done/validate", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(val["ok"], true);
    assert_eq!(val["validation"]["ok"], true);
    assert_eq!(val["validation"]["mode"], "validate");
    assert_eq!(val["validation"]["validated_messages"], 3);
    assert_eq!(val["validation"]["skipped_record_only"], 1);

    // Missing DDS artifact returns 404 (never valid: true); corrupt MCAP returns 422.
    let (st, err) =
        http_json(srv.addr, Method::POST, "/api/v1/recordings/rec_nodds/validate", &[], None).await;
    assert_eq!(st, StatusCode::NOT_FOUND);
    assert_eq!(err["code"], "recording_dds_artifact_missing");

    let (st, err) =
        http_json(srv.addr, Method::POST, "/api/v1/recordings/rec_corrupt/validate", &[], None)
            .await;
    assert_eq!(st, StatusCode::UNPROCESSABLE_ENTITY);
    assert_eq!(err["code"], "recording_validation_failed");

    // Inspection manifest-based artifact & measurement downloads + integrity check.
    let (st, hdrs, rgb) = http_req(
        srv.addr,
        Method::GET,
        "/api/v1/inspection/evidence/ev_step4/artifacts/rgb",
        &[],
        Bytes::new(),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(hdrs.get("content-type").and_then(|v| v.to_str().ok()), Some("image/jpeg"));
    assert_eq!(rgb.as_ref(), b"\xff\xd8\xff\xe0jpg");

    let (st, hdrs, npz) = http_req(
        srv.addr,
        Method::GET,
        "/api/v1/inspection/evidence/ev_step4/measurements/thermal-0",
        &[],
        Bytes::new(),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(
        hdrs.get("content-type").and_then(|v| v.to_str().ok()),
        Some("application/x-npz")
    );
    assert_eq!(npz.as_ref(), measurement_bytes.as_slice());

    let (st, _) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/inspection/evidence/ev_step4/artifacts/invalid_kind",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::BAD_REQUEST);

    // Append-only reviews.json history with verdict validation and dedup, visible on reload.
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/evidence/ev_step4/review",
        &[],
        Some(json!({"verdict": "not_valid", "note": "bad"})),
    )
    .await;
    assert_eq!(st, StatusCode::BAD_REQUEST);

    let (st, r1) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/evidence/ev_step4/review",
        &[],
        Some(json!({"verdict": "normal", "note": "baseline"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(r1["evidence"]["review"]["verdict"], "normal");
    assert!(r1["evidence"]["review"]["reviewed_at"].is_string());

    // Duplicate consecutive review does not add a duplicate entry.
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/evidence/ev_step4/review",
        &[],
        Some(json!({"verdict": "normal", "note": "baseline"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    // Second distinct review appends without losing the first.
    let (st, r2) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/evidence/ev_step4/review",
        &[],
        Some(json!({"verdict": "anomaly", "note": "hot cable"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(r2["evidence"]["review"]["verdict"], "anomaly");
    assert_eq!(r2["evidence"]["review"]["note"], "hot cable");

    let ev_dir = srv
        ._workspace
        .root
        .join("inspection")
        .join("evidence")
        .join("requests")
        .join("ev_step4");
    assert!(!ev_dir.join("review.json").exists());
    let history: Vec<Value> =
        serde_json::from_slice(&fs::read(ev_dir.join("reviews.json")).unwrap()).unwrap();
    assert_eq!(history.len(), 2);
    assert_eq!(history[0]["verdict"], "normal");
    assert_eq!(history[1]["verdict"], "anomaly");

    // Reloading evidence detail reflects the latest persisted review.
    let (st, detail) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/inspection/evidence/ev_step4",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(detail["evidence"]["review"]["verdict"], "anomaly");

    // Byte-size tampering on a manifest-declared measurement triggers 409 integrity failure.
    fs::write(ev_dir.join("measurement-thermal-0.npz"), b"SHORT").unwrap();
    let (st, err) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/inspection/evidence/ev_step4/measurements/thermal-0",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(err["code"], "inspection_evidence_integrity_failed");
}

#[tokio::test]
async fn pure_rust_cloud_ai_agent_navigates_poi_inspects_camera_and_tests_health() {
    use axum::http::{HeaderMap, HeaderName};
    use axum::response::IntoResponse;
    use std::sync::atomic::{AtomicUsize, Ordering};

    let nav_calls = Arc::new(AtomicUsize::new(0));
    let nav_calls_bg = Arc::clone(&nav_calls);
    let vision_calls = Arc::new(AtomicUsize::new(0));
    let vision_calls_bg = Arc::clone(&vision_calls);

    let mock_cloud = Router::new()
        .route(
            "/voice/healthz",
            get(|| async {
                (
                    StatusCode::OK,
                    [(header::CONTENT_TYPE, "application/json")],
                    r#"{"ok":true,"service":"doso-voice-gateway","upstreams":{"chat":true}}"#,
                )
            }),
        )
        .route(
            "/voice/v1/chat/completions",
            post(move |headers: HeaderMap, body: Bytes| {
                let nav_calls = Arc::clone(&nav_calls_bg);
                let vision_calls = Arc::clone(&vision_calls_bg);
                async move {
                    let _ = body;
                    assert_eq!(headers["authorization"], "Bearer rust-test-token");
                    let purpose = headers["x-voice-purpose"].to_str().unwrap();
                    if purpose == "vision" {
                        vision_calls.fetch_add(1, Ordering::SeqCst);
                        return (
                            StatusCode::OK,
                            [
                                (header::CONTENT_TYPE, "application/json"),
                                (HeaderName::from_static("x-doso-provider"), "dashscope"),
                                (HeaderName::from_static("x-doso-model"), "qwen3-vl-plus"),
                                (HeaderName::from_static("x-doso-route-purpose"), "vision"),
                                (HeaderName::from_static("x-doso-failover"), "false"),
                            ],
                            r#"{"choices":[{"finish_reason":"stop","message":{"role":"assistant","content":"门口无障碍物"}}]}"#,
                        )
                            .into_response();
                    }
                    assert_eq!(purpose, "nav_plan");
                    let n = nav_calls.fetch_add(1, Ordering::SeqCst);
                    let resp_body = if n == 0 {
                        r#"{"choices":[{"finish_reason":"tool_calls","message":{"role":"assistant","content":"","tool_calls":[{"id":"t1","type":"function","function":{"name":"navigate_to_poi","arguments":"{\"name\":\"charger\"}"}},{"id":"t2","type":"function","function":{"name":"inspect_camera","arguments":"{\"question\":\"前方有没有障碍？\"}"}}]}}]}"#
                    } else {
                        r#"{"choices":[{"finish_reason":"stop","message":{"role":"assistant","content":"已前往充电桩，画面显示门口无障碍物。"}}]}"#
                    };
                    (
                        StatusCode::OK,
                        [
                            (header::CONTENT_TYPE, "application/json"),
                            (HeaderName::from_static("x-doso-provider"), "dashscope"),
                            (HeaderName::from_static("x-doso-model"), "kimi-k3.1-pro"),
                            (HeaderName::from_static("x-doso-route-purpose"), "nav_plan"),
                            (HeaderName::from_static("x-doso-failover"), "false"),
                        ],
                        resp_body,
                    )
                        .into_response()
                }
            }),
        );

    let cloud_listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let cloud_addr = cloud_listener.local_addr().unwrap();
    tokio::spawn(async move {
        let _ = axum::serve(cloud_listener, mock_cloud).await;
    });

    let srv = spawn_server("rust_cloud_agent", |cfg, ws| {
        cfg.agent_upstream = None;
        cfg.cloud_gateway_url = Some(format!("http://{cloud_addr}/voice"));
        cfg.cloud_gateway_token = Some("rust-test-token".to_owned());
        let map_dir = ws.maps_dir.join("office_hq");
        fs::create_dir_all(&map_dir).unwrap();
        fs::write(ws.maps_dir.join("active_map.txt"), "office_hq\n").unwrap();
        fs::write(
            map_dir.join("pois.json"),
            r#"[{"id":"p1","name":"charger","x":4.2,"y":-1.5,"z":0.0,"yaw":1.57,"label":"充电桩","notes":""}]"#,
        )
        .unwrap();
    })
    .await;
    srv.mock.set_camera_jpeg(vec![0xFF, 0xD8, 0xFF, 0xD9], 640, 480);

    // 1. /api/v1/agent/options reports native Rust multi-turn + instruction support
    let (st, opts) = http_json(srv.addr, Method::GET, "/api/v1/agent/options", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(opts["available"], true);
    assert_eq!(opts["instruction_available"], true);
    assert_eq!(opts["reason"], "native_rust_agent");
    assert_eq!(opts["provider"], "doso_gateway");
    assert_eq!(opts["default_model"], "nav_plan");

    // 2. /api/v1/agent/connections/test verifies live /voice/healthz
    let (st, conn) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/agent/connections/test",
        &[],
        Some(json!({"provider": "doso_gateway"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(conn["ok"], true);
    assert_eq!(conn["endpoint_verified"], true);

    // 3. POST /api/v1/instruction drives pure-Rust agent -> navigate_to_poi + inspect_camera
    let (st, sub) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/instruction",
        &[],
        Some(json!({"text": "去充电桩看看有没有障碍"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(sub["accepted"], true);
    assert_eq!(sub["executor"], "rust_agent");
    let run_id = sub["run_id"].as_str().unwrap().to_owned();

    let deadline = std::time::Instant::now() + Duration::from_secs(5);
    let final_run = loop {
        let (st, run) = http_json(
            srv.addr,
            Method::GET,
            &format!("/api/v1/agent/runs/{run_id}"),
            &[],
            None,
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert_eq!(run["found"], true);
        if run["state"] != "running" {
            break run;
        }
        assert!(std::time::Instant::now() < deadline, "rust agent run timed out");
        tokio::time::sleep(Duration::from_millis(20)).await;
    };

    assert_eq!(final_run["state"], "completed");
    assert_eq!(final_run["provider"], "dashscope");
    assert_eq!(final_run["model"], "kimi-k3.1-pro");
    assert_eq!(final_run["steps"].as_array().unwrap().len(), 2);
    assert!(final_run["reply"].as_str().unwrap().contains("门口无障碍物"));
    assert_eq!(vision_calls.load(Ordering::SeqCst), 1);

    // Confirm real navigation goal was dispatched into GatewayState telemetry
    let (st, nav) = http_json(srv.addr, Method::GET, "/api/v1/navigation/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(nav["state"], "EXECUTING");
}

fn synthetic_follow_obs(session_id: &str, seq: u64) -> lingtu_follow_core::SemanticObservation {
    lingtu_follow_core::SemanticObservation {
        product_session_id: session_id.to_owned(),
        sequence: seq,
        source_generation: 1,
        map_id: String::new(),
        content_epoch: 0,
        status: lingtu_follow_core::ObservationStatus::Positive,
        reason: String::new(),
        source_ts: 10.0 + seq as f64 * 0.1,
        robot_pose: Some(lingtu_follow_core::RobotPose {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            yaw: 0.0,
            frame_id: "map".to_owned(),
        }),
        map_from_camera: Some([
            [0.0, 0.0, 1.0, 0.3],
            [-1.0, 0.0, 0.0, 0.0],
            [0.0, -1.0, 0.0, 0.2],
            [0.0, 0.0, 0.0, 1.0],
        ]),
        camera_info: None,
        image: Some(lingtu_follow_core::ImageBgr {
            width: 320,
            height: 240,
            data: vec![120u8; 320 * 240 * 3],
        }),
        depth: None,
        detections: vec![lingtu_follow_core::Detection3D {
            id: "p_1".to_owned(),
            label: "person".to_owned(),
            confidence: 0.92,
            bbox_2d: [60.0, 30.0, 140.0, 200.0],
            position: Some([3.0, 0.2, 0.0]),
            dino_feature: None,
            ts: 10.0 + seq as f64 * 0.1,
        }],
    }
}

// Verify follow start acquires mapless autonomy lease without resetting SLAM/mapd and restores standby on stop.
#[tokio::test]
async fn native_follow_mode_lease() {
    let srv = spawn_server("follow_lease", |_, _| {}).await;
    srv.mock.set_stop_confirmed(true);
    srv.state.follow.set_capabilities(true, false, false, false);
    let (st, init_mode) = http_json(srv.addr, Method::GET, "/api/v1/mode", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(init_mode["mode"], "teleop_avoid");

    let (st, start) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/visual_servo",
        &[],
        Some(json!({"mode": "follow", "target_id": "p_1", "request_id": "req-lease-1"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(start["accepted"], true);
    let task_id = start["follow_task_id"].as_str().unwrap().to_owned();

    let (st, mode) = http_json(srv.addr, Method::GET, "/api/v1/mode", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(mode["mode"], "nav");
    assert_eq!(mode["slam_mode"], "odometry");
    assert!(srv.mock.recorded_map_activations().is_empty());
    assert!(srv.mock.recorded_slam_actions().is_empty());

    let (st, stop) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/follow/stop_active",
        &[],
        Some(json!({"reason": "operator_done"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(stop["accepted"], true);
    assert_eq!(stop["follow_task_id"], task_id);

    let (st, restored) = http_json(srv.addr, Method::GET, "/api/v1/mode", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(restored["mode"], "teleop_avoid");
    assert_eq!(restored["teleop_local_planner"], true);
}

// Verify operator confirmation keeps standby mode until confirm, then acquires nav and dispatches goals.
#[tokio::test]
async fn native_follow_offline_confirm() {
    let srv = spawn_server("follow_confirm", |_, _| {}).await;
    srv.mock.set_stop_confirmed(true);
    srv.state.follow.set_capabilities(true, false, false, false);

    let (st, start) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/visual_servo",
        &[],
        Some(json!({
            "mode": "follow",
            "target": "person",
            "require_confirmation": true,
            "request_id": "req-conf-1"
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(start["accepted"], true);
    assert_eq!(start["confirmation_required"], true);
    let task_id = start["follow_task_id"].as_str().unwrap().to_owned();

    let (_, pre_mode) = http_json(srv.addr, Method::GET, "/api/v1/mode", &[], None).await;
    assert_eq!(pre_mode["mode"], "teleop_avoid");

    let obs = synthetic_follow_obs(&srv.state.product_session_id, 1);
    srv.state.follow.on_observation(obs, None).await;

    let sel_path = format!(
        "/api/v1/follow/{task_id}/selection?product_session_id={}",
        srv.state.product_session_id
    );
    let (st, sel) = http_json(srv.addr, Method::GET, &sel_path, &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(sel["review_state"], "unavailable");
    assert_eq!(sel["candidates"][0]["target_id"], "p_1");

    let conf_path = format!("/api/v1/follow/{task_id}/confirm");
    let (st, conf) = http_json(
        srv.addr,
        Method::POST,
        &conf_path,
        &[],
        Some(json!({
            "follow_task_id": task_id,
            "product_session_id": srv.state.product_session_id,
            "target_id": "p_1",
            "observation_sequence": 1,
            "request_id": "req-conf-2"
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(conf["accepted"], true);

    let (_, post_mode) = http_json(srv.addr, Method::GET, "/api/v1/mode", &[], None).await;
    assert_eq!(post_mode["mode"], "nav");

    let task_path = format!(
        "/api/v1/follow/{task_id}?product_session_id={}",
        srv.state.product_session_id
    );
    let (st, view) = http_json(srv.addr, Method::GET, &task_path, &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(view["confirmed_target_id"], "p_1");

    let (st, stop) = http_json(srv.addr, Method::POST, "/api/v1/follow/stop_active", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(stop["accepted"], true);
    let (_, restored) = http_json(srv.addr, Method::GET, "/api/v1/mode", &[], None).await;
    assert_eq!(restored["mode"], "teleop_avoid");
    assert_eq!(restored["teleop_local_planner"], true);
}

// Verify HTTP E-STOP cancels an active native Follow execution and child nav goals immediately.
#[tokio::test]
async fn native_follow_estop_abort() {
    let srv = spawn_server("follow_estop", |_, _| {}).await;
    srv.mock.set_stop_confirmed(true);
    srv.state.follow.set_capabilities(true, false, false, false);

    let obs = synthetic_follow_obs(&srv.state.product_session_id, 1);
    srv.state.follow.on_observation(obs, None).await;

    let (st, start) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/visual_servo",
        &[],
        Some(json!({"mode": "follow", "target_id": "p_1", "request_id": "req-estop-1"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(start["accepted"], true);
    assert!(srv.state.follow.is_active_follow());

    let (st, estop) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/safety/estop",
        &[],
        Some(json!({"reason": "field_test_abort"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(estop["estop_latched"], true);
    assert!(!srv.state.follow.is_active_follow());
}

// Verify manual mode switch cancels active Follow execution cleanly before reconfiguring runtime daemons.
#[tokio::test]
async fn native_follow_mode_switch_cancel() {
    let srv = spawn_server("follow_modesw", |_, _| {}).await;
    srv.mock.set_stop_confirmed(true);
    srv.state.follow.set_capabilities(true, false, false, false);

    let (st, start) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/visual_servo",
        &[],
        Some(json!({"mode": "follow", "target_id": "p_1", "request_id": "req-sw-1"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(start["accepted"], true);
    assert!(srv.state.follow.is_active_follow());

    let (st, sw) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "map"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(sw["mode"], "map");
    assert!(!srv.state.follow.is_active_follow());
}

// Verify TriLock Red-zone zero-VLM rejection and Hold standoff state through live gateway HTTP routes.
#[tokio::test]
async fn native_follow_trilock_red_and_standoff() {
    let srv = spawn_server("follow_trilock", |_, _| {}).await;
    srv.mock.set_stop_confirmed(true);
    srv.state.follow.set_capabilities(true, false, true, true);

    let mut f_anchor = vec![0.0_f32; 384];
    f_anchor[0] = 1.0;
    let mut f_stranger = vec![0.0_f32; 384];
    f_stranger[0] = 0.20;
    f_stranger[1] = (1.0_f32 - 0.04).sqrt();

    let mut obs1 = synthetic_follow_obs(&srv.state.product_session_id, 1);
    obs1.source_ts = 10.0;
    obs1.detections[0].position = Some([2.8, 0.0, 0.0]);
    obs1.detections[0].dino_feature = Some(f_anchor.clone());
    obs1.detections[0].ts = 10.0;
    srv.state.follow.on_observation(obs1, None).await;

    let (st, start) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/visual_servo",
        &[],
        Some(json!({"mode": "follow", "target_id": "p_1", "request_id": "req-tri-1"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(start["accepted"], true);

    for (seq, ts) in [(2u64, 10.1_f64), (3u64, 10.2_f64)] {
        let mut obs = synthetic_follow_obs(&srv.state.product_session_id, seq);
        obs.source_ts = ts;
        obs.detections[0].id = "p_2".to_owned();
        obs.detections[0].dino_feature = Some(f_stranger.clone());
        obs.detections[0].ts = ts;
        srv.state.follow.on_observation(obs, None).await;
    }

    let (st, red_status) = http_json(srv.addr, Method::GET, "/api/v1/follow/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(red_status["person"]["identity_zone"], "red");
    assert_eq!(red_status["verify_in_flight"], false);

    for (idx, (ts, px)) in [
        (10.4_f64, 2.8_f64),
        (10.6, 2.4),
        (10.8, 1.9),
        (11.0, 1.4),
        (11.2, 0.9),
        (11.4, 0.8),
    ]
    .iter()
    .enumerate()
    {
        let mut obs = synthetic_follow_obs(&srv.state.product_session_id, 4 + idx as u64);
        obs.source_ts = *ts;
        obs.detections[0].id = "p_1".to_owned();
        obs.detections[0].position = Some([*px, 0.0, 0.0]);
        obs.detections[0].dino_feature = Some(f_anchor.clone());
        obs.detections[0].ts = *ts;
        srv.state.follow.on_observation(obs, None).await;
    }

    let (st, hold_status) = http_json(srv.addr, Method::GET, "/api/v1/follow/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(hold_status["standoff_state"], "hold");
    assert!(hold_status["breadcrumb_len"].as_u64().unwrap_or(0) >= 1);
}

// A normal motion stop cancels follow and restores the previous standby mode.
#[tokio::test]
async fn native_follow_stop_cancels_follow() {
    let srv = spawn_server("follow_stop_btn", |_, _| {}).await;
    srv.mock.set_stop_confirmed(true);
    srv.state.follow.set_capabilities(true, false, false, false);

    let obs1 = synthetic_follow_obs(&srv.state.product_session_id, 1);
    srv.state.follow.on_observation(obs1, None).await;

    let (st, start) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/visual_servo",
        &[],
        Some(json!({"mode": "follow", "target_id": "p_1", "request_id": "req-stopbtn-1"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(start["accepted"], true);
    assert_eq!(start["ok"], true);
    assert!(srv.state.follow.is_active_follow());

    let (st, stop) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/motion/stop",
        &[],
        Some(json!({"reason": "operator_stop_btn"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(stop["ok"], true);
    assert!(!srv.state.follow.is_active_follow());
    assert!(!srv.state.is_estop_latched());

    let goals_before = srv.mock.recorded_goals().len();
    let obs2 = synthetic_follow_obs(&srv.state.product_session_id, 2);
    srv.state.follow.on_observation(obs2, None).await;
    assert_eq!(srv.mock.recorded_goals().len(), goals_before);

    let (_, mode) = http_json(srv.addr, Method::GET, "/api/v1/mode", &[], None).await;
    assert_eq!(mode["mode"], "teleop_avoid");
}

// Verify Web UI explicit null fields deserialize cleanly and responses include both `ok` and `accepted`.
#[tokio::test]
async fn native_follow_accepts_web_null_payload_and_returns_ok() {
    let srv = spawn_server("follow_web_null", |_, _| {}).await;
    srv.mock.set_stop_confirmed(true);
    srv.state.follow.set_capabilities(true, false, false, false);

    let (st, start) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/visual_servo",
        &[],
        Some(json!({
            "mode": "follow",
            "target": "person",
            "target_id": null,
            "require_confirmation": true,
            "request_id": null,
            "client_id": null
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(start["ok"], true);
    assert_eq!(start["accepted"], true);
    let task_id = start["follow_task_id"].as_str().unwrap().to_owned();

    let (st, stop) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/visual_servo",
        &[],
        Some(json!({
            "mode": "stop",
            "target": null,
            "target_id": null,
            "follow_task_id": task_id,
            "product_session_id": srv.state.product_session_id
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(stop["ok"], true);
    assert_eq!(stop["accepted"], true);
}

// Verify start_follow fails closed when detector is unready and reports mode-specific blocker in map mode.
#[tokio::test]
async fn native_follow_rejects_without_detector_and_reports_map_blocker() {
    let srv = spawn_server("follow_precheck", |_, _| {}).await;
    srv.mock.set_stop_confirmed(true);

    let (st, unavail) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/visual_servo",
        &[],
        Some(json!({"mode": "follow", "target": "person", "request_id": "req-nodet-1"})),
    )
    .await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    assert_eq!(unavail["ok"], false);
    assert_eq!(unavail["accepted"], false);
    assert_eq!(unavail["error"], "detector_unavailable");

    srv.state.follow.set_capabilities(true, false, false, false);
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "map"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let (st, blocked) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/visual_servo",
        &[],
        Some(json!({"mode": "follow", "target": "person", "request_id": "req-mapblk-1"})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(blocked["ok"], false);
    assert_eq!(blocked["accepted"], false);
    assert_eq!(blocked["error"], "follow_blocked_in_map_mode");
}

#[test]
fn robot_camera_extrinsics_loaded_from_yaml() {
    let robots_dir = std::path::Path::new("config/robots");
    if !robots_dir.is_dir() {
        return;
    }

    let (go2_ext, go2_intr) =
        lingtu_gateway::load_robot_camera_config(robots_dir, "go2").expect("go2 config");
    assert!((go2_ext.x - 0.28).abs() < 1e-6);
    assert!((go2_ext.roll - (-1.7453292519943295)).abs() < 1e-6);
    assert!(go2_intr.is_none());

    let (th_ext, th_intr) = lingtu_gateway::load_robot_camera_config(robots_dir, "doso/thunder_v4")
        .expect("thunder_v4 config");
    assert!((th_ext.x - 0.423358800364963).abs() < 1e-6);
    assert!((th_ext.roll - (-1.91986217719376)).abs() < 1e-6);
    let intr = th_intr.expect("thunder_v4 camera intrinsics");
    assert_eq!((intr.width, intr.height), (640, 480));
    assert!((intr.fx - 615.0).abs() < 1e-6);
}

#[tokio::test]
async fn localization_status_snapshot_and_lidar_points_telemetry() {
    let srv = spawn_server("loc_snap", |_, _| {}).await;

    let snap = json!({
        "schema_version": "lingtu.slam.status_snapshot.v1",
        "runtime_instance_id": "slam-test-1",
        "backend": "ltlio",
        "mode": "odometry",
        "state": "TRACKING",
        "reason": "odometry_only",
        "alive": true,
        "has_odom": true,
        "snapshot_written_at_s": 1797078535.0,
        "stamp_s": 1797078535.0,
        "confidence": 0.98,
        "localization_quality": 0.98,
        "status_target_hz": 10.0,
        "imu_input_hz": 200.0,
        "lidar_input_hz": 10.0,
        "slam_tick_hz": 50.0,
        "processed_scan_hz": 9.9,
        "registered_points": 4560,
        "map_points": 4560,
        "observation_sequence": 42,
        "source_epoch": 1,
        "imu_buffer": 4000,
        "lidar_buffer": 0,
        "imu_batch": 20,
        "dropped_lidar_frames": 0,
        "dropped_imu_frames": 0,
        "map_loaded": false,
        "map_odom_tf": {
            "valid": true,
            "frame_id": "map",
            "child_frame_id": "odom",
            "tx": 0.0, "ty": 0.0, "tz": 0.0,
            "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0,
            "ts": 1797078535.0
        }
    });
    srv.state.apply_slam_status_json(&snap);

    let (st, loc) =
        http_json(srv.addr, Method::GET, "/api/v1/localization/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(loc["state"], "ready");
    assert_eq!(loc["ready"], true);
    assert_eq!(loc["reported_state"], "TRACKING");
    assert_eq!(loc["lidar_input_hz"], 10.0);
    assert_eq!(loc["processed_scan_hz"], 9.9);
    assert_eq!(loc["imu_input_hz"], 200.0);
    assert_eq!(loc["registered_points"], 4560);
    assert_eq!(loc["map_points"], 4560);
    assert_eq!(loc["observation_sequence"], 42);
    assert_eq!(loc["has_odometry"], true);
    assert_eq!(loc["pose_fresh"], true);
    assert_eq!(loc["algorithm_healthy"], true);
    assert_eq!(loc["has_map_odom_tf"], true);
    assert_eq!(loc["backend"], "native_dds");
    assert_eq!(loc["algorithm_profile"], "ltlio");

    let (st, state_v) = http_json(srv.addr, Method::GET, "/api/v1/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(state_v["localization"]["lidar_input_hz"], 10.0);
    assert_eq!(state_v["localization"]["registered_points"], 4560);
    assert_eq!(state_v["localization"]["has_map_odom_tf"], true);

    let (st, lidar) =
        http_json(srv.addr, Method::GET, "/api/v1/robot/sensors/lidar", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(lidar["values"]["scan_point_count"], 4560);
    assert_eq!(lidar["values"]["map_point_count"], 4560);
    assert_eq!(lidar["values"]["scan_sequence"], 42);
}

#[test]
fn map_observation_scan_transform_to_map_frame() {
    let field = |name: &str, offset: u32| msg::PointField {
        name: name.to_owned(),
        offset,
        datatype: 7,
        count: 1,
    };
    let make_scan = |frame_id: &str, pt: [f32; 3]| -> msg::PointCloud2 {
        let mut data = Vec::with_capacity(12);
        for coord in pt {
            data.extend_from_slice(&coord.to_le_bytes());
        }
        msg::PointCloud2 {
            header: msg::Header {
                frame_id: frame_id.to_owned(),
                ..Default::default()
            },
            height: 1,
            width: 1,
            fields: vec![field("x", 0), field("y", 4), field("z", 8)],
            is_bigendian: false,
            point_step: 12,
            row_step: 12,
            data,
            is_dense: true,
        }
    };

    let half_sqrt2 = std::f64::consts::FRAC_1_SQRT_2;
    let body_obs = msg::MapObservation {
        header: msg::Header {
            frame_id: "map".to_owned(),
            ..Default::default()
        },
        sensor_frame: "body".to_owned(),
        map_sensor: msg::Transform {
            translation: msg::Vector3 { x: 10.0, y: 2.0, z: 0.5 },
            rotation: msg::Quaternion {
                x: 0.0,
                y: 0.0,
                z: half_sqrt2,
                w: half_sqrt2,
            },
        },
        scan: make_scan("body", [1.0, 0.0, 0.0]),
        ..Default::default()
    };

    let mut flat = Vec::new();
    let mut pts = Vec::new();
    let fid = extract_map_observation_scan_xyz_into(&body_obs, &mut flat, &mut pts);
    assert_eq!(fid, Some("map"));
    assert_eq!(pts.len(), 1);
    assert!((pts[0][0] - 10.0).abs() < 1e-4, "got x={}", pts[0][0]);
    assert!((pts[0][1] - 3.0).abs() < 1e-4, "got y={}", pts[0][1]);
    assert!((pts[0][2] - 0.5).abs() < 1e-4, "got z={}", pts[0][2]);

    let map_obs = msg::MapObservation {
        header: msg::Header {
            frame_id: "map".to_owned(),
            ..Default::default()
        },
        map_sensor: body_obs.map_sensor,
        scan: make_scan("map", [1.0, 2.0, 3.0]),
        ..Default::default()
    };
    let fid = extract_map_observation_scan_xyz_into(&map_obs, &mut flat, &mut pts);
    assert_eq!(fid, Some("map"));
    assert_eq!(pts, vec![[1.0, 2.0, 3.0]]);
}

// Bug #1: ESTOP and /api/v1/stop dispatch navd first without blocking on slow explore STOP.
#[tokio::test]
async fn estop_stop_skip_explore_block() {
    struct SlowExploreBackend {
        inner: Arc<OfflineMockBackend>,
    }
    impl RuntimeBackend for SlowExploreBackend {
        fn is_live_zenoh(&self) -> bool { false }
        fn send_nav_goal(&self, req: &GoalDispatch) -> Result<CommandOutcome, String> { self.inner.send_nav_goal(req) }
        fn send_nav_simple(&self, kind: i32, task_id: &str, reason: &str) -> Result<CommandOutcome, String> { self.inner.send_nav_simple(kind, task_id, reason) }
        fn wait_for_stop(&self, request_id: &str) -> Result<(), String> { self.inner.wait_for_stop(request_id) }
        fn configure_nav_mode(&self, cm: i32, av: bool, mid: &str, mp: &str, r: &str) -> Result<CommandOutcome, String> { self.inner.configure_nav_mode(cm, av, mid, mp, r) }
        fn set_speed_limit(&self, s: f64, r: &str) -> Result<CommandOutcome, String> { self.inner.set_speed_limit(s, r) }
        fn switch_profile(&self, p: &str, r: &str) -> Result<CommandOutcome, String> { self.inner.switch_profile(p, r) }
        fn send_operator_control(&self, s: &str, e: u64, q: u64, a: i32, t: u32, r: &str) -> Result<CommandOutcome, String> { self.inner.send_operator_control(s, e, q, a, t, r) }
        fn send_operator_sample(&self, s: &str, e: u64, q: u64, vx: f64, vy: f64, wz: f64, d: bool, m: bool, f: u32) -> Result<(), String> { self.inner.send_operator_sample(s, e, q, vx, vy, wz, d, m, f) }
        fn send_explore_command(&self, k: i32, run: &str, sess: &str, rt: &str, mid: &str, r: &str) -> Result<CommandOutcome, String> {
            std::thread::sleep(Duration::from_millis(1200));
            self.inner.send_explore_command(k, run, sess, rt, mid, r)
        }
        fn send_slam_relocalization(&self, a: &str, mp: &str, ip: Option<[f64; 4]>, ts: f64) -> Result<SlamRelocOutcome, String> { self.inner.send_slam_relocalization(a, mp, ip, ts) }
        fn mapd_query(&self, req: Value) -> Result<Option<Value>, String> { self.inner.mapd_query(req) }
        fn map_activation(&self, op: MapActivationOp, map_id: &str, reason: &str) -> Result<CommandOutcome, String> { self.inner.map_activation(op, map_id, reason) }
        fn clear_cloud(&self) -> Result<(), String> { self.inner.clear_cloud() }
        fn read_camera_jpeg(&self) -> Option<(Vec<u8>, u32, u32)> { self.inner.read_camera_jpeg() }
    }

    let inner = OfflineMockBackend::new();
    inner.set_stop_confirmed(true);
    let (addr, state, _ws, tx) =
        spawn_custom_server("slow_exp_stop", Arc::new(SlowExploreBackend { inner: inner.clone() })).await;
    state.telemetry.write().exploration.active = true;

    let t0 = std::time::Instant::now();
    let (st, res) = http_json(addr, Method::POST, "/api/v1/safety/estop", &[], Some(json!({"reason": "fast_brake"}))).await;
    let estop_ms = t0.elapsed().as_millis();
    assert_eq!(st, StatusCode::OK);
    assert_eq!(res["estop_latched"], true);
    assert!(estop_ms < 600, "ESTOP blocked on explore STOP ({estop_ms} ms)");

    let (st, _) = http_json(addr, Method::POST, "/api/v1/safety/estop/release", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    state.telemetry.write().exploration.active = true;

    let t1 = std::time::Instant::now();
    let (st, res) = http_json(addr, Method::POST, "/api/v1/stop", &[], Some(json!({"reason": "fast_stop"}))).await;
    let stop_ms = t1.elapsed().as_millis();
    assert_eq!(st, StatusCode::OK);
    assert_eq!(res["ok"], true);
    assert!(stop_ms < 600, "STOP blocked on explore STOP ({stop_ms} ms)");

    let _ = tx.send(());
}

// Bug #2: POST /api/v1/maps/load with relocalize=true must stop and reconfigure navd to the new map.pcd.
#[tokio::test]
async fn load_map_reloc_reconfigures_navd() {
    use lingtu_zenoh_bus::generated::enums;

    let srv = spawn_server("load_map_navd", |_, ws| {
        for name in ["map_a", "map_b"] {
            let dir = ws.maps_dir.join(name);
            fs::create_dir_all(&dir).unwrap();
            fs::write(dir.join("map.pcd"), b"PCD").unwrap();
        }
    })
    .await;

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "nav", "map_name": "map_a"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let cmds_before = srv.mock.recorded_nav_commands().len();

    let (st, body) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/load",
        &[],
        Some(json!({"name": "map_b", "relocalize": true})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(body["active_map"], "map_b");
    assert_eq!(
        srv.state.mode_controller.current_status().map_name.as_deref(),
        Some("map_b")
    );

    let new_cmds = srv.mock.recorded_nav_commands();
    let tail = &new_cmds[cmds_before..];
    let stop_pos = tail
        .iter()
        .position(|(k, _)| *k == enums::NavigationCommandKind::STOP)
        .expect("expected STOP before map reload");
    let cfg_pos = tail
        .iter()
        .position(|(k, d)| {
            *k == enums::NavigationCommandKind::CONFIGURE_MODE
                && d.contains("map=map_b")
                && d.contains("map_b")
                && d.contains("map.pcd")
        })
        .expect("expected navd CONFIGURE_MODE with map_b/map.pcd");
    assert!(stop_pos < cfg_pos, "STOP must precede CONFIGURE_MODE");
}

// Bugs #4 & #11: stale task_id pause/resume/cancel must return 409 and leave active task intact.
#[tokio::test]
async fn stale_task_ctrl_returns_409() {
    let srv = spawn_server("stale_task_ctrl", |_, _| {}).await;

    let (st, goal) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/goal",
        &[],
        Some(json!({"x": 3.0, "y": 1.0, "task_id": "task-b"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(goal["task_id"], "task-b");
    srv.report_execution(&goal);

    for action in ["pause", "resume", "cancel"] {
        let path = format!("/api/v1/navigation/tasks/task-a/{action}");
        let (st, err) = http_json(srv.addr, Method::POST, &path, &[], Some(json!({}))).await;
        assert_eq!(st, StatusCode::CONFLICT, "stale {action} must return 409, got {err}");
    }

    let (st, status) = http_json(srv.addr, Method::GET, "/api/v1/navigation/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(status["state"], "EXECUTING");

    let (st, cancel_ok) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/tasks/task-b/cancel",
        &[],
        Some(json!({})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(cancel_ok["state"], "CANCELLED");
}

// Bug #9: rejected navd CLAIM returns 409/control_rejected with authority_holder and sends zero samples.
#[tokio::test]
async fn teleop_claim_reject_returns_409() {
    let srv = spawn_server("claim_reject", |_, _| {}).await;
    srv.mock
        .set_operator_claim_rejection(Some("authority_held_by:yunzhuo:rc".to_owned()));

    let (st, err) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/commands/motion",
        &[],
        Some(json!({"vx": 0.4, "vy": 0.0, "wz": 0.0, "deadman": true})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(err["authority_holder"], "yunzhuo:rc");
    assert!(srv.mock.recorded_velocities().is_empty());
    assert_eq!(srv.state.telemetry.read().teleop.last_vx, 0.0);

    // Seed RC telemetry to verify rejected WS disconnect does not clobber active holder state.
    {
        let mut tel = srv.state.telemetry.write();
        tel.teleop.active_source_id = Some("yunzhuo:rc".to_owned());
        tel.teleop.last_vx = 0.25;
    }

    let (mut ws_r, mut ws_w) = ws_connect(srv.addr, "/api/v1/teleop/ws", "").await;
    let ready = ws_r.read_message().await.unwrap().unwrap();
    assert!(matches!(ready, WsMessage::Text(_)));
    let frame = encode_frame(
        OP_TEXT,
        br#"{"vx":0.4,"vy":0.0,"wz":0.0,"deadman":true}"#,
        true,
        Some([9, 8, 7, 6]),
    );
    ws_w.write_all(&frame).await.unwrap();
    let reply = ws_r.read_message().await.unwrap().unwrap();
    let WsMessage::Text(txt) = reply else {
        panic!("expected text frame");
    };
    let parsed: Value = serde_json::from_str(&txt).unwrap();
    assert_eq!(parsed["type"], "control_rejected");
    assert_eq!(parsed["authority_holder"], "yunzhuo:rc");
    assert!(srv.mock.recorded_velocities().is_empty());

    drop(ws_w);
    drop(ws_r);
    tokio::time::sleep(Duration::from_millis(80)).await;
    let tel = srv.state.telemetry.read();
    assert_eq!(tel.teleop.active_source_id.as_deref(), Some("yunzhuo:rc"));
    assert!((tel.teleop.last_vx - 0.25).abs() < 1e-6);
}

#[tokio::test]
async fn explore_run_id_and_stop_ack() {
    use lingtu_zenoh_bus::generated::enums;

    let srv = spawn_server("explore_run", |_, _| {}).await;

    let (st, started) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/exploration/start",
        &[],
        Some(json!({})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "start failed: {started}");
    assert!(srv.state.telemetry.read().exploration.active);

    let (st, directed) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/explore/directed",
        &[],
        Some(json!({"x": 4.0, "y": 1.0, "ttl_s": 15.0})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "directed failed: {directed}");

    srv.mock
        .set_fail_explore_action(Some(enums::ExplorationCommandKind::STOP));
    let (st, rej) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/exploration/stop",
        &[],
        Some(json!({})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT, "rejected stop must return 409: {rej}");
    assert!(
        srv.state.telemetry.read().exploration.active,
        "rejected stop must keep exploration active"
    );

    srv.mock.set_fail_explore_action(None);
    let (st, stopped) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/exploration/stop",
        &[],
        Some(json!({})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "stop failed: {stopped}");
    assert!(!srv.state.telemetry.read().exploration.active);

    let cmds = srv.mock.recorded_explore_commands();
    assert_eq!(cmds.len(), 4);
    let run_id = &cmds[0].1;
    let prod_id = &cmds[0].2;
    assert!(run_id.starts_with("exp-run-"), "unexpected run_id: {run_id}");
    assert!(!prod_id.is_empty());
    for (_, cmd_run, cmd_prod, _, _) in &cmds {
        assert_eq!(cmd_run, run_id);
        assert_eq!(cmd_prod, prod_id);
    }
    assert_eq!(cmds[0].0, enums::ExplorationCommandKind::START);
    assert_eq!(cmds[1].0, enums::ExplorationCommandKind::SET_DIRECTED_TARGET);
    assert_eq!(cmds[3].0, enums::ExplorationCommandKind::STOP);
}

#[tokio::test]
async fn inspection_map_and_stale_task() {
    let srv = spawn_server("insp_guards", |_, ws| {
        for map_name in ["campus_a", "campus_b"] {
            let dir = ws.maps_dir.join(map_name);
            fs::create_dir_all(&dir).unwrap();
            fs::write(dir.join("map.pcd"), b"PCD").unwrap();
        }
        fs::write(ws.maps_dir.join("active_map.txt"), "campus_a\n").unwrap();
    })
    .await;
    srv.state.telemetry.write().map_runtime.active_map_id = Some("campus_a".to_owned());

    for (rid, mid) in [("route_a", "campus_a"), ("route_b", "campus_b")] {
        let (st, body) = http_json(
            srv.addr,
            Method::POST,
            "/api/v1/inspection/routes",
            &[],
            Some(json!({
                "id": rid,
                "name": rid,
                "map_id": mid,
                "points": [{"id": "p1", "x": 1.0, "y": 0.0, "z": 0.0, "dwell_s": 1.0, "action": "none"}],
            })),
        )
        .await;
        assert_eq!(st, StatusCode::OK, "create route {rid} failed: {body}");
    }

    let (st, mismatch) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/tasks",
        &[],
        Some(json!({"route_id": "route_b", "map_id": "campus_b"})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT, "cross-map start must fail: {mismatch}");
    assert_eq!(mismatch["code"], "inspection_map_mismatch");

    let (st, ok_a) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/tasks",
        &[],
        Some(json!({"route_id": "route_a", "map_id": "campus_a", "task_id": "task-a"})),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED, "start task-a failed: {ok_a}");

    let (st, ok_b) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/tasks",
        &[],
        Some(json!({"route_id": "route_a", "map_id": "campus_a", "task_id": "task-b"})),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED, "start task-b failed: {ok_b}");

    for action in ["pause", "resume", "cancel"] {
        let path = format!("/api/v1/inspection/tasks/task-a/{action}");
        let (st, err) = http_json(srv.addr, Method::POST, &path, &[], Some(json!({}))).await;
        assert_eq!(st, StatusCode::CONFLICT, "stale task {action} must 409: {err}");
        assert_eq!(err["code"], "inspection_task_rejected");
    }

    for tid in ["task-a", "task-b"] {
        let path = format!("/api/v1/inspection/tasks/{tid}");
        let (st, detail) = http_json(srv.addr, Method::GET, &path, &[], None).await;
        assert_eq!(st, StatusCode::OK);
        assert_eq!(detail["state"], "validating");
    }

    let (st, cancel_b) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/tasks/task-b/cancel",
        &[],
        Some(json!({})),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED, "cancel task-b failed: {cancel_b}");
}

#[tokio::test]
async fn live_rename_sends_new_map_id() {
    let backend = ConfigurableTestBackend::new(true);
    *backend.mapd_result.lock().unwrap() = Ok(Some(json!({"success": true})));
    let (addr, _state, ws, tx) = spawn_custom_server("live_rename", backend.clone()).await;

    let old_dir = ws.maps_dir.join("old_map");
    fs::create_dir_all(&old_dir).unwrap();
    fs::write(old_dir.join("map.pcd"), b"PCD").unwrap();

    let (st, renamed) = http_json(
        addr,
        Method::POST,
        "/api/v1/maps/old_map/rename",
        &[],
        Some(json!({"new_name": "new_map"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "live rename failed: {renamed}");

    let queries = backend.mapd_queries.lock().unwrap();
    let rename_cmd = queries
        .iter()
        .find(|q| q["action"] == "rename_map" && q["map_id"] == "old_map")
        .expect("expected rename_map mapd_query");
    assert_eq!(rename_cmd["new_map_id"], "new_map");
    assert!(rename_cmd.get("new_name").is_none());
    let _ = tx.send(());
}

#[tokio::test]
async fn recording_history_routes_work() {
    use lingtu_recording_core_rs::mcap_session::{ChannelDefinition, McapSessionWriter};
    use lingtu_recording_core_rs::recording_core::RecordedMessage;
    use lingtu_zenoh_bus::generated::topics;
    use lingtu_zenoh_bus::CdrEncode;

    let odom_payload = |x: f64| {
        let mut msg_val = msg::Odometry::default();
        msg_val.header.frame_id = "odom".to_owned();
        msg_val.pose.pose.position.x = x;
        msg_val.pose.pose.orientation.w = 1.0;
        msg_val.encode_cdr()
    };
    let p1 = odom_payload(1.0);
    let p2 = odom_payload(2.5);

    let srv = spawn_server("rec_hist", move |_, ws| {
        let rec_done = ws.root.join("recordings").join("rec_hist");
        fs::create_dir_all(&rec_done).unwrap();
        let mut writer = McapSessionWriter::open(
            rec_done.join("dds/sensors.mcap"),
            "module lingtu {};".to_owned(),
            vec![ChannelDefinition {
                canonical_topic: topics::STATE_ESTIMATION_AT_SCAN.topic.to_owned(),
                wire_topic: topics::STATE_ESTIMATION_AT_SCAN.wire_key.to_owned(),
                idl_type: topics::STATE_ESTIMATION_AT_SCAN.idl_type.to_owned(),
                qos_profile: "HighFreqState".to_owned(),
            }],
            64 * 1024,
        )
        .unwrap();
        writer
            .write(&RecordedMessage {
                wire_topic: topics::STATE_ESTIMATION_AT_SCAN.wire_key.to_owned(),
                log_time_ns: 1_000_000_000,
                publish_time_ns: 1_000_000_000,
                sequence: 1,
                payload: p1,
            })
            .unwrap();
        writer
            .write(&RecordedMessage {
                wire_topic: topics::STATE_ESTIMATION_AT_SCAN.wire_key.to_owned(),
                log_time_ns: 2_000_000_000,
                publish_time_ns: 2_000_000_000,
                sequence: 2,
                payload: p2,
            })
            .unwrap();
        writer.commit().unwrap();
        fs::write(
            rec_done.join("session.json"),
            serde_json::to_vec(&json!({
                "version": 1,
                "session_id": "rec_hist",
                "state": "completed",
                "children": [{"name": "dds", "artifacts": ["dds/sensors.mcap"]}]
            }))
            .unwrap(),
        )
        .unwrap();

        let rec_active = ws.root.join("recordings").join("rec_active");
        fs::create_dir_all(rec_active.join("dds")).unwrap();
        fs::write(rec_active.join("dds/sensors.mcap"), b"MCAP").unwrap();
        fs::write(
            rec_active.join("session.json"),
            serde_json::to_vec(&json!({
                "version": 1,
                "session_id": "rec_active",
                "state": "recording",
                "children": [{"name": "dds", "artifacts": ["dds/sensors.mcap"]}]
            }))
            .unwrap(),
        )
        .unwrap();
    })
    .await;

    let (st, series_resp) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/recordings/rec_hist/series?topic=/slam/state_at_scan&field=pose.position.x",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK, "series failed: {series_resp}");
    assert_eq!(series_resp["series"]["mode"], "series");
    assert_eq!(series_resp["series"]["returned_count"], 2);
    let samples = series_resp["series"]["samples"].as_array().unwrap();
    assert!((samples[0]["value"].as_f64().unwrap() - 1.0).abs() < 1e-9);
    assert!((samples[1]["value"].as_f64().unwrap() - 2.5).abs() < 1e-9);

    let (st, info_resp) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/recordings/rec_hist/scene-info",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK, "scene-info failed: {info_resp}");
    assert_eq!(info_resp["state"], "completed");
    assert_eq!(info_resp["camera"]["available"], false);
    assert_eq!(info_resp["scene"]["mode"], "scene-info");

    let (st, scene_resp) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/recordings/rec_hist/scene?start=0&end=2&pose_topic=/slam/state_at_scan",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK, "scene failed: {scene_resp}");
    assert_eq!(
        scene_resp["scene"]["trajectory"]["samples"]
            .as_array()
            .unwrap()
            .len(),
        2
    );

    let (st, hdrs, body) = http_req(
        srv.addr,
        Method::GET,
        "/api/v1/recordings/rec_hist/camera-frame?t=0.5",
        &[],
        Bytes::new(),
    )
    .await;
    assert_eq!(st, StatusCode::NOT_FOUND);
    let ctype = hdrs[header::CONTENT_TYPE].to_str().unwrap();
    assert!(ctype.contains("application/json"), "must not fall through to HTML: {ctype}");
    let cam_err: Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(cam_err["code"], "recording_camera_not_found");

    for sub in [
        "series?topic=/slam/state_at_scan",
        "scene-info",
        "scene?start=0&end=2",
        "camera-frame?t=0.5",
    ] {
        let path = format!("/api/v1/recordings/rec_active/{sub}");
        let (st, err) = http_json(srv.addr, Method::GET, &path, &[], None).await;
        assert_eq!(st, StatusCode::CONFLICT, "active {sub} must reject with 409: {err}");
        assert_eq!(err["code"], "recording_not_terminal");
    }
}

// Verifies P0-2: E-STOP hits navd immediately without waiting for explore STOP, and sends
// explore STOP asynchronously with the active exploration_run_id and product_session_id.
#[tokio::test]
async fn estop_navd_first_explore_async() {
    use lingtu_zenoh_bus::generated::enums;

    let srv = spawn_server("estop_order", |_, _| {}).await;
    {
        let mut tel = srv.state.telemetry.write();
        tel.exploration.active = true;
        tel.exploration.run_id = "run-stair-42".to_owned();
        tel.exploration.product_session_id = "sess-stair-9".to_owned();
        tel.exploration.state = "running".to_owned();
    }
    // Simulate a slow/unresponsive explore daemon (400 ms) that must not delay navd E-STOP.
    srv.mock.set_explore_stop_delay(Some(Duration::from_millis(400)));

    let started = std::time::Instant::now();
    let (st, res) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/safety/estop",
        &[],
        Some(json!({"reason": "stair_emergency"})),
    )
    .await;
    let estop_elapsed = started.elapsed();

    assert_eq!(st, StatusCode::OK);
    assert_eq!(res["estop_latched"], true);
    assert!(
        estop_elapsed < Duration::from_millis(300),
        "E-STOP waited for slow explore STOP ({estop_elapsed:?})"
    );

    let estop_tag = format!("nav:{}", enums::NavigationCommandKind::ESTOP);
    assert_eq!(
        srv.mock.recorded_command_timeline().first().map(String::as_str),
        Some(estop_tag.as_str()),
        "navd E-STOP must be dispatched before explore STOP"
    );

    assert!(
        wait_until(1500, || !srv.mock.recorded_explore_stops().is_empty()).await,
        "async explore STOP was not dispatched"
    );
    let stops = srv.mock.recorded_explore_stops();
    assert_eq!(
        stops[0],
        (
            "run-stair-42".to_owned(),
            "sess-stair-9".to_owned(),
            "stair_emergency".to_owned(),
        )
    );
    let timeline = srv.mock.recorded_command_timeline();
    let nav_idx = timeline.iter().position(|e| e == &estop_tag).unwrap();
    let exp_idx = timeline
        .iter()
        .position(|e| e == "explore_stop:run-stair-42")
        .unwrap();
    assert!(nav_idx < exp_idx, "expected navd E-STOP before explore STOP: {timeline:?}");
}

// Verifies 2D REST goal/preview requests that omit `z` inherit live robot odom.z instead of
// sending `z = 0.0` (which would sit below the floor on Go2/Thunder mapless navigation).
#[tokio::test]
async fn goal_omitted_z_uses_live_odom() {
    let srv = spawn_server("goal_2d_z", |_, _| {}).await;
    {
        let mut tel = srv.state.telemetry.write();
        tel.odom.z = 0.35;
        tel.odom.updated_at = Some(std::time::Instant::now());
    }

    let (st, res_2d) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/goal",
        &[],
        Some(json!({"x": 2.0, "y": 0.0})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(res_2d["goal"]["z"], 0.35);

    let (st, res_3d) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/goal",
        &[],
        Some(json!({"x": 2.0, "y": 0.0, "z": 1.15})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(res_3d["goal"]["z"], 1.15);

    let goals = srv.mock.recorded_goals();
    assert!((goals[0].z - 0.35).abs() < 1e-6);
    assert!((goals[1].z - 1.15).abs() < 1e-6);
}

// Verifies P0-2: exploration START sends pre-generated run_id + product_session_id,
// STOP/directed-clear reject with 409 without clearing active state when backend rejects.
#[tokio::test]
async fn explore_lifecycle_ids_and_acks() {
    let srv = spawn_server("explore_p02", |_, _| {}).await;

    let (st, started) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/exploration/start",
        &[],
        Some(json!({"route": "live"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let run_id = started["run_id"].as_str().unwrap().to_owned();
    let sess_id = started["product_session_id"].as_str().unwrap().to_owned();
    assert!(run_id.starts_with("exp-"));
    assert!(!sess_id.is_empty());
    let starts = srv.mock.recorded_explore_starts();
    assert_eq!(starts.len(), 1);
    assert_eq!(starts[0].0, run_id);
    assert_eq!(starts[0].1, sess_id);

    // Directed clear rejection must return 409 instead of faking cleared=true.
    srv.mock.set_fail_directed_clear(true);
    let (st, clr_rej) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/explore/directed/clear",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(clr_rej["error"], "directed_clear_rejected");

    // STOP rejection must return 409 and preserve active=true.
    srv.mock.set_fail_explore_stop(true);
    let (st, stop_rej) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/exploration/stop",
        &[],
        Some(json!({"reason": "operator_cancel"})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(stop_rej["error"], "exploration_stop_rejected");
    assert!(srv.state.telemetry.read().exploration.active);

    // Accepted STOP clears active state and sends matching IDs.
    srv.mock.set_fail_explore_stop(false);
    let (st, stop_ok) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/exploration/stop",
        &[],
        Some(json!({"reason": "operator_cancel"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(stop_ok["active"], false);
    assert!(!srv.state.telemetry.read().exploration.active);
    let stops = srv.mock.recorded_explore_stops();
    assert_eq!(stops.len(), 2);
    assert_eq!(stops[1].0, run_id);
    assert_eq!(stops[1].1, sess_id);
}

// Verifies P1-15(2): SaveMap status query error fails closed with HTTP 503.
#[tokio::test]
async fn save_map_query_error_returns_503() {
    let srv = spawn_server("savemap_503", |_, ws| {
        let dir = ws.maps_dir.join("office");
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("map.pcd"), "VERSION 0.7\n").unwrap();
    })
    .await;
    srv.mock.set_fail_save_map_query(true);

    let (st, sw) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "map"})),
    )
    .await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    assert_eq!(sw["error"], "map_save_status_unavailable");

    let (st, del) =
        http_json(srv.addr, Method::DELETE, "/api/v1/maps/office", &[], None).await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    assert_eq!(del["error"], "map_save_status_unavailable");
}

// Verifies P1-15(4): X-Operator-Id satisfies active control lease across lease-checked routes.
#[tokio::test]
async fn operator_id_satisfies_lease() {
    let srv = spawn_server("op_lease", |_, _| {}).await;
    let (st, lease) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/lease",
        &[],
        Some(json!({"action": "acquire", "client_id": "web-op", "ttl": 30.0})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(lease["holder"], "web-op");

    // Missing header is rejected with 403.
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "map"})),
    )
    .await;
    assert_eq!(st, StatusCode::FORBIDDEN);

    // X-Operator-Id satisfies lease on mode/switch, goal, commands/motion, and inspection/tasks.
    let op_hdr = [("x-operator-id", "web-op")];
    let (st, sw) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &op_hdr,
        Some(json!({"mode": "map"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(sw["mode"], "map");

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/goal",
        &op_hdr,
        Some(json!({"x": 1.0, "y": 2.0})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/commands/motion",
        &op_hdr,
        Some(json!({"vx": 0.2, "vy": 0.0, "wz": 0.0})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    // Inspection task route should pass lease check (400/404 for unknown route, NOT 403).
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/tasks",
        &op_hdr,
        Some(json!({"route_id": "missing_route"})),
    )
    .await;
    assert_ne!(st, StatusCode::FORBIDDEN);
}

// Verifies P1-15(1): inspection route points omitting z inherit live robot odom.z.
#[tokio::test]
async fn inspection_omitted_z_uses_odom() {
    let srv = spawn_server("insp_z", |_, _| {}).await;
    {
        let mut tel = srv.state.telemetry.write();
        tel.odom.z = 2.4;
        tel.odom.updated_at = Some(std::time::Instant::now());
    }
    let (st, res) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/routes",
        &[],
        Some(json!({
            "id": "r_upper",
            "map_id": "office",
            "points": [
                {"id": "p1", "x": 1.0, "y": 2.0},
                {"id": "p2", "x": 3.0, "y": 4.0, "z": 0.0}
            ]
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let pts = res["route"]["points"].as_array().unwrap();
    assert!((pts[0]["z"].as_f64().unwrap() - 2.4).abs() < 1e-6);
    assert!((pts[1]["z"].as_f64().unwrap() - 0.0).abs() < 1e-6);
}

// Verifies P2-3: person following is blocked in raw teleop mode (matching Python Gateway).
#[tokio::test]
async fn follow_blocked_in_raw_teleop() {
    let srv = spawn_server("follow_raw_teleop", |_, _| {}).await;
    srv.state.follow.set_capabilities(true, false, false, false);
    let (st, sw) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "teleop", "teleop_avoid": false})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(sw["mode"], "teleop");

    let (st, blocked) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/visual_servo",
        &[],
        Some(json!({"mode": "follow", "target": "person", "request_id": "req-teleop-blk"})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(blocked["error"], "follow_blocked_in_teleop_mode");
}

// Verifies NavigationState.physical_settled propagates to HTTP nav status and SSE state snapshots.
#[tokio::test]
async fn nav_physical_settled_http_sse() {
    let srv = spawn_server("nav_settled", |_, _| {}).await;

    let (st, initial) =
        http_json(srv.addr, Method::GET, "/api/v1/navigation/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(initial["physical_settled"], false);
    assert_eq!(initial["motion"]["physical_settled"], false);

    let mut nav = msg::NavigationState::default();
    nav.lifecycle_state = lingtu_zenoh_bus::generated::enums::NavigationLifecycle::SUCCESS;
    nav.physical_settled = true;
    apply_nav_state_to_telemetry(&mut srv.state.telemetry.write(), nav);

    let (st, settled) =
        http_json(srv.addr, Method::GET, "/api/v1/navigation/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(settled["physical_settled"], true);
    assert_eq!(settled["motion"]["physical_settled"], true);

    let (st, dds_snap) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/navigation/dds_snapshot",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(dds_snap["navigation_state"]["physical_settled"], true);

    // Connect to SSE and verify the initial snapshot envelope carries physical_settled=true.
    let mut stream = TcpStream::connect(srv.addr).await.unwrap();
    let req = format!(
        "GET /api/v1/events HTTP/1.1\r\nHost: {}\r\nAccept: text/event-stream\r\n\r\n",
        srv.addr
    );
    stream.write_all(req.as_bytes()).await.unwrap();
    let mut reader = BufReader::new(stream);
    let mut snapshot_payload: Option<Value> = None;
    let _ = tokio::time::timeout(Duration::from_secs(3), async {
        let mut line = String::new();
        loop {
            line.clear();
            if reader.read_line(&mut line).await.unwrap() == 0 {
                break;
            }
            if let Some(rest) = line.strip_prefix("data:") {
                if let Ok(parsed) = serde_json::from_str::<Value>(rest.trim()) {
                    if parsed["type"] == "snapshot" {
                        snapshot_payload = Some(parsed);
                        break;
                    }
                }
            }
        }
    })
    .await;
    let sse = snapshot_payload.expect("expected initial SSE snapshot event");
    assert_eq!(sse["data"]["navigation"]["physical_settled"], true);
    assert_eq!(sse["data"]["navigation"]["motion"]["physical_settled"], true);
}

// Verifies pure-Rust /api/v1/agent/options reports native Rust conversation + instruction
// availability when cloud_ai is configured (and available=false when unconfigured).
#[tokio::test]
async fn agent_options_ui_schema() {
    let srv_off = spawn_server("agent_opts_off", |cfg, _| {
        cfg.agent_upstream = None;
        cfg.cloud_gateway_url = None;
        cfg.cloud_gateway_token = None;
    })
    .await;
    let (st, off) = http_json(srv_off.addr, Method::GET, "/api/v1/agent/options", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(off["available"], false);
    assert_eq!(off["instruction_available"], false);
    assert_eq!(off["reason"], "cloud_ai_not_configured");
    assert_eq!(off["models"], json!([]));

    let srv_on = spawn_server("agent_opts_on", |cfg, _| {
        cfg.agent_upstream = None;
        cfg.cloud_gateway_url = Some("http://127.0.0.1:18080/voice".to_owned());
        cfg.cloud_gateway_token = Some("test-token".to_owned());
    })
    .await;
    let (st, opts) = http_json(srv_on.addr, Method::GET, "/api/v1/agent/options", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(opts["available"], true);
    assert_eq!(opts["instruction_available"], true);
    assert_eq!(opts["reason"], "native_rust_agent");
    assert_eq!(opts["provider"], "doso_gateway");
    assert!(opts["gateway_url"].is_string());
    assert!(opts["device_id"].is_string());
    assert_eq!(opts["default_permission_mode"], "default");
    let perm_modes: Vec<&str> = opts["permission_modes"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_str().unwrap())
        .collect();
    assert_eq!(perm_modes, vec!["read_only", "default", "full_access"]);

    let default_model = opts["default_model"].as_str().unwrap();
    let default_reasoning = opts["default_reasoning"].as_str().unwrap();
    let models = opts["models"].as_array().unwrap();
    assert!(!models.is_empty());
    let mut default_found = false;
    for model in models {
        assert!(model["id"].is_string());
        assert!(model["label"].is_string());
        assert!(model["image_input"].is_boolean());
        let reasoning = model["reasoning"].as_array().unwrap();
        assert!(!reasoning.is_empty());
        for item in reasoning {
            assert!(item["id"].is_string());
            assert!(item["label"].is_string());
        }
        if model["id"].as_str() == Some(default_model)
            && reasoning.iter().any(|r| r["id"].as_str() == Some(default_reasoning))
        {
            default_found = true;
        }
    }
    assert!(default_found, "default_model + default_reasoning must exist in models");
    assert!(!opts["attachments"]["accept"].as_str().unwrap().trim().is_empty());
    assert!(opts["attachments"]["max_files"].as_i64().unwrap() > 0);
    assert!(opts["attachments"]["max_file_bytes"].as_i64().unwrap() > 0);
}

// Verifies local HTTP goal/resume clears physical_settled without masking native nav_state
// staleness, and stale native NavigationState never reports physical_settled=true.
#[tokio::test]
async fn nav_settled_clears_and_stales() {
    use lingtu_zenoh_bus::generated::enums::NavigationLifecycle;
    let srv = spawn_server("nav_settled_stale", |_, _| {}).await;

    let mut nav = msg::NavigationState::default();
    nav.lifecycle_state = NavigationLifecycle::SUCCESS;
    nav.physical_settled = true;
    apply_nav_state_to_telemetry(&mut srv.state.telemetry.write(), nav);

    let (_, st_settled) =
        http_json(srv.addr, Method::GET, "/api/v1/navigation/status", &[], None).await;
    assert_eq!(st_settled["fresh"], true);
    assert_eq!(st_settled["physical_settled"], true);
    assert_eq!(st_settled["motion"]["physical_settled"], true);

    // New goal dispatch clears physical_settled immediately.
    let (st, goal) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/goal",
        &[],
        Some(json!({"x": 2.0, "y": 1.0, "task_id": "t-clear"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let (_, after_goal) =
        http_json(srv.addr, Method::GET, "/api/v1/navigation/status", &[], None).await;
    assert_eq!(after_goal["state"], "PLANNING");
    assert_eq!(after_goal["physical_settled"], false);
    assert_eq!(after_goal["motion"]["physical_settled"], false);

    // Pause then resume: native PAUSED sets physical_settled=true, HTTP resume must clear it.
    let mut paused = msg::NavigationState::default();
    paused.active_task_id = goal["task_id"].as_str().unwrap().to_owned();
    paused.active_request_id = goal["request_id"].as_str().unwrap().to_owned();
    paused.lifecycle_state = NavigationLifecycle::PAUSED;
    paused.physical_settled = true;
    apply_nav_state_to_telemetry(&mut srv.state.telemetry.write(), paused);

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/tasks/t-clear/resume",
        &[],
        Some(json!({})),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED);
    let (_, after_resume) =
        http_json(srv.addr, Method::GET, "/api/v1/navigation/status", &[], None).await;
    assert_eq!(after_resume["physical_settled"], false);
    assert_eq!(after_resume["motion"]["physical_settled"], false);

    // Backdate native nav_state timestamp past freshness window; physical_settled must read false
    // and optimistic HTTP goal dispatch must NOT refresh nav_state freshness.
    {
        let mut tel = srv.state.telemetry.write();
        tel.nav.physical_settled = true;
        tel.nav.nav_state_updated_at = std::time::Instant::now().checked_sub(Duration::from_secs(10));
    }
    let (_, stale) =
        http_json(srv.addr, Method::GET, "/api/v1/navigation/status", &[], None).await;
    assert_eq!(stale["fresh"], false);
    assert_eq!(stale["physical_settled"], false);
    assert_eq!(stale["motion"]["physical_settled"], false);
    let (_, stale_dds) =
        http_json(srv.addr, Method::GET, "/api/v1/navigation/dds_snapshot", &[], None).await;
    assert_eq!(stale_dds["navigation_state"]["physical_settled"], false);

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/goal",
        &[],
        Some(json!({"x": 4.0, "y": 2.0, "task_id": "t-stale"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let (_, after_stale_goal) =
        http_json(srv.addr, Method::GET, "/api/v1/navigation/status", &[], None).await;
    assert_eq!(after_stale_goal["fresh"], false);
    assert_eq!(after_stale_goal["physical_settled"], false);
    assert_eq!(after_stale_goal["motion"]["physical_settled"], false);
}

// Verifies ExplorationRunState::PAUSED keeps active=exploring=paused=true across HTTP fallback
// and SSE snapshots, and batched ExplorationRunEvents preserve order and native metadata.
#[tokio::test]
async fn explore_paused_and_event_fields() {
    use lingtu_gateway::zenoh_bridge::apply_explore_run_event;
    use lingtu_zenoh_bus::generated::enums::{ExplorationRunEventKind, ExplorationRunState};

    let srv = spawn_server("explore_paused", |_, _| {}).await;
    let mut rx = srv.state.event_tx.subscribe();

    let events = vec![
        msg::ExplorationRunEvent {
            frame_id: "map".to_owned(),
            event_sequence: 1,
            kind: ExplorationRunEventKind::ADMITTED,
            exploration_run_id: "run-1".to_owned(),
            command_request_id: "req-start-1".to_owned(),
            product_session_id: "sess-1".to_owned(),
            state: ExplorationRunState::ADMITTED,
            route: "live".to_owned(),
            reason: "admitted".to_owned(),
            ..Default::default()
        },
        msg::ExplorationRunEvent {
            frame_id: "map".to_owned(),
            event_sequence: 2,
            kind: ExplorationRunEventKind::STATE_CHANGED,
            exploration_run_id: "run-1".to_owned(),
            command_request_id: "req-start-1".to_owned(),
            product_session_id: "sess-1".to_owned(),
            state: ExplorationRunState::RUNNING,
            route: "live".to_owned(),
            reason: "exploration_running".to_owned(),
            ..Default::default()
        },
        msg::ExplorationRunEvent {
            frame_id: "map".to_owned(),
            event_sequence: 3,
            kind: ExplorationRunEventKind::STATE_CHANGED,
            exploration_run_id: "run-1".to_owned(),
            command_request_id: "req-pause-1".to_owned(),
            product_session_id: "sess-1".to_owned(),
            state: ExplorationRunState::PAUSED,
            route: "live".to_owned(),
            reason: "operator_paused".to_owned(),
            motion_stop_confirmed: true,
            motion_stop_reason: "stop_confirmed".to_owned(),
            ..Default::default()
        },
    ];
    let payloads: Vec<Value> = {
        let mut tel = srv.state.telemetry.write();
        events
            .into_iter()
            .map(|e| apply_explore_run_event(&mut tel, e))
            .collect()
    };
    for payload in payloads {
        srv.state.emit_event("exploration_run_event", payload);
    }

    let mut received = Vec::new();
    for _ in 0..3 {
        let ev = rx.try_recv().expect("queued exploration_run_event");
        assert_eq!(ev.event, "exploration_run_event");
        received.push(ev.data);
    }
    assert_eq!(received[0]["frame_id"], "map");
    assert_eq!(received[0]["event_sequence"], 1);
    assert_eq!(received[0]["kind"], ExplorationRunEventKind::ADMITTED);
    assert_eq!(received[0]["state"], "admitted");
    assert_eq!(received[1]["frame_id"], "map");
    assert_eq!(received[1]["event_sequence"], 2);
    assert_eq!(received[1]["state"], "running");
    assert_eq!(received[2]["frame_id"], "map");
    assert_eq!(received[2]["event_sequence"], 3);
    assert_eq!(received[2]["state"], "paused");
    assert_eq!(received[2]["active"], true);
    assert_eq!(received[2]["exploring"], true);
    assert_eq!(received[2]["paused"], true);
    assert_eq!(received[2]["command_request_id"], "req-pause-1");
    assert_eq!(received[2]["motion_stop_confirmed"], true);

    let (st, exp_http) =
        http_json(srv.addr, Method::GET, "/api/v1/explore/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(exp_http["active"], true);
    assert_eq!(exp_http["exploring"], true);
    assert_eq!(exp_http["paused"], true);
    assert_eq!(exp_http["state"], "paused");

    let snap = srv.state.snapshot_json();
    assert_eq!(snap["exploration"]["active"], true);
    assert_eq!(snap["exploration"]["exploring"], true);
    assert_eq!(snap["exploration"]["paused"], true);
    assert_eq!(snap["exploration"]["state"], "paused");
}

// Covers /api/v1/explore/{pause,resume} (and /exploration aliases): lease, inactive conflict,
// backend rejection, E-STOP resume block, telemetry state updates, and SSE events.
#[tokio::test]
async fn explore_pause_resume_guards() {
    use lingtu_zenoh_bus::generated::enums;

    let srv = spawn_server("explore_pause_resume", |_, _| {}).await;
    let mut rx = srv.state.event_tx.subscribe();

    // No active run -> 409 exploration_not_active on both endpoints.
    for path in [
        "/api/v1/explore/pause",
        "/api/v1/explore/resume",
        "/api/v1/exploration/pause",
        "/api/v1/exploration/resume",
    ] {
        let (st, err) = http_json(srv.addr, Method::POST, path, &[], None).await;
        assert_eq!(st, StatusCode::CONFLICT, "{path}: {err}");
        assert_eq!(err["code"], "exploration_not_active");
    }

    // Start run and verify active identity.
    let (st, started) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/explore/start",
        &[],
        Some(json!({"route": "live"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "start failed: {started}");
    let run_id = started["run_id"].as_str().unwrap().to_owned();
    let sess_id = started["product_session_id"].as_str().unwrap().to_owned();
    let start_ev = rx.try_recv().expect("start exploration event");
    assert_eq!(start_ev.event, "exploration");
    assert_eq!(start_ev.data["state"], "running");

    // Control lease held by another client blocks resume (pause remains unblocked for safety).
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/lease",
        &[],
        Some(json!({"action": "acquire", "client_id": "op-a", "ttl": 30})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let (st, err) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/explore/resume",
        &[("x-client-id", "op-b")],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::FORBIDDEN, "/api/v1/explore/resume: {err}");
    assert_eq!(err["code"], "control_lease");

    // Pause rejection leaves state running.
    srv.mock
        .set_fail_explore_action(Some(enums::ExplorationCommandKind::PAUSE));
    let (st, rej) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/explore/pause",
        &[("x-client-id", "op-a")],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(rej["code"], "exploration_pause_rejected");
    assert_eq!(srv.state.telemetry.read().exploration.state, "running");
    srv.mock.set_fail_explore_action(None);

    // Pause succeeds via alias and emits exploration SSE event.
    let (st, paused) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/exploration/pause",
        &[("x-client-id", "op-a")],
        Some(json!({"reason": "yield_door"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "pause failed: {paused}");
    assert_eq!(paused["active"], true);
    assert_eq!(paused["paused"], true);
    assert_eq!(paused["state"], "paused");
    assert_eq!(paused["run_id"], run_id);
    let mut pause_ev = None;
    while let Ok(ev) = rx.try_recv() {
        if ev.event == "exploration" {
            pause_ev = Some(ev);
            break;
        }
    }
    let pause_ev = pause_ev.expect("pause exploration event");
    assert_eq!(pause_ev.event, "exploration");
    assert_eq!(pause_ev.data["state"], "paused");
    assert_eq!(pause_ev.data["paused"], true);

    // E-STOP latch blocks resume with 409 estop_latched (without sending RESUME).
    {
        let mut tel = srv.state.telemetry.write();
        tel.safety.estop_latched = true;
    }
    let cmds_before = srv.mock.recorded_explore_commands().len();
    let (st, estop_err) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/explore/resume",
        &[("x-client-id", "op-a")],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(estop_err["code"], "estop_latched");
    assert_eq!(srv.mock.recorded_explore_commands().len(), cmds_before);
    assert_eq!(srv.state.telemetry.read().exploration.state, "paused");
    srv.state.telemetry.write().safety.estop_latched = false;

    // Resume succeeds via /api/v1/exploration/resume and emits running SSE event.
    let (st, resumed) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/exploration/resume",
        &[("x-client-id", "op-a")],
        Some(json!({"reason": "door_clear"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "resume failed: {resumed}");
    assert_eq!(resumed["active"], true);
    assert_eq!(resumed["paused"], false);
    assert_eq!(resumed["state"], "running");
    assert_eq!(resumed["run_id"], run_id);
    let resume_ev = rx.try_recv().expect("resume exploration event");
    assert_eq!(resume_ev.event, "exploration");
    assert_eq!(resume_ev.data["state"], "running");
    assert_eq!(resume_ev.data["paused"], false);

    let cmds = srv.mock.recorded_explore_commands();
    let pause_cmd = cmds
        .iter()
        .find(|c| c.0 == enums::ExplorationCommandKind::PAUSE)
        .expect("PAUSE command sent");
    let resume_cmd = cmds
        .iter()
        .find(|c| c.0 == enums::ExplorationCommandKind::RESUME)
        .expect("RESUME command sent");
    assert_eq!(pause_cmd.1, run_id);
    assert_eq!(pause_cmd.2, sess_id);
    assert_eq!(resume_cmd.1, run_id);
    assert_eq!(resume_cmd.2, sess_id);
}

// Covers /api/v1/explore/start inheriting configured route/map_id and rejecting conflicts.
#[tokio::test]
async fn explore_start_route_mismatch_guard() {
    let srv = spawn_server("explore_route_guard", |_, ws| {
        let dir = ws.maps_dir.join("office_exp");
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("map.pcd"), b"PCD").unwrap();
    })
    .await;

    // Switch to explore mode on map office_exp.
    let (st, sw) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "explore", "map_name": "office_exp"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "mode switch failed: {sw}");

    // Omitting route/map_id inherits configured map route instead of overwriting with live/"".
    let (st, started) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/explore/start",
        &[],
        Some(json!({})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "start failed: {started}");
    assert_eq!(started["route"], "map");
    assert_eq!(started["map_id"], "office_exp");
    assert_eq!(srv.state.telemetry.read().exploration.route, "map");
    assert_eq!(srv.state.telemetry.read().exploration.map_id, "office_exp");
    let last_start = srv.mock.recorded_explore_starts().pop().unwrap();
    assert_eq!(last_start.2, "map");
    assert_eq!(last_start.3, "office_exp");

    // Conflicting explicit route or map_id is rejected with 409 advising /api/v1/mode/switch.
    for body in [
        json!({"route": "live"}),
        json!({"route": "map", "map_id": "other_map"}),
        json!({"map_id": "other_map"}),
    ] {
        let (st, err) = http_json(
            srv.addr,
            Method::POST,
            "/api/v1/explore/start",
            &[],
            Some(body.clone()),
        )
        .await;
        assert_eq!(st, StatusCode::CONFLICT, "body {body}: {err}");
        assert_eq!(err["code"], "explore_route_mismatch");
        let msg = err["message"].as_str().unwrap_or("");
        assert!(msg.contains("/api/v1/mode/switch"), "missing hint: {msg}");
    }

    // Matching explicit route and map_id succeeds.
    let (st, ok_match) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/explore/start",
        &[],
        Some(json!({"route": "map", "map_id": "office_exp"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "matching start failed: {ok_match}");
    assert_eq!(ok_match["route"], "map");
    assert_eq!(ok_match["map_id"], "office_exp");

    // Also guard when mode is not explore but telemetry already holds a configured route/map.
    let (st, _) = http_json(srv.addr, Method::POST, "/api/v1/mode/stop", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    {
        let mut tel = srv.state.telemetry.write();
        tel.exploration.route = "map".to_owned();
        tel.exploration.map_id = "site_b".to_owned();
        tel.exploration.updated_at = Some(std::time::Instant::now());
    }
    let (st, err) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/explore/start",
        &[],
        Some(json!({"route": "live"})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(err["code"], "explore_route_mismatch");

    let (st, inherited) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/explore/start",
        &[],
        Some(json!({})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "inherited start failed: {inherited}");
    assert_eq!(inherited["route"], "map");
    assert_eq!(inherited["map_id"], "site_b");
}

// Verifies full multi-point waypoint mission lifecycle and multi-leg preview over HTTP.
#[tokio::test]
async fn waypoint_mission_http_lifecycle_and_multi_preview() {
    let srv = spawn_server("wp_lifecycle", |_, _| {}).await;
    {
        let mut tel = srv.state.telemetry.write();
        tel.odom.z = 0.42;
        tel.odom.updated_at = Some(std::time::Instant::now());
    }

    // 1. Multi-leg 3D preview with order optimization and closed loop.
    let (st, preview) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/plan/multi",
        &[],
        Some(json!({
            "waypoints": [
                {"x": 8.0, "y": 0.0},
                {"x": 2.0, "y": 0.0},
                {"x": 5.0, "y": 2.0}
            ],
            "optimize_order": true,
            "closed_loop": true
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(preview["feasible"], true);
    assert_eq!(preview["legs"].as_array().unwrap().len(), 4);
    assert_eq!(preview["ordered_indices"][0], 1);
    assert!(preview["total_distance_m"].as_f64().unwrap() > 10.0);

    // 2. Start multi-point mission (ping_pong, skip on fail).
    let (st, started) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/waypoints",
        &[],
        Some(json!({
            "task_id": "patrol-1",
            "loop_mode": "ping_pong",
            "loop_count": 2,
            "failure_policy": "skip",
            "pass_through": true,
            "waypoints": [
                {"id": "p1", "x": 2.0, "y": 0.0},
                {"id": "p2", "x": 4.0, "y": 1.0, "dwell_s": 2.0}
            ]
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(started["accepted"], true);
    assert_eq!(started["task_id"], "patrol-1");
    assert_eq!(started["waypoint_count"], 2);
    assert!((started["mission"]["waypoints"][0]["z"].as_f64().unwrap() - 0.42).abs() < 1e-6);
    assert_eq!(started["mission"]["waypoints"][0]["pass_through"], true);
    assert_eq!(started["mission"]["waypoints"][1]["pass_through"], false);

    // 3. Append a 3rd waypoint mid-mission.
    let (st, appended) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/waypoints/append",
        &[],
        Some(json!({"waypoints": [{"id": "p3", "x": 6.0, "y": 0.0}]})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(appended["waypoint_count"], 3);

    // 4. Skip current -> advances to index 1.
    let (st, skipped) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/waypoints/skip",
        &[],
        Some(json!({"reason": "blocked"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(skipped["current_index"], 1);

    // 5. Jump to index 2, pause, resume, status, cancel.
    let (st, jumped) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/waypoints/jump",
        &[],
        Some(json!({"target_index": 2})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(jumped["current_index"], 2);

    let (st, paused) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/waypoints/pause",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(paused["mission"]["state"], "PAUSED");

    let (st, resumed) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/waypoints/resume",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(resumed["accepted"], true);

    let (st, status) = http_json(srv.addr, Method::GET, "/api/v1/navigation/waypoints", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(status["active"], true);
    assert_eq!(status["mission"]["waypoint_count"], 3);

    let (st, cancelled) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/waypoints/cancel",
        &[],
        Some(json!({"reason": "done"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(cancelled["mission"]["state"], "CANCELLED");

    // 6. Reject empty list and invalid loop_mode.
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/waypoints",
        &[],
        Some(json!({"waypoints": []})),
    )
    .await;
    assert_eq!(st, StatusCode::BAD_REQUEST);

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/waypoints",
        &[],
        Some(json!({"loop_mode": "bogus", "waypoints": [{"x": 1.0, "y": 0.0}]})),
    )
    .await;
    assert_eq!(st, StatusCode::BAD_REQUEST);
}

// Verifies P0-06: CORS exposes X-Client-Id/X-Operator-Id, and the 4 previously header-only routes
// accept client_id in JSON body without headers (eliminating iOS WebView 403s) while still
// enforcing lease ownership against missing or wrong client_id.
#[tokio::test]
async fn p0_06_client_id_body_and_cors_allow_header() {
    let srv = spawn_server("p0_06_client_id", |_, _| {}).await;

    // 1. CORS preflight must advertise X-Client-Id and X-Operator-Id.
    let (st, hdrs, _) = http_req(
        srv.addr,
        Method::OPTIONS,
        "/api/v1/navigation/tasks/t-1/resume",
        &[],
        Bytes::new(),
    )
    .await;
    assert_eq!(st, StatusCode::NO_CONTENT);
    let allow_headers = hdrs
        .get(header::ACCESS_CONTROL_ALLOW_HEADERS)
        .and_then(|v| v.to_str().ok())
        .unwrap_or("")
        .to_ascii_lowercase();
    assert!(
        allow_headers.contains("x-client-id"),
        "CORS Access-Control-Allow-Headers missing X-Client-Id: {allow_headers}"
    );
    assert!(
        allow_headers.contains("x-operator-id"),
        "CORS Access-Control-Allow-Headers missing X-Operator-Id: {allow_headers}"
    );

    // Acquire control lease as ios-client-1.
    let (st, lease) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/lease",
        &[],
        Some(json!({"action": "acquire", "client_id": "ios-client-1", "ttl": 60.0})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(lease["holder"], "ios-client-1");

    // Route 1: POST /api/v1/navigation/tasks/{task_id}/resume (body client_id only, no header).
    let (st, goal) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/goal",
        &[],
        Some(json!({"x": 2.0, "y": 1.0, "client_id": "ios-client-1"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let task_id = goal["task_id"].as_str().unwrap().to_owned();
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        &format!("/api/v1/navigation/tasks/{task_id}/pause"),
        &[],
        Some(json!({"reason": "hold"})),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED);

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        &format!("/api/v1/navigation/tasks/{task_id}/resume"),
        &[],
        Some(json!({"reason": "no_client"})),
    )
    .await;
    assert_eq!(st, StatusCode::FORBIDDEN);

    let (st, resumed) = http_json(
        srv.addr,
        Method::POST,
        &format!("/api/v1/navigation/tasks/{task_id}/resume"),
        &[],
        Some(json!({"client_id": "ios-client-1", "reason": "ios_resume"})),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED, "nav task resume body client_id failed: {resumed}");
    assert_eq!(resumed["accepted"], true);

    // Route 2: POST /api/v1/explore/directed (body client_id only, no header).
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/exploration/start",
        &[],
        Some(json!({"route": "live", "client_id": "ios-client-1"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/explore/directed",
        &[],
        Some(json!({"x": 3.0, "y": 1.0, "client_id": "wrong-client"})),
    )
    .await;
    assert_eq!(st, StatusCode::FORBIDDEN);

    let (st, directed) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/explore/directed",
        &[],
        Some(json!({"x": 3.0, "y": 1.0, "client_id": "ios-client-1"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "explore directed body client_id failed: {directed}");
    assert_eq!(directed["accepted"], true);

    // Route 3 & 4: POST /api/v1/inspection/tasks and /api/v1/inspection/tasks/{task_id}/resume.
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/routes",
        &[],
        Some(json!({
            "id": "r_ios",
            "map_id": "office",
            "points": [{"id": "p1", "x": 1.0, "y": 0.0, "z": 0.35}]
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/tasks",
        &[],
        Some(json!({"route_id": "r_ios", "map_id": "office"})),
    )
    .await;
    assert_eq!(st, StatusCode::FORBIDDEN);

    let (st, insp_start) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/tasks",
        &[],
        Some(json!({"route_id": "r_ios", "map_id": "office", "client_id": "ios-client-1"})),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED, "inspection start body client_id failed: {insp_start}");
    assert_eq!(insp_start["accepted"], true);
    let insp_task_id = insp_start["task_id"].as_str().unwrap().to_owned();

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        &format!("/api/v1/inspection/tasks/{insp_task_id}/pause"),
        &[],
        Some(json!({"reason": "pause_test"})),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED);

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        &format!("/api/v1/inspection/tasks/{insp_task_id}/resume"),
        &[],
        Some(json!({"reason": "missing_client"})),
    )
    .await;
    assert_eq!(st, StatusCode::FORBIDDEN);

    let (st, insp_resume) = http_json(
        srv.addr,
        Method::POST,
        &format!("/api/v1/inspection/tasks/{insp_task_id}/resume"),
        &[],
        Some(json!({"client_id": "ios-client-1", "reason": "ios_resume"})),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED, "inspection resume body client_id failed: {insp_resume}");
    assert_eq!(insp_resume["accepted"], true);
}

// Verifies P0-10: non-active saved maps return read-only voxel-downsampled 3D preview point clouds
// (JSON + binary PCLD v2) with LRU caching and strict path traversal rejection instead of 409.
#[tokio::test]
async fn p0_10_inactive_map_preview_voxel_lru_and_traversal() {
    use lingtu_map_core_rs::common::LtMapPointXyz;
    use lingtu_map_core_rs::pcd::write_binary_xyz_pcd_file;

    let live_backend = ConfigurableTestBackend::new(true);
    let (addr, state, ws, tx) = spawn_custom_server("p0_10_preview", live_backend.clone()).await;

    // mapd reports "active_a" as active, while user previews saved "history_b".
    *live_backend.mapd_result.lock().unwrap() = Ok(Some(json!({
        "success": true,
        "active": {"present": true, "map_id": "active_a"},
    })));

    let hist_dir = ws.maps_dir.join("history_b");
    fs::create_dir_all(&hist_dir).unwrap();
    let mut dense_pts = Vec::with_capacity(500);
    for ix in 0..25 {
        for iy in 0..20 {
            dense_pts.push(LtMapPointXyz {
                x: ix as f32 * 0.04,
                y: iy as f32 * 0.04,
                z: ((ix + iy) % 5) as f32 * 0.05,
            });
        }
    }
    write_binary_xyz_pcd_file(&hist_dir.join("map.pcd"), &dense_pts).unwrap();
    fs::write(
        hist_dir.join("metadata.json"),
        serde_json::to_vec(&json!({"content_epoch": 7, "frame_id": "map"})).unwrap(),
    )
    .unwrap();

    // 1. First request misses cache, applies voxel filter + max_points cap, returns 200 (not 409).
    let (st, first) = http_json(
        addr,
        Method::GET,
        "/api/v1/maps/history_b/points?max_points=80&voxel_size=0.10",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK, "expected 200 disk preview, got {first}");
    assert_eq!(first["source"], "disk_preview");
    assert_eq!(first["is_active"], false);
    assert_eq!(first["read_only"], true);
    assert_eq!(first["cache_hit"], false);
    assert_eq!(first["content_epoch"], 7);
    assert_eq!(first["frame_id"], "map");
    assert_eq!(first["total_points"], 500);
    let first_count = first["count"].as_u64().unwrap() as usize;
    assert!(first_count > 0 && first_count <= 80, "count={first_count}");
    assert_eq!(first["points"].as_array().unwrap().len(), first_count);

    // 2. Second identical request hits LRU cache.
    let (st, second) = http_json(
        addr,
        Method::GET,
        "/api/v1/maps/history_b/points?max_points=80&voxel_size=0.10",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(second["cache_hit"], true);
    assert_eq!(second["count"], first["count"]);
    assert_eq!(state.map_preview_cache.lock().stats(), (1, 1));

    // 3. Dedicated /preview route reuses the same LRU entry and supports binary PCLD v2 framing.
    let (st, hdrs, raw_bin) = http_req(
        addr,
        Method::GET,
        "/api/v1/maps/history_b/preview?max_points=80&voxel_size=0.10&format=binary",
        &[],
        Bytes::new(),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(hdrs.get("x-lingtu-points-source").unwrap(), "disk_preview");
    assert_eq!(hdrs.get("x-lingtu-preview-cache").unwrap(), "hit");
    let layout = parse_and_validate_frame(&raw_bin).expect("valid PCLD v2 frame");
    let pt_count = layout.header.count as usize;
    assert_eq!(pt_count, first_count);
    let mut xyz = vec![0.0f32; pt_count * 3];
    decode_payload(&raw_bin, &layout, &mut xyz, None);
    assert!(xyz.iter().all(|v| v.is_finite()));

    // 4. Path traversal and invalid map names are rejected and never expose outside files.
    for bad_path in [
        "/api/v1/maps/..%2Fsecret/points",
        "/api/v1/maps/%2e%2e/preview",
        "/api/v1/maps/.hidden/preview",
        "/api/v1/maps/bad%20name/preview",
    ] {
        let (st, _, body) = http_req(addr, Method::GET, bad_path, &[], Bytes::new()).await;
        assert!(
            st.is_client_error(),
            "traversal/reserved path {bad_path} must return 4xx, got {st}"
        );
        assert!(!String::from_utf8_lossy(&body).contains("TOP_SECRET_VALUE"));
    }

    let _ = tx.send(());
}

// Verifies P0-01 & P0-03: Gateway E-stop dispatches both navd ESTOP and driver Damp, hardware
// telemetry (motor temp, battery voltage/SoC, tilt, body height, profile) flows to /safety and
// /robot/sensors/{motors,voltages}, and hardware damping reverse-latches estop & blocks release.
#[tokio::test]
async fn p0_01_p0_03_bidirectional_estop_and_driver_telemetry() {
    use lingtu_zenoh_bus::generated::enums;

    let srv = spawn_server("p0_01_03", |_, _| {}).await;

    // 1. Gateway software E-stop dispatches navd ESTOP without automatically dropping motor torque via Damp.
    let (st, estop_res) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/safety/estop",
        &[],
        Some(json!({"reason": "panel_estop"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(estop_res["estop_latched"], true);
    assert_eq!(estop_res["driver_damped"], false);
    assert!(
        !srv.mock
            .recorded_nav_commands()
            .iter()
            .any(|(k, _)| *k == enums::NavigationCommandKind::DAMP),
        "software E-stop must not dispatch driver DAMP"
    );
    let timeline = srv.mock.recorded_command_timeline();
    let nav_tag = format!("nav:{}", enums::NavigationCommandKind::ESTOP);
    assert!(timeline.iter().any(|e| e == &nav_tag), "expected nav ESTOP: {timeline:?}");

    // Release software E-stop cleanly before testing reverse hardware latch.
    let (st, rel_res) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/safety/estop/release",
        &[],
        Some(json!({"reason": "clear_sw"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(rel_res["estop_latched"], false);

    // 2. P0-03: Feed DriverControlState hardware telemetry into gateway telemetry store.
    let now = std::time::Instant::now();
    let normal_driver = msg::DriverControlState {
        connected: true,
        ready: true,
        fsm: "standing".to_owned(),
        motors_enabled: true,
        owner: "navd".to_owned(),
        reason: "ok".to_owned(),
        max_motor_temp_c: 58.5,
        battery_voltage_v: 50.9,
        battery_soc_pct: 50.0,
        roll_deg: 2.5,
        pitch_deg: -1.5,
        body_height_m: 0.36,
        body_height_active: true,
        hw_estop_active: false,
        fault_recoverable: true,
        motor_temp_valid: true,
        battery_valid: true,
        imu_valid: true,
        body_height_valid: true,
        active_profile: "height_th3f11".to_owned(),
        ..Default::default()
    };
    let newly_latched =
        apply_driver_state_to_telemetry(&mut srv.state.telemetry.write(), normal_driver, now);
    assert!(!newly_latched);

    let (st, safety) = http_json(srv.addr, Method::GET, "/api/v1/safety", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(safety["estop_latched"], false);
    assert_eq!(safety["hw_estop_active"], false);
    assert!((safety["max_motor_temp_c"].as_f64().unwrap() - 58.5).abs() < 1e-4);
    assert!((safety["battery_voltage_v"].as_f64().unwrap() - 50.9).abs() < 1e-4);
    assert!((safety["battery_soc_pct"].as_f64().unwrap() - 50.0).abs() < 1e-4);
    assert!((safety["roll_deg"].as_f64().unwrap() - 2.5).abs() < 1e-4);
    assert!((safety["pitch_deg"].as_f64().unwrap() + 1.5).abs() < 1e-4);
    assert!((safety["body_height_m"].as_f64().unwrap() - 0.36).abs() < 1e-4);
    assert_eq!(safety["body_height_active"], true);
    assert_eq!(safety["active_profile"], "height_th3f11");

    let (st, motors) =
        http_json(srv.addr, Method::GET, "/api/v1/robot/sensors/motors", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert!((motors["values"]["max_motor_temp_c"].as_f64().unwrap() - 58.5).abs() < 1e-4);
    assert_eq!(motors["values"]["body_height_active"], true);
    assert_eq!(motors["values"]["active_profile"], "height_th3f11");

    let (st, voltages) =
        http_json(srv.addr, Method::GET, "/api/v1/robot/sensors/voltages", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert!((voltages["values"]["battery_voltage_v"].as_f64().unwrap() - 50.9).abs() < 1e-4);
    assert!((voltages["values"]["battery_soc_pct"].as_f64().unwrap() - 50.0).abs() < 1e-4);

    // 3. P0-01 reverse latch: hardware damping forces estop_latched=true and blocks release.
    let hw_damped = msg::DriverControlState {
        connected: true,
        ready: false,
        fsm: "damping".to_owned(),
        motors_enabled: false,
        hw_estop_active: true,
        ..Default::default()
    };
    let newly_latched = apply_driver_state_to_telemetry(
        &mut srv.state.telemetry.write(),
        hw_damped,
        std::time::Instant::now(),
    );
    assert!(newly_latched, "hardware damping must reverse-latch estop");
    assert!(srv.state.is_estop_latched());

    let (st, safety_hw) = http_json(srv.addr, Method::GET, "/api/v1/safety", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(safety_hw["estop_latched"], true);
    assert_eq!(safety_hw["hw_estop_active"], true);
    assert_eq!(safety_hw["estop_source"], "driver_hw_estop");

    let (st, blocked_rel) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/safety/estop/release",
        &[],
        Some(json!({"reason": "premature_release"})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(blocked_rel["error"], "hw_estop_active");

    // Once hardware exits damping (hw_estop_active=false), driver_hw_estop clears immediately
    // even while grounded so Stand is never Catch-22 blocked; explicit release stays idempotent.
    let hw_cleared = msg::DriverControlState {
        connected: true,
        ready: false,
        fsm: "grounded".to_owned(),
        motors_enabled: false,
        hw_estop_active: false,
        ..Default::default()
    };
    let newly_latched = apply_driver_state_to_telemetry(
        &mut srv.state.telemetry.write(),
        hw_cleared,
        std::time::Instant::now(),
    );
    assert!(!newly_latched);
    assert!(!srv.state.is_estop_latched());

    let (st, rel_ok) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/safety/estop/release",
        &[],
        Some(json!({"reason": "cleared_after_grounded"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(rel_ok["estop_latched"], false);

    // Passive damping (hw_estop_active=false) must NOT latch estop and must NOT block release.
    let passive_damped = msg::DriverControlState {
        connected: true,
        fsm: "damping".to_owned(),
        motors_enabled: false,
        hw_estop_active: false,
        ..Default::default()
    };
    assert!(!apply_driver_state_to_telemetry(
        &mut srv.state.telemetry.write(),
        passive_damped.clone(),
        std::time::Instant::now(),
    ));
    assert!(!srv.state.is_estop_latched());

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/safety/estop",
        &[],
        Some(json!({"reason": "sw_while_damped"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let _ = apply_driver_state_to_telemetry(
        &mut srv.state.telemetry.write(),
        passive_damped,
        std::time::Instant::now(),
    );
    let (st, rel_damped) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/safety/estop/release",
        &[],
        Some(json!({"reason": "clear_while_damped"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(rel_damped["estop_latched"], false);

    // True hw_estop_active latch auto-clears once the robot stands back up with motors enabled.
    let hw_damped_again = msg::DriverControlState {
        connected: true,
        fsm: "damping".to_owned(),
        motors_enabled: false,
        hw_estop_active: true,
        ..Default::default()
    };
    assert!(apply_driver_state_to_telemetry(
        &mut srv.state.telemetry.write(),
        hw_damped_again,
        std::time::Instant::now(),
    ));
    assert!(srv.state.is_estop_latched());
    let hw_standing = msg::DriverControlState {
        connected: true,
        ready: true,
        fsm: "standing".to_owned(),
        motors_enabled: true,
        hw_estop_active: false,
        ..Default::default()
    };
    assert!(!apply_driver_state_to_telemetry(
        &mut srv.state.telemetry.write(),
        hw_standing.clone(),
        std::time::Instant::now(),
    ));
    assert!(!srv.state.is_estop_latched());

    // Explicit software E-stop is NOT auto-cleared by standing driver state,
    // but IS cleared when fresh navd NavigationState reports hold_reason != "estop_latched".
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/safety/estop",
        &[],
        Some(json!({"reason": "sw_hold"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let _ = apply_driver_state_to_telemetry(
        &mut srv.state.telemetry.write(),
        hw_standing,
        std::time::Instant::now(),
    );
    assert!(srv.state.is_estop_latched());

    apply_nav_state_to_telemetry(
        &mut srv.state.telemetry.write(),
        msg::NavigationState {
            hold_reason: String::new(),
            ..Default::default()
        },
    );
    assert!(!srv.state.is_estop_latched());
}

struct LiveNoGoMockBackend {
    inner: Arc<OfflineMockBackend>,
    epoch: parking_lot::Mutex<i64>,
    regions: parking_lot::Mutex<Vec<Value>>,
}

impl LiveNoGoMockBackend {
    fn new(initial_epoch: i64) -> Arc<Self> {
        Arc::new(Self {
            inner: OfflineMockBackend::new(),
            epoch: parking_lot::Mutex::new(initial_epoch),
            regions: parking_lot::Mutex::new(Vec::new()),
        })
    }
}

impl RuntimeBackend for LiveNoGoMockBackend {
    fn is_live_zenoh(&self) -> bool {
        true
    }
    fn send_nav_goal(&self, req: &GoalDispatch) -> Result<CommandOutcome, String> {
        self.inner.send_nav_goal(req)
    }
    fn send_nav_simple(&self, kind: i32, task_id: &str, reason: &str) -> Result<CommandOutcome, String> {
        self.inner.send_nav_simple(kind, task_id, reason)
    }
    fn wait_for_stop(&self, request_id: &str) -> Result<(), String> {
        self.inner.wait_for_stop(request_id)
    }
    fn configure_nav_mode(
        &self,
        control_mode: i32,
        teleop_local_planner: bool,
        map_id: &str,
        map_path: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        self.inner
            .configure_nav_mode(control_mode, teleop_local_planner, map_id, map_path, reason)
    }
    fn set_speed_limit(&self, max_speed_mps: f64, reason: &str) -> Result<CommandOutcome, String> {
        self.inner.set_speed_limit(max_speed_mps, reason)
    }
    fn switch_profile(&self, profile: &str, reason: &str) -> Result<CommandOutcome, String> {
        self.inner.switch_profile(profile, reason)
    }
    fn send_operator_control(
        &self,
        source_id: &str,
        epoch: u64,
        seq: u64,
        action: i32,
        ttl_ms: u32,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        self.inner
            .send_operator_control(source_id, epoch, seq, action, ttl_ms, reason)
    }
    fn send_operator_sample(
        &self,
        source_id: &str,
        epoch: u64,
        seq: u64,
        vx: f64,
        vy: f64,
        wz: f64,
        deadman: bool,
        manual_mode: bool,
        freshness_ms: u32,
    ) -> Result<(), String> {
        self.inner.send_operator_sample(
            source_id,
            epoch,
            seq,
            vx,
            vy,
            wz,
            deadman,
            manual_mode,
            freshness_ms,
        )
    }
    fn send_explore_command(
        &self,
        kind: i32,
        exploration_run_id: &str,
        product_session_id: &str,
        route: &str,
        map_id: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        self.inner.send_explore_command(
            kind,
            exploration_run_id,
            product_session_id,
            route,
            map_id,
            reason,
        )
    }
    fn send_slam_relocalization(
        &self,
        action: &str,
        map_path: &str,
        initial_pose: Option<[f64; 4]>,
        timeout_s: f64,
    ) -> Result<SlamRelocOutcome, String> {
        self.inner
            .send_slam_relocalization(action, map_path, initial_pose, timeout_s)
    }
    fn mapd_query(&self, request: Value) -> Result<Option<Value>, String> {
        let action = request.get("action").and_then(Value::as_str).unwrap_or("");
        let expected = request
            .get("expected_content_epoch")
            .and_then(Value::as_i64)
            .unwrap_or(0);
        let mut ep = self.epoch.lock();
        let mut regs = self.regions.lock();
        match action {
            "set_no_go_region" => {
                if expected > 0 && expected != *ep {
                    return Ok(Some(json!({
                        "action": "set_no_go_region",
                        "success": false,
                        "reason_code": "source_epoch_mismatch",
                        "message": "map content epoch mismatch",
                        "content_epoch": *ep,
                    })));
                }
                let rid = request
                    .get("region_id")
                    .and_then(Value::as_str)
                    .unwrap_or("r1")
                    .to_owned();
                regs.retain(|r| r.get("id").and_then(Value::as_str) != Some(rid.as_str()));
                regs.push(json!({"id": rid}));
                *ep += 1;
                Ok(Some(json!({
                    "action": "set_no_go_region",
                    "success": true,
                    "map_id": request["map_id"],
                    "content_epoch": *ep,
                    "regions": *regs,
                })))
            }
            "delete_no_go_region" => {
                if expected > 0 && expected != *ep {
                    return Ok(Some(json!({
                        "action": "delete_no_go_region",
                        "success": false,
                        "reason_code": "source_epoch_mismatch",
                        "message": "map content epoch mismatch",
                        "content_epoch": *ep,
                    })));
                }
                let rid = request
                    .get("region_id")
                    .and_then(Value::as_str)
                    .unwrap_or("");
                let before = regs.len();
                regs.retain(|r| r.get("id").and_then(Value::as_str) != Some(rid));
                if regs.len() == before {
                    return Ok(Some(json!({
                        "action": "delete_no_go_region",
                        "success": false,
                        "reason_code": "region_not_found",
                        "message": "region not found",
                    })));
                }
                *ep += 1;
                Ok(Some(json!({
                    "action": "delete_no_go_region",
                    "success": true,
                    "map_id": request["map_id"],
                    "region_id": rid,
                    "content_epoch": *ep,
                    "regions": *regs,
                })))
            }
            _ => Ok(Some(json!({"success": true, "content_epoch": *ep}))),
        }
    }
    fn map_activation(
        &self,
        op: MapActivationOp,
        map_id: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        self.inner.map_activation(op, map_id, reason)
    }
    fn clear_cloud(&self) -> Result<(), String> {
        self.inner.clear_cloud()
    }
    fn read_camera_jpeg(&self) -> Option<(Vec<u8>, u32, u32)> {
        self.inner.read_camera_jpeg()
    }
    fn active_save_map_job(&self) -> Result<Option<String>, String> {
        self.inner.active_save_map_job()
    }
    fn active_recording_state(&self) -> Option<String> {
        self.inner.active_recording_state()
    }
}

#[tokio::test]
async fn p1_01_poi_optional_yaw_exploration_frontiers_and_no_go_epoch() {
    let srv = spawn_server("p1_01", |_, ws| {
        let map_dir = ws.maps_dir.join("office");
        fs::create_dir_all(&map_dir).unwrap();
        fs::write(map_dir.join("metadata.json"), r#"{"name":"office","content_epoch":1}"#).unwrap();
        fs::write(ws.maps_dir.join("active_map.txt"), "office\n").unwrap();
    })
    .await;

    // 1. POI without yaw persists `yaw: null` (never defaults to 0.0 rad east).
    let (st, created_no_yaw) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/office/pois",
        &[],
        Some(json!({"name": "lobby", "x": 3.5, "y": -1.2, "z": 0.4})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(created_no_yaw["poi"]["yaw"], Value::Null);

    // POI with explicit yaw keeps numeric value.
    let (st, created_with_yaw) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/office/pois",
        &[],
        Some(json!({"name": "charger", "x": 0.0, "y": 0.0, "z": 0.4, "yaw": 1.57})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert!((created_with_yaw["poi"]["yaw"].as_f64().unwrap() - 1.57).abs() < 1e-6);

    let (st, list) = http_json(srv.addr, Method::GET, "/api/v1/maps/office/pois", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    let pois = list["pois"].as_array().unwrap();
    let lobby = pois.iter().find(|p| p["name"] == "lobby").unwrap();
    let charger = pois.iter().find(|p| p["name"] == "charger").unwrap();
    assert_eq!(lobby["yaw"], Value::Null);
    assert!((charger["yaw"].as_f64().unwrap() - 1.57).abs() < 1e-6);

    // PUT /api/v1/locations/:name without yaw also stores null.
    let (st, put_loc) = http_json(
        srv.addr,
        Method::PUT,
        "/api/v1/locations/corner",
        &[],
        Some(json!({"x": 2.0, "y": 4.0})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(put_loc["location"]["yaw"], Value::Null);

    // 2. GET /api/v1/exploration/status exposes real frontier_count + frontier_cells + blockers.
    {
        let mut tel = srv.state.telemetry.write();
        tel.exploration.active = true;
        tel.exploration.state = "running".to_owned();
        tel.exploration.frontier_count = Some(9);
        tel.exploration.frontier_cells = Some(128);
    }
    let (st, exp) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/exploration/status",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(exp["frontier_count"], 9);
    assert_eq!(exp["frontier_cells"], 128);
    assert_eq!(exp["tare"]["frontier_count"], 9);
    assert_eq!(exp["can_start"], false);

    // 3. PUT/DELETE /api/v1/maps/:name/no_go return updated content_epoch and map mismatch to 409.
    let ws2 = TempWorkspace::new("p1_01_nogo");
    fs::create_dir_all(ws2.maps_dir.join("office")).unwrap();
    let live_backend = LiveNoGoMockBackend::new(1);
    let mut cfg = GatewayConfig::default();
    cfg.host = "127.0.0.1".to_owned();
    cfg.port = 0;
    cfg.maps_dir = ws2.maps_dir.clone();
    cfg.inspection_dir = ws2.root.join("inspection");
    cfg.recording_root = ws2.root.join("recordings");
    cfg.web_dist = Some(ws2.web_dist.clone());
    cfg.api_key = None;
    let state2 = GatewayState::new(cfg, live_backend);
    state2.telemetry.write().map_runtime.active_map_id = Some("office".to_owned());
    state2.telemetry.write().map_runtime.active_map_epoch = 1;
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr2 = listener.local_addr().unwrap();
    let (tx2, rx2) = oneshot::channel();
    let st2_clone = Arc::clone(&state2);
    tokio::spawn(async move {
        let _ = serve_listener(listener, st2_clone, async move {
            let _ = rx2.await;
        })
        .await;
    });

    let (st, put1) = http_json(
        addr2,
        Method::PUT,
        "/api/v1/maps/office/no_go",
        &[],
        Some(json!({
            "region_id": "ng1",
            "expected_content_epoch": 1,
            "min_x": 1.0, "min_y": 1.0, "min_z": 0.0,
            "max_x": 2.0, "max_y": 2.0, "max_z": 2.0
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(put1["ok"], true);
    assert_eq!(put1["content_epoch"], 2);
    assert_eq!(state2.telemetry.read().map_runtime.active_map_epoch, 2);

    // Stale epoch -> HTTP 409 Conflict (not 400).
    let (st, conflict) = http_json(
        addr2,
        Method::PUT,
        "/api/v1/maps/office/no_go",
        &[],
        Some(json!({
            "region_id": "ng2",
            "expected_content_epoch": 1,
            "min_x": 3.0, "min_y": 3.0, "min_z": 0.0,
            "max_x": 4.0, "max_y": 4.0, "max_z": 2.0
        })),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(conflict["reason_code"], "source_epoch_mismatch");

    // Sequential edit using returned content_epoch=2 succeeds and increments to 3.
    let (st, put2) = http_json(
        addr2,
        Method::PUT,
        "/api/v1/maps/office/no_go",
        &[],
        Some(json!({
            "region_id": "ng2",
            "expected_content_epoch": 2,
            "min_x": 3.0, "min_y": 3.0, "min_z": 0.0,
            "max_x": 4.0, "max_y": 4.0, "max_z": 2.0
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(put2["content_epoch"], 3);

    // DELETE using content_epoch=3 succeeds and returns content_epoch=4.
    let (st, del) = http_json(
        addr2,
        Method::DELETE,
        "/api/v1/maps/office/no_go/ng1?expected_content_epoch=3",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(del["ok"], true);
    assert_eq!(del["content_epoch"], 4);
    assert_eq!(state2.telemetry.read().map_runtime.active_map_epoch, 4);

    let _ = tx2.send(());
}

#[tokio::test]
async fn p1_02_inspection_route_full_persistence_roundtrip() {
    let srv = spawn_server("p1_02_routes", |_, ws| {
        fs::create_dir_all(ws.maps_dir.join("campus")).unwrap();
        fs::write(ws.maps_dir.join("active_map.txt"), "campus\n").unwrap();
    })
    .await;

    let (st, saved) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/routes",
        &[],
        Some(json!({
            "id": "patrol_night",
            "name": "Night Patrol",
            "map_id": "campus",
            "loop_mode": "ping_pong",
            "loop_count": 0,
            "default_speed_mps": 0.75,
            "failure_policy": "skip",
            "points": [
                {"id": "wp1", "x": 1.0, "y": 2.0, "z": 0.4, "dwell_s": 0.0, "pass_through": true},
                {"id": "wp2", "x": 5.0, "y": 2.0, "z": 0.4, "dwell_s": 8.0, "pass_through": false}
            ]
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "save failed: {saved}");
    assert_eq!(saved["route"]["loop_mode"], "ping_pong");
    assert_eq!(saved["route"]["loop_count"], 0);
    assert!((saved["route"]["default_speed_mps"].as_f64().unwrap() - 0.75).abs() < 1e-6);
    assert_eq!(saved["route"]["points"][0]["pass_through"], true);
    assert_eq!(saved["route"]["points"][1]["pass_through"], false);

    let (st, fetched) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/inspection/routes/patrol_night?map_id=campus",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(fetched["route"]["loop_mode"], "ping_pong");
    assert_eq!(fetched["route"]["loop_count"], 0);
    assert!((fetched["route"]["default_speed_mps"].as_f64().unwrap() - 0.75).abs() < 1e-6);
    assert_eq!(fetched["route"]["points"][0]["pass_through"], true);
    assert_eq!(fetched["route"]["points"][1]["pass_through"], false);

    // Invalid loop_mode rejected with 400.
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/inspection/routes",
        &[],
        Some(json!({
            "id": "bad_mode",
            "map_id": "campus",
            "loop_mode": "zigzag",
            "points": [{"id": "wp1", "x": 1.0, "y": 2.0}]
        })),
    )
    .await;
    assert_eq!(st, StatusCode::BAD_REQUEST);
}

#[tokio::test]
async fn p1_10_waypoint_checkpoint_resume_auth_lease_and_disconnect_policies() {
    let srv = spawn_server("p1_10_wp", |cfg, ws| {
        cfg.api_key = Some("p1-secret-token".to_owned());
        fs::create_dir_all(ws.maps_dir.join("plant_a")).unwrap();
        fs::write(ws.maps_dir.join("active_map.txt"), "plant_a\n").unwrap();
    })
    .await;

    let auth_hdr = [("x-api-key", "p1-secret-token")];
    let auth_client_a = [("x-api-key", "p1-secret-token"), ("x-client-id", "client-a")];
    let auth_client_b = [("x-api-key", "p1-secret-token"), ("x-client-id", "client-b")];

    // Acquire lease for client-a.
    let (st, lease) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/lease",
        &auth_hdr,
        Some(json!({"action": "acquire", "client_id": "client-a", "ttl": 60})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "lease={lease}");

    // Seed robot home pose.
    {
        let mut tel = srv.state.telemetry.write();
        tel.odom.x = 1.5;
        tel.odom.y = -2.0;
        tel.odom.z = 0.4;
        tel.odom.yaw = 0.3;
    }

    // Start 3-waypoint loop mission with disconnect_policy="pause".
    let (st, started) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/waypoints",
        &auth_client_a,
        Some(json!({
            "task_id": "patrol-cp-1",
            "loop_mode": "loop",
            "loop_count": 3,
            "disconnect_policy": "pause",
            "waypoints": [
                {"id": "w1", "x": 2.0, "y": 0.0, "z": 0.4},
                {"id": "w2", "x": 4.0, "y": 1.0, "z": 0.4},
                {"id": "w3", "x": 6.0, "y": 2.0, "z": 0.4, "dwell_s": 5.0}
            ]
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "started={started}");
    assert_eq!(started["disconnect_policy"], "pause");

    // Advance current_index to 1 via skip -> checkpoint on disk must reflect index=1.
    let (st, skipped) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/waypoints/skip",
        &auth_client_a,
        Some(json!({"reason": "advance_test"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "skipped={skipped}");
    assert_eq!(skipped["current_index"], 1);

    // Verify GET checkpoint requires API key (401 without, 200 with).
    let (st_unauth, _) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/navigation/waypoints/checkpoint",
        &[],
        None,
    )
    .await;
    assert_eq!(st_unauth, StatusCode::UNAUTHORIZED);

    let (st, cp_res) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/navigation/waypoints/checkpoint",
        &auth_hdr,
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(cp_res["available"], true);
    assert_eq!(cp_res["resumable"], true);
    assert_eq!(cp_res["checkpoint"]["task_id"], "patrol-cp-1");
    assert_eq!(cp_res["checkpoint"]["map_name"], "plant_a");
    assert_eq!(cp_res["checkpoint"]["current_index"], 1);
    assert_eq!(cp_res["checkpoint"]["loop_mode"], "loop");
    assert_eq!(cp_res["checkpoint"]["paused"], false);

    // Simulate lease timeout -> disconnect_policy="pause" must pause mission & update checkpoint!
    {
        let past = std::time::Instant::now() - Duration::from_secs(1);
        if let Some(l) = srv.state.control_lease.write().as_mut() {
            l.expires_at = past;
        }
    }
    let action = srv
        .state
        .evaluate_waypoint_disconnect_policy(std::time::Instant::now())
        .expect("pause disconnect action expected");
    assert!(matches!(
        action,
        lingtu_gateway::state::WaypointDisconnectAction::Pause { .. }
    ));
    assert!(srv.state.apply_waypoint_disconnect_action(action).unwrap());

    let (st, cp_paused) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/navigation/waypoints/checkpoint",
        &auth_hdr,
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(cp_paused["checkpoint"]["paused"], true);

    // Re-acquire lease for client-a, then test resume-checkpoint auth & lease enforcement.
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/lease",
        &auth_hdr,
        Some(json!({"action": "acquire", "client_id": "client-a", "ttl": 60})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    // Wrong client without lease -> 403.
    let (st_forbidden, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/waypoints/resume-checkpoint",
        &auth_client_b,
        Some(json!({})),
    )
    .await;
    assert_eq!(st_forbidden, StatusCode::FORBIDDEN);

    // Valid lease holder resumes from checkpoint at current_index=1!
    let (st, resumed) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/waypoints/resume-checkpoint",
        &auth_client_a,
        Some(json!({"disconnect_policy": "return_home", "disconnect_timeout_s": 0.05})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "resumed={resumed}");
    assert_eq!(resumed["resumed_from_checkpoint"], true);
    assert_eq!(resumed["current_index"], 1);
    assert_eq!(resumed["disconnect_policy"], "return_home");

    // Simulate heartbeat timeout for disconnect_policy="return_home" -> triggers return-home leg!
    let future_now = std::time::Instant::now() + Duration::from_millis(120);
    let rth_action = srv
        .state
        .evaluate_waypoint_disconnect_policy(future_now)
        .expect("return_home disconnect action expected");
    match &rth_action {
        lingtu_gateway::state::WaypointDisconnectAction::ReturnHome { home_xyz, .. } => {
            assert!((home_xyz[0] - 1.5).abs() < 1e-6);
            assert!((home_xyz[1] + 2.0).abs() < 1e-6);
        }
        other => panic!("expected ReturnHome, got {other:?}"),
    }
    assert!(srv.state.apply_waypoint_disconnect_action(rth_action).unwrap());
    let (st, wp_now) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/navigation/waypoints",
        &auth_hdr,
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(wp_now["mission"]["returning_home"], true);
    assert_eq!(wp_now["mission"]["reason"], "client_disconnect_return_home");

    // Default disconnect_policy="continue" never triggers pause/return_home on timeout.
    let (st, cont_start) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/waypoints",
        &auth_client_a,
        Some(json!({
            "task_id": "patrol-continue",
            "disconnect_policy": "continue",
            "disconnect_timeout_s": 0.05,
            "waypoints": [{"id": "w1", "x": 3.0, "y": 0.0}]
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "cont={cont_start}");
    let cont_action = srv
        .state
        .evaluate_waypoint_disconnect_policy(std::time::Instant::now() + Duration::from_secs(5));
    assert!(
        cont_action.is_none(),
        "continue policy must not interrupt mission on disconnect"
    );
}

#[tokio::test]
async fn safety_bleeding_fixes_p1_05_p1_10_p1_11() {
    // 1. P1-11 offline delete_map fallback must reject deleting active_map with 409 map_active.
    let srv = spawn_server("safety_p1_offline", |_, ws| {
        let dir_a = ws.maps_dir.join("active_site");
        let dir_b = ws.maps_dir.join("other_site");
        fs::create_dir_all(&dir_a).unwrap();
        fs::create_dir_all(&dir_b).unwrap();
        fs::write(dir_a.join("map.pcd"), "VERSION 0.7\n").unwrap();
        fs::write(dir_b.join("map.pcd"), "VERSION 0.7\n").unwrap();
        fs::write(ws.maps_dir.join("active_map.txt"), "active_site\n").unwrap();
    })
    .await;

    let (st, del_active) = http_json(
        srv.addr,
        Method::DELETE,
        "/api/v1/maps/active_site",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT, "body={del_active}");
    assert_eq!(del_active["error"], "map_active");
    assert!(srv._workspace.maps_dir.join("active_site").is_dir());

    // 2. P1-10 resolved_odom_pose transforms odom-frame pose with map_odom_tf for
    //    put_location(use_current_pose=true), resolve_goal_z, and agent robot_status.
    {
        let mut tel = srv.state.telemetry.write();
        tel.odom.x = 1.0;
        tel.odom.y = 2.0;
        tel.odom.z = 0.25;
        tel.odom.yaw = 0.0;
        tel.odom.frame_id = "odom".to_owned();
        tel.odom.updated_at = Some(std::time::Instant::now());
        tel.localization.map_odom_tf = Some(json!({
            "tx": 10.0,
            "ty": 20.0,
            "tz": 3.5,
            "qx": 0.0,
            "qy": 0.0,
            "qz": 0.0,
            "qw": 1.0,
        }));
    }
    let (st, loc_resp) = http_json(
        srv.addr,
        Method::PUT,
        "/api/v1/locations/lobby",
        &[],
        Some(json!({"use_current_pose": true})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "loc={loc_resp}");
    assert!((loc_resp["location"]["x"].as_f64().unwrap() - 11.0).abs() < 1e-6);
    assert!((loc_resp["location"]["y"].as_f64().unwrap() - 22.0).abs() < 1e-6);
    assert!((loc_resp["location"]["z"].as_f64().unwrap() - 3.75).abs() < 1e-6);

    let (st, goal_resp) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/navigation/goal",
        &[],
        Some(json!({"x": 12.0, "y": 23.0})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "goal={goal_resp}");
    assert!((goal_resp["goal"]["z"].as_f64().unwrap() - 3.75).abs() < 1e-6);

    // 3. Motion-start follow and maps write/delete routes enforce control lease, while
    //    stop/cancel and localization recovery routes stay unblocked.
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/lease",
        &[],
        Some(json!({"action": "acquire", "client_id": "owner-a", "ttl": 60})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let intruder = [("x-client-id", "intruder-b")];

    for (method, path, body) in [
        (Method::POST, "/api/v1/visual_servo", Some(json!({"mode": "find", "target": "person"}))),
        (Method::POST, "/api/v1/follow/ft-1/confirm", Some(json!({"target_id": "t1"}))),
        (Method::POST, "/api/v1/maps/other_site/rename", Some(json!({"new_name": "renamed"}))),
        (Method::DELETE, "/api/v1/maps/other_site", None),
        (Method::PUT, "/api/v1/maps/other_site/no_go", Some(json!({"region_id": "r1", "min": [0,0,0], "max": [1,1,1]}))),
        (Method::DELETE, "/api/v1/maps/other_site/no_go/r1", None),
    ] {
        let (st, resp) = http_json(srv.addr, method.clone(), path, &intruder, body).await;
        assert_eq!(st, StatusCode::FORBIDDEN, "{method} {path} must reject non-lease holder: {resp}");
        assert_eq!(resp["error"], "control_lease");
    }
    for (method, path, body) in [
        (Method::POST, "/api/v1/follow/stop_active", Some(json!({}))),
        (Method::POST, "/api/v1/follow/ft-1/cancel", Some(json!({}))),
        (Method::POST, "/api/v1/localization/relocalize", Some(json!({"mode": "global"}))),
    ] {
        let (st, resp) = http_json(srv.addr, method.clone(), path, &intruder, body).await;
        assert_ne!(st, StatusCode::FORBIDDEN, "{method} {path} must not be blocked by lease: {resp}");
    }

    // 4. P1-05 live PUT /no_go forwards polygon and derived AABB + finite Z bounds.
    let live_backend = ConfigurableTestBackend::new(true);
    let (live_addr, _live_state, _live_ws, live_tx) =
        spawn_custom_server("safety_p1_nogo_poly", live_backend.clone()).await;
    *live_backend.mapd_result.lock().unwrap() = Ok(Some(json!({
        "success": true,
        "map_id": "hall",
        "content_epoch": 5,
    })));
    let (st, poly_resp) = http_json(
        live_addr,
        Method::PUT,
        "/api/v1/maps/hall/no_go",
        &[],
        Some(json!({
            "expected_content_epoch": 4,
            "region_id": "l-poly",
            "min_z": 2.5,
            "max_z": 5.0,
            "polygon": [[0.0, 0.0], [4.0, 0.0], [4.0, 1.0], [1.0, 1.0], [1.0, 4.0], [0.0, 4.0]]
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "poly={poly_resp}");
    let queries = live_backend.mapd_queries.lock().unwrap();
    assert_eq!(queries[0]["action"], "set_no_go_region");
    assert_eq!(queries[0]["min_x"], 0.0);
    assert_eq!(queries[0]["max_x"], 4.0);
    assert_eq!(queries[0]["min_z"], 2.5);
    assert_eq!(queries[0]["max_z"], 5.0);
    assert_eq!(queries[0]["polygon"].as_array().unwrap().len(), 6);
    let _ = live_tx.send(());
}

// Verifies gateway_rt <-> navd contracts I1-I6: WS re-CLAIM after estop/mode switch,
// speed_scale reset without double-scaling, validate_plan multi-floor 409, zero unclaimed
// stop samples, unified driver_motion_available predicates, and HTTP zero-motion RELEASE.
#[tokio::test]
async fn navd_gateway_sync_contracts() {
    use lingtu_map_core_rs::common::LtMapPointXyz;
    use lingtu_map_core_rs::pcd::write_binary_xyz_pcd_file;
    use lingtu_zenoh_bus::generated::enums;

    let srv = spawn_server("navd_sync", |cfg, ws| {
        cfg.teleop_deadman_ms = 5_000;
        let map_dir = ws.maps_dir.join("two_floor");
        fs::create_dir_all(&map_dir).unwrap();
        let mut pts = Vec::new();
        for ix in -2..=2 {
            for iy in -2..=2 {
                let x = 2.0 + (ix as f32) * 0.15;
                let y = 2.0 + (iy as f32) * 0.15;
                pts.push(LtMapPointXyz { x, y, z: 0.0 });
                pts.push(LtMapPointXyz { x, y, z: 3.0 });
            }
        }
        write_binary_xyz_pcd_file(&map_dir.join("map.pcd"), &pts).unwrap();
    })
    .await;

    // I1 + I2: WS teleop re-claims after estop/release and mode switch without double-scaling.
    let (mut ws_r, mut ws_w) = ws_connect(srv.addr, "/api/v1/teleop/ws", "").await;
    let _ = ws_r.read_message().await.unwrap().unwrap();
    let count_ws_claims = || {
        srv.mock
            .recorded_operator_controls()
            .into_iter()
            .filter(|(src, act, _)| {
                src.starts_with("web-teleop-") && *act == enums::OperatorMotionAction::CLAIM
            })
            .count()
    };
    assert_eq!(count_ws_claims(), 1);

    let drive = encode_frame(
        OP_TEXT,
        br#"{"vx":0.4,"vy":0.0,"wz":0.0,"deadman":true}"#,
        true,
        Some([1, 2, 3, 4]),
    );
    ws_w.write_all(&drive).await.unwrap();
    let _ = ws_r.read_message().await.unwrap().unwrap();
    assert_eq!(count_ws_claims(), 1);

    // Latch & release E-stop while WS stays open -> next WS frame must re-CLAIM.
    let (st, _) = http_json(srv.addr, Method::POST, "/api/v1/safety/estop", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    let (st, _) =
        http_json(srv.addr, Method::POST, "/api/v1/safety/estop/release", &[], None).await;
    assert_eq!(st, StatusCode::OK);

    ws_w.write_all(&drive).await.unwrap();
    let WsMessage::Text(ack_txt) = ws_r.read_message().await.unwrap().unwrap() else {
        panic!("expected text ack");
    };
    let ack: Value = serde_json::from_str(&ack_txt).unwrap();
    assert_eq!(ack["accepted"], true);
    assert_eq!(count_ws_claims(), 2, "WS teleop must re-CLAIM after E-stop release");

    // Mode switch invalidates navd operator claim -> next WS frame must re-CLAIM.
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "teleop"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    ws_w.write_all(&drive).await.unwrap();
    let _ = ws_r.read_message().await.unwrap().unwrap();
    assert_eq!(count_ws_claims(), 3, "WS teleop must re-CLAIM after mode switch");

    // I2: speed scale does not double-scale WS velocity and resets on max_speed_mps & mode switch.
    let (st, spd) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/commands/speed",
        &[],
        Some(json!({"max_speed_mps": 0.5, "scale": 0.5})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert!((spd["speed_scale"].as_f64().unwrap() - 0.5).abs() < 1e-6);

    ws_w.write_all(&drive).await.unwrap();
    let WsMessage::Text(ack_txt) = ws_r.read_message().await.unwrap().unwrap() else {
        panic!("expected text ack");
    };
    let ack: Value = serde_json::from_str(&ack_txt).unwrap();
    assert!((ack["vx"].as_f64().unwrap() - 0.4).abs() < 1e-6);

    let (st, spd_reset) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/commands/speed",
        &[],
        Some(json!({"max_speed_mps": 0.9})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert!((spd_reset["speed_scale"].as_f64().unwrap() - 1.0).abs() < 1e-6);

    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/commands/speed",
        &[],
        Some(json!({"max_speed_mps": 0.5, "scale": 0.5})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/mode/switch",
        &[],
        Some(json!({"mode": "teleop_avoid"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let (st, safety_after_mode) =
        http_json(srv.addr, Method::GET, "/api/v1/safety", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert!((safety_after_mode["speed_scale"].as_f64().unwrap() - 1.0).abs() < 1e-6);

    drop(ws_w);
    drop(ws_r);

    // I4: estop/stop/mode-switch never publish unclaimed no-op operator samples.
    let (st, _) = http_json(srv.addr, Method::POST, "/api/v1/motion/stop", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert!(
        !srv.mock.recorded_velocities().iter().any(|v| {
            matches!(
                v.source_id.as_str(),
                "gateway-estop" | "gateway-stop" | "gateway-mode-stop"
            )
        }),
        "unclaimed stop samples must not be published"
    );

    // I6: zero-velocity HTTP motion immediately issues RELEASE so peers are not blocked.
    let (st, _) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/commands/motion",
        &[],
        Some(json!({"vx": 0.0, "vy": 0.0, "wz": 0.0})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert!(
        srv.mock.recorded_operator_controls().iter().any(|(src, act, _)| {
            src == "gateway-http-motion" && *act == enums::OperatorMotionAction::RELEASE
        }),
        "zero-velocity HTTP motion must immediately RELEASE"
    );

    // I3: validate_plan resolves omitted Z and returns 409 ambiguous_goal_floor on multi-floor map.
    srv.state.telemetry.write().map_runtime.active_map_id = Some("two_floor".to_owned());
    let (st, ambig) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/two_floor/validate_plan",
        &[],
        Some(json!({"x": 2.0, "y": 2.0})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT, "body={ambig}");
    assert_eq!(ambig["code"], "ambiguous_goal_floor");

    let (st, explicit) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/maps/two_floor/validate_plan",
        &[],
        Some(json!({"x": 2.0, "y": 2.0, "z": 3.45})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "body={explicit}");
    assert_eq!(explicit["feasible"], true);

    // I5: can_move, control_state.motion_ready, and readiness.motion_ready all track driver availability.
    let healthy = msg::DriverControlState {
        connected: true,
        ready: false,
        fsm: "standing".to_owned(),
        motors_enabled: true,
        owner: "none".to_owned(),
        hw_estop_active: false,
        ..Default::default()
    };
    apply_driver_state_to_telemetry(
        &mut srv.state.telemetry.write(),
        healthy.clone(),
        std::time::Instant::now(),
    );
    let (_, safety_ok) = http_json(srv.addr, Method::GET, "/api/v1/safety", &[], None).await;
    let (_, ready_ok) = http_json(srv.addr, Method::GET, "/api/v1/readiness", &[], None).await;
    assert_eq!(safety_ok["can_move"], true, "safety_ok={safety_ok}");
    assert_eq!(safety_ok["control_state"]["motion_ready"], true);
    assert_eq!(ready_ok["motion_ready"], true);

    let cases = [
        msg::DriverControlState { fsm: "grounded".to_owned(), ..healthy.clone() },
        msg::DriverControlState { motors_enabled: false, ..healthy.clone() },
        msg::DriverControlState { hw_estop_active: true, fsm: "damping".to_owned(), ..healthy.clone() },
        msg::DriverControlState { owner: "yunzhuo".to_owned(), ..healthy },
    ];
    for drv in cases {
        apply_driver_state_to_telemetry(
            &mut srv.state.telemetry.write(),
            drv,
            std::time::Instant::now(),
        );
        let (_, safety_blk) = http_json(srv.addr, Method::GET, "/api/v1/safety", &[], None).await;
        let (_, ready_blk) = http_json(srv.addr, Method::GET, "/api/v1/readiness", &[], None).await;
        assert_eq!(safety_blk["can_move"], false);
        assert_eq!(safety_blk["control_state"]["motion_ready"], false);
        assert_eq!(ready_blk["motion_ready"], false);
    }
}

#[tokio::test]
async fn pure_rust_geo_routes_and_navd_waypoint_dispatch() {
    // End-to-end zero-Python verification:
    // PUT/GET /api/v1/geography/map-config -> POST /api/v1/openxnav/start ->
    // native WaypointMissionCommand -> status -> stop -> /_AMapService traversal guard.
    let srv = spawn_server("pure_rust_geo", |_, _| {}).await;
    assert!(srv.state.agent_upstream.is_none(), "must run without Python sidecar");

    // Create active georeferenced map so geo-to-map projection works deterministically.
    let maps_dir = srv.state.config.maps_dir.clone();
    let map_dir = maps_dir.join("campus_geo");
    std::fs::create_dir_all(&map_dir).unwrap();
    std::fs::write(maps_dir.join("active_map.txt"), "campus_geo").unwrap();
    std::fs::write(
        map_dir.join("georef.json"),
        serde_json::to_string_pretty(&json!({
            "schema": "lingtu.map_georef.v1",
            "datum": "WGS84",
            "origin_lat_deg": 31.3025,
            "origin_lon_deg": 121.5092,
            "origin_alt_m": 5.0,
            "t_enu_to_map_m": [0.0, 0.0, 0.0],
            "yaw_enu_to_map_rad": 0.0,
            "locked": true,
            "source": "rtk_fixed"
        }))
        .unwrap(),
    )
    .unwrap();

    // Verify map-config save + masked read using a temp config file.
    let cfg_path = maps_dir.join("amap_test.json");
    std::env::set_var("LINGTU_AMAP_CONFIG", &cfg_path);
    let (st, saved) = http_json(
        srv.addr,
        Method::PUT,
        "/api/v1/geography/map-config",
        &[],
        Some(json!({"key": "js-k", "security_code": "sec-k", "web_key": "web-k"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "saved={saved}");
    assert_eq!(saved["state"], "configured");
    assert_eq!(saved["has_web_key"], true);
    assert!(!saved.to_string().contains("sec-k"));
    assert!(!saved.to_string().contains("web-k"));

    // Dispatch a geographic walking route directly to navd via /api/v1/openxnav/start.
    let (o_lng, o_lat) = lingtu_cloud_ai::geo::wgs84_to_gcj02(121.5092, 31.3025);
    let poly = vec![
        [o_lng, o_lat],
        [o_lng + 0.00025, o_lat],
        [o_lng + 0.00050, o_lat],
        [o_lng + 0.00050, o_lat + 0.00025],
    ];
    let dest = poly.last().copied().unwrap();
    let (st, started) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/openxnav/start",
        &[],
        Some(json!({
            "destination": {
                "name": "大学路咖啡店",
                "longitude": dest[0],
                "latitude": dest[1],
                "datum": "GCJ02"
            },
            "polyline_gcj02": poly
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "started={started}");
    assert_eq!(started["ok"], true);
    assert_eq!(started["running"], true);
    assert_eq!(started["anchor_source"], "rtk_fixed");
    assert!(started["waypoint_count"].as_u64().unwrap_or(0) >= 2);

    // Confirm status reports active mission and stop cancels cleanly.
    let (st, status_on) =
        http_json(srv.addr, Method::GET, "/api/v1/openxnav/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(status_on["running"], true);

    let (st, stopped) =
        http_json(srv.addr, Method::POST, "/api/v1/openxnav/stop", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(stopped["running"], false);

    // Path traversal on /_AMapService must fail with 400.
    let (st, _) = http_json(
        srv.addr,
        Method::GET,
        "/_AMapService/..%2Fetc%2Fpasswd",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::BAD_REQUEST);
    std::env::remove_var("LINGTU_AMAP_CONFIG");
}

#[tokio::test]
async fn pure_rust_conversations_spatial_memory_and_closeup_relocation() {
    use std::sync::atomic::{AtomicUsize, Ordering};

    let planner_calls = Arc::new(AtomicUsize::new(0));
    let planner_calls_bg = Arc::clone(&planner_calls);

    // Mock OpenAI-compatible Gemini endpoint serving both nav planning and vision closeup checks.
    let mock_gemini = Router::new().route(
        "/v1beta/openai/chat/completions",
        post(move |body: Bytes| {
            let calls = Arc::clone(&planner_calls_bg);
            async move {
                let req: Value = serde_json::from_slice(&body).unwrap_or_default();
                // Vision closeup call has no `tools` array; must include both stored reference
                // snapshot and live camera closeup when `site_id` is provided.
                if req.get("tools").is_none() {
                    let img_count = req["messages"][0]["content"]
                        .as_array()
                        .map(|arr| {
                            arr.iter()
                                .filter(|p| p.get("type").and_then(Value::as_str) == Some("image_url"))
                                .count()
                        })
                        .unwrap_or(0);
                    assert_eq!(img_count, 2, "closeup verify must compare reference + live images: {req}");
                    return (
                        StatusCode::OK,
                        [(header::CONTENT_TYPE, "application/json")],
                        json!({
                            "choices": [{
                                "finish_reason": "stop",
                                "message": {
                                    "role": "assistant",
                                    "content": "{\"present\":false,\"matches\":false,\"empty_or_relocated\":true,\"u\":null,\"v\":null,\"summary\":\"原位电钢琴已搬走\"}"
                                }
                            }]
                        })
                        .to_string(),
                    );
                }
                let step = calls.fetch_add(1, Ordering::SeqCst);
                let resp = match step {
                    // Turn 1 step 1: approach & remember digital piano at 2.6 m.
                    0 => json!({
                        "choices": [{
                            "finish_reason": "tool_calls",
                            "message": {
                                "role": "assistant",
                                "content": "",
                                "tool_calls": [{
                                    "id": "tc1",
                                    "type": "function",
                                    "function": {
                                        "name": "approach_target",
                                        "arguments": "{\"u\":0.5,\"v\":0.5,\"label\":\"电钢琴\",\"description\":\"大厅墙边黑色电钢琴\"}"
                                    }
                                }]
                            }
                        }]
                    }),
                    // Turn 1 step 2: finish Turn 1.
                    1 => json!({
                        "choices": [{
                            "finish_reason": "stop",
                            "message": {"role": "assistant", "content": "已记录电钢琴位置并开始贴近。"}
                        }]
                    }),
                    // Turn 2 step 1: query_spatial_memory -> verify_target_closeup (auto-retires) -> explore_toward.
                    2 => {
                        // Extract saved site_id from system prompt spatial memory summary.
                        let sys = req["messages"][0]["content"].as_str().unwrap_or("");
                        let sid = sys
                            .split("site-")
                            .nth(1)
                            .and_then(|rest| rest.split('"').next())
                            .map(|tail| format!("site-{tail}"))
                            .unwrap_or_default();
                        json!({
                            "choices": [{
                                "finish_reason": "tool_calls",
                                "message": {
                                    "role": "assistant",
                                    "content": "",
                                    "tool_calls": [
                                        {
                                            "id": "tc2",
                                            "type": "function",
                                            "function": {
                                                "name": "verify_target_closeup",
                                                "arguments": json!({"target": "大厅墙边黑色电钢琴", "site_id": sid}).to_string()
                                            }
                                        },
                                        {
                                            "id": "tc3",
                                            "type": "function",
                                            "function": {
                                                "name": "explore_toward",
                                                "arguments": "{\"x\":7.0,\"y\":1.5,\"ttl_s\":30,\"reason\":\"piano_relocated\"}"
                                            }
                                        }
                                    ]
                                }
                            }]
                        })
                    }
                    _ => json!({
                        "choices": [{
                            "finish_reason": "stop",
                            "message": {"role": "assistant", "content": "原位已空，已自动退休旧记忆并向 (7.0, 1.5) 方向继续探索。"}
                        }]
                    }),
                };
                (
                    StatusCode::OK,
                    [(header::CONTENT_TYPE, "application/json")],
                    resp.to_string(),
                )
            }
        }),
    );

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let cloud_addr = listener.local_addr().unwrap();
    tokio::spawn(async move {
        let _ = axum::serve(listener, mock_gemini).await;
    });

    let srv = spawn_server("rust_conv_spatial", |cfg, _| {
        cfg.agent_upstream = None;
        cfg.cloud_gateway_url = Some(format!("http://{cloud_addr}/v1beta/openai"));
        cfg.cloud_gateway_token = Some("fake-gemini-key".to_owned());
    })
    .await;

    // Seed robot pose, live camera JPEG, and 3D LiDAR target cluster at x = 2.6 m.
    {
        let mut tel = srv.state.telemetry.write();
        tel.odom.x = 0.0;
        tel.odom.y = 0.0;
        tel.odom.z = 0.35;
        tel.odom.yaw = 0.0;
        tel.odom.updated_at = Some(std::time::Instant::now());
        tel.camera.latest_jpeg = Some(Bytes::from_static(b"\xff\xd8\xff\xe0\x00\x10JFIF"));
    }
    let mut pts = Vec::new();
    for iy in -2..=2 {
        for iz in 0..=4 {
            pts.push([2.60_f32, iy as f32 * 0.10, 0.25 + iz as f32 * 0.10]);
        }
    }
    srv.state.ingest_points_pcld_v2(1, "map", &pts, true);

    // 1. Create conversation via native Rust endpoint.
    let (st, created) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/agent/conversations?bot_id=lingtu-default",
        &[],
        Some(json!({})),
    )
    .await;
    assert_eq!(st, StatusCode::CREATED, "created={created}");
    let cid = created["conversation_id"].as_str().unwrap().to_owned();

    // 2. Turn 1: approach & remember digital piano.
    let (st, turn1) = http_json(
        srv.addr,
        Method::POST,
        &format!("/api/v1/agent/conversations/{cid}/messages"),
        &[],
        Some(json!({"message_id": "m1", "text": "去找大厅墙边的黑色电钢琴"})),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED, "turn1={turn1}");
    let t1_id = turn1["turn_id"].as_str().unwrap().to_owned();

    let deadline = std::time::Instant::now() + Duration::from_secs(5);
    loop {
        let (st, snap) = http_json(
            srv.addr,
            Method::GET,
            &format!("/api/v1/agent/conversations/{cid}"),
            &[],
            None,
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        let done = snap["turns"]
            .as_array()
            .unwrap()
            .iter()
            .any(|t| t["turn_id"] == t1_id && t["state"] == "completed");
        if done {
            break;
        }
        assert!(std::time::Instant::now() < deadline, "turn 1 timed out");
        tokio::time::sleep(Duration::from_millis(25)).await;
    }

    // 3. Verify spatial memory REST API & snapshot JPEG.
    let (st, mem) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/spatial-memory?q=%E7%94%B5%E9%92%A2%E7%90%B4",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK, "mem={mem}");
    assert_eq!(mem["count"], 1);
    let site_id = mem["sites"][0]["site"]["site_id"].as_str().unwrap().to_owned();

    let (st, _, jpeg_bytes) = http_req(
        srv.addr,
        Method::GET,
        &format!("/api/v1/spatial-memory/{site_id}/snapshot"),
        &[],
        Bytes::new(),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert!(jpeg_bytes.starts_with(b"\xff\xd8\xff"));

    // 4. Turn 2: dynamic relocation — closeup verify finds spot empty, auto-retires site, and explores!
    let (st, turn2) = http_json(
        srv.addr,
        Method::POST,
        &format!("/api/v1/agent/conversations/{cid}/messages"),
        &[],
        Some(json!({"message_id": "m2", "text": "再去确认一下那台电钢琴还在不在"})),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED, "turn2={turn2}");
    let t2_id = turn2["turn_id"].as_str().unwrap().to_owned();

    let deadline2 = std::time::Instant::now() + Duration::from_secs(5);
    loop {
        let (_, snap) = http_json(
            srv.addr,
            Method::GET,
            &format!("/api/v1/agent/conversations/{cid}"),
            &[],
            None,
        )
        .await;
        let done = snap["turns"]
            .as_array()
            .unwrap()
            .iter()
            .any(|t| t["turn_id"] == t2_id && t["state"] == "completed");
        if done {
            break;
        }
        assert!(std::time::Instant::now() < deadline2, "turn 2 timed out");
        tokio::time::sleep(Duration::from_millis(25)).await;
    }

    // Confirm site was automatically retired from active spatial memory.
    let (st, mem_after) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/spatial-memory?q=%E7%94%B5%E9%92%A2%E7%90%B4",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(mem_after["count"], 0, "relocated site must be retired: {mem_after}");

    // Confirm search & fork & observations endpoints work natively in Rust.
    let (st, search) = http_json(
        srv.addr,
        Method::GET,
        "/api/v1/agent/conversations/search?q=%E7%94%B5%E9%92%A2%E7%90%B4",
        &[],
        None,
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert!(!search["results"].as_array().unwrap().is_empty());

    let (st, forked) = http_json(
        srv.addr,
        Method::POST,
        &format!("/api/v1/agent/conversations/{cid}/fork"),
        &[],
        Some(json!({"message_id": "m1"})),
    )
    .await;
    assert_eq!(st, StatusCode::CREATED);
    assert_ne!(forked["conversation_id"], cid);

    let (st, obs) = http_json(srv.addr, Method::GET, "/api/v1/observations", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(obs["source"], "rust_spatial_memory");
}

// Verify visual_servo.product_session_id matches session.product_session_id,
// bootstrap links advertise follow endpoints, and CLI_USAGE --whep-url default matches GatewayConfig.
#[tokio::test]
async fn follow_session_and_bootstrap_links() {
    let srv = spawn_server("follow_session_parity", |_, _| {}).await;

    let (st, snap) = http_json(srv.addr, Method::GET, "/api/v1/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(
        snap["visual_servo"]["product_session_id"],
        snap["session"]["product_session_id"],
    );
    assert_eq!(
        snap["visual_servo"]["product_session_id"],
        srv.state.product_session_id,
    );
    assert_ne!(
        srv.state.product_session_id, srv.state.session_id,
        "test requires distinct product_session_id and runtime session_id"
    );

    let (st, target) =
        http_json(srv.addr, Method::GET, "/api/v1/visual_servo/target", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(target["product_session_id"], snap["session"]["product_session_id"]);

    let (st, boot) = http_json(srv.addr, Method::GET, "/api/v1/app/bootstrap", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(boot["links"]["visual_servo"], "/api/v1/visual_servo");
    assert_eq!(boot["links"]["follow_stop_active"], "/api/v1/follow/stop_active");

    assert!(lingtu_gateway::CLI_USAGE.contains("http://127.0.0.1:9090"));
}

// Verify confirm 409 carries `"error"` alongside `"reason"`, receipts mirror `"task_id"`,
// and 422 validation rejects observation_sequence==0, target_id on non-follow, and empty find target.
#[tokio::test]
async fn follow_confirm_errors_and_validation() {
    let srv = spawn_server("follow_contract_err", |_, _| {}).await;
    srv.mock.set_stop_confirmed(true);
    srv.state.follow.set_capabilities(true, false, false, false);

    // Non-follow mode with target_id -> 422 with error field.
    let (st, bad_tid) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/visual_servo",
        &[],
        Some(json!({"mode": "find", "target": "person", "target_id": "p_1"})),
    )
    .await;
    assert_eq!(st, StatusCode::UNPROCESSABLE_ENTITY);
    assert_eq!(bad_tid["error"], "target_id_only_allowed_for_follow");

    // Empty target on find -> 422 with error field.
    let (st, empty_find) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/visual_servo",
        &[],
        Some(json!({"mode": "find", "target": "   "})),
    )
    .await;
    assert_eq!(st, StatusCode::UNPROCESSABLE_ENTITY);
    assert_eq!(empty_find["error"], "find_target_required");

    // Start follow with confirmation -> start receipt mirrors task_id.
    let (st, start) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/visual_servo",
        &[],
        Some(json!({
            "mode": "follow",
            "target": "",
            "require_confirmation": true,
            "request_id": "req-err-1"
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(start["accepted"], true);
    let task_id = start["follow_task_id"].as_str().unwrap().to_owned();
    assert_eq!(start["task_id"], task_id);

    // observation_sequence == 0 on confirm -> 422 with error field.
    let conf_path = format!("/api/v1/follow/{task_id}/confirm");
    let (st, bad_seq) = http_json(
        srv.addr,
        Method::POST,
        &conf_path,
        &[],
        Some(json!({
            "follow_task_id": task_id,
            "product_session_id": srv.state.product_session_id,
            "target_id": "p_1",
            "observation_sequence": 0
        })),
    )
    .await;
    assert_eq!(st, StatusCode::UNPROCESSABLE_ENTITY);
    assert_eq!(bad_seq["error"], "invalid_observation_sequence");

    // Populate selection preview, then inject a mode-acquire failure (active save job -> 409).
    let obs = synthetic_follow_obs(&srv.state.product_session_id, 1);
    srv.state.follow.on_observation(obs, None).await;
    let sel_path = format!(
        "/api/v1/follow/{task_id}/selection?product_session_id={}",
        srv.state.product_session_id
    );
    let (st, _) = http_json(srv.addr, Method::GET, &sel_path, &[], None).await;
    assert_eq!(st, StatusCode::OK);

    srv.mock.set_active_save_job(Some("save-busy-1".to_owned()));
    let (st, mode_err) = http_json(
        srv.addr,
        Method::POST,
        &conf_path,
        &[],
        Some(json!({
            "follow_task_id": task_id,
            "product_session_id": srv.state.product_session_id,
            "target_id": "p_1",
            "observation_sequence": 1
        })),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(mode_err["reason"], "map_save_in_progress");
    assert_eq!(mode_err["error"], "map_save_in_progress");
    srv.mock.set_active_save_job(None);

    // E-stop latched on confirm -> 409 includes `"error": "estop_latched"` alongside `"reason"`.
    srv.state.telemetry.write().safety.estop_latched = true;
    let (st, estop_err) = http_json(
        srv.addr,
        Method::POST,
        &conf_path,
        &[],
        Some(json!({
            "follow_task_id": task_id,
            "product_session_id": srv.state.product_session_id,
            "target_id": "p_1",
            "observation_sequence": 1
        })),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(estop_err["reason"], "estop_latched");
    assert_eq!(estop_err["error"], "estop_latched");
    srv.state.telemetry.write().safety.estop_latched = false;

    // Cancel receipt mirrors task_id.
    let cancel_path = format!("/api/v1/follow/{task_id}/cancel");
    let (st, cancel) = http_json(
        srv.addr,
        Method::POST,
        &cancel_path,
        &[],
        Some(json!({"product_session_id": srv.state.product_session_id})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(cancel["accepted"], true);
    assert_eq!(cancel["follow_task_id"], task_id);
    assert_eq!(cancel["task_id"], task_id);
}

// Verify empty target defaults to "person" when require_confirmation=true,
// and descriptive follow without CLIP/VLM selector fails with 409 without switching mode.
#[tokio::test]
async fn follow_default_target_and_selector() {
    let srv = spawn_server("follow_selector_gate", |_, _| {}).await;
    srv.mock.set_stop_confirmed(true);
    srv.state.follow.set_capabilities(true, false, false, false);

    // Descriptive follow without selector -> 409 target_selection_unavailable, stays in teleop_avoid.
    let (st, rejected) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/visual_servo",
        &[],
        Some(json!({
            "mode": "follow",
            "target": "person in red jacket",
            "require_confirmation": false,
            "request_id": "req-nosel-1"
        })),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT);
    assert_eq!(rejected["accepted"], false);
    assert_eq!(rejected["error"], "target_selection_unavailable");
    assert_eq!(rejected["reason"], "target_selection_unavailable");

    let (_, mode_after) = http_json(srv.addr, Method::GET, "/api/v1/mode", &[], None).await;
    assert_eq!(mode_after["mode"], "teleop_avoid");
    assert!(!srv.state.follow.is_active_follow());

    // Empty target with require_confirmation=true defaults to "person" and stays in standby.
    let (st, started) = http_json(
        srv.addr,
        Method::POST,
        "/api/v1/visual_servo",
        &[],
        Some(json!({
            "mode": "follow",
            "target": "",
            "require_confirmation": true,
            "request_id": "req-empty-conf-1"
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(started["accepted"], true);
    assert_eq!(started["confirmation_required"], true);
    assert_eq!(started["task_id"], started["follow_task_id"]);

    let (st, status) = http_json(srv.addr, Method::GET, "/api/v1/follow/status", &[], None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(status["target"], "person");
    let (_, pre_mode) = http_json(srv.addr, Method::GET, "/api/v1/mode", &[], None).await;
    assert_eq!(pre_mode["mode"], "teleop_avoid");
}

// Verify cloud agent `follow_person` tool checks detector_ready, defaults to confirmation_required=true
// for Web FollowSelectionCard parity, and `stop_follow` restores teleop_avoid standby.
#[tokio::test]
async fn agent_follow_person_lifecycle() {
    use axum::http::HeaderName;
    use axum::response::IntoResponse;
    use std::sync::atomic::{AtomicUsize, Ordering};

    let call_idx = Arc::new(AtomicUsize::new(0));
    let call_idx_bg = Arc::clone(&call_idx);

    let mock_cloud = Router::new().route(
        "/voice/v1/chat/completions",
        post(move |body: Bytes| {
            let call_idx = Arc::clone(&call_idx_bg);
            async move {
                let parsed: Value = serde_json::from_slice(&body).unwrap();
                let tools = parsed["tools"].as_array().unwrap();
                assert!(
                    tools.iter().any(|t| t["function"]["name"] == "follow_person"),
                    "tool definitions must expose follow_person"
                );
                let n = call_idx.fetch_add(1, Ordering::SeqCst);
                let resp_body = match n {
                    // Run 1 (detector unready): invoke follow_person
                    0 => r#"{"choices":[{"finish_reason":"tool_calls","message":{"role":"assistant","content":"","tool_calls":[{"id":"f1","type":"function","function":{"name":"follow_person","arguments":"{\"target\":\"穿红衣的人\"}"}}]}}]}"#,
                    1 => r#"{"choices":[{"finish_reason":"stop","message":{"role":"assistant","content":"检测服务未就绪"}}]}"#,
                    // Run 2 (detector ready): invoke follow_person -> confirmation_required=true
                    2 => r#"{"choices":[{"finish_reason":"tool_calls","message":{"role":"assistant","content":"","tool_calls":[{"id":"f2","type":"function","function":{"name":"follow_person","arguments":"{\"description\":\"穿红衣的人\"}"}}]}}]}"#,
                    3 => r#"{"choices":[{"finish_reason":"stop","message":{"role":"assistant","content":"请在画面中确认人员"}}]}"#,
                    // Run 3 (after confirm acquired nav): invoke stop_follow -> restores standby
                    4 => r#"{"choices":[{"finish_reason":"tool_calls","message":{"role":"assistant","content":"","tool_calls":[{"id":"f3","type":"function","function":{"name":"stop_follow","arguments":"{\"reason\":\"user_stopped\"}"}}]}}]}"#,
                    _ => r#"{"choices":[{"finish_reason":"stop","message":{"role":"assistant","content":"已停止跟随"}}]}"#,
                };
                (
                    StatusCode::OK,
                    [
                        (header::CONTENT_TYPE, "application/json"),
                        (HeaderName::from_static("x-doso-provider"), "dashscope"),
                        (HeaderName::from_static("x-doso-model"), "kimi-k3.1-pro"),
                        (HeaderName::from_static("x-doso-route-purpose"), "nav_plan"),
                        (HeaderName::from_static("x-doso-failover"), "false"),
                    ],
                    resp_body,
                )
                    .into_response()
            }
        }),
    );

    let cloud_listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let cloud_addr = cloud_listener.local_addr().unwrap();
    tokio::spawn(async move {
        let _ = axum::serve(cloud_listener, mock_cloud).await;
    });

    let srv = spawn_server("agent_follow_person", |cfg, _| {
        cfg.agent_upstream = None;
        cfg.cloud_gateway_url = Some(format!("http://{cloud_addr}/voice"));
        cfg.cloud_gateway_token = Some("rust-test-token".to_owned());
    })
    .await;
    srv.mock.set_stop_confirmed(true);

    let run_instruction = |addr: SocketAddr, text: &str| {
        let text = text.to_owned();
        async move {
            let (st, sub) = http_json(
                addr,
                Method::POST,
                "/api/v1/instruction",
                &[],
                Some(json!({"text": text})),
            )
            .await;
            assert_eq!(st, StatusCode::OK);
            let run_id = sub["run_id"].as_str().unwrap().to_owned();
            let deadline = std::time::Instant::now() + Duration::from_secs(5);
            loop {
                let (st, run) = http_json(
                    addr,
                    Method::GET,
                    &format!("/api/v1/agent/runs/{run_id}"),
                    &[],
                    None,
                )
                .await;
                assert_eq!(st, StatusCode::OK);
                if run["state"] != "running" {
                    return run;
                }
                assert!(std::time::Instant::now() < deadline, "agent run timed out");
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
        }
    };

    // 1. Detector unready -> follow_person fails with detector_unavailable.
    let run1 = run_instruction(srv.addr, "跟着穿红衣的人").await;
    assert_eq!(run1["state"], "completed");
    assert_eq!(run1["steps"][0]["tool"], "follow_person");
    assert_eq!(run1["steps"][0]["ok"], false);
    assert_eq!(run1["steps"][0]["result"]["error"], "detector_unavailable");

    // 2. Detector ready -> follow_person starts with confirmation_required=true.
    srv.state.follow.set_capabilities(true, false, false, false);
    let run2 = run_instruction(srv.addr, "跟着穿红衣的人").await;
    assert_eq!(run2["state"], "completed");
    let step2 = &run2["steps"][0];
    assert_eq!(step2["tool"], "follow_person");
    assert_eq!(step2["ok"], true);
    assert_eq!(step2["result"]["accepted"], true);
    assert_eq!(step2["result"]["confirmation_required"], true);
    assert_eq!(
        step2["result"]["product_session_id"],
        srv.state.product_session_id
    );
    let task_id = step2["result"]["follow_task_id"]
        .as_str()
        .unwrap()
        .to_owned();
    assert_eq!(step2["result"]["task_id"], task_id);

    // Confirm target -> mode transitions to nav.
    let obs = synthetic_follow_obs(&srv.state.product_session_id, 1);
    srv.state.follow.on_observation(obs, None).await;
    let sel_path = format!(
        "/api/v1/follow/{task_id}/selection?product_session_id={}",
        srv.state.product_session_id
    );
    let (st, _) = http_json(srv.addr, Method::GET, &sel_path, &[], None).await;
    assert_eq!(st, StatusCode::OK);
    let (st, conf) = http_json(
        srv.addr,
        Method::POST,
        &format!("/api/v1/follow/{task_id}/confirm"),
        &[],
        Some(json!({
            "follow_task_id": task_id,
            "product_session_id": srv.state.product_session_id,
            "target_id": "p_1",
            "observation_sequence": 1
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(conf["accepted"], true);
    let (_, nav_mode) = http_json(srv.addr, Method::GET, "/api/v1/mode", &[], None).await;
    assert_eq!(nav_mode["mode"], "nav");

    // 3. Agent stop_follow cancels active follow and restores teleop_avoid standby.
    let run3 = run_instruction(srv.addr, "别跟了").await;
    assert_eq!(run3["state"], "completed");
    assert_eq!(run3["steps"][0]["tool"], "stop_follow");
    assert_eq!(run3["steps"][0]["ok"], true);
    assert_eq!(run3["steps"][0]["result"]["task_id"], task_id);
    assert!(!srv.state.follow.is_active_follow());
    let (_, restored) = http_json(srv.addr, Method::GET, "/api/v1/mode", &[], None).await;
    assert_eq!(restored["mode"], "teleop_avoid");
}
