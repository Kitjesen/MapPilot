//! Integration tests for `lingtu_follow_rt` HTTP vision/VLM clients, FFI guards, and runtime loop.

use std::sync::Arc;
use std::time::Duration;

use axum::extract::State;
use axum::routing::{get, post};
use axum::Router;
use lingtu_follow_core::{
    CameraIntrinsics, DepthBuffer, DepthPixels, Detection2D, FollowConfig, ImageBgr, RobotPose,
};
use lingtu_zenoh_bus::generated::{enums, messages as msg};
use parking_lot::Mutex;
use serde_json::{json, Value};

use crate::backends::{
    AppearanceBackend, BoxFuture, DetectorBackend, MockAppearanceBackend, MockDetectorBackend,
    MockVlmBackend, OpenAiVlmBackend, RemoteVisionBackend, TrtDinoBackend, TrtYoloBackend,
    VlmBackend,
};
use crate::intake::{camera_ray_shift_prior, pose_quat_to_mat4, CameraExtrinsics, RgbDPerceptionPipeline};
use crate::runtime::{FollowRuntime, FollowRuntimeConfig, NoopGoalSink};

#[derive(Default)]
struct MockHttpState {
    requests: Mutex<Vec<Value>>,
}

fn json_ok(value: Value) -> ([(http::HeaderName, &'static str); 1], String) {
    ([(http::header::CONTENT_TYPE, "application/json")], value.to_string())
}

async fn mock_health() -> impl axum::response::IntoResponse {
    json_ok(json!({
        "ready": true,
        "has_dino": true,
        "has_clip": true,
        "has_internal_tracker": true
    }))
}

async fn mock_observe(
    State(st): State<Arc<MockHttpState>>,
    raw: String,
) -> impl axum::response::IntoResponse {
    let body: Value = serde_json::from_str(&raw).unwrap_or(Value::Null);
    st.requests.lock().push(body);
    json_ok(json!({
        "detections": [
            {
                "bbox_xyxy": [260.0, 120.0, 380.0, 420.0],
                "score": 0.91,
                "label": "person",
                "track_id": 7
            }
        ]
    }))
}

async fn mock_embed(
    State(st): State<Arc<MockHttpState>>,
    raw: String,
) -> impl axum::response::IntoResponse {
    let body: Value = serde_json::from_str(&raw).unwrap_or(Value::Null);
    st.requests.lock().push(body.clone());
    let kind = body.get("kind").and_then(Value::as_str).unwrap_or("");
    if kind == "clip_text" {
        return json_ok(json!({"features": [[1.0, 0.0, 0.0, 0.0]]}));
    }
    let count = body
        .get("images")
        .and_then(Value::as_array)
        .map_or(1, |v| v.len());
    let feat = if kind == "dino" {
        vec![0.5_f32; 8]
    } else {
        vec![1.0_f32, 0.0, 0.0, 0.0]
    };
    json_ok(json!({"features": vec![feat; count]}))
}

async fn mock_openai_vlm(raw: String) -> impl axum::response::IntoResponse {
    let content = if raw.contains("Review detector boxes") {
        r#"[{"target_id": "p_7", "kind": "person", "reason": "standing"}]"#
    } else if raw.contains("numbered") {
        "1"
    } else {
        "MATCH"
    };
    json_ok(json!({
        "choices": [
            {
                "message": {
                    "content": content
                }
            }
        ]
    }))
}

async fn mock_sidecar_chat(_raw: String) -> impl axum::response::IntoResponse {
    json_ok(json!({"text": "1"}))
}

fn synthetic_bgr(w: u32, h: u32) -> ImageBgr {
    ImageBgr {
        width: w,
        height: h,
        data: vec![128u8; (w * h * 3) as usize],
    }
}

fn synthetic_depth(w: u32, h: u32, dist_mm: u16) -> DepthBuffer {
    DepthBuffer {
        width: w,
        height: h,
        ts: 10.0,
        scale_m: 0.001,
        range_m: [0.3, 6.0],
        pixels: DepthPixels::U16(vec![dist_mm; (w * h) as usize]),
    }
}

fn pinholes() -> CameraIntrinsics {
    CameraIntrinsics {
        width: 640,
        height: 480,
        fx: 600.0,
        fy: 600.0,
        cx: 320.0,
        cy: 240.0,
        depth_scale: 0.001,
        dist: [0.0; 5],
    }
}

#[test]
fn http_endpoint_ports() {
    use crate::backends::remote_http::HttpEndpoint;

    let default = HttpEndpoint::parse("http://camera.local/v1/").unwrap();
    assert_eq!(default.authority, "camera.local:80");
    assert_eq!(default.join_path("/chat/completions"), "/v1/chat/completions");

    let explicit = HttpEndpoint::parse("http://[::1]:9876/chat?model=local").unwrap();
    assert_eq!(explicit.authority, "[::1]:9876");
    assert!(!explicit.is_https);
    assert_eq!(explicit.join_path(""), "/chat?model=local");
    assert!(HttpEndpoint::parse("http://camera.local:invalid").is_err());
    assert!(HttpEndpoint::parse("ftp://camera.local").is_err());
}

#[test]
fn https_endpoint_ports() {
    use crate::backends::remote_http::HttpEndpoint;

    let moonshot = HttpEndpoint::parse("https://api.moonshot.cn/v1").unwrap();
    assert!(moonshot.is_https);
    assert_eq!(moonshot.authority, "api.moonshot.cn:443");
    assert_eq!(moonshot.join_path("/chat/completions"), "/v1/chat/completions");

    let custom = HttpEndpoint::parse("https://[::1]:8443/v1/chat/completions").unwrap();
    assert!(custom.is_https);
    assert_eq!(custom.authority, "[::1]:8443");
    assert!(HttpEndpoint::parse("wss://api.moonshot.cn").is_err());
}

#[test]
fn yolo_letterbox_uses_height_width_order() {
    use crate::backends::trt_ffi::prepare_yolo_input;

    let w = 640u32;
    let h = 480u32;
    let mut data = vec![0u8; (w * h * 3) as usize];
    // Top row (y = 0) bright blue; bottom row (y = 479) bright red.
    for x in 0..w as usize {
        data[x * 3] = 255;
        let bot = ((h as usize - 1) * (w as usize) + x) * 3;
        data[bot + 2] = 255;
    }
    let bgr = ImageBgr { width: w, height: h, data };
    let (nchw, scale, pad_w, pad_h) = prepare_yolo_input(&bgr).unwrap();
    assert!((scale - 1.0).abs() < 1e-6);
    assert_eq!((pad_w, pad_h), (0, 80));
    let plane = 640 * 640;
    // Pad row y=0..80 uses pad_value=114; top row lands at y=80, bottom row at y=559.
    let pad_expected = 114.0_f32 / 255.0;
    assert!((nchw[0] - pad_expected).abs() < 1e-5);
    assert!((nchw[2 * plane + 80 * 640] - 1.0).abs() < 1e-5);
    assert!((nchw[559 * 640] - 1.0).abs() < 1e-5);
}

// Verify RemoteVisionBackend and OpenAiVlmBackend against mock HTTP/1 servers.
#[tokio::test]
async fn http_vision_and_vlm_roundtrip() {
    let st = Arc::new(MockHttpState::default());
    let app = Router::new()
        .route("/health", get(mock_health))
        .route("/observe", post(mock_observe))
        .route("/embed", post(mock_embed))
        .route("/chat", post(mock_sidecar_chat))
        .route("/v1/chat/completions", post(mock_openai_vlm))
        .with_state(Arc::clone(&st));

    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server = tokio::spawn(async move {
        let _ = axum::serve(listener, app).await;
    });

    let base = format!("http://{addr}");
    let remote = RemoteVisionBackend::new(&base, Duration::from_secs(2)).unwrap();
    let health = remote.probe_health().await.unwrap();
    assert_eq!(health["ready"], true);
    assert!(remote.ready());
    assert!(remote.has_dino());
    assert!(remote.has_clip());

    let bgr = synthetic_bgr(64, 48);
    let dets = remote
        .detect(&bgr, "person", 0.35, 1.0, "cam0", 3)
        .await
        .unwrap();
    assert_eq!(dets.len(), 1);
    assert_eq!(dets[0].track_id, Some(7));

    let dino = remote.encode_dino(std::slice::from_ref(&bgr)).await.unwrap();
    assert_eq!(dino.len(), 1);
    let clip_img = remote
        .encode_clip_images(std::slice::from_ref(&bgr))
        .await
        .unwrap();
    assert_eq!(clip_img[0][0], 1.0);
    let clip_txt = remote
        .encode_clip_text(&["red jacket".to_owned()])
        .await
        .unwrap();
    assert_eq!(clip_txt[0][0], 1.0);

    let vlm_openai =
        OpenAiVlmBackend::new(&base, "gpt-4o-mini", Some("tok".into()), Duration::from_secs(2))
            .unwrap();
    let reply = vlm_openai
        .chat(json!([{"role": "user", "content": "numbered select"}]), 0.1)
        .await
        .unwrap();
    assert_eq!(reply, "1");

    let vlm_sidecar =
        OpenAiVlmBackend::new(&format!("{base}/chat"), "", None, Duration::from_secs(2)).unwrap();
    assert_eq!(
        vlm_sidecar
            .chat(json!([{"role": "user", "content": "hi"}]), 0.1)
            .await
            .unwrap(),
        "1"
    );

    server.abort();
}

// Verify TensorRT FFI loaders reject missing paths or non-Unix platforms cleanly.
#[test]
fn trt_ffi_rejects_missing_paths() {
    assert!(TrtYoloBackend::load("/nonexistent/liblingtu_yolo_trt.so", "/nonexistent/y.engine").is_err());
    assert!(TrtDinoBackend::load("/nonexistent/liblingtu_dino_trt.so", "/nonexistent/d.engine").is_err());
}

fn person_observation(session: &str, sequence: u64) -> lingtu_follow_core::SemanticObservation {
    let ts = sequence as f64;
    lingtu_follow_core::SemanticObservation {
        product_session_id: session.into(),
        sequence,
        source_generation: 1,
        map_id: String::new(),
        content_epoch: 0,
        status: lingtu_follow_core::ObservationStatus::Positive,
        reason: String::new(),
        source_ts: ts,
        robot_pose: Some(RobotPose {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            yaw: 0.0,
            frame_id: "map".into(),
        }),
        map_from_camera: None,
        camera_info: None,
        image: None,
        depth: None,
        detections: vec![lingtu_follow_core::Detection3D {
            id: "p_1".into(),
            label: "person".into(),
            confidence: 0.9,
            bbox_2d: [4.0, 2.0, 16.0, 22.0],
            position: Some([3.0, 0.0, 0.9]),
            dino_feature: None,
            ts,
        }],
    }
}

#[tokio::test]
async fn observation_image_fallback() {
    let rt = FollowRuntime::new(
        FollowRuntimeConfig::default(), None, None, None, Arc::new(NoopGoalSink::default()),
    );
    let session = rt.product_session_id();
    let receipt = rt.start_follow("person", "", "select", "client", true).await;
    let task_id = receipt["follow_task_id"].as_str().unwrap();

    for (seq, embedded_width, expected_width) in [(1, None, 32), (2, Some(48), 48)] {
        let mut obs = person_observation(&session, seq);
        obs.image = embedded_width.map(|w| synthetic_bgr(w, 24));
        rt.on_observation(obs, Some(synthetic_bgr(32, 24))).await;
        let preview = rt.get_follow_selection(task_id, &session, true).await;
        assert_eq!(preview["observation_sequence"], seq);
        assert_eq!(preview["width"], expected_width);
        assert_eq!(preview["candidates"][0]["target_id"], "p_1");
    }
}

#[derive(Default)]
struct FailingGoalSink {
    submitted: Mutex<Vec<String>>,
    cancelled: Mutex<Vec<String>>,
}

impl crate::FollowGoalSink for FailingGoalSink {
    fn dispatch_goal(
        &self,
        _x: f64,
        _y: f64,
        _z: f64,
        _yaw: f64,
        task_id: &str,
        _request_id: &str,
        _session: &str,
    ) -> Result<lingtu_follow_core::GoalAdmissionUpdate, String> {
        self.submitted.lock().push(task_id.to_owned());
        Err("transport disconnected".into())
    }

    fn cancel_goals(&self, ids: &[String], _reason: &str, _session: &str) {
        self.cancelled.lock().extend_from_slice(ids);
    }
}

#[tokio::test]
async fn transport_error_retains_goal() {
    let sink = Arc::new(FailingGoalSink::default());
    let rt = FollowRuntime::new(FollowRuntimeConfig::default(), None, None, None, sink.clone());
    let session = rt.product_session_id();
    rt.on_observation(person_observation(&session, 1), None).await;
    let receipt = rt.start_follow("person", "p_1", "start", "client", false).await;
    let task_id = receipt["follow_task_id"].as_str().unwrap();
    let submitted = sink.submitted.lock().clone();
    assert_eq!(submitted.len(), 1);
    let status = rt.status_json();
    assert_eq!(status["navigation_state"], "unknown");
    assert_eq!(status["navigation_task_id"], submitted[0]);
    assert_eq!(status["navigation_reason"], "transport disconnected");

    let cancelled = rt.cancel_follow_task(task_id, &session, "operator_stop", "stop").await;
    assert_eq!(cancelled["accepted"], true);
    assert_eq!(*sink.cancelled.lock(), submitted);
    assert_eq!(rt.get_follow_task(task_id, &session)["terminal"], false);
}

// Verify FollowRuntime RGB-D intake, confirmation, goal dispatch, VLM review, and E-STOP abort.
#[tokio::test]
async fn runtime_follow_confirm_and_estop() {
    let det = Arc::new(MockDetectorBackend::new(
        true,
        vec![Detection2D {
            bbox: [260.0, 120.0, 380.0, 420.0],
            score: 0.92,
            label: "person".to_owned(),
            class_id: 0,
            track_id: None,
            dino_feature: None,
        }],
    ));
    let app = Arc::new(MockAppearanceBackend::new(true, false));
    let vlm = Arc::new(MockVlmBackend::new(
        true,
        r#"[{"target_id":"p_1","kind":"person","reason":"standing"}]"#,
    ));
    let sink = Arc::new(NoopGoalSink::default());

    let cfg = FollowRuntimeConfig {
        follow: FollowConfig {
            product_session_id: "sess-rt".to_owned(),
            ..Default::default()
        },
        ..Default::default()
    };

    let rt = FollowRuntime::new(cfg, Some(det.clone()), Some(app.clone()), Some(vlm.clone()), sink.clone());
    rt.set_runtime_handle(tokio::runtime::Handle::current());

    let start = rt
        .start_follow("person", "", "req-1", "cli", true)
        .await;
    assert_eq!(start["accepted"], true);
    assert_eq!(start["confirmation_required"], true);
    let task_id = start["follow_task_id"].as_str().unwrap().to_owned();

    let mut pipe = RgbDPerceptionPipeline::new(CameraExtrinsics::default(), "sess-rt", Some(pinholes()));
    let bgr = synthetic_bgr(640, 480);
    let depth = synthetic_depth(640, 480, 3000);
    let pose = RobotPose {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        yaw: 0.0,
        frame_id: "map".to_owned(),
    };
    let det_dyn: Arc<dyn DetectorBackend> = det;
    let app_dyn: Arc<dyn AppearanceBackend> = app;
    let obs = pipe
        .process_frame(
            bgr.clone(),
            Some(depth),
            Some(pinholes()),
            Some(pose),
            1,
            10.0,
            "person",
            0.35,
            Some(&det_dyn),
            Some(&app_dyn),
        )
        .await;
    assert_eq!(obs.detections.len(), 1);
    assert!(obs.detections[0].position.is_some());
    rt.on_observation(obs, Some(bgr)).await;

    let mut sel = rt.get_follow_selection(&task_id, "sess-rt", false).await;
    for _ in 0..20 {
        if sel["review_state"] == "ready" {
            break;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
        sel = rt.get_follow_selection(&task_id, "sess-rt", false).await;
    }
    assert_eq!(sel["review_state"], "ready");
    assert_eq!(sel["observation_sequence"], 1);
    assert_eq!(sel["candidates"].as_array().unwrap().len(), 1);
    let tid = sel["candidates"][0]["target_id"].as_str().unwrap().to_owned();

    let conf = rt
        .confirm_follow_target(&task_id, "sess-rt", &tid, 1, "req-2")
        .await;
    assert_eq!(conf["accepted"], true, "unexpected confirm reply: {conf}");
    assert!(!sink.recorded_goals().is_empty());

    let goal_id = sink.recorded_goals()[0].0.clone();

    // Simulate E-STOP via NavigationState telemetry, then navd CANCELLED goal ack.
    let nav = msg::NavigationState {
        authority: "estop".to_owned(),
        hold_reason: "estop_active".to_owned(),
        control_mode: enums::NavigationControlMode::TELEOP_AVOID,
        ..Default::default()
    };
    rt.on_navigation_state_sync(&nav);
    tokio::time::sleep(Duration::from_millis(20)).await;
    assert!(!sink.recorded_cancels().is_empty());

    let goal_st = msg::NavigationGoalStatus {
        task_id: goal_id,
        state: enums::NavigationGoalState::CANCELLED,
        reason: "estop_active".to_owned(),
        ..Default::default()
    };
    rt.on_navigation_goal_status_sync(&goal_st);
    tokio::time::sleep(Duration::from_millis(20)).await;
    assert!(!rt.is_active_follow());
    assert!(!sink.recorded_terminated().is_empty());
}

#[test]
fn padded_color_rows() {
    use crate::intake::live::next_color;
    use lingtu_camera_rt::shm::ColorFrame;

    let pixels = [1, 2, 3, 4, 5, 6, 99, 99, 7, 8, 9, 10, 11, 12, 99, 99];
    for (encoding, expected) in [
        ("bgr8", [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]),
        ("rgb8", [3, 2, 1, 6, 5, 4, 9, 8, 7, 12, 11, 10]),
    ] {
        let dds = msg::Image {
            width: 2,
            height: 2,
            step: 8,
            encoding: encoding.into(),
            data: pixels.to_vec(),
            ..Default::default()
        };
        let (bgr, _, _) = next_color(&ColorFrame::default(), false, 10, || Some(dds)).unwrap();
        assert_eq!(bgr.data, expected);
        let shm = ColorFrame {
            width: 2,
            height: 2,
            stride: 8,
            timestamp_ns: 10,
            encoding: encoding.into(),
            payload: pixels.to_vec(),
            ..Default::default()
        };
        let (bgr, _, _) = next_color(&shm, true, 10, || None).unwrap();
        assert_eq!(bgr.data, expected);
    }
}

#[test]
fn unchanged_shm_keeps_generation() {
    use crate::intake::live::next_color;
    use lingtu_camera_rt::shm::ColorFrame;

    let stamp = 10_000_000_000;
    let shm = ColorFrame {
        width: 1,
        height: 1,
        stride: 3,
        encoding: "bgr8".into(),
        payload: vec![1; 3],
        source_generation: 42,
        timestamp_ns: stamp,
        ..Default::default()
    };
    let dds = || Some(msg::Image {
        width: 1,
        height: 1,
        step: 3,
        encoding: "bgr8".into(),
        data: vec![2; 3],
        ..Default::default()
    });

    assert_eq!(next_color(&shm, true, stamp, dds).unwrap().1, 42);
    assert!(next_color(&shm, false, stamp + 20_000_000, dds).is_none());
    assert_eq!(next_color(&shm, false, stamp + 2_000_000_001, dds).unwrap().1, 0);
}

#[test]
fn padded_depth_rows() {
    use crate::intake::live::image_msg_to_depth;

    let mut msg = msg::Image {
        width: 2,
        height: 2,
        step: 6,
        encoding: "16UC1".into(),
        data: vec![1, 0, 2, 0, 99, 99, 3, 0, 4, 0, 99, 99],
        ..Default::default()
    };
    let depth = image_msg_to_depth(&msg, 0.002).unwrap();
    assert_eq!(depth.pixels, DepthPixels::U16(vec![1, 2, 3, 4]));
    assert_eq!(depth.scale_m, 0.002);

    msg.encoding = "32FC1".into();
    msg.step = 12;
    msg.data = [1.5_f32, 2.5, 99.0, 3.5, 4.5, 99.0]
        .into_iter().flat_map(f32::to_le_bytes).collect();
    let depth = image_msg_to_depth(&msg, 0.002).unwrap();
    assert_eq!(depth.pixels, DepthPixels::F32(vec![1.5, 2.5, 3.5, 4.5]));
    assert_eq!(depth.scale_m, 1.0);
    msg.data.truncate(19);
    assert!(image_msg_to_depth(&msg, 0.002).is_none());
}

#[test]
fn depth_ring_unaligned_slots() {
    use crate::depth_shm::ring::DepthRing;
    use lingtu_camera_rt::shm::{ring_byte_size, FrameMetadata, RingWriterCore, StreamKind};

    #[repr(align(64))]
    struct Region([u8; 640]);

    // The 17-byte capacity puts slot 2's guards one byte past an aligned address.
    let mut region = Region([0; 640]);
    let len = ring_byte_size(2, 17).unwrap();
    let base = region.0[..len].as_mut_ptr();
    let mut writer = unsafe { RingWriterCore::init(base, len, 2, 17, 41) }.unwrap();
    let mut reader = DepthRing::default();
    for n in [1u8, 2] {
        let frame = FrameMetadata {
            width: 2, height: 2, stride: 6, encoding: "16UC1", stream_kind: StreamKind::Depth,
            timestamp_ns: u64::from(n) * 1_000_000_000, depth_scale: 0.002,
            ..Default::default()
        };
        let payload = [n, 0, 2, 0, 99, 99, 3, 0, 4, 0, 99, 99];
        unsafe { writer.publish(base, &frame, &payload) }.unwrap();
        let sample = unsafe { reader.read_latest(base, len, frame.timestamp_ns, 100) }.unwrap();
        assert_eq!((sample.source_generation, sample.sequence), (41, u64::from(n)));
        assert_eq!(sample.buffer.pixels, DepthPixels::U16(vec![u16::from(n), 2, 3, 4]));
        assert_eq!(sample.buffer.scale_m, 0.002);
        assert!(unsafe { reader.read_latest(base, len, frame.timestamp_ns + 1, 100) }.is_none());
    }

    let mut late_reader = DepthRing::default();
    assert!(unsafe { late_reader.read_latest(base, len, 2_000_000_101, 100) }.is_none());
}

#[cfg(target_os = "linux")]
#[test]
fn shm_depth_stride() {
    use crate::depth_shm::DepthShmReader;
    use lingtu_camera_rt::shm::{FrameMetadata, FrameWriter, StreamKind, WriterConfig};

    let name = format!("/lingtu-follow-depth-test-{}", std::process::id());
    let mut writer = FrameWriter::open(WriterConfig {
        name: name.clone(),
        slot_capacity: 64,
        unlink_on_destroy: true,
        ..Default::default()
    }).unwrap();
    let frame = FrameMetadata {
        width: 2,
        height: 2,
        stride: 6,
        encoding: "16UC1",
        stream_kind: StreamKind::Depth,
        timestamp_ns: 1_000_000_000,
        depth_scale: 0.002,
        ..Default::default()
    };
    writer.publish(&frame, &[1, 0, 2, 0, 99, 99, 3, 0, 4, 0, 99, 99]).unwrap();
    let mut reader = DepthShmReader::new(&name).unwrap();
    let sample = reader.read_latest(frame.timestamp_ns, 100).unwrap();
    assert_eq!(sample.buffer.pixels, DepthPixels::U16(vec![1, 2, 3, 4]));
    assert_eq!(sample.buffer.scale_m, 0.002);
}

// Verify full-attitude yaw/pitch ray-shift signs and map-frame purity under stale/missing sensors.
#[tokio::test]
async fn ray_shift_yaw_and_pitch_signs() {
    let ext = CameraExtrinsics::default().to_mat4();
    let k = pinholes();
    let mul4 = |a: [[f64; 4]; 4], b: [[f64; 4]; 4]| -> [[f64; 4]; 4] {
        let mut out = [[0.0; 4]; 4];
        for r in 0..4 {
            for c in 0..4 {
                out[r][c] = (0..4).map(|idx| a[r][idx] * b[idx][c]).sum();
            }
        }
        out
    };

    let m_base = mul4(pose_quat_to_mat4(0.0, 0.0, 0.0, [0.0, 0.0, 0.0, 1.0]), ext);
    // Yaw left +0.1 rad -> stationary front background shifts right (+dx > 0).
    let half = 0.05_f64;
    let m_yaw = mul4(pose_quat_to_mat4(0.0, 0.0, 0.0, [0.0, 0.0, half.sin(), half.cos()]), ext);
    let yaw_shift = camera_ray_shift_prior(&m_base, &m_yaw, &k).unwrap();
    assert!(yaw_shift[0] > 50.0 && yaw_shift[1].abs() < 1.0, "yaw_shift={yaw_shift:?}");

    // Nose-up pitch (negative Y-axis Euler in ROS ENU) -> background shifts downward (+dy > 0).
    let m_pitch_up = mul4(pose_quat_to_mat4(0.0, 0.0, 0.0, [0.0, (-half).sin(), 0.0, half.cos()]), ext);
    let pitch_shift = camera_ray_shift_prior(&m_base, &m_pitch_up, &k).unwrap();
    assert!(pitch_shift[1] > 50.0 && pitch_shift[0].abs() < 1.0, "pitch_shift={pitch_shift:?}");

    // Missing pose and stale depth must yield position=None (no camera-frame coordinate leak).
    let det = Arc::new(MockDetectorBackend::new(
        true,
        vec![Detection2D {
            bbox: [260.0, 120.0, 380.0, 420.0],
            score: 0.9,
            label: "person".to_owned(),
            class_id: 0,
            track_id: None,
            dino_feature: None,
        }],
    ));
    let det_dyn: Arc<dyn DetectorBackend> = det;
    let mut pipe = RgbDPerceptionPipeline::new(CameraExtrinsics::default(), "sess-p", Some(k.clone()));
    let bgr = synthetic_bgr(640, 480);
    let mut depth = synthetic_depth(640, 480, 3000);
    let obs_no_pose = pipe
        .process_frame_with_attitude(
            bgr.clone(),
            Some(depth.clone()),
            Some(k.clone()),
            None,
            None,
            None,
            1,
            10.0,
            "person",
            0.35,
            Some(&det_dyn),
            None,
        )
        .await;
    assert!(obs_no_pose.detections[0].position.is_none());

    depth.ts = 10.50; // > 0.10 s skew vs source_ts = 10.10
    let obs_stale_depth = pipe
        .process_frame_with_attitude(
            bgr,
            Some(depth),
            Some(k),
            Some(RobotPose { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, frame_id: "map".into() }),
            Some([0.0, 0.0, 0.0, 1.0]),
            Some(10.10),
            1,
            10.10,
            "person",
            0.35,
            Some(&det_dyn),
            None,
        )
        .await;
    assert!(obs_stale_depth.detections[0].position.is_none());
}

#[derive(Default)]
struct DelayedChat {
    completed: std::sync::atomic::AtomicUsize,
}

impl VlmBackend for DelayedChat {
    fn is_available(&self) -> bool {
        true
    }

    fn chat<'a>(&'a self, _messages: Value, _temperature: f64) -> BoxFuture<'a, Result<String, String>> {
        Box::pin(async {
            tokio::time::sleep(Duration::from_millis(200)).await;
            self.completed.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            Ok("1".to_owned())
        })
    }
}

#[tokio::test]
async fn queued_vlm_deadlines() {
    use lingtu_follow_core::FollowAction;
    use std::sync::atomic::Ordering;

    let vlm = Arc::new(DelayedChat::default());
    let rt = FollowRuntime::new(
        FollowRuntimeConfig::default(), None, None, Some(vlm.clone()),
        Arc::new(NoopGoalSink::default()),
    );
    let review = |budget_s| FollowAction::RunCandidateReview {
        generation: 1,
        follow_task_id: "follow".into(),
        observation_sequence: 1,
        image_data_url: String::new(),
        candidates: vec![],
        budget_s,
    };
    let select = FollowAction::RunVlmSelect {
        generation: 1,
        description: "person".into(),
        crops: vec![synthetic_bgr(8, 8)],
        candidates: vec![],
        clip_scores: vec![],
        reference_crop: None,
        budget_s: 0.30,
    };

    for queued in [select, review(0.30)] {
        let before = vlm.completed.load(Ordering::Relaxed);
        // The first review uses 200 ms of the queued action's 300 ms budget.
        tokio::join!(biased; rt.run_vlm_action(review(2.0)), rt.run_vlm_action(queued));
        assert_eq!(vlm.completed.load(Ordering::Relaxed), before + 1);
    }
}

struct HangingVlmBackend;

impl VlmBackend for HangingVlmBackend {
    fn is_available(&self) -> bool {
        true
    }

    fn chat<'a>(&'a self, _messages: Value, _temperature: f64) -> BoxFuture<'a, Result<String, String>> {
        Box::pin(async move {
            tokio::time::sleep(Duration::from_millis(600)).await;
            Ok("MATCH".to_owned())
        })
    }
}

// Verify FollowRuntime enforces VLM timeout budget and clears VerifyFlight without OTHER backoff.
#[tokio::test]
async fn runtime_vlm_timeout_no_other() {
    let det = Arc::new(MockDetectorBackend::new(
        true,
        vec![Detection2D {
            bbox: [260.0, 120.0, 380.0, 420.0],
            score: 0.92,
            label: "person".to_owned(),
            class_id: 0,
            track_id: None,
            dino_feature: None,
        }],
    ));
    let app = Arc::new(MockAppearanceBackend::new(true, false));
    let vlm: Arc<dyn VlmBackend> = Arc::new(HangingVlmBackend);
    let sink = Arc::new(NoopGoalSink::default());

    let mut cfg = FollowRuntimeConfig::default();
    cfg.follow.product_session_id = "sess-to".into();
    cfg.follow.vlm_verify_timeout_s = 0.10;
    cfg.follow.vlm_min_interval_s = 0.05;
    let rt = FollowRuntime::new(cfg, Some(det), Some(app), Some(vlm), sink);
    rt.set_runtime_handle(tokio::runtime::Handle::current());

    let mut d_ref = vec![0.0_f32; 384];
    d_ref[0] = 1.0;
    let mut d_yel = vec![0.0_f32; 384];
    d_yel[0] = 0.55;
    d_yel[5] = (1.0 - 0.55 * 0.55_f32).sqrt();

    let obs_init = lingtu_follow_core::SemanticObservation {
        product_session_id: "sess-to".into(),
        sequence: 1,
        source_generation: 1,
        map_id: String::new(),
        content_epoch: 0,
        status: lingtu_follow_core::ObservationStatus::Positive,
        reason: String::new(),
        source_ts: 10.0,
        robot_pose: Some(RobotPose { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, frame_id: "map".into() }),
        map_from_camera: None,
        camera_info: Some(pinholes()),
        image: Some(synthetic_bgr(640, 480)),
        depth: None,
        detections: vec![lingtu_follow_core::Detection3D {
            id: "p_1".into(),
            label: "person".into(),
            confidence: 0.9,
            bbox_2d: [260.0, 120.0, 380.0, 420.0],
            position: Some([2.5, 0.0, 0.9]),
            dino_feature: Some(d_ref),
            ts: 10.0,
        }],
    };
    rt.on_observation(obs_init, None).await;
    let start = rt.start_follow("person", "p_1", "req-to", "cli", false).await;
    assert_eq!(start["accepted"], true);

    for i in 1..=4u64 {
        let ts = 10.0 + (i as f64) * 0.1;
        let obs = lingtu_follow_core::SemanticObservation {
            product_session_id: "sess-to".into(),
            sequence: i + 1,
            source_generation: 1,
            map_id: String::new(),
            content_epoch: 0,
            status: lingtu_follow_core::ObservationStatus::Positive,
            reason: String::new(),
            source_ts: ts,
            robot_pose: Some(RobotPose { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, frame_id: "map".into() }),
            map_from_camera: None,
            camera_info: Some(pinholes()),
            image: Some(synthetic_bgr(640, 480)),
            depth: None,
            detections: vec![lingtu_follow_core::Detection3D {
                id: "p_2".into(),
                label: "person".into(),
                confidence: 0.9,
                bbox_2d: [260.0, 120.0, 380.0, 420.0],
                position: Some([2.6, 0.0, 0.9]),
                dino_feature: Some(d_yel.clone()),
                ts,
            }],
        };
        rt.on_observation(obs, None).await;
    }

    assert_eq!(rt.status_json()["verify_in_flight"], true);
    tokio::time::sleep(Duration::from_millis(180)).await;
    let st = rt.status_json();
    assert_eq!(st["verify_in_flight"], false);
    assert!(st["person"]["identity_retry_until"].as_object().unwrap().is_empty());
}

#[tokio::test]
async fn remote_vision_health_nested_models() {
    let app = Router::new().route(
        "/health",
        get(|| async {
            json_ok(json!({
                "ready": true,
                "models": {
                    "yolo": true,
                    "clip": true,
                    "dino": true,
                    "qwen": false
                }
            }))
        }),
    );
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server = tokio::spawn(async move {
        let _ = axum::serve(listener, app).await;
    });

    let remote = RemoteVisionBackend::new(&format!("http://{addr}"), Duration::from_secs(2)).unwrap();
    remote.probe_health().await.unwrap();
    assert!(remote.ready());
    assert!(remote.has_dino());
    assert!(remote.has_clip());

    server.abort();
}

struct BrightnessDinoBackend {
    calls: std::sync::atomic::AtomicUsize,
}

impl BrightnessDinoBackend {
    fn new() -> Self {
        Self {
            calls: std::sync::atomic::AtomicUsize::new(0),
        }
    }
}

impl AppearanceBackend for BrightnessDinoBackend {
    fn has_dino(&self) -> bool {
        true
    }

    fn has_clip(&self) -> bool {
        false
    }

    fn encode_dino<'a>(
        &'a self,
        crops_bgr: &'a [ImageBgr],
    ) -> BoxFuture<'a, Result<Vec<Vec<f32>>, String>> {
        self.calls.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let out: Vec<Vec<f32>> = crops_bgr
            .iter()
            .map(|c| {
                let b = c.data.first().copied().unwrap_or(0);
                let mut v = vec![0.0_f32; 384];
                if b > 100 {
                    v[0] = 1.0;
                } else {
                    v[10] = 1.0;
                }
                v
            })
            .collect();
        Box::pin(async move { Ok(out) })
    }
}

fn striped_bgr(w: u32, h: u32, bright_left: bool) -> ImageBgr {
    let mut data = vec![0u8; (w * h * 3) as usize];
    for y in 0..h {
        for x in 0..w {
            let val = if (x < w / 2) == bright_left { 200u8 } else { 20u8 };
            let i = ((y * w + x) * 3) as usize;
            data[i] = val;
            data[i + 1] = val;
            data[i + 2] = val;
        }
    }
    ImageBgr { width: w, height: h, data }
}

// Verify RgbDPerceptionPipeline pre-extracts DINO before ByteTracker2D on multi-person crossings.
#[tokio::test]
async fn pretrack_reid_prevents_swap() {
    let det = Arc::new(MockDetectorBackend::new(
        true,
        vec![
            Detection2D {
                bbox: [100.0, 100.0, 160.0, 300.0],
                score: 0.9,
                label: "person".into(),
                class_id: 0,
                track_id: None,
                dino_feature: None,
            },
            Detection2D {
                bbox: [125.0, 100.0, 185.0, 300.0],
                score: 0.9,
                label: "person".into(),
                class_id: 0,
                track_id: None,
                dino_feature: None,
            },
        ],
    ));
    let app: Arc<dyn AppearanceBackend> = Arc::new(BrightnessDinoBackend::new());
    let det_dyn: Arc<dyn DetectorBackend> = det.clone();
    let mut pipe = RgbDPerceptionPipeline::new(CameraExtrinsics::default(), "sess-rt-reid", Some(pinholes()));
    let pose = RobotPose { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, frame_id: "map".into() };
    let obs0 = pipe
        .process_frame(striped_bgr(640, 480, true), Some(synthetic_depth(640, 480, 2000)), None, Some(pose.clone()), 1, 10.0, "person", 0.45, Some(&det_dyn), Some(&app))
        .await;
    let bright_id0 = obs0.detections.iter().find(|d| d.dino_feature.as_deref().is_some_and(|v| v[0] > 0.9)).unwrap().id.clone();

    // Flip appearances so bright person moved into box near old dark track and vice versa.
    det.set_detections(vec![
        Detection2D { bbox: [122.0, 100.0, 182.0, 300.0], score: 0.9, label: "person".into(), class_id: 0, track_id: None, dino_feature: None },
        Detection2D { bbox: [103.0, 100.0, 163.0, 300.0], score: 0.85, label: "person".into(), class_id: 0, track_id: None, dino_feature: None },
    ]);
    let obs1 = pipe
        .process_frame(striped_bgr(640, 480, true), Some(synthetic_depth(640, 480, 2000)), None, Some(pose), 1, 10.1, "person", 0.45, Some(&det_dyn), Some(&app))
        .await;
    let bright_id1 = obs1.detections.iter().find(|d| d.dino_feature.as_deref().is_some_and(|v| v[0] > 0.9)).unwrap().id.clone();
    assert_eq!(bright_id1, bright_id0);
}

// Verify single-person DINO refresh cache skips redundant encodes until interval elapses.
#[tokio::test]
async fn dino_refresh_cache_skips_redundant() {
    let det = Arc::new(MockDetectorBackend::new(
        true,
        vec![Detection2D {
            bbox: [100.0, 100.0, 160.0, 300.0],
            score: 0.9,
            label: "person".into(),
            class_id: 0,
            track_id: None,
            dino_feature: None,
        }],
    ));
    let app_raw = Arc::new(BrightnessDinoBackend::new());
    let app: Arc<dyn AppearanceBackend> = app_raw.clone();
    let det_dyn: Arc<dyn DetectorBackend> = det.clone();
    let mut pipe = RgbDPerceptionPipeline::new(CameraExtrinsics::default(), "sess-cache", Some(pinholes()));
    pipe.set_dino_refresh_interval_s(0.5);
    let pose = RobotPose { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, frame_id: "map".into() };
    let bgr = striped_bgr(640, 480, true);
    let depth = synthetic_depth(640, 480, 2000);

    for ts in [10.0, 10.1, 10.2, 10.4] {
        let obs = pipe.process_frame(bgr.clone(), Some(depth.clone()), None, Some(pose.clone()), 1, ts, "person", 0.45, Some(&det_dyn), Some(&app)).await;
        assert!(obs.detections[0].dino_feature.is_some());
    }
    assert_eq!(app_raw.calls.load(std::sync::atomic::Ordering::Relaxed), 1);

    // Beyond 0.5s interval refreshes DINO once; a 2-person frame encodes immediately.
    let _ = pipe.process_frame(bgr.clone(), Some(depth.clone()), None, Some(pose.clone()), 1, 10.6, "person", 0.45, Some(&det_dyn), Some(&app)).await;
    assert_eq!(app_raw.calls.load(std::sync::atomic::Ordering::Relaxed), 2);
    det.set_detections(vec![
        Detection2D { bbox: [100.0, 100.0, 160.0, 300.0], score: 0.9, label: "person".into(), class_id: 0, track_id: None, dino_feature: None },
        Detection2D { bbox: [380.0, 100.0, 440.0, 300.0], score: 0.9, label: "person".into(), class_id: 0, track_id: None, dino_feature: None },
    ]);
    let _ = pipe.process_frame(bgr, Some(depth), None, Some(pose), 1, 10.65, "person", 0.45, Some(&det_dyn), Some(&app)).await;
    assert_eq!(app_raw.calls.load(std::sync::atomic::Ordering::Relaxed), 3);
}

// Verify separated multi-person scenes reuse cached DINO and stagger stale refreshes,
// while overlapping crossings still trigger immediate pre-track ReID to prevent swaps.
#[tokio::test]
async fn multi_person_dino_throttle_and_crossing() {
    let det = Arc::new(MockDetectorBackend::new(
        true,
        vec![
            Detection2D { bbox: [60.0, 100.0, 120.0, 300.0], score: 0.9, label: "person".into(), class_id: 0, track_id: None, dino_feature: None },
            Detection2D { bbox: [280.0, 100.0, 340.0, 300.0], score: 0.9, label: "person".into(), class_id: 0, track_id: None, dino_feature: None },
            Detection2D { bbox: [500.0, 100.0, 560.0, 300.0], score: 0.9, label: "person".into(), class_id: 0, track_id: None, dino_feature: None },
        ],
    ));
    let app_raw = Arc::new(BrightnessDinoBackend::new());
    let app: Arc<dyn AppearanceBackend> = app_raw.clone();
    let det_dyn: Arc<dyn DetectorBackend> = det.clone();
    let mut pipe = RgbDPerceptionPipeline::new(CameraExtrinsics::default(), "sess-multi-cache", Some(pinholes()));
    pipe.set_dino_refresh_interval_s(0.25);
    let pose = RobotPose { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, frame_id: "map".into() };
    let bgr = striped_bgr(640, 480, true);
    let depth = synthetic_depth(640, 480, 2000);

    // Frame 0: all 3 brand-new separated tracks encode in one batch call.
    let obs0 = pipe.process_frame(bgr.clone(), Some(depth.clone()), None, Some(pose.clone()), 1, 10.0, "person", 0.45, Some(&det_dyn), Some(&app)).await;
    assert_eq!(obs0.detections.len(), 3);
    assert!(obs0.detections.iter().all(|d| d.dino_feature.is_some()));
    assert_eq!(app_raw.calls.load(std::sync::atomic::Ordering::Relaxed), 1);

    // Fresh frames (< 0.25s): zero DINO calls for all 3 separated people.
    for ts in [10.05, 10.10, 10.15, 10.20] {
        let obs = pipe.process_frame(bgr.clone(), Some(depth.clone()), None, Some(pose.clone()), 1, ts, "person", 0.45, Some(&det_dyn), Some(&app)).await;
        assert!(obs.detections.iter().all(|d| d.dino_feature.is_some()));
    }
    assert_eq!(app_raw.calls.load(std::sync::atomic::Ordering::Relaxed), 1);

    // After 0.25s expiry: staggered refresh runs 1 call per frame across the next 3 frames, then pauses again.
    let _ = pipe.process_frame(bgr.clone(), Some(depth.clone()), None, Some(pose.clone()), 1, 10.26, "person", 0.45, Some(&det_dyn), Some(&app)).await;
    let _ = pipe.process_frame(bgr.clone(), Some(depth.clone()), None, Some(pose.clone()), 1, 10.30, "person", 0.45, Some(&det_dyn), Some(&app)).await;
    let _ = pipe.process_frame(bgr.clone(), Some(depth.clone()), None, Some(pose.clone()), 1, 10.34, "person", 0.45, Some(&det_dyn), Some(&app)).await;
    assert_eq!(app_raw.calls.load(std::sync::atomic::Ordering::Relaxed), 4);
    let _ = pipe.process_frame(bgr.clone(), Some(depth.clone()), None, Some(pose.clone()), 1, 10.38, "person", 0.45, Some(&det_dyn), Some(&app)).await;
    assert_eq!(app_raw.calls.load(std::sync::atomic::Ordering::Relaxed), 4);

    // Overlapping pair inside cache window must immediately trigger pre-track ReID without swapping IDs.
    let mut cross_pipe = RgbDPerceptionPipeline::new(CameraExtrinsics::default(), "sess-cross-cache", Some(pinholes()));
    cross_pipe.set_dino_refresh_interval_s(0.5);
    det.set_detections(vec![
        Detection2D { bbox: [100.0, 100.0, 160.0, 300.0], score: 0.9, label: "person".into(), class_id: 0, track_id: None, dino_feature: None },
        Detection2D { bbox: [125.0, 100.0, 185.0, 300.0], score: 0.9, label: "person".into(), class_id: 0, track_id: None, dino_feature: None },
    ]);
    let c0 = cross_pipe.process_frame(bgr.clone(), Some(depth.clone()), None, Some(pose.clone()), 1, 20.0, "person", 0.45, Some(&det_dyn), Some(&app)).await;
    let bright0 = c0.detections.iter().find(|d| d.dino_feature.as_deref().is_some_and(|v| v[0] > 0.9)).unwrap().id.clone();
    det.set_detections(vec![
        Detection2D { bbox: [122.0, 100.0, 182.0, 300.0], score: 0.9, label: "person".into(), class_id: 0, track_id: None, dino_feature: None },
        Detection2D { bbox: [103.0, 100.0, 163.0, 300.0], score: 0.85, label: "person".into(), class_id: 0, track_id: None, dino_feature: None },
    ]);
    let c1 = cross_pipe.process_frame(bgr, Some(depth), None, Some(pose), 1, 20.1, "person", 0.45, Some(&det_dyn), Some(&app)).await;
    let bright1 = c1.detections.iter().find(|d| d.dino_feature.as_deref().is_some_and(|v| v[0] > 0.9)).unwrap().id.clone();
    assert_eq!(bright1, bright0);
}

// Verify apply_map_odom_tf composes map->odom translation/rotation and preserves odom without TF.
#[test]
fn map_odom_tf_compose() {
    use crate::intake::live::apply_map_odom_tf;

    let mut odom = msg::Odometry::default();
    odom.header.frame_id = "odom".to_owned();
    odom.pose.pose.position.x = 1.0;
    odom.pose.pose.position.y = 0.0;
    odom.pose.pose.position.z = 0.44;
    let half_yaw = 0.125_f64; // yaw = 0.25 rad
    odom.pose.pose.orientation.z = half_yaw.sin();
    odom.pose.pose.orientation.w = half_yaw.cos();

    // Missing TF keeps raw odom frame so pipeline rejects non-map coordinates.
    let (raw_pose, _) = apply_map_odom_tf(&odom, None);
    assert_eq!(raw_pose.frame_id, "odom");
    assert!((raw_pose.x - 1.0).abs() < 1e-9);

    // 90 deg CCW map->odom TF at (10, 20, 2): (1, 0, 0.44) -> (10, 21, 2.44), yaw -> pi/2 + 0.25.
    let mut tf = msg::TransformStamped::default();
    tf.header.frame_id = "map".to_owned();
    tf.child_frame_id = "odom".to_owned();
    tf.transform.translation.x = 10.0;
    tf.transform.translation.y = 20.0;
    tf.transform.translation.z = 2.0;
    let half_90 = std::f64::consts::FRAC_PI_4;
    tf.transform.rotation.z = half_90.sin();
    tf.transform.rotation.w = half_90.cos();

    let (mapped, q_map) = apply_map_odom_tf(&odom, Some(&tf));
    assert_eq!(mapped.frame_id, "map");
    assert!((mapped.x - 10.0).abs() < 1e-6);
    assert!((mapped.y - 21.0).abs() < 1e-6);
    assert!((mapped.z - 2.44).abs() < 1e-6);
    assert!((mapped.yaw - (std::f64::consts::FRAC_PI_2 + 0.25)).abs() < 1e-6);
    let q_norm = (q_map[0].powi(2) + q_map[1].powi(2) + q_map[2].powi(2) + q_map[3].powi(2)).sqrt();
    assert!((q_norm - 1.0).abs() < 1e-9);

    // Wrong TF edge (base_link -> laser) must be ignored.
    let mut wrong_tf = tf.clone();
    wrong_tf.header.frame_id = "base_link".to_owned();
    wrong_tf.child_frame_id = "laser".to_owned();
    let (ignored, _) = apply_map_odom_tf(&odom, Some(&wrong_tf));
    assert_eq!(ignored.frame_id, "odom");

    // Already map-framed odometry passes through untouched.
    odom.header.frame_id = "/map".to_owned();
    let (pass, _) = apply_map_odom_tf(&odom, Some(&tf));
    assert_eq!(pass.frame_id, "map");
    assert!((pass.x - 1.0).abs() < 1e-9);
}

struct CountingDetector {
    calls: std::sync::atomic::AtomicUsize,
    detections: Vec<Detection2D>,
}

impl DetectorBackend for CountingDetector {
    fn ready(&self) -> bool {
        true
    }

    fn detect<'a>(
        &'a self,
        _bgr: &'a ImageBgr,
        _prompt: &'a str,
        _confidence: f32,
        _source_ts: f64,
        _stream_id: &'a str,
        _source_generation: u64,
    ) -> BoxFuture<'a, Result<Vec<Detection2D>, String>> {
        self.calls.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let out = self.detections.clone();
        Box::pin(async move { Ok(out) })
    }
}

// Verify intake skips frame capture and detector inference while FollowRuntime is Idle.
#[tokio::test]
async fn idle_intake_gating() {
    use crate::intake::live::{ingest_if_needed, CapturedFrame};
    use std::sync::atomic::{AtomicUsize, Ordering};

    let det_raw = Arc::new(CountingDetector {
        calls: AtomicUsize::new(0),
        detections: vec![Detection2D {
            bbox: [260.0, 120.0, 380.0, 420.0],
            score: 0.9,
            label: "person".into(),
            class_id: 0,
            track_id: None,
            dino_feature: None,
        }],
    });
    let det: Arc<dyn DetectorBackend> = det_raw.clone();
    let cfg = FollowRuntimeConfig {
        follow: FollowConfig {
            product_session_id: "sess-idle".into(),
            ..Default::default()
        },
        ..Default::default()
    };
    let rt = FollowRuntime::new(cfg, Some(det), None, None, Arc::new(NoopGoalSink::default()));
    let mut pipe = RgbDPerceptionPipeline::new(
        CameraExtrinsics::default(),
        "sess-idle",
        Some(pinholes()),
    );

    assert!(!rt.needs_observations());
    let capture_calls = AtomicUsize::new(0);
    for _ in 0..5 {
        let ran = ingest_if_needed(&rt, &mut pipe, || {
            capture_calls.fetch_add(1, Ordering::Relaxed);
            None
        })
        .await;
        assert!(!ran);
    }
    assert_eq!(capture_calls.load(Ordering::Relaxed), 0);
    assert_eq!(det_raw.calls.load(Ordering::Relaxed), 0);

    // Activate follow task -> needs_observations flips true and pipeline runs with map context.
    let receipt = rt.start_follow("person", "", "req-idle", "cli", true).await;
    assert_eq!(receipt["accepted"], true);
    assert!(rt.needs_observations());

    let ran = ingest_if_needed(&rt, &mut pipe, || {
        capture_calls.fetch_add(1, Ordering::Relaxed);
        Some(CapturedFrame {
            bgr: synthetic_bgr(640, 480),
            source_generation: 2,
            source_ts: 10.0,
            depth: Some(Arc::new(synthetic_depth(640, 480, 2500))),
            intrinsics: Some(pinholes()),
            pose: Some(RobotPose {
                x: 1.0,
                y: 2.0,
                z: 0.0,
                yaw: 0.0,
                frame_id: "map".into(),
            }),
            pose_quat: Some([0.0, 0.0, 0.0, 1.0]),
            pose_ts: None,
            map_id: "campus_a".into(),
            content_epoch: 7,
        })
    })
    .await;
    assert!(ran);
    assert_eq!(capture_calls.load(Ordering::Relaxed), 1);
    assert_eq!(det_raw.calls.load(Ordering::Relaxed), 1);

    let task_id = receipt["follow_task_id"].as_str().unwrap();
    let sel = rt.get_follow_selection(task_id, "sess-idle", false).await;
    assert_eq!(sel["observation_sequence"], 1);
    assert_eq!(sel["candidates"].as_array().unwrap().len(), 1);
}

// Verify SHM depth takes precedence over DDS depth while fresh and falls back after MAX_SHM_AGE_NS.
#[test]
fn depth_shm_precedence() {
    use crate::depth_shm::DepthFrameSample;
    use crate::intake::live::next_depth;

    let stamp = 10_000_000_000u64;
    let shm_buf = Arc::new(synthetic_depth(2, 2, 2000));
    let mut last_shm_ts = 0u64;
    let dds_img = || {
        Some(msg::Image {
            width: 2,
            height: 2,
            step: 4,
            encoding: "16UC1".into(),
            data: vec![1, 0, 2, 0, 3, 0, 4, 0],
            ..Default::default()
        })
    };

    let sample = DepthFrameSample {
        sequence: 1,
        source_generation: 9,
        timestamp_ns: stamp,
        buffer: Arc::clone(&shm_buf),
        intrinsics: None,
    };
    let (got, _) = next_depth(Some(sample), &mut last_shm_ts, stamp, 0.001, dds_img).unwrap();
    assert!(Arc::ptr_eq(&got, &shm_buf));
    assert_eq!(last_shm_ts, stamp);

    // Fresh SHM suppresses DDS fallback even when no new SHM frame arrived this tick.
    assert!(next_depth(None, &mut last_shm_ts, stamp + 500_000_000, 0.001, dds_img).is_none());

    // Once SHM ages past 2 s, DDS fallback activates.
    let (fallback, _) =
        next_depth(None, &mut last_shm_ts, stamp + 2_000_000_001, 0.001, dds_img).unwrap();
    assert_eq!(fallback.pixels, DepthPixels::U16(vec![1, 2, 3, 4]));
}

// Verify single-person post-occlusion Round-4 GIoU+DINO Re-Link works with dino_refresh_interval_s.
#[tokio::test]
async fn single_person_occlusion_relink() {
    let det = Arc::new(MockDetectorBackend::new(
        true,
        vec![Detection2D {
            bbox: [100.0, 100.0, 160.0, 300.0],
            score: 0.92,
            label: "person".into(),
            class_id: 0,
            track_id: None,
            dino_feature: None,
        }],
    ));
    let app_raw = Arc::new(BrightnessDinoBackend::new());
    let app: Arc<dyn AppearanceBackend> = app_raw.clone();
    let det_dyn: Arc<dyn DetectorBackend> = det.clone();

    let mut pipe = RgbDPerceptionPipeline::new(
        CameraExtrinsics::default(),
        "sess-relink",
        Some(pinholes()),
    );
    pipe.set_dino_refresh_interval_s(0.25);

    let pose = RobotPose {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        yaw: 0.0,
        frame_id: "map".into(),
    };
    let bgr = striped_bgr(640, 480, true);
    let depth = synthetic_depth(640, 480, 2000);

    // Frame 0: single person seen; post-track DINO feeds appearance back into ByteTracker2D.
    let obs0 = pipe
        .process_frame(
            bgr.clone(),
            Some(depth.clone()),
            None,
            Some(pose.clone()),
            1,
            10.0,
            "person",
            0.45,
            Some(&det_dyn),
            Some(&app),
        )
        .await;
    assert_eq!(obs0.detections.len(), 1);
    let orig_id = obs0.detections[0].id.clone();

    // Frames 1..3: complete occlusion (0 detections) so track becomes missed with appearance.
    det.set_detections(Vec::new());
    for ts in [10.1, 10.2, 10.3] {
        let obs = pipe
            .process_frame(
                bgr.clone(),
                Some(depth.clone()),
                None,
                Some(pose.clone()),
                1,
                ts,
                "person",
                0.45,
                Some(&det_dyn),
                Some(&app),
            )
            .await;
        assert!(obs.detections.is_empty());
    }

    // Frame 4: person reappears shifted horizontally (IoU=0, GIoU=-0.111 >= -0.25, HIoU=1.0).
    // Pre-track DINO must run for this single detection so Round-4 Re-Link preserves orig_id.
    det.set_detections(vec![Detection2D {
        bbox: [175.0, 100.0, 235.0, 300.0],
        score: 0.90,
        label: "person".into(),
        class_id: 0,
        track_id: None,
        dino_feature: None,
    }]);
    let obs4 = pipe
        .process_frame(
            bgr,
            Some(depth),
            None,
            Some(pose),
            1,
            10.4,
            "person",
            0.45,
            Some(&det_dyn),
            Some(&app),
        )
        .await;
    assert_eq!(obs4.detections.len(), 1);
    assert_eq!(obs4.detections[0].id, orig_id);
}

// Verify DosoGatewayVlmBackend routes vision chat to a local mock gateway server and parses replies.
#[tokio::test]
async fn doso_gateway_vlm_roundtrip() {
    use crate::backends::DosoGatewayVlmBackend;
    use lingtu_cloud_ai::{DosoAuthConfig, DosoGatewayClient, DosoGatewayConfig};

    let captured_headers: Arc<Mutex<Vec<(String, String)>>> = Arc::new(Mutex::new(Vec::new()));
    let hdr_state = Arc::clone(&captured_headers);
    let app = Router::new().route(
        "/v1/chat/completions",
        post(move |headers: http::HeaderMap, raw: String| {
            let hdr_state = Arc::clone(&hdr_state);
            async move {
                let purpose = headers
                    .get("x-voice-purpose")
                    .and_then(|v| v.to_str().ok())
                    .unwrap_or("")
                    .to_owned();
                let auth = headers
                    .get(http::header::AUTHORIZATION)
                    .and_then(|v| v.to_str().ok())
                    .unwrap_or("")
                    .to_owned();
                hdr_state.lock().push((purpose, auth));
                if raw.contains("sidecar_text") {
                    json_ok(json!({"text": "MATCH"}))
                } else {
                    json_ok(json!({
                        "choices": [{"message": {"content": "2"}}]
                    }))
                }
            }
        }),
    );

    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server = tokio::spawn(async move {
        let _ = axum::serve(listener, app).await;
    });

    let cfg = DosoGatewayConfig {
        gateway_url: format!("http://{addr}"),
        default_model: "vision".into(),
        default_purpose: "vision".into(),
        timeout: Duration::from_secs(2),
        auth: DosoAuthConfig {
            device_id: "test-go2".into(),
            static_token: Some("doso-test-secret".into()),
            token_url: None,
            token_apikey: None,
            signing_key_path: None,
        },
    };
    let client = Arc::new(DosoGatewayClient::new(cfg).unwrap());
    let backend = DosoGatewayVlmBackend::new(client).with_timeout(Duration::from_secs(2));
    assert!(backend.is_available());

    let r1 = backend
        .chat(json!([{"role": "user", "content": "select"}]), 0.1)
        .await
        .unwrap();
    assert_eq!(r1, "2");

    let r2 = backend
        .chat(json!([{"role": "user", "content": "sidecar_text"}]), 0.1)
        .await
        .unwrap();
    assert_eq!(r2, "MATCH");

    let seen = captured_headers.lock().clone();
    assert_eq!(seen.len(), 2);
    assert_eq!(seen[0], ("vision".to_owned(), "Bearer doso-test-secret".to_owned()));

    server.abort();
}

struct CountingListener {
    inner: tokio::net::TcpListener,
    accepts: Arc<std::sync::atomic::AtomicUsize>,
}

impl axum::serve::Listener for CountingListener {
    type Io = tokio::net::TcpStream;
    type Addr = std::net::SocketAddr;

    async fn accept(&mut self) -> (Self::Io, Self::Addr) {
        loop {
            if let Ok(pair) = self.inner.accept().await {
                self.accepts.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                return pair;
            }
        }
    }

    fn local_addr(&self) -> std::io::Result<Self::Addr> {
        self.inner.local_addr()
    }
}

// Verify RemoteVisionBackend reuses one HTTP/1.1 keep-alive connection and filters non-finite dino_feature.
#[tokio::test]
async fn remote_keepalive_and_nan_filter() {
    use std::sync::atomic::{AtomicUsize, Ordering};

    let accepts = Arc::new(AtomicUsize::new(0));
    let app = Router::new()
        .route("/health", get(mock_health))
        .route(
            "/observe",
            post(|| async {
                json_ok(json!({
                    "detections": [
                        {
                            "bbox_xyxy": [10.0, 20.0, 100.0, 220.0],
                            "score": 0.9,
                            "label": "person",
                            "track_id": 1,
                            "dino_feature": [0.5, 0.25]
                        },
                        {
                            "bbox_xyxy": [120.0, 20.0, 220.0, 220.0],
                            "score": 0.85,
                            "label": "person",
                            "track_id": 2,
                            "dino_feature": [1.0, 1e40]
                        },
                        {
                            "bbox_xyxy": [240.0, 20.0, 340.0, 220.0],
                            "score": 0.80,
                            "label": "person",
                            "track_id": 3,
                            "dino_feature": [1.0, "NaN"]
                        }
                    ]
                }))
            }),
        )
        .route(
            "/embed",
            post(|raw: String| async move {
                if raw.contains("bad_embed") {
                    json_ok(json!({"features": [[1.0, 1e40]]}))
                } else {
                    json_ok(json!({"features": [[0.25, 0.75]]}))
                }
            }),
        );

    let tcp = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = tcp.local_addr().unwrap();
    let listener = CountingListener {
        inner: tcp,
        accepts: Arc::clone(&accepts),
    };
    let server = tokio::spawn(async move {
        let _ = axum::serve(listener, app).await;
    });

    let remote =
        RemoteVisionBackend::new(&format!("http://{addr}"), Duration::from_secs(2)).unwrap();
    let bgr = synthetic_bgr(32, 32);

    remote.probe_health().await.unwrap();
    let dets = remote.detect(&bgr, "person", 0.35, 1.0, "default", 0).await.unwrap();
    assert_eq!(dets.len(), 3);
    assert_eq!(dets[0].dino_feature, Some(vec![0.5, 0.25]));
    assert!(dets[1].dino_feature.is_none());
    assert!(dets[2].dino_feature.is_none());

    let feat = remote.encode_dino(std::slice::from_ref(&bgr)).await.unwrap();
    assert_eq!(feat, vec![vec![0.25, 0.75]]);

    let bad = remote.encode_clip_text(&["bad_embed".to_owned()]).await;
    assert!(bad.is_err());

    // All 4 HTTP requests must share a single TCP connection via HTTP/1.1 keep-alive.
    assert_eq!(accepts.load(Ordering::Relaxed), 1);

    server.abort();
}

// Verify DepthRing reuses its scratch buffer and rejects future timestamps and corrupted headers.
#[test]
fn depth_ring_validation_and_scratch() {
    use crate::depth_shm::ring::DepthRing;
    use lingtu_camera_rt::shm::{
        ring_byte_size, FrameMetadata, RingWriterCore, SharedHeader, SlotHeader, StreamKind,
    };
    use std::mem::size_of;

    #[repr(align(64))]
    struct Region([u8; 1024]);

    let mut region = Region([0; 1024]);
    let cap = 32u32;
    let len = ring_byte_size(2, cap).unwrap();
    let base = region.0[..len].as_mut_ptr();
    let mut writer = unsafe { RingWriterCore::init(base, len, 2, cap, 7) }.unwrap();
    let mut reader = DepthRing::default();

    let payload = [10u8, 0, 20, 0, 30, 0, 40, 0];
    let frame1 = FrameMetadata {
        width: 2,
        height: 2,
        stride: 4,
        encoding: "16UC1",
        stream_kind: StreamKind::Depth,
        timestamp_ns: 1_000_000_000,
        depth_scale: 0.001,
        ..Default::default()
    };
    unsafe { writer.publish(base, &frame1, &payload) }.unwrap();

    // Future timestamp (now_ns < slot.timestamp_ns) must be rejected.
    assert!(unsafe { reader.read_latest(base, len, frame1.timestamp_ns - 1, 100) }.is_none());

    let s1 = unsafe { reader.read_latest(base, len, frame1.timestamp_ns, 100) }.unwrap();
    assert_eq!(s1.buffer.pixels, DepthPixels::U16(vec![10, 20, 30, 40]));
    let cap_after_first = reader.scratch_capacity();
    assert!(cap_after_first >= payload.len());

    // Second frame of same size reuses scratch without reallocation.
    let frame2 = FrameMetadata {
        timestamp_ns: 2_000_000_000,
        ..frame1
    };
    unsafe { writer.publish(base, &frame2, &payload) }.unwrap();
    let s2 = unsafe { reader.read_latest(base, len, frame2.timestamp_ns, 100) }.unwrap();
    assert_eq!(s2.sequence, 2);
    assert_eq!(reader.scratch_capacity(), cap_after_first);

    // Corrupt slot fields one by one and confirm fresh reader rejects each.
    let slot_stride = size_of::<SlotHeader>() + cap as usize;
    let slot1_offset = size_of::<SharedHeader>() + slot_stride; // seq=2 -> slot index 1
    let mut fresh = DepthRing::default();

    let saved_slot = unsafe { std::ptr::read_unaligned(base.add(slot1_offset) as *const SlotHeader) };
    let mut bad_schema = saved_slot;
    bad_schema.schema_version = 99;
    unsafe { std::ptr::write_unaligned(base.add(slot1_offset) as *mut SlotHeader, bad_schema) };
    assert!(unsafe { fresh.read_latest(base, len, frame2.timestamp_ns, 100) }.is_none());

    let mut bad_hdr_sz = saved_slot;
    bad_hdr_sz.header_size = 128;
    unsafe { std::ptr::write_unaligned(base.add(slot1_offset) as *mut SlotHeader, bad_hdr_sz) };
    assert!(unsafe { fresh.read_latest(base, len, frame2.timestamp_ns, 100) }.is_none());

    let mut bad_cap = saved_slot;
    bad_cap.payload_capacity = cap + 1;
    unsafe { std::ptr::write_unaligned(base.add(slot1_offset) as *mut SlotHeader, bad_cap) };
    assert!(unsafe { fresh.read_latest(base, len, frame2.timestamp_ns, 100) }.is_none());

    // Restore valid slot and verify fresh reader accepts again.
    unsafe { std::ptr::write_unaligned(base.add(slot1_offset) as *mut SlotHeader, saved_slot) };
    assert!(unsafe { fresh.read_latest(base, len, frame2.timestamp_ns, 100) }.is_some());
}

// Verify CLIP-only selection locks a target when VLM is absent and appearance supports CLIP.
#[tokio::test]
async fn clip_only_selection() {
    let app: Arc<dyn AppearanceBackend> = Arc::new(MockAppearanceBackend::new(false, true));
    let sink = Arc::new(NoopGoalSink::default());
    let cfg = FollowRuntimeConfig {
        follow: FollowConfig {
            product_session_id: "sess-clip".into(),
            ..Default::default()
        },
        ..Default::default()
    };
    let rt = FollowRuntime::new(cfg, None, Some(app), None, sink);
    rt.set_runtime_handle(tokio::runtime::Handle::current());
    assert!(rt.can_select_follow_target());

    let mut obs = person_observation("sess-clip", 1);
    obs.image = Some(synthetic_bgr(64, 48));
    obs.detections.push(lingtu_follow_core::Detection3D {
        id: "p_2".into(),
        label: "person".into(),
        confidence: 0.85,
        bbox_2d: [24.0, 2.0, 48.0, 22.0],
        position: Some([3.2, 0.4, 0.9]),
        dino_feature: None,
        ts: 1.0,
    });
    rt.on_observation(obs, None).await;

    let start = rt
        .start_follow("red jacket", "", "req-clip", "cli", false)
        .await;
    assert_eq!(start["accepted"], true);

    // Feed a second observation so engine emits RunVlmSelect and CLIP scores lock p_1.
    let mut obs2 = person_observation("sess-clip", 2);
    obs2.image = Some(synthetic_bgr(64, 48));
    obs2.detections.push(lingtu_follow_core::Detection3D {
        id: "p_2".into(),
        label: "person".into(),
        confidence: 0.85,
        bbox_2d: [24.0, 2.0, 48.0, 22.0],
        position: Some([3.2, 0.4, 0.9]),
        dino_feature: None,
        ts: 2.0,
    });
    rt.on_observation(obs2, None).await;

    let mut locked = false;
    for _ in 0..30 {
        let st = rt.status_json();
        if st["select"] == "clip" && st["person"]["id"] == "p_1" {
            locked = true;
            break;
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert!(locked, "expected CLIP-only lock, status={}", rt.status_json());
}

// Verify blocking FollowGoalSink RPCs run on spawn_blocking and never stall Tokio workers.
#[tokio::test(flavor = "current_thread")]
async fn goal_sink_offloaded() {
    use std::sync::{Condvar, Mutex as StdMutex};

    struct GatedSink {
        entered: Mutex<Option<tokio::sync::oneshot::Sender<()>>>,
        gate: Arc<(StdMutex<bool>, Condvar)>,
    }

    impl crate::FollowGoalSink for GatedSink {
        fn dispatch_goal(
            &self,
            _x: f64,
            _y: f64,
            _z: f64,
            _yaw: f64,
            task_id: &str,
            request_id: &str,
            _session: &str,
        ) -> Result<lingtu_follow_core::GoalAdmissionUpdate, String> {
            if let Some(tx) = self.entered.lock().take() {
                let _ = tx.send(());
            }
            let (lock, cv) = &*self.gate;
            let guard = lock.lock().unwrap();
            let (released, _) = cv
                .wait_timeout_while(guard, Duration::from_secs(1), |ready| !*ready)
                .unwrap();
            assert!(*released, "Tokio current_thread worker was blocked by dispatch_goal");
            Ok(lingtu_follow_core::GoalAdmissionUpdate {
                action: "visual_servo".into(),
                task_id: task_id.into(),
                request_id: request_id.into(),
                accepted: true,
                admission_unconfirmed: false,
                state: "accepted".into(),
                reason: "accepted".into(),
            })
        }

        fn cancel_goals(&self, _task_ids: &[String], _reason: &str, _session: &str) {}
    }

    let (tx, rx) = tokio::sync::oneshot::channel();
    let gate = Arc::new((StdMutex::new(false), Condvar::new()));
    let sink = Arc::new(GatedSink {
        entered: Mutex::new(Some(tx)),
        gate: Arc::clone(&gate),
    });
    let rt = FollowRuntime::new(FollowRuntimeConfig::default(), None, None, None, sink);
    let session = rt.product_session_id();
    rt.on_observation(person_observation(&session, 1), None).await;

    // This task runs on the same single-threaded Tokio worker; it can only run if dispatch_goal
    // was offloaded to spawn_blocking.
    let release = tokio::spawn(async move {
        rx.await.unwrap();
        let (lock, cv) = &*gate;
        *lock.lock().unwrap() = true;
        cv.notify_one();
    });

    let receipt = rt.start_follow("person", "p_1", "req-offload", "cli", false).await;
    assert_eq!(receipt["accepted"], true);
    release.await.unwrap();
}

// Verify KeepAliveClient automatically reconnects once if peer drops an idle keep-alive socket.
#[tokio::test]
async fn keepalive_reconnect_after_drop() {
    use std::sync::atomic::{AtomicUsize, Ordering};
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let accepts = Arc::new(AtomicUsize::new(0));
    let accepts_srv = Arc::clone(&accepts);

    let server = tokio::spawn(async move {
        for _ in 0..2 {
            let Ok((mut sock, _)) = listener.accept().await else {
                break;
            };
            accepts_srv.fetch_add(1, Ordering::Relaxed);
            let mut buf = [0u8; 1024];
            let _ = sock.read(&mut buf).await;
            let resp = b"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: 14\r\n\r\n{\"ready\":true}";
            let _ = sock.write_all(resp).await;
            let _ = sock.flush().await;
            // Immediately drop socket without Connection: close to simulate idle peer reset.
            drop(sock);
        }
    });

    let remote =
        RemoteVisionBackend::new(&format!("http://{addr}"), Duration::from_secs(2)).unwrap();
    remote.probe_health().await.unwrap();
    tokio::time::sleep(Duration::from_millis(15)).await;
    remote.probe_health().await.unwrap();
    assert_eq!(accepts.load(Ordering::Relaxed), 2);
    server.abort();
}

// Verify on_navigation_state_sync latches and clears E-stop edges even while idle.
#[tokio::test]
async fn estop_sync_idle_gating() {
    let sink = Arc::new(NoopGoalSink::default());
    let rt = FollowRuntime::new(
        FollowRuntimeConfig::default(),
        None,
        None,
        None,
        sink.clone(),
    );
    rt.set_runtime_handle(tokio::runtime::Handle::current());
    let session = rt.product_session_id();

    // Latch E-stop while idle -> must still reach FollowEngine and block goal publish.
    let estop_nav = msg::NavigationState {
        authority: "estop".into(),
        hold_reason: "estop_active".into(),
        ..Default::default()
    };
    rt.on_navigation_state_sync(&estop_nav);
    rt.on_observation(person_observation(&session, 1), None).await;
    let start = rt.start_follow("person", "p_1", "req-e1", "cli", false).await;
    assert_eq!(start["accepted"], true);
    assert!(sink.recorded_goals().is_empty());

    // Cancel task back to idle, then clear E-stop while idle -> next follow can publish goals.
    let tid = start["follow_task_id"].as_str().unwrap();
    let _ = rt.cancel_follow_task(tid, &session, "clear", "req-c1").await;
    assert!(!rt.needs_observations());

    let clear_nav = msg::NavigationState {
        authority: "nav".into(),
        hold_reason: String::new(),
        ..Default::default()
    };
    rt.on_navigation_state_sync(&clear_nav);
    rt.on_observation(person_observation(&session, 2), None).await;
    let start2 = rt.start_follow("person", "p_1", "req-e2", "cli", false).await;
    assert_eq!(start2["accepted"], true);
    assert_eq!(sink.recorded_goals().len(), 1);
}

// Verify pipeline shares one ImageBgr buffer via detect_arc + encode_dino_rois with zero clones.
#[tokio::test]
async fn zero_copy_arc_and_roi_dispatch() {
    use std::sync::atomic::{AtomicUsize, Ordering};

    struct PtrRecorder {
        det_ptr: AtomicUsize,
        roi_ptr: AtomicUsize,
        roi_batches: Mutex<Vec<usize>>,
    }

    impl DetectorBackend for PtrRecorder {
        fn ready(&self) -> bool {
            true
        }

        fn detect<'a>(
            &'a self,
            _bgr: &'a ImageBgr,
            _prompt: &'a str,
            _confidence: f32,
            _source_ts: f64,
            _stream_id: &'a str,
            _source_generation: u64,
        ) -> BoxFuture<'a, Result<Vec<Detection2D>, String>> {
            Box::pin(async { Err("expected detect_arc fast path".to_owned()) })
        }

        fn detect_arc<'a>(
            &'a self,
            bgr: Arc<ImageBgr>,
            _prompt: &'a str,
            _confidence: f32,
            _source_ts: f64,
            _stream_id: &'a str,
            _source_generation: u64,
        ) -> BoxFuture<'a, Result<Vec<Detection2D>, String>> {
            self.det_ptr.store(bgr.data.as_ptr() as usize, Ordering::Relaxed);
            Box::pin(async move {
                Ok(vec![
                    Detection2D {
                        bbox: [40.0, 40.0, 120.0, 260.0],
                        score: 0.92,
                        label: "person".into(),
                        class_id: 0,
                        track_id: None,
                        dino_feature: None,
                    },
                    Detection2D {
                        bbox: [200.0, 40.0, 280.0, 260.0],
                        score: 0.90,
                        label: "person".into(),
                        class_id: 0,
                        track_id: None,
                        dino_feature: None,
                    },
                ])
            })
        }
    }

    impl AppearanceBackend for PtrRecorder {
        fn has_dino(&self) -> bool {
            true
        }

        fn encode_dino<'a>(
            &'a self,
            _crops_bgr: &'a [ImageBgr],
        ) -> BoxFuture<'a, Result<Vec<Vec<f32>>, String>> {
            Box::pin(async { Err("expected encode_dino_rois fast path".to_owned()) })
        }

        fn encode_dino_rois<'a>(
            &'a self,
            frame: Arc<ImageBgr>,
            bboxes: Vec<lingtu_follow_core::BBox2D>,
        ) -> BoxFuture<'a, Result<Vec<Vec<f32>>, String>> {
            self.roi_ptr.store(frame.data.as_ptr() as usize, Ordering::Relaxed);
            self.roi_batches.lock().push(bboxes.len());
            Box::pin(async move {
                Ok(bboxes
                    .iter()
                    .enumerate()
                    .map(|(i, _)| {
                        let mut v = vec![0.0_f32; 384];
                        v[i] = 1.0;
                        v
                    })
                    .collect())
            })
        }
    }

    let rec = Arc::new(PtrRecorder {
        det_ptr: AtomicUsize::new(0),
        roi_ptr: AtomicUsize::new(0),
        roi_batches: Mutex::new(Vec::new()),
    });
    let det: Arc<dyn DetectorBackend> = rec.clone();
    let app: Arc<dyn AppearanceBackend> = rec.clone();
    let mut pipe = RgbDPerceptionPipeline::new(CameraExtrinsics::default(), "sess-zc", Some(pinholes()));
    let frame = synthetic_bgr(640, 480);
    let orig_ptr = frame.data.as_ptr() as usize;

    let obs = pipe
        .process_frame(
            frame,
            Some(synthetic_depth(640, 480, 2000)),
            None,
            Some(RobotPose {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                yaw: 0.0,
                frame_id: "map".into(),
            }),
            1,
            10.0,
            "person",
            0.35,
            Some(&det),
            Some(&app),
        )
        .await;

    assert_eq!(rec.det_ptr.load(Ordering::Relaxed), orig_ptr);
    assert_eq!(rec.roi_ptr.load(Ordering::Relaxed), orig_ptr);
    assert_eq!(obs.image.as_ref().unwrap().data.as_ptr() as usize, orig_ptr);
    assert_eq!(obs.detections.len(), 2);
    assert!(obs.detections.iter().all(|d| d.dino_feature.is_some()));
    assert_eq!(*rec.roi_batches.lock(), vec![2]);
}
