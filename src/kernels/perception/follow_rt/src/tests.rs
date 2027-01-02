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

// Verify zero-copy Arc<ImageBgr> identity through detect_arc -> encode_dino_rois -> obs.image.
#[tokio::test]
async fn zero_copy_arc_and_roi_dispatch() {
    use std::sync::atomic::{AtomicUsize, Ordering};

    struct PtrCaptureDetector {
        seen_ptr: AtomicUsize,
        dets: Vec<Detection2D>,
    }

    impl DetectorBackend for PtrCaptureDetector {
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
        ) -> crate::backends::BoxFuture<'a, Result<Vec<Detection2D>, String>> {
            panic!("detect_arc must be preferred over detect");
        }

        fn detect_arc<'a>(
            &'a self,
            bgr: Arc<ImageBgr>,
            _prompt: &'a str,
            _confidence: f32,
            _source_ts: f64,
            _stream_id: &'a str,
            _source_generation: u64,
        ) -> crate::backends::BoxFuture<'a, Result<Vec<Detection2D>, String>> {
            self.seen_ptr.store(bgr.data.as_ptr() as usize, Ordering::Relaxed);
            let out = self.dets.clone();
            Box::pin(async move { Ok(out) })
        }
    }

    struct PtrCaptureDino {
        seen_ptr: AtomicUsize,
        roi_calls: AtomicUsize,
        roi_batch_size: AtomicUsize,
    }

    impl AppearanceBackend for PtrCaptureDino {
        fn has_dino(&self) -> bool {
            true
        }

        fn encode_dino<'a>(
            &'a self,
            _crops_bgr: &'a [ImageBgr],
        ) -> crate::backends::BoxFuture<'a, Result<Vec<Vec<f32>>, String>> {
            panic!("encode_dino_rois must be preferred over encode_dino");
        }

        fn encode_dino_rois<'a>(
            &'a self,
            frame: Arc<ImageBgr>,
            bboxes: Vec<lingtu_follow_core::BBox2D>,
        ) -> crate::backends::BoxFuture<'a, Result<Vec<Vec<f32>>, String>> {
            self.seen_ptr.store(frame.data.as_ptr() as usize, Ordering::Relaxed);
            self.roi_calls.fetch_add(1, Ordering::Relaxed);
            self.roi_batch_size.store(bboxes.len(), Ordering::Relaxed);
            let n = bboxes.len();
            Box::pin(async move {
                Ok((0..n)
                    .map(|i| {
                        let mut v = vec![0.0_f32; 384];
                        v[i % 384] = 1.0;
                        v
                    })
                    .collect())
            })
        }
    }

    let bgr = striped_bgr(640, 480, true);
    let orig_ptr = bgr.data.as_ptr() as usize;
    let det_raw = Arc::new(PtrCaptureDetector {
        seen_ptr: AtomicUsize::new(0),
        dets: vec![
            Detection2D {
                bbox: [80.0, 90.0, 160.0, 320.0],
                score: 0.92,
                label: "person".into(),
                class_id: 0,
                track_id: None,
                dino_feature: None,
            },
            Detection2D {
                bbox: [360.0, 90.0, 440.0, 320.0],
                score: 0.90,
                label: "person".into(),
                class_id: 0,
                track_id: None,
                dino_feature: None,
            },
        ],
    });
    let dino_raw = Arc::new(PtrCaptureDino {
        seen_ptr: AtomicUsize::new(0),
        roi_calls: AtomicUsize::new(0),
        roi_batch_size: AtomicUsize::new(0),
    });
    let det: Arc<dyn DetectorBackend> = det_raw.clone();
    let app: Arc<dyn AppearanceBackend> = dino_raw.clone();
    let mut pipe =
        RgbDPerceptionPipeline::new(CameraExtrinsics::default(), "sess-zc", Some(pinholes()));
    let pose = RobotPose {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        yaw: 0.0,
        frame_id: "map".into(),
    };
    let obs = pipe
        .process_frame(
            bgr,
            Some(synthetic_depth(640, 480, 2000)),
            None,
            Some(pose),
            1,
            10.0,
            "person",
            0.45,
            Some(&det),
            Some(&app),
        )
        .await;
    assert_eq!(det_raw.seen_ptr.load(Ordering::Relaxed), orig_ptr);
    assert_eq!(dino_raw.seen_ptr.load(Ordering::Relaxed), orig_ptr);
    assert_eq!(dino_raw.roi_calls.load(Ordering::Relaxed), 1);
    assert_eq!(dino_raw.roi_batch_size.load(Ordering::Relaxed), 2);
    assert_eq!(obs.image.as_ref().unwrap().data.as_ptr() as usize, orig_ptr);
    assert_eq!(obs.detections.len(), 2);
    assert!(obs.detections.iter().all(|d| d.dino_feature.is_some()));
}
