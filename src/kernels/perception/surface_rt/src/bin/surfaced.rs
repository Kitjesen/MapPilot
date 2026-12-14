//! Pure-Rust `surfaced` daemon for live surface-semantics perception.
//!
//! Replaces the legacy Python terrain-semantics loop directly on `lingtu_zenoh_bus`:
//! - Synchronizes RGB-D images, CameraInfo, Odometry, `/tf` (`map->odom`), and `/slam/registered_cloud`
//! - Fast-path semantic segmentation + 3D projection (RGB-D + reflective-water ground fill + LiDAR)
//! - Non-blocking background VLM scene prior discovery
//! - Zenoh Queryable (`rt/perception/surface_semantics/query`) for status and live preference updates
//!   with instant cached-keyframe re-scoring (`LTSRST01` + rescored observation)
//! - Publishes binary `TerrainSample` batches to `rt/perception/semantic_terrain` consumed by `mapd`.

use std::collections::BTreeMap;
use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_map_core_rs::terrain_semantics::{encode_observation, DEFAULT_RESOLUTION_M};
use lingtu_surface_rt::backends::{
    HttpSegmenter, OpenAiVlmClient, OpenAiVlmConfig, SurfaceSegmenter, VlmPriorClient,
};
use lingtu_surface_rt::policy::{PreferenceStore, PreferenceUpdate, SurfaceRule};
use lingtu_surface_rt::project::{ProjectionConfig, RigidTransform};
use lingtu_surface_rt::{SensorSynchronizer, SurfacePipeline, SyncedFrame};
use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::qos::QosProfile;
use lingtu_zenoh_bus::{BusPublisher, BusSession};
use serde::Deserialize;
use serde_json::json;

const SEMANTIC_TERRAIN_WIRE_KEY: &str = "rt/perception/semantic_terrain";
const DEFAULT_QUERY_WIRE_KEY: &str = "rt/perception/surface_semantics/query";
const STATUS_WIRE_KEY: &str = "rt/perception/surface_semantics/status";

// CAD-nominal Go2 D435i optical->body extrinsic: [0.28, 0, 0.1] m, roll -100 deg, yaw -90 deg.
const DEFAULT_CAMERA_TO_BODY: [f64; 6] = [
    0.28,
    0.0,
    0.10,
    -1.745_329_251_994_329_5,
    0.0,
    -std::f64::consts::FRAC_PI_2,
];

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);

#[cfg(unix)]
extern "C" fn handle_signal(_sig: libc::c_int) {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
}

#[cfg(unix)]
fn install_signal_handlers() {
    unsafe {
        libc::signal(libc::SIGINT, handle_signal as *const () as usize);
        libc::signal(libc::SIGTERM, handle_signal as *const () as usize);
    }
}

#[cfg(not(unix))]
fn install_signal_handlers() {}

struct Options {
    domain_id: i32,
    seg_url: String,
    vlm_base_url: String,
    vlm_model: String,
    vlm_api_key_env: String,
    vlm_refresh_s: f64,
    prefs_file: Option<PathBuf>,
    status_file: Option<PathBuf>,
    stop_file: Option<PathBuf>,
    product: String,
    product_session_id: String,
    max_hz: f64,
    support_height_m: f64,
    stride: u32,
    camera_to_body: [f64; 6],
    query_topic: String,
    query_enabled: bool,
}

fn env_or(name: &str, fallback: &str) -> String {
    env::var(name)
        .ok()
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| fallback.to_owned())
}

fn parse_csv_pose6(raw: &str) -> Result<[f64; 6], String> {
    let parts: Vec<&str> = raw.split(',').map(str::trim).collect();
    if parts.len() != 6 {
        return Err(format!(
            "--camera-to-body expects 6 comma-separated floats (x,y,z,roll,pitch,yaw), got {}",
            parts.len()
        ));
    }
    let mut out = [0.0f64; 6];
    for (i, token) in parts.iter().enumerate() {
        let v: f64 = token
            .parse()
            .map_err(|_| format!("invalid --camera-to-body component '{token}'"))?;
        if !v.is_finite() {
            return Err("non-finite value in --camera-to-body".to_owned());
        }
        out[i] = v;
    }
    Ok(out)
}

fn transform_from_xyz_rpy(pose: [f64; 6]) -> RigidTransform {
    let [x, y, z, roll, pitch, yaw] = pose;
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    // Intrinsic ZYX = Rz(yaw) * Ry(pitch) * Rx(roll).
    let rot = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ];
    RigidTransform {
        rot,
        trans: [x, y, z],
    }
}

fn now_unix_ns_i64() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos().min(i64::MAX as u128) as i64)
        .unwrap_or(0)
}

fn write_text_atomic(path: &Path, text: &str) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("create_dir_all({}) failed: {e}", parent.display()))?;
        }
    }
    let tmp = path.with_extension(format!("tmp.{}", std::process::id()));
    fs::write(&tmp, text.as_bytes())
        .map_err(|e| format!("write({}) failed: {e}", tmp.display()))?;
    if let Err(err) = fs::rename(&tmp, path) {
        let _ = fs::remove_file(&tmp);
        return Err(format!("rename({} -> {}) failed: {err}", tmp.display(), path.display()));
    }
    Ok(())
}

impl Options {
    fn parse() -> Result<Option<Self>, String> {
        let status_file = env::var("LINGTU_SURFACE_STATUS_FILE")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty())
            .map(PathBuf::from)
            .or_else(|| {
                env::var("LINGTU_SESSION_ROOT")
                    .ok()
                    .map(|s| s.trim().to_owned())
                    .filter(|s| !s.is_empty())
                    .map(|root| PathBuf::from(root).join("surface.status.json"))
            });
        let mut opts = Self {
            domain_id: env::var("LINGTU_DDS_DOMAIN_ID")
                .ok()
                .and_then(|v| v.trim().parse::<i32>().ok())
                .unwrap_or(0),
            seg_url: env_or("LINGTU_SURFACE_SEG_URL", "http://127.0.0.1:18088"),
            vlm_base_url: env_or("OPENAI_BASE_URL", "https://api.openai.com/v1"),
            vlm_model: env_or("LINGTU_SURFACE_VLM_MODEL", "gpt-4o-mini"),
            vlm_api_key_env: "OPENAI_API_KEY".to_owned(),
            vlm_refresh_s: 3.0,
            prefs_file: env::var("LINGTU_SURFACE_PREFS_FILE")
                .ok()
                .map(|s| s.trim().to_owned())
                .filter(|s| !s.is_empty())
                .map(PathBuf::from),
            status_file,
            stop_file: None,
            product: env_or("LINGTU_PRODUCT", "persistent"),
            product_session_id: env_or("LINGTU_PRODUCT_SESSION_ID", "persistent"),
            max_hz: 10.0,
            support_height_m: 0.35,
            stride: 4,
            camera_to_body: DEFAULT_CAMERA_TO_BODY,
            query_topic: DEFAULT_QUERY_WIRE_KEY.to_owned(),
            query_enabled: true,
        };

        let mut args = env::args().skip(1);
        while let Some(arg) = args.next() {
            match arg.as_str() {
                "-h" | "--help" => {
                    println!(
                        "surfaced [--domain-id N] [--seg-url URL] [--vlm-base-url URL] \
                         [--vlm-model NAME] [--vlm-api-key-env ENV] [--vlm-refresh-s SEC] \
                         [--prefs-file PATH] [--status-file PATH] [--stop-file PATH] \
                         [--max-hz HZ] [--support-height-m M] [--stride N] \
                         [--camera-to-body X,Y,Z,R,P,Y] [--query-topic KEY] [--disable-query]"
                    );
                    return Ok(None);
                }
                "--domain-id" => {
                    let v = args.next().ok_or("--domain-id requires value")?;
                    opts.domain_id = v.parse().map_err(|_| format!("invalid --domain-id: {v}"))?;
                }
                "--seg-url" => {
                    opts.seg_url = args.next().ok_or("--seg-url requires value")?;
                }
                "--vlm-base-url" => {
                    opts.vlm_base_url = args.next().ok_or("--vlm-base-url requires value")?;
                }
                "--vlm-model" => {
                    opts.vlm_model = args.next().ok_or("--vlm-model requires value")?;
                }
                "--vlm-api-key-env" => {
                    opts.vlm_api_key_env = args.next().ok_or("--vlm-api-key-env requires value")?;
                }
                "--vlm-refresh-s" => {
                    let v = args.next().ok_or("--vlm-refresh-s requires value")?;
                    opts.vlm_refresh_s = v.parse().map_err(|_| format!("invalid --vlm-refresh-s: {v}"))?;
                }
                "--prefs-file" => {
                    opts.prefs_file = Some(PathBuf::from(args.next().ok_or("--prefs-file requires value")?));
                }
                "--status-file" => {
                    opts.status_file = Some(PathBuf::from(args.next().ok_or("--status-file requires value")?));
                }
                "--stop-file" => {
                    opts.stop_file = Some(PathBuf::from(args.next().ok_or("--stop-file requires value")?));
                }
                "--max-hz" => {
                    let v = args.next().ok_or("--max-hz requires value")?;
                    opts.max_hz = v.parse().map_err(|_| format!("invalid --max-hz: {v}"))?;
                }
                "--support-height-m" => {
                    let v = args.next().ok_or("--support-height-m requires value")?;
                    opts.support_height_m =
                        v.parse().map_err(|_| format!("invalid --support-height-m: {v}"))?;
                }
                "--stride" => {
                    let v = args.next().ok_or("--stride requires value")?;
                    opts.stride = v.parse().map_err(|_| format!("invalid --stride: {v}"))?;
                }
                "--camera-to-body" => {
                    let v = args.next().ok_or("--camera-to-body requires value")?;
                    opts.camera_to_body = parse_csv_pose6(&v)?;
                }
                "--query-topic" => {
                    opts.query_topic = args.next().ok_or("--query-topic requires value")?;
                }
                "--disable-query" => {
                    opts.query_enabled = false;
                }
                other => return Err(format!("unknown argument: {other}")),
            }
        }
        Ok(Some(opts))
    }
}

#[derive(Deserialize, Default)]
struct QueryRequest {
    #[serde(default)]
    op: String,
    #[serde(default)]
    avoid: Vec<String>,
    #[serde(default)]
    prefer: Vec<String>,
    #[serde(default)]
    allow: Vec<String>,
    #[serde(default)]
    labels: Option<BTreeMap<String, SurfaceRule>>,
    #[serde(default)]
    instruction: Option<String>,
    #[serde(default)]
    reset: bool,
}

fn dispatch_query(
    pipeline: &Arc<SurfacePipeline>,
    pub_terrain: &BusPublisher,
    pub_status: Option<&BusPublisher>,
    payload: &[u8],
) -> Result<Vec<u8>, String> {
    let req: QueryRequest = if payload.is_empty() {
        QueryRequest {
            op: "get_status".to_owned(),
            ..QueryRequest::default()
        }
    } else {
        serde_json::from_slice(payload).map_err(|e| format!("invalid query JSON: {e}"))?
    };

    let op = req.op.trim().to_ascii_lowercase();
    let has_pref_fields = !req.avoid.is_empty()
        || !req.prefer.is_empty()
        || !req.allow.is_empty()
        || req.labels.is_some()
        || req.instruction.is_some()
        || req.reset;

    let reply_json = match op.as_str() {
        "" if !has_pref_fields => pipeline.status_json(),
        "get_status" | "status" => pipeline.status_json(),
        "set_preferences" | "set_preference" | "" => {
            let now_ns = now_unix_ns_i64();
            let reply = pipeline.apply_preferences(
                PreferenceUpdate {
                    avoid: req.avoid,
                    prefer: req.prefer,
                    allow: req.allow,
                    labels: req.labels,
                    instruction: req.instruction,
                    reset: req.reset,
                },
                now_ns,
            )?;
            pub_terrain.publish_bytes(&reply.reset_packet)?;
            if !reply.rescored_samples.is_empty() {
                let batch = encode_observation(
                    &reply.rescored_samples,
                    now_ns,
                    DEFAULT_RESOLUTION_M,
                );
                pub_terrain.publish_bytes(&batch)?;
            }
            if let Some(status_pub) = pub_status {
                if let Ok(bytes) = serde_json::to_vec(&reply.status_json) {
                    let _ = status_pub.publish_bytes(&bytes);
                }
            }
            reply.status_json
        }
        other => return Err(format!("unsupported surface_semantics op '{other}'")),
    };

    serde_json::to_vec(&reply_json).map_err(|e| format!("serialize status failed: {e}"))
}

fn write_status_snapshot(
    path: Option<&PathBuf>,
    pipeline: &SurfacePipeline,
    ready: bool,
    product: &str,
    product_session_id: &str,
    last_written_err: &mut String,
) {
    let Some(path) = path else {
        return;
    };
    let mut payload = pipeline.status_json();
    if let Some(obj) = payload.as_object_mut() {
        obj.insert(
            "schema_version".to_owned(),
            json!("lingtu.surface.status.v1"),
        );
        obj.insert("process".to_owned(), json!("surfaced"));
        obj.insert("ready".to_owned(), json!(ready));
        obj.insert(
            "native_product".to_owned(),
            json!({
                "product": product,
                "product_session_id": product_session_id,
            }),
        );
    }
    if let Ok(text) = serde_json::to_string_pretty(&payload) {
        if let Err(err) = write_text_atomic(path, &text) {
            if *last_written_err != err {
                eprintln!("[surfaced] status-file write error: {err}");
                *last_written_err = err;
            }
        }
    }
}

fn drain_inputs(
    sub_info: &lingtu_zenoh_bus::TypedSubscriber<msg::CameraInfo>,
    sub_odom: &lingtu_zenoh_bus::TypedSubscriber<msg::Odometry>,
    sub_tf: &lingtu_zenoh_bus::TypedSubscriber<msg::TFMessage>,
    sub_cloud: &lingtu_zenoh_bus::TypedSubscriber<msg::PointCloud2>,
    sub_depth: &lingtu_zenoh_bus::TypedSubscriber<msg::Image>,
    sub_color: &lingtu_zenoh_bus::TypedSubscriber<msg::Image>,
    sync: &mut SensorSynchronizer,
) -> Option<SyncedFrame> {
    while let Ok(Some((info, _))) = sub_info.take() {
        sync.push_camera_info(&info);
    }
    for _ in 0..64 {
        match sub_tf.take() {
            Ok(Some((tf_msg, _))) => sync.push_tf(&tf_msg),
            _ => break,
        }
    }
    if let Ok(Some((odom, _, _))) = sub_odom.take_latest() {
        sync.push_odometry(&odom);
    }
    if let Ok(Some((cloud, _, _))) = sub_cloud.take_latest() {
        sync.push_lidar_cloud(&cloud);
    }
    let mut latest_frame = None;
    if let Ok(Some((depth, _, _))) = sub_depth.take_latest() {
        if let Some(f) = sync.push_depth(&depth) {
            latest_frame = Some(f);
        }
    }
    if let Ok(Some((color, _, _))) = sub_color.take_latest() {
        if let Some(f) = sync.push_color(&color) {
            latest_frame = Some(f);
        }
    }
    latest_frame
}

fn run_daemon(opts: Options) -> Result<(), String> {
    install_signal_handlers();

    let api_key = env::var(&opts.vlm_api_key_env)
        .ok()
        .map(|s| s.trim().to_owned())
        .unwrap_or_default();
    let vlm: Arc<dyn VlmPriorClient> = Arc::new(OpenAiVlmClient::new(OpenAiVlmConfig {
        base_url: opts.vlm_base_url.clone(),
        model: opts.vlm_model.clone(),
        api_key,
        timeout: Duration::from_secs(12),
        max_retries: 2,
        retry_backoff: Duration::from_millis(250),
        max_tokens: 450,
    }));
    let segmenter: Arc<dyn SurfaceSegmenter> = Arc::new(HttpSegmenter::new(
        &opts.seg_url,
        0.5,
        Duration::from_secs(3),
    ));

    let proj_cfg = ProjectionConfig {
        support_height_m: opts.support_height_m.clamp(0.10, 1.50),
        stride: opts.stride.max(1),
        ..Default::default()
    };

    let pipeline = Arc::new(SurfacePipeline::new(
        PreferenceStore::new(opts.prefs_file.clone()),
        segmenter,
        vlm,
        proj_cfg,
        Duration::from_secs_f64(opts.vlm_refresh_s.max(0.5)),
    ));

    let session = BusSession::open(opts.domain_id, None)?;
    let sub_color = session.declare_typed_subscriber::<msg::Image>(
        topics::CAMERA_COLOR.wire_key,
        topics::CAMERA_COLOR.qos,
    )?;
    let sub_depth = session.declare_typed_subscriber::<msg::Image>(
        topics::CAMERA_DEPTH.wire_key,
        topics::CAMERA_DEPTH.qos,
    )?;
    let sub_info = session.declare_typed_subscriber::<msg::CameraInfo>(
        topics::CAMERA_INFO.wire_key,
        topics::CAMERA_INFO.qos,
    )?;
    let sub_odom = session.declare_typed_subscriber::<msg::Odometry>(
        topics::ODOMETRY.wire_key,
        topics::ODOMETRY.qos,
    )?;
    let sub_tf =
        session.declare_typed_subscriber::<msg::TFMessage>(topics::TF.wire_key, topics::TF.qos)?;
    let sub_cloud = session.declare_typed_subscriber::<msg::PointCloud2>(
        topics::REGISTERED_CLOUD.wire_key,
        topics::REGISTERED_CLOUD.qos,
    )?;

    let pub_terrain = Arc::new(session.declare_publisher(
        SEMANTIC_TERRAIN_WIRE_KEY,
        QosProfile::Default,
    )?);
    let pub_status = Arc::new(session.declare_publisher(
        STATUS_WIRE_KEY,
        QosProfile::SystemStatus,
    )?);

    let _queryable = if opts.query_enabled {
        let pipe_q = Arc::clone(&pipeline);
        let terrain_q = Arc::clone(&pub_terrain);
        let status_q = Arc::clone(&pub_status);
        Some(session.declare_queryable(&opts.query_topic, move |_key, payload| {
            dispatch_query(&pipe_q, &terrain_q, Some(&status_q), payload)
        })?)
    } else {
        None
    };

    let camera_to_body = transform_from_xyz_rpy(opts.camera_to_body);
    let mut sync = SensorSynchronizer::new(camera_to_body, 0.001, 0.15, 0.50, 2.0);
    let min_period = Duration::from_secs_f64(1.0 / opts.max_hz.max(0.5));
    let mut last_process = Instant::now() - min_period;
    let mut last_status_pub = Instant::now() - Duration::from_secs(2);
    let mut last_err_log = String::new();
    let mut last_status_err = String::new();

    write_status_snapshot(
        opts.status_file.as_ref(),
        &pipeline,
        true,
        &opts.product,
        &opts.product_session_id,
        &mut last_status_err,
    );
    eprintln!(
        "[surfaced] started domain={} seg_url={} query={}",
        opts.domain_id,
        opts.seg_url,
        if opts.query_enabled {
            opts.query_topic.as_str()
        } else {
            "<disabled>"
        }
    );

    while !STOP_REQUESTED.load(Ordering::Relaxed) {
        if let Some(ref stop_path) = opts.stop_file {
            if stop_path.exists() {
                break;
            }
        }

        if let Some(frame) = drain_inputs(
            &sub_info,
            &sub_odom,
            &sub_tf,
            &sub_cloud,
            &sub_depth,
            &sub_color,
            &mut sync,
        ) {
            if last_process.elapsed() >= min_period {
                last_process = Instant::now();
                let stamp_ns = frame.stamp_ns;
                match pipeline.process_frame(frame) {
                    Ok(samples) => {
                        if !samples.is_empty() {
                            let bytes = encode_observation(
                                &samples,
                                stamp_ns,
                                DEFAULT_RESOLUTION_M,
                            );
                            if let Err(err) = pub_terrain.publish_bytes(&bytes) {
                                pipeline.record_runtime_error(err.clone());
                                eprintln!("[surfaced] publish failed: {err}");
                            }
                        }
                    }
                    Err(err) => {
                        if last_err_log != err {
                            eprintln!("[surfaced] segment/project error: {err}");
                            last_err_log = err;
                        }
                    }
                }
            }
        }

        if last_status_pub.elapsed() >= Duration::from_secs(1) {
            last_status_pub = Instant::now();
            if let Ok(bytes) = serde_json::to_vec(&pipeline.status_json()) {
                let _ = pub_status.publish_bytes(&bytes);
            }
            write_status_snapshot(
                opts.status_file.as_ref(),
                &pipeline,
                true,
                &opts.product,
                &opts.product_session_id,
                &mut last_status_err,
            );
        }

        thread::sleep(Duration::from_millis(10));
    }

    write_status_snapshot(
        opts.status_file.as_ref(),
        &pipeline,
        false,
        &opts.product,
        &opts.product_session_id,
        &mut last_status_err,
    );
    Ok(())
}

fn main() -> ExitCode {
    let opts = match Options::parse() {
        Ok(Some(o)) => o,
        Ok(None) => return ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("[surfaced] {err}");
            return ExitCode::from(2);
        }
    };
    if let Err(err) = run_daemon(opts) {
        eprintln!("[surfaced] fatal: {err}");
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_map_core_rs::terrain_semantics::decode_reset;
    use lingtu_surface_rt::backends::{SegMask, VlmPriorResult};
    use lingtu_surface_rt::png_codec::RgbImage;

    struct StubSeg;
    impl SurfaceSegmenter for StubSeg {
        fn segment(
            &self,
            rgb: &RgbImage,
            _labels: &BTreeMap<String, SurfaceRule>,
        ) -> Result<SegMask, String> {
            let n = (rgb.width * rgb.height) as usize;
            Ok(SegMask {
                width: rgb.width,
                height: rgb.height,
                vocab: vec!["grass".to_owned(), "dirt_path".to_owned()],
                argmax: vec![0; n],
                risk: vec![64; n],
                steppable: vec![255; n],
                preferred: vec![0; n],
                argmax_pct: BTreeMap::from([("grass".to_owned(), 100.0)]),
                infer_ms: 1.0,
            })
        }

        fn endpoint_label(&self) -> String {
            "stub://seg".to_owned()
        }
    }

    struct StubVlm;
    impl VlmPriorClient for StubVlm {
        fn configured(&self) -> bool {
            false
        }
        fn analyze(&self, _rgb: &RgbImage, _extra: &str) -> Result<VlmPriorResult, String> {
            Err("disabled".to_owned())
        }
    }

    #[test]
    fn euler_zyx_go2_nominal_looks_forward_and_down() {
        let tf = transform_from_xyz_rpy(DEFAULT_CAMERA_TO_BODY);
        let dir = tf.apply_dir([0.0, 0.0, 1.0]);
        assert!(dir[0] > 0.95, "optical +Z must point forward (+X): {dir:?}");
        assert!(dir[1].abs() < 1e-6, "nominal yaw=-pi/2 keeps zero lateral tilt: {dir:?}");
        assert!(dir[2] < -0.10, "optical +Z pitches downward (-Z): {dir:?}");
    }

    #[test]
    fn query_roundtrip_updates_preferences_and_emits_reset_over_zenoh() {
        let pipeline = Arc::new(SurfacePipeline::new(
            PreferenceStore::new(None),
            Arc::new(StubSeg),
            Arc::new(StubVlm),
            ProjectionConfig::default(),
            Duration::from_secs(5),
        ));

        let srv = BusSession::open(197, None).expect("open server session");
        let cli = BusSession::open(197, None).expect("open client session");
        let sub_terrain = cli
            .declare_subscriber(SEMANTIC_TERRAIN_WIRE_KEY, QosProfile::Default)
            .expect("subscribe terrain");
        let pub_terrain = Arc::new(
            srv.declare_publisher(SEMANTIC_TERRAIN_WIRE_KEY, QosProfile::Default)
                .expect("pub terrain"),
        );

        let pipe_q = Arc::clone(&pipeline);
        let terrain_q = Arc::clone(&pub_terrain);
        let _q = srv
            .declare_queryable(DEFAULT_QUERY_WIRE_KEY, move |_k, payload| {
                dispatch_query(&pipe_q, &terrain_q, None, payload)
            })
            .expect("declare queryable");

        let status_bytes = cli
            .get(DEFAULT_QUERY_WIRE_KEY, br#"{"op":"get_status"}"#, 2000)
            .expect("get_status query")
            .expect("some status reply");
        let status: serde_json::Value = serde_json::from_slice(&status_bytes).expect("parse status");
        assert_eq!(status["ok"], json!(true));
        assert_eq!(status["runtime"], json!("rust"));

        let update_bytes = cli
            .get(
                DEFAULT_QUERY_WIRE_KEY,
                br#"{"op":"set_preferences","avoid":["grass"],"prefer":["dirt_path"]}"#,
                2000,
            )
            .expect("set_preferences query")
            .expect("some update reply");
        let updated: serde_json::Value =
            serde_json::from_slice(&update_bytes).expect("parse updated");
        assert_eq!(updated["overrides"]["grass"]["risk"], json!(1.0));
        assert_eq!(updated["overrides"]["dirt_path"]["preferred_area"], json!(1.0));

        let sample = sub_terrain
            .wait_take(Duration::from_secs(2))
            .expect("expected LTSRST01 reset packet on terrain topic");
        let raw = sample.as_bytes();
        let reset_ts = decode_reset(&raw).expect("valid LTSRST01 reset packet");
        assert!(reset_ts > 0);
    }

    #[test]
    fn status_snapshot_writes_typed_readiness_fields() {
        let pipeline = SurfacePipeline::new(
            PreferenceStore::new(None),
            Arc::new(StubSeg),
            Arc::new(StubVlm),
            ProjectionConfig::default(),
            Duration::from_secs(5),
        );
        let dir = env::temp_dir().join(format!("lingtu-surfaced-status-{}", std::process::id()));
        let _ = fs::create_dir_all(&dir);
        let status_path = dir.join("surface.status.json");
        let mut last_err = String::new();

        write_status_snapshot(
            Some(&status_path),
            &pipeline,
            true,
            "nav",
            "22222222222222222222222222222222",
            &mut last_err,
        );
        assert!(last_err.is_empty(), "unexpected error: {last_err}");
        let raw = fs::read_to_string(&status_path).expect("read written status json");
        let parsed: serde_json::Value = serde_json::from_str(&raw).expect("parse status json");
        assert_eq!(parsed["schema_version"], json!("lingtu.surface.status.v1"));
        assert_eq!(parsed["process"], json!("surfaced"));
        assert_eq!(parsed["ready"], json!(true));
        assert_eq!(parsed["native_product"]["product"], json!("nav"));
        assert_eq!(
            parsed["native_product"]["product_session_id"],
            json!("22222222222222222222222222222222")
        );
        let _ = fs::remove_file(&status_path);
        let _ = fs::remove_dir(&dir);
    }
}
