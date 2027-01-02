//! Pure-Rust LingTu Gateway Server (`lingtu_gateway`).
//!
//! Replaces the Python FastAPI Gateway for `standard` and `camera` profiles with
//! zero-Python cold start, direct Zenoh/NavClient/PointCloudCodec/CameraSHM integration,
//! RFC 6455 WebSockets, SSE streaming, and optional reverse proxying to a semantic sidecar.

pub mod auth;
pub mod http_util;
pub mod mode_controller;
pub mod png;
pub mod proxy;
pub mod routes;
pub mod state;
pub mod static_ui;
pub mod ws;
pub mod yunzhuo_bridge;
pub mod zenoh_bridge;

use std::future::Future;
use std::path::PathBuf;
use std::sync::Arc;

use lingtu_follow_rt::backends::{AppearanceBackend, DetectorBackend};
use tokio::net::TcpListener;

pub use routes::build_router;
pub use state::{load_robot_camera_config, GatewayConfig, GatewayState, RuntimeBackend, DEFAULT_PORT};
pub use zenoh_bridge::{OfflineMockBackend, ZenohRuntimeBackend};

pub const CLI_USAGE: &str = "\
Usage: lingtu_gateway [OPTIONS]
  --host HOST                 Bind address (default: 0.0.0.0)
  --port PORT                 Bind port (default: 5050)
  --web-dist DIR              Static SPA web/dist directory
  --maps-dir DIR              Maps storage directory (default: data/maps)
  --modes-dir DIR             Mode YAML directory (default: config/system/modes)
  --robots-dir DIR            Robot configs root directory (default: config/robots)
  --recording-root DIR        Recordings storage directory (overrides LINGTU_RECORDING_ROOT)
  --inspection-dir DIR        Inspection storage directory (overrides LINGTU_INSPECTION_DIR)
  --whep-url URL              Local WHEP server URL (default: http://127.0.0.1:9090)
  --agent-upstream URL        Optional Python semantic AI sidecar base URL
  --cloud-gateway-url URL     DOSO cloud AI gateway base URL (overrides DOSO_VOICE_GATEWAY_URL)
  --brainstem-admin-url URL   Brainstem admin HTTP base URL (default: http://127.0.0.1:5054)
  --depth-shm NAME            Aligned depth POSIX SHM ring name (default: /lingtu_camera_depth)
  --vision-service-url URL    Shared HTTP vision service base URL
  --yolo-trt-engine FILE      Jetson TensorRT YOLO person engine path
  --dino-trt-engine FILE      Jetson TensorRT DINOv2 engine path
  --vlm-url URL               VLM OpenAI/chat completions URL
  --vlm-model MODEL           VLM model name for OpenAI chat completions
  --follow-distance M         Default person-following standoff distance in meters (default: 1.5)
  --follow-lost-timeout S     Lost target timeout in seconds (default: 5.0)
  --robot-model MODEL         Robot hardware model (overrides LINGTU_ROBOT_MODEL)
  --no-zenoh                  Run with deterministic offline mock backend (no Zenoh bus)
  --domain-id ID              Zenoh/DDS domain ID (default: 0)
  --api-key KEY               Optional API key (overrides LINGTU_API_KEY)
  --profile NAME              Hardware profile label (default: standard)
  --robot-name NAME           Robot display name (default: lingtu)
  --deadman-ms MS             Teleop deadman watchdog timeout in ms (default: 500)
  -h, --help                  Show this help message";

#[derive(Debug, PartialEq, Eq)]
pub enum CliParseError {
    Help(&'static str),
    Invalid(String),
}

pub fn parse_cli_args(args: &[String]) -> Result<GatewayConfig, CliParseError> {
    let mut cfg = GatewayConfig::default();
    let mut i = 0;
    while i < args.len() {
        let arg = args[i].as_str();
        let next = |idx: usize| -> Result<&str, CliParseError> {
            args.get(idx + 1)
                .map(String::as_str)
                .ok_or_else(|| CliParseError::Invalid(format!("missing value for {arg}")))
        };
        match arg {
            "--host" => {
                cfg.host = next(i)?.trim().to_owned();
                i += 2;
            }
            "--port" => {
                let raw = next(i)?;
                cfg.port = raw
                    .parse::<u16>()
                    .map_err(|_| CliParseError::Invalid(format!("invalid --port: {raw}")))?;
                i += 2;
            }
            "--web-dist" => {
                let raw = next(i)?.trim();
                cfg.web_dist = if raw.is_empty() || raw == "-" {
                    None
                } else {
                    Some(PathBuf::from(raw))
                };
                i += 2;
            }
            "--maps-dir" => {
                cfg.maps_dir = PathBuf::from(next(i)?.trim());
                i += 2;
            }
            "--modes-dir" => {
                cfg.modes_dir = PathBuf::from(next(i)?.trim());
                i += 2;
            }
            "--robots-dir" => {
                cfg.robots_dir = PathBuf::from(next(i)?.trim());
                i += 2;
            }
            "--recording-root" => {
                cfg.recording_root = PathBuf::from(next(i)?.trim());
                i += 2;
            }
            "--inspection-dir" => {
                cfg.inspection_dir = PathBuf::from(next(i)?.trim());
                i += 2;
            }
            "--whep-url" => {
                cfg.whep_url = next(i)?.trim().to_owned();
                i += 2;
            }
            "--agent-upstream" => {
                let raw = next(i)?.trim();
                cfg.agent_upstream = if raw.is_empty() || raw == "-" {
                    None
                } else {
                    Some(raw.to_owned())
                };
                i += 2;
            }
            "--cloud-gateway-url" => {
                let raw = next(i)?.trim();
                cfg.cloud_gateway_url = if raw.is_empty() || raw == "-" {
                    None
                } else {
                    Some(raw.to_owned())
                };
                i += 2;
            }
            "--brainstem-admin-url" => {
                let raw = next(i)?.trim();
                cfg.brainstem_admin_url = if raw.is_empty() || raw == "-" {
                    None
                } else {
                    Some(raw.to_owned())
                };
                i += 2;
            }
            "--robot-model" => {
                cfg.robot_model = next(i)?.trim().to_owned();
                i += 2;
            }
            "--depth-shm" => {
                cfg.depth_shm_name = next(i)?.trim().to_owned();
                i += 2;
            }
            "--vision-service-url" => {
                let raw = next(i)?.trim();
                cfg.vision_service_url = (!raw.is_empty() && raw != "-").then(|| raw.to_owned());
                i += 2;
            }
            "--yolo-trt-engine" => {
                let raw = next(i)?.trim();
                cfg.yolo_trt_engine = (!raw.is_empty() && raw != "-").then(|| PathBuf::from(raw));
                i += 2;
            }
            "--dino-trt-engine" => {
                let raw = next(i)?.trim();
                cfg.dino_trt_engine = (!raw.is_empty() && raw != "-").then(|| PathBuf::from(raw));
                i += 2;
            }
            "--vlm-url" => {
                let raw = next(i)?.trim();
                cfg.vlm_url = (!raw.is_empty() && raw != "-").then(|| raw.to_owned());
                i += 2;
            }
            "--vlm-model" => {
                cfg.vlm_model = next(i)?.trim().to_owned();
                i += 2;
            }
            "--follow-distance" => {
                let raw = next(i)?;
                cfg.follow_distance = raw
                    .parse::<f64>()
                    .map_err(|_| CliParseError::Invalid(format!("invalid --follow-distance: {raw}")))?;
                i += 2;
            }
            "--follow-lost-timeout" => {
                let raw = next(i)?;
                cfg.follow_lost_timeout_s = raw.parse::<f64>().map_err(|_| {
                    CliParseError::Invalid(format!("invalid --follow-lost-timeout: {raw}"))
                })?;
                i += 2;
            }
            "--no-zenoh" => {
                cfg.no_zenoh = true;
                i += 1;
            }
            "--domain-id" => {
                let raw = next(i)?;
                cfg.domain_id = raw
                    .parse::<u32>()
                    .map_err(|_| CliParseError::Invalid(format!("invalid --domain-id: {raw}")))?;
                i += 2;
            }
            "--api-key" => {
                let raw = next(i)?.trim();
                cfg.api_key = if raw.is_empty() {
                    None
                } else {
                    Some(raw.to_owned())
                };
                i += 2;
            }
            "--profile" => {
                cfg.profile = next(i)?.trim().to_owned();
                i += 2;
            }
            "--robot-name" => {
                cfg.robot_name = next(i)?.trim().to_owned();
                i += 2;
            }
            "--deadman-ms" => {
                let raw = next(i)?;
                cfg.teleop_deadman_ms = raw
                    .parse::<u64>()
                    .map_err(|_| CliParseError::Invalid(format!("invalid --deadman-ms: {raw}")))?;
                i += 2;
            }
            "-h" | "--help" => return Err(CliParseError::Help(CLI_USAGE)),
            other => return Err(CliParseError::Invalid(format!("unknown argument: {other}"))),
        }
    }
    Ok(cfg)
}

/// Creates a `GatewayState` backed by either live Zenoh or `OfflineMockBackend`.
pub fn build_state(config: GatewayConfig) -> Result<Arc<GatewayState>, String> {
    if config.no_zenoh {
        let mock = OfflineMockBackend::new();
        return Ok(GatewayState::new(config, mock));
    }
    let zenoh = ZenohRuntimeBackend::open(
        config.domain_id,
        config.camera_shm_name.clone(),
        config.recording_root.clone(),
    )?;
    let state = GatewayState::new(config, zenoh.clone());
    state.mode_controller.recover_live_mode(&state);
    zenoh.start_subscriptions(Arc::clone(&state));
    Ok(state)
}

/// Serves the gateway router on an already-bound `TcpListener` until `shutdown` resolves.
pub async fn serve_listener<F>(
    listener: TcpListener,
    state: Arc<GatewayState>,
    shutdown: F,
) -> std::io::Result<()>
where
    F: Future<Output = ()> + Send + 'static,
{
    let rt_handle = tokio::runtime::Handle::current();
    state.follow.start_watchdog(&rt_handle);
    {
        let wd_state = Arc::clone(&state);
        rt_handle.spawn(async move {
            let mut interval = tokio::time::interval(std::time::Duration::from_millis(250));
            loop {
                interval.tick().await;
                if wd_state.is_shutting_down() {
                    break;
                }
                if let Some(action) =
                    wd_state.evaluate_waypoint_disconnect_policy(std::time::Instant::now())
                {
                    let exec_state = Arc::clone(&wd_state);
                    let _ = tokio::task::spawn_blocking(move || {
                        if let Err(err) = exec_state.apply_waypoint_disconnect_action(action) {
                            tracing::warn!(
                                error = %err,
                                "waypoint disconnect policy action failed"
                            );
                        }
                    })
                    .await;
                }
            }
        });
    }
    if let Some(ref remote) = state.follow_remote_vision {
        let probe_state = Arc::clone(&state);
        let probe_remote = Arc::clone(remote);
        rt_handle.spawn(async move {
            let mut prev_ready = probe_state.follow.detector_ready();
            loop {
                if probe_state.is_shutting_down() {
                    break;
                }
                match probe_remote.probe_health().await {
                    Ok(_) => {
                        probe_state.follow.refresh_capabilities();
                    }
                    Err(err) => {
                        tracing::debug!("remote vision /health probe pending: {err}");
                        if probe_remote.ready() {
                            probe_remote.set_capabilities(
                                false,
                                probe_remote.has_dino(),
                                probe_remote.has_clip(),
                                probe_remote.has_internal_tracker(),
                            );
                            probe_state.follow.refresh_capabilities();
                        }
                    }
                }
                let now_ready = probe_state.follow.detector_ready();
                if now_ready != prev_ready {
                    tracing::info!(
                        detector_ready = now_ready,
                        "remote vision detector readiness transitioned"
                    );
                    prev_ready = now_ready;
                }
                let delay = if now_ready {
                    std::time::Duration::from_secs(10)
                } else {
                    std::time::Duration::from_secs(2)
                };
                tokio::time::sleep(delay).await;
            }
        });
    }
    if state.backend.is_live_zenoh() && state.follow.detector().is_some() {
        let pose_state = Arc::clone(&state);
        let mut intake_cfg = lingtu_follow_rt::LiveIntakeConfig {
            domain_id: state.config.domain_id,
            color_shm_name: state.config.camera_shm_name.clone(),
            depth_shm_name: state.config.depth_shm_name.clone(),
            pose_map_provider: Some(Arc::new(move || pose_state.live_pose_map_snapshot())),
            ..Default::default()
        };
        if let Some((ext, intr)) =
            load_robot_camera_config(&state.config.robots_dir, &state.config.robot_model)
        {
            tracing::info!(
                "loaded camera extrinsics for robot_model='{}' (x={:.3}, y={:.3}, z={:.3}, roll={:.3}, pitch={:.3}, yaw={:.3})",
                state.config.robot_model,
                ext.x,
                ext.y,
                ext.z,
                ext.roll,
                ext.pitch,
                ext.yaw,
            );
            intake_cfg.extrinsics = ext;
            intake_cfg.default_intrinsics = intr;
        } else if !state.config.robot_model.trim().is_empty() {
            tracing::warn!(
                "no camera config found for robot_model='{}' under {}; using default CameraExtrinsics",
                state.config.robot_model,
                state.config.robots_dir.display(),
            );
        }
        let intake = lingtu_follow_rt::start_live_intake(
            intake_cfg,
            Arc::clone(&state.follow),
            &rt_handle,
        );
        *state.follow_intake.lock() = Some(intake);
    }
    yunzhuo_bridge::start_yunzhuo_bridge(Arc::clone(&state)).await;
    let app = build_router(Arc::clone(&state));
    let state_shutdown = Arc::clone(&state);
    let result = axum::serve(listener, app)
        .with_graceful_shutdown(async move {
            shutdown.await;
            state_shutdown.shutdown_async().await;
        })
        .await;
    state.shutdown_async().await;
    result
}
