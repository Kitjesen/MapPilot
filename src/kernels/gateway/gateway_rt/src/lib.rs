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

use tokio::net::TcpListener;

pub use routes::build_router;
pub use state::{GatewayConfig, GatewayState, RuntimeBackend, DEFAULT_PORT};
pub use zenoh_bridge::{OfflineMockBackend, ZenohRuntimeBackend};

pub const CLI_USAGE: &str = "\
Usage: lingtu_gateway [OPTIONS]
  --host HOST                 Bind address (default: 0.0.0.0)
  --port PORT                 Bind port (default: 5050)
  --web-dist DIR              Static SPA web/dist directory
  --maps-dir DIR              Maps storage directory (default: data/maps)
  --modes-dir DIR             Mode YAML directory (default: config/system/modes)
  --recording-root DIR        Recordings storage directory (overrides LINGTU_RECORDING_ROOT)
  --inspection-dir DIR        Inspection storage directory (overrides LINGTU_INSPECTION_DIR)
  --whep-url URL              Local WHEP server URL (default: http://127.0.0.1:8889)
  --agent-upstream URL        Optional Python semantic AI sidecar base URL
  --cloud-gateway-url URL     DOSO cloud AI gateway base URL (overrides DOSO_VOICE_GATEWAY_URL)
  --brainstem-admin-url URL   Brainstem admin HTTP base URL (default: http://127.0.0.1:5054)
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
