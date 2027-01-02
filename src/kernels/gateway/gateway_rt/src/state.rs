//! Shared gateway runtime state with monotonic freshness tracking and pluggable backend.

use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Weak};
use std::time::{Duration, Instant};

use bytes::Bytes;
use lingtu_follow_core::{CameraIntrinsics, FollowConfig, GoalAdmissionUpdate};
use lingtu_follow_rt::backends::{
    AppearanceBackend, DetectorBackend, DosoGatewayVlmBackend, OpenAiVlmBackend,
    RemoteVisionBackend, TrtDinoBackend, TrtYoloBackend, VlmBackend,
};
use lingtu_follow_rt::{
    CameraExtrinsics, FollowGoalSink, FollowRuntime, FollowRuntimeConfig, LiveIntakeHandle,
};
use lingtu_cloud_ai::{
    ConversationStore, DosoAuthConfig, DosoGatewayClient, DosoGatewayConfig, RobotAgentRuntime,
    SpatialMemoryStore, DEFAULT_NAV_PURPOSE,
};
use lingtu_follow_core::DepthBuffer;
use lingtu_follow_rt::DepthShmReader;
use lingtu_pointcloud_codec::codec::{encode_v2_into, plan_v2_encode};
use lingtu_pointcloud_codec::LtCloudSceneCache;
use lingtu_recording_core_rs::recording_manager::{recording_state_name, RecordingState};
use lingtu_zenoh_bus::generated::enums;
use parking_lot::{Mutex, RwLock};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use tokio::sync::broadcast;

use crate::auth::AuthConfig;
use crate::http_util::{iso_now_utc, unix_now_s};
use crate::mode_controller::{ModeStatus, RuntimeModeController};
use crate::proxy::UpstreamTarget;
use crate::routes::agent::GatewayToolExecutor;
use crate::static_ui::StaticUi;
use crate::yunzhuo_bridge::{build_control_state, build_control_state_with, YunzhuoBridgeHandle};
use crate::zenoh_bridge::{check_recording_catalog_active, resolve_recording_root};

pub const DEFAULT_PORT: u16 = 5050;
pub const DEFAULT_TELEOP_DEADMAN_MS: u64 = 500;
pub const DEFAULT_FRESHNESS_SECS: u64 = 3;
pub const DEFAULT_TELEOP_MAX_LINEAR_MPS: f64 = 1.0;
pub const DEFAULT_TELEOP_MAX_YAW_RPS: f64 = 1.0;
pub const DEFAULT_SUPPORT_HEIGHT_M: f64 = 0.45;

pub fn mapd_query_timeout_ms(request: &Value) -> u64 {
    let action = request.get("action").and_then(Value::as_str).unwrap_or("");
    match action {
        "activate_map" | "save_map" => 10_000,
        "crop_pcd"
        | "import_pcd"
        | "set_stair"
        | "delete_stair"
        | "save_edited_source"
        | "preview_source_edits"
        | "edit_octomap_voxels" => 60_000,
        a if a.starts_with("build_") => 60_000,
        _ => 3_000,
    }
}

pub(crate) fn env_nonempty(keys: &[&str]) -> Option<String> {
    keys.iter().find_map(|key| {
        std::env::var(key)
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty())
    })
}

pub(crate) fn home_dir() -> Option<PathBuf> {
    env_nonempty(&["HOME", "USERPROFILE"]).map(PathBuf::from)
}

pub(crate) fn env_positive_f64(keys: &[&str], default: f64, min: f64, max: f64) -> f64 {
    env_nonempty(keys)
        .and_then(|raw| raw.parse::<f64>().ok())
        .filter(|v| v.is_finite() && *v > 0.0)
        .map_or(default, |v| v.clamp(min, max))
}

#[derive(Debug, Clone)]
pub struct GatewayConfig {
    pub host: String,
    pub port: u16,
    pub web_dist: Option<PathBuf>,
    pub maps_dir: PathBuf,
    pub modes_dir: PathBuf,
    pub robots_dir: PathBuf,
    pub recording_root: PathBuf,
    pub inspection_dir: PathBuf,
    pub whep_url: String,
    pub agent_upstream: Option<String>,
    pub cloud_gateway_url: Option<String>,
    pub cloud_gateway_token: Option<String>,
    pub brainstem_admin_url: Option<String>,
    pub robot_model: String,
    pub no_zenoh: bool,
    pub slam_status_path: Option<PathBuf>,
    pub domain_id: u32,
    pub api_key: Option<String>,
    pub camera_shm_name: String,
    pub depth_shm_name: String,
    pub vision_service_url: Option<String>,
    pub yolo_trt_engine: Option<PathBuf>,
    pub dino_trt_engine: Option<PathBuf>,
    pub vlm_url: Option<String>,
    pub vlm_model: String,
    pub vlm_api_key: Option<String>,
    pub follow_distance: f64,
    pub follow_lost_timeout_s: f64,
    pub teleop_deadman_ms: u64,
    pub teleop_max_linear_mps: f64,
    pub teleop_max_lateral_mps: f64,
    pub teleop_max_yaw_rps: f64,
    pub profile: String,
    pub robot_name: String,
}

fn default_inspection_dir() -> PathBuf {
    if let Some(p) = env_nonempty(&["LINGTU_INSPECTION_DIR"]) {
        return PathBuf::from(p);
    }
    match home_dir() {
        Some(h) => h.join("data").join("lingtu").join("inspection"),
        None => PathBuf::from("data/lingtu/inspection"),
    }
}

impl Default for GatewayConfig {
    fn default() -> Self {
        let whep_url = env_nonempty(&["LINGTU_WHEP_URL", "LINGTU_WEBRTC_URL"])
            .unwrap_or_else(|| "http://127.0.0.1:9090".to_owned());
        let agent_upstream = env_nonempty(&["LINGTU_AGENT_UPSTREAM_URL"]);
        let brainstem_admin_url =
            env_nonempty(&["LINGTU_BRAINSTEM_ADMIN_URL"]).filter(|s| s != "-");
        let robot_model = env_nonempty(&["LINGTU_ROBOT_MODEL"]).unwrap_or_default();
        let slam_status_path = env_nonempty(&["LINGTU_SLAM_STATUS_FILE", "LINGTU_SLAM_STATUS_JSON"])
            .map(PathBuf::from)
            .or_else(|| {
                (std::env::var("LINGTU_ENV").as_deref() == Ok("sim"))
                    .then(|| env_nonempty(&["LINGTU_SESSION_ROOT"]))
                    .flatten()
                    .map(|root| PathBuf::from(root).join("slam.status.json"))
            });
        let domain_id = env_nonempty(&["LINGTU_DDS_DOMAIN_ID"])
            .and_then(|s| s.parse::<u32>().ok())
            .unwrap_or(0);
        let maps_dir = env_nonempty(&["LINGTU_MAPS_DIR"])
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from("data/maps"));
        let modes_dir = PathBuf::from("config/system/modes");
        let robots_dir = env_nonempty(&["LINGTU_ROBOTS_DIR"])
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from("config/robots"));
        let recording_root = resolve_recording_root();
        let inspection_dir = default_inspection_dir();
        let web_dist = PathBuf::from("web/dist");
        let web_dist = web_dist.is_dir().then_some(web_dist);
        let profile = env_nonempty(&["LINGTU_PROFILE"]).unwrap_or_else(|| "standard".to_owned());
        let robot_name =
            env_nonempty(&["LINGTU_ROBOT_NAME"]).unwrap_or_else(|| "lingtu".to_owned());
        let camera_shm_name = env_nonempty(&["LINGTU_CAMERA_COLOR_SHM"])
            .unwrap_or_else(|| "/lingtu_camera_color".to_owned());
        let depth_shm_name = env_nonempty(&["LINGTU_CAMERA_DEPTH_SHM"])
            .unwrap_or_else(|| "/lingtu_camera_depth".to_owned());
        let vision_service_url = env_nonempty(&["LINGTU_VISION_URL"]);
        let yolo_trt_engine = env_nonempty(&["LINGTU_YOLO_TRT_ENGINE"]).map(PathBuf::from);
        let dino_trt_engine = env_nonempty(&["LINGTU_DINO_TRT_ENGINE"]).map(PathBuf::from);
        let vlm_url = env_nonempty(&["LINGTU_VLM_URL"]);
        let vlm_model = env_nonempty(&["LINGTU_VLM_MODEL"]).unwrap_or_default();
        let vlm_api_key = env_nonempty(&["LINGTU_VLM_API_KEY"]);
        let teleop_max_linear_mps = env_positive_f64(
            &["LINGTU_TELEOP_MAX_SPEED_MPS", "LINGTU_TELEOP_MAX_LINEAR_MPS"],
            DEFAULT_TELEOP_MAX_LINEAR_MPS,
            0.05,
            5.0,
        );
        let teleop_max_lateral_mps = env_positive_f64(
            &["LINGTU_TELEOP_MAX_LATERAL_MPS"],
            teleop_max_linear_mps,
            0.05,
            5.0,
        );
        let teleop_max_yaw_rps = env_positive_f64(
            &["LINGTU_TELEOP_MAX_YAW_RATE", "LINGTU_TELEOP_MAX_YAW_RPS"],
            DEFAULT_TELEOP_MAX_YAW_RPS,
            0.05,
            5.0,
        );
        let cloud_gateway_url = env_nonempty(&["DOSO_VOICE_GATEWAY_URL"]);
        let cloud_gateway_token =
            env_nonempty(&["DOSO_VOICE_GATEWAY_TOKEN", "DOSO_DEVICE_TOKEN"]);

        Self {
            host: "0.0.0.0".to_owned(),
            port: DEFAULT_PORT,
            web_dist,
            maps_dir,
            modes_dir,
            robots_dir,
            recording_root,
            inspection_dir,
            whep_url,
            agent_upstream,
            cloud_gateway_url,
            cloud_gateway_token,
            brainstem_admin_url,
            robot_model,
            no_zenoh: false,
            slam_status_path,
            domain_id,
            api_key: AuthConfig::from_env().api_key,
            camera_shm_name,
            depth_shm_name,
            vision_service_url,
            yolo_trt_engine,
            dino_trt_engine,
            vlm_url,
            vlm_model,
            vlm_api_key,
            follow_distance: 1.5,
            follow_lost_timeout_s: 5.0,
            teleop_deadman_ms: DEFAULT_TELEOP_DEADMAN_MS,
            teleop_max_linear_mps,
            teleop_max_lateral_mps,
            teleop_max_yaw_rps,
            profile,
            robot_name,
        }
    }
}

#[derive(Debug, Clone)]
pub struct SseEvent {
    pub seq: u64,
    pub event: String,
    pub data: Value,
    pub sse_json: Arc<str>,
    pub ws_json: Arc<str>,
}

#[derive(Serialize)]
struct SseEnvelope<'a> {
    #[serde(rename = "type")]
    event_type: &'a str,
    schema_version: u8,
    event_id: u64,
    seq: u64,
    ts: f64,
    data: &'a Value,
}

#[derive(Serialize)]
struct WsEnvelope<'a> {
    #[serde(rename = "type")]
    event_type: &'a str,
    seq: u64,
    data: &'a Value,
}

#[derive(Debug, Clone)]
pub struct GoalDispatch {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub yaw: Option<f64>,
    pub task_id: String,
    pub acceptance_radius_m: f64,
    pub max_speed_mps: f64,
    pub continue_motion: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CommandOutcome {
    pub accepted: bool,
    pub request_id: String,
    pub task_id: String,
    pub reason: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SlamRelocOutcome {
    pub success: bool,
    pub action: String,
    pub state: String,
    pub message: String,
    pub quality: f64,
    pub map_loaded: bool,
    pub track_against_map_supported: bool,
    pub track_against_map_enabled: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PlanPreviewOutcome {
    pub feasible: bool,
    pub start_valid: bool,
    pub reason: String,
    pub elapsed_ms: f64,
    pub planner: String,
    pub start: [f64; 3],
    pub goal: [f64; 3],
    pub path: Vec<[f64; 3]>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WaypointDispatchItem {
    pub id: String,
    pub label: String,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub yaw: Option<f64>,
    pub acceptance_radius_m: f64,
    pub max_speed_mps: f64,
    pub dwell_s: f64,
    pub pass_through: bool,
}

#[derive(Debug, Clone, Default)]
pub struct WaypointMissionCommand {
    pub client_id: String,
    pub task_id: String,
    pub request_id: String,
    pub kind: i32,
    pub loop_mode: i32,
    pub loop_count: u32,
    pub loop_interval_s: f64,
    pub failure_policy: i32,
    pub max_retries: u32,
    pub default_speed_mps: f64,
    pub default_radius_m: f64,
    pub optimize_order: bool,
    pub target_index: u32,
    pub reason: String,
    pub waypoints: Vec<WaypointDispatchItem>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WaypointCommandOutcome {
    pub accepted: bool,
    pub duplicate: bool,
    pub request_id: String,
    pub task_id: String,
    pub reason: String,
    pub waypoint_count: u32,
    pub current_index: u32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MultiPlanLegOutcome {
    pub leg_index: u32,
    pub feasible: bool,
    pub reason: String,
    pub distance_m: f64,
    pub path_start_index: u32,
    pub path_count: u32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MultiPlanPreviewOutcome {
    pub feasible: bool,
    pub start_valid: bool,
    pub reason: String,
    pub elapsed_ms: f64,
    pub total_distance_m: f64,
    pub planner: String,
    pub start: [f64; 3],
    pub ordered_indices: Vec<u32>,
    pub legs: Vec<MultiPlanLegOutcome>,
    pub path: Vec<[f64; 3]>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WaypointDisconnectPolicy {
    Continue,
    Pause,
    ReturnHome,
}

impl WaypointDisconnectPolicy {
    pub fn parse_name(raw: &str) -> Result<Self, &'static str> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "" | "continue" => Ok(Self::Continue),
            "pause" | "hold" => Ok(Self::Pause),
            "return_home" | "return" | "home" | "rtl" => Ok(Self::ReturnHome),
            _ => Err("disconnect_policy must be one of continue, pause, return_home"),
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Continue => "continue",
            Self::Pause => "pause",
            Self::ReturnHome => "return_home",
        }
    }
}

#[derive(Debug, Clone)]
pub struct WaypointDisconnectGuard {
    pub task_id: String,
    pub policy: WaypointDisconnectPolicy,
    pub holder: Option<String>,
    pub home_xyz: [f64; 3],
    pub home_yaw: Option<f64>,
    pub started_at: Instant,
    pub last_heartbeat_at: Instant,
    pub heartbeat_timeout: Option<Duration>,
    pub lease_was_active: bool,
    pub triggered: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub enum WaypointDisconnectAction {
    Pause {
        task_id: String,
    },
    ReturnHome {
        task_id: String,
        home_xyz: [f64; 3],
        home_yaw: Option<f64>,
    },
}

pub const WAYPOINT_CHECKPOINT_FILENAME: &str = "waypoint_checkpoint.json";
pub const WAYPOINT_CHECKPOINT_SCHEMA_VERSION: &str = "lingtu.waypoint_checkpoint.v1";

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WaypointCheckpointRecord {
    #[serde(default = "default_wp_cp_schema")]
    pub schema_version: String,
    pub task_id: String,
    #[serde(default)]
    pub map_name: String,
    pub waypoints: Vec<WaypointDispatchItem>,
    #[serde(default)]
    pub current_index: u32,
    #[serde(default)]
    pub current_loop: u32,
    #[serde(default = "default_wp_cp_loop_mode")]
    pub loop_mode: String,
    #[serde(default = "default_wp_cp_loop_count")]
    pub loop_count: u32,
    #[serde(default)]
    pub loop_interval_s: f64,
    #[serde(default = "default_wp_cp_failure_policy")]
    pub failure_policy: String,
    #[serde(default)]
    pub max_retries: u32,
    #[serde(default)]
    pub default_speed_mps: Option<f64>,
    #[serde(default)]
    pub default_radius_m: f64,
    #[serde(default)]
    pub reverse_leg: bool,
    #[serde(default)]
    pub returning_home: bool,
    #[serde(default)]
    pub home_xyz: [f64; 3],
    #[serde(default)]
    pub home_yaw: Option<f64>,
    #[serde(default)]
    pub completed_waypoints: u32,
    #[serde(default)]
    pub skipped_waypoints: u32,
    #[serde(default)]
    pub state: String,
    #[serde(default)]
    pub paused: bool,
    #[serde(default)]
    pub resumable: bool,
    #[serde(default = "default_wp_cp_disconnect_policy")]
    pub disconnect_policy: String,
    #[serde(default)]
    pub reason: String,
    #[serde(default)]
    pub updated_at: f64,
}

fn default_wp_cp_schema() -> String {
    WAYPOINT_CHECKPOINT_SCHEMA_VERSION.to_owned()
}
fn default_wp_cp_loop_mode() -> String {
    "once".to_owned()
}
fn default_wp_cp_loop_count() -> u32 {
    1
}
fn default_wp_cp_failure_policy() -> String {
    "stop".to_owned()
}
fn default_wp_cp_disconnect_policy() -> String {
    "continue".to_owned()
}

pub fn save_waypoint_checkpoint_file(
    path: &Path,
    cp: &WaypointCheckpointRecord,
) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create waypoint checkpoint dir: {e}"))?;
    }
    let tmp = path.with_file_name(format!(
        "{}.tmp.{}",
        WAYPOINT_CHECKPOINT_FILENAME,
        uuid::Uuid::new_v4().simple()
    ));
    let bytes = serde_json::to_vec_pretty(cp)
        .map_err(|e| format!("failed to serialize waypoint checkpoint: {e}"))?;
    std::fs::write(&tmp, &bytes)
        .map_err(|e| format!("failed to write temp waypoint checkpoint: {e}"))?;
    lingtu_inspection_core_rs::atomic_publish_file(&tmp, path)
}

pub fn load_waypoint_checkpoint_file(
    path: &Path,
) -> Result<Option<WaypointCheckpointRecord>, String> {
    match std::fs::read_to_string(path) {
        Ok(raw) => serde_json::from_str::<WaypointCheckpointRecord>(&raw)
            .map(Some)
            .map_err(|e| format!("corrupt waypoint checkpoint: {e}")),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(format!("failed to read waypoint checkpoint: {e}")),
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WaypointMissionSnapshot {
    pub task_id: String,
    pub state: i32,
    pub state_name: String,
    pub loop_mode: String,
    pub current_index: u32,
    pub waypoint_count: u32,
    pub completed_waypoints: u32,
    pub skipped_waypoints: u32,
    pub current_loop: u32,
    pub loop_count: u32,
    pub reverse_leg: bool,
    pub returning_home: bool,
    pub remaining_distance_m: f64,
    pub dwell_remaining_s: f64,
    pub current_waypoint_id: String,
    pub current_waypoint_label: String,
    pub reason: String,
    #[serde(default = "default_wp_cp_disconnect_policy")]
    pub disconnect_policy: String,
    pub waypoints: Vec<WaypointDispatchItem>,
    pub updated_at_s: f64,
}

impl WaypointMissionSnapshot {
    pub fn is_active(&self) -> bool {
        matches!(
            self.state,
            enums::WaypointMissionState::PLANNING
                | enums::WaypointMissionState::EXECUTING
                | enums::WaypointMissionState::DWELLING
                | enums::WaypointMissionState::PAUSED
                | enums::WaypointMissionState::WAITING_NEXT_LOOP
        )
    }

    pub fn to_json(&self) -> Value {
        json!({
            "active": self.is_active(),
            "task_id": self.task_id,
            "state": self.state_name,
            "state_code": self.state,
            "loop_mode": self.loop_mode,
            "current_index": self.current_index,
            "waypoint_count": self.waypoint_count,
            "completed_waypoints": self.completed_waypoints,
            "skipped_waypoints": self.skipped_waypoints,
            "current_loop": self.current_loop,
            "loop_count": self.loop_count,
            "reverse_leg": self.reverse_leg,
            "returning_home": self.returning_home,
            "remaining_distance_m": self.remaining_distance_m,
            "dwell_remaining_s": self.dwell_remaining_s,
            "current_waypoint_id": self.current_waypoint_id,
            "current_waypoint_label": self.current_waypoint_label,
            "reason": self.reason,
            "disconnect_policy": self.disconnect_policy,
            "waypoints": self.waypoints,
            "updated_at": self.updated_at_s,
        })
    }
}

pub fn waypoint_state_name(code: i32) -> &'static str {
    match code {
        enums::WaypointMissionState::PLANNING => "PLANNING",
        enums::WaypointMissionState::EXECUTING => "EXECUTING",
        enums::WaypointMissionState::DWELLING => "DWELLING",
        enums::WaypointMissionState::PAUSED => "PAUSED",
        enums::WaypointMissionState::WAITING_NEXT_LOOP => "WAITING_NEXT_LOOP",
        enums::WaypointMissionState::SUCCEEDED => "SUCCEEDED",
        enums::WaypointMissionState::FAILED => "FAILED",
        enums::WaypointMissionState::CANCELLED => "CANCELLED",
        _ => "IDLE",
    }
}

pub fn waypoint_loop_mode_name(code: i32) -> &'static str {
    match code {
        enums::WaypointLoopMode::LOOP => "loop",
        enums::WaypointLoopMode::PING_PONG => "ping_pong",
        enums::WaypointLoopMode::RETURN_HOME => "return_home",
        _ => "once",
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MapActivationOp {
    Stage,
    Restore,
    Clear,
}

/// Transport/daemon backend interface implemented by live Zenoh and offline mock runtimes.
pub trait RuntimeBackend: Send + Sync {
    fn is_live_zenoh(&self) -> bool;

    fn send_nav_goal(&self, req: &GoalDispatch) -> Result<CommandOutcome, String>;

    fn send_nav_simple(
        &self,
        kind: i32,
        task_id: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String>;

    fn wait_for_stop(&self, request_id: &str) -> Result<(), String>;

    fn configure_nav_mode(
        &self,
        control_mode: i32,
        teleop_local_planner: bool,
        map_id: &str,
        map_path: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String>;

    #[allow(clippy::too_many_arguments)]
    fn configure_nav_mode_with_epoch(
        &self,
        mode_name: &str,
        control_mode: i32,
        teleop_local_planner: bool,
        map_id: &str,
        map_path: &str,
        map_content_epoch: i64,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        let _ = (mode_name, map_content_epoch);
        self.configure_nav_mode(control_mode, teleop_local_planner, map_id, map_path, reason)
    }

    /// Best-effort async map prewarm in `navd` overlapped with `slamd` map load.
    fn prewarm_nav_map(
        &self,
        map_id: &str,
        map_path: &str,
        map_content_epoch: i64,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        let _ = (map_path, map_content_epoch, reason);
        Ok(CommandOutcome {
            accepted: true,
            request_id: String::new(),
            task_id: map_id.to_owned(),
            reason: "prewarm_noop".to_owned(),
        })
    }

    fn set_speed_limit(&self, max_speed_mps: f64, reason: &str) -> Result<CommandOutcome, String>;

    fn set_task_speed_limit(
        &self,
        task_id: &str,
        max_speed_mps: f64,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        let _ = task_id;
        self.set_speed_limit(max_speed_mps, reason)
    }

    fn switch_profile(&self, profile: &str, reason: &str) -> Result<CommandOutcome, String>;

    fn send_operator_control(
        &self,
        source_id: &str,
        epoch: u64,
        seq: u64,
        action: i32,
        ttl_ms: u32,
        reason: &str,
    ) -> Result<CommandOutcome, String>;

    #[allow(clippy::too_many_arguments)]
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
    ) -> Result<(), String>;

    fn send_explore_command(
        &self,
        kind: i32,
        exploration_run_id: &str,
        product_session_id: &str,
        route: &str,
        map_id: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String>;

    fn send_explore_start(
        &self,
        run_id: &str,
        product_session_id: &str,
        route: &str,
        map_id: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        self.send_explore_command(
            enums::ExplorationCommandKind::START,
            run_id,
            product_session_id,
            route,
            map_id,
            reason,
        )
    }

    fn send_explore_stop(
        &self,
        run_id: &str,
        product_session_id: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        self.send_explore_command(
            enums::ExplorationCommandKind::STOP,
            run_id,
            product_session_id,
            "",
            "",
            reason,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn send_explore_route(
        &self,
        kind: i32,
        exploration_run_id: &str,
        product_session_id: &str,
        route: &str,
        map_id: &str,
        map_content_epoch: i64,
        occupancy_path: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        let _ = (map_content_epoch, occupancy_path);
        self.send_explore_command(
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
    ) -> Result<SlamRelocOutcome, String>;

    fn mapd_query(&self, request: Value) -> Result<Option<Value>, String>;

    fn mapd_query_with_timeout(
        &self,
        request: Value,
        _timeout_ms: u64,
    ) -> Result<Option<Value>, String> {
        self.mapd_query(request)
    }

    fn map_activation(
        &self,
        op: MapActivationOp,
        map_id: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String>;

    fn map_activation_with_epoch(
        &self,
        op: MapActivationOp,
        map_id: &str,
        reason: &str,
    ) -> Result<(CommandOutcome, i64), String> {
        let out = self.map_activation(op, map_id, reason)?;
        Ok((out, if map_id.is_empty() { 0 } else { 1 }))
    }

    fn clear_cloud(&self) -> Result<(), String>;

    fn read_camera_jpeg(&self) -> Option<(Vec<u8>, u32, u32)>;

    /// Reads the latest camera frame only if newer than `last_key`, avoiding redundant copies/encodes.
    fn read_camera_jpeg_if_newer(&self, _last_key: &mut (u64, u64)) -> Option<(Bytes, u32, u32)> {
        self.read_camera_jpeg()
            .map(|(bytes, w, h)| (Bytes::from(bytes), w, h))
    }

    fn active_save_map_job(&self) -> Result<Option<String>, String> {
        Ok(None)
    }

    fn active_recording_state(&self) -> Option<String> {
        None
    }

    fn send_plan_preview(
        &self,
        x: f64,
        y: f64,
        z: f64,
        acceptance_radius_m: f64,
        timeout_s: f64,
    ) -> Result<PlanPreviewOutcome, String> {
        let _ = (acceptance_radius_m, timeout_s);
        Ok(PlanPreviewOutcome {
            feasible: true,
            start_valid: true,
            reason: "preview_ok".to_owned(),
            elapsed_ms: 0.5,
            planner: "toponav3d".to_owned(),
            start: [0.0, 0.0, 0.0],
            goal: [x, y, z],
            path: vec![[0.0, 0.0, 0.0], [x, y, z]],
        })
    }

    fn send_directed_exploration(
        &self,
        exploration_run_id: &str,
        product_session_id: &str,
        target: Option<(f64, f64, f64)>,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        let _ = (exploration_run_id, product_session_id, target, reason);
        Err("directed exploration unsupported by backend".to_owned())
    }

    fn send_inspection_command(
        &self,
        kind: i32,
        task_id: &str,
        route_id: &str,
        route_revision: u64,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        let _ = (kind, task_id, route_id, route_revision, reason);
        Err("inspection command unsupported by backend".to_owned())
    }

    fn send_waypoint_command(
        &self,
        req: &WaypointMissionCommand,
    ) -> Result<WaypointCommandOutcome, String> {
        let _ = req;
        Err("waypoint mission command unsupported by backend".to_owned())
    }

    fn send_multi_plan_preview(
        &self,
        waypoints: &[[f64; 3]],
        acceptance_radius_m: f64,
        optimize_order: bool,
        closed_loop: bool,
        timeout_s: f64,
    ) -> Result<MultiPlanPreviewOutcome, String> {
        let _ = (
            waypoints,
            acceptance_radius_m,
            optimize_order,
            closed_loop,
            timeout_s,
        );
        Err("multi-leg plan preview unsupported by backend".to_owned())
    }

    fn shutdown(&self) {}
}

#[derive(Debug, Clone)]
pub struct OdomSnapshot {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub yaw: f64,
    pub orientation: [f64; 4],
    pub vx: f64,
    pub vy: f64,
    pub wz: f64,
    pub frame_id: String,
    pub child_frame_id: String,
    pub stamp_s: f64,
    pub session_distance_m: f64,
    pub session_distance_source: Option<String>,
    pub last_dist_pos: Option<[f64; 3]>,
    pub updated_at: Option<Instant>,
}

impl Default for OdomSnapshot {
    fn default() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            yaw: 0.0,
            orientation: [0.0, 0.0, 0.0, 1.0],
            vx: 0.0,
            vy: 0.0,
            wz: 0.0,
            frame_id: String::new(),
            child_frame_id: String::new(),
            stamp_s: 0.0,
            session_distance_m: 0.0,
            session_distance_source: None,
            last_dist_pos: None,
            updated_at: None,
        }
    }
}

impl OdomSnapshot {
    pub fn is_fresh(&self, max_age: Duration) -> bool {
        self.updated_at.is_some_and(|t| t.elapsed() <= max_age)
    }

    pub fn age_ms(&self) -> Option<u64> {
        self.updated_at.map(|t| t.elapsed().as_millis() as u64)
    }
}

fn json_f64(v: &Value, key: &str) -> Option<f64> {
    v.get(key).and_then(Value::as_f64).filter(|x| x.is_finite())
}

fn json_u64(v: &Value, key: &str) -> Option<u64> {
    v.get(key).and_then(Value::as_u64)
}

fn json_bool(v: &Value, key: &str) -> Option<bool> {
    v.get(key).and_then(Value::as_bool)
}

fn json_str(v: &Value, key: &str) -> Option<String> {
    v.get(key)
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned)
}

const LOC_HEALTH_U64_KEYS: &[&str] = &["source_epoch", "map_frame_jump_sequence"];
const LOC_HEALTH_STR_KEYS: &[&str] = &["runtime_instance_id"];
const LOC_HEALTH_F64_KEYS: &[&str] = &["relocalization_quality"];
const LOC_HEALTH_VAL_KEYS: &[&str] = &["relocalization_progress", "global_mapping"];

const LOC_SLAM_RATE_KEYS: &[&str] = &[
    "imu_input_hz",
    "lidar_input_hz",
    "slam_tick_hz",
    "processed_scan_hz",
];
const LOC_SLAM_F64_KEYS: &[&str] = &[
    "status_target_hz",
    "imu_input_hz",
    "lidar_input_hz",
    "slam_tick_hz",
    "processed_scan_hz",
    "scan_start_s",
    "scan_end_s",
    "last_imu_s",
];
const LOC_SLAM_U64_KEYS: &[&str] = &[
    "imu_buffer",
    "lidar_buffer",
    "imu_batch",
    "dropped_lidar_frames",
    "dropped_imu_frames",
    "sync_wait_count",
    "imu_rollback_count",
    "lidar_rollback_count",
];
const LOC_SLAM_STR_KEYS: &[&str] = &[
    "registered_cloud_frame_id",
    "map_cloud_frame_id",
    "scene_mode",
];
const LOC_SLAM_BOOL_KEYS: &[&str] = &["map_frame_jump"];
const LOC_SLAM_VAL_KEYS: &[&str] = &["ltlio_velocity", "ltlio_degeneracy", "gnss_fusion_health"];
const LOC_DIAG_EXPORT_KEYS: &[&str] = &[
    "status_target_hz",
    "source_epoch",
    "imu_buffer",
    "lidar_buffer",
    "imu_batch",
    "dropped_lidar_frames",
    "dropped_imu_frames",
    "scan_start_s",
    "scan_end_s",
    "last_imu_s",
    "sync_wait_count",
    "imu_rollback_count",
    "lidar_rollback_count",
    "runtime_instance_id",
    "registered_cloud_frame_id",
    "map_cloud_frame_id",
    "scene_mode",
    "map_frame_jump",
    "map_frame_jump_sequence",
    "relocalization_progress",
    "relocalization_quality",
    "ltlio_velocity",
    "ltlio_degeneracy",
    "gnss_fusion_health",
    "global_mapping",
];

#[derive(Debug, Clone)]
pub struct LocalizationSnapshot {
    pub state: String,
    pub quality: f64,
    pub map_loaded: bool,
    pub map_name: Option<String>,
    pub message: String,
    pub track_against_map_supported: bool,
    pub track_against_map_enabled: bool,
    pub updated_at: Option<Instant>,
    pub backend: Option<String>,
    pub algorithm_profile: Option<String>,
    pub native_mode: Option<String>,
    pub global_map_state: Option<String>,
    pub reason: Option<String>,
    pub alive: Option<bool>,
    pub has_odom: Option<bool>,
    pub confidence: Option<f64>,
    pub registered_points: Option<u64>,
    pub map_points: Option<u64>,
    pub observation_sequence: Option<u64>,
    pub stamp_s: Option<f64>,
    pub snapshot_written_at_s: Option<f64>,
    pub relocalization_supported: Option<bool>,
    pub saved_map_relocalization_supported: Option<bool>,
    pub global_relocalization_supported: Option<bool>,
    pub relocalization_state: Option<String>,
    pub map_odom_tf: Option<Value>,
    pub map_tracking: Option<Value>,
    pub source_data_age_s: Option<f64>,
    pub map_odom_distance_m: Option<f64>,
    pub map_odom_distance_source: Option<String>,
    pub snapshot_updated_at: Option<Instant>,
    pub diag_fields: serde_json::Map<String, Value>,
}

impl Default for LocalizationSnapshot {
    fn default() -> Self {
        Self {
            state: "UNINITIALIZED".to_owned(),
            quality: 0.0,
            map_loaded: false,
            map_name: None,
            message: String::new(),
            track_against_map_supported: false,
            track_against_map_enabled: false,
            updated_at: None,
            backend: None,
            algorithm_profile: None,
            native_mode: None,
            global_map_state: None,
            reason: None,
            alive: None,
            has_odom: None,
            confidence: None,
            registered_points: None,
            map_points: None,
            observation_sequence: None,
            stamp_s: None,
            snapshot_written_at_s: None,
            relocalization_supported: None,
            saved_map_relocalization_supported: None,
            global_relocalization_supported: None,
            relocalization_state: None,
            map_odom_tf: None,
            map_tracking: None,
            source_data_age_s: None,
            map_odom_distance_m: None,
            map_odom_distance_source: None,
            snapshot_updated_at: None,
            diag_fields: serde_json::Map::new(),
        }
    }
}

impl LocalizationSnapshot {
    fn copy_diag_keys(
        &mut self,
        v: &Value,
        f64_keys: &[&str],
        u64_keys: &[&str],
        str_keys: &[&str],
        bool_keys: &[&str],
        val_keys: &[&str],
    ) {
        for &k in f64_keys {
            if let Some(n) = json_f64(v, k) {
                self.diag_fields.insert(k.to_owned(), json!(n));
            }
        }
        for &k in u64_keys {
            if let Some(n) = json_u64(v, k) {
                self.diag_fields.insert(k.to_owned(), json!(n));
            }
        }
        for &k in str_keys {
            if let Some(s) = json_str(v, k) {
                self.diag_fields.insert(k.to_owned(), Value::String(s));
            }
        }
        for &k in bool_keys {
            if let Some(b) = json_bool(v, k) {
                self.diag_fields.insert(k.to_owned(), Value::Bool(b));
            }
        }
        for &k in val_keys {
            if let Some(val) = v.get(k).filter(|val| !val.is_null()) {
                self.diag_fields.insert(k.to_owned(), val.clone());
            }
        }
    }

    /// Merge fields from a Zenoh `LOCALIZATION_HEALTH` JSON message or full snapshot.
    pub fn apply_health_json(&mut self, v: &Value) {
        if let Some(s) = json_str(v, "state") {
            self.state = s;
        }
        if let Some(q) = json_f64(v, "quality")
            .or_else(|| json_f64(v, "localization_quality"))
            .or_else(|| json_f64(v, "confidence"))
        {
            self.quality = q;
        }
        if let Some(c) = json_f64(v, "confidence").or_else(|| json_f64(v, "quality")) {
            self.confidence = Some(c);
        }
        if let Some(l) = json_bool(v, "map_loaded") {
            self.map_loaded = l;
        }
        if let Some(m) = v.get("message").and_then(Value::as_str) {
            self.message = m.to_owned();
        } else if let Some(m) = json_str(v, "last_relocalization_message") {
            self.message = m;
        }
        if let Some(m) = json_str(v, "mode") {
            self.native_mode = Some(m);
        }
        if let Some(r) = v.get("reason").and_then(Value::as_str) {
            let trimmed = r.trim();
            self.reason = (!trimmed.is_empty()).then(|| trimmed.to_owned());
        }
        if let Some(b) = json_str(v, "backend") {
            self.backend = Some(b);
        }
        if let Some(ts) = json_f64(v, "ts") {
            self.stamp_s = Some(ts);
        }
        if let Some(tf) = v.get("map_odom_tf") {
            self.map_odom_tf = (!tf.is_null()).then(|| tf.clone());
        }
        if let Some(tm) = v.get("track_against_map") {
            if let Some(obj) = tm.as_object() {
                self.track_against_map_supported = true;
                if let Some(en) = obj.get("enabled").and_then(Value::as_bool) {
                    self.track_against_map_enabled = en;
                }
                self.map_tracking = Some(tm.clone());
            }
        }
        if let Some(b) = json_bool(v, "relocalization_supported") {
            self.relocalization_supported = Some(b);
        }
        if let Some(b) = json_bool(v, "saved_map_relocalization_supported") {
            self.saved_map_relocalization_supported = Some(b);
        }
        if let Some(b) = json_bool(v, "global_relocalization_supported") {
            self.global_relocalization_supported = Some(b);
        }
        if let Some(s) = json_str(v, "relocalization_state") {
            self.relocalization_state = Some(s);
        }
        if let Some(gm_state) = v
            .get("global_mapping")
            .and_then(|gm| json_str(gm, "state"))
        {
            self.global_map_state = Some(gm_state);
        }
        self.copy_diag_keys(
            v,
            LOC_HEALTH_F64_KEYS,
            LOC_HEALTH_U64_KEYS,
            LOC_HEALTH_STR_KEYS,
            &[],
            LOC_HEALTH_VAL_KEYS,
        );
        self.updated_at = Some(Instant::now());
    }

    /// Merge fields from C++ `slamd` `/tmp/lingtu_slam_status.json` (`lingtu.slam.status_snapshot.v1`).
    pub fn apply_slam_status_json(&mut self, v: &Value) {
        self.apply_health_json(v);
        if let Some(b) = json_str(v, "backend") {
            self.algorithm_profile = Some(b);
        }
        if let Some(a) = json_bool(v, "alive") {
            self.alive = Some(a);
        }
        if let Some(h) = json_bool(v, "has_odom") {
            self.has_odom = Some(h);
        }
        if let Some(w) = json_f64(v, "snapshot_written_at_s") {
            self.snapshot_written_at_s = Some(w);
        }
        if let Some(s) = json_f64(v, "stamp_s") {
            self.stamp_s = Some(s);
        }
        if let Some(n) = json_u64(v, "registered_points") {
            self.registered_points = Some(n);
        }
        if let Some(n) = json_u64(v, "map_points") {
            self.map_points = Some(n);
        }
        if let Some(n) = json_u64(v, "observation_sequence") {
            self.observation_sequence = Some(n);
        }
        if let Some(gm_state) = v
            .get("global_mapping")
            .and_then(|gm| json_str(gm, "state"))
        {
            self.global_map_state = Some(gm_state);
        }
        if let Some(age) = json_f64(v, "source_data_age_s") {
            self.source_data_age_s = Some(age);
        }
        if let Some(mo) = v.get("map_odometry").filter(|m| m.is_object()) {
            if let Some(d) = json_f64(mo, "session_distance_m") {
                self.map_odom_distance_m = Some(d);
            }
            if let Some(src) = json_str(mo, "session_distance_source") {
                self.map_odom_distance_source = Some(src);
            }
        }
        self.copy_diag_keys(
            v,
            LOC_SLAM_F64_KEYS,
            LOC_SLAM_U64_KEYS,
            LOC_SLAM_STR_KEYS,
            LOC_SLAM_BOOL_KEYS,
            LOC_SLAM_VAL_KEYS,
        );
        self.snapshot_updated_at = Some(Instant::now());
    }
}

#[derive(Debug, Clone)]
pub struct NavSnapshot {
    pub control_mode: i32,
    pub teleop_local_planner: bool,
    pub lifecycle_state: i32,
    pub active_task_id: String,
    pub active_request_id: String,
    pub map_id: String,
    pub planning_state: i32,
    pub execution_state: i32,
    pub recovery_state: i32,
    pub progress: f32,
    pub authority: String,
    pub hold_reason: String,
    pub failure_code: String,
    pub physical_settled: bool,
    pub goal: Option<[f64; 4]>,
    pub global_path: Vec<[f64; 3]>,
    pub local_path: Vec<[f64; 3]>,
    /// Updated only by authoritative native `NavigationState` Zenoh callbacks.
    pub nav_state_updated_at: Option<Instant>,
    pub waypoint_mission: Option<WaypointMissionSnapshot>,
    pub updated_at: Option<Instant>,
}

impl Default for NavSnapshot {
    fn default() -> Self {
        Self {
            control_mode: enums::NavigationControlMode::TELEOP_AVOID,
            teleop_local_planner: true,
            lifecycle_state: enums::NavigationLifecycle::IDLE,
            active_task_id: String::new(),
            active_request_id: String::new(),
            map_id: String::new(),
            planning_state: enums::NavigationPlanningState::IDLE,
            execution_state: enums::NavigationExecutionState::IDLE,
            recovery_state: enums::NavigationRecoveryState::IDLE,
            progress: 0.0,
            authority: "operator".to_owned(),
            hold_reason: String::new(),
            failure_code: String::new(),
            physical_settled: false,
            goal: None,
            global_path: Vec::new(),
            local_path: Vec::new(),
            nav_state_updated_at: None,
            waypoint_mission: None,
            updated_at: None,
        }
    }
}

#[derive(Debug, Clone)]
pub struct SafetySnapshot {
    pub estop_latched: bool,
    pub estop_reason: String,
    pub estop_source: String,
    pub motors_enabled: bool,
    pub driver_connected: bool,
    pub driver_ready: bool,
    pub driver_lease_valid: bool,
    pub critical_fault: bool,
    pub zero_output: bool,
    pub fsm: String,
    pub driver_owner: String,
    pub driver_reason: String,
    pub active_profile: String,
    pub max_motor_temp_c: Option<f64>,
    pub battery_voltage_v: Option<f64>,
    pub battery_soc_pct: Option<f64>,
    pub roll_deg: Option<f64>,
    pub pitch_deg: Option<f64>,
    pub body_height_m: Option<f64>,
    pub body_height_active: bool,
    pub hw_estop_active: bool,
    pub fault_recoverable: bool,
    pub posture: String,
    pub gait: String,
    pub speed_scale: f64,
    pub speed_limit_mps: f64,
    pub updated_at: Option<Instant>,
}

impl Default for SafetySnapshot {
    fn default() -> Self {
        Self {
            estop_latched: false,
            estop_reason: String::new(),
            estop_source: String::new(),
            motors_enabled: false,
            driver_connected: false,
            driver_ready: false,
            driver_lease_valid: false,
            critical_fault: false,
            zero_output: true,
            fsm: "stand".to_owned(),
            driver_owner: "none".to_owned(),
            driver_reason: String::new(),
            active_profile: String::new(),
            max_motor_temp_c: None,
            battery_voltage_v: None,
            battery_soc_pct: None,
            roll_deg: None,
            pitch_deg: None,
            body_height_m: None,
            body_height_active: false,
            hw_estop_active: false,
            fault_recoverable: true,
            posture: "stand".to_owned(),
            gait: "trot".to_owned(),
            speed_scale: 1.0,
            speed_limit_mps: 1.0,
            updated_at: None,
        }
    }
}

impl SafetySnapshot {
    /// True when the driver can accept motion — either actively ready (`driver_ready`)
    /// or in healthy standby (connected, motors enabled, fault/estop-free, standing/walking,
    /// unpreempted owner, and no active arbitration/external-control block).
    pub fn driver_motion_available(&self) -> bool {
        if self.critical_fault || self.hw_estop_active {
            return false;
        }
        if self.driver_ready {
            return true;
        }
        let fsm = self.fsm.trim().to_ascii_lowercase();
        let owner = self.driver_owner.trim().to_ascii_lowercase();
        let reason = self.driver_reason.trim().to_ascii_lowercase();
        // DOSO Brainstem reports our own active gRPC lease as owner="grpc" with
        // driver_lease_valid=true; keep external gRPC preemptors (lease_valid=false) blocked.
        let owner_ok = matches!(owner.as_str(), "" | "none" | "driver")
            || (owner == "grpc" && self.driver_lease_valid);
        self.driver_connected
            && self.motors_enabled
            && matches!(fsm.as_str(), "standing" | "walking" | "stand")
            && owner_ok
            && !matches!(
                reason.as_str(),
                "ambiguous_cmd_vel_writers" | "external_control_selected"
            )
    }
}

#[derive(Debug, Clone)]
pub struct ExplorationSnapshot {
    pub active: bool,
    pub run_id: String,
    pub product_session_id: String,
    pub state: String,
    pub route: String,
    pub map_id: String,
    pub reason: String,
    pub frontier_count: Option<u64>,
    pub frontier_cells: Option<u64>,
    pub can_start: Option<bool>,
    pub blockers: Vec<String>,
    pub updated_at: Option<Instant>,
}

impl Default for ExplorationSnapshot {
    fn default() -> Self {
        Self {
            active: false,
            run_id: String::new(),
            product_session_id: String::new(),
            state: "idle".to_owned(),
            route: "live".to_owned(),
            map_id: String::new(),
            reason: String::new(),
            frontier_count: None,
            frontier_cells: None,
            can_start: None,
            blockers: Vec::new(),
            updated_at: None,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct MapRuntimeSnapshot {
    pub running: bool,
    pub live: bool,
    pub active_map_id: Option<String>,
    pub active_map_epoch: i64,
    pub reset_epoch: u64,
    pub observation_sequence: u64,
    pub generation: u64,
    pub live_points: u64,
    pub voxel_points: u64,
    pub save_job_active: bool,
    pub save_job_id: Option<String>,
    pub save_job_status: Option<String>,
    pub updated_at: Option<Instant>,
}

#[derive(Debug, Clone)]
pub struct RecordingSnapshot {
    pub state: String,
    pub session_id: Option<String>,
    pub active: bool,
    pub updated_at: Option<Instant>,
}

impl Default for RecordingSnapshot {
    fn default() -> Self {
        Self {
            state: "idle".to_owned(),
            session_id: None,
            active: false,
            updated_at: None,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct TeleopSnapshot {
    pub active_sessions: usize,
    pub active_source_id: Option<String>,
    pub authority_epoch: u64,
    pub last_vx: f64,
    pub last_vy: f64,
    pub last_wz: f64,
    pub deadman_active: bool,
    pub manual_mode: bool,
    pub last_cmd_at: Option<Instant>,
}

pub struct CloudStreamState {
    pub scene_cache: LtCloudSceneCache,
    pub latest_map_frame: Option<Bytes>,
    pub latest_scan_frame: Option<Bytes>,
    pub map_frame_id: String,
    pub epoch: u32,
    pub map_sequence: u32,
    pub scan_sequence: u32,
    pub map_point_count: usize,
    pub scan_point_count: usize,
    pub last_map_encode_at: Option<Instant>,
    pub updated_at: Option<Instant>,
}

impl Default for CloudStreamState {
    fn default() -> Self {
        Self {
            scene_cache: LtCloudSceneCache::new(0.15, 120_000, 1, 4, 2000),
            latest_map_frame: None,
            latest_scan_frame: None,
            map_frame_id: "map".to_owned(),
            epoch: 1,
            map_sequence: 0,
            scan_sequence: 0,
            map_point_count: 0,
            scan_point_count: 0,
            last_map_encode_at: None,
            updated_at: None,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct CameraSnapshotCache {
    pub latest_jpeg: Option<Bytes>,
    pub width: u32,
    pub height: u32,
    pub encoding: String,
    pub sequence: u64,
    pub updated_at: Option<Instant>,
}

#[derive(Debug, Clone, Serialize)]
pub struct ImuSample {
    pub seq: u64,
    pub stamp_s: f64,
    pub frame_id: String,
    pub orientation: [f64; 4],
    pub angular_velocity: [f64; 3],
    pub linear_acceleration: [f64; 3],
}

#[derive(Debug, Clone, Default)]
pub struct ImuSnapshot {
    pub latest: Option<ImuSample>,
    pub history: VecDeque<ImuSample>,
    pub seq: u64,
    pub updated_at: Option<Instant>,
}

impl ImuSnapshot {
    pub fn push(&mut self, mut sample: ImuSample) {
        self.seq = self.seq.saturating_add(1);
        sample.seq = self.seq;
        if self.history.len() >= 128 {
            self.history.pop_front();
        }
        self.history.push_back(sample.clone());
        self.latest = Some(sample);
        self.updated_at = Some(Instant::now());
    }
}

#[derive(Debug, Clone, Default)]
pub struct JointStateSnapshot {
    pub robot_model: String,
    pub names: Vec<String>,
    pub position: Vec<f64>,
    pub velocity: Vec<f64>,
    pub effort: Vec<f64>,
    pub stamp_s: f64,
    pub updated_at: Option<Instant>,
}

#[derive(Debug, Clone, Default)]
pub struct InspectionRuntimeSnapshot {
    pub state: i32,
    pub task_id: String,
    pub route_id: String,
    pub route_revision: u64,
    pub point_index: u32,
    pub point_count: u32,
    pub loop_index: u32,
    pub retry_count: u32,
    pub action: String,
    pub evidence_id: String,
    pub reason: String,
    pub updated_at: Option<Instant>,
}

#[derive(Debug, Clone, Default)]
pub struct LiveTelemetry {
    pub odom: OdomSnapshot,
    pub localization: LocalizationSnapshot,
    pub nav: NavSnapshot,
    pub safety: SafetySnapshot,
    pub exploration: ExplorationSnapshot,
    pub map_runtime: MapRuntimeSnapshot,
    pub recording: RecordingSnapshot,
    pub teleop: TeleopSnapshot,
    pub camera: CameraSnapshotCache,
    pub imu: ImuSnapshot,
    pub joints: JointStateSnapshot,
    pub inspection: InspectionRuntimeSnapshot,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RuntimeLogEntry {
    pub id: String,
    pub ts: f64,
    pub level: String,
    pub category: String,
    pub message: String,
    pub detail: String,
    pub source: String,
}

pub struct RuntimeLogBuffer {
    entries: Mutex<VecDeque<RuntimeLogEntry>>,
    max_entries: usize,
}

impl Default for RuntimeLogBuffer {
    fn default() -> Self {
        Self::new(500)
    }
}

impl RuntimeLogBuffer {
    pub fn new(max_entries: usize) -> Self {
        Self {
            entries: Mutex::new(VecDeque::with_capacity(max_entries.min(500))),
            max_entries: max_entries.max(50),
        }
    }

    pub fn record(
        &self,
        message: &str,
        level: &str,
        category: &str,
        detail: &str,
        source: &str,
    ) -> Option<RuntimeLogEntry> {
        let clean = message.trim();
        if clean.is_empty() {
            return None;
        }
        let norm_level = match level {
            "info" | "ok" | "warn" | "error" => level,
            _ => "info",
        };
        let norm_cat = match category {
            "nav" | "mode" | "task" | "safety" | "asset" | "system" => category,
            _ => "system",
        };
        let id = format!(
            "log-{}",
            &uuid::Uuid::new_v4().simple().to_string()[..10]
        );
        let entry = RuntimeLogEntry {
            id,
            ts: unix_now_s(),
            level: norm_level.to_owned(),
            category: norm_cat.to_owned(),
            message: clean.chars().take(240).collect(),
            detail: detail.trim().chars().take(160).collect(),
            source: if source.trim().is_empty() {
                "gateway".to_owned()
            } else {
                source.trim().chars().take(32).collect()
            },
        };
        let mut guard = self.entries.lock();
        if guard.len() >= self.max_entries {
            guard.pop_front();
        }
        guard.push_back(entry.clone());
        Some(entry)
    }

    pub fn query(
        &self,
        level: Option<&str>,
        category: Option<&str>,
        limit: usize,
    ) -> Vec<RuntimeLogEntry> {
        let bounded = limit.clamp(1, self.max_entries);
        let guard = self.entries.lock();
        guard
            .iter()
            .rev()
            .filter(|e| level.is_none_or(|l| e.level == l))
            .filter(|e| category.is_none_or(|c| e.category == c))
            .take(bounded)
            .cloned()
            .collect()
    }

    pub fn export_jsonl(&self) -> String {
        let guard = self.entries.lock();
        let mut out = String::new();
        for item in guard.iter() {
            if let Ok(line) = serde_json::to_string(item) {
                out.push_str(&line);
                out.push('\n');
            }
        }
        out
    }

    pub fn clear(&self) {
        self.entries.lock().clear();
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NavTaskRecord {
    pub task_id: String,
    pub request_id: String,
    pub state: String,
    pub goal: [f64; 4],
    pub acceptance_radius_m: f64,
    pub max_speed_mps: f64,
    pub created_at: f64,
    pub updated_at: f64,
    pub reason: String,
}

#[derive(Debug, Clone)]
pub struct ControlLease {
    pub lease_id: String,
    pub holder: String,
    pub expires_at: Instant,
    pub ttl_ms: u64,
}

pub struct ActiveTeleopSession {
    pub source_id: String,
    pub client_id: String,
    pub takeover_tx: Option<tokio::sync::oneshot::Sender<()>>,
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct MapPreviewCacheKey {
    pub map_name: String,
    pub content_epoch: i64,
    pub max_points: usize,
    pub voxel_mm: u32,
    pub file_len: u64,
    pub mtime_ns: u128,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct WaypointCheckpointKey {
    task_id: String,
    state: i32,
    current_index: u32,
    completed_count: u32,
    waypoint_len: usize,
    skipped_count: u32,
    current_loop: u32,
    reverse_leg: bool,
    returning_home: bool,
    disconnect_policy: String,
}

impl WaypointCheckpointKey {
    fn from_snapshot(snap: &WaypointMissionSnapshot) -> Self {
        Self {
            task_id: snap.task_id.clone(),
            state: snap.state,
            current_index: snap.current_index,
            completed_count: snap.completed_waypoints,
            waypoint_len: snap.waypoints.len(),
            skipped_count: snap.skipped_waypoints,
            current_loop: snap.current_loop,
            reverse_leg: snap.reverse_leg,
            returning_home: snap.returning_home,
            disconnect_policy: snap.disconnect_policy.clone(),
        }
    }
}

#[derive(Debug, Default)]
struct WaypointCheckpointSyncState {
    last_key: Option<WaypointCheckpointKey>,
    last_record: Option<WaypointCheckpointRecord>,
    generation: u64,
    preserved_rth_task_id: Option<String>,
    pending_write: Option<(PathBuf, WaypointCheckpointRecord, u64)>,
    worker_running: bool,
}

#[derive(Debug, Clone)]
pub struct MapPreviewCacheEntry {
    pub points: Arc<Vec<[f32; 3]>>,
    pub total_points: u64,
    pub content_epoch: i64,
    pub frame_id: String,
}

#[derive(Debug)]
pub struct MapPreviewLruCache {
    order: VecDeque<(MapPreviewCacheKey, MapPreviewCacheEntry)>,
    max_entries: usize,
    hits: u64,
    misses: u64,
}

impl Default for MapPreviewLruCache {
    fn default() -> Self {
        Self::new(8)
    }
}

impl MapPreviewLruCache {
    pub fn new(max_entries: usize) -> Self {
        Self {
            order: VecDeque::with_capacity(max_entries.max(1)),
            max_entries: max_entries.max(1),
            hits: 0,
            misses: 0,
        }
    }

    pub fn get(&mut self, key: &MapPreviewCacheKey) -> Option<MapPreviewCacheEntry> {
        if let Some(pos) = self.order.iter().position(|(k, _)| k == key) {
            let item = self.order.remove(pos)?;
            let entry = item.1.clone();
            self.order.push_back(item);
            self.hits = self.hits.saturating_add(1);
            Some(entry)
        } else {
            self.misses = self.misses.saturating_add(1);
            None
        }
    }

    pub fn insert(&mut self, key: MapPreviewCacheKey, entry: MapPreviewCacheEntry) {
        if let Some(pos) = self.order.iter().position(|(k, _)| k == &key) {
            self.order.remove(pos);
        }
        while self.order.len() >= self.max_entries {
            self.order.pop_front();
        }
        self.order.push_back((key, entry));
    }

    pub fn stats(&self) -> (u64, u64) {
        (self.hits, self.misses)
    }
}

#[derive(Debug, Clone, Default)]
pub struct BlackboxLocalState {
    pub active: bool,
    pub session_id: Option<String>,
    pub started_ns: u64,
    pub events: Vec<Value>,
}

pub const KFC1_MAGIC: u32 = 0x3143_464b; // "KFC1" LE
pub const PGT1_MAGIC: u32 = 0x3154_4750; // "PGT1" LE
const MAX_CACHED_KF_CHUNKS: usize = 16_384;

#[derive(Default)]
pub struct KeyframeMapState {
    pub session_epoch: u64,
    pub graph_revision: u64,
    pub loops: u32,
    pub optimizations: u32,
    pub chunks: Vec<Option<Bytes>>,
    pub latest_pose_table: Option<Bytes>,
}

pub struct GatewayState {
    pub config: GatewayConfig,
    pub started_at: Instant,
    pub session_id: String,
    pub product_session_id: String,
    pub auth: Arc<AuthConfig>,
    pub static_ui: StaticUi,
    pub whep_upstream: Option<UpstreamTarget>,
    pub agent_upstream: Option<UpstreamTarget>,
    pub cloud_ai: Option<Arc<DosoGatewayClient>>,
    pub cloud_agent: Option<Arc<RobotAgentRuntime>>,
    pub spatial_memory: Arc<SpatialMemoryStore>,
    pub conversations: Arc<ConversationStore>,
    pub camera_calibration: (CameraExtrinsics, Option<CameraIntrinsics>),
    depth_reader: Mutex<Option<DepthShmReader>>,
    pub latest_depth: Mutex<Option<(Arc<DepthBuffer>, Option<CameraIntrinsics>)>>,
    pub follow: Arc<FollowRuntime>,
    pub follow_coord_lock: tokio::sync::Mutex<()>,
    pub follow_remote_vision: Option<Arc<RemoteVisionBackend>>,
    pub follow_intake: Mutex<Option<LiveIntakeHandle>>,
    pub backend: Arc<dyn RuntimeBackend>,
    pub mode_controller: RuntimeModeController,
    pub yunzhuo: Arc<YunzhuoBridgeHandle>,
    pub runtime_logs: RuntimeLogBuffer,
    pub nav_tasks: RwLock<Vec<NavTaskRecord>>,
    pub map_operations: RwLock<Vec<Value>>,
    pub map_preview_cache: Arc<Mutex<MapPreviewLruCache>>,
    pub(crate) map_ground_cache: Arc<Mutex<crate::routes::navigation::MapGroundCache>>,
    configured_support_height_m: Option<f64>,
    pub blackbox_local: Mutex<BlackboxLocalState>,
    pub control_lease: RwLock<Option<ControlLease>>,
    pub last_lease_expired_at: Mutex<Option<Instant>>,
    pub waypoint_disconnect: Mutex<Option<WaypointDisconnectGuard>>,
    waypoint_checkpoint_sync: Arc<Mutex<WaypointCheckpointSyncState>>,
    waypoint_checkpoint_io: Arc<Mutex<()>>,
    pub active_teleop: Mutex<Option<ActiveTeleopSession>>,
    pub http_motion_epoch: u64,
    pub http_motion_seq: AtomicU64,
    pub telemetry: RwLock<LiveTelemetry>,
    pub cloud: Mutex<CloudStreamState>,
    pub kf_map: Mutex<KeyframeMapState>,
    pub event_tx: broadcast::Sender<SseEvent>,
    pub cloud_tx: broadcast::Sender<(u8, Bytes)>,
    pub kf_map_tx: broadcast::Sender<Bytes>,
    pub camera_tx: broadcast::Sender<Bytes>,
    camera_pump_active: AtomicBool,
    cloud_map_points: AtomicUsize,
    cloud_scan_points: AtomicUsize,
    cloud_epoch: AtomicU32,
    cloud_scan_seq: AtomicU32,
    cloud_updated_ms: AtomicU64,
    event_seq: AtomicU64,
    http_requests: AtomicU64,
    ws_connections: AtomicU64,
    shutdown_flag: AtomicBool,
}

impl GatewayState {
    pub fn new(config: GatewayConfig, backend: Arc<dyn RuntimeBackend>) -> Arc<Self> {
        let auth = Arc::new(AuthConfig {
            api_key: config.api_key.clone(),
        });
        let static_ui = StaticUi::new(config.web_dist.clone());
        let whep_upstream = UpstreamTarget::parse(&config.whep_url).ok();
        let agent_upstream = config
            .agent_upstream
            .as_deref()
            .and_then(|u| UpstreamTarget::parse(u).ok());
        let cloud_ai = build_cloud_ai_client(&config);
        let mode_controller =
            RuntimeModeController::load_with_sync(&config.modes_dir, !backend.is_live_zenoh());
        let yunzhuo = Arc::new(YunzhuoBridgeHandle::new());
        let runtime_logs = RuntimeLogBuffer::default();
        runtime_logs.record(
            "lingtu_gateway started",
            "info",
            "system",
            &format!("profile={} zenoh={}", config.profile, backend.is_live_zenoh()),
            "gateway",
        );
        let (event_tx, _) = broadcast::channel(256);
        let (cloud_tx, _) = broadcast::channel(32);
        let (kf_map_tx, _) = broadcast::channel(128);
        let (camera_tx, _) = broadcast::channel(4);

        let session_id = uuid::Uuid::new_v4().to_string();
        let product_session_id = std::env::var("LINGTU_PRODUCT_SESSION_ID")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| "persistent".to_owned());
        let configured_support_height_m = env_nonempty(&["LINGTU_NAV_TOPO_SUPPORT_HEIGHT_M"])
            .and_then(|raw| raw.parse::<f64>().ok())
            .filter(|v| v.is_finite() && (0.0..=3.0).contains(v))
            .or_else(|| load_robot_support_height_m(&config.robots_dir, &config.robot_model));
        let spatial_memory = Arc::new(SpatialMemoryStore::new(&config.maps_dir));
        let conversations = Arc::new(ConversationStore::new(config.maps_dir.join("_conversations")));
        let camera_calibration =
            load_robot_camera_config(&config.robots_dir, &config.robot_model)
                .unwrap_or_else(|| (CameraExtrinsics::default(), None));
        let depth_reader = DepthShmReader::new(&config.depth_shm_name).ok();

        Arc::new_cyclic(|weak: &Weak<Self>| {
            let sink: Arc<dyn FollowGoalSink> = Arc::new(GatewayFollowSink {
                state: weak.clone(),
            });
            let (follow, follow_remote_vision) =
                build_follow_runtime(&config, &product_session_id, sink, cloud_ai.as_ref());
            let cloud_agent = cloud_ai.as_ref().map(|client| {
                let exec = Arc::new(GatewayToolExecutor {
                    state: weak.clone(),
                });
                RobotAgentRuntime::new(Arc::clone(client), exec)
            });
            Self {
            config,
            started_at: Instant::now(),
            session_id,
            product_session_id,
            auth,
            static_ui,
            whep_upstream,
            agent_upstream,
            cloud_ai,
            cloud_agent,
            spatial_memory,
            conversations,
            camera_calibration,
            depth_reader: Mutex::new(depth_reader),
            latest_depth: Mutex::new(None),
            follow,
            follow_coord_lock: tokio::sync::Mutex::new(()),
            follow_remote_vision,
            follow_intake: Mutex::new(None),
            backend,
            mode_controller,
            yunzhuo,
            runtime_logs,
            nav_tasks: RwLock::new(Vec::new()),
            map_operations: RwLock::new(Vec::new()),
            map_preview_cache: Arc::new(Mutex::new(MapPreviewLruCache::default())),
            map_ground_cache: Arc::new(Mutex::new(
                crate::routes::navigation::MapGroundCache::default(),
            )),
            configured_support_height_m,
            blackbox_local: Mutex::new(BlackboxLocalState::default()),
            control_lease: RwLock::new(None),
            last_lease_expired_at: Mutex::new(None),
            waypoint_disconnect: Mutex::new(None),
            waypoint_checkpoint_sync: Arc::new(Mutex::new(WaypointCheckpointSyncState::default())),
            waypoint_checkpoint_io: Arc::new(Mutex::new(())),
            active_teleop: Mutex::new(None),
            http_motion_epoch: std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_nanos().min(u64::MAX as u128) as u64)
                .unwrap_or(1)
                .max(1),
            http_motion_seq: AtomicU64::new(1),
            telemetry: RwLock::new(LiveTelemetry::default()),
            cloud: Mutex::new(CloudStreamState::default()),
            kf_map: Mutex::new(KeyframeMapState::default()),
            event_tx,
            cloud_tx,
            kf_map_tx,
            camera_tx,
            camera_pump_active: AtomicBool::new(false),
            cloud_map_points: AtomicUsize::new(0),
            cloud_scan_points: AtomicUsize::new(0),
            cloud_epoch: AtomicU32::new(1),
            cloud_scan_seq: AtomicU32::new(0),
            cloud_updated_ms: AtomicU64::new(0),
            event_seq: AtomicU64::new(1),
            http_requests: AtomicU64::new(0),
            ws_connections: AtomicU64::new(0),
            shutdown_flag: AtomicBool::new(false),
            }
        })
    }

    pub fn record_http_request(&self) {
        self.http_requests.fetch_add(1, Ordering::Relaxed);
    }

    pub fn inc_ws_connections(&self) -> u64 {
        self.ws_connections.fetch_add(1, Ordering::Relaxed) + 1
    }

    pub fn dec_ws_connections(&self) {
        let _ = self
            .ws_connections
            .fetch_update(Ordering::Relaxed, Ordering::Relaxed, |v| v.checked_sub(1));
    }

    pub fn metrics_counts(&self) -> (u64, u64) {
        (
            self.http_requests.load(Ordering::Relaxed),
            self.ws_connections.load(Ordering::Relaxed),
        )
    }

    pub fn ingest_keyframe_chunk(&self, raw: Bytes) -> bool {
        if raw.len() < 52 {
            return false;
        }
        let magic = u32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]);
        if magic != KFC1_MAGIC {
            return false;
        }
        let epoch = u64::from_le_bytes(raw[4..12].try_into().unwrap());
        let kf_id = u32::from_le_bytes(raw[12..16].try_into().unwrap()) as usize;
        let pt_count = u32::from_le_bytes(raw[16..20].try_into().unwrap()) as usize;
        if kf_id >= MAX_CACHED_KF_CHUNKS
            || 52usize.checked_add(pt_count.saturating_mul(6)) != Some(raw.len())
        {
            return false;
        }
        {
            let mut guard = self.kf_map.lock();
            if guard.session_epoch != epoch {
                guard.session_epoch = epoch;
                guard.graph_revision = 0;
                guard.loops = 0;
                guard.optimizations = 0;
                guard.chunks.clear();
                guard.latest_pose_table = None;
            }
            if guard.chunks.len() <= kf_id {
                guard.chunks.resize(kf_id + 1, None);
            }
            guard.chunks[kf_id] = Some(raw.clone());
        }
        let _ = self.kf_map_tx.send(raw);
        true
    }

    pub fn ingest_pose_graph_table(&self, raw: Bytes) -> bool {
        if raw.len() < 32 {
            return false;
        }
        let magic = u32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]);
        if magic != PGT1_MAGIC {
            return false;
        }
        let epoch = u64::from_le_bytes(raw[4..12].try_into().unwrap());
        let rev = u64::from_le_bytes(raw[12..20].try_into().unwrap());
        let loops = u32::from_le_bytes(raw[20..24].try_into().unwrap());
        let opts = u32::from_le_bytes(raw[24..28].try_into().unwrap());
        let count = u32::from_le_bytes(raw[28..32].try_into().unwrap()) as usize;
        if 32usize.checked_add(count.saturating_mul(32)) != Some(raw.len()) {
            return false;
        }
        {
            let mut guard = self.kf_map.lock();
            if guard.session_epoch != epoch {
                guard.session_epoch = epoch;
                guard.chunks.clear();
            }
            guard.graph_revision = rev;
            guard.loops = loops;
            guard.optimizations = opts;
            guard.latest_pose_table = Some(raw.clone());
        }
        let _ = self.kf_map_tx.send(raw);
        true
    }

    pub fn snapshot_keyframe_map(&self) -> (Vec<Bytes>, Option<Bytes>) {
        let guard = self.kf_map.lock();
        let chunks = guard.chunks.iter().filter_map(|c| c.clone()).collect();
        (chunks, guard.latest_pose_table.clone())
    }

    pub fn is_shutting_down(&self) -> bool {
        self.shutdown_flag.load(Ordering::Relaxed)
    }

    pub async fn shutdown_async(&self) {
        self.shutdown_flag.store(true, Ordering::SeqCst);
        if let Some(intake) = self.follow_intake.lock().take() {
            intake.stop();
        }
        self.follow.shutdown();
        self.yunzhuo.shutdown().await;
        self.backend.shutdown();
    }

    pub fn uptime_s(&self) -> f64 {
        self.started_at.elapsed().as_secs_f64()
    }

    /// Refresh aligned D435i depth from POSIX SHM (when available) and sample a robust
    /// 5x5 median depth patch around normalized pixel `(u_norm, v_norm)`.
    pub fn sample_aligned_depth(
        &self,
        u_norm: f64,
        v_norm: f64,
    ) -> (Option<f64>, Option<CameraIntrinsics>) {
        let now_s = unix_now_s();
        let now_ns = (now_s * 1e9) as u64;
        if let Some(ref mut reader) = *self.depth_reader.lock() {
            if let Some(sample) = reader.read_latest(now_ns, 500_000_000) {
                *self.latest_depth.lock() = Some((sample.buffer, sample.intrinsics));
            }
        }
        let guard = self.latest_depth.lock();
        let Some((ref buf, ref intr)) = *guard else {
            return (None, None);
        };
        if buf.ts > 0.0 && (!buf.ts.is_finite() || (now_s - buf.ts) > 1.5) {
            return (None, intr.clone());
        }
        if !(u_norm.is_finite()
            && v_norm.is_finite()
            && (0.0..=1.0).contains(&u_norm)
            && (0.0..=1.0).contains(&v_norm)
            && buf.width >= 2
            && buf.height >= 2)
        {
            return (None, intr.clone());
        }
        let cx = ((buf.width - 1) as f64 * u_norm).round() as isize;
        let cy = ((buf.height - 1) as f64 * v_norm).round() as isize;
        let mut vals = Vec::with_capacity(25);
        for dy in -2..=2 {
            for dx in -2..=2 {
                let r = cy + dy;
                let c = cx + dx;
                if r >= 0 && c >= 0 && (r as u32) < buf.height && (c as u32) < buf.width {
                    if let Some(z) = buf.depth_m_at(r as usize, c as usize) {
                        if (0.25..=6.0).contains(&z) {
                            vals.push(z);
                        }
                    }
                }
            }
        }
        if vals.is_empty() {
            return (None, intr.clone());
        }
        vals.sort_by(|a, b| a.total_cmp(b));
        (Some(vals[vals.len() / 2]), intr.clone())
    }

    /// Snapshot map-frame robot pose and active map epoch directly from gateway telemetry
    /// so `lingtu_follow_rt` live intake avoids opening duplicate Zenoh subscriptions.
    pub fn live_pose_map_snapshot(&self) -> lingtu_follow_rt::LivePoseMapSnapshot {
        let tel = self.telemetry.read();
        let pose_map = if tel.odom.is_fresh(Duration::from_secs(DEFAULT_FRESHNESS_SECS)) {
            let (x, y, z, yaw, ori, frame_id) = Self::resolved_odom_pose(&tel);
            if frame_id == "map" {
                Some((
                    lingtu_follow_core::RobotPose {
                        x,
                        y,
                        z,
                        yaw,
                        frame_id: "map".to_owned(),
                    },
                    ori,
                ))
            } else {
                None
            }
        } else {
            None
        };
        let map_id = tel
            .map_runtime
            .active_map_id
            .clone()
            .unwrap_or_default();
        let content_epoch = tel.map_runtime.active_map_epoch;
        lingtu_follow_rt::LivePoseMapSnapshot {
            pose_map,
            map_id,
            content_epoch,
        }
    }

    pub(crate) fn mirror_follow_task_id(body: &mut Value) {
        if let Some(obj) = body.as_object_mut() {
            if let Some(fid) = obj
                .get("follow_task_id")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .map(str::to_owned)
            {
                obj.entry("task_id".to_owned()).or_insert_with(|| json!(fid));
            }
        }
    }

    pub(crate) fn ensure_ok_field(body: &mut Value) {
        let accepted = body.get("accepted").and_then(Value::as_bool).unwrap_or(false);
        if let Some(obj) = body.as_object_mut() {
            obj.entry("ok".to_owned()).or_insert_with(|| json!(accepted));
        }
    }

    fn follow_reject_json(code: &str) -> Value {
        json!({
            "ok": false,
            "accepted": false,
            "status": "rejected",
            "stage": "rejected",
            "mode": "follow",
            "error": code,
            "reason": code,
        })
    }

    /// Serialized follow start shared across HTTP `/api/v1/visual_servo` and cloud agent tools.
    pub async fn start_follow_coordinated(
        self: &Arc<Self>,
        target: &str,
        target_id: &str,
        request_id: &str,
        client_id: &str,
        require_confirmation: bool,
    ) -> Result<Value, (http::StatusCode, Value)> {
        let _guard = self.follow_coord_lock.lock().await;
        if self.is_estop_latched() {
            return Err((
                http::StatusCode::CONFLICT,
                Self::follow_reject_json("estop_latched"),
            ));
        }

        let tid = target_id.trim();
        let trimmed = target.trim();
        let effective_target = if trimmed.is_empty() && tid.is_empty() && require_confirmation {
            "person"
        } else {
            trimmed
        };

        if let Some(mut early) = self.follow.precheck_start_follow(
            effective_target,
            tid,
            request_id,
            client_id,
            require_confirmation,
        ) {
            Self::mirror_follow_task_id(&mut early);
            Self::ensure_ok_field(&mut early);
            return Ok(early);
        }

        if !self.follow.detector_ready() {
            return Err((
                http::StatusCode::SERVICE_UNAVAILABLE,
                Self::follow_reject_json("detector_unavailable"),
            ));
        }

        if let Some(blocker) = self.mode_controller.follow_mode_blocker() {
            return Err((http::StatusCode::CONFLICT, Self::follow_reject_json(blocker)));
        }

        if tid.is_empty() && !require_confirmation && !self.follow.can_select_follow_target() {
            return Err((
                http::StatusCode::CONFLICT,
                Self::follow_reject_json("target_selection_unavailable"),
            ));
        }

        // Keep `require_confirmation == true` in standby mode until operator confirms a target.
        let lease_token = if !require_confirmation {
            match self
                .mode_controller
                .acquire_follow_autonomy_mode(self, None)
                .await
            {
                Ok(tok) => tok,
                Err(code) => {
                    return Err((http::StatusCode::CONFLICT, Self::follow_reject_json(&code)));
                }
            }
        } else {
            None
        };

        let mut receipt = self
            .follow
            .start_follow(
                effective_target,
                tid,
                request_id,
                client_id,
                require_confirmation,
            )
            .await;

        let accepted_active = receipt["accepted"].as_bool() == Some(true)
            && receipt["terminal"].as_bool() != Some(true)
            && receipt["reason"].as_str() != Some("replayed");
        if let Some(tok) = lease_token {
            if accepted_active {
                if let Some(fid) = receipt["follow_task_id"].as_str() {
                    self.mode_controller.bind_follow_autonomy_task(&tok, fid);
                }
            } else {
                self.mode_controller
                    .restore_follow_standby_mode(self, Some(&tok), None, "follow_start_rejected")
                    .await;
            }
        }

        Self::mirror_follow_task_id(&mut receipt);
        Self::ensure_ok_field(&mut receipt);
        Ok(receipt)
    }

    /// Serialized follow cancel/stop with consistent `teleop_avoid` standby restoration.
    pub async fn stop_follow_coordinated(
        self: &Arc<Self>,
        follow_task_id: &str,
        product_session_id: &str,
        reason: &str,
    ) -> Value {
        self.stop_follow_coordinated_with_request(follow_task_id, product_session_id, reason, "")
            .await
    }

    pub(crate) async fn stop_follow_coordinated_with_request(
        self: &Arc<Self>,
        follow_task_id: &str,
        product_session_id: &str,
        reason: &str,
        request_id: &str,
    ) -> Value {
        let _guard = self.follow_coord_lock.lock().await;
        let fid = follow_task_id.trim();
        if !fid.is_empty() {
            let sess = if product_session_id.trim().is_empty() {
                self.product_session_id.as_str()
            } else {
                product_session_id.trim()
            };
            let mut res = self
                .follow
                .cancel_follow_task(fid, sess, reason, request_id)
                .await;
            if !self.follow.is_active_follow() {
                self.mode_controller
                    .restore_follow_standby_mode(self, None, Some(fid), reason)
                    .await;
            }
            Self::mirror_follow_task_id(&mut res);
            Self::ensure_ok_field(&mut res);
            return res;
        }

        if let Some((active_id, active_sess)) = self.follow.active_follow_ref() {
            let mut res = self
                .follow
                .cancel_follow_task(&active_id, &active_sess, reason, request_id)
                .await;
            if !self.follow.is_active_follow() {
                self.mode_controller
                    .restore_follow_standby_mode(self, None, Some(&active_id), reason)
                    .await;
            }
            if let Some(obj) = res.as_object_mut() {
                obj.insert("follow_task_id".to_owned(), json!(active_id));
                obj.insert("task_id".to_owned(), json!(active_id));
                obj.insert("product_session_id".to_owned(), json!(active_sess));
            }
            Self::ensure_ok_field(&mut res);
            return res;
        }

        let _ = self.follow.stop_servo("", &self.product_session_id).await;
        if !self.follow.is_active_follow() {
            self.mode_controller
                .restore_follow_standby_mode(self, None, None, reason)
                .await;
        }
        json!({
            "ok": true,
            "accepted": true,
            "status": "idle",
            "stage": "noop",
            "already_stopped": true,
            "mode": "stop",
            "servo_target": "stop",
        })
    }

    /// Configured body-center height above ground (env override -> robot.yaml -> default).
    pub fn support_height_m(&self) -> f64 {
        if let Some(h) = self.configured_support_height_m {
            return h;
        }
        let model = self.telemetry.read().joints.robot_model.clone();
        if !model.trim().is_empty() {
            if let Some(h) = load_robot_support_height_m(&self.config.robots_dir, &model) {
                return h;
            }
        }
        DEFAULT_SUPPORT_HEIGHT_M
    }

    pub fn is_estop_latched(&self) -> bool {
        self.telemetry.read().safety.estop_latched
    }

    /// Force open teleop WebSocket sessions to re-issue `CLAIM` before sending samples.
    pub fn invalidate_teleop_claims(&self) {
        let mut tel = self.telemetry.write();
        tel.teleop.authority_epoch = tel.teleop.authority_epoch.wrapping_add(1);
    }

    pub(crate) fn check_estop_clear(&self, action: &str) -> Result<(), axum::response::Response> {
        if self.is_estop_latched() {
            return Err(crate::http_util::error_response(
                http::StatusCode::CONFLICT,
                "estop_latched",
                format!("Cannot {action} while E-stop is latched"),
            ));
        }
        Ok(())
    }

    pub(crate) fn check_motion_gate(
        &self,
        client_id: Option<&str>,
        action: &str,
    ) -> Result<(), axum::response::Response> {
        self.check_control_lease(client_id)?;
        self.check_estop_clear(action)
    }

    fn active_control_lease(&self, now: Instant) -> Option<ControlLease> {
        {
            let guard = self.control_lease.read();
            match guard.as_ref() {
                Some(lease) if lease.expires_at > now => return Some(lease.clone()),
                None => return None,
                Some(_) => {}
            }
        }
        let mut guard = self.control_lease.write();
        if guard.as_ref().is_some_and(|l| l.expires_at <= now) {
            *guard = None;
            *self.last_lease_expired_at.lock() = Some(now);
            None
        } else {
            guard.clone()
        }
    }

    pub fn lease_json(&self) -> Value {
        let now = Instant::now();
        if let Some(lease) = self.active_control_lease(now) {
            let remaining_s = lease
                .expires_at
                .saturating_duration_since(now)
                .as_secs_f64();
            return json!({
                "active": true,
                "lease_id": lease.lease_id,
                "holder": lease.holder,
                "remaining_s": remaining_s,
                "ttl_ms": lease.ttl_ms,
            });
        }
        json!({
            "active": false,
            "lease_id": Value::Null,
            "holder": Value::Null,
            "remaining_s": 0.0,
            "ttl_ms": 0,
        })
    }

    /// Rejects non-emergency control commands when an active lease is held by another client.
    pub fn check_control_lease(
        &self,
        client_id: Option<&str>,
    ) -> Result<(), axum::response::Response> {
        let caller = client_id.map(str::trim).filter(|s| !s.is_empty());
        if let Some(lease) = self.active_control_lease(Instant::now()) {
            if caller != Some(lease.holder.as_str()) {
                return Err(crate::http_util::error_response(
                    http::StatusCode::FORBIDDEN,
                    "control_lease",
                    format!("Control lease is held by {}", lease.holder),
                ));
            }
        }
        Ok(())
    }

    pub fn waypoint_checkpoint_path(&self) -> PathBuf {
        self.config.inspection_dir.join(WAYPOINT_CHECKPOINT_FILENAME)
    }

    pub fn active_map_name_for_checkpoint(&self) -> String {
        {
            let tel = self.telemetry.read();
            let nav_map = tel.nav.map_id.trim();
            if !nav_map.is_empty() {
                return nav_map.to_owned();
            }
            if let Some(ref m) = tel.map_runtime.active_map_id {
                let t = m.trim();
                if !t.is_empty() {
                    return t.to_owned();
                }
            }
        }
        crate::routes::maps::read_active_map_file(&self.config.maps_dir).unwrap_or_default()
    }

    #[allow(clippy::too_many_arguments)]
    fn build_waypoint_checkpoint(
        &self,
        snap: &WaypointMissionSnapshot,
        map_name: String,
        waypoints: Vec<WaypointDispatchItem>,
        failure_policy: String,
        max_retries: u32,
        loop_interval_s: f64,
        default_speed_mps: Option<f64>,
        default_radius_m: f64,
        home_xyz: [f64; 3],
        home_yaw: Option<f64>,
        disconnect_policy: String,
    ) -> WaypointCheckpointRecord {
        WaypointCheckpointRecord {
            schema_version: WAYPOINT_CHECKPOINT_SCHEMA_VERSION.to_owned(),
            task_id: snap.task_id.clone(),
            map_name,
            waypoints,
            current_index: snap.current_index,
            current_loop: snap.current_loop,
            loop_mode: snap.loop_mode.clone(),
            loop_count: snap.loop_count,
            loop_interval_s,
            failure_policy,
            max_retries,
            default_speed_mps,
            default_radius_m,
            reverse_leg: snap.reverse_leg,
            returning_home: snap.returning_home,
            home_xyz,
            home_yaw,
            completed_waypoints: snap.completed_waypoints,
            skipped_waypoints: snap.skipped_waypoints,
            state: snap.state_name.clone(),
            paused: snap.state == enums::WaypointMissionState::PAUSED,
            resumable: snap.is_active(),
            disconnect_policy,
            reason: snap.reason.clone(),
            updated_at: snap.updated_at_s,
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn persist_waypoint_checkpoint_full(
        &self,
        snap: &WaypointMissionSnapshot,
        failure_policy: &str,
        max_retries: u32,
        loop_interval_s: f64,
        default_speed_mps: Option<f64>,
        default_radius_m: f64,
        home_xyz: [f64; 3],
        home_yaw: Option<f64>,
    ) {
        let cp = self.build_waypoint_checkpoint(
            snap,
            self.active_map_name_for_checkpoint(),
            snap.waypoints.clone(),
            failure_policy.to_owned(),
            max_retries,
            loop_interval_s,
            default_speed_mps,
            default_radius_m,
            home_xyz,
            home_yaw,
            snap.disconnect_policy.clone(),
        );
        let key = WaypointCheckpointKey::from_snapshot(snap);
        let my_gen = {
            let mut st = self.waypoint_checkpoint_sync.lock();
            st.generation = st.generation.saturating_add(1);
            st.last_key = Some(key);
            st.last_record = Some(cp.clone());
            st.preserved_rth_task_id = None;
            st.pending_write = None;
            st.generation
        };
        let path = self.waypoint_checkpoint_path();
        let _io = self.waypoint_checkpoint_io.lock();
        if self.waypoint_checkpoint_sync.lock().generation != my_gen {
            return;
        }
        if let Err(err) = save_waypoint_checkpoint_file(&path, &cp) {
            tracing::warn!(error = %err, "failed to persist waypoint checkpoint");
        }
    }

    pub fn clear_waypoint_checkpoint_file(&self) -> Result<bool, String> {
        let path = self.waypoint_checkpoint_path();
        {
            let mut st = self.waypoint_checkpoint_sync.lock();
            st.generation = st.generation.saturating_add(1);
            st.last_key = None;
            st.last_record = None;
            st.preserved_rth_task_id = None;
            st.pending_write = None;
        }
        let _io = self.waypoint_checkpoint_io.lock();
        match std::fs::remove_file(&path) {
            Ok(()) => Ok(true),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(false),
            Err(e) => Err(format!("failed to clear waypoint checkpoint: {e}")),
        }
    }

    fn prepare_waypoint_checkpoint_sync(
        &self,
        snap: &WaypointMissionSnapshot,
    ) -> Option<(PathBuf, WaypointCheckpointRecord, u64)> {
        let key = WaypointCheckpointKey::from_snapshot(snap);
        let cached_same = {
            let st = self.waypoint_checkpoint_sync.lock();
            if st.preserved_rth_task_id.as_deref() == Some(snap.task_id.as_str()) {
                return None;
            }
            if st.last_key.as_ref() == Some(&key) {
                return None;
            }
            st.last_record
                .as_ref()
                .filter(|c| c.task_id == snap.task_id)
                .cloned()
        };

        let path = self.waypoint_checkpoint_path();
        let existing_same = cached_same.or_else(|| {
            load_waypoint_checkpoint_file(&path)
                .ok()
                .flatten()
                .filter(|c| c.task_id == snap.task_id)
        });
        let same_task = existing_same.as_ref();
        let cp = self.build_waypoint_checkpoint(
            snap,
            same_task
                .map(|c| c.map_name.clone())
                .filter(|s| !s.is_empty())
                .unwrap_or_else(|| self.active_map_name_for_checkpoint()),
            if snap.waypoints.is_empty() {
                same_task.map(|c| c.waypoints.clone()).unwrap_or_default()
            } else {
                snap.waypoints.clone()
            },
            same_task
                .map(|c| c.failure_policy.clone())
                .unwrap_or_else(|| "stop".to_owned()),
            same_task.map(|c| c.max_retries).unwrap_or(0),
            same_task.map(|c| c.loop_interval_s).unwrap_or(0.0),
            same_task.and_then(|c| c.default_speed_mps),
            same_task.map(|c| c.default_radius_m).unwrap_or(0.0),
            same_task.map(|c| c.home_xyz).unwrap_or([0.0; 3]),
            same_task.and_then(|c| c.home_yaw),
            if !snap.disconnect_policy.is_empty() {
                snap.disconnect_policy.clone()
            } else {
                same_task
                    .map(|c| c.disconnect_policy.clone())
                    .unwrap_or_else(|| "continue".to_owned())
            },
        );

        let mut st = self.waypoint_checkpoint_sync.lock();
        if st.preserved_rth_task_id.as_deref() == Some(snap.task_id.as_str())
            || st.last_key.as_ref() == Some(&key)
        {
            return None;
        }
        st.generation = st.generation.saturating_add(1);
        let my_gen = st.generation;
        st.last_key = Some(key);
        st.last_record = Some(cp.clone());
        st.pending_write = None;
        Some((path, cp, my_gen))
    }

    pub fn sync_waypoint_checkpoint_from_snapshot(&self, snap: &WaypointMissionSnapshot) {
        let Some((path, cp, my_gen)) = self.prepare_waypoint_checkpoint_sync(snap) else {
            return;
        };
        let _io = self.waypoint_checkpoint_io.lock();
        if self.waypoint_checkpoint_sync.lock().generation != my_gen {
            return;
        }
        if let Err(err) = save_waypoint_checkpoint_file(&path, &cp) {
            tracing::warn!(error = %err, "failed to sync waypoint checkpoint");
        }
    }

    /// Offloads changed checkpoint writes off the hot Zenoh subscriber loop via a coalesced worker.
    pub fn sync_waypoint_checkpoint_from_snapshot_async(&self, snap: &WaypointMissionSnapshot) {
        let Some((path, cp, my_gen)) = self.prepare_waypoint_checkpoint_sync(snap) else {
            return;
        };
        let should_spawn = {
            let mut st = self.waypoint_checkpoint_sync.lock();
            if st.generation != my_gen {
                return;
            }
            st.pending_write = Some((path, cp, my_gen));
            if st.worker_running {
                false
            } else {
                st.worker_running = true;
                true
            }
        };
        if !should_spawn {
            return;
        }
        let sync_state = Arc::clone(&self.waypoint_checkpoint_sync);
        let io_lock = Arc::clone(&self.waypoint_checkpoint_io);
        let drain = move || loop {
            let next = {
                let mut st = sync_state.lock();
                match st.pending_write.take() {
                    Some(item) => Some(item),
                    None => {
                        st.worker_running = false;
                        None
                    }
                }
            };
            let Some((p, record, gen)) = next else {
                break;
            };
            let _io = io_lock.lock();
            if sync_state.lock().generation != gen {
                continue;
            }
            if let Err(err) = save_waypoint_checkpoint_file(&p, &record) {
                tracing::warn!(error = %err, "failed to async sync waypoint checkpoint");
            }
        };
        if let Ok(handle) = tokio::runtime::Handle::try_current() {
            handle.spawn_blocking(drain);
        } else if std::thread::Builder::new()
            .name("wp-checkpoint-io".to_owned())
            .spawn(drain)
            .is_err()
        {
            let mut st = self.waypoint_checkpoint_sync.lock();
            st.worker_running = false;
            if let Some((p, record, gen)) = st.pending_write.take() {
                drop(st);
                let _io = self.waypoint_checkpoint_io.lock();
                if self.waypoint_checkpoint_sync.lock().generation == gen {
                    let _ = save_waypoint_checkpoint_file(&p, &record);
                }
            }
        }
    }

    pub fn set_waypoint_disconnect_guard(&self, guard: Option<WaypointDisconnectGuard>) {
        *self.waypoint_disconnect.lock() = guard;
    }

    pub fn current_waypoint_disconnect_policy_name(&self) -> String {
        self.waypoint_disconnect
            .lock()
            .as_ref()
            .map(|g| g.policy.as_str().to_owned())
            .unwrap_or_else(|| "continue".to_owned())
    }

    fn update_waypoint_disconnect_guard(&self, caller: Option<&str>, rearm: bool) {
        let now = Instant::now();
        let mut guard = self.waypoint_disconnect.lock();
        if let Some(ref mut g) = *guard {
            let matches = match (
                g.holder.as_deref(),
                caller.map(str::trim).filter(|s| !s.is_empty()),
            ) {
                (Some(h), Some(c)) => h == c,
                _ => true,
            };
            if matches {
                if rearm {
                    g.triggered = false;
                    g.started_at = now;
                }
                g.last_heartbeat_at = now;
                if self.control_lease.read().as_ref().is_some_and(|l| l.expires_at > now) {
                    g.lease_was_active = true;
                }
            }
        }
    }

    pub fn touch_waypoint_heartbeat(&self, caller: Option<&str>) {
        self.update_waypoint_disconnect_guard(caller, false);
    }

    pub fn rearm_waypoint_disconnect_guard(&self, caller: Option<&str>) {
        self.update_waypoint_disconnect_guard(caller, true);
    }

    pub fn note_lease_released(&self, holder: &str) {
        let mut guard = self.waypoint_disconnect.lock();
        if let Some(ref mut g) = *guard {
            if g.holder.as_deref() == Some(holder) {
                g.lease_was_active = false;
            }
        }
    }

    /// Evaluates whether the active waypoint mission has experienced a client/lease
    /// disconnect timeout and should trigger `pause` or `return_home`.
    pub fn evaluate_waypoint_disconnect_policy(
        &self,
        now: Instant,
    ) -> Option<WaypointDisconnectAction> {
        let lease_live = self.active_control_lease(now).is_some();
        let lease_expired_at = *self.last_lease_expired_at.lock();

        let mission_running = {
            let tel = self.telemetry.read();
            tel.nav.waypoint_mission.as_ref().is_some_and(|m| {
                matches!(
                    m.state,
                    enums::WaypointMissionState::PLANNING
                        | enums::WaypointMissionState::EXECUTING
                        | enums::WaypointMissionState::DWELLING
                        | enums::WaypointMissionState::WAITING_NEXT_LOOP
                )
            })
        };

        let mut guard = self.waypoint_disconnect.lock();
        let g = guard.as_mut()?;
        if g.triggered || g.policy == WaypointDisconnectPolicy::Continue || !mission_running {
            return None;
        }
        let lease_timed_out = g.lease_was_active
            && !lease_live
            && lease_expired_at.is_some_and(|exp| exp >= g.started_at);
        let heartbeat_timed_out = g
            .heartbeat_timeout
            .is_some_and(|timeout| now.saturating_duration_since(g.last_heartbeat_at) >= timeout);
        if !(lease_timed_out || heartbeat_timed_out) {
            return None;
        }
        match g.policy {
            WaypointDisconnectPolicy::Continue => None,
            WaypointDisconnectPolicy::Pause => Some(WaypointDisconnectAction::Pause {
                task_id: g.task_id.clone(),
            }),
            WaypointDisconnectPolicy::ReturnHome => Some(WaypointDisconnectAction::ReturnHome {
                task_id: g.task_id.clone(),
                home_xyz: g.home_xyz,
                home_yaw: g.home_yaw,
            }),
        }
    }

    fn latch_waypoint_disconnect_triggered(&self, task_id: &str) {
        let mut guard = self.waypoint_disconnect.lock();
        if let Some(ref mut g) = *guard {
            if g.task_id == task_id {
                g.triggered = true;
            }
        }
    }

    pub fn apply_waypoint_disconnect_action(
        &self,
        action: WaypointDisconnectAction,
    ) -> Result<bool, String> {
        match action {
            WaypointDisconnectAction::Pause { task_id } => {
                let cmd = WaypointMissionCommand {
                    client_id: "gateway_disconnect_watchdog".to_owned(),
                    task_id: task_id.clone(),
                    request_id: format!("wp-disc-pause-{}", uuid::Uuid::new_v4().simple()),
                    kind: enums::WaypointCommandKind::PAUSE,
                    reason: "client_disconnect_pause".to_owned(),
                    ..Default::default()
                };
                let outcome = self.backend.send_waypoint_command(&cmd)?;
                if outcome.accepted {
                    self.latch_waypoint_disconnect_triggered(&task_id);
                    let updated_snap = {
                        let mut tel = self.telemetry.write();
                        if let Some(m) = tel.nav.waypoint_mission.as_mut() {
                            m.state = enums::WaypointMissionState::PAUSED;
                            m.state_name = "PAUSED".to_owned();
                            m.reason = "client_disconnect_pause".to_owned();
                            m.updated_at_s = unix_now_s();
                            Some(m.clone())
                        } else {
                            None
                        }
                    };
                    if let Some(ref snap) = updated_snap {
                        self.sync_waypoint_checkpoint_from_snapshot(snap);
                        self.emit_event("waypoint_mission", snap.to_json());
                    }
                    self.runtime_logs.record(
                        &format!("Waypoint mission {task_id} paused on client disconnect"),
                        "warn",
                        "nav",
                        "client_disconnect_pause",
                        "navigation",
                    );
                }
                Ok(outcome.accepted)
            }
            WaypointDisconnectAction::ReturnHome {
                task_id,
                home_xyz,
                home_yaw,
            } => {
                let rtl_task_id = format!("{task_id}-rth");
                // Flush the original mission checkpoint before dispatching -rth, then block -rth
                // status ticks from overwriting the preserved multi-waypoint checkpoint.
                let orig_snap = {
                    let tel = self.telemetry.read();
                    tel.nav
                        .waypoint_mission
                        .as_ref()
                        .filter(|m| m.task_id == task_id && !m.returning_home)
                        .cloned()
                };
                if let Some(ref snap) = orig_snap {
                    self.sync_waypoint_checkpoint_from_snapshot(snap);
                }
                self.waypoint_checkpoint_sync.lock().preserved_rth_task_id =
                    Some(rtl_task_id.clone());

                let home_wp = WaypointDispatchItem {
                    id: "home".to_owned(),
                    label: "断联返航".to_owned(),
                    x: home_xyz[0],
                    y: home_xyz[1],
                    z: home_xyz[2],
                    yaw: home_yaw,
                    acceptance_radius_m: 0.4,
                    max_speed_mps: 0.0,
                    dwell_s: 0.0,
                    pass_through: false,
                };
                let cmd = WaypointMissionCommand {
                    client_id: "gateway_disconnect_watchdog".to_owned(),
                    task_id: rtl_task_id.clone(),
                    request_id: format!("wp-disc-rth-{}", uuid::Uuid::new_v4().simple()),
                    kind: enums::WaypointCommandKind::START,
                    loop_mode: enums::WaypointLoopMode::ONCE,
                    loop_count: 1,
                    failure_policy: enums::WaypointFailurePolicy::STOP,
                    max_retries: 1,
                    default_radius_m: 0.4,
                    reason: "client_disconnect_return_home".to_owned(),
                    waypoints: vec![home_wp.clone()],
                    ..Default::default()
                };
                let outcome = match self.backend.send_waypoint_command(&cmd) {
                    Ok(o) => o,
                    Err(err) => {
                        let mut st = self.waypoint_checkpoint_sync.lock();
                        if st.preserved_rth_task_id.as_deref() == Some(rtl_task_id.as_str()) {
                            st.preserved_rth_task_id = None;
                        }
                        return Err(err);
                    }
                };
                if !outcome.accepted {
                    let mut st = self.waypoint_checkpoint_sync.lock();
                    if st.preserved_rth_task_id.as_deref() == Some(rtl_task_id.as_str()) {
                        st.preserved_rth_task_id = None;
                    }
                    return Ok(false);
                }
                self.latch_waypoint_disconnect_triggered(&task_id);
                if !outcome.task_id.is_empty() {
                    self.waypoint_checkpoint_sync.lock().preserved_rth_task_id =
                        Some(outcome.task_id.clone());
                }
                {
                    let snap = WaypointMissionSnapshot {
                        task_id: outcome.task_id.clone(),
                        state: enums::WaypointMissionState::PLANNING,
                        state_name: "PLANNING".to_owned(),
                        loop_mode: "return_home".to_owned(),
                        current_index: 0,
                        waypoint_count: 1,
                        completed_waypoints: 0,
                        skipped_waypoints: 0,
                        current_loop: 0,
                        loop_count: 1,
                        reverse_leg: false,
                        returning_home: true,
                        remaining_distance_m: 0.0,
                        dwell_remaining_s: 0.0,
                        current_waypoint_id: "home".to_owned(),
                        current_waypoint_label: "断联返航".to_owned(),
                        reason: "client_disconnect_return_home".to_owned(),
                        disconnect_policy: "return_home".to_owned(),
                        waypoints: vec![home_wp],
                        updated_at_s: unix_now_s(),
                    };
                    let snap_json = snap.to_json();
                    {
                        let mut tel = self.telemetry.write();
                        tel.nav.lifecycle_state = enums::NavigationLifecycle::PLANNING;
                        tel.nav.active_task_id = outcome.task_id.clone();
                        tel.nav.waypoint_mission = Some(snap);
                        tel.nav.updated_at = Some(Instant::now());
                    }
                    self.emit_event("waypoint_mission", snap_json);
                    self.runtime_logs.record(
                        &format!(
                            "Waypoint mission {task_id} triggered return_home ({rtl_task_id}) on client disconnect"
                        ),
                        "warn",
                        "nav",
                        "client_disconnect_return_home",
                        "navigation",
                    );
                }
                Ok(true)
            }
        }
    }

    pub fn sync_nav_task_from_nav_state(
        &self,
        task_id: &str,
        request_id: &str,
        lifecycle_state: i32,
        reason: &str,
    ) {
        if task_id.is_empty() && request_id.is_empty() {
            return;
        }
        let state_name = Self::nav_lifecycle_name(lifecycle_state);
        self.update_nav_task_record(task_id, request_id, state_name, reason);
    }

    pub fn nav_goal_state_name(code: i32) -> &'static str {
        match code {
            enums::NavigationGoalState::PLANNING => "PLANNING",
            enums::NavigationGoalState::PATH_ACTIVE => "EXECUTING",
            enums::NavigationGoalState::PAUSED => "PAUSED",
            enums::NavigationGoalState::REACHED => "SUCCESS",
            enums::NavigationGoalState::FAILED => "FAILED",
            enums::NavigationGoalState::CANCELLED => "CANCELLED",
            _ => "UNKNOWN",
        }
    }

    pub fn sync_nav_task_from_goal_status(
        &self,
        task_id: &str,
        request_id: &str,
        goal_state: i32,
        reason: &str,
    ) {
        if task_id.is_empty() && request_id.is_empty() {
            return;
        }
        let state_name = Self::nav_goal_state_name(goal_state);
        if state_name == "UNKNOWN" {
            return;
        }
        self.update_nav_task_record(task_id, request_id, state_name, reason);
    }

    fn update_nav_task_record(
        &self,
        task_id: &str,
        request_id: &str,
        state_name: &str,
        reason: &str,
    ) {
        let now = unix_now_s();
        let mut tasks = self.nav_tasks.write();
        if let Some(rec) = tasks.iter_mut().rev().find(|t| {
            (!request_id.is_empty() && t.request_id == request_id)
                || (!task_id.is_empty() && t.task_id == task_id)
        }) {
            rec.state = state_name.to_owned();
            rec.updated_at = now;
            if !reason.is_empty() {
                rec.reason = reason.to_owned();
            }
            return;
        }
        if !request_id.is_empty() || !task_id.is_empty() {
            if tasks.len() >= 100 {
                tasks.remove(0);
            }
            tasks.push(NavTaskRecord {
                task_id: task_id.to_owned(),
                request_id: request_id.to_owned(),
                state: state_name.to_owned(),
                goal: [0.0; 4],
                acceptance_radius_m: 0.0,
                max_speed_mps: 0.0,
                created_at: now,
                updated_at: now,
                reason: reason.to_owned(),
            });
        }
    }

    pub async fn active_save_map_job_async(self: &Arc<Self>) -> Result<Option<String>, String> {
        let backend = Arc::clone(&self.backend);
        let backend_job = tokio::task::spawn_blocking(move || backend.active_save_map_job())
            .await
            .map_err(|err| format!("save_map status task failed: {err}"))??;
        if let Some(job) = backend_job {
            return Ok(Some(job));
        }
        Ok(self.local_active_save_map_job())
    }

    /// Resolves `(exploration_run_id, product_session_id)` for an active or paused exploration run.
    /// Falls back to the live `explore_status.json` snapshot when telemetry has not yet arrived.
    pub(crate) fn active_explore_identity(&self) -> Option<(String, String)> {
        let (active, run_id, sess_id) = {
            let tel = self.telemetry.read();
            let active =
                tel.exploration.active || tel.exploration.state.eq_ignore_ascii_case("paused");
            (
                active,
                tel.exploration.run_id.trim().to_owned(),
                tel.exploration.product_session_id.trim().to_owned(),
            )
        };
        if active && !run_id.is_empty() {
            let session = if sess_id.is_empty() {
                self.product_session_id.clone()
            } else {
                sess_id
            };
            return Some((run_id, session));
        }
        if self.backend.is_live_zenoh() {
            let path = crate::zenoh_bridge::explore_status_file();
            if let Some(snap) = crate::zenoh_bridge::read_fresh_status_file(&path, "stamp_s", 6.0) {
                if crate::zenoh_bridge::explore_snapshot_active(&snap) {
                    let snap_run = snap
                        .get("exploration_run_id")
                        .and_then(Value::as_str)
                        .map(str::trim)
                        .unwrap_or("")
                        .to_owned();
                    if !snap_run.is_empty() {
                        let snap_sess = snap
                            .get("product_session_id")
                            .and_then(Value::as_str)
                            .map(str::trim)
                            .filter(|s| !s.is_empty())
                            .map(str::to_owned)
                            .unwrap_or_else(|| self.product_session_id.clone());
                        return Some((snap_run, snap_sess));
                    }
                }
            }
        }
        None
    }

    pub(crate) fn local_active_save_map_job(&self) -> Option<String> {
        let guard = self.telemetry.read();
        if guard.map_runtime.save_job_active {
            return Some(
                guard
                    .map_runtime
                    .save_job_id
                    .clone()
                    .unwrap_or_else(|| "save_map_active".to_owned()),
            );
        }
        None
    }

    pub async fn active_recording_state_async(self: &Arc<Self>) -> Option<String> {
        let backend = Arc::clone(&self.backend);
        let rec_root = self.config.recording_root.clone();
        match tokio::task::spawn_blocking(move || {
            backend
                .active_recording_state()
                .or_else(|| check_recording_catalog_active(&rec_root))
        })
        .await
        {
            Ok(Some(st)) => Some(st),
            Ok(None) => {
                // Backend and on-disk catalog both report no active session:
                // clear any stale local telemetry flag (e.g. a timed recorder
                // exited on disk before `/recordings/status` was polled).
                let mut tel = self.telemetry.write();
                if tel.recording.active {
                    tel.recording.active = false;
                    tel.recording.state = "idle".to_owned();
                }
                None
            }
            Err(_) => self.local_active_recording_state(),
        }
    }

    fn local_active_recording_state(&self) -> Option<String> {
        let guard = self.telemetry.read();
        let active_names = [
            recording_state_name(RecordingState::Preparing),
            recording_state_name(RecordingState::Recording),
            recording_state_name(RecordingState::Stopping),
        ];
        if guard.recording.active || active_names.contains(&guard.recording.state.as_str()) {
            return Some(guard.recording.state.clone());
        }
        None
    }

    pub fn cloud_map_points(&self) -> usize {
        self.cloud_map_points.load(Ordering::Relaxed)
    }

    pub fn cloud_is_fresh(&self, freshness: Duration) -> bool {
        let stamped = self.cloud_updated_ms.load(Ordering::Relaxed);
        if stamped == 0 {
            return false;
        }
        let now_ms = self.started_at.elapsed().as_millis() as u64;
        now_ms.saturating_sub(stamped - 1) <= freshness.as_millis() as u64
    }

    fn mark_cloud_updated(&self) {
        let stamped = (self.started_at.elapsed().as_millis() as u64).saturating_add(1);
        self.cloud_updated_ms.store(stamped, Ordering::Relaxed);
    }

    /// Ensures a single shared camera SHM reader/encoder pump serves all `/ws/camera` viewers.
    pub fn ensure_camera_pump(self: &Arc<Self>) {
        if self.is_shutting_down()
            || self
                .camera_pump_active
                .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
                .is_err()
        {
            return;
        }
        let state = Arc::clone(self);
        tokio::spawn(async move {
            struct PumpReset(Arc<GatewayState>);
            impl Drop for PumpReset {
                fn drop(&mut self) {
                    self.0.camera_pump_active.store(false, Ordering::Release);
                }
            }
            let reset = PumpReset(Arc::clone(&state));
            let mut tick = tokio::time::interval(Duration::from_millis(100));
            tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
            let mut last_key = (0u64, 0u64);
            while !state.is_shutting_down() && state.camera_tx.receiver_count() > 0 {
                tick.tick().await;
                if state.is_shutting_down() || state.camera_tx.receiver_count() == 0 {
                    break;
                }
                let backend = Arc::clone(&state.backend);
                let mut key = last_key;
                let res = tokio::task::spawn_blocking(move || {
                    let frame = backend.read_camera_jpeg_if_newer(&mut key);
                    (frame, key)
                })
                .await;
                if let Ok((Some((frame, w, h)), next_key)) = res {
                    last_key = next_key;
                    if !frame.is_empty() {
                        {
                            let mut tel = state.telemetry.write();
                            tel.camera.latest_jpeg = Some(frame.clone());
                            tel.camera.width = w;
                            tel.camera.height = h;
                            tel.camera.updated_at = Some(Instant::now());
                        }
                        let _ = state.camera_tx.send(frame);
                    }
                } else if let Ok((None, next_key)) = res {
                    last_key = next_key;
                }
            }
            drop(reset);
            if !state.is_shutting_down() && state.camera_tx.receiver_count() > 0 {
                state.ensure_camera_pump();
            }
        });
    }

    pub fn emit_event(&self, event: &str, data: Value) {
        if self.event_tx.receiver_count() == 0 {
            return;
        }
        let seq = self.event_seq.fetch_add(1, Ordering::Relaxed);
        let event_type = if event == "state" { "snapshot" } else { event };
        let ts = unix_now_s();
        let sse_json: Arc<str> = if matches!(event_type, "global_path" | "local_path" | "joint_state") {
            let top_fields = data.as_object().cloned();
            let mut envelope = json!({
                "type": event_type,
                "schema_version": 1,
                "event_id": seq,
                "seq": seq,
                "ts": ts,
                "data": &data,
            });
            if let (Some(dst), Some(src)) = (envelope.as_object_mut(), top_fields) {
                for (k, v) in src {
                    dst.entry(k).or_insert(v);
                }
            }
            envelope.to_string().into()
        } else {
            serde_json::to_string(&SseEnvelope {
                event_type,
                schema_version: 1,
                event_id: seq,
                seq,
                ts,
                data: &data,
            })
            .unwrap_or_default()
            .into()
        };
        let ws_json: Arc<str> = serde_json::to_string(&WsEnvelope {
            event_type,
            seq,
            data: &data,
        })
        .unwrap_or_default()
        .into();
        let _ = self.event_tx.send(SseEvent {
            seq,
            event: event.to_owned(),
            data,
            sse_json,
            ws_json,
        });
    }

    /// Ingests XYZ points into the voxel cache (for map stream=1) and encodes a PCLD v2 binary frame.
    pub fn ingest_points_pcld_v2(
        &self,
        stream_code: u8,
        frame_id: &str,
        points: &[[f32; 3]],
        replace: bool,
    ) -> Option<Bytes> {
        self.ingest_points_pcld_v2_inner(stream_code, frame_id, points, replace, true, false)
    }

    /// Updates the cloud cache and encodes PCLD v2 only when WebSocket viewers are connected.
    /// Incremental (`replace == false`) map frames are rate-limited to <= 2 Hz to prevent Wi-Fi flood.
    pub fn ingest_points_lazy(
        &self,
        stream_code: u8,
        frame_id: &str,
        points: &[[f32; 3]],
        replace: bool,
    ) -> Option<Bytes> {
        let has_viewers = self.cloud_tx.receiver_count() > 0;
        self.ingest_points_pcld_v2_inner(stream_code, frame_id, points, replace, has_viewers, !replace)
    }

    /// Atomically replaces the whole map cloud (e.g. after online loop closure) without emitting
    /// an empty reset frame. When `bump_epoch` is true, advances `cloud.epoch` and `cloud_epoch`
    /// together so `/ws/scan` stays aligned with `/ws/cloud` while clearing stale scan frames.
    pub fn replace_map_cloud_atomic(
        &self,
        frame_id: &str,
        points: &[[f32; 3]],
        bump_epoch: bool,
    ) -> Option<Bytes> {
        let stamp_s = unix_now_s();
        let has_viewers = self.cloud_tx.receiver_count() > 0;
        let mut guard = self.cloud.lock();
        guard.scene_cache.replace_points(points);
        if bump_epoch {
            guard.epoch = guard.epoch.wrapping_add(1).max(1);
            guard.map_sequence = 1;
            guard.scan_sequence = 1;
            guard.scan_point_count = 0;
            guard.latest_scan_frame = None;
            self.cloud_epoch.store(guard.epoch, Ordering::Relaxed);
            self.cloud_scan_seq.store(1, Ordering::Relaxed);
            self.cloud_scan_points.store(0, Ordering::Relaxed);
        } else {
            guard.map_sequence = guard.map_sequence.wrapping_add(1).max(1);
        }
        guard.map_point_count = guard.scene_cache.point_count();
        self.cloud_map_points
            .store(guard.map_point_count, Ordering::Relaxed);
        self.mark_cloud_updated();
        if guard.map_frame_id != frame_id {
            guard.map_frame_id.clear();
            guard.map_frame_id.push_str(frame_id);
        }
        if !has_viewers {
            guard.latest_map_frame = None;
            guard.updated_at = Some(Instant::now());
            return None;
        }
        let epoch = guard.epoch;
        let seq = guard.map_sequence;
        let bytes = encode_pcld_v2_bytes(
            guard.scene_cache.points_slice(),
            frame_id,
            epoch,
            seq,
            stamp_s,
            1,
        )?;
        let now = Instant::now();
        guard.latest_map_frame = Some(bytes.clone());
        guard.last_map_encode_at = Some(now);
        guard.updated_at = Some(now);
        drop(guard);

        let _ = self.cloud_tx.send((1, bytes.clone()));
        Some(bytes)
    }

    /// Lazily encodes `latest_map_frame` from `scene_cache` when a WebSocket client connects
    /// after map updates arrived with zero active viewers.
    pub fn ensure_latest_map_frame(&self) -> Option<Bytes> {
        let mut guard = self.cloud.lock();
        if let Some(frame) = &guard.latest_map_frame {
            return Some(frame.clone());
        }
        let encode_points = guard.scene_cache.points_slice();
        if encode_points.is_empty() {
            return None;
        }
        let bytes = encode_pcld_v2_bytes(
            encode_points,
            &guard.map_frame_id,
            guard.epoch,
            guard.map_sequence,
            unix_now_s(),
            1,
        )?;
        guard.latest_map_frame = Some(bytes.clone());
        Some(bytes)
    }

    fn ingest_points_pcld_v2_inner(
        &self,
        stream_code: u8,
        frame_id: &str,
        points: &[[f32; 3]],
        replace: bool,
        encode: bool,
        throttle_map_encode: bool,
    ) -> Option<Bytes> {
        const MAP_ENCODE_MIN_INTERVAL: Duration = Duration::from_millis(500);
        let stamp_s = unix_now_s();

        if stream_code != 1 {
            let seq = self
                .cloud_scan_seq
                .fetch_add(1, Ordering::Relaxed)
                .wrapping_add(1);
            self.cloud_scan_points.store(points.len(), Ordering::Relaxed);
            let epoch = self.cloud_epoch.load(Ordering::Relaxed);
            self.mark_cloud_updated();
            if !encode {
                let mut guard = self.cloud.lock();
                guard.scan_sequence = seq;
                guard.scan_point_count = points.len();
                guard.latest_scan_frame = None;
                guard.updated_at = Some(Instant::now());
                return None;
            }
            let bytes = encode_pcld_v2_bytes(points, frame_id, epoch, seq, stamp_s, stream_code)?;
            {
                let mut guard = self.cloud.lock();
                guard.scan_sequence = seq;
                guard.scan_point_count = points.len();
                if stream_code == 2 {
                    guard.latest_scan_frame = Some(bytes.clone());
                }
                guard.updated_at = Some(Instant::now());
            }
            let _ = self.cloud_tx.send((stream_code, bytes.clone()));
            return Some(bytes);
        }

        let mut guard = self.cloud.lock();
        if replace {
            guard.scene_cache.replace_points(points);
        } else {
            guard.scene_cache.merge_points(points, true);
        }
        guard.map_sequence = guard.map_sequence.wrapping_add(1);
        guard.map_point_count = guard.scene_cache.point_count();
        self.cloud_map_points
            .store(guard.map_point_count, Ordering::Relaxed);
        self.mark_cloud_updated();
        if guard.map_frame_id != frame_id {
            guard.map_frame_id.clear();
            guard.map_frame_id.push_str(frame_id);
        }
        let now = Instant::now();
        if !encode {
            guard.latest_map_frame = None;
            guard.updated_at = Some(now);
            return None;
        }
        if throttle_map_encode
            && guard.latest_map_frame.is_some()
            && guard
                .last_map_encode_at
                .is_some_and(|t| now.saturating_duration_since(t) < MAP_ENCODE_MIN_INTERVAL)
        {
            guard.updated_at = Some(now);
            return None;
        }
        let seq = guard.map_sequence;
        let bytes = encode_pcld_v2_bytes(
            guard.scene_cache.points_slice(),
            frame_id,
            guard.epoch,
            seq,
            stamp_s,
            stream_code,
        )?;

        guard.latest_map_frame = Some(bytes.clone());
        guard.last_map_encode_at = Some(now);
        guard.updated_at = Some(now);
        drop(guard);

        let _ = self.cloud_tx.send((stream_code, bytes.clone()));
        Some(bytes)
    }

    pub fn reset_cloud_cache(&self) -> Bytes {
        let epoch = {
            let mut guard = self.cloud.lock();
            guard.scene_cache.clear();
            guard.epoch = guard.epoch.wrapping_add(1).max(1);
            guard.map_sequence = 1;
            guard.scan_sequence = 1;
            guard.map_point_count = 0;
            guard.scan_point_count = 0;
            guard.latest_map_frame = None;
            guard.latest_scan_frame = None;
            guard.updated_at = Some(Instant::now());
            guard.epoch
        };
        self.cloud_epoch.store(epoch, Ordering::Relaxed);
        self.cloud_map_points.store(0, Ordering::Relaxed);
        self.cloud_scan_points.store(0, Ordering::Relaxed);
        self.cloud_scan_seq.store(1, Ordering::Relaxed);
        self.mark_cloud_updated();

        let bytes = encode_pcld_v2_bytes(&[], "map", epoch, 1, unix_now_s(), 3)
            .expect("empty PCLD v2 reset encode");
        let _ = self.cloud_tx.send((3, bytes.clone()));
        bytes
    }

    pub fn nav_lifecycle_name(code: i32) -> &'static str {
        match code {
            enums::NavigationLifecycle::IDLE => "IDLE",
            enums::NavigationLifecycle::PLANNING => "PLANNING",
            enums::NavigationLifecycle::EXECUTING => "EXECUTING",
            enums::NavigationLifecycle::PAUSED => "PAUSED",
            enums::NavigationLifecycle::RECOVERING => "RECOVERING",
            enums::NavigationLifecycle::SUCCESS => "SUCCESS",
            enums::NavigationLifecycle::FAILED => "FAILED",
            enums::NavigationLifecycle::CANCELLED => "CANCELLED",
            _ => "IDLE",
        }
    }

    pub fn control_mode_name(code: i32) -> &'static str {
        match code {
            enums::NavigationControlMode::AUTONOMY => "autonomy",
            enums::NavigationControlMode::TELEOP => "teleop",
            enums::NavigationControlMode::TELEOP_AVOID => "teleop_avoid",
            _ => "unknown",
        }
    }

    pub fn yunzhuo_snapshot_json(&self) -> Value {
        let snap = self.yunzhuo.snapshot();
        serde_json::to_value(snap).unwrap_or(Value::Null)
    }

    pub fn control_state_json(&self) -> Value {
        build_control_state(self)
    }

    pub(crate) fn resolved_explore_route<'a>(
        mode: &ModeStatus,
        exp: &'a ExplorationSnapshot,
    ) -> Option<&'a str> {
        if mode.mode != "explore" {
            return None;
        }
        if mode.map_name.as_deref().is_some_and(|s| !s.is_empty()) {
            return Some("map");
        }
        let r = exp.route.trim();
        if matches!(r, "live" | "map") {
            Some(r)
        } else {
            Some("live")
        }
    }

    fn mode_status_json_with(
        &self,
        mode_status: &ModeStatus,
        explore_route: Option<&str>,
        control_state: Value,
        yunzhuo: Value,
    ) -> Value {
        let mut payload = self.mode_controller.status_json_for(mode_status);
        if let Some(obj) = payload.as_object_mut() {
            obj.insert("available".to_owned(), Value::Bool(true));
            obj.insert("env".to_owned(), json!(runtime_env_name()));
            obj.insert("profile".to_owned(), json!(self.config.profile));
            obj.insert("session_id".to_owned(), json!(self.session_id));
            obj.insert("explore_route".to_owned(), json!(explore_route));
            obj.insert("control_state".to_owned(), control_state);
            obj.insert("yunzhuo".to_owned(), yunzhuo);
        }
        payload
    }

    pub fn mode_status_json(&self) -> Value {
        let mode_status = self.mode_controller.current_status();
        let explore_route = {
            let tel = self.telemetry.read();
            Self::resolved_explore_route(&mode_status, &tel.exploration).map(str::to_owned)
        };
        self.mode_status_json_with(
            &mode_status,
            explore_route.as_deref(),
            self.control_state_json(),
            self.yunzhuo_snapshot_json(),
        )
    }

    pub fn navigation_status_json_locked(&self, tel: &LiveTelemetry, now_s: f64) -> Value {
        let freshness = Duration::from_secs(DEFAULT_FRESHNESS_SECS);
        let nav_fresh = tel
            .nav
            .nav_state_updated_at
            .is_some_and(|t| t.elapsed() <= freshness);
        let safety_fresh = tel.safety.updated_at.is_some_and(|t| t.elapsed() <= freshness);
        let nav_state_str = Self::nav_lifecycle_name(tel.nav.lifecycle_state);
        let control_mode = Self::control_mode_name(tel.nav.control_mode);

        // Project native authority labels into the canonical public enum
        // (matching `src/gateway/navigation/projection.py`).
        let raw_auth_lower = if nav_fresh {
            tel.nav.authority.trim().to_ascii_lowercase()
        } else {
            String::new()
        };
        let authority_upper = match raw_auth_lower.as_str() {
            "autonomy" | "recovery" | "path_follower" => "AUTONOMY",
            "teleop" | "teleop_avoid" | "manual_hold" | "operator" | "operator_takeover" => {
                "OPERATOR"
            }
            "none" | "estop" => "NONE",
            "" if tel.safety.estop_latched => "NONE",
            "" if tel.teleop.deadman_active => "OPERATOR",
            "" if nav_fresh && tel.nav.control_mode == enums::NavigationControlMode::AUTONOMY => {
                "AUTONOMY"
            }
            "" if nav_fresh => "OPERATOR",
            _ => "UNKNOWN",
        };

        let operator_takeover_latched = raw_auth_lower == "operator_takeover"
            || tel.nav.hold_reason == "operator_takeover";
        let resume_required = !tel.nav.hold_reason.is_empty() || operator_takeover_latched;
        let control_reason = if tel.safety.estop_latched || raw_auth_lower == "estop" {
            "estop_latched".to_owned()
        } else if operator_takeover_latched {
            "operator_takeover".to_owned()
        } else if !tel.nav.hold_reason.is_empty() {
            tel.nav.hold_reason.clone()
        } else {
            match authority_upper {
                "AUTONOMY" => "autonomy_active".to_owned(),
                "OPERATOR" => "operator_control_active".to_owned(),
                "NONE" => "no_control_authority".to_owned(),
                _ => "control_state_unknown".to_owned(),
            }
        };

        let driver_block = if safety_fresh && tel.safety.critical_fault {
            Some("driver_critical_fault")
        } else if safety_fresh
            && tel.safety.driver_connected
            && !tel.safety.driver_motion_available()
        {
            Some("driver_not_ready")
        } else {
            None
        };

        // Public motion permission enum: ESTOPPED | HELD | CLEAR | UNKNOWN.
        let (motion_permission, motion_reason): (&'static str, String) =
            if tel.safety.estop_latched || raw_auth_lower == "estop" {
                ("ESTOPPED", "estop_latched".to_owned())
            } else if !tel.nav.hold_reason.is_empty() {
                ("HELD", tel.nav.hold_reason.clone())
            } else if operator_takeover_latched {
                ("HELD", "operator_takeover".to_owned())
            } else if let Some(reason) = driver_block {
                ("HELD", reason.to_owned())
            } else if !nav_fresh {
                ("UNKNOWN", "navigation_state_unavailable".to_owned())
            } else {
                ("CLEAR", "motion_clear".to_owned())
            };

        // Public goal admission requires fresh native readiness in AUTONOMY mode.
        let (goal_admission_state, goal_admission_reason): (&'static str, String) =
            if tel.safety.estop_latched || raw_auth_lower == "estop" {
                ("BLOCKED", "estop_latched".to_owned())
            } else if !nav_fresh {
                ("UNKNOWN", "navigation_state_unavailable".to_owned())
            } else if !tel.nav.hold_reason.is_empty() {
                ("BLOCKED", tel.nav.hold_reason.clone())
            } else if operator_takeover_latched {
                ("BLOCKED", "operator_takeover".to_owned())
            } else if tel.nav.control_mode != enums::NavigationControlMode::AUTONOMY {
                ("BLOCKED", "navigation_session_inactive".to_owned())
            } else if let Some(reason) = driver_block {
                ("BLOCKED", reason.to_owned())
            } else {
                ("ACCEPTING", String::new())
            };

        let task_state_str = if nav_fresh { nav_state_str } else { "UNKNOWN" };
        let task_reason = if !tel.nav.failure_code.is_empty() {
            tel.nav.failure_code.clone()
        } else if !tel.nav.hold_reason.is_empty() {
            tel.nav.hold_reason.clone()
        } else {
            String::new()
        };
        let odom_fresh = tel.odom.is_fresh(freshness);
        let motion_observation = if !odom_fresh {
            "UNKNOWN"
        } else if tel.odom.vx.hypot(tel.odom.vy) > 0.03 || tel.odom.wz.abs() > 0.05 {
            "MOVING"
        } else {
            "QUIET"
        };
        let stop_confirmation = if tel.safety.zero_output {
            "CONFIRMED"
        } else {
            "NOT_REQUESTED"
        };
        let physical_settled = nav_fresh && tel.nav.physical_settled;
        let goal_val = tel
            .nav
            .goal
            .map(|g| json!({"x": g[0], "y": g[1], "z": g[2], "yaw": g[3]}));
        json!({
            "ts": now_s,
            "state": nav_state_str,
            "lifecycle_state": tel.nav.lifecycle_state,
            "lifecycle_state_name": nav_state_str,
            "control_mode": control_mode,
            "teleop_local_planner": tel.nav.teleop_local_planner,
            "active_task_id": tel.nav.active_task_id,
            "active_request_id": tel.nav.active_request_id,
            "map_id": tel.nav.map_id,
            "planning_state": tel.nav.planning_state,
            "execution_state": tel.nav.execution_state,
            "recovery_state": tel.nav.recovery_state,
            "progress": tel.nav.progress,
            "authority": tel.nav.authority,
            "hold_reason": tel.nav.hold_reason,
            "failure_code": tel.nav.failure_code,
            "physical_settled": physical_settled,
            "goal": goal_val,
            "global_path_len": tel.nav.global_path.len(),
            "local_path_len": tel.nav.local_path.len(),
            "estop": tel.safety.estop_latched,
            "fresh": nav_fresh,
            "task": {
                "state": task_state_str,
                "task_id": tel.nav.active_task_id,
                "request_id": tel.nav.active_request_id,
                "progress": tel.nav.progress,
                "reason": task_reason,
                "failure_code": tel.nav.failure_code,
            },
            "control": {
                "authority": authority_upper,
                "resume_required": resume_required,
                "reason": control_reason,
                "mode": control_mode,
                "teleop_local_planner": tel.nav.teleop_local_planner,
            },
            "motion": {
                "permission": motion_permission,
                "reason": motion_reason,
                "observation": motion_observation,
                "stop_confirmation": stop_confirmation,
                "zero_output": tel.safety.zero_output,
                "motors_enabled": tel.safety.motors_enabled,
                "physical_settled": physical_settled,
            },
            "goal_admission": {
                "state": goal_admission_state,
                "reason": goal_admission_reason,
            },
            "waypoint_mission": tel.nav.waypoint_mission.as_ref().map(WaypointMissionSnapshot::to_json),
        })
    }

    pub fn apply_slam_status_json(&self, v: &Value) {
        self.telemetry.write().localization.apply_slam_status_json(v);
    }

    /// Return live LiDAR point counts and freshness, falling back to a fresh SLAM snapshot when idle.
    pub fn lidar_point_summary(
        &self,
        tel: &LiveTelemetry,
        freshness: Duration,
    ) -> (usize, usize, u32, u64, bool) {
        let cloud_scan = self.cloud_scan_points.load(Ordering::Relaxed);
        let cloud_map = self.cloud_map_points.load(Ordering::Relaxed);
        let epoch = self.cloud_epoch.load(Ordering::Relaxed);
        let scan_seq = self.cloud_scan_seq.load(Ordering::Relaxed);
        let cloud_fresh = self.cloud_is_fresh(freshness);
        let snap_fresh = tel
            .localization
            .snapshot_updated_at
            .is_some_and(|t| t.elapsed() <= freshness);
        let snap_pts = snap_fresh
            .then_some(tel.localization.registered_points)
            .flatten()
            .map(|n| n as usize);
        let snap_map_pts = snap_fresh
            .then_some(tel.localization.map_points)
            .flatten()
            .map(|n| n as usize);
        let snap_seq = snap_fresh
            .then_some(tel.localization.observation_sequence)
            .flatten()
            .unwrap_or(0);
        let scan_pts = if cloud_scan > 0 {
            cloud_scan
        } else {
            snap_pts.unwrap_or(0)
        };
        let map_pts = if cloud_map > 0 {
            cloud_map
        } else {
            snap_map_pts.unwrap_or(0)
        };
        let seq = if scan_seq > 0 {
            scan_seq as u64
        } else {
            snap_seq
        };
        let fresh = cloud_fresh || snap_pts.is_some_and(|n| n > 0);
        (scan_pts, map_pts, epoch, seq, fresh)
    }

    fn parse_map_odom_tf(v: &Value) -> Option<([f64; 3], [f64; 4])> {
        if v.is_null() || v.get("valid").and_then(Value::as_bool) == Some(false) {
            return None;
        }
        let pose = v.get("pose").filter(|p| p.is_object());
        let tx = json_f64(v, "tx").or_else(|| pose.and_then(|p| json_f64(p, "x")))?;
        let ty = json_f64(v, "ty").or_else(|| pose.and_then(|p| json_f64(p, "y")))?;
        let tz = json_f64(v, "tz").or_else(|| pose.and_then(|p| json_f64(p, "z")))?;
        let qx = json_f64(v, "qx")
            .or_else(|| pose.and_then(|p| json_f64(p, "qx")))
            .unwrap_or(0.0);
        let qy = json_f64(v, "qy")
            .or_else(|| pose.and_then(|p| json_f64(p, "qy")))
            .unwrap_or(0.0);
        let qz = json_f64(v, "qz")
            .or_else(|| pose.and_then(|p| json_f64(p, "qz")))
            .unwrap_or(0.0);
        let qw = json_f64(v, "qw")
            .or_else(|| pose.and_then(|p| json_f64(p, "qw")))
            .unwrap_or(1.0);
        let norm = (qx * qx + qy * qy + qz * qz + qw * qw).sqrt();
        if !norm.is_finite() || norm < 1e-9 {
            return None;
        }
        Some(([tx, ty, tz], [qx / norm, qy / norm, qz / norm, qw / norm]))
    }

    fn rotate_vec3(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
        let [qx, qy, qz, qw] = q;
        let [vx, vy, vz] = v;
        let tx = 2.0 * (qy * vz - qz * vy);
        let ty = 2.0 * (qz * vx - qx * vz);
        let tz = 2.0 * (qx * vy - qy * vx);
        [
            vx + qw * tx + (qy * tz - qz * ty),
            vy + qw * ty + (qz * tx - qx * tz),
            vz + qw * tz + (qx * ty - qy * tx),
        ]
    }

    fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
        let [ax, ay, az, aw] = a;
        let [bx, by, bz, bw] = b;
        let out = [
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ];
        let n = (out[0] * out[0] + out[1] * out[1] + out[2] * out[2] + out[3] * out[3]).sqrt();
        if n.is_finite() && n > 1e-9 {
            [out[0] / n, out[1] / n, out[2] / n, out[3] / n]
        } else {
            [0.0, 0.0, 0.0, 1.0]
        }
    }

    /// Resolve odometry into `map` frame using `map_odom_tf` when incoming odometry is in `odom`.
    pub(crate) fn resolved_odom_pose(tel: &LiveTelemetry) -> (f64, f64, f64, f64, [f64; 4], &str) {
        let raw_fid = tel.odom.frame_id.trim().trim_start_matches('/');
        let raw_q = tel.odom.orientation;
        if raw_fid.is_empty() || raw_fid == "map" {
            return (tel.odom.x, tel.odom.y, tel.odom.z, tel.odom.yaw, raw_q, "map");
        }
        if raw_fid == "odom" {
            if let Some(([tx, ty, tz], q)) = tel
                .localization
                .map_odom_tf
                .as_ref()
                .and_then(Self::parse_map_odom_tf)
            {
                let p = Self::rotate_vec3(q, [tel.odom.x, tel.odom.y, tel.odom.z]);
                let fwd = Self::rotate_vec3(q, [tel.odom.yaw.cos(), tel.odom.yaw.sin(), 0.0]);
                let yaw = fwd[1].atan2(fwd[0]);
                let ori = Self::quat_mul(q, raw_q);
                return (tx + p[0], ty + p[1], tz + p[2], yaw, ori, "map");
            }
        }
        (tel.odom.x, tel.odom.y, tel.odom.z, tel.odom.yaw, raw_q, raw_fid)
    }

    fn odom_json_locked(tel: &LiveTelemetry, freshness: Duration) -> Value {
        let (x, y, z, yaw, orientation, frame_id) = Self::resolved_odom_pose(tel);
        let child_frame_id = if tel.odom.child_frame_id.is_empty() {
            "base_link"
        } else {
            tel.odom.child_frame_id.as_str()
        };
        let session_distance_m = tel
            .localization
            .map_odom_distance_m
            .unwrap_or(tel.odom.session_distance_m);
        let session_distance_source = tel
            .localization
            .map_odom_distance_source
            .as_deref()
            .or(tel.odom.session_distance_source.as_deref());
        json!({
            "x": x,
            "y": y,
            "z": z,
            "yaw": yaw,
            "orientation": orientation,
            "vx": tel.odom.vx,
            "vy": tel.odom.vy,
            "wz": tel.odom.wz,
            "frame_id": frame_id,
            "child_frame_id": child_frame_id,
            "session_distance_m": session_distance_m,
            "session_distance_source": session_distance_source,
            "ts": tel.odom.stamp_s,
            "stamp_s": tel.odom.stamp_s,
            "fresh": tel.odom.is_fresh(freshness),
            "age_ms": tel.odom.age_ms(),
        })
    }

    pub fn localization_status_json(&self) -> Value {
        let freshness = Duration::from_secs(DEFAULT_FRESHNESS_SECS);
        let mode = self.mode_controller.current_status();
        let cloud_fresh = self.cloud_is_fresh(freshness);
        let tel = self.telemetry.read();
        let odom_json = Self::odom_json_locked(&tel, freshness);
        self.localization_status_json_locked(&tel, &mode, &odom_json, freshness, cloud_fresh)
    }

    fn localization_status_json_locked(
        &self,
        tel: &LiveTelemetry,
        mode: &ModeStatus,
        odom_json: &Value,
        freshness: Duration,
        cloud_fresh: bool,
    ) -> Value {
        let loc = &tel.localization;
        let has_snapshot = loc.snapshot_updated_at.is_some();
        let snap_fresh = loc
            .snapshot_updated_at
            .is_some_and(|t| t.elapsed() <= freshness);
        let loc_fresh = loc.updated_at.is_some_and(|t| t.elapsed() <= freshness);
        let odom_fresh = tel.odom.is_fresh(freshness);
        let has_odometry = tel.odom.updated_at.is_some() || loc.has_odom.unwrap_or(false);

        let upper_state = loc.state.trim().to_ascii_uppercase();
        let is_lost = matches!(
            upper_state.as_str(),
            "LOST" | "DIVERGED" | "FAILED" | "ERROR" | "STALE" | "UNINIT" | "UNINITIALIZED"
        );
        let is_tracking = matches!(
            upper_state.as_str(),
            "TRACKING" | "LOCKED" | "RECOVERED" | "LOCALIZED" | "OK" | "READY" | "MAPPING"
        );
        let (pose_fresh, pose_freshness) =
            if loc.updated_at.is_none() && tel.odom.updated_at.is_none() {
                (false, "unknown")
            } else if is_lost {
                (false, "lost")
            } else if (has_snapshot && !snap_fresh)
                || (tel.odom.updated_at.is_some() && !odom_fresh)
                || !loc_fresh
            {
                (false, "stale")
            } else if odom_fresh || (snap_fresh && loc.has_odom == Some(true)) || loc_fresh {
                (true, "fresh")
            } else {
                (false, "unknown")
            };

        let confidence = loc.confidence.unwrap_or(loc.quality);
        // Trust slamd's Tracking/Mapping state without double-gating on confidence >= 0.5.
        let algorithm_healthy = is_tracking && pose_fresh;
        let ready = algorithm_healthy && (loc.map_loaded || mode.mode != "nav");
        let stale_rates = has_snapshot && !snap_fresh;
        let active_map = mode
            .map_name
            .as_deref()
            .filter(|s| !s.is_empty())
            .or(loc.map_name.as_deref());
        let backend = if has_snapshot {
            Some("native_dds")
        } else {
            loc.backend.as_deref()
        };
        let health_source = if snap_fresh || has_snapshot {
            Some("slam_runtime")
        } else {
            None
        };
        let has_map_odom_tf = loc
            .map_odom_tf
            .as_ref()
            .is_some_and(|tf| !tf.is_null() && tf.get("valid").and_then(Value::as_bool).unwrap_or(true));
        let map_cloud_fresh = if has_snapshot {
            (snap_fresh && loc.map_points.unwrap_or(0) > 0) || cloud_fresh
        } else {
            cloud_fresh
        };
        let diag_age_ms = loc
            .snapshot_updated_at
            .map(|t| t.elapsed().as_millis() as u64);
        let can_relocalize =
            loc.saved_map_relocalization_supported.unwrap_or(false) && has_odometry;

        let reloc_active = loc
            .relocalization_state
            .as_deref()
            .is_some_and(|s| s.eq_ignore_ascii_case("RELOCALIZING"))
            || upper_state == "RELOCALIZING";
        let normalized_state = if reloc_active {
            "relocalizing"
        } else if ready {
            "ready"
        } else if is_tracking && pose_fresh {
            "tracking"
        } else if matches!(
            upper_state.as_str(),
            "LOST" | "DIVERGED" | "FAILED" | "ERROR"
        ) {
            "lost"
        } else if matches!(upper_state.as_str(), "DEGRADED" | "WARN" | "WARNING") {
            "degraded"
        } else if !has_odometry {
            "no_odometry"
        } else if matches!(
            upper_state.as_str(),
            "UNINIT" | "UNINITIALIZED" | "INIT" | "INITIALIZING"
        ) {
            "initializing"
        } else {
            "unknown"
        };

        let mut payload = json!({
            "schema_version": 1,
            "state": normalized_state,
            "reported_state": loc.state,
            "ready": ready,
            "has_odometry": has_odometry,
            "odometry": odom_json,
            "session_mode": mode.session_mode,
            "active_map": active_map,
            "quality": loc.quality,
            "icp_quality": loc.quality,
            "confidence": confidence,
            "algorithm_healthy": algorithm_healthy,
            "backend": backend,
            "algorithm_profile": loc.algorithm_profile,
            "native_mode": loc.native_mode,
            "reason": loc.reason,
            "backend_reason": loc.reason,
            "health_source": health_source,
            "message": loc.message,
            "map_loaded": loc.map_loaded,
            "map_name": loc.map_name,
            "track_against_map_supported": loc.track_against_map_supported,
            "track_against_map_enabled": loc.track_against_map_enabled,
            "pose": {
                "x": odom_json["x"],
                "y": odom_json["y"],
                "z": odom_json["z"],
                "yaw": odom_json["yaw"],
            },
            "fresh": loc_fresh,
            "pose_fresh": pose_fresh,
            "pose_freshness": pose_freshness,
            "stale_odometry": tel.odom.updated_at.is_some() && !odom_fresh,
            "odom_age_ms": tel.odom.age_ms(),
            "map_cloud_fresh": map_cloud_fresh,
        });
        if let Some(dst) = payload.as_object_mut() {
            for &k in LOC_SLAM_RATE_KEYS {
                let val = match loc.diag_fields.get(k) {
                    Some(_) if stale_rates => json!(0.0),
                    Some(v) => v.clone(),
                    None => Value::Null,
                };
                dst.insert(k.to_owned(), val);
            }
            for &k in LOC_DIAG_EXPORT_KEYS {
                dst.insert(
                    k.to_owned(),
                    loc.diag_fields.get(k).cloned().unwrap_or(Value::Null),
                );
            }
            for (k, v) in [
                ("registered_points", json!(loc.registered_points)),
                ("map_points", json!(loc.map_points)),
                ("observation_sequence", json!(loc.observation_sequence)),
                ("map_odom_tf", json!(loc.map_odom_tf)),
                ("has_map_odom_tf", json!(has_map_odom_tf)),
                ("map_tracking", loc.map_tracking.clone().unwrap_or_else(|| json!({}))),
                ("relocalization_supported", json!(loc.relocalization_supported)),
                ("saved_map_relocalization_supported", json!(loc.saved_map_relocalization_supported)),
                ("global_relocalization_supported", json!(loc.global_relocalization_supported)),
                ("relocalization_state", json!(loc.relocalization_state)),
                ("can_relocalize", json!(can_relocalize)),
                ("ts", json!(loc.stamp_s)),
                ("diag_received_ts", json!(loc.snapshot_written_at_s)),
                ("diag_age_ms", json!(diag_age_ms)),
                ("raw", json!({"source_data_age_s": loc.source_data_age_s.unwrap_or(0.0)})),
            ] {
                dst.insert(k.to_owned(), v);
            }
        }
        payload
    }

    pub fn snapshot_json(&self) -> Value {
        let mode_status = self.mode_controller.current_status();
        let has_bridge = self.yunzhuo.is_attached();
        let yz_snap = self.yunzhuo.snapshot();
        let yunzhuo = serde_json::to_value(&yz_snap).unwrap_or(Value::Null);
        let lease = self.lease_json();
        let freshness = Duration::from_secs(DEFAULT_FRESHNESS_SECS);
        let cloud_points = self.cloud_map_points();
        let cloud_fresh = self.cloud_is_fresh(freshness);
        let now_s = unix_now_s();
        // Read SHM status file before acquiring the telemetry RwLock so I/O never blocks writers.
        let glass_status = Self::read_nav_glass_status(now_s);
        let tel = self.telemetry.read();

        let control_state = build_control_state_with(
            &mode_status,
            &tel,
            has_bridge,
            &yz_snap,
            &yunzhuo,
            self.backend.is_live_zenoh(),
        );
        let mode = self.mode_status_json_with(
            &mode_status,
            Self::resolved_explore_route(&mode_status, &tel.exploration),
            control_state.clone(),
            yunzhuo.clone(),
        );
        let safety = self.safety_json_locked(&tel, &control_state, &yunzhuo);
        let navigation = self.navigation_status_json_locked(&tel, now_s);
        let odom_json = Self::odom_json_locked(&tel, freshness);
        let localization = self.localization_status_json_locked(
            &tel,
            &mode_status,
            &odom_json,
            freshness,
            cloud_fresh,
        );
        let session = self.session_json_locked(&tel, &mode_status, &localization);
        let follow_status = self.follow.status_json();
        json!({
            "ts": now_s,
            "timestamp": now_s,
            "iso_time": iso_now_utc(),
            "uptime_s": self.uptime_s(),
            "runtime": "lingtu_gateway_rs",
            "version": env!("CARGO_PKG_VERSION"),
            "profile": self.config.profile,
            "robot_name": self.config.robot_name,
            "robot_model": self.config.robot_model,
            "session_id": self.session_id,
            "zenoh_live": self.backend.is_live_zenoh(),
            "session": session,
            "mode": mode,
            "lease": lease,
            "control_state": control_state,
            "yunzhuo": yunzhuo,
            "robot": odom_json,
            "pose": {
                "x": odom_json["x"],
                "y": odom_json["y"],
                "z": odom_json["z"],
                "yaw": odom_json["yaw"],
            },
            "localization": localization,
            "navigation": navigation,
            "glass": glass_status,
            "safety": safety,
            "exploration": {
                "active": tel.exploration.active,
                "exploring": tel.exploration.active,
                "paused": tel.exploration.state == "paused",
                "run_id": tel.exploration.run_id,
                "exploration_run_id": tel.exploration.run_id,
                "state": tel.exploration.state,
                "route": tel.exploration.route,
                "map_id": tel.exploration.map_id,
                "reason": tel.exploration.reason,
            },
            "map": {
                "running": tel.map_runtime.running,
                "live": tel.map_runtime.live,
                "active_map_id": tel.map_runtime.active_map_id,
                "active_map_epoch": tel.map_runtime.active_map_epoch,
                "cloud_points": cloud_points,
                "save_job_active": tel.map_runtime.save_job_active,
                "save_job_id": tel.map_runtime.save_job_id,
            },
            "recording": {
                "state": tel.recording.state,
                "active": tel.recording.active,
                "session_id": tel.recording.session_id,
            },
            "teleop": {
                "active_sessions": tel.teleop.active_sessions,
                "active_source_id": tel.teleop.active_source_id,
                "last_vx": tel.teleop.last_vx,
                "last_vy": tel.teleop.last_vy,
                "last_wz": tel.teleop.last_wz,
                "deadman_active": tel.teleop.deadman_active,
                "manual_mode": tel.teleop.manual_mode,
            },
            "visual_servo": follow_status.clone(),
            "follow": follow_status,
        })
    }

    fn read_nav_glass_status(now_s: f64) -> Value {
        let path = std::env::var("LINGTU_NAV_STATUS_FILE")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_else(|| "/dev/shm/lingtu/nav_endpoint_status.json".to_owned());
        let Ok(raw) = std::fs::read_to_string(path) else {
            return Value::Null;
        };
        let Ok(val) = serde_json::from_str::<Value>(&raw) else {
            return Value::Null;
        };
        let stamp_s = val.get("stamp_s").and_then(Value::as_f64).unwrap_or(0.0);
        if !stamp_s.is_finite()
            || stamp_s <= 0.0
            || (now_s - stamp_s).abs() > DEFAULT_FRESHNESS_SECS as f64
        {
            return Value::Null;
        }
        val.get("glass").cloned().unwrap_or(Value::Null)
    }

    pub fn safety_json(&self) -> Value {
        let control_state = self.control_state_json();
        let yunzhuo = self.yunzhuo_snapshot_json();
        let tel = self.telemetry.read();
        self.safety_json_locked(&tel, &control_state, &yunzhuo)
    }

    fn safety_json_locked(&self, tel: &LiveTelemetry, control_state: &Value, yunzhuo: &Value) -> Value {
        let s = &tel.safety;
        let delegated = control_state
            .get("delegated")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let delegation_degraded = control_state
            .get("delegation_degraded")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        json!({
            "estop": s.estop_latched,
            "estop_latched": s.estop_latched,
            "active": s.estop_latched,
            "estop_reason": s.estop_reason,
            "estop_source": s.estop_source,
            "motors_enabled": s.motors_enabled,
            "driver_connected": s.driver_connected,
            "driver_ready": s.driver_ready,
            "critical_fault": s.critical_fault,
            "zero_output": s.zero_output,
            "fsm": s.fsm,
            "driver_owner": s.driver_owner,
            "driver_reason": s.driver_reason,
            "active_profile": s.active_profile,
            "hw_estop_active": s.hw_estop_active,
            "fault_recoverable": s.fault_recoverable,
            "max_motor_temp_c": s.max_motor_temp_c,
            "battery_voltage_v": s.battery_voltage_v,
            "battery_soc_pct": s.battery_soc_pct,
            "roll_deg": s.roll_deg,
            "pitch_deg": s.pitch_deg,
            "body_height_active": s.body_height_active,
            "body_height_m": s.body_height_m,
            "telemetry": {
                "max_motor_temp_c": s.max_motor_temp_c,
                "battery_voltage_v": s.battery_voltage_v,
                "battery_soc_pct": s.battery_soc_pct,
                "roll_deg": s.roll_deg,
                "pitch_deg": s.pitch_deg,
                "body_height_m": s.body_height_m,
                "body_height_active": s.body_height_active,
                "hw_estop_active": s.hw_estop_active,
                "fault_recoverable": s.fault_recoverable,
            },
            "posture": s.posture,
            "gait": s.gait,
            "speed_scale": s.speed_scale,
            "speed_limit_mps": s.speed_limit_mps,
            "can_move": !s.estop_latched && s.driver_motion_available(),
            "delegated": delegated,
            "delegation_degraded": delegation_degraded,
            "control_state": control_state,
            "yunzhuo": yunzhuo,
        })
    }

    pub fn session_json(&self) -> Value {
        let mode = self.mode_controller.current_status();
        let freshness = Duration::from_secs(DEFAULT_FRESHNESS_SECS);
        let cloud_fresh = self.cloud_is_fresh(freshness);
        let tel = self.telemetry.read();
        let odom_json = Self::odom_json_locked(&tel, freshness);
        let loc = self.localization_status_json_locked(&tel, &mode, &odom_json, freshness, cloud_fresh);
        self.session_json_locked(&tel, &mode, &loc)
    }

    fn session_json_locked(
        &self,
        tel: &LiveTelemetry,
        mode: &ModeStatus,
        localization: &Value,
    ) -> Value {
        let env_name = runtime_env_name();
        let active_map = mode
            .map_name
            .as_deref()
            .filter(|s| !s.is_empty())
            .or(tel.localization.map_name.as_deref())
            .or(tel.map_runtime.active_map_id.as_deref());
        let loc_ready = localization
            .get("ready")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let pose_fresh = localization
            .get("pose_fresh")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let loc_state = localization
            .get("state")
            .and_then(Value::as_str)
            .unwrap_or("unknown");
        let reloc_sup = tel.localization.relocalization_supported.unwrap_or(false);
        let saved_reloc_sup = tel
            .localization
            .saved_map_relocalization_supported
            .unwrap_or(reloc_sup);
        let global_reloc_sup = tel
            .localization
            .global_relocalization_supported
            .unwrap_or(false);
        json!({
            "session_id": self.session_id,
            "product_session_id": self.product_session_id,
            "env": env_name,
            "profile": self.config.profile,
            "robot_name": self.config.robot_name,
            "product": mode.mode,
            "runtime_mode": mode.mode,
            "mode": mode.mode,
            "session_mode": mode.session_mode,
            "slam_mode": mode.slam_mode,
            "control_mode": mode.control_mode,
            "teleop_avoid": mode.teleop_local_planner,
            "explore_route": Self::resolved_explore_route(mode, &tel.exploration),
            "map_name": active_map,
            "active_map": active_map,
            "saved_active_map": active_map,
            "map_has_pcd": active_map.is_some(),
            "map_save_allowed": mode.map_save_allowed,
            "map_save_supported": mode.map_save_allowed || tel.map_runtime.live,
            "relocalization_supported": reloc_sup,
            "saved_map_relocalization_supported": saved_reloc_sup,
            "global_relocalization_supported": global_reloc_sup,
            "localizer_ready": loc_ready,
            "pose_fresh": pose_fresh,
            "estop": tel.safety.estop_latched,
            "nav_state": Self::nav_lifecycle_name(tel.nav.lifecycle_state),
            "localization_state": loc_state,
            "exploration_active": tel.exploration.active,
            "recording_active": tel.recording.active,
            "uptime_s": self.uptime_s(),
            "capabilities": {
                "teleop": true,
                "navigation": true,
                "mapping": true,
                "exploration": true,
                "video_whep": self.whep_upstream.is_some(),
                "semantic_agent": self.agent_upstream.is_some() || self.cloud_agent.is_some(),
                "auth_enabled": self.auth.enabled(),
            }
        })
    }
}


fn runtime_env_name() -> String {
    env_nonempty(&["LINGTU_ENV"]).unwrap_or_else(|| "real".to_owned())
}

pub(crate) fn encode_pcld_v2_bytes(
    points: &[[f32; 3]],
    frame_id: &str,
    epoch: u32,
    seq: u32,
    stamp_s: f64,
    stream_code: u8,
) -> Option<Bytes> {
    let fid = &frame_id.as_bytes()[..frame_id.len().min(255)];
    let flat_xyz = points.as_flattened();
    let count = points.len() as u32;
    let plan = plan_v2_encode(flat_xyz, count, 0.002, false, fid.len() as u8, stamp_s, stream_code).ok()?;
    let mut buf = vec![0u8; plan.total_len];
    encode_v2_into(
        &mut buf,
        flat_xyz,
        count,
        None,
        fid,
        epoch,
        seq,
        stamp_s,
        stream_code,
        &plan,
    )
    .ok()?;
    Some(Bytes::from(buf))
}

fn build_cloud_ai_client(cfg: &GatewayConfig) -> Option<Arc<DosoGatewayClient>> {
    let url = cfg.cloud_gateway_url.as_deref()?.trim();
    if url.is_empty() {
        return None;
    }
    let mut auth = DosoAuthConfig::from_env();
    if let Some(ref tok) = cfg.cloud_gateway_token {
        auth.static_token = Some(tok.clone());
    }
    if auth.static_token.is_none() && url.contains("googleapis.com") {
        auth.static_token = env_nonempty(&["GEMINI_API_KEY"]);
    }
    let default_model =
        env_nonempty(&["DOSO_NAV_LLM_MODEL"]).unwrap_or_else(|| DEFAULT_NAV_PURPOSE.to_owned());
    let default_purpose =
        env_nonempty(&["DOSO_NAV_LLM_PURPOSE"]).unwrap_or_else(|| DEFAULT_NAV_PURPOSE.to_owned());
    let client_cfg = DosoGatewayConfig {
        gateway_url: url.to_owned(),
        default_model,
        default_purpose,
        timeout: Duration::from_secs(90),
        auth,
    };
    match DosoGatewayClient::new(client_cfg) {
        Ok(client) => Some(Arc::new(client)),
        Err(err) => {
            tracing::warn!("invalid cloud_gateway_url '{url}': {err}");
            None
        }
    }
}


struct GatewayFollowSink {
    state: Weak<GatewayState>,
}

impl FollowGoalSink for GatewayFollowSink {
    fn dispatch_goal(
        &self,
        x: f64,
        y: f64,
        z: f64,
        yaw: f64,
        task_id: &str,
        request_id: &str,
        _product_session_id: &str,
    ) -> Result<GoalAdmissionUpdate, String> {
        let Some(state) = self.state.upgrade() else {
            return Err("gateway_shutting_down".to_owned());
        };
        let req = GoalDispatch {
            x,
            y,
            z,
            yaw: Some(yaw),
            task_id: task_id.to_owned(),
            acceptance_radius_m: 0.35,
            max_speed_mps: 0.0,
            continue_motion: !state.follow.is_search_active(),
        };
        let outcome = state.backend.send_nav_goal(&req)?;
        Ok(GoalAdmissionUpdate {
            action: "visual_servo".to_owned(),
            task_id: if outcome.task_id.is_empty() {
                task_id.to_owned()
            } else {
                outcome.task_id
            },
            request_id: if outcome.request_id.is_empty() {
                request_id.to_owned()
            } else {
                outcome.request_id
            },
            accepted: outcome.accepted,
            admission_unconfirmed: false,
            state: if outcome.accepted { "accepted" } else { "rejected" }.to_owned(),
            reason: outcome.reason,
        })
    }

    fn cancel_goals(&self, task_ids: &[String], reason: &str, _product_session_id: &str) {
        let Some(state) = self.state.upgrade() else {
            return;
        };
        let targets: Vec<String> = if task_ids.is_empty() {
            vec![String::new()]
        } else {
            task_ids.to_vec()
        };
        for tid in targets {
            let res = state.backend.send_nav_simple(
                enums::NavigationCommandKind::TASK_CANCEL,
                &tid,
                reason,
            );
            let already_gone = res
                .as_ref()
                .is_ok_and(|o| matches!(o.reason.as_str(), "no_active_goal" | "task_id_mismatch"));
            let offline_ok =
                !state.backend.is_live_zenoh() && res.as_ref().is_ok_and(|o| o.accepted);
            if !tid.is_empty() && (offline_ok || already_gone) {
                let mut gst = lingtu_zenoh_bus::generated::messages::NavigationGoalStatus::default();
                gst.task_id = tid;
                gst.state = enums::NavigationGoalState::CANCELLED;
                gst.reason = reason.to_owned();
                state.follow.on_navigation_goal_status_sync(&gst);
            }
        }
    }

    fn on_status(&self, status: Value) {
        if let Some(state) = self.state.upgrade() {
            state.emit_event("visual_servo_status", status);
        }
    }

    fn on_task_terminated(&self, follow_task_id: &str, reason: &str) {
        tracing::info!("follow task {follow_task_id} terminated: {reason}");
        if let Some(state) = self.state.upgrade() {
            state
                .mode_controller
                .schedule_follow_standby_restore(&state, follow_task_id, reason);
        }
    }
}

#[derive(Deserialize)]
struct RobotYamlDoc {
    camera: Option<RobotCameraYaml>,
    geometry: Option<RobotGeometryYaml>,
}

#[derive(Deserialize)]
struct RobotGeometryYaml {
    support_height: Option<f64>,
}

#[derive(Deserialize)]
struct RobotCameraYaml {
    position_x: Option<f64>,
    position_y: Option<f64>,
    position_z: Option<f64>,
    roll: Option<f64>,
    pitch: Option<f64>,
    yaw: Option<f64>,
    width: Option<u32>,
    height: Option<u32>,
    fx: Option<f64>,
    fy: Option<f64>,
    cx: Option<f64>,
    cy: Option<f64>,
    depth_scale: Option<f64>,
}

fn resolve_robot_yaml_path(robots_dir: &Path, robot_model: &str) -> Option<PathBuf> {
    let model = robot_model.trim().trim_matches(['/', '\\']);
    if model.is_empty() || model.split(['/', '\\']).any(|seg| seg.is_empty() || seg == "." || seg == "..") {
        return None;
    }
    let direct = robots_dir.join(model).join("robot.yaml");
    if direct.is_file() {
        return Some(direct);
    }
    if !model.contains('/') && !model.contains('\\') {
        if let Ok(entries) = std::fs::read_dir(robots_dir) {
            for entry in entries.flatten() {
                let path = entry.path().join(model).join("robot.yaml");
                if path.is_file() {
                    return Some(path);
                }
            }
        }
    }
    None
}

pub fn load_robot_support_height_m(robots_dir: &Path, robot_model: &str) -> Option<f64> {
    let path = resolve_robot_yaml_path(robots_dir, robot_model)?;
    let raw = std::fs::read_to_string(&path).ok()?;
    let doc: RobotYamlDoc = serde_yaml::from_str(&raw).ok()?;
    doc.geometry?
        .support_height
        .filter(|v| v.is_finite() && (0.0..=3.0).contains(v))
}

pub fn load_robot_camera_config(
    robots_dir: &Path,
    robot_model: &str,
) -> Option<(CameraExtrinsics, Option<CameraIntrinsics>)> {
    let path = resolve_robot_yaml_path(robots_dir, robot_model)?;
    let raw = std::fs::read_to_string(&path).ok()?;
    let doc: RobotYamlDoc = serde_yaml::from_str(&raw).ok()?;
    let cam = doc.camera?;
    let mut ext = CameraExtrinsics::default();
    if let Some(v) = cam.position_x.filter(|v| v.is_finite()) {
        ext.x = v;
    }
    if let Some(v) = cam.position_y.filter(|v| v.is_finite()) {
        ext.y = v;
    }
    if let Some(v) = cam.position_z.filter(|v| v.is_finite()) {
        ext.z = v;
    }
    if let Some(v) = cam.roll.filter(|v| v.is_finite()) {
        ext.roll = v;
    }
    if let Some(v) = cam.pitch.filter(|v| v.is_finite()) {
        ext.pitch = v;
    }
    if let Some(v) = cam.yaw.filter(|v| v.is_finite()) {
        ext.yaw = v;
    }
    let intrinsics = match (cam.fx, cam.fy) {
        (Some(fx), Some(fy)) if fx.is_finite() && fy.is_finite() && fx > 0.0 && fy > 0.0 => {
            let width = cam.width.unwrap_or(640).max(1);
            let height = cam.height.unwrap_or(480).max(1);
            Some(CameraIntrinsics {
                width,
                height,
                fx,
                fy,
                cx: cam.cx.filter(|v| v.is_finite()).unwrap_or(width as f64 * 0.5),
                cy: cam.cy.filter(|v| v.is_finite()).unwrap_or(height as f64 * 0.5),
                depth_scale: cam
                    .depth_scale
                    .filter(|v| v.is_finite() && *v > 0.0)
                    .unwrap_or(0.001),
                dist: [0.0; 5],
            })
        }
        _ => None,
    };
    Some((ext, intrinsics))
}

fn build_follow_runtime(
    cfg: &GatewayConfig,
    product_session_id: &str,
    sink: Arc<dyn FollowGoalSink>,
    cloud_ai: Option<&Arc<DosoGatewayClient>>,
) -> (Arc<FollowRuntime>, Option<Arc<RemoteVisionBackend>>) {
    let remote = cfg.vision_service_url.as_deref().and_then(|u| {
        match RemoteVisionBackend::new(u, Duration::from_secs(5)) {
            Ok(b) => Some(Arc::new(b)),
            Err(err) => {
                tracing::error!("invalid vision_service_url '{u}': {err}");
                None
            }
        }
    });

    let detector: Option<Arc<dyn DetectorBackend>> = if let Some(ref eng) = cfg.yolo_trt_engine {
        let so = TrtYoloBackend::default_so_path(eng);
        match TrtYoloBackend::load(so, eng) {
            Ok(b) => Some(Arc::new(b)),
            Err(err) => {
                tracing::warn!("YOLO TensorRT load failed: {err}");
                remote.clone().map(|r| r as Arc<dyn DetectorBackend>)
            }
        }
    } else {
        remote.clone().map(|r| r as Arc<dyn DetectorBackend>)
    };

    let appearance: Option<Arc<dyn AppearanceBackend>> = if let Some(ref eng) = cfg.dino_trt_engine {
        let so = TrtDinoBackend::default_so_path(eng);
        match TrtDinoBackend::load(so, eng) {
            Ok(b) => Some(Arc::new(b)),
            Err(err) => {
                tracing::warn!("DINO TensorRT load failed: {err}");
                remote.clone().map(|r| r as Arc<dyn AppearanceBackend>)
            }
        }
    } else {
        remote.clone().map(|r| r as Arc<dyn AppearanceBackend>)
    };

    let vlm: Option<Arc<dyn VlmBackend>> = cfg
        .vlm_url
        .as_deref()
        .and_then(|u| {
            match OpenAiVlmBackend::new(
                u,
                cfg.vlm_model.clone(),
                cfg.vlm_api_key.clone(),
                Duration::from_secs(15),
            ) {
                Ok(v) => Some(Arc::new(v) as Arc<dyn VlmBackend>),
                Err(err) => {
                    tracing::error!("invalid vlm_url '{u}': {err}");
                    None
                }
            }
        })
        .or_else(|| {
            cloud_ai.map(|client| {
                Arc::new(DosoGatewayVlmBackend::new(Arc::clone(client))) as Arc<dyn VlmBackend>
            })
        });

    let follow_cfg = FollowRuntimeConfig {
        follow: FollowConfig {
            product_session_id: product_session_id.to_owned(),
            follow_distance: cfg.follow_distance,
            target_distance: cfg.follow_distance,
            lost_timeout_s: cfg.follow_lost_timeout_s,
            ..Default::default()
        },
        ..Default::default()
    };
    (
        FollowRuntime::new(follow_cfg, detector, appearance, vlm, sink),
        remote,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn odom_transforms_into_map_frame_with_valid_tf() {
        let mut tel = LiveTelemetry::default();
        tel.odom.x = 1.0;
        tel.odom.y = 0.0;
        tel.odom.z = 0.44;
        tel.odom.yaw = 0.25;
        tel.odom.frame_id = "odom".to_owned();
        tel.odom.stamp_s = 1234.5;

        // Without TF, frame stays "odom" so callers do not treat raw odom as map.
        let raw = GatewayState::odom_json_locked(&tel, Duration::from_secs(5));
        assert_eq!(raw["frame_id"], "odom");
        assert_eq!(raw["ts"], 1234.5);

        // With 90 deg CCW map->odom TF at (10, 20, 2), (1, 0, 0.44) -> (10, 21, 2.44).
        let half = std::f64::consts::FRAC_PI_4;
        tel.localization.map_odom_tf = Some(json!({
            "valid": true,
            "tx": 10.0,
            "ty": 20.0,
            "tz": 2.0,
            "qx": 0.0,
            "qy": 0.0,
            "qz": half.sin(),
            "qw": half.cos(),
        }));
        let mapped = GatewayState::odom_json_locked(&tel, Duration::from_secs(5));
        assert_eq!(mapped["frame_id"], "map");
        assert!((mapped["x"].as_f64().unwrap() - 10.0).abs() < 1e-6);
        assert!((mapped["y"].as_f64().unwrap() - 21.0).abs() < 1e-6);
        assert!((mapped["z"].as_f64().unwrap() - 2.44).abs() < 1e-6);
        assert!(
            (mapped["yaw"].as_f64().unwrap() - (std::f64::consts::FRAC_PI_2 + 0.25)).abs() < 1e-6
        );

        // Invalid TF falls back to raw odom frame.
        tel.localization.map_odom_tf = Some(json!({"valid": false, "tx": 0.0, "ty": 0.0, "tz": 0.0}));
        let fallback = GatewayState::odom_json_locked(&tel, Duration::from_secs(5));
        assert_eq!(fallback["frame_id"], "odom");
    }

    #[test]
    fn emit_event_fanout_and_skip() {
        let mut cfg = GatewayConfig::default();
        cfg.no_zenoh = true;
        let state = GatewayState::new(cfg, crate::zenoh_bridge::OfflineMockBackend::new());

        // Zero subscribers -> skip envelope serialization and seq bump.
        let before = state.event_seq.load(Ordering::Relaxed);
        state.emit_event("state", json!({"x": 1}));
        assert_eq!(state.event_seq.load(Ordering::Relaxed), before);

        let mut rx = state.event_tx.subscribe();
        state.emit_event("state", json!({"x": 42}));
        let ev = rx.try_recv().unwrap();
        assert_eq!(ev.seq, before);
        let sse: Value = serde_json::from_str(&ev.sse_json).unwrap();
        let ws: Value = serde_json::from_str(&ev.ws_json).unwrap();
        assert_eq!(sse["type"], "snapshot");
        assert_eq!(sse["data"]["x"], 42);
        assert_eq!(ws["type"], "snapshot");
        assert_eq!(ws["data"]["x"], 42);

        // Path events preserve top-level points/frame_id flattening in SSE envelopes.
        state.emit_event("global_path", json!({"points": [{"x": 1.0, "y": 2.0, "z": 0.0}], "frame_id": "map"}));
        let path_ev = rx.try_recv().unwrap();
        let path_sse: Value = serde_json::from_str(&path_ev.sse_json).unwrap();
        assert_eq!(path_sse["type"], "global_path");
        assert_eq!(path_sse["frame_id"], "map");
        assert_eq!(path_sse["points"].as_array().map(Vec::len), Some(1));

        // Joint state events flatten top-level fields for Web SSE ingestion.
        state.emit_event(
            "joint_state",
            json!({"robot_model": "doso/thunder_v4", "stamp": 100.5, "source_age_s": 0.01, "names": ["FR_hip_joint"], "position": [0.1], "velocity": [0.0], "effort": [0.0]}),
        );
        let js_ev = rx.try_recv().unwrap();
        let js_sse: Value = serde_json::from_str(&js_ev.sse_json).unwrap();
        assert_eq!(js_sse["type"], "joint_state");
        assert_eq!(js_sse["robot_model"], "doso/thunder_v4");
        assert_eq!(js_sse["names"].as_array().map(Vec::len), Some(1));
    }

    #[test]
    fn lease_read_fast_path() {
        let mut cfg = GatewayConfig::default();
        cfg.no_zenoh = true;
        let state = GatewayState::new(cfg, crate::zenoh_bridge::OfflineMockBackend::new());
        assert_eq!(state.lease_json()["active"], false);

        *state.control_lease.write() = Some(ControlLease {
            lease_id: "l1".to_owned(),
            holder: "op-a".to_owned(),
            expires_at: Instant::now() + Duration::from_secs(30),
            ttl_ms: 30_000,
        });
        assert_eq!(state.lease_json()["active"], true);
        assert!(state.check_control_lease(Some("op-a")).is_ok());
        assert!(state.check_control_lease(Some("op-b")).is_err());

        *state.control_lease.write() = Some(ControlLease {
            lease_id: "l2".to_owned(),
            holder: "op-a".to_owned(),
            expires_at: Instant::now() - Duration::from_millis(1),
            ttl_ms: 100,
        });
        assert_eq!(state.lease_json()["active"], false);
        assert!(state.check_control_lease(Some("op-b")).is_ok());
    }

    #[test]
    fn cloud_atomics_track_ingest() {
        let mut cfg = GatewayConfig::default();
        cfg.no_zenoh = true;
        let state = GatewayState::new(cfg, crate::zenoh_bridge::OfflineMockBackend::new());
        assert_eq!(state.cloud_map_points(), 0);
        assert!(!state.cloud_is_fresh(Duration::from_secs(3)));

        let pts = [[0.0f32, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        assert!(state.ingest_points_pcld_v2(1, "map", &pts, true).is_some());
        assert!(state.cloud_map_points() > 0);
        assert!(state.cloud_is_fresh(Duration::from_secs(3)));

        let _ = state.reset_cloud_cache();
        assert_eq!(state.cloud_map_points(), 0);
    }

    // Verify NavigationState.physical_settled projects into HTTP nav status and SSE state snapshots.
    #[test]
    fn nav_physical_settled_projection() {
        let mut cfg = GatewayConfig::default();
        cfg.no_zenoh = true;
        let state = GatewayState::new(cfg, crate::zenoh_bridge::OfflineMockBackend::new());
        let before = state.navigation_status_json_locked(&state.telemetry.read(), 100.0);
        assert_eq!(before["physical_settled"], false);
        assert_eq!(before["motion"]["physical_settled"], false);

        let mut nav = lingtu_zenoh_bus::generated::messages::NavigationState::default();
        nav.lifecycle_state = enums::NavigationLifecycle::SUCCESS;
        nav.physical_settled = true;
        crate::zenoh_bridge::apply_nav_state_to_telemetry(&mut state.telemetry.write(), nav);

        let nav_json = state.navigation_status_json_locked(&state.telemetry.read(), 100.0);
        assert_eq!(nav_json["physical_settled"], true);
        assert_eq!(nav_json["motion"]["physical_settled"], true);

        let mut rx = state.event_tx.subscribe();
        state.emit_event("state", state.snapshot_json());
        let ev = rx.try_recv().unwrap();
        let sse: Value = serde_json::from_str(&ev.sse_json).unwrap();
        assert_eq!(sse["type"], "snapshot");
        assert_eq!(sse["data"]["navigation"]["physical_settled"], true);
        assert_eq!(sse["data"]["navigation"]["motion"]["physical_settled"], true);
    }

    #[test]
    fn safety_snapshot_on_demand_idle_standby_is_available() {
        let mut s = SafetySnapshot::default();
        s.driver_connected = true;
        s.driver_ready = false;
        s.motors_enabled = true;
        s.critical_fault = false;
        s.hw_estop_active = false;
        s.driver_owner = "none".to_owned();
        s.fsm = "standing".to_owned();
        for reason in [
            "",
            "idle_released",
            "stop_confirmed",
            "telemetry_snapshot",
            "body_action_accepted:stand",
            "command_accepted",
            "motors_enabled",
        ] {
            s.driver_reason = reason.to_owned();
            assert!(
                s.driver_motion_available(),
                "healthy driver_reason '{reason}' should remain available"
            );
        }

        s.driver_owner = String::new();
        s.fsm = "walking".to_owned();
        assert!(s.driver_motion_available());

        s.driver_owner = "driver".to_owned();
        assert!(s.driver_motion_available());
    }

    #[test]
    fn safety_snapshot_genuine_unready_states_remain_blocked() {
        let base = || SafetySnapshot {
            driver_connected: true,
            driver_ready: false,
            motors_enabled: true,
            critical_fault: false,
            hw_estop_active: false,
            driver_owner: "none".to_owned(),
            driver_reason: String::new(),
            fsm: "standing".to_owned(),
            ..SafetySnapshot::default()
        };

        let mut disconnected = base();
        disconnected.driver_connected = false;
        assert!(!disconnected.driver_motion_available());

        let mut grounded = base();
        grounded.fsm = "grounded".to_owned();
        assert!(!grounded.driver_motion_available());

        let mut damping = base();
        damping.fsm = "damping".to_owned();
        assert!(!damping.driver_motion_available());

        let mut disabled = base();
        disabled.motors_enabled = false;
        assert!(!disabled.driver_motion_available());

        let mut faulted = base();
        faulted.critical_fault = true;
        assert!(!faulted.driver_motion_available());

        let mut hw_estop = base();
        hw_estop.hw_estop_active = true;
        assert!(!hw_estop.driver_motion_available());

        let mut preempted = base();
        preempted.driver_owner = "yunzhuo".to_owned();
        assert!(!preempted.driver_motion_available());

        let mut ambiguous = base();
        ambiguous.driver_reason = "ambiguous_cmd_vel_writers".to_owned();
        assert!(!ambiguous.driver_motion_available());

        let mut external = base();
        external.driver_reason = "external_control_selected".to_owned();
        assert!(!external.driver_motion_available());
    }

    fn test_wp_item(id: &str, x: f64, y: f64) -> WaypointDispatchItem {
        WaypointDispatchItem {
            id: id.to_owned(),
            label: String::new(),
            x,
            y,
            z: 0.0,
            yaw: None,
            acceptance_radius_m: 0.4,
            max_speed_mps: 0.0,
            dwell_s: 0.0,
            pass_through: false,
        }
    }

    // Identical waypoint progress ticks must not rewrite checkpoint disk file on every 4 Hz tick.
    #[test]
    fn checkpoint_dedup_skips_unchanged() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu_gw_cp_dedup_{}",
            uuid::Uuid::new_v4().simple()
        ));
        let mut cfg = GatewayConfig::default();
        cfg.no_zenoh = true;
        cfg.inspection_dir = dir.clone();
        let state = GatewayState::new(cfg, crate::zenoh_bridge::OfflineMockBackend::new());

        let mut snap = WaypointMissionSnapshot {
            task_id: "wp-dedup".to_owned(),
            state: enums::WaypointMissionState::EXECUTING,
            state_name: "EXECUTING".to_owned(),
            loop_mode: "once".to_owned(),
            current_index: 0,
            waypoint_count: 2,
            completed_waypoints: 0,
            skipped_waypoints: 0,
            current_loop: 0,
            loop_count: 1,
            reverse_leg: false,
            returning_home: false,
            remaining_distance_m: 12.0,
            dwell_remaining_s: 0.0,
            current_waypoint_id: "w1".to_owned(),
            current_waypoint_label: String::new(),
            reason: "running".to_owned(),
            disconnect_policy: "pause".to_owned(),
            waypoints: vec![test_wp_item("w1", 1.0, 0.0), test_wp_item("w2", 2.0, 0.0)],
            updated_at_s: 100.0,
        };
        state.sync_waypoint_checkpoint_from_snapshot(&snap);
        let cp_path = state.waypoint_checkpoint_path();
        assert!(cp_path.is_file());

        // Remove file out-of-band: an unchanged 4 Hz tick must skip disk I/O completely.
        std::fs::remove_file(&cp_path).unwrap();
        snap.remaining_distance_m = 11.5;
        snap.updated_at_s = 100.25;
        state.sync_waypoint_checkpoint_from_snapshot(&snap);
        assert!(!cp_path.exists(), "unchanged snapshot must not rewrite checkpoint");

        // Advancing current_index triggers a real checkpoint write.
        snap.current_index = 1;
        snap.completed_waypoints = 1;
        state.sync_waypoint_checkpoint_from_snapshot(&snap);
        assert!(cp_path.is_file());
        let loaded = load_waypoint_checkpoint_file(&cp_path).unwrap().unwrap();
        assert_eq!(loaded.current_index, 1);
        assert_eq!(loaded.completed_waypoints, 1);
        let _ = std::fs::remove_dir_all(&dir);
    }

    // Disconnect watchdog retries after RPC error and preserves original mission checkpoint on -rth.
    #[test]
    fn disconnect_retry_preserves_checkpoint() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu_gw_disc_rth_{}",
            uuid::Uuid::new_v4().simple()
        ));
        let mut cfg = GatewayConfig::default();
        cfg.no_zenoh = true;
        cfg.inspection_dir = dir.clone();
        let mock = crate::zenoh_bridge::OfflineMockBackend::new();
        let state = GatewayState::new(cfg, mock.clone());

        let orig = WaypointMissionSnapshot {
            task_id: "patrol-9".to_owned(),
            state: enums::WaypointMissionState::EXECUTING,
            state_name: "EXECUTING".to_owned(),
            loop_mode: "loop".to_owned(),
            current_index: 1,
            waypoint_count: 3,
            completed_waypoints: 1,
            skipped_waypoints: 0,
            current_loop: 0,
            loop_count: 2,
            reverse_leg: false,
            returning_home: false,
            remaining_distance_m: 3.0,
            dwell_remaining_s: 0.0,
            current_waypoint_id: "w2".to_owned(),
            current_waypoint_label: String::new(),
            reason: "running".to_owned(),
            disconnect_policy: "return_home".to_owned(),
            waypoints: vec![
                test_wp_item("w1", 1.0, 0.0),
                test_wp_item("w2", 2.0, 0.0),
                test_wp_item("w3", 3.0, 0.0),
            ],
            updated_at_s: 10.0,
        };
        state.persist_waypoint_checkpoint_full(&orig, "stop", 0, 0.0, None, 0.4, [0.0; 3], None);
        state.telemetry.write().nav.waypoint_mission = Some(orig);
        let now = Instant::now();
        state.set_waypoint_disconnect_guard(Some(WaypointDisconnectGuard {
            task_id: "patrol-9".to_owned(),
            policy: WaypointDisconnectPolicy::ReturnHome,
            holder: None,
            home_xyz: [0.0, 0.0, 0.0],
            home_yaw: None,
            started_at: now,
            last_heartbeat_at: now,
            heartbeat_timeout: Some(Duration::from_secs(20)),
            lease_was_active: false,
            triggered: false,
        }));

        // Transient RPC error must NOT latch triggered=true, so the next tick retries.
        mock.set_fail_waypoint_cmd(true);
        let t_expired = now + Duration::from_secs(21);
        let act1 = state.evaluate_waypoint_disconnect_policy(t_expired).unwrap();
        assert!(state.apply_waypoint_disconnect_action(act1).is_err());

        mock.set_fail_waypoint_cmd(false);
        let act2 = state
            .evaluate_waypoint_disconnect_policy(t_expired)
            .expect("watchdog must retry after transient error");
        assert!(state.apply_waypoint_disconnect_action(act2).unwrap());
        assert!(
            state.evaluate_waypoint_disconnect_policy(t_expired).is_none(),
            "accepted action must latch triggered=true"
        );

        // Subsequent -rth snapshots from navd must not overwrite the original 3-point checkpoint.
        let rth_snap = WaypointMissionSnapshot {
            task_id: "patrol-9-rth".to_owned(),
            state: enums::WaypointMissionState::EXECUTING,
            state_name: "EXECUTING".to_owned(),
            loop_mode: "once".to_owned(),
            current_index: 0,
            waypoint_count: 1,
            completed_waypoints: 0,
            skipped_waypoints: 0,
            current_loop: 0,
            loop_count: 1,
            reverse_leg: false,
            returning_home: false,
            remaining_distance_m: 1.0,
            dwell_remaining_s: 0.0,
            current_waypoint_id: "home".to_owned(),
            current_waypoint_label: String::new(),
            reason: String::new(),
            disconnect_policy: "return_home".to_owned(),
            waypoints: vec![test_wp_item("home", 0.0, 0.0)],
            updated_at_s: 12.0,
        };
        state.sync_waypoint_checkpoint_from_snapshot(&rth_snap);
        let loaded = load_waypoint_checkpoint_file(&state.waypoint_checkpoint_path())
            .unwrap()
            .unwrap();
        assert_eq!(loaded.task_id, "patrol-9");
        assert_eq!(loaded.waypoints.len(), 3);
        assert_eq!(loaded.current_index, 1);
        let _ = std::fs::remove_dir_all(&dir);
    }

    // DOSO Brainstem owns motion under owner="grpc" when driver_lease_valid=true;
    // external gRPC preemptors (driver_lease_valid=false) remain blocked.
    #[test]
    fn doso_grpc_lease_available() {
        let mut s = SafetySnapshot {
            driver_connected: true,
            driver_ready: false,
            driver_lease_valid: true,
            motors_enabled: true,
            critical_fault: false,
            hw_estop_active: false,
            driver_owner: "grpc".to_owned(),
            driver_reason: "rpc_timeout".to_owned(),
            fsm: "walking".to_owned(),
            ..SafetySnapshot::default()
        };
        assert!(s.driver_motion_available());

        s.driver_lease_valid = false;
        assert!(!s.driver_motion_available());

        s.driver_lease_valid = true;
        s.hw_estop_active = true;
        assert!(!s.driver_motion_available());
    }

    // Outdoor missions without explicit disconnect_timeout_s must never self-abort after 20 s.
    #[test]
    fn waypoint_watchdog_opt_in() {
        let mut cfg = GatewayConfig::default();
        cfg.no_zenoh = true;
        let state = GatewayState::new(cfg, crate::zenoh_bridge::OfflineMockBackend::new());
        state.telemetry.write().nav.waypoint_mission = Some(WaypointMissionSnapshot {
            task_id: "patrol-outdoor".to_owned(),
            state: enums::WaypointMissionState::EXECUTING,
            state_name: "EXECUTING".to_owned(),
            loop_mode: "once".to_owned(),
            current_index: 0,
            waypoint_count: 1,
            completed_waypoints: 0,
            skipped_waypoints: 0,
            current_loop: 0,
            loop_count: 1,
            reverse_leg: false,
            returning_home: false,
            remaining_distance_m: 10.0,
            dwell_remaining_s: 0.0,
            current_waypoint_id: "w1".to_owned(),
            current_waypoint_label: String::new(),
            reason: "running".to_owned(),
            disconnect_policy: "return_home".to_owned(),
            waypoints: vec![test_wp_item("w1", 5.0, 0.0)],
            updated_at_s: 10.0,
        });
        let now = Instant::now();
        state.set_waypoint_disconnect_guard(Some(WaypointDisconnectGuard {
            task_id: "patrol-outdoor".to_owned(),
            policy: WaypointDisconnectPolicy::ReturnHome,
            holder: None,
            home_xyz: [0.0; 3],
            home_yaw: None,
            started_at: now,
            last_heartbeat_at: now,
            heartbeat_timeout: None,
            lease_was_active: false,
            triggered: false,
        }));
        assert!(
            state
                .evaluate_waypoint_disconnect_policy(now + Duration::from_secs(3600))
                .is_none(),
            "mission without explicit heartbeat timeout must not self-abort"
        );
    }

    // Stale cached depth frames (> 1.5 s old) must be ignored by sample_aligned_depth.
    #[test]
    fn sample_aligned_depth_rejects_stale_cache() {
        use lingtu_follow_core::{DepthBuffer, DepthPixels};

        let cfg = GatewayConfig {
            no_zenoh: true,
            ..Default::default()
        };
        let state = GatewayState::new(cfg, crate::zenoh_bridge::OfflineMockBackend::new());

        let fresh = Arc::new(DepthBuffer {
            width: 16,
            height: 16,
            ts: unix_now_s(),
            scale_m: 0.001,
            range_m: [0.25, 6.0],
            pixels: DepthPixels::U16(vec![2000u16; 16 * 16]),
        });
        *state.latest_depth.lock() = Some((fresh, None));
        let (d_fresh, _) = state.sample_aligned_depth(0.5, 0.5);
        assert!((d_fresh.unwrap() - 2.0).abs() < 1e-6);

        let stale = Arc::new(DepthBuffer {
            width: 16,
            height: 16,
            ts: unix_now_s() - 3.0,
            scale_m: 0.001,
            range_m: [0.25, 6.0],
            pixels: DepthPixels::U16(vec![2000u16; 16 * 16]),
        });
        *state.latest_depth.lock() = Some((stale, None));
        let (d_stale, _) = state.sample_aligned_depth(0.5, 0.5);
        assert!(d_stale.is_none());
    }

    // live_pose_map_snapshot surfaces map-frame pose + active map epoch only when odometry is fresh.
    #[test]
    fn pose_map_snapshot_respects_freshness_and_tf() {
        let cfg = GatewayConfig {
            no_zenoh: true,
            ..Default::default()
        };
        let state = GatewayState::new(cfg, crate::zenoh_bridge::OfflineMockBackend::new());

        let empty = state.live_pose_map_snapshot();
        assert!(empty.pose_map.is_none());
        assert!(empty.map_id.is_empty());

        {
            let mut tel = state.telemetry.write();
            tel.odom.x = 1.5;
            tel.odom.y = -0.5;
            tel.odom.z = 0.4;
            tel.odom.yaw = 0.2;
            tel.odom.orientation = [0.0, 0.0, 0.1_f64.sin(), 0.1_f64.cos()];
            tel.odom.frame_id = "map".to_owned();
            tel.odom.updated_at = Some(Instant::now());
            tel.map_runtime.active_map_id = Some("lab_f1".to_owned());
            tel.map_runtime.active_map_epoch = 7;
        }
        let snap = state.live_pose_map_snapshot();
        let (pose, ori) = snap.pose_map.expect("fresh map pose");
        assert_eq!(pose.frame_id, "map");
        assert!((pose.x - 1.5).abs() < 1e-6);
        assert!((ori[3] - 0.1_f64.cos()).abs() < 1e-6);
        assert_eq!(snap.map_id, "lab_f1");
        assert_eq!(snap.content_epoch, 7);

        // Untransformed odom without map_odom_tf must not masquerade as map frame.
        state.telemetry.write().odom.frame_id = "odom".to_owned();
        assert!(state.live_pose_map_snapshot().pose_map.is_none());
    }

    // Atomic whole-map replacement removes pre-loop ghost points, syncs cloud_epoch for /ws/scan,
    // emits stream 1 without an empty code=3 blank reset frame, and lazy incremental updates throttle.
    #[test]
    fn replace_map_cloud_syncs_epoch() {
        let cfg = GatewayConfig {
            no_zenoh: true,
            ..Default::default()
        };
        let state = GatewayState::new(cfg, crate::zenoh_bridge::OfflineMockBackend::new());
        let mut rx = state.cloud_tx.subscribe();

        // First lazy incremental update encodes immediately; immediate second call is throttled.
        let ghost = [[9.0_f32, 9.0, 0.5], [9.3, 9.0, 0.5]];
        assert!(state.ingest_points_lazy(1, "map", &ghost, false).is_some());
        assert!(state.ingest_points_lazy(1, "map", &[[8.0, 8.0, 0.5]], false).is_none());
        let (first_code, _) = rx.try_recv().expect("initial stream-1 frame");
        assert_eq!(first_code, 1);

        // Atomic replacement on loop closure bypasses throttle, bumps epoch atomically, and drops ghosts.
        let repaired = [[1.0_f32, 0.0, 0.2], [1.4, 0.0, 0.2], [1.8, 0.0, 0.2]];
        let frame = state
            .replace_map_cloud_atomic("map", &repaired, true)
            .expect("atomic replacement broadcasts to active viewer");
        let (code, broadcast) = rx.try_recv().expect("repaired stream-1 broadcast");
        assert_eq!(code, 1, "must emit stream 1 directly without empty code=3 flash");
        assert_eq!(broadcast, frame);
        assert!(rx.try_recv().is_err(), "no extra reset frame emitted");

        let guard = state.cloud.lock();
        assert_eq!(guard.epoch, 2);
        assert_eq!(state.cloud_epoch.load(Ordering::Relaxed), 2);
        assert_eq!(guard.map_sequence, 1);
        assert_eq!(guard.map_point_count, 3);
        assert!(guard.latest_scan_frame.is_none());
        assert!(
            guard
                .scene_cache
                .points_slice()
                .iter()
                .all(|p| p[0] < 3.0),
            "pre-loop ghost points must be completely replaced"
        );
    }

    // Keyframe map store preserves KFC1 chunks across same-session PGT1 loop updates and
    // clears cached chunks on hard-reset session_epoch bumps.
    #[test]
    fn keyframe_map_ingest_and_reset() {
        let cfg = GatewayConfig {
            no_zenoh: true,
            ..Default::default()
        };
        let state = GatewayState::new(cfg, crate::zenoh_bridge::OfflineMockBackend::new());
        let mut rx = state.kf_map_tx.subscribe();

        let make_chunk = |epoch: u64, kf_id: u32, pts: &[[i16; 3]]| -> Bytes {
            let mut b = Vec::with_capacity(52 + pts.len() * 6);
            b.extend_from_slice(&KFC1_MAGIC.to_le_bytes());
            b.extend_from_slice(&epoch.to_le_bytes());
            b.extend_from_slice(&kf_id.to_le_bytes());
            b.extend_from_slice(&(pts.len() as u32).to_le_bytes());
            b.extend_from_slice(&0.0025_f32.to_le_bytes());
            for f in [0.0_f32, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0] {
                b.extend_from_slice(&f.to_le_bytes());
            }
            for &[x, y, z] in pts {
                b.extend_from_slice(&x.to_le_bytes());
                b.extend_from_slice(&y.to_le_bytes());
                b.extend_from_slice(&z.to_le_bytes());
            }
            Bytes::from(b)
        };
        let make_table = |epoch: u64, rev: u64, loops: u32, count: u32| -> Bytes {
            let mut b = Vec::with_capacity(32 + count as usize * 32);
            b.extend_from_slice(&PGT1_MAGIC.to_le_bytes());
            b.extend_from_slice(&epoch.to_le_bytes());
            b.extend_from_slice(&rev.to_le_bytes());
            b.extend_from_slice(&loops.to_le_bytes());
            b.extend_from_slice(&loops.to_le_bytes());
            b.extend_from_slice(&count.to_le_bytes());
            for kf in 0..count {
                b.extend_from_slice(&kf.to_le_bytes());
                for f in [kf as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0] {
                    b.extend_from_slice(&f.to_le_bytes());
                }
            }
            Bytes::from(b)
        };

        assert!(state.ingest_keyframe_chunk(make_chunk(1, 0, &[[400, 0, 0]])));
        assert!(state.ingest_keyframe_chunk(make_chunk(1, 1, &[[800, 0, 0]])));
        assert!(state.ingest_pose_graph_table(make_table(1, 5, 1, 2)));
        let (chunks, pt) = state.snapshot_keyframe_map();
        assert_eq!(chunks.len(), 2, "same-session loop update must retain chunks");
        assert!(pt.is_some());
        assert!(rx.try_recv().is_ok());

        // Hard reset bumps session_epoch and wipes old chunks.
        assert!(state.ingest_pose_graph_table(make_table(2, 0, 0, 0)));
        let (chunks2, pt2) = state.snapshot_keyframe_map();
        assert!(chunks2.is_empty());
        assert!(pt2.is_some());
    }
}
