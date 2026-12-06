//! Shared gateway runtime state with monotonic freshness tracking and pluggable backend.

use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Weak};
use std::time::{Duration, Instant};

use bytes::Bytes;
use lingtu_follow_core::{FollowConfig, GoalAdmissionUpdate};
use lingtu_follow_rt::backends::{
    AppearanceBackend, DetectorBackend, OpenAiVlmBackend, RemoteVisionBackend, TrtDinoBackend,
    TrtYoloBackend, VlmBackend,
};
use lingtu_follow_rt::{
    FollowGoalSink, FollowRuntime, FollowRuntimeConfig, LiveIntakeHandle,
};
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
use crate::mode_controller::RuntimeModeController;
use crate::proxy::UpstreamTarget;
use crate::static_ui::StaticUi;
use crate::yunzhuo_bridge::{build_control_state, YunzhuoBridgeHandle};
use crate::zenoh_bridge::{check_recording_catalog_active, resolve_recording_root};

pub const DEFAULT_PORT: u16 = 5050;
pub const DEFAULT_TELEOP_DEADMAN_MS: u64 = 500;
pub const DEFAULT_FRESHNESS_SECS: u64 = 3;

#[derive(Debug, Clone)]
pub struct GatewayConfig {
    pub host: String,
    pub port: u16,
    pub web_dist: Option<PathBuf>,
    pub maps_dir: PathBuf,
    pub modes_dir: PathBuf,
    pub recording_root: PathBuf,
    pub inspection_dir: PathBuf,
    pub whep_url: String,
    pub agent_upstream: Option<String>,
    pub brainstem_admin_url: Option<String>,
    pub robot_model: String,
    pub no_zenoh: bool,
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
    pub profile: String,
    pub robot_name: String,
}

fn default_inspection_dir() -> PathBuf {
    if let Ok(raw) = std::env::var("LINGTU_INSPECTION_DIR") {
        let trimmed = raw.trim();
        if !trimmed.is_empty() {
            return PathBuf::from(trimmed);
        }
    }
    let home = std::env::var("HOME")
        .or_else(|_| std::env::var("USERPROFILE"))
        .ok()
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty());
    match home {
        Some(h) => PathBuf::from(h).join("data").join("lingtu").join("inspection"),
        None => PathBuf::from("data/lingtu/inspection"),
    }
}

impl Default for GatewayConfig {
    fn default() -> Self {
        let whep_url = std::env::var("LINGTU_WHEP_URL")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_else(|| "http://127.0.0.1:8889".to_owned());
        let agent_upstream = std::env::var("LINGTU_AGENT_UPSTREAM_URL")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty());
        let brainstem_admin_url = std::env::var("LINGTU_BRAINSTEM_ADMIN_URL")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty() && s != "-");
        let robot_model = std::env::var("LINGTU_ROBOT_MODEL")
            .ok()
            .map(|s| s.trim().to_owned())
            .unwrap_or_default();
        let domain_id = std::env::var("LINGTU_DDS_DOMAIN_ID")
            .ok()
            .and_then(|s| s.trim().parse::<u32>().ok())
            .unwrap_or(0);
        let maps_dir = std::env::var("LINGTU_MAPS_DIR")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from("data/maps"));
        let modes_dir = PathBuf::from("config/system/modes");
        let recording_root = resolve_recording_root();
        let inspection_dir = default_inspection_dir();
        let web_dist = {
            let p = PathBuf::from("web/dist");
            if p.is_dir() {
                Some(p)
            } else {
                None
            }
        };
        let profile = std::env::var("LINGTU_PROFILE")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_else(|| "standard".to_owned());
        let robot_name = std::env::var("LINGTU_ROBOT_NAME")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_else(|| "lingtu".to_owned());
        let camera_shm_name = std::env::var("LINGTU_CAMERA_COLOR_SHM")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_else(|| "/lingtu_camera_color".to_owned());
        let depth_shm_name = std::env::var("LINGTU_CAMERA_DEPTH_SHM")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_else(|| "/lingtu_camera_depth".to_owned());
        let vision_service_url = std::env::var("LINGTU_VISION_URL")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty());
        let yolo_trt_engine = std::env::var("LINGTU_YOLO_TRT_ENGINE")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty())
            .map(PathBuf::from);
        let dino_trt_engine = std::env::var("LINGTU_DINO_TRT_ENGINE")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty())
            .map(PathBuf::from);
        let vlm_url = std::env::var("LINGTU_VLM_URL")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty());
        let vlm_model = std::env::var("LINGTU_VLM_MODEL")
            .ok()
            .map(|s| s.trim().to_owned())
            .unwrap_or_default();
        let vlm_api_key = std::env::var("LINGTU_VLM_API_KEY")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty());

        Self {
            host: "0.0.0.0".to_owned(),
            port: DEFAULT_PORT,
            web_dist,
            maps_dir,
            modes_dir,
            recording_root,
            inspection_dir,
            whep_url,
            agent_upstream,
            brainstem_admin_url,
            robot_model,
            no_zenoh: false,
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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MapActivationOp {
    Stage,
    Restore,
    Verify,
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

    fn set_speed_limit(&self, max_speed_mps: f64, reason: &str) -> Result<CommandOutcome, String>;

    fn switch_profile(&self, profile: &str, reason: &str) -> Result<CommandOutcome, String>;

    fn send_operator_control(
        &self,
        source_id: &str,
        epoch: u64,
        seq: u64,
        action: i32,
        ttl_ms: u32,
        reason: &str,
    ) -> Result<(), String>;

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
        route: &str,
        map_id: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String>;

    fn send_slam_relocalization(
        &self,
        action: &str,
        map_path: &str,
        initial_pose: Option<[f64; 4]>,
        timeout_s: f64,
    ) -> Result<SlamRelocOutcome, String>;

    fn mapd_query(&self, request: Value) -> Result<Option<Value>, String>;

    fn map_activation(
        &self,
        op: MapActivationOp,
        map_id: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String>;

    fn clear_cloud(&self) -> Result<(), String>;

    fn read_camera_jpeg(&self) -> Option<(Vec<u8>, u32, u32)>;

    fn active_save_map_job(&self) -> Option<String> {
        None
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
            planner: "octoplanner3d".to_owned(),
            start: [0.0, 0.0, 0.0],
            goal: [x, y, z],
            path: vec![[0.0, 0.0, 0.0], [x, y, z]],
        })
    }

    fn send_directed_exploration(
        &self,
        target: Option<(f64, f64, f64)>,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        let _ = (target, reason);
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

    fn shutdown(&self) {}
}

#[derive(Debug, Clone, Default)]
pub struct OdomSnapshot {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub yaw: f64,
    pub vx: f64,
    pub vy: f64,
    pub wz: f64,
    pub frame_id: String,
    pub stamp_s: f64,
    pub updated_at: Option<Instant>,
}

impl OdomSnapshot {
    pub fn is_fresh(&self, max_age: Duration) -> bool {
        self.updated_at.is_some_and(|t| t.elapsed() <= max_age)
    }

    pub fn age_ms(&self) -> Option<u64> {
        self.updated_at.map(|t| t.elapsed().as_millis() as u64)
    }
}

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
        }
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
    pub goal: Option<[f64; 4]>,
    pub global_path: Vec<[f64; 3]>,
    pub local_path: Vec<[f64; 3]>,
    pub updated_at: Option<Instant>,
}

impl Default for NavSnapshot {
    fn default() -> Self {
        Self {
            control_mode: enums::NavigationControlMode::TELEOP,
            teleop_local_planner: false,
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
            goal: None,
            global_path: Vec::new(),
            local_path: Vec::new(),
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
    pub critical_fault: bool,
    pub zero_output: bool,
    pub fsm: String,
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
            critical_fault: false,
            zero_output: true,
            fsm: "stand".to_owned(),
            posture: "stand".to_owned(),
            gait: "trot".to_owned(),
            speed_scale: 1.0,
            speed_limit_mps: 1.0,
            updated_at: None,
        }
    }
}

#[derive(Debug, Clone)]
pub struct ExplorationSnapshot {
    pub active: bool,
    pub run_id: String,
    pub state: String,
    pub route: String,
    pub map_id: String,
    pub reason: String,
    pub updated_at: Option<Instant>,
}

impl Default for ExplorationSnapshot {
    fn default() -> Self {
        Self {
            active: false,
            run_id: String::new(),
            state: "idle".to_owned(),
            route: "live".to_owned(),
            map_id: String::new(),
            reason: String::new(),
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
    pub epoch: u32,
    pub map_sequence: u32,
    pub scan_sequence: u32,
    pub map_point_count: usize,
    pub scan_point_count: usize,
    pub updated_at: Option<Instant>,
}

impl Default for CloudStreamState {
    fn default() -> Self {
        Self {
            scene_cache: LtCloudSceneCache::new(0.15, 120_000, 1, 4, 2000),
            latest_map_frame: None,
            latest_scan_frame: None,
            epoch: 1,
            map_sequence: 0,
            scan_sequence: 0,
            map_point_count: 0,
            scan_point_count: 0,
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

#[derive(Debug, Clone, Default)]
pub struct BlackboxLocalState {
    pub active: bool,
    pub session_id: Option<String>,
    pub started_ns: u64,
    pub events: Vec<Value>,
}

pub struct GatewayState {
    pub config: GatewayConfig,
    pub started_at: Instant,
    pub session_id: String,
    pub auth: Arc<AuthConfig>,
    pub static_ui: StaticUi,
    pub whep_upstream: Option<UpstreamTarget>,
    pub agent_upstream: Option<UpstreamTarget>,
    pub backend: Arc<dyn RuntimeBackend>,
    pub mode_controller: RuntimeModeController,
    pub yunzhuo: Arc<YunzhuoBridgeHandle>,
    pub follow: Arc<FollowRuntime>,
    pub follow_intake: Mutex<Option<LiveIntakeHandle>>,
    pub runtime_logs: RuntimeLogBuffer,
    pub nav_tasks: RwLock<Vec<NavTaskRecord>>,
    pub map_operations: RwLock<Vec<Value>>,
    pub blackbox_local: Mutex<BlackboxLocalState>,
    pub telemetry: RwLock<LiveTelemetry>,
    pub cloud: Mutex<CloudStreamState>,
    pub event_tx: broadcast::Sender<SseEvent>,
    pub cloud_tx: broadcast::Sender<(u8, Bytes)>,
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
        let mode_controller = RuntimeModeController::load(&config.modes_dir);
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
        let session_id = uuid::Uuid::new_v4().to_string();

        Arc::new_cyclic(|weak| {
            let sink: Arc<dyn FollowGoalSink> = Arc::new(GatewayFollowSink {
                state: weak.clone(),
            });
            let follow = build_follow_runtime(&config, &session_id, sink);
            Self {
                config,
                started_at: Instant::now(),
                session_id,
                auth,
                static_ui,
                whep_upstream,
                agent_upstream,
                backend,
                mode_controller,
                yunzhuo,
                follow,
                follow_intake: Mutex::new(None),
                runtime_logs,
                nav_tasks: RwLock::new(Vec::new()),
                map_operations: RwLock::new(Vec::new()),
                blackbox_local: Mutex::new(BlackboxLocalState::default()),
                telemetry: RwLock::new(LiveTelemetry::default()),
                cloud: Mutex::new(CloudStreamState::default()),
                event_tx,
                cloud_tx,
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

    pub fn is_shutting_down(&self) -> bool {
        self.shutdown_flag.load(Ordering::Relaxed)
    }

    pub fn mark_shutting_down(&self) {
        self.shutdown_flag.store(true, Ordering::SeqCst);
        if let Some(intake) = self.follow_intake.lock().take() {
            intake.stop();
        }
        self.follow.shutdown();
        self.yunzhuo.notify_wake();
        self.backend.shutdown();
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

    pub fn is_estop_latched(&self) -> bool {
        self.telemetry.read().safety.estop_latched
    }

    pub fn active_save_map_job(&self) -> Option<String> {
        if let Some(job) = self.backend.active_save_map_job() {
            return Some(job);
        }
        self.local_active_save_map_job()
    }

    pub async fn active_save_map_job_async(self: &Arc<Self>) -> Option<String> {
        let backend = Arc::clone(&self.backend);
        if let Ok(Some(job)) =
            tokio::task::spawn_blocking(move || backend.active_save_map_job()).await
        {
            return Some(job);
        }
        self.local_active_save_map_job()
    }

    fn local_active_save_map_job(&self) -> Option<String> {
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

    pub fn active_recording_state(&self) -> Option<String> {
        if let Some(st) = self.backend.active_recording_state() {
            return Some(st);
        }
        self.local_active_recording_state()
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

    pub fn emit_event(&self, event: &str, data: Value) {
        let seq = self.event_seq.fetch_add(1, Ordering::Relaxed);
        let _ = self.event_tx.send(SseEvent {
            seq,
            event: event.to_owned(),
            data,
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
        let mut guard = self.cloud.lock();
        let (encode_points, seq) = if stream_code == 1 {
            if replace {
                guard.scene_cache.replace_points(points);
            } else {
                guard.scene_cache.merge_points(points, true);
            }
            guard.map_sequence = guard.map_sequence.wrapping_add(1);
            guard.map_point_count = guard.scene_cache.point_count();
            (guard.scene_cache.points_slice(), guard.map_sequence)
        } else {
            guard.scan_sequence = guard.scan_sequence.wrapping_add(1);
            guard.scan_point_count = points.len();
            (points, guard.scan_sequence)
        };
        let flat_xyz = encode_points.as_flattened();
        let count = encode_points.len() as u32;

        let fid_bytes = frame_id.as_bytes();
        let fid_len = fid_bytes.len().min(255);
        let stamp_s = unix_now_s();
        let plan = plan_v2_encode(
            flat_xyz,
            count,
            0.002,
            false,
            fid_len as u8,
            stamp_s,
            stream_code,
        )
        .ok()?;
        let mut buf = vec![0u8; plan.total_len];
        encode_v2_into(
            &mut buf,
            flat_xyz,
            count,
            None,
            &fid_bytes[..fid_len],
            guard.epoch,
            seq,
            stamp_s,
            stream_code,
            &plan,
        )
        .ok()?;

        let bytes = Bytes::from(buf);
        if stream_code == 1 {
            guard.latest_map_frame = Some(bytes.clone());
        } else if stream_code == 2 {
            guard.latest_scan_frame = Some(bytes.clone());
        }
        guard.updated_at = Some(Instant::now());
        drop(guard);

        let _ = self.cloud_tx.send((stream_code, bytes.clone()));
        Some(bytes)
    }

    pub fn reset_cloud_cache(&self) -> Bytes {
        let mut guard = self.cloud.lock();
        guard.scene_cache.clear();
        guard.epoch = guard.epoch.wrapping_add(1).max(1);
        guard.map_sequence = guard.map_sequence.wrapping_add(1);
        guard.map_point_count = 0;
        guard.latest_map_frame = None;
        guard.updated_at = Some(Instant::now());

        let fid = b"map";
        let stamp_s = unix_now_s();
        let plan = plan_v2_encode(&[], 0, 0.002, false, fid.len() as u8, stamp_s, 3)
            .expect("empty PCLD v2 reset plan");
        let mut buf = vec![0u8; plan.total_len];
        encode_v2_into(
            &mut buf,
            &[],
            0,
            None,
            fid,
            guard.epoch,
            guard.map_sequence,
            stamp_s,
            3,
            &plan,
        )
        .expect("empty PCLD v2 reset encode");
        drop(guard);

        let bytes = Bytes::from(buf);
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

    pub fn mode_status_json(&self) -> Value {
        let mut payload = self.mode_controller.status_json();
        if let Some(obj) = payload.as_object_mut() {
            obj.insert("available".to_owned(), Value::Bool(true));
            obj.insert("control_state".to_owned(), self.control_state_json());
            obj.insert("yunzhuo".to_owned(), self.yunzhuo_snapshot_json());
        }
        payload
    }

    pub fn snapshot_json(&self) -> Value {
        let mode = self.mode_status_json();
        let control_state = self.control_state_json();
        let yunzhuo = self.yunzhuo_snapshot_json();
        let tel = self.telemetry.read();
        let freshness = Duration::from_secs(DEFAULT_FRESHNESS_SECS);
        let cloud_points = self.cloud.lock().map_point_count;

        let nav_state_str = Self::nav_lifecycle_name(tel.nav.lifecycle_state);
        let safety = self.safety_json_locked(&tel, &control_state, &yunzhuo);
        json!({
            "timestamp": unix_now_s(),
            "iso_time": iso_now_utc(),
            "uptime_s": self.uptime_s(),
            "runtime": "lingtu_gateway_rs",
            "version": env!("CARGO_PKG_VERSION"),
            "profile": self.config.profile,
            "robot_name": self.config.robot_name,
            "robot_model": self.config.robot_model,
            "session_id": self.session_id,
            "zenoh_live": self.backend.is_live_zenoh(),
            "mode": mode,
            "control_state": control_state,
            "yunzhuo": yunzhuo,
            "robot": {
                "x": tel.odom.x,
                "y": tel.odom.y,
                "z": tel.odom.z,
                "yaw": tel.odom.yaw,
                "vx": tel.odom.vx,
                "vy": tel.odom.vy,
                "wz": tel.odom.wz,
                "frame_id": if tel.odom.frame_id.is_empty() { "map" } else { &tel.odom.frame_id },
                "fresh": tel.odom.is_fresh(freshness),
                "age_ms": tel.odom.age_ms(),
            },
            "pose": {
                "x": tel.odom.x,
                "y": tel.odom.y,
                "z": tel.odom.z,
                "yaw": tel.odom.yaw,
            },
            "localization": {
                "state": tel.localization.state,
                "quality": tel.localization.quality,
                "map_loaded": tel.localization.map_loaded,
                "map_name": tel.localization.map_name,
                "message": tel.localization.message,
                "track_against_map_supported": tel.localization.track_against_map_supported,
                "track_against_map_enabled": tel.localization.track_against_map_enabled,
                "fresh": tel.localization.updated_at.is_some_and(|t| t.elapsed() <= freshness),
            },
            "navigation": {
                "state": nav_state_str,
                "lifecycle_state": tel.nav.lifecycle_state,
                "control_mode": Self::control_mode_name(tel.nav.control_mode),
                "teleop_local_planner": tel.nav.teleop_local_planner,
                "active_task_id": tel.nav.active_task_id,
                "active_request_id": tel.nav.active_request_id,
                "map_id": tel.nav.map_id,
                "progress": tel.nav.progress,
                "authority": tel.nav.authority,
                "hold_reason": tel.nav.hold_reason,
                "failure_code": tel.nav.failure_code,
                "goal": tel.nav.goal.map(|g| json!({"x": g[0], "y": g[1], "z": g[2], "yaw": g[3]})),
                "global_path_len": tel.nav.global_path.len(),
                "local_path_len": tel.nav.local_path.len(),
                "fresh": tel.nav.updated_at.is_some_and(|t| t.elapsed() <= freshness),
            },
            "safety": safety,
            "exploration": {
                "active": tel.exploration.active,
                "run_id": tel.exploration.run_id,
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
            "follow": self.follow.status_json(),
        })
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
            "posture": s.posture,
            "gait": s.gait,
            "speed_scale": s.speed_scale,
            "speed_limit_mps": s.speed_limit_mps,
            "can_move": !s.estop_latched && !s.critical_fault,
            "delegated": delegated,
            "delegation_degraded": delegation_degraded,
            "control_state": control_state,
            "yunzhuo": yunzhuo,
        })
    }

    pub fn session_json(&self) -> Value {
        let mode = self.mode_controller.current_status();
        let tel = self.telemetry.read();
        json!({
            "session_id": self.session_id,
            "profile": self.config.profile,
            "robot_name": self.config.robot_name,
            "mode": mode.mode,
            "session_mode": mode.session_mode,
            "slam_mode": mode.slam_mode,
            "control_mode": mode.control_mode,
            "map_name": mode.map_name,
            "map_save_allowed": mode.map_save_allowed,
            "estop": tel.safety.estop_latched,
            "nav_state": Self::nav_lifecycle_name(tel.nav.lifecycle_state),
            "localization_state": tel.localization.state,
            "exploration_active": tel.exploration.active,
            "recording_active": tel.recording.active,
            "uptime_s": self.uptime_s(),
            "capabilities": {
                "teleop": true,
                "navigation": true,
                "mapping": true,
                "exploration": true,
                "video_whep": self.whep_upstream.is_some(),
                "semantic_agent": self.agent_upstream.is_some(),
                "native_follow": true,
                "auth_enabled": self.auth.enabled(),
            }
        })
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
            continue_motion: true,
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
            if !state.backend.is_live_zenoh()
                && !tid.is_empty()
                && res.as_ref().is_ok_and(|o| o.accepted)
            {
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
            state.emit_event("servo_status", status);
        }
    }

    fn on_task_terminated(&self, follow_task_id: &str, reason: &str) {
        if let Some(state) = self.state.upgrade() {
            state
                .mode_controller
                .schedule_follow_standby_restore(&state, follow_task_id, reason);
        }
    }
}

fn build_follow_runtime(
    cfg: &GatewayConfig,
    session_id: &str,
    sink: Arc<dyn FollowGoalSink>,
) -> Arc<FollowRuntime> {
    let remote = cfg
        .vision_service_url
        .as_deref()
        .and_then(|u| RemoteVisionBackend::new(u, Duration::from_secs(5)).ok())
        .map(Arc::new);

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

    let vlm: Option<Arc<dyn VlmBackend>> = cfg.vlm_url.as_deref().and_then(|u| {
        OpenAiVlmBackend::new(
            u,
            cfg.vlm_model.clone(),
            cfg.vlm_api_key.clone(),
            Duration::from_secs(15),
        )
        .map(|v| Arc::new(v) as Arc<dyn VlmBackend>)
        .ok()
    });

    let mut follow_cfg = FollowRuntimeConfig::default();
    follow_cfg.follow = FollowConfig {
        product_session_id: session_id.to_owned(),
        follow_distance: cfg.follow_distance,
        target_distance: cfg.follow_distance,
        lost_timeout_s: cfg.follow_lost_timeout_s,
        ..Default::default()
    };

    FollowRuntime::new(follow_cfg, detector, appearance, vlm, sink)
}
