//! Pure-Rust online `RuntimeModeController` matching `src/lingtu/mode_controller.py`.
//!
//! Enforces mutex-serialized transitions, E-stop/SaveMap/recording motion-safety gates,
//! zero-speed stop confirmation prior to daemon reconfiguration, and safe fallback to
//! stationary `teleop` on partial failure.

use std::collections::BTreeMap;
use std::path::Path;
use std::sync::Arc;
use std::time::Instant;

use http::StatusCode;
use lingtu_zenoh_bus::generated::enums;
use parking_lot::{Mutex, RwLock};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use uuid::Uuid;

use crate::http_util::{is_safe_id, unix_now_s};
use crate::state::{GatewayState, MapActivationOp};

pub const DEFAULT_MODE: &str = "teleop";
pub const SUPPORTED_MODES: &[&str] = &["teleop", "teleop_avoid", "map", "nav", "explore"];

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ModeSpec {
    pub name: String,
    #[serde(default)]
    pub summary: String,
    #[serde(default)]
    pub default: bool,
    #[serde(default = "default_session_mode")]
    pub session_mode: String,
    #[serde(default = "default_slam_mode")]
    pub slam_mode: String,
    #[serde(default)]
    pub slam_mode_with_map: Option<String>,
    #[serde(default = "default_control_mode")]
    pub control_mode: String,
    #[serde(default = "default_true")]
    pub teleop_local_planner: bool,
    #[serde(default)]
    pub requires_map: bool,
    #[serde(default)]
    pub optional_map_coverage: bool,
    #[serde(default)]
    pub map_save_allowed: bool,
    #[serde(default)]
    pub map_save_allowed_live: Option<bool>,
    #[serde(default)]
    pub map_save_allowed_with_map: Option<bool>,
    #[serde(default)]
    pub skills: Vec<String>,
}

fn default_session_mode() -> String {
    "idle".to_owned()
}
fn default_slam_mode() -> String {
    "odometry".to_owned()
}
fn default_control_mode() -> String {
    "teleop".to_owned()
}
fn default_true() -> bool {
    true
}

#[derive(Debug, Clone, Default, Deserialize)]
pub struct ModeSwitchRequest {
    #[serde(alias = "target_mode")]
    pub mode: String,
    #[serde(default, alias = "map", alias = "map_id")]
    pub map_name: Option<String>,
    #[serde(default)]
    pub initial_pose: Option<InitialPoseInput>,
    #[serde(default)]
    pub allow_mapless: bool,
    #[serde(default, alias = "teleop_avoid")]
    pub teleop_local_planner: Option<bool>,
    #[serde(default)]
    pub reset_map: bool,
    #[serde(default)]
    pub reason: Option<String>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(untagged)]
pub enum InitialPoseInput {
    Array([f64; 4]),
    Object {
        x: f64,
        y: f64,
        #[serde(default)]
        z: f64,
        #[serde(default)]
        yaw: f64,
    },
}

impl InitialPoseInput {
    pub fn to_xyzyaw(&self) -> Result<[f64; 4], String> {
        let arr = match *self {
            Self::Array(a) => a,
            Self::Object { x, y, z, yaw } => [x, y, z, yaw],
        };
        if !arr.iter().all(|v| v.is_finite()) {
            return Err("initial_pose coordinates must be finite".to_owned());
        }
        Ok(arr)
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct ModeStatus {
    pub mode: String,
    pub default_mode: String,
    pub session_mode: String,
    pub slam_mode: String,
    pub control_mode: String,
    pub teleop_local_planner: bool,
    pub map_name: Option<String>,
    pub map_save_allowed: bool,
    pub switching: bool,
    pub target_mode: Option<String>,
    pub last_error: Option<String>,
    pub last_switched_at: Option<f64>,
    #[serde(skip)]
    pub updated_at: Instant,
}

impl ModeStatus {
    fn standby() -> Self {
        Self {
            mode: DEFAULT_MODE.to_owned(),
            default_mode: DEFAULT_MODE.to_owned(),
            session_mode: "idle".to_owned(),
            slam_mode: "odometry".to_owned(),
            control_mode: "teleop".to_owned(),
            teleop_local_planner: false,
            map_name: None,
            map_save_allowed: false,
            switching: false,
            target_mode: None,
            last_error: None,
            last_switched_at: None,
            updated_at: Instant::now(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct ModeSwitchError {
    pub status: StatusCode,
    pub code: &'static str,
    pub message: String,
    pub fallback_applied: bool,
}

impl ModeSwitchError {
    fn new(status: StatusCode, code: &'static str, message: impl Into<String>) -> Self {
        Self {
            status,
            code,
            message: message.into(),
            fallback_applied: false,
        }
    }
}

#[derive(Debug, Clone)]
struct FollowAutonomyLease {
    token: String,
    follow_task_id: Option<String>,
    restore_mode: String,
}

pub struct RuntimeModeController {
    specs: BTreeMap<String, ModeSpec>,
    status: RwLock<ModeStatus>,
    follow_lease: Mutex<Option<FollowAutonomyLease>>,
    follow_standby_restore_error: RwLock<Option<String>>,
    transition_lock: tokio::sync::Mutex<()>,
}

impl RuntimeModeController {
    pub fn load(modes_dir: &Path) -> Self {
        let mut specs = builtin_mode_specs();
        if let Ok(entries) = std::fs::read_dir(modes_dir) {
            for entry in entries.flatten() {
                let path = entry.path();
                if path.extension().and_then(|s| s.to_str()) != Some("yaml") {
                    continue;
                }
                if let Ok(raw) = std::fs::read_to_string(&path) {
                    if let Ok(spec) = serde_yaml::from_str::<ModeSpec>(&raw) {
                        if SUPPORTED_MODES.contains(&spec.name.as_str()) {
                            specs.insert(spec.name.clone(), spec);
                        }
                    }
                }
            }
        }
        Self {
            specs,
            status: RwLock::new(ModeStatus::standby()),
            follow_lease: Mutex::new(None),
            follow_standby_restore_error: RwLock::new(None),
            transition_lock: tokio::sync::Mutex::new(()),
        }
    }

    pub fn current_status(&self) -> ModeStatus {
        self.status.read().clone()
    }

    pub fn status_json(&self) -> Value {
        let st = self.status.read().clone();
        let restore_err = self.follow_standby_restore_error.read().clone();
        let modes: Vec<&ModeSpec> = SUPPORTED_MODES
            .iter()
            .filter_map(|m| self.specs.get(*m))
            .collect();
        json!({
            "mode": st.mode,
            "current_mode": st.mode,
            "default_mode": st.default_mode,
            "session_mode": st.session_mode,
            "slam_mode": st.slam_mode,
            "control_mode": st.control_mode,
            "teleop_local_planner": st.teleop_local_planner,
            "teleop_avoid": st.teleop_local_planner,
            "map_name": st.map_name,
            "map_save_allowed": st.map_save_allowed,
            "switching": st.switching,
            "target_mode": st.target_mode,
            "last_error": st.last_error,
            "last_switched_at": st.last_switched_at,
            "follow_standby_restore_error": restore_err,
            "available_modes": modes,
        })
    }

    pub fn follow_mode_blocker(&self) -> Option<&'static str> {
        let st = self.status.read();
        if st.switching {
            return Some("mode_switch_in_progress");
        }
        match st.mode.as_str() {
            "nav" | "teleop" | "teleop_avoid" => None,
            _ => Some("follow_mode_incompatible"),
        }
    }

    pub fn bind_follow_autonomy_task(&self, token: &str, follow_task_id: &str) {
        let mut lease = self.follow_lease.lock();
        if let Some(ref mut cur) = *lease {
            if cur.token == token {
                cur.follow_task_id = Some(follow_task_id.to_owned());
            }
        }
    }

    pub fn clear_follow_lease(&self) {
        *self.follow_lease.lock() = None;
    }

    pub async fn acquire_follow_autonomy_mode(
        &self,
        state: &Arc<GatewayState>,
        follow_task_id: Option<&str>,
    ) -> Result<Option<String>, String> {
        if state.is_estop_latched() {
            return Err("estop_latched".to_owned());
        }
        let current = self.current_status();
        if current.switching {
            return Err("mode_switch_in_progress".to_owned());
        }
        if current.mode == "nav" {
            return Ok(None);
        }
        if !matches!(current.mode.as_str(), "teleop" | "teleop_avoid") {
            return Err("follow_mode_incompatible".to_owned());
        }
        let req = ModeSwitchRequest {
            mode: "nav".to_owned(),
            map_name: None,
            initial_pose: None,
            allow_mapless: true,
            teleop_local_planner: Some(true),
            reset_map: false,
            reason: Some("visual_follow_autonomy".to_owned()),
        };
        self.switch_internal(state, req, true, true)
            .await
            .map_err(|e| e.code.to_owned())?;
        let token = Uuid::new_v4().simple().to_string();
        *self.follow_standby_restore_error.write() = None;
        *self.follow_lease.lock() = Some(FollowAutonomyLease {
            token: token.clone(),
            follow_task_id: follow_task_id.map(str::to_owned),
            restore_mode: current.mode,
        });
        Ok(Some(token))
    }

    pub async fn restore_follow_standby_mode(
        &self,
        state: &Arc<GatewayState>,
        lease_token: Option<&str>,
        follow_task_id: Option<&str>,
        reason: &str,
    ) {
        let matched = {
            let mut guard = self.follow_lease.lock();
            let matches = match guard.as_ref() {
                None => false,
                Some(cur) => {
                    let tok_ok = lease_token.is_none_or(|t| cur.token == t);
                    let id_ok = match (&cur.follow_task_id, follow_task_id) {
                        (Some(a), Some(b)) => a == b,
                        (Some(_), None) if lease_token.is_none() => false,
                        _ => true,
                    };
                    tok_ok && id_ok
                }
            };
            if matches {
                guard.take()
            } else {
                None
            }
        };
        let Some(lease) = matched else {
            return;
        };
        if self.current_status().mode != "nav" || state.is_estop_latched() {
            return;
        }
        let req = ModeSwitchRequest {
            mode: lease.restore_mode,
            map_name: None,
            initial_pose: None,
            allow_mapless: false,
            teleop_local_planner: None,
            reset_map: false,
            reason: Some(reason.to_owned()),
        };
        if let Err(err) = self.switch_internal(state, req, true, true).await {
            *self.follow_standby_restore_error.write() = Some(err.message);
        } else {
            *self.follow_standby_restore_error.write() = None;
        }
    }

    pub fn schedule_follow_standby_restore(
        &self,
        state: &Arc<GatewayState>,
        follow_task_id: &str,
        reason: &str,
    ) {
        let has_matching_lease = self.follow_lease.lock().as_ref().is_some_and(|l| {
            l.follow_task_id.as_deref() == Some(follow_task_id)
        });
        if !has_matching_lease {
            return;
        }
        if let Ok(handle) = tokio::runtime::Handle::try_current() {
            let state_cl = Arc::clone(state);
            let tid = follow_task_id.to_owned();
            let reason_owned = reason.to_owned();
            handle.spawn(async move {
                state_cl
                    .mode_controller
                    .restore_follow_standby_mode(&state_cl, None, Some(&tid), &reason_owned)
                    .await;
            });
        }
    }

    pub async fn switch(
        &self,
        state: &Arc<GatewayState>,
        req: ModeSwitchRequest,
    ) -> Result<Value, ModeSwitchError> {
        self.switch_internal(state, req, false, false).await
    }

    async fn switch_internal(
        &self,
        state: &Arc<GatewayState>,
        req: ModeSwitchRequest,
        preserve_visual_servo: bool,
        preserve_odometry: bool,
    ) -> Result<Value, ModeSwitchError> {
        let _guard = self.transition_lock.try_lock().map_err(|_| {
            ModeSwitchError::new(
                StatusCode::CONFLICT,
                "mode_switch_in_progress",
                "Another mode transition is already in progress",
            )
        })?;

        let target_mode = req.mode.trim().to_ascii_lowercase();
        let spec = self.specs.get(&target_mode).cloned().ok_or_else(|| {
            ModeSwitchError::new(
                StatusCode::BAD_REQUEST,
                "invalid_mode",
                format!(
                    "Unsupported mode '{}'; expected one of {}",
                    req.mode,
                    SUPPORTED_MODES.join(", ")
                ),
            )
        })?;

        let map_name = req
            .map_name
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_owned);

        let initial_pose = match &req.initial_pose {
            Some(p) => Some(p.to_xyzyaw().map_err(|e| {
                ModeSwitchError::new(StatusCode::BAD_REQUEST, "invalid_initial_pose", e)
            })?),
            None => None,
        };

        // Request contract validation matching `src/lingtu/mode_controller.py`.
        if target_mode == "nav" && map_name.is_none() && !req.allow_mapless {
            return Err(ModeSwitchError::new(
                StatusCode::BAD_REQUEST,
                "map_name_required",
                "Mode 'nav' requires map_name unless allow_mapless=true",
            ));
        }
        if matches!(target_mode.as_str(), "teleop" | "teleop_avoid") && map_name.is_some() {
            return Err(ModeSwitchError::new(
                StatusCode::BAD_REQUEST,
                "map_name_not_allowed",
                format!("Mode '{target_mode}' does not accept map_name"),
            ));
        }
        if initial_pose.is_some() && map_name.is_none() {
            return Err(ModeSwitchError::new(
                StatusCode::BAD_REQUEST,
                "initial_pose_requires_map",
                "initial_pose requires a map_name",
            ));
        }
        if target_mode == "teleop_avoid" && req.teleop_local_planner == Some(false) {
            return Err(ModeSwitchError::new(
                StatusCode::BAD_REQUEST,
                "conflicting_teleop_avoid",
                "Mode 'teleop_avoid' requires teleop_local_planner=true",
            ));
        }
        if target_mode == "teleop" && req.teleop_local_planner == Some(true) {
            return Err(ModeSwitchError::new(
                StatusCode::BAD_REQUEST,
                "conflicting_teleop_avoid",
                "Mode 'teleop' requires teleop_local_planner=false",
            ));
        }

        // Validate map name and resolve path if provided.
        let mut resolved_map_path = String::new();
        if let Some(ref name) = map_name {
            if !is_safe_map_name(name) {
                return Err(ModeSwitchError::new(
                    StatusCode::BAD_REQUEST,
                    "invalid_map_name",
                    "Invalid map_name",
                ));
            }
            let dir = state.config.maps_dir.join(name);
            let pcd = dir.join("map.pcd");
            if !dir.is_dir() && !pcd.is_file() {
                return Err(ModeSwitchError::new(
                    StatusCode::NOT_FOUND,
                    "map_not_found",
                    format!("Map '{name}' not found under {}", state.config.maps_dir.display()),
                ));
            }
            resolved_map_path = if pcd.is_file() {
                pcd.to_string_lossy().into_owned()
            } else {
                dir.to_string_lossy().into_owned()
            };
        }

        // Motion-safety gates: block before mutating any runtime state.
        if state.is_estop_latched() {
            return Err(ModeSwitchError::new(
                StatusCode::CONFLICT,
                "estop_latched",
                "Cannot switch mode while E-stop is latched; release E-stop first",
            ));
        }
        if let Some(job_id) = state.active_save_map_job_async().await {
            return Err(ModeSwitchError::new(
                StatusCode::CONFLICT,
                "map_save_in_progress",
                format!("Cannot switch mode while SaveMap job '{job_id}' is active"),
            ));
        }
        if let Some(rec_state) = state.active_recording_state_async().await {
            return Err(ModeSwitchError::new(
                StatusCode::CONFLICT,
                "recording_in_progress",
                format!("Cannot switch mode while recording is active ({rec_state})"),
            ));
        }

        {
            let mut st = self.status.write();
            st.switching = true;
            st.target_mode = Some(target_mode.clone());
            st.last_error = None;
        }
        // Wake Yunzhuo avoidance bridge immediately so switching to `teleop` drops Brainstem
        // delegation and switching states release active stick authority without polling lag.
        state.yunzhuo.notify_wake();

        let reason = req
            .reason
            .unwrap_or_else(|| format!("mode switch to {target_mode}"));
        if !preserve_visual_servo {
            let _ = state.follow.cancel_for_mode_switch(&reason).await;
            self.clear_follow_lease();
        }
        let (effective_control_mode, effective_avoid) = if spec.name == "map" {
            let avoid = req.teleop_local_planner.unwrap_or(spec.teleop_local_planner);
            (if avoid { "teleop_avoid" } else { "teleop" }, avoid)
        } else {
            (spec.control_mode.as_str(), spec.teleop_local_planner)
        };
        let current = self.current_status();
        // Preserve active SLAM state when only toggling avoidance in map mode or
        // between mapless teleop <-> teleop_avoid.
        let map_avoid_toggle = current.mode == "map"
            && target_mode == "map"
            && !req.reset_map
            && map_name == current.map_name
            && initial_pose.is_none();
        let teleop_avoid_toggle = matches!(current.mode.as_str(), "teleop" | "teleop_avoid")
            && matches!(target_mode.as_str(), "teleop" | "teleop_avoid")
            && current.mode != target_mode
            && !req.reset_map
            && current.map_name.is_none()
            && map_name.is_none()
            && initial_pose.is_none();
        let avoid_toggle_in_place = map_avoid_toggle || teleop_avoid_toggle;

        // Step 1: Confirm zero-speed stop before reconfiguring daemons (in-place map
        // avoidance toggle lets navd CONFIGURE_MODE switch atomically without wiping SLAM).
        if !map_avoid_toggle {
            let stop_res = self.confirm_stationary_stop(state, &reason).await;
            if let Err(err) = stop_res {
                {
                    let mut st = self.status.write();
                    st.switching = false;
                    st.target_mode = None;
                    st.last_error = Some(err.clone());
                }
                state.yunzhuo.notify_wake();
                return Err(ModeSwitchError::new(
                    StatusCode::SERVICE_UNAVAILABLE,
                    "stop_confirmation_failed",
                    err,
                ));
            }
        }

        // Step 2: Reconfigure mapd -> slamd -> navd -> lingtu_explore_dds.
        let apply_res = self
            .apply_runtime_target(
                state,
                &spec,
                effective_control_mode,
                effective_avoid,
                avoid_toggle_in_place,
                preserve_odometry,
                map_name.as_deref(),
                &resolved_map_path,
                initial_pose,
                &reason,
            )
            .await;

        match apply_res {
            Ok((slam_mode, map_save_allowed)) => {
                let now = unix_now_s();
                {
                    let mut st = self.status.write();
                    st.mode = spec.name.clone();
                    st.session_mode = spec.session_mode.clone();
                    st.slam_mode = slam_mode;
                    st.control_mode = effective_control_mode.to_owned();
                    st.teleop_local_planner = effective_avoid;
                    st.map_name = map_name.clone();
                    st.map_save_allowed = map_save_allowed;
                    st.switching = false;
                    st.target_mode = None;
                    st.last_error = None;
                    st.last_switched_at = Some(now);
                    st.updated_at = Instant::now();
                }
                {
                    let mut tel = state.telemetry.write();
                    tel.nav.control_mode = control_mode_enum(effective_control_mode);
                    tel.nav.teleop_local_planner = effective_avoid;
                    tel.nav.map_id = map_name.clone().unwrap_or_default();
                    tel.map_runtime.active_map_id = map_name.clone();
                    if spec.name != "explore" {
                        tel.exploration.active = false;
                        tel.exploration.state = "idle".to_owned();
                    }
                }
                let payload = state.mode_status_json();
                state.yunzhuo.notify_wake();
                state.runtime_logs.record(
                    &format!("Mode switched to {}", spec.name),
                    "ok",
                    "mode",
                    &reason,
                    "mode_controller",
                );
                state.emit_event("mode_changed", payload.clone());
                Ok(payload)
            }
            Err(err_msg) => {
                // Never run destructive standby fallback when an in-place avoidance toggle
                // failed before touching mapd/slamd, or an unsaved live map would be wiped.
                let (fallback_applied, message) = if avoid_toggle_in_place {
                    let mut st = self.status.write();
                    st.switching = false;
                    st.target_mode = None;
                    st.last_error = Some(err_msg.clone());
                    st.updated_at = Instant::now();
                    (false, err_msg)
                } else {
                    let fallback = self.fallback_to_standby(state, &err_msg).await;
                    let applied = fallback.is_ok();
                    let msg = match fallback {
                        Ok(()) => format!("{err_msg}; fell back to stationary {DEFAULT_MODE}"),
                        Err(fallback_err) => {
                            let detail =
                                format!("{err_msg}; standby fallback incomplete: {fallback_err}");
                            let mut st = self.status.write();
                            st.switching = false;
                            st.target_mode = None;
                            st.last_error = Some(detail.clone());
                            st.updated_at = Instant::now();
                            detail
                        }
                    };
                    (applied, msg)
                };
                state.yunzhuo.notify_wake();
                state
                    .runtime_logs
                    .record(&message, "warn", "mode", &reason, "mode_controller");
                state.emit_event("mode_changed", state.mode_status_json());
                Err(ModeSwitchError {
                    status: StatusCode::SERVICE_UNAVAILABLE,
                    code: "mode_switch_failed",
                    message,
                    fallback_applied,
                })
            }
        }
    }

    pub async fn stop(
        &self,
        state: &Arc<GatewayState>,
        reason: &str,
    ) -> Result<Value, ModeSwitchError> {
        let _ = state.follow.cancel_for_mode_switch(reason).await;
        self.clear_follow_lease();
        // Immediate motion stop prior to mode transition; propagate failure rather than
        // returning 200 OK when navd rejects or fails to confirm STOP.
        if let Err(err) = self.confirm_stationary_stop(state, reason).await {
            self.status.write().last_error = Some(err.clone());
            return Err(ModeSwitchError::new(
                StatusCode::SERVICE_UNAVAILABLE,
                "stop_confirmation_failed",
                err,
            ));
        }

        let current = self.current_status().mode;
        if current == DEFAULT_MODE {
            let payload = state.mode_status_json();
            state.yunzhuo.notify_wake();
            state.emit_event("mode_stopped", payload.clone());
            return Ok(payload);
        }

        self.switch(
            state,
            ModeSwitchRequest {
                mode: DEFAULT_MODE.to_owned(),
                map_name: None,
                initial_pose: None,
                allow_mapless: false,
                teleop_local_planner: Some(false),
                reset_map: false,
                reason: Some(reason.to_owned()),
            },
        )
        .await
    }

    async fn confirm_stationary_stop(
        &self,
        state: &Arc<GatewayState>,
        reason: &str,
    ) -> Result<(), String> {
        let backend = Arc::clone(&state.backend);
        let reason_owned = reason.to_owned();
        let explore_active = state.telemetry.read().exploration.active;

        tokio::task::spawn_blocking(move || {
            if explore_active {
                let _ = backend.send_explore_command(
                    enums::ExplorationCommandKind::STOP,
                    "",
                    "",
                    &reason_owned,
                );
            }
            let _ = backend.send_operator_sample(
                "gateway-mode-stop",
                1,
                1,
                0.0,
                0.0,
                0.0,
                false,
                false,
                200,
            );
            let outcome =
                backend.send_nav_simple(enums::NavigationCommandKind::STOP, "", &reason_owned)?;
            if !outcome.accepted {
                return Err(format!("navd rejected STOP: {}", outcome.reason));
            }
            backend.wait_for_stop(&outcome.request_id)
        })
        .await
        .map_err(|e| format!("stop task panicked: {e}"))??;

        let mut tel = state.telemetry.write();
        tel.teleop.last_vx = 0.0;
        tel.teleop.last_vy = 0.0;
        tel.teleop.last_wz = 0.0;
        tel.teleop.deadman_active = false;
        tel.exploration.active = false;
        tel.exploration.state = "idle".to_owned();
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    async fn apply_runtime_target(
        &self,
        state: &Arc<GatewayState>,
        spec: &ModeSpec,
        effective_control_mode: &str,
        teleop_avoid: bool,
        avoid_toggle_in_place: bool,
        preserve_odometry: bool,
        map_name: Option<&str>,
        map_path: &str,
        initial_pose: Option<[f64; 4]>,
        reason: &str,
    ) -> Result<(String, bool), String> {
        let has_map = map_name.is_some();
        let slam_mode = if preserve_odometry {
            "odometry".to_owned()
        } else if has_map {
            spec.slam_mode_with_map
                .clone()
                .unwrap_or_else(|| spec.slam_mode.clone())
        } else {
            spec.slam_mode.clone()
        };
        let map_save_allowed = if preserve_odometry {
            false
        } else if has_map {
            spec.map_save_allowed_with_map.unwrap_or(spec.map_save_allowed)
        } else {
            spec.map_save_allowed_live.unwrap_or(spec.map_save_allowed)
        };

        let slam_action = match (spec.name.as_str(), has_map) {
            ("teleop" | "teleop_avoid", _) => "start-odometry",
            ("map", true) => "restore-mapping",
            ("map", false) => "start-mapping",
            ("nav", true) => "start-localization",
            ("nav", false) => "start-odometry",
            ("explore", true) => "start-localization",
            ("explore", false) => "start-mapping",
            _ => "start-odometry",
        };
        let control_mode = control_mode_enum(effective_control_mode);
        let mode_name = spec.name.clone();
        let map_id = map_name.unwrap_or("").to_owned();
        let map_path_owned = map_path.to_owned();
        let reason_owned = reason.to_owned();
        let backend = Arc::clone(&state.backend);
        let skip_map_and_slam = avoid_toggle_in_place || preserve_odometry;

        tokio::task::spawn_blocking(move || {
            if !skip_map_and_slam {
                // 1) mapd activation/clear
                let map_op = if !map_id.is_empty() {
                    MapActivationOp::Stage
                } else {
                    MapActivationOp::Clear
                };
                let map_ack = backend.map_activation(map_op, &map_id, &reason_owned)?;
                if !map_ack.accepted {
                    return Err(format!("mapd rejected activation: {}", map_ack.reason));
                }

                // 2) slamd mode switch (direct Zenoh RPC, no slamctl subprocess)
                let slam_res = backend.send_slam_relocalization(
                    slam_action,
                    &map_path_owned,
                    initial_pose,
                    5.0,
                )?;
                if !slam_res.success {
                    return Err(format!("slamd {slam_action} failed: {}", slam_res.message));
                }
            }

            // 3) navd CONFIGURE_MODE (only nav/explore consume a static global map;
            // map/restore-mapping runs slamd in mapping mode so navd must not bind static map_path).
            let use_nav_map =
                matches!(mode_name.as_str(), "nav" | "explore") && !map_path_owned.is_empty();
            let nav_map_id = if use_nav_map { map_id.as_str() } else { "" };
            let nav_map_path = if use_nav_map {
                map_path_owned.as_str()
            } else {
                ""
            };
            let nav_ack = backend.configure_nav_mode(
                control_mode,
                teleop_avoid,
                nav_map_id,
                nav_map_path,
                &reason_owned,
            )?;
            if !nav_ack.accepted {
                return Err(format!("navd CONFIGURE_MODE rejected: {}", nav_ack.reason));
            }

            // 4) lingtu_explore_dds route config
            if mode_name == "explore" {
                let route = if map_id.is_empty() { "live" } else { "coverage" };
                let exp_ack = backend.send_explore_command(
                    enums::ExplorationCommandKind::CONFIGURE_ROUTE,
                    route,
                    &map_id,
                    &reason_owned,
                )?;
                if !exp_ack.accepted {
                    return Err(format!(
                        "explore CONFIGURE_ROUTE rejected: {}",
                        exp_ack.reason
                    ));
                }
            }
            Ok::<(), String>(())
        })
        .await
        .map_err(|e| format!("mode apply task panicked: {e}"))??;

        Ok((slam_mode, map_save_allowed))
    }

    async fn fallback_to_standby(
        &self,
        state: &Arc<GatewayState>,
        cause: &str,
    ) -> Result<(), String> {
        let reason = format!("mode_switch_fallback: {cause}");
        self.confirm_stationary_stop(state, &reason).await?;
        let spec = &self.specs[DEFAULT_MODE];
        self.apply_runtime_target(
            state,
            spec,
            "teleop",
            false,
            false,
            false,
            None,
            "",
            None,
            &reason,
        )
        .await?;
        {
            let mut st = self.status.write();
            *st = ModeStatus::standby();
            st.last_error = Some(cause.to_owned());
            st.last_switched_at = Some(unix_now_s());
        }
        {
            let mut tel = state.telemetry.write();
            tel.nav.control_mode = enums::NavigationControlMode::TELEOP;
            tel.nav.teleop_local_planner = false;
            tel.nav.map_id.clear();
            tel.map_runtime.active_map_id = None;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::GatewayConfig;
    use crate::zenoh_bridge::OfflineMockBackend;

    #[tokio::test]
    async fn mode_fallback_requires_stop() {
        let mock = OfflineMockBackend::new();
        let state = GatewayState::new(GatewayConfig::default(), mock.clone());

        let fallback = state
            .mode_controller
            .fallback_to_standby(&state, "mode configure failed")
            .await;

        assert!(fallback.is_err());
        assert_eq!(mock.recorded_nav_commands().len(), 1);
        assert!(mock.recorded_map_activations().is_empty());
        assert!(mock.recorded_slam_actions().is_empty());
    }

    // Web sends `teleop_avoid` while mapping; toggling avoidance must update navd only
    // without clearing mapd or resetting SLAM mapping state.
    #[tokio::test]
    async fn map_avoid_toggle_keeps_slam() {
        let mock = OfflineMockBackend::new();
        mock.set_stop_confirmed(true);
        let state = GatewayState::new(GatewayConfig::default(), mock.clone());

        let enter: ModeSwitchRequest =
            serde_json::from_value(json!({"mode": "map"})).unwrap();
        let res = state.mode_controller.switch(&state, enter).await.unwrap();
        assert_eq!(res["mode"], "map");
        assert_eq!(res["teleop_avoid"], true);
        assert_eq!(mock.recorded_slam_actions().len(), 1);
        assert_eq!(mock.recorded_map_activations().len(), 1);

        let toggle: ModeSwitchRequest = serde_json::from_value(json!({
            "mode": "map",
            "teleop_avoid": false,
            "reason": "operator_toggle_avoid"
        }))
        .unwrap();
        let toggled = state.mode_controller.switch(&state, toggle).await.unwrap();
        assert_eq!(toggled["mode"], "map");
        assert_eq!(toggled["control_mode"], "teleop");
        assert_eq!(toggled["teleop_avoid"], false);
        assert_eq!(toggled["teleop_local_planner"], false);
        assert_eq!(mock.recorded_slam_actions().len(), 1);
        assert_eq!(mock.recorded_map_activations().len(), 1);
        let last_nav = mock.recorded_nav_commands().pop().unwrap();
        assert_eq!(last_nav.0, enums::NavigationCommandKind::CONFIGURE_MODE);
        assert!(last_nav.1.contains("avoid=false"));
    }

    // Restoring an existing map for mapping must NOT bind static map_path on navd,
    // or navd's localization gate would reject slamd's "mapping" mode.
    #[tokio::test]
    async fn restore_mapping_leaves_nav_map_empty() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu_gw_restore_map_test_{}",
            std::process::id()
        ));
        let map_dir = dir.join("office");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&map_dir).unwrap();
        std::fs::write(map_dir.join("map.pcd"), b"dummy").unwrap();

        let mock = OfflineMockBackend::new();
        mock.set_stop_confirmed(true);
        let mut cfg = GatewayConfig::default();
        cfg.maps_dir = dir.clone();
        let state = GatewayState::new(cfg, mock.clone());

        let req: ModeSwitchRequest = serde_json::from_value(json!({
            "mode": "map",
            "map_name": "office"
        }))
        .unwrap();
        let res = state.mode_controller.switch(&state, req).await.unwrap();
        assert_eq!(res["mode"], "map");
        assert_eq!(res["map_name"], "office");
        let last_nav = mock.recorded_nav_commands().pop().unwrap();
        assert!(
            last_nav.1.contains(":map=:path=:"),
            "map mode must not pass static map_path to navd, got {}",
            last_nav.1
        );
        let _ = std::fs::remove_dir_all(&dir);
    }
}

pub fn control_mode_enum(name: &str) -> i32 {
    match name {
        "autonomy" => enums::NavigationControlMode::AUTONOMY,
        "teleop" => enums::NavigationControlMode::TELEOP,
        "teleop_avoid" => enums::NavigationControlMode::TELEOP_AVOID,
        _ => enums::NavigationControlMode::TELEOP_AVOID,
    }
}

pub fn is_safe_map_name(name: &str) -> bool {
    is_safe_id(name)
}

fn builtin_mode_specs() -> BTreeMap<String, ModeSpec> {
    let mut map = BTreeMap::new();
    map.insert(
        "teleop".to_owned(),
        ModeSpec {
            name: "teleop".to_owned(),
            summary: "Direct manual teleoperation without obstacle avoidance.".to_owned(),
            default: true,
            session_mode: "idle".to_owned(),
            slam_mode: "odometry".to_owned(),
            slam_mode_with_map: None,
            control_mode: "teleop".to_owned(),
            teleop_local_planner: false,
            requires_map: false,
            optional_map_coverage: false,
            map_save_allowed: false,
            map_save_allowed_live: None,
            map_save_allowed_with_map: None,
            skills: Vec::new(),
        },
    );
    map.insert(
        "teleop_avoid".to_owned(),
        ModeSpec {
            name: "teleop_avoid".to_owned(),
            summary: "Manual teleoperation with SCAN obstacle avoidance.".to_owned(),
            default: false,
            session_mode: "idle".to_owned(),
            slam_mode: "odometry".to_owned(),
            slam_mode_with_map: None,
            control_mode: "teleop_avoid".to_owned(),
            teleop_local_planner: true,
            requires_map: false,
            optional_map_coverage: false,
            map_save_allowed: false,
            map_save_allowed_live: None,
            map_save_allowed_with_map: None,
            skills: Vec::new(),
        },
    );
    map.insert(
        "map".to_owned(),
        ModeSpec {
            name: "map".to_owned(),
            summary: "Live SLAM mapping with obstacle-avoiding teleop.".to_owned(),
            default: false,
            session_mode: "mapping".to_owned(),
            slam_mode: "mapping".to_owned(),
            slam_mode_with_map: None,
            control_mode: "teleop_avoid".to_owned(),
            teleop_local_planner: true,
            requires_map: false,
            optional_map_coverage: false,
            map_save_allowed: true,
            map_save_allowed_live: Some(true),
            map_save_allowed_with_map: Some(true),
            skills: Vec::new(),
        },
    );
    map.insert(
        "nav".to_owned(),
        ModeSpec {
            name: "nav".to_owned(),
            summary: "Saved-map localization and autonomous navigation.".to_owned(),
            default: false,
            session_mode: "navigating".to_owned(),
            slam_mode: "localization".to_owned(),
            slam_mode_with_map: Some("localization".to_owned()),
            control_mode: "autonomy".to_owned(),
            teleop_local_planner: true,
            requires_map: true,
            optional_map_coverage: false,
            map_save_allowed: false,
            map_save_allowed_live: None,
            map_save_allowed_with_map: None,
            skills: vec![
                "goal_navigation".to_owned(),
                "inspection".to_owned(),
                "visual_tracking".to_owned(),
            ],
        },
    );
    map.insert(
        "explore".to_owned(),
        ModeSpec {
            name: "explore".to_owned(),
            summary: "Autonomous exploration (live mapping or saved-map coverage).".to_owned(),
            default: false,
            session_mode: "exploring".to_owned(),
            slam_mode: "mapping".to_owned(),
            slam_mode_with_map: Some("localization".to_owned()),
            control_mode: "autonomy".to_owned(),
            teleop_local_planner: true,
            requires_map: false,
            optional_map_coverage: true,
            map_save_allowed: false,
            map_save_allowed_live: Some(true),
            map_save_allowed_with_map: Some(false),
            skills: Vec::new(),
        },
    );
    map
}
