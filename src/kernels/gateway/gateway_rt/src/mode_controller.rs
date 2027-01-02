//! Pure-Rust online `RuntimeModeController` matching `src/lingtu/mode_controller.py`.
//!
//! Enforces mutex-serialized transitions, E-stop/SaveMap/recording motion-safety gates,
//! zero-speed stop confirmation prior to daemon reconfiguration, and safe fallback to
//! stationary `teleop_avoid` on partial failure.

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
use crate::routes::maps::{extract_active_map_from_reply, read_active_map_file};
use crate::state::{ExplorationSnapshot, GatewayState, MapActivationOp};
use crate::zenoh_bridge::{
    explore_snapshot_active, explore_status_file, nav_status_file, read_fresh_status_file,
};

pub const DEFAULT_MODE: &str = "teleop_avoid";
pub const SUPPORTED_MODES: &[&str] = &["teleop", "teleop_avoid", "map", "nav", "explore"];

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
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
    "teleop_avoid".to_owned()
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
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(untagged)]
pub enum InitialPoseInput {
    Array4([f64; 4]),
    Array3([f64; 3]),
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
            Self::Array4(a) => a,
            Self::Array3([x, y, yaw]) => [x, y, 0.0, yaw],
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
    pub synced: bool,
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
            control_mode: "teleop_avoid".to_owned(),
            teleop_local_planner: true,
            map_name: None,
            map_save_allowed: false,
            switching: false,
            synced: true,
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
    available_modes_json: Value,
    status: RwLock<ModeStatus>,
    follow_lease: Mutex<Option<FollowAutonomyLease>>,
    follow_standby_restore_error: RwLock<Option<String>>,
    transition_lock: tokio::sync::Mutex<()>,
}

impl RuntimeModeController {
    pub fn load(modes_dir: &Path) -> Self {
        Self::load_with_sync(modes_dir, true)
    }

    pub fn load_with_sync(modes_dir: &Path, synced: bool) -> Self {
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
        let available_modes: Vec<&ModeSpec> = SUPPORTED_MODES
            .iter()
            .filter_map(|m| specs.get(*m))
            .collect();
        let available_modes_json = json!(available_modes);
        let mut standby = ModeStatus::standby();
        standby.synced = synced;
        Self {
            specs,
            available_modes_json,
            status: RwLock::new(standby),
            follow_lease: Mutex::new(None),
            follow_standby_restore_error: RwLock::new(None),
            transition_lock: tokio::sync::Mutex::new(()),
        }
    }

    pub fn try_lock_transition(
        &self,
    ) -> Result<tokio::sync::MutexGuard<'_, ()>, ModeSwitchError> {
        self.transition_lock.try_lock().map_err(|_| {
            ModeSwitchError::new(
                StatusCode::CONFLICT,
                "mode_switch_in_progress",
                "Another mode transition is already in progress",
            )
        })
    }

    pub fn set_switching(&self, switching: bool, target_mode: Option<String>) {
        let mut st = self.status.write();
        st.switching = switching;
        st.target_mode = target_mode;
        st.updated_at = Instant::now();
    }

    pub fn record_loaded_map(&self, map_name: &str) {
        let mut st = self.status.write();
        st.map_name = Some(map_name.to_owned());
        st.slam_mode = "localization".to_owned();
        st.synced = true;
        st.last_switched_at = Some(unix_now_s());
        st.updated_at = Instant::now();
    }

    pub fn reconcile_observed_mode(&self, state: &GatewayState) {
        let now = unix_now_s();
        let cur_status = {
            let st = self.status.read();
            if st.switching {
                return;
            }
            if st.synced && st.last_switched_at.is_some_and(|t| (now - t).abs() < 2.0) {
                return;
            }
            st.clone()
        };
        let inferred = {
            let tel = state.telemetry.read();
            if tel.nav.nav_state_updated_at.is_none() {
                return;
            }
            // Use a 10 s freshness grace in mode reconciliation so a brief slamd/mapd
            // pause does not wipe st.map_name to None.
            let freshness = std::time::Duration::from_secs(10);
            let loc_fresh = tel
                .localization
                .snapshot_updated_at
                .is_some_and(|t| t.elapsed() <= freshness)
                || tel
                    .localization
                    .updated_at
                    .is_some_and(|t| t.elapsed() <= freshness);
            let slam_mode_obs = if loc_fresh {
                tel.localization
                    .native_mode
                    .as_deref()
                    .map(|s| s.trim().to_ascii_lowercase())
                    .filter(|s| !s.is_empty())
                    .or_else(|| match tel.localization.state.to_ascii_uppercase().as_str() {
                        "MAPPING" => Some("mapping".to_owned()),
                        "LOCALIZED" | "TRACKING" | "RELOCALIZING" => {
                            Some("localization".to_owned())
                        }
                        _ => None,
                    })
            } else {
                None
            };
            // EXPLORATION_RUN_EVENT is transition-driven (no periodic heartbeat); do not
            // expire active state after DEFAULT_FRESHNESS_SECS.
            let explore_active = tel.exploration.active;
            let map_rt_fresh = tel
                .map_runtime
                .updated_at
                .is_some_and(|t| t.elapsed() <= freshness);
            let active_map = if map_rt_fresh && tel.map_runtime.active_map_id.is_some() {
                tel.map_runtime.active_map_id.clone()
            } else if !tel.nav.map_id.trim().is_empty() {
                Some(tel.nav.map_id.clone())
            } else if loc_fresh && tel.localization.map_loaded {
                tel.localization
                    .map_name
                    .clone()
                    .filter(|s| !s.trim().is_empty())
                    .or_else(|| (!map_rt_fresh).then(|| cur_status.map_name.clone()).flatten())
            } else {
                None
            };

            let keep_map_explore = cur_status.synced
                && cur_status.mode == "explore"
                && GatewayState::resolved_explore_route(&cur_status, &tel.exploration)
                    == Some("map")
                && active_map.is_some();
            let mapping_paused = loc_fresh
                && (tel
                    .localization
                    .global_map_state
                    .as_deref()
                    .is_some_and(|s| s.eq_ignore_ascii_case("paused"))
                    || tel
                        .localization
                        .reason
                        .as_deref()
                        .is_some_and(|s| s == "mapping_restored_relocalization_required"));
            // Restored-map mapping runs slamd in "localization" with mapping paused under
            // teleop/teleop_avoid until relocalization succeeds (matches recover_from_snapshots).
            let restored_map = slam_mode_obs.as_deref() == Some("localization")
                && active_map.is_some()
                && (mapping_paused || !cur_status.synced || cur_status.mode == "map");
            let in_map_mode = slam_mode_obs.as_deref() == Some("mapping") || restored_map;

            let avoid = tel.nav.control_mode != enums::NavigationControlMode::TELEOP
                && (tel.nav.teleop_local_planner
                    || tel.nav.control_mode == enums::NavigationControlMode::TELEOP_AVOID
                    || tel.nav.control_mode == enums::NavigationControlMode::AUTONOMY);
            let (mode, session_mode, default_slam, ctrl_str, default_save) =
                match tel.nav.control_mode {
                    enums::NavigationControlMode::AUTONOMY => {
                        if explore_active
                            || keep_map_explore
                            || slam_mode_obs.as_deref() == Some("mapping")
                        {
                            (
                                "explore",
                                "exploring",
                                if active_map.is_some() {
                                    "localization"
                                } else {
                                    "mapping"
                                },
                                "autonomy",
                                active_map.is_none(),
                            )
                        } else {
                            (
                                "nav",
                                "navigating",
                                if active_map.is_some() {
                                    "localization"
                                } else {
                                    "odometry"
                                },
                                "autonomy",
                                false,
                            )
                        }
                    }
                    ctrl => {
                        let ctrl_name = if ctrl == enums::NavigationControlMode::TELEOP {
                            "teleop"
                        } else {
                            "teleop_avoid"
                        };
                        if in_map_mode {
                            let def_slam = if restored_map { "localization" } else { "mapping" };
                            ("map", "mapping", def_slam, ctrl_name, true)
                        } else {
                            (ctrl_name, "idle", "odometry", ctrl_name, false)
                        }
                    }
                };
            let slam_mode = slam_mode_obs.unwrap_or_else(|| default_slam.to_owned());
            let map_save_allowed = default_save || slam_mode == "mapping";
            (
                mode.to_owned(),
                session_mode.to_owned(),
                slam_mode,
                ctrl_str.to_owned(),
                avoid,
                active_map,
                map_save_allowed,
            )
        };
        let (mode, session_mode, slam_mode, control_mode, avoid, map_name, map_save_allowed) =
            inferred;
        let mut changed = false;
        {
            let mut st = self.status.write();
            if st.switching {
                return;
            }
            if !st.synced
                || st.mode != mode
                || st.control_mode != control_mode
                || st.teleop_local_planner != avoid
                || st.slam_mode != slam_mode
                || st.map_name != map_name
                || st.map_save_allowed != map_save_allowed
            {
                st.mode = mode;
                st.session_mode = session_mode;
                st.slam_mode = slam_mode;
                st.control_mode = control_mode;
                st.teleop_local_planner = avoid;
                st.map_name = map_name;
                st.map_save_allowed = map_save_allowed;
                st.synced = true;
                st.updated_at = Instant::now();
                changed = true;
            }
        }
        if changed {
            state.yunzhuo.notify_wake();
            state.emit_event("mode", state.mode_status_json());
        }
    }

    pub fn current_status(&self) -> ModeStatus {
        self.status.read().clone()
    }

    fn build_recovered_status(
        &self,
        mode: &str,
        map_name: Option<String>,
        teleop_avoid: bool,
        slam_mode: &str,
    ) -> ModeStatus {
        let spec = self.specs.get(mode);
        let control_mode = if matches!(mode, "nav" | "explore") {
            "autonomy"
        } else if teleop_avoid {
            "teleop_avoid"
        } else {
            "teleop"
        };
        let has_map = map_name.is_some();
        let map_save_allowed = match mode {
            "map" => true,
            "explore" => !has_map,
            _ => false,
        };
        let session_mode = spec
            .map(|s| s.session_mode.clone())
            .unwrap_or_else(|| "idle".to_owned());
        ModeStatus {
            mode: mode.to_owned(),
            default_mode: DEFAULT_MODE.to_owned(),
            session_mode,
            slam_mode: slam_mode.to_owned(),
            control_mode: control_mode.to_owned(),
            teleop_local_planner: teleop_avoid,
            map_name,
            map_save_allowed,
            switching: false,
            synced: true,
            target_mode: None,
            last_error: None,
            last_switched_at: Some(unix_now_s()),
            updated_at: Instant::now(),
        }
    }

    /// Infers active runtime mode from fresh resident daemon snapshots (matching Python `_recover_live_mode`).
    pub fn recover_from_snapshots(
        &self,
        nav: Option<&Value>,
        slam: Option<&Value>,
        explore: Option<&Value>,
        active_map_fallback: Option<&str>,
    ) -> Option<(ModeStatus, Option<ExplorationSnapshot>)> {
        let str_field = |v: Option<&Value>, key: &str| -> String {
            v.and_then(|obj| obj.get(key))
                .and_then(Value::as_str)
                .map(str::trim)
                .unwrap_or("")
                .to_owned()
        };
        let nav_ctrl = str_field(nav, "control_mode").to_ascii_lowercase();
        let nav_map_id = str_field(nav, "map_id");
        let fallback_map = active_map_fallback
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_owned);
        let resolve_map = |primary: &str| -> Option<String> {
            if !primary.is_empty() {
                Some(primary.to_owned())
            } else if !nav_map_id.is_empty() {
                Some(nav_map_id.clone())
            } else {
                fallback_map.clone()
            }
        };
        let slam_alive = slam
            .and_then(|s| s.get("alive"))
            .and_then(Value::as_bool)
            == Some(true);
        let slam_mode = str_field(slam, "mode").to_ascii_lowercase();

        if let Some(exp) = explore.filter(|e| explore_snapshot_active(e)) {
            let route = str_field(Some(exp), "route").to_ascii_lowercase();
            let exp_map_id = exp
                .get("map")
                .and_then(|m| m.get("map_id"))
                .and_then(Value::as_str)
                .map(str::trim)
                .unwrap_or("");
            let is_map_route =
                route == "map" || !exp_map_id.is_empty() || (slam_alive && slam_mode == "localization");
            let recovered_map = if is_map_route {
                resolve_map(exp_map_id)
            } else {
                None
            };
            let recovered_slam = if recovered_map.is_some() {
                "localization"
            } else {
                "mapping"
            };
            let status = self.build_recovered_status("explore", recovered_map.clone(), true, recovered_slam);
            let exp_state = str_field(Some(exp), "state").to_ascii_lowercase();
            let exp_planner = exp.get("planner");
            let exp_frontier_count = exp
                .get("frontier_count")
                .and_then(Value::as_u64)
                .or_else(|| {
                    exp_planner
                        .and_then(|p| p.get("frontier_clusters"))
                        .and_then(Value::as_u64)
                });
            let exp_frontier_cells = exp
                .get("frontier_cells")
                .and_then(Value::as_u64)
                .or_else(|| {
                    exp_planner
                        .and_then(|p| p.get("frontier_cells"))
                        .and_then(Value::as_u64)
                });
            let exp_can_start = exp
                .get("can_start")
                .and_then(Value::as_bool)
                .or_else(|| exp.get("ready").and_then(Value::as_bool));
            let exp_blockers = exp
                .get("blockers")
                .and_then(Value::as_array)
                .map(|arr| {
                    arr.iter()
                        .filter_map(Value::as_str)
                        .map(str::to_owned)
                        .collect()
                })
                .unwrap_or_default();
            let exp_snap = ExplorationSnapshot {
                active: exp.get("active").and_then(Value::as_bool).unwrap_or(true)
                    && exp_state != "paused",
                run_id: str_field(Some(exp), "exploration_run_id"),
                product_session_id: str_field(Some(exp), "product_session_id"),
                state: if exp_state.is_empty() {
                    "running".to_owned()
                } else {
                    exp_state
                },
                route: if is_map_route { "map" } else { "live" }.to_owned(),
                map_id: recovered_map.unwrap_or_default(),
                reason: str_field(Some(exp), "reason"),
                frontier_count: exp_frontier_count,
                frontier_cells: exp_frontier_cells,
                can_start: exp_can_start,
                blockers: exp_blockers,
                updated_at: Some(Instant::now()),
            };
            return Some((status, Some(exp_snap)));
        }

        if slam_alive {
            if slam_mode == "localization" {
                if let Some(active) = resolve_map("") {
                    if matches!(nav_ctrl.as_str(), "teleop" | "teleop_avoid") {
                        return Some((
                            self.build_recovered_status(
                                "map",
                                Some(active),
                                nav_ctrl != "teleop",
                                "localization",
                            ),
                            None,
                        ));
                    }
                    return Some((
                        self.build_recovered_status("nav", Some(active), true, "localization"),
                        None,
                    ));
                }
            } else if slam_mode == "mapping" {
                let gm_state = slam
                    .and_then(|s| s.get("global_mapping"))
                    .and_then(|gm| gm.get("state"))
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .unwrap_or("")
                    .to_ascii_lowercase();
                if gm_state != "odometry_only" {
                    if nav_ctrl == "autonomy" {
                        return Some((
                            self.build_recovered_status("explore", None, true, "mapping"),
                            None,
                        ));
                    }
                    return Some((
                        self.build_recovered_status(
                            "map",
                            None,
                            nav_ctrl != "teleop",
                            "mapping",
                        ),
                        None,
                    ));
                }
            }
        }

        if nav_ctrl == "teleop" {
            return Some((
                self.build_recovered_status("teleop", None, false, "odometry"),
                None,
            ));
        }
        None
    }

    /// One-time startup recovery after a Gateway-only restart while resident daemons stayed up.
    pub fn recover_live_mode(&self, state: &GatewayState) {
        if !state.backend.is_live_zenoh() {
            return;
        }
        let env_age = |key: &str, default_s: f64| -> f64 {
            std::env::var(key)
                .ok()
                .and_then(|raw| raw.trim().parse::<f64>().ok())
                .filter(|v| v.is_finite() && *v > 0.0)
                .unwrap_or(default_s)
        };
        let explore = read_fresh_status_file(
            &explore_status_file(),
            "stamp_s",
            env_age("LINGTU_EXPLORE_STATUS_MAX_AGE_S", 6.0),
        );
        let nav = read_fresh_status_file(
            &nav_status_file(),
            "stamp_s",
            env_age("LINGTU_NAV_STATUS_MAX_AGE_S", 15.0),
        );
        let slam_path = state
            .config
            .slam_status_path
            .clone()
            .unwrap_or_else(|| std::path::PathBuf::from("/tmp/lingtu_slam_status.json"));
        let slam = read_fresh_status_file(&slam_path, "snapshot_written_at_s", 15.0);

        let needs_map_fallback = nav
            .as_ref()
            .and_then(|n| n.get("map_id"))
            .and_then(Value::as_str)
            .map(str::trim)
            .unwrap_or("")
            .is_empty()
            && (explore.as_ref().is_some_and(explore_snapshot_active)
                || slam.as_ref().is_some_and(|s| {
                    s.get("alive").and_then(Value::as_bool) == Some(true)
                        && s.get("mode")
                            .and_then(Value::as_str)
                            .is_some_and(|m| m.trim().eq_ignore_ascii_case("localization"))
                }));
        let active_map_fallback = if needs_map_fallback {
            state
                .backend
                .mapd_query(json!({"action": "get_active_map"}))
                .ok()
                .flatten()
                .and_then(|reply| extract_active_map_from_reply(&reply))
                .or_else(|| read_active_map_file(&state.config.maps_dir))
        } else {
            None
        };

        let Some((recovered, exp_snap)) = self.recover_from_snapshots(
            nav.as_ref(),
            slam.as_ref(),
            explore.as_ref(),
            active_map_fallback.as_deref(),
        ) else {
            return;
        };
        tracing::info!(
            mode = %recovered.mode,
            map = ?recovered.map_name,
            teleop_avoid = recovered.teleop_local_planner,
            "recovered live runtime mode from resident daemon snapshots"
        );
        {
            let mut st = self.status.write();
            *st = recovered.clone();
        }
        {
            let mut tel = state.telemetry.write();
            tel.nav.control_mode = control_mode_enum(&recovered.control_mode);
            tel.nav.teleop_local_planner = recovered.teleop_local_planner;
            tel.nav.map_id = recovered.map_name.clone().unwrap_or_default();
            tel.map_runtime.active_map_id = recovered.map_name.clone();
            if let Some(exp) = exp_snap {
                tel.exploration = exp;
            }
        }
    }

    pub fn status_json(&self) -> Value {
        let st = self.status.read().clone();
        self.status_json_for(&st)
    }

    pub fn status_json_for(&self, st: &ModeStatus) -> Value {
        let restore_err = self.follow_standby_restore_error.read().clone();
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
            "active_map": st.map_name,
            "map_save_allowed": st.map_save_allowed,
            "switching": st.switching,
            "synced": st.synced,
            "target_mode": st.target_mode,
            "last_error": st.last_error,
            "last_switched_at": st.last_switched_at,
            "updated_at": crate::http_util::unix_now_s(),
            "follow_standby_restore_error": restore_err,
            "available_modes": self.available_modes_json,
        })
    }

    pub fn follow_mode_blocker(&self) -> Option<&'static str> {
        let st = self.status.read();
        if st.switching {
            return Some("mode_switch_in_progress");
        }
        match st.mode.as_str() {
            "nav" | "teleop_avoid" => None,
            other => Some(Self::follow_blocker_code(other)),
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

    fn follow_blocker_code(mode: &str) -> &'static str {
        match mode {
            "teleop" => "follow_blocked_in_teleop_mode",
            "map" => "follow_blocked_in_map_mode",
            "explore" => "follow_blocked_in_explore_mode",
            _ => "follow_mode_incompatible",
        }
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
        if current.mode != "teleop_avoid" {
            return Err(Self::follow_blocker_code(&current.mode).to_owned());
        }
        let req = ModeSwitchRequest {
            mode: "nav".to_owned(),
            allow_mapless: true,
            teleop_local_planner: Some(true),
            reason: Some("visual_follow_autonomy".to_owned()),
            ..Default::default()
        };
        self.switch_internal(state, req, true, true, false)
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
            reason: Some(reason.to_owned()),
            ..Default::default()
        };
        if let Err(err) = self.switch_internal(state, req, true, true, false).await {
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
                // Serialize with stop_follow_coordinated so an explicit stop finishes
                // restoring standby before returning instead of losing the lease to this task.
                let _coord = state_cl.follow_coord_lock.lock().await;
                state_cl
                    .mode_controller
                    .restore_follow_standby_mode(&state_cl, None, Some(&tid), &reason_owned)
                    .await;
            });
        }
    }

    fn clear_switching_with_error(&self, state: &GatewayState, err: Option<String>) {
        {
            let mut st = self.status.write();
            st.switching = false;
            st.target_mode = None;
            if let Some(e) = err {
                st.last_error = Some(e);
            }
            st.updated_at = Instant::now();
        }
        state.yunzhuo.notify_wake();
    }

    pub async fn switch(
        &self,
        state: &Arc<GatewayState>,
        req: ModeSwitchRequest,
    ) -> Result<Value, ModeSwitchError> {
        self.switch_internal(state, req, false, false, false).await
    }

    async fn switch_internal(
        &self,
        state: &Arc<GatewayState>,
        req: ModeSwitchRequest,
        preserve_visual_servo: bool,
        preserve_odometry: bool,
        already_stopped: bool,
    ) -> Result<Value, ModeSwitchError> {
        let _guard = self.transition_lock.try_lock().map_err(|_| {
            ModeSwitchError::new(
                StatusCode::CONFLICT,
                "mode_switch_in_progress",
                "Another mode transition is already in progress",
            )
        })?;
        self.switch_locked(
            state,
            req,
            preserve_visual_servo,
            preserve_odometry,
            already_stopped,
        )
        .await
    }

    async fn switch_locked(
        &self,
        state: &Arc<GatewayState>,
        req: ModeSwitchRequest,
        preserve_visual_servo: bool,
        preserve_odometry: bool,
        already_stopped: bool,
    ) -> Result<Value, ModeSwitchError> {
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
            if !pcd.is_file() {
                return Err(ModeSwitchError::new(
                    StatusCode::NOT_FOUND,
                    "map_not_found",
                    format!("Map '{name}' not found under {}", state.config.maps_dir.display()),
                ));
            }
            resolved_map_path = pcd.to_string_lossy().into_owned();
        }

        // Motion-safety gates: block before mutating any runtime state.
        // Downward transitions to stationary standby (`teleop`/`teleop_avoid`, including
        // `POST /api/v1/mode/stop`) never authorize motion and leave navd E-stop latched.
        let is_stationary_standby = matches!(target_mode.as_str(), "teleop" | "teleop_avoid");
        if state.is_estop_latched() && !is_stationary_standby {
            return Err(ModeSwitchError::new(
                StatusCode::CONFLICT,
                "estop_latched",
                "Cannot switch mode while E-stop is latched; release E-stop first",
            ));
        }
        let (save_job_res, recording_state) = tokio::join!(
            state.active_save_map_job_async(),
            state.active_recording_state_async(),
        );
        match save_job_res {
            Ok(Some(job_id)) => {
                return Err(ModeSwitchError::new(
                    StatusCode::CONFLICT,
                    "map_save_in_progress",
                    format!("Cannot switch mode while SaveMap job '{job_id}' is active"),
                ));
            }
            Err(err) if is_stationary_standby => {
                if let Some(job_id) = state.local_active_save_map_job() {
                    return Err(ModeSwitchError::new(
                        StatusCode::CONFLICT,
                        "map_save_in_progress",
                        format!("Cannot switch mode while SaveMap job '{job_id}' is active"),
                    ));
                }
                tracing::warn!(
                    target_mode = %target_mode,
                    error = %err,
                    "mapd SaveMap status query failed; proceeding to stationary standby via local telemetry"
                );
            }
            Err(err) => {
                return Err(ModeSwitchError::new(
                    StatusCode::SERVICE_UNAVAILABLE,
                    "map_save_status_unavailable",
                    format!("Cannot verify SaveMap status before mode switch: {err}"),
                ));
            }
            Ok(None) => {}
        }
        if let Some(rec_state) = recording_state {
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
            self.clear_follow_lease();
            let _ = state.follow.cancel_for_mode_switch(&reason).await;
        }
        let effective_avoid = req
            .teleop_local_planner
            .unwrap_or(spec.teleop_local_planner);
        let effective_control_mode = if spec.name == "map" {
            if effective_avoid {
                "teleop_avoid"
            } else {
                "teleop"
            }
        } else {
            spec.control_mode.as_str()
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
        if !map_avoid_toggle && !already_stopped {
            if let Err(err) = self
                .confirm_stationary_stop(state, &reason, is_stationary_standby)
                .await
            {
                self.clear_switching_with_error(state, Some(err.clone()));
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
                    st.synced = true;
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
                    tel.safety.speed_scale = 1.0;
                    tel.teleop.authority_epoch = tel.teleop.authority_epoch.wrapping_add(1);
                    if spec.name == "explore" {
                        tel.exploration.route =
                            if map_name.is_some() { "map" } else { "live" }.to_owned();
                        tel.exploration.map_id = map_name.clone().unwrap_or_default();
                    } else {
                        tel.exploration.active = false;
                        tel.exploration.state = "idle".to_owned();
                        if tel.exploration.route == "map" {
                            tel.exploration.route = "live".to_owned();
                            tel.exploration.map_id.clear();
                        }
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
                state.emit_event("mode", payload.clone());
                Ok(payload)
            }
            Err((err_msg, mutated_runtime)) => {
                // Never run destructive standby fallback when nothing was mutated yet
                // (e.g. mapd rejected step 1 or an in-place avoidance toggle failed), or an
                // unsaved live map would be wiped unnecessarily.
                let (fallback_applied, message) = if avoid_toggle_in_place || !mutated_runtime {
                    let mut st = self.status.write();
                    st.switching = false;
                    st.target_mode = None;
                    st.last_error = Some(err_msg.clone());
                    st.updated_at = Instant::now();
                    (false, err_msg)
                } else {
                    let fallback = self.fallback_to_safe_teleop_avoid(state, &err_msg).await;
                    let applied = fallback.is_ok();
                    let msg = match fallback {
                        Ok(()) => format!("{err_msg}; fell back to stationary teleop_avoid"),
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
                state.emit_event("mode", state.mode_status_json());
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
        let _guard = self.transition_lock.try_lock().map_err(|_| {
            ModeSwitchError::new(
                StatusCode::CONFLICT,
                "mode_switch_in_progress",
                "Another mode transition is already in progress",
            )
        })?;
        self.clear_follow_lease();
        let _ = state.follow.cancel_for_mode_switch(reason).await;
        // Hold switching=true and wake Yunzhuo before stopping so RC cannot inject motion
        // during stop confirmation or between stop and standby transition.
        {
            let mut st = self.status.write();
            st.switching = true;
            st.target_mode = Some(DEFAULT_MODE.to_owned());
            st.last_error = None;
        }
        state.yunzhuo.notify_wake();

        // Always issue and confirm stationary stop BEFORE checking mode-transition gates
        // (SaveMap / active recording), so operator Stop never leaves navigation moving.
        if let Err(err) = self.confirm_stationary_stop(state, reason, true).await {
            self.clear_switching_with_error(state, Some(err.clone()));
            return Err(ModeSwitchError::new(
                StatusCode::SERVICE_UNAVAILABLE,
                "stop_confirmation_failed",
                err,
            ));
        }

        let current = self.current_status();
        if current.synced && current.mode == DEFAULT_MODE {
            self.clear_switching_with_error(state, None);
            let payload = state.mode_status_json();
            state.emit_event("mode", payload.clone());
            return Ok(payload);
        }

        let res = self
            .switch_locked(
                state,
                ModeSwitchRequest {
                    mode: DEFAULT_MODE.to_owned(),
                    teleop_local_planner: Some(true),
                    reason: Some(reason.to_owned()),
                    ..Default::default()
                },
                false,
                false,
                true,
            )
            .await;
        if res.is_err() {
            self.clear_switching_with_error(state, None);
        }
        res
    }

    async fn confirm_stationary_stop(
        &self,
        state: &Arc<GatewayState>,
        reason: &str,
        allow_disconnected_driver: bool,
    ) -> Result<(), String> {
        let backend = Arc::clone(&state.backend);
        let reason_owned = reason.to_owned();
        let explore_target = state.active_explore_identity();
        // A disconnected or unpowered driver is already uncommandable; do not stall
        // 4 s waiting for physical stop confirmation during mode/stop or downward standby.
        let skip_wait_for_stop = allow_disconnected_driver && {
            let tel = state.telemetry.read();
            let freshness = std::time::Duration::from_secs(crate::state::DEFAULT_FRESHNESS_SECS);
            let safety_fresh = tel
                .safety
                .updated_at
                .is_some_and(|t| t.elapsed() <= freshness);
            if safety_fresh {
                !tel.safety.driver_connected || !tel.safety.motors_enabled
            } else {
                state.backend.is_live_zenoh()
            }
        };

        tokio::task::spawn_blocking(move || {
            let mut explore_err: Option<String> = None;
            if let Some((run_id, sess_id)) = explore_target {
                match backend.send_explore_stop(&run_id, &sess_id, &reason_owned) {
                    Ok(ack) if ack.accepted => {}
                    Ok(ack) => {
                        explore_err = Some(format!(
                            "lingtu_explore_dds rejected STOP for '{run_id}': {}",
                            ack.reason
                        ));
                    }
                    Err(err) => {
                        explore_err = Some(format!(
                            "lingtu_explore_dds STOP failed for '{run_id}': {err}"
                        ));
                    }
                }
            }
            let outcome =
                backend.send_nav_simple(enums::NavigationCommandKind::STOP, "", &reason_owned)?;
            if !outcome.accepted {
                return Err(format!("navd rejected STOP: {}", outcome.reason));
            }
            if !skip_wait_for_stop {
                backend.wait_for_stop(&outcome.request_id)?;
            }
            if let Some(err) = explore_err {
                return Err(err);
            }
            Ok(())
        })
        .await
        .map_err(|e| format!("stop task panicked: {e}"))??;

        let mut tel = state.telemetry.write();
        tel.teleop.authority_epoch = tel.teleop.authority_epoch.wrapping_add(1);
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
    ) -> Result<(String, bool), (String, bool)> {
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
        let maps_dir = state.config.maps_dir.clone();
        let reason_owned = reason.to_owned();
        let backend = Arc::clone(&state.backend);
        let product_session_id = state.product_session_id.clone();
        let skip_map_and_slam = avoid_toggle_in_place || preserve_odometry;
        let reset_explore_route =
            mode_name != "explore" && state.telemetry.read().exploration.route == "map";

        tokio::task::spawn_blocking(move || {
            let mut active_epoch: i64 = 0;
            let mut mutated_runtime = false;
            if !skip_map_and_slam {
                // 1) mapd activation/clear via canonical rt/maps/query
                let map_op = if !map_id.is_empty() {
                    MapActivationOp::Stage
                } else {
                    MapActivationOp::Clear
                };
                // Only an explicit rejection (!accepted) guarantees mapd left state unchanged.
                // A timeout or transport error leaves mapd's active map unconfirmed, so treat
                // runtime as mutated to trigger stationary fallback recovery.
                let (map_ack, epoch) = backend
                    .map_activation_with_epoch(map_op, &map_id, &reason_owned)
                    .map_err(|e| (e, true))?;
                if !map_ack.accepted {
                    return Err((
                        format!("mapd rejected activation: {}", map_ack.reason),
                        false,
                    ));
                }
                mutated_runtime = true;
                active_epoch = epoch;

                // 2) slamd mode switch (default 90 s for large-map localization / restore-mapping).
                // Overlap navd PREWARM_MAP concurrently with slamd's cold PCD load so navd's
                // TopoNav3D map build hides behind localization startup.
                let slam_timeout_s =
                    if matches!(slam_action, "start-localization" | "restore-mapping") {
                        slam_load_timeout_s()
                    } else {
                        10.0
                    };
                let prewarm_nav = slam_action == "start-localization"
                    && matches!(mode_name.as_str(), "nav" | "explore")
                    && !map_path_owned.is_empty();
                let slam_res = if prewarm_nav {
                    let prewarm_reason = format!("mode_switch:{mode_name}");
                    std::thread::scope(|scope| {
                        let prewarm_handle = scope.spawn(|| {
                            if let Err(err) = backend.prewarm_nav_map(
                                &map_id,
                                &map_path_owned,
                                active_epoch,
                                &prewarm_reason,
                            ) {
                                tracing::debug!(
                                    map = %map_id,
                                    error = %err,
                                    "navd PREWARM_MAP best-effort prewarm failed"
                                );
                            }
                        });
                        let res = backend.send_slam_relocalization(
                            slam_action,
                            &map_path_owned,
                            initial_pose,
                            slam_timeout_s,
                        );
                        let _ = prewarm_handle.join();
                        res
                    })
                } else {
                    backend.send_slam_relocalization(
                        slam_action,
                        &map_path_owned,
                        initial_pose,
                        slam_timeout_s,
                    )
                }
                .map_err(|e| (e, mutated_runtime))?;
                if !slam_res.success {
                    return Err((
                        format!("slamd {slam_action} failed: {}", slam_res.message),
                        mutated_runtime,
                    ));
                }
            }

            // 3) navd CONFIGURE_MODE with canonical map_content_epoch
            let use_nav_map =
                matches!(mode_name.as_str(), "nav" | "explore") && !map_path_owned.is_empty();
            let nav_map_id = if use_nav_map { map_id.as_str() } else { "" };
            let nav_map_path = if use_nav_map {
                map_path_owned.as_str()
            } else {
                ""
            };
            let nav_epoch = if use_nav_map { active_epoch } else { 0 };
            let nav_ack = backend
                .configure_nav_mode_with_epoch(
                    &mode_name,
                    control_mode,
                    teleop_avoid,
                    nav_map_id,
                    nav_map_path,
                    nav_epoch,
                    &reason_owned,
                )
                .map_err(|e| (e, mutated_runtime))?;
            if !nav_ack.accepted {
                return Err((
                    format!("navd CONFIGURE_MODE rejected: {}", nav_ack.reason),
                    mutated_runtime,
                ));
            }
            mutated_runtime = true;

            // 4) lingtu_explore_dds route config
            if mode_name == "explore" {
                let route = if map_id.is_empty() { "live" } else { "map" };
                let occupancy_path = if map_id.is_empty() {
                    String::new()
                } else {
                    let cand = maps_dir.join(&map_id).join("occupancy_grid.npz");
                    if cand.is_file() {
                        cand.to_string_lossy().into_owned()
                    } else {
                        maps_dir
                            .join(&map_id)
                            .join("occupancy.npz")
                            .to_string_lossy()
                            .into_owned()
                    }
                };
                let exp_ack = backend
                    .send_explore_route(
                        enums::ExplorationCommandKind::CONFIGURE_ROUTE,
                        "",
                        &product_session_id,
                        route,
                        &map_id,
                        active_epoch,
                        &occupancy_path,
                        &reason_owned,
                    )
                    .map_err(|e| (e, mutated_runtime))?;
                if !exp_ack.accepted {
                    return Err((
                        format!("explore CONFIGURE_ROUTE rejected: {}", exp_ack.reason),
                        mutated_runtime,
                    ));
                }
            } else if reset_explore_route {
                let _ = backend.send_explore_route(
                    enums::ExplorationCommandKind::CONFIGURE_ROUTE,
                    "",
                    &product_session_id,
                    "live",
                    "",
                    0,
                    "",
                    &reason_owned,
                );
            }
            Ok::<(), (String, bool)>(())
        })
        .await
        .map_err(|e| (format!("mode apply task panicked: {e}"), true))??;

        Ok((slam_mode, map_save_allowed))
    }

    async fn fallback_to_safe_teleop_avoid(
        &self,
        state: &Arc<GatewayState>,
        cause: &str,
    ) -> Result<(), String> {
        let reason = format!("mode_switch_fallback: {cause}");
        self.confirm_stationary_stop(state, &reason, true).await?;
        let spec = &self.specs[DEFAULT_MODE];
        let control_mode = control_mode_enum(spec.control_mode.as_str());
        let teleop_avoid = spec.teleop_local_planner;
        let backend = Arc::clone(&state.backend);
        let reason_owned = reason.clone();
        // Run each daemon fallback independently so a mapd/slamd failure never leaves
        // navd split-brained in the previous autonomy mode.
        let errs = tokio::task::spawn_blocking(move || {
            let mut errs = Vec::new();
            match backend.map_activation_with_epoch(MapActivationOp::Clear, "", &reason_owned) {
                Ok((ack, _)) if !ack.accepted => errs.push(format!("mapd: {}", ack.reason)),
                Err(e) => errs.push(format!("mapd: {e}")),
                Ok(_) => {}
            }
            match backend.send_slam_relocalization("start-odometry", "", None, 10.0) {
                Ok(res) if !res.success => errs.push(format!("slamd: {}", res.message)),
                Err(e) => errs.push(format!("slamd: {e}")),
                Ok(_) => {}
            }
            match backend.configure_nav_mode_with_epoch(
                DEFAULT_MODE,
                control_mode,
                teleop_avoid,
                "",
                "",
                0,
                &reason_owned,
            ) {
                Ok(ack) if !ack.accepted => errs.push(format!("navd: {}", ack.reason)),
                Err(e) => errs.push(format!("navd: {e}")),
                Ok(_) => {}
            }
            errs
        })
        .await
        .map_err(|e| format!("fallback task panicked: {e}"))?;
        if !errs.is_empty() {
            return Err(errs.join("; "));
        }
        {
            let mut st = self.status.write();
            *st = ModeStatus::standby();
            st.last_error = Some(cause.to_owned());
            st.last_switched_at = Some(unix_now_s());
        }
        {
            let mut tel = state.telemetry.write();
            tel.nav.control_mode = enums::NavigationControlMode::TELEOP_AVOID;
            tel.nav.teleop_local_planner = true;
            tel.nav.map_id.clear();
            tel.map_runtime.active_map_id = None;
            tel.safety.speed_scale = 1.0;
            tel.teleop.authority_epoch = tel.teleop.authority_epoch.wrapping_add(1);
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
            .fallback_to_safe_teleop_avoid(&state, "mode configure failed")
            .await;

        assert!(fallback.is_err());
        assert_eq!(mock.recorded_nav_commands().len(), 1);
        assert!(mock.recorded_map_activations().is_empty());
        assert!(mock.recorded_slam_actions().is_empty());
    }

    // Empty map directory missing map.pcd must be rejected with 404 map_not_found,
    // and standby fallback must succeed when driver is disconnected.
    #[tokio::test]
    async fn map_pcd_required_and_disconnected_fallback() {
        let dir = std::env::temp_dir().join(format!("lt_mc_pcd_{}", Uuid::new_v4().simple()));
        std::fs::create_dir_all(dir.join("empty_map")).unwrap();

        let mock = OfflineMockBackend::new();
        mock.set_stop_confirmed(true);
        let cfg = GatewayConfig {
            maps_dir: dir.clone(),
            ..GatewayConfig::default()
        };
        let state = GatewayState::new(cfg, mock.clone());
        let err = state
            .mode_controller
            .switch(
                &state,
                serde_json::from_value(json!({"mode": "nav", "map_name": "empty_map"})).unwrap(),
            )
            .await
            .unwrap_err();
        assert_eq!(err.status, StatusCode::NOT_FOUND);
        assert_eq!(err.code, "map_not_found");

        mock.set_stop_confirmed(false);
        {
            let mut tel = state.telemetry.write();
            tel.safety.driver_connected = false;
            tel.safety.motors_enabled = false;
            tel.safety.updated_at = Some(Instant::now());
        }
        state
            .mode_controller
            .fallback_to_safe_teleop_avoid(&state, "injected")
            .await
            .expect("disconnected driver must not block standby fallback");
        assert_eq!(state.mode_controller.current_status().mode, DEFAULT_MODE);
        let _ = std::fs::remove_dir_all(&dir);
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

    struct OverrideMockBackend {
        inner: Arc<OfflineMockBackend>,
        live_zenoh: bool,
        first_map_activation_mode: Option<&'static str>,
        calls: std::sync::atomic::AtomicUsize,
    }

    impl crate::state::RuntimeBackend for OverrideMockBackend {
        fn is_live_zenoh(&self) -> bool { self.live_zenoh }
        fn send_nav_goal(&self, req: &crate::state::GoalDispatch) -> Result<crate::state::CommandOutcome, String> { self.inner.send_nav_goal(req) }
        fn send_nav_simple(&self, kind: i32, task_id: &str, reason: &str) -> Result<crate::state::CommandOutcome, String> { self.inner.send_nav_simple(kind, task_id, reason) }
        fn wait_for_stop(&self, request_id: &str) -> Result<(), String> { self.inner.wait_for_stop(request_id) }
        fn configure_nav_mode(&self, cm: i32, av: bool, mid: &str, mp: &str, r: &str) -> Result<crate::state::CommandOutcome, String> { self.inner.configure_nav_mode(cm, av, mid, mp, r) }
        fn set_speed_limit(&self, s: f64, r: &str) -> Result<crate::state::CommandOutcome, String> { self.inner.set_speed_limit(s, r) }
        fn switch_profile(&self, p: &str, r: &str) -> Result<crate::state::CommandOutcome, String> { self.inner.switch_profile(p, r) }
        fn send_operator_control(&self, s: &str, e: u64, q: u64, a: i32, t: u32, r: &str) -> Result<crate::state::CommandOutcome, String> { self.inner.send_operator_control(s, e, q, a, t, r) }
        fn send_operator_sample(&self, s: &str, e: u64, q: u64, vx: f64, vy: f64, wz: f64, d: bool, m: bool, f: u32) -> Result<(), String> { self.inner.send_operator_sample(s, e, q, vx, vy, wz, d, m, f) }
        fn send_explore_command(&self, k: i32, run: &str, sess: &str, rt: &str, mid: &str, r: &str) -> Result<crate::state::CommandOutcome, String> { self.inner.send_explore_command(k, run, sess, rt, mid, r) }
        fn send_slam_relocalization(&self, a: &str, mp: &str, ip: Option<[f64; 4]>, ts: f64) -> Result<crate::state::SlamRelocOutcome, String> { self.inner.send_slam_relocalization(a, mp, ip, ts) }
        fn mapd_query(&self, req: Value) -> Result<Option<Value>, String> {
            if self.live_zenoh { Ok(Some(json!({"jobs": []}))) } else { self.inner.mapd_query(req) }
        }
        fn map_activation(&self, op: MapActivationOp, map_id: &str, reason: &str) -> Result<crate::state::CommandOutcome, String> {
            if let Some(mode) = self.first_map_activation_mode {
                if self.calls.fetch_add(1, std::sync::atomic::Ordering::Relaxed) == 0 {
                    return if mode == "timeout" {
                        Err("mapd activation query timed out".to_owned())
                    } else {
                        Ok(crate::state::CommandOutcome {
                            accepted: false,
                            request_id: "rej-1".to_owned(),
                            task_id: String::new(),
                            reason: "map_not_found".to_owned(),
                        })
                    };
                }
            }
            self.inner.map_activation(op, map_id, reason)
        }
        fn clear_cloud(&self) -> Result<(), String> { self.inner.clear_cloud() }
        fn read_camera_jpeg(&self) -> Option<(Vec<u8>, u32, u32)> { None }
        fn send_plan_preview(&self, x: f64, y: f64, z: f64, r: f64, t: f64) -> Result<crate::state::PlanPreviewOutcome, String> { self.inner.send_plan_preview(x, y, z, r, t) }
    }

    // Map activation timeout leaves mapd state ambiguous and must trigger stationary fallback,
    // whereas an explicit rejection leaves runtime untouched without destructive fallback.
    #[tokio::test]
    async fn activation_timeout_triggers_fallback() {
        let wrap = |mode| {
            let mock = OfflineMockBackend::new();
            mock.set_stop_confirmed(true);
            GatewayState::new(
                GatewayConfig::default(),
                Arc::new(OverrideMockBackend {
                    inner: mock,
                    live_zenoh: false,
                    first_map_activation_mode: Some(mode),
                    calls: std::sync::atomic::AtomicUsize::new(0),
                }),
            )
        };
        let st_to = wrap("timeout");
        let err_to = st_to
            .mode_controller
            .switch(&st_to, serde_json::from_value(json!({"mode": "map"})).unwrap())
            .await
            .unwrap_err();
        assert!(err_to.fallback_applied, "ambiguous timeout must run stationary fallback");

        let st_rej = wrap("reject");
        let err_rej = st_rej
            .mode_controller
            .switch(&st_rej, serde_json::from_value(json!({"mode": "map"})).unwrap())
            .await
            .unwrap_err();
        assert!(!err_rej.fallback_applied, "explicit rejection must skip destructive fallback");
    }

    // Bug #8: live gateway starts unsynced, blocks premature RC delegation, forces stop() to
    // reconfigure daemons instead of short-circuiting, and reconciles from observed telemetry.
    #[tokio::test]
    async fn unsynced_startup_reconciles_mode() {
        let mock = OfflineMockBackend::new();
        mock.set_stop_confirmed(true);
        let state = GatewayState::new(
            GatewayConfig::default(),
            Arc::new(OverrideMockBackend {
                inner: mock.clone(),
                live_zenoh: true,
                first_map_activation_mode: None,
                calls: std::sync::atomic::AtomicUsize::new(0),
            }),
        );
        assert!(!state.mode_controller.current_status().synced);
        assert_eq!(crate::yunzhuo_bridge::should_delegate_mode(&state), (false, true));

        state
            .mode_controller
            .stop(&state, "test_unsynced_stop")
            .await
            .expect("unsynced stop must reconfigure back to standby");
        assert!(
            mock.recorded_nav_commands()
                .iter()
                .any(|(k, _)| *k == enums::NavigationCommandKind::CONFIGURE_MODE),
            "unsynced stop() must not short-circuit daemon reconfiguration"
        );
        assert!(state.mode_controller.current_status().synced);

        let state2 = GatewayState::new(
            GatewayConfig::default(),
            Arc::new(OverrideMockBackend {
                inner: OfflineMockBackend::new(),
                live_zenoh: true,
                first_map_activation_mode: None,
                calls: std::sync::atomic::AtomicUsize::new(0),
            }),
        );
        assert!(!state2.mode_controller.current_status().synced);
        {
            let mut tel = state2.telemetry.write();
            tel.nav.control_mode = enums::NavigationControlMode::AUTONOMY;
            tel.nav.map_id = "office".to_owned();
            tel.nav.nav_state_updated_at = Some(Instant::now());
            tel.nav.updated_at = Some(Instant::now());
            tel.localization.native_mode = Some("localization".to_owned());
            tel.localization.updated_at = Some(Instant::now());
        }
        state2.mode_controller.reconcile_observed_mode(&state2);
        let st2 = state2.mode_controller.current_status();
        assert!(st2.synced);
        assert_eq!(st2.mode, "nav");
        assert_eq!(st2.map_name.as_deref(), Some("office"));
        assert_eq!(crate::yunzhuo_bridge::should_delegate_mode(&state2), (true, false));
    }

    // InitialPoseInput accepts [x, y, yaw] (3-element) and [x, y, z, yaw] (4-element).
    #[test]
    fn initial_pose_array3_parses() {
        let p3: InitialPoseInput = serde_json::from_value(json!([1.5, -2.0, 0.75])).unwrap();
        assert_eq!(p3.to_xyzyaw().unwrap(), [1.5, -2.0, 0.0, 0.75]);
        let p4: InitialPoseInput = serde_json::from_value(json!([1.0, 2.0, 3.0, 0.5])).unwrap();
        assert_eq!(p4.to_xyzyaw().unwrap(), [1.0, 2.0, 3.0, 0.5]);
        assert!(serde_json::from_value::<InitialPoseInput>(json!([1.0, 2.0])).is_err());
    }

    // restore-mapping loads a saved PCD and must use the 90 s large-map SLAM timeout.
    #[tokio::test]
    async fn restore_mapping_load_timeout() {
        let dir = std::env::temp_dir().join(format!("lingtu_gw_rm_to_{}", Uuid::new_v4().simple()));
        let map_dir = dir.join("hall");
        std::fs::create_dir_all(&map_dir).unwrap();
        std::fs::write(map_dir.join("map.pcd"), b"dummy").unwrap();

        let mock = OfflineMockBackend::new();
        mock.set_stop_confirmed(true);
        let cfg = GatewayConfig {
            maps_dir: dir.clone(),
            ..GatewayConfig::default()
        };
        let state = GatewayState::new(cfg, mock.clone());
        let req: ModeSwitchRequest = serde_json::from_value(json!({
            "mode": "map",
            "map_name": "hall"
        }))
        .unwrap();
        state.mode_controller.switch(&state, req).await.unwrap();
        assert_eq!(
            mock.recorded_slam_timeouts().last(),
            Some(&("restore-mapping".to_owned(), 90.0))
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    // Mode switch sends real exploration run/session IDs on STOP, fails closed on STOP
    // rejection while still braking navd, and populates product_session_id on CONFIGURE_ROUTE.
    #[tokio::test]
    async fn mode_switch_explore_stop_ids() {
        let mock = OfflineMockBackend::new();
        mock.set_stop_confirmed(true);
        let state = GatewayState::new(GatewayConfig::default(), mock.clone());

        let enter_exp: ModeSwitchRequest = serde_json::from_value(json!({"mode": "explore"})).unwrap();
        state.mode_controller.switch(&state, enter_exp).await.unwrap();
        let routes = mock.recorded_explore_routes();
        assert_eq!(routes.len(), 1);
        assert!(!routes[0].0.is_empty(), "CONFIGURE_ROUTE must include product_session_id");
        assert_eq!(routes[0].1, "live");

        {
            let mut tel = state.telemetry.write();
            tel.exploration.active = true;
            tel.exploration.run_id = "exp-mode-99".to_owned();
            tel.exploration.product_session_id = "sess-mode-99".to_owned();
            tel.exploration.state = "running".to_owned();
        }
        mock.set_fail_explore_stop(true);
        let to_standby: ModeSwitchRequest =
            serde_json::from_value(json!({"mode": "teleop_avoid"})).unwrap();
        let err = state
            .mode_controller
            .switch(&state, to_standby.clone())
            .await
            .unwrap_err();
        assert_eq!(err.code, "stop_confirmation_failed");
        assert!(state.telemetry.read().exploration.active);
        assert_eq!(mock.recorded_explore_stops().len(), 1);
        assert_eq!(mock.recorded_explore_stops()[0].0, "exp-mode-99");
        assert_eq!(mock.recorded_explore_stops()[0].1, "sess-mode-99");
        // navd STOP must still have fired as a safety brake even though explore rejected STOP.
        assert!(mock
            .recorded_nav_commands()
            .iter()
            .any(|(k, _)| *k == enums::NavigationCommandKind::STOP));

        mock.set_fail_explore_stop(false);
        let ok = state.mode_controller.switch(&state, to_standby).await.unwrap();
        assert_eq!(ok["mode"], "teleop_avoid");
        assert_eq!(ok["explore_route"], Value::Null);
        assert!(!state.telemetry.read().exploration.active);
    }

    // Verify /api/v1/mode and session explore_route match Python: null outside explore,
    // "live" for mapless explore, and "map" for map-backed explore.
    #[tokio::test]
    async fn mode_explore_route_parity() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu_gw_exp_route_test_{}",
            uuid::Uuid::new_v4()
        ));
        let map_dir = dir.join("office");
        std::fs::create_dir_all(&map_dir).unwrap();
        std::fs::write(map_dir.join("map.pcd"), b"dummy").unwrap();

        let mock = OfflineMockBackend::new();
        mock.set_stop_confirmed(true);
        let cfg = GatewayConfig {
            maps_dir: dir.clone(),
            ..GatewayConfig::default()
        };
        let state = GatewayState::new(cfg, mock.clone());

        assert_eq!(state.mode_status_json()["explore_route"], Value::Null);
        assert_eq!(state.session_json()["explore_route"], Value::Null);

        let live_req: ModeSwitchRequest = serde_json::from_value(json!({"mode": "explore"})).unwrap();
        let live = state.mode_controller.switch(&state, live_req).await.unwrap();
        assert_eq!(live["explore_route"], "live");
        assert_eq!(state.snapshot_json()["mode"]["explore_route"], "live");
        assert_eq!(state.session_json()["explore_route"], "live");

        let map_req: ModeSwitchRequest =
            serde_json::from_value(json!({"mode": "explore", "map_name": "office"})).unwrap();
        let mapped = state.mode_controller.switch(&state, map_req).await.unwrap();
        assert_eq!(mapped["explore_route"], "map");
        assert_eq!(state.snapshot_json()["mode"]["explore_route"], "map");
        assert_eq!(state.session_json()["explore_route"], "map");
        assert_eq!(state.telemetry.read().exploration.route, "map");
        assert_eq!(state.telemetry.read().exploration.map_id, "office");

        let _ = std::fs::remove_dir_all(&dir);
    }

    // Startup snapshot recovery mirrors Python _recover_live_mode precedence.
    #[test]
    fn live_mode_recovery_snapshots() {
        let ctrl = RuntimeModeController::load(Path::new("nonexistent-modes"));

        // 1) Active live explore recovers mode + exploration identity.
        let exp_live = json!({
            "active": true,
            "route": "live",
            "state": "running",
            "exploration_run_id": "exp-rec-1",
            "product_session_id": "sess-rec-1"
        });
        let (st, exp) = ctrl
            .recover_from_snapshots(None, None, Some(&exp_live), None)
            .unwrap();
        assert_eq!(st.mode, "explore");
        assert_eq!(st.map_name, None);
        assert!(st.map_save_allowed);
        let exp = exp.unwrap();
        assert_eq!(exp.run_id, "exp-rec-1");
        assert_eq!(exp.product_session_id, "sess-rec-1");

        // 2) Active map-route explore recovers map_name & map_save_allowed=false.
        let exp_map = json!({
            "active": true,
            "route": "map",
            "state": "running",
            "map": {"map_id": "campus"},
            "exploration_run_id": "exp-rec-2"
        });
        let (st, _) = ctrl
            .recover_from_snapshots(None, None, Some(&exp_map), None)
            .unwrap();
        assert_eq!(st.mode, "explore");
        assert_eq!(st.map_name.as_deref(), Some("campus"));
        assert!(!st.map_save_allowed);

        // 3) Localization + autonomy -> nav; localization + teleop_avoid -> restored map.
        let slam_loc = json!({"alive": true, "mode": "localization"});
        let nav_auto = json!({"control_mode": "autonomy", "map_id": "office"});
        let (st, _) = ctrl
            .recover_from_snapshots(Some(&nav_auto), Some(&slam_loc), None, None)
            .unwrap();
        assert_eq!(st.mode, "nav");
        assert_eq!(st.map_name.as_deref(), Some("office"));
        assert!(!st.map_save_allowed);

        let nav_ta = json!({"control_mode": "teleop_avoid", "map_id": ""});
        let (st, _) = ctrl
            .recover_from_snapshots(Some(&nav_ta), Some(&slam_loc), None, Some("office"))
            .unwrap();
        assert_eq!(st.mode, "map");
        assert_eq!(st.map_name.as_deref(), Some("office"));
        assert!(st.map_save_allowed);
        assert!(st.teleop_local_planner);

        // 4) Live mapping -> map (or explore when nav=autonomy); odometry_only ignored.
        let slam_map = json!({"alive": true, "mode": "mapping"});
        let nav_raw = json!({"control_mode": "teleop"});
        let (st, _) = ctrl
            .recover_from_snapshots(Some(&nav_raw), Some(&slam_map), None, None)
            .unwrap();
        assert_eq!(st.mode, "map");
        assert!(st.map_save_allowed);
        assert!(!st.teleop_local_planner);

        let slam_odom_only = json!({
            "alive": true,
            "mode": "mapping",
            "global_mapping": {"state": "odometry_only"}
        });
        let (st, _) = ctrl
            .recover_from_snapshots(Some(&nav_raw), Some(&slam_odom_only), None, None)
            .unwrap();
        assert_eq!(st.mode, "teleop");
        assert!(!st.teleop_local_planner);
        assert!(!st.map_save_allowed);
    }

    #[test]
    fn teleop_default_speed_is_one() {
        assert!((crate::state::DEFAULT_TELEOP_MAX_LINEAR_MPS - 1.0).abs() < 1e-9);
    }

    // Switching to nav with a saved map overlaps navd PREWARM_MAP with slamd localization.
    #[tokio::test]
    async fn nav_switch_prewarms_map() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu-prewarm-{}",
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos()
        ));
        let map_dir = dir.join("office");
        std::fs::create_dir_all(&map_dir).unwrap();
        let pcd = map_dir.join("map.pcd");
        std::fs::write(&pcd, b"VERSION 0.7\n").unwrap();

        let mock = OfflineMockBackend::new();
        mock.set_stop_confirmed(true);
        let mut cfg = GatewayConfig::default();
        cfg.no_zenoh = true;
        cfg.maps_dir = dir.clone();
        let state = GatewayState::new(cfg, mock.clone());

        let req: ModeSwitchRequest =
            serde_json::from_value(json!({"mode": "nav", "map_name": "office"})).unwrap();
        let res = state.mode_controller.switch(&state, req).await.unwrap();
        assert_eq!(res["mode"], "nav");

        let prewarms = mock.recorded_prewarm_calls();
        assert_eq!(prewarms.len(), 1);
        assert_eq!(prewarms[0].0, "office");
        assert!(prewarms[0].1.ends_with("map.pcd"));
        assert_eq!(prewarms[0].2, 1);

        let _ = std::fs::remove_dir_all(&dir);
    }

    // Switching from map-backed nav to mapless explore must pass mode_name="explore"
    // so navd clears its stale static map binding via profile_name.
    #[tokio::test]
    async fn switch_threads_nav_profile_name() {
        let dir = std::env::temp_dir().join(format!("lingtu-prof-{}", Uuid::new_v4().simple()));
        let map_dir = dir.join("office");
        std::fs::create_dir_all(&map_dir).unwrap();
        std::fs::write(map_dir.join("map.pcd"), b"PCD").unwrap();

        let mock = OfflineMockBackend::new();
        mock.set_stop_confirmed(true);
        let cfg = GatewayConfig {
            maps_dir: dir.clone(),
            ..GatewayConfig::default()
        };
        let state = GatewayState::new(cfg, mock.clone());

        let nav_req: ModeSwitchRequest =
            serde_json::from_value(json!({"mode": "nav", "map_name": "office"})).unwrap();
        state.mode_controller.switch(&state, nav_req).await.unwrap();

        let exp_req: ModeSwitchRequest =
            serde_json::from_value(json!({"mode": "explore"})).unwrap();
        state.mode_controller.switch(&state, exp_req).await.unwrap();

        assert_eq!(
            mock.recorded_nav_configure_profiles(),
            vec!["nav".to_owned(), "explore".to_owned()]
        );
        let last_nav = mock.recorded_nav_commands().pop().unwrap();
        assert!(last_nav.1.contains(":map=:path=:profile=explore:"));

        let _ = std::fs::remove_dir_all(&dir);
    }

    // Reconcile must preserve map-backed explore both while idle awaiting /explore/start
    // and while active >3s after the last transition-driven EXPLORATION_RUN_EVENT.
    #[tokio::test]
    async fn reconcile_preserves_map_explore() {
        let dir = std::env::temp_dir().join(format!("lingtu-rec-exp-{}", Uuid::new_v4().simple()));
        let map_dir = dir.join("office");
        std::fs::create_dir_all(&map_dir).unwrap();
        std::fs::write(map_dir.join("map.pcd"), b"PCD").unwrap();

        let mock = OfflineMockBackend::new();
        mock.set_stop_confirmed(true);
        let cfg = GatewayConfig {
            maps_dir: dir.clone(),
            ..GatewayConfig::default()
        };
        let state = GatewayState::new(cfg, mock.clone());

        let req: ModeSwitchRequest =
            serde_json::from_value(json!({"mode": "explore", "map_name": "office"})).unwrap();
        state.mode_controller.switch(&state, req).await.unwrap();

        // Expire the 2s post-switch grace window while explore is idle.
        state.mode_controller.status.write().last_switched_at = Some(unix_now_s() - 5.0);
        {
            let mut tel = state.telemetry.write();
            tel.nav.control_mode = enums::NavigationControlMode::AUTONOMY;
            tel.nav.map_id = "office".to_owned();
            tel.nav.nav_state_updated_at = Some(Instant::now());
            tel.localization.native_mode = Some("localization".to_owned());
            tel.localization.map_loaded = true;
            tel.localization.updated_at = Some(Instant::now());
            tel.exploration.active = false;
            tel.exploration.route = "map".to_owned();
        }
        state.mode_controller.reconcile_observed_mode(&state);
        let idle_st = state.mode_controller.current_status();
        assert_eq!(idle_st.mode, "explore", "idle map-backed explore must not flip to nav");
        assert_eq!(idle_st.map_name.as_deref(), Some("office"));
        assert!(!idle_st.map_save_allowed);

        // Active exploration whose last event was >3s ago must stay explore even if unsynced.
        {
            let mut st = state.mode_controller.status.write();
            st.synced = false;
            st.mode = DEFAULT_MODE.to_owned();
        }
        {
            let mut tel = state.telemetry.write();
            tel.exploration.active = true;
            tel.exploration.updated_at = Instant::now().checked_sub(std::time::Duration::from_secs(10));
        }
        state.mode_controller.reconcile_observed_mode(&state);
        let active_st = state.mode_controller.current_status();
        assert_eq!(active_st.mode, "explore", "active explore >3s must not flip to nav");
        assert_eq!(active_st.map_name.as_deref(), Some("office"));
        assert!(!active_st.map_save_allowed);

        let _ = std::fs::remove_dir_all(&dir);
    }

    // Restored-map `map` mode runs slamd in localization with mapping paused under
    // teleop/teleop_avoid; reconcile must keep "map" instead of flipping to teleop*.
    #[tokio::test]
    async fn reconcile_preserves_restored_map() {
        let dir = std::env::temp_dir().join(format!("lingtu-rec-rmap-{}", Uuid::new_v4().simple()));
        let map_dir = dir.join("office");
        std::fs::create_dir_all(&map_dir).unwrap();
        std::fs::write(map_dir.join("map.pcd"), b"PCD").unwrap();

        let mock = OfflineMockBackend::new();
        mock.set_stop_confirmed(true);
        let cfg = GatewayConfig {
            maps_dir: dir.clone(),
            ..GatewayConfig::default()
        };
        let state = GatewayState::new(cfg, mock.clone());

        let req: ModeSwitchRequest =
            serde_json::from_value(json!({"mode": "map", "map_name": "office"})).unwrap();
        state.mode_controller.switch(&state, req).await.unwrap();
        state.mode_controller.status.write().last_switched_at = Some(unix_now_s() - 5.0);

        for (ctrl, expect_ctrl, expect_avoid) in [
            (enums::NavigationControlMode::TELEOP_AVOID, "teleop_avoid", true),
            (enums::NavigationControlMode::TELEOP, "teleop", false),
        ] {
            {
                let mut tel = state.telemetry.write();
                tel.nav.control_mode = ctrl;
                tel.nav.teleop_local_planner = expect_avoid;
                tel.nav.map_id.clear();
                tel.nav.nav_state_updated_at = Some(Instant::now());
                tel.localization.native_mode = Some("localization".to_owned());
                tel.localization.global_map_state = Some("paused".to_owned());
                tel.localization.map_loaded = true;
                tel.localization.updated_at = Some(Instant::now());
                tel.map_runtime.active_map_id = Some("office".to_owned());
                tel.map_runtime.updated_at = Some(Instant::now());
            }
            state.mode_controller.reconcile_observed_mode(&state);
            let st = state.mode_controller.current_status();
            assert_eq!(st.mode, "map", "restored map must stay map under {expect_ctrl}");
            assert_eq!(st.control_mode, expect_ctrl);
            assert_eq!(st.slam_mode, "localization");
            assert_eq!(st.map_name.as_deref(), Some("office"));
            assert!(st.map_save_allowed);
        }

        let _ = std::fs::remove_dir_all(&dir);
    }

    // mode/stop and downward switches to teleop/teleop_avoid must succeed while E-STOP is
    // latched, when lingtu_driver is disconnected/unpowered, or when SaveMap RPC times out
    // (while still honoring local save_job_active and blocking upward switches).
    #[tokio::test]
    async fn standby_unblocked_gates() {
        let mock = OfflineMockBackend::new();
        mock.set_stop_confirmed(true);
        let state = GatewayState::new(GatewayConfig::default(), mock.clone());

        state
            .mode_controller
            .switch(&state, serde_json::from_value(json!({"mode": "map"})).unwrap())
            .await
            .unwrap();

        // Latch E-STOP: upward switch stays blocked, downward mode/stop and teleop succeed.
        state.telemetry.write().safety.estop_latched = true;
        let up_err = state
            .mode_controller
            .switch(&state, serde_json::from_value(json!({"mode": "explore"})).unwrap())
            .await
            .unwrap_err();
        assert_eq!(up_err.code, "estop_latched");

        let stopped = state
            .mode_controller
            .stop(&state, "stop_under_estop")
            .await
            .expect("mode/stop must succeed while E-STOP is latched");
        assert_eq!(stopped["mode"], "teleop_avoid");
        assert!(state.is_estop_latched(), "mode/stop must keep E-STOP latched");

        let to_teleop = state
            .mode_controller
            .switch(&state, serde_json::from_value(json!({"mode": "teleop"})).unwrap())
            .await
            .expect("downward switch to teleop must succeed while E-STOP is latched");
        assert_eq!(to_teleop["mode"], "teleop");
        state.telemetry.write().safety.estop_latched = false;

        // Disconnected driver: skip wait_for_stop stall on mode/stop and standby switch.
        mock.set_stop_confirmed(false);
        {
            let mut tel = state.telemetry.write();
            tel.safety.driver_connected = false;
            tel.safety.motors_enabled = false;
            tel.safety.updated_at = Some(Instant::now());
        }
        let standby_disc = state
            .mode_controller
            .stop(&state, "stop_driver_disconnected")
            .await
            .expect("mode/stop must not stall when driver is disconnected");
        assert_eq!(standby_disc["mode"], "teleop_avoid");

        // SaveMap RPC timeout: falls back to local save_job_active for standby, 503 for map.
        mock.set_fail_save_map_query(true);
        let map_err = state
            .mode_controller
            .switch(&state, serde_json::from_value(json!({"mode": "map"})).unwrap())
            .await
            .unwrap_err();
        assert_eq!(map_err.code, "map_save_status_unavailable");

        state.telemetry.write().map_runtime.save_job_active = true;
        let save_block = state
            .mode_controller
            .switch(&state, serde_json::from_value(json!({"mode": "teleop"})).unwrap())
            .await
            .unwrap_err();
        assert_eq!(save_block.code, "map_save_in_progress");

        state.telemetry.write().map_runtime.save_job_active = false;
        let standby_ok = state
            .mode_controller
            .switch(&state, serde_json::from_value(json!({"mode": "teleop"})).unwrap())
            .await
            .expect("standby must fall back to local save_job_active on SaveMap RPC error");
        assert_eq!(standby_ok["mode"], "teleop");
    }

    // A brief 6 s pause in slamd/mapd updates must stay within the 10 s reconcile grace.
    #[tokio::test]
    async fn reconcile_map_grace_window() {
        let dir = std::env::temp_dir().join(format!("lingtu-rec-grace-{}", Uuid::new_v4().simple()));
        let map_dir = dir.join("office");
        std::fs::create_dir_all(&map_dir).unwrap();
        std::fs::write(map_dir.join("map.pcd"), b"PCD").unwrap();

        let mock = OfflineMockBackend::new();
        mock.set_stop_confirmed(true);
        let cfg = GatewayConfig {
            maps_dir: dir.clone(),
            ..GatewayConfig::default()
        };
        let state = GatewayState::new(cfg, mock);
        state
            .mode_controller
            .switch(
                &state,
                serde_json::from_value(json!({"mode": "map", "map_name": "office"})).unwrap(),
            )
            .await
            .unwrap();
        state.mode_controller.status.write().last_switched_at = Some(unix_now_s() - 10.0);

        let six_s_ago = Instant::now().checked_sub(std::time::Duration::from_secs(6));
        {
            let mut tel = state.telemetry.write();
            tel.nav.control_mode = enums::NavigationControlMode::TELEOP_AVOID;
            tel.nav.teleop_local_planner = true;
            tel.nav.map_id.clear();
            tel.nav.nav_state_updated_at = Some(Instant::now());
            tel.localization.native_mode = Some("localization".to_owned());
            tel.localization.global_map_state = Some("paused".to_owned());
            tel.localization.map_loaded = true;
            tel.localization.map_name = Some("office".to_owned());
            tel.localization.updated_at = six_s_ago;
            tel.map_runtime.active_map_id = Some("office".to_owned());
            tel.map_runtime.updated_at = six_s_ago;
        }
        state.mode_controller.reconcile_observed_mode(&state);
        let st = state.mode_controller.current_status();
        assert_eq!(st.mode, "map");
        assert_eq!(st.map_name.as_deref(), Some("office"));
        let _ = std::fs::remove_dir_all(&dir);
    }
}

pub(crate) fn slam_load_timeout_s() -> f64 {
    crate::state::env_positive_f64(&["LINGTU_SLAM_LOAD_TIMEOUT_S"], 90.0, 10.0, 300.0)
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
    let specs = [
        ModeSpec {
            name: "teleop".to_owned(),
            summary: "Direct manual teleoperation without obstacle avoidance.".to_owned(),
            session_mode: "idle".to_owned(),
            slam_mode: "odometry".to_owned(),
            control_mode: "teleop".to_owned(),
            ..Default::default()
        },
        ModeSpec {
            name: "teleop_avoid".to_owned(),
            summary: "Default standby mode with SCAN obstacle-avoiding teleop.".to_owned(),
            default: true,
            session_mode: "idle".to_owned(),
            slam_mode: "odometry".to_owned(),
            control_mode: "teleop_avoid".to_owned(),
            teleop_local_planner: true,
            ..Default::default()
        },
        ModeSpec {
            name: "map".to_owned(),
            summary: "Live SLAM mapping with obstacle-avoiding teleop.".to_owned(),
            session_mode: "mapping".to_owned(),
            slam_mode: "mapping".to_owned(),
            control_mode: "teleop_avoid".to_owned(),
            teleop_local_planner: true,
            map_save_allowed: true,
            map_save_allowed_live: Some(true),
            map_save_allowed_with_map: Some(true),
            ..Default::default()
        },
        ModeSpec {
            name: "nav".to_owned(),
            summary: "Saved-map localization and autonomous navigation.".to_owned(),
            session_mode: "navigating".to_owned(),
            slam_mode: "localization".to_owned(),
            slam_mode_with_map: Some("localization".to_owned()),
            control_mode: "autonomy".to_owned(),
            teleop_local_planner: true,
            requires_map: true,
            skills: vec![
                "goal_navigation".to_owned(),
                "inspection".to_owned(),
                "visual_tracking".to_owned(),
            ],
            ..Default::default()
        },
        ModeSpec {
            name: "explore".to_owned(),
            summary: "Autonomous exploration (live mapping or saved-map coverage).".to_owned(),
            session_mode: "exploring".to_owned(),
            slam_mode: "mapping".to_owned(),
            slam_mode_with_map: Some("localization".to_owned()),
            control_mode: "autonomy".to_owned(),
            teleop_local_planner: true,
            optional_map_coverage: true,
            map_save_allowed_live: Some(true),
            map_save_allowed_with_map: Some(false),
            ..Default::default()
        },
    ];
    specs.into_iter().map(|s| (s.name.clone(), s)).collect()
}
