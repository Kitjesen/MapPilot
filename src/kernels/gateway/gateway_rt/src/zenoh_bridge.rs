//! Direct Zenoh + NavClient + Camera SHM runtime bridge and deterministic offline mock backend.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime};

use bytes::Bytes;
use lingtu_camera_rt::shm::{unix_time_ns, ColorFrame, ColorReader};
use lingtu_nav_client::client::{
    make_request_id, now_boottime_ns, now_header, now_unix_ns, quat_from_yaw, yaw_from_quat,
    NavClient, PersistentRpc,
};
use lingtu_pointcloud_codec::sim_pack::unpack_pointcloud2_xyz_strided;
use lingtu_recording_core_rs::recording_catalog::{
    inspect_recording_catalog, recording_state_is_active,
};
use lingtu_zenoh_bus::generated::{enums, messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, TypedPublisher, TypedSubscriber};
use parking_lot::Mutex;
use serde_json::{json, Value};

use crate::http_util::unix_now_s;
use crate::state::{
    waypoint_loop_mode_name, waypoint_state_name, CommandOutcome, GatewayState, GoalDispatch,
    ImuSample, LiveTelemetry, MapActivationOp, MultiPlanLegOutcome, MultiPlanPreviewOutcome,
    PlanPreviewOutcome, RuntimeBackend, SlamRelocOutcome, WaypointCommandOutcome,
    WaypointDispatchItem, WaypointMissionCommand, WaypointMissionSnapshot, DEFAULT_FRESHNESS_SECS,
};

/// Recorded teleop sample for deterministic offline verification.
#[derive(Debug, Clone)]
pub struct RecordedVelocity {
    pub source_id: String,
    pub vx: f64,
    pub vy: f64,
    pub wz: f64,
    pub deadman: bool,
    pub manual_mode: bool,
}

#[derive(Debug, Default)]
struct MockState {
    goals: Vec<GoalDispatch>,
    active_goal_task_id: Option<String>,
    active_inspection_task_id: Option<String>,
    nav_commands: Vec<(i32, String)>,
    nav_configure_profiles: Vec<String>,
    velocities: Vec<RecordedVelocity>,
    operator_controls: Vec<(String, i32, String)>,
    explore_commands: Vec<(i32, String, String, String, String)>,
    explore_starts: Vec<(String, String, String, String)>,
    explore_stops: Vec<(String, String, String)>,
    explore_routes: Vec<(String, String, String, i64, String)>,
    command_timeline: Vec<String>,
    explore_stop_delay: Option<Duration>,
    task_cancel_delay: Option<Duration>,
    directed_targets: Vec<Option<(f64, f64, f64)>>,
    directed_identities: Vec<(String, String, Option<(f64, f64, f64)>)>,
    inspection_commands: Vec<(i32, String, String)>,
    waypoint_commands: Vec<WaypointMissionCommand>,
    active_waypoint_task_id: Option<String>,
    active_waypoint_count: u32,
    active_waypoint_index: u32,
    slam_actions: Vec<(String, String)>,
    slam_timeouts: Vec<(String, f64)>,
    map_activations: Vec<(MapActivationOp, String)>,
    mapd_query_timeouts: Vec<(String, u64)>,
    active_save_job: Option<String>,
    fail_save_map_query: bool,
    fail_waypoint_cmd: bool,
    active_recording: Option<String>,
    fail_slam_action: Option<String>,
    fail_explore_action: Option<i32>,
    fail_nav_configure: bool,
    fail_stop: bool,
    fail_explore_start: bool,
    fail_explore_stop: bool,
    fail_directed_clear: bool,
    stop_confirmed: bool,
    operator_claim_rejection: Option<String>,
    camera_jpeg: Option<(Vec<u8>, u32, u32)>,
    camera_seq: u64,
    prewarm_calls: Vec<(String, String, i64)>,
}

/// Deterministic zero-network backend used by `--no-zenoh` and integration tests.
#[derive(Default)]
pub struct OfflineMockBackend {
    inner: Mutex<MockState>,
}

impl OfflineMockBackend {
    pub fn new() -> Arc<Self> {
        Arc::new(Self::default())
    }

    pub fn set_active_save_job(&self, job: Option<String>) {
        self.inner.lock().active_save_job = job;
    }

    pub fn set_fail_save_map_query(&self, fail: bool) {
        self.inner.lock().fail_save_map_query = fail;
    }

    pub fn set_fail_waypoint_cmd(&self, fail: bool) {
        self.inner.lock().fail_waypoint_cmd = fail;
    }

    pub fn recorded_mapd_query_timeouts(&self) -> Vec<(String, u64)> {
        self.inner.lock().mapd_query_timeouts.clone()
    }

    pub fn set_fail_explore_start(&self, fail: bool) {
        self.inner.lock().fail_explore_start = fail;
    }

    pub fn set_fail_explore_stop(&self, fail: bool) {
        self.inner.lock().fail_explore_stop = fail;
    }

    pub fn set_fail_directed_clear(&self, fail: bool) {
        self.inner.lock().fail_directed_clear = fail;
    }

    pub fn set_active_recording(&self, state: Option<String>) {
        self.inner.lock().active_recording = state;
    }

    pub fn set_fail_slam_action(&self, action: Option<String>) {
        self.inner.lock().fail_slam_action = action;
    }

    pub fn set_fail_explore_action(&self, kind: Option<i32>) {
        self.inner.lock().fail_explore_action = kind;
    }

    pub fn set_fail_nav_configure(&self, fail: bool) {
        self.inner.lock().fail_nav_configure = fail;
    }

    pub fn set_fail_stop(&self, fail: bool) {
        self.inner.lock().fail_stop = fail;
    }

    pub fn set_stop_confirmed(&self, confirmed: bool) {
        self.inner.lock().stop_confirmed = confirmed;
    }

    pub fn set_operator_claim_rejection(&self, reason: Option<String>) {
        self.inner.lock().operator_claim_rejection = reason;
    }

    pub fn set_camera_jpeg(&self, jpeg: Vec<u8>, width: u32, height: u32) {
        let mut guard = self.inner.lock();
        guard.camera_seq = guard.camera_seq.wrapping_add(1).max(1);
        guard.camera_jpeg = Some((jpeg, width, height));
    }

    pub fn recorded_prewarm_calls(&self) -> Vec<(String, String, i64)> {
        self.inner.lock().prewarm_calls.clone()
    }

    pub fn recorded_velocities(&self) -> Vec<RecordedVelocity> {
        self.inner.lock().velocities.clone()
    }

    pub fn recorded_operator_controls(&self) -> Vec<(String, i32, String)> {
        self.inner.lock().operator_controls.clone()
    }

    pub fn recorded_directed_targets(&self) -> Vec<Option<(f64, f64, f64)>> {
        self.inner.lock().directed_targets.clone()
    }

    pub fn recorded_directed_identities(&self) -> Vec<(String, String, Option<(f64, f64, f64)>)> {
        self.inner.lock().directed_identities.clone()
    }

    pub fn recorded_inspection_commands(&self) -> Vec<(i32, String, String)> {
        self.inner.lock().inspection_commands.clone()
    }

    pub fn recorded_explore_commands(&self) -> Vec<(i32, String, String, String, String)> {
        self.inner.lock().explore_commands.clone()
    }

    pub fn recorded_nav_commands(&self) -> Vec<(i32, String)> {
        self.inner.lock().nav_commands.clone()
    }

    pub fn recorded_nav_configure_profiles(&self) -> Vec<String> {
        self.inner.lock().nav_configure_profiles.clone()
    }

    pub fn recorded_slam_actions(&self) -> Vec<(String, String)> {
        self.inner.lock().slam_actions.clone()
    }

    pub fn recorded_slam_timeouts(&self) -> Vec<(String, f64)> {
        self.inner.lock().slam_timeouts.clone()
    }

    pub fn recorded_map_activations(&self) -> Vec<(MapActivationOp, String)> {
        self.inner.lock().map_activations.clone()
    }

    pub fn recorded_goals(&self) -> Vec<GoalDispatch> {
        self.inner.lock().goals.clone()
    }

    pub fn recorded_explore_starts(&self) -> Vec<(String, String, String, String)> {
        self.inner.lock().explore_starts.clone()
    }

    pub fn recorded_explore_stops(&self) -> Vec<(String, String, String)> {
        self.inner.lock().explore_stops.clone()
    }

    pub fn recorded_explore_routes(&self) -> Vec<(String, String, String, i64, String)> {
        self.inner.lock().explore_routes.clone()
    }

    pub fn recorded_command_timeline(&self) -> Vec<String> {
        self.inner.lock().command_timeline.clone()
    }

    pub fn set_explore_stop_delay(&self, delay: Option<Duration>) {
        self.inner.lock().explore_stop_delay = delay;
    }

    pub fn set_task_cancel_delay(&self, delay: Option<Duration>) {
        self.inner.lock().task_cancel_delay = delay;
    }
}

fn mock_outcome(accepted: bool, prefix: &str, task_id: impl Into<String>, reason: impl Into<String>) -> CommandOutcome {
    CommandOutcome {
        accepted,
        request_id: make_request_id(prefix),
        task_id: task_id.into(),
        reason: reason.into(),
    }
}

fn wp_outcome(
    req: &WaypointMissionCommand,
    accepted: bool,
    task_id: impl Into<String>,
    reason: &str,
    waypoint_count: u32,
    current_index: u32,
) -> WaypointCommandOutcome {
    WaypointCommandOutcome {
        accepted,
        duplicate: false,
        request_id: req.request_id.clone(),
        task_id: task_id.into(),
        reason: reason.to_owned(),
        waypoint_count,
        current_index,
    }
}

fn task_mismatch_reason(active: Option<&str>, task_id: &str, missing_label: &'static str) -> Option<&'static str> {
    if !task_id.is_empty() && active != Some(task_id) {
        Some(if active.is_some() { "task_id_mismatch" } else { missing_label })
    } else {
        None
    }
}

impl RuntimeBackend for OfflineMockBackend {
    fn is_live_zenoh(&self) -> bool {
        false
    }

    fn wait_for_stop(&self, request_id: &str) -> Result<(), String> {
        if self.inner.lock().stop_confirmed {
            Ok(())
        } else {
            Err(format!("no simulated stop confirmation for '{request_id}'"))
        }
    }

    fn send_nav_goal(&self, req: &GoalDispatch) -> Result<CommandOutcome, String> {
        let mut guard = self.inner.lock();
        guard.goals.push(req.clone());
        guard.active_goal_task_id = Some(req.task_id.clone());
        Ok(mock_outcome(true, "mock-goal", &req.task_id, "accepted (offline mock)"))
    }

    fn send_nav_simple(
        &self,
        kind: i32,
        task_id: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        if kind == enums::NavigationCommandKind::TASK_CANCEL {
            if let Some(d) = self.inner.lock().task_cancel_delay {
                thread::sleep(d);
            }
        }
        let mut guard = self.inner.lock();
        guard.nav_commands.push((kind, reason.to_owned()));
        guard.command_timeline.push(format!("nav:{kind}"));
        if kind == enums::NavigationCommandKind::STOP && guard.fail_stop {
            return Ok(mock_outcome(false, "mock-nav", task_id, "injected STOP rejection"));
        }
        if matches!(
            kind,
            enums::NavigationCommandKind::PAUSE_TASK
                | enums::NavigationCommandKind::RESUME_TASK
                | enums::NavigationCommandKind::TASK_CANCEL
        ) {
            if let Some(rej) = task_mismatch_reason(
                guard.active_goal_task_id.as_deref(),
                task_id,
                "no_active_goal",
            ) {
                return Ok(mock_outcome(false, "mock-nav", task_id, rej));
            }
        }
        if matches!(
            kind,
            enums::NavigationCommandKind::STOP | enums::NavigationCommandKind::ESTOP
        ) || (kind == enums::NavigationCommandKind::TASK_CANCEL
            && (task_id.is_empty() || guard.active_goal_task_id.as_deref() == Some(task_id)))
        {
            guard.active_goal_task_id = None;
        }
        Ok(mock_outcome(true, "mock-nav", task_id, "accepted (offline mock)"))
    }

    fn configure_nav_mode(
        &self,
        control_mode: i32,
        teleop_local_planner: bool,
        map_id: &str,
        map_path: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        self.configure_nav_mode_with_epoch(
            "",
            control_mode,
            teleop_local_planner,
            map_id,
            map_path,
            0,
            reason,
        )
    }

    fn configure_nav_mode_with_epoch(
        &self,
        mode_name: &str,
        control_mode: i32,
        teleop_local_planner: bool,
        map_id: &str,
        map_path: &str,
        _map_content_epoch: i64,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        let mut guard = self.inner.lock();
        guard.nav_configure_profiles.push(mode_name.to_owned());
        guard.nav_commands.push((
            enums::NavigationCommandKind::CONFIGURE_MODE,
            format!(
                "mode={control_mode}:avoid={teleop_local_planner}:map={map_id}:path={map_path}:profile={mode_name}:{reason}"
            ),
        ));
        if guard.fail_nav_configure && !reason.starts_with("mode_switch_fallback") {
            return Ok(mock_outcome(false, "mock-cfg", "", "injected navd configure failure"));
        }
        Ok(mock_outcome(true, "mock-cfg", "", "configured (offline mock)"))
    }

    fn prewarm_nav_map(
        &self,
        map_id: &str,
        map_path: &str,
        map_content_epoch: i64,
        _reason: &str,
    ) -> Result<CommandOutcome, String> {
        let mut guard = self.inner.lock();
        guard
            .prewarm_calls
            .push((map_id.to_owned(), map_path.to_owned(), map_content_epoch));
        guard.command_timeline.push(format!("nav_prewarm:{map_id}"));
        Ok(mock_outcome(true, "mock-prewarm", map_id, "prewarmed (offline mock)"))
    }

    fn set_speed_limit(&self, max_speed_mps: f64, reason: &str) -> Result<CommandOutcome, String> {
        self.set_task_speed_limit("", max_speed_mps, reason)
    }

    fn set_task_speed_limit(
        &self,
        task_id: &str,
        max_speed_mps: f64,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        let mut guard = self.inner.lock();
        if let Some(rej) = task_mismatch_reason(
            guard.active_goal_task_id.as_deref(),
            task_id,
            "no_active_goal",
        ) {
            return Ok(mock_outcome(false, "mock-spd", task_id, rej));
        }
        guard.nav_commands.push((
            enums::NavigationCommandKind::TASK_SPEED_LIMIT,
            format!("task={task_id}:speed={max_speed_mps}:{reason}"),
        ));
        Ok(mock_outcome(true, "mock-spd", task_id, "accepted (offline mock)"))
    }

    fn switch_profile(&self, profile: &str, reason: &str) -> Result<CommandOutcome, String> {
        self.inner.lock().nav_commands.push((
            enums::NavigationCommandKind::SWITCH_PROFILE,
            format!("profile={profile}:{reason}"),
        ));
        Ok(mock_outcome(true, "mock-prof", "", "accepted (offline mock)"))
    }

    fn send_operator_control(
        &self,
        source_id: &str,
        _epoch: u64,
        _seq: u64,
        action: i32,
        _ttl_ms: u32,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        let mut guard = self.inner.lock();
        guard
            .operator_controls
            .push((source_id.to_owned(), action, reason.to_owned()));
        if action == enums::OperatorMotionAction::CLAIM {
            if let Some(rej) = guard.operator_claim_rejection.clone() {
                return Ok(mock_outcome(false, "mock-op", "", rej));
            }
        }
        Ok(mock_outcome(true, "mock-op", "", "accepted (offline mock)"))
    }

    fn send_operator_sample(
        &self,
        source_id: &str,
        _epoch: u64,
        _seq: u64,
        vx: f64,
        vy: f64,
        wz: f64,
        deadman: bool,
        manual_mode: bool,
        _freshness_ms: u32,
    ) -> Result<(), String> {
        self.inner.lock().velocities.push(RecordedVelocity {
            source_id: source_id.to_owned(),
            vx,
            vy,
            wz,
            deadman,
            manual_mode,
        });
        Ok(())
    }

    fn send_explore_command(
        &self,
        kind: i32,
        exploration_run_id: &str,
        product_session_id: &str,
        route: &str,
        map_id: &str,
        _reason: &str,
    ) -> Result<CommandOutcome, String> {
        let mut guard = self.inner.lock();
        guard.explore_commands.push((
            kind,
            exploration_run_id.to_owned(),
            product_session_id.to_owned(),
            route.to_owned(),
            map_id.to_owned(),
        ));
        guard.command_timeline.push(format!("explore:{kind}"));
        let rejected = guard.fail_explore_action == Some(kind);
        Ok(mock_outcome(
            !rejected,
            "mock-exp",
            exploration_run_id,
            if rejected { "injected explore failure" } else { "accepted (offline mock)" },
        ))
    }

    fn send_explore_start(
        &self,
        run_id: &str,
        product_session_id: &str,
        route: &str,
        map_id: &str,
        _reason: &str,
    ) -> Result<CommandOutcome, String> {
        let mut guard = self.inner.lock();
        guard.explore_commands.push((
            enums::ExplorationCommandKind::START,
            run_id.to_owned(),
            product_session_id.to_owned(),
            route.to_owned(),
            map_id.to_owned(),
        ));
        guard.explore_starts.push((
            run_id.to_owned(),
            product_session_id.to_owned(),
            route.to_owned(),
            map_id.to_owned(),
        ));
        guard.command_timeline.push(format!("explore_start:{run_id}"));
        let rejected = guard.fail_explore_start
            || guard.fail_explore_action == Some(enums::ExplorationCommandKind::START);
        Ok(mock_outcome(
            !rejected,
            "mock-exp-start",
            run_id,
            if rejected { "injected explore start rejection" } else { "accepted (offline mock)" },
        ))
    }

    fn send_explore_stop(
        &self,
        run_id: &str,
        product_session_id: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        if let Some(d) = self.inner.lock().explore_stop_delay {
            thread::sleep(d);
        }
        let mut guard = self.inner.lock();
        guard.explore_commands.push((
            enums::ExplorationCommandKind::STOP,
            run_id.to_owned(),
            product_session_id.to_owned(),
            String::new(),
            String::new(),
        ));
        guard.explore_stops.push((
            run_id.to_owned(),
            product_session_id.to_owned(),
            reason.to_owned(),
        ));
        guard.command_timeline.push(format!("explore_stop:{run_id}"));
        let rejected = guard.fail_explore_stop
            || guard.fail_explore_action == Some(enums::ExplorationCommandKind::STOP);
        Ok(mock_outcome(
            !rejected,
            "mock-exp-stop",
            run_id,
            if rejected { "injected explore stop rejection" } else { "accepted (offline mock)" },
        ))
    }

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
        self.inner.lock().explore_routes.push((
            product_session_id.to_owned(),
            route.to_owned(),
            map_id.to_owned(),
            map_content_epoch,
            occupancy_path.to_owned(),
        ));
        self.send_explore_command(kind, exploration_run_id, product_session_id, route, map_id, reason)
    }

    fn send_slam_relocalization(
        &self,
        action: &str,
        map_path: &str,
        _initial_pose: Option<[f64; 4]>,
        timeout_s: f64,
    ) -> Result<SlamRelocOutcome, String> {
        let mut guard = self.inner.lock();
        guard
            .slam_actions
            .push((action.to_owned(), map_path.to_owned()));
        guard.slam_timeouts.push((action.to_owned(), timeout_s));
        if guard.fail_slam_action.as_deref() == Some(action) {
            return Ok(SlamRelocOutcome {
                success: false,
                action: action.to_owned(),
                state: "FAILED".to_owned(),
                message: format!("injected slam failure on {action}"),
                quality: 0.0,
                map_loaded: false,
                track_against_map_supported: true,
                track_against_map_enabled: false,
            });
        }
        let state_label = match action {
            "start-mapping" | "restore-mapping" | "start_mapping" | "restore_mapping" => "MAPPING",
            "start-localization"
            | "start_localization"
            | "relocalize"
            | "seeded_relocalize"
            | "global_relocalize"
            | "track_against_map"
            | "initial-pose" => "LOCALIZED",
            "reset" => "RESET",
            _ => "ODOMETRY",
        };
        Ok(SlamRelocOutcome {
            success: true,
            action: action.to_owned(),
            state: state_label.to_owned(),
            message: format!("mock slam {action} ok"),
            quality: if state_label == "LOCALIZED" { 0.92 } else { 0.0 },
            map_loaded: !map_path.is_empty(),
            track_against_map_supported: true,
            track_against_map_enabled: state_label == "LOCALIZED",
        })
    }

    fn mapd_query(&self, request: Value) -> Result<Option<Value>, String> {
        let timeout_ms = crate::state::mapd_query_timeout_ms(&request);
        self.mapd_query_with_timeout(request, timeout_ms)
    }

    fn mapd_query_with_timeout(
        &self,
        request: Value,
        timeout_ms: u64,
    ) -> Result<Option<Value>, String> {
        let action = request
            .get("action")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_owned();
        self.inner
            .lock()
            .mapd_query_timeouts
            .push((action, timeout_ms));
        Ok(None)
    }

    fn map_activation(
        &self,
        op: MapActivationOp,
        map_id: &str,
        _reason: &str,
    ) -> Result<CommandOutcome, String> {
        self.inner
            .lock()
            .map_activations
            .push((op, map_id.to_owned()));
        Ok(mock_outcome(true, "mock-map", "", "accepted (offline mock)"))
    }

    fn clear_cloud(&self) -> Result<(), String> {
        Ok(())
    }

    fn read_camera_jpeg(&self) -> Option<(Vec<u8>, u32, u32)> {
        self.inner.lock().camera_jpeg.clone()
    }

    fn read_camera_jpeg_if_newer(&self, last_key: &mut (u64, u64)) -> Option<(Bytes, u32, u32)> {
        let guard = self.inner.lock();
        let (bytes, w, h) = guard.camera_jpeg.as_ref()?;
        let key = (0, guard.camera_seq);
        if *last_key == key && key.1 != 0 {
            return None;
        }
        *last_key = key;
        Some((Bytes::from(bytes.clone()), *w, *h))
    }

    fn active_save_map_job(&self) -> Result<Option<String>, String> {
        let guard = self.inner.lock();
        if guard.fail_save_map_query {
            return Err("simulated mapd save-job query timeout".to_owned());
        }
        Ok(guard.active_save_job.clone())
    }

    fn active_recording_state(&self) -> Option<String> {
        self.inner.lock().active_recording.clone()
    }

    fn send_plan_preview(
        &self,
        x: f64,
        y: f64,
        z: f64,
        _acceptance_radius_m: f64,
        _timeout_s: f64,
    ) -> Result<PlanPreviewOutcome, String> {
        Ok(PlanPreviewOutcome {
            feasible: true,
            start_valid: true,
            reason: "preview_ok (offline mock)".to_owned(),
            elapsed_ms: 0.4,
            planner: "toponav3d_mock".to_owned(),
            start: [0.0, 0.0, 0.0],
            goal: [x, y, z],
            path: vec![[0.0, 0.0, 0.0], [x * 0.5, y * 0.5, z * 0.5], [x, y, z]],
        })
    }

    fn send_waypoint_command(
        &self,
        req: &WaypointMissionCommand,
    ) -> Result<WaypointCommandOutcome, String> {
        let mut guard = self.inner.lock();
        guard.waypoint_commands.push(req.clone());
        if guard.fail_waypoint_cmd {
            return Err("injected waypoint command transport error".to_owned());
        }
        if req.kind == enums::WaypointCommandKind::START {
            if req.waypoints.is_empty() {
                return Ok(wp_outcome(req, false, &req.task_id, "waypoints_empty", 0, 0));
            }
            guard.active_waypoint_task_id = Some(req.task_id.clone());
            guard.active_waypoint_count = req.waypoints.len() as u32;
            let start_idx = req
                .target_index
                .min(guard.active_waypoint_count.saturating_sub(1));
            guard.active_waypoint_index = start_idx;
            return Ok(wp_outcome(
                req,
                true,
                &req.task_id,
                "started (offline mock)",
                guard.active_waypoint_count,
                start_idx,
            ));
        }
        if !matches!(
            req.kind,
            enums::WaypointCommandKind::APPEND
                | enums::WaypointCommandKind::SKIP_CURRENT
                | enums::WaypointCommandKind::JUMP_TO
                | enums::WaypointCommandKind::PAUSE
                | enums::WaypointCommandKind::RESUME
                | enums::WaypointCommandKind::CANCEL
        ) {
            return Ok(wp_outcome(req, false, &req.task_id, "unknown_waypoint_command", 0, 0));
        }
        let Some(tid) = guard.active_waypoint_task_id.clone() else {
            return Ok(wp_outcome(req, false, &req.task_id, "waypoint_mission_not_active", 0, 0));
        };
        let reason = match req.kind {
            enums::WaypointCommandKind::APPEND => {
                guard.active_waypoint_count =
                    guard.active_waypoint_count.saturating_add(req.waypoints.len() as u32);
                "appended (offline mock)"
            }
            enums::WaypointCommandKind::SKIP_CURRENT => {
                if guard.active_waypoint_index + 1 < guard.active_waypoint_count {
                    guard.active_waypoint_index += 1;
                }
                "skipped (offline mock)"
            }
            enums::WaypointCommandKind::JUMP_TO => {
                if req.target_index >= guard.active_waypoint_count {
                    return Ok(wp_outcome(
                        req,
                        false,
                        tid,
                        "target_index_out_of_range",
                        guard.active_waypoint_count,
                        guard.active_waypoint_index,
                    ));
                }
                guard.active_waypoint_index = req.target_index;
                "jumped (offline mock)"
            }
            enums::WaypointCommandKind::CANCEL => {
                guard.active_waypoint_task_id = None;
                "ok (offline mock)"
            }
            _ => "ok (offline mock)",
        };
        Ok(wp_outcome(
            req,
            true,
            tid,
            reason,
            guard.active_waypoint_count,
            guard.active_waypoint_index,
        ))
    }

    fn send_multi_plan_preview(
        &self,
        waypoints: &[[f64; 3]],
        _acceptance_radius_m: f64,
        optimize_order: bool,
        closed_loop: bool,
        _timeout_s: f64,
    ) -> Result<MultiPlanPreviewOutcome, String> {
        let start = [0.0, 0.0, 0.0];
        let mut order: Vec<usize> = (0..waypoints.len()).collect();
        if optimize_order && waypoints.len() >= 2 {
            let mut remaining: Vec<usize> = (0..waypoints.len()).collect();
            order.clear();
            let mut cur = start;
            while !remaining.is_empty() {
                let (pos, &best_i) = remaining
                    .iter()
                    .enumerate()
                    .min_by(|(_, &a), (_, &b)| {
                        let da = (waypoints[a][0] - cur[0]).hypot(waypoints[a][1] - cur[1]);
                        let db = (waypoints[b][0] - cur[0]).hypot(waypoints[b][1] - cur[1]);
                        da.total_cmp(&db)
                    })
                    .unwrap();
                remaining.remove(pos);
                order.push(best_i);
                cur = waypoints[best_i];
            }
        }
        let mut targets: Vec<[f64; 3]> = order.iter().map(|&i| waypoints[i]).collect();
        if closed_loop && !targets.is_empty() {
            targets.push(start);
        }
        let mut path = vec![start];
        let mut legs = Vec::with_capacity(targets.len());
        let mut prev = start;
        let mut total = 0.0;
        for (i, tgt) in targets.into_iter().enumerate() {
            let dist = ((tgt[0] - prev[0]).powi(2)
                + (tgt[1] - prev[1]).powi(2)
                + (tgt[2] - prev[2]).powi(2))
            .sqrt();
            let start_idx = path.len() as u32;
            path.push([
                0.5 * (prev[0] + tgt[0]),
                0.5 * (prev[1] + tgt[1]),
                0.5 * (prev[2] + tgt[2]),
            ]);
            path.push(tgt);
            legs.push(MultiPlanLegOutcome {
                leg_index: i as u32,
                feasible: true,
                reason: "ok".to_owned(),
                distance_m: dist,
                path_start_index: start_idx,
                path_count: 2,
            });
            total += dist;
            prev = tgt;
        }
        Ok(MultiPlanPreviewOutcome {
            feasible: !waypoints.is_empty(),
            start_valid: true,
            reason: "preview_ok (offline mock)".to_owned(),
            elapsed_ms: 0.6,
            total_distance_m: total,
            planner: "toponav3d_mock".to_owned(),
            start,
            ordered_indices: order.into_iter().map(|i| i as u32).collect(),
            legs,
            path,
        })
    }

    fn send_directed_exploration(
        &self,
        exploration_run_id: &str,
        product_session_id: &str,
        target: Option<(f64, f64, f64)>,
        _reason: &str,
    ) -> Result<CommandOutcome, String> {
        let kind = if target.is_some() {
            enums::ExplorationCommandKind::SET_DIRECTED_TARGET
        } else {
            enums::ExplorationCommandKind::CLEAR_DIRECTED_TARGET
        };
        let mut guard = self.inner.lock();
        guard.explore_commands.push((
            kind,
            exploration_run_id.to_owned(),
            product_session_id.to_owned(),
            String::new(),
            String::new(),
        ));
        guard.directed_targets.push(target);
        guard.directed_identities.push((
            exploration_run_id.to_owned(),
            product_session_id.to_owned(),
            target,
        ));
        let rejected = guard.fail_explore_action == Some(kind)
            || (target.is_none() && guard.fail_directed_clear);
        Ok(mock_outcome(
            !rejected,
            "mock-dir",
            exploration_run_id,
            if rejected { "injected directed explore failure" } else { "accepted (offline mock)" },
        ))
    }

    fn send_inspection_command(
        &self,
        kind: i32,
        task_id: &str,
        route_id: &str,
        _route_revision: u64,
        _reason: &str,
    ) -> Result<CommandOutcome, String> {
        let mut guard = self.inner.lock();
        if matches!(
            kind,
            enums::InspectionCommandKind::PAUSE
                | enums::InspectionCommandKind::RESUME
                | enums::InspectionCommandKind::CANCEL
        ) {
            if let Some(rej) = task_mismatch_reason(
                guard.active_inspection_task_id.as_deref(),
                task_id,
                "inspection_not_active",
            ) {
                return Ok(mock_outcome(false, "mock-insp", task_id, rej));
            }
        }
        guard
            .inspection_commands
            .push((kind, task_id.to_owned(), route_id.to_owned()));
        if kind == enums::InspectionCommandKind::START {
            guard.active_inspection_task_id = Some(task_id.to_owned());
        } else if kind == enums::InspectionCommandKind::CANCEL
            && (task_id.is_empty()
                || guard.active_inspection_task_id.as_deref() == Some(task_id))
        {
            guard.active_inspection_task_id = None;
        }
        Ok(mock_outcome(true, "mock-insp", task_id, "accepted (offline mock)"))
    }
}

struct SendColorReader(ColorReader);

// SAFETY: `ColorReader` owns its POSIX SHM mapping exclusively and is accessed only through
// `&mut self` while held under `Mutex<CameraShmState>`.
unsafe impl Send for SendColorReader {}

#[derive(Default)]
struct CameraShmState {
    reader: Option<SendColorReader>,
    frame: ColorFrame,
    last_encoded: Option<(Bytes, u32, u32)>,
    last_key: (u64, u64),
    last_encoded_at: Option<Instant>,
}

type SlamRpc = PersistentRpc<msg::RelocalizationRequest, msg::RelocalizationResponse>;
type PlanRpc = PersistentRpc<msg::PlanRequest, msg::PlanResult>;
type InspRpc = PersistentRpc<msg::InspectionTaskRequest, msg::InspectionTaskAck>;
type WaypointRpc = PersistentRpc<msg::WaypointMissionRequest, msg::WaypointMissionAck>;
type MultiPlanRpc = PersistentRpc<msg::MultiPlanRequest, msg::MultiPlanResult>;

/// Live Zenoh + NavClient + Camera SHM backend sharing one Zenoh session and persistent RPCs.
pub struct ZenohRuntimeBackend {
    session: Arc<BusSession>,
    nav: NavClient,
    op_ctrl_pub: TypedPublisher<msg::OperatorMotionControl>,
    op_ack_sub: Mutex<TypedSubscriber<msg::OperatorMotionAck>>,
    op_sample_pub: TypedPublisher<msg::OperatorMotionSample>,
    slam_rpc: Mutex<Option<Arc<SlamRpc>>>,
    plan_rpc: Mutex<Option<Arc<PlanRpc>>>,
    insp_rpc: Mutex<Option<Arc<InspRpc>>>,
    wp_rpc: Mutex<Option<Arc<WaypointRpc>>>,
    multi_plan_rpc: Mutex<Option<Arc<MultiPlanRpc>>>,
    camera_shm_name: String,
    camera_state: Mutex<CameraShmState>,
    recording_root: PathBuf,
    nav_status_file: PathBuf,
    stop: Arc<AtomicBool>,
    worker: Mutex<Option<JoinHandle<()>>>,
}

impl ZenohRuntimeBackend {
    pub fn open(
        domain_id: u32,
        camera_shm_name: String,
        recording_root: PathBuf,
    ) -> Result<Arc<Self>, String> {
        let session = Arc::new(BusSession::open(domain_id as i32, None)?);
        let nav = NavClient::from_session(Arc::clone(&session), "lingtu_gateway")?;
        let op_ctrl_pub = session.declare_typed_publisher::<msg::OperatorMotionControl>(
            topics::OPERATOR_MOTION_CONTROL.wire_key,
            topics::OPERATOR_MOTION_CONTROL.qos,
        )?;
        let op_ack_sub = session.declare_typed_subscriber::<msg::OperatorMotionAck>(
            topics::OPERATOR_MOTION_ACK.wire_key,
            topics::OPERATOR_MOTION_ACK.qos,
        )?;
        let op_sample_pub = session.declare_typed_publisher::<msg::OperatorMotionSample>(
            topics::OPERATOR_MOTION_SAMPLE.wire_key,
            topics::OPERATOR_MOTION_SAMPLE.qos,
        )?;
        let slam_rpc = PersistentRpc::open(
            &session,
            topics::SLAM_RELOCALIZATION_REQUEST.wire_key,
            topics::SLAM_RELOCALIZATION_REQUEST.qos,
            topics::SLAM_RELOCALIZATION_RESPONSE.wire_key,
            topics::SLAM_RELOCALIZATION_RESPONSE.qos,
            "gw-slam-rpc",
            |r: &msg::RelocalizationResponse| r.request_id.as_str(),
        )
        .map(Arc::new)?;
        Ok(Arc::new(Self {
            session,
            nav,
            op_ctrl_pub,
            op_ack_sub: Mutex::new(op_ack_sub),
            op_sample_pub,
            slam_rpc: Mutex::new(Some(slam_rpc)),
            plan_rpc: Mutex::new(None),
            insp_rpc: Mutex::new(None),
            wp_rpc: Mutex::new(None),
            multi_plan_rpc: Mutex::new(None),
            camera_shm_name,
            camera_state: Mutex::new(CameraShmState::default()),
            recording_root,
            nav_status_file: nav_status_file(),
            stop: Arc::new(AtomicBool::new(false)),
            worker: Mutex::new(None),
        }))
    }

    fn get_or_open_rpc<Req, Resp>(
        &self,
        slot: &Mutex<Option<Arc<PersistentRpc<Req, Resp>>>>,
        req_topic: &topics::TopicContract,
        resp_topic: &topics::TopicContract,
        name: &str,
        key_fn: fn(&Resp) -> &str,
    ) -> Result<Arc<PersistentRpc<Req, Resp>>, String>
    where
        Req: lingtu_zenoh_bus::CdrEncode + Send + Sync + 'static,
        Resp: lingtu_zenoh_bus::CdrDecode + Send + Sync + 'static,
    {
        let mut guard = slot.lock();
        if let Some(rpc) = guard.as_ref() {
            return Ok(Arc::clone(rpc));
        }
        let rpc = Arc::new(PersistentRpc::open(
            &self.session,
            req_topic.wire_key,
            req_topic.qos,
            resp_topic.wire_key,
            resp_topic.qos,
            name,
            key_fn,
        )?);
        *guard = Some(Arc::clone(&rpc));
        Ok(rpc)
    }

    fn get_slam_rpc(&self) -> Result<Arc<SlamRpc>, String> {
        self.get_or_open_rpc(
            &self.slam_rpc,
            &topics::SLAM_RELOCALIZATION_REQUEST,
            &topics::SLAM_RELOCALIZATION_RESPONSE,
            "gw-slam-rpc",
            |r: &msg::RelocalizationResponse| r.request_id.as_str(),
        )
    }

    fn get_plan_rpc(&self) -> Result<Arc<PlanRpc>, String> {
        self.get_or_open_rpc(
            &self.plan_rpc,
            &topics::PLAN_REQUEST,
            &topics::PLAN_RESULT,
            "gw-plan-rpc",
            |r: &msg::PlanResult| r.request_id.as_str(),
        )
    }

    fn get_wp_rpc(&self) -> Result<Arc<WaypointRpc>, String> {
        self.get_or_open_rpc(
            &self.wp_rpc,
            &topics::NAV_WAYPOINTS_REQUEST,
            &topics::NAV_WAYPOINTS_ACK,
            "gw-wp-rpc",
            |r: &msg::WaypointMissionAck| r.request_id.as_str(),
        )
    }

    fn get_multi_plan_rpc(&self) -> Result<Arc<MultiPlanRpc>, String> {
        self.get_or_open_rpc(
            &self.multi_plan_rpc,
            &topics::NAV_MULTI_PLAN_REQUEST,
            &topics::NAV_MULTI_PLAN_RESULT,
            "gw-mplan-rpc",
            |r: &msg::MultiPlanResult| r.request_id.as_str(),
        )
    }

    fn get_insp_rpc(&self) -> Result<Arc<InspRpc>, String> {
        self.get_or_open_rpc(
            &self.insp_rpc,
            &topics::INSPECTION_TASK_REQUEST,
            &topics::INSPECTION_TASK_ACK,
            "gw-insp-rpc",
            |r: &msg::InspectionTaskAck| r.request_id.as_str(),
        )
    }

    fn poll_camera_shm(
        &self,
        only_if_newer: Option<&mut (u64, u64)>,
    ) -> Option<(Bytes, u32, u32)> {
        let mut guard = self.camera_state.lock();
        if guard.reader.is_none() {
            guard.reader = ColorReader::new(&self.camera_shm_name)
                .ok()
                .map(SendColorReader);
        }
        let state = &mut *guard;
        let max_age_ns = 3_000_000_000u64;
        let read_res = match state.reader.as_mut() {
            Some(reader) => reader.0.read_latest(&mut state.frame, unix_time_ns(), max_age_ns),
            None => return None,
        };
        match read_res {
            Ok(true) => {
                let key = (state.frame.source_generation, state.frame.sequence);
                let w = state.frame.width;
                let h = state.frame.height;
                let encoded = if state.frame.encoding.eq_ignore_ascii_case("jpeg")
                    || state.frame.encoding.eq_ignore_ascii_case("mjpeg")
                    || state.frame.payload.starts_with(&[0xFF, 0xD8])
                {
                    Bytes::from(std::mem::take(&mut state.frame.payload))
                } else {
                    Bytes::from(encode_raw_frame_png(&state.frame)?)
                };
                state.last_key = key;
                state.last_encoded = Some((encoded.clone(), w, h));
                state.last_encoded_at = Some(Instant::now());
                if let Some(caller_key) = only_if_newer {
                    *caller_key = key;
                }
                Some((encoded, w, h))
            }
            Ok(false) => {
                let fresh = state
                    .last_encoded_at
                    .is_some_and(|t| t.elapsed() <= Duration::from_secs(3));
                if !fresh {
                    return None;
                }
                if let Some(caller_key) = only_if_newer {
                    if *caller_key == state.last_key {
                        return None;
                    }
                    *caller_key = state.last_key;
                }
                state.last_encoded.clone()
            }
            Err(_) => {
                state.reader = None;
                None
            }
        }
    }

    /// Starts background telemetry & point-cloud subscription loop sharing this Zenoh session.
    pub fn start_subscriptions(self: &Arc<Self>, state: Arc<GatewayState>) {
        let stop = Arc::clone(&self.stop);
        let session = Arc::clone(&self.session);
        let handle = thread::Builder::new()
            .name("gateway-zenoh-sub".to_owned())
            .spawn(move || {
                run_subscription_loop(session, stop, state);
            })
            .ok();
        *self.worker.lock() = handle;
    }
}

fn nav_ack_outcome(ack: msg::NavigationCommandAck) -> CommandOutcome {
    CommandOutcome {
        accepted: ack.accepted,
        request_id: ack.request_id,
        task_id: ack.task_id,
        reason: ack.reason,
    }
}

fn explore_ack_outcome(ack: msg::ExplorationCommandAck) -> CommandOutcome {
    CommandOutcome {
        accepted: ack.accepted,
        request_id: ack.request_id,
        task_id: ack.exploration_run_id,
        reason: ack.reason,
    }
}

impl RuntimeBackend for ZenohRuntimeBackend {
    fn is_live_zenoh(&self) -> bool {
        true
    }

    fn wait_for_stop(&self, request_id: &str) -> Result<(), String> {
        wait_for_nav_stop(&self.nav_status_file, request_id, Duration::from_secs(4))
    }

    fn send_nav_goal(&self, req: &GoalDispatch) -> Result<CommandOutcome, String> {
        self.nav
            .send_goal_with_options(
                req.x,
                req.y,
                req.z,
                req.yaw,
                &req.task_id,
                "",
                req.continue_motion,
                req.acceptance_radius_m,
                req.max_speed_mps,
                Duration::from_secs(5),
            )
            .map(nav_ack_outcome)
    }

    fn send_nav_simple(
        &self,
        kind: i32,
        task_id: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        self.nav
            .send_simple(kind, task_id, reason, "", Duration::from_secs(4))
            .map(nav_ack_outcome)
    }

    fn configure_nav_mode(
        &self,
        control_mode: i32,
        teleop_local_planner: bool,
        map_id: &str,
        map_path: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        self.configure_nav_mode_with_epoch(
            "",
            control_mode,
            teleop_local_planner,
            map_id,
            map_path,
            0,
            reason,
        )
    }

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
        let req = build_configure_nav_mode_request(
            mode_name,
            control_mode,
            teleop_local_planner,
            map_id,
            map_path,
            map_content_epoch,
            reason,
        );
        self.nav
            .send_nav_command(req, Duration::from_secs(5))
            .map(nav_ack_outcome)
    }

    fn prewarm_nav_map(
        &self,
        map_id: &str,
        map_path: &str,
        map_content_epoch: i64,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::PREWARM_MAP;
        req.map_id = map_id.to_owned();
        req.map_path = map_path.to_owned();
        req.map_content_epoch = map_content_epoch;
        req.map_frame = "map".to_owned();
        req.reason = reason.to_owned();
        self.nav
            .send_nav_command(req, Duration::from_secs(3))
            .map(nav_ack_outcome)
    }

    fn set_speed_limit(&self, max_speed_mps: f64, reason: &str) -> Result<CommandOutcome, String> {
        self.set_task_speed_limit("", max_speed_mps, reason)
    }

    fn set_task_speed_limit(
        &self,
        task_id: &str,
        max_speed_mps: f64,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::TASK_SPEED_LIMIT;
        req.task_id = task_id.to_owned();
        req.max_speed_mps = max_speed_mps;
        req.reason = reason.to_owned();
        self.nav
            .send_nav_command(req, Duration::from_secs(3))
            .map(nav_ack_outcome)
    }

    fn switch_profile(&self, profile: &str, reason: &str) -> Result<CommandOutcome, String> {
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::SWITCH_PROFILE;
        req.profile_name = profile.to_owned();
        req.reason = reason.to_owned();
        self.nav
            .send_nav_command(req, Duration::from_secs(4))
            .map(nav_ack_outcome)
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
        let request_id = make_request_id("gw-op");
        let ctrl = msg::OperatorMotionControl {
            header: now_header("base_link"),
            source_id: source_id.to_owned(),
            source_epoch: epoch,
            source_sequence: seq,
            request_id: request_id.clone(),
            action,
            lease_ttl_ms: ttl_ms,
            reason: reason.to_owned(),
        };
        if action != enums::OperatorMotionAction::CLAIM {
            self.op_ctrl_pub.publish(&ctrl)?;
            return Ok(CommandOutcome {
                accepted: true,
                request_id,
                task_id: String::new(),
                reason: "published".to_owned(),
            });
        }
        let ack_sub = self.op_ack_sub.lock();
        while ack_sub.take().ok().flatten().is_some() {}
        let dl = Instant::now() + Duration::from_millis(600);
        let mut next_pub = Instant::now();
        while Instant::now() < dl {
            if Instant::now() >= next_pub {
                self.op_ctrl_pub.publish(&ctrl)?;
                next_pub = Instant::now() + Duration::from_millis(120);
            }
            if let Some((ack, _)) = ack_sub.wait_take(Duration::from_millis(15))? {
                if ack.request_id == request_id {
                    return Ok(CommandOutcome {
                        accepted: ack.accepted,
                        request_id: ack.request_id,
                        task_id: String::new(),
                        reason: ack.reason,
                    });
                }
            }
        }
        Err(format!(
            "operator-motion claim timed out (request_id={request_id})"
        ))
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
        let sample = msg::OperatorMotionSample {
            header: now_header("base_link"),
            source_id: source_id.to_owned(),
            source_epoch: epoch,
            source_sequence: seq,
            request_id: format!("gw-vel-{seq}"),
            deadman,
            manual_mode,
            velocity: msg::Twist {
                linear: msg::Vector3 { x: vx, y: vy, z: 0.0 },
                angular: msg::Vector3 { x: 0.0, y: 0.0, z: wz },
            },
            freshness_budget_ms: freshness_ms,
            source_stamp_ns: now_unix_ns(),
        };
        self.op_sample_pub.publish(&sample)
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
        self.send_explore_route(
            kind,
            exploration_run_id,
            product_session_id,
            route,
            map_id,
            0,
            "",
            reason,
        )
    }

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
        let mut req = msg::ExplorationCommandRequest::default();
        req.kind = kind;
        req.exploration_run_id = exploration_run_id.to_owned();
        req.product_session_id = product_session_id.to_owned();
        req.route = route.to_owned();
        req.map_id = map_id.to_owned();
        req.map_content_epoch = map_content_epoch;
        req.map_frame = "map".to_owned();
        req.occupancy_path = occupancy_path.to_owned();
        req.reason = reason.to_owned();
        self.nav
            .send_explore_command(req, Duration::from_secs(4))
            .map(explore_ack_outcome)
    }

    fn send_slam_relocalization(
        &self,
        action: &str,
        map_path: &str,
        initial_pose: Option<[f64; 4]>,
        timeout_s: f64,
    ) -> Result<SlamRelocOutcome, String> {
        let request_id = make_request_id("gw-slam");
        let (has_initial_pose, pose) = match initial_pose {
            Some([x, y, z, yaw]) => (
                true,
                msg::Pose {
                    position: msg::Point { x, y, z },
                    orientation: quat_from_yaw(yaw),
                },
            ),
            None => (false, msg::Pose::default()),
        };

        let req = msg::RelocalizationRequest {
            request_id: request_id.clone(),
            action: action.to_owned(),
            engine: String::new(),
            map_path: map_path.to_owned(),
            has_initial_pose,
            initial_pose: pose,
            timeout_s,
        };

        let rpc = self.get_slam_rpc()?;
        let resp = rpc
            .call(
                &req,
                &request_id,
                Duration::from_secs_f64(timeout_s.clamp(0.5, 300.0)),
                Duration::from_millis(150),
                Duration::from_millis(200),
            )
            .map_err(|_| format!("slamd relocalization '{action}' timed out"))?;
        Ok(SlamRelocOutcome {
            success: resp.success,
            action: resp.action,
            state: resp.state,
            message: resp.message,
            quality: resp.quality,
            map_loaded: resp.map_loaded,
            track_against_map_supported: resp.track_against_map_supported,
            track_against_map_enabled: resp.track_against_map_enabled,
        })
    }

    fn mapd_query(&self, request: Value) -> Result<Option<Value>, String> {
        let timeout_ms = crate::state::mapd_query_timeout_ms(&request);
        self.mapd_query_with_timeout(request, timeout_ms)
    }

    fn mapd_query_with_timeout(
        &self,
        request: Value,
        timeout_ms: u64,
    ) -> Result<Option<Value>, String> {
        let payload = serde_json::to_vec(&request).map_err(|e| e.to_string())?;
        let Some(reply) = self
            .session
            .get("rt/maps/query", &payload, timeout_ms.max(100))?
        else {
            return Ok(None);
        };
        let parsed = serde_json::from_slice::<Value>(&reply)
            .map_err(|e| format!("invalid mapd reply JSON: {e}"))?;
        Ok(Some(parsed))
    }

    fn map_activation(
        &self,
        op: MapActivationOp,
        map_id: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        self.map_activation_with_epoch(op, map_id, reason)
            .map(|(out, _)| out)
    }

    fn map_activation_with_epoch(
        &self,
        op: MapActivationOp,
        map_id: &str,
        reason: &str,
    ) -> Result<(CommandOutcome, i64), String> {
        let op_str = match op {
            MapActivationOp::Stage => "stage",
            MapActivationOp::Clear => "clear",
            MapActivationOp::Restore => "stage",
        };
        let req = json!({
            "action": "activate_map",
            "operation": op_str,
            "map_id": map_id,
            "caller": "lingtu_gateway",
            "reason": reason,
        });
        let reply = self
            .mapd_query_with_timeout(req, 10_000)?
            .ok_or_else(|| "mapd activation query timed out".to_owned())?;
        let accepted = reply
            .get("accepted")
            .or_else(|| reply.get("success"))
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let request_id = reply
            .get("request_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_owned();
        let active = reply.get("active");
        let active_map_id = active
            .and_then(|a| a.get("map_id"))
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_owned();
        let content_epoch = active
            .and_then(|a| a.get("content_epoch"))
            .and_then(Value::as_i64)
            .unwrap_or(0);
        let message = reply
            .get("message")
            .or_else(|| reply.get("reason"))
            .and_then(Value::as_str)
            .unwrap_or(if accepted { "ok" } else { "map_activation_rejected" })
            .to_owned();
        Ok((
            CommandOutcome {
                accepted,
                request_id,
                task_id: active_map_id,
                reason: message,
            },
            content_epoch,
        ))
    }

    fn clear_cloud(&self) -> Result<(), String> {
        self.nav.publish_clear("cloud")
    }

    fn read_camera_jpeg(&self) -> Option<(Vec<u8>, u32, u32)> {
        self.poll_camera_shm(None)
            .map(|(b, w, h)| (b.to_vec(), w, h))
    }

    fn read_camera_jpeg_if_newer(&self, last_key: &mut (u64, u64)) -> Option<(Bytes, u32, u32)> {
        self.poll_camera_shm(Some(last_key))
    }

    fn active_save_map_job(&self) -> Result<Option<String>, String> {
        let reply = self
            .mapd_query(json!({"action": "list_save_map_jobs"}))?
            .ok_or_else(|| "mapd list_save_map_jobs timed out".to_owned())?;
        if reply.get("jobs").and_then(Value::as_array).is_none() {
            return Err("mapd returned invalid list_save_map_jobs reply".to_owned());
        }
        Ok(extract_active_save_map_job(&reply))
    }

    fn active_recording_state(&self) -> Option<String> {
        check_recording_catalog_active(&self.recording_root)
    }

    fn send_plan_preview(
        &self,
        x: f64,
        y: f64,
        z: f64,
        acceptance_radius_m: f64,
        timeout_s: f64,
    ) -> Result<PlanPreviewOutcome, String> {
        let request_id = make_request_id("gw-plan");
        let req = msg::PlanRequest {
            header: now_header("map"),
            request_id: request_id.clone(),
            goal: msg::Point { x, y, z },
            acceptance_radius_m: acceptance_radius_m.max(0.0),
        };
        let rpc = self.get_plan_rpc()?;
        let res = rpc
            .call(
                &req,
                &request_id,
                Duration::from_secs_f64(timeout_s.clamp(0.5, 15.0)),
                Duration::from_millis(150),
                Duration::from_millis(150),
            )
            .map_err(|_| "navd plan preview timed out".to_owned())?;
        Ok(PlanPreviewOutcome {
            feasible: res.feasible,
            start_valid: res.start_valid,
            reason: res.reason,
            elapsed_ms: res.elapsed_ms,
            planner: res.planner,
            start: [res.start.x, res.start.y, res.start.z],
            goal: [res.goal.x, res.goal.y, res.goal.z],
            path: res.path.into_iter().map(|p| [p.x, p.y, p.z]).collect(),
        })
    }

    fn send_directed_exploration(
        &self,
        exploration_run_id: &str,
        product_session_id: &str,
        target: Option<(f64, f64, f64)>,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        let mut req = msg::ExplorationCommandRequest::default();
        req.exploration_run_id = exploration_run_id.to_owned();
        req.product_session_id = product_session_id.to_owned();
        req.map_frame = "map".to_owned();
        match target {
            Some((x, y, ttl_s)) => {
                req.kind = enums::ExplorationCommandKind::SET_DIRECTED_TARGET;
                req.has_directed_target = true;
                req.directed_target_x = x;
                req.directed_target_y = y;
                req.directed_target_ttl_s = ttl_s;
            }
            None => {
                req.kind = enums::ExplorationCommandKind::CLEAR_DIRECTED_TARGET;
                req.has_directed_target = false;
            }
        }
        req.reason = reason.to_owned();
        self.nav
            .send_explore_command(req, Duration::from_secs(4))
            .map(explore_ack_outcome)
    }

    fn send_inspection_command(
        &self,
        kind: i32,
        task_id: &str,
        route_id: &str,
        route_revision: u64,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        let request_id = make_request_id("gw-insp");
        let req = msg::InspectionTaskRequest {
            header: now_header("map"),
            task_id: task_id.to_owned(),
            request_id: request_id.clone(),
            kind,
            route_id: route_id.to_owned(),
            route_revision,
            reason: reason.to_owned(),
        };
        let rpc = self.get_insp_rpc()?;
        let ack = rpc
            .call(
                &req,
                &request_id,
                Duration::from_secs(4),
                Duration::from_millis(120),
                Duration::from_millis(150),
            )
            .map_err(|_| "inspection task command timed out".to_owned())?;
        Ok(CommandOutcome {
            accepted: ack.accepted,
            request_id: ack.request_id,
            task_id: ack.task_id,
            reason: ack.reason,
        })
    }

    fn send_waypoint_command(
        &self,
        req: &WaypointMissionCommand,
    ) -> Result<WaypointCommandOutcome, String> {
        let request_id = if req.request_id.trim().is_empty() {
            make_request_id("gw-wp")
        } else {
            req.request_id.clone()
        };
        let wire_items: Vec<msg::WaypointItem> = req
            .waypoints
            .iter()
            .map(|w| msg::WaypointItem {
                id: w.id.clone(),
                label: w.label.clone(),
                pose: msg::Pose {
                    position: msg::Point {
                        x: w.x,
                        y: w.y,
                        z: w.z,
                    },
                    orientation: match w.yaw {
                        Some(y) => quat_from_yaw(y),
                        None => msg::Quaternion::default(),
                    },
                },
                has_yaw: w.yaw.is_some(),
                acceptance_radius_m: w.acceptance_radius_m,
                max_speed_mps: w.max_speed_mps,
                dwell_s: w.dwell_s,
                pass_through: w.pass_through,
            })
            .collect();
        let wire_req = msg::WaypointMissionRequest {
            header: now_header("map"),
            client_id: req.client_id.clone(),
            task_id: req.task_id.clone(),
            request_id: request_id.clone(),
            kind: req.kind,
            loop_mode: req.loop_mode,
            loop_count: req.loop_count,
            loop_interval_s: req.loop_interval_s,
            failure_policy: req.failure_policy,
            max_retries: req.max_retries,
            default_speed_mps: req.default_speed_mps,
            default_radius_m: req.default_radius_m,
            optimize_order: req.optimize_order,
            target_index: req.target_index,
            reason: req.reason.clone(),
            waypoints: wire_items,
        };
        let rpc = self.get_wp_rpc()?;
        let ack = rpc
            .call(
                &wire_req,
                &request_id,
                Duration::from_secs(5),
                Duration::from_millis(120),
                Duration::from_millis(200),
            )
            .map_err(|_| "waypoint mission command timed out".to_owned())?;
        Ok(WaypointCommandOutcome {
            accepted: ack.accepted,
            duplicate: ack.duplicate,
            request_id: ack.request_id,
            task_id: ack.task_id,
            reason: ack.reason,
            waypoint_count: ack.waypoint_count,
            current_index: ack.current_index,
        })
    }

    fn send_multi_plan_preview(
        &self,
        waypoints: &[[f64; 3]],
        acceptance_radius_m: f64,
        optimize_order: bool,
        closed_loop: bool,
        timeout_s: f64,
    ) -> Result<MultiPlanPreviewOutcome, String> {
        let request_id = make_request_id("gw-mplan");
        let req = msg::MultiPlanRequest {
            header: now_header("map"),
            request_id: request_id.clone(),
            acceptance_radius_m: acceptance_radius_m.max(0.0),
            optimize_order,
            closed_loop,
            waypoints: waypoints
                .iter()
                .map(|p| msg::Point {
                    x: p[0],
                    y: p[1],
                    z: p[2],
                })
                .collect(),
        };
        let rpc = self.get_multi_plan_rpc()?;
        let res = rpc
            .call(
                &req,
                &request_id,
                Duration::from_secs_f64(timeout_s.clamp(0.5, 20.0)),
                Duration::from_millis(180),
                Duration::from_millis(200),
            )
            .map_err(|_| "navd multi-leg plan preview timed out".to_owned())?;
        Ok(MultiPlanPreviewOutcome {
            feasible: res.feasible,
            start_valid: res.start_valid,
            reason: res.reason,
            elapsed_ms: res.elapsed_ms,
            total_distance_m: res.total_distance_m,
            planner: res.planner,
            start: [res.start.x, res.start.y, res.start.z],
            ordered_indices: res.ordered_indices,
            legs: res
                .legs
                .into_iter()
                .map(|l| MultiPlanLegOutcome {
                    leg_index: l.leg_index,
                    feasible: l.feasible,
                    reason: l.reason,
                    distance_m: l.distance_m,
                    path_start_index: l.path_start_index,
                    path_count: l.path_count,
                })
                .collect(),
            path: res.path.into_iter().map(|p| [p.x, p.y, p.z]).collect(),
        })
    }

    fn shutdown(&self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(handle) = self.worker.lock().take() {
            let _ = handle.join();
        }
        let _ = self.slam_rpc.lock().take();
        let _ = self.plan_rpc.lock().take();
        let _ = self.insp_rpc.lock().take();
        let _ = self.wp_rpc.lock().take();
        let _ = self.multi_plan_rpc.lock().take();
    }
}

/// Parses `mapd` `list_save_map_jobs` JSON (handling `state` from `SaveJob::to_status_json`
/// as well as legacy `status`, and `operation_id`/`job_id`).
pub fn extract_active_save_map_job(reply: &Value) -> Option<String> {
    let jobs = reply.get("jobs").and_then(Value::as_array)?;
    for job in jobs {
        let state = job
            .get("state")
            .or_else(|| job.get("status"))
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_ascii_uppercase();
        if matches!(state.as_str(), "WAITING_SNAPSHOT" | "QUEUED" | "RUNNING") {
            return Some(
                job.get("operation_id")
                    .or_else(|| job.get("job_id"))
                    .and_then(Value::as_str)
                    .unwrap_or("active")
                    .to_owned(),
            );
        }
    }
    None
}

fn resolve_status_file(env_var: &str, sim_filename: &str, default_path: &str) -> PathBuf {
    if let Some(p) = crate::state::env_nonempty(&[env_var]) {
        return PathBuf::from(p);
    }
    if std::env::var("LINGTU_ENV").as_deref() == Ok("sim") {
        if let Some(root) = crate::state::env_nonempty(&["LINGTU_SESSION_ROOT"]) {
            return Path::new(&root).join(sim_filename);
        }
    }
    PathBuf::from(default_path)
}

pub fn nav_status_file() -> PathBuf {
    resolve_status_file(
        "LINGTU_NAV_STATUS_FILE",
        "nav.status.json",
        "/dev/shm/lingtu/nav_endpoint_status.json",
    )
}

pub fn traversability_status_file() -> PathBuf {
    resolve_status_file(
        "LINGTU_TRAVERSABILITY_STATUS_FILE",
        "traversability.status.json",
        "/dev/shm/lingtu/traversability_status.json",
    )
}

pub fn explore_status_file() -> PathBuf {
    resolve_status_file(
        "LINGTU_EXPLORE_STATUS_FILE",
        "explore.status.json",
        "/dev/shm/lingtu/explore_status.json",
    )
}

/// Checks status snapshot freshness, preferring monotonic `boottime_ns` over wall-clock time.
pub fn status_snapshot_fresh(
    status: &Value,
    wall_key: &str,
    max_age_s: f64,
    wall_skew_slack_s: f64,
) -> bool {
    if let Some(bt) = status.get("boottime_ns").and_then(Value::as_u64) {
        if bt > 0 {
            let age_s = (now_boottime_ns() as i128 - bt as i128) as f64 * 1e-9;
            return (-0.05..=max_age_s).contains(&age_s);
        }
    }
    status
        .get(wall_key)
        .or_else(|| status.get("stamp_s"))
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite())
        .is_some_and(|stamp| (-wall_skew_slack_s..=max_age_s).contains(&(unix_now_s() - stamp)))
}

pub fn read_fresh_status_file(path: &Path, wall_key: &str, max_age_s: f64) -> Option<Value> {
    let raw = std::fs::read(path).ok()?;
    let parsed: Value = serde_json::from_slice(&raw).ok()?;
    if !parsed.is_object() {
        return None;
    }
    status_snapshot_fresh(&parsed, wall_key, max_age_s, 0.5).then_some(parsed)
}

pub fn explore_snapshot_active(snapshot: &Value) -> bool {
    if snapshot.get("active").and_then(Value::as_bool) == Some(true)
        || snapshot.get("paused").and_then(Value::as_bool) == Some(true)
    {
        return true;
    }
    if snapshot.get("pending_goal").is_some_and(|v| !v.is_null())
        || snapshot.get("pending_segment").is_some_and(|v| !v.is_null())
    {
        return true;
    }
    let state = snapshot
        .get("state")
        .and_then(Value::as_str)
        .unwrap_or("")
        .trim()
        .to_ascii_lowercase();
    !matches!(
        state.as_str(),
        "" | "idle" | "completed" | "cancelled" | "failed" | "stopped"
    )
}

fn wait_for_nav_stop(path: &Path, request_id: &str, timeout: Duration) -> Result<(), String> {
    if request_id.is_empty() {
        return Err("navd STOP acknowledgement is missing request_id".to_owned());
    }

    let deadline = Instant::now() + timeout;
    let mut detail = String::from("no matching stop evidence");
    loop {
        if let Some(status) = std::fs::read(path)
            .ok()
            .and_then(|raw| serde_json::from_slice::<Value>(&raw).ok())
        {
            let stop = &status["motion_stop_evidence"];
            let fresh = status_snapshot_fresh(&status, "stamp_s", 1.0, 0.25);
            if fresh && stop["request_id"].as_str() == Some(request_id) {
                if stop["state"] == "CONFIRMED" {
                    return Ok(());
                }
                if let Some(reason) = stop["reason"].as_str() {
                    detail = reason.to_owned();
                }
            }
        }
        let remaining = deadline.saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            return Err(format!("navd STOP '{request_id}' not confirmed: {detail}"));
        }
        thread::sleep(remaining.min(Duration::from_millis(50)));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mode_stop_evidence_matches() {
        let path = std::env::temp_dir().join(format!("{}.json", make_request_id("nav-stop")));
        let snapshot = |stamp_s, request_id, state| {
            json!({
                "stamp_s": stamp_s,
                "motion_stop_evidence": {"request_id": request_id, "state": state},
            })
        };
        for status in [
            snapshot(unix_now_s(), "old-request", "CONFIRMED"),
            snapshot(unix_now_s() - 2.0, "current-request", "CONFIRMED"),
            snapshot(unix_now_s(), "current-request", "PENDING"),
        ] {
            std::fs::write(&path, status.to_string()).unwrap();
            assert!(wait_for_nav_stop(&path, "current-request", Duration::ZERO).is_err());
        }

        let current = snapshot(unix_now_s(), "current-request", "CONFIRMED");
        std::fs::write(&path, current.to_string()).unwrap();
        assert!(wait_for_nav_stop(&path, "current-request", Duration::ZERO).is_ok());
        std::fs::remove_file(path).unwrap();
    }

    // wait_for_nav_stop prefers monotonic boottime_ns over skewed wall-clock stamp_s and
    // tolerates small negative wall-clock NTP skew when boottime_ns is absent.
    #[test]
    fn stop_evidence_boottime_and_skew() {
        let path = std::env::temp_dir().join(format!("{}.json", make_request_id("nav-stop-bt")));
        let fresh_bt = json!({
            "stamp_s": unix_now_s() - 3600.0,
            "boottime_ns": now_boottime_ns(),
            "motion_stop_evidence": {"request_id": "req-bt", "state": "CONFIRMED"},
        });
        std::fs::write(&path, fresh_bt.to_string()).unwrap();
        assert!(wait_for_nav_stop(&path, "req-bt", Duration::ZERO).is_ok());

        let stale_bt = json!({
            "stamp_s": unix_now_s(),
            "boottime_ns": now_boottime_ns().saturating_sub(2_000_000_000),
            "motion_stop_evidence": {"request_id": "req-bt", "state": "CONFIRMED"},
        });
        std::fs::write(&path, stale_bt.to_string()).unwrap();
        assert!(wait_for_nav_stop(&path, "req-bt", Duration::ZERO).is_err());

        let slight_skew = json!({
            "stamp_s": unix_now_s() + 0.10,
            "motion_stop_evidence": {"request_id": "req-skew", "state": "CONFIRMED"},
        });
        std::fs::write(&path, slight_skew.to_string()).unwrap();
        assert!(wait_for_nav_stop(&path, "req-skew", Duration::ZERO).is_ok());

        let far_future = json!({
            "stamp_s": unix_now_s() + 1.0,
            "motion_stop_evidence": {"request_id": "req-skew", "state": "CONFIRMED"},
        });
        std::fs::write(&path, far_future.to_string()).unwrap();
        assert!(wait_for_nav_stop(&path, "req-skew", Duration::ZERO).is_err());
        std::fs::remove_file(path).unwrap();
    }

    // Verify PAUSING and PAUSED stay active (matching explore_snapshot_active) and forward
    // native lifecycle metadata fields in the SSE payload.
    #[test]
    fn explore_event_pausing_state() {
        let mut tel = LiveTelemetry::default();
        tel.exploration.route = "map".to_owned();

        let mut evt = msg::ExplorationRunEvent::default();
        evt.frame_id = "map".to_owned();
        evt.exploration_run_id = "exp-42".to_owned();
        evt.product_session_id = "sess-42".to_owned();
        evt.event_sequence = 7;
        evt.kind = enums::ExplorationRunEventKind::STATE_CHANGED;
        evt.command_request_id = "req-pause-7".to_owned();
        evt.state = enums::ExplorationRunState::PAUSING;
        evt.map_id = "office".to_owned();
        evt.reason = "operator_pause".to_owned();

        let pausing_payload = apply_explore_run_event(&mut tel, evt);
        assert!(tel.exploration.active);
        assert_eq!(tel.exploration.state, "pausing");
        assert_eq!(tel.exploration.route, "map");
        assert_eq!(tel.exploration.run_id, "exp-42");
        assert_eq!(tel.exploration.map_id, "office");
        assert_eq!(pausing_payload["frame_id"], "map");
        assert_eq!(pausing_payload["event_sequence"], 7);
        assert_eq!(pausing_payload["kind"], enums::ExplorationRunEventKind::STATE_CHANGED);
        assert_eq!(pausing_payload["kind_name"], "STATE_CHANGED");
        assert_eq!(pausing_payload["command_request_id"], "req-pause-7");
        assert_eq!(pausing_payload["motion_stop_confirmed"], false);

        let mut paused = msg::ExplorationRunEvent::default();
        paused.exploration_run_id = "exp-42".to_owned();
        paused.product_session_id = "sess-42".to_owned();
        paused.event_sequence = 8;
        paused.kind = enums::ExplorationRunEventKind::STATE_CHANGED;
        paused.command_request_id = "req-pause-7".to_owned();
        paused.state = enums::ExplorationRunState::PAUSED;
        paused.map_id = "office".to_owned();
        paused.reason = "operator_paused".to_owned();
        paused.motion_stop_confirmed = true;
        paused.motion_stop_reason = "stop_confirmed".to_owned();

        let paused_payload = apply_explore_run_event(&mut tel, paused);
        assert!(tel.exploration.active);
        assert_eq!(tel.exploration.state, "paused");
        assert_eq!(paused_payload["active"], true);
        assert_eq!(paused_payload["exploring"], true);
        assert_eq!(paused_payload["paused"], true);
        assert_eq!(paused_payload["event_sequence"], 8);
        assert_eq!(paused_payload["command_request_id"], "req-pause-7");
        assert_eq!(paused_payload["motion_stop_confirmed"], true);
        assert_eq!(paused_payload["motion_stop_reason"], "stop_confirmed");
        assert!(explore_snapshot_active(&paused_payload));
    }

    // CONFIGURE_MODE must set profile_name so navd replaces/clears stale static map bindings.
    #[test]
    fn configure_mode_sets_profile_name() {
        let req = build_configure_nav_mode_request(
            "explore",
            enums::NavigationControlMode::AUTONOMY,
            true,
            "",
            "",
            0,
            "mode_switch:explore",
        );
        assert_eq!(req.kind, enums::NavigationCommandKind::CONFIGURE_MODE);
        assert_eq!(req.profile_name, "explore");
        assert_eq!(req.control_mode, enums::NavigationControlMode::AUTONOMY);
        assert!(req.map_id.is_empty());
        assert!(req.map_path.is_empty());
    }
}

pub(crate) fn build_configure_nav_mode_request(
    mode_name: &str,
    control_mode: i32,
    teleop_local_planner: bool,
    map_id: &str,
    map_path: &str,
    map_content_epoch: i64,
    reason: &str,
) -> msg::NavigationCommandRequest {
    let mut req = msg::NavigationCommandRequest::default();
    req.kind = enums::NavigationCommandKind::CONFIGURE_MODE;
    req.profile_name = mode_name.to_owned();
    req.control_mode = control_mode;
    req.teleop_local_planner = teleop_local_planner;
    req.map_id = map_id.to_owned();
    req.map_path = map_path.to_owned();
    req.map_content_epoch = map_content_epoch;
    req.reason = reason.to_owned();
    req
}

pub fn resolve_recording_root() -> PathBuf {
    if let Some(p) = crate::state::env_nonempty(&["LINGTU_RECORDING_ROOT"]) {
        return PathBuf::from(p);
    }
    match crate::state::home_dir() {
        Some(h) => h.join("data").join("lingtu").join("recordings"),
        None => PathBuf::from("data/lingtu/recordings"),
    }
}

/// Inspects the `lingtu_recorder` catalog via `lingtu_recording_core_rs`.
/// Blocks when an active session (or multiple active sessions) is running; ignores
/// unreadable historical manifests so a stale corrupt file cannot brick mode switches.
pub fn check_recording_catalog_active(root: &Path) -> Option<String> {
    match inspect_recording_catalog(root, 4096, 8192) {
        Ok(snap) => snap.selected.and_then(|sel| {
            recording_state_is_active(&sel.state).then_some(sel.state)
        }),
        Err(err) => {
            let code = err.catalog_code().unwrap_or("recording_catalog_unreadable");
            if code == "multiple_recordings_active" {
                return Some(code.to_owned());
            }
            tracing::warn!(
                code = code,
                message = %err.message(),
                "recording catalog unreadable; ignoring non-active historical error"
            );
            None
        }
    }
}

/// Applies an incoming `navd` `NavigationState` to telemetry, including syncing external E-stop.
pub fn apply_nav_state_to_telemetry(tel: &mut LiveTelemetry, nav: msg::NavigationState) {
    let prev_updated = tel.nav.nav_state_updated_at.is_some();
    let prev_mode = tel.nav.control_mode;
    let prev_estop = tel.safety.estop_latched;
    let prev_authority = tel.nav.authority.clone();
    let external_estop = nav.hold_reason == "estop_latched";
    tel.nav.control_mode = nav.control_mode;
    tel.nav.teleop_local_planner = nav.teleop_local_planner;
    tel.nav.lifecycle_state = nav.lifecycle_state;
    tel.nav.active_task_id = nav.active_task_id;
    tel.nav.active_request_id = nav.active_request_id;
    tel.nav.map_id = nav.map_id;
    tel.nav.planning_state = nav.planning_state;
    tel.nav.execution_state = nav.execution_state;
    tel.nav.recovery_state = nav.recovery_state;
    tel.nav.progress = nav.progress;
    tel.nav.authority = nav.authority;
    tel.nav.hold_reason = nav.hold_reason;
    tel.nav.failure_code = nav.failure_code;
    let now = Instant::now();
    tel.nav.physical_settled = nav.physical_settled;
    tel.nav.nav_state_updated_at = Some(now);
    tel.nav.updated_at = Some(now);

    if external_estop {
        tel.safety.estop_latched = true;
        tel.safety.estop_reason = "estop_latched".to_owned();
        if tel.safety.estop_source.is_empty() {
            tel.safety.estop_source = "navd".to_owned();
        }
        tel.safety.zero_output = true;
        tel.safety.updated_at = Some(now);
    } else if tel.safety.estop_latched && !tel.safety.hw_estop_active {
        // navd is the single source of truth for software E-stop; clear any stale local latch
        // regardless of estop_source when fresh NavigationState reports estop is cleared.
        tel.safety.estop_latched = false;
        tel.safety.estop_reason.clear();
        tel.safety.estop_source.clear();
        tel.safety.updated_at = Some(now);
    }

    let nav_authority_cleared = prev_updated
        && prev_authority != tel.nav.authority
        && matches!(
            tel.nav.authority.trim().to_ascii_lowercase().as_str(),
            "autonomy" | "estop" | "none"
        );
    if external_estop
        || tel.safety.estop_latched != prev_estop
        || (prev_updated && prev_mode != tel.nav.control_mode)
        || nav_authority_cleared
    {
        tel.teleop.authority_epoch = tel.teleop.authority_epoch.wrapping_add(1);
    }
}

/// Applies an incoming `navd` `NavigationGoalStatus` event to task/goal history.
/// `finish_goal_reached` clears `active_goal` before publishing the next `NavigationState`,
/// so keyed `NavigationGoalStatus` events carry the terminal status for completed goals.
pub fn apply_nav_goal_status(state: &GatewayState, status: &msg::NavigationGoalStatus) {
    state.sync_nav_task_from_goal_status(
        &status.task_id,
        &status.request_id,
        status.state,
        &status.reason,
    );
}

/// Applies an incoming `ExplorationRunEvent` to telemetry and builds its SSE payload,
/// preserving known route and session metadata when omitted.
pub fn apply_explore_run_event(tel: &mut LiveTelemetry, evt: msg::ExplorationRunEvent) -> Value {
    let timestamp_s = evt.timestamp_s;
    let frame_id = evt.frame_id;
    let boot_id = evt.boot_id;
    let event_sequence = evt.event_sequence;
    let kind = evt.kind;
    let kind_name = match kind {
        enums::ExplorationRunEventKind::ADMITTED => "ADMITTED",
        enums::ExplorationRunEventKind::STATE_CHANGED => "STATE_CHANGED",
        enums::ExplorationRunEventKind::STOP_CONFIRMATION_FAILED => "STOP_CONFIRMATION_FAILED",
        _ => "UNKNOWN",
    };
    let start_request_id = evt.start_request_id;
    let command_request_id = evt.command_request_id;
    let map_content_epoch = evt.map_content_epoch;
    let motion_stop_confirmed = evt.motion_stop_confirmed;
    let motion_stop_reason = evt.motion_stop_reason;

    tel.exploration.run_id = evt.exploration_run_id;
    if !evt.product_session_id.is_empty() {
        tel.exploration.product_session_id = evt.product_session_id;
    }
    if !evt.route.is_empty() {
        tel.exploration.route = evt.route;
    }
    tel.exploration.map_id = evt.map_id;
    tel.exploration.reason = evt.reason;
    tel.exploration.active = matches!(
        evt.state,
        enums::ExplorationRunState::ADMITTED
            | enums::ExplorationRunState::RUNNING
            | enums::ExplorationRunState::PAUSING
            | enums::ExplorationRunState::PAUSED
            | enums::ExplorationRunState::CANCELLING
    );
    tel.exploration.state = match evt.state {
        enums::ExplorationRunState::ADMITTED => "admitted",
        enums::ExplorationRunState::RUNNING => "running",
        enums::ExplorationRunState::PAUSING => "pausing",
        enums::ExplorationRunState::PAUSED => "paused",
        enums::ExplorationRunState::CANCELLING => "cancelling",
        enums::ExplorationRunState::COMPLETED => "completed",
        enums::ExplorationRunState::CANCELLED => "cancelled",
        enums::ExplorationRunState::FAILED => "failed",
        _ => "idle",
    }
    .to_owned();
    tel.exploration.updated_at = Some(Instant::now());

    json!({
        "active": tel.exploration.active,
        "exploring": tel.exploration.active,
        "paused": tel.exploration.state == "paused",
        "run_id": tel.exploration.run_id,
        "exploration_run_id": tel.exploration.run_id,
        "product_session_id": tel.exploration.product_session_id,
        "state": tel.exploration.state,
        "route": tel.exploration.route,
        "map_id": tel.exploration.map_id,
        "map_content_epoch": map_content_epoch,
        "reason": tel.exploration.reason,
        "event_sequence": event_sequence,
        "kind": kind,
        "kind_name": kind_name,
        "start_request_id": start_request_id,
        "command_request_id": command_request_id,
        "motion_stop_confirmed": motion_stop_confirmed,
        "motion_stop_reason": motion_stop_reason,
        "frame_id": frame_id,
        "boot_id": boot_id,
        "timestamp_s": timestamp_s,
    })
}

fn file_stat_signature(meta: &std::fs::Metadata) -> Option<(SystemTime, u64, u64)> {
    let mtime = meta.modified().ok()?;
    #[cfg(unix)]
    let ino = {
        use std::os::unix::fs::MetadataExt;
        meta.ino()
    };
    #[cfg(not(unix))]
    let ino = 0;
    Some((mtime, meta.len(), ino))
}

/// Extract scan XYZ points from a `MapObservation` in its target map frame.
pub fn extract_map_observation_scan_xyz_into<'a>(
    obs: &'a msg::MapObservation,
    _flat: &mut Vec<f32>,
    out: &mut Vec<[f32; 3]>,
) -> Option<&'a str> {
    let map_frame = if obs.header.frame_id.is_empty() {
        "map"
    } else {
        obs.header.frame_id.as_str()
    };
    extract_pointcloud2_xyz_into(&obs.scan, out);
    if out.is_empty() {
        return None;
    }
    let scan_in_map = !obs.scan.header.frame_id.is_empty() && obs.scan.header.frame_id == map_frame;
    if !scan_in_map {
        let tf = &obs.map_sensor;
        let (tx, ty, tz) = (tf.translation.x, tf.translation.y, tf.translation.z);
        let (qx, qy, qz, qw) = (tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w);
        if !(tx.is_finite()
            && ty.is_finite()
            && tz.is_finite()
            && qx.is_finite()
            && qy.is_finite()
            && qz.is_finite()
            && qw.is_finite())
        {
            out.clear();
            return None;
        }
        let norm = (qx * qx + qy * qy + qz * qz + qw * qw).sqrt();
        // Treat an uninitialized zero quaternion as identity (matching map live_engine).
        let (qx, qy, qz, qw) = if norm <= 1.0e-12 {
            (0.0, 0.0, 0.0, 1.0)
        } else {
            (qx / norm, qy / norm, qz / norm, qw / norm)
        };
        let r00 = 1.0 - 2.0 * (qy * qy + qz * qz);
        let r01 = 2.0 * (qx * qy - qz * qw);
        let r02 = 2.0 * (qx * qz + qy * qw);
        let r10 = 2.0 * (qx * qy + qz * qw);
        let r11 = 1.0 - 2.0 * (qx * qx + qz * qz);
        let r12 = 2.0 * (qy * qz - qx * qw);
        let r20 = 2.0 * (qx * qz - qy * qw);
        let r21 = 2.0 * (qy * qz + qx * qw);
        let r22 = 1.0 - 2.0 * (qx * qx + qy * qy);
        out.retain_mut(|pt| {
            let px = pt[0] as f64;
            let py = pt[1] as f64;
            let pz = pt[2] as f64;
            let mx = (r00 * px + r01 * py + r02 * pz + tx) as f32;
            let my = (r10 * px + r11 * py + r12 * pz + ty) as f32;
            let mz = (r20 * px + r21 * py + r22 * pz + tz) as f32;
            if mx.is_finite() && my.is_finite() && mz.is_finite() {
                *pt = [mx, my, mz];
                true
            } else {
                false
            }
        });
        if out.is_empty() {
            return None;
        }
    }
    Some(map_frame)
}

fn extract_pointcloud2_xyz_into(cloud: &msg::PointCloud2, out: &mut Vec<[f32; 3]>) {
    out.clear();
    let Some(layout) = cloud.xyz_layout(false, false) else {
        return;
    };
    let (ox, oy, oz, step, count) = (layout.ox, layout.oy, layout.oz, layout.step, layout.count);
    if count == 0 {
        return;
    }
    out.resize(count, [0.0; 3]);
    let Ok(kept) = unpack_pointcloud2_xyz_strided(
        &cloud.data,
        count,
        step,
        ox,
        oy,
        oz,
        true,
        out.as_flattened_mut(),
    ) else {
        out.clear();
        return;
    };
    out.truncate(kept);
}

fn decode_path_msg(path: msg::Path) -> (Vec<[f64; 3]>, String, f64) {
    let frame_id = if path.header.frame_id.is_empty() {
        "map".to_owned()
    } else {
        path.header.frame_id
    };
    let stamp_s = path.header.stamp.sec as f64 + (path.header.stamp.nanosec as f64) * 1e-9;
    let pts = path
        .poses
        .iter()
        .map(|p| [p.pose.position.x, p.pose.position.y, p.pose.position.z])
        .collect();
    (pts, frame_id, stamp_s)
}

fn path_event_json(pts: &[[f64; 3]], frame_id: &str, stamp_s: f64) -> Value {
    let json_pts: Vec<Value> = pts
        .iter()
        .map(|p| json!({"x": p[0], "y": p[1], "z": p[2]}))
        .collect();
    json!({
        "points": json_pts,
        "frame_id": frame_id,
        "stamp_s": if stamp_s > 0.0 { stamp_s } else { unix_now_s() },
    })
}

fn run_subscription_loop(
    session: Arc<BusSession>,
    stop: Arc<AtomicBool>,
    state: Arc<GatewayState>,
) {

    let odom_sub = session
        .declare_typed_subscriber::<msg::Odometry>(topics::ODOMETRY.wire_key, topics::ODOMETRY.qos)
        .ok();
    let tf_sub = session
        .declare_typed_subscriber::<msg::TFMessage>(topics::TF.wire_key, topics::TF.qos)
        .ok();
    let nav_sub = session
        .declare_typed_subscriber::<msg::NavigationState>(
            topics::NAV_STATE.wire_key,
            topics::NAV_STATE.qos,
        )
        .ok();
    let goal_status_sub = session
        .declare_typed_subscriber::<msg::NavigationGoalStatus>(
            topics::NAV_GOAL_STATUS.wire_key,
            topics::NAV_GOAL_STATUS.qos,
        )
        .ok();
    let driver_sub = session
        .declare_typed_subscriber::<msg::DriverControlState>(
            topics::DRIVER_CONTROL_STATE.wire_key,
            topics::DRIVER_CONTROL_STATE.qos,
        )
        .ok();
    let loc_health_sub = session
        .declare_typed_subscriber::<msg::Text>(
            topics::LOCALIZATION_HEALTH.wire_key,
            topics::LOCALIZATION_HEALTH.qos,
        )
        .ok();
    let loc_qual_sub = session
        .declare_typed_subscriber::<msg::Float32>(
            topics::LOCALIZATION_QUALITY.wire_key,
            topics::LOCALIZATION_QUALITY.qos,
        )
        .ok();
    let exp_evt_sub = session
        .declare_typed_subscriber::<msg::ExplorationRunEvent>(
            topics::EXPLORATION_RUN_EVENT.wire_key,
            topics::EXPLORATION_RUN_EVENT.qos,
        )
        .ok();
    let global_path_sub = session
        .declare_typed_subscriber::<msg::Path>(
            topics::GLOBAL_PATH.wire_key,
            topics::GLOBAL_PATH.qos,
        )
        .ok();
    let local_path_sub = session
        .declare_typed_subscriber::<msg::Path>(topics::LOCAL_PATH.wire_key, topics::LOCAL_PATH.qos)
        .ok();
    let map_state_sub = session
        .declare_typed_subscriber::<msg::MapRuntimeState>(
            topics::MAPS_STATE.wire_key,
            topics::MAPS_STATE.qos,
        )
        .ok();
    let cum_map_cloud_sub = session
        .declare_typed_subscriber::<msg::PointCloud2>(
            topics::CUMULATIVE_MAP_CLOUD.wire_key,
            topics::CUMULATIVE_MAP_CLOUD.qos,
        )
        .ok();
    let kf_chunk_sub = session
        .declare_subscriber("rt/slam/keyframe_chunk", lingtu_zenoh_bus::QosProfile::MapScene)
        .ok();
    let pose_table_sub = session
        .declare_subscriber(
            "rt/slam/pose_graph_table",
            lingtu_zenoh_bus::QosProfile::MapScene,
        )
        .ok();
    let map_cloud_sub = session
        .declare_typed_subscriber::<msg::PointCloud2>(
            topics::MAP_CLOUD.wire_key,
            topics::MAP_CLOUD.qos,
        )
        .ok();
    let reg_cloud_sub = session
        .declare_typed_subscriber::<msg::PointCloud2>(
            topics::REGISTERED_CLOUD.wire_key,
            topics::REGISTERED_CLOUD.qos,
        )
        .ok();
    let cam_color_sub = session
        .declare_typed_subscriber::<msg::Image>(
            topics::CAMERA_COLOR.wire_key,
            topics::CAMERA_COLOR.qos,
        )
        .ok();
    let cam_depth_sub = session
        .declare_typed_subscriber::<msg::Image>(
            topics::CAMERA_DEPTH.wire_key,
            topics::CAMERA_DEPTH.qos,
        )
        .ok();
    let cam_info_sub = session
        .declare_typed_subscriber::<msg::CameraInfo>(
            topics::CAMERA_INFO.wire_key,
            topics::CAMERA_INFO.qos,
        )
        .ok();
    let mut last_cum_map_cloud_at: Option<Instant> = None;
    let mut last_cum_source_epoch: u64 = 0;
    let mut last_cum_jump_seq: u64 = 0;
    let mut last_cum_optimizations: u64 = 0;
    let mut last_map_cloud_at: Option<Instant> = None;
    let mut last_reg_cloud_at: Option<Instant> = None;
    let mut latest_cam_intr: Option<lingtu_follow_core::CameraIntrinsics> = None;
    let mut last_patrol_kf_check: Option<Instant> = None;
    // Subscribe to high-rate live scans (`MAP_OBSERVATION`) on demand only while
    // WebSocket cloud viewers are attached, avoiding 10 Hz transform overhead when idle.
    let mut map_obs_sub: Option<lingtu_zenoh_bus::TypedSubscriber<msg::MapObservation>> = None;
    let mut map_obs_idle_since: Option<Instant> = None;
    const MAP_OBS_IDLE_GRACE: Duration = Duration::from_secs(5);
    let slam_status_path = state
        .config
        .slam_status_path
        .clone()
        .unwrap_or_else(|| PathBuf::from("/tmp/lingtu_slam_status.json"));
    let mut last_slam_status_poll: Option<Instant> = None;
    let mut last_slam_status_sig: Option<(SystemTime, u64, u64)> = None;
    let mut last_slam_diag_emit: Option<Instant> = None;
    let mut scratch_flat: Vec<f32> = Vec::new();
    let mut scratch_pts: Vec<[f32; 3]> = Vec::new();
    let imu_body_sub = session
        .declare_typed_subscriber::<msg::Imu>(topics::IMU_BODY.wire_key, topics::IMU_BODY.qos)
        .ok();
    let imu_raw_sub = session
        .declare_typed_subscriber::<msg::Imu>(topics::IMU.wire_key, topics::IMU.qos)
        .ok();
    let joints_sub = session
        .declare_typed_subscriber::<msg::JointState>(
            topics::ROBOT_JOINT_STATES.wire_key,
            topics::ROBOT_JOINT_STATES.qos,
        )
        .ok();
    let insp_status_sub = session
        .declare_typed_subscriber::<msg::InspectionStatus>(
            topics::INSPECTION_STATUS.wire_key,
            topics::INSPECTION_STATUS.qos,
        )
        .ok();
    let insp_evt_sub = session
        .declare_typed_subscriber::<msg::InspectionTaskEvent>(
            topics::INSPECTION_TASK_EVENT.wire_key,
            topics::INSPECTION_TASK_EVENT.qos,
        )
        .ok();
    let wp_status_sub = session
        .declare_typed_subscriber::<msg::WaypointMissionStatus>(
            topics::NAV_WAYPOINTS_STATUS.wire_key,
            topics::NAV_WAYPOINTS_STATUS.qos,
        )
        .ok();

    let mut last_sse_emit = Instant::now();
    let mut last_joint_emit: Option<Instant> = None;
    let mut last_joint_stamp_s: f64 = 0.0;
    let mut idle_sleep_ms: u64 = 5;

    while !stop.load(Ordering::Relaxed) {
        let mut dirty = false;
        let mut any_msg = false;

        let tf_upd = tf_sub.as_ref().and_then(|sub| {
            sub.take_latest().ok().flatten().and_then(|(tf_msg, _, _)| {
                tf_msg.transforms.into_iter().find_map(|t| {
                    if t.header.frame_id.trim() == "map" && t.child_frame_id.trim() == "odom" {
                        Some(json!({
                            "valid": true,
                            "tx": t.transform.translation.x,
                            "ty": t.transform.translation.y,
                            "tz": t.transform.translation.z,
                            "qx": t.transform.rotation.x,
                            "qy": t.transform.rotation.y,
                            "qz": t.transform.rotation.z,
                            "qw": t.transform.rotation.w,
                        }))
                    } else {
                        None
                    }
                })
            })
        });

        let odom_upd = odom_sub
            .as_ref()
            .and_then(|s| s.take_latest().ok().flatten())
            .map(|(odom, _, _)| {
                let yaw = yaw_from_quat(&odom.pose.pose.orientation);
                (odom, yaw)
            });

        let mut nav_task_sync: Option<(String, String, i32, String)> = None;
        let nav_upd = nav_sub
            .as_ref()
            .and_then(|s| s.take_latest().ok().flatten())
            .map(|(nav, _, _)| {
                state.follow.on_navigation_state_sync(&nav);
                let reason = if !nav.failure_code.is_empty() {
                    nav.failure_code.clone()
                } else {
                    nav.hold_reason.clone()
                };
                nav_task_sync = Some((
                    nav.active_task_id.clone(),
                    nav.active_request_id.clone(),
                    nav.lifecycle_state,
                    reason,
                ));
                nav
            });

        if let Some(sub) = &goal_status_sub {
            while let Ok(Some((gs, _))) = sub.take() {
                state.follow.on_navigation_goal_status_sync(&gs);
                apply_nav_goal_status(&state, &gs);
                dirty = true;
                any_msg = true;
            }
        }

        let drv_upd = driver_sub
            .as_ref()
            .and_then(|s| s.take_latest().ok().flatten())
            .map(|(drv, _, _)| drv);

        let loc_health_upd = loc_health_sub
            .as_ref()
            .and_then(|s| s.take_latest().ok().flatten())
            .map(|(txt, _, _)| match serde_json::from_str::<Value>(&txt.data) {
                Ok(v) => (Some(v), String::new()),
                Err(_) => (None, txt.data),
            });

        let mut slam_status_upd: Option<Value> = None;
        if last_slam_status_poll.is_none_or(|t| t.elapsed() >= Duration::from_millis(100)) {
            last_slam_status_poll = Some(Instant::now());
            let freshness = Duration::from_secs(DEFAULT_FRESHNESS_SECS);
            if let Ok(meta) = std::fs::metadata(&slam_status_path) {
                if let Some(sig) = file_stat_signature(&meta) {
                    let is_fresh = sig.0.elapsed().is_ok_and(|age| age <= freshness);
                    if is_fresh && Some(sig) != last_slam_status_sig {
                        if let Ok(raw) = std::fs::read_to_string(&slam_status_path) {
                            if let Ok(v) = serde_json::from_str::<Value>(&raw) {
                                last_slam_status_sig = Some(sig);
                                slam_status_upd = Some(v);
                            }
                        }
                    }
                }
            }
        }

        let loc_qual_upd = loc_qual_sub
            .as_ref()
            .and_then(|s| s.take_latest().ok().flatten())
            .map(|(q, _, _)| q.data as f64);

        let mut exp_evt_batch: Vec<msg::ExplorationRunEvent> = Vec::new();
        if let Some(sub) = &exp_evt_sub {
            while let Ok(Some((evt, _))) = sub.take() {
                exp_evt_batch.push(evt);
            }
        }

        let global_path_upd = global_path_sub
            .as_ref()
            .and_then(|s| s.take_latest().ok().flatten())
            .map(|(path, _, _)| decode_path_msg(path));

        let local_path_upd = local_path_sub
            .as_ref()
            .and_then(|s| s.take_latest().ok().flatten())
            .map(|(path, _, _)| decode_path_msg(path));

        let map_state_upd = map_state_sub
            .as_ref()
            .and_then(|s| s.take_latest().ok().flatten())
            .map(|(ms, _, _)| ms);

        let imu_upd = imu_body_sub
            .as_ref()
            .and_then(|s| s.take_latest().ok().flatten())
            .or_else(|| {
                imu_raw_sub
                    .as_ref()
                    .and_then(|s| s.take_latest().ok().flatten())
            })
            .map(|(imu, _, _)| {
                let stamp_s =
                    imu.header.stamp.sec as f64 + (imu.header.stamp.nanosec as f64) * 1e-9;
                ImuSample {
                    seq: 0,
                    stamp_s,
                    frame_id: if imu.header.frame_id.is_empty() {
                        "base_link".to_owned()
                    } else {
                        imu.header.frame_id
                    },
                    orientation: [
                        imu.orientation.x,
                        imu.orientation.y,
                        imu.orientation.z,
                        imu.orientation.w,
                    ],
                    angular_velocity: [
                        imu.angular_velocity.x,
                        imu.angular_velocity.y,
                        imu.angular_velocity.z,
                    ],
                    linear_acceleration: [
                        imu.linear_acceleration.x,
                        imu.linear_acceleration.y,
                        imu.linear_acceleration.z,
                    ],
                }
            });

        let joints_upd = joints_sub
            .as_ref()
            .and_then(|s| s.take_latest().ok().flatten())
            .map(|(js, _, _)| js);

        let insp_upd = insp_status_sub
            .as_ref()
            .and_then(|s| s.take_latest().ok().flatten())
            .map(|(ist, _, _)| ist);
        let wp_upd = wp_status_sub
            .as_ref()
            .and_then(|s| s.take_latest().ok().flatten())
            .map(|(ws, _, _)| ws);

        let need_reconcile = nav_upd.is_some()
            || loc_health_upd.is_some()
            || slam_status_upd.is_some()
            || !exp_evt_batch.is_empty()
            || map_state_upd.is_some();
        let has_tel_dirty = tf_upd.is_some()
            || odom_upd.is_some()
            || nav_upd.is_some()
            || drv_upd.is_some()
            || loc_health_upd.is_some()
            || slam_status_upd.is_some()
            || loc_qual_upd.is_some()
            || !exp_evt_batch.is_empty()
            || global_path_upd.is_some()
            || local_path_upd.is_some()
            || map_state_upd.is_some();
        let has_tel_any = has_tel_dirty
            || imu_upd.is_some()
            || joints_upd.is_some()
            || insp_upd.is_some()
            || wp_upd.is_some();

        let mut nav_status_emit: Option<Value> = None;
        let mut explore_event_emits: Vec<Value> = Vec::new();
        let mut global_path_emit: Option<Value> = None;
        let mut local_path_emit: Option<Value> = None;
        let mut joint_state_emit: Option<(f64, Value)> = None;
        let mut wp_mission_emit: Option<Value> = None;
        let mut wp_checkpoint_sync: Option<WaypointMissionSnapshot> = None;
        let mut hw_estop_latched = false;

        if has_tel_any {
            any_msg = true;
            if has_tel_dirty {
                dirty = true;
            }
            let now = Instant::now();
            let has_event_subs = state.event_tx.receiver_count() > 0;
            let mut tel = state.telemetry.write();
            if let Some(tf_val) = tf_upd {
                tel.localization.map_odom_tf = Some(tf_val);
            }
            if let Some((odom, yaw)) = odom_upd {
                let pos = [
                    odom.pose.pose.position.x,
                    odom.pose.pose.position.y,
                    odom.pose.pose.position.z,
                ];
                if pos.iter().all(|v| v.is_finite()) {
                    match tel.odom.last_dist_pos {
                        None => {
                            tel.odom.last_dist_pos = Some(pos);
                            tel.odom.session_distance_source = Some("odom_integrated".to_owned());
                        }
                        Some(prev) => {
                            let step = ((pos[0] - prev[0]).powi(2)
                                + (pos[1] - prev[1]).powi(2)
                                + (pos[2] - prev[2]).powi(2))
                            .sqrt();
                            if step > 2.0 {
                                tel.odom.last_dist_pos = Some(pos);
                            } else if step >= 0.05 {
                                tel.odom.session_distance_m += step;
                                tel.odom.last_dist_pos = Some(pos);
                                tel.odom.session_distance_source =
                                    Some("odom_integrated".to_owned());
                            }
                        }
                    }
                }
                tel.odom.x = pos[0];
                tel.odom.y = pos[1];
                tel.odom.z = pos[2];
                tel.odom.yaw = yaw;
                tel.odom.orientation = [
                    odom.pose.pose.orientation.x,
                    odom.pose.pose.orientation.y,
                    odom.pose.pose.orientation.z,
                    odom.pose.pose.orientation.w,
                ];
                tel.odom.vx = odom.twist.twist.linear.x;
                tel.odom.vy = odom.twist.twist.linear.y;
                tel.odom.wz = odom.twist.twist.angular.z;
                tel.odom.frame_id = odom.header.frame_id;
                tel.odom.child_frame_id = odom.child_frame_id;
                tel.odom.stamp_s =
                    odom.header.stamp.sec as f64 + (odom.header.stamp.nanosec as f64) * 1e-9;
                tel.odom.updated_at = Some(now);
            }
            if let Some(nav) = nav_upd {
                let changed = tel.nav.lifecycle_state != nav.lifecycle_state
                    || tel.nav.active_task_id != nav.active_task_id
                    || tel.nav.active_request_id != nav.active_request_id
                    || tel.nav.physical_settled != nav.physical_settled;
                apply_nav_state_to_telemetry(&mut tel, nav);
                if changed && has_event_subs {
                    nav_status_emit = Some(state.navigation_status_json_locked(&tel, unix_now_s()));
                }
            }
            if let Some(drv) = drv_upd {
                let latched = apply_driver_state_to_telemetry(&mut tel, drv, now);
                if latched {
                    hw_estop_latched = true;
                }
            }
            if let Some((parsed, raw_state)) = loc_health_upd {
                if let Some(v) = parsed {
                    tel.localization.apply_health_json(&v);
                } else if !raw_state.is_empty() {
                    tel.localization.state = raw_state;
                    tel.localization.updated_at = Some(now);
                }
            }
            if let Some(ref v) = slam_status_upd {
                tel.localization.apply_slam_status_json(v);
            }
            if let Some(q) = loc_qual_upd {
                tel.localization.quality = q;
                tel.localization.updated_at = Some(now);
            }
            for evt in exp_evt_batch {
                let payload = apply_explore_run_event(&mut tel, evt);
                if has_event_subs {
                    explore_event_emits.push(payload);
                }
            }
            if let Some((pts, frame_id, stamp_s)) = global_path_upd {
                if has_event_subs {
                    global_path_emit = Some(path_event_json(&pts, &frame_id, stamp_s));
                }
                tel.nav.global_path = pts;
            }
            if let Some((pts, frame_id, stamp_s)) = local_path_upd {
                if has_event_subs {
                    local_path_emit = Some(path_event_json(&pts, &frame_id, stamp_s));
                }
                tel.nav.local_path = pts;
            }
            if let Some(ms) = map_state_upd {
                tel.map_runtime.running = ms.running;
                tel.map_runtime.live = ms.live;
                tel.map_runtime.active_map_id = if ms.active_map.present {
                    Some(ms.active_map.map_id)
                } else {
                    None
                };
                tel.map_runtime.active_map_epoch = ms.active_map.content_epoch;
                tel.map_runtime.reset_epoch = ms.reset_epoch;
                tel.map_runtime.observation_sequence = ms.observation_sequence;
                tel.map_runtime.generation = ms.generation;
                tel.map_runtime.live_points = ms.live_points;
                tel.map_runtime.voxel_points = ms.voxel_points;
                tel.map_runtime.updated_at = Some(now);
            }
            if let Some(sample) = imu_upd {
                tel.imu.push(sample);
            }
            if let Some(js) = joints_upd {
                let stamp_s =
                    js.header.stamp.sec as f64 + (js.header.stamp.nanosec as f64) * 1e-9;
                tel.joints.robot_model = js.robot_model;
                tel.joints.names = js.names;
                tel.joints.position = js.position;
                tel.joints.velocity = js.velocity;
                tel.joints.effort = js.effort;
                tel.joints.stamp_s = stamp_s;
                tel.joints.updated_at = Some(now);
                let effective_stamp = if stamp_s > 0.0 { stamp_s } else { unix_now_s() };
                if has_event_subs
                    && !tel.joints.names.is_empty()
                    && effective_stamp != last_joint_stamp_s
                    && last_joint_emit.is_none_or(|t| t.elapsed() >= Duration::from_millis(40))
                {
                    let source_age_s = if stamp_s > 1_000_000_000.0 {
                        (unix_now_s() - stamp_s).max(0.0)
                    } else {
                        0.0
                    };
                    let model = if !tel.joints.robot_model.is_empty() {
                        tel.joints.robot_model.as_str()
                    } else {
                        state.config.robot_model.as_str()
                    };
                    joint_state_emit = Some((
                        effective_stamp,
                        json!({
                            "robot_model": model,
                            "stamp": effective_stamp,
                            "source_age_s": source_age_s,
                            "names": tel.joints.names,
                            "position": tel.joints.position,
                            "velocity": tel.joints.velocity,
                            "effort": tel.joints.effort,
                        }),
                    ));
                }
            }
            if let Some(ist) = insp_upd {
                tel.inspection.state = ist.state;
                tel.inspection.task_id = ist.task_id;
                tel.inspection.route_id = ist.route_id;
                tel.inspection.route_revision = ist.route_revision;
                tel.inspection.point_index = ist.point_index;
                tel.inspection.point_count = ist.point_count;
                tel.inspection.loop_index = ist.loop_index;
                tel.inspection.retry_count = ist.retry_count;
                tel.inspection.action = ist.action;
                tel.inspection.evidence_id = ist.evidence_id;
                tel.inspection.reason = ist.reason;
                tel.inspection.updated_at = Some(now);
            }
            if let Some(ws) = wp_upd {
                let items: Vec<WaypointDispatchItem> = ws
                    .waypoints
                    .into_iter()
                    .map(|w| WaypointDispatchItem {
                        id: w.id,
                        label: w.label,
                        x: w.pose.position.x,
                        y: w.pose.position.y,
                        z: w.pose.position.z,
                        yaw: w.has_yaw.then(|| yaw_from_quat(&w.pose.orientation)),
                        acceptance_radius_m: w.acceptance_radius_m,
                        max_speed_mps: w.max_speed_mps,
                        dwell_s: w.dwell_s,
                        pass_through: w.pass_through,
                    })
                    .collect();
                let disconnect_policy = state.current_waypoint_disconnect_policy_name();
                let snap = WaypointMissionSnapshot {
                    task_id: ws.task_id,
                    state: ws.state,
                    state_name: waypoint_state_name(ws.state).to_owned(),
                    loop_mode: waypoint_loop_mode_name(ws.loop_mode).to_owned(),
                    current_index: ws.current_index,
                    waypoint_count: ws.waypoint_count,
                    completed_waypoints: ws.completed_waypoints,
                    skipped_waypoints: ws.skipped_waypoints,
                    current_loop: ws.current_loop,
                    loop_count: ws.loop_count,
                    reverse_leg: ws.reverse_leg,
                    returning_home: ws.returning_home,
                    remaining_distance_m: ws.remaining_distance_m,
                    dwell_remaining_s: ws.dwell_remaining_s,
                    current_waypoint_id: ws.current_waypoint_id,
                    current_waypoint_label: ws.current_waypoint_label,
                    reason: ws.reason,
                    disconnect_policy,
                    waypoints: items,
                    updated_at_s: unix_now_s(),
                };
                if !snap.is_active() {
                    state.set_waypoint_disconnect_guard(None);
                }
                wp_checkpoint_sync = Some(snap.clone());
                if has_event_subs {
                    wp_mission_emit = Some(snap.to_json());
                }
                tel.nav.waypoint_mission = Some(snap);
            }
        }

        // Sync checkpoint outside telemetry write lock and off the subscriber thread so
        // 4 Hz WaypointMissionStatus ticks never block telemetry ingestion on fsync.
        if let Some(snap) = wp_checkpoint_sync {
            state.sync_waypoint_checkpoint_from_snapshot_async(&snap);
        }

        if hw_estop_latched {
            state.yunzhuo.notify_wake();
            state.runtime_logs.record(
                "Hardware damping latched E-stop",
                "warn",
                "safety",
                "driver reported hardware damping",
                "driver_hw_estop",
            );
            let safety = state.safety_json();
            state.emit_event("safety", safety.clone());
            state.emit_event("estop", safety);
        }
        if let Some((task_id, request_id, lifecycle, reason)) = nav_task_sync {
            state.sync_nav_task_from_nav_state(&task_id, &request_id, lifecycle, &reason);
        }
        if need_reconcile {
            state.mode_controller.reconcile_observed_mode(&state);
        }
        if let Some(payload) = nav_status_emit {
            state.emit_event("navigation_status", payload);
        }
        for payload in explore_event_emits {
            state.emit_event("exploration_run_event", payload);
        }
        if let Some(v) = slam_status_upd {
            if last_slam_diag_emit.is_none_or(|t| t.elapsed() >= Duration::from_millis(500)) {
                state.emit_event("slam_diag", v);
                last_slam_diag_emit = Some(Instant::now());
            }
        }
        if let Some(payload) = global_path_emit {
            state.emit_event("global_path", payload);
        }
        if let Some(payload) = local_path_emit {
            state.emit_event("local_path", payload);
        }
        if let Some((stamp_s, payload)) = joint_state_emit {
            state.emit_event("joint_state", payload);
            last_joint_emit = Some(Instant::now());
            last_joint_stamp_s = stamp_s;
        }
        if let Some(payload) = wp_mission_emit {
            state.emit_event("waypoint_mission", payload);
        }

        if let Some(sub) = &kf_chunk_sub {
            for _ in 0..64 {
                let Some(sample) = sub.take() else { break };
                any_msg = true;
                let _ = state.ingest_keyframe_chunk(bytes::Bytes::copy_from_slice(&sample.as_bytes()));
            }
        }
        if let Some(sub) = &pose_table_sub {
            if let Some((sample, _)) = sub.take_latest() {
                any_msg = true;
                let _ = state
                    .ingest_pose_graph_table(bytes::Bytes::copy_from_slice(&sample.as_bytes()));
            }
        }

        if let Some(sub) = &cum_map_cloud_sub {
            if let Ok(Some((cloud, _, _))) = sub.take_latest() {
                any_msg = true;
                extract_pointcloud2_xyz_into(&cloud, &mut scratch_pts);
                if !scratch_pts.is_empty() {
                    let fid = if cloud.header.frame_id.is_empty() {
                        "map"
                    } else {
                        &cloud.header.frame_id
                    };
                    let (src_epoch, jump_seq, opts) = {
                        let tel = state.telemetry.read();
                        let diag = &tel.localization.diag_fields;
                        (
                            diag.get("source_epoch")
                                .and_then(Value::as_u64)
                                .unwrap_or(0),
                            diag.get("map_frame_jump_sequence")
                                .and_then(Value::as_u64)
                                .unwrap_or(0),
                            diag.get("global_mapping")
                                .and_then(|g| g.get("optimizations"))
                                .and_then(Value::as_u64)
                                .unwrap_or(0),
                        )
                    };
                    let bump_epoch = last_cum_map_cloud_at.is_some()
                        && (src_epoch != last_cum_source_epoch
                            || jump_seq != last_cum_jump_seq
                            || opts != last_cum_optimizations);
                    let _ = state.replace_map_cloud_atomic(fid, &scratch_pts, bump_epoch);
                    last_cum_map_cloud_at = Some(Instant::now());
                    last_cum_source_epoch = src_epoch;
                    last_cum_jump_seq = jump_seq;
                    last_cum_optimizations = opts;
                }
            }
        }

        // Authoritative loop-repaired cumulative snapshots own stream 1 while fresh;
        // suppress incremental MAP_CLOUD/REGISTERED_CLOUD merges so pre-jump ghosts never reappear.
        let cum_map_fresh =
            last_cum_map_cloud_at.is_some_and(|t| t.elapsed() < Duration::from_secs(3));

        if let Some(sub) = &map_cloud_sub {
            if let Ok(Some((cloud, _, _))) = sub.take_latest() {
                any_msg = true;
                if !cum_map_fresh {
                    extract_pointcloud2_xyz_into(&cloud, &mut scratch_pts);
                    if !scratch_pts.is_empty() {
                        let fid = if cloud.header.frame_id.is_empty() {
                            "map"
                        } else {
                            &cloud.header.frame_id
                        };
                        let _ = state.ingest_points_lazy(1, fid, &scratch_pts, false);
                        last_map_cloud_at = Some(Instant::now());
                    }
                }
            }
        }

        if let Some(sub) = &reg_cloud_sub {
            let map_cloud_stale =
                last_map_cloud_at.is_none_or(|t| t.elapsed() >= Duration::from_secs(2));
            let throttle_ok =
                last_reg_cloud_at.is_none_or(|t| t.elapsed() >= Duration::from_millis(500));
            if !cum_map_fresh && map_cloud_stale && throttle_ok {
                if let Ok(Some((cloud, _, _))) = sub.take_latest() {
                    any_msg = true;
                    extract_pointcloud2_xyz_into(&cloud, &mut scratch_pts);
                    if !scratch_pts.is_empty() {
                        let fid = if cloud.header.frame_id.is_empty() {
                            "map"
                        } else {
                            &cloud.header.frame_id
                        };
                        let _ = state.ingest_points_lazy(1, fid, &scratch_pts, false);
                        last_reg_cloud_at = Some(Instant::now());
                    }
                }
            }
        }

        if let Some(sub) = &cam_info_sub {
            if let Ok(Some((info, _, _))) = sub.take_latest() {
                if info.width > 0 && info.height > 0 && info.k[0] > 1.0 && info.k[4] > 1.0 {
                    let mut dist = [0.0; 5];
                    for (dst, src) in dist.iter_mut().zip(info.d.iter().copied()) {
                        if src.is_finite() {
                            *dst = src;
                        }
                    }
                    latest_cam_intr = Some(lingtu_follow_core::CameraIntrinsics {
                        width: info.width,
                        height: info.height,
                        fx: info.k[0],
                        fy: info.k[4],
                        cx: info.k[2],
                        cy: info.k[5],
                        depth_scale: if info.depth_scale.is_finite() && info.depth_scale > 0.0 {
                            info.depth_scale
                        } else {
                            0.001
                        },
                        dist,
                    });
                }
            }
        }

        if let Some(sub) = &cam_depth_sub {
            if let Ok(Some((img, _, _))) = sub.take_latest() {
                any_msg = true;
                let depth_scale = latest_cam_intr
                    .as_ref()
                    .map(|k| k.depth_scale)
                    .unwrap_or(0.001);
                if let Some(buf) = lingtu_follow_core::decode_depth_image(
                    img.width,
                    img.height,
                    img.step,
                    &img.encoding,
                    img.is_bigendian,
                    &img.data,
                    unix_now_s(),
                    depth_scale,
                    [0.25, 8.0],
                ) {
                    *state.latest_depth.lock() = Some((Arc::new(buf), latest_cam_intr.clone()));
                }
            }
        }

        if let Some(sub) = &cam_color_sub {
            if let Ok(Some((img, _, _))) = sub.take_latest() {
                any_msg = true;
                if let Some(encoded) = decode_zenoh_color_image(&img) {
                    let frame_bytes = Bytes::from(encoded);
                    {
                        let mut tel = state.telemetry.write();
                        tel.camera.latest_jpeg = Some(frame_bytes.clone());
                        tel.camera.width = img.width;
                        tel.camera.height = img.height;
                        tel.camera.updated_at = Some(Instant::now());
                    }
                    if state.camera_tx.receiver_count() > 0 {
                        let _ = state.camera_tx.send(frame_bytes);
                    }
                }
            }
        }

        // Zero-API-cost patrol keyframe indexing: record pose-anchored visual keyframes
        // automatically as the robot drives (>= 2.5 m or >= 50 deg) when cloud_agent is active.
        if state.cloud_agent.is_some()
            && last_patrol_kf_check.is_none_or(|t| t.elapsed() >= Duration::from_secs(1))
        {
            last_patrol_kf_check = Some(Instant::now());
            let kf_input = {
                let tel = state.telemetry.read();
                let odom_fresh = tel.odom.is_fresh(Duration::from_secs(2));
                let cam_fresh = tel
                    .camera
                    .updated_at
                    .is_some_and(|t| t.elapsed() <= Duration::from_secs(2));
                if odom_fresh && cam_fresh {
                    tel.camera.latest_jpeg.as_ref().map(|bytes| {
                        let (rx, ry, rz, ryaw, _, _) = GatewayState::resolved_odom_pose(&tel);
                        ([rx, ry, rz, ryaw], bytes.clone())
                    })
                } else {
                    None
                }
            };
            if let Some((pose, img_bytes)) = kf_input {
                let map_id = crate::routes::maps::read_active_map_file(&state.config.maps_dir)
                    .unwrap_or_else(|| "live".to_owned());
                let _ = state.spatial_memory.record_patrol_keyframe(
                    &map_id,
                    pose,
                    &img_bytes,
                    2.5,
                    0.87,
                );
            }
        }

        let has_cloud_viewers = state.cloud_tx.receiver_count() > 0;
        if has_cloud_viewers {
            map_obs_idle_since = None;
            if map_obs_sub.is_none() {
                map_obs_sub = session
                    .declare_typed_subscriber::<msg::MapObservation>(
                        topics::MAP_OBSERVATION.wire_key,
                        topics::MAP_OBSERVATION.qos,
                    )
                    .ok();
            }
            if let Some(sub) = &map_obs_sub {
                if let Ok(Some((obs, _, _))) = sub.take_latest() {
                    any_msg = true;
                    if let Some(fid) =
                        extract_map_observation_scan_xyz_into(&obs, &mut scratch_flat, &mut scratch_pts)
                    {
                        let _ = state.ingest_points_lazy(2, fid, &scratch_pts, true);
                    }
                }
            }
        } else if map_obs_sub.is_some() {
            let idle_start = *map_obs_idle_since.get_or_insert_with(Instant::now);
            if idle_start.elapsed() >= MAP_OBS_IDLE_GRACE {
                map_obs_sub = None;
                map_obs_idle_since = None;
                state.cloud.lock().latest_scan_frame = None;
            }
        }

        if let Some(sub) = &insp_evt_sub {
            while let Ok(Some((evt, _))) = sub.take() {
                any_msg = true;
                apply_inspection_task_event(&state, &evt);
                dirty = true;
            }
        }

        if dirty && last_sse_emit.elapsed() >= Duration::from_millis(100) {
            if state.event_tx.receiver_count() > 0 {
                state.emit_event("snapshot", state.snapshot_json());
            }
            last_sse_emit = Instant::now();
        }

        if any_msg {
            idle_sleep_ms = 3;
        } else {
            idle_sleep_ms = (idle_sleep_ms + 3).min(20);
        }
        thread::sleep(Duration::from_millis(idle_sleep_ms));
    }
}

/// Applies an incoming `InspectionTaskEvent` to live telemetry, persists it to the task
/// journal with `(boot_id, event_sequence)` deduplication, and emits the SSE update.
pub fn apply_inspection_task_event(state: &GatewayState, evt: &msg::InspectionTaskEvent) -> bool {
    {
        let mut tel = state.telemetry.write();
        tel.inspection.state = evt.state;
        tel.inspection.task_id = evt.task_id.clone();
        tel.inspection.route_id = evt.route_id.clone();
        tel.inspection.route_revision = evt.route_revision;
        tel.inspection.point_index = evt.point_index;
        tel.inspection.point_count = evt.point_count;
        tel.inspection.loop_index = evt.loop_index;
        tel.inspection.retry_count = evt.retry_count;
        tel.inspection.action = evt.action.clone();
        tel.inspection.evidence_id = evt.evidence_id.clone();
        tel.inspection.reason = evt.reason.clone();
        tel.inspection.updated_at = Some(Instant::now());
    }
    let persisted = match crate::routes::inspection::persist_inspection_task_event(
        &state.config.inspection_dir,
        evt,
    ) {
        Ok(changed) => changed,
        Err(err) => {
            tracing::warn!(task_id = %evt.task_id, error = %err, "failed to persist inspection task event");
            false
        }
    };
    state.emit_event(
        "inspection_task_event",
        json!({
            "boot_id": evt.boot_id,
            "event_sequence": evt.event_sequence,
            "kind": evt.kind,
            "task_id": evt.task_id,
            "route_id": evt.route_id,
            "route_revision": evt.route_revision,
            "state": evt.state,
            "point_index": evt.point_index,
            "point_count": evt.point_count,
            "loop_index": evt.loop_index,
            "retry_count": evt.retry_count,
            "action": evt.action,
            "evidence_id": evt.evidence_id,
            "reason": evt.reason,
            "ts": unix_now_s(),
        }),
    );
    persisted
}

/// Applies one `DriverControlState` sample into gateway live telemetry.
/// Returns `true` when hardware damping / hardware E-stop newly latches `estop_latched`.
pub fn apply_driver_state_to_telemetry(
    tel: &mut crate::state::LiveTelemetry,
    drv: msg::DriverControlState,
    now: Instant,
) -> bool {
    let hw_estop = drv.connected && drv.hw_estop_active;

    tel.safety.driver_connected = drv.connected;
    tel.safety.driver_ready = drv.ready;
    tel.safety.driver_lease_valid = drv.lease_valid;
    tel.safety.motors_enabled = drv.motors_enabled;
    tel.safety.critical_fault = drv.critical_fault;
    tel.safety.zero_output = drv.zero_output;
    if !drv.fsm.is_empty() {
        tel.safety.fsm = drv.fsm;
    }
    if !drv.owner.is_empty() {
        tel.safety.driver_owner = drv.owner;
    }
    tel.safety.driver_reason = drv.reason.clone();
    if !drv.active_profile.is_empty() {
        tel.safety.active_profile = drv.active_profile;
    }
    tel.safety.max_motor_temp_c = (drv.motor_temp_valid && drv.max_motor_temp_c.is_finite())
        .then_some(drv.max_motor_temp_c);
    tel.safety.battery_voltage_v =
        (drv.battery_valid && drv.battery_voltage_v.is_finite() && drv.battery_voltage_v > 0.0)
            .then_some(drv.battery_voltage_v);
    tel.safety.battery_soc_pct = (drv.battery_valid && drv.battery_soc_pct.is_finite())
        .then_some(drv.battery_soc_pct);
    tel.safety.roll_deg =
        (drv.imu_valid && drv.roll_deg.is_finite()).then_some(drv.roll_deg);
    tel.safety.pitch_deg =
        (drv.imu_valid && drv.pitch_deg.is_finite()).then_some(drv.pitch_deg);
    tel.safety.body_height_m =
        (drv.body_height_valid && drv.body_height_m.is_finite() && drv.body_height_m > 0.0)
            .then_some(drv.body_height_m);
    tel.safety.body_height_active = drv.connected && drv.body_height_active;
    tel.safety.hw_estop_active = hw_estop;
    tel.safety.fault_recoverable = drv.fault_recoverable;
    tel.safety.updated_at = Some(now);

    if hw_estop && !tel.safety.estop_latched {
        tel.safety.estop_latched = true;
        tel.safety.estop_reason = if drv.reason.is_empty() {
            "hardware_damping".to_owned()
        } else {
            format!("hardware_damping:{}", drv.reason)
        };
        tel.safety.estop_source = "driver_hw_estop".to_owned();
        tel.safety.zero_output = true;
        tel.teleop.authority_epoch = tel.teleop.authority_epoch.wrapping_add(1);
        return true;
    } else if !hw_estop
        && drv.connected
        && tel.safety.estop_latched
        && tel.safety.estop_source == "driver_hw_estop"
    {
        // Clear as soon as hardware E-stop drops so operator can immediately command Stand.
        tel.safety.estop_latched = false;
        tel.safety.estop_reason.clear();
        tel.safety.estop_source.clear();
        tel.teleop.authority_epoch = tel.teleop.authority_epoch.wrapping_add(1);
    }
    false
}

fn decode_zenoh_color_image(img: &msg::Image) -> Option<Vec<u8>> {
    if img.data.is_empty() {
        return None;
    }
    let enc = img.encoding.trim().to_ascii_lowercase();
    match enc.as_str() {
        "jpeg" | "jpg" | "image/jpeg" | "png" | "image/png" => Some(img.data.clone()),
        "rgb8" | "bgr8" | "nv12" => {
            encode_raw_pixels_png(img.width, img.height, img.step, &enc, &img.data)
        }
        _ => None,
    }
}

fn encode_raw_frame_png(frame: &ColorFrame) -> Option<Vec<u8>> {
    encode_raw_pixels_png(
        frame.width,
        frame.height,
        frame.stride,
        &frame.encoding,
        &frame.payload,
    )
}

fn encode_raw_pixels_png(
    width: u32,
    height: u32,
    stride_in: u32,
    encoding: &str,
    payload: &[u8],
) -> Option<Vec<u8>> {
    let w = width as usize;
    let h = height as usize;
    if w == 0 || h == 0 || w > 4096 || h > 4096 {
        return None;
    }
    let enc = encoding.to_ascii_lowercase();
    let row_bytes = w.checked_mul(3)?;
    let raw_len = (row_bytes.checked_add(1)?).checked_mul(h)?;
    let mut raw = Vec::with_capacity(raw_len);
    match enc.as_str() {
        "rgb8" | "bgr8" => {
            let stride = (stride_in as usize).max(row_bytes);
            if payload.len() < stride.checked_mul(h)? {
                return None;
            }
            let swap = enc == "bgr8";
            for y in 0..h {
                raw.push(0); // PNG filter type None
                let row = &payload[y * stride..y * stride + row_bytes];
                if !swap {
                    raw.extend_from_slice(row);
                } else {
                    for px in row.chunks_exact(3) {
                        raw.push(px[2]);
                        raw.push(px[1]);
                        raw.push(px[0]);
                    }
                }
            }
        }
        "nv12" => {
            if w % 2 != 0 || h % 2 != 0 {
                return None;
            }
            let stride = (stride_in as usize).max(w);
            let uv_offset = stride.checked_mul(h)?;
            let expected = uv_offset.checked_add(stride.checked_mul(h / 2)?)?;
            if payload.len() < expected {
                return None;
            }
            for y in 0..h {
                raw.push(0);
                let y_row = y * stride;
                let uv_row = uv_offset + (y / 2) * stride;
                for x in 0..w {
                    let yv = i32::from(payload[y_row + x]);
                    let uv_idx = uv_row + (x & !1);
                    let u = i32::from(payload[uv_idx]) - 128;
                    let v = i32::from(payload[uv_idx + 1]) - 128;
                    let c = (yv - 16).max(0) * 298;
                    let r = ((c + 409 * v + 128) >> 8).clamp(0, 255) as u8;
                    let g = ((c - 100 * u - 208 * v + 128) >> 8).clamp(0, 255) as u8;
                    let b = ((c + 516 * u + 128) >> 8).clamp(0, 255) as u8;
                    raw.push(r);
                    raw.push(g);
                    raw.push(b);
                }
            }
        }
        _ => return None,
    }

    Some(crate::png::encode_scanlines(
        width,
        height,
        crate::png::COLOR_RGB,
        &raw,
    ))
}
