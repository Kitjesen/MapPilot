//! Direct Zenoh + NavClient + Camera SHM runtime bridge and deterministic offline mock backend.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime};

use lingtu_camera_rt::shm::{unix_time_ns, ColorFrame, ColorReader};
use lingtu_nav_client::client::{
    make_request_id, now_header, now_unix_ns, quat_from_yaw, yaw_from_quat, NavClient,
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
    CommandOutcome, GatewayState, GoalDispatch, ImuSample, LiveTelemetry, MapActivationOp,
    PlanPreviewOutcome, RuntimeBackend, SlamRelocOutcome, DEFAULT_FRESHNESS_SECS,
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
    velocities: Vec<RecordedVelocity>,
    operator_controls: Vec<(String, i32, String)>,
    explore_commands: Vec<(i32, String, String, String, String)>,
    directed_targets: Vec<Option<(f64, f64, f64)>>,
    inspection_commands: Vec<(i32, String, String)>,
    slam_actions: Vec<(String, String)>,
    map_activations: Vec<(MapActivationOp, String)>,
    active_save_job: Option<String>,
    active_recording: Option<String>,
    fail_slam_action: Option<String>,
    fail_explore_action: Option<i32>,
    fail_nav_configure: bool,
    fail_stop: bool,
    stop_confirmed: bool,
    operator_claim_rejection: Option<String>,
    camera_jpeg: Option<(Vec<u8>, u32, u32)>,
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
        self.inner.lock().camera_jpeg = Some((jpeg, width, height));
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

    pub fn recorded_inspection_commands(&self) -> Vec<(i32, String, String)> {
        self.inner.lock().inspection_commands.clone()
    }

    pub fn recorded_explore_commands(&self) -> Vec<(i32, String, String, String, String)> {
        self.inner.lock().explore_commands.clone()
    }

    pub fn recorded_nav_commands(&self) -> Vec<(i32, String)> {
        self.inner.lock().nav_commands.clone()
    }

    pub fn recorded_slam_actions(&self) -> Vec<(String, String)> {
        self.inner.lock().slam_actions.clone()
    }

    pub fn recorded_map_activations(&self) -> Vec<(MapActivationOp, String)> {
        self.inner.lock().map_activations.clone()
    }

    pub fn recorded_goals(&self) -> Vec<GoalDispatch> {
        self.inner.lock().goals.clone()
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
        Ok(CommandOutcome {
            accepted: true,
            request_id: make_request_id("mock-goal"),
            task_id: req.task_id.clone(),
            reason: "accepted (offline mock)".to_owned(),
        })
    }

    fn send_nav_simple(
        &self,
        kind: i32,
        task_id: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        let mut guard = self.inner.lock();
        guard.nav_commands.push((kind, reason.to_owned()));
        if kind == enums::NavigationCommandKind::STOP && guard.fail_stop {
            return Ok(CommandOutcome {
                accepted: false,
                request_id: make_request_id("mock-nav"),
                task_id: task_id.to_owned(),
                reason: "injected STOP rejection".to_owned(),
            });
        }
        if matches!(
            kind,
            enums::NavigationCommandKind::PAUSE_TASK
                | enums::NavigationCommandKind::RESUME_TASK
                | enums::NavigationCommandKind::TASK_CANCEL
        ) && !task_id.is_empty()
            && guard.active_goal_task_id.as_deref() != Some(task_id)
        {
            let rej = if guard.active_goal_task_id.is_some() {
                "task_id_mismatch"
            } else {
                "no_active_goal"
            };
            return Ok(CommandOutcome {
                accepted: false,
                request_id: make_request_id("mock-nav"),
                task_id: task_id.to_owned(),
                reason: rej.to_owned(),
            });
        }
        if matches!(
            kind,
            enums::NavigationCommandKind::STOP | enums::NavigationCommandKind::ESTOP
        ) || (kind == enums::NavigationCommandKind::TASK_CANCEL
            && (task_id.is_empty() || guard.active_goal_task_id.as_deref() == Some(task_id)))
        {
            guard.active_goal_task_id = None;
        }
        Ok(CommandOutcome {
            accepted: true,
            request_id: make_request_id("mock-nav"),
            task_id: task_id.to_owned(),
            reason: "accepted (offline mock)".to_owned(),
        })
    }

    fn configure_nav_mode(
        &self,
        control_mode: i32,
        teleop_local_planner: bool,
        map_id: &str,
        map_path: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        let mut guard = self.inner.lock();
        guard.nav_commands.push((
            enums::NavigationCommandKind::CONFIGURE_MODE,
            format!(
                "mode={control_mode}:avoid={teleop_local_planner}:map={map_id}:path={map_path}:{reason}"
            ),
        ));
        if guard.fail_nav_configure && !reason.starts_with("mode_switch_fallback") {
            return Ok(CommandOutcome {
                accepted: false,
                request_id: make_request_id("mock-cfg"),
                task_id: String::new(),
                reason: "injected navd configure failure".to_owned(),
            });
        }
        Ok(CommandOutcome {
            accepted: true,
            request_id: make_request_id("mock-cfg"),
            task_id: String::new(),
            reason: "configured (offline mock)".to_owned(),
        })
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
        if !task_id.is_empty() && guard.active_goal_task_id.as_deref() != Some(task_id) {
            let rej = if guard.active_goal_task_id.is_some() {
                "task_id_mismatch"
            } else {
                "no_active_goal"
            };
            return Ok(CommandOutcome {
                accepted: false,
                request_id: make_request_id("mock-spd"),
                task_id: task_id.to_owned(),
                reason: rej.to_owned(),
            });
        }
        guard.nav_commands.push((
            enums::NavigationCommandKind::TASK_SPEED_LIMIT,
            format!("task={task_id}:speed={max_speed_mps}:{reason}"),
        ));
        Ok(CommandOutcome {
            accepted: true,
            request_id: make_request_id("mock-spd"),
            task_id: task_id.to_owned(),
            reason: "accepted (offline mock)".to_owned(),
        })
    }

    fn switch_profile(&self, profile: &str, reason: &str) -> Result<CommandOutcome, String> {
        self.inner.lock().nav_commands.push((
            enums::NavigationCommandKind::SWITCH_PROFILE,
            format!("profile={profile}:{reason}"),
        ));
        Ok(CommandOutcome {
            accepted: true,
            request_id: make_request_id("mock-prof"),
            task_id: String::new(),
            reason: "accepted (offline mock)".to_owned(),
        })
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
                return Ok(CommandOutcome {
                    accepted: false,
                    request_id: make_request_id("mock-op"),
                    task_id: String::new(),
                    reason: rej,
                });
            }
        }
        Ok(CommandOutcome {
            accepted: true,
            request_id: make_request_id("mock-op"),
            task_id: String::new(),
            reason: "accepted (offline mock)".to_owned(),
        })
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
        if guard.fail_explore_action == Some(kind) {
            return Ok(CommandOutcome {
                accepted: false,
                request_id: make_request_id("mock-exp"),
                task_id: exploration_run_id.to_owned(),
                reason: "injected explore failure".to_owned(),
            });
        }
        Ok(CommandOutcome {
            accepted: true,
            request_id: make_request_id("mock-exp"),
            task_id: exploration_run_id.to_owned(),
            reason: "accepted (offline mock)".to_owned(),
        })
    }

    fn send_slam_relocalization(
        &self,
        action: &str,
        map_path: &str,
        _initial_pose: Option<[f64; 4]>,
        _timeout_s: f64,
    ) -> Result<SlamRelocOutcome, String> {
        let mut guard = self.inner.lock();
        guard
            .slam_actions
            .push((action.to_owned(), map_path.to_owned()));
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

    fn mapd_query(&self, _request: Value) -> Result<Option<Value>, String> {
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
        Ok(CommandOutcome {
            accepted: true,
            request_id: make_request_id("mock-map"),
            task_id: String::new(),
            reason: "accepted (offline mock)".to_owned(),
        })
    }

    fn clear_cloud(&self) -> Result<(), String> {
        Ok(())
    }

    fn read_camera_jpeg(&self) -> Option<(Vec<u8>, u32, u32)> {
        self.inner.lock().camera_jpeg.clone()
    }

    fn active_save_map_job(&self) -> Option<String> {
        self.inner.lock().active_save_job.clone()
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
            planner: "octoplanner3d_mock".to_owned(),
            start: [0.0, 0.0, 0.0],
            goal: [x, y, z],
            path: vec![[0.0, 0.0, 0.0], [x * 0.5, y * 0.5, z * 0.5], [x, y, z]],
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
        if guard.fail_explore_action == Some(kind) {
            return Ok(CommandOutcome {
                accepted: false,
                request_id: make_request_id("mock-dir"),
                task_id: exploration_run_id.to_owned(),
                reason: "injected directed explore failure".to_owned(),
            });
        }
        guard.directed_targets.push(target);
        Ok(CommandOutcome {
            accepted: true,
            request_id: make_request_id("mock-dir"),
            task_id: exploration_run_id.to_owned(),
            reason: "accepted (offline mock)".to_owned(),
        })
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
        ) && !task_id.is_empty()
            && guard.active_inspection_task_id.as_deref() != Some(task_id)
        {
            let rej = if guard.active_inspection_task_id.is_some() {
                "task_id_mismatch"
            } else {
                "inspection_not_active"
            };
            return Ok(CommandOutcome {
                accepted: false,
                request_id: make_request_id("mock-insp"),
                task_id: task_id.to_owned(),
                reason: rej.to_owned(),
            });
        }
        guard.inspection_commands.push((
            kind,
            task_id.to_owned(),
            route_id.to_owned(),
        ));
        if kind == enums::InspectionCommandKind::START {
            guard.active_inspection_task_id = Some(task_id.to_owned());
        } else if kind == enums::InspectionCommandKind::CANCEL
            && (task_id.is_empty()
                || guard.active_inspection_task_id.as_deref() == Some(task_id))
        {
            guard.active_inspection_task_id = None;
        }
        Ok(CommandOutcome {
            accepted: true,
            request_id: make_request_id("mock-insp"),
            task_id: task_id.to_owned(),
            reason: "accepted (offline mock)".to_owned(),
        })
    }
}

/// Live Zenoh + NavClient + Camera SHM backend with persistent high-rate operator publishers.
pub struct ZenohRuntimeBackend {
    session: BusSession,
    nav: NavClient,
    op_ctrl_pub: TypedPublisher<msg::OperatorMotionControl>,
    op_ack_sub: Mutex<TypedSubscriber<msg::OperatorMotionAck>>,
    op_sample_pub: TypedPublisher<msg::OperatorMotionSample>,
    camera_shm_name: String,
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
        let session = BusSession::open(domain_id as i32, None)?;
        let nav = NavClient::open(domain_id, "lingtu_gateway")?;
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
        Ok(Arc::new(Self {
            session,
            nav,
            op_ctrl_pub,
            op_ack_sub: Mutex::new(op_ack_sub),
            op_sample_pub,
            camera_shm_name,
            recording_root,
            nav_status_file: nav_status_file(),
            stop: Arc::new(AtomicBool::new(false)),
            worker: Mutex::new(None),
        }))
    }

    /// Starts background telemetry & point-cloud subscription loop updating `state`.
    pub fn start_subscriptions(self: &Arc<Self>, state: Arc<GatewayState>) {
        let stop = Arc::clone(&self.stop);
        let domain_id = self.session.domain_id();
        let handle = thread::Builder::new()
            .name("gateway-zenoh-sub".to_owned())
            .spawn(move || {
                run_subscription_loop(domain_id, stop, state);
            })
            .ok();
        *self.worker.lock() = handle;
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
        let ack = self.nav.send_goal_with_options(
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
        )?;
        Ok(CommandOutcome {
            accepted: ack.accepted,
            request_id: ack.request_id,
            task_id: ack.task_id,
            reason: ack.reason,
        })
    }

    fn send_nav_simple(
        &self,
        kind: i32,
        task_id: &str,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        let ack = self
            .nav
            .send_simple(kind, task_id, reason, "", Duration::from_secs(4))?;
        Ok(CommandOutcome {
            accepted: ack.accepted,
            request_id: ack.request_id,
            task_id: ack.task_id,
            reason: ack.reason,
        })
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
        control_mode: i32,
        teleop_local_planner: bool,
        map_id: &str,
        map_path: &str,
        map_content_epoch: i64,
        reason: &str,
    ) -> Result<CommandOutcome, String> {
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::CONFIGURE_MODE;
        req.control_mode = control_mode;
        req.teleop_local_planner = teleop_local_planner;
        req.map_id = map_id.to_owned();
        req.map_path = map_path.to_owned();
        req.map_content_epoch = map_content_epoch;
        req.reason = reason.to_owned();
        let ack = self.nav.send_nav_command(req, Duration::from_secs(5))?;
        Ok(CommandOutcome {
            accepted: ack.accepted,
            request_id: ack.request_id,
            task_id: ack.task_id,
            reason: ack.reason,
        })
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
        let ack = self.nav.send_nav_command(req, Duration::from_secs(3))?;
        Ok(CommandOutcome {
            accepted: ack.accepted,
            request_id: ack.request_id,
            task_id: ack.task_id,
            reason: ack.reason,
        })
    }

    fn switch_profile(&self, profile: &str, reason: &str) -> Result<CommandOutcome, String> {
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::SWITCH_PROFILE;
        req.profile_name = profile.to_owned();
        req.reason = reason.to_owned();
        let ack = self.nav.send_nav_command(req, Duration::from_secs(4))?;
        Ok(CommandOutcome {
            accepted: ack.accepted,
            request_id: ack.request_id,
            task_id: ack.task_id,
            reason: ack.reason,
        })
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
        let ack = self.nav.send_explore_command(req, Duration::from_secs(4))?;
        Ok(CommandOutcome {
            accepted: ack.accepted,
            request_id: ack.request_id,
            task_id: ack.exploration_run_id,
            reason: ack.reason,
        })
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

        let pub_ = self
            .session
            .declare_typed_publisher::<msg::RelocalizationRequest>(
                topics::SLAM_RELOCALIZATION_REQUEST.wire_key,
                topics::SLAM_RELOCALIZATION_REQUEST.qos,
            )?;
        let sub = self
            .session
            .declare_typed_subscriber::<msg::RelocalizationResponse>(
                topics::SLAM_RELOCALIZATION_RESPONSE.wire_key,
                topics::SLAM_RELOCALIZATION_RESPONSE.qos,
            )?;

        let deadline = Instant::now() + Duration::from_secs_f64(timeout_s.clamp(0.5, 120.0));
        let mut next_pub = Instant::now();
        while Instant::now() < deadline {
            if Instant::now() >= next_pub {
                pub_.publish(&req)?;
                next_pub = Instant::now() + Duration::from_millis(150);
            }
            if let Some((resp, _)) = sub.wait_take(Duration::from_millis(30))? {
                if resp.request_id == request_id {
                    return Ok(SlamRelocOutcome {
                        success: resp.success,
                        action: resp.action,
                        state: resp.state,
                        message: resp.message,
                        quality: resp.quality,
                        map_loaded: resp.map_loaded,
                        track_against_map_supported: resp.track_against_map_supported,
                        track_against_map_enabled: resp.track_against_map_enabled,
                    });
                }
            }
        }
        Err(format!("slamd relocalization '{action}' timed out"))
    }

    fn mapd_query(&self, request: Value) -> Result<Option<Value>, String> {
        let payload = serde_json::to_vec(&request).map_err(|e| e.to_string())?;
        let Some(reply) = self.session.get("rt/maps/query", &payload, 3000)? else {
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
            MapActivationOp::Verify => "stage",
        };
        let req = json!({
            "action": "activate_map",
            "operation": op_str,
            "map_id": map_id,
            "caller": "lingtu_gateway",
            "reason": reason,
        });
        let reply = self
            .mapd_query(req)?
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
        let mut reader = ColorReader::new(&self.camera_shm_name).ok()?;
        let mut frame = ColorFrame::default();
        let max_age_ns = 3_000_000_000u64;
        if reader
            .read_latest(&mut frame, unix_time_ns(), max_age_ns)
            .ok()?
        {
            if frame.encoding.eq_ignore_ascii_case("jpeg")
                || frame.encoding.eq_ignore_ascii_case("mjpeg")
                || frame.payload.starts_with(&[0xFF, 0xD8])
            {
                return Some((frame.payload, frame.width, frame.height));
            }
            if let Some(png) = encode_raw_frame_png(&frame) {
                return Some((png, frame.width, frame.height));
            }
        }
        None
    }

    fn active_save_map_job(&self) -> Option<String> {
        let reply = self
            .mapd_query(json!({"action": "list_save_map_jobs"}))
            .ok()
            .flatten()?;
        extract_active_save_map_job(&reply)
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
        let pub_ = self.session.declare_typed_publisher::<msg::PlanRequest>(
            topics::PLAN_REQUEST.wire_key,
            topics::PLAN_REQUEST.qos,
        )?;
        let sub = self.session.declare_typed_subscriber::<msg::PlanResult>(
            topics::PLAN_RESULT.wire_key,
            topics::PLAN_RESULT.qos,
        )?;

        let deadline = Instant::now() + Duration::from_secs_f64(timeout_s.clamp(0.5, 15.0));
        let mut next_pub = Instant::now();
        while Instant::now() < deadline {
            if Instant::now() >= next_pub {
                pub_.publish(&req)?;
                next_pub = Instant::now() + Duration::from_millis(150);
            }
            if let Some((res, _)) = sub.wait_take(Duration::from_millis(30))? {
                if res.request_id == request_id {
                    return Ok(PlanPreviewOutcome {
                        feasible: res.feasible,
                        start_valid: res.start_valid,
                        reason: res.reason,
                        elapsed_ms: res.elapsed_ms,
                        planner: res.planner,
                        start: [res.start.x, res.start.y, res.start.z],
                        goal: [res.goal.x, res.goal.y, res.goal.z],
                        path: res.path.into_iter().map(|p| [p.x, p.y, p.z]).collect(),
                    });
                }
            }
        }
        Err("navd plan preview timed out".to_owned())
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
        let ack = self.nav.send_explore_command(req, Duration::from_secs(4))?;
        Ok(CommandOutcome {
            accepted: ack.accepted,
            request_id: ack.request_id,
            task_id: ack.exploration_run_id,
            reason: ack.reason,
        })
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
        let pub_ = self
            .session
            .declare_typed_publisher::<msg::InspectionTaskRequest>(
                topics::INSPECTION_TASK_REQUEST.wire_key,
                topics::INSPECTION_TASK_REQUEST.qos,
            )?;
        let sub = self
            .session
            .declare_typed_subscriber::<msg::InspectionTaskAck>(
                topics::INSPECTION_TASK_ACK.wire_key,
                topics::INSPECTION_TASK_ACK.qos,
            )?;

        let deadline = Instant::now() + Duration::from_secs(4);
        let mut next_pub = Instant::now();
        while Instant::now() < deadline {
            if Instant::now() >= next_pub {
                pub_.publish(&req)?;
                next_pub = Instant::now() + Duration::from_millis(120);
            }
            if let Some((ack, _)) = sub.wait_take(Duration::from_millis(25))? {
                if ack.request_id == request_id {
                    return Ok(CommandOutcome {
                        accepted: ack.accepted,
                        request_id: ack.request_id,
                        task_id: ack.task_id,
                        reason: ack.reason,
                    });
                }
            }
        }
        Err("inspection task command timed out".to_owned())
    }

    fn shutdown(&self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(handle) = self.worker.lock().take() {
            let _ = handle.join();
        }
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

pub fn nav_status_file() -> PathBuf {
    let configured = std::env::var("LINGTU_NAV_STATUS_FILE").unwrap_or_default();
    if !configured.trim().is_empty() {
        return PathBuf::from(configured.trim());
    }
    if std::env::var("LINGTU_ENV").as_deref() == Ok("sim") {
        let root = std::env::var("LINGTU_SESSION_ROOT").unwrap_or_default();
        if !root.trim().is_empty() {
            return Path::new(root.trim()).join("nav.status.json");
        }
    }
    PathBuf::from("/dev/shm/lingtu/nav_endpoint_status.json")
}

pub fn traversability_status_file() -> PathBuf {
    let configured = std::env::var("LINGTU_TRAVERSABILITY_STATUS_FILE").unwrap_or_default();
    if !configured.trim().is_empty() {
        return PathBuf::from(configured.trim());
    }
    if std::env::var("LINGTU_ENV").as_deref() == Ok("sim") {
        let root = std::env::var("LINGTU_SESSION_ROOT").unwrap_or_default();
        if !root.trim().is_empty() {
            return Path::new(root.trim()).join("traversability.status.json");
        }
    }
    PathBuf::from("/dev/shm/lingtu/traversability_status.json")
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
            let fresh = status["stamp_s"]
                .as_f64()
                .is_some_and(|stamp| (0.0..=1.0).contains(&(unix_now_s() - stamp)));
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
}

pub fn resolve_recording_root() -> PathBuf {
    if let Ok(raw) = std::env::var("LINGTU_RECORDING_ROOT") {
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
        Some(h) => PathBuf::from(h).join("data").join("lingtu").join("recordings"),
        None => PathBuf::from("data/lingtu/recordings"),
    }
}

/// Inspects the `lingtu_recorder` catalog via `lingtu_recording_core_rs`.
/// Fails closed if any active session exists or if multiple active sessions are reported.
pub fn check_recording_catalog_active(root: &Path) -> Option<String> {
    match inspect_recording_catalog(root, 4096, 8192) {
        Ok(snap) => snap.selected.and_then(|sel| {
            recording_state_is_active(&sel.state).then_some(sel.state)
        }),
        Err(err) => {
            let code = err.catalog_code().unwrap_or("recording_catalog_unreadable");
            tracing::warn!(
                code = code,
                message = %err.message(),
                "recording catalog check failed closed"
            );
            Some(code.to_owned())
        }
    }
}

/// Applies an incoming `navd` `NavigationState` to telemetry, including syncing external E-stop.
pub fn apply_nav_state_to_telemetry(tel: &mut LiveTelemetry, nav: msg::NavigationState) {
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
    tel.nav.updated_at = Some(Instant::now());

    if external_estop {
        tel.safety.estop_latched = true;
        tel.safety.estop_reason = "estop_latched".to_owned();
        if tel.safety.estop_source.is_empty() {
            tel.safety.estop_source = "navd".to_owned();
        }
        tel.safety.zero_output = true;
        tel.safety.updated_at = Some(Instant::now());
    } else if tel.safety.estop_latched && tel.safety.estop_source == "navd" {
        tel.safety.estop_latched = false;
        tel.safety.estop_reason.clear();
        tel.safety.estop_source.clear();
        tel.safety.updated_at = Some(Instant::now());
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
    flat: &mut Vec<f32>,
    out: &mut Vec<[f32; 3]>,
) -> Option<&'a str> {
    let map_frame = if obs.header.frame_id.is_empty() {
        "map"
    } else {
        obs.header.frame_id.as_str()
    };
    extract_pointcloud2_xyz_into(&obs.scan, flat, out);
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

fn extract_pointcloud2_xyz_into(
    cloud: &msg::PointCloud2,
    flat: &mut Vec<f32>,
    out: &mut Vec<[f32; 3]>,
) {
    out.clear();
    let Some(layout) = cloud.xyz_layout(false, false) else {
        return;
    };
    let (ox, oy, oz, step, count) = (layout.ox, layout.oy, layout.oz, layout.step, layout.count);
    if count == 0 {
        return;
    }
    let need = count * 3;
    if flat.len() < need {
        flat.resize(need, 0.0);
    }
    let Ok(kept) = unpack_pointcloud2_xyz_strided(
        &cloud.data,
        count,
        step,
        ox,
        oy,
        oz,
        true,
        &mut flat[..need],
    ) else {
        return;
    };
    out.reserve(kept);
    for c in flat[..kept * 3].chunks_exact(3) {
        out.push([c[0], c[1], c[2]]);
    }
}

fn run_subscription_loop(domain_id: i32, stop: Arc<AtomicBool>, state: Arc<GatewayState>) {
    let session = match BusSession::open(domain_id, None) {
        Ok(s) => s,
        Err(err) => {
            tracing::error!(error = %err, "gateway zenoh subscription session failed");
            return;
        }
    };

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
    let map_cloud_sub = session
        .declare_typed_subscriber::<msg::PointCloud2>(
            topics::MAP_CLOUD.wire_key,
            topics::MAP_CLOUD.qos,
        )
        .ok();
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

    let mut last_sse_emit = Instant::now();

    while !stop.load(Ordering::Relaxed) {
        let mut dirty = false;

        if let Some(sub) = &tf_sub {
            if let Ok(Some((tf_msg, _, _))) = sub.take_latest() {
                for t in &tf_msg.transforms {
                    let parent = t.header.frame_id.trim();
                    let child = t.child_frame_id.trim();
                    if parent == "map" && child == "odom" {
                        let mut tel = state.telemetry.write();
                        tel.localization.map_odom_tf = Some(json!({
                            "valid": true,
                            "tx": t.transform.translation.x,
                            "ty": t.transform.translation.y,
                            "tz": t.transform.translation.z,
                            "qx": t.transform.rotation.x,
                            "qy": t.transform.rotation.y,
                            "qz": t.transform.rotation.z,
                            "qw": t.transform.rotation.w,
                        }));
                        dirty = true;
                        break;
                    }
                }
            }
        }

        if let Some(sub) = &odom_sub {
            if let Ok(Some((odom, _, _))) = sub.take_latest() {
                let yaw = yaw_from_quat(&odom.pose.pose.orientation);
                let mut tel = state.telemetry.write();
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
                tel.odom.updated_at = Some(Instant::now());
                dirty = true;
            }
        }

        if let Some(sub) = &nav_sub {
            if let Ok(Some((nav, _, _))) = sub.take_latest() {
                state.follow.on_navigation_state_sync(&nav);
                let task_id = nav.active_task_id.clone();
                let request_id = nav.active_request_id.clone();
                let lifecycle = nav.lifecycle_state;
                let reason = if !nav.failure_code.is_empty() {
                    nav.failure_code.clone()
                } else {
                    nav.hold_reason.clone()
                };
                let (state_changed, nav_json) = {
                    let mut tel = state.telemetry.write();
                    let changed = tel.nav.lifecycle_state != lifecycle
                        || tel.nav.active_task_id != task_id
                        || tel.nav.active_request_id != request_id;
                    apply_nav_state_to_telemetry(&mut tel, nav);
                    let snap = changed.then(|| state.navigation_status_json_locked(&tel, unix_now_s()));
                    (changed, snap)
                };
                state.sync_nav_task_from_nav_state(&task_id, &request_id, lifecycle, &reason);
                state.mode_controller.reconcile_observed_mode(&state);
                if state_changed {
                    if let Some(payload) = nav_json {
                        state.emit_event("navigation_status", payload);
                    }
                }
                dirty = true;
            }
        }

        if let Some(sub) = &goal_status_sub {
            while let Ok(Some((gs, _))) = sub.take() {
                state.follow.on_navigation_goal_status_sync(&gs);
                apply_nav_goal_status(&state, &gs);
                dirty = true;
            }
        }

        if let Some(sub) = &driver_sub {
            if let Ok(Some((drv, _, _))) = sub.take_latest() {
                let mut tel = state.telemetry.write();
                tel.safety.driver_connected = drv.connected;
                tel.safety.driver_ready = drv.ready;
                tel.safety.motors_enabled = drv.motors_enabled;
                tel.safety.critical_fault = drv.critical_fault;
                tel.safety.zero_output = drv.zero_output;
                if !drv.fsm.is_empty() {
                    tel.safety.fsm = drv.fsm;
                }
                tel.safety.updated_at = Some(Instant::now());
                dirty = true;
            }
        }

        if let Some(sub) = &loc_health_sub {
            if let Ok(Some((txt, _, _))) = sub.take_latest() {
                {
                    let mut tel = state.telemetry.write();
                    if let Ok(v) = serde_json::from_str::<Value>(&txt.data) {
                        tel.localization.apply_health_json(&v);
                    } else if !txt.data.is_empty() {
                        tel.localization.state = txt.data;
                        tel.localization.updated_at = Some(Instant::now());
                    }
                }
                state.mode_controller.reconcile_observed_mode(&state);
                dirty = true;
            }
        }

        if last_slam_status_poll.is_none_or(|t| t.elapsed() >= Duration::from_millis(100)) {
            last_slam_status_poll = Some(Instant::now());
            let freshness = Duration::from_secs(DEFAULT_FRESHNESS_SECS);
            if let Ok(meta) = std::fs::metadata(&slam_status_path) {
                if let Some(sig) = file_stat_signature(&meta) {
                    let is_fresh = sig.0.elapsed().is_ok_and(|age| age <= freshness);
                    if is_fresh && Some(sig) != last_slam_status_sig {
                        if let Ok(raw) = std::fs::read_to_string(&slam_status_path) {
                            if let Ok(v) = serde_json::from_str::<Value>(&raw) {
                                state.apply_slam_status_json(&v);
                                state.mode_controller.reconcile_observed_mode(&state);
                                last_slam_status_sig = Some(sig);
                                dirty = true;
                                if last_slam_diag_emit
                                    .is_none_or(|t| t.elapsed() >= Duration::from_millis(500))
                                {
                                    state.emit_event("slam_diag", v);
                                    last_slam_diag_emit = Some(Instant::now());
                                }
                            }
                        }
                    }
                }
            }
        }

        if let Some(sub) = &loc_qual_sub {
            if let Ok(Some((q, _, _))) = sub.take_latest() {
                let mut tel = state.telemetry.write();
                tel.localization.quality = q.data as f64;
                tel.localization.updated_at = Some(Instant::now());
                dirty = true;
            }
        }

        if let Some(sub) = &exp_evt_sub {
            if let Ok(Some((evt, _, _))) = sub.take_latest() {
                let mut tel = state.telemetry.write();
                tel.exploration.run_id = evt.exploration_run_id;
                tel.exploration.route = evt.route;
                tel.exploration.map_id = evt.map_id;
                tel.exploration.reason = evt.reason;
                tel.exploration.active = matches!(
                    evt.state,
                    enums::ExplorationRunState::ADMITTED
                        | enums::ExplorationRunState::RUNNING
                        | enums::ExplorationRunState::PAUSING
                );
                tel.exploration.state = match evt.state {
                    enums::ExplorationRunState::ADMITTED => "admitted",
                    enums::ExplorationRunState::RUNNING => "running",
                    enums::ExplorationRunState::PAUSED => "paused",
                    enums::ExplorationRunState::COMPLETED => "completed",
                    enums::ExplorationRunState::CANCELLED => "cancelled",
                    enums::ExplorationRunState::FAILED => "failed",
                    _ => "idle",
                }
                .to_owned();
                tel.exploration.updated_at = Some(Instant::now());
                drop(tel);
                state.mode_controller.reconcile_observed_mode(&state);
                dirty = true;
            }
        }

        if let Some(sub) = &global_path_sub {
            if let Ok(Some((path, _, _))) = sub.take_latest() {
                let frame_id = if path.header.frame_id.is_empty() {
                    "map".to_owned()
                } else {
                    path.header.frame_id.clone()
                };
                let stamp_s = path.header.stamp.sec as f64
                    + (path.header.stamp.nanosec as f64) * 1e-9;
                let pts: Vec<[f64; 3]> = path
                    .poses
                    .iter()
                    .map(|p| [p.pose.position.x, p.pose.position.y, p.pose.position.z])
                    .collect();
                let json_pts: Vec<Value> = pts
                    .iter()
                    .map(|p| json!({"x": p[0], "y": p[1], "z": p[2]}))
                    .collect();
                state.telemetry.write().nav.global_path = pts;
                state.emit_event(
                    "global_path",
                    json!({
                        "points": json_pts,
                        "frame_id": frame_id,
                        "stamp_s": if stamp_s > 0.0 { stamp_s } else { unix_now_s() },
                    }),
                );
                dirty = true;
            }
        }

        if let Some(sub) = &local_path_sub {
            if let Ok(Some((path, _, _))) = sub.take_latest() {
                let frame_id = if path.header.frame_id.is_empty() {
                    "map".to_owned()
                } else {
                    path.header.frame_id.clone()
                };
                let stamp_s = path.header.stamp.sec as f64
                    + (path.header.stamp.nanosec as f64) * 1e-9;
                let pts: Vec<[f64; 3]> = path
                    .poses
                    .iter()
                    .map(|p| [p.pose.position.x, p.pose.position.y, p.pose.position.z])
                    .collect();
                let json_pts: Vec<Value> = pts
                    .iter()
                    .map(|p| json!({"x": p[0], "y": p[1], "z": p[2]}))
                    .collect();
                state.telemetry.write().nav.local_path = pts;
                state.emit_event(
                    "local_path",
                    json!({
                        "points": json_pts,
                        "frame_id": frame_id,
                        "stamp_s": if stamp_s > 0.0 { stamp_s } else { unix_now_s() },
                    }),
                );
                dirty = true;
            }
        }

        if let Some(sub) = &map_state_sub {
            if let Ok(Some((ms, _, _))) = sub.take_latest() {
                let mut tel = state.telemetry.write();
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
                tel.map_runtime.updated_at = Some(Instant::now());
                drop(tel);
                state.mode_controller.reconcile_observed_mode(&state);
                dirty = true;
            }
        }

        if let Some(sub) = &map_cloud_sub {
            if let Ok(Some((cloud, _, _))) = sub.take_latest() {
                extract_pointcloud2_xyz_into(&cloud, &mut scratch_flat, &mut scratch_pts);
                if !scratch_pts.is_empty() {
                    let fid = if cloud.header.frame_id.is_empty() {
                        "map"
                    } else {
                        &cloud.header.frame_id
                    };
                    let _ = state.ingest_points_lazy(1, fid, &scratch_pts, false);
                }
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

        let imu_msg = imu_body_sub
            .as_ref()
            .and_then(|s| s.take_latest().ok().flatten())
            .or_else(|| imu_raw_sub.as_ref().and_then(|s| s.take_latest().ok().flatten()));
        if let Some((imu, _, _)) = imu_msg {
            let stamp_s =
                imu.header.stamp.sec as f64 + (imu.header.stamp.nanosec as f64) * 1e-9;
            state.telemetry.write().imu.push(ImuSample {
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
            });
        }

        if let Some(sub) = &joints_sub {
            if let Ok(Some((js, _, _))) = sub.take_latest() {
                let mut tel = state.telemetry.write();
                tel.joints.robot_model = js.robot_model;
                tel.joints.names = js.names;
                tel.joints.position = js.position;
                tel.joints.velocity = js.velocity;
                tel.joints.effort = js.effort;
                tel.joints.stamp_s =
                    js.header.stamp.sec as f64 + (js.header.stamp.nanosec as f64) * 1e-9;
                tel.joints.updated_at = Some(Instant::now());
            }
        }

        if let Some(sub) = &insp_status_sub {
            if let Ok(Some((ist, _, _))) = sub.take_latest() {
                let mut tel = state.telemetry.write();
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
                tel.inspection.updated_at = Some(Instant::now());
            }
        }

        if let Some(sub) = &insp_evt_sub {
            while let Ok(Some((evt, _))) = sub.take() {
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
                state.emit_event(
                    "inspection_task_event",
                    json!({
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
                dirty = true;
            }
        }

        if dirty && last_sse_emit.elapsed() >= Duration::from_millis(100) {
            state.emit_event("snapshot", state.snapshot_json());
            last_sse_emit = Instant::now();
        }

        thread::sleep(Duration::from_millis(20));
    }
}

fn encode_raw_frame_png(frame: &ColorFrame) -> Option<Vec<u8>> {
    let w = frame.width as usize;
    let h = frame.height as usize;
    if w == 0 || h == 0 || w > 4096 || h > 4096 {
        return None;
    }
    let enc = frame.encoding.to_ascii_lowercase();
    let row_bytes = w.checked_mul(3)?;
    let raw_len = (row_bytes.checked_add(1)?).checked_mul(h)?;
    let mut raw = Vec::with_capacity(raw_len);
    match enc.as_str() {
        "rgb8" | "bgr8" => {
            let stride = (frame.stride as usize).max(row_bytes);
            if frame.payload.len() < stride.checked_mul(h)? {
                return None;
            }
            let swap = enc == "bgr8";
            for y in 0..h {
                raw.push(0); // PNG filter type None
                let row = &frame.payload[y * stride..y * stride + row_bytes];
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
            let stride = (frame.stride as usize).max(w);
            let uv_offset = stride.checked_mul(h)?;
            let expected = uv_offset.checked_add(stride.checked_mul(h / 2)?)?;
            if frame.payload.len() < expected {
                return None;
            }
            for y in 0..h {
                raw.push(0);
                let y_row = y * stride;
                let uv_row = uv_offset + (y / 2) * stride;
                for x in 0..w {
                    let yv = i32::from(frame.payload[y_row + x]);
                    let uv_idx = uv_row + (x & !1);
                    let u = i32::from(frame.payload[uv_idx]) - 128;
                    let v = i32::from(frame.payload[uv_idx + 1]) - 128;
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
        frame.width,
        frame.height,
        crate::png::COLOR_RGB,
        &raw,
    ))
}
