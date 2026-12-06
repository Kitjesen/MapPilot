//! Pure-Rust `navd` navigation daemon directly backed by `lingtu_nav_core`,
//! `lingtu_mls_core_rs`, `lingtu_inspection_core_rs`, and `lingtu_zenoh_bus`.

#![recursion_limit = "256"]

use std::collections::VecDeque;
use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_inspection_core_rs::{
    ArrivalSample, Executor as InspectionExecutor, RunState as InspectionRunState,
    Store as InspectionStore,
};
use lingtu_mls_core::session::{MapIdentity as MlsMapIdentity, TemporaryOverlay};
use lingtu_nav_core::control::{
    cmd_safety_reason_cstr, linear_speed, LtNavSmootherState, LtNavTwist, LT_SMOOTHER_ERR_OK,
};
use lingtu_nav_core::esdf_3d::LocalEsdf3d;
use lingtu_nav_core::mppi_3d::{Mppi3dController, Mppi3dStepOutcome};
use lingtu_nav_core::nav_fsm::{
    GoalReplanIdentity, MapIdentity as FsmMapIdentity, NavDecision, NavFsm, NavGoal as FsmGoal,
    LT_NAV_ACTION_FAIL, LT_NAV_ACTION_START_RECOVERY, LT_NAV_ACTION_START_REPLAN,
    LT_TRIGGER_LOCAL_PLANNING_BLOCKED, LT_TRIGGER_RECOVERY_DONE, LT_TRIGGER_UNLOCATED_BLOCKED,
};
use lingtu_nav_core::recovery::{
    recovery_reason_cstr, BlockageGate, LtNavBlockageGateInput, LtNavBlockageGateOutput,
    RotateRecovery, LT_BLOCKAGE_ACTION_REPLAN_LOCATED, LT_BLOCKAGE_ACTION_REPLAN_STUCK,
    LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP, LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP,
    LT_LOCAL_PLAN_STATUS_READY, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE,
    LT_RECOVERY_REASON_SURROUNDED_BLOCKED, LT_RECOVERY_REASON_TURN_BLOCKED,
    LT_RECOVERY_STATUS_BLOCKED, LT_RECOVERY_STATUS_DONE, LT_RECOVERY_STATUS_RUNNING,
    LT_RECOVERY_STATUS_TIMEOUT,
};
use lingtu_zenoh_bus::generated::{enums, messages as msg, topics};
use lingtu_zenoh_bus::BusSession;
use serde_json::json;

use lingtu_nav_rt::client::{now_header, now_unix_ns};
use lingtu_nav_rt::depth_shm::DepthShmReader;
use lingtu_nav_rt::depth_supplement::{DepthFrame, DepthIntrinsics};
use lingtu_nav_rt::geofence::GeofenceStore;
use lingtu_nav_rt::navd::{
    build_final_eval_input, build_path_msg, control_mode_name, fsm_overlay_to_mls, is_tf_jump,
    load_estop_latch, mls_pose, normalize_angle, now_boottime_ns, plan_execution_segment,
    read_host_boot_id, save_estop_latch, twist_to_msg, yaw_from_quat, AsyncObstacleScene,
    GlobalPlanWorker, LocalizationGate, NavdConfig, OperatorAuthority, PathTracker, PlanWorkerJob,
    PlanWorkerReply, RequestIdCache, StopEvidence, TrackOutcome, SEGMENT_CMD_CANCEL,
    SEGMENT_CMD_EXECUTE, SEGMENT_STATE_ACCEPTED, SEGMENT_STATE_CANCELLED,
    SEGMENT_STATE_EXECUTING, SEGMENT_STATE_FAILED, SEGMENT_STATE_REACHED,
    SEGMENT_STATE_STALE_BINDING,
};
use lingtu_nav_rt::scan_local::{
    ScanLocalPlanner, ScanPlanRequest, ScanPlanWorker, ScanStepOutcome, ScanWorkerOutcome,
    EMERGENCY_COLLISION_TIME_S,
};
use lingtu_nav_rt::teleop_avoid::TeleopAvoidPlanner;
use lingtu_nav_rt::traversability::{RigidTransform, TransformBuffer};

#[path = "lingtu_explore_dds.rs"]
#[allow(dead_code)]
mod explore_bin;
#[path = "lingtu_motion_mock_dds.rs"]
#[allow(dead_code)]
mod motion_mock_bin;
#[path = "lingtu_nav_control.rs"]
#[allow(dead_code)]
mod nav_control_bin;
#[path = "lingtu_traversability_dds.rs"]
#[allow(dead_code)]
mod traversability_bin;


#[path = "navd/goal_flow.rs"]
mod goal_flow;
#[path = "navd/autonomy_step.rs"]
mod autonomy_step;
#[path = "navd/lifecycle.rs"]
mod lifecycle;
#[path = "navd/commands.rs"]
mod commands;
#[path = "navd/control_loop.rs"]
mod control_loop;
#[path = "navd/inspection.rs"]
mod inspection;
#[path = "navd/runner.rs"]
mod runner;
#[path = "navd/status.rs"]
mod status;
#[cfg(test)]
#[path = "navd/tests.rs"]
mod tests;

use self::runner::{
    evaluate_control_loop_health, run, sample_straight_line, summarize_loop_periods,
};

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);

#[cfg(unix)]
extern "C" fn handle_signal(_sig: libc::c_int) {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
}

#[cfg(unix)]
fn install_signal_handlers() {
    unsafe {
        libc::signal(libc::SIGINT, handle_signal as usize);
        libc::signal(libc::SIGTERM, handle_signal as usize);
    }
}

#[cfg(not(unix))]
fn install_signal_handlers() {}

fn now_seconds() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

fn cstr_str(bytes: &'static [u8]) -> &'static str {
    let len = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    std::str::from_utf8(&bytes[..len]).unwrap_or("unknown")
}

struct ActiveGoal {
    task_id: String,
    request_id: String,
    goal_epoch: u64,
    plan_job_id: u64,
    goal_xyz: [f64; 3],
    goal_yaw: f64,
    align_terminal_yaw: bool,
    acceptance_radius_m: f64,
    paused: bool,
    planning: bool,
    replan_in_flight: bool,
    spline_dirty: bool,
    from_inspection: bool,
    reference_path: Vec<[f64; 3]>,
    reference_path_flat: Vec<f64>,
    cancel_flag: Arc<AtomicBool>,
}

fn flatten_path_xyz(pts: &[[f64; 3]]) -> Vec<f64> {
    let mut flat = Vec::with_capacity(pts.len() * 3);
    for p in pts {
        flat.push(p[0]);
        flat.push(p[1]);
        flat.push(p[2]);
    }
    flat
}

impl ActiveGoal {
    fn set_reference_path(&mut self, pts: Vec<[f64; 3]>) {
        self.reference_path_flat = flatten_path_xyz(&pts);
        self.reference_path = pts;
    }
}

fn recovery_goal_hint(goal: &ActiveGoal, pos: [f64; 3]) -> [f64; 3] {
    if goal.reference_path.is_empty() {
        return goal.goal_xyz;
    }
    let nearest = goal
        .reference_path
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| {
            let da = (a[0] - pos[0]).hypot(a[1] - pos[1]);
            let db = (b[0] - pos[0]).hypot(b[1] - pos[1]);
            da.total_cmp(&db)
        })
        .map_or(0, |(idx, _)| idx);
    goal.reference_path[nearest..]
        .iter()
        .copied()
        .find(|p| (p[0] - pos[0]).hypot(p[1] - pos[1]) >= 1.2)
        .unwrap_or_else(|| *goal.reference_path.last().unwrap_or(&goal.goal_xyz))
}

/// Detect whether the robot's local body window (`+-0.55 m` along `ref_flat`) lies on a
/// sloped stair/ramp segment (`|dz|/ds >= 0.22`, matching `Mppi3dController::in_stair_regime`).
fn ref_route_on_stair(pos: [f64; 3], ref_flat: &[f64]) -> bool {
    let n = ref_flat.len() / 3;
    if n < 2 {
        return false;
    }
    let mut best_i = 0usize;
    let mut best_d2 = f64::INFINITY;
    for i in 0..n {
        let dx = ref_flat[3 * i] - pos[0];
        let dy = ref_flat[3 * i + 1] - pos[1];
        let dz = ref_flat[3 * i + 2] - pos[2];
        let d2 = dx * dx + dy * dy + dz * dz;
        if d2 < best_d2 {
            best_d2 = d2;
            best_i = i;
        }
    }
    if best_d2 > 1.5 * 1.5 {
        return false;
    }
    let mut s_fwd = 0.0;
    for i in best_i..(n - 1) {
        let dx = ref_flat[3 * (i + 1)] - ref_flat[3 * i];
        let dy = ref_flat[3 * (i + 1) + 1] - ref_flat[3 * i + 1];
        let dz = ref_flat[3 * (i + 1) + 2] - ref_flat[3 * i + 2];
        let ds = (dx * dx + dy * dy + dz * dz).sqrt();
        if ds > 1e-4 && (dz.abs() / ds) >= 0.22 {
            return true;
        }
        s_fwd += ds;
        if s_fwd > 0.55 {
            break;
        }
    }
    let mut s_back = 0.0;
    for i in (1..=best_i).rev() {
        let dx = ref_flat[3 * i] - ref_flat[3 * (i - 1)];
        let dy = ref_flat[3 * i + 1] - ref_flat[3 * (i - 1) + 1];
        let dz = ref_flat[3 * i + 2] - ref_flat[3 * (i - 1) + 2];
        let ds = (dx * dx + dy * dy + dz * dz).sqrt();
        if ds > 1e-4 && (dz.abs() / ds) >= 0.22 {
            return true;
        }
        s_back += ds;
        if s_back > 0.55 {
            break;
        }
    }
    false
}

struct ActiveSegment {
    request_id: String,
    session_id: String,
    reset_epoch: u64,
    generation: u64,
    live: bool,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum PosturePhase {
    Prepare,
    WaitZeroStop,
    Commit,
}

struct PendingPosture {
    task_id: String,
    request_id: String,
    client_id: String,
    action: i32,
    profile_name: String,
    external_session_id: String,
    phase: PosturePhase,
    started_at: Instant,
    last_pub_at: Instant,
    zero_barrier_until: Option<Instant>,
}

#[derive(Default)]
struct Counters {
    ticks: u64,
    odom_rx: u64,
    cloud_rx: u64,
    depth_rx: u64,
    nav_cmd_rx: u64,
    command_acks: u64,
    op_ctrl_rx: u64,
    op_sample_rx: u64,
    geofence_rx: u64,
    segment_rx: u64,
    cmd_vel_tx: u64,
    plans_started: u64,
    plans_succeeded: u64,
    plans_failed: u64,
    goals_reached: u64,
    safety_brakes: u64,
    recoveries: u64,
    local_detours: u64,
    replans: u64,
    splines_planned: u64,
    mppi_steps: u64,
}


struct NavdRuntime {
    cfg: NavdConfig,
    boot_id: String,
    host_boot_id: String,
    start_instant: Instant,
    control_mode: i32,
    estop: bool,
    task_speed_limit: Option<f64>,
    map_path: String,
    map_id: String,
    map_content_epoch: i64,
    map_frame: String,
    pose: Option<([f64; 3], f64)>,
    pose_tf: Option<RigidTransform>,
    pose_buf: TransformBuffer,
    map_odom_tf: Option<RigidTransform>,
    map_odom_buf: TransformBuffer,
    last_map_odom_at_s: f64,
    last_odom_frame_id: String,
    last_sensor_origin: [f64; 3],
    measured_twist: LtNavTwist,
    last_odom_mono_s: f64,
    odom_clock_origin_s: Option<f64>,
    last_odom_rel_s: f64,
    stop_evidence: StopEvidence,
    loc_gate: LocalizationGate,
    has_health_pub: bool,
    pending_posture: Option<PendingPosture>,
    nav_cmd_cache: RequestIdCache<(i32, bool, String)>,
    insp_cmd_cache: RequestIdCache<(i32, bool, String)>,
    operator: OperatorAuthority,
    geofence: GeofenceStore,
    scene: AsyncObstacleScene,
    smoother: LtNavSmootherState,
    planner: GlobalPlanWorker,
    last_mls_clear_s: f64,
    last_tf_jump_mono_s: f64,
    scan_worker: ScanPlanWorker,
    scan_plan_in_flight: Option<u64>,
    scan_plan_seq: u64,
    scan_plan_submitted_at_s: f64,
    tracker: PathTracker,
    scan_local: ScanLocalPlanner,
    mppi_local: Mppi3dController,
    local_esdf: LocalEsdf3d,
    teleop_avoid: TeleopAvoidPlanner,
    teleop_detour_path_active: bool,
    last_operator_takeover: bool,
    last_driver_motors_enabled: Option<bool>,
    last_driver_fsm: String,
    nav_fsm: NavFsm,
    recovery: RotateRecovery,
    blockage_gate: BlockageGate,
    last_detour_attempt_s: f64,
    active_goal: Option<ActiveGoal>,
    pending_goal: Option<ActiveGoal>,
    active_segment: Option<ActiveSegment>,
    exec_grid: Option<(msg::ExplorationExecutionGrid, f64)>,
    inspection_store: Option<InspectionStore>,
    inspection_exec: InspectionExecutor,
    inspection_goal_dispatched: bool,
    goal_epoch_seq: u64,
    plan_job_seq: u64,
    goal_event_seq: u64,
    state_seq: u64,
    output_seq: u64,
    lifecycle_state: i32,
    planning_state: i32,
    execution_state: i32,
    recovery_state: i32,
    progress: f32,
    authority_label: String,
    hold_reason: String,
    failure_code: String,
    last_final_cmd: LtNavTwist,
    last_raw_cmd: LtNavTwist,
    last_teleop_cmd: LtNavTwist,
    last_command_accepted: bool,
    last_plan_accepted: bool,
    last_global_path_points: usize,
    last_local_path_points: usize,
    last_global_path: Vec<[f64; 3]>,
    last_global_path_published: bool,
    last_local_path: Vec<[f64; 3]>,
    last_local_path_pub_s: f64,
    last_local_reason: String,
    last_near_field_stop: bool,
    last_safety_stopped: bool,
    last_safety_reason: String,
    loop_overrun_history: VecDeque<f64>,
    loop_util_history: VecDeque<f64>,
    loop_period_history: VecDeque<f64>,
    loop_history_first_seq: u64,
    last_geofence_alert_active: bool,
    last_geofence_alert_zone: String,
    counters: Counters,
}

impl NavdRuntime {
    fn new(cfg: NavdConfig) -> Self {
        let host_boot_id = read_host_boot_id(Some(&cfg.product_session_id));
        // Match C++ platform::producerBootId: "<host_boot_id>:<pid>:<boottime_ns>"
        let boot_id = format!(
            "{}:{}:{}",
            host_boot_id,
            std::process::id(),
            now_boottime_ns().max(1)
        );
        let cache_dir = if !cfg.map_path.is_empty() {
            Path::new(&cfg.map_path).parent().map(|p| p.join(".nav"))
        } else {
            None
        };
        let mut smoother = LtNavSmootherState::default();
        let _ = smoother.configure(&cfg.smoother_config());
        let estop = load_estop_latch(cfg.estop_latch_file.as_deref());
        let geofence = GeofenceStore::new(cfg.geofence_file.clone());
        let scene = AsyncObstacleScene::new(&cfg);
        let nav_fsm = NavFsm::new(cfg.fsm_config())
            .unwrap_or_else(|_| NavFsm::new(Default::default()).unwrap());
        let recovery = RotateRecovery::new(cfg.recovery_config());
        let inspection_store = cfg.inspection_dir.clone().map(InspectionStore::new);
        let control_mode = cfg.control_mode;
        let map_path = cfg.map_path.clone();
        let map_id = cfg.map_id.clone();
        let map_content_epoch = cfg.map_content_epoch;
        let map_frame = cfg.map_frame.clone();
        let sensor_offset_z_m = cfg.sensor_offset_z_m;
        let scan_worker = ScanPlanWorker::spawn(
            cfg.obstacle_voxel_size_m.clamp(0.04, 0.20),
            cfg.scan_collision_distance_m,
        );

        Self {
            cfg,
            boot_id,
            host_boot_id,
            start_instant: Instant::now(),
            control_mode,
            estop,
            task_speed_limit: None,
            map_path,
            map_id,
            map_content_epoch,
            map_frame,
            pose: None,
            pose_tf: None,
            pose_buf: TransformBuffer::new(2.0),
            map_odom_tf: None,
            map_odom_buf: TransformBuffer::new(2.0),
            last_map_odom_at_s: 0.0,
            last_odom_frame_id: String::new(),
            last_sensor_origin: [0.0, 0.0, sensor_offset_z_m],
            measured_twist: LtNavTwist::default(),
            last_odom_mono_s: 0.0,
            odom_clock_origin_s: None,
            last_odom_rel_s: 0.0,
            stop_evidence: StopEvidence::default(),
            loc_gate: LocalizationGate::default(),
            has_health_pub: false,
            pending_posture: None,
            nav_cmd_cache: RequestIdCache::new(256, 60.0),
            insp_cmd_cache: RequestIdCache::new(256, 60.0),
            operator: OperatorAuthority::default(),
            geofence,
            scene,
            smoother,
            planner: GlobalPlanWorker::spawn(cache_dir),
            last_mls_clear_s: -10.0,
            last_tf_jump_mono_s: -10.0,
            scan_worker,
            scan_plan_in_flight: None,
            scan_plan_seq: 0,
            scan_plan_submitted_at_s: -10.0,
            tracker: PathTracker::default(),
            scan_local: ScanLocalPlanner::new(),
            mppi_local: Mppi3dController::new(),
            local_esdf: LocalEsdf3d::default(),
            teleop_avoid: TeleopAvoidPlanner::default(),
            teleop_detour_path_active: false,
            last_operator_takeover: false,
            last_driver_motors_enabled: None,
            last_driver_fsm: String::new(),
            nav_fsm,
            recovery,
            blockage_gate: BlockageGate::default(),
            last_detour_attempt_s: -10.0,
            active_goal: None,
            pending_goal: None,
            active_segment: None,
            exec_grid: None,
            inspection_store,
            inspection_exec: InspectionExecutor::new(),
            inspection_goal_dispatched: false,
            goal_epoch_seq: 0,
            plan_job_seq: 0,
            goal_event_seq: 0,
            state_seq: 0,
            output_seq: 0,
            lifecycle_state: enums::NavigationLifecycle::IDLE,
            planning_state: enums::NavigationPlanningState::IDLE,
            execution_state: enums::NavigationExecutionState::IDLE,
            recovery_state: enums::NavigationRecoveryState::IDLE,
            progress: 0.0,
            authority_label: control_mode_name(control_mode).to_owned(),
            hold_reason: if estop { "estop_latched".to_owned() } else { String::new() },
            failure_code: String::new(),
            last_final_cmd: LtNavTwist::default(),
            last_raw_cmd: LtNavTwist::default(),
            last_teleop_cmd: LtNavTwist::default(),
            last_command_accepted: false,
            last_plan_accepted: false,
            last_global_path_points: 0,
            last_local_path_points: 0,
            last_global_path: Vec::new(),
            last_global_path_published: false,
            last_local_path: Vec::new(),
            last_local_path_pub_s: -10.0,
            last_local_reason: String::new(),
            last_near_field_stop: false,
            last_safety_stopped: false,
            last_safety_reason: String::new(),
            loop_overrun_history: VecDeque::with_capacity(512),
            loop_util_history: VecDeque::with_capacity(512),
            loop_period_history: VecDeque::with_capacity(512),
            loop_history_first_seq: 1,
            last_geofence_alert_active: false,
            last_geofence_alert_zone: String::new(),
            counters: Counters::default(),
        }
    }

    fn map_identity(&self) -> MlsMapIdentity {
        let id = if self.map_id.is_empty() {
            "active_map".to_owned()
        } else {
            self.map_id.clone()
        };
        let epoch = self.map_content_epoch.max(1);
        let frame = if self.map_frame.is_empty() {
            "map".to_owned()
        } else {
            self.map_frame.clone()
        };
        MlsMapIdentity::new(id, epoch, frame)
    }

    fn on_steep_stair(&self, pos: [f64; 3]) -> bool {
        let Some(goal) = self.active_goal.as_ref() else {
            return false;
        };
        let path = &goal.reference_path;
        if path.len() < 2 {
            return false;
        }
        path.windows(2).any(|w| {
            let mid_x = 0.5 * (w[0][0] + w[1][0]);
            let mid_y = 0.5 * (w[0][1] + w[1][1]);
            if (mid_x - pos[0]).hypot(mid_y - pos[1]) > 1.5 {
                return false;
            }
            let dxy = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
            dxy > 0.10 && (w[1][2] - w[0][2]).abs() / dxy >= 0.22
        })
    }

    fn update_odom_clock(&mut self, odom_stamp_s: f64) {
        if !odom_stamp_s.is_finite() || odom_stamp_s <= 0.0 {
            return;
        }
        if let Some(origin) = self.odom_clock_origin_s {
            let delta = odom_stamp_s - origin;
            if delta >= self.last_odom_rel_s && delta <= self.last_odom_rel_s + 10.0 {
                self.last_odom_rel_s = delta;
            } else if delta < 0.0 || delta > self.last_odom_rel_s + 10.0 {
                // Keep SCAN's relative clock monotonic across external clock resets or jumps.
                self.odom_clock_origin_s = Some(odom_stamp_s - self.last_odom_rel_s);
            }
        } else {
            self.odom_clock_origin_s = Some(odom_stamp_s);
            self.last_odom_rel_s = 0.0;
        }
    }

    fn scan_clock_s(&self, mono_s: f64) -> f64 {
        if self.odom_clock_origin_s.is_some() {
            self.last_odom_rel_s
        } else {
            mono_s
        }
    }

    fn drain_scan_replies(
        &mut self,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
    ) {
        let scan_s = self.scan_clock_s(self.start_instant.elapsed().as_secs_f64());
        while let Some(reply) = self.scan_worker.try_recv() {
            self.apply_scan_reply(reply, scan_s, Some(local_path_pub));
        }
    }

    fn apply_scan_reply(
        &mut self,
        reply: lingtu_nav_rt::scan_local::ScanPlanReply,
        scan_s: f64,
        local_path_pub: Option<&lingtu_zenoh_bus::TypedPublisher<msg::Path>>,
    ) {
        if self.scan_plan_in_flight == Some(reply.job_id) {
            self.scan_plan_in_flight = None;
        }
        if self
            .active_goal
            .as_ref()
            .is_none_or(|g| g.goal_epoch != reply.goal_epoch)
        {
            return;
        }
        match reply.outcome {
            ScanWorkerOutcome::Ready(planned) => {
                match self.scan_local.install_spline(*planned, scan_s) {
                    Ok(local_path) => {
                        self.last_local_path_points = local_path.len();
                        self.last_local_path = local_path.clone();
                        self.last_local_reason = "scan_execute_trajectory".to_owned();
                        if let Some(pub_) = local_path_pub {
                            let _ = pub_.publish(&build_path_msg(&local_path, &self.map_frame));
                        }
                        self.last_local_path_pub_s = self.start_instant.elapsed().as_secs_f64();
                        self.counters.splines_planned += 1;
                    }
                    Err(reason) => {
                        self.scan_local.record_replan_failure();
                        self.last_local_reason = reason.to_owned();
                    }
                }
            }
            ScanWorkerOutcome::TooShort => {
                let z_mismatch = self
                    .pose
                    .zip(self.active_goal.as_ref())
                    .is_some_and(|((pos, _), g)| {
                        (g.goal_xyz[2] - pos[2]).abs() > self.cfg.goal_height_tolerance_m
                    });
                if z_mismatch {
                    if self.scan_local.has_trajectory() && self.scan_local.is_finished() {
                        self.scan_local.reset();
                        self.clear_local_path(local_path_pub);
                    }
                    self.scan_local.record_replan_failure();
                    self.last_local_reason = "goal_z_mismatch".to_owned();
                }
            }
            ScanWorkerOutcome::Blocked(reason) => {
                self.last_local_reason = reason.to_owned();
                self.scan_local.record_replan_failure();
                let imminent_hit = reply.collision_hit.is_some_and(|t| {
                    t < EMERGENCY_COLLISION_TIME_S || self.scan_local.execution_frozen()
                });
                let deadend_or_repeated = matches!(
                    reason,
                    "collision_no_free_exit" | "reference_deadend_retreat"
                ) || self.scan_local.replan_failures() >= 3;
                if self.scan_local.is_finished() || imminent_hit || deadend_or_repeated {
                    self.scan_local.reset();
                    self.clear_local_path(local_path_pub);
                }
            }
        }
    }
}

fn main() -> ExitCode {
    if let Some(stem) = env::args_os()
        .next()
        .as_deref()
        .and_then(|a| Path::new(a).file_stem())
        .and_then(|s| s.to_str())
    {
        match stem {
            "lingtu_traversability_dds" => return traversability_bin::run_cli(),
            "lingtu_explore_dds" => return explore_bin::run_cli(),
            "lingtu_nav_control" => return nav_control_bin::run_cli(),
            "lingtu_motion_mock_dds" => return motion_mock_bin::run_cli(),
            _ => {}
        }
    }
    install_signal_handlers();
    let args: Vec<String> = env::args().skip(1).collect();
    let cfg = match NavdConfig::parse_args(&args) {
        Ok(Some(c)) => c,
        Ok(None) => return ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("navd: {e}");
            return ExitCode::from(2);
        }
    };
    match run(cfg) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("navd: {e}");
            ExitCode::FAILURE
        }
    }
}
