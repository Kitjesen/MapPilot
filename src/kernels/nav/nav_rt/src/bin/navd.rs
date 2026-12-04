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
    LT_NAV_ACTION_FAIL, LT_NAV_ACTION_IGNORE, LT_NAV_ACTION_START_RECOVERY,
    LT_NAV_ACTION_START_REPLAN, LT_TRIGGER_LOCAL_PLANNING_BLOCKED, LT_TRIGGER_RECOVERY_DONE,
    LT_TRIGGER_UNLOCATED_BLOCKED,
};
use lingtu_nav_core::nav_gates::{
    CorridorDynamicFilter, DEFAULT_CORRIDOR_AHEAD_M, DEFAULT_HALF_WIDTH_M,
};
use lingtu_nav_core::scan_grid::ScanGridView;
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

fn forward_ref_target(
    path: &[[f64; 3]],
    pos: [f64; 3],
    goal: [f64; 3],
    ahead_m: f64,
) -> [f64; 3] {
    if path.len() < 2 {
        return path.first().copied().unwrap_or(goal);
    }
    let mut best_seg = 0usize;
    let mut best_t = 0.0_f64;
    let mut best_d2 = f64::INFINITY;
    for i in 0..(path.len() - 1) {
        let a = path[i];
        let b = path[i + 1];
        let abx = b[0] - a[0];
        let aby = b[1] - a[1];
        let len2 = abx * abx + aby * aby;
        let t = if len2 > 1e-12 {
            (((pos[0] - a[0]) * abx + (pos[1] - a[1]) * aby) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let px = a[0] + t * abx;
        let py = a[1] + t * aby;
        let d2 = (px - pos[0]).powi(2) + (py - pos[1]).powi(2);
        if d2 < best_d2 {
            best_d2 = d2;
            best_seg = i;
            best_t = t;
        }
    }
    let a = path[best_seg];
    let b = path[best_seg + 1];
    let mut prev = [
        a[0] + best_t * (b[0] - a[0]),
        a[1] + best_t * (b[1] - a[1]),
        a[2] + best_t * (b[2] - a[2]),
    ];
    let mut acc = 0.0_f64;
    for &next in &path[(best_seg + 1)..] {
        let seg_len = (next[0] - prev[0]).hypot(next[1] - prev[1]);
        if acc + seg_len >= ahead_m && seg_len > 1e-9 {
            let frac = ((ahead_m - acc) / seg_len).clamp(0.0, 1.0);
            return [
                prev[0] + frac * (next[0] - prev[0]),
                prev[1] + frac * (next[1] - prev[1]),
                prev[2] + frac * (next[2] - prev[2]),
            ];
        }
        acc += seg_len;
        prev = next;
    }
    *path.last().unwrap_or(&goal)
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
    fn steep_window(ref_flat: &[f64], edges: impl Iterator<Item = (usize, usize)>) -> bool {
        let mut s = 0.0;
        for (a, b) in edges {
            let dx = ref_flat[3 * b] - ref_flat[3 * a];
            let dy = ref_flat[3 * b + 1] - ref_flat[3 * a + 1];
            let dz = ref_flat[3 * b + 2] - ref_flat[3 * a + 2];
            let ds = (dx * dx + dy * dy + dz * dz).sqrt();
            if ds > 1e-4 && (dz.abs() / ds) >= 0.22 {
                return true;
            }
            s += ds;
            if s > 0.55 {
                break;
            }
        }
        false
    }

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
    steep_window(ref_flat, (best_i..(n - 1)).map(|i| (i, i + 1)))
        || steep_window(ref_flat, (1..=best_i).rev().map(|i| (i - 1, i)))
}

/// 2 Hz static-corridor blockage gate that escalates sustained slow/blocked static
/// obstructions to global replanning while ignoring smooth detours, stairs, docking, and actors.
#[derive(Clone, Copy, Debug)]
struct ProactiveReplanGate {
    last_probe_s: f64,
    block_since_s: Option<f64>,
    last_trigger_s: f64,
}

impl Default for ProactiveReplanGate {
    fn default() -> Self {
        Self {
            last_probe_s: -10.0,
            block_since_s: None,
            last_trigger_s: -10.0,
        }
    }
}

impl ProactiveReplanGate {
    const PROBE_PERIOD_S: f64 = 0.50;
    const COOLDOWN_S: f64 = 1.50;
    const SUSTAINED_S: f64 = 0.45;
    const SLOW_SPEED_MPS: f64 = 0.30;
    const MAX_BLOCK_CENTER_M: f64 = 2.60;
    const MAX_BLOCK_FRONT_M: f64 = 1.80;
    const MIN_GOAL_DIST_M: f64 = 1.20;

    fn reset(&mut self) {
        *self = Self::default();
    }

    fn clear_pending(&mut self) {
        self.block_since_s = None;
    }

    fn note_replan(&mut self, mono_s: f64) {
        self.block_since_s = None;
        self.last_trigger_s = mono_s;
        self.last_probe_s = mono_s;
    }

    fn should_probe(
        &mut self,
        mono_s: f64,
        d_goal_xy: f64,
        speed_mps: f64,
        local_blocked: bool,
        active_yaw_align: bool,
        on_stair: impl FnOnce() -> bool,
    ) -> bool {
        if !mono_s.is_finite()
            || d_goal_xy <= Self::MIN_GOAL_DIST_M
            || (!local_blocked && (speed_mps >= Self::SLOW_SPEED_MPS || active_yaw_align))
            || mono_s - self.last_trigger_s < Self::COOLDOWN_S
            || on_stair()
        {
            self.block_since_s = None;
            return false;
        }
        !(mono_s >= self.last_probe_s && mono_s - self.last_probe_s < Self::PROBE_PERIOD_S)
    }

    fn evaluate(
        &mut self,
        pos: [f64; 3],
        ref_flat: &[f64],
        voxel_res: f64,
        mono_s: f64,
        view: &ScanGridView<'_>,
        corridor_preds: usize,
    ) -> Option<([f64; 3], f64)> {
        self.last_probe_s = mono_s;
        let span = (corridor_preds == 0)
            .then(|| view.blocked_reference_span(pos, ref_flat, voxel_res))
            .flatten()
            .filter(|&(c, r)| {
                let d = (c[0] - pos[0]).hypot(c[1] - pos[1]);
                d <= Self::MAX_BLOCK_CENTER_M || (d - r).max(0.0) <= Self::MAX_BLOCK_FRONT_M
            });
        let Some(span) = span else {
            self.block_since_s = None;
            return None;
        };
        let since = match self.block_since_s {
            Some(t) if mono_s >= t => t,
            _ => *self.block_since_s.insert(mono_s),
        };
        if mono_s - since >= Self::SUSTAINED_S {
            self.note_replan(mono_s);
            Some(span)
        } else {
            None
        }
    }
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
    last_odom_at_s: f64,
    odom_clock_origin_s: Option<f64>,
    last_odom_rel_s: f64,
    last_odom_mono_s: f64,
    pending_cloud: Option<(msg::PointCloud2, u8)>,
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
    proactive_replan: ProactiveReplanGate,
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
            last_odom_at_s: 0.0,
            odom_clock_origin_s: None,
            last_odom_rel_s: 0.0,
            last_odom_mono_s: -1.0,
            pending_cloud: None,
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
            proactive_replan: ProactiveReplanGate::default(),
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

    fn has_valid_static_map(&self) -> bool {
        !self.map_path.is_empty() && Path::new(&self.map_path).is_file()
    }

    fn is_grounded_posture(&self) -> bool {
        self.last_driver_motors_enabled == Some(false)
            || matches!(
                self.last_driver_fsm.as_str(),
                "grounded" | "damping" | "sitting" | "lying"
            )
    }

    fn live_obstacle_columns_for_plan(&self) -> Vec<[f64; 4]> {
        if self.is_grounded_posture() {
            Vec::new()
        } else {
            self.scene.live_obstacle_columns()
        }
    }

    // Prune expired out-of-range blockages and in-range blockages whose full 3D twin-cylinder
    // body footprint is now clear in ScanGridView (including dynamic predictions).
    fn prune_cleared_fsm_blockages(
        &mut self,
        mono_s: f64,
        clear_cols: Option<&[lingtu_mls_core::session::ObservedClearColumn]>,
        allow_footprint_only: bool,
    ) {
        const BLOCKAGE_TTL_S: f64 = 25.0;
        let _ = self.nav_fsm.prune_expired_blockages(mono_s, BLOCKAGE_TTL_S);
        if !self.nav_fsm.has_blockages()
            || self.scene.cloud_count() == 0
            || self.is_grounded_posture()
        {
            return;
        }
        let Some((pos, yaw)) = self.pose else {
            return;
        };
        let nav_fsm = &mut self.nav_fsm;
        self.scene
            .with_predicted_grid_view(pos, yaw, &self.geofence, true, mono_s, |view| {
                let Some(g) = view else {
                    return;
                };
                let _ = nav_fsm.prune_blockages(|r| {
                    let d_robot = (r.center_x - pos[0]).hypot(r.center_y - pos[1]);
                    if d_robot > 4.0 {
                        return true;
                    }
                    let center = [r.center_x, r.center_y, r.center_z];
                    let approach_yaw = (r.center_y - pos[1]).atan2(r.center_x - pos[0]);
                    // Keep whenever any static/side obstacle or moving prediction still touches
                    // the robot's 3D body footprint at the blocked center.
                    if !(g.pose_clear(center, approach_yaw) && g.pose_clear(center, yaw)) {
                        return true;
                    }
                    if let Some(cols) = clear_cols {
                        let tol = r.radius_xy_m + 0.25;
                        let ray_seen_free = cols
                            .iter()
                            .any(|c| (c.x - r.center_x).hypot(c.y - r.center_y) <= tol);
                        return !ray_seen_free;
                    }
                    !allow_footprint_only
                });
            });
    }

    // Feed live ray-cleared 3D columns into mls_core in memory so static obstacles
    // removed since mapping time stop blocking global routes without altering disk files.
    fn submit_live_map_clear(&mut self, mono_s: f64, force: bool) {
        if !self.has_valid_static_map() || self.scene.cloud_count() == 0 {
            return;
        }
        if (mono_s - self.last_tf_jump_mono_s) < 2.0 {
            return;
        }
        // Never mutate static map obstacles when localization is unready (e.g. restarted slamd in odometry).
        let (gate_ready, _, _) = self.evaluate_gate(now_seconds(), mono_s);
        if !gate_ready {
            let _ = self.scene.take_observed_clear_columns();
            return;
        }
        // Skip while grounded/damping or motors disabled: body Z rests on the floor
        // rather than standing at support_height_m.
        if self.is_grounded_posture() {
            let _ = self.scene.take_observed_clear_columns();
            return;
        }
        let mut columns = self.scene.take_observed_clear_columns();
        if force {
            if let Some((pos, _)) = self.pose {
                let support_h = self
                    .cfg
                    .octo_options
                    .support_height_m
                    .max(self.cfg.collision_clearance_below_m + 0.18);
                let ground_z = pos[2] - support_h;
                let (_, fresh_clear) =
                    self.scene
                        .flush_plan_columns(self.last_sensor_origin, ground_z, true, true);
                if !fresh_clear.is_empty() {
                    columns = fresh_clear;
                }
                self.last_mls_clear_s = mono_s;
            }
        }
        if !columns.is_empty() {
            self.prune_cleared_fsm_blockages(mono_s, Some(&columns), false);
            let identity = self.map_identity();
            let _ = self.planner.submit(PlanWorkerJob::ClearObserved {
                map_id: identity.map_id,
                content_epoch: identity.content_epoch,
                columns,
            });
        }
        if force || mono_s - self.last_mls_clear_s < 0.50 {
            return;
        }
        let Some((pos, _)) = self.pose else {
            return;
        };
        let support_h = self
            .cfg
            .octo_options
            .support_height_m
            .max(self.cfg.collision_clearance_below_m + 0.18);
        let ground_z = pos[2] - support_h;
        self.scene
            .request_clear_columns(self.last_sensor_origin, ground_z);
        self.last_mls_clear_s = mono_s;
    }

    fn requires_map_tf(&self) -> bool {
        self.map_frame != "odom"
            && (self.control_mode == enums::NavigationControlMode::AUTONOMY
                || self.has_valid_static_map()
                || !self.map_id.is_empty()
                || !self.map_path.is_empty())
    }

    fn map_tf_fresh(&self, mono_s: f64) -> bool {
        self.map_odom_tf.is_some()
            && self.last_map_odom_at_s > 0.0
            && (mono_s - self.last_map_odom_at_s) <= self.cfg.tf_max_age_s.max(0.1)
    }

    fn evaluate_gate(&self, now_s: f64, mono_s: f64) -> (bool, &'static str, bool) {
        let odom_fresh =
            self.pose.is_some() && (now_s - self.last_odom_at_s) <= self.cfg.odom_max_age_s;
        let map_tf_required = self.requires_map_tf() && self.last_odom_frame_id != self.map_frame;
        let (loc_ready, loc_reason, require_loc_health) = self.loc_gate.evaluate(
            self.control_mode,
            self.cfg.check_obstacle,
            self.has_valid_static_map(),
            map_tf_required,
            self.map_odom_tf.is_some(),
            self.map_tf_fresh(mono_s),
            odom_fresh,
            self.has_health_pub,
            self.cfg.require_localization_health,
            mono_s,
            self.cfg.localization_health_max_age_s,
        );
        if !loc_ready {
            return (false, loc_reason, require_loc_health);
        }
        if self.cfg.check_obstacle && self.control_mode != enums::NavigationControlMode::TELEOP {
            if self.scene.cloud_count() == 0 {
                return (false, "cloud_missing", require_loc_health);
            }
            if !self.scene.cloud_fresh(mono_s, self.cfg.cloud_max_age_s) {
                return (false, "cloud_stale", require_loc_health);
            }
        }
        (true, loc_reason, require_loc_health)
    }

    fn reset_spatial_state(
        &mut self,
        clear_map_odom: bool,
        global_path_pub: Option<&lingtu_zenoh_bus::TypedPublisher<msg::Path>>,
    ) {
        self.scene.clear();
        self.pose = None;
        self.pose_tf = None;
        self.pose_buf.clear();
        if clear_map_odom {
            self.map_odom_tf = None;
            self.last_map_odom_at_s = 0.0;
        }
        self.map_odom_buf.clear();
        self.tracker.clear();
        self.scan_local.reset();
        self.mppi_local.reset();
        self.local_esdf.invalidate();
        self.scan_plan_in_flight = None;
        self.clear_global_path(global_path_pub);
        self.last_local_path.clear();
        self.last_local_path_points = 0;
        self.last_local_reason.clear();
        self.last_plan_accepted = false;
        self.exec_grid = None;
    }

    fn cancel_active_inspection(&mut self, reason: &str, now_s: f64) {
        self.inspection_goal_dispatched = false;
        if self.inspection_exec.active() {
            if self.inspection_exec.status().state == InspectionRunState::Pausing as i32 {
                self.inspection_exec.commit_pause(now_s);
            }
            if self.inspection_exec.status().state == InspectionRunState::Cancelling as i32 {
                self.inspection_exec.commit_cancel(now_s);
            } else if self
                .inspection_exec
                .request_cancel(reason.as_bytes(), b"", now_s)
            {
                self.inspection_exec.commit_cancel(now_s);
            }
        }
    }

    fn publish_posture_req(
        &self,
        p: &PendingPosture,
        phase: i32,
        posture_req_pub: &lingtu_zenoh_bus::TypedPublisher<msg::MotionPostureRequest>,
    ) {
        let _ = posture_req_pub.publish(&msg::MotionPostureRequest {
            header: now_header("body"),
            host_boot_id: self.host_boot_id.clone(),
            producer_boot_id: self.boot_id.clone(),
            source_boottime_ns: now_boottime_ns(),
            client_id: p.client_id.clone(),
            request_id: p.request_id.clone(),
            action: p.action,
            phase,
            profile_name: p.profile_name.clone(),
            external_session_id: p.external_session_id.clone(),
        });
    }

    fn finish_pending_posture(
        &mut self,
        p: PendingPosture,
        accepted: bool,
        reason: String,
        ack_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationCommandAck>,
    ) {
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        self.nav_cmd_cache.insert(
            p.request_id.clone(),
            (p.action, accepted, reason.clone()),
            mono_s,
        );
        self.counters.command_acks += 1;
        self.last_command_accepted = accepted;
        let _ = ack_pub.publish(&msg::NavigationCommandAck {
            header: now_header("map"),
            task_id: p.task_id,
            request_id: p.request_id,
            kind: p.action,
            accepted,
            duplicate: false,
            reason,
        });
    }

    fn abort_pending_posture(
        &mut self,
        reason: &str,
        posture_req_pub: &lingtu_zenoh_bus::TypedPublisher<msg::MotionPostureRequest>,
        ack_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationCommandAck>,
    ) {
        if let Some(p) = self.pending_posture.take() {
            self.publish_posture_req(&p, 2, posture_req_pub);
            self.finish_pending_posture(p, false, reason.to_owned(), ack_pub);
        }
    }

    fn handle_posture_ack(
        &mut self,
        ack: &msg::MotionPostureAck,
        now_s: f64,
        posture_req_pub: &lingtu_zenoh_bus::TypedPublisher<msg::MotionPostureRequest>,
        ack_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationCommandAck>,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) {
        let matches = self.pending_posture.as_ref().is_some_and(|p| {
            ack.producer_boot_id == self.boot_id
                && ack.client_id == p.client_id
                && ack.request_id == p.request_id
                && ack.action == p.action
        });
        if !matches {
            return;
        }
        if !ack.final_result && ack.reason == "stop_required" {
            let need_stop = self
                .pending_posture
                .as_ref()
                .is_some_and(|p| p.phase == PosturePhase::Prepare);
            if need_stop {
                self.cancel_active_goal("posture_stop_required", goal_pub);
                self.cancel_active_segment(
                    "posture_stop_required",
                    SEGMENT_STATE_CANCELLED,
                    seg_status_pub,
                );
                self.cancel_active_inspection("posture_stop_required", now_s);
                self.operator.clear("posture_stop_required");
                self.last_teleop_cmd = LtNavTwist::default();
                self.last_final_cmd = LtNavTwist::default();
                self.smoother.reset();
                self.stop_evidence.on_stop_requested();
                if let Some(p) = self.pending_posture.as_mut() {
                    p.phase = PosturePhase::WaitZeroStop;
                    p.zero_barrier_until = Some(Instant::now() + Duration::from_millis(50));
                }
            }
            return;
        }
        if ack.final_result {
            if let Some(p) = self.pending_posture.take() {
                let reason = if ack.reason.is_empty() {
                    if ack.accepted {
                        "accepted".to_owned()
                    } else {
                        "rejected".to_owned()
                    }
                } else {
                    ack.reason.clone()
                };
                self.finish_pending_posture(p, ack.accepted, reason, ack_pub);
            }
            let _ = posture_req_pub;
        }
    }

    fn tick_posture(
        &mut self,
        posture_req_pub: &lingtu_zenoh_bus::TypedPublisher<msg::MotionPostureRequest>,
        ack_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationCommandAck>,
    ) {
        let now = Instant::now();
        let timed_out = self
            .pending_posture
            .as_ref()
            .is_some_and(|p| now.duration_since(p.started_at) >= Duration::from_secs(8));
        if timed_out {
            self.abort_pending_posture("driver_posture_timeout", posture_req_pub, ack_pub);
            return;
        }
        let mut send_phase: Option<i32> = None;
        if let Some(p) = self.pending_posture.as_mut() {
            match p.phase {
                PosturePhase::Prepare => {
                    if p.last_pub_at.elapsed() >= Duration::from_millis(150) {
                        p.last_pub_at = now;
                        send_phase = Some(0);
                    }
                }
                PosturePhase::WaitZeroStop => {
                    if p.zero_barrier_until.is_none_or(|dl| now >= dl) {
                        p.phase = PosturePhase::Commit;
                        p.last_pub_at = now;
                        send_phase = Some(1);
                    }
                }
                PosturePhase::Commit => {
                    if p.last_pub_at.elapsed() >= Duration::from_millis(150) {
                        p.last_pub_at = now;
                        send_phase = Some(1);
                    }
                }
            }
        }
        if let (Some(phase), Some(p)) = (send_phase, self.pending_posture.as_ref()) {
            self.publish_posture_req(p, phase, posture_req_pub);
        }
    }

    fn fsm_map_identity(&self) -> FsmMapIdentity {
        let m = self.map_identity();
        FsmMapIdentity {
            map_id: m.map_id,
            content_epoch: m.content_epoch,
            frame_id: m.frame_id,
        }
    }

    fn fsm_goal_for(&self, g: &ActiveGoal) -> FsmGoal {
        FsmGoal {
            task_id: g.task_id.clone(),
            request_id: g.task_id.clone(),
            active_goal_epoch: g.goal_epoch,
            map_identity: self.fsm_map_identity(),
        }
    }

    fn fsm_trigger_id_for(&self, g: &ActiveGoal) -> GoalReplanIdentity {
        GoalReplanIdentity {
            task_id: g.task_id.clone(),
            request_id: g.task_id.clone(),
            map_identity: self.fsm_map_identity(),
        }
    }

    fn cancel_pending_goal(
        &mut self,
        reason: &str,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
    ) {
        if let Some(p) = self.pending_goal.take() {
            p.cancel_flag.store(true, Ordering::SeqCst);
            self.emit_goal_status(
                goal_pub,
                &p.task_id,
                &p.request_id,
                p.goal_epoch,
                enums::NavigationGoalState::CANCELLED,
                reason,
            );
        }
    }

    fn handle_driver_control_state(
        &mut self,
        ds: &msg::DriverControlState,
        mono_s: f64,
        now_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) -> bool {
        self.stop_evidence.on_driver_state(ds, mono_s);
        if !ds.connected {
            return false;
        }
        let fsm = ds.fsm.trim().to_ascii_lowercase();
        let motors_dropped = self.last_driver_motors_enabled == Some(true) && !ds.motors_enabled;
        let posture_grounded = matches!(self.last_driver_fsm.as_str(), "standing" | "walking")
            && matches!(fsm.as_str(), "grounded" | "damping");
        let fault_entered = ds.critical_fault;
        self.last_driver_motors_enabled = Some(ds.motors_enabled);
        self.last_driver_fsm = fsm;

        if !(motors_dropped || posture_grounded || fault_entered) {
            return false;
        }
        let reason = if fault_entered {
            "driver_critical_fault"
        } else if motors_dropped {
            "driver_motors_disabled"
        } else {
            "driver_posture_grounded"
        };
        let had_active = self.active_goal.is_some()
            || self.pending_goal.is_some()
            || self.active_segment.is_some()
            || self.operator.has_authority
            || self.inspection_goal_dispatched;
        if !had_active {
            return false;
        }
        self.cancel_active_goal(reason, goal_pub);
        self.cancel_active_segment(reason, SEGMENT_STATE_CANCELLED, seg_status_pub);
        self.cancel_active_inspection(reason, now_s);
        self.operator.clear(reason);
        self.last_teleop_cmd = LtNavTwist::default();
        self.last_final_cmd = LtNavTwist::default();
        self.teleop_avoid.reset();
        self.smoother.reset();
        self.last_operator_takeover = false;
        true
    }

    fn clear_local_path(
        &mut self,
        local_path_pub: Option<&lingtu_zenoh_bus::TypedPublisher<msg::Path>>,
    ) {
        let had_published = !self.last_local_path.is_empty()
            || self.last_local_path_points > 0
            || self.last_local_path_pub_s >= 0.0;
        self.last_local_path.clear();
        self.last_local_path_points = 0;
        if had_published {
            if let Some(pub_) = local_path_pub {
                let _ = pub_.publish(&build_path_msg(&[], &self.map_frame));
                self.last_local_path_pub_s = -10.0;
            }
        }
    }

    fn clear_global_path(
        &mut self,
        global_path_pub: Option<&lingtu_zenoh_bus::TypedPublisher<msg::Path>>,
    ) {
        let had_published = !self.last_global_path.is_empty()
            || self.last_global_path_points > 0
            || self.last_global_path_published;
        self.last_global_path.clear();
        self.last_global_path_points = 0;
        if had_published {
            if let Some(pub_) = global_path_pub {
                let _ = pub_.publish(&build_path_msg(&[], &self.map_frame));
                self.last_global_path_published = false;
            } else {
                self.last_global_path_published = true;
            }
        }
    }

    fn reset_goal_executors(&mut self) {
        self.tracker.clear();
        self.scan_local.reset();
        self.mppi_local.reset();
        self.nav_fsm.reset();
        self.recovery.reset_history();
        self.blockage_gate.reset();
        self.proactive_replan.reset();
    }

    fn finish_goal_reached(
        &mut self,
        now_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        global_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
    ) -> bool {
        self.counters.goals_reached += 1;
        self.progress = 1.0;
        self.reset_goal_executors();
        self.clear_global_path(Some(global_path_pub));
        self.clear_local_path(Some(local_path_pub));
        self.recovery_state = enums::NavigationRecoveryState::IDLE;
        self.hold_reason.clear();
        if let Some(g) = self.active_goal.take() {
            self.lifecycle_state = enums::NavigationLifecycle::SUCCESS;
            self.execution_state = enums::NavigationExecutionState::REACHED;
            self.emit_goal_status(
                goal_pub,
                &g.task_id,
                &g.request_id,
                g.goal_epoch,
                enums::NavigationGoalState::REACHED,
                "reached",
            );
            if g.from_inspection {
                self.inspection_goal_dispatched = false;
                self.inspection_exec.on_goal_reached(now_s);
            }
            true
        } else {
            false
        }
    }

    fn cancel_active_goal(
        &mut self,
        reason: &str,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
    ) {
        self.cancel_pending_goal(reason, goal_pub);
        if let Some(g) = self.active_goal.take() {
            g.cancel_flag.store(true, Ordering::SeqCst);
            if g.from_inspection {
                self.inspection_goal_dispatched = false;
            }
            self.emit_goal_status(
                goal_pub,
                &g.task_id,
                &g.request_id,
                g.goal_epoch,
                enums::NavigationGoalState::CANCELLED,
                reason,
            );
        }
        self.reset_goal_executors();
        self.clear_global_path(None);
        self.clear_local_path(None);
        self.lifecycle_state = enums::NavigationLifecycle::CANCELLED;
        self.planning_state = enums::NavigationPlanningState::IDLE;
        self.execution_state = enums::NavigationExecutionState::IDLE;
        self.recovery_state = enums::NavigationRecoveryState::IDLE;
        self.progress = 0.0;
    }

    fn fail_active_goal(
        &mut self,
        reason: &str,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
    ) {
        self.cancel_pending_goal(reason, goal_pub);
        let from_insp = if let Some(g) = self.active_goal.take() {
            g.cancel_flag.store(true, Ordering::SeqCst);
            self.emit_goal_status(
                goal_pub,
                &g.task_id,
                &g.request_id,
                g.goal_epoch,
                enums::NavigationGoalState::FAILED,
                reason,
            );
            g.from_inspection
        } else {
            false
        };
        self.reset_goal_executors();
        self.clear_global_path(None);
        self.clear_local_path(None);
        self.lifecycle_state = enums::NavigationLifecycle::FAILED;
        self.planning_state = enums::NavigationPlanningState::FAILED;
        self.execution_state = enums::NavigationExecutionState::IDLE;
        self.recovery_state = enums::NavigationRecoveryState::FAILED;
        self.failure_code = reason.to_owned();
        if from_insp {
            self.inspection_goal_dispatched = false;
            self.inspection_exec
                .on_navigation_failed(reason.as_bytes(), now_seconds());
        }
    }

    fn try_local_3d_detour(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
    ) -> bool {
        if mono_s - self.last_detour_attempt_s < 0.45 {
            return false;
        }
        let Some(goal) = self.active_goal.as_ref() else {
            return false;
        };
        self.last_detour_attempt_s = mono_s;
        let goal_xyz = goal.goal_xyz;
        let goal_yaw = goal.goal_yaw;
        let align_yaw = goal.align_terminal_yaw;
        let radius = goal.acceptance_radius_m;
        let ref_path = goal.reference_path.clone();

        // Pick a rejoin point 1.5..4.5 m ahead along the reference route (or the final goal).
        let (rejoin_idx, target) = if ref_path.len() >= 2 {
            let mut closest_idx = 0usize;
            let mut best_d = f64::INFINITY;
            for (idx, p) in ref_path.iter().enumerate() {
                let d = (p[0] - pos[0]).hypot(p[1] - pos[1]);
                if d < best_d {
                    best_d = d;
                    closest_idx = idx;
                }
            }
            let mut chosen_idx = ref_path.len() - 1;
            let mut chosen_pt = *ref_path.last().unwrap();
            let mut accum = 0.0;
            let mut prev = ref_path[closest_idx];
            for (idx, &p) in ref_path.iter().enumerate().skip(closest_idx + 1) {
                let seg = (p[0] - prev[0]).hypot(p[1] - prev[1]);
                if accum + seg >= 4.5 {
                    let frac = if seg > 1e-9 {
                        ((4.5 - accum) / seg).clamp(0.0, 1.0)
                    } else {
                        1.0
                    };
                    chosen_idx = idx - 1;
                    chosen_pt = [
                        prev[0] + frac * (p[0] - prev[0]),
                        prev[1] + frac * (p[1] - prev[1]),
                        prev[2] + frac * (p[2] - prev[2]),
                    ];
                    break;
                }
                accum += seg;
                prev = p;
                if accum >= 1.5 {
                    let free = self.scene.with_grid_view(
                        pos,
                        yaw,
                        &self.geofence,
                        false,
                        |v| v.is_none_or(|g| g.pose_clear(p, yaw)),
                    );
                    if free {
                        chosen_idx = idx;
                        chosen_pt = p;
                        break;
                    }
                }
            }
            (Some(chosen_idx), chosen_pt)
        } else {
            (None, goal_xyz)
        };

        let Some(mut detour) = self.scene.plan_local_detour(pos, yaw, target, &self.geofence) else {
            return false;
        };
        if let Some(idx) = rejoin_idx {
            if idx + 1 < ref_path.len() {
                detour.extend_from_slice(&ref_path[idx + 1..]);
            }
        }
        self.last_local_path_points = detour.len();
        self.last_local_path = detour.clone();
        self.last_local_reason = "local_3d_detour".to_owned();
        let _ = local_path_pub.publish(&build_path_msg(&detour, &self.map_frame));
        self.last_local_path_pub_s = mono_s;
        self.tracker.set_path_with_yaw(
            detour,
            radius,
            self.cfg.goal_height_tolerance_m,
            Some(goal_yaw),
            align_yaw,
        );
        self.counters.local_detours += 1;
        self.execution_state = enums::NavigationExecutionState::FOLLOWING;
        true
    }

    fn submit_goal_replan(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
    ) {
        let Some(g_info) = self.active_goal.as_ref().map(|g| {
            (
                g.task_id.clone(),
                g.request_id.clone(),
                g.goal_xyz,
                g.goal_yaw,
                g.align_terminal_yaw,
                g.acceptance_radius_m,
            )
        }) else {
            return;
        };
        let (task_id, request_id, goal_xyz, goal_yaw, align_yaw, radius) = g_info;
        self.counters.replans += 1;

        if self.has_valid_static_map() {
            // Refresh ray-cleared columns and drop vacated blockages BEFORE snapshotting overlay.
            self.submit_live_map_clear(mono_s, true);
            self.prune_cleared_fsm_blockages(mono_s, None, true);
            let overlay = fsm_overlay_to_mls(
                &self
                    .nav_fsm
                    .build_overlay(self.counters.ticks, self.scene.generation()),
            );
            let goal_epoch = match self.active_goal.as_ref() {
                Some(g) => g.goal_epoch,
                None => return,
            };
            self.plan_job_seq += 1;
            let plan_job_id = self.plan_job_seq;
            let cancel_flag = Arc::new(AtomicBool::new(false));
            let job = PlanWorkerJob::PlanGoal {
                goal_epoch: plan_job_id,
                task_id: task_id.clone(),
                request_id: request_id.clone(),
                map_path: PathBuf::from(&self.map_path),
                identity: self.map_identity(),
                start: mls_pose(pos, yaw),
                goal: mls_pose(goal_xyz, goal_yaw),
                options: self.cfg.octo_options,
                no_go: self.geofence.mls_no_go_regions(),
                temporary_overlay: overlay,
                live_obstacles: self.live_obstacle_columns_for_plan(),
                cancel: Arc::clone(&cancel_flag),
            };
            if self.planner.submit(job).is_ok() {
                if let Some(g) = self.active_goal.as_mut() {
                    g.cancel_flag.store(true, Ordering::SeqCst);
                    g.plan_job_id = plan_job_id;
                    g.replan_in_flight = true;
                    g.cancel_flag = cancel_flag;
                }
                self.counters.plans_started += 1;
                self.planning_state = enums::NavigationPlanningState::PLANNING;
                self.emit_goal_status(
                    goal_pub,
                    &task_id,
                    &request_id,
                    goal_epoch,
                    enums::NavigationGoalState::PLANNING,
                    "replanning_after_blockage",
                );
            }
        } else {
            // Mapless replan: run 3D DynAStar directly over the live obstacle scene.
            let replanned = self.scene.plan_local_detour(pos, yaw, goal_xyz, &self.geofence);
            let fsm_goal = match self.active_goal.as_ref() {
                Some(g) => self.fsm_goal_for(g),
                None => return,
            };
            if let Some(pts) = replanned {
                self.last_local_path_points = pts.len();
                self.last_local_path = pts.clone();
                let _ = local_path_pub.publish(&build_path_msg(&pts, &self.map_frame));
                self.last_local_path_pub_s = mono_s;
                if let Some(g) = self.active_goal.as_mut() {
                    g.set_reference_path(pts.clone());
                    g.spline_dirty = true;
                }
                self.mppi_local.on_new_path();
                self.proactive_replan.clear_pending();
                self.tracker.set_path_with_yaw(
                    pts,
                    radius,
                    self.cfg.goal_height_tolerance_m,
                    Some(goal_yaw),
                    align_yaw,
                );
                let _ = self.nav_fsm.on_plan_done(&fsm_goal, mono_s, true);
                self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
                self.planning_state = enums::NavigationPlanningState::READY;
                self.execution_state = enums::NavigationExecutionState::FOLLOWING;
            } else {
                let dec = self.nav_fsm.on_plan_done(&fsm_goal, mono_s, false);
                self.apply_fsm_decision(&dec, pos, yaw, mono_s, goal_pub, local_path_pub);
            }
        }
    }

    fn apply_fsm_decision(
        &mut self,
        dec: &NavDecision,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
    ) {
        match dec.action {
            LT_NAV_ACTION_START_REPLAN => {
                self.submit_goal_replan(pos, yaw, mono_s, goal_pub, local_path_pub);
            }
            LT_NAV_ACTION_START_RECOVERY => {
                self.scan_local.reset();
                self.mppi_local.reset();
                self.recovery.reset();
                self.blockage_gate.clear_blocked_timer();
                self.proactive_replan.clear_pending();
                self.smoother.reset();
                self.lifecycle_state = enums::NavigationLifecycle::RECOVERING;
                self.recovery_state = enums::NavigationRecoveryState::ACTIVE;
                self.execution_state = enums::NavigationExecutionState::BLOCKED;
                self.counters.recoveries += 1;
            }
            LT_NAV_ACTION_FAIL => {
                self.counters.plans_failed += 1;
                self.fail_active_goal(&dec.reason, goal_pub);
            }
            _ => {}
        }
    }

    fn cancel_active_segment(
        &mut self,
        reason: &str,
        state: i32,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) {
        if let Some(seg) = self.active_segment.take() {
            let _ = seg_status_pub.publish(&msg::ExplorationSegmentStatus {
                header: now_header("map"),
                request_id: seg.request_id,
                state,
                session_id: seg.session_id,
                reset_epoch: seg.reset_epoch,
                generation: seg.generation,
                live: seg.live,
                reason: reason.to_owned(),
            });
        }
        self.tracker.clear();
        self.scan_local.reset();
        self.mppi_local.reset();
        if self.active_goal.is_none() {
            self.clear_global_path(None);
        }
    }

    fn emit_goal_status(
        &mut self,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        task_id: &str,
        request_id: &str,
        goal_epoch: u64,
        state: i32,
        reason: &str,
    ) {
        self.goal_event_seq += 1;
        let _ = goal_pub.publish(&msg::NavigationGoalStatus {
            header: now_header("map"),
            boot_id: self.boot_id.clone(),
            event_sequence: self.goal_event_seq,
            task_id: task_id.to_owned(),
            request_id: request_id.to_owned(),
            state,
            goal_epoch,
            reason: reason.to_owned(),
        });
    }

    #[allow(clippy::too_many_arguments)]
    fn start_goal(
        &mut self,
        task_id: String,
        request_id: String,
        goal_xyz: [f64; 3],
        goal_yaw: f64,
        align_terminal_yaw: bool,
        acceptance_radius_m: f64,
        from_inspection: bool,
        continue_motion: bool,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) -> Result<(), String> {
        if self.estop {
            return Err("estop_active".to_owned());
        }
        if self.control_mode != enums::NavigationControlMode::AUTONOMY {
            return Err(format!(
                "control_mode_not_autonomy:{}",
                control_mode_name(self.control_mode)
            ));
        }
        let now_s = now_seconds();
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        let (gate_ready, gate_reason, _) = self.evaluate_gate(now_s, mono_s);
        if !gate_ready {
            return Err(gate_reason.to_owned());
        }
        let Some((start_pos, start_yaw)) = self.pose else {
            return Err("odometry_unavailable".to_owned());
        };
        if let Some(zone) = self.geofence.violated_zone(goal_xyz[0], goal_xyz[1]) {
            return Err(format!("goal_in_geofence:{zone}"));
        }
        if !from_inspection && self.inspection_exec.active() {
            self.cancel_active_inspection("superseded_by_new_goal", now_s);
        }

        let radius = if acceptance_radius_m.is_finite() && acceptance_radius_m > 0.01 {
            acceptance_radius_m
        } else {
            self.cfg.goal_reached_m
        };
        let start_to_goal_xy = (goal_xyz[0] - start_pos[0]).hypot(goal_xyz[1] - start_pos[1]);
        let keep_running = continue_motion
            && self.active_goal.is_some()
            && !self.nav_fsm.recovering()
            && self.tracker.has_path();

        self.cancel_active_segment("preempted_by_goal", SEGMENT_STATE_CANCELLED, seg_status_pub);
        if keep_running {
            self.cancel_pending_goal("superseded_by_new_goal", goal_pub);
        } else {
            self.cancel_pending_goal("superseded_by_new_goal", goal_pub);
            if let Some(prev) = self.active_goal.take() {
                prev.cancel_flag.store(true, Ordering::SeqCst);
                self.emit_goal_status(
                    goal_pub,
                    &prev.task_id,
                    &prev.request_id,
                    prev.goal_epoch,
                    enums::NavigationGoalState::CANCELLED,
                    "superseded_by_new_goal",
                );
            }
            self.reset_goal_executors();
            self.clear_global_path(Some(path_pub));
            self.recovery_state = enums::NavigationRecoveryState::IDLE;
        }

        self.goal_epoch_seq += 1;
        let goal_epoch = self.goal_epoch_seq;
        self.plan_job_seq += 1;
        let plan_job_id = self.plan_job_seq;
        let cancel_flag = Arc::new(AtomicBool::new(false));

        self.emit_goal_status(
            goal_pub,
            &task_id,
            &request_id,
            goal_epoch,
            enums::NavigationGoalState::PLANNING,
            "planning",
        );

        if self.has_valid_static_map() {
            let clear_mono_s = self.start_instant.elapsed().as_secs_f64();
            self.submit_live_map_clear(clear_mono_s, true);
            self.counters.plans_started += 1;
            let job = PlanWorkerJob::PlanGoal {
                goal_epoch: plan_job_id,
                task_id: task_id.clone(),
                request_id: request_id.clone(),
                map_path: PathBuf::from(&self.map_path),
                identity: self.map_identity(),
                start: mls_pose(start_pos, start_yaw),
                goal: mls_pose(goal_xyz, goal_yaw),
                options: self.cfg.octo_options,
                no_go: self.geofence.mls_no_go_regions(),
                temporary_overlay: TemporaryOverlay::default(),
                live_obstacles: self.live_obstacle_columns_for_plan(),
                cancel: Arc::clone(&cancel_flag),
            };
            self.planner.submit(job)?;
            let new_goal = ActiveGoal {
                task_id,
                request_id,
                goal_epoch,
                plan_job_id,
                goal_xyz,
                goal_yaw,
                align_terminal_yaw,
                acceptance_radius_m: radius,
                paused: false,
                planning: true,
                replan_in_flight: false,
                spline_dirty: true,
                from_inspection,
                reference_path: Vec::new(),
                reference_path_flat: Vec::new(),
                cancel_flag,
            };
            if keep_running {
                self.pending_goal = Some(new_goal);
            } else {
                self.active_goal = Some(new_goal);
                self.lifecycle_state = enums::NavigationLifecycle::PLANNING;
                self.planning_state = enums::NavigationPlanningState::PLANNING;
                self.execution_state = enums::NavigationExecutionState::IDLE;
                self.failure_code.clear();
            }
        } else {
            // Open-space / mapless 3D path checked against geofence & live 3D LocalObstacleMap.
            if let Some(zone) = self
                .geofence
                .segment_violates([start_pos[0], start_pos[1]], [goal_xyz[0], goal_xyz[1]])
                .map(str::to_owned)
            {
                let reason = format!("path_in_geofence:{zone}");
                self.emit_goal_status(
                    goal_pub,
                    &task_id,
                    &request_id,
                    goal_epoch,
                    enums::NavigationGoalState::FAILED,
                    &reason,
                );
                return Err(reason);
            }
            let straight = sample_straight_line(start_pos, goal_xyz, 0.35);
            let waypoints = if start_to_goal_xy > radius
                && self.scene.path_segment_blocked(
                    start_pos,
                    start_yaw,
                    &straight,
                    0,
                    start_to_goal_xy.min(4.5),
                    &self.geofence,
                ) {
                let (detour_target, tail_idx) = if start_to_goal_xy <= 4.5 {
                    (goal_xyz, None)
                } else {
                    let idx = straight
                        .iter()
                        .enumerate()
                        .min_by(|(_, a), (_, b)| {
                            let da = ((a[0] - start_pos[0]).hypot(a[1] - start_pos[1]) - 4.5).abs();
                            let db = ((b[0] - start_pos[0]).hypot(b[1] - start_pos[1]) - 4.5).abs();
                            da.total_cmp(&db)
                        })
                        .map(|(i, _)| i)
                        .unwrap_or(straight.len() - 1);
                    (straight[idx], Some(idx + 1))
                };
                let Some(mut detour) =
                    self.scene
                        .plan_local_detour(start_pos, start_yaw, detour_target, &self.geofence)
                else {
                    let reason = "path_blocked_by_obstacle".to_owned();
                    self.emit_goal_status(
                        goal_pub,
                        &task_id,
                        &request_id,
                        goal_epoch,
                        enums::NavigationGoalState::FAILED,
                        &reason,
                    );
                    return Err(reason);
                };
                if let Some(idx) = tail_idx {
                    if idx < straight.len() {
                        detour.extend_from_slice(&straight[idx..]);
                    }
                }
                detour
            } else {
                straight
            };
            if keep_running {
                if let Some(prev) = self.active_goal.take() {
                    prev.cancel_flag.store(true, Ordering::SeqCst);
                    self.emit_goal_status(
                        goal_pub,
                        &prev.task_id,
                        &prev.request_id,
                        prev.goal_epoch,
                        enums::NavigationGoalState::CANCELLED,
                        "superseded_by_new_goal",
                    );
                }
            }
            self.last_plan_accepted = true;
            self.mppi_local.on_new_path();
            self.proactive_replan.clear_pending();
            self.last_global_path_points = waypoints.len();
            self.last_global_path = waypoints.clone();
            self.last_local_path_points = self.last_local_path_points.max(waypoints.len());
            if self.last_local_path.is_empty() {
                self.last_local_path = waypoints.clone();
            }
            let _ = path_pub.publish(&build_path_msg(&waypoints, &self.map_frame));
            self.last_global_path_published = true;
            self.tracker.set_path_with_yaw(
                waypoints.clone(),
                radius,
                self.cfg.goal_height_tolerance_m,
                Some(goal_yaw),
                align_terminal_yaw,
            );
            let goal = ActiveGoal {
                task_id: task_id.clone(),
                request_id: request_id.clone(),
                goal_epoch,
                plan_job_id,
                goal_xyz,
                goal_yaw,
                align_terminal_yaw,
                acceptance_radius_m: radius,
                paused: false,
                planning: false,
                replan_in_flight: false,
                spline_dirty: true,
                from_inspection,
                reference_path_flat: flatten_path_xyz(&waypoints),
                reference_path: waypoints,
                cancel_flag,
            };
            let fsm_goal = self.fsm_goal_for(&goal);
            let _ = self.nav_fsm.observe_goal(&fsm_goal, mono_s);
            self.active_goal = Some(goal);
            self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
            self.planning_state = enums::NavigationPlanningState::READY;
            self.execution_state = enums::NavigationExecutionState::FOLLOWING;
            self.recovery_state = enums::NavigationRecoveryState::IDLE;
            self.failure_code.clear();
            self.emit_goal_status(
                goal_pub,
                &task_id,
                &request_id,
                goal_epoch,
                enums::NavigationGoalState::PATH_ACTIVE,
                "path_active",
            );
        }
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    fn handle_nav_command(
        &mut self,
        req: &msg::NavigationCommandRequest,
        now_s: f64,
        ack_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationCommandAck>,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
        posture_req_pub: &lingtu_zenoh_bus::TypedPublisher<msg::MotionPostureRequest>,
    ) {
        self.counters.nav_cmd_rx += 1;
        let mono_s = self.start_instant.elapsed().as_secs_f64();

        if !req.request_id.is_empty() {
            if let Some((cached_kind, cached_ok, cached_reason)) =
                self.nav_cmd_cache.get(&req.request_id, mono_s).cloned()
            {
                let (accepted, duplicate, reason) = if cached_kind == req.kind {
                    (cached_ok, true, cached_reason)
                } else {
                    (false, false, "request_id_conflict".to_owned())
                };
                self.counters.command_acks += 1;
                self.last_command_accepted = accepted;
                let _ = ack_pub.publish(&msg::NavigationCommandAck {
                    header: now_header("map"),
                    task_id: req.task_id.clone(),
                    request_id: req.request_id.clone(),
                    kind: req.kind,
                    accepted,
                    duplicate,
                    reason,
                });
                return;
            }
            if self
                .pending_posture
                .as_ref()
                .is_some_and(|p| p.request_id == req.request_id && p.action == req.kind)
            {
                // Retried while the correlated driver posture transition is still in flight.
                return;
            }
        }

        let (accepted, reason) = match req.kind {
            enums::NavigationCommandKind::GOAL => {
                let goal_xyz = [
                    req.goal.position.x,
                    req.goal.position.y,
                    req.goal.position.z,
                ];
                if !goal_xyz.iter().all(|v| v.is_finite()) {
                    (false, "non_finite_goal".to_owned())
                } else {
                    if req.max_speed_mps.is_finite() && req.max_speed_mps > 0.0 {
                        self.task_speed_limit = Some(req.max_speed_mps);
                    }
                    if !req.map_path.is_empty() {
                        self.map_path = req.map_path.clone();
                    }
                    if !req.map_id.is_empty() {
                        self.map_id = req.map_id.clone();
                    }
                    if req.map_content_epoch > 0 {
                        self.map_content_epoch = req.map_content_epoch;
                    }
                    let yaw = yaw_from_quat(&req.goal.orientation);
                    let radius = if req.acceptance_radius_m.is_finite()
                        && req.acceptance_radius_m > 0.01
                    {
                        req.acceptance_radius_m
                    } else {
                        self.cfg.goal_reached_m
                    };
                    // Untagged single-click goals carry a default yaw=0; only align terminal yaw
                    // on continue_motion or pure in-place rotation goals.
                    let align_terminal_yaw = req.continue_motion
                        || self.pose.is_some_and(|(p, _)| {
                            (goal_xyz[0] - p[0]).hypot(goal_xyz[1] - p[1]) <= radius
                        });
                    match self.start_goal(
                        req.task_id.clone(),
                        req.request_id.clone(),
                        goal_xyz,
                        yaw,
                        align_terminal_yaw,
                        req.acceptance_radius_m,
                        false,
                        req.continue_motion,
                        goal_pub,
                        path_pub,
                        seg_status_pub,
                    ) {
                        Ok(()) => (true, "accepted".to_owned()),
                        Err(e) => (false, e),
                    }
                }
            }
            enums::NavigationCommandKind::TASK_CANCEL => {
                if !req.task_id.is_empty()
                    && self
                        .pending_goal
                        .as_ref()
                        .is_some_and(|p| p.task_id == req.task_id)
                    && self
                        .active_goal
                        .as_ref()
                        .is_none_or(|a| a.task_id != req.task_id)
                {
                    self.cancel_pending_goal("cancelled_by_command", goal_pub);
                } else {
                    let cancel_insp = req.task_id.is_empty()
                        || self.active_goal.as_ref().is_some_and(|g| g.from_inspection)
                        || (self.inspection_exec.active()
                            && self.inspection_exec.status().task_id == req.task_id.as_bytes());
                    self.cancel_active_goal("cancelled_by_command", goal_pub);
                    self.cancel_active_segment(
                        "cancelled_by_command",
                        SEGMENT_STATE_CANCELLED,
                        seg_status_pub,
                    );
                    if cancel_insp {
                        self.cancel_active_inspection("cancelled_by_command", now_s);
                    }
                    self.smoother.reset();
                }
                (true, "cancelled".to_owned())
            }
            enums::NavigationCommandKind::STOP => {
                self.cancel_active_goal("stopped_by_command", goal_pub);
                self.cancel_active_segment(
                    "stopped_by_command",
                    SEGMENT_STATE_CANCELLED,
                    seg_status_pub,
                );
                self.cancel_active_inspection("stopped_by_command", now_s);
                self.operator.clear("stop_command");
                self.last_teleop_cmd = LtNavTwist::default();
                self.last_final_cmd = LtNavTwist::default();
                self.smoother.reset();
                self.stop_evidence.on_stop_requested();
                (true, "stopped".to_owned())
            }
            enums::NavigationCommandKind::ESTOP => {
                self.estop = true;
                save_estop_latch(self.cfg.estop_latch_file.as_deref(), true);
                if self
                    .pending_posture
                    .as_ref()
                    .is_some_and(|p| p.action != enums::NavigationCommandKind::DISABLE_MOTORS)
                {
                    self.abort_pending_posture("estop_active", posture_req_pub, ack_pub);
                }
                self.cancel_active_goal("estop", goal_pub);
                self.cancel_active_segment("estop", SEGMENT_STATE_CANCELLED, seg_status_pub);
                self.cancel_active_inspection("estop", now_s);
                self.operator.clear("estop");
                self.last_teleop_cmd = LtNavTwist::default();
                self.last_final_cmd = LtNavTwist::default();
                self.smoother.reset();
                self.stop_evidence.on_stop_requested();
                self.hold_reason = "estop_latched".to_owned();
                (true, "estop_latched".to_owned())
            }
            enums::NavigationCommandKind::CLEAR_ESTOP => {
                self.estop = false;
                save_estop_latch(self.cfg.estop_latch_file.as_deref(), false);
                self.operator.clear("estop_cleared");
                self.last_teleop_cmd = LtNavTwist::default();
                self.last_final_cmd = LtNavTwist::default();
                self.smoother.reset();
                if self.hold_reason == "estop_latched" {
                    self.hold_reason.clear();
                }
                (true, "estop_cleared".to_owned())
            }
            enums::NavigationCommandKind::PAUSE_TASK => {
                if let Some(g) = self.active_goal.as_mut() {
                    g.paused = true;
                    let tid = g.task_id.clone();
                    let rid = g.request_id.clone();
                    let ep = g.goal_epoch;
                    let busy = g.planning || g.replan_in_flight;
                    let _ = self.nav_fsm.sync_paused(true, mono_s, busy);
                    self.scan_local.reset();
                    self.mppi_local.reset();
                    self.smoother.reset();
                    self.recovery.reset();
                    self.blockage_gate.reset();
                    self.proactive_replan.reset();
                    self.lifecycle_state = enums::NavigationLifecycle::PAUSED;
                    self.recovery_state = enums::NavigationRecoveryState::IDLE;
                    self.emit_goal_status(
                        goal_pub,
                        &tid,
                        &rid,
                        ep,
                        enums::NavigationGoalState::PAUSED,
                        "paused",
                    );
                    (true, "paused".to_owned())
                } else {
                    (false, "no_active_goal".to_owned())
                }
            }
            enums::NavigationCommandKind::RESUME_TASK => {
                if self.estop {
                    (false, "estop_active".to_owned())
                } else if self.active_goal.is_some() {
                    let (tid, rid, ep, fsm_goal) = {
                        let g = self.active_goal.as_mut().unwrap();
                        g.paused = false;
                        (
                            g.task_id.clone(),
                            g.request_id.clone(),
                            g.goal_epoch,
                            FsmGoal {
                                task_id: g.task_id.clone(),
                                request_id: g.task_id.clone(),
                                active_goal_epoch: g.goal_epoch,
                                map_identity: self.fsm_map_identity(),
                            },
                        )
                    };
                    let _ = self.nav_fsm.observe_goal(&fsm_goal, mono_s);
                    self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
                    self.emit_goal_status(
                        goal_pub,
                        &tid,
                        &rid,
                        ep,
                        enums::NavigationGoalState::PATH_ACTIVE,
                        "resumed",
                    );
                    (true, "resumed".to_owned())
                } else {
                    (false, "no_active_goal".to_owned())
                }
            }
            enums::NavigationCommandKind::TASK_SPEED_LIMIT => {
                if req.max_speed_mps.is_finite() && req.max_speed_mps > 0.0 {
                    self.task_speed_limit = Some(req.max_speed_mps);
                    (true, "speed_limit_updated".to_owned())
                } else if req.max_speed_mps == 0.0 {
                    self.task_speed_limit = None;
                    (true, "speed_limit_cleared".to_owned())
                } else {
                    (false, "invalid_speed_limit".to_owned())
                }
            }
            enums::NavigationCommandKind::CONFIGURE_MODE => {
                if self.estop {
                    (false, "estop_active".to_owned())
                } else {
                    let target_mode = req.control_mode;
                    if matches!(
                        target_mode,
                        enums::NavigationControlMode::AUTONOMY
                            | enums::NavigationControlMode::TELEOP
                            | enums::NavigationControlMode::TELEOP_AVOID
                    ) {
                        // Atomically stop active motion & drop stale spatial state before applying new mode/map bindings.
                        self.cancel_active_goal("mode_switched", goal_pub);
                        self.cancel_active_segment(
                            "mode_switched",
                            SEGMENT_STATE_CANCELLED,
                            seg_status_pub,
                        );
                        self.cancel_active_inspection("mode_switched", now_s);
                        self.operator.clear("mode_switched");
                        self.last_teleop_cmd = LtNavTwist::default();
                        self.last_final_cmd = LtNavTwist::default();
                        self.smoother.reset();
                        self.stop_evidence.on_stop_requested();
                        self.reset_spatial_state(true, Some(path_pub));
                        self.loc_gate.on_mode_switch();
                        self.control_mode = target_mode;
                        self.cfg.teleop_local_planner = match target_mode {
                            enums::NavigationControlMode::TELEOP => false,
                            enums::NavigationControlMode::TELEOP_AVOID => true,
                            _ => req.teleop_local_planner,
                        };
                        // Replace/clear map identity on full mode switches (mode_name set, non-autonomy,
                        // or explicit map fields), while allowing bare CLI `mode autonomy` to keep `--map`.
                        let replace_map = !req.profile_name.is_empty()
                            || !req.map_path.is_empty()
                            || !req.map_id.is_empty()
                            || target_mode != enums::NavigationControlMode::AUTONOMY;
                        if replace_map {
                            self.map_path = req.map_path.clone();
                            self.map_id = req.map_id.clone();
                            self.map_content_epoch = req.map_content_epoch;
                            self.map_frame = if req.map_frame.is_empty() {
                                "map".to_owned()
                            } else {
                                req.map_frame.clone()
                            };
                        }
                        if self.has_valid_static_map() {
                            let _ = self.planner.submit(PlanWorkerJob::Prewarm {
                                request_id: req.request_id.clone(),
                                map_path: PathBuf::from(&self.map_path),
                                identity: self.map_identity(),
                                options: self.cfg.octo_options,
                            });
                        }
                        self.authority_label = control_mode_name(target_mode).to_owned();
                        (true, format!("mode:{}", control_mode_name(target_mode)))
                    } else {
                        (false, "invalid_control_mode".to_owned())
                    }
                }
            }
            enums::NavigationCommandKind::RESUME_AUTONOMY => {
                if self.estop {
                    (false, "estop_active".to_owned())
                } else {
                    // Release operator takeover and transient holds without overriding control_mode.
                    self.operator.clear("resume_autonomy");
                    if self.hold_reason != "estop_latched" {
                        self.hold_reason.clear();
                    }
                    self.authority_label = control_mode_name(self.control_mode).to_owned();
                    (true, "autonomy_resumed".to_owned())
                }
            }
            enums::NavigationCommandKind::PREWARM_MAP => {
                if !req.map_path.is_empty() {
                    self.map_path = req.map_path.clone();
                }
                if !req.map_id.is_empty() {
                    self.map_id = req.map_id.clone();
                }
                if req.map_content_epoch > 0 {
                    self.map_content_epoch = req.map_content_epoch;
                }
                if !req.map_frame.is_empty() {
                    self.map_frame = req.map_frame.clone();
                }
                if self.has_valid_static_map() {
                    let _ = self.planner.submit(PlanWorkerJob::Prewarm {
                        request_id: req.request_id.clone(),
                        map_path: PathBuf::from(&self.map_path),
                        identity: self.map_identity(),
                        options: self.cfg.octo_options,
                    });
                    (true, "prewarm_scheduled".to_owned())
                } else {
                    (false, "map_path_missing".to_owned())
                }
            }
            enums::NavigationCommandKind::SELECT_PLANNER => {
                if req.local_planner.is_empty() || req.local_planner.eq_ignore_ascii_case("scan") {
                    (true, "scan".to_owned())
                } else {
                    (false, "only_scan_supported".to_owned())
                }
            }
            enums::NavigationCommandKind::STAND
            | enums::NavigationCommandKind::SIT
            | enums::NavigationCommandKind::ENABLE_MOTORS
            | enums::NavigationCommandKind::DISABLE_MOTORS
            | enums::NavigationCommandKind::SWITCH_PROFILE
            | enums::NavigationCommandKind::ENTER_EXTERNAL
            | enums::NavigationCommandKind::EXIT_EXTERNAL
            | enums::NavigationCommandKind::ENABLE_EXTERNAL => {
                let allow_under_estop = matches!(
                    req.kind,
                    enums::NavigationCommandKind::DISABLE_MOTORS
                        | enums::NavigationCommandKind::EXIT_EXTERNAL
                );
                if self.estop && !allow_under_estop {
                    (false, "estop_active".to_owned())
                } else if req.request_id.trim().is_empty() {
                    (false, "empty_request_id".to_owned())
                } else if posture_req_pub.matched_subscribers() == 0 {
                    // Fail closed: never report accepted:true without a live driver consumer.
                    (false, "driver_posture_unavailable".to_owned())
                } else if self.pending_posture.is_some() {
                    (false, "posture_request_in_progress".to_owned())
                } else {
                    if matches!(
                        req.kind,
                        enums::NavigationCommandKind::DISABLE_MOTORS
                            | enums::NavigationCommandKind::ENTER_EXTERNAL
                    ) {
                        self.cancel_active_goal("posture_command", goal_pub);
                        self.cancel_active_segment(
                            "posture_command",
                            SEGMENT_STATE_CANCELLED,
                            seg_status_pub,
                        );
                        self.cancel_active_inspection("posture_command", now_s);
                        self.operator.clear("posture_command");
                        self.last_teleop_cmd = LtNavTwist::default();
                        self.last_final_cmd = LtNavTwist::default();
                        self.smoother.reset();
                        self.stop_evidence.on_stop_requested();
                    }
                    let client_id = if req.client_id.trim().is_empty() {
                        self.boot_id.clone()
                    } else {
                        req.client_id.clone()
                    };
                    let now = Instant::now();
                    let pending = PendingPosture {
                        task_id: req.task_id.clone(),
                        request_id: req.request_id.clone(),
                        client_id,
                        action: req.kind,
                        profile_name: req.profile_name.clone(),
                        external_session_id: req.external_session_id.clone(),
                        phase: PosturePhase::Prepare,
                        started_at: now,
                        last_pub_at: now,
                        zero_barrier_until: None,
                    };
                    self.publish_posture_req(&pending, 0, posture_req_pub);
                    self.pending_posture = Some(pending);
                    return;
                }
            }
            _ => (false, "unsupported_command_kind".to_owned()),
        };

        if !req.request_id.is_empty() {
            self.nav_cmd_cache.insert(
                req.request_id.clone(),
                (req.kind, accepted, reason.clone()),
                mono_s,
            );
        }
        self.counters.command_acks += 1;
        self.last_command_accepted = accepted;
        let _ = ack_pub.publish(&msg::NavigationCommandAck {
            header: now_header("map"),
            task_id: req.task_id.clone(),
            request_id: req.request_id.clone(),
            kind: req.kind,
            accepted,
            duplicate: false,
            reason,
        });
    }

    fn handle_segment_request(
        &mut self,
        req: &msg::ExplorationSegmentRequest,
        now_s: f64,
        ack_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentAck>,
        status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
    ) {
        self.counters.segment_rx += 1;
        if req.kind == SEGMENT_CMD_CANCEL {
            let (gen, live) = self
                .active_segment
                .as_ref()
                .map(|s| (s.generation, s.live))
                .unwrap_or((req.minimum_generation, true));
            self.cancel_active_segment("cancelled", SEGMENT_STATE_CANCELLED, status_pub);
            let _ = ack_pub.publish(&msg::ExplorationSegmentAck {
                header: now_header("map"),
                request_id: req.request_id.clone(),
                kind: req.kind,
                accepted: true,
                session_id: req.session_id.clone(),
                reset_epoch: req.reset_epoch,
                generation: gen,
                live,
                reason: "cancelled".to_owned(),
            });
            return;
        }
        if req.kind != SEGMENT_CMD_EXECUTE {
            let _ = ack_pub.publish(&msg::ExplorationSegmentAck {
                header: now_header("map"),
                request_id: req.request_id.clone(),
                kind: req.kind,
                accepted: false,
                session_id: req.session_id.clone(),
                reset_epoch: req.reset_epoch,
                generation: 0,
                live: false,
                reason: "unknown_segment_kind".to_owned(),
            });
            return;
        }

        let reject = |reason: &str, gen: u64, live: bool, stale: bool| {
            let _ = ack_pub.publish(&msg::ExplorationSegmentAck {
                header: now_header("map"),
                request_id: req.request_id.clone(),
                kind: req.kind,
                accepted: false,
                session_id: req.session_id.clone(),
                reset_epoch: req.reset_epoch,
                generation: gen,
                live,
                reason: reason.to_owned(),
            });
            if stale {
                let _ = status_pub.publish(&msg::ExplorationSegmentStatus {
                    header: now_header("map"),
                    request_id: req.request_id.clone(),
                    state: SEGMENT_STATE_STALE_BINDING,
                    session_id: req.session_id.clone(),
                    reset_epoch: req.reset_epoch,
                    generation: gen,
                    live,
                    reason: reason.to_owned(),
                });
            }
        };

        if self.estop {
            reject("estop_active", 0, false, false);
            return;
        }
        if self.control_mode != enums::NavigationControlMode::AUTONOMY {
            reject("control_mode_not_autonomy", 0, false, false);
            return;
        }
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        let (gate_ready, gate_reason, _) = self.evaluate_gate(now_s, mono_s);
        if !gate_ready {
            reject(gate_reason, 0, false, false);
            return;
        }
        let Some((pose_pos, _)) = self.pose else {
            reject("odometry_unavailable", 0, false, false);
            return;
        };
        let Some((grid, grid_at)) = self.exec_grid.as_ref() else {
            reject("execution_grid_missing", 0, false, false);
            return;
        };
        if now_s - *grid_at > self.cfg.segment_map_max_age_s {
            reject("execution_grid_stale", grid.generation, grid.live, true);
            return;
        }
        if (!req.session_id.is_empty() && grid.session_id != req.session_id)
            || grid.reset_epoch != req.reset_epoch
            || grid.generation < req.minimum_generation
        {
            reject("binding_mismatch", grid.generation, grid.live, true);
            return;
        }

        let target_xy = [req.target.position.x, req.target.position.y];
        match plan_execution_segment(
            grid,
            pose_pos,
            target_xy,
            self.cfg.segment_risk_stop,
            self.cfg.segment_max_distance_m,
        ) {
            Ok(waypoints) => {
                let gen = grid.generation;
                let live = grid.live;
                let session_id = grid.session_id.clone();
                let reset_epoch = grid.reset_epoch;
                self.cancel_active_goal("preempted_by_segment", goal_pub);
                self.cancel_active_inspection("preempted_by_segment", now_s);
                self.last_plan_accepted = true;
                self.mppi_local.on_new_path();
                self.proactive_replan.clear_pending();
                self.last_global_path_points = waypoints.len();
            self.last_global_path = waypoints.clone();
            self.last_local_path_points = self.last_local_path_points.max(waypoints.len());
            if self.last_local_path.is_empty() {
                self.last_local_path = waypoints.clone();
            }
            let _ = path_pub.publish(&build_path_msg(&waypoints, &self.map_frame));
                self.tracker.set_path(
                    waypoints,
                    self.cfg.goal_reached_m,
                    self.cfg.goal_height_tolerance_m,
                );
                self.active_segment = Some(ActiveSegment {
                    request_id: req.request_id.clone(),
                    session_id: session_id.clone(),
                    reset_epoch,
                    generation: gen,
                    live,
                });
                self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
                self.planning_state = enums::NavigationPlanningState::READY;
                self.execution_state = enums::NavigationExecutionState::FOLLOWING;
                let _ = ack_pub.publish(&msg::ExplorationSegmentAck {
                    header: now_header("map"),
                    request_id: req.request_id.clone(),
                    kind: req.kind,
                    accepted: true,
                    session_id: session_id.clone(),
                    reset_epoch,
                    generation: gen,
                    live,
                    reason: "accepted".to_owned(),
                });
                let _ = status_pub.publish(&msg::ExplorationSegmentStatus {
                    header: now_header("map"),
                    request_id: req.request_id.clone(),
                    state: SEGMENT_STATE_ACCEPTED,
                    session_id: session_id.clone(),
                    reset_epoch,
                    generation: gen,
                    live,
                    reason: "accepted".to_owned(),
                });
                let _ = status_pub.publish(&msg::ExplorationSegmentStatus {
                    header: now_header("map"),
                    request_id: req.request_id.clone(),
                    state: SEGMENT_STATE_EXECUTING,
                    session_id,
                    reset_epoch,
                    generation: gen,
                    live,
                    reason: "executing".to_owned(),
                });
            }
            Err(reason) => {
                let gen = grid.generation;
                let live = grid.live;
                let _ = ack_pub.publish(&msg::ExplorationSegmentAck {
                    header: now_header("map"),
                    request_id: req.request_id.clone(),
                    kind: req.kind,
                    accepted: false,
                    session_id: req.session_id.clone(),
                    reset_epoch: req.reset_epoch,
                    generation: gen,
                    live,
                    reason: reason.clone(),
                });
                let _ = status_pub.publish(&msg::ExplorationSegmentStatus {
                    header: now_header("map"),
                    request_id: req.request_id.clone(),
                    state: SEGMENT_STATE_FAILED,
                    session_id: req.session_id.clone(),
                    reset_epoch: req.reset_epoch,
                    generation: gen,
                    live,
                    reason,
                });
            }
        }
    }

    fn drain_planner_replies(
        &mut self,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        plan_result_pub: &lingtu_zenoh_bus::TypedPublisher<msg::PlanResult>,
    ) {
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        while let Some(reply) = self.planner.try_recv() {
            match reply {
                PlanWorkerReply::Prewarmed { .. } => {}
                PlanWorkerReply::QueryPlanned {
                    request_id,
                    start,
                    goal,
                    result,
                } => {
                    let msg_out = match result {
                        Ok(pr) => {
                            let ok = pr.ok && pr.reached_goal && !pr.path.is_empty();
                            let reason = if ok {
                                "ok".to_owned()
                            } else if !pr.failure_reason.is_empty() {
                                pr.failure_reason
                            } else if pr.ok && !pr.reached_goal {
                                "goal_unreachable".to_owned()
                            } else {
                                "empty_path".to_owned()
                            };
                            msg::PlanResult {
                                header: now_header(&self.map_frame),
                                request_id,
                                feasible: ok,
                                start_valid: pr.ok,
                                reason,
                                elapsed_ms: pr.elapsed_ms,
                                planner: "octoplanner3d_rs".to_owned(),
                                start: msg::Point {
                                    x: start[0],
                                    y: start[1],
                                    z: start[2],
                                },
                                goal: msg::Point {
                                    x: goal[0],
                                    y: goal[1],
                                    z: goal[2],
                                },
                                path: if ok {
                                    pr.path
                                        .iter()
                                        .map(|p| msg::Point {
                                            x: p.point.x,
                                            y: p.point.y,
                                            z: p.point.z,
                                        })
                                        .collect()
                                } else {
                                    Vec::new()
                                },
                            }
                        }
                        Err(e) => msg::PlanResult {
                            header: now_header(&self.map_frame),
                            request_id,
                            feasible: false,
                            start_valid: false,
                            reason: e,
                            elapsed_ms: 0.0,
                            planner: "octoplanner3d_rs".to_owned(),
                            start: msg::Point {
                                x: start[0],
                                y: start[1],
                                z: start[2],
                            },
                            goal: msg::Point {
                                x: goal[0],
                                y: goal[1],
                                z: goal[2],
                            },
                            path: Vec::new(),
                        },
                    };
                    let _ = plan_result_pub.publish(&msg_out);
                }
                PlanWorkerReply::GoalPlanned {
                    goal_epoch: plan_job_id,
                    task_id,
                    request_id,
                    result,
                } => {
                    // Check background `continue_motion` replacement goal first.
                    if self
                        .pending_goal
                        .as_ref()
                        .is_some_and(|p| p.plan_job_id == plan_job_id)
                    {
                        let mut pending = self.pending_goal.take().unwrap();
                        let goal_epoch = pending.goal_epoch;
                        match result {
                            Ok(pr) if pr.ok && pr.reached_goal && !pr.path.is_empty() => {
                                self.counters.plans_succeeded += 1;
                                let pts: Vec<[f64; 3]> = pr
                                    .path
                                    .iter()
                                    .map(|p| [p.point.x, p.point.y, p.point.z])
                                    .collect();
                                if let Some(&last) = pts.last() {
                                    pending.goal_xyz = last;
                                }
                                if let Some(prev) = self.active_goal.take() {
                                    prev.cancel_flag.store(true, Ordering::SeqCst);
                                    self.emit_goal_status(
                                        goal_pub,
                                        &prev.task_id,
                                        &prev.request_id,
                                        prev.goal_epoch,
                                        enums::NavigationGoalState::CANCELLED,
                                        "superseded_by_new_goal",
                                    );
                                }
                                self.last_plan_accepted = true;
                                self.mppi_local.on_new_path();
                                self.proactive_replan.clear_pending();
                                self.last_global_path_points = pts.len();
                                self.last_global_path = pts.clone();
                                let _ = path_pub.publish(&build_path_msg(&pts, &self.map_frame));
                                self.last_global_path_published = true;
                                self.tracker.set_path_with_yaw(
                                    pts.clone(),
                                    pending.acceptance_radius_m,
                                    self.cfg.goal_height_tolerance_m,
                                    Some(pending.goal_yaw),
                                    pending.align_terminal_yaw,
                                );
                                pending.planning = false;
                                pending.spline_dirty = true;
                                pending.set_reference_path(pts);
                                let fsm_goal = self.fsm_goal_for(&pending);
                                let _ = self.nav_fsm.observe_goal(&fsm_goal, mono_s);
                                self.active_goal = Some(pending);
                                self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
                                self.planning_state = enums::NavigationPlanningState::READY;
                                self.execution_state = enums::NavigationExecutionState::FOLLOWING;
                                self.recovery_state = enums::NavigationRecoveryState::IDLE;
                                self.failure_code.clear();
                                self.emit_goal_status(
                                    goal_pub,
                                    &task_id,
                                    &request_id,
                                    goal_epoch,
                                    enums::NavigationGoalState::PATH_ACTIVE,
                                    "path_active",
                                );
                            }
                            Ok(pr) => {
                                self.counters.plans_failed += 1;
                                let reason = if !pr.failure_reason.is_empty() {
                                    pr.failure_reason
                                } else if pr.ok && !pr.reached_goal {
                                    "goal_unreachable".to_owned()
                                } else {
                                    "plan_failed".to_owned()
                                };
                                self.emit_goal_status(
                                    goal_pub,
                                    &task_id,
                                    &request_id,
                                    goal_epoch,
                                    enums::NavigationGoalState::FAILED,
                                    &reason,
                                );
                            }
                            Err(reason) => {
                                self.counters.plans_failed += 1;
                                self.emit_goal_status(
                                    goal_pub,
                                    &task_id,
                                    &request_id,
                                    goal_epoch,
                                    enums::NavigationGoalState::FAILED,
                                    &reason,
                                );
                            }
                        }
                        continue;
                    }

                    let matches = self
                        .active_goal
                        .as_ref()
                        .is_some_and(|g| g.plan_job_id == plan_job_id);
                    if !matches {
                        continue;
                    }
                    let (goal_epoch, was_replan) = {
                        let g = self.active_goal.as_ref().unwrap();
                        (g.goal_epoch, g.replan_in_flight)
                    };
                    match result {
                        Ok(pr) if pr.ok && pr.reached_goal && !pr.path.is_empty() => {
                            self.counters.plans_succeeded += 1;
                            let pts: Vec<[f64; 3]> = pr
                                .path
                                .iter()
                                .map(|p| [p.point.x, p.point.y, p.point.z])
                                .collect();
                            let (radius, goal_yaw, align_yaw, fsm_goal) = {
                                let g = self.active_goal.as_mut().unwrap();
                                g.planning = false;
                                g.replan_in_flight = false;
                                g.spline_dirty = true;
                                if let Some(&last) = pts.last() {
                                    g.goal_xyz = last;
                                }
                                g.set_reference_path(pts.clone());
                                (
                                    g.acceptance_radius_m,
                                    g.goal_yaw,
                                    g.align_terminal_yaw,
                                    FsmGoal {
                                        task_id: g.task_id.clone(),
                                        request_id: g.task_id.clone(),
                                        active_goal_epoch: g.goal_epoch,
                                        map_identity: self.fsm_map_identity(),
                                    },
                                )
                            };
                            self.last_plan_accepted = true;
                            self.mppi_local.on_new_path();
                            self.proactive_replan.clear_pending();
                            self.last_global_path_points = pts.len();
                            self.last_global_path = pts.clone();
                            let _ = path_pub.publish(&build_path_msg(&pts, &self.map_frame));
                            self.last_global_path_published = true;
                            self.tracker.set_path_with_yaw(
                                pts,
                                radius,
                                self.cfg.goal_height_tolerance_m,
                                Some(goal_yaw),
                                align_yaw,
                            );
                            if was_replan {
                                let _ = self.nav_fsm.on_plan_done(&fsm_goal, mono_s, true);
                            } else {
                                let _ = self.nav_fsm.observe_goal(&fsm_goal, mono_s);
                            }
                            self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
                            self.planning_state = enums::NavigationPlanningState::READY;
                            self.execution_state = enums::NavigationExecutionState::FOLLOWING;
                            self.recovery_state = enums::NavigationRecoveryState::IDLE;
                            self.failure_code.clear();
                            self.emit_goal_status(
                                goal_pub,
                                &task_id,
                                &request_id,
                                goal_epoch,
                                enums::NavigationGoalState::PATH_ACTIVE,
                                if was_replan {
                                    "path_replanned"
                                } else {
                                    "path_active"
                                },
                            );
                        }
                        Ok(pr) => {
                            let reason = if !pr.failure_reason.is_empty() {
                                pr.failure_reason
                            } else if pr.ok && !pr.reached_goal {
                                "goal_unreachable".to_owned()
                            } else {
                                "plan_failed".to_owned()
                            };
                            if was_replan {
                                self.prune_cleared_fsm_blockages(mono_s, None, true);
                                let on_stair = self
                                    .pose
                                    .zip(self.active_goal.as_ref())
                                    .is_some_and(|((pos, _), g)| {
                                        ref_route_on_stair(pos, &g.reference_path_flat)
                                    });
                                let fsm_goal = {
                                    let g = self.active_goal.as_mut().unwrap();
                                    g.replan_in_flight = false;
                                    FsmGoal {
                                        task_id: g.task_id.clone(),
                                        request_id: g.task_id.clone(),
                                        active_goal_epoch: g.goal_epoch,
                                        map_identity: self.fsm_map_identity(),
                                    }
                                };
                                let dec = self.nav_fsm.on_plan_done_with_recovery(
                                    &fsm_goal,
                                    mono_s,
                                    false,
                                    !on_stair,
                                );
                                if let Some((pos, yaw)) = self.pose {
                                    if dec.action == LT_NAV_ACTION_IGNORE {
                                        // Un-tracked replan (e.g. post-takeover nudge) failed:
                                        // escalate cleanly through FSM instead of stranding in PLANNING.
                                        self.planning_state =
                                            enums::NavigationPlanningState::FAILED;
                                        let fallback_dec = self.nav_fsm.on_trigger(
                                            &fsm_goal,
                                            LT_TRIGGER_UNLOCATED_BLOCKED,
                                            Some(pos),
                                            mono_s,
                                            true,
                                            &reason,
                                        );
                                        self.apply_fsm_decision(
                                            &fallback_dec,
                                            pos,
                                            yaw,
                                            mono_s,
                                            goal_pub,
                                            local_path_pub,
                                        );
                                    } else {
                                        self.apply_fsm_decision(
                                            &dec,
                                            pos,
                                            yaw,
                                            mono_s,
                                            goal_pub,
                                            local_path_pub,
                                        );
                                    }
                                } else {
                                    self.counters.plans_failed += 1;
                                    self.fail_active_goal(&reason, goal_pub);
                                }
                            } else {
                                self.counters.plans_failed += 1;
                                self.fail_active_goal(&reason, goal_pub);
                            }
                        }
                        Err(reason) => {
                            if was_replan {
                                self.prune_cleared_fsm_blockages(mono_s, None, true);
                                let on_stair = self
                                    .pose
                                    .zip(self.active_goal.as_ref())
                                    .is_some_and(|((pos, _), g)| {
                                        ref_route_on_stair(pos, &g.reference_path_flat)
                                    });
                                let fsm_goal = {
                                    let g = self.active_goal.as_mut().unwrap();
                                    g.replan_in_flight = false;
                                    FsmGoal {
                                        task_id: g.task_id.clone(),
                                        request_id: g.task_id.clone(),
                                        active_goal_epoch: g.goal_epoch,
                                        map_identity: self.fsm_map_identity(),
                                    }
                                };
                                let dec = self.nav_fsm.on_plan_done_with_recovery(
                                    &fsm_goal,
                                    mono_s,
                                    false,
                                    !on_stair,
                                );
                                if let Some((pos, yaw)) = self.pose {
                                    if dec.action == LT_NAV_ACTION_IGNORE {
                                        self.planning_state =
                                            enums::NavigationPlanningState::FAILED;
                                        let fallback_dec = self.nav_fsm.on_trigger(
                                            &fsm_goal,
                                            LT_TRIGGER_UNLOCATED_BLOCKED,
                                            Some(pos),
                                            mono_s,
                                            true,
                                            &reason,
                                        );
                                        self.apply_fsm_decision(
                                            &fallback_dec,
                                            pos,
                                            yaw,
                                            mono_s,
                                            goal_pub,
                                            local_path_pub,
                                        );
                                    } else {
                                        self.apply_fsm_decision(
                                            &dec,
                                            pos,
                                            yaw,
                                            mono_s,
                                            goal_pub,
                                            local_path_pub,
                                        );
                                    }
                                } else {
                                    self.counters.plans_failed += 1;
                                    self.fail_active_goal(&reason, goal_pub);
                                }
                            } else {
                                self.counters.plans_failed += 1;
                                self.fail_active_goal(&reason, goal_pub);
                            }
                        }
                    }
                }
            }
        }
    }

    fn update_odom_clock(&mut self, odom_stamp_s: f64, mono_s: f64) {
        if !odom_stamp_s.is_finite() || odom_stamp_s <= 0.0 {
            return;
        }
        let extrapolated = if self.odom_clock_origin_s.is_some() && self.last_odom_mono_s >= 0.0 {
            self.last_odom_rel_s + (mono_s - self.last_odom_mono_s).clamp(0.0, 0.20)
        } else {
            self.last_odom_rel_s
        };
        if let Some(origin) = self.odom_clock_origin_s {
            let delta = odom_stamp_s - origin;
            if delta >= self.last_odom_rel_s && delta <= self.last_odom_rel_s + 10.0 {
                self.last_odom_rel_s = delta.max(extrapolated);
            } else if delta < 0.0 || delta > self.last_odom_rel_s + 10.0 {
                // Keep SCAN's relative clock monotonic across external clock resets or jumps.
                self.last_odom_rel_s = extrapolated;
                self.odom_clock_origin_s = Some(odom_stamp_s - self.last_odom_rel_s);
            } else {
                self.last_odom_rel_s = extrapolated;
            }
        } else {
            self.odom_clock_origin_s = Some(odom_stamp_s);
            self.last_odom_rel_s = 0.0;
        }
        self.last_odom_mono_s = mono_s;
    }

    fn scan_clock_s(&self, mono_s: f64) -> f64 {
        if self.odom_clock_origin_s.is_some() {
            let dt_since = if self.last_odom_mono_s >= 0.0 {
                (mono_s - self.last_odom_mono_s).clamp(0.0, 0.20)
            } else {
                0.0
            };
            self.last_odom_rel_s + dt_since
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
            if self.scan_plan_in_flight == Some(reply.job_id) {
                self.scan_plan_in_flight = None;
            }
            if self
                .active_goal
                .as_ref()
                .is_none_or(|g| g.goal_epoch != reply.goal_epoch)
            {
                continue;
            }
            match reply.outcome {
                ScanWorkerOutcome::Ready(planned) => {
                    match self.scan_local.install_spline(planned, scan_s) {
                        Ok(local_path) => {
                            self.last_local_path_points = local_path.len();
                            self.last_local_path = local_path.clone();
                            self.last_local_reason = "scan_execute_trajectory".to_owned();
                            let _ = local_path_pub
                                .publish(&build_path_msg(&local_path, &self.map_frame));
                            self.last_local_path_pub_s =
                                self.start_instant.elapsed().as_secs_f64();
                            self.counters.splines_planned += 1;
                        }
                        Err(reason) => {
                            self.scan_local.record_replan_failure();
                            self.last_local_reason = reason.to_owned();
                        }
                    }
                }
                ScanWorkerOutcome::TooShort => {}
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
                        self.clear_local_path(Some(local_path_pub));
                    }
                }
            }
        }
    }

    fn handle_inspection_request(
        &mut self,
        req: &msg::InspectionTaskRequest,
        now_s: f64,
        ack_pub: &lingtu_zenoh_bus::TypedPublisher<msg::InspectionTaskAck>,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
    ) {
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        if !req.request_id.is_empty() {
            if let Some((cached_kind, cached_ok, cached_reason)) =
                self.insp_cmd_cache.get(&req.request_id, mono_s).cloned()
            {
                let (accepted, reason) = if cached_kind == req.kind {
                    (cached_ok, cached_reason)
                } else {
                    (false, "request_id_conflict".to_owned())
                };
                let _ = ack_pub.publish(&msg::InspectionTaskAck {
                    header: now_header("map"),
                    task_id: req.task_id.clone(),
                    request_id: req.request_id.clone(),
                    kind: req.kind,
                    accepted,
                    reason,
                });
                return;
            }
        }
        let (accepted, reason) = match req.kind {
            enums::InspectionCommandKind::START => {
                if self.estop {
                    (false, "estop_active".to_owned())
                } else if self.control_mode != enums::NavigationControlMode::AUTONOMY {
                    (
                        false,
                        format!(
                            "control_mode_not_autonomy:{}",
                            control_mode_name(self.control_mode)
                        ),
                    )
                } else if let Some(store) = self.inspection_store.as_ref() {
                    if let Some(route) =
                        store.get(self.map_id.as_bytes(), req.route_id.as_bytes())
                    {
                        match self.inspection_exec.start(
                            route,
                            req.task_id.as_bytes().to_vec(),
                            req.request_id.as_bytes().to_vec(),
                            self.map_id.as_bytes(),
                            self.map_content_epoch.max(1),
                            now_s,
                        ) {
                            Ok(()) => {
                                self.inspection_goal_dispatched = false;
                                (true, "started".to_owned())
                            }
                            Err(err) => (
                                false,
                                String::from_utf8_lossy(&err).into_owned(),
                            ),
                        }
                    } else {
                        (false, "route_not_found".to_owned())
                    }
                } else {
                    (false, "inspection_store_unconfigured".to_owned())
                }
            }
            enums::InspectionCommandKind::PAUSE => {
                let ok = self.inspection_exec.request_pause(
                    req.reason.as_bytes(),
                    req.request_id.as_bytes(),
                    now_s,
                );
                if ok {
                    self.cancel_active_goal("inspection_paused", goal_pub);
                    self.inspection_goal_dispatched = false;
                    self.inspection_exec.commit_pause(now_s);
                    (true, "paused".to_owned())
                } else {
                    (false, "inspection_not_running".to_owned())
                }
            }
            enums::InspectionCommandKind::RESUME => {
                if self.estop {
                    (false, "estop_active".to_owned())
                } else if self.control_mode != enums::NavigationControlMode::AUTONOMY {
                    (
                        false,
                        format!(
                            "control_mode_not_autonomy:{}",
                            control_mode_name(self.control_mode)
                        ),
                    )
                } else {
                    let ok = self.inspection_exec.resume(
                        self.map_id.as_bytes(),
                        self.map_content_epoch.max(1),
                        now_s,
                        req.request_id.as_bytes(),
                    );
                    if ok {
                        self.inspection_goal_dispatched = false;
                        (true, "resumed".to_owned())
                    } else {
                        (false, "inspection_not_paused".to_owned())
                    }
                }
            }
            enums::InspectionCommandKind::CANCEL => {
                let ok = self.inspection_exec.request_cancel(
                    req.reason.as_bytes(),
                    req.request_id.as_bytes(),
                    now_s,
                );
                if ok {
                    self.cancel_active_goal("inspection_cancelled", goal_pub);
                    self.inspection_goal_dispatched = false;
                    self.inspection_exec.commit_cancel(now_s);
                    (true, "cancelled".to_owned())
                } else {
                    (false, "inspection_not_active".to_owned())
                }
            }
            _ => (false, "unknown_inspection_command".to_owned()),
        };

        if !req.request_id.is_empty() {
            self.insp_cmd_cache.insert(
                req.request_id.clone(),
                (req.kind, accepted, reason.clone()),
                mono_s,
            );
        }
        let _ = ack_pub.publish(&msg::InspectionTaskAck {
            header: now_header("map"),
            task_id: req.task_id.clone(),
            request_id: req.request_id.clone(),
            kind: req.kind,
            accepted,
            reason,
        });
    }

    fn tick_inspection(
        &mut self,
        now_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
        insp_event_pub: &lingtu_zenoh_bus::TypedPublisher<msg::InspectionTaskEvent>,
        insp_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::InspectionStatus>,
    ) {
        let active = self.inspection_exec.active();
        if active {
            self.inspection_exec.tick(now_s);

            if self.pose.is_some()
                && self.inspection_exec.status().state == InspectionRunState::Settling as i32
            {
                let sample = ArrivalSample {
                    sample_time_s: now_s,
                    linear_speed_mps: linear_speed(self.measured_twist),
                    angular_speed_radps: self.measured_twist.wz.abs(),
                };
                self.inspection_exec.on_arrival_sample(sample, now_s);
            }

            if !self.inspection_goal_dispatched
                && !self.estop
                && self.control_mode == enums::NavigationControlMode::AUTONOMY
            {
                if let Some(pt) = self.inspection_exec.pending_goal().cloned() {
                    let st = self.inspection_exec.status().clone();
                    let task_id = String::from_utf8_lossy(&st.task_id).into_owned();
                    let req_id = format!("insp-{}-{}", task_id, st.point_index);
                    self.inspection_exec.on_planning_started(now_s);
                    match self.start_goal(
                        task_id,
                        req_id,
                        [pt.x_m, pt.y_m, pt.z_m],
                        pt.yaw_rad,
                        pt.has_yaw,
                        pt.position_tolerance_m,
                        true,
                        false,
                        goal_pub,
                        path_pub,
                        seg_status_pub,
                    ) {
                        Ok(()) => {
                            self.inspection_goal_dispatched = true;
                            self.inspection_exec.on_plan_ready(now_s);
                        }
                        Err(reason) => {
                            self.inspection_exec
                                .on_navigation_failed(reason.as_bytes(), now_s);
                        }
                    }
                }
            }

            if self.inspection_exec.route_completion_pending() {
                self.inspection_exec.commit_route_completion(now_s);
            }
        }

        let events = self.inspection_exec.take_task_events();
        let had_events = !events.is_empty();
        for ev in events {
            let _ = insp_event_pub.publish(&msg::InspectionTaskEvent {
                header: now_header("map"),
                boot_id: self.boot_id.clone(),
                event_sequence: ev.sequence,
                kind: ev.kind,
                task_id: String::from_utf8_lossy(&ev.status.task_id).into_owned(),
                request_id: String::from_utf8_lossy(&ev.request_id).into_owned(),
                state: ev.status.state,
                map_id: String::from_utf8_lossy(&ev.status.map_id).into_owned(),
                map_content_epoch: ev.status.map_content_epoch,
                route_id: String::from_utf8_lossy(&ev.status.route_id).into_owned(),
                route_revision: ev.status.route_revision,
                point_index: ev.status.point_index as u32,
                point_count: ev.status.point_count as u32,
                loop_index: ev.status.loop_index as u32,
                retry_count: ev.status.retry_count as u32,
                action: String::from_utf8_lossy(&ev.status.action).into_owned(),
                action_request_id: String::from_utf8_lossy(&ev.status.action_request_id)
                    .into_owned(),
                evidence_id: String::from_utf8_lossy(&ev.status.evidence_id).into_owned(),
                reason: String::from_utf8_lossy(&ev.status.reason).into_owned(),
            });
        }

        if active || had_events {
            let st = self.inspection_exec.status();
            let _ = insp_status_pub.publish(&msg::InspectionStatus {
                header: now_header("map"),
                task_id: String::from_utf8_lossy(&st.task_id).into_owned(),
                route_id: String::from_utf8_lossy(&st.route_id).into_owned(),
                route_revision: st.route_revision,
                state: st.state as i32,
                point_index: st.point_index as u32,
                point_count: st.point_count as u32,
                loop_index: st.loop_index as u32,
                retry_count: st.retry_count as u32,
                action: String::from_utf8_lossy(&st.action).into_owned(),
                action_request_id: String::from_utf8_lossy(&st.action_request_id).into_owned(),
                evidence_id: String::from_utf8_lossy(&st.evidence_id).into_owned(),
                phase_started_at: st.phase_started_at_s,
                stable_since: st.stable_since_s,
                deadline: st.deadline_s,
                reason: String::from_utf8_lossy(&st.reason).into_owned(),
            });
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn step_blockage_gate(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        raw_cmd: LtNavTwist,
        scan_blocked: bool,
        blocked_linear: bool,
        measured_valid: bool,
        awaiting_scan: bool,
        local_blocked: bool,
    ) -> (LtNavBlockageGateOutput, Option<([f64; 3], f64)>) {
        let fallback_flat;
        let ref_flat: &[f64] = match self
            .active_goal
            .as_ref()
            .filter(|g| !g.reference_path_flat.is_empty())
        {
            Some(g) => g.reference_path_flat.as_slice(),
            None => {
                fallback_flat = self.tracker.waypoints_flat_xyz();
                fallback_flat.as_slice()
            }
        };

        let cmd_speed = linear_speed(raw_cmd);
        let stationary_cmd = cmd_speed <= 1e-6;
        let effective_speed = if measured_valid {
            cmd_speed.max(linear_speed(self.measured_twist))
        } else {
            cmd_speed
        };
        let proactive_goal_dist = (!self.nav_fsm.attempt_active())
            .then(|| self.active_goal.as_ref())
            .flatten()
            .filter(|g| {
                !g.paused && !g.planning && !g.replan_in_flight && !g.reference_path_flat.is_empty()
            })
            .map(|g| (g.goal_xyz[0] - pos[0]).hypot(g.goal_xyz[1] - pos[1]));
        if proactive_goal_dist.is_none() {
            self.proactive_replan.clear_pending();
        }

        let voxel_resolution = self.scene.voxel_resolution();
        let has_preds = self.scene.predicted_volume_count() > 0;
        let aligning_heading = self.tracker.aligning_heading;
        let heading_thr = if aligning_heading {
            self.cfg
                .heading_align_exit_rad
                .clamp(0.15, self.cfg.heading_align_enter_rad)
        } else {
            self.cfg.heading_align_enter_rad
        };
        let mut base_gate_in = LtNavBlockageGateInput {
            timestamp_s: mono_s,
            local_block_replan_timeout_s: self.cfg.local_block_replan_timeout_s,
            recovery_check_step: 0.25,
            heading_error_threshold: heading_thr,
            direction_error: self.tracker.last_heading_error_rad,
            heading_error_rad: self.tracker.last_heading_error_rad,
            robot_pos: pos,
            robot_yaw: yaw,
            cmd_vx: raw_cmd.vx,
            cmd_vy: raw_cmd.vy,
            cmd_wz: raw_cmd.wz,
            body_vx: self.measured_twist.vx,
            body_vy: self.measured_twist.vy,
            voxel_resolution,
            prediction_count: 0,
            plan_status: if blocked_linear {
                LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP
            } else {
                LT_LOCAL_PLAN_STATUS_READY
            },
            body_velocity_valid: u8::from(measured_valid),
            plan_ready: u8::from(!blocked_linear),
            local_plan_failed: u8::from(blocked_linear),
            near_field_stop: u8::from(blocked_linear),
            has_stair_override: 0,
            stair_ordinary: 1,
            execution_frozen: u8::from(aligning_heading),
            awaiting_trajectory: u8::from(awaiting_scan),
            has_reference_route: u8::from(!ref_flat.is_empty()),
            _pad: [0; 3],
        };

        let mut on_stair_cache = None;
        let prechecked_probe = if stationary_cmd || blocked_linear || scan_blocked || has_preds {
            None
        } else {
            let active_yaw_align = aligning_heading && raw_cmd.wz.abs() >= 0.30;
            Some(proactive_goal_dist.is_some_and(|d_goal| {
                self.proactive_replan.should_probe(
                    mono_s,
                    d_goal,
                    effective_speed,
                    local_blocked,
                    active_yaw_align,
                    || *on_stair_cache.get_or_insert_with(|| ref_route_on_stair(pos, ref_flat)),
                )
            }))
        };
        // Fast path on unobstructed cruise: skip stair scan and grid view construction entirely.
        if prechecked_probe == Some(false) {
            return (
                self.blockage_gate.step(&base_gate_in, None, None, ref_flat),
                None,
            );
        }

        // When SCAN spline failed while aiming behind the robot and in-place
        // rotation is blocked in both directions, escalate directly as turn-blocked
        // stop without synthesizing yaw or stamping a fake blocked_region onto a clear aisle.
        let ref_turn_err = if scan_blocked && stationary_cmd {
            self.active_goal.as_ref().and_then(|g| {
                let target = forward_ref_target(&g.reference_path, pos, g.goal_xyz, 0.15);
                let dx = target[0] - pos[0];
                let dy = target[1] - pos[1];
                if dx.hypot(dy) <= 0.05 {
                    return None;
                }
                let err = normalize_angle(dy.atan2(dx) - yaw);
                (err.abs() > self.cfg.heading_align_enter_rad).then_some(err)
            })
        } else {
            None
        };

        let on_stair = on_stair_cache.unwrap_or_else(|| ref_route_on_stair(pos, ref_flat));
        base_gate_in.has_stair_override = u8::from(on_stair);
        base_gate_in.stair_ordinary = u8::from(!on_stair);
        let blockage_gate = &mut self.blockage_gate;
        let proactive_replan = &mut self.proactive_replan;

        self.scene
            .with_predicted_grid_view(pos, yaw, &self.geofence, false, mono_s, |view| {
                let corridor_preds = if has_preds {
                    view.as_ref().map_or(0, |g| {
                        CorridorDynamicFilter::count_blocking_view_flat(
                            pos,
                            yaw,
                            ref_flat,
                            g,
                            DEFAULT_CORRIDOR_AHEAD_M,
                            DEFAULT_HALF_WIDTH_M,
                        )
                    })
                } else {
                    0
                };
                let initial_turn_blocked = ref_turn_err.is_some()
                    && view.as_ref().is_some_and(|g| {
                        !g.turn_clear(pos, yaw, yaw + 1.58) && !g.turn_clear(pos, yaw, yaw - 1.58)
                    });
                let mut gate_in = base_gate_in;
                gate_in.prediction_count = corridor_preds as u64;
                if let Some(err) = ref_turn_err.filter(|_| initial_turn_blocked) {
                    gate_in.direction_error = err;
                    gate_in.heading_error_rad = err;
                }
                let gate_out = if initial_turn_blocked {
                    blockage_gate.step_turn_blocked(&gate_in)
                } else {
                    blockage_gate.step(&gate_in, view.as_ref(), view.as_ref(), ref_flat)
                };

                let proactive_span = if gate_out.action == LT_BLOCKAGE_ACTION_REPLAN_LOCATED
                    || gate_out.action == LT_BLOCKAGE_ACTION_REPLAN_STUCK
                {
                    None
                } else if let Some(d_goal) = proactive_goal_dist {
                    let probe = prechecked_probe.unwrap_or_else(|| {
                        let eff_wz = if !stationary_cmd {
                            raw_cmd.wz
                        } else if gate_out.action == LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP {
                            0.0
                        } else if gate_out.align_turn_blocked == 0
                            && raw_cmd.wz.abs() > 1e-6
                            && gate_out.cmd_wz.is_finite()
                        {
                            gate_out.cmd_wz
                        } else {
                            raw_cmd.wz
                        };
                        proactive_replan.should_probe(
                            mono_s,
                            d_goal,
                            effective_speed,
                            local_blocked,
                            aligning_heading && eff_wz.abs() >= 0.30,
                            || on_stair,
                        )
                    });
                    if probe {
                        view.as_ref().and_then(|g| {
                            proactive_replan.evaluate(
                                pos,
                                ref_flat,
                                voxel_resolution,
                                mono_s,
                                g,
                                corridor_preds,
                            )
                        })
                    } else {
                        None
                    }
                } else {
                    None
                };

                (gate_out, proactive_span)
            })
    }

    #[allow(clippy::too_many_arguments)]
    fn trigger_located_blockage(
        &mut self,
        center: [f64; 3],
        radius: f64,
        trigger_kind: i32,
        reason: &str,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
    ) {
        let obs_gen = self.scene.generation().max(1);
        if let Some((fsm_goal, trig_id)) = self
            .active_goal
            .as_ref()
            .map(|g| (self.fsm_goal_for(g), self.fsm_trigger_id_for(g)))
        {
            self.nav_fsm.record_blockage_at(
                &trig_id,
                Some(center),
                Some(radius),
                obs_gen,
                pos,
                self.cfg.collision_cylinder_radius_m,
                self.cfg.collision_cylinder_offset_m,
                mono_s,
            );
            let dec = self.nav_fsm.on_trigger(
                &fsm_goal,
                trigger_kind,
                Some(pos),
                mono_s,
                true,
                reason,
            );
            self.apply_fsm_decision(&dec, pos, yaw, mono_s, goal_pub, local_path_pub);
        }
    }

    fn compute_control(
        &mut self,
        now_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        global_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
        geofence_alert_pub: &lingtu_zenoh_bus::TypedPublisher<msg::GeofenceAlert>,
    ) -> LtNavTwist {
        let mono_s = self.start_instant.elapsed().as_secs_f64();

        if self.last_global_path_published
            && ((self.active_goal.is_none() && self.active_segment.is_none())
                || self.last_global_path.is_empty())
        {
            self.clear_global_path(Some(global_path_pub));
        }
        if self.last_local_path_pub_s >= 0.0
            && !self.teleop_detour_path_active
            && ((self.active_goal.is_none() && self.active_segment.is_none())
                || self.last_local_path.is_empty())
        {
            self.clear_local_path(Some(local_path_pub));
        }

        // Check geofence breach on robot's current pose.
        let breached_zone = self
            .pose
            .and_then(|(p, _)| self.geofence.violated_zone(p[0], p[1]))
            .map(str::to_owned);
        let alert_active = breached_zone.is_some();
        let alert_zone = breached_zone.clone().unwrap_or_default();
        if alert_active != self.last_geofence_alert_active
            || (alert_active && alert_zone != self.last_geofence_alert_zone)
        {
            self.last_geofence_alert_active = alert_active;
            self.last_geofence_alert_zone = alert_zone.clone();
            let pos = self.pose.map(|(p, _)| p).unwrap_or([0.0; 3]);
            let _ = geofence_alert_pub.publish(&msg::GeofenceAlert {
                header: now_header(&self.map_frame),
                active: alert_active,
                name: alert_zone,
                robot_position: msg::Point {
                    x: pos[0],
                    y: pos[1],
                    z: pos[2],
                },
                revision: self.geofence.revision(),
                reason: if alert_active {
                    "inside_geofence".to_owned()
                } else {
                    "cleared".to_owned()
                },
            });
        }

        if self.estop {
            self.hold_reason = "estop_latched".to_owned();
            self.last_teleop_cmd = LtNavTwist::default();
            self.teleop_avoid.reset();
            self.smoother.reset();
            return LtNavTwist::default();
        }
        if let Some(zone) = breached_zone {
            self.hold_reason = format!("geofence:{zone}");
            self.last_teleop_cmd = LtNavTwist::default();
            self.teleop_avoid.reset();
            self.smoother.reset();
            return LtNavTwist::default();
        }
        if self.pending_posture.is_some() {
            self.hold_reason = "posture_transition".to_owned();
            self.last_teleop_cmd = LtNavTwist::default();
            self.teleop_avoid.reset();
            self.smoother.reset();
            return LtNavTwist::default();
        }

        let op_cmd = self.operator.evaluate(now_s);
        let in_teleop_mode = self.control_mode != enums::NavigationControlMode::AUTONOMY;
        let operator_takeover = !in_teleop_mode
            && self.cfg.allow_teleop_takeover
            && op_cmd.is_some();
        let takeover_ended = self.last_operator_takeover && !operator_takeover;
        self.last_operator_takeover = operator_takeover;

        let mut recovery_escaping = false;
        let mut recovery_active = false;
        let mut using_scan_spline = false;
        let mut using_mppi = false;
        let mut mppi_margin_escaping = false;
        let mut awaiting_scan = false;
        let mut scan_blocked = false;
        let mut gate_blocked = false;

        let (mut raw_cmd, manual_mode, is_autonomy_path) = if in_teleop_mode || operator_takeover {
            self.authority_label = if operator_takeover {
                "operator_takeover".to_owned()
            } else {
                control_mode_name(self.control_mode).to_owned()
            };
            match op_cmd {
                Some((twist, manual)) => {
                    self.last_teleop_cmd = twist;
                    let force_manual =
                        manual || self.control_mode == enums::NavigationControlMode::TELEOP;
                    if !force_manual {
                        if self.cfg.check_obstacle
                            && !self.scene.cloud_fresh(mono_s, self.cfg.cloud_max_age_s)
                        {
                            self.teleop_avoid.reset();
                            if self.teleop_detour_path_active {
                                self.last_local_path_points = 0;
                                self.last_local_path.clear();
                                let _ = local_path_pub
                                    .publish(&build_path_msg(&[], &self.map_frame));
                                self.teleop_detour_path_active = false;
                            }
                            let reason = if self.scene.cloud_count() == 0 {
                                "cloud_missing"
                            } else {
                                "cloud_stale"
                            };
                            self.hold_reason = reason.to_owned();
                            self.last_local_reason = self.hold_reason.clone();
                            gate_blocked = true;
                            (LtNavTwist::default(), false, false)
                        } else if let Some((pos, yaw)) = self.pose {
                            let measured_valid =
                                (now_s - self.last_odom_at_s) <= self.cfg.odom_max_age_s;
                            let assist = self.teleop_avoid.assist(
                                twist,
                                pos,
                                yaw,
                                self.measured_twist,
                                measured_valid,
                                mono_s,
                                &self.cfg,
                                &mut self.scene,
                                &self.geofence,
                                self.task_speed_limit,
                            );
                            recovery_escaping = assist.margin_escaping;
                            if assist.active {
                                self.last_local_reason = assist.reason.to_owned();
                                if assist.replanned {
                                    self.counters.local_detours += 1;
                                }
                                if let Some(pts) = assist.local_path {
                                    self.last_local_path_points = pts.len();
                                    self.last_local_path = pts.clone();
                                    if assist.replanned || !self.teleop_detour_path_active {
                                        let _ = local_path_pub
                                            .publish(&build_path_msg(&pts, &self.map_frame));
                                    }
                                    self.teleop_detour_path_active = true;
                                }
                            } else if self.teleop_detour_path_active {
                                self.last_local_path_points = 0;
                                self.last_local_path.clear();
                                let _ = local_path_pub
                                    .publish(&build_path_msg(&[], &self.map_frame));
                                self.teleop_detour_path_active = false;
                            }
                            (assist.cmd, false, false)
                        } else {
                            self.teleop_avoid.reset();
                            (twist, false, false)
                        }
                    } else {
                        self.teleop_avoid.reset();
                        if self.teleop_detour_path_active {
                            self.last_local_path_points = 0;
                            self.last_local_path.clear();
                            let _ = local_path_pub.publish(&build_path_msg(&[], &self.map_frame));
                            self.teleop_detour_path_active = false;
                        }
                        (twist, true, false)
                    }
                }
                None => {
                    self.last_teleop_cmd = LtNavTwist::default();
                    self.teleop_avoid.reset();
                    if self.teleop_detour_path_active {
                        self.last_local_path_points = 0;
                        self.last_local_path.clear();
                        let _ = local_path_pub.publish(&build_path_msg(&[], &self.map_frame));
                        self.teleop_detour_path_active = false;
                    }
                    (LtNavTwist::default(), false, false)
                }
            }
        } else {
            self.teleop_avoid.reset();
            self.teleop_detour_path_active = false;
            self.authority_label = "autonomy".to_owned();
            self.last_teleop_cmd = LtNavTwist::default();
            let (gate_ready, gate_reason, _) = self.evaluate_gate(now_s, mono_s);
            if !gate_ready {
                if self.active_goal.is_some() || self.active_segment.is_some() {
                    self.hold_reason = gate_reason.to_owned();
                    gate_blocked = true;
                }
                self.smoother.reset();
                (LtNavTwist::default(), false, false)
            } else if let Some((pos, yaw)) = self.pose {
                // Replan smoothly from current pose after a temporary operator nudge ends.
                if takeover_ended {
                    self.scan_local.reset();
                    self.mppi_local.reset();
                    self.clear_local_path(Some(local_path_pub));
                    self.blockage_gate.reset();
                    self.proactive_replan.reset();
                    self.smoother.reset();
                    self.recovery.reset_history();
                    if self.hold_reason != "estop_latched" {
                        self.hold_reason.clear();
                    }
                    if self.has_valid_static_map()
                        && self
                            .active_goal
                            .as_ref()
                            .is_some_and(|g| !g.paused && !g.planning)
                    {
                        self.submit_goal_replan(pos, yaw, mono_s, goal_pub, local_path_pub);
                    }
                }
                // Advance NavFsm backoff timers before stepping motion.
                if let Some(fsm_goal) = self
                    .active_goal
                    .as_ref()
                    .filter(|g| !g.paused && !g.planning)
                    .map(|g| self.fsm_goal_for(g))
                {
                    let tick_dec = self.nav_fsm.tick_planning(&fsm_goal, mono_s);
                    if tick_dec.action == LT_NAV_ACTION_START_REPLAN {
                        self.submit_goal_replan(pos, yaw, mono_s, goal_pub, local_path_pub);
                    }
                }

                let goal_running = self
                    .active_goal
                    .as_ref()
                    .is_some_and(|g| !g.paused && !g.planning);
                let seg_running = self.active_segment.is_some();

                if goal_running && self.nav_fsm.recovering() {
                    let reached_in_recovery = self.active_goal.as_ref().is_some_and(|g| {
                        let d_xy = (g.goal_xyz[0] - pos[0]).hypot(g.goal_xyz[1] - pos[1]);
                        let d_z = (g.goal_xyz[2] - pos[2]).abs();
                        let yaw_ok = !g.align_terminal_yaw
                            || normalize_angle(g.goal_yaw - yaw).abs() <= 0.15;
                        d_xy <= g.acceptance_radius_m
                            && d_z <= self.cfg.goal_height_tolerance_m
                            && yaw_ok
                    });
                    if reached_in_recovery {
                        self.finish_goal_reached(now_s, goal_pub, global_path_pub, local_path_pub);
                        (LtNavTwist::default(), false, false)
                    } else {
                    // Deterministic two-phase 3D RotateRecovery (turn-first + quadruped escape).
                    let on_stair = self
                        .active_goal
                        .as_ref()
                        .is_some_and(|g| ref_route_on_stair(pos, &g.reference_path_flat));
                    let support_h = self
                        .cfg
                        .octo_options
                        .support_height_m
                        .max(self.cfg.collision_clearance_below_m + 0.18);
                    self.recovery
                        .set_goal_hint(self.active_goal.as_ref().map(|g| recovery_goal_hint(g, pos)));
                    let max_yaw = self.cfg.max_yaw_rate_rad_s;
                    let max_lin = self.cfg.recovery_translation_speed_mps;
                    let step = self.scene.with_predicted_grid_view(
                        pos,
                        yaw,
                        &self.geofence,
                        true,
                        mono_s,
                        |view| {
                            self.recovery.step_with_context(
                                view.as_ref(),
                                pos,
                                yaw,
                                max_yaw,
                                mono_s,
                                max_lin,
                                support_h,
                                on_stair,
                            )
                        },
                    );
                    if step.status == LT_RECOVERY_STATUS_RUNNING {
                        recovery_active = true;
                        recovery_escaping = step.phase == LT_RECOVERY_PHASE_ESCAPE_TRANSLATE;
                        self.lifecycle_state = enums::NavigationLifecycle::RECOVERING;
                        self.recovery_state = enums::NavigationRecoveryState::ACTIVE;
                        self.execution_state = enums::NavigationExecutionState::BLOCKED;
                        self.hold_reason =
                            cstr_str(recovery_reason_cstr(step.reason_code)).to_owned();
                        (step.cmd, false, false)
                    } else {
                        let reason = cstr_str(recovery_reason_cstr(step.reason_code)).to_owned();
                        let retryable_block = step.status == LT_RECOVERY_STATUS_BLOCKED
                            && matches!(
                                step.reason_code,
                                LT_RECOVERY_REASON_TURN_BLOCKED
                                    | LT_RECOVERY_REASON_SURROUNDED_BLOCKED
                            );
                        let hand_back = step.status == LT_RECOVERY_STATUS_DONE
                            || step.status == LT_RECOVERY_STATUS_TIMEOUT
                            || retryable_block;
                        self.recovery_state = if step.status == LT_RECOVERY_STATUS_DONE {
                            enums::NavigationRecoveryState::SUCCEEDED
                        } else {
                            enums::NavigationRecoveryState::FAILED
                        };
                        if hand_back {
                            if let Some((fsm_goal, trig_id)) = self
                                .active_goal
                                .as_ref()
                                .map(|g| (self.fsm_goal_for(g), self.fsm_trigger_id_for(g)))
                            {
                                // Drop vacated deferred near-start blockages before promoting remaining ones.
                                self.prune_cleared_fsm_blockages(mono_s, None, true);
                                // Promote any deferred near-start blockage after backing out.
                                self.nav_fsm.record_blockage_at(
                                    &trig_id,
                                    None,
                                    None,
                                    0,
                                    pos,
                                    self.cfg.collision_cylinder_radius_m,
                                    self.cfg.collision_cylinder_offset_m,
                                    mono_s,
                                );
                                let dec = self.nav_fsm.on_trigger(
                                    &fsm_goal,
                                    LT_TRIGGER_RECOVERY_DONE,
                                    Some(pos),
                                    mono_s,
                                    true,
                                    &reason,
                                );
                                self.apply_fsm_decision(
                                    &dec,
                                    pos,
                                    yaw,
                                    mono_s,
                                    goal_pub,
                                    local_path_pub,
                                );
                            }
                        } else {
                            self.fail_active_goal(&reason, goal_pub);
                        }
                        (LtNavTwist::default(), false, false)
                    }
                    }
                } else if (goal_running || seg_running) && self.tracker.has_path() {
                    let replan_busy = self
                        .active_goal
                        .as_ref()
                        .is_some_and(|g| g.replan_in_flight)
                        || self.nav_fsm.attempt_active();
                    if replan_busy && !seg_running {
                        (LtNavTwist::default(), false, false)
                    } else if goal_running
                        && self.cfg.mppi_local_enabled
                        && self.cfg.scan_local_enabled
                    {
                        let scan_s = self.scan_clock_s(mono_s);
                        self.scene.ensure_initialized(pos);
                        let map_gen = self.scene.generation();
                        let gf_rev = self.geofence.revision();
                        let measured_twist = self.measured_twist;
                        let (goal_xyz, goal_yaw, align_yaw, radius) = {
                            let g = self.active_goal.as_ref().unwrap();
                            (
                                g.goal_xyz,
                                g.goal_yaw,
                                g.align_terminal_yaw,
                                g.acceptance_radius_m,
                            )
                        };
                        let mppi_cfg = self.cfg.mppi_config(radius, self.task_speed_limit);
                        let prev_detour_side = self.mppi_local.detour_side();
                        let mppi_outcome = {
                            let mppi_local = &mut self.mppi_local;
                            let local_esdf = &mut self.local_esdf;
                            let ref_path: &[[f64; 3]] = self
                                .active_goal
                                .as_ref()
                                .map(|g| g.reference_path.as_slice())
                                .unwrap_or(&[]);
                            self.scene.with_predicted_grid_view(
                                pos,
                                yaw,
                                &self.geofence,
                                true,
                                mono_s,
                                |view| {
                                    let Some(gv) = view else {
                                        return Mppi3dStepOutcome::Blocked("grid_unavailable");
                                    };
                                    let (z_lo, z_hi) = Mppi3dController::local_z_bounds(
                                        pos,
                                        ref_path,
                                        gv.grid.cylinder_offset(),
                                    );
                                    local_esdf.update_if_needed_for_z_range(
                                        &gv, pos, z_lo, z_hi, map_gen, gf_rev,
                                    );
                                    mppi_local.step(
                                        pos,
                                        yaw,
                                        measured_twist,
                                        ref_path,
                                        goal_xyz,
                                        Some(goal_yaw),
                                        align_yaw,
                                        scan_s,
                                        &mppi_cfg,
                                        &gv,
                                        local_esdf,
                                    )
                                },
                            )
                        };
                        match mppi_outcome {
                            Mppi3dStepOutcome::Command {
                                twist,
                                progress,
                                execution_frozen,
                                yaw_error_rad,
                                local_path,
                                margin_escaping,
                                ..
                            } => {
                                using_mppi = true;
                                mppi_margin_escaping = margin_escaping;
                                self.counters.mppi_steps += 1;
                                if prev_detour_side == 0 && self.mppi_local.detour_side() != 0 {
                                    self.counters.local_detours += 1;
                                }
                                let fresh_plan = self
                                    .active_goal
                                    .as_mut()
                                    .map(|g| {
                                        let was = g.spline_dirty;
                                        g.spline_dirty = false;
                                        was
                                    })
                                    .unwrap_or(false);
                                if fresh_plan {
                                    self.counters.splines_planned += 1;
                                }
                                self.progress = progress as f32;
                                self.tracker.aligning_heading = execution_frozen;
                                self.tracker.last_heading_error_rad = yaw_error_rad;
                                self.execution_state = enums::NavigationExecutionState::FOLLOWING;
                                self.last_local_reason = "mppi_3d_execute".to_owned();
                                if (fresh_plan || mono_s - self.last_local_path_pub_s >= 0.10)
                                    && local_path.len() >= 2
                                {
                                    self.last_local_path_points = local_path.len();
                                    self.last_local_path = local_path.clone();
                                    let _ = local_path_pub
                                        .publish(&build_path_msg(&local_path, &self.map_frame));
                                    self.last_local_path_pub_s = mono_s;
                                }
                                (twist, false, true)
                            }
                            Mppi3dStepOutcome::Reached => {
                                self.finish_goal_reached(
                                    now_s,
                                    goal_pub,
                                    global_path_pub,
                                    local_path_pub,
                                );
                                (LtNavTwist::default(), false, false)
                            }
                            Mppi3dStepOutcome::Blocked(reason) => {
                                scan_blocked = true;
                                self.execution_state = enums::NavigationExecutionState::BLOCKED;
                                self.last_local_reason = reason.to_owned();
                                self.clear_local_path(Some(local_path_pub));
                                (LtNavTwist::default(), false, true)
                            }
                        }
                    } else {
                        let mut scan_outcome: Option<ScanStepOutcome> = None;
                        if goal_running && self.cfg.scan_local_enabled {
                            let scan_s = self.scan_clock_s(mono_s);
                            let collision_hit = self.scene.check_scan_spline_collision(
                                &mut self.scan_local,
                                pos,
                                yaw,
                                scan_s,
                                &self.geofence,
                            );
                            if collision_hit.is_some_and(|t| t < 0.25) {
                                self.scan_local.reset();
                                self.clear_local_path(Some(local_path_pub));
                            }
                            let dirty = self
                                .active_goal
                                .as_ref()
                                .is_some_and(|g| g.spline_dirty);
                            let need_plan = dirty
                                || collision_hit.is_some()
                                || (!self.scan_local.has_trajectory()
                                    && self.scan_local.can_replan(scan_s));
                            if need_plan && self.scan_plan_in_flight.is_none() {
                                if let Some(goal_snapshot) = self.active_goal.as_mut().map(|g| {
                                    g.spline_dirty = false;
                                    (
                                        g.goal_epoch,
                                        g.reference_path.clone(),
                                        g.goal_xyz,
                                        g.goal_yaw,
                                        g.align_terminal_yaw,
                                        g.acceptance_radius_m,
                                    )
                                }) {
                                    let (
                                        goal_epoch,
                                        ref_path,
                                        goal_xyz,
                                        goal_yaw,
                                        align_yaw,
                                        radius,
                                    ) = goal_snapshot;
                                    let vmax = self
                                        .task_speed_limit
                                        .filter(|v| v.is_finite() && *v > 0.0)
                                        .map(|v| v.min(self.cfg.max_speed_mps))
                                        .unwrap_or(self.cfg.max_speed_mps)
                                        .clamp(0.15, 2.5);
                                    let amax = self.cfg.max_accel_mps2.clamp(0.25, 4.0);
                                    let handoff = self.scan_local.prepare_handoff_state(
                                        pos,
                                        yaw,
                                        self.measured_twist,
                                        vmax,
                                    );
                                    let grid_snapshot = self.scene.snapshot_scan_grid(
                                        pos,
                                        yaw,
                                        &self.geofence,
                                        mono_s,
                                    );
                                    self.scan_plan_seq = self.scan_plan_seq.wrapping_add(1).max(1);
                                    let job_id = self.scan_plan_seq;
                                    if self.scan_worker.submit(ScanPlanRequest {
                                        job_id,
                                        goal_epoch,
                                        collision_hit,
                                        preferred_side: self.scan_local.detour_side(),
                                        handoff,
                                        pos,
                                        yaw,
                                        measured_body_vel: self.measured_twist,
                                        reference_path: ref_path,
                                        goal_xyz,
                                        goal_yaw: Some(goal_yaw),
                                        align_terminal_yaw: align_yaw,
                                        acceptance_radius_m: radius,
                                        height_tolerance_m: self.cfg.goal_height_tolerance_m,
                                        max_vel: vmax,
                                        max_acc: amax,
                                        submit_s: scan_s,
                                        grid_snapshot,
                                    }) {
                                        self.scan_plan_in_flight = Some(job_id);
                                        self.scan_plan_submitted_at_s = mono_s;
                                        self.scan_local.mark_replan_submitted(scan_s);
                                    }
                                }
                            }
                            if self.scan_local.has_trajectory() {
                                if let Some(goal_xyz) =
                                    self.active_goal.as_ref().map(|g| g.goal_xyz)
                                {
                                    scan_outcome = Some(self.scan_local.step(
                                        pos,
                                        yaw,
                                        goal_xyz,
                                        scan_s,
                                        &self.cfg,
                                        self.task_speed_limit,
                                    ));
                                }
                            }
                        }

                        match scan_outcome {
                            Some(ScanStepOutcome::Command {
                                twist,
                                progress,
                                execution_frozen,
                                yaw_error_rad,
                                needs_replan,
                            }) => {
                                using_scan_spline = true;
                                self.progress = progress;
                                self.tracker.aligning_heading = execution_frozen;
                                self.tracker.last_heading_error_rad = yaw_error_rad;
                                self.execution_state = enums::NavigationExecutionState::FOLLOWING;
                                let scan_s = self.scan_clock_s(mono_s);
                                if needs_replan && self.scan_local.can_replan(scan_s) {
                                    if let Some(g) = self.active_goal.as_mut() {
                                        g.spline_dirty = true;
                                    }
                                }
                                // Stream the remaining spline tail at 10 Hz so the UI tracks real-time progress.
                                if mono_s - self.last_local_path_pub_s >= 0.10 {
                                    let rem_path = self.scan_local.sample_remaining_path();
                                    if rem_path.len() >= 2 {
                                        self.last_local_path_points = rem_path.len();
                                        self.last_local_path = rem_path.clone();
                                        let _ = local_path_pub
                                            .publish(&build_path_msg(&rem_path, &self.map_frame));
                                        self.last_local_path_pub_s = mono_s;
                                    }
                                }
                                (twist, false, true)
                            }
                            Some(ScanStepOutcome::Reached) => {
                                self.finish_goal_reached(
                                    now_s,
                                    goal_pub,
                                    global_path_pub,
                                    local_path_pub,
                                );
                                (LtNavTwist::default(), false, false)
                            }
                            Some(ScanStepOutcome::NoSpline) | None => {
                                let near_goal_terminal = goal_running
                                    && self.cfg.scan_local_enabled
                                    && self.active_goal.as_ref().is_some_and(|g| {
                                        (g.goal_xyz[0] - pos[0]).hypot(g.goal_xyz[1] - pos[1])
                                            < 0.35
                                    });
                                if goal_running
                                    && self.cfg.scan_local_enabled
                                    && self.scan_plan_in_flight.is_some()
                                    && (mono_s - self.scan_plan_submitted_at_s) < 0.5
                                {
                                    awaiting_scan = true;
                                    (LtNavTwist::default(), false, false)
                                } else if goal_running
                                    && self.cfg.scan_local_enabled
                                    && !near_goal_terminal
                                {
                                    scan_blocked = true;
                                    self.execution_state = enums::NavigationExecutionState::BLOCKED;
                                    if self.last_local_reason.is_empty()
                                        || self.last_local_reason == "scan_execute_trajectory"
                                    {
                                        self.last_local_reason = "local_blocked".to_owned();
                                    }
                                    (LtNavTwist::default(), false, true)
                                } else {
                                    self.tracker.project_cursor(pos, self.cfg.waypoint_reached_m);
                                    // Proactive 3D local obstacle detour before braking to a stop.
                                    if goal_running
                                        && !self.cfg.scan_local_enabled
                                        && self.scene.path_segment_blocked(
                                            pos,
                                            yaw,
                                            &self.tracker.waypoints,
                                            self.tracker.cursor,
                                            1.6,
                                            &self.geofence,
                                        )
                                    {
                                        let _ =
                                            self.try_local_3d_detour(pos, yaw, mono_s, local_path_pub);
                                    }
                                    match self.tracker.step(pos, yaw, &self.cfg, self.task_speed_limit)
                                    {
                                        TrackOutcome::Follow { twist, progress } => {
                                            self.progress = progress;
                                            self.execution_state =
                                                enums::NavigationExecutionState::FOLLOWING;
                                            (twist, false, true)
                                        }
                                        TrackOutcome::Reached => {
                                            if !self.finish_goal_reached(
                                                now_s,
                                                goal_pub,
                                                global_path_pub,
                                                local_path_pub,
                                            ) {
                                                if let Some(seg) = self.active_segment.take() {
                                                    self.lifecycle_state =
                                                        enums::NavigationLifecycle::SUCCESS;
                                                    self.execution_state =
                                                        enums::NavigationExecutionState::REACHED;
                                                    let _ = seg_status_pub.publish(
                                                        &msg::ExplorationSegmentStatus {
                                                            header: now_header("map"),
                                                            request_id: seg.request_id,
                                                            state: SEGMENT_STATE_REACHED,
                                                            session_id: seg.session_id,
                                                            reset_epoch: seg.reset_epoch,
                                                            generation: seg.generation,
                                                            live: seg.live,
                                                            reason: "reached".to_owned(),
                                                        },
                                                    );
                                                }
                                            }
                                            (LtNavTwist::default(), false, false)
                                        }
                                    }
                                }
                            }
                        }
                    }
                } else {
                    (LtNavTwist::default(), false, false)
                }
            } else {
                (LtNavTwist::default(), false, false)
            }
        };

        let measured_valid =
            self.pose.is_some() && (now_s - self.last_odom_at_s) <= self.cfg.odom_max_age_s;
        let local_blocked =
            scan_blocked || (using_mppi && self.mppi_local.consecutive_blocked() > 0);

        // Run BlockageGate before evaluate_safety for stationary/pure-yaw autonomy so
        // turn-blocked stops and yaw-direction flips are vetted by evaluate_safety.
        let mut pre_gate_out: Option<(LtNavBlockageGateOutput, Option<([f64; 3], f64)>)> = None;
        let mut turn_blocked_stop = false;
        if is_autonomy_path && self.active_goal.is_some() && linear_speed(raw_cmd) <= 1e-6 {
            if let Some((pos, yaw)) = self.pose {
                let (gate_out, proactive_span) = self.step_blockage_gate(
                    pos,
                    yaw,
                    mono_s,
                    raw_cmd,
                    scan_blocked,
                    scan_blocked,
                    measured_valid,
                    awaiting_scan,
                    local_blocked,
                );
                if gate_out.action == LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP {
                    raw_cmd = LtNavTwist::default();
                    turn_blocked_stop = true;
                } else if gate_out.align_turn_blocked == 0
                    && raw_cmd.wz.abs() > 1e-6
                    && gate_out.cmd_wz.is_finite()
                {
                    raw_cmd.wz = gate_out.cmd_wz;
                }
                pre_gate_out = Some((gate_out, proactive_span));
            }
        }

        // Run unified 3D safety gate (`LocalObstacleMap` + `ScanGridView` + `evaluate_final_safety_with_grid`).
        let eval_in = build_final_eval_input(
            &self.cfg,
            self.control_mode,
            self.tracker.has_path(),
            operator_takeover,
            manual_mode,
            self.geofence.has_enabled_zones(),
            raw_cmd,
            self.measured_twist,
            measured_valid,
            self.pose,
            self.task_speed_limit,
            recovery_escaping,
        );
        // For 50 Hz `Mppi3dController`, every emitted command is already verified in 3D against
        // live static voxels AND timed dynamic predictions (`eval_exact`); forcing straight-line
        // deceleration braking during an active dynamic dodge pins the robot in the actor's path.
        // Keep straight-line dynamic braking enforced for legacy async `ScanLocalPlanner` and
        // `teleop_avoid` (and whenever MPPI is blocked or aligning in place).
        let enforce_autonomy_braking = (is_autonomy_path
            && ((using_mppi
                && !mppi_margin_escaping
                && self.mppi_local.last_yaw_error_rad().abs()
                    > self.cfg.heading_align_enter_rad)
                || (!using_mppi
                    && (!using_scan_spline
                        || self.scan_local.replan_failures() > 0
                        || self.scan_local.last_yaw_error_rad().abs()
                            > self.cfg.heading_align_enter_rad
                        || self.scene.predicted_volume_count() > 0))))
            || (recovery_active && !recovery_escaping);
        let pose_pitch = self.pose_tf.map_or(0.0, |tf| tf.to_pose6d().pitch);
        let support_h = self
            .cfg
            .octo_options
            .support_height_m
            .max(self.cfg.collision_clearance_below_m + 0.18);
        let decision = self.scene.evaluate_safety_pitched(
            &eval_in,
            &self.geofence,
            enforce_autonomy_braking,
            mono_s,
            pose_pitch,
            support_h,
        );

        let safety_stopped = decision.stopped != 0
            && (linear_speed(raw_cmd) > 1e-4 || raw_cmd.wz.abs() > 1e-4);
        self.last_safety_stopped = decision.stopped != 0;
        self.last_safety_reason = cstr_str(cmd_safety_reason_cstr(decision.reason_code)).to_owned();
        self.last_raw_cmd = raw_cmd;
        self.last_near_field_stop = scan_blocked || safety_stopped || turn_blocked_stop;
        if turn_blocked_stop {
            self.execution_state = enums::NavigationExecutionState::BLOCKED;
            self.hold_reason = "turn_blocked".to_owned();
        } else if safety_stopped {
            self.counters.safety_brakes += 1;
            self.hold_reason = self.last_safety_reason.clone();
            self.last_local_reason = self.hold_reason.clone();
            if using_mppi {
                self.mppi_local.reset_shaper();
            }
            if is_autonomy_path {
                self.execution_state = enums::NavigationExecutionState::BLOCKED;
            }
        } else if scan_blocked {
            self.hold_reason = self.last_local_reason.clone();
            self.execution_state = enums::NavigationExecutionState::BLOCKED;
        } else if decision.stopped == 0 && !recovery_active && !gate_blocked {
            self.hold_reason.clear();
            if self.execution_state == enums::NavigationExecutionState::REACHED {
                self.last_local_reason = "goal_reached".to_owned();
            }
        }

        // Feed BlockageGate & NavFsm on active autonomy goals so static blockages escalate
        // to temporary-overlay replanning and deterministic 3D RotateRecovery.
        if is_autonomy_path && self.active_goal.is_some() {
            if let Some((pos, yaw)) = self.pose {
                let (gate_out, proactive_span) = match pre_gate_out {
                    Some(out) => out,
                    None => {
                        let blocked_linear = scan_blocked
                            || (decision.stopped != 0 && linear_speed(raw_cmd) > 1e-4);
                        if blocked_linear && !self.cfg.scan_local_enabled {
                            let _ = self.try_local_3d_detour(pos, yaw, mono_s, local_path_pub);
                        }
                        self.step_blockage_gate(
                            pos,
                            yaw,
                            mono_s,
                            raw_cmd,
                            scan_blocked,
                            blocked_linear,
                            measured_valid,
                            awaiting_scan,
                            local_blocked,
                        )
                    }
                };

                if gate_out.action == LT_BLOCKAGE_ACTION_REPLAN_LOCATED {
                    self.proactive_replan.note_replan(mono_s);
                    let trigger_kind = if self.has_valid_static_map() {
                        LT_TRIGGER_LOCAL_PLANNING_BLOCKED
                    } else {
                        LT_TRIGGER_UNLOCATED_BLOCKED
                    };
                    self.trigger_located_blockage(
                        gate_out.blocked_center,
                        gate_out.blocked_radius_m,
                        trigger_kind,
                        "local_planning_blocked",
                        pos,
                        yaw,
                        mono_s,
                        goal_pub,
                        local_path_pub,
                    );
                } else if gate_out.action == LT_BLOCKAGE_ACTION_REPLAN_STUCK {
                    self.proactive_replan.note_replan(mono_s);
                    if let Some(fsm_goal) =
                        self.active_goal.as_ref().map(|g| self.fsm_goal_for(g))
                    {
                        let dec = self.nav_fsm.on_trigger(
                            &fsm_goal,
                            LT_TRIGGER_UNLOCATED_BLOCKED,
                            Some(pos),
                            mono_s,
                            true,
                            "local_stuck",
                        );
                        self.apply_fsm_decision(&dec, pos, yaw, mono_s, goal_pub, local_path_pub);
                    }
                } else {
                    if decision.stopped == 0 {
                        self.nav_fsm.observe_progress(pos);
                    }
                    if let Some((center, radius)) = proactive_span {
                        self.blockage_gate.clear_blocked_timer();
                        self.trigger_located_blockage(
                            center,
                            radius,
                            LT_TRIGGER_LOCAL_PLANNING_BLOCKED,
                            "proactive_static_blockage",
                            pos,
                            yaw,
                            mono_s,
                            goal_pub,
                            local_path_pub,
                        );
                    }
                }
            }
        }

        // Apply velocity smoother (SCAN ClosedLoopController already shapes dynamically
        // feasible B-spline commands; bypass a redundant second smoother while spline-active).
        // Fail-closed to zero on invalid smoother state and never allow smoother lag to
        // exceed an active safety-braking speed cap.
        let final_cmd = if decision.stopped != 0 {
            self.smoother.reset();
            self.scan_local.reset_command_shaper();
            self.mppi_local.reset_shaper();
            LtNavTwist::default()
        } else if self.cfg.velocity_smoother_enabled && !using_scan_spline && !using_mppi {
            if self.smoother.set_target(decision.cmd, mono_s) == LT_SMOOTHER_ERR_OK {
                let out = self.smoother.step(mono_s);
                if out.valid != 0 {
                    let mut cmd = out.command;
                    if decision.slowed != 0 {
                        let cap = linear_speed(decision.cmd);
                        let cur = linear_speed(cmd);
                        if cur > cap + 1e-6 && cur > 1e-9 {
                            let s = cap / cur;
                            cmd.vx *= s;
                            cmd.vy *= s;
                        }
                        if cmd.wz.abs() > decision.cmd.wz.abs() + 1e-6 {
                            cmd.wz = decision.cmd.wz.abs().copysign(cmd.wz);
                        }
                    }
                    cmd
                } else {
                    self.smoother.reset();
                    LtNavTwist::default()
                }
            } else {
                self.smoother.reset();
                LtNavTwist::default()
            }
        } else {
            decision.cmd
        };

        self.last_final_cmd = final_cmd;
        final_cmd
    }

    fn build_nav_state(&mut self) -> msg::NavigationState {
        self.state_seq += 1;
        let (task_id, req_id, goal_epoch) = match self.active_goal.as_ref() {
            Some(g) => (g.task_id.clone(), g.request_id.clone(), g.goal_epoch),
            None => (String::new(), String::new(), 0),
        };
        msg::NavigationState {
            header: now_header(&self.map_frame),
            boot_id: self.boot_id.clone(),
            state_sequence: self.state_seq,
            control_mode: self.control_mode,
            teleop_local_planner: self.cfg.teleop_local_planner,
            lifecycle_state: self.lifecycle_state,
            active_task_id: task_id,
            active_request_id: req_id,
            goal_epoch,
            map_id: self.map_id.clone(),
            map_content_epoch: self.map_content_epoch,
            planning_state: self.planning_state,
            execution_state: self.execution_state,
            recovery_state: self.recovery_state,
            progress: self.progress,
            authority: self.authority_label.clone(),
            hold_reason: self.hold_reason.clone(),
            failure_code: self.failure_code.clone(),
        }
    }

    fn write_status_file(&self, path: &Path) {
        if let Some(parent) = path.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let now_s = now_seconds();
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        let (gate_ready, gate_reason, require_loc_health) = self.evaluate_gate(now_s, mono_s);
        let zero_output = linear_speed(self.last_final_cmd) < 1e-4
            && self.last_final_cmd.wz.abs() < 1e-4;
        let (stop_state, stop_reason, driver_zero_confirmed) = self.stop_evidence.evaluate(
            zero_output,
            self.cfg.publish_cmd_vel,
            mono_s,
            self.cfg.driver_control_max_age_s,
        );
        let driver_fresh = self
            .stop_evidence
            .driver_fresh(mono_s, self.cfg.driver_control_max_age_s);
        let goal_reached = self.execution_state == enums::NavigationExecutionState::REACHED
            || self.lifecycle_state == enums::NavigationLifecycle::SUCCESS;
        let counters = json!({
            "ticks": self.counters.ticks,
            "odom": self.counters.odom_rx,
            "odom_rx": self.counters.odom_rx,
            "cloud_rx": self.counters.cloud_rx,
            "nav_cmd_rx": self.counters.nav_cmd_rx,
            "command_acks": self.counters.command_acks,
            "op_ctrl_rx": self.counters.op_ctrl_rx,
            "op_sample_rx": self.counters.op_sample_rx,
            "geofence_rx": self.counters.geofence_rx,
            "segment_rx": self.counters.segment_rx,
            "cmd_vel_tx": self.counters.cmd_vel_tx,
            "cmd_vel_published": self.counters.cmd_vel_tx,
            "plans_started": self.counters.plans_started,
            "plans_succeeded": self.counters.plans_succeeded,
            "plans_failed": self.counters.plans_failed,
            "goals_reached": self.counters.goals_reached,
            "safety_brakes": self.counters.safety_brakes,
            "recoveries": self.counters.recoveries,
            "local_detours": self.counters.local_detours,
            "replans": self.counters.replans,
            "splines_planned": self.counters.splines_planned,
            "mppi_steps": self.counters.mppi_steps,
        });
        let cloud_fresh = self.scene.cloud_fresh(mono_s, self.cfg.cloud_max_age_s);
        let debug_pts = self.scene.debug_obstacle_points();
        let local_map_info = json!({
            "enabled": self.cfg.local_map_debug_points > 0,
            "frame_id": self.map_frame,
            "occupied_cells": self.scene.occupied_cells(),
            "obstacle_points_fresh": cloud_fresh,
            "obstacle_points_total": self.scene.occupied_cells(),
            "obstacle_points_returned": debug_pts.len(),
            "obstacle_points": debug_pts,
            "collision": {
                "live": cloud_fresh,
                "complete": cloud_fresh,
                "generation": self.scene.generation(),
            },
        });
        let command_boundary = json!({
            "transport": "typed_dds_request_ack",
            "received": self.counters.nav_cmd_rx,
            "ack_sent": self.counters.command_acks,
            "last_accepted": self.last_command_accepted,
        });
        let last_local = json!({
            "path_found": self.last_local_path_points >= 2 || self.scan_local.has_trajectory(),
            "local_path_points": self.last_local_path_points,
            "goal_reached": goal_reached,
            "near_field_stop": self.last_near_field_stop,
            "prediction_count": self.scene.predicted_volume_count(),
            "reason": self.last_local_reason,
            "cmd_vel": {
                "vx": self.last_final_cmd.vx,
                "vy": self.last_final_cmd.vy,
                "wz": self.last_final_cmd.wz,
            },
            "path_follower_cmd_vel": {
                "vx": self.last_raw_cmd.vx,
                "vy": self.last_raw_cmd.vy,
                "wz": self.last_raw_cmd.wz,
            },
            "final_safety": {
                "stopped": self.last_safety_stopped,
                "reason": self.last_safety_reason,
                "traversability_cost": -1.0,
            },
        });
        let overruns_slice: Vec<f64> = self.loop_overrun_history.iter().copied().collect();
        let overrun_count = overruns_slice.iter().filter(|&&v| v > 0.0).count();
        let max_overrun_ms = overruns_slice.iter().copied().fold(0.0_f64, f64::max);
        let miss_ratio = if overruns_slice.is_empty() {
            0.0
        } else {
            overrun_count as f64 / overruns_slice.len() as f64
        };
        let loop_healthy = overruns_slice.len() < 32 || miss_ratio <= 0.05;
        let loop_reason = if loop_healthy {
            "healthy"
        } else {
            "deadline_miss_ratio_high"
        };
        let control_loop_health = json!({
            "ready": true,
            "healthy": loop_healthy,
            "reason": loop_reason,
            "overrun_count": overrun_count,
            "max_overrun_ms": max_overrun_ms,
            "total_samples": self.counters.ticks,
            "history": {
                "first_sequence": self.loop_history_first_seq,
                "overruns_ms": overruns_slice,
                "overruns": [],
            },
        });
        let motion_stop_evidence = json!({
            "state": stop_state,
            "reason": stop_reason,
            "output_sequence": self.output_seq,
            "driver_seen": self.stop_evidence.driver_seen,
            "driver_fresh": driver_fresh,
            "driver_zero_output": self.stop_evidence.driver_zero_output,
            "driver_accepted_sequence": self.stop_evidence.driver_accepted_seq,
        });
        let operator_takeover_latched = self.control_mode == enums::NavigationControlMode::AUTONOMY
            && self.operator.has_authority;
        let resume_required = operator_takeover_latched;
        let active_cmd_source = if self.estop {
            "estop"
        } else if self.operator.has_authority {
            if self.operator.holding {
                "manual_hold"
            } else {
                "teleop"
            }
        } else if self.control_mode == enums::NavigationControlMode::AUTONOMY
            && (self.active_goal.is_some() || self.active_segment.is_some())
        {
            "autonomy"
        } else {
            "none"
        };
        let control_authority = json!({
            "owner": "native_endpoint",
            "active_source_id": self.operator.active_source_id,
            "estop_latched": self.estop,
            "operator_takeover_latched": operator_takeover_latched,
            "resume_required": resume_required,
            "hold_reason": self.hold_reason,
        });
        let operator_motion = json!({
            "schema_version": 1,
            "interface_enabled": true,
            "authority_owner": "native_endpoint",
            "control_mode": control_mode_name(self.control_mode),
            "allow_teleop_takeover": self.cfg.allow_teleop_takeover,
            "control_ack_scope": "claim_hold_release",
            "sample_evidence": "status_sequences",
        });
        let body = json!({
            "schema_version": "lingtu.nav.endpoint.status.v1",
            "endpoint": "navd",
            "runtime": "rust",
            "native_product": {
                "product": self.cfg.product,
                "product_session_id": self.cfg.product_session_id,
            },
            "input_gate": {
                "ready": gate_ready,
                "reason": gate_reason,
                "require_odom": true,
                "require_cloud": self.cfg.check_obstacle
                    && self.control_mode != enums::NavigationControlMode::TELEOP,
                "cloud_fresh": cloud_fresh,
                "require_localization_health": require_loc_health,
                "map_odom_tf_fresh": self.map_tf_fresh(mono_s),
            },
            "localization_health": {
                "seen": self.loc_gate.seen,
                "fresh": self.loc_gate.health_fresh(mono_s, self.cfg.localization_health_max_age_s),
                "state": self.loc_gate.state,
                "reason": self.loc_gate.reason,
                "mode": self.loc_gate.mode,
                "map_loaded": self.loc_gate.map_loaded,
                "source_epoch": self.loc_gate.source_epoch,
                "map_frame_jump_sequence": self.loc_gate.jump_seq,
                "quality": self.loc_gate.quality,
            },
            "ready": gate_ready,
            "navigation_ready": gate_ready && !self.estop && !resume_required,
            "stamp_s": now_s,
            "domain_id": self.cfg.domain_id,
            "boot_id": self.boot_id,
            "host_boot_id": self.host_boot_id,
            "control_mode": control_mode_name(self.control_mode),
            "active_cmd_source": active_cmd_source,
            "control_authority": control_authority,
            "operator_motion": operator_motion,
            "publish_cmd_vel": self.cfg.publish_cmd_vel,
            "teleop_local_planner": self.cfg.teleop_local_planner,
            "check_obstacle": self.cfg.check_obstacle,
            "use_traversability_cost": false,
            "global_planner": "octoplanner3d",
            "planner_map": self.map_path,
            "local_planner": "scan",
            "local_controller": if self.cfg.mppi_local_enabled && self.cfg.scan_local_enabled {
                "mppi_3d"
            } else {
                "scan"
            },
            "mppi_local_enabled": self.cfg.mppi_local_enabled,
            "estop": self.estop,
            "zero_output": zero_output,
            "driver_zero_output": driver_zero_confirmed,
            "authority": self.authority_label,
            "hold_reason": self.hold_reason,
            "recovery_state": self.recovery_state,
            "map_id": self.map_id,
            "map_path": self.map_path,
            "has_pose": self.pose.is_some(),
            "has_odom": self.pose.is_some(),
            "local_map": local_map_info,
            "local_map_occupied_cells": self.scene.occupied_cells(),
            "local_map_generation": self.scene.generation(),
            "dynamic_clusters": self.scene.dynamic_cluster_count(),
            "predicted_volumes": self.scene.predicted_volume_count(),
            "scan_spline_active": self.scan_local.has_trajectory(),
            "local_path_role": "dds_telemetry_and_preview",
            "path_follower_role": "embedded_before_cmd_vel_gate",
            "global_path_points": self.last_global_path_points,
            "local_path_points": self.last_local_path_points,
            "global_path": self.last_global_path,
            "local_path": self.last_local_path,
            "command_boundary": command_boundary,
            "last_plan": { "accepted": self.last_plan_accepted },
            "last_local": last_local,
            "motion_stop_evidence": motion_stop_evidence,
            "control_loop_health": control_loop_health,
            "geofence_revision": self.geofence.revision(),
            "final_cmd_vel": {
                "vx": self.last_final_cmd.vx,
                "vy": self.last_final_cmd.vy,
                "wz": self.last_final_cmd.wz,
            },
            "counters": counters,
        });
        let tmp = path.with_extension("json.tmp");
        if fs::write(&tmp, format!("{body}\n")).is_ok() {
            for attempt in 0..4 {
                if fs::rename(&tmp, path).is_ok() {
                    break;
                }
                if attempt < 3 {
                    thread::sleep(Duration::from_millis(1));
                }
            }
        }
    }
}

fn sample_straight_line(start: [f64; 3], goal: [f64; 3], step_m: f64) -> Vec<[f64; 3]> {
    let dx = goal[0] - start[0];
    let dy = goal[1] - start[1];
    let dz = goal[2] - start[2];
    let dist = (dx * dx + dy * dy + dz * dz).sqrt();
    let n = ((dist / step_m).ceil() as usize).clamp(1, 512);
    let mut pts = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let t = i as f64 / n as f64;
        pts.push([start[0] + t * dx, start[1] + t * dy, start[2] + t * dz]);
    }
    pts
}

fn run(cfg: NavdConfig) -> Result<(), String> {
    let session = BusSession::open(cfg.domain_id, None)?;

    // Subscribers
    let tf_sub = session.declare_typed_subscriber::<msg::TFMessage>(
        topics::TF.wire_key,
        topics::TF.qos,
    )?;
    let odom_sub = session.declare_typed_subscriber::<msg::Odometry>(
        topics::ODOMETRY.wire_key,
        topics::ODOMETRY.qos,
    )?;
    let cloud_sub = session.declare_typed_subscriber::<msg::PointCloud2>(
        topics::REGISTERED_CLOUD.wire_key,
        topics::REGISTERED_CLOUD.qos,
    )?;
    let driver_sub = session.declare_typed_subscriber::<msg::DriverControlState>(
        topics::DRIVER_CONTROL_STATE.wire_key,
        topics::DRIVER_CONTROL_STATE.qos,
    )?;
    let nav_cmd_sub = session.declare_typed_subscriber::<msg::NavigationCommandRequest>(
        topics::NAV_COMMAND_REQUEST.wire_key,
        topics::NAV_COMMAND_REQUEST.qos,
    )?;
    let plan_req_sub = session.declare_typed_subscriber::<msg::PlanRequest>(
        topics::PLAN_REQUEST.wire_key,
        topics::PLAN_REQUEST.qos,
    )?;
    let op_ctrl_sub = session.declare_typed_subscriber::<msg::OperatorMotionControl>(
        topics::OPERATOR_MOTION_CONTROL.wire_key,
        topics::OPERATOR_MOTION_CONTROL.qos,
    )?;
    let op_sample_sub = session.declare_typed_subscriber::<msg::OperatorMotionSample>(
        topics::OPERATOR_MOTION_SAMPLE.wire_key,
        topics::OPERATOR_MOTION_SAMPLE.qos,
    )?;
    let geofence_sub = session.declare_typed_subscriber::<msg::GeofenceCommandRequest>(
        topics::GEOFENCE_COMMAND.wire_key,
        topics::GEOFENCE_COMMAND.qos,
    )?;
    let exec_grid_sub = session.declare_typed_subscriber::<msg::ExplorationExecutionGrid>(
        topics::EXPLORATION_EXECUTION_SNAPSHOT.wire_key,
        topics::EXPLORATION_EXECUTION_SNAPSHOT.qos,
    )?;
    let seg_req_sub = session.declare_typed_subscriber::<msg::ExplorationSegmentRequest>(
        topics::EXPLORATION_SEGMENT_REQUEST.wire_key,
        topics::EXPLORATION_SEGMENT_REQUEST.qos,
    )?;
    let insp_req_sub = session.declare_typed_subscriber::<msg::InspectionTaskRequest>(
        topics::INSPECTION_TASK_REQUEST.wire_key,
        topics::INSPECTION_TASK_REQUEST.qos,
    )?;
    let insp_evid_sub = session.declare_typed_subscriber::<msg::InspectionEvidenceResult>(
        topics::INSPECTION_EVIDENCE_RESULT.wire_key,
        topics::INSPECTION_EVIDENCE_RESULT.qos,
    )?;
    let map_clear_sub = session.declare_typed_subscriber::<msg::Bool>(
        topics::MAP_CLEARING.wire_key,
        topics::MAP_CLEARING.qos,
    )?;
    let cloud_clear_sub = session.declare_typed_subscriber::<msg::Bool>(
        topics::CLOUD_CLEARING.wire_key,
        topics::CLOUD_CLEARING.qos,
    )?;
    let maps_state_sub = session.declare_typed_subscriber::<msg::MapRuntimeState>(
        topics::MAPS_STATE.wire_key,
        topics::MAPS_STATE.qos,
    )?;
    let loc_health_sub = session.declare_typed_subscriber::<msg::Text>(
        topics::LOCALIZATION_HEALTH.wire_key,
        topics::LOCALIZATION_HEALTH.qos,
    )?;
    let loc_quality_sub = session.declare_typed_subscriber::<msg::Float32>(
        topics::LOCALIZATION_QUALITY.wire_key,
        topics::LOCALIZATION_QUALITY.qos,
    )?;
    let posture_ack_sub = session.declare_typed_subscriber::<msg::MotionPostureAck>(
        topics::MOTION_POSTURE_ACK.wire_key,
        topics::MOTION_POSTURE_ACK.qos,
    )?;

    // Publishers
    let cmd_vel_pub = session.declare_typed_publisher::<msg::FinalVelocityCommand>(
        topics::CMD_VEL.wire_key,
        topics::CMD_VEL.qos,
    )?;
    let posture_req_pub = session.declare_typed_publisher::<msg::MotionPostureRequest>(
        topics::MOTION_POSTURE_REQUEST.wire_key,
        topics::MOTION_POSTURE_REQUEST.qos,
    )?;
    let nav_ack_pub = session.declare_typed_publisher::<msg::NavigationCommandAck>(
        topics::NAV_COMMAND_ACK.wire_key,
        topics::NAV_COMMAND_ACK.qos,
    )?;
    let nav_state_pub = session.declare_typed_publisher::<msg::NavigationState>(
        topics::NAV_STATE.wire_key,
        topics::NAV_STATE.qos,
    )?;
    let goal_status_pub = session.declare_typed_publisher::<msg::NavigationGoalStatus>(
        topics::NAV_GOAL_STATUS.wire_key,
        topics::NAV_GOAL_STATUS.qos,
    )?;
    let global_path_pub = session.declare_typed_publisher::<msg::Path>(
        topics::GLOBAL_PATH.wire_key,
        topics::GLOBAL_PATH.qos,
    )?;
    let local_path_pub = session.declare_typed_publisher::<msg::Path>(
        topics::LOCAL_PATH.wire_key,
        topics::LOCAL_PATH.qos,
    )?;
    let plan_result_pub = session.declare_typed_publisher::<msg::PlanResult>(
        topics::PLAN_RESULT.wire_key,
        topics::PLAN_RESULT.qos,
    )?;
    let op_ack_pub = session.declare_typed_publisher::<msg::OperatorMotionAck>(
        topics::OPERATOR_MOTION_ACK.wire_key,
        topics::OPERATOR_MOTION_ACK.qos,
    )?;
    let op_status_pub = session.declare_typed_publisher::<msg::OperatorMotionStatus>(
        topics::OPERATOR_MOTION_STATUS.wire_key,
        topics::OPERATOR_MOTION_STATUS.qos,
    )?;
    let geofence_ack_pub = session.declare_typed_publisher::<msg::GeofenceCommandAck>(
        topics::GEOFENCE_RESPONSE.wire_key,
        topics::GEOFENCE_RESPONSE.qos,
    )?;
    let geofence_alert_pub = session.declare_typed_publisher::<msg::GeofenceAlert>(
        topics::GEOFENCE_ALERT.wire_key,
        topics::GEOFENCE_ALERT.qos,
    )?;
    let seg_ack_pub = session.declare_typed_publisher::<msg::ExplorationSegmentAck>(
        topics::EXPLORATION_SEGMENT_ACK.wire_key,
        topics::EXPLORATION_SEGMENT_ACK.qos,
    )?;
    let seg_status_pub = session.declare_typed_publisher::<msg::ExplorationSegmentStatus>(
        topics::EXPLORATION_SEGMENT_STATUS.wire_key,
        topics::EXPLORATION_SEGMENT_STATUS.qos,
    )?;
    let insp_ack_pub = session.declare_typed_publisher::<msg::InspectionTaskAck>(
        topics::INSPECTION_TASK_ACK.wire_key,
        topics::INSPECTION_TASK_ACK.qos,
    )?;
    let insp_event_pub = session.declare_typed_publisher::<msg::InspectionTaskEvent>(
        topics::INSPECTION_TASK_EVENT.wire_key,
        topics::INSPECTION_TASK_EVENT.qos,
    )?;
    let insp_status_pub = session.declare_typed_publisher::<msg::InspectionStatus>(
        topics::INSPECTION_STATUS.wire_key,
        topics::INSPECTION_STATUS.qos,
    )?;

    let mut rt = NavdRuntime::new(cfg);

    // Prewarm static map in background if configured at startup.
    if rt.has_valid_static_map() {
        let _ = rt.planner.submit(PlanWorkerJob::Prewarm {
            request_id: "startup-prewarm".to_owned(),
            map_path: PathBuf::from(&rt.map_path),
            identity: rt.map_identity(),
            options: rt.cfg.octo_options,
        });
    }

    if let Some(ref p) = rt.cfg.status_file {
        rt.write_status_file(p);
    }

    let tick_period = Duration::from_secs_f64(1.0 / rt.cfg.tick_hz);
    let status_period = Duration::from_secs_f64(rt.cfg.status_s);
    let mut last_status = Instant::now();
    let mut last_nav_state = Instant::now() - Duration::from_secs(1);
    let mut cmd_vel_msg = msg::FinalVelocityCommand {
        host_boot_id: rt.host_boot_id.clone(),
        producer_boot_id: rt.boot_id.clone(),
        ..Default::default()
    };

    while !STOP_REQUESTED.load(Ordering::Relaxed) {
        if let Some(ref stop_path) = rt.cfg.stop_file {
            if stop_path.exists() {
                break;
            }
        }
        let loop_start = Instant::now();
        let now_s = now_seconds();
        let mono_s = rt.start_instant.elapsed().as_secs_f64();
        rt.counters.ticks += 1;
        rt.has_health_pub = loc_health_sub.matched_publishers() > 0;
        let mut status_dirty = false;

        // 1. Drain latest sensor & state inputs.
        while let Ok(Some((tf, _))) = tf_sub.take() {
            if let Some(next_tf) = RigidTransform::from_tf_frames(&tf, &rt.map_frame, "odom") {
                if let Some(prev_tf) = rt.map_odom_tf {
                    if is_tf_jump(&prev_tf, &next_tf) {
                        rt.cancel_active_goal("map_frame_jump", &goal_status_pub);
                        rt.cancel_active_segment(
                            "map_frame_jump",
                            SEGMENT_STATE_CANCELLED,
                            &seg_status_pub,
                        );
                        rt.cancel_active_inspection("map_frame_jump", now_s);
                        rt.teleop_avoid.reset();
                        rt.operator.clear("map_frame_jump");
                        rt.smoother.reset();
                        rt.reset_spatial_state(false, Some(&global_path_pub));
                        rt.last_tf_jump_mono_s = mono_s;
                        status_dirty = true;
                    }
                }
                rt.map_odom_tf = Some(next_tf);
                rt.last_map_odom_at_s = mono_s;
                if next_tf.stamp_s.is_finite() && next_tf.stamp_s > 0.0 {
                    rt.map_odom_buf.push(next_tf.stamp_s, next_tf);
                }
            }
        }

        while let Ok(Some((health, _))) = loc_health_sub.take() {
            if rt.loc_gate.on_health_json(&health.data, mono_s) {
                rt.cancel_active_goal("map_frame_jump", &goal_status_pub);
                rt.cancel_active_segment(
                    "map_frame_jump",
                    SEGMENT_STATE_CANCELLED,
                    &seg_status_pub,
                );
                rt.cancel_active_inspection("map_frame_jump", now_s);
                rt.teleop_avoid.reset();
                rt.operator.clear("map_frame_jump");
                rt.smoother.reset();
                rt.reset_spatial_state(false, Some(&global_path_pub));
                rt.last_tf_jump_mono_s = mono_s;
                status_dirty = true;
            }
        }
        while let Ok(Some((qual, _))) = loc_quality_sub.take() {
            rt.loc_gate.on_quality(qual.data, mono_s);
        }

        while let Ok(Some((odom, _))) = odom_sub.take() {
            let p = &odom.pose.pose.position;
            let q = &odom.pose.pose.orientation;
            if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
                rt.last_odom_frame_id = odom.header.frame_id.clone();
                rt.measured_twist = LtNavTwist {
                    vx: odom.twist.twist.linear.x,
                    vy: odom.twist.twist.linear.y,
                    wz: odom.twist.twist.angular.z,
                };
                rt.counters.odom_rx += 1;
                let odom_stamp = (odom.header.stamp.sec as f64)
                    + (odom.header.stamp.nanosec as f64) * 1e-9;
                let ob = RigidTransform::from_odometry(&odom).unwrap_or(RigidTransform {
                    tx: p.x,
                    ty: p.y,
                    tz: p.z,
                    qx: 0.0,
                    qy: 0.0,
                    qz: 0.0,
                    qw: 1.0,
                    stamp_s: odom_stamp,
                });
                let map_body = if odom.header.frame_id == "odom" && rt.map_frame != "odom" {
                    let mo = if rt.map_tf_fresh(mono_s) {
                        if odom_stamp.is_finite() && odom_stamp > 0.0 {
                            rt.map_odom_buf
                                .sample(odom_stamp, 0.50)
                                .map(|(t, _)| t)
                                .or_else(|| {
                                    rt.map_odom_tf.filter(|tf| {
                                        tf.stamp_s <= 0.0
                                            || (odom_stamp - tf.stamp_s).abs()
                                                <= rt.cfg.tf_max_age_s.max(0.1)
                                    })
                                })
                        } else {
                            rt.map_odom_tf
                        }
                    } else {
                        None
                    };
                    match mo {
                        Some(mo) => mo.compose(&ob),
                        None if rt.requires_map_tf() => {
                            rt.pose = None;
                            rt.pose_tf = None;
                            continue;
                        }
                        None => ob,
                    }
                } else {
                    ob
                };
                let pos = [map_body.tx, map_body.ty, map_body.tz];
                let yaw = if q.x == 0.0 && q.y == 0.0 && q.z == 0.0 && q.w == 0.0 {
                    yaw_from_quat(q)
                } else {
                    map_body.to_pose6d().yaw
                };
                rt.pose = Some((pos, yaw));
                rt.pose_tf = Some(map_body);
                if odom_stamp.is_finite() && odom_stamp > 0.0 {
                    rt.pose_buf.push(odom_stamp, map_body);
                    rt.update_odom_clock(odom_stamp, mono_s);
                }
                rt.last_odom_at_s = now_s;
                rt.scene.ensure_initialized(pos);
            }
        }
        if rt.requires_map_tf()
            && rt.last_odom_frame_id == "odom"
            && !rt.map_tf_fresh(mono_s)
        {
            rt.pose = None;
            rt.pose_tf = None;
        }

        if let Ok(Some((cloud, _, drained))) = cloud_sub.take_latest() {
            rt.counters.cloud_rx += drained as u64;
            rt.pending_cloud = Some((cloud, 0));
        }
        if let Some((cloud, waited)) = rt.pending_cloud.take() {
            let needs_body_tf = matches!(
                cloud.header.frame_id.as_str(),
                "body" | "base_link" | "base" | "lidar_link"
            );
            let c_stamp = (cloud.header.stamp.sec as f64)
                + (cloud.header.stamp.nanosec as f64) * 1e-9;
            // Hold body-frame cloud up to 2 ticks (~20 ms) if its matching odom hasn't arrived yet.
            if needs_body_tf
                && waited < 2
                && c_stamp.is_finite()
                && c_stamp > 0.0
                && rt
                    .pose_buf
                    .latest_stamp()
                    .is_some_and(|latest| c_stamp > latest + 0.002 && (c_stamp - latest) <= 0.25)
            {
                rt.pending_cloud = Some((cloud, waited + 1));
            } else if !(rt.requires_map_tf() && rt.pose_tf.is_none()) {
                let map_body = if c_stamp.is_finite() && c_stamp > 0.0 {
                    rt.pose_buf
                        .sample(c_stamp, 0.35)
                        .map(|(t, _)| t)
                        .or_else(|| {
                            rt.pose_tf.filter(|tf| {
                                tf.stamp_s <= 0.0 || (c_stamp - tf.stamp_s).abs() <= 0.35
                            })
                        })
                } else {
                    rt.pose_tf
                };
                let map_odom = if c_stamp.is_finite() && c_stamp > 0.0 {
                    rt.map_odom_buf
                        .sample(c_stamp, 0.50)
                        .map(|(t, _)| t)
                        .or_else(|| {
                            rt.map_odom_tf.filter(|tf| {
                                tf.stamp_s <= 0.0 || (c_stamp - tf.stamp_s).abs() <= 0.50
                            })
                        })
                } else {
                    rt.map_odom_tf
                }
                .or_else(|| {
                    (!rt.requires_map_tf()).then_some(RigidTransform {
                        tx: 0.0,
                        ty: 0.0,
                        tz: 0.0,
                        qx: 0.0,
                        qy: 0.0,
                        qz: 0.0,
                        qw: 1.0,
                        stamp_s: c_stamp,
                    })
                });
                let origin_tf = map_body.or(rt.pose_tf);
                let origin = origin_tf
                    .map(|tf| {
                        tf.transform_point([
                            rt.cfg.sensor_offset_x_m,
                            rt.cfg.sensor_offset_y_m,
                            rt.cfg.sensor_offset_z_m,
                        ])
                    })
                    .or_else(|| {
                        rt.pose.map(|(p, yaw)| {
                            let (sy, cy) = yaw.sin_cos();
                            [
                                p[0] + cy * rt.cfg.sensor_offset_x_m - sy * rt.cfg.sensor_offset_y_m,
                                p[1] + sy * rt.cfg.sensor_offset_x_m + cy * rt.cfg.sensor_offset_y_m,
                                p[2] + rt.cfg.sensor_offset_z_m,
                            ]
                        })
                    })
                    .unwrap_or([0.0, 0.0, rt.cfg.sensor_offset_z_m]);
                rt.last_sensor_origin = origin;
                let cloud_mono_s = rt.start_instant.elapsed().as_secs_f64();
                // For map-frame clouds with lagged odom, still pass `origin_tf` so ground_z
                // subtracts `support_height_m` instead of using base Z.
                let body_for_ingest = if matches!(cloud.header.frame_id.as_str(), "map" | "") {
                    origin_tf
                } else {
                    map_body
                };
                rt.scene.submit_cloud_transformed_opts(
                    origin,
                    cloud,
                    body_for_ingest,
                    map_odom,
                    now_s,
                    cloud_mono_s,
                    rt.is_grounded_posture(),
                );
            }
        }
        rt.scene.poll_snapshot();

        while let Ok(Some((ds, _))) = driver_sub.take() {
            if rt.handle_driver_control_state(
                &ds,
                mono_s,
                now_s,
                &goal_status_pub,
                &seg_status_pub,
            ) {
                status_dirty = true;
            }
        }

        while let Ok(Some((ack, _))) = posture_ack_sub.take() {
            rt.handle_posture_ack(
                &ack,
                now_s,
                &posture_req_pub,
                &nav_ack_pub,
                &goal_status_pub,
                &seg_status_pub,
            );
            status_dirty = true;
        }
        rt.tick_posture(&posture_req_pub, &nav_ack_pub);

        while let Ok(Some((ms, _))) = maps_state_sub.take() {
            if ms.active_map.present && !ms.active_map.map_id.is_empty() {
                if ms.active_map.map_id != rt.map_id
                    || ms.active_map.content_epoch != rt.map_content_epoch
                {
                    rt.map_id = ms.active_map.map_id.clone();
                    rt.map_content_epoch = ms.active_map.content_epoch.max(1);
                    if !ms.active_map.frame_id.is_empty() {
                        rt.map_frame = ms.active_map.frame_id.clone();
                    }
                    rt.inspection_exec
                        .on_map_changed(rt.map_id.as_bytes(), rt.map_content_epoch);
                }
            }
        }

        while let Ok(Some((flag, _))) = map_clear_sub.take() {
            if flag.data {
                rt.scene.clear();
                rt.local_esdf.invalidate();
            }
        }
        while let Ok(Some((flag, _))) = cloud_clear_sub.take() {
            if flag.data {
                rt.scene.clear();
                rt.local_esdf.invalidate();
            }
        }

        if let Ok(Some((grid, _, _))) = exec_grid_sub.take_latest() {
            rt.exec_grid = Some((grid, now_s));
        }

        // 2. Process control commands & queries.
        while let Ok(Some((req, _))) = nav_cmd_sub.take() {
            rt.handle_nav_command(
                &req,
                now_s,
                &nav_ack_pub,
                &goal_status_pub,
                &global_path_pub,
                &seg_status_pub,
                &posture_req_pub,
            );
            status_dirty = true;
        }

        while let Ok(Some((req, _))) = plan_req_sub.take() {
            if let Some((start_pos, start_yaw)) = rt.pose {
                if rt.has_valid_static_map() {
                    rt.submit_live_map_clear(mono_s, true);
                    let _ = rt.planner.submit(PlanWorkerJob::PlanQuery {
                        request_id: req.request_id,
                        map_path: PathBuf::from(&rt.map_path),
                        identity: rt.map_identity(),
                        start: mls_pose(start_pos, start_yaw),
                        goal: mls_pose([req.goal.x, req.goal.y, req.goal.z], 0.0),
                        options: rt.cfg.octo_options,
                        no_go: rt.geofence.mls_no_go_regions(),
                        live_obstacles: rt.live_obstacle_columns_for_plan(),
                    });
                } else {
                    let pts = sample_straight_line(start_pos, [req.goal.x, req.goal.y, req.goal.z], 0.5);
                    let _ = plan_result_pub.publish(&msg::PlanResult {
                        header: now_header(&rt.map_frame),
                        request_id: req.request_id,
                        feasible: true,
                        start_valid: true,
                        reason: "open_space".to_owned(),
                        elapsed_ms: 0.1,
                        planner: "direct_3d".to_owned(),
                        start: msg::Point {
                            x: start_pos[0],
                            y: start_pos[1],
                            z: start_pos[2],
                        },
                        goal: req.goal,
                        path: pts
                            .into_iter()
                            .map(|p| msg::Point { x: p[0], y: p[1], z: p[2] })
                            .collect(),
                    });
                }
            }
        }

        while let Ok(Some((ctrl, _))) = op_ctrl_sub.take() {
            rt.counters.op_ctrl_rx += 1;
            let ack = rt.operator.handle_control(
                &ctrl,
                now_s,
                rt.control_mode,
                rt.cfg.allow_teleop_takeover,
                rt.estop,
                rt.output_seq,
            );
            let _ = op_ack_pub.publish(&ack);
            status_dirty = true;
        }

        while let Ok(Some((sample, _))) = op_sample_sub.take() {
            rt.counters.op_sample_rx += 1;
            rt.operator.handle_sample(
                &sample,
                now_s,
                rt.cfg.teleop_cmd_max_age_s,
                rt.estop,
            );
        }

        while let Ok(Some((req, _))) = geofence_sub.take() {
            rt.counters.geofence_rx += 1;
            let ack = rt.geofence.handle_command(&req);
            let _ = geofence_ack_pub.publish(&ack);
        }

        while let Ok(Some((req, _))) = seg_req_sub.take() {
            rt.handle_segment_request(
                &req,
                now_s,
                &seg_ack_pub,
                &seg_status_pub,
                &goal_status_pub,
                &local_path_pub,
            );
        }

        while let Ok(Some((req, _))) = insp_req_sub.take() {
            rt.handle_inspection_request(&req, now_s, &insp_ack_pub, &goal_status_pub);
        }
        while let Ok(Some((res, _))) = insp_evid_sub.take() {
            rt.inspection_exec.on_action_result(
                res.request_id.as_bytes(),
                res.persisted,
                res.evidence_id.as_bytes(),
                res.reason.as_bytes(),
                now_s,
            );
        }

        // 3. Refresh live static-map obstacle clearing, collect planner results, advance inspection.
        rt.submit_live_map_clear(mono_s, false);
        rt.drain_planner_replies(
            &goal_status_pub,
            &global_path_pub,
            &local_path_pub,
            &plan_result_pub,
        );
        rt.drain_scan_replies(&local_path_pub);
        rt.tick_inspection(
            now_s,
            &goal_status_pub,
            &global_path_pub,
            &seg_status_pub,
            &insp_event_pub,
            &insp_status_pub,
        );

        // 4. Compute safe final velocity command & publish `/nav/cmd_vel`.
        let final_cmd = rt.compute_control(
            now_s,
            &goal_status_pub,
            &global_path_pub,
            &local_path_pub,
            &seg_status_pub,
            &geofence_alert_pub,
        );
        if rt.cfg.publish_cmd_vel {
            rt.output_seq += 1;
            rt.counters.cmd_vel_tx += 1;
            cmd_vel_msg.output_seq = rt.output_seq;
            cmd_vel_msg.source_boottime_ns = now_boottime_ns();
            cmd_vel_msg.source_wall_ns = now_unix_ns();
            cmd_vel_msg.twist = twist_to_msg(final_cmd);
            let _ = cmd_vel_pub.publish(&cmd_vel_msg);
            let is_zero = linear_speed(final_cmd) < 1e-4 && final_cmd.wz.abs() < 1e-4;
            rt.stop_evidence.on_cmd_published(is_zero);
        }

        // 5. Publish periodic NavigationState & OperatorMotionStatus (10 Hz or immediately on control change).
        if status_dirty || last_nav_state.elapsed() >= Duration::from_millis(100) {
            let nav_state = rt.build_nav_state();
            let _ = nav_state_pub.publish(&nav_state);
            let op_status =
                rt.operator
                    .status_msg(rt.last_teleop_cmd, rt.last_final_cmd, rt.output_seq);
            let _ = op_status_pub.publish(&op_status);
            last_nav_state = Instant::now();
        }

        let elapsed = loop_start.elapsed();
        let overrun_ms = elapsed
            .checked_sub(tick_period)
            .map(|d| d.as_secs_f64() * 1000.0)
            .unwrap_or(0.0);
        if rt.loop_overrun_history.len() >= 512 {
            rt.loop_overrun_history.pop_front();
            rt.loop_history_first_seq += 1;
        }
        rt.loop_overrun_history.push_back(overrun_ms);

        if let Some(ref p) = rt.cfg.status_file {
            if status_dirty || last_status.elapsed() >= status_period {
                rt.write_status_file(p);
                last_status = Instant::now();
            }
        }

        if elapsed < tick_period {
            thread::sleep(tick_period - elapsed);
        }
    }

    // Motion-safe shutdown: emit final zero command and flush status JSON.
    if rt.cfg.publish_cmd_vel {
        rt.output_seq += 1;
        rt.last_final_cmd = LtNavTwist::default();
        cmd_vel_msg.output_seq = rt.output_seq;
        cmd_vel_msg.source_boottime_ns = now_boottime_ns();
        cmd_vel_msg.source_wall_ns = now_unix_ns();
        cmd_vel_msg.twist = twist_to_msg(LtNavTwist::default());
        let _ = cmd_vel_pub.publish(&cmd_vel_msg);
    }
    if let Some(ref p) = rt.cfg.status_file {
        rt.write_status_file(p);
    }
    Ok(())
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recovery_hint_uses_local_path() {
        let mut goal = ActiveGoal {
            task_id: "t1".to_owned(),
            request_id: "r1".to_owned(),
            goal_epoch: 1,
            plan_job_id: 1,
            goal_xyz: [0.0, 5.0, 0.0],
            goal_yaw: 0.0,
            align_terminal_yaw: false,
            acceptance_radius_m: 0.25,
            paused: false,
            planning: false,
            replan_in_flight: false,
            spline_dirty: false,
            from_inspection: false,
            reference_path: Vec::new(),
            reference_path_flat: Vec::new(),
            cancel_flag: Arc::new(AtomicBool::new(false)),
        };
        assert_eq!(recovery_goal_hint(&goal, [0.0, 0.0, 0.0]), [0.0, 5.0, 0.0]);

        goal.set_reference_path(vec![
            [0.0, 0.0, 0.0],
            [0.8, 0.0, 0.0],
            [1.6, 0.0, 0.0],
            [1.6, 5.0, 0.0],
            [0.0, 5.0, 0.0],
        ]);
        // Picks the >= 1.2 m local corridor waypoint ahead rather than final behind-wall goal.
        assert_eq!(recovery_goal_hint(&goal, [0.0, 0.0, 0.0]), [1.6, 0.0, 0.0]);
    }

    // Detects sloped stair segments inside the robot body window without triggering on flat landings.
    #[test]
    fn stair_override_detects_slope_band() {
        let route = flatten_path_xyz(&[
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.6, 0.0, 0.0],
            [2.6, 0.0, 0.25],
            [3.6, 0.0, 0.50],
            [4.2, 0.0, 0.65],
            [5.2, 0.0, 0.65],
            [6.0, 0.0, 0.65],
        ]);
        assert!(!ref_route_on_stair([0.4, 0.0, 0.0], &route), "flat lower landing must stay ordinary");
        assert!(ref_route_on_stair([2.8, 0.0, 0.30], &route), "mid-stair pose must enable stair override");
        assert!(!ref_route_on_stair([5.4, 0.0, 0.65], &route), "flat upper landing must stay ordinary");
    }

    // Verifies rear pedestrians do not mask static corridor blockages, smooth cruise detours
    // never trigger proactive replans, forward corridor actors suppress static replans, and
    // sustained slow/blocked corridor barricades trigger proactively within ~0.5 s with cooldown.
    #[test]
    fn corridor_filter_and_proactive_gate() {
        use lingtu_nav_core::scan_grid::{
            LtScanGridConfig, LtScanPrediction, ScanBitmaps, ScanGrid,
        };

        let (sx, sy, sz, res) = (100_i32, 80_i32, 20_i32, 0.10_f64);
        let aabb_min = [-5.0, -4.0, 0.0];
        let aabb_max = [5.0, 4.0, 2.0];
        let bytes = ((sx * sy * sz) as usize + 7) / 8;
        let mut inf = vec![0u8; bytes];
        // Paint static barricade across corridor at x in [1.4, 1.8], y in [-1.0, 1.0], z in [0.1, 1.2].
        for z in 1..12 {
            for y in 30..=50 {
                for x in 64..=68 {
                    let idx = ((z as usize) * (sy as usize) + (y as usize)) * (sx as usize)
                        + (x as usize);
                    inf[idx >> 3] |= 1u8 << (idx & 7);
                }
            }
        }
        let meas = inf.clone();
        let make_grid = |preds: Vec<LtScanPrediction>| -> ScanGrid {
            let cfg = LtScanGridConfig {
                valid: 1,
                check_obstacle: 1,
                collision_valid: 1,
                allow_boundary_departure: 0,
                configured_resolution: res,
                cylinder_offset: 0.17,
                cylinder_radius: 0.31,
                clearance_below: 0.20,
                clearance_above: 0.60,
                heading_align_threshold_rad: 0.9,
                max_departure_yaw_rate_rad_s: 1.0,
                heading_sweep_padding: 0.0,
                robot_yaw: 0.0,
                robot_pos: [0.0, 0.0, 0.45],
                prediction_age_s: 0.0,
                prediction_horizon_s: 1.0,
                size_x: sx,
                size_y: sy,
                size_z: sz,
                resolution: res,
                aabb_min,
                aabb_max,
                grid_from_planning_translation: [0.0; 3],
                grid_from_planning_yaw: 0.0,
                grid_from_planning_cos: 1.0,
                grid_from_planning_sin: 0.0,
                inflated_bits: std::ptr::null(),
                inflated_bytes: 0,
                measured_bits: std::ptr::null(),
                measured_bytes: 0,
                body_headings: std::ptr::null(),
                body_headings_count: 0,
                no_go_boxes: std::ptr::null(),
                no_go_count: 0,
                predictions: std::ptr::null(),
                prediction_count: 0,
            };
            ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), preds, None, None)
        };

        let pos = [0.0, 0.0, 0.45];
        let yaw = 0.0;
        let ref_flat = flatten_path_xyz(&[
            [0.0, 0.0, 0.45],
            [1.0, 0.0, 0.45],
            [2.0, 0.0, 0.45],
            [4.0, 0.0, 0.45],
        ]);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };

        // 1. Pedestrian pacing 3.5 m BEHIND robot must not count as corridor-blocking.
        let rear_pred = LtScanPrediction {
            start_x: -3.5,
            start_y: 0.1,
            end_x: -3.0,
            end_y: 0.1,
            radius: 0.35,
            min_z: 0.0,
            max_z: 1.8,
        };
        let grid_rear = make_grid(vec![rear_pred]);
        let view_rear = grid_rear.view(bits);
        let rear_preds = CorridorDynamicFilter::count_blocking_view_flat(
            pos,
            yaw,
            &ref_flat,
            &view_rear,
            DEFAULT_CORRIDOR_AHEAD_M,
            DEFAULT_HALF_WIDTH_M,
        );
        assert_eq!(
            rear_preds, 0,
            "rear pedestrian must be filtered out of forward corridor"
        );

        let mut gate = ProactiveReplanGate::default();
        // 2. Smooth cruise (>= 0.30 m/s), stairs, near-goal (<= 1.2 m), and pure yaw align must skip.
        let mut stair_checks = 0usize;
        assert!(!gate.should_probe(1.0, 4.0, 0.50, false, false, || {
            stair_checks += 1;
            false
        }));
        assert_eq!(stair_checks, 0, "cruise fast-path must skip stair scan");
        assert!(!gate.should_probe(1.0, 4.0, 0.10, false, false, || true));
        assert!(!gate.should_probe(1.0, 1.0, 0.10, false, false, || false));
        assert!(!gate.should_probe(1.0, 4.0, 0.0, false, true, || false));

        // 3. Slowed facing static barricade + rear pedestrian: probe 1 arms, 0.25 s throttled,
        //    probe 2 at +0.50 s triggers proactive replan, then 1.5 s cooldown suppresses chatter.
        assert!(gate.should_probe(1.00, 4.0, 0.15, false, false, || false));
        assert!(gate.evaluate(pos, &ref_flat, res, 1.00, &view_rear, rear_preds).is_none());
        assert!(!gate.should_probe(1.25, 4.0, 0.15, false, false, || false));
        assert!(gate.should_probe(1.50, 4.0, 0.15, false, false, || false));
        let span = gate
            .evaluate(pos, &ref_flat, res, 1.50, &view_rear, rear_preds)
            .expect("sustained static corridor blockage must trigger proactive replan");
        assert!(
            span.0[0] >= 1.0 && span.0[0] <= 2.2 && span.1 >= 0.3,
            "expected barricade span near x=1.6 m, got {span:?}"
        );
        assert!(
            !gate.should_probe(2.50, 4.0, 0.0, true, false, || false),
            "1.5 s cooldown must hold after proactive trigger"
        );

        // 4. Pedestrian inside forward corridor must suppress static proactive replan.
        let fwd_pred = LtScanPrediction {
            start_x: 1.5,
            start_y: 0.0,
            end_x: 1.2,
            end_y: 0.0,
            radius: 0.35,
            min_z: 0.0,
            max_z: 1.8,
        };
        let grid_fwd = make_grid(vec![fwd_pred]);
        let view_fwd = grid_fwd.view(bits);
        let fwd_preds = CorridorDynamicFilter::count_blocking_view_flat(
            pos,
            yaw,
            &ref_flat,
            &view_fwd,
            DEFAULT_CORRIDOR_AHEAD_M,
            DEFAULT_HALF_WIDTH_M,
        );
        assert_eq!(fwd_preds, 1);
        assert!(gate.should_probe(3.20, 4.0, 0.10, false, false, || false));
        assert!(gate.evaluate(pos, &ref_flat, res, 3.20, &view_fwd, fwd_preds).is_none());
        assert!(gate.should_probe(3.80, 4.0, 0.10, false, false, || false));
        assert!(
            gate.evaluate(pos, &ref_flat, res, 3.80, &view_fwd, fwd_preds).is_none(),
            "forward corridor dynamic actor must suppress static global replan"
        );
    }

    // forward_ref_target must look ahead along the path, never back at reference_path[0].
    #[test]
    fn forward_ref_target_and_scan_clock_monotonic() {
        let path = [
            [0.0, 0.0, 0.45],
            [2.0, 0.0, 0.45],
            [4.0, 0.0, 0.45],
        ];
        let tgt = forward_ref_target(&path, [1.8, 0.02, 0.45], [4.0, 0.0, 0.45], 0.15);
        assert!(
            tgt[0] > 1.90 && tgt[0] < 2.05,
            "expected forward target ~1.95 m, got {tgt:?}"
        );

        let mut rt = NavdRuntime::new(NavdConfig::default());
        rt.update_odom_clock(100.0, 1.00);
        let t0 = rt.scan_clock_s(1.00);
        let t1 = rt.scan_clock_s(1.01);
        let t2 = rt.scan_clock_s(1.05);
        assert!(t1 > t0 && t2 > t1, "scan_clock_s must advance between odom ticks");
        // Jittered odom slightly behind extrapolated mono time must remain monotonic.
        rt.update_odom_clock(100.08, 1.10);
        let t3 = rt.scan_clock_s(1.10);
        assert!(t3 >= t2, "scan_clock_s regressed across jittered odom: {t2} -> {t3}");
    }
}
