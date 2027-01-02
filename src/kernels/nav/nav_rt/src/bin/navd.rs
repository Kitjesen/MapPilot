//! Pure-Rust `navd` navigation daemon directly backed by `lingtu_nav_core`,
//! `lingtu_toponav_rs`, `lingtu_inspection_core_rs`, and `lingtu_zenoh_bus`.

#![recursion_limit = "256"]

use std::collections::{HashMap, VecDeque};
use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Condvar, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_inspection_core_rs::{
    ArrivalSample, CheckpointLoadState, Executor as InspectionExecutor,
    RunState as InspectionRunState, RunStatus as InspectionRunStatus, Store as InspectionStore,
    TaskEvent as InspectionTaskEvent,
};
use lingtu_map_core_rs::terrain_semantics::{
    decode_snapshot, read_terrain_semantics, CombinedTerrainSemantics, TerrainCostParams,
    TerrainSemanticsGrid, TERRAIN_SEMANTICS_FILENAME,
};
use lingtu_toponav::session::{MapIdentity as TopoMapIdentity, TemporaryOverlay};
use lingtu_nav_client::client::{now_header, now_unix_ns};
use lingtu_nav_core::control::{
    cmd_safety_reason_cstr, linear_speed, LtNavSmootherConfig, LtNavSmootherState, LtNavTwist,
    LT_SAFETY_REASON_BELOW_MIN_MOTION, LT_SMOOTHER_ERR_OK,
};
use lingtu_nav_core::esdf_3d::LocalEsdf3d;
use lingtu_nav_core::mppi_3d::{Mppi3dController, Mppi3dStepOutcome};
use lingtu_nav_core::nav_fsm::{
    GoalReplanIdentity, MapIdentity as FsmMapIdentity, NavDecision, NavFsm, NavGoal as FsmGoal,
    LT_NAV_ACTION_CANCEL, LT_NAV_ACTION_FAIL, LT_NAV_ACTION_IGNORE, LT_NAV_ACTION_START_RECOVERY,
    LT_NAV_ACTION_START_REPLAN, LT_NAV_STATE_PLANNING, LT_TRIGGER_LOCAL_PLANNING_BLOCKED,
    LT_TRIGGER_RECOVERY_DONE, LT_TRIGGER_UNLOCATED_BLOCKED,
};
use lingtu_nav_core::nav_gates::{
    CorridorDynamicFilter, DEFAULT_CORRIDOR_AHEAD_M, DEFAULT_HALF_WIDTH_M,
};
use lingtu_nav_core::recovery::{
    recovery_reason_cstr, BlockageGate, LtNavBlockageGateInput, LtNavBlockageGateOutput,
    RotateRecovery, LT_BLOCKAGE_ACTION_REPLAN_LOCATED, LT_BLOCKAGE_ACTION_REPLAN_STUCK,
    LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP, LT_LOCAL_PLAN_STATUS_READY,
    LT_RECOVERY_PHASE_ESCAPE_TRANSLATE, LT_RECOVERY_REASON_SURROUNDED_BLOCKED,
    LT_RECOVERY_REASON_TURN_BLOCKED, LT_RECOVERY_STATUS_BLOCKED, LT_RECOVERY_STATUS_DONE,
    LT_RECOVERY_STATUS_RUNNING, LT_RECOVERY_STATUS_TIMEOUT,
};
use lingtu_nav_core::scan_grid::ScanGridView;
use lingtu_nav_core::teleop_avoid::{TeleopAvoidOutcome, TeleopAvoidPlanner};
use lingtu_nav_rt::geofence::GeofenceStore;
use lingtu_nav_rt::navd::{
    build_final_eval_input, build_path_msg, control_mode_name, flatten_path_xyz,
    fsm_overlay_to_topo, is_tf_jump_thresh, load_estop_latch, topo_plan_failure_reason, topo_pose,
    normalize_angle, now_boottime_ns, optional_yaw_from_quat, plan_chain_steps,
    plan_execution_segment_3d, plan_multi_legs, read_host_boot_id, save_estop_latch, twist_to_msg,
    yaw_from_quat, ActiveRoute, AsyncObstacleScene, ChainMilestone, ExecutionGrid,
    GlobalPlanWorker, LegStepErr, LocalizationGate, MultiQueryOutcome, NavdConfig,
    OperatorAuthority, PlanCommon, PlanWorkerJob, PlanWorkerReply, RequestIdCache, StopEvidence,
    SEGMENT_CMD_CANCEL, SEGMENT_CMD_EXECUTE, SEGMENT_STATE_ACCEPTED, SEGMENT_STATE_CANCELLED,
    SEGMENT_STATE_EXECUTING, SEGMENT_STATE_FAILED, SEGMENT_STATE_REACHED,
    SEGMENT_STATE_STALE_BINDING,
};
use lingtu_nav_rt::teleop_avoid::{assist_nav_scene_pitched, teleop_avoid_config};
use lingtu_nav_sensors::depth_shm::DepthShmReader;
use lingtu_nav_sensors::depth_supplement::{DepthFrame, DepthIntrinsics};
use lingtu_nav_sensors::transform::{RigidTransform, TransformBuffer};
use lingtu_zenoh_bus::generated::{enums, messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, QosProfile};
use serde_json::{json, Value};

#[path = "navd/active_goal.rs"]
mod active_goal;
#[path = "navd/autonomy_step.rs"]
mod autonomy_step;
#[path = "navd/commands.rs"]
mod commands;
#[path = "navd/control_tick.rs"]
mod control_tick;
#[path = "navd/goal_flow.rs"]
mod goal_flow;
#[path = "navd/lifecycle.rs"]
mod lifecycle;
#[path = "navd/loop_run.rs"]
mod loop_run;
#[path = "navd/mapless.rs"]
mod mapless;
#[path = "navd/semantic_views.rs"]
mod semantic_views;
#[path = "navd/status.rs"]
mod status;
#[path = "navd/waypoint_flow.rs"]
mod waypoint_flow;

use active_goal::*;
use loop_run::{run, NavdPubs};
use mapless::*;
use status::*;
use waypoint_flow::ViaMilestone;

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);
const SEM_HAZARD_COST_THRESH: f64 = 6.5;
const SEMANTIC_REPLAN_COOLDOWN_S: f64 = 1.5;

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
    SystemTime::now().duration_since(UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64())
}

fn cstr_str(bytes: &'static [u8]) -> &'static str {
    let len = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    std::str::from_utf8(&bytes[..len]).unwrap_or("unknown")
}

#[derive(Default)]
struct DriverTrack {
    seen: bool,
    connected: bool,
    motors_enabled: Option<bool>,
    fsm: String,
    critical_fault: bool,
    hw_estop: bool,
}

#[derive(Default)]
struct TerrainState {
    static_grid: Option<Arc<TerrainSemanticsGrid>>,
    static_map_path: String,
    map_no_go_key: (String, i64, String),
    map_glass_walls: usize,
    live_gen: u64,
    combined: Arc<CombinedTerrainSemantics>,
    last_semantic_replan_s: f64,
    last_glass_replan_rev: u64,
    last_glass_replan_s: f64,
}

#[derive(Default)]
struct NavdMeta {
    last_odom_body: Option<RigidTransform>,
    odom_clock_origin_s: Option<f64>,
    last_odom_rel_s: f64,
    pending_cloud: Option<(msg::PointCloud2, u8)>,
    has_health_pub: bool,
    last_topo_clear_s: f64,
    last_tf_jump_mono_s: f64,
    teleop_detour_path_active: bool,
    last_operator_takeover: bool,
    semantic_view_frame_epoch: u64,
    inspection_goal_dispatched: bool,
    inspection_odom_stamp_s: f64,
    waypoint_pending_dispatch: Option<bool>,
    waypoint_status_dirty: bool,
    last_waypoint_status_pub_s: f64,
    goal_epoch_seq: u64,
    plan_job_seq: u64,
    goal_event_seq: u64,
    state_seq: u64,
    progress: f32,
    authority_label: String,
    failure_code: String,
    last_raw_cmd: LtNavTwist,
    last_teleop_cmd: LtNavTwist,
    last_plan_accepted: bool,
    last_global_path_published: bool,
    last_local_path: Vec<[f64; 3]>,
    last_local_path_pub_s: f64,
    last_local_reason: String,
    last_near_field_stop: bool,
    last_physical_settled: bool,
    stair_profile_active: bool,
    last_profile_pub_mono_s: f64,
    last_safety_reason: String,
    loop_overrun_history: VecDeque<f64>,
    loop_util_history: VecDeque<f64>,
    loop_period_history: VecDeque<f64>,
    loop_history_first_seq: u64,
    last_geofence_alert_active: bool,
    last_geofence_alert_zone: String,
}

impl NavdMeta {
    fn new(control_mode: i32) -> Self {
        Self {
            authority_label: control_mode_name(control_mode).to_owned(),
            semantic_view_frame_epoch: 1,
            loop_history_first_seq: 1,
            last_topo_clear_s: -10.0,
            last_tf_jump_mono_s: -10.0,
            last_waypoint_status_pub_s: -10.0,
            last_local_path_pub_s: -10.0,
            last_profile_pub_mono_s: -10.0,
            ..Default::default()
        }
    }

    fn record_loop_sample(
        &mut self,
        ticks: u64,
        elapsed: Duration,
        tick_period: Duration,
        actual_period_s: Option<f64>,
    ) {
        // Exclude initial 3 cold-start warmup ticks so boot jitter does not poison control_loop_health.
        let (overrun_ms, util) = if ticks <= 3 {
            (0.0, 0.0)
        } else {
            (
                elapsed.checked_sub(tick_period).map_or(0.0, |d| d.as_secs_f64() * 1000.0),
                (elapsed.as_secs_f64() / tick_period.as_secs_f64().max(1e-9)).max(0.0),
            )
        };
        if self.loop_overrun_history.len() >= 512 {
            self.loop_overrun_history.pop_front();
            self.loop_util_history.pop_front();
            self.loop_history_first_seq += 1;
        }
        self.loop_overrun_history.push_back(overrun_ms);
        self.loop_util_history.push_back(util);
        if ticks > 3 {
            if let Some(period_s) = actual_period_s {
                if self.loop_period_history.len() >= 512 {
                    self.loop_period_history.pop_front();
                }
                self.loop_period_history.push_back(period_s * 1000.0);
            }
        }
    }
}

fn restore_inspection_checkpoint(
    store: &InspectionStore,
    exec: &mut InspectionExecutor,
) -> Option<InspectionTaskEvent> {
    let loaded = store.load_task_event_checkpoint();
    match loaded.state {
        CheckpointLoadState::Loaded => {
            let cp = loaded.event?;
            let restored = store
                .get(&cp.status.map_id, &cp.status.route_id)
                .map(|route| exec.restore(route, &cp, now_seconds()));
            let out = match restored {
                Some(res) if res.ok => (!res.replayed_terminal).then(|| {
                    let cp_res = store.put_task_event_checkpoint(&res.event);
                    if !cp_res.ok {
                        eprintln!(
                            "lingtu_navd: failed to persist restored inspection recovery event seq={}: {}",
                            res.event.sequence, cp_res.reason
                        );
                    }
                    res.event
                }),
                other => {
                    let _ = exec.set_next_task_event_sequence(cp.sequence.saturating_add(1));
                    eprintln!(
                        "lingtu_navd: inspection checkpoint seq={} not restored ({}); advancing sequence",
                        cp.sequence,
                        other.map_or_else(|| "route_missing".to_owned(), |r| r.reason)
                    );
                    None
                }
            };
            let _ = store.write_run_status(exec.status());
            out
        }
        CheckpointLoadState::Corrupt => {
            eprintln!("lingtu_navd: quarantining corrupt inspection checkpoint ({})", loaded.reason);
            let _ = store.quarantine_corrupt_checkpoint();
            None
        }
        CheckpointLoadState::NotFound | CheckpointLoadState::IoError => None,
    }
}

struct NavdRuntime {
    cfg: NavdConfig,
    boot_id: String,
    host_boot_id: String,
    start_instant: Instant,
    control_mode: i32,
    estop: bool,
    global_speed_limit: Option<f64>,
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
    stop_evidence: StopEvidence,
    loc_gate: LocalizationGate,
    pending_posture: Option<PendingPosture>,
    nav_cmd_cache: RequestIdCache<(i32, bool, String, ())>,
    insp_cmd_cache: RequestIdCache<(i32, bool, String, ())>,
    wp_cmd_cache: RequestIdCache<(i32, bool, String, (u32, u32))>,
    plan_query_inflight: HashMap<String, f64>,
    plan_query_cache: RequestIdCache<msg::PlanResult>,
    multi_plan_inflight: HashMap<String, f64>,
    multi_plan_cache: RequestIdCache<msg::MultiPlanResult>,
    operator: OperatorAuthority,
    geofence: GeofenceStore,
    scene: AsyncObstacleScene,
    smoother: LtNavSmootherState,
    planner: GlobalPlanWorker,
    replan_after_jump: bool,
    soft_replan_after_align: bool,
    route: ActiveRoute,
    mppi_local: Mppi3dController,
    local_esdf: LocalEsdf3d,
    teleop_avoid: TeleopAvoidPlanner,
    driver: DriverTrack,
    nav_fsm: NavFsm,
    recovery: RotateRecovery,
    blockage_gate: BlockageGate,
    active_goal: Option<ActiveGoal>,
    pending_goal: Option<ActiveGoal>,
    exec_grid: Option<(msg::ExplorationExecutionGrid, f64)>,
    inspection_store: Option<InspectionStore>,
    inspection_persist: Option<InspectionPersistWorker>,
    pending_startup_inspection_event: Option<InspectionTaskEvent>,
    inspection_exec: InspectionExecutor,
    waypoint_mission: Option<lingtu_nav_mission::WaypointMission>,
    output_seq: u64,
    lifecycle_state: i32,
    planning_state: i32,
    execution_state: i32,
    recovery_state: i32,
    hold_reason: String,
    last_final_cmd: LtNavTwist,
    last_command_accepted: bool,
    last_safety_stopped: bool,
    live_terrain: Option<Arc<TerrainSemanticsGrid>>,
    terrain: TerrainState,
    meta: NavdMeta,
    counters: Counters,
}

impl NavdRuntime {
    fn new(cfg: NavdConfig) -> Self {
        let host_boot_id = read_host_boot_id(Some(&cfg.product_session_id));
        let boot_id = format!("{host_boot_id}:{}:{}", std::process::id(), now_boottime_ns().max(1));
        let mut smoother = LtNavSmootherState::default();
        let _ = smoother.configure(&cfg.smoother_config());
        let geofence = GeofenceStore::new(cfg.geofence_file.clone());
        let geofence_corrupt = geofence.corrupt_on_load();
        if geofence_corrupt {
            eprintln!("lingtu_navd: blocking motion because persisted geofence file is corrupt");
        }
        let estop = load_estop_latch(cfg.estop_latch_file.as_deref());
        let scene = AsyncObstacleScene::new(&cfg);
        let nav_fsm = NavFsm::new(cfg.fsm_config())
            .unwrap_or_else(|_| NavFsm::new(Default::default()).unwrap());
        let recovery = RotateRecovery::new(cfg.recovery_config());
        let inspection_store = cfg.inspection_dir.clone().map(InspectionStore::new);
        let mut inspection_exec = InspectionExecutor::new();
        let pending_startup_inspection_event = inspection_store
            .as_ref()
            .and_then(|s| restore_inspection_checkpoint(s, &mut inspection_exec));
        let inspection_persist = cfg.inspection_dir.clone().map(InspectionPersistWorker::spawn);
        let (control_mode, map_content_epoch, sensor_offset_z_m) =
            (cfg.control_mode, cfg.map_content_epoch, cfg.sensor_offset_z_m);
        let (map_path, map_id, map_frame) =
            (cfg.map_path.clone(), cfg.map_id.clone(), cfg.map_frame.clone());
        let mut loc_gate = LocalizationGate::default();
        loc_gate.set_expected_map_id(&map_id);
        let hold_reason = if estop { "estop_latched" } else if geofence_corrupt { "geofence_corrupt" } else { "" }.to_owned();

        let mut rt = Self {
            cfg, boot_id, host_boot_id, start_instant: Instant::now(), control_mode, estop,
            global_speed_limit: None, map_path, map_id, map_content_epoch, map_frame,
            pose: None, pose_tf: None, pose_buf: TransformBuffer::new(2.0),
            map_odom_tf: None, map_odom_buf: TransformBuffer::new(2.0),
            last_map_odom_at_s: 0.0, last_odom_frame_id: String::new(),
            last_sensor_origin: [0.0, 0.0, sensor_offset_z_m],
            measured_twist: LtNavTwist::default(), last_odom_mono_s: -1.0,
            stop_evidence: StopEvidence::default(), loc_gate, pending_posture: None,
            nav_cmd_cache: RequestIdCache::new(256, 60.0),
            insp_cmd_cache: RequestIdCache::new(256, 60.0),
            wp_cmd_cache: RequestIdCache::new(256, 60.0),
            plan_query_inflight: HashMap::new(),
            plan_query_cache: RequestIdCache::new(64, 60.0),
            multi_plan_inflight: HashMap::new(),
            multi_plan_cache: RequestIdCache::new(64, 60.0),
            operator: OperatorAuthority::default(), geofence, scene, smoother,
            planner: GlobalPlanWorker::spawn(None),
            replan_after_jump: false, soft_replan_after_align: false,
            route: ActiveRoute::default(), mppi_local: Mppi3dController::new(),
            local_esdf: LocalEsdf3d::default(), teleop_avoid: TeleopAvoidPlanner::default(),
            driver: DriverTrack::default(), nav_fsm, recovery, blockage_gate: BlockageGate::default(),
            active_goal: None, pending_goal: None, exec_grid: None,
            inspection_store, inspection_persist, pending_startup_inspection_event, inspection_exec,
            waypoint_mission: None, output_seq: 0,
            lifecycle_state: enums::NavigationLifecycle::IDLE,
            planning_state: enums::NavigationPlanningState::IDLE,
            execution_state: enums::NavigationExecutionState::IDLE,
            recovery_state: enums::NavigationRecoveryState::IDLE,
            hold_reason, last_final_cmd: LtNavTwist::default(),
            last_command_accepted: false, last_safety_stopped: false, live_terrain: None,
            terrain: TerrainState { last_glass_replan_s: -10.0, ..Default::default() },
            meta: NavdMeta::new(control_mode), counters: Counters::default(),
        };
        rt.refresh_static_terrain();
        rt
    }

    fn rebuild_combined_terrain(&mut self) {
        self.terrain.combined = Arc::new(CombinedTerrainSemantics {
            static_grid: self.terrain.static_grid.clone(),
            live_grid: self.live_terrain.clone(),
        });
    }

    fn topo_options_for_radius(&self, requested_radius_m: f64) -> lingtu_toponav::planner::LtTopoPlannerConfig {
        let mut opts = self.cfg.topo_options;
        if requested_radius_m.is_finite() && requested_radius_m > 0.01 {
            let max_snap = requested_radius_m.max(0.30);
            let base_xy = if opts.terminal_goal_xy_tolerance_m > 0.0 {
                opts.terminal_goal_xy_tolerance_m
            } else {
                opts.terminal_goal_tolerance_m
            };
            opts.terminal_goal_xy_tolerance_m = if base_xy > 0.0 { base_xy.min(max_snap) } else { max_snap };
        }
        opts
    }

    fn refresh_map_no_go(&mut self) {
        let frame = if self.map_frame.trim().is_empty() { "map" } else { self.map_frame.trim() }.to_owned();
        let key = (self.map_path.clone(), self.map_content_epoch, frame.clone());
        if self.terrain.map_no_go_key == key && !self.geofence.map_no_go_corrupt() {
            return;
        }
        if self.map_path.is_empty() {
            self.geofence.set_map_no_go_zones(Vec::new());
            self.scene.set_map_glass_doors(Vec::new());
            self.terrain.map_glass_walls = 0;
            self.terrain.map_no_go_key = key;
            return;
        }
        let mut zones = match lingtu_nav_rt::geofence::load_map_no_go_zones(Path::new(&self.map_path), &frame) {
            Ok(z) => z.unwrap_or_default(),
            Err(err) => {
                eprintln!("[navd] error: failed to load map no_go.json for {} (frame={frame}): {err}", self.map_path);
                self.terrain.map_no_go_key = (String::new(), 0, String::new());
                self.geofence.set_map_no_go_corrupt();
                return;
            }
        };
        let (mut map_doors, mut map_glass_walls) = (Vec::new(), 0usize);
        if let Some(glass_path) = Path::new(&self.map_path)
            .parent()
            .map(|p| p.join(lingtu_map_core_rs::glass_barriers::GLASS_BARRIERS_FILENAME))
        {
            match lingtu_map_core_rs::glass_barriers::read_glass_barriers_file(&glass_path, &frame) {
                Ok(Some(barriers)) => {
                    for b in barriers {
                        match b.kind {
                            lingtu_map_core_rs::glass_barriers::GlassBarrierKind::Wall => {
                                if let Some((min, max, polygon)) = b.footprint_polygon(0.08) {
                                    zones.push(lingtu_nav_rt::geofence::MapNoGoZone {
                                        id: format!("glass_wall:{}", b.id), min, max, polygon,
                                    });
                                    map_glass_walls += 1;
                                }
                            }
                            lingtu_map_core_rs::glass_barriers::GlassBarrierKind::Door => {
                                map_doors.push((b.p0, b.p1, b.z_min, b.z_max));
                            }
                        }
                    }
                }
                Ok(None) => {}
                Err(err) => eprintln!("[navd] warning: failed to load map glass.json for {}: {err}", self.map_path),
            }
        }
        self.geofence.set_map_no_go_zones(zones);
        self.scene.set_map_glass_doors(map_doors);
        self.terrain.map_glass_walls = map_glass_walls;
        self.terrain.map_no_go_key = key;
    }

    fn refresh_static_terrain(&mut self) {
        self.refresh_map_no_go();
        if !self.cfg.terrain_semantics_enabled || self.map_path.is_empty() {
            if self.terrain.static_grid.is_some() || !self.terrain.static_map_path.is_empty() {
                self.terrain.static_grid = None;
                self.terrain.static_map_path.clear();
                self.rebuild_combined_terrain();
            }
            return;
        }
        if self.map_path == self.terrain.static_map_path {
            return;
        }
        self.terrain.static_map_path = self.map_path.clone();
        self.terrain.static_grid = Path::new(&self.map_path)
            .parent()
            .map(|p| p.join(TERRAIN_SEMANTICS_FILENAME))
            .filter(|p| p.is_file())
            .and_then(|p| read_terrain_semantics(&p).map_err(|e| eprintln!("[navd] warning: failed to load {}: {e}", p.display())).ok())
            .map(Arc::new);
        self.rebuild_combined_terrain();
    }

    fn build_plan_common(&self, start: ([f64; 3], f64), radius_m: f64) -> PlanCommon {
        PlanCommon {
            map_path: PathBuf::from(&self.map_path),
            identity: self.map_identity(),
            start: topo_pose(start.0, start.1),
            options: self.topo_options_for_radius(radius_m),
            no_go: self.geofence.topo_no_go_regions(),
            live_obstacles: self.live_obstacle_columns_for_plan(),
            terrain_semantics: self.current_terrain_for_plan(),
        }
    }

    fn current_terrain_for_plan(&self) -> Option<(Arc<CombinedTerrainSemantics>, TerrainCostParams)> {
        (self.cfg.terrain_semantics_enabled && !self.terrain.combined.is_empty())
            .then(|| (Arc::clone(&self.terrain.combined), self.cfg.terrain_cost_params))
    }

    fn on_live_terrain_updated(&mut self, mono_s: f64) {
        if !self.cfg.terrain_semantics_enabled || self.terrain.combined.is_empty() {
            return;
        }
        let pose_opt = self.pose;
        let pose_xy = pose_opt.map(|(p, _)| [p[0], p[1]]);
        let sem = Arc::clone(&self.terrain.combined);
        let params = self.cfg.terrain_cost_params;
        let hit_local = self.meta.last_local_path.iter()
            .any(|&p| sem.hazard_footprint_cost_at_body(p, &params) > SEM_HAZARD_COST_THRESH);
        let mut hit_ref = false;
        if let Some(g) = self.active_goal.as_mut() {
            if hit_local { g.spline_dirty = true; }
            hit_ref = scan_path_ahead(&g.reference_path, pose_opt.map(|(p, _)| p), |pt| {
                pose_xy.is_none_or(|pxy| (0.5..=12.0).contains(&(pt[0] - pxy[0]).hypot(pt[1] - pxy[1])))
                    && sem.hazard_footprint_cost_at_body(pt, &params) > SEM_HAZARD_COST_THRESH
            });
            if hit_ref { g.spline_dirty = true; }
        }
        if hit_ref && (mono_s - self.terrain.last_semantic_replan_s) >= SEMANTIC_REPLAN_COOLDOWN_S {
            if let Some((pos, yaw)) = pose_opt {
                if self.submit_background_replan(pos, yaw, mono_s) {
                    self.terrain.last_semantic_replan_s = mono_s;
                }
            }
        }
    }

    // Proactively submit a background TopoNav3D replan when a newly confirmed
    // glass segment intersects or blocks the active reference path ahead.
    fn check_glass_corridor_replan(&mut self, mono_s: f64) {
        let tel = self.scene.telemetry();
        let glass_rev = tel.glass_rev;
        if glass_rev == self.terrain.last_glass_replan_rev {
            return;
        }
        let segs = tel.glass_confirmed_segments.as_slice();
        if segs.is_empty() || !self.has_valid_static_map() {
            self.terrain.last_glass_replan_rev = glass_rev;
            return;
        }
        let Some((pos, yaw)) = self.pose else { return };
        let mut hit_ref = false;
        if let Some(g) = self.active_goal.as_mut() {
            if g.paused || g.planning || g.replan_in_flight || g.semantic_replan_in_flight
                || (mono_s - self.terrain.last_glass_replan_s) < SEMANTIC_REPLAN_COOLDOWN_S
                || g.reference_path.len() < 2
            {
                return;
            }
            let mut hit_far = false;
            hit_ref = scan_path_ahead(&g.reference_path, Some(pos), |pt| {
                let d = (pt[0] - pos[0]).hypot(pt[1] - pos[1]);
                if d >= 0.5 && pt_hits_glass(pt, segs) {
                    if d <= 8.0 { return true; }
                    hit_far = true;
                }
                false
            });
            // Keep revision pending when glass blocks beyond 8 m so approaching still replans.
            if hit_ref || !hit_far {
                self.terrain.last_glass_replan_rev = glass_rev;
            }
            if hit_ref { g.spline_dirty = true; }
        }
        if hit_ref {
            if !self.is_grounded_posture() {
                let ground_z = pos[2] - self.cfg.effective_support_height_m();
                let _ = self.scene.flush_plan_columns(self.last_sensor_origin, ground_z, true, false);
            }
            if self.submit_background_replan(pos, yaw, mono_s) {
                self.terrain.last_glass_replan_s = mono_s;
            }
        }
    }

    fn map_identity(&self) -> TopoMapIdentity {
        let id = if self.map_id.is_empty() { "active_map" } else { &self.map_id };
        let frame = if self.map_frame.is_empty() { "map" } else { &self.map_frame };
        TopoMapIdentity::new(id, self.map_content_epoch.max(1), frame)
    }

    fn on_steep_stair(&self, pos: [f64; 3]) -> bool {
        self.active_goal.as_ref().is_some_and(|g| ref_route_on_stair(pos, &g.reference_path_flat))
    }

    fn teleop_speed_limit(&self) -> Option<f64> { self.global_speed_limit }

    fn autonomy_speed_limit(&self) -> Option<f64> {
        let task_lim = self.active_goal.as_ref().and_then(|g| g.max_speed_mps);
        match (self.global_speed_limit, task_lim) {
            (Some(g), Some(t)) => Some(g.min(t)),
            (g, t) => g.or(t),
        }
    }

    fn apply_task_speed_limit(&mut self, task_id: &str, max_speed_mps: f64) -> (bool, String) {
        let new_limit = if max_speed_mps.is_finite() && max_speed_mps > 0.0 {
            Some(max_speed_mps)
        } else if max_speed_mps == 0.0 {
            None
        } else {
            return (false, "invalid_speed_limit".to_owned());
        };
        let label = if new_limit.is_some() { "speed_limit_updated" } else { "speed_limit_cleared" }.to_owned();
        if task_id.is_empty() {
            self.global_speed_limit = new_limit;
            return (true, label);
        }
        for slot in [&mut self.active_goal, &mut self.pending_goal] {
            if let Some(g) = slot.as_mut().filter(|g| g.task_id == task_id) {
                g.max_speed_mps = new_limit;
                return (true, label);
            }
        }
        (false, if self.active_goal.is_some() || self.pending_goal.is_some() { "task_id_mismatch" } else { "no_active_goal" }.to_owned())
    }
}

fn main() -> ExitCode {
    install_signal_handlers();
    let args: Vec<String> = env::args().skip(1).collect();
    let cfg = match NavdConfig::parse_args(&args) {
        Ok(Some(c)) => c,
        Ok(None) => return ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("lingtu_navd: {err}");
            return ExitCode::from(2);
        }
    };
    if let Err(err) = run(cfg) {
        eprintln!("lingtu_navd: fatal: {err}");
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}

#[cfg(test)]
#[path = "navd/tests.rs"]
mod tests;
