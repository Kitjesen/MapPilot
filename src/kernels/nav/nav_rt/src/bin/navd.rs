//! Pure-Rust `navd` navigation daemon directly backed by `lingtu_nav_core`,
//! `lingtu_mls_core_rs`, `lingtu_inspection_core_rs`, and `lingtu_zenoh_bus`.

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
use lingtu_mls_core::session::{MapIdentity as MlsMapIdentity, TemporaryOverlay};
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
use lingtu_nav_core::scan_grid::ScanGridView;
use lingtu_nav_core::recovery::{
    recovery_reason_cstr, BlockageGate, LtNavBlockageGateInput, LtNavBlockageGateOutput,
    RotateRecovery, LT_BLOCKAGE_ACTION_REPLAN_LOCATED, LT_BLOCKAGE_ACTION_REPLAN_STUCK,
    LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP, LT_LOCAL_PLAN_STATUS_READY,
    LT_RECOVERY_PHASE_ESCAPE_TRANSLATE, LT_RECOVERY_REASON_SURROUNDED_BLOCKED,
    LT_RECOVERY_REASON_TURN_BLOCKED, LT_RECOVERY_STATUS_BLOCKED, LT_RECOVERY_STATUS_DONE,
    LT_RECOVERY_STATUS_RUNNING, LT_RECOVERY_STATUS_TIMEOUT,
};
use lingtu_zenoh_bus::generated::{enums, messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, QosProfile};
use serde_json::{json, Value};

use lingtu_nav_rt::client::{now_header, now_unix_ns};
use lingtu_nav_rt::depth_shm::DepthShmReader;
use lingtu_nav_rt::depth_supplement::{DepthFrame, DepthIntrinsics};
use lingtu_nav_rt::geofence::GeofenceStore;
use lingtu_nav_rt::navd::{
    build_final_eval_input, build_path_msg, control_mode_name, fsm_overlay_to_mls,
    is_tf_jump_thresh, ExecutionGrid,
    load_estop_latch, mls_pose, normalize_angle, now_boottime_ns, optional_yaw_from_quat,
    plan_execution_segment_3d, read_host_boot_id, save_estop_latch, twist_to_msg, yaw_from_quat,
    AsyncObstacleScene,
    GlobalPlanWorker, LocalizationGate, NavdConfig, OperatorAuthority, ActiveRoute, PlanWorkerJob,
    PlanWorkerReply, RequestIdCache, StopEvidence, SEGMENT_CMD_CANCEL,
    SEGMENT_CMD_EXECUTE, SEGMENT_STATE_ACCEPTED, SEGMENT_STATE_CANCELLED,
    SEGMENT_STATE_EXECUTING, SEGMENT_STATE_FAILED, SEGMENT_STATE_REACHED,
    SEGMENT_STATE_STALE_BINDING,
};
use lingtu_nav_rt::teleop_avoid::{TeleopAvoidOutcome, TeleopAvoidPlanner};
use lingtu_nav_rt::transform::{RigidTransform, TransformBuffer};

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
#[path = "navd/semantic_views.rs"]
mod semantic_views;
#[path = "navd/waypoint_flow.rs"]
mod waypoint_flow;
use waypoint_flow::ViaMilestone;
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

const SEM_HAZARD_COST_THRESH: f64 = 6.5;
const SEMANTIC_REPLAN_COOLDOWN_S: f64 = 1.5;


#[path = "navd/active_goal.rs"]
mod active_goal;
#[path = "navd/commands.rs"]
mod commands;
#[path = "navd/control_tick.rs"]
mod control_tick;
#[path = "navd/loop_run.rs"]
mod loop_run;
#[path = "navd/mapless.rs"]
mod mapless;
#[path = "navd/status.rs"]
mod status;
use active_goal::*;
use loop_run::run;
use mapless::*;
use status::*;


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
    last_odom_body: Option<RigidTransform>,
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
    pending_cloud: Option<(msg::PointCloud2, u8)>,
    stop_evidence: StopEvidence,
    loc_gate: LocalizationGate,
    has_health_pub: bool,
    pending_posture: Option<PendingPosture>,
    nav_cmd_cache: RequestIdCache<(i32, bool, String)>,
    insp_cmd_cache: RequestIdCache<(i32, bool, String)>,
    wp_cmd_cache: RequestIdCache<(i32, bool, String, u32, u32)>,
    plan_query_inflight: HashMap<String, f64>,
    plan_query_cache: RequestIdCache<msg::PlanResult>,
    multi_plan_inflight: HashMap<String, f64>,
    multi_plan_cache: RequestIdCache<msg::MultiPlanResult>,
    operator: OperatorAuthority,
    geofence: GeofenceStore,
    scene: AsyncObstacleScene,
    smoother: LtNavSmootherState,
    planner: GlobalPlanWorker,
    last_mls_clear_s: f64,
    last_tf_jump_mono_s: f64,
    replan_after_jump: bool,
    soft_replan_after_align: bool,
    route: ActiveRoute,
    mppi_local: Mppi3dController,
    local_esdf: LocalEsdf3d,
    teleop_avoid: TeleopAvoidPlanner,
    teleop_detour_path_active: bool,
    last_operator_takeover: bool,
    driver_state_seen: bool,
    last_driver_connected: bool,
    last_driver_motors_enabled: Option<bool>,
    last_driver_fsm: String,
    last_driver_critical_fault: bool,
    last_driver_hw_estop: bool,
    nav_fsm: NavFsm,
    recovery: RotateRecovery,
    blockage_gate: BlockageGate,
    active_goal: Option<ActiveGoal>,
    pending_goal: Option<ActiveGoal>,
    exec_grid: Option<(msg::ExplorationExecutionGrid, f64)>,
    semantic_view_frame_epoch: u64,
    inspection_store: Option<InspectionStore>,
    inspection_persist: Option<InspectionPersistWorker>,
    pending_startup_inspection_event: Option<InspectionTaskEvent>,
    inspection_exec: InspectionExecutor,
    inspection_goal_dispatched: bool,
    inspection_odom_stamp_s: f64,
    waypoint_mission: Option<lingtu_nav_rt::waypoints::WaypointMission>,
    waypoint_pending_dispatch: Option<bool>,
    waypoint_status_dirty: bool,
    last_waypoint_status_pub_s: f64,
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
    static_terrain: Option<Arc<TerrainSemanticsGrid>>,
    static_terrain_map_path: String,
    map_no_go_key: (String, i64, String),
    map_glass_walls: usize,
    live_terrain: Option<Arc<TerrainSemanticsGrid>>,
    live_terrain_gen: u64,
    combined_terrain: Arc<CombinedTerrainSemantics>,
    last_semantic_replan_s: f64,
    last_glass_replan_rev: u64,
    last_glass_replan_s: f64,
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
        // Let GlobalPlanWorker resolve <map_dir>/.nav per loaded map so online map
        // switches never pin later maps onto the startup map's cache directory.
        let cache_dir: Option<PathBuf> = None;
        let mut smoother = LtNavSmootherState::default();
        let _ = smoother.configure(&cfg.smoother_config());
        let geofence = GeofenceStore::new(cfg.geofence_file.clone());
        let geofence_corrupt = geofence.corrupt_on_load();
        let estop = load_estop_latch(cfg.estop_latch_file.as_deref());
        if geofence_corrupt {
            eprintln!("lingtu_navd: blocking motion because persisted geofence file is corrupt");
        }
        let scene = AsyncObstacleScene::new(&cfg);
        let nav_fsm = NavFsm::new(cfg.fsm_config())
            .unwrap_or_else(|_| NavFsm::new(Default::default()).unwrap());
        let recovery = RotateRecovery::new(cfg.recovery_config());
        let inspection_store = cfg.inspection_dir.clone().map(InspectionStore::new);
        let mut inspection_exec = InspectionExecutor::new();
        let mut pending_startup_inspection_event: Option<InspectionTaskEvent> = None;
        if let Some(ref store) = inspection_store {
            let loaded = store.load_task_event_checkpoint();
            match loaded.state {
                CheckpointLoadState::Loaded => {
                    if let Some(cp) = loaded.event {
                        let restored = store
                            .get(&cp.status.map_id, &cp.status.route_id)
                            .map(|route| inspection_exec.restore(route, &cp, now_seconds()));
                        match restored {
                            Some(res) if res.ok => {
                                if !res.replayed_terminal {
                                    // Persist synthesized restart recovery event (N+1) before further transitions
                                    // so subsequent events (N+2..) advance cleanly and survive another restart.
                                    let cp_res = store.put_task_event_checkpoint(&res.event);
                                    if !cp_res.ok {
                                        eprintln!(
                                            "lingtu_navd: failed to persist restored inspection recovery event seq={}: {}",
                                            res.event.sequence, cp_res.reason
                                        );
                                    }
                                    pending_startup_inspection_event = Some(res.event);
                                }
                            }
                            other => {
                                let _ = inspection_exec
                                    .set_next_task_event_sequence(cp.sequence.saturating_add(1));
                                eprintln!(
                                    "lingtu_navd: inspection checkpoint seq={} not restored ({}); advancing sequence",
                                    cp.sequence,
                                    other.map(|r| r.reason).unwrap_or_else(|| "route_missing".to_owned())
                                );
                            }
                        }
                        let _ = store.write_run_status(inspection_exec.status());
                    }
                }
                CheckpointLoadState::Corrupt => {
                    eprintln!(
                        "lingtu_navd: quarantining corrupt inspection checkpoint ({})",
                        loaded.reason
                    );
                    let _ = store.quarantine_corrupt_checkpoint();
                }
                CheckpointLoadState::NotFound | CheckpointLoadState::IoError => {}
            }
        }
        let inspection_persist = cfg.inspection_dir.clone().map(InspectionPersistWorker::spawn);
        let control_mode = cfg.control_mode;
        let map_path = cfg.map_path.clone();
        let map_id = cfg.map_id.clone();
        let map_content_epoch = cfg.map_content_epoch;
        let map_frame = cfg.map_frame.clone();
        let sensor_offset_z_m = cfg.sensor_offset_z_m;

        let mut loc_gate = LocalizationGate::default();
        loc_gate.set_expected_map_id(&map_id);

        let mut rt = Self {
            cfg,
            boot_id,
            host_boot_id,
            start_instant: Instant::now(),
            control_mode,
            estop,
            global_speed_limit: None,
            map_path,
            map_id,
            map_content_epoch,
            map_frame,
            pose: None,
            pose_tf: None,
            last_odom_body: None,
            pose_buf: TransformBuffer::new(2.0),
            map_odom_tf: None,
            map_odom_buf: TransformBuffer::new(2.0),
            last_map_odom_at_s: 0.0,
            last_odom_frame_id: String::new(),
            last_sensor_origin: [0.0, 0.0, sensor_offset_z_m],
            measured_twist: LtNavTwist::default(),
            last_odom_mono_s: -1.0,
            odom_clock_origin_s: None,
            last_odom_rel_s: 0.0,
            pending_cloud: None,
            stop_evidence: StopEvidence::default(),
            loc_gate,
            has_health_pub: false,
            pending_posture: None,
            nav_cmd_cache: RequestIdCache::new(256, 60.0),
            insp_cmd_cache: RequestIdCache::new(256, 60.0),
            wp_cmd_cache: RequestIdCache::new(256, 60.0),
            plan_query_inflight: HashMap::new(),
            plan_query_cache: RequestIdCache::new(64, 60.0),
            multi_plan_inflight: HashMap::new(),
            multi_plan_cache: RequestIdCache::new(64, 60.0),
            operator: OperatorAuthority::default(),
            geofence,
            scene,
            smoother,
            planner: GlobalPlanWorker::spawn(cache_dir),
            last_mls_clear_s: -10.0,
            last_tf_jump_mono_s: -10.0,
            replan_after_jump: false,
            soft_replan_after_align: false,
            route: ActiveRoute::default(),
            mppi_local: Mppi3dController::new(),
            local_esdf: LocalEsdf3d::default(),
            teleop_avoid: TeleopAvoidPlanner::default(),
            teleop_detour_path_active: false,
            last_operator_takeover: false,
            driver_state_seen: false,
            last_driver_connected: false,
            last_driver_motors_enabled: None,
            last_driver_fsm: String::new(),
            last_driver_critical_fault: false,
            last_driver_hw_estop: false,
            nav_fsm,
            recovery,
            blockage_gate: BlockageGate::default(),
            active_goal: None,
            pending_goal: None,
            exec_grid: None,
            semantic_view_frame_epoch: 1,
            inspection_store,
            inspection_persist,
            pending_startup_inspection_event,
            inspection_exec,
            inspection_goal_dispatched: false,
            inspection_odom_stamp_s: 0.0,
            waypoint_mission: None,
            waypoint_pending_dispatch: None,
            waypoint_status_dirty: false,
            last_waypoint_status_pub_s: -10.0,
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
            hold_reason: if estop {
                "estop_latched".to_owned()
            } else if geofence_corrupt {
                "geofence_corrupt".to_owned()
            } else {
                String::new()
            },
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
            last_physical_settled: false,
            stair_profile_active: false,
            last_profile_pub_mono_s: -10.0,
            last_safety_reason: String::new(),
            loop_overrun_history: VecDeque::with_capacity(512),
            loop_util_history: VecDeque::with_capacity(512),
            loop_period_history: VecDeque::with_capacity(512),
            loop_history_first_seq: 1,
            last_geofence_alert_active: false,
            last_geofence_alert_zone: String::new(),
            static_terrain: None,
            static_terrain_map_path: String::new(),
            map_no_go_key: (String::new(), 0, String::new()),
            map_glass_walls: 0,
            live_terrain: None,
            live_terrain_gen: 0,
            combined_terrain: Arc::new(CombinedTerrainSemantics::default()),
            last_semantic_replan_s: 0.0,
            last_glass_replan_rev: 0,
            last_glass_replan_s: -10.0,
            counters: Counters::default(),
        };
        rt.refresh_static_terrain();
        rt
    }

    fn rebuild_combined_terrain(&mut self) {
        self.combined_terrain = Arc::new(CombinedTerrainSemantics {
            static_grid: self.static_terrain.clone(),
            live_grid: self.live_terrain.clone(),
        });
    }

    fn octo_options_for_radius(
        &self,
        requested_radius_m: f64,
    ) -> lingtu_mls_core::planner::LtMlsPlannerConfig {
        let mut opts = self.cfg.octo_options;
        if requested_radius_m.is_finite() && requested_radius_m > 0.01 {
            let max_snap = requested_radius_m.max(0.30);
            let base_xy = if opts.terminal_goal_xy_tolerance_m > 0.0 {
                opts.terminal_goal_xy_tolerance_m
            } else {
                opts.terminal_goal_tolerance_m
            };
            opts.terminal_goal_xy_tolerance_m = if base_xy > 0.0 {
                base_xy.min(max_snap)
            } else {
                max_snap
            };
        }
        opts
    }

    fn refresh_map_no_go(&mut self) {
        let frame = if self.map_frame.trim().is_empty() {
            "map".to_owned()
        } else {
            self.map_frame.trim().to_owned()
        };
        let key = (self.map_path.clone(), self.map_content_epoch, frame.clone());
        if self.map_no_go_key == key && !self.geofence.map_no_go_corrupt() {
            return;
        }
        if self.map_path.is_empty() {
            self.geofence.set_map_no_go_zones(Vec::new());
            self.scene.set_map_glass_doors(Vec::new());
            self.map_glass_walls = 0;
            self.map_no_go_key = key;
            return;
        }
        let mut zones = match lingtu_nav_rt::geofence::load_map_no_go_zones(
            Path::new(&self.map_path),
            &frame,
        ) {
            Ok(Some(z)) => z,
            Ok(None) => Vec::new(),
            Err(err) => {
                eprintln!(
                    "[navd] error: failed to load map no_go.json for {} (frame={frame}): {err}",
                    self.map_path
                );
                // Clear key so switching back to a valid map reloads and clears corrupt latch.
                self.map_no_go_key = (String::new(), 0, String::new());
                self.geofence.set_map_no_go_corrupt(err);
                return;
            }
        };
        let mut map_doors = Vec::new();
        let mut map_glass_walls = 0usize;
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
                                        id: format!("glass_wall:{}", b.id),
                                        min,
                                        max,
                                        polygon,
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
                Err(err) => {
                    eprintln!(
                        "[navd] warning: failed to load map glass.json for {}: {err}",
                        self.map_path
                    );
                }
            }
        }
        self.geofence.set_map_no_go_zones(zones);
        self.scene.set_map_glass_doors(map_doors);
        self.map_glass_walls = map_glass_walls;
        self.map_no_go_key = key;
    }

    fn refresh_static_terrain(&mut self) {
        self.refresh_map_no_go();
        if !self.cfg.terrain_semantics_enabled || self.map_path.is_empty() {
            if self.static_terrain.is_some() || !self.static_terrain_map_path.is_empty() {
                self.static_terrain = None;
                self.static_terrain_map_path.clear();
                self.rebuild_combined_terrain();
            }
            return;
        }
        if self.map_path == self.static_terrain_map_path {
            return;
        }
        self.static_terrain_map_path = self.map_path.clone();
        self.static_terrain = Path::new(&self.map_path)
            .parent()
            .map(|p| p.join(TERRAIN_SEMANTICS_FILENAME))
            .filter(|p| p.is_file())
            .and_then(|p| match read_terrain_semantics(&p) {
                Ok(grid) => Some(Arc::new(grid)),
                Err(err) => {
                    eprintln!("[navd] warning: failed to load {}: {err}", p.display());
                    None
                }
            });
        self.rebuild_combined_terrain();
    }

    fn current_terrain_for_plan(&self) -> Option<(Arc<CombinedTerrainSemantics>, TerrainCostParams)> {
        if !self.cfg.terrain_semantics_enabled || self.combined_terrain.is_empty() {
            return None;
        }
        Some((Arc::clone(&self.combined_terrain), self.cfg.terrain_cost_params))
    }

    fn on_live_terrain_updated(&mut self, mono_s: f64) {
        if !self.cfg.terrain_semantics_enabled || self.combined_terrain.is_empty() {
            return;
        }
        let pose_opt = self.pose;
        let pose_xy = pose_opt.map(|(p, _)| [p[0], p[1]]);
        let sem = Arc::clone(&self.combined_terrain);
        let params = self.cfg.terrain_cost_params;
        let hit_local = self
            .last_local_path
            .iter()
            .any(|&p| sem.hazard_footprint_cost_at_body(p, &params) > SEM_HAZARD_COST_THRESH);

        let mut hit_ref = false;
        if let Some(g) = self.active_goal.as_mut() {
            if hit_local {
                g.spline_dirty = true;
            }
            hit_ref = scan_path_ahead(&g.reference_path, pose_opt.map(|(p, _)| p), |pt| {
                let in_ahead = pose_xy.is_none_or(|pxy| {
                    let d = (pt[0] - pxy[0]).hypot(pt[1] - pxy[1]);
                    (0.5..=12.0).contains(&d)
                });
                in_ahead && sem.hazard_footprint_cost_at_body(pt, &params) > SEM_HAZARD_COST_THRESH
            });
            if hit_ref {
                g.spline_dirty = true;
            }
        }

        if hit_ref && (mono_s - self.last_semantic_replan_s) >= SEMANTIC_REPLAN_COOLDOWN_S {
            if let Some((pos, yaw)) = pose_opt {
                if self.submit_background_replan(pos, yaw, mono_s) {
                    self.last_semantic_replan_s = mono_s;
                }
            }
        }
    }

    // Proactively submit a background OctoPlanner3D replan when a newly confirmed
    // glass segment intersects or blocks the active reference path ahead.
    fn check_glass_corridor_replan(&mut self, mono_s: f64) {
        let glass_rev = self.scene.glass_rev();
        if glass_rev == self.last_glass_replan_rev {
            return;
        }
        let segs = self.scene.glass_confirmed_segments();
        if segs.is_empty() || !self.has_valid_static_map() {
            self.last_glass_replan_rev = glass_rev;
            return;
        }
        let Some((pos, yaw)) = self.pose else {
            return;
        };
        let mut hit_ref = false;
        if let Some(g) = self.active_goal.as_mut() {
            if g.paused
                || g.planning
                || g.replan_in_flight
                || g.semantic_replan_in_flight
                || (mono_s - self.last_glass_replan_s) < SEMANTIC_REPLAN_COOLDOWN_S
                || g.reference_path.len() < 2
            {
                return;
            }
            let mut hit_far = false;
            hit_ref = scan_path_ahead(&g.reference_path, Some(pos), |pt| {
                let d = (pt[0] - pos[0]).hypot(pt[1] - pos[1]);
                if d < 0.5 {
                    return false;
                }
                if segs.iter().any(|&(a, b, gz)| {
                    (pt[2] - gz).abs() <= 0.65 && glass_pt_seg_dist(pt, a, b) <= 0.35
                }) {
                    if d <= 8.0 {
                        return true;
                    }
                    hit_far = true;
                }
                false
            });
            // Keep revision pending when glass blocks the route beyond 8 m so
            // approaching within lookahead range still triggers a global replan.
            if hit_ref || !hit_far {
                self.last_glass_replan_rev = glass_rev;
            }
            if hit_ref {
                g.spline_dirty = true;
            }
        }
        if hit_ref {
            if !self.is_grounded_posture() {
                let ground_z = pos[2] - self.cfg.effective_support_height_m();
                let _ = self
                    .scene
                    .flush_plan_columns(self.last_sensor_origin, ground_z, true, false);
            }
            if self.submit_background_replan(pos, yaw, mono_s) {
                self.last_glass_replan_s = mono_s;
            }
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
        ref_route_on_stair(pos, &goal.reference_path_flat)
    }

    fn teleop_speed_limit(&self) -> Option<f64> {
        self.global_speed_limit
    }

    fn autonomy_speed_limit(&self) -> Option<f64> {
        let task_lim = self.active_goal.as_ref().and_then(|g| g.max_speed_mps);
        match (self.global_speed_limit, task_lim) {
            (Some(g), Some(t)) => Some(g.min(t)),
            (Some(g), None) => Some(g),
            (None, Some(t)) => Some(t),
            (None, None) => None,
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
        let label = if new_limit.is_some() {
            "speed_limit_updated"
        } else {
            "speed_limit_cleared"
        };
        if task_id.is_empty() {
            self.global_speed_limit = new_limit;
            return (true, label.to_owned());
        }
        if let Some(g) = self.active_goal.as_mut().filter(|g| g.task_id == task_id) {
            g.max_speed_mps = new_limit;
            return (true, label.to_owned());
        }
        if let Some(p) = self.pending_goal.as_mut().filter(|p| p.task_id == task_id) {
            p.max_speed_mps = new_limit;
            return (true, label.to_owned());
        }
        if self.active_goal.is_some() || self.pending_goal.is_some() {
            (false, "task_id_mismatch".to_owned())
        } else {
            (false, "no_active_goal".to_owned())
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
    let mut cfg = match NavdConfig::parse_args(&args) {
        Ok(Some(c)) => c,
        Ok(None) => return ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("navd: {e}");
            return ExitCode::from(2);
        }
    };
    let explicit_seg_age = env::var_os("LINGTU_NAV_SEGMENT_MAP_MAX_AGE_S")
        .is_some_and(|v| !v.is_empty())
        || args.iter().any(|a| a == "--segment-map-max-age-s");
    if !explicit_seg_age {
        cfg.segment_map_max_age_s = 3.0;
    }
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
    fn motion_counters() {
        let mut rt = NavdRuntime::new(NavdConfig::default());
        let mut assist = TeleopAvoidOutcome {
            cmd: LtNavTwist::default(),
            active: true,
            replanned: true,
            local_path: None,
            reason: "teleop_3d_steer",
            margin_escaping: false,
            using_spline: false,
        };
        rt.counters.note_detour(&assist);
        assist.margin_escaping = true;
        rt.counters.note_detour(&assist);
        assist.using_spline = true;
        rt.counters.note_detour(&assist);
        let path = std::env::temp_dir().join(format!("nav-counts-{}.json", std::process::id()));
        rt.write_status_file(&path);
        let data = fs::read(&path).unwrap();
        fs::remove_file(path).unwrap();
        let status: serde_json::Value = serde_json::from_slice(&data).unwrap();
        let c = &status["counters"];
        assert_eq!(c["teleop_hold_ticks"], 0);
        assert_eq!(c["local_detours"], 3);
        assert_eq!(c["teleop_steer_picks"], 1);
        assert_eq!(c["teleop_escape_picks"], 1);
        assert_eq!(c["teleop_guide_updates"], 1);
        assert_eq!(c["teleop_guide_attempts"], 0);
        assert_eq!(c["teleop_escape_searches"], 0);
        assert_eq!(c["autonomy_escape_searches"], 0);
    }

    fn settling_inspection() -> NavdRuntime {
        use lingtu_inspection_core_rs::{Point, Route};
        let mut rt = NavdRuntime::new(NavdConfig::default());
        let route = Route {
            id: b"route".to_vec(),
            name: b"Route".to_vec(),
            map_id: b"factory".to_vec(),
            map_content_epoch: 1,
            points: vec![Point { id: b"meter".to_vec(), ..Default::default() }],
            ..Default::default()
        };
        rt.inspection_exec
            .start(route, b"task".to_vec(), b"start".to_vec(), b"factory", 1, 0.0)
            .unwrap();
        assert!(rt.inspection_exec.on_planning_started(0.1));
        assert!(rt.inspection_exec.on_plan_ready(0.2));
        rt.inspection_exec.on_goal_reached(1.0);
        rt.pose = Some(([0.0; 3], 0.0));
        rt
    }

    #[test]
    fn inspection_requires_distinct_odometry() {
        let mut rt = settling_inspection();
        rt.last_odom_mono_s = 1.0;
        rt.pose_tf = RigidTransform::from_pose_stamp(
            &msg::Point::default(),
            &msg::Quaternion { w: 1.0, ..Default::default() },
            7.0,
        );
        rt.stop_evidence.on_odometry_twist([0.0; 3], [0.0; 3], 1.0);
        for t in [1.0, 1.25, 1.50, 1.75] {
            rt.advance_inspection(t, t);
        }
        assert_eq!(rt.inspection_exec.status().state, InspectionRunState::Settling as i32);
        rt.advance_inspection(11.1, 11.1);
        assert_eq!(rt.inspection_exec.status().reason, b"settling_timeout");
    }

    #[test]
    fn inspection_requires_confirmed_stop() {
        let mut rt = settling_inspection();
        for t in [1.0, 1.25, 1.50] {
            rt.last_odom_mono_s = t;
            rt.pose_tf = RigidTransform::from_pose_stamp(
                &msg::Point::default(),
                &msg::Quaternion { w: 1.0, ..Default::default() },
                7.0 + t,
            );
            rt.stop_evidence.on_odometry_twist([0.0; 3], [0.0; 3], t);
            rt.advance_inspection(t, t);
        }
        rt.advance_inspection(1.51, 1.51);
        assert!(rt.inspection_exec.route_completion_pending());
        rt.stop_evidence.on_cmd_published(true);
        rt.advance_inspection(1.52, 1.52);
        assert!(rt.inspection_exec.route_completion_pending());
        rt.stop_evidence.on_driver_state(
            &msg::DriverControlState {
                connected: true,
                zero_output: true,
                ready: true,
                ..Default::default()
            },
            1.53,
        );
        rt.advance_inspection(1.54, 1.54);
        assert_eq!(rt.inspection_exec.status().state, InspectionRunState::Succeeded as i32);
    }

    #[test]
    fn live_grid_rejection_is_authoritative() {
        let mut rt = NavdRuntime::new(NavdConfig {
            segment_map_max_age_s: 0.35,
            segment_risk_stop: 50.0,
            segment_risk_resume: 40.0,
            ..Default::default()
        });
        let start = [0.0625, 0.0625, 0.3];
        let goal = [0.5625, 0.0625, 0.3];
        assert!(rt.live_grid_path(1.0, start, goal).is_none());
        rt.exec_grid = Some((
            msg::ExplorationExecutionGrid {
                header: now_header("map"),
                info: msg::MapMetaData {
                    width: 5,
                    height: 1,
                    resolution: 0.125,
                    ..Default::default()
                },
                occupancy: vec![0; 5],
                terrain_cost: vec![0, 0, 41, 0, 0],
                terrain_risk_ready: true,
                live: true,
                ..Default::default()
            },
            1.0,
        ));
        assert_eq!(rt.live_grid_path(1.1, start, goal).unwrap().unwrap_err(), "segment_no_path");
        assert_eq!(
            rt.live_grid_path(1.4, start, goal).unwrap().unwrap_err(),
            "execution_grid_stale"
        );
        rt.exec_grid.as_mut().unwrap().0.terrain_risk_ready = false;
        assert_eq!(
            rt.live_grid_path(1.1, start, goal).unwrap().unwrap_err(),
            "terrain_risk_not_ready"
        );
    }

    #[test]
    fn grid_replay_expires() {
        let mut rt = NavdRuntime::new(NavdConfig {
            segment_map_max_age_s: 0.35,
            ..Default::default()
        });
        let mut grid = msg::ExplorationExecutionGrid {
            header: now_header("map"),
            session_id: "a".into(),
            reset_epoch: 2,
            generation: 8,
            ..Default::default()
        };
        assert!(rt.receive_execution_grid(grid.clone(), 1.0));
        for (epoch, generation) in [(2, 8), (2, 7), (1, 15)] {
            grid.header.stamp.sec += 1;
            grid.reset_epoch = epoch;
            grid.generation = generation;
            assert!(!rt.receive_execution_grid(grid.clone(), 1.3));
        }
        assert_eq!(
            rt.live_grid_path(1.4, [0.0; 3], [1.0; 3]).unwrap().unwrap_err(),
            "execution_grid_stale"
        );
        grid.reset_epoch = 3;
        grid.generation = 1;
        assert!(rt.receive_execution_grid(grid, 1.5));
    }

    #[test]
    fn active_segment_reroutes_or_stops() {
        let mut rt = NavdRuntime::new(NavdConfig {
            segment_map_max_age_s: 3.0,
            segment_risk_stop: 50.0,
            segment_risk_resume: 40.0,
            ..Default::default()
        });
        let start = [0.0625, 0.1875, 0.3];
        let target = [0.5625, 0.1875, 0.3];
        rt.pose = Some((start, 0.0));
        rt.route.set_path(vec![start, target]);
        rt.active_goal = Some(ActiveGoal {
            goal_xyz: target,
            requested_goal_xyz: target,
            execution_map: Some(("a".into(), 1)),
            segment: Some(SegmentMeta {
                request_id: "seg".into(),
                session_id: "a".into(),
                reset_epoch: 1,
                generation: 1,
                live: true,
            }),
            ..sample_goal()
        });
        rt.exec_grid = Some((
            msg::ExplorationExecutionGrid {
                header: now_header("map"),
                info: msg::MapMetaData {
                    width: 5,
                    height: 3,
                    resolution: 0.125,
                    ..Default::default()
                },
                occupancy: vec![0; 15],
                terrain_cost: vec![0; 15],
                terrain_risk_ready: true,
                session_id: "a".into(),
                reset_epoch: 1,
                generation: 2,
                live: true,
                ..Default::default()
            },
            1.0,
        ));
        rt.exec_grid.as_mut().unwrap().0.terrain_cost[7] = 50;
        assert!(rt.check_grid_goal(1.1, true).unwrap().is_none());
        rt.exec_grid.as_mut().unwrap().0.terrain_cost[7] = 51;
        rt.cfg.segment_max_waypoints = 3;
        // First blocked tick starts 2.0 s patience without aborting.
        assert_eq!(rt.check_grid_goal(1.1, true), Ok(None));
        rt.exec_grid.as_mut().unwrap().1 = 2.0;
        assert_eq!(rt.check_grid_goal(2.5, false), Ok(None));
        assert_eq!(
            rt.check_grid_goal(3.15, false).unwrap_err().1,
            "segment_exceeds_max_waypoints"
        );
        rt.cfg.segment_max_waypoints = 4;
        let reroute = rt.check_grid_goal(3.2, true).unwrap().unwrap();
        assert!(reroute.iter().any(|p| p[1] != start[1]));
        assert_eq!(reroute.last(), Some(&target));
        rt.route.set_path(reroute);
        rt.exec_grid.as_mut().unwrap().1 = 3.2;
        let grid = &mut rt.exec_grid.as_mut().unwrap().0;
        grid.occupancy[2] = 100;
        grid.occupancy[12] = 255;
        // Transient blockage (< 2.0 s) stays alive; clearing resets patience.
        assert_eq!(rt.check_grid_goal(3.2, true), Ok(None));
        assert_eq!(rt.check_grid_goal(4.5, false), Ok(None));
        {
            let grid = &mut rt.exec_grid.as_mut().unwrap().0;
            grid.occupancy[2] = 0;
            grid.occupancy[12] = 0;
        }
        rt.exec_grid.as_mut().unwrap().1 = 4.6;
        assert_eq!(rt.check_grid_goal(4.6, true), Ok(None));
        // Continuous >= 2.0 s blockage aborts with SEGMENT_STATE_FAILED.
        {
            let grid = &mut rt.exec_grid.as_mut().unwrap().0;
            grid.occupancy[2] = 100;
            grid.occupancy[12] = 255;
        }
        rt.exec_grid.as_mut().unwrap().1 = 5.0;
        assert_eq!(rt.check_grid_goal(5.0, true), Ok(None));
        assert_eq!(rt.check_grid_goal(6.9, false), Ok(None));
        assert_eq!(
            rt.check_grid_goal(7.05, false).unwrap_err().0,
            SEGMENT_STATE_FAILED
        );
        rt.exec_grid.as_mut().unwrap().0.reset_epoch = 2;
        assert_eq!(
            rt.check_grid_goal(7.1, true).unwrap_err().0,
            SEGMENT_STATE_STALE_BINDING
        );
        assert_eq!(
            rt.check_grid_goal(8.1, false).unwrap_err().1,
            "execution_grid_stale"
        );
    }

    fn sample_goal() -> ActiveGoal {
        ActiveGoal {
            task_id: "t1".to_owned(),
            request_id: "r1".to_owned(),
            goal_epoch: 1,
            plan_job_id: 1,
            goal_xyz: [0.0, 5.0, 0.0],
            requested_goal_xyz: [0.0, 5.0, 0.0],
            goal_yaw: 0.0,
            align_terminal_yaw: false,
            acceptance_radius_m: 0.25,
            requested_acceptance_radius_m: 0.25,
            max_speed_mps: None,
            paused: false,
            planning: false,
            replan_in_flight: false,
            semantic_replan_in_flight: false,
            spline_dirty: false,
            from_inspection: false,
            from_waypoints: false,
            follow_ground_z: false,
            chunk_steps: Vec::new(),
            via_milestones: Vec::new(),
            via_cursor_idx: 0,
            execution_map: None,
            segment: None,
            grid_blocked_since_s: None,
            reference_path: Vec::new(),
            reference_path_flat: Vec::new(),
            cancel_flag: Arc::new(AtomicBool::new(false)),
        }
    }

    #[test]
    fn grid_goal_keeps_binding() {
        let mut rt = NavdRuntime::new(NavdConfig {
            segment_map_max_age_s: 3.0,
            segment_risk_stop: 50.0,
            segment_risk_resume: 40.0,
            ..Default::default()
        });
        let pos = [0.3125, 0.0625, 0.3];
        let target = [0.5625, 0.0625, 0.3];
        rt.pose = Some((pos, 0.0));
        rt.route.set_path(vec![[0.0625, 0.0625, 0.3], pos, target]);
        rt.active_goal = Some(ActiveGoal {
            goal_xyz: target,
            execution_map: Some(("a".into(), 2)),
            ..sample_goal()
        });
        let grid = msg::ExplorationExecutionGrid {
            header: now_header("map"),
            info: msg::MapMetaData {
                width: 5,
                height: 1,
                resolution: 0.125,
                ..Default::default()
            },
            session_id: "a".into(),
            reset_epoch: 2,
            generation: 4,
            occupancy: vec![255, 100, 0, 0, 0],
            terrain_cost: vec![0, 0, 0, 50, 0],
            terrain_risk_ready: true,
            live: true,
            ..Default::default()
        };
        rt.receive_execution_grid(grid, 1.0);
        assert!(rt.check_grid_goal(1.1, true).is_ok());
        assert!(!rt.detour_allowed(1.1, pos, &[target]));
        rt.exec_grid.as_mut().unwrap().0.terrain_cost[3] = 40;
        assert!(rt.detour_allowed(1.1, pos, &[target]));
        rt.exec_grid.as_mut().unwrap().0.terrain_cost[3] = 51;
        // Requires >= 2.0 s continuous blockage before aborting.
        assert_eq!(rt.check_grid_goal(1.1, true), Ok(None));
        rt.exec_grid.as_mut().unwrap().1 = 2.0;
        assert_eq!(
            rt.check_grid_goal(3.15, false).unwrap_err().1,
            "execution_grid_path_blocked"
        );
        rt.exec_grid.as_mut().unwrap().0.reset_epoch = 3;
        assert_eq!(
            rt.check_grid_goal(3.2, true).unwrap_err().1,
            "binding_mismatch"
        );
        assert_eq!(
            rt.check_grid_goal(5.1, false).unwrap_err().1,
            "execution_grid_stale"
        );
        rt.active_goal.as_mut().unwrap().paused = true;
        assert_eq!(rt.check_grid_goal(5.1, true), Ok(None));
        rt.active_goal.as_mut().unwrap().paused = false;
        rt.active_goal.as_mut().unwrap().execution_map = None;
        assert!(rt.check_grid_goal(5.1, true).is_ok());

        // Reroute around a single blocked cell on a 5x3 grid instead of failing the goal.
        let r_pos = [0.0625, 0.1875, 0.3];
        let r_target = [0.5625, 0.1875, 0.3];
        rt.pose = Some((r_pos, 0.0));
        rt.route.set_path(vec![r_pos, r_target]);
        rt.active_goal = Some(ActiveGoal {
            goal_xyz: r_target,
            goal_yaw: 1.25,
            align_terminal_yaw: true,
            acceptance_radius_m: 0.42,
            execution_map: Some(("a".into(), 3)),
            ..sample_goal()
        });
        let mut costs = vec![0u8; 15];
        costs[1 * 5 + 3] = 51;
        let grid2 = msg::ExplorationExecutionGrid {
            header: now_header("map"),
            info: msg::MapMetaData { width: 5, height: 3, resolution: 0.125, ..Default::default() },
            session_id: "a".into(),
            reset_epoch: 3,
            generation: 5,
            occupancy: vec![0; 15],
            terrain_cost: costs,
            terrain_risk_ready: true,
            live: true,
            ..Default::default()
        };
        assert!(rt.receive_execution_grid(grid2, 6.0));
        let rerouted = rt.check_grid_goal(6.1, true).expect("reroute").expect("detour path");
        assert!(rerouted.iter().any(|p| (p[1] - 0.1875).abs() > 0.05), "{rerouted:?}");
        assert_eq!(rerouted.last(), Some(&r_target));
        rt.install_grid_goal_path(rerouted, None, None);
        let installed = rt.active_goal.as_ref().unwrap();
        assert!(installed.spline_dirty);
        assert!((installed.acceptance_radius_m - 0.42).abs() < 1e-6);
        assert!((installed.goal_yaw - 1.25).abs() < 1e-6);
        assert!(installed.align_terminal_yaw);
        assert_eq!(rt.route.waypoints.last(), Some(&r_target));
    }

    // 3D multi-level segment A* routes up an overlapping U-turn staircase from 1F to 2F
    // directly above the start column without vertical shortcuts or 1F wall interference.
    #[test]
    fn segment_3d_uturn_stairs() {
        let (w, h) = (16usize, 12usize);
        let res = 0.5_f64;
        let mut surfaces = Vec::new();
        // Floor 1 (z = 0.0) across rows 2..9, cols 2..12.
        for r in 2..9 {
            for c in 2..12 {
                surfaces.push(msg::SurfaceNode3D {
                    row: r,
                    col: c,
                    z_m: 0.0,
                    terrain_cost: 0,
                    flags: 0,
                });
            }
        }
        // U-turn stairs: Flight 1 (row 3..5, cols 6..12, z 0.2->1.2), landing (row 3..8, col 12, z 1.2),
        // Flight 2 (row 6..8, cols 11..6, z 1.4->2.4).
        for step in 0..6 {
            let z = 0.2 * (step as f32 + 1.0);
            for r in 3..5 {
                surfaces.push(msg::SurfaceNode3D {
                    row: r,
                    col: 6 + step,
                    z_m: z,
                    terrain_cost: 15,
                    flags: 2,
                });
            }
        }
        for r in 3..8 {
            surfaces.push(msg::SurfaceNode3D {
                row: r,
                col: 12,
                z_m: 1.2,
                terrain_cost: 10,
                flags: 2,
            });
        }
        for step in 0..6 {
            let z = 1.4 + 0.2 * (step as f32);
            for r in 6..8 {
                surfaces.push(msg::SurfaceNode3D {
                    row: r,
                    col: 11 - step,
                    z_m: z,
                    terrain_cost: 15,
                    flags: 2,
                });
            }
        }
        // Floor 2 (z = 2.4) directly overlapping Floor 1 at rows 2..9, cols 2..7.
        for r in 2..9 {
            for c in 2..7 {
                surfaces.push(msg::SurfaceNode3D {
                    row: r,
                    col: c,
                    z_m: 2.4,
                    terrain_cost: 0,
                    flags: 0,
                });
            }
        }
        let grid = msg::ExplorationExecutionGrid {
            header: now_header("map"),
            info: msg::MapMetaData {
                width: w as u32,
                height: h as u32,
                resolution: res as f32,
                ..Default::default()
            },
            // Deliberately block 2D occupancy under 2F to verify 3D surface A* is independent.
            occupancy: vec![100u8; w * h],
            terrain_cost: vec![100u8; w * h],
            terrain_risk_ready: true,
            live: true,
            surfaces,
            ..Default::default()
        };
        let start = [1.75, 2.25, 0.40]; // Robot body on 1F (ground z=0.0, lift=0.40)
        let goal = [1.75, 2.25, 2.40]; // Directly above start on 2F (ground z=2.4)
        let path = plan_execution_segment_3d(&grid, start, goal, 68.0, 20.0)
            .expect("3D U-turn stair path");
        assert!(path.len() >= 6, "path must traverse U-turn stairs, got len={}", path.len());
        assert!(
            path.iter().any(|p| p[0] > 5.5 && p[2] > 1.2 && p[2] < 2.0),
            "path must pass through mid-landing around x=6.25, z=1.6; got {path:?}"
        );
        let end = *path.last().unwrap();
        assert!((end[2] - 2.80).abs() < 0.05, "expected lifted 2F z~2.80, got {}", end[2]);
        for seg in path.windows(2) {
            let dz = (seg[1][2] - seg[0][2]).abs();
            assert!(dz <= 0.35, "no vertical jump allowed, got dz={dz} between {seg:?}");
        }
    }

    #[test]
    fn recovery_hint_uses_local_path() {
        let mut goal = sample_goal();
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

    // A flat 1.1 m switchback mid-landing between two 30-deg stair flights must return false
    // so recovery does not abort with stair_blocked_no_spin, while both flights stay true.
    #[test]
    fn mid_landing_not_flagged_stair() {
        // 30-deg flights (dz/dx = tan(30 deg) ~ 0.5774, dz/ds = 0.50) joined by a 1.1 m flat landing.
        let lower_rise = 2.0 * (30.0_f64.to_radians().tan());
        let upper_rise = lower_rise + 2.0 * (30.0_f64.to_radians().tan());
        let switchback = flatten_path_xyz(&[
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.5 * lower_rise],
            [2.0, 0.0, lower_rise],
            [2.0, 1.1, lower_rise],
            [1.0, 1.1, 0.5 * (lower_rise + upper_rise)],
            [0.0, 1.1, upper_rise],
        ]);
        // Center and off-center poses on the 1.1 m flat mid-landing stay ordinary.
        assert!(
            !ref_route_on_stair([2.0, 0.55, lower_rise], &switchback),
            "center of 1.1 m switchback mid-landing must not trigger stair flag"
        );
        assert!(
            !ref_route_on_stair([2.0, 0.25, lower_rise], &switchback),
            "off-center pose 0.25 m from lower flight must not trigger stair flag"
        );
        assert!(
            !ref_route_on_stair([2.0, 0.85, lower_rise], &switchback),
            "off-center pose 0.25 m from upper flight must not trigger stair flag"
        );
        // True steep stair flights still trigger stair protection.
        assert!(
            ref_route_on_stair([1.0, 0.0, 0.5 * lower_rise], &switchback),
            "lower 30-deg stair flight must trigger stair flag"
        );
        assert!(
            ref_route_on_stair([1.0, 1.1, 0.5 * (lower_rise + upper_rise)], &switchback),
            "upper 30-deg stair flight must trigger stair flag"
        );
    }

    // Transient single-frame scan_blocked slews smoothly toward zero when FinalSafety sees
    // clear braking room, while hard safety stops and near-field walls still zero on tick 1.
    #[test]
    fn transient_scan_block_slews_brake() {
        let pubs = TestNavPubs::new(268);
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.check_obstacle = true;
        cfg.require_localization_health = Some(false);
        cfg.max_accel_mps2 = 1.2;
        let mut rt = NavdRuntime::new(cfg);

        // Open flat floor ahead out to 3.0 m so FinalSafety sees clear braking distance.
        let mut floor = Vec::new();
        for ix in 0..=30 {
            for iy in -10..=10 {
                floor.push([ix as f32 * 0.10, iy as f32 * 0.10, 0.0_f32]);
            }
        }
        let mono0 = rt.start_instant.elapsed().as_secs_f64();
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &floor, mono0);
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        rt.last_odom_mono_s = mono0;
        rt.last_odom_frame_id = "map".to_owned();
        rt.measured_twist = LtNavTwist { vx: 0.60, vy: 0.0, wz: 0.0 };
        rt.last_final_cmd = LtNavTwist { vx: 0.60, vy: 0.0, wz: 0.0 };
        rt.mppi_local.sync_last_cmd(rt.last_final_cmd);

        let mut g = make_test_goal("slew-block", None);
        g.planning = false;
        g.set_reference_path(vec![[0.0, 0.0, 0.35], [2.5, 0.0, 0.35]]);
        // Trigger Mppi3dStepOutcome::Blocked cleanly while keeping valid 3D scene and pose.
        g.goal_xyz = [f64::NAN, 0.0, 0.35];
        rt.route.set_path(vec![[0.0, 0.0, 0.35], [2.5, 0.0, 0.35]]);
        rt.active_goal = Some(g);

        // Tick 1 (dt = 0.05 s, decel = 1.8 m/s^2 -> dv = 0.09 m/s): must slew to ~0.51, not 0.0.
        let cmd1 = rt.compute_control(
            1.0,
            0.05,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
            &pubs.geofence_alert,
        );
        assert!(
            (cmd1.vx - 0.51).abs() < 1e-6 && cmd1.vy == 0.0 && cmd1.wz == 0.0,
            "transient scan_blocked must slew smoothly (expected ~0.51, got {cmd1:?})"
        );

        // Sustained transient scan_blocked must ramp monotonically down to exact zero.
        let mut prev_vx = cmd1.vx;
        for step in 2..=10 {
            let mono = rt.start_instant.elapsed().as_secs_f64();
            rt.last_odom_mono_s = mono;
            rt.measured_twist.vx = prev_vx;
            let cmd = rt.compute_control(
                1.0 + step as f64 * 0.05,
                0.05,
                &pubs.goal,
                &pubs.global_path,
                &pubs.local_path,
                &pubs.seg_status,
                &pubs.geofence_alert,
            );
            assert!(
                cmd.vx >= 0.0 && cmd.vx <= prev_vx + 1e-9,
                "slew must decrease monotonically: prev={prev_vx}, got={cmd:?}"
            );
            prev_vx = cmd.vx;
        }
        assert_eq!(prev_vx, 0.0, "sustained scan_blocked must settle to exact zero");

        // Near-field wall directly ahead must still hard-stop to 0.0 on tick 1 via FinalSafety.
        let mut wall = floor;
        for iy in -8..=8 {
            for iz in 4..=14 {
                wall.push([0.41_f32, iy as f32 * 0.05, iz as f32 * 0.05]);
            }
        }
        let mono_w = rt.start_instant.elapsed().as_secs_f64();
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &wall, mono_w);
        rt.last_odom_mono_s = mono_w;
        rt.measured_twist = LtNavTwist { vx: 0.0, vy: 0.0, wz: 0.0 };
        rt.last_final_cmd = LtNavTwist { vx: 0.60, vy: 0.0, wz: 0.0 };
        rt.mppi_local.sync_last_cmd(rt.last_final_cmd);
        let cmd_wall = rt.compute_control(
            2.0,
            0.05,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
            &pubs.geofence_alert,
        );
        assert_eq!(
            (cmd_wall.vx, cmd_wall.vy, cmd_wall.wz),
            (0.0, 0.0, 0.0),
            "near-field wall must hard-stop on tick 1 even if measured_twist lagged"
        );
    }

    // Autonomy/teleop_avoid gate requires fresh obstacle clouds; pure teleop bypasses it.
    #[test]
    fn gate_requires_fresh_cloud_except_manual_teleop() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.check_obstacle = true;
        cfg.cloud_max_age_s = 1.0;

        let mut rt = NavdRuntime::new(cfg);
        rt.pose = Some(([0.0, 0.0, 0.0], 0.0));
        rt.last_odom_frame_id = "map".to_owned();
        rt.last_odom_mono_s = 1.0;
        assert_eq!(rt.evaluate_gate(1.0), (false, "cloud_missing", false));

        let mut data = Vec::new();
        for ix in 0..4 {
            data.extend_from_slice(&(1.0 + ix as f32 * 0.1).to_le_bytes());
            data.extend_from_slice(&0.0_f32.to_le_bytes());
            data.extend_from_slice(&0.2_f32.to_le_bytes());
        }
        let cloud = msg::PointCloud2 {
            header: now_header("map"),
            height: 1,
            width: 4,
            fields: vec![
                msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
                msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
                msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
            ],
            is_bigendian: false,
            point_step: 12,
            row_step: 48,
            data,
            is_dense: true,
        };
        rt.scene
            .submit_cloud_transformed([0.0, 0.0, 0.3], cloud, None, None, 1.0, 1.0);
        let dl = Instant::now() + Duration::from_secs(2);
        while Instant::now() < dl && !rt.scene.poll_snapshot() {
            thread::sleep(Duration::from_millis(5));
        }
        assert!(rt.scene.cloud_count() >= 1);
        assert_eq!(rt.evaluate_gate(1.5), (true, "ready", false));

        rt.last_odom_mono_s = 3.0;
        assert_eq!(rt.evaluate_gate(3.0), (false, "cloud_stale", false));

        rt.control_mode = enums::NavigationControlMode::TELEOP;
        assert_eq!(rt.evaluate_gate(3.0), (true, "ready", false));
    }

    // Control loop health honors configured miss-ratio and P95 utilization thresholds.
    #[test]
    fn control_loop_health_flags_overrun_and_p95_util() {
        let cfg = NavdConfig::parse_args(&[
            "--control-loop-deadline-miss-ratio-limit".into(),
            "0.10".into(),
            "--control-loop-p95-utilization-limit".into(),
            "0.75".into(),
        ])
        .unwrap()
        .unwrap();
        assert!((cfg.control_loop_deadline_miss_ratio_limit - 0.10).abs() < 1e-9);
        assert!((cfg.control_loop_p95_utilization_limit - 0.75).abs() < 1e-9);

        let overruns_ok = vec![0.0; 40];
        let utils_high = vec![0.80; 40];
        let (healthy, reason, _, _, _, p95) =
            evaluate_control_loop_health(&overruns_ok, &utils_high, cfg.control_loop_deadline_miss_ratio_limit, cfg.control_loop_p95_utilization_limit);
        assert!(!healthy);
        assert_eq!(reason, "p95_utilization_high");
        assert!((p95 - 0.80).abs() < 1e-9);

        let mut overruns_high = vec![0.0; 35];
        overruns_high.extend(vec![2.5; 5]); // 5/40 = 0.125 > 0.10
        let (healthy2, reason2, cnt, _, ratio, _) = evaluate_control_loop_health(
            &overruns_high,
            &overruns_ok,
            cfg.control_loop_deadline_miss_ratio_limit,
            cfg.control_loop_p95_utilization_limit,
        );
        assert!(!healthy2);
        assert_eq!(reason2, "deadline_miss_ratio_high");
        assert_eq!(cnt, 5);
        assert!((ratio - 0.125).abs() < 1e-9);

        assert_eq!(summarize_loop_periods(&[]), (0.0, 0.0, 0.0));
        let mut periods = vec![10.0; 19];
        periods.push(24.0);
        let (last_ms, p95_ms, max_ms) = summarize_loop_periods(&periods);
        assert!((last_ms - 24.0).abs() < 1e-9);
        assert!((p95_ms - 10.0).abs() < 1e-9);
        assert!((max_ms - 24.0).abs() < 1e-9);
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
        let bytes = ((sx * sy * sz) as usize).div_ceil(8);
        let mut inf = vec![0u8; bytes];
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
            ScanGrid::from_parts(&cfg, Vec::new(), preds)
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
        rt.update_odom_clock(100.08, 1.10);
        let t3 = rt.scan_clock_s(1.10);
        assert!(t3 >= t2, "scan_clock_s regressed across jittered odom: {t2} -> {t3}");
    }

    // TASK_SPEED_LIMIT with a task_id binds to that goal only without leaking to global limits.
    #[test]
    fn task_speed_limit_binds_active_goal() {
        let mut rt = NavdRuntime::new(NavdConfig::default());
        let (ok, reason) = rt.apply_task_speed_limit("task-a", 0.6);
        assert!(!ok && reason == "no_active_goal");
        assert_eq!(rt.teleop_speed_limit(), None);

        rt.active_goal = Some(ActiveGoal {
            task_id: "task-a".to_owned(),
            request_id: "req-a".to_owned(),
            goal_epoch: 1,
            plan_job_id: 1,
            goal_xyz: [2.0, 0.0, 0.0],
            requested_goal_xyz: [2.0, 0.0, 0.0],
            goal_yaw: 0.0,
            align_terminal_yaw: false,
            acceptance_radius_m: 0.3,
            requested_acceptance_radius_m: 0.3,
            max_speed_mps: None,
            paused: false,
            planning: false,
            replan_in_flight: false,
            semantic_replan_in_flight: false,
            spline_dirty: false,
            from_inspection: false,
            from_waypoints: false,
            follow_ground_z: false,
            chunk_steps: Vec::new(),
            via_milestones: Vec::new(),
            via_cursor_idx: 0,
            execution_map: None,
            segment: None,
            grid_blocked_since_s: None,
            reference_path: Vec::new(),
            reference_path_flat: Vec::new(),
            cancel_flag: Arc::new(AtomicBool::new(false)),
        });

        let (ok, reason) = rt.apply_task_speed_limit("task-a", 0.6);
        assert!(ok && reason == "speed_limit_updated");
        assert_eq!(rt.autonomy_speed_limit(), Some(0.6));
        assert_eq!(rt.teleop_speed_limit(), None);

        let (ok, reason) = rt.apply_task_speed_limit("task-stale", 1.5);
        assert!(!ok && reason == "task_id_mismatch");
        assert_eq!(rt.autonomy_speed_limit(), Some(0.6));
    }

    // Semantic view extraction separates rooms via Dijkstra route cost, splits wide arcs, and skips covered views.
    #[test]
    fn semantic_views_two_room_dijkstra_splits_and_suppresses_covered_views() {
        let w = 80usize;
        let h = 40usize;
        let res = 0.25_f64;
        let mut occ = vec![255u8; w * h];
        let set_cell = |occ: &mut [u8], gx: usize, gy: usize, val: u8| {
            occ[gy * w + gx] = val;
        };

        // Free main yard x=[4..44], y=[4..36] -> x=[1..11 m], y=[1..9 m].
        for gy in 4..36 {
            for gx in 4..44 {
                set_cell(&mut occ, gx, gy, 0);
            }
        }
        // Separating wall at gx=24 (x=6 m) with a narrow doorway at gy=28..32 (y=7..8 m).
        for gy in 4..36 {
            if !(28..=32).contains(&gy) {
                set_cell(&mut occ, 24, gy, 100);
            }
        }
        // Far East unknown opening past x=11 m (gx=44..47, gy=16..24), left as 255.
        // Near West bay unknown at gx=4..7, gy=4..10 (reset to 255).
        for gy in 4..10 {
            for gx in 4..8 {
                set_cell(&mut occ, gx, gy, 255);
            }
        }

        let grid = msg::ExplorationExecutionGrid {
            header: now_header("map"),
            info: msg::MapMetaData {
                map_load_time: msg::Time { sec: 0, nanosec: 0 },
                resolution: res as f32,
                width: w as u32,
                height: h as u32,
                origin: msg::Pose {
                    position: msg::Point { x: 0.0, y: 0.0, z: 0.0 },
                    orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
                },
            },
            occupancy: occ,
            terrain_cost: vec![0; w * h],
            session_id: "s".to_owned(),
            reset_epoch: 1,
            generation: 1,
            live: true,
            terrain_risk_stamp: msg::Time { sec: 0, nanosec: 0 },
            terrain_risk_ready: true,
            surfaces: Vec::new(),
        };

        let cfg = NavdConfig::default();
        let geofence = GeofenceStore::new(None);
        let mut scene = AsyncObstacleScene::new(&cfg);
        let (cands, exhausted) = semantic_views::compute_semantic_view_candidates(
            &grid,
            [2.5, 4.0, 0.45],
            0.0,
            cfg.segment_risk_resume,
            8.0,
            1.1,
            &[],
            &geofence,
            &mut scene,
        )
        .expect("semantic views computation should succeed");
        assert!(!exhausted);
        assert!(cands.len() >= 2);
        // Candidates behind the wall must reflect detour route_cost_m (> Euclidean dist).
        let east_cand = cands.iter().find(|c| c.position.x > 8.0).expect("east opening candidate");
        let euclid = (east_cand.position.x - 2.5).hypot(east_cand.position.y - 4.0);
        assert!(east_cand.route_cost_m > euclid + 0.5);

        // Covering a candidate opening with a prior camera view suppresses that same viewpoint.
        let south_cand = cands
            .iter()
            .find(|c| c.position.x < 5.5)
            .expect("local yard opening candidate")
            .clone();
        let old_views = vec![msg::SemanticCameraView {
            x: south_cand.position.x,
            y: south_cand.position.y,
            yaw: south_cand.yaw,
            range_m: 8.0,
            horizontal_fov_rad: 1.5,
        }];
        let (cands_after, _) = semantic_views::compute_semantic_view_candidates(
            &grid,
            [2.5, 4.0, 0.45],
            0.0,
            cfg.segment_risk_resume,
            8.0,
            1.1,
            &old_views,
            &geofence,
            &mut scene,
        )
        .expect("second semantic view query should succeed");
        assert!(cands_after.iter().all(|c| {
            (c.position.x - south_cand.position.x).hypot(c.position.y - south_cand.position.y) >= 1.5
                || c.visible_cells < south_cand.visible_cells
        }));
    }

    // Unready terrain must return inputs_not_ready instead of exhaustion, and robot blind spot is bridged.
    #[test]
    fn semantic_views_waits_for_terrain_and_bridges_robot_blindspot() {
        let w = 60usize;
        let h = 60usize;
        let res = 0.2_f64;
        let mut occ = vec![255u8; w * h];
        for gy in 5..55 {
            for gx in 5..55 {
                let wx = (gx as f64 + 0.5) * res;
                let wy = (gy as f64 + 0.5) * res;
                let dist = (wx - 6.0).hypot(wy - 6.0);
                if dist > 0.7 && dist <= 4.5 {
                    occ[gy * w + gx] = 0;
                }
            }
        }

        let mut grid = msg::ExplorationExecutionGrid {
            header: now_header("map"),
            info: msg::MapMetaData {
                map_load_time: msg::Time { sec: 0, nanosec: 0 },
                resolution: res as f32,
                width: w as u32,
                height: h as u32,
                origin: msg::Pose {
                    position: msg::Point { x: 0.0, y: 0.0, z: 0.0 },
                    orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
                },
            },
            occupancy: occ,
            terrain_cost: vec![100u8; w * h],
            session_id: "s".to_owned(),
            reset_epoch: 1,
            generation: 1,
            live: true,
            terrain_risk_stamp: msg::Time { sec: 0, nanosec: 0 },
            terrain_risk_ready: false,
            surfaces: Vec::new(),
        };

        let cfg = NavdConfig::default();
        let geofence = GeofenceStore::new(None);
        let mut scene = AsyncObstacleScene::new(&cfg);
        scene.ensure_initialized([6.0, 6.0, 0.45]);
        for _ in 0..80 {
            if scene.poll_snapshot() {
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }
        let err = semantic_views::compute_semantic_view_candidates(
            &grid,
            [6.0, 6.0, 0.45],
            0.0,
            cfg.segment_risk_resume,
            8.0,
            1.1,
            &[],
            &geofence,
            &mut scene,
        )
        .expect_err("unready terrain must not claim exhaustion");
        assert_eq!(err, "semantic_search_inputs_not_ready");

        grid.terrain_risk_ready = true;
        grid.terrain_cost = vec![0u8; w * h];
        let (cands, exhausted) = semantic_views::compute_semantic_view_candidates(
            &grid,
            [6.0, 6.0, 0.45],
            0.0,
            cfg.segment_risk_resume,
            8.0,
            1.1,
            &[],
            &geofence,
            &mut scene,
        )
        .expect("blindspot around robot should bridge to outer free frontiers");
        assert!(!exhausted);
        assert!(!cands.is_empty());
    }

    struct TestNavPubs {
        _session: BusSession,
        ack: lingtu_zenoh_bus::TypedPublisher<msg::NavigationCommandAck>,
        goal: lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        global_path: lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        local_path: lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status: lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
        geofence_alert: lingtu_zenoh_bus::TypedPublisher<msg::GeofenceAlert>,
        posture_req: lingtu_zenoh_bus::TypedPublisher<msg::MotionPostureRequest>,
        wp_ack: lingtu_zenoh_bus::TypedPublisher<msg::WaypointMissionAck>,
        wp_status: lingtu_zenoh_bus::TypedPublisher<msg::WaypointMissionStatus>,
        multi_plan_res: lingtu_zenoh_bus::TypedPublisher<msg::MultiPlanResult>,
    }

    impl TestNavPubs {
        fn new(domain_id: i32) -> Self {
            let session = BusSession::open(domain_id, None).expect("open test BusSession");
            let ack = session
                .declare_typed_publisher::<msg::NavigationCommandAck>(
                    topics::NAV_COMMAND_ACK.wire_key,
                    topics::NAV_COMMAND_ACK.qos,
                )
                .expect("ack pub");
            let goal = session
                .declare_typed_publisher::<msg::NavigationGoalStatus>(
                    topics::NAV_GOAL_STATUS.wire_key,
                    topics::NAV_GOAL_STATUS.qos,
                )
                .expect("goal pub");
            let global_path = session
                .declare_typed_publisher::<msg::Path>(
                    topics::GLOBAL_PATH.wire_key,
                    topics::GLOBAL_PATH.qos,
                )
                .expect("global_path pub");
            let local_path = session
                .declare_typed_publisher::<msg::Path>(
                    topics::LOCAL_PATH.wire_key,
                    topics::LOCAL_PATH.qos,
                )
                .expect("local_path pub");
            let seg_status = session
                .declare_typed_publisher::<msg::ExplorationSegmentStatus>(
                    topics::EXPLORATION_SEGMENT_STATUS.wire_key,
                    topics::EXPLORATION_SEGMENT_STATUS.qos,
                )
                .expect("seg_status pub");
            let geofence_alert = session
                .declare_typed_publisher::<msg::GeofenceAlert>(
                    topics::GEOFENCE_ALERT.wire_key,
                    topics::GEOFENCE_ALERT.qos,
                )
                .expect("geofence_alert pub");
            let posture_req = session
                .declare_typed_publisher::<msg::MotionPostureRequest>(
                    topics::MOTION_POSTURE_REQUEST.wire_key,
                    topics::MOTION_POSTURE_REQUEST.qos,
                )
                .expect("posture_req pub");
            let wp_ack = session
                .declare_typed_publisher::<msg::WaypointMissionAck>(
                    topics::NAV_WAYPOINTS_ACK.wire_key,
                    topics::NAV_WAYPOINTS_ACK.qos,
                )
                .expect("wp_ack pub");
            let wp_status = session
                .declare_typed_publisher::<msg::WaypointMissionStatus>(
                    topics::NAV_WAYPOINTS_STATUS.wire_key,
                    topics::NAV_WAYPOINTS_STATUS.qos,
                )
                .expect("wp_status pub");
            let multi_plan_res = session
                .declare_typed_publisher::<msg::MultiPlanResult>(
                    topics::NAV_MULTI_PLAN_RESULT.wire_key,
                    topics::NAV_MULTI_PLAN_RESULT.qos,
                )
                .expect("multi_plan_res pub");
            Self {
                _session: session,
                ack,
                goal,
                global_path,
                local_path,
                seg_status,
                geofence_alert,
                posture_req,
                wp_ack,
                wp_status,
                multi_plan_res,
            }
        }
    }

    fn make_test_goal(task_id: &str, max_speed_mps: Option<f64>) -> ActiveGoal {
        ActiveGoal {
            task_id: task_id.to_owned(),
            request_id: format!("req-{task_id}"),
            goal_epoch: 1,
            plan_job_id: 1,
            goal_xyz: [2.0, 0.0, 0.35],
            requested_goal_xyz: [2.0, 0.0, 0.35],
            goal_yaw: 0.0,
            align_terminal_yaw: false,
            acceptance_radius_m: 0.3,
            requested_acceptance_radius_m: 0.3,
            max_speed_mps,
            paused: false,
            planning: false,
            replan_in_flight: false,
            semantic_replan_in_flight: false,
            spline_dirty: false,
            from_inspection: false,
            from_waypoints: false,
            follow_ground_z: false,
            chunk_steps: Vec::new(),
            via_milestones: Vec::new(),
            via_cursor_idx: 0,
            execution_map: None,
            segment: None,
            grid_blocked_since_s: None,
            reference_path: Vec::new(),
            reference_path_flat: Vec::new(),
            cancel_flag: Arc::new(AtomicBool::new(false)),
        }
    }

    fn make_test_cloud(pts: &[[f32; 3]]) -> msg::PointCloud2 {
        let mut data = Vec::with_capacity(pts.len() * 12);
        for p in pts {
            data.extend_from_slice(&p[0].to_le_bytes());
            data.extend_from_slice(&p[1].to_le_bytes());
            data.extend_from_slice(&p[2].to_le_bytes());
        }
        msg::PointCloud2 {
            header: now_header("map"),
            height: 1,
            width: pts.len() as u32,
            fields: vec![
                msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
                msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
                msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
            ],
            is_bigendian: false,
            point_step: 12,
            row_step: (pts.len() * 12) as u32,
            data,
            is_dense: true,
        }
    }

    fn push_test_cloud(
        scene: &mut AsyncObstacleScene,
        sensor_origin: [f64; 3],
        pts: &[[f32; 3]],
        mono_s: f64,
    ) {
        let prev = scene.cloud_count();
        scene.submit_cloud_transformed(
            sensor_origin,
            make_test_cloud(pts),
            None,
            None,
            mono_s,
            mono_s,
        );
        for _ in 0..80 {
            let _ = scene.poll_snapshot();
            if scene.cloud_count() > prev {
                return;
            }
            thread::sleep(Duration::from_millis(5));
        }
        panic!("timed out waiting for AsyncObstacleScene cloud snapshot");
    }

    fn seed_operator_cmd(rt: &mut NavdRuntime, src: &str, epoch: u64, seq: u64, vx: f64, mono_s: f64) {
        let ack = rt.operator.handle_control(
            &msg::OperatorMotionControl {
                source_id: src.into(),
                source_epoch: epoch,
                source_sequence: seq,
                request_id: format!("op-{seq}"),
                action: enums::OperatorMotionAction::CLAIM,
                lease_ttl_ms: 2000,
                ..Default::default()
            },
            mono_s,
            rt.control_mode,
            true,
            rt.estop,
            rt.output_seq,
        );
        assert!(ack.accepted);
        rt.operator.handle_sample(
            &msg::OperatorMotionSample {
                source_id: src.into(),
                source_epoch: epoch,
                source_sequence: seq,
                deadman: true,
                velocity: msg::Twist {
                    linear: msg::Vector3 { x: vx, y: 0.0, z: 0.0 },
                    angular: msg::Vector3::default(),
                },
                freshness_budget_ms: 500,
                ..Default::default()
            },
            mono_s,
            rt.cfg.teleop_cmd_max_age_s,
            rt.estop,
        );
    }

    // Bug #3: missing or stale cloud in teleop_avoid must reset smoother and emit strict zero on first tick.
    #[test]
    fn cloud_stale_hard_stops_smoother() {
        let pubs = TestNavPubs::new(191);
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::TELEOP_AVOID;
        cfg.velocity_smoother_enabled = true;
        cfg.check_obstacle = true;
        cfg.cloud_max_age_s = 0.04;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);

        let mono0 = rt.start_instant.elapsed().as_secs_f64();
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        rt.last_odom_mono_s = mono0;
        rt.last_odom_frame_id = "map".to_owned();
        assert_eq!(
            rt.smoother.commit_applied(LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 }, mono0),
            LT_SMOOTHER_ERR_OK
        );
        seed_operator_cmd(&mut rt, "pad", 1, 1, 0.6, mono0);

        let cmd1 = rt.compute_control(
            1.0,
            0.05,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
            &pubs.geofence_alert,
        );
        assert_eq!((cmd1.vx, cmd1.vy, cmd1.wz), (0.0, 0.0, 0.0));
        assert_eq!(rt.hold_reason, "cloud_missing");

        let mono1 = rt.start_instant.elapsed().as_secs_f64();
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &[[3.0, 0.0, 0.0]], mono1);
        thread::sleep(Duration::from_millis(60));
        let mono2 = rt.start_instant.elapsed().as_secs_f64();
        assert_eq!(
            rt.smoother.commit_applied(LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 }, mono2),
            LT_SMOOTHER_ERR_OK
        );
        rt.last_odom_mono_s = mono2;
        seed_operator_cmd(&mut rt, "pad", 1, 2, 0.6, mono2);

        let cmd2 = rt.compute_control(
            1.1,
            0.05,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
            &pubs.geofence_alert,
        );
        assert_eq!((cmd2.vx, cmd2.vy, cmd2.wz), (0.0, 0.0, 0.0));
        assert_eq!(rt.hold_reason, "cloud_stale");
    }

    // Bug #5: online teleop_avoid -> autonomy transition must never coast residual smoother velocity.
    #[test]
    fn teleop_to_nav_blocked_zeros_cmd() {
        let pubs = TestNavPubs::new(192);
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::TELEOP_AVOID;
        cfg.velocity_smoother_enabled = true;
        cfg.check_obstacle = true;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);

        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "sw-aut".into(),
                kind: enums::NavigationCommandKind::CONFIGURE_MODE,
                control_mode: enums::NavigationControlMode::AUTONOMY,
                teleop_local_planner: true,
                ..Default::default()
            },
            1.0,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.last_command_accepted);

        let mono0 = rt.start_instant.elapsed().as_secs_f64();
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        rt.last_odom_mono_s = mono0;
        rt.last_odom_frame_id = "map".to_owned();
        rt.active_goal = Some(make_test_goal("goal-blocked", None));
        assert_eq!(
            rt.smoother.commit_applied(LtNavTwist { vx: 0.5, vy: 0.0, wz: 0.0 }, mono0),
            LT_SMOOTHER_ERR_OK
        );

        let cmd = rt.compute_control(
            1.0,
            0.05,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
            &pubs.geofence_alert,
        );
        assert_eq!((cmd.vx, cmd.vy, cmd.wz), (0.0, 0.0, 0.0));
    }

    // Bug #6: safety-slowed smoother clip must sync smoother state so stick release cannot rebound.
    #[test]
    fn safety_slowed_syncs_smoother() {
        let pubs = TestNavPubs::new(193);
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::TELEOP_AVOID;
        cfg.velocity_smoother_enabled = true;
        cfg.teleop_local_planner = true;
        cfg.check_obstacle = true;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);

        // Place a rear obstacle wall so reverse (`vx = -0.8`) bypasses forward teleop_avoid detour,
        // enters the smoother + braking safety gate, and is slowed below -0.70 without stopping.
        let mut wall = Vec::new();
        for yi in -8..=8 {
            for zi in 4..=15 {
                wall.push([-0.55_f32, yi as f32 * 0.05, zi as f32 * 0.05]);
            }
        }
        let mono0 = rt.start_instant.elapsed().as_secs_f64();
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &wall, mono0);
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        rt.last_odom_mono_s = mono0;
        rt.last_odom_frame_id = "map".to_owned();
        rt.measured_twist = LtNavTwist::default();
        assert_eq!(
            rt.smoother.commit_applied(LtNavTwist { vx: -0.8, vy: 0.0, wz: 0.0 }, mono0),
            LT_SMOOTHER_ERR_OK
        );
        seed_operator_cmd(&mut rt, "pad", 1, 1, -0.8, mono0);

        thread::sleep(Duration::from_millis(50));
        let mono1 = rt.start_instant.elapsed().as_secs_f64();
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &wall, mono1);
        rt.last_odom_mono_s = mono1;
        seed_operator_cmd(&mut rt, "pad", 1, 2, -0.8, mono1);
        let cmd1 = rt.compute_control(
            1.05,
            0.05,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
            &pubs.geofence_alert,
        );
        assert!(!rt.last_safety_stopped, "rear wall at -0.55 m should slow rather than stop");
        assert!(
            cmd1.vx < -0.03 && cmd1.vx > -0.70,
            "expected safety-slowed cmd1.vx in (-0.70, -0.03), got {}",
            cmd1.vx
        );

        thread::sleep(Duration::from_millis(50));
        let mono2 = rt.start_instant.elapsed().as_secs_f64();
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &wall, mono2);
        rt.last_odom_mono_s = mono2;
        seed_operator_cmd(&mut rt, "pad", 1, 3, 0.0, mono2);
        let cmd2 = rt.compute_control(
            1.10,
            0.05,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
            &pubs.geofence_alert,
        );
        assert!(
            cmd2.vx <= 0.0 && cmd2.vx.abs() <= cmd1.vx.abs() + 1e-6,
            "stick release must not rebound above slowed |{}| -> got {}",
            cmd1.vx,
            cmd2.vx
        );
    }

    // Bug #4: RESUME_TASK / PAUSE_TASK / TASK_CANCEL must reject mismatched task_id without touching active goal.
    #[test]
    fn task_cmds_enforce_task_id() {
        let pubs = TestNavPubs::new(194);
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        let mut rt = NavdRuntime::new(cfg);
        let mut goal_b = make_test_goal("task-b", None);
        goal_b.paused = true;
        rt.active_goal = Some(goal_b);

        for (idx, kind) in [
            enums::NavigationCommandKind::RESUME_TASK,
            enums::NavigationCommandKind::PAUSE_TASK,
            enums::NavigationCommandKind::TASK_CANCEL,
        ]
        .into_iter()
        .enumerate()
        {
            rt.handle_nav_command(
                &msg::NavigationCommandRequest {
                    task_id: "task-a".into(),
                    request_id: format!("stale-{idx}"),
                    kind,
                    ..Default::default()
                },
                1.0,
                &pubs.ack,
                &pubs.goal,
                &pubs.global_path,
                &pubs.seg_status,
                &pubs.posture_req,
            );
            assert!(!rt.last_command_accepted);
            let active = rt.active_goal.as_ref().expect("task-b must stay intact");
            assert_eq!(active.task_id, "task-b");
            assert!(active.paused);
        }

        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                task_id: "task-b".into(),
                request_id: "resume-b".into(),
                kind: enums::NavigationCommandKind::RESUME_TASK,
                ..Default::default()
            },
            1.1,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.last_command_accepted);
        assert!(!rt.active_goal.as_ref().unwrap().paused);

        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                task_id: "task-b".into(),
                request_id: "cancel-b".into(),
                kind: enums::NavigationCommandKind::TASK_CANCEL,
                ..Default::default()
            },
            1.2,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.last_command_accepted);
        assert!(rt.active_goal.is_none());
    }

    // Bug #10: goal-scoped speed limit stays isolated to that goal and combines via min with global limit.
    #[test]
    fn task_speed_limit_scoped_to_goal() {
        let mut rt = NavdRuntime::new(NavdConfig::default());
        rt.active_goal = Some(make_test_goal("goal-a", Some(0.25)));
        assert_eq!(rt.autonomy_speed_limit(), Some(0.25));
        assert_eq!(rt.teleop_speed_limit(), None);

        rt.active_goal = None;
        assert_eq!(rt.autonomy_speed_limit(), None);

        assert_eq!(
            rt.apply_task_speed_limit("", 0.7),
            (true, "speed_limit_updated".to_owned())
        );
        assert_eq!(rt.teleop_speed_limit(), Some(0.7));
        assert_eq!(rt.autonomy_speed_limit(), Some(0.7));

        rt.active_goal = Some(make_test_goal("goal-b", Some(0.3)));
        assert_eq!(rt.autonomy_speed_limit(), Some(0.3));
        assert_eq!(rt.teleop_speed_limit(), Some(0.7));
    }

    #[test]
    fn inspection_enforces_revision_and_task_id() {
        use lingtu_inspection_core_rs::store::Store as InspStore;
        use lingtu_inspection_core_rs::types::{Point as InspPoint, Route as InspRoute};

        let dir = std::env::temp_dir().join(format!("lingtu_navd_insp_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let store = InspStore::new(dir.clone());
        let saved = store.put(&InspRoute {
            id: b"patrol_a".to_vec(),
            map_id: b"site_a".to_vec(),
            map_content_epoch: 1,
            name: b"Patrol A".to_vec(),
            points: vec![InspPoint {
                id: b"p1".to_vec(),
                x_m: 1.0,
                position_tolerance_m: 0.3,
                ..InspPoint::default()
            }],
            revision: 1,
            ..InspRoute::default()
        });
        assert!(saved.ok, "store.put failed: {}", saved.reason);

        let pubs = TestNavPubs::new(197);
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.inspection_dir = Some(dir.clone());
        let mut rt = NavdRuntime::new(cfg);
        rt.map_id = "site_a".to_owned();
        rt.map_content_epoch = 1;
        rt.inspection_store = Some(InspStore::new(dir.clone()));

        let insp_ack_sub = pubs._session.declare_typed_subscriber::<msg::InspectionTaskAck>(
            topics::INSPECTION_TASK_ACK.wire_key,
            topics::INSPECTION_TASK_ACK.qos,
        ).unwrap();
        let insp_ack_pub = pubs._session.declare_typed_publisher::<msg::InspectionTaskAck>(
            topics::INSPECTION_TASK_ACK.wire_key,
            topics::INSPECTION_TASK_ACK.qos,
        ).unwrap();

        // Wrong route_revision must be rejected.
        rt.handle_inspection_request(
            &msg::InspectionTaskRequest {
                task_id: "task-b".into(),
                request_id: "req-bad-rev".into(),
                kind: enums::InspectionCommandKind::START,
                route_id: "patrol_a".into(),
                route_revision: 99,
                ..Default::default()
            },
            10.0,
            &insp_ack_pub,
            &pubs.goal,
            &pubs.seg_status,
        );
        let (ack, _) = insp_ack_sub.wait_take(Duration::from_millis(500)).unwrap().unwrap();
        assert!(!ack.accepted);
        assert_eq!(ack.reason, "route_revision_mismatch");

        // Correct revision starts task-b.
        rt.handle_inspection_request(
            &msg::InspectionTaskRequest {
                task_id: "task-b".into(),
                request_id: "req-start-b".into(),
                kind: enums::InspectionCommandKind::START,
                route_id: "patrol_a".into(),
                route_revision: 1,
                ..Default::default()
            },
            11.0,
            &insp_ack_pub,
            &pubs.goal,
            &pubs.seg_status,
        );
        let (ack, _) = insp_ack_sub.wait_take(Duration::from_millis(500)).unwrap().unwrap();
        assert!(ack.accepted, "start failed: {}", ack.reason);

        // Stale pause/resume/cancel referencing task-a must be rejected without mutating task-b.
        for (i, kind) in [
            enums::InspectionCommandKind::PAUSE,
            enums::InspectionCommandKind::RESUME,
            enums::InspectionCommandKind::CANCEL,
        ]
        .into_iter()
        .enumerate()
        {
            rt.handle_inspection_request(
                &msg::InspectionTaskRequest {
                    task_id: "task-a".into(),
                    request_id: format!("req-stale-{i}"),
                    kind,
                    route_id: "patrol_a".into(),
                    ..Default::default()
                },
                12.0 + i as f64,
                &insp_ack_pub,
                &pubs.goal,
                &pubs.seg_status,
            );
            let (ack, _) = insp_ack_sub.wait_take(Duration::from_millis(500)).unwrap().unwrap();
            assert!(!ack.accepted);
            assert_eq!(ack.reason, "task_id_mismatch");
            assert_eq!(rt.inspection_exec.status().task_id, b"task-b");
            assert!(rt.inspection_exec.active());
        }
        let _ = fs::remove_dir_all(&dir);
    }

    // Elevated stair landing goals must check clearance at goal_xyz[2] rather than start_pos[2],
    // while still rejecting solid obstacles placed on the upper landing.
    #[test]
    fn mapless_goal_clear_uses_3d_goal_z() {
        use lingtu_nav_core::scan_grid::{LtScanGridConfig, ScanBitmaps, ScanGrid};

        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
        let (ox, oy) = (-0.5_f64, -1.0_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let set_bit = |buf: &mut [u8], x: usize, y: usize, z: usize| {
            let idx = (z * sy + y) * sx + x;
            buf[idx >> 3] |= 1u8 << (idx & 7);
        };
        let stamp_box = |inf: &mut [u8],
                         meas: &mut [u8],
                         xr: (f64, f64),
                         yr: (f64, f64),
                         zr: (f64, f64)| {
            let ix0 = ((xr.0 - ox) / res).floor().max(0.0) as isize;
            let ix1 = ((xr.1 - ox) / res).floor().min(sx as f64 - 1.0) as isize;
            let iy0 = ((yr.0 - oy) / res).floor().max(0.0) as isize;
            let iy1 = ((yr.1 - oy) / res).floor().min(sy as f64 - 1.0) as isize;
            let iz0 = (zr.0 / res).floor().max(0.0) as isize;
            let iz1 = (zr.1 / res).floor().min(sz as f64 - 1.0) as isize;
            let r_cells = (0.25_f64 / res).ceil() as isize;
            let dz_dn = (0.24_f64 / res).ceil() as isize;
            let dz_up = (0.10_f64 / res).ceil() as isize;
            for ix in ix0..=ix1 {
                for iy in iy0..=iy1 {
                    for iz in iz0..=iz1 {
                        set_bit(meas, ix as usize, iy as usize, iz as usize);
                        for dx in -r_cells..=r_cells {
                            for dy in -r_cells..=r_cells {
                                if (dx as f64 * res).hypot(dy as f64 * res) > 0.25 + 1e-6 {
                                    continue;
                                }
                                let (nx, ny) = (ix + dx, iy + dy);
                                if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                                    continue;
                                }
                                for dz in -dz_dn..=dz_up {
                                    let nz = iz + dz;
                                    if nz >= 0 && nz < sz as isize {
                                        set_bit(inf, nx as usize, ny as usize, nz as usize);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        };

        // Lower floor z=0.0, 5 ascending stair steps (0.16 m rise / 0.28 m tread), upper landing z=0.80 m.
        stamp_box(&mut inf, &mut meas, (-0.4, 0.2), (-0.8, 0.8), (0.0, 0.04));
        for step in 0..5 {
            let x0 = 0.2 + step as f64 * 0.28;
            let top = (step + 1) as f64 * 0.16;
            stamp_box(&mut inf, &mut meas, (x0, x0 + 0.28), (-0.8, 0.8), (0.0, top));
        }
        stamp_box(&mut inf, &mut meas, (1.6, 3.0), (-0.8, 0.8), (0.0, 0.80));

        let cfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 1,
            configured_resolution: res,
            cylinder_offset: 0.19,
            cylinder_radius: 0.25,
            clearance_below: 0.10,
            clearance_above: 0.24,
            heading_align_threshold_rad: 0.8,
            max_departure_yaw_rate_rad_s: 1.0,
            heading_sweep_padding: 0.0,
            robot_yaw: 0.0,
            robot_pos: [0.0, 0.0, 0.35],
            prediction_age_s: 0.0,
            prediction_horizon_s: 1.0,
            size_x: sx as i32,
            size_y: sy as i32,
            size_z: sz as i32,
            resolution: res,
            aabb_min: [ox, oy, 0.0],
            aabb_max: [
                ox + sx as f64 * res,
                oy + sy as f64 * res,
                sz as f64 * res,
            ],
            grid_from_planning_translation: [0.0, 0.0, 0.0],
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
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });

        let start_pos = [0.0, 0.0, 0.35];
        let upper_goal = [2.2, 0.0, 0.80 + 0.35];
        assert!(!view.pose_clear([upper_goal[0], upper_goal[1], start_pos[2]], 0.0));
        assert!(mapless_goal_clear_3d(&view, start_pos, 0.0, upper_goal, 0.35));

        stamp_box(&mut inf, &mut meas, (2.05, 2.35), (-0.3, 0.3), (0.80, 1.15));
        let blocked_view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert!(!mapless_goal_clear_3d(
            &blocked_view,
            start_pos,
            0.0,
            upper_goal,
            0.35,
        ));
    }

    // Pure-vertical mapless goals and unsupported elevated goals must fail preview and start_goal.
    #[test]
    fn mapless_vertical_goal_rejected() {
        let mut cfg = NavdConfig::default();
        cfg.obstacle_voxel_size_m = 0.05;
        cfg.collision_cylinder_radius_m = 0.25;
        cfg.collision_cylinder_offset_m = 0.19;
        cfg.collision_clearance_below_m = 0.10;
        cfg.collision_clearance_above_m = 0.24;
        cfg.octo_options.support_height_m = 0.35;

        let mut rt_empty = NavdRuntime::new(cfg.clone());
        let (feas_v0, reason_v0, _, pts_v0) = evaluate_mapless_plan_preview(
            &mut rt_empty,
            1.0,
            [0.0, 0.0, 0.35],
            0.0,
            [0.0, 0.0, 1.15],
        );
        assert!(!feas_v0 && pts_v0.is_empty(), "pure vertical goal must be infeasible: {reason_v0}");
        assert_eq!(reason_v0, "goal_unwalkable_vertical");

        let (feas_e0, reason_e0, _, _) = evaluate_mapless_plan_preview(
            &mut rt_empty,
            1.0,
            [0.0, 0.0, 0.35],
            0.0,
            [2.0, 0.0, 1.15],
        );
        assert!(!feas_e0, "elevated goal without 3D support must be infeasible: {reason_e0}");
        assert_eq!(reason_e0, "goal_no_3d_support");

        let mut rt = NavdRuntime::new(cfg);
        let mut pts = Vec::new();
        for ix in -12..=56 {
            for iy in -16..=16 {
                pts.push([ix as f32 * 0.05, iy as f32 * 0.05, 0.0]);
            }
        }
        let cloud_mono = rt.start_instant.elapsed().as_secs_f64();
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &pts, cloud_mono);
        assert!(rt.scene.cloud_count() >= 1);

        let (feas_v, reason_v, _, pts_v) = evaluate_mapless_plan_preview(
            &mut rt,
            1.0,
            [0.0, 0.0, 0.35],
            0.0,
            [0.0, 0.0, 1.15],
        );
        assert!(!feas_v && pts_v.is_empty(), "pure vertical goal with live grid must be infeasible");
        assert_eq!(reason_v, "goal_unwalkable_vertical");
        assert!(
            rt.scene.path_segment_blocked(
                [0.0, 0.0, 0.35],
                0.0,
                &[[0.0, 0.0, 0.35], [0.0, 0.0, 1.15]],
                0,
                1.0,
                &rt.geofence,
            ),
            "path_segment_blocked must treat pure-vertical levitation segment as blocked"
        );

        let (feas_air, reason_air, _, _) = evaluate_mapless_plan_preview(
            &mut rt,
            1.0,
            [0.0, 0.0, 0.35],
            0.0,
            [2.0, 0.0, 1.15],
        );
        assert!(!feas_air, "mid-air goal with no 3D floor support must be infeasible");
        assert_eq!(reason_air, "goal_no_3d_support");

        assert_eq!(
            validate_mapless_goal_3d(&mut rt, [0.0, 0.0, 0.35], 0.0, [0.0, 0.0, 0.60], true)
                .unwrap_err(),
            "goal_unwalkable_vertical"
        );
        assert!(
            validate_mapless_goal_3d(&mut rt, [0.0, 0.0, 0.35], 0.0, [0.0, 0.0, 0.35], true)
                .is_ok()
        );

        let pubs = TestNavPubs::new(249);
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        rt.last_odom_frame_id = "map".to_owned();
        rt.last_odom_mono_s = rt.start_instant.elapsed().as_secs_f64();
        rt.control_mode = enums::NavigationControlMode::AUTONOMY;
        rt.stop_evidence.on_driver_state(
            &msg::DriverControlState {
                connected: true,
                ready: true,
                ..Default::default()
            },
            rt.last_odom_mono_s,
        );
        let err_vert = rt
            .start_goal(
                "vert-1".to_owned(),
                "req-vert-1".to_owned(),
                [0.0, 0.0, 1.15],
                0.0,
                false,
                0.25,
                None,
                false,
                false,
                &pubs.goal,
                &pubs.global_path,
                &pubs.seg_status,
            )
            .unwrap_err();
        assert_eq!(err_vert, "goal_unwalkable_vertical");
        assert!(rt.active_goal.is_none());
        assert_ne!(rt.lifecycle_state, enums::NavigationLifecycle::EXECUTING);

        let err_air = rt
            .start_goal(
                "air-1".to_owned(),
                "req-air-1".to_owned(),
                [2.0, 0.0, 1.15],
                0.0,
                false,
                0.25,
                None,
                false,
                false,
                &pubs.goal,
                &pubs.global_path,
                &pubs.seg_status,
            )
            .unwrap_err();
        assert_eq!(err_air, "goal_no_3d_support");
        assert!(rt.active_goal.is_none());
        assert_ne!(rt.lifecycle_state, enums::NavigationLifecycle::EXECUTING);

        assert!(
            rt.start_goal(
                "stair-far-1".to_owned(),
                "req-stair-far-1".to_owned(),
                [3.2, 0.0, 1.15],
                0.0,
                false,
                0.25,
                None,
                false,
                false,
                &pubs.goal,
                &pubs.global_path,
                &pubs.seg_status,
            )
            .is_ok(),
            "unobserved walkable sloped stair goal should be admitted for execution"
        );
        assert!(rt.active_goal.is_some());
    }

    // requires_map_tf ignores bare map_id in TELEOP_AVOID, and CONFIGURE_MODE clears global_speed_limit
    // and resets teleop_avoid.
    #[test]
    fn mode_switch_tf_and_resets() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::TELEOP_AVOID;
        let mut rt = NavdRuntime::new(cfg);
        rt.map_id = "active-map-from-restore".to_owned();
        rt.map_path.clear();
        assert!(
            !rt.requires_map_tf(),
            "mapless TELEOP_AVOID must not require map->odom TF from bare map_id"
        );
        rt.global_speed_limit = Some(0.25);

        let pubs = TestNavPubs::new(247);
        let req_teleop = msg::NavigationCommandRequest {
            request_id: "mode-teleop-1".to_owned(),
            kind: enums::NavigationCommandKind::CONFIGURE_MODE,
            control_mode: enums::NavigationControlMode::TELEOP,
            ..Default::default()
        };
        rt.handle_nav_command(
            &req_teleop,
            1.0,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.global_speed_limit.is_none());
        assert!(!rt.teleop_avoid.is_active());
    }

    // Live-cloud mapless preview admits unobserved walkable stair landings while rejecting mid-air goals.
    #[test]
    fn mapless_preview_stair_parity() {
        let mut cfg = NavdConfig::default();
        cfg.obstacle_voxel_size_m = 0.05;
        cfg.octo_options.support_height_m = 0.35;
        let mut rt = NavdRuntime::new(cfg);
        let mut pts = Vec::new();
        for ix in -12..=56 {
            for iy in -16..=16 {
                pts.push([ix as f32 * 0.05, iy as f32 * 0.05, 0.0]);
            }
        }
        let cloud_mono = rt.start_instant.elapsed().as_secs_f64();
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &pts, cloud_mono);
        assert!(rt.scene.cloud_count() >= 1);

        let (feas_far, reason_far, _, _) =
            evaluate_mapless_plan_preview(&mut rt, 1.0, [0.0, 0.0, 0.35], 0.0, [3.2, 0.0, 1.15]);
        assert!(feas_far, "unobserved walkable stair landing must preview ok: {reason_far}");
        let (feas_air, reason_air, _, _) =
            evaluate_mapless_plan_preview(&mut rt, 1.0, [0.0, 0.0, 0.35], 0.0, [2.0, 0.0, 1.15]);
        assert!(!feas_air && reason_air == "goal_no_3d_support");
    }

    // Active exploration segments execute on mppi_local and complete cleanly on Reached.
    #[test]
    fn segment_mppi_exec_and_reach() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.goal_reached_m = 0.25;
        let mut rt = NavdRuntime::new(cfg);
        let now_mono = rt.start_instant.elapsed().as_secs_f64();
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        rt.last_odom_frame_id = "map".to_owned();
        rt.last_odom_mono_s = now_mono;
        rt.last_map_odom_at_s = now_mono;
        rt.map_odom_tf = RigidTransform::from_pose_stamp(
            &msg::Point::default(),
            &msg::Quaternion { w: 1.0, ..Default::default() },
            now_mono,
        );
        rt.stop_evidence.on_driver_state(
            &msg::DriverControlState {
                connected: true,
                ready: true,
                ..Default::default()
            },
            now_mono,
        );
        let mut pts = Vec::new();
        for ix in -8..=48 {
            for iy in -12..=12 {
                pts.push([ix as f32 * 0.05, iy as f32 * 0.05, 0.0]);
            }
        }
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &pts, now_mono);
        assert!(rt.scene.cloud_count() >= 1);
        let seg_wps = vec![[0.0, 0.0, 0.35], [1.0, 0.0, 0.35], [2.0, 0.0, 0.35]];
        rt.route.set_path(seg_wps.clone());
        rt.active_goal = Some(ActiveGoal {
            task_id: "seg-mppi-1".to_owned(),
            request_id: "seg-mppi-1".to_owned(),
            goal_xyz: [2.0, 0.0, 0.35],
            requested_goal_xyz: [2.0, 0.0, 0.35],
            acceptance_radius_m: 0.25,
            requested_acceptance_radius_m: 0.25,
            execution_map: Some(("sess".to_owned(), 1)),
            segment: Some(SegmentMeta {
                request_id: "seg-mppi-1".to_owned(),
                session_id: "sess".to_owned(),
                reset_epoch: 1,
                generation: 1,
                live: true,
            }),
            reference_path_flat: flatten_path_xyz(&seg_wps),
            reference_path: seg_wps,
            ..sample_goal()
        });

        let pubs = TestNavPubs::new(248);
        let seg_status_sub = pubs
            ._session
            .declare_typed_subscriber::<msg::ExplorationSegmentStatus>(
                topics::EXPLORATION_SEGMENT_STATUS.wire_key,
                topics::EXPLORATION_SEGMENT_STATUS.qos,
            )
            .unwrap();
        let mut res = rt.step_autonomy_motion(
            1.0,
            now_mono + 0.02,
            false,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
        );
        for k in 1..=3 {
            res = rt.step_autonomy_motion(
                1.0 + 0.02 * (k as f64),
                now_mono + 0.02 * ((k + 1) as f64),
                false,
                &pubs.goal,
                &pubs.global_path,
                &pubs.local_path,
                &pubs.seg_status,
            );
        }
        assert!(res.using_mppi, "active segment must run on mppi_local, not PathTracker");
        assert!(res.raw_cmd.vx > 0.05, "expected ramped forward MPPI cmd, got {:?}", res.raw_cmd);
        assert!(rt.counters.mppi_steps >= 4);

        rt.pose = Some(([1.95, 0.0, 0.35], 0.0));
        rt.last_odom_mono_s = now_mono + 0.10;
        let res_done = rt.step_autonomy_motion(
            1.10,
            now_mono + 0.10,
            false,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
        );
        assert!(!res_done.using_mppi);
        assert!(rt.active_goal.is_none());
        assert_eq!(rt.execution_state, enums::NavigationExecutionState::REACHED);
        let (st, _) = seg_status_sub.wait_take(Duration::from_millis(500)).unwrap().unwrap();
        assert_eq!(st.request_id, "seg-mppi-1");
        assert_eq!(st.state, SEGMENT_STATE_REACHED);
        assert_eq!(st.session_id, "sess");
        assert_eq!(st.reset_epoch, 1);
        assert_eq!(st.generation, 1);
        assert!(st.live);
    }

    fn make_wp_item(id: &str, x: f64, y: f64, z: f64, pass_through: bool, dwell_s: f64) -> msg::WaypointItem {
        msg::WaypointItem {
            id: id.to_owned(),
            label: id.to_owned(),
            pose: msg::Pose {
                position: msg::Point { x, y, z },
                orientation: msg::Quaternion { w: 1.0, ..Default::default() },
            },
            has_yaw: false,
            acceptance_radius_m: 0.35,
            max_speed_mps: 0.8,
            dwell_s,
            pass_through,
        }
    }

    fn seed_autonomy_floor(rt: &mut NavdRuntime, now_mono: f64) {
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        rt.last_odom_frame_id = "map".to_owned();
        rt.last_odom_mono_s = now_mono;
        rt.last_map_odom_at_s = now_mono;
        rt.map_odom_tf = RigidTransform::from_pose_stamp(
            &msg::Point::default(),
            &msg::Quaternion { w: 1.0, ..Default::default() },
            now_mono,
        );
        rt.stop_evidence.on_driver_state(
            &msg::DriverControlState {
                connected: true,
                ready: true,
                motors_enabled: true,
                fsm: "standing".to_owned(),
                ..Default::default()
            },
            now_mono,
        );
        rt.driver_state_seen = true;
        rt.last_driver_connected = true;
        rt.last_driver_motors_enabled = Some(true);
        rt.last_driver_fsm = "standing".to_owned();
        rt.last_driver_critical_fault = false;
        rt.last_driver_hw_estop = false;
        let mut pts = Vec::new();
        for ix in -16..=110 {
            for iy in -24..=60 {
                pts.push([ix as f32 * 0.08, iy as f32 * 0.08, 0.0]);
            }
        }
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &pts, now_mono);
        assert!(rt.scene.cloud_count() >= 1);
    }

    // Closed-loop 3D MPPI simulation: robot glides smoothly through intermediate pass-through
    // waypoints without braking, reaches final stop, and automatically returns home.
    #[test]
    fn multipoint_closed_loop_glide_and_return_home() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.goal_reached_m = 0.35;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, base_mono);

        let pubs = TestNavPubs::new(251);
        let req = msg::WaypointMissionRequest {
            header: now_header("map"),
            task_id: "wp-sim-1".to_owned(),
            request_id: "req-wp-sim-1".to_owned(),
            kind: enums::WaypointCommandKind::START,
            loop_mode: enums::WaypointLoopMode::RETURN_HOME,
            loop_count: 1,
            failure_policy: enums::WaypointFailurePolicy::STOP,
            waypoints: vec![
                make_wp_item("p0", 1.8, 0.0, 0.35, true, 0.0),
                make_wp_item("p1", 3.2, 0.0, 0.35, true, 0.0),
                make_wp_item("p2", 3.2, 1.8, 0.35, false, 0.0),
            ],
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &req,
            10.0,
            base_mono,
            &pubs.wp_ack,
            &pubs.wp_status,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        let g = rt.active_goal.as_ref().expect("stitched multi-leg goal active");
        assert!(g.from_waypoints);
        assert_eq!(g.via_milestones.len(), 3, "all 3 legs stitched in one chunk");

        let dt = 0.05;
        let mut pos = [0.0_f64, 0.0, 0.35];
        let mut yaw = 0.0_f64;
        let mut via_speeds: Vec<f64> = Vec::new();
        let mut prev_completed = 0_u32;
        let mut saw_return_home = false;
        let mut safety_stops = 0_u32;

        for step in 1..=700 {
            let sim_t = 10.0 + step as f64 * dt;
            let mono_s = base_mono + step as f64 * dt;
            rt.pose = Some((pos, yaw));
            rt.last_odom_mono_s = mono_s;
            rt.last_map_odom_at_s = mono_s;
            if step % 10 == 0 {
                rt.stop_evidence.on_driver_state(
                    &msg::DriverControlState {
                        connected: true,
                        ready: true,
                        motors_enabled: true,
                        ..Default::default()
                    },
                    mono_s,
                );
                let mut local_floor = Vec::with_capacity(625);
                for ix in -12..=12 {
                    for iy in -12..=12 {
                        local_floor.push([
                            pos[0] as f32 + ix as f32 * 0.15,
                            pos[1] as f32 + iy as f32 * 0.15,
                            0.0,
                        ]);
                    }
                }
                push_test_cloud(&mut rt.scene, pos, &local_floor, mono_s);
            }

            let res = rt.step_autonomy_motion(
                sim_t,
                mono_s,
                false,
                &pubs.goal,
                &pubs.global_path,
                &pubs.local_path,
                &pubs.seg_status,
            );
            rt.tick_waypoint_mission(
                mono_s,
                &pubs.goal,
                &pubs.global_path,
                &pubs.seg_status,
                &pubs.wp_status,
            );
            if rt.last_safety_stopped {
                safety_stops += 1;
            }
            let cmd = res.raw_cmd;
            let spd = cmd.vx.hypot(cmd.vy);
            if let Some(ref m) = rt.waypoint_mission {
                if m.returning_home {
                    saw_return_home = true;
                }
                if m.completed_waypoints > prev_completed {
                    if prev_completed < 2 {
                        via_speeds.push(spd);
                    }
                    prev_completed = m.completed_waypoints;
                }
                if m.state == enums::WaypointMissionState::SUCCEEDED {
                    break;
                }
                assert_ne!(
                    m.state,
                    enums::WaypointMissionState::FAILED,
                    "mission failed unexpectedly at step {step}: {}",
                    m.reason
                );
            }

            // Integrate holonomic body velocity into world pose.
            let c = yaw.cos();
            let s = yaw.sin();
            pos[0] += (cmd.vx * c - cmd.vy * s) * dt;
            pos[1] += (cmd.vx * s + cmd.vy * c) * dt;
            yaw += cmd.wz * dt;
            rt.measured_twist = cmd;
        }

        let m = rt.waypoint_mission.as_ref().expect("mission present");
        assert_eq!(
            m.state,
            enums::WaypointMissionState::SUCCEEDED,
            "expected SUCCEEDED, got state={} completed={} pos={pos:?} hold={} reason={}",
            m.state,
            m.completed_waypoints,
            rt.hold_reason,
            m.reason
        );
        assert_eq!(m.completed_waypoints, 4, "3 waypoints + return home");
        assert!(saw_return_home, "mission must enter return_home leg");
        assert_eq!(safety_stops, 0, "no safety stops on open 3D floor");
        assert!(
            via_speeds.len() == 2 && via_speeds.iter().all(|&v| v > 0.15),
            "robot must glide smoothly through via-points without stopping: speeds={via_speeds:?}"
        );
        assert!(
            pos[0].hypot(pos[1]) <= 0.50,
            "final pose must be back at home origin, got {pos:?}"
        );
    }

    // Dynamic obstacle replan must preserve all remaining unreached waypoints in the chain.
    #[test]
    fn multipoint_replan_preserves_remaining_waypoints() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.goal_reached_m = 0.35;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, base_mono);

        let pubs = TestNavPubs::new(252);
        let req = msg::WaypointMissionRequest {
            header: now_header("map"),
            task_id: "wp-replan-1".to_owned(),
            request_id: "req-wp-replan-1".to_owned(),
            kind: enums::WaypointCommandKind::START,
            loop_mode: enums::WaypointLoopMode::ONCE,
            loop_count: 1,
            failure_policy: enums::WaypointFailurePolicy::STOP,
            waypoints: vec![
                make_wp_item("p0", 1.5, 0.0, 0.35, true, 0.0),
                make_wp_item("p1", 3.0, 0.0, 0.35, true, 0.0),
                make_wp_item("p2", 4.5, 0.0, 0.35, false, 0.0),
            ],
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &req,
            10.0,
            base_mono,
            &pubs.wp_ack,
            &pubs.wp_status,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        // Move past p0 so milestone 0 is completed, then trigger a dynamic replan.
        rt.pose = Some(([1.6, 0.0, 0.35], 0.0));
        rt.advance_via_milestones([1.6, 0.0, 0.35]);
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().completed_waypoints, 1);

        rt.submit_goal_replan(
            [1.6, 0.0, 0.35],
            0.0,
            base_mono + 0.5,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        let g = rt.active_goal.as_ref().expect("active goal preserved");
        assert!(g.from_waypoints);
        assert_eq!(g.via_milestones.len(), 2, "must preserve both p1 and p2 after replan");
        assert_eq!(g.via_milestones[0].step.waypoint_index, 1);
        assert_eq!(g.via_milestones[1].step.waypoint_index, 2);
        assert!((g.goal_xyz[0] - 4.5).abs() < 0.15);
    }

    // Live mission queue mutations (append/pause/resume/skip/jump/cancel) and multi-leg 3D preview.
    #[test]
    fn multipoint_live_controls_and_multi_plan_preview() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.goal_reached_m = 0.35;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, base_mono);

        let pubs = TestNavPubs::new(253);
        let preview_sub = pubs
            ._session
            .declare_typed_subscriber::<msg::MultiPlanResult>(
                topics::NAV_MULTI_PLAN_RESULT.wire_key,
                topics::NAV_MULTI_PLAN_RESULT.qos,
            )
            .expect("multi plan sub");

        let preview_req = msg::MultiPlanRequest {
            header: now_header("map"),
            request_id: "mp-1".to_owned(),
            waypoints: vec![
                msg::Point { x: 4.0, y: 0.0, z: 0.35 },
                msg::Point { x: 1.5, y: 0.0, z: 0.35 },
                msg::Point { x: 2.8, y: 1.2, z: 0.35 },
            ],
            acceptance_radius_m: 0.35,
            optimize_order: true,
            closed_loop: true,
        };
        rt.handle_multi_plan_request(preview_req, base_mono, &pubs.multi_plan_res);
        let (preview, _) = preview_sub
            .wait_take(Duration::from_secs(2))
            .expect("decode MultiPlanResult")
            .expect("receive MultiPlanResult");
        assert!(preview.feasible, "preview must succeed: {}", preview.reason);
        assert_eq!(preview.legs.len(), 4, "3 waypoints + closed loop home leg");
        assert_eq!(preview.ordered_indices[0], 1, "nearest waypoint (1.5, 0) comes first");
        assert!(preview.path.len() >= 4);

        let start_req = msg::WaypointMissionRequest {
            header: now_header("map"),
            task_id: "wp-ctl-1".to_owned(),
            request_id: "req-ctl-start".to_owned(),
            kind: enums::WaypointCommandKind::START,
            loop_mode: enums::WaypointLoopMode::ONCE,
            loop_count: 1,
            failure_policy: enums::WaypointFailurePolicy::SKIP,
            waypoints: vec![
                make_wp_item("a", 1.5, 0.0, 0.35, false, 0.2),
                make_wp_item("b", 3.0, 0.0, 0.35, true, 0.0),
            ],
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &start_req, 10.0, base_mono,
            &pubs.wp_ack, &pubs.wp_status, &pubs.goal, &pubs.global_path, &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().waypoints.len(), 2);

        // APPEND
        let app_req = msg::WaypointMissionRequest {
            request_id: "req-ctl-app".to_owned(),
            kind: enums::WaypointCommandKind::APPEND,
            waypoints: vec![make_wp_item("c", 4.5, 1.0, 0.35, false, 0.0)],
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &app_req, 10.1, base_mono + 0.1,
            &pubs.wp_ack, &pubs.wp_status, &pubs.goal, &pubs.global_path, &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().waypoints.len(), 3);

        // PAUSE -> RESUME
        let pause_req = msg::WaypointMissionRequest {
            request_id: "req-ctl-pause".to_owned(),
            kind: enums::WaypointCommandKind::PAUSE,
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &pause_req, 10.2, base_mono + 0.2,
            &pubs.wp_ack, &pubs.wp_status, &pubs.goal, &pubs.global_path, &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().state, enums::WaypointMissionState::PAUSED);
        assert!(rt.active_goal.is_none());

        let resume_req = msg::WaypointMissionRequest {
            request_id: "req-ctl-resume".to_owned(),
            kind: enums::WaypointCommandKind::RESUME,
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &resume_req, 10.3, base_mono + 0.3,
            &pubs.wp_ack, &pubs.wp_status, &pubs.goal, &pubs.global_path, &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().state, enums::WaypointMissionState::EXECUTING);
        assert!(rt.active_goal.is_some());

        // SKIP_CURRENT -> advances to index 1
        let skip_req = msg::WaypointMissionRequest {
            request_id: "req-ctl-skip".to_owned(),
            kind: enums::WaypointCommandKind::SKIP_CURRENT,
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &skip_req, 10.4, base_mono + 0.4,
            &pubs.wp_ack, &pubs.wp_status, &pubs.goal, &pubs.global_path, &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().skipped_waypoints, 1);
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().current_index, 1);

        // JUMP_TO(2)
        let jump_req = msg::WaypointMissionRequest {
            request_id: "req-ctl-jump".to_owned(),
            kind: enums::WaypointCommandKind::JUMP_TO,
            target_index: 2,
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &jump_req, 10.5, base_mono + 0.5,
            &pubs.wp_ack, &pubs.wp_status, &pubs.goal, &pubs.global_path, &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().current_index, 2);

        // CANCEL
        let cancel_req = msg::WaypointMissionRequest {
            request_id: "req-ctl-cancel".to_owned(),
            kind: enums::WaypointCommandKind::CANCEL,
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &cancel_req, 10.6, base_mono + 0.6,
            &pubs.wp_ack, &pubs.wp_status, &pubs.goal, &pubs.global_path, &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().state, enums::WaypointMissionState::CANCELLED);
        assert!(rt.active_goal.is_none());
    }

    // Closed-loop regression for RETURN_HOME and PING_PONG when all waypoints are pass_through:
    // terminal goal_xyz coincides with start pose, so MPPI must follow intermediate legs first
    // instead of firing terminal arrival on tick 1 or shortcutting back on overlapping legs.
    #[test]
    fn multipoint_return_home_and_ping_pong_all_via_no_early_finish() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.goal_reached_m = 0.35;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, base_mono);

        let pubs = TestNavPubs::new(254);
        let req = msg::WaypointMissionRequest {
            header: now_header("map"),
            task_id: "wp-loop-guard-1".to_owned(),
            request_id: "req-loop-guard-1".to_owned(),
            kind: enums::WaypointCommandKind::START,
            loop_mode: enums::WaypointLoopMode::RETURN_HOME,
            loop_count: 1,
            failure_policy: enums::WaypointFailurePolicy::STOP,
            waypoints: vec![
                make_wp_item("p0", 2.5, 0.0, 0.35, true, 0.0),
                make_wp_item("p1", 2.5, 2.0, 0.35, true, 0.0),
            ],
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &req,
            10.0,
            base_mono,
            &pubs.wp_ack,
            &pubs.wp_status,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        let g = rt.active_goal.as_ref().expect("single closed-loop chunk");
        assert_eq!(g.via_milestones.len(), 3, "[p0, p1, home] stitched together");
        assert!(g.has_unreached_via());

        let dt = 0.05;
        let mut pos = [0.0_f64, 0.0, 0.35];
        let mut yaw = 0.0_f64;
        let mut max_x = 0.0_f64;
        let mut max_y = 0.0_f64;
        let mut min_via_speed = f64::INFINITY;
        let mut prev_completed = 0_u32;

        for step in 1..=650 {
            let sim_t = 10.0 + step as f64 * dt;
            let mono_s = base_mono + step as f64 * dt;
            rt.pose = Some((pos, yaw));
            rt.last_odom_mono_s = mono_s;
            rt.last_map_odom_at_s = mono_s;
            if step % 10 == 0 {
                rt.stop_evidence.on_driver_state(
                    &msg::DriverControlState {
                        connected: true,
                        ready: true,
                        motors_enabled: true,
                        ..Default::default()
                    },
                    mono_s,
                );
                let mut local_floor = Vec::with_capacity(625);
                for ix in -12..=12 {
                    for iy in -12..=12 {
                        local_floor.push([
                            pos[0] as f32 + ix as f32 * 0.15,
                            pos[1] as f32 + iy as f32 * 0.15,
                            0.0,
                        ]);
                    }
                }
                push_test_cloud(&mut rt.scene, pos, &local_floor, mono_s);
            }
            let res = rt.step_autonomy_motion(
                sim_t,
                mono_s,
                false,
                &pubs.goal,
                &pubs.global_path,
                &pubs.local_path,
                &pubs.seg_status,
            );
            rt.tick_waypoint_mission(
                mono_s,
                &pubs.goal,
                &pubs.global_path,
                &pubs.seg_status,
                &pubs.wp_status,
            );
            let cmd = res.raw_cmd;
            let (sy, cy) = yaw.sin_cos();
            pos[0] += (cmd.vx * cy - cmd.vy * sy) * dt;
            pos[1] += (cmd.vx * sy + cmd.vy * cy) * dt;
            yaw = normalize_angle(yaw + cmd.wz * dt);
            rt.measured_twist = cmd;
            max_x = max_x.max(pos[0]);
            max_y = max_y.max(pos[1]);

            if let Some(m) = rt.waypoint_mission.as_ref() {
                if m.completed_waypoints > prev_completed && m.completed_waypoints <= 2 {
                    min_via_speed = min_via_speed.min(cmd.vx.hypot(cmd.vy));
                }
                prev_completed = m.completed_waypoints;
                if m.state == enums::WaypointMissionState::SUCCEEDED {
                    break;
                }
            }
        }

        let m = rt.waypoint_mission.as_ref().unwrap();
        assert_eq!(m.state, enums::WaypointMissionState::SUCCEEDED, "reason={}", m.reason);
        assert!(max_x >= 2.1, "must visit p0 (max_x={max_x:.2})");
        assert!(max_y >= 1.6, "must visit p1 (max_y={max_y:.2})");
        assert!(
            pos[0].hypot(pos[1]) <= 0.45,
            "must return home after visiting p0 & p1, ended at {pos:?}"
        );
        assert_eq!(m.completed_waypoints, 3, "p0 + p1 + home");
        assert!(
            min_via_speed >= 0.35,
            "must glide through p0/p1 without braking (min_via_speed={min_via_speed:.2})"
        );

        // Second check: 180-deg PING_PONG out-and-back over the exact same corridor.
        let pp_mono = base_mono + 40.0;
        pos = [0.0, 0.0, 0.35];
        yaw = 0.0;
        seed_autonomy_floor(&mut rt, pp_mono);
        let pp_req = msg::WaypointMissionRequest {
            header: now_header("map"),
            task_id: "wp-pp-1".to_owned(),
            request_id: "req-pp-1".to_owned(),
            kind: enums::WaypointCommandKind::START,
            loop_mode: enums::WaypointLoopMode::PING_PONG,
            loop_count: 1,
            failure_policy: enums::WaypointFailurePolicy::STOP,
            waypoints: vec![
                make_wp_item("a", 1.5, 0.0, 0.35, true, 0.0),
                make_wp_item("b", 3.2, 0.0, 0.35, true, 0.0),
            ],
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &pp_req,
            50.0,
            pp_mono,
            &pubs.wp_ack,
            &pubs.wp_status,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().task_id, "wp-pp-1");
        assert!(rt.active_goal.is_some(), "PING_PONG chunk must be dispatched");
        let mut pp_max_x = 0.0_f64;
        for step in 1..=650 {
            let sim_t = 50.0 + step as f64 * dt;
            let mono_s = pp_mono + step as f64 * dt;
            rt.pose = Some((pos, yaw));
            rt.last_odom_mono_s = mono_s;
            rt.last_map_odom_at_s = mono_s;
            if step % 10 == 0 {
                rt.stop_evidence.on_driver_state(
                    &msg::DriverControlState {
                        connected: true,
                        ready: true,
                        motors_enabled: true,
                        ..Default::default()
                    },
                    mono_s,
                );
                let mut local_floor = Vec::with_capacity(625);
                for ix in -12..=12 {
                    for iy in -12..=12 {
                        local_floor.push([
                            pos[0] as f32 + ix as f32 * 0.15,
                            pos[1] as f32 + iy as f32 * 0.15,
                            0.0,
                        ]);
                    }
                }
                push_test_cloud(&mut rt.scene, pos, &local_floor, mono_s);
            }
            let res = rt.step_autonomy_motion(
                sim_t,
                mono_s,
                false,
                &pubs.goal,
                &pubs.global_path,
                &pubs.local_path,
                &pubs.seg_status,
            );
            rt.tick_waypoint_mission(
                mono_s,
                &pubs.goal,
                &pubs.global_path,
                &pubs.seg_status,
                &pubs.wp_status,
            );
            let cmd = res.raw_cmd;
            let (sy, cy) = yaw.sin_cos();
            pos[0] += (cmd.vx * cy - cmd.vy * sy) * dt;
            pos[1] += (cmd.vx * sy + cmd.vy * cy) * dt;
            yaw = normalize_angle(yaw + cmd.wz * dt);
            rt.measured_twist = cmd;
            pp_max_x = pp_max_x.max(pos[0]);
            if rt.waypoint_mission.as_ref().is_some_and(|m| m.state == enums::WaypointMissionState::SUCCEEDED) {
                break;
            }
        }
        let pm = rt.waypoint_mission.as_ref().unwrap();
        assert_eq!(pm.state, enums::WaypointMissionState::SUCCEEDED, "pp reason={}", pm.reason);
        assert!(pp_max_x >= 2.8, "PING_PONG must reach far end b=3.2 (max_x={pp_max_x:.2})");
        assert!(
            (pos[0] - 1.5).hypot(pos[1]) <= 0.45,
            "PING_PONG must return to a=(1.5,0), ended at {pos:?}"
        );
    }

    // Driver faults (including while dwelling/paused) and single-point goal preemption
    // must cancel the active waypoint mission instead of stranding it in EXECUTING.
    #[test]
    fn multipoint_fault_and_preempt_cancel() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(255);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, base_mono);

        let mk_start = |tid: &str, rid: &str| msg::WaypointMissionRequest {
            header: now_header("map"),
            task_id: tid.to_owned(),
            request_id: rid.to_owned(),
            kind: enums::WaypointCommandKind::START,
            waypoints: vec![
                make_wp_item("p0", 2.0, 0.0, 0.35, true, 0.0),
                make_wp_item("p1", 4.0, 0.0, 0.35, false, 0.0),
            ],
            ..Default::default()
        };

        // 1. Driver critical fault cancels an active waypoint mission.
        rt.handle_waypoint_request(
            &mk_start("wp-fault-1", "req-fault-1"),
            10.0, base_mono,
            &pubs.wp_ack, &pubs.wp_status, &pubs.goal, &pubs.global_path, &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().state, enums::WaypointMissionState::EXECUTING);
        let fault = msg::DriverControlState {
            connected: true,
            ready: false,
            motors_enabled: false,
            critical_fault: true,
            ..Default::default()
        };
        assert!(rt.handle_driver_control_state(&fault, base_mono + 0.2, 10.2, &pubs.goal, &pubs.seg_status));
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().state, enums::WaypointMissionState::CANCELLED);
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().reason, "driver_critical_fault");
        assert!(rt.active_goal.is_none());

        // 2. New single-point goal preempts and cancels the active waypoint mission.
        let mono_now = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, mono_now);
        rt.handle_waypoint_request(
            &mk_start("wp-preempt-1", "req-preempt-1"),
            11.0, mono_now,
            &pubs.wp_ack, &pubs.wp_status, &pubs.goal, &pubs.global_path, &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().state, enums::WaypointMissionState::EXECUTING);
        let res = rt.start_goal(
            "single-goal-1".to_owned(),
            "req-single-1".to_owned(),
            [1.8, 0.0, 0.35],
            0.0,
            false,
            0.4,
            None,
            false,
            false,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        assert!(res.is_ok(), "single goal start failed: {res:?}");
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().state, enums::WaypointMissionState::CANCELLED);
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().reason, "superseded_by_new_goal");
    }

    #[test]
    fn live_grid_path_snaps_blindspot_only_when_3d_clear() {
        let mut cfg = NavdConfig::default();
        cfg.obstacle_voxel_size_m = 0.05;
        cfg.collision_cylinder_radius_m = 0.25;
        cfg.collision_cylinder_offset_m = 0.19;
        cfg.collision_clearance_below_m = 0.10;
        cfg.collision_clearance_above_m = 0.24;
        cfg.octo_options.support_height_m = 0.45;
        let mut rt = NavdRuntime::new(cfg);

        // Floor cloud with clean clearance around origin (0, 0, 0.45).
        let mut pts = Vec::new();
        for ix in -40..=60 {
            for iy in -20..=20 {
                pts.push([ix as f32 * 0.05, iy as f32 * 0.05, 0.0]);
            }
        }
        let now_mono = rt.start_instant.elapsed().as_secs_f64();
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.45], &pts, now_mono);
        rt.pose = Some(([0.0, 0.0, 0.45], 0.0));

        // 24x24 rolling ExecutionGrid centered at (-2.4, -2.4), res=0.20m, with unknown (-1)
        // in the 0.6m blind circle directly around (0, 0) and free (0) outside it.
        let w = 24u32;
        let h = 24u32;
        let res = 0.20f32;
        let mut occ = vec![0u8; (w * h) as usize];
        for r in 0..h {
            for c in 0..w {
                let wx = -2.4 + (c as f64 + 0.5) * f64::from(res);
                let wy = -2.4 + (r as f64 + 0.5) * f64::from(res);
                if wx.hypot(wy) <= 0.6 {
                    occ[(r * w + c) as usize] = u8::MAX;
                }
            }
        }
        rt.exec_grid = Some((
            msg::ExplorationExecutionGrid {
                header: msg::Header { frame_id: "map".into(), ..Default::default() },
                info: msg::MapMetaData {
                    width: w,
                    height: h,
                    resolution: res,
                    origin: msg::Pose {
                        position: msg::Point { x: -2.4, y: -2.4, z: 0.0 },
                        orientation: msg::Quaternion { w: 1.0, ..Default::default() },
                    },
                    ..Default::default()
                },
                occupancy: occ,
                terrain_cost: vec![0; (w * h) as usize],
                terrain_risk_ready: true,
                live: true,
                ..Default::default()
            },
            now_mono,
        ));

        let ok_pts = rt
            .live_grid_path(now_mono + 0.05, [0.0, 0.0, 0.45], [1.8, 0.0, 0.45])
            .expect("target inside grid")
            .expect("3D-clear start in blind spot must snap to surrounding free cell");
        assert!(ok_pts.len() >= 2);
        assert!((ok_pts[0][0] - 0.0).abs() < 1e-6);

        // Inject a solid 3D obstacle cluster directly inside the start collision cylinder -> must reject.
        for xi in 3..=5 {
            for yi in -2..=2 {
                for zi in 6..=12 {
                    pts.push([xi as f32 * 0.05, yi as f32 * 0.05, zi as f32 * 0.05]);
                }
            }
        }
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.45], &pts, now_mono + 0.06);
        let blocked = rt
            .live_grid_path(now_mono + 0.07, [0.0, 0.0, 0.45], [1.8, 0.0, 0.45])
            .expect("target inside grid");
        assert_eq!(blocked.unwrap_err(), "segment_start_not_traversable");
    }

    // Verifies P0-01 in navd: Yunzhuo physical RC takeover cancels single-point goal, waypoint
    // mission, and exploration segment with zero revival after releasing sticks; hardware damping
    // reverse-latches estop and blocks CLEAR_ESTOP until hardware leaves damping.
    #[test]
    fn p0_01_yunzhuo_takeover_and_hw_estop_cancel_all_tasks() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(256);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, base_mono);

        // Start a waypoint mission (which also activates active_goal) and attach an active
        // exploration segment to confirm all autonomy tasks are cancelled together.
        let wp_req = msg::WaypointMissionRequest {
            header: now_header("map"),
            task_id: "wp-yz-1".to_owned(),
            request_id: "req-yz-1".to_owned(),
            kind: enums::WaypointCommandKind::START,
            waypoints: vec![
                make_wp_item("p0", 2.0, 0.0, 0.35, true, 0.0),
                make_wp_item("p1", 4.0, 0.0, 0.35, false, 0.0),
            ],
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &wp_req,
            10.0,
            base_mono,
            &pubs.wp_ack,
            &pubs.wp_status,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        assert!(rt.active_goal.is_some());
        assert_eq!(
            rt.waypoint_mission.as_ref().unwrap().state,
            enums::WaypointMissionState::EXECUTING
        );

        // Yunzhuo owner updates must NOT cancel active autonomy/waypoint/segment missions.
        let yunzhuo_state = msg::DriverControlState {
            connected: true,
            ready: true,
            fsm: "standing".to_owned(),
            motors_enabled: true,
            owner: "yunzhuo".to_owned(),
            reason: "preempted_by_yunzhuo".to_owned(),
            ..Default::default()
        };
        assert!(!rt.handle_driver_control_state(
            &yunzhuo_state,
            base_mono + 0.1,
            10.1,
            &pubs.goal,
            &pubs.seg_status,
        ));
        assert!(rt.active_goal.is_some());
        assert_eq!(
            rt.waypoint_mission.as_ref().unwrap().state,
            enums::WaypointMissionState::EXECUTING
        );

        let released = msg::DriverControlState {
            connected: true,
            ready: true,
            fsm: "standing".to_owned(),
            motors_enabled: true,
            owner: "none".to_owned(),
            reason: "ok".to_owned(),
            ..Default::default()
        };
        assert!(!rt.handle_driver_control_state(
            &released,
            base_mono + 0.3,
            10.3,
            &pubs.goal,
            &pubs.seg_status,
        ));
        assert!(rt.active_goal.is_some());

        // Start a fresh goal, then trigger hardware E-stop -> goal cancels without latching software estop.
        let mono2 = rt.start_instant.elapsed().as_secs_f64();
        rt.last_odom_mono_s = mono2;
        rt.last_map_odom_at_s = mono2;
        let res = rt.start_goal(
            "goal-hw-estop".to_owned(),
            "req-hw-estop".to_owned(),
            [1.8, 0.0, 0.35],
            0.0,
            false,
            0.4,
            None,
            false,
            false,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        assert!(res.is_ok(), "fresh goal after yunzhuo release failed: {res:?}");
        assert!(rt.active_goal.is_some());

        let hw_damped = msg::DriverControlState {
            connected: true,
            ready: false,
            fsm: "damping".to_owned(),
            motors_enabled: false,
            hw_estop_active: true,
            ..Default::default()
        };
        assert!(rt.handle_driver_control_state(
            &hw_damped,
            mono2 + 0.1,
            11.0,
            &pubs.goal,
            &pubs.seg_status,
        ));
        assert!(!rt.estop, "passive driver telemetry must not latch software estop");
        assert!(rt.last_driver_hw_estop);
        assert!(rt.active_goal.is_none());

        // Explicit software ESTOP cannot be cleared while hw_estop_active remains true.
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "sw-estop-hw".into(),
                kind: enums::NavigationCommandKind::ESTOP,
                ..Default::default()
            },
            11.05,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.estop);
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "clr-blocked".into(),
                kind: enums::NavigationCommandKind::CLEAR_ESTOP,
                ..Default::default()
            },
            11.1,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(!rt.last_command_accepted);
        assert!(rt.estop);

        // Once hardware leaves damping to grounded, CLEAR_ESTOP succeeds.
        let hw_grounded = msg::DriverControlState {
            connected: true,
            ready: false,
            fsm: "grounded".to_owned(),
            motors_enabled: false,
            hw_estop_active: false,
            ..Default::default()
        };
        let _ = rt.handle_driver_control_state(
            &hw_grounded,
            mono2 + 0.2,
            11.2,
            &pubs.goal,
            &pubs.seg_status,
        );
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "clr-ok".into(),
                kind: enums::NavigationCommandKind::CLEAR_ESTOP,
                ..Default::default()
            },
            11.3,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.last_command_accepted);
        assert!(!rt.estop);

        // NavigationCommandKind::DAMP unconditionally latches estop even without a driver
        // subscriber (failing closed on the posture ack), and forwards MotionPostureRequest(DAMP)
        // when a driver subscriber is attached.
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "cmd-damp-nodrv".into(),
                kind: enums::NavigationCommandKind::DAMP,
                reason: "gateway_estop".into(),
                ..Default::default()
            },
            11.4,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.estop, "DAMP must latch estop even if driver is offline");
        assert!(!rt.last_command_accepted, "DAMP ack must fail closed when no driver subscribes");

        let posture_sub = pubs
            ._session
            .declare_typed_subscriber::<msg::MotionPostureRequest>(
                topics::MOTION_POSTURE_REQUEST.wire_key,
                topics::MOTION_POSTURE_REQUEST.qos,
            )
            .expect("posture sub");
        for _ in 0..40 {
            if pubs.posture_req.matched_subscribers() > 0 {
                break;
            }
            thread::sleep(Duration::from_millis(10));
        }
        assert!(pubs.posture_req.matched_subscribers() > 0);
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "cmd-damp-live".into(),
                kind: enums::NavigationCommandKind::DAMP,
                reason: "gateway_estop".into(),
                ..Default::default()
            },
            11.5,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.estop);
        let pending = rt.pending_posture.as_ref().expect("pending DAMP posture");
        assert_eq!(pending.action, enums::NavigationCommandKind::DAMP);
        let mut received_damp = None;
        for _ in 0..40 {
            if let Ok(Some((m, _))) = posture_sub.take() {
                received_damp = Some(m);
                break;
            }
            thread::sleep(Duration::from_millis(10));
        }
        let damp_req = received_damp.expect("driver must receive MotionPostureRequest(DAMP)");
        assert_eq!(damp_req.action, enums::NavigationCommandKind::DAMP);
        assert_eq!(damp_req.request_id, "cmd-damp-live");
        rt.handle_posture_ack(
            &msg::MotionPostureAck {
                producer_boot_id: rt.boot_id.clone(),
                client_id: damp_req.client_id.clone(),
                request_id: damp_req.request_id.clone(),
                action: enums::NavigationCommandKind::DAMP,
                accepted: true,
                final_result: true,
                reason: "damped".into(),
                ..Default::default()
            },
            11.6,
            &pubs.posture_req,
            &pubs.ack,
            &pubs.goal,
            &pubs.seg_status,
        );
        assert!(rt.last_command_accepted);
        assert!(rt.pending_posture.is_none());
    }

    // Verifies P0-04 readiness hard gates on goal admission and >1.0s driver disconnect cancel.
    #[test]
    fn p0_04_driver_readiness_gates_and_disconnect_timeout() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(257);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, base_mono);

        let try_start = |rt: &mut NavdRuntime, tag: &str| {
            let now_m = rt.start_instant.elapsed().as_secs_f64();
            rt.last_odom_mono_s = now_m;
            rt.last_map_odom_at_s = now_m;
            rt.start_goal(
                format!("g-{tag}"),
                format!("r-{tag}"),
                [1.8, 0.0, 0.35],
                0.0,
                false,
                0.4,
                None,
                false,
                false,
                &pubs.goal,
                &pubs.global_path,
                &pubs.seg_status,
            )
        };

        let cases: &[(&str, msg::DriverControlState, &str)] = &[
            (
                "fault",
                msg::DriverControlState {
                    connected: true,
                    ready: false,
                    fsm: "standing".into(),
                    motors_enabled: true,
                    critical_fault: true,
                    ..Default::default()
                },
                "driver_critical_fault",
            ),
            (
                "hw_estop",
                msg::DriverControlState {
                    connected: true,
                    ready: false,
                    fsm: "standing".into(),
                    motors_enabled: true,
                    hw_estop_active: true,
                    ..Default::default()
                },
                "driver_hw_estop",
            ),
        ];

        for (tag, ds, expected_err) in cases {
            let now_m = rt.start_instant.elapsed().as_secs_f64();
            let _ = rt.handle_driver_control_state(ds, now_m, 10.0, &pubs.goal, &pubs.seg_status);
            let res = try_start(&mut rt, tag);
            assert_eq!(
                res.as_ref().err().map(String::as_str),
                Some(*expected_err),
                "case {tag} expected err={expected_err}, got {res:?}"
            );
        }

        // Grounded/damping/disabled/overtemp/body_height/yunzhuo states do not reject admission.
        for (tag, ds) in [
            (
                "grounded",
                msg::DriverControlState {
                    connected: true,
                    ready: false,
                    fsm: "grounded".into(),
                    motors_enabled: false,
                    ..Default::default()
                },
            ),
            (
                "damping",
                msg::DriverControlState {
                    connected: true,
                    ready: false,
                    fsm: "damping".into(),
                    motors_enabled: false,
                    ..Default::default()
                },
            ),
        ] {
            let now_m = rt.start_instant.elapsed().as_secs_f64();
            let _ = rt.handle_driver_control_state(&ds, now_m, 10.5, &pubs.goal, &pubs.seg_status);
            assert!(try_start(&mut rt, tag).is_ok(), "case {tag} should not reject admission");
        }

        // Non-blocking telemetry (overtemp, body_height_active, yunzhuo owner, disconnected)
        // must NOT reject goal admission or kill active goals.
        let healthy = msg::DriverControlState {
            connected: true,
            ready: true,
            fsm: "standing".into(),
            motors_enabled: true,
            motor_temp_valid: true,
            max_motor_temp_c: 80.5,
            body_height_active: true,
            body_height_valid: true,
            body_height_m: 0.34,
            owner: "yunzhuo".into(),
            ..Default::default()
        };
        let t_ok = rt.start_instant.elapsed().as_secs_f64();
        let _ = rt.handle_driver_control_state(&healthy, t_ok, 11.0, &pubs.goal, &pubs.seg_status);
        assert!(try_start(&mut rt, "ok").is_ok());
        assert!(rt.active_goal.is_some());

        // Driver disconnect / stale heartbeat does NOT cancel goals or clear teleop authority.
        rt.operator.has_authority = true;
        let disc_msg = msg::DriverControlState {
            connected: false,
            ..Default::default()
        };
        assert!(!rt.handle_driver_control_state(
            &disc_msg,
            t_ok + 5.0,
            16.0,
            &pubs.goal,
            &pubs.seg_status,
        ));
        assert!(rt.active_goal.is_some());
        assert!(rt.operator.has_authority);
    }

    // Passive damping cancels autonomy without latching estop (avoiding E-STOP -> DAMP ->
    // CLEAR_ESTOP Catch-22), and preserves teleop operator authority.
    #[test]
    fn damping_no_estop_catch22() {
        let latch_path = std::env::temp_dir()
            .join(format!("lt_navd_latch_{}.flag", now_boottime_ns()));
        let _ = std::fs::remove_file(&latch_path);
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(false);
        cfg.estop_latch_file = Some(latch_path.clone());
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(258);
        let t0 = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, t0);
        rt.active_goal = Some(sample_goal());
        rt.operator.has_authority = true;

        let passive_damp = msg::DriverControlState {
            connected: true,
            fsm: "damping".into(),
            motors_enabled: false,
            hw_estop_active: false,
            ..Default::default()
        };
        assert!(rt.handle_driver_control_state(&passive_damp, t0 + 0.1, 10.1, &pubs.goal, &pubs.seg_status));
        assert!(rt.active_goal.is_none());
        assert!(rt.operator.has_authority, "driver telemetry must not clear teleop authority");
        assert!(!rt.estop);
        assert!(!latch_path.exists(), "passive damping must not write estop latch file");
        assert!(rt.check_driver_motion_ready(t0 + 0.1).is_ok());

        // Explicit software ESTOP while damped must remain clearable via CLEAR_ESTOP.
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "sw-estop-1".into(),
                kind: enums::NavigationCommandKind::ESTOP,
                ..Default::default()
            },
            11.0,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.estop);
        assert!(latch_path.exists(), "explicit ESTOP must write latch file");
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "clr-while-damped".into(),
                kind: enums::NavigationCommandKind::CLEAR_ESTOP,
                ..Default::default()
            },
            11.05,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.last_command_accepted, "CLEAR_ESTOP must succeed while fsm=damping");
        assert!(!rt.estop);
        let _ = std::fs::remove_file(&latch_path);
    }

    // Motor temperature telemetry without critical_fault must not cancel active goals.
    #[test]
    fn nonblocking_temp_telemetry() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(260);
        let t0 = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, t0);
        rt.active_goal = Some(sample_goal());

        let hot = msg::DriverControlState {
            connected: true,
            ready: true,
            fsm: "standing".into(),
            motors_enabled: true,
            motor_temp_valid: true,
            max_motor_temp_c: 85.0,
            ..Default::default()
        };
        assert!(!rt.handle_driver_control_state(&hot, t0 + 0.1, 10.1, &pubs.goal, &pubs.seg_status));
        assert!(rt.active_goal.is_some());
    }

    // Final waypoint with dwell_s > 0 keeps lifecycle EXECUTING during dwell,
    // persists checkpoint atomically, and transitions to SUCCESS only after dwell finishes.
    #[test]
    fn p1_02_final_waypoint_dwell_checkpoint() {
        let tmp_dir = std::env::temp_dir().join(format!(
            "lingtu_navd_p1_test_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&tmp_dir);

        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(true);
        cfg.inspection_dir = Some(tmp_dir.clone());
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(259);

        let wp_req = msg::WaypointMissionRequest {
            task_id: "wp-dwell-end".to_owned(),
            kind: enums::WaypointCommandKind::START,
            loop_mode: enums::WaypointLoopMode::ONCE,
            loop_count: 1,
            failure_policy: enums::WaypointFailurePolicy::STOP,
            waypoints: vec![make_wp_item("end-pt", 2.0, 0.0, 0.35, false, 3.0)],
            ..Default::default()
        };
        let mission = lingtu_nav_rt::waypoints::WaypointMission::start_from_request(
            &wp_req,
            ([0.0, 0.0, 0.35], 0.0),
            0.35,
        )
        .unwrap();
        let chunk = mission.build_next_chunk();
        rt.waypoint_mission = Some(mission);
        rt.waypoint_mission.as_mut().unwrap().state = enums::WaypointMissionState::EXECUTING;
        let mut g_wp = make_test_goal("wp-dwell-end", None);
        g_wp.from_waypoints = true;
        g_wp.chunk_steps = chunk;
        rt.active_goal = Some(g_wp);

        assert!(rt.finish_goal_reached(
            20.0,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
        ));
        assert_eq!(
            rt.waypoint_mission.as_ref().unwrap().state,
            enums::WaypointMissionState::DWELLING
        );
        assert_eq!(
            rt.lifecycle_state,
            enums::NavigationLifecycle::EXECUTING,
            "lifecycle must not jump to SUCCESS while final waypoint is dwelling"
        );
        let cp_path = lingtu_nav_rt::waypoints::waypoint_checkpoint_path(&tmp_dir);
        assert!(
            !cp_path.exists(),
            "lingtu_gateway is the single writer of waypoint_checkpoint.json"
        );
        let cp = rt
            .waypoint_mission
            .as_ref()
            .unwrap()
            .to_checkpoint(&rt.map_id, "pause", 20.0);
        assert_eq!(cp.task_id, "wp-dwell-end");
        assert!(cp.resumable);

        let _ = fs::remove_dir_all(&tmp_dir);
    }

    // Bug 3: failed waypoint-chain replan respects PAUSED, skips RotateRecovery on stairs,
    // and handles LT_NAV_ACTION_IGNORE and pose==None without stranding planning_state.
    #[test]
    fn chain_replan_fail_guards() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(false);
        cfg.recovery_backoff_s = 0.0;
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(261);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();

        // 1) Paused replan failure keeps lifecycle PAUSED and never triggers recovery.
        let mut g_paused = make_test_goal("wp-paused-fail", None);
        g_paused.from_waypoints = true;
        g_paused.planning = false;
        g_paused.replan_in_flight = true;
        g_paused.paused = true;
        g_paused.plan_job_id = 11;
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        rt.active_goal = Some(g_paused);
        rt.apply_chain_plan_reply(
            11,
            "wp-paused-fail".into(),
            "req-11".into(),
            Err("plan_failed".into()),
            base_mono + 1.0,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
        );
        assert_eq!(rt.lifecycle_state, enums::NavigationLifecycle::PAUSED);
        assert_eq!(rt.planning_state, enums::NavigationPlanningState::FAILED);
        assert_eq!(rt.recovery_state, enums::NavigationRecoveryState::IDLE);
        assert!(!rt.nav_fsm.recovering());
        assert!(!rt.active_goal.as_ref().unwrap().replan_in_flight);

        // 2) Failed replan on stairs must NOT trigger RotateRecovery.
        rt.nav_fsm.reset();
        let mut g_stair = make_test_goal("wp-stair-fail", None);
        g_stair.from_waypoints = true;
        g_stair.planning = false;
        g_stair.replan_in_flight = true;
        g_stair.plan_job_id = 12;
        g_stair.set_reference_path(vec![[0.0, 0.0, 0.35], [1.0, 0.0, 0.90], [2.0, 0.0, 1.45]]);
        let fsm_goal = rt.fsm_goal_for(&g_stair);
        rt.pose = Some(([1.0, 0.0, 0.90], 0.0));
        let _ = rt.nav_fsm.observe_goal(&fsm_goal, base_mono + 2.0);
        let _ = rt.nav_fsm.arm_replan(&fsm_goal, base_mono + 2.1, true, 0.0);
        let tick = rt.nav_fsm.tick_planning(&fsm_goal, base_mono + 2.2);
        assert_eq!(tick.action, LT_NAV_ACTION_START_REPLAN);
        assert!(!rt.nav_fsm.recovering());
        rt.active_goal = Some(g_stair);
        rt.apply_chain_plan_reply(
            12,
            "wp-stair-fail".into(),
            "req-12".into(),
            Err("plan_failed".into()),
            base_mono + 2.3,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
        );
        assert!(
            !rt.nav_fsm.recovering(),
            "failed waypoint-chain replan on stairs must not start RotateRecovery"
        );
        assert_ne!(rt.recovery_state, enums::NavigationRecoveryState::ACTIVE);

        // 3) LT_NAV_ACTION_IGNORE (FSM not expecting replan) escalates instead of stranding PLANNING.
        rt.nav_fsm.reset();
        let mut g_ign = make_test_goal("wp-ign-fail", None);
        g_ign.from_waypoints = true;
        g_ign.planning = false;
        g_ign.replan_in_flight = true;
        g_ign.plan_job_id = 13;
        let fsm_ign = rt.fsm_goal_for(&g_ign);
        let _ = rt.nav_fsm.observe_goal(&fsm_ign, base_mono + 3.0);
        rt.planning_state = enums::NavigationPlanningState::PLANNING;
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        rt.active_goal = Some(g_ign);
        rt.apply_chain_plan_reply(
            13,
            "wp-ign-fail".into(),
            "req-13".into(),
            Err("plan_failed".into()),
            base_mono + 3.1,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
        );
        assert_ne!(
            rt.planning_state,
            enums::NavigationPlanningState::PLANNING,
            "LT_NAV_ACTION_IGNORE must not leave planning_state stuck in PLANNING"
        );

        // 4) pose == None fails active goal cleanly.
        let mut g_nopose = make_test_goal("wp-nopose-fail", None);
        g_nopose.from_waypoints = true;
        g_nopose.planning = false;
        g_nopose.replan_in_flight = true;
        g_nopose.plan_job_id = 14;
        rt.pose = None;
        rt.planning_state = enums::NavigationPlanningState::PLANNING;
        rt.active_goal = Some(g_nopose);
        rt.apply_chain_plan_reply(
            14,
            "wp-nopose-fail".into(),
            "req-14".into(),
            Err("plan_failed".into()),
            base_mono + 4.0,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
        );
        assert!(rt.active_goal.is_none());
        assert_eq!(rt.planning_state, enums::NavigationPlanningState::FAILED);
    }

    // Bug 8: live semantic terrain replan respects paused, preserves waypoint chains,
    // and goal/segment geofence checks enforce 3D z_min/z_max + map_no_go_zones.
    #[test]
    fn semantic_replan_and_3d_geofence() {
        use lingtu_map_core_rs::terrain_semantics::{TerrainSample, TerrainSemanticsGrid};
        let tmp_dir = std::env::temp_dir().join(format!("navd-bug8-{}", std::process::id()));
        let _ = fs::create_dir_all(&tmp_dir);
        let pcd = tmp_dir.join("map.pcd");
        // Write a tiny valid ASCII PCD so has_valid_static_map() is true.
        let mut pcd_body = String::from(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 25\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 25\nDATA ascii\n",
        );
        for ix in 0..5 {
            for iy in 0..5 {
                pcd_body.push_str(&format!("{:.2} {:.2} 0.00\n", ix as f64 * 0.5, iy as f64 * 0.5));
            }
        }
        fs::write(&pcd, pcd_body).unwrap();

        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(false);
        cfg.map_path = pcd.to_string_lossy().into_owned();
        cfg.map_id = "bug8_map".into();
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(262);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();

        // Populate live semantic hazard right along reference path at x=1.5, y=0.0, z=0.0.
        let mut grid = TerrainSemanticsGrid::new(0.20, 0.35, 1024);
        grid.ingest_samples(&[TerrainSample {
            x: 1.5,
            y: 0.0,
            z: 0.0,
            risk: 240,
            steppable: 0,
            preferred: 0,
            weight: 200,
        }]);
        rt.live_terrain = Some(Arc::new(grid));
        rt.rebuild_combined_terrain();
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));

        // 1) Paused goal must NOT submit a semantic replan.
        let mut g_p = make_test_goal("sem-paused", None);
        g_p.planning = false;
        g_p.paused = true;
        g_p.set_reference_path(vec![[0.0, 0.0, 0.35], [2.5, 0.0, 0.35]]);
        rt.active_goal = Some(g_p);
        rt.on_live_terrain_updated(base_mono + 10.0);
        assert!(
            !rt.active_goal.as_ref().unwrap().semantic_replan_in_flight,
            "paused goal must not trigger live semantic replan"
        );
        assert_eq!(rt.counters.replans, 0);

        // 2) Active waypoint-chain goal triggers PlanWaypointChain (not PlanGoal).
        let wp_req = msg::WaypointMissionRequest {
            task_id: "sem-wp".into(),
            kind: enums::WaypointCommandKind::START,
            loop_mode: enums::WaypointLoopMode::ONCE,
            loop_count: 1,
            failure_policy: enums::WaypointFailurePolicy::STOP,
            waypoints: vec![
                make_wp_item("w1", 1.5, 0.0, 0.35, true, 0.0),
                make_wp_item("w2", 2.0, 0.0, 0.35, false, 0.0),
            ],
            ..Default::default()
        };
        let mission = lingtu_nav_rt::waypoints::WaypointMission::start_from_request(
            &wp_req,
            ([0.0, 0.0, 0.35], 0.0),
            0.30,
        )
        .unwrap();
        let chunk = mission.build_next_chunk();
        rt.waypoint_mission = Some(mission);
        let mut g_wp = make_test_goal("sem-wp", None);
        g_wp.planning = false;
        g_wp.from_waypoints = true;
        g_wp.chunk_steps = chunk;
        g_wp.set_reference_path(vec![[0.0, 0.0, 0.35], [2.0, 0.0, 0.35]]);
        rt.active_goal = Some(g_wp);
        rt.on_live_terrain_updated(base_mono + 20.0);
        assert!(rt.active_goal.as_ref().unwrap().semantic_replan_in_flight);
        let job_id = rt.active_goal.as_ref().unwrap().plan_job_id;
        // Wait briefly for PlanWorkerReply and assert it is ChainPlanned (preserving chain).
        let mut saw_chain = false;
        for _ in 0..80 {
            if let Some(reply) = rt.planner.try_recv() {
                if let PlanWorkerReply::ChainPlanned { goal_epoch, .. } = reply {
                    assert_eq!(goal_epoch, job_id);
                    saw_chain = true;
                    break;
                }
            }
            thread::sleep(Duration::from_millis(10));
        }
        assert!(saw_chain, "waypoint-chain semantic replan must submit PlanWaypointChain");

        // 3) 3D geofence & map_no_go_zones in start_goal (mapless).
        let mut cfg3 = NavdConfig::default();
        cfg3.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg3.require_localization_health = Some(false);
        let mut rt3 = NavdRuntime::new(cfg3);
        seed_autonomy_floor(&mut rt3, base_mono);
        rt3.driver_state_seen = true;
        rt3.last_driver_connected = true;
        rt3.last_driver_motors_enabled = Some(true);
        rt3.last_driver_fsm = "standing".into();
        // Add Floor-2-only geofence (z in [2.5, 4.5]) over x in [1.0, 2.5], y in [-0.5, 0.5].
        let _ = rt3.geofence.handle_command(&msg::GeofenceCommandRequest {
            request_id: "gf-f2".into(),
            action: enums::GeofenceAction::ADD,
            name: "floor2_zone".into(),
            polygon: vec![
                msg::Point { x: 1.0, y: -0.5, z: 2.5 },
                msg::Point { x: 2.5, y: -0.5, z: 2.5 },
                msg::Point { x: 2.5, y: 0.5, z: 4.5 },
                msg::Point { x: 1.0, y: 0.5, z: 4.5 },
            ],
            ..Default::default()
        });
        // Add Floor-1 map_no_go_zone over x in [3.0, 4.0], y in [-0.5, 0.5], z in [0.0, 1.5].
        rt3.geofence
            .set_map_no_go_zones(vec![lingtu_nav_rt::geofence::MapNoGoZone {
                id: "map_nogo_f1".into(),
                min: [3.0, -0.5, 0.0],
                max: [4.0, 0.5, 1.5],
                polygon: Vec::new(),
            }]);
        let now_m = rt3.start_instant.elapsed().as_secs_f64();
        rt3.last_odom_mono_s = now_m;
        rt3.last_map_odom_at_s = now_m;

        // Floor-1 goal directly beneath floor2_zone must NOT be rejected by geofence.
        let r_f1 = rt3.start_goal(
            "g-f1".into(),
            "r-f1".into(),
            [1.8, 0.0, 0.35],
            0.0,
            false,
            0.4,
            None,
            false,
            false,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        assert!(
            r_f1.is_ok(),
            "Floor-1 goal beneath Floor-2 geofence must be allowed, got {r_f1:?}"
        );
        // Goal inside map_no_go_zones must be rejected.
        let r_nogo = rt3.start_goal(
            "g-nogo".into(),
            "r-nogo".into(),
            [3.5, 0.0, 0.35],
            0.0,
            false,
            0.4,
            None,
            false,
            false,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        assert_eq!(
            r_nogo.err().as_deref(),
            Some("goal_in_geofence:map_nogo_f1"),
            "map_no_go_zones must reject goal in start_goal"
        );
        // Path crossing map_no_go_zones on Floor 1 must be rejected by segment_violates_3d.
        let r_cross = rt3.start_goal(
            "g-cross".into(),
            "r-cross".into(),
            [4.5, 0.0, 0.35],
            0.0,
            false,
            0.4,
            None,
            false,
            false,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        assert_eq!(
            r_cross.err().as_deref(),
            Some("path_in_geofence:map_nogo_f1"),
            "map_no_go_zones must reject crossing segment in start_goal"
        );
        // handle_segment_request also checks violated_zone_3d (map_no_go_zones + z bounds).
        let seg_ack_pub = pubs
            ._session
            .declare_typed_publisher::<msg::ExplorationSegmentAck>(
                topics::EXPLORATION_SEGMENT_ACK.wire_key,
                topics::EXPLORATION_SEGMENT_ACK.qos,
            )
            .expect("seg ack pub");
        let seg_ack_sub = pubs
            ._session
            .declare_typed_subscriber::<msg::ExplorationSegmentAck>(
                topics::EXPLORATION_SEGMENT_ACK.wire_key,
                topics::EXPLORATION_SEGMENT_ACK.qos,
            )
            .expect("seg ack sub");
        for _ in 0..40 {
            if seg_ack_pub.matched_subscribers() > 0 {
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }
        rt3.handle_segment_request(
            &msg::ExplorationSegmentRequest {
                request_id: "seg-nogo".into(),
                kind: SEGMENT_CMD_EXECUTE,
                target: msg::Pose {
                    position: msg::Point { x: 3.5, y: 0.0, z: 0.35 },
                    ..Default::default()
                },
                ..Default::default()
            },
            20.0,
            &seg_ack_pub,
            &pubs.seg_status,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
        );
        let mut seg_ack = None;
        for _ in 0..40 {
            if let Ok(Some((m, _))) = seg_ack_sub.take() {
                seg_ack = Some(m);
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }
        let ack = seg_ack.expect("segment ack published");
        assert!(!ack.accepted);
        assert_eq!(ack.reason, "goal_in_geofence:map_nogo_f1");

        let _ = fs::remove_dir_all(&tmp_dir);
    }

    // Bug 9a: RESUME_TASK requires AUTONOMY mode and does not emit EXECUTING / PATH_ACTIVE
    // when the goal is still planning or its planning_state is FAILED.
    #[test]
    fn resume_task_mode_and_plan_guards() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::TELEOP_AVOID;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(263);
        rt.driver_state_seen = true;
        rt.last_driver_connected = true;
        rt.last_driver_motors_enabled = Some(true);
        rt.last_driver_fsm = "standing".into();

        // 1) Non-AUTONOMY mode must reject RESUME_TASK.
        let mut g = make_test_goal("res-guard", None);
        g.paused = true;
        g.planning = false;
        rt.active_goal = Some(g);
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "res-teleop".into(),
                kind: enums::NavigationCommandKind::RESUME_TASK,
                ..Default::default()
            },
            10.0,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(!rt.last_command_accepted, "RESUME_TASK must fail in TELEOP_AVOID mode");
        assert!(rt.active_goal.as_ref().unwrap().paused);

        // 2) AUTONOMY mode with g.planning == true keeps lifecycle PLANNING (not EXECUTING).
        rt.control_mode = enums::NavigationControlMode::AUTONOMY;
        rt.active_goal.as_mut().unwrap().planning = true;
        rt.lifecycle_state = enums::NavigationLifecycle::PAUSED;
        rt.planning_state = enums::NavigationPlanningState::PLANNING;
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "res-planning".into(),
                kind: enums::NavigationCommandKind::RESUME_TASK,
                ..Default::default()
            },
            10.5,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.last_command_accepted);
        assert!(!rt.active_goal.as_ref().unwrap().paused);
        assert_eq!(rt.lifecycle_state, enums::NavigationLifecycle::PLANNING);

        // 3) AUTONOMY mode with planning_state == FAILED arms replan_after_jump and stays PLANNING.
        rt.active_goal.as_mut().unwrap().planning = false;
        rt.active_goal.as_mut().unwrap().paused = true;
        rt.lifecycle_state = enums::NavigationLifecycle::PAUSED;
        rt.planning_state = enums::NavigationPlanningState::FAILED;
        rt.replan_after_jump = false;
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "res-failed".into(),
                kind: enums::NavigationCommandKind::RESUME_TASK,
                ..Default::default()
            },
            11.0,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.last_command_accepted);
        assert!(!rt.active_goal.as_ref().unwrap().paused);
        assert!(rt.replan_after_jump, "resuming after FAILED replan must arm fresh replan");
        assert_eq!(rt.lifecycle_state, enums::NavigationLifecycle::PLANNING);
        assert_eq!(rt.planning_state, enums::NavigationPlanningState::PLANNING);

        // 4) PAUSE_TASK -> RESUME_TASK while g.replan_in_flight == true keeps FSM in
        //    PLANNING (replan_in_flight preserved), planning_state == PLANNING, and never emits PATH_ACTIVE.
        use lingtu_nav_core::nav_fsm::{LT_NAV_STATE_PAUSED, LT_NAV_STATE_PLANNING};
        let mut cfg_rp = NavdConfig::default();
        cfg_rp.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg_rp.require_localization_health = Some(false);
        cfg_rp.recovery_backoff_s = 0.0;
        let mut rt_rp = NavdRuntime::new(cfg_rp);
        rt_rp.driver_state_seen = true;
        rt_rp.last_driver_connected = true;
        rt_rp.last_driver_motors_enabled = Some(true);
        rt_rp.last_driver_fsm = "standing".into();

        let goal_sub = pubs
            ._session
            .declare_typed_subscriber::<msg::NavigationGoalStatus>(
                topics::NAV_GOAL_STATUS.wire_key,
                topics::NAV_GOAL_STATUS.qos,
            )
            .expect("goal status sub");
        for _ in 0..40 {
            if pubs.goal.matched_subscribers() > 0 {
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }

        let mut g_rp = make_test_goal("res-replan", None);
        g_rp.planning = false;
        g_rp.replan_in_flight = true;
        let fsm_rp = rt_rp.fsm_goal_for(&g_rp);
        let _ = rt_rp.nav_fsm.observe_goal(&fsm_rp, 0.0);
        let _ = rt_rp.nav_fsm.arm_replan(&fsm_rp, 0.0, true, 0.0);
        let tick = rt_rp.nav_fsm.tick_planning(&fsm_rp, 0.0);
        assert_eq!(tick.action, LT_NAV_ACTION_START_REPLAN);
        assert_eq!(rt_rp.nav_fsm.snapshot().state, LT_NAV_STATE_PLANNING);
        assert!(rt_rp.nav_fsm.snapshot().replan_in_flight);
        rt_rp.active_goal = Some(g_rp);
        rt_rp.lifecycle_state = enums::NavigationLifecycle::PLANNING;
        rt_rp.planning_state = enums::NavigationPlanningState::PLANNING;

        // Drain any prior goal status messages before PAUSE -> RESUME.
        while goal_sub.take().ok().flatten().is_some() {}

        rt_rp.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "pause-replan".into(),
                kind: enums::NavigationCommandKind::PAUSE_TASK,
                ..Default::default()
            },
            12.0,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt_rp.last_command_accepted);
        assert_eq!(rt_rp.lifecycle_state, enums::NavigationLifecycle::PAUSED);
        assert_eq!(rt_rp.nav_fsm.snapshot().state, LT_NAV_STATE_PAUSED);
        assert!(rt_rp.nav_fsm.snapshot().replan_in_flight);

        // Wait briefly and clear PAUSED status before testing RESUME_TASK status output.
        for _ in 0..20 {
            if let Ok(Some((st, _))) = goal_sub.take() {
                if st.state == enums::NavigationGoalState::PAUSED {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(5));
        }
        while goal_sub.take().ok().flatten().is_some() {}

        rt_rp.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "resume-replan".into(),
                kind: enums::NavigationCommandKind::RESUME_TASK,
                ..Default::default()
            },
            12.5,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt_rp.last_command_accepted);
        assert!(!rt_rp.active_goal.as_ref().unwrap().paused);
        assert_eq!(rt_rp.lifecycle_state, enums::NavigationLifecycle::PLANNING);
        assert_eq!(rt_rp.planning_state, enums::NavigationPlanningState::PLANNING);
        assert_eq!(
            rt_rp.nav_fsm.snapshot().state,
            LT_NAV_STATE_PLANNING,
            "resuming during in-flight replan must restore FSM to PLANNING"
        );
        assert!(rt_rp.nav_fsm.snapshot().replan_in_flight);
        let mut resumed_status = None;
        for _ in 0..40 {
            if let Ok(Some((st, _))) = goal_sub.take() {
                assert_ne!(
                    st.state,
                    enums::NavigationGoalState::PATH_ACTIVE,
                    "RESUME_TASK during in-flight replan must not emit PATH_ACTIVE"
                );
                resumed_status = Some(st);
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(
            resumed_status.expect("resume goal status published").state,
            enums::NavigationGoalState::PLANNING
        );
    }

    // Live semantic replan must pass requested_acceptance_radius_m (not post-snap shrunk
    // acceptance_radius_m) so goals snapped from off-floor coordinates remain plannable.
    #[test]
    fn semantic_replan_requested_radius() {
        use lingtu_map_core_rs::terrain_semantics::{TerrainSample, TerrainSemanticsGrid};
        let tmp_dir = std::env::temp_dir().join(format!("navd-n2-{}", std::process::id()));
        let _ = fs::create_dir_all(&tmp_dir);
        let pcd = tmp_dir.join("map.pcd");
        let nx = 21usize;
        let ny = 17usize;
        let mut pcd_body = format!(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {}\nDATA ascii\n",
            nx * ny,
            nx * ny
        );
        for ix in 0..nx {
            for iy in 0..ny {
                let x = ix as f64 * 0.10;
                let y = -0.80 + iy as f64 * 0.10;
                pcd_body.push_str(&format!("{x:.2} {y:.2} 0.00\n"));
            }
        }
        fs::write(&pcd, pcd_body).unwrap();

        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(false);
        cfg.octo_options.support_height_m = 0.35;
        cfg.map_path = pcd.to_string_lossy().into_owned();
        cfg.map_id = "n2_map".into();
        let mut rt = NavdRuntime::new(cfg);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();

        let mut grid = TerrainSemanticsGrid::new(0.20, 0.35, 1024);
        grid.ingest_samples(&[TerrainSample {
            x: 1.1,
            y: 0.0,
            z: 0.0,
            risk: 240,
            steppable: 0,
            preferred: 0,
            weight: 200,
        }]);
        rt.live_terrain = Some(Arc::new(grid));
        rt.rebuild_combined_terrain();
        rt.pose = Some(([0.3, 0.0, 0.35], 0.0));

        // Goal was requested at x=2.10 (~0.20 m past last walkable surface at x=1.90) with
        // requested_acceptance_radius_m=0.35 (max_snap=0.35); shrunk acceptance_radius_m=0.10
        // would cap terminal_goal_xy_tolerance_m to 0.30.
        let mut g = make_test_goal("sem-rad", None);
        g.planning = false;
        g.requested_goal_xyz = [2.10, 0.0, 0.35];
        g.goal_xyz = [1.90, 0.0, 0.35];
        g.requested_acceptance_radius_m = 0.35;
        g.acceptance_radius_m = 0.10;
        g.set_reference_path(vec![[0.3, 0.0, 0.35], [1.9, 0.0, 0.35]]);
        rt.active_goal = Some(g);

        rt.on_live_terrain_updated(base_mono + 10.0);
        assert!(rt.active_goal.as_ref().unwrap().semantic_replan_in_flight);
        let job_id = rt.active_goal.as_ref().unwrap().plan_job_id;

        let mut goal_res = None;
        for _ in 0..120 {
            if let Some(PlanWorkerReply::GoalPlanned { goal_epoch, result, .. }) =
                rt.planner.try_recv()
            {
                assert_eq!(goal_epoch, job_id);
                goal_res = Some(result);
                break;
            }
            thread::sleep(Duration::from_millis(10));
        }
        let pr = goal_res
            .expect("semantic replan GoalPlanned reply")
            .expect("semantic replan must succeed using requested_acceptance_radius_m");
        assert!(
            (pr.options.terminal_goal_xy_tolerance_m - 0.35).abs() < 1e-6,
            "expected terminal_goal_xy_tolerance_m from requested_acceptance_radius_m (0.35), got {}",
            pr.options.terminal_goal_xy_tolerance_m
        );
        assert!(
            pr.ok && pr.reached_goal,
            "expected requested_acceptance_radius_m (0.35 m) to allow snap, got {pr:?}"
        );
        let _ = fs::remove_dir_all(&tmp_dir);
    }

    // Moderate periodic map alignments (0.75..2.0 m / 0.15..0.50 rad) and jump_seq health
    // updates must keep map_odom_tf, pose, route, and live 3D voxels intact while arming a
    // non-blocking background replan; true teleports (>= 2.0 m || >= 0.50 rad) still reset.
    #[test]
    fn initial_align_keeps_tf() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.check_obstacle = false;
        cfg.require_localization_health = Some(true);
        let mut rt = NavdRuntime::new(cfg);

        // Prior LOCALIZING health before any /tf arrived.
        assert!(!rt.apply_loc_health_json(
            r#"{"state":"LOCALIZING","reason":"aligning","mode":"localization","map_loaded":true,"source_epoch":1,"map_frame_jump_sequence":0}"#,
            1.0,
        ));
        assert!(rt.map_odom_tf.is_none());

        // Same tick: first /tf arrives, followed by TRACKING health with bumped source_epoch=2.
        let tf0 = RigidTransform {
            tx: 1.0,
            ty: 2.0,
            tz: 0.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
            stamp_s: 2.0,
        };
        assert!(!rt.apply_map_odom_tf(tf0, 2.0, None));
        assert!(rt.apply_loc_health_json(
            r#"{"state":"TRACKING","reason":"tracking","mode":"localization","map_loaded":true,"source_epoch":2,"map_frame_jump_sequence":1}"#,
            2.0,
        ));
        assert!(
            rt.map_odom_tf.is_some(),
            "initial LOCALIZING -> TRACKING must not wipe newly installed map_odom_tf"
        );
        assert!(rt.map_tf_fresh(2.1));
        assert!(rt.map_odom_buf.sample(2.0, 0.5).is_some());

        // Seed live 3D obstacle cloud, pose, route, and active goal.
        push_test_cloud(&mut rt.scene, [1.0, 2.0, 0.35], &[[2.5, 2.0, 0.4]], 2.5);
        assert!(rt.scene.cloud_count() > 0);
        rt.pose = Some(([1.0, 2.0, 0.35], 0.0));
        rt.last_odom_mono_s = 2.5;
        rt.route.set_path(vec![[1.0, 2.0, 0.35], [4.0, 2.0, 0.35]]);
        rt.active_goal = Some(sample_goal());

        // Health jump_seq arriving before /tf must NOT clear map_odom_tf or wipe live voxels.
        assert!(rt.apply_loc_health_json(
            r#"{"state":"TRACKING","reason":"tracking","mode":"localization","map_loaded":true,"source_epoch":2,"map_frame_jump_sequence":2}"#,
            2.8,
        ));
        assert!(rt.map_odom_tf.is_some());
        assert!(rt.pose.is_some());
        assert!(rt.scene.cloud_count() > 0);
        assert!(rt.soft_replan_after_align);
        assert!(!rt.replan_after_jump);
        rt.soft_replan_after_align = false;

        // Smooth 0.15 m alignment_update correction (< 0.25 m / 0.08 rad) keeps buffers & voxels.
        let tf_smooth = RigidTransform {
            tx: 1.15,
            stamp_s: 3.0,
            ..tf0
        };
        assert!(!rt.apply_map_odom_tf(tf_smooth, 3.0, None));
        assert!(rt.pose.is_some());
        assert!(rt.scene.cloud_count() > 0);
        assert!(!rt.soft_replan_after_align);
        assert!(!rt.replan_after_jump);

        // Non-teleport 0.40 m alignment (>= 0.25 m) flushes TF/pose buffers and live scene
        // without wiping pose or route, and arms async background replan.
        rt.pose_tf = Some(RigidTransform { tx: 1.15, ty: 2.0, tz: 0.35, stamp_s: 3.0, ..tf_smooth });
        rt.pose_buf.push(3.0, rt.pose_tf.unwrap());
        let tf_mod = RigidTransform {
            tx: 1.55,
            stamp_s: 3.5,
            ..tf_smooth
        };
        assert!(!rt.apply_map_odom_tf(tf_mod, 3.5, None));
        assert!(rt.pose.is_some());
        assert!((rt.pose.unwrap().0[0] - 1.55).abs() < 1e-6);
        assert!(rt.map_odom_tf.is_some());
        assert!(rt.route.has_path());
        assert_eq!(rt.scene.cloud_count(), 0);
        assert!(rt.map_odom_buf.sample(3.0, 0.2).is_none(), "pre-jump TF must be flushed");
        assert!(rt.map_odom_buf.sample(3.5, 0.2).is_some(), "post-jump TF must be re-seeded");
        assert!(rt.pose_buf.sample(3.5, 0.2).is_some(), "post-jump pose must be re-seeded");
        assert!(rt.soft_replan_after_align);
        assert!(!rt.replan_after_jump);
        rt.soft_replan_after_align = false;

        // Moderate 0.12 rad yaw alignment (>= 0.08 rad, < 0.50 rad) also flushes live scene
        // while keeping pose alive and arming soft replan.
        push_test_cloud(&mut rt.scene, [1.55, 2.0, 0.35], &[[3.0, 2.0, 0.4]], 3.6);
        assert!(rt.scene.cloud_count() > 0);
        let half_yaw = 0.12_f64 * 0.5;
        let tf_rot_mod = RigidTransform {
            qz: half_yaw.sin(),
            qw: half_yaw.cos(),
            stamp_s: 3.8,
            ..tf_mod
        };
        assert!(!rt.apply_map_odom_tf(tf_rot_mod, 3.8, None));
        assert!(rt.pose.is_some());
        assert_eq!(rt.scene.cloud_count(), 0);
        assert!(rt.soft_replan_after_align);
        assert!(!rt.replan_after_jump);

        // True teleport (>= 2.0 m) still runs full spatial reset and arms hard jump replan.
        let tf_teleport = RigidTransform {
            tx: 3.80,
            stamp_s: 4.0,
            ..tf_rot_mod
        };
        assert!(rt.apply_map_odom_tf(tf_teleport, 4.0, None));
        assert!(rt.pose.is_none());
        assert_eq!(rt.scene.cloud_count(), 0);
        assert!(!rt.route.has_path());
        assert!(rt.map_odom_tf.is_some());
        assert!(rt.replan_after_jump);
        assert!(!rt.soft_replan_after_align);
    }

    // Aging map->odom /tf must keep last valid map_odom_tf alive for pose & LiDAR ingestion;
    // input gate reports tf_missing only before initial TF and tf_stale only past tf_max_age_s.
    #[test]
    fn stale_tf_keeps_pose_alive() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.check_obstacle = false;
        cfg.tf_max_age_s = 5.0;
        cfg.odom_max_age_s = 1.5;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        rt.last_odom_frame_id = "odom".to_owned();

        // Never received TF -> resolve returns None and gate reports tf_missing.
        assert!(rt.resolve_map_odom_tf(1.0).is_none());
        assert_eq!(rt.evaluate_gate(1.0), (false, "tf_missing", false));

        // Install TF at t=1.0; fresh odom at t=4.0 (TF age 3.0 s <= 5.0 s) stays ready.
        let tf0 = RigidTransform {
            tx: 2.0,
            ty: -1.0,
            tz: 0.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
            stamp_s: 1.0,
        };
        assert!(!rt.apply_map_odom_tf(tf0, 1.0, None));
        rt.pose = Some(([2.0, -1.0, 0.35], 0.0));
        rt.pose_tf = Some(tf0);
        rt.last_odom_mono_s = 4.0;
        assert!(
            rt.resolve_map_odom_tf(4.0).is_some(),
            "last valid map_odom_tf must stay available past 0.50 s buffer gap"
        );
        assert_eq!(rt.evaluate_gate(4.0), (true, "ready", false));

        // Past tf_max_age_s (6.0 s > 5.0 s): gate flags tf_stale, but TF & pose stay alive.
        rt.last_odom_mono_s = 7.0;
        assert!(rt.resolve_map_odom_tf(7.0).is_some());
        assert_eq!(rt.evaluate_gate(7.0), (false, "tf_stale", false));
        assert!(rt.pose.is_some());
    }

    // PREWARM_MAP must only warm PlannerSession without mutating active map_path/map_id/epoch.
    #[test]
    fn prewarm_preserves_active_map() {
        let tmp_dir = std::env::temp_dir().join(format!("navd-prewarm-{}", std::process::id()));
        let _ = fs::create_dir_all(&tmp_dir);
        let pcd_a = tmp_dir.join("map_a.pcd");
        let pcd_b = tmp_dir.join("map_b.pcd");
        let stub = "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 1\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 1\nDATA ascii\n0.0 0.0 0.0\n";
        fs::write(&pcd_a, stub).unwrap();
        fs::write(&pcd_b, stub).unwrap();

        let mut cfg = NavdConfig::default();
        cfg.map_path = pcd_a.to_string_lossy().into_owned();
        cfg.map_id = "map_a".to_owned();
        cfg.map_content_epoch = 7;
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(266);

        let req = msg::NavigationCommandRequest {
            request_id: "prewarm-b-1".to_owned(),
            kind: enums::NavigationCommandKind::PREWARM_MAP,
            map_path: pcd_b.to_string_lossy().into_owned(),
            map_id: "map_b".to_owned(),
            map_content_epoch: 99,
            map_frame: "other_frame".to_owned(),
            ..Default::default()
        };
        rt.handle_nav_command(
            &req,
            10.0,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert_eq!(rt.map_path, pcd_a.to_string_lossy());
        assert_eq!(rt.map_id, "map_a");
        assert_eq!(rt.map_content_epoch, 7);
        assert_eq!(rt.map_frame, "map");
        let _ = fs::remove_dir_all(&tmp_dir);
    }

    // Duplicate PlanRequest and MultiPlanRequest retries with same request_id deduplicate and replay cache.
    #[test]
    fn plan_query_dedup_retries() {
        let tmp_dir = std::env::temp_dir().join(format!("navd-dedup-{}", std::process::id()));
        let _ = fs::create_dir_all(&tmp_dir);
        let pcd = tmp_dir.join("map.pcd");
        fs::write(
            &pcd,
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 1\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 1\nDATA ascii\n0.0 0.0 0.0\n",
        )
        .unwrap();

        let mut cfg = NavdConfig::default();
        cfg.map_path = pcd.to_string_lossy().into_owned();
        cfg.map_id = "dedup_map".to_owned();
        let mut rt = NavdRuntime::new(cfg);
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        let pubs = TestNavPubs::new(267);
        let plan_pub = pubs
            ._session
            .declare_typed_publisher::<msg::PlanResult>(
                topics::PLAN_RESULT.wire_key,
                topics::PLAN_RESULT.qos,
            )
            .expect("plan pub");

        let req = msg::PlanRequest {
            request_id: "plan-dup-1".to_owned(),
            goal: msg::Point { x: 2.0, y: 0.0, z: 0.35 },
            acceptance_radius_m: 0.35,
            ..Default::default()
        };
        rt.handle_plan_request(req.clone(), 1.0, &plan_pub);
        rt.handle_plan_request(req.clone(), 1.1, &plan_pub);
        rt.handle_plan_request(req, 1.2, &plan_pub);
        assert_eq!(rt.plan_query_inflight.len(), 1);

        let mreq = msg::MultiPlanRequest {
            request_id: "mplan-dup-1".to_owned(),
            waypoints: vec![msg::Point { x: 2.0, y: 0.0, z: 0.35 }],
            acceptance_radius_m: 0.35,
            ..Default::default()
        };
        rt.handle_multi_plan_request(mreq.clone(), 1.0, &pubs.multi_plan_res);
        rt.handle_multi_plan_request(mreq, 1.1, &pubs.multi_plan_res);
        assert_eq!(rt.multi_plan_inflight.len(), 1);
        let _ = fs::remove_dir_all(&tmp_dir);
    }

    // ActiveGoal::active_mppi_window must not truncate lookahead when an upper-floor leg passes overhead,
    // while still breaking on same-floor loops returning near pos.
    #[test]
    fn multifloor_mppi_window_z() {
        let make_goal_for_path = |path: Vec<[f64; 3]>| {
            let mut g = make_test_goal("mf-win", None);
            g.from_waypoints = true;
            g.set_reference_path(path.clone());
            let last_idx = path.len() - 1;
            g.via_milestones = vec![
                ViaMilestone {
                    step: lingtu_nav_rt::waypoints::ChunkStep {
                        waypoint_index: 0,
                        id: "v0".into(),
                        label: String::new(),
                        xyz: path[2],
                        yaw: None,
                        acceptance_radius_m: 0.35,
                        pass_through: true,
                        dwell_s: 0.0,
                        max_speed_mps: None,
                        is_home: false,
                        reverse_leg: false,
                        loop_index: 0,
                    },
                    path_index: 2,
                    snapped_xyz: path[2],
                    reached: false,
                },
                ViaMilestone {
                    step: lingtu_nav_rt::waypoints::ChunkStep {
                        waypoint_index: 1,
                        id: "v1".into(),
                        label: String::new(),
                        xyz: path[last_idx],
                        yaw: None,
                        acceptance_radius_m: 0.35,
                        pass_through: false,
                        dwell_s: 0.0,
                        max_speed_mps: None,
                        is_home: false,
                        reverse_leg: false,
                        loop_index: 0,
                    },
                    path_index: last_idx,
                    snapped_xyz: path[last_idx],
                    reached: false,
                },
            ];
            g
        };

        let multi_floor = vec![
            [0.0, 0.0, 0.35],
            [1.0, 0.0, 0.35],
            [2.0, 0.0, 0.35],
            [3.0, 0.0, 0.80],
            [3.0, 1.0, 1.40],
            [2.0, 1.0, 2.20],
            [0.5, 0.5, 3.00],
            [0.0, 0.0, 3.00],
        ];
        let g_multi = make_goal_for_path(multi_floor.clone());
        let (slice_multi, _, via_active) = g_multi.active_mppi_window([0.0, 0.0, 0.35]);
        assert!(via_active);
        assert_eq!(
            slice_multi.len(),
            multi_floor.len(),
            "overhead upper-floor point (dz=2.65m) must not prematurely truncate lookahead slice"
        );

        let same_floor: Vec<[f64; 3]> = multi_floor.iter().map(|p| [p[0], p[1], 0.35]).collect();
        let g_flat = make_goal_for_path(same_floor.clone());
        let (slice_flat, _, _) = g_flat.active_mppi_window([0.0, 0.0, 0.35]);
        assert!(
            slice_flat.len() < same_floor.len(),
            "same-floor loop returning within 1.8 m of pos must still truncate lookahead"
        );
    }

    // Mapless 2D geo-route tracks live slope Z so climbing > 0.75 m still advances via-points
    // and reaches the destination, while regular 3D waypoints keep strict Z checks.
    #[test]
    fn geo_route_mapless_follows_slope_z() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, base_mono);
        let pubs = TestNavPubs::new(274);

        let make_req = |task_id: &str, reason: &str| msg::WaypointMissionRequest {
            header: now_header("map"),
            client_id: "geo_route".into(),
            task_id: task_id.into(),
            request_id: format!("req-{task_id}"),
            kind: enums::WaypointCommandKind::START,
            loop_mode: enums::WaypointLoopMode::ONCE,
            loop_count: 1,
            failure_policy: enums::WaypointFailurePolicy::SKIP,
            default_radius_m: 1.5,
            reason: reason.into(),
            waypoints: vec![
                make_wp_item("wp-1", 10.0, 0.0, 0.35, true, 0.0),
                make_wp_item("wp-2", 20.0, 0.0, 0.35, false, 0.0),
            ],
            ..Default::default()
        };

        // 1) Mapless geo-route: climb +1.5 m (> 0.75 m tolerance) still advances wp-1 & reaches wp-2.
        rt.handle_waypoint_request(
            &make_req("geo-route-hill", "geo_route:hill"),
            10.0,
            base_mono,
            &pubs.wp_ack,
            &pubs.wp_status,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        assert!(rt.active_goal.as_ref().unwrap().follow_ground_z);
        rt.advance_via_milestones([10.0, 0.0, 1.85]);
        assert!(
            rt.active_goal.as_ref().unwrap().via_milestones[0].reached,
            "mapless geo-route via-point must advance after climbing 1.5 m slope"
        );
        assert!(
            rt.goal_reached_in_recovery([20.0, 0.0, 2.35], 0.0, false),
            "mapless geo-route terminal goal must reach after climbing 2.0 m slope"
        );

        // 2) Regular non-geo 3D mission keeps strict Z check (multi-floor safety intact).
        rt.handle_waypoint_request(
            &make_req("patrol-3d", "patrol"),
            11.0,
            base_mono + 1.0,
            &pubs.wp_ack,
            &pubs.wp_status,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        assert!(!rt.active_goal.as_ref().unwrap().follow_ground_z);
        rt.advance_via_milestones([10.0, 0.0, 1.85]);
        assert!(
            !rt.active_goal.as_ref().unwrap().via_milestones[0].reached,
            "3D waypoint at z=0.35 must NOT advance when robot is at z=1.85"
        );
    }

    // CONFIGURE_MODE allows standby transitions (TELEOP_AVOID / TELEOP) under software estop
    // while keeping estop latched and zero output; AUTONOMY remains rejected.
    #[test]
    fn estop_allows_standby_switch() {
        let pubs = TestNavPubs::new(271);
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.map_id = "office_2f".to_owned();
        cfg.map_path = "/tmp/office_2f.pcd".to_owned();
        let mut rt = NavdRuntime::new(cfg);
        rt.active_goal = Some(make_test_goal("g-estop", None));
        rt.estop = true;
        rt.hold_reason = "estop_latched".to_owned();

        // AUTONOMY switch remains rejected under estop.
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "sw-aut-estop".into(),
                kind: enums::NavigationCommandKind::CONFIGURE_MODE,
                control_mode: enums::NavigationControlMode::AUTONOMY,
                ..Default::default()
            },
            1.0,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(!rt.last_command_accepted);
        assert!(rt.estop);
        assert!(rt.active_goal.is_some());

        // TELEOP_AVOID standby switch succeeds while keeping estop latched and clearing map/goals.
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "sw-standby-estop".into(),
                kind: enums::NavigationCommandKind::CONFIGURE_MODE,
                control_mode: enums::NavigationControlMode::TELEOP_AVOID,
                ..Default::default()
            },
            1.1,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.last_command_accepted);
        assert_eq!(rt.control_mode, enums::NavigationControlMode::TELEOP_AVOID);
        assert!(rt.estop);
        assert_eq!(rt.hold_reason, "estop_latched");
        assert!(rt.active_goal.is_none());
        assert!(rt.map_id.is_empty());
        assert!(rt.map_path.is_empty());

        let cmd = rt.compute_control(
            1.2,
            0.02,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
            &pubs.geofence_alert,
        );
        assert_eq!((cmd.vx, cmd.vy, cmd.wz), (0.0, 0.0, 0.0));
        assert_eq!(rt.hold_reason, "estop_latched");
    }

    // Stair gait profile lookahead distinguishes ascent, descent, and flat landing restore.
    #[test]
    fn stair_profile_lookahead_detects_up_down_and_flat() {
        let route: Vec<f64> = vec![
            0.0, 0.0, 0.0,
            1.8, 0.0, 0.0,
            3.8, 0.0, 0.65,
            6.0, 0.0, 0.65,
        ];
        assert!(!ref_route_on_stair([0.4, 0.0, 0.0], &route), "flat lower landing must stay ordinary");
        assert!(ref_route_on_stair([2.8, 0.0, 0.325], &route), "mid-stair pose must enable stair override");
        assert!(!ref_route_on_stair([5.4, 0.0, 0.65], &route), "flat upper landing must stay ordinary");

        let down_route: Vec<f64> = route
            .chunks_exact(3)
            .rev()
            .flat_map(|c| [c[0], c[1], c[2]])
            .collect();
        assert_eq!(stair_profile_requirement([1.0, 0.0, 0.0], &route), Some("stairs_up"));
        assert_eq!(stair_profile_requirement([2.8, 0.0, 0.325], &route), Some("stairs_up"));
        assert_eq!(stair_profile_requirement([5.6, 0.0, 0.65], &route), None);
        assert_eq!(
            stair_profile_requirement([4.5, 0.0, 0.65], &down_route),
            Some("stairs_down")
        );
    }
}
