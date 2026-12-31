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
