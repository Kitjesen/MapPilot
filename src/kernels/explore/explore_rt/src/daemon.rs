//! Pure-Rust `lingtu_explore_dds` daemon replacing `src/explore/cpp/endpoint/main.cpp`
//! and its C++ control/lifecycle/input-gate wrappers.
//!
//! Calls `lingtu_explore_core_rs::TarePolicy` directly (zero FFI) and communicates
//! over `lingtu_zenoh_bus` using the canonical exploration/navigation wire topics.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_explore_core_rs::{
    cell_to_world, max_3d_segment_path_m, world_to_cell, DirectedTarget, ExploreDecision,
    ExploreInput, ExploreMapIdentity, LtExplorePose2D, LtExplorePose3D, LtExploreTareConfig,
    SurfaceNode3D, TarePolicy, CELL_FREE, CELL_UNKNOWN,
};
use crate::explore::{
    canonical_snapshot_binding, goal_state_name, is_known_goal_state, is_terminal_segment_state,
    load_saved_coverage_grid, parse_exploration_snapshot, same_map_epoch, stamp_fresh,
    ControlInput, DirectedIntentStore, ExplorationSnapshot, ExploreControl, GoalCommandDeadline,
    GoalCommandLane, GoalCommandWrite, InputGateConfig, OwnedGrid2D, Route, RunBinding,
    RunEventOutbox, RunLifecycle, SegmentBinding, SegmentReplanBarrier, MAX_DIRECTED_TTL_S,
    MOTION_STOP_RESERVE, SEGMENT_CMD_CANCEL, SEGMENT_CMD_EXECUTE, SEGMENT_STATE_CANCELLED,
    SEGMENT_STATE_FAILED, SEGMENT_STATE_REACHED,
};
use crate::{now_boottime_ns, now_header};
use lingtu_nav_sensors::transform::RigidTransform;
use lingtu_zenoh_bus::generated::{enums, messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, TypedPublisher, TypedSubscriber};
use serde_json::json;

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);

#[cfg(unix)]
extern "C" fn handle_signal(_sig: libc::c_int) { STOP_REQUESTED.store(true, Ordering::SeqCst); }

#[cfg(unix)]
fn install_signal_handlers() {
    unsafe {
        libc::signal(libc::SIGINT, handle_signal as usize);
        libc::signal(libc::SIGTERM, handle_signal as usize);
    }
}

#[cfg(not(unix))]
fn install_signal_handlers() {}

fn now_unix_s() -> f64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0)
}

fn env_str(name: &str) -> String { env::var(name).unwrap_or_default() }
fn env_nonempty(name: &str) -> Option<String> { let s = env_str(name); (!s.is_empty()).then_some(s) }

fn parse_bool(val: &str) -> Result<bool, String> {
    match val.to_ascii_lowercase().as_str() {
        "1" | "true" | "yes" | "on" => Ok(true),
        "0" | "false" | "no" | "off" => Ok(false),
        _ => Err(format!("expected boolean, got: {val}")),
    }
}

struct Config {
    domain_id: i32,
    route: Route,
    tick_hz: f64,
    command_retry_s: f64,
    arrival_tolerance_m: f64,
    goal_timeout_s: f64,
    replan_period_s: f64,
    status_period_s: f64,
    control_max_age_s: f64,
    command_timeout_ms: u64,
    directed_target_max_ttl_s: f64,
    segment_max_distance_m: f64,
    status_file: Option<PathBuf>,
    stop_file: Option<PathBuf>,
    product: String,
    product_session_id: String,
    expected_map_id: String,
    expected_map_content_epoch: i64,
    expected_map_frame: String,
    occupancy_path: Option<PathBuf>,
    input_gate: InputGateConfig,
    policy: LtExploreTareConfig,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            domain_id: 0, route: Route::Live, tick_hz: 2.0, command_retry_s: 0.5,
            arrival_tolerance_m: 0.6, goal_timeout_s: 60.0, replan_period_s: 1.5,
            status_period_s: 1.0, control_max_age_s: 10.0, command_timeout_ms: 5000,
            directed_target_max_ttl_s: 300.0, segment_max_distance_m: 12.0,
            status_file: None, stop_file: None, product: String::new(),
            product_session_id: String::new(), expected_map_id: String::new(),
            expected_map_content_epoch: 0, expected_map_frame: String::new(),
            occupancy_path: None, input_gate: InputGateConfig::default(),
            policy: LtExploreTareConfig::default(),
        }
    }
}

macro_rules! parse_knob {
    (f64, $s:expr, $l:expr) => { $s.parse::<f64>().ok().filter(|v| v.is_finite()).ok_or_else(|| format!("invalid {}", $l))? };
    (bool, $s:expr, $_l:expr) => { u8::from(parse_bool(&$s)?) };
    (val, $s:expr, $l:expr) => { $s.parse().map_err(|_| format!("invalid {}", $l))? };
}

macro_rules! apply_knobs {
    (@env $get:expr, $dst:expr; $($env:literal, $cli:tt, $k:ident, $($f:ident).+;)*) => {
        $(let s = $get($env); if !s.is_empty() { $dst.$($f).+ = parse_knob!($k, s, $env); })*
    };
    (@cli_row $flag:expr, $next:expr, $dst:expr; _, $k:ident, $($f:ident).+) => { false };
    (@cli_row $flag:expr, $next:expr, $dst:expr; $cli:literal, $k:ident, $($f:ident).+) => {{
        if $flag == $cli { let v = $next()?; $dst.$($f).+ = parse_knob!($k, v, $flag); true } else { false }
    }};
    (@cli $flag:expr, $next:expr, $dst:expr; $($env:literal, $cli:tt, $k:ident, $($f:ident).+;)*) => {{
        let mut matched = false;
        $(if !matched && apply_knobs!(@cli_row $flag, $next, $dst; $cli, $k, $($f).+) { matched = true; })*
        matched
    }};
}

macro_rules! policy_knobs {
    ($mode:tt $($ctx:tt)*) => {
        apply_knobs!($mode $($ctx)*;
            "LINGTU_EXPLORE_DIRECTED_PROGRESS_WEIGHT", _, f64, directed_progress_weight;
            "LINGTU_EXPLORE_MIN_FRONTIER_SIZE", _, val, min_frontier_size;
            "LINGTU_EXPLORE_SENSOR_RANGE_M", _, f64, sensor_range_m;
            "LINGTU_EXPLORE_SENSOR_HORIZONTAL_FOV_RAD", "--sensor-horizontal-fov-rad", f64, sensor_horizontal_fov_rad;
            "LINGTU_EXPLORE_SENSOR_YAW_OFFSET_RAD", "--sensor-yaw-offset-rad", f64, sensor_yaw_offset_rad;
            "LINGTU_EXPLORE_CANDIDATE_RADIUS_M", "--candidate-radius", f64, candidate_radius_m;
            "LINGTU_EXPLORE_MIN_GOAL_DISTANCE_M", "--min-goal-distance", f64, min_goal_distance_m;
            "LINGTU_EXPLORE_NOVELTY_RADIUS_M", "--novelty-radius", f64, novelty_radius_m;
            "LINGTU_EXPLORE_MAX_CANDIDATES", _, val, max_candidates;
            "LINGTU_EXPLORE_COVERAGE_RESOLUTION_M", _, f64, coverage_resolution_m;
            "LINGTU_EXPLORE_LOCAL_ROUTE_RADIUS_M", _, f64, local_route_radius_m;
            "LINGTU_EXPLORE_RETURN_HOME_DISTANCE_M", _, f64, return_home_distance_m;
            "LINGTU_EXPLORE_KEYPOSE_MIN_DISTANCE_M", _, f64, keypose_min_distance_m;
            "LINGTU_EXPLORE_KEYPOSE_CONNECT_DISTANCE_M", _, f64, keypose_connect_distance_m;
            "LINGTU_EXPLORE_GAIN_WEIGHT", _, f64, gain_weight;
            "LINGTU_EXPLORE_TRAVEL_WEIGHT", _, f64, travel_weight;
            "LINGTU_EXPLORE_MOMENTUM_WEIGHT", _, f64, momentum_weight;
            "LINGTU_EXPLORE_REVISIT_WEIGHT", _, f64, revisit_weight;
            "LINGTU_EXPLORE_MAX_PLAN_TIME_MS", _, f64, max_plan_time_ms;
            "LINGTU_EXPLORE_ROUTE_2OPT_ITERATIONS", _, val, route_2opt_iterations;
            "LINGTU_EXPLORE_MAX_GRID_CELLS", _, val, max_grid_cells;
            "LINGTU_EXPLORE_MAX_FRONTIER_CELLS", _, val, max_frontier_cells;
            "LINGTU_EXPLORE_MAX_FRONTIER_CLUSTERS", _, val, max_frontier_clusters;
            "LINGTU_EXPLORE_MAX_COVERAGE_CELLS", _, val, max_coverage_cells;
            "LINGTU_EXPLORE_MAX_KNOWN_MAP_CANDIDATE_SAMPLES", "--max-known-map-candidate-samples", val, max_known_map_candidate_samples;
            "LINGTU_EXPLORE_MAX_KNOWN_MAP_GAIN_CHECKS_PER_CANDIDATE", "--max-known-map-gain-checks-per-candidate", val, max_known_map_gain_checks_per_candidate;
            "LINGTU_EXPLORE_MAX_KNOWN_MAP_VISIBILITY_CHECKS", "--max-known-map-visibility-checks", val, max_known_map_visibility_checks;
            "LINGTU_EXPLORE_MAX_KEYPOSES", _, val, max_keyposes;
            "LINGTU_EXPLORE_MAX_KEYPOSE_EDGES", _, val, max_keypose_edges;
            "LINGTU_EXPLORE_MAX_KEYPOSE_NEIGHBOR_LINKS", _, val, max_keypose_neighbor_links;
            "LINGTU_EXPLORE_MAX_ROUTE_TARGETS", _, val, max_route_targets;
            "LINGTU_EXPLORE_KNOWN_MAP_REQUIRE_LINE_OF_SIGHT", "--known-map-require-line-of-sight", bool, known_map_require_line_of_sight;
            "LINGTU_EXPLORE_RETURN_HOME", _, bool, return_home_when_done;
            "LINGTU_EXPLORE_SURFACE_RISK_LIMIT", "--surface-risk-limit", val, surface_risk_limit;
            "LINGTU_EXPLORE_SURFACE_MAX_STEP_M", "--surface-max-step-m", f64, surface_max_step_m;
            "LINGTU_EXPLORE_SAME_FLOOR_FIRST", "--same-floor-first", bool, same_floor_first;
        )
    };
}

macro_rules! runtime_knobs {
    ($mode:tt $($ctx:tt)*) => {
        apply_knobs!($mode $($ctx)*;
            "LINGTU_EXPLORE_TICK_HZ", "--tick-hz", f64, tick_hz;
            "LINGTU_EXPLORE_COMMAND_RETRY_S", _, f64, command_retry_s;
            "LINGTU_EXPLORE_ARRIVAL_TOLERANCE_M", _, f64, arrival_tolerance_m;
            "LINGTU_EXPLORE_GOAL_TIMEOUT_S", _, f64, goal_timeout_s;
            "LINGTU_EXPLORE_REPLAN_PERIOD_S", "--replan-period", f64, replan_period_s;
            "LINGTU_EXPLORE_STATUS_PERIOD_S", "--status-period", f64, status_period_s;
            "LINGTU_EXPLORE_CONTROL_MAX_AGE_S", _, f64, control_max_age_s;
            "LINGTU_EXPLORE_COMMAND_TIMEOUT_MS", "--command-timeout-ms", val, command_timeout_ms;
            "LINGTU_EXPLORE_DIRECTED_TARGET_MAX_TTL_S", _, f64, directed_target_max_ttl_s;
            "LINGTU_NAV_SEGMENT_MAX_DISTANCE_M", "--segment-max-distance", f64, segment_max_distance_m;
            "LINGTU_EXPLORE_ODOM_MAX_AGE_S", "--odom-max-age", f64, input_gate.odometry_max_age_s;
            "LINGTU_EXPLORE_SNAPSHOT_MAX_AGE_S", _, f64, input_gate.snapshot_max_age_s;
            "LINGTU_EXPLORE_TF_MAX_AGE_S", "--tf-max-age", f64, input_gate.transform_max_age_s;
            "LINGTU_EXPLORE_FUTURE_TOLERANCE_S", _, f64, input_gate.future_tolerance_s;
        )
    };
}

fn apply_policy_env(
    policy: &mut LtExploreTareConfig, input_gate: &mut InputGateConfig, get_env: impl Fn(&str) -> String,
) -> Result<(), String> {
    policy_knobs!(@env get_env, policy);
    input_gate.max_grid_cells = policy.max_grid_cells;
    Ok(())
}

fn parse_args(args: &[String]) -> Result<Option<Config>, String> {
    let mut cfg = Config {
        domain_id: env_str("LINGTU_DDS_DOMAIN_ID").parse::<i32>()
            .or_else(|_| env_str("CYCLONEDDS_DOMAIN_ID").parse::<i32>()).unwrap_or(0),
        status_file: env_nonempty("LINGTU_EXPLORE_STATUS_FILE").map(PathBuf::from)
            .or_else(|| env_nonempty("LINGTU_SESSION_ROOT").map(|r| PathBuf::from(r).join("explore.status.json"))),
        stop_file: env_nonempty("LINGTU_EXPLORE_STOP_FILE").map(PathBuf::from),
        product: env_str("LINGTU_PRODUCT"),
        product_session_id: env_str("LINGTU_PRODUCT_SESSION_ID"),
        expected_map_id: env_str("LINGTU_MAP_ID"),
        expected_map_content_epoch: env_str("LINGTU_MAP_CONTENT_EPOCH").parse().unwrap_or(0),
        expected_map_frame: env_str("LINGTU_MAP_FRAME"),
        occupancy_path: env_nonempty("EXPLORE_OCCUPANCY_PATH").map(PathBuf::from),
        ..Config::default()
    };
    if let Some(route_env) = env_nonempty("LINGTU_EXPLORE_ROUTE") {
        cfg.route = Route::parse(&route_env).ok_or_else(|| "LINGTU_EXPLORE_ROUTE must be map or live".to_owned())?;
    }
    runtime_knobs!(@env env_str, cfg);
    apply_policy_env(&mut cfg.policy, &mut cfg.input_gate, env_str)?;

    let mut i = 0usize;
    while i < args.len() {
        let a = args[i].as_str();
        let mut next = || -> Result<String, String> {
            i += 1;
            args.get(i).cloned().ok_or_else(|| format!("{a} requires a value"))
        };
        match a {
            "-h" | "--help" => {
                println!("usage: lingtu_explore_dds [--domain N] [--route map|live] [--tick-hz HZ] \
                          [--status-file PATH] [--stop-file PATH] [--command-timeout-ms MS]");
                return Ok(None);
            }
            "--domain" | "--domain-id" => cfg.domain_id = parse_knob!(val, next()?, a),
            "--route" => cfg.route = Route::parse(&next()?).ok_or("--route must be map or live")?,
            "--status-file" => cfg.status_file = Some(PathBuf::from(next()?)),
            "--stop-file" => cfg.stop_file = Some(PathBuf::from(next()?)),
            _ if runtime_knobs!(@cli a, next, cfg) || policy_knobs!(@cli a, next, cfg.policy) => {}
            other => return Err(format!("unknown argument: {other}")),
        }
        i += 1;
    }

    if cfg.product_session_id.is_empty() { cfg.product_session_id = "persistent".into(); }
    if cfg.tick_hz <= 0.0 || cfg.command_retry_s <= 0.0 || cfg.arrival_tolerance_m <= 0.0
        || cfg.goal_timeout_s <= 0.0 || !cfg.replan_period_s.is_finite() || cfg.replan_period_s < 0.0
        || cfg.status_period_s <= 0.0 || !cfg.segment_max_distance_m.is_finite()
        || !(0.25..=50.0).contains(&cfg.segment_max_distance_m)
        || cfg.directed_target_max_ttl_s <= 0.0 || cfg.directed_target_max_ttl_s > MAX_DIRECTED_TTL_S
    {
        return Err("explore timing/tolerance arguments must be valid positive numbers".into());
    }
    cfg.policy.segment_max_distance_m = cfg.segment_max_distance_m;
    if cfg.route == Route::Map {
        if cfg.occupancy_path.is_none() || cfg.expected_map_id.is_empty() || cfg.expected_map_content_epoch <= 0 {
            return Err("map route requires EXPLORE_OCCUPANCY_PATH, LINGTU_MAP_ID, LINGTU_MAP_CONTENT_EPOCH".into());
        }
        if cfg.expected_map_frame.is_empty() { cfg.expected_map_frame = "map".into(); }
    }
    Ok(Some(cfg))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SegmentPhase { AwaitingExecuteAck, Executing, CancelRequested }

impl SegmentPhase {
    fn as_str(self) -> &'static str {
        match self {
            Self::AwaitingExecuteAck => "awaiting_ack",
            Self::Executing => "executing",
            Self::CancelRequested => "cancelling",
        }
    }
}

struct PendingSegment {
    target: LtExplorePose2D,
    target_z: f64,
    selected_target: LtExplorePose3D,
    far_target: Option<LtExplorePose3D>,
    map: ExploreMapIdentity,
    binding: SegmentBinding,
    phase: SegmentPhase,
    exec_gen: u64,
    phase_started_s: f64,
    deadline_reported: bool,
    cancel_acked: bool,
}

struct QueuedGoal { target: LtExplorePose2D, map: ExploreMapIdentity }

#[derive(Default)]
struct Counters {
    tf_messages: u64,
    odometry_messages: u64,
    odometry_rejected: u64,
    snapshot_messages: u64,
    snapshot_rejected: u64,
    stale_generations: u64,
    plans: u64,
    plan_rejected: u64,
    goals_accepted: u64,
    goals_rejected: u64,
    goals_reached: u64,
    goals_timed_out: u64,
    goal_status_messages: u64,
    goal_failures: u64,
    cancels_accepted: u64,
    cancels_rejected: u64,
    map_resets: u64,
    directed_targets_set: u64,
    directed_targets_cleared: u64,
    directed_targets_expired: u64,
    control_messages: u64,
    control_accepted: u64,
    control_rejected: u64,
    control_duplicates: u64,
    segment_requests: u64,
    segment_ack_messages: u64,
    segment_status_messages: u64,
    segment_terminals: u64,
    rolling_replans: u64,
}

fn is_estop_reason(reason: &str) -> bool {
    matches!(reason.trim().to_ascii_lowercase().as_str(), "estop" | "estop_active" | "estop_latched")
}

fn pose3d(p: LtExplorePose2D, z: f64) -> LtExplorePose3D { LtExplorePose3D { x: p.x, y: p.y, z, yaw: p.yaw } }

fn is_permanent_segment_failure(r: &str) -> bool {
    r.contains("target_not_traversable") || r.contains("unreachable") || r.contains("geofence") || r.contains("outside")
}

fn is_over_length_segment_failure(r: &str) -> bool {
    r.contains("exceeds_max_distance") || r.contains("distance_exceeds_max") || r.contains("exceeds_max_waypoints")
}

fn is_terminal_goal_state(state: i32) -> bool {
    use enums::NavigationGoalState as S;
    matches!(state, S::REACHED | S::FAILED | S::CANCELLED)
}

fn push_bounded<T>(buf: &mut Vec<T>, item: T) {
    buf.push(item);
    if buf.len() > 4096 { buf.drain(0..2048); }
}

fn record_strike_3d(strikes: &mut Vec<(LtExplorePose3D, u8)>, blacklisted: &mut Vec<LtExplorePose3D>, pose: LtExplorePose3D) -> bool {
    if let Some(pos) = strikes.iter().position(|(p, _)| (p.x - pose.x).hypot(p.y - pose.y) <= 0.8 && (p.z - pose.z).abs() <= 0.5) {
        strikes[pos].1 = strikes[pos].1.saturating_add(1);
        if strikes[pos].1 >= 3 {
            strikes.remove(pos);
            blacklisted.push(pose);
            return true;
        }
        return false;
    }
    if strikes.len() >= 64 { strikes.remove(0); }
    strikes.push((pose, 1));
    false
}

fn record_far_strike(
    failed_far: &mut Vec<(LtExplorePose3D, u8)>, blacklisted: &mut Vec<LtExplorePose3D>,
    target: LtExplorePose3D, far_target: Option<LtExplorePose3D>, novelty_radius_m: f64, target_blacklisted: bool,
) -> bool {
    let Some(far) = far_target else { return false };
    let (d_xy, d_z) = ((far.x - target.x).hypot(far.y - target.y), (far.z - target.z).abs());
    if d_xy <= 0.25 && d_z <= 0.25 { return false; }
    if d_xy.hypot(d_z) <= novelty_radius_m.max(0.0) {
        if target_blacklisted { blacklisted.push(far); return true; }
        return false;
    }
    record_strike_3d(failed_far, blacklisted, far)
}

// Permanent failures blacklist immediately; transient runtime blocks/no_path/over-length
// require 3 strikes near the same 3D target so a single turn-in stall at a stair entry does
// not abandon an upper floor. Distant `far_target` requires proximity (<= novelty_radius_m)
// or >= 3 relocation failures toward that `far_target`.
fn record_segment_failure(
    failed_targets: &mut Vec<(LtExplorePose3D, u8)>, failed_far: &mut Vec<(LtExplorePose3D, u8)>,
    failed_blacklisted: &mut Vec<LtExplorePose3D>, target: LtExplorePose3D,
    far_target: Option<LtExplorePose3D>, novelty_radius_m: f64, reason: &str,
) -> bool {
    let target_blacklisted = if is_permanent_segment_failure(reason) {
        failed_blacklisted.push(target);
        true
    } else if reason.contains("blocked") || reason.contains("blockage") || reason.contains("no_path")
        || reason.contains("retries_exhausted") || is_over_length_segment_failure(reason)
    {
        record_strike_3d(failed_targets, failed_blacklisted, target)
    } else {
        return false;
    };
    let far_blacklisted = record_far_strike(failed_far, failed_blacklisted, target, far_target, novelty_radius_m, target_blacklisted);
    target_blacklisted || far_blacklisted
}

#[inline]
fn segment_clamp_m(segment_max_distance_m: f64) -> f64 {
    let budget = segment_max_distance_m.clamp(0.25, 50.0);
    let path_cap = max_3d_segment_path_m(budget).clamp(0.20, budget);
    (budget - 0.5).clamp(path_cap, budget)
}

// Keep live rolling-segment targets within navd's max_distance_m contract (default 12 m)
// in 3D when surfaces are present (preserving elevation) or along 2D free cells otherwise.
fn clamp_segment_target(
    grid: &OwnedGrid2D, surfaces: &[SurfaceNode3D], robot: LtExplorePose2D, robot_z: f64,
    target: LtExplorePose2D, target_z: f64, max_dist_m: f64, surface_risk_limit: u8,
) -> (LtExplorePose2D, f64) {
    let (dx, dy) = (target.x - robot.x, target.y - robot.y);
    let dz = if surfaces.is_empty() { 0.0 } else { target_z - robot_z };
    let dist = dx.hypot(dy).hypot(dz);
    if !dist.is_finite() || dist <= max_dist_m || max_dist_m <= 0.0 { return (target, target_z); }
    let view = grid.view();
    if !surfaces.is_empty() {
        let frac = max_dist_m / dist;
        let (aim_x, aim_y, aim_z) = (robot.x + dx * frac, robot.y + dy * frac, robot_z + dz * frac);
        let min_step = 0.5_f64.min(max_dist_m * 0.5);
        let mut best: Option<(f64, LtExplorePose2D, f64)> = None;
        for n in surfaces.iter().filter(|n| n.terrain_cost <= surface_risk_limit && n.z_m.is_finite()) {
            let (wx, wy) = cell_to_world(&view, n.row, n.col);
            let wz = f64::from(n.z_m);
            let d_rob = (wx - robot.x).hypot(wy - robot.y).hypot(wz - robot_z);
            if !(min_step..=max_dist_m).contains(&d_rob) { continue; }
            let d_aim = (wx - aim_x).hypot(wy - aim_y).hypot(wz - aim_z);
            if best.is_none_or(|b| d_aim < b.0) {
                best = Some((d_aim, LtExplorePose2D { x: wx, y: wy, yaw: (target.y - wy).atan2(target.x - wx) }, wz));
            }
        }
        if let Some((_, p, z)) = best { return (p, z); }
    }
    let step = view.resolution.min(max_dist_m * 0.5).max(0.05);
    let mut d = max_dist_m;
    while d >= step {
        let frac = d / dist;
        let (cx, cy) = (robot.x + dx * frac, robot.y + dy * frac);
        if world_to_cell(&view, cx, cy).is_some_and(|c| view.at(c.row, c.col) == CELL_FREE) {
            return (LtExplorePose2D { x: cx, y: cy, yaw: dy.atan2(dx) }, robot_z + dz * frac);
        }
        d -= step;
    }
    let frac = (max_dist_m * (1.0 - 1e-9) / dist).clamp(0.0, 1.0);
    (LtExplorePose2D { x: robot.x + dx * frac, y: robot.y + dy * frac, yaw: dy.atan2(dx) }, robot_z + dz * frac)
}

fn target_has_nearby_unknown(grid: &OwnedGrid2D, target: LtExplorePose2D, radius_m: f64) -> bool {
    let view = grid.view();
    let Some(center) = world_to_cell(&view, target.x, target.y) else { return false };
    let r_cells = (radius_m / view.resolution).ceil().max(1.0) as i32;
    let r_sq = radius_m * radius_m;
    for row in (center.row - r_cells).max(0)..=(center.row + r_cells).min(view.height - 1) {
        for col in (center.col - r_cells).max(0)..=(center.col + r_cells).min(view.width - 1) {
            if view.at(row, col) == CELL_UNKNOWN {
                let (wx, wy) = cell_to_world(&view, row, col);
                if (wx - target.x).powi(2) + (wy - target.y).powi(2) <= r_sq { return true; }
            }
        }
    }
    false
}

// Trigger receding-horizon rolling handoff only when approaching the current target
// or when the frontier around it has already been mapped, avoiding mid-corridor thrashing.
fn should_replan_live_segment(
    grid: &OwnedGrid2D, surfaces: &[SurfaceNode3D], robot_pose: LtExplorePose2D, robot_z: f64,
    seg_target: LtExplorePose2D, seg_target_z: f64, arrival_tolerance_m: f64,
    sensor_range_m: f64, surface_risk_limit: u8,
) -> bool {
    if (seg_target.x - robot_pose.x).hypot(seg_target.y - robot_pose.y).hypot(seg_target_z - robot_z)
        <= (arrival_tolerance_m * 2.5).max(1.5)
    { return true; }
    let check_r = (sensor_range_m * 0.6).max(1.0);
    if !surfaces.is_empty() {
        let r_sq = check_r * check_r;
        let has_3d_fr = surfaces.iter().any(|n| {
            n.terrain_cost <= surface_risk_limit
                && (n.flags & lingtu_explore_core_rs::SURFACE_FLAG_FRONTIER) != 0
                && (f64::from(n.z_m) - seg_target_z).abs() <= lingtu_explore_core_rs::SAME_FLOOR_DZ_M
                && (grid.origin_x + (n.col as f64 + 0.5) * grid.resolution - seg_target.x).powi(2)
                    + (grid.origin_y + (n.row as f64 + 0.5) * grid.resolution - seg_target.y).powi(2) <= r_sq
        });
        return !has_3d_fr;
    }
    !target_has_nearby_unknown(grid, seg_target, check_r)
}

fn write_status_file(path: &Path, body: &serde_json::Value) {
    if let Some(parent) = path.parent() { let _ = fs::create_dir_all(parent); }
    let tmp = path.with_extension("json.tmp");
    if fs::write(&tmp, format!("{body}\n")).is_ok() { let _ = fs::rename(&tmp, path); }
}

struct BusIo {
    _session: BusSession,
    nav_client_id: String,
    odom_sub: TypedSubscriber<msg::Odometry>,
    tf_sub: TypedSubscriber<msg::TFMessage>,
    tf_static_sub: TypedSubscriber<msg::TFMessage>,
    snap_sub: TypedSubscriber<msg::ExplorationGrid>,
    goal_status_sub: TypedSubscriber<msg::NavigationGoalStatus>,
    cmd_ack_sub: TypedSubscriber<msg::NavigationCommandAck>,
    seg_ack_sub: TypedSubscriber<msg::ExplorationSegmentAck>,
    seg_status_sub: TypedSubscriber<msg::ExplorationSegmentStatus>,
    ctrl_sub: TypedSubscriber<msg::ExplorationCommandRequest>,
    ctrl_ack_pub: TypedPublisher<msg::ExplorationCommandAck>,
    run_event_pub: TypedPublisher<msg::ExplorationRunEvent>,
    cmd_req_pub: TypedPublisher<msg::NavigationCommandRequest>,
    seg_req_pub: TypedPublisher<msg::ExplorationSegmentRequest>,
}

impl BusIo {
    fn open(domain_id: i32, boot_id: &str) -> Result<Self, String> {
        let session = BusSession::open(domain_id, None)?;
        macro_rules! sub { ($t:expr, $m:ty) => { session.declare_typed_subscriber::<$m>($t.wire_key, $t.qos)? }; }
        macro_rules! pub_ { ($t:expr, $m:ty) => { session.declare_typed_publisher::<$m>($t.wire_key, $t.qos)? }; }
        Ok(Self {
            nav_client_id: format!("explore:{boot_id}"),
            odom_sub: sub!(topics::ODOMETRY, msg::Odometry),
            tf_sub: sub!(topics::TF, msg::TFMessage),
            tf_static_sub: sub!(topics::TF_STATIC, msg::TFMessage),
            snap_sub: sub!(topics::EXPLORATION_SNAPSHOT, msg::ExplorationGrid),
            goal_status_sub: sub!(topics::NAV_GOAL_STATUS, msg::NavigationGoalStatus),
            cmd_ack_sub: sub!(topics::NAV_COMMAND_ACK, msg::NavigationCommandAck),
            seg_ack_sub: sub!(topics::EXPLORATION_SEGMENT_ACK, msg::ExplorationSegmentAck),
            seg_status_sub: sub!(topics::EXPLORATION_SEGMENT_STATUS, msg::ExplorationSegmentStatus),
            ctrl_sub: sub!(topics::EXPLORATION_COMMAND, msg::ExplorationCommandRequest),
            ctrl_ack_pub: pub_!(topics::EXPLORATION_ACK, msg::ExplorationCommandAck),
            run_event_pub: pub_!(topics::EXPLORATION_RUN_EVENT, msg::ExplorationRunEvent),
            cmd_req_pub: pub_!(topics::NAV_COMMAND_REQUEST, msg::NavigationCommandRequest),
            seg_req_pub: pub_!(topics::EXPLORATION_SEGMENT_REQUEST, msg::ExplorationSegmentRequest),
            _session: session,
        })
    }

    fn send_ctrl_ack(
        &self, req_id: &str, run_id: &str, kind: i32, accepted: bool, duplicate: bool,
        reason: &str, sess_id: &str, rev: u64,
    ) {
        let _ = self.ctrl_ack_pub.publish(&msg::ExplorationCommandAck {
            header: now_header("map"), request_id: req_id.to_owned(),
            exploration_run_id: run_id.to_owned(), kind, accepted, duplicate,
            reason: reason.to_owned(), product_session_id: sess_id.to_owned(), intent_revision: rev,
        });
    }

    fn send_seg_req(&self, seg: &PendingSegment, kind: i32, reason: &str) {
        let half_yaw = if seg.target.yaw.is_finite() { seg.target.yaw * 0.5 } else { 0.0 };
        let _ = self.seg_req_pub.publish(&msg::ExplorationSegmentRequest {
            header: now_header("map"), request_id: seg.binding.request_id.clone(), kind,
            session_id: seg.binding.session_id.clone(), reset_epoch: seg.binding.reset_epoch,
            minimum_generation: seg.binding.minimum_generation,
            target: msg::Pose {
                position: msg::Point { x: seg.target.x, y: seg.target.y, z: seg.target_z },
                orientation: msg::Quaternion { x: 0.0, y: 0.0, z: half_yaw.sin(), w: half_yaw.cos() },
            },
            reason: reason.to_owned(),
        });
    }

    fn send_nav_cmd(&self, w: &GoalCommandWrite, goal_z: f64) -> bool {
        let mut req = msg::NavigationCommandRequest {
            header: now_header("map"), client_id: self.nav_client_id.clone(),
            task_id: w.task_id.clone(), request_id: w.request_id.clone(),
            kind: w.kind, reason: w.reason.clone(), ..Default::default()
        };
        if w.kind == enums::NavigationCommandKind::GOAL {
            req.goal.position = msg::Point { x: w.target.x, y: w.target.y, z: if goal_z.is_finite() { goal_z } else { 0.0 } };
        }
        self.cmd_req_pub.publish(&req).is_ok()
    }

    fn nav_ready(&self) -> bool {
        self.cmd_req_pub.matched_subscribers() > 0 && self.cmd_ack_sub.matched_publishers() > 0
    }
}

struct ExploreDaemon {
    cfg: Config,
    saved_coverage: Option<OwnedGrid2D>,
    policy: TarePolicy,
    outbox: RunEventOutbox,
    lifecycle: RunLifecycle,
    goal_lane: GoalCommandLane,
    control: ExploreControl,
    directed: DirectedIntentStore,
    cmd_timeout_s: f64,
    map_odom: Option<RigidTransform>,
    map_odom_recv_s: f64,
    robot: Option<(LtExplorePose2D, f64)>,
    robot_z: f64,
    last_rejected_goal: Option<(LtExplorePose2D, u32)>,
    snapshot: Option<ExplorationSnapshot>,
    snapshot_recv_s: f64,
    pending_seg: Option<PendingSegment>,
    handoff_seg: Option<PendingSegment>,
    alt_cancel_req_id: Option<String>,
    seg_barrier: Option<SegmentReplanBarrier>,
    queued: Option<QueuedGoal>,
    cancel_reason: Option<String>,
    visited: Vec<LtExplorePose3D>,
    failed_blacklisted: Vec<LtExplorePose3D>,
    failed_targets: Vec<(LtExplorePose3D, u8)>,
    failed_far: Vec<(LtExplorePose3D, u8)>,
    last_decision: ExploreDecision,
    counters: Counters,
    last_reason: String,
    req_prefix: String,
    goal_seq: u64,
    seg_seq: u64,
    consecutive_segment_timeouts: u32,
    last_seg_attempt_s: f64,
    last_replan_check_s: f64,
    next_goal_dispatch_s: f64,
    next_status_s: f64,
}

impl ExploreDaemon {
    fn new(cfg: Config, boot_id: String, outbox_cap: usize, ctrl_cache: usize) -> Result<Self, String> {
        let saved_coverage = if cfg.route == Route::Map {
            Some(load_saved_coverage_grid(cfg.occupancy_path.as_ref().unwrap(), cfg.policy.max_grid_cells)?)
        } else { None };
        let policy = TarePolicy::new(cfg.policy).map_err(|e| e.to_owned())?;
        let cmd_timeout_s = (cfg.command_timeout_ms as f64) * 1e-3;
        let goal_lane = GoalCommandLane::new(cfg.command_retry_s, cmd_timeout_s);
        Ok(Self {
            cfg, saved_coverage, policy, outbox: RunEventOutbox::new(boot_id, outbox_cap),
            lifecycle: RunLifecycle::default(), goal_lane, control: ExploreControl::new(ctrl_cache),
            directed: DirectedIntentStore::default(), cmd_timeout_s, map_odom: None,
            map_odom_recv_s: -1.0, robot: None, robot_z: 0.0, last_rejected_goal: None,
            snapshot: None, snapshot_recv_s: -1.0, pending_seg: None, handoff_seg: None,
            alt_cancel_req_id: None, seg_barrier: None, queued: None, cancel_reason: None,
            visited: Vec::new(), failed_blacklisted: Vec::new(), failed_targets: Vec::new(),
            failed_far: Vec::new(), last_decision: ExploreDecision::default(),
            counters: Counters::default(), last_reason: "waiting_for_start".into(),
            req_prefix: format!("explore-{}", (now_unix_s() * 1e6) as u64), goal_seq: 0, seg_seq: 0,
            consecutive_segment_timeouts: 0, last_seg_attempt_s: -1.0, last_replan_check_s: -1.0,
            next_goal_dispatch_s: 0.0, next_status_s: 0.0,
        })
    }

    fn clear_history(&mut self) {
        self.visited.clear();
        self.failed_blacklisted.clear();
        self.failed_targets.clear();
        self.failed_far.clear();
    }

    fn clear_seg_handoff(&mut self) {
        self.handoff_seg = None;
        self.alt_cancel_req_id = None;
        self.seg_barrier = None;
    }

    fn reset_run_state(&mut self, clear_history: bool, reset_planner: bool, clear_directed: bool) {
        self.queued = None;
        self.last_rejected_goal = None;
        if clear_history { self.clear_history(); }
        if reset_planner {
            self.policy.reset();
            self.consecutive_segment_timeouts = 0;
            self.last_decision = ExploreDecision::default();
        }
        if clear_directed { self.directed.reset(); }
    }

    fn send_pending_seg(&mut self, io: &BusIo, kind: i32, reason: &str, cmd_s: f64) {
        if let Some(ref seg) = self.pending_seg {
            io.send_seg_req(seg, kind, reason);
            self.counters.segment_requests += 1;
            self.last_seg_attempt_s = cmd_s;
        }
    }

    fn terminate_on_estop(&mut self, reason: &str, now_s: f64) -> bool {
        if !is_estop_reason(reason) { return false; }
        if self.lifecycle.active() && !self.lifecycle.stop_confirmation_pending() {
            let _ = self.lifecycle.fail(&mut self.outbox, now_s, "exploration_stopped_by_estop", false);
        }
        self.control.complete();
        self.reset_run_state(false, false, true);
        self.last_decision = ExploreDecision::default();
        self.seg_barrier = None;
        self.last_reason = "exploration_stopped_by_estop".into();
        true
    }

    fn handle_segment_failure(&mut self, seg: &PendingSegment, reason: &str) -> bool {
        let blacklisted = record_segment_failure(
            &mut self.failed_targets, &mut self.failed_far, &mut self.failed_blacklisted,
            pose3d(seg.target, seg.target_z), seg.far_target, self.cfg.policy.novelty_radius_m, reason,
        );
        if !blacklisted {
            self.policy.remove_selected_goal(seg.selected_target);
            if is_over_length_segment_failure(reason) { self.policy.shrink_segment_budget(); }
        } else if self.failed_blacklisted.len() > 4096 {
            self.failed_blacklisted.drain(0..2048);
        }
        blacklisted
    }

    fn apply_segment_timeout(&mut self, cmd_s: f64, now_s: f64) -> Option<&'static str> {
        let seg = self.pending_seg.as_mut()?;
        if seg.phase == SegmentPhase::CancelRequested {
            if !seg.deadline_reported {
                seg.deadline_reported = true;
                let stop_reason = "exploration_segment_cancel_motion_stop_unconfirmed";
                if self.lifecycle.active() && !self.lifecycle.stop_confirmation_pending() {
                    let _ = self.lifecycle.fail(&mut self.outbox, now_s, stop_reason, true);
                    self.control.complete();
                }
                let _ = self.lifecycle.record_stop_failure(&mut self.outbox, now_s, stop_reason);
            }
            return None;
        }
        let reason = if seg.phase == SegmentPhase::Executing {
            // Execution timeout abandons only this frontier segment so exploration
            // advances after navd confirms cancel, matching Route::Map goal timeouts.
            if self.snapshot.as_ref().is_some_and(|s| same_map_epoch(&seg.map, &s.identity)) {
                let target = pose3d(seg.target, seg.target_z);
                self.failed_blacklisted.push(target);
                record_far_strike(&mut self.failed_far, &mut self.failed_blacklisted, target, seg.far_target, self.cfg.policy.novelty_radius_m, true);
                if self.failed_blacklisted.len() > 4096 { self.failed_blacklisted.drain(0..2048); }
            }
            self.counters.goals_timed_out += 1;
            "exploration_segment_execution_timeout"
        } else {
            // Retry once on a transient execute-ACK timeout before aborting a long run.
            self.consecutive_segment_timeouts = self.consecutive_segment_timeouts.saturating_add(1);
            if self.consecutive_segment_timeouts < 2 {
                seg.phase_started_s = cmd_s;
                seg.deadline_reported = false;
                return Some("exploration_segment_execute_ack_retry");
            }
            let r = "exploration_segment_execute_ack_timeout";
            if self.lifecycle.active() && !self.lifecycle.stop_confirmation_pending() {
                let _ = self.lifecycle.fail(&mut self.outbox, now_s, r, true);
            }
            self.control.complete();
            r
        };
        seg.phase = SegmentPhase::CancelRequested;
        seg.phase_started_s = cmd_s;
        seg.deadline_reported = false;
        seg.cancel_acked = false;
        Some(reason)
    }

    fn apply_goal_rejection(&mut self, rej: QueuedGoal, rej_reason: &str, mono_s: f64, now_s: f64) {
        if self.terminate_on_estop(rej_reason, now_s) || !self.control.running() { return; }
        let permanent = ["unreachable", "no_go", "blocked", "outside", "invalid", "failed"]
            .iter().any(|k| rej_reason.contains(k));
        let retries = match self.last_rejected_goal {
            Some((prev, n)) if (prev.x - rej.target.x).hypot(prev.y - rej.target.y) < 0.05 => n + 1,
            _ => 1,
        };
        if permanent || retries >= 2 {
            push_bounded(&mut self.failed_blacklisted, pose3d(rej.target, 0.0));
            self.last_rejected_goal = None;
            self.last_decision = ExploreDecision::default();
        } else {
            self.last_rejected_goal = Some((rej.target, retries));
            self.queued = Some(rej);
        }
        self.next_goal_dispatch_s = mono_s + self.cfg.command_retry_s;
    }

    fn request_seg_cancel(&mut self, io: &BusIo, reason: &str, cmd_s: f64, promote_handoff: bool, release_handoff: bool) -> bool {
        if promote_handoff && self.pending_seg.is_none() { self.pending_seg = self.handoff_seg.take(); }
        let Some(ref mut seg) = self.pending_seg else { return false };
        if let Some(h) = self.handoff_seg.take() {
            if release_handoff && self.control.active() { self.policy.remove_selected_goal(h.selected_target); }
            self.alt_cancel_req_id = Some(h.binding.request_id);
        }
        if seg.phase != SegmentPhase::CancelRequested {
            seg.phase = SegmentPhase::CancelRequested;
            seg.phase_started_s = cmd_s;
            seg.cancel_acked = false;
            self.send_pending_seg(io, SEGMENT_CMD_CANCEL, reason, cmd_s);
        }
        true
    }

    fn promote_handoff(&mut self, io: &BusIo, mut h: PendingSegment, gen: u64, cmd_s: f64, reset_budget: bool, reason_text: String) {
        self.consecutive_segment_timeouts = 0;
        self.pending_seg = None;
        h.exec_gen = gen;
        h.phase_started_s = cmd_s;
        h.deadline_reported = false;
        self.alt_cancel_req_id = None;
        if self.control.running() {
            h.phase = SegmentPhase::Executing;
            self.pending_seg = Some(h);
            if reset_budget { self.policy.reset_segment_budget(); }
            self.counters.rolling_replans += 1;
            self.last_reason = reason_text;
        } else {
            h.phase = SegmentPhase::CancelRequested;
            h.cancel_acked = false;
            self.pending_seg = Some(h);
            self.send_pending_seg(io, SEGMENT_CMD_CANCEL, "exploration_stopped_during_handoff", cmd_s);
            self.last_reason = "exploration_handoff_cancelled_after_stop".into();
        }
    }

    fn apply_seg_state_outcome(&mut self, seg: &PendingSegment, state: Option<i32>, reason: &str, primary: bool) {
        let estop = is_estop_reason(reason);
        match state {
            Some(SEGMENT_STATE_REACHED) => {
                push_bounded(&mut self.visited, pose3d(seg.target, seg.target_z));
                self.policy.reset_segment_budget();
                if primary { self.counters.goals_reached += 1; }
            }
            Some(SEGMENT_STATE_FAILED) | None if !estop => {
                self.handle_segment_failure(seg, reason);
                if primary {
                    if state.is_some() { self.counters.goal_failures += 1; }
                    self.last_decision = ExploreDecision::default();
                }
            }
            Some(SEGMENT_STATE_CANCELLED) if !estop && self.control.active() && self.lifecycle.active() => {
                self.policy.remove_selected_goal(seg.selected_target);
                if primary { self.last_decision = ExploreDecision::default(); }
            }
            _ => {}
        }
    }

    fn finish_segment_terminal(&mut self, term_gen: u64, term_state: Option<i32>, reason: &str, stop_prefix: &str, now_s: f64) {
        let Some(seg) = self.pending_seg.take() else { return };
        self.alt_cancel_req_id = None;
        if self.lifecycle.stop_confirmation_pending() {
            let _ = self.lifecycle.confirm_motion_stop(&mut self.outbox, now_s, &format!("{stop_prefix}:{reason}"));
        }
        if let Some(snap_gen) = self.snapshot.as_ref().filter(|s| same_map_epoch(&seg.map, &s.identity)).map(|s| s.identity.generation) {
            self.apply_seg_state_outcome(&seg, term_state, reason, true);
            if term_state.is_none() || self.handoff_seg.is_none() {
                self.seg_barrier = Some(SegmentReplanBarrier {
                    map: seg.map,
                    terminal_generation: seg.binding.minimum_generation.max(term_gen).max(snap_gen),
                });
            }
        }
        self.counters.segment_terminals += 1;
        self.queued = None;
        if !self.terminate_on_estop(reason, now_s) {
            self.last_reason = format!("exploration_segment_terminal:{reason}");
        }
    }

    fn advance_goal_lane(&mut self, io: &BusIo, cmd_s: f64, acks: &[msg::NavigationCommandAck], cancel_only: bool) {
        let ready = io.nav_ready();
        for w in self.goal_lane.advance(cmd_s, ready, acks) {
            if !cancel_only || w.kind == enums::NavigationCommandKind::TASK_CANCEL {
                let ok = io.send_nav_cmd(&w, self.robot_z);
                self.goal_lane.record_write_result(&w.request_id, ok);
            }
        }
    }

    fn dispatch_live_seg(
        &mut self, io: &BusIo, cmd_s: f64, reason: &str, min_shift_from: Option<(f64, f64, f64)>,
    ) -> Option<PendingSegment> {
        let (snap, (robot_pose, _)) = (self.snapshot.as_ref()?, self.robot?);
        let dec = &self.last_decision;
        let target = LtExplorePose2D { x: dec.goal_x, y: dec.goal_y, yaw: dec.goal_yaw };
        let tz = if !snap.surfaces.is_empty() && dec.goal_z.is_finite() { dec.goal_z } else { self.robot_z };
        let limit = if self.policy.has_shrunk_budget() {
            self.policy.effective_segment_path_m().min(segment_clamp_m(self.cfg.segment_max_distance_m))
        } else { segment_clamp_m(self.cfg.segment_max_distance_m) };
        let (clamped, cz) = clamp_segment_target(
            &snap.grid, &snap.surfaces, robot_pose, self.robot_z, target, tz, limit, self.cfg.policy.surface_risk_limit,
        );
        let selected_target = pose3d(target, tz);
        if min_shift_from.is_some_and(|(ox, oy, oz)| (clamped.x - ox).hypot(clamped.y - oy).hypot(cz - oz) < 1.0) {
            self.policy.remove_selected_goal(selected_target);
            return None;
        }
        let far_target = dec.far_goal.or_else(|| {
            ((clamped.x - target.x).hypot(clamped.y - target.y).hypot(cz - tz) > 0.35).then_some(selected_target)
        });
        self.seg_seq += 1;
        let seg = PendingSegment {
            target: clamped, target_z: cz, selected_target, far_target, map: snap.identity.clone(),
            binding: SegmentBinding {
                request_id: format!("{}-segment-{}", self.req_prefix, self.seg_seq),
                session_id: snap.identity.session_id.clone(),
                reset_epoch: snap.identity.reset_epoch,
                minimum_generation: snap.identity.generation,
            },
            phase: SegmentPhase::AwaitingExecuteAck, exec_gen: 0,
            phase_started_s: cmd_s, deadline_reported: false, cancel_acked: false,
        };
        io.send_seg_req(&seg, SEGMENT_CMD_EXECUTE, reason);
        self.counters.segment_requests += 1;
        Some(seg)
    }

    fn drain_tf_and_odom(&mut self, io: &BusIo, mono_s: f64) {
        for sub in [&io.tf_sub, &io.tf_static_sub] {
            while let Ok(Some((tf, _))) = sub.take() {
                self.counters.tf_messages += 1;
                if let Some(t) = RigidTransform::from_tf_map_odom(&tf) {
                    self.map_odom = Some(t);
                    self.map_odom_recv_s = mono_s;
                }
            }
        }
        while let Ok(Some((odom, _))) = io.odom_sub.take() {
            self.counters.odometry_messages += 1;
            let frame = odom.header.frame_id.as_str();
            let parsed = if frame != "map" && frame != "odom" { Err("odometry_frame_unsupported") }
                else if let Some(ob) = RigidTransform::from_odometry(&odom) {
                    if !(ob.stamp_s.is_finite() && ob.stamp_s > 0.0) { Err("odometry_stale") }
                    else if frame == "map" { Ok(ob) }
                    else if let Some(mo) = self.map_odom {
                        if !mo.stamp_s.is_finite() || mo.stamp_s <= 0.0
                            || !stamp_fresh(self.map_odom_recv_s, mono_s, self.cfg.input_gate.transform_max_age_s, self.cfg.input_gate.future_tolerance_s)
                        { Err("map_odom_transform_stale") } else { Ok(mo.compose(&ob)) }
                    } else { Err("map_odom_transform_missing") }
                } else { Err("odometry_pose_invalid") };
            match parsed {
                Ok(mb) => {
                    let p = mb.to_pose6d();
                    self.robot = Some((LtExplorePose2D { x: p.x, y: p.y, yaw: p.yaw }, mono_s));
                    self.robot_z = p.z;
                }
                Err(r) => { self.counters.odometry_rejected += 1; self.last_reason = r.into(); }
            }
        }
    }

    fn drain_cmd_acks(&mut self, io: &BusIo, shutting_down: bool) -> Vec<msg::NavigationCommandAck> {
        let mut acks = Vec::new();
        while let Ok(Some((ack, _))) = io.cmd_ack_sub.take() {
            if shutting_down && self.goal_lane.active().is_some_and(|p| {
                ack.task_id == p.task_id && ack.kind == enums::NavigationCommandKind::TASK_CANCEL
                    && !p.cancel_req_id.is_empty() && ack.request_id == p.cancel_req_id
                    && !ack.accepted && matches!(ack.reason.as_str(), "no_active_goal" | "task_not_active")
            }) {
                self.goal_lane.finish_goal();
            }
            acks.push(ack);
        }
        acks
    }

    fn drain_goal_status(&mut self, io: &BusIo, now_s: f64, shutting_down: bool) {
        while let Ok(Some((gs, _))) = io.goal_status_sub.take() {
            if !shutting_down {
                self.counters.goal_status_messages += 1;
                if !is_known_goal_state(gs.state) { continue; }
            }
            let Some((p_target, current_map)) = self.goal_lane.active()
                .filter(|p| p.matches_goal_status(&gs))
                .map(|p| (p.target, self.snapshot.as_ref().is_some_and(|s| same_map_epoch(&p.map, &s.identity))))
            else { continue };
            if shutting_down {
                if is_terminal_goal_state(gs.state) { self.goal_lane.finish_goal(); }
                continue;
            }
            let st_reason = if gs.reason.is_empty() { goal_state_name(gs.state).to_owned() } else { gs.reason.clone() };
            if !is_terminal_goal_state(gs.state) {
                self.last_reason = format!("exploration_goal_{st_reason}");
                continue;
            }
            self.goal_lane.finish_goal();
            if self.lifecycle.stop_confirmation_pending() {
                let _ = self.lifecycle.confirm_motion_stop(&mut self.outbox, now_s, &format!("navigation_goal_terminal_after_stop:{st_reason}"));
            }
            self.cancel_reason = None;
            match gs.state {
                enums::NavigationGoalState::REACHED => {
                    if current_map { push_bounded(&mut self.visited, pose3d(p_target, 0.0)); }
                    self.counters.goals_reached += 1;
                    self.last_reason = "exploration_goal_reached".into();
                }
                enums::NavigationGoalState::FAILED => {
                    if current_map && !is_estop_reason(&st_reason) { push_bounded(&mut self.failed_blacklisted, pose3d(p_target, 0.0)); }
                    self.queued = None;
                    self.last_decision = ExploreDecision::default();
                    self.counters.goal_failures += 1;
                    if !self.terminate_on_estop(&st_reason, now_s) { self.last_reason = format!("exploration_goal_failed:{st_reason}"); }
                }
                _ => {
                    if current_map && self.control.active() && self.lifecycle.active() && !is_estop_reason(&st_reason) {
                        self.policy.remove_selected_goal(pose3d(p_target, 0.0));
                        self.last_decision = ExploreDecision::default();
                    }
                    if !self.terminate_on_estop(&st_reason, now_s) { self.last_reason = format!("exploration_goal_cancelled:{st_reason}"); }
                }
            }
        }
    }

    fn drain_seg_acks(&mut self, io: &BusIo, cmd_s: f64, now_s: f64, shutting_down: bool) {
        while let Ok(Some((ack, _))) = io.seg_ack_sub.take() {
            if shutting_down {
                if let Some(ref mut seg) = self.pending_seg {
                    if ack.kind == SEGMENT_CMD_CANCEL && seg.binding.matches_ack(&ack, seg.exec_gen) {
                        if ack.accepted {
                            seg.cancel_acked = true;
                            if seg.exec_gen == 0 { self.pending_seg = None; }
                        } else if matches!(ack.reason.as_str(), "no_active_segment" | "segment_not_active") {
                            self.pending_seg = None;
                        }
                    }
                }
                continue;
            }
            self.counters.segment_ack_messages += 1;
            if let Some(h) = self.handoff_seg.take() {
                if h.binding.matches_execute_ack(&ack) {
                    if ack.accepted {
                        self.promote_handoff(io, h, ack.generation, cmd_s, true, format!("live_route_replan_accepted:{}", ack.reason));
                    } else if !self.terminate_on_estop(&ack.reason, now_s) {
                        if self.snapshot.as_ref().is_some_and(|s| same_map_epoch(&h.map, &s.identity)) {
                            self.handle_segment_failure(&h, &ack.reason);
                        }
                        self.last_reason = format!("live_route_replan_rejected:{}", ack.reason);
                    }
                    continue;
                }
                self.handoff_seg = Some(h);
            }
            let mut reject_term: Option<(u64, String)> = None;
            if let Some(ref mut seg) = self.pending_seg {
                let expected = if seg.phase == SegmentPhase::CancelRequested { SEGMENT_CMD_CANCEL } else { SEGMENT_CMD_EXECUTE };
                let kind_ok = ack.kind == expected || (seg.phase == SegmentPhase::CancelRequested && ack.kind == SEGMENT_CMD_EXECUTE);
                let unbound_rej = !ack.accepted && seg.exec_gen == 0 && seg.binding.matches_execute_ack(&ack);
                if kind_ok && (unbound_rej || seg.binding.matches_ack(&ack, seg.exec_gen)) {
                    if seg.exec_gen == 0 && (ack.kind == SEGMENT_CMD_EXECUTE || ack.accepted) { seg.exec_gen = ack.generation; }
                    if !ack.accepted && ack.kind == SEGMENT_CMD_EXECUTE {
                        reject_term = Some((if ack.generation == 0 { seg.binding.minimum_generation } else { ack.generation }, ack.reason.clone()));
                    } else {
                        if ack.accepted { self.consecutive_segment_timeouts = 0; }
                        if seg.phase == SegmentPhase::CancelRequested && ack.kind == SEGMENT_CMD_CANCEL && ack.accepted {
                            seg.cancel_acked = true;
                        } else if seg.phase == SegmentPhase::AwaitingExecuteAck && ack.accepted {
                            seg.phase = SegmentPhase::Executing;
                            seg.phase_started_s = cmd_s;
                            seg.deadline_reported = false;
                        } else if seg.phase == SegmentPhase::CancelRequested && !ack.accepted {
                            let _ = self.lifecycle.record_stop_failure(&mut self.outbox, now_s, &format!("exploration_segment_cancel_rejected:{}", ack.reason));
                        }
                        self.last_reason = if ack.accepted {
                            format!("exploration_segment_acknowledged:{}", ack.reason)
                        } else {
                            format!("exploration_segment_cancel_rejected:{}", ack.reason)
                        };
                    }
                }
            }
            if let Some((term_gen, reason)) = reject_term {
                self.finish_segment_terminal(term_gen, None, &reason, "exploration_segment_execute_rejected_no_motion", now_s);
            }
        }
    }

    fn drain_seg_status(&mut self, io: &BusIo, cmd_s: f64, now_s: f64, shutting_down: bool) {
        while let Ok(Some((st, _))) = io.seg_status_sub.take() {
            if !shutting_down {
                self.counters.segment_status_messages += 1;
                if let Some(h) = self.handoff_seg.take() {
                    if h.binding.matches_status(&st, h.exec_gen) {
                        if is_terminal_segment_state(st.state) {
                            if !self.terminate_on_estop(&st.reason, now_s)
                                && self.snapshot.as_ref().is_some_and(|s| same_map_epoch(&h.map, &s.identity))
                            {
                                self.apply_seg_state_outcome(&h, Some(st.state), &st.reason, false);
                            }
                        } else {
                            self.promote_handoff(io, h, st.generation, cmd_s, false, format!("live_route_replan_status:{}", st.reason));
                        }
                        continue;
                    }
                    self.handoff_seg = Some(h);
                }
            }
            let mut finish_term: Option<(u64, i32, String)> = None;
            if let Some(ref mut seg) = self.pending_seg {
                let terminal = is_terminal_segment_state(st.state);
                let alt_match = terminal
                    && (shutting_down || seg.phase == SegmentPhase::CancelRequested)
                    && self.alt_cancel_req_id.as_deref() == Some(st.request_id.as_str());
                if alt_match {
                    finish_term = Some((st.generation, st.state, st.reason.clone()));
                } else if seg.binding.matches_status(&st, seg.exec_gen) {
                    if !shutting_down && seg.exec_gen == 0 { seg.exec_gen = st.generation; }
                    if terminal {
                        finish_term = Some((st.generation, st.state, st.reason.clone()));
                    } else if !shutting_down && seg.phase == SegmentPhase::AwaitingExecuteAck {
                        self.consecutive_segment_timeouts = 0;
                        seg.phase = SegmentPhase::Executing;
                        seg.phase_started_s = cmd_s;
                        seg.deadline_reported = false;
                        self.last_reason = format!("exploration_segment_status:{}", st.reason);
                    }
                }
            }
            if let Some((term_gen, term_state, reason)) = finish_term {
                if shutting_down {
                    self.pending_seg = None;
                    self.alt_cancel_req_id = None;
                    self.counters.segment_terminals += 1;
                } else {
                    self.finish_segment_terminal(term_gen, Some(term_state), &reason, "exploration_segment_terminal_after_stop", now_s);
                }
            }
        }
        if !shutting_down {
            if let (Some(ref barrier), Some(ref snap)) = (&self.seg_barrier, &self.snapshot) {
                if barrier.satisfied(&snap.identity) {
                    self.seg_barrier = None;
                    self.last_decision = ExploreDecision::default();
                    self.last_reason = "exploration_segment_replan_ready".into();
                }
            }
        }
    }

    fn apply_configure_route(&mut self, m: &msg::ExplorationCommandRequest) -> Result<(), String> {
        if m.request_id.is_empty() { return Err("exploration_request_id_empty".into()); }
        if m.header.frame_id != "map" { return Err("exploration_command_frame_must_be_map".into()); }
        if self.control.active() || self.goal_lane.active().is_some() || self.pending_seg.is_some()
            || self.handoff_seg.is_some() || self.lifecycle.stop_confirmation_pending()
        { return Err("exploration_active".into()); }
        let next_route = Route::parse(&m.route).ok_or("invalid_exploration_route")?;
        if next_route == Route::Map {
            if m.map_id.is_empty() || m.map_content_epoch <= 0 || m.occupancy_path.is_empty() {
                return Err("invalid_map_route_configuration".into());
            }
            let grid = load_saved_coverage_grid(Path::new(&m.occupancy_path), self.cfg.policy.max_grid_cells)
                .map_err(|e| format!("saved_map_load_failed:{e}"))?;
            self.saved_coverage = Some(grid);
            self.cfg.expected_map_id = m.map_id.clone();
            self.cfg.expected_map_content_epoch = m.map_content_epoch;
            self.cfg.expected_map_frame = if m.map_frame.is_empty() { "map".into() } else { m.map_frame.clone() };
            self.cfg.occupancy_path = Some(PathBuf::from(&m.occupancy_path));
        } else {
            self.saved_coverage = None;
            self.cfg.expected_map_id.clear();
            self.cfg.expected_map_content_epoch = 0;
            self.cfg.expected_map_frame.clear();
            self.cfg.occupancy_path = None;
        }
        self.cfg.route = next_route;
        if !m.product_session_id.is_empty() { self.cfg.product_session_id = m.product_session_id.clone(); }
        self.snapshot = None;
        self.reset_run_state(true, true, true);
        self.clear_seg_handoff();
        Ok(())
    }

    fn handle_configure_route(&mut self, io: &BusIo, m: &msg::ExplorationCommandRequest) {
        let ack_sess = if m.product_session_id.is_empty() { self.cfg.product_session_id.clone() } else { m.product_session_id.clone() };
        let (ok, reason) = match self.apply_configure_route(m) {
            Ok(()) => { self.counters.control_accepted += 1; (true, "route_configured".to_owned()) }
            Err(r) => { self.counters.control_rejected += 1; (false, r) }
        };
        self.last_reason = reason.clone();
        io.send_ctrl_ack(&m.request_id, "", m.kind, ok, false, &reason, &ack_sess, 0);
    }

    fn handle_control_requests(
        &mut self, io: &BusIo, pending_ctrl: &mut Option<msg::ExplorationCommandRequest>,
        robot_fresh: bool, snapshot_route_bound: bool, cmd_s: f64, mono_s: f64, now_s: f64,
    ) {
        use enums::ExplorationCommandKind as K;
        let mut ctrl_msgs: Vec<_> = pending_ctrl.take().into_iter().collect();
        while let Ok(Some((m, _))) = io.ctrl_sub.take() { ctrl_msgs.push(m); }
        for m in ctrl_msgs {
            self.counters.control_messages += 1;
            if m.kind == K::CONFIGURE_ROUTE { self.handle_configure_route(io, &m); continue; }
            let motion_before = self.goal_lane.active().is_some() || self.pending_seg.is_some() || self.handoff_seg.is_some();
            let is_stop_cmd = matches!(m.kind, K::PAUSE | K::STOP);
            let req_slots = if m.kind == K::START { 2 }
                else if is_stop_cmd && self.lifecycle.stop_confirmation_pending() { 0 }
                else if is_stop_cmd && motion_before { MOTION_STOP_RESERVE }
                else { 1 };
            let cap_ok = if is_stop_cmd { self.outbox.can_record_motion_stop(req_slots) } else { self.outbox.can_record(req_slots) };
            let ctrl_in = ControlInput {
                cmd: &m, expected_session_id: &self.cfg.product_session_id, now_s,
                max_age_s: self.cfg.control_max_age_s, future_tolerance_s: self.cfg.input_gate.future_tolerance_s,
                max_directed_target_ttl_s: self.cfg.directed_target_max_ttl_s,
                inputs_ready: robot_fresh && snapshot_route_bound, snapshot_ready: snapshot_route_bound,
                goal_pending: motion_before,
                cancellation_pending: self.cancel_reason.is_some() || self.pending_seg.as_ref().is_some_and(|s| s.phase == SegmentPhase::CancelRequested),
                event_capacity_ready: cap_ok,
            };
            let mut outcome = self.control.apply(&ctrl_in);
            if !outcome.duplicate && outcome.accepted && outcome.set_directed_target {
                let res = self.snapshot.as_ref().ok_or("exploration_snapshot_not_ready").and_then(|snap| {
                    self.directed.set(&outcome.product_session_id, &snap.identity, m.directed_target_x, m.directed_target_y, m.directed_target_ttl_s, mono_s)
                });
                match res {
                    Ok(rev) => {
                        outcome.intent_revision = rev;
                        self.control.record_intent_outcome(&m.request_id, true, &outcome.reason, rev);
                        self.last_decision = ExploreDecision::default();
                        self.counters.directed_targets_set += 1;
                    }
                    Err(err) => {
                        outcome.accepted = false;
                        outcome.reason = err.into();
                        outcome.clear_queue = false;
                        outcome.request_cancel = false;
                        self.control.record_intent_outcome(&m.request_id, false, err, self.directed.revision());
                    }
                }
            } else if !outcome.duplicate && outcome.accepted && outcome.clear_directed_target {
                if m.kind == K::CLEAR_DIRECTED_TARGET {
                    let (changed, rev, reason) = self.directed.clear();
                    outcome.reason = reason.into();
                    outcome.intent_revision = rev;
                    self.control.record_intent_outcome(&m.request_id, true, reason, rev);
                    if changed {
                        self.last_decision = ExploreDecision::default();
                        self.counters.directed_targets_cleared += 1;
                    } else {
                        outcome.clear_queue = false;
                        outcome.request_cancel = false;
                    }
                } else {
                    self.directed.reset();
                    outcome.intent_revision = 0;
                    self.control.record_intent_revision(&m.request_id, 0);
                }
            }
            if !outcome.duplicate && outcome.accepted {
                let cmd_reason = if m.reason.is_empty() { &outcome.reason } else { &m.reason };
                match m.kind {
                    K::START => if let Some(ref snap) = self.snapshot {
                        let _ = self.lifecycle.start(&mut self.outbox, RunBinding {
                            exploration_run_id: m.exploration_run_id.clone(), start_request_id: m.request_id.clone(),
                            product_session_id: self.cfg.product_session_id.clone(), route: self.cfg.route.as_str().into(),
                            map_id: snap.identity.map_id.clone(), map_content_epoch: snap.identity.map_content_epoch,
                        }, now_s, &outcome.reason);
                    },
                    K::PAUSE if outcome.reason == "exploration_pause_admitted" => {
                        let _ = self.lifecycle.pause(&mut self.outbox, &m.request_id, now_s, cmd_reason, motion_before);
                    }
                    K::RESUME if outcome.reason == "exploration_resume_admitted" => {
                        let _ = self.lifecycle.resume(&mut self.outbox, &m.request_id, now_s, cmd_reason);
                    }
                    K::STOP if outcome.reason == "exploration_stop_admitted" => {
                        let _ = self.lifecycle.cancel(&mut self.outbox, &m.request_id, now_s, cmd_reason, motion_before);
                    }
                    _ => {}
                }
            }
            if outcome.clear_queue { self.queued = None; }
            if outcome.clear_history { self.clear_history(); }
            if outcome.reset_planner {
                self.policy.reset();
                self.consecutive_segment_timeouts = 0;
                self.last_decision = ExploreDecision::default();
            }
            if outcome.request_cancel {
                let reason = if outcome.cancel_reason.is_empty() { "exploration_control_cancel" } else { &outcome.cancel_reason };
                if !self.request_seg_cancel(io, reason, cmd_s, true, true) && self.goal_lane.active().is_some() {
                    self.cancel_reason = Some(reason.to_owned());
                }
            }
            io.send_ctrl_ack(&m.request_id, &outcome.exploration_run_id, m.kind, outcome.accepted, outcome.duplicate, &outcome.reason, &outcome.product_session_id, outcome.intent_revision);
            if outcome.duplicate { self.counters.control_duplicates += 1; }
            else if outcome.accepted { self.counters.control_accepted += 1; }
            else { self.counters.control_rejected += 1; }
            self.last_reason = outcome.reason;
        }
    }

    fn step_segment_timers(&mut self, io: &BusIo, cmd_s: f64, now_s: f64) {
        if let Some(ref h) = self.handoff_seg {
            if cmd_s - h.phase_started_s >= self.cmd_timeout_s {
                self.policy.remove_selected_goal(h.selected_target);
                self.handoff_seg = None;
                self.last_reason = "live_route_replan_ack_timeout".into();
            }
        }
        let Some((phase, phase_started_s, deadline_reported, cancel_acked)) = self.pending_seg.as_ref()
            .map(|s| (s.phase, s.phase_started_s, s.deadline_reported, s.cancel_acked))
        else { return };
        let phase_limit = if phase == SegmentPhase::Executing { self.cfg.goal_timeout_s } else { self.cmd_timeout_s };
        let mut emit: Option<(i32, &str)> = None;
        if cmd_s - phase_started_s >= phase_limit {
            if let Some(reason) = self.apply_segment_timeout(cmd_s, now_s) {
                let kind = if self.pending_seg.as_ref().unwrap().phase == SegmentPhase::AwaitingExecuteAck {
                    SEGMENT_CMD_EXECUTE
                } else { SEGMENT_CMD_CANCEL };
                emit = Some((kind, reason));
                self.last_reason = reason.into();
            } else {
                self.last_reason = "exploration_segment_cancel_motion_stop_unconfirmed".into();
                // Retain pending_seg until navd confirms terminal status; retry cancel slowly if unacked.
                if !self.pending_seg.as_ref().unwrap().cancel_acked
                    && (self.last_seg_attempt_s < 0.0 || cmd_s - self.last_seg_attempt_s >= self.cmd_timeout_s)
                {
                    emit = Some((SEGMENT_CMD_CANCEL, "exploration_segment_cancel_retry"));
                }
            }
        } else if (phase == SegmentPhase::AwaitingExecuteAck || phase == SegmentPhase::CancelRequested)
            && !deadline_reported && !(phase == SegmentPhase::CancelRequested && cancel_acked)
            && (self.last_seg_attempt_s < 0.0 || cmd_s - self.last_seg_attempt_s >= self.cfg.command_retry_s)
        {
            let retry_cancel = phase == SegmentPhase::CancelRequested;
            emit = Some((
                if retry_cancel { SEGMENT_CMD_CANCEL } else { SEGMENT_CMD_EXECUTE },
                if retry_cancel { "exploration_segment_cancel_retry" } else { "goal_outside_static_map" },
            ));
        }
        if let Some((kind, reason)) = emit {
            self.send_pending_seg(io, kind, reason, cmd_s);
        }
    }

    fn step_goal_lane(
        &mut self, io: &BusIo, cmd_acks: &[msg::NavigationCommandAck],
        robot_fresh: bool, snapshot_route_bound: bool, cmd_s: f64, mono_s: f64, now_s: f64,
    ) {
        if let Some(p) = self.goal_lane.active() {
            if self.cancel_reason.is_none() {
                if !robot_fresh { self.cancel_reason = Some("exploration_odometry_stale".into()); }
                else if !snapshot_route_bound { self.cancel_reason = Some("exploration_snapshot_stale".into()); }
                else if p.start_acked && mono_s - p.accepted_s > self.cfg.goal_timeout_s {
                    self.cancel_reason = Some("exploration_goal_timeout".into());
                    self.counters.goals_timed_out += 1;
                }
            }
        }
        if self.control.running() && self.goal_lane.active().is_none() && self.pending_seg.is_none()
            && self.seg_barrier.is_none() && self.cancel_reason.is_none()
            && robot_fresh && snapshot_route_bound && mono_s >= self.next_goal_dispatch_s
        {
            if let Some(q) = self.queued.take() {
                if same_map_epoch(&q.map, &self.snapshot.as_ref().unwrap().identity) {
                    self.goal_seq += 1;
                    let task_id = format!("{}-task-{}", self.req_prefix, self.goal_seq);
                    let req_id = format!("{}-request-{}", self.req_prefix, self.goal_seq);
                    self.goal_lane.begin_goal(task_id, req_id, q.target, q.map, mono_s, cmd_s);
                    self.last_reason = "exploration_goal_dispatching".into();
                } else {
                    self.last_reason = "queued_goal_map_epoch_changed".into();
                }
            }
        }
        if let Some(cr) = self.cancel_reason.clone() {
            if self.goal_lane.active().is_some_and(|p| !p.cancel_acked) && !self.goal_lane.request_cancel(&cr, cmd_s) {
                self.cancel_reason = None;
                if self.lifecycle.stop_confirmation_pending() {
                    let _ = self.lifecycle.confirm_motion_stop(&mut self.outbox, now_s, "navigation_goal_not_dispatched");
                }
                self.last_reason = "exploration_goal_cancelled_before_dispatch".into();
            }
        }
        for ack in cmd_acks {
            let mut rejected_goal: Option<(QueuedGoal, String)> = None;
            if let Some(p) = self.goal_lane.active_mut().filter(|p| ack.task_id == p.task_id) {
                if ack.kind == enums::NavigationCommandKind::GOAL && ack.request_id == p.start_req_id {
                    if ack.accepted {
                        if !p.start_acked { p.start_acked = true; p.accepted_s = mono_s; self.counters.goals_accepted += 1; }
                        self.last_rejected_goal = None;
                        if self.cancel_reason.is_none() { self.last_reason = "exploration_goal_accepted".into(); }
                    } else {
                        self.counters.goals_rejected += 1;
                        self.last_reason = format!("exploration_goal_rejected:{}", ack.reason);
                        rejected_goal = Some((QueuedGoal { target: p.target, map: p.map.clone() }, ack.reason.clone()));
                    }
                } else if ack.kind == enums::NavigationCommandKind::TASK_CANCEL
                    && !p.cancel_req_id.is_empty() && ack.request_id == p.cancel_req_id
                {
                    if ack.accepted {
                        if !p.cancel_acked { self.counters.cancels_accepted += 1; }
                        p.cancel_acked = true;
                        self.last_reason = "exploration_cancel_acknowledged".into();
                    } else {
                        self.counters.cancels_rejected += 1;
                        self.last_reason = format!("exploration_cancel_rejected:{}", ack.reason);
                        let _ = self.lifecycle.record_stop_failure(&mut self.outbox, now_s, &self.last_reason);
                    }
                }
            }
            if let Some((rej, rej_reason)) = rejected_goal {
                self.goal_lane.finish_goal();
                if self.cancel_reason.is_some() {
                    self.cancel_reason = None;
                    if self.lifecycle.stop_confirmation_pending() {
                        let _ = self.lifecycle.confirm_motion_stop(&mut self.outbox, now_s, "navigation_goal_rejected_before_motion");
                    }
                    let _ = self.terminate_on_estop(&rej_reason, now_s);
                } else {
                    self.apply_goal_rejection(rej, &rej_reason, mono_s, now_s);
                }
            }
        }
        self.advance_goal_lane(io, cmd_s, cmd_acks, false);
        match self.goal_lane.take_deadline() {
            Some(GoalCommandDeadline::StartAck) => {
                let reason = "exploration_goal_start_ack_timeout";
                if self.lifecycle.active() && !self.lifecycle.stop_confirmation_pending() {
                    let _ = self.lifecycle.fail(&mut self.outbox, now_s, reason, true);
                }
                self.control.complete();
                self.cancel_reason = Some(reason.into());
                self.last_reason = reason.into();
            }
            Some(GoalCommandDeadline::CancelTerminal) => {
                let reason = "exploration_goal_cancel_motion_stop_unconfirmed";
                let _ = self.lifecycle.record_stop_failure(&mut self.outbox, now_s, reason);
                self.goal_lane.finish_goal();
                self.cancel_reason = None;
                self.last_reason = reason.into();
            }
            None => {}
        }
    }

    fn runtime_state(&self, robot_fresh: bool, snapshot_route_bound: bool) -> &'static str {
        if self.cancel_reason.is_some() || self.pending_seg.as_ref().is_some_and(|s| s.phase == SegmentPhase::CancelRequested) { "cancelling" }
        else if !self.control.active() { "idle" }
        else if self.control.paused() { "paused" }
        else if let Some(ref s) = self.pending_seg {
            if s.phase == SegmentPhase::AwaitingExecuteAck { "segment_dispatching" } else { "segment_executing" }
        } else if let Some(p) = self.goal_lane.active() { if p.start_acked { "executing" } else { "dispatching" } }
        else if self.queued.is_some() { "dispatching" }
        else if self.seg_barrier.is_some() { "waiting_segment_snapshot" }
        else if !robot_fresh { "waiting_odometry" }
        else if !snapshot_route_bound { "waiting_map" }
        else if self.last_decision.done { "complete" }
        else { "planning" }
    }
}

fn run(cfg: Config) -> Result<(), String> {
    let boot_id = format!(
        "explore-rs-{}-{:x}", std::process::id(),
        SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_nanos() as u64
    );
    let io = BusIo::open(cfg.domain_id, &boot_id)?;
    let mut d = ExploreDaemon::new(cfg, boot_id, 64, 256)?;
    let started_mono = Instant::now();
    let period = Duration::from_secs_f64((1.0 / d.cfg.tick_hz).max(0.01));
    let mut pending_ctrl: Option<msg::ExplorationCommandRequest> = None;

    macro_rules! plan_policy_step {
        ($snap:expr, $robot_pose:expr, $route:expr, $saved:expr, $mono_s:expr) => {{
            d.counters.plans += 1;
            let dir_target = d.directed.current(d.control.session_id(), &$snap.identity, $mono_s)
                .map(|t| DirectedTarget { x: t.x, y: t.y });
            let (exp_view, obs_view) = match ($route, $saved) {
                (Route::Map, Some(saved)) => (saved.view(), Some($snap.grid.view())),
                _ => ($snap.grid.view(), None),
            };
            let input = ExploreInput {
                exploration_grid: exp_view, live_observation_grid: obs_view, robot_pose: $robot_pose,
                robot_z: d.robot_z, surfaces_3d: &$snap.surfaces, visited_goals: &d.visited,
                failed_goals: &d.failed_blacklisted, stamp_s: $snap.stamp_s, map_frame: "map",
                directed_target: dir_target, directed_intent_revision: d.directed.revision(), map: $snap.identity.clone(),
            };
            d.policy.plan(&input, || STOP_REQUESTED.load(Ordering::Relaxed))
        }};
    }

    macro_rules! emit_status {
        ($state:expr, $active:expr, $paused:expr, $ready:expr, $now_s:expr) => {
            if let Some(ref status_path) = d.cfg.status_file {
                let (snapshot, cfg, outbox, counters) = (&d.snapshot, &d.cfg, &d.outbox, &d.counters);
                let (diag, ob) = (&d.last_decision.diagnostics, outbox.stats());
                let (map_id_s, map_epoch_s, reset_ep_s, gen_s, live_s) = match snapshot.as_ref() {
                    Some(s) => (s.identity.map_id.as_str(), s.identity.map_content_epoch, s.identity.reset_epoch, s.identity.generation, s.identity.live),
                    None => (cfg.expected_map_id.as_str(), cfg.expected_map_content_epoch, 0, 0, cfg.route == Route::Live),
                };
                write_status_file(status_path, &json!({
                    "schema_version": "lingtu.explore.status.v2", "endpoint": "lingtu_explore_dds", "runtime": "rust",
                    "boot_id": outbox.boot_id(), "producer_boot_id": outbox.boot_id(),
                    "product": cfg.product, "product_session_id": cfg.product_session_id,
                    "stamp_s": $now_s, "boottime_ns": now_boottime_ns(),
                    "domain_id": cfg.domain_id, "route": cfg.route.as_str(),
                    "map": { "frame_id": "map", "map_id": map_id_s, "map_content_epoch": map_epoch_s, "reset_epoch": reset_ep_s, "generation": gen_s, "live": live_s },
                    "state": $state, "reason": d.last_reason, "active": $active, "paused": $paused,
                    "exploration_run_id": d.control.run_id(), "ready": $ready,
                    "pending_goal": d.goal_lane.active().map(|p| json!({
                        "x": p.target.x, "y": p.target.y, "task_id": p.task_id, "request_id": p.start_req_id, "start_acked": p.start_acked,
                    })),
                    "pending_segment": d.pending_seg.as_ref().map(|s| json!({
                        "x": s.target.x, "y": s.target.y, "request_id": s.binding.request_id, "phase": s.phase.as_str(),
                    })),
                    "planner": {
                        "phase": diag.phase, "accepted_generation": diag.accepted_generation,
                        "accepted_intent_revision": diag.accepted_intent_revision,
                        "reachable_free_cells": diag.reachable_free_cells, "frontier_cells": diag.frontier_cells,
                        "frontier_clusters": diag.frontier_clusters, "keypose_nodes": diag.keypose_nodes,
                        "covered_cells": diag.covered_cells, "route_targets": diag.route_targets,
                        "planning_time_ms": diag.planning_time_ms, "state_committed": diag.state_committed,
                    },
                    "run_event_outbox": { "accepted": ob.accepted, "delivered": ob.delivered, "pending": ob.pending, "delivery_failures": ob.delivery_failures },
                    "counters": {
                        "tf_messages": counters.tf_messages, "odometry_messages": counters.odometry_messages,
                        "snapshot_messages": counters.snapshot_messages, "plans": counters.plans,
                        "goals_accepted": counters.goals_accepted, "goals_reached": counters.goals_reached,
                        "segment_requests": counters.segment_requests, "segment_terminals": counters.segment_terminals,
                        "rolling_replans": counters.rolling_replans, "control_accepted": counters.control_accepted,
                        "control_rejected": counters.control_rejected,
                    },
                }));
            }
        };
    }

    while !STOP_REQUESTED.load(Ordering::Relaxed) {
        if d.cfg.stop_file.as_ref().is_some_and(|p| p.exists()) { break; }
        let loop_start = Instant::now();
        let now_s = now_unix_s();
        let cmd_s = started_mono.elapsed().as_secs_f64();
        // Positive monotonic clock for stream freshness (immune to NTP wall-clock steps).
        let mono_s = cmd_s + 1.0;

        d.outbox.flush(32, |ev| io.run_event_pub.publish(ev).is_ok());

        // 1. Drain CommandAck, TF, Odometry, and ExplorationSnapshot.
        let cmd_acks = d.drain_cmd_acks(&io, false);
        d.drain_tf_and_odom(&io, mono_s);
        let snap_sub = &io.snap_sub;
        while let Ok(Some((raw_snap, _))) = snap_sub.take() {
            d.counters.snapshot_messages += 1;
            let parsed = match parse_exploration_snapshot(&raw_snap, &d.cfg.input_gate) {
                Ok(s) => s,
                Err(r) => { d.counters.snapshot_rejected += 1; d.last_reason = r.into(); continue; }
            };
            if !canonical_snapshot_binding(
                d.cfg.route, &d.cfg.product_session_id, &d.cfg.expected_map_id, d.cfg.expected_map_content_epoch,
                &parsed.identity.session_id, parsed.identity.live, &parsed.identity.map_id, parsed.identity.map_content_epoch,
            ) {
                d.counters.snapshot_rejected += 1;
                d.last_reason = if parsed.identity.session_id == d.cfg.product_session_id {
                    "exploration_snapshot_route_mismatch"
                } else { "exploration_snapshot_product_session_mismatch" }.into();
                continue;
            }
            if let Some(ref cur) = d.snapshot {
                if cur.identity.same_source(&parsed.identity)
                    && (parsed.identity.reset_epoch < cur.identity.reset_epoch
                        || (parsed.identity.reset_epoch == cur.identity.reset_epoch
                            && parsed.identity.generation <= cur.identity.generation))
                {
                    d.counters.stale_generations += 1;
                    continue;
                }
                if !same_map_epoch(&cur.identity, &parsed.identity) {
                    d.counters.map_resets += 1;
                    let motion = d.goal_lane.active().is_some() || d.pending_seg.is_some();
                    {
                        let (lifecycle, mut outbox, control) = (&mut d.lifecycle, &mut d.outbox, &mut d.control);
                        if lifecycle.active() && !lifecycle.stop_confirmation_pending() {
                            #[allow(clippy::needless_borrow)]
                            let _ = lifecycle.fail(&mut outbox, now_s, "exploration_map_identity_changed", motion);
                        }
                        control.complete();
                    }
                    d.reset_run_state(true, true, true);
                    if !d.request_seg_cancel(&io, "exploration_map_identity_changed", cmd_s, false, false) {
                        d.clear_seg_handoff();
                    }
                    if d.goal_lane.active().is_some() {
                        d.cancel_reason = Some("exploration_map_identity_changed".into());
                    }
                }
            }
            d.snapshot = Some(parsed);
            d.snapshot_recv_s = mono_s;
        }

        let robot_fresh = d.robot.is_some_and(|(_, recv_s)| {
            stamp_fresh(recv_s, mono_s, d.cfg.input_gate.odometry_max_age_s, d.cfg.input_gate.future_tolerance_s)
        });
        let snapshot_route_bound = d.snapshot.as_ref().is_some_and(|s| {
            stamp_fresh(d.snapshot_recv_s, mono_s, d.cfg.input_gate.snapshot_max_age_s, d.cfg.input_gate.future_tolerance_s)
                && canonical_snapshot_binding(
                    d.cfg.route, &d.cfg.product_session_id, &d.cfg.expected_map_id, d.cfg.expected_map_content_epoch,
                    &s.identity.session_id, s.identity.live, &s.identity.map_id, s.identity.map_content_epoch,
                )
        });

        if d.directed.expire(mono_s) {
            d.counters.directed_targets_expired += 1;
            d.queued = None;
            d.last_decision = ExploreDecision::default();
            if !d.request_seg_cancel(&io, "directed_exploration_target_expired", cmd_s, false, true)
                && d.goal_lane.active().is_some()
            { d.cancel_reason = Some("directed_exploration_target_expired".into()); }
            d.last_reason = "directed_exploration_target_expired".into();
        }

        // 2-6. Drain control commands, goal/segment feedback, timers, and goal lane.
        d.handle_control_requests(&io, &mut pending_ctrl, robot_fresh, snapshot_route_bound, cmd_s, mono_s, now_s);
        d.drain_goal_status(&io, now_s, false);
        d.drain_seg_acks(&io, cmd_s, now_s, false);
        d.drain_seg_status(&io, cmd_s, now_s, false);
        d.step_segment_timers(&io, cmd_s, now_s);
        d.step_goal_lane(&io, &cmd_acks, robot_fresh, snapshot_route_bound, cmd_s, mono_s, now_s);

        // 7. Run pure-Rust TarePolicy when running & idle, or rolling handoff on Route::Live.
        let ready_to_plan = d.control.running() && d.goal_lane.active().is_none() && d.handoff_seg.is_none()
            && d.seg_barrier.is_none() && d.queued.is_none() && d.cancel_reason.is_none()
            && robot_fresh && snapshot_route_bound;
        if ready_to_plan && d.pending_seg.is_none() {
            let (robot_pose, _) = d.robot.unwrap();
            let already_committed = {
                let (snap, prev) = (d.snapshot.as_ref().unwrap(), &d.last_decision.diagnostics);
                prev.state_committed && prev.session_id == snap.identity.session_id
                    && prev.map_id == snap.identity.map_id && prev.map_content_epoch == snap.identity.map_content_epoch
                    && prev.reset_epoch == snap.identity.reset_epoch && prev.accepted_generation == snap.identity.generation
                    && prev.accepted_intent_revision == d.directed.revision()
            };
            if !already_committed {
                d.last_decision = {
                    let snap = d.snapshot.as_ref().unwrap();
                    plan_policy_step!(snap, robot_pose, d.cfg.route, d.saved_coverage.as_ref(), mono_s)
                };
                d.last_reason = d.last_decision.reason.to_owned();
                if !d.last_decision.diagnostics.state_committed {
                    d.counters.plan_rejected += 1;
                } else if d.last_decision.has_goal {
                    if d.cfg.route.uses_live_segment() {
                        d.pending_seg = d.dispatch_live_seg(&io, cmd_s, "live_route", None);
                        d.last_seg_attempt_s = cmd_s;
                        d.last_reason = "live_route_requested".into();
                    } else {
                        d.queued = Some(QueuedGoal {
                            target: LtExplorePose2D { x: d.last_decision.goal_x, y: d.last_decision.goal_y, yaw: d.last_decision.goal_yaw },
                            map: d.snapshot.as_ref().unwrap().identity.clone(),
                        });
                    }
                }
            }
        } else if ready_to_plan && d.cfg.route.uses_live_segment() && d.cfg.replan_period_s > 0.0
            && !d.lifecycle.stop_confirmation_pending()
            && (d.last_replan_check_s < 0.0 || cmd_s - d.last_replan_check_s >= d.cfg.replan_period_s)
        {
            let replan = d.pending_seg.as_ref().and_then(|seg| {
                let (snap, (robot_pose, _)) = (d.snapshot.as_ref().unwrap(), d.robot.unwrap());
                (seg.phase == SegmentPhase::Executing && (cmd_s - seg.phase_started_s) >= d.cfg.replan_period_s
                    && snap.identity.generation > d.last_decision.diagnostics.accepted_generation
                    && should_replan_live_segment(
                        &snap.grid, &snap.surfaces, robot_pose, d.robot_z, seg.target, seg.target_z,
                        d.cfg.arrival_tolerance_m, d.cfg.policy.sensor_range_m, d.cfg.policy.surface_risk_limit,
                    ))
                .then_some((robot_pose, (seg.target.x, seg.target.y, seg.target_z)))
            });
            if let Some((robot_pose, origin)) = replan {
                d.last_replan_check_s = cmd_s;
                let next_dec = {
                    let snap = d.snapshot.as_ref().unwrap();
                    plan_policy_step!(snap, robot_pose, Route::Live, None::<&OwnedGrid2D>, mono_s)
                };
                if !next_dec.diagnostics.state_committed {
                    d.counters.plan_rejected += 1;
                } else {
                    d.last_decision = next_dec;
                    if d.last_decision.has_goal {
                        if let Some(next_seg) = d.dispatch_live_seg(&io, cmd_s, "live_route_replan", Some(origin)) {
                            d.handoff_seg = Some(next_seg);
                            d.last_reason = "live_route_replan_requested".into();
                        }
                    }
                }
            }
        }

        let (control, last_decision) = (&mut d.control, &d.last_decision);
        if control.running()
            && last_decision.done
            && d.goal_lane.active().is_none() && d.pending_seg.is_none() && d.handoff_seg.is_none()
            && d.seg_barrier.is_none() && d.queued.is_none() && d.cancel_reason.is_none()
        {
            let comp_reason = if last_decision.reason.is_empty() { "exploration_completed" } else { last_decision.reason };
            if d.lifecycle.complete(&mut d.outbox, now_s, comp_reason) && control.complete() {
                d.directed.reset();
                d.last_reason = comp_reason.into();
            }
        }

        if mono_s >= d.next_status_s {
            d.next_status_s = mono_s + d.cfg.status_period_s;
            let state = d.runtime_state(robot_fresh, snapshot_route_bound);
            emit_status!(state, d.control.active(), d.control.paused(), robot_fresh && snapshot_route_bound, now_s);
        }

        d.outbox.flush(32, |ev| io.run_event_pub.publish(ev).is_ok());

        let elapsed = loop_start.elapsed();
        if elapsed < period {
            if let Ok(Some((m, _))) = io.ctrl_sub.wait_take((period - elapsed).min(Duration::from_millis(50))) {
                pending_ctrl = Some(m);
            }
        }
    }

    // Cancel any active goal or segment before writing final stopped status.
    if d.goal_lane.active().is_some() || d.pending_seg.is_some() || d.handoff_seg.is_some() {
        let shut_reason = "exploration_endpoint_stopped";
        let shut_cmd_s = started_mono.elapsed().as_secs_f64();
        let _ = d.request_seg_cancel(&io, shut_reason, shut_cmd_s, true, false);
        if d.goal_lane.active().is_some_and(|p| p.cancel_req_id.is_empty()) {
            let _ = d.goal_lane.request_cancel(shut_reason, shut_cmd_s);
        }
        let deadline = Instant::now() + Duration::from_millis(1500);
        while (d.goal_lane.active().is_some() || d.pending_seg.is_some()) && Instant::now() < deadline {
            let cmd_s = started_mono.elapsed().as_secs_f64();
            let acks = d.drain_cmd_acks(&io, true);
            d.advance_goal_lane(&io, cmd_s, &acks, true);
            d.drain_goal_status(&io, now_unix_s(), true);
            d.drain_seg_acks(&io, cmd_s, now_unix_s(), true);
            d.drain_seg_status(&io, cmd_s, now_unix_s(), true);
            if d.pending_seg.as_ref().is_some_and(|s| !s.cancel_acked)
                && cmd_s - d.last_seg_attempt_s >= d.cfg.command_retry_s
            {
                d.send_pending_seg(&io, SEGMENT_CMD_CANCEL, "exploration_segment_cancel_retry", cmd_s);
            }
            if d.goal_lane.active().is_none() && d.pending_seg.is_none() { break; }
            thread::sleep(Duration::from_millis(25));
        }
    }

    // Graceful shutdown flush.
    let now_s = now_unix_s();
    let (pending, pending_seg) = (d.goal_lane.active(), &d.pending_seg);
    let motion_pending = pending.is_some() || pending_seg.is_some();
    if motion_pending { d.last_reason = "exploration_shutdown_stop_unconfirmed".into(); }
    {
        let (lifecycle, mut outbox) = (&mut d.lifecycle, &mut d.outbox);
        if lifecycle.active() && !lifecycle.stop_confirmation_pending() {
            #[allow(clippy::needless_borrow)]
            let _ = lifecycle.fail(&mut outbox, now_s, "exploration_endpoint_stopped", motion_pending);
        }
        if !motion_pending && lifecycle.stop_confirmation_pending() {
            let _ = lifecycle.confirm_motion_stop(outbox, now_s, "exploration_shutdown_no_pending_motion");
        }
        outbox.flush(64, |ev| io.run_event_pub.publish(ev).is_ok());
    }
    emit_status!(if motion_pending { "stop_unconfirmed" } else { "stopped" }, false, false, false, now_s);
    Ok(())
}

pub fn run_cli() -> ExitCode {
    install_signal_handlers();
    let args: Vec<String> = env::args().skip(1).collect();
    match parse_args(&args) {
        Ok(Some(c)) => match run(c) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => { eprintln!("lingtu_explore_dds: {e}"); ExitCode::from(1) }
        },
        Ok(None) => ExitCode::SUCCESS,
        Err(e) => { eprintln!("lingtu_explore_dds: {e}"); ExitCode::from(1) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_daemon(boot_id: &str) -> ExploreDaemon {
        ExploreDaemon::new(Config::default(), boot_id.into(), 16, 16).unwrap()
    }

    fn start_active_run(d: &mut ExploreDaemon, now_s: f64) {
        let cmd = msg::ExplorationCommandRequest {
            header: msg::Header { stamp: msg::Time { sec: now_s as i32, nanosec: 0 }, frame_id: "map".into() },
            kind: enums::ExplorationCommandKind::START, request_id: "req-start-1".into(),
            exploration_run_id: "run-1".into(), product_session_id: "sess-1".into(),
            reason: "test".into(), ..Default::default()
        };
        let ctrl_in = ControlInput {
            cmd: &cmd, expected_session_id: "sess-1", now_s, max_age_s: 10.0, future_tolerance_s: 0.5,
            max_directed_target_ttl_s: 300.0, inputs_ready: true, snapshot_ready: true,
            goal_pending: false, cancellation_pending: false, event_capacity_ready: true,
        };
        assert!(d.control.apply(&ctrl_in).accepted);
        assert!(d.lifecycle.start(
            &mut d.outbox,
            RunBinding {
                exploration_run_id: "run-1".into(), start_request_id: "req-start-1".into(),
                product_session_id: "sess-1".into(), route: "map".into(),
                map_id: "warehouse".into(), map_content_epoch: 1,
            },
            now_s, "exploration_start_admitted",
        ));
    }

    // E-STOP goal rejection terminates exploration immediately and never blacklists the target.
    #[test]
    fn estop_reject_stops_run() {
        let mut d = test_daemon("boot-1");
        start_active_run(&mut d, 100.0);
        d.queued = Some(QueuedGoal {
            target: LtExplorePose2D { x: 1.0, y: 2.0, yaw: 0.0 }, map: ExploreMapIdentity::default(),
        });
        d.seg_barrier = Some(SegmentReplanBarrier { map: ExploreMapIdentity::default(), terminal_generation: 3 });

        d.apply_goal_rejection(
            QueuedGoal { target: LtExplorePose2D { x: 4.0, y: 5.0, yaw: 0.0 }, map: ExploreMapIdentity::default() },
            "estop_active", 10.0, 101.0,
        );

        assert!(!d.control.running());
        assert!(!d.control.active());
        assert!(!d.lifecycle.active());
        assert!(d.failed_blacklisted.is_empty());
        assert!(d.queued.is_none());
        assert!(d.seg_barrier.is_none());
        let mut events = Vec::new();
        d.outbox.flush(16, |ev| { events.push(ev.clone()); true });
        let last = events.last().expect("terminal event");
        assert_eq!(last.state, enums::ExplorationRunState::FAILED);
        assert_eq!(last.reason, "exploration_stopped_by_estop");
        assert!(last.motion_stop_confirmed);
    }

    // E-STOP cancel on a live segment or active goal ends the run so E-STOP reset stays idle.
    #[test]
    fn estop_cancel_stops_run() {
        let mut d = test_daemon("boot-2");
        start_active_run(&mut d, 200.0);

        assert!(!d.terminate_on_estop("operator_cancel", 201.0));
        assert!(d.control.running());

        assert!(d.terminate_on_estop("estop", 202.0));
        assert!(!d.control.running());
        assert!(!d.lifecycle.active());
    }

    // Live segment Executing timeout marks target visited and cancels only that segment,
    // keeping exploration alive; AwaitingExecuteAck timeout still fails the run.
    #[test]
    fn live_seg_exec_timeout_continues() {
        let mut d = test_daemon("boot-5");
        d.cfg.policy.novelty_radius_m = 1.0;
        start_active_run(&mut d, 500.0);

        let snap_id = ExploreMapIdentity {
            frame_id: "map".into(), map_id: String::new(), map_content_epoch: 0,
            session_id: "sess-1".into(), reset_epoch: 1, generation: 5, live: true,
        };
        d.snapshot = Some(ExplorationSnapshot {
            grid: OwnedGrid2D { width: 1, height: 1, resolution: 1.0, origin_x: 0.0, origin_y: 0.0, cells: vec![CELL_FREE] },
            surfaces: Vec::new(), identity: snap_id.clone(), stamp_s: 500.0,
        });
        d.pending_seg = Some(PendingSegment {
            target: LtExplorePose2D { x: 3.0, y: 1.5, yaw: 0.0 }, target_z: 0.35,
            selected_target: LtExplorePose3D { x: 3.0, y: 1.5, z: 0.35, yaw: 0.0 }, far_target: None,
            map: snap_id,
            binding: SegmentBinding { request_id: "seg-1".into(), session_id: "sess-1".into(), reset_epoch: 1, minimum_generation: 5 },
            phase: SegmentPhase::Executing, exec_gen: 5, phase_started_s: 10.0, deadline_reported: false, cancel_acked: false,
        });

        let reason = d.apply_segment_timeout(40.0, 540.0);
        assert_eq!(reason, Some("exploration_segment_execution_timeout"));
        assert_eq!(d.pending_seg.as_ref().unwrap().phase, SegmentPhase::CancelRequested);
        assert_eq!(d.failed_blacklisted.len(), 1);
        assert_eq!(d.counters.goals_timed_out, 1);
        assert_eq!(d.consecutive_segment_timeouts, 0);
        assert!(d.control.running(), "execution timeout must not kill live exploration run");
        assert!(d.lifecycle.active());

        // First transient execute-ACK timeout retries once without aborting the run.
        d.pending_seg.as_mut().unwrap().phase = SegmentPhase::AwaitingExecuteAck;
        let retry_reason = d.apply_segment_timeout(45.0, 545.0);
        assert_eq!(retry_reason, Some("exploration_segment_execute_ack_retry"));
        assert_eq!(d.pending_seg.as_ref().unwrap().phase, SegmentPhase::AwaitingExecuteAck);
        assert!((d.pending_seg.as_ref().unwrap().phase_started_s - 45.0).abs() < 1e-9);
        assert_eq!(d.consecutive_segment_timeouts, 1);
        assert!(d.control.running(), "single transient ACK timeout must retry instead of failing");
        assert!(d.lifecycle.active());

        // Resetting counter after a successful ACK restores the single-retry budget.
        d.consecutive_segment_timeouts = 0;
        let retry_again = d.apply_segment_timeout(55.0, 555.0);
        assert_eq!(retry_again, Some("exploration_segment_execute_ack_retry"));
        assert_eq!(d.consecutive_segment_timeouts, 1);
        assert!(d.control.running());

        // Second consecutive execute-ACK timeout fails the run cleanly.
        let ack_reason = d.apply_segment_timeout(65.0, 565.0);
        assert_eq!(ack_reason, Some("exploration_segment_execute_ack_timeout"));
        assert_eq!(d.pending_seg.as_ref().unwrap().phase, SegmentPhase::CancelRequested);
        assert_eq!(d.consecutive_segment_timeouts, 2);
        assert!(!d.control.running());
    }

    // Rolling replan stays quiet mid-corridor while target frontier is active,
    // and triggers once the target area is mapped or the robot enters pre-arrival range.
    #[test]
    fn rolling_replan_trigger_rules() {
        let (w, h) = (30, 20);
        let mut cells = vec![CELL_FREE; (w * h) as usize];
        for r in 0..h { cells[(r * w + 16) as usize] = CELL_UNKNOWN; }
        let grid = OwnedGrid2D { width: w, height: h, resolution: 1.0, origin_x: 0.0, origin_y: 0.0, cells };
        let target = LtExplorePose2D { x: 15.5, y: 10.5, yaw: 0.0 };
        assert!(!should_replan_live_segment(&grid, &[], LtExplorePose2D { x: 2.5, y: 10.5, yaw: 0.0 }, 0.0, target, 0.0, 0.6, 5.0, 68));
        assert!(should_replan_live_segment(&grid, &[], LtExplorePose2D { x: 14.3, y: 10.5, yaw: 0.0 }, 0.0, target, 0.0, 0.6, 5.0, 68));
        let mut cleared = grid;
        for r in 0..h {
            cleared.cells[(r * w + 16) as usize] = CELL_FREE;
            cleared.cells[(r * w + 28) as usize] = CELL_UNKNOWN;
        }
        assert!(should_replan_live_segment(&cleared, &[], LtExplorePose2D { x: 2.5, y: 10.5, yaw: 0.0 }, 0.0, target, 0.0, 0.6, 5.0, 68));
    }

    // Over-length segment failures are transient (never blacklisted), clamp tracks configured
    // segment max distance, and CLI parses the 3D terrain knobs.
    #[test]
    fn segment_clamp_and_cli_knobs() {
        assert!(!is_permanent_segment_failure("segment_distance_exceeds_max"));
        assert!(!is_permanent_segment_failure("segment_blocked"));
        assert!(!is_permanent_segment_failure("no_path"));
        assert!(is_permanent_segment_failure("target_not_traversable"));

        let (mut failed_targets, mut failed_far, mut failed_blacklisted) = (Vec::new(), Vec::new(), Vec::new());
        let stair_t = LtExplorePose3D { x: 3.3, y: 5.1, z: 1.05, yaw: 0.0 };
        assert!(!record_segment_failure(&mut failed_targets, &mut failed_far, &mut failed_blacklisted, stair_t, None, 1.0, "segment_blocked"));
        assert!(!record_segment_failure(&mut failed_targets, &mut failed_far, &mut failed_blacklisted, stair_t, None, 1.0, "segment_no_path"));
        assert!(failed_blacklisted.is_empty());
        assert!(record_segment_failure(&mut failed_targets, &mut failed_far, &mut failed_blacklisted, stair_t, None, 1.0, "segment_blocked"));
        assert_eq!(failed_blacklisted.len(), 1);
        let perm_t = LtExplorePose3D { x: 6.0, y: 1.0, z: 0.0, yaw: 0.0 };
        assert!(record_segment_failure(&mut failed_targets, &mut failed_far, &mut failed_blacklisted, perm_t, None, 1.0, "target_not_traversable"));
        assert_eq!(failed_blacklisted.len(), 2);

        for (budget, expect) in [(12.0, 11.5), (6.0, 5.5), (1.5, 1.275), (1.0, 0.85), (0.5, 0.425), (0.25, 0.2125), (25.0, 24.5), (50.0, 49.5)] {
            assert!((segment_clamp_m(budget) - expect).abs() < 1e-9);
        }

        let grid = OwnedGrid2D { width: 30, height: 10, resolution: 1.0, origin_x: 0.0, origin_y: 0.0, cells: vec![CELL_FREE; 300] };
        let (clamped, _) = clamp_segment_target(&grid, &[], LtExplorePose2D { x: 1.0, y: 5.0, yaw: 0.0 }, 0.0, LtExplorePose2D { x: 25.0, y: 5.0, yaw: 0.0 }, 0.0, segment_clamp_m(6.0), 68);
        let d = (clamped.x - 1.0).hypot(clamped.y - 5.0);
        assert!(d <= 5.5 + 1e-6 && d >= 4.5, "expected clamp near 5.5 m, got {d}");

        let (clamped_sm, _) = clamp_segment_target(&grid, &[], LtExplorePose2D { x: 1.0, y: 5.0, yaw: 0.0 }, 0.0, LtExplorePose2D { x: 10.0, y: 5.0, yaw: 0.0 }, 0.0, segment_clamp_m(0.8), 68);
        let d_sm = (clamped_sm.x - 1.0).hypot(clamped_sm.y - 5.0);
        assert!(d_sm <= 0.8 + 1e-6 && d_sm >= 0.3, "small budget must clamp <= 0.8 m, got {d_sm}");

        let args: Vec<String> = ["--same-floor-first", "0", "--surface-risk-limit", "82", "--surface-max-step-m", "0.36", "--segment-max-distance", "8.0"]
            .into_iter().map(String::from).collect();
        let parsed = parse_args(&args).unwrap().unwrap();
        assert_eq!(parsed.policy.same_floor_first, 0);
        assert_eq!(parsed.policy.surface_risk_limit, 82);
        assert!((parsed.policy.surface_max_step_m - 0.36).abs() < 1e-9);
        assert!((parsed.policy.segment_max_distance_m - 8.0).abs() < 1e-9);
    }

    // P1-04 & P1-05: Non-permanent failures remove selected_goal and shrink stepping budget on
    // segment_exceeds_max_distance; 3rd failure on stepped-short blacklists both mid + far_target.
    #[test]
    fn stepped_short_retry_and_shrink() {
        let mut cfg = Config::default();
        cfg.policy.segment_max_distance_m = 8.0;
        cfg.policy.novelty_radius_m = 1.0;
        let mut d = ExploreDaemon::new(cfg, "boot-sb".into(), 16, 16).unwrap();
        let base_budget = d.policy.effective_segment_path_m();
        assert!((base_budget - 6.0).abs() < 1e-9);

        let mid = LtExplorePose2D { x: 4.0, y: 1.5, yaw: 0.0 };
        let far = LtExplorePose3D { x: 1.25, y: 2.75, z: 2.4, yaw: 0.0 };
        let seg = PendingSegment {
            target: mid, target_z: 1.2, selected_target: pose3d(mid, 1.2), far_target: Some(far),
            map: ExploreMapIdentity::default(),
            binding: SegmentBinding { request_id: "seg-sb".into(), session_id: "sess".into(), reset_epoch: 1, minimum_generation: 1 },
            phase: SegmentPhase::Executing, exec_gen: 1, phase_started_s: 1.0, deadline_reported: false, cancel_acked: false,
        };

        assert!(!d.handle_segment_failure(&seg, "segment_exceeds_max_distance"));
        assert!(d.failed_blacklisted.is_empty());
        assert!(d.policy.has_shrunk_budget());
        assert!(d.policy.effective_segment_path_m() < base_budget);

        assert!(!d.handle_segment_failure(&seg, "segment_blocked"));
        assert!(d.failed_blacklisted.is_empty());

        assert!(d.handle_segment_failure(&seg, "segment_blocked"));
        assert_eq!(d.failed_blacklisted.len(), 2);
        assert!((d.failed_blacklisted[0].x - 4.0).abs() < 1e-9);
        assert!((d.failed_blacklisted[1].z - 2.4).abs() < 1e-9);
    }

    // Distant far_target survives 1-2 intermediate permanent failures and blacklists on strike 3;
    // a failure within novelty_radius_m blacklists far_target immediately; clamp never exceeds max.
    #[test]
    fn far_target_and_clamp_fallback() {
        let (mut failed_targets, mut failed_far, mut blacklisted) = (Vec::new(), Vec::new(), Vec::new());
        let far = LtExplorePose3D { x: 80.0, y: 0.0, z: 0.0, yaw: 0.0 };
        let mid1 = LtExplorePose3D { x: 8.0, y: 0.0, z: 0.0, yaw: 0.0 };
        let mid2 = LtExplorePose3D { x: 10.0, y: 0.0, z: 0.0, yaw: 0.0 };
        let mid3 = LtExplorePose3D { x: 12.0, y: 0.0, z: 0.0, yaw: 0.0 };

        assert!(record_segment_failure(&mut failed_targets, &mut failed_far, &mut blacklisted, mid1, Some(far), 1.0, "target_not_traversable"));
        assert_eq!(blacklisted.len(), 1, "strike 1 must blacklist only intermediate hop");
        assert!((blacklisted[0].x - 8.0).abs() < 1e-9);

        assert!(record_segment_failure(&mut failed_targets, &mut failed_far, &mut blacklisted, mid2, Some(far), 1.0, "target_not_traversable"));
        assert_eq!(blacklisted.len(), 2, "strike 2 must not blacklist distant far_target yet");

        assert!(record_segment_failure(&mut failed_targets, &mut failed_far, &mut blacklisted, mid3, Some(far), 1.0, "target_not_traversable"));
        assert_eq!(blacklisted.len(), 4, "strike 3 toward far_target blacklists far_target too");
        assert!((blacklisted[3].x - 80.0).abs() < 1e-9);

        let near_far = LtExplorePose3D { x: 50.0, y: 0.0, z: 0.0, yaw: 0.0 };
        let near_hop = LtExplorePose3D { x: 49.4, y: 0.0, z: 0.0, yaw: 0.0 };
        let before = blacklisted.len();
        assert!(record_segment_failure(&mut failed_targets, &mut failed_far, &mut blacklisted, near_hop, Some(near_far), 1.0, "target_not_traversable"));
        assert_eq!(blacklisted.len(), before + 2);

        let blocked_grid = OwnedGrid2D { width: 10, height: 10, resolution: 1.0, origin_x: 0.0, origin_y: 0.0, cells: vec![100i8; 100] };
        let (clamped, _) = clamp_segment_target(&blocked_grid, &[], LtExplorePose2D { x: 1.0, y: 1.0, yaw: 0.0 }, 0.0, LtExplorePose2D { x: 50.0, y: 1.0, yaw: 0.0 }, 0.0, 6.0, 68);
        let d = (clamped.x - 1.0).hypot(clamped.y - 1.0);
        assert!(d <= 6.0 && d >= 5.9, "fallback clamp must stay <= 6.0 m, got {d}");
    }

    // Verify the 6 known-map/sensor env vars and 3D surface env vars populate policy,
    // and matching CLI flags override them cleanly.
    #[test]
    fn policy_env_and_cli_knobs() {
        let mut policy = LtExploreTareConfig::default();
        let mut gate = InputGateConfig::default();
        let vars = [
            ("LINGTU_EXPLORE_SENSOR_HORIZONTAL_FOV_RAD", "3.14159"),
            ("LINGTU_EXPLORE_SENSOR_YAW_OFFSET_RAD", "0.25"),
            ("LINGTU_EXPLORE_MAX_KNOWN_MAP_CANDIDATE_SAMPLES", "64"),
            ("LINGTU_EXPLORE_MAX_KNOWN_MAP_GAIN_CHECKS_PER_CANDIDATE", "512"),
            ("LINGTU_EXPLORE_MAX_KNOWN_MAP_VISIBILITY_CHECKS", "4096"),
            ("LINGTU_EXPLORE_KNOWN_MAP_REQUIRE_LINE_OF_SIGHT", "0"),
            ("LINGTU_EXPLORE_SURFACE_RISK_LIMIT", "72"),
            ("LINGTU_EXPLORE_SURFACE_MAX_STEP_M", "0.31"),
            ("LINGTU_EXPLORE_SAME_FLOOR_FIRST", "0"),
            ("LINGTU_EXPLORE_MAX_GRID_CELLS", "250000"),
        ];
        apply_policy_env(&mut policy, &mut gate, |name| {
            vars.iter().find(|(k, _)| *k == name).map(|(_, v)| (*v).to_owned()).unwrap_or_default()
        }).unwrap();
        assert!((policy.sensor_horizontal_fov_rad - 3.14159).abs() < 1e-9);
        assert!((policy.sensor_yaw_offset_rad - 0.25).abs() < 1e-9);
        assert_eq!(policy.max_known_map_candidate_samples, 64);
        assert_eq!(policy.max_known_map_gain_checks_per_candidate, 512);
        assert_eq!(policy.max_known_map_visibility_checks, 4096);
        assert_eq!(policy.known_map_require_line_of_sight, 0);
        assert_eq!(policy.surface_risk_limit, 72);
        assert!((policy.surface_max_step_m - 0.31).abs() < 1e-9);
        assert_eq!(policy.same_floor_first, 0);
        assert_eq!(policy.max_grid_cells, 250_000);
        assert_eq!(gate.max_grid_cells, 250_000);

        let args: Vec<String> = [
            "--sensor-horizontal-fov-rad", "1.57", "--sensor-yaw-offset-rad", "-0.5",
            "--max-known-map-candidate-samples", "32", "--max-known-map-gain-checks-per-candidate", "256",
            "--max-known-map-visibility-checks", "2048", "--known-map-require-line-of-sight", "false",
        ].into_iter().map(String::from).collect();
        let parsed = parse_args(&args).unwrap().unwrap();
        assert!((parsed.policy.sensor_horizontal_fov_rad - 1.57).abs() < 1e-9);
        assert!((parsed.policy.sensor_yaw_offset_rad + 0.5).abs() < 1e-9);
        assert_eq!(parsed.policy.max_known_map_candidate_samples, 32);
        assert_eq!(parsed.policy.max_known_map_gain_checks_per_candidate, 256);
        assert_eq!(parsed.policy.max_known_map_visibility_checks, 2048);
        assert_eq!(parsed.policy.known_map_require_line_of_sight, 0);
    }

    // Glass-blocked and FSM recovery-exhausted segment failures must accumulate
    // strikes and blacklist the frontier on strike 3 instead of looping forever.
    #[test]
    fn glass_and_recovery_failures_blacklist() {
        for reason in ["glass_blocked", "recovery_retries_exhausted", "unlocated_blockage"] {
            let (mut failed_targets, mut failed_far, mut blacklisted) = (Vec::new(), Vec::new(), Vec::new());
            let tgt = LtExplorePose3D { x: 4.0, y: 0.0, z: 0.0, yaw: 0.0 };
            assert!(!record_segment_failure(&mut failed_targets, &mut failed_far, &mut blacklisted, tgt, None, 1.0, reason));
            assert!(!record_segment_failure(&mut failed_targets, &mut failed_far, &mut blacklisted, tgt, None, 1.0, reason));
            assert!(record_segment_failure(&mut failed_targets, &mut failed_far, &mut blacklisted, tgt, None, 1.0, reason));
            assert_eq!(blacklisted.len(), 1, "reason={reason} must blacklist on strike 3");
        }
    }
}
