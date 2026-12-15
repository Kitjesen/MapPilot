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
    DirectedTarget, ExploreDecision, ExploreInput, ExploreMapIdentity, LtExplorePose2D,
    LtExploreTareConfig, TarePolicy,
};
use lingtu_nav_rt::navd::now_boottime_ns;
use lingtu_nav_rt::explore::{
    canonical_snapshot_binding, extract_map_odom_tf, goal_state_name, is_known_goal_state,
    is_terminal_segment_state, load_saved_coverage_grid, map_pose_from_odometry,
    parse_exploration_snapshot, same_map_epoch, stamp_fresh, stamp_seconds, ControlInput,
    DirectedIntentStore, ExplorationSnapshot, ExploreControl, GoalCommandDeadline, GoalCommandLane,
    GoalCommandWrite, InputGateConfig, OwnedGrid2D, Rigid2D, Route, RunBinding, RunEventOutbox,
    RunLifecycle, SegmentBinding, SegmentReplanBarrier, MAX_DIRECTED_TTL_S, MOTION_STOP_RESERVE,
    SEGMENT_CMD_CANCEL, SEGMENT_CMD_EXECUTE,
};
use lingtu_zenoh_bus::generated::{enums, messages as msg, topics};
use lingtu_zenoh_bus::BusSession;
use serde_json::json;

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

fn now_unix_s() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

fn make_header(stamp_s: f64, frame_id: &str) -> msg::Header {
    let s = if stamp_s.is_finite() && stamp_s > 0.0 {
        stamp_s
    } else {
        now_unix_s()
    };
    let sec = s.floor() as i32;
    let nanosec = ((s - sec as f64) * 1e9).clamp(0.0, 999_999_999.0) as u32;
    msg::Header {
        stamp: msg::Time { sec, nanosec },
        frame_id: frame_id.to_owned(),
    }
}

fn env_str(name: &str) -> String {
    env::var(name).unwrap_or_default()
}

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
    status_period_s: f64,
    control_max_age_s: f64,
    command_timeout_ms: u64,
    directed_target_max_ttl_s: f64,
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

fn parse_args(args: &[String]) -> Result<Option<Config>, String> {
    let mut cfg = Config {
        domain_id: env_str("LINGTU_DDS_DOMAIN_ID")
            .parse::<i32>()
            .or_else(|_| env_str("CYCLONEDDS_DOMAIN_ID").parse::<i32>())
            .unwrap_or(0),
        route: Route::Live,
        tick_hz: 2.0,
        command_retry_s: 0.5,
        arrival_tolerance_m: 0.6,
        goal_timeout_s: 60.0,
        status_period_s: 1.0,
        control_max_age_s: 10.0,
        command_timeout_ms: 5000,
        directed_target_max_ttl_s: 300.0,
        status_file: {
            let s = env_str("LINGTU_EXPLORE_STATUS_FILE");
            if !s.is_empty() {
                Some(PathBuf::from(s))
            } else {
                let r = env_str("LINGTU_SESSION_ROOT");
                if !r.is_empty() {
                    Some(PathBuf::from(r).join("explore.status.json"))
                } else {
                    None
                }
            }
        },
        stop_file: {
            let s = env_str("LINGTU_EXPLORE_STOP_FILE");
            if s.is_empty() { None } else { Some(PathBuf::from(s)) }
        },
        product: env_str("LINGTU_PRODUCT"),
        product_session_id: env_str("LINGTU_PRODUCT_SESSION_ID"),
        expected_map_id: env_str("LINGTU_MAP_ID"),
        expected_map_content_epoch: env_str("LINGTU_MAP_CONTENT_EPOCH").parse().unwrap_or(0),
        expected_map_frame: env_str("LINGTU_MAP_FRAME"),
        occupancy_path: {
            let s = env_str("EXPLORE_OCCUPANCY_PATH");
            if s.is_empty() { None } else { Some(PathBuf::from(s)) }
        },
        input_gate: InputGateConfig::default(),
        policy: LtExploreTareConfig::default(),
    };

    let route_env = env_str("LINGTU_EXPLORE_ROUTE");
    if !route_env.is_empty() {
        cfg.route = Route::parse(&route_env)
            .ok_or_else(|| "LINGTU_EXPLORE_ROUTE must be map or live".to_owned())?;
    }

    let env_f64 = |name: &str| -> Result<Option<f64>, String> {
        let s = env_str(name);
        if s.is_empty() {
            return Ok(None);
        }
        s.parse::<f64>()
            .ok()
            .filter(|v| v.is_finite())
            .map(Some)
            .ok_or_else(|| format!("invalid {name}"))
    };
    let env_usize = |name: &str| -> Result<Option<usize>, String> {
        let s = env_str(name);
        if s.is_empty() {
            return Ok(None);
        }
        s.parse::<usize>()
            .map(Some)
            .map_err(|_| format!("invalid {name}"))
    };
    let env_i32 = |name: &str| -> Result<Option<i32>, String> {
        let s = env_str(name);
        if s.is_empty() {
            return Ok(None);
        }
        s.parse::<i32>()
            .map(Some)
            .map_err(|_| format!("invalid {name}"))
    };
    let env_u64 = |name: &str| -> Result<Option<u64>, String> {
        let s = env_str(name);
        if s.is_empty() {
            return Ok(None);
        }
        s.parse::<u64>()
            .map(Some)
            .map_err(|_| format!("invalid {name}"))
    };

    if let Some(v) = env_f64("LINGTU_EXPLORE_TICK_HZ")? { cfg.tick_hz = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_COMMAND_RETRY_S")? { cfg.command_retry_s = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_ARRIVAL_TOLERANCE_M")? { cfg.arrival_tolerance_m = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_GOAL_TIMEOUT_S")? { cfg.goal_timeout_s = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_STATUS_PERIOD_S")? { cfg.status_period_s = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_CONTROL_MAX_AGE_S")? { cfg.control_max_age_s = v; }
    if let Some(v) = env_u64("LINGTU_EXPLORE_COMMAND_TIMEOUT_MS")? { cfg.command_timeout_ms = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_DIRECTED_TARGET_MAX_TTL_S")? { cfg.directed_target_max_ttl_s = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_DIRECTED_PROGRESS_WEIGHT")? { cfg.policy.directed_progress_weight = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_ODOM_MAX_AGE_S")? { cfg.input_gate.odometry_max_age_s = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_SNAPSHOT_MAX_AGE_S")? { cfg.input_gate.snapshot_max_age_s = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_TF_MAX_AGE_S")? { cfg.input_gate.transform_max_age_s = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_FUTURE_TOLERANCE_S")? { cfg.input_gate.future_tolerance_s = v; }
    if let Some(v) = env_i32("LINGTU_EXPLORE_MIN_FRONTIER_SIZE")? { cfg.policy.min_frontier_size = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_SENSOR_RANGE_M")? { cfg.policy.sensor_range_m = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_CANDIDATE_RADIUS_M")? { cfg.policy.candidate_radius_m = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_MIN_GOAL_DISTANCE_M")? { cfg.policy.min_goal_distance_m = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_NOVELTY_RADIUS_M")? { cfg.policy.novelty_radius_m = v; }
    if let Some(v) = env_i32("LINGTU_EXPLORE_MAX_CANDIDATES")? { cfg.policy.max_candidates = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_COVERAGE_RESOLUTION_M")? { cfg.policy.coverage_resolution_m = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_LOCAL_ROUTE_RADIUS_M")? { cfg.policy.local_route_radius_m = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_RETURN_HOME_DISTANCE_M")? { cfg.policy.return_home_distance_m = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_KEYPOSE_MIN_DISTANCE_M")? { cfg.policy.keypose_min_distance_m = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_KEYPOSE_CONNECT_DISTANCE_M")? { cfg.policy.keypose_connect_distance_m = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_GAIN_WEIGHT")? { cfg.policy.gain_weight = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_TRAVEL_WEIGHT")? { cfg.policy.travel_weight = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_MOMENTUM_WEIGHT")? { cfg.policy.momentum_weight = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_REVISIT_WEIGHT")? { cfg.policy.revisit_weight = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_MAX_PLAN_TIME_MS")? { cfg.policy.max_plan_time_ms = v; }
    if let Some(v) = env_i32("LINGTU_EXPLORE_ROUTE_2OPT_ITERATIONS")? { cfg.policy.route_2opt_iterations = v; }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_GRID_CELLS")? {
        cfg.policy.max_grid_cells = v;
        cfg.input_gate.max_grid_cells = v;
    }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_FRONTIER_CELLS")? { cfg.policy.max_frontier_cells = v; }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_FRONTIER_CLUSTERS")? { cfg.policy.max_frontier_clusters = v; }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_COVERAGE_CELLS")? { cfg.policy.max_coverage_cells = v; }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_KEYPOSES")? { cfg.policy.max_keyposes = v; }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_KEYPOSE_EDGES")? { cfg.policy.max_keypose_edges = v; }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_KEYPOSE_NEIGHBOR_LINKS")? { cfg.policy.max_keypose_neighbor_links = v; }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_ROUTE_TARGETS")? { cfg.policy.max_route_targets = v; }
    let rh_env = env_str("LINGTU_EXPLORE_RETURN_HOME");
    if !rh_env.is_empty() {
        cfg.policy.return_home_when_done = u8::from(parse_bool(&rh_env)?);
    }

    let mut i = 0usize;
    while i < args.len() {
        let a = args[i].as_str();
        let next = |idx: &mut usize| -> Result<String, String> {
            *idx += 1;
            args.get(*idx)
                .cloned()
                .ok_or_else(|| format!("{a} requires a value"))
        };
        match a {
            "-h" | "--help" => {
                println!(
                    "usage: lingtu_explore_dds [--domain N] [--route map|live] [--tick-hz HZ] \
                     [--status-file PATH] [--stop-file PATH] [--arrival-tolerance M] \
                     [--goal-timeout SEC] [TARE policy options]"
                );
                return Ok(None);
            }
            "--domain" | "--domain-id" => cfg.domain_id = next(&mut i)?.parse().map_err(|_| "invalid --domain")?,
            "--route" => {
                let v = next(&mut i)?;
                cfg.route = Route::parse(&v).ok_or("--route must be map or live")?;
            }
            "--tick-hz" => cfg.tick_hz = next(&mut i)?.parse().map_err(|_| "invalid --tick-hz")?,
            "--command-retry-s" => cfg.command_retry_s = next(&mut i)?.parse().map_err(|_| "invalid --command-retry-s")?,
            "--arrival-tolerance" => cfg.arrival_tolerance_m = next(&mut i)?.parse().map_err(|_| "invalid --arrival-tolerance")?,
            "--goal-timeout" => cfg.goal_timeout_s = next(&mut i)?.parse().map_err(|_| "invalid --goal-timeout")?,
            "--status-period" => cfg.status_period_s = next(&mut i)?.parse().map_err(|_| "invalid --status-period")?,
            "--status-file" => cfg.status_file = Some(PathBuf::from(next(&mut i)?)),
            "--stop-file" => cfg.stop_file = Some(PathBuf::from(next(&mut i)?)),
            "--command-timeout-ms" => cfg.command_timeout_ms = next(&mut i)?.parse().map_err(|_| "invalid --command-timeout-ms")?,
            "--control-max-age" => cfg.control_max_age_s = next(&mut i)?.parse().map_err(|_| "invalid --control-max-age")?,
            "--directed-target-max-ttl" => cfg.directed_target_max_ttl_s = next(&mut i)?.parse().map_err(|_| "invalid --directed-target-max-ttl")?,
            "--directed-progress-weight" => cfg.policy.directed_progress_weight = next(&mut i)?.parse().map_err(|_| "invalid --directed-progress-weight")?,
            "--odom-max-age" => cfg.input_gate.odometry_max_age_s = next(&mut i)?.parse().map_err(|_| "invalid --odom-max-age")?,
            "--snapshot-max-age" => cfg.input_gate.snapshot_max_age_s = next(&mut i)?.parse().map_err(|_| "invalid --snapshot-max-age")?,
            "--tf-max-age" => cfg.input_gate.transform_max_age_s = next(&mut i)?.parse().map_err(|_| "invalid --tf-max-age")?,
            "--future-tolerance" => cfg.input_gate.future_tolerance_s = next(&mut i)?.parse().map_err(|_| "invalid --future-tolerance")?,
            "--min-frontier-size" => cfg.policy.min_frontier_size = next(&mut i)?.parse().map_err(|_| "invalid --min-frontier-size")?,
            "--sensor-range" => cfg.policy.sensor_range_m = next(&mut i)?.parse().map_err(|_| "invalid --sensor-range")?,
            "--candidate-radius" => cfg.policy.candidate_radius_m = next(&mut i)?.parse().map_err(|_| "invalid --candidate-radius")?,
            "--min-goal-distance" => cfg.policy.min_goal_distance_m = next(&mut i)?.parse().map_err(|_| "invalid --min-goal-distance")?,
            "--novelty-radius" => cfg.policy.novelty_radius_m = next(&mut i)?.parse().map_err(|_| "invalid --novelty-radius")?,
            "--max-candidates" => cfg.policy.max_candidates = next(&mut i)?.parse().map_err(|_| "invalid --max-candidates")?,
            "--coverage-resolution" => cfg.policy.coverage_resolution_m = next(&mut i)?.parse().map_err(|_| "invalid --coverage-resolution")?,
            "--local-route-radius" => cfg.policy.local_route_radius_m = next(&mut i)?.parse().map_err(|_| "invalid --local-route-radius")?,
            "--return-home-distance" => cfg.policy.return_home_distance_m = next(&mut i)?.parse().map_err(|_| "invalid --return-home-distance")?,
            "--keypose-min-distance" => cfg.policy.keypose_min_distance_m = next(&mut i)?.parse().map_err(|_| "invalid --keypose-min-distance")?,
            "--keypose-connect-distance" => cfg.policy.keypose_connect_distance_m = next(&mut i)?.parse().map_err(|_| "invalid --keypose-connect-distance")?,
            "--gain-weight" => cfg.policy.gain_weight = next(&mut i)?.parse().map_err(|_| "invalid --gain-weight")?,
            "--travel-weight" => cfg.policy.travel_weight = next(&mut i)?.parse().map_err(|_| "invalid --travel-weight")?,
            "--momentum-weight" => cfg.policy.momentum_weight = next(&mut i)?.parse().map_err(|_| "invalid --momentum-weight")?,
            "--revisit-weight" => cfg.policy.revisit_weight = next(&mut i)?.parse().map_err(|_| "invalid --revisit-weight")?,
            "--max-plan-time-ms" => cfg.policy.max_plan_time_ms = next(&mut i)?.parse().map_err(|_| "invalid --max-plan-time-ms")?,
            "--route-2opt-iterations" => cfg.policy.route_2opt_iterations = next(&mut i)?.parse().map_err(|_| "invalid --route-2opt-iterations")?,
            "--max-grid-cells" => {
                let n: usize = next(&mut i)?.parse().map_err(|_| "invalid --max-grid-cells")?;
                cfg.policy.max_grid_cells = n;
                cfg.input_gate.max_grid_cells = n;
            }
            "--max-frontier-cells" => cfg.policy.max_frontier_cells = next(&mut i)?.parse().map_err(|_| "invalid --max-frontier-cells")?,
            "--max-frontier-clusters" => cfg.policy.max_frontier_clusters = next(&mut i)?.parse().map_err(|_| "invalid --max-frontier-clusters")?,
            "--max-coverage-cells" => cfg.policy.max_coverage_cells = next(&mut i)?.parse().map_err(|_| "invalid --max-coverage-cells")?,
            "--max-keyposes" => cfg.policy.max_keyposes = next(&mut i)?.parse().map_err(|_| "invalid --max-keyposes")?,
            "--max-keypose-edges" => cfg.policy.max_keypose_edges = next(&mut i)?.parse().map_err(|_| "invalid --max-keypose-edges")?,
            "--max-keypose-neighbor-links" => cfg.policy.max_keypose_neighbor_links = next(&mut i)?.parse().map_err(|_| "invalid --max-keypose-neighbor-links")?,
            "--max-route-targets" => cfg.policy.max_route_targets = next(&mut i)?.parse().map_err(|_| "invalid --max-route-targets")?,
            "--return-home" => cfg.policy.return_home_when_done = u8::from(parse_bool(&next(&mut i)?)?),
            other => return Err(format!("unknown argument: {other}")),
        }
        i += 1;
    }

    if cfg.product_session_id.is_empty() {
        cfg.product_session_id = "persistent".into();
    }
    if cfg.tick_hz <= 0.0 || cfg.command_retry_s <= 0.0 || cfg.arrival_tolerance_m <= 0.0
        || cfg.goal_timeout_s <= 0.0 || cfg.status_period_s <= 0.0
        || cfg.directed_target_max_ttl_s <= 0.0 || cfg.directed_target_max_ttl_s > MAX_DIRECTED_TTL_S
    {
        return Err("explore timing/tolerance arguments must be valid positive numbers".into());
    }
    if cfg.route == Route::Map {
        if cfg.occupancy_path.is_none() || cfg.expected_map_id.is_empty() || cfg.expected_map_content_epoch <= 0 {
            return Err("map route requires EXPLORE_OCCUPANCY_PATH, LINGTU_MAP_ID, LINGTU_MAP_CONTENT_EPOCH".into());
        }
        if cfg.expected_map_frame.is_empty() {
            cfg.expected_map_frame = "map".into();
        }
    }
    Ok(Some(cfg))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SegmentPhase {
    AwaitingExecuteAck,
    Executing,
    CancelRequested,
}

impl SegmentPhase {
    fn as_str(self) -> &'static str {
        match self {
            Self::AwaitingExecuteAck => "awaiting_ack",
            Self::Executing => "executing",
            Self::CancelRequested => "cancelling",
        }
    }
}

struct PendingGoal {
    target: LtExplorePose2D,
    map: ExploreMapIdentity,
    task_id: String,
    request_id: String,
    cancel_request_id: String,
    accepted_s: f64,
    start_acked: bool,
    cancel_acked: bool,
}

struct PendingSegment {
    target: LtExplorePose2D,
    target_z: f64,
    map: ExploreMapIdentity,
    binding: SegmentBinding,
    phase: SegmentPhase,
    exec_gen: u64,
    phase_started_s: f64,
    deadline_reported: bool,
    cancel_acked: bool,
}

struct QueuedGoal {
    target: LtExplorePose2D,
    map: ExploreMapIdentity,
}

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
}

fn is_estop_reason(reason: &str) -> bool {
    matches!(
        reason.trim().to_ascii_lowercase().as_str(),
        "estop" | "estop_active" | "estop_latched"
    )
}

fn terminate_on_estop(
    reason: &str,
    lifecycle: &mut RunLifecycle,
    outbox: &mut RunEventOutbox,
    control: &mut ExploreControl,
    directed: &mut DirectedIntentStore,
    queued: &mut Option<QueuedGoal>,
    last_rejected_goal: &mut Option<(LtExplorePose2D, u32)>,
    last_decision: &mut ExploreDecision,
    seg_barrier: &mut Option<SegmentReplanBarrier>,
    now_s: f64,
) -> bool {
    if !is_estop_reason(reason) {
        return false;
    }
    if lifecycle.active() && !lifecycle.stop_confirmation_pending() {
        let _ = lifecycle.fail(outbox, now_s, "exploration_stopped_by_estop", false);
    }
    control.complete();
    directed.reset();
    *queued = None;
    *last_rejected_goal = None;
    *last_decision = ExploreDecision::default();
    *seg_barrier = None;
    true
}

#[allow(clippy::too_many_arguments)]
fn apply_segment_timeout(
    seg: &mut PendingSegment,
    snapshot_id: Option<&ExploreMapIdentity>,
    visited: &mut Vec<LtExplorePose2D>,
    counters: &mut Counters,
    lifecycle: &mut RunLifecycle,
    outbox: &mut RunEventOutbox,
    control: &mut ExploreControl,
    cmd_s: f64,
    now_s: f64,
) -> Option<&'static str> {
    if seg.phase != SegmentPhase::CancelRequested {
        let is_exec_timeout = seg.phase == SegmentPhase::Executing;
        let reason = if is_exec_timeout {
            "exploration_segment_execution_timeout"
        } else {
            "exploration_segment_execute_ack_timeout"
        };
        if is_exec_timeout {
            // Execution timeout abandons only this frontier segment so exploration
            // advances after navd confirms cancel, matching Route::Map goal timeouts.
            if snapshot_id.is_some_and(|id| same_map_epoch(&seg.map, id)) {
                visited.push(seg.target);
                if visited.len() > 4096 {
                    visited.drain(0..2048);
                }
            }
            counters.goals_timed_out += 1;
        } else {
            if lifecycle.active() && !lifecycle.stop_confirmation_pending() {
                let _ = lifecycle.fail(outbox, now_s, reason, true);
            }
            control.complete();
        }
        seg.phase = SegmentPhase::CancelRequested;
        seg.phase_started_s = cmd_s;
        seg.deadline_reported = false;
        seg.cancel_acked = false;
        Some(reason)
    } else {
        if !seg.deadline_reported {
            seg.deadline_reported = true;
            let stop_reason = "exploration_segment_cancel_motion_stop_unconfirmed";
            if lifecycle.active() && !lifecycle.stop_confirmation_pending() {
                let _ = lifecycle.fail(outbox, now_s, stop_reason, true);
                control.complete();
            }
            let _ = lifecycle.record_stop_failure(outbox, now_s, stop_reason);
        }
        None
    }
}

#[allow(clippy::too_many_arguments)]
fn apply_goal_rejection(
    rej: QueuedGoal,
    rej_reason: &str,
    lifecycle: &mut RunLifecycle,
    outbox: &mut RunEventOutbox,
    control: &mut ExploreControl,
    directed: &mut DirectedIntentStore,
    visited: &mut Vec<LtExplorePose2D>,
    queued: &mut Option<QueuedGoal>,
    last_rejected_goal: &mut Option<(LtExplorePose2D, u32)>,
    last_decision: &mut ExploreDecision,
    seg_barrier: &mut Option<SegmentReplanBarrier>,
    next_goal_dispatch_s: &mut f64,
    mono_s: f64,
    command_retry_s: f64,
    now_s: f64,
) {
    if terminate_on_estop(
        rej_reason,
        lifecycle,
        outbox,
        control,
        directed,
        queued,
        last_rejected_goal,
        last_decision,
        seg_barrier,
        now_s,
    ) {
        return;
    }
    if !control.running() {
        return;
    }
    let permanent_reject = rej_reason.contains("unreachable")
        || rej_reason.contains("no_go")
        || rej_reason.contains("blocked")
        || rej_reason.contains("outside")
        || rej_reason.contains("invalid")
        || rej_reason.contains("failed");
    let retries = match *last_rejected_goal {
        Some((prev, n)) if (prev.x - rej.target.x).hypot(prev.y - rej.target.y) < 0.05 => n + 1,
        _ => 1,
    };
    if permanent_reject || retries >= 2 {
        visited.push(rej.target);
        *last_rejected_goal = None;
        *last_decision = ExploreDecision::default();
    } else {
        *last_rejected_goal = Some((rej.target, retries));
        *queued = Some(rej);
    }
    *next_goal_dispatch_s = mono_s + command_retry_s;
}

fn write_status_file(path: &Path, body: &serde_json::Value) {
    if let Some(parent) = path.parent() {
        let _ = fs::create_dir_all(parent);
    }
    let tmp = path.with_extension("json.tmp");
    if fs::write(&tmp, format!("{body}\n")).is_ok() {
        let _ = fs::rename(&tmp, path);
    }
}

fn run(mut cfg: Config) -> Result<(), String> {
    let mut saved_coverage: Option<OwnedGrid2D> = if cfg.route == Route::Map {
        let p = cfg.occupancy_path.as_ref().unwrap();
        Some(load_saved_coverage_grid(p, cfg.policy.max_grid_cells)?)
    } else {
        None
    };

    let mut policy = TarePolicy::new(cfg.policy).map_err(|e| e.to_owned())?;
    let boot_id = format!(
        "explore-rs-{}-{:x}",
        std::process::id(),
        SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_nanos() as u64
    );
    let nav_client_id = format!("explore:{boot_id}");

    let session = BusSession::open(cfg.domain_id, None)?;
    let odom_sub = session.declare_typed_subscriber::<msg::Odometry>(topics::ODOMETRY.wire_key, topics::ODOMETRY.qos)?;
    let tf_sub = session.declare_typed_subscriber::<msg::TFMessage>(topics::TF.wire_key, topics::TF.qos)?;
    let tf_static_sub = session.declare_typed_subscriber::<msg::TFMessage>(topics::TF_STATIC.wire_key, topics::TF_STATIC.qos)?;
    let snap_sub = session.declare_typed_subscriber::<msg::ExplorationGrid>(topics::EXPLORATION_SNAPSHOT.wire_key, topics::EXPLORATION_SNAPSHOT.qos)?;
    let goal_status_sub = session.declare_typed_subscriber::<msg::NavigationGoalStatus>(topics::NAV_GOAL_STATUS.wire_key, topics::NAV_GOAL_STATUS.qos)?;
    let cmd_ack_sub = session.declare_typed_subscriber::<msg::NavigationCommandAck>(topics::NAV_COMMAND_ACK.wire_key, topics::NAV_COMMAND_ACK.qos)?;
    let seg_ack_sub = session.declare_typed_subscriber::<msg::ExplorationSegmentAck>(topics::EXPLORATION_SEGMENT_ACK.wire_key, topics::EXPLORATION_SEGMENT_ACK.qos)?;
    let seg_status_sub = session.declare_typed_subscriber::<msg::ExplorationSegmentStatus>(topics::EXPLORATION_SEGMENT_STATUS.wire_key, topics::EXPLORATION_SEGMENT_STATUS.qos)?;
    let ctrl_sub = session.declare_typed_subscriber::<msg::ExplorationCommandRequest>(topics::EXPLORATION_COMMAND.wire_key, topics::EXPLORATION_COMMAND.qos)?;

    let ctrl_ack_pub = session.declare_typed_publisher::<msg::ExplorationCommandAck>(topics::EXPLORATION_ACK.wire_key, topics::EXPLORATION_ACK.qos)?;
    let run_event_pub = session.declare_typed_publisher::<msg::ExplorationRunEvent>(topics::EXPLORATION_RUN_EVENT.wire_key, topics::EXPLORATION_RUN_EVENT.qos)?;
    let cmd_req_pub = session.declare_typed_publisher::<msg::NavigationCommandRequest>(topics::NAV_COMMAND_REQUEST.wire_key, topics::NAV_COMMAND_REQUEST.qos)?;
    let seg_req_pub = session.declare_typed_publisher::<msg::ExplorationSegmentRequest>(topics::EXPLORATION_SEGMENT_REQUEST.wire_key, topics::EXPLORATION_SEGMENT_REQUEST.qos)?;

    let mut outbox = RunEventOutbox::new(boot_id.clone(), 64);
    let mut lifecycle = RunLifecycle::default();
    let cmd_timeout_s = (cfg.command_timeout_ms as f64) * 1e-3;
    let mut goal_lane = GoalCommandLane::new(cfg.command_retry_s, cmd_timeout_s);
    let mut control = ExploreControl::new(256);
    let mut directed = DirectedIntentStore::default();

    let mut map_odom: Option<Rigid2D> = None;
    let mut map_odom_z = 0.0_f64;
    let mut map_odom_recv_s = -1.0_f64;
    let mut robot: Option<(LtExplorePose2D, f64)> = None;
    let mut robot_z = 0.0_f64;
    let mut last_rejected_goal: Option<(LtExplorePose2D, u32)> = None;
    let mut snapshot: Option<ExplorationSnapshot> = None;
    let mut snapshot_recv_s = -1.0_f64;
    let mut pending: Option<PendingGoal> = None;
    let mut pending_seg: Option<PendingSegment> = None;
    let mut seg_barrier: Option<SegmentReplanBarrier> = None;
    let mut queued: Option<QueuedGoal> = None;
    let mut cancel_reason: Option<String> = None;
    let mut visited: Vec<LtExplorePose2D> = Vec::new();
    let mut last_decision = ExploreDecision::default();
    let mut counters = Counters::default();
    let mut last_reason = String::from("waiting_for_start");
    let mut runtime_state: &str;

    let started_mono = Instant::now();
    let req_prefix = format!("explore-{}", (now_unix_s() * 1e6) as u64);
    let mut goal_seq = 0u64;
    let mut seg_seq = 0u64;
    let mut last_seg_attempt_s = -1.0_f64;
    let mut next_goal_dispatch_s = 0.0_f64;
    let mut next_status_s = 0.0_f64;
    let period = Duration::from_secs_f64((1.0 / cfg.tick_hz).max(0.01));

    let send_ctrl_ack = |req_id: &str, run_id: &str, kind: i32, accepted: bool, duplicate: bool, reason: &str, sess_id: &str, rev: u64| {
        let _ = ctrl_ack_pub.publish(&msg::ExplorationCommandAck {
            header: make_header(now_unix_s(), "map"),
            request_id: req_id.to_owned(),
            exploration_run_id: run_id.to_owned(),
            kind,
            accepted,
            duplicate,
            reason: reason.to_owned(),
            product_session_id: sess_id.to_owned(),
            intent_revision: rev,
        });
    };

    let send_seg_req = |seg: &PendingSegment, kind: i32, reason: &str| {
        let half_yaw = if seg.target.yaw.is_finite() { seg.target.yaw * 0.5 } else { 0.0 };
        let _ = seg_req_pub.publish(&msg::ExplorationSegmentRequest {
            header: make_header(now_unix_s(), "map"),
            request_id: seg.binding.request_id.clone(),
            kind,
            session_id: seg.binding.session_id.clone(),
            reset_epoch: seg.binding.reset_epoch,
            minimum_generation: seg.binding.minimum_generation,
            target: msg::Pose {
                position: msg::Point { x: seg.target.x, y: seg.target.y, z: seg.target_z },
                orientation: msg::Quaternion { x: 0.0, y: 0.0, z: half_yaw.sin(), w: half_yaw.cos() },
            },
            reason: reason.to_owned(),
        });
    };

    let send_nav_cmd = |w: &GoalCommandWrite, goal_z: f64| -> bool {
        let mut req = msg::NavigationCommandRequest {
            header: make_header(now_unix_s(), "map"),
            client_id: nav_client_id.clone(),
            task_id: w.task_id.clone(),
            request_id: w.request_id.clone(),
            kind: w.kind,
            reason: w.reason.clone(),
            ..Default::default()
        };
        if w.kind == enums::NavigationCommandKind::GOAL {
            req.goal.position.x = w.target.x;
            req.goal.position.y = w.target.y;
            req.goal.position.z = if goal_z.is_finite() { goal_z } else { 0.0 };
            let half = w.target.yaw * 0.5;
            req.goal.orientation.z = half.sin();
            req.goal.orientation.w = half.cos();
        }
        cmd_req_pub.publish(&req).is_ok()
    };

    let mut pending_ctrl: Option<msg::ExplorationCommandRequest> = None;

    while !STOP_REQUESTED.load(Ordering::Relaxed) {
        if let Some(ref stop_path) = cfg.stop_file {
            if stop_path.exists() {
                break;
            }
        }
        let loop_start = Instant::now();
        let now_s = now_unix_s();
        let cmd_s = started_mono.elapsed().as_secs_f64();
        // Positive monotonic clock for stream freshness (immune to NTP wall-clock steps).
        let mono_s = cmd_s + 1.0;

        outbox.flush(32, |ev| run_event_pub.publish(ev).is_ok());

        // 1. Drain TF, Odometry, ExplorationSnapshot, CommandAck.
        let mut cmd_acks = Vec::new();
        while let Ok(Some((ack, _))) = cmd_ack_sub.take() {
            cmd_acks.push(ack);
        }
        for sub in [&tf_sub, &tf_static_sub] {
            while let Ok(Some((tf, _))) = sub.take() {
                counters.tf_messages += 1;
                if let Some(t) = extract_map_odom_tf(&tf) {
                    map_odom = Some(t);
                    if let Some(tr) = tf
                        .transforms
                        .iter()
                        .find(|tr| tr.header.frame_id == "map" && tr.child_frame_id == "odom")
                    {
                        if tr.transform.translation.z.is_finite() {
                            map_odom_z = tr.transform.translation.z;
                        }
                    }
                    map_odom_recv_s = mono_s;
                }
            }
        }
        while let Ok(Some((odom, _))) = odom_sub.take() {
            counters.odometry_messages += 1;
            match map_pose_from_odometry(&odom, mono_s, map_odom, map_odom_recv_s, mono_s, &cfg.input_gate) {
                Ok(p) => {
                    robot = Some(p);
                    let oz = odom.pose.pose.position.z;
                    if oz.is_finite() {
                        robot_z = if odom.header.frame_id == "map" { oz } else { map_odom_z + oz };
                    }
                }
                Err(r) => {
                    counters.odometry_rejected += 1;
                    last_reason = r.into();
                }
            }
        }
        while let Ok(Some((raw_snap, _))) = snap_sub.take() {
            counters.snapshot_messages += 1;
            let parsed = match parse_exploration_snapshot(&raw_snap, &cfg.input_gate) {
                Ok(s) => s,
                Err(r) => {
                    counters.snapshot_rejected += 1;
                    last_reason = r.into();
                    continue;
                }
            };
            if !canonical_snapshot_binding(
                cfg.route,
                &cfg.product_session_id,
                &cfg.expected_map_id,
                cfg.expected_map_content_epoch,
                &parsed.identity.session_id,
                parsed.identity.live,
                &parsed.identity.map_id,
                parsed.identity.map_content_epoch,
            ) {
                counters.snapshot_rejected += 1;
                last_reason = if parsed.identity.session_id == cfg.product_session_id {
                    "exploration_snapshot_route_mismatch".into()
                } else {
                    "exploration_snapshot_product_session_mismatch".into()
                };
                continue;
            }
            if let Some(ref cur) = snapshot {
                if cur.identity.same_source(&parsed.identity)
                    && (parsed.identity.reset_epoch < cur.identity.reset_epoch
                        || (parsed.identity.reset_epoch == cur.identity.reset_epoch
                            && parsed.identity.generation <= cur.identity.generation))
                {
                    counters.stale_generations += 1;
                    continue;
                }
                if !same_map_epoch(&cur.identity, &parsed.identity) {
                    counters.map_resets += 1;
                    let motion = pending.is_some() || pending_seg.is_some();
                    if lifecycle.active() && !lifecycle.stop_confirmation_pending() {
                        let _ = lifecycle.fail(&mut outbox, now_s, "exploration_map_identity_changed", motion);
                    }
                    control.complete();
                    queued = None;
                    visited.clear();
                    policy.reset();
                    directed.reset();
                    last_decision = ExploreDecision::default();
                    if let Some(ref mut seg) = pending_seg {
                        if seg.phase != SegmentPhase::CancelRequested {
                            seg.phase = SegmentPhase::CancelRequested;
                            seg.phase_started_s = cmd_s;
                            seg.cancel_acked = false;
                            send_seg_req(seg, SEGMENT_CMD_CANCEL, "exploration_map_identity_changed");
                            counters.segment_requests += 1;
                            last_seg_attempt_s = cmd_s;
                        }
                    } else {
                        seg_barrier = None;
                    }
                    if pending.is_some() {
                        cancel_reason = Some("exploration_map_identity_changed".into());
                    }
                }
            }
            snapshot = Some(parsed);
            snapshot_recv_s = mono_s;
        }

        let robot_fresh = robot.is_some_and(|(_, recv_s)| {
            stamp_fresh(recv_s, mono_s, cfg.input_gate.odometry_max_age_s, cfg.input_gate.future_tolerance_s)
        });
        let snapshot_route_bound = snapshot.as_ref().is_some_and(|s| {
            stamp_fresh(snapshot_recv_s, mono_s, cfg.input_gate.snapshot_max_age_s, cfg.input_gate.future_tolerance_s)
                && canonical_snapshot_binding(
                    cfg.route,
                    &cfg.product_session_id,
                    &cfg.expected_map_id,
                    cfg.expected_map_content_epoch,
                    &s.identity.session_id,
                    s.identity.live,
                    &s.identity.map_id,
                    s.identity.map_content_epoch,
                )
        });

        if directed.expire(mono_s) {
            counters.directed_targets_expired += 1;
            queued = None;
            last_decision = ExploreDecision::default();
            if let Some(ref mut seg) = pending_seg {
                if seg.phase != SegmentPhase::CancelRequested {
                    seg.phase = SegmentPhase::CancelRequested;
                    seg.phase_started_s = cmd_s;
                    seg.cancel_acked = false;
                    send_seg_req(seg, SEGMENT_CMD_CANCEL, "directed_exploration_target_expired");
                    counters.segment_requests += 1;
                    last_seg_attempt_s = cmd_s;
                }
            } else if pending.is_some() {
                cancel_reason = Some("directed_exploration_target_expired".into());
            }
            last_reason = "directed_exploration_target_expired".into();
        }

        // 2. Drain ExplorationCommandRequest (ConfigureRoute / Start / Pause / Resume / Stop / DirectedTarget).
        let mut ctrl_msgs = Vec::new();
        if let Some(m) = pending_ctrl.take() {
            ctrl_msgs.push(m);
        }
        while let Ok(Some((m, _))) = ctrl_sub.take() {
            ctrl_msgs.push(m);
        }
        for m in ctrl_msgs {
            counters.control_messages += 1;
            if m.kind == enums::ExplorationCommandKind::CONFIGURE_ROUTE {
                let ack_sess = if m.product_session_id.is_empty() {
                    cfg.product_session_id.clone()
                } else {
                    m.product_session_id.clone()
                };
                let reply = |ok: bool, reason: &str, c: &mut Counters, lr: &mut String| {
                    if ok { c.control_accepted += 1; } else { c.control_rejected += 1; }
                    *lr = reason.to_owned();
                    send_ctrl_ack(&m.request_id, "", m.kind, ok, false, reason, &ack_sess, 0);
                };
                if m.request_id.is_empty() {
                    reply(false, "exploration_request_id_empty", &mut counters, &mut last_reason);
                    continue;
                }
                if m.header.frame_id != "map" {
                    reply(false, "exploration_command_frame_must_be_map", &mut counters, &mut last_reason);
                    continue;
                }
                if control.active() || pending.is_some() || pending_seg.is_some() || lifecycle.stop_confirmation_pending() {
                    reply(false, "exploration_active", &mut counters, &mut last_reason);
                    continue;
                }
                let Some(next_route) = Route::parse(&m.route) else {
                    reply(false, "invalid_exploration_route", &mut counters, &mut last_reason);
                    continue;
                };
                if next_route == Route::Map {
                    if m.map_id.is_empty() || m.map_content_epoch <= 0 || m.occupancy_path.is_empty() {
                        reply(false, "invalid_map_route_configuration", &mut counters, &mut last_reason);
                        continue;
                    }
                    match load_saved_coverage_grid(Path::new(&m.occupancy_path), cfg.policy.max_grid_cells) {
                        Ok(grid) => {
                            saved_coverage = Some(grid);
                            cfg.expected_map_id = m.map_id.clone();
                            cfg.expected_map_content_epoch = m.map_content_epoch;
                            cfg.expected_map_frame = if m.map_frame.is_empty() { "map".into() } else { m.map_frame.clone() };
                            cfg.occupancy_path = Some(PathBuf::from(&m.occupancy_path));
                        }
                        Err(e) => {
                            reply(false, &format!("saved_map_load_failed:{e}"), &mut counters, &mut last_reason);
                            continue;
                        }
                    }
                } else {
                    saved_coverage = None;
                    cfg.expected_map_id.clear();
                    cfg.expected_map_content_epoch = 0;
                    cfg.expected_map_frame.clear();
                    cfg.occupancy_path = None;
                }
                cfg.route = next_route;
                if !m.product_session_id.is_empty() {
                    cfg.product_session_id = m.product_session_id.clone();
                }
                snapshot = None;
                queued = None;
                visited.clear();
                policy.reset();
                directed.reset();
                seg_barrier = None;
                last_decision = ExploreDecision::default();
                reply(true, "route_configured", &mut counters, &mut last_reason);
                continue;
            }

            let motion_before = pending.is_some() || pending_seg.is_some();
            let is_stop_cmd = matches!(m.kind, enums::ExplorationCommandKind::PAUSE | enums::ExplorationCommandKind::STOP);
            let req_slots = if m.kind == enums::ExplorationCommandKind::START {
                2
            } else if is_stop_cmd && lifecycle.stop_confirmation_pending() {
                0
            } else if is_stop_cmd && motion_before {
                MOTION_STOP_RESERVE
            } else {
                1
            };
            let cap_ok = if is_stop_cmd {
                outbox.can_record_motion_stop(req_slots)
            } else {
                outbox.can_record(req_slots)
            };
            let ctrl_in = ControlInput {
                request_id: m.request_id.clone(),
                exploration_run_id: m.exploration_run_id.clone(),
                kind: m.kind,
                product_session_id: m.product_session_id.clone(),
                expected_product_session_id: cfg.product_session_id.clone(),
                reason: m.reason.clone(),
                frame_id: m.header.frame_id.clone(),
                stamp_s: stamp_seconds(&m.header.stamp),
                now_s,
                max_age_s: cfg.control_max_age_s,
                future_tolerance_s: cfg.input_gate.future_tolerance_s,
                inputs_ready: robot_fresh && snapshot_route_bound,
                snapshot_ready: snapshot_route_bound,
                goal_pending: motion_before,
                cancellation_pending: cancel_reason.is_some()
                    || pending_seg.as_ref().is_some_and(|s| s.phase == SegmentPhase::CancelRequested),
                event_capacity_ready: cap_ok,
                has_directed_target: m.has_directed_target,
                directed_target_x: m.directed_target_x,
                directed_target_y: m.directed_target_y,
                directed_target_ttl_s: m.directed_target_ttl_s,
                max_directed_target_ttl_s: cfg.directed_target_max_ttl_s,
            };
            let mut outcome = control.apply(&ctrl_in);
            if !outcome.duplicate && outcome.accepted && outcome.set_directed_target {
                if let Some(ref snap) = snapshot {
                    match directed.set(
                        &outcome.product_session_id,
                        &snap.identity,
                        m.directed_target_x,
                        m.directed_target_y,
                        m.directed_target_ttl_s,
                        mono_s,
                    ) {
                        Ok(rev) => {
                            outcome.intent_revision = rev;
                            control.record_intent_outcome(&m.request_id, true, &outcome.reason, rev);
                            last_decision = ExploreDecision::default();
                            counters.directed_targets_set += 1;
                        }
                        Err(err) => {
                            outcome.accepted = false;
                            outcome.reason = err.into();
                            outcome.clear_queue = false;
                            outcome.request_cancel = false;
                            control.record_intent_outcome(&m.request_id, false, err, directed.revision());
                        }
                    }
                } else {
                    outcome.accepted = false;
                    outcome.reason = "exploration_snapshot_not_ready".into();
                    outcome.clear_queue = false;
                    outcome.request_cancel = false;
                    control.record_intent_outcome(&m.request_id, false, &outcome.reason, directed.revision());
                }
            } else if !outcome.duplicate && outcome.accepted && outcome.clear_directed_target {
                if m.kind == enums::ExplorationCommandKind::CLEAR_DIRECTED_TARGET {
                    let (changed, rev, reason) = directed.clear();
                    outcome.reason = reason.into();
                    outcome.intent_revision = rev;
                    control.record_intent_outcome(&m.request_id, true, reason, rev);
                    if changed {
                        last_decision = ExploreDecision::default();
                        counters.directed_targets_cleared += 1;
                    } else {
                        outcome.clear_queue = false;
                        outcome.request_cancel = false;
                    }
                } else {
                    directed.reset();
                    outcome.intent_revision = 0;
                    control.record_intent_revision(&m.request_id, 0);
                }
            }
            if !outcome.duplicate && outcome.accepted {
                let cmd_reason = if m.reason.is_empty() { &outcome.reason } else { &m.reason };
                match m.kind {
                    enums::ExplorationCommandKind::START => {
                        if let Some(ref snap) = snapshot {
                            let _ = lifecycle.start(
                                &mut outbox,
                                RunBinding {
                                    exploration_run_id: m.exploration_run_id.clone(),
                                    start_request_id: m.request_id.clone(),
                                    product_session_id: cfg.product_session_id.clone(),
                                    route: cfg.route.as_str().into(),
                                    map_id: snap.identity.map_id.clone(),
                                    map_content_epoch: snap.identity.map_content_epoch,
                                },
                                now_s,
                                &outcome.reason,
                            );
                        }
                    }
                    enums::ExplorationCommandKind::PAUSE if outcome.reason == "exploration_pause_admitted" => {
                        let _ = lifecycle.pause(&mut outbox, &m.request_id, now_s, cmd_reason, motion_before);
                    }
                    enums::ExplorationCommandKind::RESUME if outcome.reason == "exploration_resume_admitted" => {
                        let _ = lifecycle.resume(&mut outbox, &m.request_id, now_s, cmd_reason);
                    }
                    enums::ExplorationCommandKind::STOP if outcome.reason == "exploration_stop_admitted" => {
                        let _ = lifecycle.cancel(&mut outbox, &m.request_id, now_s, cmd_reason, motion_before);
                    }
                    _ => {}
                }
            }
            if outcome.clear_queue {
                queued = None;
            }
            if outcome.clear_history {
                visited.clear();
            }
            if outcome.reset_planner {
                policy.reset();
                last_decision = ExploreDecision::default();
            }
            if outcome.request_cancel {
                let reason = if outcome.cancel_reason.is_empty() {
                    "exploration_control_cancel"
                } else {
                    &outcome.cancel_reason
                };
                if let Some(ref mut seg) = pending_seg {
                    if seg.phase != SegmentPhase::CancelRequested {
                        seg.phase = SegmentPhase::CancelRequested;
                        seg.phase_started_s = cmd_s;
                        seg.cancel_acked = false;
                        send_seg_req(seg, SEGMENT_CMD_CANCEL, reason);
                        counters.segment_requests += 1;
                        last_seg_attempt_s = cmd_s;
                    }
                } else if pending.is_some() {
                    cancel_reason = Some(reason.to_owned());
                }
            }
            send_ctrl_ack(
                &m.request_id,
                &outcome.exploration_run_id,
                m.kind,
                outcome.accepted,
                outcome.duplicate,
                &outcome.reason,
                &outcome.product_session_id,
                outcome.intent_revision,
            );
            if outcome.duplicate {
                counters.control_duplicates += 1;
            } else if outcome.accepted {
                counters.control_accepted += 1;
            } else {
                counters.control_rejected += 1;
            }
            last_reason = outcome.reason;
        }

        // 3. Drain NavigationGoalStatus (Route::Map).
        while let Ok(Some((gs, _))) = goal_status_sub.take() {
            counters.goal_status_messages += 1;
            if !is_known_goal_state(gs.state) {
                continue;
            }
            let Some(ref p) = pending else { continue };
            if gs.task_id != p.task_id {
                continue;
            }
            let matched = gs.request_id == p.request_id
                || (!p.cancel_request_id.is_empty() && gs.request_id == p.cancel_request_id);
            if !matched {
                continue;
            }
            let st_reason = if gs.reason.is_empty() {
                goal_state_name(gs.state).to_owned()
            } else {
                gs.reason.clone()
            };
            let current_map = snapshot.as_ref().is_some_and(|s| same_map_epoch(&p.map, &s.identity));
            match gs.state {
                enums::NavigationGoalState::REACHED => {
                    if current_map {
                        visited.push(p.target);
                        if visited.len() > 4096 {
                            visited.drain(0..2048);
                        }
                    }
                    goal_lane.finish_goal();
                    if lifecycle.stop_confirmation_pending() {
                        let _ = lifecycle.confirm_motion_stop(&mut outbox, now_s, &format!("navigation_goal_terminal_after_stop:{st_reason}"));
                    }
                    pending = None;
                    cancel_reason = None;
                    counters.goals_reached += 1;
                    last_reason = "exploration_goal_reached".into();
                }
                enums::NavigationGoalState::FAILED => {
                    let estop_hit = is_estop_reason(&st_reason);
                    if current_map && !estop_hit {
                        visited.push(p.target);
                    }
                    goal_lane.finish_goal();
                    if lifecycle.stop_confirmation_pending() {
                        let _ = lifecycle.confirm_motion_stop(&mut outbox, now_s, &format!("navigation_goal_terminal_after_stop:{st_reason}"));
                    }
                    pending = None;
                    cancel_reason = None;
                    queued = None;
                    last_decision = ExploreDecision::default();
                    counters.goal_failures += 1;
                    if terminate_on_estop(
                        &st_reason,
                        &mut lifecycle,
                        &mut outbox,
                        &mut control,
                        &mut directed,
                        &mut queued,
                        &mut last_rejected_goal,
                        &mut last_decision,
                        &mut seg_barrier,
                        now_s,
                    ) {
                        last_reason = "exploration_stopped_by_estop".into();
                    } else {
                        last_reason = format!("exploration_goal_failed:{st_reason}");
                    }
                }
                enums::NavigationGoalState::CANCELLED => {
                    goal_lane.finish_goal();
                    if lifecycle.stop_confirmation_pending() {
                        let _ = lifecycle.confirm_motion_stop(&mut outbox, now_s, &format!("navigation_goal_terminal_after_stop:{st_reason}"));
                    }
                    pending = None;
                    cancel_reason = None;
                    if terminate_on_estop(
                        &st_reason,
                        &mut lifecycle,
                        &mut outbox,
                        &mut control,
                        &mut directed,
                        &mut queued,
                        &mut last_rejected_goal,
                        &mut last_decision,
                        &mut seg_barrier,
                        now_s,
                    ) {
                        last_reason = "exploration_stopped_by_estop".into();
                    } else {
                        last_reason = format!("exploration_goal_cancelled:{st_reason}");
                    }
                }
                _ => {
                    last_reason = format!("exploration_goal_{st_reason}");
                }
            }
        }

        // 4. Drain ExplorationSegmentAck & ExplorationSegmentStatus (Route::Live).
        while let Ok(Some((ack, _))) = seg_ack_sub.take() {
            counters.segment_ack_messages += 1;
            let mut finish_term: Option<(u64, String)> = None;
            if let Some(ref mut seg) = pending_seg {
                let expected_kind = if seg.phase == SegmentPhase::CancelRequested {
                    SEGMENT_CMD_CANCEL
                } else {
                    SEGMENT_CMD_EXECUTE
                };
                let kind_ok = ack.kind == expected_kind
                    || (seg.phase == SegmentPhase::CancelRequested && ack.kind == SEGMENT_CMD_EXECUTE);
                if kind_ok {
                    let unbound_rej = !ack.accepted
                        && ack.kind == SEGMENT_CMD_EXECUTE
                        && seg.exec_gen == 0
                        && ack.request_id == seg.binding.request_id
                        && ack.header.frame_id == "map"
                        && ack.session_id == seg.binding.session_id
                        && ack.reset_epoch == seg.binding.reset_epoch
                        && (ack.generation == 0 || ack.generation >= seg.binding.minimum_generation);
                    let bound_ok = seg.binding.matches(
                        &ack.request_id,
                        &ack.header.frame_id,
                        &ack.session_id,
                        ack.reset_epoch,
                        ack.generation,
                        ack.live,
                        seg.exec_gen,
                    );
                    if unbound_rej || bound_ok {
                        if seg.exec_gen == 0 && (ack.kind == SEGMENT_CMD_EXECUTE || ack.accepted) {
                            seg.exec_gen = ack.generation;
                        }
                        if !ack.accepted && ack.kind == SEGMENT_CMD_EXECUTE {
                            let term_gen = if ack.generation == 0 { seg.binding.minimum_generation } else { ack.generation };
                            finish_term = Some((term_gen, ack.reason.clone()));
                        } else {
                            if seg.phase == SegmentPhase::CancelRequested && ack.kind == SEGMENT_CMD_CANCEL && ack.accepted {
                                seg.cancel_acked = true;
                            } else if seg.phase == SegmentPhase::AwaitingExecuteAck && ack.accepted {
                                seg.phase = SegmentPhase::Executing;
                                seg.phase_started_s = cmd_s;
                                seg.deadline_reported = false;
                            } else if seg.phase == SegmentPhase::CancelRequested && !ack.accepted {
                                let _ = lifecycle.record_stop_failure(&mut outbox, now_s, &format!("exploration_segment_cancel_rejected:{}", ack.reason));
                            }
                            last_reason = if ack.accepted {
                                format!("exploration_segment_acknowledged:{}", ack.reason)
                            } else {
                                format!("exploration_segment_cancel_rejected:{}", ack.reason)
                            };
                        }
                    }
                }
            }
            if let Some((term_gen, reason)) = finish_term {
                let seg = pending_seg.take().unwrap();
                if lifecycle.stop_confirmation_pending() {
                    let _ = lifecycle.confirm_motion_stop(&mut outbox, now_s, &format!("exploration_segment_execute_rejected_no_motion:{reason}"));
                }
                if let Some(ref snap) = snapshot {
                    if same_map_epoch(&seg.map, &snap.identity) {
                        seg_barrier = Some(SegmentReplanBarrier {
                            map: seg.map,
                            terminal_generation: seg.binding.minimum_generation.max(term_gen).max(snap.identity.generation),
                        });
                    }
                }
                counters.segment_terminals += 1;
                queued = None;
                if terminate_on_estop(
                    &reason,
                    &mut lifecycle,
                    &mut outbox,
                    &mut control,
                    &mut directed,
                    &mut queued,
                    &mut last_rejected_goal,
                    &mut last_decision,
                    &mut seg_barrier,
                    now_s,
                ) {
                    last_reason = "exploration_stopped_by_estop".into();
                } else {
                    last_reason = format!("exploration_segment_terminal:{reason}");
                }
            }
        }
        while let Ok(Some((st, _))) = seg_status_sub.take() {
            counters.segment_status_messages += 1;
            let mut finish_term: Option<(u64, String)> = None;
            if let Some(ref mut seg) = pending_seg {
                if seg.binding.matches(
                    &st.request_id,
                    &st.header.frame_id,
                    &st.session_id,
                    st.reset_epoch,
                    st.generation,
                    st.live,
                    seg.exec_gen,
                ) {
                    if seg.exec_gen == 0 {
                        seg.exec_gen = st.generation;
                    }
                    if is_terminal_segment_state(st.state) {
                        finish_term = Some((st.generation, st.reason.clone()));
                    } else if seg.phase == SegmentPhase::AwaitingExecuteAck {
                        seg.phase = SegmentPhase::Executing;
                        seg.phase_started_s = cmd_s;
                        seg.deadline_reported = false;
                        last_reason = format!("exploration_segment_status:{}", st.reason);
                    }
                }
            }
            if let Some((term_gen, reason)) = finish_term {
                let seg = pending_seg.take().unwrap();
                if lifecycle.stop_confirmation_pending() {
                    let _ = lifecycle.confirm_motion_stop(&mut outbox, now_s, &format!("exploration_segment_terminal_after_stop:{reason}"));
                }
                if let Some(ref snap) = snapshot {
                    if same_map_epoch(&seg.map, &snap.identity) {
                        seg_barrier = Some(SegmentReplanBarrier {
                            map: seg.map,
                            terminal_generation: seg.binding.minimum_generation.max(term_gen).max(snap.identity.generation),
                        });
                    }
                }
                counters.segment_terminals += 1;
                queued = None;
                if terminate_on_estop(
                    &reason,
                    &mut lifecycle,
                    &mut outbox,
                    &mut control,
                    &mut directed,
                    &mut queued,
                    &mut last_rejected_goal,
                    &mut last_decision,
                    &mut seg_barrier,
                    now_s,
                ) {
                    last_reason = "exploration_stopped_by_estop".into();
                } else {
                    last_reason = format!("exploration_segment_terminal:{reason}");
                }
            }
        }
        if let (Some(ref barrier), Some(ref snap)) = (&seg_barrier, &snapshot) {
            if barrier.satisfied(&snap.identity) {
                seg_barrier = None;
                last_decision = ExploreDecision::default();
                last_reason = "exploration_segment_replan_ready".into();
            }
        }

        // 5. Segment retries & timeouts.
        if let Some(ref mut seg) = pending_seg {
            let phase_limit = if seg.phase == SegmentPhase::Executing {
                cfg.goal_timeout_s
            } else {
                cmd_timeout_s
            };
            if cmd_s - seg.phase_started_s >= phase_limit {
                if let Some(reason) = apply_segment_timeout(
                    seg,
                    snapshot.as_ref().map(|s| &s.identity),
                    &mut visited,
                    &mut counters,
                    &mut lifecycle,
                    &mut outbox,
                    &mut control,
                    cmd_s,
                    now_s,
                ) {
                    send_seg_req(seg, SEGMENT_CMD_CANCEL, reason);
                    counters.segment_requests += 1;
                    last_seg_attempt_s = cmd_s;
                    last_reason = reason.into();
                } else {
                    last_reason = "exploration_segment_cancel_motion_stop_unconfirmed".into();
                    // Retain pending_seg until navd confirms terminal status; retry cancel slowly if unacked.
                    if !seg.cancel_acked
                        && (last_seg_attempt_s < 0.0 || cmd_s - last_seg_attempt_s >= cmd_timeout_s)
                    {
                        send_seg_req(seg, SEGMENT_CMD_CANCEL, "exploration_segment_cancel_retry");
                        counters.segment_requests += 1;
                        last_seg_attempt_s = cmd_s;
                    }
                }
            } else if (seg.phase == SegmentPhase::AwaitingExecuteAck || seg.phase == SegmentPhase::CancelRequested)
                && !seg.deadline_reported
                && !(seg.phase == SegmentPhase::CancelRequested && seg.cancel_acked)
                && (last_seg_attempt_s < 0.0 || cmd_s - last_seg_attempt_s >= cfg.command_retry_s)
            {
                let retry_cancel = seg.phase == SegmentPhase::CancelRequested;
                send_seg_req(
                    seg,
                    if retry_cancel { SEGMENT_CMD_CANCEL } else { SEGMENT_CMD_EXECUTE },
                    if retry_cancel { "exploration_segment_cancel_retry" } else { "goal_outside_static_map" },
                );
                counters.segment_requests += 1;
                last_seg_attempt_s = cmd_s;
            }
        }

        // 6. Goal lane dispatch, cancel, and ACK handling (Route::Map).
        if let Some(ref p) = pending {
            if cancel_reason.is_none() {
                if !robot_fresh {
                    cancel_reason = Some("exploration_odometry_stale".into());
                } else if !snapshot_route_bound {
                    cancel_reason = Some("exploration_snapshot_stale".into());
                } else if p.start_acked && mono_s - p.accepted_s > cfg.goal_timeout_s {
                    cancel_reason = Some("exploration_goal_timeout".into());
                    counters.goals_timed_out += 1;
                }
            }
        }
        if control.running()
            && pending.is_none()
            && pending_seg.is_none()
            && seg_barrier.is_none()
            && cancel_reason.is_none()
            && robot_fresh
            && snapshot_route_bound
            && mono_s >= next_goal_dispatch_s
        {
            if let Some(q) = queued.take() {
                if same_map_epoch(&q.map, &snapshot.as_ref().unwrap().identity) {
                    goal_seq += 1;
                    let task_id = format!("{req_prefix}-task-{goal_seq}");
                    let req_id = format!("{req_prefix}-request-{goal_seq}");
                    goal_lane.begin_goal(task_id.clone(), req_id.clone(), q.target, cmd_s);
                    pending = Some(PendingGoal {
                        target: q.target,
                        map: q.map,
                        task_id,
                        request_id: req_id,
                        cancel_request_id: String::new(),
                        accepted_s: mono_s,
                        start_acked: false,
                        cancel_acked: false,
                    });
                    last_reason = "exploration_goal_dispatching".into();
                } else {
                    last_reason = "queued_goal_map_epoch_changed".into();
                }
            }
        }
        if let (Some(ref mut p), Some(ref cr)) = (&mut pending, &cancel_reason) {
            if !p.cancel_acked {
                if goal_lane.request_cancel(cr, cmd_s) {
                    p.cancel_request_id = goal_lane.cancel_req_id().to_owned();
                } else {
                    pending = None;
                    cancel_reason = None;
                    if lifecycle.stop_confirmation_pending() {
                        let _ = lifecycle.confirm_motion_stop(&mut outbox, now_s, "navigation_goal_not_dispatched");
                    }
                    last_reason = "exploration_goal_cancelled_before_dispatch".into();
                }
            }
        }
        for ack in &cmd_acks {
            let mut rejected_goal: Option<(QueuedGoal, String)> = None;
            if let Some(ref mut p) = pending {
                if ack.task_id == p.task_id {
                    if ack.kind == enums::NavigationCommandKind::GOAL && ack.request_id == p.request_id {
                        if ack.accepted {
                            if !p.start_acked {
                                p.start_acked = true;
                                p.accepted_s = mono_s;
                                counters.goals_accepted += 1;
                            }
                            last_rejected_goal = None;
                            if cancel_reason.is_none() {
                                last_reason = "exploration_goal_accepted".into();
                            }
                        } else {
                            counters.goals_rejected += 1;
                            last_reason = format!("exploration_goal_rejected:{}", ack.reason);
                            rejected_goal = Some((
                                QueuedGoal { target: p.target, map: p.map.clone() },
                                ack.reason.clone(),
                            ));
                        }
                    } else if ack.kind == enums::NavigationCommandKind::TASK_CANCEL
                        && !p.cancel_request_id.is_empty()
                        && ack.request_id == p.cancel_request_id
                    {
                        if ack.accepted {
                            if !p.cancel_acked {
                                counters.cancels_accepted += 1;
                            }
                            p.cancel_acked = true;
                            last_reason = "exploration_cancel_acknowledged".into();
                        } else {
                            counters.cancels_rejected += 1;
                            last_reason = format!("exploration_cancel_rejected:{}", ack.reason);
                            let _ = lifecycle.record_stop_failure(&mut outbox, now_s, &last_reason);
                        }
                    }
                }
            }
            if let Some((rej, rej_reason)) = rejected_goal {
                goal_lane.finish_goal();
                pending = None;
                if cancel_reason.is_some() {
                    cancel_reason = None;
                    if lifecycle.stop_confirmation_pending() {
                        let _ = lifecycle.confirm_motion_stop(&mut outbox, now_s, "navigation_goal_rejected_before_motion");
                    }
                    if terminate_on_estop(
                        &rej_reason,
                        &mut lifecycle,
                        &mut outbox,
                        &mut control,
                        &mut directed,
                        &mut queued,
                        &mut last_rejected_goal,
                        &mut last_decision,
                        &mut seg_barrier,
                        now_s,
                    ) {
                        last_reason = "exploration_stopped_by_estop".into();
                    }
                } else {
                    let was_estop = is_estop_reason(&rej_reason);
                    apply_goal_rejection(
                        rej,
                        &rej_reason,
                        &mut lifecycle,
                        &mut outbox,
                        &mut control,
                        &mut directed,
                        &mut visited,
                        &mut queued,
                        &mut last_rejected_goal,
                        &mut last_decision,
                        &mut seg_barrier,
                        &mut next_goal_dispatch_s,
                        mono_s,
                        cfg.command_retry_s,
                        now_s,
                    );
                    if was_estop {
                        last_reason = "exploration_stopped_by_estop".into();
                    }
                }
            }
        }
        let transport_ready = cmd_req_pub.matched_subscribers() > 0 && cmd_ack_sub.matched_publishers() > 0;
        for w in goal_lane.advance(cmd_s, transport_ready, &cmd_acks) {
            let ok = send_nav_cmd(&w, robot_z);
            goal_lane.record_write_result(&w.request_id, ok);
        }
        if let Some(dl) = goal_lane.take_deadline() {
            match dl {
                GoalCommandDeadline::StartAck => {
                    let reason = "exploration_goal_start_ack_timeout";
                    if lifecycle.active() && !lifecycle.stop_confirmation_pending() {
                        let _ = lifecycle.fail(&mut outbox, now_s, reason, true);
                    }
                    control.complete();
                    cancel_reason = Some(reason.into());
                    last_reason = reason.into();
                }
                GoalCommandDeadline::CancelTerminal => {
                    let reason = "exploration_goal_cancel_motion_stop_unconfirmed";
                    let _ = lifecycle.record_stop_failure(&mut outbox, now_s, reason);
                    goal_lane.finish_goal();
                    pending = None;
                    cancel_reason = None;
                    last_reason = reason.into();
                }
            }
        }

        // 7. Run pure-Rust TarePolicy when running & idle.
        if control.running()
            && pending.is_none()
            && pending_seg.is_none()
            && seg_barrier.is_none()
            && queued.is_none()
            && cancel_reason.is_none()
            && robot_fresh
            && snapshot_route_bound
        {
            let snap = snapshot.as_ref().unwrap();
            let (robot_pose, _) = robot.unwrap();
            let prev = &last_decision.diagnostics;
            let already_committed = prev.state_committed
                && prev.session_id == snap.identity.session_id
                && prev.map_id == snap.identity.map_id
                && prev.map_content_epoch == snap.identity.map_content_epoch
                && prev.reset_epoch == snap.identity.reset_epoch
                && prev.accepted_generation == snap.identity.generation
                && prev.accepted_intent_revision == directed.revision();
            if !already_committed {
                counters.plans += 1;
                let dir_target = directed
                    .current(control.session_id(), &snap.identity, mono_s)
                    .map(|d| DirectedTarget { x: d.x, y: d.y });
                let (exp_view, obs_view) = if cfg.route == Route::Map {
                    if let Some(ref saved) = saved_coverage {
                        (saved.view(), Some(snap.grid.view()))
                    } else {
                        (snap.grid.view(), None)
                    }
                } else {
                    (snap.grid.view(), None)
                };
                let input = ExploreInput {
                    exploration_grid: exp_view,
                    live_observation_grid: obs_view,
                    robot_pose,
                    visited_goals: &visited,
                    stamp_s: snap.stamp_s,
                    map_frame: "map",
                    directed_target: dir_target,
                    directed_intent_revision: directed.revision(),
                    map: snap.identity.clone(),
                };
                last_decision = policy.plan(&input, || STOP_REQUESTED.load(Ordering::Relaxed));
                last_reason = last_decision.reason.to_owned();
                if !last_decision.diagnostics.state_committed {
                    counters.plan_rejected += 1;
                } else if last_decision.has_goal {
                    let target = LtExplorePose2D {
                        x: last_decision.goal_x,
                        y: last_decision.goal_y,
                        yaw: last_decision.goal_yaw,
                    };
                    if cfg.route.uses_live_segment() {
                        seg_seq += 1;
                        let seg = PendingSegment {
                            target,
                            target_z: robot_z,
                            map: snap.identity.clone(),
                            binding: SegmentBinding {
                                request_id: format!("{req_prefix}-segment-{seg_seq}"),
                                session_id: snap.identity.session_id.clone(),
                                reset_epoch: snap.identity.reset_epoch,
                                minimum_generation: snap.identity.generation,
                            },
                            phase: SegmentPhase::AwaitingExecuteAck,
                            exec_gen: 0,
                            phase_started_s: cmd_s,
                            deadline_reported: false,
                            cancel_acked: false,
                        };
                        send_seg_req(&seg, SEGMENT_CMD_EXECUTE, "live_route");
                        counters.segment_requests += 1;
                        last_seg_attempt_s = cmd_s;
                        pending_seg = Some(seg);
                        last_reason = "live_route_requested".into();
                    } else {
                        queued = Some(QueuedGoal {
                            target,
                            map: snap.identity.clone(),
                        });
                    }
                }
            }
        }

        if control.running()
            && last_decision.done
            && pending.is_none()
            && pending_seg.is_none()
            && seg_barrier.is_none()
            && queued.is_none()
            && cancel_reason.is_none()
        {
            let comp_reason = if last_decision.reason.is_empty() {
                "exploration_completed"
            } else {
                last_decision.reason
            };
            if lifecycle.complete(&mut outbox, now_s, comp_reason) && control.complete() {
                directed.reset();
                last_reason = comp_reason.into();
            }
        }

        runtime_state = if cancel_reason.is_some()
            || pending_seg.as_ref().is_some_and(|s| s.phase == SegmentPhase::CancelRequested)
        {
            "cancelling"
        } else if !control.active() {
            "idle"
        } else if control.paused() {
            "paused"
        } else if let Some(ref s) = pending_seg {
            if s.phase == SegmentPhase::AwaitingExecuteAck { "segment_dispatching" } else { "segment_executing" }
        } else if let Some(ref p) = pending {
            if p.start_acked { "executing" } else { "dispatching" }
        } else if queued.is_some() {
            "dispatching"
        } else if seg_barrier.is_some() {
            "waiting_segment_snapshot"
        } else if !robot_fresh {
            "waiting_odometry"
        } else if !snapshot_route_bound {
            "waiting_map"
        } else if last_decision.done {
            "complete"
        } else {
            "planning"
        };

        if mono_s >= next_status_s {
            next_status_s = mono_s + cfg.status_period_s;
            if let Some(ref status_path) = cfg.status_file {
                let d = &last_decision.diagnostics;
                let ob = outbox.stats();
                let (map_id_s, map_epoch_s, reset_ep_s, gen_s, live_s) = match snapshot.as_ref() {
                    Some(s) => (
                        s.identity.map_id.as_str(),
                        s.identity.map_content_epoch,
                        s.identity.reset_epoch,
                        s.identity.generation,
                        s.identity.live,
                    ),
                    None => (
                        cfg.expected_map_id.as_str(),
                        cfg.expected_map_content_epoch,
                        0,
                        0,
                        cfg.route == Route::Live,
                    ),
                };
                let payload = json!({
                    "schema_version": "lingtu.explore.status.v2",
                    "endpoint": "lingtu_explore_dds",
                    "runtime": "rust",
                    "boot_id": outbox.boot_id(),
                    "producer_boot_id": outbox.boot_id(),
                    "product": cfg.product,
                    "product_session_id": cfg.product_session_id,
                    "stamp_s": now_s,
                    "boottime_ns": now_boottime_ns(),
                    "domain_id": cfg.domain_id,
                    "route": cfg.route.as_str(),
                    "map": {
                        "frame_id": "map",
                        "map_id": map_id_s,
                        "map_content_epoch": map_epoch_s,
                        "reset_epoch": reset_ep_s,
                        "generation": gen_s,
                        "live": live_s,
                    },
                    "state": runtime_state,
                    "reason": last_reason,
                    "active": control.active(),
                    "paused": control.paused(),
                    "exploration_run_id": control.run_id(),
                    "ready": robot_fresh && snapshot_route_bound,
                    "pending_goal": pending.as_ref().map(|p| json!({
                        "x": p.target.x, "y": p.target.y,
                        "task_id": p.task_id,
                        "request_id": p.request_id,
                        "start_acked": p.start_acked,
                    })),
                    "pending_segment": pending_seg.as_ref().map(|s| json!({
                        "x": s.target.x, "y": s.target.y,
                        "request_id": s.binding.request_id,
                        "phase": s.phase.as_str(),
                    })),
                    "planner": {
                        "phase": d.phase,
                        "accepted_generation": d.accepted_generation,
                        "accepted_intent_revision": d.accepted_intent_revision,
                        "reachable_free_cells": d.reachable_free_cells,
                        "frontier_cells": d.frontier_cells,
                        "frontier_clusters": d.frontier_clusters,
                        "keypose_nodes": d.keypose_nodes,
                        "covered_cells": d.covered_cells,
                        "route_targets": d.route_targets,
                        "planning_time_ms": d.planning_time_ms,
                        "state_committed": d.state_committed,
                    },
                    "run_event_outbox": {
                        "accepted": ob.accepted,
                        "delivered": ob.delivered,
                        "pending": ob.pending,
                        "delivery_failures": ob.delivery_failures,
                    },
                    "counters": {
                        "tf_messages": counters.tf_messages,
                        "odometry_messages": counters.odometry_messages,
                        "snapshot_messages": counters.snapshot_messages,
                        "plans": counters.plans,
                        "goals_accepted": counters.goals_accepted,
                        "goals_reached": counters.goals_reached,
                        "segment_requests": counters.segment_requests,
                        "segment_terminals": counters.segment_terminals,
                        "control_accepted": counters.control_accepted,
                        "control_rejected": counters.control_rejected,
                    },
                });
                write_status_file(status_path, &payload);
            }
        }

        outbox.flush(32, |ev| run_event_pub.publish(ev).is_ok());

        let elapsed = loop_start.elapsed();
        if elapsed < period {
            let rem = (period - elapsed).min(Duration::from_millis(50));
            if let Ok(Some((m, _))) = ctrl_sub.wait_take(rem) {
                pending_ctrl = Some(m);
            }
        }
    }

    // Cancel any active goal or segment before writing final stopped status.
    if pending.is_some() || pending_seg.is_some() {
        let shut_reason = "exploration_endpoint_stopped";
        let shut_cmd_s = started_mono.elapsed().as_secs_f64();
        if let Some(ref mut seg) = pending_seg {
            if seg.phase != SegmentPhase::CancelRequested {
                seg.phase = SegmentPhase::CancelRequested;
                seg.phase_started_s = shut_cmd_s;
                seg.cancel_acked = false;
                send_seg_req(seg, SEGMENT_CMD_CANCEL, shut_reason);
                counters.segment_requests += 1;
                last_seg_attempt_s = shut_cmd_s;
            }
        }
        if let Some(ref mut p) = pending {
            if p.cancel_request_id.is_empty() {
                if goal_lane.request_cancel(shut_reason, shut_cmd_s) {
                    p.cancel_request_id = goal_lane.cancel_req_id().to_owned();
                } else {
                    pending = None;
                }
            }
        }
        let deadline = Instant::now() + Duration::from_millis(1500);
        while (pending.is_some() || pending_seg.is_some()) && Instant::now() < deadline {
            let cmd_s = started_mono.elapsed().as_secs_f64();
            let mut acks = Vec::new();
            while let Ok(Some((ack, _))) = cmd_ack_sub.take() {
                acks.push(ack);
            }
            for ack in &acks {
                if let Some(ref p) = pending {
                    if ack.task_id == p.task_id
                        && ack.kind == enums::NavigationCommandKind::TASK_CANCEL
                        && !p.cancel_request_id.is_empty()
                        && ack.request_id == p.cancel_request_id
                        && !ack.accepted
                        && matches!(ack.reason.as_str(), "no_active_goal" | "task_not_active")
                    {
                        goal_lane.finish_goal();
                        pending = None;
                    }
                }
            }
            let transport_ready =
                cmd_req_pub.matched_subscribers() > 0 && cmd_ack_sub.matched_publishers() > 0;
            for w in goal_lane.advance(cmd_s, transport_ready, &acks) {
                if w.kind == enums::NavigationCommandKind::TASK_CANCEL {
                    let ok = send_nav_cmd(&w, robot_z);
                    goal_lane.record_write_result(&w.request_id, ok);
                }
            }
            while let Ok(Some((gs, _))) = goal_status_sub.take() {
                if let Some(ref p) = pending {
                    let matched = gs.task_id == p.task_id
                        && (gs.request_id == p.request_id
                            || (!p.cancel_request_id.is_empty()
                                && gs.request_id == p.cancel_request_id));
                    if matched
                        && matches!(
                            gs.state,
                            enums::NavigationGoalState::REACHED
                                | enums::NavigationGoalState::FAILED
                                | enums::NavigationGoalState::CANCELLED
                        )
                    {
                        goal_lane.finish_goal();
                        pending = None;
                    }
                }
            }
            while let Ok(Some((ack, _))) = seg_ack_sub.take() {
                if let Some(ref mut seg) = pending_seg {
                    if ack.kind == SEGMENT_CMD_CANCEL
                        && seg.binding.matches(
                            &ack.request_id,
                            &ack.header.frame_id,
                            &ack.session_id,
                            ack.reset_epoch,
                            ack.generation,
                            ack.live,
                            seg.exec_gen,
                        )
                    {
                        if ack.accepted {
                            seg.cancel_acked = true;
                            if seg.exec_gen == 0 {
                                pending_seg = None;
                            }
                        } else if matches!(
                            ack.reason.as_str(),
                            "no_active_segment" | "segment_not_active"
                        ) {
                            pending_seg = None;
                        }
                    }
                }
            }
            while let Ok(Some((st, _))) = seg_status_sub.take() {
                if let Some(ref seg) = pending_seg {
                    if is_terminal_segment_state(st.state)
                        && seg.binding.matches(
                            &st.request_id,
                            &st.header.frame_id,
                            &st.session_id,
                            st.reset_epoch,
                            st.generation,
                            st.live,
                            seg.exec_gen,
                        )
                    {
                        pending_seg = None;
                        counters.segment_terminals += 1;
                    }
                }
            }
            if let Some(ref seg) = pending_seg {
                if !seg.cancel_acked && cmd_s - last_seg_attempt_s >= cfg.command_retry_s {
                    send_seg_req(seg, SEGMENT_CMD_CANCEL, "exploration_segment_cancel_retry");
                    counters.segment_requests += 1;
                    last_seg_attempt_s = cmd_s;
                }
            }
            if pending.is_none() && pending_seg.is_none() {
                break;
            }
            thread::sleep(Duration::from_millis(25));
        }
    }

    // Graceful shutdown flush.
    let now_s = now_unix_s();
    let motion_pending = pending.is_some() || pending_seg.is_some();
    if motion_pending {
        last_reason = "exploration_shutdown_stop_unconfirmed".into();
    }
    if lifecycle.active() && !lifecycle.stop_confirmation_pending() {
        let _ = lifecycle.fail(&mut outbox, now_s, "exploration_endpoint_stopped", motion_pending);
    }
    if !motion_pending && lifecycle.stop_confirmation_pending() {
        let _ = lifecycle.confirm_motion_stop(&mut outbox, now_s, "exploration_shutdown_no_pending_motion");
    }
    outbox.flush(64, |ev| run_event_pub.publish(ev).is_ok());
    if let Some(ref status_path) = cfg.status_file {
        let d = &last_decision.diagnostics;
        let ob = outbox.stats();
        let (map_id_s, map_epoch_s, reset_ep_s, gen_s, live_s) = match snapshot.as_ref() {
            Some(s) => (
                s.identity.map_id.as_str(),
                s.identity.map_content_epoch,
                s.identity.reset_epoch,
                s.identity.generation,
                s.identity.live,
            ),
            None => (
                cfg.expected_map_id.as_str(),
                cfg.expected_map_content_epoch,
                0,
                0,
                cfg.route == Route::Live,
            ),
        };
        let payload = json!({
            "schema_version": "lingtu.explore.status.v2",
            "endpoint": "lingtu_explore_dds",
            "runtime": "rust",
            "boot_id": outbox.boot_id(),
            "producer_boot_id": outbox.boot_id(),
            "product": cfg.product,
            "product_session_id": cfg.product_session_id,
            "stamp_s": now_s,
            "boottime_ns": now_boottime_ns(),
            "domain_id": cfg.domain_id,
            "route": cfg.route.as_str(),
            "map": {
                "frame_id": "map",
                "map_id": map_id_s,
                "map_content_epoch": map_epoch_s,
                "reset_epoch": reset_ep_s,
                "generation": gen_s,
                "live": live_s,
            },
            "state": if motion_pending { "stop_unconfirmed" } else { "stopped" },
            "reason": last_reason,
            "active": false,
            "paused": false,
            "exploration_run_id": control.run_id(),
            "ready": false,
            "pending_goal": pending.as_ref().map(|p| json!({
                "x": p.target.x, "y": p.target.y,
                "task_id": p.task_id,
                "request_id": p.request_id,
                "start_acked": p.start_acked,
            })),
            "pending_segment": pending_seg.as_ref().map(|s| json!({
                "x": s.target.x, "y": s.target.y,
                "request_id": s.binding.request_id,
                "phase": s.phase.as_str(),
            })),
            "planner": {
                "phase": d.phase,
                "accepted_generation": d.accepted_generation,
                "state_committed": d.state_committed,
            },
            "run_event_outbox": {
                "accepted": ob.accepted,
                "delivered": ob.delivered,
                "pending": ob.pending,
                "delivery_failures": ob.delivery_failures,
            },
            "counters": {
                "tf_messages": counters.tf_messages,
                "odometry_messages": counters.odometry_messages,
                "snapshot_messages": counters.snapshot_messages,
                "plans": counters.plans,
                "goals_accepted": counters.goals_accepted,
                "goals_reached": counters.goals_reached,
                "segment_requests": counters.segment_requests,
                "segment_terminals": counters.segment_terminals,
                "control_accepted": counters.control_accepted,
                "control_rejected": counters.control_rejected,
            },
        });
        write_status_file(status_path, &payload);
    }
    Ok(())
}

pub fn run_cli() -> ExitCode {
    install_signal_handlers();
    let args: Vec<String> = env::args().skip(1).collect();
    let cfg = match parse_args(&args) {
        Ok(Some(c)) => c,
        Ok(None) => return ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("lingtu_explore_dds: {e}");
            return ExitCode::from(1);
        }
    };
    if let Err(e) = run(cfg) {
        eprintln!("lingtu_explore_dds: {e}");
        return ExitCode::from(1);
    }
    ExitCode::SUCCESS
}

#[allow(dead_code)]
fn main() -> ExitCode {
    run_cli()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn start_active_run(
        control: &mut ExploreControl,
        lifecycle: &mut RunLifecycle,
        outbox: &mut RunEventOutbox,
        now_s: f64,
    ) {
        let ctrl_in = ControlInput {
            kind: enums::ExplorationCommandKind::START,
            request_id: "req-start-1".into(),
            exploration_run_id: "run-1".into(),
            product_session_id: "sess-1".into(),
            expected_product_session_id: "sess-1".into(),
            reason: "test".into(),
            frame_id: "map".into(),
            stamp_s: now_s,
            now_s,
            max_age_s: 10.0,
            future_tolerance_s: 0.5,
            inputs_ready: true,
            snapshot_ready: true,
            goal_pending: false,
            cancellation_pending: false,
            event_capacity_ready: true,
            has_directed_target: false,
            directed_target_x: 0.0,
            directed_target_y: 0.0,
            directed_target_ttl_s: 0.0,
            max_directed_target_ttl_s: 300.0,
        };
        assert!(control.apply(&ctrl_in).accepted);
        assert!(lifecycle.start(
            outbox,
            RunBinding {
                exploration_run_id: "run-1".into(),
                start_request_id: "req-start-1".into(),
                product_session_id: "sess-1".into(),
                route: "map".into(),
                map_id: "warehouse".into(),
                map_content_epoch: 1,
            },
            now_s,
            "exploration_start_admitted",
        ));
    }

    // E-STOP goal rejection terminates exploration immediately and never blacklists the target.
    #[test]
    fn estop_reject_stops_run() {
        let mut outbox = RunEventOutbox::new("boot-1".into(), 16);
        let mut lifecycle = RunLifecycle::default();
        let mut control = ExploreControl::new(16);
        let mut directed = DirectedIntentStore::default();
        start_active_run(&mut control, &mut lifecycle, &mut outbox, 100.0);

        let mut visited = Vec::new();
        let mut queued = Some(QueuedGoal {
            target: LtExplorePose2D { x: 1.0, y: 2.0, yaw: 0.0 },
            map: ExploreMapIdentity::default(),
        });
        let mut last_rejected = None;
        let mut last_decision = ExploreDecision::default();
        let mut seg_barrier = Some(SegmentReplanBarrier {
            map: ExploreMapIdentity::default(),
            terminal_generation: 3,
        });
        let mut next_dispatch = 0.0;

        apply_goal_rejection(
            QueuedGoal {
                target: LtExplorePose2D { x: 4.0, y: 5.0, yaw: 0.0 },
                map: ExploreMapIdentity::default(),
            },
            "estop_active",
            &mut lifecycle,
            &mut outbox,
            &mut control,
            &mut directed,
            &mut visited,
            &mut queued,
            &mut last_rejected,
            &mut last_decision,
            &mut seg_barrier,
            &mut next_dispatch,
            10.0,
            0.5,
            101.0,
        );

        assert!(!control.running());
        assert!(!control.active());
        assert!(!lifecycle.active());
        assert!(visited.is_empty());
        assert!(queued.is_none());
        assert!(seg_barrier.is_none());
        let mut events = Vec::new();
        outbox.flush(16, |ev| {
            events.push(ev.clone());
            true
        });
        let last = events.last().expect("terminal event");
        assert_eq!(last.state, enums::ExplorationRunState::FAILED);
        assert_eq!(last.reason, "exploration_stopped_by_estop");
        assert!(last.motion_stop_confirmed);
    }

    // E-STOP cancel on a live segment or active goal ends the run so E-STOP reset stays idle.
    #[test]
    fn estop_cancel_stops_run() {
        let mut outbox = RunEventOutbox::new("boot-2".into(), 16);
        let mut lifecycle = RunLifecycle::default();
        let mut control = ExploreControl::new(16);
        let mut directed = DirectedIntentStore::default();
        start_active_run(&mut control, &mut lifecycle, &mut outbox, 200.0);

        let mut queued = None;
        let mut last_rejected = None;
        let mut last_decision = ExploreDecision::default();
        let mut seg_barrier = None;

        assert!(!terminate_on_estop(
            "operator_cancel",
            &mut lifecycle,
            &mut outbox,
            &mut control,
            &mut directed,
            &mut queued,
            &mut last_rejected,
            &mut last_decision,
            &mut seg_barrier,
            201.0,
        ));
        assert!(control.running());

        assert!(terminate_on_estop(
            "estop",
            &mut lifecycle,
            &mut outbox,
            &mut control,
            &mut directed,
            &mut queued,
            &mut last_rejected,
            &mut last_decision,
            &mut seg_barrier,
            202.0,
        ));
        assert!(!control.running());
        assert!(!lifecycle.active());
    }

    // Live segment Executing timeout marks target visited and cancels only that segment,
    // keeping exploration alive; AwaitingExecuteAck timeout still fails the run.
    #[test]
    fn live_seg_exec_timeout_continues() {
        let mut outbox = RunEventOutbox::new("boot-5".into(), 16);
        let mut lifecycle = RunLifecycle::default();
        let mut control = ExploreControl::new(16);
        start_active_run(&mut control, &mut lifecycle, &mut outbox, 500.0);

        let snap_id = ExploreMapIdentity {
            frame_id: "map".into(),
            map_id: String::new(),
            map_content_epoch: 0,
            session_id: "sess-1".into(),
            reset_epoch: 1,
            generation: 5,
            live: true,
        };
        let mut seg = PendingSegment {
            target: LtExplorePose2D { x: 3.0, y: 1.5, yaw: 0.0 },
            target_z: 0.35,
            map: snap_id.clone(),
            binding: SegmentBinding {
                request_id: "seg-1".into(),
                session_id: "sess-1".into(),
                reset_epoch: 1,
                minimum_generation: 5,
            },
            phase: SegmentPhase::Executing,
            exec_gen: 5,
            phase_started_s: 10.0,
            deadline_reported: false,
            cancel_acked: false,
        };
        let mut visited = Vec::new();
        let mut counters = Counters::default();

        let reason = apply_segment_timeout(
            &mut seg,
            Some(&snap_id),
            &mut visited,
            &mut counters,
            &mut lifecycle,
            &mut outbox,
            &mut control,
            40.0,
            540.0,
        );
        assert_eq!(reason, Some("exploration_segment_execution_timeout"));
        assert_eq!(seg.phase, SegmentPhase::CancelRequested);
        assert_eq!(visited.len(), 1);
        assert_eq!(counters.goals_timed_out, 1);
        assert!(control.running(), "execution timeout must not kill live exploration run");
        assert!(lifecycle.active());

        let mut seg_ack = PendingSegment {
            phase: SegmentPhase::AwaitingExecuteAck,
            ..seg
        };
        let ack_reason = apply_segment_timeout(
            &mut seg_ack,
            Some(&snap_id),
            &mut visited,
            &mut counters,
            &mut lifecycle,
            &mut outbox,
            &mut control,
            45.0,
            545.0,
        );
        assert_eq!(ack_reason, Some("exploration_segment_execute_ack_timeout"));
        assert!(!control.running());
    }
}
