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
use lingtu_nav_rt::navd::now_boottime_ns;
use lingtu_nav_rt::transform::RigidTransform;
use lingtu_nav_rt::explore::{
    canonical_snapshot_binding, goal_state_name, is_known_goal_state, is_terminal_segment_state,
    load_saved_coverage_grid, parse_exploration_snapshot, same_map_epoch, stamp_fresh,
    stamp_seconds, ControlInput, DirectedIntentStore, ExplorationSnapshot, ExploreControl,
    GoalCommandDeadline, GoalCommandLane, GoalCommandWrite, InputGateConfig, OwnedGrid2D, Route,
    RunBinding, RunEventOutbox, RunLifecycle, SegmentBinding, SegmentReplanBarrier,
    MAX_DIRECTED_TTL_S, MOTION_STOP_RESERVE, SEGMENT_CMD_CANCEL, SEGMENT_CMD_EXECUTE,
    SEGMENT_STATE_CANCELLED, SEGMENT_STATE_FAILED, SEGMENT_STATE_REACHED,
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

fn apply_policy_env(
    policy: &mut LtExploreTareConfig,
    input_gate: &mut InputGateConfig,
    get_env: impl Fn(&str) -> String,
) -> Result<(), String> {
    let env_f64 = |name: &str| -> Result<Option<f64>, String> {
        let s = get_env(name);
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
        let s = get_env(name);
        if s.is_empty() {
            return Ok(None);
        }
        s.parse::<usize>()
            .map(Some)
            .map_err(|_| format!("invalid {name}"))
    };
    let env_i32 = |name: &str| -> Result<Option<i32>, String> {
        let s = get_env(name);
        if s.is_empty() {
            return Ok(None);
        }
        s.parse::<i32>()
            .map(Some)
            .map_err(|_| format!("invalid {name}"))
    };
    let env_u8 = |name: &str| -> Result<Option<u8>, String> {
        let s = get_env(name);
        if s.is_empty() {
            return Ok(None);
        }
        s.parse::<u8>()
            .map(Some)
            .map_err(|_| format!("invalid {name}"))
    };

    if let Some(v) = env_f64("LINGTU_EXPLORE_DIRECTED_PROGRESS_WEIGHT")? { policy.directed_progress_weight = v; }
    if let Some(v) = env_i32("LINGTU_EXPLORE_MIN_FRONTIER_SIZE")? { policy.min_frontier_size = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_SENSOR_RANGE_M")? { policy.sensor_range_m = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_SENSOR_HORIZONTAL_FOV_RAD")? { policy.sensor_horizontal_fov_rad = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_SENSOR_YAW_OFFSET_RAD")? { policy.sensor_yaw_offset_rad = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_CANDIDATE_RADIUS_M")? { policy.candidate_radius_m = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_MIN_GOAL_DISTANCE_M")? { policy.min_goal_distance_m = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_NOVELTY_RADIUS_M")? { policy.novelty_radius_m = v; }
    if let Some(v) = env_i32("LINGTU_EXPLORE_MAX_CANDIDATES")? { policy.max_candidates = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_COVERAGE_RESOLUTION_M")? { policy.coverage_resolution_m = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_LOCAL_ROUTE_RADIUS_M")? { policy.local_route_radius_m = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_RETURN_HOME_DISTANCE_M")? { policy.return_home_distance_m = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_KEYPOSE_MIN_DISTANCE_M")? { policy.keypose_min_distance_m = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_KEYPOSE_CONNECT_DISTANCE_M")? { policy.keypose_connect_distance_m = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_GAIN_WEIGHT")? { policy.gain_weight = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_TRAVEL_WEIGHT")? { policy.travel_weight = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_MOMENTUM_WEIGHT")? { policy.momentum_weight = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_REVISIT_WEIGHT")? { policy.revisit_weight = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_MAX_PLAN_TIME_MS")? { policy.max_plan_time_ms = v; }
    if let Some(v) = env_i32("LINGTU_EXPLORE_ROUTE_2OPT_ITERATIONS")? { policy.route_2opt_iterations = v; }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_GRID_CELLS")? {
        policy.max_grid_cells = v;
        input_gate.max_grid_cells = v;
    }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_FRONTIER_CELLS")? { policy.max_frontier_cells = v; }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_FRONTIER_CLUSTERS")? { policy.max_frontier_clusters = v; }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_COVERAGE_CELLS")? { policy.max_coverage_cells = v; }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_KNOWN_MAP_CANDIDATE_SAMPLES")? { policy.max_known_map_candidate_samples = v; }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_KNOWN_MAP_GAIN_CHECKS_PER_CANDIDATE")? { policy.max_known_map_gain_checks_per_candidate = v; }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_KNOWN_MAP_VISIBILITY_CHECKS")? { policy.max_known_map_visibility_checks = v; }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_KEYPOSES")? { policy.max_keyposes = v; }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_KEYPOSE_EDGES")? { policy.max_keypose_edges = v; }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_KEYPOSE_NEIGHBOR_LINKS")? { policy.max_keypose_neighbor_links = v; }
    if let Some(v) = env_usize("LINGTU_EXPLORE_MAX_ROUTE_TARGETS")? { policy.max_route_targets = v; }
    let km_los = get_env("LINGTU_EXPLORE_KNOWN_MAP_REQUIRE_LINE_OF_SIGHT");
    if !km_los.is_empty() {
        policy.known_map_require_line_of_sight = u8::from(parse_bool(&km_los)?);
    }
    let rh_env = get_env("LINGTU_EXPLORE_RETURN_HOME");
    if !rh_env.is_empty() {
        policy.return_home_when_done = u8::from(parse_bool(&rh_env)?);
    }
    if let Some(v) = env_u8("LINGTU_EXPLORE_SURFACE_RISK_LIMIT")? { policy.surface_risk_limit = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_SURFACE_MAX_STEP_M")? { policy.surface_max_step_m = v; }
    let sff_env = get_env("LINGTU_EXPLORE_SAME_FLOOR_FIRST");
    if !sff_env.is_empty() {
        policy.same_floor_first = u8::from(parse_bool(&sff_env)?);
    }
    Ok(())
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
        replan_period_s: 1.5,
        status_period_s: 1.0,
        control_max_age_s: 10.0,
        command_timeout_ms: 5000,
        directed_target_max_ttl_s: 300.0,
        segment_max_distance_m: 12.0,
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
    cfg.input_gate.max_grid_cells = cfg.policy.max_grid_cells;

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
    if let Some(v) = env_f64("LINGTU_EXPLORE_REPLAN_PERIOD_S")? { cfg.replan_period_s = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_STATUS_PERIOD_S")? { cfg.status_period_s = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_CONTROL_MAX_AGE_S")? { cfg.control_max_age_s = v; }
    if let Some(v) = env_u64("LINGTU_EXPLORE_COMMAND_TIMEOUT_MS")? { cfg.command_timeout_ms = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_DIRECTED_TARGET_MAX_TTL_S")? { cfg.directed_target_max_ttl_s = v; }
    if let Some(v) = env_f64("LINGTU_NAV_SEGMENT_MAX_DISTANCE_M")? { cfg.segment_max_distance_m = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_ODOM_MAX_AGE_S")? { cfg.input_gate.odometry_max_age_s = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_SNAPSHOT_MAX_AGE_S")? { cfg.input_gate.snapshot_max_age_s = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_TF_MAX_AGE_S")? { cfg.input_gate.transform_max_age_s = v; }
    if let Some(v) = env_f64("LINGTU_EXPLORE_FUTURE_TOLERANCE_S")? { cfg.input_gate.future_tolerance_s = v; }
    apply_policy_env(&mut cfg.policy, &mut cfg.input_gate, env_str)?;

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
            "--replan-period" => cfg.replan_period_s = next(&mut i)?.parse().map_err(|_| "invalid --replan-period")?,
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
            "--sensor-horizontal-fov-rad" => cfg.policy.sensor_horizontal_fov_rad = next(&mut i)?.parse().map_err(|_| "invalid --sensor-horizontal-fov-rad")?,
            "--sensor-yaw-offset-rad" => cfg.policy.sensor_yaw_offset_rad = next(&mut i)?.parse().map_err(|_| "invalid --sensor-yaw-offset-rad")?,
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
            "--max-known-map-candidate-samples" => cfg.policy.max_known_map_candidate_samples = next(&mut i)?.parse().map_err(|_| "invalid --max-known-map-candidate-samples")?,
            "--max-known-map-gain-checks-per-candidate" => cfg.policy.max_known_map_gain_checks_per_candidate = next(&mut i)?.parse().map_err(|_| "invalid --max-known-map-gain-checks-per-candidate")?,
            "--max-known-map-visibility-checks" => cfg.policy.max_known_map_visibility_checks = next(&mut i)?.parse().map_err(|_| "invalid --max-known-map-visibility-checks")?,
            "--max-keyposes" => cfg.policy.max_keyposes = next(&mut i)?.parse().map_err(|_| "invalid --max-keyposes")?,
            "--max-keypose-edges" => cfg.policy.max_keypose_edges = next(&mut i)?.parse().map_err(|_| "invalid --max-keypose-edges")?,
            "--max-keypose-neighbor-links" => cfg.policy.max_keypose_neighbor_links = next(&mut i)?.parse().map_err(|_| "invalid --max-keypose-neighbor-links")?,
            "--max-route-targets" => cfg.policy.max_route_targets = next(&mut i)?.parse().map_err(|_| "invalid --max-route-targets")?,
            "--known-map-require-line-of-sight" => cfg.policy.known_map_require_line_of_sight = u8::from(parse_bool(&next(&mut i)?)?),
            "--return-home" => cfg.policy.return_home_when_done = u8::from(parse_bool(&next(&mut i)?)?),
            "--same-floor-first" => cfg.policy.same_floor_first = u8::from(parse_bool(&next(&mut i)?)?),
            "--surface-risk-limit" => cfg.policy.surface_risk_limit = next(&mut i)?.parse().map_err(|_| "invalid --surface-risk-limit")?,
            "--surface-max-step-m" => cfg.policy.surface_max_step_m = next(&mut i)?.parse().map_err(|_| "invalid --surface-max-step-m")?,
            "--segment-max-distance" => cfg.segment_max_distance_m = next(&mut i)?.parse().map_err(|_| "invalid --segment-max-distance")?,
            other => return Err(format!("unknown argument: {other}")),
        }
        i += 1;
    }

    if cfg.product_session_id.is_empty() {
        cfg.product_session_id = "persistent".into();
    }
    if cfg.tick_hz <= 0.0 || cfg.command_retry_s <= 0.0 || cfg.arrival_tolerance_m <= 0.0
        || cfg.goal_timeout_s <= 0.0 || !cfg.replan_period_s.is_finite() || cfg.replan_period_s < 0.0
        || cfg.status_period_s <= 0.0
        || !cfg.segment_max_distance_m.is_finite()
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
    rolling_replans: u64,
}

fn is_estop_reason(reason: &str) -> bool {
    matches!(
        reason.trim().to_ascii_lowercase().as_str(),
        "estop" | "estop_active" | "estop_latched"
    )
}

fn pose3d(p: LtExplorePose2D, z: f64) -> LtExplorePose3D {
    LtExplorePose3D {
        x: p.x,
        y: p.y,
        z,
        yaw: p.yaw,
    }
}

fn is_permanent_segment_failure(reason: &str) -> bool {
    reason.contains("target_not_traversable")
        || reason.contains("unreachable")
        || reason.contains("geofence")
        || reason.contains("outside")
}

fn is_over_length_segment_failure(reason: &str) -> bool {
    reason.contains("exceeds_max_distance")
        || reason.contains("distance_exceeds_max")
        || reason.contains("exceeds_max_waypoints")
}

// Only blacklist `far_target` immediately when the failed segment target is within
// `novelty_radius_m` of `far_target`; otherwise require >= 3 relocation failures toward `far`
// so a single intermediate hop failure never abandons a distant building wing.
fn record_far_failure(
    failed_far: &mut Vec<(LtExplorePose3D, u8)>,
    failed_blacklisted: &mut Vec<LtExplorePose3D>,
    target: LtExplorePose3D,
    far_target: Option<LtExplorePose3D>,
    novelty_radius_m: f64,
    target_blacklisted: bool,
) -> bool {
    let Some(far) = far_target else {
        return false;
    };
    let dist_xy = (far.x - target.x).hypot(far.y - target.y);
    let dist_z = (far.z - target.z).abs();
    if dist_xy <= 0.25 && dist_z <= 0.25 {
        return false;
    }
    if dist_xy.hypot(dist_z) <= novelty_radius_m.max(0.0) {
        if target_blacklisted {
            failed_blacklisted.push(far);
            return true;
        }
        return false;
    }
    if let Some(pos) = failed_far.iter().position(|(p, _)| {
        (p.x - far.x).hypot(p.y - far.y) <= 0.8 && (p.z - far.z).abs() <= 0.5
    }) {
        failed_far[pos].1 = failed_far[pos].1.saturating_add(1);
        if failed_far[pos].1 >= 3 {
            failed_far.remove(pos);
            failed_blacklisted.push(far);
            return true;
        }
        return false;
    }
    if failed_far.len() >= 64 {
        failed_far.remove(0);
    }
    failed_far.push((far, 1));
    false
}

// Permanent failures blacklist immediately; transient runtime blocks/no_path/over-length
// require 3 strikes near the same 3D target so a single turn-in stall at a stair entry does
// not abandon an upper floor. Distant `far_target` requires proximity (<= novelty_radius_m)
// or >= 3 relocation failures toward that `far_target`.
fn record_segment_failure(
    failed_targets: &mut Vec<(LtExplorePose3D, u8)>,
    failed_far: &mut Vec<(LtExplorePose3D, u8)>,
    failed_blacklisted: &mut Vec<LtExplorePose3D>,
    target: LtExplorePose3D,
    far_target: Option<LtExplorePose3D>,
    novelty_radius_m: f64,
    reason: &str,
) -> bool {
    if is_permanent_segment_failure(reason) {
        failed_blacklisted.push(target);
        record_far_failure(
            failed_far,
            failed_blacklisted,
            target,
            far_target,
            novelty_radius_m,
            true,
        );
        return true;
    }
    if !(reason.contains("blocked")
        || reason.contains("blockage")
        || reason.contains("no_path")
        || reason.contains("retries_exhausted")
        || is_over_length_segment_failure(reason))
    {
        return false;
    }
    let mut target_blacklisted = false;
    if let Some(pos) = failed_targets.iter().position(|(p, _)| {
        (p.x - target.x).hypot(p.y - target.y) <= 0.8 && (p.z - target.z).abs() <= 0.5
    }) {
        failed_targets[pos].1 = failed_targets[pos].1.saturating_add(1);
        if failed_targets[pos].1 >= 3 {
            failed_targets.remove(pos);
            failed_blacklisted.push(target);
            target_blacklisted = true;
        }
    } else {
        if failed_targets.len() >= 64 {
            failed_targets.remove(0);
        }
        failed_targets.push((target, 1));
    }
    let far_blacklisted = record_far_failure(
        failed_far,
        failed_blacklisted,
        target,
        far_target,
        novelty_radius_m,
        target_blacklisted,
    );
    target_blacklisted || far_blacklisted
}

fn handle_segment_failure(
    policy: &mut TarePolicy,
    failed_targets: &mut Vec<(LtExplorePose3D, u8)>,
    failed_far: &mut Vec<(LtExplorePose3D, u8)>,
    failed_blacklisted: &mut Vec<LtExplorePose3D>,
    seg: &PendingSegment,
    novelty_radius_m: f64,
    reason: &str,
) -> bool {
    let target = pose3d(seg.target, seg.target_z);
    let blacklisted = record_segment_failure(
        failed_targets,
        failed_far,
        failed_blacklisted,
        target,
        seg.far_target,
        novelty_radius_m,
        reason,
    );
    if !blacklisted {
        policy.remove_selected_goal(seg.selected_target);
        if is_over_length_segment_failure(reason) {
            policy.shrink_segment_budget();
        }
    } else if failed_blacklisted.len() > 4096 {
        failed_blacklisted.drain(0..2048);
    }
    blacklisted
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
    grid: &OwnedGrid2D,
    surfaces: &[SurfaceNode3D],
    robot: LtExplorePose2D,
    robot_z: f64,
    target: LtExplorePose2D,
    target_z: f64,
    max_dist_m: f64,
    surface_risk_limit: u8,
) -> (LtExplorePose2D, f64) {
    let dx = target.x - robot.x;
    let dy = target.y - robot.y;
    let dz = if surfaces.is_empty() { 0.0 } else { target_z - robot_z };
    let dist = dx.hypot(dy).hypot(dz);
    if !dist.is_finite() || dist <= max_dist_m || max_dist_m <= 0.0 {
        return (target, target_z);
    }
    let view = grid.view();
    if !surfaces.is_empty() {
        let frac = max_dist_m / dist;
        let aim_x = robot.x + dx * frac;
        let aim_y = robot.y + dy * frac;
        let aim_z = robot_z + dz * frac;
        let min_step = 0.5_f64.min(max_dist_m * 0.5);
        let mut best: Option<(f64, LtExplorePose2D, f64)> = None;
        for n in surfaces {
            if n.terrain_cost > surface_risk_limit || !n.z_m.is_finite() {
                continue;
            }
            let (wx, wy) = cell_to_world(&view, n.row, n.col);
            let wz = f64::from(n.z_m);
            let d_rob = (wx - robot.x).hypot(wy - robot.y).hypot(wz - robot_z);
            if d_rob > max_dist_m || d_rob < min_step {
                continue;
            }
            let d_aim = (wx - aim_x).hypot(wy - aim_y).hypot(wz - aim_z);
            if best.is_none_or(|b| d_aim < b.0) {
                best = Some((
                    d_aim,
                    LtExplorePose2D {
                        x: wx,
                        y: wy,
                        yaw: (target.y - wy).atan2(target.x - wx),
                    },
                    wz,
                ));
            }
        }
        if let Some((_, p, z)) = best {
            return (p, z);
        }
    }
    let step = view.resolution.min(max_dist_m * 0.5).max(0.05);
    let mut d = max_dist_m;
    while d >= step {
        let frac = d / dist;
        let cx = robot.x + dx * frac;
        let cy = robot.y + dy * frac;
        if let Some(cell) = world_to_cell(&view, cx, cy) {
            if view.at(cell.row, cell.col) == CELL_FREE {
                return (
                    LtExplorePose2D {
                        x: cx,
                        y: cy,
                        yaw: dy.atan2(dx),
                    },
                    robot_z + dz * frac,
                );
            }
        }
        d -= step;
    }
    let frac = (max_dist_m * (1.0 - 1e-9) / dist).clamp(0.0, 1.0);
    (
        LtExplorePose2D {
            x: robot.x + dx * frac,
            y: robot.y + dy * frac,
            yaw: dy.atan2(dx),
        },
        robot_z + dz * frac,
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
    failed_far: &mut Vec<(LtExplorePose3D, u8)>,
    failed_blacklisted: &mut Vec<LtExplorePose3D>,
    novelty_radius_m: f64,
    counters: &mut Counters,
    consecutive_segment_timeouts: &mut u32,
    lifecycle: &mut RunLifecycle,
    outbox: &mut RunEventOutbox,
    control: &mut ExploreControl,
    cmd_s: f64,
    now_s: f64,
) -> Option<&'static str> {
    if seg.phase != SegmentPhase::CancelRequested {
        let is_exec_timeout = seg.phase == SegmentPhase::Executing;
        if is_exec_timeout {
            // Execution timeout abandons only this frontier segment so exploration
            // advances after navd confirms cancel, matching Route::Map goal timeouts.
            if snapshot_id.is_some_and(|id| same_map_epoch(&seg.map, id)) {
                let target = pose3d(seg.target, seg.target_z);
                failed_blacklisted.push(target);
                record_far_failure(
                    failed_far,
                    failed_blacklisted,
                    target,
                    seg.far_target,
                    novelty_radius_m,
                    true,
                );
                if failed_blacklisted.len() > 4096 {
                    failed_blacklisted.drain(0..2048);
                }
            }
            counters.goals_timed_out += 1;
            seg.phase = SegmentPhase::CancelRequested;
            seg.phase_started_s = cmd_s;
            seg.deadline_reported = false;
            seg.cancel_acked = false;
            return Some("exploration_segment_execution_timeout");
        }
        // Retry once on a transient execute-ACK timeout before aborting a long run.
        *consecutive_segment_timeouts = consecutive_segment_timeouts.saturating_add(1);
        if *consecutive_segment_timeouts < 2 {
            seg.phase_started_s = cmd_s;
            seg.deadline_reported = false;
            return Some("exploration_segment_execute_ack_retry");
        }
        let reason = "exploration_segment_execute_ack_timeout";
        if lifecycle.active() && !lifecycle.stop_confirmation_pending() {
            let _ = lifecycle.fail(outbox, now_s, reason, true);
        }
        control.complete();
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
    failed_blacklisted: &mut Vec<LtExplorePose3D>,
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
        failed_blacklisted.push(pose3d(rej.target, 0.0));
        if failed_blacklisted.len() > 4096 {
            failed_blacklisted.drain(0..2048);
        }
        *last_rejected_goal = None;
        *last_decision = ExploreDecision::default();
    } else {
        *last_rejected_goal = Some((rej.target, retries));
        *queued = Some(rej);
    }
    *next_goal_dispatch_s = mono_s + command_retry_s;
}

fn target_has_nearby_unknown(grid: &OwnedGrid2D, target: LtExplorePose2D, radius_m: f64) -> bool {
    let view = grid.view();
    let Some(center) = world_to_cell(&view, target.x, target.y) else {
        return false;
    };
    let r_cells = (radius_m / view.resolution).ceil().max(1.0) as i32;
    let r_sq = radius_m * radius_m;
    let r0 = (center.row - r_cells).max(0);
    let r1 = (center.row + r_cells).min(view.height - 1);
    let c0 = (center.col - r_cells).max(0);
    let c1 = (center.col + r_cells).min(view.width - 1);
    for row in r0..=r1 {
        for col in c0..=c1 {
            if view.at(row, col) != CELL_UNKNOWN {
                continue;
            }
            let (wx, wy) = cell_to_world(&view, row, col);
            let dx = wx - target.x;
            let dy = wy - target.y;
            if dx * dx + dy * dy <= r_sq {
                return true;
            }
        }
    }
    false
}

// Trigger receding-horizon rolling handoff only when approaching the current target
// or when the frontier around it has already been mapped, avoiding mid-corridor thrashing.
fn should_replan_live_segment(
    grid: &OwnedGrid2D,
    surfaces: &[lingtu_explore_core_rs::SurfaceNode3D],
    robot_pose: LtExplorePose2D,
    robot_z: f64,
    seg_target: LtExplorePose2D,
    seg_target_z: f64,
    arrival_tolerance_m: f64,
    sensor_range_m: f64,
    surface_risk_limit: u8,
) -> bool {
    let dist_to_target = (seg_target.x - robot_pose.x)
        .hypot(seg_target.y - robot_pose.y)
        .hypot(seg_target_z - robot_z);
    let pre_arrival_m = (arrival_tolerance_m * 2.5).max(1.5);
    if dist_to_target <= pre_arrival_m {
        return true;
    }
    let check_r = (sensor_range_m * 0.6).max(1.0);
    if !surfaces.is_empty() {
        let r_sq = check_r * check_r;
        let has_3d_fr = surfaces.iter().any(|n| {
            if n.terrain_cost > surface_risk_limit
                || (n.flags & lingtu_explore_core_rs::SURFACE_FLAG_FRONTIER) == 0
            {
                return false;
            }
            if (f64::from(n.z_m) - seg_target_z).abs() > lingtu_explore_core_rs::SAME_FLOOR_DZ_M {
                return false;
            }
            let wx = grid.origin_x + (n.col as f64 + 0.5) * grid.resolution;
            let wy = grid.origin_y + (n.row as f64 + 0.5) * grid.resolution;
            let dx = wx - seg_target.x;
            let dy = wy - seg_target.y;
            dx * dx + dy * dy <= r_sq
        });
        return !has_3d_fr;
    }
    !target_has_nearby_unknown(grid, seg_target, check_r)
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

    let mut map_odom: Option<RigidTransform> = None;
    let mut map_odom_recv_s = -1.0_f64;
    let mut robot: Option<(LtExplorePose2D, f64)> = None;
    let mut robot_z = 0.0_f64;
    let mut last_rejected_goal: Option<(LtExplorePose2D, u32)> = None;
    let mut snapshot: Option<ExplorationSnapshot> = None;
    let mut snapshot_recv_s = -1.0_f64;
    let mut pending: Option<PendingGoal> = None;
    let mut pending_seg: Option<PendingSegment> = None;
    let mut handoff_seg: Option<PendingSegment> = None;
    let mut alt_cancel_req_id: Option<String> = None;
    let mut seg_barrier: Option<SegmentReplanBarrier> = None;
    let mut queued: Option<QueuedGoal> = None;
    let mut cancel_reason: Option<String> = None;
    let mut visited: Vec<LtExplorePose3D> = Vec::new();
    let mut failed_blacklisted: Vec<LtExplorePose3D> = Vec::new();
    let mut failed_targets: Vec<(LtExplorePose3D, u8)> = Vec::new();
    let mut failed_far: Vec<(LtExplorePose3D, u8)> = Vec::new();
    let mut last_decision = ExploreDecision::default();
    let mut counters = Counters::default();
    let mut last_reason = String::from("waiting_for_start");
    let mut runtime_state: &str;

    let started_mono = Instant::now();
    let req_prefix = format!("explore-{}", (now_unix_s() * 1e6) as u64);
    let mut goal_seq = 0u64;
    let mut seg_seq = 0u64;
    let mut consecutive_segment_timeouts = 0u32;
    let mut last_seg_attempt_s = -1.0_f64;
    let mut last_replan_check_s = -1.0_f64;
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
                if let Some(t) = RigidTransform::from_tf_map_odom(&tf) {
                    map_odom = Some(t);
                    map_odom_recv_s = mono_s;
                }
            }
        }
        while let Ok(Some((odom, _))) = odom_sub.take() {
            counters.odometry_messages += 1;
            let frame = odom.header.frame_id.as_str();
            let parsed = if frame != "map" && frame != "odom" {
                Err("odometry_frame_unsupported")
            } else if let Some(ob) = RigidTransform::from_odometry(&odom) {
                if !(ob.stamp_s.is_finite() && ob.stamp_s > 0.0) {
                    Err("odometry_stale")
                } else if frame == "map" {
                    Ok(ob)
                } else if let Some(mo) = map_odom {
                    if !mo.stamp_s.is_finite()
                        || mo.stamp_s <= 0.0
                        || !stamp_fresh(
                            map_odom_recv_s,
                            mono_s,
                            cfg.input_gate.transform_max_age_s,
                            cfg.input_gate.future_tolerance_s,
                        )
                    {
                        Err("map_odom_transform_stale")
                    } else {
                        Ok(mo.compose(&ob))
                    }
                } else {
                    Err("map_odom_transform_missing")
                }
            } else {
                Err("odometry_pose_invalid")
            };
            match parsed {
                Ok(mb) => {
                    let yaw = (2.0 * (mb.qw * mb.qz + mb.qx * mb.qy))
                        .atan2(1.0 - 2.0 * (mb.qy * mb.qy + mb.qz * mb.qz));
                    robot = Some((
                        LtExplorePose2D {
                            x: mb.tx,
                            y: mb.ty,
                            yaw,
                        },
                        mono_s,
                    ));
                    robot_z = mb.tz;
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
                    failed_blacklisted.clear();
                    failed_targets.clear();
                    failed_far.clear();
                    policy.reset();
                    consecutive_segment_timeouts = 0;
                    directed.reset();
                    last_decision = ExploreDecision::default();
                    if let Some(ref mut seg) = pending_seg {
                        if let Some(h) = handoff_seg.take() {
                            alt_cancel_req_id = Some(h.binding.request_id);
                        }
                        if seg.phase != SegmentPhase::CancelRequested {
                            seg.phase = SegmentPhase::CancelRequested;
                            seg.phase_started_s = cmd_s;
                            seg.cancel_acked = false;
                            send_seg_req(seg, SEGMENT_CMD_CANCEL, "exploration_map_identity_changed");
                            counters.segment_requests += 1;
                            last_seg_attempt_s = cmd_s;
                        }
                    } else {
                        handoff_seg = None;
                        alt_cancel_req_id = None;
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
                if let Some(h) = handoff_seg.take() {
                    if control.active() {
                        policy.remove_selected_goal(h.selected_target);
                    }
                    alt_cancel_req_id = Some(h.binding.request_id);
                }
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
                if control.active() || pending.is_some() || pending_seg.is_some() || handoff_seg.is_some() || lifecycle.stop_confirmation_pending() {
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
                failed_blacklisted.clear();
                failed_targets.clear();
                failed_far.clear();
                policy.reset();
                consecutive_segment_timeouts = 0;
                directed.reset();
                handoff_seg = None;
                alt_cancel_req_id = None;
                seg_barrier = None;
                last_decision = ExploreDecision::default();
                reply(true, "route_configured", &mut counters, &mut last_reason);
                continue;
            }

            let motion_before =
                pending.is_some() || pending_seg.is_some() || handoff_seg.is_some();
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
                failed_blacklisted.clear();
                failed_targets.clear();
                failed_far.clear();
            }
            if outcome.reset_planner {
                policy.reset();
                consecutive_segment_timeouts = 0;
                last_decision = ExploreDecision::default();
            }
            if outcome.request_cancel {
                let reason = if outcome.cancel_reason.is_empty() {
                    "exploration_control_cancel"
                } else {
                    &outcome.cancel_reason
                };
                if pending_seg.is_none() {
                    pending_seg = handoff_seg.take();
                }
                if let Some(ref mut seg) = pending_seg {
                    if let Some(h) = handoff_seg.take() {
                        if control.active() {
                            policy.remove_selected_goal(h.selected_target);
                        }
                        alt_cancel_req_id = Some(h.binding.request_id);
                    }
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
                        visited.push(pose3d(p.target, 0.0));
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
                        failed_blacklisted.push(pose3d(p.target, 0.0));
                        if failed_blacklisted.len() > 4096 {
                            failed_blacklisted.drain(0..2048);
                        }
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
                    let p_target = p.target;
                    goal_lane.finish_goal();
                    if lifecycle.stop_confirmation_pending() {
                        let _ = lifecycle.confirm_motion_stop(&mut outbox, now_s, &format!("navigation_goal_terminal_after_stop:{st_reason}"));
                    }
                    if current_map && control.active() && lifecycle.active() && !is_estop_reason(&st_reason) {
                        policy.remove_selected_goal(pose3d(p_target, 0.0));
                        last_decision = ExploreDecision::default();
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
            if let Some(mut h) = handoff_seg.take() {
                let h_match = ack.kind == SEGMENT_CMD_EXECUTE
                    && ack.request_id == h.binding.request_id
                    && ack.header.frame_id == "map"
                    && ack.session_id == h.binding.session_id
                    && ack.reset_epoch == h.binding.reset_epoch
                    && (ack.generation == 0 || ack.generation >= h.binding.minimum_generation);
                if h_match {
                    if ack.accepted {
                        consecutive_segment_timeouts = 0;
                        let _ = pending_seg.take();
                        h.exec_gen = ack.generation;
                        h.phase_started_s = cmd_s;
                        h.deadline_reported = false;
                        if control.running() {
                            h.phase = SegmentPhase::Executing;
                            pending_seg = Some(h);
                            alt_cancel_req_id = None;
                            policy.reset_segment_budget();
                            counters.rolling_replans += 1;
                            last_reason = format!("live_route_replan_accepted:{}", ack.reason);
                        } else {
                            h.phase = SegmentPhase::CancelRequested;
                            h.cancel_acked = false;
                            send_seg_req(&h, SEGMENT_CMD_CANCEL, "exploration_stopped_during_handoff");
                            counters.segment_requests += 1;
                            last_seg_attempt_s = cmd_s;
                            pending_seg = Some(h);
                            alt_cancel_req_id = None;
                            last_reason = "exploration_handoff_cancelled_after_stop".into();
                        }
                    } else if terminate_on_estop(
                        &ack.reason,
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
                        if snapshot.as_ref().is_some_and(|s| same_map_epoch(&h.map, &s.identity)) {
                            handle_segment_failure(
                                &mut policy,
                                &mut failed_targets,
                                &mut failed_far,
                                &mut failed_blacklisted,
                                &h,
                                cfg.policy.novelty_radius_m,
                                &ack.reason,
                            );
                        }
                        last_reason = format!("live_route_replan_rejected:{}", ack.reason);
                    }
                    continue;
                }
                handoff_seg = Some(h);
            }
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
                            if ack.accepted {
                                consecutive_segment_timeouts = 0;
                            }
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
                alt_cancel_req_id = None;
                if lifecycle.stop_confirmation_pending() {
                    let _ = lifecycle.confirm_motion_stop(&mut outbox, now_s, &format!("exploration_segment_execute_rejected_no_motion:{reason}"));
                }
                if let Some(ref snap) = snapshot {
                    if same_map_epoch(&seg.map, &snap.identity) {
                        if !is_estop_reason(&reason) {
                            handle_segment_failure(
                                &mut policy,
                                &mut failed_targets,
                                &mut failed_far,
                                &mut failed_blacklisted,
                                &seg,
                                cfg.policy.novelty_radius_m,
                                &reason,
                            );
                            last_decision = ExploreDecision::default();
                        }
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
            if let Some(mut h) = handoff_seg.take() {
                if h.binding.matches(
                    &st.request_id,
                    &st.header.frame_id,
                    &st.session_id,
                    st.reset_epoch,
                    st.generation,
                    st.live,
                    h.exec_gen,
                ) {
                    if is_terminal_segment_state(st.state) {
                        if terminate_on_estop(
                            &st.reason,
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
                        } else if snapshot.as_ref().is_some_and(|s| same_map_epoch(&h.map, &s.identity)) {
                            if st.state == SEGMENT_STATE_REACHED {
                                visited.push(pose3d(h.target, h.target_z));
                                if visited.len() > 4096 {
                                    visited.drain(0..2048);
                                }
                                policy.reset_segment_budget();
                            } else if st.state == SEGMENT_STATE_FAILED {
                                handle_segment_failure(
                                    &mut policy,
                                    &mut failed_targets,
                                    &mut failed_far,
                                    &mut failed_blacklisted,
                                    &h,
                                    cfg.policy.novelty_radius_m,
                                    &st.reason,
                                );
                            } else if st.state == SEGMENT_STATE_CANCELLED
                                && control.active()
                                && lifecycle.active()
                            {
                                policy.remove_selected_goal(h.selected_target);
                            }
                        }
                    } else {
                        consecutive_segment_timeouts = 0;
                        let _ = pending_seg.take();
                        h.exec_gen = st.generation;
                        h.phase_started_s = cmd_s;
                        h.deadline_reported = false;
                        if control.running() {
                            h.phase = SegmentPhase::Executing;
                            pending_seg = Some(h);
                            alt_cancel_req_id = None;
                            counters.rolling_replans += 1;
                            last_reason = format!("live_route_replan_status:{}", st.reason);
                        } else {
                            h.phase = SegmentPhase::CancelRequested;
                            h.cancel_acked = false;
                            send_seg_req(&h, SEGMENT_CMD_CANCEL, "exploration_stopped_during_handoff");
                            counters.segment_requests += 1;
                            last_seg_attempt_s = cmd_s;
                            pending_seg = Some(h);
                            alt_cancel_req_id = None;
                            last_reason = "exploration_handoff_cancelled_after_stop".into();
                        }
                    }
                    continue;
                }
                handoff_seg = Some(h);
            }
            let mut finish_term: Option<(u64, i32, String)> = None;
            if let Some(ref mut seg) = pending_seg {
                let alt_cancel_match = seg.phase == SegmentPhase::CancelRequested
                    && is_terminal_segment_state(st.state)
                    && alt_cancel_req_id.as_deref() == Some(st.request_id.as_str());
                if alt_cancel_match {
                    finish_term = Some((st.generation, st.state, st.reason.clone()));
                } else if seg.binding.matches(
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
                        finish_term = Some((st.generation, st.state, st.reason.clone()));
                    } else if seg.phase == SegmentPhase::AwaitingExecuteAck {
                        consecutive_segment_timeouts = 0;
                        seg.phase = SegmentPhase::Executing;
                        seg.phase_started_s = cmd_s;
                        seg.deadline_reported = false;
                        last_reason = format!("exploration_segment_status:{}", st.reason);
                    }
                }
            }
            if let Some((term_gen, term_state, reason)) = finish_term {
                let seg = pending_seg.take().unwrap();
                alt_cancel_req_id = None;
                if lifecycle.stop_confirmation_pending() {
                    let _ = lifecycle.confirm_motion_stop(&mut outbox, now_s, &format!("exploration_segment_terminal_after_stop:{reason}"));
                }
                if let Some(ref snap) = snapshot {
                    if same_map_epoch(&seg.map, &snap.identity) {
                        if term_state == SEGMENT_STATE_REACHED {
                            visited.push(pose3d(seg.target, seg.target_z));
                            policy.reset_segment_budget();
                            counters.goals_reached += 1;
                        } else if term_state == SEGMENT_STATE_FAILED && !is_estop_reason(&reason) {
                            handle_segment_failure(
                                &mut policy,
                                &mut failed_targets,
                                &mut failed_far,
                                &mut failed_blacklisted,
                                &seg,
                                cfg.policy.novelty_radius_m,
                                &reason,
                            );
                            counters.goal_failures += 1;
                            last_decision = ExploreDecision::default();
                        } else if term_state == SEGMENT_STATE_CANCELLED
                            && control.active()
                            && lifecycle.active()
                            && !is_estop_reason(&reason)
                        {
                            policy.remove_selected_goal(seg.selected_target);
                            last_decision = ExploreDecision::default();
                        }
                        if visited.len() > 4096 {
                            visited.drain(0..2048);
                        }
                        if handoff_seg.is_none() {
                            seg_barrier = Some(SegmentReplanBarrier {
                                map: seg.map,
                                terminal_generation: seg.binding.minimum_generation.max(term_gen).max(snap.identity.generation),
                            });
                        }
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
        if let Some(ref h) = handoff_seg {
            if cmd_s - h.phase_started_s >= cmd_timeout_s {
                policy.remove_selected_goal(h.selected_target);
                handoff_seg = None;
                last_reason = "live_route_replan_ack_timeout".into();
            }
        }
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
                    &mut failed_far,
                    &mut failed_blacklisted,
                    cfg.policy.novelty_radius_m,
                    &mut counters,
                    &mut consecutive_segment_timeouts,
                    &mut lifecycle,
                    &mut outbox,
                    &mut control,
                    cmd_s,
                    now_s,
                ) {
                    let cmd_kind = if seg.phase == SegmentPhase::AwaitingExecuteAck {
                        SEGMENT_CMD_EXECUTE
                    } else {
                        SEGMENT_CMD_CANCEL
                    };
                    send_seg_req(seg, cmd_kind, reason);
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
                        &mut failed_blacklisted,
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

        // 7. Run pure-Rust TarePolicy when running & idle, or rolling handoff on Route::Live.
        if control.running()
            && pending.is_none()
            && pending_seg.is_none()
            && handoff_seg.is_none()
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
                    robot_z,
                    surfaces_3d: &snap.surfaces,
                    visited_goals: &visited,
                    failed_goals: &failed_blacklisted,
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
                    let target_z = if !snap.surfaces.is_empty() && last_decision.goal_z.is_finite() {
                        last_decision.goal_z
                    } else {
                        robot_z
                    };
                    if cfg.route.uses_live_segment() {
                        let clamp_limit_m = if policy.has_shrunk_budget() {
                            policy
                                .effective_segment_path_m()
                                .min(segment_clamp_m(cfg.segment_max_distance_m))
                        } else {
                            segment_clamp_m(cfg.segment_max_distance_m)
                        };
                        let (clamped, clamped_z) = clamp_segment_target(
                            &snap.grid,
                            &snap.surfaces,
                            robot_pose,
                            robot_z,
                            target,
                            target_z,
                            clamp_limit_m,
                            cfg.policy.surface_risk_limit,
                        );
                        let selected_target = pose3d(target, target_z);
                        let far_target = last_decision.far_goal.or_else(|| {
                            if (clamped.x - target.x)
                                .hypot(clamped.y - target.y)
                                .hypot(clamped_z - target_z)
                                > 0.35
                            {
                                Some(selected_target)
                            } else {
                                None
                            }
                        });
                        seg_seq += 1;
                        let seg = PendingSegment {
                            target: clamped,
                            target_z: clamped_z,
                            selected_target,
                            far_target,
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
        } else if control.running()
            && cfg.route.uses_live_segment()
            && cfg.replan_period_s > 0.0
            && pending.is_none()
            && handoff_seg.is_none()
            && seg_barrier.is_none()
            && queued.is_none()
            && cancel_reason.is_none()
            && !lifecycle.stop_confirmation_pending()
            && robot_fresh
            && snapshot_route_bound
            && (last_replan_check_s < 0.0 || cmd_s - last_replan_check_s >= cfg.replan_period_s)
        {
            if let Some(ref seg) = pending_seg {
                let snap = snapshot.as_ref().unwrap();
                let (robot_pose, _) = robot.unwrap();
                if seg.phase == SegmentPhase::Executing
                    && (cmd_s - seg.phase_started_s) >= cfg.replan_period_s
                    && snap.identity.generation > last_decision.diagnostics.accepted_generation
                    && should_replan_live_segment(
                        &snap.grid,
                        &snap.surfaces,
                        robot_pose,
                        robot_z,
                        seg.target,
                        seg.target_z,
                        cfg.arrival_tolerance_m,
                        cfg.policy.sensor_range_m,
                        cfg.policy.surface_risk_limit,
                    )
                {
                    last_replan_check_s = cmd_s;
                    counters.plans += 1;
                    let dir_target = directed
                        .current(control.session_id(), &snap.identity, mono_s)
                        .map(|d| DirectedTarget { x: d.x, y: d.y });
                    let input = ExploreInput {
                        exploration_grid: snap.grid.view(),
                        live_observation_grid: None,
                        robot_pose,
                        robot_z,
                        surfaces_3d: &snap.surfaces,
                        visited_goals: &visited,
                        failed_goals: &failed_blacklisted,
                        stamp_s: snap.stamp_s,
                        map_frame: "map",
                        directed_target: dir_target,
                        directed_intent_revision: directed.revision(),
                        map: snap.identity.clone(),
                    };
                    let next_dec = policy.plan(&input, || STOP_REQUESTED.load(Ordering::Relaxed));
                    if next_dec.diagnostics.state_committed {
                        last_decision = next_dec;
                        if last_decision.has_goal {
                            let target = LtExplorePose2D {
                                x: last_decision.goal_x,
                                y: last_decision.goal_y,
                                yaw: last_decision.goal_yaw,
                            };
                            let next_z =
                                if !snap.surfaces.is_empty() && last_decision.goal_z.is_finite() {
                                    last_decision.goal_z
                                } else {
                                    robot_z
                                };
                            let clamp_limit_m = if policy.has_shrunk_budget() {
                                policy
                                    .effective_segment_path_m()
                                    .min(segment_clamp_m(cfg.segment_max_distance_m))
                            } else {
                                segment_clamp_m(cfg.segment_max_distance_m)
                            };
                            let (clamped, clamped_z) = clamp_segment_target(
                                &snap.grid,
                                &snap.surfaces,
                                robot_pose,
                                robot_z,
                                target,
                                next_z,
                                clamp_limit_m,
                                cfg.policy.surface_risk_limit,
                            );
                            let selected_target = pose3d(target, next_z);
                            let shift_m = (clamped.x - seg.target.x)
                                .hypot(clamped.y - seg.target.y)
                                .hypot(clamped_z - seg.target_z);
                            if shift_m >= 1.0 {
                                let far_target = last_decision.far_goal.or_else(|| {
                                    if (clamped.x - target.x)
                                        .hypot(clamped.y - target.y)
                                        .hypot(clamped_z - next_z)
                                        > 0.35
                                    {
                                        Some(selected_target)
                                    } else {
                                        None
                                    }
                                });
                                seg_seq += 1;
                                let next_seg = PendingSegment {
                                    target: clamped,
                                    target_z: clamped_z,
                                    selected_target,
                                    far_target,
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
                                send_seg_req(&next_seg, SEGMENT_CMD_EXECUTE, "live_route_replan");
                                counters.segment_requests += 1;
                                handoff_seg = Some(next_seg);
                                last_reason = "live_route_replan_requested".into();
                            } else {
                                policy.remove_selected_goal(selected_target);
                            }
                        }
                    } else {
                        counters.plan_rejected += 1;
                    }
                }
            }
        }

        if control.running()
            && last_decision.done
            && pending.is_none()
            && pending_seg.is_none()
            && handoff_seg.is_none()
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
                        "rolling_replans": counters.rolling_replans,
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
    if pending.is_some() || pending_seg.is_some() || handoff_seg.is_some() {
        let shut_reason = "exploration_endpoint_stopped";
        let shut_cmd_s = started_mono.elapsed().as_secs_f64();
        if pending_seg.is_none() {
            pending_seg = handoff_seg.take();
        } else if let Some(h) = handoff_seg.take() {
            alt_cancel_req_id = Some(h.binding.request_id);
        }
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
                    let alt_match = alt_cancel_req_id.as_deref() == Some(st.request_id.as_str());
                    if is_terminal_segment_state(st.state)
                        && (alt_match
                            || seg.binding.matches(
                                &st.request_id,
                                &st.header.frame_id,
                                &st.session_id,
                                st.reset_epoch,
                                st.generation,
                                st.live,
                                seg.exec_gen,
                            ))
                    {
                        pending_seg = None;
                        alt_cancel_req_id = None;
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
                "rolling_replans": counters.rolling_replans,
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
            selected_target: LtExplorePose3D { x: 3.0, y: 1.5, z: 0.35, yaw: 0.0 },
            far_target: None,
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
        let mut failed_far = Vec::new();
        let mut counters = Counters::default();
        let mut consecutive_segment_timeouts = 0u32;

        let reason = apply_segment_timeout(
            &mut seg,
            Some(&snap_id),
            &mut failed_far,
            &mut visited,
            1.0,
            &mut counters,
            &mut consecutive_segment_timeouts,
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
        assert_eq!(consecutive_segment_timeouts, 0);
        assert!(control.running(), "execution timeout must not kill live exploration run");
        assert!(lifecycle.active());

        // First transient execute-ACK timeout retries once without aborting the run.
        let mut seg_ack = PendingSegment {
            phase: SegmentPhase::AwaitingExecuteAck,
            ..seg
        };
        let retry_reason = apply_segment_timeout(
            &mut seg_ack,
            Some(&snap_id),
            &mut failed_far,
            &mut visited,
            1.0,
            &mut counters,
            &mut consecutive_segment_timeouts,
            &mut lifecycle,
            &mut outbox,
            &mut control,
            45.0,
            545.0,
        );
        assert_eq!(retry_reason, Some("exploration_segment_execute_ack_retry"));
        assert_eq!(seg_ack.phase, SegmentPhase::AwaitingExecuteAck);
        assert!((seg_ack.phase_started_s - 45.0).abs() < 1e-9);
        assert_eq!(consecutive_segment_timeouts, 1);
        assert!(control.running(), "single transient ACK timeout must retry instead of failing");
        assert!(lifecycle.active());

        // Resetting counter after a successful ACK restores the single-retry budget.
        consecutive_segment_timeouts = 0;
        let retry_again = apply_segment_timeout(
            &mut seg_ack,
            Some(&snap_id),
            &mut failed_far,
            &mut visited,
            1.0,
            &mut counters,
            &mut consecutive_segment_timeouts,
            &mut lifecycle,
            &mut outbox,
            &mut control,
            55.0,
            555.0,
        );
        assert_eq!(retry_again, Some("exploration_segment_execute_ack_retry"));
        assert_eq!(consecutive_segment_timeouts, 1);
        assert!(control.running());

        // Second consecutive execute-ACK timeout fails the run cleanly.
        let ack_reason = apply_segment_timeout(
            &mut seg_ack,
            Some(&snap_id),
            &mut failed_far,
            &mut visited,
            1.0,
            &mut counters,
            &mut consecutive_segment_timeouts,
            &mut lifecycle,
            &mut outbox,
            &mut control,
            65.0,
            565.0,
        );
        assert_eq!(ack_reason, Some("exploration_segment_execute_ack_timeout"));
        assert_eq!(seg_ack.phase, SegmentPhase::CancelRequested);
        assert_eq!(consecutive_segment_timeouts, 2);
        assert!(!control.running());
    }

    // Rolling replan stays quiet mid-corridor while target frontier is active,
    // and triggers once the target area is mapped or the robot enters pre-arrival range.
    #[test]
    fn rolling_replan_trigger_rules() {
        use lingtu_explore_core_rs::CELL_FREE;
        let w = 30;
        let h = 20;
        let mut cells = vec![CELL_FREE; (w * h) as usize];
        for r in 0..h {
            cells[(r * w + 16) as usize] = CELL_UNKNOWN;
        }
        let grid = OwnedGrid2D {
            width: w,
            height: h,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells,
        };
        let target = LtExplorePose2D { x: 15.5, y: 10.5, yaw: 0.0 };
        // Far away with active unknown right next to target -> do not thrash.
        assert!(!should_replan_live_segment(
            &grid,
            &[],
            LtExplorePose2D { x: 2.5, y: 10.5, yaw: 0.0 },
            0.0,
            target,
            0.0,
            0.6,
            5.0,
            68,
        ));
        // Approaching within pre-arrival radius -> smooth rolling handoff.
        assert!(should_replan_live_segment(
            &grid,
            &[],
            LtExplorePose2D { x: 14.3, y: 10.5, yaw: 0.0 },
            0.0,
            target,
            0.0,
            0.6,
            5.0,
            68,
        ));
        // Frontier around target cleared (unknown pushed far away) -> replan early.
        let mut cleared = grid;
        for r in 0..h {
            cleared.cells[(r * w + 16) as usize] = CELL_FREE;
            cleared.cells[(r * w + 28) as usize] = CELL_UNKNOWN;
        }
        assert!(should_replan_live_segment(
            &cleared,
            &[],
            LtExplorePose2D { x: 2.5, y: 10.5, yaw: 0.0 },
            0.0,
            target,
            0.0,
            0.6,
            5.0,
            68,
        ));
    }

    // Over-length segment failures are transient (never blacklisted), clamp tracks configured
    // segment max distance, and CLI parses the 3D terrain knobs.
    #[test]
    fn segment_clamp_and_cli_knobs() {
        assert!(!is_permanent_segment_failure("segment_distance_exceeds_max"));
        assert!(!is_permanent_segment_failure("segment_blocked"));
        assert!(!is_permanent_segment_failure("no_path"));
        assert!(is_permanent_segment_failure("target_not_traversable"));

        let mut failed_targets = Vec::new();
        let mut failed_far = Vec::new();
        let mut failed_blacklisted = Vec::new();
        let stair_t = LtExplorePose3D { x: 3.3, y: 5.1, z: 1.05, yaw: 0.0 };
        assert!(!record_segment_failure(&mut failed_targets, &mut failed_far, &mut failed_blacklisted, stair_t, None, 1.0, "segment_blocked"));
        assert!(!record_segment_failure(&mut failed_targets, &mut failed_far, &mut failed_blacklisted, stair_t, None, 1.0, "segment_no_path"));
        assert!(failed_blacklisted.is_empty());
        assert!(record_segment_failure(&mut failed_targets, &mut failed_far, &mut failed_blacklisted, stair_t, None, 1.0, "segment_blocked"));
        assert_eq!(failed_blacklisted.len(), 1);
        let perm_t = LtExplorePose3D { x: 6.0, y: 1.0, z: 0.0, yaw: 0.0 };
        assert!(record_segment_failure(&mut failed_targets, &mut failed_far, &mut failed_blacklisted, perm_t, None, 1.0, "target_not_traversable"));
        assert_eq!(failed_blacklisted.len(), 2);

        assert!((segment_clamp_m(12.0) - 11.5).abs() < 1e-9);
        assert!((segment_clamp_m(6.0) - 5.5).abs() < 1e-9);
        assert!((segment_clamp_m(1.5) - 1.275).abs() < 1e-9);
        assert!((segment_clamp_m(1.0) - 0.85).abs() < 1e-9);
        assert!((segment_clamp_m(0.5) - 0.425).abs() < 1e-9);
        assert!((segment_clamp_m(0.25) - 0.2125).abs() < 1e-9);
        assert!((segment_clamp_m(25.0) - 24.5).abs() < 1e-9);
        assert!((segment_clamp_m(50.0) - 49.5).abs() < 1e-9);

        let grid = OwnedGrid2D {
            width: 30,
            height: 10,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: vec![CELL_FREE; 300],
        };
        let (clamped, _) = clamp_segment_target(
            &grid,
            &[],
            LtExplorePose2D { x: 1.0, y: 5.0, yaw: 0.0 },
            0.0,
            LtExplorePose2D { x: 25.0, y: 5.0, yaw: 0.0 },
            0.0,
            segment_clamp_m(6.0),
            68,
        );
        let d = (clamped.x - 1.0).hypot(clamped.y - 5.0);
        assert!(d <= 5.5 + 1e-6 && d >= 4.5, "expected clamp near 5.5 m, got {d}");

        let (clamped_sm, _) = clamp_segment_target(
            &grid,
            &[],
            LtExplorePose2D { x: 1.0, y: 5.0, yaw: 0.0 },
            0.0,
            LtExplorePose2D { x: 10.0, y: 5.0, yaw: 0.0 },
            0.0,
            segment_clamp_m(0.8),
            68,
        );
        let d_sm = (clamped_sm.x - 1.0).hypot(clamped_sm.y - 5.0);
        assert!(d_sm <= 0.8 + 1e-6 && d_sm >= 0.3, "small budget must clamp <= 0.8 m, got {d_sm}");

        let args: Vec<String> = [
            "--same-floor-first",
            "0",
            "--surface-risk-limit",
            "82",
            "--surface-max-step-m",
            "0.36",
            "--segment-max-distance",
            "8.0",
        ]
        .into_iter()
        .map(String::from)
        .collect();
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
        let mut cfg = LtExploreTareConfig::default();
        cfg.segment_max_distance_m = 8.0;
        let mut policy = TarePolicy::new(cfg).unwrap();
        let base_budget = policy.effective_segment_path_m();
        assert!((base_budget - 6.0).abs() < 1e-9);

        let mid = LtExplorePose2D { x: 4.0, y: 1.5, yaw: 0.0 };
        let far = LtExplorePose3D { x: 1.25, y: 2.75, z: 2.4, yaw: 0.0 };
        let seg = PendingSegment {
            target: mid,
            target_z: 1.2,
            selected_target: pose3d(mid, 1.2),
            far_target: Some(far),
            map: ExploreMapIdentity::default(),
            binding: SegmentBinding {
                request_id: "seg-sb".into(),
                session_id: "sess".into(),
                reset_epoch: 1,
                minimum_generation: 1,
            },
            phase: SegmentPhase::Executing,
            exec_gen: 1,
            phase_started_s: 1.0,
            deadline_reported: false,
            cancel_acked: false,
        };
        let mut failed_targets = Vec::new();
        let mut failed_far = Vec::new();
        let mut failed_blacklisted = Vec::new();

        // Strike 1 over-length shrinks budget and does not blacklist yet.
        assert!(!handle_segment_failure(
            &mut policy,
            &mut failed_targets,
            &mut failed_far,
            &mut failed_blacklisted,
            &seg,
            1.0,
            "segment_exceeds_max_distance",
        ));
        assert!(failed_blacklisted.is_empty());
        assert!(policy.has_shrunk_budget());
        assert!(policy.effective_segment_path_m() < base_budget);

        // Strike 2 blocked still retries.
        assert!(!handle_segment_failure(
            &mut policy,
            &mut failed_targets,
            &mut failed_far,
            &mut failed_blacklisted,
            &seg,
            1.0,
            "segment_blocked",
        ));
        assert!(failed_blacklisted.is_empty());

        // Strike 3 blacklists BOTH intermediate node and original far target!
        assert!(handle_segment_failure(
            &mut policy,
            &mut failed_targets,
            &mut failed_far,
            &mut failed_blacklisted,
            &seg,
            1.0,
            "segment_blocked",
        ));
        assert_eq!(failed_blacklisted.len(), 2);
        assert!((failed_blacklisted[0].x - 4.0).abs() < 1e-9);
        assert!((failed_blacklisted[1].z - 2.4).abs() < 1e-9);
    }

    // Distant far_target survives 1-2 intermediate permanent failures and blacklists on strike 3;
    // a failure within novelty_radius_m blacklists far_target immediately; clamp never exceeds max.
    #[test]
    fn far_target_and_clamp_fallback() {
        let mut failed_targets = Vec::new();
        let mut failed_far = Vec::new();
        let mut blacklisted = Vec::new();
        let far = LtExplorePose3D { x: 80.0, y: 0.0, z: 0.0, yaw: 0.0 };
        let mid1 = LtExplorePose3D { x: 8.0, y: 0.0, z: 0.0, yaw: 0.0 };
        let mid2 = LtExplorePose3D { x: 10.0, y: 0.0, z: 0.0, yaw: 0.0 };
        let mid3 = LtExplorePose3D { x: 12.0, y: 0.0, z: 0.0, yaw: 0.0 };

        assert!(record_segment_failure(
            &mut failed_targets,
            &mut failed_far,
            &mut blacklisted,
            mid1,
            Some(far),
            1.0,
            "target_not_traversable",
        ));
        assert_eq!(blacklisted.len(), 1, "strike 1 must blacklist only intermediate hop");
        assert!((blacklisted[0].x - 8.0).abs() < 1e-9);

        assert!(record_segment_failure(
            &mut failed_targets,
            &mut failed_far,
            &mut blacklisted,
            mid2,
            Some(far),
            1.0,
            "target_not_traversable",
        ));
        assert_eq!(blacklisted.len(), 2, "strike 2 must not blacklist distant far_target yet");

        assert!(record_segment_failure(
            &mut failed_targets,
            &mut failed_far,
            &mut blacklisted,
            mid3,
            Some(far),
            1.0,
            "target_not_traversable",
        ));
        assert_eq!(blacklisted.len(), 4, "strike 3 toward far_target blacklists far_target too");
        assert!((blacklisted[3].x - 80.0).abs() < 1e-9);

        // Near failure (within novelty_radius_m = 1.0) blacklists far_target on 1st permanent hit.
        let near_far = LtExplorePose3D { x: 50.0, y: 0.0, z: 0.0, yaw: 0.0 };
        let near_hop = LtExplorePose3D { x: 49.4, y: 0.0, z: 0.0, yaw: 0.0 };
        let before = blacklisted.len();
        assert!(record_segment_failure(
            &mut failed_targets,
            &mut failed_far,
            &mut blacklisted,
            near_hop,
            Some(near_far),
            1.0,
            "target_not_traversable",
        ));
        assert_eq!(blacklisted.len(), before + 2);

        // Even with an all-occupied 2D grid and no surfaces, clamp_segment_target stays <= max_dist.
        let blocked_grid = OwnedGrid2D {
            width: 10,
            height: 10,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: vec![100i8; 100],
        };
        let (clamped, _) = clamp_segment_target(
            &blocked_grid,
            &[],
            LtExplorePose2D { x: 1.0, y: 1.0, yaw: 0.0 },
            0.0,
            LtExplorePose2D { x: 50.0, y: 1.0, yaw: 0.0 },
            0.0,
            6.0,
            68,
        );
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
            vars.iter()
                .find(|(k, _)| *k == name)
                .map(|(_, v)| (*v).to_owned())
                .unwrap_or_default()
        })
        .unwrap();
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
            "--sensor-horizontal-fov-rad",
            "1.57",
            "--sensor-yaw-offset-rad",
            "-0.5",
            "--max-known-map-candidate-samples",
            "32",
            "--max-known-map-gain-checks-per-candidate",
            "256",
            "--max-known-map-visibility-checks",
            "2048",
            "--known-map-require-line-of-sight",
            "false",
        ]
        .into_iter()
        .map(String::from)
        .collect();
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
            let mut failed_targets = Vec::new();
            let mut failed_far = Vec::new();
            let mut blacklisted = Vec::new();
            let tgt = LtExplorePose3D { x: 4.0, y: 0.0, z: 0.0, yaw: 0.0 };
            assert!(!record_segment_failure(
                &mut failed_targets, &mut failed_far, &mut blacklisted, tgt, None, 1.0, reason,
            ));
            assert!(!record_segment_failure(
                &mut failed_targets, &mut failed_far, &mut blacklisted, tgt, None, 1.0, reason,
            ));
            assert!(record_segment_failure(
                &mut failed_targets, &mut failed_far, &mut blacklisted, tgt, None, 1.0, reason,
            ));
            assert_eq!(blacklisted.len(), 1, "reason={reason} must blacklist on strike 3");
        }
    }
}
