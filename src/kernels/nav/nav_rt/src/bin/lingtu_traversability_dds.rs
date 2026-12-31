//! Pure-Rust `lingtu_traversability_dds` daemon running the unified 3D
//! `RollingExplorationMap` (`RollingOccupancyGrid` + multi-level 3D surfaces)
//! over `lingtu_zenoh_bus` to publish `/nav/traversability`,
//! `/nav/exploration_grid`, `/nav/exploration_snapshot`, and
//! `/nav/exploration_execution_snapshot`.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_nav_rt::navd::is_tf_jump_at_body;
use lingtu_nav_rt::transform::{RigidTransform, TransformBuffer};
use lingtu_nav_rt::traversability::{
    cloud_to_map_xyz, encode_trinary_exploration, make_header, to_map_meta, to_occupancy_msg,
    RollingExplorationMap,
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

#[derive(Clone)]
struct CliConfig {
    domain_id: i32,
    publish_hz: f64,
    tick_hz: f64,
    tf_max_age_s: f64,
    cloud_pose_max_gap_s: f64,
    resolution: f64,
    radius: f64,
    z_max: f64,
    obstacle_min_z: f64,
    support_height_m: f64,
    max_points: usize,
    self_filter_length_m: f64,
    self_filter_width_m: f64,
    self_filter_padding_m: f64,
    terrain_soft_height_m: f64,
    terrain_hard_height_m: f64,
    terrain_soft_slope_deg: f64,
    terrain_hard_slope_deg: f64,
    sensor_offset: [f64; 3],
    exploration_inflation_radius_m: f32,
    raycast_threads: usize,
    product: String,
    product_session_id: String,
    status_file: Option<PathBuf>,
    stop_file: Option<PathBuf>,
}

fn parse_args(args: &[String]) -> Result<Option<CliConfig>, String> {
    let mut cfg = CliConfig {
        domain_id: env_str("LINGTU_DDS_DOMAIN_ID")
            .parse::<i32>()
            .or_else(|_| env_str("LINGTU_DDS_DOMAIN").parse::<i32>())
            .or_else(|_| env_str("CYCLONEDDS_DOMAIN_ID").parse::<i32>())
            .unwrap_or(0),
        publish_hz: 10.0,
        tick_hz: 40.0,
        tf_max_age_s: 1.0,
        cloud_pose_max_gap_s: 0.25,
        resolution: 0.20,
        radius: 6.0,
        z_max: 1.8,
        obstacle_min_z: 0.10,
        support_height_m: env_str("LINGTU_NAV_SUPPORT_HEIGHT_M")
            .parse::<f64>()
            .or_else(|_| env_str("LINGTU_NAV_OCTO_SUPPORT_HEIGHT_M").parse::<f64>())
            .or_else(|_| env_str("LINGTU_TERRAIN_SEMANTICS_SUPPORT_HEIGHT_M").parse::<f64>())
            .ok()
            .filter(|v| v.is_finite() && *v >= 0.0)
            .unwrap_or(0.39),
        max_points: 12_000,
        self_filter_length_m: 0.0,
        self_filter_width_m: 0.0,
        self_filter_padding_m: 0.05,
        terrain_soft_height_m: 0.14,
        terrain_hard_height_m: 0.25,
        terrain_soft_slope_deg: 20.0,
        // 45 deg accommodates real 36-38 deg stairs (whose 0.20 m voxel plane fits read
        // 36-43.5 deg at step nosings) while still hard-blocking >=45 deg cliffs and walls.
        terrain_hard_slope_deg: env_str("LINGTU_TRAVERSABILITY_TERRAIN_HARD_SLOPE_DEG")
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite() && *v > 0.0)
            .unwrap_or(45.0),
        sensor_offset: [0.0, 0.0, 0.0],
        exploration_inflation_radius_m: 0.35,
        raycast_threads: env_str("LINGTU_TRAVERSABILITY_THREADS")
            .parse::<usize>()
            .map(|n| n.clamp(1, 2))
            .unwrap_or(1),
        product: env_str("LINGTU_PRODUCT"),
        product_session_id: {
            let s = env_str("LINGTU_PRODUCT_SESSION_ID");
            if s.is_empty() { "persistent".into() } else { s }
        },
        status_file: {
            let s = env_str("LINGTU_TRAVERSABILITY_STATUS_FILE");
            if !s.is_empty() {
                Some(PathBuf::from(s))
            } else {
                let r = env_str("LINGTU_SESSION_ROOT");
                if r.is_empty() {
                    None
                } else {
                    Some(PathBuf::from(r).join("traversability.status.json"))
                }
            }
        },
        stop_file: {
            let s = env_str("LINGTU_TRAVERSABILITY_STOP_FILE");
            if s.is_empty() { None } else { Some(PathBuf::from(s)) }
        },
    };

    let mut i = 0usize;
    while i < args.len() {
        let a = args[i].as_str();
        let next = |idx: &mut usize| -> Result<String, String> {
            *idx += 1;
            args.get(*idx)
                .cloned()
                .ok_or_else(|| format!("missing value for {a}"))
        };
        match a {
            "-h" | "--help" => {
                println!(
                    "usage: lingtu_traversability_dds [--domain-id N] [--publish-hz HZ] \
                     [--resolution M] [--radius M] [--status-file PATH] [--stop-file PATH]"
                );
                return Ok(None);
            }
            "--domain-id" | "--domain" => cfg.domain_id = next(&mut i)?.parse().map_err(|_| "invalid --domain-id")?,
            "--publish-hz" => cfg.publish_hz = next(&mut i)?.parse().map_err(|_| "invalid --publish-hz")?,
            "--tick-hz" => cfg.tick_hz = next(&mut i)?.parse().map_err(|_| "invalid --tick-hz")?,
            "--tf-max-age-s" => cfg.tf_max_age_s = next(&mut i)?.parse().map_err(|_| "invalid --tf-max-age-s")?,
            "--cloud-pose-max-gap-s" => cfg.cloud_pose_max_gap_s = next(&mut i)?.parse().map_err(|_| "invalid --cloud-pose-max-gap-s")?,
            "--resolution" => cfg.resolution = next(&mut i)?.parse().map_err(|_| "invalid --resolution")?,
            "--radius" => cfg.radius = next(&mut i)?.parse().map_err(|_| "invalid --radius")?,
            "--max-points" => cfg.max_points = next(&mut i)?.parse().map_err(|_| "invalid --max-points")?,
            "--robot-radius" => cfg.exploration_inflation_radius_m = next(&mut i)?.parse().map_err(|_| "invalid --robot-radius")?,
            "--self-filter-length-m" => cfg.self_filter_length_m = next(&mut i)?.parse().map_err(|_| "invalid --self-filter-length-m")?,
            "--self-filter-width-m" => cfg.self_filter_width_m = next(&mut i)?.parse().map_err(|_| "invalid --self-filter-width-m")?,
            "--self-filter-padding-m" => cfg.self_filter_padding_m = next(&mut i)?.parse().map_err(|_| "invalid --self-filter-padding-m")?,
            "--terrain-soft-height-m" => cfg.terrain_soft_height_m = next(&mut i)?.parse().map_err(|_| "invalid --terrain-soft-height-m")?,
            "--terrain-hard-height-m" => cfg.terrain_hard_height_m = next(&mut i)?.parse().map_err(|_| "invalid --terrain-hard-height-m")?,
            "--terrain-soft-slope-deg" => cfg.terrain_soft_slope_deg = next(&mut i)?.parse().map_err(|_| "invalid --terrain-soft-slope-deg")?,
            "--terrain-hard-slope-deg" => cfg.terrain_hard_slope_deg = next(&mut i)?.parse().map_err(|_| "invalid --terrain-hard-slope-deg")?,
            "--sensor-offset-x-m" => cfg.sensor_offset[0] = next(&mut i)?.parse().map_err(|_| "invalid --sensor-offset-x-m")?,
            "--sensor-offset-y-m" => cfg.sensor_offset[1] = next(&mut i)?.parse().map_err(|_| "invalid --sensor-offset-y-m")?,
            "--sensor-offset-z-m" => cfg.sensor_offset[2] = next(&mut i)?.parse().map_err(|_| "invalid --sensor-offset-z-m")?,
            "--support-height-m" => cfg.support_height_m = next(&mut i)?.parse().map_err(|_| "invalid --support-height-m")?,
            "--raycast-threads" => cfg.raycast_threads = next(&mut i)?.parse().map_err(|_| "invalid --raycast-threads")?,
            "--terrain-no-data-obstacle" => {
                let _ = parse_bool(&next(&mut i)?)?;
            }
            "--status-file" => cfg.status_file = Some(PathBuf::from(next(&mut i)?)),
            "--stop-file" => cfg.stop_file = Some(PathBuf::from(next(&mut i)?)),
            // Accept legacy slow-terrain / dynamic-clear flags gracefully for CLI parity.
            flag if flag.starts_with("--") => {
                let _ = next(&mut i)?;
            }
            other => return Err(format!("unknown argument: {other}")),
        }
        i += 1;
    }

    cfg.publish_hz = cfg.publish_hz.max(0.2);
    cfg.tick_hz = cfg.tick_hz.max(1.0);
    cfg.resolution = cfg.resolution.max(0.05);
    cfg.radius = cfg.radius.max(1.0);
    cfg.raycast_threads = cfg.raycast_threads.clamp(1, 2);
    if !cfg.support_height_m.is_finite() || cfg.support_height_m < 0.0 {
        cfg.support_height_m = 0.39;
    }
    Ok(Some(cfg))
}

fn apply_raycast_thread_cap(threads: usize) {
    // Cap RollingOccupancyGrid's internal worker pool before its OnceLock initializes.
    // Defaulting to 1 runs raycasting inline with zero hybrid-spin workers fighting navd.
    if env_str("LINGTU_MAP_THREADS").is_empty() && env_str("LINGTU_OCC_THREADS").is_empty() {
        env::set_var("LINGTU_OCC_THREADS", threads.clamp(1, 2).to_string());
    }
}

#[allow(clippy::too_many_arguments)]
fn should_process_cloud(
    dynamic_map_identity: bool,
    nav_control_mode: Option<i32>,
    nav_has_static_map: bool,
    explore_active: bool,
    want_trav: bool,
    want_grid: bool,
    want_exp: bool,
    warmup_needed: bool,
) -> bool {
    if want_trav || want_grid {
        return true;
    }
    if !want_exp {
        return false;
    }
    if warmup_needed || !dynamic_map_identity {
        return true;
    }
    match nav_control_mode {
        None => true,
        // Teleop / teleop_avoid / map modes use navd's own 3D LocalObstacleMap directly.
        Some(m) if m != enums::NavigationControlMode::AUTONOMY => false,
        // Static-map nav plans on MLS; stay idle unless explore mode is configured/running.
        Some(_) if nav_has_static_map => explore_active,
        // Mapless autonomy and live explore consume ExplorationExecutionGrid.
        Some(_) => true,
    }
}

fn resolve_dynamic_exp_identity(
    nav_map: Option<&(String, i64)>,
    map_active: Option<&(String, i64)>,
) -> (bool, String, i64) {
    // When navd is active with no loaded map (teleop/teleop_avoid/live mapping),
    // stay in live mode even if mapd advertises a persisted active_map.txt on disk.
    if let Some((nav_id, nav_epoch)) = nav_map {
        if nav_id.is_empty() {
            return (true, String::new(), 0);
        }
        if *nav_epoch > 0 {
            return (false, nav_id.clone(), *nav_epoch);
        }
        if let Some((map_id, map_epoch)) = map_active {
            if map_id == nav_id && *map_epoch > 0 {
                return (false, map_id.clone(), *map_epoch);
            }
        }
        return (true, String::new(), 0);
    }
    if let Some((map_id, map_epoch)) = map_active {
        if !map_id.is_empty() && *map_epoch > 0 {
            return (false, map_id.clone(), *map_epoch);
        }
    }
    (true, String::new(), 0)
}

fn write_status_atomic(path: &Path, body: &serde_json::Value) {
    if let Some(parent) = path.parent() {
        let _ = fs::create_dir_all(parent);
    }
    let tmp = path.with_extension("json.tmp");
    if fs::write(&tmp, format!("{body}\n")).is_ok() {
        let _ = fs::rename(&tmp, path);
    }
}

fn run(cfg: CliConfig) -> Result<(), String> {
    let session = BusSession::open(cfg.domain_id, None)?;
    let odom_sub = session.declare_typed_subscriber::<msg::Odometry>(topics::ODOMETRY.wire_key, topics::ODOMETRY.qos)?;
    let tf_sub = session.declare_typed_subscriber::<msg::TFMessage>(topics::TF.wire_key, topics::TF.qos)?;
    let cloud_sub = session.declare_typed_subscriber::<msg::PointCloud2>(topics::REGISTERED_CLOUD.wire_key, topics::REGISTERED_CLOUD.qos)?;
    let map_clear_sub = session.declare_typed_subscriber::<msg::Bool>(topics::MAP_CLEARING.wire_key, topics::MAP_CLEARING.qos)?;
    let cloud_clear_sub = session.declare_typed_subscriber::<msg::Bool>(topics::CLOUD_CLEARING.wire_key, topics::CLOUD_CLEARING.qos)?;
    let map_state_sub = session.declare_typed_subscriber::<msg::MapRuntimeState>(topics::MAPS_STATE.wire_key, topics::MAPS_STATE.qos)?;
    let nav_state_sub = session.declare_typed_subscriber::<msg::NavigationState>(topics::NAV_STATE.wire_key, topics::NAV_STATE.qos)?;
    let exp_cmd_sub = session.declare_typed_subscriber::<msg::ExplorationCommandRequest>(topics::EXPLORATION_COMMAND.wire_key, topics::EXPLORATION_COMMAND.qos)?;
    let exp_event_sub = session.declare_typed_subscriber::<msg::ExplorationRunEvent>(topics::EXPLORATION_RUN_EVENT.wire_key, topics::EXPLORATION_RUN_EVENT.qos)?;

    let trav_pub = session.declare_typed_publisher::<msg::OccupancyGrid>(topics::TRAVERSABILITY.wire_key, topics::TRAVERSABILITY.qos)?;
    let exp_grid_pub = session.declare_typed_publisher::<msg::OccupancyGrid>(topics::EXPLORATION_GRID.wire_key, topics::EXPLORATION_GRID.qos)?;
    let exp_snap_pub = session.declare_typed_publisher::<msg::ExplorationGrid>(topics::EXPLORATION_SNAPSHOT.wire_key, topics::EXPLORATION_SNAPSHOT.qos)?;
    let exp_exec_pub = session.declare_typed_publisher::<msg::ExplorationExecutionGrid>(topics::EXPLORATION_EXECUTION_SNAPSHOT.wire_key, topics::EXPLORATION_EXECUTION_SNAPSHOT.qos)?;

    let exp_size_xy = ((2.0 * cfg.radius) / cfg.resolution).round().max(16.0) as i32;
    let exp_size_z = ((6.4 / cfg.resolution).round() as i32).clamp(32, 96);
    let mut rolling_exp = RollingExplorationMap::new(
        exp_size_xy,
        exp_size_z,
        cfg.resolution,
        cfg.radius * 2.0,
        cfg.obstacle_min_z as f32,
        cfg.z_max as f32,
        cfg.exploration_inflation_radius_m,
    )?
    .with_terrain_thresholds(
        cfg.terrain_soft_height_m,
        cfg.terrain_hard_height_m,
        cfg.terrain_soft_slope_deg,
        cfg.terrain_hard_slope_deg,
    );

    let mut map_odom: Option<RigidTransform> = None;
    let mut map_odom_rx_at: Option<Instant> = None;
    let mut odom_body: Option<RigidTransform> = None;
    let mut odom_frame = String::new();
    let mut cloud_input_frame = String::new();
    let mut frame_last_error = String::from("none");
    let mut last_observed_cells = 0usize;
    let mut map_body_buf = TransformBuffer::new(2.0);
    let mut map_odom_buf = TransformBuffer::new(2.0);

    let route_env = env_str("LINGTU_EXPLORE_ROUTE");
    let dynamic_map_identity = route_env.is_empty();
    let (mut exp_live, mut exp_map_id, mut exp_map_epoch) = match route_env.as_str() {
        "" | "live" => (true, String::new(), 0i64),
        "map" => {
            let map_id = env_str("LINGTU_MAP_ID");
            let epoch = env_str("LINGTU_MAP_CONTENT_EPOCH")
                .parse::<i64>()
                .unwrap_or(0);
            if map_id.is_empty() || epoch <= 0 {
                return Err(
                    "LINGTU_EXPLORE_ROUTE=map requires LINGTU_MAP_ID and positive LINGTU_MAP_CONTENT_EPOCH"
                        .to_owned(),
                );
            }
            (false, map_id, epoch)
        }
        other => return Err(format!("invalid LINGTU_EXPLORE_ROUTE: {other}")),
    };
    let mut exp_reset_epoch = 1u64;
    let mut nav_state_map: Option<(String, i64)> = None;
    let mut nav_control_mode: Option<i32> = None;
    let mut explore_active = !dynamic_map_identity;
    let mut idled_since_active = false;
    let mut map_state_active: Option<(String, i64)> = None;

    let mut odom_count = 0u64;
    let mut tf_count = 0u64;
    let mut cloud_count = 0u64;
    let mut publish_count = 0u64;
    let mut exp_snap_count = 0u64;
    let mut last_points = 0usize;
    let mut last_exp_free = 0usize;
    let mut last_exp_occ = 0usize;
    let mut last_exp_unk = 0usize;

    let mut last_pub_inst: Option<Instant> = None;
    let mut next_status_inst = Instant::now();
    let tick_dur = Duration::from_secs_f64((1.0 / cfg.tick_hz).max(0.002));
    let pub_period = Duration::from_secs_f64(1.0 / cfg.publish_hz);

    let clear_maps = |re: &mut RollingExplorationMap, e_epoch: &mut u64| {
        re.clear();
        *e_epoch += 1;
    };

    while !STOP_REQUESTED.load(Ordering::Relaxed) {
        if let Some(ref sp) = cfg.stop_file {
            if sp.exists() {
                break;
            }
        }
        let loop_start = Instant::now();

        while let Ok(Some((tf, _))) = tf_sub.take() {
            tf_count += 1;
            if let Some(next_tf) = RigidTransform::from_tf_map_odom(&tf) {
                if let Some(prev_tf) = map_odom {
                    if is_tf_jump_at_body(&prev_tf, &next_tf, odom_body.as_ref()) {
                        clear_maps(&mut rolling_exp, &mut exp_reset_epoch);
                        map_body_buf.clear();
                        map_odom_buf.clear();
                    }
                }
                map_odom = Some(next_tf);
                map_odom_rx_at = Some(Instant::now());
                map_odom_buf.push(next_tf.stamp_s, next_tf);
            }
        }
        while let Ok(Some((odom, _))) = odom_sub.take() {
            odom_count += 1;
            if let Some(ob) = RigidTransform::from_odometry(&odom) {
                odom_frame = odom.header.frame_id.clone();
                odom_body = Some(ob);
                let tf_rx_fresh = map_odom_rx_at
                    .is_some_and(|t| t.elapsed().as_secs_f64() <= cfg.tf_max_age_s);
                let mb = if odom_frame == "map" {
                    Some(ob)
                } else if odom_frame == "odom" {
                    let mo = map_odom_buf
                        .sample(ob.stamp_s, 0.50)
                        .map(|(t, _)| t)
                        .or_else(|| {
                            if !tf_rx_fresh {
                                return None;
                            }
                            map_odom.filter(|tf| {
                                tf.stamp_s <= 0.0
                                    || (ob.stamp_s - tf.stamp_s).abs() <= cfg.tf_max_age_s
                            })
                        });
                    mo.map(|m| m.compose(&ob))
                } else {
                    None
                };
                if let Some(mb) = mb {
                    map_body_buf.push(ob.stamp_s, mb);
                }
            }
        }
        while let Ok(Some((b, _))) = map_clear_sub.take() {
            if b.data {
                clear_maps(&mut rolling_exp, &mut exp_reset_epoch);
            }
        }
        while let Ok(Some((b, _))) = cloud_clear_sub.take() {
            if b.data {
                clear_maps(&mut rolling_exp, &mut exp_reset_epoch);
            }
        }
        let mut identity_changed = false;
        while let Ok(Some((ms, _))) = map_state_sub.take() {
            if !dynamic_map_identity {
                continue;
            }
            let next_active = if ms.active_map.present
                && !ms.active_map.map_id.is_empty()
                && ms.active_map.content_epoch > 0
            {
                Some((ms.active_map.map_id, ms.active_map.content_epoch))
            } else {
                None
            };
            if map_state_active != next_active {
                map_state_active = next_active;
                identity_changed = true;
            }
        }
        while let Ok(Some((ns, _))) = nav_state_sub.take() {
            nav_control_mode = Some(ns.control_mode);
            if ns.control_mode != enums::NavigationControlMode::AUTONOMY {
                explore_active = false;
            }
            if !dynamic_map_identity {
                continue;
            }
            let next_nav = Some((ns.map_id, ns.map_content_epoch));
            if nav_state_map != next_nav {
                if nav_state_map.as_ref().map(|(id, _)| id.as_str())
                    != next_nav.as_ref().map(|(id, _)| id.as_str())
                {
                    explore_active = false;
                }
                nav_state_map = next_nav;
                identity_changed = true;
            }
        }
        while let Ok(Some((cmd, _))) = exp_cmd_sub.take() {
            match cmd.kind {
                enums::ExplorationCommandKind::CONFIGURE_ROUTE
                | enums::ExplorationCommandKind::START
                | enums::ExplorationCommandKind::RESUME
                | enums::ExplorationCommandKind::SET_DIRECTED_TARGET => {
                    explore_active = true;
                }
                enums::ExplorationCommandKind::STOP => {
                    explore_active = false;
                }
                _ => {}
            }
        }
        while let Ok(Some((ev, _))) = exp_event_sub.take() {
            match ev.state {
                enums::ExplorationRunState::ADMITTED
                | enums::ExplorationRunState::RUNNING
                | enums::ExplorationRunState::PAUSING
                | enums::ExplorationRunState::PAUSED
                | enums::ExplorationRunState::CANCELLING => {
                    explore_active = true;
                }
                enums::ExplorationRunState::COMPLETED
                | enums::ExplorationRunState::CANCELLED
                | enums::ExplorationRunState::FAILED => {
                    explore_active = false;
                }
                _ => {}
            }
        }
        if dynamic_map_identity && identity_changed {
            let (next_live, next_id, next_epoch) =
                resolve_dynamic_exp_identity(nav_state_map.as_ref(), map_state_active.as_ref());
            if exp_live != next_live || exp_map_id != next_id || exp_map_epoch != next_epoch {
                exp_live = next_live;
                exp_map_id = next_id;
                exp_map_epoch = next_epoch;
                clear_maps(&mut rolling_exp, &mut exp_reset_epoch);
            }
        }

        // Skip cloud decoding, 3D raycasting, and MLS extraction during non-explore modes
        // so navd's LocalObstacleMap never suffers multi-pool tail contention.
        let now_inst = Instant::now();
        let due = last_pub_inst.is_none_or(|t| now_inst.duration_since(t) >= pub_period.mul_f64(0.75));
        let want_trav = trav_pub.has_matching_subscribers();
        let want_grid = exp_grid_pub.has_matching_subscribers();
        let want_snap = exp_snap_pub.has_matching_subscribers();
        let want_exec = exp_exec_pub.has_matching_subscribers();
        let want_exp = want_grid || want_snap || want_exec;
        let nav_has_static_map = nav_state_map.as_ref().is_some_and(|(id, _)| !id.is_empty());
        let active = should_process_cloud(
            dynamic_map_identity,
            nav_control_mode,
            nav_has_static_map,
            explore_active,
            want_trav,
            want_grid,
            want_exp,
            publish_count == 0,
        );
        if !active {
            idled_since_active = true;
        } else if idled_since_active {
            clear_maps(&mut rolling_exp, &mut exp_reset_epoch);
            idled_since_active = false;
        }
        if active && due {
            if let Ok(Some((cloud_msg, _, drained))) = cloud_sub.take_latest() {
                cloud_count += drained as u64;
                cloud_input_frame = match cloud_msg.header.frame_id.as_str() {
                    "body" | "base_link" | "base" => "body".to_owned(),
                    other => other.to_owned(),
                };
                let c_stamp = (cloud_msg.header.stamp.sec as f64) + (cloud_msg.header.stamp.nanosec as f64) * 1e-9;
                if let Some((mb, _)) = map_body_buf.sample(c_stamp, cfg.cloud_pose_max_gap_s) {
                    let tf_rx_fresh = map_odom_rx_at
                        .is_some_and(|t| t.elapsed().as_secs_f64() <= cfg.tf_max_age_s);
                    let mo = map_odom_buf
                        .sample(c_stamp, cfg.tf_max_age_s.min(cfg.cloud_pose_max_gap_s))
                        .map(|(t, _)| t)
                        .or_else(|| {
                            if !tf_rx_fresh {
                                return None;
                            }
                            map_odom.filter(|tf| {
                                tf.stamp_s <= 0.0 || (c_stamp - tf.stamp_s).abs() <= cfg.tf_max_age_s
                            })
                        });
                    match cloud_to_map_xyz(
                        &cloud_msg,
                        Some(&mb),
                        mo.as_ref(),
                        cfg.max_points,
                        cfg.self_filter_length_m,
                        cfg.self_filter_width_m,
                        cfg.self_filter_padding_m,
                    ) {
                        Err(err) => {
                            frame_last_error = err.to_owned();
                        }
                        Ok((xyz, _)) => {
                            frame_last_error = "none".to_owned();
                            last_points = xyz.len() / 3;
                            if !xyz.is_empty() {
                                last_pub_inst = Some(now_inst);
                                let sensor_origin = mb.transform_point(cfg.sensor_offset);
                                let floor_z = mb.tz - cfg.support_height_m;
                                let stamp_ns = (c_stamp.max(0.0) * 1e9).round() as i64;
                                if let Ok(snap) = rolling_exp.update(&xyz, sensor_origin, floor_z, stamp_ns) {
                                    last_observed_cells = snap.observed.iter().filter(|&&b| b != 0).count();
                                    let occ_grid = snap.traversability;
                                    if want_trav {
                                        let _ = trav_pub.publish(&to_occupancy_msg(&occ_grid, c_stamp, "map"));
                                    }
                                    if want_exp {
                                        let mut trinary = Some(encode_trinary_exploration(
                                            &snap.grid,
                                            &snap.observed,
                                        ));
                                        let mut header = Some(make_header(c_stamp, "map"));
                                        let mut info = Some(to_map_meta(
                                            &snap.grid,
                                            header.as_ref().unwrap().stamp.clone(),
                                        ));
                                        let mut surfaces = Some(snap.surfaces);
                                        if want_grid {
                                            let rem = want_snap || want_exec;
                                            let _ = exp_grid_pub.publish(&msg::OccupancyGrid {
                                                header: if rem { header.clone().unwrap() } else { header.take().unwrap() },
                                                info: if rem { info.clone().unwrap() } else { info.take().unwrap() },
                                                data: if rem { trinary.clone().unwrap() } else { trinary.take().unwrap() },
                                            });
                                        }
                                        if want_snap {
                                            let _ = exp_snap_pub.publish(&msg::ExplorationGrid {
                                                header: if want_exec { header.clone().unwrap() } else { header.take().unwrap() },
                                                info: if want_exec { info.clone().unwrap() } else { info.take().unwrap() },
                                                data: if want_exec { trinary.clone().unwrap() } else { trinary.take().unwrap() },
                                                session_id: cfg.product_session_id.clone(),
                                                map_id: exp_map_id.clone(),
                                                map_content_epoch: exp_map_epoch,
                                                reset_epoch: exp_reset_epoch,
                                                generation: snap.generation,
                                                live: exp_live,
                                                surfaces: if want_exec { surfaces.clone().unwrap() } else { surfaces.take().unwrap() },
                                            });
                                        }
                                        if want_exec {
                                            let trinary_vec = trinary.take().unwrap();
                                            let header_msg = header.take().unwrap();
                                            let terrain_cost: Vec<u8> = occ_grid
                                                .data
                                                .iter()
                                                .map(|&v| {
                                                    if v.is_finite() {
                                                        v.clamp(0.0, 100.0).round() as u8
                                                    } else {
                                                        100
                                                    }
                                                })
                                                .collect();
                                            let _ = exp_exec_pub.publish(&msg::ExplorationExecutionGrid {
                                                terrain_risk_stamp: header_msg.stamp.clone(),
                                                header: header_msg,
                                                info: info.take().unwrap(),
                                                occupancy: trinary_vec,
                                                terrain_cost,
                                                session_id: cfg.product_session_id.clone(),
                                                reset_epoch: exp_reset_epoch,
                                                generation: snap.generation,
                                                live: true,
                                                terrain_risk_ready: true,
                                                surfaces: surfaces.take().unwrap(),
                                            });
                                        }
                                        last_exp_free = snap.free_cells;
                                        last_exp_occ = snap.occupied_cells;
                                        last_exp_unk = snap.unknown_cells;
                                        exp_snap_count += 1;
                                    }
                                    publish_count += 1;
                                }
                            }
                        }
                    }
                }
            }
        }

        if Instant::now() >= next_status_inst {
            next_status_inst = Instant::now() + Duration::from_millis(500);
            if let Some(ref path) = cfg.status_file {
                let shm = lingtu_zenoh_bus::sum_publisher_stats(&[
                    trav_pub.stats(),
                    exp_grid_pub.stats(),
                    exp_snap_pub.stats(),
                    exp_exec_pub.stats(),
                ]);
                let body = json!({
                    "schema_version": "lingtu.traversability.status.v2",
                    "endpoint": "lingtu_traversability_dds",
                    "runtime": "rust",
                    "native_product": {
                        "product": cfg.product,
                        "product_session_id": cfg.product_session_id,
                    },
                    "stamp_s": now_unix_s(),
                    "domain_id": cfg.domain_id,
                    "resolution": cfg.resolution,
                    "radius": cfg.radius,
                    "raycast_threads": cfg.raycast_threads,
                    "idle": !active,
                    "has_odom": odom_body.is_some(),
                    "has_map_odom_tf": map_odom.is_some(),
                    "frame_contract": {
                        "geometry_frame": "map",
                        "header_frame": "map",
                        "odom_input_frame": odom_frame,
                        "cloud_input_frame": cloud_input_frame,
                        "last_error": frame_last_error,
                    },
                    "safety_grid": {
                        "observed_before_overlays_cells": last_observed_cells,
                    },
                    "last_points": last_points,
                    "exploration_map": {
                        "enabled": true,
                        "session_id": cfg.product_session_id,
                        "reset_epoch": exp_reset_epoch,
                        "snapshots": exp_snap_count,
                        "free_cells": last_exp_free,
                        "occupied_cells": last_exp_occ,
                        "unknown_cells": last_exp_unk,
                    },
                    "counters": {
                        "odom": odom_count,
                        "tf": tf_count,
                        "registered_clouds": cloud_count,
                        "published": publish_count,
                    },
                    "rss_bytes": lingtu_zenoh_bus::process_rss_bytes(),
                    "shm": {
                        "published": shm.shm_published,
                        "heap_fallback": shm.heap_fallback,
                        "alloc_failed": shm.shm_alloc_failed,
                    },
                });
                write_status_atomic(path, &body);
            }
        }

        let target_sleep = if active {
            tick_dur
        } else {
            tick_dur.max(Duration::from_millis(50))
        };
        let elapsed = loop_start.elapsed();
        if elapsed < target_sleep {
            thread::sleep(target_sleep - elapsed);
        }
    }

    if let Some(ref path) = cfg.status_file {
        let body = json!({
            "schema_version": "lingtu.traversability.status.v2",
            "endpoint": "lingtu_traversability_dds",
            "runtime": "rust",
            "stamp_s": now_unix_s(),
            "domain_id": cfg.domain_id,
            "raycast_threads": cfg.raycast_threads,
            "counters": {
                "odom": odom_count,
                "tf": tf_count,
                "registered_clouds": cloud_count,
                "published": publish_count,
            },
        });
        write_status_atomic(path, &body);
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
            eprintln!("lingtu_traversability_dds: {e}");
            return ExitCode::from(1);
        }
    };
    apply_raycast_thread_cap(cfg.raycast_threads);
    if let Err(e) = run(cfg) {
        eprintln!("lingtu_traversability_dds: {e}");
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

    // Default traversability hard slope (45 deg) accepts real 38 deg smooth and stepped
    // stairs while still marking >=48 deg slopes, vertical walls, and 30 cm curbs at 100.
    #[test]
    fn real_stairs_passable_walls_blocked() {
        let cfg = parse_args(&[]).unwrap().unwrap();
        assert!((cfg.terrain_hard_slope_deg - 45.0).abs() < 1e-9);
        let ovr = parse_args(&["--terrain-hard-slope-deg".into(), "42.5".into()])
            .unwrap()
            .unwrap();
        assert!((ovr.terrain_hard_slope_deg - 42.5).abs() < 1e-9);

        let mut xyz = Vec::new();
        for ix in -10..=12 {
            let x = (ix as f32 + 0.5) * 0.2;
            for iy in -10..=9 {
                let y = (iy as f32 + 0.5) * 0.2;
                let z = if x >= 0.0 && (-1.2..=-0.2).contains(&y) {
                    // 38 deg smooth stair pitch (tan 38 deg ~= 0.7813).
                    x * 0.7813
                } else if x >= 0.0 && (0.2..=1.2).contains(&y) {
                    // Steeper industrial 19 cm x 24 cm stepped staircase (~38.4 deg).
                    (x / 0.24).floor() * 0.19
                } else if x >= 0.0 && (1.4..=1.8).contains(&y) {
                    // 48 deg impassable slope (tan 48 deg ~= 1.1106, >= 45 deg hard slope).
                    x * 1.1106
                } else if x >= 0.0 && y > 1.8 {
                    // 60 deg steep wall/cliff (tan 60 deg ~= 1.7321).
                    x * 1.7321
                } else if x <= -1.2 && (-0.6..=0.6).contains(&y) {
                    // 30 cm vertical curb.
                    0.30
                } else {
                    0.0
                };
                xyz.extend_from_slice(&[x, y, z]);
            }
        }
        // Vertical wall rising +0.6 m above flat floor at (-0.9, 1.5).
        for iz in 1..=6 {
            xyz.extend_from_slice(&[-0.9, 1.5, iz as f32 * 0.1]);
        }

        let mut rolling = RollingExplorationMap::new(30, 32, 0.2, 8.0, 0.10, 2.50, 0.0)
            .unwrap()
            .with_terrain_thresholds(
                cfg.terrain_soft_height_m,
                cfg.terrain_hard_height_m,
                cfg.terrain_soft_slope_deg,
                cfg.terrain_hard_slope_deg,
            );
        let snap = rolling
            .update(&xyz, [0.0, 0.0, 2.0], 0.0, 1_000_000_000)
            .unwrap();
        let trinary = encode_trinary_exploration(&snap.grid, &snap.observed);

        let smooth_c = snap.traversability.world_to_cell(1.1, -0.7).unwrap();
        let smooth_i = snap.traversability.index(smooth_c.0, smooth_c.1);
        assert_eq!(trinary[smooth_i], 0, "38 deg stair slope must stay free in exploration grid");
        assert!(
            snap.traversability.data[smooth_i] < 75.0,
            "38 deg stair slope must stay below stop threshold (75), got {}",
            snap.traversability.data[smooth_i]
        );

        let stepped_c = snap.traversability.world_to_cell(1.1, 0.7).unwrap();
        let stepped_i = snap.traversability.index(stepped_c.0, stepped_c.1);
        assert_eq!(trinary[stepped_i], 0, "19x24 cm (~38.4 deg) stepped stairs must stay free");
        assert!(
            snap.traversability.data[stepped_i] < 80.0,
            "19x24 cm stepped stairs must remain passable (<80), got {}",
            snap.traversability.data[stepped_i]
        );

        let slope48_c = snap.traversability.world_to_cell(1.1, 1.5).unwrap();
        let slope48_i = snap.traversability.index(slope48_c.0, slope48_c.1);
        assert_eq!(snap.traversability.data[slope48_i], 100.0, "48 deg slope must stay blocked");
        assert_eq!(trinary[slope48_i], 100);

        let cliff60_c = snap.traversability.world_to_cell(1.1, 1.9).unwrap();
        let cliff60_i = snap.traversability.index(cliff60_c.0, cliff60_c.1);
        assert_eq!(snap.traversability.data[cliff60_i], 100.0, "60 deg cliff must stay blocked");
        assert_eq!(trinary[cliff60_i], 100);

        let wall_c = snap.traversability.world_to_cell(-0.9, 1.5).unwrap();
        let wall_i = snap.traversability.index(wall_c.0, wall_c.1);
        assert_eq!(snap.traversability.data[wall_i], 100.0, "vertical wall must stay blocked");

        let curb_c = snap.traversability.world_to_cell(-1.3, 0.1).unwrap();
        let curb_i = snap.traversability.index(curb_c.0, curb_c.1);
        assert_eq!(snap.traversability.data[curb_i], 100.0, "30 cm curb must stay blocked");
    }


    // Standby navd (empty map_id) keeps live snapshots even when mapd advertises a saved active_map.
    #[test]
    fn dynamic_exp_identity_prefers_nav_state() {
        let saved = ("map_1219_1432".to_owned(), 42);
        let empty = (String::new(), 0);
        assert_eq!(
            resolve_dynamic_exp_identity(Some(&empty), Some(&saved)),
            (true, String::new(), 0)
        );
        assert_eq!(
            resolve_dynamic_exp_identity(Some(&saved), Some(&saved)),
            (false, "map_1219_1432".to_owned(), 42)
        );
        // Nav map_id with zero epoch resolves epoch from matching mapd state.
        let nav_no_epoch = ("map_1219_1432".to_owned(), 0);
        assert_eq!(
            resolve_dynamic_exp_identity(Some(&nav_no_epoch), Some(&saved)),
            (false, "map_1219_1432".to_owned(), 42)
        );
        // Standalone fallback without navd still follows mapd active_map.
        assert_eq!(
            resolve_dynamic_exp_identity(None, Some(&saved)),
            (false, "map_1219_1432".to_owned(), 42)
        );
        assert_eq!(
            resolve_dynamic_exp_identity(None, None),
            (true, String::new(), 0)
        );
    }

    #[test]
    fn parse_support_height() {
        let cfg = parse_args(&["--support-height-m".into(), "0.42".into()])
            .unwrap()
            .unwrap();
        assert!((cfg.support_height_m - 0.42).abs() < 1e-9);
        let fallback = parse_args(&["--support-height-m".into(), "-0.5".into()])
            .unwrap()
            .unwrap();
        assert!((fallback.support_height_m - 0.39).abs() < 1e-9);
    }

    #[test]
    fn parse_raycast_threads_clamps() {
        let def = parse_args(&[]).unwrap().unwrap();
        assert_eq!(def.raycast_threads, 1);
        let lo = parse_args(&["--raycast-threads".into(), "0".into()])
            .unwrap()
            .unwrap();
        assert_eq!(lo.raycast_threads, 1);
        let two = parse_args(&["--raycast-threads".into(), "2".into()])
            .unwrap()
            .unwrap();
        assert_eq!(two.raycast_threads, 2);
        let hi = parse_args(&["--raycast-threads".into(), "16".into()])
            .unwrap()
            .unwrap();
        assert_eq!(hi.raycast_threads, 2);
    }

    // Non-explore modes (teleop, teleop_avoid, static-map nav) stay idle unless UI
    // subscribes to /nav/traversability or exploration activates.
    #[test]
    fn idle_gate_skips_non_explore_modes() {
        let auto = Some(enums::NavigationControlMode::AUTONOMY);
        let teleop = Some(enums::NavigationControlMode::TELEOP);
        let teleop_avoid = Some(enums::NavigationControlMode::TELEOP_AVOID);

        // Teleop / teleop_avoid / static-map nav idle when only navd/explore keep exp subs open.
        assert!(!should_process_cloud(true, teleop, false, false, false, false, true, false));
        assert!(!should_process_cloud(true, teleop_avoid, false, false, false, false, true, false));
        assert!(!should_process_cloud(true, auto, true, false, false, false, true, false));

        // Initial warmup, explicit UI /nav/traversability, explore mode, mapless autonomy,
        // dedicated LINGTU_EXPLORE_ROUTE, and standalone (no navd) all process immediately.
        assert!(should_process_cloud(true, teleop_avoid, false, false, false, false, true, true));
        assert!(should_process_cloud(true, teleop_avoid, false, false, true, false, false, false));
        assert!(should_process_cloud(true, auto, true, true, false, false, true, false));
        assert!(should_process_cloud(true, auto, false, false, false, false, true, false));
        assert!(should_process_cloud(false, auto, true, false, false, false, true, false));
        assert!(should_process_cloud(true, None, false, false, false, false, true, false));
        // Zero subscribers always stay idle.
        assert!(!should_process_cloud(true, None, false, true, false, false, false, true));
    }
}
