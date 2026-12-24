//! Pure-Rust `lingtu_traversability_dds` daemon replacing
//! `src/nav/cpp/endpoint/traversability/main.cpp` (2,156 lines C++).
//!
//! Directly runs `lingtu_nav_core::{TerrainAnalysisCore, DynamicClearCore}` and
//! `lingtu_map_core_rs::{RollingOccupancyGrid, project_exploration_grid_into}`
//! over `lingtu_zenoh_bus`.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_nav_core::dynamic_clear::{DynamicClearCore, DynamicClearParams};
use lingtu_nav_core::terrain::{TerrainAnalysisCore, TerrainParams};
use lingtu_nav_rt::navd::is_tf_jump_at_body;
use lingtu_nav_rt::traversability::{
    build_fast_occupancy_grid, build_height_risk_grid, build_surface_risk_mask,
    cloud_to_map_xyz, encode_trinary_exploration, make_header, project_risk_to_odom, to_map_meta,
    to_occupancy_msg, ObservedFreeCache, Pose6D, RigidTransform, RollingExplorationMap,
    SafetyGrid2D, TransformBuffer,
};
use lingtu_zenoh_bus::generated::{messages as msg, topics};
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
    slow_hz: f64,
    tick_hz: f64,
    tf_max_age_s: f64,
    cloud_pose_max_gap_s: f64,
    resolution: f64,
    radius: f64,
    z_min: f64,
    z_max: f64,
    obstacle_min_z: f64,
    max_points: usize,
    self_filter_length_m: f64,
    self_filter_width_m: f64,
    self_filter_padding_m: f64,
    observed_free_ttl_s: f64,
    terrain_soft_height_m: f64,
    terrain_hard_height_m: f64,
    terrain_soft_slope_deg: f64,
    terrain_hard_slope_deg: f64,
    sensor_offset: [f64; 3],
    terrain_decay_s: f64,
    terrain_min_block_points: i32,
    terrain_cache_max_points: usize,
    terrain_clear_dy_obs: bool,
    terrain_min_dy_obs_dis: f64,
    terrain_min_dy_obs_angle: f64,
    terrain_min_dy_obs_rel_z: f64,
    terrain_abs_dy_obs_rel_z_thre: f64,
    terrain_min_dy_obs_vfov: f64,
    terrain_max_dy_obs_vfov: f64,
    terrain_min_dy_obs_point_num: i32,
    terrain_connectivity: bool,
    terrain_under_vehicle_m: f64,
    terrain_connection_height_m: f64,
    terrain_ceiling_height_m: f64,
    terrain_no_data_obstacle: bool,
    terrain_no_data_block_skip_num: i32,
    vehicle_height: f64,
    dynamic_clear: bool,
    dynamic_clear_voxel_size: f64,
    dynamic_clear_weak_ttl_s: f64,
    dynamic_clear_static_ttl_s: f64,
    dynamic_clear_static_min_hits: u32,
    dynamic_clear_static_min_frames: u32,
    dynamic_clear_raycast: bool,
    dynamic_clear_raycast_min_frames: u32,
    dynamic_clear_raycast_max_range: f64,
    exploration_enabled: bool,
    exploration_inflation_radius_m: f32,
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
        slow_hz: 4.0,
        tick_hz: 40.0,
        tf_max_age_s: 1.0,
        cloud_pose_max_gap_s: 0.25,
        resolution: 0.20,
        radius: 6.0,
        z_min: -1.5,
        z_max: 1.8,
        obstacle_min_z: 0.10,
        max_points: 12_000,
        self_filter_length_m: 0.0,
        self_filter_width_m: 0.0,
        self_filter_padding_m: 0.05,
        observed_free_ttl_s: 3.0,
        terrain_soft_height_m: 0.14,
        terrain_hard_height_m: 0.25,
        terrain_soft_slope_deg: 20.0,
        terrain_hard_slope_deg: 35.0,
        sensor_offset: [0.0, 0.0, 0.0],
        terrain_decay_s: 2.0,
        terrain_min_block_points: 5,
        terrain_cache_max_points: 0,
        terrain_clear_dy_obs: false,
        terrain_min_dy_obs_dis: 0.3,
        terrain_min_dy_obs_angle: 0.0,
        terrain_min_dy_obs_rel_z: -0.5,
        terrain_abs_dy_obs_rel_z_thre: 0.2,
        terrain_min_dy_obs_vfov: -16.0,
        terrain_max_dy_obs_vfov: 16.0,
        terrain_min_dy_obs_point_num: 1,
        terrain_connectivity: false,
        terrain_under_vehicle_m: -0.45,
        terrain_connection_height_m: 0.45,
        terrain_ceiling_height_m: 2.0,
        terrain_no_data_obstacle: false,
        terrain_no_data_block_skip_num: 0,
        vehicle_height: 1.2,
        dynamic_clear: true,
        dynamic_clear_voxel_size: 0.20,
        dynamic_clear_weak_ttl_s: 0.80,
        dynamic_clear_static_ttl_s: 3.0,
        dynamic_clear_static_min_hits: 3,
        dynamic_clear_static_min_frames: 2,
        dynamic_clear_raycast: true,
        dynamic_clear_raycast_min_frames: 2,
        dynamic_clear_raycast_max_range: 6.0,
        exploration_enabled: true,
        exploration_inflation_radius_m: 0.35,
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
                     [--slow-hz HZ] [--resolution M] [--radius M] [--status-file PATH] [--stop-file PATH]"
                );
                return Ok(None);
            }
            "--domain-id" | "--domain" => cfg.domain_id = next(&mut i)?.parse().map_err(|_| "invalid --domain-id")?,
            "--publish-hz" => cfg.publish_hz = next(&mut i)?.parse().map_err(|_| "invalid --publish-hz")?,
            "--slow-hz" => cfg.slow_hz = next(&mut i)?.parse().map_err(|_| "invalid --slow-hz")?,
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
            "--observed-free-ttl-s" => cfg.observed_free_ttl_s = next(&mut i)?.parse().map_err(|_| "invalid --observed-free-ttl-s")?,
            "--observed-free-inflation-radius-m" => {
                let _: f64 = next(&mut i)?.parse().map_err(|_| "invalid --observed-free-inflation-radius-m")?;
            }
            "--terrain-soft-height-m" => cfg.terrain_soft_height_m = next(&mut i)?.parse().map_err(|_| "invalid --terrain-soft-height-m")?,
            "--terrain-hard-height-m" => cfg.terrain_hard_height_m = next(&mut i)?.parse().map_err(|_| "invalid --terrain-hard-height-m")?,
            "--terrain-soft-slope-deg" => cfg.terrain_soft_slope_deg = next(&mut i)?.parse().map_err(|_| "invalid --terrain-soft-slope-deg")?,
            "--terrain-hard-slope-deg" => cfg.terrain_hard_slope_deg = next(&mut i)?.parse().map_err(|_| "invalid --terrain-hard-slope-deg")?,
            "--sensor-offset-x-m" => cfg.sensor_offset[0] = next(&mut i)?.parse().map_err(|_| "invalid --sensor-offset-x-m")?,
            "--sensor-offset-y-m" => cfg.sensor_offset[1] = next(&mut i)?.parse().map_err(|_| "invalid --sensor-offset-y-m")?,
            "--sensor-offset-z-m" => cfg.sensor_offset[2] = next(&mut i)?.parse().map_err(|_| "invalid --sensor-offset-z-m")?,
            "--terrain-decay-s" => cfg.terrain_decay_s = next(&mut i)?.parse().map_err(|_| "invalid --terrain-decay-s")?,
            "--terrain-min-block-points" => cfg.terrain_min_block_points = next(&mut i)?.parse().map_err(|_| "invalid --terrain-min-block-points")?,
            "--terrain-cache-max-points" => cfg.terrain_cache_max_points = next(&mut i)?.parse().map_err(|_| "invalid --terrain-cache-max-points")?,
            "--terrain-clear-dy-obs" => cfg.terrain_clear_dy_obs = parse_bool(&next(&mut i)?)?,
            "--terrain-min-dy-obs-dis" => cfg.terrain_min_dy_obs_dis = next(&mut i)?.parse().map_err(|_| "invalid --terrain-min-dy-obs-dis")?,
            "--terrain-min-dy-obs-angle" => cfg.terrain_min_dy_obs_angle = next(&mut i)?.parse().map_err(|_| "invalid --terrain-min-dy-obs-angle")?,
            "--terrain-min-dy-obs-rel-z" => cfg.terrain_min_dy_obs_rel_z = next(&mut i)?.parse().map_err(|_| "invalid --terrain-min-dy-obs-rel-z")?,
            "--terrain-abs-dy-obs-rel-z-thre" => cfg.terrain_abs_dy_obs_rel_z_thre = next(&mut i)?.parse().map_err(|_| "invalid --terrain-abs-dy-obs-rel-z-thre")?,
            "--terrain-min-dy-obs-vfov" => cfg.terrain_min_dy_obs_vfov = next(&mut i)?.parse().map_err(|_| "invalid --terrain-min-dy-obs-vfov")?,
            "--terrain-max-dy-obs-vfov" => cfg.terrain_max_dy_obs_vfov = next(&mut i)?.parse().map_err(|_| "invalid --terrain-max-dy-obs-vfov")?,
            "--terrain-min-dy-obs-point-num" => cfg.terrain_min_dy_obs_point_num = next(&mut i)?.parse().map_err(|_| "invalid --terrain-min-dy-obs-point-num")?,
            "--terrain-connectivity" => cfg.terrain_connectivity = parse_bool(&next(&mut i)?)?,
            "--terrain-under-vehicle-m" => cfg.terrain_under_vehicle_m = next(&mut i)?.parse().map_err(|_| "invalid --terrain-under-vehicle-m")?,
            "--terrain-connection-height-m" => cfg.terrain_connection_height_m = next(&mut i)?.parse().map_err(|_| "invalid --terrain-connection-height-m")?,
            "--terrain-ceiling-height-m" => cfg.terrain_ceiling_height_m = next(&mut i)?.parse().map_err(|_| "invalid --terrain-ceiling-height-m")?,
            "--terrain-no-data-obstacle" => cfg.terrain_no_data_obstacle = parse_bool(&next(&mut i)?)?,
            "--terrain-no-data-block-skip-num" => cfg.terrain_no_data_block_skip_num = next(&mut i)?.parse().map_err(|_| "invalid --terrain-no-data-block-skip-num")?,
            "--vehicle-height" => cfg.vehicle_height = next(&mut i)?.parse().map_err(|_| "invalid --vehicle-height")?,
            "--dynamic-clear" => cfg.dynamic_clear = parse_bool(&next(&mut i)?)?,
            "--dynamic-clear-voxel-size" => cfg.dynamic_clear_voxel_size = next(&mut i)?.parse().map_err(|_| "invalid --dynamic-clear-voxel-size")?,
            "--dynamic-clear-weak-ttl-s" => cfg.dynamic_clear_weak_ttl_s = next(&mut i)?.parse().map_err(|_| "invalid --dynamic-clear-weak-ttl-s")?,
            "--dynamic-clear-static-ttl-s" => cfg.dynamic_clear_static_ttl_s = next(&mut i)?.parse().map_err(|_| "invalid --dynamic-clear-static-ttl-s")?,
            "--dynamic-clear-static-min-hits" => cfg.dynamic_clear_static_min_hits = next(&mut i)?.parse().map_err(|_| "invalid --dynamic-clear-static-min-hits")?,
            "--dynamic-clear-static-min-frames" => cfg.dynamic_clear_static_min_frames = next(&mut i)?.parse().map_err(|_| "invalid --dynamic-clear-static-min-frames")?,
            "--dynamic-clear-raycast" => cfg.dynamic_clear_raycast = parse_bool(&next(&mut i)?)?,
            "--dynamic-clear-raycast-min-frames" => cfg.dynamic_clear_raycast_min_frames = next(&mut i)?.parse().map_err(|_| "invalid --dynamic-clear-raycast-min-frames")?,
            "--dynamic-clear-raycast-max-range" => cfg.dynamic_clear_raycast_max_range = next(&mut i)?.parse().map_err(|_| "invalid --dynamic-clear-raycast-max-range")?,
            "--status-file" => cfg.status_file = Some(PathBuf::from(next(&mut i)?)),
            "--stop-file" => cfg.stop_file = Some(PathBuf::from(next(&mut i)?)),
            // Accept extended tuning flags gracefully for CLI parity with C++ binary.
            flag if flag.starts_with("--") => {
                let _ = next(&mut i)?;
            }
            other => return Err(format!("unknown argument: {other}")),
        }
        i += 1;
    }

    cfg.publish_hz = cfg.publish_hz.max(0.2);
    cfg.slow_hz = cfg.slow_hz.max(0.1);
    cfg.tick_hz = cfg.tick_hz.max(1.0);
    cfg.resolution = cfg.resolution.max(0.05);
    cfg.radius = cfg.radius.max(1.0);
    Ok(Some(cfg))
}

struct SlowInput {
    generation: u64,
    stamp_s: f64,
    xyz: Vec<f32>,
    pose: Pose6D,
    sensor_origin: [f64; 3],
}

struct SlowOutput {
    generation: u64,
    stamp_s: f64,
    terrain_points: usize,
    terrain_risk_grid: SafetyGrid2D,
    terrain_support_mask: Vec<u8>,
    connected_cells: usize,
    ceiling_cells: usize,
    dynamic_points: usize,
    ray_cleared_points: usize,
    cache_points: usize,
}

struct WorkerSlot {
    pending: Option<SlowInput>,
    reset_requested: bool,
    stop: bool,
    latest_output: Option<SlowOutput>,
}

fn spawn_slow_worker(cfg: CliConfig) -> (Arc<(Mutex<WorkerSlot>, Condvar)>, thread::JoinHandle<()>) {
    let slot = Arc::new((
        Mutex::new(WorkerSlot {
            pending: None,
            reset_requested: false,
            stop: false,
            latest_output: None,
        }),
        Condvar::new(),
    ));
    let bg = Arc::clone(&slot);
    let handle = thread::spawn(move || {
        let mut terrain = TerrainAnalysisCore::new(TerrainParams {
            decay_time: cfg.terrain_decay_s,
            terrain_voxel_half_width: (cfg.radius.ceil() as i32).max(1),
            max_stored_points: cfg.terrain_cache_max_points,
            planar_voxel_size: cfg.resolution,
            planar_voxel_half_width: ((cfg.radius / cfg.resolution).ceil() as i32).max(1),
            check_terrain_connectivity: cfg.terrain_connectivity,
            terrain_under_vehicle: cfg.terrain_under_vehicle_m,
            terrain_connection_height: cfg.terrain_connection_height_m,
            ceiling_filtering_height: cfg.terrain_ceiling_height_m,
            clear_dy_obs: cfg.terrain_clear_dy_obs,
            min_dy_obs_dis: cfg.terrain_min_dy_obs_dis,
            min_dy_obs_angle: cfg.terrain_min_dy_obs_angle,
            min_dy_obs_rel_z: cfg.terrain_min_dy_obs_rel_z,
            abs_dy_obs_rel_z_thre: cfg.terrain_abs_dy_obs_rel_z_thre,
            min_dy_obs_vfov: cfg.terrain_min_dy_obs_vfov,
            max_dy_obs_vfov: cfg.terrain_max_dy_obs_vfov,
            min_dy_obs_point_num: cfg.terrain_min_dy_obs_point_num,
            min_block_point_num: cfg.terrain_min_block_points,
            vehicle_height: cfg.vehicle_height,
            min_rel_z: cfg.z_min,
            max_rel_z: cfg.z_max,
            no_data_obstacle: cfg.terrain_no_data_obstacle,
            no_data_block_skip_num: cfg.terrain_no_data_block_skip_num,
            ..Default::default()
        });
        let mut dyn_clear = DynamicClearCore::new(DynamicClearParams {
            enabled: cfg.dynamic_clear,
            voxel_size: cfg.dynamic_clear_voxel_size,
            weak_ttl_s: cfg.dynamic_clear_weak_ttl_s,
            static_ttl_s: cfg.dynamic_clear_static_ttl_s,
            static_min_hits: cfg.dynamic_clear_static_min_hits,
            static_min_frames: cfg.dynamic_clear_static_min_frames,
            raycast_clearing: cfg.dynamic_clear_raycast,
            raycast_clear_min_frames: cfg.dynamic_clear_raycast_min_frames,
            raycast_max_range: cfg.dynamic_clear_raycast_max_range,
            ..Default::default()
        });

        loop {
            let (input, do_reset) = {
                let (lock, cv) = &*bg;
                let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
                while !guard.stop && !guard.reset_requested && guard.pending.is_none() {
                    guard = cv.wait(guard).unwrap_or_else(|e| e.into_inner());
                }
                if guard.stop {
                    break;
                }
                let r = guard.reset_requested;
                guard.reset_requested = false;
                let inp = guard.pending.take();
                (inp, r)
            };
            if do_reset {
                terrain.clear();
                dyn_clear.reset();
            }
            let Some(inp) = input else { continue };
            let mut xyzi = Vec::with_capacity((inp.xyz.len() / 3) * 4);
            for c in inp.xyz.chunks_exact(3) {
                xyzi.extend_from_slice(&[c[0], c[1], c[2], 0.0]);
            }
            terrain.update_vehicle(
                inp.pose.x,
                inp.pose.y,
                inp.pose.z,
                inp.pose.roll,
                inp.pose.pitch,
                inp.pose.yaw,
            );
            let tres = terrain.process(&xyzi, inp.stamp_s);
            let cres = dyn_clear.filter(&tres.terrain_points, &inp.xyz, Some(inp.sensor_origin), inp.stamp_s);

            let mut risk = build_height_risk_grid(
                &cres.kept_xyzi,
                inp.pose,
                cfg.radius,
                cfg.resolution,
                cfg.terrain_soft_height_m,
                cfg.terrain_hard_height_m,
            );
            let canopy_h = (cfg.vehicle_height + 0.15).clamp(0.75, 2.0);
            let (surf, terrain_support_mask) = build_surface_risk_mask(
                &cres.kept_xyzi,
                inp.pose,
                cfg.radius,
                cfg.resolution,
                cfg.z_min,
                cfg.z_max,
                cfg.terrain_soft_height_m,
                cfg.terrain_hard_height_m,
                cfg.terrain_soft_slope_deg,
                cfg.terrain_hard_slope_deg,
                canopy_h,
            );
            // Smooth continuous walkable slopes (< 35 deg, thin local cell column) override coarse
            // 1 m patch height flags while walls, boulders, curbs, and steep slopes keep risk >= 80.
            risk.apply_terrain_surface(None, &surf, &terrain_support_mask);

            let out = SlowOutput {
                generation: inp.generation,
                stamp_s: inp.stamp_s,
                terrain_points: cres.kept_xyzi.len() / 4,
                terrain_risk_grid: risk,
                terrain_support_mask,
                connected_cells: tres.connected_cells,
                ceiling_cells: tres.ceiling_cells,
                dynamic_points: cres.stats.dynamic_points,
                ray_cleared_points: cres.stats.ray_cleared_points,
                cache_points: terrain.stored_point_count(),
            };
            let (lock, _) = &*bg;
            let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
            guard.latest_output = Some(out);
        }
    });
    (slot, handle)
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

    let trav_pub = session.declare_typed_publisher::<msg::OccupancyGrid>(topics::TRAVERSABILITY.wire_key, topics::TRAVERSABILITY.qos)?;
    let local_trav_pub = session.declare_typed_publisher::<msg::OccupancyGrid>(topics::LOCAL_TRAVERSABILITY.wire_key, topics::LOCAL_TRAVERSABILITY.qos)?;
    let exp_grid_pub = session.declare_typed_publisher::<msg::OccupancyGrid>(topics::EXPLORATION_GRID.wire_key, topics::EXPLORATION_GRID.qos)?;
    let exp_snap_pub = session.declare_typed_publisher::<msg::ExplorationGrid>(topics::EXPLORATION_SNAPSHOT.wire_key, topics::EXPLORATION_SNAPSHOT.qos)?;
    let exp_exec_pub = session.declare_typed_publisher::<msg::ExplorationExecutionGrid>(topics::EXPLORATION_EXECUTION_SNAPSHOT.wire_key, topics::EXPLORATION_EXECUTION_SNAPSHOT.qos)?;

    let (worker_slot, worker_handle) = spawn_slow_worker(cfg.clone());
    let mut observed_free = ObservedFreeCache::new(cfg.resolution);
    let exp_size_xy = ((2.0 * cfg.radius) / cfg.resolution).round().max(16.0) as i32;
    let exp_size_z = ((6.4 / cfg.resolution).round() as i32).clamp(32, 96);
    let mut rolling_exp = if cfg.exploration_enabled {
        Some(RollingExplorationMap::new(
            exp_size_xy,
            exp_size_z,
            cfg.resolution,
            cfg.radius * 2.0,
            cfg.obstacle_min_z as f32,
            cfg.z_max as f32,
            cfg.exploration_inflation_radius_m,
        )?)
    } else {
        None
    };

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
    let mut map_state_active: Option<(String, i64)> = None;

    let mut terrain_risk: Option<(SafetyGrid2D, Vec<u8>)> = None;
    let mut last_terrain_stamp_s = 0.0_f64;
    let mut slow_gen = 0u64;
    let mut last_slow_applied = 0u64;
    let mut slow_reset_gen = 0u64;

    let mut odom_count = 0u64;
    let mut tf_count = 0u64;
    let mut cloud_count = 0u64;
    let mut publish_count = 0u64;
    let mut slow_publish_count = 0u64;
    let mut exp_snap_count = 0u64;
    let mut last_points = 0usize;
    let mut last_terrain_points = 0usize;
    let mut last_dynamic_points = 0usize;
    let mut last_ray_cleared = 0usize;
    let mut last_connected = 0usize;
    let mut last_ceiling = 0usize;
    let mut last_cache_points = 0usize;
    let mut last_exp_free = 0usize;
    let mut last_exp_occ = 0usize;
    let mut last_exp_unk = 0usize;

    let mut last_pub_inst: Option<Instant> = None;
    let mut next_slow_inst = Instant::now();
    let mut next_status_inst = Instant::now();
    let tick_dur = Duration::from_secs_f64((1.0 / cfg.tick_hz).max(0.002));
    let pub_period = Duration::from_secs_f64(1.0 / cfg.publish_hz);
    let slow_period = Duration::from_secs_f64(1.0 / cfg.slow_hz);

    let clear_maps = |w_slot: &Arc<(Mutex<WorkerSlot>, Condvar)>,
                          obs_free: &mut ObservedFreeCache,
                          r_exp: &mut Option<RollingExplorationMap>,
                          t_risk: &mut Option<(SafetyGrid2D, Vec<u8>)>,
                          s_gen: u64,
                          s_reset: &mut u64,
                          e_epoch: &mut u64| {
        *s_reset = s_gen;
        {
            let (lock, cv) = &**w_slot;
            let mut g = lock.lock().unwrap_or_else(|e| e.into_inner());
            g.reset_requested = true;
            g.pending = None;
            g.latest_output = None;
            cv.notify_one();
        }
        obs_free.clear();
        if let Some(ref mut re) = r_exp {
            re.clear();
        }
        *t_risk = None;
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
                        clear_maps(
                            &worker_slot,
                            &mut observed_free,
                            &mut rolling_exp,
                            &mut terrain_risk,
                            slow_gen,
                            &mut slow_reset_gen,
                            &mut exp_reset_epoch,
                        );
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
                clear_maps(&worker_slot, &mut observed_free, &mut rolling_exp, &mut terrain_risk, slow_gen, &mut slow_reset_gen, &mut exp_reset_epoch);
            }
        }
        while let Ok(Some((b, _))) = cloud_clear_sub.take() {
            if b.data {
                clear_maps(&worker_slot, &mut observed_free, &mut rolling_exp, &mut terrain_risk, slow_gen, &mut slow_reset_gen, &mut exp_reset_epoch);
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
            if !dynamic_map_identity {
                continue;
            }
            let next_nav = Some((ns.map_id, ns.map_content_epoch));
            if nav_state_map != next_nav {
                nav_state_map = next_nav;
                identity_changed = true;
            }
        }
        if dynamic_map_identity && identity_changed {
            let (next_live, next_id, next_epoch) =
                resolve_dynamic_exp_identity(nav_state_map.as_ref(), map_state_active.as_ref());
            if exp_live != next_live || exp_map_id != next_id || exp_map_epoch != next_epoch {
                exp_live = next_live;
                exp_map_id = next_id;
                exp_map_epoch = next_epoch;
                clear_maps(
                    &worker_slot,
                    &mut observed_free,
                    &mut rolling_exp,
                    &mut terrain_risk,
                    slow_gen,
                    &mut slow_reset_gen,
                    &mut exp_reset_epoch,
                );
            }
        }

        // Pull latest completed slow-terrain result regardless of cloud cadence.
        let slow_ready = {
            let (lock, _) = &*worker_slot;
            lock.lock().unwrap_or_else(|e| e.into_inner()).latest_output.take()
        };
        if let Some(out) = slow_ready {
            if out.generation > last_slow_applied.max(slow_reset_gen) {
                last_slow_applied = out.generation;
                last_terrain_stamp_s = out.stamp_s;
                last_terrain_points = out.terrain_points;
                last_dynamic_points = out.dynamic_points;
                last_ray_cleared = out.ray_cleared_points;
                last_connected = out.connected_cells;
                last_ceiling = out.ceiling_cells;
                last_cache_points = out.cache_points;
                terrain_risk = Some((out.terrain_risk_grid, out.terrain_support_mask));
                slow_publish_count += 1;
            }
        }

        // Process latest registered cloud (skip decoding intermediate queued frames).
        if let Ok(Some((cloud_msg, _, drained))) = cloud_sub.take_latest() {
            cloud_count += drained as u64;
            cloud_input_frame = match cloud_msg.header.frame_id.as_str() {
                "body" | "base_link" | "base" => "body".to_owned(),
                other => other.to_owned(),
            };
            let now_inst = Instant::now();
            let due = last_pub_inst.is_none_or(|t| now_inst.duration_since(t) >= pub_period.mul_f64(0.75));
            let want_trav = trav_pub.has_matching_subscribers();
            let want_local = odom_frame == "odom" && local_trav_pub.has_matching_subscribers();
            let want_grid = exp_grid_pub.has_matching_subscribers();
            let want_snap = exp_snap_pub.has_matching_subscribers();
            let want_exec = exp_exec_pub.has_matching_subscribers();
            let want_exp = rolling_exp.is_some() && (want_grid || want_snap || want_exec);
            let want_any = want_trav || want_local || want_exp;
            if due && want_any {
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
                            let pose = mb.to_pose6d();
                            let sensor_origin = mb.transform_point(cfg.sensor_offset);

                            // Submit to slow terrain worker at slow_hz while any consumer is active.
                            if now_inst >= next_slow_inst {
                                next_slow_inst = now_inst + slow_period;
                                slow_gen += 1;
                                let (lock, cv) = &*worker_slot;
                                let mut g = lock.lock().unwrap_or_else(|e| e.into_inner());
                                g.pending = Some(SlowInput {
                                    generation: slow_gen,
                                    stamp_s: c_stamp,
                                    xyz: xyz.clone(),
                                    pose,
                                    sensor_origin,
                                });
                                cv.notify_one();
                            }

                            let terrain_max_age_s = (2.0 / cfg.slow_hz.max(0.1)).max(1.5);
                            let terrain_fresh = last_terrain_stamp_s > 0.0
                                && (c_stamp - last_terrain_stamp_s).abs() <= terrain_max_age_s;

                            // Build fast 2D occupancy and publish /nav/traversability + /nav/local_traversability only when matched.
                            if want_trav || want_local {
                                let (mut occ_grid, obs) = build_fast_occupancy_grid(
                                    &xyz,
                                    pose,
                                    sensor_origin,
                                    c_stamp,
                                    &mut observed_free,
                                    cfg.radius,
                                    cfg.resolution,
                                    cfg.observed_free_ttl_s,
                                    cfg.obstacle_min_z,
                                    cfg.z_max,
                                );
                                last_observed_cells = obs.iter().filter(|&&b| b != 0).count();
                                if terrain_fresh {
                                    if let Some((ref tr, ref sup)) = terrain_risk {
                                        occ_grid.apply_terrain_surface(None, tr, sup);
                                    }
                                }
                                if want_trav {
                                    let _ = trav_pub
                                        .publish(&to_occupancy_msg(&occ_grid, c_stamp, "map"));
                                }
                                if want_local {
                                    if let (Some(ref ob), Some(ref mo)) = (&odom_body, &mo) {
                                        let local = project_risk_to_odom(
                                            &occ_grid,
                                            mo,
                                            [ob.tx, ob.ty, ob.tz],
                                            if cfg.terrain_no_data_obstacle { 100.0 } else { 0.0 },
                                        );
                                        let _ = local_trav_pub
                                            .publish(&to_occupancy_msg(&local, c_stamp, "odom"));
                                    }
                                }
                            }

                            // Update rolling 3D occupancy & publish ExplorationGrid + ExplorationExecutionGrid ONLY when matched.
                            if want_exp {
                                if let Some(ref mut re) = rolling_exp {
                                    let stamp_ns = (c_stamp.max(0.0) * 1e9).round() as i64;
                                    let terrain_ref = if terrain_fresh {
                                        terrain_risk.as_ref().map(|(tr, sup)| (tr, sup.as_slice()))
                                    } else {
                                        None
                                    };
                                    if let Ok(snap) = re.update_with_terrain(
                                        &xyz,
                                        sensor_origin,
                                        pose.z,
                                        stamp_ns,
                                        terrain_ref,
                                    ) {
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
                                            let (terrain_cost, tr_ready) = if terrain_fresh {
                                                if let Some((ref tr, _)) = terrain_risk {
                                                    tr.project_u8(&snap.grid, 100)
                                                } else {
                                                    (vec![100u8; trinary_vec.len()], false)
                                                }
                                            } else {
                                                (vec![100u8; trinary_vec.len()], false)
                                            };
                                            let _ = exp_exec_pub.publish(&msg::ExplorationExecutionGrid {
                                                header: header.take().unwrap(),
                                                info: info.take().unwrap(),
                                                occupancy: trinary_vec,
                                                terrain_cost,
                                                session_id: cfg.product_session_id.clone(),
                                                reset_epoch: exp_reset_epoch,
                                                generation: snap.generation,
                                                live: true,
                                                terrain_risk_stamp: make_header(last_terrain_stamp_s, "map").stamp,
                                                terrain_risk_ready: tr_ready,
                                                surfaces: surfaces.take().unwrap(),
                                            });
                                        }
                                        last_exp_free = snap.free_cells;
                                        last_exp_occ = snap.occupied_cells;
                                        last_exp_unk = snap.unknown_cells;
                                        exp_snap_count += 1;
                                    }
                                }
                            }
                            publish_count += 1;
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
                    local_trav_pub.stats(),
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
                    "terrain_points": last_terrain_points,
                    "dynamic_clear_points": last_dynamic_points,
                    "dynamic_clear_ray_points": last_ray_cleared,
                    "cache_points": last_cache_points,
                    "terrain_connectivity": {
                        "enabled": cfg.terrain_connectivity,
                        "connected_cells": last_connected,
                        "ceiling_cells": last_ceiling,
                    },
                    "exploration_map": {
                        "enabled": cfg.exploration_enabled,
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
                        "slow_published": slow_publish_count,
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

        let elapsed = loop_start.elapsed();
        if elapsed < tick_dur {
            thread::sleep(tick_dur - elapsed);
        }
    }

    {
        let (lock, cv) = &*worker_slot;
        let mut g = lock.lock().unwrap_or_else(|e| e.into_inner());
        g.stop = true;
        cv.notify_one();
    }
    let _ = worker_handle.join();
    if let Some(ref path) = cfg.status_file {
        let body = json!({
            "schema_version": "lingtu.traversability.status.v2",
            "endpoint": "lingtu_traversability_dds",
            "runtime": "rust",
            "stamp_s": now_unix_s(),
            "domain_id": cfg.domain_id,
            "counters": {
                "odom": odom_count,
                "tf": tf_count,
                "registered_clouds": cloud_count,
                "published": publish_count,
                "slow_published": slow_publish_count,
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
}
