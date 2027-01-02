//! Pure-Rust `mapd` daemon (Milestone B Complete).
//!
//! Replaces C++ `mapd` directly on top of `lingtu_zenoh_bus` + `lingtu_map_core_rs`:
//! - Zenoh `Queryable` on `rt/maps/query` (zero `mapd.sock` required)
//! - `LiveMapEngine` (`VoxelLayer`, `RollingOccupancyGrid`, `PersistentBlockGrid`, 2D ESDF)
//!   publishing `/maps/live_cloud`, `/maps/voxel_cloud`, `/maps/local_collision`,
//!   `/maps/accumulated_cloud`, `/maps/occupancy`, `/maps/elevation`, `/maps/esdf`,
//!   `/maps/scene` (via explicit SHM `publish_in_place` on heavy payloads) and `/maps/state`
//! - `SaveCoordinator` handling `/slam/map_command` <-> `/slam/map_event` + DUFO + 2D grid build
//! - `ActivationCoordinator` handling `/maps/activation/request` <-> `/maps/activation/ack`
//! - Atomic `--status-file` readiness snapshot.

use std::collections::{HashMap, VecDeque};
use std::env;
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_maps_rt::activation::{
    format_activation_result_json, ActivationCoordinator, ActivationOperation, ActivationRequest,
    ActivationResult,
};
use lingtu_maps_rt::capture_bundle::SessionCaptureBuffer;
use lingtu_maps_rt::live_engine::{
    LiveEngineConfig, LiveEngineStats, LiveIngestMask, LiveMapEngine,
};
use lingtu_maps_rt::save_coord::{
    run_commit_work_with_progress, SaveCommitWork, SaveCoordinator, SaveCoordinatorConfig,
};
use lingtu_maps_rt::service::{dispatch_query_json_shared, MapsService};
use lingtu_maps_rt::store::{write_text_atomic, MapStore};
use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{
    process_rss_bytes, sum_publisher_stats, BusPublisher, BusSession, CdrEncode, PublisherStats,
    QosProfile,
};
use serde_json::json;

#[path = "lingtu_mapctl.rs"]
#[allow(dead_code)]
mod mapctl_bin;

const ACTIVATION_CACHE_SIZE: usize = 128;
const STARTUP_KEEP_SAVE_JOBS: usize = 2;

/// Sweeps orphaned `.save_staging_*`/`.save_work_*`, recovers or cleans `.save_backup_*`,
/// and prunes `.save_jobs/*` by mtime keeping at most the newest `keep_save_jobs` entries.
fn cleanup_stale_save_artifacts(map_root: &std::path::Path, keep_save_jobs: usize) {
    if let Ok(entries) = std::fs::read_dir(map_root) {
        for entry in entries.flatten() {
            let name = entry.file_name();
            let Some(name_s) = name.to_str() else { continue };
            let path = entry.path();
            if name_s.starts_with(".save_staging_")
                || name_s.starts_with(".save_work_")
                || name_s == ".live_capture"
            {
                let _ = std::fs::remove_dir_all(&path);
                continue;
            }
            let Some(rest) = name_s.strip_prefix(".save_backup_") else {
                continue;
            };
            // Decode unique_dot_dir's three trailing numeric suffixes: <map_id>_<ms>_<pid>_<seq>.
            let map_id = rest
                .rsplit_once('_')
                .filter(|(_, seq)| !seq.is_empty() && seq.bytes().all(|b| b.is_ascii_digit()))
                .and_then(|(head, _)| head.rsplit_once('_'))
                .filter(|(_, pid)| !pid.is_empty() && pid.bytes().all(|b| b.is_ascii_digit()))
                .and_then(|(head, _)| head.rsplit_once('_'))
                .filter(|(_, ms)| !ms.is_empty() && ms.bytes().all(|b| b.is_ascii_digit()))
                .map(|(id, _)| id)
                .filter(|id| MapStore::normalize_map_id(id).is_ok())
                .unwrap_or("");
            if !map_id.is_empty() && !map_root.join(map_id).exists() {
                let target = map_root.join(map_id);
                if std::fs::rename(&path, &target).is_ok() {
                    eprintln!("mapd: recovered map '{map_id}' from leftover backup {name_s}");
                }
            } else {
                let _ = std::fs::remove_dir_all(&path);
            }
        }
    }

    let save_jobs_dir = map_root.join(".save_jobs");
    if let Ok(entries) = std::fs::read_dir(&save_jobs_dir) {
        let mut jobs: Vec<(SystemTime, String, PathBuf)> = entries
            .flatten()
            .filter_map(|e| {
                let path = e.path();
                if !path.is_dir() {
                    return None;
                }
                let mtime = e
                    .metadata()
                    .and_then(|m| m.modified())
                    .unwrap_or(UNIX_EPOCH);
                let name = e.file_name().to_string_lossy().into_owned();
                Some((mtime, name, path))
            })
            .collect();
        jobs.sort_by(|a, b| b.0.cmp(&a.0).then_with(|| b.1.cmp(&a.1)));
        for (_, _, old_dir) in jobs.into_iter().skip(keep_save_jobs) {
            let _ = std::fs::remove_dir_all(&old_dir);
        }
    }
}

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);

#[cfg(unix)]
extern "C" fn handle_signal(_sig: libc::c_int) {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
}

#[cfg(unix)]
fn install_signal_handlers() {
    unsafe {
        libc::signal(libc::SIGINT, handle_signal as *const () as usize);
        libc::signal(libc::SIGTERM, handle_signal as *const () as usize);
    }
}

#[cfg(not(unix))]
fn install_signal_handlers() {}

struct Options {
    domain_id: u32,
    map_root: PathBuf,
    status_file: Option<PathBuf>,
    stop_file: Option<PathBuf>,
    product: String,
    product_session_id: String,
    state_hz: f64,
    cloud_hz: f64,
    map_hz: f64,
    scene_hz: f64,
    snapshot_timeout_s: u64,
    query_enabled: bool,
    eager_layers: bool,
    engine_cfg: LiveEngineConfig,
}

fn env_or(name: &str, fallback: &str) -> String {
    env::var(name)
        .ok()
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| fallback.to_owned())
}

fn resolve_map_root() -> PathBuf {
    if let Ok(val) = env::var("NAV_MAP_DIR") {
        if !val.is_empty() {
            return PathBuf::from(val);
        }
    }
    if let Ok(home) = env::var("HOME").or_else(|_| env::var("USERPROFILE")) {
        if !home.is_empty() {
            return PathBuf::from(home).join("data").join("lingtu").join("maps");
        }
    }
    PathBuf::from("maps")
}

fn parse_options(args: &[String]) -> Result<Option<Options>, String> {
    let domain_id: u32 = env_or(
        "LINGTU_DDS_DOMAIN_ID",
        &env_or("LINGTU_DDS_DOMAIN", &env_or("CYCLONEDDS_DOMAIN_ID", "0")),
    )
    .parse()
    .map_err(|_| "LINGTU_DDS_DOMAIN_ID is invalid".to_owned())?;
    let status_file = env::var("LINGTU_MAPD_STATUS_FILE")
        .ok()
        .filter(|s| !s.is_empty())
        .map(PathBuf::from)
        .or_else(|| {
            env::var("LINGTU_SESSION_ROOT")
                .ok()
                .filter(|s| !s.is_empty())
                .map(|root| PathBuf::from(root).join("mapd.status.json"))
        });
    let stop_file = env::var("LINGTU_MAPD_STOP_FILE")
        .ok()
        .filter(|s| !s.is_empty())
        .map(PathBuf::from);
    let snapshot_timeout_raw: u64 = env_or("LINGTU_MAPD_SNAPSHOT_TIMEOUT_S", "300")
        .parse()
        .map_err(|_| "LINGTU_MAPD_SNAPSHOT_TIMEOUT_S is invalid".to_owned())?;
    let snapshot_timeout_s = if snapshot_timeout_raw == 0 {
        0
    } else {
        snapshot_timeout_raw.max(5)
    };
    let env_f64 = |name: &str| -> Result<Option<f64>, String> {
        match env::var(name).ok().filter(|s| !s.trim().is_empty()) {
            Some(v) => v
                .trim()
                .parse::<f64>()
                .ok()
                .filter(|n| n.is_finite())
                .map(Some)
                .ok_or_else(|| format!("{name} is invalid")),
            None => Ok(None),
        }
    };
    let env_u64 = |name: &str| -> Result<Option<u64>, String> {
        match env::var(name).ok().filter(|s| !s.trim().is_empty()) {
            Some(v) => v
                .trim()
                .parse::<u64>()
                .map(Some)
                .map_err(|_| format!("{name} is invalid")),
            None => Ok(None),
        }
    };
    let env_i32 = |name: &str| -> Result<Option<i32>, String> {
        match env::var(name).ok().filter(|s| !s.trim().is_empty()) {
            Some(v) => v
                .trim()
                .parse::<i32>()
                .map(Some)
                .map_err(|_| format!("{name} is invalid")),
            None => Ok(None),
        }
    };

    let mut engine_cfg = LiveEngineConfig::default();
    if let Some(v) = env_u64("LINGTU_MAPD_MAX_VOXELS")? {
        if v > 0 {
            engine_cfg.max_voxels = v as usize;
        }
    }
    if let Some(v) = env_f64("LINGTU_MAPD_VOXEL_SNAPSHOT_RADIUS_M")? {
        if v > 0.0 {
            engine_cfg.voxel_snapshot_radius_m = v as f32;
        }
    }
    if let Some(v) = env_u64("LINGTU_MAPD_MAX_VOXEL_SNAPSHOT_POINTS")? {
        if v > 0 {
            engine_cfg.max_voxel_snapshot_points = v as usize;
        }
    }
    if let Some(v) = env_f64("LINGTU_MAPD_OCCUPANCY_RESOLUTION_M")? {
        if v > 0.0 {
            engine_cfg.occ_resolution_m = v;
        }
    }
    if let Some(v) = env_i32("LINGTU_MAPD_OCCUPANCY_SIZE_X")? {
        if v >= 4 {
            engine_cfg.occ_size_x = v;
        }
    }
    if let Some(v) = env_i32("LINGTU_MAPD_OCCUPANCY_SIZE_Y")? {
        if v >= 4 {
            engine_cfg.occ_size_y = v;
        }
    }
    if let Some(v) = env_i32("LINGTU_MAPD_OCCUPANCY_SIZE_Z")? {
        if v >= 4 {
            engine_cfg.occ_size_z = v;
        }
    }
    if let Some(v) = env_f64("LINGTU_MAPD_OCCUPANCY_RAY_M")?.or(env_f64("LINGTU_MAPD_MAX_RANGE_M")?) {
        if v > 0.0 {
            engine_cfg.occ_max_ray_range_m = v;
        }
    }
    if let Some(v) = env_f64("LINGTU_MAPD_INFLATION_RADIUS_M")? {
        if v >= 0.0 {
            engine_cfg.occ_inflation_radius_m = v;
        }
    }
    if let Some(v) = env_f64("LINGTU_MAPD_INFLATION_Z_UP_M")? {
        if v >= 0.0 {
            engine_cfg.occ_inflation_z_up_m = v;
        }
    }
    if let Some(v) = env_f64("LINGTU_MAPD_INFLATION_Z_DOWN_M")? {
        if v >= 0.0 {
            engine_cfg.occ_inflation_z_down_m = v;
        }
    }
    if let Some(v) = env_f64("LINGTU_MAPD_OCCUPANCY_P_HIT")? {
        engine_cfg.occ_p_hit = v;
    }
    if let Some(v) = env_f64("LINGTU_MAPD_OCCUPANCY_P_MISS")? {
        engine_cfg.occ_p_miss = v;
    }
    if let Some(v) = env_f64("LINGTU_MAPD_OCCUPANCY_P_MIN")? {
        engine_cfg.occ_p_min = v;
    }
    if let Some(v) = env_f64("LINGTU_MAPD_OCCUPANCY_P_MAX")? {
        engine_cfg.occ_p_max = v;
    }
    if let Some(v) = env_f64("LINGTU_MAPD_OCCUPANCY_P_OCC")? {
        engine_cfg.occ_p_occ = v;
    }
    if let Some(v) = env_f64("LINGTU_MAPD_OCCUPANCY_DECAY_AFTER_S")? {
        if v >= 0.0 {
            engine_cfg.occ_decay_after_s = v;
        }
    }
    if let Some(v) = env_u64("LINGTU_MAPD_MAX_ACCUMULATED_CELLS")? {
        if v > 0 {
            engine_cfg.max_accumulated_cells = v;
        }
    }
    if let Some(v) = env_u64("LINGTU_MAPD_MAX_ACCUMULATED_BLOCKS")? {
        if v > 0 {
            engine_cfg.max_accumulated_blocks = v;
        }
    }

    let mut opts = Options {
        domain_id,
        map_root: resolve_map_root(),
        status_file,
        stop_file,
        product: env_or("LINGTU_PRODUCT", "persistent"),
        product_session_id: env_or("LINGTU_PRODUCT_SESSION_ID", "persistent"),
        state_hz: env_f64("LINGTU_MAPD_STATE_HZ")?.filter(|&v| v > 0.0).unwrap_or(2.0),
        cloud_hz: env_f64("LINGTU_MAPD_CLOUD_HZ")?.filter(|&v| v > 0.0).unwrap_or(10.0),
        map_hz: env_f64("LINGTU_MAPD_MAP_HZ")?.filter(|&v| v > 0.0).unwrap_or(2.0),
        scene_hz: env_f64("LINGTU_MAPD_SCENE_HZ")?.filter(|&v| v > 0.0).unwrap_or(1.0),
        snapshot_timeout_s,
        query_enabled: true,
        eager_layers: env::var("LINGTU_MAPD_EAGER_LAYERS")
            .ok()
            .is_some_and(|v| matches!(v.trim().to_ascii_lowercase().as_str(), "1" | "true" | "yes")),
        engine_cfg,
    };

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
                    "\
mapd [options]
  --domain-id N        Zenoh/DDS domain id (default: 0)
  --map-root PATH      saved-map root directory
  --status-file PATH   atomic readiness/status JSON snapshot
  --stop-file PATH     optional cross-platform graceful stop trigger
  --state-hz HZ        /maps/state publish rate (default: 2.0)
  --cloud-hz HZ        live/voxel/local-collision rate limit (default: 10.0)
  --map-hz HZ          accumulated/occupancy/elevation/esdf rate (default: 2.0)
  --scene-hz HZ        coherent /maps/scene publish rate (default: 1.0)
  --max-range M        occupancy ray max range in meters (default: 12.0)
  --snapshot-timeout-s S snapshot capture timeout seconds (default: 300; 0 disables)
  --disable-query      disable rt/maps/query Zenoh Queryable"
                );
                return Ok(None);
            }
            "--domain-id" | "--domain" => {
                opts.domain_id = next(&mut i)?
                    .parse()
                    .map_err(|_| "--domain-id is invalid".to_owned())?;
            }
            "--map-root" => opts.map_root = PathBuf::from(next(&mut i)?),
            "--status-file" => opts.status_file = Some(PathBuf::from(next(&mut i)?)),
            "--stop-file" => opts.stop_file = Some(PathBuf::from(next(&mut i)?)),
            "--state-hz" => {
                opts.state_hz = next(&mut i)?
                    .parse::<f64>()
                    .map_err(|_| "--state-hz is invalid".to_owned())?
                    .max(0.2);
            }
            "--cloud-hz" => {
                opts.cloud_hz = next(&mut i)?
                    .parse::<f64>()
                    .map_err(|_| "--cloud-hz is invalid".to_owned())?
                    .max(0.5);
            }
            "--map-hz" => {
                opts.map_hz = next(&mut i)?
                    .parse::<f64>()
                    .map_err(|_| "--map-hz is invalid".to_owned())?
                    .max(0.2);
            }
            "--scene-hz" => {
                opts.scene_hz = next(&mut i)?
                    .parse::<f64>()
                    .map_err(|_| "--scene-hz is invalid".to_owned())?
                    .max(0.2);
            }
            "--max-voxels" => {
                opts.engine_cfg.max_voxels = next(&mut i)?
                    .parse::<usize>()
                    .map_err(|_| "--max-voxels is invalid".to_owned())?
                    .max(1024);
            }
            "--max-voxel-snapshot-points" => {
                opts.engine_cfg.max_voxel_snapshot_points = next(&mut i)?
                    .parse::<usize>()
                    .map_err(|_| "--max-voxel-snapshot-points is invalid".to_owned())?
                    .max(256);
            }
            "--voxel-snapshot-radius" => {
                opts.engine_cfg.voxel_snapshot_radius_m = next(&mut i)?
                    .parse::<f32>()
                    .map_err(|_| "--voxel-snapshot-radius is invalid".to_owned())?
                    .max(1.0);
            }
            "--min-range" => {
                let v: f64 = next(&mut i)?
                    .parse()
                    .map_err(|_| "--min-range is invalid".to_owned())?;
                if !v.is_finite() || v < 0.0 {
                    return Err("--min-range is invalid".to_owned());
                }
            }
            "--max-range" => {
                let v: f64 = next(&mut i)?
                    .parse()
                    .map_err(|_| "--max-range is invalid".to_owned())?;
                if !v.is_finite() || v <= 0.0 {
                    return Err("--max-range is invalid".to_owned());
                }
                opts.engine_cfg.occ_max_ray_range_m = v;
            }
            "--decay-ms" | "--stale-ms" => {
                let _: u64 = next(&mut i)?
                    .parse()
                    .map_err(|_| format!("{a} is invalid"))?;
            }
            "--snapshot-timeout-s" => {
                let v: u64 = next(&mut i)?
                    .parse()
                    .map_err(|_| "--snapshot-timeout-s is invalid".to_owned())?;
                opts.snapshot_timeout_s = if v == 0 { 0 } else { v.max(5) };
            }
            "--disable-query" => opts.query_enabled = false,
            "--query-socket" | "--max-points" => {
                let _ = next(&mut i)?;
            }
            other => return Err(format!("unknown option: {other}")),
        }
        i += 1;
    }
    Ok(Some(opts))
}

fn now_unix_time() -> (i32, u32) {
    let dur = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default();
    (dur.as_secs() as i32, dur.subsec_nanos())
}

fn new_boot_id() -> String {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0);
    format!("mapd-rs-{}-{nanos:x}", std::process::id())
}

fn publish_cdr_shm<T: CdrEncode>(
    pub_: &BusPublisher,
    value: &T,
    attempts: &mut u64,
    failures: &mut u64,
) -> bool {
    let encoded_len = value.encoded_cdr_len();
    *attempts += 1;
    let res = pub_.publish_in_place(encoded_len, 0, |buf: &mut [u8]| {
        let _ = value.encode_cdr_into_slice(buf);
    });
    if res.is_err() {
        *failures += 1;
        false
    } else {
        true
    }
}

#[cfg(target_os = "linux")]
fn now_boottime_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe {
        if libc::clock_gettime(libc::CLOCK_BOOTTIME, &mut ts) == 0
            && ts.tv_sec >= 0
            && ts.tv_nsec >= 0
        {
            return (ts.tv_sec as u64)
                .saturating_mul(1_000_000_000)
                .saturating_add(ts.tv_nsec as u64);
        }
    }
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

#[cfg(windows)]
fn now_boottime_ns() -> u64 {
    extern "system" {
        fn QueryPerformanceCounter(lp_performance_count: *mut i64) -> i32;
        fn QueryPerformanceFrequency(lp_frequency: *mut i64) -> i32;
    }
    let mut counter: i64 = 0;
    let mut freq: i64 = 0;
    unsafe {
        if QueryPerformanceCounter(&mut counter) != 0
            && QueryPerformanceFrequency(&mut freq) != 0
            && counter > 0
            && freq > 0
        {
            let ticks = counter as u64;
            let tps = freq as u64;
            return (ticks / tps)
                .saturating_mul(1_000_000_000)
                .saturating_add((((ticks % tps) as u128) * 1_000_000_000 / (tps as u128)) as u64);
        }
    }
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

#[cfg(not(any(windows, target_os = "linux")))]
fn now_boottime_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

#[allow(clippy::too_many_arguments)]
fn status_snapshot_json(
    running: bool,
    boot_id: &str,
    product: &str,
    product_session_id: &str,
    stats: &LiveEngineStats,
    active_map_id: &str,
    domain_id: u32,
    dds_received: u64,
    dds_decoded: u64,
    last_cloud_gen: u64,
    cloud_current: bool,
    last_map_gen: u64,
    last_scene_gen: u64,
    write_attempts: u64,
    write_failures: u64,
    shm: PublisherStats,
    terrain_live_cells: usize,
    terrain_persistent_cells: usize,
) -> serde_json::Value {
    let publications_ready = stats.live && last_cloud_gen > 0;
    let current_generation_published = stats.live && cloud_current;
    let ready = running
        && stats.live
        && stats.observation_sequence > 0
        && stats.generation > 0
        && publications_ready
        && current_generation_published;
    let status = if !running {
        "stopped"
    } else if ready {
        "ready"
    } else {
        "waiting_for_observation"
    };
    let mut payload = json!({
        "schema_version": "lingtu.maps.runtime.v1",
        "process": "mapd",
        "runtime": "rust",
        "native_product": {
            "product": product,
            "product_session_id": product_session_id,
        },
        "ready": ready,
        "status": status,
        "domain_id": domain_id,
        "boottime_ns": now_boottime_ns(),
        "producer_boot_id": boot_id,
        "active_map_id": active_map_id,
        "running": running,
        "live": stats.live,
        "capacity_limited": stats.capacity_limited,
        "required_publications_ready": publications_ready,
        "current_generation_published": current_generation_published,
        "state_published_generation": stats.generation,
        "realtime_clouds_published_generation": last_cloud_gen,
        "map_layers_published_generation": last_map_gen,
        "scene_published_generation": last_scene_gen,
        "reset_epoch": stats.reset_epoch,
        "observation_sequence": stats.observation_sequence,
        "generation": stats.generation,
        "accepted_observations": stats.accepted_observations,
        "processed_observations": stats.processed_observations,
        "dds_received": dds_received,
        "dds_decoded": dds_decoded,
        "dds_unhealthy_writers": 0,
        "engine_error": stats.last_error,
        "input_error": "",
        "output_error": "",
        "live_points": stats.live_points,
        "voxel_cells": stats.voxel_cells,
        "accumulated_cells": stats.accumulated_cells,
        "dds_write_attempts": write_attempts,
        "dds_write_failures": write_failures,
        "rss_bytes": process_rss_bytes(),
        "shm": {
            "published": shm.shm_published,
            "heap_fallback": shm.heap_fallback,
            "alloc_failed": shm.shm_alloc_failed,
        },
    });
    payload["accumulated_capacity_rejections"] = json!(stats.capacity_rejections);
    payload["last_capacity_rejections"] = json!(stats.last_capacity_rejections);
    payload["terrain_live_cells"] = json!(terrain_live_cells);
    payload["terrain_persistent_cells"] = json!(terrain_persistent_cells);
    payload
}

#[allow(clippy::too_many_arguments)]
fn write_status_snapshot(
    path: &PathBuf,
    running: bool,
    boot_id: &str,
    product: &str,
    product_session_id: &str,
    stats: &LiveEngineStats,
    active_map_id: &str,
    domain_id: u32,
    dds_received: u64,
    dds_decoded: u64,
    last_cloud_gen: u64,
    cloud_current: bool,
    last_map_gen: u64,
    last_scene_gen: u64,
    write_attempts: u64,
    write_failures: u64,
    shm: PublisherStats,
    terrain_live_cells: usize,
    terrain_persistent_cells: usize,
) {
    let payload = status_snapshot_json(
        running,
        boot_id,
        product,
        product_session_id,
        stats,
        active_map_id,
        domain_id,
        dds_received,
        dds_decoded,
        last_cloud_gen,
        cloud_current,
        last_map_gen,
        last_scene_gen,
        write_attempts,
        write_failures,
        shm,
        terrain_live_cells,
        terrain_persistent_cells,
    );
    let _ = write_text_atomic(path, &format!("{payload}\n"));
}

fn main() -> ExitCode {
    if let Some(stem) = env::args_os()
        .next()
        .as_deref()
        .and_then(|a| std::path::Path::new(a).file_stem())
        .and_then(|s| s.to_str())
    {
        if stem == "lingtu-mapctl" {
            return mapctl_bin::run_cli();
        }
    }
    install_signal_handlers();
    let args: Vec<String> = env::args().skip(1).collect();
    let opts = match parse_options(&args) {
        Ok(Some(o)) => o,
        Ok(None) => return ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("mapd: {e}");
            return ExitCode::from(1);
        }
    };

    if let Err(e) = run_daemon(opts) {
        eprintln!("mapd: {e}");
        return ExitCode::from(1);
    }
    ExitCode::SUCCESS
}

fn run_daemon(opts: Options) -> Result<(), String> {
    let store = MapStore::new(&opts.map_root)?;
    let boot_id = new_boot_id();
    let session = BusSession::open(opts.domain_id as i32, None)?;
    let mut engine = LiveMapEngine::new(opts.engine_cfg)?;

    let activation = Arc::new(Mutex::new(ActivationCoordinator::new(store.clone())));
    let save_coord = Arc::new(Mutex::new(SaveCoordinator::new(
        store.clone(),
        SaveCoordinatorConfig {
            product: opts.product.clone(),
            product_session_id: opts.product_session_id.clone(),
            save_patches: true,
            snapshot_timeout_ms: opts.snapshot_timeout_s.saturating_mul(1000),
        },
    )));
    let service = Arc::new(MapsService::new(store));
    cleanup_stale_save_artifacts(&opts.map_root, STARTUP_KEEP_SAVE_JOBS);
    let query_seq = Arc::new(AtomicU64::new(1));

    // Subscriptions
    let act_req_sub = session.declare_typed_subscriber::<msg::MapActivationRequest>(
        topics::MAPS_ACTIVATION_REQUEST.wire_key,
        topics::MAPS_ACTIVATION_REQUEST.qos,
    )?;
    let obs_sub = session.declare_typed_subscriber::<msg::MapObservation>(
        topics::MAP_OBSERVATION.wire_key,
        topics::MAP_OBSERVATION.qos,
    )?;
    let snap_ack_sub = session.declare_typed_subscriber::<msg::SlamMapSnapshotAck>(
        topics::SLAM_MAP_SNAPSHOT_ACK.wire_key,
        topics::SLAM_MAP_SNAPSHOT_ACK.qos,
    )?;
    let terrain_sub = session.declare_subscriber(
        "rt/perception/semantic_terrain",
        QosProfile::Default,
    )?;
    let glass_planes_sub = session.declare_subscriber(
        "rt/nav/glass_planes",
        QosProfile::Default,
    )?;
    let odom_sub = session.declare_typed_subscriber::<msg::Odometry>(
        topics::ODOMETRY.wire_key,
        topics::ODOMETRY.qos,
    )?;
    let gnss_sub = session.declare_typed_subscriber::<msg::GnssFix>(
        topics::GNSS_FIX.wire_key,
        topics::GNSS_FIX.qos,
    )?;
    let depth_sub = session.declare_typed_subscriber::<msg::Image>(
        topics::CAMERA_DEPTH.wire_key,
        topics::CAMERA_DEPTH.qos,
    )?;
    let cam_info_sub = session.declare_typed_subscriber::<msg::CameraInfo>(
        topics::CAMERA_INFO.wire_key,
        topics::CAMERA_INFO.qos,
    )?;
    let mut session_glass_planes = lingtu_maps_rt::save_coord::SessionGlassPlanes::new();
    let mut session_capture =
        SessionCaptureBuffer::new(opts.map_root.join(".live_capture").join(&boot_id));
    let mut last_glass_reset_epoch = engine.stats().reset_epoch;

    // Publishers
    let terrain_pub = session.declare_publisher(
        "rt/maps/terrain_semantics",
        QosProfile::MapGrid,
    )?;
    let act_ack_pub = session.declare_typed_publisher::<msg::MapActivationAck>(
        topics::MAPS_ACTIVATION_ACK.wire_key,
        topics::MAPS_ACTIVATION_ACK.qos,
    )?;
    let snap_req_pub = session.declare_typed_publisher::<msg::SlamMapSnapshotRequest>(
        topics::SLAM_MAP_SNAPSHOT_REQUEST.wire_key,
        topics::SLAM_MAP_SNAPSHOT_REQUEST.qos,
    )?;
    let state_pub = session.declare_typed_publisher::<msg::MapRuntimeState>(
        topics::MAPS_STATE.wire_key,
        topics::MAPS_STATE.qos,
    )?;
    let live_cloud_pub = session.declare_publisher(
        topics::MAPS_LIVE_CLOUD.wire_key,
        topics::MAPS_LIVE_CLOUD.qos,
    )?;
    let voxel_cloud_pub = session.declare_publisher(
        topics::MAPS_VOXEL_CLOUD.wire_key,
        topics::MAPS_VOXEL_CLOUD.qos,
    )?;
    let collision_pub = session.declare_publisher(
        topics::MAPS_LOCAL_COLLISION.wire_key,
        topics::MAPS_LOCAL_COLLISION.qos,
    )?;
    let accum_cloud_pub = session.declare_publisher(
        topics::MAPS_ACCUMULATED_CLOUD.wire_key,
        topics::MAPS_ACCUMULATED_CLOUD.qos,
    )?;
    let occupancy_pub = session.declare_publisher(
        topics::MAPS_OCCUPANCY.wire_key,
        topics::MAPS_OCCUPANCY.qos,
    )?;
    let esdf_pub = session.declare_publisher(
        topics::MAPS_ESDF.wire_key,
        topics::MAPS_ESDF.qos,
    )?;
    let scene_pub = session.declare_publisher(
        topics::MAPS_SCENE.wire_key,
        topics::MAPS_SCENE.qos,
    )?;

    let _queryable = if opts.query_enabled {
        let svc = Arc::clone(&service);
        let act = Arc::clone(&activation);
        let sc = Arc::clone(&save_coord);
        let seq = Arc::clone(&query_seq);
        let boot = boot_id.clone();
        Some(session.declare_queryable("rt/maps/query", move |_key, payload| {
            let req_text = std::str::from_utf8(payload)
                .map_err(|_| "request payload must be UTF-8 JSON".to_owned())?;
            let mut handler =
                |op: &str, map_id: &str, caller: &str, reason: &str| -> Result<String, String> {
                    if op != "stage" && op != "clear" {
                        return Err(format!("unsupported activation operation: {op}"));
                    }
                    if op == "stage" && map_id.is_empty() {
                        return Err("map_id is required for stage".into());
                    }
                    let req_id = format!("zenoh-activate-{}", seq.fetch_add(1, Ordering::Relaxed));
                    let mut guard = act.lock().unwrap_or_else(|e| e.into_inner());
                    let res = match (|| -> Result<ActivationResult, String> {
                        let mut r = if op == "stage" {
                            guard.prepare_stage(map_id)?
                        } else {
                            guard.prepare_clear()?
                        };
                        r.request_id = req_id.clone();
                        r.caller = caller.to_owned();
                        r.reason = reason.to_owned();
                        let mut out = guard.execute(&r);
                        out.producer_boot_id = boot.clone();
                        Ok(out)
                    })() {
                        Ok(r) => r,
                        Err(e) => ActivationResult {
                            request_id: req_id,
                            operation: if op == "stage" {
                                ActivationOperation::Stage
                            } else {
                                ActivationOperation::Clear
                            },
                            accepted: false,
                            message: e,
                            changed: false,
                            target: Default::default(),
                            previous: Default::default(),
                            active: guard.active_identity(),
                            producer_boot_id: boot.clone(),
                        },
                    };
                    Ok(format_activation_result_json(&res, op, false))
                };
            let reply =
                dispatch_query_json_shared(&svc, Some(sc.as_ref()), req_text, Some(&mut handler));
            Ok(reply.into_bytes())
        })?)
    } else {
        None
    };

    let mut dds_received = 0u64;
    let mut dds_decoded = 0u64;
    let mut write_attempts = 0u64;
    let mut write_failures = 0u64;
    let mut last_cloud_gen = 0u64;
    let mut last_map_gen = 0u64;
    let mut last_scene_gen = 0u64;
    let mut terrain_sent_gen = 0u64;
    let mut live_sent_gen = 0u64;
    let mut voxel_sent_gen = 0u64;
    let mut col_sent_gen = 0u64;
    let mut accum_sent_gen = 0u64;
    let mut occ_sent_gen = 0u64;
    let mut esdf_sent_gen = 0u64;
    let mut scene_sent_gen = 0u64;

    let mut act_cache: HashMap<String, (ActivationRequest, ActivationResult)> = HashMap::new();
    let mut act_order: VecDeque<String> = VecDeque::new();

    let state_period = Duration::from_secs_f64(1.0 / opts.state_hz);
    let cloud_period = Duration::from_secs_f64(1.0 / opts.cloud_hz);
    let map_period = Duration::from_secs_f64(1.0 / opts.map_hz);
    let scene_period = Duration::from_secs_f64(1.0 / opts.scene_hz);
    let mut next_state = Instant::now();
    let mut next_cloud = Instant::now();
    let mut next_map = Instant::now();
    let mut next_scene = Instant::now();
    let mut next_terrain = Instant::now();
    let mut next_terrain_decay = Instant::now() + Duration::from_secs(5);
    let mut last_cloud_publish_at: Option<Instant> = None;
    // Observations advance the generation faster than cloud_hz publishes it, so a
    // cloud published within this window still counts as current instead of
    // flapping readiness between every throttled publish.
    let cloud_current_window = cloud_period.mul_f64(2.0) + Duration::from_millis(50);
    let mut commit_handles: Vec<thread::JoinHandle<()>> = Vec::new();

    while !STOP_REQUESTED.load(Ordering::Relaxed) {
        if let Some(ref stop_path) = opts.stop_file {
            if stop_path.exists() {
                break;
            }
        }

        commit_handles.retain(|h| !h.is_finished());

        // 1. Drain outbound SaveMap SLAM snapshot requests & inbound SLAM snapshot ACKs.
        let mut archived_commits = Vec::new();
        let mut fresh_commits = Vec::new();
        {
            let mut sc = save_coord.lock().unwrap_or_else(|e| e.into_inner());
            sc.expire_timed_out_snapshots();
            sc.retry_pending_snapshots();
            for req in sc.drain_outbound_requests() {
                write_attempts += 1;
                if let Err(err) = snap_req_pub.publish(&req) {
                    write_failures += 1;
                    sc.fail_outbound_request(
                        &req.request_id,
                        &format!("failed to publish SLAM snapshot request: {err}"),
                    );
                }
            }
            archived_commits.extend(sc.drain_pending_commits());
            while let Ok(Some((ack, _))) = snap_ack_sub.take() {
                if let Some(work) = sc.handle_snapshot_ack_async(&ack) {
                    fresh_commits.push(work);
                }
            }
        }
        let pending_commits = prepare_commit_batch(
            archived_commits,
            fresh_commits,
            &engine,
            &session_glass_planes.snapshot(),
            &session_capture,
        );
        for work in pending_commits {
            let sc_clone = Arc::clone(&save_coord);
            commit_handles.push(thread::spawn(move || {
                let job_id = work.job_id.clone();
                let res = match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    run_commit_work_with_progress(&work, |phase, progress, msg| {
                        let mut sc = sc_clone.lock().unwrap_or_else(|e| e.into_inner());
                        sc.update_job_phase(&job_id, phase, progress, msg);
                    })
                })) {
                    Ok(r) => r,
                    Err(_) => Err("save_commit_worker_panicked".to_owned()),
                };
                let mut sc = sc_clone.lock().unwrap_or_else(|e| e.into_inner());
                let _ = sc.finish_commit_job(&work.job_id, res);
            }));
        }

        // 2. Drain Zenoh activation requests with 128-entry idempotency cache.
        while let Ok(Some((wire_req, _))) = act_req_sub.take() {
            let Ok(req) = ActivationRequest::from_wire(&wire_req) else {
                continue;
            };
            if let Some((prev_req, prev_res)) = act_cache.get(&req.request_id) {
                if prev_req == &req {
                    let _ = act_ack_pub.publish(&prev_res.to_wire());
                } else {
                    let active = activation
                        .lock()
                        .unwrap_or_else(|e| e.into_inner())
                        .active_identity();
                    let conflict = ActivationResult {
                        request_id: req.request_id,
                        operation: req.operation,
                        accepted: false,
                        message: "request_id_conflict".into(),
                        changed: false,
                        target: req.target,
                        previous: req.previous,
                        active,
                        producer_boot_id: boot_id.clone(),
                    };
                    let _ = act_ack_pub.publish(&conflict.to_wire());
                }
                continue;
            }
            let mut result = activation
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .execute(&req);
            result.producer_boot_id = boot_id.clone();
            let _ = act_ack_pub.publish(&result.to_wire());
            act_order.push_back(req.request_id.clone());
            act_cache.insert(req.request_id.clone(), (req, result));
            if act_order.len() > ACTIVATION_CACHE_SIZE {
                if let Some(evicted) = act_order.pop_front() {
                    act_cache.remove(&evicted);
                }
            }
        }

        // 3. Ingest latest MapObservation into LiveMapEngine (decoding newest only,
        // and updating only spatial layers that have matching subscribers unless eager).
        if let Ok(Some((obs, _, drained))) = obs_sub.take_latest() {
            dds_received += drained as u64;
            dds_decoded += 1;
            let mask = if opts.eager_layers {
                LiveIngestMask::ALL
            } else {
                let has_scene = scene_pub.has_matching_subscribers();
                let voxel = has_scene || voxel_cloud_pub.has_matching_subscribers();
                let occupancy = has_scene
                    || collision_pub.has_matching_subscribers()
                    || occupancy_pub.has_matching_subscribers()
                    || esdf_pub.has_matching_subscribers();
                let accumulated = has_scene || accum_cloud_pub.has_matching_subscribers();
                let decode_points =
                    voxel || occupancy || accumulated || live_cloud_pub.has_matching_subscribers();
                LiveIngestMask {
                    decode_points,
                    voxel,
                    occupancy,
                    accumulated,
                }
            };
            engine.ingest_observation_masked(&obs, mask);
            session_capture.ingest_map_observation(&obs);
        }
        while let Some(sample) = terrain_sub.take() {
            let _ = engine.ingest_terrain_observation(&sample.as_bytes());
        }
        let cur_reset_epoch = engine.stats().reset_epoch;
        if cur_reset_epoch != last_glass_reset_epoch {
            if !engine.stats().last_reset_was_loop_closure {
                session_glass_planes.clear();
                session_capture.reset();
            }
            last_glass_reset_epoch = cur_reset_epoch;
        }
        while let Some(sample) = glass_planes_sub.take() {
            session_glass_planes.ingest_json(&sample.as_bytes());
        }
        if let Ok(Some((odom, _, _))) = odom_sub.take_latest() {
            session_capture.ingest_odom(&odom);
        }
        if let Ok(Some((info, _, _))) = cam_info_sub.take_latest() {
            session_capture.ingest_camera_info(&info);
        }
        while let Ok(Some((fix, _))) = gnss_sub.take() {
            session_capture.ingest_gnss_fix(&fix);
        }
        if let Ok(Some((depth_img, _, _))) = depth_sub.take_latest() {
            if let Err(err) = session_capture.ingest_depth_image(&depth_img) {
                eprintln!("mapd: depth keyframe capture warning: {err}");
            }
        }

        let now = Instant::now();
        if now >= next_terrain_decay {
            if engine.terrain_live_len() > 0 {
                engine.decay_terrain_live(0.92, 16);
            }
            next_terrain_decay = now + Duration::from_secs(5);
        }
        let gen = engine.stats().generation;

        // 3b. Publish live 3D terrain semantics snapshot when changed.
        let terrain_gen = engine.terrain_live_generation();
        if terrain_gen > 0 && terrain_gen != terrain_sent_gen && now >= next_terrain {
            if terrain_pub.has_matching_subscribers() {
                let snap_bytes = engine.encode_terrain_live_snapshot();
                write_attempts += 1;
                if terrain_pub.publish_bytes(&snap_bytes).is_ok() {
                    terrain_sent_gen = terrain_gen;
                } else {
                    write_failures += 1;
                }
            }
            next_terrain = now + map_period;
        }

        // 4. Publish realtime clouds + local collision at cloud_hz when matched (plus late-joiner catch-up).
        if gen > 0 {
            let due_cloud = gen != last_cloud_gen && now >= next_cloud;
            if due_cloud || gen == last_cloud_gen {
                let want_live = live_sent_gen != gen && live_cloud_pub.has_matching_subscribers();
                let want_voxel = voxel_sent_gen != gen && voxel_cloud_pub.has_matching_subscribers();
                let want_col = engine.is_occupancy_allocated()
                    && col_sent_gen != gen
                    && collision_pub.has_matching_subscribers();
                let ok1 = if want_live {
                    let live_cloud = engine.build_live_cloud();
                    let ok = publish_cdr_shm(&live_cloud_pub, &live_cloud, &mut write_attempts, &mut write_failures);
                    if ok {
                        live_sent_gen = gen;
                    }
                    ok
                } else {
                    true
                };
                let ok2 = if want_voxel {
                    let voxel_cloud = engine.build_voxel_cloud();
                    let ok = publish_cdr_shm(&voxel_cloud_pub, &voxel_cloud, &mut write_attempts, &mut write_failures);
                    if ok {
                        voxel_sent_gen = gen;
                    }
                    ok
                } else {
                    true
                };
                let ok3 = if want_col {
                    let collision = engine.build_local_collision();
                    let ok = publish_cdr_shm(&collision_pub, &collision, &mut write_attempts, &mut write_failures);
                    if ok {
                        col_sent_gen = gen;
                    }
                    ok
                } else {
                    true
                };
                if due_cloud {
                    if ok1 && ok2 && ok3 {
                        last_cloud_gen = gen;
                        last_cloud_publish_at = Some(now);
                    }
                    next_cloud = now + cloud_period;
                }
            }
        }

        // 5. Publish accumulated cloud + selective 2D occupancy/ESDF at map_hz when matched.
        if gen > 0 {
            let due_map = gen != last_map_gen && now >= next_map;
            if due_map || gen == last_map_gen {
                let occ_ready = engine.is_occupancy_allocated();
                let want_accum = accum_sent_gen != gen && accum_cloud_pub.has_matching_subscribers();
                let want_occ = occ_ready && occ_sent_gen != gen && occupancy_pub.has_matching_subscribers();
                let want_esdf = occ_ready && esdf_sent_gen != gen && esdf_pub.has_matching_subscribers();
                let ok1 = if want_accum {
                    let accum = engine.build_accumulated_cloud();
                    let ok = publish_cdr_shm(&accum_cloud_pub, &accum, &mut write_attempts, &mut write_failures);
                    if ok {
                        accum_sent_gen = gen;
                    }
                    ok
                } else {
                    true
                };
                // Skip /maps/elevation publishing: RollingOccupancyGrid does not compute elevation.
                let (occ, _elev, esdf) = engine.build_map_grids_selective(want_occ, false, want_esdf);
                let ok2 = if let Some(ref grid) = occ {
                    let ok = publish_cdr_shm(&occupancy_pub, grid, &mut write_attempts, &mut write_failures);
                    if ok {
                        occ_sent_gen = gen;
                    }
                    ok
                } else {
                    true
                };
                let ok3 = if let Some(ref grid) = esdf {
                    let ok = publish_cdr_shm(&esdf_pub, grid, &mut write_attempts, &mut write_failures);
                    if ok {
                        esdf_sent_gen = gen;
                    }
                    ok
                } else {
                    true
                };
                if due_map {
                    if ok1 && ok2 && ok3 {
                        last_map_gen = gen;
                    }
                    next_map = now + map_period;
                }
            }
        }

        // 6. Publish coherent MapScene at scene_hz when matched.
        if gen > 0 {
            let due_scene = gen != last_scene_gen && now >= next_scene;
            if due_scene || gen == last_scene_gen {
                let ok = if scene_sent_gen != gen && scene_pub.has_matching_subscribers() {
                    let scene = engine.build_scene(&boot_id);
                    let ok = publish_cdr_shm(&scene_pub, &scene, &mut write_attempts, &mut write_failures);
                    if ok {
                        scene_sent_gen = gen;
                    }
                    ok
                } else {
                    true
                };
                if due_scene {
                    if ok {
                        last_scene_gen = gen;
                    }
                    next_scene = now + scene_period;
                }
            }
        }

        // 7. Publish /maps/state + atomic status file at state_hz.
        if now >= next_state {
            let stats = engine.stats();
            let cloud_current = last_cloud_gen > 0
                && (last_cloud_gen == stats.generation
                    || last_cloud_publish_at
                        .is_some_and(|at| now.duration_since(at) <= cloud_current_window));
            let active_id = activation
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .active_identity();
            let (sec, nanosec) = now_unix_time();
            let state_msg = msg::MapRuntimeState {
                header: msg::Header {
                    stamp: msg::Time { sec, nanosec },
                    frame_id: "map".into(),
                },
                producer_boot_id: boot_id.clone(),
                active_map: active_id.to_wire(),
                running: true,
                live: stats.live,
                reset_epoch: stats.reset_epoch,
                observation_sequence: stats.observation_sequence,
                generation: stats.generation,
                accepted_observations: stats.accepted_observations,
                processed_observations: stats.processed_observations,
                epoch_resets: stats.epoch_resets,
                live_points: stats.live_points,
                voxel_cells: stats.voxel_cells,
                accumulated_cells: stats.accumulated_cells,
                accumulated_capacity_rejections: stats.capacity_rejections,
                capacity_limited: stats.capacity_limited,
                pose_quality: stats.pose_quality,
                pose_state: stats.pose_state.clone(),
                pose_reason: stats.pose_reason.clone(),
                dds_write_attempts: write_attempts,
                dds_write_failures: write_failures,
                required_publications_ready: stats.live && last_cloud_gen > 0,
                current_generation_published: stats.live && cloud_current,
                state_published_generation: stats.generation,
                realtime_clouds_published_generation: last_cloud_gen,
                map_layers_published_generation: last_map_gen,
                scene_published_generation: last_scene_gen,
                engine_error: stats.last_error.clone(),
                ..Default::default()
            };
            write_attempts += 1;
            if state_pub.publish(&state_msg).is_err() {
                write_failures += 1;
            }
            if let Some(ref status_path) = opts.status_file {
                let shm = sum_publisher_stats(&[
                    live_cloud_pub.stats(),
                    voxel_cloud_pub.stats(),
                    collision_pub.stats(),
                    accum_cloud_pub.stats(),
                    occupancy_pub.stats(),
                    esdf_pub.stats(),
                    scene_pub.stats(),
                ]);
                write_status_snapshot(
                    status_path,
                    true,
                    &boot_id,
                    &opts.product,
                    &opts.product_session_id,
                    stats,
                    &active_id.map_id,
                    opts.domain_id,
                    dds_received,
                    dds_decoded,
                    last_cloud_gen,
                    cloud_current,
                    last_map_gen,
                    last_scene_gen,
                    write_attempts,
                    write_failures,
                    shm,
                    engine.terrain_live_len(),
                    engine.terrain_persistent_len(),
                );
            }
            next_state = now + state_period;
        }

        thread::sleep(Duration::from_millis(5));
    }

    for handle in commit_handles {
        let _ = handle.join();
    }
    session_capture.cleanup_session_dir();

    if let Some(ref status_path) = opts.status_file {
        let active_id = activation
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .active_identity();
        let shm = sum_publisher_stats(&[
            live_cloud_pub.stats(),
            voxel_cloud_pub.stats(),
            collision_pub.stats(),
            accum_cloud_pub.stats(),
            occupancy_pub.stats(),
            esdf_pub.stats(),
            scene_pub.stats(),
        ]);
        write_status_snapshot(
            status_path,
            false,
            &boot_id,
            &opts.product,
            &opts.product_session_id,
            engine.stats(),
            &active_id.map_id,
            opts.domain_id,
            dds_received,
            dds_decoded,
            last_cloud_gen,
            false,
            last_map_gen,
            last_scene_gen,
            write_attempts,
            write_failures,
            shm,
            engine.terrain_live_len(),
            engine.terrain_persistent_len(),
        );
    }
    Ok(())
}

// Attach live persistent terrain semantics, online confirmed glass planes, and live
// depth/GNSS/camera capture snapshots only to fresh snapshot ACK commits; archived
// reoptimize/retry/process commits preserve prior state.
fn prepare_commit_batch(
    archived: Vec<SaveCommitWork>,
    mut fresh: Vec<SaveCommitWork>,
    engine: &LiveMapEngine,
    session_glass: &[lingtu_map_core_rs::dufo::ExternalGlassPlane],
    session_capture: &SessionCaptureBuffer,
) -> Vec<SaveCommitWork> {
    if !fresh.is_empty() {
        let persistent_terrain = engine.snapshot_terrain_persistent();
        for work in &mut fresh {
            work.terrain_semantics = persistent_terrain.clone();
            work.external_glass_planes = session_glass.to_vec();
            match session_capture.snapshot_into_capture_dir(&work.capture_dir) {
                Ok(snap) => work.capture_bundle = Some(snap),
                Err(err) => {
                    eprintln!(
                        "mapd: failed to snapshot capture bundle for '{}': {err}",
                        work.map_id
                    );
                }
            }
        }
    }
    let mut batch = archived;
    batch.extend(fresh);
    batch
}

#[cfg(test)]
mod tests {
    use super::{
        cleanup_stale_save_artifacts, parse_options, prepare_commit_batch, status_snapshot_json,
        LiveEngineConfig, LiveEngineStats, LiveMapEngine, MapStore, PublisherStats, SaveCommitWork,
    };

    #[test]
    fn parse_mujoco_range_flags() {
        let args: Vec<String> = [
            "--min-range",
            "0.1",
            "--max-range",
            "12.0",
            "--decay-ms",
            "250",
            "--stale-ms",
            "1000",
        ]
        .iter()
        .map(|s| (*s).to_owned())
        .collect();
        let opts = parse_options(&args)
            .expect("valid MuJoCo range flags")
            .expect("options parsed");
        assert!((opts.engine_cfg.occ_max_ray_range_m - 12.0).abs() < f64::EPSILON);

        for bad in [
            ["--min-range", "-0.1"],
            ["--max-range", "0"],
            ["--max-range", "-1.0"],
        ] {
            let bad_args: Vec<String> = bad.iter().map(|s| (*s).to_owned()).collect();
            assert!(parse_options(&bad_args).is_err(), "expected error for {bad:?}");
        }
    }

    // Status JSON must expose capacity_limited and accumulated rejection counters.
    #[test]
    fn status_reports_capacity_limit() {
        let stats = LiveEngineStats {
            live: true,
            reset_epoch: 1,
            observation_sequence: 5,
            generation: 5,
            accumulated_cells: 600_000,
            capacity_rejections: 120,
            last_capacity_rejections: 15,
            capacity_limited: true,
            ..Default::default()
        };
        let payload = status_snapshot_json(
            true,
            "boot-1",
            "map",
            "sess-1",
            &stats,
            "",
            0,
            5,
            5,
            5,
            true,
            5,
            5,
            10,
            0,
            PublisherStats::default(),
            0,
            0,
        );
        assert_eq!(payload["capacity_limited"], true);
        assert_eq!(payload["accumulated_capacity_rejections"], 120);
        assert_eq!(payload["last_capacity_rejections"], 15);
    }

    // Archived reoptimize/retry/process commits must not be clobbered by live terrain semantics,
    // whereas fresh snapshot ACK commits capture the live session's persistent terrain grid.
    #[test]
    fn archived_commit_keeps_terrain() {
        use std::fs;
        use std::sync::atomic::AtomicBool;
        use std::sync::Arc;
        use std::time::{SystemTime, UNIX_EPOCH};

        use lingtu_map_core_rs::common::LtMapPointXyz;
        use lingtu_map_core_rs::pcd::write_binary_xyz_pcd_file;
        use lingtu_map_core_rs::terrain_semantics::{
            encode_observation, read_terrain_semantics, write_terrain_semantics_atomic,
            TerrainSample, TerrainSemanticsGrid, TERRAIN_SEMANTICS_FILENAME,
        };
        use lingtu_maps_rt::save_coord::run_commit_work;

        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        let tmp = std::env::temp_dir().join(format!(
            "lingtu_mapd_terrain_batch_{}_{nanos}",
            std::process::id()
        ));
        let store = MapStore::new(tmp.join("store")).unwrap();
        let pts = [
            LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 1.0, y: 0.0, z: 0.0 },
        ];

        // Seed archived map with its own terrain_semantics.bin (risk = 215).
        let arch_dir = store.map_path("archived_site").unwrap();
        fs::create_dir_all(&arch_dir).unwrap();
        write_binary_xyz_pcd_file(&arch_dir.join("map.pcd"), &pts).unwrap();
        let mut archived_grid = TerrainSemanticsGrid::new(0.15, 0.35, 10_000);
        archived_grid.ingest_samples(&[TerrainSample {
            x: 1.0,
            y: 0.0,
            z: 0.0,
            risk: 215,
            steppable: 20,
            preferred: 0,
            weight: 100,
        }]);
        write_terrain_semantics_atomic(
            &arch_dir.join(TERRAIN_SEMANTICS_FILENAME),
            &archived_grid,
        )
        .unwrap();

        // Populate live engine with different session terrain semantics (risk = 45).
        let mut engine = LiveMapEngine::new(LiveEngineConfig::default()).unwrap();
        let live_obs = encode_observation(
            &[TerrainSample {
                x: 1.0,
                y: 0.0,
                z: 0.0,
                risk: 45,
                steppable: 240,
                preferred: 200,
                weight: 100,
            }],
            1_000_000,
            0.15,
        );
        engine.ingest_terrain_observation(&live_obs).unwrap();

        let cap_arch = tmp.join("cap_arch");
        let cap_fresh = tmp.join("cap_fresh");
        fs::create_dir_all(&cap_arch).unwrap();
        fs::create_dir_all(&cap_fresh).unwrap();
        write_binary_xyz_pcd_file(&cap_arch.join("map.pcd"), &pts).unwrap();
        write_binary_xyz_pcd_file(&cap_fresh.join("map.pcd"), &pts).unwrap();

        let archived_work = SaveCommitWork {
            job_id: "reopt-1".into(),
            store: store.clone(),
            map_id: "archived_site".into(),
            capture_dir: cap_arch.clone(),
            src_pcd: cap_arch.join("map.pcd"),
            frame_id: "map".into(),
            force_reoptimize: false,
            clone_from_dir: None,
            cancel: Arc::new(AtomicBool::new(false)),
            terrain_semantics: None,
            external_glass_planes: Vec::new(),
            scene_type: lingtu_map_core_rs::map_audit::SceneType::Indoor,
            capture_bundle: None,
        };
        let fresh_work = SaveCommitWork {
            job_id: "fresh-1".into(),
            store: store.clone(),
            map_id: "fresh_site".into(),
            capture_dir: cap_fresh.clone(),
            src_pcd: cap_fresh.join("map.pcd"),
            frame_id: "map".into(),
            force_reoptimize: false,
            clone_from_dir: None,
            cancel: Arc::new(AtomicBool::new(false)),
            terrain_semantics: None,
            external_glass_planes: Vec::new(),
            scene_type: lingtu_map_core_rs::map_audit::SceneType::Indoor,
            capture_bundle: None,
        };

        let capture_buf = super::SessionCaptureBuffer::new(tmp.join("live_cap"));
        let batch =
            prepare_commit_batch(vec![archived_work], vec![fresh_work], &engine, &[], &capture_buf);
        assert_eq!(batch.len(), 2);
        assert!(batch[0].terrain_semantics.is_none(), "archived work must keep None");
        assert!(batch[1].terrain_semantics.is_some(), "fresh work must capture live terrain");

        run_commit_work(&batch[0]).expect("commit archived");
        run_commit_work(&batch[1]).expect("commit fresh");

        let arch_loaded =
            read_terrain_semantics(&arch_dir.join(TERRAIN_SEMANTICS_FILENAME)).unwrap();
        assert_eq!(
            arch_loaded.query_ground(1.0, 0.0, 0.0, 0.2, 32).unwrap().risk,
            215,
            "archived map terrain_semantics.bin must remain intact"
        );
        let fresh_dir = store.map_path("fresh_site").unwrap();
        let fresh_loaded =
            read_terrain_semantics(&fresh_dir.join(TERRAIN_SEMANTICS_FILENAME)).unwrap();
        assert_eq!(
            fresh_loaded.query_ground(1.0, 0.0, 0.0, 0.2, 32).unwrap().risk,
            45,
            "fresh map must persist live session terrain semantics"
        );

        let _ = fs::remove_dir_all(&tmp);
    }

    // Startup sweep removes orphaned staging/work dirs, recovers missing backup, and caps .save_jobs to 2.
    #[test]
    fn startup_sweeps_stale_dirs() {
        use std::fs;
        use std::time::{SystemTime, UNIX_EPOCH};

        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        let root = std::env::temp_dir().join(format!(
            "lingtu_mapd_sweep_{}_{nanos}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(&root).unwrap();

        fs::create_dir_all(root.join(".save_staging_site_1_2_3")).unwrap();
        fs::create_dir_all(root.join(".save_work_site_1_2_3")).unwrap();
        fs::create_dir_all(root.join(".save_backup_lostmap_100_200_1")).unwrap();
        fs::write(root.join(".save_backup_lostmap_100_200_1").join("marker"), b"ok").unwrap();
        fs::create_dir_all(root.join("existing_map")).unwrap();
        fs::create_dir_all(root.join(".save_backup_existing_map_100_200_2")).unwrap();

        let jobs = root.join(".save_jobs");
        for i in 1..=5 {
            fs::create_dir_all(jobs.join(format!("save-000{i}"))).unwrap();
            std::thread::sleep(std::time::Duration::from_millis(15));
        }

        cleanup_stale_save_artifacts(&root, 2);

        assert!(!root.join(".save_staging_site_1_2_3").exists());
        assert!(!root.join(".save_work_site_1_2_3").exists());
        assert!(root.join("lostmap").join("marker").is_file());
        assert!(!root.join(".save_backup_existing_map_100_200_2").exists());

        let mut remaining: Vec<String> = fs::read_dir(&jobs)
            .unwrap()
            .flatten()
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .collect();
        remaining.sort();
        assert_eq!(remaining, vec!["save-0004", "save-0005"]);

        let _ = fs::remove_dir_all(&root);
    }
}
