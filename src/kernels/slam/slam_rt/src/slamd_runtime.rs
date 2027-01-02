#![forbid(unsafe_code)]

//! Pure-Rust Zenoh SLAM runtime daemon core (`slamd_runtime`).
//!
//! Full drop-in port of `src/localization/slam/cpp/cyclone_runtime.cpp`,
//! running `LtlioBackend` (+ pure-Rust `Bbs3dLocalizer` global relocalization)
//! directly on `lingtu_zenoh_bus` with OMG XCDR1 topics, atomic
//! `slam.status.json` snapshots, binary cloud snapshots, online mode switches,
//! async map snapshots, and async manual/periodic saved-map tracking.

use std::env;
use std::fs::{self, File};
use std::io::Write as IoWrite;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, OnceLock};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{BusPublisher, BusSession, CdrDecode, QosProfile, TypedPublisher, TypedSubscriber};
use serde_json::{json, Value};

use crate::distance::TravelDistance;
use crate::frames::{compose_poses, resolve_map_frames};
use crate::imu_frame_contract::{
    imu_frame_rejection_reason, validate_imu_frame, ImuFrameValidation, IMU_FRAME_ID,
};
use crate::ltlio_backend::LtlioBackend;
use crate::ltlio_geometry_json::ltlio_geometry_json;
use crate::manual_relocalization::{
    ManualRelocalization, ManualRelocalizationCompletion, RelocalizationRequestIdentity,
};
use crate::map_tracking_health::{
    project_map_tracking_health, MapTrackingHealthInput, MapTrackingHealthProjection,
};
use crate::mode_switch::{
    execute_slam_mode_command, is_slam_mode_command, SlamModeRuntimeState,
};
use crate::types::{
    BodyTwist, Cloud, ElevatorStatus, GnssFusionHealth, ImuSample, LidarFrame,
    LtlioLidarUpdateDiagnostics, MapGeometrySnapshot, OdomSample, PointXyzit, Pose3d,
    RelocalizationSearch, SlamBackend, SlamConfig, SlamMode, SlamOutputs, SlamState, Transform3d,
};

pub const DEFAULT_TICK_HZ: f64 = 50.0;
pub const DEFAULT_LOG_STATUS_S: f64 = 5.0;
pub const DEFAULT_STATUS_JSON_HZ: f64 = 10.0;
pub const DEFAULT_CLOUD_SNAPSHOT_HZ: f64 = 5.0;
pub const DEFAULT_LIDAR_SCAN_SNAPSHOT_HZ: f64 = 10.0;
pub const DEFAULT_TRACK_AGAINST_MAP_PERIOD_S: f64 = 5.0;

pub const TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT: i32 = 3;
pub const TRACK_AGAINST_MAP_ONGOING_DEGRADED_FAILURE_COUNT: i32 = 6;
pub const SENSOR_STREAM_CATCHUP_BATCHES: usize = 16;
pub const SENSOR_STREAM_BATCH_SAMPLES: usize = 16;
pub const SENSOR_STREAM_MAX_SAMPLES: usize =
    SENSOR_STREAM_CATCHUP_BATCHES * SENSOR_STREAM_BATCH_SAMPLES;

pub const USAGE: &str = "usage: slamd [--backend ltlio] \
[--mode mapping|localization|odometry] [--map PATH] [--config PATH] \
[--domain-id N] [--tick-hz HZ] [--log-status-s SECONDS] \
[--status-json PATH] [--status-json-hz HZ] \
[--cloud-snapshot-dir DIR] [--cloud-snapshot-hz HZ] \
[--lidar-scan-snapshot-hz HZ] \
[--track-against-map-period-s SECONDS] \
[--track-against-map-seed-file PATH] \
[--track-against-map-initial-pose X Y Z YAW]";

static ATOMIC_FILE_SEQ: AtomicU64 = AtomicU64::new(1);

fn now_seconds() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

fn now_boottime_ns() -> u64 {
    static ANCHOR: OnceLock<(u64, Instant)> = OnceLock::new();
    let &(base_ns, t0) = ANCHOR.get_or_init(|| {
        #[cfg(target_os = "linux")]
        let base = fs::read_to_string("/proc/uptime")
            .ok()
            .and_then(|raw| raw.split_whitespace().next()?.parse::<f64>().ok())
            .filter(|secs| secs.is_finite() && *secs > 0.0)
            .map(|secs| (secs * 1_000_000_000.0) as u64)
            .unwrap_or(0);
        #[cfg(not(target_os = "linux"))]
        let base = 0u64;
        (base, Instant::now())
    });
    base_ns.saturating_add(t0.elapsed().as_nanos() as u64)
}

pub fn runtime_instance_id() -> &'static str {
    static VALUE: OnceLock<String> = OnceLock::new();
    VALUE.get_or_init(|| {
        let system_ns = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos() as u64)
            .unwrap_or(0);
        let pid = std::process::id();
        format!("slam-{system_ns}-{pid}")
    })
}

fn env_or_empty(name: &str) -> String {
    env::var(name).unwrap_or_default()
}

fn product_session_id() -> String {
    env_or_empty("LINGTU_PRODUCT_SESSION_ID")
}

fn finite_env_double(name: &str, fallback: f64) -> Result<f64, String> {
    let raw = env_or_empty(name);
    if raw.is_empty() {
        return Ok(fallback);
    }
    let parsed: f64 = raw
        .parse()
        .map_err(|_| format!("{name} must be finite"))?;
    if !parsed.is_finite() {
        return Err(format!("{name} must be finite"));
    }
    Ok(parsed)
}

fn runtime_rate_env(name: &str, fallback: f64) -> Result<f64, String> {
    let raw = env_or_empty(name);
    if raw.is_empty() {
        return Ok(fallback);
    }
    let rate: f64 = raw
        .parse()
        .map_err(|_| format!("{name} must be finite and nonnegative"))?;
    if !rate.is_finite() || rate < 0.0 {
        return Err(format!("{name} must be finite and nonnegative"));
    }
    Ok(rate)
}

fn snapshot_timestamp_ns(stamp_s: f64) -> i64 {
    if !stamp_s.is_finite() || stamp_s <= 0.0 || stamp_s > (i64::MAX as f64) * 1.0e-9 {
        return 0;
    }
    (stamp_s * 1.0e9) as i64
}

fn stamp_seconds(stamp: &msg::Time) -> f64 {
    (stamp.sec as f64) + (stamp.nanosec as f64) * 1.0e-9
}

fn fill_header(stamp_s: f64, frame_id: &str) -> msg::Header {
    let s = if stamp_s.is_finite() && stamp_s > 0.0 {
        stamp_s
    } else {
        now_seconds()
    };
    let sec = s.floor().clamp(i32::MIN as f64, i32::MAX as f64) as i32;
    let nanosec = ((s - sec as f64).max(0.0) * 1.0e9).min(999_999_999.0) as u32;
    msg::Header {
        stamp: msg::Time { sec, nanosec },
        frame_id: frame_id.to_owned(),
    }
}

pub fn create_backend(backend: &str) -> Result<Box<dyn SlamBackend>, String> {
    if backend == "ltlio" {
        let mut ltlio = LtlioBackend::new();
        ltlio.enable_async_online_loop();
        return Ok(Box::new(ltlio));
    }
    Err(format!("unsupported SLAM backend: {backend}"))
}

// ============================================================================
// CLI & Environment Configuration
// ============================================================================

#[derive(Clone, Debug, PartialEq)]
pub struct SlamdCliConfig {
    pub backend: String,
    pub mode: String,
    pub map_path: String,
    pub config_path: String,
    pub status_json_path: String,
    pub cloud_snapshot_dir: String,
    pub stop_file: String,
    pub domain_id: i32,
    pub tick_hz: f64,
    pub log_status_s: f64,
    pub status_json_hz: f64,
    pub cloud_snapshot_hz: f64,
    pub lidar_scan_snapshot_hz: f64,
    pub track_against_map_period_s: f64,
    pub track_against_map_seed_file: String,
    pub track_against_map_initial_pose: Option<Pose3d>,
    pub body_sensor: Pose3d,
}

impl Default for SlamdCliConfig {
    fn default() -> Self {
        Self {
            backend: "ltlio".to_owned(),
            mode: "mapping".to_owned(),
            map_path: String::new(),
            config_path: String::new(),
            status_json_path: String::new(),
            cloud_snapshot_dir: String::new(),
            stop_file: String::new(),
            domain_id: 0,
            tick_hz: DEFAULT_TICK_HZ,
            log_status_s: DEFAULT_LOG_STATUS_S,
            status_json_hz: DEFAULT_STATUS_JSON_HZ,
            cloud_snapshot_hz: DEFAULT_CLOUD_SNAPSHOT_HZ,
            lidar_scan_snapshot_hz: DEFAULT_LIDAR_SCAN_SNAPSHOT_HZ,
            track_against_map_period_s: DEFAULT_TRACK_AGAINST_MAP_PERIOD_S,
            track_against_map_seed_file: String::new(),
            track_against_map_initial_pose: None,
            body_sensor: Pose3d::default(),
        }
    }
}

pub fn parse_args(args: &[String]) -> Result<SlamdCliConfig, String> {
    let mut cfg = SlamdCliConfig::default();

    let env_mode = env_or_empty("LINGTU_SLAM_MODE");
    if !env_mode.is_empty() {
        cfg.mode = env_mode;
    }
    cfg.map_path = env_or_empty("LINGTU_SLAM_MAP");
    cfg.config_path = env_or_empty("LINGTU_SLAM_CONFIG");

    let env_domain = env_or_empty("LINGTU_DDS_DOMAIN_ID");
    if !env_domain.is_empty() {
        cfg.domain_id = env_domain
            .parse::<i32>()
            .map_err(|_| format!("invalid LINGTU_DDS_DOMAIN_ID: {env_domain}"))?;
    }

    cfg.tick_hz = runtime_rate_env("LINGTU_SLAM_TICK_HZ", cfg.tick_hz)?;
    cfg.log_status_s = runtime_rate_env("LINGTU_SLAM_LOG_STATUS_S", cfg.log_status_s)?;
    cfg.status_json_hz = runtime_rate_env("LINGTU_SLAM_STATUS_JSON_HZ", cfg.status_json_hz)?;
    cfg.cloud_snapshot_hz =
        runtime_rate_env("LINGTU_SLAM_CLOUD_SNAPSHOT_HZ", cfg.cloud_snapshot_hz)?;
    cfg.lidar_scan_snapshot_hz = runtime_rate_env(
        "LINGTU_SLAM_LIDAR_SCAN_SNAPSHOT_HZ",
        cfg.lidar_scan_snapshot_hz,
    )?;
    cfg.track_against_map_period_s = runtime_rate_env(
        "LINGTU_SLAM_TRACK_AGAINST_MAP_PERIOD_S",
        cfg.track_against_map_period_s,
    )?;

    let initial_yaw_raw = env_or_empty("LINGTU_SLAM_TRACK_INITIAL_YAW");
    if !initial_yaw_raw.is_empty() {
        let env_coord = |name: &str| -> Result<f64, String> {
            let v = env_or_empty(name);
            if v.is_empty() {
                Ok(0.0)
            } else {
                v.parse::<f64>()
                    .map_err(|_| "LINGTU_SLAM_TRACK_INITIAL_* must be finite".to_owned())
            }
        };
        let x = env_coord("LINGTU_SLAM_TRACK_INITIAL_X")?;
        let y = env_coord("LINGTU_SLAM_TRACK_INITIAL_Y")?;
        let z = env_coord("LINGTU_SLAM_TRACK_INITIAL_Z")?;
        let yaw = initial_yaw_raw
            .parse::<f64>()
            .map_err(|_| "LINGTU_SLAM_TRACK_INITIAL_* must be finite".to_owned())?;
        if !x.is_finite() || !y.is_finite() || !z.is_finite() || !yaw.is_finite() {
            return Err("LINGTU_SLAM_TRACK_INITIAL_* must be finite".to_owned());
        }
        let half = yaw * 0.5;
        cfg.track_against_map_initial_pose = Some(Pose3d {
            x,
            y,
            z,
            qx: 0.0,
            qy: 0.0,
            qz: half.sin(),
            qw: half.cos(),
        });
    }

    let status_file_env = env_or_empty("LINGTU_SLAM_STATUS_FILE");
    let status_json_env = env_or_empty("LINGTU_SLAM_STATUS_JSON");
    if !status_file_env.is_empty() {
        cfg.status_json_path = status_file_env;
    } else if !status_json_env.is_empty() {
        cfg.status_json_path = status_json_env;
    } else if env_or_empty("LINGTU_ENV") == "sim" {
        let session_root = env_or_empty("LINGTU_SESSION_ROOT");
        if !session_root.trim().is_empty() {
            cfg.status_json_path = Path::new(&session_root)
                .join("slam.status.json")
                .to_string_lossy()
                .into_owned();
        }
    }

    cfg.stop_file = env_or_empty("LINGTU_SLAM_STOP_FILE");
    cfg.body_sensor = Pose3d {
        x: finite_env_double("LINGTU_NAV_SENSOR_OFFSET_X_M", 0.0)?,
        y: finite_env_double("LINGTU_NAV_SENSOR_OFFSET_Y_M", 0.0)?,
        z: finite_env_double("LINGTU_NAV_SENSOR_OFFSET_Z_M", 0.0)?,
        qx: 0.0,
        qy: 0.0,
        qz: 0.0,
        qw: 1.0,
    };

    let mut i = 0usize;
    while i < args.len() {
        let arg = args[i].as_str();
        let next = |idx: &mut usize| -> Result<String, String> {
            *idx += 1;
            args.get(*idx)
                .cloned()
                .ok_or_else(|| format!("missing value for {arg}"))
        };
        let next_f64 = |idx: &mut usize| -> Result<f64, String> {
            let raw = next(idx)?;
            let val: f64 = raw
                .parse()
                .map_err(|_| format!("invalid number for {arg}: {raw}"))?;
            if !val.is_finite() {
                return Err(format!("{arg} must be finite"));
            }
            Ok(val)
        };
        match arg {
            "--backend" => cfg.backend = next(&mut i)?,
            "--mode" => cfg.mode = next(&mut i)?,
            "--map" | "--map-path" => cfg.map_path = next(&mut i)?,
            "--config" => cfg.config_path = next(&mut i)?,
            "--status-json" | "--status-file" => cfg.status_json_path = next(&mut i)?,
            "--cloud-snapshot-dir" => cfg.cloud_snapshot_dir = next(&mut i)?,
            "--stop-file" => cfg.stop_file = next(&mut i)?,
            "--domain-id" => {
                let raw = next(&mut i)?;
                cfg.domain_id = raw
                    .parse::<i32>()
                    .map_err(|_| format!("invalid integer for --domain-id: {raw}"))?;
            }
            "--tick-hz" => cfg.tick_hz = next_f64(&mut i)?,
            "--log-status-s" => cfg.log_status_s = next_f64(&mut i)?,
            "--status-json-hz" => cfg.status_json_hz = next_f64(&mut i)?,
            "--cloud-snapshot-hz" => cfg.cloud_snapshot_hz = next_f64(&mut i)?,
            "--lidar-scan-snapshot-hz" => cfg.lidar_scan_snapshot_hz = next_f64(&mut i)?,
            "--track-against-map-period-s" => cfg.track_against_map_period_s = next_f64(&mut i)?,
            "--track-against-map-seed-file" => cfg.track_against_map_seed_file = next(&mut i)?,
            "--track-against-map-initial-pose" => {
                let x = next_f64(&mut i)?;
                let y = next_f64(&mut i)?;
                let z = next_f64(&mut i)?;
                let yaw = next_f64(&mut i)?;
                let half = yaw * 0.5;
                cfg.track_against_map_initial_pose = Some(Pose3d {
                    x,
                    y,
                    z,
                    qx: 0.0,
                    qy: 0.0,
                    qz: half.sin(),
                    qw: half.cos(),
                });
            }
            "--help" | "-h" => return Err(USAGE.to_owned()),
            other => return Err(format!("unknown argument: {other}")),
        }
        i += 1;
    }

    if !cfg.tick_hz.is_finite() || cfg.tick_hz < 1.0 {
        return Err("SLAM tick rate must be at least 1 Hz".to_owned());
    }
    if !cfg.track_against_map_period_s.is_finite()
        || (cfg.track_against_map_period_s != 0.0 && cfg.track_against_map_period_s < 1.0)
    {
        return Err("SLAM track-against-map period must be 0 or at least 1 second".to_owned());
    }
    Ok(cfg)
}

// ============================================================================
// Message Conversions
// ============================================================================

pub fn to_lidar_frame(raw: &msg::LivoxFrame) -> LidarFrame {
    let stamp_s = if raw.timebase > 0 {
        (raw.timebase as f64) * 1.0e-9
    } else {
        stamp_seconds(&raw.header.stamp)
    };
    let frame_id = if !raw.header.frame_id.is_empty() {
        raw.header.frame_id.clone()
    } else {
        "livox_frame".to_owned()
    };
    let mut points = Vec::with_capacity(raw.points.len());
    for src in &raw.points {
        points.push(PointXyzit {
            x: src.x,
            y: src.y,
            z: src.z,
            intensity: src.reflectivity as f32,
            offset_time_ns: src.offset_time as i64,
            line: src.line,
            tag: src.tag,
        });
    }
    LidarFrame {
        stamp_s,
        frame_id,
        points,
    }
}

pub fn to_imu_sample(raw: &msg::Imu) -> ImuSample {
    ImuSample {
        stamp_s: stamp_seconds(&raw.header.stamp),
        qx: raw.orientation.x,
        qy: raw.orientation.y,
        qz: raw.orientation.z,
        qw: raw.orientation.w,
        gx: raw.angular_velocity.x,
        gy: raw.angular_velocity.y,
        gz: raw.angular_velocity.z,
        ax: raw.linear_acceleration.x,
        ay: raw.linear_acceleration.y,
        az: raw.linear_acceleration.z,
    }
}

pub fn to_odom_sample(raw: &msg::Odometry) -> OdomSample {
    let vx = raw.twist.twist.linear.x;
    let vy = raw.twist.twist.linear.y;
    let vz = raw.twist.twist.linear.z;
    OdomSample {
        stamp_s: stamp_seconds(&raw.header.stamp),
        odom_body: Pose3d {
            x: raw.pose.pose.position.x,
            y: raw.pose.pose.position.y,
            z: raw.pose.pose.position.z,
            qx: raw.pose.pose.orientation.x,
            qy: raw.pose.pose.orientation.y,
            qz: raw.pose.pose.orientation.z,
            qw: raw.pose.pose.orientation.w,
        },
        has_velocity: vx.is_finite() && vy.is_finite() && vz.is_finite(),
        vx,
        vy,
        vz,
    }
}

pub fn to_gnss_fix_sample(raw: &msg::GnssFix) -> crate::types::GnssFixSample {
    crate::types::GnssFixSample {
        stamp_s: stamp_seconds(&raw.header.stamp),
        latitude: raw.latitude,
        longitude: raw.longitude,
        altitude: raw.altitude,
        fix_type: raw.fix_type,
        position_covariance: raw.position_covariance,
        num_sat: raw.num_sat,
        num_sat_used: raw.num_sat_used,
        hdop: raw.hdop,
        rtcm_age_s: raw.rtcm_age_s,
    }
}

pub fn to_gnss_heading_sample(raw: &msg::GnssHeading) -> crate::types::GnssHeadingSample {
    crate::types::GnssHeadingSample {
        stamp_s: stamp_seconds(&raw.header.stamp),
        yaw_enu_rad: raw.yaw_enu_rad,
        yaw_std_rad: raw.yaw_std_rad,
        heading_deg: raw.heading_deg,
        pitch_rad: raw.pitch_rad,
        baseline_m: raw.baseline_m,
        heading_fix_type: raw.heading_fix_type,
        num_sat: raw.num_sat,
        num_sat_used: raw.num_sat_used,
        rtcm_age_s: raw.rtcm_age_s,
        valid: raw.valid,
    }
}

pub fn to_dds_pose(pose: &Pose3d) -> msg::Pose {
    msg::Pose {
        position: msg::Point {
            x: pose.x,
            y: pose.y,
            z: pose.z,
        },
        orientation: msg::Quaternion {
            x: pose.qx,
            y: pose.qy,
            z: pose.qz,
            w: pose.qw,
        },
    }
}

pub fn pose_from_dds(pose: &msg::Pose) -> Pose3d {
    Pose3d {
        x: pose.position.x,
        y: pose.position.y,
        z: pose.position.z,
        qx: pose.orientation.x,
        qy: pose.orientation.y,
        qz: pose.orientation.z,
        qw: pose.orientation.w,
    }
}

pub fn to_dds_odom(
    pose: &Pose3d,
    stamp_s: f64,
    twist_body: Option<BodyTwist>,
    frame_id: &str,
    child_frame_id: &str,
) -> Option<msg::Odometry> {
    // A pose without a synchronized twist is diagnostic only; never invent stationary velocity.
    let twist = twist_body?;
    Some(msg::Odometry {
        header: fill_header(stamp_s, frame_id),
        child_frame_id: child_frame_id.to_owned(),
        pose: msg::PoseWithCovariance {
            pose: to_dds_pose(pose),
            covariance: [0.0; 36],
        },
        twist: msg::TwistWithCovariance {
            twist: msg::Twist {
                linear: msg::Vector3 {
                    x: twist.vx,
                    y: twist.vy,
                    z: twist.vz,
                },
                angular: msg::Vector3 {
                    x: twist.wx,
                    y: twist.wy,
                    z: twist.wz,
                },
            },
            covariance: [0.0; 36],
        },
    })
}

pub fn to_dds_tf_message(transform: &Transform3d, stamp_s: f64) -> msg::TFMessage {
    msg::TFMessage {
        transforms: vec![msg::TransformStamped {
            header: fill_header(stamp_s, &transform.frame_id),
            child_frame_id: transform.child_frame_id.clone(),
            transform: msg::Transform {
                translation: msg::Vector3 {
                    x: transform.pose.x,
                    y: transform.pose.y,
                    z: transform.pose.z,
                },
                rotation: msg::Quaternion {
                    x: transform.pose.qx,
                    y: transform.pose.qy,
                    z: transform.pose.qz,
                    w: transform.pose.qw,
                },
            },
        }],
    }
}

fn default_point_fields() -> Vec<msg::PointField> {
    vec![
        msg::PointField {
            name: "x".to_owned(),
            offset: 0,
            datatype: 7,
            count: 1,
        },
        msg::PointField {
            name: "y".to_owned(),
            offset: 4,
            datatype: 7,
            count: 1,
        },
        msg::PointField {
            name: "z".to_owned(),
            offset: 8,
            datatype: 7,
            count: 1,
        },
        msg::PointField {
            name: "intensity".to_owned(),
            offset: 12,
            datatype: 7,
            count: 1,
        },
    ]
}

pub fn to_dds_cloud(cloud: &Cloud) -> msg::PointCloud2 {
    const POINT_STEP: u32 = 16;
    let width = cloud.points.len() as u32;
    let row_step = POINT_STEP.saturating_mul(width);
    let mut data = Vec::with_capacity(row_step as usize);
    for p in &cloud.points {
        data.extend_from_slice(&p.x.to_le_bytes());
        data.extend_from_slice(&p.y.to_le_bytes());
        data.extend_from_slice(&p.z.to_le_bytes());
        data.extend_from_slice(&p.intensity.to_le_bytes());
    }
    msg::PointCloud2 {
        header: fill_header(cloud.stamp_s, &cloud.frame_id),
        height: 1,
        width,
        fields: default_point_fields(),
        is_bigendian: false,
        point_step: POINT_STEP,
        row_step,
        data,
        is_dense: false,
    }
}

fn projected_localization_quality(out: &SlamOutputs, health: &MapTrackingHealthProjection) -> f64 {
    if health.degraded || health.state == SlamState::Localizing {
        0.0
    } else {
        out.localization_quality
    }
}

pub fn to_dds_map_observation(
    out: &SlamOutputs,
    body_sensor: &Pose3d,
    mode: SlamMode,
    health: &MapTrackingHealthProjection,
    prepacked_scan: Option<msg::PointCloud2>,
) -> Option<msg::MapObservation> {
    if out.elevator.active || out.source_epoch == 0 || out.observation_sequence == 0 {
        return None;
    }
    let scan_cloud = out.registered_cloud_body.as_ref()?;
    let map_odom_tf = out.map_odom_tf.as_ref()?;
    out.state_estimation_at_scan?;

    let frames = resolve_map_frames(out, body_sensor);
    let map_body = frames.scan_body?;
    let map_sensor = frames.scan_lidar?;

    let map_frame = if map_odom_tf.frame_id.is_empty() {
        "map"
    } else {
        map_odom_tf.frame_id.as_str()
    };
    let sensor_frame = if scan_cloud.frame_id.is_empty() {
        "body"
    } else {
        scan_cloud.frame_id.as_str()
    };
    let pose_state = if mode == SlamMode::Mapping && health.state == SlamState::Tracking {
        "MAPPING"
    } else {
        health.state.as_str()
    };
    let mut scan = prepacked_scan.unwrap_or_else(|| to_dds_cloud(scan_cloud));
    scan.header.frame_id = sensor_frame.to_owned();

    Some(msg::MapObservation {
        header: fill_header(scan_cloud.stamp_s, map_frame),
        observation_sequence: out.observation_sequence,
        reset_epoch: out.source_epoch,
        reference_map_id: String::new(),
        reference_map_content_epoch: 0,
        sensor_frame: sensor_frame.to_owned(),
        map_sensor: msg::Transform {
            translation: msg::Vector3 {
                x: map_body.x,
                y: map_body.y,
                z: map_body.z,
            },
            rotation: msg::Quaternion {
                x: map_body.qx,
                y: map_body.qy,
                z: map_body.qz,
                w: map_body.qw,
            },
        },
        sensor_origin: msg::Vector3 {
            x: map_sensor.x,
            y: map_sensor.y,
            z: map_sensor.z,
        },
        scan,
        pose_confidence: health.confidence as f32,
        localization_quality: projected_localization_quality(out, health) as f32,
        pose_state: pose_state.to_owned(),
        pose_reason: health.reason.clone(),
    })
}

// ============================================================================
// Runtime Tracking, IMU Contract Counters & Rate Tracking
// ============================================================================

#[derive(Clone, Debug, Default)]
pub struct RuntimeMapTrackingStatus {
    pub enabled: bool,
    pub period_s: f64,
    pub map_id: String,
    pub consecutive_failures: i32,
    pub attempts: u64,
    pub successes: u64,
    pub rejections: u64,
    pub waits: u64,
    pub last_success_age_s: f64,
    pub async_in_flight: bool,
    pub global_cooldown_remaining_s: f64,
}

#[derive(Clone, Debug, Default)]
pub struct ImuFrameInputStatus {
    pub accepted_frames: u64,
    pub rejected_missing: u64,
    pub rejected_mismatch: u64,
    pub last_rejection_reason: String,
}

impl ImuFrameInputStatus {
    pub fn accept(&mut self) {
        self.accepted_frames += 1;
    }

    pub fn reject(&mut self, validation: ImuFrameValidation) {
        self.last_rejection_reason = imu_frame_rejection_reason(validation).to_owned();
        match validation {
            ImuFrameValidation::Missing => self.rejected_missing += 1,
            ImuFrameValidation::Mismatch => self.rejected_mismatch += 1,
            ImuFrameValidation::Accepted => {}
        }
    }

    pub fn rejected_frames(&self) -> u64 {
        self.rejected_missing + self.rejected_mismatch
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct RuntimeRates {
    pub status_target_hz: f64,
    pub imu_input_hz: f64,
    pub lidar_input_hz: f64,
    pub slam_tick_hz: f64,
    pub processed_scan_hz: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct RateCounter {
    window_start_s: f64,
    count: u64,
    hz: f64,
}

fn interval_due(last: &mut Option<Instant>, now: Instant, period: Duration) -> bool {
    if last.is_none_or(|prev| now.saturating_duration_since(prev) >= period) {
        *last = Some(now);
        true
    } else {
        false
    }
}

impl RateCounter {
    pub fn mark(&mut self, t: f64) {
        if !t.is_finite() || t <= 0.0 {
            return;
        }
        if self.window_start_s <= 0.0 || t < self.window_start_s {
            self.window_start_s = t;
            self.count = 1;
            return;
        }
        self.count += 1;
        let span_s = t - self.window_start_s;
        if span_s >= 1.0 {
            self.hz = (self.count as f64) / span_s;
            self.count = 0;
            self.window_start_s = t;
        }
    }

    pub fn hz(&self) -> f64 {
        self.hz
    }
}

fn is_stationary_for_recovery(out: &SlamOutputs) -> bool {
    let Some(twist) = out.odometry_twist_body.as_ref() else {
        return false;
    };
    let lin = twist.vx.hypot(twist.vy).hypot(twist.vz);
    let ang = twist.wx.hypot(twist.wy).hypot(twist.wz);
    let vel = out
        .ltlio_velocity_x
        .hypot(out.ltlio_velocity_y)
        .hypot(out.ltlio_velocity_z);
    lin.is_finite()
        && ang.is_finite()
        && vel.is_finite()
        && lin <= 0.08
        && ang <= 0.10
        && vel <= 0.08
}

fn jump_recovery_seed(out: &SlamOutputs, consecutive_failures: i32) -> Option<Pose3d> {
    if !out.global_relocalization_supported {
        return None;
    }
    let jump_rejected = consecutive_failures >= TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT
        && matches!(
            out.last_relocalization_message.as_str(),
            "relocalization_translation_jump_rejected"
                | "relocalization_yaw_jump_rejected"
                | "relocalization_tilt_rejected"
        );
    let ongoing_degraded =
        consecutive_failures >= TRACK_AGAINST_MAP_ONGOING_DEGRADED_FAILURE_COUNT;
    if !jump_rejected && !ongoing_degraded {
        return None;
    }
    let tf = out.map_odom_tf.as_ref()?;
    let odom_body = out.state_estimation_at_scan.or(out.odometry_odom_body)?;
    let guess = compose_poses(&tf.pose, &odom_body);
    guess.is_finite().then_some(guess)
}

fn map_tracking_search(
    out: &SlamOutputs,
    has_seed: bool,
    explicit_seed: bool,
    consecutive_failures: i32,
) -> Option<RelocalizationSearch> {
    // Active map tracking stays local while moving so symmetric bays never trigger mid-motion jumps.
    // Once repeated failures have already degraded tracking and twist confirms the robot is stopped,
    // allow stationary Global BBS3D recovery to break permanent jump/divergence deadlocks.
    if out.map_odom_tf.is_some() && out.state != SlamState::Lost {
        if consecutive_failures >= TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT * 2
            && is_stationary_for_recovery(out)
            && out.global_relocalization_supported
        {
            return Some(RelocalizationSearch::Global);
        }
        return Some(RelocalizationSearch::Automatic);
    }
    let seed_limit = if explicit_seed && has_seed {
        TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT * 3
    } else {
        TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT
    };
    if consecutive_failures < seed_limit && (has_seed || out.map_odom_tf.is_some()) {
        return Some(RelocalizationSearch::Automatic);
    }
    if out.global_relocalization_supported {
        return Some(RelocalizationSearch::Global);
    }
    None
}

fn should_discard_track_seed(explicit_seed: bool, successes: u64, consecutive_failures: i32) -> bool {
    if !explicit_seed && successes == 0 && consecutive_failures >= 1 {
        return true;
    }
    consecutive_failures == TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT
        && !(explicit_seed && successes == 0)
}

fn map_id_from_path(map_path: &str) -> String {
    if map_path.is_empty() {
        return String::new();
    }
    let mut dir = PathBuf::from(map_path);
    if dir
        .extension()
        .is_some_and(|ext| ext.eq_ignore_ascii_case("pcd"))
        || (!dir.is_dir() && dir.exists())
    {
        if let Some(parent) = dir.parent() {
            dir = parent.to_path_buf();
        }
    }
    dir.file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("")
        .to_owned()
}

fn project_pending_bbs_reloc_state(out: &mut SlamOutputs, tracking: &MapTrackingState) {
    if tracking.enabled
        && out.map_odom_tf.is_none()
        && out.global_relocalization_supported
        && tracking.seed.is_none()
        && tracking.global_failures == 0
        && matches!(out.relocalization_state.as_str(), "failed" | "ready")
    {
        out.relocalization_state = "localizing".to_owned();
    }
}

fn projected_health(
    out: &SlamOutputs,
    tracking: &RuntimeMapTrackingStatus,
) -> MapTrackingHealthProjection {
    project_map_tracking_health(
        out.state,
        out.confidence,
        &out.reason,
        &MapTrackingHealthInput {
            enabled: tracking.enabled,
            period_s: tracking.period_s,
            consecutive_failures: tracking.consecutive_failures,
            successes: tracking.successes,
            last_success_age_s: tracking.last_success_age_s,
            degraded_failure_count: if tracking.successes > 0 {
                TRACK_AGAINST_MAP_ONGOING_DEGRADED_FAILURE_COUNT
            } else {
                TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT
            },
            transport_active: out.elevator.active,
        },
    )
}

// ============================================================================
// JSON Formatters (Exact wire/snapshot schema parity with cyclone_runtime.cpp)
// ============================================================================

fn imu_frame_input_val(status: &ImuFrameInputStatus) -> Value {
    json!({
        "expected_frame_id": IMU_FRAME_ID,
        "accepted_frames": status.accepted_frames,
        "rejected_missing": status.rejected_missing,
        "rejected_mismatch": status.rejected_mismatch,
        "last_rejection_reason": status.last_rejection_reason,
    })
}

fn pose_val(pose: &Pose3d) -> Value {
    json!({
        "x": pose.x, "y": pose.y, "z": pose.z,
        "qx": pose.qx, "qy": pose.qy, "qz": pose.qz, "qw": pose.qw,
    })
}

fn map_odom_tf_val(map_odom_tf: Option<&Transform3d>, stamp_s: f64) -> Value {
    let Some(tf) = map_odom_tf else {
        return Value::Null;
    };
    json!({
        "valid": true,
        "frame_id": tf.frame_id,
        "child_frame_id": tf.child_frame_id,
        "tx": tf.pose.x, "ty": tf.pose.y, "tz": tf.pose.z,
        "qx": tf.pose.qx, "qy": tf.pose.qy, "qz": tf.pose.qz, "qw": tf.pose.qw,
        "ts": stamp_s,
    })
}

fn gnss_fusion_health_val(health: &GnssFusionHealth) -> Value {
    json!({
        "enabled": health.enabled,
        "alignment_locked": health.alignment_locked,
        "last_fix_type": health.last_fix_type,
        "last_gnss_age_s": health.last_gnss_age_s,
        "last_residual_m": health.last_residual_m,
        "relock_count": health.relock_count,
    })
}

fn elevator_val(value: &ElevatorStatus) -> Value {
    json!({
        "mode": value.mode,
        "phase": value.phase,
        "active": value.active,
        "height_m": value.height_m,
        "velocity_mps": value.velocity_mps,
        "acceleration_mps2": value.acceleration_mps2,
        "range_quantile_m": value.range_quantile_m,
        "velocity_variance": value.velocity_variance,
        "entries": value.entries,
        "exits": value.exits,
    })
}

fn ltlio_lidar_update_val(diag: &LtlioLidarUpdateDiagnostics) -> Value {
    json!({
        "attempted": diag.attempted,
        "accepted": diag.accepted,
        "attempt_sequence": diag.attempt_sequence,
        "rejection_reason": diag.rejection_reason,
        "previous_rejection_reason": diag.previous_rejection_reason,
        "consecutive_rejections": diag.consecutive_rejections,
        "downsampled_points": diag.downsampled_points,
        "effective_points": diag.effective_points,
        "candidate": {
            "translation_m": diag.candidate_translation_m,
            "rotation_rad": diag.candidate_rotation_rad,
            "velocity_mps": diag.candidate_velocity_mps,
            "velocity_delta_mps": diag.candidate_velocity_delta_mps,
        },
        "thresholds": {
            "max_translation_m": diag.max_update_translation_m,
            "max_rotation_rad": diag.max_update_rotation_rad,
            "max_velocity_mps": diag.max_update_velocity_mps,
            "max_velocity_delta_mps": diag.max_update_velocity_delta_mps,
        },
        "information_ldlt": {
            "evaluated": diag.information_ldlt_evaluated,
            "decomposition_success": diag.information_ldlt_decomposition_success,
            "positive": diag.information_ldlt_positive,
        },
        "candidate_covariance": {
            "evaluated": diag.candidate_covariance_evaluated,
            "finite": diag.candidate_covariance_finite,
            "positive_diagonal": diag.candidate_covariance_positive_diagonal,
        },
        "posterior_covariance": {
            "evaluated": diag.posterior_covariance_evaluated,
            "finite": diag.posterior_covariance_finite,
            "positive_diagonal": diag.posterior_covariance_positive_diagonal,
        },
    })
}

pub fn ltlio_lidar_update_json(diag: &LtlioLidarUpdateDiagnostics) -> String {
    ltlio_lidar_update_val(diag).to_string()
}

fn global_mapping_val(out: &SlamOutputs) -> Value {
    let (frame_id, stamp_s, points) = match out.global_map_cloud.as_ref() {
        Some(c) => (c.frame_id.as_str(), c.stamp_s, c.points.len()),
        None => ("", 0.0, 0),
    };
    json!({
        "state": out.global_map_state,
        "revision": out.global_map_revision,
        "source_epoch": out.source_epoch,
        "keyframes": out.global_map_keyframes,
        "registered_keyframes": out.global_map_registered_keyframes,
        "rejected_keyframes": out.global_map_rejected_keyframes,
        "dropped_frames": out.global_map_dropped_frames,
        "loops": out.global_map_loops,
        "optimizations": out.global_map_optimizations,
        "optimization_failures": out.global_map_optimization_failures,
        "busy": out.global_map_busy,
        "frame_id": frame_id,
        "stamp_s": stamp_s,
        "points": points,
    })
}

pub fn global_mapping_json(out: &SlamOutputs) -> String {
    global_mapping_val(out).to_string()
}

fn relocalization_progress_val(out: &SlamOutputs) -> Value {
    let p = &out.relocalization_progress;
    json!({
        "active": p.active,
        "phase": p.phase,
        "progress": p.progress.clamp(0.0, 1.0),
        "attempt": p.attempt,
        "elapsed_s": p.elapsed_s.max(0.0),
    })
}

pub fn health_json(
    out: &SlamOutputs,
    tracking: &RuntimeMapTrackingStatus,
    imu_frame_input: &ImuFrameInputStatus,
) -> String {
    let health = projected_health(out, tracking);
    json!({
        "runtime_instance_id": runtime_instance_id(),
        "mode": out.mode,
        "map_loaded": out.map_loaded,
        "map_id": if out.map_loaded { tracking.map_id.as_str() } else { "" },
        "saved_map_revision": out.saved_map_revision,
        "state": health.state.as_str(),
        "ts": out.stamp_s,
        "confidence": health.confidence,
        "map_frame_jump_sequence": out.map_frame_jump_sequence,
        "source_epoch": out.source_epoch,
        "backend": "cpp_cyclone_slam",
        "implementation": "rust_zenoh_slam",
        "reason": health.reason,
        "map_odom_tf": map_odom_tf_val(out.map_odom_tf.as_ref(), out.stamp_s),
        "track_against_map": {
            "enabled": tracking.enabled,
            "consecutive_failures": tracking.consecutive_failures,
            "successes": tracking.successes,
            "last_success_age_s": tracking.last_success_age_s,
            "stale_after_s": health.stale_after_s,
            "degraded": health.degraded,
        },
        "relocalization_supported": out.relocalization_supported,
        "saved_map_relocalization_supported": out.saved_map_relocalization_supported,
        "global_relocalization_supported": out.global_relocalization_supported,
        "relocalization_state": out.relocalization_state,
        "relocalization_progress": relocalization_progress_val(out),
        "last_relocalization_message": out.last_relocalization_message,
        "relocalization_quality": out.relocalization_quality,
        "relocalization_refine_input_points": out.relocalization_refine_input_points,
        "relocalization_refine_evaluated_points": out.relocalization_refine_evaluated_points,
        "relocalization_min_inliers": out.relocalization_min_inliers,
        "relocalization_min_evaluated_points": out.relocalization_min_evaluated_points,
        "relocalization_refine_support_ratio": out.relocalization_refine_support_ratio,
        "relocalization_refine_overlap_inlier_ratio": out.relocalization_refine_overlap_inlier_ratio,
        "odom_prior_enabled": out.odom_prior_enabled,
        "odom_prior_active": out.odom_prior_active,
        "odom_prior_age_s": out.odom_prior_age_s,
        "odom_prior_error_xy_m": out.odom_prior_error_xy_m,
        "odom_prior_map_points": out.odom_prior_map_points,
        "gnss_fusion_health": gnss_fusion_health_val(&out.gnss_fusion_health),
        "global_mapping": global_mapping_val(out),
        "imu_input": imu_frame_input_val(imu_frame_input),
    })
    .to_string()
}

#[allow(clippy::too_many_arguments)]
pub fn status_snapshot_json(
    out: &SlamOutputs,
    backend: &str,
    mode: &str,
    rates: &RuntimeRates,
    tracking: &RuntimeMapTrackingStatus,
    imu_frame_input: &ImuFrameInputStatus,
    body_sensor: &Pose3d,
    distance: &TravelDistance,
) -> String {
    let health = projected_health(out, tracking);
    let localization_quality = projected_localization_quality(out, &health);
    let registered_points = out.registered_cloud_body.as_ref().map_or(0, |c| c.points.len());
    let map_points = out.map_cloud_map.as_ref().map_or(0, |c| c.points.len());
    let saved_map_points = out
        .saved_map_cloud_map
        .as_ref()
        .map_or(out.saved_map_points as usize, |c| c.points.len());
    let registered_cloud_frame_id = out.registered_cloud_body.as_ref().map_or("", |c| c.frame_id.as_str());
    let map_cloud_frame_id = out.map_cloud_map.as_ref().map_or("", |c| c.frame_id.as_str());
    let saved_map_cloud_frame_id = if let Some(c) = out.saved_map_cloud_map.as_ref() {
        c.frame_id.as_str()
    } else if out.saved_map_points > 0 {
        out.map_odom_tf.as_ref().map_or("", |tf| tf.frame_id.as_str())
    } else {
        ""
    };
    let pose = out.odometry_odom_body.unwrap_or_default();
    let frames = resolve_map_frames(out, body_sensor);
    let map_odometry = match (frames.body, out.odometry_twist_body) {
        (Some(body), Some(twist)) => json!({
            "frame_id": "map",
            "child_frame_id": "body",
            "pose": pose_val(&body),
            "twist": {
                "vx": twist.vx, "vy": twist.vy, "vz": twist.vz,
                "wx": twist.wx, "wy": twist.wy, "wz": twist.wz,
            },
            "session_distance_m": distance.meters(),
            "session_distance_source": "slam_odom",
        }),
        _ => Value::Null,
    };
    let map_scan_pose = match (frames.scan_body, frames.scan_lidar, out.registered_cloud_body.as_ref()) {
        (Some(sb), Some(sl), Some(rc)) => json!({
            "stamp_s": rc.stamp_s,
            "frame_id": "map",
            "child_frame_id": "body",
            "pose": pose_val(&sb),
            "sensor_origin": pose_val(&sl),
        }),
        _ => Value::Null,
    };
    let state_estimation_at_scan = out.state_estimation_at_scan.map(|se| {
        let se_stamp = out.registered_cloud_body.as_ref().map_or(out.stamp_s, |c| c.stamp_s);
        json!({
            "stamp_s": se_stamp,
            "frame_id": "odom",
            "child_frame_id": "body",
            "pose": pose_val(&se),
        })
    });
    let degeneracy: Value =
        serde_json::from_str(&ltlio_geometry_json(out)).unwrap_or(Value::Null);

    let mut obj = json!({
        "schema_version": "lingtu.slam.status_snapshot.v1",
        "runtime_instance_id": runtime_instance_id(),
        "source": "cpp_cyclone_slam",
        "implementation": "rust_zenoh_slam",
        "backend": backend,
        "mode": mode,
        "state": health.state.as_str(),
        "reason": health.reason,
        "alive": out.alive,
        "has_odom": out.odometry_odom_body.is_some(),
        "snapshot_written_at_s": now_seconds(),
        "boottime_ns": now_boottime_ns(),
        "stamp_s": out.stamp_s,
        "confidence": health.confidence,
        "localization_quality": localization_quality,
        "odom_prior_enabled": out.odom_prior_enabled,
        "odom_prior_active": out.odom_prior_active,
        "odom_prior_age_s": out.odom_prior_age_s,
        "odom_prior_error_xy_m": out.odom_prior_error_xy_m,
        "odom_prior_map_points": out.odom_prior_map_points,
        "ltlio_velocity": {
            "x": out.ltlio_velocity_x,
            "y": out.ltlio_velocity_y,
            "z": out.ltlio_velocity_z,
        },
        "ltlio_degeneracy": degeneracy,
        "ltlio_lidar_update": ltlio_lidar_update_val(&out.ltlio_lidar_update),
        "elevator": elevator_val(&out.elevator),
    });
    let part2 = json!({
        "status_target_hz": rates.status_target_hz,
        "imu_input": imu_frame_input_val(imu_frame_input),
        "imu_input_hz": rates.imu_input_hz,
        "lidar_input_hz": rates.lidar_input_hz,
        "slam_tick_hz": rates.slam_tick_hz,
        "processed_scan_hz": rates.processed_scan_hz,
        "registered_points": registered_points,
        "observation_sequence": out.observation_sequence,
        "source_epoch": out.source_epoch,
        "map_points": map_points,
        "saved_map_points": saved_map_points,
        "saved_map_revision": out.saved_map_revision,
        "global_mapping": global_mapping_val(out),
        "registered_cloud_frame_id": registered_cloud_frame_id,
        "map_cloud_frame_id": map_cloud_frame_id,
        "saved_map_cloud_frame_id": saved_map_cloud_frame_id,
        "imu_buffer": out.imu_buffer,
        "lidar_buffer": out.lidar_buffer,
        "imu_batch": out.imu_batch,
        "scan_start_s": out.scan_start_s,
        "scan_end_s": out.scan_end_s,
        "last_imu_s": out.last_imu_s,
        "sync_wait_count": out.sync_wait_count,
        "imu_rollback_count": out.imu_rollback_count,
        "lidar_rollback_count": out.lidar_rollback_count,
        "dropped_lidar_frames": out.dropped_lidar_frames,
        "dropped_imu_frames": out.dropped_imu_frames,
    });
    let part3 = json!({
        "map_loaded": out.map_loaded,
        "map_frame_jump": out.map_frame_jump,
        "map_frame_jump_sequence": out.map_frame_jump_sequence,
        "relocalization_supported": out.relocalization_supported,
        "saved_map_relocalization_supported": out.saved_map_relocalization_supported,
        "global_relocalization_supported": out.global_relocalization_supported,
        "track_against_map": {
            "enabled": tracking.enabled,
            "period_s": tracking.period_s,
            "consecutive_failures": tracking.consecutive_failures,
            "attempts": tracking.attempts,
            "successes": tracking.successes,
            "rejections": tracking.rejections,
            "waits": tracking.waits,
            "last_success_age_s": tracking.last_success_age_s,
            "async_in_flight": tracking.async_in_flight,
            "global_cooldown_remaining_s": tracking.global_cooldown_remaining_s,
            "stale_after_s": health.stale_after_s,
            "degraded": health.degraded,
        },
        "relocalization_state": out.relocalization_state,
        "relocalization_progress": relocalization_progress_val(out),
        "last_relocalization_message": out.last_relocalization_message,
        "relocalization_quality": out.relocalization_quality,
        "relocalization_map_body": out.relocalization_map_body.as_ref().map(pose_val),
        "relocalization_refine_backend": out.relocalization_refine_backend,
        "relocalization_refine_iterations": out.relocalization_refine_iterations,
        "relocalization_refine_inliers": out.relocalization_refine_inliers,
        "relocalization_refine_input_points": out.relocalization_refine_input_points,
        "relocalization_refine_evaluated_points": out.relocalization_refine_evaluated_points,
        "relocalization_min_inliers": out.relocalization_min_inliers,
        "relocalization_min_evaluated_points": out.relocalization_min_evaluated_points,
        "relocalization_refine_support_ratio": out.relocalization_refine_support_ratio,
        "relocalization_refine_overlap_inlier_ratio": out.relocalization_refine_overlap_inlier_ratio,
        "relocalization_refine_converged": out.relocalization_refine_converged,
        "relocalization_refine_pos_cov_trace": out.relocalization_refine_pos_cov_trace,
        "scene_mode": out.scene_mode,
        "gnss_fusion_health": gnss_fusion_health_val(&out.gnss_fusion_health),
        "map_odom_tf": map_odom_tf_val(out.map_odom_tf.as_ref(), out.stamp_s),
        "map_odometry": map_odometry,
        "map_scan_pose": map_scan_pose,
        "state_estimation_at_scan": state_estimation_at_scan,
        "rss_bytes": lingtu_zenoh_bus::process_rss_bytes(),
        "odometry": {
            "frame_id": "odom",
            "child_frame_id": "body",
            "pose": pose_val(&pose),
        },
    });
    if let Some(dst) = obj.as_object_mut() {
        for part in [part2, part3] {
            if let Value::Object(extra) = part {
                dst.extend(extra);
            }
        }
    }
    if env_or_empty("LINGTU_ENV") == "sim" {
        obj["native_product"] = json!({
            "product": env_or_empty("LINGTU_PRODUCT"),
            "product_session_id": product_session_id(),
        });
    }
    obj.to_string()
}

// ============================================================================
// Atomic File & Binary Cloud Snapshot Writers
// ============================================================================

pub fn write_bytes_atomic(path: &Path, bytes: &[u8], label: &str) -> bool {
    if path.as_os_str().is_empty() {
        return false;
    }
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            if let Err(err) = fs::create_dir_all(parent) {
                eprintln!("{label} mkdir failed: {}: {err}", parent.display());
                return false;
            }
        }
    }
    let seq = ATOMIC_FILE_SEQ.fetch_add(1, Ordering::Relaxed);
    let tmp_name = format!(
        "{}.tmp.{}.{}",
        path.file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("snapshot"),
        std::process::id(),
        seq
    );
    let tmp_path = path.with_file_name(tmp_name);
    let write_res = (|| -> std::io::Result<()> {
        let mut f = File::create(&tmp_path)?;
        f.write_all(bytes)?;
        f.flush()?;
        Ok(())
    })();
    if let Err(err) = write_res {
        eprintln!("{label} write failed: {}: {err}", tmp_path.display());
        let _ = fs::remove_file(&tmp_path);
        return false;
    }
    for attempt in 0..10 {
        match fs::rename(&tmp_path, path) {
            Ok(()) => return true,
            Err(err) => {
                #[cfg(windows)]
                {
                    let _ = fs::remove_file(path);
                    if fs::rename(&tmp_path, path).is_ok() {
                        return true;
                    }
                    if attempt < 9 {
                        thread::sleep(Duration::from_millis(5));
                        continue;
                    }
                }
                #[cfg(not(windows))]
                let _ = attempt;
                eprintln!(
                    "{label} replace failed: {} -> {}: {err}",
                    tmp_path.display(),
                    path.display()
                );
                let _ = fs::remove_file(&tmp_path);
                return false;
            }
        }
    }
    let _ = fs::remove_file(&tmp_path);
    false
}

pub fn write_text_atomic(path: &str, text: &str) -> bool {
    if path.is_empty() {
        return false;
    }
    let mut buf = Vec::with_capacity(text.len() + 1);
    buf.extend_from_slice(text.as_bytes());
    buf.push(b'\n');
    write_bytes_atomic(Path::new(path), &buf, "status_json")
}

pub fn write_cloud_snapshot_atomic(
    path: &Path,
    stamp_s: f64,
    frame_id: &str,
    points: &[PointXyzit],
) -> bool {
    const COLS: u32 = 4;
    let n = points.len() as u32;
    let frame_bytes = frame_id.as_bytes();
    let mut payload = Vec::with_capacity(12 + 8 + frame_bytes.len() + (n as usize) * 16);
    payload.extend_from_slice(&n.to_le_bytes());
    payload.extend_from_slice(&COLS.to_le_bytes());
    payload.extend_from_slice(&stamp_s.to_le_bytes());
    payload.extend_from_slice(&(frame_bytes.len() as u32).to_le_bytes());
    payload.extend_from_slice(frame_bytes);
    for p in points {
        payload.extend_from_slice(&p.x.to_le_bytes());
        payload.extend_from_slice(&p.y.to_le_bytes());
        payload.extend_from_slice(&p.z.to_le_bytes());
        payload.extend_from_slice(&p.intensity.to_le_bytes());
    }
    write_bytes_atomic(path, &payload, "cloud_snapshot")
}

// ============================================================================
// Track Seed Persistence
// ============================================================================

pub fn load_track_seed(path: &str, map_path: &str) -> Option<Pose3d> {
    if path.is_empty() || map_path.is_empty() {
        return None;
    }
    let raw = fs::read_to_string(path).ok()?;
    let doc: Value = serde_json::from_str(&raw).ok()?;
    if doc.get("map_path")?.as_str()? != map_path {
        return None;
    }
    let pose_obj = doc.get("pose").unwrap_or(&doc);
    let x = pose_obj.get("x")?.as_f64()?;
    let y = pose_obj.get("y")?.as_f64()?;
    let z = pose_obj.get("z")?.as_f64()?;
    let qx = pose_obj.get("qx")?.as_f64()?;
    let qy = pose_obj.get("qy")?.as_f64()?;
    let qz = pose_obj.get("qz")?.as_f64()?;
    let qw = pose_obj.get("qw")?.as_f64()?;
    let quat_norm = (qx.hypot(qy)).hypot(qz.hypot(qw));
    if !x.is_finite()
        || !y.is_finite()
        || !z.is_finite()
        || !quat_norm.is_finite()
        || quat_norm <= 1.0e-12
    {
        return None;
    }
    let yaw = (2.0 * (qw * qz + qx * qy)).atan2(quat_norm * quat_norm - 2.0 * (qy * qy + qz * qz));
    Some(Pose3d {
        x,
        y,
        z,
        qx: 0.0,
        qy: 0.0,
        qz: (0.5 * yaw).sin(),
        qw: (0.5 * yaw).cos(),
    })
}

const GLOBAL_RELOC_COOLDOWN_BASE_S: f64 = 5.0;
const GLOBAL_RELOC_COOLDOWN_MAX_S: f64 = 20.0;

#[derive(Clone, Debug)]
struct MapTrackingState {
    enabled: bool,
    path: String,
    seed: Option<Pose3d>,
    seed_explicit: bool,
    failures: i32,
    attempts: u64,
    successes: u64,
    rejections: u64,
    waits: u64,
    last_success_s: f64,
    last_attempt_s: f64,
    last_scan_sequence: u64,
    in_flight_global: bool,
    global_failures: u32,
    global_cooldown_until_s: f64,
}

impl MapTrackingState {
    fn new(
        enabled: bool,
        map_path: String,
        explicit_pose: Option<Pose3d>,
        seed_file: &str,
    ) -> Self {
        let seed = explicit_pose.or_else(|| load_track_seed(seed_file, &map_path));
        Self {
            enabled,
            path: map_path,
            seed,
            seed_explicit: explicit_pose.is_some(),
            failures: 0,
            attempts: 0,
            successes: 0,
            rejections: 0,
            waits: 0,
            last_success_s: -1.0,
            last_attempt_s: -1.0,
            last_scan_sequence: 0,
            in_flight_global: false,
            global_failures: 0,
            global_cooldown_until_s: -1.0,
        }
    }

    fn reset_counters(&mut self) {
        self.failures = 0;
        self.successes = 0;
        self.last_success_s = -1.0;
        self.last_attempt_s = -1.0;
        self.last_scan_sequence = 0;
        self.reset_global_cooldown();
    }

    fn reset_global_cooldown(&mut self) {
        self.in_flight_global = false;
        self.global_failures = 0;
        self.global_cooldown_until_s = -1.0;
    }

    fn global_reloc_allowed(&self, now_s: f64) -> bool {
        self.global_cooldown_until_s < 0.0 || now_s >= self.global_cooldown_until_s
    }

    fn global_cooldown_remaining_s(&self, now_s: f64) -> f64 {
        if self.global_cooldown_until_s < 0.0 {
            0.0
        } else {
            (self.global_cooldown_until_s - now_s).max(0.0)
        }
    }

    fn note_global_failure(&mut self, now_s: f64) {
        self.global_failures = self.global_failures.saturating_add(1);
        let shift = (self.global_failures - 1).min(4);
        let cooldown = (GLOBAL_RELOC_COOLDOWN_BASE_S * (1u32 << shift) as f64)
            .min(GLOBAL_RELOC_COOLDOWN_MAX_S);
        self.global_cooldown_until_s = now_s + cooldown;
    }

    fn attempt_due(&self, now_s: f64, period_s: f64) -> bool {
        self.enabled && (self.last_attempt_s < 0.0 || now_s - self.last_attempt_s >= period_s)
    }

    fn reset_for_mode(
        &mut self,
        enabled: bool,
        map_path: &str,
        explicit_pose: Option<Pose3d>,
        seed_file: &str,
    ) {
        self.enabled = enabled;
        self.path = if enabled {
            map_path.to_owned()
        } else {
            String::new()
        };
        self.seed = if enabled {
            explicit_pose.or_else(|| {
                (!self.path.is_empty())
                    .then(|| load_track_seed(seed_file, &self.path))
                    .flatten()
            })
        } else {
            None
        };
        self.seed_explicit = enabled && explicit_pose.is_some();
        self.reset_counters();
    }

    fn reset_for_track_request(
        &mut self,
        requested_map_path: &str,
        explicit_pose: Option<Pose3d>,
        seed_file: &str,
    ) {
        let target_map = if requested_map_path.is_empty() {
            self.path.as_str()
        } else {
            requested_map_path
        };
        let (seed, seed_explicit) = if explicit_pose.is_some() {
            (explicit_pose, true)
        } else if !target_map.is_empty() && target_map == self.path && self.seed.is_some() {
            (self.seed, self.seed_explicit)
        } else {
            (load_track_seed(seed_file, target_map), false)
        };
        self.enabled = true;
        self.seed = seed;
        self.seed_explicit = seed_explicit;
        if !requested_map_path.is_empty() {
            self.path = requested_map_path.to_owned();
        }
        self.reset_counters();
    }

    fn set_loaded_map(&mut self, map_path: &str, seed_file: &str) {
        if map_path.is_empty() {
            return;
        }
        self.path = map_path.to_owned();
        self.seed = load_track_seed(seed_file, map_path);
        self.seed_explicit = false;
    }

    fn status(&self, now_s: f64, period_s: f64, async_in_flight: bool) -> RuntimeMapTrackingStatus {
        RuntimeMapTrackingStatus {
            enabled: self.enabled,
            period_s,
            map_id: map_id_from_path(&self.path),
            consecutive_failures: self.failures,
            attempts: self.attempts,
            successes: self.successes,
            rejections: self.rejections,
            waits: self.waits,
            last_success_age_s: if self.last_success_s > 0.0 {
                (now_s - self.last_success_s).max(0.0)
            } else {
                -1.0
            },
            async_in_flight,
            global_cooldown_remaining_s: self.global_cooldown_remaining_s(now_s),
        }
    }
}

pub fn save_track_seed(path: &str, map_path: &str, pose: Option<Pose3d>) {
    let Some(p) = pose else {
        return;
    };
    if path.is_empty() {
        return;
    }
    let body = json!({
        "schema_version": "lingtu.slam.track_seed.v1",
        "map_path": map_path,
        "pose": pose_val(&p),
    })
    .to_string();
    let _ = write_text_atomic(path, &body);
}

// ============================================================================
// RPC Helpers & Action Normalization
// ============================================================================

pub fn normalized_relocalization_action(action: &str) -> String {
    match action {
        "load-map" => "load_map".to_owned(),
        "relocalize" | "relocalize-saved-map" | "relocalize_saved_map" => {
            "seeded_relocalize".to_owned()
        }
        "global-relocalize" => "global_relocalize".to_owned(),
        "status" | "query-status" => "query_status".to_owned(),
        "track-against-map" | "enable-map-tracking" | "enable_map_tracking" => {
            "track_against_map".to_owned()
        }
        "disable-map-tracking" | "disable_map_tracking" => "disable_map_tracking".to_owned(),
        "reset" => "start_odometry".to_owned(),
        "pause-mapping"
        | "resume-mapping"
        | "restore-mapping"
        | "start-mapping"
        | "start-localization"
        | "start-odometry" => action.replace('-', "_"),
        other => other.to_owned(),
    }
}

fn is_track_against_map_input_wait(message: &str) -> bool {
    matches!(
        message,
        "registered_cloud_unavailable"
            | "registered_cloud_stale"
            | "waiting_for_scan"
            | "waiting_for_odometry"
            | "odometry_unavailable"
            | "waiting_for_elevator_exit"
            | "async_relocalization_transport_changed"
    )
}

fn snapshot_ack(
    request: &msg::SlamMapSnapshotRequest,
    success: bool,
    message: &str,
    out: &SlamOutputs,
) -> msg::SlamMapSnapshotAck {
    let runtime_session = product_session_id();
    let product_session_id = if runtime_session.is_empty() {
        request.product_session_id.clone()
    } else {
        runtime_session
    };
    let saved_cloud = out
        .saved_map_cloud_map
        .as_deref()
        .or(out.map_cloud_map.as_deref());
    let point_count = if out.saved_map_points > 0 {
        out.saved_map_points as u64
    } else if let Some(cloud) = saved_cloud {
        cloud.points.len() as u64
    } else {
        0
    };
    let frame_id = saved_cloud
        .filter(|c| !c.frame_id.is_empty())
        .map_or_else(|| "map".to_owned(), |c| c.frame_id.clone());
    // Prefer capture-time `out.stamp_s` over live `map_cloud_map` or loaded `saved_map_cloud_map`.
    let captured_stamp_s = if out.stamp_s.is_finite() && out.stamp_s > 0.0 {
        out.stamp_s
    } else {
        saved_cloud.map_or(out.stamp_s, |c| c.stamp_s)
    };
    let observation_sequence = if success && out.saved_map_observation_sequence > 0 {
        out.saved_map_observation_sequence
    } else {
        out.observation_sequence
    };
    let captured_at_ns = snapshot_timestamp_ns(captured_stamp_s).max(0) as u64;
    let healthy = out.alive
        && out.source_epoch > 0
        && observation_sequence > 0
        && point_count > 0
        && (out.state == SlamState::Mapping
            || out.state == SlamState::Tracking
            || (out.state == SlamState::Degraded
                && out.reason == "mapping_keyframe_capacity_reached"));
    let health_message = if healthy {
        "SLAM state is healthy".to_owned()
    } else if out.reason.is_empty() {
        "SLAM snapshot identity or health is incomplete".to_owned()
    } else {
        out.reason.clone()
    };

    msg::SlamMapSnapshotAck {
        request_id: request.request_id.clone(),
        map_id: request.map_id.clone(),
        success,
        message: message.to_owned(),
        output_path: request.output_path.clone(),
        runtime_instance_id: runtime_instance_id().to_owned(),
        product_session_id,
        reset_epoch: out.source_epoch,
        observation_sequence,
        captured_at_ns,
        frame_id,
        point_count,
        state: out.state.as_str().to_owned(),
        healthy,
        health_message,
    }
}

struct PendingMapSnapshot {
    request_id: String,
    map_id: String,
    product_session_id: String,
    output_path: String,
    source_epoch: u64,
    observation_sequence: u64,
    stamp_s: f64,
    state: SlamState,
    reason: String,
}

struct PendingMapLoad {
    request: msg::RelocalizationRequest,
    action: String,
}

impl PendingMapLoad {
    fn owns(&self, request_id: &str) -> bool {
        !request_id.is_empty() && self.request.request_id == request_id
    }
}

/// Bounded reply cache so 200 ms client retries on Zenoh never re-execute a completed command.
#[derive(Default)]
struct RecentRelocResponses {
    entries: std::collections::VecDeque<(String, msg::RelocalizationResponse)>,
}

impl RecentRelocResponses {
    const CAPACITY: usize = 32;

    fn get(&self, request_id: &str) -> Option<&msg::RelocalizationResponse> {
        if request_id.is_empty() {
            return None;
        }
        self.entries
            .iter()
            .rev()
            .find(|(id, _)| id == request_id)
            .map(|(_, resp)| resp)
    }

    fn record(&mut self, resp: &msg::RelocalizationResponse) {
        if resp.request_id.is_empty() {
            return;
        }
        if let Some((_, existing)) = self
            .entries
            .iter_mut()
            .find(|(id, _)| id == &resp.request_id)
        {
            *existing = resp.clone();
            return;
        }
        if self.entries.len() >= Self::CAPACITY {
            self.entries.pop_front();
        }
        self.entries.push_back((resp.request_id.clone(), resp.clone()));
    }
}

fn finish_pending_snapshot(
    pending: PendingMapSnapshot,
    ok: bool,
    message: &str,
    out: &SlamOutputs,
) -> msg::SlamMapSnapshotAck {
    let mut captured = out.clone();
    captured.source_epoch = pending.source_epoch;
    captured.observation_sequence = pending.observation_sequence;
    captured.saved_map_observation_sequence = pending.observation_sequence;
    captured.stamp_s = pending.stamp_s;
    captured.state = pending.state;
    captured.reason = pending.reason;
    captured.saved_map_cloud_map = None;
    let req = msg::SlamMapSnapshotRequest {
        request_id: pending.request_id,
        map_id: pending.map_id,
        product_session_id: pending.product_session_id,
        output_path: pending.output_path,
        ..msg::SlamMapSnapshotRequest::default()
    };
    snapshot_ack(&req, ok, message, &captured)
}

fn relocalization_response(
    request: &msg::RelocalizationRequest,
    success: bool,
    message: &str,
    out: &SlamOutputs,
    track_against_map_supported: bool,
    track_against_map_enabled: bool,
    track_against_map_failures: i32,
) -> msg::RelocalizationResponse {
    let action = normalized_relocalization_action(&request.action);
    let mut engine = if !request.engine.is_empty() {
        request.engine.clone()
    } else if action == "global_relocalize" {
        "bbs3d_gicp".to_owned()
    } else if action == "seeded_relocalize" {
        "seeded_gicp".to_owned()
    } else {
        "auto".to_owned()
    };
    if success && (action == "global_relocalize" || action == "seeded_relocalize") {
        engine = if out.relocalization_engine.is_empty() {
            "unknown".to_owned()
        } else {
            out.relocalization_engine.clone()
        };
    }
    let has_map_body = out.relocalization_map_body.is_some();
    let map_body = out
        .relocalization_map_body
        .as_ref()
        .map_or_else(msg::Pose::default, to_dds_pose);
    let has_map_odom = out.map_odom_tf.is_some();
    let map_odom = out
        .map_odom_tf
        .as_ref()
        .map_or_else(msg::Pose::default, |tf| to_dds_pose(&tf.pose));

    msg::RelocalizationResponse {
        request_id: request.request_id.clone(),
        action,
        engine,
        success,
        message: message.to_owned(),
        quality: out.relocalization_quality,
        map_loaded: out.map_loaded,
        has_map_body,
        map_body,
        has_map_odom,
        map_odom,
        state: out.state.as_str().to_owned(),
        refine_backend: out.relocalization_refine_backend.clone(),
        refine_iterations: out.relocalization_refine_iterations,
        refine_inliers: out.relocalization_refine_inliers,
        refine_input_points: out.relocalization_refine_input_points,
        refine_evaluated_points: out.relocalization_refine_evaluated_points,
        refine_support_ratio: out.relocalization_refine_support_ratio,
        refine_overlap_inlier_ratio: out.relocalization_refine_overlap_inlier_ratio,
        refine_converged: out.relocalization_refine_converged,
        refine_pos_cov_trace: out.relocalization_refine_pos_cov_trace,
        track_against_map_supported,
        track_against_map_enabled,
        track_against_map_failures,
    }
}

// ============================================================================
// Zenoh Bus Endpoints
// ============================================================================

fn log_zenoh_err(res: Result<(), String>, what: &str) {
    if let Err(err) = res {
        eprintln!("{what}: {err}");
    }
}

fn drain_subscriber<T: CdrDecode, F: FnMut(T)>(
    reader: &TypedSubscriber<T>,
    label: &str,
    max_samples: usize,
    mut handler: F,
) {
    for _ in 0..max_samples.max(1) {
        match reader.take() {
            Ok(Some((value, _))) => handler(value),
            Ok(None) => break,
            Err(err) => {
                eprintln!("zenoh take({label}): {err}");
                break;
            }
        }
    }
}

fn drain_latest_subscriber<T: CdrDecode, F: FnMut(T)>(
    reader: &TypedSubscriber<T>,
    label: &str,
    max_samples: usize,
    mut handler: F,
) {
    let mut latest: Option<T> = None;
    for _ in 0..max_samples.max(1) {
        match reader.take() {
            Ok(Some((value, _))) => latest = Some(value),
            Ok(None) => break,
            Err(err) => {
                eprintln!("zenoh take({label}): {err}");
                break;
            }
        }
    }
    if let Some(value) = latest {
        handler(value);
    }
}

struct ZenohSlamBus {
    _session: BusSession,
    lidar_reader: TypedSubscriber<msg::LivoxFrame>,
    imu_reader: TypedSubscriber<msg::Imu>,
    odom_prior_reader: TypedSubscriber<msg::Odometry>,
    gnss_fix_reader: TypedSubscriber<msg::GnssFix>,
    gnss_heading_reader: TypedSubscriber<msg::GnssHeading>,
    map_snapshot_request_reader: TypedSubscriber<msg::SlamMapSnapshotRequest>,
    geometry_applied_reader: TypedSubscriber<msg::SlamMapGeometryApplied>,
    relocalization_request_reader: TypedSubscriber<msg::RelocalizationRequest>,
    geometry_snapshot_writer: TypedPublisher<msg::SlamMapGeometrySnapshot>,
    geometry_published_epoch: u64,
    geometry_published_revision: u64,
    geometry_published_at: Option<Instant>,
    tf_writer: TypedPublisher<msg::TFMessage>,
    odom_writer: TypedPublisher<msg::Odometry>,
    state_writer: TypedPublisher<msg::Odometry>,
    registered_writer: TypedPublisher<msg::PointCloud2>,
    map_observation_writer: TypedPublisher<msg::MapObservation>,
    map_writer: TypedPublisher<msg::PointCloud2>,
    global_map_writer: TypedPublisher<msg::PointCloud2>,
    keyframe_chunk_writer: BusPublisher,
    pose_table_writer: BusPublisher,
    saved_map_writer: TypedPublisher<msg::PointCloud2>,
    map_snapshot_ack_writer: TypedPublisher<msg::SlamMapSnapshotAck>,
    relocalization_response_writer: TypedPublisher<msg::RelocalizationResponse>,
    quality_writer: TypedPublisher<msg::Float32>,
    health_writer: TypedPublisher<msg::Text>,
}

impl ZenohSlamBus {
    fn open(domain_id: i32) -> Result<Self, String> {
        let session = BusSession::open(domain_id, None)
            .map_err(|e| format!("zenoh session open failed: {e}"))?;
        let lidar_reader = session.declare_typed_subscriber::<msg::LivoxFrame>(
            topics::LIDAR_SCAN.wire_key,
            topics::LIDAR_SCAN.qos,
        )?;
        let imu_reader = session.declare_typed_subscriber::<msg::Imu>(
            topics::IMU.wire_key,
            topics::IMU.qos,
        )?;
        let odom_prior_reader = session.declare_typed_subscriber::<msg::Odometry>(
            topics::ODOM_PRIOR.wire_key,
            topics::ODOM_PRIOR.qos,
        )?;
        let gnss_fix_reader = session.declare_typed_subscriber::<msg::GnssFix>(
            topics::GNSS_FIX.wire_key,
            topics::GNSS_FIX.qos,
        )?;
        let gnss_heading_reader = session.declare_typed_subscriber::<msg::GnssHeading>(
            topics::GNSS_HEADING.wire_key,
            topics::GNSS_HEADING.qos,
        )?;
        let map_snapshot_request_reader = session
            .declare_typed_subscriber::<msg::SlamMapSnapshotRequest>(
                topics::SLAM_MAP_SNAPSHOT_REQUEST.wire_key,
                topics::SLAM_MAP_SNAPSHOT_REQUEST.qos,
            )?;
        let geometry_applied_reader = session
            .declare_typed_subscriber::<msg::SlamMapGeometryApplied>(
                topics::MAP_GEOMETRY_APPLIED.wire_key,
                topics::MAP_GEOMETRY_APPLIED.qos,
            )?;
        let relocalization_request_reader = session
            .declare_typed_subscriber::<msg::RelocalizationRequest>(
                topics::SLAM_RELOCALIZATION_REQUEST.wire_key,
                topics::SLAM_RELOCALIZATION_REQUEST.qos,
            )?;

        let geometry_snapshot_writer = session
            .declare_typed_publisher::<msg::SlamMapGeometrySnapshot>(
                topics::MAP_GEOMETRY_SNAPSHOT.wire_key,
                topics::MAP_GEOMETRY_SNAPSHOT.qos,
            )?;
        let tf_writer = session
            .declare_typed_publisher::<msg::TFMessage>(topics::TF.wire_key, topics::TF.qos)?;
        let odom_writer = session.declare_typed_publisher::<msg::Odometry>(
            topics::ODOMETRY.wire_key,
            topics::ODOMETRY.qos,
        )?;
        let state_writer = session.declare_typed_publisher::<msg::Odometry>(
            topics::STATE_ESTIMATION_AT_SCAN.wire_key,
            topics::STATE_ESTIMATION_AT_SCAN.qos,
        )?;
        let registered_writer = session.declare_typed_publisher::<msg::PointCloud2>(
            topics::REGISTERED_CLOUD.wire_key,
            topics::REGISTERED_CLOUD.qos,
        )?;
        let map_observation_writer = session.declare_typed_publisher::<msg::MapObservation>(
            topics::MAP_OBSERVATION.wire_key,
            topics::MAP_OBSERVATION.qos,
        )?;
        let map_writer = session.declare_typed_publisher::<msg::PointCloud2>(
            topics::MAP_CLOUD.wire_key,
            topics::MAP_CLOUD.qos,
        )?;
        let global_map_writer = session.declare_typed_publisher::<msg::PointCloud2>(
            topics::CUMULATIVE_MAP_CLOUD.wire_key,
            topics::CUMULATIVE_MAP_CLOUD.qos,
        )?;
        let keyframe_chunk_writer = session.declare_publisher(
            crate::online_loop::KEYFRAME_CHUNK_ZENOH_KEY,
            QosProfile::MapScene,
        )?;
        let pose_table_writer = session.declare_publisher(
            crate::online_loop::POSE_GRAPH_TABLE_ZENOH_KEY,
            QosProfile::MapScene,
        )?;
        let saved_map_writer = session.declare_typed_publisher::<msg::PointCloud2>(
            topics::SAVED_MAP_CLOUD.wire_key,
            topics::SAVED_MAP_CLOUD.qos,
        )?;
        let map_snapshot_ack_writer = session.declare_typed_publisher::<msg::SlamMapSnapshotAck>(
            topics::SLAM_MAP_SNAPSHOT_ACK.wire_key,
            topics::SLAM_MAP_SNAPSHOT_ACK.qos,
        )?;
        let relocalization_response_writer = session
            .declare_typed_publisher::<msg::RelocalizationResponse>(
                topics::SLAM_RELOCALIZATION_RESPONSE.wire_key,
                topics::SLAM_RELOCALIZATION_RESPONSE.qos,
            )?;
        let quality_writer = session.declare_typed_publisher::<msg::Float32>(
            topics::LOCALIZATION_QUALITY.wire_key,
            topics::LOCALIZATION_QUALITY.qos,
        )?;
        let health_writer = session.declare_typed_publisher::<msg::Text>(
            topics::LOCALIZATION_HEALTH.wire_key,
            topics::LOCALIZATION_HEALTH.qos,
        )?;

        Ok(Self {
            _session: session,
            lidar_reader,
            imu_reader,
            odom_prior_reader,
            gnss_fix_reader,
            gnss_heading_reader,
            map_snapshot_request_reader,
            geometry_applied_reader,
            relocalization_request_reader,
            geometry_snapshot_writer,
            geometry_published_epoch: 0,
            geometry_published_revision: 0,
            geometry_published_at: None,
            tf_writer,
            odom_writer,
            state_writer,
            registered_writer,
            map_observation_writer,
            map_writer,
            global_map_writer,
            keyframe_chunk_writer,
            pose_table_writer,
            saved_map_writer,
            map_snapshot_ack_writer,
            relocalization_response_writer,
            quality_writer,
            health_writer,
        })
    }

    fn drain_imu(&self, handler: impl FnMut(msg::Imu)) {
        drain_subscriber(&self.imu_reader, "imu", SENSOR_STREAM_MAX_SAMPLES, handler);
    }

    fn drain_lidar(&self, handler: impl FnMut(msg::LivoxFrame)) {
        drain_latest_subscriber(
            &self.lidar_reader,
            "lidar",
            SENSOR_STREAM_MAX_SAMPLES,
            handler,
        );
    }

    fn drain_odom_prior(&self, handler: impl FnMut(msg::Odometry)) {
        drain_subscriber(
            &self.odom_prior_reader,
            "odom_prior",
            SENSOR_STREAM_MAX_SAMPLES,
            handler,
        );
    }

    fn drain_gnss_fix(&self, handler: impl FnMut(msg::GnssFix)) {
        drain_latest_subscriber(
            &self.gnss_fix_reader,
            "gnss_fix",
            SENSOR_STREAM_BATCH_SAMPLES,
            handler,
        );
    }

    fn drain_gnss_heading(&self, handler: impl FnMut(msg::GnssHeading)) {
        drain_latest_subscriber(
            &self.gnss_heading_reader,
            "gnss_heading",
            SENSOR_STREAM_BATCH_SAMPLES,
            handler,
        );
    }

    fn drain_map_snapshot_requests(&self, handler: impl FnMut(msg::SlamMapSnapshotRequest)) {
        drain_subscriber(
            &self.map_snapshot_request_reader,
            "map_snapshot_request",
            SENSOR_STREAM_BATCH_SAMPLES,
            handler,
        );
    }

    fn drain_geometry_applied(&self, handler: impl FnMut(msg::SlamMapGeometryApplied)) {
        drain_subscriber(
            &self.geometry_applied_reader,
            "geometry_applied",
            SENSOR_STREAM_BATCH_SAMPLES,
            handler,
        );
    }

    fn drain_relocalization_requests(&self, handler: impl FnMut(msg::RelocalizationRequest)) {
        drain_subscriber(
            &self.relocalization_request_reader,
            "relocalization_request",
            SENSOR_STREAM_BATCH_SAMPLES,
            handler,
        );
    }

    fn write_geometry_snapshot(&mut self, snapshot: &MapGeometrySnapshot) {
        let now = Instant::now();
        if self.geometry_published_epoch == snapshot.reset_epoch
            && self.geometry_published_revision == snapshot.graph_revision
            && self
                .geometry_published_at
                .is_some_and(|t| now.saturating_duration_since(t) < Duration::from_secs(1))
        {
            return;
        }
        let message = msg::SlamMapGeometrySnapshot {
            reset_epoch: snapshot.reset_epoch,
            graph_revision: snapshot.graph_revision,
            captured_sequence: snapshot.captured_sequence,
            frame_id: snapshot.frame_id.clone(),
            frozen_dir: snapshot.frozen_dir.clone(),
            keyframe_count: snapshot.keyframe_count,
            captured_stamp_ns: snapshot.captured_stamp_ns,
            map_body: to_dds_pose(&snapshot.map_body),
            sensor_origin_z_m: snapshot.sensor_origin_z_m,
        };
        match self.geometry_snapshot_writer.publish(&message) {
            Ok(()) => {
                self.geometry_published_epoch = snapshot.reset_epoch;
                self.geometry_published_revision = snapshot.graph_revision;
                self.geometry_published_at = Some(now);
            }
            Err(err) => eprintln!("zenoh publish(geometry_snapshot): {err}"),
        }
    }

    fn write_tf(&self, msg: &msg::TFMessage) { log_zenoh_err(self.tf_writer.publish(msg), "zenoh publish(tf)"); }
    fn write_odom(&self, msg: &msg::Odometry) { log_zenoh_err(self.odom_writer.publish(msg), "zenoh publish(odom)"); }
    fn write_state(&self, msg: &msg::Odometry) { log_zenoh_err(self.state_writer.publish(msg), "zenoh publish(state)"); }
    fn has_registered_subscribers(&self) -> bool { self.registered_writer.matched_subscribers() > 0 }
    fn write_registered(&self, msg: &msg::PointCloud2) { log_zenoh_err(self.registered_writer.publish(msg), "zenoh publish(registered_cloud)"); }
    fn has_map_observation_subscribers(&self) -> bool { self.map_observation_writer.matched_subscribers() > 0 }
    fn write_map_observation(&self, msg: &msg::MapObservation) { log_zenoh_err(self.map_observation_writer.publish(msg), "zenoh publish(map_observation)"); }
    fn write_map(&self, msg: &msg::PointCloud2) { log_zenoh_err(self.map_writer.publish(msg), "zenoh publish(map_cloud)"); }
    fn has_map_subscribers(&self) -> bool { self.map_writer.matched_subscribers() > 0 }
    fn write_global_map(&self, msg: &msg::PointCloud2) { log_zenoh_err(self.global_map_writer.publish(msg), "zenoh publish(cumulative_map_cloud)"); }
    fn has_global_map_subscribers(&self) -> bool { self.global_map_writer.matched_subscribers() > 0 }
    fn has_keyframe_map_subscribers(&self) -> bool {
        self.keyframe_chunk_writer.matched_subscribers() > 0
            || self.pose_table_writer.matched_subscribers() > 0
    }
    fn write_keyframe_chunk(&self, bytes: &[u8]) {
        log_zenoh_err(self.keyframe_chunk_writer.publish_bytes(bytes), "zenoh publish(keyframe_chunk)");
    }
    fn write_pose_graph_table(&self, bytes: &[u8]) {
        log_zenoh_err(self.pose_table_writer.publish_bytes(bytes), "zenoh publish(pose_graph_table)");
    }
    fn write_saved_map(&self, msg: &msg::PointCloud2) { log_zenoh_err(self.saved_map_writer.publish(msg), "zenoh publish(saved_map_cloud)"); }
    fn has_saved_map_subscribers(&self) -> bool { self.saved_map_writer.matched_subscribers() > 0 }
    fn write_map_snapshot_ack(&self, ack: &msg::SlamMapSnapshotAck) { log_zenoh_err(self.map_snapshot_ack_writer.publish(ack), "zenoh publish(map_snapshot_ack)"); }
    fn write_relocalization_response(&self, resp: &msg::RelocalizationResponse) { log_zenoh_err(self.relocalization_response_writer.publish(resp), "zenoh publish(relocalization_response)"); }
    fn write_quality(&self, quality: f32) { log_zenoh_err(self.quality_writer.publish(&msg::Float32 { data: quality }), "zenoh publish(quality)"); }
    fn write_health(&self, health: String) { log_zenoh_err(self.health_writer.publish(&msg::Text { data: health }), "zenoh publish(health)"); }
}

fn read_reference_map_epoch(map_path: &str) -> (String, i64) {
    if map_path.is_empty() {
        return (String::new(), 0);
    }
    let mut dir = PathBuf::from(map_path);
    if !dir.is_dir() {
        if let Some(parent) = dir.parent() {
            dir = parent.to_path_buf();
        }
    }
    let epoch_file = dir.join(".content_epoch");
    let Ok(raw) = fs::read_to_string(&epoch_file) else {
        return (String::new(), 0);
    };
    let Ok(epoch) = raw.trim().parse::<i64>() else {
        return (String::new(), 0);
    };
    if epoch <= 0 {
        return (String::new(), 0);
    }
    let map_id = dir
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("")
        .to_owned();
    (map_id, epoch)
}

// ============================================================================
// Main Daemon Loop
// ============================================================================

pub fn run_slamd(cli: &SlamdCliConfig, stop_flag: &Arc<AtomicBool>) -> Result<(), String> {
    let mut backend = create_backend(&cli.backend)?;
    let slam_config = SlamConfig {
        backend: cli.backend.clone(),
        config_path: cli.config_path.clone(),
        ..SlamConfig::default()
    };
    let status = backend.configure(&slam_config);
    if !status.ok {
        return Err(format!("SLAM configure failed: {}", status.message));
    }

    let mut odometry_only = cli.mode == "odometry";
    let mut runtime_mode = if odometry_only {
        SlamMode::Mapping
    } else {
        cli.mode.parse::<SlamMode>()?
    };
    let mut resume_after_alignment =
        !odometry_only && runtime_mode == SlamMode::Mapping && !cli.map_path.is_empty();
    let mode_status = if odometry_only {
        backend.start_odometry()
    } else if resume_after_alignment {
        backend.restore_mapping(&cli.map_path)
    } else {
        backend.set_mode(runtime_mode, &cli.map_path)
    };
    if !mode_status.ok {
        return Err(format!("SLAM mode set failed: {}", mode_status.message));
    }
    if resume_after_alignment {
        runtime_mode = SlamMode::Localization;
    }

    let mut bus = ZenohSlamBus::open(cli.domain_id)?;
    let period = Duration::from_secs_f64(1.0 / cli.tick_hz);

    let mono_origin = Instant::now();
    // Positive monotonic seconds for internal rates and tracking windows (NTP-safe).
    let mono_s = || mono_origin.elapsed().as_secs_f64() + 1.0;
    let mut last_log_at: Option<Instant> = None;
    let mut last_status_json_at: Option<Instant> = None;
    let mut last_cloud_snapshot_at: Option<Instant> = None;
    let mut last_global_snapshot_epoch = 0_u64;
    let mut last_global_snapshot_revision = 0_u64;
    let mut last_registered_snapshot_epoch = 0_u64;
    let mut last_registered_snapshot_stamp_s = -1.0_f64;
    let mut last_map_snapshot_epoch = 0_u64;
    let mut last_map_snapshot_stamp_s = -1.0_f64;
    let mut last_saved_snapshot_epoch = 0_u64;
    let mut last_saved_snapshot_revision = 0_u64;
    let mut last_global_dds_epoch = 0_u64;
    let mut last_global_dds_revision = 0_u64;
    let mut last_global_dds_optimizations = 0_usize;
    let mut last_global_dds_at: Option<Instant> = None;
    let mut last_registered_cloud_stamp_s = -1.0_f64;
    let mut last_map_cloud_stamp_s = -1.0_f64;
    let mut last_odometry_stamp_s = -1.0_f64;
    let mut last_state_estimation_stamp_s = -1.0_f64;
    let mut last_tf_stamp_s = -1.0_f64;
    let mut last_tf_epoch = 0_u64;
    let mut last_tf_jump_seq = 0_u64;
    let mut last_tf_pose: Option<Pose3d> = None;
    let mut last_map_observation_epoch = 0_u64;
    let mut last_map_observation_sequence = 0_u64;
    let mut observation_reference_path = String::new();
    let mut observation_reference_id = String::new();
    let mut observation_reference_epoch = 0_i64;
    let mut pending_map_snapshot: Option<PendingMapSnapshot> = None;
    let mut pending_map_load: Option<PendingMapLoad> = None;
    let mut recent_reloc_responses = RecentRelocResponses::default();
    let mut last_lidar_scan_snapshot_stamp_s = -1.0_f64;

    let status_json_period = (cli.status_json_hz > 0.0)
        .then(|| Duration::from_secs_f64(1.0 / cli.status_json_hz));
    let cloud_snapshot_period = (cli.cloud_snapshot_hz > 0.0)
        .then(|| Duration::from_secs_f64(1.0 / cli.cloud_snapshot_hz));
    let log_status_period = (cli.log_status_s > 0.0)
        .then(|| Duration::from_secs_f64(cli.log_status_s));
    let lidar_scan_snapshot_period_s = if cli.lidar_scan_snapshot_hz > 0.0 {
        1.0 / cli.lidar_scan_snapshot_hz
    } else {
        0.0
    };

    let mut imu_input_rate = RateCounter::default();
    let mut imu_frame_input = ImuFrameInputStatus::default();
    let mut lidar_input_rate = RateCounter::default();
    let mut slam_tick_rate = RateCounter::default();
    let mut processed_scan_rate = RateCounter::default();

    let repeat_track_against_map = cli.track_against_map_period_s > 0.0;
    let track_against_map_period_s = cli.track_against_map_period_s;
    let mut tracking = MapTrackingState::new(
        runtime_mode == SlamMode::Localization && !cli.map_path.is_empty(),
        cli.map_path.clone(),
        cli.track_against_map_initial_pose,
        &cli.track_against_map_seed_file,
    );

    let mut manual_relocalization = ManualRelocalization::new();
    let mut travel_distance = TravelDistance::new();
    let mut last_snapshot_jump_seq: u64 = 0;
    let stop_file_path = (!cli.stop_file.is_empty()).then(|| PathBuf::from(&cli.stop_file));

    let send_reloc = |bus: &ZenohSlamBus,
                      cache: &mut RecentRelocResponses,
                      backend: &dyn SlamBackend,
                      req: &msg::RelocalizationRequest,
                      ok: bool,
                      message: &str,
                      loc_mode: bool,
                      track_on: bool,
                      track_fails: i32| {
        let out = backend.outputs();
        let resp = relocalization_response(req, ok, message, &out, loc_mode, track_on, track_fails);
        cache.record(&resp);
        bus.write_relocalization_response(&resp);
    };

    #[allow(clippy::too_many_arguments)]
    let finish_loaded_map = |bus: &ZenohSlamBus,
                             cache: &mut RecentRelocResponses,
                             backend: &mut dyn SlamBackend,
                             manual: &mut ManualRelocalization,
                             tracking: &mut MapTrackingState,
                             runtime_mode: &mut SlamMode,
                             resume_after_alignment: &mut bool,
                             odometry_only: &mut bool,
                             seed_file: &str,
                             req: &msg::RelocalizationRequest,
                             action: &str,
                             load_msg: &str| {
        match action {
            "start_localization" | "restore_mapping" => {
                let mode_st = if action == "restore_mapping" {
                    backend.restore_mapping_loaded(&req.map_path)
                } else {
                    backend.set_mode(SlamMode::Localization, "")
                };
                if mode_st.ok {
                    *runtime_mode = SlamMode::Localization;
                    *resume_after_alignment = action == "restore_mapping";
                    *odometry_only = false;
                    tracking.reset_for_mode(
                        true,
                        &req.map_path,
                        req.has_initial_pose.then(|| pose_from_dds(&req.initial_pose)),
                        seed_file,
                    );
                }
                send_reloc(
                    bus, cache, backend, req, mode_st.ok, &mode_st.message,
                    *runtime_mode == SlamMode::Localization, tracking.enabled, tracking.failures,
                );
            }
            "load_map" => {
                if !req.map_path.is_empty() {
                    tracking.set_loaded_map(&req.map_path, seed_file);
                }
                send_reloc(
                    bus, cache, backend, req, true, load_msg,
                    *runtime_mode == SlamMode::Localization, tracking.enabled, tracking.failures,
                );
            }
            "track_against_map" => {
                tracking.reset_for_track_request(
                    &req.map_path,
                    req.has_initial_pose.then(|| pose_from_dds(&req.initial_pose)),
                    seed_file,
                );
                send_reloc(
                    bus, cache, backend, req, true, "track_against_map_started",
                    true, true, tracking.failures,
                );
            }
            _ => {
                if !req.map_path.is_empty() {
                    tracking.set_loaded_map(&req.map_path, seed_file);
                }
                let guess = (action != "global_relocalize").then(|| pose_from_dds(&req.initial_pose));
                let search = if action == "global_relocalize" {
                    RelocalizationSearch::Global
                } else {
                    RelocalizationSearch::Automatic
                };
                let st = manual.start(
                    backend,
                    RelocalizationRequestIdentity {
                        request_id: req.request_id.clone(),
                        action: action.to_owned(),
                        engine: req.engine.clone(),
                    },
                    guess.as_ref(),
                    search,
                );
                if !st.ok {
                    send_reloc(
                        bus, cache, backend, req, false, &st.message,
                        *runtime_mode == SlamMode::Localization, tracking.enabled, tracking.failures,
                    );
                }
            }
        }
    };

    let write_manual_reply = |bus: &ZenohSlamBus,
                              cache: &mut RecentRelocResponses,
                              completion: &ManualRelocalizationCompletion,
                              outputs: &SlamOutputs,
                              mode: SlamMode,
                              track_enabled: bool,
                              track_failures: i32| {
        let pending_req = msg::RelocalizationRequest {
            request_id: completion.request.request_id.clone(),
            action: completion.request.action.clone(),
            engine: completion.request.engine.clone(),
            ..msg::RelocalizationRequest::default()
        };
        let resp = relocalization_response(
            &pending_req,
            completion.status.ok,
            &completion.status.message,
            outputs,
            mode == SlamMode::Localization,
            track_enabled,
            track_failures,
        );
        cache.record(&resp);
        bus.write_relocalization_response(&resp);
    };

    let mut next_tick = Instant::now();
    while !stop_flag.load(Ordering::Relaxed) {
        if stop_file_path.as_ref().is_some_and(|p| p.exists()) {
            break;
        }

        // 1. Drain IMU stream with strict frame contract validation.
        bus.drain_imu(|raw| {
            let validation = validate_imu_frame(Some(raw.header.frame_id.as_str()));
            if validation != ImuFrameValidation::Accepted {
                imu_frame_input.reject(validation);
                let rejected = imu_frame_input.rejected_frames();
                if rejected == 1 || rejected % 100 == 0 {
                    eprintln!(
                        "feedImu rejected: {} frame_id={} rejected={rejected}",
                        imu_frame_input.last_rejection_reason, raw.header.frame_id
                    );
                }
                return;
            }
            imu_frame_input.accept();
            imu_input_rate.mark(mono_s());
            let sample = to_imu_sample(&raw);
            let s = backend.feed_imu(&sample);
            if !s.ok {
                eprintln!("feedImu: {}", s.message);
            }
        });

        // 2. Drain LiDAR stream (latest frame only).
        bus.drain_lidar(|raw| {
            lidar_input_rate.mark(mono_s());
            let frame = to_lidar_frame(&raw);
            if !cli.cloud_snapshot_dir.is_empty() && lidar_scan_snapshot_period_s > 0.0 {
                let first_snapshot = last_lidar_scan_snapshot_stamp_s < 0.0;
                let new_frame = (frame.stamp_s - last_lidar_scan_snapshot_stamp_s).abs() > 1.0e-6;
                let frame_dt_s = if first_snapshot {
                    lidar_scan_snapshot_period_s
                } else {
                    frame.stamp_s - last_lidar_scan_snapshot_stamp_s
                };
                if new_frame
                    && (first_snapshot || frame_dt_s >= lidar_scan_snapshot_period_s * 0.9)
                {
                    last_lidar_scan_snapshot_stamp_s = frame.stamp_s;
                    let snap_path = Path::new(&cli.cloud_snapshot_dir).join("lidar_scan.bin");
                    write_cloud_snapshot_atomic(
                        &snap_path,
                        frame.stamp_s,
                        &frame.frame_id,
                        &frame.points,
                    );
                }
            }
            let s = backend.feed_lidar(&frame);
            if !s.ok {
                eprintln!("feedLidar: {}", s.message);
            }
        });

        // 3. Drain odom prior and dual-antenna RTK GNSS streams.
        bus.drain_odom_prior(|raw| {
            let sample = to_odom_sample(&raw);
            let s = backend.feed_visual_odom(&sample);
            if !s.ok {
                eprintln!("feedOdomPrior: {}", s.message);
            }
        });
        bus.drain_gnss_heading(|raw| {
            let sample = to_gnss_heading_sample(&raw);
            let _ = backend.feed_gnss_heading(&sample);
        });
        bus.drain_gnss_fix(|raw| {
            let sample = to_gnss_fix_sample(&raw);
            let _ = backend.feed_gnss_fix(&sample);
        });

        // 4. Drain typed SlamMapSnapshotRequest (/slam/map_command).
        bus.drain_map_snapshot_requests(|request| {
            let runtime_session = product_session_id();
            let reject = |bus: &ZenohSlamBus, backend: &dyn SlamBackend, reason: &str| {
                let out = backend.outputs();
                let ack = snapshot_ack(&request, false, reason, &out);
                bus.write_map_snapshot_ack(&ack);
            };
            if request.output_path.is_empty() {
                reject(&bus, backend.as_ref(), "missing_output_path");
                return;
            }
            if runtime_mode != SlamMode::Mapping || odometry_only {
                reject(&bus, backend.as_ref(), "mapping_mode_required");
                return;
            }
            if !runtime_session.is_empty()
                && !request.product_session_id.is_empty()
                && request.product_session_id != runtime_session
            {
                reject(&bus, backend.as_ref(), "product_session_mismatch");
                return;
            }
            if !request.save_patches {
                reject(&bus, backend.as_ref(), "save_without_patches_unsupported");
                return;
            }
            if pending_map_snapshot.is_some() {
                reject(&bus, backend.as_ref(), "map_snapshot_in_progress");
                return;
            }
            let cmd_st = backend.start_save_map_async(&request.output_path);
            if !cmd_st.ok {
                reject(&bus, backend.as_ref(), &cmd_st.message);
                return;
            }
            if backend.save_map_async_in_flight() {
                let captured = backend.outputs();
                pending_map_snapshot = Some(PendingMapSnapshot {
                    request_id: request.request_id,
                    map_id: request.map_id,
                    product_session_id: request.product_session_id,
                    output_path: request.output_path,
                    source_epoch: captured.source_epoch,
                    observation_sequence: captured.observation_sequence,
                    stamp_s: captured.stamp_s,
                    state: captured.state,
                    reason: captured.reason,
                });
                return;
            }
            let out = backend.outputs();
            if cmd_st.ok && bus.has_saved_map_subscribers() {
                if let Some(cloud) = out.saved_map_cloud_map.as_ref() {
                    bus.write_saved_map(&to_dds_cloud(cloud));
                }
            }
            let ack = snapshot_ack(&request, cmd_st.ok, &cmd_st.message, &out);
            bus.write_map_snapshot_ack(&ack);
        });

        // 5. Drain typed RelocalizationRequest (/slam/relocalization/request).
        bus.drain_relocalization_requests(|request| {
            let action = normalized_relocalization_action(&request.action);
            if action == "query_status" {
                let out = backend.outputs();
                let resp = relocalization_response(
                    &request, true, "status", &out,
                    runtime_mode == SlamMode::Localization, tracking.enabled, tracking.failures,
                );
                bus.write_relocalization_response(&resp);
                return;
            }
            if pending_map_load.as_ref().is_some_and(|p| p.owns(&request.request_id))
                || manual_relocalization.owns(&request.request_id)
            {
                return;
            }
            if let Some(cached) = recent_reloc_responses.get(&request.request_id) {
                bus.write_relocalization_response(cached);
                return;
            }
            if pending_map_load.is_some() || backend.load_map_async_in_flight() {
                if matches!(action.as_str(), "start_odometry" | "start_mapping") {
                    if let Some(cancelled_load) = pending_map_load.take() {
                        send_reloc(
                            &bus, &mut recent_reloc_responses, backend.as_ref(),
                            &cancelled_load.request, false, "map_load_cancelled_by_mode_switch",
                            runtime_mode == SlamMode::Localization, tracking.enabled, tracking.failures,
                        );
                    }
                } else {
                    send_reloc(
                        &bus, &mut recent_reloc_responses, backend.as_ref(), &request,
                        false, "map_load_in_progress",
                        runtime_mode == SlamMode::Localization, tracking.enabled, tracking.failures,
                    );
                    return;
                }
            }
            if is_slam_mode_command(&action) {
                if action == "start_localization" || action == "restore_mapping" {
                    if pending_map_snapshot.is_some() || backend.save_map_async_in_flight() {
                        send_reloc(
                            &bus, &mut recent_reloc_responses, backend.as_ref(), &request,
                            false, "map_snapshot_in_progress",
                            runtime_mode == SlamMode::Localization, tracking.enabled, tracking.failures,
                        );
                        return;
                    }
                    if request.map_path.is_empty() {
                        send_reloc(
                            &bus, &mut recent_reloc_responses, backend.as_ref(), &request,
                            false, "missing_map_path",
                            runtime_mode == SlamMode::Localization, tracking.enabled, tracking.failures,
                        );
                        return;
                    }
                    if manual_relocalization.pending() || backend.relocalize_async_in_flight() {
                        let cancelled = manual_relocalization.cancel(backend.as_mut());
                        let out = backend.outputs();
                        if let Some(c) = cancelled.as_ref() {
                            write_manual_reply(
                                &bus, &mut recent_reloc_responses, c, &out,
                                runtime_mode, tracking.enabled, tracking.failures,
                            );
                        }
                    }
                    let load_st = backend.start_load_map_async(&request.map_path);
                    if !load_st.ok {
                        send_reloc(
                            &bus, &mut recent_reloc_responses, backend.as_ref(), &request,
                            false, &load_st.message,
                            runtime_mode == SlamMode::Localization, tracking.enabled, tracking.failures,
                        );
                        return;
                    }
                    if backend.load_map_async_in_flight() {
                        pending_map_load = Some(PendingMapLoad { request, action });
                        return;
                    }
                    finish_loaded_map(
                        &bus, &mut recent_reloc_responses, backend.as_mut(),
                        &mut manual_relocalization, &mut tracking, &mut runtime_mode,
                        &mut resume_after_alignment, &mut odometry_only,
                        &cli.track_against_map_seed_file, &request, &action, &load_st.message,
                    );
                    return;
                }
                let mut mode_state = SlamModeRuntimeState {
                    runtime_mode,
                    resume_after_alignment,
                    odometry_only,
                };
                let mode_result = execute_slam_mode_command(
                    backend.as_mut(),
                    &mut manual_relocalization,
                    &mut mode_state,
                    &action,
                    &request.map_path,
                    pending_map_snapshot.is_some(),
                    !tracking.path.is_empty(),
                );
                runtime_mode = mode_state.runtime_mode;
                resume_after_alignment = mode_state.resume_after_alignment;
                odometry_only = mode_state.odometry_only;
                if mode_result.reset_map_tracking {
                    let target_path =
                        if action == "start_localization" || action == "restore_mapping" {
                            request.map_path.as_str()
                        } else {
                            ""
                        };
                    tracking.reset_for_mode(
                        runtime_mode == SlamMode::Localization,
                        target_path,
                        request.has_initial_pose.then(|| pose_from_dds(&request.initial_pose)),
                        &cli.track_against_map_seed_file,
                    );
                }
                let out = backend.outputs();
                if let Some(cancelled) = mode_result.cancelled_relocalization.as_ref() {
                    write_manual_reply(
                        &bus, &mut recent_reloc_responses, cancelled, &out,
                        runtime_mode, tracking.enabled, tracking.failures,
                    );
                }
                let resp = relocalization_response(
                    &request, mode_result.status.ok, &mode_result.status.message, &out,
                    runtime_mode == SlamMode::Localization, tracking.enabled, tracking.failures,
                );
                recent_reloc_responses.record(&resp);
                bus.write_relocalization_response(&resp);
                return;
            }
            // Let explicit user relocalization/map requests preempt an idle background
            // track_against_map worker (e.g. a 30s global BBS3D search) instead of
            // rejecting the operator click with async_relocalization_in_progress.
            if !manual_relocalization.pending()
                && backend.relocalize_async_in_flight()
                && matches!(
                    action.as_str(),
                    "seeded_relocalize" | "global_relocalize" | "track_against_map" | "load_map"
                )
            {
                backend.cancel_relocalize_async();
                tracking.in_flight_global = false;
            }
            if manual_relocalization.pending() || backend.relocalize_async_in_flight() {
                send_reloc(
                    &bus, &mut recent_reloc_responses, backend.as_ref(), &request,
                    false, "async_relocalization_in_progress",
                    runtime_mode == SlamMode::Localization, tracking.enabled, tracking.failures,
                );
                return;
            }
            if action == "disable_map_tracking" {
                tracking.enabled = false;
                tracking.in_flight_global = false;
                send_reloc(
                    &bus, &mut recent_reloc_responses, backend.as_ref(), &request,
                    true, "map_tracking_disabled",
                    runtime_mode == SlamMode::Localization, false, tracking.failures,
                );
                return;
            }
            if action == "track_against_map" {
                if runtime_mode != SlamMode::Localization {
                    send_reloc(
                        &bus, &mut recent_reloc_responses, backend.as_ref(), &request,
                        false, "localization_mode_required", false, false, 0,
                    );
                    return;
                }
                if !request.map_path.is_empty() {
                    let load_st = backend.start_load_map_async(&request.map_path);
                    if !load_st.ok {
                        send_reloc(
                            &bus, &mut recent_reloc_responses, backend.as_ref(), &request,
                            false, &load_st.message, false, false, 0,
                        );
                        return;
                    }
                    if backend.load_map_async_in_flight() {
                        pending_map_load = Some(PendingMapLoad { request, action });
                        return;
                    }
                }
                finish_loaded_map(
                    &bus, &mut recent_reloc_responses, backend.as_mut(),
                    &mut manual_relocalization, &mut tracking, &mut runtime_mode,
                    &mut resume_after_alignment, &mut odometry_only,
                    &cli.track_against_map_seed_file, &request, &action, "",
                );
                return;
            }
            let bad_reason = if !matches!(
                action.as_str(),
                "load_map" | "seeded_relocalize" | "global_relocalize"
            ) {
                Some("unsupported_relocalization_action")
            } else if action == "load_map" && request.map_path.is_empty() {
                Some("missing_map_path")
            } else if action != "load_map" && runtime_mode != SlamMode::Localization {
                Some("localization_mode_required")
            } else if action == "seeded_relocalize" && !request.has_initial_pose {
                Some("missing_initial_pose")
            } else {
                None
            };
            if let Some(reason) = bad_reason {
                send_reloc(
                    &bus, &mut recent_reloc_responses, backend.as_ref(), &request,
                    false, reason, false, false, 0,
                );
                return;
            }

            let load_msg = if action == "load_map" || !request.map_path.is_empty() {
                let load_st = backend.start_load_map_async(&request.map_path);
                if !load_st.ok {
                    let loc = if action == "load_map" { runtime_mode == SlamMode::Localization } else { false };
                    let trk = if action == "load_map" { tracking.enabled } else { false };
                    let fls = if action == "load_map" { tracking.failures } else { 0 };
                    send_reloc(
                        &bus, &mut recent_reloc_responses, backend.as_ref(), &request,
                        false, &load_st.message, loc, trk, fls,
                    );
                    return;
                }
                if backend.load_map_async_in_flight() {
                    pending_map_load = Some(PendingMapLoad { request, action });
                    return;
                }
                load_st.message
            } else {
                String::new()
            };
            finish_loaded_map(
                &bus, &mut recent_reloc_responses, backend.as_mut(),
                &mut manual_relocalization, &mut tracking, &mut runtime_mode,
                &mut resume_after_alignment, &mut odometry_only,
                &cli.track_against_map_seed_file, &request, &action, &load_msg,
            );
        });

        // 6. Tick backend and poll async completions.
        let tick_st = backend.tick();
        if !tick_st.ok {
            eprintln!("tick: {}", tick_st.message);
        }

        if pending_map_load.is_some() {
            if let Some(load_st) = backend.poll_load_map_async() {
                if let Some(pending) = pending_map_load.take() {
                    if !load_st.ok {
                        send_reloc(
                            &bus, &mut recent_reloc_responses, backend.as_ref(), &pending.request,
                            false, &load_st.message,
                            runtime_mode == SlamMode::Localization, tracking.enabled, tracking.failures,
                        );
                    } else {
                        finish_loaded_map(
                            &bus, &mut recent_reloc_responses, backend.as_mut(),
                            &mut manual_relocalization, &mut tracking, &mut runtime_mode,
                            &mut resume_after_alignment, &mut odometry_only,
                            &cli.track_against_map_seed_file, &pending.request, &pending.action,
                            &load_st.message,
                        );
                    }
                }
            }
        }

        if pending_map_snapshot.is_some() {
            if let Some(completed) = backend.poll_save_map_async() {
                if let Some(pending) = pending_map_snapshot.take() {
                    let out = backend.outputs();
                    if completed.ok && bus.has_saved_map_subscribers() {
                        if let Some(cloud) = out.saved_map_cloud_map.as_ref() {
                            bus.write_saved_map(&to_dds_cloud(cloud));
                        }
                    }
                    let ack =
                        finish_pending_snapshot(pending, completed.ok, &completed.message, &out);
                    bus.write_map_snapshot_ack(&ack);
                }
            }
        }

        slam_tick_rate.mark(mono_s());
        let mut out = backend.outputs();

        if let Some(completed) = manual_relocalization.poll(backend.as_mut()) {
            out = backend.outputs();
            if completed.status.ok {
                tracking.enabled = repeat_track_against_map;
                tracking.failures = 0;
                tracking.reset_global_cooldown();
                tracking.successes += 1;
                tracking.last_success_s = mono_s();
                tracking.last_attempt_s = tracking.last_success_s;
                tracking.last_scan_sequence = 0;
                tracking.seed = None;
                tracking.seed_explicit = false;
                if !tracking.path.is_empty() {
                    save_track_seed(
                        &cli.track_against_map_seed_file,
                        &tracking.path,
                        out.relocalization_map_body,
                    );
                }
            }
            write_manual_reply(
                &bus,
                &mut recent_reloc_responses,
                &completed,
                &out,
                runtime_mode,
                tracking.enabled,
                tracking.failures,
            );
        }

        // 7. Periodic / startup track-against-map scheduler.
        if tracking.enabled && !manual_relocalization.pending() && pending_map_load.is_none() {
            let t = mono_s();
            if let Some(completed) = backend.poll_relocalize_async() {
                let was_global = std::mem::take(&mut tracking.in_flight_global);
                out = backend.outputs();
                if completed.ok {
                    tracking.seed = None;
                    tracking.seed_explicit = false;
                    tracking.failures = 0;
                    tracking.reset_global_cooldown();
                    tracking.successes += 1;
                    tracking.last_success_s = t;
                    if !repeat_track_against_map {
                        tracking.enabled = false;
                    }
                } else if is_track_against_map_input_wait(&completed.message) {
                    tracking.waits += 1;
                    eprintln!("track_against_map waiting: {}", completed.message);
                } else {
                    tracking.failures += 1;
                    tracking.rejections += 1;
                    if was_global {
                        tracking.note_global_failure(t);
                    }
                    eprintln!(
                        "track_against_map: {} engine={} fitness={:.4} overlap={:.3} inliers={}/{}",
                        completed.message,
                        out.relocalization_engine,
                        out.relocalization_quality,
                        out.relocalization_refine_overlap_inlier_ratio,
                        out.relocalization_refine_inliers,
                        out.relocalization_refine_evaluated_points,
                    );
                    if should_discard_track_seed(
                        tracking.seed_explicit,
                        tracking.successes,
                        tracking.failures,
                    ) {
                        if tracking.seed.take().is_some() {
                            if !tracking.seed_explicit && tracking.successes == 0 {
                                tracking.last_attempt_s = -1.0;
                            }
                            eprintln!(
                                "track_against_map degraded after repeated localization failures; discarded saved seed"
                            );
                        }
                    } else if tracking.failures > TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT
                        && tracking.failures % 10 == 0
                    {
                        eprintln!(
                            "track_against_map still degraded after {} consecutive failures; retrying",
                            tracking.failures
                        );
                    }
                }
                if completed.ok && !tracking.path.is_empty() {
                    save_track_seed(
                        &cli.track_against_map_seed_file,
                        &tracking.path,
                        out.relocalization_map_body,
                    );
                }
            }
            if tracking.attempt_due(t, track_against_map_period_s) {
                tracking.last_attempt_s = t;
                if backend.relocalize_async_in_flight() {
                    tracking.waits += 1;
                    eprintln!("track_against_map waiting: async_relocalization_in_progress");
                } else if out.observation_sequence == 0 {
                    tracking.waits += 1;
                    eprintln!("track_against_map waiting: registered_cloud_unavailable");
                } else if out.observation_sequence == tracking.last_scan_sequence {
                    tracking.waits += 1;
                    eprintln!("track_against_map waiting: registered_cloud_stale");
                } else if let Some(search) = map_tracking_search(
                    &out,
                    tracking.seed.is_some(),
                    tracking.seed_explicit,
                    tracking.failures,
                ) {
                    if search == RelocalizationSearch::Global && !tracking.global_reloc_allowed(t) {
                        tracking.waits += 1;
                        eprintln!("track_against_map waiting: global_relocalization_cooldown");
                    } else {
                        tracking.last_scan_sequence = out.observation_sequence;
                        tracking.attempts += 1;
                        let recovery_seed = if tracking.seed.is_none()
                            && search == RelocalizationSearch::Automatic
                        {
                            jump_recovery_seed(&out, tracking.failures)
                        } else {
                            None
                        };
                        let effective_seed = tracking.seed.or(recovery_seed);
                        let effective_search = if recovery_seed.is_some() {
                            RelocalizationSearch::LocalRecovery
                        } else {
                            search
                        };
                        let start_st = backend
                            .start_relocalize_async(effective_seed.as_ref(), effective_search);
                        if !start_st.ok && is_track_against_map_input_wait(&start_st.message) {
                            tracking.waits += 1;
                            eprintln!("track_against_map waiting: {}", start_st.message);
                        } else if !start_st.ok {
                            tracking.failures += 1;
                            tracking.rejections += 1;
                            if effective_search == RelocalizationSearch::Global {
                                tracking.note_global_failure(t);
                            }
                            out = backend.outputs();
                            eprintln!(
                                "track_against_map: {} engine={} fitness={:.4} overlap={:.3} inliers={}/{}",
                                start_st.message,
                                out.relocalization_engine,
                                out.relocalization_quality,
                                out.relocalization_refine_overlap_inlier_ratio,
                                out.relocalization_refine_inliers,
                                out.relocalization_refine_evaluated_points,
                            );
                            if should_discard_track_seed(
                                tracking.seed_explicit,
                                tracking.successes,
                                tracking.failures,
                            ) {
                                if !tracking.seed_explicit && tracking.successes == 0 {
                                    tracking.last_attempt_s = -1.0;
                                }
                                tracking.seed = None;
                            }
                        } else {
                            tracking.in_flight_global =
                                effective_search == RelocalizationSearch::Global;
                            if recovery_seed.is_some() {
                                eprintln!(
                                    "track_against_map local recovery start failures={} scan_sequence={} stamp={:.6}",
                                    tracking.failures, out.observation_sequence, out.stamp_s
                                );
                            } else {
                                eprintln!(
                                    "track_against_map async start scan_sequence={} stamp={:.6}",
                                    out.observation_sequence, out.stamp_s
                                );
                            }
                        }
                    }
                } else {
                    tracking.last_scan_sequence = out.observation_sequence;
                    tracking.waits += 1;
                    eprintln!("track_against_map waiting: initial_pose_required");
                }
            }
        }

        travel_distance.update(&out);

        if resume_after_alignment
            && matches!(out.relocalization_state.as_str(), "completed" | "localized")
            && out.map_odom_tf.is_some()
        {
            let resumed = backend.set_mode(SlamMode::Mapping, "");
            if resumed.ok {
                let _ = backend.pause_mapping(false);
                runtime_mode = SlamMode::Mapping;
                resume_after_alignment = false;
                tracking.enabled = false;
                out = backend.outputs();
            }
        }

        // 8. Map geometry snapshot / applied handshake.
        bus.drain_geometry_applied(|ack| {
            backend.acknowledge_map_geometry(
                ack.reset_epoch,
                ack.graph_revision,
                ack.success,
                &ack.message,
            );
        });
        if let Some(geometry) = backend.map_geometry_snapshot() {
            bus.write_geometry_snapshot(&geometry);
        }

        // 9. Publish outputs over Zenoh.
        let tracking_status_t = mono_s();
        let tracking_status = tracking.status(
            tracking_status_t,
            track_against_map_period_s,
            backend.relocalize_async_in_flight(),
        );
        let health = projected_health(&out, &tracking_status);

        if let Some(tf) = out.map_odom_tf.as_ref() {
            // Avoid spamming frozen /tf timestamps when both IMU and LiDAR stop streaming.
            let tf_changed = (out.stamp_s - last_tf_stamp_s).abs() > 1.0e-6
                || out.source_epoch != last_tf_epoch
                || out.map_frame_jump_sequence != last_tf_jump_seq
                || last_tf_pose != Some(tf.pose);
            if tf_changed {
                last_tf_stamp_s = out.stamp_s;
                last_tf_epoch = out.source_epoch;
                last_tf_jump_seq = out.map_frame_jump_sequence;
                last_tf_pose = Some(tf.pose);
                bus.write_tf(&to_dds_tf_message(tf, out.stamp_s));
            }
        } else {
            last_tf_pose = None;
        }
        if let Some(odom_pose) = out.odometry_odom_body.as_ref() {
            if (out.stamp_s - last_odometry_stamp_s).abs() > 1.0e-6 {
                if let Some(odom_msg) = to_dds_odom(
                    odom_pose,
                    out.stamp_s,
                    out.odometry_twist_body,
                    "odom",
                    "body",
                ) {
                    last_odometry_stamp_s = out.stamp_s;
                    bus.write_odom(&odom_msg);
                }
            }
        }
        if let Some(scan_state) = out.state_estimation_at_scan.as_ref() {
            let scan_stamp = if out.scan_end_s > 0.0 && out.scan_end_s.is_finite() {
                out.scan_end_s
            } else {
                out.stamp_s
            };
            if (scan_stamp - last_state_estimation_stamp_s).abs() > 1.0e-6 {
                if let Some(state_msg) = to_dds_odom(
                    scan_state,
                    scan_stamp,
                    out.odometry_twist_body,
                    "odom",
                    "body",
                ) {
                    last_state_estimation_stamp_s = scan_stamp;
                    bus.write_state(&state_msg);
                }
            }
        }

        let observation_is_new = out.source_epoch > last_map_observation_epoch
            || (out.source_epoch == last_map_observation_epoch
                && out.observation_sequence > last_map_observation_sequence);
        let want_obs = out.source_epoch > 0
            && out.observation_sequence > 0
            && observation_is_new
            && bus.has_map_observation_subscribers();
        let want_reg = bus.has_registered_subscribers();

        let mut packed_registered_cloud: Option<msg::PointCloud2> = None;
        if let Some(reg_cloud) = out.registered_cloud_body.as_ref() {
            if (reg_cloud.stamp_s - last_registered_cloud_stamp_s).abs() > 1.0e-6 {
                last_registered_cloud_stamp_s = reg_cloud.stamp_s;
                processed_scan_rate.mark(mono_s());
                if want_reg || want_obs {
                    let packed = to_dds_cloud(reg_cloud);
                    if want_reg {
                        bus.write_registered(&packed);
                    }
                    if want_obs {
                        packed_registered_cloud = Some(packed);
                    }
                }
            }
        }

        if want_obs {
            if let Some(mut observation) = to_dds_map_observation(
                &out,
                &cli.body_sensor,
                runtime_mode,
                &health,
                packed_registered_cloud,
            ) {
                if tracking.path != observation_reference_path {
                    observation_reference_path = tracking.path.clone();
                    let (ref_id, ref_epoch) = read_reference_map_epoch(&tracking.path);
                    observation_reference_id = ref_id;
                    observation_reference_epoch = ref_epoch;
                }
                if observation.pose_state != "MAPPING" {
                    observation.reference_map_id = observation_reference_id.clone();
                    observation.reference_map_content_epoch = observation_reference_epoch;
                }
                bus.write_map_observation(&observation);
                last_map_observation_epoch = out.source_epoch;
                last_map_observation_sequence = out.observation_sequence;
            }
        }

        if let Some(map_cloud) = out.map_cloud_map.as_ref() {
            if (map_cloud.stamp_s - last_map_cloud_stamp_s).abs() > 1.0e-6 {
                last_map_cloud_stamp_s = map_cloud.stamp_s;
                if bus.has_map_subscribers() {
                    bus.write_map(&to_dds_cloud(map_cloud));
                }
            }
        }

        if let Some(global_cloud) = out.global_map_cloud.as_ref() {
            let changed = last_global_dds_epoch != out.source_epoch
                || last_global_dds_revision != out.global_map_revision;
            if changed && bus.has_global_map_subscribers() {
                let urgent = last_global_dds_at.is_none()
                    || last_global_dds_epoch != out.source_epoch
                    || last_global_dds_optimizations != out.global_map_optimizations;
                let due = urgent
                    || last_global_dds_at
                        .is_none_or(|t| t.elapsed() >= Duration::from_secs(1));
                if due {
                    bus.write_global_map(&to_dds_cloud(global_cloud));
                    last_global_dds_epoch = out.source_epoch;
                    last_global_dds_revision = out.global_map_revision;
                    last_global_dds_optimizations = out.global_map_optimizations;
                    last_global_dds_at = Some(Instant::now());
                }
            }
        }

        let (kf_chunks, pose_table) = backend.drain_keyframe_map_updates();
        if bus.has_keyframe_map_subscribers() {
            for chunk in &kf_chunks {
                bus.write_keyframe_chunk(chunk);
            }
            if let Some(table) = pose_table.as_deref() {
                bus.write_pose_graph_table(table);
            }
        }

        // 10. Optional binary cloud snapshots.
        if let Some(snap_period) = cloud_snapshot_period {
            if !cli.cloud_snapshot_dir.is_empty()
                && interval_due(&mut last_cloud_snapshot_at, Instant::now(), snap_period)
            {
                let base = Path::new(&cli.cloud_snapshot_dir);
                if let Some(c) = out.registered_cloud_body.as_ref() {
                    if (last_registered_snapshot_epoch != out.source_epoch
                        || last_registered_snapshot_stamp_s != c.stamp_s)
                        && write_cloud_snapshot_atomic(
                            &base.join("registered_cloud.bin"),
                            c.stamp_s,
                            &c.frame_id,
                            &c.points,
                        )
                    {
                        last_registered_snapshot_epoch = out.source_epoch;
                        last_registered_snapshot_stamp_s = c.stamp_s;
                    }
                }
                if let Some(c) = out.map_cloud_map.as_ref() {
                    if (last_map_snapshot_epoch != out.source_epoch
                        || last_map_snapshot_stamp_s != c.stamp_s)
                        && write_cloud_snapshot_atomic(
                            &base.join("map_cloud.bin"),
                            c.stamp_s,
                            &c.frame_id,
                            &c.points,
                        )
                    {
                        last_map_snapshot_epoch = out.source_epoch;
                        last_map_snapshot_stamp_s = c.stamp_s;
                    }
                }
                if runtime_mode == SlamMode::Localization {
                    if let Some(c) = out.saved_map_cloud_map.as_ref() {
                        if (last_saved_snapshot_epoch != out.source_epoch
                            || last_saved_snapshot_revision != out.saved_map_revision)
                            && write_cloud_snapshot_atomic(
                                &base.join("saved_map_cloud.bin"),
                                c.stamp_s,
                                &c.frame_id,
                                &c.points,
                            )
                        {
                            last_saved_snapshot_epoch = out.source_epoch;
                            last_saved_snapshot_revision = out.saved_map_revision;
                        }
                    }
                }
                if let Some(c) = out.global_map_cloud.as_ref() {
                    if last_global_snapshot_epoch != out.source_epoch
                        || last_global_snapshot_revision != out.global_map_revision
                    {
                        let meta_json = global_mapping_json(&out);
                        if write_cloud_snapshot_atomic(
                            &base.join("global_map_cloud.bin"),
                            c.stamp_s,
                            &c.frame_id,
                            &c.points,
                        ) && write_bytes_atomic(
                            &base.join("global_map_cloud.meta.json"),
                            meta_json.as_bytes(),
                            "global_map_metadata",
                        ) {
                            last_global_snapshot_epoch = out.source_epoch;
                            last_global_snapshot_revision = out.global_map_revision;
                        }
                    }
                }
            }
        }

        // 11. Quality, health, atomic slam.status.json, and periodic diagnostics log.
        let mode_label = if odometry_only {
            "odometry"
        } else {
            runtime_mode.as_str()
        };
        out.mode = mode_label.to_owned();
        project_pending_bbs_reloc_state(&mut out, &tracking);
        bus.write_quality(projected_localization_quality(&out, &health) as f32);
        bus.write_health(health_json(&out, &tracking_status, &imu_frame_input));

        if let Some(status_period) = status_json_period {
            if !cli.status_json_path.is_empty()
                && interval_due(&mut last_status_json_at, Instant::now(), status_period)
            {
                let rates = RuntimeRates {
                    status_target_hz: cli.status_json_hz,
                    imu_input_hz: imu_input_rate.hz(),
                    lidar_input_hz: lidar_input_rate.hz(),
                    slam_tick_hz: slam_tick_rate.hz(),
                    processed_scan_hz: processed_scan_rate.hz(),
                };
                let mut snap_out = out.clone();
                if snap_out.map_frame_jump_sequence < last_snapshot_jump_seq {
                    // Backend reset cleared SlamOutputs counters; rebase cursor before latching.
                    last_snapshot_jump_seq = 0;
                }
                if snap_out.map_frame_jump_sequence > last_snapshot_jump_seq {
                    // Latch discrete relocalization jumps across 50 Hz ticks until 10 Hz snapshot emits them.
                    snap_out.map_frame_jump = true;
                    last_snapshot_jump_seq = snap_out.map_frame_jump_sequence;
                }
                let snapshot = status_snapshot_json(
                    &snap_out,
                    &slam_config.backend,
                    mode_label,
                    &rates,
                    &tracking_status,
                    &imu_frame_input,
                    &cli.body_sensor,
                    &travel_distance,
                );
                let _ = write_text_atomic(&cli.status_json_path, &snapshot);
            }
        }

        if let Some(log_period) = log_status_period {
            if interval_due(&mut last_log_at, Instant::now(), log_period) {
                let reg_pts = out
                    .registered_cloud_body
                    .as_ref()
                    .map_or(0, |c| c.points.len());
                let map_pts = out.map_cloud_map.as_ref().map_or(0, |c| c.points.len());
                let pose = out.odometry_odom_body.unwrap_or_default();
                eprintln!(
                    "slam_status state={} reason={} quality={:.3} lidar_hz={:.1} imu_hz={:.1} \
imu_buffer={} lidar_buffer={} \
imu_batch={} drops_lidar={} drops_imu={} registered_points={} map_points={} odom={} \
odom_prior={} prior_age={:.3} prior_error_xy={:.3} prior_map_points={} \
x={:.3} y={:.3} z={:.3} stamp={:.3}",
                    out.state.as_str(),
                    out.reason,
                    out.localization_quality,
                    lidar_input_rate.hz(),
                    imu_input_rate.hz(),
                    out.imu_buffer,
                    out.lidar_buffer,
                    out.imu_batch,
                    out.dropped_lidar_frames,
                    out.dropped_imu_frames,
                    reg_pts,
                    map_pts,
                    i32::from(out.odometry_odom_body.is_some()),
                    i32::from(out.odom_prior_active),
                    out.odom_prior_age_s,
                    out.odom_prior_error_xy_m,
                    out.odom_prior_map_points,
                    pose.x,
                    pose.y,
                    pose.z,
                    out.stamp_s
                );
            }
        }

        next_tick += period;
        let steady_now = Instant::now();
        if next_tick > steady_now {
            let sleep_dur = next_tick.saturating_duration_since(steady_now);
            thread::sleep(sleep_dur);
        } else {
            next_tick = steady_now;
        }
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn vec_args(items: &[&str]) -> Vec<String> {
        items.iter().map(|s| (*s).to_owned()).collect()
    }

    #[test]
    fn parses_cli_flags_and_validates_contracts() {
        let help = parse_args(&vec_args(&["--help"])).unwrap_err();
        assert!(help.starts_with("usage: slamd "));

        let cfg = parse_args(&vec_args(&[
            "--backend",
            "ltlio",
            "--mode",
            "localization",
            "--map-path",
            "/tmp/plant/map.pcd",
            "--config",
            "/tmp/mid360.yaml",
            "--domain-id",
            "42",
            "--status-file",
            "/tmp/slam.status.json",
            "--tick-hz",
            "25",
            "--track-against-map-period-s",
            "0",
            "--track-against-map-initial-pose",
            "1.5",
            "-2.0",
            "0.25",
            "0.5",
        ]))
        .expect("parse valid args");

        assert_eq!(cfg.backend, "ltlio");
        assert_eq!(cfg.mode, "localization");
        assert_eq!(cfg.map_path, "/tmp/plant/map.pcd");
        assert_eq!(cfg.config_path, "/tmp/mid360.yaml");
        assert_eq!(cfg.domain_id, 42);
        assert_eq!(cfg.status_json_path, "/tmp/slam.status.json");
        assert!((cfg.tick_hz - 25.0).abs() < 1e-9);
        assert_eq!(cfg.track_against_map_period_s, 0.0);
        let init_pose = cfg.track_against_map_initial_pose.expect("initial pose");
        assert!((init_pose.x - 1.5).abs() < 1e-12);
        assert!((init_pose.y + 2.0).abs() < 1e-12);
        assert!((init_pose.z - 0.25).abs() < 1e-12);
        assert!((init_pose.qz - 0.25_f64.sin()).abs() < 1e-12);
        assert!((init_pose.qw - 0.25_f64.cos()).abs() < 1e-12);

        assert!(parse_args(&vec_args(&["--tick-hz", "0.5"])).is_err());
        assert!(parse_args(&vec_args(&["--track-against-map-period-s", "0.5"])).is_err());
        assert!(create_backend("fastlio").is_err());
        assert!(create_backend("ltlio").is_ok());
    }

    #[test]
    fn status_and_health_json_match_schema() {
        let mut out = SlamOutputs::default();
        out.alive = true;
        out.mode = "mapping".to_owned();
        out.state = SlamState::Mapping;
        out.reason = "mapping".to_owned();
        out.stamp_s = 12.5;
        out.source_epoch = 99;
        out.observation_sequence = 7;
        out.odometry_odom_body = Some(Pose3d::translation(1.0, 2.0, 0.3));
        out.state_estimation_at_scan = out.odometry_odom_body;
        out.odometry_twist_body = Some(BodyTwist::default());
        out.map_odom_tf = Some(Transform3d::default());

        let tracking = RuntimeMapTrackingStatus::default();
        let imu_in = ImuFrameInputStatus {
            accepted_frames: 40,
            ..ImuFrameInputStatus::default()
        };
        let rates = RuntimeRates {
            status_target_hz: 10.0,
            imu_input_hz: 200.0,
            lidar_input_hz: 10.0,
            slam_tick_hz: 50.0,
            processed_scan_hz: 10.0,
        };
        let mut dist = TravelDistance::new();
        dist.update(&out);

        let status_raw = status_snapshot_json(
            &out,
            "ltlio",
            "mapping",
            &rates,
            &tracking,
            &imu_in,
            &Pose3d::default(),
            &dist,
        );
        let status: Value = serde_json::from_str(&status_raw).expect("valid status JSON");
        assert_eq!(status["schema_version"], "lingtu.slam.status_snapshot.v1");
        assert!(status.get("global_relocalization_supported").is_some());
        assert_eq!(status["track_against_map"]["global_cooldown_remaining_s"], 0.0);
        assert_eq!(status["source"], "cpp_cyclone_slam");
        assert_eq!(status["backend"], "ltlio");
        assert_eq!(status["mode"], "mapping");
        assert_eq!(status["state"], "MAPPING");
        assert_eq!(status["alive"], true);
        assert_eq!(status["has_odom"], true);
        assert_eq!(status["imu_input"]["accepted_frames"], 40);
        assert_eq!(status["map_odometry"]["session_distance_source"], "slam_odom");

        let health_raw = health_json(&out, &tracking, &imu_in);
        let health: Value = serde_json::from_str(&health_raw).expect("valid health JSON");
        assert_eq!(health["backend"], "cpp_cyclone_slam");
        assert_eq!(health["mode"], "mapping");
        assert_eq!(health["map_loaded"], false);
        assert_eq!(health["state"], "MAPPING");
        assert_eq!(health["source_epoch"], 99);
        assert!(health["global_mapping"].is_object());
        assert_eq!(health["global_mapping"]["source_epoch"], 99);

        out.mode = "odometry".to_owned();
        out.map_loaded = false;
        let odom_health: Value =
            serde_json::from_str(&health_json(&out, &tracking, &imu_in)).expect("valid odom health");
        assert_eq!(odom_health["mode"], "odometry");
        assert_eq!(odom_health["map_loaded"], false);

        out.mode = "localization".to_owned();
        out.map_loaded = true;
        let loc_health: Value =
            serde_json::from_str(&health_json(&out, &tracking, &imu_in)).expect("valid loc health");
        assert_eq!(loc_health["mode"], "localization");
        assert_eq!(loc_health["map_loaded"], true);
    }

    #[test]
    fn track_seed_round_trips_yaw_only() {
        let dir = env::temp_dir().join(format!("lingtu-slamd-seed-{}", std::process::id()));
        let _ = fs::create_dir_all(&dir);
        let seed_path = dir.join("track_seed.json");
        let yaw = 0.7_f64;
        let pose = Pose3d {
            x: 3.0,
            y: -1.5,
            z: 0.2,
            qx: 0.05,
            qy: -0.04,
            qz: (0.5 * yaw).sin(),
            qw: (0.5 * yaw).cos(),
        };
        save_track_seed(seed_path.to_str().unwrap(), "/maps/a/map.pcd", Some(pose));
        let loaded = load_track_seed(seed_path.to_str().unwrap(), "/maps/a/map.pcd").expect("seed");
        assert!((loaded.x - 3.0).abs() < 1e-9);
        assert!((loaded.y + 1.5).abs() < 1e-9);
        assert_eq!(loaded.qx, 0.0);
        assert_eq!(loaded.qy, 0.0);
        assert!(load_track_seed(seed_path.to_str().unwrap(), "/maps/other/map.pcd").is_none());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn normalizes_hyphenated_mode_actions() {
        for (raw, expected) in [
            ("start-mapping", "start_mapping"),
            ("start-odometry", "start_odometry"),
            ("start-localization", "start_localization"),
            ("pause-mapping", "pause_mapping"),
            ("resume-mapping", "resume_mapping"),
            ("restore-mapping", "restore_mapping"),
            ("query-status", "query_status"),
            ("status", "query_status"),
            ("global-relocalize", "global_relocalize"),
            ("load-map", "load_map"),
        ] {
            assert_eq!(normalized_relocalization_action(raw), expected);
        }
    }

    // Async map snapshot ack must preserve request product_session_id for mapd validation.
    #[test]
    fn async_ack_keeps_session_id() {
        let pending = PendingMapSnapshot {
            request_id: "req-1".into(),
            map_id: "plant".into(),
            product_session_id: "persistent".into(),
            output_path: "/maps/.save_jobs/j1/capture/map.pcd".into(),
            source_epoch: 12,
            observation_sequence: 34,
            stamp_s: 56.0,
            state: SlamState::Tracking,
            reason: "tracking".into(),
        };
        let ack = finish_pending_snapshot(pending, true, "ok", &SlamOutputs::default());
        assert_eq!(ack.product_session_id, "persistent");
        assert_eq!(ack.map_id, "plant");
        assert_eq!(ack.observation_sequence, 34);
    }

    // Client retries every 200 ms with the same request_id must match in-flight ownership and cached replies.
    #[test]
    fn reloc_request_dedup_cache() {
        let pending = PendingMapLoad {
            request: msg::RelocalizationRequest {
                request_id: "slam-42".into(),
                action: "start_localization".into(),
                ..msg::RelocalizationRequest::default()
            },
            action: "start_localization".into(),
        };
        assert!(pending.owns("slam-42"));
        assert!(!pending.owns("slam-43"));
        assert!(!pending.owns(""));

        let mut cache = RecentRelocResponses::default();
        let resp = msg::RelocalizationResponse {
            request_id: "slam-42".into(),
            action: "start_localization".into(),
            success: true,
            message: "mode_localization".into(),
            ..msg::RelocalizationResponse::default()
        };
        cache.record(&resp);
        assert_eq!(cache.get("slam-42").map(|r| r.message.as_str()), Some("mode_localization"));
        assert!(cache.get("").is_none());

        for i in 0..40 {
            cache.record(&msg::RelocalizationResponse {
                request_id: format!("req-{i}"),
                success: true,
                ..msg::RelocalizationResponse::default()
            });
        }
        assert!(cache.get("slam-42").is_none());
        assert!(cache.get("req-39").is_some());
    }

    // Explicit startup initial pose must survive initial close-occlusion seed rejections.
    #[test]
    fn explicit_seed_survives_occlusion() {
        assert!(!should_discard_track_seed(true, 0, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT));
        assert!(should_discard_track_seed(false, 0, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT));
        assert!(should_discard_track_seed(true, 1, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT));

        let out = SlamOutputs {
            global_relocalization_supported: true,
            ..SlamOutputs::default()
        };
        assert_eq!(
            map_tracking_search(&out, true, true, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT),
            Some(RelocalizationSearch::Automatic)
        );
        assert_eq!(
            map_tracking_search(&out, true, false, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT),
            Some(RelocalizationSearch::Global)
        );

        let tracking_out = SlamOutputs {
            state: SlamState::Tracking,
            map_odom_tf: Some(Transform3d::default()),
            global_relocalization_supported: true,
            ..SlamOutputs::default()
        };
        assert_eq!(
            map_tracking_search(&tracking_out, false, false, 10),
            Some(RelocalizationSearch::Automatic)
        );

        let lost_out = SlamOutputs {
            state: SlamState::Lost,
            map_odom_tf: Some(Transform3d::default()),
            global_relocalization_supported: true,
            ..SlamOutputs::default()
        };
        assert_eq!(
            map_tracking_search(&lost_out, false, false, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT),
            Some(RelocalizationSearch::Global)
        );
    }

    // Moving robot escalates repeated jump/tilt rejections to bounded LocalRecovery without
    // allowing mid-motion whole-map Global jumps; stationary degraded robot still escalates to Global.
    #[test]
    fn stationary_degraded_tracking_recovers() {
        let mut out = SlamOutputs {
            state: SlamState::Tracking,
            map_odom_tf: Some(Transform3d {
                frame_id: "map".into(),
                child_frame_id: "odom".into(),
                pose: Pose3d::translation(1.0, 2.0, 0.0),
            }),
            odometry_odom_body: Some(Pose3d::translation(0.5, -0.5, 0.0)),
            odometry_twist_body: Some(BodyTwist {
                vx: 0.35,
                ..BodyTwist::default()
            }),
            last_relocalization_message: "relocalization_translation_jump_rejected".into(),
            global_relocalization_supported: true,
            ..SlamOutputs::default()
        };

        // Below degraded threshold, no recovery escalation yet.
        assert!(jump_recovery_seed(&out, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT - 1).is_none());

        // Moving robot escalates after repeated jump rejections to bounded LocalRecovery
        // seed while whole-map Global search stays disabled mid-motion.
        let moving_seed = jump_recovery_seed(&out, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT)
            .expect("moving jump recovery seed");
        assert!((moving_seed.x - 1.5).abs() < 1e-9);
        assert!((moving_seed.y - 1.5).abs() < 1e-9);
        assert_eq!(
            map_tracking_search(&out, false, false, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT * 2),
            Some(RelocalizationSearch::Automatic)
        );

        // Non-jump failures wait until ongoing degraded threshold before bounded LocalRecovery.
        out.last_relocalization_message = "icp_overlap_rejected".into();
        assert!(jump_recovery_seed(&out, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT).is_none());
        assert!(jump_recovery_seed(&out, TRACK_AGAINST_MAP_ONGOING_DEGRADED_FAILURE_COUNT).is_some());

        // Stationary degraded robot still escalates to whole-map Global BBS3D at 2x failures.
        out.odometry_twist_body = Some(BodyTwist::default());
        assert_eq!(
            map_tracking_search(&out, false, false, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT),
            Some(RelocalizationSearch::Automatic)
        );
        assert_eq!(
            map_tracking_search(&out, false, false, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT * 2),
            Some(RelocalizationSearch::Global)
        );
    }

    // Mode switch out of nav and back must reset successes/last_success_s and propagate explicit seeds.
    #[test]
    fn mode_switch_resets_tracking_health() {
        let mut tracking = MapTrackingState::new(true, "/maps/a/map.pcd".into(), None, "");
        tracking.successes = 2;
        tracking.last_success_s = 10.0;
        tracking.failures = 1;

        // Leave nav (start_mapping / start_odometry) then re-enter nav 60s later with explicit seed.
        tracking.reset_for_mode(false, "", None, "");
        assert!(!tracking.enabled);
        assert_eq!(tracking.successes, 0);
        assert_eq!(tracking.last_success_s, -1.0);
        assert!(!tracking.seed_explicit);

        let seed = Pose3d::translation(2.0, -1.0, 0.0);
        tracking.reset_for_mode(true, "/maps/a/map.pcd", Some(seed), "");
        assert!(tracking.enabled);
        assert_eq!(tracking.successes, 0);
        assert_eq!(tracking.last_success_s, -1.0);
        assert_eq!(tracking.failures, 0);
        assert!(tracking.seed_explicit);
        assert_eq!(tracking.seed, Some(seed));

        let out = SlamOutputs {
            state: SlamState::Tracking,
            confidence: 0.9,
            reason: "tracking".into(),
            global_relocalization_supported: true,
            ..SlamOutputs::default()
        };
        let health = projected_health(&out, &tracking.status(70.0, 5.0, false));
        assert_eq!(health.state, SlamState::Localizing);
        assert_eq!(health.reason, "map_tracking_initial_alignment_pending");
        assert!(!health.degraded);
        assert!(!should_discard_track_seed(
            tracking.seed_explicit,
            tracking.successes,
            TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT
        ));

        // Explicit seed on track_against_map sets seed_explicit; switching maps without pose clears it.
        tracking.successes = 3;
        tracking.last_success_s = 75.0;
        tracking.reset_for_track_request("", None, "");
        assert_eq!(tracking.successes, 0);
        assert_eq!(tracking.last_success_s, -1.0);
        assert!(tracking.seed_explicit);

        let seed2 = Pose3d::translation(4.0, 1.0, 0.0);
        tracking.reset_for_track_request("/maps/b/map.pcd", Some(seed2), "");
        assert_eq!(tracking.path, "/maps/b/map.pcd");
        assert!(tracking.seed_explicit);
        assert_eq!(tracking.seed, Some(seed2));

        tracking.reset_for_track_request("/maps/c/map.pcd", None, "");
        assert_eq!(tracking.path, "/maps/c/map.pcd");
        assert!(!tracking.seed_explicit);
        assert!(tracking.seed.is_none());
    }

    // Verifies monotonic periodic timer and RateCounter recovery if timestamps step backward.
    #[test]
    fn interval_due_and_rate_counter() {
        let base = Instant::now();
        let period = Duration::from_secs(2);
        let mut last: Option<Instant> = None;
        assert!(interval_due(&mut last, base, period));
        assert!(!interval_due(&mut last, base + Duration::from_secs(1), period));
        assert!(interval_due(&mut last, base + Duration::from_secs(2), period));

        let mut rate = RateCounter::default();
        rate.mark(100.0);
        // Backward timestamp must reset the window rather than stalling hz forever.
        rate.mark(50.0);
        for i in 1..=10 {
            rate.mark(50.0 + (i as f64) * 0.1);
        }
        assert!((rate.hz() - 11.0).abs() < 0.2, "unexpected hz: {}", rate.hz());
    }

    // Verifies initial and post-reset map tracking attempts fire immediately on low monotonic t.
    #[test]
    fn tracking_attempt_due_startup() {
        let mut tracking = MapTrackingState::new(true, "/maps/a/map.pcd".into(), None, "");
        assert!(tracking.attempt_due(1.0, 5.0));
        tracking.last_attempt_s = 1.0;
        assert!(!tracking.attempt_due(4.0, 5.0));
        assert!(tracking.attempt_due(6.0, 5.0));
        tracking.reset_counters();
        assert!(tracking.attempt_due(6.1, 5.0));
    }

    // Repeated global BBS3D failures back off exponentially (5s -> 10s -> 20s cap) and reset on success.
    #[test]
    fn global_reloc_exponential_cooldown() {
        let mut tracking = MapTrackingState::new(true, "/maps/a/map.pcd".into(), None, "");
        assert!(tracking.global_reloc_allowed(10.0));

        tracking.note_global_failure(10.0);
        assert!(!tracking.global_reloc_allowed(14.9));
        assert!(tracking.global_reloc_allowed(15.0));

        tracking.note_global_failure(15.0);
        assert!(!tracking.global_reloc_allowed(24.9));
        assert!(tracking.global_reloc_allowed(25.0));

        tracking.note_global_failure(25.0);
        assert!(!tracking.global_reloc_allowed(44.9));
        assert!(tracking.global_reloc_allowed(45.0));

        tracking.note_global_failure(45.0);
        assert!(!tracking.global_reloc_allowed(64.9));
        assert!(tracking.global_reloc_allowed(65.0));

        tracking.reset_global_cooldown();
        assert!(tracking.global_reloc_allowed(46.0));
    }

    // Async snapshot ack must keep capture-time sequence and stamp_s even when newer
    // live clouds or stale saved_map_cloud_map exist on post-save SlamOutputs.
    #[test]
    fn async_ack_keeps_capture_meta() {
        let pending = PendingMapSnapshot {
            request_id: "req-cap".into(),
            map_id: "hall".into(),
            product_session_id: "sess-1".into(),
            output_path: "/maps/.save_jobs/j2/capture/map.pcd".into(),
            source_epoch: 7,
            observation_sequence: 34,
            stamp_s: 56.0,
            state: SlamState::Tracking,
            reason: "tracking".into(),
        };
        let mut out = SlamOutputs::default();
        out.alive = true;
        out.source_epoch = 8;
        out.observation_sequence = 99;
        out.saved_map_observation_sequence = 99;
        out.stamp_s = 120.0;
        out.saved_map_points = 4321;
        out.map_cloud_map = Some(Arc::new(Cloud {
            stamp_s: 120.0,
            frame_id: "map".into(),
            points: vec![PointXyzit {
                x: 1.0,
                y: 2.0,
                z: 0.0,
                intensity: 1.0,
                offset_time_ns: 0,
                line: 0,
                tag: 0,
            }],
        }));
        out.saved_map_cloud_map = Some(Arc::new(Cloud {
            stamp_s: 10.0,
            frame_id: "old_map".into(),
            points: vec![PointXyzit {
                x: 9.0,
                y: 9.0,
                z: 0.0,
                intensity: 1.0,
                offset_time_ns: 0,
                line: 0,
                tag: 0,
            }],
        }));

        let ack = finish_pending_snapshot(pending, true, "saved_4321_points", &out);
        assert!(ack.success);
        assert!(ack.healthy);
        assert_eq!(ack.reset_epoch, 7);
        assert_eq!(ack.observation_sequence, 34);
        assert_eq!(ack.captured_at_ns, 56_000_000_000);
        assert_eq!(ack.point_count, 4321);
        assert_eq!(ack.frame_id, "map");
    }

    // /slam/localization_health publishes map_id (when loaded) and saved_map_revision.
    #[test]
    fn health_json_includes_map_id() {
        assert_eq!(map_id_from_path("/var/lib/lingtu/maps/office_f1/map.pcd"), "office_f1");
        assert_eq!(map_id_from_path("/var/lib/lingtu/maps/yard_v2"), "yard_v2");
        assert_eq!(map_id_from_path(""), "");

        let mut out = SlamOutputs::default();
        out.mode = "localization".to_owned();
        out.map_loaded = true;
        out.saved_map_revision = 7;
        out.state = SlamState::Tracking;

        let tracking = MapTrackingState::new(true, "/maps/campus_west/map.pcd".into(), None, "");
        let status = tracking.status(10.0, 5.0, false);
        let imu_in = ImuFrameInputStatus::default();
        let val: Value =
            serde_json::from_str(&health_json(&out, &status, &imu_in)).expect("valid health json");
        assert_eq!(val["map_id"], "campus_west");
        assert_eq!(val["saved_map_revision"], 7);

        out.map_loaded = false;
        let unloaded: Value =
            serde_json::from_str(&health_json(&out, &status, &imu_in)).expect("valid health json");
        assert_eq!(unloaded["map_id"], "");
        assert_eq!(unloaded["saved_map_revision"], 7);
    }

    // Stale non-explicit track_seed.json discards after 1 rejection and keeps relocalization_state localizing while BBS3D fallback is pending.
    #[test]
    fn stale_seed_discards_once() {
        assert!(should_discard_track_seed(false, 0, 1));
        assert!(!should_discard_track_seed(true, 0, 1));

        let mut tracking = MapTrackingState::new(true, "/maps/a/map.pcd".into(), None, "");
        tracking.seed = None;
        let mut out = SlamOutputs {
            global_relocalization_supported: true,
            relocalization_state: "failed".to_owned(),
            ..SlamOutputs::default()
        };
        project_pending_bbs_reloc_state(&mut out, &tracking);
        assert_eq!(out.relocalization_state, "localizing");

        // Once global BBS3D itself fails, surface "failed" truthfully.
        tracking.global_failures = 1;
        out.relocalization_state = "failed".to_owned();
        project_pending_bbs_reloc_state(&mut out, &tracking);
        assert_eq!(out.relocalization_state, "failed");
    }

    // Manual relocalization without repeating map_path must not wipe tracking map_id to "".
    #[test]
    fn empty_map_path_preserves_map_id() {
        let mut tracking = MapTrackingState::new(true, "/maps/campus_west/map.pcd".into(), None, "");
        tracking.set_loaded_map("", "");
        assert_eq!(tracking.path, "/maps/campus_west/map.pcd");
        assert_eq!(tracking.status(10.0, 5.0, false).map_id, "campus_west");

        tracking.set_loaded_map("/maps/building_b/map.pcd", "");
        assert_eq!(tracking.status(10.0, 5.0, false).map_id, "building_b");
    }
}
