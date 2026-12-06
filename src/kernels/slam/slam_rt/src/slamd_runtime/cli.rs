//! CLI argument parsing and runtime configuration for `slamd`.

use std::path::Path;

use crate::types::Pose3d;

use super::*;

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
        if !session_root.empty_or_ws() {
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

trait StrExt {
    fn empty_or_ws(&self) -> bool;
}

impl StrExt for String {
    fn empty_or_ws(&self) -> bool {
        self.trim().is_empty()
    }
}
