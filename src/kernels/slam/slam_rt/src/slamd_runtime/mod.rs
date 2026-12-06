#![forbid(unsafe_code)]

//! Pure-Rust Zenoh SLAM runtime daemon core (`slamd_runtime`).

mod bus;
mod cli;
mod dds_convert;
mod runner;
mod status_json;
mod tracking;

#[cfg(test)]
mod tests;

use std::env;
use std::sync::atomic::AtomicU64;
use std::sync::OnceLock;
use std::time::{SystemTime, UNIX_EPOCH};

use lingtu_zenoh_bus::generated::messages as msg;

use crate::ltlio_backend::LtlioBackend;
use crate::types::SlamBackend;

pub use self::cli::{parse_args, SlamdCliConfig};
pub use self::dds_convert::{
    pose_from_dds, to_dds_cloud, to_dds_map_observation, to_dds_odom, to_dds_pose,
    to_dds_tf_message, to_imu_sample, to_lidar_frame, to_odom_sample,
};
pub use self::runner::run_slamd;
pub use self::status_json::{
    global_mapping_json, health_json, ltlio_lidar_update_json, status_snapshot_json,
    ImuFrameInputStatus, RateCounter, RuntimeMapTrackingStatus, RuntimeRates,
};
pub use self::tracking::{
    load_track_seed, normalized_relocalization_action, save_track_seed, write_bytes_atomic,
    write_cloud_snapshot_atomic, write_text_atomic,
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

pub(super) static ATOMIC_FILE_SEQ: AtomicU64 = AtomicU64::new(1);

pub(super) fn now_seconds() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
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

pub(super) fn env_or_empty(name: &str) -> String {
    env::var(name).unwrap_or_default()
}

pub(super) fn product_session_id() -> String {
    env_or_empty("LINGTU_PRODUCT_SESSION_ID")
}

pub(super) fn finite_env_double(name: &str, fallback: f64) -> Result<f64, String> {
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

pub(super) fn runtime_rate_env(name: &str, fallback: f64) -> Result<f64, String> {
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

pub(super) fn snapshot_timestamp_ns(stamp_s: f64) -> i64 {
    if !stamp_s.is_finite() || stamp_s <= 0.0 || stamp_s > (i64::MAX as f64) * 1.0e-9 {
        return 0;
    }
    (stamp_s * 1.0e9) as i64
}

pub(super) fn stamp_seconds(stamp: &msg::Time) -> f64 {
    (stamp.sec as f64) + (stamp.nanosec as f64) * 1.0e-9
}

pub(super) fn fill_header(stamp_s: f64, frame_id: &str) -> msg::Header {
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
        return Ok(Box::new(LtlioBackend::new()));
    }
    Err(format!("unsupported SLAM backend: {backend}"))
}
