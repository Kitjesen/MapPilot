//! Atomic runtime status file writer matching `lingtu.camera_video.status.v1`.

use std::fs;
use std::io::Write;
use std::path::Path;
use std::time::{SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};

pub const STATUS_SCHEMA_VERSION: &str = "lingtu.camera_video.status.v1";

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VideoStatusSnapshot {
    pub schema_version: String,
    pub status: String,
    pub ready: bool,
    pub source_fresh: bool,
    pub heartbeat_timestamp_s: f64,
    pub source_generation: u64,
    pub source_sequence: u64,
    pub frame_age_ms: f64,
    pub endpoint: String,
    pub encoder: String,
    pub backend: String,
    pub active_consumers: usize,
    pub last_error: String,
}

impl Default for VideoStatusSnapshot {
    fn default() -> Self {
        Self {
            schema_version: STATUS_SCHEMA_VERSION.to_owned(),
            status: "starting".to_owned(),
            ready: false,
            source_fresh: false,
            heartbeat_timestamp_s: unix_now_s(),
            source_generation: 0,
            source_sequence: 0,
            frame_age_ms: 0.0,
            endpoint: String::new(),
            encoder: String::new(),
            backend: "str0m".to_owned(),
            active_consumers: 0,
            last_error: String::new(),
        }
    }
}

pub fn unix_now_s() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

/// Atomically serialize `snapshot` into `path` using a sibling temp file + rename.
pub fn write_status_file(path: &Path, snapshot: &VideoStatusSnapshot) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("create status parent {}: {e}", parent.display()))?;
        }
    }
    let file_name = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("video_status.json");
    let tmp_path = path.with_file_name(format!(".{file_name}.{}.tmp", std::process::id()));
    let json =
        serde_json::to_string(snapshot).map_err(|e| format!("serialize status json: {e}"))?;

    {
        let mut file = fs::File::create(&tmp_path)
            .map_err(|e| format!("create temp status {}: {e}", tmp_path.display()))?;
        file.write_all(json.as_bytes())
            .and_then(|_| file.write_all(b"\n"))
            .map_err(|e| format!("write temp status {}: {e}", tmp_path.display()))?;
    }

    fs::rename(&tmp_path, path).map_err(|e| {
        let _ = fs::remove_file(&tmp_path);
        format!("rename status file {}: {e}", path.display())
    })
}
