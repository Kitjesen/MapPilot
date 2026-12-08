//! Native inspection routes, tasks, schedules, and evidence HTTP handlers
//! backed directly by `lingtu_inspection_core_rs`.

use std::fs;
use std::path::{Path, PathBuf};

use lingtu_inspection_core_rs::{
    atomic_publish_file, route_to_json, Route, Store,
};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use crate::http_util::{
    is_safe_id, unix_now_s,
};
use crate::state::GatewayState;

mod routes_crud;
mod schedules_evidence;
mod tasks;

pub use routes_crud::*;
pub use schedules_evidence::*;
pub use tasks::*;

#[derive(Debug, Clone, Deserialize)]
pub struct RoutePointInput {
    #[serde(default)]
    pub id: String,
    #[serde(default = "default_frame_map")]
    pub frame_id: String,
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: f64,
    #[serde(default)]
    pub yaw: Option<f64>,
    #[serde(default = "default_tolerance", alias = "tolerance")]
    pub position_tolerance_m: f64,
    #[serde(default = "default_tolerance")]
    pub yaw_tolerance_rad: f64,
    #[serde(default, alias = "dwell")]
    pub dwell_s: f64,
    #[serde(default)]
    pub action: String,
    #[serde(default = "default_true")]
    pub enabled: bool,
}

fn default_frame_map() -> String {
    "map".to_owned()
}
fn default_tolerance() -> f64 {
    0.35
}
fn default_true() -> bool {
    true
}
fn default_loop_count() -> u32 {
    1
}
fn default_failure_policy() -> String {
    "stop".to_owned()
}
fn default_timezone() -> String {
    "Asia/Shanghai".to_owned()
}
fn default_frequency() -> String {
    "once".to_owned()
}

#[derive(Debug, Clone, Deserialize)]
pub struct InspectionRouteInput {
    #[serde(default)]
    pub id: String,
    #[serde(default)]
    pub name: String,
    #[serde(default)]
    pub map_id: Option<String>,
    #[serde(default)]
    pub map_content_epoch: i64,
    #[serde(default)]
    pub revision: u64,
    #[serde(default = "default_loop_count")]
    pub loop_count: u32,
    #[serde(default)]
    pub loop_interval_s: f64,
    #[serde(default = "default_failure_policy")]
    pub failure_policy: String,
    #[serde(default)]
    pub max_retries: u32,
    #[serde(default)]
    pub points: Vec<RoutePointInput>,
}

#[derive(Debug, Default, Deserialize)]
pub struct InspectionTaskStartInput {
    pub route_id: String,
    #[serde(default)]
    pub map_id: Option<String>,
    #[serde(default)]
    pub revision: u64,
    #[serde(default)]
    pub request_id: Option<String>,
    #[serde(default)]
    pub task_id: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct InspectionTaskControlInput {
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default)]
    pub request_id: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InspectionTaskRecord {
    pub task_id: String,
    pub request_id: String,
    pub route_id: String,
    pub map_id: String,
    pub route_revision: u64,
    pub state: String,
    pub state_code: i32,
    pub product_session_id: String,
    pub created_at: f64,
    pub updated_at: f64,
    pub reason: String,
    pub route_snapshot: Value,
    pub timeline: Vec<Value>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct ScheduleInput {
    pub name: String,
    pub route_id: String,
    pub map_id: String,
    #[serde(default)]
    pub revision: u64,
    pub start_date: String,
    pub end_date: String,
    pub local_time: String,
    #[serde(default = "default_frequency")]
    pub frequency: String,
    #[serde(default)]
    pub weekdays: Vec<u8>,
    #[serde(default = "default_timezone")]
    pub timezone: String,
    #[serde(default)]
    pub enabled: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ScheduleRecord {
    pub id: String,
    pub name: String,
    pub route_id: String,
    pub map_id: String,
    pub revision: u64,
    pub start_date: String,
    pub end_date: String,
    pub local_time: String,
    pub frequency: String,
    pub weekdays: Vec<u8>,
    pub timezone: String,
    pub enabled: bool,
    pub created_at: f64,
    pub updated_at: f64,
    pub version: u64,
}

fn active_map_id_hint(state: &GatewayState) -> Option<String> {
    state
        .telemetry
        .read()
        .map_runtime
        .active_map_id
        .clone()
        .filter(|m| is_safe_id(m))
}

fn resolve_active_map_blocking(hint: Option<String>, maps_dir: &Path) -> Option<String> {
    if let Some(m) = hint.filter(|m| is_safe_id(m)) {
        return Some(m);
    }
    fs::read_to_string(maps_dir.join("active_map.txt"))
        .ok()
        .map(|s| s.trim().to_owned())
        .filter(|s| is_safe_id(s))
}

fn normalize_route_json(route: &Route) -> Value {
    let raw = route_to_json(route);
    let mut val: Value = serde_json::from_slice(&raw).unwrap_or_else(|_| json!({}));
    if let Some(points) = val.get_mut("points").and_then(Value::as_array_mut) {
        for pt in points {
            if let Some(obj) = pt.as_object_mut() {
                if let Some(tol) = obj.get("position_tolerance_m").cloned() {
                    obj.entry("tolerance".to_owned()).or_insert(tol);
                }
                if let Some(dwell) = obj.get("dwell_s").cloned() {
                    obj.entry("dwell".to_owned()).or_insert(dwell);
                }
            }
        }
    }
    val
}

fn find_route_across_maps(store: &Store, route_id: &str) -> Option<(String, Route)> {
    let routes_root = store.data_dir().join("routes");
    let entries = fs::read_dir(routes_root).ok()?;
    let mut map_ids: Vec<String> = entries
        .flatten()
        .filter_map(|e| {
            let name = e.file_name().into_string().ok()?;
            (e.path().is_dir() && is_safe_id(&name)).then_some(name)
        })
        .collect();
    map_ids.sort();
    for map_id in map_ids {
        if let Some(route) = store.get(map_id.as_bytes(), route_id.as_bytes()) {
            return Some((map_id, route));
        }
    }
    None
}

fn tasks_dir(inspection_dir: &Path) -> PathBuf {
    inspection_dir.join("tasks")
}

fn save_task_record(inspection_dir: &Path, rec: &InspectionTaskRecord) -> Result<(), String> {
    let dir = tasks_dir(inspection_dir);
    fs::create_dir_all(&dir).map_err(|e| format!("failed to create tasks dir: {e}"))?;
    let target = dir.join(format!("{}.json", rec.task_id));
    let tmp = dir.join(format!("{}.json.tmp.{}", rec.task_id, uuid::Uuid::new_v4().simple()));
    let bytes = serde_json::to_vec_pretty(rec).map_err(|e| e.to_string())?;
    fs::write(&tmp, &bytes).map_err(|e| format!("failed to write temp task: {e}"))?;
    atomic_publish_file(&tmp, &target)
}

fn load_task_record(inspection_dir: &Path, task_id: &str) -> Option<InspectionTaskRecord> {
    if !is_safe_id(task_id) {
        return None;
    }
    let path = tasks_dir(inspection_dir).join(format!("{task_id}.json"));
    let raw = fs::read_to_string(path).ok()?;
    serde_json::from_str::<InspectionTaskRecord>(&raw).ok()
}

fn load_all_tasks(inspection_dir: &Path) -> Vec<InspectionTaskRecord> {
    let dir = tasks_dir(inspection_dir);
    let Ok(entries) = fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for entry in entries.flatten() {
        let path = entry.path();
        if path.extension().and_then(|s| s.to_str()) != Some("json") {
            continue;
        }
        if let Ok(raw) = fs::read_to_string(&path) {
            if let Ok(rec) = serde_json::from_str::<InspectionTaskRecord>(&raw) {
                out.push(rec);
            }
        }
    }
    out.sort_by(|a, b| {
        b.updated_at
            .partial_cmp(&a.updated_at)
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    out
}

fn schedules_file(inspection_dir: &Path) -> PathBuf {
    inspection_dir.join("schedules.json")
}

fn load_schedules(inspection_dir: &Path) -> Vec<ScheduleRecord> {
    let path = schedules_file(inspection_dir);
    let Ok(raw) = fs::read_to_string(path) else {
        return Vec::new();
    };
    serde_json::from_str::<Vec<ScheduleRecord>>(&raw).unwrap_or_default()
}

fn save_schedules(inspection_dir: &Path, records: &[ScheduleRecord]) -> Result<(), String> {
    fs::create_dir_all(inspection_dir).map_err(|e| format!("create inspection_dir failed: {e}"))?;
    let target = schedules_file(inspection_dir);
    let tmp = inspection_dir.join(format!("schedules.json.tmp.{}", uuid::Uuid::new_v4().simple()));
    let bytes = serde_json::to_vec_pretty(records).map_err(|e| e.to_string())?;
    fs::write(&tmp, &bytes).map_err(|e| format!("write temp schedules failed: {e}"))?;
    atomic_publish_file(&tmp, &target)
}

fn evidence_root(inspection_dir: &Path) -> PathBuf {
    if let Ok(raw) = std::env::var("LINGTU_INSPECTION_EVIDENCE_DIR") {
        let trimmed = raw.trim();
        if !trimmed.is_empty() {
            return PathBuf::from(trimmed);
        }
    }
    inspection_dir.join("evidence")
}

fn read_evidence_worker_status() -> Value {
    let path = std::env::var("LINGTU_INSPECTION_EVIDENCE_STATUS_FILE")
        .ok()
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| "/dev/shm/lingtu/inspection_evidence_status.json".to_owned());
    let Ok(meta) = fs::symlink_metadata(&path) else {
        return json!({
            "ready": false,
            "reason": "status_file_missing",
            "supported_actions": [],
        });
    };
    if !meta.file_type().is_file() || meta.file_type().is_symlink() {
        return json!({
            "ready": false,
            "reason": "status_file_not_regular",
            "supported_actions": [],
        });
    }
    let Ok(raw) = fs::read_to_string(&path) else {
        return json!({
            "ready": false,
            "reason": "status_file_unreadable",
            "supported_actions": [],
        });
    };
    let Ok(parsed) = serde_json::from_str::<Value>(&raw) else {
        return json!({
            "ready": false,
            "reason": "status_file_invalid_json",
            "supported_actions": [],
        });
    };
    let now = unix_now_s();
    let hb = parsed
        .get("heartbeat_ts")
        .or_else(|| parsed.get("heartbeat_s"))
        .or_else(|| parsed.get("ts"))
        .and_then(Value::as_f64);
    let Some(hb_ts) = hb.filter(|v| v.is_finite() && *v > 0.0) else {
        return json!({
            "ready": false,
            "reason": "heartbeat_missing",
            "supported_actions": [],
        });
    };
    let age_s = (now - hb_ts).max(0.0);
    let max_age_s = 3.0;
    let supported_actions = parsed
        .get("supported_actions")
        .cloned()
        .unwrap_or_else(|| json!([]));
    let ready = age_s <= max_age_s && parsed.get("ready") == Some(&Value::Bool(true));
    let reason = if age_s > max_age_s {
        "heartbeat_stale"
    } else if !ready {
        parsed
            .get("readiness_reason")
            .and_then(Value::as_str)
            .unwrap_or("worker_not_ready")
    } else {
        "ready"
    };
    json!({
        "ready": ready,
        "reason": reason,
        "supported_actions": supported_actions,
        "heartbeat_age_s": age_s,
        "max_heartbeat_age_s": max_age_s,
    })
}

fn is_valid_iso_date(s: &str) -> bool {
    let bytes = s.as_bytes();
    if bytes.len() != 10 || bytes[4] != b'-' || bytes[7] != b'-' {
        return false;
    }
    let Ok(y) = s[0..4].parse::<u32>() else { return false };
    let Ok(m) = s[5..7].parse::<u32>() else { return false };
    let Ok(d) = s[8..10].parse::<u32>() else { return false };
    (1970..=2999).contains(&y) && (1..=12).contains(&m) && (1..=31).contains(&d)
}

fn is_valid_hhmm(s: &str) -> bool {
    let bytes = s.as_bytes();
    if bytes.len() != 5 || bytes[2] != b':' {
        return false;
    }
    let Ok(h) = s[0..2].parse::<u32>() else { return false };
    let Ok(m) = s[3..5].parse::<u32>() else { return false };
    h < 24 && m < 60
}

