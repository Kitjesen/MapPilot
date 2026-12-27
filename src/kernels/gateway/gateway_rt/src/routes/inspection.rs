//! Native inspection routes, tasks, schedules, and evidence HTTP handlers
//! backed directly by `lingtu_inspection_core_rs`.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use axum::body::Body;
use axum::extract::{Path as AxumPath, Request, State};
use axum::response::Response;
use http::{header, HeaderMap, HeaderValue, StatusCode};
use lingtu_inspection_core_rs::{
    atomic_publish_file, normalize_loop_mode, route_to_json, FailurePolicy, Point, Route, RunState,
    Store, MAX_DEFAULT_SPEED_MPS,
};
use lingtu_zenoh_bus::generated::{enums, messages as msg};
use parking_lot::Mutex;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

static TASK_JOURNAL_LOCK: Mutex<()> = Mutex::new(());

use crate::http_util::{
    caller_client_id, error_response, is_safe_id, json_response, parse_query_map,
    run_blocking_result, unix_now_s, HttpErr, JsonBody, OptionalJsonBody,
};
use crate::routes::navigation::resolve_goal_z_for_map_async;
use crate::state::GatewayState;

#[derive(Debug, Clone, Deserialize)]
pub struct RoutePointInput {
    #[serde(default)]
    pub id: String,
    #[serde(default = "default_frame_map")]
    pub frame_id: String,
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: Option<f64>,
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
    #[serde(default, alias = "passThrough")]
    pub pass_through: bool,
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
fn default_loop_mode() -> String {
    "once".to_owned()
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
    #[serde(default = "default_loop_mode", alias = "loopMode")]
    pub loop_mode: String,
    #[serde(default = "default_loop_count")]
    pub loop_count: u32,
    #[serde(default)]
    pub loop_interval_s: f64,
    #[serde(default, alias = "defaultSpeedMps", alias = "max_speed_mps")]
    pub default_speed_mps: Option<f64>,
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
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct InspectionTaskControlInput {
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default)]
    pub request_id: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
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
    #[serde(default)]
    pub evidence: BTreeMap<String, Value>,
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
    let tel = state.telemetry.read();
    let nav_map = tel.nav.map_id.trim();
    if !nav_map.is_empty() && is_safe_id(nav_map) {
        return Some(nav_map.to_owned());
    }
    tel.map_runtime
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

fn resolve_map_content_epoch_blocking(maps_dir: &Path, map_id: &str) -> i64 {
    let map_dir = maps_dir.join(map_id);
    if let Some(ep) = fs::read_to_string(map_dir.join(".content_epoch"))
        .ok()
        .and_then(|raw| raw.trim().parse::<i64>().ok())
        .filter(|&e| e > 0)
    {
        return ep;
    }
    fs::read_to_string(map_dir.join("metadata.json"))
        .ok()
        .and_then(|raw| serde_json::from_str::<Value>(&raw).ok())
        .and_then(|v| v.get("content_epoch").and_then(Value::as_i64))
        .filter(|&e| e > 0)
        .unwrap_or(1)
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

fn inspection_event_kind_name(kind: i32) -> &'static str {
    match kind {
        enums::InspectionTaskEventKind::TASK_ACCEPTED => "task_accepted",
        enums::InspectionTaskEventKind::STATE_CHANGED => "state_changed",
        enums::InspectionTaskEventKind::MILESTONE => "milestone",
        enums::InspectionTaskEventKind::STOP_CONFIRMATION_FAILED => "stop_confirmation_failed",
        enums::InspectionTaskEventKind::EVIDENCE_RECORDED => "evidence_recorded",
        _ => "unknown",
    }
}

/// Persists one native `InspectionTaskEvent` into `tasks/<task_id>.json`, deduplicating
/// repeated `(boot_id, event_sequence)` deliveries and recording captured evidence entries.
pub(crate) fn persist_inspection_task_event(
    inspection_dir: &Path,
    evt: &msg::InspectionTaskEvent,
) -> Result<bool, String> {
    if evt.task_id.is_empty() || !is_safe_id(&evt.task_id) {
        return Ok(false);
    }
    let _guard = TASK_JOURNAL_LOCK.lock();
    let ts = if evt.header.stamp.sec > 0 {
        evt.header.stamp.sec as f64 + (evt.header.stamp.nanosec as f64) * 1e-9
    } else {
        unix_now_s()
    };
    let state_name = RunState::name_from_i32(evt.state).to_owned();
    let mut rec = match load_task_record(inspection_dir, &evt.task_id) {
        Some(existing) => existing,
        None => {
            let route_snapshot = if is_safe_id(&evt.map_id) && is_safe_id(&evt.route_id) {
                Store::new(inspection_dir.to_path_buf())
                    .get(evt.map_id.as_bytes(), evt.route_id.as_bytes())
                    .map(|r| normalize_route_json(&r))
                    .unwrap_or_else(|| json!({}))
            } else {
                json!({})
            };
            InspectionTaskRecord {
                task_id: evt.task_id.clone(),
                request_id: evt.request_id.clone(),
                route_id: evt.route_id.clone(),
                map_id: evt.map_id.clone(),
                route_revision: evt.route_revision,
                state: state_name.clone(),
                state_code: evt.state,
                product_session_id: String::new(),
                created_at: ts,
                updated_at: ts,
                reason: evt.reason.clone(),
                route_snapshot,
                timeline: Vec::new(),
                evidence: BTreeMap::new(),
            }
        }
    };

    if evt.event_sequence > 0
        && rec.timeline.iter().any(|entry| {
            entry.get("boot_id").and_then(Value::as_str) == Some(evt.boot_id.as_str())
                && entry.get("event_sequence").and_then(Value::as_u64) == Some(evt.event_sequence)
        })
    {
        return Ok(false);
    }

    rec.state = state_name;
    rec.state_code = evt.state;
    rec.updated_at = ts;
    if !evt.reason.is_empty() {
        rec.reason = evt.reason.clone();
    }
    if rec.route_id.is_empty() && !evt.route_id.is_empty() {
        rec.route_id = evt.route_id.clone();
    }
    if rec.map_id.is_empty() && !evt.map_id.is_empty() {
        rec.map_id = evt.map_id.clone();
    }
    if rec.route_revision == 0 && evt.route_revision > 0 {
        rec.route_revision = evt.route_revision;
    }

    let next_seq = rec.timeline.len() as u64 + 1;
    rec.timeline.push(json!({
        "sequence": next_seq,
        "boot_id": evt.boot_id,
        "event_sequence": evt.event_sequence,
        "timestamp": ts,
        "kind": evt.kind,
        "kind_name": inspection_event_kind_name(evt.kind),
        "state": rec.state,
        "state_code": evt.state,
        "request_id": evt.request_id,
        "point_index": evt.point_index,
        "point_count": evt.point_count,
        "loop_index": evt.loop_index,
        "retry_count": evt.retry_count,
        "action": evt.action,
        "action_request_id": evt.action_request_id,
        "evidence_id": evt.evidence_id,
        "reason": evt.reason,
    }));

    if !evt.evidence_id.is_empty() {
        rec.evidence.insert(
            evt.evidence_id.clone(),
            json!({
                "evidence_id": evt.evidence_id,
                "task_id": evt.task_id,
                "point_index": evt.point_index,
                "point_count": evt.point_count,
                "loop_index": evt.loop_index,
                "action": evt.action,
                "action_request_id": evt.action_request_id,
                "timestamp": ts,
                "reason": evt.reason,
            }),
        );
    }

    save_task_record(inspection_dir, &rec)?;
    Ok(true)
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

pub async fn get_inspection_status(State(state): State<Arc<GatewayState>>) -> Response {
    let dir = state.config.inspection_dir.clone();
    let live_snap = state.telemetry.read().inspection.clone();
    let res = tokio::task::spawn_blocking(move || {
        let store = Store::new(dir.clone());
        let raw_status = store.status_json();
        let mut status: Value = serde_json::from_slice(&raw_status).unwrap_or_else(|_| json!({}));
        let worker = read_evidence_worker_status();
        let tasks = load_all_tasks(&dir);
        let active_task = tasks
            .iter()
            .find(|t| !matches!(t.state.as_str(), "succeeded" | "failed" | "cancelled"));
        if let Some(obj) = status.as_object_mut() {
            if live_snap.updated_at.is_some() {
                obj.insert(
                    "state".to_owned(),
                    json!(RunState::name_from_i32(live_snap.state)),
                );
                obj.insert("state_code".to_owned(), json!(live_snap.state));
                obj.insert("task_id".to_owned(), json!(live_snap.task_id));
                obj.insert("route_id".to_owned(), json!(live_snap.route_id));
                obj.insert("route_revision".to_owned(), json!(live_snap.route_revision));
                obj.insert("point_index".to_owned(), json!(live_snap.point_index));
                obj.insert("point_count".to_owned(), json!(live_snap.point_count));
            } else if let Some(t) = active_task {
                obj.insert("state".to_owned(), json!(t.state));
                obj.insert("state_code".to_owned(), json!(t.state_code));
                obj.insert("task_id".to_owned(), json!(t.task_id));
                obj.insert("route_id".to_owned(), json!(t.route_id));
                obj.insert("map_id".to_owned(), json!(t.map_id));
                obj.insert("route_revision".to_owned(), json!(t.route_revision));
            }
            obj.insert("evidence_worker".to_owned(), worker);
            obj.insert("task_count".to_owned(), json!(tasks.len()));
        }
        status
    })
    .await;

    match res {
        Ok(status) => json_response(
            StatusCode::OK,
            json!({
                "schema_version": "lingtu.inspection.v1",
                "ok": true,
                "status": status,
                "ts": unix_now_s(),
            }),
        ),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "inspection_status_error",
            format!("inspection status failed: {err}"),
        ),
    }
}

pub async fn get_inspection_routes(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    let q = parse_query_map(req.uri());
    let requested_map = q
        .get("map_id")
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty());
    if let Some(ref mid) = requested_map {
        if !is_safe_id(mid) {
            return error_response(
                StatusCode::BAD_REQUEST,
                "inspection_route_invalid",
                "Invalid map_id",
            );
        }
    }
    let active_hint = active_map_id_hint(&state);
    let maps_dir = state.config.maps_dir.clone();
    let dir = state.config.inspection_dir.clone();

    let res = tokio::task::spawn_blocking(move || {
        let resolved_map =
            requested_map.or_else(|| resolve_active_map_blocking(active_hint, &maps_dir));
        let store = Store::new(dir.clone());
        if let Some(ref mid) = resolved_map {
            let summaries = store.list(mid.as_bytes());
            let mut routes = Vec::with_capacity(summaries.len());
            for sum in summaries {
                if let Some(full) = store.get(&sum.map_id, &sum.id) {
                    routes.push(normalize_route_json(&full));
                }
            }
            return (Some(mid.clone()), routes);
        }

        // No active map selected: aggregate across all valid map directories under inspection_dir/routes.
        let mut all = Vec::new();
        if let Ok(entries) = fs::read_dir(dir.join("routes")) {
            let mut map_ids: Vec<String> = entries
                .flatten()
                .filter_map(|e| {
                    let name = e.file_name().into_string().ok()?;
                    (e.path().is_dir() && is_safe_id(&name)).then_some(name)
                })
                .collect();
            map_ids.sort();
            for mid in map_ids {
                for sum in store.list(mid.as_bytes()) {
                    if let Some(full) = store.get(&sum.map_id, &sum.id) {
                        all.push(normalize_route_json(&full));
                    }
                }
            }
        }
        (None, all)
    })
    .await;

    match res {
        Ok((map_id, routes)) => json_response(
            StatusCode::OK,
            json!({
                "schema_version": "lingtu.inspection.v1",
                "ok": true,
                "map_id": map_id,
                "routes": routes,
                "count": routes.len(),
                "ts": unix_now_s(),
            }),
        ),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "inspection_list_error",
            format!("inspection routes list failed: {err}"),
        ),
    }
}

async fn upsert_route_inner(
    state: Arc<GatewayState>,
    path_route_id: Option<String>,
    input: InspectionRouteInput,
) -> Response {
    let route_id = match path_route_id {
        Some(ref pid) => {
            let clean = pid.trim();
            if !is_safe_id(clean) {
                return error_response(
                    StatusCode::BAD_REQUEST,
                    "inspection_route_invalid",
                    "Invalid route_id",
                );
            }
            let body_id = input.id.trim();
            if !body_id.is_empty() && body_id != clean {
                return error_response(
                    StatusCode::BAD_REQUEST,
                    "inspection_route_invalid",
                    "route_id in path does not match body id",
                );
            }
            clean.to_owned()
        }
        None => {
            let raw = input.id.trim();
            if raw.is_empty() {
                format!("route-{}", &uuid::Uuid::new_v4().simple().to_string()[..10])
            } else {
                raw.to_owned()
            }
        }
    };
    if !is_safe_id(&route_id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "inspection_route_invalid",
            "route_id must start with an ASCII alphanumeric character and use [A-Za-z0-9._-]",
        );
    }

    let req_map_id = input
        .map_id
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned);
    if let Some(ref mid) = req_map_id {
        if !is_safe_id(mid) {
            return error_response(
                StatusCode::BAD_REQUEST,
                "inspection_route_invalid",
                "Invalid map_id",
            );
        }
    }

    let mut points = Vec::with_capacity(input.points.len());
    for (idx, pt) in input.points.iter().enumerate() {
        let pid = if pt.id.trim().is_empty() {
            format!("p{}", idx + 1)
        } else {
            pt.id.trim().to_owned()
        };
        if !is_safe_id(&pid) {
            return error_response(
                StatusCode::BAD_REQUEST,
                "inspection_route_invalid",
                format!("Invalid point id '{pid}'"),
            );
        }
        if !pt.x.is_finite()
            || !pt.y.is_finite()
            || pt.z.is_some_and(|v| !v.is_finite())
            || pt.yaw.is_some_and(|v| !v.is_finite())
        {
            return error_response(
                StatusCode::BAD_REQUEST,
                "inspection_route_invalid",
                format!("Point '{pid}' coordinates must be finite"),
            );
        }
        let z_m = match resolve_goal_z_for_map_async(
            &state,
            req_map_id.as_deref(),
            pt.x,
            pt.y,
            pt.z,
        )
        .await
        {
            Ok(v) => v,
            Err(err) => return err.into_response(),
        };
        points.push(Point {
            id: pid.into_bytes(),
            frame_id: if pt.frame_id.trim().is_empty() {
                b"map".to_vec()
            } else {
                pt.frame_id.trim().as_bytes().to_vec()
            },
            x_m: pt.x,
            y_m: pt.y,
            z_m,
            has_yaw: pt.yaw.is_some(),
            yaw_rad: pt.yaw.unwrap_or(0.0),
            position_tolerance_m: pt.position_tolerance_m,
            yaw_tolerance_rad: pt.yaw_tolerance_rad,
            dwell_s: pt.dwell_s,
            action: pt.action.trim().as_bytes().to_vec(),
            enabled: pt.enabled,
            pass_through: pt.pass_through,
        });
    }

    let Some(canonical_loop_mode) = normalize_loop_mode(input.loop_mode.trim().as_bytes()) else {
        return error_response(
            StatusCode::BAD_REQUEST,
            "inspection_route_invalid",
            "loop_mode must be one of once, loop, ping_pong, return_home",
        );
    };
    let default_speed_mps = match input.default_speed_mps {
        Some(v) if !v.is_finite() || v < 0.0 || v > MAX_DEFAULT_SPEED_MPS => {
            return error_response(
                StatusCode::BAD_REQUEST,
                "inspection_route_invalid",
                "default_speed_mps must be finite and in [0.0, 5.0]",
            );
        }
        Some(v) => v,
        None => 0.0,
    };

    let name = if input.name.trim().is_empty() {
        route_id.clone()
    } else {
        input.name.trim().to_owned()
    };
    let policy = FailurePolicy::parse_name(input.failure_policy.trim().as_bytes()) as i32;
    let active_hint = active_map_id_hint(&state);
    let maps_dir = state.config.maps_dir.clone();
    let dir = state.config.inspection_dir.clone();
    let req_rev = input.revision;
    let req_map_epoch = input.map_content_epoch;
    let loop_mode_bytes = canonical_loop_mode.to_vec();
    let loop_count = input.loop_count;
    let loop_interval_s = input.loop_interval_s;
    let max_retries = input.max_retries;

    let res = tokio::task::spawn_blocking(move || {
        let map_id = req_map_id
            .or_else(|| resolve_active_map_blocking(active_hint, &maps_dir))
            .ok_or_else(|| {
                (
                    StatusCode::BAD_REQUEST,
                    "inspection_map_required",
                    "map_id is required when no active map is selected".to_owned(),
                )
            })?;
        let map_epoch = if req_map_epoch > 0 {
            req_map_epoch
        } else {
            resolve_map_content_epoch_blocking(&maps_dir, &map_id)
        };
        let store = Store::new(dir);
        let existing = store.get(map_id.as_bytes(), route_id.as_bytes());
        let revision = if req_rev == 0 {
            existing
                .as_ref()
                .map(|r| r.revision.saturating_add(1))
                .unwrap_or(1)
        } else {
            req_rev
        };
        let route = Route {
            id: route_id.as_bytes().to_vec(),
            name: name.into_bytes(),
            map_id: map_id.as_bytes().to_vec(),
            map_content_epoch: map_epoch,
            revision,
            loop_mode: loop_mode_bytes,
            loop_count,
            loop_interval_s,
            default_speed_mps,
            failure_policy: policy,
            max_retries,
            points,
        };
        let put_res = store.put(&route);
        if !put_res.ok {
            let status = if put_res.reason.contains("revision") {
                StatusCode::CONFLICT
            } else {
                StatusCode::BAD_REQUEST
            };
            return Err((status, "inspection_route_invalid", put_res.reason));
        }
        Ok(normalize_route_json(&route))
    })
    .await;

    match res {
        Ok(Ok(route_json)) => json_response(
            StatusCode::OK,
            json!({
                "schema_version": "lingtu.inspection.v1",
                "ok": true,
                "route": route_json,
                "ts": unix_now_s(),
            }),
        ),
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "inspection_save_error",
            format!("inspection route save failed: {err}"),
        ),
    }
}

pub async fn post_inspection_route(
    State(state): State<Arc<GatewayState>>,
    JsonBody(req): JsonBody<InspectionRouteInput>,
) -> Response {
    upsert_route_inner(state, None, req).await
}

pub async fn put_inspection_route(
    State(state): State<Arc<GatewayState>>,
    AxumPath(route_id): AxumPath<String>,
    JsonBody(req): JsonBody<InspectionRouteInput>,
) -> Response {
    upsert_route_inner(state, Some(route_id), req).await
}

pub async fn get_inspection_route(
    State(state): State<Arc<GatewayState>>,
    AxumPath(route_id): AxumPath<String>,
    req: Request,
) -> Response {
    let clean_rid = route_id.trim().to_owned();
    if !is_safe_id(&clean_rid) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "inspection_route_invalid",
            "Invalid route_id",
        );
    }
    let q = parse_query_map(req.uri());
    let req_map = q
        .get("map_id")
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty());
    if let Some(ref mid) = req_map {
        if !is_safe_id(mid) {
            return error_response(
                StatusCode::BAD_REQUEST,
                "inspection_route_invalid",
                "Invalid map_id",
            );
        }
    }
    let active_hint = active_map_id_hint(&state);
    let maps_dir = state.config.maps_dir.clone();
    let dir = state.config.inspection_dir.clone();

    let res = tokio::task::spawn_blocking(move || {
        let store = Store::new(dir);
        if let Some(ref mid) = req_map {
            return store.get(mid.as_bytes(), clean_rid.as_bytes());
        }
        if let Some(ref mid) = resolve_active_map_blocking(active_hint, &maps_dir) {
            if let Some(r) = store.get(mid.as_bytes(), clean_rid.as_bytes()) {
                return Some(r);
            }
        }
        find_route_across_maps(&store, &clean_rid).map(|(_, r)| r)
    })
    .await;

    match res {
        Ok(Some(route)) => json_response(
            StatusCode::OK,
            json!({
                "schema_version": "lingtu.inspection.v1",
                "ok": true,
                "route": normalize_route_json(&route),
                "ts": unix_now_s(),
            }),
        ),
        Ok(None) => error_response(
            StatusCode::NOT_FOUND,
            "inspection_route_not_found",
            format!("Inspection route '{route_id}' not found"),
        ),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "inspection_get_error",
            format!("inspection route lookup failed: {err}"),
        ),
    }
}

pub async fn delete_inspection_route(
    State(state): State<Arc<GatewayState>>,
    AxumPath(route_id): AxumPath<String>,
    req: Request,
) -> Response {
    let clean_rid = route_id.trim().to_owned();
    if !is_safe_id(&clean_rid) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "inspection_route_invalid",
            "Invalid route_id",
        );
    }
    let q = parse_query_map(req.uri());
    let req_map = q
        .get("map_id")
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty());
    if let Some(ref mid) = req_map {
        if !is_safe_id(mid) {
            return error_response(
                StatusCode::BAD_REQUEST,
                "inspection_route_invalid",
                "Invalid map_id",
            );
        }
    }
    let active_hint = active_map_id_hint(&state);
    let maps_dir = state.config.maps_dir.clone();
    let dir = state.config.inspection_dir.clone();

    let res = tokio::task::spawn_blocking(move || {
        let store = Store::new(dir);
        let active = resolve_active_map_blocking(active_hint, &maps_dir);
        let map_id = if let Some(mid) = req_map {
            mid
        } else if let Some(mid) = active.filter(|m| store.get(m.as_bytes(), clean_rid.as_bytes()).is_some()) {
            mid
        } else if let Some((mid, _)) = find_route_across_maps(&store, &clean_rid) {
            mid
        } else {
            return Err((
                StatusCode::NOT_FOUND,
                "inspection_route_not_found",
                format!("Inspection route '{clean_rid}' not found"),
            ));
        };
        let del = store.delete(map_id.as_bytes(), clean_rid.as_bytes());
        if !del.ok {
            let st = if del.reason == "route_not_found" {
                StatusCode::NOT_FOUND
            } else {
                StatusCode::BAD_REQUEST
            };
            return Err((st, "inspection_route_not_found", del.reason));
        }
        Ok((map_id, clean_rid))
    })
    .await;

    match res {
        Ok(Ok((map_id, rid))) => json_response(
            StatusCode::OK,
            json!({
                "ok": true,
                "action": "delete",
                "route_id": rid,
                "map_id": map_id,
            }),
        ),
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "inspection_delete_error",
            format!("inspection route delete failed: {err}"),
        ),
    }
}

fn inspection_state_upper(state_code: i32, raw_state: &str) -> String {
    if let Some(rs) = RunState::from_i32(state_code) {
        return rs.name().to_ascii_uppercase();
    }
    let trimmed = raw_state.trim();
    if trimmed.is_empty() {
        "UNKNOWN".to_owned()
    } else {
        trimmed.to_ascii_uppercase()
    }
}

fn project_inspection_task_status(
    rec: &InspectionTaskRecord,
    live: &crate::state::InspectionRuntimeSnapshot,
) -> Value {
    let live_matches = !live.task_id.is_empty() && live.task_id == rec.task_id;
    let state_code = if live_matches { live.state } else { rec.state_code };
    let current_state = inspection_state_upper(state_code, &rec.state);
    let terminal = matches!(
        current_state.as_str(),
        "SUCCEEDED" | "SUCCESS" | "COMPLETED" | "FAILED" | "CANCELLED"
    );
    let can_pause = !terminal && current_state != "PAUSED";
    let can_resume = current_state == "PAUSED";
    let can_cancel = !terminal;
    let mut available_actions: Vec<&'static str> = Vec::new();
    if can_pause {
        available_actions.push("pause");
    }
    if can_resume {
        available_actions.push("resume");
    }
    if can_cancel {
        available_actions.push("cancel");
    }
    let has_native_events = rec.timeline.iter().any(|e| {
        e.get("event_sequence")
            .and_then(Value::as_u64)
            .is_some_and(|s| s > 0)
    });
    let confirmed = live_matches || has_native_events;
    let last_native = rec
        .timeline
        .iter()
        .rev()
        .find(|e| e.get("event_sequence").and_then(Value::as_u64).is_some_and(|s| s > 0));
    let snapshot_pts = rec
        .route_snapshot
        .get("points")
        .and_then(Value::as_array)
        .map(Vec::len)
        .unwrap_or(0) as u32;
    let point_count = if live_matches && live.point_count > 0 {
        live.point_count
    } else if let Some(pc) = last_native
        .and_then(|e| e.get("point_count"))
        .and_then(Value::as_u64)
        .filter(|&n| n > 0)
    {
        pc as u32
    } else {
        snapshot_pts
    };
    let completed_points = if current_state == "SUCCEEDED" || current_state == "COMPLETED" {
        point_count
    } else if live_matches {
        live.point_index.min(point_count)
    } else if let Some(pi) = last_native.and_then(|e| e.get("point_index")).and_then(Value::as_u64) {
        (pi as u32).min(point_count)
    } else {
        0
    };
    let current_point_number = if point_count > 0 && !terminal {
        Some((completed_points + 1).min(point_count))
    } else {
        None
    };
    let current_point_id = current_point_number
        .and_then(|n| {
            rec.route_snapshot
                .get("points")
                .and_then(Value::as_array)
                .and_then(|arr| arr.get((n - 1) as usize))
                .and_then(|p| p.get("id"))
                .and_then(Value::as_str)
        })
        .unwrap_or("")
        .to_owned();
    let map_content_epoch = rec
        .route_snapshot
        .get("map_content_epoch")
        .and_then(Value::as_i64)
        .unwrap_or(1);
    let reason = if live_matches && !live.reason.is_empty() {
        live.reason.clone()
    } else {
        rec.reason.clone()
    };

    json!({
        "schema_version": "lingtu.inspection.task.v1",
        "ok": true,
        "found": true,
        "task_id": rec.task_id,
        "request_id": rec.request_id,
        "route_id": rec.route_id,
        "map_id": rec.map_id,
        "route_revision": rec.route_revision,
        "state": current_state.to_ascii_lowercase(),
        "current_state": current_state,
        "state_code": state_code,
        "state_source": if confirmed { "native_task_event" } else { "business_ack_only" },
        "execution_confirmed": confirmed,
        "terminal": terminal,
        "terminal_source": if terminal { "native_task_event" } else { "" },
        "reason": reason,
        "progress": {
            "known": live_matches || point_count > 0,
            "completed_points": completed_points,
            "point_count": point_count,
            "current_point_number": current_point_number,
            "current_point_id": current_point_id,
            "loop_number": if live_matches { Some(live.loop_index + 1) } else { Some(1) },
            "retry_count": if live_matches { live.retry_count } else { 0 },
            "action": if live_matches { live.action.as_str() } else { "" },
            "evidence_id": if live_matches { live.evidence_id.as_str() } else { "" },
        },
        "available_actions": available_actions,
        "can_pause": can_pause,
        "can_resume": can_resume,
        "can_cancel": can_cancel,
        "identity": {
            "task_id": rec.task_id,
            "route_id": rec.route_id,
            "map_id": rec.map_id,
            "map_content_epoch": map_content_epoch,
            "route_revision": rec.route_revision,
        },
        "product_session_id": rec.product_session_id,
        "created_at": rec.created_at,
        "updated_at": rec.updated_at,
        "timeline": rec.timeline,
        "delivery": {
            "continuity": "live",
            "history_complete": true,
            "retention": "durable_gateway_projection",
        },
    })
}

pub async fn get_inspection_tasks(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    let q = parse_query_map(req.uri());
    let map_filter = q.get("map_id").cloned().filter(|s| !s.is_empty());
    let route_filter = q.get("route_id").cloned().filter(|s| !s.is_empty());
    let include_terminal = q
        .get("include_terminal")
        .map(|s| matches!(s.to_ascii_lowercase().as_str(), "1" | "true" | "yes"))
        .unwrap_or(false);
    let limit = q
        .get("limit")
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(20)
        .clamp(1, 200);
    let dir = state.config.inspection_dir.clone();
    let live = state.telemetry.read().inspection.clone();

    let res = tokio::task::spawn_blocking(move || {
        let tasks: Vec<Value> = load_all_tasks(&dir)
            .into_iter()
            .filter(|t| map_filter.as_deref().is_none_or(|m| t.map_id == m))
            .filter(|t| route_filter.as_deref().is_none_or(|r| t.route_id == r))
            .map(|t| project_inspection_task_status(&t, &live))
            .filter(|v| include_terminal || v.get("terminal").and_then(Value::as_bool) != Some(true))
            .take(limit)
            .collect();
        tasks
    })
    .await;

    match res {
        Ok(tasks) => json_response(
            StatusCode::OK,
            json!({
                "schema_version": "lingtu.inspection.task.v1",
                "retention": "durable_gateway_projection",
                "ok": true,
                "tasks": tasks,
                "count": tasks.len(),
                "ts": unix_now_s(),
            }),
        ),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "inspection_tasks_error",
            format!("inspection task list failed: {err}"),
        ),
    }
}

pub async fn post_inspection_task(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<InspectionTaskStartInput>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    if state.is_estop_latched() {
        return error_response(
            StatusCode::CONFLICT,
            "estop_latched",
            "Cannot start inspection task while E-stop is latched",
        );
    }
    let route_id = req.route_id.trim().to_owned();
    if !is_safe_id(&route_id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "inspection_route_invalid",
            "Invalid route_id",
        );
    }
    if let Some(ref mid) = req.map_id {
        if !mid.trim().is_empty() && !is_safe_id(mid.trim()) {
            return error_response(
                StatusCode::BAD_REQUEST,
                "inspection_route_invalid",
                "Invalid map_id",
            );
        }
    }
    let task_id = match req.task_id.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
        Some(tid) => {
            if !is_safe_id(tid) {
                return error_response(
                    StatusCode::BAD_REQUEST,
                    "inspection_task_invalid",
                    "Invalid task_id",
                );
            }
            tid.to_owned()
        }
        None => format!("insp-task-{}", &uuid::Uuid::new_v4().simple().to_string()[..12]),
    };
    let request_id = req
        .request_id
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned)
        .unwrap_or_else(|| format!("insp-req-{}", &uuid::Uuid::new_v4().simple().to_string()[..12]));

    let req_map = req
        .map_id
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned);
    let active_hint = active_map_id_hint(&state);
    let maps_dir = state.config.maps_dir.clone();
    let dir = state.config.inspection_dir.clone();
    let backend = Arc::clone(&state.backend);
    let product_session_id = state.session_id.clone();
    let req_rev = req.revision;
    let tid_c = task_id.clone();
    let rid_c = route_id.clone();
    let req_id_c = request_id.clone();

    let res = tokio::task::spawn_blocking(move || {
        let store = Store::new(dir.clone());
        let active = resolve_active_map_blocking(active_hint, &maps_dir);
        let (map_id, route) = if let Some(mid) = req_map {
            if let Some(ref active_id) = active {
                if mid != *active_id {
                    return Err((
                        StatusCode::CONFLICT,
                        "inspection_map_mismatch",
                        format!(
                            "Inspection route belongs to map '{mid}', active map is '{active_id}'"
                        ),
                    ));
                }
            } else if backend.is_live_zenoh() {
                return Err((
                    StatusCode::CONFLICT,
                    "no_active_map",
                    "Cannot start inspection without an active map".to_owned(),
                ));
            }
            match store.get(mid.as_bytes(), rid_c.as_bytes()) {
                Some(r) => (mid, r),
                None => {
                    return Err((
                        StatusCode::NOT_FOUND,
                        "inspection_route_not_found",
                        format!("Inspection route '{rid_c}' not found on map '{mid}'"),
                    ));
                }
            }
        } else if let Some((mid, r)) = active
            .as_deref()
            .and_then(|m| store.get(m.as_bytes(), rid_c.as_bytes()).map(|r| (m.to_owned(), r)))
            .or_else(|| {
                if active.is_none() && !backend.is_live_zenoh() {
                    find_route_across_maps(&store, &rid_c)
                } else {
                    None
                }
            })
        {
            (mid, r)
        } else if active.is_none() && backend.is_live_zenoh() {
            return Err((
                StatusCode::CONFLICT,
                "no_active_map",
                "Cannot start inspection without an active map".to_owned(),
            ));
        } else {
            return Err((
                StatusCode::NOT_FOUND,
                "inspection_route_not_found",
                format!("Inspection route '{rid_c}' not found"),
            ));
        };

        if req_rev != 0 && req_rev != route.revision {
            return Err((
                StatusCode::CONFLICT,
                "inspection_route_revision_mismatch",
                format!(
                    "Requested revision {req_rev} does not match stored revision {}",
                    route.revision
                ),
            ));
        }

        let outcome = backend
            .send_inspection_command(
                enums::InspectionCommandKind::START,
                &tid_c,
                &rid_c,
                route.revision,
                "operator_start",
            )
            .map_err(|e| (StatusCode::SERVICE_UNAVAILABLE, "inspection_native_unavailable", e))?;
        if !outcome.accepted {
            return Err((
                StatusCode::CONFLICT,
                "inspection_task_rejected",
                outcome.reason,
            ));
        }

        let now = unix_now_s();
        let snapshot = normalize_route_json(&route);
        let rec = InspectionTaskRecord {
            task_id: tid_c.clone(),
            request_id: req_id_c.clone(),
            route_id: rid_c.clone(),
            map_id: map_id.clone(),
            route_revision: route.revision,
            state: "validating".to_owned(),
            state_code: RunState::Validating as i32,
            product_session_id,
            created_at: now,
            updated_at: now,
            reason: "accepted".to_owned(),
            route_snapshot: snapshot,
            timeline: vec![json!({
                "sequence": 1,
                "timestamp": now,
                "kind": 1,
                "kind_name": "task_accepted",
                "state": "validating",
                "request_id": req_id_c,
                "reason": "operator_start",
            })],
            evidence: BTreeMap::new(),
        };
        let _guard = TASK_JOURNAL_LOCK.lock();
        save_task_record(&dir, &rec)
            .map_err(|e| (StatusCode::SERVICE_UNAVAILABLE, "inspection_task_journal_commit_failed", e))?;
        Ok(rec)
    })
    .await;

    match res {
        Ok(Ok(rec)) => {
            state.runtime_logs.record(
                &format!("Inspection task started: {}", rec.task_id),
                "ok",
                "task",
                &format!("route={} map={}", rec.route_id, rec.map_id),
                "inspection",
            );
            let payload = json!({
                "schema_version": "lingtu.inspection.task.v1",
                "ok": true,
                "accepted": true,
                "action": "start",
                "task_id": rec.task_id,
                "request_id": rec.request_id,
                "route_id": rec.route_id,
                "map_id": rec.map_id,
                "revision": rec.route_revision,
                "state": rec.state,
                "lifecycle": "submission_accepted",
                "terminal": false,
                "ts": unix_now_s(),
            });
            state.emit_event("inspection_task_event", payload.clone());
            json_response(StatusCode::ACCEPTED, payload)
        }
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "inspection_start_error",
            format!("inspection start failed: {err}"),
        ),
    }
}

pub async fn get_inspection_task(
    State(state): State<Arc<GatewayState>>,
    AxumPath(task_id): AxumPath<String>,
) -> Response {
    if !is_safe_id(&task_id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "inspection_task_invalid",
            "Invalid task_id",
        );
    }
    let dir = state.config.inspection_dir.clone();
    let tid = task_id.clone();
    let live = state.telemetry.read().inspection.clone();
    let res = tokio::task::spawn_blocking(move || load_task_record(&dir, &tid)).await;
    match res {
        Ok(Some(rec)) => json_response(StatusCode::OK, project_inspection_task_status(&rec, &live)),
        Ok(None) => json_response(
            StatusCode::OK,
            json!({
                "schema_version": "lingtu.inspection.task.v1",
                "ok": true,
                "found": false,
                "task_id": task_id,
                "current_state": "UNKNOWN",
                "state_source": "none",
                "execution_confirmed": false,
                "terminal": true,
                "terminal_source": "missing",
                "reason": "inspection_task_not_found",
                "progress": {
                    "known": false,
                    "completed_points": 0,
                    "point_count": 0,
                    "current_point_number": Value::Null,
                    "current_point_id": "",
                    "loop_number": Value::Null,
                    "retry_count": 0,
                    "action": "",
                    "evidence_id": "",
                },
                "available_actions": [],
                "can_pause": false,
                "can_resume": false,
                "can_cancel": false,
                "identity": { "task_id": task_id },
                "timeline": [],
                "delivery": { "continuity": "missing" },
                "updated_at": unix_now_s(),
            }),
        ),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "inspection_task_error",
            format!("inspection task lookup failed: {err}"),
        ),
    }
}

async fn control_inspection_task_inner(
    state: Arc<GatewayState>,
    task_id: String,
    action: &'static str,
    cmd_kind: i32,
    new_state: RunState,
    req: InspectionTaskControlInput,
) -> Response {
    if !is_safe_id(&task_id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "inspection_task_invalid",
            "Invalid task_id",
        );
    }
    if action == "resume" && state.is_estop_latched() {
        return error_response(
            StatusCode::CONFLICT,
            "estop_latched",
            "Cannot resume inspection task while E-stop is latched",
        );
    }

    let reason = req
        .reason
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned)
        .unwrap_or_else(|| format!("operator_{action}"));
    let request_id = req
        .request_id
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned)
        .unwrap_or_else(|| format!("insp-req-{}", &uuid::Uuid::new_v4().simple().to_string()[..12]));

    let dir = state.config.inspection_dir.clone();
    let backend = Arc::clone(&state.backend);
    let tid = task_id.clone();
    let req_id_c = request_id.clone();
    let reason_c = reason.clone();

    let res = tokio::task::spawn_blocking(move || {
        let Some(rec_check) = load_task_record(&dir, &tid) else {
            return Err((
                StatusCode::NOT_FOUND,
                "inspection_task_not_found",
                format!("Inspection task '{tid}' not found"),
            ));
        };
        let outcome = backend
            .send_inspection_command(cmd_kind, &tid, &rec_check.route_id, rec_check.route_revision, &reason_c)
            .map_err(|e| (StatusCode::SERVICE_UNAVAILABLE, "inspection_native_unavailable", e))?;
        if !outcome.accepted {
            return Err((
                StatusCode::CONFLICT,
                "inspection_task_rejected",
                outcome.reason,
            ));
        }
        let _guard = TASK_JOURNAL_LOCK.lock();
        let mut rec = load_task_record(&dir, &tid).unwrap_or(rec_check);
        let now = unix_now_s();
        rec.state = new_state.name().to_owned();
        rec.state_code = new_state as i32;
        rec.updated_at = now;
        rec.reason = reason_c.clone();
        let next_seq = rec.timeline.len() as u64 + 1;
        rec.timeline.push(json!({
            "sequence": next_seq,
            "timestamp": now,
            "kind": 2,
            "kind_name": "state_changed",
            "action": action,
            "state": rec.state,
            "request_id": req_id_c,
            "reason": reason_c,
        }));
        save_task_record(&dir, &rec)
            .map_err(|e| (StatusCode::SERVICE_UNAVAILABLE, "inspection_task_journal_commit_failed", e))?;
        Ok(rec)
    })
    .await;

    match res {
        Ok(Ok(rec)) => {
            let payload = json!({
                "schema_version": "lingtu.inspection.task.v1",
                "ok": true,
                "accepted": true,
                "action": action,
                "task_id": rec.task_id,
                "request_id": request_id,
                "state": rec.state,
                "lifecycle": "submission_accepted",
                "terminal": false,
                "ts": unix_now_s(),
            });
            state.emit_event("inspection_task_event", payload.clone());
            json_response(StatusCode::ACCEPTED, payload)
        }
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "inspection_control_error",
            format!("inspection task {action} failed: {err}"),
        ),
    }
}

pub async fn post_inspection_task_cancel(
    State(state): State<Arc<GatewayState>>,
    AxumPath(task_id): AxumPath<String>,
    OptionalJsonBody(req): OptionalJsonBody<InspectionTaskControlInput>,
) -> Response {
    control_inspection_task_inner(
        state,
        task_id,
        "cancel",
        enums::InspectionCommandKind::CANCEL,
        RunState::Cancelled,
        req,
    )
    .await
}

pub async fn post_inspection_task_pause(
    State(state): State<Arc<GatewayState>>,
    AxumPath(task_id): AxumPath<String>,
    OptionalJsonBody(req): OptionalJsonBody<InspectionTaskControlInput>,
) -> Response {
    control_inspection_task_inner(
        state,
        task_id,
        "pause",
        enums::InspectionCommandKind::PAUSE,
        RunState::Paused,
        req,
    )
    .await
}

pub async fn post_inspection_task_resume(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    AxumPath(task_id): AxumPath<String>,
    OptionalJsonBody(req): OptionalJsonBody<InspectionTaskControlInput>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    control_inspection_task_inner(
        state,
        task_id,
        "resume",
        enums::InspectionCommandKind::RESUME,
        RunState::Navigating,
        req,
    )
    .await
}

pub async fn get_inspection_task_report(
    State(state): State<Arc<GatewayState>>,
    AxumPath(task_id): AxumPath<String>,
) -> Response {
    if !is_safe_id(&task_id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "inspection_task_invalid",
            "Invalid task_id",
        );
    }
    let dir = state.config.inspection_dir.clone();
    let tid = task_id.clone();
    let res = tokio::task::spawn_blocking(move || {
        let Some(rec) = load_task_record(&dir, &tid) else {
            return None;
        };
        let ev_root = evidence_root(&dir);
        let mut evidence_map = rec.evidence.clone();
        for entry in &rec.timeline {
            if let Some(eid) = entry
                .get("evidence_id")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
            {
                evidence_map.entry(eid.to_owned()).or_insert_with(|| {
                    json!({
                        "evidence_id": eid,
                        "task_id": rec.task_id,
                        "point_index": entry.get("point_index").cloned().unwrap_or(Value::Null),
                        "loop_index": entry.get("loop_index").cloned().unwrap_or(Value::Null),
                        "action": entry.get("action").cloned().unwrap_or(json!("")),
                        "timestamp": entry.get("timestamp").cloned().unwrap_or(Value::Null),
                        "reason": entry.get("reason").cloned().unwrap_or(json!("")),
                    })
                });
            }
        }
        for (eid, entry) in evidence_map.iter_mut() {
            if is_safe_id(eid) {
                if let Ok((_, manifest, reviews)) = load_evidence_manifest_and_reviews(&ev_root, eid) {
                    let mut summary = build_evidence_summary(eid, &manifest, &reviews);
                    if let (Some(dst), Some(src)) = (summary.as_object_mut(), entry.as_object()) {
                        for (k, v) in src {
                            dst.entry(k.clone()).or_insert_with(|| v.clone());
                        }
                    }
                    *entry = summary;
                }
            }
        }
        Some((rec, evidence_map))
    })
    .await;
    match res {
        Ok(Some((rec, evidence_map))) => {
            let points = rec
                .route_snapshot
                .get("points")
                .and_then(Value::as_array)
                .map(|a| a.len())
                .unwrap_or(0);
            let kind5_count = rec
                .timeline
                .iter()
                .filter(|e| e.get("kind").and_then(Value::as_i64) == Some(5))
                .count();
            let evidence_count = evidence_map.len().max(kind5_count);
            json_response(
                StatusCode::OK,
                json!({
                    "schema_version": "lingtu.inspection.report.v1",
                    "ok": true,
                    "task_id": rec.task_id,
                    "route_id": rec.route_id,
                    "map_id": rec.map_id,
                    "route_revision": rec.route_revision,
                    "state": rec.state,
                    "summary": {
                        "total_points": points,
                        "evidence_count": evidence_count,
                        "timeline_events": rec.timeline.len(),
                    },
                    "route": rec.route_snapshot,
                    "timeline": rec.timeline,
                    "evidence": evidence_map,
                    "ts": unix_now_s(),
                }),
            )
        }
        Ok(None) => error_response(
            StatusCode::NOT_FOUND,
            "inspection_task_not_found",
            format!("Inspection task '{task_id}' not found"),
        ),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "inspection_report_error",
            format!("inspection report failed: {err}"),
        ),
    }
}

pub async fn get_inspection_schedules(
    State(state): State<Arc<GatewayState>>,
    req: Request,
) -> Response {
    let q = parse_query_map(req.uri());
    let start_filter = q.get("start").cloned().filter(|s| is_valid_iso_date(s));
    let end_filter = q.get("end").cloned().filter(|s| is_valid_iso_date(s));
    if let (Some(ref s), Some(ref e)) = (&start_filter, &end_filter) {
        if e < s {
            return error_response(
                StatusCode::UNPROCESSABLE_ENTITY,
                "schedule_invalid_date_range",
                "end date precedes start date",
            );
        }
    }

    let dir = state.config.inspection_dir.clone();
    let res = tokio::task::spawn_blocking(move || {
        let mut list = load_schedules(&dir);
        if let (Some(ref s), Some(ref e)) = (&start_filter, &end_filter) {
            list.retain(|item| item.start_date.as_str() <= e.as_str() && item.end_date.as_str() >= s.as_str());
        }
        list
    })
    .await;

    match res {
        Ok(schedules) => json_response(
            StatusCode::OK,
            json!({
                "ok": true,
                "timezone": "Asia/Shanghai",
                "scheduler_running": false,
                "schedules": schedules,
                "occurrences": [],
                "count": schedules.len(),
            }),
        ),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "inspection_schedules_error",
            format!("failed to load schedules: {err}"),
        ),
    }
}

async fn save_schedule_inner(
    state: Arc<GatewayState>,
    schedule_id: Option<String>,
    input: ScheduleInput,
) -> Response {
    let name = input.name.trim().to_owned();
    if name.is_empty() || name.chars().count() > 120 {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_schedule",
            "schedule name must be 1..=120 chars",
        );
    }
    if !is_safe_id(&input.route_id) || !is_safe_id(&input.map_id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "inspection_route_invalid",
            "Invalid route_id or map_id",
        );
    }
    if let Some(ref sid) = schedule_id {
        if !is_safe_id(sid) {
            return error_response(
                StatusCode::BAD_REQUEST,
                "invalid_schedule_id",
                "Invalid schedule_id",
            );
        }
    }
    if !is_valid_iso_date(&input.start_date)
        || !is_valid_iso_date(&input.end_date)
        || input.end_date < input.start_date
    {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "schedule_invalid_date_range",
            "start_date and end_date must be valid YYYY-MM-DD with end_date >= start_date",
        );
    }
    if !is_valid_hhmm(&input.local_time) {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_schedule_time",
            "local_time must match HH:MM (00:00..23:59)",
        );
    }
    if !matches!(input.frequency.as_str(), "once" | "daily" | "weekly") {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_schedule_frequency",
            "frequency must be once, daily, or weekly",
        );
    }
    if input.frequency == "once" && input.end_date != input.start_date {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_schedule",
            "one-off schedules require start_date == end_date",
        );
    }
    let mut weekdays = input.weekdays.clone();
    weekdays.sort_unstable();
    weekdays.dedup();
    if weekdays.iter().any(|&d| d > 6) {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_schedule",
            "weekdays must be in 0..=6",
        );
    }
    if input.frequency == "weekly" && weekdays.is_empty() {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_schedule",
            "weekly schedules require at least one weekday",
        );
    }

    let dir = state.config.inspection_dir.clone();
    let is_create = schedule_id.is_none();
    let res = tokio::task::spawn_blocking(move || {
        let store = Store::new(dir.clone());
        let Some(route) = store.get(input.map_id.as_bytes(), input.route_id.as_bytes()) else {
            return Err((
                StatusCode::NOT_FOUND,
                "inspection_route_not_found",
                format!("Route '{}' not found on map '{}'", input.route_id, input.map_id),
            ));
        };
        let rev = if input.revision == 0 {
            route.revision
        } else {
            if route.revision != input.revision {
                return Err((
                    StatusCode::CONFLICT,
                    "inspection_route_revision_mismatch",
                    "schedule requires the saved route revision".to_owned(),
                ));
            }
            input.revision
        };

        let now = unix_now_s();
        let mut records = load_schedules(&dir);
        let saved = if let Some(sid) = schedule_id {
            let Some(existing) = records.iter_mut().find(|r| r.id == sid) else {
                return Err((
                    StatusCode::NOT_FOUND,
                    "schedule_not_found",
                    format!("Schedule '{sid}' not found"),
                ));
            };
            existing.name = name;
            existing.route_id = input.route_id;
            existing.map_id = input.map_id;
            existing.revision = rev;
            existing.start_date = input.start_date;
            existing.end_date = input.end_date;
            existing.local_time = input.local_time;
            existing.frequency = input.frequency;
            existing.weekdays = weekdays;
            existing.timezone = input.timezone;
            existing.enabled = input.enabled;
            existing.updated_at = now;
            existing.version = existing.version.saturating_add(1);
            existing.clone()
        } else {
            let rec = ScheduleRecord {
                id: format!("schedule-{}", &uuid::Uuid::new_v4().simple().to_string()[..12]),
                name,
                route_id: input.route_id,
                map_id: input.map_id,
                revision: rev,
                start_date: input.start_date,
                end_date: input.end_date,
                local_time: input.local_time,
                frequency: input.frequency,
                weekdays,
                timezone: input.timezone,
                enabled: input.enabled,
                created_at: now,
                updated_at: now,
                version: 1,
            };
            records.push(rec.clone());
            rec
        };
        save_schedules(&dir, &records)
            .map_err(|e| (StatusCode::INTERNAL_SERVER_ERROR, "schedule_save_failed", e))?;
        Ok(saved)
    })
    .await;

    match res {
        Ok(Ok(rec)) => {
            let status = if is_create {
                StatusCode::CREATED
            } else {
                StatusCode::OK
            };
            json_response(status, serde_json::to_value(rec).unwrap_or_else(|_| json!({})))
        }
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "schedule_save_error",
            format!("schedule save failed: {err}"),
        ),
    }
}

pub async fn post_inspection_schedule(
    State(state): State<Arc<GatewayState>>,
    JsonBody(req): JsonBody<ScheduleInput>,
) -> Response {
    save_schedule_inner(state, None, req).await
}

pub async fn put_inspection_schedule(
    State(state): State<Arc<GatewayState>>,
    AxumPath(schedule_id): AxumPath<String>,
    JsonBody(req): JsonBody<ScheduleInput>,
) -> Response {
    save_schedule_inner(state, Some(schedule_id), req).await
}

pub async fn delete_inspection_schedule_query(
    State(state): State<Arc<GatewayState>>,
    req: Request,
) -> Response {
    let q = parse_query_map(req.uri());
    let Some(sid) = q.get("id").or_else(|| q.get("schedule_id")).cloned() else {
        return error_response(
            StatusCode::BAD_REQUEST,
            "schedule_id_required",
            "Specify schedule id via ?id= or /schedules/{schedule_id}",
        );
    };
    delete_inspection_schedule(State(state), AxumPath(sid)).await
}

pub async fn delete_inspection_schedule(
    State(state): State<Arc<GatewayState>>,
    AxumPath(schedule_id): AxumPath<String>,
) -> Response {
    if !is_safe_id(&schedule_id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_schedule_id",
            "Invalid schedule_id",
        );
    }
    let dir = state.config.inspection_dir.clone();
    let sid = schedule_id.clone();
    let res = tokio::task::spawn_blocking(move || {
        let mut records = load_schedules(&dir);
        let before = records.len();
        records.retain(|r| r.id != sid);
        if records.len() == before {
            return Err((
                StatusCode::NOT_FOUND,
                "schedule_not_found",
                format!("Schedule '{sid}' not found"),
            ));
        }
        save_schedules(&dir, &records)
            .map_err(|e| (StatusCode::INTERNAL_SERVER_ERROR, "schedule_delete_failed", e))?;
        Ok(())
    })
    .await;

    match res {
        Ok(Ok(())) => json_response(
            StatusCode::OK,
            json!({"ok": true, "deleted": true, "id": schedule_id}),
        ),
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "schedule_delete_error",
            format!("schedule delete failed: {err}"),
        ),
    }
}

fn is_safe_artifact_filename(value: &str) -> bool {
    !value.is_empty()
        && value != "."
        && value != ".."
        && !value.contains('/')
        && !value.contains('\\')
        && !value.chars().any(|c| c.is_control())
}

fn is_valid_review_verdict(verdict: &str) -> bool {
    matches!(verdict, "normal" | "anomaly" | "inconclusive")
}

fn read_evidence_reviews(dir: &Path) -> Result<Vec<Value>, HttpErr> {
    let raw = match fs::read_to_string(dir.join("reviews.json")) {
        Ok(s) => s,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(Vec::new()),
        Err(e) => {
            return Err((
                StatusCode::CONFLICT,
                "inspection_evidence_integrity_failed",
                format!("cannot read reviews.json: {e}"),
            ));
        }
    };
    let parsed: Value = serde_json::from_str(&raw).map_err(|e| {
        (
            StatusCode::CONFLICT,
            "inspection_evidence_integrity_failed",
            format!("invalid review history JSON: {e}"),
        )
    })?;
    let Some(arr) = parsed.as_array() else {
        return Err((
            StatusCode::CONFLICT,
            "inspection_evidence_integrity_failed",
            "review history must be an array".to_owned(),
        ));
    };
    for item in arr {
        let valid = item.as_object().is_some_and(|obj| {
            obj.get("verdict")
                .and_then(Value::as_str)
                .is_some_and(is_valid_review_verdict)
                && obj.get("note").is_some_and(Value::is_string)
                && obj.get("reviewed_at").is_some_and(Value::is_string)
        });
        if !valid {
            return Err((
                StatusCode::CONFLICT,
                "inspection_evidence_integrity_failed",
                "invalid review record in reviews.json".to_owned(),
            ));
        }
    }
    Ok(arr.clone())
}

fn load_evidence_manifest_and_reviews(
    root: &Path,
    eid: &str,
) -> Result<(PathBuf, Value, Vec<Value>), HttpErr> {
    let dir = root.join("requests").join(eid);
    if !dir.is_dir() {
        return Err((
            StatusCode::NOT_FOUND,
            "inspection_evidence_not_found",
            "inspection evidence was not found".to_owned(),
        ));
    }
    let raw = fs::read_to_string(dir.join("manifest.json")).map_err(|_| {
        (
            StatusCode::CONFLICT,
            "inspection_evidence_integrity_failed",
            "evidence manifest missing or unreadable".to_owned(),
        )
    })?;
    let manifest: Value = serde_json::from_str(&raw).map_err(|_| {
        (
            StatusCode::CONFLICT,
            "inspection_evidence_integrity_failed",
            "evidence manifest invalid JSON".to_owned(),
        )
    })?;
    if !manifest.is_object() {
        return Err((
            StatusCode::CONFLICT,
            "inspection_evidence_integrity_failed",
            "evidence manifest must be a JSON object".to_owned(),
        ));
    }
    let reviews = read_evidence_reviews(&dir)?;
    Ok((dir, manifest, reviews))
}

fn manifest_artifact_records(manifest: &Value) -> Result<&Vec<Value>, HttpErr> {
    let Some(persistence) = manifest.get("persistence").and_then(Value::as_object) else {
        return Err((
            StatusCode::CONFLICT,
            "inspection_evidence_integrity_failed",
            "manifest persistence section is missing or invalid".to_owned(),
        ));
    };
    let Some(artifacts) = persistence.get("artifacts").and_then(Value::as_array) else {
        return Err((
            StatusCode::CONFLICT,
            "inspection_evidence_integrity_failed",
            "manifest artifacts must be an array".to_owned(),
        ));
    };
    for rec in artifacts {
        if !rec.is_object() || rec.get("kind").and_then(Value::as_str).is_none() {
            return Err((
                StatusCode::CONFLICT,
                "inspection_evidence_integrity_failed",
                "manifest artifact record is invalid".to_owned(),
            ));
        }
    }
    Ok(artifacts)
}

fn public_evidence_artifacts(eid: &str, manifest: &Value) -> Vec<Value> {
    let Ok(records) = manifest_artifact_records(manifest) else {
        return Vec::new();
    };
    let mut public = Vec::with_capacity(records.len());
    for rec in records {
        let mut item = serde_json::Map::new();
        for key in ["kind", "media_type", "bytes"] {
            if let Some(v) = rec.get(key) {
                if !v.is_null() {
                    item.insert(key.to_owned(), v.clone());
                }
            }
        }
        if rec.get("kind").and_then(Value::as_str) == Some("measurement") {
            for key in ["modality", "sensor_id", "metadata"] {
                if let Some(v) = rec.get(key) {
                    if !v.is_null() {
                        item.insert(key.to_owned(), v.clone());
                    }
                }
            }
            if let Some(sid) = rec.get("sensor_id").and_then(Value::as_str) {
                item.insert(
                    "download_url".to_owned(),
                    json!(format!(
                        "/api/v1/inspection/evidence/{eid}/measurements/{sid}"
                    )),
                );
            }
        }
        public.push(Value::Object(item));
    }
    public
}

fn build_evidence_summary(eid: &str, manifest: &Value, reviews: &[Value]) -> Value {
    let mut persistence_pub = serde_json::Map::new();
    if let Some(obj) = manifest.get("persistence").and_then(Value::as_object) {
        for (k, v) in obj {
            if k != "artifacts" {
                persistence_pub.insert(k.clone(), v.clone());
            }
        }
    }
    let mut summary = serde_json::Map::new();
    summary.insert("evidence_id".to_owned(), json!(eid));
    summary.insert(
        "request".to_owned(),
        manifest.get("request").cloned().unwrap_or_else(|| json!({})),
    );
    summary.insert(
        "analysis".to_owned(),
        manifest.get("analysis").cloned().unwrap_or_else(|| json!({})),
    );
    summary.insert("persistence".to_owned(), Value::Object(persistence_pub));
    summary.insert(
        "artifacts".to_owned(),
        Value::Array(public_evidence_artifacts(eid, manifest)),
    );
    if let Some(latest) = reviews.last() {
        summary.insert("review".to_owned(), latest.clone());
    }
    Value::Object(summary)
}

fn read_manifest_evidence_artifact(
    dir: &Path,
    manifest: &Value,
    kind: &str,
    sensor_id: Option<&str>,
) -> Result<(Vec<u8>, String), HttpErr> {
    let is_measurement = kind == "measurement" && sensor_id.is_some();
    if let Some(sid) = sensor_id {
        if !is_safe_id(sid) {
            return Err((
                StatusCode::NOT_FOUND,
                "inspection_evidence_not_found",
                "inspection evidence was not found".to_owned(),
            ));
        }
    }
    if !is_measurement && !matches!(kind, "rgb" | "pose" | "detections") {
        return Err((
            StatusCode::BAD_REQUEST,
            "inspection_evidence_artifact_kind_invalid",
            format!("Unsupported inspection evidence artifact kind '{kind}'"),
        ));
    }

    let records = manifest_artifact_records(manifest)?;
    let matching: Vec<&Value> = records
        .iter()
        .filter(|rec| {
            rec.get("kind").and_then(Value::as_str) == Some(kind)
                && (!is_measurement || rec.get("sensor_id").and_then(Value::as_str) == sensor_id)
        })
        .collect();
    if matching.is_empty() {
        return Err((
            StatusCode::NOT_FOUND,
            "inspection_evidence_not_found",
            "Requested inspection evidence artifact was not found".to_owned(),
        ));
    }
    if matching.len() != 1 {
        return Err((
            StatusCode::CONFLICT,
            "inspection_evidence_integrity_failed",
            format!("Ambiguous artifact identity: {kind}"),
        ));
    }
    let record = matching[0];
    let Some(rel_path) = record.get("path").and_then(Value::as_str) else {
        return Err((
            StatusCode::CONFLICT,
            "inspection_evidence_integrity_failed",
            "artifact path is missing or invalid".to_owned(),
        ));
    };
    if !is_safe_artifact_filename(rel_path) {
        return Err((
            StatusCode::CONFLICT,
            "inspection_evidence_integrity_failed",
            "artifact path is invalid".to_owned(),
        ));
    }
    let Some(expected_bytes) = record.get("bytes").and_then(Value::as_u64) else {
        return Err((
            StatusCode::CONFLICT,
            "inspection_evidence_integrity_failed",
            format!("artifact byte count is invalid: {kind}"),
        ));
    };

    let payload = fs::read(dir.join(rel_path)).map_err(|e| {
        (
            StatusCode::CONFLICT,
            "inspection_evidence_integrity_failed",
            format!("Failed to read evidence artifact: {e}"),
        )
    })?;
    if payload.len() as u64 != expected_bytes {
        return Err((
            StatusCode::CONFLICT,
            "inspection_evidence_integrity_failed",
            format!("artifact byte count mismatch: {kind}"),
        ));
    }
    let media_type = record
        .get("media_type")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .unwrap_or("application/octet-stream")
        .to_owned();
    Ok((payload, media_type))
}

pub async fn get_inspection_evidence(
    State(state): State<Arc<GatewayState>>,
    req: Request,
) -> Response {
    let q = parse_query_map(req.uri());
    let limit = q
        .get("limit")
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(20)
        .clamp(1, 100);
    let root = evidence_root(&state.config.inspection_dir);

    let res = tokio::task::spawn_blocking(move || {
        let req_dir = root.join("requests");
        let mut evidence = Vec::new();
        let mut integrity_failures = 0usize;
        if let Ok(entries) = fs::read_dir(&req_dir) {
            let mut dirs: Vec<(std::time::SystemTime, String, PathBuf)> = entries
                .flatten()
                .filter_map(|e| {
                    let name = e.file_name().into_string().ok()?;
                    if !is_safe_id(&name) {
                        return None;
                    }
                    let meta = fs::symlink_metadata(e.path()).ok()?;
                    if meta.file_type().is_symlink() || !meta.file_type().is_dir() {
                        return None;
                    }
                    let mtime = meta.modified().unwrap_or(std::time::UNIX_EPOCH);
                    Some((mtime, name, e.path()))
                })
                .collect();
            dirs.sort_by(|a, b| b.0.cmp(&a.0));
            for (_, ev_id, _) in dirs {
                if evidence.len() >= limit {
                    break;
                }
                match load_evidence_manifest_and_reviews(&root, &ev_id) {
                    Ok((_, manifest, reviews)) => {
                        evidence.push(build_evidence_summary(&ev_id, &manifest, &reviews));
                    }
                    Err(_) => {
                        integrity_failures += 1;
                    }
                }
            }
        }
        (evidence, integrity_failures)
    })
    .await;

    match res {
        Ok((evidence, integrity_failures)) => json_response(
            StatusCode::OK,
            json!({
                "schema_version": "lingtu.inspection.evidence.list.v1",
                "ok": true,
                "count": evidence.len(),
                "limit": limit,
                "integrity_failures": integrity_failures,
                "evidence": evidence,
                "ts": unix_now_s(),
            }),
        ),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "inspection_evidence_error",
            format!("inspection evidence list failed: {err}"),
        ),
    }
}

pub async fn get_inspection_evidence_detail(
    State(state): State<Arc<GatewayState>>,
    AxumPath(evidence_id): AxumPath<String>,
) -> Response {
    if !is_safe_id(&evidence_id) {
        return error_response(
            StatusCode::NOT_FOUND,
            "inspection_evidence_not_found",
            "inspection evidence was not found",
        );
    }
    let root = evidence_root(&state.config.inspection_dir);
    match run_blocking_result(
        "inspection_evidence_error",
        "inspection evidence lookup",
        move || {
            let (_dir, manifest, reviews) = load_evidence_manifest_and_reviews(&root, &evidence_id)?;
            Ok(build_evidence_summary(&evidence_id, &manifest, &reviews))
        },
    )
    .await
    {
        Ok(evidence) => json_response(
            StatusCode::OK,
            json!({
                "schema_version": "lingtu.inspection.evidence.detail.v1",
                "ok": true,
                "evidence": evidence,
                "ts": unix_now_s(),
            }),
        ),
        Err(resp) => resp,
    }
}

async fn serve_evidence_artifact(
    state: &GatewayState,
    evidence_id: String,
    kind: String,
    sensor_id: Option<String>,
    err_code: &'static str,
    label: &str,
) -> Response {
    if !is_safe_id(&evidence_id) {
        return error_response(
            StatusCode::NOT_FOUND,
            "inspection_evidence_not_found",
            "inspection evidence was not found",
        );
    }
    let root = evidence_root(&state.config.inspection_dir);
    let (bytes, ct) = match run_blocking_result(err_code, label, move || {
        let (dir, manifest, _reviews) = load_evidence_manifest_and_reviews(&root, &evidence_id)?;
        read_manifest_evidence_artifact(&dir, &manifest, &kind, sensor_id.as_deref())
    })
    .await
    {
        Ok(v) => v,
        Err(resp) => return resp,
    };
    let mut resp = Response::new(Body::from(bytes));
    *resp.status_mut() = StatusCode::OK;
    let content_type = HeaderValue::from_str(&ct)
        .unwrap_or_else(|_| HeaderValue::from_static("application/octet-stream"));
    resp.headers_mut().insert(header::CONTENT_TYPE, content_type);
    resp.headers_mut()
        .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    resp
}

pub async fn get_inspection_evidence_artifact(
    State(state): State<Arc<GatewayState>>,
    AxumPath((evidence_id, kind)): AxumPath<(String, String)>,
) -> Response {
    serve_evidence_artifact(
        &state,
        evidence_id,
        kind,
        None,
        "inspection_artifact_error",
        "evidence artifact lookup",
    )
    .await
}

pub async fn get_inspection_evidence_measurement(
    State(state): State<Arc<GatewayState>>,
    AxumPath((evidence_id, sensor_id)): AxumPath<(String, String)>,
) -> Response {
    serve_evidence_artifact(
        &state,
        evidence_id,
        "measurement".to_owned(),
        Some(sensor_id),
        "inspection_measurement_error",
        "evidence measurement lookup",
    )
    .await
}

#[derive(Debug, Deserialize)]
pub struct EvidenceReviewRequest {
    pub verdict: String,
    #[serde(default)]
    pub note: String,
}

pub async fn post_inspection_evidence_review(
    State(state): State<Arc<GatewayState>>,
    AxumPath(evidence_id): AxumPath<String>,
    JsonBody(req): JsonBody<EvidenceReviewRequest>,
) -> Response {
    if !is_safe_id(&evidence_id) {
        return error_response(
            StatusCode::NOT_FOUND,
            "inspection_evidence_not_found",
            "inspection evidence was not found",
        );
    }
    let verdict = req.verdict.trim().to_ascii_lowercase();
    if !is_valid_review_verdict(&verdict) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_review_verdict",
            "Review verdict must be normal, anomaly, or inconclusive",
        );
    }
    if req.note.chars().count() > 2000 {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_review_note",
            "Review note must be at most 2000 characters",
        );
    }
    let root = evidence_root(&state.config.inspection_dir);
    let eid = evidence_id.clone();
    let note = req.note;
    let (evidence, review) = match run_blocking_result(
        "inspection_review_error",
        "evidence review",
        move || {
            let (dir, manifest, mut reviews) = load_evidence_manifest_and_reviews(&root, &eid)?;
            let duplicate = reviews.last().is_some_and(|last| {
                last.get("verdict").and_then(Value::as_str) == Some(verdict.as_str())
                    && last.get("note").and_then(Value::as_str) == Some(note.as_str())
            });
            if !duplicate {
                let reviewed_at = chrono::Utc::now()
                    .to_rfc3339_opts(chrono::SecondsFormat::Secs, true);
                reviews.push(json!({
                    "verdict": verdict,
                    "note": note,
                    "reviewed_at": reviewed_at,
                }));
                let raw = serde_json::to_vec_pretty(&reviews).unwrap_or_default();
                let tmp = dir.join(format!(".reviews-{}", uuid::Uuid::new_v4().simple()));
                fs::write(&tmp, &raw).map_err(|e| {
                    (
                        StatusCode::INTERNAL_SERVER_ERROR,
                        "inspection_review_save_failed",
                        format!("Failed to write temp review history: {e}"),
                    )
                })?;
                atomic_publish_file(&tmp, &dir.join("reviews.json")).map_err(|e| {
                    let _ = fs::remove_file(&tmp);
                    (
                        StatusCode::INTERNAL_SERVER_ERROR,
                        "inspection_review_save_failed",
                        format!("Failed to persist review history: {e}"),
                    )
                })?;
            }
            let latest = reviews.last().cloned().unwrap_or(Value::Null);
            let summary = build_evidence_summary(&eid, &manifest, &reviews);
            Ok((summary, latest))
        },
    )
    .await
    {
        Ok(v) => v,
        Err(resp) => return resp,
    };
    json_response(
        StatusCode::OK,
        json!({
            "schema_version": "lingtu.inspection.evidence.detail.v1",
            "ok": true,
            "evidence_id": evidence_id,
            "evidence": evidence,
            "review": review,
            "ts": unix_now_s(),
        }),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::GatewayConfig;
    use crate::zenoh_bridge::{apply_inspection_task_event, OfflineMockBackend};
    use http_body_util::BodyExt as _;

    async fn body_json(resp: Response) -> (StatusCode, Value) {
        let st = resp.status();
        let bytes = resp.into_body().collect().await.unwrap().to_bytes();
        (st, serde_json::from_slice(&bytes).unwrap())
    }

    // Native InspectionTaskEvent updates must persist to tasks/<task_id>.json with
    // (boot_id, event_sequence) dedup, surface evidence in reports, keep finished tasks
    // terminal after newer tasks arrive, and schedules must report scheduler_running=false.
    #[tokio::test]
    async fn inspection_events_persist_dedup_report_and_schedules() {
        let root = std::env::temp_dir().join(format!("lt_insp_evt_{}", uuid::Uuid::new_v4().simple()));
        let mut cfg = GatewayConfig::default();
        cfg.no_zenoh = true;
        cfg.maps_dir = root.join("maps");
        cfg.inspection_dir = root.join("inspection");
        fs::create_dir_all(cfg.maps_dir.join("site_a")).unwrap();
        fs::write(cfg.maps_dir.join("site_a/map.pcd"), b"PCD").unwrap();
        fs::write(cfg.maps_dir.join("active_map.txt"), "site_a\n").unwrap();

        let ev_dir = cfg.inspection_dir.join("evidence/requests/ev-cap-1");
        fs::create_dir_all(&ev_dir).unwrap();
        fs::write(
            ev_dir.join("manifest.json"),
            serde_json::to_vec(&json!({
                "request": {"task_id": "task-1", "point_id": "p1"},
                "analysis": {"status": "ok"},
                "persistence": {"artifacts": [{"kind": "rgb", "media_type": "image/jpeg", "bytes": 4}]}
            }))
            .unwrap(),
        )
        .unwrap();

        let state = GatewayState::new(cfg, OfflineMockBackend::new());

        let route_req: InspectionRouteInput = serde_json::from_value(json!({
            "id": "r1",
            "map_id": "site_a",
            "points": [{"id": "p1", "x": 1.0, "y": 2.0, "z": 0.0, "action": "photo"}]
        }))
        .unwrap();
        let (st, _) = body_json(post_inspection_route(State(Arc::clone(&state)), JsonBody(route_req)).await).await;
        assert_eq!(st, StatusCode::OK);

        let start_req: InspectionTaskStartInput = serde_json::from_value(json!({
            "route_id": "r1",
            "map_id": "site_a",
            "task_id": "task-1"
        }))
        .unwrap();
        let (st, _) = body_json(
            post_inspection_task(State(Arc::clone(&state)), HeaderMap::new(), JsonBody(start_req)).await,
        )
        .await;
        assert_eq!(st, StatusCode::ACCEPTED);

        let mk_evt = |seq: u64, kind: i32, st_code: i32, ev_id: &str, reason: &str| {
            msg::InspectionTaskEvent {
                boot_id: "boot-a".to_owned(),
                event_sequence: seq,
                kind,
                task_id: "task-1".to_owned(),
                request_id: "req-1".to_owned(),
                state: st_code,
                map_id: "site_a".to_owned(),
                map_content_epoch: 1,
                route_id: "r1".to_owned(),
                route_revision: 1,
                point_index: 1,
                point_count: 1,
                loop_index: 0,
                retry_count: 0,
                action: "photo".to_owned(),
                action_request_id: "act-1".to_owned(),
                evidence_id: ev_id.to_owned(),
                reason: reason.to_owned(),
                ..Default::default()
            }
        };

        let ev_nav = mk_evt(1, enums::InspectionTaskEventKind::STATE_CHANGED, RunState::Navigating as i32, "", "moving");
        let ev_cap = mk_evt(2, enums::InspectionTaskEventKind::EVIDENCE_RECORDED, RunState::ActionPending as i32, "ev-cap-1", "captured");
        let ev_done = mk_evt(3, enums::InspectionTaskEventKind::STATE_CHANGED, RunState::Succeeded as i32, "", "route_complete");

        assert!(apply_inspection_task_event(&state, &ev_nav));
        assert!(apply_inspection_task_event(&state, &ev_cap));
        // Duplicate (boot_id, event_sequence) must be deduplicated without inflating timeline.
        assert!(!apply_inspection_task_event(&state, &ev_cap));
        assert!(apply_inspection_task_event(&state, &ev_done));

        // Simulate a newer task overwriting live telemetry; task-1 must stay terminal.
        {
            let mut tel = state.telemetry.write();
            tel.inspection.task_id = "task-2".to_owned();
            tel.inspection.state = RunState::Validating as i32;
        }

        let (st, task_json) = body_json(
            get_inspection_task(State(Arc::clone(&state)), AxumPath("task-1".to_owned())).await,
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert_eq!(task_json["current_state"], "SUCCEEDED");
        assert_eq!(task_json["terminal"], true);
        assert_eq!(task_json["execution_confirmed"], true);

        let (st, active_list) = body_json(
            get_inspection_tasks(
                State(Arc::clone(&state)),
                Request::builder().uri("/api/v1/inspection/tasks").body(Body::empty()).unwrap(),
            )
            .await,
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert_eq!(active_list["count"], 0, "finished task must not appear as active");

        let (st, report) = body_json(
            get_inspection_task_report(State(Arc::clone(&state)), AxumPath("task-1".to_owned())).await,
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert_eq!(report["state"], "succeeded");
        assert_eq!(report["summary"]["evidence_count"], 1);
        assert_eq!(report["timeline"].as_array().unwrap().len(), 4);
        assert_eq!(report["evidence"]["ev-cap-1"]["evidence_id"], "ev-cap-1");
        assert_eq!(report["evidence"]["ev-cap-1"]["analysis"]["status"], "ok");

        let (st, sched) = body_json(
            get_inspection_schedules(
                State(Arc::clone(&state)),
                Request::builder().uri("/api/v1/inspection/schedules").body(Body::empty()).unwrap(),
            )
            .await,
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert_eq!(sched["scheduler_running"], false);

        let _ = fs::remove_dir_all(&root);
    }
}
