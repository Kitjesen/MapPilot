//! Map catalog, save/load/rename/delete, POI CRUD, and map-cloud endpoints.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, UNIX_EPOCH};

use axum::body::Body;
use axum::extract::{Path as AxumPath, Request, State};
use axum::response::Response;
use http::{header, HeaderName, HeaderValue, StatusCode};
use lingtu_map_core_rs::common::{LtMapBounds, LtMapPointXyz};
use lingtu_map_core_rs::pcd::{
    filter_pcd_points, load_pcd_sampled_file, write_binary_xyz_pcd_file, LtMapPcdFilterOptions,
};
use lingtu_nav_client::client::make_request_id;
use lingtu_pointcloud_codec::codec::{encode_v2_into, plan_v2_encode};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use crate::http_util::{
    error_response, is_safe_id, iso_now_utc, json_response, parse_query_map, unix_now_s, JsonBody,
    OptionalJsonBody,
};
use crate::mode_controller::is_safe_map_name;
use crate::state::{GatewayState, MapActivationOp, RuntimeBackend, DEFAULT_FRESHNESS_SECS};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PoiEntry {
    pub id: String,
    pub name: String,
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: f64,
    #[serde(default)]
    pub yaw: f64,
    #[serde(default)]
    pub label: String,
    #[serde(default)]
    pub notes: String,
}

#[derive(Debug, Default, Deserialize)]
pub struct SaveMapRequest {
    #[serde(default, alias = "map_name", alias = "map_id")]
    pub name: String,
    #[serde(default)]
    pub notes: Option<String>,
    #[serde(default)]
    pub auto_process: Option<bool>,
    #[serde(default)]
    pub request_id: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct LoadMapRequest {
    #[serde(default, alias = "map_name", alias = "map_id")]
    pub name: String,
    #[serde(default)]
    pub relocalize: Option<bool>,
}

#[derive(Debug, Default, Deserialize)]
pub struct RenameMapRequest {
    #[serde(default, alias = "name", alias = "old_name")]
    pub from: Option<String>,
    #[serde(default, alias = "to", alias = "target_name")]
    pub new_name: String,
}

#[derive(Debug, Deserialize)]
pub struct CreatePoiRequest {
    #[serde(default)]
    pub id: Option<String>,
    pub name: String,
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: f64,
    #[serde(default)]
    pub yaw: f64,
    #[serde(default)]
    pub label: Option<String>,
    #[serde(default)]
    pub notes: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct DeletePoiRequest {
    #[serde(default)]
    pub id: Option<String>,
    #[serde(default)]
    pub name: Option<String>,
}

fn read_active_map_file(maps_dir: &Path) -> Option<String> {
    let raw = fs::read_to_string(maps_dir.join("active_map.txt")).ok()?;
    let trimmed = raw.trim();
    if trimmed.is_empty() || !is_safe_map_name(trimmed) {
        None
    } else {
        Some(trimmed.to_owned())
    }
}

fn write_active_map_file(maps_dir: &Path, name: Option<&str>) -> std::io::Result<()> {
    fs::create_dir_all(maps_dir)?;
    let path = maps_dir.join("active_map.txt");
    match name {
        Some(n) if !n.is_empty() => fs::write(path, format!("{n}\n")),
        _ => {
            if path.exists() {
                fs::remove_file(path)
            } else {
                Ok(())
            }
        }
    }
}

fn scan_map_entry(dir: &Path, name: &str, active: Option<&str>) -> Value {
    let meta_path = dir.join("metadata.json");
    let meta: Value = fs::read_to_string(&meta_path)
        .ok()
        .and_then(|s| serde_json::from_str(&s).ok())
        .unwrap_or_else(|| json!({}));

    let pcd_path = dir.join("map.pcd");
    let (has_pcd, pcd_bytes, updated_at) = match fs::metadata(&pcd_path) {
        Ok(m) => {
            let ts = m
                .modified()
                .ok()
                .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
                .map(|d| d.as_secs_f64());
            (true, m.len(), ts)
        }
        Err(_) => (false, 0, None),
    };
    let pois = load_pois_for_dir(dir);
    let created_at = meta
        .get("created_at")
        .and_then(Value::as_str)
        .map(str::to_owned);
    let point_count = meta.get("point_count").and_then(Value::as_u64);

    json!({
        "name": name,
        "map_id": name,
        "active": active == Some(name),
        "has_pcd": has_pcd,
        "has_occupancy": dir.join("occupancy.npz").is_file() || dir.join("occupancy.pgm").is_file(),
        "has_octomap": dir.join("octomap.ot").is_file(),
        "pcd_bytes": pcd_bytes,
        "point_count": point_count,
        "poi_count": pois.len(),
        "created_at": created_at,
        "updated_at": updated_at,
        "metadata": meta,
    })
}

fn list_maps_fs(maps_dir: &Path) -> (Vec<Value>, Option<String>) {
    let active = read_active_map_file(maps_dir);
    let mut names = Vec::new();
    if let Ok(entries) = fs::read_dir(maps_dir) {
        for entry in entries.flatten() {
            let path = entry.path();
            if !path.is_dir() {
                continue;
            }
            let Some(name) = path.file_name().and_then(|n| n.to_str()) else {
                continue;
            };
            if name.starts_with('.') || !is_safe_map_name(name) {
                continue;
            }
            names.push(name.to_owned());
        }
    }
    names.sort();
    let maps = names
        .iter()
        .map(|name| scan_map_entry(&maps_dir.join(name), name, active.as_deref()))
        .collect();
    (maps, active)
}

fn load_pois_for_dir(dir: &Path) -> Vec<PoiEntry> {
    let json_path = dir.join("pois.json");
    if let Ok(raw) = fs::read_to_string(&json_path) {
        if let Ok(list) = serde_json::from_str::<Vec<PoiEntry>>(&raw) {
            return list;
        }
    }
    // Fallback for legacy TSV POI files (`name\tx\ty\tz\tyaw`).
    let tsv_path = dir.join("pois.tsv");
    let Ok(raw) = fs::read_to_string(&tsv_path) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for (idx, line) in raw.lines().enumerate() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let cols: Vec<&str> = trimmed.split('\t').collect();
        if cols.len() < 3 {
            continue;
        }
        let Ok(x) = cols[1].parse::<f64>() else {
            continue;
        };
        let Ok(y) = cols[2].parse::<f64>() else {
            continue;
        };
        let z = cols.get(3).and_then(|s| s.parse().ok()).unwrap_or(0.0);
        let yaw = cols.get(4).and_then(|s| s.parse().ok()).unwrap_or(0.0);
        out.push(PoiEntry {
            id: format!("poi-{}", idx + 1),
            name: cols[0].to_owned(),
            x,
            y,
            z,
            yaw,
            label: String::new(),
            notes: String::new(),
        });
    }
    out
}

fn save_pois_for_dir(dir: &Path, pois: &[PoiEntry]) -> std::io::Result<()> {
    fs::create_dir_all(dir)?;
    let raw = serde_json::to_vec_pretty(pois).map_err(std::io::Error::other)?;
    fs::write(dir.join("pois.json"), raw)
}

fn map_dir_checked(state: &GatewayState, name: &str) -> Result<PathBuf, Response> {
    if !is_safe_map_name(name) || name == "operations" {
        return Err(error_response(
            StatusCode::BAD_REQUEST,
            "invalid_map_name",
            "Invalid map name",
        ));
    }
    Ok(state.config.maps_dir.join(name))
}

pub async fn get_maps(State(state): State<Arc<GatewayState>>) -> Response {
    if state.backend.is_live_zenoh() {
        let backend = Arc::clone(&state.backend);
        if let Ok(Ok(Some(reply))) = tokio::task::spawn_blocking(move || {
            backend.mapd_query(json!({"action": "list_maps"}))
        })
        .await
        {
            if reply.get("maps").is_some() {
                return json_response(StatusCode::OK, reply);
            }
        }
    }

    let (maps, active) = list_maps_fs(&state.config.maps_dir);
    let count = maps.len();
    json_response(
        StatusCode::OK,
        json!({
            "maps": maps,
            "active_map": active,
            "count": count,
        }),
    )
}

pub async fn get_active_map(State(state): State<Arc<GatewayState>>) -> Response {
    if state.backend.is_live_zenoh() {
        let backend = Arc::clone(&state.backend);
        if let Ok(Ok(Some(reply))) = tokio::task::spawn_blocking(move || {
            backend.mapd_query(json!({"action": "get_active_map"}))
        })
        .await
        {
            return json_response(StatusCode::OK, reply);
        }
    }

    let active = state
        .telemetry
        .read()
        .map_runtime
        .active_map_id
        .clone()
        .or_else(|| read_active_map_file(&state.config.maps_dir));
    let entry = active.as_deref().and_then(|name| {
        let dir = state.config.maps_dir.join(name);
        dir.is_dir().then(|| scan_map_entry(&dir, name, Some(name)))
    });
    json_response(
        StatusCode::OK,
        json!({
            "active_map": active,
            "present": active.is_some(),
            "map": entry,
        }),
    )
}

const EXTERNAL_STATUS_SCALAR_FIELDS: &[&str] = &[
    "request_id",
    "map_id",
    "name",
    "state",
    "phase",
    "progress",
    "source_saved",
    "reason",
    "created_at",
    "updated_at",
    "completed_at",
    "started_at",
    "finished_at",
    "created_at_ns",
    "updated_at_ns",
    "completed_at_ns",
    "started_at_ns",
    "finished_at_ns",
    "ts",
    "cancel_requested",
    "recovered",
    "replayed",
    "attempt",
];

fn map_public_reason_code(raw: &str) -> Option<String> {
    let trimmed = raw.trim().to_ascii_lowercase();
    if trimmed.is_empty() {
        return None;
    }
    let mapped = match trimmed.as_str() {
        "invalid_job_id" => "invalid_operation_id",
        "job_not_found" => "operation_not_found",
        "save_job_in_progress" | "save_job_timeout" => "map_save_in_progress",
        other => other,
    };
    Some(mapped.to_owned())
}

fn public_operation_message(
    reason_code: Option<&str>,
    state: Option<&str>,
    accepted: Option<bool>,
    success: Option<bool>,
) -> &'static str {
    if let Some(code) = reason_code {
        match code {
            "artifact_failed" => return "Map artifact generation failed.",
            "cancelled" | "canceled" => return "Map save was cancelled.",
            "invalid_operation_id" | "invalid_job_id" => return "Invalid map-save operation ID.",
            "invalid_map_name" => return "Invalid map name.",
            "operation_not_found" | "job_not_found" => return "Map-save operation was not found.",
            "map_save_failed" => return "Map save failed.",
            "map_save_unsupported" => {
                return "Map save is not supported by the active SLAM backend."
            }
            "map_service_unavailable" => return "Native mapd is unavailable.",
            "map_save_in_progress" | "save_job_in_progress" => return "Map save is in progress.",
            "save_job_timeout" => return "Map save is still in progress.",
            "saved_source_missing" => {
                return "The saved point cloud is unavailable; save the map again."
            }
            "snapshot_timeout" => return "Map save timed out waiting for snapshot.",
            "snapshot_dispatch_failed" => return "Map save failed.",
            _ => {}
        }
    }
    match state.unwrap_or("").trim().to_ascii_uppercase().as_str() {
        "CAPTURED" => "Point cloud saved; waiting for processing.",
        "WAITING_SNAPSHOT" | "QUEUED" | "RUNNING" => "Map save is in progress.",
        "SUCCEEDED" => "Map save completed.",
        "CANCELLED" | "CANCELED" => "Map save was cancelled.",
        "FAILED" | "ERROR" | "REJECTED" => "Map save failed.",
        _ if accepted == Some(true) => "Map save is in progress.",
        _ if success == Some(true) => "Map save completed.",
        _ if success == Some(false) => "Map save failed.",
        _ => "Map save status updated.",
    }
}

fn is_safe_reason_ident(s: &str) -> bool {
    let bytes = s.as_bytes();
    !bytes.is_empty()
        && bytes.len() <= 64
        && bytes[0].is_ascii_lowercase()
        && bytes
            .iter()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || *b == b'_')
}

fn project_map_processing(source_report: Option<&Value>) -> Option<Value> {
    let obj = source_report?.as_object()?;
    let mut out = serde_json::Map::new();
    for (public_key, native_key) in [("optimization", "optimization"), ("cleanup", "dynamic_filter")] {
        let Some(report) = obj.get(native_key).and_then(Value::as_object) else {
            continue;
        };
        let mut step = serde_json::Map::new();
        for key in ["performed", "success"] {
            if let Some(b) = report.get(key).and_then(Value::as_bool) {
                step.insert(key.to_owned(), Value::Bool(b));
            }
        }
        if let Some(reason) = report
            .get("reason_code")
            .or_else(|| report.get("code"))
            .and_then(Value::as_str)
            .filter(|s| is_safe_reason_ident(s))
        {
            step.insert("reason_code".to_owned(), Value::String(reason.to_owned()));
        }
        if !step.is_empty() {
            out.insert(public_key.to_owned(), Value::Object(step));
        }
    }
    (!out.is_empty()).then_some(Value::Object(out))
}

fn sanitize_external_operation_status(raw: &Value) -> Option<Value> {
    let src = raw.as_object()?;
    let mut out = serde_json::Map::new();
    if let Some(op_id) = src
        .get("operation_id")
        .or_else(|| src.get("job_id"))
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
    {
        out.insert("operation_id".to_owned(), Value::String(op_id.to_owned()));
    }
    if let Some(src_op_id) = src
        .get("source_job_id")
        .or_else(|| src.get("source_operation_id"))
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
    {
        out.insert(
            "source_operation_id".to_owned(),
            Value::String(src_op_id.to_owned()),
        );
    }
    for key in EXTERNAL_STATUS_SCALAR_FIELDS {
        let Some(v) = src.get(*key) else {
            continue;
        };
        if v.is_null() || v.is_boolean() || v.is_number() || v.is_string() {
            out.insert((*key).to_owned(), v.clone());
        }
    }
    let reason_code = src
        .get("reason_code")
        .and_then(Value::as_str)
        .and_then(map_public_reason_code);
    if let Some(ref code) = reason_code {
        out.insert("reason_code".to_owned(), Value::String(code.clone()));
    }
    let state_str = src.get("state").and_then(Value::as_str);
    let msg = public_operation_message(reason_code.as_deref(), state_str, None, None);
    out.insert("message".to_owned(), Value::String(msg.to_owned()));
    if let Some(processing) = project_map_processing(src.get("source_report")) {
        out.insert("processing".to_owned(), processing);
    }
    Some(Value::Object(out))
}

fn normalize_mapd_operation_reply(
    reply: &Value,
    fallback_op_id: Option<&str>,
    fallback_name: Option<&str>,
    fallback_request_id: Option<&str>,
    ok: bool,
    success: Value,
    accepted: Option<bool>,
) -> Value {
    let op_src = reply
        .get("operation")
        .filter(|v| v.is_object())
        .or_else(|| reply.get("job").filter(|v| v.is_object()))
        .or_else(|| reply.get("status").filter(|v| v.is_object()));
    let operation = op_src.and_then(sanitize_external_operation_status);

    let resolved_op_id = reply
        .get("operation_id")
        .and_then(Value::as_str)
        .or_else(|| reply.get("job_id").and_then(Value::as_str))
        .or_else(|| {
            operation
                .as_ref()
                .and_then(|o| o.get("operation_id"))
                .and_then(Value::as_str)
        })
        .or(fallback_op_id)
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned);
    let resolved_name = fallback_name
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .or_else(|| {
            reply
                .get("name")
                .or_else(|| reply.get("map_id"))
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
        })
        .or_else(|| {
            operation
                .as_ref()
                .and_then(|o| o.get("name").or_else(|| o.get("map_id")))
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
        })
        .map(str::to_owned);
    let reason_code = reply
        .get("reason_code")
        .and_then(Value::as_str)
        .and_then(map_public_reason_code)
        .or_else(|| {
            operation
                .as_ref()
                .and_then(|o| o.get("reason_code"))
                .and_then(Value::as_str)
                .map(str::to_owned)
        });
    let state_str = operation
        .as_ref()
        .and_then(|o| o.get("state"))
        .and_then(Value::as_str)
        .or_else(|| reply.get("state").and_then(Value::as_str));
    let message = public_operation_message(
        reason_code.as_deref(),
        state_str,
        accepted,
        success.as_bool(),
    );

    let mut out = serde_json::Map::new();
    out.insert("schema_version".to_owned(), json!(1));
    out.insert("ok".to_owned(), Value::Bool(ok));
    out.insert("success".to_owned(), success);
    out.insert("ts".to_owned(), json!(unix_now_s()));
    if let Some(acc) = accepted {
        out.insert("accepted".to_owned(), Value::Bool(acc));
    }
    let resolved_req_id = reply
        .get("request_id")
        .and_then(Value::as_str)
        .or_else(|| {
            operation
                .as_ref()
                .and_then(|o| o.get("request_id"))
                .and_then(Value::as_str)
        })
        .or(fallback_request_id)
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned);
    if let Some(op_id) = resolved_op_id {
        out.insert("operation_id".to_owned(), Value::String(op_id));
    }
    if let Some(req_id) = resolved_req_id {
        out.insert("request_id".to_owned(), Value::String(req_id));
    }
    if let Some(name) = resolved_name {
        out.insert("name".to_owned(), Value::String(name.clone()));
        out.insert("map_id".to_owned(), Value::String(name));
    }
    if let Some(code) = reason_code {
        out.insert("reason_code".to_owned(), Value::String(code));
    }
    out.insert("message".to_owned(), Value::String(message.to_owned()));
    if let Some(op) = operation {
        out.insert("operation".to_owned(), op);
    }
    if let Some(action) = reply.get("action").and_then(Value::as_str) {
        out.insert("action".to_owned(), Value::String(action.to_owned()));
    }
    if let Some(replayed) = reply.get("replayed").and_then(Value::as_bool) {
        out.insert("replayed".to_owned(), Value::Bool(replayed));
    }
    Value::Object(out)
}

pub async fn post_save_map(
    State(state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<SaveMapRequest>,
) -> Response {
    let generated_name;
    let name = if req.name.trim().is_empty() {
        generated_name = format!("map_{}", (unix_now_s() * 1000.0) as u64);
        generated_name.as_str()
    } else {
        req.name.trim()
    };
    let dir = match map_dir_checked(&state, name) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    let req_id = req
        .request_id
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned)
        .unwrap_or_else(|| make_request_id("gw-save"));

    if state.backend.is_live_zenoh() {
        let backend = Arc::clone(&state.backend);
        let name_owned = name.to_owned();
        let req_id_cmd = req_id.clone();
        let auto_process = req.auto_process.unwrap_or(true);
        let notes = req.notes.clone().unwrap_or_default();
        let mut cmd = json!({
            "action": "save_map",
            "request_id": req_id_cmd,
            "map_id": name_owned,
            "name": name_owned,
            "auto_process": auto_process,
        });
        if !notes.is_empty() {
            cmd["notes"] = Value::String(notes);
        }
        let res = tokio::task::spawn_blocking(move || backend.mapd_query(cmd)).await;
        return match res {
            Ok(Ok(Some(reply))) => {
                let status_val = reply.get("status");
                let op_id = reply
                    .get("operation_id")
                    .or_else(|| reply.get("job_id"))
                    .or_else(|| {
                        status_val
                            .and_then(|s| s.get("operation_id").or_else(|| s.get("job_id")))
                    })
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .trim()
                    .to_owned();
                let job_state = status_val
                    .and_then(|s| s.get("state"))
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .trim()
                    .to_ascii_uppercase();
                let accepted = reply.get("accepted").and_then(Value::as_bool).unwrap_or(false);
                let ok = reply.get("success").and_then(Value::as_bool).unwrap_or(false);
                let op_fallback = (!op_id.is_empty()).then_some(op_id.as_str());
                if accepted && !op_id.is_empty() && job_state != "SUCCEEDED" {
                    let payload = normalize_mapd_operation_reply(
                        &reply,
                        op_fallback,
                        Some(name),
                        Some(&req_id),
                        true,
                        Value::Null,
                        Some(true),
                    );
                    json_response(StatusCode::ACCEPTED, payload)
                } else if ok {
                    state.emit_event("maps_changed", json!({"action": "save", "name": name}));
                    let payload = normalize_mapd_operation_reply(
                        &reply,
                        op_fallback,
                        Some(name),
                        Some(&req_id),
                        true,
                        Value::Bool(true),
                        Some(true),
                    );
                    json_response(StatusCode::OK, payload)
                } else {
                    let msg_lower = reply
                        .get("message")
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .to_ascii_lowercase();
                    let code_lower = reply
                        .get("reason_code")
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .to_ascii_lowercase();
                    let st = if msg_lower.contains("invalid") || code_lower.contains("invalid") {
                        StatusCode::BAD_REQUEST
                    } else {
                        StatusCode::CONFLICT
                    };
                    let payload = normalize_mapd_operation_reply(
                        &reply,
                        op_fallback,
                        Some(name),
                        Some(&req_id),
                        false,
                        Value::Bool(false),
                        Some(false),
                    );
                    json_response(st, payload)
                }
            }
            Ok(Ok(None)) => error_response(
                StatusCode::SERVICE_UNAVAILABLE,
                "mapd_unavailable",
                "mapd did not respond to save_map request",
            ),
            Ok(Err(err)) => {
                error_response(StatusCode::SERVICE_UNAVAILABLE, "mapd_query_failed", err)
            }
            Err(err) => error_response(
                StatusCode::INTERNAL_SERVER_ERROR,
                "mapd_query_error",
                format!("save_map query failed: {err}"),
            ),
        };
    }

    if let Err(err) = fs::create_dir_all(&dir) {
        return error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "map_save_failed",
            format!("failed to create map directory: {err}"),
        );
    }

    // Persist current cloud scene points as binary XYZ PCD via `lingtu_map_core_rs`.
    let points: Vec<LtMapPointXyz> = {
        let guard = state.cloud.lock();
        guard
            .scene_cache
            .points_slice()
            .iter()
            .map(|p| LtMapPointXyz {
                x: p[0],
                y: p[1],
                z: p[2],
            })
            .collect()
    };
    let point_count = points.len();
    if let Err(err) = write_binary_xyz_pcd_file(&dir.join("map.pcd"), &points) {
        return error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "map_save_failed",
            format!("failed to write map.pcd: {err}"),
        );
    }

    let meta = json!({
        "name": name,
        "map_id": name,
        "created_at": iso_now_utc(),
        "point_count": point_count,
        "notes": req.notes.unwrap_or_default(),
    });
    let _ = fs::write(
        dir.join("metadata.json"),
        serde_json::to_vec_pretty(&meta).unwrap_or_default(),
    );
    let _ = write_active_map_file(&state.config.maps_dir, Some(name));
    state.telemetry.write().map_runtime.active_map_id = Some(name.to_owned());

    let entry = scan_map_entry(&dir, name, Some(name));
    let op_id = make_request_id("mapop");
    let op_record = json!({
        "operation_id": op_id,
        "map_id": name,
        "name": name,
        "state": "SUCCEEDED",
        "phase": "completed",
        "progress": 1.0,
        "point_count": point_count,
        "created_at": iso_now_utc(),
        "updated_at": iso_now_utc(),
        "ts": unix_now_s(),
    });
    {
        let mut ops = state.map_operations.write();
        ops.push(op_record.clone());
        if ops.len() > 100 {
            let excess = ops.len() - 100;
            ops.drain(0..excess);
        }
    }
    state.emit_event("maps_changed", json!({"action": "save", "name": name}));
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "accepted": true,
            "success": true,
            "request_id": req_id,
            "name": name,
            "map_id": name,
            "operation_id": op_id,
            "operation": op_record,
            "point_count": point_count,
            "map": entry,
        }),
    )
}

pub async fn post_load_map(
    State(state): State<Arc<GatewayState>>,
    JsonBody(req): JsonBody<LoadMapRequest>,
) -> Response {
    let name = req.name.trim();
    let dir = match map_dir_checked(&state, name) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    if !dir.is_dir() {
        return error_response(
            StatusCode::NOT_FOUND,
            "map_not_found",
            format!("Map '{name}' not found"),
        );
    }

    let pcd_path = dir.join("map.pcd");
    let map_path = if pcd_path.is_file() {
        pcd_path.to_string_lossy().into_owned()
    } else {
        dir.to_string_lossy().into_owned()
    };

    let backend = Arc::clone(&state.backend);
    let name_owned = name.to_owned();
    let reloc = req.relocalize.unwrap_or(false);
    let cached_prev_active = state
        .telemetry
        .read()
        .map_runtime
        .active_map_id
        .clone()
        .or_else(|| read_active_map_file(&state.config.maps_dir));
    let res = tokio::task::spawn_blocking(move || {
        // Query mapd's authoritative active map before staging so a failed
        // relocalization restores the exact prior map instead of clearing it.
        let prev_active = if backend.is_live_zenoh() {
            match backend.mapd_query(json!({"action": "get_active_map"})) {
                Ok(Some(reply)) => reply
                    .get("active")
                    .and_then(|a| {
                        let present = a.get("present").and_then(Value::as_bool).unwrap_or(true);
                        if present {
                            a.get("map_id").and_then(Value::as_str).map(str::to_owned)
                        } else {
                            None
                        }
                    })
                    .or_else(|| {
                        reply
                            .get("active_map")
                            .and_then(Value::as_str)
                            .map(str::to_owned)
                    })
                    .filter(|s| !s.is_empty()),
                _ => cached_prev_active,
            }
        } else {
            cached_prev_active
        };

        let ack = backend
            .map_activation(MapActivationOp::Stage, &name_owned, "gateway load map")
            .map_err(|e| (e, prev_active.clone(), false))?;
        if !ack.accepted {
            return Err((
                format!("map activation rejected: {}", ack.reason),
                prev_active,
                false,
            ));
        }
        let already_staged = prev_active.as_deref() == Some(name_owned.as_str())
            || ack.reason.to_ascii_lowercase().contains("already_staged");
        let staged_changed = !already_staged;

        if reloc {
            let slam_err = match backend.send_slam_relocalization(
                "start-localization",
                &map_path,
                None,
                30.0,
            ) {
                Ok(s) if s.success => None,
                Ok(s) => Some(format!("slamd start-localization failed: {}", s.message)),
                Err(err) => Some(err),
            };
            if let Some(err) = slam_err {
                if !staged_changed {
                    return Err((err, prev_active, false));
                }
                let rb_res = match prev_active.as_deref().filter(|s| !s.is_empty()) {
                    Some(prev) => backend.map_activation(
                        MapActivationOp::Restore,
                        prev,
                        "rollback failed load_map localization",
                    ),
                    None => backend.map_activation(
                        MapActivationOp::Clear,
                        "",
                        "rollback failed load_map localization",
                    ),
                };
                return match rb_res {
                    Ok(rb_ack) if rb_ack.accepted => Err((err, prev_active, false)),
                    Ok(rb_ack) => Err((
                        format!("{err}; map rollback rejected: {}", rb_ack.reason),
                        None,
                        true,
                    )),
                    Err(rb_err) => Err((
                        format!("{err}; map rollback failed: {rb_err}"),
                        None,
                        true,
                    )),
                };
            }
        }
        Ok::<(), (String, Option<String>, bool)>(())
    })
    .await;

    match res {
        Ok(Ok(())) => {}
        Ok(Err((err, _prev, rollback_failed))) => {
            if rollback_failed {
                let mut tel = state.telemetry.write();
                tel.map_runtime.active_map_id = None;
                tel.localization.map_loaded = false;
                tel.localization.map_name = None;
            }
            return error_response(StatusCode::SERVICE_UNAVAILABLE, "map_load_failed", err);
        }
        Err(err) => {
            return error_response(
                StatusCode::INTERNAL_SERVER_ERROR,
                "map_load_error",
                format!("load_map task failed: {err}"),
            );
        }
    }

    let _ = write_active_map_file(&state.config.maps_dir, Some(name));
    {
        let mut tel = state.telemetry.write();
        tel.map_runtime.active_map_id = Some(name.to_owned());
        tel.localization.map_loaded = true;
        tel.localization.map_name = Some(name.to_owned());
    }
    state.emit_event("maps_changed", json!({"action": "load", "name": name}));
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "active_map": name,
            "map": scan_map_entry(&dir, name, Some(name)),
        }),
    )
}

pub async fn post_rename_map(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    JsonBody(req): JsonBody<RenameMapRequest>,
) -> Response {
    rename_map_inner(&state, name.trim(), req.new_name.trim()).await
}

pub async fn post_rename_map_legacy(
    State(state): State<Arc<GatewayState>>,
    JsonBody(req): JsonBody<RenameMapRequest>,
) -> Response {
    let old = req.from.as_deref().unwrap_or("").trim();
    rename_map_inner(&state, old, req.new_name.trim()).await
}

async fn rename_map_inner(state: &Arc<GatewayState>, old_name: &str, new_name: &str) -> Response {
    let old_dir = match map_dir_checked(state, old_name) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    let new_dir = match map_dir_checked(state, new_name) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    if !old_dir.is_dir() {
        return error_response(
            StatusCode::NOT_FOUND,
            "map_not_found",
            format!("Map '{old_name}' not found"),
        );
    }
    if new_dir.exists() {
        return error_response(
            StatusCode::CONFLICT,
            "map_exists",
            format!("Target map '{new_name}' already exists"),
        );
    }

    if state.backend.is_live_zenoh() {
        let backend = Arc::clone(&state.backend);
        let old_c = old_name.to_owned();
        let new_c = new_name.to_owned();
        let res = tokio::task::spawn_blocking(move || {
            backend.mapd_query(json!({
                "action": "rename_map",
                "map_id": old_c,
                "new_name": new_c,
            }))
        })
        .await;
        return match res {
            Ok(Ok(Some(reply))) => {
                let ok = reply
                    .get("success")
                    .or_else(|| reply.get("ok"))
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                if ok {
                    state.emit_event(
                        "maps_changed",
                        json!({"action": "rename", "from": old_name, "to": new_name}),
                    );
                    json_response(StatusCode::OK, reply)
                } else {
                    json_response(StatusCode::CONFLICT, reply)
                }
            }
            Ok(Ok(None)) => error_response(
                StatusCode::SERVICE_UNAVAILABLE,
                "mapd_unavailable",
                "mapd did not respond to rename_map request",
            ),
            Ok(Err(err)) => {
                error_response(StatusCode::SERVICE_UNAVAILABLE, "mapd_query_failed", err)
            }
            Err(err) => error_response(
                StatusCode::INTERNAL_SERVER_ERROR,
                "mapd_query_error",
                format!("rename_map query failed: {err}"),
            ),
        };
    }

    if let Err(err) = fs::rename(&old_dir, &new_dir) {
        return error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "rename_failed",
            format!("failed to rename map: {err}"),
        );
    }

    let active = read_active_map_file(&state.config.maps_dir);
    if active.as_deref() == Some(old_name) {
        let _ = write_active_map_file(&state.config.maps_dir, Some(new_name));
        state.telemetry.write().map_runtime.active_map_id = Some(new_name.to_owned());
    }
    state.emit_event(
        "maps_changed",
        json!({"action": "rename", "from": old_name, "to": new_name}),
    );
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "from": old_name,
            "name": new_name,
            "map": scan_map_entry(&new_dir, new_name, read_active_map_file(&state.config.maps_dir).as_deref()),
        }),
    )
}

pub async fn delete_map(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
) -> Response {
    let dir = match map_dir_checked(&state, name.trim()) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    if state.active_save_map_job_async().await.is_some() {
        return error_response(
            StatusCode::CONFLICT,
            "map_save_in_progress",
            "Cannot delete map while SaveMap is active",
        );
    }
    if !dir.is_dir() {
        return error_response(
            StatusCode::NOT_FOUND,
            "map_not_found",
            format!("Map '{}' not found", name.trim()),
        );
    }

    if state.backend.is_live_zenoh() {
        let backend = Arc::clone(&state.backend);
        let name_c = name.trim().to_owned();
        let res = tokio::task::spawn_blocking(move || {
            backend.mapd_query(json!({"action": "delete_map", "map_id": name_c}))
        })
        .await;
        return match res {
            Ok(Ok(Some(reply))) => {
                let ok = reply
                    .get("success")
                    .or_else(|| reply.get("ok"))
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                if ok {
                    state.emit_event("maps_changed", json!({"action": "delete", "name": name}));
                    json_response(StatusCode::OK, reply)
                } else {
                    json_response(StatusCode::CONFLICT, reply)
                }
            }
            Ok(Ok(None)) => error_response(
                StatusCode::SERVICE_UNAVAILABLE,
                "mapd_unavailable",
                "mapd did not respond to delete_map request",
            ),
            Ok(Err(err)) => {
                error_response(StatusCode::SERVICE_UNAVAILABLE, "mapd_query_failed", err)
            }
            Err(err) => error_response(
                StatusCode::INTERNAL_SERVER_ERROR,
                "mapd_query_error",
                format!("delete_map query failed: {err}"),
            ),
        };
    }

    if let Err(err) = fs::remove_dir_all(&dir) {
        return error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "delete_failed",
            format!("failed to delete map: {err}"),
        );
    }
    if read_active_map_file(&state.config.maps_dir).as_deref() == Some(name.trim()) {
        let _ = write_active_map_file(&state.config.maps_dir, None);
        state.telemetry.write().map_runtime.active_map_id = None;
    }
    state.emit_event("maps_changed", json!({"action": "delete", "name": name.trim()}));
    json_response(StatusCode::OK, json!({"ok": true, "deleted": name.trim()}))
}

pub async fn get_map_pois(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
) -> Response {
    let dir = match map_dir_checked(&state, name.trim()) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    if !dir.is_dir() {
        return error_response(
            StatusCode::NOT_FOUND,
            "map_not_found",
            format!("Map '{}' not found", name.trim()),
        );
    }
    let pois = load_pois_for_dir(&dir);
    json_response(
        StatusCode::OK,
        json!({
            "map_name": name.trim(),
            "pois": pois,
            "count": pois.len(),
        }),
    )
}

pub async fn post_map_poi(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    JsonBody(req): JsonBody<CreatePoiRequest>,
) -> Response {
    let dir = match map_dir_checked(&state, name.trim()) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    if !dir.is_dir() {
        return error_response(
            StatusCode::NOT_FOUND,
            "map_not_found",
            format!("Map '{}' not found", name.trim()),
        );
    }
    let poi_name = req.name.trim();
    if poi_name.is_empty() || !req.x.is_finite() || !req.y.is_finite() || !req.z.is_finite() || !req.yaw.is_finite() {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_poi",
            "POI name and finite coordinates are required",
        );
    }

    let mut pois = load_pois_for_dir(&dir);
    let entry = PoiEntry {
        id: req
            .id
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_else(|| uuid::Uuid::new_v4().to_string()),
        name: poi_name.to_owned(),
        x: req.x,
        y: req.y,
        z: req.z,
        yaw: req.yaw,
        label: req.label.unwrap_or_default(),
        notes: req.notes.unwrap_or_default(),
    };
    pois.retain(|p| p.id != entry.id && p.name != entry.name);
    pois.push(entry.clone());

    if let Err(err) = save_pois_for_dir(&dir, &pois) {
        return error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "poi_save_failed",
            format!("failed to save POI: {err}"),
        );
    }
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "poi": entry,
            "pois": pois,
        }),
    )
}

pub async fn delete_map_poi_query(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    req: Request,
) -> Response {
    let dir = match map_dir_checked(&state, name.trim()) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    if !dir.is_dir() {
        return error_response(
            StatusCode::NOT_FOUND,
            "map_not_found",
            format!("Map '{}' not found", name.trim()),
        );
    }
    let q = parse_query_map(req.uri());
    let mut target_id = q.get("id").cloned();
    let mut target_name = q.get("name").cloned();

    if target_id.is_none() && target_name.is_none() {
        if let Ok(OptionalJsonBody(body)) =
            <OptionalJsonBody<DeletePoiRequest> as axum::extract::FromRequest<Arc<GatewayState>>>::from_request(req, &state).await
        {
            target_id = body.id;
            target_name = body.name;
        }
    }

    if target_id.is_none() && target_name.is_none() {
        return error_response(
            StatusCode::BAD_REQUEST,
            "poi_selector_required",
            "Specify POI id or name to delete",
        );
    }

    let mut pois = load_pois_for_dir(&dir);
    let before = pois.len();
    pois.retain(|p| {
        let match_id = target_id.as_deref() == Some(p.id.as_str());
        let match_name = target_name.as_deref() == Some(p.name.as_str());
        !(match_id || match_name)
    });
    if pois.len() == before {
        return error_response(StatusCode::NOT_FOUND, "poi_not_found", "POI not found");
    }
    if let Err(err) = save_pois_for_dir(&dir, &pois) {
        return error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "poi_delete_failed",
            format!("failed to persist POIs: {err}"),
        );
    }
    json_response(StatusCode::OK, json!({"ok": true, "pois": pois}))
}

pub async fn delete_map_poi_by_id(
    State(state): State<Arc<GatewayState>>,
    AxumPath((name, poi_id)): AxumPath<(String, String)>,
) -> Response {
    let dir = match map_dir_checked(&state, name.trim()) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    if !dir.is_dir() {
        return error_response(
            StatusCode::NOT_FOUND,
            "map_not_found",
            format!("Map '{}' not found", name.trim()),
        );
    }
    let mut pois = load_pois_for_dir(&dir);
    let before = pois.len();
    pois.retain(|p| p.id != poi_id && p.name != poi_id);
    if pois.len() == before {
        return error_response(StatusCode::NOT_FOUND, "poi_not_found", "POI not found");
    }
    if let Err(err) = save_pois_for_dir(&dir, &pois) {
        return error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "poi_delete_failed",
            format!("failed to persist POIs: {err}"),
        );
    }
    json_response(StatusCode::OK, json!({"ok": true, "deleted": poi_id, "pois": pois}))
}

pub async fn get_locations(State(state): State<Arc<GatewayState>>) -> Response {
    let dir = active_locations_dir(&state);
    let pois = load_pois_for_dir(&dir);
    json_response(StatusCode::OK, json!({"locations": pois, "count": pois.len()}))
}

fn location_operation_response(
    action: &str,
    location: Option<&PoiEntry>,
    pois: &[PoiEntry],
    message: String,
) -> Value {
    json!({
        "schema_version": 1,
        "ok": true,
        "status": "saved",
        "action": action,
        "location": location,
        "locations": {
            "locations": pois,
            "count": pois.len(),
        },
        "message": message,
        "error": Value::Null,
        "ts": unix_now_s(),
    })
}

pub async fn post_location(
    State(state): State<Arc<GatewayState>>,
    JsonBody(req): JsonBody<CreatePoiRequest>,
) -> Response {
    if !req.x.is_finite() || !req.y.is_finite() || !req.z.is_finite() || !req.yaw.is_finite() {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_location",
            "Location coordinates must be finite",
        );
    }
    let dir = active_locations_dir(&state);
    let mut pois = load_pois_for_dir(&dir);
    let clean_name = req.name.trim().to_owned();
    let existed = pois.iter().any(|p| p.name == clean_name);
    let entry = PoiEntry {
        id: req.id.unwrap_or_else(|| uuid::Uuid::new_v4().to_string()),
        name: clean_name.clone(),
        x: req.x,
        y: req.y,
        z: req.z,
        yaw: req.yaw,
        label: req.label.unwrap_or_default(),
        notes: req.notes.unwrap_or_default(),
    };
    pois.retain(|p| p.name != entry.name);
    pois.push(entry.clone());
    if let Err(err) = save_pois_for_dir(&dir, &pois) {
        return error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "location_save_failed",
            format!("failed to save location: {err}"),
        );
    }
    let action = if existed { "update" } else { "create" };
    json_response(
        StatusCode::OK,
        location_operation_response(
            action,
            Some(&entry),
            &pois,
            format!("Saved location '{clean_name}'."),
        ),
    )
}

pub async fn put_location(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    OptionalJsonBody(body): OptionalJsonBody<Value>,
) -> Response {
    let clean_name = name.trim();
    if clean_name.is_empty() || clean_name.len() > 128 {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_location_name",
            "Location name must be non-empty",
        );
    }
    if let Some(body_name) = body.get("name").and_then(Value::as_str).map(str::trim) {
        if !body_name.is_empty() && body_name != clean_name {
            return error_response(
                StatusCode::BAD_REQUEST,
                "location_name_mismatch",
                "Request body name must match the URL location name",
            );
        }
    }

    let use_current_pose = body
        .get("use_current_pose")
        .and_then(Value::as_bool)
        .unwrap_or(false);

    let (x, y, z, yaw) = if use_current_pose {
        let odom = state.telemetry.read().odom.clone();
        let frame_ok = odom.frame_id.trim().trim_start_matches('/') == "map";
        let fresh_ok = odom.is_fresh(Duration::from_secs(DEFAULT_FRESHNESS_SECS));
        if !fresh_ok
            || !frame_ok
            || !odom.x.is_finite()
            || !odom.y.is_finite()
            || !odom.z.is_finite()
            || !odom.yaw.is_finite()
        {
            return error_response(
                StatusCode::CONFLICT,
                "current_pose_unavailable",
                "A fresh, valid map-frame robot pose is required",
            );
        }
        let yaw_val = match body.get("yaw") {
            Some(v) if !v.is_null() => match v.as_f64() {
                Some(n) if n.is_finite() => n,
                _ => {
                    return error_response(
                        StatusCode::BAD_REQUEST,
                        "invalid_location",
                        "yaw must be finite",
                    );
                }
            },
            _ => odom.yaw,
        };
        (odom.x, odom.y, odom.z, yaw_val)
    } else {
        let Some(x) = body.get("x").and_then(Value::as_f64).filter(|v| v.is_finite()) else {
            return error_response(
                StatusCode::BAD_REQUEST,
                "coordinates_required",
                "x and y are required unless use_current_pose is true",
            );
        };
        let Some(y) = body.get("y").and_then(Value::as_f64).filter(|v| v.is_finite()) else {
            return error_response(
                StatusCode::BAD_REQUEST,
                "coordinates_required",
                "x and y are required unless use_current_pose is true",
            );
        };
        let z = match body.get("z") {
            Some(v) if !v.is_null() => match v.as_f64() {
                Some(n) if n.is_finite() => n,
                _ => {
                    return error_response(
                        StatusCode::BAD_REQUEST,
                        "invalid_location",
                        "z must be finite",
                    );
                }
            },
            _ => 0.0,
        };
        let yaw = match body.get("yaw") {
            Some(v) if !v.is_null() => match v.as_f64() {
                Some(n) if n.is_finite() => n,
                _ => {
                    return error_response(
                        StatusCode::BAD_REQUEST,
                        "invalid_location",
                        "yaw must be finite",
                    );
                }
            },
            _ => 0.0,
        };
        (x, y, z, yaw)
    };

    let dir = active_locations_dir(&state);
    let mut pois = load_pois_for_dir(&dir);
    let existing = pois
        .iter()
        .find(|p| p.name == clean_name || p.id == clean_name)
        .cloned();
    let entry = PoiEntry {
        id: body
            .get("id")
            .and_then(Value::as_str)
            .filter(|s| !s.trim().is_empty())
            .map(str::to_owned)
            .or_else(|| existing.as_ref().map(|p| p.id.clone()))
            .unwrap_or_else(|| uuid::Uuid::new_v4().to_string()),
        name: clean_name.to_owned(),
        x,
        y,
        z,
        yaw,
        label: body
            .get("label")
            .and_then(Value::as_str)
            .map(str::to_owned)
            .or_else(|| existing.as_ref().map(|p| p.label.clone()))
            .unwrap_or_default(),
        notes: body
            .get("notes")
            .and_then(Value::as_str)
            .map(str::to_owned)
            .or_else(|| existing.as_ref().map(|p| p.notes.clone()))
            .unwrap_or_default(),
    };
    let action = if existing.is_some() { "update" } else { "create" };
    pois.retain(|p| p.name != entry.name && p.id != entry.id);
    pois.push(entry.clone());
    if let Err(err) = save_pois_for_dir(&dir, &pois) {
        return error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "location_save_failed",
            format!("failed to save location: {err}"),
        );
    }
    json_response(
        StatusCode::OK,
        location_operation_response(
            action,
            Some(&entry),
            &pois,
            format!("Saved location '{clean_name}'."),
        ),
    )
}

pub async fn delete_location(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
) -> Response {
    let dir = active_locations_dir(&state);
    let mut pois = load_pois_for_dir(&dir);
    let before = pois.len();
    pois.retain(|p| p.name != name && p.id != name);
    if pois.len() == before {
        return error_response(StatusCode::NOT_FOUND, "location_not_found", "location not found");
    }
    let _ = save_pois_for_dir(&dir, &pois);
    let mut resp = location_operation_response(
        "delete",
        None,
        &pois,
        format!("Deleted location '{name}'."),
    );
    if let Some(obj) = resp.as_object_mut() {
        obj.insert("deleted".to_owned(), Value::String(name));
    }
    json_response(StatusCode::OK, resp)
}

fn active_locations_dir(state: &GatewayState) -> PathBuf {
    if let Some(active) = read_active_map_file(&state.config.maps_dir) {
        let dir = state.config.maps_dir.join(active);
        if dir.is_dir() {
            return dir;
        }
    }
    state.config.maps_dir.clone()
}

pub async fn get_map_operations(State(state): State<Arc<GatewayState>>) -> Response {
    if state.backend.is_live_zenoh() {
        let backend = Arc::clone(&state.backend);
        let res = tokio::task::spawn_blocking(move || {
            backend.mapd_query(json!({"action": "list_save_map_jobs", "limit": 100}))
        })
        .await;
        return match res {
            Ok(Ok(Some(reply))) => {
                let ok = reply.get("success").and_then(Value::as_bool).unwrap_or(true);
                let ops: Vec<Value> = reply
                    .get("operations")
                    .or_else(|| reply.get("jobs"))
                    .and_then(Value::as_array)
                    .map(|arr| {
                        arr.iter()
                            .filter_map(sanitize_external_operation_status)
                            .collect()
                    })
                    .unwrap_or_default();
                let status = if ok {
                    StatusCode::OK
                } else {
                    StatusCode::INTERNAL_SERVER_ERROR
                };
                json_response(
                    status,
                    json!({
                        "schema_version": 1,
                        "ok": ok,
                        "success": ok,
                        "count": ops.len(),
                        "operations": ops,
                        "ts": unix_now_s(),
                    }),
                )
            }
            Ok(Ok(None)) => error_response(
                StatusCode::SERVICE_UNAVAILABLE,
                "mapd_unavailable",
                "mapd did not respond to list_save_map_jobs request",
            ),
            Ok(Err(err)) => {
                error_response(StatusCode::SERVICE_UNAVAILABLE, "mapd_query_failed", err)
            }
            Err(err) => error_response(
                StatusCode::INTERNAL_SERVER_ERROR,
                "mapd_query_error",
                format!("list_save_map_jobs failed: {err}"),
            ),
        };
    }
    let active_job = state.active_save_map_job_async().await;
    let ops: Vec<Value> = state.map_operations.read().iter().rev().cloned().collect();
    json_response(
        StatusCode::OK,
        json!({
            "schema_version": 1,
            "ok": true,
            "active": active_job.is_some(),
            "active_job_id": active_job,
            "count": ops.len(),
            "operations": ops,
            "jobs": ops,
            "ts": unix_now_s(),
        }),
    )
}

pub async fn get_map_operation(
    State(state): State<Arc<GatewayState>>,
    AxumPath(operation_id): AxumPath<String>,
) -> Response {
    if !is_safe_id(&operation_id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_operation_id",
            "Invalid map operation id",
        );
    }
    if state.backend.is_live_zenoh() {
        let backend = Arc::clone(&state.backend);
        let oid = operation_id.clone();
        let res = tokio::task::spawn_blocking(move || {
            backend.mapd_query(json!({"action": "get_save_map_status", "job_id": oid}))
        })
        .await;
        return match res {
            Ok(Ok(Some(reply))) => {
                let ok = reply.get("success").and_then(Value::as_bool).unwrap_or(true);
                let status = if ok {
                    StatusCode::OK
                } else {
                    StatusCode::NOT_FOUND
                };
                let payload = normalize_mapd_operation_reply(
                    &reply,
                    Some(&operation_id),
                    None,
                    None,
                    ok,
                    Value::Bool(ok),
                    None,
                );
                json_response(status, payload)
            }
            Ok(Ok(None)) => error_response(
                StatusCode::SERVICE_UNAVAILABLE,
                "mapd_unavailable",
                "mapd did not respond to get_save_map_status request",
            ),
            Ok(Err(err)) => {
                error_response(StatusCode::SERVICE_UNAVAILABLE, "mapd_query_failed", err)
            }
            Err(err) => error_response(
                StatusCode::INTERNAL_SERVER_ERROR,
                "mapd_query_error",
                format!("get_save_map_status failed: {err}"),
            ),
        };
    }

    if let Some(op) = state
        .map_operations
        .read()
        .iter()
        .find(|o| o.get("operation_id").and_then(Value::as_str) == Some(operation_id.as_str()))
        .cloned()
    {
        return json_response(
            StatusCode::OK,
            json!({
                "schema_version": 1,
                "ok": true,
                "success": true,
                "operation_id": operation_id,
                "operation": op,
                "ts": unix_now_s(),
            }),
        );
    }
    error_response(
        StatusCode::NOT_FOUND,
        "operation_not_found",
        format!("Map operation '{operation_id}' not found"),
    )
}

pub async fn post_map_operation_action(
    State(state): State<Arc<GatewayState>>,
    AxumPath((operation_id, action)): AxumPath<(String, String)>,
    OptionalJsonBody(body): OptionalJsonBody<Value>,
) -> Response {
    if !is_safe_id(&operation_id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_operation_id",
            "Invalid map operation id",
        );
    }
    let mapd_action = match action.as_str() {
        "cancel" => "cancel_save_map",
        "retry" => "retry_save_map",
        "process" => "process_save_map",
        "reoptimize" => "reoptimize_save_map",
        _ => {
            return error_response(
                StatusCode::BAD_REQUEST,
                "unsupported_operation_action",
                "Action must be one of cancel, retry, process, reoptimize",
            );
        }
    };

    if state.backend.is_live_zenoh() {
        let backend = Arc::clone(&state.backend);
        let oid = operation_id.clone();
        let req_id = body
            .get("request_id")
            .and_then(Value::as_str)
            .map(str::to_owned)
            .unwrap_or_else(|| make_request_id("mapop"));
        let req_id_copy = req_id.clone();
        let res = tokio::task::spawn_blocking(move || {
            backend.mapd_query(json!({
                "action": mapd_action,
                "job_id": oid,
                "request_id": req_id_copy,
            }))
        })
        .await;
        return match res {
            Ok(Ok(Some(reply))) => {
                let accepted = reply.get("accepted").and_then(Value::as_bool).unwrap_or(false);
                let (status, success_val) = if accepted {
                    if action == "cancel" {
                        (StatusCode::OK, Value::Bool(true))
                    } else {
                        (StatusCode::ACCEPTED, Value::Null)
                    }
                } else {
                    (StatusCode::CONFLICT, Value::Bool(false))
                };
                let payload = normalize_mapd_operation_reply(
                    &reply,
                    Some(&operation_id),
                    None,
                    Some(&req_id),
                    accepted,
                    success_val,
                    Some(accepted),
                );
                json_response(status, payload)
            }
            Ok(Ok(None)) => error_response(
                StatusCode::SERVICE_UNAVAILABLE,
                "mapd_unavailable",
                "mapd did not respond to map operation request",
            ),
            Ok(Err(err)) => {
                error_response(StatusCode::SERVICE_UNAVAILABLE, "mapd_query_failed", err)
            }
            Err(err) => error_response(
                StatusCode::INTERNAL_SERVER_ERROR,
                "mapd_query_error",
                format!("map operation request failed: {err}"),
            ),
        };
    }

    let mut ops = state.map_operations.write();
    let Some(op) = ops
        .iter_mut()
        .find(|o| o.get("operation_id").and_then(Value::as_str) == Some(operation_id.as_str()))
    else {
        return error_response(
            StatusCode::NOT_FOUND,
            "operation_not_found",
            format!("Map operation '{operation_id}' not found"),
        );
    };
    let next_state = match action.as_str() {
        "cancel" => "CANCELLED",
        "retry" | "process" | "reoptimize" => "QUEUED",
        _ => "UNKNOWN",
    };
    if let Some(obj) = op.as_object_mut() {
        obj.insert("state".to_owned(), Value::String(next_state.to_owned()));
        obj.insert("updated_at".to_owned(), Value::String(iso_now_utc()));
        obj.insert("ts".to_owned(), json!(unix_now_s()));
        if action == "cancel" {
            obj.insert("cancel_requested".to_owned(), Value::Bool(true));
        }
    }
    let updated = op.clone();
    drop(ops);

    let status = if action == "cancel" {
        StatusCode::OK
    } else {
        StatusCode::ACCEPTED
    };
    json_response(
        status,
        json!({
            "schema_version": 1,
            "ok": true,
            "success": true,
            "accepted": true,
            "operation_id": operation_id,
            "action": action,
            "operation": updated,
            "ts": unix_now_s(),
        }),
    )
}

pub async fn get_map_points(State(state): State<Arc<GatewayState>>) -> Response {
    let pts: Vec<[f32; 3]> = state.cloud.lock().scene_cache.points_slice().to_vec();
    let count = pts.len();
    json_response(StatusCode::OK, json!({"count": count, "points": pts}))
}

pub async fn get_global_map_points(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    let q = parse_query_map(req.uri());
    let max_points = q
        .get("max_points")
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(80_000)
        .clamp(1, 200_000);
    let format = q
        .get("format")
        .map(String::as_str)
        .unwrap_or("json");

    let (pts, total_points, epoch, seq) = {
        let guard = state.cloud.lock();
        let all = guard.scene_cache.points_slice();
        let total = all.len();
        let sampled: Vec<[f32; 3]> = if total <= max_points {
            all.to_vec()
        } else {
            let stride = total.div_ceil(max_points);
            all.iter()
                .step_by(stride)
                .take(max_points)
                .copied()
                .collect()
        };
        (sampled, total, guard.epoch, guard.map_sequence)
    };

    let meta = json!({
        "frame_id": "map",
        "epoch": epoch,
        "sequence": seq,
        "count": pts.len(),
        "total_points": total_points,
        "source": if state.backend.is_live_zenoh() { "zenoh_map_scene" } else { "gateway_cache" },
        "ts": unix_now_s(),
    });

    if format == "binary" {
        let mut flat = Vec::with_capacity(pts.len() * 3);
        for p in &pts {
            flat.extend_from_slice(p);
        }
        let fid = b"map";
        let stamp_s = unix_now_s();
        let frame_bytes = match plan_v2_encode(
            &flat,
            pts.len() as u32,
            0.002,
            false,
            fid.len() as u8,
            stamp_s,
            1,
        ) {
            Ok(plan) => {
                let mut buf = vec![0u8; plan.total_len];
                if encode_v2_into(
                    &mut buf,
                    &flat,
                    pts.len() as u32,
                    None,
                    fid,
                    epoch,
                    seq,
                    stamp_s,
                    1,
                    &plan,
                )
                .is_ok()
                {
                    buf
                } else {
                    Vec::new()
                }
            }
            Err(_) => Vec::new(),
        };
        let mut resp = Response::new(Body::from(frame_bytes));
        *resp.status_mut() = StatusCode::OK;
        resp.headers_mut().insert(
            header::CONTENT_TYPE,
            HeaderValue::from_static("application/octet-stream"),
        );
        resp.headers_mut()
            .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
        if let Ok(hdr) = HeaderValue::from_str(&meta.to_string()) {
            resp.headers_mut().insert(
                header::HeaderName::from_static("x-lingtu-global-mapping"),
                hdr,
            );
        }
        return resp;
    }

    json_response(
        StatusCode::OK,
        json!({
            "schema_version": 1,
            "ok": true,
            "frame_id": "map",
            "epoch": epoch,
            "sequence": seq,
            "count": pts.len(),
            "total_points": total_points,
            "layout": "xyz_rows",
            "points": pts,
            "ts": unix_now_s(),
        }),
    )
}

pub async fn post_map_cloud_reset(State(state): State<Arc<GatewayState>>) -> Response {
    let _ = state.reset_cloud_cache();
    let backend = Arc::clone(&state.backend);
    let _ = tokio::task::spawn_blocking(move || backend.clear_cloud()).await;
    json_response(StatusCode::OK, json!({"ok": true, "cleared": true}))
}

#[derive(Debug, Default, Deserialize)]
pub struct ImportPcdRequest {
    #[serde(default, alias = "map_id")]
    pub name: String,
    #[serde(default, alias = "path")]
    pub source_path: String,
    #[serde(default)]
    pub voxel_size: f64,
    #[serde(default)]
    pub bounds: Option<Value>,
}

fn parse_bounds_value(val: Option<&Value>) -> Result<LtMapBounds, &'static str> {
    let Some(obj) = val.and_then(Value::as_object) else {
        return Ok(LtMapBounds::default());
    };
    let get_f = |k: &str| obj.get(k).and_then(Value::as_f64);
    let (min_x, max_x) = (get_f("min_x"), get_f("max_x"));
    let (min_y, max_y) = (get_f("min_y"), get_f("max_y"));
    let (min_z, max_z) = (get_f("min_z"), get_f("max_z"));
    if min_x.is_none()
        && max_x.is_none()
        && min_y.is_none()
        && max_y.is_none()
        && min_z.is_none()
        && max_z.is_none()
    {
        return Ok(LtMapBounds::default());
    }
    let vals = [
        min_x.unwrap_or(-1e6),
        max_x.unwrap_or(1e6),
        min_y.unwrap_or(-1e6),
        max_y.unwrap_or(1e6),
        min_z.unwrap_or(-1e6),
        max_z.unwrap_or(1e6),
    ];
    if vals.iter().any(|v| !v.is_finite()) || vals[0] > vals[1] || vals[2] > vals[3] || vals[4] > vals[5] {
        return Err("Invalid crop bounds");
    }
    Ok(LtMapBounds {
        enabled: 1,
        _pad: [0; 7],
        min_x: vals[0],
        min_y: vals[2],
        min_z: vals[4],
        max_x: vals[1],
        max_y: vals[3],
        max_z: vals[5],
    })
}

fn resolve_import_source_path(raw: &str, fallback_root: &Path) -> Result<PathBuf, (StatusCode, &'static str, String)> {
    let trimmed = raw.trim();
    if trimmed.is_empty() || trimmed.contains('\0') {
        return Err((
            StatusCode::BAD_REQUEST,
            "invalid_source_path",
            "source_path is required".to_owned(),
        ));
    }
    let import_root = std::env::var("LINGTU_MAP_IMPORT_ROOT")
        .ok()
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
        .map(PathBuf::from)
        .unwrap_or_else(|| fallback_root.to_path_buf());
    let canon_root = fs::canonicalize(&import_root).map_err(|_| {
        (
            StatusCode::BAD_REQUEST,
            "invalid_source_path",
            "Import root directory does not exist".to_owned(),
        )
    })?;
    let candidate = {
        let p = PathBuf::from(trimmed);
        if p.is_absolute() {
            p
        } else {
            canon_root.join(p)
        }
    };
    let meta = fs::symlink_metadata(&candidate).map_err(|_| {
        (
            StatusCode::BAD_REQUEST,
            "source_not_found",
            "Source PCD file not found".to_owned(),
        )
    })?;
    if meta.file_type().is_symlink() || !meta.file_type().is_file() {
        return Err((
            StatusCode::BAD_REQUEST,
            "invalid_source_path",
            "Source path must be a regular non-symlink .pcd file".to_owned(),
        ));
    }
    let canon_file = fs::canonicalize(&candidate).map_err(|_| {
        (
            StatusCode::BAD_REQUEST,
            "invalid_source_path",
            "Unable to resolve source PCD path".to_owned(),
        )
    })?;
    if !canon_file.starts_with(&canon_root) {
        return Err((
            StatusCode::FORBIDDEN,
            "path_forbidden",
            "Source PCD path escapes allowed import root".to_owned(),
        ));
    }
    let ext_ok = canon_file
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("pcd"));
    if !ext_ok {
        return Err((
            StatusCode::BAD_REQUEST,
            "invalid_source_path",
            "Source file must have a .pcd extension".to_owned(),
        ));
    }
    Ok(canon_file)
}

pub async fn post_import_pcd(
    State(state): State<Arc<GatewayState>>,
    JsonBody(req): JsonBody<ImportPcdRequest>,
) -> Response {
    let name = req.name.trim().to_owned();
    let target_dir = match map_dir_checked(&state, &name) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    if !req.voxel_size.is_finite() || req.voxel_size < 0.0 {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_voxel_size",
            "voxel_size must be finite and non-negative",
        );
    }
    let bounds = match parse_bounds_value(req.bounds.as_ref()) {
        Ok(b) => b,
        Err(msg) => return error_response(StatusCode::BAD_REQUEST, "invalid_bounds", msg),
    };

    let maps_dir = state.config.maps_dir.clone();
    let src_raw = req.source_path.clone();
    let voxel_size = req.voxel_size;
    let live_zenoh = state.backend.is_live_zenoh();
    let backend = Arc::clone(&state.backend);
    let name_c = name.clone();
    let bounds_json = req.bounds.clone();

    let res = tokio::task::spawn_blocking(move || {
        let src_path = resolve_import_source_path(&src_raw, &maps_dir)?;
        if live_zenoh {
            return match backend.mapd_query(json!({
                "action": "import_pcd",
                "map_id": name_c,
                "source_path": src_path.to_string_lossy(),
                "voxel_size": voxel_size,
                "bounds": bounds_json,
            })) {
                Ok(Some(reply)) => {
                    let ok = reply
                        .get("success")
                        .or_else(|| reply.get("ok"))
                        .and_then(Value::as_bool)
                        .unwrap_or(false);
                    if ok {
                        Ok((reply, true))
                    } else {
                        let msg = reply
                            .get("message")
                            .and_then(Value::as_str)
                            .unwrap_or("mapd rejected import_pcd")
                            .to_owned();
                        Err((StatusCode::CONFLICT, "import_rejected", msg))
                    }
                }
                Ok(None) => Err((
                    StatusCode::SERVICE_UNAVAILABLE,
                    "mapd_unavailable",
                    "mapd did not respond to import_pcd request".to_owned(),
                )),
                Err(err) => Err((
                    StatusCode::SERVICE_UNAVAILABLE,
                    "mapd_query_failed",
                    err,
                )),
            };
        }
        let sampled = load_pcd_sampled_file(&src_path, 0).map_err(|e| {
            (
                StatusCode::BAD_REQUEST,
                "invalid_pcd",
                format!("Failed to load source PCD: {e}"),
            )
        })?;
        let filtered = if bounds.enabled != 0 || voxel_size > 0.0 {
            filter_pcd_points(
                &sampled.points,
                &LtMapPcdFilterOptions {
                    voxel_size,
                    bounds,
                    invert_bounds: 0,
                    _pad: [0; 7],
                },
            )
        } else {
            sampled.points
        };
        fs::create_dir_all(&target_dir).map_err(|e| {
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                "import_failed",
                format!("Failed to create map dir: {e}"),
            )
        })?;
        write_binary_xyz_pcd_file(&target_dir.join("map.pcd"), &filtered).map_err(|e| {
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                "import_failed",
                format!("Failed to write imported map.pcd: {e}"),
            )
        })?;
        let meta = json!({
            "name": name_c,
            "map_id": name_c,
            "created_at": iso_now_utc(),
            "point_count": filtered.len(),
            "content_epoch": 1,
            "source": "import_pcd",
        });
        let _ = fs::write(
            target_dir.join("metadata.json"),
            serde_json::to_vec_pretty(&meta).unwrap_or_default(),
        );
        let entry = scan_map_entry(&target_dir, &name_c, read_active_map_file(&maps_dir).as_deref());
        Ok((
            json!({
                "schema_version": 1,
                "ok": true,
                "success": true,
                "name": name_c,
                "map_id": name_c,
                "point_count": filtered.len(),
                "message": "Map imported.",
                "map": entry,
                "ts": unix_now_s(),
            }),
            false,
        ))
    })
    .await;

    match res {
        Ok(Ok((payload, _))) => {
            state.emit_event("maps_changed", json!({"action": "import", "name": name}));
            json_response(StatusCode::OK, payload)
        }
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "import_error",
            format!("import_pcd task failed: {err}"),
        ),
    }
}

pub async fn post_crop_map(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    JsonBody(body): JsonBody<Value>,
) -> Response {
    let map_name = name.trim().to_owned();
    let dir = match map_dir_checked(&state, &map_name) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    let bounds_val = body.get("bounds").unwrap_or(&body);
    let bounds = match parse_bounds_value(Some(bounds_val)) {
        Ok(b) => b,
        Err(msg) => return error_response(StatusCode::BAD_REQUEST, "invalid_bounds", msg),
    };
    let invert = body.get("invert").and_then(Value::as_bool).unwrap_or(false);
    let voxel_size = body
        .get("voxel_size")
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v >= 0.0)
        .unwrap_or(0.0);

    if state.backend.is_live_zenoh() {
        let backend = Arc::clone(&state.backend);
        let name_c = map_name.clone();
        let b_clone = bounds_val.clone();
        let res = tokio::task::spawn_blocking(move || {
            backend.mapd_query(json!({
                "action": "crop_pcd",
                "map_id": name_c,
                "bounds": b_clone,
                "invert": invert,
                "voxel_size": voxel_size,
            }))
        })
        .await;
        return match res {
            Ok(Ok(Some(reply))) => {
                let ok = reply
                    .get("success")
                    .or_else(|| reply.get("ok"))
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                if ok {
                    let _ = state.reset_cloud_cache();
                    state.emit_event("maps_changed", json!({"action": "crop", "name": map_name}));
                    json_response(StatusCode::OK, reply)
                } else {
                    json_response(StatusCode::BAD_REQUEST, reply)
                }
            }
            Ok(Ok(None)) => error_response(
                StatusCode::SERVICE_UNAVAILABLE,
                "mapd_unavailable",
                "mapd did not respond to crop_pcd request",
            ),
            Ok(Err(err)) => {
                error_response(StatusCode::SERVICE_UNAVAILABLE, "mapd_query_failed", err)
            }
            Err(err) => error_response(
                StatusCode::INTERNAL_SERVER_ERROR,
                "mapd_query_error",
                format!("crop_pcd query failed: {err}"),
            ),
        };
    }

    let name_c = map_name.clone();
    let res = tokio::task::spawn_blocking(move || {
        let pcd_path = dir.join("map.pcd");
        if !pcd_path.is_file() {
            return Err((
                StatusCode::NOT_FOUND,
                "map_not_found",
                format!("Map '{name_c}' or map.pcd not found"),
            ));
        }
        let sampled = load_pcd_sampled_file(&pcd_path, 0).map_err(|e| {
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                "crop_failed",
                format!("Failed to read map.pcd: {e}"),
            )
        })?;
        let before = sampled.points.len();
        let cropped = filter_pcd_points(
            &sampled.points,
            &LtMapPcdFilterOptions {
                voxel_size,
                bounds,
                invert_bounds: u8::from(invert),
                _pad: [0; 7],
            },
        );
        write_binary_xyz_pcd_file(&pcd_path, &cropped).map_err(|e| {
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                "crop_failed",
                format!("Failed to write cropped map.pcd: {e}"),
            )
        })?;
        let meta_path = dir.join("metadata.json");
        let mut meta: Value = fs::read_to_string(&meta_path)
            .ok()
            .and_then(|s| serde_json::from_str(&s).ok())
            .unwrap_or_else(|| json!({"name": name_c, "map_id": name_c}));
        if let Some(obj) = meta.as_object_mut() {
            obj.insert("point_count".to_owned(), json!(cropped.len()));
            let next_epoch = obj
                .get("content_epoch")
                .and_then(Value::as_u64)
                .unwrap_or(1)
                .saturating_add(1);
            obj.insert("content_epoch".to_owned(), json!(next_epoch));
        }
        let _ = fs::write(
            meta_path,
            serde_json::to_vec_pretty(&meta).unwrap_or_default(),
        );
        Ok((before, cropped.len()))
    })
    .await;

    match res {
        Ok(Ok((before, after))) => {
            let _ = state.reset_cloud_cache();
            state.emit_event("maps_changed", json!({"action": "crop", "name": map_name}));
            json_response(
                StatusCode::OK,
                json!({
                    "schema_version": 1,
                    "ok": true,
                    "success": true,
                    "name": map_name,
                    "point_count": after,
                    "removed_points": before.saturating_sub(after),
                    "live_cloud_reset": true,
                    "message": "Map cropped.",
                    "ts": unix_now_s(),
                }),
            )
        }
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "crop_error",
            format!("crop task failed: {err}"),
        ),
    }
}

fn extract_voxel_center(body: &Value) -> Option<[f64; 3]> {
    if let Some(arr) = body.get("center").and_then(Value::as_array) {
        if arr.len() >= 3 {
            let x = arr[0].as_f64()?;
            let y = arr[1].as_f64()?;
            let z = arr[2].as_f64()?;
            if x.is_finite() && y.is_finite() && z.is_finite() {
                return Some([x, y, z]);
            }
        }
    }
    if let Some(obj) = body.get("center").and_then(Value::as_object) {
        let x = obj.get("x").and_then(Value::as_f64)?;
        let y = obj.get("y").and_then(Value::as_f64)?;
        let z = obj.get("z").and_then(Value::as_f64).unwrap_or(0.0);
        if x.is_finite() && y.is_finite() && z.is_finite() {
            return Some([x, y, z]);
        }
    }
    let x = body.get("x").and_then(Value::as_f64)?;
    let y = body.get("y").and_then(Value::as_f64)?;
    let z = body.get("z").and_then(Value::as_f64).unwrap_or(0.0);
    if x.is_finite() && y.is_finite() && z.is_finite() {
        return Some([x, y, z]);
    }
    None
}

pub async fn post_mark_zone(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    JsonBody(body): JsonBody<Value>,
) -> Response {
    let map_name = name.trim().to_owned();
    let dir = match map_dir_checked(&state, &map_name) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    let Some(center) = extract_voxel_center(&body) else {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_voxel_edit",
            "voxel edit center is required",
        );
    };

    if state.backend.is_live_zenoh() {
        let backend = Arc::clone(&state.backend);
        let mut cmd = body.clone();
        if let Some(obj) = cmd.as_object_mut() {
            obj.insert("action".to_owned(), Value::String("edit_octomap_voxels".to_owned()));
            obj.insert("map_id".to_owned(), Value::String(map_name.clone()));
        }
        let res = tokio::task::spawn_blocking(move || backend.mapd_query(cmd)).await;
        return match res {
            Ok(Ok(Some(reply))) => {
                let ok = reply.get("success").and_then(Value::as_bool).unwrap_or(false);
                let st = if ok { StatusCode::OK } else { StatusCode::BAD_REQUEST };
                json_response(st, reply)
            }
            Ok(Ok(None)) => error_response(
                StatusCode::SERVICE_UNAVAILABLE,
                "mapd_unavailable",
                "mapd did not respond to build_octomap_artifact request",
            ),
            Ok(Err(err)) => {
                error_response(StatusCode::SERVICE_UNAVAILABLE, "mapd_query_failed", err)
            }
            Err(err) => error_response(
                StatusCode::INTERNAL_SERVER_ERROR,
                "mapd_query_error",
                format!("build_octomap_artifact failed: {err}"),
            ),
        };
    }

    let name_c = map_name.clone();
    let mode = body
        .get("mode")
        .or_else(|| body.get("zone_type"))
        .and_then(Value::as_str)
        .unwrap_or("occupied")
        .to_owned();
    let radius = body
        .get("radius")
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v > 0.0)
        .unwrap_or(0.5);

    let res = tokio::task::spawn_blocking(move || {
        if !dir.is_dir() {
            return Err((
                StatusCode::NOT_FOUND,
                "map_not_found",
                format!("Map '{name_c}' not found"),
            ));
        }
        let edits_path = dir.join("voxel_edits.json");
        let mut edits: Vec<Value> = fs::read_to_string(&edits_path)
            .ok()
            .and_then(|s| serde_json::from_str(&s).ok())
            .unwrap_or_default();
        let entry = json!({
            "id": format!("zone-{}", &uuid::Uuid::new_v4().simple().to_string()[..8]),
            "mode": mode,
            "center": center,
            "radius": radius,
            "created_at": iso_now_utc(),
        });
        edits.push(entry.clone());
        let raw = serde_json::to_vec_pretty(&edits).unwrap_or_default();
        fs::write(&edits_path, raw).map_err(|e| {
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                "mark_zone_failed",
                format!("Failed to persist voxel edits: {e}"),
            )
        })?;
        Ok((entry, edits.len()))
    })
    .await;

    match res {
        Ok(Ok((edit, count))) => json_response(
            StatusCode::OK,
            json!({
                "schema_version": 1,
                "ok": true,
                "success": true,
                "name": map_name,
                "edit": edit,
                "edit_count": count,
                "message": "Map zone updated.",
                "ts": unix_now_s(),
            }),
        ),
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "mark_zone_error",
            format!("mark_zone task failed: {err}"),
        ),
    }
}

pub async fn post_edit_preview(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    JsonBody(body): JsonBody<Value>,
) -> Response {
    let map_name = name.trim().to_owned();
    let dir = match map_dir_checked(&state, &map_name) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    let expected_epoch = body
        .get("expected_source_content_epoch")
        .filter(|v| !v.is_boolean())
        .and_then(Value::as_i64)
        .unwrap_or(0);
    if expected_epoch <= 0 {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_source_epoch",
            "A positive source content epoch is required.",
        );
    }
    let Some(operations) = body.get("operations").and_then(Value::as_array) else {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_operations",
            "Edit operations must be a list",
        );
    };

    if state.backend.is_live_zenoh() {
        let backend = Arc::clone(&state.backend);
        let name_c = map_name.clone();
        let ops_c = operations.clone();
        let res = tokio::task::spawn_blocking(move || {
            backend.mapd_query(json!({
                "action": "preview_source_edits",
                "map_id": name_c,
                "expected_source_content_epoch": expected_epoch,
                "operations": ops_c,
            }))
        })
        .await;
        return match res {
            Ok(Ok(Some(reply))) => {
                let ok = reply
                    .get("success")
                    .or_else(|| reply.get("ok"))
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                let st = if ok { StatusCode::OK } else { StatusCode::BAD_REQUEST };
                json_response(st, reply)
            }
            Ok(Ok(None)) => error_response(
                StatusCode::SERVICE_UNAVAILABLE,
                "mapd_unavailable",
                "mapd did not respond to preview_source_edits request",
            ),
            Ok(Err(err)) => {
                error_response(StatusCode::SERVICE_UNAVAILABLE, "mapd_query_failed", err)
            }
            Err(err) => error_response(
                StatusCode::INTERNAL_SERVER_ERROR,
                "mapd_query_error",
                format!("preview_source_edits query failed: {err}"),
            ),
        };
    }

    let name_c = map_name.clone();
    let res = tokio::task::spawn_blocking(move || {
        let pcd_path = dir.join("map.pcd");
        if !pcd_path.is_file() {
            return Err((
                StatusCode::NOT_FOUND,
                "map_not_found",
                format!("Map '{name_c}' not found"),
            ));
        }
        let sampled = load_pcd_sampled_file(&pcd_path, 4096).map_err(|e| {
            (
                StatusCode::BAD_REQUEST,
                "map_pcd_unreadable",
                format!("Unable to read map.pcd: {e}"),
            )
        })?;
        // Flatten [x, y, z, ...] to match Web 3D map editor's Float32Array contract.
        let mut preview_pts: Vec<f32> = Vec::with_capacity(sampled.points.len() * 3);
        for p in &sampled.points {
            preview_pts.push(p.x);
            preview_pts.push(p.y);
            preview_pts.push(p.z);
        }
        Ok((sampled.total_points, sampled.points.len(), preview_pts))
    })
    .await;

    match res {
        Ok(Ok((total, sampled_count, preview_pts))) => json_response(
            StatusCode::OK,
            json!({
                "schema_version": 1,
                "ok": true,
                "success": true,
                "name": map_name,
                "map_id": map_name,
                "source_content_epoch": expected_epoch,
                "frame_id": "map",
                "point_count": total,
                "removed_points": 0,
                "added_points": 0,
                "preview_points": preview_pts,
                "preview_removed": [],
                "preview_sample": sampled_count < total as usize,
                "message": "Point-cloud preview ready.",
                "ts": unix_now_s(),
            }),
        ),
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "edit_preview_error",
            format!("edit_preview task failed: {err}"),
        ),
    }
}

pub async fn post_save_as(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    JsonBody(body): JsonBody<Value>,
) -> Response {
    let src_name = name.trim().to_owned();
    let src_dir = match map_dir_checked(&state, &src_name) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    let target_name = body
        .get("name")
        .or_else(|| body.get("new_name"))
        .and_then(Value::as_str)
        .unwrap_or("")
        .trim()
        .to_owned();
    let dst_dir = match map_dir_checked(&state, &target_name) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    let expected_epoch = body
        .get("expected_source_content_epoch")
        .filter(|v| !v.is_boolean())
        .and_then(Value::as_i64)
        .unwrap_or(1);
    if expected_epoch <= 0 {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_source_epoch",
            "A positive source content epoch is required.",
        );
    }
    let operations = body
        .get("operations")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();

    if state.backend.is_live_zenoh() {
        let backend = Arc::clone(&state.backend);
        let src_c = src_name.clone();
        let dst_c = target_name.clone();
        let res = tokio::task::spawn_blocking(move || {
            backend.mapd_query(json!({
                "action": "save_edited_source",
                "map_id": src_c,
                "new_map_id": dst_c,
                "expected_source_content_epoch": expected_epoch,
                "operations": operations,
            }))
        })
        .await;
        return match res {
            Ok(Ok(Some(reply))) => {
                let ok = reply
                    .get("success")
                    .or_else(|| reply.get("ok"))
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                if ok {
                    state.emit_event(
                        "maps_changed",
                        json!({"action": "save_as", "from": src_name, "name": target_name}),
                    );
                    json_response(StatusCode::OK, reply)
                } else {
                    json_response(StatusCode::CONFLICT, reply)
                }
            }
            Ok(Ok(None)) => error_response(
                StatusCode::SERVICE_UNAVAILABLE,
                "mapd_unavailable",
                "mapd did not respond to save_edited_source request",
            ),
            Ok(Err(err)) => {
                error_response(StatusCode::SERVICE_UNAVAILABLE, "mapd_query_failed", err)
            }
            Err(err) => error_response(
                StatusCode::INTERNAL_SERVER_ERROR,
                "mapd_query_error",
                format!("save_edited_source query failed: {err}"),
            ),
        };
    }

    let src_c = src_name.clone();
    let dst_c = target_name.clone();
    let res = tokio::task::spawn_blocking(move || {
        let src_pcd = src_dir.join("map.pcd");
        if !src_dir.is_dir() || !src_pcd.is_file() {
            return Err((
                StatusCode::NOT_FOUND,
                "map_not_found",
                format!("Source map '{src_c}' not found"),
            ));
        }
        if dst_dir.exists() {
            return Err((
                StatusCode::CONFLICT,
                "target_exists",
                format!("Target map '{dst_c}' already exists"),
            ));
        }
        fs::create_dir_all(&dst_dir).map_err(|e| {
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                "save_as_failed",
                format!("Failed to create target map dir: {e}"),
            )
        })?;
        fs::copy(&src_pcd, dst_dir.join("map.pcd")).map_err(|e| {
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                "save_as_failed",
                format!("Failed to copy map.pcd: {e}"),
            )
        })?;
        let point_count = load_pcd_sampled_file(&dst_dir.join("map.pcd"), 0)
            .map(|s| s.total_points)
            .unwrap_or(0);
        let meta = json!({
            "name": dst_c,
            "map_id": dst_c,
            "source_map_id": src_c,
            "created_at": iso_now_utc(),
            "point_count": point_count,
            "content_epoch": 1,
        });
        let _ = fs::write(
            dst_dir.join("metadata.json"),
            serde_json::to_vec_pretty(&meta).unwrap_or_default(),
        );
        Ok(point_count)
    })
    .await;

    match res {
        Ok(Ok(point_count)) => {
            state.emit_event(
                "maps_changed",
                json!({"action": "save_as", "from": src_name, "name": target_name}),
            );
            json_response(
                StatusCode::OK,
                json!({
                    "schema_version": 1,
                    "ok": true,
                    "success": true,
                    "name": target_name,
                    "map_id": target_name,
                    "source_map_id": src_name,
                    "content_epoch": 1,
                    "source_content_epoch": expected_epoch,
                    "point_count": point_count,
                    "activation_ready": false,
                    "message": "Edited map saved. Navigation data must be rebuilt.",
                    "ts": unix_now_s(),
                }),
            )
        }
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "save_as_error",
            format!("save_as task failed: {err}"),
        ),
    }
}

#[derive(Debug, Deserialize)]
pub struct ValidatePlanRequest {
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: f64,
    #[serde(default)]
    pub acceptance_radius_m: Option<f64>,
    #[serde(default)]
    pub timeout_s: Option<f64>,
}

pub async fn post_validate_plan(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    JsonBody(req): JsonBody<ValidatePlanRequest>,
) -> Response {
    let map_name = name.trim().to_owned();
    if let Err(resp) = map_dir_checked(&state, &map_name) {
        return resp;
    }
    if !req.x.is_finite() || !req.y.is_finite() || !req.z.is_finite() {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_plan_request",
            "Plan coordinates must be finite",
        );
    }

    let maps_dir = state.config.maps_dir.clone();
    let active_tel = state.telemetry.read().map_runtime.active_map_id.clone();
    let active = match active_tel {
        Some(a) => Some(a),
        None => tokio::task::spawn_blocking(move || read_active_map_file(&maps_dir))
            .await
            .ok()
            .flatten(),
    };
    if active.as_deref() != Some(map_name.as_str()) {
        return json_response(
            StatusCode::CONFLICT,
            json!({
                "schema_version": 1,
                "ok": false,
                "success": false,
                "map_id": map_name,
                "active": active.unwrap_or_default(),
                "motion_published": false,
                "message": format!("map must be active before validate_plan: {map_name}"),
                "ts": unix_now_s(),
            }),
        );
    }

    let backend = Arc::clone(&state.backend);
    let radius = req.acceptance_radius_m.unwrap_or(0.5);
    let timeout_s = req.timeout_s.unwrap_or(3.0).clamp(0.2, 15.0);
    let (x, y, z) = (req.x, req.y, req.z);
    let res = tokio::task::spawn_blocking(move || {
        backend.send_plan_preview(x, y, z, radius, timeout_s)
    })
    .await;

    match res {
        Ok(Ok(plan)) => json_response(
            StatusCode::OK,
            json!({
                "schema_version": 1,
                "ok": true,
                "success": true,
                "map_id": map_name,
                "active": map_name,
                "read_only": true,
                "motion_published": false,
                "feasible": plan.feasible,
                "start_valid": plan.start_valid,
                "reason": plan.reason,
                "elapsed_ms": plan.elapsed_ms,
                "planner": plan.planner,
                "path_points": plan.path.len(),
                "ts": unix_now_s(),
            }),
        ),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "validate_plan_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "validate_plan_error",
            format!("validate_plan task failed: {err}"),
        ),
    }
}

pub async fn post_build_octomap(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    OptionalJsonBody(body): OptionalJsonBody<Value>,
) -> Response {
    let map_name = name.trim().to_owned();
    let dir = match map_dir_checked(&state, &map_name) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    let resolution = body
        .get("resolution")
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v > 0.0)
        .unwrap_or(0.1);
    let frame_id = body
        .get("frame_id")
        .and_then(Value::as_str)
        .filter(|s| !s.trim().is_empty())
        .unwrap_or("map")
        .to_owned();

    if state.backend.is_live_zenoh() {
        let backend = Arc::clone(&state.backend);
        let mut cmd = json!({
            "action": "build_octomap_artifact",
            "map_id": map_name,
            "resolution": resolution,
            "frame_id": frame_id,
        });
        if let (Some(dst), Some(src)) = (cmd.as_object_mut(), body.as_object()) {
            for k in [
                "source_profile",
                "data_source",
                "slam_source",
                "localization_source",
                "mapping_source",
            ] {
                if let Some(v) = src.get(k) {
                    dst.insert(k.to_owned(), v.clone());
                }
            }
        }
        let res = tokio::task::spawn_blocking(move || backend.mapd_query(cmd)).await;
        return match res {
            Ok(Ok(Some(reply))) => {
                let ok = reply.get("success").and_then(Value::as_bool).unwrap_or(false);
                let st = if ok { StatusCode::OK } else { StatusCode::BAD_REQUEST };
                json_response(st, reply)
            }
            Ok(Ok(None)) => error_response(
                StatusCode::SERVICE_UNAVAILABLE,
                "mapd_unavailable",
                "mapd did not respond to build_octomap_artifact request",
            ),
            Ok(Err(err)) => {
                error_response(StatusCode::SERVICE_UNAVAILABLE, "mapd_query_failed", err)
            }
            Err(err) => error_response(
                StatusCode::INTERNAL_SERVER_ERROR,
                "mapd_query_error",
                format!("build_octomap_artifact failed: {err}"),
            ),
        };
    }

    let name_c = map_name.clone();
    let frame_c = frame_id.clone();
    let res = tokio::task::spawn_blocking(move || {
        let pcd_path = dir.join("map.pcd");
        if !dir.is_dir() || !pcd_path.is_file() {
            return Err((
                StatusCode::NOT_FOUND,
                "map_not_found",
                format!("Map '{name_c}' or map.pcd not found"),
            ));
        }
        let ot_path = dir.join("octomap.ot");
        if !ot_path.is_file() {
            let header = format!(
                "# Octomap OcTree file (gateway offline placeholder)\nid OcTree\nres {resolution}\n"
            );
            fs::write(&ot_path, header).map_err(|e| {
                (
                    StatusCode::INTERNAL_SERVER_ERROR,
                    "octomap_build_failed",
                    format!("Failed to write octomap artifact: {e}"),
                )
            })?;
        }
        let meta_path = dir.join("metadata.json");
        let mut meta: Value = fs::read_to_string(&meta_path)
            .ok()
            .and_then(|s| serde_json::from_str(&s).ok())
            .unwrap_or_else(|| json!({"name": name_c, "map_id": name_c}));
        if let Some(obj) = meta.as_object_mut() {
            obj.insert("octomap_resolution".to_owned(), json!(resolution));
            obj.insert("frame_id".to_owned(), Value::String(frame_c));
            obj.insert("octomap_built_at".to_owned(), Value::String(iso_now_utc()));
        }
        let _ = fs::write(
            meta_path,
            serde_json::to_vec_pretty(&meta).unwrap_or_default(),
        );
        Ok(())
    })
    .await;

    match res {
        Ok(Ok(())) => {
            state.emit_event("maps_changed", json!({"action": "build_octomap", "name": map_name}));
            json_response(
                StatusCode::OK,
                json!({
                    "schema_version": 1,
                    "ok": true,
                    "success": true,
                    "name": map_name,
                    "octomap_ok": true,
                    "resolution": resolution,
                    "frame_id": frame_id,
                    "message": "OctoMap built.",
                    "ts": unix_now_s(),
                }),
            )
        }
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "octomap_build_error",
            format!("build_octomap task failed: {err}"),
        ),
    }
}

fn normalize_frame_id(raw: &str) -> String {
    let trimmed = raw.trim().trim_start_matches('/');
    if trimmed.is_empty() {
        "map".to_owned()
    } else {
        trimmed.to_owned()
    }
}

fn mapd_error_status(reply: &Value) -> StatusCode {
    let reason = reply
        .get("reason_code")
        .or_else(|| reply.get("code"))
        .and_then(Value::as_str)
        .unwrap_or("")
        .trim()
        .to_ascii_lowercase();
    match reason.as_str() {
        "map_not_found"
        | "map_pcd_not_found"
        | "stair_not_found"
        | "region_not_found"
        | "no_go_not_found"
        | "artifact_not_found"
        | "missing_artifact" => StatusCode::NOT_FOUND,
        "content_epoch_conflict"
        | "frame_id_conflict"
        | "poi_name_conflict"
        | "map_write_in_progress"
        | "map_build_in_progress"
        | "active_map_conflict"
        | "target_exists" => StatusCode::CONFLICT,
        "invalid_stair"
        | "invalid_request"
        | "invalid_map_name"
        | "invalid_surface_options"
        | "invalid_no_go"
        | "invalid_operations" => StatusCode::UNPROCESSABLE_ENTITY,
        "mapd_unavailable" | "map_service_unavailable" => StatusCode::SERVICE_UNAVAILABLE,
        _ => StatusCode::BAD_REQUEST,
    }
}

fn read_local_map_identity(dir: &Path) -> (i64, String) {
    let meta: Value = fs::read_to_string(dir.join("metadata.json"))
        .ok()
        .and_then(|s| serde_json::from_str(&s).ok())
        .unwrap_or_else(|| json!({}));
    let epoch = meta
        .get("content_epoch")
        .and_then(Value::as_i64)
        .filter(|&e| e > 0)
        .unwrap_or(1);
    let frame = meta
        .get("frame_id")
        .and_then(Value::as_str)
        .map(normalize_frame_id)
        .unwrap_or_else(|| "map".to_owned());
    (epoch, frame)
}

fn query_authoritative_map_identity(
    backend: &Arc<dyn RuntimeBackend>,
    dir: &Path,
    map_name: &str,
) -> Result<(i64, String), (StatusCode, &'static str, String)> {
    if backend.is_live_zenoh() {
        let reply = backend
            .mapd_query(json!({"action": "get_record", "map_id": map_name}))
            .map_err(|e| (StatusCode::SERVICE_UNAVAILABLE, "mapd_query_failed", e))?
            .ok_or_else(|| {
                (
                    StatusCode::SERVICE_UNAVAILABLE,
                    "mapd_unavailable",
                    "Native map service did not respond".to_owned(),
                )
            })?;
        if reply.get("success").and_then(Value::as_bool) != Some(true) {
            let status = mapd_error_status(&reply);
            let msg = reply
                .get("message")
                .and_then(Value::as_str)
                .unwrap_or("Saved map record unavailable")
                .to_owned();
            return Err((status, "map_record_unavailable", msg));
        }
        let rec = reply.get("record").unwrap_or(&reply);
        let epoch = rec
            .get("content_epoch")
            .and_then(Value::as_i64)
            .filter(|&e| e > 0)
            .unwrap_or(1);
        let frame = rec
            .get("frame_id")
            .and_then(Value::as_str)
            .map(normalize_frame_id)
            .unwrap_or_else(|| "map".to_owned());
        return Ok((epoch, frame));
    }
    if !dir.is_dir() {
        return Err((
            StatusCode::NOT_FOUND,
            "map_not_found",
            format!("Map '{map_name}' not found"),
        ));
    }
    Ok(read_local_map_identity(dir))
}

fn query_authoritative_active_map(
    backend: &Arc<dyn RuntimeBackend>,
    cached: Option<String>,
    maps_dir: &Path,
) -> Result<Option<String>, (StatusCode, &'static str, String)> {
    if backend.is_live_zenoh() {
        let reply = backend
            .mapd_query(json!({"action": "get_active_map"}))
            .map_err(|e| (StatusCode::SERVICE_UNAVAILABLE, "mapd_query_failed", e))?
            .ok_or_else(|| {
                (
                    StatusCode::SERVICE_UNAVAILABLE,
                    "mapd_unavailable",
                    "Native map service did not respond".to_owned(),
                )
            })?;
        if reply.get("success").and_then(Value::as_bool) == Some(false) {
            return Err((
                StatusCode::SERVICE_UNAVAILABLE,
                "active_map_unavailable",
                reply
                    .get("message")
                    .and_then(Value::as_str)
                    .unwrap_or("Active map unavailable")
                    .to_owned(),
            ));
        }
        let active = reply
            .get("active")
            .and_then(|v| {
                if let Some(s) = v.as_str() {
                    Some(s.to_owned())
                } else {
                    let present = v.get("present").and_then(Value::as_bool).unwrap_or(true);
                    present
                        .then(|| v.get("map_id").and_then(Value::as_str).map(str::to_owned))
                        .flatten()
                }
            })
            .or_else(|| {
                reply
                    .get("active_map")
                    .and_then(Value::as_str)
                    .map(str::to_owned)
            })
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty());
        return Ok(active);
    }
    Ok(cached.or_else(|| read_active_map_file(maps_dir)))
}

fn read_map_file_bytes(path: &Path) -> Result<Vec<u8>, (StatusCode, &'static str, String)> {
    fs::read(path).map_err(|e| {
        if e.kind() == std::io::ErrorKind::NotFound {
            (
                StatusCode::NOT_FOUND,
                "artifact_not_found",
                "Requested map artifact was not found".to_owned(),
            )
        } else {
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                "artifact_read_failed",
                format!("Failed to read artifact: {e}"),
            )
        }
    })
}

async fn forward_mapd_query(state: &GatewayState, cmd: Value, op_label: &str) -> Response {
    if !state.backend.is_live_zenoh() {
        return error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "mapd_unavailable",
            format!("Native mapd is required for {op_label}"),
        );
    }
    let backend = Arc::clone(&state.backend);
    match tokio::task::spawn_blocking(move || backend.mapd_query(cmd)).await {
        Ok(Ok(Some(reply))) => {
            let ok = reply.get("success").and_then(Value::as_bool) == Some(true);
            json_response(
                if ok { StatusCode::OK } else { mapd_error_status(&reply) },
                reply,
            )
        }
        Ok(Ok(None)) => error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "mapd_unavailable",
            format!("mapd did not respond to {op_label}"),
        ),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "mapd_query_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "mapd_query_error",
            format!("{op_label} failed: {err}"),
        ),
    }
}

fn binary_file_response(
    bytes: Vec<u8>,
    content_type: &'static str,
    filename: Option<&str>,
) -> Response {
    let mut resp = Response::new(Body::from(bytes));
    *resp.status_mut() = StatusCode::OK;
    resp.headers_mut()
        .insert(header::CONTENT_TYPE, HeaderValue::from_static(content_type));
    resp.headers_mut()
        .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    if let Some(name) = filename {
        if let Ok(hdr) = HeaderValue::from_str(&format!("attachment; filename=\"{name}\"")) {
            resp.headers_mut().insert(header::CONTENT_DISPOSITION, hdr);
        }
    }
    resp
}

fn set_header_str(resp: &mut Response, name: &'static str, val: &str) {
    if let Ok(hv) = HeaderValue::from_str(val) {
        resp.headers_mut()
            .insert(HeaderName::from_static(name), hv);
    }
}

pub async fn get_map_pcd(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    req: Request,
) -> Response {
    let map_name = name.trim().to_owned();
    let dir = match map_dir_checked(&state, &map_name) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    let q = parse_query_map(req.uri());
    let lod = q
        .get("lod")
        .map(|s| s.trim().to_ascii_lowercase())
        .unwrap_or_else(|| "full".to_owned());
    if lod != "full" && lod != "preview" {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_lod",
            "lod must be 'full' or 'preview'",
        );
    }
    let requested_epoch = q.get("epoch").map(|s| s.trim().to_owned());
    let backend = Arc::clone(&state.backend);
    let name_c = map_name.clone();
    let res = tokio::task::spawn_blocking(move || {
        let (content_epoch, frame_id) =
            query_authoritative_map_identity(&backend, &dir, &name_c)?;
        let preview_path = dir.join("preview.pcd");
        let (path, filename) = if lod == "preview"
            && fs::metadata(&preview_path).is_ok_and(|m| m.is_file() && m.len() > 0)
        {
            (preview_path, "preview.pcd")
        } else {
            (dir.join("map.pcd"), "map.pcd")
        };
        let bytes = read_map_file_bytes(&path)?;
        Ok::<_, (StatusCode, &'static str, String)>((bytes, filename, content_epoch, frame_id))
    })
    .await;
    match res {
        Ok(Ok((bytes, filename, content_epoch, frame_id))) => {
            let mut resp = binary_file_response(bytes, "application/octet-stream", Some(filename));
            set_header_str(&mut resp, "x-lingtu-map-id", &map_name);
            set_header_str(&mut resp, "x-lingtu-content-epoch", &content_epoch.to_string());
            set_header_str(&mut resp, "x-lingtu-frame-id", &frame_id);
            if requested_epoch.as_deref() == Some(content_epoch.to_string().as_str()) {
                resp.headers_mut().insert(
                    header::CACHE_CONTROL,
                    HeaderValue::from_static("private, max-age=31536000, immutable"),
                );
            }
            resp
        }
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "artifact_error",
            format!("map.pcd read failed: {err}"),
        ),
    }
}

pub async fn get_map_octomap(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
) -> Response {
    let map_name = name.trim().to_owned();
    let dir = match map_dir_checked(&state, &map_name) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    let backend = Arc::clone(&state.backend);
    let name_c = map_name.clone();
    let res = tokio::task::spawn_blocking(move || {
        let (content_epoch, frame_id) =
            query_authoritative_map_identity(&backend, &dir, &name_c)?;
        let bytes = read_map_file_bytes(&dir.join("octomap.ot"))?;
        Ok::<_, (StatusCode, &'static str, String)>((bytes, content_epoch, frame_id))
    })
    .await;
    match res {
        Ok(Ok((bytes, content_epoch, frame_id))) => {
            let mut resp =
                binary_file_response(bytes, "application/octet-stream", Some("octomap.ot"));
            set_header_str(&mut resp, "x-lingtu-map-id", &map_name);
            set_header_str(&mut resp, "x-lingtu-content-epoch", &content_epoch.to_string());
            set_header_str(&mut resp, "x-lingtu-frame-id", &frame_id);
            resp
        }
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "artifact_error",
            format!("octomap.ot read failed: {err}"),
        ),
    }
}

pub async fn get_map_operation_source_pcd(
    State(state): State<Arc<GatewayState>>,
    AxumPath(operation_id): AxumPath<String>,
) -> Response {
    if !is_safe_id(&operation_id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_operation_id",
            "Invalid map operation id",
        );
    }
    let root = state.config.maps_dir.join(".save_jobs").join(&operation_id);
    let res = tokio::task::spawn_blocking(move || {
        for rel in ["capture/source.pcd", "capture/map.pcd", "source.pcd", "map.pcd"] {
            let p = root.join(rel);
            if p.is_file() {
                return read_map_file_bytes(&p);
            }
        }
        Err((
            StatusCode::NOT_FOUND,
            "source_pcd_not_found",
            "Saved source PCD not found for operation".to_owned(),
        ))
    })
    .await;
    match res {
        Ok(Ok(bytes)) => {
            let mut resp =
                binary_file_response(bytes, "application/octet-stream", Some("source.pcd"));
            set_header_str(&mut resp, "x-lingtu-operation-id", &operation_id);
            resp
        }
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "artifact_error",
            format!("source PCD read failed: {err}"),
        ),
    }
}

pub async fn get_saved_map_points(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    req: Request,
) -> Response {
    let map_name = name.trim().to_owned();
    if let Err(resp) = map_dir_checked(&state, &map_name) {
        return resp;
    }
    if !state.backend.is_live_zenoh() {
        return error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "mapd_unavailable",
            "Native mapd is required for saved map points",
        );
    }
    let q = parse_query_map(req.uri());
    let max_points = q
        .get("max_points")
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(30_000)
        .clamp(1, 250_000);
    let format = q
        .get("format")
        .map(String::as_str)
        .unwrap_or("json")
        .to_owned();

    let (scene_epoch_before, scene_seq_before) = {
        let g = state.cloud.lock();
        (g.epoch, g.map_sequence)
    };
    let cached_active = state.telemetry.read().map_runtime.active_map_id.clone();
    let maps_dir = state.config.maps_dir.clone();
    let backend = Arc::clone(&state.backend);
    let name_c = map_name.clone();

    let res = tokio::task::spawn_blocking(move || {
        let active_before =
            query_authoritative_active_map(&backend, cached_active.clone(), &maps_dir)?;
        if active_before.as_deref() != Some(name_c.as_str()) {
            return Err((
                StatusCode::CONFLICT,
                "map_not_active",
                format!(
                    "Saved map is not the authoritative active map: requested {name_c}, active {}",
                    active_before.as_deref().unwrap_or("none")
                ),
            ));
        }

        let reply = backend
            .mapd_query(json!({
                "action": "get_map_points",
                "map_id": name_c,
                "max_points": max_points,
            }))
            .map_err(|e| (StatusCode::SERVICE_UNAVAILABLE, "mapd_query_failed", e))?
            .ok_or_else(|| {
                (
                    StatusCode::SERVICE_UNAVAILABLE,
                    "mapd_unavailable",
                    "mapd did not respond to get_map_points".to_owned(),
                )
            })?;
        if reply.get("success").and_then(Value::as_bool) != Some(true) {
            let st = mapd_error_status(&reply);
            let msg = reply
                .get("message")
                .and_then(Value::as_str)
                .unwrap_or("Saved map points unavailable")
                .to_owned();
            return Err((st, "map_points_unavailable", msg));
        }
        let resp_map_id = reply
            .get("map_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .trim();
        if resp_map_id != name_c {
            return Err((
                StatusCode::CONFLICT,
                "map_identity_mismatch",
                format!("Saved map identity mismatch: expected {name_c}, got {resp_map_id}"),
            ));
        }
        let raw_frame = reply
            .get("frame_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .trim()
            .trim_start_matches('/');
        if raw_frame.is_empty() {
            return Err((
                StatusCode::CONFLICT,
                "frame_id_unavailable",
                format!("Saved map frame_id unavailable: {name_c}"),
            ));
        }
        let epoch = reply
            .get("content_epoch")
            .and_then(Value::as_i64)
            .filter(|&e| e > 0)
            .ok_or_else(|| {
                (
                    StatusCode::CONFLICT,
                    "content_epoch_unavailable",
                    format!("Saved map content_epoch unavailable: {name_c}"),
                )
            })?;
        let mut rows = Vec::new();
        if let Some(arr) = reply.get("points").and_then(Value::as_array) {
            rows.reserve(arr.len());
            for item in arr {
                if let Some(triple) = item.as_array() {
                    if triple.len() >= 3 {
                        if let (Some(x), Some(y), Some(z)) = (
                            triple[0].as_f64(),
                            triple[1].as_f64(),
                            triple[2].as_f64(),
                        ) {
                            if x.is_finite() && y.is_finite() && z.is_finite() {
                                rows.push([x as f32, y as f32, z as f32]);
                            }
                        }
                    }
                }
            }
        }
        let total = reply
            .get("point_count")
            .and_then(Value::as_u64)
            .unwrap_or(rows.len() as u64);

        let active_after = query_authoritative_active_map(&backend, cached_active, &maps_dir)?;
        if active_after.as_deref() != Some(name_c.as_str()) {
            return Err((
                StatusCode::CONFLICT,
                "active_map_changed",
                "Active map changed while loading saved map points; retry".to_owned(),
            ));
        }

        Ok((rows, total, epoch, raw_frame.to_owned()))
    })
    .await;

    match res {
        Ok(Ok((rows, total_points, content_epoch, frame_id))) => {
            let (scene_epoch_after, scene_seq_after) = {
                let g = state.cloud.lock();
                (g.epoch, g.map_sequence)
            };
            if scene_epoch_after != scene_epoch_before {
                return error_response(
                    StatusCode::CONFLICT,
                    "scene_changed",
                    "Map scene changed while saved map points were loading; retry",
                );
            }
            let count = rows.len();
            if format == "binary" {
                let flat: Vec<f32> = rows.iter().flat_map(|p| p.iter().copied()).collect();
                let fid = frame_id.as_bytes();
                let stamp_s = unix_now_s();
                let bytes = match plan_v2_encode(
                    &flat,
                    count as u32,
                    0.002,
                    false,
                    fid.len().min(255) as u8,
                    stamp_s,
                    1,
                ) {
                    Ok(plan) => {
                        let mut buf = vec![0u8; plan.total_len];
                        if encode_v2_into(
                            &mut buf,
                            &flat,
                            count as u32,
                            None,
                            &fid[..fid.len().min(255)],
                            scene_epoch_after,
                            scene_seq_after.max(scene_seq_before),
                            stamp_s,
                            1,
                            &plan,
                        )
                        .is_ok()
                        {
                            buf
                        } else {
                            Vec::new()
                        }
                    }
                    Err(_) => Vec::new(),
                };
                let mut resp = binary_file_response(bytes, "application/octet-stream", None);
                set_header_str(&mut resp, "x-lingtu-map-id", &map_name);
                set_header_str(&mut resp, "x-lingtu-content-epoch", &content_epoch.to_string());
                set_header_str(&mut resp, "x-lingtu-frame-id", &frame_id);
                resp
            } else {
                let now = unix_now_s();
                json_response(
                    StatusCode::OK,
                    json!({
                        "schema_version": 1,
                        "protocol_version": 2,
                        "ok": true,
                        "name": map_name,
                        "map_id": map_name,
                        "content_epoch": content_epoch,
                        "layout": "xyz_rows",
                        "frame_id": frame_id,
                        "epoch": scene_epoch_after,
                        "sequence": scene_seq_after.max(scene_seq_before),
                        "stamp_s": now,
                        "stream_kind": "map",
                        "source": "mapd",
                        "count": count,
                        "total_points": total_points,
                        "points": rows,
                        "ts": now,
                    }),
                )
            }
        }
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "map_points_error",
            format!("saved map points failed: {err}"),
        ),
    }
}

/// Signal `chunks_not_available` (404) so the dashboard falls back to full/preview PCD.
pub async fn get_map_chunks(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
) -> Response {
    let map_name = name.trim().to_owned();
    if let Err(resp) = map_dir_checked(&state, &map_name) {
        return resp;
    }
    json_response(
        StatusCode::NOT_FOUND,
        json!({
            "ok": false,
            "error": "chunks_not_available",
            "code": "chunks_not_available",
            "reason_code": "chunks_not_available",
            "message": "Spatial chunks are not served by this gateway; use /pcd",
            "detail": {
                "reason_code": "chunks_not_available",
                "message": "Spatial chunks are not served by this gateway; use /pcd",
            },
        }),
    )
}

pub async fn get_map_surface(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    req: Request,
) -> Response {
    let map_name = name.trim().to_owned();
    if let Err(resp) = map_dir_checked(&state, &map_name) {
        return resp;
    }
    let q = parse_query_map(req.uri());
    let mut cmd = serde_json::Map::new();
    cmd.insert("action".to_owned(), json!("get_surface_map"));
    cmd.insert("map_id".to_owned(), json!(map_name));
    for (target_key, aliases) in [
        ("headroom_m", &["headroom_m", "headroom"][..]),
        ("radius_m", &["radius_m", "radius"][..]),
        ("max_hole_area_m2", &["max_hole_area_m2", "hole_area"][..]),
        ("max_slope", &["max_slope"][..]),
    ] {
        for &alias in aliases {
            if let Some(raw) = q.get(alias) {
                let Some(val) = raw.trim().parse::<f64>().ok().filter(|v| v.is_finite()) else {
                    return error_response(
                        StatusCode::BAD_REQUEST,
                        "invalid_surface_options",
                        format!("Query parameter '{alias}' must be a finite number"),
                    );
                };
                cmd.insert(target_key.to_owned(), json!(val));
                break;
            }
        }
    }
    forward_mapd_query(&state, Value::Object(cmd), "get_surface_map").await
}

fn translate_no_go_set_command(
    map_name: &str,
    body: &Value,
) -> Result<Value, (StatusCode, &'static str, String)> {
    let region = body.get("region").unwrap_or(body);
    let region_id = body
        .get("region_id")
        .or_else(|| region.get("id"))
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .ok_or_else(|| {
            (
                StatusCode::BAD_REQUEST,
                "invalid_no_go",
                "region.id (or region_id) is required".to_owned(),
            )
        })?;
    let expected_epoch = body
        .get("expected_content_epoch")
        .or_else(|| body.get("content_epoch"))
        .and_then(Value::as_u64)
        .unwrap_or(0);

    let extract_axis = |flat_key: &str, arr_key: &str, idx: usize| -> Option<f64> {
        body.get(flat_key)
            .or_else(|| region.get(flat_key))
            .and_then(Value::as_f64)
            .or_else(|| {
                region
                    .get(arr_key)
                    .and_then(Value::as_array)
                    .and_then(|a| a.get(idx))
                    .and_then(Value::as_f64)
            })
            .filter(|v| v.is_finite())
    };
    let (Some(min_x), Some(min_y), Some(min_z), Some(max_x), Some(max_y), Some(max_z)) = (
        extract_axis("min_x", "min", 0),
        extract_axis("min_y", "min", 1),
        extract_axis("min_z", "min", 2),
        extract_axis("max_x", "max", 0),
        extract_axis("max_y", "max", 1),
        extract_axis("max_z", "max", 2),
    ) else {
        return Err((
            StatusCode::BAD_REQUEST,
            "invalid_no_go",
            "No-go region requires finite min/max 3D bounds".to_owned(),
        ));
    };
    let mut cmd = serde_json::Map::new();
    cmd.insert("action".to_owned(), json!("set_no_go_region"));
    cmd.insert("map_id".to_owned(), json!(map_name));
    cmd.insert("expected_content_epoch".to_owned(), json!(expected_epoch));
    cmd.insert("region_id".to_owned(), json!(region_id));
    cmd.insert("min_x".to_owned(), json!(min_x));
    cmd.insert("min_y".to_owned(), json!(min_y));
    cmd.insert("min_z".to_owned(), json!(min_z));
    cmd.insert("max_x".to_owned(), json!(max_x));
    cmd.insert("max_y".to_owned(), json!(max_y));
    cmd.insert("max_z".to_owned(), json!(max_z));
    if let Some(label) = body
        .get("region_label")
        .or_else(|| region.get("label"))
        .and_then(Value::as_str)
    {
        cmd.insert("region_label".to_owned(), json!(label));
    }
    if let Some(kind) = body
        .get("region_kind")
        .or_else(|| region.get("kind"))
        .and_then(Value::as_str)
    {
        cmd.insert("region_kind".to_owned(), json!(kind));
    }
    Ok(Value::Object(cmd))
}

pub async fn get_map_no_go(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
) -> Response {
    let map_name = name.trim().to_owned();
    if let Err(resp) = map_dir_checked(&state, &map_name) {
        return resp;
    }
    forward_mapd_query(
        &state,
        json!({"action": "get_no_go_regions", "map_id": map_name}),
        "get_no_go_regions",
    )
    .await
}

pub async fn put_map_no_go(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    JsonBody(body): JsonBody<Value>,
) -> Response {
    let map_name = name.trim().to_owned();
    if let Err(resp) = map_dir_checked(&state, &map_name) {
        return resp;
    }
    let cmd = match translate_no_go_set_command(&map_name, &body) {
        Ok(c) => c,
        Err((st, code, msg)) => return error_response(st, code, msg),
    };
    forward_mapd_query(&state, cmd, "set_no_go_region").await
}

pub async fn delete_map_no_go(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    req: Request,
) -> Response {
    let q = parse_query_map(req.uri());
    let region_id = q.get("region_id").or_else(|| q.get("id")).cloned();
    delete_map_no_go_inner(
        state,
        name,
        region_id,
        q.get("expected_content_epoch")
            .and_then(|s| s.parse::<u64>().ok()),
    )
    .await
}

pub async fn delete_map_no_go_by_id(
    State(state): State<Arc<GatewayState>>,
    AxumPath((name, region_id)): AxumPath<(String, String)>,
    req: Request,
) -> Response {
    let q = parse_query_map(req.uri());
    delete_map_no_go_inner(
        state,
        name,
        Some(region_id),
        q.get("expected_content_epoch")
            .and_then(|s| s.parse::<u64>().ok()),
    )
    .await
}

async fn delete_map_no_go_inner(
    state: Arc<GatewayState>,
    name: String,
    region_id: Option<String>,
    expected_epoch: Option<u64>,
) -> Response {
    let map_name = name.trim().to_owned();
    if let Err(resp) = map_dir_checked(&state, &map_name) {
        return resp;
    }
    let Some(rid) = region_id
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned)
    else {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_region_id",
            "region_id is required to delete a no-go region",
        );
    };
    forward_mapd_query(
        &state,
        json!({
            "action": "delete_no_go_region",
            "map_id": map_name,
            "region_id": rid,
            "expected_content_epoch": expected_epoch.unwrap_or(0),
        }),
        "delete_no_go_region",
    )
    .await
}

pub async fn get_map_stairs(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
) -> Response {
    let map_name = name.trim().to_owned();
    if let Err(resp) = map_dir_checked(&state, &map_name) {
        return resp;
    }
    forward_mapd_query(
        &state,
        json!({"action": "list_stairs", "map_id": map_name}),
        "list_stairs",
    )
    .await
}

pub async fn put_map_stair(
    State(state): State<Arc<GatewayState>>,
    AxumPath((name, stair_id)): AxumPath<(String, String)>,
    JsonBody(body): JsonBody<Value>,
) -> Response {
    let map_name = name.trim().to_owned();
    if let Err(resp) = map_dir_checked(&state, &map_name) {
        return resp;
    }
    let clean_stair_id = stair_id.trim().to_owned();
    if !is_safe_id(&clean_stair_id) {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_stair",
            "Invalid stair_id",
        );
    }
    let Ok(annotation_json) = serde_json::to_string(&body) else {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_stair",
            "Failed to serialize stair annotation",
        );
    };
    forward_mapd_query(
        &state,
        json!({
            "action": "set_stair",
            "map_id": map_name,
            "stair_id": clean_stair_id,
            "annotation_json": annotation_json,
        }),
        "set_stair",
    )
    .await
}

pub async fn delete_map_stair(
    State(state): State<Arc<GatewayState>>,
    AxumPath((name, stair_id)): AxumPath<(String, String)>,
    req: Request,
) -> Response {
    let map_name = name.trim().to_owned();
    if let Err(resp) = map_dir_checked(&state, &map_name) {
        return resp;
    }
    let clean_stair_id = stair_id.trim().to_owned();
    if !is_safe_id(&clean_stair_id) {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_stair",
            "Invalid stair_id",
        );
    }
    let q = parse_query_map(req.uri());
    let content_epoch = q
        .get("content_epoch")
        .or_else(|| q.get("expected_content_epoch"))
        .and_then(|s| s.trim().parse::<u64>().ok())
        .unwrap_or(0);
    forward_mapd_query(
        &state,
        json!({
            "action": "delete_stair",
            "map_id": map_name,
            "stair_id": clean_stair_id,
            "content_epoch": content_epoch,
        }),
        "delete_stair",
    )
    .await
}

pub async fn post_build_occupancy(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    OptionalJsonBody(body): OptionalJsonBody<Value>,
) -> Response {
    let map_name = name.trim().to_owned();
    if let Err(resp) = map_dir_checked(&state, &map_name) {
        return resp;
    }
    let mut cmd = match body {
        Value::Object(map) => map,
        _ => serde_json::Map::new(),
    };
    cmd.insert("action".to_owned(), json!("build_occupancy_snapshot"));
    cmd.insert("map_id".to_owned(), json!(map_name));
    forward_mapd_query(&state, Value::Object(cmd), "build_occupancy_snapshot").await
}

pub async fn get_map_voxel_edits(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
) -> Response {
    let map_name = name.trim().to_owned();
    if let Err(resp) = map_dir_checked(&state, &map_name) {
        return resp;
    }
    if !state.backend.is_live_zenoh() {
        return error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "mapd_unavailable",
            "Native mapd is required for get_voxel_edits",
        );
    }
    let backend = Arc::clone(&state.backend);
    let name_c = map_name.clone();
    match tokio::task::spawn_blocking(move || {
        backend.mapd_query(json!({"action": "get_voxel_edits", "map_id": name_c}))
    })
    .await
    {
        Ok(Ok(Some(reply))) => {
            if reply.get("success").and_then(Value::as_bool) != Some(true) {
                return json_response(mapd_error_status(&reply), reply);
            }
            let edits = reply
                .get("edits")
                .and_then(Value::as_array)
                .cloned()
                .unwrap_or_default();
            json_response(
                StatusCode::OK,
                json!({
                    "schema_version": 1,
                    "ok": true,
                    "success": true,
                    "map_id": map_name,
                    "edits": edits,
                    "count": edits.len(),
                }),
            )
        }
        Ok(Ok(None)) => error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "mapd_unavailable",
            "mapd did not respond to get_voxel_edits",
        ),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "mapd_query_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "voxel_edits_error",
            format!("voxel edits lookup failed: {err}"),
        ),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::GatewayConfig;
    use crate::zenoh_bridge::OfflineMockBackend;

    // Failed SLAM relocalization on load must return 503 and leave map_loaded untouched.
    #[tokio::test]
    async fn load_map_fails_on_slam_error() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu_gw_load_map_test_{}",
            std::process::id()
        ));
        let map_dir = dir.join("demo_map");
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&map_dir).unwrap();
        fs::write(map_dir.join("map.pcd"), b"dummy").unwrap();

        let mock = OfflineMockBackend::new();
        mock.set_fail_slam_action(Some("start-localization".to_owned()));
        let mut cfg = GatewayConfig::default();
        cfg.maps_dir = dir.clone();
        let state = GatewayState::new(cfg, mock);

        let resp = post_load_map(
            State(Arc::clone(&state)),
            JsonBody(LoadMapRequest {
                name: "demo_map".to_owned(),
                relocalize: Some(true),
            }),
        )
        .await;

        assert_eq!(resp.status(), StatusCode::SERVICE_UNAVAILABLE);
        assert!(!state.telemetry.read().localization.map_loaded);
        assert!(state.telemetry.read().map_runtime.active_map_id.is_none());
        let _ = fs::remove_dir_all(&dir);
    }
}
