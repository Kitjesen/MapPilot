//! Map catalog, save/load/rename/delete, POI CRUD, and map-cloud endpoints.

use std::collections::HashMap;
use std::fs;
use std::io::{Read as _, Write as _};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, UNIX_EPOCH};

use axum::body::Body;
use axum::extract::{Path as AxumPath, Request, State};
use axum::response::Response;
use base64::Engine as _;
use bytes::Bytes;
use futures_util::stream::try_unfold;
use http::{header, HeaderMap, HeaderName, HeaderValue, StatusCode};
use lingtu_map_core_rs::common::{LtMapBounds, LtMapPointXyz};
use lingtu_map_core_rs::map_audit::SceneType;
use lingtu_map_core_rs::pcd::{
    filter_pcd_points, load_pcd_sampled_file, write_binary_xyz_pcd_file, LtMapPcdFilterOptions,
};
use lingtu_map_core_rs::spatial_chunks::{MANIFEST_MAGIC, MANIFEST_VERSION};
use lingtu_nav_client::client::make_request_id;
use lingtu_zenoh_bus::generated::enums;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use tokio::io::AsyncReadExt as _;

use crate::http_util::{
    caller_client_id, error_response, header_client_id, is_safe_id, iso_now_utc, json_response,
    parse_query_map, run_blocking_result, unix_now_s, HttpErr, JsonBody, OptionalJsonBody,
};
use crate::mode_controller::{is_safe_map_name, slam_load_timeout_s};
use crate::routes::navigation::resolve_goal_z_for_map_async;
use crate::state::{
    encode_pcld_v2_bytes, env_nonempty, mapd_query_timeout_ms, GatewayState, MapActivationOp,
    MapPreviewCacheEntry, MapPreviewCacheKey, MapPreviewLruCache, RuntimeBackend,
    DEFAULT_FRESHNESS_SECS,
};
use parking_lot::Mutex;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PoiEntry {
    pub id: String,
    pub name: String,
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: f64,
    #[serde(default)]
    pub yaw: Option<f64>,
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
    #[serde(default)]
    pub scene_type: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct LoadMapRequest {
    #[serde(default, alias = "map_name", alias = "map_id")]
    pub name: String,
    #[serde(default)]
    pub relocalize: Option<bool>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct RenameMapRequest {
    #[serde(default, alias = "name", alias = "old_name")]
    pub from: Option<String>,
    #[serde(default, alias = "to", alias = "target_name")]
    pub new_name: String,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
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
    pub yaw: Option<f64>,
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

pub(crate) fn read_active_map_file(maps_dir: &Path) -> Option<String> {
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

fn read_map_audit(dir: &Path) -> Option<Value> {
    let path = dir.join("map_audit.json");
    let meta = fs::metadata(&path).ok()?;
    if !meta.is_file() || meta.len() > 1024 * 1024 {
        return None;
    }
    let raw = fs::read_to_string(&path).ok()?;
    let val: Value = serde_json::from_str(&raw).ok()?;
    val.is_object().then_some(val)
}

fn enrich_map_audit(obj: &mut serde_json::Map<String, Value>, dir: &Path) {
    let audit = obj
        .get("audit")
        .filter(|v| v.is_object())
        .cloned()
        .or_else(|| read_map_audit(dir));
    let audit_status = audit
        .as_ref()
        .and_then(|a| a.get("status"))
        .and_then(Value::as_str)
        .map(str::to_owned);
    let audit_label = audit
        .as_ref()
        .and_then(|a| a.get("label"))
        .and_then(Value::as_str)
        .map(str::to_owned);
    obj.insert("audit".to_owned(), audit.unwrap_or(Value::Null));

    let merge_health = |health_val: &mut Value| {
        if let Some(h) = health_val.as_object_mut() {
            if !h.contains_key("audit_status") || h["audit_status"].is_null() {
                h.insert(
                    "audit_status".to_owned(),
                    audit_status.clone().map_or(Value::Null, Value::String),
                );
            }
            if !h.contains_key("audit_label") || h["audit_label"].is_null() {
                h.insert(
                    "audit_label".to_owned(),
                    audit_label.clone().map_or(Value::Null, Value::String),
                );
            }
        }
    };

    if let Some(h) = obj.get_mut("health") {
        merge_health(h);
    } else {
        obj.insert(
            "health".to_owned(),
            json!({
                "audit_status": audit_status,
                "audit_label": audit_label,
            }),
        );
    }
    if let Some(rec_health) = obj.get_mut("record").and_then(|r| r.get_mut("health")) {
        merge_health(rec_health);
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

    let content_epoch = read_local_content_epoch(dir, &meta);
    let size_mb = (pcd_bytes as f64) / (1024.0 * 1024.0);

    let mut entry = json!({
        "name": name,
        "map_id": name,
        "active": active == Some(name),
        "is_active": active == Some(name),
        "can_activate": has_pcd,
        "content_epoch": content_epoch,
        "size_mb": (size_mb * 100.0).round() / 100.0,
        "has_pcd": has_pcd,
        "has_occupancy": dir.join("occupancy.npz").is_file() || dir.join("occupancy.pgm").is_file(),
        "has_octomap": dir.join("octomap.ot").is_file(),
        "pcd_bytes": pcd_bytes,
        "point_count": point_count,
        "poi_count": pois.len(),
        "created_at": created_at,
        "updated_at": updated_at,
        "metadata": meta,
    });
    if let Some(obj) = entry.as_object_mut() {
        enrich_map_audit(obj, dir);
    }
    entry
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

pub(crate) fn load_pois_for_dir(dir: &Path) -> Vec<PoiEntry> {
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
        let yaw = cols
            .get(4)
            .and_then(|s| s.trim().parse::<f64>().ok())
            .filter(|v| v.is_finite());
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

fn map_dir_existing(state: &GatewayState, name: &str) -> Result<PathBuf, Response> {
    let dir = map_dir_checked(state, name)?;
    if !dir.is_dir() {
        return Err(error_response(
            StatusCode::NOT_FOUND,
            "map_not_found",
            format!("Map '{name}' not found"),
        ));
    }
    Ok(dir)
}

fn mapd_reply_ok(reply: &Value) -> bool {
    reply
        .get("success")
        .or_else(|| reply.get("ok"))
        .and_then(Value::as_bool)
        .unwrap_or(false)
}

fn write_bytes_atomic(target: &Path, bytes: &[u8]) -> Result<(), String> {
    let parent = target.parent().unwrap_or_else(|| Path::new("."));
    let file_name = target
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("artifact");
    let tmp = parent.join(format!(".{file_name}.tmp.{}", uuid::Uuid::new_v4().simple()));
    let write_res = (|| -> std::io::Result<()> {
        let mut f = fs::File::create(&tmp)?;
        f.write_all(bytes)?;
        f.sync_all()?;
        Ok(())
    })();
    if let Err(err) = write_res {
        let _ = fs::remove_file(&tmp);
        return Err(err.to_string());
    }
    lingtu_inspection_core_rs::atomic_publish_file(&tmp, target)
}

fn write_binary_xyz_pcd_atomic(target: &Path, points: &[LtMapPointXyz]) -> Result<(), String> {
    let parent = target.parent().unwrap_or_else(|| Path::new("."));
    let file_name = target
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("map.pcd");
    let tmp = parent.join(format!(".{file_name}.tmp.{}", uuid::Uuid::new_v4().simple()));
    if let Err(err) = write_binary_xyz_pcd_file(&tmp, points) {
        let _ = fs::remove_file(&tmp);
        return Err(err.to_string());
    }
    if let Ok(f) = fs::File::open(&tmp) {
        let _ = f.sync_all();
    }
    lingtu_inspection_core_rs::atomic_publish_file(&tmp, target)
}

fn mapd_query_sync(
    backend: &Arc<dyn RuntimeBackend>,
    cmd: Value,
    op_label: &str,
) -> Result<Value, HttpErr> {
    let timeout_ms = mapd_query_timeout_ms(&cmd);
    backend
        .mapd_query_with_timeout(cmd, timeout_ms)
        .map_err(|e| (StatusCode::SERVICE_UNAVAILABLE, "mapd_query_failed", e))?
        .ok_or_else(|| {
            (
                StatusCode::SERVICE_UNAVAILABLE,
                "mapd_unavailable",
                format!("mapd did not respond to {op_label}"),
            )
        })
}

async fn mapd_rpc_optional(state: &GatewayState, cmd: Value) -> Option<Value> {
    if !state.backend.is_live_zenoh() {
        return None;
    }
    let backend = Arc::clone(&state.backend);
    let timeout_ms = mapd_query_timeout_ms(&cmd);
    tokio::task::spawn_blocking(move || backend.mapd_query_with_timeout(cmd, timeout_ms))
        .await
        .ok()?
        .ok()?
}

async fn mapd_rpc(state: &GatewayState, cmd: Value, op_label: &str) -> Result<Value, Response> {
    let backend = Arc::clone(&state.backend);
    let timeout_ms = mapd_query_timeout_ms(&cmd);
    match tokio::task::spawn_blocking(move || backend.mapd_query_with_timeout(cmd, timeout_ms))
        .await
    {
        Ok(Ok(Some(reply))) => Ok(reply),
        Ok(Ok(None)) => Err(error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "mapd_unavailable",
            format!("mapd did not respond to {op_label}"),
        )),
        Ok(Err(err)) => Err(error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "mapd_query_failed",
            err,
        )),
        Err(err) => Err(error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "mapd_query_error",
            format!("{op_label} failed: {err}"),
        )),
    }
}

pub(crate) fn extract_active_map_from_reply(reply: &Value) -> Option<String> {
    reply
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
                .or_else(|| reply.get("map_id"))
                .and_then(Value::as_str)
                .map(str::to_owned)
        })
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
}

async fn ensure_no_save_map_job(state: &Arc<GatewayState>, verb: &str) -> Result<(), Response> {
    match state.active_save_map_job_async().await {
        Ok(Some(_)) => Err(error_response(
            StatusCode::CONFLICT,
            "map_save_in_progress",
            format!("Cannot {verb} map while SaveMap is active"),
        )),
        Err(err) => Err(error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "map_save_status_unavailable",
            format!("Cannot verify SaveMap status before {verb}: {err}"),
        )),
        Ok(None) => Ok(()),
    }
}

fn update_local_metadata(dir: &Path, map_name: &str, update: impl FnOnce(&mut serde_json::Map<String, Value>)) {
    let meta_path = dir.join("metadata.json");
    let mut meta: Value = fs::read_to_string(&meta_path)
        .ok()
        .and_then(|s| serde_json::from_str(&s).ok())
        .unwrap_or_else(|| json!({"name": map_name, "map_id": map_name}));
    if let Some(obj) = meta.as_object_mut() {
        update(obj);
    }
    let _ = write_bytes_atomic(&meta_path, &serde_json::to_vec_pretty(&meta).unwrap_or_default());
}

fn set_map_identity_headers(resp: &mut Response, map_id: &str, epoch: i64, frame_id: &str) {
    set_header_str(resp, "x-lingtu-map-id", map_id);
    set_header_str(resp, "x-lingtu-content-epoch", &epoch.to_string());
    set_header_str(resp, "x-lingtu-frame-id", frame_id);
}

pub async fn get_maps(State(state): State<Arc<GatewayState>>) -> Response {
    if let Some(mut reply) = mapd_rpc_optional(&state, json!({"action": "list_maps"})).await {
        if let Some(maps) = reply.get_mut("maps").and_then(Value::as_array_mut) {
            for item in maps.iter_mut() {
                if let Some(obj) = item.as_object_mut() {
                    if !obj.contains_key("content_epoch") {
                        if let Some(ep) = obj
                            .get("record")
                            .and_then(|r| r.get("content_epoch"))
                            .and_then(Value::as_i64)
                        {
                            obj.insert("content_epoch".to_owned(), json!(ep));
                        }
                    }
                    if !obj.contains_key("is_active") {
                        if let Some(act) = obj.get("active").and_then(Value::as_bool) {
                            obj.insert("is_active".to_owned(), json!(act));
                        }
                    }
                    let map_name = obj
                        .get("name")
                        .or_else(|| obj.get("map_id"))
                        .and_then(Value::as_str)
                        .map(str::to_owned);
                    if let Some(name) = map_name.filter(|n| is_safe_map_name(n)) {
                        enrich_map_audit(obj, &state.config.maps_dir.join(name));
                    }
                }
            }
            return json_response(StatusCode::OK, reply);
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
    if let Some(mut reply) = mapd_rpc_optional(&state, json!({"action": "get_active_map"})).await {
        if let Some(active_name) =
            extract_active_map_from_reply(&reply).filter(|n| is_safe_map_name(n))
        {
            let dir = state.config.maps_dir.join(&active_name);
            if let Some(obj) = reply.as_object_mut() {
                enrich_map_audit(obj, &dir);
                if let Some(map_obj) = obj.get_mut("map").and_then(Value::as_object_mut) {
                    enrich_map_audit(map_obj, &dir);
                }
            }
        }
        return json_response(StatusCode::OK, reply);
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
    "scene_type",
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
            "invalid_scene_type" => return "Invalid scene_type; expected 'indoor' or 'outdoor'.",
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
    if let Some(audit) = obj.get("audit").and_then(Value::as_object) {
        let mut step = serde_json::Map::new();
        for key in ["status", "label", "scene_type"] {
            if let Some(s) = audit.get(key).and_then(Value::as_str) {
                step.insert(key.to_owned(), Value::String(s.to_owned()));
            }
        }
        for key in ["repaired", "rolled_back"] {
            if let Some(b) = audit.get(key).and_then(Value::as_bool) {
                step.insert(key.to_owned(), Value::Bool(b));
            }
        }
        for key in ["removed_ghost_pts", "sparse_hole_count"] {
            if let Some(n) = audit.get(key).and_then(Value::as_u64) {
                step.insert(key.to_owned(), Value::Number(n.into()));
            }
        }
        if !step.is_empty() {
            out.insert("audit".to_owned(), Value::Object(step));
        }
    }
    (!out.is_empty()).then_some(Value::Object(out))
}

fn first_nonempty_str<'a>(sources: &[Option<&'a Value>], keys: &[&str]) -> Option<&'a str> {
    for src in sources.iter().flatten() {
        for &key in keys {
            if let Some(val) = src
                .get(key)
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
            {
                return Some(val);
            }
        }
    }
    None
}

fn sanitize_external_operation_status(raw: &Value) -> Option<Value> {
    let src = raw.as_object()?;
    let mut out = serde_json::Map::new();
    if let Some(op_id) = first_nonempty_str(&[Some(raw)], &["operation_id", "job_id"]) {
        out.insert("operation_id".to_owned(), Value::String(op_id.to_owned()));
    }
    if let Some(src_op_id) = first_nonempty_str(&[Some(raw)], &["source_job_id", "source_operation_id"]) {
        out.insert("source_operation_id".to_owned(), Value::String(src_op_id.to_owned()));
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
    let op_ref = operation.as_ref();
    fn trim_opt(s: Option<&str>) -> Option<&str> {
        s.map(str::trim).filter(|s| !s.is_empty())
    }

    let resolved_op_id = first_nonempty_str(&[Some(reply), op_ref], &["operation_id", "job_id"])
        .or_else(|| trim_opt(fallback_op_id))
        .map(str::to_owned);
    let resolved_name = trim_opt(fallback_name)
        .or_else(|| first_nonempty_str(&[Some(reply), op_ref], &["name", "map_id"]))
        .map(str::to_owned);
    let resolved_req_id = first_nonempty_str(&[Some(reply), op_ref], &["request_id"])
        .or_else(|| trim_opt(fallback_request_id))
        .map(str::to_owned);
    let reason_code = reply
        .get("reason_code")
        .and_then(Value::as_str)
        .and_then(map_public_reason_code)
        .or_else(|| op_ref.and_then(|o| o.get("reason_code")).and_then(Value::as_str).map(str::to_owned));
    let state_str = op_ref
        .and_then(|o| o.get("state"))
        .and_then(Value::as_str)
        .or_else(|| reply.get("state").and_then(Value::as_str));
    let message = public_operation_message(reason_code.as_deref(), state_str, accepted, success.as_bool());

    let mut out = serde_json::Map::new();
    out.insert("schema_version".to_owned(), json!(1));
    out.insert("ok".to_owned(), Value::Bool(ok));
    out.insert("success".to_owned(), success);
    out.insert("ts".to_owned(), json!(unix_now_s()));
    if let Some(acc) = accepted {
        out.insert("accepted".to_owned(), Value::Bool(acc));
    }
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
    let scene_type = match req.scene_type.as_deref() {
        None => SceneType::Indoor,
        Some(raw) => match SceneType::parse(raw) {
            Some(st) => st,
            None => {
                return error_response(
                    StatusCode::BAD_REQUEST,
                    "invalid_scene_type",
                    "scene_type must be 'indoor' or 'outdoor'",
                );
            }
        },
    };
    let scene_type_str = scene_type.as_str();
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
        let auto_process = req.auto_process.unwrap_or(true);
        let notes = req.notes.clone().unwrap_or_default();
        let mut cmd = json!({
            "action": "save_map",
            "request_id": req_id,
            "map_id": name,
            "name": name,
            "auto_process": auto_process,
            "scene_type": scene_type_str,
        });
        if !notes.is_empty() {
            cmd["notes"] = Value::String(notes);
        }
        let reply = match mapd_rpc(&state, cmd, "save_map request").await {
            Ok(r) => r,
            Err(resp) => return resp,
        };
        let status_val = reply.get("status");
        let op_id = reply
            .get("operation_id")
            .or_else(|| reply.get("job_id"))
            .or_else(|| status_val.and_then(|s| s.get("operation_id").or_else(|| s.get("job_id"))))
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
            return json_response(StatusCode::ACCEPTED, payload);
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
            return json_response(StatusCode::OK, payload);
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
            return json_response(st, payload);
        }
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
    if let Err(err) = write_binary_xyz_pcd_atomic(&dir.join("map.pcd"), &points) {
        return error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "map_save_failed",
            format!("failed to write map.pcd: {err}"),
        );
    }

    let meta = json!({
        "name": name,
        "map_id": name,
        "scene_type": scene_type_str,
        "created_at": iso_now_utc(),
        "point_count": point_count,
        "notes": req.notes.unwrap_or_default(),
    });
    let _ = write_bytes_atomic(
        &dir.join("metadata.json"),
        &serde_json::to_vec_pretty(&meta).unwrap_or_default(),
    );
    let _ = write_active_map_file(&state.config.maps_dir, Some(name));
    state.telemetry.write().map_runtime.active_map_id = Some(name.to_owned());

    let entry = scan_map_entry(&dir, name, Some(name));
    let op_id = make_request_id("mapop");
    let op_record = json!({
        "operation_id": op_id,
        "map_id": name,
        "name": name,
        "scene_type": scene_type_str,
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
            "scene_type": scene_type_str,
            "operation_id": op_id,
            "operation": op_record,
            "point_count": point_count,
            "map": entry,
        }),
    )
}

fn rollback_loaded_map(
    backend: &Arc<dyn RuntimeBackend>,
    maps_dir: &Path,
    prev_active: Option<String>,
    err: String,
    rollback_slam: bool,
    reason: &str,
) -> (String, Option<String>, bool) {
    let rb_res = match prev_active.as_deref().filter(|s| !s.is_empty()) {
        Some(prev) => {
            if rollback_slam {
                let prev_pcd = maps_dir.join(prev).join("map.pcd");
                if prev_pcd.is_file() {
                    let _ = backend.send_slam_relocalization(
                        "start-localization",
                        &prev_pcd.to_string_lossy(),
                        None,
                        30.0,
                    );
                }
            }
            backend.map_activation(MapActivationOp::Restore, prev, reason)
        }
        None => {
            if rollback_slam {
                let _ = backend.send_slam_relocalization("start-odometry", "", None, 10.0);
            }
            backend.map_activation(MapActivationOp::Clear, "", reason)
        }
    };
    match rb_res {
        Ok(rb_ack) if rb_ack.accepted => (err, prev_active, false),
        Ok(rb_ack) => (format!("{err}; map rollback rejected: {}", rb_ack.reason), None, true),
        Err(rb_err) => (format!("{err}; map rollback failed: {rb_err}"), None, true),
    }
}

pub async fn post_load_map(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<LoadMapRequest>,
) -> Response {
    let reloc = req.relocalize.unwrap_or(false);
    if reloc {
        let caller = caller_client_id(req.client_id.as_deref(), &headers);
        if let Err(resp) = state.check_motion_gate(caller, "load and relocalize map") {
            return resp;
        }
    }
    if let Err(resp) = ensure_no_save_map_job(&state, "load").await {
        return resp;
    }
    let name = req.name.trim();
    let dir = match map_dir_existing(&state, name) {
        Ok(d) => d,
        Err(resp) => return resp,
    };

    let pcd_path = dir.join("map.pcd");
    let map_path = if pcd_path.is_file() {
        pcd_path.to_string_lossy().into_owned()
    } else {
        dir.to_string_lossy().into_owned()
    };

    let backend = Arc::clone(&state.backend);
    let name_owned = name.to_owned();
    let _transition_guard = if reloc {
        match state.mode_controller.try_lock_transition() {
            Ok(g) => Some(g),
            Err(err) => return error_response(err.status, err.code, err.message),
        }
    } else {
        None
    };
    state.mode_controller.reconcile_observed_mode(&state);
    let cur_mode = state.mode_controller.current_status();
    if !reloc
        && cur_mode.mode == "nav"
        && cur_mode
            .map_name
            .as_deref()
            .is_some_and(|m| !m.is_empty() && m != name)
    {
        return error_response(
            StatusCode::CONFLICT,
            "relocalize_required",
            "Switching maps in active nav mode requires relocalize=true",
        );
    }
    if reloc {
        state.mode_controller.set_switching(true, None);
        state.yunzhuo.notify_wake();
    }
    let cur_control_mode = crate::mode_controller::control_mode_enum(&cur_mode.control_mode);
    let cur_avoid = cur_mode.teleop_local_planner;
    let cur_mode_name = cur_mode.mode.clone();
    let maps_dir = state.config.maps_dir.clone();
    let cached_prev_active = state
        .telemetry
        .read()
        .map_runtime
        .active_map_id
        .clone()
        .or_else(|| read_active_map_file(&state.config.maps_dir));
    let res = tokio::task::spawn_blocking(move || {
        let prev_active = if backend.is_live_zenoh() {
            match backend.mapd_query(json!({"action": "get_active_map"})) {
                Ok(Some(reply)) => extract_active_map_from_reply(&reply),
                _ => cached_prev_active,
            }
        } else {
            cached_prev_active
        };

        if reloc && (backend.is_live_zenoh() || matches!(cur_mode_name.as_str(), "nav" | "explore"))
        {
            let stop_out = backend
                .send_nav_simple(enums::NavigationCommandKind::STOP, "", "gateway load map")
                .map_err(|e| (e, prev_active.clone(), false))?;
            if !stop_out.accepted {
                return Err((
                    format!("navd rejected STOP before map load: {}", stop_out.reason),
                    prev_active,
                    false,
                ));
            }
            if backend.is_live_zenoh() {
                backend
                    .wait_for_stop(&stop_out.request_id)
                    .map_err(|e| (e, prev_active.clone(), false))?;
            }
        }

        let (ack, active_epoch) = backend
            .map_activation_with_epoch(MapActivationOp::Stage, &name_owned, "gateway load map")
            .map_err(|e| (e, prev_active.clone(), false))?;
        if !ack.accepted {
            return Err((
                format!("map activation rejected: {}", ack.reason),
                prev_active,
                false,
            ));
        }
        let staged_changed = prev_active.as_deref() != Some(name_owned.as_str())
            && !ack.reason.to_ascii_lowercase().contains("already_staged");

        if reloc {
            let slam_err = match backend.send_slam_relocalization(
                "start-localization",
                &map_path,
                None,
                slam_load_timeout_s(),
            ) {
                Ok(s) if s.success => None,
                Ok(s) => Some(format!("slamd start-localization failed: {}", s.message)),
                Err(err) => Some(err),
            };
            if let Some(err) = slam_err {
                return Err(if staged_changed {
                    rollback_loaded_map(
                        &backend,
                        &maps_dir,
                        prev_active,
                        err,
                        false,
                        "rollback failed load_map localization",
                    )
                } else {
                    (err, prev_active, false)
                });
            }

            let nav_err = match backend.configure_nav_mode_with_epoch(
                &cur_mode_name,
                cur_control_mode,
                cur_avoid,
                &name_owned,
                &map_path,
                active_epoch,
                "gateway load map",
            ) {
                Ok(nav_ack) if nav_ack.accepted => None,
                Ok(nav_ack) => Some(format!("navd CONFIGURE_MODE rejected: {}", nav_ack.reason)),
                Err(err) => Some(err),
            };
            if let Some(err) = nav_err {
                return Err(if staged_changed {
                    rollback_loaded_map(
                        &backend,
                        &maps_dir,
                        prev_active,
                        err,
                        true,
                        "rollback failed load_map navd configure",
                    )
                } else {
                    (err, prev_active, false)
                });
            }
        }
        Ok::<i64, (String, Option<String>, bool)>(active_epoch)
    })
    .await;

    if reloc {
        state.mode_controller.set_switching(false, None);
        state.yunzhuo.notify_wake();
    }

    let active_epoch = match res {
        Ok(Ok(ep)) => ep,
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
    };

    let _ = write_active_map_file(&state.config.maps_dir, Some(name));
    if reloc {
        state.mode_controller.record_loaded_map(name);
    }
    {
        let mut tel = state.telemetry.write();
        tel.map_runtime.active_map_id = Some(name.to_owned());
        tel.map_runtime.active_map_epoch = active_epoch;
        tel.localization.map_loaded = true;
        tel.localization.map_name = Some(name.to_owned());
        if reloc {
            tel.nav.map_id = name.to_owned();
            tel.safety.speed_scale = 1.0;
            tel.teleop.authority_epoch = tel.teleop.authority_epoch.wrapping_add(1);
        }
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
    headers: HeaderMap,
    AxumPath(name): AxumPath<String>,
    JsonBody(req): JsonBody<RenameMapRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    rename_map_inner(&state, name.trim(), req.new_name.trim()).await
}

pub async fn post_rename_map_legacy(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<RenameMapRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    let old = req.from.as_deref().unwrap_or("").trim();
    rename_map_inner(&state, old, req.new_name.trim()).await
}

async fn rename_map_inner(state: &Arc<GatewayState>, old_name: &str, new_name: &str) -> Response {
    let old_dir = match map_dir_existing(state, old_name) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    let new_dir = match map_dir_checked(state, new_name) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    if new_dir.exists() {
        return error_response(
            StatusCode::CONFLICT,
            "map_exists",
            format!("Target map '{new_name}' already exists"),
        );
    }

    if state.backend.is_live_zenoh() {
        let reply = match mapd_rpc(
            state,
            json!({"action": "rename_map", "map_id": old_name, "new_map_id": new_name}),
            "rename_map request",
        )
        .await
        {
            Ok(r) => r,
            Err(resp) => return resp,
        };
        return if mapd_reply_ok(&reply) {
            state.emit_event("maps_changed", json!({"action": "rename", "from": old_name, "to": new_name}));
            json_response(StatusCode::OK, reply)
        } else {
            json_response(StatusCode::CONFLICT, reply)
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
    headers: HeaderMap,
    AxumPath(name): AxumPath<String>,
) -> Response {
    if let Err(resp) = state.check_control_lease(header_client_id(&headers)) {
        return resp;
    }
    let name = name.trim();
    if let Err(resp) = map_dir_checked(&state, name) {
        return resp;
    }
    if let Err(resp) = ensure_no_save_map_job(&state, "delete").await {
        return resp;
    }
    let dir = match map_dir_existing(&state, name) {
        Ok(d) => d,
        Err(resp) => return resp,
    };

    if state.backend.is_live_zenoh() {
        let reply = match mapd_rpc(
            &state,
            json!({"action": "delete_map", "map_id": name}),
            "delete_map request",
        )
        .await
        {
            Ok(r) => r,
            Err(resp) => return resp,
        };
        return if mapd_reply_ok(&reply) {
            state.emit_event("maps_changed", json!({"action": "delete", "name": name}));
            json_response(StatusCode::OK, reply)
        } else {
            json_response(StatusCode::CONFLICT, reply)
        };
    }

    let active_disk = read_active_map_file(&state.config.maps_dir);
    let active_tel = state.telemetry.read().map_runtime.active_map_id.clone();
    if active_disk.as_deref() == Some(name) || active_tel.as_deref() == Some(name) {
        return error_response(
            StatusCode::CONFLICT,
            "map_active",
            format!("Cannot delete active map '{name}'"),
        );
    }
    if let Err(err) = fs::remove_dir_all(&dir) {
        return error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "delete_failed",
            format!("failed to delete map: {err}"),
        );
    }
    if read_active_map_file(&state.config.maps_dir).as_deref() == Some(name) {
        let _ = write_active_map_file(&state.config.maps_dir, None);
        state.telemetry.write().map_runtime.active_map_id = None;
    }
    state.emit_event("maps_changed", json!({"action": "delete", "name": name}));
    json_response(StatusCode::OK, json!({"ok": true, "deleted": name}))
}

pub async fn get_map_pois(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
) -> Response {
    let dir = match map_dir_existing(&state, name.trim()) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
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

pub async fn get_map_scene_assets(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
) -> Response {
    let trimmed = name.trim();
    let dir = match map_dir_existing(&state, trimmed) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    let has_pcd = dir.join("map.pcd").is_file()
        || fs::read_dir(&dir)
            .ok()
            .into_iter()
            .flatten()
            .flatten()
            .any(|e| {
                e.path()
                    .extension()
                    .and_then(|s| s.to_str())
                    .is_some_and(|ext| ext.eq_ignore_ascii_case("pcd"))
            });
    json_response(
        StatusCode::OK,
        json!({
            "schema_version": 1,
            "ok": true,
            "name": trimmed,
            "has_mesh": false,
            "has_splat": false,
            "has_pcd": has_pcd,
            "mesh_url": Value::Null,
            "splat_url": Value::Null,
            "mesh_size_bytes": 0,
            "splat_size_bytes": 0,
            "coordinate_frame": "gltf_yup",
            "manifest": Value::Null,
        }),
    )
}

pub async fn post_map_poi(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    JsonBody(req): JsonBody<CreatePoiRequest>,
) -> Response {
    let dir = match map_dir_existing(&state, name.trim()) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
    let poi_name = req.name.trim();
    if poi_name.is_empty()
        || !req.x.is_finite()
        || !req.y.is_finite()
        || !req.z.is_finite()
        || req.yaw.is_some_and(|y| !y.is_finite())
    {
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
    let dir = match map_dir_existing(&state, name.trim()) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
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
    let dir = match map_dir_existing(&state, name.trim()) {
        Ok(d) => d,
        Err(resp) => return resp,
    };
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
    if !req.x.is_finite()
        || !req.y.is_finite()
        || !req.z.is_finite()
        || req.yaw.is_some_and(|y| !y.is_finite())
    {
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

    let parse_opt_finite = |key: &str| -> Result<Option<f64>, Response> {
        match body.get(key) {
            Some(v) if !v.is_null() => v.as_f64().filter(|n| n.is_finite()).map(Some).ok_or_else(|| {
                error_response(
                    StatusCode::BAD_REQUEST,
                    "invalid_location",
                    format!("{key} must be finite"),
                )
            }),
            _ => Ok(None),
        }
    };

    let (x, y, z, yaw) = if use_current_pose {
        let tel = state.telemetry.read();
        let (rx, ry, rz, ryaw, _, frame_id) = GatewayState::resolved_odom_pose(&tel);
        let frame_ok = frame_id.trim().trim_start_matches('/') == "map";
        let fresh_ok = tel.odom.is_fresh(Duration::from_secs(DEFAULT_FRESHNESS_SECS));
        if !fresh_ok
            || !frame_ok
            || !rx.is_finite()
            || !ry.is_finite()
            || !rz.is_finite()
            || !ryaw.is_finite()
        {
            return error_response(
                StatusCode::CONFLICT,
                "current_pose_unavailable",
                "A fresh, valid map-frame robot pose is required",
            );
        }
        let yaw_val = match parse_opt_finite("yaw") {
            Ok(v) => v.or(Some(ryaw)),
            Err(resp) => return resp,
        };
        (rx, ry, rz, yaw_val)
    } else {
        let (Some(x), Some(y)) = (
            body.get("x").and_then(Value::as_f64).filter(|v| v.is_finite()),
            body.get("y").and_then(Value::as_f64).filter(|v| v.is_finite()),
        ) else {
            return error_response(
                StatusCode::BAD_REQUEST,
                "coordinates_required",
                "x and y are required unless use_current_pose is true",
            );
        };
        let z = match parse_opt_finite("z") {
            Ok(v) => v.unwrap_or(0.0),
            Err(resp) => return resp,
        };
        let yaw = match parse_opt_finite("yaw") {
            Ok(v) => v,
            Err(resp) => return resp,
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
        let reply = match mapd_rpc(
            &state,
            json!({"action": "list_save_map_jobs", "limit": 100}),
            "list_save_map_jobs",
        )
        .await
        {
            Ok(r) => r,
            Err(resp) => return resp,
        };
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
        return json_response(
            status,
            json!({
                "schema_version": 1,
                "ok": ok,
                "success": ok,
                "count": ops.len(),
                "operations": ops,
                "ts": unix_now_s(),
            }),
        );
    }
    let active_job = state.active_save_map_job_async().await.ok().flatten();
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
        let reply = match mapd_rpc(
            &state,
            json!({"action": "get_save_map_status", "job_id": operation_id}),
            "get_save_map_status",
        )
        .await
        {
            Ok(r) => r,
            Err(resp) => return resp,
        };
        let ok = reply.get("success").and_then(Value::as_bool).unwrap_or(true);
        let status = if ok { StatusCode::OK } else { StatusCode::NOT_FOUND };
        let payload = normalize_mapd_operation_reply(
            &reply,
            Some(&operation_id),
            None,
            None,
            ok,
            Value::Bool(ok),
            None,
        );
        return json_response(status, payload);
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
        let req_id = body
            .get("request_id")
            .and_then(Value::as_str)
            .map(str::to_owned)
            .unwrap_or_else(|| make_request_id("mapop"));
        let reply = match mapd_rpc(
            &state,
            json!({"action": mapd_action, "job_id": operation_id, "request_id": req_id}),
            "map operation request",
        )
        .await
        {
            Ok(r) => r,
            Err(resp) => return resp,
        };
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
        return json_response(status, payload);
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
    let (pts, frame_id, epoch, seq) = {
        let guard = state.cloud.lock();
        let fid = if guard.map_frame_id.is_empty() {
            "map".to_owned()
        } else {
            guard.map_frame_id.clone()
        };
        (
            guard.scene_cache.points_slice().to_vec(),
            fid,
            guard.epoch,
            guard.map_sequence,
        )
    };
    let count = pts.len();
    json_response(
        StatusCode::OK,
        json!({
            "frame_id": frame_id,
            "epoch": epoch,
            "sequence": seq,
            "stream_kind": "map_scene",
            "ts": unix_now_s(),
            "count": count,
            "points": pts,
        }),
    )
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
    let if_none_match = req
        .headers()
        .get(header::IF_NONE_MATCH)
        .and_then(|v| v.to_str().ok())
        .map(str::trim)
        .map(str::to_owned);

    let gm_diag = state
        .telemetry
        .read()
        .localization
        .diag_fields
        .get("global_mapping")
        .cloned();
    let gm_state = gm_diag
        .as_ref()
        .and_then(|g| g.get("state"))
        .and_then(Value::as_str)
        .unwrap_or("");
    let gm_loops = gm_diag
        .as_ref()
        .and_then(|g| g.get("loops"))
        .and_then(Value::as_u64)
        .unwrap_or(0);
    let gm_opts = gm_diag
        .as_ref()
        .and_then(|g| g.get("optimizations"))
        .and_then(Value::as_u64)
        .unwrap_or(0);
    let gm_keyframes = gm_diag
        .as_ref()
        .and_then(|g| g.get("keyframes"))
        .and_then(Value::as_u64)
        .unwrap_or(0);
    let gm_revision = gm_diag
        .as_ref()
        .and_then(|g| g.get("revision"))
        .and_then(Value::as_u64)
        .unwrap_or(0);
    let gm_dropped = gm_diag
        .as_ref()
        .and_then(|g| g.get("dropped_frames"))
        .and_then(Value::as_u64)
        .unwrap_or(0);
    let gm_rejected = gm_diag
        .as_ref()
        .and_then(|g| g.get("rejected_keyframes"))
        .and_then(Value::as_u64)
        .unwrap_or(0);

    let (epoch_now, seq_now) = {
        let guard = state.cloud.lock();
        (guard.epoch, guard.map_sequence)
    };
    let etag = format!("\"e{epoch_now}-s{seq_now}-m{max_points}-r{gm_revision}-o{gm_opts}-l{gm_loops}\"");
    if if_none_match.as_deref() == Some(etag.as_str()) {
        let mut resp = Response::new(Body::empty());
        *resp.status_mut() = StatusCode::NOT_MODIFIED;
        set_header_str(&mut resp, "etag", &etag);
        return resp;
    }

    let (pts, total_points, epoch, seq, frame_id) = {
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
        (
            sampled,
            total,
            guard.epoch,
            guard.map_sequence,
            guard.map_frame_id.clone(),
        )
    };
    let final_etag =
        format!("\"e{epoch}-s{seq}-m{max_points}-r{gm_revision}-o{gm_opts}-l{gm_loops}\"");

    let meta = json!({
        "frame_id": frame_id,
        "epoch": epoch,
        "sequence": seq,
        "count": pts.len(),
        "total_points": total_points,
        "source": if state.backend.is_live_zenoh() { "zenoh_map_scene" } else { "gateway_cache" },
        "state": gm_state,
        "loops": gm_loops,
        "optimizations": gm_opts,
        "keyframes": gm_keyframes,
        "revision": gm_revision,
        "dropped_frames": gm_dropped,
        "rejected_keyframes": gm_rejected,
        "ts": unix_now_s(),
    });

    if format == "binary" {
        let frame_bytes = encode_pcld_v2_bytes(&pts, &frame_id, epoch, seq, unix_now_s(), 1)
            .map(|b| b.to_vec())
            .unwrap_or_default();
        let mut resp = binary_file_response(frame_bytes, "application/octet-stream", None);
        set_header_str(&mut resp, "etag", &final_etag);
        set_header_str(&mut resp, "x-lingtu-global-mapping", &meta.to_string());
        return resp;
    }

    let mut resp = json_response(
        StatusCode::OK,
        json!({
            "schema_version": 1,
            "ok": true,
            "frame_id": frame_id,
            "epoch": epoch,
            "sequence": seq,
            "count": pts.len(),
            "total_points": total_points,
            "global_mapping": meta,
            "layout": "xyz_rows",
            "points": pts,
            "ts": unix_now_s(),
        }),
    );
    set_header_str(&mut resp, "etag", &final_etag);
    resp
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

fn bounds_to_json(b: &LtMapBounds) -> Value {
    if b.enabled == 0 {
        return Value::Null;
    }
    json!({
        "min_x": b.min_x,
        "max_x": b.max_x,
        "min_y": b.min_y,
        "max_y": b.max_y,
        "min_z": b.min_z,
        "max_z": b.max_z,
    })
}

fn normalize_lexical(path: &Path) -> PathBuf {
    use std::path::Component;
    let mut out = PathBuf::new();
    for comp in path.components() {
        match comp {
            Component::CurDir => {}
            Component::ParentDir => {
                out.pop();
            }
            other => out.push(other.as_os_str()),
        }
    }
    out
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
    let import_root = env_nonempty(&["LINGTU_MAP_IMPORT_ROOT"])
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
    // Follow operator-mounted symlinks (e.g. USB/NAS mounts under the import root) while
    // still blocking `..` traversal and absolute paths outside the import root.
    let meta = fs::metadata(&candidate).map_err(|_| {
        (
            StatusCode::BAD_REQUEST,
            "source_not_found",
            "Source PCD file not found".to_owned(),
        )
    })?;
    if !meta.is_file() {
        return Err((
            StatusCode::BAD_REQUEST,
            "invalid_source_path",
            "Source path must be a regular .pcd file".to_owned(),
        ));
    }
    let canon_file = fs::canonicalize(&candidate).map_err(|_| {
        (
            StatusCode::BAD_REQUEST,
            "invalid_source_path",
            "Unable to resolve source PCD path".to_owned(),
        )
    })?;
    let logical_candidate = normalize_lexical(&candidate);
    let logical_root = normalize_lexical(&import_root);
    let inside_root = logical_candidate.starts_with(&canon_root)
        || logical_candidate.starts_with(&logical_root)
        || canon_file.starts_with(&canon_root);
    if !inside_root {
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
    let bounds_json = bounds_to_json(&bounds);

    let payload = match run_blocking_result("import_error", "import_pcd task", move || {
        let src_path = resolve_import_source_path(&src_raw, &maps_dir)?;
        if live_zenoh {
            let reply = mapd_query_sync(
                &backend,
                json!({
                    "action": "import_pcd",
                    "map_id": name_c,
                    "source_path": src_path.to_string_lossy(),
                    "voxel_size": voxel_size,
                    "bounds": bounds_json,
                }),
                "import_pcd request",
            )?;
            return if mapd_reply_ok(&reply) {
                Ok(reply)
            } else {
                let msg = reply
                    .get("message")
                    .and_then(Value::as_str)
                    .unwrap_or("mapd rejected import_pcd")
                    .to_owned();
                Err((StatusCode::CONFLICT, "import_rejected", msg))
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
        write_binary_xyz_pcd_atomic(&target_dir.join("map.pcd"), &filtered).map_err(|e| {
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
        let _ = write_bytes_atomic(
            &target_dir.join("metadata.json"),
            &serde_json::to_vec_pretty(&meta).unwrap_or_default(),
        );
        let entry = scan_map_entry(&target_dir, &name_c, read_active_map_file(&maps_dir).as_deref());
        Ok(json!({
            "schema_version": 1,
            "ok": true,
            "success": true,
            "name": name_c,
            "map_id": name_c,
            "point_count": filtered.len(),
            "message": "Map imported.",
            "map": entry,
            "ts": unix_now_s(),
        }))
    })
    .await
    {
        Ok(p) => p,
        Err(resp) => return resp,
    };
    state.emit_event("maps_changed", json!({"action": "import", "name": name}));
    json_response(StatusCode::OK, payload)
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
        let reply = match mapd_rpc(
            &state,
            json!({
                "action": "crop_pcd",
                "map_id": map_name,
                "bounds": bounds_to_json(&bounds),
                "invert": invert,
                "voxel_size": voxel_size,
            }),
            "crop_pcd request",
        )
        .await
        {
            Ok(r) => r,
            Err(resp) => return resp,
        };
        return if mapd_reply_ok(&reply) {
            let _ = state.reset_cloud_cache();
            state.emit_event("maps_changed", json!({"action": "crop", "name": map_name}));
            json_response(StatusCode::OK, reply)
        } else {
            json_response(StatusCode::BAD_REQUEST, reply)
        };
    }

    let name_c = map_name.clone();
    let (before, after) = match run_blocking_result("crop_error", "crop task", move || {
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
        write_binary_xyz_pcd_atomic(&pcd_path, &cropped).map_err(|e| {
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                "crop_failed",
                format!("Failed to write cropped map.pcd: {e}"),
            )
        })?;
        for stale in ["semantic_map.bin", "terrain_semantics.bin"] {
            let _ = fs::remove_file(dir.join(stale));
        }
        update_local_metadata(&dir, &name_c, |obj| {
            obj.insert("point_count".to_owned(), json!(cropped.len()));
            let next_epoch = obj
                .get("content_epoch")
                .and_then(Value::as_u64)
                .unwrap_or(1)
                .saturating_add(1);
            obj.insert("content_epoch".to_owned(), json!(next_epoch));
        });
        Ok((before, cropped.len()))
    })
    .await
    {
        Ok(v) => v,
        Err(resp) => return resp,
    };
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
        let mut cmd = body.clone();
        if let Some(obj) = cmd.as_object_mut() {
            obj.insert("action".to_owned(), Value::String("edit_octomap_voxels".to_owned()));
            obj.insert("map_id".to_owned(), Value::String(map_name.clone()));
        }
        let reply = match mapd_rpc(&state, cmd, "edit_octomap_voxels request").await {
            Ok(r) => r,
            Err(resp) => return resp,
        };
        let ok = reply.get("success").and_then(Value::as_bool).unwrap_or(false);
        return json_response(if ok { StatusCode::OK } else { StatusCode::BAD_REQUEST }, reply);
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

    let (edit, count) = match run_blocking_result("mark_zone_error", "mark_zone task", move || {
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
    .await
    {
        Ok(v) => v,
        Err(resp) => return resp,
    };
    json_response(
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
    )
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
        let reply = match mapd_rpc(
            &state,
            json!({
                "action": "preview_source_edits",
                "map_id": map_name,
                "expected_source_content_epoch": expected_epoch,
                "operations": operations,
            }),
            "preview_source_edits request",
        )
        .await
        {
            Ok(r) => r,
            Err(resp) => return resp,
        };
        let st = if mapd_reply_ok(&reply) { StatusCode::OK } else { StatusCode::BAD_REQUEST };
        return json_response(st, reply);
    }

    let name_c = map_name.clone();
    let (total, sampled_count, preview_pts) = match run_blocking_result(
        "edit_preview_error",
        "edit_preview task",
        move || {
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
    )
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
        let reply = match mapd_rpc(
            &state,
            json!({
                "action": "save_edited_source",
                "map_id": src_name,
                "new_map_id": target_name,
                "expected_source_content_epoch": expected_epoch,
                "operations": operations,
            }),
            "save_edited_source request",
        )
        .await
        {
            Ok(r) => r,
            Err(resp) => return resp,
        };
        return if mapd_reply_ok(&reply) {
            state.emit_event(
                "maps_changed",
                json!({"action": "save_as", "from": src_name, "name": target_name}),
            );
            json_response(StatusCode::OK, reply)
        } else {
            json_response(StatusCode::CONFLICT, reply)
        };
    }

    let src_c = src_name.clone();
    let dst_c = target_name.clone();
    let point_count = match run_blocking_result("save_as_error", "save_as task", move || {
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
    .await
    {
        Ok(c) => c,
        Err(resp) => return resp,
    };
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

#[derive(Debug, Deserialize)]
pub struct ValidatePlanRequest {
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: Option<f64>,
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
    if !req.x.is_finite()
        || !req.y.is_finite()
        || req.z.is_some_and(|v| !v.is_finite())
    {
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

    let z = match resolve_goal_z_for_map_async(&state, Some(&map_name), req.x, req.y, req.z).await {
        Ok(v) => v,
        Err(err) => return err.into_response(),
    };
    let backend = Arc::clone(&state.backend);
    let radius = req.acceptance_radius_m.unwrap_or(0.5);
    let timeout_s = req.timeout_s.unwrap_or(3.0).clamp(0.2, 15.0);
    let (x, y) = (req.x, req.y);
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
        let reply = match mapd_rpc(&state, cmd, "build_octomap_artifact request").await {
            Ok(r) => r,
            Err(resp) => return resp,
        };
        let ok = reply.get("success").and_then(Value::as_bool).unwrap_or(false);
        return json_response(if ok { StatusCode::OK } else { StatusCode::BAD_REQUEST }, reply);
    }

    let name_c = map_name.clone();
    let frame_c = frame_id.clone();
    if let Err(resp) = run_blocking_result("octomap_build_error", "build_octomap task", move || {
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
        update_local_metadata(&dir, &name_c, |obj| {
            obj.insert("octomap_resolution".to_owned(), json!(resolution));
            obj.insert("frame_id".to_owned(), Value::String(frame_c));
            obj.insert("octomap_built_at".to_owned(), Value::String(iso_now_utc()));
        });
        Ok(())
    })
    .await
    {
        return resp;
    }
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
        | "barrier_not_found"
        | "artifact_not_found"
        | "missing_artifact" => StatusCode::NOT_FOUND,
        "content_epoch_conflict"
        | "source_epoch_mismatch"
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

fn read_local_content_epoch(dir: &Path, meta: &Value) -> i64 {
    if let Ok(raw) = fs::read_to_string(dir.join(".content_epoch")) {
        if let Ok(ep) = raw.trim().parse::<i64>() {
            if ep > 0 {
                return ep;
            }
        }
    }
    meta.get("content_epoch")
        .and_then(Value::as_i64)
        .filter(|&e| e > 0)
        .unwrap_or(1)
}

fn read_local_map_identity(dir: &Path) -> (i64, String) {
    let meta: Value = fs::read_to_string(dir.join("metadata.json"))
        .ok()
        .and_then(|s| serde_json::from_str(&s).ok())
        .unwrap_or_else(|| json!({}));
    let epoch = read_local_content_epoch(dir, &meta);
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
) -> Result<(i64, String), HttpErr> {
    if backend.is_live_zenoh() {
        let reply = mapd_query_sync(
            backend,
            json!({"action": "get_record", "map_id": map_name}),
            "get_record",
        )?;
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
) -> Result<Option<String>, HttpErr> {
    if backend.is_live_zenoh() {
        let reply = mapd_query_sync(backend, json!({"action": "get_active_map"}), "get_active_map")?;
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
        return Ok(extract_active_map_from_reply(&reply));
    }
    Ok(cached.or_else(|| read_active_map_file(maps_dir)))
}

const STREAM_CHUNK_BYTES: usize = 64 * 1024;

async fn open_stream_file_response(
    path: &Path,
    content_type: &'static str,
    filename: Option<&str>,
) -> Result<Response, HttpErr> {
    let file = tokio::fs::File::open(path).await.map_err(|e| {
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
                format!("Failed to open artifact: {e}"),
            )
        }
    })?;
    let meta = file.metadata().await.map_err(|e| {
        (
            StatusCode::INTERNAL_SERVER_ERROR,
            "artifact_read_failed",
            format!("Failed to stat artifact: {e}"),
        )
    })?;
    if !meta.is_file() {
        return Err((
            StatusCode::NOT_FOUND,
            "artifact_not_found",
            "Requested map artifact was not found".to_owned(),
        ));
    }
    let len = meta.len();
    let stream = try_unfold(file, |mut f| async move {
        let mut buf = vec![0u8; STREAM_CHUNK_BYTES];
        match f.read(&mut buf).await {
            Ok(0) => Ok(None),
            Ok(n) => {
                buf.truncate(n);
                Ok::<_, std::io::Error>(Some((Bytes::from(buf), f)))
            }
            Err(e) => Err(e),
        }
    });
    let mut resp = Response::new(Body::from_stream(stream));
    *resp.status_mut() = StatusCode::OK;
    resp.headers_mut()
        .insert(header::CONTENT_TYPE, HeaderValue::from_static(content_type));
    resp.headers_mut()
        .insert(header::CONTENT_LENGTH, HeaderValue::from(len));
    resp.headers_mut()
        .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    if let Some(name) = filename {
        if let Ok(hdr) = HeaderValue::from_str(&format!("attachment; filename=\"{name}\"")) {
            resp.headers_mut().insert(header::CONTENT_DISPOSITION, hdr);
        }
    }
    Ok(resp)
}

async fn forward_mapd_query(state: &GatewayState, cmd: Value, op_label: &str) -> Response {
    if !state.backend.is_live_zenoh() {
        return error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "mapd_unavailable",
            format!("Native mapd is required for {op_label}"),
        );
    }
    match mapd_rpc(state, cmd, op_label).await {
        Ok(reply) => {
            let ok = reply.get("success").and_then(Value::as_bool) == Some(true);
            json_response(if ok { StatusCode::OK } else { mapd_error_status(&reply) }, reply)
        }
        Err(resp) => resp,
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
    let (path, filename, content_epoch, frame_id) = match run_blocking_result(
        "artifact_error",
        "map.pcd lookup",
        move || {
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
            Ok((path, filename, content_epoch, frame_id))
        },
    )
    .await
    {
        Ok(v) => v,
        Err(resp) => return resp,
    };
    let mut resp = match open_stream_file_response(&path, "application/octet-stream", Some(filename))
        .await
    {
        Ok(r) => r,
        Err((st, code, msg)) => return error_response(st, code, msg),
    };
    set_map_identity_headers(&mut resp, &map_name, content_epoch, &frame_id);
    if requested_epoch.as_deref() == Some(content_epoch.to_string().as_str()) {
        resp.headers_mut().insert(
            header::CACHE_CONTROL,
            HeaderValue::from_static("private, max-age=31536000, immutable"),
        );
    }
    resp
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
    let octo_path = dir.join("octomap.ot");
    let backend = Arc::clone(&state.backend);
    let name_c = map_name.clone();
    let (content_epoch, frame_id) = match run_blocking_result(
        "artifact_error",
        "octomap.ot lookup",
        move || query_authoritative_map_identity(&backend, &dir, &name_c),
    )
    .await
    {
        Ok(v) => v,
        Err(resp) => return resp,
    };
    let mut resp = match open_stream_file_response(
        &octo_path,
        "application/octet-stream",
        Some("octomap.ot"),
    )
    .await
    {
        Ok(r) => r,
        Err((st, code, msg)) => return error_response(st, code, msg),
    };
    set_map_identity_headers(&mut resp, &map_name, content_epoch, &frame_id);
    resp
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
    let path = match run_blocking_result("artifact_error", "source PCD lookup", move || {
        for rel in ["capture/source.pcd", "capture/map.pcd", "source.pcd", "map.pcd"] {
            let p = root.join(rel);
            if p.is_file() {
                return Ok(p);
            }
        }
        Err((
            StatusCode::NOT_FOUND,
            "source_pcd_not_found",
            "Saved source PCD not found for operation".to_owned(),
        ))
    })
    .await
    {
        Ok(p) => p,
        Err(resp) => return resp,
    };
    let mut resp = match open_stream_file_response(
        &path,
        "application/octet-stream",
        Some("source.pcd"),
    )
    .await
    {
        Ok(r) => r,
        Err((st, code, msg)) => return error_response(st, code, msg),
    };
    set_header_str(&mut resp, "x-lingtu-operation-id", &operation_id);
    resp
}

const DEFAULT_PREVIEW_VOXEL_M: f64 = 0.05;

fn resolve_saved_map_pcd_path(maps_dir: &Path, map_name: &str) -> Result<(PathBuf, PathBuf), HttpErr> {
    if !is_safe_map_name(map_name) || map_name == "operations" {
        return Err((
            StatusCode::BAD_REQUEST,
            "invalid_map_name",
            "Invalid map name".to_owned(),
        ));
    }
    let canon_root = fs::canonicalize(maps_dir).map_err(|_| {
        (
            StatusCode::NOT_FOUND,
            "map_not_found",
            format!("Map '{map_name}' not found"),
        )
    })?;
    let candidate_dir = maps_dir.join(map_name);
    if !candidate_dir.exists() {
        return Err((
            StatusCode::NOT_FOUND,
            "map_not_found",
            format!("Map '{map_name}' not found"),
        ));
    }
    let canon_dir = fs::canonicalize(&candidate_dir).map_err(|_| {
        (
            StatusCode::NOT_FOUND,
            "map_not_found",
            format!("Map '{map_name}' not found"),
        )
    })?;
    if !canon_dir.is_dir() || !canon_dir.starts_with(&canon_root) || canon_dir == canon_root {
        return Err((
            StatusCode::BAD_REQUEST,
            "invalid_map_name",
            "Map path escapes maps directory".to_owned(),
        ));
    }
    let preview_candidate = canon_dir.join("preview.pcd");
    let map_candidate = canon_dir.join("map.pcd");
    let chosen = if fs::metadata(&preview_candidate).is_ok_and(|m| m.is_file() && m.len() > 0) {
        preview_candidate
    } else if fs::metadata(&map_candidate).is_ok_and(|m| m.is_file() && m.len() > 0) {
        map_candidate
    } else {
        return Err((
            StatusCode::NOT_FOUND,
            "artifact_not_found",
            format!("Saved map '{map_name}' has no point cloud file"),
        ));
    };
    let canon_pcd = fs::canonicalize(&chosen).map_err(|_| {
        (
            StatusCode::NOT_FOUND,
            "artifact_not_found",
            format!("Saved map '{map_name}' point cloud unavailable"),
        )
    })?;
    if !canon_pcd.is_file() || !canon_pcd.starts_with(&canon_dir) {
        return Err((
            StatusCode::BAD_REQUEST,
            "invalid_map_name",
            "Map point cloud path escapes map directory".to_owned(),
        ));
    }
    Ok((canon_dir, canon_pcd))
}

fn load_disk_map_preview(
    maps_dir: &Path,
    map_name: &str,
    max_points: usize,
    voxel_size_m: f64,
    cache: &Arc<Mutex<MapPreviewLruCache>>,
) -> Result<(Arc<Vec<[f32; 3]>>, u64, i64, String, bool), HttpErr> {
    load_disk_map_preview_for_identity(maps_dir, map_name, max_points, voxel_size_m, None, cache)
}

fn load_disk_map_preview_for_identity(
    maps_dir: &Path,
    map_name: &str,
    max_points: usize,
    voxel_size_m: f64,
    authoritative: Option<(i64, String)>,
    cache: &Arc<Mutex<MapPreviewLruCache>>,
) -> Result<(Arc<Vec<[f32; 3]>>, u64, i64, String, bool), HttpErr> {
    let (canon_dir, canon_pcd) = resolve_saved_map_pcd_path(maps_dir, map_name)?;
    let meta = fs::metadata(&canon_pcd).map_err(|e| {
        (
            StatusCode::INTERNAL_SERVER_ERROR,
            "map_preview_io_error",
            format!("Failed to stat saved map point cloud: {e}"),
        )
    })?;
    let file_len = meta.len();
    let mtime_ns = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let (content_epoch, frame_id) =
        authoritative.unwrap_or_else(|| read_local_map_identity(&canon_dir));
    let clamped_voxel = if voxel_size_m.is_finite() && voxel_size_m > 0.0 {
        voxel_size_m.clamp(0.01, 2.0)
    } else {
        DEFAULT_PREVIEW_VOXEL_M
    };
    let voxel_mm = (clamped_voxel * 1000.0).round() as u32;
    let key = MapPreviewCacheKey {
        map_name: map_name.to_owned(),
        content_epoch,
        max_points,
        voxel_mm,
        file_len,
        mtime_ns,
    };
    if let Some(hit) = cache.lock().get(&key) {
        return Ok((
            hit.points,
            hit.total_points,
            hit.content_epoch,
            hit.frame_id,
            true,
        ));
    }

    let load_cap = max_points.saturating_mul(4).clamp(max_points, 1_000_000) as u64;
    let sampled = load_pcd_sampled_file(&canon_pcd, load_cap).map_err(|e| {
        (
            StatusCode::UNPROCESSABLE_ENTITY,
            "map_preview_parse_error",
            format!("Failed to parse saved map point cloud: {e}"),
        )
    })?;
    let total_points = sampled.total_points.max(sampled.points.len() as u64);

    let mut filtered = if sampled.points.is_empty() {
        Vec::new()
    } else {
        filter_pcd_points(
            &sampled.points,
            &LtMapPcdFilterOptions {
                voxel_size: clamped_voxel,
                ..Default::default()
            },
        )
    };

    if filtered.len() > max_points {
        let ratio = (filtered.len() as f64 / max_points as f64).sqrt();
        let widened_voxel = (clamped_voxel * ratio * 1.15).clamp(clamped_voxel, 5.0);
        if widened_voxel > clamped_voxel + 1e-4 {
            filtered = filter_pcd_points(
                &filtered,
                &LtMapPcdFilterOptions {
                    voxel_size: widened_voxel,
                    ..Default::default()
                },
            );
        }
    }

    let rows: Vec<[f32; 3]> = if filtered.len() > max_points {
        let step = (filtered.len() as f64) / (max_points as f64);
        let mut out = Vec::with_capacity(max_points);
        for i in 0..max_points {
            let idx = ((i as f64) * step).floor() as usize;
            if let Some(p) = filtered.get(idx) {
                out.push([p.x, p.y, p.z]);
            }
        }
        out
    } else {
        filtered.into_iter().map(|p| [p.x, p.y, p.z]).collect()
    };

    let points = Arc::new(rows);
    cache.lock().insert(
        key,
        MapPreviewCacheEntry {
            points: Arc::clone(&points),
            total_points,
            content_epoch,
            frame_id: frame_id.clone(),
        },
    );
    Ok((points, total_points, content_epoch, frame_id, false))
}

fn render_map_points_response(
    map_name: &str,
    rows: &[[f32; 3]],
    total_points: u64,
    content_epoch: i64,
    frame_id: &str,
    format: &str,
    source: &str,
    is_active: bool,
    cache_hit: bool,
    scene_epoch: u32,
    scene_seq: u32,
) -> Response {
    let count = rows.len();
    if format == "binary" {
        let bytes = encode_pcld_v2_bytes(rows, frame_id, scene_epoch, scene_seq, unix_now_s(), 1)
            .map(|b| b.to_vec())
            .unwrap_or_default();
        let mut resp = binary_file_response(bytes, "application/octet-stream", None);
        set_map_identity_headers(&mut resp, map_name, content_epoch, frame_id);
        set_header_str(&mut resp, "x-lingtu-points-source", source);
        set_header_str(
            &mut resp,
            "x-lingtu-preview-cache",
            if cache_hit { "hit" } else { "miss" },
        );
        return resp;
    }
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
            "epoch": scene_epoch,
            "sequence": scene_seq,
            "stamp_s": now,
            "stream_kind": "map",
            "source": source,
            "is_active": is_active,
            "read_only": !is_active,
            "cache_hit": cache_hit,
            "count": count,
            "total_points": total_points,
            "points": rows,
            "ts": now,
        }),
    )
}

fn parse_map_points_query(uri: &http::Uri) -> (usize, f64, String) {
    let q = parse_query_map(uri);
    let max_points = q
        .get("max_points")
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(30_000)
        .clamp(1, 250_000);
    let voxel_size_m = q
        .get("voxel_size")
        .and_then(|s| s.parse::<f64>().ok())
        .unwrap_or(DEFAULT_PREVIEW_VOXEL_M);
    let format = q
        .get("format")
        .map(String::as_str)
        .unwrap_or("json")
        .to_owned();
    (max_points, voxel_size_m, format)
}

pub async fn get_saved_map_preview(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    req: Request,
) -> Response {
    let map_name = name.trim().to_owned();
    if let Err(resp) = map_dir_checked(&state, &map_name) {
        return resp;
    }
    let (max_points, voxel_size_m, format) = parse_map_points_query(req.uri());

    let (scene_epoch, scene_seq) = {
        let g = state.cloud.lock();
        (g.epoch, g.map_sequence)
    };
    let maps_dir = state.config.maps_dir.clone();
    let preview_cache = Arc::clone(&state.map_preview_cache);
    let name_c = map_name.clone();
    let (points, total_points, content_epoch, frame_id, cache_hit) = match run_blocking_result(
        "map_preview_error",
        "saved map preview",
        move || load_disk_map_preview(&maps_dir, &name_c, max_points, voxel_size_m, &preview_cache),
    )
    .await
    {
        Ok(v) => v,
        Err(resp) => return resp,
    };
    let active_map = state.telemetry.read().map_runtime.active_map_id.clone();
    let is_active = active_map.as_deref() == Some(map_name.as_str());
    render_map_points_response(
        &map_name,
        &points,
        total_points,
        content_epoch,
        &frame_id,
        &format,
        "disk_preview",
        is_active,
        cache_hit,
        scene_epoch,
        scene_seq,
    )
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
    let (max_points, voxel_size_m, format) = parse_map_points_query(req.uri());

    let (scene_epoch_before, scene_seq_before) = {
        let g = state.cloud.lock();
        (g.epoch, g.map_sequence)
    };
    let cached_active = state.telemetry.read().map_runtime.active_map_id.clone();
    let maps_dir = state.config.maps_dir.clone();
    let backend = Arc::clone(&state.backend);
    let preview_cache = Arc::clone(&state.map_preview_cache);
    let name_c = map_name.clone();

    let (rows, total_points, content_epoch, frame_id, is_active, cache_hit, source) = match run_blocking_result(
        "map_points_error",
        "saved map points",
        move || {
            let active_before =
                query_authoritative_active_map(&backend, cached_active.clone(), &maps_dir)?;
            if active_before.as_deref() != Some(name_c.as_str()) {
                let (pts, total, epoch, fid, hit) = load_disk_map_preview(
                    &maps_dir,
                    &name_c,
                    max_points,
                    voxel_size_m,
                    &preview_cache,
                )?;
                return Ok((pts, total, epoch, fid, false, hit, "disk_preview"));
            }

            // Serve active map points from Gateway's local MapPreviewLruCache keyed by
            // (map_id, content_epoch) instead of shipping multi-MB JSON over Zenoh RPC.
            if resolve_saved_map_pcd_path(&maps_dir, &name_c).is_ok() {
                let (auth_epoch, auth_frame) = query_authoritative_map_identity(
                    &backend,
                    &maps_dir.join(&name_c),
                    &name_c,
                )?;
                let (pts, total, epoch, fid, hit) = load_disk_map_preview_for_identity(
                    &maps_dir,
                    &name_c,
                    max_points,
                    voxel_size_m,
                    Some((auth_epoch, auth_frame)),
                    &preview_cache,
                )?;
                let active_after =
                    query_authoritative_active_map(&backend, cached_active, &maps_dir)?;
                if active_after.as_deref() != Some(name_c.as_str()) {
                    return Err((
                        StatusCode::CONFLICT,
                        "active_map_changed",
                        "Active map changed while loading saved map points; retry".to_owned(),
                    ));
                }
                return Ok((pts, total, epoch, fid, true, hit, "gateway_cache"));
            }

            let reply = mapd_query_sync(
                &backend,
                json!({
                    "action": "get_map_points",
                    "map_id": name_c,
                    "max_points": max_points,
                }),
                "get_map_points",
            )?;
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

            Ok((Arc::new(rows), total, epoch, raw_frame.to_owned(), true, false, "mapd"))
        },
    )
    .await
    {
        Ok(v) => v,
        Err(resp) => return resp,
    };

    let (scene_epoch_after, scene_seq_after) = {
        let g = state.cloud.lock();
        (g.epoch, g.map_sequence)
    };
    if is_active && scene_epoch_after != scene_epoch_before {
        return error_response(
            StatusCode::CONFLICT,
            "scene_changed",
            "Map scene changed while saved map points were loading; retry",
        );
    }
    render_map_points_response(
        &map_name,
        &rows,
        total_points,
        content_epoch,
        &frame_id,
        &format,
        source,
        is_active,
        cache_hit,
        scene_epoch_after,
        scene_seq_after.max(scene_seq_before),
    )
}

fn chunk_error(st: StatusCode, code: &str, msg: &str) -> Response {
    json_response(
        st,
        json!({
            "ok": false,
            "error": code,
            "code": code,
            "reason_code": code,
            "message": msg,
            "detail": {"reason_code": code, "message": msg},
        }),
    )
}

fn le_u32(buf: &[u8], off: usize) -> u32 {
    u32::from_le_bytes(buf[off..off + 4].try_into().unwrap())
}

fn le_u64(buf: &[u8], off: usize) -> u64 {
    u64::from_le_bytes(buf[off..off + 8].try_into().unwrap())
}

fn le_i64(buf: &[u8], off: usize) -> i64 {
    i64::from_le_bytes(buf[off..off + 8].try_into().unwrap())
}

fn le_f32(buf: &[u8], off: usize) -> f32 {
    f32::from_le_bytes(buf[off..off + 4].try_into().unwrap())
}

fn pcd_file_stamp(path: &Path) -> Option<(u64, i64)> {
    let meta = fs::metadata(path).ok()?;
    let modified = meta.modified().ok()?;
    let mtime_ns = match modified.duration_since(UNIX_EPOCH) {
        Ok(dur) => dur.as_nanos().min(i64::MAX as u128) as i64,
        Err(err) => -(err.duration().as_nanos().min(i64::MAX as u128) as i64),
    };
    Some((meta.len(), mtime_ns))
}

/// Serve `<map>/.chunks` tiles (written by mapd/slamd for large maps) around a focus.
/// A 404 `chunks_not_available` tells the dashboard to fall back to `/pcd`.
pub async fn get_map_chunks(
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
    let num = |k: &str, d: f64| q.get(k).and_then(|s| s.parse::<f64>().ok()).unwrap_or(d);
    let (center_x, center_y, radius_raw) = (num("x", 0.0), num("y", 0.0), num("radius", 30.0));
    if !center_x.is_finite() || !center_y.is_finite() || !radius_raw.is_finite() {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_chunk_query",
            "Chunk query coordinates must be finite",
        );
    }
    let radius_m = radius_raw.clamp(1.0, 200.0);
    let max_points = q
        .get("max_points")
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(60_000)
        .clamp(1, 200_000);
    let want_json = q.get("format").map(|s| s.trim()) == Some("json");

    let name_c = map_name.clone();
    let res = tokio::task::spawn_blocking(move || {
        let chunks_dir = dir.join(".chunks");
        let Ok(manifest) = fs::read(chunks_dir.join("manifest.bin")) else {
            return Err("chunks_not_available");
        };
        if manifest.len() < 72
            || manifest[0..8] != MANIFEST_MAGIC
            || le_u32(&manifest, 8) != MANIFEST_VERSION
        {
            return Err("chunks_unreadable");
        }
        let tile_count = le_u32(&manifest, 12) as usize;
        let stored_pcd_size = le_u64(&manifest, 16);
        let stored_pcd_mtime = le_i64(&manifest, 24);
        if let Some((pcd_size, pcd_mtime_ns)) = pcd_file_stamp(&dir.join("map.pcd")) {
            if stored_pcd_size != pcd_size || stored_pcd_mtime != pcd_mtime_ns {
                return Err("chunks_not_available");
            }
        }
        let total_points = le_u64(&manifest, 32);
        let chunk_size_m = le_f32(&manifest, 40) as f64;
        if !chunk_size_m.is_finite() || chunk_size_m <= 0.0 {
            return Err("chunks_unreadable");
        }
        let bounds: Vec<f64> = (0..6).map(|i| le_f32(&manifest, 44 + i * 4) as f64).collect();
        let cell = |v: f64| (v / chunk_size_m).floor() as i32;
        let (min_cx, max_cx) = (cell(center_x - radius_m), cell(center_x + radius_m));
        let (min_cy, max_cy) = (cell(center_y - radius_m), cell(center_y + radius_m));

        let mut tiles = Vec::new();
        let mut matched_tile_points: u64 = 0;
        for rec in manifest[72..].chunks_exact(16).take(tile_count) {
            let cx = le_u32(rec, 0) as i32;
            let cy = le_u32(rec, 4) as i32;
            let pt_count = le_u32(rec, 8);
            if pt_count > 0 && (min_cx..=max_cx).contains(&cx) && (min_cy..=max_cy).contains(&cy) {
                tiles.push((cx, cy));
                matched_tile_points = matched_tile_points.saturating_add(u64::from(pt_count));
            }
        }

        // Compute stride upfront from manifest counts and stream tiles through a single 64 KiB
        // buffer so large maps use < 1 MB RAM instead of materializing all points in memory.
        let matched_cap = matched_tile_points.min(usize::MAX as u64) as usize;
        let stride = matched_cap.div_ceil(max_points).max(1);
        let radius_sq = (radius_m * radius_m) as f32;
        let (fx, fy) = (center_x as f32, center_y as f32);
        let mut emitted: Vec<[f32; 4]> = Vec::with_capacity(max_points.min(matched_cap));
        let mut in_radius_seen: usize = 0;
        let mut buf = vec![0u8; STREAM_CHUNK_BYTES];
        for &(cx, cy) in &tiles {
            let Ok(mut file) = fs::File::open(chunks_dir.join(format!("c_{cx}_{cy}.bin"))) else {
                continue;
            };
            let mut carry = 0usize;
            loop {
                let Ok(n) = file.read(&mut buf[carry..]) else {
                    break;
                };
                if n == 0 {
                    break;
                }
                let total_bytes = carry + n;
                let aligned = total_bytes - (total_bytes % 16);
                for p in buf[..aligned].chunks_exact(16) {
                    let pt = [le_f32(p, 0), le_f32(p, 4), le_f32(p, 8), le_f32(p, 12)];
                    let (dx, dy) = (pt[0] - fx, pt[1] - fy);
                    if dx * dx + dy * dy <= radius_sq {
                        if in_radius_seen % stride == 0 && emitted.len() < max_points {
                            emitted.push(pt);
                        }
                        in_radius_seen += 1;
                    }
                }
                carry = total_bytes - aligned;
                if carry > 0 {
                    buf.copy_within(aligned..total_bytes, 0);
                }
            }
        }
        let (_, frame_id) = read_local_map_identity(&dir);
        let meta = json!({
            "name": name_c,
            "chunked": true,
            "center": {"x": center_x, "y": center_y},
            "radius_m": radius_m,
            "chunk_size_m": chunk_size_m,
            "total_map_points": total_points,
            "bounds": {"min": &bounds[0..3], "max": &bounds[3..6]},
            "tiles_loaded": tiles.len(),
            "count": emitted.len(),
            "stride": stride,
        });
        Ok((emitted, meta, frame_id))
    })
    .await;

    match res {
        Ok(Ok((pts, meta, frame_id))) => {
            if want_json {
                let rows: Vec<[f64; 3]> = pts
                    .iter()
                    .map(|p| [0, 1, 2].map(|i| ((p[i] as f64) * 1000.0).round() / 1000.0))
                    .collect();
                let mut obj = meta.as_object().cloned().unwrap_or_default();
                obj.insert("schema_version".to_owned(), json!(1));
                obj.insert("ok".to_owned(), json!(true));
                obj.insert("points".to_owned(), json!(rows));
                obj.insert("ts".to_owned(), json!(unix_now_s()));
                return json_response(StatusCode::OK, Value::Object(obj));
            }
            let bin: Vec<u8> = pts.iter().flatten().flat_map(|v| v.to_le_bytes()).collect();
            let mut resp = binary_file_response(bin, "application/octet-stream", None);
            set_header_str(&mut resp, "x-lingtu-map-chunks", &meta.to_string());
            set_header_str(&mut resp, "x-lingtu-frame-id", &frame_id);
            resp
        }
        Ok(Err("chunks_not_available")) => chunk_error(
            StatusCode::NOT_FOUND,
            "chunks_not_available",
            "Spatial chunks are not built for this map yet.",
        ),
        Ok(Err(code)) => chunk_error(
            StatusCode::INTERNAL_SERVER_ERROR,
            code,
            "Spatial chunk manifest is invalid",
        ),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "map_chunks_error",
            format!("map chunks lookup failed: {err}"),
        ),
    }
}

struct Minimap {
    png: Vec<u8>,
    width: usize,
    height: usize,
    resolution_m: f64,
    origin_x: f64,
    origin_y: f64,
    floor_z: f64,
    obstacle_z_min: f64,
    obstacle_z_max: f64,
    rendered_points: usize,
    bounds_min: [f64; 3],
    bounds_max: [f64; 3],
}

/// Top-down raster matching `src/gateway/maps/minimap.py` (x right, y up, top-left pixel).
fn render_minimap(
    points: &[[f64; 3]],
    resolution_m: f64,
    max_dim: usize,
    z_min: Option<f64>,
    z_max: Option<f64>,
) -> Minimap {
    const BG: [u8; 4] = [15, 23, 42, 255];
    const GROUND: [u8; 4] = [35, 49, 71, 255];
    const GROUND_DENSE: [u8; 4] = [47, 65, 92, 255];
    const HALO: [u8; 4] = [94, 114, 140, 255];
    const OBSTACLE: [u8; 4] = [214, 226, 240, 255];
    const OBSTACLE_DENSE: [u8; 4] = [248, 250, 252, 255];

    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for p in points {
        for i in 0..3 {
            lo[i] = lo[i].min(p[i]);
            hi[i] = hi[i].max(p[i]);
        }
    }
    if points.is_empty() {
        (lo, hi) = ([-5.0, -5.0, 0.0], [5.0, 5.0, 0.0]);
    }
    let mut zs: Vec<f64> = points.iter().map(|p| p[2]).collect();
    let floor_z = if zs.is_empty() {
        0.0
    } else {
        let k = zs.len() / 10;
        *zs.select_nth_unstable_by(k, f64::total_cmp).1
    };
    let obs_lo = z_min.unwrap_or(floor_z + 0.22);
    let obs_hi = z_max.unwrap_or(floor_z + 1.80);

    // Estimate ground elevation per 2 m XY tile (10th percentile) so multi-floor upper levels
    // remain visible and sloped outdoor terrain renders as ground instead of solid white.
    const TILE_SIZE_M: f64 = 2.0;
    const MIN_TILE_SAMPLES: usize = 8;
    const FLOOR_JUMP_MAX_M: f64 = 1.0;

    let tile_coord = |x: f64, y: f64| -> (i32, i32) {
        (
            ((x - lo[0]) / TILE_SIZE_M).floor() as i32,
            ((y - lo[1]) / TILE_SIZE_M).floor() as i32,
        )
    };
    let mut tile_buckets: HashMap<(i32, i32), Vec<f64>> = HashMap::new();
    for p in points {
        tile_buckets.entry(tile_coord(p[0], p[1])).or_default().push(p[2]);
    }
    let mut tile_floors: HashMap<(i32, i32), f64> = HashMap::with_capacity(tile_buckets.len());
    let mut scratch: Vec<f64> = Vec::new();
    for (&(tx, ty), bucket) in &tile_buckets {
        scratch.clear();
        if bucket.len() >= MIN_TILE_SAMPLES {
            scratch.extend_from_slice(bucket);
        } else {
            for dx in -1..=1 {
                for dy in -1..=1 {
                    if let Some(nb) = tile_buckets.get(&(tx + dx, ty + dy)) {
                        scratch.extend_from_slice(nb);
                    }
                }
            }
        }
        let lf = if scratch.is_empty() {
            floor_z
        } else {
            let k = scratch.len() / 10;
            *scratch.select_nth_unstable_by(k, f64::total_cmp).1
        };
        tile_floors.insert((tx, ty), lf);
    }

    let local_floor_at = |x: f64, y: f64| -> f64 {
        let self_tile = tile_coord(x, y);
        let self_z = tile_floors.get(&self_tile).copied().unwrap_or(floor_z);
        let u = (x - lo[0]) / TILE_SIZE_M - 0.5;
        let v = (y - lo[1]) / TILE_SIZE_M - 0.5;
        let bx = u.floor() as i32;
        let by = v.floor() as i32;
        let fx = (u - bx as f64).clamp(0.0, 1.0);
        let fy = (v - by as f64).clamp(0.0, 1.0);
        let corners = [
            ((bx, by), (1.0 - fx) * (1.0 - fy)),
            ((bx + 1, by), fx * (1.0 - fy)),
            ((bx, by + 1), (1.0 - fx) * fy),
            ((bx + 1, by + 1), fx * fy),
        ];
        let mut w_sum = 0.0;
        let mut z_sum = 0.0;
        for (key, w) in corners {
            if let Some(&cz) = tile_floors.get(&key) {
                if (cz - self_z).abs() <= FLOOR_JUMP_MAX_M {
                    w_sum += w;
                    z_sum += w * cz;
                }
            }
        }
        if w_sum > 1e-6 { z_sum / w_sum } else { self_z }
    };

    let pad = (resolution_m * 4.0).max(0.5);
    let span_x = (hi[0] - lo[0] + 2.0 * pad).max(resolution_m * 4.0);
    let span_y = (hi[1] - lo[1] + 2.0 * pad).max(resolution_m * 4.0);
    let res = resolution_m
        .max(span_x / max_dim as f64)
        .max(span_y / max_dim as f64);
    let width = ((span_x / res).ceil() as usize).clamp(1, max_dim);
    let height = ((span_y / res).ceil() as usize).clamp(1, max_dim);
    let (origin_x, origin_y) = (lo[0] - pad, lo[1] - pad);

    let mut ground = vec![0u8; width * height];
    let mut obstacle = vec![0u8; width * height];
    let mut rendered = 0usize;
    for p in points {
        let px = (((p[0] - origin_x) / res) as isize).clamp(0, width as isize - 1) as usize;
        let row = (((p[1] - origin_y) / res) as isize).clamp(0, height as isize - 1) as usize;
        let idx = (height - 1 - row) * width + px;
        let lf = local_floor_at(p[0], p[1]);
        let p_obs_lo = z_min.unwrap_or(lf + 0.22);
        let p_obs_hi = z_max.unwrap_or(lf + 1.80);
        let p_gnd_lo = lf - 0.20;
        let p_gnd_hi = p_obs_lo.min(lf + 0.22);
        if (p_obs_lo..=p_obs_hi).contains(&p[2]) {
            obstacle[idx] = obstacle[idx].saturating_add(1);
            rendered += 1;
        } else if (p_gnd_lo..=p_gnd_hi).contains(&p[2]) {
            ground[idx] = ground[idx].saturating_add(1);
            rendered += 1;
        }
    }

    let mut rgba = Vec::with_capacity(width * height * 4);
    for i in 0..width * height {
        let c = match (obstacle[i], ground[i]) {
            (o, _) if o >= 3 => OBSTACLE_DENSE,
            (o, _) if o > 0 => OBSTACLE,
            (_, g) if g >= 3 => GROUND_DENSE,
            (_, g) if g > 0 => GROUND,
            _ => BG,
        };
        rgba.extend_from_slice(&c);
    }
    for y in 0..height {
        for x in 0..width {
            if obstacle[y * width + x] == 0 {
                continue;
            }
            for (dy, dx) in [(-1isize, 0isize), (1, 0), (0, -1), (0, 1)] {
                let (ny, nx) = (y as isize + dy, x as isize + dx);
                if ny < 0 || nx < 0 || ny >= height as isize || nx >= width as isize {
                    continue;
                }
                let n = ny as usize * width + nx as usize;
                if obstacle[n] == 0 && ground[n] == 0 {
                    rgba[n * 4..n * 4 + 4].copy_from_slice(&HALO);
                }
            }
        }
    }

    Minimap {
        png: crate::png::encode_rgba(width, height, &rgba),
        width,
        height,
        resolution_m: res,
        origin_x,
        origin_y,
        floor_z,
        obstacle_z_min: obs_lo,
        obstacle_z_max: obs_hi,
        rendered_points: rendered,
        bounds_min: lo,
        bounds_max: hi,
    }
}

/// Mobile tap-to-navigate raster rendered from mapd's saved-map points.
pub async fn get_map_minimap(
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
            "Native mapd is required for minimap",
        );
    }
    let q = parse_query_map(req.uri());
    let as_json = q.get("format").map(|s| s.trim()) == Some("json");
    let f64_q = |k: &str| q.get(k).and_then(|s| s.trim().parse::<f64>().ok());
    let resolution_m = f64_q("resolution_m").unwrap_or(0.10);
    let max_dim = q
        .get("max_dim")
        .and_then(|s| s.trim().parse::<usize>().ok())
        .unwrap_or(512);
    let (z_min, z_max) = (f64_q("z_min"), f64_q("z_max"));
    let expected_epoch = q.get("content_epoch").and_then(|s| s.trim().parse::<i64>().ok());
    if !(0.05..=0.50).contains(&resolution_m)
        || !(64..=1024).contains(&max_dim)
        || matches!((z_min, z_max), (Some(lo), Some(hi)) if lo >= hi)
    {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_minimap_query",
            "resolution_m in [0.05, 0.50], max_dim in [64, 1024], z_min < z_max",
        );
    }

    let backend = Arc::clone(&state.backend);
    let maps_dir = state.config.maps_dir.clone();
    let preview_cache = Arc::clone(&state.map_preview_cache);
    let name_c = map_name.clone();
    let (png_bytes, meta, epoch, frame_id) = match run_blocking_result(
        "minimap_error",
        "minimap render",
        move || {
            let (pts, total, epoch, frame) = if resolve_saved_map_pcd_path(&maps_dir, &name_c).is_ok()
            {
                let (epoch, frame) = query_authoritative_map_identity(
                    &backend,
                    &maps_dir.join(&name_c),
                    &name_c,
                )?;
                if expected_epoch.is_some_and(|e| e != epoch) {
                    return Err((
                        StatusCode::CONFLICT,
                        "minimap_epoch_mismatch",
                        "Saved map minimap content changed; refresh the map list".to_owned(),
                    ));
                }
                let (cached_pts, total, ep, fid, _hit) = load_disk_map_preview_for_identity(
                    &maps_dir,
                    &name_c,
                    60_000,
                    DEFAULT_PREVIEW_VOXEL_M,
                    Some((epoch, frame)),
                    &preview_cache,
                )?;
                let pts: Vec<[f64; 3]> = cached_pts
                    .iter()
                    .map(|p| [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])])
                    .collect();
                (pts, total, ep, fid)
            } else {
                let reply = mapd_query_sync(
                    &backend,
                    json!({"action": "get_map_points", "map_id": name_c, "max_points": 60_000}),
                    "get_map_points",
                )?;
                if reply.get("success").and_then(Value::as_bool) != Some(true) {
                    return Err((
                        mapd_error_status(&reply),
                        "map_minimap_unavailable",
                        "Saved map minimap is unavailable.".to_owned(),
                    ));
                }
                let epoch = reply.get("content_epoch").and_then(Value::as_i64).unwrap_or(0);
                if expected_epoch.is_some_and(|e| e != epoch) {
                    return Err((
                        StatusCode::CONFLICT,
                        "minimap_epoch_mismatch",
                        "Saved map minimap content changed; refresh the map list".to_owned(),
                    ));
                }
                let frame = reply
                    .get("frame_id")
                    .and_then(Value::as_str)
                    .map(normalize_frame_id)
                    .unwrap_or_else(|| "map".to_owned());
                let pts: Vec<[f64; 3]> = reply
                    .get("points")
                    .and_then(Value::as_array)
                    .map(|arr| {
                        arr.iter()
                            .filter_map(|p| {
                                let t = p.as_array()?;
                                Some([t.first()?.as_f64()?, t.get(1)?.as_f64()?, t.get(2)?.as_f64()?])
                            })
                            .collect()
                    })
                    .unwrap_or_default();
                let total = reply
                    .get("point_count")
                    .and_then(Value::as_u64)
                    .unwrap_or(pts.len() as u64);
                (pts, total, epoch, frame)
            };
            let m = render_minimap(&pts, resolution_m, max_dim, z_min, z_max);
            let meta = json!({
                "schema_version": 1,
                "map_id": name_c,
                "content_epoch": epoch,
                "frame_id": frame,
                "width": m.width,
                "height": m.height,
                "resolution_m": m.resolution_m,
                "origin_x": m.origin_x,
                "origin_y": m.origin_y,
                "bounds": {"min": m.bounds_min, "max": m.bounds_max},
                "floor_z": m.floor_z,
                "obstacle_z_min": m.obstacle_z_min,
                "obstacle_z_max": m.obstacle_z_max,
                "point_count": total,
                "rendered_points": m.rendered_points,
                "coordinate_convention": "x_right_y_up_top_left_pixel",
                "mime_type": "image/png",
            });
            Ok((m.png, meta, epoch, frame))
        },
    )
    .await
    {
        Ok(v) => v,
        Err(resp) => return resp,
    };
    if as_json {
        let mut obj = meta.as_object().cloned().unwrap_or_default();
        obj.insert("ok".to_owned(), json!(true));
        obj.insert(
            "image_png_b64".to_owned(),
            json!(base64::engine::general_purpose::STANDARD.encode(&png_bytes)),
        );
        obj.insert("ts".to_owned(), json!(unix_now_s()));
        return json_response(StatusCode::OK, Value::Object(obj));
    }
    let mut resp = binary_file_response(png_bytes, "image/png", None);
    set_map_identity_headers(&mut resp, &map_name, epoch, &frame_id);
    set_header_str(&mut resp, "x-lingtu-minimap-meta", &meta.to_string());
    resp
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

fn translate_no_go_set_command(map_name: &str, body: &Value) -> Result<Value, HttpErr> {
    let bad = |msg: &str| (StatusCode::BAD_REQUEST, "invalid_no_go", msg.to_owned());
    let region = body.get("region").unwrap_or(body);
    let region_id = first_nonempty_str(&[Some(body), Some(region)], &["region_id", "id"])
        .ok_or_else(|| bad("region.id (or region_id) is required"))?;
    let expected_epoch = body
        .get("expected_content_epoch")
        .or_else(|| body.get("content_epoch"))
        .and_then(Value::as_u64)
        .unwrap_or(0);

    let raw_polygon = body
        .get("polygon")
        .or_else(|| body.get("points"))
        .or_else(|| region.get("polygon"))
        .or_else(|| region.get("points"));
    let mut polygon: Vec<[f64; 2]> = Vec::new();
    let mut poly_min_z = f64::INFINITY;
    let mut poly_max_z = f64::NEG_INFINITY;
    let mut poly_has_z = false;
    if let Some(poly_val) = raw_polygon {
        let items = poly_val
            .as_array()
            .ok_or_else(|| bad("No-go polygon must be an array of vertices"))?;
        if !(3..=128).contains(&items.len()) {
            return Err(bad("No-go polygon requires 3 to 128 finite vertices"));
        }
        for item in items {
            let (x, y, z_opt) = if let Some(arr) = item.as_array() {
                let (Some(x), Some(y)) = (
                    arr.first().and_then(Value::as_f64),
                    arr.get(1).and_then(Value::as_f64),
                ) else {
                    return Err(bad("No-go polygon vertices must be numeric [x, y]"));
                };
                (x, y, arr.get(2).and_then(Value::as_f64))
            } else if let Some(obj) = item.as_object() {
                let (Some(x), Some(y)) = (
                    obj.get("x").and_then(Value::as_f64),
                    obj.get("y").and_then(Value::as_f64),
                ) else {
                    return Err(bad("No-go polygon vertex requires x and y"));
                };
                (x, y, obj.get("z").and_then(Value::as_f64))
            } else {
                return Err(bad("No-go polygon vertex must be [x, y] or {x, y}"));
            };
            if !x.is_finite() || !y.is_finite() || z_opt.is_some_and(|z| !z.is_finite()) {
                return Err(bad("No-go polygon vertices must be finite"));
            }
            if let Some(z) = z_opt {
                poly_has_z = true;
                poly_min_z = poly_min_z.min(z);
                poly_max_z = poly_max_z.max(z);
            }
            polygon.push([x, y]);
        }
    }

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
    let (min_x, min_y, max_x, max_y) = if !polygon.is_empty() {
        polygon.iter().fold(
            (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
            |(lx, ly, hx, hy), &[px, py]| (lx.min(px), ly.min(py), hx.max(px), hy.max(py)),
        )
    } else {
        let (Some(min_x), Some(min_y), Some(max_x), Some(max_y)) = (
            extract_axis("min_x", "min", 0),
            extract_axis("min_y", "min", 1),
            extract_axis("max_x", "max", 0),
            extract_axis("max_y", "max", 1),
        ) else {
            return Err(bad("No-go region requires finite min/max 3D bounds or polygon"));
        };
        (min_x, min_y, max_x, max_y)
    };
    let (min_z, max_z) = match (extract_axis("min_z", "min", 2), extract_axis("max_z", "max", 2)) {
        (Some(lo), Some(hi)) => (lo, hi),
        _ if poly_has_z && poly_min_z.is_finite() && poly_max_z.is_finite() => {
            if poly_max_z > poly_min_z {
                (poly_min_z, poly_max_z)
            } else {
                (poly_min_z - 0.5, poly_max_z + 2.0)
            }
        }
        _ => return Err(bad("No-go region requires finite min_z/max_z bounds")),
    };
    if !(min_x.is_finite()
        && min_y.is_finite()
        && min_z.is_finite()
        && max_x.is_finite()
        && max_y.is_finite()
        && max_z.is_finite()
        && min_x < max_x
        && min_y < max_y
        && min_z < max_z)
    {
        return Err(bad("No-go region bounds must be finite with min < max on all axes"));
    }
    let mut cmd = serde_json::Map::new();
    for (k, v) in [
        ("action", json!("set_no_go_region")),
        ("map_id", json!(map_name)),
        ("expected_content_epoch", json!(expected_epoch)),
        ("region_id", json!(region_id)),
        ("min_x", json!(min_x)),
        ("min_y", json!(min_y)),
        ("min_z", json!(min_z)),
        ("max_x", json!(max_x)),
        ("max_y", json!(max_y)),
        ("max_z", json!(max_z)),
    ] {
        cmd.insert(k.to_owned(), v);
    }
    if !polygon.is_empty() {
        cmd.insert("polygon".to_owned(), json!(polygon));
    }
    if let Some(label) = body.get("region_label").or_else(|| region.get("label")).and_then(Value::as_str) {
        cmd.insert("region_label".to_owned(), json!(label));
    }
    if let Some(kind) = body.get("region_kind").or_else(|| region.get("kind")).and_then(Value::as_str) {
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

async fn forward_no_go_mutation(
    state: &GatewayState,
    map_name: &str,
    cmd: Value,
    op_label: &str,
) -> Response {
    if !state.backend.is_live_zenoh() {
        return error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "mapd_unavailable",
            format!("Native mapd is required for {op_label}"),
        );
    }
    match mapd_rpc(state, cmd, op_label).await {
        Ok(mut reply) => {
            let ok = reply.get("success").and_then(Value::as_bool) == Some(true);
            if ok {
                let mut epoch = reply
                    .get("content_epoch")
                    .or_else(|| reply.get("map").and_then(|m| m.get("content_epoch")))
                    .and_then(Value::as_i64)
                    .filter(|&e| e > 0);
                if epoch.is_none() {
                    let backend = Arc::clone(&state.backend);
                    let dir = state.config.maps_dir.join(map_name);
                    let map_c = map_name.to_owned();
                    if let Ok(Ok((ep, _))) = tokio::task::spawn_blocking(move || {
                        query_authoritative_map_identity(&backend, &dir, &map_c)
                    })
                    .await
                    {
                        epoch = Some(ep);
                    }
                }
                if let Some(obj) = reply.as_object_mut() {
                    obj.entry("ok".to_owned()).or_insert(Value::Bool(true));
                    if let Some(ep) = epoch {
                        obj.insert("content_epoch".to_owned(), json!(ep));
                    }
                }
                if let Some(ep) = epoch {
                    {
                        let mut tel = state.telemetry.write();
                        if tel.map_runtime.active_map_id.as_deref() == Some(map_name) {
                            tel.map_runtime.active_map_epoch = ep;
                        }
                    }
                    state.emit_event(
                        "maps_changed",
                        json!({
                            "action": op_label,
                            "name": map_name,
                            "content_epoch": ep,
                        }),
                    );
                }
                json_response(StatusCode::OK, reply)
            } else {
                json_response(mapd_error_status(&reply), reply)
            }
        }
        Err(resp) => resp,
    }
}

pub async fn put_map_no_go(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    AxumPath(name): AxumPath<String>,
    JsonBody(body): JsonBody<Value>,
) -> Response {
    let caller = caller_client_id(body.get("client_id").and_then(Value::as_str), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    let map_name = name.trim().to_owned();
    if let Err(resp) = map_dir_checked(&state, &map_name) {
        return resp;
    }
    let cmd = match translate_no_go_set_command(&map_name, &body) {
        Ok(c) => c,
        Err((st, code, msg)) => return error_response(st, code, msg),
    };
    forward_no_go_mutation(&state, &map_name, cmd, "set_no_go_region").await
}

pub async fn delete_map_no_go(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    req: Request,
) -> Response {
    if let Err(resp) = state.check_control_lease(header_client_id(req.headers())) {
        return resp;
    }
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
    if let Err(resp) = state.check_control_lease(header_client_id(req.headers())) {
        return resp;
    }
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
    forward_no_go_mutation(
        &state,
        &map_name,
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

fn translate_glass_set_command(map_name: &str, body: &Value) -> Result<Value, HttpErr> {
    let Some(root) = body.as_object() else {
        return Err((
            StatusCode::BAD_REQUEST,
            "invalid_request",
            "glass barrier payload must be a JSON object".into(),
        ));
    };
    let expected = root
        .get("expected_content_epoch")
        .and_then(Value::as_u64)
        .unwrap_or(0);
    let item = root
        .get("barrier")
        .and_then(Value::as_object)
        .unwrap_or(root);
    let Some(barrier_id) = item
        .get("id")
        .or_else(|| item.get("barrier_id"))
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
    else {
        return Err((
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_request",
            "barrier.id is required".into(),
        ));
    };
    let kind = item
        .get("kind")
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or("wall");
    let source = item
        .get("source")
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or("manual");
    let parse_pt2 = |key: &str| -> Result<[f64; 2], HttpErr> {
        let arr = item
            .get(key)
            .and_then(Value::as_array)
            .filter(|a| a.len() >= 2)
            .ok_or_else(|| {
                (
                    StatusCode::UNPROCESSABLE_ENTITY,
                    "invalid_request",
                    format!("barrier.{key} must be [x, y]"),
                )
            })?;
        let (Some(x), Some(y)) = (arr[0].as_f64(), arr[1].as_f64()) else {
            return Err((
                StatusCode::UNPROCESSABLE_ENTITY,
                "invalid_request",
                format!("barrier.{key} coordinates must be numbers"),
            ));
        };
        Ok([x, y])
    };
    let p0 = parse_pt2("p0")?;
    let p1 = parse_pt2("p1")?;
    let (Some(z_min), Some(z_max)) = (
        item.get("z_min").and_then(Value::as_f64),
        item.get("z_max").and_then(Value::as_f64),
    ) else {
        return Err((
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_request",
            "barrier.z_min and barrier.z_max are required".into(),
        ));
    };
    Ok(json!({
        "action": "set_glass_barrier",
        "map_id": map_name,
        "expected_content_epoch": expected,
        "barrier_id": barrier_id,
        "kind": kind,
        "p0": p0,
        "p1": p1,
        "z_min": z_min,
        "z_max": z_max,
        "source": source,
    }))
}

pub async fn get_map_glass(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
) -> Response {
    let map_name = name.trim().to_owned();
    if let Err(resp) = map_dir_checked(&state, &map_name) {
        return resp;
    }
    forward_mapd_query(
        &state,
        json!({"action": "get_glass_barriers", "map_id": map_name}),
        "get_glass_barriers",
    )
    .await
}

pub async fn put_map_glass(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    AxumPath(name): AxumPath<String>,
    JsonBody(body): JsonBody<Value>,
) -> Response {
    let caller = caller_client_id(body.get("client_id").and_then(Value::as_str), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    let map_name = name.trim().to_owned();
    if let Err(resp) = map_dir_checked(&state, &map_name) {
        return resp;
    }
    let cmd = match translate_glass_set_command(&map_name, &body) {
        Ok(c) => c,
        Err((st, code, msg)) => return error_response(st, code, msg),
    };
    forward_no_go_mutation(&state, &map_name, cmd, "set_glass_barrier").await
}

pub async fn delete_map_glass(
    State(state): State<Arc<GatewayState>>,
    AxumPath(name): AxumPath<String>,
    req: Request,
) -> Response {
    if let Err(resp) = state.check_control_lease(header_client_id(req.headers())) {
        return resp;
    }
    let q = parse_query_map(req.uri());
    let barrier_id = q.get("barrier_id").or_else(|| q.get("id")).cloned();
    delete_map_glass_inner(
        state,
        name,
        barrier_id,
        q.get("expected_content_epoch")
            .and_then(|s| s.parse::<u64>().ok()),
    )
    .await
}

pub async fn delete_map_glass_by_id(
    State(state): State<Arc<GatewayState>>,
    AxumPath((name, barrier_id)): AxumPath<(String, String)>,
    req: Request,
) -> Response {
    if let Err(resp) = state.check_control_lease(header_client_id(req.headers())) {
        return resp;
    }
    let q = parse_query_map(req.uri());
    delete_map_glass_inner(
        state,
        name,
        Some(barrier_id),
        q.get("expected_content_epoch")
            .and_then(|s| s.parse::<u64>().ok()),
    )
    .await
}

async fn delete_map_glass_inner(
    state: Arc<GatewayState>,
    name: String,
    barrier_id: Option<String>,
    expected_epoch: Option<u64>,
) -> Response {
    let map_name = name.trim().to_owned();
    if let Err(resp) = map_dir_checked(&state, &map_name) {
        return resp;
    }
    let Some(bid) = barrier_id
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned)
    else {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_barrier_id",
            "barrier_id is required to delete a glass barrier",
        );
    };
    forward_no_go_mutation(
        &state,
        &map_name,
        json!({
            "action": "delete_glass_barrier",
            "map_id": map_name,
            "barrier_id": bid,
            "expected_content_epoch": expected_epoch.unwrap_or(0),
        }),
        "delete_glass_barrier",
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
    let reply = match mapd_rpc(
        &state,
        json!({"action": "get_voxel_edits", "map_id": map_name}),
        "get_voxel_edits",
    )
    .await
    {
        Ok(r) => r,
        Err(resp) => return resp,
    };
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
            HeaderMap::new(),
            JsonBody(LoadMapRequest {
                name: "demo_map".to_owned(),
                relocalize: Some(true),
                client_id: None,
            }),
        )
        .await;

        assert_eq!(resp.status(), StatusCode::SERVICE_UNAVAILABLE);
        assert!(!state.telemetry.read().localization.map_loaded);
        assert!(state.telemetry.read().map_runtime.active_map_id.is_none());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn partial_bounds_serialize_all_six_axes() {
        let partial = json!({"min_x": -5.0, "max_x": 5.0, "min_y": -3.0, "max_y": 3.0});
        let b = parse_bounds_value(Some(&partial)).unwrap();
        let out = bounds_to_json(&b);
        assert_eq!(out["min_x"], -5.0);
        assert_eq!(out["max_x"], 5.0);
        assert_eq!(out["min_y"], -3.0);
        assert_eq!(out["max_y"], 3.0);
        assert_eq!(out["min_z"], -1e6);
        assert_eq!(out["max_z"], 1e6);
    }

    // Large map.pcd responses stream in 64 KiB chunks with exact Content-Length.
    #[tokio::test]
    async fn stream_pcd_content_length() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu_gw_stream_pcd_{}",
            uuid::Uuid::new_v4().simple()
        ));
        let map_dir = dir.join("big");
        fs::create_dir_all(&map_dir).unwrap();
        let payload: Vec<u8> = (0..(STREAM_CHUNK_BYTES * 2 + 137))
            .map(|i| (i % 251) as u8)
            .collect();
        fs::write(map_dir.join("map.pcd"), &payload).unwrap();

        let mut cfg = GatewayConfig::default();
        cfg.maps_dir = dir.clone();
        let state = GatewayState::new(cfg, OfflineMockBackend::new());
        let req = Request::builder()
            .uri("/api/v1/maps/big/pcd")
            .body(Body::empty())
            .unwrap();
        let resp = get_map_pcd(State(state), AxumPath("big".to_owned()), req).await;
        assert_eq!(resp.status(), StatusCode::OK);
        assert_eq!(
            resp.headers().get(header::CONTENT_LENGTH).unwrap(),
            &payload.len().to_string()
        );
        let body = http_body_util::BodyExt::collect(resp.into_body())
            .await
            .unwrap()
            .to_bytes();
        assert_eq!(body.as_ref(), payload.as_slice());
        let _ = fs::remove_dir_all(&dir);
    }

    // Spatial chunks validate map.pcd stamp and downsample upfront while streaming tiles.
    #[tokio::test]
    async fn chunks_validate_stamp_stride() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu_gw_chunks_stamp_{}",
            uuid::Uuid::new_v4().simple()
        ));
        let map_dir = dir.join("campus");
        let chunks_dir = map_dir.join(".chunks");
        fs::create_dir_all(&chunks_dir).unwrap();

        let pts: Vec<LtMapPointXyz> = (0..200)
            .map(|i| LtMapPointXyz {
                x: (i % 20) as f32 * 0.2,
                y: (i / 20) as f32 * 0.2,
                z: 0.5,
            })
            .collect();
        let pcd_path = map_dir.join("map.pcd");
        write_binary_xyz_pcd_atomic(&pcd_path, &pts).unwrap();
        let (pcd_size, pcd_mtime) = pcd_file_stamp(&pcd_path).unwrap();

        // Stale manifest (wrong size/mtime) must return 404 chunks_not_available.
        let stale = lingtu_map_core_rs::spatial_chunks::build_spatial_chunk_plan(
            &pts,
            20.0,
            1,
            pcd_size + 1,
            pcd_mtime,
        );
        fs::write(chunks_dir.join("manifest.bin"), &stale.manifest_bytes).unwrap();
        for t in &stale.tiles {
            fs::write(
                chunks_dir.join(format!("c_{}_{}.bin", t.cx, t.cy)),
                &t.payload_bytes,
            )
            .unwrap();
        }
        let mut cfg = GatewayConfig::default();
        cfg.maps_dir = dir.clone();
        let state = GatewayState::new(cfg, OfflineMockBackend::new());
        let req_stale = Request::builder()
            .uri("/api/v1/maps/campus/chunks?x=1&y=1&radius=10&max_points=50")
            .body(Body::empty())
            .unwrap();
        let resp_stale =
            get_map_chunks(State(Arc::clone(&state)), AxumPath("campus".to_owned()), req_stale)
                .await;
        assert_eq!(resp_stale.status(), StatusCode::NOT_FOUND);

        // Fresh manifest with matching stamp streams with upfront stride <= max_points.
        let fresh = lingtu_map_core_rs::spatial_chunks::build_spatial_chunk_plan(
            &pts, 20.0, 1, pcd_size, pcd_mtime,
        );
        fs::write(chunks_dir.join("manifest.bin"), &fresh.manifest_bytes).unwrap();
        let req_ok = Request::builder()
            .uri("/api/v1/maps/campus/chunks?x=1&y=1&radius=10&max_points=50")
            .body(Body::empty())
            .unwrap();
        let resp_ok =
            get_map_chunks(State(state), AxumPath("campus".to_owned()), req_ok).await;
        assert_eq!(resp_ok.status(), StatusCode::OK);
        let meta: Value = serde_json::from_str(
            resp_ok
                .headers()
                .get("x-lingtu-map-chunks")
                .unwrap()
                .to_str()
                .unwrap(),
        )
        .unwrap();
        assert_eq!(meta["stride"], 4);
        assert_eq!(meta["count"], 50);
        let _ = fs::remove_dir_all(&dir);
    }

    // Local tile floor keeps upper floors visible and outdoor hills from turning white.
    #[test]
    fn minimap_multifloor_and_hill() {
        // Multi-floor: Floor 1 at x in [0, 4], z=0..1; Floor 2 at x in [8, 12], z=3.5..4.5.
        let mut mf_pts = Vec::new();
        for ix in 0..10 {
            for iy in 0..10 {
                let x = ix as f64 * 0.4;
                let y = iy as f64 * 0.4;
                mf_pts.push([x, y, 0.0]);
                mf_pts.push([x + 8.0, y, 3.5]);
            }
        }
        mf_pts.push([1.0, 1.0, 0.8]); // Floor 1 obstacle
        mf_pts.push([9.0, 1.0, 4.3]); // Floor 2 obstacle
        let mm_mf = render_minimap(&mf_pts, 0.20, 256, None, None);
        assert_eq!(mm_mf.rendered_points, mf_pts.len());

        // Outdoor 15% hill rising 0 m -> 6 m over 40 m with zero obstacles -> all ground rendered.
        let mut hill_pts = Vec::new();
        for ix in 0..80 {
            for iy in 0..10 {
                let x = ix as f64 * 0.5;
                let y = iy as f64 * 0.5;
                hill_pts.push([x, y, x * 0.15]);
            }
        }
        let mm_hill = render_minimap(&hill_pts, 0.25, 256, None, None);
        assert_eq!(mm_hill.rendered_points, hill_pts.len());
    }

    #[test]
    fn mapd_query_timeout_tiers() {
        assert_eq!(mapd_query_timeout_ms(&json!({"action": "activate_map"})), 10_000);
        assert_eq!(mapd_query_timeout_ms(&json!({"action": "save_map"})), 10_000);
        assert_eq!(mapd_query_timeout_ms(&json!({"action": "crop_pcd"})), 60_000);
        assert_eq!(mapd_query_timeout_ms(&json!({"action": "import_pcd"})), 60_000);
        assert_eq!(
            mapd_query_timeout_ms(&json!({"action": "build_occupancy_snapshot"})),
            60_000
        );
        assert_eq!(mapd_query_timeout_ms(&json!({"action": "set_stair"})), 60_000);
        assert_eq!(mapd_query_timeout_ms(&json!({"action": "list_maps"})), 3_000);
    }

    // Import path resolution blocks `..` traversal while accepting operator-mounted symlinks.
    #[test]
    fn import_source_symlink_check() {
        let base = std::env::temp_dir().join(format!(
            "lingtu_gw_imp_sym_{}",
            uuid::Uuid::new_v4().simple()
        ));
        let root = base.join("maps");
        let usb = base.join("usb_mount");
        fs::create_dir_all(&root).unwrap();
        fs::create_dir_all(&usb).unwrap();
        let outside = base.join("outside.pcd");
        let usb_pcd = usb.join("site.pcd");
        fs::write(&outside, b"PCD").unwrap();
        fs::write(&usb_pcd, b"PCD").unwrap();

        let esc = resolve_import_source_path("../outside.pcd", &root);
        assert_eq!(esc.unwrap_err().0, StatusCode::FORBIDDEN);

        #[cfg(unix)]
        {
            let link = root.join("nas_site.pcd");
            std::os::unix::fs::symlink(&usb_pcd, &link).unwrap();
            let resolved = resolve_import_source_path("nas_site.pcd", &root).unwrap();
            assert_eq!(resolved, fs::canonicalize(&usb_pcd).unwrap());
        }
        #[cfg(windows)]
        {
            let link = root.join("nas_site.pcd");
            if std::os::windows::fs::symlink_file(&usb_pcd, &link).is_ok() {
                let resolved = resolve_import_source_path("nas_site.pcd", &root).unwrap();
                assert_eq!(resolved, fs::canonicalize(&usb_pcd).unwrap());
            }
        }
        let _ = fs::remove_dir_all(&base);
    }

    // post_load_map with relocalize=true must enforce control lease and clear E-stop.
    #[tokio::test]
    async fn load_map_relocalize_checks_lease_and_estop() {
        use http_body_util::BodyExt as _;

        let base = std::env::temp_dir().join(format!(
            "lingtu_gw_load_gate_{}",
            uuid::Uuid::new_v4().simple()
        ));
        let map_dir = base.join("maps/site_a");
        fs::create_dir_all(&map_dir).unwrap();
        fs::write(map_dir.join("map.pcd"), b"PCD").unwrap();

        let mock = crate::zenoh_bridge::OfflineMockBackend::new();
        mock.set_stop_confirmed(true);
        let mut cfg = crate::state::GatewayConfig::default();
        cfg.no_zenoh = true;
        cfg.maps_dir = base.join("maps");
        let state = GatewayState::new(cfg, mock);

        *state.control_lease.write() = Some(crate::state::ControlLease {
            lease_id: "lease-1".to_owned(),
            holder: "op-a".to_owned(),
            expires_at: std::time::Instant::now() + Duration::from_secs(30),
            ttl_ms: 30_000,
        });

        let call = |body: Value| {
            let st = Arc::clone(&state);
            async move {
                let req: LoadMapRequest = serde_json::from_value(body).unwrap();
                let resp = post_load_map(State(st), HeaderMap::new(), JsonBody(req)).await;
                let status = resp.status();
                let bytes = resp.into_body().collect().await.unwrap().to_bytes();
                let json: Value = serde_json::from_slice(&bytes).unwrap();
                (status, json)
            }
        };

        // Non-holder rejected with 403 control_lease on relocalize=true.
        let (st, err) = call(json!({"name": "site_a", "relocalize": true, "client_id": "op-b"})).await;
        assert_eq!(st, StatusCode::FORBIDDEN);
        assert_eq!(err["error"], "control_lease");

        // Latched E-stop rejected with 409 estop_latched even for lease holder.
        state.telemetry.write().safety.estop_latched = true;
        let (st, err) = call(json!({"name": "site_a", "relocalize": true, "client_id": "op-a"})).await;
        assert_eq!(st, StatusCode::CONFLICT);
        assert_eq!(err["error"], "estop_latched");

        // Read-only relocalize=false staging stays unblocked, and clearing E-stop allows holder.
        let (st, _) = call(json!({"name": "site_a", "relocalize": false})).await;
        assert_eq!(st, StatusCode::OK);

        state.telemetry.write().safety.estop_latched = false;
        let (st, ok) = call(json!({"name": "site_a", "relocalize": true, "client_id": "op-a"})).await;
        assert_eq!(st, StatusCode::OK, "body={ok}");
        assert_eq!(ok["active_map"], "site_a");

        let _ = fs::remove_dir_all(&base);
    }

    // GET /api/v1/maps & /api/v1/maps/active surface map_audit.json and degrade gracefully for legacy maps.
    #[tokio::test]
    async fn maps_list_surfaces_audit_and_legacy_fallback() {
        use http_body_util::BodyExt as _;

        let base = std::env::temp_dir().join(format!(
            "lingtu_gw_map_audit_{}",
            uuid::Uuid::new_v4().simple()
        ));
        let maps_dir = base.join("maps");
        let audited_dir = maps_dir.join("audited_a");
        let legacy_dir = maps_dir.join("legacy_b");
        fs::create_dir_all(&audited_dir).unwrap();
        fs::create_dir_all(&legacy_dir).unwrap();

        let sample_pts = vec![
            LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 1.0, y: 0.0, z: 0.0 },
        ];
        write_binary_xyz_pcd_file(&audited_dir.join("map.pcd"), &sample_pts).unwrap();
        write_binary_xyz_pcd_file(&legacy_dir.join("map.pcd"), &sample_pts).unwrap();
        fs::write(
            audited_dir.join("map_audit.json"),
            json!({
                "schema_version": "lingtu.map.audit.v1",
                "status": "repaired",
                "label": "已自动修复",
                "issues": [],
                "repaired": true,
                "rolled_back": false,
                "point_count": 2,
                "walkable_cells": 10,
                "stair_cells": 0,
                "detached_ghost_clusters": 1,
                "detached_ghost_pts": 12,
                "corridor_conflict_pts": 0,
                "removed_ghost_pts": 12,
                "sparse_hole_count": 0,
                "struct_retention": 0.995,
                "walkable_retention": 1.0,
                "stair_retention": 1.0,
                "elapsed_ms": 14
            })
            .to_string(),
        )
        .unwrap();
        fs::write(maps_dir.join("active_map.txt"), "audited_a\n").unwrap();

        let mock = crate::zenoh_bridge::OfflineMockBackend::new();
        let mut cfg = crate::state::GatewayConfig::default();
        cfg.no_zenoh = true;
        cfg.maps_dir = maps_dir;
        let state = GatewayState::new(cfg, mock);

        let resp = get_maps(State(Arc::clone(&state))).await;
        assert_eq!(resp.status(), StatusCode::OK);
        let bytes = resp.into_body().collect().await.unwrap().to_bytes();
        let body: Value = serde_json::from_slice(&bytes).unwrap();
        let maps = body["maps"].as_array().unwrap();
        assert_eq!(maps.len(), 2);

        let audited = maps.iter().find(|m| m["name"] == "audited_a").unwrap();
        assert_eq!(audited["audit"]["status"], "repaired");
        assert_eq!(audited["audit"]["label"], "已自动修复");
        assert_eq!(audited["audit"]["removed_ghost_pts"], 12);
        assert_eq!(audited["health"]["audit_status"], "repaired");
        assert_eq!(audited["health"]["audit_label"], "已自动修复");

        let legacy = maps.iter().find(|m| m["name"] == "legacy_b").unwrap();
        assert!(legacy["audit"].is_null(), "legacy={legacy}");
        assert!(legacy["health"]["audit_status"].is_null());
        assert!(legacy["health"]["audit_label"].is_null());

        let active_resp = get_active_map(State(state)).await;
        assert_eq!(active_resp.status(), StatusCode::OK);
        let active_bytes = active_resp.into_body().collect().await.unwrap().to_bytes();
        let active_body: Value = serde_json::from_slice(&active_bytes).unwrap();
        assert_eq!(active_body["map"]["audit"]["status"], "repaired");
        assert_eq!(active_body["map"]["health"]["audit_label"], "已自动修复");

        // Live mapd reply enrichment merges sibling map_audit.json into health and record.health.
        let mut live_audited = json!({
            "name": "audited_a",
            "record": { "health": { "schema_version": "map.health.v3", "activation_ready": true } }
        });
        enrich_map_audit(live_audited.as_object_mut().unwrap(), &audited_dir);
        assert_eq!(live_audited["audit"]["label"], "已自动修复");
        assert_eq!(live_audited["health"]["audit_status"], "repaired");
        assert_eq!(live_audited["record"]["health"]["audit_label"], "已自动修复");

        let mut live_legacy = json!({
            "name": "legacy_b",
            "record": { "health": { "schema_version": "map.health.v3", "activation_ready": true } }
        });
        enrich_map_audit(live_legacy.as_object_mut().unwrap(), &legacy_dir);
        assert!(live_legacy["audit"].is_null());
        assert!(live_legacy["health"]["audit_status"].is_null());
        assert!(live_legacy["record"]["health"]["audit_label"].is_null());

        let _ = fs::remove_dir_all(&base);
    }

    // POST /api/v1/maps/save validates scene_type strictly ("indoor" | "outdoor"), defaulting to "indoor".
    #[tokio::test]
    async fn save_map_validates_scene_type() {
        use http_body_util::BodyExt as _;

        let base = std::env::temp_dir().join(format!(
            "lingtu_gw_save_scene_type_{}",
            uuid::Uuid::new_v4().simple()
        ));
        let maps_dir = base.join("maps");
        fs::create_dir_all(&maps_dir).unwrap();

        let mock = crate::zenoh_bridge::OfflineMockBackend::new();
        let mut cfg = crate::state::GatewayConfig::default();
        cfg.no_zenoh = true;
        cfg.maps_dir = maps_dir.clone();
        let state = GatewayState::new(cfg, mock);

        let call = |name: &str, scene_type: Option<&str>| {
            let st = Arc::clone(&state);
            let req = SaveMapRequest {
                name: name.to_owned(),
                notes: None,
                auto_process: Some(true),
                request_id: None,
                scene_type: scene_type.map(str::to_owned),
            };
            async move {
                let resp = post_save_map(State(st), OptionalJsonBody(req)).await;
                let status = resp.status();
                let bytes = resp.into_body().collect().await.unwrap().to_bytes();
                let json: Value = serde_json::from_slice(&bytes).unwrap();
                (status, json)
            }
        };

        // Omitted scene_type defaults to "indoor".
        let (st, ok_def) = call("site_default", None).await;
        assert_eq!(st, StatusCode::OK, "body={ok_def}");
        assert_eq!(ok_def["scene_type"], "indoor");
        let meta_def: Value = serde_json::from_str(
            &fs::read_to_string(maps_dir.join("site_default").join("metadata.json")).unwrap(),
        )
        .unwrap();
        assert_eq!(meta_def["scene_type"], "indoor");

        // Explicit "indoor" and "outdoor" succeed and persist to metadata.json.
        let (st, ok_in) = call("site_indoor", Some("indoor")).await;
        assert_eq!(st, StatusCode::OK, "body={ok_in}");
        assert_eq!(ok_in["scene_type"], "indoor");

        let (st, ok_out) = call("site_outdoor", Some("outdoor")).await;
        assert_eq!(st, StatusCode::OK, "body={ok_out}");
        assert_eq!(ok_out["scene_type"], "outdoor");
        let meta_out: Value = serde_json::from_str(
            &fs::read_to_string(maps_dir.join("site_outdoor").join("metadata.json")).unwrap(),
        )
        .unwrap();
        assert_eq!(meta_out["scene_type"], "outdoor");

        // Invalid strings are rejected with HTTP 400 before creating any map directory.
        for bad in ["forest", "", "OUTDOOR", "mixed"] {
            let (st, err) = call("site_bad", Some(bad)).await;
            assert_eq!(st, StatusCode::BAD_REQUEST, "bad={bad} body={err}");
            assert_eq!(err["error"], "invalid_scene_type");
        }
        assert!(!maps_dir.join("site_bad").exists());

        let _ = fs::remove_dir_all(&base);
    }

    // GET /api/v1/map/global/points returns quoted ETag, honors If-None-Match with 304,
    // and surfaces real global_mapping loop/optimization stats in x-lingtu-global-mapping.
    #[tokio::test]
    async fn global_map_points_etag_and_stats() {
        let mock = crate::zenoh_bridge::OfflineMockBackend::new();
        let mut cfg = crate::state::GatewayConfig::default();
        cfg.no_zenoh = true;
        let state = GatewayState::new(cfg, mock);

        state.replace_map_cloud_atomic("map", &[[1.0, 2.0, 0.3], [1.4, 2.0, 0.3]], false);
        state.telemetry.write().localization.apply_health_json(&json!({
            "state": "MAPPING",
            "source_epoch": 5,
            "global_mapping": {
                "state": "ACTIVE",
                "loops": 3,
                "optimizations": 2,
                "keyframes": 42,
                "revision": 7,
                "dropped_frames": 1,
                "rejected_keyframes": 0,
            }
        }));

        let req1 = Request::builder()
            .uri("/api/v1/map/global/points?max_points=120000&format=binary")
            .body(Body::empty())
            .unwrap();
        let resp1 = get_global_map_points(State(Arc::clone(&state)), req1).await;
        assert_eq!(resp1.status(), StatusCode::OK);
        let etag = resp1
            .headers()
            .get(header::ETAG)
            .and_then(|v| v.to_str().ok())
            .expect("quoted ETag")
            .to_owned();
        assert!(etag.starts_with('"') && etag.ends_with('"'), "etag={etag}");
        let hdr_meta: Value = serde_json::from_str(
            resp1
                .headers()
                .get("x-lingtu-global-mapping")
                .and_then(|v| v.to_str().ok())
                .expect("x-lingtu-global-mapping"),
        )
        .unwrap();
        assert_eq!(hdr_meta["state"], "ACTIVE");
        assert_eq!(hdr_meta["loops"], 3);
        assert_eq!(hdr_meta["optimizations"], 2);
        assert_eq!(hdr_meta["keyframes"], 42);

        // Matching If-None-Match returns 304 Not Modified without rebuilding binary frame.
        let req2 = Request::builder()
            .uri("/api/v1/map/global/points?max_points=120000&format=binary")
            .header(header::IF_NONE_MATCH, etag.as_str())
            .body(Body::empty())
            .unwrap();
        let resp2 = get_global_map_points(State(Arc::clone(&state)), req2).await;
        assert_eq!(resp2.status(), StatusCode::NOT_MODIFIED);

        // Loop closure advancing map epoch invalidates ETag immediately.
        state.replace_map_cloud_atomic("map", &[[2.0, 2.0, 0.3]], true);
        let req3 = Request::builder()
            .uri("/api/v1/map/global/points?max_points=120000&format=binary")
            .header(header::IF_NONE_MATCH, etag.as_str())
            .body(Body::empty())
            .unwrap();
        let resp3 = get_global_map_points(State(Arc::clone(&state)), req3).await;
        assert_eq!(resp3.status(), StatusCode::OK);
        let new_etag = resp3
            .headers()
            .get(header::ETAG)
            .and_then(|v| v.to_str().ok())
            .unwrap();
        assert_ne!(new_etag, etag);
    }
}
