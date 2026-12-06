use std::fs;
use std::sync::Arc;

use axum::extract::{Path as AxumPath, State};
use axum::response::Response;
use http::StatusCode;
use lingtu_map_core_rs::common::LtMapPointXyz;
use lingtu_map_core_rs::pcd::write_binary_xyz_pcd_file;
use lingtu_nav_client::client::make_request_id;
use serde_json::{json, Value};

use crate::http_util::{
    error_response, is_safe_id, iso_now_utc, json_response, unix_now_s, JsonBody, OptionalJsonBody,
};
use crate::state::{GatewayState, MapActivationOp};

use super::{
    map_dir_checked, read_active_map_file, scan_map_entry, write_active_map_file, LoadMapRequest,
    RenameMapRequest, SaveMapRequest,
};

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
    if let Some(op_id) = resolved_op_id {
        out.insert("operation_id".to_owned(), Value::String(op_id));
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
    JsonBody(req): JsonBody<SaveMapRequest>,
) -> Response {
    let name = req.name.trim();
    let dir = match map_dir_checked(&state, name) {
        Ok(d) => d,
        Err(resp) => return resp,
    };

    if state.backend.is_live_zenoh() {
        let backend = Arc::clone(&state.backend);
        let name_owned = name.to_owned();
        let req_id = req
            .request_id
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_owned)
            .unwrap_or_else(|| make_request_id("gw-save"));
        let auto_process = req.auto_process.unwrap_or(true);
        let notes = req.notes.clone().unwrap_or_default();
        let mut cmd = json!({
            "action": "save_map",
            "request_id": req_id,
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
    let res = tokio::task::spawn_blocking(move || {
        let ack = backend.map_activation(MapActivationOp::Stage, &name_owned, "gateway load map")?;
        if !ack.accepted {
            return Err(format!("map activation rejected: {}", ack.reason));
        }
        if reloc {
            let slam =
                backend.send_slam_relocalization("start-localization", &map_path, None, 5.0)?;
            if !slam.success {
                return Err(format!(
                    "slamd start-localization failed: {}",
                    slam.message
                ));
            }
        }
        Ok::<(), String>(())
    })
    .await;

    match res {
        Ok(Ok(())) => {}
        Ok(Err(err)) => {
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
        if let Ok(Ok(Some(reply))) = tokio::task::spawn_blocking(move || {
            backend.mapd_query(json!({
                "action": "rename_map",
                "map_id": old_c,
                "new_name": new_c,
            }))
        })
        .await
        {
            state.emit_event(
                "maps_changed",
                json!({"action": "rename", "from": old_name, "to": new_name}),
            );
            return json_response(StatusCode::OK, reply);
        }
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
        if let Ok(Ok(Some(reply))) = tokio::task::spawn_blocking(move || {
            backend.mapd_query(json!({"action": "delete_map", "map_id": name_c}))
        })
        .await
        {
            state.emit_event("maps_changed", json!({"action": "delete", "name": name}));
            return json_response(StatusCode::OK, reply);
        }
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
        let res = tokio::task::spawn_blocking(move || {
            backend.mapd_query(json!({
                "action": mapd_action,
                "job_id": oid,
                "request_id": req_id,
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
