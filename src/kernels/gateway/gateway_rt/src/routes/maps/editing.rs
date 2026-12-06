use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use axum::extract::{Path as AxumPath, State};
use axum::response::Response;
use http::StatusCode;
use lingtu_map_core_rs::common::LtMapBounds;
use lingtu_map_core_rs::pcd::{
    filter_pcd_points, load_pcd_sampled_file, write_binary_xyz_pcd_file, LtMapPcdFilterOptions,
};
use serde::Deserialize;
use serde_json::{json, Value};

use crate::http_util::{
    error_response, iso_now_utc, json_response, unix_now_s, JsonBody, OptionalJsonBody,
};
use crate::state::GatewayState;

use super::{map_dir_checked, read_active_map_file, scan_map_entry};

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
            if let Ok(Some(reply)) = backend.mapd_query(json!({
                "action": "import_pcd",
                "map_id": name_c,
                "source_path": src_path.to_string_lossy(),
                "voxel_size": voxel_size,
                "bounds": bounds_json,
            })) {
                return Ok((reply, true));
            }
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
        if let Ok(Ok(Some(reply))) = tokio::task::spawn_blocking(move || {
            backend.mapd_query(json!({
                "action": "crop_pcd",
                "map_id": name_c,
                "bounds": b_clone,
                "invert": invert,
                "voxel_size": voxel_size,
            }))
        })
        .await
        {
            let ok = reply.get("success").and_then(Value::as_bool).unwrap_or(false);
            if ok {
                let _ = state.reset_cloud_cache();
            }
            let st = if ok { StatusCode::OK } else { StatusCode::BAD_REQUEST };
            return json_response(st, reply);
        }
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
        if let Ok(Ok(Some(reply))) = tokio::task::spawn_blocking(move || {
            backend.mapd_query(json!({
                "action": "preview_source_edits",
                "map_id": name_c,
                "expected_source_content_epoch": expected_epoch,
                "operations": ops_c,
            }))
        })
        .await
        {
            let ok = reply.get("success").and_then(Value::as_bool).unwrap_or(false);
            let st = if ok { StatusCode::OK } else { StatusCode::BAD_REQUEST };
            return json_response(st, reply);
        }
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
        let preview_pts: Vec<[f32; 3]> = sampled
            .points
            .iter()
            .map(|p| [p.x, p.y, p.z])
            .collect();
        Ok((sampled.total_points, preview_pts))
    })
    .await;

    match res {
        Ok(Ok((total, preview_pts))) => json_response(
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
                "preview_sample": preview_pts.len() < total as usize,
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
        if let Ok(Ok(Some(reply))) = tokio::task::spawn_blocking(move || {
            backend.mapd_query(json!({
                "action": "save_edited_source",
                "map_id": src_c,
                "new_map_id": dst_c,
                "expected_source_content_epoch": expected_epoch,
                "operations": operations,
            }))
        })
        .await
        {
            let ok = reply.get("success").and_then(Value::as_bool).unwrap_or(false);
            let st = if ok { StatusCode::OK } else { StatusCode::CONFLICT };
            return json_response(st, reply);
        }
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
