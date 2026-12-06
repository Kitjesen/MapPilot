//! Map catalog, save/load/rename/delete, POI CRUD, and map-cloud endpoints.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::UNIX_EPOCH;

use axum::extract::State;
use axum::response::Response;
use http::StatusCode;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use crate::http_util::{error_response, json_response};
use crate::mode_controller::is_safe_map_name;
use crate::state::GatewayState;

mod editing;
mod operations;
mod points;
mod pois;
#[cfg(test)]
mod tests;

pub use editing::{
    post_build_octomap, post_crop_map, post_edit_preview, post_import_pcd, post_mark_zone,
    post_save_as, post_validate_plan, ImportPcdRequest, ValidatePlanRequest,
};
pub use operations::{
    delete_map, get_map_operation, get_map_operations, post_load_map, post_map_operation_action,
    post_rename_map, post_rename_map_legacy, post_save_map,
};
pub use points::{get_global_map_points, get_map_points, post_map_cloud_reset};
pub use pois::{
    delete_location, delete_map_poi_by_id, delete_map_poi_query, get_locations, get_map_pois,
    post_location, post_map_poi,
};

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
