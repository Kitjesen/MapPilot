use std::path::PathBuf;
use std::sync::Arc;

use axum::extract::{Path as AxumPath, Request, State};
use axum::response::Response;
use http::StatusCode;
use serde_json::json;

use crate::http_util::{error_response, json_response, parse_query_map, JsonBody, OptionalJsonBody};
use crate::state::GatewayState;

use super::{
    load_pois_for_dir, map_dir_checked, read_active_map_file, save_pois_for_dir, CreatePoiRequest,
    DeletePoiRequest, PoiEntry,
};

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

pub async fn post_location(
    State(state): State<Arc<GatewayState>>,
    JsonBody(req): JsonBody<CreatePoiRequest>,
) -> Response {
    let dir = active_locations_dir(&state);
    let mut pois = load_pois_for_dir(&dir);
    let entry = PoiEntry {
        id: req.id.unwrap_or_else(|| uuid::Uuid::new_v4().to_string()),
        name: req.name.trim().to_owned(),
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
    json_response(StatusCode::OK, json!({"ok": true, "location": entry}))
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
    json_response(StatusCode::OK, json!({"ok": true, "deleted": name}))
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
