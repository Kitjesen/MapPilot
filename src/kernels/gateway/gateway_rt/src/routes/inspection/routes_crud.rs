use std::fs;
use std::sync::Arc;

use axum::extract::{Path as AxumPath, Request, State};
use axum::response::Response;
use http::StatusCode;
use lingtu_inspection_core_rs::{
    FailurePolicy, Point, Route, RunState, Store,
};
use serde_json::{json, Value};

use crate::http_util::{
    error_response, is_safe_id, json_response, parse_query_map, unix_now_s, JsonBody,
};
use crate::state::GatewayState;

use super::*;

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
        points.push(Point {
            id: pid.into_bytes(),
            frame_id: if pt.frame_id.trim().is_empty() {
                b"map".to_vec()
            } else {
                pt.frame_id.trim().as_bytes().to_vec()
            },
            x_m: pt.x,
            y_m: pt.y,
            z_m: pt.z,
            has_yaw: pt.yaw.is_some(),
            yaw_rad: pt.yaw.unwrap_or(0.0),
            position_tolerance_m: pt.position_tolerance_m,
            yaw_tolerance_rad: pt.yaw_tolerance_rad,
            dwell_s: pt.dwell_s,
            action: pt.action.trim().as_bytes().to_vec(),
            enabled: pt.enabled,
        });
    }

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
    let map_epoch = input.map_content_epoch.max(1);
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
            loop_count,
            loop_interval_s,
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

