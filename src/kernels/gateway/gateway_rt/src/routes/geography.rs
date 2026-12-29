//! Pure-Rust geographic configuration, POI search, walking route planning,
//! `/_AMapService` security proxy, and direct route-to-`navd` execution.
//!
//! Backed by `lingtu_cloud_ai::geo` and `navd`'s native `WaypointMissionCommand`
//! (`pass_through: true`) — zero Python sidecar required on field robots.

use std::sync::Arc;
use std::time::Instant;

use axum::body::Body;
use axum::extract::{Path as AxumPath, Request, State};
use axum::response::Response;
use http::{header, HeaderValue, StatusCode};
use lingtu_cloud_ai::geo::{
    load_amap_config, plan_walking_route, proxy_amap_service, resample_route_to_map_waypoints,
    save_amap_config, search_pois, verify_amap_web_key, wrap_pi, GeoAnchor, PoiSearchRequest,
};
use lingtu_zenoh_bus::generated::enums;
use serde::Deserialize;
use serde_json::{json, Value};

use crate::http_util::{error_response, json_response, unix_now_s, JsonBody, OptionalJsonBody};
use crate::routes::diagnostics::read_gnss_location_blocking;
use crate::routes::maps::read_active_map_file;
use crate::routes::waypoints::MAX_API_WAYPOINTS;
use crate::state::{
    waypoint_loop_mode_name, waypoint_state_name, GatewayState, WaypointDispatchItem,
    WaypointMissionCommand, WaypointMissionSnapshot,
};

fn json_no_store(status: StatusCode, payload: Value) -> Response {
    let mut resp = json_response(status, payload);
    resp.headers_mut()
        .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    resp
}

async fn read_live_gnss_fix() -> Option<(f64, f64, Option<f64>)> {
    let snap = tokio::task::spawn_blocking(read_gnss_location_blocking)
        .await
        .ok()?;
    if snap.get("state").and_then(Value::as_str) != Some("ready") {
        return None;
    }
    let loc = snap.get("location")?.as_object()?;
    let lon = loc.get("longitude")?.as_f64()?;
    let lat = loc.get("latitude")?.as_f64()?;
    if !(lon.is_finite() && lat.is_finite()) {
        return None;
    }
    let yaw_enu_rad = snap
        .get("heading")
        .and_then(Value::as_object)
        .filter(|h| h.get("valid").and_then(Value::as_bool) == Some(true))
        .and_then(|h| h.get("yaw_enu_rad"))
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite());
    Some((lon, lat, yaw_enu_rad))
}

pub(crate) async fn read_live_gnss_wgs84() -> Option<(f64, f64)> {
    read_live_gnss_fix().await.map(|(lon, lat, _)| (lon, lat))
}

async fn resolve_geo_anchor(state: &Arc<GatewayState>) -> Result<(GeoAnchor, f64), String> {
    let (rx, ry, rz, ryaw, runtime_map) = {
        let tel = state.telemetry.read();
        let (x, y, z, yaw, _, _) = GatewayState::resolved_odom_pose(&tel);
        (x, y, z, yaw, tel.map_runtime.active_map_id.clone())
    };
    let maps_dir = state.config.maps_dir.clone();
    let map_anchor = tokio::task::spawn_blocking(move || {
        let active = runtime_map
            .filter(|s| !s.trim().is_empty())
            .or_else(|| read_active_map_file(&maps_dir))?;
        GeoAnchor::load_georef_json(&maps_dir.join(active).join("georef.json"))
    })
    .await
    .ok()
    .flatten();
    if let Some(anchor) = map_anchor {
        return Ok((anchor, rz));
    }

    let Some((lon, lat, heading_yaw_enu)) = read_live_gnss_fix().await else {
        return Err("gnss_location_unavailable".to_owned());
    };
    let anchor = match heading_yaw_enu {
        Some(gnss_yaw) => GeoAnchor::from_live_gnss_with_yaw(
            lat,
            lon,
            [rx, ry, rz],
            wrap_pi(ryaw - gnss_yaw),
            "live_gnss_dual_antenna",
        ),
        None => GeoAnchor::from_live_gnss(lat, lon, [rx, ry, rz]),
    };
    anchor
        .map(|a| (a, rz))
        .ok_or_else(|| "invalid_gnss_anchor".to_owned())
}

/// Plan (or reuse) a GCJ-02 walking route, project to `map`-frame ENU waypoints, and
/// dispatch directly to `navd` via `WaypointMissionCommand` (`pass_through: true`).
pub(crate) async fn dispatch_geo_route_mission(
    state: Arc<GatewayState>,
    dest_lng: f64,
    dest_lat: f64,
    dest_name: &str,
    dest_datum: &str,
    polyline_override: Option<Vec<[f64; 2]>>,
) -> Result<Value, (StatusCode, String)> {
    if !(dest_lng.is_finite() && dest_lat.is_finite()) {
        return Err((
            StatusCode::UNPROCESSABLE_ENTITY,
            "destination coordinates must be finite".to_owned(),
        ));
    }
    if state.is_estop_latched() {
        return Err((
            StatusCode::CONFLICT,
            "cannot navigate while E-stop is latched".to_owned(),
        ));
    }

    let (anchor, robot_z) = resolve_geo_anchor(&state)
        .await
        .map_err(|e| (StatusCode::CONFLICT, e))?;

    let (polyline_gcj02, distance_m, duration_s, route_source) = match polyline_override {
        Some(poly) if poly.len() >= 2 => (poly, None, None, Some("client".to_owned())),
        _ => {
            let (o_lng, o_lat, o_datum) = match read_live_gnss_wgs84().await {
                Some((lon, lat)) => (lon, lat, "WGS84"),
                None => (anchor.origin_lon_deg, anchor.origin_lat_deg, "WGS84"),
            };
            let route =
                plan_walking_route(o_lng, o_lat, o_datum, dest_lng, dest_lat, dest_datum).await;
            if !route.ok || route.polyline_gcj02.is_empty() {
                return Err((
                    StatusCode::SERVICE_UNAVAILABLE,
                    route
                        .error
                        .unwrap_or_else(|| "route_planning_failed".to_owned()),
                ));
            }
            (
                route.polyline_gcj02,
                route.distance_m,
                route.duration_s,
                route.source,
            )
        }
    };

    let map_pts = resample_route_to_map_waypoints(
        &polyline_gcj02,
        &anchor,
        robot_z,
        10.0,
        MAX_API_WAYPOINTS,
    );
    if map_pts.is_empty() {
        return Err((
            StatusCode::UNPROCESSABLE_ENTITY,
            "empty_projected_waypoints".to_owned(),
        ));
    }

    let count = map_pts.len();
    let label_dest = if dest_name.trim().is_empty() {
        "地理终点".to_owned()
    } else {
        dest_name.trim().to_owned()
    };
    let items: Vec<WaypointDispatchItem> = map_pts
        .iter()
        .enumerate()
        .map(|(idx, p)| {
            let is_last = idx + 1 == count;
            WaypointDispatchItem {
                id: format!("geo-wp-{}", idx + 1),
                label: if is_last {
                    label_dest.clone()
                } else {
                    format!("路线点 {}", idx + 1)
                },
                x: p[0],
                y: p[1],
                z: p[2],
                yaw: None,
                acceptance_radius_m: if is_last { 0.8 } else { 1.5 },
                max_speed_mps: 0.0,
                dwell_s: 0.0,
                pass_through: !is_last,
            }
        })
        .collect();

    let task_id = format!("geo-route-{}", uuid::Uuid::new_v4());
    let request_id = format!("geo-req-{}", uuid::Uuid::new_v4().simple());
    let cmd = WaypointMissionCommand {
        client_id: "geo_route".to_owned(),
        task_id: task_id.clone(),
        request_id,
        kind: enums::WaypointCommandKind::START,
        loop_mode: enums::WaypointLoopMode::ONCE,
        loop_count: 1,
        loop_interval_s: 0.0,
        failure_policy: enums::WaypointFailurePolicy::SKIP,
        max_retries: 1,
        default_speed_mps: 0.0,
        default_radius_m: 1.2,
        optimize_order: false,
        target_index: 0,
        reason: format!("geo_route:{label_dest}"),
        waypoints: items.clone(),
    };
    let backend = Arc::clone(&state.backend);
    let cmd_clone = cmd.clone();
    let outcome = tokio::task::spawn_blocking(move || backend.send_waypoint_command(&cmd_clone))
        .await
        .map_err(|e| (StatusCode::INTERNAL_SERVER_ERROR, format!("join_failed:{e}")))?
        .map_err(|e| (StatusCode::SERVICE_UNAVAILABLE, e))?;

    if !outcome.accepted {
        return Err((
            StatusCode::CONFLICT,
            format!("navigation_rejected:{}", outcome.reason),
        ));
    }

    let now = unix_now_s();
    let snap = WaypointMissionSnapshot {
        task_id: outcome.task_id.clone(),
        state: enums::WaypointMissionState::PLANNING,
        state_name: waypoint_state_name(enums::WaypointMissionState::PLANNING).to_owned(),
        loop_mode: waypoint_loop_mode_name(enums::WaypointLoopMode::ONCE).to_owned(),
        current_index: outcome.current_index,
        waypoint_count: outcome.waypoint_count.max(items.len() as u32),
        completed_waypoints: 0,
        skipped_waypoints: 0,
        current_loop: 0,
        loop_count: 1,
        reverse_leg: false,
        returning_home: false,
        remaining_distance_m: distance_m.unwrap_or(0.0),
        dwell_remaining_s: 0.0,
        current_waypoint_id: items.first().map(|w| w.id.clone()).unwrap_or_default(),
        current_waypoint_label: items.first().map(|w| w.label.clone()).unwrap_or_default(),
        reason: outcome.reason.clone(),
        disconnect_policy: "continue".to_owned(),
        waypoints: items,
        updated_at_s: now,
    };
    let snap_json = snap.to_json();
    state.sync_waypoint_checkpoint_from_snapshot(&snap);
    {
        let mut tel = state.telemetry.write();
        tel.nav.active_task_id = outcome.task_id.clone();
        tel.nav.waypoint_mission = Some(snap);
        tel.nav.updated_at = Some(Instant::now());
    }
    state.emit_event("waypoint_mission", snap_json);
    state.runtime_logs.record(
        &format!("Geo route dispatched: {}", outcome.task_id),
        "ok",
        "navigation",
        &format!("{label_dest} ({count} waypoints, anchor={})", anchor.source),
        "geo_route",
    );

    Ok(json!({
        "ok": true,
        "accepted": true,
        "running": true,
        "run_id": outcome.task_id,
        "task_id": outcome.task_id,
        "destination": label_dest,
        "waypoint_count": count,
        "distance_m": distance_m,
        "duration_s": duration_s,
        "route_source": route_source,
        "anchor_source": anchor.source,
    }))
}

// ---------------------------------------------------------------------------
// HTTP Route Handlers
// ---------------------------------------------------------------------------

#[derive(Debug, Default, Deserialize)]
pub struct SaveMapConfigBody {
    #[serde(default)]
    pub key: Option<String>,
    #[serde(default)]
    pub security_code: Option<String>,
    #[serde(default)]
    pub web_key: Option<String>,
}

pub async fn put_geography_map_config(JsonBody(body): JsonBody<SaveMapConfigBody>) -> Response {
    let res = tokio::task::spawn_blocking(move || {
        save_amap_config(
            body.key.as_deref(),
            body.security_code.as_deref(),
            body.web_key.as_deref(),
        )
    })
    .await;
    match res {
        Ok(Ok(cfg)) => json_no_store(StatusCode::OK, json!(cfg)),
        Ok(Err(msg)) => error_response(StatusCode::UNPROCESSABLE_ENTITY, "invalid_config", &msg),
        Err(e) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "config_save_failed",
            &e.to_string(),
        ),
    }
}

pub async fn get_geography_map_config() -> Response {
    let cfg = tokio::task::spawn_blocking(load_amap_config)
        .await
        .ok()
        .and_then(|c| serde_json::to_value(c).ok())
        .unwrap_or_else(|| json!({"state": "missing", "key": Value::Null, "service_host": "/_AMapService"}));
    json_no_store(StatusCode::OK, cfg)
}

#[derive(Debug, Default, Deserialize)]
pub struct VerifyKeyBody {
    #[serde(default)]
    pub web_key: Option<String>,
}

pub async fn post_geography_verify(
    OptionalJsonBody(body): OptionalJsonBody<VerifyKeyBody>,
) -> Response {
    let result = verify_amap_web_key(body.web_key.as_deref()).await;
    json_no_store(StatusCode::OK, result)
}

#[derive(Debug, Deserialize)]
pub struct GeoPointInput {
    pub longitude: f64,
    pub latitude: f64,
    #[serde(default = "default_gcj02")]
    pub datum: String,
    #[serde(default)]
    pub name: Option<String>,
}

fn default_gcj02() -> String {
    "GCJ02".to_owned()
}

#[derive(Debug, Deserialize)]
pub struct PoiSearchBody {
    pub keywords: String,
    #[serde(default)]
    pub city: String,
    #[serde(default)]
    pub location: Option<GeoPointInput>,
    #[serde(default)]
    pub bounds_gcj02: Option<[f64; 4]>,
    #[serde(default = "default_poi_limit")]
    pub limit: usize,
}

fn default_poi_limit() -> usize {
    8
}

pub async fn post_geography_poi_search(JsonBody(body): JsonBody<PoiSearchBody>) -> Response {
    if body.keywords.trim().is_empty() {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_keywords",
            "keywords are required",
        );
    }
    let location_gcj02 = body
        .location
        .filter(|l| l.longitude.is_finite() && l.latitude.is_finite())
        .map(|l| (l.longitude, l.latitude));
    let bounds_gcj02 = body
        .bounds_gcj02
        .filter(|b| b.iter().all(|v| v.is_finite()));
    let resp = search_pois(&PoiSearchRequest {
        keywords: body.keywords,
        city: body.city,
        location_gcj02,
        bounds_gcj02,
        limit: body.limit,
    })
    .await;
    let status = if resp.ok {
        StatusCode::OK
    } else {
        StatusCode::SERVICE_UNAVAILABLE
    };
    json_no_store(status, json!(resp))
}

#[derive(Debug, Deserialize)]
pub struct RoutePlanBody {
    #[serde(default)]
    pub origin: Option<GeoPointInput>,
    pub destination: GeoPointInput,
}

pub async fn post_geography_route(JsonBody(body): JsonBody<RoutePlanBody>) -> Response {
    if !(body.destination.longitude.is_finite() && body.destination.latitude.is_finite()) {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_destination",
            "destination coordinates must be finite",
        );
    }
    let (o_lng, o_lat, o_datum) = match body.origin {
        Some(o) => {
            if !(o.longitude.is_finite() && o.latitude.is_finite()) {
                return error_response(
                    StatusCode::UNPROCESSABLE_ENTITY,
                    "invalid_origin",
                    "origin coordinates must be finite",
                );
            }
            (o.longitude, o.latitude, o.datum)
        }
        None => match read_live_gnss_wgs84().await {
            Some((lon, lat)) => (lon, lat, "WGS84".to_owned()),
            None => {
                return json_no_store(
                    StatusCode::SERVICE_UNAVAILABLE,
                    json!({"ok": false, "error": "origin_unavailable"}),
                );
            }
        },
    };

    let result = plan_walking_route(
        o_lng,
        o_lat,
        &o_datum,
        body.destination.longitude,
        body.destination.latitude,
        &body.destination.datum,
    )
    .await;
    let status = if result.ok {
        StatusCode::OK
    } else {
        StatusCode::SERVICE_UNAVAILABLE
    };
    json_no_store(status, json!(result))
}

#[derive(Debug, Default, Deserialize)]
pub struct GeoNavigateBody {
    #[serde(default)]
    pub instruction: Option<String>,
    #[serde(default)]
    pub destination: Option<GeoPointInput>,
    #[serde(default)]
    pub polyline_gcj02: Option<Vec<[f64; 2]>>,
}

pub async fn post_geo_navigate(
    State(state): State<Arc<GatewayState>>,
    JsonBody(body): JsonBody<GeoNavigateBody>,
) -> Response {
    if let Some(dest) = body.destination {
        let name = dest.name.as_deref().unwrap_or("");
        return match dispatch_geo_route_mission(
            state,
            dest.longitude,
            dest.latitude,
            name,
            &dest.datum,
            body.polyline_gcj02,
        )
        .await
        {
            Ok(payload) => json_no_store(StatusCode::OK, payload),
            Err((status, reason)) => error_response(status, "geo_navigate_failed", &reason),
        };
    }

    let instr = body.instruction.unwrap_or_default().trim().to_owned();
    if instr.is_empty() {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "missing_target",
            "destination or instruction is required",
        );
    }
    let Some(agent) = state.cloud_agent.as_ref() else {
        return error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "agent_unavailable",
            "cloud agent is not configured; provide destination coordinates for direct geo navigation",
        );
    };
    let receipt = agent.submit_instruction(instr, None);
    json_no_store(
        StatusCode::ACCEPTED,
        json!({
            "ok": receipt.ok,
            "accepted": receipt.accepted,
            "running": true,
            "run_id": receipt.run_id,
            "instruction": receipt.instruction,
            "executor": receipt.executor,
        }),
    )
}

pub async fn post_geo_stop(State(state): State<Arc<GatewayState>>) -> Response {
    let active_task = state
        .telemetry
        .read()
        .nav
        .waypoint_mission
        .as_ref()
        .map(|w| w.task_id.clone())
        .unwrap_or_default();

    let backend = Arc::clone(&state.backend);
    let task_for_cancel = active_task.clone();
    let _ = tokio::task::spawn_blocking(move || {
        if !task_for_cancel.is_empty() {
            let cmd = WaypointMissionCommand {
                client_id: "geo_route".to_owned(),
                task_id: task_for_cancel,
                request_id: format!("geo-stop-{}", uuid::Uuid::new_v4().simple()),
                kind: enums::WaypointCommandKind::CANCEL,
                loop_mode: enums::WaypointLoopMode::ONCE,
                loop_count: 1,
                loop_interval_s: 0.0,
                failure_policy: enums::WaypointFailurePolicy::STOP,
                max_retries: 0,
                default_speed_mps: 0.0,
                default_radius_m: 0.0,
                optimize_order: false,
                target_index: 0,
                reason: "geo_route_stop".to_owned(),
                waypoints: Vec::new(),
            };
            let _ = backend.send_waypoint_command(&cmd);
        }
        let _ = backend.send_nav_simple(enums::NavigationCommandKind::STOP, "", "geo_route_stop");
    })
    .await;

    if let Some(agent) = state.cloud_agent.as_ref() {
        if let Some(latest) = agent.latest_run() {
            let _ = agent.cancel_run(&latest.run_id);
        }
    }

    json_no_store(
        StatusCode::OK,
        json!({"ok": true, "running": false, "stopped_task_id": active_task}),
    )
}

pub async fn get_geo_status(State(state): State<Arc<GatewayState>>) -> Response {
    let tel = state.telemetry.read();
    let wp = tel.nav.waypoint_mission.as_ref();
    let running = wp.is_some_and(|m| {
        matches!(
            m.state,
            enums::WaypointMissionState::PLANNING
                | enums::WaypointMissionState::EXECUTING
                | enums::WaypointMissionState::DWELLING
                | enums::WaypointMissionState::PAUSED
        )
    });
    json_no_store(
        StatusCode::OK,
        json!({
            "running": running,
            "run_id": wp.map(|m| m.task_id.clone()),
            "last_event": wp.map(|m| m.to_json()),
        }),
    )
}

pub async fn proxy_amap_js_service(
    AxumPath(tail): AxumPath<String>,
    req: Request,
) -> Response {
    let query = req.uri().query().unwrap_or("");
    let (status, body, content_type) = proxy_amap_service(&tail, query).await;
    let mut resp = Response::new(Body::from(body));
    *resp.status_mut() = status;
    if let Ok(ct) = HeaderValue::from_str(&content_type) {
        resp.headers_mut().insert(header::CONTENT_TYPE, ct);
    }
    resp.headers_mut()
        .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    resp
}
