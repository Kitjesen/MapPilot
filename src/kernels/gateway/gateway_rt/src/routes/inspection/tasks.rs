use std::sync::Arc;

use axum::extract::{Path as AxumPath, Request, State};
use axum::response::Response;
use http::StatusCode;
use lingtu_inspection_core_rs::{
    RunState, Store,
};
use lingtu_zenoh_bus::generated::enums;
use serde_json::{json, Value};

use crate::http_util::{
    error_response, is_safe_id, json_response, parse_query_map, unix_now_s, JsonBody,
    OptionalJsonBody,
};
use crate::state::GatewayState;

use super::*;

pub async fn get_inspection_tasks(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    let q = parse_query_map(req.uri());
    let map_filter = q.get("map_id").cloned().filter(|s| !s.is_empty());
    let route_filter = q.get("route_id").cloned().filter(|s| !s.is_empty());
    let include_terminal = q
        .get("include_terminal")
        .map(|s| matches!(s.to_ascii_lowercase().as_str(), "1" | "true" | "yes"))
        .unwrap_or(true);
    let limit = q
        .get("limit")
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(20)
        .clamp(1, 200);
    let dir = state.config.inspection_dir.clone();

    let res = tokio::task::spawn_blocking(move || {
        let tasks: Vec<InspectionTaskRecord> = load_all_tasks(&dir)
            .into_iter()
            .filter(|t| map_filter.as_deref().is_none_or(|m| t.map_id == m))
            .filter(|t| route_filter.as_deref().is_none_or(|r| t.route_id == r))
            .filter(|t| {
                include_terminal
                    || !matches!(t.state.as_str(), "succeeded" | "failed" | "cancelled")
            })
            .take(limit)
            .collect();
        tasks
    })
    .await;

    match res {
        Ok(tasks) => json_response(
            StatusCode::OK,
            json!({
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
    JsonBody(req): JsonBody<InspectionTaskStartInput>,
) -> Response {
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
            .and_then(|m| store.get(m.as_bytes(), rid_c.as_bytes()).map(|r| (m, r)))
            .or_else(|| find_route_across_maps(&store, &rid_c))
        {
            (mid, r)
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
        };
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
                "ok": true,
                "accepted": true,
                "action": "start",
                "task_id": rec.task_id,
                "request_id": rec.request_id,
                "route_id": rec.route_id,
                "map_id": rec.map_id,
                "revision": rec.route_revision,
                "state": rec.state,
            });
            state.emit_event("inspection_task", payload.clone());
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
    let res = tokio::task::spawn_blocking(move || load_task_record(&dir, &tid)).await;
    match res {
        Ok(Some(rec)) => json_response(
            StatusCode::OK,
            json!({
                "ok": true,
                "found": true,
                "task_id": rec.task_id,
                "request_id": rec.request_id,
                "route_id": rec.route_id,
                "map_id": rec.map_id,
                "route_revision": rec.route_revision,
                "state": rec.state,
                "state_code": rec.state_code,
                "product_session_id": rec.product_session_id,
                "created_at": rec.created_at,
                "updated_at": rec.updated_at,
                "reason": rec.reason,
                "timeline": rec.timeline,
            }),
        ),
        Ok(None) => error_response(
            StatusCode::NOT_FOUND,
            "inspection_task_not_found",
            format!("Inspection task '{task_id}' not found"),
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
        let Some(mut rec) = load_task_record(&dir, &tid) else {
            return Err((
                StatusCode::NOT_FOUND,
                "inspection_task_not_found",
                format!("Inspection task '{tid}' not found"),
            ));
        };
        let outcome = backend
            .send_inspection_command(cmd_kind, &tid, &rec.route_id, rec.route_revision, &reason_c)
            .map_err(|e| (StatusCode::SERVICE_UNAVAILABLE, "inspection_native_unavailable", e))?;
        if !outcome.accepted {
            return Err((
                StatusCode::CONFLICT,
                "inspection_task_rejected",
                outcome.reason,
            ));
        }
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
                "ok": true,
                "accepted": true,
                "action": action,
                "task_id": rec.task_id,
                "request_id": request_id,
                "state": rec.state,
            });
            state.emit_event("inspection_task", payload.clone());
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
    AxumPath(task_id): AxumPath<String>,
    OptionalJsonBody(req): OptionalJsonBody<InspectionTaskControlInput>,
) -> Response {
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
    let res = tokio::task::spawn_blocking(move || load_task_record(&dir, &tid)).await;
    match res {
        Ok(Some(rec)) => {
            let points = rec
                .route_snapshot
                .get("points")
                .and_then(Value::as_array)
                .map(|a| a.len())
                .unwrap_or(0);
            let evidence_count = rec
                .timeline
                .iter()
                .filter(|e| e.get("kind").and_then(Value::as_i64) == Some(5))
                .count();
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
                    "evidence": {},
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

