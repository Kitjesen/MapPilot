use std::fs;
use std::path::PathBuf;
use std::sync::Arc;

use axum::extract::{Path as AxumPath, Request, State};
use axum::response::Response;
use http::StatusCode;
use lingtu_inspection_core_rs::Store;
use serde_json::{json, Value};

use crate::http_util::{
    error_response, is_safe_id, json_response, parse_query_map, unix_now_s, JsonBody,
};
use crate::state::GatewayState;

use super::*;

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
                "scheduler_running": true,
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
            for (_, ev_id, path) in dirs {
                if evidence.len() >= limit {
                    break;
                }
                let manifest_path = path.join("manifest.json");
                let Ok(raw) = fs::read_to_string(&manifest_path) else {
                    integrity_failures += 1;
                    continue;
                };
                let Ok(manifest) = serde_json::from_str::<Value>(&raw) else {
                    integrity_failures += 1;
                    continue;
                };
                evidence.push(json!({
                    "evidence_id": ev_id,
                    "request": manifest.get("request").cloned().unwrap_or_else(|| json!({})),
                    "analysis": manifest.get("analysis").cloned().unwrap_or_else(|| json!({})),
                    "artifacts": manifest
                        .get("persistence")
                        .and_then(|p| p.get("artifacts"))
                        .cloned()
                        .unwrap_or_else(|| json!([])),
                }));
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
    let eid = evidence_id.clone();
    let res = tokio::task::spawn_blocking(move || {
        let dir = root.join("requests").join(&eid);
        let Ok(meta) = fs::symlink_metadata(&dir) else {
            return Err((
                StatusCode::NOT_FOUND,
                "inspection_evidence_not_found",
                "inspection evidence was not found".to_owned(),
            ));
        };
        if meta.file_type().is_symlink() || !meta.file_type().is_dir() {
            return Err((
                StatusCode::NOT_FOUND,
                "inspection_evidence_not_found",
                "inspection evidence was not found".to_owned(),
            ));
        }
        let manifest_path = dir.join("manifest.json");
        let raw = fs::read_to_string(&manifest_path).map_err(|_| {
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
        Ok(json!({
            "evidence_id": eid,
            "request": manifest.get("request").cloned().unwrap_or_else(|| json!({})),
            "analysis": manifest.get("analysis").cloned().unwrap_or_else(|| json!({})),
            "artifacts": manifest
                .get("persistence")
                .and_then(|p| p.get("artifacts"))
                .cloned()
                .unwrap_or_else(|| json!([])),
        }))
    })
    .await;

    match res {
        Ok(Ok(evidence)) => json_response(
            StatusCode::OK,
            json!({
                "schema_version": "lingtu.inspection.evidence.detail.v1",
                "ok": true,
                "evidence": evidence,
                "ts": unix_now_s(),
            }),
        ),
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "inspection_evidence_error",
            format!("inspection evidence lookup failed: {err}"),
        ),
    }
}
