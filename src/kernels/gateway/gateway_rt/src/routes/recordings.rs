//! Native MCAP recording catalog, control, and blackbox HTTP routes backed by
//! `lingtu_recording_core_rs` and optional `lingtu_recorder` process coordination.

use std::collections::{HashMap, HashSet};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::Arc;
use std::time::{Duration, Instant};

use axum::body::Body;
use axum::extract::{Path as AxumPath, RawQuery, Request, State};
use axum::response::Response;
use bytes::Bytes;
use http::{header, HeaderValue, StatusCode};
use lingtu_nav_client::client::now_unix_ns;
use lingtu_recording_cli::history::{read_history_series, SeriesQuery};
use lingtu_recording_cli::preview::QueryError;
use lingtu_recording_cli::scene::{read_recorded_scene, SceneQuery};
use lingtu_recording_core_rs::camera_recording::{
    read_camera_segment_index, resolve_camera_segment_path, CameraSegment,
};
use lingtu_recording_core_rs::mcap::read_mcap_file;
use lingtu_recording_core_rs::mcap_session::MCAP_PROFILE;
use lingtu_recording_core_rs::path_util::{lexically_normal, make_absolute, weakly_canonical};
use lingtu_recording_core_rs::platform::disk_space;
use lingtu_recording_core_rs::recording_catalog::{
    inspect_recording_catalog, read_recording_manifest, recording_state_is_active,
};
use lingtu_recording_core_rs::recording_core::is_sensor_replay_topic;
use lingtu_recording_core_rs::recording_manager::{
    write_manifest, RecordingContext, RecordingIncident, RecordingState, RecordingStatus,
};
use lingtu_zenoh_bus::generated::topics::{self, TopicContract};
use percent_encoding::percent_decode_str;
use serde::Deserialize;
use serde_json::{json, Value};
use tokio::io::AsyncReadExt;
use tokio::sync::mpsc;
use tokio_stream::wrappers::ReceiverStream;

use crate::http_util::{
    error_response, is_safe_id, json_response, parse_query_map, run_blocking_result, unix_now_s,
    HttpErr, OptionalJsonBody,
};
use crate::state::{GatewayState, DEFAULT_FRESHNESS_SECS};

#[derive(Debug, Default, Deserialize)]
pub struct RecordingStartRequest {
    #[serde(default)]
    pub duration: Option<u64>,
    #[serde(default)]
    pub prefix: Option<String>,
    #[serde(default)]
    pub capture_profile: Option<String>,
    #[serde(default)]
    pub topics: Option<Vec<String>>,
    #[serde(default)]
    pub task_id: Option<String>,
    #[serde(default)]
    pub camera: Option<bool>,
    #[serde(default)]
    pub minimum_free_gib: Option<u64>,
}

#[derive(Debug, Default, Deserialize)]
pub struct RecordingStopRequest {
    #[serde(default)]
    pub expected_session_id: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct BlackboxSaveRequest {
    #[serde(default)]
    pub before_s: u32,
    #[serde(default)]
    pub after_s: u32,
    #[serde(default)]
    pub note: String,
}

fn find_recorder_binary() -> Option<PathBuf> {
    let filename = if cfg!(windows) {
        "lingtu_recorder.exe"
    } else {
        "lingtu_recorder"
    };
    let mut candidates = Vec::new();
    if let Ok(exact) = std::env::var("LINGTU_RECORDING_BIN") {
        let t = exact.trim();
        if !t.is_empty() {
            candidates.push(PathBuf::from(t));
        }
    }
    if let Ok(dir) = std::env::var("LINGTU_RECORDING_BIN_DIR") {
        let t = dir.trim();
        if !t.is_empty() {
            candidates.push(PathBuf::from(t).join(filename));
        }
    }
    if !cfg!(windows) {
        candidates.push(PathBuf::from("/opt/lingtu/current/bin/lingtu_recorder"));
    }
    candidates.push(PathBuf::from("build/native-recording").join(filename));
    candidates.into_iter().find(|p| p.is_file())
}

fn resolve_blackbox_root(recording_root: &Path) -> PathBuf {
    if let Ok(raw) = std::env::var("LINGTU_BLACKBOX_ROOT") {
        let t = raw.trim();
        if !t.is_empty() {
            return PathBuf::from(t);
        }
    }
    recording_root
        .parent()
        .map(|p| p.join("blackbox"))
        .unwrap_or_else(|| recording_root.join("_blackbox"))
}

fn blackbox_enabled() -> bool {
    std::env::var("LINGTU_BLACKBOX_ENABLED")
        .map(|v| v.trim() != "0")
        .unwrap_or(true)
}

fn run_recorder_json(bin: &Path, args: &[String]) -> Result<Value, HttpErr> {
    let output = Command::new(bin)
        .args(args)
        .output()
        .map_err(|e| {
            (
                StatusCode::SERVICE_UNAVAILABLE,
                "native_recorder_invocation_failed",
                format!("failed to execute lingtu_recorder: {e}"),
            )
        })?;
    let stdout = String::from_utf8_lossy(&output.stdout);
    let parsed: Value = serde_json::from_str(&stdout).map_err(|e| {
        (
            StatusCode::SERVICE_UNAVAILABLE,
            "native_recorder_protocol_error",
            format!("invalid lingtu_recorder JSON: {e}"),
        )
    })?;
    if parsed.get("ok") != Some(&Value::Bool(true)) {
        let err_obj = parsed.get("error");
        let code = err_obj
            .and_then(|e| e.get("code"))
            .and_then(Value::as_str)
            .unwrap_or("native_recorder_failed");
        let msg = err_obj
            .and_then(|e| e.get("message"))
            .and_then(Value::as_str)
            .unwrap_or("native recorder command failed")
            .to_owned();
        let status = match code {
            "recording_in_progress" | "multiple_recordings_active" | "recording_session_mismatch"
            | "blackbox_inactive" | "recording_control_busy" => StatusCode::CONFLICT,
            "recording_not_found" | "not_recording" => StatusCode::NOT_FOUND,
            "recording_session_invalid" | "invalid_recording_limit" => StatusCode::UNPROCESSABLE_ENTITY,
            _ => StatusCode::SERVICE_UNAVAILABLE,
        };
        return Err((status, "native_recorder_failed", format!("{code}: {msg}")));
    }
    Ok(parsed)
}

fn is_valid_prefix(prefix: &str) -> bool {
    let bytes = prefix.as_bytes();
    !bytes.is_empty()
        && bytes.len() <= 40
        && bytes[0].is_ascii_alphanumeric()
        && bytes
            .iter()
            .all(|&b| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_'))
}

fn is_valid_recorder_topic(topic: &str) -> bool {
    !topic.is_empty()
        && topic.len() <= 256
        && !topic.starts_with('-')
        && !topic.chars().any(|c| c.is_whitespace() || c.is_control())
}

fn public_manifest(raw: &Value) -> Value {
    let mut out = serde_json::Map::new();
    for key in [
        "version",
        "session_id",
        "state",
        "created_at_unix_ns",
        "started_at_unix_ns",
        "ended_at_unix_ns",
        "context",
        "error",
        "incident",
    ] {
        if let Some(v) = raw.get(key) {
            out.insert(key.to_owned(), v.clone());
        }
    }
    let mut children_out = Vec::new();
    let mut artifacts_out = Vec::new();
    if let Some(children) = raw.get("children").and_then(Value::as_array) {
        for child in children {
            let Some(obj) = child.as_object() else {
                continue;
            };
            let arts: Vec<String> = obj
                .get("artifacts")
                .and_then(Value::as_array)
                .map(|arr| {
                    arr.iter()
                        .filter_map(Value::as_str)
                        .filter(|s| !s.is_empty())
                        .map(str::to_owned)
                        .collect()
                })
                .unwrap_or_default();
            for art in &arts {
                artifacts_out.push(json!({
                    "path": art,
                    "download": format!("files/{art}"),
                }));
            }
            children_out.push(json!({
                "name": obj.get("name").cloned().unwrap_or(Value::Null),
                "required": obj.get("required").cloned().unwrap_or(Value::Null),
                "artifacts": arts,
                "selected_topics": obj.get("selected_topics").cloned().unwrap_or_else(|| json!([])),
                "required_topics": obj.get("required_topics").cloned().unwrap_or_else(|| json!([])),
                "exit_code": obj.get("exit_code").cloned().unwrap_or(Value::Null),
            }));
        }
    }
    out.insert("children".to_owned(), Value::Array(children_out));
    out.insert("artifacts".to_owned(), Value::Array(artifacts_out));
    Value::Object(out)
}

fn catalog_err_response(code: Option<&str>, msg: &str) -> Response {
    let err_code = code.unwrap_or("recording_catalog_error");
    let status = match err_code {
        "multiple_recordings_active" | "recording_in_progress" => StatusCode::CONFLICT,
        "recording_not_found" => StatusCode::NOT_FOUND,
        _ => StatusCode::SERVICE_UNAVAILABLE,
    };
    error_response(status, err_code, msg)
}

fn builtin_topic_catalog() -> Value {
    json!({
        "ok": true,
        "topics": [
            {"topic": "/slam/odometry", "wire_key": "rt/slam/odometry", "group": "localization", "default": true},
            {"topic": "/slam/localization_health", "wire_key": "rt/slam/localization_health", "group": "localization", "default": true},
            {"topic": "/gnss/fix", "wire_key": "rt/gnss/fix", "group": "localization", "default": true},
            {"topic": "/gnss/odom", "wire_key": "rt/gnss/odom", "group": "localization", "default": true},
            {"topic": "/gnss/heading", "wire_key": "rt/gnss/heading", "group": "localization", "default": true},
            {"topic": "/gnss/status", "wire_key": "rt/gnss/status", "group": "localization", "default": true},
            {"topic": "/slam/registered_cloud", "wire_key": "rt/slam/registered_cloud", "group": "perception", "default": true},
            {"topic": "/nav/state", "wire_key": "rt/nav/state", "group": "navigation", "default": true},
            {"topic": "/nav/cmd_vel", "wire_key": "rt/nav/cmd_vel", "group": "navigation", "default": true},
            {"topic": "/nav/global_path", "wire_key": "rt/nav/global_path", "group": "navigation", "default": true},
            {"topic": "/nav/local_path", "wire_key": "rt/nav/local_path", "group": "navigation", "default": true},
            {"topic": "/driver/control_state", "wire_key": "rt/driver/control_state", "group": "driver", "default": true},
            {"topic": "/imu/body", "wire_key": "rt/imu/body", "group": "sensors", "default": false},
            {"topic": "/robot/joint_states", "wire_key": "rt/robot/joint_states", "group": "sensors", "default": false},
            {"topic": "/maps/state", "wire_key": "rt/maps/state", "group": "maps", "default": false}
        ],
        "presets": [
            {"id": "generic-sensors-v1", "label": "Generic Sensors", "profile": "sensors"},
            {"id": "inspection-evidence-v1", "label": "Inspection Evidence", "profile": "evidence"},
            {"id": "nav-debug-v1", "label": "Navigation Debug", "profile": "debug"}
        ],
        "camera": {
            "supported": !cfg!(windows),
            "label": "Camera Video",
            "source": "color_shared_memory",
        }
    })
}

pub async fn get_recordings(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    let q = parse_query_map(req.uri());
    let limit = match q.get("limit") {
        Some(raw) => match raw.parse::<usize>() {
            Ok(n) if (1..=256).contains(&n) => n,
            _ => {
                return error_response(
                    StatusCode::UNPROCESSABLE_ENTITY,
                    "invalid_recording_limit",
                    "recording list limit must be between 1 and 256",
                );
            }
        },
        None => 100,
    };

    let root = state.config.recording_root.clone();
    let res = tokio::task::spawn_blocking(move || inspect_recording_catalog(&root, 256, 2048)).await;
    match res {
        Ok(Ok(snap)) => {
            let truncated = snap.sessions.len() > limit;
            let sessions: Vec<Value> = snap
                .sessions
                .iter()
                .take(limit)
                .map(|s| {
                    let parsed = serde_json::from_str::<Value>(&s.manifest_json).ok();
                    json!({
                        "session_id": s.session_id,
                        "state": s.state,
                        "created_at_unix_ns": parsed.as_ref().and_then(|v| v.get("created_at_unix_ns")).cloned(),
                        "started_at_unix_ns": parsed.as_ref().and_then(|v| v.get("started_at_unix_ns")).cloned(),
                        "ended_at_unix_ns": parsed.as_ref().and_then(|v| v.get("ended_at_unix_ns")).cloned(),
                    })
                })
                .collect();
            json_response(
                StatusCode::OK,
                json!({
                    "ok": true,
                    "sessions": sessions,
                    "count": sessions.len(),
                    "truncated": truncated,
                    "disk_free": snap.disk_free_bytes,
                    "disk_total": snap.disk_total_bytes,
                }),
            )
        }
        Ok(Err(err)) => catalog_err_response(err.catalog_code(), err.message()),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "recording_list_error",
            format!("recording list failed: {err}"),
        ),
    }
}

pub async fn get_recordings_catalog(State(state): State<Arc<GatewayState>>) -> Response {
    if !state.config.no_zenoh {
        let res = tokio::task::spawn_blocking(move || {
            let bin = find_recorder_binary()?;
            run_recorder_json(&bin, &["topics".to_owned(), "--json".to_owned()]).ok()
        })
        .await;
        if let Ok(Some(payload)) = res {
            if payload.get("topics").is_some() && payload.get("presets").is_some() {
                return json_response(
                    StatusCode::OK,
                    json!({
                        "ok": true,
                        "topics": payload["topics"],
                        "presets": payload["presets"],
                        "camera": {
                            "supported": !cfg!(windows),
                            "label": "Camera Video",
                            "source": "color_shared_memory",
                        },
                    }),
                );
            }
        }
    }
    json_response(StatusCode::OK, builtin_topic_catalog())
}

pub async fn get_recordings_status(State(state): State<Arc<GatewayState>>) -> Response {
    let root = state.config.recording_root.clone();
    let res = tokio::task::spawn_blocking(move || {
        let has_bin = find_recorder_binary().is_some();
        (has_bin, inspect_recording_catalog(&root, 256, 2048))
    })
    .await;

    match res {
        Ok((has_bin, Ok(snap))) => {
            if let Some(sel) = snap.selected {
                let parsed = serde_json::from_str::<Value>(&sel.manifest_json).ok();
                let started_ns = parsed
                    .as_ref()
                    .and_then(|v| v.get("started_at_unix_ns"))
                    .and_then(Value::as_u64);
                let ended_ns = parsed
                    .as_ref()
                    .and_then(|v| v.get("ended_at_unix_ns"))
                    .and_then(Value::as_u64);
                let err_msg = parsed
                    .as_ref()
                    .and_then(|v| v.get("error"))
                    .and_then(Value::as_str)
                    .map(str::to_owned);
                let active = recording_state_is_active(&sel.state);
                let duration_s = started_ns
                    .map(|s| {
                        let end = ended_ns.unwrap_or_else(now_unix_ns);
                        end.saturating_sub(s) as f64 / 1e9
                    })
                    .unwrap_or(0.0);
                {
                    let mut tel = state.telemetry.write();
                    tel.recording.active = active;
                    tel.recording.state = sel.state.clone();
                    tel.recording.session_id = Some(sel.session_id.clone());
                    tel.recording.updated_at = Some(Instant::now());
                }
                json_response(
                    StatusCode::OK,
                    json!({
                        "available": has_bin || state.config.no_zenoh,
                        "healthy": sel.state != "failed",
                        "backend": "native_mcap",
                        "state": sel.state,
                        "session_id": sel.session_id,
                        "recording": active,
                        "path": Value::Null,
                        "duration_s": duration_s,
                        "size_bytes": snap.selected_size_bytes,
                        "size_truncated": snap.selected_size_truncated,
                        "pid": Value::Null,
                        "exit_code": Value::Null,
                        "disk_free": snap.disk_free_bytes,
                        "disk_total": snap.disk_total_bytes,
                        "error": err_msg,
                    }),
                )
            } else {
                {
                    let mut tel = state.telemetry.write();
                    tel.recording.active = false;
                    tel.recording.state = "idle".to_owned();
                    tel.recording.session_id = None;
                    tel.recording.updated_at = Some(Instant::now());
                }
                json_response(
                    StatusCode::OK,
                    json!({
                        "available": has_bin || state.config.no_zenoh,
                        "healthy": true,
                        "backend": "native_mcap",
                        "state": "idle",
                        "session_id": Value::Null,
                        "recording": false,
                        "path": Value::Null,
                        "duration_s": 0.0,
                        "size_bytes": 0,
                        "size_truncated": false,
                        "pid": Value::Null,
                        "exit_code": Value::Null,
                        "disk_free": snap.disk_free_bytes,
                        "disk_total": snap.disk_total_bytes,
                        "error": Value::Null,
                    }),
                )
            }
        }
        Ok((_, Err(err))) => catalog_err_response(err.catalog_code(), err.message()),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "recording_status_error",
            format!("recording status failed: {err}"),
        ),
    }
}

pub async fn get_recordings_streams(State(state): State<Arc<GatewayState>>) -> Response {
    let tel = state.telemetry.read();
    let freshness = Duration::from_secs(DEFAULT_FRESHNESS_SECS);
    let streams = vec![
        json!({
            "topic": "/slam/odometry",
            "active": tel.odom.is_fresh(freshness),
            "age_ms": tel.odom.age_ms(),
        }),
        json!({
            "topic": "/nav/state",
            "active": tel.nav.nav_state_updated_at.is_some_and(|t| t.elapsed() <= freshness),
            "age_ms": tel.nav.nav_state_updated_at.map(|t| t.elapsed().as_millis() as u64),
        }),
        json!({
            "topic": "/slam/localization_health",
            "active": tel.localization.updated_at.is_some_and(|t| t.elapsed() <= freshness),
            "age_ms": tel.localization.updated_at.map(|t| t.elapsed().as_millis() as u64),
        }),
        json!({
            "topic": "/imu/body",
            "active": tel.imu.updated_at.is_some_and(|t| t.elapsed() <= freshness),
            "age_ms": tel.imu.updated_at.map(|t| t.elapsed().as_millis() as u64),
        }),
        json!({
            "topic": "/maps/state",
            "active": tel.map_runtime.updated_at.is_some_and(|t| t.elapsed() <= freshness),
            "age_ms": tel.map_runtime.updated_at.map(|t| t.elapsed().as_millis() as u64),
        }),
    ];
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "available": true,
            "zenoh_live": state.backend.is_live_zenoh(),
            "streams": streams,
            "ts": unix_now_s(),
        }),
    )
}

pub async fn post_recordings_start(
    State(state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<RecordingStartRequest>,
) -> Response {
    let duration = req.duration.unwrap_or(0);
    if duration > 86_400 {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_recording_duration",
            "recording duration must be between 0 and 86400 seconds",
        );
    }
    let prefix = req
        .prefix
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or("recording")
        .to_owned();
    if !is_valid_prefix(&prefix) {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_recording_prefix",
            "recording prefix must use 1-40 ASCII letters, digits, '-' or '_'",
        );
    }
    let capture_profile = req
        .capture_profile
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or("sensors")
        .to_owned();
    if !matches!(capture_profile.as_str(), "sensors" | "evidence" | "debug") {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_recording_capture_profile",
            "capture_profile must be 'sensors', 'evidence', or 'debug'",
        );
    }
    let minimum_free_gib = req.minimum_free_gib.unwrap_or(5);
    if !(1..=1000).contains(&minimum_free_gib) {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_recording_minimum_free_gib",
            "minimum_free_gib must be between 1 and 1000",
        );
    }
    let camera = req.camera.unwrap_or(false);
    let task_id = req.task_id.as_deref().map(str::trim).unwrap_or("").to_owned();
    if !task_id.is_empty() && !is_safe_id(&task_id) {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_recording_task_id",
            "recording task_id must start with an ASCII alphanumeric character and use only [A-Za-z0-9._-]",
        );
    }
    let topics = match req.topics {
        Some(list) => {
            for t in &list {
                if !is_valid_recorder_topic(t) {
                    return error_response(
                        StatusCode::UNPROCESSABLE_ENTITY,
                        "invalid_recording_topic",
                        "recording topics must be non-empty, must not start with '-', and must not contain whitespace or control characters",
                    );
                }
            }
            Some(list)
        }
        None => None,
    };

    if state.active_recording_state_async().await.is_some() {
        return error_response(
            StatusCode::CONFLICT,
            "recording_in_progress",
            "A recording session is already active",
        );
    }

    let root = state.config.recording_root.clone();
    let no_zenoh = state.config.no_zenoh;
    let domain_id = state.config.domain_id;
    let mode_name = state.mode_controller.current_status().mode;
    let product_session_id = state.session_id.clone();
    let robot_id = state.config.robot_name.clone();

    let prefix_c = prefix.clone();
    let profile_c = capture_profile.clone();
    let task_id_c = task_id.clone();
    let topics_c = topics.clone();

    let start_res = tokio::task::spawn_blocking(move || {
        if !no_zenoh {
            if let Some(bin) = find_recorder_binary() {
                let is_inspection_evidence = !task_id_c.is_empty();
                let preset = if is_inspection_evidence {
                    "inspection-evidence-v1"
                } else {
                    match profile_c.as_str() {
                        "evidence" => "inspection-evidence-v1",
                        "debug" => "nav-debug-v1",
                        _ => "generic-sensors-v1",
                    }
                };
                // Recorder CLI requires --product inspection and non-empty --product-session-id
                // whenever --inspection-task-id is supplied.
                let recorder_product = if is_inspection_evidence {
                    "inspection".to_owned()
                } else {
                    mode_name
                };
                let session_arg = if product_session_id.trim().is_empty() {
                    "persistent".to_owned()
                } else {
                    product_session_id.clone()
                };
                let mut args = vec![
                    "start".to_owned(),
                    "--root".to_owned(),
                    root.to_string_lossy().into_owned(),
                    "--prefix".to_owned(),
                    prefix_c.clone(),
                    "--seconds".to_owned(),
                    duration.to_string(),
                    "--dds".to_owned(),
                    "on".to_owned(),
                    "--camera".to_owned(),
                    if camera { "on" } else { "off" }.to_owned(),
                    "--dds-preset".to_owned(),
                    preset.to_owned(),
                    "--dds-domain".to_owned(),
                    domain_id.to_string(),
                    "--min-free-gib".to_owned(),
                    minimum_free_gib.to_string(),
                    "--product".to_owned(),
                    recorder_product,
                    "--product-session-id".to_owned(),
                    session_arg,
                    "--robot-id".to_owned(),
                    robot_id,
                ];
                if is_inspection_evidence {
                    args.push("--inspection-task-id".to_owned());
                    args.push(task_id_c);
                }
                if let Some(ref topic_list) = topics_c {
                    for topic in topic_list {
                        args.push("--dds-topic".to_owned());
                        args.push(topic.clone());
                    }
                }
                let payload = run_recorder_json(&bin, &args)?;
                let session_id = payload
                    .get("session")
                    .and_then(|s| s.get("session_id"))
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_owned();
                let st = payload
                    .get("state")
                    .and_then(Value::as_str)
                    .unwrap_or("recording")
                    .to_owned();
                return Ok::<(String, String), (StatusCode, &'static str, String)>((session_id, st));
            }
            return Err((
                StatusCode::SERVICE_UNAVAILABLE,
                "recorder_unavailable",
                "lingtu_recorder binary is not installed".to_owned(),
            ));
        }

        // Offline/mock or local catalog fallback: create a canonical validated session manifest
        // via `lingtu_recording_core_rs::recording_manager::write_manifest` so catalog inspection
        // and `mode_controller`'s active-recording safety gate stay 100% authoritative.
        fs::create_dir_all(&root).map_err(|e| {
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                "recording_start_failed",
                format!("failed to create recording root: {e}"),
            )
        })?;
        let now_ns = now_unix_ns();
        let short_id = &uuid::Uuid::new_v4().simple().to_string()[..8];
        let session_id = format!("{prefix_c}_{short_id}");
        let raw_dir = root.join(&session_id);
        fs::create_dir_all(&raw_dir).map_err(|e| {
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                "recording_start_failed",
                format!("failed to create session directory: {e}"),
            )
        })?;
        let session_dir = weakly_canonical(&raw_dir)
            .or_else(|_| make_absolute(&raw_dir).map(|p| lexically_normal(&p)))
            .unwrap_or(raw_dir);
        let avail = disk_space(&root).map(|s| s.available_bytes).unwrap_or(0);
        let mut status = RecordingStatus {
            session_id: session_id.clone(),
            session_directory: session_dir,
            context: RecordingContext {
                product: mode_name,
                product_session_id,
                robot_id,
                task_id: task_id_c,
            },
            manager_process_id: (std::process::id() as i64).max(2),
            manager_boot_id: String::new(),
            state: RecordingState::Recording,
            created_at_unix_ns: now_ns,
            started_at_unix_ns: now_ns,
            ended_at_unix_ns: 0,
            minimum_free_bytes: minimum_free_gib.saturating_mul(1024 * 1024 * 1024),
            available_bytes_at_start: avail,
            children: Vec::new(),
            error: String::new(),
            incident: None,
        };
        write_manifest(&mut status).map_err(|e| {
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                "recording_start_failed",
                format!("failed to write recording manifest: {}", e.message()),
            )
        })?;
        Ok((session_id, "recording".to_owned()))
    })
    .await;

    match start_res {
        Ok(Ok((session_id, rec_state))) => {
            {
                let mut tel = state.telemetry.write();
                tel.recording.active = recording_state_is_active(&rec_state);
                tel.recording.state = rec_state.clone();
                tel.recording.session_id = Some(session_id.clone());
                tel.recording.updated_at = Some(Instant::now());
            }
            state.runtime_logs.record(
                &format!("Recording started: {session_id}"),
                "ok",
                "task",
                &format!("profile={capture_profile}"),
                "recordings",
            );
            let payload = json!({
                "ok": true,
                "status": "started",
                "state": rec_state,
                "backend": "native_mcap",
                "session_id": session_id,
                "path": Value::Null,
                "pid": Value::Null,
                "duration": duration,
                "prefix": prefix,
                "capture_profile": capture_profile,
                "topics": topics,
                "task_id": if task_id.is_empty() { Value::Null } else { Value::String(task_id) },
                "camera": camera,
                "minimum_free_gib": minimum_free_gib,
            });
            state.emit_event("recording", payload.clone());
            json_response(StatusCode::OK, payload)
        }
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "recording_start_error",
            format!("recording start task failed: {err}"),
        ),
    }
}

pub async fn post_recordings_stop(
    State(state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<RecordingStopRequest>,
) -> Response {
    if let Some(ref expected) = req.expected_session_id {
        if !is_safe_id(expected) {
            return error_response(
                StatusCode::UNPROCESSABLE_ENTITY,
                "recording_session_invalid",
                "Invalid expected_session_id",
            );
        }
    }

    let root = state.config.recording_root.clone();
    let no_zenoh = state.config.no_zenoh;
    let expected = req.expected_session_id.clone();

    let stop_res = tokio::task::spawn_blocking(move || {
        if !no_zenoh {
            if let Some(bin) = find_recorder_binary() {
                let mut args = vec![
                    "stop".to_owned(),
                    "--root".to_owned(),
                    root.to_string_lossy().into_owned(),
                ];
                if let Some(ref sid) = expected {
                    args.push("--session-id".to_owned());
                    args.push(sid.clone());
                }
                let payload = run_recorder_json(&bin, &args)?;
                let sid = payload
                    .get("session")
                    .and_then(|s| s.get("session_id"))
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_owned();
                let st = payload
                    .get("state")
                    .and_then(Value::as_str)
                    .unwrap_or("completed")
                    .to_owned();
                return Ok::<(String, String), (StatusCode, &'static str, String)>((sid, st));
            }
        }

        let snap = inspect_recording_catalog(&root, 256, 2048).map_err(|e| {
            (
                StatusCode::SERVICE_UNAVAILABLE,
                "recording_catalog_error",
                e.message().to_owned(),
            )
        })?;
        let Some(active) = snap
            .selected
            .filter(|s| recording_state_is_active(&s.state))
        else {
            return Err((
                StatusCode::NOT_FOUND,
                "not_recording",
                "No active recording session to stop".to_owned(),
            ));
        };
        if let Some(ref want) = expected {
            if active.session_id != *want {
                return Err((
                    StatusCode::CONFLICT,
                    "recording_session_mismatch",
                    format!(
                        "Active recording '{}' does not match expected '{want}'",
                        active.session_id
                    ),
                ));
            }
        }

        let parsed: Value = serde_json::from_str(&active.manifest_json).unwrap_or_else(|_| json!({}));
        let ctx_obj = parsed.get("context");
        let mut status = RecordingStatus {
            session_id: active.session_id.clone(),
            session_directory: active.session_directory.clone(),
            context: RecordingContext {
                product: ctx_obj
                    .and_then(|c| c.get("product"))
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_owned(),
                product_session_id: ctx_obj
                    .and_then(|c| c.get("product_session_id"))
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_owned(),
                robot_id: ctx_obj
                    .and_then(|c| c.get("robot_id"))
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_owned(),
                task_id: ctx_obj
                    .and_then(|c| c.get("task_id"))
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_owned(),
            },
            manager_process_id: active.manager_process_id.max(2),
            manager_boot_id: active.manager_boot_id.clone(),
            state: RecordingState::Completed,
            created_at_unix_ns: parsed
                .get("created_at_unix_ns")
                .and_then(Value::as_u64)
                .unwrap_or(0),
            started_at_unix_ns: parsed
                .get("started_at_unix_ns")
                .and_then(Value::as_u64)
                .unwrap_or(0),
            ended_at_unix_ns: now_unix_ns(),
            minimum_free_bytes: parsed
                .get("storage")
                .and_then(|s| s.get("minimum_free_bytes"))
                .and_then(Value::as_u64)
                .unwrap_or(0),
            available_bytes_at_start: parsed
                .get("storage")
                .and_then(|s| s.get("available_bytes_at_start"))
                .and_then(Value::as_u64)
                .unwrap_or(0),
            children: Vec::new(),
            error: String::new(),
            incident: None,
        };
        write_manifest(&mut status).map_err(|e| {
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                "recording_stop_failed",
                format!("failed to finalize recording manifest: {}", e.message()),
            )
        })?;
        Ok((active.session_id, "completed".to_owned()))
    })
    .await;

    match stop_res {
        Ok(Ok((session_id, rec_state))) => {
            {
                let mut tel = state.telemetry.write();
                tel.recording.active = false;
                tel.recording.state = rec_state.clone();
                tel.recording.session_id = Some(session_id.clone());
                tel.recording.updated_at = Some(Instant::now());
            }
            state.runtime_logs.record(
                &format!("Recording stopped: {session_id}"),
                "ok",
                "task",
                &rec_state,
                "recordings",
            );
            let payload = json!({
                "ok": true,
                "status": rec_state,
                "state": rec_state,
                "backend": "native_mcap",
                "session_id": session_id,
                "path": Value::Null,
                "pid": Value::Null,
            });
            state.emit_event("recording", payload.clone());
            json_response(StatusCode::OK, payload)
        }
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "recording_stop_error",
            format!("recording stop task failed: {err}"),
        ),
    }
}

pub async fn get_recording_detail(
    State(state): State<Arc<GatewayState>>,
    AxumPath(session_id): AxumPath<String>,
) -> Response {
    if !is_safe_id(&session_id) {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "recording_session_invalid",
            "recording session id must start with an ASCII alphanumeric character and use only [A-Za-z0-9._-]",
        );
    }
    let root = state.config.recording_root.clone();
    let sid = session_id.clone();
    match run_blocking_result("recording_detail_error", "recording detail", move || {
        let dir = root.join(&sid);
        let Ok(meta) = fs::symlink_metadata(&dir) else {
            return Err((
                StatusCode::NOT_FOUND,
                "recording_not_found",
                format!("Recording '{sid}' not found"),
            ));
        };
        if meta.file_type().is_symlink() || !meta.file_type().is_dir() {
            return Err((
                StatusCode::NOT_FOUND,
                "recording_not_found",
                format!("Recording '{sid}' not found"),
            ));
        }
        let manifest = read_recording_manifest(&dir).map_err(|e| {
            (
                StatusCode::SERVICE_UNAVAILABLE,
                "recording_manifest_invalid",
                e.message().to_owned(),
            )
        })?;
        let parsed: Value = serde_json::from_str(&manifest.manifest_json).map_err(|e| {
            (
                StatusCode::SERVICE_UNAVAILABLE,
                "recording_manifest_invalid",
                format!("invalid manifest JSON: {e}"),
            )
        })?;
        Ok(public_manifest(&parsed))
    })
    .await
    {
        Ok(session) => json_response(StatusCode::OK, json!({"ok": true, "session": session})),
        Err(resp) => resp,
    }
}

pub async fn delete_recording(
    State(state): State<Arc<GatewayState>>,
    AxumPath(session_id): AxumPath<String>,
) -> Response {
    if !is_safe_id(&session_id) {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "recording_session_invalid",
            "recording session id must start with an ASCII alphanumeric character and use only [A-Za-z0-9._-]",
        );
    }

    let root = state.config.recording_root.clone();
    let sid = session_id.clone();
    if let Err(resp) = run_blocking_result("recording_delete_error", "recording delete", move || {
        let dir = root.join(&sid);
        let Ok(meta) = fs::symlink_metadata(&dir) else {
            return Err((
                StatusCode::NOT_FOUND,
                "recording_not_found",
                format!("Recording '{sid}' not found"),
            ));
        };
        if meta.file_type().is_symlink() || !meta.file_type().is_dir() {
            return Err((
                StatusCode::BAD_REQUEST,
                "recording_session_invalid",
                "Refusing to delete non-directory or symlink recording entry".to_owned(),
            ));
        }
        // Verify canonical path containment inside recording_root.
        let canon_root = fs::canonicalize(&root).map_err(|e| {
            (
                StatusCode::SERVICE_UNAVAILABLE,
                "recording_remove_failed",
                format!("failed to canonicalize recording root: {e}"),
            )
        })?;
        let canon_dir = fs::canonicalize(&dir).map_err(|e| {
            (
                StatusCode::SERVICE_UNAVAILABLE,
                "recording_remove_failed",
                format!("failed to canonicalize session dir: {e}"),
            )
        })?;
        if canon_dir.parent() != Some(canon_root.as_path()) {
            return Err((
                StatusCode::FORBIDDEN,
                "path_forbidden",
                "Recording path escaped recording root".to_owned(),
            ));
        }
        if let Ok(manifest) = read_recording_manifest(&dir) {
            if recording_state_is_active(&manifest.state) {
                return Err((
                    StatusCode::CONFLICT,
                    "recording_in_progress",
                    "Cannot delete an active recording session; stop it first".to_owned(),
                ));
            }
        }
        fs::remove_dir_all(&canon_dir).map_err(|e| {
            (
                StatusCode::SERVICE_UNAVAILABLE,
                "recording_remove_failed",
                format!("failed to remove recording directory: {e}"),
            )
        })?;
        Ok(())
    })
    .await
    {
        return resp;
    }
    state.emit_event("recording_deleted", json!({"session_id": session_id}));
    json_response(
        StatusCode::OK,
        json!({"ok": true, "deleted": true, "session_id": session_id}),
    )
}

pub async fn get_blackbox_status(State(state): State<Arc<GatewayState>>) -> Response {
    let bb_root = resolve_blackbox_root(&state.config.recording_root);
    let enabled = blackbox_enabled();
    let no_zenoh = state.config.no_zenoh;

    if !no_zenoh {
        let root_s = bb_root.to_string_lossy().into_owned();
        let res = tokio::task::spawn_blocking(move || {
            let bin = find_recorder_binary()?;
            run_recorder_json(&bin, &["blackbox".to_owned(), "--root".to_owned(), root_s]).ok()
        })
        .await;
        if let Ok(Some(payload)) = res {
            let win_start = payload
                .get("window_start_ns")
                .and_then(Value::as_u64)
                .unwrap_or(0);
            let now_ns = payload.get("now_ns").and_then(Value::as_u64).unwrap_or(0);
            let retained_s = if win_start > 0 && now_ns >= win_start {
                (now_ns - win_start) as f64 / 1e9
            } else {
                0.0
            };
            return json_response(
                StatusCode::OK,
                json!({
                    "ok": true,
                    "available": true,
                    "enabled": enabled,
                    "state": payload.get("state").and_then(Value::as_str).unwrap_or("idle"),
                    "session_id": payload.get("session_id").cloned().unwrap_or(Value::Null),
                    "segments": payload.get("segments").and_then(Value::as_u64).unwrap_or(0),
                    "bytes": payload.get("bytes").and_then(Value::as_u64).unwrap_or(0),
                    "retained_s": retained_s,
                    "disk_free": payload.get("disk_free").and_then(Value::as_u64).unwrap_or(0),
                    "disk_total": payload.get("disk_total").and_then(Value::as_u64).unwrap_or(0),
                    "events": payload.get("events").cloned().unwrap_or_else(|| json!([])),
                }),
            );
        }
    }

    let local = state.blackbox_local.lock().clone();
    let retained_s = if local.active && local.started_ns > 0 {
        now_unix_ns().saturating_sub(local.started_ns) as f64 / 1e9
    } else {
        0.0
    };
    let root_clone = state.config.recording_root.clone();
    let (has_bin, disk_free, disk_total) = tokio::task::spawn_blocking(move || {
        let has_bin = find_recorder_binary().is_some();
        let probe = if root_clone.exists() {
            root_clone
        } else {
            PathBuf::from(".")
        };
        let (free, total) = disk_space(&probe)
            .map(|s| (s.available_bytes, s.total_bytes))
            .unwrap_or((0, 0));
        (has_bin, free, total)
    })
    .await
    .unwrap_or((false, 0, 0));

    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "available": state.config.no_zenoh || has_bin,
            "enabled": enabled,
            "state": if local.active { "recording" } else { "idle" },
            "session_id": local.session_id,
            "segments": if local.active { 1 } else { 0 },
            "bytes": 0,
            "retained_s": retained_s,
            "disk_free": disk_free,
            "disk_total": disk_total,
            "events": local.events,
        }),
    )
}

pub async fn post_blackbox_start(State(state): State<Arc<GatewayState>>) -> Response {
    let bb_root = resolve_blackbox_root(&state.config.recording_root);
    let rec_root = state.config.recording_root.clone();
    let no_zenoh = state.config.no_zenoh;
    let domain_id = state.config.domain_id;

    if !no_zenoh {
        let bb_s = bb_root.to_string_lossy().into_owned();
        let inc_s = rec_root.to_string_lossy().into_owned();
        match run_blocking_result("blackbox_start_error", "blackbox start", move || {
            let Some(bin) = find_recorder_binary() else {
                return Err((
                    StatusCode::SERVICE_UNAVAILABLE,
                    "recorder_unavailable",
                    "lingtu_recorder binary is not installed".to_owned(),
                ));
            };
            let args = vec![
                "start".to_owned(),
                "--root".to_owned(),
                bb_s,
                "--prefix".to_owned(),
                "blackbox".to_owned(),
                "--seconds".to_owned(),
                "0".to_owned(),
                "--dds".to_owned(),
                "on".to_owned(),
                "--camera".to_owned(),
                "off".to_owned(),
                "--dds-preset".to_owned(),
                "nav-debug-v1".to_owned(),
                "--dds-domain".to_owned(),
                domain_id.to_string(),
                "--dds-segment-seconds".to_owned(),
                "60".to_owned(),
                "--dds-retain-gib".to_owned(),
                "8".to_owned(),
                "--min-free-gib".to_owned(),
                "2".to_owned(),
                "--incident-root".to_owned(),
                inc_s,
            ];
            run_recorder_json(&bin, &args)
        })
        .await
        {
            Ok(_) => return get_blackbox_status(State(state)).await,
            Err(resp) => return resp,
        }
    }

    {
        let mut local = state.blackbox_local.lock();
        if !local.active {
            local.active = true;
            local.started_ns = now_unix_ns();
            local.session_id = Some(format!(
                "blackbox_{}",
                &uuid::Uuid::new_v4().simple().to_string()[..8]
            ));
        }
    }
    get_blackbox_status(State(state)).await
}

pub async fn post_blackbox_save(
    State(state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<BlackboxSaveRequest>,
) -> Response {
    if req.before_s > 3600 || req.after_s > 600 || req.note.chars().count() > 200 {
        return error_response(
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_blackbox_request",
            "before_s <= 3600, after_s <= 600, and note <= 200 chars required",
        );
    }

    let bb_root = resolve_blackbox_root(&state.config.recording_root);
    let no_zenoh = state.config.no_zenoh;
    if !no_zenoh {
        let bb_s = bb_root.to_string_lossy().into_owned();
        let note = req.note.clone();
        let before_s = req.before_s;
        let after_s = req.after_s;
        match run_blocking_result("blackbox_save_error", "blackbox save", move || {
            let Some(bin) = find_recorder_binary() else {
                return Ok(None);
            };
            let mut args = vec![
                "mark".to_owned(),
                "--root".to_owned(),
                bb_s,
                "--kind".to_owned(),
                "manual".to_owned(),
            ];
            if !note.is_empty() {
                args.push("--note".to_owned());
                args.push(note);
            }
            if before_s > 0 {
                args.push("--before".to_owned());
                args.push(before_s.to_string());
            }
            if after_s > 0 {
                args.push("--after".to_owned());
                args.push(after_s.to_string());
            }
            run_recorder_json(&bin, &args).map(Some)
        })
        .await
        {
            Ok(Some(mark)) => {
                return json_response(
                    StatusCode::OK,
                    json!({
                        "ok": true,
                        "t_ns": mark.get("t_ns").cloned().unwrap_or_else(|| json!(now_unix_ns())),
                        "kind": mark.get("kind").and_then(Value::as_str).unwrap_or("manual"),
                    }),
                );
            }
            Ok(None) => {}
            Err(resp) => return resp,
        }
    }

    let t_ns = now_unix_ns();
    let source_sid = {
        let mut local = state.blackbox_local.lock();
        if !local.active {
            return error_response(
                StatusCode::CONFLICT,
                "blackbox_inactive",
                "Blackbox recorder is not running; start blackbox first",
            );
        }
        let ev = json!({
            "t_ns": t_ns,
            "kind": "manual",
            "note": req.note,
            "before_s": req.before_s,
            "after_s": req.after_s,
        });
        local.events.push(ev);
        local.session_id.clone().unwrap_or_default()
    };

    // Export an incident recording session into `recording_root` so it shows up in GET /api/v1/recordings.
    let root = state.config.recording_root.clone();
    let note_c = req.note.clone();
    let before_ns = (req.before_s as u64).saturating_mul(1_000_000_000);
    let after_ns = (req.after_s as u64).saturating_mul(1_000_000_000);
    let incident_id = tokio::task::spawn_blocking(move || {
        let _ = fs::create_dir_all(&root);
        let sid = format!("incident_{}", &uuid::Uuid::new_v4().simple().to_string()[..8]);
        let raw_dir = root.join(&sid);
        if fs::create_dir_all(&raw_dir).is_ok() {
            let dir = weakly_canonical(&raw_dir)
                .or_else(|_| make_absolute(&raw_dir).map(|p| lexically_normal(&p)))
                .unwrap_or(raw_dir);
            let mut status = RecordingStatus {
                session_id: sid.clone(),
                session_directory: dir,
                context: RecordingContext::default(),
                manager_process_id: (std::process::id() as i64).max(2),
                manager_boot_id: String::new(),
                state: RecordingState::Completed,
                created_at_unix_ns: t_ns,
                started_at_unix_ns: t_ns.saturating_sub(before_ns),
                ended_at_unix_ns: t_ns.saturating_add(after_ns),
                minimum_free_bytes: 0,
                available_bytes_at_start: 0,
                children: Vec::new(),
                error: String::new(),
                incident: Some(RecordingIncident {
                    kind: "manual".to_owned(),
                    detail: note_c,
                    trigger_unix_ns: t_ns,
                    window_start_unix_ns: t_ns.saturating_sub(before_ns),
                    window_end_unix_ns: t_ns.saturating_add(after_ns),
                    source_session_id: source_sid,
                }),
            };
            let _ = write_manifest(&mut status);
            return Some(sid);
        }
        None
    })
    .await
    .ok()
    .flatten();

    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "t_ns": t_ns,
            "kind": "manual",
            "session_id": incident_id,
        }),
    )
}

fn validate_session_dir(root: &Path, id: &str) -> Result<PathBuf, HttpErr> {
    if !is_safe_id(id) {
        return Err((
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_recording_id",
            "Invalid recording session id".to_owned(),
        ));
    }
    let dir = root.join(id);
    if !dir.is_dir() {
        return Err((
            StatusCode::NOT_FOUND,
            "recording_not_found",
            format!("Recording '{id}' not found"),
        ));
    }
    Ok(dir)
}

const STREAM_CHUNK_BYTES: usize = 64 * 1024;
const STREAM_CHANNEL_CAPACITY: usize = 4;

fn load_session_manifest(root: &Path, id: &str) -> Result<(PathBuf, Value), HttpErr> {
    let dir = validate_session_dir(root, id)?;
    let raw_str = fs::read_to_string(dir.join("session.json")).map_err(|_| {
        (
            StatusCode::NOT_FOUND,
            "recording_not_found",
            format!("Recording manifest missing for '{id}'"),
        )
    })?;
    let manifest: Value = serde_json::from_str(&raw_str).map_err(|e| {
        (
            StatusCode::CONFLICT,
            "recording_manifest_invalid",
            format!("Invalid recording manifest: {e}"),
        )
    })?;
    Ok((dir, manifest))
}

fn ensure_terminal_session(manifest: &Value) -> Result<(), HttpErr> {
    let state = manifest.get("state").and_then(Value::as_str).unwrap_or("");
    if matches!(state, "completed" | "failed") {
        Ok(())
    } else {
        Err((
            StatusCode::CONFLICT,
            "recording_not_terminal",
            "Recording artifacts are available only after the session stops".to_owned(),
        ))
    }
}

fn normalize_declared_rel_path(rel: &str) -> Result<String, HttpErr> {
    if rel.is_empty()
        || rel.starts_with('/')
        || rel.contains('\\')
        || rel.contains('\0')
        || rel.chars().any(|c| c.is_control())
    {
        return Err((
            StatusCode::UNPROCESSABLE_ENTITY,
            "recording_artifact_invalid",
            "Recording artifact must be a relative declared path".to_owned(),
        ));
    }
    let mut parts = Vec::new();
    for seg in rel.split('/') {
        if seg.is_empty() || seg == "." || seg == ".." {
            return Err((
                StatusCode::UNPROCESSABLE_ENTITY,
                "recording_artifact_invalid",
                "Recording artifact must be a relative declared path".to_owned(),
            ));
        }
        parts.push(seg);
    }
    if parts.is_empty() {
        return Err((
            StatusCode::UNPROCESSABLE_ENTITY,
            "recording_artifact_invalid",
            "Recording artifact must be a relative declared path".to_owned(),
        ));
    }
    Ok(parts.join("/"))
}

fn manifest_declares_artifact(manifest: &Value, normalized: &str) -> bool {
    manifest
        .get("children")
        .and_then(Value::as_array)
        .is_some_and(|children| {
            children.iter().any(|child| {
                child
                    .get("artifacts")
                    .and_then(Value::as_array)
                    .is_some_and(|arts| {
                        arts.iter()
                            .filter_map(Value::as_str)
                            .any(|item| item == normalized)
                    })
            })
        })
}

/// Resolve a file declared by one terminal native recording manifest.
fn resolve_declared_session_file(
    session_dir: &Path,
    manifest: &Value,
    artifact_name: &str,
) -> Result<(PathBuf, String, u64), HttpErr> {
    ensure_terminal_session(manifest)?;
    let normalized = normalize_declared_rel_path(artifact_name)?;
    if !manifest_declares_artifact(manifest, &normalized) {
        return Err((
            StatusCode::NOT_FOUND,
            "recording_artifact_not_found",
            "Recording artifact is not declared by the session".to_owned(),
        ));
    }
    let target = session_dir.join(&normalized);
    let meta = fs::metadata(&target).map_err(|_| {
        (
            StatusCode::NOT_FOUND,
            "recording_artifact_not_found",
            "Recording artifact does not exist".to_owned(),
        )
    })?;
    if !meta.is_file() {
        return Err((
            StatusCode::UNPROCESSABLE_ENTITY,
            "recording_artifact_invalid",
            "Recording artifact is not a regular file".to_owned(),
        ));
    }
    Ok((target, normalized, meta.len()))
}

fn resolve_dds_mcap_artifact(root: &Path, id: &str) -> Result<(PathBuf, Value), HttpErr> {
    let (dir, manifest) = load_session_manifest(root, id)?;
    if let Some(children) = manifest.get("children").and_then(Value::as_array) {
        for child in children {
            if child.get("name").and_then(Value::as_str) != Some("dds") {
                continue;
            }
            if let Some(arts) = child.get("artifacts").and_then(Value::as_array) {
                for name in arts.iter().filter_map(Value::as_str) {
                    if name.ends_with(".mcap") || name.ends_with(".mcap.tmp") {
                        let (path, _, _) = resolve_declared_session_file(&dir, &manifest, name)?;
                        return Ok((path, manifest));
                    }
                }
            }
        }
    }
    Err((
        StatusCode::NOT_FOUND,
        "recording_dds_artifact_missing",
        "Recording has no declared DDS MCAP artifact".to_owned(),
    ))
}

fn find_topic_contract(name: &str) -> Option<&'static TopicContract> {
    let trimmed = name.trim();
    if trimmed.is_empty() {
        return None;
    }
    let with_slash = if trimmed.starts_with('/') {
        trimmed.to_owned()
    } else if let Some(rest) = trimmed.strip_prefix("rt/") {
        format!("/{rest}")
    } else {
        format!("/{trimmed}")
    };
    let wire_candidate = if trimmed.starts_with("rt/") {
        trimmed.to_owned()
    } else {
        format!("rt/{}", trimmed.trim_start_matches('/'))
    };
    topics::ALL_TOPICS.iter().find(|c| {
        c.topic == trimmed
            || c.topic == with_slash
            || c.wire_key == trimmed
            || c.wire_key == wire_candidate
    })
}

fn inspect_mcap_summary(path: &Path, manifest: &Value) -> Result<Value, HttpErr> {
    let parsed = read_mcap_file(path).map_err(|e| {
        (
            StatusCode::UNPROCESSABLE_ENTITY,
            "recording_summary_failed",
            format!("Failed to inspect MCAP recording: {e}"),
        )
    })?;
    let mut counts: HashMap<u16, u64> = HashMap::new();
    let mut start_ns = u64::MAX;
    let mut end_ns = 0u64;
    for msg in &parsed.messages {
        *counts.entry(msg.channel_id).or_insert(0) += 1;
        start_ns = start_ns.min(msg.log_time);
        end_ns = end_ns.max(msg.log_time);
    }
    if parsed.messages.is_empty() {
        start_ns = 0;
    }

    let mut topic_counts: HashMap<String, u64> = HashMap::new();
    let mut topic_rows: Vec<(String, Value)> = Vec::new();
    for (id, ch) in &parsed.channels {
        let canonical = ch
            .metadata
            .get("lingtu.canonical_topic")
            .cloned()
            .unwrap_or_else(|| {
                find_topic_contract(&ch.topic)
                    .map(|c| c.topic.to_owned())
                    .unwrap_or_else(|| ch.topic.clone())
            });
        let idl_type = ch
            .metadata
            .get("lingtu.idl_type")
            .cloned()
            .or_else(|| parsed.schemas.get(&ch.schema_id).map(|s| s.name.clone()))
            .unwrap_or_default();
        let count = counts.get(id).copied().unwrap_or(0);
        *topic_counts.entry(canonical.clone()).or_insert(0) += count;
        topic_rows.push((
            canonical.clone(),
            json!({
                "topic": canonical,
                "dds_topic": ch.topic,
                "type_name": idl_type,
                "message_count": count,
                "replayable": is_sensor_replay_topic(&ch.topic),
            }),
        ));
    }
    topic_rows.sort_by(|a, b| a.0.cmp(&b.0));
    let topics_json: Vec<Value> = topic_rows.into_iter().map(|(_, v)| v).collect();

    let mut missing_topics = Vec::new();
    if let Some(children) = manifest.get("children").and_then(Value::as_array) {
        for child in children {
            if child.get("name").and_then(Value::as_str) != Some("dds") {
                continue;
            }
            if let Some(selected) = child.get("selected_topics").and_then(Value::as_array) {
                for topic in selected.iter().filter_map(Value::as_str) {
                    if topic_counts.get(topic).copied().unwrap_or(0) == 0 {
                        missing_topics.push(topic.to_owned());
                    }
                }
            }
        }
    }

    Ok(json!({
        "version": 1,
        "ok": true,
        "profile": parsed.header.profile,
        "message_count": parsed.messages.len() as u64,
        "start_time_ns": start_ns,
        "end_time_ns": end_ns,
        "duration_ns": end_ns.saturating_sub(start_ns),
        "topics": topics_json,
        "missing_topics": missing_topics,
    }))
}

fn validate_mcap_artifact(path: &Path) -> Result<Value, HttpErr> {
    let parsed = read_mcap_file(path).map_err(|e| {
        (
            StatusCode::UNPROCESSABLE_ENTITY,
            "recording_validation_failed",
            format!("MCAP validation failed: {e}"),
        )
    })?;
    if parsed.footer.is_none() {
        return Err((
            StatusCode::UNPROCESSABLE_ENTITY,
            "recording_validation_failed",
            "MCAP file is truncated or missing its footer".to_owned(),
        ));
    }
    if parsed.header.profile != MCAP_PROFILE {
        return Err((
            StatusCode::UNPROCESSABLE_ENTITY,
            "recording_validation_failed",
            format!(
                "Unexpected MCAP profile '{}' (expected '{MCAP_PROFILE}')",
                parsed.header.profile
            ),
        ));
    }

    let mut validated_messages = 0u64;
    let mut skipped_record_only = 0u64;
    for msg in &parsed.messages {
        let Some(ch) = parsed.channels.get(&msg.channel_id) else {
            return Err((
                StatusCode::UNPROCESSABLE_ENTITY,
                "recording_validation_failed",
                format!("MCAP message references missing channel {}", msg.channel_id),
            ));
        };
        if ch.message_encoding != "cdr" {
            return Err((
                StatusCode::UNPROCESSABLE_ENTITY,
                "recording_validation_failed",
                format!("MCAP channel {} is not native cdr", ch.topic),
            ));
        }
        let Some(contract) = find_topic_contract(&ch.topic) else {
            return Err((
                StatusCode::UNPROCESSABLE_ENTITY,
                "recording_validation_failed",
                format!("MCAP contains unknown topic: {}", ch.topic),
            ));
        };
        if msg.data.len() < 4 {
            return Err((
                StatusCode::UNPROCESSABLE_ENTITY,
                "recording_validation_failed",
                format!("MCAP CDR payload is truncated on {}", ch.topic),
            ));
        }
        if !is_sensor_replay_topic(contract.wire_key) {
            skipped_record_only += 1;
        }
        validated_messages += 1;
    }

    if validated_messages == 0 {
        return Err((
            StatusCode::UNPROCESSABLE_ENTITY,
            "recording_validation_failed",
            "MCAP recording contains no valid messages".to_owned(),
        ));
    }

    Ok(json!({
        "version": 1,
        "ok": true,
        "mode": "validate",
        "validated_messages": validated_messages,
        "skipped_record_only": skipped_record_only,
    }))
}

fn guess_artifact_content_type(path: &Path) -> &'static str {
    match path
        .extension()
        .and_then(|e| e.to_str())
        .map(|s| s.to_ascii_lowercase())
        .as_deref()
    {
        Some("json") => "application/json",
        Some("jsonl" | "ndjson") => "application/x-ndjson",
        Some("txt" | "log" | "csv") => "text/plain; charset=utf-8",
        Some("jpg" | "jpeg") => "image/jpeg",
        Some("png") => "image/png",
        Some("mkv") => "video/x-matroska",
        Some("mp4") => "video/mp4",
        _ => "application/octet-stream",
    }
}

pub async fn get_recording_file(
    State(state): State<Arc<GatewayState>>,
    AxumPath((id, artifact_path)): AxumPath<(String, String)>,
) -> Response {
    let root = state.config.recording_root.clone();
    let (file_path, ct, size) = match run_blocking_result(
        "artifact_error",
        "recording file lookup",
        move || {
            let (dir, manifest) = load_session_manifest(&root, &id)?;
            let (file, _normalized, size) =
                resolve_declared_session_file(&dir, &manifest, &artifact_path)?;
            Ok((file.clone(), guess_artifact_content_type(&file), size))
        },
    )
    .await
    {
        Ok(info) => info,
        Err(resp) => return resp,
    };

    let mut file = match tokio::fs::File::open(&file_path).await {
        Ok(f) => f,
        Err(e) => {
            return error_response(
                StatusCode::SERVICE_UNAVAILABLE,
                "recording_artifact_unavailable",
                format!("Failed to open recording artifact: {e}"),
            );
        }
    };
    let filename = file_path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("artifact")
        .replace('"', "_");

    let (tx, rx) = mpsc::channel::<Result<Bytes, std::io::Error>>(STREAM_CHANNEL_CAPACITY);
    tokio::spawn(async move {
        let mut buf = vec![0u8; STREAM_CHUNK_BYTES];
        let mut remaining = size;
        while remaining > 0 {
            let want = (remaining as usize).min(buf.len());
            match file.read(&mut buf[..want]).await {
                Ok(0) => {
                    let _ = tx
                        .send(Err(std::io::Error::new(
                            std::io::ErrorKind::UnexpectedEof,
                            "artifact truncated while streaming",
                        )))
                        .await;
                    return;
                }
                Ok(n) => {
                    remaining -= n as u64;
                    if tx.send(Ok(Bytes::copy_from_slice(&buf[..n]))).await.is_err() {
                        return;
                    }
                }
                Err(e) => {
                    let _ = tx.send(Err(e)).await;
                    return;
                }
            }
        }
    });

    let mut resp = Response::new(Body::from_stream(ReceiverStream::new(rx)));
    *resp.status_mut() = StatusCode::OK;
    resp.headers_mut()
        .insert(header::CONTENT_TYPE, HeaderValue::from_static(ct));
    if let Ok(len_hdr) = HeaderValue::from_str(&size.to_string()) {
        resp.headers_mut().insert(header::CONTENT_LENGTH, len_hdr);
    }
    if let Ok(disp) = HeaderValue::from_str(&format!("attachment; filename=\"{filename}\"")) {
        resp.headers_mut().insert(header::CONTENT_DISPOSITION, disp);
    }
    resp.headers_mut()
        .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    resp
}

pub async fn get_recording_summary(
    State(state): State<Arc<GatewayState>>,
    AxumPath(id): AxumPath<String>,
) -> Response {
    let root = state.config.recording_root.clone();
    match run_blocking_result("recording_summary_error", "recording summary", move || {
        let (mcap_path, manifest) = resolve_dds_mcap_artifact(&root, &id)?;
        let summary = inspect_mcap_summary(&mcap_path, &manifest)?;
        Ok(json!({
            "ok": true,
            "session_id": id,
            "summary": summary,
        }))
    })
    .await
    {
        Ok(val) => json_response(StatusCode::OK, val),
        Err(resp) => resp,
    }
}

pub async fn get_recording_events(
    State(state): State<Arc<GatewayState>>,
    AxumPath(id): AxumPath<String>,
) -> Response {
    let root = state.config.recording_root.clone();
    match run_blocking_result("recording_events_error", "recording events", move || {
        let dir = validate_session_dir(&root, &id)?;
        let mut events = Vec::new();
        for name in ["events.jsonl", "incidents.jsonl"] {
            if let Ok(raw) = fs::read_to_string(dir.join(name)) {
                for line in raw.lines().map(str::trim).filter(|l| !l.is_empty()) {
                    if let Ok(val) = serde_json::from_str::<Value>(line) {
                        events.push(val);
                    }
                }
            }
        }
        Ok(json!({
            "ok": true,
            "session_id": id,
            "count": events.len(),
            "events": events,
            "ts": unix_now_s(),
        }))
    })
    .await
    {
        Ok(val) => json_response(StatusCode::OK, val),
        Err(resp) => resp,
    }
}

pub(crate) fn build_ustar_header(full_path: &str, size: u64, mtime: u64) -> [u8; 512] {
    let (prefix, name) = if full_path.len() <= 100 {
        ("", full_path)
    } else {
        full_path
            .char_indices()
            .find_map(|(idx, ch)| {
                (ch == '/' && idx <= 155 && full_path.len() - idx - 1 <= 100)
                    .then(|| (&full_path[..idx], &full_path[idx + 1..]))
            })
            .unwrap_or(("", full_path))
    };
    let mut header = [0u8; 512];
    let nb = name.as_bytes();
    header[..nb.len().min(100)].copy_from_slice(&nb[..nb.len().min(100)]);
    header[100..108].copy_from_slice(b"0000644\0");
    header[108..116].copy_from_slice(b"0000000\0");
    header[116..124].copy_from_slice(b"0000000\0");
    let size_oct = format!("{:011o}\0", size & 0o777_7777_7777);
    header[124..136].copy_from_slice(size_oct.as_bytes());
    let mtime_oct = format!("{:011o}\0", mtime & 0o777_7777_7777);
    header[136..148].copy_from_slice(mtime_oct.as_bytes());
    header[148..156].fill(b' ');
    header[156] = b'0';
    header[257..263].copy_from_slice(b"ustar\0");
    header[263..265].copy_from_slice(b"00");
    let pb = prefix.as_bytes();
    header[345..345 + pb.len().min(155)].copy_from_slice(&pb[..pb.len().min(155)]);
    let cksum: u32 = header.iter().map(|&b| b as u32).sum();
    let cksum_oct = format!("{cksum:06o}\0 ");
    header[148..156].copy_from_slice(cksum_oct.as_bytes());
    header
}

pub async fn get_recording_archive(
    State(state): State<Arc<GatewayState>>,
    AxumPath(id): AxumPath<String>,
) -> Response {
    let root = state.config.recording_root.clone();
    let (prefix, pub_manifest_bytes, entries) = match run_blocking_result(
        "recording_archive_error",
        "recording archive",
        move || {
            let (dir, manifest) = load_session_manifest(&root, &id)?;
            ensure_terminal_session(&manifest)?;

            let mut seen = HashSet::new();
            let mut entries: Vec<(String, PathBuf, u64)> = Vec::new();
            if let Some(children) = manifest.get("children").and_then(Value::as_array) {
                for child in children {
                    let Some(arts) = child.get("artifacts").and_then(Value::as_array) else {
                        continue;
                    };
                    for raw_name in arts.iter().filter_map(Value::as_str) {
                        if !seen.insert(raw_name.to_owned()) {
                            continue;
                        }
                        let (file_path, rel_posix, size) =
                            resolve_declared_session_file(&dir, &manifest, raw_name)?;
                        entries.push((rel_posix, file_path, size));
                    }
                }
            }

            let mut pub_bytes = serde_json::to_vec_pretty(&public_manifest(&manifest))
                .unwrap_or_else(|_| b"{}".to_vec());
            pub_bytes.push(b'\n');
            let prefix = manifest
                .get("session_id")
                .and_then(Value::as_str)
                .filter(|s| is_safe_id(s))
                .unwrap_or(&id)
                .to_owned();
            Ok((prefix, pub_bytes, entries))
        },
    )
    .await
    {
        Ok(v) => v,
        Err(resp) => return resp,
    };

    let (tx, rx) = mpsc::channel::<Result<Bytes, std::io::Error>>(STREAM_CHANNEL_CAPACITY);
    let mtime = unix_now_s() as u64;
    let stream_prefix = prefix.clone();
    tokio::spawn(async move {
        let manifest_hdr = build_ustar_header(
            &format!("{stream_prefix}/session.json"),
            pub_manifest_bytes.len() as u64,
            mtime,
        );
        if tx.send(Ok(Bytes::copy_from_slice(&manifest_hdr))).await.is_err() {
            return;
        }
        let manifest_len = pub_manifest_bytes.len();
        if tx.send(Ok(Bytes::from(pub_manifest_bytes))).await.is_err() {
            return;
        }
        let rem = manifest_len % 512;
        if rem != 0 && tx.send(Ok(Bytes::from(vec![0u8; 512 - rem]))).await.is_err() {
            return;
        }

        let mut buf = vec![0u8; STREAM_CHUNK_BYTES];
        for (rel_posix, file_path, declared_size) in entries {
            let mut file = match tokio::fs::File::open(&file_path).await {
                Ok(f) => f,
                Err(e) => {
                    let _ = tx.send(Err(e)).await;
                    return;
                }
            };
            let size = file
                .metadata()
                .await
                .map(|m| m.len())
                .unwrap_or(declared_size);
            let hdr = build_ustar_header(
                &format!("{stream_prefix}/{rel_posix}"),
                size,
                mtime,
            );
            if tx.send(Ok(Bytes::copy_from_slice(&hdr))).await.is_err() {
                return;
            }
            let mut remaining = size;
            while remaining > 0 {
                let want = (remaining as usize).min(buf.len());
                match file.read(&mut buf[..want]).await {
                    Ok(0) => {
                        let _ = tx
                            .send(Err(std::io::Error::new(
                                std::io::ErrorKind::UnexpectedEof,
                                "artifact truncated during archive stream",
                            )))
                            .await;
                        return;
                    }
                    Ok(n) => {
                        remaining -= n as u64;
                        if tx.send(Ok(Bytes::copy_from_slice(&buf[..n]))).await.is_err() {
                            return;
                        }
                    }
                    Err(e) => {
                        let _ = tx.send(Err(e)).await;
                        return;
                    }
                }
            }
            let pad = (size % 512) as usize;
            if pad != 0 && tx.send(Ok(Bytes::from(vec![0u8; 512 - pad]))).await.is_err() {
                return;
            }
        }
        let _ = tx.send(Ok(Bytes::from(vec![0u8; 1024]))).await;
    });

    let mut resp = Response::new(Body::from_stream(ReceiverStream::new(rx)));
    *resp.status_mut() = StatusCode::OK;
    resp.headers_mut().insert(
        header::CONTENT_TYPE,
        HeaderValue::from_static("application/x-tar"),
    );
    if let Ok(hdr) = HeaderValue::from_str(&format!("attachment; filename=\"{prefix}.tar\"")) {
        resp.headers_mut().insert(header::CONTENT_DISPOSITION, hdr);
    }
    resp.headers_mut()
        .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    resp
}

pub async fn post_recording_validate(
    State(state): State<Arc<GatewayState>>,
    AxumPath(id): AxumPath<String>,
) -> Response {
    let root = state.config.recording_root.clone();
    match run_blocking_result("recording_validate_error", "recording validation", move || {
        let (mcap_path, _manifest) = resolve_dds_mcap_artifact(&root, &id)?;
        let validation = validate_mcap_artifact(&mcap_path)?;
        Ok(json!({
            "ok": true,
            "valid": true,
            "session_id": id,
            "validation": validation,
        }))
    })
    .await
    {
        Ok(val) => json_response(StatusCode::OK, val),
        Err(resp) => resp,
    }
}

fn decode_query_part(raw: &str) -> String {
    let space_fixed = raw.replace('+', " ");
    percent_decode_str(&space_fixed)
        .decode_utf8_lossy()
        .into_owned()
}

fn parse_query_pairs(raw: Option<&str>) -> Vec<(String, String)> {
    raw.unwrap_or("")
        .split('&')
        .filter(|part| !part.is_empty())
        .map(|part| match part.split_once('=') {
            Some((k, v)) => (decode_query_part(k), decode_query_part(v)),
            None => (decode_query_part(part), String::new()),
        })
        .collect()
}

fn parse_finite_f64(raw: &str, name: &str, code: &'static str) -> Result<f64, HttpErr> {
    let parsed = raw.trim().parse::<f64>().map_err(|_| {
        (
            StatusCode::BAD_REQUEST,
            code,
            format!("Invalid '{name}' query parameter"),
        )
    })?;
    if !parsed.is_finite() {
        return Err((
            StatusCode::BAD_REQUEST,
            code,
            format!("Query parameter '{name}' must be finite"),
        ));
    }
    Ok(parsed)
}

fn parse_usize_param(raw: &str, name: &str, code: &'static str) -> Result<usize, HttpErr> {
    raw.trim().parse::<usize>().map_err(|_| {
        (
            StatusCode::BAD_REQUEST,
            code,
            format!("Invalid '{name}' query parameter"),
        )
    })
}

fn map_query_error(err: QueryError) -> HttpErr {
    let status = if err.code.ends_with("invalid_query")
        || err.code.ends_with("unsupported_topic")
        || err.code.ends_with("unsupported_field")
        || err.code.ends_with("unknown_field")
    {
        StatusCode::BAD_REQUEST
    } else {
        StatusCode::UNPROCESSABLE_ENTITY
    };
    (status, err.code, err.message)
}

fn parse_u64_json_field(val: &Value, key: &str) -> Option<u64> {
    match val.get(key)? {
        Value::String(s) => s.parse::<u64>().ok(),
        Value::Number(n) => n.as_u64(),
        _ => None,
    }
}

fn collect_camera_indexes(session_dir: &Path) -> Result<Vec<(PathBuf, CameraSegment)>, HttpErr> {
    let mut index_paths = Vec::new();
    for dir in [session_dir.to_path_buf(), session_dir.join("camera")] {
        let Ok(entries) = fs::read_dir(&dir) else {
            continue;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            let Some(name) = path.file_name().and_then(|n| n.to_str()) else {
                continue;
            };
            if name.starts_with("camera_") && name.ends_with(".mcap") && path.is_file() {
                index_paths.push(path);
            }
        }
    }
    index_paths.sort();

    let mut out = Vec::new();
    for index_path in index_paths {
        let segments = read_camera_segment_index(&index_path).map_err(|e| {
            (
                StatusCode::UNPROCESSABLE_ENTITY,
                "recording_camera_index_invalid",
                e.message().to_owned(),
            )
        })?;
        for seg in segments {
            out.push((index_path.clone(), seg));
        }
    }
    out.sort_by(|(_, a), (_, b)| {
        a.camera_id
            .cmp(&b.camera_id)
            .then_with(|| a.index.cmp(&b.index))
    });
    Ok(out)
}

fn segment_coverage_end_ns(seg: &CameraSegment) -> u64 {
    let period_ns = if seg.nominal_fps.is_finite() && seg.nominal_fps > 0.0 {
        (1e9 / seg.nominal_fps).round() as u64
    } else {
        0
    };
    seg.end_time_ns.saturating_add(period_ns)
}

fn ns_delta_s(ts_ns: u64, base_ns: u64) -> f64 {
    (ts_ns as i128 - base_ns as i128) as f64 / 1e9
}

fn segment_covers_ns(seg: &CameraSegment, target_ns: u64) -> bool {
    if target_ns < seg.start_time_ns {
        return false;
    }
    if seg.nominal_fps.is_finite() && seg.nominal_fps > 0.0 {
        target_ns < segment_coverage_end_ns(seg)
    } else {
        target_ns <= seg.end_time_ns
    }
}

// Return only frames at or before target_ns so RecordingVisuals never drops future-timestamped frames.
fn frame_at_or_before(seg: &CameraSegment, target_ns: u64) -> Option<(usize, u64, &'static str)> {
    if target_ns < seg.start_time_ns {
        return None;
    }
    if !seg.frame_timestamps_ns.is_empty() {
        let stamps = &seg.frame_timestamps_ns;
        let pos = stamps.partition_point(|&ts| ts <= target_ns);
        if pos == 0 {
            return None;
        }
        let idx = pos - 1;
        return Some((idx, stamps[idx], "frame_timestamp_index"));
    }

    let fps = if seg.nominal_fps.is_finite() && seg.nominal_fps > 0.0 {
        seg.nominal_fps
    } else {
        30.0
    };
    let dt_s = ns_delta_s(target_ns, seg.start_time_ns).max(0.0);
    let max_idx = seg.frame_count.saturating_sub(1);
    let idx = ((dt_s * fps).floor() as u64).min(max_idx) as usize;
    let source_ns = seg
        .start_time_ns
        .saturating_add(((idx as f64) * (1e9 / fps)).floor() as u64)
        .min(target_ns);
    Some((idx, source_ns, "segment_cfr_estimate"))
}

pub async fn get_recording_series(
    State(state): State<Arc<GatewayState>>,
    AxumPath(id): AxumPath<String>,
    RawQuery(raw_query): RawQuery,
) -> Response {
    let pairs = parse_query_pairs(raw_query.as_deref());
    let mut query = SeriesQuery::default();
    let mut topic_seen = false;
    for (k, v) in pairs {
        match k.as_str() {
            "topic" => {
                topic_seen = !v.trim().is_empty();
                query.topic = v.trim().to_owned();
            }
            "field" => query.field = v.trim().to_owned(),
            "start" => match parse_finite_f64(&v, "start", "recording_series_invalid_query") {
                Ok(val) => query.start_s = val,
                Err((st, code, msg)) => return error_response(st, code, msg),
            },
            "end" => {
                if !v.trim().is_empty() {
                    match parse_finite_f64(&v, "end", "recording_series_invalid_query") {
                        Ok(val) => query.end_s = Some(val),
                        Err((st, code, msg)) => return error_response(st, code, msg),
                    }
                }
            }
            "max_points" => {
                match parse_usize_param(&v, "max_points", "recording_series_invalid_query") {
                    Ok(val) => query.max_points = val,
                    Err((st, code, msg)) => return error_response(st, code, msg),
                }
            }
            _ => {}
        }
    }
    if !topic_seen {
        return error_response(
            StatusCode::BAD_REQUEST,
            "recording_series_invalid_query",
            "Missing 'topic' query parameter",
        );
    }

    let root = state.config.recording_root.clone();
    match run_blocking_result("recording_series_error", "recording series", move || {
        let (mcap_path, _manifest) = resolve_dds_mcap_artifact(&root, &id)?;
        let series = read_history_series(&mcap_path, &query).map_err(map_query_error)?;
        let series_val: Value = serde_json::from_str(&series.json()).map_err(|e| {
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                "recording_series_error",
                format!("failed to serialize recording series: {e}"),
            )
        })?;
        Ok(json!({
            "ok": true,
            "session_id": id,
            "series": series_val,
        }))
    })
    .await
    {
        Ok(val) => json_response(StatusCode::OK, val),
        Err(resp) => resp,
    }
}

pub async fn get_recording_scene_info(
    State(state): State<Arc<GatewayState>>,
    AxumPath(id): AxumPath<String>,
    RawQuery(raw_query): RawQuery,
) -> Response {
    let mut query = SceneQuery {
        info: true,
        ..SceneQuery::default()
    };
    let mut custom_paths = Vec::new();
    for (k, v) in parse_query_pairs(raw_query.as_deref()) {
        match k.as_str() {
            "cloud_topic" if !v.trim().is_empty() => query.cloud_topic = v.trim().to_owned(),
            "pose_topic" if !v.trim().is_empty() => query.pose_topic = v.trim().to_owned(),
            "path_topic" if !v.trim().is_empty() => custom_paths.push(v.trim().to_owned()),
            _ => {}
        }
    }
    if !custom_paths.is_empty() {
        query.path_topics = custom_paths;
    }

    let root = state.config.recording_root.clone();
    match run_blocking_result("recording_scene_error", "recording scene info", move || {
        let (session_dir, manifest) = load_session_manifest(&root, &id)?;
        ensure_terminal_session(&manifest)?;
        let rec_state = manifest
            .get("state")
            .and_then(|v| v.as_str())
            .unwrap_or("unknown")
            .to_owned();

        let dds_scene_val: Option<Value> = match resolve_dds_mcap_artifact(&root, &id) {
            Ok((mcap_path, _)) => {
                let scene = read_recorded_scene(&mcap_path, &query).map_err(map_query_error)?;
                let parsed: Value = serde_json::from_str(&scene.json()).map_err(|e| {
                    (
                        StatusCode::INTERNAL_SERVER_ERROR,
                        "recording_scene_error",
                        format!("failed to serialize recording scene: {e}"),
                    )
                })?;
                Some(parsed)
            }
            Err((StatusCode::NOT_FOUND, _, _)) => None,
            Err(err) => return Err(err),
        };

        let camera_entries = collect_camera_indexes(&session_dir)?;
        let mut session_start_ns = dds_scene_val
            .as_ref()
            .and_then(|v| parse_u64_json_field(v, "start_time_ns"))
            .unwrap_or(0);
        if session_start_ns == 0 {
            session_start_ns = camera_entries
                .iter()
                .map(|(_, s)| s.start_time_ns)
                .min()
                .unwrap_or(0);
        }

        let mut duration_s = dds_scene_val
            .as_ref()
            .and_then(|v| v.get("duration_s"))
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        if duration_s == 0.0 && !camera_entries.is_empty() {
            let max_end_ns = camera_entries
                .iter()
                .map(|(_, s)| segment_coverage_end_ns(s))
                .max()
                .unwrap_or(session_start_ns);
            duration_s = ns_delta_s(max_end_ns, session_start_ns).max(0.0);
        }

        let available = !camera_entries.is_empty();
        let all_exact =
            available && camera_entries.iter().all(|(_, s)| !s.frame_timestamps_ns.is_empty());
        let camera_timing = if all_exact {
            "frame_timestamp_index"
        } else {
            "segment_cfr_estimate"
        };
        let frame_url = format!("/api/v1/recordings/{id}/camera-frame");
        let segments_json: Vec<Value> = camera_entries
            .into_iter()
            .map(|(_, seg)| {
                let exact = !seg.frame_timestamps_ns.is_empty();
                let timing = if exact {
                    "frame_timestamp_index"
                } else {
                    "segment_cfr_estimate"
                };
                let start_s = ns_delta_s(seg.start_time_ns, session_start_ns);
                let end_s = ns_delta_s(seg.end_time_ns, session_start_ns);
                let cov_end_ns = segment_coverage_end_ns(&seg);
                let coverage_end_s = ns_delta_s(cov_end_ns, session_start_ns);
                let mut obj = json!({
                    "index": seg.index,
                    "camera_id": seg.camera_id,
                    "relative_path": seg.relative_path,
                    "codec": seg.codec,
                    "width": seg.width,
                    "height": seg.height,
                    "start_time_ns": seg.start_time_ns.to_string(),
                    "end_time_ns": seg.end_time_ns.to_string(),
                    "start_s": start_s,
                    "end_s": end_s,
                    "coverage_end_s": coverage_end_s,
                    "frame_count": seg.frame_count,
                    "dropped_frames": seg.dropped_frames,
                    "frame_id": seg.frame_id,
                    "frame_url": frame_url,
                    "timing": timing,
                    "exact": exact,
                });
                if exact {
                    if let Some(map) = obj.as_object_mut() {
                        let stamps: Vec<String> = seg
                            .frame_timestamps_ns
                            .iter()
                            .map(|ts| ts.to_string())
                            .collect();
                        map.insert("frame_timestamps_ns".to_owned(), json!(stamps));
                    }
                }
                obj
            })
            .collect();

        Ok(json!({
            "ok": true,
            "session_id": id,
            "state": rec_state,
            "scene": dds_scene_val,
            "start_time_ns": session_start_ns.to_string(),
            "duration_s": duration_s,
            "camera": {
                "available": available,
                "timing": camera_timing,
                "exact": all_exact,
                "segments": segments_json,
            },
        }))
    })
    .await
    {
        Ok(val) => json_response(StatusCode::OK, val),
        Err(resp) => resp,
    }
}

pub async fn get_recording_scene(
    State(state): State<Arc<GatewayState>>,
    AxumPath(id): AxumPath<String>,
    RawQuery(raw_query): RawQuery,
) -> Response {
    let mut query = SceneQuery::default();
    let mut end_seen = false;
    let mut custom_paths = Vec::new();
    for (k, v) in parse_query_pairs(raw_query.as_deref()) {
        match k.as_str() {
            "start" => match parse_finite_f64(&v, "start", "recording_scene_invalid_query") {
                Ok(val) => query.start_s = val,
                Err((st, code, msg)) => return error_response(st, code, msg),
            },
            "end" => {
                if !v.trim().is_empty() {
                    match parse_finite_f64(&v, "end", "recording_scene_invalid_query") {
                        Ok(val) => {
                            query.end_s = val;
                            end_seen = true;
                        }
                        Err((st, code, msg)) => return error_response(st, code, msg),
                    }
                }
            }
            "max_frames" => {
                match parse_usize_param(&v, "max_frames", "recording_scene_invalid_query") {
                    Ok(val) => query.max_frames = val,
                    Err((st, code, msg)) => return error_response(st, code, msg),
                }
            }
            "max_points" => {
                match parse_usize_param(&v, "max_points", "recording_scene_invalid_query") {
                    Ok(val) => query.max_points = val,
                    Err((st, code, msg)) => return error_response(st, code, msg),
                }
            }
            "max_poses" => {
                match parse_usize_param(&v, "max_poses", "recording_scene_invalid_query") {
                    Ok(val) => query.max_poses = val,
                    Err((st, code, msg)) => return error_response(st, code, msg),
                }
            }
            "cloud_topic" if !v.trim().is_empty() => query.cloud_topic = v.trim().to_owned(),
            "pose_topic" if !v.trim().is_empty() => query.pose_topic = v.trim().to_owned(),
            "path_topic" if !v.trim().is_empty() => custom_paths.push(v.trim().to_owned()),
            _ => {}
        }
    }
    if !end_seen {
        query.end_s = query.start_s + 10.0;
    }
    if !custom_paths.is_empty() {
        query.path_topics = custom_paths;
    }

    let root = state.config.recording_root.clone();
    match run_blocking_result("recording_scene_error", "recording scene", move || {
        let (mcap_path, _manifest) = resolve_dds_mcap_artifact(&root, &id)?;
        let scene = read_recorded_scene(&mcap_path, &query).map_err(map_query_error)?;
        let scene_val: Value = serde_json::from_str(&scene.json()).map_err(|e| {
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                "recording_scene_error",
                format!("failed to serialize recording scene: {e}"),
            )
        })?;
        Ok(json!({
            "ok": true,
            "session_id": id,
            "scene": scene_val,
        }))
    })
    .await
    {
        Ok(val) => json_response(StatusCode::OK, val),
        Err(resp) => resp,
    }
}

enum CameraFrameResult {
    Jpeg {
        bytes: Vec<u8>,
        rec_time_s: f64,
        media_time_s: f64,
        timing: &'static str,
        source_time_ns: u64,
        frame_index: usize,
        frame_id: String,
    },
    NoContent,
}

pub async fn get_recording_camera_frame(
    State(state): State<Arc<GatewayState>>,
    AxumPath(id): AxumPath<String>,
    RawQuery(raw_query): RawQuery,
) -> Response {
    let mut t_opt: Option<f64> = None;
    let mut seg_opt: Option<u32> = None;
    let mut camera_id_opt: Option<String> = None;
    for (k, v) in parse_query_pairs(raw_query.as_deref()) {
        match k.as_str() {
            "t" if !v.trim().is_empty() => {
                match parse_finite_f64(&v, "t", "recording_camera_invalid_query") {
                    Ok(val) if val >= 0.0 => t_opt = Some(val),
                    Ok(_) => {
                        return error_response(
                            StatusCode::BAD_REQUEST,
                            "recording_camera_invalid_query",
                            "Query parameter 't' must be non-negative",
                        );
                    }
                    Err((st, code, msg)) => return error_response(st, code, msg),
                }
            }
            "segment" if !v.trim().is_empty() => {
                match v.trim().parse::<u32>() {
                    Ok(val) => seg_opt = Some(val),
                    Err(_) => {
                        return error_response(
                            StatusCode::BAD_REQUEST,
                            "recording_camera_invalid_query",
                            "Invalid 'segment' query parameter",
                        );
                    }
                }
            }
            "camera_id" if !v.trim().is_empty() => camera_id_opt = Some(v.trim().to_owned()),
            _ => {}
        }
    }

    let root = state.config.recording_root.clone();
    let res = run_blocking_result(
        "recording_camera_frame_error",
        "recording camera frame",
        move || {
            let (session_dir, manifest) = load_session_manifest(&root, &id)?;
            ensure_terminal_session(&manifest)?;

            let mut session_start_ns = match resolve_dds_mcap_artifact(&root, &id) {
                Ok((mcap_path, _)) => {
                    let info = read_recorded_scene(
                        &mcap_path,
                        &SceneQuery {
                            info: true,
                            ..SceneQuery::default()
                        },
                    )
                    .map_err(map_query_error)?;
                    info.start_time_ns
                }
                Err((StatusCode::NOT_FOUND, _, _)) => 0,
                Err(err) => return Err(err),
            };

            let all_entries = collect_camera_indexes(&session_dir)?;
            let candidates: Vec<_> = match camera_id_opt {
                Some(ref cid) => all_entries
                    .into_iter()
                    .filter(|(_, s)| s.camera_id == *cid)
                    .collect(),
                None => all_entries,
            };
            if candidates.is_empty() {
                return Err((
                    StatusCode::NOT_FOUND,
                    "recording_camera_not_found",
                    "Recording session has no camera stream".to_owned(),
                ));
            }
            if session_start_ns == 0 {
                session_start_ns = candidates
                    .iter()
                    .map(|(_, s)| s.start_time_ns)
                    .min()
                    .unwrap_or(0);
            }

            let target_ns_from_t =
                t_opt.map(|t| session_start_ns.saturating_add((t * 1e9).floor() as u64));

            let (index_path, seg) = if let Some(req_idx) = seg_opt {
                let found = candidates
                    .into_iter()
                    .find(|(_, s)| s.index == req_idx)
                    .ok_or((
                        StatusCode::NOT_FOUND,
                        "recording_camera_segment_not_found",
                        format!("Camera segment {req_idx} not found"),
                    ))?;
                if let Some(target_ns) = target_ns_from_t {
                    if !segment_covers_ns(&found.1, target_ns) {
                        return Ok(CameraFrameResult::NoContent);
                    }
                }
                found
            } else if let Some(target_ns) = target_ns_from_t {
                match candidates
                    .into_iter()
                    .filter(|(_, s)| segment_covers_ns(s, target_ns))
                    .max_by_key(|(_, s)| s.start_time_ns)
                {
                    Some(found) => found,
                    None => return Ok(CameraFrameResult::NoContent),
                }
            } else {
                candidates.into_iter().next().ok_or((
                    StatusCode::NOT_FOUND,
                    "recording_camera_not_found",
                    "Recording session has no camera stream".to_owned(),
                ))?
            };

            let target_ns = target_ns_from_t.unwrap_or(seg.start_time_ns);
            let Some((frame_index, source_time_ns, timing)) =
                frame_at_or_before(&seg, target_ns)
            else {
                return Ok(CameraFrameResult::NoContent);
            };
            let media_time_s = ns_delta_s(source_time_ns, seg.start_time_ns).max(0.0);
            let rec_time_s = ns_delta_s(source_time_ns, session_start_ns);

            let seg_path = resolve_camera_segment_path(&index_path, &seg.relative_path)
                .map_err(|e| {
                    (
                        StatusCode::UNPROCESSABLE_ENTITY,
                        "recording_camera_segment_invalid",
                        e.message().to_owned(),
                    )
                })?;
            if !seg_path.is_file() {
                return Err((
                    StatusCode::NOT_FOUND,
                    "recording_camera_segment_missing",
                    format!("Camera segment file missing: {}", seg.relative_path),
                ));
            }

            let seek_arg = format!("{media_time_s:.6}");
            let out = Command::new("ffmpeg")
                .args(["-v", "error", "-ss", &seek_arg, "-i"])
                .arg(&seg_path)
                .args([
                    "-frames:v",
                    "1",
                    "-f",
                    "image2pipe",
                    "-vcodec",
                    "mjpeg",
                    "pipe:1",
                ])
                .output()
                .map_err(|e| {
                    if e.kind() == std::io::ErrorKind::NotFound {
                        (
                            StatusCode::SERVICE_UNAVAILABLE,
                            "recording_camera_decoder_unavailable",
                            "ffmpeg binary is required to extract recorded camera frames"
                                .to_owned(),
                        )
                    } else {
                        (
                            StatusCode::INTERNAL_SERVER_ERROR,
                            "recording_camera_frame_error",
                            format!("failed to spawn ffmpeg: {e}"),
                        )
                    }
                })?;

            if !out.status.success() {
                let err_msg = String::from_utf8_lossy(&out.stderr).trim().to_owned();
                if out.stdout.is_empty() && err_msg.is_empty() {
                    return Ok(CameraFrameResult::NoContent);
                }
                return Err((
                    StatusCode::UNPROCESSABLE_ENTITY,
                    "recording_camera_decode_failed",
                    if err_msg.is_empty() {
                        format!("ffmpeg exited with {}", out.status)
                    } else {
                        format!("ffmpeg failed: {err_msg}")
                    },
                ));
            }
            if out.stdout.is_empty() {
                return Ok(CameraFrameResult::NoContent);
            }

            Ok(CameraFrameResult::Jpeg {
                bytes: out.stdout,
                rec_time_s,
                media_time_s,
                timing,
                source_time_ns,
                frame_index,
                frame_id: seg.frame_id,
            })
        },
    )
    .await;

    match res {
        Ok(CameraFrameResult::NoContent) => {
            let mut resp = Response::new(Body::empty());
            *resp.status_mut() = StatusCode::NO_CONTENT;
            resp
        }
        Ok(CameraFrameResult::Jpeg {
            bytes,
            rec_time_s,
            media_time_s,
            timing,
            source_time_ns,
            frame_index,
            frame_id,
        }) => {
            let mut resp = Response::new(Body::from(bytes));
            *resp.status_mut() = StatusCode::OK;
            let hdrs = resp.headers_mut();
            hdrs.insert(header::CONTENT_TYPE, HeaderValue::from_static("image/jpeg"));
            hdrs.insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
            if let Ok(v) = HeaderValue::from_str(&format!("{rec_time_s:.9}")) {
                hdrs.insert("X-Recording-Time-S", v);
            }
            if let Ok(v) = HeaderValue::from_str(&format!("{media_time_s:.9}")) {
                hdrs.insert("X-Recording-Media-Time-S", v);
            }
            hdrs.insert("X-Recording-Timing", HeaderValue::from_static(timing));
            if let Ok(v) = HeaderValue::from_str(&source_time_ns.to_string()) {
                hdrs.insert("X-Recording-Source-Time-Ns", v);
            }
            if let Ok(v) = HeaderValue::from_str(&frame_index.to_string()) {
                hdrs.insert("X-Recording-Frame-Index", v);
            }
            if let Ok(v) = HeaderValue::from_str(&frame_id) {
                hdrs.insert("X-Recording-Frame-Id", v);
            }
            resp
        }
        Err(resp) => resp,
    }
}
