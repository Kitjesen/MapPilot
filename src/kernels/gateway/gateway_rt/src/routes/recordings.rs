//! Native MCAP recording catalog, control, and blackbox HTTP routes backed by
//! `lingtu_recording_core_rs` and optional `lingtu_recorder` process coordination.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::Arc;
use std::time::{Duration, Instant};

use axum::body::Body;
use axum::extract::{Path as AxumPath, Request, State};
use axum::response::Response;
use http::{header, HeaderValue, StatusCode};
use lingtu_nav_client::client::now_unix_ns;
use lingtu_recording_core_rs::path_util::{lexically_normal, make_absolute, weakly_canonical};
use lingtu_recording_core_rs::platform::disk_space;
use lingtu_recording_core_rs::recording_catalog::{
    inspect_recording_catalog, read_recording_manifest, recording_state_is_active,
};
use lingtu_recording_core_rs::recording_manager::{
    write_manifest, RecordingContext, RecordingIncident, RecordingState, RecordingStatus,
};
use serde::Deserialize;
use serde_json::{json, Value};

use crate::http_util::{
    error_response, is_safe_id, json_response, parse_query_map, unix_now_s, OptionalJsonBody,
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

fn run_recorder_json(bin: &Path, args: &[String]) -> Result<Value, (StatusCode, &'static str, String)> {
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
            "active": tel.nav.updated_at.is_some_and(|t| t.elapsed() <= freshness),
            "age_ms": tel.nav.updated_at.map(|t| t.elapsed().as_millis() as u64),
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
    let res = tokio::task::spawn_blocking(move || {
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
    .await;

    match res {
        Ok(Ok(session)) => json_response(StatusCode::OK, json!({"ok": true, "session": session})),
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "recording_detail_error",
            format!("recording detail failed: {err}"),
        ),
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
    let res = tokio::task::spawn_blocking(move || {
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
    .await;

    match res {
        Ok(Ok(())) => {
            state.emit_event("recording_deleted", json!({"session_id": session_id}));
            json_response(
                StatusCode::OK,
                json!({"ok": true, "deleted": true, "session_id": session_id}),
            )
        }
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "recording_delete_error",
            format!("recording delete failed: {err}"),
        ),
    }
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
        let res = tokio::task::spawn_blocking(move || {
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
            run_recorder_json(&bin, &args).map(Some)
        })
        .await;
        match res {
            Ok(Ok(Some(_))) => return get_blackbox_status(State(state)).await,
            Ok(Ok(None)) => {}
            Ok(Err((st, code, msg))) => return error_response(st, code, msg),
            Err(err) => {
                return error_response(
                    StatusCode::INTERNAL_SERVER_ERROR,
                    "blackbox_start_error",
                    format!("blackbox start failed: {err}"),
                );
            }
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
        let res = tokio::task::spawn_blocking(move || {
            let Some(bin) = find_recorder_binary() else {
                return Ok::<Option<Value>, (StatusCode, &'static str, String)>(None);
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
        .await;
        match res {
            Ok(Ok(Some(mark))) => {
                return json_response(
                    StatusCode::OK,
                    json!({
                        "ok": true,
                        "t_ns": mark.get("t_ns").cloned().unwrap_or_else(|| json!(now_unix_ns())),
                        "kind": mark.get("kind").and_then(Value::as_str).unwrap_or("manual"),
                    }),
                );
            }
            Ok(Ok(None)) => {}
            Ok(Err((st, code, msg))) => return error_response(st, code, msg),
            Err(err) => {
                return error_response(
                    StatusCode::INTERNAL_SERVER_ERROR,
                    "blackbox_save_error",
                    format!("blackbox save failed: {err}"),
                );
            }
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

fn validate_session_dir(root: &Path, id: &str) -> Result<PathBuf, (StatusCode, &'static str, String)> {
    if !is_safe_id(id) {
        return Err((
            StatusCode::UNPROCESSABLE_ENTITY,
            "invalid_recording_id",
            "Invalid recording session id".to_owned(),
        ));
    }
    let dir = root.join(id);
    let meta = fs::symlink_metadata(&dir).map_err(|_| {
        (
            StatusCode::NOT_FOUND,
            "recording_not_found",
            format!("Recording '{id}' not found"),
        )
    })?;
    if meta.file_type().is_symlink() || !meta.file_type().is_dir() {
        return Err((
            StatusCode::NOT_FOUND,
            "recording_not_found",
            format!("Recording '{id}' not found"),
        ));
    }
    Ok(dir)
}

fn resolve_safe_session_file(
    session_dir: &Path,
    rel: &str,
) -> Result<PathBuf, (StatusCode, &'static str, String)> {
    let trimmed = rel.trim_start_matches('/');
    if trimmed.is_empty() || trimmed.contains('\\') || trimmed.chars().any(|c| c.is_control()) {
        return Err((
            StatusCode::BAD_REQUEST,
            "invalid_artifact_path",
            "Invalid artifact path".to_owned(),
        ));
    }
    let mut target = session_dir.to_path_buf();
    for seg in trimmed.split('/') {
        if seg.is_empty() || seg == "." || seg == ".." {
            return Err((
                StatusCode::FORBIDDEN,
                "path_forbidden",
                "Artifact path escapes session directory".to_owned(),
            ));
        }
        target.push(seg);
    }
    let meta = fs::symlink_metadata(&target).map_err(|_| {
        (
            StatusCode::NOT_FOUND,
            "artifact_not_found",
            "Recording artifact not found".to_owned(),
        )
    })?;
    if meta.file_type().is_symlink() || !meta.file_type().is_file() {
        return Err((
            StatusCode::FORBIDDEN,
            "path_forbidden",
            "Recording artifact must be a regular file".to_owned(),
        ));
    }
    let canon_dir = fs::canonicalize(session_dir).map_err(|_| {
        (
            StatusCode::NOT_FOUND,
            "recording_not_found",
            "Recording session directory unreadable".to_owned(),
        )
    })?;
    let canon_file = fs::canonicalize(&target).map_err(|_| {
        (
            StatusCode::NOT_FOUND,
            "artifact_not_found",
            "Recording artifact unreadable".to_owned(),
        )
    })?;
    if !canon_file.starts_with(&canon_dir) {
        return Err((
            StatusCode::FORBIDDEN,
            "path_forbidden",
            "Artifact path escapes session directory".to_owned(),
        ));
    }
    Ok(canon_file)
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
    let res = tokio::task::spawn_blocking(move || {
        let dir = validate_session_dir(&root, &id)?;
        let file = resolve_safe_session_file(&dir, &artifact_path)?;
        let bytes = fs::read(&file).map_err(|e| {
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                "artifact_read_failed",
                format!("Failed to read recording artifact: {e}"),
            )
        })?;
        Ok((bytes, guess_artifact_content_type(&file)))
    })
    .await;
    match res {
        Ok(Ok((bytes, ct))) => {
            let mut resp = Response::new(Body::from(bytes));
            *resp.status_mut() = StatusCode::OK;
            resp.headers_mut()
                .insert(header::CONTENT_TYPE, HeaderValue::from_static(ct));
            resp.headers_mut()
                .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
            resp
        }
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "artifact_error",
            format!("recording file lookup failed: {err}"),
        ),
    }
}

pub async fn get_recording_summary(
    State(state): State<Arc<GatewayState>>,
    AxumPath(id): AxumPath<String>,
) -> Response {
    let root = state.config.recording_root.clone();
    let id_c = id.clone();
    let res = tokio::task::spawn_blocking(move || {
        let dir = validate_session_dir(&root, &id_c)?;
        let raw_str = fs::read_to_string(dir.join("session.json")).map_err(|_| {
            (
                StatusCode::NOT_FOUND,
                "recording_not_found",
                format!("Recording manifest missing for '{id_c}'"),
            )
        })?;
        let manifest: Value = serde_json::from_str(&raw_str).map_err(|e| {
            (
                StatusCode::CONFLICT,
                "recording_manifest_invalid",
                format!("Invalid recording manifest: {e}"),
            )
        })?;
        let mut total_bytes = 0u64;
        let mut file_count = 0usize;
        fn walk_size(p: &Path, total: &mut u64, count: &mut usize, depth: usize) {
            if depth > 4 {
                return;
            }
            if let Ok(entries) = fs::read_dir(p) {
                for entry in entries.flatten() {
                    if let Ok(meta) = fs::symlink_metadata(entry.path()) {
                        if meta.file_type().is_symlink() {
                            continue;
                        }
                        if meta.file_type().is_dir() {
                            walk_size(&entry.path(), total, count, depth + 1);
                        } else if meta.file_type().is_file() {
                            *total = total.saturating_add(meta.len());
                            *count += 1;
                        }
                    }
                }
            }
        }
        walk_size(&dir, &mut total_bytes, &mut file_count, 0);
        let pub_manifest = public_manifest(&manifest);
        let started = manifest.get("started_at_unix_ns").and_then(Value::as_u64).unwrap_or(0);
        let ended = manifest.get("ended_at_unix_ns").and_then(Value::as_u64).unwrap_or(0);
        let duration_s = if ended > started {
            (ended - started) as f64 * 1e-9
        } else {
            0.0
        };
        Ok(json!({
            "ok": true,
            "session_id": id_c,
            "state": manifest.get("state").cloned().unwrap_or_else(|| json!("unknown")),
            "duration_s": duration_s,
            "file_count": file_count,
            "total_bytes": total_bytes,
            "session": pub_manifest,
            "ts": unix_now_s(),
        }))
    })
    .await;
    match res {
        Ok(Ok(val)) => json_response(StatusCode::OK, val),
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "recording_summary_error",
            format!("recording summary failed: {err}"),
        ),
    }
}

pub async fn get_recording_events(
    State(state): State<Arc<GatewayState>>,
    AxumPath(id): AxumPath<String>,
) -> Response {
    let root = state.config.recording_root.clone();
    let id_c = id.clone();
    let res = tokio::task::spawn_blocking(move || {
        let dir = validate_session_dir(&root, &id_c)?;
        let mut events = Vec::new();
        for name in ["events.jsonl", "incidents.jsonl"] {
            let p = dir.join(name);
            if let Ok(raw) = fs::read_to_string(&p) {
                for line in raw.lines() {
                    let t = line.trim();
                    if t.is_empty() {
                        continue;
                    }
                    if let Ok(val) = serde_json::from_str::<Value>(t) {
                        events.push(val);
                    }
                }
            }
        }
        Ok(json!({
            "ok": true,
            "session_id": id_c,
            "count": events.len(),
            "events": events,
            "ts": unix_now_s(),
        }))
    })
    .await;
    match res {
        Ok(Ok(val)) => json_response(StatusCode::OK, val),
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "recording_events_error",
            format!("recording events failed: {err}"),
        ),
    }
}

fn append_ustar_entry(out: &mut Vec<u8>, name: &str, data: &[u8]) {
    let mut header = [0u8; 512];
    let name_bytes = name.as_bytes();
    let copy_len = name_bytes.len().min(100);
    header[..copy_len].copy_from_slice(&name_bytes[..copy_len]);
    header[100..108].copy_from_slice(b"0000644\0");
    header[108..116].copy_from_slice(b"0000000\0");
    header[116..124].copy_from_slice(b"0000000\0");
    let size_oct = format!("{:011o}\0", data.len());
    header[124..136].copy_from_slice(size_oct.as_bytes());
    let mtime_oct = format!("{:011o}\0", unix_now_s() as u64);
    header[136..148].copy_from_slice(mtime_oct.as_bytes());
    header[148..156].fill(b' ');
    header[156] = b'0';
    header[257..263].copy_from_slice(b"ustar\0");
    header[263..265].copy_from_slice(b"00");
    let cksum: u32 = header.iter().map(|&b| b as u32).sum();
    let cksum_oct = format!("{cksum:06o}\0 ");
    header[148..156].copy_from_slice(cksum_oct.as_bytes());
    out.extend_from_slice(&header);
    out.extend_from_slice(data);
    let rem = data.len() % 512;
    if rem != 0 {
        out.resize(out.len() + (512 - rem), 0);
    }
}

pub async fn get_recording_archive(
    State(state): State<Arc<GatewayState>>,
    AxumPath(id): AxumPath<String>,
) -> Response {
    let root = state.config.recording_root.clone();
    let id_c = id.clone();
    let res = tokio::task::spawn_blocking(move || {
        let dir = validate_session_dir(&root, &id_c)?;
        let mut tar_bytes = Vec::new();
        fn collect(
            base: &Path,
            cur: &Path,
            prefix: &str,
            out: &mut Vec<u8>,
            depth: usize,
        ) {
            if depth > 4 {
                return;
            }
            let Ok(entries) = fs::read_dir(cur) else {
                return;
            };
            let mut paths: Vec<PathBuf> = entries.flatten().map(|e| e.path()).collect();
            paths.sort();
            for p in paths {
                let Ok(meta) = fs::symlink_metadata(&p) else {
                    continue;
                };
                if meta.file_type().is_symlink() {
                    continue;
                }
                if meta.file_type().is_dir() {
                    collect(base, &p, prefix, out, depth + 1);
                } else if meta.file_type().is_file() {
                    let Ok(rel) = p.strip_prefix(base) else {
                        continue;
                    };
                    let rel_str = rel.to_string_lossy().replace('\\', "/");
                    if let Ok(data) = fs::read(&p) {
                        append_ustar_entry(out, &format!("{prefix}/{rel_str}"), &data);
                    }
                }
            }
        }
        collect(&dir, &dir, &id_c, &mut tar_bytes, 0);
        tar_bytes.resize(tar_bytes.len() + 1024, 0);
        Ok(tar_bytes)
    })
    .await;
    match res {
        Ok(Ok(bytes)) => {
            let mut resp = Response::new(Body::from(bytes));
            *resp.status_mut() = StatusCode::OK;
            resp.headers_mut().insert(
                header::CONTENT_TYPE,
                HeaderValue::from_static("application/x-tar"),
            );
            if let Ok(hdr) = HeaderValue::from_str(&format!("attachment; filename=\"{id}.tar\"")) {
                resp.headers_mut().insert(header::CONTENT_DISPOSITION, hdr);
            }
            resp
        }
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "recording_archive_error",
            format!("recording archive failed: {err}"),
        ),
    }
}

pub async fn post_recording_validate(
    State(state): State<Arc<GatewayState>>,
    AxumPath(id): AxumPath<String>,
) -> Response {
    let root = state.config.recording_root.clone();
    let id_c = id.clone();
    let res = tokio::task::spawn_blocking(move || {
        let dir = validate_session_dir(&root, &id_c)?;
        let raw_str = fs::read_to_string(dir.join("session.json")).map_err(|_| {
            (
                StatusCode::NOT_FOUND,
                "recording_not_found",
                format!("Recording manifest missing for '{id_c}'"),
            )
        })?;
        let manifest: Value = serde_json::from_str(&raw_str).map_err(|e| {
            (
                StatusCode::CONFLICT,
                "recording_manifest_invalid",
                format!("Invalid recording manifest: {e}"),
            )
        })?;
        let mut missing = Vec::new();
        let mut checked = 0usize;
        if let Some(children) = manifest.get("children").and_then(Value::as_array) {
            for child in children {
                if let Some(arts) = child.get("artifacts").and_then(Value::as_array) {
                    for art in arts.iter().filter_map(Value::as_str) {
                        checked += 1;
                        if resolve_safe_session_file(&dir, art).is_err() {
                            missing.push(art.to_owned());
                        }
                    }
                }
            }
        }
        let valid = missing.is_empty();
        Ok(json!({
            "ok": true,
            "valid": valid,
            "session_id": id_c,
            "checked_artifacts": checked,
            "missing_artifacts": missing,
            "ts": unix_now_s(),
        }))
    })
    .await;
    match res {
        Ok(Ok(val)) => json_response(StatusCode::OK, val),
        Ok(Err((st, code, msg))) => error_response(st, code, msg),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "recording_validate_error",
            format!("recording validation failed: {err}"),
        ),
    }
}
