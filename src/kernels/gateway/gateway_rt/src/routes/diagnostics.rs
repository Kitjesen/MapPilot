//! Robot observation, diagnostics, runtime logs, dataflow, geography, and measurement routes.

use std::collections::BTreeSet;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, UNIX_EPOCH};

use axum::body::Body;
use axum::extract::{Path as AxumPath, Request, State};
use axum::response::Response;
use http::{header, HeaderValue, StatusCode};
use lingtu_recording_core_rs::crc32::crc32_bytes;
use lingtu_zenoh_bus::generated::topics::ALL_TOPICS;
use serde::Deserialize;
use serde_json::{json, Value};

use crate::http_util::{
    error_response, is_safe_id, iso_now_utc, json_response, parse_query_map, unix_now_s,
    OptionalJsonBody,
};
use crate::state::{GatewayState, DEFAULT_FRESHNESS_SECS};
use crate::zenoh_bridge::nav_status_file;

const REAL_RUNTIME_CONTRACT: &str = "thunder_real_runtime_v1";
const KNOWN_ROBOT_SENSORS: &[&str] = &["imu", "joints", "motors", "voltages", "lidar", "camera", "gnss"];

#[derive(Debug, Default, Deserialize)]
pub struct FieldCheckRequest {
    #[serde(default)]
    pub mode: Option<String>,
    #[serde(default)]
    pub require_octomap: bool,
    #[serde(default)]
    pub require_occupancy: bool,
}

#[derive(Debug, Default, Deserialize)]
pub struct RuntimeLogCreateRequest {
    #[serde(default)]
    pub message: String,
    #[serde(default)]
    pub level: Option<String>,
    #[serde(default)]
    pub category: Option<String>,
    #[serde(default)]
    pub detail: Option<String>,
    #[serde(default)]
    pub source: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct DataflowSubscribeRequest {
    #[serde(default)]
    pub topics: Vec<String>,
    #[serde(default)]
    pub topic: Option<String>,
    #[serde(default)]
    pub transport: Option<String>,
}

fn json_no_store(status: StatusCode, payload: Value) -> Response {
    let mut resp = json_response(status, payload);
    resp.headers_mut()
        .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    resp
}

fn home_dir() -> Option<PathBuf> {
    std::env::var("HOME")
        .or_else(|_| std::env::var("USERPROFILE"))
        .ok()
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
        .map(PathBuf::from)
}

fn read_gnss_location_blocking() -> Value {
    let path = std::env::var("LINGTU_GNSS_STATUS_FILE")
        .ok()
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/dev/shm/lingtu/gnss_status.json"));

    let base = |state: &str, age_s: Value, loc: Value| {
        json!({
            "state": state,
            "location": loc,
            "datum": "WGS84",
            "age_s": age_s,
        })
    };

    let raw = match fs::read_to_string(&path) {
        Ok(s) => s,
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => {
            return base("unavailable", Value::Null, Value::Null);
        }
        Err(_) => return base("invalid", Value::Null, Value::Null),
    };
    let Ok(snapshot) = serde_json::from_str::<Value>(&raw) else {
        return base("invalid", Value::Null, Value::Null);
    };
    let Some(obj) = snapshot.as_object() else {
        return base("invalid", Value::Null, Value::Null);
    };
    let loc_val = match obj.get("location") {
        None | Some(Value::Null) => return base("no_fix", Value::Null, Value::Null),
        Some(v) => v,
    };
    let Some(loc) = loc_val.as_object() else {
        return base("invalid", Value::Null, Value::Null);
    };

    let finite_num = |key: &str, limit: Option<f64>| -> Option<f64> {
        let v = loc.get(key)?;
        if v.is_boolean() {
            return None;
        }
        let n = v.as_f64()?;
        if !n.is_finite() {
            return None;
        }
        if let Some(lim) = limit {
            if n.abs() > lim {
                return None;
            }
        }
        Some(n)
    };

    let (Some(lat), Some(lon), Some(ts)) = (
        finite_num("lat", Some(90.0)),
        finite_num("lon", Some(180.0)),
        finite_num("ts", None),
    ) else {
        return base("invalid", Value::Null, Value::Null);
    };

    let fix_type = match loc.get("fix_type") {
        Some(v) if !v.is_boolean() => match v.as_i64() {
            Some(f) if (1..=8).contains(&f) => f,
            _ => return base("no_fix", Value::Null, Value::Null),
        },
        _ => return base("no_fix", Value::Null, Value::Null),
    };

    let age = unix_now_s() - ts;
    if age < -1.0 {
        return base("invalid", Value::Null, Value::Null);
    }
    let clamped_age = age.max(0.0);
    if age > 3.0 {
        return base("stale", json!(clamped_age), Value::Null);
    }

    let accuracy = loc
        .get("accuracy_m")
        .filter(|v| !v.is_boolean())
        .and_then(Value::as_f64)
        .filter(|a| a.is_finite() && *a >= 0.0);

    base(
        "ready",
        json!(clamped_age),
        json!({
            "latitude": lat,
            "longitude": lon,
            "fix_type": fix_type,
            "timestamp": ts,
            "accuracy_m": accuracy,
        }),
    )
}

fn read_amap_config_blocking() -> Value {
    let mut key = std::env::var("LINGTU_AMAP_KEY").unwrap_or_default();
    let mut code = std::env::var("LINGTU_AMAP_SECURITY_CODE").unwrap_or_default();
    if key.is_empty() && code.is_empty() {
        let path = std::env::var("LINGTU_AMAP_CONFIG")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| {
                if cfg!(windows) {
                    std::env::var("LOCALAPPDATA")
                        .ok()
                        .map(PathBuf::from)
                        .or_else(home_dir)
                        .unwrap_or_else(|| PathBuf::from("."))
                        .join("LingTu")
                        .join("amap.json")
                } else {
                    PathBuf::from("/etc/lingtu/amap.json")
                }
            });
        let raw = match fs::read_to_string(&path) {
            Ok(s) => s,
            Err(err) if err.kind() == std::io::ErrorKind::NotFound => {
                return json!({
                    "state": "missing",
                    "key": Value::Null,
                    "service_host": "/_AMapService",
                });
            }
            Err(_) => {
                return json!({
                    "state": "invalid",
                    "key": Value::Null,
                    "service_host": "/_AMapService",
                });
            }
        };
        let cleaned = raw.trim_start_matches('\u{feff}');
        let Ok(Value::Object(obj)) = serde_json::from_str::<Value>(cleaned) else {
            return json!({
                "state": "invalid",
                "key": Value::Null,
                "service_host": "/_AMapService",
            });
        };
        let Some(k) = obj.get("key").and_then(Value::as_str) else {
            return json!({
                "state": "invalid",
                "key": Value::Null,
                "service_host": "/_AMapService",
            });
        };
        let Some(c) = obj.get("security_code").and_then(Value::as_str) else {
            return json!({
                "state": "invalid",
                "key": Value::Null,
                "service_host": "/_AMapService",
            });
        };
        key = k.to_owned();
        code = c.to_owned();
    }
    let key = key.trim();
    let code = code.trim();
    let state = if !key.is_empty() && !code.is_empty() {
        "configured"
    } else {
        "incomplete"
    };
    json!({
        "state": state,
        "key": if state == "configured" { Value::String(key.to_owned()) } else { Value::Null },
        "service_host": "/_AMapService",
    })
}

fn build_imu_live_payload(state: &GatewayState, after: u64) -> Value {
    let tel = state.telemetry.read();
    let freshness = Duration::from_secs(DEFAULT_FRESHNESS_SECS);
    let fresh = tel.imu.updated_at.is_some_and(|t| t.elapsed() <= freshness);
    let age_s = tel.imu.updated_at.map(|t| t.elapsed().as_secs_f64());
    let samples: Vec<Value> = tel
        .imu
        .history
        .iter()
        .filter(|s| s.seq > after)
        .map(|s| {
            json!({
                "seq": s.seq,
                "stamp_s": s.stamp_s,
                "frame_id": s.frame_id,
                "orientation": s.orientation,
                "angular_velocity": s.angular_velocity,
                "linear_acceleration": s.linear_acceleration,
            })
        })
        .collect();
    let latest = tel.imu.latest.as_ref().map(|s| {
        json!({
            "seq": s.seq,
            "stamp_s": s.stamp_s,
            "frame_id": s.frame_id,
            "orientation": s.orientation,
            "angular_velocity": s.angular_velocity,
            "linear_acceleration": s.linear_acceleration,
        })
    });
    json!({
        "ok": true,
        "success": true,
        "available": tel.imu.latest.is_some(),
        "fresh": fresh,
        "age_s": age_s,
        "seq": tel.imu.seq,
        "after": after,
        "latest": latest,
        "samples": samples,
        "count": samples.len(),
        "ts": unix_now_s(),
    })
}

pub async fn get_robot_capabilities(State(state): State<Arc<GatewayState>>) -> Response {
    let gnss = tokio::task::spawn_blocking(read_gnss_location_blocking)
        .await
        .unwrap_or_else(|_| json!({"state": "unavailable", "datum": "WGS84"}));
    let nav_path = nav_status_file();
    let nav_status_present = tokio::task::spawn_blocking(move || nav_path.is_file())
        .await
        .unwrap_or(false);

    let gnss_state = gnss
        .get("state")
        .and_then(Value::as_str)
        .unwrap_or("unavailable");
    let gnss_available = gnss_state == "ready";
    let gnss_configured = matches!(gnss_state, "ready" | "no_fix" | "stale");

    let freshness = Duration::from_secs(DEFAULT_FRESHNESS_SECS);
    let tel = state.telemetry.read();
    let joints_configured = !tel.joints.names.is_empty();
    let imu_configured = tel.imu.latest.is_some() || state.backend.is_live_zenoh();
    let robot = if state.config.robot_model.is_empty() {
        state.config.robot_name.clone()
    } else {
        state.config.robot_model.clone()
    };
    let joints_info = if joints_configured {
        json!({
            "configured": true,
            "provider": "joint_state",
            "names": tel.joints.names,
            "joint_count": tel.joints.names.len(),
            "clock": "unix",
            "units": "rad, rad/s, N m",
        })
    } else {
        json!({"configured": false})
    };
    let camera_available = tel.camera.latest_jpeg.is_some();
    let (lidar_points, _, _, _, _) = state.lidar_point_summary(&tel, freshness);

    json_response(
        StatusCode::OK,
        json!({
            "success": true,
            "robot": robot,
            "provider": if state.backend.is_live_zenoh() { json!("zenoh_native") } else { Value::Null },
            "sensors": {
                "imu": {"configured": imu_configured, "clock": "unix"},
                "joints": joints_info,
                "motors": {"configured": tel.safety.driver_connected},
                "voltages": {"configured": tel.safety.driver_connected},
            },
            "camera": {
                "configured": camera_available || state.whep_upstream.is_some(),
                "available": camera_available,
                "status": if camera_available { "ready" } else { "idle" },
                "width": tel.camera.width,
                "height": tel.camera.height,
            },
            "lidar": {
                "configured": state.backend.is_live_zenoh() || lidar_points > 0,
                "kind": "scan",
                "units": "m",
                "scan_points": lidar_points,
            },
            "gnss": {
                "configured": gnss_configured,
                "available": gnss_available,
                "state": gnss_state,
                "datum": gnss.get("datum").and_then(Value::as_str).unwrap_or("WGS84"),
            },
            "navigation": {
                "configured": nav_status_present || state.backend.is_live_zenoh() || tel.nav.nav_state_updated_at.is_some(),
            },
            "note": "Configured means an adapter exists, not proof of a live measurement. Read a sample to verify.",
        }),
    )
}

pub async fn get_robot_imu(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    let q = parse_query_map(req.uri());
    let after = q
        .get("after")
        .and_then(|s| s.parse::<u64>().ok())
        .unwrap_or(0);
    json_no_store(StatusCode::OK, build_imu_live_payload(&state, after))
}

pub async fn get_robot_sensor(
    State(state): State<Arc<GatewayState>>,
    AxumPath(sensor_id): AxumPath<String>,
) -> Response {
    if !is_safe_id(&sensor_id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_sensor_id",
            "Invalid sensor identifier",
        );
    }
    if !KNOWN_ROBOT_SENSORS.contains(&sensor_id.as_str()) {
        return error_response(
            StatusCode::NOT_FOUND,
            "unknown_sensor",
            format!("Unknown robot sensor: {sensor_id}"),
        );
    }
    let now = unix_now_s();
    match sensor_id.as_str() {
        "imu" => {
            let tel = state.telemetry.read();
            if let Some(ref sample) = tel.imu.latest {
                let age = now - sample.stamp_s;
                json_no_store(
                    StatusCode::OK,
                    json!({
                        "success": true,
                        "sensor": "imu",
                        "provider": "zenoh_imu",
                        "source_stamp_s": sample.stamp_s,
                        "source_clock": "unix",
                        "source_age_s": age,
                        "fresh": tel.imu.updated_at.is_some_and(|t| t.elapsed() <= Duration::from_secs(DEFAULT_FRESHNESS_SECS)),
                        "received_at_s": now,
                        "values": {
                            "frame_id": sample.frame_id,
                            "orientation": sample.orientation,
                            "angular_velocity": sample.angular_velocity,
                            "linear_acceleration": sample.linear_acceleration,
                        },
                    }),
                )
            } else {
                error_response(
                    StatusCode::SERVICE_UNAVAILABLE,
                    "sensor_unavailable",
                    "imu: no live sample received yet",
                )
            }
        }
        "joints" => {
            let tel = state.telemetry.read();
            if !tel.joints.names.is_empty() {
                let age = now - tel.joints.stamp_s;
                let joints: Vec<Value> = tel
                    .joints
                    .names
                    .iter()
                    .enumerate()
                    .map(|(i, name)| {
                        json!({
                            "id": i,
                            "name": name,
                            "position_rad": tel.joints.position.get(i).copied().unwrap_or(0.0),
                            "velocity_rad_s": tel.joints.velocity.get(i).copied().unwrap_or(0.0),
                            "torque_nm": tel.joints.effort.get(i).copied().unwrap_or(0.0),
                        })
                    })
                    .collect();
                json_no_store(
                    StatusCode::OK,
                    json!({
                        "success": true,
                        "sensor": "joints",
                        "provider": "joint_state",
                        "robot": tel.joints.robot_model,
                        "source_stamp_s": tel.joints.stamp_s,
                        "source_clock": "unix",
                        "source_age_s": age,
                        "fresh": (-1.0..=2.0).contains(&age),
                        "values": {"joints": joints},
                    }),
                )
            } else {
                error_response(
                    StatusCode::SERVICE_UNAVAILABLE,
                    "sensor_unavailable",
                    "joints: no joint_state sample received yet",
                )
            }
        }
        "motors" => {
            let tel = state.telemetry.read();
            json_no_store(
                StatusCode::OK,
                json!({
                    "success": true,
                    "sensor": "motors",
                    "provider": "driver_control_state",
                    "received_at_s": now,
                    "source_clock": "unix",
                    "values": {
                        "motors_enabled": tel.safety.motors_enabled,
                        "driver_connected": tel.safety.driver_connected,
                        "driver_ready": tel.safety.driver_ready,
                        "critical_fault": tel.safety.critical_fault,
                        "fault_recoverable": tel.safety.fault_recoverable,
                        "hw_estop_active": tel.safety.hw_estop_active,
                        "zero_output": tel.safety.zero_output,
                        "fsm": tel.safety.fsm,
                        "active_profile": tel.safety.active_profile,
                        "max_motor_temp_c": tel.safety.max_motor_temp_c,
                        "roll_deg": tel.safety.roll_deg,
                        "pitch_deg": tel.safety.pitch_deg,
                        "body_height_m": tel.safety.body_height_m,
                        "body_height_active": tel.safety.body_height_active,
                    },
                }),
            )
        }
        "voltages" => {
            let tel = state.telemetry.read();
            if !tel.safety.driver_connected {
                return error_response(
                    StatusCode::SERVICE_UNAVAILABLE,
                    "sensor_unavailable",
                    "voltages: driver telemetry not connected",
                );
            }
            json_no_store(
                StatusCode::OK,
                json!({
                    "success": true,
                    "sensor": "voltages",
                    "provider": "driver_control_state",
                    "received_at_s": now,
                    "source_clock": "unix",
                    "values": {
                        "driver_connected": true,
                        "battery_voltage_v": tel.safety.battery_voltage_v,
                        "battery_soc_pct": tel.safety.battery_soc_pct,
                    },
                }),
            )
        }
        "lidar" => {
            let freshness = Duration::from_secs(DEFAULT_FRESHNESS_SECS);
            let tel = state.telemetry.read();
            let (scan_point_count, map_point_count, epoch, scan_sequence, _) =
                state.lidar_point_summary(&tel, freshness);
            json_no_store(
                StatusCode::OK,
                json!({
                    "success": true,
                    "sensor": "lidar",
                    "provider": "cloud_stream",
                    "received_at_s": now,
                    "values": {
                        "scan_point_count": scan_point_count,
                        "map_point_count": map_point_count,
                        "epoch": epoch,
                        "scan_sequence": scan_sequence,
                    },
                }),
            )
        }
        "camera" => {
            let tel = state.telemetry.read();
            json_no_store(
                StatusCode::OK,
                json!({
                    "success": true,
                    "sensor": "camera",
                    "provider": "camera_shm",
                    "received_at_s": now,
                    "values": {
                        "available": tel.camera.latest_jpeg.is_some(),
                        "width": tel.camera.width,
                        "height": tel.camera.height,
                        "sequence": tel.camera.sequence,
                    },
                }),
            )
        }
        "gnss" => {
            let geo = tokio::task::spawn_blocking(read_gnss_location_blocking)
                .await
                .unwrap_or_else(|_| json!({"state": "unavailable"}));
            json_no_store(
                StatusCode::OK,
                json!({
                    "success": geo.get("state").and_then(Value::as_str) == Some("ready"),
                    "sensor": "gnss",
                    "provider": "gnss_status_file",
                    "received_at_s": now,
                    "values": geo,
                }),
            )
        }
        _ => error_response(
            StatusCode::NOT_FOUND,
            "unknown_sensor",
            format!("Unknown robot sensor: {sensor_id}"),
        ),
    }
}

pub async fn post_sensor_control(AxumPath(sensor_id): AxumPath<String>) -> Response {
    if !is_safe_id(&sensor_id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_sensor_id",
            "Invalid sensor identifier",
        );
    }
    error_response(
        StatusCode::SERVICE_UNAVAILABLE,
        "sensor_control_unavailable",
        format!("Sensor control module is not bound for '{sensor_id}'"),
    )
}

fn routecheck_roots() -> Vec<PathBuf> {
    if let Ok(env_root) = std::env::var("LINGTU_ROUTECHECK_ARTIFACT_ROOT") {
        let trimmed = env_root.trim();
        if !trimmed.is_empty() {
            return vec![PathBuf::from(trimmed)];
        }
    }
    let mut roots = Vec::new();
    if let Some(h) = home_dir() {
        roots.push(h.join("data").join("SLAM").join("navigation").join("artifacts"));
    }
    roots.push(PathBuf::from("artifacts"));
    roots
}

fn collect_summary_files(root: &Path) -> Vec<PathBuf> {
    let mut out = Vec::new();
    let Ok(entries) = fs::read_dir(root) else {
        return out;
    };
    for entry in entries.flatten() {
        let p = entry.path();
        if !p.is_dir() {
            continue;
        }
        let s1 = p.join("summary.json");
        if s1.is_file() {
            out.push(s1);
        }
        if let Ok(sub_entries) = fs::read_dir(&p) {
            for sub in sub_entries.flatten() {
                let sp = sub.path();
                if sp.is_dir() {
                    let s2 = sp.join("summary.json");
                    if s2.is_file() {
                        out.push(s2);
                    }
                }
            }
        }
    }
    out
}

fn build_routecheck_latest_blocking() -> Value {
    let roots = routecheck_roots();
    let searched: Vec<String> = roots
        .iter()
        .map(|r| r.to_string_lossy().into_owned())
        .collect();
    let primary = roots
        .first()
        .map(|r| r.to_string_lossy().into_owned())
        .unwrap_or_default();

    let mut found: Vec<(f64, PathBuf, PathBuf, Value)> = Vec::new();
    for root in &roots {
        if !root.is_dir() {
            continue;
        }
        for summary_path in collect_summary_files(root) {
            let Ok(raw) = fs::read_to_string(&summary_path) else {
                continue;
            };
            let Ok(data) = serde_json::from_str::<Value>(&raw) else {
                continue;
            };
            if data.get("mode").and_then(Value::as_str) != Some("routecheck_non_motion") {
                continue;
            }
            let mtime = fs::metadata(&summary_path)
                .ok()
                .and_then(|m| m.modified().ok())
                .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
                .map(|d| d.as_secs_f64())
                .unwrap_or(0.0);
            found.push((mtime, root.clone(), summary_path, data));
        }
    }

    let now = unix_now_s();
    if found.is_empty() {
        return json!({
            "schema_version": 1,
            "ok": false,
            "artifacts_root": primary,
            "searched_roots": searched,
            "count": 0,
            "artifact_dir": Value::Null,
            "summary_path": Value::Null,
            "latest": Value::Null,
            "reason": "routecheck_summary_not_found",
            "ts": now,
        });
    }

    found.sort_by(|a, b| b.0.total_cmp(&a.0));
    let count = found.len();
    let (mtime, selected_root, summary_path, latest) = found.remove(0);
    let artifact_dir = summary_path
        .parent()
        .map(|p| p.to_string_lossy().into_owned());
    json!({
        "schema_version": 1,
        "ok": true,
        "artifacts_root": selected_root.to_string_lossy(),
        "searched_roots": searched,
        "count": count,
        "artifact_dir": artifact_dir,
        "summary_path": summary_path.to_string_lossy(),
        "report_mtime": mtime,
        "report_age_s": (now - mtime).max(0.0),
        "non_motion": latest.get("non_motion").cloned().unwrap_or(Value::Null),
        "simulation_only": latest.get("simulation_only").cloned().unwrap_or(Value::Null),
        "real_robot_motion": latest.get("real_robot_motion").cloned().unwrap_or(Value::Null),
        "cmd_vel_sent_to_hardware": latest.get("cmd_vel_sent_to_hardware").cloned().unwrap_or(Value::Null),
        "gateway_used": latest.get("gateway_used").cloned().unwrap_or(Value::Null),
        "driver_used": latest.get("driver_used").cloned().unwrap_or(Value::Null),
        "published": latest.get("published").filter(|v| v.is_object()).cloned().unwrap_or(Value::Null),
        "latest": latest,
        "reason": Value::Null,
        "ts": now,
    })
}

fn real_runtime_evidence_root() -> PathBuf {
    if let Ok(raw) = std::env::var("LINGTU_REAL_RUNTIME_EVIDENCE_ROOT") {
        let t = raw.trim();
        if !t.is_empty() {
            return PathBuf::from(t);
        }
    }
    if let Ok(raw) = std::env::var("LINGTU_ARTIFACT_ROOT") {
        let t = raw.trim();
        if !t.is_empty() {
            return PathBuf::from(t).join("real_runtime");
        }
    }
    PathBuf::from("artifacts").join("real_runtime")
}

fn build_real_runtime_evidence_blocking() -> Value {
    let root = real_runtime_evidence_root();
    let max_age_s = std::env::var("LINGTU_REAL_RUNTIME_EVIDENCE_MAX_AGE_SEC")
        .ok()
        .and_then(|s| s.trim().parse::<f64>().ok())
        .filter(|v| v.is_finite() && *v > 0.0)
        .unwrap_or(3600.0);
    let now = unix_now_s();

    let mut report_paths = Vec::new();
    let direct = root.join("report.json");
    if direct.is_file() {
        report_paths.push(direct);
    }
    if let Ok(entries) = fs::read_dir(&root) {
        for entry in entries.flatten() {
            let p = entry.path().join("report.json");
            if p.is_file() {
                report_paths.push(p);
            }
        }
    }

    let mut parsed: Vec<(f64, PathBuf, Value)> = Vec::new();
    for rp in report_paths {
        let Ok(raw) = fs::read_to_string(&rp) else {
            continue;
        };
        let Ok(data) = serde_json::from_str::<Value>(&raw) else {
            continue;
        };
        if !data.is_object() {
            continue;
        }
        let mtime = fs::metadata(&rp)
            .ok()
            .and_then(|m| m.modified().ok())
            .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
            .map(|d| d.as_secs_f64())
            .unwrap_or(0.0);
        parsed.push((mtime, rp, data));
    }

    if parsed.is_empty() {
        return json!({
            "schema_version": 1,
            "ok": false,
            "artifacts_root": root.to_string_lossy(),
            "count": 0,
            "artifact_dir": Value::Null,
            "report_path": Value::Null,
            "report_mtime": Value::Null,
            "report_age_s": Value::Null,
            "max_age_s": max_age_s,
            "runtime_contract": Value::Null,
            "runtime_evidence_ok": false,
            "simulation_only": Value::Null,
            "real_robot_motion": Value::Null,
            "cmd_vel_sent_to_hardware": Value::Null,
            "blockers": ["real_runtime_evidence_report_not_found"],
            "reason": "real_runtime_evidence_report_not_found",
            "ts": now,
        });
    }

    parsed.sort_by(|a, b| b.0.total_cmp(&a.0));
    let count = parsed.len();
    let (mtime, rp, report) = parsed.remove(0);
    let age_s = (now - mtime).max(0.0);
    let validation = report.get("runtime_evidence").and_then(Value::as_object);
    let contract_name = validation
        .and_then(|v| v.get("expected_contract"))
        .and_then(Value::as_str);
    let validation_ok = validation
        .and_then(|v| v.get("ok"))
        .and_then(Value::as_bool)
        == Some(true);

    let mut blockers: Vec<String> = Vec::new();
    if validation.is_none() {
        blockers.push("real-runtime-evidence validation payload missing".to_owned());
    }
    if !validation_ok {
        blockers.push("real-runtime-evidence gate did not pass".to_owned());
        if let Some(arr) = validation
            .and_then(|v| v.get("blockers"))
            .and_then(Value::as_array)
        {
            for item in arr {
                if let Some(s) = item.as_str() {
                    if !s.is_empty() && !blockers.iter().any(|b| b == s) {
                        blockers.push(s.to_owned());
                    }
                }
            }
        }
    }
    if contract_name != Some(REAL_RUNTIME_CONTRACT) {
        blockers.push(format!(
            "real-runtime-evidence contract is not {REAL_RUNTIME_CONTRACT}"
        ));
    }
    if report.get("simulation_only").and_then(Value::as_bool) != Some(false) {
        blockers.push("real-runtime-evidence simulation_only is not false".to_owned());
    }
    if report.get("real_robot_motion").and_then(Value::as_bool) != Some(true) {
        blockers.push("real-runtime-evidence real_robot_motion is not true".to_owned());
    }
    if report.get("cmd_vel_sent_to_hardware").and_then(Value::as_bool) != Some(true) {
        blockers.push("real-runtime-evidence cmd_vel_sent_to_hardware is not true".to_owned());
    }
    if age_s > max_age_s {
        blockers.push("real-runtime-evidence is stale".to_owned());
    }

    let ok = blockers.is_empty();
    let reason = blockers.first().cloned();
    json!({
        "schema_version": 1,
        "ok": ok,
        "artifacts_root": root.to_string_lossy(),
        "count": count,
        "artifact_dir": rp.parent().map(|p| p.to_string_lossy().into_owned()),
        "report_path": rp.to_string_lossy(),
        "report_mtime": mtime,
        "report_age_s": age_s,
        "max_age_s": max_age_s,
        "runtime_contract": contract_name,
        "runtime_evidence_ok": validation_ok,
        "simulation_only": report.get("simulation_only").cloned().unwrap_or(Value::Null),
        "real_robot_motion": report.get("real_robot_motion").cloned().unwrap_or(Value::Null),
        "cmd_vel_sent_to_hardware": report.get("cmd_vel_sent_to_hardware").cloned().unwrap_or(Value::Null),
        "blockers": blockers,
        "reason": reason,
        "ts": now,
    })
}

pub async fn get_routecheck_latest() -> Response {
    let payload = tokio::task::spawn_blocking(build_routecheck_latest_blocking)
        .await
        .unwrap_or_else(|e| json!({"ok": false, "reason": format!("routecheck scan failed: {e}")}));
    json_response(StatusCode::OK, payload)
}

pub async fn get_real_runtime_evidence_latest() -> Response {
    let payload = tokio::task::spawn_blocking(build_real_runtime_evidence_blocking)
        .await
        .unwrap_or_else(|e| json!({"ok": false, "reason": format!("evidence scan failed: {e}")}));
    json_response(StatusCode::OK, payload)
}

pub async fn handle_field_check(
    State(state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<FieldCheckRequest>,
) -> Response {
    let mode_arg = req.mode.unwrap_or_else(|| "field".to_owned());
    let maps_dir = state.config.maps_dir.clone();
    let require_octomap = req.require_octomap;
    let require_occupancy = req.require_occupancy;
    let active_hint = state.telemetry.read().map_runtime.active_map_id.clone();

    let (map_gate, evidence) = tokio::task::spawn_blocking(move || {
        let active_name = active_hint.or_else(|| {
            fs::read_to_string(maps_dir.join("active_map.txt"))
                .ok()
                .map(|s| s.trim().to_owned())
                .filter(|s| !s.is_empty() && is_safe_id(s))
        });
        let map_gate = active_name.map(|name| {
            let dir = maps_dir.join(&name);
            let has_pcd = dir.join("map.pcd").is_file();
            let has_octomap = dir.join("octomap.ot").is_file();
            let has_occupancy =
                dir.join("occupancy.npz").is_file() || dir.join("occupancy.pgm").is_file();
            let mut map_blockers = Vec::new();
            if !has_pcd {
                map_blockers.push("map_pcd_missing");
            }
            if require_octomap && !has_octomap {
                map_blockers.push("octomap_missing");
            }
            if require_occupancy && !has_occupancy {
                map_blockers.push("occupancy_missing");
            }
            json!({
                "map_id": name,
                "ok": map_blockers.is_empty(),
                "has_pcd": has_pcd,
                "has_octomap": has_octomap,
                "has_occupancy": has_occupancy,
                "blockers": map_blockers,
            })
        });
        let ev = build_real_runtime_evidence_blocking();
        (map_gate, ev)
    })
    .await
    .unwrap_or((None, json!({"ok": false})));

    let mut blockers: Vec<String> = Vec::new();
    let mode_status = state.mode_controller.current_status();
    let tel = state.telemetry.read();
    if tel.safety.estop_latched {
        blockers.push("estop_latched".to_owned());
    }
    if tel.safety.critical_fault {
        blockers.push("critical_fault".to_owned());
    }
    if state.backend.is_live_zenoh() && tel.odom.updated_at.is_none() {
        blockers.push("odometry_not_observed".to_owned());
    }
    if let Some(ref gate) = map_gate {
        if gate.get("ok").and_then(Value::as_bool) != Some(true) {
            if let Some(arr) = gate.get("blockers").and_then(Value::as_array) {
                for b in arr {
                    if let Some(s) = b.as_str() {
                        blockers.push(format!("map:{s}"));
                    }
                }
            }
        }
    }
    let ready = blockers.is_empty();
    json_response(
        StatusCode::OK,
        json!({
            "schema_version": 1,
            "ok": ready,
            "ready": ready,
            "mode": mode_arg,
            "runtime_mode": mode_status.mode,
            "zenoh_live": state.backend.is_live_zenoh(),
            "read_only": true,
            "motion_published": false,
            "blockers": blockers,
            "evidence": {
                "map": map_gate,
                "real_runtime_evidence": evidence,
            },
            "ts": unix_now_s(),
        }),
    )
}

/// Build a POSIX ustar tar archive from `(name, bytes)` entries.
pub fn build_ustar_tar(entries: &[(&str, &[u8])]) -> Vec<u8> {
    let mut tar = Vec::new();
    let mtime = unix_now_s() as u64;
    for &(name, data) in entries {
        let header = crate::routes::recordings::build_ustar_header(name, data.len() as u64, mtime);
        tar.extend_from_slice(&header);
        tar.extend_from_slice(data);
        let rem = data.len() % 512;
        if rem != 0 {
            tar.resize(tar.len() + (512 - rem), 0);
        }
    }
    // Two 512-byte zero blocks terminate a tar stream.
    tar.resize(tar.len() + 1024, 0);
    tar
}

/// Wrap raw bytes in a valid RFC 1952 gzip stream using RFC 1951 DEFLATE stored blocks.
pub fn gzip_stored_bytes(input: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(input.len() + 64);
    // RFC 1952 header: ID1, ID2, CM=DEFLATE, FLG=0, MTIME=0, XFL=0, OS=Unix(3)
    out.extend_from_slice(&[0x1f, 0x8b, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03]);
    if input.is_empty() {
        out.extend_from_slice(&[0x01, 0x00, 0x00, 0xff, 0xff]);
    } else {
        let mut offset = 0usize;
        while offset < input.len() {
            let chunk_len = (input.len() - offset).min(65_535);
            let is_last = offset + chunk_len == input.len();
            out.push(if is_last { 0x01 } else { 0x00 });
            let len_u16 = chunk_len as u16;
            let nlen_u16 = !len_u16;
            out.extend_from_slice(&len_u16.to_le_bytes());
            out.extend_from_slice(&nlen_u16.to_le_bytes());
            out.extend_from_slice(&input[offset..offset + chunk_len]);
            offset += chunk_len;
        }
    }
    let crc = crc32_bytes(input);
    let isize_u32 = (input.len() as u64 & 0xFFFF_FFFF) as u32;
    out.extend_from_slice(&crc.to_le_bytes());
    out.extend_from_slice(&isize_u32.to_le_bytes());
    out
}

pub async fn get_diagnostic_pack(State(state): State<Arc<GatewayState>>) -> Response {
    let status_bytes = serde_json::to_vec_pretty(&state.snapshot_json()).unwrap_or_default();
    let mode_bytes = serde_json::to_vec_pretty(&state.mode_status_json()).unwrap_or_default();
    let safety_bytes = serde_json::to_vec_pretty(&state.safety_json()).unwrap_or_default();
    let session_bytes = serde_json::to_vec_pretty(&state.session_json()).unwrap_or_default();
    let dataflow_bytes =
        serde_json::to_vec_pretty(&build_dataflow_snapshot(&state)).unwrap_or_default();
    let logs_bytes = state.runtime_logs.export_jsonl().into_bytes();
    let health_bytes = serde_json::to_vec_pretty(&json!({
        "ok": true,
        "runtime": "lingtu_gateway_rs",
        "uptime_s": state.uptime_s(),
        "iso_time": iso_now_utc(),
    }))
    .unwrap_or_default();

    let gz_res = tokio::task::spawn_blocking(move || {
        let tar = build_ustar_tar(&[
            ("diag/health.json", &health_bytes),
            ("diag/status.json", &status_bytes),
            ("diag/mode.json", &mode_bytes),
            ("diag/safety.json", &safety_bytes),
            ("diag/session.json", &session_bytes),
            ("diag/dataflow.json", &dataflow_bytes),
            ("diag/logs.jsonl", &logs_bytes),
        ]);
        gzip_stored_bytes(&tar)
    })
    .await;

    match gz_res {
        Ok(gz) => {
            let stamp = chrono::Utc::now().format("%Y%m%d_%H%M%S");
            let mut resp = Response::new(Body::from(gz));
            *resp.status_mut() = StatusCode::OK;
            resp.headers_mut().insert(
                header::CONTENT_TYPE,
                HeaderValue::from_static("application/gzip"),
            );
            resp.headers_mut().insert(
                header::CACHE_CONTROL,
                HeaderValue::from_static("no-store"),
            );
            if let Ok(cd) = HeaderValue::from_str(&format!(
                "attachment; filename=\"lingtu_diag_{stamp}.tar.gz\""
            )) {
                resp.headers_mut().insert(header::CONTENT_DISPOSITION, cd);
            }
            resp
        }
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "diagnostic_pack_failed",
            format!("failed to generate diagnostic pack: {err}"),
        ),
    }
}

pub async fn get_logs(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    let q = parse_query_map(req.uri());
    let level = q.get("level").map(String::as_str).filter(|s| !s.is_empty());
    let category = q
        .get("category")
        .map(String::as_str)
        .filter(|s| !s.is_empty());
    let limit = q
        .get("limit")
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(120)
        .clamp(1, 500);
    let entries = state.runtime_logs.query(level, category, limit);
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "count": entries.len(),
            "entries": entries,
            "ts": unix_now_s(),
        }),
    )
}

pub async fn post_logs(
    State(state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<RuntimeLogCreateRequest>,
) -> Response {
    let entry = state.runtime_logs.record(
        &req.message,
        req.level.as_deref().unwrap_or("info"),
        req.category.as_deref().unwrap_or("system"),
        req.detail.as_deref().unwrap_or(""),
        req.source.as_deref().unwrap_or("web"),
    );
    json_response(
        StatusCode::OK,
        json!({
            "ok": entry.is_some(),
            "entry": entry,
            "ts": unix_now_s(),
        }),
    )
}

pub async fn delete_logs(State(state): State<Arc<GatewayState>>) -> Response {
    state.runtime_logs.clear();
    json_response(StatusCode::OK, json!({"ok": true, "ts": unix_now_s()}))
}

pub async fn get_logs_export(State(state): State<Arc<GatewayState>>) -> Response {
    let data = state.runtime_logs.export_jsonl();
    let stamp = chrono::Utc::now().format("%Y%m%d_%H%M%S");
    let mut resp = Response::new(Body::from(data));
    *resp.status_mut() = StatusCode::OK;
    resp.headers_mut().insert(
        header::CONTENT_TYPE,
        HeaderValue::from_static("application/x-ndjson; charset=utf-8"),
    );
    if let Ok(cd) = HeaderValue::from_str(&format!(
        "attachment; filename=\"lingtu_logs_{stamp}.jsonl\""
    )) {
        resp.headers_mut().insert(header::CONTENT_DISPOSITION, cd);
    }
    resp
}

fn topic_gateway_channels(topic: &str) -> Vec<Value> {
    match topic {
        "/slam/odometry" => vec![
            json!({"transport": "gateway_sse", "path": "/api/v1/events", "event_type": "odometry"}),
            json!({"transport": "gateway_rest", "path": "/api/v1/state", "field": "robot"}),
        ],
        "/maps/scene" => vec![
            json!({"transport": "gateway_sse", "path": "/api/v1/events", "event_type": "map_scene"}),
            json!({"transport": "gateway_ws", "path": "/ws/cloud", "payload": "binary_map_scene_point_cloud"}),
        ],
        "/nav/state" => vec![
            json!({"transport": "gateway_sse", "path": "/api/v1/events", "event_type": "navigation_status"}),
            json!({"transport": "gateway_rest", "path": "/api/v1/navigation/status"}),
        ],
        "/nav/global_path" => vec![
            json!({"transport": "gateway_sse", "path": "/api/v1/events", "event_type": "global_path"}),
            json!({"transport": "gateway_rest", "path": "/api/v1/path"}),
        ],
        "/slam/localization_health" | "/slam/localization_quality" => vec![
            json!({"transport": "gateway_sse", "path": "/api/v1/events", "event_type": "slam_diag"}),
            json!({"transport": "gateway_rest", "path": "/api/v1/localization/status"}),
        ],
        "/robot/joint_states" => vec![
            json!({"transport": "gateway_rest", "path": "/api/v1/robot/sensors/joints"}),
        ],
        _ => Vec::new(),
    }
}

fn topic_observed_fresh(state: &GatewayState, topic: &str) -> (bool, Option<u64>) {
    let tel = state.telemetry.read();
    let max_age = Duration::from_secs(DEFAULT_FRESHNESS_SECS);
    let stamp = match topic {
        "/slam/odometry" | "/driver/odometry" => tel.odom.updated_at,
        "/slam/localization_health" | "/slam/localization_quality" => tel.localization.updated_at,
        "/nav/state" | "/nav/global_path" | "/nav/local_path" => tel.nav.nav_state_updated_at,
        "/driver/control_state" => tel.safety.updated_at,
        "/maps/state" | "/maps/scene" => tel.map_runtime.updated_at,
        "/imu/raw" | "/imu/body" => tel.imu.updated_at,
        "/robot/joint_states" => tel.joints.updated_at,
        "/nav/inspection/status" => tel.inspection.updated_at,
        _ => None,
    };
    match stamp {
        Some(t) => (t.elapsed() <= max_age, Some(t.elapsed().as_millis() as u64)),
        None => (false, None),
    }
}

fn runtime_run_plan_json() -> Value {
    let plan_path = std::env::var("LINGTU_RUN_PLAN")
        .ok()
        .filter(|s| !s.trim().is_empty())
        .or_else(|| std::env::var("LINGTU_RUN_PLAN_PATH").ok());
    if let Some(path) = plan_path {
        let trimmed = path.trim();
        if !trimmed.is_empty() {
            if let Ok(raw) = fs::read_to_string(trimmed) {
                if let Ok(v) = serde_json::from_str::<Value>(&raw) {
                    return v;
                }
            }
        }
    }
    let env_nonneg = |name: &str| -> Option<f64> {
        std::env::var(name)
            .ok()
            .and_then(|s| s.trim().parse::<f64>().ok())
            .filter(|v| v.is_finite() && *v >= 0.0)
    };
    let mut cfg = serde_json::Map::new();
    let support_height = env_nonneg("LINGTU_NAV_OCTO_SUPPORT_HEIGHT_M").unwrap_or(0.45);
    cfg.insert("octoplanner3d_support_height_m".to_owned(), json!(support_height));
    for (env_key, cfg_key) in [
        ("LINGTU_NAV_COLLISION_CYLINDER_RADIUS_M", "collision_cylinder_radius_m"),
        ("LINGTU_NAV_COLLISION_CYLINDER_OFFSET_M", "collision_cylinder_offset_m"),
        ("LINGTU_NAV_COLLISION_CLEARANCE_ABOVE_M", "collision_clearance_above_m"),
        ("LINGTU_NAV_COLLISION_CLEARANCE_BELOW_M", "collision_clearance_below_m"),
    ] {
        if let Some(v) = env_nonneg(env_key) {
            cfg.insert(cfg_key.to_owned(), json!(v));
        }
    }
    json!({
        "host": {
            "config": cfg,
        }
    })
}

fn build_dataflow_snapshot(state: &GatewayState) -> Value {
    let topics: Vec<Value> = ALL_TOPICS
        .iter()
        .map(|c| {
            let (fresh, age_ms) = topic_observed_fresh(state, c.topic);
            let channels = topic_gateway_channels(c.topic);
            json!({
                "topic": c.topic,
                "wire_key": c.wire_key,
                "idl_type": c.idl_type,
                "observed": age_ms.is_some(),
                "fresh": fresh,
                "age_ms": age_ms,
                "gateway_channels": channels,
            })
        })
        .collect();
    let observed_count = topics
        .iter()
        .filter(|t| t.get("observed").and_then(Value::as_bool) == Some(true))
        .count();
    let mode = state.mode_controller.current_status();
    json!({
        "schema_version": 1,
        "ok": true,
        "read_only": true,
        "runtime": "lingtu_gateway_rs",
        "zenoh_live": state.backend.is_live_zenoh(),
        "mode": mode.mode,
        "runtime_boundary": {
            "product_session_id": state.product_session_id,
            "runtime": "lingtu_gateway_rs",
        },
        "run_plan": runtime_run_plan_json(),
        "topic_count": topics.len(),
        "observed_count": observed_count,
        "topics": topics,
        "ts": unix_now_s(),
    })
}

pub async fn get_runtime_dataflow(State(state): State<Arc<GatewayState>>) -> Response {
    json_response(StatusCode::OK, build_dataflow_snapshot(&state))
}

pub async fn get_runtime_dataflow_topic(
    State(state): State<Arc<GatewayState>>,
    req: Request,
) -> Response {
    let q = parse_query_map(req.uri());
    let query_topic = q.get("topic").map(|s| s.trim()).unwrap_or("");
    if query_topic.is_empty() {
        return error_response(
            StatusCode::BAD_REQUEST,
            "missing_topic",
            "Query parameter 'topic' is required",
        );
    }
    let matched = ALL_TOPICS.iter().find(|c| {
        c.topic == query_topic
            || c.wire_key == query_topic
            || c.topic.trim_start_matches('/') == query_topic.trim_start_matches('/')
            || c.topic.ends_with(&format!("/{query_topic}"))
    });
    let Some(contract) = matched else {
        return error_response(
            StatusCode::NOT_FOUND,
            "topic_not_found",
            format!("Unknown runtime topic: {query_topic}"),
        );
    };
    let (fresh, age_ms) = topic_observed_fresh(&state, contract.topic);
    json_response(
        StatusCode::OK,
        json!({
            "schema_version": 1,
            "ok": true,
            "read_only": true,
            "topic": contract.topic,
            "wire_key": contract.wire_key,
            "idl_type": contract.idl_type,
            "observed": age_ms.is_some(),
            "fresh": fresh,
            "age_ms": age_ms,
            "gateway_channels": topic_gateway_channels(contract.topic),
            "ts": unix_now_s(),
        }),
    )
}

pub async fn post_runtime_dataflow_subscribe(
    State(_state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<DataflowSubscribeRequest>,
) -> Response {
    let mut requested: Vec<String> = req.topics;
    if let Some(single) = req.topic {
        if !single.trim().is_empty() {
            requested.push(single);
        }
    }
    let mut resolved = Vec::new();
    let mut unresolved = Vec::new();
    let mut event_types = BTreeSet::new();

    for item in requested {
        let trimmed = item.trim();
        if trimmed.is_empty() {
            continue;
        }
        if let Some(contract) = ALL_TOPICS.iter().find(|c| {
            c.topic == trimmed
                || c.wire_key == trimmed
                || c.topic.trim_start_matches('/') == trimmed.trim_start_matches('/')
                || c.topic.ends_with(&format!("/{trimmed}"))
        }) {
            let channels = topic_gateway_channels(contract.topic);
            for ch in &channels {
                if let Some(et) = ch.get("event_type").and_then(Value::as_str) {
                    event_types.insert(et.to_owned());
                }
            }
            resolved.push(json!({
                "topic": contract.topic,
                "wire_key": contract.wire_key,
                "gateway_channels": channels,
            }));
        } else {
            unresolved.push(trimmed.to_owned());
        }
    }

    let transport = req.transport.unwrap_or_else(|| "sse".to_owned());
    let stream_path = if transport == "ws" {
        "/ws/events"
    } else {
        "/api/v1/realtime/events"
    };

    json_response(
        StatusCode::OK,
        json!({
            "schema_version": 1,
            "ok": unresolved.is_empty(),
            "read_only": true,
            "transport": transport,
            "stream_path": stream_path,
            "event_types": event_types.into_iter().collect::<Vec<_>>(),
            "topics": resolved,
            "unresolved": unresolved,
            "ts": unix_now_s(),
        }),
    )
}

pub async fn get_geography_location() -> Response {
    let payload = tokio::task::spawn_blocking(read_gnss_location_blocking)
        .await
        .unwrap_or_else(|_| {
            json!({"state": "unavailable", "location": Value::Null, "datum": "WGS84", "age_s": Value::Null})
        });
    json_no_store(StatusCode::OK, payload)
}

pub async fn get_geography_map_config() -> Response {
    let payload = tokio::task::spawn_blocking(read_amap_config_blocking)
        .await
        .unwrap_or_else(|_| {
            json!({"state": "missing", "key": Value::Null, "service_host": "/_AMapService"})
        });
    json_no_store(StatusCode::OK, payload)
}

fn build_measurement_entries(state: &GatewayState) -> Vec<Value> {
    let tel = state.telemetry.read();
    let max_age = Duration::from_secs(DEFAULT_FRESHNESS_SECS);
    let imu_fresh = tel.imu.updated_at.is_some_and(|t| t.elapsed() <= max_age);
    let joints_fresh = tel.joints.updated_at.is_some_and(|t| t.elapsed() <= max_age);
    let (scan_points, _, _, _, scan_fresh) = state.lidar_point_summary(&tel, max_age);

    vec![
        json!({
            "sensor_id": "imu",
            "kind": "imu",
            "status": if imu_fresh { "ready" } else if tel.imu.latest.is_some() { "stale" } else { "unavailable" },
            "fresh": imu_fresh,
            "seq": tel.imu.seq,
            "read_only": true,
        }),
        json!({
            "sensor_id": "joints",
            "kind": "joint_state",
            "status": if joints_fresh { "ready" } else if !tel.joints.names.is_empty() { "stale" } else { "unavailable" },
            "fresh": joints_fresh,
            "joint_count": tel.joints.names.len(),
            "read_only": true,
        }),
        json!({
            "sensor_id": "lidar",
            "kind": "point_cloud",
            "status": if scan_fresh { "ready" } else if scan_points > 0 { "stale" } else { "unavailable" },
            "fresh": scan_fresh,
            "point_count": scan_points,
            "read_only": true,
        }),
    ]
}

pub async fn get_measurements(State(state): State<Arc<GatewayState>>) -> Response {
    let sensors = build_measurement_entries(&state);
    json_no_store(
        StatusCode::OK,
        json!({
            "ok": true,
            "status": "ready",
            "read_only": true,
            "count": sensors.len(),
            "sensors": sensors,
            "ts": unix_now_s(),
        }),
    )
}

pub async fn get_measurement_by_id(
    State(state): State<Arc<GatewayState>>,
    AxumPath(id): AxumPath<String>,
) -> Response {
    if !is_safe_id(&id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_sensor_id",
            "Invalid measurement sensor identifier",
        );
    }
    let sensors = build_measurement_entries(&state);
    if let Some(found) = sensors
        .into_iter()
        .find(|s| s.get("sensor_id").and_then(Value::as_str) == Some(id.as_str()))
    {
        return json_no_store(StatusCode::OK, found);
    }
    json_no_store(
        StatusCode::NOT_FOUND,
        json!({"error": "unknown_sensor", "sensor_id": id}),
    )
}
