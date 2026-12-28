//! Pure-Rust Semantic Navigation & Inspection Agent routes backed by `lingtu_cloud_ai`.
//!
//! When `--agent-upstream` is unset and `DOSO_VOICE_GATEWAY_URL` (`--cloud-gateway-url`) is
//! configured, handles `/api/v1/instruction`, `/api/v1/agent/runs/{run_id}`,
//! `/api/v1/agent/runs/{run_id}/cancel`, `/api/v1/agent/options`, and
//! `/api/v1/agent/connections/test` natively in Rust with zero Python sidecar.
//! When `--agent-upstream` IS configured, transparently proxies to it for backward compatibility.

use std::sync::{Arc, Weak};
use std::time::{Duration, Instant};

use axum::extract::{Path as AxumPath, Request, State};
use axum::response::Response;
use http::StatusCode;
use lingtu_cloud_ai::{BoxFuture, RobotToolExecutor};
use lingtu_zenoh_bus::generated::enums;
use serde::Deserialize;
use serde_json::{json, Value};

use crate::http_util::{error_response, json_response, unix_now_s};
use crate::proxy::forward_request;
use crate::routes::maps::{load_pois_for_dir, read_active_map_file};
use crate::routes::navigation::resolve_goal_z_async;
use crate::routes::waypoints::{parse_failure_policy, parse_loop_mode};
use crate::state::{
    waypoint_loop_mode_name, waypoint_state_name, GatewayState, GoalDispatch, NavTaskRecord,
    WaypointDispatchItem, WaypointMissionCommand, WaypointMissionSnapshot,
};

/// Direct Rust robot tool executor wired onto `GatewayState` via `Weak` (zero IPC / zero Python).
pub struct GatewayToolExecutor {
    pub state: Weak<GatewayState>,
}

impl GatewayToolExecutor {
    fn upgrade(&self) -> Result<Arc<GatewayState>, String> {
        self.state
            .upgrade()
            .ok_or_else(|| "gateway state dropped".to_owned())
    }

    async fn dispatch_pose(
        state: Arc<GatewayState>,
        x: f64,
        y: f64,
        z: Option<f64>,
        yaw: Option<f64>,
    ) -> Result<Value, String> {
        if !x.is_finite()
            || !y.is_finite()
            || z.is_some_and(|v| !v.is_finite())
            || yaw.is_some_and(|v| !v.is_finite())
        {
            return Err("goal coordinates must be finite".to_owned());
        }
        if state.is_estop_latched() {
            return Err("cannot navigate while E-stop is latched".to_owned());
        }
        let goal_z = resolve_goal_z_async(&state, x, y, z)
            .await
            .map_err(|err| err.message())?;
        let task_id = format!("agent-goal-{}", uuid::Uuid::new_v4());
        let dispatch = GoalDispatch {
            x,
            y,
            z: goal_z,
            yaw,
            task_id: task_id.clone(),
            acceptance_radius_m: 0.0,
            max_speed_mps: 0.0,
            continue_motion: false,
        };
        let backend = Arc::clone(&state.backend);
        let dispatch_clone = dispatch.clone();
        let outcome =
            tokio::task::spawn_blocking(move || backend.send_nav_goal(&dispatch_clone))
                .await
                .map_err(|e| format!("nav task join failed: {e}"))??;
        if !outcome.accepted {
            return Err(format!("navigation goal rejected: {}", outcome.reason));
        }
        let now = unix_now_s();
        {
            let mut tel = state.telemetry.write();
            tel.nav.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
            tel.nav.active_task_id = outcome.task_id.clone();
            tel.nav.active_request_id = outcome.request_id.clone();
            tel.nav.physical_settled = false;
            tel.nav.goal = Some([x, y, goal_z, yaw.unwrap_or(0.0)]);
            tel.nav.updated_at = Some(Instant::now());
        }
        {
            let mut tasks = state.nav_tasks.write();
            tasks.push(NavTaskRecord {
                task_id: outcome.task_id.clone(),
                request_id: outcome.request_id.clone(),
                state: "EXECUTING".to_owned(),
                goal: [x, y, goal_z, yaw.unwrap_or(0.0)],
                acceptance_radius_m: 0.0,
                max_speed_mps: 0.0,
                created_at: now,
                updated_at: now,
                reason: outcome.reason.clone(),
            });
        }
        state.runtime_logs.record(
            &format!("Rust agent dispatched nav goal: {}", outcome.task_id),
            "ok",
            "agent",
            &format!("({x:.2}, {y:.2}, {goal_z:.2})"),
            "agent",
        );
        Ok(json!({
            "ok": true,
            "accepted": true,
            "task_id": outcome.task_id,
            "x": x,
            "y": y,
            "z": goal_z,
            "yaw": yaw.unwrap_or(0.0),
        }))
    }
}

impl RobotToolExecutor for GatewayToolExecutor {
    fn robot_status(&self) -> Value {
        let Some(state) = self.state.upgrade() else {
            return json!({"available": false});
        };
        let tel = state.telemetry.read();
        let (rx, ry, rz, ryaw, _, _) = GatewayState::resolved_odom_pose(&tel);
        json!({
            "robot_name": state.config.robot_name,
            "estop_latched": tel.safety.estop_latched,
            "posture": tel.safety.posture,
            "pose": [rx, ry, rz, ryaw],
            "nav_state": format!("{:?}", tel.nav.lifecycle_state),
            "active_nav_task_id": tel.nav.active_task_id,
            "active_map": read_active_map_file(&state.config.maps_dir),
            "follow_active": state.follow.is_active_follow(),
        })
    }

    fn list_pois(&self) -> Value {
        let Some(state) = self.state.upgrade() else {
            return json!({"active_map": null, "pois": []});
        };
        let active = read_active_map_file(&state.config.maps_dir);
        let pois = match active.as_deref() {
            Some(name) => load_pois_for_dir(&state.config.maps_dir.join(name)),
            None => Vec::new(),
        };
        json!({
            "active_map": active,
            "pois": pois,
        })
    }

    fn navigate_to_pose(
        &self,
        x: f64,
        y: f64,
        yaw: Option<f64>,
    ) -> BoxFuture<'_, Result<Value, String>> {
        Box::pin(async move {
            let state = self.upgrade()?;
            Self::dispatch_pose(state, x, y, None, yaw).await
        })
    }

    fn navigate_to_poi(&self, name: &str) -> BoxFuture<'_, Result<Value, String>> {
        let query = name.trim().to_owned();
        Box::pin(async move {
            let state = self.upgrade()?;
            let Some(active_map) = read_active_map_file(&state.config.maps_dir) else {
                return Err("no active map loaded".to_owned());
            };
            let pois = load_pois_for_dir(&state.config.maps_dir.join(&active_map));
            let query_lc = query.to_ascii_lowercase();
            let matched = pois
                .iter()
                .find(|p| p.name.eq_ignore_ascii_case(&query) || p.label.eq_ignore_ascii_case(&query))
                .or_else(|| {
                    pois.iter().find(|p| {
                        p.name.to_ascii_lowercase().contains(&query_lc)
                            || p.label.to_ascii_lowercase().contains(&query_lc)
                    })
                })
                .cloned();
            let Some(poi) = matched else {
                let names: Vec<&str> = pois.iter().map(|p| p.name.as_str()).collect();
                return Err(format!(
                    "POI '{}' not found in map '{}' (available: {:?})",
                    query, active_map, names
                ));
            };
            let mut res = Self::dispatch_pose(state, poi.x, poi.y, Some(poi.z), poi.yaw)
                .await?;
            if let Some(obj) = res.as_object_mut() {
                obj.insert("poi_name".to_owned(), json!(poi.name));
                obj.insert("map_name".to_owned(), json!(active_map));
            }
            Ok(res)
        })
    }

    fn navigate_waypoints(&self, args: Value) -> BoxFuture<'_, Result<Value, String>> {
        Box::pin(async move {
            let state = self.upgrade()?;
            if state.is_estop_latched() {
                return Err("cannot navigate while E-stop is latched".to_owned());
            }
            let targets = args
                .get("targets")
                .or_else(|| args.get("waypoints"))
                .and_then(Value::as_array)
                .filter(|arr| !arr.is_empty())
                .ok_or("missing non-empty 'targets' array")?;

            let active_map = read_active_map_file(&state.config.maps_dir);
            let pois = active_map
                .as_deref()
                .map(|m| load_pois_for_dir(&state.config.maps_dir.join(m)))
                .unwrap_or_default();

            let mut items = Vec::with_capacity(targets.len());
            for (idx, item) in targets.iter().enumerate() {
                let dwell_s = item
                    .get("dwell_s")
                    .or_else(|| item.get("dwell"))
                    .and_then(Value::as_f64)
                    .unwrap_or(0.0)
                    .clamp(0.0, 3600.0);
                let explicit_pt = item.get("pass_through").and_then(Value::as_bool);

                let (label, x, y, z, yaw) = if let Some(poi_name) = item
                    .get("poi")
                    .or_else(|| item.get("name"))
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                {
                    let q_lc = poi_name.to_ascii_lowercase();
                    let matched = pois
                        .iter()
                        .find(|p| {
                            p.name.eq_ignore_ascii_case(poi_name)
                                || p.label.eq_ignore_ascii_case(poi_name)
                        })
                        .or_else(|| {
                            pois.iter().find(|p| {
                                p.name.to_ascii_lowercase().contains(&q_lc)
                                    || p.label.to_ascii_lowercase().contains(&q_lc)
                            })
                        })
                        .ok_or_else(|| format!("POI '{poi_name}' not found"))?;
                    (
                        matched.name.clone(),
                        matched.x,
                        matched.y,
                        matched.z,
                        item.get("yaw").and_then(Value::as_f64),
                    )
                } else {
                    let x = item
                        .get("x")
                        .and_then(Value::as_f64)
                        .ok_or_else(|| format!("target[{idx}] requires 'poi' or numeric 'x'/'y'"))?;
                    let y = item
                        .get("y")
                        .and_then(Value::as_f64)
                        .ok_or_else(|| format!("target[{idx}] requires numeric 'y'"))?;
                    let z = resolve_goal_z_async(
                        &state,
                        x,
                        y,
                        item.get("z").and_then(Value::as_f64),
                    )
                    .await
                    .map_err(|err| err.message())?;
                    let yaw = item.get("yaw").and_then(Value::as_f64);
                    let label = item
                        .get("label")
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .trim()
                        .to_owned();
                    (label, x, y, z, yaw)
                };
                if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                    return Err(format!("target[{idx}] coordinates must be finite"));
                }
                let pass_through =
                    explicit_pt.unwrap_or(true) && dwell_s <= 0.0 && yaw.is_none();
                items.push(WaypointDispatchItem {
                    id: format!("agent-wp-{}", idx + 1),
                    label,
                    x,
                    y,
                    z,
                    yaw,
                    acceptance_radius_m: 0.0,
                    max_speed_mps: 0.0,
                    dwell_s,
                    pass_through,
                });
            }

            let loop_mode_str = args
                .get("loop_mode")
                .and_then(Value::as_str)
                .unwrap_or("once");
            let loop_mode = parse_loop_mode(loop_mode_str).map_err(str::to_owned)?;
            let failure_policy = parse_failure_policy(
                args.get("failure_policy")
                    .and_then(Value::as_str)
                    .unwrap_or("skip"),
            )
            .map_err(str::to_owned)?;
            let loop_count = args
                .get("loop_count")
                .and_then(Value::as_u64)
                .map(|v| v.min(1000) as u32)
                .unwrap_or(1);
            let optimize_order = args
                .get("optimize_order")
                .and_then(Value::as_bool)
                .unwrap_or(false);

            let task_id = format!("agent-wp-{}", uuid::Uuid::new_v4());
            let request_id = format!("agent-wpreq-{}", uuid::Uuid::new_v4().simple());
            let cmd = WaypointMissionCommand {
                client_id: "rust_agent".to_owned(),
                task_id: task_id.clone(),
                request_id,
                kind: enums::WaypointCommandKind::START,
                loop_mode,
                loop_count,
                loop_interval_s: 0.0,
                failure_policy,
                max_retries: 1,
                default_speed_mps: 0.0,
                default_radius_m: 0.0,
                optimize_order,
                target_index: 0,
                reason: "agent_navigate_waypoints".to_owned(),
                waypoints: items.clone(),
            };
            let backend = Arc::clone(&state.backend);
            let cmd_clone = cmd.clone();
            let outcome = tokio::task::spawn_blocking(move || backend.send_waypoint_command(&cmd_clone))
                .await
                .map_err(|e| format!("waypoint dispatch join failed: {e}"))??;
            if !outcome.accepted {
                return Err(format!("waypoint mission rejected: {}", outcome.reason));
            }
            let now = unix_now_s();
            let snap = WaypointMissionSnapshot {
                task_id: outcome.task_id.clone(),
                state: enums::WaypointMissionState::PLANNING,
                state_name: waypoint_state_name(enums::WaypointMissionState::PLANNING).to_owned(),
                loop_mode: waypoint_loop_mode_name(loop_mode).to_owned(),
                current_index: outcome.current_index,
                waypoint_count: outcome.waypoint_count.max(items.len() as u32),
                completed_waypoints: 0,
                skipped_waypoints: 0,
                current_loop: 0,
                loop_count,
                reverse_leg: false,
                returning_home: false,
                remaining_distance_m: 0.0,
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
            Ok(json!({
                "ok": true,
                "accepted": true,
                "task_id": outcome.task_id,
                "waypoint_count": outcome.waypoint_count,
                "loop_mode": waypoint_loop_mode_name(loop_mode),
                "reason": outcome.reason,
            }))
        })
    }

    fn skip_current_waypoint(&self, reason: &str) -> BoxFuture<'_, Result<Value, String>> {
        let reason_owned = reason.to_owned();
        Box::pin(async move {
            let state = self.upgrade()?;
            let cmd = WaypointMissionCommand {
                client_id: "rust_agent".to_owned(),
                task_id: String::new(),
                request_id: format!("agent-wpskip-{}", uuid::Uuid::new_v4().simple()),
                kind: enums::WaypointCommandKind::SKIP_CURRENT,
                loop_mode: 0,
                loop_count: 0,
                loop_interval_s: 0.0,
                failure_policy: 0,
                max_retries: 0,
                default_speed_mps: 0.0,
                default_radius_m: 0.0,
                optimize_order: false,
                target_index: 0,
                reason: reason_owned,
                waypoints: Vec::new(),
            };
            let backend = Arc::clone(&state.backend);
            let outcome = tokio::task::spawn_blocking(move || backend.send_waypoint_command(&cmd))
                .await
                .map_err(|e| format!("skip join failed: {e}"))??;
            Ok(json!({
                "ok": outcome.accepted,
                "accepted": outcome.accepted,
                "task_id": outcome.task_id,
                "current_index": outcome.current_index,
                "waypoint_count": outcome.waypoint_count,
                "reason": outcome.reason,
            }))
        })
    }

    fn waypoint_mission_status(&self) -> Value {
        let Some(state) = self.state.upgrade() else {
            return json!({"active": false});
        };
        let tel = state.telemetry.read();
        match tel.nav.waypoint_mission.as_ref() {
            Some(m) => m.to_json(),
            None => json!({"active": false}),
        }
    }

    fn stop_robot(&self, reason: &str) -> BoxFuture<'_, Result<Value, String>> {
        let reason_owned = reason.to_owned();
        Box::pin(async move {
            let state = self.upgrade()?;
            let explore_target = state.active_explore_identity();
            let backend = Arc::clone(&state.backend);
            let r = reason_owned.clone();
            // Send navd STOP first so motion halts before Follow or Explore teardown waits.
            let outcome = tokio::task::spawn_blocking(move || {
                let _ = backend.send_operator_sample(
                    "gateway-agent-stop",
                    1,
                    1,
                    0.0,
                    0.0,
                    0.0,
                    false,
                    false,
                    100,
                );
                let nav_res = backend.send_nav_simple(enums::NavigationCommandKind::STOP, "", &r);
                if let Some((run_id, sess_id)) = explore_target {
                    let _ = backend.send_explore_stop(&run_id, &sess_id, &r);
                }
                nav_res
            })
            .await
            .map_err(|e| format!("stop task failed: {e}"))??;
            if let Some((active_id, active_sess)) = state.follow.active_follow_ref() {
                let _ = state
                    .follow
                    .cancel_follow_task(&active_id, &active_sess, &reason_owned, "")
                    .await;
            } else {
                let _ = state.follow.stop_servo("", &state.session_id).await;
            }
            Ok(json!({
                "ok": true,
                "accepted": outcome.accepted,
                "reason": reason_owned,
            }))
        })
    }

    fn start_follow(&self, target: &str) -> BoxFuture<'_, Result<Value, String>> {
        let target = target.trim().to_owned();
        Box::pin(async move {
            let state = self.upgrade()?;
            if state.is_estop_latched() {
                return Err("cannot start follow while E-stop is latched".to_owned());
            }
            if let Some(blocker) = state.mode_controller.follow_mode_blocker() {
                return Err(blocker.to_owned());
            }
            let receipt = state
                .follow
                .start_follow(&target, "", "", "rust_agent", false)
                .await;
            Ok(receipt)
        })
    }

    fn stop_follow(&self, reason: &str) -> BoxFuture<'_, Result<Value, String>> {
        let reason = reason.to_owned();
        Box::pin(async move {
            let state = self.upgrade()?;
            if let Some((active_id, active_sess)) = state.follow.active_follow_ref() {
                let res = state
                    .follow
                    .cancel_follow_task(&active_id, &active_sess, &reason, "")
                    .await;
                return Ok(res);
            }
            Ok(state.follow.stop_servo("", &state.session_id).await)
        })
    }

    fn start_exploration(&self) -> BoxFuture<'_, Result<Value, String>> {
        Box::pin(async move {
            let state = self.upgrade()?;
            if state.is_estop_latched() {
                return Err("cannot start exploration while E-stop is latched".to_owned());
            }
            let run_id = format!("exp-run-{}", uuid::Uuid::new_v4().simple());
            let product_session_id = state.product_session_id.clone();
            let run_c = run_id.clone();
            let sess_c = product_session_id.clone();
            let backend = Arc::clone(&state.backend);
            let outcome = tokio::task::spawn_blocking(move || {
                backend.send_explore_start(&run_c, &sess_c, "live", "", "rust_agent")
            })
            .await
            .map_err(|e| format!("explore task failed: {e}"))??;
            if outcome.accepted {
                let effective_run_id = if outcome.task_id.is_empty() {
                    run_id
                } else {
                    outcome.task_id
                };
                let mut tel = state.telemetry.write();
                tel.exploration.active = true;
                tel.exploration.run_id = effective_run_id;
                tel.exploration.product_session_id = product_session_id;
                tel.exploration.state = "running".to_owned();
                tel.exploration.route = "live".to_owned();
                tel.exploration.reason = outcome.reason.clone();
                tel.exploration.updated_at = Some(Instant::now());
            }
            Ok(json!({
                "ok": outcome.accepted,
                "accepted": outcome.accepted,
                "reason": outcome.reason,
            }))
        })
    }

    fn stop_exploration(&self, reason: &str) -> BoxFuture<'_, Result<Value, String>> {
        let reason = reason.to_owned();
        Box::pin(async move {
            let state = self.upgrade()?;
            let Some((run_id, sess_id)) = state.active_explore_identity() else {
                return Ok(json!({
                    "ok": true,
                    "accepted": true,
                    "reason": "exploration_already_stopped",
                }));
            };
            let backend = Arc::clone(&state.backend);
            let r = reason.clone();
            let outcome = tokio::task::spawn_blocking(move || {
                backend.send_explore_stop(&run_id, &sess_id, &r)
            })
            .await
            .map_err(|e| format!("explore stop task failed: {e}"))??;
            if outcome.accepted {
                let mut tel = state.telemetry.write();
                tel.exploration.active = false;
                tel.exploration.state = "cancelled".to_owned();
                tel.exploration.reason = outcome.reason.clone();
                tel.exploration.updated_at = Some(Instant::now());
            }
            Ok(json!({
                "ok": outcome.accepted,
                "accepted": outcome.accepted,
                "reason": outcome.reason,
            }))
        })
    }

    fn posture_command(&self, posture: &str) -> BoxFuture<'_, Result<Value, String>> {
        let norm = posture.trim().to_ascii_lowercase();
        Box::pin(async move {
            let state = self.upgrade()?;
            let (kind, blocks_estop) = match norm.as_str() {
                "stand" | "stand_up" => (enums::NavigationCommandKind::STAND, true),
                "sit" | "sit_down" | "lie" => (enums::NavigationCommandKind::SIT, false),
                _ => return Err(format!("unsupported posture '{norm}'")),
            };
            if blocks_estop && state.is_estop_latched() {
                return Err(format!("posture '{norm}' blocked while E-stop is latched"));
            }
            let backend = Arc::clone(&state.backend);
            let reason = format!("rust_agent:{norm}");
            let outcome = tokio::task::spawn_blocking(move || {
                backend.send_nav_simple(kind, "", &reason)
            })
            .await
            .map_err(|e| format!("posture task failed: {e}"))??;
            Ok(json!({
                "ok": outcome.accepted,
                "accepted": outcome.accepted,
                "posture": norm,
            }))
        })
    }

    fn capture_camera_jpeg(&self) -> BoxFuture<'_, Option<Vec<u8>>> {
        Box::pin(async move {
            let state = self.state.upgrade()?;
            let backend = Arc::clone(&state.backend);
            if let Ok(Some((bytes, _, _))) =
                tokio::task::spawn_blocking(move || backend.read_camera_jpeg()).await
            {
                if !bytes.is_empty() {
                    return Some(bytes);
                }
            }
            let jpeg = state
                .telemetry
                .read()
                .camera
                .latest_jpeg
                .as_ref()
                .map(|b| b.to_vec());
            jpeg
        })
    }

    fn plan_walking_route(
        &self,
        dest_lng: f64,
        dest_lat: f64,
        dest_datum: &str,
        origin_lng: Option<f64>,
        origin_lat: Option<f64>,
    ) -> BoxFuture<'_, Result<Value, String>> {
        let datum = dest_datum.to_owned();
        Box::pin(async move {
            let (o_lng, o_lat, o_datum) = match (origin_lng, origin_lat) {
                (Some(lng), Some(lat)) => (lng, lat, "GCJ02"),
                _ => match crate::routes::geography::read_live_gnss_wgs84().await {
                    Some((lon, lat)) => (lon, lat, "WGS84"),
                    None => return Err("origin_unavailable: no live GNSS fix".to_owned()),
                },
            };
            let route = lingtu_cloud_ai::geo::plan_walking_route(
                o_lng, o_lat, o_datum, dest_lng, dest_lat, &datum,
            )
            .await;
            serde_json::to_value(route).map_err(|e| e.to_string())
        })
    }

    fn navigate_geo_route(
        &self,
        dest_lng: f64,
        dest_lat: f64,
        dest_name: &str,
        dest_datum: &str,
    ) -> BoxFuture<'_, Result<Value, String>> {
        let name = dest_name.to_owned();
        let datum = dest_datum.to_owned();
        Box::pin(async move {
            let state = self.upgrade()?;
            crate::routes::geography::dispatch_geo_route_mission(
                state, dest_lng, dest_lat, &name, &datum, None,
            )
            .await
            .map_err(|(_, msg)| msg)
        })
    }
}

#[derive(Debug, Default, Deserialize)]
struct InstructionBody {
    #[serde(default, alias = "instruction", alias = "prompt")]
    text: String,
    #[serde(default)]
    run_id: Option<String>,
}

async fn maybe_proxy(state: &GatewayState, req: Request) -> Result<Request, Response> {
    if let Some(ref target) = state.agent_upstream {
        let path = req.uri().path().to_owned();
        return Err(forward_request(target, &path, req, Duration::from_secs(60), None).await);
    }
    Ok(req)
}

async fn read_json_body<T: for<'de> Deserialize<'de>>(req: Request) -> Result<T, Response> {
    let bytes = axum::body::to_bytes(req.into_body(), 1024 * 1024)
        .await
        .map_err(|_| error_response(StatusCode::BAD_REQUEST, "invalid_body", "failed to read body"))?;
    if bytes.is_empty() {
        serde_json::from_slice(b"{}")
            .map_err(|e| error_response(StatusCode::BAD_REQUEST, "invalid_json", e.to_string()))
    } else {
        serde_json::from_slice(&bytes)
            .map_err(|e| error_response(StatusCode::BAD_REQUEST, "invalid_json", e.to_string()))
    }
}

pub async fn post_instruction(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    let req = match maybe_proxy(&state, req).await {
        Ok(r) => r,
        Err(resp) => return resp,
    };
    let Some(ref agent) = state.cloud_agent else {
        return error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "semantic_sidecar_unavailable",
            "Set DOSO_VOICE_GATEWAY_URL (--cloud-gateway-url) or LINGTU_AGENT_UPSTREAM_URL (--agent-upstream) to enable instructions",
        );
    };
    let body: InstructionBody = match read_json_body(req).await {
        Ok(b) => b,
        Err(resp) => return resp,
    };
    let text = body.text.trim();
    if text.is_empty() {
        return error_response(
            StatusCode::BAD_REQUEST,
            "empty_instruction",
            "instruction 'text' is required",
        );
    }
    let receipt = agent.submit_instruction(text, body.run_id);
    json_response(
        StatusCode::OK,
        json!({
            "ok": receipt.ok,
            "accepted": receipt.accepted,
            "status": "ok",
            "stage": "submitted",
            "operation": "start",
            "executor": receipt.executor,
            "run_id": receipt.run_id,
            "state": receipt.state,
            "instruction": receipt.instruction,
            "execution_confirmed": false,
            "motor_confirmed": false,
        }),
    )
}

pub async fn get_agent_run(
    State(state): State<Arc<GatewayState>>,
    AxumPath(run_id): AxumPath<String>,
    req: Request,
) -> Response {
    if let Err(resp) = maybe_proxy(&state, req).await {
        return resp;
    }
    let Some(ref agent) = state.cloud_agent else {
        return json_response(
            StatusCode::OK,
            json!({"found": false, "run_id": run_id, "reason": "agent_unavailable"}),
        );
    };
    match agent.get_run(&run_id) {
        Some(rec) => json_response(
            StatusCode::OK,
            json!({
                "found": true,
                "retention": "rust_gateway_ring",
                "run_id": rec.run_id,
                "instruction": rec.instruction,
                "state": rec.state,
                "reply": rec.reply,
                "error": rec.error,
                "provider": rec.provider,
                "model": rec.model,
                "failover": rec.failover,
                "steps": rec.steps,
                "created_at": rec.created_at,
                "updated_at": rec.updated_at,
                "elapsed_ms": rec.elapsed_ms,
            }),
        ),
        None => json_response(
            StatusCode::OK,
            json!({"found": false, "run_id": run_id, "reason": "not_found"}),
        ),
    }
}

pub async fn post_agent_run_cancel(
    State(state): State<Arc<GatewayState>>,
    AxumPath(run_id): AxumPath<String>,
    req: Request,
) -> Response {
    if let Err(resp) = maybe_proxy(&state, req).await {
        return resp;
    }
    let Some(ref agent) = state.cloud_agent else {
        return error_response(
            StatusCode::SERVICE_UNAVAILABLE,
            "agent_unavailable",
            "Cloud AI agent is not configured",
        );
    };
    let cancelled = agent.cancel_run(&run_id);
    if cancelled {
        let backend = Arc::clone(&state.backend);
        let _ = tokio::task::spawn_blocking(move || {
            let _ = backend.send_nav_simple(
                enums::NavigationCommandKind::STOP,
                "",
                "agent_run_cancelled",
            );
        })
        .await;
    }
    json_response(
        StatusCode::OK,
        json!({
            "ok": cancelled,
            "accepted": cancelled,
            "cancel_requested": cancelled,
            "run_id": run_id,
            "status": if cancelled { "cancelling" } else { "rejected" },
            "stage": "submitted",
            "execution_confirmed": false,
        }),
    )
}

pub async fn get_agent_options(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    if let Err(resp) = maybe_proxy(&state, req).await {
        return resp;
    }
    let Some(ref cloud) = state.cloud_ai else {
        return json_response(
            StatusCode::OK,
            json!({
                "available": false,
                "instruction_available": false,
                "reason": "cloud_ai_not_configured",
                "provider": "doso_gateway",
                "default_model": "nav_plan",
                "models": [],
            }),
        );
    };
    let configured = cloud.has_credentials();
    let default_reasoning = json!([{"id": "default", "label": "默认"}]);
    let attachments_accept =
        ".cpp,.csv,.h,.jpeg,.jpg,.js,.json,.log,.md,.png,.py,.ts,.txt,.webp,.yaml,.yml";
    // Without --agent-upstream, /api/v1/agent/conversations returns 503; report available=false
    // so Web does not auto-create conversations while exposing native /api/v1/instruction support.
    json_response(
        StatusCode::OK,
        json!({
            "available": false,
            "instruction_available": true,
            "reason": "conversations_sidecar_not_configured",
            "provider": "doso_gateway",
            "gateway_url": cloud.root_url(),
            "device_id": cloud.device_id(),
            "default_permission_mode": "default",
            "permission_modes": ["read_only", "default", "full_access"],
            "default_model": "nav_plan",
            "default_reasoning": "default",
            "models": [
                {
                    "id": "nav_plan",
                    "label": "云端导航规划（自动路由容灾）",
                    "provider": "doso_gateway",
                    "configured": configured,
                    "image_input": false,
                    "reasoning": default_reasoning,
                },
                {
                    "id": "vision",
                    "label": "云端视觉推理（VLM）",
                    "provider": "doso_gateway",
                    "configured": configured,
                    "image_input": true,
                    "reasoning": default_reasoning,
                },
                {
                    "id": "chat",
                    "label": "云端快速对话",
                    "provider": "doso_gateway",
                    "configured": configured,
                    "image_input": false,
                    "reasoning": default_reasoning,
                },
            ],
            "attachments": {
                "accept": attachments_accept,
                "max_files": 4,
                "max_file_bytes": 10_485_760,
            },
        }),
    )
}

pub async fn post_agent_connection_test(
    State(state): State<Arc<GatewayState>>,
    req: Request,
) -> Response {
    if let Err(resp) = maybe_proxy(&state, req).await {
        return resp;
    }
    let Some(ref cloud) = state.cloud_ai else {
        return json_response(
            StatusCode::OK,
            json!({
                "ok": false,
                "provider": "doso_gateway",
                "endpoint_verified": false,
                "error": "DOSO_VOICE_GATEWAY_URL is not configured",
            }),
        );
    };
    match cloud.healthz(Duration::from_secs(5)).await {
        Ok(report) => json_response(
            StatusCode::OK,
            json!({
                "ok": report.ok,
                "provider": "doso_gateway",
                "model": "nav_plan",
                "latency_ms": report.latency_ms,
                "endpoint_verified": report.ok,
                "credentials_configured": cloud.has_credentials(),
                "gateway": report.payload,
            }),
        ),
        Err(err) => json_response(
            StatusCode::OK,
            json!({
                "ok": false,
                "provider": "doso_gateway",
                "model": "nav_plan",
                "endpoint_verified": false,
                "error": err.to_string(),
            }),
        ),
    }
}
