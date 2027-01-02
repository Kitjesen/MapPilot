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
use lingtu_cloud_ai::{
    plan_terminal_approach, project_pixel_to_3d, BoxFuture, CameraModel, RaycastConfig,
    RaycastGoal, RobotToolExecutor, SpatialSiteStatus, DEFAULT_ARRIVAL_THRESHOLD_M,
    DEFAULT_WALL_STANDOFF_M,
};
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

    fn active_map_key(state: &GatewayState) -> String {
        read_active_map_file(&state.config.maps_dir).unwrap_or_else(|| "live".to_owned())
    }

    /// Wait briefly after nav arrival so the next camera inspection sees a settled post-rotation frame
    /// instead of a stale pre-turn image. Skips immediately when no live camera stream is active.
    async fn wait_fresh_camera_frame(state: &GatewayState, max_wait: Duration) {
        let initial_stamp = state.telemetry.read().camera.updated_at;
        let Some(prev) = initial_stamp else {
            return;
        };
        if prev.elapsed() > Duration::from_secs(3) {
            return;
        }
        let arrived_at = Instant::now();
        let deadline = arrived_at + max_wait;
        while Instant::now() < deadline {
            if state
                .telemetry
                .read()
                .camera
                .updated_at
                .is_some_and(|t| t > arrived_at)
            {
                return;
            }
            tokio::time::sleep(Duration::from_millis(35)).await;
        }
    }

    fn raycast_live_pixel(
        state: &GatewayState,
        u: f64,
        v: f64,
        standoff_override_m: Option<f64>,
    ) -> (RaycastGoal, [f64; 4]) {
        let (rx, ry, rz, ryaw) = {
            let tel = state.telemetry.read();
            let (x, y, z, yaw, _, _) = GatewayState::resolved_odom_pose(&tel);
            (x, y, z, yaw)
        };
        let (rgbd_depth_m, live_intr) = state.sample_aligned_depth(u, v);
        let (ext, intr_opt) = &state.camera_calibration;
        let (w, h, fx, fy, cx, cy) = match live_intr.as_ref().or(intr_opt.as_ref()) {
            Some(k) => (k.width, k.height, k.fx, k.fy, k.cx, k.cy),
            // Conservative D435i 640x480 fallback when robot.yaml omits explicit intrinsics.
            None => (640, 480, 610.0, 610.0, 320.0, 240.0),
        };
        let cam = CameraModel::from_body_and_extrinsics(
            w,
            h,
            fx,
            fy,
            cx,
            cy,
            [rx, ry, rz, ryaw],
            [ext.x, ext.y, ext.z, ext.roll, ext.pitch, ext.yaw],
        );
        let cfg = RaycastConfig {
            support_height_m: state.support_height_m(),
            ..RaycastConfig::default()
        };
        let points: Vec<[f32; 3]> = {
            let guard = state.cloud.lock();
            guard.scene_cache.points_slice().to_vec()
        };
        let hit = project_pixel_to_3d(
            &points,
            &cam,
            [rx, ry, rz],
            u,
            v,
            &cfg,
            standoff_override_m,
            rgbd_depth_m,
        );
        (hit, [rx, ry, rz, ryaw])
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
            if state.follow.needs_observations() {
                let _ = state.stop_follow_coordinated("", "", &reason_owned).await;
            }
            Ok(json!({
                "ok": true,
                "accepted": outcome.accepted,
                "reason": reason_owned,
            }))
        })
    }

    fn start_follow(
        &self,
        target: &str,
        require_confirmation: bool,
    ) -> BoxFuture<'_, Result<Value, String>> {
        let target = target.trim().to_owned();
        Box::pin(async move {
            let state = self.upgrade()?;
            match state
                .start_follow_coordinated(&target, "", "", "rust_agent", require_confirmation)
                .await
            {
                Ok(receipt) if receipt["accepted"].as_bool() == Some(true) => Ok(receipt),
                Ok(receipt) => Err(receipt["error"]
                    .as_str()
                    .or_else(|| receipt["reason"].as_str())
                    .unwrap_or("follow_rejected")
                    .to_owned()),
                Err((_status, body)) => Err(body["error"]
                    .as_str()
                    .or_else(|| body["reason"].as_str())
                    .unwrap_or("follow_rejected")
                    .to_owned()),
            }
        })
    }

    fn stop_follow(&self, reason: &str) -> BoxFuture<'_, Result<Value, String>> {
        let reason = reason.to_owned();
        Box::pin(async move {
            let state = self.upgrade()?;
            Ok(state.stop_follow_coordinated("", "", &reason).await)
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

    fn spatial_memory_summary(&self) -> Value {
        let Some(state) = self.state.upgrade() else {
            return json!({"map_id": "live", "sites": []});
        };
        let map_id = Self::active_map_key(&state);
        let sites = state.spatial_memory.recent_summary(&map_id, 8);
        json!({
            "map_id": map_id,
            "sites": sites,
        })
    }

    fn query_spatial_memory(
        &self,
        query: &str,
        top_k: usize,
    ) -> BoxFuture<'_, Result<(Value, Vec<Vec<u8>>), String>> {
        let q = query.to_owned();
        Box::pin(async move {
            let state = self.upgrade()?;
            let map_id = Self::active_map_key(&state);
            let matches = state.spatial_memory.query(&map_id, &q, top_k, false);
            let mut snaps = Vec::new();
            for m in matches.iter().take(3) {
                if let Some(jpeg) = state.spatial_memory.load_snapshot_jpeg(&map_id, &m.site.site_id) {
                    snaps.push(jpeg);
                }
            }
            Ok((
                json!({
                    "ok": true,
                    "map_id": map_id,
                    "query": q,
                    "matches": matches,
                }),
                snaps,
            ))
        })
    }

    fn remember_observation(
        &self,
        u: f64,
        v: f64,
        label: &str,
        description: &str,
    ) -> BoxFuture<'_, Result<Value, String>> {
        let label = label.to_owned();
        let description = description.to_owned();
        Box::pin(async move {
            let state = self.upgrade()?;
            let (hit, body_pose) = Self::raycast_live_pixel(&state, u, v, None);
            if !hit.ok {
                return Err(format!("pixel_raycast_failed: {}", hit.reason));
            }
            let jpeg = self.capture_camera_jpeg().await;
            let map_id = Self::active_map_key(&state);
            let site = state.spatial_memory.record_sighting(
                &map_id,
                &label,
                &description,
                hit.hit_xyz,
                body_pose,
                jpeg.as_deref(),
            )?;
            Ok(json!({
                "ok": true,
                "map_id": map_id,
                "site": site,
                "raycast": hit,
            }))
        })
    }

    fn retire_spatial_memory(
        &self,
        site_id: &str,
        status: &str,
        reason: &str,
    ) -> BoxFuture<'_, Result<Value, String>> {
        let sid = site_id.to_owned();
        let st = status.to_owned();
        let rsn = reason.to_owned();
        Box::pin(async move {
            let state = self.upgrade()?;
            let parsed = match st.trim().to_ascii_lowercase().as_str() {
                "retired_empty" | "empty" | "relocated" => SpatialSiteStatus::RetiredEmpty,
                "blocked" => SpatialSiteStatus::Blocked,
                "active" => SpatialSiteStatus::Active,
                other => return Err(format!("unsupported site status '{other}'")),
            };
            let map_id = Self::active_map_key(&state);
            let updated = state
                .spatial_memory
                .update_site_status(&map_id, &sid, parsed, &rsn)?;
            Ok(json!({
                "ok": true,
                "map_id": map_id,
                "site": updated,
            }))
        })
    }

    fn move_pixel(
        &self,
        u: f64,
        v: f64,
        reason: &str,
    ) -> BoxFuture<'_, Result<Value, String>> {
        let reason_owned = reason.to_owned();
        Box::pin(async move {
            let state = self.upgrade()?;
            let (hit, _) = Self::raycast_live_pixel(&state, u, v, None);
            if !hit.ok {
                return Err(format!("move_pixel raycast failed: {}", hit.reason));
            }
            let nav = Self::dispatch_pose(
                state,
                hit.goal_xyz[0],
                hit.goal_xyz[1],
                Some(hit.goal_xyz[2]),
                Some(hit.goal_yaw_rad),
            )
            .await?;
            Ok(json!({
                "ok": true,
                "reason": reason_owned,
                "raycast": hit,
                "nav": nav,
            }))
        })
    }

    fn approach_target(
        &self,
        u: f64,
        v: f64,
        label: &str,
        description: &str,
        standoff_m: Option<f64>,
    ) -> BoxFuture<'_, Result<Value, String>> {
        let label = label.to_owned();
        let description = description.to_owned();
        Box::pin(async move {
            let state = self.upgrade()?;
            let standoff = standoff_m.unwrap_or(DEFAULT_WALL_STANDOFF_M).clamp(0.45, 1.40);
            let (hit, body_pose) = Self::raycast_live_pixel(&state, u, v, Some(standoff));
            if !hit.ok {
                return Err(format!("approach_target raycast failed: {}", hit.reason));
            }

            // Record/update 3D spatial memory automatically whenever target has a label or description.
            let mut site_id: Option<String> = None;
            if !label.trim().is_empty() || !description.trim().is_empty() {
                let jpeg = self.capture_camera_jpeg().await;
                let map_id = Self::active_map_key(&state);
                if let Ok(site) = state.spatial_memory.record_sighting(
                    &map_id,
                    &label,
                    &description,
                    hit.hit_xyz,
                    body_pose,
                    jpeg.as_deref(),
                ) {
                    site_id = Some(site.site_id);
                }
            }

            let plan = plan_terminal_approach(
                &hit,
                [body_pose[0], body_pose[1], body_pose[2]],
                DEFAULT_ARRIVAL_THRESHOLD_M,
                standoff,
            );
            if plan.arrived {
                return Ok(json!({
                    "ok": true,
                    "arrived": true,
                    "action": "arrived",
                    "surface_distance_m": plan.surface_distance_m,
                    "arrival_threshold_m": plan.arrival_threshold_m,
                    "hit_xyz": plan.hit_xyz,
                    "source": plan.source,
                    "site_id": site_id,
                }));
            }

            // Probe ranked front/angled inspection viewpoints against navd's 3D PlanPreview.
            let candidates = plan.candidate_poses.clone();
            let backend = Arc::clone(&state.backend);
            let selected = tokio::task::spawn_blocking(move || {
                for (idx, pose) in candidates.iter().enumerate() {
                    if let Ok(preview) =
                        backend.send_plan_preview(pose[0], pose[1], pose[2], 0.30, 1.0)
                    {
                        if preview.feasible {
                            return Some((idx, *pose, true, preview.reason));
                        }
                    }
                }
                candidates
                    .first()
                    .copied()
                    .map(|p| (0usize, p, false, "preview_unavailable_fallback".to_owned()))
            })
            .await
            .map_err(|e| format!("approach preview join failed: {e}"))?
            .ok_or_else(|| "no_approach_candidate".to_owned())?;

            let (cand_idx, chosen, preview_verified, preview_reason) = selected;
            let nav = Self::dispatch_pose(
                state,
                chosen[0],
                chosen[1],
                Some(chosen[2]),
                Some(chosen[3]),
            )
            .await?;

            Ok(json!({
                "ok": true,
                "arrived": false,
                "action": "approaching",
                "surface_distance_m": plan.surface_distance_m,
                "arrival_threshold_m": plan.arrival_threshold_m,
                "hit_xyz": plan.hit_xyz,
                "source": plan.source,
                "site_id": site_id,
                "selected_candidate_index": cand_idx,
                "preview_verified": preview_verified,
                "preview_reason": preview_reason,
                "goal_pose": chosen,
                "nav": nav,
            }))
        })
    }

    fn explore_toward(
        &self,
        x: f64,
        y: f64,
        ttl_s: f64,
        reason: &str,
    ) -> BoxFuture<'_, Result<Value, String>> {
        let reason_owned = reason.to_owned();
        Box::pin(async move {
            let state = self.upgrade()?;
            if state.is_estop_latched() {
                return Err("cannot explore while E-stop is latched".to_owned());
            }
            if !(x.is_finite() && y.is_finite() && ttl_s.is_finite()) {
                return Err("explore_toward coordinates must be finite".to_owned());
            }
            let (run_id, sess_id) = match state.active_explore_identity() {
                Some(pair) => pair,
                None => {
                    let started = self.start_exploration().await?;
                    if !started.get("accepted").and_then(Value::as_bool).unwrap_or(false) {
                        return Err(format!("failed to start exploration: {started}"));
                    }
                    state.active_explore_identity().unwrap_or_else(|| {
                        (
                            format!("exp-run-{}", uuid::Uuid::new_v4().simple()),
                            state.product_session_id.clone(),
                        )
                    })
                }
            };
            let backend = Arc::clone(&state.backend);
            let r_id = run_id.clone();
            let s_id = sess_id.clone();
            let rsn = reason_owned.clone();
            let outcome = tokio::task::spawn_blocking(move || {
                backend.send_directed_exploration(&r_id, &s_id, Some((x, y, ttl_s)), &rsn)
            })
            .await
            .map_err(|e| format!("directed explore join failed: {e}"))??;
            Ok(json!({
                "ok": outcome.accepted,
                "accepted": outcome.accepted,
                "exploration_run_id": run_id,
                "target_xy": [x, y],
                "ttl_s": ttl_s,
                "reason": outcome.reason,
            }))
        })
    }

    fn wait_for_navigation(
        &self,
        task_id: &str,
        timeout_s: f64,
    ) -> BoxFuture<'_, Result<Value, String>> {
        let wanted_tid = task_id.trim().to_owned();
        Box::pin(async move {
            let state = self.upgrade()?;
            let started = Instant::now();
            let deadline = started + Duration::from_secs_f64(timeout_s.clamp(0.2, 120.0));
            loop {
                let snap = {
                    let tel = state.telemetry.read();
                    let (rx, ry, rz, ryaw, _, _) = GatewayState::resolved_odom_pose(&tel);
                    (
                        tel.safety.estop_latched,
                        tel.nav.lifecycle_state,
                        tel.nav.physical_settled,
                        tel.nav.active_task_id.clone(),
                        [rx, ry, rz, ryaw],
                    )
                };
                let (estop, life, settled, active_tid, pose) = snap;
                if estop {
                    return Ok(json!({
                        "ok": false,
                        "arrived": false,
                        "nav_state": "ESTOP",
                        "estop_latched": true,
                        "pose": pose,
                        "elapsed_ms": started.elapsed().as_millis() as u64,
                    }));
                }

                // Check nav_tasks first: real navd clears active_goal -> IDLE before publishing
                // NavigationState, while NavigationGoalStatus records terminal SUCCESS/FAILED/CANCELLED.
                let task_terminal = if !wanted_tid.is_empty() {
                    let tasks = state.nav_tasks.read();
                    tasks
                        .iter()
                        .rev()
                        .find(|t| t.task_id == wanted_tid)
                        .and_then(|t| match t.state.as_str() {
                            "SUCCESS" | "FAILED" | "CANCELLED" => {
                                Some((t.state.clone(), t.reason.clone()))
                            }
                            _ => None,
                        })
                } else {
                    None
                };
                if let Some((term_state, term_reason)) = task_terminal {
                    let arrived = term_state == "SUCCESS";
                    if arrived {
                        Self::wait_fresh_camera_frame(&state, Duration::from_millis(600)).await;
                    }
                    let final_pose = {
                        let tel = state.telemetry.read();
                        let (rx, ry, rz, ryaw, _, _) = GatewayState::resolved_odom_pose(&tel);
                        [rx, ry, rz, ryaw]
                    };
                    return Ok(json!({
                        "ok": arrived,
                        "arrived": arrived,
                        "nav_state": term_state,
                        "physical_settled": settled || arrived,
                        "task_id": wanted_tid,
                        "reason": term_reason,
                        "pose": final_pose,
                        "elapsed_ms": started.elapsed().as_millis() as u64,
                    }));
                }

                let task_matches = wanted_tid.is_empty()
                    || active_tid.is_empty()
                    || active_tid == wanted_tid;
                if task_matches {
                    match life {
                        enums::NavigationLifecycle::SUCCESS => {
                            Self::wait_fresh_camera_frame(&state, Duration::from_millis(600)).await;
                            let final_pose = {
                                let tel = state.telemetry.read();
                                let (rx, ry, rz, ryaw, _, _) = GatewayState::resolved_odom_pose(&tel);
                                [rx, ry, rz, ryaw]
                            };
                            return Ok(json!({
                                "ok": true,
                                "arrived": true,
                                "nav_state": "SUCCESS",
                                "physical_settled": settled,
                                "task_id": active_tid,
                                "pose": final_pose,
                                "elapsed_ms": started.elapsed().as_millis() as u64,
                            }));
                        }
                        enums::NavigationLifecycle::FAILED
                        | enums::NavigationLifecycle::CANCELLED => {
                            let label = if life == enums::NavigationLifecycle::FAILED {
                                "FAILED"
                            } else {
                                "CANCELLED"
                            };
                            return Ok(json!({
                                "ok": false,
                                "arrived": false,
                                "nav_state": label,
                                "task_id": active_tid,
                                "pose": pose,
                                "elapsed_ms": started.elapsed().as_millis() as u64,
                            }));
                        }
                        _ => {}
                    }
                }
                if Instant::now() >= deadline {
                    return Ok(json!({
                        "ok": false,
                        "arrived": false,
                        "nav_state": "TIMEOUT",
                        "task_id": active_tid,
                        "pose": pose,
                        "elapsed_ms": started.elapsed().as_millis() as u64,
                    }));
                }
                tokio::time::sleep(Duration::from_millis(80)).await;
            }
        })
    }

    fn load_spatial_snapshot(&self, site_id: &str) -> Option<Vec<u8>> {
        let state = self.state.upgrade()?;
        let map_id = Self::active_map_key(&state);
        state.spatial_memory.load_snapshot_jpeg(&map_id, site_id)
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
    let active_default = cloud.default_model().trim();
    let default_model = if active_default.is_empty() {
        "nav_plan"
    } else {
        active_default
    };
    let default_reasoning = json!([{"id": "default", "label": "默认"}]);
    let attachments_accept =
        ".cpp,.csv,.h,.jpeg,.jpg,.js,.json,.log,.md,.png,.py,.ts,.txt,.webp,.yaml,.yml";
    let mut models = vec![
        json!({
            "id": "nav_plan",
            "label": "云端导航规划（自动路由容灾）",
            "provider": "doso_gateway",
            "configured": configured,
            "image_input": true,
            "reasoning": default_reasoning,
        }),
        json!({
            "id": "vision",
            "label": "云端视觉推理（VLM）",
            "provider": "doso_gateway",
            "configured": configured,
            "image_input": true,
            "reasoning": default_reasoning,
        }),
        json!({
            "id": "chat",
            "label": "云端快速对话",
            "provider": "doso_gateway",
            "configured": configured,
            "image_input": false,
            "reasoning": default_reasoning,
        }),
    ];
    if !matches!(default_model, "nav_plan" | "vision" | "chat") {
        models.insert(
            0,
            json!({
                "id": default_model,
                "label": format!("{default_model}（原生 Rust 空间大脑）"),
                "provider": "cloud_ai",
                "configured": configured,
                "image_input": true,
                "reasoning": default_reasoning,
            }),
        );
    }
    // Native pure-Rust /api/v1/agent/conversations & /api/v1/instruction are live whenever cloud_ai is configured.
    json_response(
        StatusCode::OK,
        json!({
            "available": true,
            "instruction_available": true,
            "reason": "native_rust_agent",
            "provider": "doso_gateway",
            "gateway_url": cloud.root_url(),
            "device_id": cloud.device_id(),
            "default_permission_mode": "default",
            "permission_modes": ["read_only", "default", "full_access"],
            "default_model": default_model,
            "default_reasoning": "default",
            "models": models,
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::{GatewayConfig, PlanPreviewOutcome, RuntimeBackend};
    use crate::zenoh_bridge::OfflineMockBackend;
    use std::sync::atomic::{AtomicUsize, Ordering};

    struct PreviewFallbackBackend {
        inner: Arc<OfflineMockBackend>,
        preview_calls: AtomicUsize,
    }

    impl RuntimeBackend for PreviewFallbackBackend {
        fn is_live_zenoh(&self) -> bool { false }
        fn send_nav_goal(&self, req: &GoalDispatch) -> Result<crate::state::CommandOutcome, String> {
            self.inner.send_nav_goal(req)
        }
        fn send_nav_simple(&self, kind: i32, task_id: &str, reason: &str) -> Result<crate::state::CommandOutcome, String> {
            self.inner.send_nav_simple(kind, task_id, reason)
        }
        fn wait_for_stop(&self, request_id: &str) -> Result<(), String> {
            self.inner.wait_for_stop(request_id)
        }
        fn configure_nav_mode(&self, cm: i32, av: bool, mid: &str, mp: &str, r: &str) -> Result<crate::state::CommandOutcome, String> {
            self.inner.configure_nav_mode(cm, av, mid, mp, r)
        }
        fn set_speed_limit(&self, s: f64, r: &str) -> Result<crate::state::CommandOutcome, String> {
            self.inner.set_speed_limit(s, r)
        }
        fn switch_profile(&self, p: &str, r: &str) -> Result<crate::state::CommandOutcome, String> {
            self.inner.switch_profile(p, r)
        }
        fn send_operator_control(&self, s: &str, e: u64, q: u64, a: i32, t: u32, r: &str) -> Result<crate::state::CommandOutcome, String> {
            self.inner.send_operator_control(s, e, q, a, t, r)
        }
        fn send_operator_sample(&self, s: &str, e: u64, q: u64, vx: f64, vy: f64, wz: f64, d: bool, m: bool, f: u32) -> Result<(), String> {
            self.inner.send_operator_sample(s, e, q, vx, vy, wz, d, m, f)
        }
        fn send_explore_command(&self, k: i32, run: &str, sess: &str, rt: &str, mid: &str, r: &str) -> Result<crate::state::CommandOutcome, String> {
            self.inner.send_explore_command(k, run, sess, rt, mid, r)
        }
        fn send_slam_relocalization(&self, a: &str, mp: &str, ip: Option<[f64; 4]>, ts: f64) -> Result<crate::state::SlamRelocOutcome, String> {
            self.inner.send_slam_relocalization(a, mp, ip, ts)
        }
        fn mapd_query(&self, req: Value) -> Result<Option<Value>, String> {
            self.inner.mapd_query(req)
        }
        fn map_activation(&self, op: crate::state::MapActivationOp, map_id: &str, reason: &str) -> Result<crate::state::CommandOutcome, String> {
            self.inner.map_activation(op, map_id, reason)
        }
        fn clear_cloud(&self) -> Result<(), String> {
            self.inner.clear_cloud()
        }
        fn read_camera_jpeg(&self) -> Option<(Vec<u8>, u32, u32)> {
            Some((vec![0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x10], 640, 480))
        }
        fn send_plan_preview(
            &self,
            x: f64,
            y: f64,
            z: f64,
            _r: f64,
            _t: f64,
        ) -> Result<PlanPreviewOutcome, String> {
            // Reject candidate 0 (e.g. blocked by table front), accept candidate 1 (angled view).
            let call = self.preview_calls.fetch_add(1, Ordering::SeqCst);
            Ok(PlanPreviewOutcome {
                feasible: call > 0,
                start_valid: true,
                reason: if call == 0 {
                    "direct_front_blocked".to_owned()
                } else {
                    "angled_view_ok".to_owned()
                },
                elapsed_ms: 0.4,
                planner: "toponav3d_mock".to_owned(),
                start: [0.0, 0.0, 0.35],
                goal: [x, y, z],
                path: vec![[0.0, 0.0, 0.35], [x, y, z]],
            })
        }
        fn send_directed_exploration(
            &self,
            exploration_run_id: &str,
            product_session_id: &str,
            target: Option<(f64, f64, f64)>,
            reason: &str,
        ) -> Result<crate::state::CommandOutcome, String> {
            self.inner
                .send_directed_exploration(exploration_run_id, product_session_id, target, reason)
        }
    }

    #[tokio::test]
    async fn gateway_approach_uses_lidar_cloud_preview_fallback_and_memory() {
        let tmp = std::env::temp_dir().join(format!("lt_gw_agent_{}", uuid::Uuid::new_v4().simple()));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut cfg = GatewayConfig::default();
        cfg.maps_dir = tmp.clone();
        let backend = Arc::new(PreviewFallbackBackend {
            inner: OfflineMockBackend::new(),
            preview_calls: AtomicUsize::new(0),
        });
        let state = GatewayState::new(cfg, backend);

        // Place robot at origin facing +X and inject a 3D target cluster at x = 2.6 m.
        {
            let mut tel = state.telemetry.write();
            tel.odom.x = 0.0;
            tel.odom.y = 0.0;
            tel.odom.z = 0.35;
            tel.odom.yaw = 0.0;
            tel.odom.updated_at = Some(Instant::now());
        }
        let mut pts = Vec::new();
        for iy in -2..=2 {
            for iz in 0..=4 {
                pts.push([2.60_f32, iy as f32 * 0.10, 0.25 + iz as f32 * 0.10]);
            }
        }
        state.ingest_points_pcld_v2(1, "map", &pts, true);

        let exec = GatewayToolExecutor {
            state: Arc::downgrade(&state),
        };

        // At 2.6 m away: must not declare arrived; must skip blocked candidate 0 and pick candidate 1.
        let res = exec
            .approach_target(0.5, 0.5, "吧台椅", "粉色花瓶旁的青绿色吧台椅", Some(0.70))
            .await
            .expect("approach 2.6m");
        assert_eq!(res["arrived"], false);
        assert_eq!(res["selected_candidate_index"], 1);
        assert_eq!(res["preview_verified"], true);
        let site_id = res["site_id"].as_str().expect("site recorded").to_owned();

        // Spatial memory recall returns the saved site + JPEG snapshot.
        let (qval, snaps) = exec
            .query_spatial_memory("粉色花瓶旁吧台椅", 3)
            .await
            .expect("query memory");
        assert_eq!(qval["matches"].as_array().unwrap().len(), 1);
        assert_eq!(snaps.len(), 1);

        // Move robot to 1.90 m (0.70 m from target): approach gate now approves arrival.
        {
            let mut tel = state.telemetry.write();
            tel.odom.x = 1.90;
        }
        let arrived = exec
            .approach_target(0.5, 0.5, "吧台椅", "", Some(0.70))
            .await
            .expect("approach close");
        assert_eq!(arrived["arrived"], true);

        // Dynamic relocation retirement hides the site from active queries.
        let retired = exec
            .retire_spatial_memory(&site_id, "retired_empty", "empty_on_recheck")
            .await
            .expect("retire");
        assert_eq!(retired["site"]["status"], "retired_empty");
        let (qval2, _) = exec
            .query_spatial_memory("粉色花瓶旁吧台椅", 3)
            .await
            .expect("query after retire");
        assert!(qval2["matches"].as_array().unwrap().is_empty());

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[tokio::test]
    async fn gateway_rgbd_depth_fallback_directed_explore_and_nav_wait() {
        use lingtu_follow_core::{DepthBuffer, DepthPixels};

        let tmp = std::env::temp_dir().join(format!("lt_gw_depth_{}", uuid::Uuid::new_v4().simple()));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut cfg = GatewayConfig::default();
        cfg.maps_dir = tmp.clone();
        let mock = OfflineMockBackend::new();
        let state = GatewayState::new(cfg, mock);

        // Empty LiDAR cloud + aligned 64x48 D435i depth frame at 1.8 m (simulating glass/sparse target).
        {
            let mut tel = state.telemetry.write();
            tel.odom.x = 0.0;
            tel.odom.y = 0.0;
            tel.odom.z = 0.35;
            tel.odom.yaw = 0.0;
            tel.odom.updated_at = Some(Instant::now());
        }
        *state.latest_depth.lock() = Some((
            Arc::new(DepthBuffer {
                width: 64,
                height: 48,
                ts: unix_now_s(),
                scale_m: 0.001,
                range_m: [0.25, 6.0],
                pixels: DepthPixels::U16(vec![1800u16; 64 * 48]),
            }),
            None,
        ));

        let exec = GatewayToolExecutor {
            state: Arc::downgrade(&state),
        };
        let ap = exec
            .approach_target(0.5, 0.5, "玻璃门", "透明玻璃门把手", Some(0.70))
            .await
            .expect("rgbd fallback approach");
        assert_eq!(ap["source"], "rgbd_depth");
        assert_eq!(ap["arrived"], false);

        // Directed exploration auto-starts exploration and sends SET_DIRECTED_TARGET.
        let exp = exec
            .explore_toward(6.5, -2.0, 30.0, "search_relocated_piano")
            .await
            .expect("explore_toward");
        assert_eq!(exp["ok"], true);
        assert_eq!(exp["target_xy"], json!([6.5, -2.0]));

        // wait_for_navigation returns immediately once lifecycle transitions to SUCCESS.
        let st_bg = Arc::clone(&state);
        tokio::spawn(async move {
            tokio::time::sleep(Duration::from_millis(60)).await;
            let mut tel = st_bg.telemetry.write();
            tel.nav.lifecycle_state = enums::NavigationLifecycle::SUCCESS;
            tel.nav.physical_settled = true;
        });
        let waited = exec
            .wait_for_navigation("", 2.0)
            .await
            .expect("wait_for_navigation");
        assert_eq!(waited["arrived"], true);
        assert_eq!(waited["nav_state"], "SUCCESS");

        // Real-navd race: NavigationGoalStatus::REACHED arrives while NavigationState resets to IDLE.
        let nav_tid = ap["nav"]["task_id"].as_str().unwrap().to_owned();
        {
            let mut tel = state.telemetry.write();
            tel.nav.lifecycle_state = enums::NavigationLifecycle::IDLE;
            tel.nav.active_task_id.clear();
        }
        state.sync_nav_task_from_goal_status(
            &nav_tid,
            "",
            enums::NavigationGoalState::REACHED,
            "goal_reached",
        );
        let waited_goal = exec
            .wait_for_navigation(&nav_tid, 1.0)
            .await
            .expect("wait_for_navigation goal_status");
        assert_eq!(waited_goal["arrived"], true);
        assert_eq!(waited_goal["nav_state"], "SUCCESS");
        assert_eq!(waited_goal["task_id"], nav_tid);

        let _ = std::fs::remove_dir_all(&tmp);
    }
}
