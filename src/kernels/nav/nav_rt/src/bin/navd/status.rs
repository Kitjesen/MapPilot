//! Navigation state/status serialization, async status file writer, and loop health metrics.

use super::*;

impl NavdRuntime {
    pub(super) fn build_nav_state(&mut self) -> msg::NavigationState {
        self.meta.state_seq += 1;
        let (task_id, req_id, goal_epoch) = self.active_goal.as_ref().map_or_else(
            || (String::new(), String::new(), 0),
            |g| (g.task_id.clone(), g.request_id.clone(), g.goal_epoch),
        );
        msg::NavigationState {
            header: now_header(&self.map_frame), boot_id: self.boot_id.clone(),
            state_sequence: self.meta.state_seq, control_mode: self.control_mode,
            teleop_local_planner: self.cfg.teleop_local_planner, lifecycle_state: self.lifecycle_state,
            active_task_id: task_id, active_request_id: req_id, goal_epoch,
            map_id: self.map_id.clone(), map_content_epoch: self.map_content_epoch,
            planning_state: self.planning_state, execution_state: self.execution_state,
            recovery_state: self.recovery_state, progress: self.meta.progress,
            authority: self.meta.authority_label.clone(), hold_reason: self.hold_reason.clone(),
            failure_code: self.meta.failure_code.clone(), physical_settled: self.meta.last_physical_settled,
        }
    }

    pub(super) fn write_status_file(&self, path: &Path) {
        persist_status_json(path, &self.build_status_json());
    }

    pub(super) fn build_status_json(&self) -> Value {
        let now_s = now_seconds();
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        let (gate_ready, gate_reason, require_loc_health) = self.evaluate_gate(mono_s);
        let zero_output = self.is_zero_output();
        let (stop_state, stop_reason, driver_zero_confirmed) = self.stop_evidence.evaluate(
            zero_output, self.cfg.publish_cmd_vel, mono_s, self.cfg.driver_control_max_age_s,
        );
        let (physical_settled, physical_settled_reason, settled_duration_s) =
            self.stop_evidence.physical_settled(
                zero_output, self.cfg.publish_cmd_vel, mono_s,
                self.cfg.driver_control_max_age_s, self.cfg.odom_max_age_s,
            );
        let driver_fresh = self.stop_evidence.driver_fresh(mono_s, self.cfg.driver_control_max_age_s);
        let goal_reached = self.execution_state == enums::NavigationExecutionState::REACHED
            || self.lifecycle_state == enums::NavigationLifecycle::SUCCESS;
        let (guide_attempts, teleop_searches) = self.teleop_avoid.search_counts();
        let mut counters = serde_json::to_value(&self.counters).unwrap_or_else(|_| json!({}));
        if let Some(obj) = counters.as_object_mut() {
            obj.insert("teleop_guide_attempts".into(), json!(guide_attempts));
            obj.insert("teleop_escape_searches".into(), json!(teleop_searches));
            obj.insert("autonomy_escape_searches".into(), json!(self.mppi_local.escape_searches().saturating_sub(teleop_searches)));
        }
        let cloud_fresh = self.scene.cloud_fresh(mono_s, self.cfg.cloud_max_age_s);
        let debug_pts = self.scene.debug_obstacle_points();
        let depth_stats = self.scene.depth_stats();
        let tel = self.scene.telemetry();
        let (glass_spec, glass_cam, glass_depth) = tel.glass_sources;
        let local_path_points = self.meta.last_local_path.len();
        let twist_json = |t: LtNavTwist| json!({ "vx": t.vx, "vy": t.vy, "wz": t.wz });
        let final_cmd_json = twist_json(self.last_final_cmd);
        let overruns_slice: Vec<f64> = self.meta.loop_overrun_history.iter().copied().collect();
        let utils_slice: Vec<f64> = self.meta.loop_util_history.iter().copied().collect();
        let periods_slice: Vec<f64> = self.meta.loop_period_history.iter().copied().collect();
        let (loop_healthy, loop_reason, overrun_count, max_overrun_ms, miss_ratio, p95_util) =
            evaluate_control_loop_health(
                &overruns_slice, &utils_slice,
                self.cfg.control_loop_deadline_miss_ratio_limit, self.cfg.control_loop_p95_utilization_limit,
            );
        let (actual_period_ms, p95_period_ms, max_period_ms) = summarize_loop_periods(&periods_slice);
        let operator_takeover_latched = self.control_mode == enums::NavigationControlMode::AUTONOMY && self.operator.has_authority;
        let active_cmd_source = if self.estop {
            "estop"
        } else if self.geofence.corrupt_on_load() {
            "geofence_corrupt"
        } else if self.geofence.map_no_go_corrupt() {
            "map_no_go_corrupt"
        } else if self.operator.has_authority {
            if self.operator.holding { "manual_hold" } else { "teleop" }
        } else if self.control_mode == enums::NavigationControlMode::AUTONOMY && self.active_goal.is_some() {
            "autonomy"
        } else {
            "none"
        };
        let mode_str = control_mode_name(self.control_mode);
        json!({
            "schema_version": "lingtu.nav.endpoint.status.v1",
            "endpoint": "navd",
            "runtime": "rust",
            "rss_bytes": lingtu_zenoh_bus::process_rss_bytes(),
            "native_product": { "product": self.cfg.product, "product_session_id": self.cfg.product_session_id },
            "input_gate": {
                "ready": gate_ready, "reason": gate_reason, "require_odom": true,
                "require_cloud": self.cfg.check_obstacle && self.control_mode != enums::NavigationControlMode::TELEOP,
                "cloud_fresh": cloud_fresh, "require_localization_health": require_loc_health,
                "map_odom_tf_fresh": self.map_tf_fresh(mono_s),
            },
            "localization_health": {
                "seen": self.loc_gate.seen,
                "fresh": self.loc_gate.health_fresh(mono_s, self.cfg.localization_health_max_age_s),
                "state": self.loc_gate.state, "reason": self.loc_gate.reason,
                "mode": self.loc_gate.mode, "map_loaded": self.loc_gate.map_loaded,
                "source_epoch": self.loc_gate.source_epoch,
                "map_frame_jump_sequence": self.loc_gate.jump_seq,
                "quality": self.loc_gate.quality,
                "pose_uncertainty_m": self.loc_gate.pose_uncertainty_m(mono_s),
            },
            "ready": gate_ready,
            "navigation_ready": gate_ready && !self.estop && !self.geofence.corrupt_on_load() && !self.geofence.map_no_go_corrupt() && !operator_takeover_latched,
            "geofence_corrupt": self.geofence.corrupt_on_load(),
            "map_no_go_corrupt": self.geofence.map_no_go_corrupt(),
            "stamp_s": now_s,
            "boottime_ns": now_boottime_ns(),
            "domain_id": self.cfg.domain_id,
            "boot_id": self.boot_id,
            "host_boot_id": self.host_boot_id,
            "control_mode": mode_str,
            "active_cmd_source": active_cmd_source,
            "control_authority": {
                "owner": "native_endpoint", "active_source_id": self.operator.active_source_id,
                "estop_latched": self.estop, "operator_takeover_latched": operator_takeover_latched,
                "resume_required": operator_takeover_latched, "hold_reason": self.hold_reason,
            },
            "operator_motion": {
                "schema_version": 1, "interface_enabled": true, "authority_owner": "native_endpoint",
                "control_mode": mode_str, "allow_teleop_takeover": self.cfg.allow_teleop_takeover,
                "control_ack_scope": "claim_hold_release", "sample_evidence": "status_sequences",
            },
            "publish_cmd_vel": self.cfg.publish_cmd_vel,
            "teleop_local_planner": self.cfg.teleop_local_planner,
            "check_obstacle": self.cfg.check_obstacle,
            "use_traversability_cost": false,
            "global_planner": "octoplanner3d",
            "planner_map": self.map_path,
            "local_planner": "scan",
            "local_controller": "mppi_3d",
            "glass": {
                "segments": tel.glass_segments, "obs_rx": self.counters.glass_obs_rx,
                "depth_enabled": self.cfg.glass_depth_enabled, "spec_intensity_min": self.cfg.glass_spec_intensity_min,
                "map_walls": self.terrain.map_glass_walls, "map_doors": tel.glass_map_doors.0,
                "open_doors": tel.glass_map_doors.1, "nearest_door_m": tel.nearest_glass_door_m,
                "sources": { "specular": glass_spec, "camera": glass_cam, "depth": glass_depth },
            },
            "estop": self.estop,
            "zero_output": zero_output,
            "driver_zero_output": driver_zero_confirmed,
            "authority": self.meta.authority_label,
            "hold_reason": self.hold_reason,
            "recovery_state": self.recovery_state,
            "map_id": self.map_id,
            "map_path": self.map_path,
            "has_pose": self.pose.is_some(),
            "has_odom": self.pose.is_some(),
            "local_map": {
                "enabled": self.cfg.local_map_debug_points > 0, "frame_id": self.map_frame,
                "occupied_cells": self.scene.occupied_cells(), "obstacle_points_fresh": cloud_fresh,
                "obstacle_points_total": self.scene.occupied_cells(),
                "obstacle_points_returned": debug_pts.len(), "obstacle_points": debug_pts,
                "collision": { "live": cloud_fresh, "complete": cloud_fresh, "generation": self.scene.generation() },
            },
            "local_map_occupied_cells": self.scene.occupied_cells(),
            "dynamic_clusters": tel.dynamic_cluster_count,
            "predicted_volumes": self.scene.predicted_volume_count(),
            "depth_supplement": {
                "enabled": self.cfg.depth_supplement.enabled, "source": depth_stats.source,
                "frames_rx": self.counters.depth_rx.max(depth_stats.frames_rx),
                "frames_applied": depth_stats.frames_applied, "active_voxels": depth_stats.active_voxels,
                "confirmed_voxels": depth_stats.confirmed_voxels,
                "last_age_s": depth_stats.last_mono_s.map(|t| (mono_s - t).max(0.0)),
            },
            "local_path_role": "dds_telemetry_and_preview",
            "path_follower_role": "embedded_before_cmd_vel_gate",
            "planning_frame_id": self.map_frame,
            "global_path_points": self.route.waypoints.len(),
            "local_path_points": local_path_points,
            "global_path": self.route.waypoints,
            "local_path": self.meta.last_local_path,
            "command_boundary": {
                "transport": "typed_dds_request_ack", "received": self.counters.nav_cmd_rx,
                "ack_sent": self.counters.command_acks, "last_accepted": self.last_command_accepted,
            },
            "last_plan": { "accepted": self.meta.last_plan_accepted },
            "last_local": {
                "path_found": local_path_points >= 2, "local_path_points": local_path_points,
                "goal_reached": goal_reached, "near_field_stop": self.meta.last_near_field_stop,
                "prediction_count": self.scene.predicted_volume_count(), "reason": self.meta.last_local_reason,
                "tracking": { "active": self.active_goal.is_some() || self.meta.teleop_detour_path_active },
                "cmd_vel": final_cmd_json, "path_follower_cmd_vel": twist_json(self.meta.last_raw_cmd),
                "final_safety": { "stopped": self.last_safety_stopped, "reason": self.meta.last_safety_reason, "traversability_cost": -1.0 },
            },
            "motion_stop_evidence": {
                "request_id": self.stop_evidence.request_id, "state": stop_state, "reason": stop_reason,
                "output_sequence": self.output_seq, "driver_seen": self.stop_evidence.driver_seen,
                "driver_fresh": driver_fresh, "driver_zero_output": self.stop_evidence.driver_zero_output,
                "driver_accepted_sequence": self.stop_evidence.driver_accepted_seq,
                "physical_settled": physical_settled, "physical_settled_reason": physical_settled_reason,
                "settled_duration_s": settled_duration_s,
                "measured_linear_speed_mps": self.stop_evidence.measured_linear_mps,
                "measured_angular_speed_rad_s": self.stop_evidence.measured_angular_rad_s,
                "linear_speed_threshold_mps": lingtu_nav_rt::navd::SETTLED_LINEAR_SPEED_MPS,
                "angular_speed_threshold_radps": lingtu_nav_rt::navd::SETTLED_ANGULAR_SPEED_RAD_S,
            },
            "control_loop_health": {
                "ready": true, "healthy": loop_healthy, "reason": loop_reason,
                "period_ms": 1000.0 / self.cfg.tick_hz.max(1.0),
                "actual_period_ms": actual_period_ms, "p95_period_ms": p95_period_ms, "max_period_ms": max_period_ms,
                "deadline_miss_ratio": miss_ratio, "p95_utilization": p95_util,
                "deadline_miss_ratio_limit": self.cfg.control_loop_deadline_miss_ratio_limit,
                "p95_utilization_limit": self.cfg.control_loop_p95_utilization_limit,
                "overrun_count": overrun_count, "max_overrun_ms": max_overrun_ms,
                "total_samples": self.counters.ticks,
                "history": { "first_sequence": self.meta.loop_history_first_seq, "overruns_ms": overruns_slice, "overruns": [] },
            },
            "geofence_revision": self.geofence.revision(),
            "final_cmd_vel": final_cmd_json,
            "counters": counters,
            "terrain_semantics_static_cells": self.terrain.combined.static_len(),
            "terrain_semantics_live_cells": self.terrain.combined.live_len(),
            "waypoint_mission": self.waypoint_mission.as_ref().map_or(Value::Null, |m| m.summary_json(self.pose.map(|(p, _)| p), mono_s)),
        })
    }
}

#[derive(Default, serde::Serialize)]
pub(super) struct Counters {
    pub(super) ticks: u64,
    #[serde(rename = "odom")]
    pub(super) odom_rx: u64,
    pub(super) cloud_rx: u64,
    pub(super) depth_rx: u64,
    pub(super) glass_obs_rx: u64,
    pub(super) nav_cmd_rx: u64,
    pub(super) command_acks: u64,
    pub(super) op_ctrl_rx: u64,
    pub(super) op_sample_rx: u64,
    pub(super) geofence_rx: u64,
    pub(super) segment_rx: u64,
    #[serde(rename = "cmd_vel_published")]
    pub(super) cmd_vel_tx: u64,
    pub(super) plans_started: u64,
    pub(super) plans_succeeded: u64,
    pub(super) plans_failed: u64,
    pub(super) goals_reached: u64,
    pub(super) safety_brakes: u64,
    pub(super) safety_brake_events: u64,
    pub(super) teleop_hold_ticks: u64,
    pub(super) teleop_guide_updates: u64,
    pub(super) teleop_steer_picks: u64,
    pub(super) teleop_escape_picks: u64,
    pub(super) recoveries: u64,
    pub(super) local_detours: u64,
    pub(super) replans: u64,
    pub(super) splines_planned: u64,
    pub(super) mppi_steps: u64,
}

impl Counters {
    pub(super) fn note_detour(&mut self, assist: &TeleopAvoidOutcome) {
        self.local_detours += 1;
        if assist.using_spline { self.teleop_guide_updates += 1; }
        else if assist.margin_escaping { self.teleop_escape_picks += 1; }
        else { self.teleop_steer_picks += 1; }
    }
}

pub(super) fn persist_status_json(path: &Path, body: &Value) {
    if let Some(parent) = path.parent() { let _ = fs::create_dir_all(parent); }
    let tmp = path.with_extension("json.tmp");
    if fs::write(&tmp, format!("{body}\n")).is_ok() {
        for attempt in 0..4 {
            if fs::rename(&tmp, path).is_ok() { break; }
            if attempt < 3 { thread::sleep(Duration::from_millis(1)); }
        }
    }
}

pub(super) struct StatusFileWriter {
    state: Arc<(Mutex<(Option<Value>, bool)>, Condvar)>,
    handle: Option<thread::JoinHandle<()>>,
}

impl StatusFileWriter {
    pub(super) fn spawn(path: PathBuf) -> Self {
        let state = Arc::new((Mutex::new((None::<Value>, false)), Condvar::new()));
        let bg = Arc::clone(&state);
        let handle = thread::Builder::new()
            .name("navd-status-io".to_owned())
            .spawn(move || loop {
                let (next, stop) = {
                    let (lock, cv) = &*bg;
                    let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
                    while guard.0.is_none() && !guard.1 {
                        guard = cv.wait(guard).unwrap_or_else(|e| e.into_inner());
                    }
                    (guard.0.take(), guard.1)
                };
                if let Some(body) = next { persist_status_json(&path, &body); }
                if stop { break; }
            })
            .ok();
        Self { state, handle }
    }

    pub(super) fn publish(&self, body: Value) {
        let (lock, cv) = &*self.state;
        if let Ok(mut guard) = lock.lock() {
            guard.0 = Some(body);
            cv.notify_one();
        }
    }
}

impl Drop for StatusFileWriter {
    fn drop(&mut self) {
        let (lock, cv) = &*self.state;
        if let Ok(mut guard) = lock.lock() {
            guard.1 = true;
            cv.notify_one();
        }
        if let Some(handle) = self.handle.take() { let _ = handle.join(); }
    }
}

fn percentile_95(vals: &[f64]) -> f64 {
    if vals.is_empty() { return 0.0; }
    let mut sorted = vals.to_vec();
    sorted.sort_by(f64::total_cmp);
    sorted[((sorted.len() - 1) * 95) / 100]
}

pub(super) fn evaluate_control_loop_health(
    overruns: &[f64],
    utils: &[f64],
    miss_ratio_limit: f64,
    p95_util_limit: f64,
) -> (bool, &'static str, usize, f64, f64, f64) {
    let overrun_count = overruns.iter().filter(|&&v| v > 0.0).count();
    let max_overrun_ms = overruns.iter().copied().fold(0.0_f64, f64::max);
    let miss_ratio = if overruns.is_empty() { 0.0 } else { overrun_count as f64 / overruns.len() as f64 };
    let p95_util = percentile_95(utils);
    let (healthy, reason) = if overruns.len() < 32 {
        (true, "healthy")
    } else if miss_ratio > miss_ratio_limit {
        (false, "deadline_miss_ratio_high")
    } else if p95_util > p95_util_limit {
        (false, "p95_utilization_high")
    } else {
        (true, "healthy")
    };
    (healthy, reason, overrun_count, max_overrun_ms, miss_ratio, p95_util)
}

pub(super) fn summarize_loop_periods(periods: &[f64]) -> (f64, f64, f64) {
    periods.last().map_or((0.0, 0.0, 0.0), |&last_ms| {
        (last_ms, percentile_95(periods), periods.iter().copied().fold(0.0_f64, f64::max))
    })
}

pub(super) fn sample_camera_body_pose(rt: &NavdRuntime, stamp_s: f64, now_s: f64, mono_s: f64) -> Option<RigidTransform> {
    const MAX_CAM_AGE_S: f64 = 0.60;
    if !(stamp_s.is_finite() && stamp_s > 0.0) {
        return rt.pose_tf;
    }
    rt.pose_buf
        .sample(stamp_s, MAX_CAM_AGE_S)
        .map(|(t, _)| t)
        .or_else(|| {
            if (now_s - stamp_s).abs() > MAX_CAM_AGE_S { return None; }
            let frame_age_s = (now_s - stamp_s).clamp(0.0, MAX_CAM_AGE_S);
            let odom_age_s = if rt.last_odom_mono_s >= 0.0 { (mono_s - rt.last_odom_mono_s).clamp(0.0, MAX_CAM_AGE_S) } else { 0.0 };
            rt.pose_buf.latest_stamp()
                .and_then(|latest_s| rt.pose_buf.sample(latest_s + odom_age_s - frame_age_s, MAX_CAM_AGE_S).map(|(t, _)| t))
        })
        .or_else(|| rt.pose_tf.filter(|tf| tf.stamp_s <= 0.0 || (stamp_s - tf.stamp_s).abs() <= MAX_CAM_AGE_S))
}

pub(super) fn sample_straight_line(start: [f64; 3], goal: [f64; 3], step_m: f64) -> Vec<[f64; 3]> {
    let (dx, dy, dz) = (goal[0] - start[0], goal[1] - start[1], goal[2] - start[2]);
    let n = (((dx * dx + dy * dy + dz * dz).sqrt() / step_m).ceil() as usize).clamp(1, 512);
    (0..=n).map(|i| { let t = i as f64 / n as f64; [start[0] + t * dx, start[1] + t * dy, start[2] + t * dz] }).collect()
}
