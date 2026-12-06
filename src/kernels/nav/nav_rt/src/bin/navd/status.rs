//! `NavigationState` builder and atomic `navd.status.json` persistence.

use super::*;

impl NavdRuntime {
    pub(super) fn build_nav_state(&mut self) -> msg::NavigationState {
        self.state_seq += 1;
        let (task_id, req_id, goal_epoch) = match self.active_goal.as_ref() {
            Some(g) => (g.task_id.clone(), g.request_id.clone(), g.goal_epoch),
            None => (String::new(), String::new(), 0),
        };
        msg::NavigationState {
            header: now_header(&self.map_frame),
            boot_id: self.boot_id.clone(),
            state_sequence: self.state_seq,
            control_mode: self.control_mode,
            teleop_local_planner: self.cfg.teleop_local_planner,
            lifecycle_state: self.lifecycle_state,
            active_task_id: task_id,
            active_request_id: req_id,
            goal_epoch,
            map_id: self.map_id.clone(),
            map_content_epoch: self.map_content_epoch,
            planning_state: self.planning_state,
            execution_state: self.execution_state,
            recovery_state: self.recovery_state,
            progress: self.progress,
            authority: self.authority_label.clone(),
            hold_reason: self.hold_reason.clone(),
            failure_code: self.failure_code.clone(),
        }
    }

    pub(super) fn write_status_file(&self, path: &Path) {
        if let Some(parent) = path.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let now_s = now_seconds();
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        let (gate_ready, gate_reason, require_loc_health) = self.evaluate_gate(mono_s);
        let zero_output = linear_speed(self.last_final_cmd) < 1e-4
            && self.last_final_cmd.wz.abs() < 1e-4;
        let (stop_state, stop_reason, driver_zero_confirmed) = self.stop_evidence.evaluate(
            zero_output,
            self.cfg.publish_cmd_vel,
            mono_s,
            self.cfg.driver_control_max_age_s,
        );
        let driver_fresh = self
            .stop_evidence
            .driver_fresh(mono_s, self.cfg.driver_control_max_age_s);
        let goal_reached = self.execution_state == enums::NavigationExecutionState::REACHED
            || self.lifecycle_state == enums::NavigationLifecycle::SUCCESS;
        let counters = json!({
            "ticks": self.counters.ticks,
            "odom": self.counters.odom_rx,
            "odom_rx": self.counters.odom_rx,
            "cloud_rx": self.counters.cloud_rx,
            "depth_rx": self.counters.depth_rx,
            "nav_cmd_rx": self.counters.nav_cmd_rx,
            "command_acks": self.counters.command_acks,
            "op_ctrl_rx": self.counters.op_ctrl_rx,
            "op_sample_rx": self.counters.op_sample_rx,
            "geofence_rx": self.counters.geofence_rx,
            "segment_rx": self.counters.segment_rx,
            "cmd_vel_tx": self.counters.cmd_vel_tx,
            "cmd_vel_published": self.counters.cmd_vel_tx,
            "plans_started": self.counters.plans_started,
            "plans_succeeded": self.counters.plans_succeeded,
            "plans_failed": self.counters.plans_failed,
            "goals_reached": self.counters.goals_reached,
            "safety_brakes": self.counters.safety_brakes,
            "recoveries": self.counters.recoveries,
            "local_detours": self.counters.local_detours,
            "replans": self.counters.replans,
            "splines_planned": self.counters.splines_planned,
            "mppi_steps": self.counters.mppi_steps,
        });
        let cloud_fresh = self.scene.cloud_fresh(mono_s, self.cfg.cloud_max_age_s);
        let debug_pts = self.scene.debug_obstacle_points();
        let depth_stats = self.scene.depth_stats();
        let local_map_info = json!({
            "enabled": self.cfg.local_map_debug_points > 0,
            "frame_id": self.map_frame,
            "occupied_cells": self.scene.occupied_cells(),
            "obstacle_points_fresh": cloud_fresh,
            "obstacle_points_total": self.scene.occupied_cells(),
            "obstacle_points_returned": debug_pts.len(),
            "obstacle_points": debug_pts,
            "collision": {
                "live": cloud_fresh,
                "complete": cloud_fresh,
                "generation": self.scene.generation(),
            },
        });
        let command_boundary = json!({
            "transport": "typed_dds_request_ack",
            "received": self.counters.nav_cmd_rx,
            "ack_sent": self.counters.command_acks,
            "last_accepted": self.last_command_accepted,
        });
        let last_local = json!({
            "path_found": self.last_local_path_points >= 2 || self.scan_local.has_trajectory(),
            "local_path_points": self.last_local_path_points,
            "goal_reached": goal_reached,
            "near_field_stop": self.last_near_field_stop,
            "prediction_count": self.scene.predicted_volume_count(),
            "reason": self.last_local_reason,
            "cmd_vel": {
                "vx": self.last_final_cmd.vx,
                "vy": self.last_final_cmd.vy,
                "wz": self.last_final_cmd.wz,
            },
            "path_follower_cmd_vel": {
                "vx": self.last_raw_cmd.vx,
                "vy": self.last_raw_cmd.vy,
                "wz": self.last_raw_cmd.wz,
            },
            "final_safety": {
                "stopped": self.last_safety_stopped,
                "reason": self.last_safety_reason,
                "traversability_cost": -1.0,
            },
        });
        let overruns_slice: Vec<f64> = self.loop_overrun_history.iter().copied().collect();
        let utils_slice: Vec<f64> = self.loop_util_history.iter().copied().collect();
        let periods_slice: Vec<f64> = self.loop_period_history.iter().copied().collect();
        let (loop_healthy, loop_reason, overrun_count, max_overrun_ms, miss_ratio, p95_util) =
            evaluate_control_loop_health(
                &overruns_slice,
                &utils_slice,
                self.cfg.control_loop_deadline_miss_ratio_limit,
                self.cfg.control_loop_p95_utilization_limit,
            );
        let (actual_period_ms, p95_period_ms, max_period_ms) =
            summarize_loop_periods(&periods_slice);
        let period_ms = 1000.0 / self.cfg.tick_hz.max(1.0);
        let control_loop_health = json!({
            "ready": true,
            "healthy": loop_healthy,
            "reason": loop_reason,
            "period_ms": period_ms,
            "actual_period_ms": actual_period_ms,
            "p95_period_ms": p95_period_ms,
            "max_period_ms": max_period_ms,
            "deadline_miss_ratio": miss_ratio,
            "p95_utilization": p95_util,
            "deadline_miss_ratio_limit": self.cfg.control_loop_deadline_miss_ratio_limit,
            "p95_utilization_limit": self.cfg.control_loop_p95_utilization_limit,
            "overrun_count": overrun_count,
            "max_overrun_ms": max_overrun_ms,
            "total_samples": self.counters.ticks,
            "history": {
                "first_sequence": self.loop_history_first_seq,
                "overruns_ms": overruns_slice,
                "overruns": [],
            },
        });
        let motion_stop_evidence = json!({
            "request_id": self.stop_evidence.request_id,
            "state": stop_state,
            "reason": stop_reason,
            "output_sequence": self.output_seq,
            "driver_seen": self.stop_evidence.driver_seen,
            "driver_fresh": driver_fresh,
            "driver_zero_output": self.stop_evidence.driver_zero_output,
            "driver_accepted_sequence": self.stop_evidence.driver_accepted_seq,
        });
        let operator_takeover_latched = self.control_mode == enums::NavigationControlMode::AUTONOMY
            && self.operator.has_authority;
        let resume_required = operator_takeover_latched;
        let active_cmd_source = if self.estop {
            "estop"
        } else if self.operator.has_authority {
            if self.operator.holding {
                "manual_hold"
            } else {
                "teleop"
            }
        } else if self.control_mode == enums::NavigationControlMode::AUTONOMY
            && (self.active_goal.is_some() || self.active_segment.is_some())
        {
            "autonomy"
        } else {
            "none"
        };
        let control_authority = json!({
            "owner": "native_endpoint",
            "active_source_id": self.operator.active_source_id,
            "estop_latched": self.estop,
            "operator_takeover_latched": operator_takeover_latched,
            "resume_required": resume_required,
            "hold_reason": self.hold_reason,
        });
        let operator_motion = json!({
            "schema_version": 1,
            "interface_enabled": true,
            "authority_owner": "native_endpoint",
            "control_mode": control_mode_name(self.control_mode),
            "allow_teleop_takeover": self.cfg.allow_teleop_takeover,
            "control_ack_scope": "claim_hold_release",
            "sample_evidence": "status_sequences",
        });
        let body = json!({
            "schema_version": "lingtu.nav.endpoint.status.v1",
            "endpoint": "navd",
            "runtime": "rust",
            "native_product": {
                "product": self.cfg.product,
                "product_session_id": self.cfg.product_session_id,
            },
            "input_gate": {
                "ready": gate_ready,
                "reason": gate_reason,
                "require_odom": true,
                "require_cloud": self.cfg.check_obstacle
                    && self.control_mode != enums::NavigationControlMode::TELEOP,
                "cloud_fresh": cloud_fresh,
                "require_localization_health": require_loc_health,
                "map_odom_tf_fresh": self.map_tf_fresh(mono_s),
            },
            "localization_health": {
                "seen": self.loc_gate.seen,
                "fresh": self.loc_gate.health_fresh(mono_s, self.cfg.localization_health_max_age_s),
                "state": self.loc_gate.state,
                "reason": self.loc_gate.reason,
                "mode": self.loc_gate.mode,
                "map_loaded": self.loc_gate.map_loaded,
                "source_epoch": self.loc_gate.source_epoch,
                "map_frame_jump_sequence": self.loc_gate.jump_seq,
                "quality": self.loc_gate.quality,
            },
            "ready": gate_ready,
            "navigation_ready": gate_ready && !self.estop && !resume_required,
            "stamp_s": now_s,
            "domain_id": self.cfg.domain_id,
            "boot_id": self.boot_id,
            "host_boot_id": self.host_boot_id,
            "control_mode": control_mode_name(self.control_mode),
            "active_cmd_source": active_cmd_source,
            "control_authority": control_authority,
            "operator_motion": operator_motion,
            "publish_cmd_vel": self.cfg.publish_cmd_vel,
            "teleop_local_planner": self.cfg.teleop_local_planner,
            "check_obstacle": self.cfg.check_obstacle,
            "use_traversability_cost": false,
            "global_planner": "octoplanner3d",
            "planner_map": self.map_path,
            "local_planner": "scan",
            "local_controller": if self.cfg.mppi_local_enabled && self.cfg.scan_local_enabled {
                "mppi_3d"
            } else {
                "scan"
            },
            "mppi_local_enabled": self.cfg.mppi_local_enabled,
            "estop": self.estop,
            "zero_output": zero_output,
            "driver_zero_output": driver_zero_confirmed,
            "authority": self.authority_label,
            "hold_reason": self.hold_reason,
            "recovery_state": self.recovery_state,
            "map_id": self.map_id,
            "map_path": self.map_path,
            "has_pose": self.pose.is_some(),
            "has_odom": self.pose.is_some(),
            "local_map": local_map_info,
            "local_map_occupied_cells": self.scene.occupied_cells(),
            "local_map_generation": self.scene.generation(),
            "dynamic_clusters": self.scene.dynamic_cluster_count(),
            "predicted_volumes": self.scene.predicted_volume_count(),
            "depth_supplement": {
                "enabled": self.cfg.depth_supplement.enabled,
                "source": depth_stats.source,
                "frames_rx": self.counters.depth_rx.max(depth_stats.frames_rx),
                "frames_applied": depth_stats.frames_applied,
                "active_voxels": depth_stats.active_voxels,
                "confirmed_voxels": depth_stats.confirmed_voxels,
                "last_age_s": depth_stats.last_mono_s.map(|t| (mono_s - t).max(0.0)),
                "ground_samples": depth_stats.ground_samples,
                "ground_delta_z_m": depth_stats.ground_delta_z_m,
                "ground_pitch_err_deg": depth_stats.ground_pitch_err_deg,
            },
            "scan_spline_active": self.scan_local.has_trajectory(),
            "local_path_role": "dds_telemetry_and_preview",
            "path_follower_role": "embedded_before_cmd_vel_gate",
            "global_path_points": self.last_global_path_points,
            "local_path_points": self.last_local_path_points,
            "global_path": self.last_global_path,
            "local_path": self.last_local_path,
            "command_boundary": command_boundary,
            "last_plan": { "accepted": self.last_plan_accepted },
            "last_local": last_local,
            "motion_stop_evidence": motion_stop_evidence,
            "control_loop_health": control_loop_health,
            "geofence_revision": self.geofence.revision(),
            "final_cmd_vel": {
                "vx": self.last_final_cmd.vx,
                "vy": self.last_final_cmd.vy,
                "wz": self.last_final_cmd.wz,
            },
            "counters": counters,
        });
        let tmp = path.with_extension("json.tmp");
        if fs::write(&tmp, format!("{body}\n")).is_ok() {
            for attempt in 0..4 {
                if fs::rename(&tmp, path).is_ok() {
                    break;
                }
                if attempt < 3 {
                    thread::sleep(Duration::from_millis(1));
                }
            }
        }
    }
}
