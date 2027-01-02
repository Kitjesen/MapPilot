use super::*;
use lingtu_nav_mission::MissionAction;

impl NavdRuntime {
    pub(super) fn has_configured_static_map(&self) -> bool { !self.map_path.trim().is_empty() }
    pub(super) fn has_valid_static_map(&self) -> bool {
        self.has_configured_static_map() && Path::new(&self.map_path).is_file()
    }
    pub(super) fn is_grounded_posture(&self) -> bool {
        self.driver.motors_enabled == Some(false)
            || matches!(self.driver.fsm.as_str(), "grounded" | "damping" | "sitting" | "lying")
    }
    pub(super) fn check_driver_motion_ready(&self, _mono_s: f64) -> Result<(), &'static str> {
        if !self.driver.seen { Ok(()) }
        else if self.driver.hw_estop { Err("driver_hw_estop") }
        else if self.driver.critical_fault { Err("driver_critical_fault") }
        else { Ok(()) }
    }
    pub(super) fn is_zero_output(&self) -> bool { is_zero_twist(self.last_final_cmd) }

    pub(super) fn cancel_autonomy_tasks(&mut self, reason: &str, now_s: f64, pubs: &NavdPubs) -> bool {
        let had_active = self.active_goal.is_some()
            || self.pending_goal.is_some()
            || self.meta.inspection_goal_dispatched
            || self.inspection_exec.active()
            || self.waypoint_mission.as_ref().is_some_and(|m| m.is_active());
        if !had_active {
            return false;
        }
        self.cancel_all_tasks(reason, now_s, pubs);
        self.mppi_local.reset();
        self.blockage_gate.reset();
        self.recovery.reset();
        self.smoother.reset();
        true
    }

    pub(super) fn cancel_all_tasks(&mut self, reason: &str, now_s: f64, pubs: &NavdPubs) {
        self.cancel_active_goal(reason, pubs);
        self.cancel_active_inspection(reason, now_s);
        self.cancel_active_waypoint_mission(reason);
    }

    pub(super) fn cancel_all_motion_tasks(
        &mut self,
        task_reason: &str,
        op_reason: &str,
        stop_req_id: &str,
        now_s: f64,
        pubs: &NavdPubs,
    ) {
        self.cancel_all_tasks(task_reason, now_s, pubs);
        self.operator.clear(op_reason);
        self.meta.last_teleop_cmd = LtNavTwist::default();
        self.last_final_cmd = LtNavTwist::default();
        self.teleop_avoid.reset();
        self.smoother.reset();
        self.meta.last_operator_takeover = false;
        self.stop_evidence.on_stop_requested(stop_req_id);
    }

    pub(super) fn live_obstacle_columns_for_plan(&self) -> Vec<[f64; 4]> {
        if self.is_grounded_posture() { Vec::new() } else { self.scene.live_obstacle_columns() }
    }

    // Prune expired out-of-range blockages and in-range blockages whose full 3D twin-cylinder
    // body footprint is now clear in ScanGridView (including dynamic predictions).
    pub(super) fn prune_cleared_fsm_blockages(
        &mut self,
        mono_s: f64,
        clear_cols: Option<&[lingtu_toponav::session::ObservedClearColumn]>,
        allow_footprint_only: bool,
    ) {
        const BLOCKAGE_TTL_S: f64 = 120.0;
        let _ = self.nav_fsm.prune_expired_blockages(mono_s, BLOCKAGE_TTL_S);
        if !self.nav_fsm.has_blockages() || self.scene.cloud_count() == 0 || self.is_grounded_posture() {
            return;
        }
        let Some((pos, yaw)) = self.pose else { return };
        let prune_radius_m = self.cfg.live_obstacle_ray_clear_max_range_m.clamp(4.0, 10.0);
        let support_h = self.cfg.effective_support_height_m();
        let nav_fsm = &mut self.nav_fsm;
        self.scene.with_predicted_grid_view(pos, yaw, &self.geofence, true, mono_s, |view| {
            let Some(g) = view else { return };
            let _ = nav_fsm.prune_blockages(|r| {
                if (r.center_x - pos[0]).hypot(r.center_y - pos[1]) > prune_radius_m {
                    return true;
                }
                let center = [r.center_x, r.center_y, r.center_z];
                let approach_yaw = (r.center_y - pos[1]).atan2(r.center_x - pos[0]);
                let pose_ok = |check_yaw: f64| -> bool {
                    if !g.has_surface_layers() {
                        return g.pose_clear(center, check_yaw);
                    }
                    let est_pitch = g.estimate_forward_pitch(center, check_yaw, support_h);
                    match g.query_4wheel_support_pitched([center[0], center[1]], check_yaw, center[2], est_pitch) {
                        lingtu_nav_core::scan_grid::SupportQuery::Supported(sp) => {
                            g.full_body_occupancy_3d([center[0], center[1], sp.base_z], check_yaw, sp.pitch, sp.roll) == 0
                        }
                        lingtu_nav_core::scan_grid::SupportQuery::Unobserved => {
                            g.full_body_occupancy_3d(center, check_yaw, est_pitch, 0.0) == 0
                        }
                        lingtu_nav_core::scan_grid::SupportQuery::Blocked => false,
                    }
                };
                if !(pose_ok(approach_yaw) && pose_ok(yaw)) {
                    return true;
                }
                if let Some(cols) = clear_cols {
                    let tol = r.radius_xy_m + 0.25;
                    let (z_lo, z_hi) = (r.center_z - self.cfg.collision_clearance_below_m, r.center_z + self.cfg.collision_clearance_above_m);
                    return !cols.iter().any(|c| {
                        (c.x - r.center_x).hypot(c.y - r.center_y) <= tol && c.clear_min_z <= z_hi && c.clear_max_z >= z_lo
                    });
                }
                !allow_footprint_only
            });
        });
    }

    // Feed live ray-cleared 3D columns into toponav in memory so static obstacles
    // removed since mapping time stop blocking global routes without altering disk files.
    pub(super) fn submit_live_map_clear(&mut self, mono_s: f64, force: bool) {
        if !self.has_valid_static_map() || self.scene.cloud_count() == 0 || (mono_s - self.meta.last_tf_jump_mono_s) < 2.0 {
            return;
        }
        let (gate_ready, _, _) = self.evaluate_gate(mono_s);
        if !gate_ready || !self.loc_gate.allow_static_map_mutation() || self.is_grounded_posture() {
            let _ = self.scene.take_observed_clear_columns();
            return;
        }
        let mut columns = self.scene.take_observed_clear_columns();
        let support_h = self.cfg.effective_support_height_m();
        if force {
            if let Some((pos, _)) = self.pose {
                let (_, fresh) = self.scene.flush_plan_columns(self.last_sensor_origin, pos[2] - support_h, true, true);
                if !fresh.is_empty() { columns = fresh; }
                self.meta.last_topo_clear_s = mono_s;
            }
        }
        if !columns.is_empty() {
            self.prune_cleared_fsm_blockages(mono_s, Some(&columns), false);
            let id = self.map_identity();
            let _ = self.planner.submit(PlanWorkerJob::ClearObserved {
                map_id: id.map_id, content_epoch: id.content_epoch, columns,
            });
        }
        if !force && mono_s - self.meta.last_topo_clear_s >= 5.0 {
            if let Some((pos, _)) = self.pose {
                self.scene.request_clear_columns(self.last_sensor_origin, pos[2] - support_h);
                self.meta.last_topo_clear_s = mono_s;
            }
        }
    }

    pub(super) fn requires_map_tf(&self) -> bool {
        self.map_frame != "odom"
            && (self.control_mode == enums::NavigationControlMode::AUTONOMY || !self.map_path.is_empty())
    }

    pub(super) fn map_tf_fresh(&self, mono_s: f64) -> bool {
        self.map_odom_tf.is_some()
            && self.last_map_odom_at_s > 0.0
            && (mono_s - self.last_map_odom_at_s) <= self.cfg.tf_max_age_s.max(0.1)
    }

    pub(super) fn odom_fresh(&self, mono_s: f64) -> bool {
        self.pose.is_some()
            && self.last_odom_mono_s >= 0.0
            && (mono_s - self.last_odom_mono_s) <= self.cfg.odom_max_age_s
    }

    pub(super) fn evaluate_gate(&self, mono_s: f64) -> (bool, &'static str, bool) {
        let map_tf_required = self.requires_map_tf() && self.last_odom_frame_id != self.map_frame;
        let (loc_ready, loc_reason, req_health) = self.loc_gate.evaluate(
            self.control_mode, self.cfg.check_obstacle, self.has_valid_static_map(), map_tf_required,
            self.map_odom_tf.is_some(), self.map_tf_fresh(mono_s), self.odom_fresh(mono_s),
            self.meta.has_health_pub, self.cfg.require_localization_health, mono_s,
            self.cfg.localization_health_max_age_s,
        );
        if !loc_ready {
            return (false, loc_reason, req_health);
        }
        if self.cfg.check_obstacle && self.control_mode != enums::NavigationControlMode::TELEOP {
            if self.scene.cloud_count() == 0 {
                return (false, "cloud_missing", req_health);
            }
            if !self.scene.cloud_fresh(mono_s, self.cfg.cloud_max_age_s) {
                return (false, "cloud_stale", req_health);
            }
        }
        if self.control_mode == enums::NavigationControlMode::AUTONOMY {
            if let Err(driver_reason) = self.check_driver_motion_ready(mono_s) {
                return (false, driver_reason, req_health);
            }
        }
        (true, loc_reason, req_health)
    }

    // Reserved for explicit mode switches (`CONFIGURE_MODE`) and true teleport jumps (`>= 2.0 m || >= 0.50 rad`).
    pub(super) fn reset_spatial_state(&mut self, clear_map_odom: bool, pubs: Option<&NavdPubs>) {
        self.scene.clear();
        self.pose = None;
        self.pose_tf = None;
        self.meta.last_odom_body = None;
        self.pose_buf.clear();
        self.meta.pending_cloud = None;
        self.last_odom_mono_s = -1.0;
        self.meta.inspection_odom_stamp_s = 0.0;
        if clear_map_odom {
            self.map_odom_tf = None;
            self.last_map_odom_at_s = 0.0;
        }
        self.map_odom_buf.clear();
        self.soft_replan_after_align = false;
        self.route.clear();
        self.mppi_local.reset();
        self.local_esdf.invalidate();
        self.clear_global_path(pubs);
        self.meta.last_local_path.clear();
        self.meta.last_local_reason.clear();
        self.meta.last_plan_accepted = false;
        self.exec_grid = None;
        self.meta.semantic_view_frame_epoch = self.meta.semantic_view_frame_epoch.wrapping_add(1).max(1);
    }

    pub(super) fn cancel_active_inspection(&mut self, reason: &str, now_s: f64) {
        self.meta.inspection_goal_dispatched = false;
        if self.inspection_exec.active() {
            if self.inspection_exec.status().state == InspectionRunState::Pausing as i32 {
                self.inspection_exec.commit_pause(now_s);
            }
            if self.inspection_exec.status().state == InspectionRunState::Cancelling as i32
                || self.inspection_exec.request_cancel(reason.as_bytes(), b"", now_s)
            {
                self.inspection_exec.commit_cancel(now_s);
            }
        }
    }

    pub(super) fn publish_posture_req(&self, p: &PendingPosture, phase: i32, pubs: &NavdPubs) {
        let _ = pubs.posture_req.publish(&msg::MotionPostureRequest {
            header: now_header("body"),
            host_boot_id: self.host_boot_id.clone(),
            producer_boot_id: self.boot_id.clone(),
            source_boottime_ns: now_boottime_ns(),
            client_id: p.client_id.clone(),
            request_id: p.request_id.clone(),
            action: p.action,
            phase,
            profile_name: p.profile_name.clone(),
            external_session_id: p.external_session_id.clone(),
        });
    }

    pub(super) fn finish_pending_posture(
        &mut self,
        p: PendingPosture,
        accepted: bool,
        reason: String,
        pubs: &NavdPubs,
    ) {
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        self.nav_cmd_cache.insert(p.request_id.clone(), (p.action, accepted, reason.clone(), ()), mono_s);
        self.publish_nav_ack(pubs, p.task_id, p.request_id, p.action, accepted, false, reason);
    }

    pub(super) fn abort_pending_posture(&mut self, reason: &str, pubs: &NavdPubs) {
        if let Some(p) = self.pending_posture.take() {
            self.publish_posture_req(&p, 2, pubs);
            self.finish_pending_posture(p, false, reason.to_owned(), pubs);
        }
    }

    pub(super) fn handle_posture_ack(&mut self, ack: &msg::MotionPostureAck, now_s: f64, pubs: &NavdPubs) {
        if !self.pending_posture.as_ref().is_some_and(|p| {
            ack.producer_boot_id == self.boot_id
                && ack.client_id == p.client_id
                && ack.request_id == p.request_id
                && ack.action == p.action
        }) {
            return;
        }
        if !ack.final_result && ack.reason == "stop_required" {
            if let Some(req_id) = self.pending_posture.as_ref()
                .filter(|p| p.phase == PosturePhase::Prepare)
                .map(|p| p.request_id.clone())
            {
                self.cancel_all_motion_tasks("posture_stop_required", "posture_stop_required", &req_id, now_s, pubs);
                if let Some(p) = self.pending_posture.as_mut() {
                    p.phase = PosturePhase::WaitZeroStop;
                    p.zero_barrier_until = Some(Instant::now() + Duration::from_millis(50));
                    p.stop_entered_driver_count = self.stop_evidence.driver_sample_count;
                }
            }
            return;
        }
        if ack.final_result {
            if let Some(p) = self.pending_posture.take() {
                let reason = if ack.reason.is_empty() {
                    if ack.accepted { "accepted" } else { "rejected" }.to_owned()
                } else {
                    ack.reason.clone()
                };
                self.finish_pending_posture(p, ack.accepted, reason, pubs);
            }
        }
    }

    pub(super) fn tick_posture(&mut self, mono_s: f64, pubs: &NavdPubs) {
        let now = Instant::now();
        if self.pending_posture.as_ref().is_some_and(|p| now.duration_since(p.started_at) >= Duration::from_secs(8)) {
            self.abort_pending_posture("driver_posture_timeout", pubs);
            return;
        }
        let (_, _, posture_stop_ready) = self.stop_evidence.evaluate(
            self.is_zero_output(), self.cfg.publish_cmd_vel, mono_s, self.cfg.driver_control_max_age_s,
        );
        let stop_req_matches = self.pending_posture.as_ref().is_some_and(|p| {
            self.stop_evidence.request_id == p.request_id
                || (self.stop_evidence.zero_cmd_published
                    && self.stop_evidence.driver_sample_count > p.stop_entered_driver_count)
        });
        let send_phase = self.pending_posture.as_mut().and_then(|p| match p.phase {
            PosturePhase::Prepare | PosturePhase::Commit => (p.last_pub_at.elapsed() >= Duration::from_millis(150)).then(|| {
                p.last_pub_at = now;
                i32::from(p.phase == PosturePhase::Commit)
            }),
            PosturePhase::WaitZeroStop => (p.zero_barrier_until.is_none_or(|dl| now >= dl)
                && posture_stop_ready && stop_req_matches)
                .then(|| {
                    p.phase = PosturePhase::Commit;
                    p.last_pub_at = now;
                    1
                }),
        });
        if let (Some(phase), Some(p)) = (send_phase, self.pending_posture.as_ref()) {
            self.publish_posture_req(p, phase, pubs);
        }
    }

    pub(super) fn fsm_map_identity(&self) -> FsmMapIdentity {
        let m = self.map_identity();
        FsmMapIdentity { map_id: m.map_id, content_epoch: m.content_epoch, frame_id: m.frame_id }
    }

    pub(super) fn fsm_goal_for(&self, g: &ActiveGoal) -> FsmGoal {
        FsmGoal {
            task_id: g.task_id.clone(), request_id: g.task_id.clone(),
            active_goal_epoch: g.goal_epoch, map_identity: self.fsm_map_identity(),
        }
    }

    pub(super) fn fsm_trigger_id_for(&self, g: &ActiveGoal) -> GoalReplanIdentity {
        GoalReplanIdentity {
            task_id: g.task_id.clone(), request_id: g.task_id.clone(), map_identity: self.fsm_map_identity(),
        }
    }

    pub(super) fn cancel_pending_goal(&mut self, reason: &str, pubs: &NavdPubs) {
        if let Some(p) = self.pending_goal.take() {
            p.cancel_flag.store(true, Ordering::SeqCst);
            self.emit_goal_status(
                pubs, &p.task_id, &p.request_id, p.goal_epoch, enums::NavigationGoalState::CANCELLED, reason,
            );
        }
    }

    pub(super) fn handle_driver_control_state(
        &mut self,
        ds: &msg::DriverControlState,
        mono_s: f64,
        now_s: f64,
        pubs: &NavdPubs,
    ) -> bool {
        self.stop_evidence.on_driver_state(ds, mono_s);
        self.driver.seen = true;
        self.driver.connected = ds.connected;
        if !ds.connected {
            return false;
        }
        let fsm = ds.fsm.trim().to_ascii_lowercase();
        let in_managed = self.pending_posture.is_some();
        let reason = if ds.hw_estop_active && !self.driver.hw_estop {
            Some("driver_hw_estop")
        } else if ds.critical_fault && !self.driver.critical_fault {
            Some("driver_critical_fault")
        } else if !in_managed && self.driver.motors_enabled == Some(true) && !ds.motors_enabled {
            Some("driver_motors_disabled")
        } else if !in_managed
            && matches!(self.driver.fsm.as_str(), "standing" | "walking")
            && matches!(fsm.as_str(), "grounded" | "damping" | "sitting" | "lying")
        {
            Some("driver_posture_grounded")
        } else {
            None
        };
        self.driver.motors_enabled = Some(ds.motors_enabled);
        self.driver.fsm = fsm;
        self.driver.critical_fault = ds.critical_fault;
        self.driver.hw_estop = ds.hw_estop_active;
        reason.is_some_and(|r| self.cancel_autonomy_tasks(r, now_s, pubs))
    }

    pub(super) fn clear_local_path(&mut self, pubs: Option<&NavdPubs>) {
        let had = !self.meta.last_local_path.is_empty() || self.meta.last_local_path_pub_s >= 0.0;
        self.meta.last_local_path.clear();
        self.meta.teleop_detour_path_active = false;
        if had {
            if let Some(pubs) = pubs {
                let _ = pubs.local_path_pub.publish(&build_path_msg(&[], &self.map_frame));
                self.meta.last_local_path_pub_s = -10.0;
            }
        }
    }

    pub(super) fn clear_global_path(&mut self, pubs: Option<&NavdPubs>) {
        let had = self.route.has_path() || self.meta.last_global_path_published;
        self.route.clear();
        if had {
            if let Some(pubs) = pubs {
                let _ = pubs.global_path_pub.publish(&build_path_msg(&[], &self.map_frame));
                self.meta.last_global_path_published = false;
            } else {
                self.meta.last_global_path_published = true;
            }
        }
    }

    pub(super) fn reset_goal_executors(&mut self) {
        self.route.clear();
        self.mppi_local.reset();
        self.smoother.reset();
        self.nav_fsm.reset();
        self.recovery.reset_history();
        self.blockage_gate.reset();
    }

    pub(super) fn emit_goal_terminal(
        &mut self,
        goal: &ActiveGoal,
        nav_state: i32,
        seg_state: i32,
        reason: &str,
        pubs: &NavdPubs,
    ) {
        if let Some(seg) = goal.segment.as_ref() {
            let _ = pubs.seg_status.publish(&msg::ExplorationSegmentStatus {
                header: now_header("map"), request_id: seg.request_id.clone(), state: seg_state,
                session_id: seg.session_id.clone(), reset_epoch: seg.reset_epoch,
                generation: seg.generation, live: seg.live, reason: reason.to_owned(),
            });
        } else {
            self.emit_goal_status(pubs, &goal.task_id, &goal.request_id, goal.goal_epoch, nav_state, reason);
        }
    }

    pub(super) fn goal_reached_in_recovery(&self, pos: [f64; 3], yaw: f64, on_stair: bool) -> bool {
        self.active_goal.as_ref().is_some_and(|g| {
            if g.has_unreached_via() {
                return false;
            }
            let d_xy = (g.goal_xyz[0] - pos[0]).hypot(g.goal_xyz[1] - pos[1]);
            let d_z = if g.follow_ground_z { 0.0 } else { (g.goal_xyz[2] - pos[2]).abs() };
            let eff_rad = if on_stair { g.acceptance_radius_m.min(0.18) } else { g.acceptance_radius_m };
            let eff_h_tol = if on_stair { self.cfg.goal_height_tolerance_m.min(0.25) } else { self.cfg.goal_height_tolerance_m };
            d_xy <= eff_rad && d_z <= eff_h_tol && (!g.align_terminal_yaw || normalize_angle(g.goal_yaw - yaw).abs() <= 0.15)
        })
    }

    pub(super) fn finish_goal_reached(&mut self, now_s: f64, pubs: &NavdPubs) -> bool {
        self.counters.goals_reached += 1;
        self.meta.progress = 1.0;
        self.reset_goal_executors();
        self.clear_global_path(Some(pubs));
        self.clear_local_path(Some(pubs));
        self.recovery_state = enums::NavigationRecoveryState::IDLE;
        self.hold_reason.clear();
        let Some(g) = self.active_goal.take() else { return false };
        self.emit_goal_terminal(&g, enums::NavigationGoalState::REACHED, SEGMENT_STATE_REACHED, "reached", pubs);
        if g.from_inspection {
            self.meta.inspection_goal_dispatched = false;
            self.inspection_exec.on_goal_reached(now_s);
        }
        if !g.from_waypoints {
            self.lifecycle_state = enums::NavigationLifecycle::SUCCESS;
            self.execution_state = enums::NavigationExecutionState::REACHED;
            return true;
        }
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        let terminal = g.via_milestones.last().map(|m| m.step.clone()).or_else(|| g.chunk_steps.last().cloned());
        let (mut action, mut still_active) = (MissionAction::Finished, false);
        if let Some(m) = self.waypoint_mission.as_mut() {
            for idx in 0..g.via_milestones.len().saturating_sub(1) {
                if !g.via_milestones[idx].reached {
                    m.on_via_passed(&g.via_milestones[idx].step, g.via_milestones.get(idx + 1).map(|nm| &nm.step));
                }
            }
            if let Some(term) = terminal {
                action = m.on_terminal_reached(&term, mono_s);
                if let MissionAction::DispatchChunk { continue_motion } = action {
                    self.meta.waypoint_pending_dispatch = Some(continue_motion);
                }
            }
            still_active = m.is_active();
        }
        match action {
            MissionAction::Failed(reason) => {
                self.lifecycle_state = enums::NavigationLifecycle::FAILED;
                self.execution_state = enums::NavigationExecutionState::IDLE;
                self.meta.failure_code = reason;
            }
            _ if !matches!(action, MissionAction::Finished) && still_active => {
                self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
                self.execution_state = enums::NavigationExecutionState::IDLE;
            }
            _ => {
                self.lifecycle_state = enums::NavigationLifecycle::SUCCESS;
                self.execution_state = enums::NavigationExecutionState::REACHED;
            }
        }
        self.meta.waypoint_status_dirty = true;
        true
    }

    fn terminate_active_goal(
        &mut self,
        nav_state: i32,
        seg_state: i32,
        reason: &str,
        pubs: &NavdPubs,
    ) -> (bool, bool) {
        self.cancel_pending_goal(reason, pubs);
        let flags = if let Some(g) = self.active_goal.take() {
            g.cancel_flag.store(true, Ordering::SeqCst);
            self.emit_goal_terminal(&g, nav_state, seg_state, reason, pubs);
            (g.from_inspection, g.from_waypoints)
        } else {
            (false, false)
        };
        self.reset_goal_executors();
        self.replan_after_jump = false;
        self.soft_replan_after_align = false;
        self.clear_global_path(None);
        self.clear_local_path(None);
        flags
    }

    pub(super) fn cancel_active_goal(&mut self, reason: &str, pubs: &NavdPubs) {
        let (from_insp, _) = self.terminate_active_goal(
            enums::NavigationGoalState::CANCELLED, SEGMENT_STATE_CANCELLED, reason, pubs,
        );
        if from_insp { self.meta.inspection_goal_dispatched = false; }
        self.lifecycle_state = enums::NavigationLifecycle::CANCELLED;
        self.planning_state = enums::NavigationPlanningState::IDLE;
        self.execution_state = enums::NavigationExecutionState::IDLE;
        self.recovery_state = enums::NavigationRecoveryState::IDLE;
        self.meta.progress = 0.0;
    }

    pub(super) fn fail_active_goal(&mut self, reason: &str, seg_state: i32, pubs: &NavdPubs) {
        let (from_insp, from_wp) = self.terminate_active_goal(
            enums::NavigationGoalState::FAILED, seg_state, reason, pubs,
        );
        self.lifecycle_state = enums::NavigationLifecycle::FAILED;
        self.planning_state = enums::NavigationPlanningState::FAILED;
        self.execution_state = enums::NavigationExecutionState::IDLE;
        self.recovery_state = enums::NavigationRecoveryState::FAILED;
        self.meta.failure_code = reason.to_owned();
        if from_insp {
            self.meta.inspection_goal_dispatched = false;
            self.inspection_exec.on_navigation_failed(reason.as_bytes(), now_seconds());
        }
        if from_wp {
            let mono_s = self.start_instant.elapsed().as_secs_f64();
            self.handle_waypoint_leg_failed(reason, mono_s, None);
        }
    }

    pub(super) fn apply_fsm_decision(
        &mut self,
        dec: &NavDecision,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        pubs: &NavdPubs,
    ) {
        match dec.action {
            LT_NAV_ACTION_START_REPLAN => self.submit_goal_replan(pos, yaw, mono_s, pubs),
            LT_NAV_ACTION_START_RECOVERY => {
                if self.on_steep_stair(pos) {
                    self.counters.plans_failed += 1;
                    self.fail_active_goal("stair_blocked_no_spin", SEGMENT_STATE_FAILED, pubs);
                    return;
                }
                self.mppi_local.reset();
                self.recovery.reset();
                self.blockage_gate.clear_blocked_timer();
                self.smoother.reset();
                self.lifecycle_state = enums::NavigationLifecycle::RECOVERING;
                self.recovery_state = enums::NavigationRecoveryState::ACTIVE;
                self.execution_state = enums::NavigationExecutionState::BLOCKED;
                self.counters.recoveries += 1;
            }
            LT_NAV_ACTION_CANCEL => {
                let reason = if dec.reason.is_empty() { "fsm_cancelled" } else { &dec.reason };
                self.cancel_active_goal(reason, pubs);
                self.cancel_active_waypoint_mission(reason);
            }
            LT_NAV_ACTION_FAIL => {
                self.counters.plans_failed += 1;
                self.fail_active_goal(&dec.reason, SEGMENT_STATE_FAILED, pubs);
            }
            LT_NAV_ACTION_IGNORE | _ => {}
        }
    }

    pub(super) fn emit_goal_status(
        &mut self,
        pubs: &NavdPubs,
        task_id: &str,
        request_id: &str,
        goal_epoch: u64,
        state: i32,
        reason: &str,
    ) {
        self.meta.goal_event_seq += 1;
        let _ = pubs.goal_status.publish(&msg::NavigationGoalStatus {
            header: now_header("map"),
            boot_id: self.boot_id.clone(),
            event_sequence: self.meta.goal_event_seq,
            task_id: task_id.to_owned(),
            request_id: request_id.to_owned(),
            state,
            goal_epoch,
            reason: reason.to_owned(),
        });
    }
}
