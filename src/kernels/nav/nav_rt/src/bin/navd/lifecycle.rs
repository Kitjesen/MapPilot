use super::*;

impl NavdRuntime {
    pub(super) fn has_configured_static_map(&self) -> bool {
        !self.map_path.trim().is_empty()
    }

    pub(super) fn has_valid_static_map(&self) -> bool {
        self.has_configured_static_map() && Path::new(&self.map_path).is_file()
    }

    pub(super) fn is_grounded_posture(&self) -> bool {
        self.last_driver_motors_enabled == Some(false)
            || matches!(
                self.last_driver_fsm.as_str(),
                "grounded" | "damping" | "sitting" | "lying"
            )
    }

    pub(super) fn check_driver_motion_ready(&self, mono_s: f64) -> Result<(), &'static str> {
        if !(self.driver_state_seen || self.has_driver_pub) {
            return Ok(());
        }
        if self.last_driver_hw_estop || self.last_driver_fsm == "damping" {
            return Err("driver_hw_estop");
        }
        if self.last_driver_critical_fault {
            return Err("driver_critical_fault");
        }
        if self
            .last_driver_max_motor_temp_c
            .is_some_and(|t| t >= 78.0)
        {
            return Err("driver_overtemp");
        }
        if !self.driver_state_seen || !self.last_driver_connected {
            return Err("driver_disconnected");
        }
        let max_age = self.cfg.driver_control_max_age_s.max(1.0);
        let latest_ts = self
            .last_driver_state_mono_s
            .max(self.stop_evidence.driver_state_at_s);
        if (mono_s - latest_ts) > max_age {
            return Err("driver_disconnected");
        }
        if self.last_driver_owner.eq_ignore_ascii_case("yunzhuo") {
            return Err("driver_owned_by_yunzhuo");
        }
        if self.last_driver_motors_enabled != Some(true) {
            return Err("driver_motors_disabled");
        }
        if self.last_driver_body_height_active {
            return Err("driver_body_height_active");
        }
        if !matches!(
            self.last_driver_fsm.as_str(),
            "standing" | "walking" | "stand" | "walk"
        ) {
            return Err("driver_not_standing");
        }
        Ok(())
    }

    pub(super) fn cancel_all_motion_tasks(
        &mut self,
        reason: &str,
        now_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) -> bool {
        let had_active = self.active_goal.is_some()
            || self.pending_goal.is_some()
            || self.operator.has_authority
            || self.inspection_goal_dispatched
            || self.inspection_exec.active()
            || self.waypoint_mission.as_ref().is_some_and(|m| m.is_active());
        if !had_active {
            return false;
        }
        self.cancel_active_goal(reason, goal_pub, seg_status_pub);
        self.cancel_active_inspection(reason, now_s);
        self.cancel_active_waypoint_mission(reason);
        self.operator.clear(reason);
        self.last_teleop_cmd = LtNavTwist::default();
        self.last_final_cmd = LtNavTwist::default();
        self.teleop_avoid.reset();
        self.mppi_local.reset();
        self.blockage_gate.reset();
        self.proactive_replan.reset();
        self.recovery.reset();
        self.lost_recovery.reset();
        self.pending_relocalize_request_id = None;
        self.smoother.reset();
        self.last_operator_takeover = false;
        true
    }

    pub(super) fn check_driver_disconnect_timeout(
        &mut self,
        mono_s: f64,
        now_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) -> bool {
        if !self.driver_state_seen {
            return false;
        }
        let stale_limit = self.cfg.driver_control_max_age_s.max(1.0);
        let elapsed_since_rx = (mono_s - self.last_driver_state_mono_s).max(0.0);
        let disconnected_dur = if !self.last_driver_connected {
            let since = *self.driver_disconnected_since_mono_s.get_or_insert(mono_s);
            (mono_s - since).max(0.0)
        } else if elapsed_since_rx > stale_limit {
            self.last_driver_connected = false;
            let since = *self
                .driver_disconnected_since_mono_s
                .get_or_insert(self.last_driver_state_mono_s);
            (mono_s - since).max(0.0)
        } else {
            return false;
        };
        if disconnected_dur < 1.0 {
            return false;
        }
        self.hold_reason = "driver_disconnected".to_owned();
        self.cancel_all_motion_tasks("driver_disconnected", now_s, goal_pub, seg_status_pub)
    }

    pub(super) fn handle_motion_profile_state(
        &mut self,
        state: &msg::MotionProfileState,
        _mono_s: f64,
    ) {
        if !state.active_profile.is_empty() {
            self.last_driver_active_profile = state.active_profile.clone();
        }
        self.stair_profile_state = Some(state.clone());
    }

    pub(super) fn clear_stair_profile_state(&mut self) {
        self.stair_profile_holding = false;
        self.stair_profile_requirement = None;
        self.stair_profile_task_id.clear();
        self.stair_profile_req_started_mono_s = 0.0;
        self.stair_profile_was_on_stairs = false;
    }

    pub(super) fn tick_stair_profile(
        &mut self,
        mono_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
        profile_req_pub: &lingtu_zenoh_bus::TypedPublisher<msg::MotionProfileRequest>,
    ) {
        const STAIR_PROFILE_REPUB_S: f64 = 0.20;
        const STAIR_PROFILE_TIMEOUT_S: f64 = 12.0;

        self.has_profile_sub = profile_req_pub.matched_subscribers() > 0;
        let profile_controller_active =
            self.has_profile_sub || self.stair_profile_state.is_some() || self.stair_profile_enforced;
        if !profile_controller_active {
            self.stair_profile_holding = false;
            return;
        }
        if self.estop || self.control_mode != enums::NavigationControlMode::AUTONOMY {
            self.stair_profile_holding = false;
            return;
        }
        let Some((pos, _)) = self.pose else {
            return;
        };
        let Some((task_id, req_opt, on_stair)) = self
            .active_goal
            .as_ref()
            .filter(|g| !g.paused && !g.planning && !g.reference_path_flat.is_empty())
            .map(|g| {
                (
                    g.task_id.clone(),
                    detect_stair_profile_requirement(pos, &g.reference_path_flat),
                    ref_route_on_stair(pos, &g.reference_path_flat),
                )
            })
        else {
            self.stair_profile_holding = false;
            return;
        };

        let target_req: Option<&'static str> = if let Some(stair_req) = req_opt {
            self.stair_profile_was_on_stairs = true;
            Some(stair_req)
        } else if self.stair_profile_was_on_stairs && !on_stair {
            Some("restore")
        } else {
            None
        };

        let Some(requirement) = target_req else {
            self.stair_profile_holding = false;
            return;
        };

        if let Some(st) = self.stair_profile_state.as_ref() {
            if st.task_id == task_id && st.requirement == requirement {
                match st.phase.as_str() {
                    "ready" => {
                        self.stair_profile_holding = false;
                        if requirement == "restore" {
                            self.stair_profile_was_on_stairs = false;
                            self.stair_profile_requirement = None;
                        }
                        return;
                    }
                    "failed" | "unsupported" => {
                        self.stair_profile_holding = false;
                        if requirement == "restore" {
                            self.stair_profile_was_on_stairs = false;
                            self.stair_profile_requirement = None;
                            return;
                        }
                        let reason = if st.phase == "unsupported" {
                            "stair_profile_unsupported"
                        } else {
                            "stair_profile_switch_failed"
                        };
                        self.fail_active_goal(
                            reason,
                            SEGMENT_STATE_FAILED,
                            goal_pub,
                            seg_status_pub,
                        );
                        return;
                    }
                    _ => {}
                }
            }
        }

        let is_new = self.stair_profile_requirement.as_deref() != Some(requirement)
            || self.stair_profile_task_id != task_id;
        if is_new {
            self.stair_profile_requirement = Some(requirement.to_owned());
            self.stair_profile_task_id = task_id.clone();
            self.stair_profile_req_started_mono_s = mono_s;
            self.last_profile_req_pub_mono_s = -10.0;
        } else if (mono_s - self.stair_profile_req_started_mono_s) >= STAIR_PROFILE_TIMEOUT_S {
            self.stair_profile_holding = false;
            if requirement == "restore" {
                self.stair_profile_was_on_stairs = false;
                self.stair_profile_requirement = None;
            } else {
                self.fail_active_goal(
                    "stair_profile_switch_timeout",
                    SEGMENT_STATE_FAILED,
                    goal_pub,
                    seg_status_pub,
                );
            }
            return;
        }

        self.stair_profile_holding = true;
        self.hold_reason = if requirement == "restore" {
            "stair_profile_restoring".to_owned()
        } else {
            "stair_profile_switching".to_owned()
        };
        if mono_s - self.last_profile_req_pub_mono_s >= STAIR_PROFILE_REPUB_S {
            let _ = profile_req_pub.publish(&msg::MotionProfileRequest {
                header: now_header("body"),
                task_id,
                requirement: requirement.to_owned(),
            });
            self.last_profile_req_pub_mono_s = mono_s;
        }
    }

    pub(super) fn live_obstacle_columns_for_plan(&self) -> Vec<[f64; 4]> {
        if self.is_grounded_posture() {
            Vec::new()
        } else {
            self.scene.live_obstacle_columns()
        }
    }

    // Prune expired out-of-range blockages and in-range blockages whose full 3D twin-cylinder
    // body footprint is now clear in ScanGridView (including dynamic predictions).
    pub(super) fn prune_cleared_fsm_blockages(
        &mut self,
        mono_s: f64,
        clear_cols: Option<&[lingtu_mls_core::session::ObservedClearColumn]>,
        allow_footprint_only: bool,
    ) {
        const BLOCKAGE_TTL_S: f64 = 25.0;
        let _ = self.nav_fsm.prune_expired_blockages(mono_s, BLOCKAGE_TTL_S);
        if !self.nav_fsm.has_blockages()
            || self.scene.cloud_count() == 0
            || self.is_grounded_posture()
        {
            return;
        }
        let Some((pos, yaw)) = self.pose else {
            return;
        };
        let nav_fsm = &mut self.nav_fsm;
        self.scene
            .with_predicted_grid_view(pos, yaw, &self.geofence, true, mono_s, |view| {
                let Some(g) = view else {
                    return;
                };
                let _ = nav_fsm.prune_blockages(|r| {
                    let d_robot = (r.center_x - pos[0]).hypot(r.center_y - pos[1]);
                    if d_robot > 4.0 {
                        return true;
                    }
                    let center = [r.center_x, r.center_y, r.center_z];
                    let approach_yaw = (r.center_y - pos[1]).atan2(r.center_x - pos[0]);
                    // Keep whenever any static/side obstacle or moving prediction still touches
                    // the robot's 3D body footprint at the blocked center.
                    if !(g.pose_clear(center, approach_yaw) && g.pose_clear(center, yaw)) {
                        return true;
                    }
                    if let Some(cols) = clear_cols {
                        let tol = r.radius_xy_m + 0.25;
                        let z_lo = r.center_z - self.cfg.collision_clearance_below_m;
                        let z_hi = r.center_z + self.cfg.collision_clearance_above_m;
                        let ray_seen_free = cols.iter().any(|c| {
                            (c.x - r.center_x).hypot(c.y - r.center_y) <= tol
                                && c.clear_min_z <= z_hi
                                && c.clear_max_z >= z_lo
                        });
                        return !ray_seen_free;
                    }
                    !allow_footprint_only
                });
            });
    }

    // Feed live ray-cleared 3D columns into mls_core in memory so static obstacles
    // removed since mapping time stop blocking global routes without altering disk files.
    pub(super) fn submit_live_map_clear(&mut self, mono_s: f64, force: bool) {
        if !self.has_valid_static_map() || self.scene.cloud_count() == 0 {
            return;
        }
        if (mono_s - self.last_tf_jump_mono_s) < 2.0 {
            return;
        }
        // Never mutate static map obstacles unless localization is confirmed TRACKING.
        let (gate_ready, _, _) = self.evaluate_gate(mono_s);
        if !gate_ready || !self.loc_gate.allow_static_map_mutation() {
            let _ = self.scene.take_observed_clear_columns();
            return;
        }
        // Skip while grounded/damping or motors disabled: body Z rests on the floor
        // rather than standing at support_height_m.
        if self.is_grounded_posture() {
            let _ = self.scene.take_observed_clear_columns();
            return;
        }
        let mut columns = self.scene.take_observed_clear_columns();
        if force {
            if let Some((pos, _)) = self.pose {
                let support_h = self.cfg.effective_support_height_m();
                let ground_z = pos[2] - support_h;
                let (_, fresh_clear) =
                    self.scene
                        .flush_plan_columns(self.last_sensor_origin, ground_z, true, true);
                if !fresh_clear.is_empty() {
                    columns = fresh_clear;
                }
                self.last_mls_clear_s = mono_s;
            }
        }
        if !columns.is_empty() {
            self.prune_cleared_fsm_blockages(mono_s, Some(&columns), false);
            let identity = self.map_identity();
            let _ = self.planner.submit(PlanWorkerJob::ClearObserved {
                map_id: identity.map_id,
                content_epoch: identity.content_epoch,
                columns,
            });
        }
        if force || mono_s - self.last_mls_clear_s < 0.50 {
            return;
        }
        let Some((pos, _)) = self.pose else {
            return;
        };
        let support_h = self.cfg.effective_support_height_m();
        let ground_z = pos[2] - support_h;
        self.scene
            .request_clear_columns(self.last_sensor_origin, ground_z);
        self.last_mls_clear_s = mono_s;
    }

    pub(super) fn requires_map_tf(&self) -> bool {
        self.map_frame != "odom"
            && (self.control_mode == enums::NavigationControlMode::AUTONOMY
                || !self.map_path.is_empty())
    }

    pub(super) fn map_tf_fresh(&self, mono_s: f64) -> bool {
        self.map_odom_tf.is_some()
            && self.last_map_odom_at_s > 0.0
            && (mono_s - self.last_map_odom_at_s) <= self.cfg.tf_max_age_s.max(0.1)
    }

    pub(super) fn odom_fresh(&self, mono_s: f64) -> bool {
        // Receipt freshness uses the monotonic clock: a backward NTP step must
        // never make stopped odometry look fresh to the motion gate.
        self.pose.is_some()
            && self.last_odom_mono_s >= 0.0
            && (mono_s - self.last_odom_mono_s) <= self.cfg.odom_max_age_s
    }

    pub(super) fn evaluate_gate(&self, mono_s: f64) -> (bool, &'static str, bool) {
        let odom_fresh = self.odom_fresh(mono_s);
        let map_tf_required = self.requires_map_tf() && self.last_odom_frame_id != self.map_frame;
        let (loc_ready, loc_reason, require_loc_health) = self.loc_gate.evaluate(
            self.control_mode,
            self.cfg.check_obstacle,
            self.has_valid_static_map(),
            map_tf_required,
            self.map_odom_tf.is_some(),
            self.map_tf_fresh(mono_s),
            odom_fresh,
            self.has_health_pub,
            self.cfg.require_localization_health,
            mono_s,
            self.cfg.localization_health_max_age_s,
        );
        if !loc_ready {
            return (false, loc_reason, require_loc_health);
        }
        if self.cfg.check_obstacle && self.control_mode != enums::NavigationControlMode::TELEOP {
            if self.scene.cloud_count() == 0 {
                return (false, "cloud_missing", require_loc_health);
            }
            if !self.scene.cloud_fresh(mono_s, self.cfg.cloud_max_age_s) {
                return (false, "cloud_stale", require_loc_health);
            }
        }
        if self.control_mode == enums::NavigationControlMode::AUTONOMY {
            if let Err(driver_reason) = self.check_driver_motion_ready(mono_s) {
                return (false, driver_reason, require_loc_health);
            }
        }
        (true, loc_reason, require_loc_health)
    }

    pub(super) fn reset_spatial_state(
        &mut self,
        clear_map_odom: bool,
        global_path_pub: Option<&lingtu_zenoh_bus::TypedPublisher<msg::Path>>,
    ) {
        self.scene.clear();
        self.pose = None;
        self.pose_tf = None;
        self.last_odom_body = None;
        self.pose_buf.clear();
        self.pending_cloud = None;
        self.last_odom_mono_s = -1.0;
        self.inspection_odom_stamp_s = 0.0;
        if clear_map_odom {
            self.map_odom_tf = None;
            self.last_map_odom_at_s = 0.0;
        }
        self.map_odom_buf.clear();
        self.tracker.clear();
        self.mppi_local.reset();
        self.local_esdf.invalidate();
        self.clear_global_path(global_path_pub);
        self.last_local_path.clear();
        self.last_local_path_points = 0;
        self.last_local_reason.clear();
        self.last_plan_accepted = false;
        self.exec_grid = None;
        self.semantic_view_frame_epoch = self.semantic_view_frame_epoch.wrapping_add(1).max(1);
    }

    pub(super) fn cancel_active_inspection(&mut self, reason: &str, now_s: f64) {
        self.inspection_goal_dispatched = false;
        if self.inspection_exec.active() {
            if self.inspection_exec.status().state == InspectionRunState::Pausing as i32 {
                self.inspection_exec.commit_pause(now_s);
            }
            if self.inspection_exec.status().state == InspectionRunState::Cancelling as i32
                || self
                    .inspection_exec
                    .request_cancel(reason.as_bytes(), b"", now_s)
            {
                self.inspection_exec.commit_cancel(now_s);
            }
        }
    }

    pub(super) fn publish_posture_req(
        &self,
        p: &PendingPosture,
        phase: i32,
        posture_req_pub: &lingtu_zenoh_bus::TypedPublisher<msg::MotionPostureRequest>,
    ) {
        let _ = posture_req_pub.publish(&msg::MotionPostureRequest {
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
        ack_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationCommandAck>,
    ) {
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        self.nav_cmd_cache.insert(
            p.request_id.clone(),
            (p.action, accepted, reason.clone()),
            mono_s,
        );
        self.counters.command_acks += 1;
        self.last_command_accepted = accepted;
        let _ = ack_pub.publish(&msg::NavigationCommandAck {
            header: now_header("map"),
            task_id: p.task_id,
            request_id: p.request_id,
            kind: p.action,
            accepted,
            duplicate: false,
            reason,
        });
    }

    pub(super) fn abort_pending_posture(
        &mut self,
        reason: &str,
        posture_req_pub: &lingtu_zenoh_bus::TypedPublisher<msg::MotionPostureRequest>,
        ack_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationCommandAck>,
    ) {
        if let Some(p) = self.pending_posture.take() {
            self.publish_posture_req(&p, 2, posture_req_pub);
            self.finish_pending_posture(p, false, reason.to_owned(), ack_pub);
        }
    }

    pub(super) fn handle_posture_ack(
        &mut self,
        ack: &msg::MotionPostureAck,
        now_s: f64,
        posture_req_pub: &lingtu_zenoh_bus::TypedPublisher<msg::MotionPostureRequest>,
        ack_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationCommandAck>,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) {
        let matches = self.pending_posture.as_ref().is_some_and(|p| {
            ack.producer_boot_id == self.boot_id
                && ack.client_id == p.client_id
                && ack.request_id == p.request_id
                && ack.action == p.action
        });
        if !matches {
            return;
        }
        if !ack.final_result && ack.reason == "stop_required" {
            let need_stop = self
                .pending_posture
                .as_ref()
                .is_some_and(|p| p.phase == PosturePhase::Prepare);
            if need_stop {
                let posture_req_id = self
                    .pending_posture
                    .as_ref()
                    .map(|p| p.request_id.clone())
                    .unwrap_or_default();
                self.cancel_active_goal("posture_stop_required", goal_pub, seg_status_pub);
                self.cancel_active_inspection("posture_stop_required", now_s);
                self.cancel_active_waypoint_mission("posture_stop_required");
                self.operator.clear("posture_stop_required");
                self.last_teleop_cmd = LtNavTwist::default();
                self.last_final_cmd = LtNavTwist::default();
                self.smoother.reset();
                self.stop_evidence.on_stop_requested(&posture_req_id);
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
                    if ack.accepted {
                        "accepted".to_owned()
                    } else {
                        "rejected".to_owned()
                    }
                } else {
                    ack.reason.clone()
                };
                self.finish_pending_posture(p, ack.accepted, reason, ack_pub);
            }
            let _ = posture_req_pub;
        }
    }

    pub(super) fn tick_posture(
        &mut self,
        mono_s: f64,
        posture_req_pub: &lingtu_zenoh_bus::TypedPublisher<msg::MotionPostureRequest>,
        ack_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationCommandAck>,
    ) {
        let now = Instant::now();
        let timed_out = self
            .pending_posture
            .as_ref()
            .is_some_and(|p| now.duration_since(p.started_at) >= Duration::from_secs(8));
        if timed_out {
            self.abort_pending_posture("driver_posture_timeout", posture_req_pub, ack_pub);
            return;
        }
        // Require correlated driver zero-output confirmation and, when odometry is live,
        // physical body settling before committing a posture transition.
        let zero_output =
            linear_speed(self.last_final_cmd) < 1e-4 && self.last_final_cmd.wz.abs() < 1e-4;
        let (_, _, driver_zero_confirmed) = self.stop_evidence.evaluate(
            zero_output,
            self.cfg.publish_cmd_vel,
            mono_s,
            self.cfg.driver_control_max_age_s,
        );
        let (physical_settled, _, _) = self.stop_evidence.physical_settled(
            zero_output,
            self.cfg.publish_cmd_vel,
            mono_s,
            self.cfg.driver_control_max_age_s,
            self.cfg.odom_max_age_s,
        );
        let posture_stop_ready =
            driver_zero_confirmed && (!self.stop_evidence.odom_seen || physical_settled);
        let stop_req_matches = self.pending_posture.as_ref().is_some_and(|p| {
            self.stop_evidence.request_id == p.request_id
                || (self.stop_evidence.zero_cmd_published
                    && self.stop_evidence.driver_sample_count > p.stop_entered_driver_count)
        });
        let mut send_phase: Option<i32> = None;
        if let Some(p) = self.pending_posture.as_mut() {
            match p.phase {
                PosturePhase::Prepare => {
                    if p.last_pub_at.elapsed() >= Duration::from_millis(150) {
                        p.last_pub_at = now;
                        send_phase = Some(0);
                    }
                }
                PosturePhase::WaitZeroStop => {
                    if p.zero_barrier_until.is_none_or(|dl| now >= dl)
                        && posture_stop_ready
                        && stop_req_matches
                    {
                        p.phase = PosturePhase::Commit;
                        p.last_pub_at = now;
                        send_phase = Some(1);
                    }
                }
                PosturePhase::Commit => {
                    if p.last_pub_at.elapsed() >= Duration::from_millis(150) {
                        p.last_pub_at = now;
                        send_phase = Some(1);
                    }
                }
            }
        }
        if let (Some(phase), Some(p)) = (send_phase, self.pending_posture.as_ref()) {
            self.publish_posture_req(p, phase, posture_req_pub);
        }
    }

    pub(super) fn fsm_map_identity(&self) -> FsmMapIdentity {
        let m = self.map_identity();
        FsmMapIdentity {
            map_id: m.map_id,
            content_epoch: m.content_epoch,
            frame_id: m.frame_id,
        }
    }

    pub(super) fn fsm_goal_for(&self, g: &ActiveGoal) -> FsmGoal {
        FsmGoal {
            task_id: g.task_id.clone(),
            request_id: g.task_id.clone(),
            active_goal_epoch: g.goal_epoch,
            map_identity: self.fsm_map_identity(),
        }
    }

    pub(super) fn fsm_trigger_id_for(&self, g: &ActiveGoal) -> GoalReplanIdentity {
        GoalReplanIdentity {
            task_id: g.task_id.clone(),
            request_id: g.task_id.clone(),
            map_identity: self.fsm_map_identity(),
        }
    }

    pub(super) fn cancel_pending_goal(
        &mut self,
        reason: &str,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
    ) {
        if let Some(p) = self.pending_goal.take() {
            p.cancel_flag.store(true, Ordering::SeqCst);
            self.emit_goal_status(
                goal_pub,
                &p.task_id,
                &p.request_id,
                p.goal_epoch,
                enums::NavigationGoalState::CANCELLED,
                reason,
            );
        }
    }

    pub(super) fn handle_driver_control_state(
        &mut self,
        ds: &msg::DriverControlState,
        mono_s: f64,
        now_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) -> bool {
        self.stop_evidence.on_driver_state(ds, mono_s);
        self.driver_state_seen = true;
        self.last_driver_state_mono_s = mono_s;
        if !ds.connected {
            self.last_driver_connected = false;
            self.driver_disconnected_since_mono_s.get_or_insert(mono_s);
            return self.check_driver_disconnect_timeout(mono_s, now_s, goal_pub, seg_status_pub);
        }
        self.last_driver_connected = true;
        self.driver_disconnected_since_mono_s = None;

        let fsm = ds.fsm.trim().to_ascii_lowercase();
        let owner = ds.owner.trim().to_ascii_lowercase();
        let yunzhuo_takeover =
            owner == "yunzhuo" || ds.reason.eq_ignore_ascii_case("preempted_by_yunzhuo");
        let hw_estop = ds.hw_estop_active || fsm == "damping";
        let overtemp = ds.motor_temp_valid
            && ds.max_motor_temp_c.is_finite()
            && ds.max_motor_temp_c >= 78.0;
        let body_height_active = ds.body_height_active;
        let motors_dropped = self.last_driver_motors_enabled == Some(true) && !ds.motors_enabled;
        let posture_grounded = matches!(self.last_driver_fsm.as_str(), "standing" | "walking")
            && matches!(fsm.as_str(), "grounded" | "damping" | "sitting" | "lying");
        let fault_entered = ds.critical_fault;

        self.last_driver_motors_enabled = Some(ds.motors_enabled);
        self.last_driver_fsm = fsm;
        self.last_driver_owner = owner;
        self.last_driver_critical_fault = ds.critical_fault;
        self.last_driver_hw_estop = hw_estop;
        self.last_driver_body_height_active = body_height_active;
        self.last_driver_max_motor_temp_c =
            (ds.motor_temp_valid && ds.max_motor_temp_c.is_finite())
                .then_some(ds.max_motor_temp_c);
        if !ds.active_profile.is_empty() {
            self.last_driver_active_profile = ds.active_profile.clone();
        }

        if hw_estop && !self.estop {
            self.estop = true;
            save_estop_latch(self.cfg.estop_latch_file.as_deref(), true);
            self.hold_reason = "estop_latched".to_owned();
        }

        if !(hw_estop
            || fault_entered
            || overtemp
            || yunzhuo_takeover
            || motors_dropped
            || posture_grounded
            || body_height_active)
        {
            return false;
        }
        let reason = if hw_estop {
            "driver_hw_estop"
        } else if fault_entered {
            "driver_critical_fault"
        } else if overtemp {
            "driver_overtemp"
        } else if yunzhuo_takeover {
            "yunzhuo_takeover"
        } else if motors_dropped {
            "driver_motors_disabled"
        } else if body_height_active {
            "driver_body_height_active"
        } else {
            "driver_posture_grounded"
        };
        let cancelled = self.cancel_all_motion_tasks(reason, now_s, goal_pub, seg_status_pub);
        cancelled || hw_estop
    }

    pub(super) fn clear_local_path(
        &mut self,
        local_path_pub: Option<&lingtu_zenoh_bus::TypedPublisher<msg::Path>>,
    ) {
        let had_published = !self.last_local_path.is_empty()
            || self.last_local_path_points > 0
            || self.last_local_path_pub_s >= 0.0;
        self.last_local_path.clear();
        self.last_local_path_points = 0;
        if had_published {
            if let Some(pub_) = local_path_pub {
                let _ = pub_.publish(&build_path_msg(&[], &self.map_frame));
                self.last_local_path_pub_s = -10.0;
            }
        }
    }

    pub(super) fn clear_global_path(
        &mut self,
        global_path_pub: Option<&lingtu_zenoh_bus::TypedPublisher<msg::Path>>,
    ) {
        let had_published = !self.last_global_path.is_empty()
            || self.last_global_path_points > 0
            || self.last_global_path_published;
        self.last_global_path.clear();
        self.last_global_path_points = 0;
        self.scene.set_mapped_support_path(&self.last_global_path);
        if had_published {
            if let Some(pub_) = global_path_pub {
                let _ = pub_.publish(&build_path_msg(&[], &self.map_frame));
                self.last_global_path_published = false;
            } else {
                self.last_global_path_published = true;
            }
        }
    }

    pub(super) fn reset_goal_executors(&mut self) {
        self.tracker.clear();
        self.mppi_local.reset();
        self.smoother.reset();
        self.nav_fsm.reset();
        self.recovery.reset_history();
        self.blockage_gate.reset();
        self.proactive_replan.reset();
    }

    pub(super) fn emit_goal_terminal(
        &mut self,
        goal: &ActiveGoal,
        nav_state: i32,
        seg_state: i32,
        reason: &str,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) {
        if let Some(seg) = goal.segment.as_ref() {
            let _ = seg_status_pub.publish(&msg::ExplorationSegmentStatus {
                header: now_header("map"),
                request_id: seg.request_id.clone(),
                state: seg_state,
                session_id: seg.session_id.clone(),
                reset_epoch: seg.reset_epoch,
                generation: seg.generation,
                live: seg.live,
                reason: reason.to_owned(),
            });
        } else {
            self.emit_goal_status(
                goal_pub,
                &goal.task_id,
                &goal.request_id,
                goal.goal_epoch,
                nav_state,
                reason,
            );
        }
    }

    pub(super) fn finish_goal_reached(
        &mut self,
        now_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        global_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) -> bool {
        self.counters.goals_reached += 1;
        self.progress = 1.0;
        self.reset_goal_executors();
        self.clear_global_path(Some(global_path_pub));
        self.clear_local_path(Some(local_path_pub));
        self.recovery_state = enums::NavigationRecoveryState::IDLE;
        self.hold_reason.clear();
        if let Some(g) = self.active_goal.take() {
            self.emit_goal_terminal(
                &g,
                enums::NavigationGoalState::REACHED,
                SEGMENT_STATE_REACHED,
                "reached",
                goal_pub,
                seg_status_pub,
            );
            if g.from_inspection {
                self.inspection_goal_dispatched = false;
                self.inspection_exec.on_goal_reached(now_s);
            }
            if g.from_waypoints {
                let mono_s = self.start_instant.elapsed().as_secs_f64();
                let terminal = g
                    .via_milestones
                    .last()
                    .map(|m| m.step.clone())
                    .or_else(|| g.chunk_steps.last().cloned());
                let mut mission_action = lingtu_nav_rt::waypoints::MissionAction::Finished;
                let mut still_active = false;
                if let Some(m) = self.waypoint_mission.as_mut() {
                    if g.via_milestones.len() > 1 {
                        for idx in 0..(g.via_milestones.len() - 1) {
                            if !g.via_milestones[idx].reached {
                                let next_step = g.via_milestones.get(idx + 1).map(|m| &m.step);
                                m.on_via_passed(&g.via_milestones[idx].step, next_step);
                            }
                        }
                    }
                    if let Some(term) = terminal {
                        let act = m.on_terminal_reached(&term, mono_s);
                        if let lingtu_nav_rt::waypoints::MissionAction::DispatchChunk {
                            continue_motion,
                        } = act
                        {
                            self.waypoint_pending_dispatch = Some(continue_motion);
                        }
                        mission_action = act;
                    }
                    still_active = m.is_active();
                }
                match mission_action {
                    lingtu_nav_rt::waypoints::MissionAction::Finished => {
                        self.lifecycle_state = enums::NavigationLifecycle::SUCCESS;
                        self.execution_state = enums::NavigationExecutionState::REACHED;
                        self.progress = 1.0;
                    }
                    lingtu_nav_rt::waypoints::MissionAction::Failed(reason) => {
                        self.lifecycle_state = enums::NavigationLifecycle::FAILED;
                        self.execution_state = enums::NavigationExecutionState::IDLE;
                        self.failure_code = reason;
                    }
                    _ if still_active => {
                        // Keep mission active during terminal waypoint dwell, loop wait, or next leg dispatch.
                        self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
                        self.execution_state = enums::NavigationExecutionState::IDLE;
                    }
                    _ => {
                        self.lifecycle_state = enums::NavigationLifecycle::SUCCESS;
                        self.execution_state = enums::NavigationExecutionState::REACHED;
                    }
                }
                self.waypoint_status_dirty = true;
                self.persist_waypoint_checkpoint();
            } else {
                self.lifecycle_state = enums::NavigationLifecycle::SUCCESS;
                self.execution_state = enums::NavigationExecutionState::REACHED;
            }
            true
        } else {
            false
        }
    }

    pub(super) fn cancel_active_goal(
        &mut self,
        reason: &str,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) {
        self.cancel_pending_goal(reason, goal_pub);
        if let Some(g) = self.active_goal.take() {
            g.cancel_flag.store(true, Ordering::SeqCst);
            if g.from_inspection {
                self.inspection_goal_dispatched = false;
            }
            self.emit_goal_terminal(
                &g,
                enums::NavigationGoalState::CANCELLED,
                SEGMENT_STATE_CANCELLED,
                reason,
                goal_pub,
                seg_status_pub,
            );
        }
        self.reset_goal_executors();
        self.lost_recovery.reset();
        self.pending_relocalize_request_id = None;
        self.clear_stair_profile_state();
        self.clear_global_path(None);
        self.clear_local_path(None);
        self.lifecycle_state = enums::NavigationLifecycle::CANCELLED;
        self.planning_state = enums::NavigationPlanningState::IDLE;
        self.execution_state = enums::NavigationExecutionState::IDLE;
        self.recovery_state = enums::NavigationRecoveryState::IDLE;
        self.progress = 0.0;
    }

    pub(super) fn fail_active_goal(
        &mut self,
        reason: &str,
        seg_state: i32,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) {
        self.cancel_pending_goal(reason, goal_pub);
        let (from_insp, from_wp) = if let Some(g) = self.active_goal.take() {
            g.cancel_flag.store(true, Ordering::SeqCst);
            self.emit_goal_terminal(
                &g,
                enums::NavigationGoalState::FAILED,
                seg_state,
                reason,
                goal_pub,
                seg_status_pub,
            );
            (g.from_inspection, g.from_waypoints)
        } else {
            (false, false)
        };
        self.reset_goal_executors();
        self.lost_recovery.reset();
        self.pending_relocalize_request_id = None;
        self.clear_stair_profile_state();
        self.clear_global_path(None);
        self.clear_local_path(None);
        self.lifecycle_state = enums::NavigationLifecycle::FAILED;
        self.planning_state = enums::NavigationPlanningState::FAILED;
        self.execution_state = enums::NavigationExecutionState::IDLE;
        self.recovery_state = enums::NavigationRecoveryState::FAILED;
        self.failure_code = reason.to_owned();
        if from_insp {
            self.inspection_goal_dispatched = false;
            self.inspection_exec
                .on_navigation_failed(reason.as_bytes(), now_seconds());
        }
        if from_wp {
            let mono_s = self.start_instant.elapsed().as_secs_f64();
            if let Some(m) = self.waypoint_mission.as_mut() {
                if let lingtu_nav_rt::waypoints::MissionAction::DispatchChunk {
                    continue_motion,
                } = m.on_leg_failed(reason, mono_s)
                {
                    self.waypoint_pending_dispatch = Some(continue_motion);
                }
            }
            self.waypoint_status_dirty = true;
        }
    }


    #[allow(clippy::too_many_arguments)]
    pub(super) fn apply_fsm_decision(
        &mut self,
        dec: &NavDecision,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) {
        match dec.action {
            LT_NAV_ACTION_START_REPLAN => {
                self.submit_goal_replan(pos, yaw, mono_s, goal_pub, local_path_pub, seg_status_pub);
            }
            LT_NAV_ACTION_START_RECOVERY => {
                if self.on_steep_stair(pos) {
                    self.counters.plans_failed += 1;
                    self.fail_active_goal(
                        "stair_blocked_no_spin",
                        SEGMENT_STATE_FAILED,
                        goal_pub,
                        seg_status_pub,
                    );
                    return;
                }
                self.mppi_local.reset();
                self.recovery.reset();
                self.blockage_gate.clear_blocked_timer();
                self.proactive_replan.clear_pending();
                self.smoother.reset();
                self.lifecycle_state = enums::NavigationLifecycle::RECOVERING;
                self.recovery_state = enums::NavigationRecoveryState::ACTIVE;
                self.execution_state = enums::NavigationExecutionState::BLOCKED;
                self.counters.recoveries += 1;
            }
            LT_NAV_ACTION_CANCEL => {
                let reason = if dec.reason.is_empty() {
                    "fsm_cancelled"
                } else {
                    &dec.reason
                };
                self.cancel_active_goal(reason, goal_pub, seg_status_pub);
                self.cancel_active_waypoint_mission(reason);
            }
            LT_NAV_ACTION_FAIL => {
                self.counters.plans_failed += 1;
                self.fail_active_goal(&dec.reason, SEGMENT_STATE_FAILED, goal_pub, seg_status_pub);
            }
            _ => {}
        }
    }

    pub(super) fn emit_goal_status(
        &mut self,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        task_id: &str,
        request_id: &str,
        goal_epoch: u64,
        state: i32,
        reason: &str,
    ) {
        self.goal_event_seq += 1;
        let _ = goal_pub.publish(&msg::NavigationGoalStatus {
            header: now_header("map"),
            boot_id: self.boot_id.clone(),
            event_sequence: self.goal_event_seq,
            task_id: task_id.to_owned(),
            request_id: request_id.to_owned(),
            state,
            goal_epoch,
            reason: reason.to_owned(),
        });
    }

}
