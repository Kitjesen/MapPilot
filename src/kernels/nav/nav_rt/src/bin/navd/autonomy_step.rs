use super::*;

pub(super) struct AutonomyStepResult {
    pub(super) raw_cmd: LtNavTwist,
    pub(super) is_autonomy_path: bool,
    pub(super) recovery_escaping: bool,
    pub(super) recovery_active: bool,
    pub(super) using_scan_spline: bool,
    pub(super) using_mppi: bool,
    pub(super) mppi_margin_escaping: bool,
    pub(super) awaiting_scan: bool,
    pub(super) scan_blocked: bool,
    pub(super) gate_blocked: bool,
}

impl NavdRuntime {
    #[allow(clippy::too_many_arguments)]
    pub(super) fn step_autonomy_motion(
        &mut self,
        wall_s: f64,
        mono_s: f64,
        takeover_ended: bool,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        global_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) -> AutonomyStepResult {
        let mut recovery_escaping = false;
        let mut recovery_active = false;
        let mut using_scan_spline = false;
        let mut using_mppi = false;
        let mut mppi_margin_escaping = false;
        let mut awaiting_scan = false;
        let mut scan_blocked = false;
        let mut gate_blocked = false;

        let (raw_cmd, _manual_mode, is_autonomy_path) = {
            self.teleop_avoid.reset();
            self.teleop_detour_path_active = false;
            self.authority_label = "autonomy".to_owned();
            self.last_teleop_cmd = LtNavTwist::default();
            let (gate_ready, gate_reason, _) = self.evaluate_gate(mono_s);
            if !gate_ready {
                if self.active_goal.is_some() || self.active_segment.is_some() {
                    self.hold_reason = gate_reason.to_owned();
                    gate_blocked = true;
                }
                self.smoother.reset();
                (LtNavTwist::default(), false, false)
            } else if let Some((pos, yaw)) = self.pose {
                // Replan smoothly from current pose after a temporary operator nudge ends.
                if takeover_ended {
                    self.scan_local.reset();
                    self.mppi_local.reset();
                    self.clear_local_path(Some(local_path_pub));
                    self.blockage_gate.reset();
                    self.smoother.reset();
                    self.recovery.reset_history();
                    if self.hold_reason != "estop_latched" {
                        self.hold_reason.clear();
                    }
                    if self.has_valid_static_map()
                        && self
                            .active_goal
                            .as_ref()
                            .is_some_and(|g| !g.paused && !g.planning)
                    {
                        self.submit_goal_replan(pos, yaw, mono_s, goal_pub, local_path_pub);
                    }
                }
                // Advance NavFsm backoff timers before stepping motion.
                if let Some(fsm_goal) = self
                    .active_goal
                    .as_ref()
                    .filter(|g| !g.paused && !g.planning)
                    .map(|g| self.fsm_goal_for(g))
                {
                    let tick_dec = self.nav_fsm.tick_planning(&fsm_goal, mono_s);
                    if tick_dec.action == LT_NAV_ACTION_START_REPLAN {
                        self.submit_goal_replan(pos, yaw, mono_s, goal_pub, local_path_pub);
                    }
                }

                let goal_running = self
                    .active_goal
                    .as_ref()
                    .is_some_and(|g| !g.paused && !g.planning);
                let seg_running = self.active_segment.is_some();

                if goal_running && self.nav_fsm.recovering() {
                    let reached_in_recovery = self.active_goal.as_ref().is_some_and(|g| {
                        let d_xy = (g.goal_xyz[0] - pos[0]).hypot(g.goal_xyz[1] - pos[1]);
                        let d_z = (g.goal_xyz[2] - pos[2]).abs();
                        let yaw_ok = !g.align_terminal_yaw
                            || normalize_angle(g.goal_yaw - yaw).abs() <= 0.15;
                        d_xy <= g.acceptance_radius_m
                            && d_z <= self.cfg.goal_height_tolerance_m
                            && yaw_ok
                    });
                    if reached_in_recovery {
                        self.counters.goals_reached += 1;
                        self.progress = 1.0;
                        self.tracker.clear();
                        self.scan_local.reset();
                        self.mppi_local.reset();
                        self.clear_global_path(Some(global_path_pub));
                        self.clear_local_path(Some(local_path_pub));
                        self.nav_fsm.reset();
                        self.recovery.reset_history();
                        self.blockage_gate.reset();
                        self.recovery_state = enums::NavigationRecoveryState::IDLE;
                        self.hold_reason.clear();
                        if let Some(g) = self.active_goal.take() {
                            self.lifecycle_state = enums::NavigationLifecycle::SUCCESS;
                            self.execution_state = enums::NavigationExecutionState::REACHED;
                            self.emit_goal_status(
                                goal_pub,
                                &g.task_id,
                                &g.request_id,
                                g.goal_epoch,
                                enums::NavigationGoalState::REACHED,
                                "reached",
                            );
                            if g.from_inspection {
                                self.inspection_goal_dispatched = false;
                                self.inspection_exec.on_goal_reached(wall_s);
                            }
                        }
                        (LtNavTwist::default(), false, false)
                    } else {
                    // Deterministic two-phase 3D RotateRecovery (turn-first + quadruped escape).
                    self.recovery
                        .set_goal_hint(self.active_goal.as_ref().map(|g| recovery_goal_hint(g, pos)));
                    let max_yaw = self.cfg.max_yaw_rate_rad_s;
                    let max_lin = self.cfg.recovery_translation_speed_mps;
                    let step = self.scene.with_predicted_grid_view(
                        pos,
                        yaw,
                        &self.geofence,
                        true,
                        mono_s,
                        |view| {
                            self.recovery
                                .step(view.as_ref(), pos, yaw, max_yaw, mono_s, max_lin)
                        },
                    );
                    if step.status == LT_RECOVERY_STATUS_RUNNING {
                        recovery_active = true;
                        recovery_escaping = step.phase == LT_RECOVERY_PHASE_ESCAPE_TRANSLATE;
                        self.lifecycle_state = enums::NavigationLifecycle::RECOVERING;
                        self.recovery_state = enums::NavigationRecoveryState::ACTIVE;
                        self.execution_state = enums::NavigationExecutionState::BLOCKED;
                        self.hold_reason =
                            cstr_str(recovery_reason_cstr(step.reason_code)).to_owned();
                        (step.cmd, false, false)
                    } else {
                        let reason = cstr_str(recovery_reason_cstr(step.reason_code)).to_owned();
                        let retryable_block = step.status == LT_RECOVERY_STATUS_BLOCKED
                            && matches!(
                                step.reason_code,
                                LT_RECOVERY_REASON_TURN_BLOCKED
                                    | LT_RECOVERY_REASON_SURROUNDED_BLOCKED
                            );
                        let hand_back = step.status == LT_RECOVERY_STATUS_DONE
                            || step.status == LT_RECOVERY_STATUS_TIMEOUT
                            || retryable_block;
                        self.recovery_state = if step.status == LT_RECOVERY_STATUS_DONE {
                            enums::NavigationRecoveryState::SUCCEEDED
                        } else {
                            enums::NavigationRecoveryState::FAILED
                        };
                        if hand_back {
                            if let Some((fsm_goal, trig_id)) = self
                                .active_goal
                                .as_ref()
                                .map(|g| (self.fsm_goal_for(g), self.fsm_trigger_id_for(g)))
                            {
                                // Drop vacated deferred near-start blockages before promoting remaining ones.
                                self.prune_cleared_fsm_blockages(mono_s, None, true);
                                // Promote any deferred near-start blockage after backing out.
                                self.nav_fsm.record_blockage(
                                    &trig_id,
                                    None,
                                    None,
                                    0,
                                    pos,
                                    self.cfg.collision_cylinder_radius_m,
                                    self.cfg.collision_cylinder_offset_m,
                                );
                                let dec = self.nav_fsm.on_trigger(
                                    &fsm_goal,
                                    LT_TRIGGER_RECOVERY_DONE,
                                    Some(pos),
                                    mono_s,
                                    true,
                                    &reason,
                                );
                                self.apply_fsm_decision(
                                    &dec,
                                    pos,
                                    yaw,
                                    mono_s,
                                    goal_pub,
                                    local_path_pub,
                                );
                            }
                        } else {
                            self.fail_active_goal(&reason, goal_pub);
                        }
                        (LtNavTwist::default(), false, false)
                    }
                    }
                } else if (goal_running || seg_running) && self.tracker.has_path() {
                    let replan_busy = self
                        .active_goal
                        .as_ref()
                        .is_some_and(|g| g.replan_in_flight)
                        || self.nav_fsm.attempt_active();
                    if replan_busy && !seg_running {
                        (LtNavTwist::default(), false, false)
                    } else if goal_running
                        && self.cfg.mppi_local_enabled
                        && self.cfg.scan_local_enabled
                    {
                        let scan_s = self.scan_clock_s(mono_s);
                        let map_gen = self.scene.generation();
                        let gf_rev = self.geofence.revision();
                        let measured_twist = self.measured_twist;
                        let (goal_xyz, goal_yaw, align_yaw, radius) = {
                            let g = self.active_goal.as_ref().unwrap();
                            (
                                g.goal_xyz,
                                g.goal_yaw,
                                g.align_terminal_yaw,
                                g.acceptance_radius_m,
                            )
                        };
                        let mppi_cfg = self.cfg.mppi_config(radius, self.task_speed_limit);
                        let prev_detour_side = self.mppi_local.detour_side();
                        let mppi_outcome = {
                            let mppi_local = &mut self.mppi_local;
                            let local_esdf = &mut self.local_esdf;
                            let ref_path: &[[f64; 3]] = self
                                .active_goal
                                .as_ref()
                                .map(|g| g.reference_path.as_slice())
                                .unwrap_or(&[]);
                            self.scene.with_predicted_grid_view(
                                pos,
                                yaw,
                                &self.geofence,
                                true,
                                mono_s,
                                |view| {
                                    let Some(gv) = view else {
                                        return Mppi3dStepOutcome::Blocked("grid_unavailable");
                                    };
                                    let (z_lo, z_hi) = Mppi3dController::local_z_bounds(
                                        pos,
                                        ref_path,
                                        gv.grid.cylinder_offset(),
                                    );
                                    local_esdf.update_if_needed_for_z_range(
                                        &gv, pos, z_lo, z_hi, map_gen, gf_rev,
                                    );
                                    mppi_local.step(
                                        pos,
                                        yaw,
                                        measured_twist,
                                        ref_path,
                                        goal_xyz,
                                        Some(goal_yaw),
                                        align_yaw,
                                        scan_s,
                                        &mppi_cfg,
                                        &gv,
                                        local_esdf,
                                    )
                                },
                            )
                        };
                        match mppi_outcome {
                            Mppi3dStepOutcome::Command {
                                twist,
                                progress,
                                execution_frozen,
                                yaw_error_rad,
                                local_path,
                                margin_escaping,
                                ..
                            } => {
                                using_mppi = true;
                                mppi_margin_escaping = margin_escaping;
                                self.counters.mppi_steps += 1;
                                if prev_detour_side == 0 && self.mppi_local.detour_side() != 0 {
                                    self.counters.local_detours += 1;
                                }
                                let fresh_plan = self
                                    .active_goal
                                    .as_mut()
                                    .map(|g| {
                                        let was = g.spline_dirty;
                                        g.spline_dirty = false;
                                        was
                                    })
                                    .unwrap_or(false);
                                if fresh_plan {
                                    self.counters.splines_planned += 1;
                                }
                                self.progress = progress as f32;
                                self.tracker.aligning_heading = execution_frozen;
                                self.tracker.last_heading_error_rad = yaw_error_rad;
                                self.execution_state = enums::NavigationExecutionState::FOLLOWING;
                                self.last_local_reason = "mppi_3d_execute".to_owned();
                                if (fresh_plan || mono_s - self.last_local_path_pub_s >= 0.10)
                                    && local_path.len() >= 2
                                {
                                    self.last_local_path_points = local_path.len();
                                    self.last_local_path = local_path.clone();
                                    let _ = local_path_pub
                                        .publish(&build_path_msg(&local_path, &self.map_frame));
                                    self.last_local_path_pub_s = mono_s;
                                }
                                (twist, false, true)
                            }
                            Mppi3dStepOutcome::Reached => {
                                self.counters.goals_reached += 1;
                                self.progress = 1.0;
                                self.tracker.clear();
                                self.scan_local.reset();
                                self.mppi_local.reset();
                                self.clear_global_path(Some(global_path_pub));
                                self.clear_local_path(Some(local_path_pub));
                                self.nav_fsm.reset();
                                self.recovery.reset_history();
                                self.blockage_gate.reset();
                                self.recovery_state = enums::NavigationRecoveryState::IDLE;
                                if let Some(g) = self.active_goal.take() {
                                    self.lifecycle_state = enums::NavigationLifecycle::SUCCESS;
                                    self.execution_state = enums::NavigationExecutionState::REACHED;
                                    self.emit_goal_status(
                                        goal_pub,
                                        &g.task_id,
                                        &g.request_id,
                                        g.goal_epoch,
                                        enums::NavigationGoalState::REACHED,
                                        "reached",
                                    );
                                    if g.from_inspection {
                                        self.inspection_goal_dispatched = false;
                                        self.inspection_exec.on_goal_reached(wall_s);
                                    }
                                }
                                (LtNavTwist::default(), false, false)
                            }
                            Mppi3dStepOutcome::Blocked(reason) => {
                                scan_blocked = true;
                                self.execution_state = enums::NavigationExecutionState::BLOCKED;
                                self.last_local_reason = reason.to_owned();
                                self.clear_local_path(Some(local_path_pub));
                                (LtNavTwist::default(), false, true)
                            }
                        }
                    } else {
                        let mut scan_outcome: Option<ScanStepOutcome> = None;
                        if goal_running && self.cfg.scan_local_enabled {
                            let scan_s = self.scan_clock_s(mono_s);
                            let collision_hit = self.scene.check_scan_spline_collision(
                                &mut self.scan_local,
                                pos,
                                yaw,
                                scan_s,
                                &self.geofence,
                            );
                            if collision_hit.is_some_and(|t| t < 0.25) {
                                self.scan_local.reset();
                                self.clear_local_path(Some(local_path_pub));
                            }
                            let dirty = self
                                .active_goal
                                .as_ref()
                                .is_some_and(|g| g.spline_dirty);
                            let need_plan = dirty
                                || collision_hit.is_some()
                                || (!self.scan_local.has_trajectory()
                                    && self.scan_local.can_replan(scan_s));
                            if need_plan && self.scan_plan_in_flight.is_none() {
                                if let Some(goal_snapshot) = self.active_goal.as_mut().map(|g| {
                                    g.spline_dirty = false;
                                    (
                                        g.goal_epoch,
                                        g.reference_path.clone(),
                                        g.goal_xyz,
                                        g.goal_yaw,
                                        g.align_terminal_yaw,
                                        g.acceptance_radius_m,
                                    )
                                }) {
                                    let (
                                        goal_epoch,
                                        ref_path,
                                        goal_xyz,
                                        goal_yaw,
                                        align_yaw,
                                        radius,
                                    ) = goal_snapshot;
                                    let vmax = self
                                        .task_speed_limit
                                        .filter(|v| v.is_finite() && *v > 0.0)
                                        .map(|v| v.min(self.cfg.max_speed_mps))
                                        .unwrap_or(self.cfg.max_speed_mps)
                                        .clamp(0.15, 2.5);
                                    let amax = self.cfg.max_accel_mps2.clamp(0.25, 4.0);
                                    let handoff = self.scan_local.prepare_handoff_state(
                                        pos,
                                        yaw,
                                        self.measured_twist,
                                        vmax,
                                    );
                                    let grid_snapshot = self.scene.snapshot_scan_grid(
                                        pos,
                                        yaw,
                                        &self.geofence,
                                        mono_s,
                                    );
                                    self.scan_plan_seq = self.scan_plan_seq.wrapping_add(1).max(1);
                                    let job_id = self.scan_plan_seq;
                                    if self.scan_worker.submit(ScanPlanRequest {
                                        job_id,
                                        goal_epoch,
                                        collision_hit,
                                        replan_failures: self.scan_local.replan_failures(),
                                        preferred_side: self.scan_local.detour_side(),
                                        handoff,
                                        pos,
                                        yaw,
                                        measured_body_vel: self.measured_twist,
                                        reference_path: ref_path,
                                        goal_xyz,
                                        goal_yaw: Some(goal_yaw),
                                        align_terminal_yaw: align_yaw,
                                        acceptance_radius_m: radius,
                                        height_tolerance_m: self.cfg.goal_height_tolerance_m,
                                        max_vel: vmax,
                                        max_acc: amax,
                                        submit_s: scan_s,
                                        grid_snapshot,
                                    }) {
                                        self.scan_plan_in_flight = Some(job_id);
                                        self.scan_plan_submitted_at_s = mono_s;
                                        self.scan_local.mark_replan_submitted(scan_s);
                                    }
                                }
                            }
                            if self.scan_local.has_trajectory() {
                                if let Some(goal_xyz) =
                                    self.active_goal.as_ref().map(|g| g.goal_xyz)
                                {
                                    scan_outcome = Some(self.scan_local.step(
                                        pos,
                                        yaw,
                                        goal_xyz,
                                        scan_s,
                                        &self.cfg,
                                        self.task_speed_limit,
                                    ));
                                }
                            }
                        }

                        match scan_outcome {
                            Some(ScanStepOutcome::Command {
                                twist,
                                progress,
                                execution_frozen,
                                yaw_error_rad,
                                needs_replan,
                            }) => {
                                using_scan_spline = true;
                                self.progress = progress;
                                self.tracker.aligning_heading = execution_frozen;
                                self.tracker.last_heading_error_rad = yaw_error_rad;
                                self.execution_state = enums::NavigationExecutionState::FOLLOWING;
                                let scan_s = self.scan_clock_s(mono_s);
                                if needs_replan && self.scan_local.can_replan(scan_s) {
                                    if let Some(g) = self.active_goal.as_mut() {
                                        g.spline_dirty = true;
                                    }
                                }
                                // Stream the remaining spline tail at 10 Hz so the UI tracks real-time progress.
                                if mono_s - self.last_local_path_pub_s >= 0.10 {
                                    let rem_path = self.scan_local.sample_remaining_path();
                                    if rem_path.len() >= 2 {
                                        self.last_local_path_points = rem_path.len();
                                        self.last_local_path = rem_path.clone();
                                        let _ = local_path_pub
                                            .publish(&build_path_msg(&rem_path, &self.map_frame));
                                        self.last_local_path_pub_s = mono_s;
                                    }
                                }
                                (twist, false, true)
                            }
                            Some(ScanStepOutcome::Reached) => {
                                self.counters.goals_reached += 1;
                                self.progress = 1.0;
                                self.tracker.clear();
                                self.scan_local.reset();
                                self.mppi_local.reset();
                                self.clear_global_path(Some(global_path_pub));
                                self.clear_local_path(Some(local_path_pub));
                                self.nav_fsm.reset();
                                self.recovery.reset_history();
                                self.blockage_gate.reset();
                                self.recovery_state = enums::NavigationRecoveryState::IDLE;
                                if let Some(g) = self.active_goal.take() {
                                    self.lifecycle_state = enums::NavigationLifecycle::SUCCESS;
                                    self.execution_state = enums::NavigationExecutionState::REACHED;
                                    self.emit_goal_status(
                                        goal_pub,
                                        &g.task_id,
                                        &g.request_id,
                                        g.goal_epoch,
                                        enums::NavigationGoalState::REACHED,
                                        "reached",
                                    );
                                    if g.from_inspection {
                                        self.inspection_goal_dispatched = false;
                                        self.inspection_exec.on_goal_reached(wall_s);
                                    }
                                }
                                (LtNavTwist::default(), false, false)
                            }
                            Some(ScanStepOutcome::NoSpline) | None => {
                                let near_goal_terminal = goal_running
                                    && self.cfg.scan_local_enabled
                                    && self.active_goal.as_ref().is_some_and(|g| {
                                        (g.goal_xyz[0] - pos[0]).hypot(g.goal_xyz[1] - pos[1])
                                            < 0.35
                                            && (g.goal_xyz[2] - pos[2]).abs()
                                                <= self.cfg.goal_height_tolerance_m
                                    });
                                if goal_running
                                    && self.cfg.scan_local_enabled
                                    && self.scan_plan_in_flight.is_some()
                                    && self.last_local_reason != "goal_z_mismatch"
                                    && (mono_s - self.scan_plan_submitted_at_s) < 0.5
                                {
                                    awaiting_scan = true;
                                    (LtNavTwist::default(), false, false)
                                } else if goal_running
                                    && self.cfg.scan_local_enabled
                                    && !near_goal_terminal
                                {
                                    scan_blocked = true;
                                    self.execution_state = enums::NavigationExecutionState::BLOCKED;
                                    if self.last_local_reason.is_empty()
                                        || self.last_local_reason == "scan_execute_trajectory"
                                    {
                                        self.last_local_reason = "local_blocked".to_owned();
                                    }
                                    (LtNavTwist::default(), false, true)
                                } else {
                                    self.tracker.project_cursor(pos, self.cfg.waypoint_reached_m);
                                    // Proactive 3D local obstacle detour before braking to a stop.
                                    if goal_running
                                        && !self.cfg.scan_local_enabled
                                        && self.scene.path_segment_blocked(
                                            pos,
                                            yaw,
                                            &self.tracker.waypoints,
                                            self.tracker.cursor,
                                            1.6,
                                            &self.geofence,
                                        )
                                    {
                                        let _ =
                                            self.try_local_3d_detour(pos, yaw, mono_s, local_path_pub);
                                    }
                                    match self.tracker.step(pos, yaw, &self.cfg, self.task_speed_limit)
                                    {
                                        TrackOutcome::Follow { twist, progress } => {
                                            self.progress = progress;
                                            self.execution_state =
                                                enums::NavigationExecutionState::FOLLOWING;
                                            (twist, false, true)
                                        }
                                        TrackOutcome::Reached => {
                                            self.counters.goals_reached += 1;
                                            self.progress = 1.0;
                                            self.tracker.clear();
                                            self.scan_local.reset();
                                            self.mppi_local.reset();
                                            self.clear_global_path(Some(global_path_pub));
                                            self.clear_local_path(Some(local_path_pub));
                                            self.nav_fsm.reset();
                                            self.recovery.reset_history();
                                            self.blockage_gate.reset();
                                            self.recovery_state = enums::NavigationRecoveryState::IDLE;
                                            if let Some(g) = self.active_goal.take() {
                                                self.lifecycle_state =
                                                    enums::NavigationLifecycle::SUCCESS;
                                                self.execution_state =
                                                    enums::NavigationExecutionState::REACHED;
                                                self.emit_goal_status(
                                                    goal_pub,
                                                    &g.task_id,
                                                    &g.request_id,
                                                    g.goal_epoch,
                                                    enums::NavigationGoalState::REACHED,
                                                    "reached",
                                                );
                                                if g.from_inspection {
                                                    self.inspection_goal_dispatched = false;
                                                    self.inspection_exec.on_goal_reached(wall_s);
                                                }
                                            } else if let Some(seg) = self.active_segment.take() {
                                                self.lifecycle_state =
                                                    enums::NavigationLifecycle::SUCCESS;
                                                self.execution_state =
                                                    enums::NavigationExecutionState::REACHED;
                                                let _ = seg_status_pub.publish(
                                                    &msg::ExplorationSegmentStatus {
                                                        header: now_header("map"),
                                                        request_id: seg.request_id,
                                                        state: SEGMENT_STATE_REACHED,
                                                        session_id: seg.session_id,
                                                        reset_epoch: seg.reset_epoch,
                                                        generation: seg.generation,
                                                        live: seg.live,
                                                        reason: "reached".to_owned(),
                                                    },
                                                );
                                            }
                                            (LtNavTwist::default(), false, false)
                                        }
                                    }
                                }
                            }
                        }
                    }
                } else {
                    (LtNavTwist::default(), false, false)
                }
            } else {
                (LtNavTwist::default(), false, false)
            }
        };

        AutonomyStepResult {
            raw_cmd,
            is_autonomy_path,
            recovery_escaping,
            recovery_active,
            using_scan_spline,
            using_mppi,
            mppi_margin_escaping,
            awaiting_scan,
            scan_blocked,
            gate_blocked,
        }
    }
}
