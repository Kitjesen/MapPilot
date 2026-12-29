use super::*;

pub(super) struct AutonomyStepResult {
    pub(super) raw_cmd: LtNavTwist,
    pub(super) is_autonomy_path: bool,
    pub(super) recovery_escaping: bool,
    pub(super) recovery_active: bool,
    pub(super) using_mppi: bool,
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
        let mut using_mppi = false;
        let mut scan_blocked = false;
        let mut gate_blocked = false;

        let (raw_cmd, is_autonomy_path) = {
            self.teleop_avoid.reset();
            self.teleop_detour_path_active = false;
            self.authority_label = "autonomy".to_owned();
            self.last_teleop_cmd = LtNavTwist::default();
            let (gate_ready, gate_reason, _) = self.evaluate_gate(mono_s);
            if !gate_ready {
                if self.active_goal.is_some() {
                    self.hold_reason = gate_reason.to_owned();
                    gate_blocked = true;
                }
                self.smoother.reset();
                (LtNavTwist::default(), false)
            } else if let Some((pos, yaw)) = self.pose {
                let active_running = self
                    .active_goal
                    .as_ref()
                    .is_some_and(|g| !g.paused && !g.planning);
                // Route hard TF-teleport and post-takeover replans through NavFsm so `nav_fsm`
                // stays the single owner of `replan_in_flight`.
                let trigger_jump_replan = self.replan_after_jump
                    && active_running
                    && !self.nav_fsm.snapshot().replan_in_flight;
                if trigger_jump_replan || (self.replan_after_jump && self.active_goal.is_none()) {
                    self.replan_after_jump = false;
                }
                if trigger_jump_replan || takeover_ended {
                    self.soft_replan_after_align = false;
                    self.mppi_local.reset();
                    self.clear_local_path(Some(local_path_pub));
                    self.blockage_gate.reset();
                    self.smoother.reset();
                    self.recovery.reset_history();
                    if takeover_ended && self.hold_reason != "estop_latched" {
                        self.hold_reason.clear();
                    }
                    if trigger_jump_replan
                        || (takeover_ended && self.has_valid_static_map() && active_running)
                    {
                        if let Some(fsm_goal) =
                            self.active_goal.as_ref().map(|g| self.fsm_goal_for(g))
                        {
                            let arm_dec = self.nav_fsm.arm_replan(&fsm_goal, mono_s, true, 0.0);
                            self.apply_fsm_decision(
                                &arm_dec,
                                pos,
                                yaw,
                                mono_s,
                                goal_pub,
                                local_path_pub,
                                seg_status_pub,
                            );
                        }
                    }
                } else if self.soft_replan_after_align {
                    if self.active_goal.is_none() {
                        self.soft_replan_after_align = false;
                    } else if active_running {
                        self.soft_replan_after_align = false;
                        // Moderate periodic map alignment: refresh global route asynchronously
                        // without wiping MPPI state or interrupting motion.
                        let _ = self.submit_background_replan(pos, yaw, mono_s);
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
                    self.apply_fsm_decision(
                        &tick_dec,
                        pos,
                        yaw,
                        mono_s,
                        goal_pub,
                        local_path_pub,
                        seg_status_pub,
                    );
                }

                let goal_running = self
                    .active_goal
                    .as_ref()
                    .is_some_and(|g| !g.paused && !g.planning);

                if goal_running && self.nav_fsm.recovering() {
                    let on_stair = self.on_steep_stair(pos);
                    if self.goal_reached_in_recovery(pos, yaw, on_stair) {
                        self.finish_goal_reached(
                            wall_s,
                            goal_pub,
                            global_path_pub,
                            local_path_pub,
                            seg_status_pub,
                        );
                        (LtNavTwist::default(), false)
                    } else {
                        // Deterministic two-phase 3D RotateRecovery (turn-first + quadruped escape).
                        let support_h = self.cfg.effective_support_height_m();
                        self.recovery.set_goal_hint(
                            self.active_goal
                                .as_ref()
                                .map(|g| recovery_goal_hint(g, pos)),
                        );
                        let max_yaw = self.cfg.max_yaw_rate_rad_s;
                        // Task limits can change mid-recovery. Select an executable leg
                        // before the final safety gate caps the command.
                        let speed_lim = self.autonomy_speed_limit();
                        let motion = self.cfg.mppi_config(self.cfg.goal_reached_m, speed_lim);
                        self.recovery
                            .set_drive(&motion.actuator, motion.max_lateral_mps);
                        let limit = self.cfg.base_safety_config(false, speed_lim);
                        let max_lin = self
                            .cfg
                            .recovery_translation_speed_mps
                            .min(limit.max_speed_mps);
                        let step = self.scene.with_recovery_view(
                            pos,
                            yaw,
                            &self.geofence,
                            self.recovery.needs_hit_bounds(),
                            mono_s,
                            |view| {
                                self.recovery.step_with_context(
                                    view.as_ref(),
                                    pos,
                                    yaw,
                                    max_yaw,
                                    mono_s,
                                    max_lin,
                                    support_h,
                                    on_stair,
                                )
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
                            (step.cmd, false)
                        } else {
                            let reason =
                                cstr_str(recovery_reason_cstr(step.reason_code)).to_owned();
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
                                    self.nav_fsm.record_blockage_at(
                                        &trig_id,
                                        None,
                                        None,
                                        0,
                                        pos,
                                        self.cfg.collision_cylinder_radius_m,
                                        self.cfg.collision_cylinder_offset_m,
                                        mono_s,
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
                                        seg_status_pub,
                                    );
                                }
                            } else {
                                self.fail_active_goal(
                                    &reason,
                                    SEGMENT_STATE_FAILED,
                                    goal_pub,
                                    seg_status_pub,
                                );
                            }
                            (LtNavTwist::default(), false)
                        }
                    }
                } else if goal_running && self.route.has_path() {
                    let grid_blocked = self
                        .active_goal
                        .as_ref()
                        .is_some_and(|g| g.grid_blocked_since_s.is_some());
                    // Hold zero during post-failure FSM backoff or while waiting out a
                    // blocked execution-grid patience window so the robot never drives into
                    // a newly detected high-risk terrain barrier.
                    if self.nav_fsm.snapshot().backoff_pending || grid_blocked {
                        if grid_blocked {
                            self.hold_reason = "execution_grid_blocked".to_owned();
                            self.execution_state = enums::NavigationExecutionState::BLOCKED;
                            self.smoother.reset();
                            self.mppi_local.reset_shaper();
                        }
                        (LtNavTwist::default(), false)
                    } else {
                        self.advance_via_milestones(pos);
                        let scan_s = self.scan_clock_s(mono_s);
                        self.scene.ensure_initialized(pos);
                        let map_gen = self.scene.generation();
                        let gf_rev = self.geofence.no_go_revision();
                        let measured_twist = self.measured_twist;
                        let speed_lim = self.autonomy_speed_limit();
                        let loc_unc = self.loc_gate.pose_uncertainty_m(mono_s);
                        let prev_detour_side = self.mppi_local.detour_side();
                        let (ref_path, goal_xyz, goal_yaw, align_yaw, radius, via_active) = {
                            let g = self.active_goal.as_ref().unwrap();
                            let (slice, eff_goal, via_active) = g.active_mppi_window(pos);
                            if via_active {
                                (slice, eff_goal, None, false, g.acceptance_radius_m, true)
                            } else {
                                (
                                    slice,
                                    g.goal_xyz,
                                    g.segment.is_none().then_some(g.goal_yaw),
                                    g.align_terminal_yaw,
                                    g.acceptance_radius_m,
                                    false,
                                )
                            }
                        };
                        let mut mppi_cfg = self.cfg.mppi_config(radius, speed_lim);
                        mppi_cfg.loc_uncertainty_m = loc_unc;
                        let mppi_outcome = {
                            let mppi_local = &mut self.mppi_local;
                            let local_esdf = &mut self.local_esdf;
                            let geofence = &self.geofence;
                            self.scene.with_predicted_grid_view(
                                pos,
                                yaw,
                                geofence,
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
                                        goal_yaw,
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
                                ..
                            } => {
                                using_mppi = true;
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
                                self.route.aligning_heading = execution_frozen;
                                self.route.last_heading_error_rad = yaw_error_rad;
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
                                (twist, true)
                            }
                            Mppi3dStepOutcome::Reached => {
                                if via_active {
                                    // Never complete the chunk while intermediate via-waypoints remain.
                                    self.force_advance_next_via();
                                } else {
                                    self.finish_goal_reached(
                                        wall_s,
                                        goal_pub,
                                        global_path_pub,
                                        local_path_pub,
                                        seg_status_pub,
                                    );
                                }
                                (LtNavTwist::default(), false)
                            }
                            Mppi3dStepOutcome::Blocked(reason) => {
                                scan_blocked = true;
                                self.execution_state = enums::NavigationExecutionState::BLOCKED;
                                self.last_local_reason = reason.to_owned();
                                self.clear_local_path(Some(local_path_pub));
                                (LtNavTwist::default(), true)
                            }
                        }
                    }
                } else {
                    (LtNavTwist::default(), false)
                }
            } else {
                (LtNavTwist::default(), false)
            }
        };

        AutonomyStepResult {
            raw_cmd,
            is_autonomy_path,
            recovery_escaping,
            recovery_active,
            using_mppi,
            scan_blocked,
            gate_blocked,
        }
    }
}
