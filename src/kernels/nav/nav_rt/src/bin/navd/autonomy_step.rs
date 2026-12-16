use super::*;

pub(super) struct AutonomyStepResult {
    pub(super) raw_cmd: LtNavTwist,
    pub(super) is_autonomy_path: bool,
    pub(super) recovery_escaping: bool,
    pub(super) recovery_active: bool,
    pub(super) using_mppi: bool,
    pub(super) mppi_margin_escaping: bool,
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
        let mut mppi_margin_escaping = false;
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
                    self.mppi_local.reset();
                    self.clear_local_path(Some(local_path_pub));
                    self.blockage_gate.reset();
                    self.proactive_replan.reset();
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
                    match tick_dec.action {
                        LT_NAV_ACTION_START_REPLAN => {
                            self.submit_goal_replan(pos, yaw, mono_s, goal_pub, local_path_pub);
                        }
                        LT_NAV_ACTION_CANCEL => {
                            let reason = if tick_dec.reason.is_empty() {
                                "fsm_cancelled"
                            } else {
                                &tick_dec.reason
                            };
                            self.cancel_active_goal(reason, goal_pub);
                            self.cancel_active_waypoint_mission(reason);
                        }
                        LT_NAV_ACTION_FAIL => {
                            self.counters.plans_failed += 1;
                            self.fail_active_goal(&tick_dec.reason, goal_pub);
                        }
                        _ => {}
                    }
                }

                let goal_running = self
                    .active_goal
                    .as_ref()
                    .is_some_and(|g| !g.paused && !g.planning);
                let seg_running = self.active_segment.is_some();

                if goal_running && self.nav_fsm.recovering() {
                    let reached_in_recovery = self.active_goal.as_ref().is_some_and(|g| {
                        if g.has_unreached_via() {
                            return false;
                        }
                        let d_xy = (g.goal_xyz[0] - pos[0]).hypot(g.goal_xyz[1] - pos[1]);
                        let d_z = (g.goal_xyz[2] - pos[2]).abs();
                        let on_stair = ref_route_on_stair(pos, &g.reference_path_flat);
                        let eff_rad = if on_stair {
                            g.acceptance_radius_m.min(0.18)
                        } else {
                            g.acceptance_radius_m
                        };
                        let eff_h_tol = if on_stair {
                            self.cfg.goal_height_tolerance_m.min(0.10)
                        } else {
                            self.cfg.goal_height_tolerance_m
                        };
                        let yaw_ok = !g.align_terminal_yaw
                            || normalize_angle(g.goal_yaw - yaw).abs() <= 0.15;
                        d_xy <= eff_rad && d_z <= eff_h_tol && yaw_ok
                    });
                    if reached_in_recovery {
                        self.finish_goal_reached(wall_s, goal_pub, global_path_pub, local_path_pub);
                        (LtNavTwist::default(), false, false)
                    } else {
                    // Deterministic two-phase 3D RotateRecovery (turn-first + quadruped escape).
                    let on_stair = self
                        .active_goal
                        .as_ref()
                        .is_some_and(|g| ref_route_on_stair(pos, &g.reference_path_flat));
                    let support_h = self.cfg.effective_support_height_m();
                    self.recovery
                        .set_goal_hint(self.active_goal.as_ref().map(|g| recovery_goal_hint(g, pos)));
                    let max_yaw = self.cfg.max_yaw_rate_rad_s;
                    // Task limits can change mid-recovery. Select an executable leg
                    // before the final safety gate caps the command.
                    let speed_lim = self.autonomy_speed_limit_at(mono_s);
                    let motion = self.cfg.mppi_config(self.cfg.goal_reached_m, speed_lim);
                    self.recovery.set_drive(&motion.actuator, motion.max_lateral_mps);
                    let limit = self.cfg.base_safety_config(false, speed_lim);
                    let max_lin = self.cfg.recovery_translation_speed_mps.min(limit.max_speed_mps);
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
                    } else {
                        if goal_running {
                            self.advance_via_milestones(pos);
                        }
                        let scan_s = self.scan_clock_s(mono_s);
                        self.scene.ensure_initialized(pos);
                        let map_gen = self.scene.generation();
                        let gf_rev = self.geofence.no_go_revision();
                        let measured_twist = self.measured_twist;
                        let (goal_xyz, goal_yaw, align_yaw, radius, via_active) = if goal_running {
                            let g = self.active_goal.as_ref().unwrap();
                            let (_, eff_goal, via_active) = g.active_mppi_window(pos);
                            if via_active {
                                (eff_goal, None, false, g.acceptance_radius_m, true)
                            } else {
                                (
                                    g.goal_xyz,
                                    Some(g.goal_yaw),
                                    g.align_terminal_yaw,
                                    g.acceptance_radius_m,
                                    false,
                                )
                            }
                        } else {
                            let seg_goal = self.tracker.waypoints.last().copied().unwrap_or(pos);
                            (seg_goal, None, false, self.tracker.acceptance_radius_m, false)
                        };
                        let mut mppi_cfg = self.cfg.mppi_config(radius, self.autonomy_speed_limit_at(mono_s));
                        mppi_cfg.loc_uncertainty_m = self.loc_gate.pose_uncertainty_m(mono_s);
                        let prev_detour_side = self.mppi_local.detour_side();
                        let mppi_outcome = {
                            let mppi_local = &mut self.mppi_local;
                            let local_esdf = &mut self.local_esdf;
                            let ref_path: &[[f64; 3]] = if goal_running {
                                self.active_goal
                                    .as_ref()
                                    .map(|g| g.active_mppi_window(pos).0)
                                    .unwrap_or(&[])
                            } else {
                                self.tracker.waypoints.as_slice()
                            };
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
                                margin_escaping,
                                ..
                            } => {
                                using_mppi = true;
                                mppi_margin_escaping = margin_escaping;
                                self.counters.mppi_steps += 1;
                                if prev_detour_side == 0 && self.mppi_local.detour_side() != 0 {
                                    self.counters.local_detours += 1;
                                }
                                if let Some(seg) = self.active_segment.as_mut() {
                                    seg.blocked_since_s = None;
                                }
                                let fresh_plan = if goal_running {
                                    self.active_goal
                                        .as_mut()
                                        .map(|g| {
                                            let was = g.spline_dirty;
                                            g.spline_dirty = false;
                                            was
                                        })
                                        .unwrap_or(false)
                                } else {
                                    false
                                };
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
                                if goal_running && via_active {
                                    // Never complete the chunk while intermediate via-waypoints remain.
                                    self.force_advance_next_via();
                                } else if goal_running {
                                    self.finish_goal_reached(
                                        wall_s,
                                        goal_pub,
                                        global_path_pub,
                                        local_path_pub,
                                    );
                                } else if let Some(seg) = self.active_segment.take() {
                                    self.lifecycle_state = enums::NavigationLifecycle::SUCCESS;
                                    self.execution_state =
                                        enums::NavigationExecutionState::REACHED;
                                    self.clear_local_path(Some(local_path_pub));
                                    let _ = seg_status_pub.publish(&msg::ExplorationSegmentStatus {
                                        header: now_header("map"),
                                        request_id: seg.request_id,
                                        state: SEGMENT_STATE_REACHED,
                                        session_id: seg.session_id,
                                        reset_epoch: seg.reset_epoch,
                                        generation: seg.generation,
                                        live: seg.live,
                                        reason: "reached".to_owned(),
                                    });
                                }
                                (LtNavTwist::default(), false, false)
                            }
                            Mppi3dStepOutcome::Blocked(reason) => {
                                scan_blocked = true;
                                self.execution_state = enums::NavigationExecutionState::BLOCKED;
                                self.last_local_reason = reason.to_owned();
                                self.clear_local_path(Some(local_path_pub));
                                if !goal_running {
                                    let timed_out = if let Some(seg) = self.active_segment.as_mut() {
                                        let since = *seg.blocked_since_s.get_or_insert(mono_s);
                                        mono_s - since
                                            >= self.cfg.local_block_replan_timeout_s.max(1.0)
                                    } else {
                                        false
                                    };
                                    if timed_out {
                                        self.cancel_active_segment(
                                            "segment_blocked",
                                            SEGMENT_STATE_FAILED,
                                            seg_status_pub,
                                        );
                                        self.lifecycle_state = enums::NavigationLifecycle::FAILED;
                                        self.planning_state =
                                            enums::NavigationPlanningState::FAILED;
                                        self.execution_state =
                                            enums::NavigationExecutionState::IDLE;
                                        self.failure_code = "segment_blocked".to_owned();
                                    }
                                }
                                (LtNavTwist::default(), false, true)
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
            using_mppi,
            mppi_margin_escaping,
            scan_blocked,
            gate_blocked,
        }
    }
}
