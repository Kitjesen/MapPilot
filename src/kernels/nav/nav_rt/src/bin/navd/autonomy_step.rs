use super::*;

#[derive(Default)]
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
    pub(super) fn step_autonomy_motion(
        &mut self,
        wall_s: f64,
        mono_s: f64,
        takeover_ended: bool,
        pubs: &NavdPubs,
    ) -> AutonomyStepResult {
        let mut res = AutonomyStepResult::default();
        self.teleop_avoid.reset();
        self.meta.teleop_detour_path_active = false;
        self.meta.authority_label = "autonomy".to_owned();
        self.meta.last_teleop_cmd = LtNavTwist::default();
        let (gate_ready, gate_reason, _) = self.evaluate_gate(mono_s);
        if !gate_ready {
            if self.active_goal.is_some() {
                self.hold_reason = gate_reason.to_owned();
                res.gate_blocked = true;
            }
            self.smoother.reset();
            return res;
        }
        let Some((pos, yaw)) = self.pose else { return res };
        let active_running = self.active_goal.as_ref().is_some_and(|g| !g.paused && !g.planning);
        let trigger_jump_replan = self.replan_after_jump && active_running && !self.nav_fsm.replan_in_flight();
        if trigger_jump_replan || (self.replan_after_jump && self.active_goal.is_none()) {
            self.replan_after_jump = false;
        }
        if trigger_jump_replan || takeover_ended {
            self.soft_replan_after_align = false;
            self.mppi_local.reset();
            self.clear_local_path(Some(pubs));
            self.blockage_gate.reset();
            self.smoother.reset();
            self.recovery.reset_history();
            if takeover_ended && self.hold_reason != "estop_latched" { self.hold_reason.clear(); }
            if trigger_jump_replan || (takeover_ended && self.has_valid_static_map() && active_running) {
                if let Some(fsm_goal) = self.active_goal.as_ref().map(|g| self.fsm_goal_for(g)) {
                    let arm_dec = self.nav_fsm.arm_replan(&fsm_goal, mono_s, true, 0.0);
                    self.apply_fsm_decision(&arm_dec, pos, yaw, mono_s, pubs);
                }
            }
        } else if self.soft_replan_after_align {
            if self.active_goal.is_none() {
                self.soft_replan_after_align = false;
            } else if active_running {
                self.soft_replan_after_align = false;
                let _ = self.submit_background_replan(pos, yaw, mono_s);
            }
        }
        if let Some(fsm_goal) = self.active_goal.as_ref().filter(|g| !g.paused && !g.planning).map(|g| self.fsm_goal_for(g)) {
            let tick_dec = self.nav_fsm.tick_planning(&fsm_goal, mono_s);
            self.apply_fsm_decision(&tick_dec, pos, yaw, mono_s, pubs);
        }

        let goal_running = self.active_goal.as_ref().is_some_and(|g| !g.paused && !g.planning);
        if goal_running && self.nav_fsm.recovering() {
            let on_stair = self.on_steep_stair(pos);
            if self.goal_reached_in_recovery(pos, yaw, on_stair) {
                self.finish_goal_reached(wall_s, pubs);
                return res;
            }
            let support_h = self.cfg.effective_support_height_m();
            self.recovery.set_goal_hint(self.active_goal.as_ref().map(|g| recovery_goal_hint(g, pos)));
            let max_yaw = self.cfg.max_yaw_rate_rad_s;
            let speed_lim = self.autonomy_speed_limit();
            let motion = self.cfg.mppi_config(self.cfg.goal_reached_m, speed_lim);
            self.recovery.set_drive(&motion.actuator, motion.max_lateral_mps);
            let max_lin = self.cfg.recovery_translation_speed_mps.min(self.cfg.base_safety_config(false, speed_lim).max_speed_mps);
            let step = self.scene.with_predicted_grid_view(pos, yaw, &self.geofence, true, mono_s, |view| {
                self.recovery.step_with_context(view.as_ref(), pos, yaw, max_yaw, mono_s, max_lin, support_h, on_stair)
            });
            if step.status == LT_RECOVERY_STATUS_RUNNING {
                res.recovery_active = true;
                res.recovery_escaping = step.phase == LT_RECOVERY_PHASE_ESCAPE_TRANSLATE;
                self.lifecycle_state = enums::NavigationLifecycle::RECOVERING;
                self.recovery_state = enums::NavigationRecoveryState::ACTIVE;
                self.execution_state = enums::NavigationExecutionState::BLOCKED;
                self.hold_reason = cstr_str(recovery_reason_cstr(step.reason_code)).to_owned();
                res.raw_cmd = step.cmd;
                return res;
            }
            let reason = cstr_str(recovery_reason_cstr(step.reason_code)).to_owned();
            let hand_back = step.status == LT_RECOVERY_STATUS_DONE
                || step.status == LT_RECOVERY_STATUS_TIMEOUT
                || (step.status == LT_RECOVERY_STATUS_BLOCKED
                    && matches!(step.reason_code, LT_RECOVERY_REASON_TURN_BLOCKED | LT_RECOVERY_REASON_SURROUNDED_BLOCKED));
            self.recovery_state = if step.status == LT_RECOVERY_STATUS_DONE {
                enums::NavigationRecoveryState::SUCCEEDED
            } else {
                enums::NavigationRecoveryState::FAILED
            };
            if hand_back {
                if let Some((fsm_goal, trig_id)) = self.active_goal.as_ref().map(|g| (self.fsm_goal_for(g), self.fsm_trigger_id_for(g))) {
                    self.prune_cleared_fsm_blockages(mono_s, None, true);
                    self.nav_fsm.record_blockage_at(
                        &trig_id, None, None, 0, pos,
                        self.cfg.collision_cylinder_radius_m, self.cfg.collision_cylinder_offset_m, mono_s,
                    );
                    let dec = self.nav_fsm.on_trigger(&fsm_goal, LT_TRIGGER_RECOVERY_DONE, Some(pos), mono_s, true, &reason);
                    self.apply_fsm_decision(&dec, pos, yaw, mono_s, pubs);
                }
            } else {
                self.fail_active_goal(&reason, SEGMENT_STATE_FAILED, pubs);
            }
            return res;
        }
        if !(goal_running && self.route.has_path()) {
            return res;
        }

        let grid_blocked = self.active_goal.as_ref().is_some_and(|g| g.grid_blocked_since_s.is_some());
        if self.nav_fsm.backoff_pending(mono_s) || grid_blocked {
            if grid_blocked {
                self.hold_reason = "execution_grid_blocked".to_owned();
                self.execution_state = enums::NavigationExecutionState::BLOCKED;
                self.smoother.reset();
                self.mppi_local.reset_shaper();
            }
            return res;
        }
        self.advance_via_milestones(pos);
        let scan_s = self.scan_clock_s(mono_s);
        self.scene.ensure_initialized(pos);
        let (map_gen, gf_rev) = (self.scene.generation(), self.geofence.no_go_revision());
        let (measured_twist, speed_lim, loc_unc) =
            (self.measured_twist, self.autonomy_speed_limit(), self.loc_gate.pose_uncertainty_m(mono_s));
        let prev_detour_side = self.mppi_local.detour_side();
        let (ref_path, goal_xyz, goal_yaw, align_yaw, radius, via_active) = {
            let g = self.active_goal.as_ref().unwrap();
            let (slice, eff_goal, via_active) = g.active_mppi_window(pos);
            if via_active {
                (slice, eff_goal, None, false, g.acceptance_radius_m, true)
            } else {
                (slice, g.goal_xyz, g.segment.is_none().then_some(g.goal_yaw), g.align_terminal_yaw, g.acceptance_radius_m, false)
            }
        };
        let mut mppi_cfg = self.cfg.mppi_config(radius, speed_lim);
        mppi_cfg.loc_uncertainty_m = loc_unc;
        let mppi_outcome = {
            let (mppi_local, local_esdf, geofence) = (&mut self.mppi_local, &mut self.local_esdf, &self.geofence);
            self.scene.with_predicted_grid_view(pos, yaw, geofence, true, mono_s, |view| {
                let Some(gv) = view else { return Mppi3dStepOutcome::Blocked("grid_unavailable") };
                let (z_lo, z_hi) = Mppi3dController::local_z_bounds(pos, ref_path, gv.grid.cylinder_offset());
                local_esdf.update_if_needed_for_z_range(&gv, pos, z_lo, z_hi, map_gen, gf_rev);
                mppi_local.step(
                    pos, yaw, measured_twist, ref_path, goal_xyz, goal_yaw, align_yaw, scan_s, &mppi_cfg, &gv, local_esdf,
                )
            })
        };
        match mppi_outcome {
            Mppi3dStepOutcome::Command { twist, progress, execution_frozen, yaw_error_rad, local_path, .. } => {
                res.using_mppi = true;
                res.is_autonomy_path = true;
                res.raw_cmd = twist;
                self.counters.mppi_steps += 1;
                if prev_detour_side == 0 && self.mppi_local.detour_side() != 0 {
                    self.counters.local_detours += 1;
                }
                let fresh_plan = self.active_goal.as_mut().is_some_and(|g| std::mem::replace(&mut g.spline_dirty, false));
                if fresh_plan { self.counters.splines_planned += 1; }
                self.meta.progress = progress as f32;
                self.route.aligning_heading = execution_frozen;
                self.route.last_heading_error_rad = yaw_error_rad;
                self.execution_state = enums::NavigationExecutionState::FOLLOWING;
                self.meta.last_local_reason = "mppi_3d_execute".to_owned();
                if (fresh_plan || mono_s - self.meta.last_local_path_pub_s >= 0.10) && local_path.len() >= 2 {
                    self.meta.last_local_path = local_path.clone();
                    let _ = pubs.local_path_pub.publish(&build_path_msg(&local_path, &self.map_frame));
                    self.meta.last_local_path_pub_s = mono_s;
                }
            }
            Mppi3dStepOutcome::Reached => {
                if via_active { self.force_advance_next_via(); } else { self.finish_goal_reached(wall_s, pubs); }
            }
            Mppi3dStepOutcome::Blocked(reason) => {
                res.scan_blocked = true;
                res.is_autonomy_path = true;
                self.execution_state = enums::NavigationExecutionState::BLOCKED;
                self.meta.last_local_reason = reason.to_owned();
                self.clear_local_path(Some(pubs));
            }
        }
        res
    }
}
