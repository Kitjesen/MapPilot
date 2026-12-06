//! Blockage gate escalation, MPPI/SCAN/teleop_avoid control arbitration, and safety evaluation.

use super::*;

impl NavdRuntime {
    pub(super) fn step_blockage_gate(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        raw_cmd: LtNavTwist,
        scan_blocked: bool,
        blocked_linear: bool,
        measured_valid: bool,
        awaiting_scan: bool,
    ) -> LtNavBlockageGateOutput {
        let fallback_flat;
        let ref_flat: &[f64] = match self
            .active_goal
            .as_ref()
            .filter(|g| !g.reference_path_flat.is_empty())
        {
            Some(g) => g.reference_path_flat.as_slice(),
            None => {
                fallback_flat = self.tracker.waypoints_flat_xyz();
                fallback_flat.as_slice()
            }
        };

        // When SCAN spline failed while aiming behind the robot and in-place
        // rotation is blocked in both directions, escalate directly as turn-blocked
        // stop without synthesizing yaw or stamping a fake blocked_region onto a clear aisle.
        let ref_turn_err = if scan_blocked && linear_speed(raw_cmd) <= 1e-6 {
            self.active_goal.as_ref().and_then(|g| {
                let target = g
                    .reference_path
                    .iter()
                    .copied()
                    .find(|p| (p[0] - pos[0]).hypot(p[1] - pos[1]) >= 0.15)
                    .unwrap_or(g.goal_xyz);
                let dx = target[0] - pos[0];
                let dy = target[1] - pos[1];
                if dx.hypot(dy) <= 0.05 {
                    return None;
                }
                let err = normalize_angle(dy.atan2(dx) - yaw);
                (err.abs() > self.cfg.heading_align_enter_rad).then_some(err)
            })
        } else {
            None
        };

        let on_stair = ref_route_on_stair(pos, ref_flat);
        let voxel_resolution = self.scene.voxel_resolution();
        let prediction_count = self.scene.predicted_volume_count() as u64;
        self.scene
            .with_predicted_grid_view(pos, yaw, &self.geofence, false, mono_s, |view| {
                let initial_turn_blocked = ref_turn_err.is_some()
                    && view.as_ref().is_some_and(|g| {
                        !g.turn_clear(pos, yaw, yaw + 1.58)
                            && !g.turn_clear(pos, yaw, yaw - 1.58)
                    });
                let gate_err = if initial_turn_blocked {
                    ref_turn_err.unwrap_or(self.tracker.last_heading_error_rad)
                } else {
                    self.tracker.last_heading_error_rad
                };
                let heading_thr = if self.tracker.aligning_heading {
                    self.cfg
                        .heading_align_exit_rad
                        .clamp(0.15, self.cfg.heading_align_enter_rad)
                } else {
                    self.cfg.heading_align_enter_rad
                };
                let gate_in = LtNavBlockageGateInput {
                    timestamp_s: mono_s,
                    local_block_replan_timeout_s: self.cfg.local_block_replan_timeout_s,
                    recovery_check_step: 0.25,
                    heading_error_threshold: heading_thr,
                    direction_error: gate_err,
                    heading_error_rad: gate_err,
                    robot_pos: pos,
                    robot_yaw: yaw,
                    cmd_vx: raw_cmd.vx,
                    cmd_vy: raw_cmd.vy,
                    cmd_wz: raw_cmd.wz,
                    body_vx: self.measured_twist.vx,
                    body_vy: self.measured_twist.vy,
                    voxel_resolution,
                    prediction_count,
                    plan_status: if blocked_linear {
                        LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP
                    } else {
                        LT_LOCAL_PLAN_STATUS_READY
                    },
                    body_velocity_valid: u8::from(measured_valid),
                    plan_ready: u8::from(!blocked_linear),
                    local_plan_failed: u8::from(blocked_linear),
                    near_field_stop: u8::from(blocked_linear),
                    has_stair_override: u8::from(on_stair),
                    stair_ordinary: u8::from(!on_stair),
                    execution_frozen: u8::from(self.tracker.aligning_heading),
                    awaiting_trajectory: u8::from(awaiting_scan),
                    has_reference_route: u8::from(!ref_flat.is_empty()),
                    _pad: [0; 3],
                };
                if initial_turn_blocked {
                    self.blockage_gate
                        .step_turn_blocked_with_grid(&gate_in, view.as_ref(), ref_flat)
                } else {
                    self.blockage_gate
                        .step(&gate_in, view.as_ref(), view.as_ref(), ref_flat)
                }
            })
    }

    pub(super) fn compute_control(
        &mut self,
        wall_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        global_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
        geofence_alert_pub: &lingtu_zenoh_bus::TypedPublisher<msg::GeofenceAlert>,
    ) -> LtNavTwist {
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        let now_s = mono_s;

        if self.last_global_path_published
            && ((self.active_goal.is_none() && self.active_segment.is_none())
                || self.last_global_path.is_empty())
        {
            self.clear_global_path(Some(global_path_pub));
        }
        if self.last_local_path_pub_s >= 0.0
            && !self.teleop_detour_path_active
            && ((self.active_goal.is_none() && self.active_segment.is_none())
                || self.last_local_path.is_empty())
        {
            self.clear_local_path(Some(local_path_pub));
        }

        // Check geofence breach on robot's current pose.
        let breached_zone = self
            .pose
            .and_then(|(p, _)| self.geofence.violated_zone(p[0], p[1]))
            .map(str::to_owned);
        let alert_active = breached_zone.is_some();
        let alert_zone = breached_zone.clone().unwrap_or_default();
        if alert_active != self.last_geofence_alert_active
            || (alert_active && alert_zone != self.last_geofence_alert_zone)
        {
            self.last_geofence_alert_active = alert_active;
            self.last_geofence_alert_zone = alert_zone.clone();
            let pos = self.pose.map(|(p, _)| p).unwrap_or([0.0; 3]);
            let _ = geofence_alert_pub.publish(&msg::GeofenceAlert {
                header: now_header(&self.map_frame),
                active: alert_active,
                name: alert_zone,
                robot_position: msg::Point {
                    x: pos[0],
                    y: pos[1],
                    z: pos[2],
                },
                revision: self.geofence.revision(),
                reason: if alert_active {
                    "inside_geofence".to_owned()
                } else {
                    "cleared".to_owned()
                },
            });
        }

        if self.estop {
            self.hold_reason = "estop_latched".to_owned();
            self.last_teleop_cmd = LtNavTwist::default();
            self.teleop_avoid.reset();
            self.smoother.reset();
            return LtNavTwist::default();
        }
        if let Some(zone) = breached_zone {
            self.hold_reason = format!("geofence:{zone}");
            self.last_teleop_cmd = LtNavTwist::default();
            self.teleop_avoid.reset();
            self.smoother.reset();
            return LtNavTwist::default();
        }
        if self.pending_posture.is_some() {
            self.hold_reason = "posture_transition".to_owned();
            self.last_teleop_cmd = LtNavTwist::default();
            self.teleop_avoid.reset();
            self.smoother.reset();
            return LtNavTwist::default();
        }

        let op_cmd = self.operator.evaluate(now_s);
        let in_teleop_mode = self.control_mode != enums::NavigationControlMode::AUTONOMY;
        let operator_takeover = !in_teleop_mode
            && self.cfg.allow_teleop_takeover
            && op_cmd.is_some();
        let takeover_ended = self.last_operator_takeover && !operator_takeover;
        self.last_operator_takeover = operator_takeover;

        let mut recovery_escaping = false;
        let mut recovery_active = false;
        let mut using_scan_spline = false;
        let mut using_mppi = false;
        let mut mppi_margin_escaping = false;
        let mut awaiting_scan = false;
        let mut scan_blocked = false;
        let mut gate_blocked = false;

        let (mut raw_cmd, manual_mode, is_autonomy_path) = if in_teleop_mode || operator_takeover {
            self.authority_label = if operator_takeover {
                "operator_takeover".to_owned()
            } else {
                control_mode_name(self.control_mode).to_owned()
            };
            match op_cmd {
                Some((twist, manual)) => {
                    self.last_teleop_cmd = twist;
                    let force_manual =
                        manual || self.control_mode == enums::NavigationControlMode::TELEOP;
                    if !force_manual {
                        if self.cfg.check_obstacle
                            && !self.scene.cloud_fresh(mono_s, self.cfg.cloud_max_age_s)
                        {
                            self.teleop_avoid.reset();
                            if self.teleop_detour_path_active {
                                self.last_local_path_points = 0;
                                self.last_local_path.clear();
                                let _ = local_path_pub
                                    .publish(&build_path_msg(&[], &self.map_frame));
                                self.teleop_detour_path_active = false;
                            }
                            let reason = if self.scene.cloud_count() == 0 {
                                "cloud_missing"
                            } else {
                                "cloud_stale"
                            };
                            self.hold_reason = reason.to_owned();
                            self.last_local_reason = self.hold_reason.clone();
                            gate_blocked = true;
                            (LtNavTwist::default(), false, false)
                        } else if let Some((pos, yaw)) = self.pose {
                            let measured_valid =
                                (mono_s - self.last_odom_mono_s) <= self.cfg.odom_max_age_s;
                            let assist = self.teleop_avoid.assist(
                                twist,
                                pos,
                                yaw,
                                self.measured_twist,
                                measured_valid,
                                mono_s,
                                &self.cfg,
                                &mut self.scene,
                                &self.geofence,
                                self.task_speed_limit,
                            );
                            recovery_escaping = assist.margin_escaping;
                            using_scan_spline = assist.using_spline;
                            if assist.active {
                                self.last_local_reason = assist.reason.to_owned();
                                if assist.replanned {
                                    self.counters.local_detours += 1;
                                }
                                if let Some(pts) = assist.local_path {
                                    self.last_local_path_points = pts.len();
                                    self.last_local_path = pts.clone();
                                    if assist.replanned || !self.teleop_detour_path_active {
                                        let _ = local_path_pub
                                            .publish(&build_path_msg(&pts, &self.map_frame));
                                    }
                                    self.teleop_detour_path_active = true;
                                }
                            } else if self.teleop_detour_path_active {
                                self.last_local_path_points = 0;
                                self.last_local_path.clear();
                                let _ = local_path_pub
                                    .publish(&build_path_msg(&[], &self.map_frame));
                                self.teleop_detour_path_active = false;
                            }
                            (assist.cmd, false, false)
                        } else {
                            self.teleop_avoid.reset();
                            (twist, false, false)
                        }
                    } else {
                        self.teleop_avoid.reset();
                        if self.teleop_detour_path_active {
                            self.last_local_path_points = 0;
                            self.last_local_path.clear();
                            let _ = local_path_pub.publish(&build_path_msg(&[], &self.map_frame));
                            self.teleop_detour_path_active = false;
                        }
                        (twist, true, false)
                    }
                }
                None => {
                    self.last_teleop_cmd = LtNavTwist::default();
                    self.teleop_avoid.reset();
                    if self.teleop_detour_path_active {
                        self.last_local_path_points = 0;
                        self.last_local_path.clear();
                        let _ = local_path_pub.publish(&build_path_msg(&[], &self.map_frame));
                        self.teleop_detour_path_active = false;
                    }
                    (LtNavTwist::default(), false, false)
                }
            }
        } else {
            let step = self.step_autonomy_motion(
                wall_s,
                mono_s,
                takeover_ended,
                goal_pub,
                global_path_pub,
                local_path_pub,
                seg_status_pub,
            );
            recovery_escaping = step.recovery_escaping;
            recovery_active = step.recovery_active;
            using_scan_spline = step.using_scan_spline;
            using_mppi = step.using_mppi;
            mppi_margin_escaping = step.mppi_margin_escaping;
            awaiting_scan = step.awaiting_scan;
            scan_blocked = step.scan_blocked;
            gate_blocked = step.gate_blocked;
            (step.raw_cmd, false, step.is_autonomy_path)
        };

        let measured_valid =
            self.pose.is_some() && (mono_s - self.last_odom_mono_s) <= self.cfg.odom_max_age_s;

        // Run BlockageGate before evaluate_safety for stationary/pure-yaw autonomy so
        // turn-blocked stops and yaw-direction flips are vetted by evaluate_safety.
        let mut pre_gate_out: Option<LtNavBlockageGateOutput> = None;
        let mut turn_blocked_stop = false;
        if is_autonomy_path && self.active_goal.is_some() && linear_speed(raw_cmd) <= 1e-6 {
            if let Some((pos, yaw)) = self.pose {
                let gate_out = self.step_blockage_gate(
                    pos,
                    yaw,
                    mono_s,
                    raw_cmd,
                    scan_blocked,
                    scan_blocked,
                    measured_valid,
                    awaiting_scan,
                );
                if gate_out.action == LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP {
                    raw_cmd = LtNavTwist::default();
                    turn_blocked_stop = true;
                } else if gate_out.align_turn_blocked == 0
                    && raw_cmd.wz.abs() > 1e-6
                    && gate_out.cmd_wz.is_finite()
                {
                    raw_cmd.wz = gate_out.cmd_wz;
                }
                pre_gate_out = Some(gate_out);
            }
        }

        // Run unified 3D safety gate (`LocalObstacleMap` + `ScanGridView` + `evaluate_final_safety_with_grid`).
        let eval_in = build_final_eval_input(
            &self.cfg,
            self.control_mode,
            self.tracker.has_path(),
            operator_takeover,
            manual_mode,
            self.geofence.has_enabled_zones(),
            raw_cmd,
            self.measured_twist,
            measured_valid,
            self.pose,
            self.task_speed_limit,
            recovery_escaping,
        );
        // For 50 Hz `Mppi3dController`, every emitted command is already verified in 3D against
        // live static voxels AND timed dynamic predictions (`eval_exact`); forcing straight-line
        // deceleration braking during an active dynamic dodge pins the robot in the actor's path.
        // Keep straight-line dynamic braking enforced for legacy async `ScanLocalPlanner` and
        // `teleop_avoid` (and whenever MPPI is blocked or aligning in place).
        let enforce_autonomy_braking = (is_autonomy_path
            && ((using_mppi
                && !mppi_margin_escaping
                && (self.mppi_local.consecutive_blocked() > 0
                    || self.mppi_local.last_yaw_error_rad().abs()
                        > self.cfg.heading_align_enter_rad))
                || (!using_mppi
                    && (!using_scan_spline
                        || self.scan_local.replan_failures() > 0
                        || self.scan_local.last_yaw_error_rad().abs()
                            > self.cfg.heading_align_enter_rad
                        || self.scene.predicted_volume_count() > 0))))
            || (recovery_active && !recovery_escaping);
        let decision = self.scene.evaluate_safety(
            &eval_in,
            &self.geofence,
            enforce_autonomy_braking,
            mono_s,
        );

        let safety_stopped = decision.stopped != 0
            && (linear_speed(raw_cmd) > 1e-4 || raw_cmd.wz.abs() > 1e-4);
        self.last_safety_stopped = decision.stopped != 0;
        self.last_safety_reason = cstr_str(cmd_safety_reason_cstr(decision.reason_code)).to_owned();
        self.last_raw_cmd = raw_cmd;
        self.last_near_field_stop = scan_blocked || safety_stopped || turn_blocked_stop;
        if turn_blocked_stop {
            self.execution_state = enums::NavigationExecutionState::BLOCKED;
            self.hold_reason = "turn_blocked".to_owned();
        } else if safety_stopped {
            self.counters.safety_brakes += 1;
            self.hold_reason = self.last_safety_reason.clone();
            self.last_local_reason = self.hold_reason.clone();
            if using_mppi {
                self.mppi_local.reset_shaper();
            }
            if is_autonomy_path {
                self.execution_state = enums::NavigationExecutionState::BLOCKED;
            }
        } else if scan_blocked {
            self.hold_reason = self.last_local_reason.clone();
            self.execution_state = enums::NavigationExecutionState::BLOCKED;
        } else if decision.stopped == 0 && !recovery_active && !gate_blocked {
            self.hold_reason.clear();
            if self.execution_state == enums::NavigationExecutionState::REACHED {
                self.last_local_reason = "goal_reached".to_owned();
            }
        }

        // Feed BlockageGate & NavFsm on active autonomy goals so static blockages escalate
        // to temporary-overlay replanning and deterministic 3D RotateRecovery.
        if is_autonomy_path && self.active_goal.is_some() {
            if let Some((pos, yaw)) = self.pose {
                let gate_out = match pre_gate_out {
                    Some(out) => out,
                    None => {
                        let blocked_linear = scan_blocked
                            || (decision.stopped != 0 && linear_speed(raw_cmd) > 1e-4);
                        if blocked_linear && !self.cfg.scan_local_enabled {
                            let _ = self.try_local_3d_detour(pos, yaw, mono_s, local_path_pub);
                        }
                        self.step_blockage_gate(
                            pos,
                            yaw,
                            mono_s,
                            raw_cmd,
                            scan_blocked,
                            blocked_linear,
                            measured_valid,
                            awaiting_scan,
                        )
                    }
                };

                if gate_out.action == LT_BLOCKAGE_ACTION_REPLAN_LOCATED {
                    let obs_gen = self.scene.generation().max(1);
                    if let Some((fsm_goal, trig_id)) = self
                        .active_goal
                        .as_ref()
                        .map(|g| (self.fsm_goal_for(g), self.fsm_trigger_id_for(g)))
                    {
                        self.nav_fsm.record_blockage(
                            &trig_id,
                            Some(gate_out.blocked_center),
                            Some(gate_out.blocked_radius_m),
                            obs_gen,
                            pos,
                            self.cfg.collision_cylinder_radius_m,
                            self.cfg.collision_cylinder_offset_m,
                        );
                        let trigger_kind = if self.has_valid_static_map() {
                            LT_TRIGGER_LOCAL_PLANNING_BLOCKED
                        } else {
                            LT_TRIGGER_UNLOCATED_BLOCKED
                        };
                        let dec = self.nav_fsm.on_trigger(
                            &fsm_goal,
                            trigger_kind,
                            Some(pos),
                            mono_s,
                            true,
                            "local_planning_blocked",
                        );
                        self.apply_fsm_decision(&dec, pos, yaw, mono_s, goal_pub, local_path_pub);
                    }
                } else if gate_out.action == LT_BLOCKAGE_ACTION_REPLAN_STUCK {
                    if let Some(fsm_goal) =
                        self.active_goal.as_ref().map(|g| self.fsm_goal_for(g))
                    {
                        let dec = self.nav_fsm.on_trigger(
                            &fsm_goal,
                            LT_TRIGGER_UNLOCATED_BLOCKED,
                            Some(pos),
                            mono_s,
                            true,
                            "local_stuck",
                        );
                        self.apply_fsm_decision(&dec, pos, yaw, mono_s, goal_pub, local_path_pub);
                    }
                } else if decision.stopped == 0 {
                    self.nav_fsm.observe_progress(pos);
                }
            }
        }

        // Apply velocity smoother (SCAN ClosedLoopController already shapes dynamically
        // feasible B-spline commands; bypass a redundant second smoother while spline-active).
        // Fail-closed to zero on invalid smoother state and never allow smoother lag to
        // exceed an active safety-braking speed cap.
        let final_cmd = if decision.stopped != 0 {
            self.smoother.reset();
            self.scan_local.reset_command_shaper();
            self.mppi_local.reset_shaper();
            self.teleop_avoid.reset_command_shaper();
            LtNavTwist::default()
        } else if self.cfg.velocity_smoother_enabled && !using_scan_spline && !using_mppi {
            if self.smoother.set_target(decision.cmd, mono_s) == LT_SMOOTHER_ERR_OK {
                let out = self.smoother.step(mono_s);
                if out.valid != 0 {
                    let mut cmd = out.command;
                    if decision.slowed != 0 {
                        let cap = linear_speed(decision.cmd);
                        let cur = linear_speed(cmd);
                        if cur > cap + 1e-6 && cur > 1e-9 {
                            let s = cap / cur;
                            cmd.vx *= s;
                            cmd.vy *= s;
                        }
                        if cmd.wz.abs() > decision.cmd.wz.abs() + 1e-6 {
                            cmd.wz = decision.cmd.wz.abs().copysign(cmd.wz);
                        }
                    }
                    cmd
                } else {
                    self.smoother.reset();
                    LtNavTwist::default()
                }
            } else {
                self.smoother.reset();
                LtNavTwist::default()
            }
        } else {
            decision.cmd
        };

        self.last_final_cmd = final_cmd;
        final_cmd
    }
}
