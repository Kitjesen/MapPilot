//! Blockage gate preview/trigger and per-tick control arbitration (`compute_control`).

use super::*;

impl NavdRuntime {
    #[allow(clippy::too_many_arguments)]
    pub(super) fn step_blockage_gate(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        raw_cmd: LtNavTwist,
        scan_blocked: bool,
        blocked_linear: bool,
        measured_valid: bool,
        force_turn_blocked: bool,
    ) -> LtNavBlockageGateOutput {
        let fallback_flat;
        let ref_flat: &[f64] = match self
            .active_goal
            .as_ref()
            .filter(|g| !g.reference_path_flat.is_empty())
        {
            Some(g) => g.reference_path_flat.as_slice(),
            None => {
                fallback_flat = self.route.waypoints_flat_xyz();
                fallback_flat.as_slice()
            }
        };

        let stationary_cmd = linear_speed(raw_cmd) <= 1e-6;
        let voxel_resolution = self.scene.voxel_resolution();
        let has_preds = self.scene.predicted_volume_count() > 0;
        let aligning_heading = self.route.aligning_heading;
        let heading_thr = if aligning_heading {
            self.cfg
                .heading_align_exit_rad
                .clamp(0.15, self.cfg.heading_align_enter_rad)
        } else {
            self.cfg.heading_align_enter_rad
        };
        let mut base_gate_in = LtNavBlockageGateInput {
            timestamp_s: mono_s,
            local_block_replan_timeout_s: self.cfg.local_block_replan_timeout_s,
            recovery_check_step: 0.25,
            heading_error_threshold: heading_thr,
            direction_error: self.route.last_heading_error_rad,
            heading_error_rad: self.route.last_heading_error_rad,
            robot_pos: pos,
            robot_yaw: yaw,
            cmd_vx: raw_cmd.vx,
            cmd_vy: raw_cmd.vy,
            cmd_wz: raw_cmd.wz,
            body_vx: self.measured_twist.vx,
            body_vy: self.measured_twist.vy,
            voxel_resolution,
            prediction_count: 0,
            plan_status: if blocked_linear {
                LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP
            } else {
                LT_LOCAL_PLAN_STATUS_READY
            },
            body_velocity_valid: u8::from(measured_valid),
            plan_ready: u8::from(!blocked_linear),
            local_plan_failed: u8::from(blocked_linear),
            near_field_stop: u8::from(blocked_linear),
            has_stair_override: 0,
            execution_frozen: u8::from(aligning_heading),
            ..LtNavBlockageGateInput::default()
        };

        // Fast path on unobstructed cruise: skip stair scan and grid view construction entirely.
        if !stationary_cmd && !blocked_linear && !scan_blocked && !has_preds && !force_turn_blocked {
            return self.blockage_gate.step(&base_gate_in, None, None, ref_flat);
        }

        // When SCAN spline failed while aiming behind the robot and in-place
        // rotation is blocked in both directions, escalate directly as turn-blocked
        // stop without synthesizing yaw or stamping a fake blocked_region onto a clear aisle.
        let ref_turn_err = if scan_blocked && stationary_cmd {
            self.active_goal.as_ref().and_then(|g| {
                let (slice, eff_target, _) = g.active_mppi_window(pos);
                let target = forward_ref_target(slice, pos, eff_target, 0.15);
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

        base_gate_in.has_stair_override = u8::from(ref_route_on_stair(pos, ref_flat));
        let blockage_gate = &mut self.blockage_gate;

        self.scene
            .with_predicted_grid_view(pos, yaw, &self.geofence, false, mono_s, |view| {
                let corridor_preds = if has_preds {
                    view.as_ref().map_or(0, |g| {
                        CorridorDynamicFilter::count_blocking_view_flat(
                            pos,
                            yaw,
                            ref_flat,
                            g,
                            DEFAULT_CORRIDOR_AHEAD_M,
                            DEFAULT_HALF_WIDTH_M,
                        )
                    })
                } else {
                    0
                };
                let initial_turn_blocked = ref_turn_err.is_some()
                    && view.as_ref().is_some_and(|g| {
                        let step = if g.has_surface_layers() && g.grid.body_profile().is_some() {
                            0.45
                        } else {
                            1.58
                        };
                        !g.turn_clear(pos, yaw, yaw + step) && !g.turn_clear(pos, yaw, yaw - step)
                    });
                let mut gate_in = base_gate_in;
                gate_in.prediction_count = corridor_preds as u64;
                if let Some(err) = ref_turn_err.filter(|_| initial_turn_blocked) {
                    gate_in.direction_error = err;
                    gate_in.heading_error_rad = err;
                }
                if initial_turn_blocked || force_turn_blocked {
                    blockage_gate.step_turn_blocked_with_grid(&gate_in, view.as_ref(), ref_flat)
                } else {
                    blockage_gate.step(&gate_in, view.as_ref(), view.as_ref(), ref_flat)
                }
            })
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn trigger_located_blockage(
        &mut self,
        center: [f64; 3],
        radius: f64,
        trigger_kind: i32,
        reason: &str,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) {
        let obs_gen = self.scene.generation().max(1);
        if let Some((fsm_goal, trig_id)) = self
            .active_goal
            .as_ref()
            .map(|g| (self.fsm_goal_for(g), self.fsm_trigger_id_for(g)))
        {
            self.nav_fsm.record_blockage_at(
                &trig_id,
                Some(center),
                Some(radius),
                obs_gen,
                pos,
                self.cfg.collision_cylinder_radius_m,
                self.cfg.collision_cylinder_offset_m,
                mono_s,
            );
            let dec = self.nav_fsm.on_trigger(
                &fsm_goal,
                trigger_kind,
                Some(pos),
                mono_s,
                true,
                reason,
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
    }

    fn hold_zero_cmd(&mut self, reason: String) -> LtNavTwist {
        self.hold_reason = reason;
        self.last_teleop_cmd = LtNavTwist::default();
        self.last_final_cmd = LtNavTwist::default();
        self.teleop_avoid.reset();
        self.mppi_local.reset_shaper();
        self.smoother.reset();
        LtNavTwist::default()
    }

    pub(super) fn compute_control(
        &mut self,
        wall_s: f64,
        period_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        global_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
        geofence_alert_pub: &lingtu_zenoh_bus::TypedPublisher<msg::GeofenceAlert>,
    ) -> LtNavTwist {
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        let now_s = mono_s;

        if self.last_global_path_published
            && (self.active_goal.is_none() || self.last_global_path.is_empty())
        {
            self.clear_global_path(Some(global_path_pub));
        }
        if self.last_local_path_pub_s >= 0.0
            && !self.teleop_detour_path_active
            && (self.active_goal.is_none() || self.last_local_path.is_empty())
        {
            self.clear_local_path(Some(local_path_pub));
        }

        // Check geofence breach on robot's current pose.
        let breached_zone = self
            .pose
            .and_then(|(p, _)| self.geofence.violated_zone_3d(p[0], p[1], p[2]))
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
            return self.hold_zero_cmd("estop_latched".to_owned());
        }
        if self.geofence.corrupt_on_load() {
            return self.hold_zero_cmd("geofence_corrupt".to_owned());
        }
        if self.geofence.map_no_go_corrupt() {
            return self.hold_zero_cmd("map_no_go_corrupt".to_owned());
        }
        if let Some(zone) = breached_zone {
            return self.hold_zero_cmd(format!("geofence:{zone}"));
        }
        if self.pending_posture.is_some() {
            return self.hold_zero_cmd("posture_transition".to_owned());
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
        let mut teleop_shaped = false;
        let mut using_teleop_assist = false;
        let mut teleop_assist_stopped = false;
        let mut using_mppi = false;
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
                            self.teleop_avoid.reset_with(&mut self.mppi_local);
                            if self.teleop_detour_path_active {
                                self.clear_local_path(Some(local_path_pub));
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
                            let measured_valid = self.odom_fresh(mono_s);
                            let pose_pitch = self.pose_tf.map_or(0.0, |tf| tf.nose_up_pitch());
                            let teleop_lim = self.teleop_speed_limit();
                            let assist = self.teleop_avoid.assist_pitched(
                                twist,
                                pos,
                                yaw,
                                pose_pitch,
                                self.measured_twist,
                                measured_valid,
                                mono_s,
                                &self.cfg,
                                &mut self.scene,
                                &self.geofence,
                                teleop_lim,
                                &mut self.mppi_local,
                                &mut self.local_esdf,
                            );
                            recovery_escaping = assist.margin_escaping;
                            teleop_shaped = assist.using_spline;
                            using_teleop_assist = assist.active;
                            teleop_assist_stopped = (linear_speed(twist) > 1e-4
                                || twist.wz.abs() > 1e-4)
                                && linear_speed(assist.cmd) <= 1e-4
                                && assist.cmd.wz.abs() <= 1e-4;
                            if assist.active {
                                self.last_local_reason = assist.reason.to_owned();
                                if assist.replanned {
                                    self.counters.note_detour(&assist);
                                }
                            } else {
                                self.last_local_reason.clear();
                            }
                            if let Some(pts) = assist.local_path.filter(|pts| pts.len() >= 2) {
                                self.last_local_path_points = pts.len();
                                self.last_local_path = pts.clone();
                                if assist.replanned
                                    || !self.teleop_detour_path_active
                                    || (mono_s - self.last_local_path_pub_s) >= 0.10
                                {
                                    let _ = local_path_pub.publish(&build_path_msg(&pts, &self.map_frame));
                                    self.last_local_path_pub_s = mono_s;
                                }
                                self.teleop_detour_path_active = true;
                            } else if self.teleop_detour_path_active {
                                self.clear_local_path(Some(local_path_pub));
                            }
                            (assist.cmd, false, false)
                        } else {
                            self.teleop_avoid.reset_with(&mut self.mppi_local);
                            if self.teleop_detour_path_active {
                                self.clear_local_path(Some(local_path_pub));
                            }
                            (twist, false, false)
                        }
                    } else {
                        self.teleop_avoid.reset_with(&mut self.mppi_local);
                        if self.teleop_detour_path_active {
                            self.clear_local_path(Some(local_path_pub));
                        }
                        (twist, true, false)
                    }
                }
                None => {
                    self.last_teleop_cmd = LtNavTwist::default();
                    self.teleop_avoid.reset_with(&mut self.mppi_local);
                    if self.teleop_detour_path_active {
                        self.clear_local_path(Some(local_path_pub));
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
            using_mppi = step.using_mppi;
            scan_blocked = step.scan_blocked;
            gate_blocked = step.gate_blocked;
            (step.raw_cmd, false, step.is_autonomy_path)
        };

        let measured_valid = self.odom_fresh(mono_s);

        // Smooth unassisted teleop commands BEFORE final safety evaluation so the published
        // velocity always equals the exact 3D-verified command.
        let smoother_active =
            self.cfg.velocity_smoother_enabled && (in_teleop_mode || operator_takeover);
        let unassisted_teleop_smoothed = smoother_active
            && !gate_blocked
            && !scan_blocked
            && !teleop_shaped
            && !using_mppi
            && !using_teleop_assist;
        if unassisted_teleop_smoothed {
            if self.smoother.set_target(raw_cmd, mono_s) == LT_SMOOTHER_ERR_OK {
                let out = self.smoother.step(mono_s);
                if out.valid != 0 {
                    raw_cmd = out.command;
                } else {
                    self.smoother.reset();
                    raw_cmd = LtNavTwist::default();
                }
            } else {
                self.smoother.reset();
                raw_cmd = LtNavTwist::default();
            }
        }

        // Run unified 3D safety gate (`LocalObstacleMap` + `ScanGridView` + `evaluate_final_safety_with_grid`).
        let eval_in = build_final_eval_input(
            &self.cfg,
            self.control_mode,
            self.route.has_path(),
            operator_takeover,
            manual_mode,
            self.geofence.has_enabled_zones(),
            raw_cmd,
            self.measured_twist,
            measured_valid,
            self.pose,
            if is_autonomy_path {
                self.autonomy_speed_limit()
            } else {
                self.teleop_speed_limit()
            },
            recovery_escaping,
        );
        // For 50 Hz `Mppi3dController`, every emitted command is already verified in 3D against
        // live static voxels AND timed dynamic predictions (`eval_exact`), including >45 deg
        // curved turns; keep FinalSafety hard collision/cliff/geofence intact while reserving
        // straight-line braking projection for non-MPPI paths and non-escape recovery.
        let enforce_autonomy_braking =
            (is_autonomy_path && !using_mppi) || (recovery_active && !recovery_escaping);
        // Safety gate cylinder tilt expects nose-up > 0, opposite to REP-103 +Y Euler pitch.
        let pose_pitch = self.pose_tf.map_or(0.0, |tf| tf.nose_up_pitch());
        let support_h = self.cfg.effective_support_height_m();
        let decision = self.scene.evaluate_safety_pitched(
            &eval_in,
            &self.geofence,
            enforce_autonomy_braking,
            mono_s,
            pose_pitch,
            support_h,
        );
        let is_ramp_below_min = unassisted_teleop_smoothed
            && decision.reason_code == LT_SAFETY_REASON_BELOW_MIN_MOTION
            && !gate_blocked
            && !scan_blocked;
        let was_safety_stopped = self.last_safety_stopped;
        let eval_safety_stopped = !is_ramp_below_min
            && decision.stopped != 0
            && (linear_speed(raw_cmd) > 1e-4 || raw_cmd.wz.abs() > 1e-4);
        let safety_stopped = eval_safety_stopped || teleop_assist_stopped;
        self.last_safety_stopped =
            (!is_ramp_below_min && decision.stopped != 0) || teleop_assist_stopped;
        self.last_safety_reason = if teleop_assist_stopped && decision.stopped == 0 {
            if self.last_local_reason.is_empty() {
                "teleop_blocked_stick".to_owned()
            } else {
                self.last_local_reason.clone()
            }
        } else {
            cstr_str(cmd_safety_reason_cstr(decision.reason_code)).to_owned()
        };
        self.last_raw_cmd = raw_cmd;
        self.last_near_field_stop = scan_blocked || safety_stopped;
        if safety_stopped {
            self.counters.safety_brakes += 1;
            if !eval_safety_stopped {
                self.counters.teleop_hold_ticks += 1;
            }
            if !was_safety_stopped {
                self.counters.safety_brake_events += 1;
            }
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
                let pure_yaw_safety_stopped =
                    safety_stopped && linear_speed(raw_cmd) <= 1e-6 && raw_cmd.wz.abs() > 1e-4;
                let blocked_linear = scan_blocked
                    || (decision.stopped != 0
                        && (linear_speed(raw_cmd) > 1e-4 || pure_yaw_safety_stopped));
                let gate_out = self.step_blockage_gate(
                    pos,
                    yaw,
                    mono_s,
                    raw_cmd,
                    scan_blocked,
                    blocked_linear,
                    measured_valid,
                    pure_yaw_safety_stopped,
                );

                if gate_out.action == LT_BLOCKAGE_ACTION_REPLAN_LOCATED {
                    let trigger_kind = if self.has_valid_static_map() {
                        LT_TRIGGER_LOCAL_PLANNING_BLOCKED
                    } else {
                        LT_TRIGGER_UNLOCATED_BLOCKED
                    };
                    self.trigger_located_blockage(
                        gate_out.blocked_center,
                        gate_out.blocked_radius_m,
                        trigger_kind,
                        "local_planning_blocked",
                        pos,
                        yaw,
                        mono_s,
                        goal_pub,
                        local_path_pub,
                        seg_status_pub,
                    );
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
                } else if decision.stopped == 0 {
                    if let Some(goal_xyz) =
                        self.active_goal.as_ref().map(|g| g.active_target_xyz())
                    {
                        self.nav_fsm.observe_progress_toward(pos, goal_xyz);
                    }
                }
            }
        }

        // Hard gates, autonomy followers (MPPI/Tracker), and teleop_avoid own their
        // zero-stop and 3D shaping semantics; keep `smoother` synced via `commit_applied`.
        let immediate_hard_stop = (!is_ramp_below_min && decision.stopped != 0) || gate_blocked;
        let final_cmd = if is_ramp_below_min {
            self.teleop_avoid.reset_command_shaper(&mut self.mppi_local);
            LtNavTwist::default()
        } else {
            if (in_teleop_mode || operator_takeover) && !manual_mode && self.pose.is_some() {
                self.teleop_avoid.observe_safety(
                    self.last_teleop_cmd,
                    &decision,
                    &self.cfg,
                    &mut self.mppi_local,
                );
            }
            if immediate_hard_stop {
                self.smoother.reset();
                self.mppi_local.reset_shaper();
                LtNavTwist::default()
            } else if scan_blocked {
                // Smoothly slew transient MPPI blocks toward zero through FinalSafety
                // rather than instant-zeroing and resetting MPPI's shaper on tick 1.
                self.smoother.reset();
                let dt_s = if period_s.is_finite() && period_s > 1e-4 {
                    period_s
                } else {
                    1.0 / self.cfg.tick_hz.max(1.0)
                }
                .clamp(0.005, 0.25);
                let slewed = slew_twist_to_zero(
                    self.last_final_cmd,
                    dt_s,
                    &self.cfg.smoother_config(),
                );
                if linear_speed(slewed) > 1e-4 || slewed.wz.abs() > 1e-4 {
                    let mut brake_eval = eval_in;
                    brake_eval.command = slewed;
                    let brake_dec = self.scene.evaluate_safety_pitched(
                        &brake_eval,
                        &self.geofence,
                        true,
                        mono_s,
                        pose_pitch,
                        support_h,
                    );
                    if brake_dec.stopped != 0 {
                        if brake_dec.reason_code != LT_SAFETY_REASON_BELOW_MIN_MOTION {
                            self.mppi_local.reset_shaper();
                        } else {
                            self.mppi_local.sync_last_cmd(LtNavTwist::default());
                        }
                        LtNavTwist::default()
                    } else {
                        self.mppi_local.sync_last_cmd(brake_dec.cmd);
                        brake_dec.cmd
                    }
                } else {
                    self.mppi_local.sync_last_cmd(LtNavTwist::default());
                    LtNavTwist::default()
                }
            } else {
                if is_autonomy_path && decision.slowed != 0 {
                    self.mppi_local.record_applied(decision.cmd);
                }
                if smoother_active {
                    if (!unassisted_teleop_smoothed || decision.slowed != 0)
                        && self.smoother.commit_applied(decision.cmd, mono_s) != LT_SMOOTHER_ERR_OK
                    {
                        self.smoother.reset();
                    }
                } else {
                    self.smoother.reset();
                }
                decision.cmd
            }
        };

        self.last_final_cmd = final_cmd;
        final_cmd
    }
}
