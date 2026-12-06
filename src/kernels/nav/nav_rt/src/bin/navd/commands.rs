//! Navigation command RPC handler (`rt/nav/command`).

use super::*;

impl NavdRuntime {
    pub(super) fn handle_nav_command(
        &mut self,
        req: &msg::NavigationCommandRequest,
        now_s: f64,
        ack_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationCommandAck>,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
        posture_req_pub: &lingtu_zenoh_bus::TypedPublisher<msg::MotionPostureRequest>,
    ) {
        self.counters.nav_cmd_rx += 1;
        let mono_s = self.start_instant.elapsed().as_secs_f64();

        if !req.request_id.is_empty() {
            if let Some((cached_kind, cached_ok, cached_reason)) =
                self.nav_cmd_cache.get(&req.request_id, mono_s).cloned()
            {
                let (accepted, duplicate, reason) = if cached_kind == req.kind {
                    (cached_ok, true, cached_reason)
                } else {
                    (false, false, "request_id_conflict".to_owned())
                };
                self.counters.command_acks += 1;
                self.last_command_accepted = accepted;
                let _ = ack_pub.publish(&msg::NavigationCommandAck {
                    header: now_header("map"),
                    task_id: req.task_id.clone(),
                    request_id: req.request_id.clone(),
                    kind: req.kind,
                    accepted,
                    duplicate,
                    reason,
                });
                return;
            }
            if self
                .pending_posture
                .as_ref()
                .is_some_and(|p| p.request_id == req.request_id && p.action == req.kind)
            {
                // Retried while the correlated driver posture transition is still in flight.
                return;
            }
        }

        let (accepted, reason) = match req.kind {
            enums::NavigationCommandKind::GOAL => {
                let goal_xyz = [
                    req.goal.position.x,
                    req.goal.position.y,
                    req.goal.position.z,
                ];
                if !goal_xyz.iter().all(|v| v.is_finite()) {
                    (false, "non_finite_goal".to_owned())
                } else {
                    if req.max_speed_mps.is_finite() && req.max_speed_mps > 0.0 {
                        self.task_speed_limit = Some(req.max_speed_mps);
                    }
                    if !req.map_path.is_empty() {
                        self.map_path = req.map_path.clone();
                    }
                    if !req.map_id.is_empty() {
                        self.map_id = req.map_id.clone();
                    }
                    if req.map_content_epoch > 0 {
                        self.map_content_epoch = req.map_content_epoch;
                    }
                    let yaw = yaw_from_quat(&req.goal.orientation);
                    let radius = if req.acceptance_radius_m.is_finite()
                        && req.acceptance_radius_m > 0.01
                    {
                        req.acceptance_radius_m
                    } else {
                        self.cfg.goal_reached_m
                    };
                    // Untagged single-click goals carry a default yaw=0; only align terminal yaw
                    // on continue_motion or pure in-place rotation goals.
                    let align_terminal_yaw = req.continue_motion
                        || self.pose.is_some_and(|(p, _)| {
                            (goal_xyz[0] - p[0]).hypot(goal_xyz[1] - p[1]) <= radius
                        });
                    match self.start_goal(
                        req.task_id.clone(),
                        req.request_id.clone(),
                        goal_xyz,
                        yaw,
                        align_terminal_yaw,
                        req.acceptance_radius_m,
                        false,
                        req.continue_motion,
                        goal_pub,
                        path_pub,
                        seg_status_pub,
                    ) {
                        Ok(()) => (true, "accepted".to_owned()),
                        Err(e) => (false, e),
                    }
                }
            }
            enums::NavigationCommandKind::TASK_CANCEL => {
                if !req.task_id.is_empty()
                    && self
                        .pending_goal
                        .as_ref()
                        .is_some_and(|p| p.task_id == req.task_id)
                    && self
                        .active_goal
                        .as_ref()
                        .is_none_or(|a| a.task_id != req.task_id)
                {
                    self.cancel_pending_goal("cancelled_by_command", goal_pub);
                } else {
                    let cancel_insp = req.task_id.is_empty()
                        || self.active_goal.as_ref().is_some_and(|g| g.from_inspection)
                        || (self.inspection_exec.active()
                            && self.inspection_exec.status().task_id == req.task_id.as_bytes());
                    self.cancel_active_goal("cancelled_by_command", goal_pub);
                    self.cancel_active_segment(
                        "cancelled_by_command",
                        SEGMENT_STATE_CANCELLED,
                        seg_status_pub,
                    );
                    if cancel_insp {
                        self.cancel_active_inspection("cancelled_by_command", now_s);
                    }
                    self.smoother.reset();
                }
                (true, "cancelled".to_owned())
            }
            enums::NavigationCommandKind::STOP => {
                self.cancel_active_goal("stopped_by_command", goal_pub);
                self.cancel_active_segment(
                    "stopped_by_command",
                    SEGMENT_STATE_CANCELLED,
                    seg_status_pub,
                );
                self.cancel_active_inspection("stopped_by_command", now_s);
                self.operator.clear("stop_command");
                self.last_teleop_cmd = LtNavTwist::default();
                self.last_final_cmd = LtNavTwist::default();
                self.smoother.reset();
                self.stop_evidence.on_stop_requested(&req.request_id);
                (true, "stopped".to_owned())
            }
            enums::NavigationCommandKind::ESTOP => {
                self.estop = true;
                save_estop_latch(self.cfg.estop_latch_file.as_deref(), true);
                if self
                    .pending_posture
                    .as_ref()
                    .is_some_and(|p| p.action != enums::NavigationCommandKind::DISABLE_MOTORS)
                {
                    self.abort_pending_posture("estop_active", posture_req_pub, ack_pub);
                }
                self.cancel_active_goal("estop", goal_pub);
                self.cancel_active_segment("estop", SEGMENT_STATE_CANCELLED, seg_status_pub);
                self.cancel_active_inspection("estop", now_s);
                self.operator.clear("estop");
                self.last_teleop_cmd = LtNavTwist::default();
                self.last_final_cmd = LtNavTwist::default();
                self.smoother.reset();
                self.stop_evidence.on_stop_requested("");
                self.hold_reason = "estop_latched".to_owned();
                (true, "estop_latched".to_owned())
            }
            enums::NavigationCommandKind::CLEAR_ESTOP => {
                self.estop = false;
                save_estop_latch(self.cfg.estop_latch_file.as_deref(), false);
                self.operator.clear("estop_cleared");
                self.last_teleop_cmd = LtNavTwist::default();
                self.last_final_cmd = LtNavTwist::default();
                self.smoother.reset();
                if self.hold_reason == "estop_latched" {
                    self.hold_reason.clear();
                }
                (true, "estop_cleared".to_owned())
            }
            enums::NavigationCommandKind::PAUSE_TASK => {
                if let Some(g) = self.active_goal.as_mut() {
                    g.paused = true;
                    let tid = g.task_id.clone();
                    let rid = g.request_id.clone();
                    let ep = g.goal_epoch;
                    let busy = g.planning || g.replan_in_flight;
                    let _ = self.nav_fsm.sync_paused(true, mono_s, busy);
                    self.scan_local.reset();
                    self.recovery.reset();
                    self.blockage_gate.reset();
                    self.lifecycle_state = enums::NavigationLifecycle::PAUSED;
                    self.recovery_state = enums::NavigationRecoveryState::IDLE;
                    self.emit_goal_status(
                        goal_pub,
                        &tid,
                        &rid,
                        ep,
                        enums::NavigationGoalState::PAUSED,
                        "paused",
                    );
                    (true, "paused".to_owned())
                } else {
                    (false, "no_active_goal".to_owned())
                }
            }
            enums::NavigationCommandKind::RESUME_TASK => {
                if self.estop {
                    (false, "estop_active".to_owned())
                } else if self.active_goal.is_some() {
                    let (tid, rid, ep, fsm_goal) = {
                        let g = self.active_goal.as_mut().unwrap();
                        g.paused = false;
                        (
                            g.task_id.clone(),
                            g.request_id.clone(),
                            g.goal_epoch,
                            FsmGoal {
                                task_id: g.task_id.clone(),
                                request_id: g.task_id.clone(),
                                active_goal_epoch: g.goal_epoch,
                                map_identity: self.fsm_map_identity(),
                            },
                        )
                    };
                    let _ = self.nav_fsm.observe_goal(&fsm_goal, mono_s);
                    self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
                    self.emit_goal_status(
                        goal_pub,
                        &tid,
                        &rid,
                        ep,
                        enums::NavigationGoalState::PATH_ACTIVE,
                        "resumed",
                    );
                    (true, "resumed".to_owned())
                } else {
                    (false, "no_active_goal".to_owned())
                }
            }
            enums::NavigationCommandKind::TASK_SPEED_LIMIT => {
                if req.max_speed_mps.is_finite() && req.max_speed_mps > 0.0 {
                    self.task_speed_limit = Some(req.max_speed_mps);
                    (true, "speed_limit_updated".to_owned())
                } else if req.max_speed_mps == 0.0 {
                    self.task_speed_limit = None;
                    (true, "speed_limit_cleared".to_owned())
                } else {
                    (false, "invalid_speed_limit".to_owned())
                }
            }
            enums::NavigationCommandKind::CONFIGURE_MODE => {
                if self.estop {
                    (false, "estop_active".to_owned())
                } else {
                    let target_mode = req.control_mode;
                    if matches!(
                        target_mode,
                        enums::NavigationControlMode::AUTONOMY
                            | enums::NavigationControlMode::TELEOP
                            | enums::NavigationControlMode::TELEOP_AVOID
                    ) {
                        // Atomically stop active motion & drop stale spatial state before applying new mode/map bindings.
                        self.cancel_active_goal("mode_switched", goal_pub);
                        self.cancel_active_segment(
                            "mode_switched",
                            SEGMENT_STATE_CANCELLED,
                            seg_status_pub,
                        );
                        self.cancel_active_inspection("mode_switched", now_s);
                        self.operator.clear("mode_switched");
                        self.last_teleop_cmd = LtNavTwist::default();
                        self.last_final_cmd = LtNavTwist::default();
                        self.smoother.reset();
                        self.stop_evidence.on_stop_requested("");
                        self.reset_spatial_state(true, Some(path_pub));
                        self.loc_gate.on_mode_switch();
                        self.control_mode = target_mode;
                        self.cfg.teleop_local_planner = match target_mode {
                            enums::NavigationControlMode::TELEOP => false,
                            enums::NavigationControlMode::TELEOP_AVOID => true,
                            _ => req.teleop_local_planner,
                        };
                        // Replace/clear map identity on full mode switches (mode_name set, non-autonomy,
                        // or explicit map fields), while allowing bare CLI `mode autonomy` to keep `--map`.
                        let replace_map = !req.profile_name.is_empty()
                            || !req.map_path.is_empty()
                            || !req.map_id.is_empty()
                            || target_mode != enums::NavigationControlMode::AUTONOMY;
                        if replace_map {
                            self.map_path = req.map_path.clone();
                            self.map_id = req.map_id.clone();
                            self.map_content_epoch = req.map_content_epoch;
                            self.map_frame = if req.map_frame.is_empty() {
                                "map".to_owned()
                            } else {
                                req.map_frame.clone()
                            };
                        }
                        if self.has_valid_static_map() {
                            let _ = self.planner.submit(PlanWorkerJob::Prewarm {
                                request_id: req.request_id.clone(),
                                map_path: PathBuf::from(&self.map_path),
                                identity: self.map_identity(),
                                options: self.cfg.octo_options,
                            });
                        }
                        self.authority_label = control_mode_name(target_mode).to_owned();
                        (true, format!("mode:{}", control_mode_name(target_mode)))
                    } else {
                        (false, "invalid_control_mode".to_owned())
                    }
                }
            }
            enums::NavigationCommandKind::RESUME_AUTONOMY => {
                if self.estop {
                    (false, "estop_active".to_owned())
                } else {
                    // Release operator takeover and transient holds without overriding control_mode.
                    self.operator.clear("resume_autonomy");
                    if self.hold_reason != "estop_latched" {
                        self.hold_reason.clear();
                    }
                    self.authority_label = control_mode_name(self.control_mode).to_owned();
                    (true, "autonomy_resumed".to_owned())
                }
            }
            enums::NavigationCommandKind::PREWARM_MAP => {
                if !req.map_path.is_empty() {
                    self.map_path = req.map_path.clone();
                }
                if !req.map_id.is_empty() {
                    self.map_id = req.map_id.clone();
                }
                if req.map_content_epoch > 0 {
                    self.map_content_epoch = req.map_content_epoch;
                }
                if !req.map_frame.is_empty() {
                    self.map_frame = req.map_frame.clone();
                }
                if self.has_valid_static_map() {
                    let _ = self.planner.submit(PlanWorkerJob::Prewarm {
                        request_id: req.request_id.clone(),
                        map_path: PathBuf::from(&self.map_path),
                        identity: self.map_identity(),
                        options: self.cfg.octo_options,
                    });
                    (true, "prewarm_scheduled".to_owned())
                } else {
                    (false, "map_path_missing".to_owned())
                }
            }
            enums::NavigationCommandKind::SELECT_PLANNER => {
                if req.local_planner.is_empty() || req.local_planner.eq_ignore_ascii_case("scan") {
                    (true, "scan".to_owned())
                } else {
                    (false, "only_scan_supported".to_owned())
                }
            }
            enums::NavigationCommandKind::STAND
            | enums::NavigationCommandKind::SIT
            | enums::NavigationCommandKind::ENABLE_MOTORS
            | enums::NavigationCommandKind::DISABLE_MOTORS
            | enums::NavigationCommandKind::SWITCH_PROFILE
            | enums::NavigationCommandKind::ENTER_EXTERNAL
            | enums::NavigationCommandKind::EXIT_EXTERNAL
            | enums::NavigationCommandKind::ENABLE_EXTERNAL => {
                let allow_under_estop = matches!(
                    req.kind,
                    enums::NavigationCommandKind::DISABLE_MOTORS
                        | enums::NavigationCommandKind::EXIT_EXTERNAL
                );
                if self.estop && !allow_under_estop {
                    (false, "estop_active".to_owned())
                } else if req.request_id.trim().is_empty() {
                    (false, "empty_request_id".to_owned())
                } else if posture_req_pub.matched_subscribers() == 0 {
                    // Fail closed: never report accepted:true without a live driver consumer.
                    (false, "driver_posture_unavailable".to_owned())
                } else if self.pending_posture.is_some() {
                    (false, "posture_request_in_progress".to_owned())
                } else {
                    if matches!(
                        req.kind,
                        enums::NavigationCommandKind::DISABLE_MOTORS
                            | enums::NavigationCommandKind::ENTER_EXTERNAL
                    ) {
                        self.cancel_active_goal("posture_command", goal_pub);
                        self.cancel_active_segment(
                            "posture_command",
                            SEGMENT_STATE_CANCELLED,
                            seg_status_pub,
                        );
                        self.cancel_active_inspection("posture_command", now_s);
                        self.operator.clear("posture_command");
                        self.last_teleop_cmd = LtNavTwist::default();
                        self.last_final_cmd = LtNavTwist::default();
                        self.smoother.reset();
                        self.stop_evidence.on_stop_requested("");
                    }
                    let client_id = if req.client_id.trim().is_empty() {
                        self.boot_id.clone()
                    } else {
                        req.client_id.clone()
                    };
                    let now = Instant::now();
                    let pending = PendingPosture {
                        task_id: req.task_id.clone(),
                        request_id: req.request_id.clone(),
                        client_id,
                        action: req.kind,
                        profile_name: req.profile_name.clone(),
                        external_session_id: req.external_session_id.clone(),
                        phase: PosturePhase::Prepare,
                        started_at: now,
                        last_pub_at: now,
                        zero_barrier_until: None,
                    };
                    self.publish_posture_req(&pending, 0, posture_req_pub);
                    self.pending_posture = Some(pending);
                    return;
                }
            }
            _ => (false, "unsupported_command_kind".to_owned()),
        };

        if !req.request_id.is_empty() {
            self.nav_cmd_cache.insert(
                req.request_id.clone(),
                (req.kind, accepted, reason.clone()),
                mono_s,
            );
        }
        self.counters.command_acks += 1;
        self.last_command_accepted = accepted;
        let _ = ack_pub.publish(&msg::NavigationCommandAck {
            header: now_header("map"),
            task_id: req.task_id.clone(),
            request_id: req.request_id.clone(),
            kind: req.kind,
            accepted,
            duplicate: false,
            reason,
        });
    }
}
