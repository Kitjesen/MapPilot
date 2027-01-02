//! Navigation command dispatch, odom/scan clock sync, and inspection lifecycle.

use super::*;

fn bytes_str(bytes: &[u8]) -> String {
    String::from_utf8_lossy(bytes).into_owned()
}

pub(super) fn lookup_cmd_cache<E: Clone>(
    cache: &mut RequestIdCache<(i32, bool, String, E)>,
    request_id: &str,
    kind: i32,
    mono_s: f64,
) -> Option<(bool, bool, String, E)> {
    let (ck, ok, reason, extra) = cache.get(request_id, mono_s)?.clone();
    Some(if ck == kind {
        (ok, true, reason, extra)
    } else {
        (false, false, "request_id_conflict".to_owned(), extra)
    })
}

fn insp_status_msg(st: &InspectionRunStatus) -> msg::InspectionStatus {
    msg::InspectionStatus {
        header: now_header("map"),
        task_id: bytes_str(&st.task_id),
        route_id: bytes_str(&st.route_id),
        route_revision: st.route_revision,
        state: st.state,
        point_index: st.point_index as u32,
        point_count: st.point_count as u32,
        loop_index: st.loop_index,
        retry_count: st.retry_count,
        action: bytes_str(&st.action),
        action_request_id: bytes_str(&st.action_request_id),
        evidence_id: bytes_str(&st.evidence_id),
        phase_started_at: st.phase_started_at_s,
        stable_since: st.stable_since_s,
        deadline: st.deadline_s,
        reason: bytes_str(&st.reason),
    }
}

impl NavdRuntime {
    pub(super) fn publish_nav_ack(
        &mut self,
        pubs: &NavdPubs,
        task_id: String,
        request_id: String,
        kind: i32,
        accepted: bool,
        duplicate: bool,
        reason: String,
    ) {
        self.counters.command_acks += 1;
        self.last_command_accepted = accepted;
        let _ = pubs.nav_ack.publish(&msg::NavigationCommandAck {
            header: now_header("map"), task_id, request_id, kind, accepted, duplicate, reason,
        });
    }

    pub(super) fn handle_nav_command(
        &mut self,
        req: &msg::NavigationCommandRequest,
        now_s: f64,
        pubs: &NavdPubs,
    ) {
        self.counters.nav_cmd_rx += 1;
        let mono_s = self.start_instant.elapsed().as_secs_f64();

        if !req.request_id.is_empty() {
            if let Some((accepted, duplicate, reason, ())) =
                lookup_cmd_cache(&mut self.nav_cmd_cache, &req.request_id, req.kind, mono_s)
            {
                self.publish_nav_ack(
                    pubs, req.task_id.clone(), req.request_id.clone(), req.kind,
                    accepted, duplicate, reason,
                );
                return;
            }
            if self.pending_posture.as_ref().is_some_and(|p| p.request_id == req.request_id && p.action == req.kind) {
                return;
            }
        }

        let (accepted, reason) = match req.kind {
            enums::NavigationCommandKind::GOAL => {
                let goal_xyz = [req.goal.position.x, req.goal.position.y, req.goal.position.z];
                if !goal_xyz.iter().all(|v| v.is_finite()) {
                    (false, "non_finite_goal".to_owned())
                } else {
                    let effective_task_id = if !req.task_id.trim().is_empty() {
                        req.task_id.clone()
                    } else if !req.request_id.trim().is_empty() {
                        req.request_id.clone()
                    } else {
                        format!("goal-{}", self.meta.goal_epoch_seq + 1)
                    };
                    let goal_speed_limit = (req.max_speed_mps.is_finite() && req.max_speed_mps > 0.0)
                        .then_some(req.max_speed_mps);
                    let prev_map = (self.map_path.clone(), self.map_id.clone(), self.map_content_epoch);
                    if !req.map_path.is_empty() { self.map_path = req.map_path.clone(); }
                    if !req.map_id.is_empty() { self.map_id = req.map_id.clone(); }
                    if req.map_content_epoch > 0 { self.map_content_epoch = req.map_content_epoch; }
                    self.refresh_static_terrain();
                    let explicit_yaw = optional_yaw_from_quat(&req.goal.orientation);
                    match self.start_goal(
                        effective_task_id, req.request_id.clone(), goal_xyz,
                        explicit_yaw.unwrap_or(0.0), explicit_yaw.is_some(),
                        req.acceptance_radius_m, goal_speed_limit, false, req.continue_motion, pubs,
                    ) {
                        Ok(()) => (true, "accepted".to_owned()),
                        Err(e) => {
                            (self.map_path, self.map_id, self.map_content_epoch) = prev_map;
                            self.refresh_static_terrain();
                            (false, e)
                        }
                    }
                }
            }
            enums::NavigationCommandKind::TASK_CANCEL => {
                if req.task_id.is_empty() {
                    self.cancel_all_tasks("cancelled_by_command", now_s, pubs);
                    self.smoother.reset();
                    (true, "cancelled".to_owned())
                } else {
                    let matches_pending = self.pending_goal.as_ref().is_some_and(|p| p.task_id == req.task_id);
                    let matches_active = self.active_goal.as_ref().is_some_and(|a| a.task_id == req.task_id);
                    let matches_insp = self.inspection_exec.active()
                        && self.inspection_exec.status().task_id == req.task_id.as_bytes();
                    let matches_wp = self.waypoint_mission.as_ref().is_some_and(|m| m.is_active() && m.task_id == req.task_id);
                    if !(matches_pending || matches_active || matches_insp || matches_wp) {
                        let any_active = self.active_goal.is_some()
                            || self.pending_goal.is_some()
                            || self.inspection_exec.active()
                            || self.waypoint_mission.as_ref().is_some_and(|m| m.is_active());
                        (false, if any_active { "task_id_mismatch" } else { "no_active_goal" }.to_owned())
                    } else if matches_pending && !matches_active {
                        self.cancel_pending_goal("cancelled_by_command", pubs);
                        (true, "cancelled".to_owned())
                    } else {
                        let (active_from_insp, active_from_wp) = self.active_goal.as_ref()
                            .filter(|_| matches_active)
                            .map_or((false, false), |g| (g.from_inspection, g.from_waypoints));
                        if matches_active { self.cancel_active_goal("cancelled_by_command", pubs); }
                        if matches_insp || active_from_insp { self.cancel_active_inspection("cancelled_by_command", now_s); }
                        if matches_wp || active_from_wp { self.cancel_active_waypoint_mission("cancelled_by_command"); }
                        self.smoother.reset();
                        (true, "cancelled".to_owned())
                    }
                }
            }
            enums::NavigationCommandKind::STOP => {
                self.cancel_all_motion_tasks("stopped_by_command", "stop_command", &req.request_id, now_s, pubs);
                (true, "stopped".to_owned())
            }
            enums::NavigationCommandKind::ESTOP => {
                self.estop = true;
                save_estop_latch(self.cfg.estop_latch_file.as_deref(), true);
                if self.pending_posture.as_ref().is_some_and(|p| {
                    !matches!(p.action, enums::NavigationCommandKind::DISABLE_MOTORS | enums::NavigationCommandKind::DAMP)
                }) {
                    self.abort_pending_posture("estop_active", pubs);
                }
                self.cancel_all_motion_tasks("estop", "estop", "", now_s, pubs);
                self.hold_reason = "estop_latched".to_owned();
                (true, "estop_latched".to_owned())
            }
            enums::NavigationCommandKind::CLEAR_ESTOP => {
                if self.geofence.corrupt_on_load() {
                    (false, "geofence_corrupt_repair_required".to_owned())
                } else if self.driver.seen && self.driver.connected && self.driver.hw_estop {
                    (false, "hw_estop_active".to_owned())
                } else {
                    self.estop = false;
                    save_estop_latch(self.cfg.estop_latch_file.as_deref(), false);
                    self.operator.clear("estop_cleared");
                    self.meta.last_teleop_cmd = LtNavTwist::default();
                    self.last_final_cmd = LtNavTwist::default();
                    self.smoother.reset();
                    if self.hold_reason == "estop_latched" { self.hold_reason.clear(); }
                    (true, "estop_cleared".to_owned())
                }
            }
            enums::NavigationCommandKind::PAUSE_TASK => match self.active_goal.as_ref() {
                None => (false, "no_active_goal".to_owned()),
                Some(g) if !req.task_id.is_empty() && g.task_id != req.task_id => (false, "task_id_mismatch".to_owned()),
                Some(_) => {
                    self.cancel_pending_goal("paused", pubs);
                    let g = self.active_goal.as_mut().unwrap();
                    g.paused = true;
                    let (tid, rid, ep, from_wp, busy) =
                        (g.task_id.clone(), g.request_id.clone(), g.goal_epoch, g.from_waypoints, g.planning || g.replan_in_flight);
                    if from_wp {
                        if let Some(m) = self.waypoint_mission.as_mut() { let _ = m.pause("paused"); }
                        self.meta.waypoint_status_dirty = true;
                    }
                    let _ = self.nav_fsm.sync_paused(true, mono_s, busy);
                    self.mppi_local.reset();
                    self.smoother.reset();
                    self.recovery.reset();
                    self.blockage_gate.reset();
                    self.lifecycle_state = enums::NavigationLifecycle::PAUSED;
                    self.recovery_state = enums::NavigationRecoveryState::IDLE;
                    self.emit_goal_status(pubs, &tid, &rid, ep, enums::NavigationGoalState::PAUSED, "paused");
                    (true, "paused".to_owned())
                }
            },
            enums::NavigationCommandKind::RESUME_TASK => {
                if let Err(reason) = self.check_autonomy_admission(mono_s, false, true) {
                    (false, reason)
                } else if self.active_goal.is_none() {
                    (false, "no_active_goal".to_owned())
                } else if !req.task_id.is_empty() && self.active_goal.as_ref().is_some_and(|g| g.task_id != req.task_id) {
                    (false, "task_id_mismatch".to_owned())
                } else {
                    let plan_failed = self.planning_state == enums::NavigationPlanningState::FAILED;
                    let (tid, rid, ep, from_wp, initial_planning, replanning) = {
                        let g = self.active_goal.as_mut().unwrap();
                        g.paused = false;
                        (g.task_id.clone(), g.request_id.clone(), g.goal_epoch, g.from_waypoints, g.planning, g.replan_in_flight)
                    };
                    let fsm_goal = self.fsm_goal_for(self.active_goal.as_ref().unwrap());
                    let fsm_planning = !initial_planning && {
                        let _ = self.nav_fsm.observe_goal(&fsm_goal, mono_s);
                        self.nav_fsm.state() == LT_NAV_STATE_PLANNING
                    };
                    let needs_plan = initial_planning || replanning || plan_failed || fsm_planning;
                    let resuming_replan = replanning || plan_failed || fsm_planning;
                    if from_wp {
                        if let Some(m) = self.waypoint_mission.as_mut() {
                            if m.state == enums::WaypointMissionState::PAUSED {
                                m.state = if needs_plan { enums::WaypointMissionState::PLANNING } else { enums::WaypointMissionState::EXECUTING };
                                m.reason = if needs_plan && resuming_replan { "resumed_replanning" } else { "resumed" }.to_owned();
                            }
                        }
                        self.meta.waypoint_status_dirty = true;
                    }
                    let (goal_st, reason_lbl) = if needs_plan {
                        if plan_failed && !fsm_planning && !replanning {
                            self.replan_after_jump = true;
                        }
                        self.lifecycle_state = enums::NavigationLifecycle::PLANNING;
                        self.planning_state = enums::NavigationPlanningState::PLANNING;
                        self.execution_state = enums::NavigationExecutionState::IDLE;
                        (enums::NavigationGoalState::PLANNING, if resuming_replan { "resumed_replanning" } else { "resumed_planning" })
                    } else {
                        self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
                        (enums::NavigationGoalState::PATH_ACTIVE, "resumed")
                    };
                    self.emit_goal_status(pubs, &tid, &rid, ep, goal_st, reason_lbl);
                    (true, "resumed".to_owned())
                }
            }
            enums::NavigationCommandKind::TASK_SPEED_LIMIT => {
                self.apply_task_speed_limit(&req.task_id, req.max_speed_mps)
            }
            enums::NavigationCommandKind::CONFIGURE_MODE => {
                let target_mode = req.control_mode;
                let is_standby = matches!(
                    target_mode,
                    enums::NavigationControlMode::TELEOP | enums::NavigationControlMode::TELEOP_AVOID
                );
                if !is_standby && target_mode != enums::NavigationControlMode::AUTONOMY {
                    (false, "invalid_control_mode".to_owned())
                } else if self.estop && !is_standby {
                    (false, "estop_active".to_owned())
                } else {
                    self.cancel_all_motion_tasks("mode_switched", "mode_switched", "", now_s, pubs);
                    self.meta.teleop_detour_path_active = false;
                    self.global_speed_limit = None;
                    self.reset_spatial_state(true, Some(pubs));
                    self.loc_gate.on_mode_switch();
                    self.control_mode = target_mode;
                    self.cfg.teleop_local_planner = match target_mode {
                        enums::NavigationControlMode::TELEOP => false,
                        enums::NavigationControlMode::TELEOP_AVOID => true,
                        _ => req.teleop_local_planner,
                    };
                    let replace_map = !req.profile_name.is_empty()
                        || !req.map_path.is_empty()
                        || !req.map_id.is_empty()
                        || target_mode != enums::NavigationControlMode::AUTONOMY;
                    if replace_map {
                        self.map_path = req.map_path.clone();
                        self.map_id = req.map_id.clone();
                        self.map_content_epoch = req.map_content_epoch;
                        self.map_frame = if req.map_frame.is_empty() { "map".to_owned() } else { req.map_frame.clone() };
                        self.loc_gate.set_expected_map_id(&self.map_id);
                    }
                    self.refresh_static_terrain();
                    if self.has_valid_static_map() {
                        let _ = self.planner.submit(PlanWorkerJob::Prewarm {
                            request_id: req.request_id.clone(),
                            map_path: PathBuf::from(&self.map_path),
                            identity: self.map_identity(),
                            options: self.cfg.topo_options,
                        });
                    }
                    self.meta.authority_label = control_mode_name(target_mode).to_owned();
                    (true, format!("mode:{}", control_mode_name(target_mode)))
                }
            }
            enums::NavigationCommandKind::RESUME_AUTONOMY => {
                if self.estop {
                    (false, "estop_active".to_owned())
                } else {
                    self.operator.clear("resume_autonomy");
                    if self.hold_reason != "estop_latched" { self.hold_reason.clear(); }
                    self.meta.authority_label = control_mode_name(self.control_mode).to_owned();
                    (true, "autonomy_resumed".to_owned())
                }
            }
            enums::NavigationCommandKind::PREWARM_MAP => {
                let target_path = if !req.map_path.trim().is_empty() { req.map_path.trim() } else { self.map_path.trim() };
                if !target_path.is_empty() && Path::new(target_path).is_file() {
                    let same = target_path == self.map_path.trim();
                    let cur = self.map_identity();
                    let target_id = if !req.map_id.trim().is_empty() { req.map_id.trim().to_owned() } else if same { cur.map_id } else { "prewarm_map".to_owned() };
                    let target_epoch = if req.map_content_epoch > 0 { req.map_content_epoch } else if same { cur.content_epoch } else { 1 };
                    let target_frame = if !req.map_frame.trim().is_empty() { req.map_frame.trim().to_owned() } else { cur.frame_id };
                    let _ = self.planner.submit(PlanWorkerJob::Prewarm {
                        request_id: req.request_id.clone(),
                        map_path: PathBuf::from(target_path),
                        identity: TopoMapIdentity::new(target_id, target_epoch, target_frame),
                        options: self.cfg.topo_options,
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
            | enums::NavigationCommandKind::DAMP
            | enums::NavigationCommandKind::SWITCH_PROFILE
            | enums::NavigationCommandKind::ENTER_EXTERNAL
            | enums::NavigationCommandKind::EXIT_EXTERNAL
            | enums::NavigationCommandKind::ENABLE_EXTERNAL => {
                let is_damp = req.kind == enums::NavigationCommandKind::DAMP;
                if is_damp {
                    self.estop = true;
                    self.hold_reason = "estop_latched".to_owned();
                    self.cancel_all_motion_tasks("damp", "damp", "", now_s, pubs);
                }
                let allow_under_estop = matches!(
                    req.kind,
                    enums::NavigationCommandKind::DISABLE_MOTORS
                        | enums::NavigationCommandKind::DAMP
                        | enums::NavigationCommandKind::EXIT_EXTERNAL
                );
                if self.estop && !allow_under_estop {
                    (false, "estop_active".to_owned())
                } else if req.request_id.trim().is_empty() {
                    (false, "empty_request_id".to_owned())
                } else if pubs.posture_req.matched_subscribers() == 0 {
                    (false, "driver_posture_unavailable".to_owned())
                } else if self.pending_posture.is_some() && !is_damp {
                    (false, "posture_request_in_progress".to_owned())
                } else {
                    if is_damp && self.pending_posture.is_some() {
                        self.abort_pending_posture("preempted_by_damp", pubs);
                    }
                    if matches!(req.kind, enums::NavigationCommandKind::DISABLE_MOTORS | enums::NavigationCommandKind::ENTER_EXTERNAL) {
                        self.cancel_all_motion_tasks("posture_command", "posture_command", "", now_s, pubs);
                    }
                    let now = Instant::now();
                    let pending = PendingPosture {
                        task_id: req.task_id.clone(),
                        request_id: req.request_id.clone(),
                        client_id: if req.client_id.trim().is_empty() { self.boot_id.clone() } else { req.client_id.clone() },
                        action: req.kind,
                        profile_name: req.profile_name.clone(),
                        external_session_id: req.external_session_id.clone(),
                        phase: PosturePhase::Prepare,
                        started_at: now,
                        last_pub_at: now,
                        zero_barrier_until: None,
                        stop_entered_driver_count: self.stop_evidence.driver_sample_count,
                    };
                    self.publish_posture_req(&pending, 0, pubs);
                    self.pending_posture = Some(pending);
                    return;
                }
            }
            _ => (false, "unsupported_command_kind".to_owned()),
        };

        self.nav_cmd_cache.insert(req.request_id.clone(), (req.kind, accepted, reason.clone(), ()), mono_s);
        self.publish_nav_ack(pubs, req.task_id.clone(), req.request_id.clone(), req.kind, accepted, false, reason);
    }

    pub(super) fn update_odom_clock(&mut self, odom_stamp_s: f64, mono_s: f64) {
        if !odom_stamp_s.is_finite() || odom_stamp_s <= 0.0 {
            return;
        }
        let extrapolated = if self.meta.odom_clock_origin_s.is_some() && self.last_odom_mono_s >= 0.0 {
            self.meta.last_odom_rel_s + (mono_s - self.last_odom_mono_s).clamp(0.0, 0.20)
        } else {
            self.meta.last_odom_rel_s
        };
        if let Some(origin) = self.meta.odom_clock_origin_s {
            let delta = odom_stamp_s - origin;
            if delta >= self.meta.last_odom_rel_s && delta <= self.meta.last_odom_rel_s + 10.0 {
                self.meta.last_odom_rel_s = delta.max(extrapolated);
            } else {
                self.meta.last_odom_rel_s = extrapolated;
                if delta < 0.0 || delta > self.meta.last_odom_rel_s + 10.0 {
                    self.meta.odom_clock_origin_s = Some(odom_stamp_s - self.meta.last_odom_rel_s);
                }
            }
        } else {
            self.meta.odom_clock_origin_s = Some(odom_stamp_s);
            self.meta.last_odom_rel_s = 0.0;
        }
        self.last_odom_mono_s = mono_s;
    }

    pub(super) fn scan_clock_s(&self, mono_s: f64) -> f64 {
        if self.meta.odom_clock_origin_s.is_some() {
            let dt = if self.last_odom_mono_s >= 0.0 { (mono_s - self.last_odom_mono_s).clamp(0.0, 0.20) } else { 0.0 };
            self.meta.last_odom_rel_s + dt
        } else {
            mono_s
        }
    }

    pub(super) fn check_inspection_task_id(&self, task_id: &str) -> Result<(), String> {
        let active = &self.inspection_exec.status().task_id;
        if !task_id.is_empty() && active.as_slice() != task_id.as_bytes() {
            return Err(if active.is_empty() { "inspection_not_active" } else { "task_id_mismatch" }.to_owned());
        }
        Ok(())
    }

    pub(super) fn handle_inspection_request(
        &mut self,
        req: &msg::InspectionTaskRequest,
        now_s: f64,
        pubs: &NavdPubs,
    ) {
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        let pub_ack = |accepted: bool, reason: String| {
            let _ = pubs.insp_ack.publish(&msg::InspectionTaskAck {
                header: now_header("map"), task_id: req.task_id.clone(),
                request_id: req.request_id.clone(), kind: req.kind, accepted, reason,
            });
        };
        if let Some((accepted, _, reason, ())) =
            lookup_cmd_cache(&mut self.insp_cmd_cache, &req.request_id, req.kind, mono_s)
        {
            pub_ack(accepted, reason);
            return;
        }
        let (accepted, reason) = match req.kind {
            enums::InspectionCommandKind::START => {
                if let Err(reason) = self.check_autonomy_admission(mono_s, false, true) {
                    (false, reason)
                } else if let Some(store) = self.inspection_store.as_ref() {
                    if let Some(route) = store.get(self.map_id.as_bytes(), req.route_id.as_bytes()) {
                        if req.route_revision != 0 && route.revision != req.route_revision {
                            (false, "route_revision_mismatch".to_owned())
                        } else {
                            match self.inspection_exec.start(
                                route, req.task_id.as_bytes().to_vec(), req.request_id.as_bytes().to_vec(),
                                self.map_id.as_bytes(), self.map_content_epoch.max(1), now_s,
                            ) {
                                Ok(()) => {
                                    self.cancel_active_waypoint_mission("preempted_by_inspection");
                                    self.meta.inspection_goal_dispatched = false;
                                    (true, "started".to_owned())
                                }
                                Err(err) => (false, bytes_str(&err)),
                            }
                        }
                    } else {
                        (false, "route_not_found".to_owned())
                    }
                } else {
                    (false, "inspection_store_unconfigured".to_owned())
                }
            }
            enums::InspectionCommandKind::PAUSE | enums::InspectionCommandKind::CANCEL => {
                let is_pause = req.kind == enums::InspectionCommandKind::PAUSE;
                if let Err(rej) = self.check_inspection_task_id(&req.task_id) {
                    (false, rej)
                } else {
                    let ok = if is_pause {
                        self.inspection_exec.request_pause(req.reason.as_bytes(), req.request_id.as_bytes(), now_s)
                    } else {
                        self.inspection_exec.request_cancel(req.reason.as_bytes(), req.request_id.as_bytes(), now_s)
                    };
                    if ok {
                        self.cancel_active_goal(if is_pause { "inspection_paused" } else { "inspection_cancelled" }, pubs);
                        self.meta.inspection_goal_dispatched = false;
                        if is_pause { self.inspection_exec.commit_pause(now_s); } else { self.inspection_exec.commit_cancel(now_s); }
                        (true, if is_pause { "paused" } else { "cancelled" }.to_owned())
                    } else {
                        (false, if is_pause { "inspection_not_running" } else { "inspection_not_active" }.to_owned())
                    }
                }
            }
            enums::InspectionCommandKind::RESUME => {
                if let Err(rej) = self.check_inspection_task_id(&req.task_id)
                    .and_then(|()| self.check_autonomy_admission(mono_s, false, true))
                {
                    (false, rej)
                } else if self.inspection_exec.resume(
                    self.map_id.as_bytes(), self.map_content_epoch.max(1), now_s, req.request_id.as_bytes(),
                ) {
                    self.meta.inspection_goal_dispatched = false;
                    (true, "resumed".to_owned())
                } else {
                    (false, "inspection_not_paused".to_owned())
                }
            }
            _ => (false, "unknown_inspection_command".to_owned()),
        };

        self.insp_cmd_cache.insert(req.request_id.clone(), (req.kind, accepted, reason.clone(), ()), mono_s);
        pub_ack(accepted, reason);
    }

    pub(super) fn advance_inspection(&mut self, now_s: f64, mono_s: f64) {
        self.inspection_exec.tick(now_s);
        if self.inspection_exec.route_completion_pending() {
            let (_, reason, zero_confirmed) = self.stop_evidence.evaluate(
                self.is_zero_output(), self.cfg.publish_cmd_vel, mono_s, self.cfg.driver_control_max_age_s,
            );
            if zero_confirmed {
                self.inspection_exec.commit_route_completion(now_s);
            } else if self.inspection_exec.status().reason == b"route_stop_requested" {
                self.inspection_exec.mark_stop_confirmation_failed(reason.as_bytes(), now_s);
            }
            return;
        }
        let Some(pose) = self.pose_tf else { return };
        if pose.stamp_s <= self.meta.inspection_odom_stamp_s {
            return;
        }
        self.meta.inspection_odom_stamp_s = pose.stamp_s;
        if self.inspection_exec.status().state == InspectionRunState::Settling as i32
            && self.stop_evidence.odom_at_s == self.last_odom_mono_s
        {
            self.inspection_exec.on_arrival_sample(
                ArrivalSample {
                    sample_time_s: now_s - (mono_s - self.last_odom_mono_s),
                    linear_speed_mps: self.stop_evidence.measured_linear_mps,
                    angular_speed_radps: self.stop_evidence.measured_angular_rad_s,
                },
                now_s,
            );
        }
    }

    pub(super) fn tick_inspection(&mut self, now_s: f64, pubs: &NavdPubs) {
        let active = self.inspection_exec.active();
        if active {
            let mono_s = self.start_instant.elapsed().as_secs_f64();
            self.advance_inspection(now_s, mono_s);
            if let Some(act) = self.inspection_exec.pending_action() {
                let st = self.inspection_exec.status().clone();
                let req = msg::InspectionEvidenceRequest {
                    header: now_header("map"),
                    request_id: bytes_str(&act.request_id),
                    task_id: bytes_str(&act.task_id),
                    route_id: bytes_str(&act.route_id),
                    route_revision: act.route_revision,
                    map_id: bytes_str(&st.map_id),
                    map_content_epoch: st.map_content_epoch,
                    point_index: act.point_index as u32,
                    action: bytes_str(&act.action),
                    deadline_s: st.deadline_s,
                };
                if pubs.insp_evid_req.publish(&req).is_ok() {
                    self.inspection_exec.on_action_started(&act.request_id, now_s);
                }
            }
            if !self.meta.inspection_goal_dispatched
                && self.pose.is_some()
                && self.check_autonomy_admission(mono_s, true, false).is_ok()
            {
                if let Some(pt) = self.inspection_exec.pending_goal().cloned() {
                    let st = self.inspection_exec.status().clone();
                    let task_id = bytes_str(&st.task_id);
                    let req_id = format!("insp-{}-{}", task_id, st.point_index);
                    self.inspection_exec.on_planning_started(now_s);
                    match self.start_goal(
                        task_id, req_id, [pt.x_m, pt.y_m, pt.z_m], pt.yaw_rad, pt.has_yaw,
                        pt.position_tolerance_m, None, true, false, pubs,
                    ) {
                        Ok(()) => {
                            self.meta.inspection_goal_dispatched = true;
                            self.inspection_exec.on_plan_ready(now_s);
                        }
                        Err(reason) => self.inspection_exec.on_leg_failed(reason.as_bytes(), now_s),
                    }
                }
            }
        }

        let mut events = Vec::new();
        let startup_replayed = self.pending_startup_inspection_event.take().map(|ev| events.push((ev, false))).is_some();
        for ev in self.inspection_exec.take_task_events() {
            events.push((ev, true));
        }
        let had_events = !events.is_empty();
        let mut had_new_events = false;
        for (ev, needs_persist) in events {
            if needs_persist {
                had_new_events = true;
                if let Some(ref persist) = self.inspection_persist {
                    persist.enqueue_checkpoint(ev.clone());
                }
            }
            let s = insp_status_msg(&ev.status);
            let _ = pubs.insp_event_pub.publish(&msg::InspectionTaskEvent {
                header: s.header, boot_id: self.boot_id.clone(), event_sequence: ev.sequence, kind: ev.kind,
                task_id: s.task_id, request_id: bytes_str(&ev.request_id), state: s.state,
                map_id: bytes_str(&ev.status.map_id), map_content_epoch: ev.status.map_content_epoch,
                route_id: s.route_id, route_revision: s.route_revision,
                point_index: s.point_index, point_count: s.point_count,
                loop_index: s.loop_index, retry_count: s.retry_count,
                action: s.action, action_request_id: s.action_request_id,
                evidence_id: s.evidence_id, reason: s.reason,
            });
        }
        if had_new_events {
            if let Some(ref persist) = self.inspection_persist {
                persist.enqueue_run_status(self.inspection_exec.status().clone());
            }
        }
        if active || had_events || startup_replayed {
            let _ = pubs.insp_status.publish(&insp_status_msg(self.inspection_exec.status()));
        }
    }
}
