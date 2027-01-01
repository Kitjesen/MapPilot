//! Multi-point waypoint mission orchestration, stitched 3D chain planning,
//! mapless multi-leg fallback, smooth via-point progression, and multi-leg preview.

use super::goal_flow::{DispatchOpts, StaticPlanTarget};
use super::*;
use lingtu_nav_mission::{
    load_waypoint_checkpoint, parse_resume_checkpoint_reason, waypoint_checkpoint_path, ChunkStep,
    MissionAction, WaypointMission,
};
use lingtu_nav_rt::navd::append_stitched_leg;

fn is_geo_route_mission(task_id: &str, reason: &str) -> bool {
    task_id.starts_with("geo-route-") || reason.starts_with("geo_route:")
}

#[derive(Clone, Debug)]
pub(super) struct ViaMilestone {
    pub(super) step: ChunkStep,
    pub(super) path_index: usize,
    pub(super) snapped_xyz: [f64; 3],
    pub(super) reached: bool,
}

impl NavdRuntime {
    fn check_waypoints_geofence(&self, waypoints: &[msg::WaypointItem]) -> Result<(), String> {
        for (i, item) in waypoints.iter().enumerate() {
            let p = &item.pose.position;
            if let Some(zone) = self.geofence.violated_zone_3d(p.x, p.y, p.z) {
                return Err(format!("waypoint_{i}_in_geofence:{zone}"));
            }
        }
        Ok(())
    }

    fn validate_mapless_leg(&self, cur: [f64; 3], tgt: [f64; 3]) -> Result<(), String> {
        if let Some(z) = self.geofence.violated_zone_3d(tgt[0], tgt[1], tgt[2]) {
            return Err(format!("goal_in_geofence:{z}"));
        }
        if let Some(z) = self.geofence.segment_violates_3d(cur, tgt) {
            return Err(format!("path_crosses_geofence:{z}"));
        }
        if !mapless_vertical_walkable(cur, tgt) {
            return Err("goal_vertical_unreachable".to_owned());
        }
        Ok(())
    }

    fn step_mapless_leg(
        &mut self,
        stitched: &mut Vec<[f64; 3]>,
        cur: [f64; 3],
        cur_yaw: f64,
        tgt: [f64; 3],
        max_expansions: i32,
        budget_s: f64,
    ) -> Result<(u32, u32, f64, [f64; 3], f64), String> {
        self.validate_mapless_leg(cur, tgt)?;
        let leg_pts = if (tgt[0] - cur[0]).hypot(tgt[1] - cur[1]) <= 5.5 {
            self.scene
                .plan_local_detour_with_budget(cur, cur_yaw, tgt, &self.geofence, max_expansions, budget_s)
                .unwrap_or_else(|| sample_straight_line(cur, tgt, 0.35))
        } else {
            sample_straight_line(cur, tgt, 0.35)
        };
        let leg_dist: f64 = leg_pts
            .windows(2)
            .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]).hypot(w[1][2] - w[0][2]))
            .sum();
        let (start_i, count) = append_stitched_leg(stitched, &leg_pts);
        let snapped = *stitched.last().unwrap_or(&tgt);
        Ok((start_i, count, leg_dist, snapped, (snapped[1] - cur[1]).atan2(snapped[0] - cur[0])))
    }

    pub(super) fn handle_waypoint_leg_failed(
        &mut self,
        reason: &str,
        mono_s: f64,
        preempt_pubs: Option<&NavdPubs>,
    ) {
        let Some(action) = self.waypoint_mission.as_mut().map(|m| m.on_leg_failed(reason, mono_s)) else {
            return;
        };
        self.meta.waypoint_status_dirty = true;
        match action {
            MissionAction::DispatchChunk { continue_motion } => {
                self.meta.waypoint_pending_dispatch = Some(if preempt_pubs.is_some() { false } else { continue_motion });
            }
            MissionAction::Finished | MissionAction::Failed(_) => {
                if let Some(pubs) = preempt_pubs {
                    self.preempt_active_goal("waypoint_mission_terminated", "waypoint_mission_terminated", pubs);
                    self.reset_goal_executors();
                    self.clear_global_path(Some(pubs));
                    self.clear_local_path(Some(pubs));
                }
            }
            MissionAction::None => {}
        }
    }

    pub(super) fn cancel_active_waypoint_mission(&mut self, reason: &str) {
        if let Some(m) = self.waypoint_mission.as_mut().filter(|m| m.is_active()) {
            m.cancel(reason);
            self.meta.waypoint_pending_dispatch = None;
            self.meta.waypoint_status_dirty = true;
        }
    }

    pub(super) fn handle_waypoint_request(
        &mut self,
        req: &msg::WaypointMissionRequest,
        now_s: f64,
        mono_s: f64,
        pubs: &NavdPubs,
    ) {
        let map_frame = self.map_frame.clone();
        let pub_ack = |task_id: String, accepted: bool, duplicate: bool, reason: String, wc: u32, ci: u32| {
            let _ = pubs.wp_ack.publish(&msg::WaypointMissionAck {
                header: now_header(&map_frame), task_id, request_id: req.request_id.clone(),
                kind: req.kind, accepted, duplicate, reason, waypoint_count: wc, current_index: ci,
            });
        };
        if let Some((accepted, _, reason, (wc, ci))) =
            commands::lookup_cmd_cache(&mut self.wp_cmd_cache, &req.request_id, req.kind, mono_s)
        {
            pub_ack(req.task_id.clone(), accepted, true, reason, wc, ci);
            return;
        }

        let (accepted, reason, effective_task_id) = match req.kind {
            enums::WaypointCommandKind::START => self.handle_waypoint_start(req, now_s, mono_s, pubs),
            enums::WaypointCommandKind::APPEND
            | enums::WaypointCommandKind::SKIP_CURRENT
            | enums::WaypointCommandKind::JUMP_TO
            | enums::WaypointCommandKind::PAUSE
            | enums::WaypointCommandKind::RESUME
            | enums::WaypointCommandKind::CANCEL => self.handle_waypoint_active_cmd(req, mono_s, pubs),
            _ => (false, "unknown_waypoint_command".to_owned(), req.task_id.clone()),
        };

        let (wc, ci) = self.waypoint_mission.as_ref().map_or((0, 0), |m| (m.waypoints.len() as u32, m.current_index as u32));
        self.wp_cmd_cache.insert(req.request_id.clone(), (req.kind, accepted, reason.clone(), (wc, ci)), mono_s);
        pub_ack(effective_task_id, accepted, false, reason, wc, ci);
        self.publish_waypoint_status_if_needed(pubs, mono_s, true);
    }

    fn handle_waypoint_start(
        &mut self,
        req: &msg::WaypointMissionRequest,
        now_s: f64,
        mono_s: f64,
        pubs: &NavdPubs,
    ) -> (bool, String, String) {
        if let Err(reason) = self
            .check_autonomy_admission(mono_s, true, true)
            .and_then(|()| self.check_waypoints_geofence(&req.waypoints))
        {
            return (false, reason, req.task_id.clone());
        }
        let Some(pose) = self.pose else {
            return (false, "odometry_unavailable".to_owned(), req.task_id.clone());
        };
        let mut mission = match WaypointMission::start_from_request(req, pose, self.cfg.goal_reached_m) {
            Ok(m) => m,
            Err(e) => return (false, e, req.task_id.clone()),
        };
        // Restore home_xyz/reverse_leg/returning_home from local checkpoint when inline |cp= is absent.
        if req.target_index > 0 && parse_resume_checkpoint_reason(&req.reason).1.is_none() {
            if let Some(cp) = self
                .cfg
                .inspection_dir
                .as_ref()
                .and_then(|dir| load_waypoint_checkpoint(&waypoint_checkpoint_path(dir)).ok().flatten())
                .filter(|cp| cp.resumable && cp.task_id == mission.task_id)
            {
                mission.restore_checkpoint_nav_state(cp.home_xyz, cp.home_yaw, cp.reverse_leg, cp.returning_home);
            }
        }
        let tid = mission.task_id.clone();
        self.cancel_active_goal("preempted_by_waypoints", pubs);
        self.cancel_active_inspection("preempted_by_waypoints", now_s);
        self.waypoint_mission = Some(mission);
        self.meta.waypoint_pending_dispatch = None;
        self.meta.waypoint_status_dirty = true;
        match self.dispatch_waypoint_chunk(false, mono_s, pubs) {
            Ok(()) => (true, "started".to_owned(), tid),
            Err(e) => {
                if let Some(m) = self.waypoint_mission.as_mut() {
                    m.state = enums::WaypointMissionState::FAILED;
                    m.reason = e.clone();
                }
                (false, e, tid)
            }
        }
    }

    fn handle_waypoint_active_cmd(
        &mut self,
        req: &msg::WaypointMissionRequest,
        mono_s: f64,
        pubs: &NavdPubs,
    ) -> (bool, String, String) {
        if req.kind == enums::WaypointCommandKind::APPEND {
            if let Err(err) = self.check_waypoints_geofence(&req.waypoints) {
                return (false, err, req.task_id.clone());
            }
        } else if req.kind == enums::WaypointCommandKind::RESUME {
            if let Err(err) = self.check_autonomy_admission(mono_s, false, true) {
                return (false, err, req.task_id.clone());
            }
        }
        let Some(m) = self.waypoint_mission.as_mut() else {
            return (false, "waypoint_mission_not_active".to_owned(), req.task_id.clone());
        };
        let tid = m.task_id.clone();
        let (res, ok_label, stop_reason) = match req.kind {
            enums::WaypointCommandKind::APPEND => (m.append_waypoints(&req.waypoints).map(Some), "appended", None),
            enums::WaypointCommandKind::SKIP_CURRENT => (m.skip_current(&req.reason, mono_s).map(Some), "skipped", None),
            enums::WaypointCommandKind::JUMP_TO => (m.jump_to(req.target_index as usize, &req.reason).map(Some), "jumped", None),
            enums::WaypointCommandKind::RESUME => (m.resume(&req.reason).map(Some), "resumed", None),
            enums::WaypointCommandKind::PAUSE => (m.pause(&req.reason).map(|()| None), "paused", Some("waypoint_paused")),
            enums::WaypointCommandKind::CANCEL => {
                if m.is_active() {
                    m.cancel(&req.reason);
                    (Ok(None), "cancelled", Some("waypoint_cancelled"))
                } else {
                    (Err("waypoint_mission_not_active".to_owned()), "", None)
                }
            }
            _ => unreachable!(),
        };
        match res {
            Ok(Some(action)) => {
                if req.kind == enums::WaypointCommandKind::SKIP_CURRENT
                    && matches!(action, MissionAction::Finished | MissionAction::Failed(_))
                {
                    self.cancel_active_goal("waypoint_skipped_end", pubs);
                    self.smoother.reset();
                }
                self.meta.waypoint_status_dirty = true;
                self.apply_waypoint_action(action, mono_s, pubs);
                (true, ok_label.to_owned(), tid)
            }
            Ok(None) => {
                self.meta.waypoint_pending_dispatch = None;
                self.meta.waypoint_status_dirty = true;
                self.cancel_active_goal(stop_reason.unwrap(), pubs);
                self.smoother.reset();
                if req.kind == enums::WaypointCommandKind::PAUSE {
                    self.lifecycle_state = enums::NavigationLifecycle::PAUSED;
                }
                (true, ok_label.to_owned(), tid)
            }
            Err(e) => (false, e, tid),
        }
    }

    pub(super) fn apply_waypoint_action(&mut self, action: MissionAction, mono_s: f64, pubs: &NavdPubs) {
        match action {
            MissionAction::None => {}
            MissionAction::DispatchChunk { continue_motion } => {
                if let Err(err) = self.dispatch_waypoint_chunk(continue_motion, mono_s, pubs) {
                    if let Some(m) = self.waypoint_mission.as_mut() {
                        let next = m.on_leg_failed(&err, mono_s);
                        self.meta.waypoint_status_dirty = true;
                        if matches!(next, MissionAction::DispatchChunk { .. }) {
                            self.meta.waypoint_pending_dispatch = Some(false);
                        }
                    }
                }
            }
            MissionAction::Finished => {
                self.meta.waypoint_pending_dispatch = None;
                self.meta.waypoint_status_dirty = true;
                self.lifecycle_state = enums::NavigationLifecycle::SUCCESS;
                self.execution_state = enums::NavigationExecutionState::REACHED;
            }
            MissionAction::Failed(reason) => {
                self.meta.waypoint_pending_dispatch = None;
                self.meta.waypoint_status_dirty = true;
                self.lifecycle_state = enums::NavigationLifecycle::FAILED;
                self.meta.failure_code = reason;
            }
        }
    }

    /// Tick dwell / loop-wait timers and dispatch any queued waypoint chunks.
    pub(super) fn tick_waypoint_mission(&mut self, mono_s: f64, pubs: &NavdPubs) {
        if let Some(cont) = self.meta.waypoint_pending_dispatch.take() {
            if self.waypoint_mission.as_ref().is_some_and(WaypointMission::is_running) {
                self.apply_waypoint_action(MissionAction::DispatchChunk { continue_motion: cont }, mono_s, pubs);
            }
        }
        let tick_action = self.waypoint_mission.as_mut().map_or(MissionAction::None, |m| m.tick(mono_s));
        if tick_action != MissionAction::None {
            self.meta.waypoint_status_dirty = true;
            self.apply_waypoint_action(tick_action, mono_s, pubs);
        }
        let periodic = self.waypoint_mission.as_ref().is_some_and(WaypointMission::is_active)
            && mono_s - self.meta.last_waypoint_status_pub_s >= 0.25;
        self.publish_waypoint_status_if_needed(pubs, mono_s, periodic);
    }

    pub(super) fn publish_waypoint_status_if_needed(&mut self, pubs: &NavdPubs, mono_s: f64, force: bool) {
        if !(force || self.meta.waypoint_status_dirty) {
            return;
        }
        let Some(ref m) = self.waypoint_mission else { return };
        let _ = pubs.wp_status.publish(&m.status_msg(&self.map_frame, self.pose.map(|(p, _)| p), mono_s));
        self.meta.waypoint_status_dirty = false;
        self.meta.last_waypoint_status_pub_s = mono_s;
    }

    fn commit_passed_vias(&mut self, passed_steps: &[(ChunkStep, Option<ChunkStep>)]) {
        if passed_steps.is_empty() {
            return;
        }
        self.mppi_local.on_new_path();
        if let Some(mission) = self.waypoint_mission.as_mut() {
            for (step, next_planned) in passed_steps {
                mission.on_via_passed(step, next_planned.as_ref());
            }
        }
        self.meta.waypoint_status_dirty = true;
    }

    /// Advance through intermediate pass-through waypoints smoothly without braking.
    pub(super) fn advance_via_milestones(&mut self, pos: [f64; 3]) {
        let Some(g) = self.active_goal.as_mut() else { return };
        g.sync_ground_z(pos[2]);
        if !g.from_waypoints || g.via_milestones.len() <= 1 || g.reference_path.len() < 2 {
            return;
        }
        let n_via = g.via_milestones.len() - 1;
        let Some(first_unreached) = g.via_milestones[..n_via].iter().position(|m| !m.reached) else {
            return;
        };
        let path_len = g.reference_path.len();
        let via_idx = g.via_milestones[first_unreached].path_index.min(path_len - 1);
        let search_lo = g.via_cursor_idx.min(path_len - 2);
        let base_hi = via_idx.max(search_lo + 1).min(path_len - 1);
        let limit = (via_idx + 12).min(path_len - 1);
        let search_hi = g.incoming_tangent_xy(search_lo, via_idx).map_or(base_hi, |in_dir| {
            g.scan_non_reversing_ahead(base_hi, in_dir, -0.15, f64::INFINITY, |_, _, idx| idx < limit)
        });
        let sub_slice = &g.reference_path[search_lo..=search_hi];
        let local_nearest = if sub_slice.len() >= 2 { search_lo + nearest_path_segment(sub_slice, pos).0 } else { search_lo };
        g.via_cursor_idx = g.via_cursor_idx.max(local_nearest);

        let h_tol = self.cfg.goal_height_tolerance_m;
        let mut passed_steps = Vec::new();
        for i in first_unreached..n_via {
            if g.via_milestones[i].reached { continue; }
            let m = &g.via_milestones[i];
            let rad = m.step.acceptance_radius_m.max(0.45);
            let d_xy = (pos[0] - m.snapped_xyz[0]).hypot(pos[1] - m.snapped_xyz[1]);
            if (pos[2] - m.snapped_xyz[2]).abs() > h_tol
                || !(d_xy <= rad || (g.via_cursor_idx > m.path_index && d_xy <= (rad * 1.8).max(0.80)))
            {
                break;
            }
            g.via_milestones[i].reached = true;
            g.via_cursor_idx = g.via_cursor_idx.max(g.via_milestones[i].path_index);
            g.max_speed_mps = g.via_milestones[i + 1].step.max_speed_mps;
            passed_steps.push((g.via_milestones[i].step.clone(), g.via_milestones.get(i + 1).map(|nm| nm.step.clone())));
        }
        self.commit_passed_vias(&passed_steps);
    }

    /// Guard against MPPI reporting terminal `Reached` while intermediate via-waypoints remain.
    pub(super) fn force_advance_next_via(&mut self) {
        let passed = self.active_goal.as_mut().and_then(|g| {
            let n_via = g.via_milestones.len().checked_sub(1)?;
            let idx = g.via_milestones[..n_via].iter().position(|m| !m.reached)?;
            g.via_milestones[idx].reached = true;
            g.via_cursor_idx = g.via_cursor_idx.max(g.via_milestones[idx].path_index);
            g.max_speed_mps = g.via_milestones[idx + 1].step.max_speed_mps;
            Some((g.via_milestones[idx].step.clone(), g.via_milestones.get(idx + 1).map(|m| m.step.clone())))
        });
        if let Some(pair) = passed {
            self.commit_passed_vias(&[pair]);
        }
    }

    pub(super) fn remaining_waypoint_chunk(&self) -> Option<(Vec<ChunkStep>, i32)> {
        let g = self.active_goal.as_ref().filter(|g| g.from_waypoints)?;
        let failure_policy = self.waypoint_mission.as_ref().map_or(enums::WaypointFailurePolicy::STOP, |m| m.failure_policy);
        let remaining: Vec<ChunkStep> = if !g.via_milestones.is_empty() {
            g.via_milestones.iter().filter(|m| !m.reached).map(|m| m.step.clone()).collect()
        } else {
            g.chunk_steps.clone()
        };
        (!remaining.is_empty()).then_some((remaining, failure_policy))
    }

    /// Dispatch the current continuous through-waypoint chunk (static 3D MLS or mapless 3D detour).
    pub(super) fn dispatch_waypoint_chunk(
        &mut self,
        continue_motion: bool,
        mono_s: f64,
        pubs: &NavdPubs,
    ) -> Result<(), String> {
        self.check_autonomy_admission(mono_s, true, false)?;
        let Some((start_pos, start_yaw)) = self.pose else { return Err("odometry_unavailable".to_owned()) };
        let Some((task_id, mission_reason, chunk, failure_policy)) = self
            .waypoint_mission
            .as_ref()
            .map(|m| (m.task_id.clone(), m.reason.clone(), m.build_next_chunk(), m.failure_policy))
        else {
            return Err("waypoint_mission_not_active".to_owned());
        };
        let Some(terminal) = chunk.last().cloned() else { return Err("empty_waypoint_chunk".to_owned()) };
        let first_speed = chunk[0].max_speed_mps;
        let req_id = format!("wp-{}-{}-{}", task_id, chunk[0].waypoint_index, self.meta.plan_job_seq + 1);
        let keep_running = self.can_continue_motion(continue_motion);
        let opts = DispatchOpts {
            keep_running, cancel_insp: false, cancel_wp: false,
            clear_global: self.has_configured_static_map(),
            seg_reason: "preempted_by_waypoints", goal_reason: "superseded_by_waypoint_chunk",
        };

        if self.has_configured_static_map() {
            let mut new_goal = ActiveGoal::new(task_id, req_id, terminal.xyz, terminal.acceptance_radius_m);
            new_goal.goal_yaw = terminal.yaw.unwrap_or(0.0);
            new_goal.align_terminal_yaw = terminal.yaw.is_some();
            new_goal.max_speed_mps = first_speed;
            new_goal.planning = true;
            new_goal.from_waypoints = true;
            new_goal.chunk_steps = chunk.clone();
            self.dispatch_static_or_guard(
                new_goal, (start_pos, start_yaw),
                StaticPlanTarget::WaypointChain { chunk, failure_policy, radius_m: terminal.acceptance_radius_m },
                opts, "planning_waypoint_chain", 0.0, mono_s, false, pubs,
            )
            .unwrap()?;
            if !keep_running {
                if let Some(m) = self.waypoint_mission.as_mut() { m.state = enums::WaypointMissionState::PLANNING; }
            }
            return Ok(());
        }

        let follow_ground_z = is_geo_route_mission(&task_id, &mission_reason);
        let (stitched, milestones, skipped) =
            self.plan_mapless_chain(start_pos, start_yaw, &chunk, failure_policy, follow_ground_z)?;
        self.record_waypoint_inline_skips(&skipped, milestones.first().map(|m| &m.step));
        let actual_terminal = milestones.last().cloned().ok_or("empty_chain_path")?;

        let mut new_goal = ActiveGoal::new(
            task_id, req_id, actual_terminal.snapped_xyz, actual_terminal.step.acceptance_radius_m,
        );
        new_goal.from_waypoints = true;
        new_goal.follow_ground_z = follow_ground_z;
        super::goal_flow::apply_chain_milestones(&mut new_goal, milestones);
        self.activate_mapless_goal(
            new_goal, stitched, opts, true, false, "waypoint_chain_active", 0.0, mono_s, pubs,
        );
        self.counters.plans_started += 1;
        self.counters.plans_succeeded += 1;
        if let Some(m) = self.waypoint_mission.as_mut() {
            m.state = enums::WaypointMissionState::EXECUTING;
        }
        Ok(())
    }

    pub(super) fn plan_mapless_chain(
        &mut self,
        start_pos: [f64; 3],
        start_yaw: f64,
        chunk: &[ChunkStep],
        failure_policy: i32,
        follow_ground_z: bool,
    ) -> Result<(Vec<[f64; 3]>, Vec<ViaMilestone>, Vec<ChunkStep>), String> {
        let out = plan_chain_steps(
            chunk, failure_policy, (start_pos, start_yaw),
            |(cur_pos, cur_yaw), stitched, raw_step| {
                let mut step = raw_step.clone();
                if follow_ground_z { step.xyz[2] = cur_pos[2]; }
                match self.step_mapless_leg(stitched, *cur_pos, *cur_yaw, step.xyz, 900, 0.015) {
                    Ok((_, _, _, snapped, next_yaw)) => {
                        *cur_pos = snapped;
                        *cur_yaw = next_yaw;
                        Ok((step, snapped))
                    }
                    Err(err) => Err((err, false)),
                }
            },
        )?;
        let milestones = out.milestones.into_iter().map(|cm: ChainMilestone| ViaMilestone {
            step: cm.step, path_index: cm.path_index, snapped_xyz: cm.snapped_xyz, reached: false,
        }).collect();
        Ok((out.path, milestones, out.skipped))
    }

    pub(super) fn multi_plan_result_msg(
        &self,
        request_id: String,
        start: [f64; 3],
        planner: &str,
        o: MultiQueryOutcome,
    ) -> msg::MultiPlanResult {
        msg::MultiPlanResult {
            header: now_header(&self.map_frame), request_id, feasible: o.feasible,
            start_valid: o.start_valid, reason: o.reason, elapsed_ms: o.elapsed_ms,
            total_distance_m: o.total_distance_m, planner: planner.to_owned(),
            start: msg_point(start), ordered_indices: o.ordered_indices,
            legs: o.legs, path: msg_points(o.path),
        }
    }

    pub(super) fn handle_multi_plan_request(&mut self, req: msg::MultiPlanRequest, mono_s: f64, pubs: &NavdPubs) {
        let publish_err = |frame: &str, request_id: String, reason: &str, start_valid: bool, start: [f64; 3]| {
            let _ = pubs.multi_plan_res.publish(&msg::MultiPlanResult {
                header: now_header(frame), request_id, start_valid, reason: reason.to_owned(),
                planner: "octoplanner3d_rs".to_owned(), start: msg_point(start), ..Default::default()
            });
        };
        let Some((start_pos, start_yaw)) = begin_plan_query(
            &mut self.multi_plan_cache, &mut self.multi_plan_inflight, self.pose,
            &self.map_frame, self.geofence.map_no_go_corrupt(), &req.request_id, mono_s, 60.0,
            &pubs.multi_plan_res,
            |frame, req_id, start, reason| publish_err(frame, req_id, reason, false, start),
        ) else {
            return;
        };
        let waypoints: Vec<[f64; 3]> = req.waypoints.iter().map(|p| [p.x, p.y, p.z]).collect();
        if waypoints.is_empty() {
            publish_err(&self.map_frame, req.request_id, "waypoints_empty", true, start_pos);
            return;
        }
        if waypoints.iter().any(|p| !p.iter().all(|v| v.is_finite())) {
            publish_err(&self.map_frame, req.request_id, "invalid_waypoint_coordinates", true, start_pos);
            return;
        }
        let radius = if req.acceptance_radius_m.is_finite() && req.acceptance_radius_m > 0.01 {
            req.acceptance_radius_m
        } else {
            self.cfg.goal_reached_m
        };
        if self.has_valid_static_map() {
            self.submit_live_map_clear(mono_s, true);
            let common = self.build_plan_common((start_pos, start_yaw), radius);
            let req_id = req.request_id.clone();
            submit_query_job(
                &self.planner, &mut self.multi_plan_inflight, &req_id, mono_s,
                PlanWorkerJob::PlanMultiQuery {
                    request_id: req.request_id, common, waypoints,
                    optimize_order: req.optimize_order, closed_loop: req.closed_loop,
                },
            );
            return;
        }
        if self.has_configured_static_map() {
            publish_err(&self.map_frame, req.request_id, "static_map_missing", false, start_pos);
            return;
        }

        let outcome = plan_multi_legs(
            start_pos, &waypoints, req.optimize_order, req.closed_loop, (start_pos, start_yaw),
            |(cur, cur_yaw), stitched, _, tgt| {
                let res = self.step_mapless_leg(stitched, *cur, *cur_yaw, tgt, 600, 0.012);
                *cur = tgt;
                match res {
                    Ok((path_start_index, path_count, distance_m, _, next_yaw)) => {
                        *cur_yaw = next_yaw;
                        Ok((path_start_index, path_count, distance_m))
                    }
                    Err(reason) => Err(LegStepErr { reason, start_invalid: false, abort_all: false }),
                }
            },
        );
        let msg_out = self.multi_plan_result_msg(req.request_id.clone(), start_pos, "local_3d_mapless", outcome);
        if !req.request_id.is_empty() {
            self.multi_plan_cache.insert(req.request_id, msg_out.clone(), mono_s);
        }
        let _ = pubs.multi_plan_res.publish(&msg_out);
    }
}
