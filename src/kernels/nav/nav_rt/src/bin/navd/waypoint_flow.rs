//! Multi-point waypoint mission orchestration, stitched 3D chain planning,
//! mapless multi-leg fallback, smooth via-point progression, and multi-leg preview.

use super::goal_flow::{make_active_goal, PlannedRoute, StaticPlanTarget};
use super::*;
use lingtu_nav_rt::navd::ChainPlanOutcome;
use lingtu_nav_rt::waypoints::{
    load_waypoint_checkpoint, optimize_waypoint_order, parse_resume_checkpoint_reason,
    save_waypoint_checkpoint_atomic, waypoint_checkpoint_path, ChunkStep, MissionAction,
    WaypointMission,
};

#[derive(Clone, Debug)]
pub(super) struct ViaMilestone {
    pub(super) step: ChunkStep,
    pub(super) path_index: usize,
    pub(super) snapped_xyz: [f64; 3],
    pub(super) reached: bool,
}

fn append_stitched_leg(stitched: &mut Vec<[f64; 3]>, leg_pts: &[[f64; 3]]) -> (u32, u32) {
    let skip_first = stitched.last().is_some_and(|prev| {
        let first = leg_pts[0];
        (prev[0] - first[0]).hypot(prev[1] - first[1]) < 0.03
            && (prev[2] - first[2]).abs() < 0.03
    });
    let slice = if skip_first && leg_pts.len() > 1 {
        &leg_pts[1..]
    } else {
        leg_pts
    };
    let start_i = stitched.len() as u32;
    stitched.extend_from_slice(slice);
    (start_i, slice.len() as u32)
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

    fn plan_mapless_chain_leg(
        &mut self,
        cur: [f64; 3],
        cur_yaw: f64,
        tgt: [f64; 3],
        max_expansions: i32,
        budget_s: f64,
    ) -> Vec<[f64; 3]> {
        let dist_xy = (tgt[0] - cur[0]).hypot(tgt[1] - cur[1]);
        if dist_xy <= 5.5 {
            self.scene
                .plan_local_detour_with_budget(
                    cur,
                    cur_yaw,
                    tgt,
                    &self.geofence,
                    max_expansions,
                    budget_s,
                )
                .unwrap_or_else(|| sample_straight_line(cur, tgt, 0.35))
        } else {
            sample_straight_line(cur, tgt, 0.35)
        }
    }

    fn finish_waypoint_action(
        &mut self,
        action: MissionAction,
        mono_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) {
        self.waypoint_status_dirty = true;
        self.apply_waypoint_action(action, mono_s, goal_pub, path_pub, seg_status_pub);
        self.persist_waypoint_checkpoint();
    }
    pub(super) fn persist_waypoint_checkpoint(&self) {
        let Some(ref dir) = self.cfg.inspection_dir else {
            return;
        };
        let Some(ref m) = self.waypoint_mission else {
            return;
        };
        let cp = m.to_checkpoint(&self.map_id, "continue", now_seconds());
        let path = waypoint_checkpoint_path(dir);
        if let Err(err) = save_waypoint_checkpoint_atomic(&path, &cp) {
            eprintln!("lingtu_navd: failed to persist waypoint checkpoint: {err}");
        }
    }

    pub(super) fn cancel_active_waypoint_mission(&mut self, reason: &str) {
        if let Some(m) = self.waypoint_mission.as_mut() {
            if m.is_active() {
                m.cancel(reason);
                self.waypoint_pending_dispatch = None;
                self.waypoint_status_dirty = true;
                self.persist_waypoint_checkpoint();
            }
        }
    }

    pub(super) fn handle_waypoint_request(
        &mut self,
        req: &msg::WaypointMissionRequest,
        now_s: f64,
        mono_s: f64,
        ack_pub: &lingtu_zenoh_bus::TypedPublisher<msg::WaypointMissionAck>,
        status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::WaypointMissionStatus>,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) {
        if !req.request_id.is_empty() {
            if let Some((ck, ok, reason, wc, ci)) =
                self.wp_cmd_cache.get(&req.request_id, mono_s).cloned()
            {
                let (accepted, reason) = if ck == req.kind {
                    (ok, reason)
                } else {
                    (false, "request_id_conflict".to_owned())
                };
                let _ = ack_pub.publish(&msg::WaypointMissionAck {
                    header: now_header(&self.map_frame),
                    task_id: req.task_id.clone(),
                    request_id: req.request_id.clone(),
                    kind: req.kind,
                    accepted,
                    duplicate: true,
                    reason,
                    waypoint_count: wc,
                    current_index: ci,
                });
                return;
            }
        }

        let (accepted, reason, effective_task_id) = match req.kind {
            enums::WaypointCommandKind::START => {
                if let Err(reason) = self
                    .check_autonomy_admission(mono_s, true, true)
                    .and_then(|()| self.check_waypoints_geofence(&req.waypoints))
                {
                    (false, reason, req.task_id.clone())
                } else if let Some(pose) = self.pose {
                    match WaypointMission::start_from_request(req, pose, self.cfg.goal_reached_m) {
                        Ok(mut mission) => {
                            // Fallback: restore home_xyz/reverse_leg/returning_home from local
                            // checkpoint when resuming without inline |cp= metadata.
                            if req.target_index > 0
                                && parse_resume_checkpoint_reason(&req.reason).1.is_none()
                            {
                                if let Some(ref dir) = self.cfg.inspection_dir {
                                    let cp_path = waypoint_checkpoint_path(dir);
                                    if let Ok(Some(cp)) = load_waypoint_checkpoint(&cp_path) {
                                        if cp.resumable && cp.task_id == mission.task_id {
                                            mission.restore_checkpoint_nav_state(
                                                cp.home_xyz,
                                                cp.home_yaw,
                                                cp.reverse_leg,
                                                cp.returning_home,
                                            );
                                        }
                                    }
                                }
                            }
                            let tid = mission.task_id.clone();
                            self.cancel_active_goal(
                                "preempted_by_waypoints",
                                goal_pub,
                                seg_status_pub,
                            );
                            self.cancel_active_inspection("preempted_by_waypoints", now_s);
                            self.waypoint_mission = Some(mission);
                            self.waypoint_pending_dispatch = None;
                            self.waypoint_status_dirty = true;
                            match self.dispatch_waypoint_chunk(
                                false,
                                mono_s,
                                goal_pub,
                                path_pub,
                                seg_status_pub,
                            ) {
                                Ok(()) => {
                                    self.persist_waypoint_checkpoint();
                                    (true, "started".to_owned(), tid)
                                }
                                Err(e) => {
                                    if let Some(m) = self.waypoint_mission.as_mut() {
                                        m.state = enums::WaypointMissionState::FAILED;
                                        m.reason = e.clone();
                                    }
                                    self.persist_waypoint_checkpoint();
                                    (false, e, tid)
                                }
                            }
                        }
                        Err(e) => (false, e, req.task_id.clone()),
                    }
                } else {
                    (false, "odometry_unavailable".to_owned(), req.task_id.clone())
                }
            }
            enums::WaypointCommandKind::APPEND => {
                if let Err(err) = self.check_waypoints_geofence(&req.waypoints) {
                    (false, err, req.task_id.clone())
                } else if let Some(m) = self.waypoint_mission.as_mut() {
                    let tid = m.task_id.clone();
                    match m.append_waypoints(&req.waypoints) {
                        Ok(action) => {
                            self.finish_waypoint_action(
                                action,
                                mono_s,
                                goal_pub,
                                path_pub,
                                seg_status_pub,
                            );
                            (true, "appended".to_owned(), tid)
                        }
                        Err(e) => (false, e, tid),
                    }
                } else {
                    (false, "waypoint_mission_not_active".to_owned(), req.task_id.clone())
                }
            }
            enums::WaypointCommandKind::SKIP_CURRENT => {
                if let Some(m) = self.waypoint_mission.as_mut() {
                    let tid = m.task_id.clone();
                    match m.skip_current(&req.reason, mono_s) {
                        Ok(action) => {
                            if matches!(action, MissionAction::Finished | MissionAction::Failed(_))
                            {
                                self.cancel_active_goal(
                                    "waypoint_skipped_end",
                                    goal_pub,
                                    seg_status_pub,
                                );
                                self.smoother.reset();
                            }
                            self.finish_waypoint_action(
                                action,
                                mono_s,
                                goal_pub,
                                path_pub,
                                seg_status_pub,
                            );
                            (true, "skipped".to_owned(), tid)
                        }
                        Err(e) => (false, e, tid),
                    }
                } else {
                    (false, "waypoint_mission_not_active".to_owned(), req.task_id.clone())
                }
            }
            enums::WaypointCommandKind::JUMP_TO => {
                if let Some(m) = self.waypoint_mission.as_mut() {
                    let tid = m.task_id.clone();
                    match m.jump_to(req.target_index as usize, &req.reason) {
                        Ok(action) => {
                            self.finish_waypoint_action(
                                action,
                                mono_s,
                                goal_pub,
                                path_pub,
                                seg_status_pub,
                            );
                            (true, "jumped".to_owned(), tid)
                        }
                        Err(e) => (false, e, tid),
                    }
                } else {
                    (false, "waypoint_mission_not_active".to_owned(), req.task_id.clone())
                }
            }
            enums::WaypointCommandKind::PAUSE => {
                if let Some(m) = self.waypoint_mission.as_mut() {
                    let tid = m.task_id.clone();
                    match m.pause(&req.reason) {
                        Ok(()) => {
                            self.waypoint_pending_dispatch = None;
                            self.waypoint_status_dirty = true;
                            self.cancel_active_goal("waypoint_paused", goal_pub, seg_status_pub);
                            self.smoother.reset();
                            self.lifecycle_state = enums::NavigationLifecycle::PAUSED;
                            self.persist_waypoint_checkpoint();
                            (true, "paused".to_owned(), tid)
                        }
                        Err(e) => (false, e, tid),
                    }
                } else {
                    (false, "waypoint_mission_not_active".to_owned(), req.task_id.clone())
                }
            }
            enums::WaypointCommandKind::RESUME => {
                if let Err(reason) = self.check_autonomy_admission(mono_s, false, true) {
                    (false, reason, req.task_id.clone())
                } else if let Some(m) = self.waypoint_mission.as_mut() {
                    let tid = m.task_id.clone();
                    match m.resume(&req.reason) {
                        Ok(action) => {
                            self.finish_waypoint_action(
                                action,
                                mono_s,
                                goal_pub,
                                path_pub,
                                seg_status_pub,
                            );
                            (true, "resumed".to_owned(), tid)
                        }
                        Err(e) => (false, e, tid),
                    }
                } else {
                    (false, "waypoint_mission_not_active".to_owned(), req.task_id.clone())
                }
            }
            enums::WaypointCommandKind::CANCEL => {
                if let Some(m) = self.waypoint_mission.as_mut() {
                    let tid = m.task_id.clone();
                    if m.is_active() {
                        m.cancel(&req.reason);
                        self.waypoint_pending_dispatch = None;
                        self.waypoint_status_dirty = true;
                        self.cancel_active_goal("waypoint_cancelled", goal_pub, seg_status_pub);
                        self.smoother.reset();
                        self.persist_waypoint_checkpoint();
                        (true, "cancelled".to_owned(), tid)
                    } else {
                        (false, "waypoint_mission_not_active".to_owned(), tid)
                    }
                } else {
                    (false, "waypoint_mission_not_active".to_owned(), req.task_id.clone())
                }
            }
            _ => (
                false,
                "unknown_waypoint_command".to_owned(),
                req.task_id.clone(),
            ),
        };

        let (wc, ci) = self
            .waypoint_mission
            .as_ref()
            .map(|m| (m.waypoints.len() as u32, m.current_index as u32))
            .unwrap_or((0, 0));

        if !req.request_id.is_empty() {
            self.wp_cmd_cache.insert(
                req.request_id.clone(),
                (req.kind, accepted, reason.clone(), wc, ci),
                mono_s,
            );
        }
        let _ = ack_pub.publish(&msg::WaypointMissionAck {
            header: now_header(&self.map_frame),
            task_id: effective_task_id,
            request_id: req.request_id.clone(),
            kind: req.kind,
            accepted,
            duplicate: false,
            reason,
            waypoint_count: wc,
            current_index: ci,
        });
        self.publish_waypoint_status_if_needed(status_pub, mono_s, true);
    }

    pub(super) fn apply_waypoint_action(
        &mut self,
        action: MissionAction,
        mono_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) {
        match action {
            MissionAction::None => {}
            MissionAction::DispatchChunk { continue_motion } => {
                if let Err(err) = self.dispatch_waypoint_chunk(
                    continue_motion,
                    mono_s,
                    goal_pub,
                    path_pub,
                    seg_status_pub,
                ) {
                    if let Some(m) = self.waypoint_mission.as_mut() {
                        let next = m.on_leg_failed(&err, mono_s);
                        self.waypoint_status_dirty = true;
                        if matches!(next, MissionAction::DispatchChunk { .. }) {
                            self.waypoint_pending_dispatch = Some(false);
                        }
                    }
                }
            }
            MissionAction::Finished => {
                self.waypoint_pending_dispatch = None;
                self.waypoint_status_dirty = true;
                self.lifecycle_state = enums::NavigationLifecycle::SUCCESS;
                self.execution_state = enums::NavigationExecutionState::REACHED;
                self.persist_waypoint_checkpoint();
            }
            MissionAction::Failed(reason) => {
                self.waypoint_pending_dispatch = None;
                self.waypoint_status_dirty = true;
                self.lifecycle_state = enums::NavigationLifecycle::FAILED;
                self.failure_code = reason;
                self.persist_waypoint_checkpoint();
            }
        }
    }

    /// Tick dwell / loop-wait timers and dispatch any queued waypoint chunks.
    pub(super) fn tick_waypoint_mission(
        &mut self,
        mono_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
        status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::WaypointMissionStatus>,
    ) {
        if let Some(cont) = self.waypoint_pending_dispatch.take() {
            if self.waypoint_mission.as_ref().is_some_and(WaypointMission::is_running) {
                self.apply_waypoint_action(
                    MissionAction::DispatchChunk {
                        continue_motion: cont,
                    },
                    mono_s,
                    goal_pub,
                    path_pub,
                    seg_status_pub,
                );
            }
        }
        let tick_action = if let Some(m) = self.waypoint_mission.as_mut() {
            m.tick(mono_s)
        } else {
            MissionAction::None
        };
        if tick_action != MissionAction::None {
            self.waypoint_status_dirty = true;
            self.apply_waypoint_action(tick_action, mono_s, goal_pub, path_pub, seg_status_pub);
        }
        let periodic = self.waypoint_mission.as_ref().is_some_and(WaypointMission::is_active)
            && mono_s - self.last_waypoint_status_pub_s >= 0.25;
        self.publish_waypoint_status_if_needed(status_pub, mono_s, periodic);
    }

    pub(super) fn publish_waypoint_status_if_needed(
        &mut self,
        status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::WaypointMissionStatus>,
        mono_s: f64,
        force: bool,
    ) {
        if !(force || self.waypoint_status_dirty) {
            return;
        }
        let Some(ref m) = self.waypoint_mission else {
            return;
        };
        let pos = self.pose.map(|(p, _)| p);
        let msg = m.status_msg(&self.map_frame, pos, mono_s);
        let _ = status_pub.publish(&msg);
        self.waypoint_status_dirty = false;
        self.last_waypoint_status_pub_s = mono_s;
    }

    /// Advance through intermediate pass-through waypoints smoothly without braking.
    /// Searches strictly within a bounded monotonic window so self-intersecting routes
    /// (`RETURN_HOME`, `PING_PONG`, `LOOP`) never skip ahead onto a later leg.
    pub(super) fn advance_via_milestones(&mut self, pos: [f64; 3]) {
        let Some(g) = self.active_goal.as_mut() else {
            return;
        };
        if !g.from_waypoints || g.via_milestones.len() <= 1 || g.reference_path.len() < 2 {
            return;
        }
        let n_via = g.via_milestones.len() - 1;
        let first_unreached = match g.via_milestones[..n_via].iter().position(|m| !m.reached) {
            Some(idx) => idx,
            None => return,
        };
        let path_len = g.reference_path.len();
        let via_idx = g.via_milestones[first_unreached].path_index.min(path_len - 1);
        let search_lo = g.via_cursor_idx.min(path_len - 2);
        // Extend search past `via_idx` only along non-reversing continuation segments;
        // on 180-deg hairpins (PING_PONG), never let the return leg trigger `passed_along` early.
        let mut search_hi = via_idx.max(search_lo + 1).min(path_len - 1);
        let prev_i = via_idx.saturating_sub(3).max(search_lo);
        let (in_dx, in_dy) = (
            g.reference_path[via_idx][0] - g.reference_path[prev_i][0],
            g.reference_path[via_idx][1] - g.reference_path[prev_i][1],
        );
        let in_len = in_dx.hypot(in_dy);
        if in_len > 1e-4 {
            let (in_ux, in_uy) = (in_dx / in_len, in_dy / in_len);
            let limit = (via_idx + 12).min(path_len - 1);
            while search_hi < limit {
                let a = g.reference_path[search_hi];
                let b = g.reference_path[search_hi + 1];
                let sdx = b[0] - a[0];
                let sdy = b[1] - a[1];
                let seg = sdx.hypot(sdy);
                if seg > 1e-4 && (sdx * in_ux + sdy * in_uy) / seg < -0.15 {
                    break;
                }
                search_hi += 1;
            }
        }
        let sub_slice = &g.reference_path[search_lo..=search_hi];
        let local_nearest = if sub_slice.len() >= 2 {
            search_lo + nearest_path_segment(sub_slice, pos).0
        } else {
            search_lo
        };
        if local_nearest > g.via_cursor_idx {
            g.via_cursor_idx = local_nearest;
        }

        let h_tol = self.cfg.goal_height_tolerance_m;
        let mut passed_steps: Vec<(ChunkStep, Option<ChunkStep>)> = Vec::new();
        let mut next_speed: Option<Option<f64>> = None;

        for i in first_unreached..n_via {
            if g.via_milestones[i].reached {
                continue;
            }
            let (snapped_xyz, path_index, rad) = {
                let m = &g.via_milestones[i];
                (m.snapped_xyz, m.path_index, m.step.acceptance_radius_m.max(0.45))
            };
            let d_xy = (pos[0] - snapped_xyz[0]).hypot(pos[1] - snapped_xyz[1]);
            let d_z = (pos[2] - snapped_xyz[2]).abs();
            let direct_hit = d_xy <= rad && d_z <= h_tol;
            let passed_along = g.via_cursor_idx > path_index
                && d_xy <= (rad * 1.8).max(0.80)
                && d_z <= h_tol;
            if direct_hit || passed_along {
                g.via_milestones[i].reached = true;
                g.via_cursor_idx = g.via_cursor_idx.max(path_index);
                let next_step = g.via_milestones.get(i + 1).map(|nm| nm.step.clone());
                passed_steps.push((g.via_milestones[i].step.clone(), next_step));
                next_speed = Some(g.via_milestones[i + 1].step.max_speed_mps);
            } else {
                break;
            }
        }
        if let Some(spd) = next_speed {
            g.max_speed_mps = spd;
        }
        if !passed_steps.is_empty() {
            // Rebase MPPI path_cursor for the newly opened slice while keeping actuator continuity.
            self.mppi_local.on_new_path();
            if let Some(mission) = self.waypoint_mission.as_mut() {
                for (step, next_planned) in &passed_steps {
                    mission.on_via_passed(step, next_planned.as_ref());
                }
            }
            self.waypoint_status_dirty = true;
            // Avoid synchronous disk fsync on the 50 Hz control loop; discrete mission
            // transitions and leg completions persist the checkpoint.
        }
    }

    /// Guard against MPPI reporting terminal `Reached` while intermediate via-waypoints remain.
    pub(super) fn force_advance_next_via(&mut self) {
        let Some(g) = self.active_goal.as_mut() else {
            return;
        };
        if g.via_milestones.len() <= 1 {
            return;
        }
        let n_via = g.via_milestones.len() - 1;
        if let Some(idx) = g.via_milestones[..n_via].iter().position(|m| !m.reached) {
            g.via_milestones[idx].reached = true;
            g.via_cursor_idx = g.via_cursor_idx.max(g.via_milestones[idx].path_index);
            let step = g.via_milestones[idx].step.clone();
            let next_step = g.via_milestones.get(idx + 1).map(|m| m.step.clone());
            g.max_speed_mps = g.via_milestones[idx + 1].step.max_speed_mps;
            self.mppi_local.on_new_path();
            if let Some(mission) = self.waypoint_mission.as_mut() {
                mission.on_via_passed(&step, next_step.as_ref());
            }
            self.waypoint_status_dirty = true;
        }
    }

    pub(super) fn remaining_waypoint_chunk(&self) -> Option<(Vec<ChunkStep>, i32)> {
        let g = self.active_goal.as_ref()?;
        if !g.from_waypoints {
            return None;
        }
        let failure_policy = self
            .waypoint_mission
            .as_ref()
            .map(|m| m.failure_policy)
            .unwrap_or(enums::WaypointFailurePolicy::STOP);
        let remaining: Vec<ChunkStep> = if !g.via_milestones.is_empty() {
            g.via_milestones
                .iter()
                .filter(|m| !m.reached)
                .map(|m| m.step.clone())
                .collect()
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
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) -> Result<(), String> {
        self.check_autonomy_admission(mono_s, true, false)?;
        let Some((start_pos, start_yaw)) = self.pose else {
            return Err("odometry_unavailable".to_owned());
        };
        let Some((task_id, chunk, failure_policy)) = self.waypoint_mission.as_ref().map(|m| {
            (
                m.task_id.clone(),
                m.build_next_chunk(),
                m.failure_policy,
            )
        }) else {
            return Err("waypoint_mission_not_active".to_owned());
        };
        let Some(terminal) = chunk.last().cloned() else {
            return Err("empty_waypoint_chunk".to_owned());
        };
        let first_speed = chunk[0].max_speed_mps;
        let req_id = format!(
            "wp-{}-{}-{}",
            task_id,
            chunk[0].waypoint_index,
            self.plan_job_seq + 1
        );
        let keep_running = self.can_continue_motion(continue_motion);

        if self.has_valid_static_map() {
            self.cancel_pending_goal("superseded_by_waypoint_chunk", goal_pub);
            if !keep_running {
                self.preempt_active_goal(
                    "preempted_by_waypoints",
                    "superseded_by_waypoint_chunk",
                    goal_pub,
                    seg_status_pub,
                );
                self.reset_goal_executors();
                self.clear_global_path(Some(path_pub));
                self.recovery_state = enums::NavigationRecoveryState::IDLE;
            }

            self.goal_epoch_seq += 1;
            let goal_epoch = self.goal_epoch_seq;
            let (plan_job_id, cancel_flag) = self.submit_static_plan_job(
                task_id.clone(),
                req_id.clone(),
                (start_pos, start_yaw),
                StaticPlanTarget::WaypointChain {
                    chunk: chunk.clone(),
                    failure_policy,
                    radius_m: terminal.acceptance_radius_m,
                },
                false,
                mono_s,
            )?;
            self.emit_goal_status(
                goal_pub,
                &task_id,
                &req_id,
                goal_epoch,
                enums::NavigationGoalState::PLANNING,
                "planning_waypoint_chain",
            );
            let mut new_goal = make_active_goal(
                task_id,
                req_id,
                goal_epoch,
                plan_job_id,
                terminal.xyz,
                terminal.xyz,
                terminal.yaw.unwrap_or(0.0),
                terminal.yaw.is_some(),
                terminal.acceptance_radius_m,
                first_speed,
                true,
                cancel_flag,
            );
            new_goal.from_waypoints = true;
            new_goal.chunk_steps = chunk;
            self.install_planning_goal(new_goal, keep_running);
            if !keep_running {
                if let Some(m) = self.waypoint_mission.as_mut() {
                    m.state = enums::WaypointMissionState::PLANNING;
                }
            }
            return Ok(());
        }

        if self.has_configured_static_map() {
            self.counters.plans_failed += 1;
            return Err("static_map_missing".to_owned());
        }

        // Mapless / live-odom stitched multi-point path (geofence + 3D local detour per leg).
        let (stitched, milestones, skipped) =
            self.plan_mapless_chain(start_pos, start_yaw, &chunk, failure_policy)?;
        self.record_waypoint_inline_skips(&skipped, milestones.first().map(|m| &m.step));
        let actual_terminal = milestones.last().cloned().ok_or("empty_chain_path")?;

        self.cancel_pending_goal("superseded_by_waypoint_chunk", goal_pub);
        self.preempt_active_goal(
            "preempted_by_waypoints",
            "superseded_by_waypoint_chunk",
            goal_pub,
            seg_status_pub,
        );
        if !keep_running {
            self.reset_goal_executors();
        } else {
            self.recovery.reset_history();
            self.blockage_gate.reset();
        }
        self.goal_epoch_seq += 1;
        let goal_epoch = self.goal_epoch_seq;
        self.plan_job_seq += 1;
        let plan_job_id = self.plan_job_seq;

        let mut new_goal = make_active_goal(
            task_id.clone(),
            req_id.clone(),
            goal_epoch,
            plan_job_id,
            actual_terminal.snapped_xyz,
            actual_terminal.step.xyz,
            actual_terminal.step.yaw.unwrap_or(0.0),
            actual_terminal.step.yaw.is_some(),
            actual_terminal.step.acceptance_radius_m,
            milestones[0].step.max_speed_mps,
            false,
            Arc::new(AtomicBool::new(false)),
        );
        new_goal.from_waypoints = true;
        new_goal.chunk_steps = milestones.iter().map(|m| m.step.clone()).collect();
        new_goal.via_milestones = milestones;
        new_goal.set_reference_path(stitched.clone());
        self.commit_global_path(stitched, path_pub);
        self.nav_fsm.reset();
        let fsm_goal = self.fsm_goal_for(&new_goal);
        let _ = self.nav_fsm.observe_goal(&fsm_goal, mono_s);
        self.active_goal = Some(new_goal);
        self.counters.plans_started += 1;
        self.counters.plans_succeeded += 1;
        self.set_executing_states();
        if let Some(m) = self.waypoint_mission.as_mut() {
            m.state = enums::WaypointMissionState::EXECUTING;
        }
        self.emit_goal_status(
            goal_pub,
            &task_id,
            &req_id,
            goal_epoch,
            enums::NavigationGoalState::PATH_ACTIVE,
            "waypoint_chain_active",
        );
        Ok(())
    }

    pub(super) fn plan_mapless_chain(
        &mut self,
        start_pos: [f64; 3],
        start_yaw: f64,
        chunk: &[ChunkStep],
        failure_policy: i32,
    ) -> Result<(Vec<[f64; 3]>, Vec<ViaMilestone>, Vec<ChunkStep>), String> {
        let mut cur_pos = start_pos;
        let mut cur_yaw = start_yaw;
        let mut stitched: Vec<[f64; 3]> = Vec::new();
        let mut milestones: Vec<ViaMilestone> = Vec::new();
        let mut skipped: Vec<ChunkStep> = Vec::new();
        let can_skip = failure_policy == enums::WaypointFailurePolicy::SKIP;

        for (idx, step) in chunk.iter().enumerate() {
            if let Err(err) = self.validate_mapless_leg(cur_pos, step.xyz) {
                if can_skip && !step.is_home && idx + 1 < chunk.len() {
                    skipped.push(step.clone());
                    continue;
                }
                if milestones.is_empty() {
                    return Err(err);
                }
                break;
            }
            let leg_pts = self.plan_mapless_chain_leg(cur_pos, cur_yaw, step.xyz, 900, 0.015);
            append_stitched_leg(&mut stitched, &leg_pts);
            let snapped = *stitched.last().unwrap_or(&step.xyz);
            milestones.push(ViaMilestone {
                step: step.clone(),
                path_index: stitched.len().saturating_sub(1),
                snapped_xyz: snapped,
                reached: false,
            });
            cur_yaw = (snapped[1] - cur_pos[1]).atan2(snapped[0] - cur_pos[0]);
            cur_pos = snapped;
        }
        if stitched.is_empty() || milestones.is_empty() {
            return Err("empty_chain_path".to_owned());
        }
        Ok((stitched, milestones, skipped))
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn apply_chain_plan_reply(
        &mut self,
        plan_job_id: u64,
        task_id: String,
        request_id: String,
        result: Result<ChainPlanOutcome, String>,
        mono_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) {
        let planned = match result {
            Ok(outcome) if !outcome.path.is_empty() && !outcome.milestones.is_empty() => {
                Ok(PlannedRoute {
                    pts: outcome.path,
                    milestones: outcome
                        .milestones
                        .into_iter()
                        .map(|cm| ViaMilestone {
                            step: cm.step,
                            path_index: cm.path_index,
                            snapped_xyz: cm.snapped_xyz,
                            reached: false,
                        })
                        .collect(),
                    skipped: outcome.skipped,
                    active_reason: "waypoint_chain_active",
                    replan_reason: "waypoint_chain_replanned",
                    supersede_reason: "superseded_by_waypoint_chunk",
                    is_chain: true,
                })
            }
            Ok(_) => Err("empty_chain_path".to_owned()),
            Err(reason) => Err(reason),
        };
        self.apply_plan_reply(
            plan_job_id,
            task_id,
            request_id,
            planned,
            mono_s,
            goal_pub,
            path_pub,
            local_path_pub,
            seg_status_pub,
        );
    }

    pub(super) fn handle_multi_plan_request(
        &mut self,
        req: msg::MultiPlanRequest,
        mono_s: f64,
        res_pub: &lingtu_zenoh_bus::TypedPublisher<msg::MultiPlanResult>,
    ) {
        if !req.request_id.is_empty() {
            if let Some(cached) = self.multi_plan_cache.get(&req.request_id, mono_s).cloned() {
                let _ = res_pub.publish(&cached);
                return;
            }
            prune_inflight_map(&mut self.multi_plan_inflight, mono_s, 60.0);
            if self.multi_plan_inflight.contains_key(&req.request_id) {
                return;
            }
        }
        let map_frame = self.map_frame.clone();
        let publish_err = |request_id: String, reason: &str, start_valid: bool, start: [f64; 3]| {
            let _ = res_pub.publish(&msg::MultiPlanResult {
                header: now_header(&map_frame),
                request_id,
                feasible: false,
                start_valid,
                reason: reason.to_owned(),
                planner: "octoplanner3d_rs".to_owned(),
                start: msg::Point { x: start[0], y: start[1], z: start[2] },
                ..Default::default()
            });
        };
        let Some((start_pos, start_yaw)) = self.pose else {
            publish_err(req.request_id, "odometry_unavailable", false, [0.0; 3]);
            return;
        };
        if req.waypoints.is_empty() {
            publish_err(req.request_id, "waypoints_empty", true, start_pos);
            return;
        }
        let waypoints: Vec<[f64; 3]> = req.waypoints.iter().map(|p| [p.x, p.y, p.z]).collect();
        if waypoints
            .iter()
            .any(|p| !(p[0].is_finite() && p[1].is_finite() && p[2].is_finite()))
        {
            publish_err(req.request_id, "invalid_waypoint_coordinates", true, start_pos);
            return;
        }

        let radius = if req.acceptance_radius_m.is_finite() && req.acceptance_radius_m > 0.01 {
            req.acceptance_radius_m
        } else {
            self.cfg.goal_reached_m
        };

        if self.has_valid_static_map() {
            let req_id = req.request_id.clone();
            if !req_id.is_empty() {
                track_inflight_request(&mut self.multi_plan_inflight, req_id.clone(), mono_s, 64);
            }
            self.submit_live_map_clear(mono_s, true);
            if self
                .planner
                .submit(PlanWorkerJob::PlanMultiQuery {
                    request_id: req.request_id,
                    map_path: PathBuf::from(&self.map_path),
                    identity: self.map_identity(),
                    start: mls_pose(start_pos, start_yaw),
                    waypoints,
                    optimize_order: req.optimize_order,
                    closed_loop: req.closed_loop,
                    options: self.octo_options_for_radius(radius),
                    no_go: self.geofence.mls_no_go_regions(),
                    live_obstacles: self.live_obstacle_columns_for_plan(),
                    terrain_semantics: self.current_terrain_for_plan(),
                })
                .is_err()
                && !req_id.is_empty()
            {
                self.multi_plan_inflight.remove(&req_id);
            }
            return;
        }
        if self.has_configured_static_map() {
            publish_err(req.request_id, "static_map_missing", false, start_pos);
            return;
        }

        // Mapless synchronous 3D multi-leg preview.
        let t0 = Instant::now();
        let order: Vec<usize> = if req.optimize_order && waypoints.len() >= 2 {
            optimize_waypoint_order(start_pos, &waypoints, req.closed_loop)
        } else {
            (0..waypoints.len()).collect()
        };
        let mut targets: Vec<[f64; 3]> = order.iter().map(|&i| waypoints[i]).collect();
        if req.closed_loop {
            targets.push(start_pos);
        }
        let mut cur = start_pos;
        let mut cur_yaw = start_yaw;
        let mut stitched: Vec<[f64; 3]> = Vec::new();
        let mut legs: Vec<msg::MultiPlanLeg> = Vec::with_capacity(targets.len());
        let mut all_feasible = true;
        let mut first_fail = String::new();
        let mut total_dist = 0.0;

        for (leg_idx, &tgt) in targets.iter().enumerate() {
            if let Err(reason) = self.validate_mapless_leg(cur, tgt) {
                all_feasible = false;
                if first_fail.is_empty() {
                    first_fail = format!("leg_{leg_idx}:{reason}");
                }
                legs.push(msg::MultiPlanLeg {
                    leg_index: leg_idx as u32,
                    feasible: false,
                    reason,
                    distance_m: 0.0,
                    path_start_index: stitched.len() as u32,
                    path_count: 0,
                });
                cur = tgt;
                continue;
            }
            let leg_pts = self.plan_mapless_chain_leg(cur, cur_yaw, tgt, 600, 0.012);
            let leg_dist: f64 = leg_pts
                .windows(2)
                .map(|w| {
                    (w[1][0] - w[0][0])
                        .hypot(w[1][1] - w[0][1])
                        .hypot(w[1][2] - w[0][2])
                })
                .sum();
            let (start_i, path_count) = append_stitched_leg(&mut stitched, &leg_pts);
            total_dist += leg_dist;
            legs.push(msg::MultiPlanLeg {
                leg_index: leg_idx as u32,
                feasible: true,
                reason: "ok".to_owned(),
                distance_m: leg_dist,
                path_start_index: start_i,
                path_count,
            });
            cur_yaw = (tgt[1] - cur[1]).atan2(tgt[0] - cur[0]);
            cur = tgt;
        }

        let msg_out = msg::MultiPlanResult {
            header: now_header(&self.map_frame),
            request_id: req.request_id.clone(),
            feasible: all_feasible,
            start_valid: true,
            reason: if all_feasible {
                "ok".to_owned()
            } else {
                first_fail
            },
            elapsed_ms: t0.elapsed().as_secs_f64() * 1e3,
            total_distance_m: total_dist,
            planner: "local_3d_mapless".to_owned(),
            start: msg::Point {
                x: start_pos[0],
                y: start_pos[1],
                z: start_pos[2],
            },
            ordered_indices: order.into_iter().map(|i| i as u32).collect(),
            legs,
            path: stitched
                .into_iter()
                .map(|p| msg::Point { x: p[0], y: p[1], z: p[2] })
                .collect(),
        };
        if !req.request_id.is_empty() {
            self.multi_plan_cache
                .insert(req.request_id, msg_out.clone(), mono_s);
        }
        let _ = res_pub.publish(&msg_out);
    }
}
