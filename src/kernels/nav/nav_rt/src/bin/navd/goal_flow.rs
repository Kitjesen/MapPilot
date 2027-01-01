//! Goal startup, local 3D detour / global replan submission, rolling segment
//! handling, and asynchronous planner reply draining for `NavdRuntime`.

use super::*;
use lingtu_nav_mission::ChunkStep;

// Require continuous grid blockage before aborting an active segment/grid goal
// (matches DimOS `blocked_timeout_s = 2.0`), preventing single-tick flicker aborts.
const GRID_GOAL_BLOCKED_TIMEOUT_S: f64 = 2.0;

pub(super) fn snapped_acceptance_radius(
    requested_radius_m: f64,
    requested_xyz: [f64; 3],
    snapped_xyz: [f64; 3],
) -> f64 {
    let snap_xy = (snapped_xyz[0] - requested_xyz[0]).hypot(snapped_xyz[1] - requested_xyz[1]);
    (requested_radius_m - snap_xy).max(0.05_f64.min(requested_radius_m))
}

pub(super) fn apply_chain_milestones(goal: &mut ActiveGoal, milestones: Vec<ViaMilestone>) {
    if let Some(term) = milestones.last() {
        goal.goal_xyz = term.snapped_xyz;
        goal.requested_goal_xyz = term.step.xyz;
        goal.goal_yaw = term.step.yaw.unwrap_or(0.0);
        goal.align_terminal_yaw = term.step.yaw.is_some();
        goal.acceptance_radius_m =
            snapped_acceptance_radius(term.step.acceptance_radius_m, term.step.xyz, term.snapped_xyz);
        goal.requested_acceptance_radius_m = term.step.acceptance_radius_m;
    }
    if let Some(first) = milestones.first() {
        goal.max_speed_mps = first.step.max_speed_mps;
    }
    goal.chunk_steps = milestones.iter().map(|m| m.step.clone()).collect();
    goal.via_milestones = milestones;
}

pub(super) struct PlannedRoute {
    pub(super) pts: Vec<[f64; 3]>,
    pub(super) milestones: Vec<ViaMilestone>,
    pub(super) skipped: Vec<ChunkStep>,
    pub(super) is_chain: bool,
}

pub(super) enum StaticPlanTarget {
    Goal { goal_xyz: [f64; 3], goal_yaw: f64, radius_m: f64 },
    WaypointChain { chunk: Vec<ChunkStep>, failure_policy: i32, radius_m: f64 },
}

#[derive(Clone, Copy)]
pub(super) struct DispatchOpts {
    pub(super) keep_running: bool,
    pub(super) cancel_insp: bool,
    pub(super) cancel_wp: bool,
    pub(super) clear_global: bool,
    pub(super) seg_reason: &'static str,
    pub(super) goal_reason: &'static str,
}

fn apply_route_to_goal(goal: &mut ActiveGoal, route: PlannedRoute) -> Vec<[f64; 3]> {
    if route.is_chain {
        apply_chain_milestones(goal, route.milestones);
    } else if let Some(&last) = route.pts.last() {
        goal.acceptance_radius_m = snapped_acceptance_radius(
            goal.requested_acceptance_radius_m, goal.requested_goal_xyz, last,
        );
        goal.goal_xyz = last;
    }
    goal.set_reference_path(route.pts.clone());
    route.pts
}

impl NavdRuntime {
    pub(super) fn next_goal_ids(&mut self) -> (u64, u64) {
        self.meta.goal_epoch_seq += 1;
        self.meta.plan_job_seq += 1;
        (self.meta.goal_epoch_seq, self.meta.plan_job_seq)
    }

    fn clear_grid_blocked(&mut self) {
        if let Some(g) = self.active_goal.as_mut() {
            g.grid_blocked_since_s = None;
        }
    }

    fn fail_replan_to_fsm(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        allow_recovery: Option<bool>,
        pubs: &NavdPubs,
    ) {
        let fsm_goal = self.fsm_goal_for(self.active_goal.as_ref().unwrap());
        let dec = match allow_recovery {
            Some(allow) => self.nav_fsm.on_plan_done_with_recovery(&fsm_goal, mono_s, false, allow),
            None => self.nav_fsm.on_plan_done(&fsm_goal, mono_s, false),
        };
        self.apply_fsm_decision(&dec, pos, yaw, mono_s, pubs);
    }

    pub(super) fn can_continue_motion(&self, continue_motion: bool) -> bool {
        continue_motion
            && self.active_goal.as_ref().is_some_and(|g| !g.paused && g.segment.is_none())
            && !self.nav_fsm.recovering()
            && self.route.has_path()
    }

    pub(super) fn set_executing_states(&mut self) {
        self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
        self.planning_state = enums::NavigationPlanningState::READY;
        self.execution_state = enums::NavigationExecutionState::FOLLOWING;
        self.recovery_state = enums::NavigationRecoveryState::IDLE;
        self.meta.failure_code.clear();
    }

    pub(super) fn record_waypoint_inline_skips(
        &mut self,
        skipped: &[ChunkStep],
        next: Option<&ChunkStep>,
    ) {
        if skipped.is_empty() {
            return;
        }
        if let Some(m) = self.waypoint_mission.as_mut() {
            m.record_inline_skips(skipped, next);
        }
        self.meta.waypoint_status_dirty = true;
    }

    pub(super) fn commit_global_path(&mut self, pts: Vec<[f64; 3]>, pubs: &NavdPubs) {
        self.meta.last_plan_accepted = true;
        self.mppi_local.on_new_path();
        let _ = pubs.global_path_pub.publish(&build_path_msg(&pts, &self.map_frame));
        self.meta.last_global_path_published = true;
        self.route.set_path(pts);
    }

    pub(super) fn preempt_active_goal(
        &mut self,
        seg_reason: &str,
        goal_reason: &str,
        pubs: &NavdPubs,
    ) {
        if let Some(prev) = self.active_goal.take() {
            prev.cancel_flag.store(true, Ordering::SeqCst);
            if prev.from_inspection {
                self.meta.inspection_goal_dispatched = false;
            }
            let reason = if prev.segment.is_some() { seg_reason } else { goal_reason };
            self.emit_goal_terminal(
                &prev, enums::NavigationGoalState::CANCELLED, SEGMENT_STATE_CANCELLED, reason, pubs,
            );
        }
    }

    pub(super) fn preempt_for_dispatch(
        &mut self,
        opts: DispatchOpts,
        preempt_active: bool,
        reset_executors: bool,
        now_s: f64,
        pubs: &NavdPubs,
    ) {
        if opts.cancel_insp && self.inspection_exec.active() {
            self.cancel_active_inspection(opts.goal_reason, now_s);
        }
        if opts.cancel_wp {
            self.cancel_active_waypoint_mission(opts.goal_reason);
        }
        self.cancel_pending_goal(opts.goal_reason, pubs);
        if preempt_active {
            self.preempt_active_goal(opts.seg_reason, opts.goal_reason, pubs);
        }
        if reset_executors {
            self.reset_goal_executors();
            if opts.clear_global {
                self.clear_global_path(Some(pubs));
            }
            self.recovery_state = enums::NavigationRecoveryState::IDLE;
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn launch_static_goal_plan(
        &mut self,
        mut new_goal: ActiveGoal,
        start: ([f64; 3], f64),
        target: StaticPlanTarget,
        keep_running: bool,
        planning_reason: &str,
        mono_s: f64,
        pubs: &NavdPubs,
    ) -> Result<(), String> {
        self.meta.goal_epoch_seq += 1;
        let goal_epoch = self.meta.goal_epoch_seq;
        let (plan_job_id, cancel_flag) = match self.submit_static_plan_job(
            new_goal.task_id.clone(), new_goal.request_id.clone(), start, target, false, mono_s,
        ) {
            Ok(job) => job,
            Err(err) => {
                if !keep_running {
                    self.lifecycle_state = enums::NavigationLifecycle::FAILED;
                    self.planning_state = enums::NavigationPlanningState::FAILED;
                    self.execution_state = enums::NavigationExecutionState::IDLE;
                    self.meta.failure_code = err.clone();
                }
                self.emit_goal_status(
                    pubs, &new_goal.task_id, &new_goal.request_id, goal_epoch,
                    enums::NavigationGoalState::FAILED, &err,
                );
                return Err(err);
            }
        };
        self.emit_goal_status(
            pubs, &new_goal.task_id, &new_goal.request_id, goal_epoch,
            enums::NavigationGoalState::PLANNING, planning_reason,
        );
        new_goal.goal_epoch = goal_epoch;
        new_goal.plan_job_id = plan_job_id;
        new_goal.planning = true;
        new_goal.cancel_flag = cancel_flag;
        if keep_running {
            self.pending_goal = Some(new_goal);
        } else {
            self.active_goal = Some(new_goal);
            self.lifecycle_state = enums::NavigationLifecycle::PLANNING;
            self.planning_state = enums::NavigationPlanningState::PLANNING;
            self.execution_state = enums::NavigationExecutionState::IDLE;
            self.meta.failure_code.clear();
        }
        Ok(())
    }

    pub(super) fn activate_ready_goal(
        &mut self,
        mut goal: ActiveGoal,
        waypoints: Vec<[f64; 3]>,
        reset_fsm: bool,
        mono_s: f64,
        publish_local: bool,
        pubs: &NavdPubs,
    ) {
        goal.planning = false;
        goal.spline_dirty = true;
        goal.set_reference_path(waypoints.clone());
        if reset_fsm {
            self.nav_fsm.reset();
        }
        let fsm_goal = self.fsm_goal_for(&goal);
        let _ = self.nav_fsm.observe_goal(&fsm_goal, mono_s);
        self.active_goal = Some(goal);
        if publish_local {
            self.install_grid_goal_path(waypoints, Some(pubs));
        } else {
            self.commit_global_path(waypoints, pubs);
        }
        self.set_executing_states();
    }

    pub(super) fn submit_static_plan_job(
        &mut self,
        task_id: String,
        request_id: String,
        start: ([f64; 3], f64),
        target: StaticPlanTarget,
        use_fsm_overlay: bool,
        mono_s: f64,
    ) -> Result<(u64, Arc<AtomicBool>), String> {
        self.submit_live_map_clear(mono_s, true);
        let temporary_overlay = if use_fsm_overlay {
            self.prune_cleared_fsm_blockages(mono_s, None, true);
            fsm_overlay_to_mls(&self.nav_fsm.build_overlay(self.counters.ticks, self.scene.generation()))
        } else {
            TemporaryOverlay::default()
        };
        self.meta.plan_job_seq += 1;
        let plan_job_id = self.meta.plan_job_seq;
        let cancel_flag = Arc::new(AtomicBool::new(false));
        let radius_m = match &target {
            StaticPlanTarget::Goal { radius_m, .. } | StaticPlanTarget::WaypointChain { radius_m, .. } => *radius_m,
        };
        let common = self.build_plan_common(start, radius_m);
        let cancel = Arc::clone(&cancel_flag);
        let job = match target {
            StaticPlanTarget::Goal { goal_xyz, goal_yaw, .. } => PlanWorkerJob::PlanGoal {
                goal_epoch: plan_job_id, task_id, request_id, common,
                goal: mls_pose(goal_xyz, goal_yaw), temporary_overlay, cancel,
            },
            StaticPlanTarget::WaypointChain { chunk, failure_policy, .. } => {
                PlanWorkerJob::PlanWaypointChain {
                    goal_epoch: plan_job_id, task_id, request_id, common,
                    chunk, failure_policy, temporary_overlay, cancel,
                }
            }
        };
        self.planner.submit(job)?;
        self.counters.plans_started += 1;
        Ok((plan_job_id, cancel_flag))
    }

    pub(super) fn plan_mapless_detour_leg(
        &mut self,
        start: [f64; 3],
        yaw: f64,
        goal: [f64; 3],
        horizon_m: f64,
        max_expansions: i32,
        budget_s: f64,
    ) -> Option<Vec<[f64; 3]>> {
        let straight = sample_straight_line(start, goal, 0.35);
        let (detour_target, tail_idx) =
            if (goal[0] - start[0]).hypot(goal[1] - start[1]) <= horizon_m {
                (goal, None)
            } else {
                let idx = straight
                    .iter()
                    .enumerate()
                    .min_by(|(_, a), (_, b)| {
                        let da = ((a[0] - start[0]).hypot(a[1] - start[1]) - horizon_m).abs();
                        let db = ((b[0] - start[0]).hypot(b[1] - start[1]) - horizon_m).abs();
                        da.total_cmp(&db)
                    })
                    .map_or(straight.len() - 1, |(i, _)| i);
                (straight[idx], Some(idx + 1))
            };
        self.scene
            .plan_local_detour_with_budget(start, yaw, detour_target, &self.geofence, max_expansions, budget_s)
            .map(|mut detour| {
                if let Some(idx) = tail_idx.filter(|&i| i < straight.len()) {
                    detour.extend_from_slice(&straight[idx..]);
                }
                detour
            })
    }

    pub(super) fn plan_mapless_direct_or_detour(
        &mut self,
        start_pos: [f64; 3],
        start_yaw: f64,
        goal_xyz: [f64; 3],
        min_check_dist: f64,
        horizon_m: f64,
        max_expansions: i32,
        budget_s: f64,
    ) -> Option<(Vec<[f64; 3]>, bool)> {
        let straight = sample_straight_line(start_pos, goal_xyz, 0.35);
        let dist_3d = (goal_xyz[0] - start_pos[0])
            .hypot(goal_xyz[1] - start_pos[1])
            .hypot(goal_xyz[2] - start_pos[2]);
        if dist_3d > min_check_dist
            && self.scene.path_segment_blocked(
                start_pos, start_yaw, &straight, 0, dist_3d.min(4.5), &self.geofence,
            )
        {
            self.plan_mapless_detour_leg(start_pos, start_yaw, goal_xyz, horizon_m, max_expansions, budget_s)
                .map(|detour| (detour, true))
        } else {
            Some((straight, false))
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn dispatch_static_or_guard(
        &mut self,
        new_goal: ActiveGoal,
        start: ([f64; 3], f64),
        target: StaticPlanTarget,
        opts: DispatchOpts,
        planning_reason: &str,
        now_s: f64,
        mono_s: f64,
        emit_missing_reject: bool,
        pubs: &NavdPubs,
    ) -> Option<Result<(), String>> {
        if self.has_valid_static_map() {
            self.preempt_for_dispatch(opts, !opts.keep_running, !opts.keep_running, now_s, pubs);
            return Some(self.launch_static_goal_plan(
                new_goal, start, target, opts.keep_running, planning_reason, mono_s, pubs,
            ));
        }
        if self.has_configured_static_map() {
            return Some(if emit_missing_reject {
                self.reject_new_goal(
                    &new_goal.task_id, &new_goal.request_id, "static_map_missing".to_owned(), true, pubs,
                )
            } else {
                self.counters.plans_failed += 1;
                Err("static_map_missing".to_owned())
            });
        }
        None
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn activate_mapless_goal(
        &mut self,
        mut goal: ActiveGoal,
        waypoints: Vec<[f64; 3]>,
        opts: DispatchOpts,
        reset_fsm: bool,
        emit_planning: bool,
        active_reason: &str,
        now_s: f64,
        mono_s: f64,
        pubs: &NavdPubs,
    ) {
        self.preempt_for_dispatch(opts, true, !opts.keep_running, now_s, pubs);
        let (goal_epoch, plan_job_id) = self.next_goal_ids();
        let (task_id, request_id) = (goal.task_id.clone(), goal.request_id.clone());
        if emit_planning {
            self.emit_goal_status(
                pubs, &task_id, &request_id, goal_epoch,
                enums::NavigationGoalState::PLANNING, "planning",
            );
        }
        self.recovery.reset_history();
        self.blockage_gate.reset();
        goal.goal_epoch = goal_epoch;
        goal.plan_job_id = plan_job_id;
        self.activate_ready_goal(goal, waypoints, reset_fsm, mono_s, false, pubs);
        self.emit_goal_status(
            pubs, &task_id, &request_id, goal_epoch,
            enums::NavigationGoalState::PATH_ACTIVE, active_reason,
        );
    }

    fn reject_new_goal(
        &mut self,
        task_id: &str,
        request_id: &str,
        reason: String,
        count_plan_fail: bool,
        pubs: &NavdPubs,
    ) -> Result<(), String> {
        if count_plan_fail {
            self.counters.plans_failed += 1;
        }
        self.meta.goal_epoch_seq += 1;
        let goal_epoch = self.meta.goal_epoch_seq;
        self.emit_goal_status(pubs, task_id, request_id, goal_epoch, enums::NavigationGoalState::FAILED, &reason);
        Err(reason)
    }

    pub(super) fn check_autonomy_admission(
        &self,
        mono_s: f64,
        require_gate: bool,
        require_driver: bool,
    ) -> Result<(), String> {
        if self.estop {
            return Err("estop_active".to_owned());
        }
        if self.geofence.corrupt_on_load() {
            return Err("geofence_corrupt".to_owned());
        }
        if self.geofence.map_no_go_corrupt() {
            return Err("map_no_go_corrupt".to_owned());
        }
        if self.control_mode != enums::NavigationControlMode::AUTONOMY {
            return Err(format!("control_mode_not_autonomy:{}", control_mode_name(self.control_mode)));
        }
        if require_gate {
            let (gate_ready, gate_reason, _) = self.evaluate_gate(mono_s);
            if !gate_ready {
                return Err(gate_reason.to_owned());
            }
        }
        if require_driver {
            self.check_driver_motion_ready(mono_s).map_err(str::to_owned)?;
        }
        Ok(())
    }

    pub(super) fn receive_execution_grid(
        &mut self,
        grid: msg::ExplorationExecutionGrid,
        mono_s: f64,
    ) -> bool {
        // Neither retransmission nor delayed delivery can renew the freshness budget.
        if let Some((prev, _)) = &self.exec_grid {
            if grid.session_id == prev.session_id
                && (grid.reset_epoch, grid.generation) <= (prev.reset_epoch, prev.generation)
            {
                return false;
            }
        }
        self.exec_grid = Some((grid, mono_s));
        true
    }

    fn resolve_snapped_grid_start(&mut self, pos: [f64; 3], yaw: f64, snapped: Option<[f64; 3]>) -> [f64; 3] {
        match snapped {
            Some(s) if s != pos => {
                if self.scene.with_grid_view(pos, yaw, &self.geofence, false, |v| {
                    v.is_none_or(|g| g.pose_clear(pos, yaw))
                }) { s } else { pos }
            }
            Some(s) => s,
            None => pos,
        }
    }

    fn snap_grid_start(&mut self, pos: [f64; 3], yaw: f64, limit: f64, max_cells: isize) -> [f64; 3] {
        let snapped = self
            .exec_grid
            .as_ref()
            .and_then(|(grid, _)| ExecutionGrid::new(grid, limit).ok())
            .and_then(|view| view.snap_free_near(pos, max_cells));
        self.resolve_snapped_grid_start(pos, yaw, snapped)
    }

    fn path_hits_confirmed_glass(&self, start: [f64; 3], path: &[[f64; 3]]) -> bool {
        let segs = self.scene.telemetry().glass_confirmed_segments.as_slice();
        if segs.is_empty() || path.is_empty() {
            return false;
        }
        let mut prev = start;
        path.iter().any(|&pt| {
            let hit = scan_segment(prev, pt, 0.20, None, &mut |p| pt_hits_glass(p, segs));
            prev = pt;
            hit
        })
    }

    // The direct 3D mode has no execution-grid producer; a rejected grid plan
    // must not silently switch either a preview or an actual goal to that mode.
    pub(super) fn live_grid_path(
        &mut self,
        mono_s: f64,
        start: [f64; 3],
        target: [f64; 3],
    ) -> Option<Result<Vec<[f64; 3]>, String>> {
        let target_in_grid = {
            let (grid, at) = self.exec_grid.as_ref()?;
            if mono_s - at > self.cfg.segment_map_max_age_s {
                return Some(Err("execution_grid_stale".into()));
            }
            // Let long-range mapless goals outside the rolling 12 m window fall through to 3D local detour.
            ExecutionGrid::new(grid, self.cfg.segment_risk_resume)
                .map_or(true, |view| view.contains(target[0], target[1]))
        };
        if !target_in_grid {
            return None;
        }
        let yaw = self.pose.map_or(0.0, |(_, y)| y);
        let eff_start = self.snap_grid_start(start, yaw, self.cfg.segment_risk_resume, 4);
        let (grid, _) = self.exec_grid.as_ref()?;
        let mut res = plan_execution_segment_3d(grid, eff_start, target, self.cfg.segment_risk_resume, 45.0);
        if let Ok(ref mut pts) = res {
            if pts.first().is_some_and(|f| (f[0] - start[0]).hypot(f[1] - start[1]) > 0.05) {
                pts.insert(0, start);
            }
            // Traversability exec_grid cannot see transparent glass; fall through to 3D detour.
            if self.path_hits_confirmed_glass(start, pts) {
                return None;
            }
        }
        Some(res)
    }

    // Only goals admitted on a rolling grid are bound to its lifetime.
    fn goal_grid(&self, mono_s: f64, limit: f64) -> Result<Option<ExecutionGrid<'_>>, &'static str> {
        let Some(goal) = self.active_goal.as_ref() else { return Ok(None) };
        let Some((session, epoch)) = goal.execution_map.as_ref() else { return Ok(None) };
        let (grid, at) = self.exec_grid.as_ref().ok_or("execution_grid_missing")?;
        if mono_s - at > self.cfg.segment_map_max_age_s {
            return Err("execution_grid_stale");
        }
        let mismatch = if let Some(seg) = goal.segment.as_ref() {
            !grid.live
                || grid.header.frame_id != "map"
                || grid.session_id != seg.session_id
                || grid.reset_epoch != seg.reset_epoch
                || grid.generation < seg.generation
        } else {
            grid.session_id != *session || grid.reset_epoch != *epoch
        };
        if mismatch {
            return Err("binding_mismatch");
        }
        ExecutionGrid::new(grid, limit).map(Some)
    }

    fn submit_active_static_replan(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        background: bool,
    ) -> Result<(String, String, u64, &'static str), String> {
        let (task_id, request_id, goal_epoch, goal_xyz, goal_yaw, radius) = self
            .active_goal
            .as_ref()
            .filter(|g| !background || (!g.paused && !g.planning && !g.replan_in_flight && !g.semantic_replan_in_flight))
            .map(|g| (g.task_id.clone(), g.request_id.clone(), g.goal_epoch, g.requested_goal_xyz, g.goal_yaw, g.requested_acceptance_radius_m))
            .ok_or_else(|| "no_eligible_goal".to_owned())?;
        let (target, status_reason) = match self.remaining_waypoint_chunk() {
            Some((chunk, failure_policy)) => (
                StaticPlanTarget::WaypointChain { chunk, failure_policy, radius_m: radius },
                "replanning_waypoint_chain",
            ),
            None => (
                StaticPlanTarget::Goal { goal_xyz, goal_yaw, radius_m: radius },
                "replanning_after_blockage",
            ),
        };
        let (plan_job_id, cancel_flag) = self.submit_static_plan_job(
            task_id.clone(), request_id.clone(), (pos, yaw), target, true, mono_s,
        )?;
        if let Some(g) = self.active_goal.as_mut() {
            g.cancel_flag.store(true, Ordering::SeqCst);
            g.plan_job_id = plan_job_id;
            g.replan_in_flight = !background;
            g.semantic_replan_in_flight = background;
            g.cancel_flag = cancel_flag;
        }
        Ok((task_id, request_id, goal_epoch, status_reason))
    }

    pub(super) fn submit_background_replan(&mut self, pos: [f64; 3], yaw: f64, mono_s: f64) -> bool {
        if self.has_valid_static_map() && self.submit_active_static_replan(pos, yaw, mono_s, true).is_ok() {
            self.counters.replans += 1;
            true
        } else {
            false
        }
    }

    fn apply_grid_block_patience(
        &mut self,
        mono_s: f64,
        reason: String,
    ) -> Result<Option<Vec<[f64; 3]>>, (i32, String)> {
        if reason == "glass_blocked" {
            self.clear_grid_blocked();
            return Err((SEGMENT_STATE_FAILED, reason));
        }
        let elapsed = self.active_goal.as_mut().map_or(0.0, |g| {
            let since = *g.grid_blocked_since_s.get_or_insert(mono_s);
            (mono_s - since).max(0.0)
        });
        if elapsed >= GRID_GOAL_BLOCKED_TIMEOUT_S {
            self.clear_grid_blocked();
            Err((SEGMENT_STATE_FAILED, reason))
        } else {
            Ok(None)
        }
    }

    pub(super) fn check_grid_goal(
        &mut self,
        mono_s: f64,
        updated: bool,
    ) -> Result<Option<Vec<[f64; 3]>>, (i32, String)> {
        let Some((paused, has_exec_map, is_seg, goal_xyz, already_blocked)) =
            self.active_goal.as_ref().map(|g| {
                (g.paused, g.execution_map.is_some(), g.segment.is_some(), g.goal_xyz, g.grid_blocked_since_s.is_some())
            })
        else {
            return Ok(None);
        };
        if paused {
            self.clear_grid_blocked();
            return Ok(None);
        }
        if !has_exec_map {
            return Ok(None);
        }
        let stale = |reason: &str| (SEGMENT_STATE_STALE_BINDING, reason.to_owned());
        let Some((pos, yaw)) = self.pose else {
            let _ = self.goal_grid(mono_s, self.cfg.segment_risk_stop).map_err(stale)?;
            return if updated { Err(stale("odometry_unavailable")) } else { Ok(None) };
        };
        let (need_reroute, glass_blocked, target, snapped, snapped_ok) = {
            let Some(view) = self.goal_grid(mono_s, self.cfg.segment_risk_stop).map_err(stale)? else {
                return Ok(None);
            };
            let path = &self.route.waypoints;
            let next = if path.len() > 1 { nearest_path_segment(path, pos).0 + 1 } else { 0 };
            let remaining = &path[next.min(path.len())..];
            let glass_hit = !remaining.is_empty() && self.path_hits_confirmed_glass(pos, remaining);
            if !updated && !glass_hit && !already_blocked {
                return Ok(None);
            }
            if !remaining.is_empty() && view.path_clear(pos, remaining) && !glass_hit {
                (false, false, goal_xyz, None, false)
            } else {
                let target = if is_seg {
                    remaining.last().or_else(|| path.last()).copied().ok_or_else(|| stale("segment_path_missing"))?
                } else {
                    goal_xyz
                };
                let snapped = view.snap_free_near(pos, if is_seg { 6 } else { 4 });
                let snapped_ok = is_seg
                    && !glass_hit
                    && snapped.is_some_and(|s| {
                        s != pos && !remaining.is_empty() && view.path_clear(s, remaining)
                            && !self.path_hits_confirmed_glass(s, remaining)
                    });
                (true, glass_hit, target, snapped, snapped_ok)
            }
        };
        if !need_reroute {
            self.clear_grid_blocked();
            return Ok(None);
        }
        let eff_start = self.resolve_snapped_grid_start(pos, yaw, snapped);
        if eff_start != pos && snapped_ok {
            self.clear_grid_blocked();
            return Ok(None);
        }
        if is_seg {
            let plan_res = {
                let Some((grid, _)) = self.exec_grid.as_ref() else {
                    return Err(stale("execution_grid_missing"));
                };
                self.plan_rolling_segment(grid, eff_start, target)
            };
            return match plan_res {
                Ok(path) => { self.clear_grid_blocked(); Ok(Some(path)) }
                Err(reason) => self.apply_grid_block_patience(mono_s, reason),
            };
        }
        let rerouted = self.exec_grid.as_ref().and_then(|(grid, _)| {
            [self.cfg.segment_risk_resume, self.cfg.segment_risk_stop].into_iter().find_map(|limit| {
                plan_execution_segment_3d(grid, eff_start, target, limit, 45.0)
                    .ok()
                    .filter(|pts| !self.path_hits_confirmed_glass(eff_start, pts))
            })
        });
        if let Some(pts) = rerouted {
            self.clear_grid_blocked();
            return Ok(Some(pts));
        }
        let reason = if glass_blocked { "glass_blocked" } else { "execution_grid_path_blocked" };
        self.apply_grid_block_patience(mono_s, reason.to_owned())
    }

    pub(super) fn detour_allowed(&self, mono_s: f64, pos: [f64; 3], path: &[[f64; 3]]) -> bool {
        !self.path_hits_confirmed_glass(pos, path)
            && self
                .goal_grid(mono_s, self.cfg.segment_risk_resume)
                .is_ok_and(|view| view.is_none_or(|grid| grid.path_clear(pos, path)))
    }

    pub(super) fn submit_goal_replan(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        pubs: &NavdPubs,
    ) {
        let Some((goal_xyz, is_seg)) = self.active_goal.as_ref().map(|g| (g.requested_goal_xyz, g.segment.is_some())) else {
            return;
        };
        self.counters.replans += 1;

        if self.has_valid_static_map() {
            match self.submit_active_static_replan(pos, yaw, mono_s, false) {
                Ok((task_id, request_id, goal_epoch, status_reason)) => {
                    self.planning_state = enums::NavigationPlanningState::PLANNING;
                    self.emit_goal_status(
                        pubs, &task_id, &request_id, goal_epoch,
                        enums::NavigationGoalState::PLANNING, status_reason,
                    );
                }
                Err(_) => self.fail_replan_to_fsm(pos, yaw, mono_s, None, pubs),
            }
            return;
        }
        if self.has_configured_static_map() {
            self.counters.plans_failed += 1;
            self.fail_active_goal("static_map_missing", SEGMENT_STATE_FAILED, pubs);
            return;
        }

        let commit_replan = |rt: &mut NavdRuntime, pts: Vec<[f64; 3]>, update_local: bool| {
            if update_local {
                rt.meta.last_local_path = pts.clone();
            }
            let _ = pubs.local_path_pub.publish(&build_path_msg(&pts, &rt.map_frame));
            rt.meta.last_local_path_pub_s = mono_s;
            if let Some(g) = rt.active_goal.as_mut() {
                if g.segment.is_some() {
                    if let Some(&last) = pts.last() { g.goal_xyz = last; }
                }
                g.set_reference_path(pts.clone());
                g.spline_dirty = true;
            }
            rt.mppi_local.on_new_path();
            rt.route.set_path(pts);
            let fsm_goal = rt.fsm_goal_for(rt.active_goal.as_ref().unwrap());
            let _ = rt.nav_fsm.on_plan_done(&fsm_goal, mono_s, true);
            if update_local { rt.set_executing_states(); }
        };

        if let Some((remaining_chunk, failure_policy)) = self.remaining_waypoint_chunk() {
            let follow_ground_z = self.active_goal.as_ref().is_some_and(|g| g.follow_ground_z);
            match self.plan_mapless_chain(pos, yaw, &remaining_chunk, failure_policy, follow_ground_z) {
                Ok((stitched, milestones, skipped)) => {
                    self.record_waypoint_inline_skips(&skipped, milestones.first().map(|m| &m.step));
                    if let Some(g) = self.active_goal.as_mut() {
                        apply_chain_milestones(g, milestones);
                    }
                    commit_replan(self, stitched, false);
                }
                Err(_) => self.fail_replan_to_fsm(pos, yaw, mono_s, None, pubs),
            }
            return;
        }

        let replanned = (is_seg
            && self.exec_grid.as_ref().is_some_and(|(_, at)| mono_s - *at <= self.cfg.segment_map_max_age_s))
            .then(|| {
                let eff_start = self.snap_grid_start(pos, yaw, self.cfg.segment_risk_resume, 6);
                self.exec_grid.as_ref().and_then(|(grid, _)| self.plan_rolling_segment(grid, eff_start, goal_xyz).ok())
            })
            .flatten()
            .or_else(|| {
                self.plan_mapless_detour_leg(pos, yaw, goal_xyz, 4.5, 1200, 0.015)
                    .filter(|pts| self.detour_allowed(mono_s, pos, pts))
            });
        if let Some(pts) = replanned {
            commit_replan(self, pts, true);
        } else {
            self.fail_replan_to_fsm(pos, yaw, mono_s, None, pubs);
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn start_goal(
        &mut self,
        task_id: String,
        request_id: String,
        goal_xyz: [f64; 3],
        goal_yaw: f64,
        align_terminal_yaw: bool,
        acceptance_radius_m: f64,
        goal_speed_limit: Option<f64>,
        from_inspection: bool,
        continue_motion: bool,
        pubs: &NavdPubs,
    ) -> Result<(), String> {
        let now_s = now_seconds();
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        self.check_autonomy_admission(mono_s, true, true)?;
        let Some((start_pos, start_yaw)) = self.pose else {
            return Err("odometry_unavailable".to_owned());
        };
        if let Some(zone) = self.geofence.violated_zone_3d(goal_xyz[0], goal_xyz[1], goal_xyz[2]) {
            return Err(format!("goal_in_geofence:{zone}"));
        }
        let radius = if acceptance_radius_m.is_finite() && acceptance_radius_m > 0.01 {
            acceptance_radius_m
        } else {
            self.cfg.goal_reached_m
        };
        let opts = DispatchOpts {
            keep_running: self.can_continue_motion(continue_motion),
            cancel_insp: !from_inspection,
            cancel_wp: true,
            clear_global: true,
            seg_reason: "preempted_by_goal",
            goal_reason: "superseded_by_new_goal",
        };
        let mut goal = ActiveGoal::new(task_id.clone(), request_id.clone(), goal_xyz, radius);
        goal.goal_yaw = goal_yaw;
        goal.align_terminal_yaw = align_terminal_yaw;
        goal.max_speed_mps = goal_speed_limit;
        goal.from_inspection = from_inspection;

        if self.has_configured_static_map() {
            goal.planning = true;
            let clear_mono_s = self.start_instant.elapsed().as_secs_f64();
            return self
                .dispatch_static_or_guard(
                    goal, (start_pos, start_yaw),
                    StaticPlanTarget::Goal { goal_xyz, goal_yaw, radius_m: radius },
                    opts, "planning", now_s, clear_mono_s, true, pubs,
                )
                .unwrap();
        }

        // Open-space / mapless 3D path checked against geofence & live 3D LocalObstacleMap
        // before cancelling any currently executing goal.
        if let Some(zone) = self.geofence.segment_violates_3d(start_pos, goal_xyz).map(str::to_owned) {
            return self.reject_new_goal(&task_id, &request_id, format!("path_in_geofence:{zone}"), false, pubs);
        }
        if let Err(reason) = super::validate_mapless_goal_3d(self, start_pos, start_yaw, goal_xyz, false) {
            return self.reject_new_goal(&task_id, &request_id, reason, true, pubs);
        }
        let (waypoints, used_exec_grid) =
            if let Some(plan) = self.live_grid_path(mono_s, start_pos, goal_xyz) {
                match plan {
                    Ok(points) => (points, true),
                    Err(reason) => return self.reject_new_goal(&task_id, &request_id, reason, true, pubs),
                }
            } else if let Some((pts, _)) =
                self.plan_mapless_direct_or_detour(start_pos, start_yaw, goal_xyz, radius, 4.5, 1200, 0.015)
            {
                (pts, false)
            } else {
                return self.reject_new_goal(&task_id, &request_id, "path_blocked_by_obstacle".to_owned(), false, pubs);
            };
        if self.meta.last_local_path.is_empty() {
            self.meta.last_local_path = waypoints.clone();
        }
        goal.execution_map = used_exec_grid
            .then(|| self.exec_grid.as_ref().map(|(g, _)| (g.session_id.clone(), g.reset_epoch)))
            .flatten();
        self.activate_mapless_goal(
            goal, waypoints, opts, opts.keep_running, true, "path_active", now_s, mono_s, pubs,
        );
        Ok(())
    }

    fn plan_rolling_segment(
        &self,
        grid: &msg::ExplorationExecutionGrid,
        start: [f64; 3],
        target: [f64; 3],
    ) -> Result<Vec<[f64; 3]>, String> {
        let path = plan_execution_segment_3d(
            grid, start, target, self.cfg.segment_risk_resume, self.cfg.segment_max_distance_m,
        )?;
        if path.len() > self.cfg.segment_max_waypoints {
            return Err("segment_exceeds_max_waypoints".into());
        }
        if self.path_hits_confirmed_glass(start, &path) {
            return Err("glass_blocked".into());
        }
        Ok(path)
    }

    pub(super) fn install_grid_goal_path(&mut self, waypoints: Vec<[f64; 3]>, pubs: Option<&NavdPubs>) {
        if let Some(goal) = self.active_goal.as_mut() {
            if goal.segment.is_some() {
                if let Some(&last) = waypoints.last() { goal.goal_xyz = last; }
            }
            goal.set_reference_path(waypoints.clone());
            goal.grid_blocked_since_s = None;
            goal.spline_dirty = true;
        }
        self.meta.last_plan_accepted = true;
        self.mppi_local.on_new_path();
        self.meta.last_local_path = waypoints.clone();
        let path_msg = build_path_msg(&waypoints, &self.map_frame);
        if let Some(pubs) = pubs {
            let _ = pubs.global_path_pub.publish(&path_msg);
            self.meta.last_global_path_published = true;
            let _ = pubs.local_path_pub.publish(&path_msg);
        }
        self.route.set_path(waypoints);
    }

    pub(super) fn handle_segment_request(
        &mut self,
        req: &msg::ExplorationSegmentRequest,
        now_s: f64,
        pubs: &NavdPubs,
    ) {
        self.counters.segment_rx += 1;
        let pub_ack = |accepted: bool, sid: &str, epoch: u64, gen: u64, live: bool, reason: &str| {
            let _ = pubs.seg_ack.publish(&msg::ExplorationSegmentAck {
                header: now_header("map"), request_id: req.request_id.clone(), kind: req.kind,
                accepted, session_id: sid.to_owned(), reset_epoch: epoch, generation: gen, live,
                reason: reason.to_owned(),
            });
        };
        let pub_status = |state: i32, sid: &str, epoch: u64, gen: u64, live: bool, reason: &str| {
            let _ = pubs.seg_status.publish(&msg::ExplorationSegmentStatus {
                header: now_header("map"), request_id: req.request_id.clone(), state,
                session_id: sid.to_owned(), reset_epoch: epoch, generation: gen, live,
                reason: reason.to_owned(),
            });
        };
        let reject = |reason: &str, gen: u64, live: bool, stale: bool| {
            pub_ack(false, &req.session_id, req.reset_epoch, gen, live, reason);
            if stale {
                pub_status(SEGMENT_STATE_STALE_BINDING, &req.session_id, req.reset_epoch, gen, live, reason);
            }
        };

        if req.kind == SEGMENT_CMD_CANCEL {
            let active_seg = self.active_goal.as_ref().and_then(|g| g.segment.as_ref());
            let (gen, live) = active_seg.map_or((req.minimum_generation, true), |s| (s.generation, s.live));
            if active_seg.is_some() {
                self.cancel_active_goal("cancelled", pubs);
            }
            pub_ack(true, &req.session_id, req.reset_epoch, gen, live, "cancelled");
            return;
        }
        if req.kind != SEGMENT_CMD_EXECUTE {
            reject("unknown_segment_kind", 0, false, false);
            return;
        }

        let mono_s = self.start_instant.elapsed().as_secs_f64();
        let target_xyz = [req.target.position.x, req.target.position.y, req.target.position.z];
        let admission_err = if let Err(r) = self.check_autonomy_admission(mono_s, true, false) {
            Some((r, 0, false, false))
        } else if self.pose.is_none() {
            Some(("odometry_unavailable".into(), 0, false, false))
        } else if let Some(z) = self.geofence.violated_zone_3d(target_xyz[0], target_xyz[1], target_xyz[2]) {
            Some((format!("goal_in_geofence:{z}"), 0, false, false))
        } else if let Some((grid, grid_at)) = self.exec_grid.as_ref() {
            if mono_s - *grid_at > self.cfg.segment_map_max_age_s {
                Some(("execution_grid_stale".into(), grid.generation, grid.live, true))
            } else if !grid.live
                || grid.header.frame_id != "map"
                || (!req.session_id.is_empty() && grid.session_id != req.session_id)
                || grid.reset_epoch != req.reset_epoch
                || grid.generation < req.minimum_generation
            {
                Some(("binding_mismatch".into(), grid.generation, grid.live, true))
            } else {
                None
            }
        } else {
            Some(("execution_grid_missing".into(), 0, false, false))
        };
        if let Some((reason, gen, live, stale)) = admission_err {
            reject(&reason, gen, live, stale);
            return;
        }

        let (pose_pos, pose_yaw) = self.pose.unwrap();
        let eff_start = self.snap_grid_start(pose_pos, pose_yaw, self.cfg.segment_risk_resume, 6);
        let Some((grid, _)) = self.exec_grid.as_ref() else {
            reject("execution_grid_missing", 0, false, false);
            return;
        };
        let (gen, live, session_id, reset_epoch) =
            (grid.generation, grid.live, grid.session_id.clone(), grid.reset_epoch);
        match self.plan_rolling_segment(grid, eff_start, target_xyz) {
            Ok(waypoints) => {
                let goal_xyz = waypoints.last().copied().unwrap_or(target_xyz);
                let replacing_segment = self.active_goal.as_ref().is_some_and(|g| g.segment.is_some());
                let opts = DispatchOpts {
                    keep_running: replacing_segment, cancel_insp: true, cancel_wp: true,
                    clear_global: false, seg_reason: "preempted_by_segment", goal_reason: "preempted_by_segment",
                };
                self.preempt_for_dispatch(opts, true, !replacing_segment, now_s, pubs);
                if replacing_segment {
                    self.recovery.reset_history();
                    self.blockage_gate.reset();
                }
                let (goal_epoch, plan_job_id) = self.next_goal_ids();
                let mut goal = ActiveGoal::new(
                    req.request_id.clone(), req.request_id.clone(), goal_xyz, self.cfg.goal_reached_m,
                );
                goal.goal_epoch = goal_epoch;
                goal.plan_job_id = plan_job_id;
                goal.requested_goal_xyz = target_xyz;
                goal.execution_map = Some((session_id.clone(), reset_epoch));
                goal.segment = Some(SegmentMeta {
                    request_id: req.request_id.clone(), session_id: session_id.clone(),
                    reset_epoch, generation: gen, live,
                });
                self.activate_ready_goal(goal, waypoints, replacing_segment, mono_s, true, pubs);
                pub_ack(true, &session_id, reset_epoch, gen, live, "accepted");
                pub_status(SEGMENT_STATE_ACCEPTED, &session_id, reset_epoch, gen, live, "accepted");
                pub_status(SEGMENT_STATE_EXECUTING, &session_id, reset_epoch, gen, live, "executing");
            }
            Err(reason) => {
                pub_ack(false, &req.session_id, req.reset_epoch, gen, live, &reason);
                pub_status(SEGMENT_STATE_FAILED, &req.session_id, req.reset_epoch, gen, live, &reason);
            }
        }
    }

    pub(super) fn drain_planner_replies(&mut self, pubs: &NavdPubs) {
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        while let Some(reply) = self.planner.try_recv() {
            match reply {
                PlanWorkerReply::Prewarmed { .. } => {}
                PlanWorkerReply::ChainPlanned { goal_epoch: plan_job_id, task_id, request_id, result } => {
                    let planned = match result {
                        Ok(o) if !o.path.is_empty() && !o.milestones.is_empty() => Ok(PlannedRoute {
                            pts: o.path,
                            milestones: o.milestones.into_iter().map(|cm| ViaMilestone {
                                step: cm.step, path_index: cm.path_index, snapped_xyz: cm.snapped_xyz, reached: false,
                            }).collect(),
                            skipped: o.skipped,
                            is_chain: true,
                        }),
                        Ok(_) => Err("empty_chain_path".to_owned()),
                        Err(reason) => Err(reason),
                    };
                    self.apply_plan_reply(plan_job_id, task_id, request_id, planned, mono_s, pubs);
                }
                PlanWorkerReply::MultiQueryPlanned { request_id, start, result } => {
                    self.multi_plan_inflight.remove(&request_id);
                    let msg_out = match result {
                        Ok(o) => self.multi_plan_result_msg(request_id.clone(), start, "octoplanner3d_rs", o),
                        Err(e) => msg::MultiPlanResult {
                            header: now_header(&self.map_frame), request_id: request_id.clone(),
                            planner: "octoplanner3d_rs".to_owned(), start: msg_point(start), reason: e,
                            ..Default::default()
                        },
                    };
                    if !request_id.is_empty() {
                        self.multi_plan_cache.insert(request_id, msg_out.clone(), mono_s);
                    }
                    let _ = pubs.multi_plan_res.publish(&msg_out);
                }
                PlanWorkerReply::QueryPlanned { request_id, start, goal, result } => {
                    self.plan_query_inflight.remove(&request_id);
                    let mut msg_out = msg::PlanResult {
                        header: now_header(&self.map_frame), request_id: request_id.clone(),
                        planner: "octoplanner3d_rs".to_owned(), start: msg_point(start), goal: msg_point(goal),
                        ..Default::default()
                    };
                    match result {
                        Ok(pr) => {
                            let ok = pr.ok && pr.reached_goal && !pr.path.is_empty();
                            msg_out.feasible = ok;
                            msg_out.start_valid = pr.meta.endpoint_failure
                                != lingtu_mls_core::planner::LT_MLS_ENDPOINT_FAIL_START_SNAP
                                && pr.meta.start_raw_outside_bounds == 0;
                            msg_out.elapsed_ms = pr.elapsed_ms;
                            msg_out.reason = if ok { "ok".to_owned() } else { mls_plan_failure_reason(&pr, "empty_path") };
                            if ok {
                                msg_out.path = pr.path.iter().map(|p| msg_point([p.point.x, p.point.y, p.point.z])).collect();
                            }
                        }
                        Err(e) => msg_out.reason = e,
                    }
                    if !request_id.is_empty() {
                        self.plan_query_cache.insert(request_id, msg_out.clone(), mono_s);
                    }
                    let _ = pubs.plan_result.publish(&msg_out);
                }
                PlanWorkerReply::GoalPlanned { goal_epoch: plan_job_id, task_id, request_id, result } => {
                    let planned = match result {
                        Ok(pr) if pr.ok && pr.reached_goal && !pr.path.is_empty() => Ok(PlannedRoute {
                            pts: pr.path.iter().map(|p| [p.point.x, p.point.y, p.point.z]).collect(),
                            milestones: Vec::new(), skipped: Vec::new(), is_chain: false,
                        }),
                        Ok(pr) => Err(mls_plan_failure_reason(&pr, "plan_failed")),
                        Err(reason) => Err(reason),
                    };
                    self.apply_plan_reply(plan_job_id, task_id, request_id, planned, mono_s, pubs);
                }
            }
        }
    }

    fn commit_planned_route_ok(
        &mut self,
        route: PlannedRoute,
        pending: Option<ActiveGoal>,
        id: (&str, &str, u64),
        flags: (bool, bool, bool),
        mono_s: f64,
        pubs: &NavdPubs,
    ) {
        let (task_id, request_id, goal_epoch) = id;
        let (was_replan, was_semantic_replan, was_paused) = flags;
        let is_chain = route.is_chain;
        let (active_reason, replan_reason, supersede_reason) = if is_chain {
            ("waypoint_chain_active", "waypoint_chain_replanned", "superseded_by_waypoint_chunk")
        } else {
            ("path_active", "path_replanned", "superseded_by_new_goal")
        };
        self.counters.plans_succeeded += 1;
        if is_chain {
            self.record_waypoint_inline_skips(&route.skipped, route.milestones.first().map(|m| &m.step));
        }
        if let Some(mut goal) = pending {
            let pts = apply_route_to_goal(&mut goal, route);
            self.preempt_active_goal(supersede_reason, supersede_reason, pubs);
            self.recovery.reset_history();
            self.blockage_gate.reset();
            self.activate_ready_goal(goal, pts, true, mono_s, false, pubs);
        } else {
            let pts = {
                let g = self.active_goal.as_mut().unwrap();
                g.planning = false;
                g.replan_in_flight = false;
                g.semantic_replan_in_flight = false;
                g.spline_dirty = true;
                apply_route_to_goal(g, route)
            };
            let fsm_goal = self.fsm_goal_for(self.active_goal.as_ref().unwrap());
            self.commit_global_path(pts, pubs);
            if was_paused {
                let _ = self.nav_fsm.sync_paused(true, mono_s, false);
                self.lifecycle_state = enums::NavigationLifecycle::PAUSED;
                self.planning_state = enums::NavigationPlanningState::READY;
                self.execution_state = enums::NavigationExecutionState::IDLE;
                self.recovery_state = enums::NavigationRecoveryState::IDLE;
                self.meta.failure_code.clear();
                return;
            }
            if was_replan {
                let _ = self.nav_fsm.on_plan_done(&fsm_goal, mono_s, true);
            } else if !was_semantic_replan {
                let _ = self.nav_fsm.observe_goal(&fsm_goal, mono_s);
            }
            self.set_executing_states();
        }
        if is_chain {
            if let Some(m) = self.waypoint_mission.as_mut() {
                m.state = enums::WaypointMissionState::EXECUTING;
            }
            self.meta.waypoint_status_dirty = true;
        }
        let status_reason = if was_replan || was_semantic_replan { replan_reason } else { active_reason };
        self.emit_goal_status(
            pubs, task_id, request_id, goal_epoch, enums::NavigationGoalState::PATH_ACTIVE, status_reason,
        );
    }

    pub(super) fn apply_plan_reply(
        &mut self,
        plan_job_id: u64,
        task_id: String,
        request_id: String,
        planned: Result<PlannedRoute, String>,
        mono_s: f64,
        pubs: &NavdPubs,
    ) {
        if self.pending_goal.as_ref().is_some_and(|p| p.plan_job_id == plan_job_id) {
            let pending = self.pending_goal.take().unwrap();
            let (goal_epoch, is_chain) = (pending.goal_epoch, pending.from_waypoints);
            match planned {
                Ok(route) => self.commit_planned_route_ok(
                    route, Some(pending), (&task_id, &request_id, goal_epoch), (false, false, false), mono_s, pubs,
                ),
                Err(reason) => {
                    self.counters.plans_failed += 1;
                    self.emit_goal_status(pubs, &task_id, &request_id, goal_epoch, enums::NavigationGoalState::FAILED, &reason);
                    if is_chain {
                        self.handle_waypoint_leg_failed(&reason, mono_s, Some(pubs));
                    }
                }
            }
            return;
        }

        let Some((goal_epoch, was_replan, was_semantic_replan, was_paused)) = self
            .active_goal
            .as_ref()
            .filter(|g| g.plan_job_id == plan_job_id)
            .map(|g| (g.goal_epoch, g.replan_in_flight, g.semantic_replan_in_flight, g.paused))
        else {
            return;
        };
        match planned {
            Ok(route) => self.commit_planned_route_ok(
                route, None, (&task_id, &request_id, goal_epoch),
                (was_replan, was_semantic_replan, was_paused), mono_s, pubs,
            ),
            Err(reason) => {
                if was_replan || was_semantic_replan {
                    if let Some(g) = self.active_goal.as_mut() {
                        g.replan_in_flight = false;
                        g.semantic_replan_in_flight = false;
                    }
                }
                if was_replan && was_paused {
                    let _ = self.nav_fsm.sync_paused(true, mono_s, false);
                    self.planning_state = enums::NavigationPlanningState::FAILED;
                    self.lifecycle_state = enums::NavigationLifecycle::PAUSED;
                    self.recovery_state = enums::NavigationRecoveryState::IDLE;
                } else if was_replan {
                    self.prune_cleared_fsm_blockages(mono_s, None, true);
                    self.planning_state = enums::NavigationPlanningState::FAILED;
                    if let Some((pos, yaw)) = self.pose {
                        let allow_recovery = !self.on_steep_stair(pos);
                        self.fail_replan_to_fsm(pos, yaw, mono_s, Some(allow_recovery), pubs);
                    } else {
                        self.counters.plans_failed += 1;
                        self.fail_active_goal(&reason, SEGMENT_STATE_FAILED, pubs);
                    }
                } else if !was_semantic_replan {
                    self.counters.plans_failed += 1;
                    self.fail_active_goal(&reason, SEGMENT_STATE_FAILED, pubs);
                }
            }
        }
    }
}
