//! Goal startup, local 3D detour / global replan submission, rolling segment
//! handling, and asynchronous planner reply draining for `NavdRuntime`.

use super::*;
use lingtu_nav_rt::waypoints::{ChunkStep, MissionAction};

// Require continuous grid blockage before aborting an active segment/grid goal
// (matches DimOS `blocked_timeout_s = 2.0`), preventing single-tick flicker aborts.
const GRID_GOAL_BLOCKED_TIMEOUT_S: f64 = 2.0;

pub(super) fn snapped_acceptance_radius(
    requested_radius_m: f64,
    requested_xyz: [f64; 3],
    snapped_xyz: [f64; 3],
) -> f64 {
    let snap_xy = (snapped_xyz[0] - requested_xyz[0]).hypot(snapped_xyz[1] - requested_xyz[1]);
    let floor_rad = 0.05_f64.min(requested_radius_m);
    (requested_radius_m - snap_xy).max(floor_rad)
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
    pub(super) active_reason: &'static str,
    pub(super) replan_reason: &'static str,
    pub(super) supersede_reason: &'static str,
    pub(super) is_chain: bool,
}

pub(super) enum StaticPlanTarget {
    Goal {
        goal_xyz: [f64; 3],
        goal_yaw: f64,
        radius_m: f64,
    },
    WaypointChain {
        chunk: Vec<ChunkStep>,
        failure_policy: i32,
        radius_m: f64,
    },
}

#[allow(clippy::too_many_arguments)]
pub(super) fn make_active_goal(
    task_id: String,
    request_id: String,
    goal_epoch: u64,
    plan_job_id: u64,
    goal_xyz: [f64; 3],
    requested_goal_xyz: [f64; 3],
    goal_yaw: f64,
    align_terminal_yaw: bool,
    acceptance_radius_m: f64,
    max_speed_mps: Option<f64>,
    planning: bool,
    cancel_flag: Arc<AtomicBool>,
) -> ActiveGoal {
    ActiveGoal {
        task_id,
        request_id,
        goal_epoch,
        plan_job_id,
        goal_xyz,
        requested_goal_xyz,
        goal_yaw,
        align_terminal_yaw,
        acceptance_radius_m,
        requested_acceptance_radius_m: acceptance_radius_m,
        max_speed_mps,
        paused: false,
        planning,
        replan_in_flight: false,
        semantic_replan_in_flight: false,
        spline_dirty: true,
        from_inspection: false,
        from_waypoints: false,
        follow_ground_z: false,
        chunk_steps: Vec::new(),
        via_milestones: Vec::new(),
        via_cursor_idx: 0,
        execution_map: None,
        segment: None,
        grid_blocked_since_s: None,
        reference_path: Vec::new(),
        reference_path_flat: Vec::new(),
        cancel_flag,
    }
}

fn apply_route_to_goal(goal: &mut ActiveGoal, route: PlannedRoute) -> Vec<[f64; 3]> {
    if route.is_chain {
        apply_chain_milestones(goal, route.milestones);
    } else if let Some(&last) = route.pts.last() {
        goal.acceptance_radius_m = snapped_acceptance_radius(
            goal.requested_acceptance_radius_m,
            goal.requested_goal_xyz,
            last,
        );
        goal.goal_xyz = last;
    }
    goal.set_reference_path(route.pts.clone());
    route.pts
}

impl NavdRuntime {
    pub(super) fn can_continue_motion(&self, continue_motion: bool) -> bool {
        continue_motion
            && self
                .active_goal
                .as_ref()
                .is_some_and(|g| !g.paused && g.segment.is_none())
            && !self.nav_fsm.recovering()
            && self.route.has_path()
    }

    pub(super) fn set_executing_states(&mut self) {
        self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
        self.planning_state = enums::NavigationPlanningState::READY;
        self.execution_state = enums::NavigationExecutionState::FOLLOWING;
        self.recovery_state = enums::NavigationRecoveryState::IDLE;
        self.failure_code.clear();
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
        self.waypoint_status_dirty = true;
    }

    pub(super) fn commit_global_path(
        &mut self,
        pts: Vec<[f64; 3]>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
    ) {
        self.last_plan_accepted = true;
        self.mppi_local.on_new_path();
        self.last_global_path_points = pts.len();
        self.last_global_path = pts.clone();
        let _ = path_pub.publish(&build_path_msg(&pts, &self.map_frame));
        self.last_global_path_published = true;
        self.route.set_path(pts);
    }

    pub(super) fn preempt_active_goal(
        &mut self,
        seg_reason: &str,
        goal_reason: &str,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) {
        if let Some(prev) = self.active_goal.take() {
            prev.cancel_flag.store(true, Ordering::SeqCst);
            if prev.from_inspection {
                self.inspection_goal_dispatched = false;
            }
            let reason = if prev.segment.is_some() {
                seg_reason
            } else {
                goal_reason
            };
            self.emit_goal_terminal(
                &prev,
                enums::NavigationGoalState::CANCELLED,
                SEGMENT_STATE_CANCELLED,
                reason,
                goal_pub,
                seg_status_pub,
            );
        }
    }

    pub(super) fn install_planning_goal(&mut self, new_goal: ActiveGoal, keep_running: bool) {
        if keep_running {
            self.pending_goal = Some(new_goal);
        } else {
            self.active_goal = Some(new_goal);
            self.lifecycle_state = enums::NavigationLifecycle::PLANNING;
            self.planning_state = enums::NavigationPlanningState::PLANNING;
            self.execution_state = enums::NavigationExecutionState::IDLE;
            self.failure_code.clear();
        }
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
            fsm_overlay_to_mls(
                &self
                    .nav_fsm
                    .build_overlay(self.counters.ticks, self.scene.generation()),
            )
        } else {
            TemporaryOverlay::default()
        };
        self.plan_job_seq += 1;
        let plan_job_id = self.plan_job_seq;
        let cancel_flag = Arc::new(AtomicBool::new(false));
        let map_path = PathBuf::from(&self.map_path);
        let identity = self.map_identity();
        let start_pose = mls_pose(start.0, start.1);
        let no_go = self.geofence.mls_no_go_regions();
        let live_obstacles = self.live_obstacle_columns_for_plan();
        let terrain_semantics = self.current_terrain_for_plan();
        let job = match target {
            StaticPlanTarget::Goal {
                goal_xyz,
                goal_yaw,
                radius_m,
            } => PlanWorkerJob::PlanGoal {
                goal_epoch: plan_job_id,
                task_id,
                request_id,
                map_path,
                identity,
                start: start_pose,
                goal: mls_pose(goal_xyz, goal_yaw),
                options: self.octo_options_for_radius(radius_m),
                no_go,
                temporary_overlay,
                live_obstacles,
                terrain_semantics,
                cancel: Arc::clone(&cancel_flag),
            },
            StaticPlanTarget::WaypointChain {
                chunk,
                failure_policy,
                radius_m,
            } => PlanWorkerJob::PlanWaypointChain {
                goal_epoch: plan_job_id,
                task_id,
                request_id,
                map_path,
                identity,
                start: start_pose,
                chunk,
                failure_policy,
                base_options: self.octo_options_for_radius(radius_m),
                no_go,
                temporary_overlay,
                live_obstacles,
                terrain_semantics,
                cancel: Arc::clone(&cancel_flag),
            },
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
        let dist_xy = (goal[0] - start[0]).hypot(goal[1] - start[1]);
        let (detour_target, tail_idx) = if dist_xy <= horizon_m {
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
                .map(|(i, _)| i)
                .unwrap_or(straight.len() - 1);
            (straight[idx], Some(idx + 1))
        };
        self.scene
            .plan_local_detour_with_budget(
                start,
                yaw,
                detour_target,
                &self.geofence,
                max_expansions,
                budget_s,
            )
            .map(|mut detour| {
                if let Some(idx) = tail_idx {
                    if idx < straight.len() {
                        detour.extend_from_slice(&straight[idx..]);
                    }
                }
                detour
            })
    }

    fn reject_new_goal(
        &mut self,
        task_id: &str,
        request_id: &str,
        reason: String,
        count_plan_fail: bool,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
    ) -> Result<(), String> {
        if count_plan_fail {
            self.counters.plans_failed += 1;
        }
        self.goal_epoch_seq += 1;
        let goal_epoch = self.goal_epoch_seq;
        self.emit_goal_status(
            goal_pub,
            task_id,
            request_id,
            goal_epoch,
            enums::NavigationGoalState::FAILED,
            &reason,
        );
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
            return Err(format!(
                "control_mode_not_autonomy:{}",
                control_mode_name(self.control_mode)
            ));
        }
        if require_gate {
            let (gate_ready, gate_reason, _) = self.evaluate_gate(mono_s);
            if !gate_ready {
                return Err(gate_reason.to_owned());
            }
        }
        if require_driver {
            self.check_driver_motion_ready(mono_s)
                .map_err(str::to_owned)?;
        }
        Ok(())
    }
    pub(super) fn receive_execution_grid(
        &mut self,
        grid: msg::ExplorationExecutionGrid,
        mono_s: f64,
    ) -> bool {
        // Use the same snapshot order as the exploration supervisor. Neither
        // retransmission nor delayed delivery can renew the freshness budget.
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

    fn resolve_snapped_grid_start(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        snapped: Option<[f64; 3]>,
    ) -> [f64; 3] {
        match snapped {
            Some(s) if s != pos => {
                let clear_3d = self.scene.with_grid_view(pos, yaw, &self.geofence, false, |v| {
                    v.is_none_or(|g| g.pose_clear(pos, yaw))
                });
                if clear_3d {
                    s
                } else {
                    pos
                }
            }
            Some(s) => s,
            None => pos,
        }
    }

    fn snap_grid_start(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        limit: f64,
        max_cells: isize,
    ) -> [f64; 3] {
        let snapped = self
            .exec_grid
            .as_ref()
            .and_then(|(grid, _)| ExecutionGrid::new(grid, limit).ok())
            .and_then(|view| view.snap_free_near(pos, max_cells));
        self.resolve_snapped_grid_start(pos, yaw, snapped)
    }

    fn path_hits_confirmed_glass(&self, start: [f64; 3], path: &[[f64; 3]]) -> bool {
        let segs = self.scene.glass_confirmed_segments();
        if segs.is_empty() || path.is_empty() {
            return false;
        }
        let mut prev = start;
        for &pt in path {
            let dx = pt[0] - prev[0];
            let dy = pt[1] - prev[1];
            let dz = pt[2] - prev[2];
            let steps = (dx.hypot(dy) / 0.20).ceil().max(1.0) as usize;
            for k in 1..=steps {
                let t = (k as f64) / (steps as f64);
                let p = [prev[0] + t * dx, prev[1] + t * dy, prev[2] + t * dz];
                if segs.iter().any(|&(a, b, gz)| {
                    (p[2] - gz).abs() <= 0.65 && super::glass_pt_seg_dist(p, a, b) <= 0.35
                }) {
                    return true;
                }
            }
            prev = pt;
        }
        false
    }

    // The direct 3D mode has no execution-grid producer. A rejected grid plan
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
        let yaw = self.pose.map(|(_, y)| y).unwrap_or(0.0);
        let eff_start = self.snap_grid_start(start, yaw, self.cfg.segment_risk_resume, 4);
        let (grid, _) = self.exec_grid.as_ref()?;
        let mut res = plan_execution_segment_3d(
            grid,
            eff_start,
            target,
            self.cfg.segment_risk_resume,
            45.0,
        );
        if let Ok(ref mut pts) = res {
            if let Some(first) = pts.first() {
                if (first[0] - start[0]).hypot(first[1] - start[1]) > 0.05 {
                    pts.insert(0, start);
                }
            }
            // Traversability exec_grid cannot see transparent glass; fall through
            // to the 3D scene detour path instead of dispatching through glass.
            if self.path_hits_confirmed_glass(start, pts) {
                return None;
            }
        }
        Some(res)
    }

    // Only goals admitted on a rolling grid are bound to its lifetime.
    fn goal_grid(&self, mono_s: f64, limit: f64) -> Result<Option<ExecutionGrid<'_>>, &'static str> {
        let Some(goal) = self.active_goal.as_ref() else {
            return Ok(None);
        };
        let Some((session, epoch)) = goal.execution_map.as_ref() else {
            return Ok(None);
        };
        let (grid, at) = self.exec_grid.as_ref().ok_or("execution_grid_missing")?;
        if mono_s - at > self.cfg.segment_map_max_age_s {
            return Err("execution_grid_stale");
        }
        if let Some(seg) = goal.segment.as_ref() {
            if !grid.live
                || grid.header.frame_id != "map"
                || grid.session_id != seg.session_id
                || grid.reset_epoch != seg.reset_epoch
                || grid.generation < seg.generation
            {
                return Err("binding_mismatch");
            }
        } else if grid.session_id != *session || grid.reset_epoch != *epoch {
            return Err("binding_mismatch");
        }
        ExecutionGrid::new(grid, limit).map(Some)
    }

    pub(super) fn submit_background_replan(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
    ) -> bool {
        if !self.has_valid_static_map() {
            return false;
        }
        let Some((task_id, request_id, goal_xyz, goal_yaw, radius)) = self
            .active_goal
            .as_ref()
            .filter(|g| {
                !g.paused && !g.planning && !g.replan_in_flight && !g.semantic_replan_in_flight
            })
            .map(|g| {
                (
                    g.task_id.clone(),
                    g.request_id.clone(),
                    g.requested_goal_xyz,
                    g.goal_yaw,
                    g.requested_acceptance_radius_m,
                )
            })
        else {
            return false;
        };
        let target = match self.remaining_waypoint_chunk() {
            Some((chunk, failure_policy)) => StaticPlanTarget::WaypointChain {
                chunk,
                failure_policy,
                radius_m: radius,
            },
            None => StaticPlanTarget::Goal {
                goal_xyz,
                goal_yaw,
                radius_m: radius,
            },
        };
        let Ok((plan_job_id, cancel_flag)) =
            self.submit_static_plan_job(task_id, request_id, (pos, yaw), target, true, mono_s)
        else {
            return false;
        };
        if let Some(g) = self.active_goal.as_mut() {
            g.cancel_flag.store(true, Ordering::SeqCst);
            g.plan_job_id = plan_job_id;
            g.semantic_replan_in_flight = true;
            g.cancel_flag = cancel_flag;
        }
        self.counters.replans += 1;
        true
    }

    fn apply_grid_block_patience(
        &mut self,
        mono_s: f64,
        reason: String,
    ) -> Result<Option<Vec<[f64; 3]>>, (i32, String)> {
        if reason == "glass_blocked" {
            if let Some(g) = self.active_goal.as_mut() {
                g.grid_blocked_since_s = None;
            }
            return Err((SEGMENT_STATE_FAILED, reason));
        }
        let elapsed = self.active_goal.as_mut().map_or(0.0, |g| {
            let since = *g.grid_blocked_since_s.get_or_insert(mono_s);
            (mono_s - since).max(0.0)
        });
        if elapsed >= GRID_GOAL_BLOCKED_TIMEOUT_S {
            if let Some(g) = self.active_goal.as_mut() {
                g.grid_blocked_since_s = None;
            }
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
                (
                    g.paused,
                    g.execution_map.is_some(),
                    g.segment.is_some(),
                    g.goal_xyz,
                    g.grid_blocked_since_s.is_some(),
                )
            })
        else {
            return Ok(None);
        };
        if paused {
            if let Some(g) = self.active_goal.as_mut() {
                g.grid_blocked_since_s = None;
            }
            return Ok(None);
        }
        if !has_exec_map {
            return Ok(None);
        }
        let stale = |reason: &str| (SEGMENT_STATE_STALE_BINDING, reason.to_owned());
        let Some((pos, yaw)) = self.pose else {
            let _ = self
                .goal_grid(mono_s, self.cfg.segment_risk_stop)
                .map_err(stale)?;
            return if updated {
                Err(stale("odometry_unavailable"))
            } else {
                Ok(None)
            };
        };
        let (need_reroute, glass_blocked, target, snapped, snapped_ok) = {
            let Some(view) = self
                .goal_grid(mono_s, self.cfg.segment_risk_stop)
                .map_err(stale)?
            else {
                return Ok(None);
            };
            let path = &self.route.waypoints;
            // MPPI does not advance the pure-pursuit cursor. Trim the consumed
            // prefix geometrically when the rolling window shifts.
            let next = if path.len() > 1 {
                nearest_path_segment(path, pos).0 + 1
            } else {
                0
            };
            let remaining = &path[next.min(path.len())..];
            let glass_hit = !remaining.is_empty() && self.path_hits_confirmed_glass(pos, remaining);
            if !updated && !glass_hit && !already_blocked {
                return Ok(None);
            }
            if !remaining.is_empty() && view.path_clear(pos, remaining) && !glass_hit {
                (false, false, goal_xyz, None, false)
            } else {
                let target = if is_seg {
                    remaining
                        .last()
                        .or_else(|| path.last())
                        .copied()
                        .ok_or_else(|| stale("segment_path_missing"))?
                } else {
                    goal_xyz
                };
                // Snap across near-body LiDAR blind spots (<= 1.2 m on segments, 0.8 m on grid goals).
                let snapped = view.snap_free_near(pos, if is_seg { 6 } else { 4 });
                let snapped_ok = is_seg
                    && !glass_hit
                    && snapped.is_some_and(|s| {
                        s != pos
                            && !remaining.is_empty()
                            && view.path_clear(s, remaining)
                            && !self.path_hits_confirmed_glass(s, remaining)
                    });
                (true, glass_hit, target, snapped, snapped_ok)
            }
        };
        if !need_reroute {
            if let Some(g) = self.active_goal.as_mut() {
                g.grid_blocked_since_s = None;
            }
            return Ok(None);
        }
        let eff_start = self.resolve_snapped_grid_start(pos, yaw, snapped);
        if eff_start != pos && snapped_ok {
            if let Some(g) = self.active_goal.as_mut() {
                g.grid_blocked_since_s = None;
            }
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
                Ok(path) => {
                    if let Some(g) = self.active_goal.as_mut() {
                        g.grid_blocked_since_s = None;
                    }
                    Ok(Some(path))
                }
                Err(reason) => self.apply_grid_block_patience(mono_s, reason),
            };
        }
        let rerouted = self.exec_grid.as_ref().and_then(|(grid, _)| {
            [self.cfg.segment_risk_resume, self.cfg.segment_risk_stop]
                .into_iter()
                .find_map(|limit| {
                    plan_execution_segment_3d(grid, eff_start, target, limit, 45.0)
                        .ok()
                        .filter(|pts| !self.path_hits_confirmed_glass(eff_start, pts))
                })
        });
        if let Some(pts) = rerouted {
            if let Some(g) = self.active_goal.as_mut() {
                g.grid_blocked_since_s = None;
            }
            return Ok(Some(pts));
        }
        let reason = if glass_blocked {
            "glass_blocked"
        } else {
            "execution_grid_path_blocked"
        };
        self.apply_grid_block_patience(mono_s, reason.to_owned())
    }

    pub(super) fn detour_allowed(&self, mono_s: f64, pos: [f64; 3], path: &[[f64; 3]]) -> bool {
        !self.path_hits_confirmed_glass(pos, path)
            && self
                .goal_grid(mono_s, self.cfg.segment_risk_resume)
                .is_ok_and(|view| view.is_none_or(|grid| grid.path_clear(pos, path)))
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn submit_goal_replan(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) {
        let Some((task_id, request_id, goal_epoch, goal_xyz, goal_yaw, radius, is_seg)) =
            self.active_goal.as_ref().map(|g| {
                (
                    g.task_id.clone(),
                    g.request_id.clone(),
                    g.goal_epoch,
                    g.requested_goal_xyz,
                    g.goal_yaw,
                    g.requested_acceptance_radius_m,
                    g.segment.is_some(),
                )
            })
        else {
            return;
        };
        self.counters.replans += 1;

        // Multi-point mission replans preserve every remaining unreached waypoint in the chunk.
        let remaining_chain = self.remaining_waypoint_chunk();
        if self.has_valid_static_map() {
            let (target, status_reason) = match remaining_chain {
                Some((chunk, failure_policy)) => (
                    StaticPlanTarget::WaypointChain {
                        chunk,
                        failure_policy,
                        radius_m: radius,
                    },
                    "replanning_waypoint_chain",
                ),
                None => (
                    StaticPlanTarget::Goal {
                        goal_xyz,
                        goal_yaw,
                        radius_m: radius,
                    },
                    "replanning_after_blockage",
                ),
            };
            match self.submit_static_plan_job(
                task_id.clone(),
                request_id.clone(),
                (pos, yaw),
                target,
                true,
                mono_s,
            ) {
                Ok((plan_job_id, cancel_flag)) => {
                    if let Some(g) = self.active_goal.as_mut() {
                        g.cancel_flag.store(true, Ordering::SeqCst);
                        g.plan_job_id = plan_job_id;
                        g.replan_in_flight = true;
                        g.semantic_replan_in_flight = false;
                        g.cancel_flag = cancel_flag;
                    }
                    self.planning_state = enums::NavigationPlanningState::PLANNING;
                    self.emit_goal_status(
                        goal_pub,
                        &task_id,
                        &request_id,
                        goal_epoch,
                        enums::NavigationGoalState::PLANNING,
                        status_reason,
                    );
                }
                Err(_) => {
                    let fsm_goal = self.fsm_goal_for(self.active_goal.as_ref().unwrap());
                    let dec = self.nav_fsm.on_plan_done(&fsm_goal, mono_s, false);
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
            return;
        }
        if self.has_configured_static_map() {
            self.counters.plans_failed += 1;
            self.fail_active_goal(
                "static_map_missing",
                SEGMENT_STATE_FAILED,
                goal_pub,
                seg_status_pub,
            );
            return;
        }

        if let Some((remaining_chunk, failure_policy)) = remaining_chain {
            let follow_ground_z = self
                .active_goal
                .as_ref()
                .is_some_and(|g| g.follow_ground_z);
            match self.plan_mapless_chain(
                pos,
                yaw,
                &remaining_chunk,
                failure_policy,
                follow_ground_z,
            ) {
                Ok((stitched, milestones, skipped)) => {
                    self.record_waypoint_inline_skips(
                        &skipped,
                        milestones.first().map(|m| &m.step),
                    );
                    if let Some(g) = self.active_goal.as_mut() {
                        apply_chain_milestones(g, milestones);
                        g.set_reference_path(stitched.clone());
                        g.spline_dirty = true;
                    }
                    self.last_global_path_points = stitched.len();
                    self.last_global_path = stitched.clone();
                    let _ = local_path_pub.publish(&build_path_msg(&stitched, &self.map_frame));
                    self.last_local_path_pub_s = mono_s;
                    self.mppi_local.on_new_path();
                    self.route.set_path(stitched);
                    let fsm_goal = self.fsm_goal_for(self.active_goal.as_ref().unwrap());
                    let _ = self.nav_fsm.on_plan_done(&fsm_goal, mono_s, true);
                }
                Err(_) => {
                    let fsm_goal = self.fsm_goal_for(self.active_goal.as_ref().unwrap());
                    let dec = self.nav_fsm.on_plan_done(&fsm_goal, mono_s, false);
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
            return;
        }

        let mut replanned = if is_seg
            && self
                .exec_grid
                .as_ref()
                .is_some_and(|(_, at)| mono_s - *at <= self.cfg.segment_map_max_age_s)
        {
            let eff_start = self.snap_grid_start(pos, yaw, self.cfg.segment_risk_resume, 6);
            self.exec_grid
                .as_ref()
                .and_then(|(grid, _)| self.plan_rolling_segment(grid, eff_start, goal_xyz).ok())
        } else {
            None
        };
        if replanned.is_none() {
            replanned = self
                .plan_mapless_detour_leg(pos, yaw, goal_xyz, 4.5, 1200, 0.015)
                .filter(|pts| self.detour_allowed(mono_s, pos, pts));
        }
        let fsm_goal = self.fsm_goal_for(self.active_goal.as_ref().unwrap());
        if let Some(pts) = replanned {
            self.last_local_path_points = pts.len();
            self.last_local_path = pts.clone();
            let _ = local_path_pub.publish(&build_path_msg(&pts, &self.map_frame));
            self.last_local_path_pub_s = mono_s;
            if let Some(g) = self.active_goal.as_mut() {
                if g.segment.is_some() {
                    if let Some(&last) = pts.last() {
                        g.goal_xyz = last;
                    }
                }
                g.set_reference_path(pts.clone());
                g.spline_dirty = true;
            }
            self.mppi_local.on_new_path();
            self.route.set_path(pts);
            let _ = self.nav_fsm.on_plan_done(&fsm_goal, mono_s, true);
            self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
            self.planning_state = enums::NavigationPlanningState::READY;
            self.execution_state = enums::NavigationExecutionState::FOLLOWING;
        } else {
            let dec = self.nav_fsm.on_plan_done(&fsm_goal, mono_s, false);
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
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) -> Result<(), String> {
        let now_s = now_seconds();
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        self.check_autonomy_admission(mono_s, true, true)?;
        let Some((start_pos, start_yaw)) = self.pose else {
            return Err("odometry_unavailable".to_owned());
        };
        if let Some(zone) = self
            .geofence
            .violated_zone_3d(goal_xyz[0], goal_xyz[1], goal_xyz[2])
        {
            return Err(format!("goal_in_geofence:{zone}"));
        }

        let radius = if acceptance_radius_m.is_finite() && acceptance_radius_m > 0.01 {
            acceptance_radius_m
        } else {
            self.cfg.goal_reached_m
        };
        let keep_running = self.can_continue_motion(continue_motion);

        if self.has_valid_static_map() {
            if !from_inspection && self.inspection_exec.active() {
                self.cancel_active_inspection("superseded_by_new_goal", now_s);
            }
            self.cancel_active_waypoint_mission("superseded_by_new_goal");
            self.cancel_pending_goal("superseded_by_new_goal", goal_pub);
            if !keep_running {
                self.preempt_active_goal(
                    "preempted_by_goal",
                    "superseded_by_new_goal",
                    goal_pub,
                    seg_status_pub,
                );
                self.reset_goal_executors();
                self.clear_global_path(Some(path_pub));
                self.recovery_state = enums::NavigationRecoveryState::IDLE;
            }

            self.goal_epoch_seq += 1;
            let goal_epoch = self.goal_epoch_seq;
            self.emit_goal_status(
                goal_pub,
                &task_id,
                &request_id,
                goal_epoch,
                enums::NavigationGoalState::PLANNING,
                "planning",
            );
            let clear_mono_s = self.start_instant.elapsed().as_secs_f64();
            let (plan_job_id, cancel_flag) = match self.submit_static_plan_job(
                task_id.clone(),
                request_id.clone(),
                (start_pos, start_yaw),
                StaticPlanTarget::Goal {
                    goal_xyz,
                    goal_yaw,
                    radius_m: radius,
                },
                false,
                clear_mono_s,
            ) {
                Ok(job) => job,
                Err(err) => {
                    if !keep_running {
                        self.lifecycle_state = enums::NavigationLifecycle::FAILED;
                        self.planning_state = enums::NavigationPlanningState::FAILED;
                        self.execution_state = enums::NavigationExecutionState::IDLE;
                        self.failure_code = err.clone();
                    }
                    self.emit_goal_status(
                        goal_pub,
                        &task_id,
                        &request_id,
                        goal_epoch,
                        enums::NavigationGoalState::FAILED,
                        &err,
                    );
                    return Err(err);
                }
            };
            let mut new_goal = make_active_goal(
                task_id,
                request_id,
                goal_epoch,
                plan_job_id,
                goal_xyz,
                goal_xyz,
                goal_yaw,
                align_terminal_yaw,
                radius,
                goal_speed_limit,
                true,
                cancel_flag,
            );
            new_goal.from_inspection = from_inspection;
            self.install_planning_goal(new_goal, keep_running);
            return Ok(());
        }
        if self.has_configured_static_map() {
            // Validate static map presence before cancelling any active goal.
            return self.reject_new_goal(
                &task_id,
                &request_id,
                "static_map_missing".to_owned(),
                true,
                goal_pub,
            );
        }

        // Open-space / mapless 3D path checked against geofence & live 3D LocalObstacleMap
        // before cancelling any currently executing goal.
        if let Some(zone) = self
            .geofence
            .segment_violates_3d(start_pos, goal_xyz)
            .map(str::to_owned)
        {
            return self.reject_new_goal(
                &task_id,
                &request_id,
                format!("path_in_geofence:{zone}"),
                false,
                goal_pub,
            );
        }
        if let Err(reason) =
            super::validate_mapless_goal_3d(self, start_pos, start_yaw, goal_xyz, false)
        {
            return self.reject_new_goal(&task_id, &request_id, reason, true, goal_pub);
        }
        let (waypoints, used_exec_grid) =
            if let Some(plan) = self.live_grid_path(mono_s, start_pos, goal_xyz) {
                match plan {
                    Ok(points) => (points, true),
                    Err(reason) => {
                        return self.reject_new_goal(&task_id, &request_id, reason, true, goal_pub);
                    }
                }
            } else {
                let straight = sample_straight_line(start_pos, goal_xyz, 0.35);
                let start_to_goal_3d = (goal_xyz[0] - start_pos[0])
                    .hypot(goal_xyz[1] - start_pos[1])
                    .hypot(goal_xyz[2] - start_pos[2]);
                if start_to_goal_3d > radius
                    && self.scene.path_segment_blocked(
                        start_pos,
                        start_yaw,
                        &straight,
                        0,
                        start_to_goal_3d.min(4.5),
                        &self.geofence,
                    )
                {
                    let Some(detour) =
                        self.plan_mapless_detour_leg(start_pos, start_yaw, goal_xyz, 4.5, 1200, 0.015)
                    else {
                        return self.reject_new_goal(
                            &task_id,
                            &request_id,
                            "path_blocked_by_obstacle".to_owned(),
                            false,
                            goal_pub,
                        );
                    };
                    (detour, false)
                } else {
                    (straight, false)
                }
            };
        if !from_inspection && self.inspection_exec.active() {
            self.cancel_active_inspection("superseded_by_new_goal", now_s);
        }
        self.cancel_active_waypoint_mission("superseded_by_new_goal");
        self.cancel_pending_goal("superseded_by_new_goal", goal_pub);
        self.preempt_active_goal(
            "preempted_by_goal",
            "superseded_by_new_goal",
            goal_pub,
            seg_status_pub,
        );
        if !keep_running {
            self.reset_goal_executors();
            self.clear_global_path(Some(path_pub));
            self.recovery_state = enums::NavigationRecoveryState::IDLE;
        }
        self.goal_epoch_seq += 1;
        let goal_epoch = self.goal_epoch_seq;
        self.plan_job_seq += 1;
        let plan_job_id = self.plan_job_seq;
        self.emit_goal_status(
            goal_pub,
            &task_id,
            &request_id,
            goal_epoch,
            enums::NavigationGoalState::PLANNING,
            "planning",
        );
        self.recovery.reset_history();
        self.blockage_gate.reset();
        self.last_local_path_points = self.last_local_path_points.max(waypoints.len());
        if self.last_local_path.is_empty() {
            self.last_local_path = waypoints.clone();
        }
        self.commit_global_path(waypoints.clone(), path_pub);
        let mut goal = make_active_goal(
            task_id.clone(),
            request_id.clone(),
            goal_epoch,
            plan_job_id,
            goal_xyz,
            goal_xyz,
            goal_yaw,
            align_terminal_yaw,
            radius,
            goal_speed_limit,
            false,
            Arc::new(AtomicBool::new(false)),
        );
        goal.from_inspection = from_inspection;
        goal.execution_map = used_exec_grid
            .then(|| {
                self.exec_grid
                    .as_ref()
                    .map(|(grid, _)| (grid.session_id.clone(), grid.reset_epoch))
            })
            .flatten();
        goal.set_reference_path(waypoints);
        // Reset FSM before installing a replacement goal so keep_running same-task_id
        // preemption during replan/backoff cannot latch LT_NAV_STATE_CANCELLED on the new epoch.
        if keep_running {
            self.nav_fsm.reset();
        }
        let fsm_goal = self.fsm_goal_for(&goal);
        let _ = self.nav_fsm.observe_goal(&fsm_goal, mono_s);
        self.active_goal = Some(goal);
        self.set_executing_states();
        self.emit_goal_status(
            goal_pub,
            &task_id,
            &request_id,
            goal_epoch,
            enums::NavigationGoalState::PATH_ACTIVE,
            "path_active",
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
            grid,
            start,
            target,
            self.cfg.segment_risk_resume,
            self.cfg.segment_max_distance_m,
        )?;
        if path.len() > self.cfg.segment_max_waypoints {
            return Err("segment_exceeds_max_waypoints".into());
        }
        if self.path_hits_confirmed_glass(start, &path) {
            return Err("glass_blocked".into());
        }
        Ok(path)
    }

    pub(super) fn install_grid_goal_path(
        &mut self,
        waypoints: Vec<[f64; 3]>,
        global_path_pub: Option<&lingtu_zenoh_bus::TypedPublisher<msg::Path>>,
        local_path_pub: Option<&lingtu_zenoh_bus::TypedPublisher<msg::Path>>,
    ) {
        if let Some(goal) = self.active_goal.as_mut() {
            if goal.segment.is_some() {
                if let Some(&last) = waypoints.last() {
                    goal.goal_xyz = last;
                }
            }
            goal.set_reference_path(waypoints.clone());
            goal.grid_blocked_since_s = None;
            goal.spline_dirty = true;
        }
        self.last_plan_accepted = true;
        self.mppi_local.on_new_path();
        self.last_global_path_points = waypoints.len();
        self.last_global_path = waypoints.clone();
        self.last_local_path_points = waypoints.len();
        self.last_local_path = waypoints.clone();
        let path_msg = build_path_msg(&waypoints, &self.map_frame);
        if let Some(p) = global_path_pub {
            let _ = p.publish(&path_msg);
            self.last_global_path_published = true;
        }
        if let Some(p) = local_path_pub {
            let _ = p.publish(&path_msg);
        }
        self.route.set_path(waypoints);
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn handle_segment_request(
        &mut self,
        req: &msg::ExplorationSegmentRequest,
        now_s: f64,
        ack_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentAck>,
        status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        global_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
    ) {
        self.counters.segment_rx += 1;
        let pub_ack = |accepted: bool,
                       session_id: &str,
                       reset_epoch: u64,
                       generation: u64,
                       live: bool,
                       reason: &str| {
            let _ = ack_pub.publish(&msg::ExplorationSegmentAck {
                header: now_header("map"),
                request_id: req.request_id.clone(),
                kind: req.kind,
                accepted,
                session_id: session_id.to_owned(),
                reset_epoch,
                generation,
                live,
                reason: reason.to_owned(),
            });
        };
        let pub_status = |state: i32,
                          session_id: &str,
                          reset_epoch: u64,
                          generation: u64,
                          live: bool,
                          reason: &str| {
            let _ = status_pub.publish(&msg::ExplorationSegmentStatus {
                header: now_header("map"),
                request_id: req.request_id.clone(),
                state,
                session_id: session_id.to_owned(),
                reset_epoch,
                generation,
                live,
                reason: reason.to_owned(),
            });
        };

        if req.kind == SEGMENT_CMD_CANCEL {
            let active_seg = self.active_goal.as_ref().and_then(|g| g.segment.as_ref());
            let (gen, live) = active_seg
                .map(|s| (s.generation, s.live))
                .unwrap_or((req.minimum_generation, true));
            if active_seg.is_some() {
                self.cancel_active_goal("cancelled", goal_pub, status_pub);
            }
            pub_ack(true, &req.session_id, req.reset_epoch, gen, live, "cancelled");
            return;
        }
        if req.kind != SEGMENT_CMD_EXECUTE {
            pub_ack(false, &req.session_id, req.reset_epoch, 0, false, "unknown_segment_kind");
            return;
        }

        let reject = |reason: &str, gen: u64, live: bool, stale: bool| {
            pub_ack(false, &req.session_id, req.reset_epoch, gen, live, reason);
            if stale {
                pub_status(
                    SEGMENT_STATE_STALE_BINDING,
                    &req.session_id,
                    req.reset_epoch,
                    gen,
                    live,
                    reason,
                );
            }
        };

        let mono_s = self.start_instant.elapsed().as_secs_f64();
        if let Err(reason) = self.check_autonomy_admission(mono_s, true, false) {
            reject(&reason, 0, false, false);
            return;
        }
        let Some((pose_pos, pose_yaw)) = self.pose else {
            reject("odometry_unavailable", 0, false, false);
            return;
        };
        let target_xyz = [
            req.target.position.x,
            req.target.position.y,
            req.target.position.z,
        ];
        if let Some(zone) = self
            .geofence
            .violated_zone_3d(target_xyz[0], target_xyz[1], target_xyz[2])
        {
            reject(&format!("goal_in_geofence:{zone}"), 0, false, false);
            return;
        }
        let Some((grid, grid_at)) = self.exec_grid.as_ref() else {
            reject("execution_grid_missing", 0, false, false);
            return;
        };
        if mono_s - *grid_at > self.cfg.segment_map_max_age_s {
            reject("execution_grid_stale", grid.generation, grid.live, true);
            return;
        }
        if !grid.live
            || grid.header.frame_id != "map"
            || (!req.session_id.is_empty() && grid.session_id != req.session_id)
            || grid.reset_epoch != req.reset_epoch
            || grid.generation < req.minimum_generation
        {
            reject("binding_mismatch", grid.generation, grid.live, true);
            return;
        }

        // Mirror check_grid_goal: if the robot sits inside a near-body LiDAR blind spot
        // (up to 1.2 m on Dual MID-360) or doorway inflation margin while its 3D twin-cylinder
        // footprint is clear, snap start to the nearest traversable surface cell.
        let eff_start = self.snap_grid_start(pose_pos, pose_yaw, self.cfg.segment_risk_resume, 6);
        let Some((grid, _)) = self.exec_grid.as_ref() else {
            reject("execution_grid_missing", 0, false, false);
            return;
        };
        let (gen, live, session_id, reset_epoch) = (
            grid.generation,
            grid.live,
            grid.session_id.clone(),
            grid.reset_epoch,
        );
        match self.plan_rolling_segment(grid, eff_start, target_xyz) {
            Ok(waypoints) => {
                let goal_xyz = waypoints.last().copied().unwrap_or(target_xyz);
                let replacing_segment = self
                    .active_goal
                    .as_ref()
                    .is_some_and(|g| g.segment.is_some());
                self.cancel_pending_goal("preempted_by_segment", goal_pub);
                self.preempt_active_goal(
                    "preempted_by_segment",
                    "preempted_by_segment",
                    goal_pub,
                    status_pub,
                );
                self.cancel_active_inspection("preempted_by_segment", now_s);
                self.cancel_active_waypoint_mission("preempted_by_segment");
                // Keep MPPI/smoother warm when rolling-replacing an active segment; reset FSM
                // and recovery gates so the new segment starts with clean counters.
                if replacing_segment {
                    self.nav_fsm.reset();
                    self.recovery.reset_history();
                    self.blockage_gate.reset();
                } else {
                    self.reset_goal_executors();
                }
                self.goal_epoch_seq += 1;
                let goal_epoch = self.goal_epoch_seq;
                self.plan_job_seq += 1;
                let plan_job_id = self.plan_job_seq;
                let mut goal = make_active_goal(
                    req.request_id.clone(),
                    req.request_id.clone(),
                    goal_epoch,
                    plan_job_id,
                    goal_xyz,
                    target_xyz,
                    0.0,
                    false,
                    self.cfg.goal_reached_m,
                    None,
                    false,
                    Arc::new(AtomicBool::new(false)),
                );
                goal.execution_map = Some((session_id.clone(), reset_epoch));
                goal.segment = Some(SegmentMeta {
                    request_id: req.request_id.clone(),
                    session_id: session_id.clone(),
                    reset_epoch,
                    generation: gen,
                    live,
                });
                goal.set_reference_path(waypoints.clone());
                let fsm_goal = self.fsm_goal_for(&goal);
                let _ = self.nav_fsm.observe_goal(&fsm_goal, mono_s);
                self.active_goal = Some(goal);
                self.install_grid_goal_path(waypoints, Some(global_path_pub), Some(local_path_pub));
                self.set_executing_states();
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

    pub(super) fn drain_planner_replies(
        &mut self,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
        plan_result_pub: &lingtu_zenoh_bus::TypedPublisher<msg::PlanResult>,
        multi_plan_res_pub: &lingtu_zenoh_bus::TypedPublisher<msg::MultiPlanResult>,
    ) {
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        while let Some(reply) = self.planner.try_recv() {
            match reply {
                PlanWorkerReply::Prewarmed { .. } => {}
                PlanWorkerReply::ChainPlanned {
                    goal_epoch: plan_job_id,
                    task_id,
                    request_id,
                    result,
                } => {
                    self.apply_chain_plan_reply(
                        plan_job_id,
                        task_id,
                        request_id,
                        result,
                        mono_s,
                        goal_pub,
                        path_pub,
                        local_path_pub,
                        seg_status_pub,
                    );
                }
                PlanWorkerReply::MultiQueryPlanned {
                    request_id,
                    start,
                    result,
                } => {
                    self.multi_plan_inflight.remove(&request_id);
                    let mut msg_out = msg::MultiPlanResult {
                        header: now_header(&self.map_frame),
                        request_id: request_id.clone(),
                        planner: "octoplanner3d_rs".to_owned(),
                        start: msg::Point { x: start[0], y: start[1], z: start[2] },
                        ..Default::default()
                    };
                    match result {
                        Ok(o) => {
                            msg_out.feasible = o.feasible;
                            msg_out.start_valid = o.start_valid;
                            msg_out.reason = o.reason;
                            msg_out.elapsed_ms = o.elapsed_ms;
                            msg_out.total_distance_m = o.total_distance_m;
                            msg_out.ordered_indices = o.ordered_indices;
                            msg_out.legs = o.legs;
                            msg_out.path = o
                                .path
                                .into_iter()
                                .map(|p| msg::Point { x: p[0], y: p[1], z: p[2] })
                                .collect();
                        }
                        Err(e) => msg_out.reason = e,
                    }
                    if !request_id.is_empty() {
                        self.multi_plan_cache.insert(request_id, msg_out.clone(), mono_s);
                    }
                    let _ = multi_plan_res_pub.publish(&msg_out);
                }
                PlanWorkerReply::QueryPlanned {
                    request_id,
                    start,
                    goal,
                    result,
                } => {
                    self.plan_query_inflight.remove(&request_id);
                    let mut msg_out = msg::PlanResult {
                        header: now_header(&self.map_frame),
                        request_id: request_id.clone(),
                        planner: "octoplanner3d_rs".to_owned(),
                        start: msg::Point { x: start[0], y: start[1], z: start[2] },
                        goal: msg::Point { x: goal[0], y: goal[1], z: goal[2] },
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
                            msg_out.reason = if ok {
                                "ok".to_owned()
                            } else if !pr.failure_reason.is_empty() {
                                pr.failure_reason
                            } else if pr.ok && !pr.reached_goal {
                                "goal_unreachable".to_owned()
                            } else {
                                "empty_path".to_owned()
                            };
                            if ok {
                                msg_out.path = pr
                                    .path
                                    .iter()
                                    .map(|p| msg::Point {
                                        x: p.point.x,
                                        y: p.point.y,
                                        z: p.point.z,
                                    })
                                    .collect();
                            }
                        }
                        Err(e) => msg_out.reason = e,
                    }
                    if !request_id.is_empty() {
                        self.plan_query_cache.insert(request_id, msg_out.clone(), mono_s);
                    }
                    let _ = plan_result_pub.publish(&msg_out);
                }
                PlanWorkerReply::GoalPlanned {
                    goal_epoch: plan_job_id,
                    task_id,
                    request_id,
                    result,
                } => {
                    let planned = match result {
                        Ok(pr) if pr.ok && pr.reached_goal && !pr.path.is_empty() => {
                            Ok(PlannedRoute {
                                pts: pr
                                    .path
                                    .iter()
                                    .map(|p| [p.point.x, p.point.y, p.point.z])
                                    .collect(),
                                milestones: Vec::new(),
                                skipped: Vec::new(),
                                active_reason: "path_active",
                                replan_reason: "path_replanned",
                                supersede_reason: "superseded_by_new_goal",
                                is_chain: false,
                            })
                        }
                        Ok(pr) if !pr.failure_reason.is_empty() => Err(pr.failure_reason),
                        Ok(pr) if pr.ok && !pr.reached_goal => Err("goal_unreachable".to_owned()),
                        Ok(_) => Err("plan_failed".to_owned()),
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
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn apply_plan_reply(
        &mut self,
        plan_job_id: u64,
        task_id: String,
        request_id: String,
        planned: Result<PlannedRoute, String>,
        mono_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) {
        // 1. Background `continue_motion` replacement goal or waypoint chunk.
        if self
            .pending_goal
            .as_ref()
            .is_some_and(|p| p.plan_job_id == plan_job_id)
        {
            let mut pending = self.pending_goal.take().unwrap();
            let goal_epoch = pending.goal_epoch;
            let is_chain = pending.from_waypoints;
            match planned {
                Ok(route) => {
                    self.counters.plans_succeeded += 1;
                    let (active_reason, supersede_reason, route_is_chain) =
                        (route.active_reason, route.supersede_reason, route.is_chain);
                    if route_is_chain {
                        self.record_waypoint_inline_skips(
                            &route.skipped,
                            route.milestones.first().map(|m| &m.step),
                        );
                    }
                    let pts = apply_route_to_goal(&mut pending, route);
                    pending.planning = false;
                    pending.spline_dirty = true;
                    self.preempt_active_goal(
                        supersede_reason,
                        supersede_reason,
                        goal_pub,
                        seg_status_pub,
                    );
                    self.recovery.reset_history();
                    self.blockage_gate.reset();
                    self.commit_global_path(pts, path_pub);
                    // Reset FSM before installing the replacement goal so same-task_id
                    // preemption during replan/backoff cannot latch CANCELLED on the new epoch.
                    self.nav_fsm.reset();
                    let fsm_goal = self.fsm_goal_for(&pending);
                    let _ = self.nav_fsm.observe_goal(&fsm_goal, mono_s);
                    self.active_goal = Some(pending);
                    self.set_executing_states();
                    if route_is_chain {
                        if let Some(m) = self.waypoint_mission.as_mut() {
                            m.state = enums::WaypointMissionState::EXECUTING;
                        }
                        self.waypoint_status_dirty = true;
                    }
                    self.emit_goal_status(
                        goal_pub,
                        &task_id,
                        &request_id,
                        goal_epoch,
                        enums::NavigationGoalState::PATH_ACTIVE,
                        active_reason,
                    );
                }
                Err(reason) => {
                    self.counters.plans_failed += 1;
                    self.emit_goal_status(
                        goal_pub,
                        &task_id,
                        &request_id,
                        goal_epoch,
                        enums::NavigationGoalState::FAILED,
                        &reason,
                    );
                    if is_chain {
                        if let Some(action) = self
                            .waypoint_mission
                            .as_mut()
                            .map(|m| m.on_leg_failed(&reason, mono_s))
                        {
                            self.waypoint_status_dirty = true;
                            match action {
                                MissionAction::DispatchChunk { .. } => {
                                    self.waypoint_pending_dispatch = Some(false);
                                }
                                MissionAction::Finished | MissionAction::Failed(_) => {
                                    self.preempt_active_goal(
                                        "waypoint_mission_terminated",
                                        "waypoint_mission_terminated",
                                        goal_pub,
                                        seg_status_pub,
                                    );
                                    self.reset_goal_executors();
                                    self.clear_global_path(Some(path_pub));
                                    self.clear_local_path(Some(local_path_pub));
                                }
                                MissionAction::None => {}
                            }
                        }
                    }
                }
            }
            return;
        }

        // 2. Active goal or waypoint chunk (initial plan or dynamic obstacle replan).
        if !self
            .active_goal
            .as_ref()
            .is_some_and(|g| g.plan_job_id == plan_job_id)
        {
            return;
        }
        let (goal_epoch, was_replan, was_semantic_replan, was_paused) = {
            let g = self.active_goal.as_ref().unwrap();
            (
                g.goal_epoch,
                g.replan_in_flight,
                g.semantic_replan_in_flight,
                g.paused,
            )
        };
        match planned {
            Ok(route) => {
                self.counters.plans_succeeded += 1;
                let (active_reason, replan_reason, is_chain) =
                    (route.active_reason, route.replan_reason, route.is_chain);
                if is_chain {
                    self.record_waypoint_inline_skips(
                        &route.skipped,
                        route.milestones.first().map(|m| &m.step),
                    );
                }
                let pts = {
                    let g = self.active_goal.as_mut().unwrap();
                    g.planning = false;
                    g.replan_in_flight = false;
                    g.semantic_replan_in_flight = false;
                    g.spline_dirty = true;
                    apply_route_to_goal(g, route)
                };
                let fsm_goal = self.fsm_goal_for(self.active_goal.as_ref().unwrap());
                self.commit_global_path(pts, path_pub);
                if was_paused {
                    // Keep the goal paused while storing the planned path for RESUME.
                    let _ = self.nav_fsm.sync_paused(true, mono_s, false);
                    self.lifecycle_state = enums::NavigationLifecycle::PAUSED;
                    self.planning_state = enums::NavigationPlanningState::READY;
                    self.execution_state = enums::NavigationExecutionState::IDLE;
                    self.recovery_state = enums::NavigationRecoveryState::IDLE;
                    self.failure_code.clear();
                } else {
                    if was_replan {
                        let _ = self.nav_fsm.on_plan_done(&fsm_goal, mono_s, true);
                    } else if !was_semantic_replan {
                        let _ = self.nav_fsm.observe_goal(&fsm_goal, mono_s);
                    }
                    self.set_executing_states();
                    if is_chain {
                        if let Some(m) = self.waypoint_mission.as_mut() {
                            m.state = enums::WaypointMissionState::EXECUTING;
                        }
                        self.waypoint_status_dirty = true;
                    }
                    self.emit_goal_status(
                        goal_pub,
                        &task_id,
                        &request_id,
                        goal_epoch,
                        enums::NavigationGoalState::PATH_ACTIVE,
                        if was_replan || was_semantic_replan {
                            replan_reason
                        } else {
                            active_reason
                        },
                    );
                }
            }
            Err(reason) => {
                if was_replan && was_paused {
                    if let Some(g) = self.active_goal.as_mut() {
                        g.replan_in_flight = false;
                        g.semantic_replan_in_flight = false;
                    }
                    let _ = self.nav_fsm.sync_paused(true, mono_s, false);
                    self.planning_state = enums::NavigationPlanningState::FAILED;
                    self.lifecycle_state = enums::NavigationLifecycle::PAUSED;
                    self.recovery_state = enums::NavigationRecoveryState::IDLE;
                } else if was_replan {
                    self.prune_cleared_fsm_blockages(mono_s, None, true);
                    let on_stair = self.pose.is_some_and(|(pos, _)| self.on_steep_stair(pos));
                    if let Some(g) = self.active_goal.as_mut() {
                        g.replan_in_flight = false;
                        g.semantic_replan_in_flight = false;
                    }
                    let fsm_goal = self.fsm_goal_for(self.active_goal.as_ref().unwrap());
                    self.planning_state = enums::NavigationPlanningState::FAILED;
                    let dec = self.nav_fsm.on_plan_done_with_recovery(
                        &fsm_goal,
                        mono_s,
                        false,
                        !on_stair,
                    );
                    if let Some((pos, yaw)) = self.pose {
                        self.apply_fsm_decision(
                            &dec,
                            pos,
                            yaw,
                            mono_s,
                            goal_pub,
                            local_path_pub,
                            seg_status_pub,
                        );
                    } else {
                        self.counters.plans_failed += 1;
                        self.fail_active_goal(
                            &reason,
                            SEGMENT_STATE_FAILED,
                            goal_pub,
                            seg_status_pub,
                        );
                    }
                } else if was_semantic_replan {
                    if let Some(g) = self.active_goal.as_mut() {
                        g.semantic_replan_in_flight = false;
                    }
                } else {
                    self.counters.plans_failed += 1;
                    self.fail_active_goal(&reason, SEGMENT_STATE_FAILED, goal_pub, seg_status_pub);
                }
            }
        }
    }
}
