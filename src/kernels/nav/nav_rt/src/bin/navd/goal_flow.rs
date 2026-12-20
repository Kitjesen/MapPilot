//! Goal startup, local 3D detour / global replan submission, rolling segment
//! handling, and asynchronous planner reply draining for `NavdRuntime`.

use super::*;

impl NavdRuntime {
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

    // The direct 3D mode has no execution-grid producer. A rejected grid plan
    // must not silently switch either a preview or an actual goal to that mode.
    pub(super) fn live_grid_path(
        &mut self,
        mono_s: f64,
        start: [f64; 3],
        target: [f64; 3],
    ) -> Option<Result<Vec<[f64; 3]>, String>> {
        let (target_in_grid, snapped) = {
            let (grid, at) = self.exec_grid.as_ref()?;
            if mono_s - at > self.cfg.segment_map_max_age_s {
                return Some(Err("execution_grid_stale".into()));
            }
            // Let long-range mapless goals outside the rolling 12 m window fall through to 3D local detour.
            match ExecutionGrid::new(grid, self.cfg.segment_risk_resume) {
                Ok(view) => (
                    view.contains(target[0], target[1]),
                    view.snap_free_near(start, 4),
                ),
                Err(_) => (true, None),
            }
        };
        if !target_in_grid {
            return None;
        }
        let yaw = self.pose.map(|(_, y)| y).unwrap_or(0.0);
        let eff_start = self.resolve_snapped_grid_start(start, yaw, snapped);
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

    pub(super) fn check_grid_goal(
        &mut self,
        mono_s: f64,
        updated: bool,
    ) -> Result<Option<Vec<[f64; 3]>>, (i32, String)> {
        let Some(goal) = self.active_goal.as_ref() else {
            return Ok(None);
        };
        if goal.paused || goal.execution_map.is_none() {
            return Ok(None);
        }
        let is_seg = goal.segment.is_some();
        let goal_xyz = goal.goal_xyz;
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
        let (need_reroute, target, snapped, snapped_ok) = {
            let Some(view) = self
                .goal_grid(mono_s, self.cfg.segment_risk_stop)
                .map_err(stale)?
            else {
                return Ok(None);
            };
            if !updated {
                return Ok(None);
            }
            let path = &self.tracker.waypoints;
            // MPPI does not advance the pure-pursuit cursor. Trim the consumed
            // prefix geometrically when the rolling window shifts.
            let next = if path.len() > 1 {
                nearest_path_segment(path, pos).0 + 1
            } else {
                0
            };
            let remaining = &path[next.min(path.len())..];
            if !remaining.is_empty() && view.path_clear(pos, remaining) {
                (false, goal_xyz, None, false)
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
                    && snapped.is_some_and(|s| {
                        s != pos && !remaining.is_empty() && view.path_clear(s, remaining)
                    });
                (true, target, snapped, snapped_ok)
            }
        };
        if !need_reroute {
            return Ok(None);
        }
        let eff_start = self.resolve_snapped_grid_start(pos, yaw, snapped);
        if eff_start != pos && snapped_ok {
            return Ok(None);
        }
        if is_seg {
            let Some((grid, _)) = self.exec_grid.as_ref() else {
                return Err(stale("execution_grid_missing"));
            };
            return self
                .plan_rolling_segment(grid, eff_start, target)
                .map(Some)
                .map_err(|reason| (SEGMENT_STATE_FAILED, reason));
        }
        if let Some((grid, _)) = self.exec_grid.as_ref() {
            for limit in [self.cfg.segment_risk_resume, self.cfg.segment_risk_stop] {
                if let Ok(rerouted) = plan_execution_segment_3d(
                    grid,
                    eff_start,
                    target,
                    limit,
                    45.0,
                ) {
                    return Ok(Some(rerouted));
                }
            }
        }
        Err((SEGMENT_STATE_FAILED, "execution_grid_path_blocked".to_owned()))
    }

    pub(super) fn detour_allowed(&self, mono_s: f64, pos: [f64; 3], path: &[[f64; 3]]) -> bool {
        self.goal_grid(mono_s, self.cfg.segment_risk_resume)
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
        let Some(g_info) = self.active_goal.as_ref().map(|g| {
            (
                g.task_id.clone(),
                g.request_id.clone(),
                g.requested_goal_xyz,
                g.goal_yaw,
                g.align_terminal_yaw,
                g.requested_acceptance_radius_m,
                g.segment.is_some(),
            )
        }) else {
            return;
        };
        let (task_id, request_id, goal_xyz, goal_yaw, align_yaw, radius, is_seg) = g_info;
        self.counters.replans += 1;

        // Multi-point mission replans preserve every remaining unreached waypoint in the chunk.
        if let Some((remaining_chunk, failure_policy)) = self.remaining_waypoint_chunk() {
            if self.has_valid_static_map() {
                self.submit_live_map_clear(mono_s, true);
                self.prune_cleared_fsm_blockages(mono_s, None, true);
                let overlay = fsm_overlay_to_mls(
                    &self
                        .nav_fsm
                        .build_overlay(self.counters.ticks, self.scene.generation()),
                );
                let goal_epoch = match self.active_goal.as_ref() {
                    Some(g) => g.goal_epoch,
                    None => return,
                };
                self.plan_job_seq += 1;
                let plan_job_id = self.plan_job_seq;
                let cancel_flag = Arc::new(AtomicBool::new(false));
                let job = PlanWorkerJob::PlanWaypointChain {
                    goal_epoch: plan_job_id,
                    task_id: task_id.clone(),
                    request_id: request_id.clone(),
                    map_path: PathBuf::from(&self.map_path),
                    identity: self.map_identity(),
                    start: mls_pose(pos, yaw),
                    chunk: remaining_chunk,
                    failure_policy,
                    base_options: self.octo_options_for_radius(radius),
                    no_go: self.geofence.mls_no_go_regions(),
                    temporary_overlay: overlay,
                    live_obstacles: self.live_obstacle_columns_for_plan(),
                    terrain_semantics: self.current_terrain_for_plan(),
                    cancel: Arc::clone(&cancel_flag),
                };
                if self.planner.submit(job).is_ok() {
                    if let Some(g) = self.active_goal.as_mut() {
                        g.cancel_flag.store(true, Ordering::SeqCst);
                        g.plan_job_id = plan_job_id;
                        g.replan_in_flight = true;
                        g.semantic_replan_in_flight = false;
                        g.cancel_flag = cancel_flag;
                    }
                    self.counters.plans_started += 1;
                    self.planning_state = enums::NavigationPlanningState::PLANNING;
                    self.emit_goal_status(
                        goal_pub,
                        &task_id,
                        &request_id,
                        goal_epoch,
                        enums::NavigationGoalState::PLANNING,
                        "replanning_waypoint_chain",
                    );
                } else if let Some(fsm_goal) =
                    self.active_goal.as_ref().map(|g| self.fsm_goal_for(g))
                {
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
            } else if self.has_configured_static_map() {
                self.counters.plans_failed += 1;
                self.fail_active_goal(
                    "static_map_missing",
                    SEGMENT_STATE_FAILED,
                    goal_pub,
                    seg_status_pub,
                );
            } else {
                match self.plan_mapless_chain(pos, yaw, &remaining_chunk, failure_policy) {
                    Ok((stitched, milestones, skipped)) => {
                        if !skipped.is_empty() {
                            if let Some(m) = self.waypoint_mission.as_mut() {
                                m.record_inline_skips(
                                    &skipped,
                                    milestones.first().map(|m| &m.step),
                                );
                            }
                            self.waypoint_status_dirty = true;
                        }
                        let (eff_radius, eff_yaw, eff_align) = if let Some(g) =
                            self.active_goal.as_mut()
                        {
                            if let Some(term) = milestones.last() {
                                let snap_xy = (term.snapped_xyz[0] - term.step.xyz[0])
                                    .hypot(term.snapped_xyz[1] - term.step.xyz[1]);
                                let floor_rad = 0.05_f64.min(term.step.acceptance_radius_m);
                                g.goal_xyz = term.snapped_xyz;
                                g.requested_goal_xyz = term.step.xyz;
                                g.goal_yaw = term.step.yaw.unwrap_or(0.0);
                                g.align_terminal_yaw = term.step.yaw.is_some();
                                g.acceptance_radius_m =
                                    (term.step.acceptance_radius_m - snap_xy).max(floor_rad);
                                g.requested_acceptance_radius_m = term.step.acceptance_radius_m;
                            }
                            if let Some(first) = milestones.first() {
                                g.max_speed_mps = first.step.max_speed_mps;
                            }
                            g.chunk_steps = milestones.iter().map(|m| m.step.clone()).collect();
                            g.via_milestones = milestones;
                            g.set_reference_path(stitched.clone());
                            g.spline_dirty = true;
                            (g.acceptance_radius_m, g.goal_yaw, g.align_terminal_yaw)
                        } else {
                            (radius, goal_yaw, align_yaw)
                        };
                        self.last_global_path_points = stitched.len();
                        self.last_global_path = stitched.clone();
                        let _ = local_path_pub.publish(&build_path_msg(&stitched, &self.map_frame));
                        self.last_local_path_pub_s = mono_s;
                        self.mppi_local.on_new_path();
                        self.tracker.set_path_with_yaw(
                            stitched,
                            eff_radius,
                            self.cfg.goal_height_tolerance_m,
                            Some(eff_yaw),
                            eff_align,
                        );
                        if let Some(fsm_goal) =
                            self.active_goal.as_ref().map(|g| self.fsm_goal_for(g))
                        {
                            let _ = self.nav_fsm.on_plan_done(&fsm_goal, mono_s, true);
                        }
                    }
                    Err(_) => {
                        if let Some(fsm_goal) =
                            self.active_goal.as_ref().map(|g| self.fsm_goal_for(g))
                        {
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
                }
            }
            return;
        }

        if self.has_valid_static_map() {
            // Refresh ray-cleared columns and drop vacated blockages BEFORE snapshotting overlay.
            self.submit_live_map_clear(mono_s, true);
            self.prune_cleared_fsm_blockages(mono_s, None, true);
            let overlay = fsm_overlay_to_mls(
                &self
                    .nav_fsm
                    .build_overlay(self.counters.ticks, self.scene.generation()),
            );
            let goal_epoch = match self.active_goal.as_ref() {
                Some(g) => g.goal_epoch,
                None => return,
            };
            self.plan_job_seq += 1;
            let plan_job_id = self.plan_job_seq;
            let cancel_flag = Arc::new(AtomicBool::new(false));
            let job = PlanWorkerJob::PlanGoal {
                goal_epoch: plan_job_id,
                task_id: task_id.clone(),
                request_id: request_id.clone(),
                map_path: PathBuf::from(&self.map_path),
                identity: self.map_identity(),
                start: mls_pose(pos, yaw),
                goal: mls_pose(goal_xyz, goal_yaw),
                options: self.octo_options_for_radius(radius),
                no_go: self.geofence.mls_no_go_regions(),
                temporary_overlay: overlay,
                live_obstacles: self.live_obstacle_columns_for_plan(),
                terrain_semantics: self.current_terrain_for_plan(),
                cancel: Arc::clone(&cancel_flag),
            };
            if self.planner.submit(job).is_ok() {
                if let Some(g) = self.active_goal.as_mut() {
                    g.cancel_flag.store(true, Ordering::SeqCst);
                    g.plan_job_id = plan_job_id;
                    g.replan_in_flight = true;
                    g.semantic_replan_in_flight = false;
                    g.cancel_flag = cancel_flag;
                }
                self.counters.plans_started += 1;
                self.planning_state = enums::NavigationPlanningState::PLANNING;
                self.emit_goal_status(
                    goal_pub,
                    &task_id,
                    &request_id,
                    goal_epoch,
                    enums::NavigationGoalState::PLANNING,
                    "replanning_after_blockage",
                );
            } else if let Some(fsm_goal) = self.active_goal.as_ref().map(|g| self.fsm_goal_for(g)) {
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
        } else if self.has_configured_static_map() {
            self.counters.plans_failed += 1;
            self.fail_active_goal(
                "static_map_missing",
                SEGMENT_STATE_FAILED,
                goal_pub,
                seg_status_pub,
            );
        } else {
            let mut replanned = if is_seg {
                let snapped = self
                    .exec_grid
                    .as_ref()
                    .filter(|(_, at)| mono_s - *at <= self.cfg.segment_map_max_age_s)
                    .and_then(|(grid, _)| {
                        ExecutionGrid::new(grid, self.cfg.segment_risk_resume)
                            .ok()
                            .and_then(|v| v.snap_free_near(pos, 6))
                    });
                let eff_start = self.resolve_snapped_grid_start(pos, yaw, snapped);
                self.exec_grid
                    .as_ref()
                    .filter(|(_, at)| mono_s - *at <= self.cfg.segment_map_max_age_s)
                    .and_then(|(grid, _)| self.plan_rolling_segment(grid, eff_start, goal_xyz).ok())
            } else {
                None
            };
            if replanned.is_none() {
                let straight = sample_straight_line(pos, goal_xyz, 0.35);
                let dist_xy = (goal_xyz[0] - pos[0]).hypot(goal_xyz[1] - pos[1]);
                let (detour_target, tail_idx) = if dist_xy <= 4.5 {
                    (goal_xyz, None)
                } else {
                    let idx = straight
                        .iter()
                        .enumerate()
                        .min_by(|(_, a), (_, b)| {
                            let da = ((a[0] - pos[0]).hypot(a[1] - pos[1]) - 4.5).abs();
                            let db = ((b[0] - pos[0]).hypot(b[1] - pos[1]) - 4.5).abs();
                            da.total_cmp(&db)
                        })
                        .map(|(i, _)| i)
                        .unwrap_or(straight.len() - 1);
                    (straight[idx], Some(idx + 1))
                };
                replanned = self
                    .scene
                    .plan_local_detour_with_budget(pos, yaw, detour_target, &self.geofence, 1200, 0.015)
                    .map(|mut detour| {
                        if let Some(idx) = tail_idx {
                            if idx < straight.len() {
                                detour.extend_from_slice(&straight[idx..]);
                            }
                        }
                        detour
                    })
                    .filter(|pts| self.detour_allowed(mono_s, pos, pts));
            }
            let fsm_goal = match self.active_goal.as_ref() {
                Some(g) => self.fsm_goal_for(g),
                None => return,
            };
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
                self.proactive_replan.clear_pending();
                self.tracker.set_path_with_yaw(
                    pts,
                    radius,
                    self.cfg.goal_height_tolerance_m,
                    (!is_seg).then_some(goal_yaw),
                    align_yaw,
                );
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
        if self.estop {
            return Err("estop_active".to_owned());
        }
        if self.geofence.corrupt_on_load() {
            return Err("geofence_corrupt".to_owned());
        }
        if self.control_mode != enums::NavigationControlMode::AUTONOMY {
            return Err(format!(
                "control_mode_not_autonomy:{}",
                control_mode_name(self.control_mode)
            ));
        }
        let now_s = now_seconds();
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        let (gate_ready, gate_reason, _) = self.evaluate_gate(mono_s);
        if !gate_ready {
            return Err(gate_reason.to_owned());
        }
        if let Err(driver_reason) = self.check_driver_motion_ready(mono_s) {
            return Err(driver_reason.to_owned());
        }
        let Some((start_pos, start_yaw)) = self.pose else {
            return Err("odometry_unavailable".to_owned());
        };
        if let Some(zone) = self.geofence.violated_zone(goal_xyz[0], goal_xyz[1]) {
            return Err(format!("goal_in_geofence:{zone}"));
        }

        let radius = if acceptance_radius_m.is_finite() && acceptance_radius_m > 0.01 {
            acceptance_radius_m
        } else {
            self.cfg.goal_reached_m
        };
        let start_to_goal_xy = (goal_xyz[0] - start_pos[0]).hypot(goal_xyz[1] - start_pos[1]);
        let keep_running = continue_motion
            && self
                .active_goal
                .as_ref()
                .is_some_and(|g| !g.paused && g.segment.is_none())
            && !self.nav_fsm.recovering()
            && self.tracker.has_path();

        if self.has_valid_static_map() {
            if !from_inspection && self.inspection_exec.active() {
                self.cancel_active_inspection("superseded_by_new_goal", now_s);
            }
            self.cancel_active_waypoint_mission("superseded_by_new_goal");
            if keep_running {
                self.cancel_pending_goal("superseded_by_new_goal", goal_pub);
            } else {
                self.cancel_pending_goal("superseded_by_new_goal", goal_pub);
                if let Some(prev) = self.active_goal.take() {
                    prev.cancel_flag.store(true, Ordering::SeqCst);
                    let reason = if prev.segment.is_some() {
                        "preempted_by_goal"
                    } else {
                        "superseded_by_new_goal"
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
                self.reset_goal_executors();
                self.clear_global_path(Some(path_pub));
                self.recovery_state = enums::NavigationRecoveryState::IDLE;
            }

            self.goal_epoch_seq += 1;
            let goal_epoch = self.goal_epoch_seq;
            self.plan_job_seq += 1;
            let plan_job_id = self.plan_job_seq;
            let cancel_flag = Arc::new(AtomicBool::new(false));

            self.emit_goal_status(
                goal_pub,
                &task_id,
                &request_id,
                goal_epoch,
                enums::NavigationGoalState::PLANNING,
                "planning",
            );

            let clear_mono_s = self.start_instant.elapsed().as_secs_f64();
            self.submit_live_map_clear(clear_mono_s, true);
            self.counters.plans_started += 1;
            let job = PlanWorkerJob::PlanGoal {
                goal_epoch: plan_job_id,
                task_id: task_id.clone(),
                request_id: request_id.clone(),
                map_path: PathBuf::from(&self.map_path),
                identity: self.map_identity(),
                start: mls_pose(start_pos, start_yaw),
                goal: mls_pose(goal_xyz, goal_yaw),
                options: self.octo_options_for_radius(radius),
                no_go: self.geofence.mls_no_go_regions(),
                temporary_overlay: TemporaryOverlay::default(),
                live_obstacles: self.live_obstacle_columns_for_plan(),
                terrain_semantics: self.current_terrain_for_plan(),
                cancel: Arc::clone(&cancel_flag),
            };
            if let Err(err) = self.planner.submit(job) {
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
            let new_goal = ActiveGoal {
                task_id,
                request_id,
                goal_epoch,
                plan_job_id,
                goal_xyz,
                requested_goal_xyz: goal_xyz,
                goal_yaw,
                align_terminal_yaw,
                acceptance_radius_m: radius,
                requested_acceptance_radius_m: radius,
                max_speed_mps: goal_speed_limit,
                paused: false,
                planning: true,
                replan_in_flight: false,
                semantic_replan_in_flight: false,
                spline_dirty: true,
                from_inspection,
                from_waypoints: false,
                chunk_steps: Vec::new(),
                via_milestones: Vec::new(),
                via_cursor_idx: 0,
                execution_map: None,
                segment: None,
                reference_path: Vec::new(),
                reference_path_flat: Vec::new(),
                cancel_flag,
            };
            if keep_running {
                self.pending_goal = Some(new_goal);
            } else {
                self.active_goal = Some(new_goal);
                self.lifecycle_state = enums::NavigationLifecycle::PLANNING;
                self.planning_state = enums::NavigationPlanningState::PLANNING;
                self.execution_state = enums::NavigationExecutionState::IDLE;
                self.failure_code.clear();
            }
        } else if self.has_configured_static_map() {
            // Validate static map presence before cancelling any active goal.
            let reason = "static_map_missing".to_owned();
            self.counters.plans_failed += 1;
            self.goal_epoch_seq += 1;
            let goal_epoch = self.goal_epoch_seq;
            self.emit_goal_status(
                goal_pub,
                &task_id,
                &request_id,
                goal_epoch,
                enums::NavigationGoalState::FAILED,
                &reason,
            );
            return Err(reason);
        } else {
            // Open-space / mapless 3D path checked against geofence & live 3D LocalObstacleMap
            // before cancelling any currently executing goal.
            if let Some(zone) = self
                .geofence
                .segment_violates([start_pos[0], start_pos[1]], [goal_xyz[0], goal_xyz[1]])
                .map(str::to_owned)
            {
                let reason = format!("path_in_geofence:{zone}");
                self.goal_epoch_seq += 1;
                let goal_epoch = self.goal_epoch_seq;
                self.emit_goal_status(
                    goal_pub,
                    &task_id,
                    &request_id,
                    goal_epoch,
                    enums::NavigationGoalState::FAILED,
                    &reason,
                );
                return Err(reason);
            }
            if let Err(reason) =
                super::validate_mapless_goal_3d(self, start_pos, start_yaw, goal_xyz, false)
            {
                self.counters.plans_failed += 1;
                self.goal_epoch_seq += 1;
                let goal_epoch = self.goal_epoch_seq;
                self.emit_goal_status(
                    goal_pub,
                    &task_id,
                    &request_id,
                    goal_epoch,
                    enums::NavigationGoalState::FAILED,
                    &reason,
                );
                return Err(reason);
            }
            let (waypoints, used_exec_grid) =
                if let Some(plan) = self.live_grid_path(mono_s, start_pos, goal_xyz) {
                    match plan {
                        Ok(points) => (points, true),
                        Err(reason) => {
                            self.counters.plans_failed += 1;
                            self.goal_epoch_seq += 1;
                            self.emit_goal_status(
                                goal_pub,
                                &task_id,
                                &request_id,
                                self.goal_epoch_seq,
                                enums::NavigationGoalState::FAILED,
                                &reason,
                            );
                            return Err(reason);
                        }
                    }
                } else {
                    let straight = sample_straight_line(start_pos, goal_xyz, 0.35);
                    let start_to_goal_3d = start_to_goal_xy.hypot(goal_xyz[2] - start_pos[2]);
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
                        let (detour_target, tail_idx) = if start_to_goal_xy <= 4.5 {
                            (goal_xyz, None)
                        } else {
                            let idx = straight
                                .iter()
                                .enumerate()
                                .min_by(|(_, a), (_, b)| {
                                    let da = ((a[0] - start_pos[0]).hypot(a[1] - start_pos[1]) - 4.5).abs();
                                    let db = ((b[0] - start_pos[0]).hypot(b[1] - start_pos[1]) - 4.5).abs();
                                    da.total_cmp(&db)
                                })
                                .map(|(i, _)| i)
                                .unwrap_or(straight.len() - 1);
                            (straight[idx], Some(idx + 1))
                        };
                        let Some(mut detour) = self.scene.plan_local_detour_with_budget(
                            start_pos,
                            start_yaw,
                            detour_target,
                            &self.geofence,
                            1200,
                            0.015,
                        ) else {
                            let reason = "path_blocked_by_obstacle".to_owned();
                            self.goal_epoch_seq += 1;
                            let goal_epoch = self.goal_epoch_seq;
                            self.emit_goal_status(
                                goal_pub,
                                &task_id,
                                &request_id,
                                goal_epoch,
                                enums::NavigationGoalState::FAILED,
                                &reason,
                            );
                            return Err(reason);
                        };
                        if let Some(idx) = tail_idx {
                            if idx < straight.len() {
                                detour.extend_from_slice(&straight[idx..]);
                            }
                        }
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
            if let Some(prev) = self.active_goal.take() {
                prev.cancel_flag.store(true, Ordering::SeqCst);
                let reason = if prev.segment.is_some() {
                    "preempted_by_goal"
                } else {
                    "superseded_by_new_goal"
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
            if !keep_running {
                self.reset_goal_executors();
                self.clear_global_path(Some(path_pub));
                self.recovery_state = enums::NavigationRecoveryState::IDLE;
            }
            self.goal_epoch_seq += 1;
            let goal_epoch = self.goal_epoch_seq;
            self.plan_job_seq += 1;
            let plan_job_id = self.plan_job_seq;
            let cancel_flag = Arc::new(AtomicBool::new(false));
            self.emit_goal_status(
                goal_pub,
                &task_id,
                &request_id,
                goal_epoch,
                enums::NavigationGoalState::PLANNING,
                "planning",
            );
            self.last_plan_accepted = true;
            self.mppi_local.on_new_path();
            self.recovery.reset_history();
            self.blockage_gate.reset();
            self.proactive_replan.reset();
            self.last_global_path_points = waypoints.len();
            self.last_global_path = waypoints.clone();
            // Never stamp an unverified mapless line into mapped floor support.
            self.scene.set_mapped_support_path(&[]);
            self.last_local_path_points = self.last_local_path_points.max(waypoints.len());
            if self.last_local_path.is_empty() {
                self.last_local_path = waypoints.clone();
            }
            let _ = path_pub.publish(&build_path_msg(&waypoints, &self.map_frame));
            self.last_global_path_published = true;
            self.tracker.set_path_with_yaw(
                waypoints.clone(),
                radius,
                self.cfg.goal_height_tolerance_m,
                Some(goal_yaw),
                align_terminal_yaw,
            );
            let goal = ActiveGoal {
                task_id: task_id.clone(),
                request_id: request_id.clone(),
                goal_epoch,
                plan_job_id,
                goal_xyz,
                requested_goal_xyz: goal_xyz,
                goal_yaw,
                align_terminal_yaw,
                acceptance_radius_m: radius,
                requested_acceptance_radius_m: radius,
                max_speed_mps: goal_speed_limit,
                paused: false,
                planning: false,
                replan_in_flight: false,
                semantic_replan_in_flight: false,
                spline_dirty: true,
                from_inspection,
                from_waypoints: false,
                chunk_steps: Vec::new(),
                via_milestones: Vec::new(),
                via_cursor_idx: 0,
                execution_map: if used_exec_grid {
                    self.exec_grid
                        .as_ref()
                        .map(|(grid, _)| (grid.session_id.clone(), grid.reset_epoch))
                } else {
                    None
                },
                segment: None,
                reference_path_flat: flatten_path_xyz(&waypoints),
                reference_path: waypoints,
                cancel_flag,
            };
            // Reset FSM before installing a replacement goal so keep_running same-task_id
            // preemption during replan/backoff cannot latch LT_NAV_STATE_CANCELLED on the new epoch.
            if keep_running {
                self.nav_fsm.reset();
            }
            let fsm_goal = self.fsm_goal_for(&goal);
            let _ = self.nav_fsm.observe_goal(&fsm_goal, mono_s);
            self.active_goal = Some(goal);
            self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
            self.planning_state = enums::NavigationPlanningState::READY;
            self.execution_state = enums::NavigationExecutionState::FOLLOWING;
            self.recovery_state = enums::NavigationRecoveryState::IDLE;
            self.failure_code.clear();
            self.emit_goal_status(
                goal_pub,
                &task_id,
                &request_id,
                goal_epoch,
                enums::NavigationGoalState::PATH_ACTIVE,
                "path_active",
            );
        }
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
        Ok(path)
    }

    pub(super) fn install_grid_goal_path(
        &mut self,
        waypoints: Vec<[f64; 3]>,
        global_path_pub: Option<&lingtu_zenoh_bus::TypedPublisher<msg::Path>>,
        local_path_pub: Option<&lingtu_zenoh_bus::TypedPublisher<msg::Path>>,
    ) {
        let (radius, goal_yaw, align_yaw) = match self.active_goal.as_mut() {
            Some(goal) => {
                if goal.segment.is_some() {
                    if let Some(&last) = waypoints.last() {
                        goal.goal_xyz = last;
                    }
                }
                goal.set_reference_path(waypoints.clone());
                goal.spline_dirty = true;
                (
                    goal.acceptance_radius_m,
                    goal.segment.is_none().then_some(goal.goal_yaw),
                    goal.align_terminal_yaw,
                )
            }
            None => (self.cfg.goal_reached_m, None, false),
        };
        self.last_plan_accepted = true;
        self.mppi_local.on_new_path();
        self.proactive_replan.clear_pending();
        self.last_global_path_points = waypoints.len();
        self.last_global_path = waypoints.clone();
        // Never stamp an unverified mapless line into mapped floor support.
        self.scene.set_mapped_support_path(&[]);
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
        self.tracker.set_path_with_yaw(
            waypoints,
            radius,
            self.cfg.goal_height_tolerance_m,
            goal_yaw,
            align_yaw,
        );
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
        if req.kind == SEGMENT_CMD_CANCEL {
            let active_seg = self.active_goal.as_ref().and_then(|g| g.segment.as_ref());
            let (gen, live) = active_seg
                .map(|s| (s.generation, s.live))
                .unwrap_or((req.minimum_generation, true));
            if active_seg.is_some() {
                self.cancel_active_goal("cancelled", goal_pub, status_pub);
            }
            let _ = ack_pub.publish(&msg::ExplorationSegmentAck {
                header: now_header("map"),
                request_id: req.request_id.clone(),
                kind: req.kind,
                accepted: true,
                session_id: req.session_id.clone(),
                reset_epoch: req.reset_epoch,
                generation: gen,
                live,
                reason: "cancelled".to_owned(),
            });
            return;
        }
        if req.kind != SEGMENT_CMD_EXECUTE {
            let _ = ack_pub.publish(&msg::ExplorationSegmentAck {
                header: now_header("map"),
                request_id: req.request_id.clone(),
                kind: req.kind,
                accepted: false,
                session_id: req.session_id.clone(),
                reset_epoch: req.reset_epoch,
                generation: 0,
                live: false,
                reason: "unknown_segment_kind".to_owned(),
            });
            return;
        }

        let reject = |reason: &str, gen: u64, live: bool, stale: bool| {
            let _ = ack_pub.publish(&msg::ExplorationSegmentAck {
                header: now_header("map"),
                request_id: req.request_id.clone(),
                kind: req.kind,
                accepted: false,
                session_id: req.session_id.clone(),
                reset_epoch: req.reset_epoch,
                generation: gen,
                live,
                reason: reason.to_owned(),
            });
            if stale {
                let _ = status_pub.publish(&msg::ExplorationSegmentStatus {
                    header: now_header("map"),
                    request_id: req.request_id.clone(),
                    state: SEGMENT_STATE_STALE_BINDING,
                    session_id: req.session_id.clone(),
                    reset_epoch: req.reset_epoch,
                    generation: gen,
                    live,
                    reason: reason.to_owned(),
                });
            }
        };

        if self.estop {
            reject("estop_active", 0, false, false);
            return;
        }
        if self.geofence.corrupt_on_load() {
            reject("geofence_corrupt", 0, false, false);
            return;
        }
        if self.control_mode != enums::NavigationControlMode::AUTONOMY {
            reject("control_mode_not_autonomy", 0, false, false);
            return;
        }
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        let (gate_ready, gate_reason, _) = self.evaluate_gate(mono_s);
        if !gate_ready {
            reject(gate_reason, 0, false, false);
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
        if let Some(zone) = self.geofence.violated_zone(target_xyz[0], target_xyz[1]) {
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
        let snapped_start = ExecutionGrid::new(grid, self.cfg.segment_risk_resume)
            .ok()
            .and_then(|v| v.snap_free_near(pose_pos, 6));
        let eff_start = self.resolve_snapped_grid_start(pose_pos, pose_yaw, snapped_start);
        let Some((grid, _)) = self.exec_grid.as_ref() else {
            reject("execution_grid_missing", 0, false, false);
            return;
        };
        match self.plan_rolling_segment(grid, eff_start, target_xyz) {
            Ok(waypoints) => {
                let gen = grid.generation;
                let live = grid.live;
                let session_id = grid.session_id.clone();
                let reset_epoch = grid.reset_epoch;
                let goal_xyz = waypoints.last().copied().unwrap_or(target_xyz);
                let replacing_segment = self
                    .active_goal
                    .as_ref()
                    .is_some_and(|g| g.segment.is_some());
                self.cancel_pending_goal("preempted_by_segment", goal_pub);
                if let Some(prev) = self.active_goal.take() {
                    prev.cancel_flag.store(true, Ordering::SeqCst);
                    if prev.from_inspection {
                        self.inspection_goal_dispatched = false;
                    }
                    self.emit_goal_terminal(
                        &prev,
                        enums::NavigationGoalState::CANCELLED,
                        SEGMENT_STATE_CANCELLED,
                        "preempted_by_segment",
                        goal_pub,
                        status_pub,
                    );
                }
                self.cancel_active_inspection("preempted_by_segment", now_s);
                self.cancel_active_waypoint_mission("preempted_by_segment");
                self.lost_recovery.reset();
                self.pending_relocalize_request_id = None;
                self.clear_stair_profile_state();
                // Keep MPPI/smoother warm when rolling-replacing an active segment; reset FSM
                // and recovery gates so the new segment starts with clean counters.
                if replacing_segment {
                    self.nav_fsm.reset();
                    self.recovery.reset_history();
                    self.blockage_gate.reset();
                    self.proactive_replan.reset();
                } else {
                    self.reset_goal_executors();
                }
                self.goal_epoch_seq += 1;
                let goal_epoch = self.goal_epoch_seq;
                self.plan_job_seq += 1;
                let plan_job_id = self.plan_job_seq;
                let goal = ActiveGoal {
                    task_id: req.request_id.clone(),
                    request_id: req.request_id.clone(),
                    goal_epoch,
                    plan_job_id,
                    goal_xyz,
                    requested_goal_xyz: target_xyz,
                    goal_yaw: 0.0,
                    align_terminal_yaw: false,
                    acceptance_radius_m: self.cfg.goal_reached_m,
                    requested_acceptance_radius_m: self.cfg.goal_reached_m,
                    max_speed_mps: None,
                    paused: false,
                    planning: false,
                    replan_in_flight: false,
                    semantic_replan_in_flight: false,
                    spline_dirty: true,
                    from_inspection: false,
                    from_waypoints: false,
                    chunk_steps: Vec::new(),
                    via_milestones: Vec::new(),
                    via_cursor_idx: 0,
                    execution_map: Some((session_id.clone(), reset_epoch)),
                    segment: Some(SegmentMeta {
                        request_id: req.request_id.clone(),
                        session_id: session_id.clone(),
                        reset_epoch,
                        generation: gen,
                        live,
                    }),
                    reference_path_flat: flatten_path_xyz(&waypoints),
                    reference_path: waypoints.clone(),
                    cancel_flag: Arc::new(AtomicBool::new(false)),
                };
                let fsm_goal = self.fsm_goal_for(&goal);
                let _ = self.nav_fsm.observe_goal(&fsm_goal, mono_s);
                self.active_goal = Some(goal);
                self.install_grid_goal_path(waypoints, Some(global_path_pub), Some(local_path_pub));
                self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
                self.planning_state = enums::NavigationPlanningState::READY;
                self.execution_state = enums::NavigationExecutionState::FOLLOWING;
                self.recovery_state = enums::NavigationRecoveryState::IDLE;
                self.failure_code.clear();
                let _ = ack_pub.publish(&msg::ExplorationSegmentAck {
                    header: now_header("map"),
                    request_id: req.request_id.clone(),
                    kind: req.kind,
                    accepted: true,
                    session_id: session_id.clone(),
                    reset_epoch,
                    generation: gen,
                    live,
                    reason: "accepted".to_owned(),
                });
                let _ = status_pub.publish(&msg::ExplorationSegmentStatus {
                    header: now_header("map"),
                    request_id: req.request_id.clone(),
                    state: SEGMENT_STATE_ACCEPTED,
                    session_id: session_id.clone(),
                    reset_epoch,
                    generation: gen,
                    live,
                    reason: "accepted".to_owned(),
                });
                let _ = status_pub.publish(&msg::ExplorationSegmentStatus {
                    header: now_header("map"),
                    request_id: req.request_id.clone(),
                    state: SEGMENT_STATE_EXECUTING,
                    session_id,
                    reset_epoch,
                    generation: gen,
                    live,
                    reason: "executing".to_owned(),
                });
            }
            Err(reason) => {
                let gen = grid.generation;
                let live = grid.live;
                let _ = ack_pub.publish(&msg::ExplorationSegmentAck {
                    header: now_header("map"),
                    request_id: req.request_id.clone(),
                    kind: req.kind,
                    accepted: false,
                    session_id: req.session_id.clone(),
                    reset_epoch: req.reset_epoch,
                    generation: gen,
                    live,
                    reason: reason.clone(),
                });
                let _ = status_pub.publish(&msg::ExplorationSegmentStatus {
                    header: now_header("map"),
                    request_id: req.request_id.clone(),
                    state: SEGMENT_STATE_FAILED,
                    session_id: req.session_id.clone(),
                    reset_epoch: req.reset_epoch,
                    generation: gen,
                    live,
                    reason,
                });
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
                    let msg_out = match result {
                        Ok(o) => msg::MultiPlanResult {
                            header: now_header(&self.map_frame),
                            request_id,
                            feasible: o.feasible,
                            start_valid: o.start_valid,
                            reason: o.reason,
                            elapsed_ms: o.elapsed_ms,
                            total_distance_m: o.total_distance_m,
                            planner: "octoplanner3d_rs".to_owned(),
                            start: msg::Point {
                                x: start[0],
                                y: start[1],
                                z: start[2],
                            },
                            ordered_indices: o.ordered_indices,
                            legs: o.legs,
                            path: o
                                .path
                                .into_iter()
                                .map(|p| msg::Point {
                                    x: p[0],
                                    y: p[1],
                                    z: p[2],
                                })
                                .collect(),
                        },
                        Err(e) => msg::MultiPlanResult {
                            header: now_header(&self.map_frame),
                            request_id,
                            feasible: false,
                            start_valid: false,
                            reason: e,
                            elapsed_ms: 0.0,
                            total_distance_m: 0.0,
                            planner: "octoplanner3d_rs".to_owned(),
                            start: msg::Point {
                                x: start[0],
                                y: start[1],
                                z: start[2],
                            },
                            ordered_indices: Vec::new(),
                            legs: Vec::new(),
                            path: Vec::new(),
                        },
                    };
                    let _ = multi_plan_res_pub.publish(&msg_out);
                }
                PlanWorkerReply::QueryPlanned {
                    request_id,
                    start,
                    goal,
                    result,
                } => {
                    let msg_out = match result {
                        Ok(pr) => {
                            let ok = pr.ok && pr.reached_goal && !pr.path.is_empty();
                            let reason = if ok {
                                "ok".to_owned()
                            } else if !pr.failure_reason.is_empty() {
                                pr.failure_reason
                            } else if pr.ok && !pr.reached_goal {
                                "goal_unreachable".to_owned()
                            } else {
                                "empty_path".to_owned()
                            };
                            let start_valid = pr.meta.endpoint_failure
                                != lingtu_mls_core::planner::LT_MLS_ENDPOINT_FAIL_START_SNAP
                                && pr.meta.start_raw_outside_bounds == 0;
                            msg::PlanResult {
                                header: now_header(&self.map_frame),
                                request_id,
                                feasible: ok,
                                start_valid,
                                reason,
                                elapsed_ms: pr.elapsed_ms,
                                planner: "octoplanner3d_rs".to_owned(),
                                start: msg::Point {
                                    x: start[0],
                                    y: start[1],
                                    z: start[2],
                                },
                                goal: msg::Point {
                                    x: goal[0],
                                    y: goal[1],
                                    z: goal[2],
                                },
                                path: if ok {
                                    pr.path
                                        .iter()
                                        .map(|p| msg::Point {
                                            x: p.point.x,
                                            y: p.point.y,
                                            z: p.point.z,
                                        })
                                        .collect()
                                } else {
                                    Vec::new()
                                },
                            }
                        }
                        Err(e) => msg::PlanResult {
                            header: now_header(&self.map_frame),
                            request_id,
                            feasible: false,
                            start_valid: false,
                            reason: e,
                            elapsed_ms: 0.0,
                            planner: "octoplanner3d_rs".to_owned(),
                            start: msg::Point {
                                x: start[0],
                                y: start[1],
                                z: start[2],
                            },
                            goal: msg::Point {
                                x: goal[0],
                                y: goal[1],
                                z: goal[2],
                            },
                            path: Vec::new(),
                        },
                    };
                    let _ = plan_result_pub.publish(&msg_out);
                }
                PlanWorkerReply::GoalPlanned {
                    goal_epoch: plan_job_id,
                    task_id,
                    request_id,
                    result,
                } => {
                    // Check background `continue_motion` replacement goal first.
                    if self
                        .pending_goal
                        .as_ref()
                        .is_some_and(|p| p.plan_job_id == plan_job_id)
                    {
                        let mut pending = self.pending_goal.take().unwrap();
                        let goal_epoch = pending.goal_epoch;
                        match result {
                            Ok(pr) if pr.ok && pr.reached_goal && !pr.path.is_empty() => {
                                self.counters.plans_succeeded += 1;
                                let pts: Vec<[f64; 3]> = pr
                                    .path
                                    .iter()
                                    .map(|p| [p.point.x, p.point.y, p.point.z])
                                    .collect();
                                if let Some(&last) = pts.last() {
                                    let snap_xy = (last[0] - pending.requested_goal_xyz[0])
                                        .hypot(last[1] - pending.requested_goal_xyz[1]);
                                    let floor_rad =
                                        0.05_f64.min(pending.requested_acceptance_radius_m);
                                    pending.acceptance_radius_m =
                                        (pending.requested_acceptance_radius_m - snap_xy)
                                            .max(floor_rad);
                                    pending.goal_xyz = last;
                                }
                                if let Some(prev) = self.active_goal.take() {
                                    prev.cancel_flag.store(true, Ordering::SeqCst);
                                    self.emit_goal_terminal(
                                        &prev,
                                        enums::NavigationGoalState::CANCELLED,
                                        SEGMENT_STATE_CANCELLED,
                                        "superseded_by_new_goal",
                                        goal_pub,
                                        seg_status_pub,
                                    );
                                }
                                self.last_plan_accepted = true;
                                self.mppi_local.on_new_path();
                                self.recovery.reset_history();
                                self.blockage_gate.reset();
                                self.proactive_replan.reset();
                                self.last_global_path_points = pts.len();
                                self.last_global_path = pts.clone();
                                self.scene.set_mapped_support_path(&self.last_global_path);
                                let _ = path_pub.publish(&build_path_msg(&pts, &self.map_frame));
                                self.last_global_path_published = true;
                                self.tracker.set_path_with_yaw(
                                    pts.clone(),
                                    pending.acceptance_radius_m,
                                    self.cfg.goal_height_tolerance_m,
                                    Some(pending.goal_yaw),
                                    pending.align_terminal_yaw,
                                );
                                pending.planning = false;
                                pending.spline_dirty = true;
                                pending.set_reference_path(pts);
                                // Reset FSM before installing the replacement goal so same-task_id
                                // preemption during replan/backoff cannot latch CANCELLED on the new epoch.
                                self.nav_fsm.reset();
                                let fsm_goal = self.fsm_goal_for(&pending);
                                let _ = self.nav_fsm.observe_goal(&fsm_goal, mono_s);
                                self.active_goal = Some(pending);
                                self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
                                self.planning_state = enums::NavigationPlanningState::READY;
                                self.execution_state = enums::NavigationExecutionState::FOLLOWING;
                                self.recovery_state = enums::NavigationRecoveryState::IDLE;
                                self.failure_code.clear();
                                self.emit_goal_status(
                                    goal_pub,
                                    &task_id,
                                    &request_id,
                                    goal_epoch,
                                    enums::NavigationGoalState::PATH_ACTIVE,
                                    "path_active",
                                );
                            }
                            Ok(pr) => {
                                self.counters.plans_failed += 1;
                                let reason = if !pr.failure_reason.is_empty() {
                                    pr.failure_reason
                                } else if pr.ok && !pr.reached_goal {
                                    "goal_unreachable".to_owned()
                                } else {
                                    "plan_failed".to_owned()
                                };
                                self.emit_goal_status(
                                    goal_pub,
                                    &task_id,
                                    &request_id,
                                    goal_epoch,
                                    enums::NavigationGoalState::FAILED,
                                    &reason,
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
                            }
                        }
                        continue;
                    }

                    let matches = self
                        .active_goal
                        .as_ref()
                        .is_some_and(|g| g.plan_job_id == plan_job_id);
                    if !matches {
                        continue;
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
                    match result {
                        Ok(pr) if pr.ok && pr.reached_goal && !pr.path.is_empty() => {
                            self.counters.plans_succeeded += 1;
                            let pts: Vec<[f64; 3]> = pr
                                .path
                                .iter()
                                .map(|p| [p.point.x, p.point.y, p.point.z])
                                .collect();
                            let (radius, goal_yaw, align_yaw, fsm_goal) = {
                                let g = self.active_goal.as_mut().unwrap();
                                g.planning = false;
                                g.replan_in_flight = false;
                                g.semantic_replan_in_flight = false;
                                g.spline_dirty = true;
                                if let Some(&last) = pts.last() {
                                    let snap_xy = (last[0] - g.requested_goal_xyz[0])
                                        .hypot(last[1] - g.requested_goal_xyz[1]);
                                    let floor_rad = 0.05_f64.min(g.requested_acceptance_radius_m);
                                    g.acceptance_radius_m =
                                        (g.requested_acceptance_radius_m - snap_xy).max(floor_rad);
                                    g.goal_xyz = last;
                                }
                                g.set_reference_path(pts.clone());
                                (
                                    g.acceptance_radius_m,
                                    g.goal_yaw,
                                    g.align_terminal_yaw,
                                    FsmGoal {
                                        task_id: g.task_id.clone(),
                                        request_id: g.task_id.clone(),
                                        active_goal_epoch: g.goal_epoch,
                                        map_identity: self.fsm_map_identity(),
                                    },
                                )
                            };
                            self.last_plan_accepted = true;
                            self.mppi_local.on_new_path();
                            self.proactive_replan.clear_pending();
                            self.last_global_path_points = pts.len();
                            self.last_global_path = pts.clone();
                            self.scene.set_mapped_support_path(&self.last_global_path);
                            let _ = path_pub.publish(&build_path_msg(&pts, &self.map_frame));
                            self.last_global_path_published = true;
                            self.tracker.set_path_with_yaw(
                                pts,
                                radius,
                                self.cfg.goal_height_tolerance_m,
                                Some(goal_yaw),
                                align_yaw,
                            );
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
                                self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
                                self.planning_state = enums::NavigationPlanningState::READY;
                                self.execution_state = enums::NavigationExecutionState::FOLLOWING;
                                self.recovery_state = enums::NavigationRecoveryState::IDLE;
                                self.failure_code.clear();
                                self.emit_goal_status(
                                    goal_pub,
                                    &task_id,
                                    &request_id,
                                    goal_epoch,
                                    enums::NavigationGoalState::PATH_ACTIVE,
                                    if was_replan || was_semantic_replan {
                                        "path_replanned"
                                    } else {
                                        "path_active"
                                    },
                                );
                            }
                        }
                        Ok(pr) => {
                            let reason = if !pr.failure_reason.is_empty() {
                                pr.failure_reason
                            } else if pr.ok && !pr.reached_goal {
                                "goal_unreachable".to_owned()
                            } else {
                                "plan_failed".to_owned()
                            };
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
                                let on_stair = self
                                    .pose
                                    .zip(self.active_goal.as_ref())
                                    .is_some_and(|((pos, _), g)| {
                                        ref_route_on_stair(pos, &g.reference_path_flat)
                                    });
                                let fsm_goal = {
                                    let g = self.active_goal.as_mut().unwrap();
                                    g.replan_in_flight = false;
                                    g.semantic_replan_in_flight = false;
                                    FsmGoal {
                                        task_id: g.task_id.clone(),
                                        request_id: g.task_id.clone(),
                                        active_goal_epoch: g.goal_epoch,
                                        map_identity: self.fsm_map_identity(),
                                    }
                                };
                                let dec = self.nav_fsm.on_plan_done_with_recovery(
                                    &fsm_goal,
                                    mono_s,
                                    false,
                                    !on_stair,
                                );
                                if let Some((pos, yaw)) = self.pose {
                                    if dec.action == LT_NAV_ACTION_IGNORE {
                                        // Un-tracked replan (e.g. post-takeover nudge) failed:
                                        // escalate cleanly through FSM instead of stranding in PLANNING.
                                        self.planning_state =
                                            enums::NavigationPlanningState::FAILED;
                                        let fallback_dec = self.nav_fsm.on_trigger(
                                            &fsm_goal,
                                            LT_TRIGGER_UNLOCATED_BLOCKED,
                                            Some(pos),
                                            mono_s,
                                            true,
                                            &reason,
                                        );
                                        self.apply_fsm_decision(
                                            &fallback_dec,
                                            pos,
                                            yaw,
                                            mono_s,
                                            goal_pub,
                                            local_path_pub,
                                            seg_status_pub,
                                        );
                                    } else {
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
                                self.fail_active_goal(
                                    &reason,
                                    SEGMENT_STATE_FAILED,
                                    goal_pub,
                                    seg_status_pub,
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
                                let on_stair = self
                                    .pose
                                    .zip(self.active_goal.as_ref())
                                    .is_some_and(|((pos, _), g)| {
                                        ref_route_on_stair(pos, &g.reference_path_flat)
                                    });
                                let fsm_goal = {
                                    let g = self.active_goal.as_mut().unwrap();
                                    g.replan_in_flight = false;
                                    g.semantic_replan_in_flight = false;
                                    FsmGoal {
                                        task_id: g.task_id.clone(),
                                        request_id: g.task_id.clone(),
                                        active_goal_epoch: g.goal_epoch,
                                        map_identity: self.fsm_map_identity(),
                                    }
                                };
                                let dec = self.nav_fsm.on_plan_done_with_recovery(
                                    &fsm_goal,
                                    mono_s,
                                    false,
                                    !on_stair,
                                );
                                if let Some((pos, yaw)) = self.pose {
                                    if dec.action == LT_NAV_ACTION_IGNORE {
                                        self.planning_state =
                                            enums::NavigationPlanningState::FAILED;
                                        let fallback_dec = self.nav_fsm.on_trigger(
                                            &fsm_goal,
                                            LT_TRIGGER_UNLOCATED_BLOCKED,
                                            Some(pos),
                                            mono_s,
                                            true,
                                            &reason,
                                        );
                                        self.apply_fsm_decision(
                                            &fallback_dec,
                                            pos,
                                            yaw,
                                            mono_s,
                                            goal_pub,
                                            local_path_pub,
                                            seg_status_pub,
                                        );
                                    } else {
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
                                self.fail_active_goal(
                                    &reason,
                                    SEGMENT_STATE_FAILED,
                                    goal_pub,
                                    seg_status_pub,
                                );
                            }
                        }
                    }
                }
            }
        }
    }

}
