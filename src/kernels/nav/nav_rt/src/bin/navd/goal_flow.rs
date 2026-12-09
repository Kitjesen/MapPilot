//! Goal startup, local 3D detour / global replan submission, rolling segment
//! handling, and asynchronous planner reply draining for `NavdRuntime`.

use super::*;

impl NavdRuntime {
    pub(super) fn try_local_3d_detour(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
    ) -> bool {
        if mono_s - self.last_detour_attempt_s < 0.45 {
            return false;
        }
        let Some(goal) = self.active_goal.as_ref() else {
            return false;
        };
        self.last_detour_attempt_s = mono_s;
        let goal_xyz = goal.goal_xyz;
        let goal_yaw = goal.goal_yaw;
        let align_yaw = goal.align_terminal_yaw;
        let radius = goal.acceptance_radius_m;
        let ref_path = goal.reference_path.clone();

        // Pick a rejoin point 1.5..4.5 m ahead along the reference route (or the final goal).
        let (rejoin_idx, target) = if ref_path.len() >= 2 {
            let mut closest_idx = 0usize;
            let mut best_d = f64::INFINITY;
            for (idx, p) in ref_path.iter().enumerate() {
                let dx = p[0] - pos[0];
                let dy = p[1] - pos[1];
                let dz = 4.0 * (p[2] - pos[2]);
                let d = dx * dx + dy * dy + dz * dz;
                if d < best_d {
                    best_d = d;
                    closest_idx = idx;
                }
            }
            let mut chosen_idx = ref_path.len() - 1;
            let mut chosen_pt = *ref_path.last().unwrap();
            let mut accum = 0.0;
            let mut prev = ref_path[closest_idx];
            for (idx, &p) in ref_path.iter().enumerate().skip(closest_idx + 1) {
                let seg = (p[0] - prev[0]).hypot(p[1] - prev[1]);
                if accum + seg >= 4.5 {
                    let frac = if seg > 1e-9 {
                        ((4.5 - accum) / seg).clamp(0.0, 1.0)
                    } else {
                        1.0
                    };
                    chosen_idx = idx - 1;
                    chosen_pt = [
                        prev[0] + frac * (p[0] - prev[0]),
                        prev[1] + frac * (p[1] - prev[1]),
                        prev[2] + frac * (p[2] - prev[2]),
                    ];
                    break;
                }
                accum += seg;
                prev = p;
                if accum >= 1.5 {
                    let free = self.scene.with_grid_view(
                        pos,
                        yaw,
                        &self.geofence,
                        false,
                        |v| v.is_none_or(|g| g.pose_clear(p, yaw)),
                    );
                    if free {
                        chosen_idx = idx;
                        chosen_pt = p;
                        break;
                    }
                }
            }
            (Some(chosen_idx), chosen_pt)
        } else {
            (None, goal_xyz)
        };

        let Some(mut detour) = self.scene.plan_local_detour(pos, yaw, target, &self.geofence) else {
            return false;
        };
        if let Some(idx) = rejoin_idx {
            if idx + 1 < ref_path.len() {
                detour.extend_from_slice(&ref_path[idx + 1..]);
            }
        }
        self.last_local_path_points = detour.len();
        self.last_local_path = detour.clone();
        self.last_local_reason = "local_3d_detour".to_owned();
        let _ = local_path_pub.publish(&build_path_msg(&detour, &self.map_frame));
        self.last_local_path_pub_s = mono_s;
        self.tracker.set_path_with_yaw(
            detour,
            radius,
            self.cfg.goal_height_tolerance_m,
            Some(goal_yaw),
            align_yaw,
        );
        self.counters.local_detours += 1;
        self.execution_state = enums::NavigationExecutionState::FOLLOWING;
        true
    }

    pub(super) fn submit_goal_replan(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
    ) {
        let Some(g_info) = self.active_goal.as_ref().map(|g| {
            (
                g.task_id.clone(),
                g.request_id.clone(),
                g.goal_xyz,
                g.goal_yaw,
                g.align_terminal_yaw,
                g.acceptance_radius_m,
            )
        }) else {
            return;
        };
        let (task_id, request_id, goal_xyz, goal_yaw, align_yaw, radius) = g_info;
        self.counters.replans += 1;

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
                options: self.cfg.octo_options,
                no_go: self.geofence.mls_no_go_regions(),
                temporary_overlay: overlay,
                live_obstacles: self.live_obstacle_columns_for_plan(),
                cancel: Arc::clone(&cancel_flag),
            };
            if self.planner.submit(job).is_ok() {
                if let Some(g) = self.active_goal.as_mut() {
                    g.cancel_flag.store(true, Ordering::SeqCst);
                    g.plan_job_id = plan_job_id;
                    g.replan_in_flight = true;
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
                self.apply_fsm_decision(&dec, pos, yaw, mono_s, goal_pub, local_path_pub);
            }
        } else if self.has_configured_static_map() {
            self.counters.plans_failed += 1;
            self.fail_active_goal("static_map_missing", goal_pub);
        } else {
            let replanned = self.scene.plan_local_detour(pos, yaw, goal_xyz, &self.geofence);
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
                    g.set_reference_path(pts.clone());
                    g.spline_dirty = true;
                }
                self.mppi_local.on_new_path();
                self.proactive_replan.clear_pending();
                self.tracker.set_path_with_yaw(
                    pts,
                    radius,
                    self.cfg.goal_height_tolerance_m,
                    Some(goal_yaw),
                    align_yaw,
                );
                let _ = self.nav_fsm.on_plan_done(&fsm_goal, mono_s, true);
                self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
                self.planning_state = enums::NavigationPlanningState::READY;
                self.execution_state = enums::NavigationExecutionState::FOLLOWING;
            } else {
                let dec = self.nav_fsm.on_plan_done(&fsm_goal, mono_s, false);
                self.apply_fsm_decision(&dec, pos, yaw, mono_s, goal_pub, local_path_pub);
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
        let Some((start_pos, start_yaw)) = self.pose else {
            return Err("odometry_unavailable".to_owned());
        };
        if let Some(zone) = self.geofence.violated_zone(goal_xyz[0], goal_xyz[1]) {
            return Err(format!("goal_in_geofence:{zone}"));
        }
        if !from_inspection && self.inspection_exec.active() {
            self.cancel_active_inspection("superseded_by_new_goal", now_s);
        }

        let radius = if acceptance_radius_m.is_finite() && acceptance_radius_m > 0.01 {
            acceptance_radius_m
        } else {
            self.cfg.goal_reached_m
        };
        let start_to_goal_xy = (goal_xyz[0] - start_pos[0]).hypot(goal_xyz[1] - start_pos[1]);
        let keep_running = continue_motion
            && self.active_goal.as_ref().is_some_and(|g| !g.paused)
            && !self.nav_fsm.recovering()
            && self.tracker.has_path();

        if self.has_valid_static_map() {
            self.cancel_active_segment("preempted_by_goal", SEGMENT_STATE_CANCELLED, seg_status_pub);
            if keep_running {
                self.cancel_pending_goal("superseded_by_new_goal", goal_pub);
            } else {
                self.cancel_pending_goal("superseded_by_new_goal", goal_pub);
                if let Some(prev) = self.active_goal.take() {
                    prev.cancel_flag.store(true, Ordering::SeqCst);
                    self.emit_goal_status(
                        goal_pub,
                        &prev.task_id,
                        &prev.request_id,
                        prev.goal_epoch,
                        enums::NavigationGoalState::CANCELLED,
                        "superseded_by_new_goal",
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
                options: self.cfg.octo_options,
                no_go: self.geofence.mls_no_go_regions(),
                temporary_overlay: TemporaryOverlay::default(),
                live_obstacles: self.live_obstacle_columns_for_plan(),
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
                goal_yaw,
                align_terminal_yaw,
                acceptance_radius_m: radius,
                paused: false,
                planning: true,
                replan_in_flight: false,
                spline_dirty: true,
                from_inspection,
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
            let live_grid_path = self
                .exec_grid
                .as_ref()
                .filter(|(_, t)| mono_s - *t <= self.cfg.segment_map_max_age_s.max(5.0))
                .and_then(|(grid, _)| {
                    plan_execution_segment(
                        grid,
                        start_pos,
                        [goal_xyz[0], goal_xyz[1]],
                        self.cfg.segment_risk_stop,
                        45.0,
                    )
                    .ok()
                });
            let waypoints = if let Some(grid_pts) = live_grid_path {
                grid_pts
            } else {
                let straight = sample_straight_line(start_pos, goal_xyz, 0.35);
                if start_to_goal_xy > radius
                    && self.scene.path_segment_blocked(
                        start_pos,
                        start_yaw,
                        &straight,
                        0,
                        start_to_goal_xy.min(4.5),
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
                    let Some(mut detour) =
                        self.scene
                            .plan_local_detour(start_pos, start_yaw, detour_target, &self.geofence)
                    else {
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
                    detour
                } else {
                    straight
                }
            };
            self.cancel_active_segment("preempted_by_goal", SEGMENT_STATE_CANCELLED, seg_status_pub);
            self.cancel_pending_goal("superseded_by_new_goal", goal_pub);
            if let Some(prev) = self.active_goal.take() {
                prev.cancel_flag.store(true, Ordering::SeqCst);
                self.emit_goal_status(
                    goal_pub,
                    &prev.task_id,
                    &prev.request_id,
                    prev.goal_epoch,
                    enums::NavigationGoalState::CANCELLED,
                    "superseded_by_new_goal",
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
            self.proactive_replan.clear_pending();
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
                goal_yaw,
                align_terminal_yaw,
                acceptance_radius_m: radius,
                paused: false,
                planning: false,
                replan_in_flight: false,
                spline_dirty: true,
                from_inspection,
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


    pub(super) fn handle_segment_request(
        &mut self,
        req: &msg::ExplorationSegmentRequest,
        now_s: f64,
        ack_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentAck>,
        status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
    ) {
        self.counters.segment_rx += 1;
        if req.kind == SEGMENT_CMD_CANCEL {
            let (gen, live) = self
                .active_segment
                .as_ref()
                .map(|s| (s.generation, s.live))
                .unwrap_or((req.minimum_generation, true));
            self.cancel_active_segment("cancelled", SEGMENT_STATE_CANCELLED, status_pub);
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
        let Some((pose_pos, _)) = self.pose else {
            reject("odometry_unavailable", 0, false, false);
            return;
        };
        let Some((grid, grid_at)) = self.exec_grid.as_ref() else {
            reject("execution_grid_missing", 0, false, false);
            return;
        };
        if mono_s - *grid_at > self.cfg.segment_map_max_age_s {
            reject("execution_grid_stale", grid.generation, grid.live, true);
            return;
        }
        if (!req.session_id.is_empty() && grid.session_id != req.session_id)
            || grid.reset_epoch != req.reset_epoch
            || grid.generation < req.minimum_generation
        {
            reject("binding_mismatch", grid.generation, grid.live, true);
            return;
        }

        let target_xy = [req.target.position.x, req.target.position.y];
        match plan_execution_segment(
            grid,
            pose_pos,
            target_xy,
            self.cfg.segment_risk_stop,
            self.cfg.segment_max_distance_m,
        ) {
            Ok(waypoints) => {
                let gen = grid.generation;
                let live = grid.live;
                let session_id = grid.session_id.clone();
                let reset_epoch = grid.reset_epoch;
                self.cancel_active_goal("preempted_by_segment", goal_pub);
                self.cancel_active_inspection("preempted_by_segment", now_s);
                self.last_plan_accepted = true;
                self.mppi_local.on_new_path();
                self.proactive_replan.clear_pending();
                self.last_global_path_points = waypoints.len();
            self.last_global_path = waypoints.clone();
            // Never stamp an unverified mapless line into mapped floor support.
            self.scene.set_mapped_support_path(&[]);
            self.last_local_path_points = self.last_local_path_points.max(waypoints.len());
            if self.last_local_path.is_empty() {
                self.last_local_path = waypoints.clone();
            }
            let _ = path_pub.publish(&build_path_msg(&waypoints, &self.map_frame));
                self.tracker.set_path(
                    waypoints,
                    self.cfg.goal_reached_m,
                    self.cfg.goal_height_tolerance_m,
                );
                self.active_segment = Some(ActiveSegment {
                    request_id: req.request_id.clone(),
                    session_id: session_id.clone(),
                    reset_epoch,
                    generation: gen,
                    live,
                });
                self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
                self.planning_state = enums::NavigationPlanningState::READY;
                self.execution_state = enums::NavigationExecutionState::FOLLOWING;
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
        plan_result_pub: &lingtu_zenoh_bus::TypedPublisher<msg::PlanResult>,
    ) {
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        while let Some(reply) = self.planner.try_recv() {
            match reply {
                PlanWorkerReply::Prewarmed { .. } => {}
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
                            msg::PlanResult {
                                header: now_header(&self.map_frame),
                                request_id,
                                feasible: ok,
                                start_valid: pr.ok,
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
                                    pending.goal_xyz = last;
                                }
                                if let Some(prev) = self.active_goal.take() {
                                    prev.cancel_flag.store(true, Ordering::SeqCst);
                                    self.emit_goal_status(
                                        goal_pub,
                                        &prev.task_id,
                                        &prev.request_id,
                                        prev.goal_epoch,
                                        enums::NavigationGoalState::CANCELLED,
                                        "superseded_by_new_goal",
                                    );
                                }
                                self.last_plan_accepted = true;
                                self.mppi_local.on_new_path();
                                self.proactive_replan.clear_pending();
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
                    let (goal_epoch, was_replan, was_paused) = {
                        let g = self.active_goal.as_ref().unwrap();
                        (g.goal_epoch, g.replan_in_flight, g.paused)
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
                                g.spline_dirty = true;
                                if let Some(&last) = pts.last() {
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
                                } else {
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
                                    if was_replan {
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
                                        );
                                    } else {
                                        self.apply_fsm_decision(
                                            &dec,
                                            pos,
                                            yaw,
                                            mono_s,
                                            goal_pub,
                                            local_path_pub,
                                        );
                                    }
                                } else {
                                    self.counters.plans_failed += 1;
                                    self.fail_active_goal(&reason, goal_pub);
                                }
                            } else {
                                self.counters.plans_failed += 1;
                                self.fail_active_goal(&reason, goal_pub);
                            }
                        }
                        Err(reason) => {
                            if was_replan && was_paused {
                                if let Some(g) = self.active_goal.as_mut() {
                                    g.replan_in_flight = false;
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
                                        );
                                    } else {
                                        self.apply_fsm_decision(
                                            &dec,
                                            pos,
                                            yaw,
                                            mono_s,
                                            goal_pub,
                                            local_path_pub,
                                        );
                                    }
                                } else {
                                    self.counters.plans_failed += 1;
                                    self.fail_active_goal(&reason, goal_pub);
                                }
                            } else {
                                self.counters.plans_failed += 1;
                                self.fail_active_goal(&reason, goal_pub);
                            }
                        }
                    }
                }
            }
        }
    }

}
