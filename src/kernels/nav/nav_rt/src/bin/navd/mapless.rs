//! TF/localization ingest, plan preview RPC handling, and 3D mapless goal validation.

use super::*;

pub(super) fn prune_inflight_map(inflight: &mut HashMap<String, f64>, mono_s: f64, ttl_s: f64) {
    inflight.retain(|_, ts| mono_s - *ts <= ttl_s);
}

pub(super) fn track_inflight_request(
    inflight: &mut HashMap<String, f64>,
    request_id: String,
    mono_s: f64,
    cap: usize,
) {
    if inflight.len() >= cap {
        if let Some(oldest) = inflight
            .iter()
            .min_by(|a, b| a.1.total_cmp(b.1))
            .map(|(k, _)| k.clone())
        {
            inflight.remove(&oldest);
        }
    }
    inflight.insert(request_id, mono_s);
}

impl NavdRuntime {
    pub(super) fn resolve_map_odom_tf(&self, stamp_s: f64) -> Option<RigidTransform> {
        if stamp_s.is_finite() && stamp_s > 0.0 {
            self.map_odom_buf
                .sample(stamp_s, 0.50)
                .map(|(t, _)| t)
                .or(self.map_odom_tf)
        } else {
            self.map_odom_tf
        }
    }

    pub(super) fn apply_map_odom_tf(
        &mut self,
        next_tf: RigidTransform,
        mono_s: f64,
        global_path_pub: Option<&lingtu_zenoh_bus::TypedPublisher<msg::Path>>,
    ) -> bool {
        const TELEPORT_TRANS_M: f64 = 2.0;
        const TELEPORT_ROT_RAD: f64 = 0.50;
        const ALIGN_FLUSH_TRANS_M: f64 = 0.25;
        const ALIGN_FLUSH_ROT_RAD: f64 = 0.08;

        let mut jump_detected = false;
        if let Some(prev_tf) = self.map_odom_tf {
            if is_tf_jump_thresh(
                &prev_tf,
                &next_tf,
                self.last_odom_body.as_ref(),
                TELEPORT_TRANS_M,
                TELEPORT_ROT_RAD,
            ) {
                if self.active_goal.is_some() {
                    self.replan_after_jump = true;
                }
                self.smoother.reset();
                self.reset_spatial_state(false, global_path_pub);
                self.last_tf_jump_mono_s = mono_s;
                jump_detected = true;
            } else if is_tf_jump_thresh(
                &prev_tf,
                &next_tf,
                self.last_odom_body.as_ref(),
                ALIGN_FLUSH_TRANS_M,
                ALIGN_FLUSH_ROT_RAD,
            ) {
                // Non-teleport TF jump (>= 0.25 m or >= 0.08 rad): flush TF/pose history and
                // stale local map / motion / glass state so buffers never LERP/SLERP across
                // the jump, while keeping pose alive and arming async background replan.
                self.map_odom_buf.clear();
                self.pose_buf.clear();
                self.pending_cloud = None;
                self.scene.clear();
                self.local_esdf.invalidate();
                let next_body = if let Some(ob) = self.last_odom_body {
                    Some(next_tf.compose(&ob))
                } else {
                    self.pose_tf
                        .map(|old| next_tf.compose(&prev_tf.inverse()).compose(&old))
                };
                if let Some(mut body) = next_body {
                    let tf_stamp = if next_tf.stamp_s.is_finite() && next_tf.stamp_s > 0.0 {
                        next_tf.stamp_s
                    } else {
                        0.0
                    };
                    let body_stamp = if body.stamp_s.is_finite() && body.stamp_s > 0.0 {
                        body.stamp_s
                    } else {
                        0.0
                    };
                    let stamp = tf_stamp.max(body_stamp);
                    if stamp > 0.0 {
                        body.stamp_s = stamp;
                        self.pose_buf.push(stamp, body);
                    }
                    let pos = [body.tx, body.ty, body.tz];
                    self.pose = Some((pos, body.to_pose6d().yaw));
                    self.pose_tf = Some(body);
                    self.scene.ensure_initialized(pos);
                } else if let Some((pos, _)) = self.pose {
                    self.scene.ensure_initialized(pos);
                }
                if self.active_goal.is_some() {
                    self.soft_replan_after_align = true;
                }
                self.last_tf_jump_mono_s = mono_s;
            }
        }
        self.map_odom_tf = Some(next_tf);
        self.last_map_odom_at_s = mono_s;
        if next_tf.stamp_s.is_finite() && next_tf.stamp_s > 0.0 {
            self.map_odom_buf.push(next_tf.stamp_s, next_tf);
        }
        jump_detected
    }

    pub(super) fn apply_loc_health_json(&mut self, raw: &str, mono_s: f64) -> bool {
        if !self.loc_gate.on_health_json(raw, mono_s) {
            return false;
        }
        // Never wipe map_odom_tf or live 3D spatial state just because jump_seq/source_epoch
        // bumped (often arriving before /tf in the same 20 ms tick). TF discontinuities
        // (>= 0.25 m / >= 0.08 rad and >= 2.0 m teleports) are flushed in apply_map_odom_tf;
        // here we simply arm a non-blocking background replan.
        if self.active_goal.is_some() && !self.replan_after_jump {
            self.soft_replan_after_align = true;
        }
        self.last_tf_jump_mono_s = mono_s;
        true
    }

    pub(super) fn handle_plan_request(
        &mut self,
        req: msg::PlanRequest,
        mono_s: f64,
        plan_result_pub: &lingtu_zenoh_bus::TypedPublisher<msg::PlanResult>,
    ) {
        if !req.request_id.is_empty() {
            if let Some(cached) = self.plan_query_cache.get(&req.request_id, mono_s).cloned() {
                let _ = plan_result_pub.publish(&cached);
                return;
            }
            prune_inflight_map(&mut self.plan_query_inflight, mono_s, 30.0);
            if self.plan_query_inflight.contains_key(&req.request_id) {
                return;
            }
        }
        let Some((start_pos, start_yaw)) = self.pose else {
            let _ = plan_result_pub.publish(&msg::PlanResult {
                header: now_header(&self.map_frame),
                request_id: req.request_id,
                feasible: false,
                start_valid: false,
                reason: "odometry_unavailable".to_owned(),
                elapsed_ms: 0.0,
                planner: "octoplanner3d_rs".to_owned(),
                start: msg::Point::default(),
                goal: req.goal,
                path: Vec::new(),
            });
            return;
        };
        if self.geofence.map_no_go_corrupt() {
            let _ = plan_result_pub.publish(&msg::PlanResult {
                header: now_header(&self.map_frame),
                request_id: req.request_id,
                feasible: false,
                start_valid: false,
                reason: "map_no_go_corrupt".to_owned(),
                elapsed_ms: 0.0,
                planner: "octoplanner3d_rs".to_owned(),
                start: msg::Point {
                    x: start_pos[0],
                    y: start_pos[1],
                    z: start_pos[2],
                },
                goal: req.goal,
                path: Vec::new(),
            });
            return;
        }
        if self.has_valid_static_map() {
            let req_id = req.request_id.clone();
            if !req_id.is_empty() {
                track_inflight_request(&mut self.plan_query_inflight, req_id.clone(), mono_s, 64);
            }
            self.submit_live_map_clear(mono_s, true);
            if self
                .planner
                .submit(PlanWorkerJob::PlanQuery {
                    request_id: req.request_id,
                    map_path: PathBuf::from(&self.map_path),
                    identity: self.map_identity(),
                    start: mls_pose(start_pos, start_yaw),
                    goal: mls_pose([req.goal.x, req.goal.y, req.goal.z], 0.0),
                    options: self.octo_options_for_radius(req.acceptance_radius_m),
                    no_go: self.geofence.mls_no_go_regions(),
                    live_obstacles: self.live_obstacle_columns_for_plan(),
                    terrain_semantics: self.current_terrain_for_plan(),
                })
                .is_err()
                && !req_id.is_empty()
            {
                self.plan_query_inflight.remove(&req_id);
            }
        } else {
            let goal_xyz = [req.goal.x, req.goal.y, req.goal.z];
            let (feasible, reason, planner, pts) =
                evaluate_mapless_plan_preview(self, mono_s, start_pos, start_yaw, goal_xyz);
            let msg_out = msg::PlanResult {
                header: now_header(&self.map_frame),
                request_id: req.request_id.clone(),
                feasible,
                start_valid: true,
                reason,
                elapsed_ms: 0.2,
                planner,
                start: msg::Point {
                    x: start_pos[0],
                    y: start_pos[1],
                    z: start_pos[2],
                },
                goal: req.goal,
                path: pts
                    .into_iter()
                    .map(|p| msg::Point { x: p[0], y: p[1], z: p[2] })
                    .collect(),
            };
            if !req.request_id.is_empty() {
                self.plan_query_cache
                    .insert(req.request_id, msg_out.clone(), mono_s);
            }
            let _ = plan_result_pub.publish(&msg_out);
        }
    }
}

/// Maximum walkable elevation change over horizontal distance `dist_xy` for a direct
/// mapless goal/preview (allows single-step tolerance and steep stairs, rejects pure-vertical jumps).
pub(super) fn mapless_vertical_walkable(start_pos: [f64; 3], goal_xyz: [f64; 3]) -> bool {
    if !start_pos.iter().all(|v| v.is_finite()) || !goal_xyz.iter().all(|v| v.is_finite()) {
        return false;
    }
    let dist_xy = (goal_xyz[0] - start_pos[0]).hypot(goal_xyz[1] - start_pos[1]);
    let dz = (goal_xyz[2] - start_pos[2]).abs();
    if dist_xy < 0.05 {
        return dz <= 0.10;
    }
    dz <= dist_xy + 0.25
}

/// Shared 3D admission gate for mapless preview (`require_observed_support = true`) and
/// real `start_goal` dispatch (`require_observed_support = false`): always rejects
/// non-finite, pure-vertical/over-steep, proven mid-air (observed floor far below), and
/// blocked 3D goals, while allowing real execution to start toward unobserved distant stairs.
pub(super) fn validate_mapless_goal_3d(
    rt: &mut NavdRuntime,
    start_pos: [f64; 3],
    start_yaw: f64,
    goal_xyz: [f64; 3],
    require_observed_support: bool,
) -> Result<(), String> {
    if !goal_xyz.iter().all(|v| v.is_finite()) {
        return Err("non_finite_goal".to_owned());
    }
    let dist_xy = (goal_xyz[0] - start_pos[0]).hypot(goal_xyz[1] - start_pos[1]);
    let dz = (goal_xyz[2] - start_pos[2]).abs();
    if !mapless_vertical_walkable(start_pos, goal_xyz) {
        return Err("goal_unwalkable_vertical".to_owned());
    }
    if dist_xy <= 5.0 || dz > 0.25 {
        let support_h = rt.cfg.effective_support_height_m();
        let gate_err = rt.scene.with_grid_view(
            start_pos,
            start_yaw,
            &rt.geofence,
            false,
            |v| match v {
                Some(g) => {
                    let missing_support =
                        dz > 0.25 && !g.has_ground_support(goal_xyz, support_h);
                    let proven_midair = g.has_lower_surface_below(goal_xyz, support_h, 0.25)
                        && !g.ray_occluded(start_pos, goal_xyz, support_h);
                    if missing_support && (require_observed_support || proven_midair) {
                        Some("goal_no_3d_support")
                    } else if dist_xy <= 5.0
                        && g.contains_point(goal_xyz)
                        && !mapless_goal_clear_3d_impl(
                            &g,
                            start_pos,
                            start_yaw,
                            goal_xyz,
                            support_h,
                            require_observed_support,
                        )
                    {
                        Some("goal_blocked_in_3d")
                    } else {
                        None
                    }
                }
                None if dz > 0.25 && require_observed_support => Some("execution_grid_missing"),
                None => None,
            },
        );
        if let Some(reason) = gate_err {
            return Err(reason.to_owned());
        }
    }
    Ok(())
}

#[cfg(test)]
pub(super) fn mapless_goal_clear_3d(
    grid: &ScanGridView<'_>,
    start_pos: [f64; 3],
    start_yaw: f64,
    goal_xyz: [f64; 3],
    support_height_m: f64,
) -> bool {
    mapless_goal_clear_3d_impl(grid, start_pos, start_yaw, goal_xyz, support_height_m, true)
}

pub(super) fn mapless_goal_clear_3d_impl(
    grid: &ScanGridView<'_>,
    start_pos: [f64; 3],
    start_yaw: f64,
    goal_xyz: [f64; 3],
    support_height_m: f64,
    require_observed_support: bool,
) -> bool {
    if !mapless_vertical_walkable(start_pos, goal_xyz) {
        return false;
    }
    let dx = goal_xyz[0] - start_pos[0];
    let dy = goal_xyz[1] - start_pos[1];
    let dz = (goal_xyz[2] - start_pos[2]).abs();
    if dz > 0.25
        && !grid.has_ground_support(goal_xyz, support_height_m)
        && (require_observed_support
            || (grid.has_lower_surface_below(goal_xyz, support_height_m, 0.25)
                && !grid.ray_occluded(start_pos, goal_xyz, support_height_m)))
    {
        return false;
    }
    if !require_observed_support && !grid.contains_point(goal_xyz) {
        return true;
    }
    let dist_xy = dx.hypot(dy);
    let approach_yaw = if dist_xy > 1e-3 {
        dy.atan2(dx)
    } else {
        start_yaw
    };
    if grid.pose_clear(goal_xyz, approach_yaw) {
        return true;
    }
    if grid.has_surface_layers() && grid.grid.body_profile().is_some() {
        return false;
    }
    let goal_pitch = if dist_xy > 1e-3 {
        ((goal_xyz[2] - start_pos[2]) / dist_xy)
            .atan()
            .clamp(-0.6, 0.6)
    } else {
        0.0
    };
    grid.surface_cylinder_occupancy_pitched(goal_xyz, approach_yaw, goal_pitch, support_height_m)
        == 0
}

pub(super) fn evaluate_mapless_plan_preview(
    rt: &mut NavdRuntime,
    mono_s: f64,
    start_pos: [f64; 3],
    start_yaw: f64,
    goal_xyz: [f64; 3],
) -> (bool, String, String, Vec<[f64; 3]>) {
    if !goal_xyz.iter().all(|v| v.is_finite()) {
        return (
            false,
            "non_finite_goal".to_owned(),
            "live_3d_gate".to_owned(),
            Vec::new(),
        );
    }
    if let Some(zone) = rt
        .geofence
        .segment_violates_3d(start_pos, goal_xyz)
        .or_else(|| rt.geofence.violated_zone_3d(goal_xyz[0], goal_xyz[1], goal_xyz[2]))
    {
        return (
            false,
            format!("goal_in_geofence:{zone}"),
            "live_3d_gate".to_owned(),
            Vec::new(),
        );
    }
    let dist_xy = (goal_xyz[0] - start_pos[0]).hypot(goal_xyz[1] - start_pos[1]);
    let dz = (goal_xyz[2] - start_pos[2]).abs();
    let dist_3d = dist_xy.hypot(dz);
    // Require observed support only before any 3D cloud arrives; once clouds are live,
    // match `start_goal` (rejecting vertical/proven-midair while admitting occluded stairs).
    let require_support = rt.scene.cloud_count() == 0;
    if let Err(reason) = validate_mapless_goal_3d(rt, start_pos, start_yaw, goal_xyz, require_support) {
        return (false, reason, "live_3d_gate".to_owned(), Vec::new());
    }

    if let Some(plan) = rt.live_grid_path(mono_s, start_pos, goal_xyz) {
        return match plan {
            Ok(pts) => (true, "ok".to_owned(), "live_exec_grid".to_owned(), pts),
            Err(err) => (false, err, "live_exec_grid".to_owned(), Vec::new()),
        };
    }
    if dist_xy <= 5.0 {
        let straight = sample_straight_line(start_pos, goal_xyz, 0.35);
        if !rt.scene.path_segment_blocked(
            start_pos,
            start_yaw,
            &straight,
            0,
            dist_3d.min(4.5),
            &rt.geofence,
        ) {
            (true, "open_space".to_owned(), "direct_3d".to_owned(), straight)
        } else if let Some(detour) =
            rt.scene
                .plan_local_detour(start_pos, start_yaw, goal_xyz, &rt.geofence)
        {
            (
                true,
                "local_detour".to_owned(),
                "local_detour_3d".to_owned(),
                detour,
            )
        } else {
            (
                false,
                "path_blocked_in_3d".to_owned(),
                "local_detour_3d".to_owned(),
                Vec::new(),
            )
        }
    } else {
        (
            false,
            "execution_grid_missing".to_owned(),
            "live_exec_grid".to_owned(),
            Vec::new(),
        )
    }
}
