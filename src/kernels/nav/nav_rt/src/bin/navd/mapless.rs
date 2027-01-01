//! TF/localization ingest, plan preview RPC handling, and 3D mapless goal validation.

use super::*;

#[inline]
pub(super) fn msg_point(p: [f64; 3]) -> msg::Point {
    msg::Point { x: p[0], y: p[1], z: p[2] }
}

pub(super) fn msg_points(pts: impl IntoIterator<Item = [f64; 3]>) -> Vec<msg::Point> {
    pts.into_iter().map(msg_point).collect()
}

pub(super) fn submit_query_job(
    planner: &GlobalPlanWorker,
    inflight: &mut HashMap<String, f64>,
    req_id: &str,
    mono_s: f64,
    job: PlanWorkerJob,
) {
    if !req_id.is_empty() {
        track_inflight_request(inflight, req_id.to_owned(), mono_s, 64);
    }
    if planner.submit(job).is_err() && !req_id.is_empty() {
        inflight.remove(req_id);
    }
}

pub(super) enum QueryGate<T> { Cached(T), Inflight, Proceed }

pub(super) fn gate_plan_query<T: Clone>(
    cache: &mut RequestIdCache<T>,
    inflight: &mut HashMap<String, f64>,
    request_id: &str,
    mono_s: f64,
    ttl_s: f64,
) -> QueryGate<T> {
    if request_id.is_empty() {
        return QueryGate::Proceed;
    }
    if let Some(cached) = cache.get(request_id, mono_s).cloned() {
        return QueryGate::Cached(cached);
    }
    inflight.retain(|_, ts| mono_s - *ts <= ttl_s);
    if inflight.contains_key(request_id) { QueryGate::Inflight } else { QueryGate::Proceed }
}

pub(super) fn track_inflight_request(
    inflight: &mut HashMap<String, f64>,
    request_id: String,
    mono_s: f64,
    cap: usize,
) {
    if inflight.len() >= cap {
        if let Some(oldest) = inflight.iter().min_by(|a, b| a.1.total_cmp(b.1)).map(|(k, _)| k.clone()) {
            inflight.remove(&oldest);
        }
    }
    inflight.insert(request_id, mono_s);
}

#[allow(clippy::too_many_arguments)]
pub(super) fn begin_plan_query<T: Clone + lingtu_zenoh_bus::CdrEncode>(
    cache: &mut RequestIdCache<T>,
    inflight: &mut HashMap<String, f64>,
    pose: Option<([f64; 3], f64)>,
    map_frame: &str,
    map_no_go_corrupt: bool,
    request_id: &str,
    mono_s: f64,
    ttl_s: f64,
    pub_: &lingtu_zenoh_bus::TypedPublisher<T>,
    publish_err: impl FnOnce(&str, String, [f64; 3], &str),
) -> Option<([f64; 3], f64)> {
    match gate_plan_query(cache, inflight, request_id, mono_s, ttl_s) {
        QueryGate::Cached(cached) => { let _ = pub_.publish(&cached); return None; }
        QueryGate::Inflight => return None,
        QueryGate::Proceed => {}
    }
    let Some(start) = pose else {
        publish_err(map_frame, request_id.to_owned(), [0.0; 3], "odometry_unavailable");
        return None;
    };
    if map_no_go_corrupt {
        publish_err(map_frame, request_id.to_owned(), start.0, "map_no_go_corrupt");
        return None;
    }
    Some(start)
}

impl NavdRuntime {
    pub(super) fn resolve_map_odom_tf(&self, stamp_s: f64) -> Option<RigidTransform> {
        if stamp_s.is_finite() && stamp_s > 0.0 {
            self.map_odom_buf.sample(stamp_s, 0.50).map(|(t, _)| t).or(self.map_odom_tf)
        } else {
            self.map_odom_tf
        }
    }

    pub(super) fn apply_map_odom_tf(
        &mut self,
        next_tf: RigidTransform,
        mono_s: f64,
        pubs: Option<&NavdPubs>,
    ) -> bool {
        let mut jump_detected = false;
        if let Some(prev_tf) = self.map_odom_tf {
            if is_tf_jump_thresh(&prev_tf, &next_tf, self.meta.last_odom_body.as_ref(), 2.0, 0.50) {
                if self.active_goal.is_some() { self.replan_after_jump = true; }
                self.smoother.reset();
                self.reset_spatial_state(false, pubs);
                self.meta.last_tf_jump_mono_s = mono_s;
                jump_detected = true;
            } else if is_tf_jump_thresh(&prev_tf, &next_tf, self.meta.last_odom_body.as_ref(), 0.25, 0.08) {
                // Non-teleport TF jump: flush history & local map while keeping pose alive.
                self.map_odom_buf.clear();
                self.pose_buf.clear();
                self.meta.pending_cloud = None;
                self.scene.clear();
                self.local_esdf.invalidate();
                let next_body = self.meta.last_odom_body
                    .map(|ob| next_tf.compose(&ob))
                    .or_else(|| self.pose_tf.map(|old| next_tf.compose(&prev_tf.inverse()).compose(&old)));
                if let Some(mut body) = next_body {
                    let clean_ts = |t: f64| if t.is_finite() && t > 0.0 { t } else { 0.0 };
                    let stamp = clean_ts(next_tf.stamp_s).max(clean_ts(body.stamp_s));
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
                if self.active_goal.is_some() { self.soft_replan_after_align = true; }
                self.meta.last_tf_jump_mono_s = mono_s;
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
        if self.active_goal.is_some() && !self.replan_after_jump {
            self.soft_replan_after_align = true;
        }
        self.meta.last_tf_jump_mono_s = mono_s;
        true
    }

    pub(super) fn handle_plan_request(&mut self, req: msg::PlanRequest, mono_s: f64, pubs: &NavdPubs) {
        let goal_pt = req.goal.clone();
        let Some((start_pos, start_yaw)) = begin_plan_query(
            &mut self.plan_query_cache, &mut self.plan_query_inflight, self.pose,
            &self.map_frame, self.geofence.map_no_go_corrupt(), &req.request_id, mono_s, 30.0,
            &pubs.plan_result,
            |frame, request_id, start, reason| {
                let _ = pubs.plan_result.publish(&msg::PlanResult {
                    header: now_header(frame), request_id, reason: reason.to_owned(),
                    planner: "octoplanner3d_rs".to_owned(), start: msg_point(start), goal: goal_pt,
                    ..Default::default()
                });
            },
        ) else {
            return;
        };
        if self.has_valid_static_map() {
            self.submit_live_map_clear(mono_s, true);
            let common = self.build_plan_common((start_pos, start_yaw), req.acceptance_radius_m);
            let req_id = req.request_id.clone();
            submit_query_job(
                &self.planner, &mut self.plan_query_inflight, &req_id, mono_s,
                PlanWorkerJob::PlanQuery {
                    request_id: req.request_id, common,
                    goal: mls_pose([req.goal.x, req.goal.y, req.goal.z], 0.0),
                },
            );
        } else {
            let goal_xyz = [req.goal.x, req.goal.y, req.goal.z];
            let (feasible, reason, planner, pts) =
                evaluate_mapless_plan_preview(self, mono_s, start_pos, start_yaw, goal_xyz);
            let msg_out = msg::PlanResult {
                header: now_header(&self.map_frame), request_id: req.request_id.clone(),
                feasible, start_valid: true, reason, elapsed_ms: 0.2, planner,
                start: msg_point(start_pos), goal: req.goal, path: msg_points(pts),
            };
            if !req.request_id.is_empty() {
                self.plan_query_cache.insert(req.request_id, msg_out.clone(), mono_s);
            }
            let _ = pubs.plan_result.publish(&msg_out);
        }
    }
}

pub(super) fn mapless_vertical_walkable(start_pos: [f64; 3], goal_xyz: [f64; 3]) -> bool {
    if !start_pos.iter().all(|v| v.is_finite()) || !goal_xyz.iter().all(|v| v.is_finite()) {
        return false;
    }
    let dist_xy = (goal_xyz[0] - start_pos[0]).hypot(goal_xyz[1] - start_pos[1]);
    let dz = (goal_xyz[2] - start_pos[2]).abs();
    if dist_xy < 0.05 { dz <= 0.10 } else { dz <= dist_xy + 0.25 }
}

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
    if !mapless_vertical_walkable(start_pos, goal_xyz) {
        return Err("goal_unwalkable_vertical".to_owned());
    }
    let dist_xy = (goal_xyz[0] - start_pos[0]).hypot(goal_xyz[1] - start_pos[1]);
    let dz = (goal_xyz[2] - start_pos[2]).abs();
    if dist_xy <= 5.0 || dz > 0.25 {
        let support_h = rt.cfg.effective_support_height_m();
        let gate_err = rt.scene.with_grid_view(start_pos, start_yaw, &rt.geofence, false, |v| match v {
            Some(g) => {
                let missing_support = dz > 0.25 && !g.has_ground_support(goal_xyz, support_h);
                let proven_midair = g.has_lower_surface_below(goal_xyz, support_h, 0.25)
                    && !g.ray_occluded(start_pos, goal_xyz, support_h);
                if missing_support && (require_observed_support || proven_midair) {
                    Some("goal_no_3d_support")
                } else if dist_xy <= 5.0 && g.contains_point(goal_xyz)
                    && !mapless_goal_clear_3d_impl(&g, start_pos, start_yaw, goal_xyz, support_h, require_observed_support)
                {
                    Some("goal_blocked_in_3d")
                } else {
                    None
                }
            }
            None if dz > 0.25 && require_observed_support => Some("execution_grid_missing"),
            None => None,
        });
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
    let (dx, dy, dz) = (goal_xyz[0] - start_pos[0], goal_xyz[1] - start_pos[1], (goal_xyz[2] - start_pos[2]).abs());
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
    let approach_yaw = if dist_xy > 1e-3 { dy.atan2(dx) } else { start_yaw };
    if grid.pose_clear(goal_xyz, approach_yaw) {
        return true;
    }
    if grid.has_surface_layers() && grid.grid.body_profile().is_some() {
        return false;
    }
    let goal_pitch = if dist_xy > 1e-3 { ((goal_xyz[2] - start_pos[2]) / dist_xy).atan().clamp(-0.6, 0.6) } else { 0.0 };
    let (sy, cy) = approach_yaw.sin_cos();
    grid.cylinder_occupancy_pitched(goal_xyz, approach_yaw, cy, sy, grid.cylinder_offset() * goal_pitch.sin()) == 0
}

pub(super) fn evaluate_mapless_plan_preview(
    rt: &mut NavdRuntime,
    mono_s: f64,
    start_pos: [f64; 3],
    start_yaw: f64,
    goal_xyz: [f64; 3],
) -> (bool, String, String, Vec<[f64; 3]>) {
    let rej = |reason: String, planner: &str| (false, reason, planner.to_owned(), Vec::new());
    if !goal_xyz.iter().all(|v| v.is_finite()) {
        return rej("non_finite_goal".to_owned(), "live_3d_gate");
    }
    if let Some(zone) = rt.geofence.segment_violates_3d(start_pos, goal_xyz)
        .or_else(|| rt.geofence.violated_zone_3d(goal_xyz[0], goal_xyz[1], goal_xyz[2]))
    {
        return rej(format!("goal_in_geofence:{zone}"), "live_3d_gate");
    }
    let dist_xy = (goal_xyz[0] - start_pos[0]).hypot(goal_xyz[1] - start_pos[1]);
    if let Err(reason) = validate_mapless_goal_3d(rt, start_pos, start_yaw, goal_xyz, rt.scene.cloud_count() == 0) {
        return rej(reason, "live_3d_gate");
    }
    if let Some(plan) = rt.live_grid_path(mono_s, start_pos, goal_xyz) {
        return match plan {
            Ok(pts) => (true, "ok".to_owned(), "live_exec_grid".to_owned(), pts),
            Err(err) => rej(err, "live_exec_grid"),
        };
    }
    if dist_xy > 5.0 {
        return rej("execution_grid_missing".to_owned(), "live_exec_grid");
    }
    match rt.plan_mapless_direct_or_detour(start_pos, start_yaw, goal_xyz, -1.0, 5.0, 600, 0.020) {
        Some((pts, false)) => (true, "open_space".to_owned(), "direct_3d".to_owned(), pts),
        Some((pts, true)) => (true, "local_detour".to_owned(), "local_detour_3d".to_owned(), pts),
        None => rej("path_blocked_in_3d".to_owned(), "local_detour_3d"),
    }
}
