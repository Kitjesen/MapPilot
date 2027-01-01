//! Unified 3D full-body braking sweeps, escape clearance, and reference-corridor blockage checks.

use super::*;

#[inline]
fn pitch_dz(step_fwd: f64, pitch: f64, max_step: f64) -> f64 {
    if pitch.abs() > 0.04 {
        (step_fwd * pitch.tan().clamp(-0.85, 0.85)).clamp(-max_step, max_step)
    } else {
        0.0
    }
}

/// Stateful stair/slope tracker for full-body braking sweeps, preserving damped Z bridging
/// across unobserved gaps and <= 1-voxel noise pinholes.
struct SlopeTrackState {
    res: f64,
    wb_half: f64,
    bridge_m: f64,
    pitch: f64,
    last_supported: bool,
    supported_dist: f64,
    unobs_dist: f64,
    unobs_dz: f64,
    blocked_origin: Option<[f64; 2]>,
    pinhole_used: bool,
}

impl SlopeTrackState {
    fn new(profile: BodyProfile3d, res: f64, pitch: f64, init_supported: bool) -> Self {
        Self {
            res,
            wb_half: profile.wheelbase_half_m,
            bridge_m: profile.wheelbase_half_m.clamp(0.25, 0.42),
            pitch,
            last_supported: init_supported,
            supported_dist: if init_supported { res } else { 0.0 },
            unobs_dist: 0.0,
            unobs_dz: 0.0,
            blocked_origin: None,
            pinhole_used: false,
        }
    }

    fn step(
        &mut self,
        view: &ScanGridView<'_>,
        prev_pos: [f64; 3],
        prev_yaw: f64,
        next_xy: [f64; 2],
        next_yaw: f64,
    ) -> Result<([f64; 3], f64, f64), ()> {
        let [nx, ny] = next_xy;
        let step_xy = (nx - prev_pos[0]).hypot(ny - prev_pos[1]);
        let step_fwd = (nx - prev_pos[0]) * prev_yaw.cos() + (ny - prev_pos[1]) * prev_yaw.sin();
        match view.query_4wheel_support_pitched(next_xy, next_yaw, prev_pos[2], self.pitch) {
            SupportQuery::Supported(sp) => {
                self.pitch = sp.pitch;
                self.supported_dist = if self.last_supported { self.supported_dist + step_xy } else { 0.0 };
                (self.last_supported, self.unobs_dist, self.unobs_dz, self.blocked_origin) = (true, 0.0, 0.0, None);
                Ok(([nx, ny, sp.base_z], sp.pitch, sp.roll))
            }
            SupportQuery::Unobserved => {
                if self.blocked_origin.is_some() {
                    return Err(());
                }
                (self.last_supported, self.supported_dist) = (false, 0.0);
                if self.pitch <= 0.16 && step_fwd > 0.0 && self.unobs_dist < self.bridge_m {
                    if let Some(rp) = view.rising_tread_ahead(prev_pos, next_yaw, self.pitch, (self.wb_half + 0.45).min(1.15)) {
                        self.pitch = self.pitch.max(rp);
                    }
                }
                let nz = if self.unobs_dist < self.bridge_m {
                    let next_udz = (self.unobs_dz + pitch_dz(step_fwd, self.pitch, 0.10)).clamp(-0.26, 0.26);
                    let z_next = prev_pos[2] + (next_udz - self.unobs_dz);
                    self.unobs_dz = next_udz;
                    z_next
                } else {
                    prev_pos[2]
                };
                self.unobs_dist += step_xy;
                let eff_pitch = if self.unobs_dist <= self.bridge_m {
                    self.pitch
                } else if self.unobs_dist <= 0.65 && self.pitch.abs() > 0.20 {
                    0.75 * self.pitch
                } else {
                    0.0
                };
                Ok(([nx, ny, nz], eff_pitch, 0.0))
            }
            SupportQuery::Blocked => {
                let origin = match self.blocked_origin {
                    Some(o) => o,
                    None => {
                        if !self.last_supported || self.supported_dist < self.res || self.pinhole_used || step_xy <= 1e-6 {
                            return Err(());
                        }
                        self.blocked_origin = Some(next_xy);
                        self.pinhole_used = true;
                        next_xy
                    }
                };
                if (nx - origin[0]).hypot(ny - origin[1]) > self.res + 1e-6 {
                    return Err(());
                }
                Ok(([nx, ny, prev_pos[2] + pitch_dz(step_fwd, self.pitch, 0.10)], self.pitch, 0.0))
            }
        }
    }

    fn confirm_pinhole(&self, view: &ScanGridView<'_>, body_pos: [f64; 3], prev_pos: [f64; 3], prev_yaw: f64) -> bool {
        let Some(origin) = self.blocked_origin else {
            return true;
        };
        let rem = (self.res - (prev_pos[0] - origin[0]).hypot(prev_pos[1] - origin[1])).max(0.0) + 0.5 * self.res;
        let (dx, dy) = (prev_pos[0] - body_pos[0], prev_pos[1] - body_pos[1]);
        let norm = dx.hypot(dy);
        if norm <= 1e-6 {
            return false;
        }
        let (ux, uy) = (dx / norm, dy / norm);
        let (px, py) = (prev_pos[0] + rem * ux, prev_pos[1] + rem * uy);
        let fwd = rem * (ux * prev_yaw.cos() + uy * prev_yaw.sin());
        let pz_ref = prev_pos[2] + pitch_dz(fwd, self.pitch, 0.15);
        matches!(
            view.query_4wheel_support_pitched([px, py], prev_yaw, pz_ref, self.pitch),
            SupportQuery::Supported(sp) if view.full_body_occupancy_3d([px, py, sp.base_z], prev_yaw, sp.pitch, sp.roll) == 0
        )
    }
}

impl<'a> ScanGridView<'a> {
    /// Unified single-pass static + dynamic braking occupancy returning `(static_occ, dyn_occ)`.
    #[allow(clippy::too_many_arguments)]
    pub fn braking_occupancy_split(
        &self,
        body_pos: [f64; 3],
        body_yaw: f64,
        pose_pitch: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> (i32, i32) {
        let g = self.grid;
        if !g.valid || !pose_pitch.is_finite()
            || !valid_braking_args(body_pos, body_yaw, vx, vy, wz, reaction_s, linear_decel, yaw_decel)
        {
            return (-1, 0);
        }

        let speed = vx.hypot(vy);
        let stop_time = (speed / linear_decel).max(wz.abs() / yaw_decel);
        let duration = reaction_s + stop_time;
        let eff_dur = reaction_s + 0.5 * stop_time;
        let res = g.resolution.max(0.01);
        let spacing = (0.5 * res).max(1e-3);
        let check_dyn = !g.predictions.is_empty();
        let (body_sin, body_cos) = body_yaw.sin_cos();

        let (mut prev_pos, start_departing, samples, mut slope) =
            if let Some(profile) = g.body_profile.filter(|_| self.has_surface_layers()) {
                let init_pose = self.query_4wheel_support_pitched([body_pos[0], body_pos[1]], body_yaw, body_pos[2], pose_pitch);
                let (init_z, init_pitch, init_roll) = match init_pose {
                    SupportQuery::Supported(sp) => (sp.base_z, sp.pitch, sp.roll),
                    _ => (body_pos[2], pose_pitch, 0.0),
                };
                let start_pos = [body_pos[0], body_pos[1], init_z];
                let start_occ = self.full_body_occupancy_3d(start_pos, body_yaw, init_pitch, init_roll);
                let departing = g.allow_boundary_departure && start_occ > 0;
                if start_occ != 0 && !departing {
                    return (start_occ, 0);
                }
                let r_outer = profile.lower_half_length_m.hypot(profile.lower_half_width_m);
                let samples = 1.max(
                    (((speed + r_outer * wz.abs()) * eff_dur) / spacing)
                        .max(wz.abs() * eff_dur / 0.04)
                        .max(duration / 0.01)
                        .ceil() as i32,
                );
                let st = SlopeTrackState::new(profile, res, init_pitch, matches!(init_pose, SupportQuery::Supported(_)));
                (start_pos, departing, samples, Some(st))
            } else {
                let start_occ = self.cylinder_occupancy(body_pos, body_yaw);
                if start_occ != 0 {
                    return (start_occ, 0);
                }
                let spatial = (((speed + g.cylinder_offset * wz.abs()) * eff_dur) / spacing)
                    .max(wz.abs() * eff_dur / 0.05);
                let samples = 1.max((if check_dyn { spatial.max(duration / 0.01) } else { spatial }).ceil() as i32);
                (body_pos, false, samples, None)
            };

        let dz_flat = if slope.is_none() { g.cylinder_offset * pose_pitch.sin() } else { 0.0 };
        let sample_pose = |i: i32| {
            let elapsed = duration * (i as f64) / (samples as f64);
            let braking = 0.0_f64.max(elapsed - reaction_s);
            let time = if stop_time > 0.0 { elapsed - 0.5 * braking * braking / stop_time } else { elapsed };
            let (nx, ny, next_yaw) = braking_arc_pose(body_pos, body_yaw, body_cos, body_sin, vx, vy, wz, time);
            (elapsed, nx, ny, next_yaw)
        };
        let (mut prev_yaw, mut prev_time, mut dyn_hit) = (body_yaw, 0.0_f64, false);
        for i in 1..=samples {
            let (elapsed, nx, ny, next_yaw) = sample_pose(i);
            let (next_pos, occ) = if let Some(st) = slope.as_mut() {
                let Ok((np, cp, cr)) = st.step(self, prev_pos, prev_yaw, [nx, ny], next_yaw) else {
                    return (1, i32::from(dyn_hit));
                };
                if check_dyn && !dyn_hit && g.timed_prediction_intersects(prev_pos, prev_yaw, np, next_yaw, prev_time, elapsed) {
                    dyn_hit = true;
                }
                let o = self.full_body_occupancy_3d(np, next_yaw, cp, cr);
                let blocked = o != 0 && (!start_departing || i == samples || elapsed > 0.70 * duration);
                (np, if blocked { o } else { 0 })
            } else {
                let np = [nx, ny, body_pos[2]];
                if check_dyn && !dyn_hit {
                    let hit = if dz_flat.abs() > 1e-4 {
                        g.timed_prediction_intersects_pitched(
                            prev_pos, prev_yaw, [prev_pos[2] - dz_flat, prev_pos[2] + dz_flat],
                            np, next_yaw, [np[2] - dz_flat, np[2] + dz_flat], prev_time, elapsed,
                        )
                    } else {
                        g.timed_prediction_intersects(prev_pos, prev_yaw, np, next_yaw, prev_time, elapsed)
                    };
                    dyn_hit = hit;
                }
                (np, self.cylinder_occupancy(np, next_yaw))
            };
            if occ != 0 {
                return (occ, i32::from(dyn_hit));
            }
            (prev_pos, prev_yaw, prev_time) = (next_pos, next_yaw, elapsed);
        }
        if slope.as_ref().is_some_and(|st| !st.confirm_pinhole(self, body_pos, prev_pos, prev_yaw)) {
            return (1, i32::from(dyn_hit));
        }
        (0, i32::from(dyn_hit))
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn braking_occupancy(
        &self, body_pos: [f64; 3], body_yaw: f64, pose_pitch: f64,
        vx: f64, vy: f64, wz: f64, reaction_s: f64, linear_decel: f64, yaw_decel: f64,
    ) -> i32 {
        let (st, dn) = self.braking_occupancy_split(
            body_pos, body_yaw, pose_pitch, vx, vy, wz, reaction_s, linear_decel, yaw_decel,
        );
        if st != 0 { st } else { dn }
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn braking_scale(
        &self, body_pos: [f64; 3], body_yaw: f64, pose_pitch: f64,
        vx: f64, vy: f64, wz: f64, reaction_s: f64, linear_decel: f64, yaw_decel: f64,
    ) -> f64 {
        bisect_braking_scale(|s| {
            self.braking_occupancy(
                body_pos, body_yaw, pose_pitch, vx * s, vy * s, wz * s, reaction_s, linear_decel, yaw_decel,
            )
        })
    }

    fn has_layer_support_near(&self, pos: [f64; 3], support_height_m: f64, xy_pad: f64, dz_m: f64) -> bool {
        let g = self.grid;
        if !g.valid() || !finite_vec3(pos) || g.size_z <= 0 || g.size_z > 128 {
            return false;
        }
        let floor_z = pos[2] - support_height_m;
        let (Some((ix0, ix1, iy0, iy1)), Some((iz0, iz1))) =
            (self.xy_index_box(pos[0], pos[1], xy_pad), self.z_index_band(floor_z - dz_m, floor_z + dz_m))
        else {
            return false;
        };
        let sx = g.size_x as usize;
        let plane = sx * (g.size_y as usize);
        (iy0..=iy1).any(|iy| {
            let row = iy * sx;
            (ix0..=ix1).any(|ix| self.col_support_mask(row + ix, plane, iz0, iz1) != 0)
        })
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    fn both_tracks_supported(
        &self, cx: f64, cy_pos: f64, z: f64, tr: f64, [cy, sy]: [f64; 2],
        support_height_m: f64, lat_pad: f64, step_dz: f64,
    ) -> bool {
        self.has_layer_support_near([cx - tr * sy, cy_pos + tr * cy, z], support_height_m, lat_pad, step_dz)
            && self.has_layer_support_near([cx + tr * sy, cy_pos - tr * cy, z], support_height_m, lat_pad, step_dz)
    }

    /// Verifies a Mid-360 downward blind-cone shadow (`<= 1.75 m`) between supported footing
    /// under `pos` and a continuous same-level landing beyond the cone.
    #[allow(clippy::too_many_arguments)]
    fn blind_cone_bridge_supported(
        &self, pos: [f64; 3], [ux, uy]: [f64; 2], yaw_cs: [f64; 2],
        cur_z: f64, dist: f64, tr: f64, lat_pad: f64, support_height_m: f64, step_dz: f64,
    ) -> bool {
        let g = self.grid;
        if !self.has_known_free_layer() || g.size_z <= 0 || g.size_z > 128 {
            return false;
        }
        let plane = (g.size_x as usize) * (g.size_y as usize);
        let res = g.resolution.max(0.01);
        let slab_tol = (res * 1.5).max(0.12);
        let [cy, sy] = yaw_cs;
        let floor_z = cur_z - support_height_m;
        let on_elevated_slab = [
            [pos[0], pos[1]],
            [pos[0] - tr * sy, pos[1] + tr * cy],
            [pos[0] + tr * sy, pos[1] - tr * cy],
        ]
        .into_iter()
        .filter_map(|p| self.col_index(p[0], p[1]))
        .any(|c| self.col_is_elevated_slab(c, floor_z - step_dz - 0.35, floor_z - slab_tol));
        let obs_band = self.z_index_band(floor_z + 0.16, cur_z + 0.30);
        let col_blocked = |col: usize| {
            self.col_has_drop_air(
                col, on_elevated_slab,
                (floor_z - 0.45 * res, floor_z + 0.45 * res),
                (floor_z - step_dz - 0.60, floor_z - slab_tol),
            ) || (!on_elevated_slab
                && self.col_has_lower_surface(col, floor_z - 1.50, floor_z - step_dz - 0.04))
                || obs_band.is_some_and(|(lo, hi)| self.col_obs_mask(col, plane, lo, hi) != 0)
        };

        let step_d = res.min(0.10);
        let (mut gap_air_hits, mut d) = (0usize, dist + step_d);
        while d <= 1.75 + 1e-6 {
            let (fx, fy) = (pos[0] + d * ux, pos[1] + d * uy);
            let (Some(cl), Some(cm), Some(cr)) = (
                self.col_index(fx - tr * sy, fy + tr * cy),
                self.col_index(fx, fy),
                self.col_index(fx + tr * sy, fy - tr * cy),
            ) else {
                return false;
            };
            if col_blocked(cl) || col_blocked(cm) || col_blocked(cr) {
                return false;
            }
            if self.col_has_known_free(cm, floor_z + 0.08, cur_z + 0.35) {
                gap_air_hits += 1;
            }
            if gap_air_hits >= 2
                && self.both_tracks_supported(fx, fy, cur_z, tr, yaw_cs, support_height_m, lat_pad, step_dz)
                && self.both_tracks_supported(
                    pos[0] + (d + 0.16) * ux, pos[1] + (d + 0.16) * uy,
                    cur_z, tr, yaw_cs, support_height_m, lat_pad, step_dz,
                )
            {
                return true;
            }
            d += step_d;
        }
        false
    }

    /// 3D terrain-aware escape-translation clearance plus ground-support verification
    /// along the escape segment and at `target`.
    pub fn escape_clear_supported(
        &self,
        pos: [f64; 3],
        yaw: f64,
        target: [f64; 3],
        support_height_m: f64,
    ) -> bool {
        if !self.grid.valid() || !finite_vec3(pos) || !yaw.is_finite() || !finite_vec3(target) {
            return false;
        }
        let (dx, dy) = (target[0] - pos[0], target[1] - pos[1]);
        let dist = dx.hypot(dy);
        if let Some(profile) = self.grid.body_profile().filter(|_| self.has_surface_layers()) {
            let support_height_m = if support_height_m.is_finite() && support_height_m > 0.05 {
                support_height_m
            } else {
                profile.support_height_m
            };
            let steps = ((dist / 0.10).ceil() as i32).max(1);
            let (sy, cy) = yaw.sin_cos();
            let start_q = self.query_4wheel_support_pitched([pos[0], pos[1]], yaw, pos[2], 0.0);
            let (start_z, start_pitch, start_roll) = match start_q {
                SupportQuery::Supported(s) => (s.base_z, s.pitch, s.roll),
                _ => (pos[2], 0.0, 0.0),
            };
            let (mut cur_z, mut cur_pitch, mut cur_roll) = (start_z, start_pitch, start_roll);
            let start_departing = self.grid.allow_boundary_departure
                && dist <= 0.50 + 1e-6
                && self.full_body_occupancy_3d([pos[0], pos[1], start_z], yaw, start_pitch, start_roll) != 0;
            let (mut end_supported, mut unobs_run, mut max_unobs_run) = (false, 0i32, 0i32);
            for i in 1..=steps {
                let t = (i as f64) / (steps as f64);
                let (sx, sy_p) = (pos[0] + t * dx, pos[1] + t * dy);
                match self.query_4wheel_support_pitched([sx, sy_p], yaw, cur_z, cur_pitch) {
                    SupportQuery::Supported(sp) => {
                        (cur_z, cur_pitch, cur_roll) = (sp.base_z, sp.pitch, sp.roll);
                        unobs_run = 0;
                        end_supported = i == steps;
                    }
                    SupportQuery::Unobserved => {
                        unobs_run += 1;
                        max_unobs_run = max_unobs_run.max(unobs_run);
                    }
                    SupportQuery::Blocked => return false,
                }
                if (!start_departing || t >= 0.70 - 1e-6)
                    && self.full_body_occupancy_3d([sx, sy_p, cur_z], yaw, cur_pitch, cur_roll) != 0
                {
                    return false;
                }
            }
            if start_departing {
                let mid = [pos[0] + 0.70 * dx, pos[1] + 0.70 * dy, start_z + 0.70 * (cur_z - start_z)];
                if self.grounded_pose_occupancy_sc(mid, cy, sy, cur_pitch.sin(), true, true).0 != 0 {
                    return false;
                }
            }
            let (start_pos, end_pos) = ([pos[0], pos[1], start_z], [target[0], target[1], cur_z]);
            if self.grid.no_go_sweep(start_pos, yaw, end_pos, yaw) {
                return false;
            }
            if !self.grid.predictions.is_empty() {
                let (s_dz, e_dz) = (self.grid.cylinder_offset * start_pitch.sin(), self.grid.cylinder_offset * cur_pitch.sin());
                if self.grid.prediction_intersects_pitched(
                    start_pos, yaw, [start_z - s_dz, start_z + s_dz],
                    end_pos, yaw, [cur_z - e_dz, cur_z + e_dz],
                ) {
                    return false;
                }
            }
            if dist <= 1e-6 {
                return true;
            }
            let step_dz = profile.max_step_height_m.max(0.25);
            if end_supported {
                return (max_unobs_run as f64) * (dist / (steps as f64)) <= 0.45 + 1e-6;
            }
            let (wb, tr) = (profile.wheelbase_half_m.max(0.15), profile.track_half_m.max(0.10));
            let start_has_floor = matches!(start_q, SupportQuery::Supported(_))
                || self.has_layer_support_near(pos, support_height_m, 0.15, step_dz)
                || [(wb, tr), (wb, -tr), (-wb, tr), (-wb, -tr)].into_iter().any(|(ox, oy)| {
                    self.has_layer_support_near(
                        [pos[0] + ox * cy - oy * sy, pos[1] + ox * sy + oy * cy, pos[2]],
                        support_height_m, 0.10, step_dz,
                    )
                });
            if !start_has_floor {
                return true;
            }
            if dist > 0.45 {
                return false;
            }
            let (ux, uy) = (dx / dist, dy / dist);
            let lat_pad = self.grid.resolution.max(0.05);
            let ahead = [dist + 0.12, dist + 0.24, (dist + 0.36).max(0.45), (dist + 0.48).max(0.56), (dist + 0.60).max(0.65)];
            return ahead.into_iter().any(|d| {
                self.both_tracks_supported(pos[0] + d * ux, pos[1] + d * uy, cur_z, tr, [cy, sy], support_height_m, lat_pad, step_dz)
            }) || self.blind_cone_bridge_supported(pos, [ux, uy], [cy, sy], cur_z, dist, tr, lat_pad, support_height_m, step_dz);
        }

        // Compact flat fallback for synthetic grids without classified surface layers.
        if self.grid.no_go_sweep(pos, yaw, target, yaw)
            || self.prediction_intersects(pos, yaw, target, yaw)
            || self.cylinder_occupancy(target, yaw) != 0
        {
            return false;
        }
        let check_drop = support_height_m.is_finite()
            && support_height_m > 0.05
            && self.has_ground_support(pos, support_height_m);
        let start_departing = self.grid.allow_boundary_departure
            && dist <= 0.50 + 1e-6
            && self.cylinder_occupancy(pos, yaw) != 0;
        let steps = ((dist / self.grid.resolution.clamp(0.05, 0.15)).ceil() as i32).max(1);
        for i in 1..=steps {
            let t = (i as f64) / (steps as f64);
            let sample = [pos[0] + t * dx, pos[1] + t * dy, pos[2] + t * (target[2] - pos[2])];
            if ((!start_departing || t >= 0.70 - 1e-6) && self.cylinder_occupancy(sample, yaw) != 0)
                || (check_drop && self.has_lower_surface_below(sample, support_height_m, 0.25))
            {
                return false;
            }
        }
        !(check_drop && !self.has_ground_support(target, support_height_m))
    }

    /// Clusters the first statically occupied span along a sparse 3D reference route
    /// strictly forward from `robot_pos` projected onto the closest polyline segment.
    pub fn blocked_reference_span(
        &self,
        robot_pos: [f64; 3],
        route_xyz: &[f64],
        voxel_resolution: f64,
    ) -> Option<([f64; 3], f64)> {
        let count = route_xyz.len() / 3;
        if !self.grid.valid() || count < 2 {
            return None;
        }
        let pt = |idx: usize| [route_xyz[idx * 3], route_xyz[idx * 3 + 1], route_xyz[idx * 3 + 2]];
        let (best_seg, _, mut prev) = closest_polyline_segment_by(robot_pos, count, pt)?;
        let step = if voxel_resolution.is_finite() { voxel_resolution.max(0.1) } else { 0.1 };
        const MIN_RADIUS_M: f64 = 0.3;
        const MAX_RADIUS_M: f64 = 1.5;
        const MAX_CLUSTER_SPAN_M: f64 = 3.0;
        let make_span = |a: [f64; 3], b: [f64; 3]| (
            [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]), 0.5 * (a[2] + b[2])],
            (0.5 * (b[0] - a[0]).hypot(b[1] - a[1]) + MIN_RADIUS_M).clamp(MIN_RADIUS_M, MAX_RADIUS_M),
        );
        let has_full_body = self.has_full_body();
        let flat_bits = if self.has_surface_layers() {
            ScanBitmaps { inflated: self.obstacle_bits, measured: self.bits.measured }
        } else {
            self.bits
        };
        let (mut first_blocked, mut last_blocked) = (None::<[f64; 3]>, [0.0; 3]);
        for seg in best_seg..(count - 1) {
            let (a, b) = (pt(seg), pt(seg + 1));
            if !finite_vec3(a) || !finite_vec3(b) {
                continue;
            }
            let seg_start = if seg == best_seg { prev } else { prev = a; a };
            let (dx, dy, dz) = (b[0] - seg_start[0], b[1] - seg_start[1], b[2] - seg_start[2]);
            let len = (dx * dx + dy * dy + dz * dz).sqrt();
            if len <= 1e-9 {
                continue;
            }
            let (seg_xy, yaw) = (dx.hypot(dy), dy.atan2(dx));
            let (sy, cy) = yaw.sin_cos();
            let seg_pitch_sin = if seg_xy > 1e-6 { (dz / seg_xy).atan().clamp(-0.75, 0.75).sin() } else { 0.0 };
            let samples = ((len / step).ceil() as i32).max(1);
            for k in 1..=samples {
                let t = (k as f64) / (samples as f64);
                let next = [seg_start[0] + t * dx, seg_start[1] + t * dy, seg_start[2] + t * dz];
                let state = if self.grid.no_go_sweep(prev, yaw, next, yaw) {
                    1
                } else if !self.grid.check_obstacle {
                    0
                } else if has_full_body {
                    self.grounded_pose_occupancy_sc(next, cy, sy, seg_pitch_sin, true, false).0
                } else {
                    self.grid.cylinder_occupancy(flat_bits, next, yaw)
                };
                if state < 0 {
                    return first_blocked.map(|first| make_span(first, last_blocked));
                }
                if state > 0 {
                    let first = *first_blocked.get_or_insert(next);
                    last_blocked = next;
                    if (last_blocked[0] - first[0]).hypot(last_blocked[1] - first[1]) >= MAX_CLUSTER_SPAN_M {
                        return Some(make_span(first, last_blocked));
                    }
                } else if let Some(first) = first_blocked {
                    return Some(make_span(first, last_blocked));
                }
                prev = next;
            }
        }
        first_blocked.map(|first| make_span(first, last_blocked))
    }
}
