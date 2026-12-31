//! Full-body 3D braking sweeps, escape clearance, and reference-corridor blockage checks.

use super::*;

impl<'a> ScanGridView<'a> {
    #[allow(clippy::too_many_arguments)]
    pub fn braking_occupancy_full_body(
        &self,
        body_pos: [f64; 3],
        body_yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> i32 {
        let (st, dn) = self.braking_occupancy_full_body_impl(
            body_pos,
            body_yaw,
            pose_pitch,
            support_height_m,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
            false,
        );
        if st != 0 { st } else { dn }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn braking_occupancy_full_body_impl(
        &self,
        body_pos: [f64; 3],
        body_yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
        split_static_dyn: bool,
    ) -> (i32, i32) {
        let g = self.grid;
        if !g.valid
            || !pose_pitch.is_finite()
            || !valid_braking_args(
                body_pos,
                body_yaw,
                vx,
                vy,
                wz,
                reaction_s,
                linear_decel,
                yaw_decel,
            )
        {
            return (-1, 0);
        }
        let Some(profile) = g.body_profile else {
            return g.braking_occupancy_pitched_impl(
                self.bits,
                body_pos,
                body_yaw,
                pose_pitch,
                support_height_m,
                vx,
                vy,
                wz,
                reaction_s,
                linear_decel,
                yaw_decel,
                split_static_dyn,
            );
        };
        let init_pose = self.query_4wheel_support_pitched(
            [body_pos[0], body_pos[1]],
            body_yaw,
            body_pos[2],
            pose_pitch,
        );
        let (init_z, init_pitch, init_roll) = match init_pose {
            SupportQuery::Supported(sp) => (sp.base_z, sp.pitch, sp.roll),
            _ => (body_pos[2], pose_pitch, 0.0),
        };
        let mut prev_pos = [body_pos[0], body_pos[1], init_z];
        let start_occ = self.full_body_occupancy_3d(prev_pos, body_yaw, init_pitch, init_roll);
        let start_departing = g.allow_boundary_departure && start_occ > 0;
        if start_occ != 0 && !start_departing {
            return (start_occ, 0);
        }

        let speed = vx.hypot(vy);
        let stop_time = (speed / linear_decel).max(wz.abs() / yaw_decel);
        let duration = reaction_s + stop_time;
        let effective_duration = reaction_s + 0.5 * stop_time;
        let r_outer = profile.lower_half_length_m.hypot(profile.lower_half_width_m);
        let swept_length = (speed + r_outer * wz.abs()) * effective_duration;
        let res = g.effective_resolution();
        let sampling_spacing = (0.5 * res).max(1e-3);
        let check_dyn = !g.predictions.is_empty();
        let samples = 1.max(
            (swept_length / sampling_spacing)
                .max(wz.abs() * effective_duration / 0.04)
                .max(duration / 0.01)
                .ceil() as i32,
        );
        let (body_sin, body_cos) = body_yaw.sin_cos();

        let mut prev_yaw = body_yaw;
        let mut prev_pitch = init_pitch;
        let mut prev_time = 0.0_f64;
        let bridge_m = profile.wheelbase_half_m.clamp(0.25, 0.42);
        // Align with MPPI: tolerate a single isolated <= 1-voxel stair noise pinhole only
        // when entered from continuous verified Support and immediately followed by Support.
        let mut last_supported = matches!(init_pose, SupportQuery::Supported(_));
        let mut supported_dist = if last_supported { res } else { 0.0 };
        let mut unobs_dist = 0.0_f64;
        let mut unobs_dz = 0.0_f64;
        let mut blocked_origin: Option<[f64; 2]> = None;
        let mut pinhole_used = false;
        let mut dyn_hit = false;
        for i in 1..=samples {
            let elapsed = duration * (i as f64) / (samples as f64);
            let braking = 0.0_f64.max(elapsed - reaction_s);
            let time = if stop_time > 0.0 {
                elapsed - 0.5 * braking * braking / stop_time
            } else {
                elapsed
            };
            let (nx, ny, next_yaw) =
                braking_arc_pose(body_pos, body_yaw, body_cos, body_sin, vx, vy, wz, time);
            let step_xy = (nx - prev_pos[0]).hypot(ny - prev_pos[1]);
            let step_fwd = (nx - prev_pos[0]) * prev_yaw.cos()
                + (ny - prev_pos[1]) * prev_yaw.sin();
            let (next_pos, cur_pitch, cur_roll) = match self.query_4wheel_support_pitched(
                [nx, ny],
                next_yaw,
                prev_pos[2],
                prev_pitch,
            ) {
                SupportQuery::Supported(sp) => {
                    prev_pitch = sp.pitch;
                    if last_supported {
                        supported_dist += step_xy;
                    } else {
                        supported_dist = 0.0;
                    }
                    last_supported = true;
                    unobs_dist = 0.0;
                    unobs_dz = 0.0;
                    blocked_origin = None;
                    ([nx, ny, sp.base_z], sp.pitch, sp.roll)
                }
                SupportQuery::Unobserved => {
                    if blocked_origin.is_some() {
                        return (1, i32::from(dyn_hit));
                    }
                    last_supported = false;
                    supported_dist = 0.0;
                    let rising_ahead = if prev_pitch <= 0.16 && step_fwd > 0.0 && unobs_dist < bridge_m {
                        let scan_dist = (profile.wheelbase_half_m + 0.45).min(1.15);
                        self.rising_tread_ahead(prev_pos, next_yaw, prev_pitch, scan_dist)
                    } else {
                        None
                    };
                    if let Some(rp) = rising_ahead {
                        if rp > prev_pitch {
                            prev_pitch = rp;
                        }
                    }
                    let nz = if unobs_dist < bridge_m && prev_pitch.abs() > 0.04 {
                        let raw_dz =
                            (step_fwd * prev_pitch.tan().clamp(-0.85, 0.85)).clamp(-0.10, 0.10);
                        let next_udz = (unobs_dz + raw_dz).clamp(-0.26, 0.26);
                        let z_next = prev_pos[2] + (next_udz - unobs_dz);
                        unobs_dz = next_udz;
                        z_next
                    } else {
                        prev_pos[2]
                    };
                    unobs_dist += step_xy;
                    let eff_pitch = if unobs_dist <= bridge_m {
                        prev_pitch
                    } else if unobs_dist <= 0.65 && prev_pitch.abs() > 0.20 {
                        0.75 * prev_pitch
                    } else {
                        0.0
                    };
                    ([nx, ny, nz], eff_pitch, 0.0)
                }
                SupportQuery::Blocked => {
                    let origin = match blocked_origin {
                        Some(o) => o,
                        None => {
                            if !last_supported
                                || supported_dist < res
                                || pinhole_used
                                || step_xy <= 1e-6
                            {
                                return (1, i32::from(dyn_hit));
                            }
                            let o = [nx, ny];
                            blocked_origin = Some(o);
                            pinhole_used = true;
                            o
                        }
                    };
                    if (nx - origin[0]).hypot(ny - origin[1]) > res + 1e-6 {
                        return (1, i32::from(dyn_hit));
                    }
                    let nz = if prev_pitch.abs() > 0.04 {
                        prev_pos[2]
                            + (step_fwd * prev_pitch.tan().clamp(-0.85, 0.85)).clamp(-0.10, 0.10)
                    } else {
                        prev_pos[2]
                    };
                    ([nx, ny, nz], prev_pitch, 0.0)
                }
            };
            if check_dyn
                && !dyn_hit
                && g.timed_prediction_intersects(
                    prev_pos, prev_yaw, next_pos, next_yaw, prev_time, elapsed,
                )
            {
                if !split_static_dyn {
                    return (0, 1);
                }
                dyn_hit = true;
            }
            let occ = self.full_body_occupancy_3d(next_pos, next_yaw, cur_pitch, cur_roll);
            if occ != 0 && (!start_departing || i == samples || elapsed > 0.70 * duration) {
                return (occ, i32::from(dyn_hit));
            }
            prev_pos = next_pos;
            prev_yaw = next_yaw;
            prev_time = elapsed;
        }
        if let Some(origin) = blocked_origin {
            // Confirm this was a <= 1-voxel noise pinhole (not the edge of a real cliff/void)
            // by verifying solid Supported ground immediately beyond the pinhole along motion.
            let span = (prev_pos[0] - origin[0]).hypot(prev_pos[1] - origin[1]);
            let rem = (res - span).max(0.0) + 0.5 * res;
            let (dx, dy) = (prev_pos[0] - body_pos[0], prev_pos[1] - body_pos[1]);
            let norm = dx.hypot(dy);
            if norm <= 1e-6 {
                return (1, i32::from(dyn_hit));
            }
            let px = prev_pos[0] + rem * (dx / norm);
            let py = prev_pos[1] + rem * (dy / norm);
            let pz_ref = if prev_pitch.abs() > 0.04 {
                let fwd = rem * ((dx / norm) * prev_yaw.cos() + (dy / norm) * prev_yaw.sin());
                prev_pos[2] + (fwd * prev_pitch.tan().clamp(-0.85, 0.85)).clamp(-0.15, 0.15)
            } else {
                prev_pos[2]
            };
            match self.query_4wheel_support_pitched([px, py], prev_yaw, pz_ref, prev_pitch) {
                SupportQuery::Supported(sp)
                    if self.full_body_occupancy_3d([px, py, sp.base_z], prev_yaw, sp.pitch, sp.roll)
                        == 0 => {}
                _ => return (1, i32::from(dyn_hit)),
            }
        }
        (0, i32::from(dyn_hit))
    }

    #[allow(clippy::too_many_arguments)]
    pub fn braking_scale_full_body(
        &self,
        body_pos: [f64; 3],
        body_yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> f64 {
        bisect_braking_scale(|s| {
            self.braking_occupancy_full_body(
                body_pos,
                body_yaw,
                pose_pitch,
                support_height_m,
                vx * s,
                vy * s,
                wz * s,
                reaction_s,
                linear_decel,
                yaw_decel,
            )
        })
    }

    /// Estimate climb/descent entry pitch from passable stepped terrain ahead so flat-floor
    /// stair approaches tilt the front cylinder onto step 1 instead of braking into risers.
    pub fn stair_entry_pitch(&self, pos: [f64; 3], heading: f64, support_height_m: f64) -> f64 {
        if !support_height_m.is_finite() || support_height_m <= 0.05 || !heading.is_finite() {
            return 0.0;
        }
        let (s, c) = heading.sin_cos();
        let mut z = pos[2];
        let mut max_span = 0.0_f64;
        for step in 1..=3 {
            let d = step as f64 * 0.25;
            let nz = self.follow_surface_z(
                pos[0] + d * c,
                pos[1] + d * s,
                z,
                support_height_m,
                0.22,
            );
            if (nz - z).abs() > 1e-4 {
                max_span = d;
            }
            z = nz;
        }
        let dz = z - pos[2];
        let max_pitch = self
            .grid
            .body_profile
            .map_or(0.65, |p| p.max_climb_pitch_rad.clamp(0.65, 0.78));
        if max_span > 0.0 && dz.abs() >= 0.09 {
            (dz / max_span).atan().clamp(-max_pitch, max_pitch)
        } else {
            0.0
        }
    }

    pub fn escape_clear(&self, pos: [f64; 3], yaw: f64, target_pos: [f64; 3]) -> bool {
        if !self.grid.valid() || !finite_vec3(pos) || !yaw.is_finite() || !finite_vec3(target_pos) {
            return false;
        }
        if self.prediction_intersects(pos, yaw, target_pos, yaw) {
            return false;
        }
        if self.cylinder_occupancy(target_pos, yaw) != 0 {
            return false;
        }
        if self.segment_inflated_occupancy(pos, yaw, target_pos, yaw) == 0 {
            if self.cylinder_occupancy(pos, yaw) == 0 {
                let dist = (target_pos[0] - pos[0]).hypot(target_pos[1] - pos[1]);
                let steps = ((dist / 0.20).ceil() as i32).max(1);
                for i in 1..steps {
                    let t = (i as f64) / (steps as f64);
                    let sample = [
                        pos[0] + t * (target_pos[0] - pos[0]),
                        pos[1] + t * (target_pos[1] - pos[1]),
                        pos[2] + t * (target_pos[2] - pos[2]),
                    ];
                    if self.cylinder_occupancy(sample, yaw) != 0 {
                        return false;
                    }
                }
            }
            return true;
        }
        self.boundary_departure_free(pos, yaw, target_pos)
    }

    fn follow_surface_endpoint(
        &self,
        pos: [f64; 3],
        target_xy: [f64; 2],
        support_height_m: f64,
    ) -> [f64; 3] {
        let dx = target_xy[0] - pos[0];
        let dy = target_xy[1] - pos[1];
        let dist = dx.hypot(dy);
        if dist <= 1e-6 {
            return [target_xy[0], target_xy[1], pos[2]];
        }
        let steps = ((dist / 0.15).ceil() as usize).max(1);
        let mut z = pos[2];
        for i in 1..=steps {
            let t = i as f64 / steps as f64;
            let raw_z = self.follow_surface_z(
                pos[0] + t * dx,
                pos[1] + t * dy,
                z,
                support_height_m,
                SURFACE_MAX_DZ_M,
            );
            let grade_bound = dist * t * 0.90 + 0.26;
            z = raw_z.clamp(pos[2] - grade_bound, pos[2] + grade_bound);
        }
        [target_xy[0], target_xy[1], z]
    }

    /// Ground-support check for short escape translations (`pos -> target`), shared by
    /// margin-escape braking, `teleop_avoid`, and `RotateRecovery`.
    /// Rejects confirmed lower drop-offs (`has_lower_surface_below`) and unobserved open cliffs
    /// (preventing cliff ratcheting), while tolerating low-obstacle sightline occlusion, single
    /// ring gaps (`dist_xy >= 0.30` with supported midpoint), and near-torso shadows bridged by
    /// observed same-level floor immediately beyond the shadow.
    pub fn escape_ground_supported(
        &self,
        pos: [f64; 3],
        target: [f64; 3],
        support_height_m: f64,
    ) -> bool {
        if !support_height_m.is_finite()
            || support_height_m <= 0.05
            || !self.has_ground_support(pos, support_height_m)
        {
            return true;
        }
        let dx = target[0] - pos[0];
        let dy = target[1] - pos[1];
        let dist_xy = dx.hypot(dy);
        if dist_xy <= 1e-6 {
            return true;
        }
        let steps = ((dist_xy / 0.15).ceil() as usize).max(1);
        let mut z = pos[2];
        for i in 1..=steps {
            let t = i as f64 / steps as f64;
            let sx = pos[0] + t * dx;
            let sy = pos[1] + t * dy;
            let raw_z = self.follow_surface_z(sx, sy, z, support_height_m, SURFACE_MAX_DZ_M);
            let grade_bound = dist_xy * t * 0.90 + 0.26;
            z = raw_z.clamp(pos[2] - grade_bound, pos[2] + grade_bound);
            let sample = [sx, sy, z];
            if self.has_lower_surface_below(sample, support_height_m, 0.25) {
                return false;
            }
            if dist_xy > 0.45
                && i < steps
                && !self.has_ground_support(sample, support_height_m)
                && !self.ray_occluded(pos, sample, support_height_m)
            {
                return false;
            }
        }
        let terrain_target = [target[0], target[1], z];
        if self.has_ground_support(terrain_target, support_height_m)
            || self.ray_occluded(pos, terrain_target, support_height_m)
        {
            return true;
        }
        if dist_xy > 0.45 {
            return false;
        }
        if dist_xy >= 0.30 {
            // Place the ring-gap midpoint at least 0.20 m past `pos` so `has_ground_support`'s
            // +-0.15 m window cannot re-sample floor directly under `pos` over an open rear ledge.
            let t_mid = (0.20 / dist_xy).max(0.5);
            let mid = [
                pos[0] + t_mid * dx,
                pos[1] + t_mid * dy,
                pos[2] + t_mid * (terrain_target[2] - pos[2]),
            ];
            if self.has_ground_support(mid, support_height_m) {
                return true;
            }
        }
        let ux = dx / dist_xy;
        let uy = dy / dist_xy;
        let far_dists = [(dist_xy + 0.30).max(0.45), (dist_xy + 0.50).max(0.65)];
        for d in far_dists {
            let far = [pos[0] + d * ux, pos[1] + d * uy, terrain_target[2]];
            if self.has_ground_support(far, support_height_m) {
                return true;
            }
        }
        false
    }

    fn has_layer_support_near(
        &self,
        pos: [f64; 3],
        support_height_m: f64,
        xy_pad: f64,
        dz_m: f64,
    ) -> bool {
        let g = self.grid;
        if !g.valid() || !finite_vec3(pos) || g.size_x <= 0 || g.size_y <= 0 || g.size_z <= 0 {
            return false;
        }
        let gp = g.to_grid_point(pos);
        let sx = g.size_x as usize;
        let sy = g.size_y as usize;
        let sz = g.size_z as usize;
        let ix0 = g.axes[0].index(gp[0] - xy_pad).max(0);
        let ix1 = g.axes[0].index(gp[0] + xy_pad).min(sx as i64 - 1);
        let iy0 = g.axes[1].index(gp[1] - xy_pad).max(0);
        let iy1 = g.axes[1].index(gp[1] + xy_pad).min(sy as i64 - 1);
        let floor_z = gp[2] - support_height_m;
        let iz0 = g.axes[2].index(floor_z - dz_m).max(0);
        let iz1 = g.axes[2].index(floor_z + dz_m).min(sz as i64 - 1);
        if ix0 > ix1 || iy0 > iy1 || iz0 > iz1 {
            return false;
        }
        let plane = sx * sy;
        if sz <= 128 {
            for iy in (iy0 as usize)..=(iy1 as usize) {
                let row = iy * sx;
                for ix in (ix0 as usize)..=(ix1 as usize) {
                    if self.col_support_mask(row + ix, plane, iz0 as usize, iz1 as usize) != 0 {
                        return true;
                    }
                }
            }
            return false;
        }
        for iz in (iz0 as usize)..=(iz1 as usize) {
            let z_off = iz * plane;
            for iy in (iy0 as usize)..=(iy1 as usize) {
                let row_off = z_off + iy * sx;
                for ix in (ix0 as usize)..=(ix1 as usize) {
                    let lin = row_off + ix;
                    if (self.support_bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// Verifies a Mid-360 downward blind-cone shadow (`<= 1.75 m`) between supported footing
    /// under `pos` and a continuous same-level landing beyond the cone, strictly rejecting
    /// drop-off air, lower pit surfaces, intervening obstacles, and synthetic `kf == 0` voids.
    #[allow(clippy::too_many_arguments)]
    fn blind_cone_bridge_supported(
        &self,
        pos: [f64; 3],
        u_xy: [f64; 2],
        yaw_cs: [f64; 2],
        cur_z: f64,
        dist: f64,
        tr: f64,
        lat_pad: f64,
        support_height_m: f64,
        step_dz: f64,
    ) -> bool {
        let g = self.grid;
        let has_kf = self.support_cache.filter(|c| c.is_valid_for(g)).map_or_else(
            || self.known_free_bits.len().saturating_mul(8) >= g.cell_count,
            |c| c.has_kf,
        );
        if !has_kf {
            return false;
        }
        let sx = g.size_x as usize;
        let sy_u = g.size_y as usize;
        let sz = g.size_z as usize;
        let plane = sx * sy_u;
        let res = g.effective_resolution();
        let slab_tol = (res * 1.5).max(0.12);
        let [ux, uy] = u_xy;
        let [cy, sy] = yaw_cs;
        let gp0 = g.to_grid_point([pos[0], pos[1], cur_z]);
        let floor_z = gp0[2] - support_height_m;
        let col_at = |x: f64, y: f64| -> Option<usize> {
            let gp = g.to_grid_point([x, y, cur_z]);
            let ix = g.axes[0].index(gp[0]);
            let iy = g.axes[1].index(gp[1]);
            if ix < 0 || ix >= sx as i64 || iy < 0 || iy >= sy_u as i64 {
                None
            } else {
                Some((iy as usize) * sx + (ix as usize))
            }
        };
        let on_elevated_slab = [
            [pos[0], pos[1]],
            [pos[0] - tr * sy, pos[1] + tr * cy],
            [pos[0] + tr * sy, pos[1] - tr * cy],
        ]
        .into_iter()
        .filter_map(|p| col_at(p[0], p[1]))
        .any(|c| self.col_known_free_count(c, floor_z - step_dz - 0.35, floor_z - slab_tol) >= 2);
        let has_drop_kf = |col: usize| -> bool {
            if on_elevated_slab {
                self.col_has_known_free(col, floor_z - 0.45 * res, floor_z + 0.45 * res)
            } else {
                self.col_has_known_free(col, floor_z - step_dz - 0.60, floor_z - slab_tol)
            }
        };
        let has_meas = self.bits.measured.len().saturating_mul(8) >= g.cell_count;
        let has_lower_pit = |col: usize| -> bool {
            if on_elevated_slab {
                return false;
            }
            let raw_lo = g.axes[2].index(floor_z - 1.50);
            let raw_hi = g.axes[2].index(floor_z - step_dz - 0.04);
            if raw_hi < 0 || raw_lo >= sz as i64 || raw_lo > raw_hi {
                return false;
            }
            let lo = raw_lo.clamp(0, sz as i64 - 1) as usize;
            let hi = raw_hi.clamp(0, sz as i64 - 1) as usize;
            if sz <= 128 && self.col_support_mask(col, plane, lo, hi) != 0 {
                return true;
            }
            for iz in lo..=hi {
                let lin = iz * plane + col;
                if sz > 128 && (self.support_bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                    return true;
                }
                if has_meas && ScanGrid::measured_linear(self.bits.measured, lin) {
                    return true;
                }
            }
            false
        };
        let has_body_obs = |col: usize| -> bool {
            let raw_lo = g.axes[2].index(floor_z + 0.16);
            let raw_hi = g.axes[2].index(gp0[2] + 0.30);
            if raw_hi < 0 || raw_lo >= sz as i64 || raw_lo > raw_hi {
                return false;
            }
            let lo = raw_lo.clamp(0, sz as i64 - 1) as usize;
            let hi = raw_hi.clamp(0, sz as i64 - 1) as usize;
            if sz <= 128 && self.obstacle_z_cols.len() >= plane {
                return (self.obstacle_z_cols[col] & z_range_mask_u128(lo, hi)) != 0;
            }
            for iz in lo..=hi {
                let lin = iz * plane + col;
                if (self.obstacle_bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                    return true;
                }
            }
            false
        };

        let step_d = res.min(0.10);
        let mut gap_air_hits = 0usize;
        let mut d = dist + step_d;
        while d <= 1.75 + 1e-6 {
            let fx = pos[0] + d * ux;
            let fy = pos[1] + d * uy;
            let left = [fx - tr * sy, fy + tr * cy, cur_z];
            let mid = [fx, fy, cur_z];
            let right = [fx + tr * sy, fy - tr * cy, cur_z];
            let (Some(cl), Some(cm), Some(cr)) = (
                col_at(left[0], left[1]),
                col_at(mid[0], mid[1]),
                col_at(right[0], right[1]),
            ) else {
                return false;
            };
            if has_drop_kf(cl)
                || has_drop_kf(cm)
                || has_drop_kf(cr)
                || has_lower_pit(cl)
                || has_lower_pit(cm)
                || has_lower_pit(cr)
                || has_body_obs(cl)
                || has_body_obs(cm)
                || has_body_obs(cr)
            {
                return false;
            }
            if self.col_has_known_free(cm, floor_z + 0.08, gp0[2] + 0.35) {
                gap_air_hits += 1;
            }
            if gap_air_hits >= 2
                && self.has_layer_support_near(left, support_height_m, lat_pad, step_dz)
                && self.has_layer_support_near(right, support_height_m, lat_pad, step_dz)
            {
                let fx2 = pos[0] + (d + 0.16) * ux;
                let fy2 = pos[1] + (d + 0.16) * uy;
                let left2 = [fx2 - tr * sy, fy2 + tr * cy, cur_z];
                let right2 = [fx2 + tr * sy, fy2 - tr * cy, cur_z];
                if self.has_layer_support_near(left2, support_height_m, lat_pad, step_dz)
                    && self.has_layer_support_near(right2, support_height_m, lat_pad, step_dz)
                {
                    return true;
                }
            }
            d += step_d;
        }
        false
    }

    /// 3D terrain-aware escape-translation clearance plus OBB corner sweep and
    /// ground-support verification along the escape segment and at `target`.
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
        if !support_height_m.is_finite() || support_height_m <= 0.05 {
            return self.escape_clear(pos, yaw, target)
                && self.box_sweep_clear(pos, yaw, target, yaw);
        }
        if let Some(profile) = self.grid.body_profile().filter(|_| self.has_surface_layers()) {
            let dx = target[0] - pos[0];
            let dy = target[1] - pos[1];
            let dist = dx.hypot(dy);
            let steps = ((dist / 0.10).ceil() as i32).max(1);
            let start_q = self.query_4wheel_support_pitched([pos[0], pos[1]], yaw, pos[2], 0.0);
            let (start_z, start_pitch, start_roll) = match start_q {
                SupportQuery::Supported(s) => (s.base_z, s.pitch, s.roll),
                _ => (pos[2], 0.0, 0.0),
            };
            let mut cur_z = start_z;
            let mut cur_pitch = start_pitch;
            let mut cur_roll = start_roll;
            // Mirror `control.rs::try_recovery_margin_escape` and `teleop_avoid.rs`:
            // when `pos` itself already overlaps an obstacle (`start_in_collision`),
            // allow short (`<= 0.50 m`) boundary departure out of the initial overlap
            // before `t = 0.70`, while still requiring support on every step and zero
            // occupancy from `t = 0.70` through `target`.
            let start_departing = self.grid.allow_boundary_departure
                && dist <= 0.50 + 1e-6
                && self.full_body_occupancy_3d(
                    [pos[0], pos[1], start_z],
                    yaw,
                    start_pitch,
                    start_roll,
                ) != 0;
            let mut end_supported = false;
            let mut unobs_run = 0i32;
            let mut max_unobs_run = 0i32;
            for i in 1..=steps {
                let t = (i as f64) / (steps as f64);
                let sx = pos[0] + t * dx;
                let sy = pos[1] + t * dy;
                match self.query_4wheel_support_pitched([sx, sy], yaw, cur_z, cur_pitch) {
                    SupportQuery::Supported(sp) => {
                        cur_z = sp.base_z;
                        cur_pitch = sp.pitch;
                        cur_roll = sp.roll;
                        unobs_run = 0;
                        if i == steps {
                            end_supported = true;
                        }
                    }
                    SupportQuery::Unobserved => {
                        unobs_run += 1;
                        max_unobs_run = max_unobs_run.max(unobs_run);
                    }
                    SupportQuery::Blocked => return false,
                }
                if (!start_departing || t >= 0.70 - 1e-6)
                    && self.full_body_occupancy_3d([sx, sy, cur_z], yaw, cur_pitch, cur_roll) != 0
                {
                    return false;
                }
            }
            if start_departing {
                let mx = pos[0] + 0.70 * dx;
                let my = pos[1] + 0.70 * dy;
                let mz_ref = start_z + 0.70 * (cur_z - start_z);
                let (mz, mp, mr) =
                    match self.query_4wheel_support_pitched([mx, my], yaw, mz_ref, cur_pitch) {
                        SupportQuery::Supported(sp) => (sp.base_z, sp.pitch, sp.roll),
                        SupportQuery::Unobserved => (mz_ref, 0.0, 0.0),
                        SupportQuery::Blocked => return false,
                    };
                if self.full_body_occupancy_3d([mx, my, mz], yaw, mp, mr) != 0 {
                    return false;
                }
            }
            let start_pos = [pos[0], pos[1], start_z];
            let end_pos = [target[0], target[1], cur_z];
            if self.grid.no_go_sweep(start_pos, yaw, end_pos, yaw) {
                return false;
            }
            if !self.grid.predictions.is_empty() {
                let s_dz = self.grid.cylinder_offset * start_pitch.sin();
                let e_dz = self.grid.cylinder_offset * cur_pitch.sin();
                if self.grid.prediction_intersects_pitched(
                    start_pos,
                    yaw,
                    [start_z - s_dz, start_z + s_dz],
                    end_pos,
                    yaw,
                    [cur_z - e_dz, cur_z + e_dz],
                ) {
                    return false;
                }
            }
            if dist <= 1e-6 {
                return true;
            }
            let step_dz = profile.max_step_height_m.max(0.25);
            let step_len = dist / (steps as f64);
            if end_supported {
                return (max_unobs_run as f64) * step_len <= 0.45 + 1e-6;
            }
            // Synthetic obstacle-only grids without classified floor under the robot
            // footprint keep obstacle-only clearance; real scenes with floor under `pos`
            // reject unobserved cliffs unless a short (<= 0.45 m) near-torso shadow is
            // bridged on both wheel tracks by same-level support immediately beyond `target`.
            let (sy, cy) = yaw.sin_cos();
            let wb = profile.wheelbase_half_m.max(0.15);
            let tr = profile.track_half_m.max(0.10);
            let start_has_floor = matches!(start_q, SupportQuery::Supported(_))
                || self.has_layer_support_near(pos, support_height_m, 0.15, step_dz)
                || [(wb, tr), (wb, -tr), (-wb, tr), (-wb, -tr)]
                    .into_iter()
                    .any(|(ox, oy)| {
                        self.has_layer_support_near(
                            [pos[0] + ox * cy - oy * sy, pos[1] + ox * sy + oy * cy, pos[2]],
                            support_height_m,
                            0.10,
                            step_dz,
                        )
                    });
            if !start_has_floor {
                return true;
            }
            if dist > 0.45 {
                return false;
            }
            let ux = dx / dist;
            let uy = dy / dist;
            let lat_pad = self.grid.resolution.max(0.05);
            for d in [
                dist + 0.12,
                dist + 0.24,
                (dist + 0.36).max(0.45),
                (dist + 0.48).max(0.56),
                (dist + 0.60).max(0.65),
            ] {
                let fx = pos[0] + d * ux;
                let fy = pos[1] + d * uy;
                let left = [fx - tr * sy, fy + tr * cy, cur_z];
                let right = [fx + tr * sy, fy - tr * cy, cur_z];
                if self.has_layer_support_near(left, support_height_m, lat_pad, step_dz)
                    && self.has_layer_support_near(right, support_height_m, lat_pad, step_dz)
                {
                    return true;
                }
            }
            return self.blind_cone_bridge_supported(
                pos,
                [ux, uy],
                [cy, sy],
                cur_z,
                dist,
                tr,
                lat_pad,
                support_height_m,
                step_dz,
            );
        }
        if self.bits.measured.is_empty() {
            return self.escape_clear(pos, yaw, target)
                && self.box_sweep_clear(pos, yaw, target, yaw);
        }
        let terrain_target =
            self.follow_surface_endpoint(pos, [target[0], target[1]], support_height_m);
        if self.prediction_intersects_surface(pos, yaw, terrain_target, yaw, 0.0, support_height_m)
            || self.grid.no_go_sweep(pos, yaw, terrain_target, yaw)
            || self.surface_cylinder_occupancy_pitched(terrain_target, yaw, 0.0, support_height_m)
                != 0
            || !self.box_sweep_clear(pos, yaw, terrain_target, yaw)
        {
            return false;
        }
        if self.surface_cylinder_occupancy_pitched(pos, yaw, 0.0, support_height_m) == 0 {
            let dx = terrain_target[0] - pos[0];
            let dy = terrain_target[1] - pos[1];
            let dist = dx.hypot(dy);
            let steps = ((dist / 0.15).ceil() as usize).max(1);
            let mut z = pos[2];
            for i in 1..steps {
                let t = i as f64 / steps as f64;
                let sx = pos[0] + t * dx;
                let sy = pos[1] + t * dy;
                let raw_z = self.follow_surface_z(sx, sy, z, support_height_m, SURFACE_MAX_DZ_M);
                let grade_bound = dist * t * 0.90 + 0.26;
                z = raw_z.clamp(pos[2] - grade_bound, pos[2] + grade_bound);
                if self.surface_cylinder_occupancy_pitched(
                    [sx, sy, z],
                    yaw,
                    0.0,
                    support_height_m,
                ) != 0
                {
                    return false;
                }
            }
        } else if !self.boundary_departure_free_surface(
            pos,
            yaw,
            0.0,
            support_height_m,
            terrain_target,
        ) {
            return false;
        }
        self.escape_ground_supported(pos, terrain_target, support_height_m)
    }

    /// A buffer exit may clear the starting overlap, but must retain floor support.
    pub fn supported_departure(
        &self,
        pos: [f64; 3],
        yaw: f64,
        _pitch: f64,
        target: [f64; 3],
        support_height_m: f64,
    ) -> bool {
        self.boundary_departure_free(pos, yaw, target)
            && self.translation_supported(pos, target, support_height_m)
    }

    pub fn translation_supported(
        &self,
        pos: [f64; 3],
        target: [f64; 3],
        support_height_m: f64,
    ) -> bool {
        if !support_height_m.is_finite()
            || support_height_m <= 0.05
            || !self.has_ground_support(pos, support_height_m)
        {
            return true;
        }
        if !self.has_ground_support(target, support_height_m) {
            return false;
        }
        let dist = (target[0] - pos[0]).hypot(target[1] - pos[1]);
        let steps = ((dist / 0.15).ceil() as i32).max(1);
        for i in 1..steps {
            let t = (i as f64) / (steps as f64);
            let sample = [
                pos[0] + t * (target[0] - pos[0]),
                pos[1] + t * (target[1] - pos[1]),
                pos[2] + t * (target[2] - pos[2]),
            ];
            if !self.has_ground_support(sample, support_height_m) {
                return false;
            }
        }
        true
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
        if !self.grid.valid() || !finite_vec3(robot_pos) || count < 2 {
            return None;
        }
        let pt = |idx: usize| -> [f64; 3] {
            [route_xyz[idx * 3], route_xyz[idx * 3 + 1], route_xyz[idx * 3 + 2]]
        };
        let mut best_seg = 0usize;
        let mut best_t = 0.0_f64;
        let mut best_dist_sq = f64::INFINITY;
        for seg in 0..(count - 1) {
            let a = pt(seg);
            let b = pt(seg + 1);
            if !finite_vec3(a) || !finite_vec3(b) {
                continue;
            }
            let (abx, aby, abz) = (b[0] - a[0], b[1] - a[1], b[2] - a[2]);
            let len_sq = abx * abx + aby * aby + abz * abz;
            let t = if len_sq > 1e-12 {
                (((robot_pos[0] - a[0]) * abx
                    + (robot_pos[1] - a[1]) * aby
                    + (robot_pos[2] - a[2]) * abz)
                    / len_sq)
                    .clamp(0.0, 1.0)
            } else {
                0.0
            };
            let px = a[0] + t * abx - robot_pos[0];
            let py = a[1] + t * aby - robot_pos[1];
            let pz = a[2] + t * abz - robot_pos[2];
            let d_sq = px * px + py * py + pz * pz;
            if d_sq < best_dist_sq {
                best_dist_sq = d_sq;
                best_seg = seg;
                best_t = t;
            }
        }
        if !best_dist_sq.is_finite() {
            return None;
        }
        let step = if voxel_resolution.is_finite() {
            voxel_resolution.max(0.1)
        } else {
            0.1
        };
        const MIN_RADIUS_M: f64 = 0.3;
        const MAX_RADIUS_M: f64 = 1.5;
        const MAX_CLUSTER_SPAN_M: f64 = 3.0;
        let mut first_blocked: Option<[f64; 3]> = None;
        let mut last_blocked = [0.0; 3];
        let make_span = |first: [f64; 3], last: [f64; 3]| -> ([f64; 3], f64) {
            let span = (last[0] - first[0]).hypot(last[1] - first[1]);
            (
                [
                    0.5 * (first[0] + last[0]),
                    0.5 * (first[1] + last[1]),
                    0.5 * (first[2] + last[2]),
                ],
                (0.5 * span + MIN_RADIUS_M).clamp(MIN_RADIUS_M, MAX_RADIUS_M),
            )
        };

        // Twin cylinders sit at horizontal offset `cylinder_offset`, so vertical offset along the
        // route polyline is `offset * (dz / xy_len)` (capped at 0.75 ~ 36.9 deg grade).
        let seg_slope_tan = |seg_idx: usize| -> f64 {
            let a = pt(seg_idx);
            let b = pt(seg_idx + 1);
            if !finite_vec3(a) || !finite_vec3(b) {
                return 0.0;
            }
            let dz = b[2] - a[2];
            if dz.abs() <= 1e-4 {
                return 0.0;
            }
            let xy_len = (b[0] - a[0]).hypot(b[1] - a[1]);
            if xy_len <= 1e-9 {
                0.0
            } else {
                (dz / xy_len).clamp(-0.75, 0.75)
            }
        };

        let mut prev = {
            let a = pt(best_seg);
            let b = pt(best_seg + 1);
            [
                a[0] + best_t * (b[0] - a[0]),
                a[1] + best_t * (b[1] - a[1]),
                a[2] + best_t * (b[2] - a[2]),
            ]
        };
        for seg in best_seg..(count - 1) {
            let a = pt(seg);
            let b = pt(seg + 1);
            if !finite_vec3(a) || !finite_vec3(b) {
                continue;
            }
            let full_xy = (b[0] - a[0]).hypot(b[1] - a[1]);
            let seg_start = if seg == best_seg { prev } else { a };
            let start_s = if seg == best_seg { best_t * full_xy } else { 0.0 };
            if seg != best_seg {
                prev = a;
            }
            let (dx, dy, dz) = (b[0] - seg_start[0], b[1] - seg_start[1], b[2] - seg_start[2]);
            let len = (dx * dx + dy * dy + dz * dz).sqrt();
            if len <= 1e-9 {
                continue;
            }
            let seg_xy = dx.hypot(dy);
            let yaw = dy.atan2(dx);
            let seg_dir = |seg_idx: usize| -> Option<[f64; 2]> {
                let sa = pt(seg_idx);
                let sb = pt(seg_idx + 1);
                if !finite_vec3(sa) || !finite_vec3(sb) {
                    return None;
                }
                let l = (sb[0] - sa[0]).hypot(sb[1] - sa[1]);
                (l > 1e-6).then_some([(sb[0] - sa[0]) / l, (sb[1] - sa[1]) / l])
            };
            let cur_dir = seg_dir(seg);
            let aligned_with = |other_idx: Option<usize>| -> bool {
                match (cur_dir, other_idx.and_then(seg_dir)) {
                    (Some(d0), Some(d1)) => d0[0] * d1[0] + d0[1] * d1[1] > 0.5,
                    _ => false,
                }
            };
            let cur_slope = seg_slope_tan(seg);
            let eff_prev_slope = if seg > 0 && aligned_with(Some(seg - 1)) {
                seg_slope_tan(seg - 1)
            } else {
                0.0
            };
            let eff_next_slope = if seg + 1 < count - 1 && aligned_with(Some(seg + 1)) {
                seg_slope_tan(seg + 1)
            } else {
                0.0
            };
            let off = self.grid.cylinder_offset;
            let lookahead = off + self.grid.cylinder_radius;
            let slope_dz = |s_xy: f64| -> (f64, f64) {
                let rem_fwd = (full_xy - s_xy).max(0.0);
                let mut raw_fwd =
                    off.min(rem_fwd) * cur_slope + (off - rem_fwd).max(0.0) * eff_next_slope;
                // Keep front cylinder at upper-landing height while center is still on the flat
                // crest before descending stairs so it clears the crest edge's horizontal inflation.
                if cur_slope >= -1e-4 && eff_next_slope < 0.0 {
                    raw_fwd = raw_fwd.max(0.0);
                }
                let rem_back = s_xy.max(0.0);
                let raw_back =
                    -(off.min(rem_back) * cur_slope + (off - rem_back).max(0.0) * eff_prev_slope);
                // Vertical cylinder inflation smears higher treads horizontally across both cylinders'
                // uphill rims on stairs; apply a small slope-scaled allowance (zero on flat ground).
                let fwd_slope = if rem_fwd < lookahead
                    && eff_next_slope > 0.0
                    && eff_next_slope > cur_slope.abs()
                {
                    eff_next_slope
                } else if rem_fwd < off && eff_next_slope.abs() > cur_slope.abs() {
                    eff_next_slope.abs()
                } else {
                    cur_slope.abs()
                };
                let back_slope = if rem_back < off && eff_prev_slope.abs() > cur_slope.abs() {
                    eff_prev_slope.abs()
                } else {
                    cur_slope.abs()
                };
                (
                    raw_fwd + (0.10 * fwd_slope).min(0.06),
                    raw_back + (0.10 * back_slope).min(0.06),
                )
            };
            let samples = ((len / step).ceil() as i32).max(1);
            let mut prev_s = start_s;
            for k in 1..=samples {
                let t = (k as f64) / (samples as f64);
                let next_s = start_s + t * seg_xy;
                let next = [
                    seg_start[0] + t * dx,
                    seg_start[1] + t * dy,
                    seg_start[2] + t * dz,
                ];
                let (p_dz_f, p_dz_b) = slope_dz(prev_s);
                let (n_dz_f, n_dz_b) = slope_dz(next_s);
                let has_slope_pitch = p_dz_f.abs() > 1e-6
                    || p_dz_b.abs() > 1e-6
                    || n_dz_f.abs() > 1e-6
                    || n_dz_b.abs() > 1e-6;
                // Static-only check (includes no_go_sweep, excludes transient dynamic predictions).
                let has_layers = self.has_surface_layers();
                let state = if has_layers && self.grid.body_profile.is_some() {
                    if self.grid.no_go_sweep(prev, yaw, next, yaw) {
                        1
                    } else if !self.grid.check_obstacle {
                        0
                    } else {
                        let rem_fwd = (full_xy - next_s).max(0.0);
                        let raw_fwd = off.min(rem_fwd) * cur_slope
                            + (off - rem_fwd).max(0.0) * eff_next_slope;
                        let rem_back = next_s.max(0.0);
                        let raw_back = -(off.min(rem_back) * cur_slope
                            + (off - rem_back).max(0.0) * eff_prev_slope);
                        let seg_pitch = if off > 1e-6 {
                            ((raw_fwd - raw_back) / (2.0 * off)).atan().clamp(-0.75, 0.75)
                        } else {
                            cur_slope.atan().clamp(-0.75, 0.75)
                        };
                        let (pz, pp, pr) = match self.query_4wheel_support_pitched(
                            [next[0], next[1]],
                            yaw,
                            next[2],
                            seg_pitch,
                        ) {
                            SupportQuery::Supported(sp) => (sp.base_z, sp.pitch, sp.roll),
                            _ => (next[2], seg_pitch, 0.0),
                        };
                        self.full_body_occupancy_3d([next[0], next[1], pz], yaw, pp, pr)
                    }
                } else {
                    let check_bits = if has_layers {
                        ScanBitmaps {
                            inflated: self.obstacle_bits,
                            measured: self.bits.measured,
                        }
                    } else {
                        self.bits
                    };
                    if has_slope_pitch {
                        if self.grid.no_go_sweep(prev, yaw, next, yaw) {
                            1
                        } else if !self.grid.check_obstacle {
                            0
                        } else {
                            let gy = yaw + self.grid.grid_from_planning_yaw;
                            let ox = off * gy.cos();
                            let oy = off * gy.sin();
                            let pg = self.grid.to_grid_point(prev);
                            let ng = self.grid.to_grid_point(next);
                            let f_state = self.grid.occupied_grid_segment(
                                check_bits,
                                [pg[0] + ox, pg[1] + oy, pg[2] + p_dz_f],
                                [ng[0] + ox, ng[1] + oy, ng[2] + n_dz_f],
                                false,
                            );
                            if f_state != 0 {
                                f_state
                            } else {
                                self.grid.occupied_grid_segment(
                                    check_bits,
                                    [pg[0] - ox, pg[1] - oy, pg[2] + p_dz_b],
                                    [ng[0] - ox, ng[1] - oy, ng[2] + n_dz_b],
                                    false,
                                )
                            }
                        }
                    } else {
                        self.grid
                            .measured_segment_occupancy(check_bits, prev, yaw, next, yaw)
                    }
                };
                if state < 0 {
                    return first_blocked.map(|first| make_span(first, last_blocked));
                }
                if state > 0 {
                    if first_blocked.is_none() {
                        first_blocked = Some(next);
                    }
                    last_blocked = next;
                    if let Some(first) = first_blocked {
                        if (last_blocked[0] - first[0]).hypot(last_blocked[1] - first[1])
                            >= MAX_CLUSTER_SPAN_M
                        {
                            return Some(make_span(first, last_blocked));
                        }
                    }
                } else if let Some(first) = first_blocked {
                    return Some(make_span(first, last_blocked));
                }
                prev = next;
                prev_s = next_s;
            }
        }
        first_blocked.map(|first| make_span(first, last_blocked))
    }
}
