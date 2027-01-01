//! Zero-copy borrowed 3D ScanGridView: support queries, stair pitch, and full-body collision.

use super::*;

#[derive(Clone, Copy)]
pub struct ScanGridView<'a> {
    pub grid: &'a ScanGrid,
    pub bits: ScanBitmaps<'a>,
    pub support_bits: &'a [u8],
    pub obstacle_bits: &'a [u8],
    pub known_free_bits: &'a [u8],
    pub support_z_cols: &'a [u128],
    pub obstacle_z_cols: &'a [u128],
    pub support_cache: Option<&'a SupportSurfaceCache>,
    pub hit_bounds_override: Option<&'a NavTerrain>,
}

impl<'a> ScanGridView<'a> {
    #[inline]
    pub fn with_hit_bounds(mut self, bounds: &'a NavTerrain) -> Self {
        self.hit_bounds_override = Some(bounds);
        self
    }

    #[inline]
    pub fn hit_bounds(&self) -> Option<&NavTerrain> {
        self.hit_bounds_override.or_else(|| self.grid.hit_bounds())
    }

    #[inline]
    pub fn with_surface_layers(
        mut self,
        support_bits: &'a [u8],
        obstacle_bits: &'a [u8],
        known_free_bits: &'a [u8],
    ) -> Self {
        self.support_bits = support_bits;
        self.obstacle_bits = obstacle_bits;
        self.known_free_bits = known_free_bits;
        self
    }

    #[inline]
    pub fn with_surface_layer_cols(
        mut self,
        support_z_cols: &'a [u128],
        obstacle_z_cols: &'a [u128],
    ) -> Self {
        self.support_z_cols = support_z_cols;
        self.obstacle_z_cols = obstacle_z_cols;
        self
    }

    #[inline]
    pub fn with_support_cache(mut self, cache: &'a SupportSurfaceCache) -> Self {
        self.support_cache = Some(cache);
        self
    }

    /// Zero-trig version of `has_step_deviation` accepting precomputed planning-frame `(cy, sy)`.
    #[inline]
    pub fn has_step_deviation_sc(
        &self,
        xy: [f64; 2],
        cy: f64,
        sy: f64,
        sp: SupportPose3d,
        ref_base_z: f64,
    ) -> bool {
        let res = self.grid.effective_resolution();
        let tr = self
            .grid
            .body_profile
            .map_or(0.20, |p| p.track_half_m.max(0.10));
        let (z_thr, ang_thr) = if res > 0.055 {
            (
                (res + 0.02).max(0.08),
                ((res / (2.0 * tr)).atan() + 0.02).clamp(0.14, 0.24),
            )
        } else {
            (0.08, 0.14)
        };
        if (sp.base_z - ref_base_z).abs() >= z_thr
            || sp.pitch.abs() >= ang_thr
            || sp.roll.abs() >= ang_thr
        {
            return true;
        }
        let Some(profile) = self.grid.body_profile else {
            return false;
        };
        let g = self.grid;
        let sx = g.size_x as usize;
        let sy_u = g.size_y as usize;
        let sz = g.size_z as usize;
        let plane = sx * sy_u;
        if sz == 0 || sz > 128 || self.support_z_cols.len() < plane {
            return false;
        }
        let gp = if g.gfp_identity {
            [xy[0], xy[1], ref_base_z]
        } else {
            g.to_grid_point([xy[0], xy[1], ref_base_z])
        };
        let floor_z = gp[2] - profile.support_height_m;
        let z_lo_r = g.axes[2].index(floor_z + 0.10);
        let z_hi_r = g.axes[2].index(floor_z + profile.max_step_height_m + 0.08);
        if z_hi_r < 0 || z_lo_r >= sz as i64 || z_lo_r > z_hi_r {
            return false;
        }
        let z_mask = z_range_mask_u128(
            z_lo_r.clamp(0, sz as i64 - 1) as usize,
            z_hi_r.clamp(0, sz as i64 - 1) as usize,
        );
        let (syaw, cyaw) = if g.gfp_identity {
            (sy, cy)
        } else {
            (
                sy * g.grid_from_planning_cos + cy * g.grid_from_planning_sin,
                cy * g.grid_from_planning_cos - sy * g.grid_from_planning_sin,
            )
        };
        let wb = profile.wheelbase_half_m.max(0.15);
        for ox in [0.0, wb, -wb] {
            let ix = g.axes[0].index(gp[0] + ox * cyaw);
            let iy = g.axes[1].index(gp[1] + ox * syaw);
            if ix >= 0
                && ix < sx as i64
                && iy >= 0
                && iy < sy_u as i64
                && (self.support_z_cols[(iy as usize) * sx + (ix as usize)] & z_mask) != 0
            {
                return true;
            }
        }
        false
    }

    /// True when 4-wheel support deviates from flat `ref_base_z` or an elevated step
    /// sits along the chassis centerline between left/right wheels.
    #[inline]
    pub fn has_step_deviation(
        &self,
        xy: [f64; 2],
        yaw: f64,
        sp: SupportPose3d,
        ref_base_z: f64,
    ) -> bool {
        let res = self.grid.effective_resolution();
        let tr = self
            .grid
            .body_profile
            .map_or(0.20, |p| p.track_half_m.max(0.10));
        let (z_thr, ang_thr) = if res > 0.055 {
            (
                (res + 0.02).max(0.08),
                ((res / (2.0 * tr)).atan() + 0.02).clamp(0.14, 0.24),
            )
        } else {
            (0.08, 0.14)
        };
        if (sp.base_z - ref_base_z).abs() >= z_thr
            || sp.pitch.abs() >= ang_thr
            || sp.roll.abs() >= ang_thr
        {
            return true;
        }
        let (sy, cy) = yaw.sin_cos();
        self.has_step_deviation_sc(xy, cy, sy, sp, ref_base_z)
    }

    #[inline]
    pub fn has_surface_layers(&self) -> bool {
        let req = self.grid.cell_count.div_ceil(8);
        req > 0 && self.support_bits.len() >= req && self.obstacle_bits.len() >= req
    }

    #[inline]
    pub fn cylinder_occupancy(&self, center: [f64; 3], yaw: f64) -> i32 {
        self.grid.cylinder_occupancy(self.bits, center, yaw)
    }

    #[inline]
    pub fn cylinder_occupancy_pitched(
        &self,
        center: [f64; 3],
        yaw: f64,
        cos_yaw: f64,
        sin_yaw: f64,
        z_half_delta: f64,
    ) -> i32 {
        self.grid
            .cylinder_occupancy_pitched(self.bits, center, yaw, cos_yaw, sin_yaw, z_half_delta)
    }

    #[inline]
    pub fn surface_cylinder_occupancy_pitched(
        &self,
        center: [f64; 3],
        yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
    ) -> i32 {
        self.grid.surface_cylinder_occupancy_pitched(
            self.bits,
            center,
            yaw,
            pose_pitch,
            support_height_m,
        )
    }

    #[inline]
    pub fn flat_occ_z_plane(&self, z_planning: f64) -> Option<usize> {
        self.grid.flat_occ_z_plane(self.bits, z_planning)
    }

    #[inline(always)]
    pub fn cylinder_occupancy_flat(
        &self,
        x: f64,
        y: f64,
        ox: f64,
        oy: f64,
        z_plane_off: usize,
    ) -> i32 {
        self.grid
            .cylinder_occupancy_flat(self.bits.inflated, x, y, ox, oy, z_plane_off)
    }

    #[inline]
    pub fn inflated_occupancy(&self, center: [f64; 3], yaw: f64) -> i32 {
        self.grid.inflated_occupancy(self.bits, center, yaw)
    }

    #[inline]
    pub fn inflate_occupancy_segment(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> i32 {
        self.grid
            .inflate_occupancy_segment(self.bits, start, start_yaw, end, end_yaw)
    }

    #[inline]
    pub fn segment_inflated_occupancy(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> i32 {
        self.grid
            .segment_inflated_occupancy(self.bits, start, start_yaw, end, end_yaw)
    }

    #[inline]
    pub fn prediction_intersects(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> bool {
        self.grid
            .prediction_intersects(start, start_yaw, end, end_yaw)
    }

    #[inline]
    pub fn prediction_intersects_surface(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
    ) -> bool {
        self.grid.prediction_intersects_surface(
            self.bits,
            start,
            start_yaw,
            end,
            end_yaw,
            pose_pitch,
            support_height_m,
        )
    }

    #[inline]
    pub fn cylinder_offset(&self) -> f64 {
        self.grid.cylinder_offset()
    }

    #[inline]
    pub fn boundary_departure_free(
        &self,
        start_pos: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
    ) -> bool {
        self.grid
            .boundary_departure_free(self.bits, start_pos, start_yaw, end)
    }

    #[inline]
    pub fn boundary_departure_free_surface(
        &self,
        start_pos: [f64; 3],
        start_yaw: f64,
        pitch: f64,
        support_height_m: f64,
        end: [f64; 3],
    ) -> bool {
        self.grid.boundary_departure_free_surface(
            self.bits,
            start_pos,
            start_yaw,
            pitch,
            support_height_m,
            end,
        )
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn braking_occupancy(
        &self,
        body_pos: [f64; 3],
        body_yaw: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> i32 {
        if self.has_surface_layers() {
            if let Some(bp) = self.grid.body_profile {
                return self.braking_occupancy_full_body(
                    body_pos,
                    body_yaw,
                    0.0,
                    bp.support_height_m,
                    vx,
                    vy,
                    wz,
                    reaction_s,
                    linear_decel,
                    yaw_decel,
                );
            }
        }
        self.grid.braking_occupancy(
            self.bits,
            body_pos,
            body_yaw,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
        )
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn braking_scale(
        &self,
        body_pos: [f64; 3],
        body_yaw: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> f64 {
        if self.has_surface_layers() {
            if let Some(bp) = self.grid.body_profile {
                return self.braking_scale_full_body(
                    body_pos,
                    body_yaw,
                    0.0,
                    bp.support_height_m,
                    vx,
                    vy,
                    wz,
                    reaction_s,
                    linear_decel,
                    yaw_decel,
                );
            }
        }
        self.grid.braking_scale(
            self.bits,
            body_pos,
            body_yaw,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
        )
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn braking_occupancy_pitched(
        &self,
        pos: [f64; 3],
        yaw: f64,
        pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> i32 {
        if !pitch.is_finite() {
            return -1;
        }
        if self.has_surface_layers() && self.grid.body_profile.is_some() {
            return self.braking_occupancy_full_body(
                pos,
                yaw,
                pitch,
                support_height_m,
                vx,
                vy,
                wz,
                reaction_s,
                linear_decel,
                yaw_decel,
            );
        }
        self.grid.braking_occupancy_pitched(
            self.bits,
            pos,
            yaw,
            pitch,
            support_height_m,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
        )
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn braking_occupancy_pitched_split(
        &self,
        pos: [f64; 3],
        yaw: f64,
        pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> (i32, i32) {
        if !pitch.is_finite() {
            return (-1, 0);
        }
        if self.has_surface_layers() && self.grid.body_profile.is_some() {
            return self.braking_occupancy_full_body_impl(
                pos,
                yaw,
                pitch,
                support_height_m,
                vx,
                vy,
                wz,
                reaction_s,
                linear_decel,
                yaw_decel,
                true,
            );
        }
        self.grid.braking_occupancy_pitched_split(
            self.bits,
            pos,
            yaw,
            pitch,
            support_height_m,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
        )
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn braking_scale_pitched(
        &self,
        pos: [f64; 3],
        yaw: f64,
        pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> f64 {
        if !pitch.is_finite() {
            return 0.0;
        }
        if self.has_surface_layers() && self.grid.body_profile.is_some() {
            return self.braking_scale_full_body(
                pos,
                yaw,
                pitch,
                support_height_m,
                vx,
                vy,
                wz,
                reaction_s,
                linear_decel,
                yaw_decel,
            );
        }
        self.grid.braking_scale_pitched(
            self.bits,
            pos,
            yaw,
            pitch,
            support_height_m,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
        )
    }

    /// An operator twist has no prevalidated path. Include the measured bumper
    /// sweep on level ground, and retain the terrain-following check on stairs.
    #[allow(clippy::too_many_arguments)]
    pub fn direct_braking_occupancy(
        &self,
        pos: [f64; 3],
        yaw: f64,
        pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> i32 {
        if self.has_surface_layers() && self.grid.body_profile.is_some() {
            return self.braking_occupancy_full_body(
                pos, yaw, pitch, support_height_m, vx, vy, wz, reaction_s, linear_decel, yaw_decel,
            );
        }
        if !pitch.is_finite() || pitch.abs() > 0.08 {
            return self.braking_occupancy_pitched(
                pos, yaw, pitch, support_height_m, vx, vy, wz, reaction_s, linear_decel, yaw_decel,
            );
        }
        self.grid.braking_occupancy_impl(
            self.bits, pos, yaw, self.grid.turn_box, vx, vy, wz, reaction_s, linear_decel,
            yaw_decel,
        )
    }

    /// Check the configured OBB footprint against measured 3D voxels and no-go regions.
    pub(super) fn box_sweep_clear(&self, pos: [f64; 3], yaw: f64, end: [f64; 3], end_yaw: f64) -> bool {
        let Some(obb) = self.grid.turn_box else {
            return true;
        };
        if !self.grid.check_obstacle && self.grid.no_go_boxes.is_empty() {
            return true;
        }
        if self.grid.check_obstacle && !self.grid.has_measured_storage(self.bits) {
            return false;
        }
        if self.grid.no_go_boxes.is_empty() && self.empty_sweep_volume(pos, end, obb) {
            return true;
        }
        self.grid
            .obb_sweep_occupancy(self.bits, obb, pos, yaw, end, end_yaw, self.hit_bounds())
            == 0
    }

    // Coarse AABB pre-check across all sampled orientations including half-step padding.
    pub(super) fn empty_sweep_volume(&self, pos: [f64; 3], end: [f64; 3], obb: ObbBox) -> bool {
        let g = self.grid;
        let a = g.to_grid_point(pos);
        let b = g.to_grid_point(end);
        let r = obb.sweep_radius() + BODY_SWEEP_SPACING_M;
        let pad = 0.5 * BODY_SWEEP_SPACING_M + CONTACT_EPSILON;
        let lo = [
            a[0].min(b[0]) - r,
            a[1].min(b[1]) - r,
            a[2].min(b[2]) + obb.center[2] - obb.half_size[2] - pad,
        ];
        let hi = [
            a[0].max(b[0]) + r,
            a[1].max(b[1]) + r,
            a[2].max(b[2]) + obb.center[2] + obb.half_size[2] + pad,
        ];
        let mut first = [0usize; 3];
        let mut last = [0usize; 3];
        let dims = [g.size_x as usize, g.size_y as usize, g.size_z as usize];
        for i in 0..3 {
            if lo[i] <= g.aabb_min[i] || hi[i] >= g.aabb_max[i] {
                return false;
            }
            first[i] = g.axes[i].index(lo[i]) as usize;
            last[i] = g.axes[i].index(hi[i]) as usize;
            if last[i] >= dims[i] || first[i] > last[i] {
                return false;
            }
        }
        for iz in first[2]..=last[2] {
            for iy in first[1]..=last[1] {
                let row = (iz * dims[1] + iy) * dims[0];
                let bytes = &self.bits.measured[(row + first[0]) / 8..=(row + last[0]) / 8];
                if bytes.iter().any(|&b| b != 0)
                    && (first[0]..=last[0])
                        .any(|x| ScanGrid::measured_linear(self.bits.measured, row + x))
                {
                    return false;
                }
            }
        }
        true
    }

    /// True when a symmetric platform turn box is attached (enables turn-shift & hit refinement).
    #[inline]
    pub fn has_turn_box(&self) -> bool {
        self.grid.turn_box.is_some_and(|b| !b.is_offset_xy())
    }

    /// 3D turn clearance check; uses classified 3D full-body obstacle layers when available so
    /// stair treads in `support_bits` never falsely block turns, falling back to raw twin-cylinder
    /// and box sweeps otherwise.
    pub fn turn_clear(&self, pos: [f64; 3], yaw: f64, target_yaw: f64) -> bool {
        self.turn_clear_horizon(pos, yaw, target_yaw, 0.0)
    }

    /// 3D turn clearance check with spatiotemporal dynamic prediction checking over
    /// `[0.0, duration_s.clamp(0.0, 2.0)]`. Skips prediction checks when none exist.
    pub fn turn_clear_horizon(
        &self,
        pos: [f64; 3],
        start_yaw: f64,
        end_yaw: f64,
        duration_s: f64,
    ) -> bool {
        if !self.grid.valid()
            || !finite_vec3(pos)
            || !start_yaw.is_finite()
            || !end_yaw.is_finite()
            || !duration_s.is_finite()
        {
            return false;
        }
        let end_t = duration_s.clamp(0.0, 2.0);
        let delta = normalize_angle(end_yaw - start_yaw);
        const MAX_SUBSTEP_RAD: f64 = 0.25;
        let steps = ((delta.abs() / MAX_SUBSTEP_RAD).ceil() as i32).max(1);
        let check_dyn = self.grid.check_obstacle && !self.grid.predictions.is_empty();
        if self.has_surface_layers() && self.grid.body_profile().is_some() {
            let (mut cur_z, mut cur_pitch, mut cur_roll) = match self
                .query_4wheel_support_pitched([pos[0], pos[1]], start_yaw, pos[2], 0.0)
            {
                SupportQuery::Supported(sp) => (sp.base_z, sp.pitch, sp.roll),
                _ => (pos[2], 0.0, 0.0),
            };
            let mut prev_z = cur_z;
            let mut prev_yaw = start_yaw;
            let mut prev_rf = [cur_z, cur_z];
            for i in 0..=steps {
                let sample_yaw = if i == steps {
                    end_yaw
                } else {
                    start_yaw + delta * (i as f64) / (steps as f64)
                };
                match self.query_4wheel_support_pitched(
                    [pos[0], pos[1]],
                    sample_yaw,
                    cur_z,
                    cur_pitch,
                ) {
                    SupportQuery::Supported(sp) => {
                        cur_z = sp.base_z;
                        cur_pitch = sp.pitch;
                        cur_roll = sp.roll;
                    }
                    SupportQuery::Unobserved => {}
                    SupportQuery::Blocked => return false,
                }
                let p = [pos[0], pos[1], cur_z];
                if self.full_body_occupancy_3d(p, sample_yaw, cur_pitch, cur_roll) != 0 {
                    return false;
                }
                if check_dyn {
                    let dz = self.grid.cylinder_offset * cur_pitch.sin();
                    let cur_rf = [cur_z - dz, cur_z + dz];
                    if i > 0 {
                        let t0 = end_t * ((i - 1) as f64) / (steps as f64);
                        let t1 = end_t * (i as f64) / (steps as f64);
                        if self.grid.timed_prediction_intersects_pitched(
                            [pos[0], pos[1], prev_z],
                            prev_yaw,
                            prev_rf,
                            p,
                            sample_yaw,
                            cur_rf,
                            t0,
                            t1,
                        ) {
                            return false;
                        }
                    }
                    prev_z = cur_z;
                    prev_yaw = sample_yaw;
                    prev_rf = cur_rf;
                }
            }
            return true;
        }
        let mut prev_yaw = start_yaw;
        for i in 1..=steps {
            let t0 = end_t * ((i - 1) as f64) / (steps as f64);
            let t1 = end_t * (i as f64) / (steps as f64);
            let next_yaw = if i == steps {
                end_yaw
            } else {
                start_yaw + delta * (i as f64) / (steps as f64)
            };
            if self
                .grid
                .measured_segment_occupancy(self.bits, pos, prev_yaw, pos, next_yaw)
                != 0
            {
                return false;
            }
            if check_dyn
                && self
                    .grid
                    .timed_prediction_intersects(pos, prev_yaw, pos, next_yaw, t0, t1)
            {
                return false;
            }
            prev_yaw = next_yaw;
        }
        self.box_sweep_clear(pos, start_yaw, pos, end_yaw)
    }

    /// Checks whether observed measured floor voxels exist beneath `(pos[0], pos[1])`
    /// (±0.15 m XY) within `[pos[2] - support_height_m - 0.25, pos[2] - support_height_m + 0.25]`.
    pub fn has_ground_support(&self, pos: [f64; 3], support_height_m: f64) -> bool {
        if !self.grid.valid()
            || !self.grid.collision_valid
            || !finite_vec3(pos)
            || !support_height_m.is_finite()
            || support_height_m <= 0.05
            || self.grid.size_x <= 0
            || self.grid.size_y <= 0
            || self.grid.size_z <= 0
            || self.bits.measured.is_empty()
        {
            return false;
        }
        let gp = self.grid.to_grid_point(pos);
        let ix0 = self.grid.axes[0].index(gp[0] - 0.15).max(0);
        let ix1 = self.grid.axes[0]
            .index(gp[0] + 0.15)
            .min(self.grid.size_x as i64 - 1);
        let iy0 = self.grid.axes[1].index(gp[1] - 0.15).max(0);
        let iy1 = self.grid.axes[1]
            .index(gp[1] + 0.15)
            .min(self.grid.size_y as i64 - 1);
        let floor_z = gp[2] - support_height_m;
        let iz0 = self.grid.axes[2].index(floor_z - 0.25).max(0);
        let iz1 = self.grid.axes[2]
            .index(floor_z + 0.25)
            .min(self.grid.size_z as i64 - 1);
        if ix0 > ix1 || iy0 > iy1 || iz0 > iz1 {
            return false;
        }
        let sx = self.grid.size_x as usize;
        let sy = self.grid.size_y as usize;
        let plane = sx * sy;
        for iz in (iz0 as usize)..=(iz1 as usize) {
            let z_off = iz * plane;
            for iy in (iy0 as usize)..=(iy1 as usize) {
                let row_off = z_off + iy * sx;
                for ix in (ix0 as usize)..=(ix1 as usize) {
                    if ScanGrid::measured_linear(self.bits.measured, row_off + ix) {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// True when `pos` (in planning frame) falls inside the local 3D grid AABB.
    #[inline]
    pub fn contains_point(&self, pos: [f64; 3]) -> bool {
        if !self.grid.valid() || !finite_vec3(pos) {
            return false;
        }
        let gp = self.grid.to_grid_point(pos);
        gp[0] >= self.grid.aabb_min_eps[0]
            && gp[0] <= self.grid.aabb_max_eps[0]
            && gp[1] >= self.grid.aabb_min_eps[1]
            && gp[1] <= self.grid.aabb_max_eps[1]
            && gp[2] >= self.grid.aabb_min_eps[2]
            && gp[2] <= self.grid.aabb_max_eps[2]
    }

    /// True when the local measured grid has observed ground directly below `pos`
    /// at least `min_drop_m` lower than the expected floor (`pos[2] - support_height_m`),
    /// proving `pos` is mid-air above a lower surface rather than in an unobserved zone.
    pub fn has_lower_surface_below(
        &self,
        pos: [f64; 3],
        support_height_m: f64,
        min_drop_m: f64,
    ) -> bool {
        if !self.grid.valid()
            || !self.grid.collision_valid
            || !finite_vec3(pos)
            || !support_height_m.is_finite()
            || support_height_m <= 0.05
            || !min_drop_m.is_finite()
            || min_drop_m <= 0.0
            || self.grid.size_x <= 0
            || self.grid.size_y <= 0
            || self.grid.size_z <= 0
            || self.bits.measured.is_empty()
        {
            return false;
        }
        let gp = self.grid.to_grid_point(pos);
        let expected_floor_z = gp[2] - support_height_m;
        if gp[0] < self.grid.aabb_min[0]
            || gp[0] > self.grid.aabb_max[0]
            || gp[1] < self.grid.aabb_min[1]
            || gp[1] > self.grid.aabb_max[1]
            || expected_floor_z < self.grid.aabb_min[2]
            || expected_floor_z > self.grid.aabb_max[2]
        {
            return false;
        }
        // Solid floor at the current level means the robot stands on an upper floor or
        // landing rather than mid-air over a lower drop-off.
        if self.has_ground_support(pos, support_height_m) {
            return false;
        }
        let ix0 = self.grid.axes[0].index(gp[0] - 0.15).max(0);
        let ix1 = self.grid.axes[0]
            .index(gp[0] + 0.15)
            .min(self.grid.size_x as i64 - 1);
        let iy0 = self.grid.axes[1].index(gp[1] - 0.15).max(0);
        let iy1 = self.grid.axes[1]
            .index(gp[1] + 0.15)
            .min(self.grid.size_y as i64 - 1);
        let iz_hi = self.grid.axes[2]
            .index(expected_floor_z - min_drop_m)
            .min(self.grid.size_z as i64 - 1);
        if ix0 > ix1 || iy0 > iy1 || iz_hi < 0 {
            return false;
        }
        let sx = self.grid.size_x as usize;
        let sy = self.grid.size_y as usize;
        let plane = sx * sy;
        for iz in 0..=(iz_hi as usize) {
            let z_off = iz * plane;
            for iy in (iy0 as usize)..=(iy1 as usize) {
                let row_off = z_off + iy * sx;
                for ix in (ix0 as usize)..=(ix1 as usize) {
                    if ScanGrid::measured_linear(self.bits.measured, row_off + ix) {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// True if measured obstacle voxels lie along the sensor-to-floor sightline from `from`
    /// to `to`'s floor footprint (handles both flat/descending low-obstacle shadows without
    /// overhead lintels masking drop-offs, and ascending stair/mezzanine sightline occlusion).
    pub fn ray_occluded(&self, from: [f64; 3], to: [f64; 3], support_height_m: f64) -> bool {
        if !self.grid.valid()
            || !self.grid.collision_valid
            || !finite_vec3(from)
            || !finite_vec3(to)
            || !support_height_m.is_finite()
            || self.bits.measured.is_empty()
            || self.grid.size_x <= 0
            || self.grid.size_y <= 0
            || self.grid.size_z <= 0
        {
            return false;
        }
        let dist_xy = (to[0] - from[0]).hypot(to[1] - from[1]);
        if dist_xy <= 0.22 {
            return false;
        }
        let target_floor_z = to[2] - support_height_m.max(0.05);
        let start_d = 0.12_f64;
        let end_d = dist_xy - 0.08;
        let step = self.grid.resolution.max(0.05);
        let samples = ((end_d - start_d) / step).ceil().max(1.0) as usize;
        let sx = self.grid.size_x as usize;
        let sy = self.grid.size_y as usize;
        let sz = self.grid.size_z as i64;
        let plane = sx * sy;
        for i in 0..=samples {
            let d = start_d + (end_d - start_d) * (i as f64) / (samples as f64);
            let t = d / dist_xy;
            let ray_z = from[2] + t * (target_floor_z - from[2]);
            let (z_lo, z_hi) = if target_floor_z > from[2] {
                (
                    (ray_z - 0.10).max(from[2] + 0.05),
                    (ray_z + 0.10).min(target_floor_z - 0.05),
                )
            } else {
                (
                    (ray_z - 0.10).max(target_floor_z + 0.08),
                    (ray_z + 0.10).min(from[2] + 0.05),
                )
            };
            if z_lo > z_hi {
                continue;
            }
            let p = [
                from[0] + t * (to[0] - from[0]),
                from[1] + t * (to[1] - from[1]),
                ray_z,
            ];
            let gp = self.grid.to_grid_point(p);
            let ix = self.grid.axes[0].index(gp[0]);
            let iy = self.grid.axes[1].index(gp[1]);
            if ix < 0 || ix >= sx as i64 || iy < 0 || iy >= sy as i64 {
                continue;
            }
            let g_lo = self.grid.to_grid_point([p[0], p[1], z_lo])[2];
            let g_hi = self.grid.to_grid_point([p[0], p[1], z_hi])[2];
            let iz0 = self.grid.axes[2].index(g_lo).max(0);
            let iz1 = self.grid.axes[2].index(g_hi).min(sz - 1);
            if iz0 > iz1 {
                continue;
            }
            let xy_off = (iy as usize) * sx + (ix as usize);
            for iz in (iz0 as usize)..=(iz1 as usize) {
                if ScanGrid::measured_linear(self.bits.measured, iz * plane + xy_off) {
                    return true;
                }
            }
        }
        false
    }

    #[inline]
    pub fn pose_clear(&self, pos: [f64; 3], yaw: f64) -> bool {
        if !self.grid.valid() || !finite_vec3(pos) || !yaw.is_finite() {
            return false;
        }
        if self.has_surface_layers() && self.grid.body_profile().is_some() {
            let (z, pitch, roll) =
                match self.query_4wheel_support_pitched([pos[0], pos[1]], yaw, pos[2], 0.0) {
                    SupportQuery::Supported(sp) => (sp.base_z, sp.pitch, sp.roll),
                    SupportQuery::Unobserved => (pos[2], 0.0, 0.0),
                    SupportQuery::Blocked => return false,
                };
            let p = [pos[0], pos[1], z];
            if self.grid.check_obstacle && !self.grid.predictions.is_empty() {
                let dz = self.grid.cylinder_offset * pitch.sin();
                let z_rf = [z - dz, z + dz];
                if self.grid.timed_prediction_intersects_pitched(
                    p, yaw, z_rf, p, yaw, z_rf, 0.0, 0.0,
                ) {
                    return false;
                }
            }
            return self.full_body_occupancy_3d(p, yaw, pitch, roll) == 0;
        }
        self.inflated_occupancy(pos, yaw) == 0 && self.cylinder_occupancy(pos, yaw) == 0
    }

    #[inline]
    pub fn follow_surface_z(
        &self,
        x: f64,
        y: f64,
        ref_z: f64,
        support_height_m: f64,
        max_dz: f64,
    ) -> f64 {
        self.grid
            .follow_surface_z(self.bits, x, y, ref_z, support_height_m, max_dz)
    }

    #[inline]
    pub fn estimate_forward_pitch(
        &self,
        pos: [f64; 3],
        heading: f64,
        support_height_m: f64,
    ) -> f64 {
        if self.has_surface_layers() {
            // Prefer classified multi-level stair/ramp support before raw `bits.measured`
            // probing, kept near the wheelbase nose so flat landings do not tilt prematurely.
            if let Some(p) = self
                .tread_ahead(pos, heading, 0.0, 0.70, true)
                .filter(|&p| p > 0.08)
            {
                return p;
            }
            if let Some(p) = self
                .tread_ahead(pos, heading, 0.0, 0.75, false)
                .filter(|&p| p < -0.08)
            {
                return p;
            }
        }
        self.grid
            .estimate_forward_pitch(self.bits, pos, heading, support_height_m)
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn follow_surface_z_probed(
        &self,
        x: f64,
        y: f64,
        yaw: f64,
        ref_z: f64,
        support_height_m: f64,
        max_dz: f64,
        step_fwd_m: f64,
        pitch: f64,
    ) -> (f64, i8) {
        self.grid.follow_surface_z_probed(
            self.bits,
            x,
            y,
            yaw,
            ref_z,
            support_height_m,
            max_dz,
            step_fwd_m,
            pitch,
        )
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn follow_surface_z_pitched(
        &self,
        x: f64,
        y: f64,
        yaw: f64,
        ref_z: f64,
        support_height_m: f64,
        max_dz: f64,
        step_fwd_m: f64,
        pitch: f64,
    ) -> f64 {
        self.follow_surface_z_probed(x, y, yaw, ref_z, support_height_m, max_dz, step_fwd_m, pitch)
            .0
    }

    pub fn query_4wheel_support_pitched(
        &self,
        xy: [f64; 2],
        yaw: f64,
        ref_base_z: f64,
        ref_pitch: f64,
    ) -> SupportQuery {
        if !yaw.is_finite() {
            return SupportQuery::Blocked;
        }
        let (sy, cy) = yaw.sin_cos();
        let ref_pitch_sin = if ref_pitch.is_finite() {
            ref_pitch.sin()
        } else {
            0.0
        };
        match self.query_4wheel_support_fast(xy, cy, sy, ref_base_z, ref_pitch_sin) {
            SupportQueryFast::Supported(f) => SupportQuery::Supported(f.pose),
            SupportQueryFast::Unobserved => SupportQuery::Unobserved,
            SupportQueryFast::Blocked => SupportQuery::Blocked,
        }
    }

    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    pub(super) fn eval_cache_cell_z_uv(
        cell: SupportLayerCell,
        wheel_ref_z: f64,
        fx: f64,
        fy: f64,
        ix_u: usize,
        iy_u: usize,
        aabb_min_z: f64,
        res: f64,
        res_div_64: f64,
    ) -> f64 {
        if (cell.flags & SUP_DESPIKED) != 0 {
            let raw_z = aabb_min_z + (cell.raw_iz as f64 + 0.5) * res;
            if raw_z <= wheel_ref_z + 0.5 * res {
                return raw_z;
            }
        }
        let du = fx - (ix_u as f64 + 0.5);
        let dv = fy - (iy_u as f64 + 0.5);
        aabb_min_z
            + (cell.z_smooth_q8 as f64) * (1.0 / 256.0)
            + ((cell.gx_q6 as f64) * du + (cell.gy_q6 as f64) * dv) * res_div_64
    }

    /// Authoritative zero-trig 4-wheel support query using `SupportSurfaceCache` when attached
    /// and falling back through the unified slow path on multi-layer/recovered/uncached columns.
    /// `cy`, `sy` are `yaw.cos()`, `yaw.sin()` in planning frame; `ref_pitch_sin` is `ref_pitch.sin()`.
    #[inline(always)]
    pub fn query_4wheel_support_fast(
        &self,
        xy: [f64; 2],
        cy: f64,
        sy: f64,
        ref_base_z: f64,
        ref_pitch_sin: f64,
    ) -> SupportQueryFast {
        let g = self.grid;
        let (Some(profile), Some(d)) = (g.body_profile, g.body_derived) else {
            return SupportQueryFast::Blocked;
        };
        if !g.valid
            || !xy[0].is_finite()
            || !xy[1].is_finite()
            || !cy.is_finite()
            || !sy.is_finite()
            || !ref_base_z.is_finite()
            || g.size_x <= 0
            || g.size_y <= 0
            || g.size_z <= 0
        {
            return SupportQueryFast::Blocked;
        }
        let cache = self.support_cache.filter(|c| c.is_valid_for(g));
        if cache.is_none() && !self.has_surface_layers() {
            return SupportQueryFast::Blocked;
        }

        let grid_pt = if g.gfp_identity {
            [xy[0], xy[1], ref_base_z]
        } else {
            g.to_grid_point([xy[0], xy[1], ref_base_z])
        };
        let (cyaw, syaw) = if g.gfp_identity {
            (cy, sy)
        } else {
            (
                cy * g.grid_from_planning_cos - sy * g.grid_from_planning_sin,
                sy * g.grid_from_planning_cos + cy * g.grid_from_planning_sin,
            )
        };
        let sp_hint = if ref_pitch_sin.is_finite() {
            ref_pitch_sin.clamp(-d.max_climb_pitch_sin, d.max_climb_pitch_sin)
        } else {
            0.0
        };
        let (tan_hint, wb_xy, inv_2wb_xy, max_tan_pitch) = if sp_hint == 0.0 {
            (0.0, d.wb, d.inv_2wb, d.max_tan_pitch)
        } else {
            let cp = (1.0 - sp_hint * sp_hint).max(0.0).sqrt();
            let inv_cp = if cp > 1e-6 { 1.0 / cp } else { 0.0 };
            let th = sp_hint * inv_cp;
            let (wxy, inv_2w) = if cp >= 0.78 {
                (d.wb * cp, d.inv_2wb * inv_cp)
            } else {
                let w = d.wb * 0.78;
                (w, 0.5 / w)
            };
            (th, wxy, inv_2w, d.max_tan_pitch_for_inv2wb(inv_2w))
        };

        let sz_u = g.size_z as usize;
        let sz_last = sz_u - 1;
        let res = d.res;
        let ref_floor_z = grid_pt[2] - profile.support_height_m;
        let iz_lo = g.axes[2].index_clamped(ref_floor_z - d.max_dz_m, sz_last);
        let iz_hi = g.axes[2].index_clamped(ref_floor_z + d.max_dz_m, sz_last);

        if let Some(cache) = cache {
            let sx_u = cache.sx;
            let sx_f = sx_u as f64;
            let sy_f = cache.sy as f64;
            let aabb_min_z = cache.aabb_min_z;

            let fcx = wb_xy * cyaw;
            let fsy = wb_xy * syaw;
            let lcx = d.tr * cyaw;
            let lsy = d.tr * syaw;
            let ax0_inv = g.axes[0].inv_resolution;
            let ax0_off = g.axes[0].origin_cell;
            let ax1_inv = g.axes[1].inv_resolution;
            let ax1_off = g.axes[1].origin_cell;
            let fx0 = (grid_pt[0] + fcx - lsy) * ax0_inv - ax0_off;
            let fy0 = (grid_pt[1] + fsy + lcx) * ax1_inv - ax1_off;
            let fx1 = (grid_pt[0] + fcx + lsy) * ax0_inv - ax0_off;
            let fy1 = (grid_pt[1] + fsy - lcx) * ax1_inv - ax1_off;
            let fx2 = (grid_pt[0] - fcx - lsy) * ax0_inv - ax0_off;
            let fy2 = (grid_pt[1] - fsy + lcx) * ax1_inv - ax1_off;
            let fx3 = (grid_pt[0] - fcx + lsy) * ax0_inv - ax0_off;
            let fy3 = (grid_pt[1] - fsy - lcx) * ax1_inv - ax1_off;
            if !(fx0 >= 0.0
                && fx0 < sx_f
                && fy0 >= 0.0
                && fy0 < sy_f
                && fx1 >= 0.0
                && fx1 < sx_f
                && fy1 >= 0.0
                && fy1 < sy_f
                && fx2 >= 0.0
                && fx2 < sx_f
                && fy2 >= 0.0
                && fy2 < sy_f
                && fx3 >= 0.0
                && fx3 < sx_f
                && fy3 >= 0.0
                && fy3 < sy_f)
            {
                return SupportQueryFast::Blocked;
            }
            let (u0x, u0y) = (fx0 as usize, fy0 as usize);
            let (u1x, u1y) = (fx1 as usize, fy1 as usize);
            let (u2x, u2y) = (fx2 as usize, fy2 as usize);
            let (u3x, u3y) = (fx3 as usize, fy3 as usize);
            let primary = cache.primary.as_slice();
            let p0 = primary[u0y * sx_u + u0x];
            let p1 = primary[u1y * sx_u + u1x];
            let p2 = primary[u2y * sx_u + u2x];
            let p3 = primary[u3y * sx_u + u3x];

            // Hot fast-path 1: all 4 wheels sit on single-layer raw support.
            let flags_or = p0.flags | p1.flags | p2.flags | p3.flags;
            let flags_and = p0.flags & p1.flags & p2.flags & p3.flags;
            let ref_f = ref_floor_z + wb_xy * tan_hint;
            let ref_r = ref_floor_z - wb_xy * tan_hint;
            if (flags_or & SUP_MULTI_LAYER) == 0 && (flags_and & SUP_RAW_CENTER) != 0 {
                let z0i = p0.raw_iz as usize;
                if (flags_or & SUP_DESPIKED) == 0
                    && (p0.gx_q6 | p0.gy_q6 | p1.gx_q6 | p1.gy_q6 | p2.gx_q6 | p2.gy_q6 | p3.gx_q6 | p3.gy_q6) == 0
                    && p0.raw_iz == p1.raw_iz
                    && p0.raw_iz == p2.raw_iz
                    && p0.raw_iz == p3.raw_iz
                    && p0.z_smooth_q8 == p1.z_smooth_q8
                    && p0.z_smooth_q8 == p2.z_smooth_q8
                    && p0.z_smooth_q8 == p3.z_smooth_q8
                {
                    if z0i >= iz_lo
                        && z0i <= iz_hi
                        && aabb_min_z + (z0i as f64 + 0.5) * res >= ref_f.max(ref_r) - d.drop_tol
                    {
                        let mean_floor = aabb_min_z + (p0.z_smooth_q8 as f64) * (1.0 / 256.0);
                        return SupportQueryFast::Supported(SupportPoseFast {
                            pose: SupportPose3d {
                                base_z: mean_floor + profile.support_height_m
                                    - g.grid_from_planning_translation[2],
                                pitch: 0.0,
                                roll: 0.0,
                                wheels_observed: 4,
                            },
                            pitch_sin: 0.0,
                            pitch_cos: 1.0,
                            roll_sin: 0.0,
                            roll_cos: 1.0,
                        });
                    }
                } else {
                    let z1i = p1.raw_iz as usize;
                    let z2i = p2.raw_iz as usize;
                    let z3i = p3.raw_iz as usize;
                    let ceil_iz = |z_min: f64| -> usize {
                        let t = (z_min - aabb_min_z) * d.inv_res - 0.5 - 1e-9;
                        if !(t > 0.0) {
                            0
                        } else if t >= sz_u as f64 {
                            sz_u
                        } else {
                            let ti = t as usize;
                            ti + usize::from((ti as f64) < t)
                        }
                    };
                    let lo_f = iz_lo.max(ceil_iz(ref_f - d.drop_tol));
                    let lo_r = iz_lo.max(ceil_iz(ref_r - d.drop_tol));
                    if z0i >= lo_f
                        && z0i <= iz_hi
                        && z1i >= lo_f
                        && z1i <= iz_hi
                        && z2i >= lo_r
                        && z2i <= iz_hi
                        && z3i >= lo_r
                        && z3i <= iz_hi
                    {
                        let r64 = d.res_div_64;
                        let z_fl = Self::eval_cache_cell_z_uv(
                            p0, ref_f, fx0, fy0, u0x, u0y, aabb_min_z, res, r64,
                        );
                        let z_fr = Self::eval_cache_cell_z_uv(
                            p1, ref_f, fx1, fy1, u1x, u1y, aabb_min_z, res, r64,
                        );
                        let z_rl = Self::eval_cache_cell_z_uv(
                            p2, ref_r, fx2, fy2, u2x, u2y, aabb_min_z, res, r64,
                        );
                        let z_rr = Self::eval_cache_cell_z_uv(
                            p3, ref_r, fx3, fy3, u3x, u3y, aabb_min_z, res, r64,
                        );
                        return Self::finish_4wheel_fast(
                            g,
                            profile,
                            d,
                            inv_2wb_xy,
                            max_tan_pitch,
                            z_fl,
                            z_fr,
                            z_rl,
                            z_rr,
                        );
                    }
                }
            } else {
                // Hot fast-path 2: multi-layer stairwell columns where all 4 wheels sit on
                // confirmed non-dropped raw support (avoids #[cold] slow path on multi-floor stairs).
                let pick_raw = |p: SupportLayerCell, col: usize, wref: f64| -> Option<SupportLayerCell> {
                    let f_iz = (wref - aabb_min_z) * d.inv_res - 0.5;
                    let prefer_up = f_iz >= f_iz.round();
                    let mut best_raw: Option<(SupportLayerCell, f64, f64)> = None;
                    let mut best_rec_err = f64::INFINITY;
                    let mut consider = |cell: SupportLayerCell| {
                        if (cell.flags & SUP_VALID) == 0 {
                            return;
                        }
                        let iz = cell.raw_iz as usize;
                        if iz < iz_lo || iz > iz_hi {
                            return;
                        }
                        let cz = aabb_min_z + (iz as f64 + 0.5) * res;
                        let err = (cz - wref).abs();
                        if (cell.flags & SUP_RAW_CENTER) != 0 {
                            let replace = match best_raw {
                                None => true,
                                Some((_, prev_z, prev_err)) => {
                                    if (err - prev_err).abs() <= 1e-9 {
                                        if prefer_up { cz > prev_z } else { cz < prev_z }
                                    } else {
                                        err < prev_err
                                    }
                                }
                            };
                            if replace {
                                best_raw = Some((cell, cz, err));
                            }
                        } else if (cell.flags & SUP_AGREE2) != 0 && err < best_rec_err {
                            best_rec_err = err;
                        }
                    };
                    consider(p);
                    if (p.flags & SUP_MULTI_LAYER) != 0 {
                        for &extra in cache.extra_slice(col) {
                            consider(extra);
                        }
                    }
                    let (c, cz, cerr) = best_raw?;
                    if cz < wref - d.drop_tol {
                        return None;
                    }
                    // Defer to slow path only if a valid recovered layer could override a >12 cm step.
                    if cz < wref - 0.12 && best_rec_err < cerr {
                        return None;
                    }
                    Some(c)
                };
                if let (Some(c0), Some(c1), Some(c2), Some(c3)) = (
                    pick_raw(p0, u0y * sx_u + u0x, ref_f),
                    pick_raw(p1, u1y * sx_u + u1x, ref_f),
                    pick_raw(p2, u2y * sx_u + u2x, ref_r),
                    pick_raw(p3, u3y * sx_u + u3x, ref_r),
                ) {
                    let r64 = d.res_div_64;
                    let z_fl = Self::eval_cache_cell_z_uv(c0, ref_f, fx0, fy0, u0x, u0y, aabb_min_z, res, r64);
                    let z_fr = Self::eval_cache_cell_z_uv(c1, ref_f, fx1, fy1, u1x, u1y, aabb_min_z, res, r64);
                    let z_rl = Self::eval_cache_cell_z_uv(c2, ref_r, fx2, fy2, u2x, u2y, aabb_min_z, res, r64);
                    let z_rr = Self::eval_cache_cell_z_uv(c3, ref_r, fx3, fy3, u3x, u3y, aabb_min_z, res, r64);
                    return Self::finish_4wheel_fast(
                        g,
                        profile,
                        d,
                        inv_2wb_xy,
                        max_tan_pitch,
                        z_fl,
                        z_fr,
                        z_rl,
                        z_rr,
                    );
                }
            }
        }

        self.query_4wheel_support_slow(
            cache,
            profile,
            d,
            grid_pt,
            cyaw,
            syaw,
            tan_hint,
            wb_xy,
            inv_2wb_xy,
            max_tan_pitch,
            ref_floor_z,
            iz_lo,
            iz_hi,
        )
    }

    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    pub(super) fn finish_4wheel_fast(
        g: &ScanGrid,
        profile: BodyProfile3d,
        d: BodyProfileDerived,
        inv_2wb_xy: f64,
        max_tan_pitch: f64,
        z_fl: f64,
        z_fr: f64,
        z_rl: f64,
        z_rr: f64,
    ) -> SupportQueryFast {
        if (z_fl - z_fr).abs() > d.lat_lim || (z_rl - z_rr).abs() > d.lat_lim {
            return SupportQueryFast::Blocked;
        }
        let z_front = 0.5 * (z_fl + z_fr);
        let z_rear = 0.5 * (z_rl + z_rr);
        let z_left = 0.5 * (z_fl + z_rl);
        let z_right = 0.5 * (z_fr + z_rr);
        let tan_pitch = (z_front - z_rear) * inv_2wb_xy;
        let tan_roll = (z_left - z_right) * d.inv_2tr;
        if tan_pitch.abs() > max_tan_pitch || tan_roll.abs() > d.max_tan_roll {
            return SupportQueryFast::Blocked;
        }
        let (pitch, pitch_sin, pitch_cos) = tan_to_angle_sin_cos(tan_pitch);
        let (roll, roll_sin, roll_cos) = tan_to_angle_sin_cos(tan_roll);
        let mean_floor = 0.25 * (z_fl + z_fr + z_rl + z_rr);
        SupportQueryFast::Supported(SupportPoseFast {
            pose: SupportPose3d {
                base_z: mean_floor + profile.support_height_m - g.grid_from_planning_translation[2],
                pitch,
                roll,
                wheels_observed: 4,
            },
            pitch_sin,
            pitch_cos,
            roll_sin,
            roll_cos,
        })
    }

    #[cold]
    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    pub(super) fn query_4wheel_support_slow(
        &self,
        cache: Option<&SupportSurfaceCache>,
        profile: BodyProfile3d,
        d: BodyProfileDerived,
        grid_pt: [f64; 3],
        cyaw: f64,
        syaw: f64,
        tan_hint: f64,
        wb_xy: f64,
        inv_2wb_xy: f64,
        max_tan_pitch: f64,
        ref_floor_z: f64,
        iz_lo: usize,
        iz_hi: usize,
    ) -> SupportQueryFast {
        let g = self.grid;
        let sx_i = g.size_x as i64;
        let sy_i = g.size_y as i64;
        let sz_i = g.size_z as i64;
        let sx_u = g.size_x as usize;
        let sy_u = g.size_y as usize;
        let sz_u = g.size_z as usize;
        let plane = sx_u * sy_u;
        let res = d.res;
        let inv_res = d.inv_res;
        let aabb_min_z = g.aabb_min[2];
        let hit_bounds = self.hit_bounds();
        let half_res = 0.5 * res;
        let refine_z = |ix: usize, iy: usize, iz: usize| -> f64 {
            let z_c = aabb_min_z + (iz as f64 + 0.5) * res;
            let Some(hb) = hit_bounds else {
                return z_c;
            };
            let cell = LtNavAabb {
                center: LtNavVec3 {
                    x: g.aabb_min[0] + (ix as f64 + 0.5) * res,
                    y: g.aabb_min[1] + (iy as f64 + 0.5) * res,
                    z: z_c,
                },
                half_size: LtNavVec3 { x: half_res, y: half_res, z: half_res },
            };
            hb.voxel_hit_z_bounds(&cell)
                .map_or(z_c, |(lo, hi)| (0.5 * (lo + hi)).clamp(z_c - half_res, z_c + half_res))
        };
        let use_sup_cols = sz_u <= 128 && self.support_z_cols.len() >= plane;
        let best_in_col = |ix: usize, iy: usize, target_z: f64| -> Option<f64> {
            let col = iy * sx_u + ix;
            let f_iz = (target_z - aabb_min_z) * inv_res - 0.5;
            let iz_c = (f_iz.round() as isize).clamp(iz_lo as isize, iz_hi as isize) as usize;
            let prefer_up = f_iz >= iz_c as f64;
            if sz_u <= 128 {
                let bits = self.col_support_mask(col, plane, iz_lo, iz_hi);
                return closest_bit_to(bits, iz_c, prefer_up).map(|chosen| refine_z(ix, iy, chosen));
            }
            let check_iz = |iz: usize| -> Option<f64> {
                let lin = iz * plane + col;
                ((self.support_bits[lin >> 3] & (1u8 << (lin & 7))) != 0)
                    .then(|| refine_z(ix, iy, iz))
            };
            if let Some(z_w) = check_iz(iz_c) {
                return Some(z_w);
            }
            let max_step = (iz_c - iz_lo).max(iz_hi - iz_c);
            for step in 1..=max_step {
                let up = (iz_c + step <= iz_hi).then_some(iz_c + step);
                let dn = (step <= iz_c - iz_lo).then(|| iz_c - step);
                let (a, b) = if prefer_up { (up, dn) } else { (dn, up) };
                if let Some(z_w) = a.and_then(check_iz).or_else(|| b.and_then(check_iz)) {
                    return Some(z_w);
                }
            }
            None
        };

        let smooth_wheel_z =
            |wx: f64, wy: f64, ix_u: usize, iy_u: usize, anchor_z: f64, wheel_ref_z: f64| -> f64 {
                let mut ref_z = anchor_z;
                if anchor_z > wheel_ref_z + 0.5 * res {
                    let (mut n_ref, mut n_high) = (0u8, 0u8);
                    for dy in -1_isize..=1 {
                        let ny = iy_u as isize + dy;
                        if ny < 0 || ny >= sy_u as isize {
                            continue;
                        }
                        for dx in -1_isize..=1 {
                            let nx = ix_u as isize + dx;
                            if nx < 0 || nx >= sx_u as isize {
                                continue;
                            }
                            if let Some(hz) = best_in_col(nx as usize, ny as usize, wheel_ref_z) {
                                if (hz - wheel_ref_z).abs() <= 0.5 * res + 1e-4 {
                                    n_ref += 1;
                                } else if (hz - anchor_z).abs() <= 0.5 * res + 1e-4 {
                                    n_high += 1;
                                }
                            }
                        }
                    }
                    if n_ref >= 5 && n_high <= 2 {
                        ref_z = wheel_ref_z;
                    }
                }
                let (mut w_sum, mut wz_sum) = (0.0_f64, 0.0_f64);
                for dy in -1_isize..=1 {
                    let ny = iy_u as isize + dy;
                    if ny < 0 || ny >= sy_u as isize {
                        continue;
                    }
                    let uy = (g.aabb_min[1] + (ny as f64 + 0.5) * res - wy) * inv_res;
                    for dx in -1_isize..=1 {
                        let nx = ix_u as isize + dx;
                        if nx < 0 || nx >= sx_u as isize {
                            continue;
                        }
                        if let Some(hz) = best_in_col(nx as usize, ny as usize, ref_z) {
                            if (hz - ref_z).abs() <= d.compat_dz {
                                let ux = (g.aabb_min[0] + (nx as f64 + 0.5) * res - wx) * inv_res;
                                let w = 1.0 / (0.65 + ux * ux + uy * uy);
                                w_sum += w;
                                wz_sum += w * hz;
                            }
                        }
                    }
                }
                if w_sum > 0.0 { wz_sum / w_sum } else { anchor_z }
            };

        let offsets = [(wb_xy, d.tr), (wb_xy, -d.tr), (-wb_xy, d.tr), (-wb_xy, -d.tr)];
        let mut wz_arr = [None::<f64>; 4];
        let mut obs_cols: [Option<(usize, f64, f64)>; 4] = [None; 4];
        let mut drop_cols: [Option<(usize, f64, Option<f64>, Option<f64>)>; 4] = [None; 4];
        let mut observed = 0u8;

        for (wi, &(ox, oy)) in offsets.iter().enumerate() {
            let wx = grid_pt[0] + ox * cyaw - oy * syaw;
            let wy = grid_pt[1] + ox * syaw + oy * cyaw;
            let ix0 = g.axes[0].index(wx);
            let iy0 = g.axes[1].index(wy);
            if ix0 < 0 || ix0 >= sx_i || iy0 < 0 || iy0 >= sy_i {
                return SupportQueryFast::Blocked;
            }
            let (ix_u, iy_u) = (ix0 as usize, iy0 as usize);
            let col = iy_u * sx_u + ix_u;
            let wheel_ref_z = ref_floor_z + ox * tan_hint;

            let (center_hit, chosen_raw, chosen_smooth) = if let Some(cache) = cache {
                let p = cache.primary[col];
                let mut best_raw: Option<(SupportLayerCell, f64, f64)> = None;
                let mut best_rec: Option<(SupportLayerCell, f64, f64)> = None;
                let f_iz = (wheel_ref_z - aabb_min_z) * inv_res - 0.5;
                let prefer_up = f_iz >= f_iz.round();
                let mut consider = |cell: SupportLayerCell| {
                    if (cell.flags & SUP_VALID) == 0 {
                        return;
                    }
                    let iz = cell.raw_iz as usize;
                    if iz < iz_lo || iz > iz_hi {
                        return;
                    }
                    let cz = aabb_min_z + (iz as f64 + 0.5) * res;
                    let err = (cz - wheel_ref_z).abs();
                    let target = if (cell.flags & SUP_RAW_CENTER) != 0 {
                        &mut best_raw
                    } else {
                        &mut best_rec
                    };
                    let replace = match *target {
                        None => true,
                        Some((_, prev_z, prev_err)) => {
                            if (err - prev_err).abs() <= 1e-9 {
                                if prefer_up { cz > prev_z } else { cz < prev_z }
                            } else {
                                err < prev_err
                            }
                        }
                    };
                    if replace {
                        *target = Some((cell, cz, err));
                    }
                };
                if (p.flags & SUP_VALID) != 0 {
                    consider(p);
                }
                if (p.flags & SUP_MULTI_LAYER) != 0 {
                    for &extra in cache.extra_slice(col) {
                        consider(extra);
                    }
                }
                let ch = best_raw.map(|(_, z, _)| z);
                let dropped = ch.is_none_or(|hz| hz < wheel_ref_z - d.drop_tol);
                let mut chosen = best_raw.map(|(c, z, _)| (c, z));
                if ch.is_none_or(|hz| hz < wheel_ref_z - 0.12) {
                    if let Some((rc, rz, rerr)) = best_rec {
                        let better = best_raw.is_none_or(|(_, _, cerr)| rerr < cerr);
                        if better && (dropped || (rc.flags & SUP_AGREE2) != 0) {
                            chosen = Some((rc, rz));
                        }
                    }
                }
                let fx = g.axes[0].cell_coord(wx);
                let fy = g.axes[1].cell_coord(wy);
                let smooth = chosen.map(|(cell, _)| {
                    Self::eval_cache_cell_z_uv(
                        cell,
                        wheel_ref_z,
                        fx,
                        fy,
                        ix_u,
                        iy_u,
                        aabb_min_z,
                        res,
                        d.res_div_64,
                    )
                });
                (ch, chosen.map(|(_, z)| z), smooth)
            } else {
                let ch = best_in_col(ix_u, iy_u, wheel_ref_z);
                let dropped = ch.is_none_or(|hz| hz < wheel_ref_z - d.drop_tol);
                let mut hit = ch;
                if hit.is_none_or(|hz| hz < wheel_ref_z - 0.12) {
                    let mut best_nb: Option<f64> = None;
                    let mut nb_vals = [f64::NAN; 8];
                    let mut nb_len = 0usize;
                    for dy in -1_isize..=1 {
                        let ny = iy_u as isize + dy;
                        if ny < 0 || ny >= sy_u as isize {
                            continue;
                        }
                        for dx in -1_isize..=1 {
                            if dx == 0 && dy == 0 {
                                continue;
                            }
                            let nx = ix_u as isize + dx;
                            if nx < 0 || nx >= sx_u as isize {
                                continue;
                            }
                            if let Some(hz) = best_in_col(nx as usize, ny as usize, wheel_ref_z) {
                                nb_vals[nb_len] = hz;
                                nb_len += 1;
                                if best_nb.is_none_or(|prev| {
                                    (hz - wheel_ref_z).abs() < (prev - wheel_ref_z).abs()
                                }) {
                                    best_nb = Some(hz);
                                }
                            }
                        }
                    }
                    if let Some(nb_z) = best_nb {
                        if hit.is_none_or(|prev| {
                            (nb_z - wheel_ref_z).abs() < (prev - wheel_ref_z).abs()
                        }) {
                            let agree = nb_vals[..nb_len]
                                .iter()
                                .filter(|&&v| (v - nb_z).abs() <= 0.5 * res + 1e-4)
                                .count();
                            if dropped || agree >= 2 {
                                hit = Some(nb_z);
                            }
                        }
                    }
                }
                let smooth = hit.map(|z_w| smooth_wheel_z(wx, wy, ix_u, iy_u, z_w, wheel_ref_z));
                (ch, hit, smooth)
            };

            let center_dropped = center_hit.is_none_or(|hz| hz < wheel_ref_z - d.drop_tol);
            if center_dropped {
                drop_cols[wi] = Some((col, wheel_ref_z, center_hit, chosen_raw));
            } else if let Some(z_w) = center_hit {
                obs_cols[wi] = Some((col, z_w, wheel_ref_z));
            }
            if let Some(z_sm) = chosen_smooth {
                wz_arr[wi] = Some(z_sm);
                observed += 1;
            }
        }

        // Strict drop-off verification: reject confirmed drop-off air or observed lower floors.
        let has_kf = cache.map_or_else(
            || self.known_free_bits.len().saturating_mul(8) >= g.cell_count,
            |c| c.has_kf,
        );
        let has_meas = self.bits.measured.len().saturating_mul(8) >= g.cell_count;
        let col_has_lower = |col: usize, z_lo: f64, z_hi: f64| -> bool {
            let raw_lo = g.axes[2].index(z_lo);
            let raw_hi = g.axes[2].index(z_hi);
            if raw_hi < 0 || raw_lo >= sz_i || raw_lo > raw_hi {
                return false;
            }
            let lo = raw_lo.clamp(0, sz_i - 1) as usize;
            let hi = raw_hi.clamp(0, sz_i - 1) as usize;
            if sz_u <= 128 && (!self.support_bits.is_empty() || use_sup_cols) {
                if self.col_support_mask(col, plane, lo, hi) != 0 {
                    return true;
                }
            } else if !self.support_bits.is_empty() {
                for iz in lo..=hi {
                    let lin = iz * plane + col;
                    if (self.support_bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                        return true;
                    }
                }
            }
            if has_meas {
                for iz in lo..=hi {
                    if ScanGrid::measured_linear(self.bits.measured, iz * plane + col) {
                        return true;
                    }
                }
            }
            false
        };

        let slab_tol = (res * 1.5).max(0.12);
        for &(col, wheel_ref_z, center_hit, recovered_hit) in drop_cols.iter().flatten() {
            let on_elevated_slab = has_kf
                && obs_cols
                    .iter()
                    .flatten()
                    .filter(|&&(ocol, z_w, obs_ref_z)| {
                        (z_w - obs_ref_z).abs() <= slab_tol
                            && self.col_known_free_count(
                                ocol,
                                z_w - d.max_dz_m - 0.15,
                                z_w - d.drop_tol,
                            ) >= 2
                    })
                    .count()
                    >= 2;

            if let Some(hz) = recovered_hit {
                if has_kf {
                    if on_elevated_slab {
                        // On a multi-floor elevated slab over room air, block iff air pierces
                        // the slab plane itself.
                        if self.col_has_known_free(col, hz - 0.45 * res, hz + 0.45 * res) {
                            return SupportQueryFast::Blocked;
                        }
                    } else if let Some(cz) = center_hit {
                        // Verified center support (e.g. descending stair tread): block only on
                        // confirmed void strictly below `cz`.
                        if self.col_known_free_count(col, cz - d.max_dz_m - 0.15, cz - slab_tol) >= 2
                        {
                            return SupportQueryFast::Blocked;
                        }
                    } else {
                        // 1-cell hole recovered from 3x3 patch on solid ground: require confirmed
                        // multi-cell downward drop-off air (matching verified center support) so
                        // a single grazing ray bit never turns a pinhole into a cliff.
                        let check_hi = (hz - slab_tol).min(wheel_ref_z - d.drop_tol);
                        if self.col_known_free_count(col, wheel_ref_z - d.max_dz_m - 0.15, check_hi)
                            >= 2
                        {
                            return SupportQueryFast::Blocked;
                        }
                    }
                }
            } else {
                // Zero support in the entire 3x3 tire patch under this wheel.
                if has_kf {
                    let drop_air = if on_elevated_slab {
                        self.col_has_known_free(col, wheel_ref_z - 0.06, wheel_ref_z + 0.45 * res)
                    } else {
                        self.col_has_known_free(
                            col,
                            wheel_ref_z - d.max_dz_m - 0.15,
                            wheel_ref_z - d.drop_tol,
                        )
                    };
                    if drop_air {
                        return SupportQueryFast::Blocked;
                    }
                }
                if !has_kf
                    && !on_elevated_slab
                    && col_has_lower(col, wheel_ref_z - d.max_dz_m - 0.60, wheel_ref_z - 0.35)
                {
                    return SupportQueryFast::Blocked;
                }
            }
        }

        // Strict 4-wheel support requirement: never invent a 4th floating leg over a void
        // or pass on 1-2 legs near startup.
        if observed < 4 {
            return SupportQueryFast::Unobserved;
        }
        Self::finish_4wheel_fast(
            g,
            profile,
            d,
            inv_2wb_xy,
            max_tan_pitch,
            wz_arr[0].unwrap(),
            wz_arr[1].unwrap(),
            wz_arr[2].unwrap(),
            wz_arr[3].unwrap(),
        )
    }

    pub fn full_body_occupancy_3d(
        &self,
        base_pos: [f64; 3],
        yaw: f64,
        pitch: f64,
        roll: f64,
    ) -> i32 {
        let g = self.grid;
        if !g.valid || !finite_vec3(base_pos) || !yaw.is_finite() || !pitch.is_finite() || !roll.is_finite() {
            return -1;
        }
        let (sy, cy) = yaw.sin_cos();
        let (sp, cp) = pitch.sin_cos();
        let (sr, cr) = roll.sin_cos();
        self.full_body_occupancy_3d_sc(base_pos, cy, sy, sp, cp, sr, cr)
    }

    /// Zero-trig fused single-pass lower+upper 3D OBB occupancy query with 4x4 `obs_block4_z`
    /// coarse early-out (~10 ns in open space), exact 15-axis SAT, and `NavTerrain` sub-voxel
    /// `hit_bounds` refinement. `cy`, `sy` are planning-frame `yaw.cos()`, `yaw.sin()`.
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    pub fn full_body_occupancy_3d_sc(
        &self,
        base_pos: [f64; 3],
        cy: f64,
        sy: f64,
        sp: f64,
        cp: f64,
        sr: f64,
        cr: f64,
    ) -> i32 {
        let g = self.grid;
        if let (Some(cache), Some(d)) = (self.support_cache, g.body_derived) {
            if g.valid
                && g.gfp_identity
                && g.check_obstacle
                && g.no_go_boxes.is_empty()
                && cp >= 0.0
                && cr >= 0.0
                && cy.is_finite()
                && sy.is_finite()
                && sp.is_finite()
                && cp.is_finite()
                && sr.is_finite()
                && cr.is_finite()
                && base_pos[2].is_finite()
                && cache.is_valid_for(g)
                && cache.obs_block4_z.len() == cache.bx * cache.by
                && self.has_surface_layers()
            {
                let z_max_abs = d.union_z_min.abs().max(d.union_z_max.abs());
                let ax = d.union_hl * (cp * cy).abs()
                    + d.union_hw * (-sp * sr * cy - cr * sy).abs()
                    + z_max_abs * (-sp * cr * cy + sr * sy).abs();
                let ay = d.union_hl * (cp * sy).abs()
                    + d.union_hw * (-sp * sr * sy + cr * cy).abs()
                    + z_max_abs * (-sp * cr * sy - sr * cy).abs();
                let pad_z = d.union_hl * sp.abs() + d.union_hw * (cp * sr).abs();
                let x_lo = base_pos[0] - ax;
                let x_hi = base_pos[0] + ax;
                let y_lo = base_pos[1] - ay;
                let y_hi = base_pos[1] + ay;
                let z_lo = base_pos[2] + d.union_z_min - pad_z;
                let z_hi = base_pos[2] + d.union_z_max + pad_z;
                if x_lo >= g.aabb_min[0]
                    && x_hi <= g.aabb_max[0]
                    && y_lo >= g.aabb_min[1]
                    && y_hi <= g.aabb_max[1]
                    && z_lo >= g.aabb_min[2]
                    && z_hi <= g.aabb_max[2]
                {
                    let ix0 = g.axes[0].index_clamped(x_lo - CONTACT_EPSILON, cache.sx - 1);
                    let ix1 = g.axes[0].index_clamped(x_hi + CONTACT_EPSILON, cache.sx - 1);
                    let iy0 = g.axes[1].index_clamped(y_lo - CONTACT_EPSILON, cache.sy - 1);
                    let iy1 = g.axes[1].index_clamped(y_hi + CONTACT_EPSILON, cache.sy - 1);
                    let iz0 = g.axes[2].index_clamped(z_lo - CONTACT_EPSILON, cache.sz - 1);
                    let iz1 = g.axes[2].index_clamped(z_hi + CONTACT_EPSILON, cache.sz - 1);
                    let z_mask = z_range_mask_u128(iz0, iz1);
                    let bx0 = ix0 >> 2;
                    let bx1 = ix1 >> 2;
                    let by0 = iy0 >> 2;
                    let by1 = iy1 >> 2;
                    let mut any_obs = 0u128;
                    for by in by0..=by1 {
                        let brow = by * cache.bx;
                        for &b in &cache.obs_block4_z[brow + bx0..=brow + bx1] {
                            any_obs |= b;
                        }
                    }
                    if (any_obs & z_mask) == 0 {
                        return 0;
                    }
                    return self.full_body_occupancy_3d_sc_detailed_inner(
                        base_pos, cy, sy, sp, cp, sr, cr, true,
                    );
                }
            }
        }
        self.full_body_occupancy_3d_sc_detailed_inner(base_pos, cy, sy, sp, cp, sr, cr, false)
    }

    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    fn full_body_occupancy_3d_sc_detailed_inner(
        &self,
        base_pos: [f64; 3],
        cy: f64,
        sy: f64,
        sp: f64,
        cp: f64,
        sr: f64,
        cr: f64,
        block4_already_checked: bool,
    ) -> i32 {
        let g = self.grid;
        if !g.valid
            || !finite_vec3(base_pos)
            || !cy.is_finite()
            || !sy.is_finite()
            || !sp.is_finite()
            || !cp.is_finite()
            || !sr.is_finite()
            || !cr.is_finite()
        {
            return -1;
        }
        let (Some(profile), Some(d)) = (g.body_profile, g.body_derived) else {
            return self.cylinder_occupancy_pitched(
                base_pos,
                sy.atan2(cy),
                cy,
                sy,
                g.cylinder_offset * sp,
            );
        };
        if !self.has_surface_layers() {
            return self.cylinder_occupancy_pitched(
                base_pos,
                sy.atan2(cy),
                cy,
                sy,
                g.cylinder_offset * sp,
            );
        }
        let pos_g = if g.gfp_identity {
            base_pos
        } else {
            g.to_grid_point(base_pos)
        };
        let (gcy, gsy) = if g.gfp_identity {
            (cy, sy)
        } else {
            (
                cy * g.grid_from_planning_cos - sy * g.grid_from_planning_sin,
                sy * g.grid_from_planning_cos + cy * g.grid_from_planning_sin,
            )
        };
        if !g.no_go_boxes.is_empty() {
            let rad_eff = profile.lower_half_width_m;
            for region in &g.no_go_boxes {
                if pos_g[2] + profile.upper_clearance_above_m < region.min[2]
                    || pos_g[2] - profile.support_height_m > region.max[2]
                {
                    continue;
                }
                let off_n = (profile.lower_half_length_m - rad_eff).max(0.0);
                for sign in [-1.0_f64, 0.0, 1.0] {
                    let px = pos_g[0] + sign * off_n * gcy;
                    let py = pos_g[1] + sign * off_n * gsy;
                    let dx = (region.min[0] - px).max(0.0).max(px - region.max[0]);
                    let dy = (region.min[1] - py).max(0.0).max(py - region.max[1]);
                    if dx * dx + dy * dy <= rad_eff * rad_eff {
                        return 1;
                    }
                }
            }
        }
        if !g.check_obstacle {
            return 0;
        }

        let res = g.resolution.max(0.01);
        let half_res = 0.5 * res;
        let sx = g.size_x as usize;
        let sy_u = g.size_y as usize;
        let sz_u = g.size_z as usize;
        let plane = sx * sy_u;
        if self.obstacle_bits.len() * 8 < plane * sz_u {
            return 0;
        }

        let low_bot = d.low_bot;
        let low_top = d.low_top;
        let has_low = low_bot < low_top;
        let up_bot = -profile.upper_clearance_below_m;
        let up_top = profile.upper_clearance_above_m;
        let has_up = up_bot < up_top;
        if !has_low && !has_up {
            return 0;
        }

        let cz_low = 0.5 * (low_bot + low_top);
        let hz_low = 0.5 * (low_top - low_bot);
        let cz_up = 0.5 * (up_bot + up_top);
        let hz_up = 0.5 * (up_top - up_bot);

        let ex = [cp * gcy, cp * gsy, sp];
        let ey = [-sp * sr * gcy - cr * gsy, -sp * sr * gsy + cr * gcy, cp * sr];
        let ez = [-sp * cr * gcy + sr * gsy, -sp * cr * gsy - sr * gcy, cp * cr];

        // Quadruped kinematics: `pos_g` is `base_link` (torso origin vertically above the
        // 4 supporting feet at `pos_g - [0, 0, H]`). Keep the pitched upper torso anchored at
        // `pos_g` (matching live SLAM odometry and preserving full vertical headroom), while
        // centering the lower leg/ankle box vertically beneath `pos_g` (`[pos_g.x, pos_g.y,
        // pos_g.z + cz_low]`) so steep stairs do not shove legs forward into the next riser
        // or shift the torso backward away from real front obstacles.
        let torso_g = pos_g;

        let low_obb = Obb3d::new(
            [pos_g[0], pos_g[1], pos_g[2] + cz_low],
            [profile.lower_half_length_m, profile.lower_half_width_m, hz_low],
            ex,
            ey,
            ez,
        );
        let up_obb = Obb3d::new(
            [
                torso_g[0] + cz_up * ez[0],
                torso_g[1] + cz_up * ez[1],
                torso_g[2] + cz_up * ez[2],
            ],
            [profile.upper_half_length_m, profile.upper_half_width_m, hz_up],
            ex,
            ey,
            ez,
        );
        let is_oob = |lo: [f64; 3], hi: [f64; 3]| -> bool {
            lo[0] < g.aabb_min[0]
                || hi[0] > g.aabb_max[0]
                || lo[1] < g.aabb_min[1]
                || hi[1] > g.aabb_max[1]
                || lo[2] < g.aabb_min[2]
                || hi[2] > g.aabb_max[2]
        };

        let (low_lo, low_hi) = low_obb.bounds();
        let (up_lo, up_hi) = up_obb.bounds();
        let any_oob = (has_low && is_oob(low_lo, low_hi)) || (has_up && is_oob(up_lo, up_hi));
        let (u_lo, u_hi) = match (has_low, has_up) {
            (true, true) => (
                [low_lo[0].min(up_lo[0]), low_lo[1].min(up_lo[1]), low_lo[2].min(up_lo[2])],
                [low_hi[0].max(up_hi[0]), low_hi[1].max(up_hi[1]), low_hi[2].max(up_hi[2])],
            ),
            (true, false) => (low_lo, low_hi),
            (false, true) => (up_lo, up_hi),
            (false, false) => return 0,
        };
        let raw_ix0 = g.axes[0].index(u_lo[0] - CONTACT_EPSILON);
        let raw_ix1 = g.axes[0].index(u_hi[0] + CONTACT_EPSILON);
        let raw_iy0 = g.axes[1].index(u_lo[1] - CONTACT_EPSILON);
        let raw_iy1 = g.axes[1].index(u_hi[1] + CONTACT_EPSILON);
        let raw_iz0 = g.axes[2].index(u_lo[2] - CONTACT_EPSILON);
        let raw_iz1 = g.axes[2].index(u_hi[2] + CONTACT_EPSILON);
        if raw_ix1 < 0
            || raw_ix0 >= g.size_x as i64
            || raw_iy1 < 0
            || raw_iy0 >= g.size_y as i64
            || raw_iz1 < 0
            || raw_iz0 >= g.size_z as i64
        {
            return -1;
        }
        let ix0 = raw_ix0.clamp(0, g.size_x as i64 - 1) as usize;
        let ix1 = raw_ix1.clamp(0, g.size_x as i64 - 1) as usize;
        let iy0 = raw_iy0.clamp(0, g.size_y as i64 - 1) as usize;
        let iy1 = raw_iy1.clamp(0, g.size_y as i64 - 1) as usize;
        let iz0 = raw_iz0.clamp(0, g.size_z as i64 - 1) as usize;
        let iz1 = raw_iz1.clamp(0, g.size_z as i64 - 1) as usize;

        let hit_bounds = self.hit_bounds();
        let hits_aabb = |c: [f64; 3], h: [f64; 3]| -> bool {
            (has_low && low_obb.intersects_aabb(c, h))
                || (has_up && up_obb.intersects_aabb(c, h))
        };
        let refine_voxel = |vc: [f64; 3]| -> bool {
            let Some(hb) = hit_bounds else {
                return true;
            };
            let cell = LtNavAabb {
                center: LtNavVec3 { x: vc[0], y: vc[1], z: vc[2] },
                half_size: LtNavVec3 { x: half_res, y: half_res, z: half_res },
            };
            !hb.hit_bounds_clear_by(&cell, |s| {
                hits_aabb(
                    [s.center.x, s.center.y, s.center.z],
                    [s.half_size.x, s.half_size.y, s.half_size.z],
                )
            })
        };

        let use_obs_cols = sz_u <= 128 && self.obstacle_z_cols.len() >= plane;
        if use_obs_cols {
            let z_union_mask = z_range_mask_u128(iz0, iz1);
            let block_cache = self
                .support_cache
                .filter(|c| c.is_valid_for(g) && c.obs_block4_z.len() == c.bx * c.by);
            if !block4_already_checked {
                if let Some(cache) = block_cache {
                    let bx0 = ix0 >> 2;
                    let bx1 = ix1 >> 2;
                    let by0 = iy0 >> 2;
                    let by1 = iy1 >> 2;
                    let mut any_obs = 0u128;
                    for by in by0..=by1 {
                        let brow = by * cache.bx;
                        for bx in bx0..=bx1 {
                            any_obs |= cache.obs_block4_z[brow + bx];
                        }
                    }
                    if (any_obs & z_union_mask) == 0 {
                        return if any_oob { -1 } else { 0 };
                    }
                }
            }

            // Level-pose exact 5-axis SAT fast path (Z-bitmask + exact XY SAT + optional hit_bounds).
            if sp.abs() <= 1e-12 && sr.abs() <= 1e-12 && cp > 0.0 && cr > 0.0 {
                let z_mask_box = |obb: &Obb3d, enabled: bool| -> u128 {
                    if !enabled {
                        return 0;
                    }
                    let r_lo = g.axes[2].index(obb.center[2] - obb.half[2] - CONTACT_EPSILON);
                    let r_hi = g.axes[2].index(obb.center[2] + obb.half[2] + CONTACT_EPSILON);
                    if r_hi < 0 || r_lo >= sz_u as i64 || r_lo > r_hi {
                        return 0;
                    }
                    let lo = r_lo.clamp(0, sz_u as i64 - 1) as usize;
                    let hi = r_hi.clamp(0, sz_u as i64 - 1) as usize;
                    let mut mask = z_range_mask_u128(lo, hi);
                    let lim = obb.half[2] + half_res + CONTACT_EPSILON;
                    if ((g.aabb_min[2] + (lo as f64 + 0.5) * res) - obb.center[2]).abs() > lim {
                        mask &= !(1u128 << lo);
                    }
                    if ((g.aabb_min[2] + (hi as f64 + 0.5) * res) - obb.center[2]).abs() > lim {
                        mask &= !(1u128 << hi);
                    }
                    mask
                };
                let low_mask = z_mask_box(&low_obb, has_low);
                let up_mask = z_mask_box(&up_obb, has_up);
                let both_mask = low_mask | up_mask;
                if both_mask == 0 {
                    return if any_oob { -1 } else { 0 };
                }
                let r_proj = half_res * (gcy.abs() + gsy.abs()) + CONTACT_EPSILON;
                let low_hx = low_obb.half[0] + r_proj;
                let low_hy = low_obb.half[1] + r_proj;
                let low_wx = low_obb.world_ext[0] + half_res + CONTACT_EPSILON;
                let low_wy = low_obb.world_ext[1] + half_res + CONTACT_EPSILON;
                let up_hx = up_obb.half[0] + r_proj;
                let up_hy = up_obb.half[1] + r_proj;
                let up_wx = up_obb.world_ext[0] + half_res + CONTACT_EPSILON;
                let up_wy = up_obb.world_ext[1] + half_res + CONTACT_EPSILON;
                let x_base = g.aabb_min[0] + half_res - torso_g[0];
                let y_base = g.aabb_min[1] + half_res - torso_g[1];
                let obs_cols = self.obstacle_z_cols;
                for iy in iy0..=iy1 {
                    let vy = y_base + (iy as f64) * res;
                    let yx = vy * gsy;
                    let yy = vy * gcy;
                    let row_col = iy * sx;
                    let mut ix = ix0;
                    while ix <= ix1 {
                        if let Some(cache) = block_cache {
                            let bx = ix >> 2;
                            if (cache.obs_block4_z[(iy >> 2) * cache.bx + bx] & both_mask) == 0 {
                                ix = ((bx + 1) << 2).min(ix1 + 1);
                                continue;
                            }
                        }
                        let col_bits = obs_cols[row_col + ix];
                        if (col_bits & both_mask) != 0 {
                            let vx = x_base + (ix as f64) * res;
                            let bx_abs = (vx * gcy + yx).abs();
                            let by_abs = (-vx * gsy + yy).abs();
                            let low_hit = (col_bits & low_mask) != 0
                                && vx.abs() <= low_wx
                                && vy.abs() <= low_wy
                                && bx_abs <= low_hx
                                && by_abs <= low_hy;
                            let up_hit = (col_bits & up_mask) != 0
                                && vx.abs() <= up_wx
                                && vy.abs() <= up_wy
                                && bx_abs <= up_hx
                                && by_abs <= up_hy;
                            if low_hit || up_hit {
                                if hit_bounds.is_none() {
                                    return 1;
                                }
                                let mut hit_bits = (if low_hit { col_bits & low_mask } else { 0 })
                                    | (if up_hit { col_bits & up_mask } else { 0 });
                                let cx = g.aabb_min[0] + (ix as f64 + 0.5) * res;
                                let cy_v = g.aabb_min[1] + (iy as f64 + 0.5) * res;
                                while hit_bits != 0 {
                                    let iz = hit_bits.trailing_zeros() as usize;
                                    hit_bits &= hit_bits - 1;
                                    let cz = g.aabb_min[2] + (iz as f64 + 0.5) * res;
                                    if refine_voxel([cx, cy_v, cz]) {
                                        return 1;
                                    }
                                }
                            }
                        }
                        ix += 1;
                    }
                }
                return if any_oob { -1 } else { 0 };
            }

            // Pitched/rolled exact 15-axis 3D OBB-vs-AABB SAT over column bitmasks,
            // tightened per row by exact 2D XY shadow scanlines + analytic Z-bitmask narrowing
            // (never loads wall columns in AABB corners; 100% bit-exact with 15-axis SAT).
            let obs_cols = self.obstacle_z_cols;
            let hv = [half_res; 3];
            let inv_res = d.inv_res;
            let aabb_min_x = g.aabb_min[0];
            let aabb_min_z = g.aabb_min[2];
            let low_f = ObbColFilter::new(&low_obb, half_res);
            let up_f = ObbColFilter::new(&up_obb, half_res);
            for iy in iy0..=iy1 {
                let cy_v = g.aabb_min[1] + (iy as f64 + 0.5) * res;
                let low_span = if has_low {
                    low_f.row_ix_range(cy_v, aabb_min_x, inv_res, ix0, ix1)
                } else {
                    None
                };
                let up_span = if has_up {
                    up_f.row_ix_range(cy_v, aabb_min_x, inv_res, ix0, ix1)
                } else {
                    None
                };
                let (r_ix0, r_ix1) = match (low_span, up_span) {
                    (Some((a0, a1)), Some((b0, b1))) => (a0.min(b0), a1.max(b1)),
                    (Some(s), None) | (None, Some(s)) => s,
                    (None, None) => continue,
                };
                let row_col = iy * sx;
                let mut ix = r_ix0;
                while ix <= r_ix1 {
                    if let Some(cache) = block_cache {
                        let bx = ix >> 2;
                        if (cache.obs_block4_z[(iy >> 2) * cache.bx + bx] & z_union_mask) == 0 {
                            ix = ((bx + 1) << 2).min(r_ix1 + 1);
                            continue;
                        }
                    }
                    let col_obs = obs_cols[row_col + ix] & z_union_mask;
                    if col_obs != 0 {
                        let cx = aabb_min_x + (ix as f64 + 0.5) * res;
                        let low_mask = if low_span.is_some_and(|(a0, a1)| ix >= a0 && ix <= a1) {
                            low_f.col_z_mask(cx, cy_v, aabb_min_z, inv_res, iz0, iz1)
                        } else {
                            0
                        };
                        let up_mask = if up_span.is_some_and(|(b0, b1)| ix >= b0 && ix <= b1) {
                            up_f.col_z_mask(cx, cy_v, aabb_min_z, inv_res, iz0, iz1)
                        } else {
                            0
                        };
                        let mut cand_bits = col_obs & (low_mask | up_mask);
                        while cand_bits != 0 {
                            let iz = cand_bits.trailing_zeros() as usize;
                            cand_bits &= cand_bits - 1;
                            let cz = aabb_min_z + (iz as f64 + 0.5) * res;
                            let vc = [cx, cy_v, cz];
                            let bit = 1u128 << iz;
                            let hit = ((low_mask & bit) != 0 && low_obb.intersects_aabb(vc, hv))
                                || ((up_mask & bit) != 0 && up_obb.intersects_aabb(vc, hv));
                            if hit && refine_voxel(vc) {
                                return 1;
                            }
                        }
                    }
                    ix += 1;
                }
            }
            return if any_oob { -1 } else { 0 };
        }

        // Raw Z-major bitmap fallback (sz > 128 or obstacle_z_cols not attached) with identical SAT.
        let bits = self.obstacle_bits;
        let hv = [half_res; 3];
        for iz in iz0..=iz1 {
            let cz = g.aabb_min[2] + (iz as f64 + 0.5) * res;
            let z_off = iz * plane;
            for iy in iy0..=iy1 {
                let cy_v = g.aabb_min[1] + (iy as f64 + 0.5) * res;
                let row_off = z_off + iy * sx;
                let start_bit = row_off + ix0;
                let end_bit = row_off + ix1;
                let b0 = start_bit >> 3;
                let b1 = end_bit >> 3;
                for (b, &raw_byte) in bits[b0..=b1].iter().enumerate() {
                    if raw_byte == 0 {
                        continue;
                    }
                    let mut byte = raw_byte;
                    let bi = b0 + b;
                    if bi == b0 {
                        byte &= 0xFFu8 << (start_bit & 7);
                    }
                    if bi == b1 {
                        byte &= 0xFFu8 >> (7 - (end_bit & 7));
                    }
                    while byte != 0 {
                        let tz = byte.trailing_zeros() as usize;
                        byte &= byte - 1;
                        let ix = (bi << 3) + tz - row_off;
                        let cx = g.aabb_min[0] + (ix as f64 + 0.5) * res;
                        let vc = [cx, cy_v, cz];
                        if hits_aabb(vc, hv) && refine_voxel(vc) {
                            return 1;
                        }
                    }
                }
            }
        }
        if any_oob { -1 } else { 0 }
    }

    pub(super) fn col_known_free_count(&self, col: usize, z_lo: f64, z_hi: f64) -> usize {
        let g = self.grid;
        let sz = g.size_z as i64;
        let raw_lo = g.axes[2].index(z_lo);
        let raw_hi = g.axes[2].index(z_hi);
        if raw_hi < 0 || raw_lo >= sz || raw_lo > raw_hi {
            return 0;
        }
        let lo = raw_lo.clamp(0, sz - 1) as usize;
        let hi = raw_hi.clamp(0, sz - 1) as usize;
        if let Some(cache) = self.support_cache {
            if cache.is_valid_for(g)
                && cache.has_kf
                && col < cache.kf_z_cols.len()
                && (sz as usize) <= 128
            {
                return (cache.kf_z_cols[col] & z_range_mask_u128(lo, hi)).count_ones() as usize;
            }
        }
        if self.known_free_bits.len().saturating_mul(8) < g.cell_count {
            return 0;
        }
        let plane = (g.size_x as usize) * (g.size_y as usize);
        let mut cnt = 0usize;
        for iz in lo..=hi {
            let lin = iz * plane + col;
            if (self.known_free_bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                cnt += 1;
            }
        }
        cnt
    }

    pub(super) fn col_has_known_free(&self, col: usize, z_lo: f64, z_hi: f64) -> bool {
        self.col_known_free_count(col, z_lo, z_hi) > 0
    }

    /// Return the support Z-bitmask in `iz_lo..=iz_hi` for column `col` (`sz <= 128`).
    #[inline]
    pub(super) fn col_support_mask(&self, col: usize, plane: usize, iz_lo: usize, iz_hi: usize) -> u128 {
        if self.support_z_cols.len() >= plane {
            return self.support_z_cols[col] & z_range_mask_u128(iz_lo, iz_hi);
        }
        let mut bits = 0u128;
        for iz in iz_lo..=iz_hi {
            let lin = iz * plane + col;
            if (self.support_bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                bits |= 1u128 << iz;
            }
        }
        bits
    }

    /// Detects a verified rising stair tread strictly ahead along `heading` without
    /// confirmed drop-off air in the intervening shadow, returning a bounded nose-up pitch.
    pub fn rising_tread_ahead(
        &self,
        pos: [f64; 3],
        heading: f64,
        ref_pitch: f64,
        max_dist_m: f64,
    ) -> Option<f64> {
        self.tread_ahead(pos, heading, ref_pitch, max_dist_m, true)
    }

    pub(super) fn tread_ahead(
        &self,
        pos: [f64; 3],
        heading: f64,
        ref_pitch: f64,
        max_dist_m: f64,
        ascending: bool,
    ) -> Option<f64> {
        let profile = self.grid.body_profile?;
        let g = self.grid;
        if !self.has_surface_layers()
            || !g.valid
            || !finite_vec3(pos)
            || !heading.is_finite()
            || !max_dist_m.is_finite()
            || max_dist_m <= 0.0
        {
            return None;
        }
        let res = g.resolution.max(0.02);
        let sx = g.size_x as usize;
        let sy = g.size_y as usize;
        let sz = g.size_z as usize;
        if sx == 0 || sy == 0 || sz == 0 || sz > 128 {
            return None;
        }
        let plane = sx * sy;
        let gp = g.to_grid_point(pos);
        let gyaw = heading + g.grid_from_planning_yaw;
        let (sh, ch) = gyaw.sin_cos();
        let est_floor_z = gp[2] - profile.support_height_m;
        let c_ix = g.axes[0].index(gp[0]);
        let c_iy = g.axes[1].index(gp[1]);
        let in_center = c_ix >= 0 && c_ix < sx as i64 && c_iy >= 0 && c_iy < sy as i64;
        let floor_z = if in_center {
            let lo = g.axes[2].index(est_floor_z - 0.16).clamp(0, sz as i64 - 1) as usize;
            let hi = g.axes[2].index(est_floor_z + 0.16).clamp(0, sz as i64 - 1) as usize;
            let col = (c_iy as usize) * sx + (c_ix as usize);
            let mut bits = self.col_support_mask(col, plane, lo, hi);
            let mut best: Option<(f64, f64)> = None;
            while bits != 0 {
                let iz = bits.trailing_zeros() as usize;
                bits &= bits - 1;
                let zc = g.aabb_min[2] + (iz as f64 + 0.5) * res;
                let err = (zc - est_floor_z).abs();
                if best.is_none_or(|(be, _)| err < be) {
                    best = Some((err, zc));
                }
            }
            best.map_or(est_floor_z, |(_, zc)| zc)
        } else {
            est_floor_z
        };

        let (band_lo_r, band_hi_r) = if ascending {
            (
                g.axes[2].index(floor_z + 0.06),
                g.axes[2].index(floor_z + (profile.max_step_height_m * 2.2).max(0.55)),
            )
        } else {
            let min_drop = 0.10_f64.max(res + 0.02);
            let max_drop = (profile.max_step_height_m * 2.5).max(0.60);
            let floor_iz_r = g.axes[2].index(floor_z);
            let mut hi = g.axes[2].index(floor_z - min_drop);
            if floor_iz_r >= 0 {
                hi = hi.min(floor_iz_r - 1);
            }
            (g.axes[2].index(floor_z - max_drop), hi)
        };
        if band_hi_r < 0 || band_lo_r >= sz as i64 || band_lo_r > band_hi_r {
            return None;
        }
        let band_lo = band_lo_r.clamp(0, sz as i64 - 1) as usize;
        let band_hi = band_hi_r.clamp(0, sz as i64 - 1) as usize;
        let same_lo = g.axes[2].index(floor_z - 0.06).clamp(0, sz as i64 - 1) as usize;
        let same_hi = g.axes[2].index(floor_z + 0.08).clamp(0, sz as i64 - 1) as usize;
        let (drop_lo, drop_hi) = (floor_z - 0.30, floor_z - res);

        let sup_band_z = |ix: usize, iy: usize| -> Option<f64> {
            let col = iy * sx + ix;
            if !ascending && same_lo <= same_hi && self.col_support_mask(col, plane, same_lo, same_hi) != 0 {
                return None;
            }
            let bits = self.col_support_mask(col, plane, band_lo, band_hi);
            if bits == 0 {
                return None;
            }
            let iz = if ascending {
                bits.trailing_zeros() as usize
            } else {
                127 - bits.leading_zeros() as usize
            };
            Some(g.aabb_min[2] + (iz as f64 + 0.5) * res)
        };

        let lat_off = (0.5 * profile.track_half_m).max(0.08);
        let step_d = res.max(0.05);
        let dist_cap = max_dist_m.clamp(0.10, if ascending { 1.15 } else { 1.50 });
        let steps = (dist_cap / step_d).ceil() as usize;
        let max_pitch = profile.max_climb_pitch_rad.clamp(0.65, 0.78);
        let pitch_hint = if !ref_pitch.is_finite() {
            0.0
        } else if ascending {
            ref_pitch.clamp(0.0, max_pitch)
        } else {
            ref_pitch.clamp(-max_pitch, 0.0)
        };
        for i in 1..=steps {
            let d = (i as f64 * step_d).min(dist_cap);
            let fx = gp[0] + d * ch;
            let fy = gp[1] + d * sh;
            let ix = g.axes[0].index(fx);
            let iy = g.axes[1].index(fy);
            if ix < 0 || ix >= sx as i64 || iy < 0 || iy >= sy as i64 {
                return None;
            }
            if ascending
                && self.col_has_known_free((iy as usize) * sx + (ix as usize), drop_lo, drop_hi)
            {
                return None;
            }
            let center_z = sup_band_z(ix as usize, iy as usize);
            let side_z = |sgn: f64| -> Option<f64> {
                let six = g.axes[0].index(fx - sgn * lat_off * sh);
                let siy = g.axes[1].index(fy + sgn * lat_off * ch);
                if six < 0 || six >= sx as i64 || siy < 0 || siy >= sy as i64 {
                    return None;
                }
                sup_band_z(six as usize, siy as usize)
            };
            let hit_z = match (center_z, side_z(1.0), side_z(-1.0)) {
                (Some(cz), _, _) => Some(cz),
                (None, Some(lz), Some(rz)) if (lz - rz).abs() <= profile.max_step_height_m => {
                    Some(0.5 * (lz + rz))
                }
                _ => None,
            };
            if let Some(hz) = hit_z {
                let raw = (hz - floor_z).atan2(d.max(res));
                let pitch = if ascending {
                    raw.max(pitch_hint).clamp(0.18, max_pitch)
                } else {
                    raw.min(pitch_hint).clamp(-max_pitch, -0.18)
                };
                return Some(pitch);
            }
        }
        None
    }

}
