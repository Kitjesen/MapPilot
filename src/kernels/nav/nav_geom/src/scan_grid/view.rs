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

    #[inline]
    pub fn has_surface_layers(&self) -> bool {
        let req = self.grid.cell_count.div_ceil(8);
        req > 0 && self.support_bits.len() >= req && self.obstacle_bits.len() >= req
    }

    #[inline(always)]
    pub fn has_full_body(&self) -> bool {
        self.has_surface_layers() && self.grid.body_profile().is_some()
    }

    #[inline(always)]
    pub(super) fn col_index(&self, x: f64, y: f64) -> Option<usize> {
        let g = self.grid;
        let ix = g.axes[0].index(x);
        let iy = g.axes[1].index(y);
        (ix >= 0 && ix < g.size_x as i64 && iy >= 0 && iy < g.size_y as i64)
            .then(|| (iy as usize) * (g.size_x as usize) + (ix as usize))
    }

    #[inline(always)]
    pub(super) fn z_index_band(&self, z_lo: f64, z_hi: f64) -> Option<(usize, usize)> {
        let g = self.grid;
        let sz = g.size_z as i64;
        if sz <= 0 {
            return None;
        }
        let raw_lo = g.axes[2].index(z_lo);
        let raw_hi = g.axes[2].index(z_hi);
        (raw_hi >= 0 && raw_lo < sz && raw_lo <= raw_hi).then(|| {
            (
                raw_lo.clamp(0, sz - 1) as usize,
                raw_hi.clamp(0, sz - 1) as usize,
            )
        })
    }

    #[inline(always)]
    pub(super) fn has_known_free_layer(&self) -> bool {
        let g = self.grid;
        self.support_cache
            .filter(|c| c.is_valid_for(g))
            .map_or_else(
                || self.known_free_bits.len().saturating_mul(8) >= g.cell_count,
                |c| c.has_kf,
            )
    }

    /// Grounded full-body 3D occupancy check: snaps to 4-wheel support when observed,
    /// returning `(occ, support_query)`.
    #[inline]
    pub fn grounded_pose_occupancy_sc(
        &self,
        pos: [f64; 3],
        cy: f64,
        sy: f64,
        pitch_sin: f64,
        snap_z: bool,
        blocked_is_occ: bool,
    ) -> (i32, SupportQueryFast) {
        let sq = self.query_4wheel_support_fast([pos[0], pos[1]], cy, sy, pos[2], pitch_sin);
        let occ = match sq {
            SupportQueryFast::Supported(sf) => {
                let z = if snap_z { sf.pose.base_z } else { pos[2] };
                self.full_body_occupancy_3d_sc(
                    [pos[0], pos[1], z],
                    cy,
                    sy,
                    sf.pitch_sin,
                    sf.pitch_cos,
                    sf.roll_sin,
                    sf.roll_cos,
                )
            }
            SupportQueryFast::Blocked if blocked_is_occ => 1,
            SupportQueryFast::Unobserved | SupportQueryFast::Blocked => {
                let sp = if pitch_sin.is_finite() {
                    pitch_sin.clamp(-1.0, 1.0)
                } else {
                    0.0
                };
                let cp = (1.0 - sp * sp).max(0.0).sqrt();
                self.full_body_occupancy_3d_sc(pos, cy, sy, sp, cp, 0.0, 1.0)
            }
        };
        (occ, sq)
    }

    /// Zero-trig version of `has_step_deviation` accepting precomputed `(cy, sy)`.
    #[inline]
    pub fn has_step_deviation_sc(
        &self,
        xy: [f64; 2],
        cy: f64,
        sy: f64,
        sp: SupportPose3d,
        ref_base_z: f64,
    ) -> bool {
        let g = self.grid;
        let res = g.resolution;
        let tr = g.body_profile.as_ref().map_or(0.20, |p| p.track_half_m.max(0.10));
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
        let Some(profile) = g.body_profile.as_ref() else {
            return false;
        };
        let sx = g.size_x as usize;
        let sy_u = g.size_y as usize;
        let sz = g.size_z as usize;
        let plane = sx * sy_u;
        if sz == 0 || sz > 128 || self.support_z_cols.len() < plane {
            return false;
        }
        let floor_z = ref_base_z - profile.support_height_m;
        let Some((z_lo, z_hi)) =
            self.z_index_band(floor_z + 0.10, floor_z + profile.max_step_height_m + 0.08)
        else {
            return false;
        };
        let z_mask = z_range_mask_u128(z_lo, z_hi);
        let wb = profile.wheelbase_half_m.max(0.15);
        for ox in [0.0, wb, -wb] {
            if let Some(col) = self.col_index(xy[0] + ox * cy, xy[1] + ox * sy) {
                if (self.support_z_cols[col] & z_mask) != 0 {
                    return true;
                }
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
        let (sy, cy) = yaw.sin_cos();
        self.has_step_deviation_sc(xy, cy, sy, sp, ref_base_z)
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
    pub fn cylinder_offset(&self) -> f64 {
        self.grid.cylinder_offset()
    }

    /// True when classified floor/stair support exists OR downward known-free rays observe
    /// a sub-ground void below `robot_z - support_h - 0.15 m`. False only on empty or
    /// obstacle-only floorless scans without cliff evidence.
    pub fn has_ground_or_void(&self, robot_z: f64, support_h: f64) -> bool {
        let Some(sc) = self.support_cache else {
            return self.support_bits.iter().any(|&b| b != 0);
        };
        if sc.has_support {
            return true;
        }
        if !sc.has_kf || !robot_z.is_finite() || !support_h.is_finite() {
            return false;
        }
        let res = self.grid.resolution();
        if !res.is_finite() || res <= 0.0 {
            return false;
        }
        let k_f = ((robot_z - support_h.max(0.0) - 0.15 - self.grid.aabb_min()[2]) / res).floor();
        if k_f < 0.0 {
            return false;
        }
        let k = (k_f as usize).min(sc.sz.saturating_sub(1));
        let mask = if k >= 127 { u128::MAX } else { (1u128 << (k + 1)) - 1 };
        sc.kf_z_cols.iter().any(|&c| (c & mask) != 0)
    }

    /// 3D turn clearance check; uses classified 3D full-body obstacle layers when available so
    /// stair treads in `support_bits` never falsely block turns.
    pub fn turn_clear(&self, pos: [f64; 3], yaw: f64, target_yaw: f64) -> bool {
        self.turn_clear_horizon(pos, yaw, target_yaw, 0.0)
    }

    /// 3D turn clearance check with spatiotemporal dynamic prediction checking over
    /// `[0.0, duration_s.clamp(0.0, 2.0)]`.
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
        let full_body = self.has_full_body();
        let (mut cur_z, mut cur_pitch, mut cur_roll) = if full_body {
            match self.query_4wheel_support_pitched([pos[0], pos[1]], start_yaw, pos[2], 0.0) {
                SupportQuery::Supported(sp) => (sp.base_z, sp.pitch, sp.roll),
                _ => (pos[2], 0.0, 0.0),
            }
        } else {
            (pos[2], 0.0, 0.0)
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
            let occ = if full_body {
                match self.query_4wheel_support_pitched(
                    [pos[0], pos[1]],
                    sample_yaw,
                    cur_z,
                    cur_pitch,
                ) {
                    SupportQuery::Supported(sp) => {
                        (cur_z, cur_pitch, cur_roll) = (sp.base_z, sp.pitch, sp.roll);
                    }
                    SupportQuery::Unobserved => {}
                    SupportQuery::Blocked => return false,
                }
                self.full_body_occupancy_3d([pos[0], pos[1], cur_z], sample_yaw, cur_pitch, cur_roll)
            } else {
                self.cylinder_occupancy(pos, sample_yaw)
            };
            if occ != 0 {
                return false;
            }
            if check_dyn {
                let dz = if full_body {
                    self.grid.cylinder_offset * cur_pitch.sin()
                } else {
                    0.0
                };
                let cur_rf = [cur_z - dz, cur_z + dz];
                if i > 0 {
                    let t0 = end_t * ((i - 1) as f64) / (steps as f64);
                    let t1 = end_t * (i as f64) / (steps as f64);
                    if self.grid.timed_prediction_intersects_pitched(
                        [pos[0], pos[1], prev_z],
                        prev_yaw,
                        prev_rf,
                        [pos[0], pos[1], cur_z],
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
        true
    }

    #[inline(always)]
    pub(super) fn xy_index_box(&self, x: f64, y: f64, pad: f64) -> Option<(usize, usize, usize, usize)> {
        let g = self.grid;
        if g.size_x <= 0 || g.size_y <= 0 {
            return None;
        }
        let ix0 = g.axes[0].index(x - pad).max(0);
        let ix1 = g.axes[0].index(x + pad).min(g.size_x as i64 - 1);
        let iy0 = g.axes[1].index(y - pad).max(0);
        let iy1 = g.axes[1].index(y + pad).min(g.size_y as i64 - 1);
        (ix0 <= ix1 && iy0 <= iy1).then_some((ix0 as usize, ix1 as usize, iy0 as usize, iy1 as usize))
    }

    fn has_measured_in_box(&self, x: f64, y: f64, xy_pad: f64, z_lo: f64, z_hi: f64) -> bool {
        let g = self.grid;
        if !g.valid() || !g.collision_valid || self.bits.measured.is_empty() {
            return false;
        }
        let (Some((ix0, ix1, iy0, iy1)), Some((iz0, iz1))) =
            (self.xy_index_box(x, y, xy_pad), self.z_index_band(z_lo, z_hi))
        else {
            return false;
        };
        let sx = g.size_x as usize;
        let plane = sx * (g.size_y as usize);
        (iz0..=iz1).any(|iz| {
            let z_off = iz * plane;
            (iy0..=iy1).any(|iy| {
                let row = z_off + iy * sx;
                (ix0..=ix1).any(|ix| ScanGrid::measured_linear(self.bits.measured, row + ix))
            })
        })
    }

    /// Checks whether observed measured floor voxels exist beneath `(pos[0], pos[1])`
    /// (±0.15 m XY) within `[pos[2] - support_height_m - 0.25, pos[2] - support_height_m + 0.25]`.
    pub fn has_ground_support(&self, pos: [f64; 3], support_height_m: f64) -> bool {
        if !finite_vec3(pos) || !support_height_m.is_finite() || support_height_m <= 0.05 {
            return false;
        }
        let floor_z = pos[2] - support_height_m;
        self.has_measured_in_box(pos[0], pos[1], 0.15, floor_z - 0.25, floor_z + 0.25)
    }

    /// True when `pos` falls inside the local 3D grid AABB.
    #[inline]
    pub fn contains_point(&self, pos: [f64; 3]) -> bool {
        let g = self.grid;
        g.valid()
            && finite_vec3(pos)
            && pos[0] >= g.aabb_min_eps[0]
            && pos[0] <= g.aabb_max_eps[0]
            && pos[1] >= g.aabb_min_eps[1]
            && pos[1] <= g.aabb_max_eps[1]
            && pos[2] >= g.aabb_min_eps[2]
            && pos[2] <= g.aabb_max_eps[2]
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
        let g = self.grid;
        if !finite_vec3(pos)
            || !support_height_m.is_finite()
            || support_height_m <= 0.05
            || !min_drop_m.is_finite()
            || min_drop_m <= 0.0
        {
            return false;
        }
        let expected_floor_z = pos[2] - support_height_m;
        if pos[0] < g.aabb_min[0]
            || pos[0] > g.aabb_max[0]
            || pos[1] < g.aabb_min[1]
            || pos[1] > g.aabb_max[1]
            || expected_floor_z < g.aabb_min[2]
            || expected_floor_z > g.aabb_max[2]
            || self.has_ground_support(pos, support_height_m)
        {
            return false;
        }
        self.has_measured_in_box(
            pos[0],
            pos[1],
            0.15,
            g.aabb_min[2],
            expected_floor_z - min_drop_m,
        )
    }

    /// True if measured obstacle voxels lie along the sensor-to-floor sightline from `from`
    /// to `to`'s floor footprint.
    pub fn ray_occluded(&self, from: [f64; 3], to: [f64; 3], support_height_m: f64) -> bool {
        let g = self.grid;
        if !g.valid()
            || !g.collision_valid
            || !finite_vec3(from)
            || !finite_vec3(to)
            || !support_height_m.is_finite()
            || self.bits.measured.is_empty()
            || g.size_x <= 0
            || g.size_y <= 0
            || g.size_z <= 0
        {
            return false;
        }
        let dist_xy = (to[0] - from[0]).hypot(to[1] - from[1]);
        if dist_xy <= 0.22 {
            return false;
        }
        let target_floor_z = to[2] - support_height_m.max(0.05);
        let (start_d, end_d) = (0.12_f64, dist_xy - 0.08);
        let samples = ((end_d - start_d) / g.resolution.max(0.05)).ceil().max(1.0) as usize;
        let plane = (g.size_x as usize) * (g.size_y as usize);
        for i in 0..=samples {
            let t = (start_d + (end_d - start_d) * (i as f64) / (samples as f64)) / dist_xy;
            let ray_z = from[2] + t * (target_floor_z - from[2]);
            let (z_lo, z_hi) = if target_floor_z > from[2] {
                ((ray_z - 0.10).max(from[2] + 0.05), (ray_z + 0.10).min(target_floor_z - 0.05))
            } else {
                ((ray_z - 0.10).max(target_floor_z + 0.08), (ray_z + 0.10).min(from[2] + 0.05))
            };
            let (Some(xy_off), Some((iz0, iz1))) = (
                self.col_index(from[0] + t * (to[0] - from[0]), from[1] + t * (to[1] - from[1])),
                (z_lo <= z_hi).then(|| self.z_index_band(z_lo, z_hi)).flatten(),
            ) else {
                continue;
            };
            if (iz0..=iz1).any(|iz| ScanGrid::measured_linear(self.bits.measured, iz * plane + xy_off)) {
                return true;
            }
        }
        false
    }

    #[inline]
    pub fn pose_clear(&self, pos: [f64; 3], yaw: f64) -> bool {
        if !self.grid.valid() || !finite_vec3(pos) || !yaw.is_finite() {
            return false;
        }
        if self.has_full_body() {
            let (sy, cy) = yaw.sin_cos();
            let (occ, sq) = self.grounded_pose_occupancy_sc(pos, cy, sy, 0.0, true, true);
            if occ != 0 {
                return false;
            }
            if self.grid.check_obstacle && !self.grid.predictions.is_empty() {
                let (z, pitch_sin) = match sq {
                    SupportQueryFast::Supported(sf) => (sf.pose.base_z, sf.pitch_sin),
                    _ => (pos[2], 0.0),
                };
                let p = [pos[0], pos[1], z];
                let dz = self.grid.cylinder_offset * pitch_sin;
                let z_rf = [z - dz, z + dz];
                if self.grid.timed_prediction_intersects_pitched(
                    p, yaw, z_rf, p, yaw, z_rf, 0.0, 0.0,
                ) {
                    return false;
                }
            }
            return true;
        }
        if self.grid.check_obstacle
            && self.grid.timed_prediction_intersects(pos, yaw, pos, yaw, 0.0, 0.0)
        {
            return false;
        }
        self.cylinder_occupancy(pos, yaw) == 0
    }

    /// Estimate consistent ahead stair/ramp pitch (rad) from classified multi-level support.
    #[inline]
    pub fn estimate_forward_pitch(
        &self,
        pos: [f64; 3],
        heading: f64,
        _support_height_m: f64,
    ) -> f64 {
        if self.has_surface_layers() {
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
        0.0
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
    fn eval_cache_cell_z_uv(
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

    /// Select the closest raw and recovered support layers in cached column `col`.
    /// Returns `(center_raw_z, chosen_cell_and_z)`.
    #[inline(always)]
    fn pick_cached_layer(
        cache: &SupportSurfaceCache,
        col: usize,
        wref: f64,
        iz_lo: usize,
        iz_hi: usize,
        d: BodyProfileDerived,
    ) -> (Option<f64>, Option<(SupportLayerCell, f64)>) {
        let aabb_min_z = cache.aabb_min_z;
        let res = d.res;
        let p = cache.primary[col];
        let f_iz = (wref - aabb_min_z) * d.inv_res - 0.5;
        let prefer_up = f_iz >= f_iz.round();
        let mut best_raw: Option<(SupportLayerCell, f64, f64)> = None;
        let mut best_rec: Option<(SupportLayerCell, f64, f64)> = None;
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
        let dropped = ch.is_none_or(|hz| hz < wref - d.drop_tol);
        let mut chosen = best_raw.map(|(c, z, _)| (c, z));
        if ch.is_none_or(|hz| hz < wref - 0.12) {
            if let Some((rc, rz, rerr)) = best_rec {
                let better = best_raw.is_none_or(|(_, _, cerr)| rerr < cerr);
                if better && (dropped || (rc.flags & SUP_AGREE2) != 0) {
                    chosen = Some((rc, rz));
                }
            }
        }
        (ch, chosen)
    }

    /// Authoritative zero-trig 4-wheel support query using `SupportSurfaceCache` when attached.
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
        let (Some(profile), Some(d)) = (g.body_profile.as_ref(), g.body_derived.as_ref()) else {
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
            || g.size_z > 128
        {
            return SupportQueryFast::Blocked;
        }
        let cache = self.support_cache.filter(|c| c.is_valid_for(g));
        if cache.is_none() && !self.has_surface_layers() {
            return SupportQueryFast::Blocked;
        }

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
        let ref_floor_z = ref_base_z - profile.support_height_m;
        let iz_lo = g.axes[2].index_clamped(ref_floor_z - d.max_dz_m, sz_last);
        let iz_hi = g.axes[2].index_clamped(ref_floor_z + d.max_dz_m, sz_last);

        if let Some(cache) = cache {
            let sx_u = cache.sx;
            let sx_f = sx_u as f64;
            let sy_f = cache.sy as f64;
            let aabb_min_z = cache.aabb_min_z;

            let fcx = wb_xy * cy;
            let fsy = wb_xy * sy;
            let lcx = d.tr * cy;
            let lsy = d.tr * sy;
            let ax0_inv = g.axes[0].inv_resolution;
            let ax0_off = g.axes[0].origin_cell;
            let ax1_inv = g.axes[1].inv_resolution;
            let ax1_off = g.axes[1].origin_cell;
            let fx0 = (xy[0] + fcx - lsy) * ax0_inv - ax0_off;
            let fy0 = (xy[1] + fsy + lcx) * ax1_inv - ax1_off;
            let fx1 = (xy[0] + fcx + lsy) * ax0_inv - ax0_off;
            let fy1 = (xy[1] + fsy - lcx) * ax1_inv - ax1_off;
            let fx2 = (xy[0] - fcx - lsy) * ax0_inv - ax0_off;
            let fy2 = (xy[1] - fsy + lcx) * ax1_inv - ax1_off;
            let fx3 = (xy[0] - fcx + lsy) * ax0_inv - ax0_off;
            let fy3 = (xy[1] - fsy - lcx) * ax1_inv - ax1_off;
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

            // Hot fast-path: all 4 wheels sit on identical single-layer flat raw support.
            let ref_f = ref_floor_z + wb_xy * tan_hint;
            let ref_r = ref_floor_z - wb_xy * tan_hint;
            if p0 == p1
                && p0 == p2
                && p0 == p3
                && (p0.flags & (SUP_MULTI_LAYER | SUP_DESPIKED | SUP_RAW_CENTER)) == SUP_RAW_CENTER
                && (p0.gx_q6 | p0.gy_q6) == 0
            {
                let z0i = p0.raw_iz as usize;
                if z0i >= iz_lo
                    && z0i <= iz_hi
                    && aabb_min_z + (z0i as f64 + 0.5) * res >= ref_f.max(ref_r) - d.drop_tol
                {
                    let mean_floor = aabb_min_z + (p0.z_smooth_q8 as f64) * (1.0 / 256.0);
                    return SupportQueryFast::Supported(SupportPoseFast {
                        pose: SupportPose3d {
                            base_z: mean_floor + profile.support_height_m,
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
            }
            let flags_or = p0.flags | p1.flags | p2.flags | p3.flags;
            let flags_and = p0.flags & p1.flags & p2.flags & p3.flags;
            if (flags_or & SUP_MULTI_LAYER) == 0 && (flags_and & SUP_RAW_CENTER) != 0 {
                let z0i = p0.raw_iz as usize;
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
            xy,
            cy,
            sy,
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
    fn finish_4wheel_fast(
        profile: &BodyProfile3d,
        d: &BodyProfileDerived,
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
                base_z: mean_floor + profile.support_height_m,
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

    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    fn query_4wheel_support_slow(
        &self,
        cache: Option<&SupportSurfaceCache>,
        profile: &BodyProfile3d,
        d: &BodyProfileDerived,
        xy: [f64; 2],
        cy: f64,
        sy: f64,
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
        let sx_u = g.size_x as usize;
        let sy_u = g.size_y as usize;
        let plane = sx_u * sy_u;
        let res = d.res;
        let inv_res = d.inv_res;
        let aabb_min_z = g.aabb_min[2];
        let has_sup_cols = self.support_z_cols.len() >= plane;
        let z_sup_mask = z_range_mask_u128(iz_lo, iz_hi);

        let offsets = [(wb_xy, d.tr), (wb_xy, -d.tr), (-wb_xy, d.tr), (-wb_xy, -d.tr)];
        let mut wz_arr = [None::<f64>; 4];
        let mut obs_cols: [Option<(usize, f64, f64)>; 4] = [None; 4];
        let mut drop_cols: [Option<(usize, f64, Option<f64>, Option<f64>)>; 4] = [None; 4];
        let mut observed = 0u8;
        let mut any_dropped = false;

        for (wi, &(ox, oy)) in offsets.iter().enumerate() {
            let wx = xy[0] + ox * cy - oy * sy;
            let wy = xy[1] + ox * sy + oy * cy;
            let ix0 = g.axes[0].index(wx);
            let iy0 = g.axes[1].index(wy);
            if ix0 < 0 || ix0 >= sx_i || iy0 < 0 || iy0 >= sy_i {
                return SupportQueryFast::Blocked;
            }
            let (ix_u, iy_u) = (ix0 as usize, iy0 as usize);
            let col = iy_u * sx_u + ix_u;
            let wheel_ref_z = ref_floor_z + ox * tan_hint;

            let (center_hit, chosen_raw, chosen_smooth) = if let Some(cache) = cache {
                let (ch, chosen) =
                    Self::pick_cached_layer(cache, col, wheel_ref_z, iz_lo, iz_hi, *d);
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
                // Direct single-column fallback when synthetic test views omit SupportSurfaceCache.
                let mask = if has_sup_cols {
                    self.support_z_cols[col] & z_sup_mask
                } else {
                    let mut m = 0u128;
                    let mut lin = iz_lo * plane + col;
                    for iz in iz_lo..=iz_hi {
                        if (self.support_bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                            m |= 1u128 << iz;
                        }
                        lin += plane;
                    }
                    m
                };
                let z_w = if mask == 0 {
                    None
                } else if (mask & (mask - 1)) == 0 {
                    Some(aabb_min_z + (mask.trailing_zeros() as f64 + 0.5) * res)
                } else {
                    let f_iz = (wheel_ref_z - aabb_min_z) * inv_res - 0.5;
                    let iz_c = (f_iz.round() as isize).clamp(iz_lo as isize, iz_hi as isize) as usize;
                    closest_bit_to(mask, iz_c, f_iz >= iz_c as f64)
                        .map(|iz| aabb_min_z + (iz as f64 + 0.5) * res)
                };
                (z_w, z_w, z_w)
            };

            let center_dropped = center_hit.is_none_or(|hz| hz < wheel_ref_z - d.drop_tol);
            if center_dropped {
                any_dropped = true;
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
        if any_dropped {
            let has_kf = self.has_known_free_layer();
            let slab_tol = (res * 1.5).max(0.12);
            for &(col, wheel_ref_z, center_hit, recovered_hit) in drop_cols.iter().flatten() {
                let on_elevated_slab = has_kf
                    && obs_cols
                        .iter()
                        .flatten()
                        .filter(|&&(ocol, z_w, obs_ref_z)| {
                            (z_w - obs_ref_z).abs() <= slab_tol
                                && self.col_is_elevated_slab(ocol, z_w - d.max_dz_m - 0.15, z_w - d.drop_tol)
                        })
                        .count()
                        >= 2;

                if let Some(hz) = recovered_hit {
                    if has_kf {
                        if on_elevated_slab {
                            if self.col_has_known_free(col, hz - 0.45 * res, hz + 0.45 * res) {
                                return SupportQueryFast::Blocked;
                            }
                        } else {
                            let (lo, hi) = if let Some(cz) = center_hit {
                                (cz - d.max_dz_m - 0.15, cz - slab_tol)
                            } else {
                                (
                                    wheel_ref_z - d.max_dz_m - 0.15,
                                    (hz - slab_tol).min(wheel_ref_z - d.drop_tol),
                                )
                            };
                            if self.col_known_free_count(col, lo, hi) >= 2 {
                                return SupportQueryFast::Blocked;
                            }
                        }
                    }
                } else {
                    if has_kf
                        && self.col_has_drop_air(
                            col,
                            on_elevated_slab,
                            (wheel_ref_z - 0.06, wheel_ref_z + 0.45 * res),
                            (wheel_ref_z - d.max_dz_m - 0.15, wheel_ref_z - d.drop_tol),
                        )
                    {
                        return SupportQueryFast::Blocked;
                    }
                    if !has_kf
                        && !on_elevated_slab
                        && self.col_has_lower_surface(
                            col,
                            wheel_ref_z - d.max_dz_m - 0.60,
                            wheel_ref_z - 0.35,
                        )
                    {
                        return SupportQueryFast::Blocked;
                    }
                }
            }
        }

        if observed < 4 {
            return SupportQueryFast::Unobserved;
        }
        Self::finish_4wheel_fast(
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
        if !self.grid.valid
            || !finite_vec3(base_pos)
            || !yaw.is_finite()
            || !pitch.is_finite()
            || !roll.is_finite()
        {
            return -1;
        }
        let (sy, cy) = yaw.sin_cos();
        let (sp, cp) = pitch.sin_cos();
        let (sr, cr) = roll.sin_cos();
        self.full_body_occupancy_3d_sc(base_pos, cy, sy, sp, cp, sr, cr)
    }

    /// Zero-trig fused single-pass lower+upper 3D OBB occupancy query with 4x4 `obs_block4_z`
    /// coarse early-out (~10 ns in open space), exact 15-axis SAT, and `NavTerrain` sub-voxel
    /// `hit_bounds` refinement.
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
        if let (Some(cache), Some(d)) = (self.support_cache, g.body_derived.as_ref()) {
            if g.valid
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
                let (ax, ay, pad_z) = if sp == 0.0 && sr == 0.0 {
                    (
                        d.union_hl * cy.abs() + d.union_hw * sy.abs(),
                        d.union_hl * sy.abs() + d.union_hw * cy.abs(),
                        0.0,
                    )
                } else {
                    let z_max_abs = d.union_z_min.abs().max(d.union_z_max.abs());
                    (
                        d.union_hl * (cp * cy).abs()
                            + d.union_hw * (-sp * sr * cy - cr * sy).abs()
                            + z_max_abs * (-sp * cr * cy + sr * sy).abs(),
                        d.union_hl * (cp * sy).abs()
                            + d.union_hw * (-sp * sr * sy + cr * cy).abs()
                            + z_max_abs * (-sp * cr * sy - sr * cy).abs(),
                        d.union_hl * sp.abs() + d.union_hw * (cp * sr).abs(),
                    )
                };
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
                        base_pos, cy, sy, sp, cp, sr, cr,
                    );
                }
            }
        }
        self.full_body_occupancy_3d_sc_detailed_inner(base_pos, cy, sy, sp, cp, sr, cr)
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
        let Some((profile, d)) = self
            .has_surface_layers()
            .then(|| g.body_profile.as_ref().zip(g.body_derived.as_ref()))
            .flatten()
        else {
            return self.cylinder_occupancy_pitched(
                base_pos,
                sy.atan2(cy),
                cy,
                sy,
                g.cylinder_offset * sp,
            );
        };
        if !g.no_go_boxes.is_empty()
            && g.no_go_circles_hit(
                base_pos, cy, sy, profile.support_height_m, profile.upper_clearance_above_m,
                (profile.lower_half_length_m - profile.lower_half_width_m).max(0.0),
                profile.lower_half_width_m, &[-1.0, 0.0, 1.0],
            )
        {
            return 1;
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
        if sz_u == 0 || sz_u > 128 || self.obstacle_bits.len() * 8 < plane * sz_u {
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

        let ex = [cp * cy, cp * sy, sp];
        let ey = [-sp * sr * cy - cr * sy, -sp * sr * sy + cr * cy, cp * sr];
        let ez = [-sp * cr * cy + sr * sy, -sp * cr * sy - sr * cy, cp * cr];
        let aex = [ex[0].abs(), ex[1].abs(), ex[2].abs()];
        let aey = [ey[0].abs(), ey[1].abs(), ey[2].abs()];
        let aez = [ez[0].abs(), ez[1].abs(), ez[2].abs()];

        let low_obb = Obb3d::new_with_abs(
            [base_pos[0], base_pos[1], base_pos[2] + cz_low],
            [profile.lower_half_length_m, profile.lower_half_width_m, hz_low],
            ex, ey, ez, aex, aey, aez,
        );
        let up_obb = Obb3d::new_with_abs(
            [
                base_pos[0] + cz_up * ez[0],
                base_pos[1] + cz_up * ez[1],
                base_pos[2] + cz_up * ez[2],
            ],
            [profile.upper_half_length_m, profile.upper_half_width_m, hz_up],
            ex, ey, ez, aex, aey, aez,
        );
        let is_oob = |lo: [f64; 3], hi: [f64; 3]| {
            (0..3).any(|a| lo[a] < g.aabb_min[a] || hi[a] > g.aabb_max[a])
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
        let axis_span = |a: usize, dim: i32| -> Option<(usize, usize)> {
            let r0 = g.axes[a].index(u_lo[a] - CONTACT_EPSILON);
            let r1 = g.axes[a].index(u_hi[a] + CONTACT_EPSILON);
            (r1 >= 0 && r0 < dim as i64).then(|| (r0.clamp(0, dim as i64 - 1) as usize, r1.clamp(0, dim as i64 - 1) as usize))
        };
        let (Some((ix0, ix1)), Some((iy0, iy1)), Some((iz0, iz1))) =
            (axis_span(0, g.size_x), axis_span(1, g.size_y), axis_span(2, g.size_z))
        else {
            return -1;
        };

        let z_union_mask = z_range_mask_u128(iz0, iz1);
        let has_obs_cols = self.obstacle_z_cols.len() >= plane;
        let block_cache = has_obs_cols
            .then(|| {
                self.support_cache
                    .filter(|c| c.is_valid_for(g) && c.obs_block4_z.len() == c.bx * c.by)
            })
            .flatten();

        // Fast exact AABB u128 OR early-out when column bitmasks are present without block cache.
        if has_obs_cols && block_cache.is_none() {
            let obs_cols = self.obstacle_z_cols;
            let mut any_obs = 0u128;
            for iy in iy0..=iy1 {
                let row = iy * sx;
                for &c in &obs_cols[row + ix0..=row + ix1] {
                    any_obs |= c;
                }
            }
            if (any_obs & z_union_mask) == 0 {
                return if any_oob { -1 } else { 0 };
            }
        }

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

        let hv = [half_res; 3];
        let inv_res = d.inv_res;
        let aabb_min_x = g.aabb_min[0];
        let aabb_min_z = g.aabb_min[2];
        let (inv_e1, inv_e2) = ObbColFilter::shared_inv(&low_obb);
        let low_f = ObbColFilter::from_obb_and_inv(&low_obb, half_res, inv_e1, inv_e2);
        let up_f = ObbColFilter::from_obb_and_inv(&up_obb, half_res, inv_e1, inv_e2);

        if has_obs_cols {
            let obs_cols = self.obstacle_z_cols;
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
                if block_cache.is_none() {
                    let row_or = obs_cols[row_col + r_ix0..=row_col + r_ix1]
                        .iter()
                        .fold(0u128, |a, &c| a | c);
                    if (row_or & z_union_mask) == 0 {
                        continue;
                    }
                }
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

        // Raw Z-major bitmap fast path: precompute per-row X spans, then scan Z-outer / Y-inner
        // loading 64 contiguous X-bits per `u64` word (sequential memory access, ~25x fewer loads).
        let obs_bits = self.obstacle_bits;
        let mut row_spans = [(0u32, 0u32); 64];
        let n_rows = iy1 - iy0 + 1;
        if n_rows <= 64 {
            let mut active_rows = 0usize;
            for (ri, iy) in (iy0..=iy1).enumerate() {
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
                if let Some((r0, r1)) = match (low_span, up_span) {
                    (Some((a0, a1)), Some((b0, b1))) => Some((a0.min(b0), a1.max(b1))),
                    (Some(s), None) | (None, Some(s)) => Some(s),
                    (None, None) => None,
                } {
                    row_spans[ri] = (r0 as u32, (r1 + 1) as u32);
                    active_rows += 1;
                }
            }
            if active_rows == 0 {
                return if any_oob { -1 } else { 0 };
            }
            for iz in iz0..=iz1 {
                let z_off = iz * plane;
                let cz = aabb_min_z + (iz as f64 + 0.5) * res;
                for ri in 0..n_rows {
                    let (r0_u32, r1_excl_u32) = row_spans[ri];
                    if r0_u32 >= r1_excl_u32 {
                        continue;
                    }
                    let iy = iy0 + ri;
                    let r0 = r0_u32 as usize;
                    let r1_excl = r1_excl_u32 as usize;
                    let row_bit_base = z_off + iy * sx;
                    let mut x = r0;
                    while x < r1_excl {
                        let chunk = (r1_excl - x).min(64);
                        let mask = if chunk == 64 { u64::MAX } else { (1u64 << chunk) - 1 };
                        let mut w = load_unaligned_u64_bits(obs_bits, row_bit_base + x) & mask;
                        if w != 0 {
                            let cy_v = g.aabb_min[1] + (iy as f64 + 0.5) * res;
                            while w != 0 {
                                let ix = x + w.trailing_zeros() as usize;
                                w &= w - 1;
                                let cx = aabb_min_x + (ix as f64 + 0.5) * res;
                                let vc = [cx, cy_v, cz];
                                if hits_aabb(vc, hv) && refine_voxel(vc) {
                                    return 1;
                                }
                            }
                        }
                        x += chunk;
                    }
                }
            }
            return if any_oob { -1 } else { 0 };
        }

        // Large-footprint fallback (> 64 rows): still loads 64 bits per word along X.
        for iz in iz0..=iz1 {
            let z_off = iz * plane;
            let cz = aabb_min_z + (iz as f64 + 0.5) * res;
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
                let Some((r0, r1)) = (match (low_span, up_span) {
                    (Some((a0, a1)), Some((b0, b1))) => Some((a0.min(b0), a1.max(b1))),
                    (Some(s), None) | (None, Some(s)) => Some(s),
                    (None, None) => None,
                }) else {
                    continue;
                };
                let r1_excl = r1 + 1;
                let row_bit_base = z_off + iy * sx;
                let mut x = r0;
                while x < r1_excl {
                    let chunk = (r1_excl - x).min(64);
                    let mask = if chunk == 64 { u64::MAX } else { (1u64 << chunk) - 1 };
                    let mut w = load_unaligned_u64_bits(obs_bits, row_bit_base + x) & mask;
                    while w != 0 {
                        let ix = x + w.trailing_zeros() as usize;
                        w &= w - 1;
                        let cx = aabb_min_x + (ix as f64 + 0.5) * res;
                        let vc = [cx, cy_v, cz];
                        if hits_aabb(vc, hv) && refine_voxel(vc) {
                            return 1;
                        }
                    }
                    x += chunk;
                }
            }
        }
        if any_oob { -1 } else { 0 }
    }

    #[inline(always)]
    fn col_layer_mask(
        z_cols: &[u128],
        bits: &[u8],
        col: usize,
        plane: usize,
        iz_lo: usize,
        iz_hi: usize,
    ) -> u128 {
        if z_cols.len() >= plane {
            return z_cols[col] & z_range_mask_u128(iz_lo, iz_hi);
        }
        let mut mask = 0u128;
        for iz in iz_lo..=iz_hi {
            let lin = iz * plane + col;
            if (bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                mask |= 1u128 << iz;
            }
        }
        mask
    }

    pub(super) fn col_known_free_count(&self, col: usize, z_lo: f64, z_hi: f64) -> usize {
        let Some((lo, hi)) = self.z_index_band(z_lo, z_hi) else {
            return 0;
        };
        let g = self.grid;
        let plane = (g.size_x as usize) * (g.size_y as usize);
        let kf_cols: &[u128] = match self.support_cache {
            Some(c) if c.is_valid_for(g) && c.has_kf && col < c.kf_z_cols.len() => &c.kf_z_cols,
            _ if self.known_free_bits.len().saturating_mul(8) >= g.cell_count => &[],
            _ => return 0,
        };
        Self::col_layer_mask(kf_cols, self.known_free_bits, col, plane, lo, hi).count_ones()
            as usize
    }

    pub(super) fn col_has_known_free(&self, col: usize, z_lo: f64, z_hi: f64) -> bool {
        self.col_known_free_count(col, z_lo, z_hi) > 0
    }

    #[inline(always)]
    pub(super) fn col_is_elevated_slab(&self, col: usize, z_lo: f64, z_hi: f64) -> bool {
        self.col_known_free_count(col, z_lo, z_hi) >= 2
    }

    #[inline(always)]
    pub(super) fn col_has_drop_air(
        &self,
        col: usize,
        on_elevated_slab: bool,
        slab_band: (f64, f64),
        ground_band: (f64, f64),
    ) -> bool {
        let (lo, hi) = if on_elevated_slab { slab_band } else { ground_band };
        self.col_has_known_free(col, lo, hi)
    }

    pub(super) fn col_has_lower_surface(&self, col: usize, z_lo: f64, z_hi: f64) -> bool {
        let Some((lo, hi)) = self.z_index_band(z_lo, z_hi) else {
            return false;
        };
        let g = self.grid;
        let plane = (g.size_x as usize) * (g.size_y as usize);
        if (!self.support_bits.is_empty() || self.support_z_cols.len() >= plane)
            && self.col_support_mask(col, plane, lo, hi) != 0
        {
            return true;
        }
        self.bits.measured.len().saturating_mul(8) >= g.cell_count
            && (lo..=hi).any(|iz| ScanGrid::measured_linear(self.bits.measured, iz * plane + col))
    }

    /// Return the support Z-bitmask in `iz_lo..=iz_hi` for column `col` (`sz <= 128`).
    #[inline]
    pub(super) fn col_support_mask(
        &self,
        col: usize,
        plane: usize,
        iz_lo: usize,
        iz_hi: usize,
    ) -> u128 {
        Self::col_layer_mask(self.support_z_cols, self.support_bits, col, plane, iz_lo, iz_hi)
    }

    /// Return the obstacle Z-bitmask in `iz_lo..=iz_hi` for column `col` (`sz <= 128`).
    #[inline]
    pub(super) fn col_obs_mask(
        &self,
        col: usize,
        plane: usize,
        iz_lo: usize,
        iz_hi: usize,
    ) -> u128 {
        Self::col_layer_mask(self.obstacle_z_cols, self.obstacle_bits, col, plane, iz_lo, iz_hi)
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
        let (sh, ch) = heading.sin_cos();
        let est_floor_z = pos[2] - profile.support_height_m;
        let floor_z = self
            .col_index(pos[0], pos[1])
            .and_then(|col| {
                let (lo, hi) = self.z_index_band(est_floor_z - 0.16, est_floor_z + 0.16)?;
                let f_iz = (est_floor_z - g.aabb_min[2]) / res - 0.5;
                let iz_c = (f_iz.round() as isize).clamp(lo as isize, hi as isize) as usize;
                closest_bit_to(self.col_support_mask(col, plane, lo, hi), iz_c, f_iz > iz_c as f64)
                    .map(|iz| g.aabb_min[2] + (iz as f64 + 0.5) * res)
            })
            .unwrap_or(est_floor_z);

        let (band_lo, band_hi) = if ascending {
            self.z_index_band(floor_z + 0.06, floor_z + (profile.max_step_height_m * 2.2).max(0.55))?
        } else {
            let max_drop = (profile.max_step_height_m * 2.5).max(0.60);
            let hi_z = floor_z - 0.10_f64.max(res + 0.02);
            let (lo, mut hi) = self.z_index_band(floor_z - max_drop, hi_z)?;
            let floor_iz = g.axes[2].index(floor_z);
            if floor_iz >= 0 {
                if floor_iz == 0 {
                    return None;
                }
                hi = hi.min((floor_iz - 1) as usize);
                if lo > hi {
                    return None;
                }
            }
            (lo, hi)
        };
        let same_band = self.z_index_band(floor_z - 0.06, floor_z + 0.08);
        let (drop_lo, drop_hi) = (floor_z - 0.30, floor_z - res);

        let sup_band_z = |col: usize| -> Option<f64> {
            if !ascending
                && same_band.is_some_and(|(sl, sh)| self.col_support_mask(col, plane, sl, sh) != 0)
            {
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
            let fx = pos[0] + d * ch;
            let fy = pos[1] + d * sh;
            let col = self.col_index(fx, fy)?;
            if ascending && self.col_has_known_free(col, drop_lo, drop_hi) {
                return None;
            }
            let center_z = sup_band_z(col);
            let side_z = |sgn: f64| -> Option<f64> {
                self.col_index(fx - sgn * lat_off * sh, fy + sgn * lat_off * ch)
                    .and_then(sup_band_z)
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
