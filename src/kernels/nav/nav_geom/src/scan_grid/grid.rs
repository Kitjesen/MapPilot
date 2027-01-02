//! Owned 3D ScanGrid configuration, axis indexing, no-go regions, timed predictions,
//! and minimal flat twin-cylinder collision primitives.

use super::*;

#[derive(Clone)]
pub struct ScanGrid {
    pub(super) valid: bool,
    pub(super) check_obstacle: bool,
    pub(super) collision_valid: bool,
    pub(super) allow_boundary_departure: bool,
    pub(super) cylinder_offset: f64,
    pub(super) cylinder_radius: f64,
    pub(super) clearance_below: f64,
    pub(super) clearance_above: f64,
    pub(super) prediction_age_s: f64,
    pub(super) prediction_horizon_s: f64,
    pub(super) size_x: i32,
    pub(super) size_y: i32,
    pub(super) size_z: i32,
    pub(super) cell_count: usize,
    pub(super) resolution: f64,
    pub(super) axes: [GridAxis; 3],
    pub(super) aabb_min: [f64; 3],
    pub(super) aabb_max: [f64; 3],
    pub(super) aabb_min_eps: [f64; 3],
    pub(super) aabb_max_eps: [f64; 3],
    pub(super) no_go_boxes: Vec<LtScanNoGoBox>,
    pub(super) predictions: Vec<LtScanPrediction>,
    pub(super) body_profile: Option<BodyProfile3d>,
    pub(super) body_derived: Option<BodyProfileDerived>,
    pub(super) hit_bounds: Option<Arc<NavTerrain>>,
}

impl ScanGrid {
    #[inline]
    pub fn view<'a>(&'a self, bits: ScanBitmaps<'a>) -> ScanGridView<'a> {
        ScanGridView {
            grid: self,
            bits,
            support_bits: &[],
            obstacle_bits: &[],
            known_free_bits: &[],
            support_z_cols: &[],
            obstacle_z_cols: &[],
            support_cache: None,
            hit_bounds_override: None,
        }
    }

    pub fn from_parts(
        cfg: &LtScanGridConfig,
        no_go_boxes: Vec<LtScanNoGoBox>,
        predictions: Vec<LtScanPrediction>,
    ) -> Self {
        let cell_count = if cfg.size_x > 0 && cfg.size_y > 0 && cfg.size_z > 0 {
            (cfg.size_x as usize)
                .checked_mul(cfg.size_y as usize)
                .and_then(|xy| xy.checked_mul(cfg.size_z as usize))
                .unwrap_or(0)
        } else {
            0
        };
        let safe_res = if cfg.resolution.is_finite() && cfg.resolution > 0.0 {
            cfg.resolution
        } else {
            1.0
        };
        let axes = [
            GridAxis::new(cfg.aabb_min[0], safe_res),
            GridAxis::new(cfg.aabb_min[1], safe_res),
            GridAxis::new(cfg.aabb_min[2], safe_res),
        ];
        let axis_origin = [
            (axes[0].base as f64 + axes[0].phase) * safe_res,
            (axes[1].base as f64 + axes[1].phase) * safe_res,
            (axes[2].base as f64 + axes[2].phase) * safe_res,
        ];
        let aabb_min_eps = [
            cfg.aabb_min[0].max(axis_origin[0]) + BOUNDARY_EPSILON,
            cfg.aabb_min[1].max(axis_origin[1]) + BOUNDARY_EPSILON,
            cfg.aabb_min[2].max(axis_origin[2]) + BOUNDARY_EPSILON,
        ];
        let aabb_max_eps = [
            cfg.aabb_max[0] - BOUNDARY_EPSILON,
            cfg.aabb_max[1] - BOUNDARY_EPSILON,
            cfg.aabb_max[2] - BOUNDARY_EPSILON,
        ];

        Self {
            valid: cfg.valid != 0,
            check_obstacle: cfg.check_obstacle != 0,
            collision_valid: cfg.collision_valid != 0,
            allow_boundary_departure: cfg.allow_boundary_departure != 0,
            cylinder_offset: cfg.cylinder_offset,
            cylinder_radius: cfg.cylinder_radius,
            clearance_below: cfg.clearance_below,
            clearance_above: cfg.clearance_above,
            prediction_age_s: cfg.prediction_age_s,
            prediction_horizon_s: cfg.prediction_horizon_s,
            size_x: cfg.size_x,
            size_y: cfg.size_y,
            size_z: cfg.size_z,
            cell_count,
            resolution: cfg.resolution,
            axes,
            aabb_min: cfg.aabb_min,
            aabb_max: cfg.aabb_max,
            aabb_min_eps,
            aabb_max_eps,
            no_go_boxes,
            predictions,
            body_profile: None,
            body_derived: None,
            hit_bounds: None,
        }
    }

    pub fn with_body_profile(mut self, profile: BodyProfile3d) -> Self {
        self.body_derived = Some(BodyProfileDerived::new(profile, self.resolution));
        self.body_profile = Some(profile);
        self
    }

    #[inline]
    pub fn body_profile(&self) -> Option<BodyProfile3d> {
        self.body_profile
    }

    /// Attach sub-voxel hit bounds locally for obstacle and support refinement.
    pub fn with_hit_bounds(mut self, bounds: Arc<NavTerrain>) -> Self {
        self.hit_bounds = Some(bounds);
        self
    }

    #[inline]
    pub fn hit_bounds(&self) -> Option<&NavTerrain> {
        self.hit_bounds.as_deref()
    }

    /// Update per-tick dynamic fields in-place without reallocating the grid.
    pub fn update_dynamic_state(
        &mut self,
        allow_boundary_departure: bool,
        prediction_age_s: f64,
        prediction_horizon_s: f64,
        predictions: &[LtScanPrediction],
    ) {
        self.allow_boundary_departure = allow_boundary_departure;
        self.prediction_age_s = prediction_age_s;
        self.prediction_horizon_s = prediction_horizon_s;
        self.predictions.clear();
        self.predictions.extend_from_slice(predictions);
    }

    #[inline(always)] pub fn valid(&self) -> bool { self.valid }
    #[inline(always)] pub fn check_obstacle(&self) -> bool { self.check_obstacle }
    #[inline(always)] pub fn collision_valid(&self) -> bool { self.collision_valid }
    #[inline(always)] pub fn cylinder_radius(&self) -> f64 { self.cylinder_radius }
    #[inline(always)] pub fn cylinder_offset(&self) -> f64 { self.cylinder_offset }
    #[inline(always)] pub fn clearance_below(&self) -> f64 { self.clearance_below }
    #[inline(always)] pub fn clearance_above(&self) -> f64 { self.clearance_above }
    #[inline(always)] pub fn dimensions(&self) -> (i32, i32, i32) { (self.size_x, self.size_y, self.size_z) }
    #[inline(always)] pub fn resolution(&self) -> f64 { self.resolution }
    #[inline(always)] pub fn aabb_min(&self) -> [f64; 3] { self.aabb_min }
    #[inline(always)] pub fn no_go_boxes(&self) -> &[LtScanNoGoBox] { &self.no_go_boxes }
    #[inline(always)] pub fn predictions(&self) -> &[LtScanPrediction] { &self.predictions }
    #[inline(always)] pub fn prediction_timing(&self) -> (f64, f64) { (self.prediction_age_s, self.prediction_horizon_s) }
    #[inline(always)] pub fn cell_count(&self) -> usize { self.cell_count }

    #[inline(always)]
    pub(super) fn prediction_fraction(&self, ahead_s: f64) -> f64 {
        if self.prediction_horizon_s > 1e-9 {
            ((self.prediction_age_s + ahead_s) / self.prediction_horizon_s).clamp(0.0, 1.0)
        } else {
            0.0
        }
    }

    #[inline(always)]
    pub(super) fn occupied_linear(&self, inflated: &[u8], linear: usize) -> bool {
        if !self.collision_valid || linear >= self.cell_count {
            return true;
        }
        let byte_idx = linear >> 3;
        byte_idx >= inflated.len() || (inflated[byte_idx] & (1u8 << (linear & 7))) != 0
    }

    #[inline(always)]
    pub(super) fn measured_linear(measured: &[u8], linear: usize) -> bool {
        let byte_idx = linear >> 3;
        byte_idx < measured.len() && (measured[byte_idx] & (1u8 << (linear & 7))) != 0
    }

    #[inline(always)]
    pub(super) fn occupied_grid_state(&self, bits: ScanBitmaps<'_>, point: [f64; 3]) -> i32 {
        if !self.valid
            || !finite_vec3(point)
            || point[0] < self.aabb_min[0] + BOUNDARY_EPSILON
            || point[0] > self.aabb_max[0] - BOUNDARY_EPSILON
            || point[1] < self.aabb_min[1] + BOUNDARY_EPSILON
            || point[1] > self.aabb_max[1] - BOUNDARY_EPSILON
            || point[2] < self.aabb_min[2] + BOUNDARY_EPSILON
            || point[2] > self.aabb_max[2] - BOUNDARY_EPSILON
        {
            return -1;
        }
        let (x, y, z) = (self.axes[0].index(point[0]), self.axes[1].index(point[1]), self.axes[2].index(point[2]));
        if x < 0 || x >= self.size_x as i64 || y < 0 || y >= self.size_y as i64 || z < 0 || z >= self.size_z as i64 {
            return -1;
        }
        let linear = ((z as usize) * (self.size_y as usize) + (y as usize)) * (self.size_x as usize) + (x as usize);
        i32::from(self.occupied_linear(bits.inflated, linear))
    }

    /// Precompute the flat-Z inflated bitmap plane offset once per tick.
    #[inline]
    pub fn flat_occ_z_plane(&self, bits: ScanBitmaps<'_>, z_planning: f64) -> Option<usize> {
        if !(self.valid
            && self.check_obstacle
            && self.collision_valid
            && self.no_go_boxes.is_empty()
            && z_planning >= self.aabb_min_eps[2]
            && z_planning <= self.aabb_max_eps[2])
            || bits.inflated.len().saturating_mul(8) < self.cell_count
        {
            return None;
        }
        let iz = self.axes[2].index(z_planning) as usize;
        if iz >= self.size_z as usize {
            return None;
        }
        Some(iz * (self.size_y as usize) * (self.size_x as usize))
    }

    /// Twin-cylinder occupancy on the precomputed Z plane.
    #[inline(always)]
    pub fn cylinder_occupancy_flat(
        &self,
        inflated: &[u8],
        x: f64,
        y: f64,
        ox: f64,
        oy: f64,
        z_plane_off: usize,
    ) -> i32 {
        let (sx, sy) = (self.size_x as usize, self.size_y as usize);
        let (min_x, max_x) = (self.aabb_min_eps[0], self.aabb_max_eps[0]);
        let (min_y, max_y) = (self.aabb_min_eps[1], self.aabb_max_eps[1]);
        for (px, py) in [(x + ox, y + oy), (x - ox, y - oy)] {
            if !(px >= min_x && px <= max_x && py >= min_y && py <= max_y) {
                return -1;
            }
            let ix = self.axes[0].index(px) as usize;
            let iy = self.axes[1].index(py) as usize;
            if ix >= sx || iy >= sy {
                return -1;
            }
            let lin = z_plane_off + iy * sx + ix;
            let b_idx = lin >> 3;
            if !self.collision_valid
                || b_idx >= inflated.len()
                || (inflated[b_idx] & (1u8 << (lin & 7))) != 0
            {
                return 1;
            }
        }
        0
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub(super) fn no_go_circles_hit(
        &self,
        center: [f64; 3],
        cy: f64,
        sy: f64,
        z_below: f64,
        z_above: f64,
        offset: f64,
        radius: f64,
        signs: &[f64],
    ) -> bool {
        let r_sq = radius * radius;
        for region in &self.no_go_boxes {
            if center[2] + z_above < region.min[2] || center[2] - z_below > region.max[2] {
                continue;
            }
            for &sign in signs {
                let x = center[0] + sign * offset * cy;
                let y = center[1] + sign * offset * sy;
                let dx = (region.min[0] - x).max(0.0).max(x - region.max[0]);
                let dy = (region.min[1] - y).max(0.0).max(y - region.max[1]);
                if dx * dx + dy * dy <= r_sq {
                    return true;
                }
            }
        }
        false
    }

    #[inline]
    pub fn no_go_pose(&self, center: [f64; 3], yaw: f64, padding: f64) -> bool {
        if self.no_go_boxes.is_empty() {
            return false;
        }
        let (sy, cy) = yaw.sin_cos();
        self.no_go_circles_hit(
            center, cy, sy, self.clearance_below + padding, self.clearance_above + padding,
            self.cylinder_offset, self.cylinder_radius + padding, &[-1.0, 1.0],
        )
    }

    pub fn no_go_sweep(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> bool {
        if self.no_go_boxes.is_empty() {
            return false;
        }
        if self.no_go_pose(start, start_yaw, 0.0) || self.no_go_pose(end, end_yaw, 0.0) {
            return true;
        }
        let angle = normalize_angle(end_yaw - start_yaw);
        let (dx, dy, dz) = (end[0] - start[0], end[1] - start[1], end[2] - start[2]);
        let travel = (dx * dx + dy * dy + dz * dz).sqrt() + self.cylinder_offset * angle.abs();
        let samples = 1.max((travel / BODY_SWEEP_SPACING_M).ceil() as i32);
        let pad = travel / (2.0 * (samples as f64));
        for i in 0..samples {
            let t = ((i as f64) + 0.5) / (samples as f64);
            if self.no_go_pose(
                [start[0] + t * dx, start[1] + t * dy, start[2] + t * dz],
                start_yaw + t * angle,
                pad,
            ) {
                return true;
            }
        }
        false
    }

    #[inline]
    pub fn cylinder_occupancy(&self, bits: ScanBitmaps<'_>, center: [f64; 3], yaw: f64) -> i32 {
        if !self.valid {
            return -1;
        }
        let (s, c) = yaw.sin_cos();
        self.cylinder_occupancy_pitched(bits, center, yaw, c, s, 0.0)
    }

    #[inline(always)]
    pub fn cylinder_occupancy_pitched(
        &self,
        bits: ScanBitmaps<'_>,
        center: [f64; 3],
        yaw: f64,
        c: f64,
        s: f64,
        z_half_delta: f64,
    ) -> i32 {
        if !self.valid {
            return -1;
        }
        if !self.no_go_boxes.is_empty() && self.no_go_pose(center, yaw, 0.0) {
            return 1;
        }
        if !self.check_obstacle {
            return 0;
        }
        for sign in [1.0, -1.0] {
            let st = self.occupied_grid_state(bits, [
                center[0] + sign * self.cylinder_offset * c,
                center[1] + sign * self.cylinder_offset * s,
                center[2] + sign * z_half_delta,
            ]);
            if st != 0 {
                return st;
            }
        }
        0
    }

    pub fn prediction_intersects(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> bool {
        self.prediction_intersects_pitched(
            start,
            start_yaw,
            [start[2], start[2]],
            end,
            end_yaw,
            [end[2], end[2]],
        )
    }

    #[inline]
    fn for_each_pred_cylinder(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        start_z_rear_front: [f64; 2],
        end: [f64; 3],
        end_yaw: f64,
        end_z_rear_front: [f64; 2],
        mut test: impl FnMut(&LtScanPrediction, [f64; 2], [f64; 2], f64) -> bool,
    ) -> bool {
        if self.predictions.is_empty() {
            return false;
        }
        let (s_from, c_from) = start_yaw.sin_cos();
        let (s_to, c_to) = end_yaw.sin_cos();
        let cyls = [(-1.0_f64, 0usize), (1.0_f64, 1usize)].map(|(sign, idx)| {
            (
                [
                    start[0] + sign * self.cylinder_offset * c_from,
                    start[1] + sign * self.cylinder_offset * s_from,
                ],
                [
                    end[0] + sign * self.cylinder_offset * c_to,
                    end[1] + sign * self.cylinder_offset * s_to,
                ],
                start_z_rear_front[idx].min(end_z_rear_front[idx]),
                start_z_rear_front[idx].max(end_z_rear_front[idx]),
            )
        });
        let union_min_z = cyls[0].2.min(cyls[1].2);
        let union_max_z = cyls[0].3.max(cyls[1].3);
        for pred in &self.predictions {
            if union_max_z < pred.min_z || union_min_z > pred.max_z {
                continue;
            }
            let r_sq = pred.radius * pred.radius;
            for &(from, to, cyl_min_z, cyl_max_z) in &cyls {
                if cyl_max_z >= pred.min_z && cyl_min_z <= pred.max_z && test(pred, from, to, r_sq)
                {
                    return true;
                }
            }
        }
        false
    }

    pub fn prediction_intersects_pitched(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        start_z_rear_front: [f64; 2],
        end: [f64; 3],
        end_yaw: f64,
        end_z_rear_front: [f64; 2],
    ) -> bool {
        let age_fraction = self.prediction_fraction(0.0);
        self.for_each_pred_cylinder(
            start,
            start_yaw,
            start_z_rear_front,
            end,
            end_yaw,
            end_z_rear_front,
            |pred, from, to, r_sq| {
                let current = [
                    pred.start_x + age_fraction * (pred.end_x - pred.start_x),
                    pred.start_y + age_fraction * (pred.end_y - pred.start_y),
                ];
                segment_squared(from, to, current, [pred.end_x, pred.end_y]) <= r_sq
            },
        )
    }

    pub fn timed_prediction_intersects(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        start_ahead_s: f64,
        end_ahead_s: f64,
    ) -> bool {
        self.timed_prediction_intersects_pitched(
            start,
            start_yaw,
            [start[2], start[2]],
            end,
            end_yaw,
            [end[2], end[2]],
            start_ahead_s,
            end_ahead_s,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn timed_prediction_intersects_pitched(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        start_z_rear_front: [f64; 2],
        end: [f64; 3],
        end_yaw: f64,
        end_z_rear_front: [f64; 2],
        start_ahead_s: f64,
        end_ahead_s: f64,
    ) -> bool {
        let split = if self.prediction_horizon_s > 1e-9 {
            (self.prediction_horizon_s - self.prediction_age_s).clamp(start_ahead_s, end_ahead_s)
        } else {
            start_ahead_s
        };
        let times = [start_ahead_s, split, end_ahead_s];
        self.for_each_pred_cylinder(
            start,
            start_yaw,
            start_z_rear_front,
            end,
            end_yaw,
            end_z_rear_front,
            |pred, from, to, r_sq| {
                let center_at = |ahead: f64| -> [f64; 2] {
                    let f = self.prediction_fraction(ahead);
                    [
                        pred.start_x + f * (pred.end_x - pred.start_x),
                        pred.start_y + f * (pred.end_y - pred.start_y),
                    ]
                };
                if end_ahead_s == start_ahead_s {
                    return point_segment_squared(center_at(start_ahead_s), from, to) <= r_sq;
                }
                let rel_at = |ahead: f64| -> [f64; 2] {
                    let f = if end_ahead_s > start_ahead_s {
                        (ahead - start_ahead_s) / (end_ahead_s - start_ahead_s)
                    } else {
                        0.0
                    };
                    let center = center_at(ahead);
                    [
                        from[0] + f * (to[0] - from[0]) - center[0],
                        from[1] + f * (to[1] - from[1]) - center[1],
                    ]
                };
                (0..2).any(|i| {
                    point_segment_squared([0.0, 0.0], rel_at(times[i]), rel_at(times[i + 1]))
                        <= r_sq
                })
            },
        )
    }
}
