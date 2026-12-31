//! Owned 3D ScanGrid configuration, axis indexing, and voxel/OBB collision primitives.

use super::*;

#[derive(Clone)]
pub struct ScanGrid {
    pub(super) valid: bool,
    pub(super) check_obstacle: bool,
    pub(super) collision_valid: bool,
    pub(super) allow_boundary_departure: bool,
    pub(super) configured_resolution: f64,
    pub(super) cylinder_offset: f64,
    pub(super) cylinder_radius: f64,
    pub(super) clearance_below: f64,
    pub(super) clearance_above: f64,
    pub(super) robot_yaw: f64,
    pub(super) robot_pos: [f64; 3],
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
    pub(super) grid_from_planning_translation: [f64; 3],
    pub(super) grid_from_planning_yaw: f64,
    pub(super) grid_from_planning_cos: f64,
    pub(super) grid_from_planning_sin: f64,
    pub(super) gfp_identity: bool,
    pub(super) no_go_boxes: Vec<LtScanNoGoBox>,
    pub(super) predictions: Vec<LtScanPrediction>,
    pub(super) turn_box: Option<ObbBox>,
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
        } else if cfg.configured_resolution.is_finite() && cfg.configured_resolution > 0.0 {
            cfg.configured_resolution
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
        let gfp_identity = cfg.grid_from_planning_translation == [0.0, 0.0, 0.0]
            && (cfg.grid_from_planning_cos - 1.0).abs() <= 1e-12
            && cfg.grid_from_planning_sin.abs() <= 1e-12;

        Self {
            valid: cfg.valid != 0,
            check_obstacle: cfg.check_obstacle != 0,
            collision_valid: cfg.collision_valid != 0,
            allow_boundary_departure: cfg.allow_boundary_departure != 0,
            configured_resolution: cfg.configured_resolution,
            cylinder_offset: cfg.cylinder_offset,
            cylinder_radius: cfg.cylinder_radius,
            clearance_below: cfg.clearance_below,
            clearance_above: cfg.clearance_above,
            robot_yaw: cfg.robot_yaw,
            robot_pos: cfg.robot_pos,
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
            grid_from_planning_translation: cfg.grid_from_planning_translation,
            grid_from_planning_yaw: cfg.grid_from_planning_yaw,
            grid_from_planning_cos: cfg.grid_from_planning_cos,
            grid_from_planning_sin: cfg.grid_from_planning_sin,
            gfp_identity,
            no_go_boxes,
            predictions,
            turn_box: None,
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

    /// Attach sub-voxel hit bounds locally for recovery turn refinement.
    pub fn with_hit_bounds(mut self, bounds: Arc<NavTerrain>) -> Self {
        self.hit_bounds = Some(bounds);
        self
    }

    #[inline]
    pub fn hit_bounds(&self) -> Option<&NavTerrain> {
        self.hit_bounds.as_deref()
    }

    /// Supplement twin-cylinder turns with a symmetric rectangular footprint in the height band.
    pub fn with_turn_box(mut self, half_extents: Option<[f64; 2]>) -> Self {
        self.turn_box = half_extents
            .and_then(|[hx, hy]| ObbBox::symmetric_turn(hx, hy, self.clearance_below, self.clearance_above));
        self
    }

    /// Supplement twin-cylinder turns with an explicit (possibly asymmetric/offset) 3D OBB.
    pub fn with_obb_box(mut self, obb: Option<ObbBox>) -> Self {
        self.turn_box = obb.filter(ObbBox::is_valid);
        self
    }

    #[inline(always)]
    pub fn has_offset_obb(&self) -> bool {
        self.turn_box.is_some_and(|b| b.is_offset_xy())
    }

    /// Update per-tick dynamic fields in-place without reallocating the grid.
    pub fn update_dynamic_state(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        allow_boundary_departure: bool,
        prediction_age_s: f64,
        prediction_horizon_s: f64,
        predictions: &[LtScanPrediction],
    ) {
        self.robot_pos = robot_pos;
        self.robot_yaw = robot_yaw;
        self.allow_boundary_departure = allow_boundary_departure;
        self.prediction_age_s = prediction_age_s;
        self.prediction_horizon_s = prediction_horizon_s;
        self.predictions.clear();
        self.predictions.extend_from_slice(predictions);
    }

    #[inline(always)]
    pub fn valid(&self) -> bool {
        self.valid
    }

    #[inline(always)]
    pub fn allow_boundary_departure(&self) -> bool {
        self.allow_boundary_departure
    }

    #[inline(always)]
    pub fn robot_yaw(&self) -> f64 {
        self.robot_yaw
    }

    #[inline(always)]
    pub fn check_obstacle(&self) -> bool {
        self.check_obstacle
    }

    #[inline(always)]
    pub fn collision_valid(&self) -> bool {
        self.collision_valid
    }

    #[inline(always)]
    pub fn cylinder_radius(&self) -> f64 {
        self.cylinder_radius
    }

    #[inline(always)]
    pub fn cylinder_offset(&self) -> f64 {
        self.cylinder_offset
    }

    #[inline(always)]
    pub fn clearance_below(&self) -> f64 {
        self.clearance_below
    }

    #[inline(always)]
    pub fn clearance_above(&self) -> f64 {
        self.clearance_above
    }

    #[inline(always)]
    pub fn dimensions(&self) -> (i32, i32, i32) {
        (self.size_x, self.size_y, self.size_z)
    }

    #[inline(always)]
    pub fn resolution(&self) -> f64 {
        self.resolution
    }

    #[inline(always)]
    pub fn aabb_min(&self) -> [f64; 3] {
        self.aabb_min
    }

    #[inline(always)]
    pub fn no_go_boxes(&self) -> &[LtScanNoGoBox] {
        &self.no_go_boxes
    }

    #[inline(always)]
    pub fn predictions(&self) -> &[LtScanPrediction] {
        &self.predictions
    }

    #[inline(always)]
    pub fn prediction_timing(&self) -> (f64, f64) {
        (self.prediction_age_s, self.prediction_horizon_s)
    }

    #[inline(always)]
    pub fn grid_from_planning_transform(&self) -> ([f64; 3], f64, f64) {
        (
            self.grid_from_planning_translation,
            self.grid_from_planning_cos,
            self.grid_from_planning_sin,
        )
    }

    #[inline(always)]
    pub fn grid_from_planning_yaw(&self) -> f64 {
        self.grid_from_planning_yaw
    }

    #[inline(always)]
    pub fn cell_count(&self) -> usize {
        self.cell_count
    }

    #[inline(always)]
    pub(super) fn effective_resolution(&self) -> f64 {
        if self.check_obstacle {
            self.resolution
        } else {
            self.configured_resolution
        }
    }

    #[inline(always)]
    pub(super) fn at_robot_position(&self, p: [f64; 3]) -> bool {
        (p[0] - self.robot_pos[0]).abs() <= 1e-6
            && (p[1] - self.robot_pos[1]).abs() <= 1e-6
            && (p[2] - self.robot_pos[2]).abs() <= 1e-6
    }

    #[inline(always)]
    pub(super) fn prediction_fraction(&self, ahead_s: f64) -> f64 {
        if self.prediction_horizon_s > 1e-9 {
            ((self.prediction_age_s + ahead_s) / self.prediction_horizon_s).clamp(0.0, 1.0)
        } else {
            0.0
        }
    }

    #[inline(always)]
    pub(super) fn to_grid_point(&self, p: [f64; 3]) -> [f64; 3] {
        let c = self.grid_from_planning_cos;
        let s = self.grid_from_planning_sin;
        [
            self.grid_from_planning_translation[0] + c * p[0] - s * p[1],
            self.grid_from_planning_translation[1] + s * p[0] + c * p[1],
            self.grid_from_planning_translation[2] + p[2],
        ]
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
    pub(super) fn has_measured_storage(&self, bits: ScanBitmaps<'_>) -> bool {
        !bits.measured.is_empty() && bits.measured.len() == self.cell_count.div_ceil(8)
    }

    #[inline]
    pub(super) fn occupied_grid_state(&self, bits: ScanBitmaps<'_>, point: [f64; 3]) -> i32 {
        if !finite_vec3(point) {
            return -1;
        }
        if point[0] < self.aabb_min[0] + BOUNDARY_EPSILON
            || point[1] < self.aabb_min[1] + BOUNDARY_EPSILON
            || point[2] < self.aabb_min[2] + BOUNDARY_EPSILON
            || point[0] > self.aabb_max[0] - BOUNDARY_EPSILON
            || point[1] > self.aabb_max[1] - BOUNDARY_EPSILON
            || point[2] > self.aabb_max[2] - BOUNDARY_EPSILON
        {
            return -1;
        }
        let x = self.axes[0].index(point[0]);
        let y = self.axes[1].index(point[1]);
        let z = self.axes[2].index(point[2]);
        if x < 0
            || x >= self.size_x as i64
            || y < 0
            || y >= self.size_y as i64
            || z < 0
            || z >= self.size_z as i64
        {
            return -1;
        }
        let linear = ((z as usize) * (self.size_y as usize) + (y as usize))
            * (self.size_x as usize)
            + (x as usize);
        i32::from(self.occupied_linear(bits.inflated, linear))
    }

    #[inline(always)]
    pub(super) fn occupied_fast(&self, bits: ScanBitmaps<'_>, planning_point: [f64; 3]) -> i32 {
        if !self.valid {
            return -1;
        }
        let gp = if self.gfp_identity {
            planning_point
        } else {
            self.to_grid_point(planning_point)
        };
        // A reciprocal multiply can select a different cell from the braking DDA.
        self.occupied_grid_state(bits, gp)
    }

    /// Precompute the flat-Z inflated bitmap plane offset once per tick when grid == planning frame.
    #[inline]
    pub fn flat_occ_z_plane(&self, bits: ScanBitmaps<'_>, z_planning: f64) -> Option<usize> {
        if !(self.valid
            && self.check_obstacle
            && self.collision_valid
            && self.no_go_boxes.is_empty()
            && self.gfp_identity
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
            if self.occupied_linear(inflated, z_plane_off + iy * sx + ix) {
                return 1;
            }
        }
        0
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn probe_surface_column(
        &self,
        bits: ScanBitmaps<'_>,
        ix: usize,
        iy: usize,
        ref_z: f64,
        ref_floor_z: f64,
        ref_floor_iz: i64,
        support_height_m: f64,
        quant_max_dz: f64,
        z_lo: usize,
        z_hi: usize,
    ) -> SurfaceProbe {
        let sx = self.size_x as usize;
        let sy = self.size_y as usize;
        let sz = self.size_z as usize;
        let plane = sx * sy;
        let xy_lin = iy * sx + ix;
        // Caller supplies effective support height (crouched or standing) in grid-invariant
        // metric units; keep overhead headroom relative to the probed floor elevation.
        let head_above_floor = support_height_m + self.clearance_above.max(0.10);
        let mut best_iz: Option<usize> = None;
        for iz in (z_lo..=z_hi).rev() {
            if Self::measured_linear(bits.measured, iz * plane + xy_lin) {
                best_iz = Some(iz);
                break;
            }
        }
        let Some(floor_iz) = best_iz else {
            let obs_hi_ref = self.axes[2]
                .index(ref_floor_z + head_above_floor)
                .clamp(-1, sz as i64 - 1);
            let above_lo = (z_hi as i64 + 1).min(sz as i64);
            if above_lo <= obs_hi_ref {
                for iz in (above_lo as usize)..=(obs_hi_ref as usize) {
                    if Self::measured_linear(bits.measured, iz * plane + xy_lin) {
                        return SurfaceProbe::Blocked;
                    }
                }
            }
            return SurfaceProbe::Missing;
        };
        let floor_z = self.aabb_min[2] + (floor_iz as f64 + 0.5) * self.resolution;
        if (floor_z - ref_floor_z).abs() > quant_max_dz + 1e-6 {
            return SurfaceProbe::Blocked;
        }
        // Reject vertical walls or solid curbs (> max_dz) continuing past the upper search bound.
        if floor_iz == z_hi
            && floor_iz + 1 < sz
            && Self::measured_linear(bits.measured, (floor_iz + 1) * plane + xy_lin)
        {
            return SurfaceProbe::Blocked;
        }
        let obs_lo = self.axes[2]
            .index(floor_z + quant_max_dz.max(self.resolution * 2.5))
            .max(floor_iz as i64 + 1)
            .min(z_hi as i64 + 1)
            .min(sz as i64);
        let obs_hi = self.axes[2]
            .index(floor_z + head_above_floor)
            .clamp(-1, sz as i64 - 1);
        if obs_lo <= obs_hi {
            for iz in (obs_lo as usize)..=(obs_hi as usize) {
                if Self::measured_linear(bits.measured, iz * plane + xy_lin) {
                    return SurfaceProbe::Blocked;
                }
            }
        }
        // Preserve continuous metric elevation when already in the measured ground layer so
        // 5 cm voxel quantization (or 1-ULP boundary drift at z = 0) cannot jump `ref_floor_z`.
        if floor_iz as i64 == ref_floor_iz
            || (floor_z - ref_floor_z).abs() <= 0.5 * self.resolution + 1e-6
        {
            return SurfaceProbe::Clear(ref_z);
        }
        SurfaceProbe::Clear(ref_z + (floor_z - ref_floor_z).clamp(-quant_max_dz, quant_max_dz))
    }

    /// Probe clean ground elevation at `(x, y)` relative to `ref_z`, distinguishing
    /// traversable ground from vertical barriers/curbs/overhangs (`Blocked`) and unobserved columns (`Missing`).
    /// Clear neighboring ground cells bridge 1-2 voxel scan holes even next to walls, handrails, or next risers;
    /// returns `Blocked` only if the center column is blocked or no clear ground exists in the neighborhood.
    pub(super) fn probe_surface_z(
        &self,
        bits: ScanBitmaps<'_>,
        x: f64,
        y: f64,
        ref_z: f64,
        support_height_m: f64,
        max_dz: f64,
    ) -> SurfaceProbe {
        let max_ring = ((0.10 / self.resolution).round() as i64).clamp(1, 2);
        self.probe_surface_z_ring(bits, x, y, ref_z, support_height_m, max_dz, max_ring)
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn probe_surface_z_ring(
        &self,
        bits: ScanBitmaps<'_>,
        x: f64,
        y: f64,
        ref_z: f64,
        support_height_m: f64,
        max_dz: f64,
        max_ring: i64,
    ) -> SurfaceProbe {
        if !self.valid
            || !self.collision_valid
            || !x.is_finite()
            || !y.is_finite()
            || !ref_z.is_finite()
            || !support_height_m.is_finite()
            || support_height_m <= 0.05
            || !max_dz.is_finite()
            || max_dz <= 0.0
            || self.size_x <= 0
            || self.size_y <= 0
            || self.size_z <= 0
        {
            return SurfaceProbe::Missing;
        }
        let gp = self.to_grid_point([x, y, ref_z]);
        let ix = self.axes[0].index(gp[0]);
        let iy = self.axes[1].index(gp[1]);
        if ix < 0 || ix >= self.size_x as i64 || iy < 0 || iy >= self.size_y as i64 {
            return SurfaceProbe::Missing;
        }
        let sz = self.size_z as usize;
        let ref_floor_z = gp[2] - support_height_m;
        let ref_floor_iz = self.axes[2].index(ref_floor_z);
        // Include half-voxel quantization tolerance so a real `max_dz` riser (e.g. 0.23 m on
        // a 0.05 m grid: 0.025 -> 0.255 m, layer 0 -> layer 5) resolves cleanly while a 0.28 m
        // solid box exceeds `quant_max_dz` or continues into `z_hi + 1` and returns Blocked.
        let quant_max_dz = max_dz + 0.5 * self.resolution;
        let z_lo = self.axes[2]
            .index(ref_floor_z - quant_max_dz)
            .clamp(0, sz as i64 - 1) as usize;
        let z_hi = self.axes[2]
            .index(ref_floor_z + quant_max_dz)
            .clamp(0, sz as i64 - 1) as usize;
        let center = self.probe_surface_column(
            bits,
            ix as usize,
            iy as usize,
            ref_z,
            ref_floor_z,
            ref_floor_iz,
            support_height_m,
            quant_max_dz,
            z_lo,
            z_hi,
        );
        if center != SurfaceProbe::Missing {
            return center;
        }
        let mut saw_blocked = false;
        for r in 1..=max_ring {
            let mut sum_dz = 0.0_f64;
            let mut count = 0usize;
            for dy in -r..=r {
                for dx in -r..=r {
                    if dx.abs().max(dy.abs()) != r {
                        continue;
                    }
                    let nx = ix + dx;
                    let ny = iy + dy;
                    if nx < 0 || nx >= self.size_x as i64 || ny < 0 || ny >= self.size_y as i64 {
                        continue;
                    }
                    match self.probe_surface_column(
                        bits,
                        nx as usize,
                        ny as usize,
                        ref_z,
                        ref_floor_z,
                        ref_floor_iz,
                        support_height_m,
                        quant_max_dz,
                        z_lo,
                        z_hi,
                    ) {
                        SurfaceProbe::Blocked => saw_blocked = true,
                        SurfaceProbe::Clear(z) => {
                            sum_dz += z - ref_z;
                            count += 1;
                        }
                        SurfaceProbe::Missing => {}
                    }
                }
            }
            if count > 0 {
                return SurfaceProbe::Clear(ref_z + sum_dz / count as f64);
            }
        }
        if saw_blocked {
            SurfaceProbe::Blocked
        } else {
            SurfaceProbe::Missing
        }
    }

    /// Estimate gently-sloped or discrete-step floor elevation at `(x, y)` relative to `ref_z`,
    /// bounded by `max_dz` while rejecting columns with vertical obstacles above ground.
    pub fn follow_surface_z(
        &self,
        bits: ScanBitmaps<'_>,
        x: f64,
        y: f64,
        ref_z: f64,
        support_height_m: f64,
        max_dz: f64,
    ) -> f64 {
        match self.probe_surface_z(bits, x, y, ref_z, support_height_m, max_dz) {
            SurfaceProbe::Clear(z) => z,
            SurfaceProbe::Blocked | SurfaceProbe::Missing => ref_z,
        }
    }

    /// Follow terrain elevation using front/rear wheelbase support along confirmed
    /// stair `pitch` (`|pitch| > 0.08`) and report probe status (`1` Clear, `0` Missing, `-1` Blocked).
    #[allow(clippy::too_many_arguments)]
    pub fn follow_surface_z_probed(
        &self,
        bits: ScanBitmaps<'_>,
        x: f64,
        y: f64,
        yaw: f64,
        ref_z: f64,
        support_height_m: f64,
        max_dz: f64,
        step_fwd_m: f64,
        pitch: f64,
    ) -> (f64, i8) {
        let center = self.probe_surface_z(bits, x, y, ref_z, support_height_m, max_dz);
        if matches!(center, SurfaceProbe::Blocked) {
            return (ref_z, -1);
        }
        if !pitch.is_finite() || pitch.abs() <= 0.08 || !yaw.is_finite() {
            return match center {
                SurfaceProbe::Clear(z) => (z, 1),
                SurfaceProbe::Missing => (ref_z, 0),
                SurfaceProbe::Blocked => (ref_z, -1),
            };
        }
        let off = self.cylinder_offset;
        let (sy, cy) = yaw.sin_cos();
        let (fx, fy) = (x + off * cy, y + off * sy);
        let (rx, ry) = (x - off * cy, y - off * sy);
        match center {
            SurfaceProbe::Clear(zc) => {
                let front = self.probe_surface_z(bits, fx, fy, zc, support_height_m, max_dz);
                if matches!(front, SurfaceProbe::Blocked) {
                    return (ref_z, -1);
                }
                let rear = self.probe_surface_z(bits, rx, ry, zc, support_height_m, max_dz);
                let zr = match rear {
                    SurfaceProbe::Clear(z) => z,
                    SurfaceProbe::Missing | SurfaceProbe::Blocked => {
                        zc - (off * pitch.tan()).clamp(-max_dz, max_dz)
                    }
                };
                let zf = match front {
                    SurfaceProbe::Clear(z) => z,
                    SurfaceProbe::Missing => {
                        if matches!(rear, SurfaceProbe::Clear(zr_hit) if (zc - zr_hit).abs() <= 0.03) {
                            zc
                        } else {
                            zc + (off * pitch.tan()).clamp(-max_dz, max_dz)
                        }
                    }
                    SurfaceProbe::Blocked => unreachable!(),
                };
                let mid = 0.5 * (zf + zr);
                let support_z = if pitch > 0.0 { zc.max(mid) } else { zc.min(mid) };
                (support_z.clamp(ref_z - max_dz, ref_z + max_dz), 1)
            }
            SurfaceProbe::Missing => {
                if step_fwd_m.is_finite() && max_dz.is_finite() && max_dz > 0.0 {
                    (ref_z + (step_fwd_m * pitch.tan()).clamp(-max_dz, max_dz), 0)
                } else {
                    (ref_z, 0)
                }
            }
            SurfaceProbe::Blocked => (ref_z, -1),
        }
    }

    /// Estimate consistent ahead stair/ramp nose-up pitch (rad) within 1.60 m along `heading`.
    pub fn estimate_forward_pitch(
        &self,
        bits: ScanBitmaps<'_>,
        pos: [f64; 3],
        heading: f64,
        support_height_m: f64,
    ) -> f64 {
        if !self.valid
            || !self.collision_valid
            || !self.check_obstacle
            || self.has_offset_obb()
            || !finite_vec3(pos)
            || !heading.is_finite()
            || !support_height_m.is_finite()
            || support_height_m <= 0.05
        {
            return 0.0;
        }
        let z0 = match self.probe_surface_z(bits, pos[0], pos[1], pos[2], support_height_m, 0.22) {
            SurfaceProbe::Clear(z) => z,
            SurfaceProbe::Blocked => return 0.0,
            SurfaceProbe::Missing => pos[2],
        };
        let (sh, ch) = heading.sin_cos();
        let step_d = self.resolution.clamp(0.04, 0.08);
        let max_steps = (1.60 / step_d).round() as usize;
        let track_half = self
            .body_profile
            .map_or(0.24, |p| p.track_half_m.max(0.10));
        let max_pitch = self
            .body_profile
            .map_or(0.65, |p| p.max_climb_pitch_rad.clamp(0.65, 0.78));
        let lat_offs = [0.0, -track_half, track_half];
        const STEP_MAX_DZ: f64 = 0.22;

        let mut slopes = [0.0_f64; 3];
        let mut slope_count = 0usize;
        let mut side_blocked = 0usize;
        for &lat in &lat_offs {
            let mut z_cur = z0;
            let mut hits = 0usize;
            let mut empty_run = 0usize;
            let mut last_d = 0.0_f64;
            let mut last_dz = 0.0_f64;
            let mut first_change_d = 0.0_f64;
            let mut first_change_z = 0.0_f64;
            let mut last_change_d = 0.0_f64;
            let mut last_change_z = 0.0_f64;
            for step_idx in 1..=max_steps {
                let d = (step_idx as f64) * step_d;
                let x = pos[0] + d * ch - lat * sh;
                let y = pos[1] + d * sh + lat * ch;
                match self.probe_surface_z(bits, x, y, z_cur, support_height_m, STEP_MAX_DZ) {
                    SurfaceProbe::Clear(nz) => {
                        if hits > 0 && (nz - z_cur).abs() >= 0.04 {
                            if first_change_d == 0.0 {
                                first_change_d = d;
                                first_change_z = nz;
                            }
                            last_change_d = d;
                            last_change_z = nz;
                        }
                        z_cur = nz;
                        hits += 1;
                        empty_run = 0;
                        last_d = d;
                        last_dz = nz - z0;
                    }
                    SurfaceProbe::Blocked => {
                        if lat == 0.0 {
                            return 0.0;
                        }
                        side_blocked += 1;
                        if side_blocked >= 2 {
                            return 0.0;
                        }
                        break;
                    }
                    SurfaceProbe::Missing => {
                        empty_run += 1;
                        if (empty_run as f64) * step_d >= 0.32 {
                            break;
                        }
                    }
                }
            }
            if hits >= 3 && last_d >= 0.40 && last_dz.abs() >= 0.10 {
                let span_d = last_change_d - first_change_d;
                let span_dz = last_change_z - first_change_z;
                let slope = if first_change_d > 0.0
                    && span_d >= 0.18
                    && span_dz.abs() >= 0.08
                    && span_dz * last_dz > 0.0
                {
                    span_dz.atan2(span_d)
                } else if last_change_d >= 0.20
                    && (last_d - last_change_d) <= 0.28
                    && (last_change_z - z0).abs() >= 0.10
                {
                    (last_change_z - z0).atan2(last_change_d)
                } else {
                    last_dz.atan2(last_d)
                };
                slopes[slope_count] = slope;
                slope_count += 1;
            }
        }
        if slope_count < 2 {
            return 0.0;
        }
        let sign = slopes[0].signum();
        if sign == 0.0 || slopes[..slope_count].iter().any(|s| s * sign <= 0.0) {
            return 0.0;
        }
        slopes[..slope_count].sort_by(|a, b| a.total_cmp(b));
        let pitch = if slope_count == 2 {
            0.5 * (slopes[0] + slopes[1])
        } else {
            slopes[1]
        };
        if pitch.abs() <= 0.08 {
            0.0
        } else {
            pitch.clamp(-max_pitch, max_pitch)
        }
    }

    pub fn occupied_grid_segment(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        end: [f64; 3],
        leave_initial_cell: bool,
    ) -> i32 {
        let start_state = self.occupied_grid_state(bits, start);
        let end_state = self.occupied_grid_state(bits, end);
        if start_state < 0 || end_state < 0 {
            return -1;
        }
        if (!leave_initial_cell && start_state != 0) || end_state != 0 {
            return 1;
        }
        let from = [
            self.axes[0].coordinate(start[0]),
            self.axes[1].coordinate(start[1]),
            self.axes[2].coordinate(start[2]),
        ];
        let to = [
            self.axes[0].coordinate(end[0]),
            self.axes[1].coordinate(end[1]),
            self.axes[2].coordinate(end[2]),
        ];
        let mut cell = [0i64; 3];
        let mut target = [0i64; 3];
        let mut step = [0i32; 3];
        let mut next = [f64::INFINITY; 3];
        let mut delta = [0.0_f64; 3];
        for axis in 0..3 {
            cell[axis] = (from[axis].floor() as i64) - self.axes[axis].base;
            target[axis] = (to[axis].floor() as i64) - self.axes[axis].base;
            if cell[axis] == target[axis] {
                continue;
            }
            let dir = to[axis] - from[axis];
            step[axis] = if dir > 0.0 { 1 } else { -1 };
            delta[axis] = 1.0 / dir.abs();
            let boundary = from[axis].floor() + if step[axis] > 0 { 1.0 } else { 0.0 };
            next[axis] = (boundary - from[axis]) / dir;
        }
        let init_xy = (cell[0], cell[1]);
        let moves_xy = (target[0], target[1]) != init_xy;
        let (sx, sy) = (self.size_x as usize, self.size_y as usize);
        while cell != target {
            let crossing = next[0].min(next[1]).min(next[2]);
            let tol = 4.0 * f64::EPSILON * (1.0_f64).max(crossing.abs());
            let crosses = [
                next[0] - crossing <= tol,
                next[1] - crossing <= tol,
                next[2] - crossing <= tol,
            ];
            for dir in [1i32, -1i32] {
                let mut moved = false;
                for axis in 0..3 {
                    if !crosses[axis] || step[axis] != dir {
                        continue;
                    }
                    cell[axis] += step[axis] as i64;
                    next[axis] = if cell[axis] == target[axis] {
                        f64::INFINITY
                    } else {
                        next[axis] + delta[axis]
                    };
                    moved = true;
                }
                if !moved {
                    continue;
                }
                // On sloped/stair wall departures, Z can step within `(init_ix, init_iy)` before
                // exiting laterally; skip only that initial inflated wall column when moving in XY.
                let in_init_col = leave_initial_cell
                    && start_state != 0
                    && moves_xy
                    && (cell[0], cell[1]) == init_xy;
                if in_init_col {
                    continue;
                }
                let linear =
                    ((cell[2] as usize) * sy + (cell[1] as usize)) * sx + (cell[0] as usize);
                if self.occupied_linear(bits.inflated, linear) {
                    return 1;
                }
            }
        }
        0
    }

    #[inline]
    pub fn no_go_pose(&self, center: [f64; 3], yaw: f64, padding: f64) -> bool {
        if self.no_go_boxes.is_empty() {
            return false;
        }
        let pos = self.to_grid_point(center);
        let (sy, cy) = (yaw + self.grid_from_planning_yaw).sin_cos();
        let r = self.cylinder_radius + padding;
        let r_sq = r * r;
        for region in &self.no_go_boxes {
            if pos[2] + self.clearance_above + padding < region.min[2]
                || pos[2] - self.clearance_below - padding > region.max[2]
            {
                continue;
            }
            for sign in [-1.0_f64, 1.0_f64] {
                let x = pos[0] + sign * self.cylinder_offset * cy;
                let y = pos[1] + sign * self.cylinder_offset * sy;
                let dx = (region.min[0] - x).max(0.0).max(x - region.max[0]);
                let dy = (region.min[1] - y).max(0.0).max(y - region.max[1]);
                if dx * dx + dy * dy <= r_sq {
                    return true;
                }
            }
        }
        false
    }

    pub fn no_go_sweep(&self, start: [f64; 3], start_yaw: f64, end: [f64; 3], end_yaw: f64) -> bool {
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

    pub(super) fn obb_pose_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        obb: ObbBox,
        center: [f64; 3],
        yaw: f64,
        pad: f64,
        hit_bounds: Option<&NavTerrain>,
    ) -> i32 {
        if !self.valid || !finite_vec3(center) || !yaw.is_finite() {
            return -1;
        }
        let gp = self.to_grid_point(center);
        let (sin, cos) = (yaw + self.grid_from_planning_yaw).sin_cos();
        for region in &self.no_go_boxes {
            let box_aabb = LtNavAabb {
                center: LtNavVec3 {
                    x: 0.5 * (region.min[0] + region.max[0]),
                    y: 0.5 * (region.min[1] + region.max[1]),
                    z: 0.5 * (region.min[2] + region.max[2]),
                },
                half_size: LtNavVec3 {
                    x: 0.5 * (region.max[0] - region.min[0]),
                    y: 0.5 * (region.max[1] - region.min[1]),
                    z: 0.5 * (region.max[2] - region.min[2]),
                },
            };
            if obb.intersects_aabb(gp, cos, sin, pad, &box_aabb) {
                return 1;
            }
        }
        if !self.check_obstacle {
            return 0;
        }
        if !self.has_measured_storage(bits) {
            return -1;
        }
        let (lo, hi) = obb.world_bounds(gp, cos, sin, pad);
        for i in 0..3 {
            if lo[i] <= self.aabb_min[i] || hi[i] >= self.aabb_max[i] {
                return -1;
            }
        }
        let res = self.resolution;
        let half_res = 0.5 * res;
        let x0 = ((lo[0] - CONTACT_EPSILON - self.aabb_min[0]) / res).floor() as i32;
        let y0 = ((lo[1] - CONTACT_EPSILON - self.aabb_min[1]) / res).floor() as i32;
        let z0 = ((lo[2] - CONTACT_EPSILON - self.aabb_min[2]) / res).floor() as i32;
        let x1 = ((hi[0] + CONTACT_EPSILON - self.aabb_min[0]) / res).floor() as i32;
        let y1 = ((hi[1] + CONTACT_EPSILON - self.aabb_min[1]) / res).floor() as i32;
        let z1 = ((hi[2] + CONTACT_EPSILON - self.aabb_min[2]) / res).floor() as i32;
        let (sx, sy, sz) = (self.size_x, self.size_y, self.size_z);
        let (sx_u, sy_u) = (sx as usize, sy as usize);
        if x0 < 0 || x1 >= sx {
            return -1;
        }
        let hit_bounds = hit_bounds.or(self.hit_bounds.as_deref());
        for z in z0..=z1 {
            if z < 0 || z >= sz {
                return -1;
            }
            let cz = self.aabb_min[2] + ((z as f64) + 0.5) * res;
            let z_plane = (z as usize) * sy_u;
            for y in y0..=y1 {
                if y < 0 || y >= sy {
                    return -1;
                }
                let cy = self.aabb_min[1] + ((y as f64) + 0.5) * res;
                let row_base = (z_plane + (y as usize)) * sx_u;
                let first = (row_base + x0 as usize) / 8;
                let last = (row_base + x1 as usize) / 8;
                if bits.measured[first..=last].iter().all(|&byte| byte == 0) {
                    continue;
                }
                for x in x0..=x1 {
                    if !Self::measured_linear(bits.measured, row_base + (x as usize)) {
                        continue;
                    }
                    let cell = LtNavAabb {
                        center: LtNavVec3 {
                            x: self.aabb_min[0] + ((x as f64) + 0.5) * res,
                            y: cy,
                            z: cz,
                        },
                        half_size: LtNavVec3 {
                            x: half_res,
                            y: half_res,
                            z: half_res,
                        },
                    };
                    if !obb.intersects_aabb(gp, cos, sin, pad, &cell) {
                        continue;
                    }
                    if let Some(hb) = hit_bounds {
                        if hb.hit_bounds_clear_obb(&obb, gp, cos, sin, pad, &cell) {
                            continue;
                        }
                    }
                    return 1;
                }
            }
        }
        0
    }

    pub(super) fn obb_sweep_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        obb: ObbBox,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        hit_bounds: Option<&NavTerrain>,
    ) -> i32 {
        if !self.valid
            || !start_yaw.is_finite()
            || !end_yaw.is_finite()
            || !finite_vec3(start)
            || !finite_vec3(end)
        {
            return -1;
        }
        let distance = body::sweep_bound(obb.sweep_radius(), start, start_yaw, end, end_yaw);
        let start_state = self.obb_pose_occupancy(bits, obb, start, start_yaw, 0.0, hit_bounds);
        if start_state != 0 || distance <= 1e-12 {
            return start_state;
        }
        let end_state = self.obb_pose_occupancy(bits, obb, end, end_yaw, 0.0, hit_bounds);
        if end_state != 0 {
            return end_state;
        }
        let spacing = BODY_SWEEP_SPACING_M.min(0.25 * self.resolution);
        let samples = 1.max((distance / spacing).ceil() as i32);
        let pad = distance / (2.0 * (samples as f64));
        let yaw_delta = body::shortest_yaw_delta(start_yaw, end_yaw);
        for sample in 0..samples {
            let t = ((sample as f64) + 0.5) / (samples as f64);
            let pos = [
                start[0] + t * (end[0] - start[0]),
                start[1] + t * (end[1] - start[1]),
                start[2] + t * (end[2] - start[2]),
            ];
            let state =
                self.obb_pose_occupancy(bits, obb, pos, start_yaw + t * yaw_delta, pad, hit_bounds);
            if state != 0 {
                return state;
            }
        }
        0
    }

    #[inline]
    pub fn cylinder_occupancy(&self, bits: ScanBitmaps<'_>, center: [f64; 3], yaw: f64) -> i32 {
        if !self.valid {
            return -1;
        }
        let (s, c) = yaw.sin_cos();
        self.cylinder_occupancy_pitched(bits, center, yaw, c, s, 0.0)
    }

    #[inline]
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
        let front = self.occupied_fast(
            bits,
            [
                center[0] + self.cylinder_offset * c,
                center[1] + self.cylinder_offset * s,
                center[2] + z_half_delta,
            ],
        );
        if front != 0 {
            return front;
        }
        self.occupied_fast(
            bits,
            [
                center[0] - self.cylinder_offset * c,
                center[1] - self.cylinder_offset * s,
                center[2] - z_half_delta,
            ],
        )
    }

    pub(super) fn surface_cylinder_z_endpoints(
        &self,
        bits: ScanBitmaps<'_>,
        pos: [f64; 3],
        cos_yaw: f64,
        sin_yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
    ) -> Option<SurfaceEndpoints> {
        let max_ring = ((0.10 / self.resolution).round() as i64).clamp(1, 2);
        self.surface_cylinder_z_endpoints_anchored(
            bits,
            pos,
            cos_yaw,
            sin_yaw,
            pose_pitch,
            support_height_m,
            None,
            max_ring,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn surface_cylinder_z_endpoints_anchored(
        &self,
        bits: ScanBitmaps<'_>,
        pos: [f64; 3],
        cos_yaw: f64,
        sin_yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
        pre_probed_center_z: Option<f64>,
        max_ring: i64,
    ) -> Option<SurfaceEndpoints> {
        let pitch_dz = if pose_pitch.abs() > 0.08 {
            self.cylinder_offset * pose_pitch.sin()
        } else {
            0.0
        };
        if !support_height_m.is_finite()
            || support_height_m <= 0.05
            || self.cylinder_offset <= 1e-6
        {
            return Some(SurfaceEndpoints {
                z_front: pos[2] + pitch_dz,
                z_rear: pos[2] - pitch_dz,
                floor_front: None,
                floor_rear: None,
            });
        }
        let ox = self.cylinder_offset * cos_yaw;
        let oy = self.cylinder_offset * sin_yaw;
        // Anchor front/rear probes to actual ground under `pos` (never `pos[2] ± pitch_dz`)
        // so pitch cannot stack with `SURFACE_MAX_DZ_M` to vault a 0.28 m curb on a landing.
        // Propagate `SurfaceProbe::Blocked` as `None` so callers fail closed instead of
        // folding blocked columns back onto `pos[2]`.
        let probe_ref_z = if let Some(cz) = pre_probed_center_z {
            cz
        } else {
            match self.probe_surface_z_ring(
                bits,
                pos[0],
                pos[1],
                pos[2],
                support_height_m,
                SURFACE_MAX_DZ_M,
                max_ring,
            ) {
                SurfaceProbe::Clear(z) => z,
                SurfaceProbe::Blocked => return None,
                SurfaceProbe::Missing => pos[2],
            }
        };
        let quant_span_min = SURFACE_MAX_DZ_M + 0.5 * self.resolution;
        let probe_end = |dx: f64, dy: f64| -> SurfaceProbe {
            if self.cylinder_offset <= 0.22 {
                self.probe_surface_z_ring(
                    bits,
                    pos[0] + dx,
                    pos[1] + dy,
                    probe_ref_z,
                    support_height_m,
                    SURFACE_MAX_DZ_M,
                    max_ring,
                )
            } else {
                let mid = self.probe_surface_z_ring(
                    bits,
                    pos[0] + 0.5 * dx,
                    pos[1] + 0.5 * dy,
                    probe_ref_z,
                    support_height_m,
                    SURFACE_MAX_DZ_M,
                    max_ring,
                );
                let mid_ref = match mid {
                    SurfaceProbe::Clear(z) => z,
                    SurfaceProbe::Blocked => return SurfaceProbe::Blocked,
                    SurfaceProbe::Missing => probe_ref_z,
                };
                match self.probe_surface_z_ring(
                    bits,
                    pos[0] + dx,
                    pos[1] + dy,
                    mid_ref,
                    support_height_m,
                    SURFACE_MAX_DZ_M,
                    max_ring,
                ) {
                    SurfaceProbe::Clear(z) => {
                        let span = (self.cylinder_offset * 1.15).max(quant_span_min);
                        SurfaceProbe::Clear(z.clamp(probe_ref_z - span, probe_ref_z + span))
                    }
                    other => other,
                }
            }
        };
        let fp = probe_end(ox, oy);
        let rp = probe_end(-ox, -oy);
        let (mut z_front, floor_front) = match fp {
            SurfaceProbe::Clear(z) => (z, Some(z - support_height_m)),
            SurfaceProbe::Blocked => return None,
            SurfaceProbe::Missing => (pos[2] + pitch_dz, None),
        };
        let (mut z_rear, floor_rear) = match rp {
            SurfaceProbe::Clear(z) => (z, Some(z - support_height_m)),
            SurfaceProbe::Blocked => return None,
            SurfaceProbe::Missing => (pos[2] - pitch_dz, None),
        };
        // Preserve crouched body height on flat/sloped ground without pulling a stair-straddling
        // robot downward into risers.
        if pos[2] < probe_ref_z - 0.04 && pos[2] < z_front.min(z_rear) - 0.04 {
            let crouch = pos[2] - probe_ref_z;
            z_front += crouch;
            z_rear += crouch;
        }
        Some(SurfaceEndpoints {
            z_front,
            z_rear,
            floor_front,
            floor_rear,
        })
    }

    /// Verify whether a shin-layer inflated hit (`z_shin`) is caused by a genuine non-climbable
    /// obstacle (e.g. >=0.28 m solid box, side box, crossbar, or inflated-only negative obstacle)
    /// rather than a climbable stair tread `k+2` reachable via an intermediate tread `k+1`.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn shin_voxel_blocked(
        &self,
        bits: ScanBitmaps<'_>,
        cyl_xy: [f64; 2],
        floor_z: f64,
        z_cyl: f64,
        z_shin: f64,
        support_height_m: f64,
    ) -> bool {
        if bits.measured.is_empty() || self.resolution <= 1e-6 {
            return true;
        }
        let sx = self.size_x as usize;
        let sy = self.size_y as usize;
        let sz = self.size_z as usize;
        if sx == 0 || sy == 0 || sz == 0 {
            return true;
        }
        let plane = sx * sy;
        let gc = self.to_grid_point([cyl_xy[0], cyl_xy[1], z_shin]);
        let gf_z = self.to_grid_point([cyl_xy[0], cyl_xy[1], floor_z])[2];
        let cx = self.axes[0].index(gc[0]);
        let cy = self.axes[1].index(gc[1]);
        let iz_shin = self.axes[2].index(gc[2]);
        let iz_floor = self.axes[2].index(gf_z);
        let dz_up = (self.clearance_below / self.resolution).ceil().max(1.0) as i64;
        let dz_dn = (self.clearance_above / self.resolution).ceil().max(1.0) as i64;
        let iz_lo = (iz_shin - dz_up).max(iz_floor + 1).clamp(0, sz as i64 - 1);
        let iz_hi = (iz_shin + dz_dn).clamp(0, sz as i64 - 1);
        if iz_lo > iz_hi {
            return true;
        }
        let r = self.cylinder_radius.max(self.resolution);
        let r_cells = (r / self.resolution).ceil() as i64;
        let r_sq = (r + 0.5 * self.resolution).powi(2);
        let mut saw_measured = false;
        for dy in -r_cells..=r_cells {
            let ny = cy + dy;
            if ny < 0 || ny >= sy as i64 {
                continue;
            }
            let vy = self.aabb_min[1] + (ny as f64 + 0.5) * self.resolution;
            let dgy = vy - gc[1];
            let row_off = (ny as usize) * sx;
            for dx in -r_cells..=r_cells {
                let nx = cx + dx;
                if nx < 0 || nx >= sx as i64 {
                    continue;
                }
                let vx = self.aabb_min[0] + (nx as f64 + 0.5) * self.resolution;
                let dgx = vx - gc[0];
                if dgx * dgx + dgy * dgy > r_sq {
                    continue;
                }
                let xy_lin = row_off + (nx as usize);
                let mut col_hit = false;
                for iz in (iz_lo as usize)..=(iz_hi as usize) {
                    if Self::measured_linear(bits.measured, iz * plane + xy_lin) {
                        col_hit = true;
                        break;
                    }
                }
                if !col_hit {
                    continue;
                }
                saw_measured = true;
                let (dpx, dpy) = if self.gfp_identity {
                    (dgx, dgy)
                } else {
                    (
                        self.grid_from_planning_cos * dgx + self.grid_from_planning_sin * dgy,
                        -self.grid_from_planning_sin * dgx + self.grid_from_planning_cos * dgy,
                    )
                };
                let m = [cyl_xy[0] + dpx, cyl_xy[1] + dpy];
                if matches!(
                    self.probe_surface_z(
                        bits,
                        m[0],
                        m[1],
                        z_cyl,
                        support_height_m,
                        SURFACE_MAX_DZ_M,
                    ),
                    SurfaceProbe::Clear(_)
                ) {
                    continue;
                }
                if dpx * dpx + dpy * dpy >= 0.20 * 0.20 {
                    let mid = [0.5 * (cyl_xy[0] + m[0]), 0.5 * (cyl_xy[1] + m[1])];
                    if let SurfaceProbe::Clear(z_mid) = self.probe_surface_z(
                        bits,
                        mid[0],
                        mid[1],
                        z_cyl,
                        support_height_m,
                        SURFACE_MAX_DZ_M,
                    ) {
                        if z_mid > z_cyl + 0.08
                            && matches!(
                                self.probe_surface_z(
                                    bits,
                                    m[0],
                                    m[1],
                                    z_mid,
                                    support_height_m,
                                    SURFACE_MAX_DZ_M,
                                ),
                                SurfaceProbe::Clear(_)
                            )
                        {
                            continue;
                        }
                    }
                }
                return true;
            }
        }
        !saw_measured
    }

    /// Evaluate twin-cylinder occupancy on `ep`, applying symmetric 1-voxel climbable-riser
    /// inflation lift to front/rear endpoints and Thunder-class shin-layer verification.
    /// Returns `(lifted_endpoints, occupancy)` so braking and boundary-departure reuse the
    /// exact lifted Z heights.
    #[allow(clippy::too_many_arguments)]
    #[inline]
    pub(super) fn evaluate_surface_endpoints(
        &self,
        bits: ScanBitmaps<'_>,
        center: [f64; 3],
        yaw: f64,
        cy: f64,
        sy: f64,
        mut ep: SurfaceEndpoints,
        support_height_m: f64,
    ) -> (SurfaceEndpoints, i32) {
        let z_mid = 0.5 * (ep.z_front + ep.z_rear);
        let z_half = 0.5 * (ep.z_front - ep.z_rear);
        let mut occ = self.cylinder_occupancy_pitched(
            bits,
            [center[0], center[1], z_mid],
            yaw,
            cy,
            sy,
            z_half,
        );
        // On a 5 cm grid, a climbable 0.23 m riser (e.g. 0.025 -> 0.255 m, layer 0 -> layer 5)
        // inflates 1 voxel into the lower cylinder layer while within `cylinder_radius` of the
        // riser face. Once a climbable riser termination with open tread headroom is confirmed
        // (`SurfaceProbe::Clear`), verify clearance 1 voxel higher symmetrically for both front
        // and rear cylinders so 0.23 m ascent/descent passes while 0.28 m boxes/walls/beams stop.
        if occ == 1
            && self.check_obstacle
            && support_height_m.is_finite()
            && support_height_m > 0.05
            && !(!self.no_go_boxes.is_empty() && self.no_go_pose(center, yaw, 0.0))
        {
            let ox = self.cylinder_offset * cy;
            let oy = self.cylinder_offset * sy;
            let lead = self.cylinder_offset + self.cylinder_radius;
            let front_pos = [center[0] + ox, center[1] + oy];
            let rear_pos = [center[0] - ox, center[1] - oy];
            let mut front_occ = self.occupied_fast(bits, [front_pos[0], front_pos[1], ep.z_front]);
            let mut rear_occ = self.occupied_fast(bits, [rear_pos[0], rear_pos[1], ep.z_rear]);
            let try_lift = |end_xy: [f64; 2],
                            z_end: f64,
                            other_floor: Option<f64>,
                            other_z: f64,
                            sign: f64|
             -> (f64, i32) {
                let mut z_cap: Option<f64> = None;
                if other_floor.is_some() && other_z > z_end + 0.15 {
                    z_cap = Some(other_z);
                } else if let SurfaceProbe::Clear(z_beyond) = self.probe_surface_z(
                    bits,
                    center[0] + sign * lead * cy,
                    center[1] + sign * lead * sy,
                    z_end,
                    support_height_m,
                    SURFACE_MAX_DZ_M,
                ) {
                    if z_beyond > z_end + 0.15 {
                        z_cap = Some(z_beyond);
                    }
                }
                if let Some(cap) = z_cap {
                    let z_lift = (z_end + self.resolution).min(cap);
                    let lifted_occ = self.occupied_fast(bits, [end_xy[0], end_xy[1], z_lift]);
                    if lifted_occ == 0 {
                        return (z_lift, 0);
                    }
                    return (z_end, lifted_occ);
                }
                (z_end, 1)
            };
            let orig_front = ep.z_front;
            let orig_rear = ep.z_rear;
            if front_occ == 1 {
                let (zf, fo) = try_lift(front_pos, orig_front, ep.floor_rear, orig_rear, 1.0);
                ep.z_front = zf;
                front_occ = fo;
            }
            if front_occ == 0 && rear_occ == 1 {
                let (zr, ro) = try_lift(rear_pos, orig_rear, ep.floor_front, orig_front, -1.0);
                ep.z_rear = zr;
                rear_occ = ro;
            }
            occ = if front_occ != 0 { front_occ } else { rear_occ };
        }
        if occ != 0 {
            return (ep, occ);
        }
        // High-torso / small-clearance_below robots (e.g. Thunder V4: h=0.39, clearance_below=0.05)
        // have a leg-collision gap between max step height and torso bottom; check the shin layer
        // above max step height and verify hits against measured stairs vs solid curbs/boxes.
        let shin_ceiling = SURFACE_MAX_DZ_M + self.resolution + self.clearance_below;
        if self.check_obstacle
            && support_height_m.is_finite()
            && support_height_m > shin_ceiling + 1e-6
        {
            let ox = self.cylinder_offset * cy;
            let oy = self.cylinder_offset * sy;
            if let Some(ff) = ep.floor_front {
                let z_shin = ff + shin_ceiling;
                let fxy = [center[0] + ox, center[1] + oy];
                if z_shin < ep.z_front - 1e-6
                    && self.occupied_fast(bits, [fxy[0], fxy[1], z_shin]) == 1
                    && self.shin_voxel_blocked(bits, fxy, ff, ep.z_front, z_shin, support_height_m)
                {
                    return (ep, 1);
                }
            }
            if let Some(rf) = ep.floor_rear {
                let z_shin = rf + shin_ceiling;
                let rxy = [center[0] - ox, center[1] - oy];
                if z_shin < ep.z_rear - 1e-6
                    && self.occupied_fast(bits, [rxy[0], rxy[1], z_shin]) == 1
                    && self.shin_voxel_blocked(bits, rxy, rf, ep.z_rear, z_shin, support_height_m)
                {
                    return (ep, 1);
                }
            }
        }
        (ep, 0)
    }

    /// Twin-cylinder occupancy aligned to local measured terrain slope (or `pose_pitch` on sparse scans).
    /// Always checks terrain probes when `support_height_m > 0.05` and measured voxels exist so
    /// non-climbable curbs/overhangs cannot bypass flat-slice checks.
    pub fn surface_cylinder_occupancy_pitched(
        &self,
        bits: ScanBitmaps<'_>,
        center: [f64; 3],
        yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
    ) -> i32 {
        if !self.valid || !yaw.is_finite() || !pose_pitch.is_finite() || !finite_vec3(center) {
            return -1;
        }
        let (sy, cy) = yaw.sin_cos();
        let terrain_aware = support_height_m.is_finite()
            && support_height_m > 0.05
            && self.cylinder_offset > 1e-6;
        if !terrain_aware || bits.measured.is_empty() {
            let z_half = if pose_pitch.abs() > 0.08 {
                self.cylinder_offset * pose_pitch.sin()
            } else {
                0.0
            };
            return self.cylinder_occupancy_pitched(bits, center, yaw, cy, sy, z_half);
        }
        if !self.check_obstacle {
            return i32::from(!self.no_go_boxes.is_empty() && self.no_go_pose(center, yaw, 0.0));
        }
        let Some(ep) = self.surface_cylinder_z_endpoints(
            bits,
            center,
            cy,
            sy,
            pose_pitch,
            support_height_m,
        ) else {
            return 1;
        };
        self.evaluate_surface_endpoints(bits, center, yaw, cy, sy, ep, support_height_m)
            .1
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

    pub fn prediction_intersects_pitched(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        start_z_rear_front: [f64; 2],
        end: [f64; 3],
        end_yaw: f64,
        end_z_rear_front: [f64; 2],
    ) -> bool {
        if self.predictions.is_empty() {
            return false;
        }
        let age_fraction = self.prediction_fraction(0.0);
        let (s_from, c_from) = start_yaw.sin_cos();
        let (s_to, c_to) = end_yaw.sin_cos();
        let union_min_z = start_z_rear_front[0]
            .min(start_z_rear_front[1])
            .min(end_z_rear_front[0])
            .min(end_z_rear_front[1]);
        let union_max_z = start_z_rear_front[0]
            .max(start_z_rear_front[1])
            .max(end_z_rear_front[0])
            .max(end_z_rear_front[1]);
        for pred in &self.predictions {
            if union_max_z < pred.min_z || union_min_z > pred.max_z {
                continue;
            }
            let current = [
                pred.start_x + age_fraction * (pred.end_x - pred.start_x),
                pred.start_y + age_fraction * (pred.end_y - pred.start_y),
            ];
            let pred_end = [pred.end_x, pred.end_y];
            let r_sq = pred.radius * pred.radius;
            for (idx, sign) in [(0usize, -1.0_f64), (1usize, 1.0_f64)] {
                let cyl_min_z = start_z_rear_front[idx].min(end_z_rear_front[idx]);
                let cyl_max_z = start_z_rear_front[idx].max(end_z_rear_front[idx]);
                if cyl_max_z < pred.min_z || cyl_min_z > pred.max_z {
                    continue;
                }
                let from = [
                    start[0] + sign * self.cylinder_offset * c_from,
                    start[1] + sign * self.cylinder_offset * s_from,
                ];
                let to = [
                    end[0] + sign * self.cylinder_offset * c_to,
                    end[1] + sign * self.cylinder_offset * s_to,
                ];
                if segment_squared(from, to, current, pred_end) <= r_sq {
                    return true;
                }
            }
        }
        false
    }

    #[allow(clippy::too_many_arguments)]
    pub fn prediction_intersects_surface(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
    ) -> bool {
        if self.predictions.is_empty() {
            return false;
        }
        let pitch_dz = if pose_pitch.is_finite() && pose_pitch.abs() > 0.08 {
            self.cylinder_offset * pose_pitch.sin()
        } else {
            0.0
        };
        let (ss, sc) = start_yaw.sin_cos();
        let (es, ec) = end_yaw.sin_cos();
        let s_rf = self
            .surface_cylinder_z_endpoints(bits, start, sc, ss, pose_pitch, support_height_m)
            .map_or([start[2] - pitch_dz, start[2] + pitch_dz], |ep| {
                [ep.z_rear, ep.z_front]
            });
        let e_rf = self
            .surface_cylinder_z_endpoints(bits, end, ec, es, pose_pitch, support_height_m)
            .map_or([end[2] - pitch_dz, end[2] + pitch_dz], |ep| {
                [ep.z_rear, ep.z_front]
            });
        self.prediction_intersects_pitched(start, start_yaw, s_rf, end, end_yaw, e_rf)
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
        if self.predictions.is_empty() {
            return false;
        }
        let (s_from, c_from) = start_yaw.sin_cos();
        let (s_to, c_to) = end_yaw.sin_cos();
        let split = if self.prediction_horizon_s > 1e-9 {
            (self.prediction_horizon_s - self.prediction_age_s).clamp(start_ahead_s, end_ahead_s)
        } else {
            start_ahead_s
        };
        let times = [start_ahead_s, split, end_ahead_s];
        let union_min_z = start_z_rear_front[0]
            .min(start_z_rear_front[1])
            .min(end_z_rear_front[0])
            .min(end_z_rear_front[1]);
        let union_max_z = start_z_rear_front[0]
            .max(start_z_rear_front[1])
            .max(end_z_rear_front[0])
            .max(end_z_rear_front[1]);

        for pred in &self.predictions {
            if union_max_z < pred.min_z || union_min_z > pred.max_z {
                continue;
            }
            let r_sq = pred.radius * pred.radius;
            let center_at = |ahead: f64| -> [f64; 2] {
                let f = self.prediction_fraction(ahead);
                [
                    pred.start_x + f * (pred.end_x - pred.start_x),
                    pred.start_y + f * (pred.end_y - pred.start_y),
                ]
            };
            for (idx, sign) in [(0usize, -1.0_f64), (1usize, 1.0_f64)] {
                let cyl_min_z = start_z_rear_front[idx].min(end_z_rear_front[idx]);
                let cyl_max_z = start_z_rear_front[idx].max(end_z_rear_front[idx]);
                if cyl_max_z < pred.min_z || cyl_min_z > pred.max_z {
                    continue;
                }
                let from = [
                    start[0] + sign * self.cylinder_offset * c_from,
                    start[1] + sign * self.cylinder_offset * s_from,
                ];
                let to = [
                    end[0] + sign * self.cylinder_offset * c_to,
                    end[1] + sign * self.cylinder_offset * s_to,
                ];
                if end_ahead_s == start_ahead_s {
                    if point_segment_squared(center_at(start_ahead_s), from, to) <= r_sq {
                        return true;
                    }
                    continue;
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
                for i in 0..2 {
                    if point_segment_squared([0.0, 0.0], rel_at(times[i]), rel_at(times[i + 1]))
                        <= r_sq
                    {
                        return true;
                    }
                }
            }
        }
        false
    }

    pub fn measured_segment_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> i32 {
        if self.no_go_sweep(start, start_yaw, end, end_yaw) {
            return 1;
        }
        if !self.check_obstacle {
            return 0;
        }
        let start_grid = self.to_grid_point(start);
        let end_grid = self.to_grid_point(end);
        let (sf, cf) = (start_yaw + self.grid_from_planning_yaw).sin_cos();
        let (st, ct) = (end_yaw + self.grid_from_planning_yaw).sin_cos();
        let from_off = [self.cylinder_offset * cf, self.cylinder_offset * sf];
        let to_off = [self.cylinder_offset * ct, self.cylinder_offset * st];
        for sign in [1.0_f64, -1.0_f64] {
            let state = self.occupied_grid_segment(
                bits,
                [
                    start_grid[0] + sign * from_off[0],
                    start_grid[1] + sign * from_off[1],
                    start_grid[2],
                ],
                [
                    end_grid[0] + sign * to_off[0],
                    end_grid[1] + sign * to_off[1],
                    end_grid[2],
                ],
                false,
            );
            if state != 0 {
                return state;
            }
        }
        0
    }

    #[inline]
    pub fn inflated_occupancy(&self, bits: ScanBitmaps<'_>, center: [f64; 3], yaw: f64) -> i32 {
        if !self.valid {
            return -1;
        }
        if self.no_go_pose(center, yaw, 0.0) {
            return 1;
        }
        if !self.check_obstacle {
            return 0;
        }
        if self.timed_prediction_intersects(center, yaw, center, yaw, 0.0, 0.0) {
            return 1;
        }
        self.cylinder_occupancy(bits, center, yaw)
    }

    #[inline]
    pub fn segment_inflated_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> i32 {
        if !self.valid {
            return -1;
        }
        if self.check_obstacle
            && self.timed_prediction_intersects(start, start_yaw, end, end_yaw, 0.0, 0.0)
        {
            return 1;
        }
        self.measured_segment_occupancy(bits, start, start_yaw, end, end_yaw)
    }

    pub fn boundary_departure_free(
        &self,
        bits: ScanBitmaps<'_>,
        start_pos: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
    ) -> bool {
        if self.no_go_sweep(start_pos, start_yaw, end, start_yaw)
            || self.prediction_intersects(start_pos, start_yaw, end, start_yaw)
        {
            return false;
        }
        if !self.valid
            || !start_yaw.is_finite()
            || (start_pos[2] - end[2]).abs() > 1e-6
            || distance_2d(start_pos, end) > 0.5
            || self.inflated_occupancy(bits, end, start_yaw) != 0
        {
            return false;
        }
        let (sy, cy) = start_yaw.sin_cos();
        let to_grid = |p: [f64; 3], sign: f64| -> [f64; 3] {
            self.to_grid_point([
                p[0] + sign * self.cylinder_offset * cy,
                p[1] + sign * self.cylinder_offset * sy,
                p[2],
            ])
        };
        let dx = end[0] - start_pos[0];
        let dy = end[1] - start_pos[1];
        let along = cy * dx + sy * dy;
        let across = cy * dy - sy * dx;
        for sign in [-1.0_f64, 1.0_f64] {
            let from = to_grid(start_pos, sign);
            let state = self.occupied_grid_segment(bits, from, to_grid(end, sign), true);
            if state == 0 {
                continue;
            }
            // An inflated wall can cover several cells of the trailing cylinder.
            // Only a straight departure can prove that all new volume is clear.
            if state < 0
                || sign * along >= 0.0
                || across.abs() > CONTACT_EPSILON
                || self.occupied_grid_state(bits, from) != 1
            {
                return false;
            }
            let Some(mut strip) = self.turn_box else {
                return false;
            };
            let half = 0.5 * self.cylinder_radius;
            strip.center[0] = sign * (self.cylinder_offset + half);
            strip.center[1] = 0.0;
            strip.half_size[0] = half;
            strip.half_size[1] = self.cylinder_radius;
            if self.obb_pose_occupancy(bits, strip, start_pos, start_yaw, 0.0, None) != 1 {
                return false;
            }
            // The leading half of the cylinder swept through the entire translation.
            let reach = half + 0.5 * along.abs();
            strip.center[0] = sign * (self.cylinder_offset - reach);
            strip.half_size[0] = reach;
            if self.obb_pose_occupancy(bits, strip, start_pos, start_yaw, 0.0, None) != 0 {
                return false;
            }
        }
        if let Some(obb) = self.turn_box {
            if self.obb_pose_occupancy(bits, obb, end, start_yaw, 0.0, None) != 0 {
                return false;
            }
            // Only the leading faces enter new volume on a fixed-heading translation.
            // Sweeping the whole start box would forbid leaving an existing buffer overlap.
            for (i, delta) in [along, across].into_iter().enumerate() {
                if delta.abs() <= CONTACT_EPSILON {
                    continue;
                }
                let mut face = obb;
                face.center[i] += obb.half_size[i].copysign(delta);
                face.half_size[i] = 0.0;
                if self.obb_sweep_occupancy(bits, face, start_pos, start_yaw, end, start_yaw, None)
                    != 0
                {
                    return false;
                }
            }
        }
        true
    }

    pub fn boundary_departure_free_surface(
        &self,
        bits: ScanBitmaps<'_>,
        start_pos: [f64; 3],
        start_yaw: f64,
        pitch: f64,
        support_height_m: f64,
        end: [f64; 3],
    ) -> bool {
        if !pitch.is_finite() {
            return false;
        }
        let terrain_aware = support_height_m.is_finite() && support_height_m > 0.05;
        if !terrain_aware && pitch.abs() <= 0.08 {
            return self.boundary_departure_free(bits, start_pos, start_yaw, end);
        }
        if self.no_go_sweep(start_pos, start_yaw, end, start_yaw) {
            return false;
        }
        let max_dz = (distance_2d(start_pos, end) * 0.90 + 0.26).max(0.30);
        if !self.valid
            || !start_yaw.is_finite()
            || !finite_vec3(start_pos)
            || !finite_vec3(end)
            || (start_pos[2] - end[2]).abs() > max_dz
            || distance_2d(start_pos, end) > 0.5
        {
            return false;
        }
        let (sy, cy) = start_yaw.sin_cos();
        let pitch_dz = if pitch.abs() > 0.08 {
            self.cylinder_offset * pitch.sin()
        } else {
            0.0
        };
        let (e_zf, e_zr) = if terrain_aware && self.cylinder_offset > 1e-6 && !bits.measured.is_empty()
        {
            if !self.check_obstacle {
                if !self.no_go_boxes.is_empty() && self.no_go_pose(end, start_yaw, 0.0) {
                    return false;
                }
                (end[2] + pitch_dz, end[2] - pitch_dz)
            } else {
                let Some(raw_end_ep) =
                    self.surface_cylinder_z_endpoints(bits, end, cy, sy, pitch, support_height_m)
                else {
                    return false;
                };
                let (end_ep, end_occ) = self.evaluate_surface_endpoints(
                    bits,
                    end,
                    start_yaw,
                    cy,
                    sy,
                    raw_end_ep,
                    support_height_m,
                );
                if end_occ != 0 {
                    return false;
                }
                (end_ep.z_front, end_ep.z_rear)
            }
        } else {
            if self.surface_cylinder_occupancy_pitched(bits, end, start_yaw, pitch, support_height_m)
                != 0
            {
                return false;
            }
            (end[2] + pitch_dz, end[2] - pitch_dz)
        };
        let (s_zf, s_zr) = self
            .surface_cylinder_z_endpoints(bits, start_pos, cy, sy, pitch, support_height_m)
            .map_or((start_pos[2] + pitch_dz, start_pos[2] - pitch_dz), |raw_ep| {
                let (lifted_ep, _) = self.evaluate_surface_endpoints(
                    bits,
                    start_pos,
                    start_yaw,
                    cy,
                    sy,
                    raw_ep,
                    support_height_m,
                );
                (lifted_ep.z_front, lifted_ep.z_rear)
            });
        if self.prediction_intersects_pitched(
            start_pos,
            start_yaw,
            [s_zr, s_zf],
            end,
            start_yaw,
            [e_zr, e_zf],
        ) {
            return false;
        }
        let ox = self.cylinder_offset * cy;
        let oy = self.cylinder_offset * sy;
        let segs = [
            (
                self.to_grid_point([start_pos[0] + ox, start_pos[1] + oy, s_zf]),
                self.to_grid_point([end[0] + ox, end[1] + oy, e_zf]),
            ),
            (
                self.to_grid_point([start_pos[0] - ox, start_pos[1] - oy, s_zr]),
                self.to_grid_point([end[0] - ox, end[1] - oy, e_zr]),
            ),
        ];
        for (a, b) in segs {
            if self.occupied_grid_segment(bits, a, b, true) != 0 {
                return false;
            }
        }
        true
    }

    pub fn inflate_occupancy_segment(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> i32 {
        if !self.valid {
            return -1;
        }
        let (dx, dy, dz) = (end[0] - start[0], end[1] - start[1], end[2] - start[2]);
        let norm = (dx * dx + dy * dy + dz * dz).sqrt();
        let steps = 1.max((norm / self.effective_resolution()).ceil() as i32);
        let turn = (end_yaw - start_yaw).sin().atan2((end_yaw - start_yaw).cos());
        let clear_departure = self.allow_boundary_departure
            && turn.abs() <= 1e-6
            && self.at_robot_position(start)
            && self.boundary_departure_free(bits, start, start_yaw, end);
        for i in 0..=steps {
            if i == 0 && clear_departure {
                continue;
            }
            let frac = (i as f64) / (steps as f64);
            let occ = self.cylinder_occupancy(
                bits,
                [start[0] + frac * dx, start[1] + frac * dy, start[2] + frac * dz],
                start_yaw + frac * turn,
            );
            if occ != 0 {
                return occ;
            }
        }
        0
    }

    #[allow(clippy::too_many_arguments)]
    pub fn braking_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        body_pos: [f64; 3],
        body_yaw: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> i32 {
        self.braking_occupancy_impl(
            bits,
            body_pos,
            body_yaw,
            None,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn braking_occupancy_impl(
        &self,
        bits: ScanBitmaps<'_>,
        body_pos: [f64; 3],
        body_yaw: f64,
        braking_box: Option<ObbBox>,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> i32 {
        if !self.valid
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
            return -1;
        }
        let (body_sin, body_cos) = body_yaw.sin_cos();
        let speed = vx.hypot(vy);
        let stop_time = (speed / linear_decel).max(wz.abs() / yaw_decel);
        let duration = reaction_s + stop_time;
        let effective_duration = reaction_s + 0.5 * stop_time;
        let pose_at = |time: f64| {
            braking_arc_pose(body_pos, body_yaw, body_cos, body_sin, vx, vy, wz, time)
        };
        if let Some(obb) = braking_box {
            let radius = obb.sweep_radius();
            let point_speed = speed + radius * wz.abs();
            let mut start = 0.0;
            let mut span = effective_duration;
            loop {
                let half = 0.5 * span;
                let (x, y, heading) = pose_at(start + half);
                // In the midpoint frame bound translation, heading drift and corner travel.
                // A clear bound covers the entire interval. Refine only near obstacles.
                let pad = wz.abs() * half * (radius + speed * effective_duration);
                let mut hull = obb;
                hull.half_size[0] += vx.abs() * half + pad;
                hull.half_size[1] += vy.abs() * half + pad;
                let state = self.obb_pose_occupancy(
                    bits,
                    hull,
                    [x, y, body_pos[2]],
                    heading,
                    0.0,
                    None,
                );
                if state == 0 {
                    start += span;
                    if start >= effective_duration {
                        break;
                    }
                    span = (2.0 * span).min(effective_duration - start);
                } else if (wz == 0.0 && (vx == 0.0 || vy == 0.0))
                    || point_speed * span <= BOUNDARY_EPSILON
                    || self.obb_pose_occupancy(bits, obb, [x, y, body_pos[2]], heading, 0.0, None)
                        != 0
                {
                    return state;
                } else {
                    span = half;
                }
            }
        }
        let swept_length = (speed + self.cylinder_offset * wz.abs()) * effective_duration;
        let spacing = (0.5 * self.effective_resolution()).max(1e-3);
        let spatial_samples = (swept_length / spacing).max(wz.abs() * effective_duration / 0.05);
        // Only enforce 100 Hz temporal oversampling when timed dynamic predictions exist.
        let samples = 1.max(
            if self.predictions.is_empty() {
                spatial_samples
            } else {
                spatial_samples.max(duration / 0.01)
            }
            .ceil() as i32,
        );

        let mut prev_pos = body_pos;
        let mut prev_yaw = body_yaw;
        let mut prev_time = 0.0_f64;
        for i in 1..=samples {
            let elapsed = duration * (i as f64) / (samples as f64);
            let braking = 0.0_f64.max(elapsed - reaction_s);
            let time = if stop_time > 0.0 {
                elapsed - 0.5 * braking * braking / stop_time
            } else {
                elapsed
            };
            let (nx, ny, next_yaw) = pose_at(time);
            let next_pos = [nx, ny, body_pos[2]];
            if self.timed_prediction_intersects(
                prev_pos, prev_yaw, next_pos, next_yaw, prev_time, elapsed,
            ) {
                return 1;
            }
            let occupied =
                self.measured_segment_occupancy(bits, prev_pos, prev_yaw, next_pos, next_yaw);
            if occupied != 0 {
                return occupied;
            }
            prev_pos = next_pos;
            prev_yaw = next_yaw;
            prev_time = elapsed;
        }
        0
    }

    #[allow(clippy::too_many_arguments)]
    pub fn braking_scale(
        &self,
        bits: ScanBitmaps<'_>,
        body_pos: [f64; 3],
        body_yaw: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> f64 {
        bisect_braking_scale(|s| {
            self.braking_occupancy(
                bits,
                body_pos,
                body_yaw,
                vx * s,
                vy * s,
                wz * s,
                reaction_s,
                linear_decel,
                yaw_decel,
            )
        })
    }

    #[allow(clippy::too_many_arguments)]
    pub fn braking_occupancy_pitched(
        &self,
        bits: ScanBitmaps<'_>,
        body_pos: [f64; 3],
        body_yaw: f64,
        pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> i32 {
        let (st, dn) = self.braking_occupancy_pitched_impl(
            bits,
            body_pos,
            body_yaw,
            pitch,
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

    /// Single-pass fused static + dynamic braking occupancy check returning `(static_occ, dyn_occ)`.
    /// Eliminates running the surface-probing braking sweep twice when separating static vs dynamic blocks.
    #[allow(clippy::too_many_arguments)]
    pub fn braking_occupancy_pitched_split(
        &self,
        bits: ScanBitmaps<'_>,
        body_pos: [f64; 3],
        body_yaw: f64,
        pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> (i32, i32) {
        self.braking_occupancy_pitched_impl(
            bits,
            body_pos,
            body_yaw,
            pitch,
            support_height_m,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
            true,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn braking_occupancy_pitched_impl(
        &self,
        bits: ScanBitmaps<'_>,
        body_pos: [f64; 3],
        body_yaw: f64,
        pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
        split_static_dyn: bool,
    ) -> (i32, i32) {
        if !self.valid
            || !pitch.is_finite()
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
        let follow_z = support_height_m.is_finite() && support_height_m > 0.05;
        if !split_static_dyn && !follow_z && pitch.abs() <= 0.08 {
            let occ = self.braking_occupancy(
                bits,
                body_pos,
                body_yaw,
                vx,
                vy,
                wz,
                reaction_s,
                linear_decel,
                yaw_decel,
            );
            return (occ, 0);
        }

        let (body_sin, body_cos) = body_yaw.sin_cos();
        let surface_probing = follow_z
            && self.cylinder_offset > 1e-6
            && self.check_obstacle
            && !bits.measured.is_empty();
        let (start_z_rf, eff_support_h) = if surface_probing {
            let Some(ep) = self.surface_cylinder_z_endpoints(
                bits,
                body_pos,
                body_cos,
                body_sin,
                pitch,
                support_height_m,
            ) else {
                return (1, 0);
            };
            // Preserve crouched body height across all subsequent braking steps without
            // altering standing or stair-straddling height.
            let eff_h = match (ep.floor_front, ep.floor_rear) {
                (Some(ff), Some(rf)) => {
                    (0.5 * (ep.z_front + ep.z_rear) - 0.5 * (ff + rf)).clamp(0.15, support_height_m)
                }
                _ => support_height_m,
            };
            let (lifted_ep, start_occ) = self.evaluate_surface_endpoints(
                bits,
                body_pos,
                body_yaw,
                body_cos,
                body_sin,
                ep,
                eff_h,
            );
            if start_occ != 0 {
                return (start_occ, 0);
            }
            ([lifted_ep.z_rear, lifted_ep.z_front], eff_h)
        } else {
            let start_occ = self.surface_cylinder_occupancy_pitched(
                bits,
                body_pos,
                body_yaw,
                pitch,
                support_height_m,
            );
            if start_occ != 0 {
                return (start_occ, 0);
            }
            let z_half = if pitch.abs() > 0.08 {
                self.cylinder_offset * pitch.sin()
            } else {
                0.0
            };
            ([body_pos[2] - z_half, body_pos[2] + z_half], support_height_m)
        };

        let speed = vx.hypot(vy);
        let stop_time = (speed / linear_decel).max(wz.abs() / yaw_decel);
        let duration = reaction_s + stop_time;
        let effective_duration = reaction_s + 0.5 * stop_time;
        let swept_length = (speed + self.cylinder_offset * wz.abs()) * effective_duration;
        let res = self.effective_resolution();
        let sampling_spacing = (0.5 * res).max(1e-3);
        let check_dyn = !self.predictions.is_empty();
        let temporal_samples = if check_dyn { duration / 0.01 } else { 0.0 };
        let samples = 1.max(
            (swept_length / sampling_spacing)
                .max(wz.abs() * effective_duration / 0.05)
                .max(temporal_samples)
                .ceil() as i32,
        );

        let voxel_key =
            |x: f64, y: f64, z: f64, cy: f64, sy: f64| -> (i64, i64, i64, i64, i64, i64) {
                let ox = self.cylinder_offset * cy;
                let oy = self.cylinder_offset * sy;
                let gc = self.to_grid_point([x, y, z]);
                let gf = self.to_grid_point([x + ox, y + oy, z]);
                let gr = self.to_grid_point([x - ox, y - oy, z]);
                (
                    self.axes[0].index(gc[0]),
                    self.axes[1].index(gc[1]),
                    self.axes[0].index(gf[0]),
                    self.axes[1].index(gf[1]),
                    self.axes[0].index(gr[0]),
                    self.axes[1].index(gr[1]),
                )
            };
        let can_dedup_voxel = surface_probing && self.cylinder_offset <= 0.22;
        let mut last_voxel_key = can_dedup_voxel
            .then(|| voxel_key(body_pos[0], body_pos[1], body_pos[2], body_cos, body_sin));
        let max_ring = ((0.10 / self.resolution).round() as i64).clamp(1, 2);
        let mut prev_pos = body_pos;
        let mut prev_yaw = body_yaw;
        let mut prev_z_rf = start_z_rf;
        let mut prev_time = 0.0_f64;
        let mut cum_xy = 0.0_f64;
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
            cum_xy += step_xy;
            let (eff_n_sin, eff_n_cos) = next_yaw.sin_cos();
            let cur_key = can_dedup_voxel
                .then(|| voxel_key(nx, ny, prev_pos[2], eff_n_cos, eff_n_sin));
            let (next_pos, next_z_rf, occupied) = if cur_key.is_some() && cur_key == last_voxel_key
            {
                // Consecutive sub-voxel braking samples in identical center/front/rear cells
                // reuse verified static voxel clearance while still checking no-go & predictions.
                let ng_occ = if !self.no_go_boxes.is_empty()
                    && self.no_go_pose([nx, ny, prev_pos[2]], next_yaw, 0.0)
                {
                    1
                } else {
                    0
                };
                ([nx, ny, prev_pos[2]], prev_z_rf, ng_occ)
            } else {
                let nz = if follow_z && step_xy > 1e-6 && !bits.measured.is_empty() {
                    match self.probe_surface_z_ring(
                        bits,
                        nx,
                        ny,
                        prev_pos[2],
                        eff_support_h,
                        SURFACE_MAX_DZ_M,
                        max_ring,
                    ) {
                        SurfaceProbe::Blocked => return (1, i32::from(dyn_hit)),
                        SurfaceProbe::Clear(raw_nz) => {
                            let grade_bound = cum_xy * 0.90 + 0.26;
                            raw_nz.clamp(body_pos[2] - grade_bound, body_pos[2] + grade_bound)
                        }
                        SurfaceProbe::Missing => prev_pos[2],
                    }
                } else {
                    prev_pos[2]
                };
                let next_pos = [nx, ny, nz];
                let (next_z_rf, occupied) = if surface_probing {
                    let Some(ep) = self.surface_cylinder_z_endpoints_anchored(
                        bits,
                        next_pos,
                        eff_n_cos,
                        eff_n_sin,
                        pitch,
                        eff_support_h,
                        Some(nz),
                        max_ring,
                    ) else {
                        return (1, i32::from(dyn_hit));
                    };
                    let (lifted_ep, occ) = self.evaluate_surface_endpoints(
                        bits,
                        next_pos,
                        next_yaw,
                        eff_n_cos,
                        eff_n_sin,
                        ep,
                        eff_support_h,
                    );
                    ([lifted_ep.z_rear, lifted_ep.z_front], occ)
                } else {
                    let occ = self.surface_cylinder_occupancy_pitched(
                        bits,
                        next_pos,
                        next_yaw,
                        pitch,
                        eff_support_h,
                    );
                    let z_half = if pitch.abs() > 0.08 {
                        self.cylinder_offset * pitch.sin()
                    } else {
                        0.0
                    };
                    ([next_pos[2] - z_half, next_pos[2] + z_half], occ)
                };
                if occupied == 0 {
                    last_voxel_key = cur_key;
                }
                (next_pos, next_z_rf, occupied)
            };
            if check_dyn && !dyn_hit {
                if self.timed_prediction_intersects_pitched(
                    prev_pos,
                    prev_yaw,
                    prev_z_rf,
                    next_pos,
                    next_yaw,
                    next_z_rf,
                    prev_time,
                    elapsed,
                ) {
                    if !split_static_dyn {
                        return (0, 1);
                    }
                    dyn_hit = true;
                }
            }
            if occupied != 0 {
                return (occupied, i32::from(dyn_hit));
            }
            prev_pos = next_pos;
            prev_yaw = next_yaw;
            prev_z_rf = next_z_rf;
            prev_time = elapsed;
        }
        (0, i32::from(dyn_hit))
    }

    #[allow(clippy::too_many_arguments)]
    pub fn braking_scale_pitched(
        &self,
        bits: ScanBitmaps<'_>,
        body_pos: [f64; 3],
        body_yaw: f64,
        pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> f64 {
        let follow_z = support_height_m.is_finite() && support_height_m > 0.05;
        if !follow_z && pitch.is_finite() && pitch.abs() <= 0.08 {
            return self.braking_scale(
                bits,
                body_pos,
                body_yaw,
                vx,
                vy,
                wz,
                reaction_s,
                linear_decel,
                yaw_decel,
            );
        }
        bisect_braking_scale(|s| {
            self.braking_occupancy_pitched(
                bits,
                body_pos,
                body_yaw,
                pitch,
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
}
