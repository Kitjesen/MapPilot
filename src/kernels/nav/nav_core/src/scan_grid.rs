//! Deterministic 3D twin-cylinder & multi-part `Body` voxel collision, clearance,
//! terrain support refinement, and swept-trajectory queries for SCAN local planning.
//!
//! Zero `unsafe` in pure logic: live bitmap slices (`ScanBitmaps`) are borrowed at the
//! `extern "C"` boundary (`lib.rs`) so in-place test mutations stay sound and visible.
//!
//! Preserves 100% of C++ `nav_kernel::local::scan::Grid` 3D geometry semantics:
//! - Fractional-origin `GridAxis` cell indexing and 3D Amanatides-Woo DDA traversal
//! - Optional 3D articulated/compound `Body` parts (`crate::body`) + ref-counted `NavTerrain`
//!   support plane & hit-bounds refinement (`bodyPoseOccupancy`, `bodySweepOccupancy`,
//!   `brakingOccupancy`/`brakingScale` with terrain-following braking arcs & shared surface cache,
//!   `noGoPose`/`noGoSweep`, `bodyPredictionIntersects`, and `boundaryDepartureFree` with source
//!   sweep + initial buffer-cell exclusion)
//! - Twin-cylinder inflated occupancy, no-go AABB pose & swept queries, and timed/swept
//!   predicted obstacle intersections
//! - 4-slot cached 2D OR-projected Z-band bitmasks + 8-connected boundary masks for
//!   measured cylinder clearance and up-to-4 opposing octant clearance hits
//! - Rate-limited `ClearanceDeparture` and `GridMap` segment/trajectory helpers

use std::cell::RefCell;
use std::sync::Arc;

use crate::body::{
    self, LtNavAabb, LtNavPose, LtNavTerrainSurface, LtNavVec3, NavTerrain,
};

mod body_collision;
mod trajectory;
mod types;
mod view;
#[cfg(test)]
mod tests;

use self::types::*;
pub use self::types::{
    normalize_angle, GridAxis, LtScanBodyConfig, LtScanBsplineCheckResult,
    LtScanClearanceDeparture, LtScanClearanceSample, LtScanGridConfig, LtScanNoGoBox,
    LtScanPrediction, ScanBitmaps, ScanBody, ScanBspline3d, LT_SCAN_TRAJ_HIT_CLEAR,
    LT_SCAN_TRAJ_HIT_DYNAMIC, LT_SCAN_TRAJ_HIT_INVALID, LT_SCAN_TRAJ_HIT_STATIC,
};
pub(crate) use self::view::FlatOccPlane;
pub use self::view::ScanGridView;

const BODY_SWEEP_SPACING_M: f64 = 0.01;
const BOUNDARY_EPSILON: f64 = 1e-4;
const CONTACT_EPSILON: f64 = 1e-12;
const INLINE_BODY_PARTS: usize = 16;

#[derive(Clone, Default)]
struct MeasuredBand2D {
    z0: i32,
    z1: i32,
    valid: bool,
    bits: Vec<u64>,
    boundary: Vec<u64>,
}

#[derive(Clone, Default)]
struct BandCacheState {
    slots: [MeasuredBand2D; 4],
    scratch: Vec<u64>,
    next: usize,
}

#[derive(Clone)]
pub struct ScanGrid {
    valid: bool,
    check_obstacle: bool,
    collision_valid: bool,
    allow_boundary_departure: bool,
    configured_resolution: f64,
    cylinder_offset: f64,
    cylinder_radius: f64,
    clearance_below: f64,
    clearance_above: f64,
    heading_align_threshold_rad: f64,
    max_departure_yaw_rate_rad_s: f64,
    heading_sweep_padding: f64,
    robot_yaw: f64,
    robot_pos: [f64; 3],
    prediction_age_s: f64,
    prediction_horizon_s: f64,
    size_x: i32,
    size_y: i32,
    size_z: i32,
    cell_count: usize,
    resolution: f64,
    inv_resolution: f64,
    axes: [GridAxis; 3],
    axis_origin: [f64; 3],
    aabb_min: [f64; 3],
    aabb_max: [f64; 3],
    aabb_min_eps: [f64; 3],
    aabb_max_eps: [f64; 3],
    grid_from_planning_translation: [f64; 3],
    grid_from_planning_yaw: f64,
    grid_from_planning_cos: f64,
    grid_from_planning_sin: f64,
    gfp_identity: bool,
    body_headings: Vec<f64>,
    no_go_boxes: Vec<LtScanNoGoBox>,
    predictions: Vec<LtScanPrediction>,
    body: Option<ScanBody>,
    terrain: Option<Arc<NavTerrain>>,
    band_cache: RefCell<BandCacheState>,
}

impl ScanGrid {
    #[inline]
    pub fn view<'a>(&'a self, bits: ScanBitmaps<'a>) -> ScanGridView<'a> {
        ScanGridView { grid: self, bits }
    }

    /// Construct a `ScanGrid` from safe owned/borrowed parameters (zero `unsafe`).
    pub fn from_parts(
        cfg: &LtScanGridConfig,
        body_headings: Vec<f64>,
        no_go_boxes: Vec<LtScanNoGoBox>,
        predictions: Vec<LtScanPrediction>,
        body: Option<ScanBody>,
        terrain: Option<Arc<NavTerrain>>,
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
        let inv_resolution = 1.0 / safe_res;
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
            heading_align_threshold_rad: cfg.heading_align_threshold_rad,
            max_departure_yaw_rate_rad_s: cfg.max_departure_yaw_rate_rad_s,
            heading_sweep_padding: cfg.heading_sweep_padding,
            robot_yaw: cfg.robot_yaw,
            robot_pos: cfg.robot_pos,
            prediction_age_s: cfg.prediction_age_s,
            prediction_horizon_s: cfg.prediction_horizon_s,
            size_x: cfg.size_x,
            size_y: cfg.size_y,
            size_z: cfg.size_z,
            cell_count,
            resolution: cfg.resolution,
            inv_resolution,
            axes,
            axis_origin,
            aabb_min: cfg.aabb_min,
            aabb_max: cfg.aabb_max,
            aabb_min_eps,
            aabb_max_eps,
            grid_from_planning_translation: cfg.grid_from_planning_translation,
            grid_from_planning_yaw: cfg.grid_from_planning_yaw,
            grid_from_planning_cos: cfg.grid_from_planning_cos,
            grid_from_planning_sin: cfg.grid_from_planning_sin,
            gfp_identity,
            body_headings,
            no_go_boxes,
            predictions,
            body,
            terrain,
            band_cache: RefCell::new(BandCacheState::default()),
        }
    }

    /// Update per-tick dynamic fields in-place without reallocating the grid,
    /// cloning `NavTerrain`, or clearing `band_cache`.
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

    #[cfg(test)]
    fn band_cache_valid_count(&self) -> usize {
        self.band_cache
            .borrow()
            .slots
            .iter()
            .filter(|s| s.valid)
            .count()
    }

    #[inline(always)]
    pub fn valid(&self) -> bool {
        self.valid
    }

    #[inline(always)]
    pub fn has_body(&self) -> bool {
        self.body.is_some()
    }

    #[inline(always)]
    pub fn has_fixed_body_heading(&self) -> bool {
        !self.body_headings.is_empty()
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
    pub(crate) fn check_obstacle(&self) -> bool {
        self.check_obstacle
    }

    #[inline(always)]
    pub(crate) fn collision_valid(&self) -> bool {
        self.collision_valid
    }

    #[inline(always)]
    pub(crate) fn cylinder_radius(&self) -> f64 {
        self.cylinder_radius
    }

    #[inline(always)]
    pub fn cylinder_offset(&self) -> f64 {
        self.cylinder_offset
    }

    #[inline(always)]
    pub(crate) fn clearance_below(&self) -> f64 {
        self.clearance_below
    }

    #[inline(always)]
    pub(crate) fn clearance_above(&self) -> f64 {
        self.clearance_above
    }

    #[inline(always)]
    pub(crate) fn dimensions(&self) -> (i32, i32, i32) {
        (self.size_x, self.size_y, self.size_z)
    }

    #[inline(always)]
    pub(crate) fn resolution(&self) -> f64 {
        self.resolution
    }

    #[inline(always)]
    pub(crate) fn aabb_min(&self) -> [f64; 3] {
        self.aabb_min
    }

    #[inline(always)]
    pub(crate) fn no_go_boxes(&self) -> &[LtScanNoGoBox] {
        &self.no_go_boxes
    }

    #[inline(always)]
    pub(crate) fn predictions(&self) -> &[LtScanPrediction] {
        &self.predictions
    }

    #[inline(always)]
    pub(crate) fn prediction_timing(&self) -> (f64, f64) {
        (self.prediction_age_s, self.prediction_horizon_s)
    }

    #[inline(always)]
    pub(crate) fn grid_from_planning_transform(&self) -> ([f64; 3], f64, f64) {
        (
            self.grid_from_planning_translation,
            self.grid_from_planning_cos,
            self.grid_from_planning_sin,
        )
    }

    #[inline(always)]
    pub(crate) fn cell_count(&self) -> usize {
        self.cell_count
    }

    #[inline(always)]
    pub fn effective_resolution(&self) -> f64 {
        if self.check_obstacle {
            self.resolution
        } else {
            self.configured_resolution
        }
    }

    #[inline(always)]
    pub fn at_robot_position(&self, p: [f64; 3]) -> bool {
        (p[0] - self.robot_pos[0]).abs() <= 1e-6
            && (p[1] - self.robot_pos[1]).abs() <= 1e-6
            && (p[2] - self.robot_pos[2]).abs() <= 1e-6
    }

    #[inline(always)]
    fn to_grid_point(&self, p: [f64; 3]) -> [f64; 3] {
        let c = self.grid_from_planning_cos;
        let s = self.grid_from_planning_sin;
        [
            self.grid_from_planning_translation[0] + c * p[0] - s * p[1],
            self.grid_from_planning_translation[1] + s * p[0] + c * p[1],
            self.grid_from_planning_translation[2] + p[2],
        ]
    }

    #[inline(always)]
    fn occupied_linear(&self, inflated: &[u8], linear: usize) -> bool {
        if !self.collision_valid || linear >= self.cell_count {
            return true;
        }
        let byte_idx = linear >> 3;
        if byte_idx >= inflated.len() {
            return true;
        }
        (inflated[byte_idx] & (1u8 << (linear & 7))) != 0
    }

    #[inline(always)]
    fn measured_linear(measured: &[u8], linear: usize) -> bool {
        let byte_idx = linear >> 3;
        byte_idx < measured.len() && (measured[byte_idx] & (1u8 << (linear & 7))) != 0
    }

    #[inline]
    pub fn occupied_grid_state(&self, bits: ScanBitmaps<'_>, point: [f64; 3]) -> i32 {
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
        if self.occupied_linear(bits.inflated, linear) {
            1
        } else {
            0
        }
    }

    #[inline]
    pub fn occupied_state(&self, bits: ScanBitmaps<'_>, planning_point: [f64; 3]) -> i32 {
        if !self.valid || !finite_vec3(planning_point) {
            return -1;
        }
        self.occupied_grid_state(bits, self.to_grid_point(planning_point))
    }

    /// Division-free, floor()-free 3D voxel lookup for MPPI rollout hot paths.
    #[inline(always)]
    fn occupied_grid_fast(&self, bits: ScanBitmaps<'_>, point: [f64; 3]) -> i32 {
        if !(point[0] >= self.aabb_min_eps[0]
            && point[0] <= self.aabb_max_eps[0]
            && point[1] >= self.aabb_min_eps[1]
            && point[1] <= self.aabb_max_eps[1]
            && point[2] >= self.aabb_min_eps[2]
            && point[2] <= self.aabb_max_eps[2])
        {
            return -1;
        }
        let inv = self.inv_resolution;
        let ix = ((point[0] - self.axis_origin[0]) * inv) as usize;
        let iy = ((point[1] - self.axis_origin[1]) * inv) as usize;
        let iz = ((point[2] - self.axis_origin[2]) * inv) as usize;
        let sx = self.size_x as usize;
        let sy = self.size_y as usize;
        let sz = self.size_z as usize;
        if ix >= sx || iy >= sy || iz >= sz {
            return -1;
        }
        let linear = (iz * sy + iy) * sx + ix;
        if self.occupied_linear(bits.inflated, linear) {
            1
        } else {
            0
        }
    }

    #[inline(always)]
    fn occupied_fast(&self, bits: ScanBitmaps<'_>, planning_point: [f64; 3]) -> i32 {
        if !self.valid {
            return -1;
        }
        let gp = if self.gfp_identity {
            planning_point
        } else {
            self.to_grid_point(planning_point)
        };
        self.occupied_grid_fast(bits, gp)
    }

    /// Precompute the flat-Z inflated bitmap plane offset once per tick when grid frame == planning
    /// frame and no extra no-go/fixed-heading hooks apply.
    #[inline]
    pub(crate) fn flat_occ_z_plane(
        &self,
        bits: ScanBitmaps<'_>,
        z_planning: f64,
    ) -> Option<usize> {
        if !self.valid
            || !self.check_obstacle
            || !self.collision_valid
            || !self.no_go_boxes.is_empty()
            || !self.body_headings.is_empty()
            || !self.gfp_identity
            || !(z_planning >= self.aabb_min_eps[2] && z_planning <= self.aabb_max_eps[2])
            || bits.inflated.len().saturating_mul(8) < self.cell_count
        {
            return None;
        }
        let iz = ((z_planning - self.axis_origin[2]) * self.inv_resolution) as usize;
        if iz >= self.size_z as usize {
            return None;
        }
        Some(iz * (self.size_y as usize) * (self.size_x as usize))
    }

    /// Ultra-fast flat-Z twin-cylinder occupancy check (zero div, zero floor(), zero Z math).
    #[inline(always)]
    pub(crate) fn cylinder_occupancy_flat(
        &self,
        inflated: &[u8],
        x: f64,
        y: f64,
        ox: f64,
        oy: f64,
        z_plane_off: usize,
    ) -> i32 {
        let sx = self.size_x as usize;
        let sy = self.size_y as usize;
        let inv = self.inv_resolution;
        let min_x = self.aabb_min_eps[0];
        let max_x = self.aabb_max_eps[0];
        let min_y = self.aabb_min_eps[1];
        let max_y = self.aabb_max_eps[1];
        let orig_x = self.axis_origin[0];
        let orig_y = self.axis_origin[1];

        let fx = x + ox;
        let fy = y + oy;
        if !(fx >= min_x && fx <= max_x && fy >= min_y && fy <= max_y) {
            return -1;
        }
        let ix = ((fx - orig_x) * inv) as usize;
        let iy = ((fy - orig_y) * inv) as usize;
        if ix >= sx || iy >= sy {
            return -1;
        }
        let lin = z_plane_off + iy * sx + ix;
        if (inflated[lin >> 3] & (1u8 << (lin & 7))) != 0 {
            return 1;
        }

        let rx = x - ox;
        let ry = y - oy;
        if !(rx >= min_x && rx <= max_x && ry >= min_y && ry <= max_y) {
            return -1;
        }
        let rix = ((rx - orig_x) * inv) as usize;
        let riy = ((ry - orig_y) * inv) as usize;
        if rix >= sx || riy >= sy {
            return -1;
        }
        let rlin = z_plane_off + riy * sx + rix;
        if (inflated[rlin >> 3] & (1u8 << (rlin & 7))) != 0 {
            1
        } else {
            0
        }
    }

    /// Estimate gently-sloped floor elevation at `(x, y)` relative to `ref_z`,
    /// bounded by `max_dz` while rejecting columns with vertical obstacles or barriers above ground.
    pub fn follow_surface_z(
        &self,
        bits: ScanBitmaps<'_>,
        x: f64,
        y: f64,
        ref_z: f64,
        support_height_m: f64,
        max_dz: f64,
    ) -> f64 {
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
            return ref_z;
        }
        let gp = self.to_grid_point([x, y, ref_z]);
        let ix = self.axes[0].index(gp[0]);
        let iy = self.axes[1].index(gp[1]);
        if ix < 0 || ix >= self.size_x as i64 || iy < 0 || iy >= self.size_y as i64 {
            return ref_z;
        }
        let sx = self.size_x as usize;
        let sy = self.size_y as usize;
        let sz = self.size_z as usize;
        let plane = sx * sy;
        let xy_lin = (iy as usize) * sx + (ix as usize);
        let ref_floor_z = gp[2] - support_height_m;
        let z_lo = self.axes[2].index(ref_floor_z - max_dz).clamp(0, sz as i64 - 1) as usize;
        let z_hi = self.axes[2].index(ref_floor_z + max_dz).clamp(0, sz as i64 - 1) as usize;
        let mut best_iz: Option<usize> = None;
        for iz in (z_lo..=z_hi).rev() {
            if Self::measured_linear(bits.measured, iz * plane + xy_lin) {
                best_iz = Some(iz);
                break;
            }
        }
        let Some(floor_iz) = best_iz else {
            return ref_z;
        };
        let floor_z = self.aabb_min[2] + (floor_iz as f64 + 0.5) * self.resolution;
        let obs_lo = self.axes[2]
            .index(floor_z + (self.resolution * 2.5).max(0.14))
            .max(floor_iz as i64 + 1)
            .min(sz as i64);
        let obs_hi = self.axes[2]
            .index(floor_z + support_height_m + 0.25)
            .clamp(-1, sz as i64 - 1);
        if obs_lo <= obs_hi {
            for iz in (obs_lo as usize)..=(obs_hi as usize) {
                if Self::measured_linear(bits.measured, iz * plane + xy_lin) {
                    return ref_z;
                }
            }
        }
        ref_z + (floor_z - ref_floor_z).clamp(-max_dz, max_dz)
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
            let direction = to[axis] - from[axis];
            step[axis] = if direction > 0.0 { 1 } else { -1 };
            delta[axis] = 1.0 / direction.abs();
            let boundary = from[axis].floor() + if step[axis] > 0 { 1.0 } else { 0.0 };
            next[axis] = (boundary - from[axis]) / direction;
        }

        let sx = self.size_x as usize;
        let sy = self.size_y as usize;
        while cell != target {
            let crossing = next[0].min(next[1]).min(next[2]);
            let tolerance = 4.0 * f64::EPSILON * (1.0_f64).max(crossing.abs());
            let crosses = [
                next[0] - crossing <= tolerance,
                next[1] - crossing <= tolerance,
                next[2] - crossing <= tolerance,
            ];
            for direction in [1i32, -1i32] {
                let mut moved = false;
                for axis in 0..3 {
                    if !crosses[axis] || step[axis] != direction {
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
                let linear = ((cell[2] as usize) * sy + (cell[1] as usize)) * sx
                    + (cell[0] as usize);
                if self.occupied_linear(bits.inflated, linear) {
                    return 1;
                }
            }
        }
        0
    }

    #[inline]
    fn no_go_pose_body(
        &self,
        body: &ScanBody,
        center: [f64; 3],
        yaw: f64,
        margin: f64,
        horizontal_margin: f64,
    ) -> bool {
        if self.no_go_boxes.is_empty() {
            return false;
        }
        let pos = self.to_grid_point(center);
        let pose = LtNavPose {
            position: LtNavVec3 {
                x: pos[0],
                y: pos[1],
                z: pos[2],
            },
            yaw: yaw + self.grid_from_planning_yaw,
        };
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
            for part in &body.parts {
                if body::intersects_part(part, &pose, &box_aabb, margin, horizontal_margin) {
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
        if let Some(body) = self.body.as_ref() {
            return self.no_go_pose_body(
                body,
                center,
                yaw,
                body.margin_m + padding,
                body.horizontal_margin_m,
            );
        }
        let pos = self.to_grid_point(center);
        let grid_yaw = yaw + self.grid_from_planning_yaw;
        let cy = grid_yaw.cos();
        let sy = grid_yaw.sin();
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

    pub fn no_go_sweep(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> bool {
        self.no_go_sweep_impl(start, start_yaw, end, end_yaw, false)
    }

    fn no_go_sweep_impl(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        skip_start_pose: bool,
    ) -> bool {
        if self.no_go_boxes.is_empty() {
            return false;
        }
        if (!skip_start_pose && self.no_go_pose(start, start_yaw, 0.0))
            || self.no_go_pose(end, end_yaw, 0.0)
        {
            return true;
        }
        let angle = normalize_angle(end_yaw - start_yaw);
        let dx = end[0] - start[0];
        let dy = end[1] - start[1];
        let dz = end[2] - start[2];
        let travel = if let Some(body) = self.body.as_ref() {
            body::sweep_bound(
                body.sweep_radius,
                &LtNavPose {
                    position: LtNavVec3 {
                        x: start[0],
                        y: start[1],
                        z: start[2],
                    },
                    yaw: start_yaw,
                },
                &LtNavPose {
                    position: LtNavVec3 {
                        x: end[0],
                        y: end[1],
                        z: end[2],
                    },
                    yaw: end_yaw,
                },
            )
        } else {
            (dx * dx + dy * dy + dz * dz).sqrt() + self.cylinder_offset * angle.abs()
        };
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
    pub fn cylinder_occupancy(&self, bits: ScanBitmaps<'_>, center: [f64; 3], mut yaw: f64) -> i32 {
        if !self.valid {
            return -1;
        }
        if let Some(&last_yaw) = self.body_headings.last() {
            yaw = last_yaw;
        }
        let (s, c) = yaw.sin_cos();
        self.cylinder_occupancy_pitched(bits, center, yaw, c, s, 0.0)
    }

    #[inline]
    pub(crate) fn cylinder_occupancy_pitched(
        &self,
        bits: ScanBitmaps<'_>,
        center: [f64; 3],
        mut yaw: f64,
        mut c: f64,
        mut s: f64,
        z_half_delta: f64,
    ) -> i32 {
        if !self.valid {
            return -1;
        }
        if let Some(&last_yaw) = self.body_headings.last() {
            yaw = last_yaw;
            let (ls, lc) = yaw.sin_cos();
            s = ls;
            c = lc;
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
}
