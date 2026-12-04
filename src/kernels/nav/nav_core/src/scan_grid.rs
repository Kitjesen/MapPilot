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
    self, LtNavAabb, LtNavBodyPart, LtNavPose, LtNavTerrainSurface, LtNavVec3, NavTerrain,
};


mod trajectory;
#[cfg(test)]
mod tests;
const BODY_SWEEP_SPACING_M: f64 = 0.01;
const BOUNDARY_EPSILON: f64 = 1e-4;
const CONTACT_EPSILON: f64 = 1e-12;
const INLINE_BODY_PARTS: usize = 16;

pub const LT_SCAN_TRAJ_HIT_INVALID: i32 = -1;
pub const LT_SCAN_TRAJ_HIT_CLEAR: i32 = 0;
pub const LT_SCAN_TRAJ_HIT_STATIC: i32 = 1;
pub const LT_SCAN_TRAJ_HIT_DYNAMIC: i32 = 2;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtScanBsplineCheckResult {
    pub hit_kind: i32,
    pub hit_time_s: f64,
    pub hit_static_checked: u8,
}

#[derive(Clone, Copy)]
pub struct ScanBspline3d<'a> {
    pub controls: &'a [f64],
    pub cols: usize,
    pub degree: usize,
    pub last_knot: usize,
    pub knots: &'a [f64],
    pub uniform_knots: bool,
    pub uniform_step: f64,
}

impl<'a> ScanBspline3d<'a> {
    #[inline]
    pub fn eval_t(&self, time: f64) -> [f64; 3] {
        crate::bspline::evaluate_de_boor_3d(
            self.controls,
            self.cols,
            self.degree,
            self.last_knot,
            self.knots,
            self.uniform_knots,
            self.uniform_step,
            time + self.knots[self.degree],
        )
    }
}

// Keep small body-part surface caches inline on the stack to avoid per-tick heap allocations.
#[allow(clippy::large_enum_variant)]
enum PartSurfaceCache {
    Inline {
        buf: [Option<LtNavTerrainSurface>; INLINE_BODY_PARTS],
        len: usize,
    },
    Heap(Vec<Option<LtNavTerrainSurface>>),
}

impl PartSurfaceCache {
    #[inline]
    fn new(len: usize) -> Self {
        if len <= INLINE_BODY_PARTS {
            Self::Inline {
                buf: [None; INLINE_BODY_PARTS],
                len,
            }
        } else {
            Self::Heap(vec![None; len])
        }
    }

    #[inline]
    fn as_mut_slice(&mut self) -> &mut [Option<LtNavTerrainSurface>] {
        match self {
            Self::Inline { buf, len } => &mut buf[..*len],
            Self::Heap(vec) => vec.as_mut_slice(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtScanNoGoBox {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtScanPrediction {
    pub start_x: f64,
    pub start_y: f64,
    pub end_x: f64,
    pub end_y: f64,
    pub radius: f64,
    pub min_z: f64,
    pub max_z: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtScanClearanceSample {
    pub distance_m: f64,
    pub normal_x: f64,
    pub normal_y: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtScanClearanceDeparture {
    pub origin: [f64; 3],
    pub current_yaw: f64,
    pub min_clearance_m: f64,
    pub max_distance_m: f64,
    pub preview_yaw: f64,
    pub has_preview_yaw: u8,
    pub can_start: u8,
    pub started: u8,
    pub active: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtScanGridConfig {
    pub valid: u8,
    pub check_obstacle: u8,
    pub collision_valid: u8,
    pub allow_boundary_departure: u8,
    pub configured_resolution: f64,
    pub cylinder_offset: f64,
    pub cylinder_radius: f64,
    pub clearance_below: f64,
    pub clearance_above: f64,
    pub heading_align_threshold_rad: f64,
    pub max_departure_yaw_rate_rad_s: f64,
    pub heading_sweep_padding: f64,
    pub robot_yaw: f64,
    pub robot_pos: [f64; 3],
    pub prediction_age_s: f64,
    pub prediction_horizon_s: f64,
    pub size_x: i32,
    pub size_y: i32,
    pub size_z: i32,
    pub resolution: f64,
    pub aabb_min: [f64; 3],
    pub aabb_max: [f64; 3],
    pub grid_from_planning_translation: [f64; 3],
    pub grid_from_planning_yaw: f64,
    pub grid_from_planning_cos: f64,
    pub grid_from_planning_sin: f64,
    pub inflated_bits: *const u8,
    pub inflated_bytes: usize,
    pub measured_bits: *const u8,
    pub measured_bytes: usize,
    pub body_headings: *const f64,
    pub body_headings_count: usize,
    pub no_go_boxes: *const LtScanNoGoBox,
    pub no_go_count: usize,
    pub predictions: *const LtScanPrediction,
    pub prediction_count: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtScanBodyConfig {
    pub parts: *const LtNavBodyPart,
    pub part_count: usize,
    pub margin_m: f64,
    pub horizontal_margin_m: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ScanBitmaps<'a> {
    pub inflated: &'a [u8],
    pub measured: &'a [u8],
}

#[derive(Clone, Copy)]
pub(crate) struct FlatOccPlane<'a> {
    inflated: &'a [u8],
    z_plane_off: usize,
    sx: usize,
    sy: usize,
    origin_x: f32,
    origin_y: f32,
    inv_res: f32,
    min_gx: f32,
    max_gx: f32,
    min_gy: f32,
    max_gy: f32,
}

impl<'a> FlatOccPlane<'a> {
    #[inline(always)]
    pub(crate) fn twin_cylinder_local(&self, rx: f32, ry: f32, ox: f32, oy: f32) -> i32 {
        let fx = self.origin_x + (rx + ox) * self.inv_res;
        let fy = self.origin_y + (ry + oy) * self.inv_res;
        if !(fx >= self.min_gx && fx <= self.max_gx && fy >= self.min_gy && fy <= self.max_gy) {
            return -1;
        }
        let ix = fx as usize;
        let iy = fy as usize;
        if ix >= self.sx || iy >= self.sy {
            return -1;
        }
        let lin = self.z_plane_off + iy * self.sx + ix;
        if (self.inflated[lin >> 3] & (1u8 << (lin & 7))) != 0 {
            return 1;
        }

        let bx = self.origin_x + (rx - ox) * self.inv_res;
        let by = self.origin_y + (ry - oy) * self.inv_res;
        if !(bx >= self.min_gx && bx <= self.max_gx && by >= self.min_gy && by <= self.max_gy) {
            return -1;
        }
        let rix = bx as usize;
        let riy = by as usize;
        if rix >= self.sx || riy >= self.sy {
            return -1;
        }
        let rlin = self.z_plane_off + riy * self.sx + rix;
        if (self.inflated[rlin >> 3] & (1u8 << (rlin & 7))) != 0 {
            1
        } else {
            0
        }
    }
}

#[derive(Clone, Copy)]
pub struct ScanGridView<'a> {
    pub grid: &'a ScanGrid,
    pub bits: ScanBitmaps<'a>,
}

impl<'a> ScanGridView<'a> {
    #[inline]
    pub fn cylinder_occupancy(&self, center: [f64; 3], yaw: f64) -> i32 {
        self.grid.cylinder_occupancy(self.bits, center, yaw)
    }

    #[inline]
    pub(crate) fn cylinder_occupancy_pitched(
        &self,
        center: [f64; 3],
        yaw: f64,
        cos_yaw: f64,
        sin_yaw: f64,
        z_half_delta: f64,
    ) -> i32 {
        self.grid.cylinder_occupancy_pitched(
            self.bits,
            center,
            yaw,
            cos_yaw,
            sin_yaw,
            z_half_delta,
        )
    }

    #[inline]
    pub(crate) fn flat_occ_plane(&self, start_pos: [f64; 3]) -> Option<FlatOccPlane<'a>> {
        let z_plane_off = self.grid.flat_occ_z_plane(self.bits, start_pos[2])?;
        let inv = self.grid.inv_resolution;
        Some(FlatOccPlane {
            inflated: self.bits.inflated,
            z_plane_off,
            sx: self.grid.size_x as usize,
            sy: self.grid.size_y as usize,
            origin_x: ((start_pos[0] - self.grid.axis_origin[0]) * inv) as f32,
            origin_y: ((start_pos[1] - self.grid.axis_origin[1]) * inv) as f32,
            inv_res: inv as f32,
            min_gx: ((self.grid.aabb_min_eps[0] - self.grid.axis_origin[0]) * inv) as f32,
            max_gx: ((self.grid.aabb_max_eps[0] - self.grid.axis_origin[0]) * inv) as f32,
            min_gy: ((self.grid.aabb_min_eps[1] - self.grid.axis_origin[1]) * inv) as f32,
            max_gy: ((self.grid.aabb_max_eps[1] - self.grid.axis_origin[1]) * inv) as f32,
        })
    }

    #[inline]
    pub(crate) fn flat_occ_z_plane(&self, z_planning: f64) -> Option<usize> {
        self.grid.flat_occ_z_plane(self.bits, z_planning)
    }

    #[inline(always)]
    pub(crate) fn cylinder_occupancy_flat(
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
    pub fn measured_clearance_hits(
        &self,
        center: [f64; 3],
        yaw: f64,
        clearance_m: f64,
        hits: &mut [LtScanClearanceSample; 4],
    ) -> i32 {
        self.grid
            .measured_clearance_hits(self.bits, center, yaw, clearance_m, hits)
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
    #[allow(clippy::too_many_arguments)]
    pub fn upstream_trajectory_occupancy(
        &self,
        start: [f64; 3],
        velocity: [f64; 3],
        end: [f64; 3],
        end_velocity: [f64; 3],
        start_time: f64,
        end_time: f64,
        previous_heading: Option<&mut Option<f64>>,
        departure: Option<&mut LtScanClearanceDeparture>,
    ) -> i32 {
        self.grid.upstream_trajectory_occupancy(
            self.bits,
            start,
            velocity,
            end,
            end_velocity,
            start_time,
            end_time,
            previous_heading,
            departure,
        )
    }

    #[inline]
    pub fn effective_resolution(&self) -> f64 {
        self.grid.effective_resolution()
    }

    #[inline]
    pub fn has_fixed_body_heading(&self) -> bool {
        self.grid.has_fixed_body_heading()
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
    #[allow(clippy::too_many_arguments)]
    pub fn timed_prediction_intersects(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        start_ahead_s: f64,
        end_ahead_s: f64,
        use_body_heading: bool,
    ) -> bool {
        self.grid.timed_prediction_intersects(
            start,
            start_yaw,
            end,
            end_yaw,
            start_ahead_s,
            end_ahead_s,
            use_body_heading,
        )
    }

    #[inline]
    pub fn measured_cylinder_clearance(&self, center: [f64; 3], yaw: f64) -> f64 {
        self.grid.measured_cylinder_clearance(self.bits, center, yaw)
    }

    #[inline]
    pub fn begin_clearance_departure(
        &self,
        position: [f64; 3],
        yaw: f64,
        start_ahead_s: f64,
        check_predictions: bool,
        preview_yaw: Option<f64>,
    ) -> Option<LtScanClearanceDeparture> {
        self.grid.begin_clearance_departure(
            self.bits,
            position,
            yaw,
            start_ahead_s,
            check_predictions,
            preview_yaw,
        )
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn clearance_departure_step(
        &self,
        departure: &mut LtScanClearanceDeparture,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        start_ahead_s: f64,
        end_ahead_s: f64,
        check_predictions: bool,
    ) -> bool {
        self.grid.clearance_departure_step(
            self.bits,
            departure,
            start,
            start_yaw,
            end,
            end_yaw,
            start_ahead_s,
            end_ahead_s,
            check_predictions,
        )
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn apply_clearance_departure(
        &self,
        state: i32,
        departure: &mut LtScanClearanceDeparture,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        start_ahead_s: f64,
        end_ahead_s: f64,
        check_predictions: bool,
    ) -> i32 {
        self.grid.apply_clearance_departure(
            self.bits,
            state,
            departure,
            start,
            start_yaw,
            end,
            end_yaw,
            start_ahead_s,
            end_ahead_s,
            check_predictions,
        )
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn trajectory_occupancy(
        &self,
        start: [f64; 3],
        velocity: [f64; 3],
        end: [f64; 3],
        end_velocity: [f64; 3],
        start_ahead_s: f64,
        end_ahead_s: f64,
        check_predictions: bool,
        previous_heading: Option<&mut Option<f64>>,
        departure: Option<&mut LtScanClearanceDeparture>,
    ) -> i32 {
        self.grid.trajectory_occupancy(
            self.bits,
            start,
            velocity,
            end,
            end_velocity,
            start_ahead_s,
            end_ahead_s,
            check_predictions,
            previous_heading,
            departure,
        )
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn trajectory_prediction_intersects(
        &self,
        start: [f64; 3],
        velocity: [f64; 3],
        end: [f64; 3],
        end_velocity: [f64; 3],
        start_ahead_s: f64,
        end_ahead_s: f64,
        previous_heading: Option<&mut Option<f64>>,
    ) -> bool {
        self.grid.trajectory_prediction_intersects(
            start,
            velocity,
            end,
            end_velocity,
            start_ahead_s,
            end_ahead_s,
            previous_heading,
        )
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
    pub fn check_bspline_trajectory(
        &self,
        pos_traj: ScanBspline3d<'_>,
        vel_traj: ScanBspline3d<'_>,
        start_time: f64,
        end_time: f64,
        dt: f64,
        two_thirds_time: f64,
        check_two_thirds_stop: bool,
        check_predictions: bool,
        dynamic_emergency_horizon_s: f64,
        departure: Option<&mut LtScanClearanceDeparture>,
    ) -> LtScanBsplineCheckResult {
        self.grid.check_bspline_trajectory(
            self.bits,
            pos_traj,
            vel_traj,
            start_time,
            end_time,
            dt,
            two_thirds_time,
            check_two_thirds_stop,
            check_predictions,
            dynamic_emergency_horizon_s,
            departure,
        )
    }

    #[inline]
    pub fn bspline_prediction_intersects(
        &self,
        pos_traj: ScanBspline3d<'_>,
        vel_traj: ScanBspline3d<'_>,
        start_time: f64,
        end_time: f64,
        dt: f64,
    ) -> bool {
        self.grid
            .bspline_prediction_intersects(pos_traj, vel_traj, start_time, end_time, dt)
    }

    /// 3D turn clearance check; subdivides twin-cylinder sweeps into `<= 0.25 rad`
    /// sub-steps so large turns trace the swept circular arc.
    pub fn turn_clear(&self, pos: [f64; 3], yaw: f64, target_yaw: f64) -> bool {
        if !self.grid.valid()
            || !pos[0].is_finite()
            || !pos[1].is_finite()
            || !pos[2].is_finite()
            || !yaw.is_finite()
            || !target_yaw.is_finite()
        {
            return false;
        }
        if self.has_fixed_body_heading() || self.grid.has_body() {
            return self.segment_inflated_occupancy(pos, yaw, pos, target_yaw) == 0;
        }
        let delta = normalize_angle(target_yaw - yaw);
        const MAX_SUBSTEP_RAD: f64 = 0.25;
        let steps = ((delta.abs() / MAX_SUBSTEP_RAD).ceil() as i32).max(1);
        let mut prev_yaw = yaw;
        for i in 1..=steps {
            let next_yaw = if i == steps {
                target_yaw
            } else {
                yaw + delta * (i as f64) / (steps as f64)
            };
            if self.segment_inflated_occupancy(pos, prev_yaw, pos, next_yaw) != 0 {
                return false;
            }
            prev_yaw = next_yaw;
        }
        true
    }

    /// Checks whether the current pose is clear in both snapshot inflated occupancy
    /// and twin-cylinder inflated occupancy.
    #[inline]
    pub fn pose_clear(&self, pos: [f64; 3], yaw: f64) -> bool {
        self.grid.valid()
            && pos[0].is_finite()
            && pos[1].is_finite()
            && pos[2].is_finite()
            && yaw.is_finite()
            && self.inflated_occupancy(pos, yaw) == 0
            && self.cylinder_occupancy(pos, yaw) == 0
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

    /// 3D escape-translation clearance enforcing dynamic prediction veto,
    /// inflated destination clearance (including cliff/pit negative obstacles),
    /// intermediate samples when starting clear, or `boundary_departure_free`.
    pub fn escape_clear(&self, pos: [f64; 3], yaw: f64, target_pos: [f64; 3]) -> bool {
        if !self.grid.valid()
            || !pos[0].is_finite()
            || !pos[1].is_finite()
            || !pos[2].is_finite()
            || !yaw.is_finite()
            || !target_pos[0].is_finite()
            || !target_pos[1].is_finite()
            || !target_pos[2].is_finite()
        {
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

    /// Clusters the first occupied span along a sparse 3D reference route starting
    /// from the waypoint nearest `robot_pos`.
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
        let pt = |idx: usize| -> [f64; 3] {
            [route_xyz[idx * 3], route_xyz[idx * 3 + 1], route_xyz[idx * 3 + 2]]
        };
        let mut start = 0usize;
        let mut nearest = f64::INFINITY;
        for i in 0..count {
            let p = pt(i);
            let dx = p[0] - robot_pos[0];
            let dy = p[1] - robot_pos[1];
            let dz = p[2] - robot_pos[2];
            let d = (dx * dx + dy * dy + dz * dz).sqrt();
            if d < nearest {
                nearest = d;
                start = i;
            }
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

        let mut prev = pt(start);
        for i in (start + 1)..count {
            let a = pt(i - 1);
            let b = pt(i);
            let dx = b[0] - a[0];
            let dy = b[1] - a[1];
            let dz = b[2] - a[2];
            let len = (dx * dx + dy * dy + dz * dz).sqrt();
            if len <= 1e-9 {
                continue;
            }
            let yaw = dy.atan2(dx);
            let samples = ((len / step).ceil() as i32).max(1);
            for k in 1..=samples {
                let t = (k as f64) / (samples as f64);
                let next = [a[0] + t * dx, a[1] + t * dy, a[2] + t * dz];
                let state = self.segment_inflated_occupancy(prev, yaw, next, yaw);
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
            }
        }
        first_blocked.map(|first| make_span(first, last_blocked))
    }
}

#[derive(Clone, Debug)]
pub struct ScanBody {
    pub parts: Vec<LtNavBodyPart>,
    pub margin_m: f64,
    pub horizontal_margin_m: f64,
    pub sweep_radius: f64,
    pub source_sweep_radius: f64,
}

impl ScanBody {
    pub fn new(parts: Vec<LtNavBodyPart>, margin_m: f64, horizontal_margin_m: f64) -> Option<Self> {
        if parts.is_empty() || !margin_m.is_finite() || !horizontal_margin_m.is_finite() {
            return None;
        }
        let sweep_radius = body::sweep_radius(&parts, margin_m, horizontal_margin_m);
        let source_sweep_radius = body::sweep_radius(&parts, 0.0, 0.0);
        Some(Self {
            parts,
            margin_m,
            horizontal_margin_m,
            sweep_radius,
            source_sweep_radius,
        })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct GridAxis {
    pub resolution: f64,
    pub base: i64,
    pub phase: f64,
}

impl GridAxis {
    #[inline]
    pub fn new(minimum: f64, cell_size: f64) -> Self {
        let origin = minimum / cell_size;
        let base = origin.round() as i64;
        let mut phase = origin - (base as f64);
        let rounding = 4.0 * f64::EPSILON * (1.0_f64).max(origin.abs());
        if phase.abs() <= rounding {
            phase = 0.0;
        }
        Self {
            resolution: cell_size,
            base,
            phase,
        }
    }

    #[inline(always)]
    pub fn coordinate(&self, value: f64) -> f64 {
        value / self.resolution - self.phase
    }

    #[inline(always)]
    pub fn index(&self, value: f64) -> i64 {
        (self.coordinate(value).floor() as i64) - self.base
    }
}

#[inline]
pub fn normalize_angle(mut a: f64) -> f64 {
    a = (a + std::f64::consts::PI) % (2.0 * std::f64::consts::PI);
    if a < 0.0 {
        a += 2.0 * std::f64::consts::PI;
    }
    a - std::f64::consts::PI
}

#[inline(always)]
fn distance_2d(a: [f64; 3], b: [f64; 3]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

#[inline(always)]
fn finite_vec3(p: [f64; 3]) -> bool {
    p[0].is_finite() && p[1].is_finite() && p[2].is_finite()
}

#[inline]
fn point_segment_squared(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let length = dx * dx + dy * dy;
    let t = if length > 1e-12 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let ex = p[0] - a[0] - t * dx;
    let ey = p[1] - a[1] - t * dy;
    ex * ex + ey * ey
}

#[inline]
fn segment_squared(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> f64 {
    let ax = b[0] - a[0];
    let ay = b[1] - a[1];
    let bx = d[0] - c[0];
    let by = d[1] - c[1];
    let cross = ax * by - ay * bx;
    if cross.abs() > 1e-12 {
        let t = ((c[0] - a[0]) * by - (c[1] - a[1]) * bx) / cross;
        let u = ((c[0] - a[0]) * ay - (c[1] - a[1]) * ax) / cross;
        if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
            return 0.0;
        }
    }
    point_segment_squared(a, c, d)
        .min(point_segment_squared(b, c, d))
        .min(point_segment_squared(c, a, b))
        .min(point_segment_squared(d, a, b))
}

#[inline(always)]
fn load_le_u64(src: &[u8], offset: usize) -> u64 {
    let mut bytes = [0u8; 8];
    bytes.copy_from_slice(&src[offset..offset + 8]);
    u64::from_le_bytes(bytes)
}

#[inline(always)]
fn read_word_at_signed_bit(words: &[u64], bit_count: usize, bit_pos: i64) -> u64 {
    let word_count = words.len();
    if bit_pos >= (bit_count as i64) || bit_pos + 64 <= 0 {
        return 0;
    }
    if bit_pos >= 0 {
        let u_pos = bit_pos as usize;
        let word_idx = u_pos >> 6;
        let shift = (u_pos & 63) as u32;
        let lo = if word_idx < word_count {
            words[word_idx]
        } else {
            0
        };
        if shift == 0 {
            return lo;
        }
        let hi = if word_idx + 1 < word_count {
            words[word_idx + 1]
        } else {
            0
        };
        (lo >> shift) | (hi << (64 - shift))
    } else {
        words[0] << ((-bit_pos) as u32)
    }
}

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

    #[allow(clippy::too_many_arguments)]
    fn body_prediction_intersects(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        start_ahead_s: f64,
        end_ahead_s: f64,
        use_body_heading: bool,
        future_sweep: bool,
    ) -> bool {
        let Some(body) = self.body.as_ref() else {
            return false;
        };
        if self.predictions.is_empty() {
            return false;
        }
        if use_body_heading && !self.body_headings.is_empty() {
            let target_yaw = *self.body_headings.last().unwrap();
            if start_ahead_s <= 1e-9
                && self.at_robot_position(start)
                && self.body_prediction_intersects(
                    start,
                    self.robot_yaw,
                    start,
                    target_yaw,
                    0.0,
                    0.0,
                    false,
                    future_sweep,
                )
            {
                return true;
            }
            return self.body_prediction_intersects(
                start,
                target_yaw,
                end,
                target_yaw,
                start_ahead_s,
                end_ahead_s,
                false,
                future_sweep,
            );
        }

        let yaw_delta = body::shortest_yaw_delta(start_yaw, end_yaw);
        let pose_at = |fraction: f64| -> LtNavPose {
            LtNavPose {
                position: LtNavVec3 {
                    x: start[0] + fraction * (end[0] - start[0]),
                    y: start[1] + fraction * (end[1] - start[1]),
                    z: start[2] + fraction * (end[2] - start[2]),
                },
                yaw: start_yaw + fraction * yaw_delta,
            }
        };
        let spacing = BODY_SWEEP_SPACING_M.min(0.25 * self.effective_resolution());

        for pred in &self.predictions {
            let center_at = |ahead: f64| -> LtNavVec3 {
                let fraction =
                    ((self.prediction_age_s + ahead) / self.prediction_horizon_s).clamp(0.0, 1.0);
                LtNavVec3 {
                    x: pred.start_x + fraction * (pred.end_x - pred.start_x),
                    y: pred.start_y + fraction * (pred.end_y - pred.start_y),
                    z: 0.0,
                }
            };
            let intersects = |mut from: LtNavPose,
                              mut to: LtNavPose,
                              first: LtNavVec3,
                              last: LtNavVec3,
                              obstacle: LtNavAabb|
             -> bool {
                from.position.x -= first.x;
                from.position.y -= first.y;
                to.position.x -= last.x;
                to.position.y -= last.y;
                let distance = body::sweep_bound(body.sweep_radius, &from, &to);
                let samples = 1.max((distance / spacing).ceil() as i32);
                let padding = distance / (2.0 * (samples as f64));
                let turn = body::shortest_yaw_delta(from.yaw, to.yaw);
                for sample in 0..samples {
                    let fraction = ((sample as f64) + 0.5) / (samples as f64);
                    let pose = LtNavPose {
                        position: LtNavVec3 {
                            x: from.position.x + fraction * (to.position.x - from.position.x),
                            y: from.position.y + fraction * (to.position.y - from.position.y),
                            z: from.position.z + fraction * (to.position.z - from.position.z),
                        },
                        yaw: from.yaw + fraction * turn,
                    };
                    for part in &body.parts {
                        if body::intersects_part(
                            part,
                            &pose,
                            &obstacle,
                            body.margin_m + padding,
                            body.horizontal_margin_m,
                        ) {
                            return true;
                        }
                    }
                }
                false
            };

            let mut obstacle = LtNavAabb {
                center: LtNavVec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.5 * (pred.min_z + pred.max_z),
                },
                half_size: LtNavVec3 {
                    x: pred.radius,
                    y: pred.radius,
                    z: 0.5 * (pred.max_z - pred.min_z),
                },
            };

            if future_sweep {
                let current = center_at(0.0);
                let center = LtNavVec3 {
                    x: 0.5 * (current.x + pred.end_x),
                    y: 0.5 * (current.y + pred.end_y),
                    z: 0.0,
                };
                obstacle.half_size.x += 0.5 * (pred.end_x - current.x).abs();
                obstacle.half_size.y += 0.5 * (pred.end_y - current.y).abs();
                if intersects(pose_at(0.0), pose_at(1.0), center, center, obstacle) {
                    return true;
                }
            } else if end_ahead_s == start_ahead_s {
                let center = center_at(start_ahead_s);
                if intersects(pose_at(0.0), pose_at(1.0), center, center, obstacle) {
                    return true;
                }
            } else {
                let split = (self.prediction_horizon_s - self.prediction_age_s)
                    .clamp(start_ahead_s, end_ahead_s);
                let times = [start_ahead_s, split, end_ahead_s];
                for piece in 0..2 {
                    if times[piece + 1] <= times[piece] {
                        continue;
                    }
                    let first = (times[piece] - start_ahead_s) / (end_ahead_s - start_ahead_s);
                    let last = (times[piece + 1] - start_ahead_s) / (end_ahead_s - start_ahead_s);
                    if intersects(
                        pose_at(first),
                        pose_at(last),
                        center_at(times[piece]),
                        center_at(times[piece + 1]),
                        obstacle,
                    ) {
                        return true;
                    }
                }
            }
        }
        false
    }

    pub fn prediction_intersects(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> bool {
        if self.predictions.is_empty() {
            return false;
        }
        if self.body.is_some() {
            return self
                .body_prediction_intersects(start, start_yaw, end, end_yaw, 0.0, 0.0, true, true);
        }
        let intersects = |from_pt: [f64; 3],
                          from_yaw: f64,
                          to_pt: [f64; 3],
                          to_yaw: f64,
                          padding: f64|
         -> bool {
            let age_fraction = (self.prediction_age_s / self.prediction_horizon_s).clamp(0.0, 1.0);
            for pred in &self.predictions {
                let radius = pred.radius + padding;
                if from_pt[2].max(to_pt[2]) < pred.min_z || from_pt[2].min(to_pt[2]) > pred.max_z {
                    continue;
                }
                let current = [
                    pred.start_x + age_fraction * (pred.end_x - pred.start_x),
                    pred.start_y + age_fraction * (pred.end_y - pred.start_y),
                ];
                let pred_end = [pred.end_x, pred.end_y];
                for sign in [-1.0_f64, 1.0_f64] {
                    let from = [
                        from_pt[0] + sign * self.cylinder_offset * from_yaw.cos(),
                        from_pt[1] + sign * self.cylinder_offset * from_yaw.sin(),
                    ];
                    let to = [
                        to_pt[0] + sign * self.cylinder_offset * to_yaw.cos(),
                        to_pt[1] + sign * self.cylinder_offset * to_yaw.sin(),
                    ];
                    if segment_squared(from, to, current, pred_end) <= radius * radius {
                        return true;
                    }
                }
            }
            false
        };

        if self.body_headings.is_empty() {
            return intersects(start, start_yaw, end, end_yaw, 0.0);
        }
        if self.at_robot_position(start) {
            for &yaw in &self.body_headings {
                if intersects(start, yaw, start, yaw, self.heading_sweep_padding) {
                    return true;
                }
            }
        }
        let target_yaw = *self.body_headings.last().unwrap();
        intersects(start, target_yaw, end, target_yaw, 0.0)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn timed_prediction_intersects(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        start_ahead_s: f64,
        end_ahead_s: f64,
        use_body_heading: bool,
    ) -> bool {
        if self.predictions.is_empty() {
            return false;
        }
        if self.body.is_some() {
            return self.body_prediction_intersects(
                start,
                start_yaw,
                end,
                end_yaw,
                start_ahead_s,
                end_ahead_s,
                use_body_heading,
                false,
            );
        }
        if use_body_heading && !self.body_headings.is_empty() {
            if start_ahead_s <= 1e-9 && self.at_robot_position(start) {
                let fraction = (self.prediction_age_s / self.prediction_horizon_s).clamp(0.0, 1.0);
                for &yaw in &self.body_headings {
                    let cy = yaw.cos();
                    let sy = yaw.sin();
                    for pred in &self.predictions {
                        if start[2] < pred.min_z || start[2] > pred.max_z {
                            continue;
                        }
                        let center = [
                            pred.start_x + fraction * (pred.end_x - pred.start_x),
                            pred.start_y + fraction * (pred.end_y - pred.start_y),
                        ];
                        let radius = pred.radius + self.heading_sweep_padding;
                        for sign in [-1.0_f64, 1.0_f64] {
                            let pt = [
                                start[0] + sign * self.cylinder_offset * cy,
                                start[1] + sign * self.cylinder_offset * sy,
                            ];
                            if point_segment_squared(center, pt, pt) <= radius * radius {
                                return true;
                            }
                        }
                    }
                }
            }
            let target_yaw = *self.body_headings.last().unwrap();
            return self.timed_prediction_intersects(
                start,
                target_yaw,
                end,
                target_yaw,
                start_ahead_s,
                end_ahead_s,
                false,
            );
        }

        let from_yaw = start_yaw;
        let to_yaw = end_yaw;
        let c_from = from_yaw.cos();
        let s_from = from_yaw.sin();
        let c_to = to_yaw.cos();
        let s_to = to_yaw.sin();
        let split = (self.prediction_horizon_s - self.prediction_age_s)
            .clamp(start_ahead_s, end_ahead_s);
        let times = [start_ahead_s, split, end_ahead_s];

        for pred in &self.predictions {
            let radius = pred.radius;
            let r_sq = radius * radius;
            if start[2].max(end[2]) < pred.min_z || start[2].min(end[2]) > pred.max_z {
                continue;
            }
            let center_at = |ahead: f64| -> [f64; 2] {
                let f =
                    ((self.prediction_age_s + ahead) / self.prediction_horizon_s).clamp(0.0, 1.0);
                [
                    pred.start_x + f * (pred.end_x - pred.start_x),
                    pred.start_y + f * (pred.end_y - pred.start_y),
                ]
            };
            for sign in [-1.0_f64, 1.0_f64] {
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

    #[allow(clippy::too_many_arguments)]
    fn body_pose_occupancy_impl(
        &self,
        bits: ScanBitmaps<'_>,
        body: &ScanBody,
        center: [f64; 3],
        yaw: f64,
        base_margin: f64,
        horizontal_margin: f64,
        extra_margin: f64,
        excluded_cells: &[usize],
        mut occupied_cells: Option<&mut Vec<usize>>,
        mut part_surface_cache: Option<&mut [Option<LtNavTerrainSurface>]>,
    ) -> i32 {
        if !self.valid || !finite_vec3(center) || !yaw.is_finite() {
            return -1;
        }
        let margin = base_margin + extra_margin;
        if self.no_go_pose_body(body, center, yaw, margin, horizontal_margin) {
            return 1;
        }
        let grid_pt = self.to_grid_point(center);
        let pose = LtNavPose {
            position: LtNavVec3 {
                x: grid_pt[0],
                y: grid_pt[1],
                z: grid_pt[2],
            },
            yaw: yaw + self.grid_from_planning_yaw,
        };
        let resolution = self.resolution;
        let half_res = 0.5 * resolution;
        let ground_height = body::nominal_ground_height(&body.parts, &pose);
        let terrain = self.terrain.as_deref();
        let has_excluded = !excluded_cells.is_empty();
        let sx = self.size_x;
        let sy = self.size_y;
        let sz = self.size_z;
        let sx_u = sx as usize;
        let sy_u = sy as usize;
        let meas = bits.measured;

        for (part_idx, part) in body.parts.iter().enumerate() {
            let geometry = body::prepare_part(part, &pose, margin, horizontal_margin);
            let bounds = geometry.bounds;
            let min_x = bounds.center.x - bounds.half_size.x;
            let min_y = bounds.center.y - bounds.half_size.y;
            let min_z = bounds.center.z - bounds.half_size.z;
            let max_x = bounds.center.x + bounds.half_size.x;
            let max_y = bounds.center.y + bounds.half_size.y;
            let max_z = bounds.center.z + bounds.half_size.z;
            if min_x <= self.aabb_min[0]
                || min_y <= self.aabb_min[1]
                || min_z <= self.aabb_min[2]
                || max_x >= self.aabb_max[0]
                || max_y >= self.aabb_max[1]
                || max_z >= self.aabb_max[2]
            {
                return -1;
            }
            let x0 = ((min_x - CONTACT_EPSILON - self.aabb_min[0]) / resolution).floor() as i32;
            let y0 = ((min_y - CONTACT_EPSILON - self.aabb_min[1]) / resolution).floor() as i32;
            let z0 = ((min_z - CONTACT_EPSILON - self.aabb_min[2]) / resolution).floor() as i32;
            let x1 = ((max_x + CONTACT_EPSILON - self.aabb_min[0]) / resolution).floor() as i32;
            let y1 = ((max_y + CONTACT_EPSILON - self.aabb_min[1]) / resolution).floor() as i32;
            let z1 = ((max_z + CONTACT_EPSILON - self.aabb_min[2]) / resolution).floor() as i32;

            let mut fitted_surface = false;
            let mut surface: Option<LtNavTerrainSurface> = None;
            let mut cached_surface: Option<LtNavTerrainSurface> = None;
            if let (Some(_), Some(cache)) = (terrain, part_surface_cache.as_deref()) {
                if let Some(Some(cs)) = cache.get(part_idx) {
                    let prim = &geometry.primitive_bounds;
                    let patch = &cs.observed_bounds;
                    let expected = if part.support_contact != 0 {
                        prim.center.z - prim.half_size.z
                    } else {
                        ground_height
                    };
                    if (prim.center.x - patch.center.x).abs() <= patch.half_size.x
                        && (prim.center.y - patch.center.y).abs() <= patch.half_size.y
                        && (body::terrain_surface_height_at(cs, prim.center.x, prim.center.y)
                            - expected)
                            .abs()
                            <= resolution + 0.03
                    {
                        cached_surface = Some(*cs);
                    }
                }
            }

            for z in z0..=z1 {
                if z < 0 || z >= sz {
                    return -1;
                }
                let cz = self.aabb_min[2] + ((z as f64) + 0.5) * resolution;
                let z_plane = (z as usize) * sy_u;
                for y in y0..=y1 {
                    if y < 0 || y >= sy {
                        return -1;
                    }
                    let cy = self.aabb_min[1] + ((y as f64) + 0.5) * resolution;
                    let row_base = (z_plane + (y as usize)) * sx_u;
                    for x in x0..=x1 {
                        if x < 0 || x >= sx {
                            return -1;
                        }
                        let linear = row_base + (x as usize);
                        if !Self::measured_linear(meas, linear) {
                            continue;
                        }
                        if has_excluded && excluded_cells.binary_search(&linear).is_ok() {
                            continue;
                        }
                        let cell = LtNavAabb {
                            center: LtNavVec3 {
                                x: self.aabb_min[0] + ((x as f64) + 0.5) * resolution,
                                y: cy,
                                z: cz,
                            },
                            half_size: LtNavVec3 {
                                x: half_res,
                                y: half_res,
                                z: half_res,
                            },
                        };
                        if !body::intersects_prepared(&geometry, &cell)
                            || body::allows_ground_contact(&geometry, &cell)
                        {
                            continue;
                        }
                        if let Some(t) = terrain {
                            if t.hit_bounds_clear(&geometry, &cell) {
                                continue;
                            }
                            if let Some(cs) = cached_surface.as_ref() {
                                if body::terrain_cell_clear(
                                    t,
                                    part,
                                    &pose,
                                    margin,
                                    &cell,
                                    cs,
                                    horizontal_margin,
                                ) {
                                    continue;
                                }
                            }
                            if !fitted_surface {
                                cached_surface = None;
                                surface = body::part_terrain_surface(
                                    t,
                                    part,
                                    &pose,
                                    ground_height,
                                    resolution,
                                    margin,
                                    horizontal_margin,
                                );
                                fitted_surface = true;
                                if let (Some(cache), Some(s)) =
                                    (part_surface_cache.as_deref_mut(), surface)
                                {
                                    if part_idx < cache.len() {
                                        cache[part_idx] = Some(s);
                                    }
                                }
                            }
                            if let Some(s) = surface.as_ref() {
                                if body::terrain_cell_clear(
                                    t,
                                    part,
                                    &pose,
                                    margin,
                                    &cell,
                                    s,
                                    horizontal_margin,
                                ) {
                                    continue;
                                }
                            }
                        }
                        if let Some(out) = occupied_cells.as_deref_mut() {
                            out.push(linear);
                        } else {
                            return 1;
                        }
                    }
                }
            }
        }
        if occupied_cells.as_ref().is_some_and(|v| !v.is_empty()) {
            1
        } else {
            0
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn body_sweep_occupancy_impl(
        &self,
        bits: ScanBitmaps<'_>,
        body: &ScanBody,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        base_margin: f64,
        horizontal_margin: f64,
        sweep_radius: f64,
        excluded_cells: &[usize],
    ) -> i32 {
        let mut local_cache = if self.terrain.is_some() {
            Some(PartSurfaceCache::new(body.parts.len()))
        } else {
            None
        };
        self.body_sweep_occupancy_with_slice(
            bits,
            body,
            start,
            start_yaw,
            end,
            end_yaw,
            base_margin,
            horizontal_margin,
            sweep_radius,
            excluded_cells,
            false,
            local_cache.as_mut().map(PartSurfaceCache::as_mut_slice),
        )
        .0
    }

    /// Swept body occupancy check using a caller-owned terrain surface cache slice
    /// (reset before return so surfaces are never carried across segments).
    /// Returns `(state, end_clean)` where `end_clean` is true only when `state == 0`
    /// and no cached terrain surface was populated during the segment, guaranteeing
    /// that an adjacent segment starting at `(end, end_yaw)` can skip its start pose
    /// with bit-for-bit equivalence.
    #[allow(clippy::too_many_arguments)]
    fn body_sweep_occupancy_with_slice(
        &self,
        bits: ScanBitmaps<'_>,
        body: &ScanBody,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        base_margin: f64,
        horizontal_margin: f64,
        sweep_radius: f64,
        excluded_cells: &[usize],
        skip_start_pose: bool,
        mut cache_slice: Option<&mut [Option<LtNavTerrainSurface>]>,
    ) -> (i32, bool) {
        if !self.valid
            || !start_yaw.is_finite()
            || !end_yaw.is_finite()
            || !finite_vec3(start)
            || !finite_vec3(end)
        {
            return (-1, false);
        }
        let from = LtNavPose {
            position: LtNavVec3 {
                x: start[0],
                y: start[1],
                z: start[2],
            },
            yaw: start_yaw,
        };
        let to = LtNavPose {
            position: LtNavVec3 {
                x: end[0],
                y: end[1],
                z: end[2],
            },
            yaw: end_yaw,
        };
        let distance = body::sweep_bound(sweep_radius, &from, &to);

        let reset_and_check_clean = |cache: &mut Option<&mut [Option<LtNavTerrainSurface>]>| -> bool {
            if let Some(c) = cache.as_deref_mut() {
                if c.iter().any(Option::is_some) {
                    c.fill(None);
                    return false;
                }
            }
            true
        };

        if !skip_start_pose {
            let start_state = self.body_pose_occupancy_impl(
                bits,
                body,
                start,
                start_yaw,
                base_margin,
                horizontal_margin,
                0.0,
                excluded_cells,
                None,
                cache_slice.as_deref_mut(),
            );
            if start_state != 0 || distance <= 1e-12 {
                let clean = reset_and_check_clean(&mut cache_slice);
                return (start_state, start_state == 0 && clean);
            }
        } else if distance <= 1e-12 {
            return (0, true);
        }

        let end_state = self.body_pose_occupancy_impl(
            bits,
            body,
            end,
            end_yaw,
            base_margin,
            horizontal_margin,
            0.0,
            excluded_cells,
            None,
            cache_slice.as_deref_mut(),
        );
        if end_state != 0 {
            let _ = reset_and_check_clean(&mut cache_slice);
            return (end_state, false);
        }
        let spacing = BODY_SWEEP_SPACING_M.min(0.25 * self.resolution);
        let samples = 1.max((distance / spacing).ceil() as i32);
        let padding = distance / (2.0 * (samples as f64));
        let yaw_delta = body::shortest_yaw_delta(start_yaw, end_yaw);
        for sample in 0..samples {
            let t = ((sample as f64) + 0.5) / (samples as f64);
            let state = self.body_pose_occupancy_impl(
                bits,
                body,
                [
                    start[0] + t * (end[0] - start[0]),
                    start[1] + t * (end[1] - start[1]),
                    start[2] + t * (end[2] - start[2]),
                ],
                start_yaw + t * yaw_delta,
                base_margin,
                horizontal_margin,
                padding,
                excluded_cells,
                None,
                cache_slice.as_deref_mut(),
            );
            if state != 0 {
                let _ = reset_and_check_clean(&mut cache_slice);
                return (state, false);
            }
        }
        let clean = reset_and_check_clean(&mut cache_slice);
        (0, clean)
    }

    pub fn measured_segment_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        use_body_heading: bool,
    ) -> i32 {
        let mut local_cache = match (self.body.as_ref(), self.terrain.as_ref()) {
            (Some(body), Some(_)) => Some(PartSurfaceCache::new(body.parts.len())),
            _ => None,
        };
        self.measured_segment_occupancy_step(
            bits,
            start,
            start_yaw,
            end,
            end_yaw,
            use_body_heading,
            false,
            local_cache.as_mut().map(PartSurfaceCache::as_mut_slice),
        )
        .0
    }

    #[allow(clippy::too_many_arguments)]
    fn measured_segment_occupancy_step(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        use_body_heading: bool,
        skip_start_pose: bool,
        mut surface_cache: Option<&mut [Option<LtNavTerrainSurface>]>,
    ) -> (i32, bool) {
        if self.no_go_sweep_impl(start, start_yaw, end, end_yaw, skip_start_pose) {
            return (1, false);
        }
        if !self.check_obstacle {
            return (0, true);
        }
        if let Some(body) = self.body.as_ref() {
            if use_body_heading && !self.body_headings.is_empty() {
                let target_yaw = *self.body_headings.last().unwrap();
                if self.at_robot_position(start)
                    && normalize_angle(target_yaw - self.robot_yaw).abs() > 1e-9
                {
                    let (turn, _) = self.body_sweep_occupancy_with_slice(
                        bits,
                        body,
                        start,
                        self.robot_yaw,
                        start,
                        target_yaw,
                        body.margin_m,
                        body.horizontal_margin_m,
                        body.sweep_radius,
                        &[],
                        false,
                        surface_cache.as_deref_mut(),
                    );
                    if turn != 0 {
                        return (turn, false);
                    }
                }
                return self.body_sweep_occupancy_with_slice(
                    bits,
                    body,
                    start,
                    target_yaw,
                    end,
                    target_yaw,
                    body.margin_m,
                    body.horizontal_margin_m,
                    body.sweep_radius,
                    &[],
                    skip_start_pose,
                    surface_cache,
                );
            }
            return self.body_sweep_occupancy_with_slice(
                bits,
                body,
                start,
                start_yaw,
                end,
                end_yaw,
                body.margin_m,
                body.horizontal_margin_m,
                body.sweep_radius,
                &[],
                skip_start_pose,
                surface_cache,
            );
        }
        let start_grid = self.to_grid_point(start);
        let end_grid = self.to_grid_point(end);
        let offset = |yaw: f64| -> [f64; 2] {
            let gy = yaw + self.grid_from_planning_yaw;
            [self.cylinder_offset * gy.cos(), self.cylinder_offset * gy.sin()]
        };
        let check = |from: [f64; 3], from_off: [f64; 2], to: [f64; 3], to_off: [f64; 2]| -> i32 {
            for sign in [1.0_f64, -1.0_f64] {
                let state = self.occupied_grid_segment(
                    bits,
                    [
                        from[0] + sign * from_off[0],
                        from[1] + sign * from_off[1],
                        from[2],
                    ],
                    [to[0] + sign * to_off[0], to[1] + sign * to_off[1], to[2]],
                    false,
                );
                if state != 0 {
                    return state;
                }
            }
            0
        };
        if !use_body_heading || self.body_headings.is_empty() {
            let s = check(start_grid, offset(start_yaw), end_grid, offset(end_yaw));
            return (s, s == 0);
        }
        if self.at_robot_position(start) {
            let mut previous = offset(self.body_headings[0]);
            for &h_yaw in &self.body_headings {
                let current = offset(h_yaw);
                let state = check(start_grid, previous, start_grid, current);
                if state != 0 {
                    return (state, false);
                }
                previous = current;
            }
        }
        let target = offset(*self.body_headings.last().unwrap());
        let s = check(start_grid, target, end_grid, target);
        (s, s == 0)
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
        if self.timed_prediction_intersects(center, yaw, center, yaw, 0.0, 0.0, true) {
            return 1;
        }
        if self.body.is_some() || !self.body_headings.is_empty() {
            return self.measured_segment_occupancy(bits, center, yaw, center, yaw, true);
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
            && self.timed_prediction_intersects(start, start_yaw, end, end_yaw, 0.0, 0.0, true)
        {
            return 1;
        }
        self.measured_segment_occupancy(bits, start, start_yaw, end, end_yaw, true)
    }

    pub fn boundary_departure_free(
        &self,
        bits: ScanBitmaps<'_>,
        start_pos: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
    ) -> bool {
        if self.no_go_sweep(start_pos, start_yaw, end, start_yaw) {
            return false;
        }
        if let Some(body) = self.body.as_ref() {
            if !self.valid
                || (start_pos[2] - end[2]).abs() > 1e-6
                || distance_2d(start_pos, end) > 0.5
                || self.body_prediction_intersects(
                    start_pos, start_yaw, end, start_yaw, 0.0, 0.0, false, true,
                )
                || self.body_pose_occupancy_impl(
                    bits,
                    body,
                    end,
                    start_yaw,
                    body.margin_m,
                    body.horizontal_margin_m,
                    0.0,
                    &[],
                    None,
                    None,
                ) != 0
            {
                return false;
            }
            let start_state = self.body_pose_occupancy_impl(
                bits,
                body,
                start_pos,
                start_yaw,
                body.margin_m,
                body.horizontal_margin_m,
                0.0,
                &[],
                None,
                None,
            );
            if start_state < 0 {
                return false;
            }
            if start_state == 0 {
                return self.body_sweep_occupancy_impl(
                    bits,
                    body,
                    start_pos,
                    start_yaw,
                    end,
                    start_yaw,
                    body.margin_m,
                    body.horizontal_margin_m,
                    body.sweep_radius,
                    &[],
                ) == 0;
            }

            // Source primitives (zero margin) must remain clear along the entire exit.
            if self.body_sweep_occupancy_impl(
                bits,
                body,
                start_pos,
                start_yaw,
                end,
                start_yaw,
                0.0,
                0.0,
                body.source_sweep_radius,
                &[],
            ) != 0
            {
                return false;
            }

            // Collect initial overlapping buffer cells with sweep midpoint padding.
            let mut initial_cells = Vec::new();
            let padding = 0.5 * BODY_SWEEP_SPACING_M.min(0.25 * self.effective_resolution());
            if self.body_pose_occupancy_impl(
                bits,
                body,
                start_pos,
                start_yaw,
                body.margin_m,
                body.horizontal_margin_m,
                padding,
                &[],
                Some(&mut initial_cells),
                None,
            ) < 0
            {
                return false;
            }
            initial_cells.sort_unstable();
            initial_cells.dedup();
            return self.body_sweep_occupancy_impl(
                bits,
                body,
                start_pos,
                start_yaw,
                end,
                start_yaw,
                body.margin_m,
                body.horizontal_margin_m,
                body.sweep_radius,
                &initial_cells,
            ) == 0;
        }

        if self.prediction_intersects(start_pos, start_yaw, end, start_yaw) {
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
        let cy = start_yaw.cos();
        let sy = start_yaw.sin();
        let to_grid = |p: [f64; 3], sign: f64| -> [f64; 3] {
            self.to_grid_point([
                p[0] + sign * self.cylinder_offset * cy,
                p[1] + sign * self.cylinder_offset * sy,
                p[2],
            ])
        };
        for sign in [-1.0_f64, 1.0_f64] {
            if self.occupied_grid_segment(bits, to_grid(start_pos, sign), to_grid(end, sign), true)
                != 0
            {
                return false;
            }
        }
        true
    }

    /// Upstream `GridMap::getInflateOccupancySegment` helper.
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
        let dx = end[0] - start[0];
        let dy = end[1] - start[1];
        let dz = end[2] - start[2];
        let norm = (dx * dx + dy * dy + dz * dz).sqrt();
        let res = self.effective_resolution();
        let steps = 1.max((norm / res).ceil() as i32);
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
                [
                    start[0] + frac * dx,
                    start[1] + frac * dy,
                    start[2] + frac * dz,
                ],
                start_yaw + frac * turn,
            );
            if occ != 0 {
                return occ;
            }
        }
        0
    }

    /// Upstream `GridMap::getTrajectoryOccupancy` helper (uses `inflate_occupancy_segment` + `apply_clearance_departure`).
    #[allow(clippy::too_many_arguments)]
    pub fn upstream_trajectory_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        velocity: [f64; 3],
        end: [f64; 3],
        end_velocity: [f64; 3],
        start_time: f64,
        end_time: f64,
        previous_heading: Option<&mut Option<f64>>,
        departure: Option<&mut LtScanClearanceDeparture>,
    ) -> i32 {
        let heading = |v: [f64; 3], fallback: f64| -> f64 {
            if v[0].hypot(v[1]) > 0.03 {
                v[1].atan2(v[0])
            } else {
                fallback
            }
        };
        let fallback_yaw = match previous_heading.as_deref() {
            Some(Some(y)) => *y,
            _ => self.robot_yaw,
        };
        let start_yaw = heading(velocity, fallback_yaw);
        let end_yaw = heading(end_velocity, start_yaw);
        if let Some(prev) = previous_heading {
            *prev = Some(end_yaw);
        }
        let state = self.inflate_occupancy_segment(bits, start, start_yaw, end, end_yaw);
        match departure {
            None => state,
            Some(dep) => self.apply_clearance_departure(
                bits, state, dep, start, start_yaw, end, end_yaw, start_time, end_time, false,
            ),
        }
    }

}
