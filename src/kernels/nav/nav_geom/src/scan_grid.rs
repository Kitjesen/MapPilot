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

#[derive(Clone, Copy, Debug, Default)]
pub struct ScanBitmaps<'a> {
    pub inflated: &'a [u8],
    pub measured: &'a [u8],
}

#[derive(Clone, Copy)]
pub struct FlatOccPlane<'a> {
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
    pub fn twin_cylinder_local(&self, rx: f32, ry: f32, ox: f32, oy: f32) -> i32 {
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
    /// Optional online conformal prediction uncertainty radius [m] (arXiv:2601.02948)
    /// added to MPPI's soft/future dynamic safety envelopes without bloating `t = 0` hard cores.
    pub conformal_pad_m: f64,
}

impl<'a> ScanGridView<'a> {
    /// Attach an online conformal dynamic uncertainty padding [m] to this view.
    #[inline]
    pub fn with_conformal_pad(mut self, pad_m: f64) -> Self {
        if pad_m.is_finite() && pad_m > 0.0 {
            self.conformal_pad_m = pad_m.min(0.35);
        }
        self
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
    pub fn flat_occ_plane(&self, start_pos: [f64; 3]) -> Option<FlatOccPlane<'a>> {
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
    pub fn boundary_departure_free_pitched(
        &self,
        start_pos: [f64; 3],
        start_yaw: f64,
        pitch: f64,
        end: [f64; 3],
    ) -> bool {
        self.grid
            .boundary_departure_free_pitched(self.bits, start_pos, start_yaw, pitch, end)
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
        if pitch.abs() <= 0.08 {
            return self.braking_occupancy(
                pos,
                yaw,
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
        if pitch.abs() <= 0.08 {
            return self.braking_scale(
                pos,
                yaw,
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
        if self.grid.predictions.is_empty() {
            return self.turn_clear(pos, start_yaw, end_yaw);
        }
        let end_t = duration_s.clamp(0.0, 2.0);
        if self.has_fixed_body_heading() || self.grid.has_body() {
            if self
                .grid
                .measured_segment_occupancy(self.bits, pos, start_yaw, pos, end_yaw, true)
                != 0
            {
                return false;
            }
            if self.grid.check_obstacle
                && self
                    .grid
                    .timed_prediction_intersects(pos, start_yaw, pos, end_yaw, 0.0, end_t, true)
            {
                return false;
            }
            return true;
        }
        let delta = normalize_angle(end_yaw - start_yaw);
        const MAX_SUBSTEP_RAD: f64 = 0.25;
        let steps = ((delta.abs() / MAX_SUBSTEP_RAD).ceil() as i32).max(1);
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
                .measured_segment_occupancy(self.bits, pos, prev_yaw, pos, next_yaw, true)
                != 0
            {
                return false;
            }
            if self.grid.check_obstacle
                && self
                    .grid
                    .timed_prediction_intersects(pos, prev_yaw, pos, next_yaw, t0, t1, true)
            {
                return false;
            }
            prev_yaw = next_yaw;
        }
        true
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

    /// 3D escape-translation clearance plus ground-support verification along the escape
    /// segment and at `target` whenever observed floor exists beneath `pos`.
    pub fn escape_clear_supported(
        &self,
        pos: [f64; 3],
        yaw: f64,
        target: [f64; 3],
        support_height_m: f64,
    ) -> bool {
        if !self.escape_clear(pos, yaw, target) {
            return false;
        }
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
            let abx = b[0] - a[0];
            let aby = b[1] - a[1];
            let abz = b[2] - a[2];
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
            let seg_start = if seg == best_seg { prev } else { a };
            if seg != best_seg {
                prev = a;
            }
            let dx = b[0] - seg_start[0];
            let dy = b[1] - seg_start[1];
            let dz = b[2] - seg_start[2];
            let len = (dx * dx + dy * dy + dz * dz).sqrt();
            if len <= 1e-9 {
                continue;
            }
            let yaw = dy.atan2(dx);
            let samples = ((len / step).ceil() as i32).max(1);
            for k in 1..=samples {
                let t = (k as f64) / (samples as f64);
                let next = [
                    seg_start[0] + t * dx,
                    seg_start[1] + t * dy,
                    seg_start[2] + t * dz,
                ];
                // Static-only check (includes no_go_sweep, excludes transient dynamic predictions).
                let state = self
                    .grid
                    .measured_segment_occupancy(self.bits, prev, yaw, next, yaw, true);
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
        ScanGridView {
            grid: self,
            bits,
            conformal_pad_m: 0.0,
        }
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
    fn prediction_fraction(&self, ahead_s: f64) -> f64 {
        if self.prediction_horizon_s > 1e-9 {
            ((self.prediction_age_s + ahead_s) / self.prediction_horizon_s).clamp(0.0, 1.0)
        } else {
            0.0
        }
    }

    #[inline(always)]
    pub fn cell_count(&self) -> usize {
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
    pub fn flat_occ_z_plane(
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
    pub fn cylinder_occupancy_flat(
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
    pub fn cylinder_occupancy_pitched(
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
                let fraction = self.prediction_fraction(ahead);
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
                let split = if self.prediction_horizon_s > 1e-9 {
                    (self.prediction_horizon_s - self.prediction_age_s)
                        .clamp(start_ahead_s, end_ahead_s)
                } else {
                    start_ahead_s
                };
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
            let age_fraction = self.prediction_fraction(0.0);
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
                let fraction = self.prediction_fraction(0.0);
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
        let split = if self.prediction_horizon_s > 1e-9 {
            (self.prediction_horizon_s - self.prediction_age_s).clamp(start_ahead_s, end_ahead_s)
        } else {
            start_ahead_s
        };
        let times = [start_ahead_s, split, end_ahead_s];

        for pred in &self.predictions {
            let radius = pred.radius;
            let r_sq = radius * radius;
            if start[2].max(end[2]) < pred.min_z || start[2].min(end[2]) > pred.max_z {
                continue;
            }
            let center_at = |ahead: f64| -> [f64; 2] {
                let f = self.prediction_fraction(ahead);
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

    pub fn boundary_departure_free_pitched(
        &self,
        bits: ScanBitmaps<'_>,
        start_pos: [f64; 3],
        start_yaw: f64,
        pitch: f64,
        end: [f64; 3],
    ) -> bool {
        if !pitch.is_finite() {
            return false;
        }
        if pitch.abs() <= 0.08 || self.body.is_some() {
            return self.boundary_departure_free(bits, start_pos, start_yaw, end);
        }
        if self.no_go_sweep(start_pos, start_yaw, end, start_yaw)
            || self.prediction_intersects(start_pos, start_yaw, end, start_yaw)
        {
            return false;
        }
        if !self.valid
            || !start_yaw.is_finite()
            || !finite_vec3(start_pos)
            || !finite_vec3(end)
            || (start_pos[2] - end[2]).abs() > 0.30
            || distance_2d(start_pos, end) > 0.5
        {
            return false;
        }
        let (sy, cy) = start_yaw.sin_cos();
        let z_half_delta = self.cylinder_offset * pitch.sin();
        if self.cylinder_occupancy_pitched(bits, end, start_yaw, cy, sy, z_half_delta) != 0 {
            return false;
        }
        let to_grid = |p: [f64; 3], sign: f64| -> [f64; 3] {
            self.to_grid_point([
                p[0] + sign * self.cylinder_offset * cy,
                p[1] + sign * self.cylinder_offset * sy,
                p[2] + sign * z_half_delta,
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

    #[inline(always)]
    fn has_measured_storage(&self, bits: ScanBitmaps<'_>) -> bool {
        !bits.measured.is_empty() && bits.measured.len() == (self.cell_count + 7) / 8
    }

    fn with_measured_band<R>(
        &self,
        measured: &[u8],
        z0: i32,
        z1: i32,
        f: impl FnOnce(&[u64], &[u64]) -> R,
    ) -> R {
        let mut cache = self.band_cache.borrow_mut();
        if let Some(hit_idx) = cache
            .slots
            .iter()
            .position(|e| e.valid && e.z0 == z0 && e.z1 == z1)
        {
            let entry = &cache.slots[hit_idx];
            return f(&entry.bits, &entry.boundary);
        }

        let slot_idx = cache.next;
        cache.next = (cache.next + 1) & 3;
        let stride_x = self.size_x as usize;
        let stride_y = self.size_y as usize;
        let plane_bits = stride_x * stride_y;
        let plane_words = (plane_bits + 63) / 64;

        let BandCacheState {
            ref mut slots,
            ref mut scratch,
            ..
        } = *cache;
        let slot = &mut slots[slot_idx];
        slot.z0 = z0;
        slot.z1 = z1;
        slot.valid = true;
        slot.bits.clear();
        slot.bits.resize(plane_words, 0);

        if plane_words == 0 || z0 > z1 || measured.is_empty() {
            slot.boundary.clear();
            slot.boundary.resize(plane_words, 0);
            return f(&slot.bits, &slot.boundary);
        }

        let src = measured;
        let src_bytes = src.len();
        let dst = &mut slot.bits;

        for z in z0..=z1 {
            let src_bit_start = (z as usize) * plane_bits;
            let byte_offset = src_bit_start >> 3;
            let bit_shift = (src_bit_start & 7) as u32;
            if bit_shift == 0 {
                let safe_words = if src_bytes >= byte_offset + 8 {
                    plane_words.min((src_bytes - byte_offset - 8) / 8 + 1)
                } else {
                    0
                };
                for w in 0..safe_words {
                    dst[w] |= load_le_u64(src, byte_offset + 8 * w);
                }
                for w in safe_words..plane_words {
                    let bits_in_word = 64usize.min(plane_bits - 64 * w);
                    let b_pos = byte_offset + 8 * w;
                    let n_bytes = (bits_in_word + 7) >> 3;
                    let mut word = 0u64;
                    for b in 0..n_bytes {
                        word |= (src[b_pos + b] as u64) << (8 * b);
                    }
                    dst[w] |= word;
                }
            } else {
                let inv_shift = 64 - bit_shift;
                let safe_words = if src_bytes >= byte_offset + 9 {
                    plane_words.min((src_bytes - byte_offset - 9) / 8 + 1)
                } else {
                    0
                };
                for w in 0..safe_words {
                    let b_pos = byte_offset + 8 * w;
                    let lo = load_le_u64(src, b_pos);
                    let hi = src[b_pos + 8] as u64;
                    dst[w] |= (lo >> bit_shift) | (hi << inv_shift);
                }
                for w in safe_words..plane_words {
                    let bits_in_word = 64usize.min(plane_bits - 64 * w);
                    let b_pos = byte_offset + 8 * w;
                    let n_bytes = ((bit_shift as usize) + bits_in_word + 7) >> 3;
                    let mut lo = 0u64;
                    let lo_bytes = 8usize.min(n_bytes);
                    for b in 0..lo_bytes {
                        lo |= (src[b_pos + b] as u64) << (8 * b);
                    }
                    let mut word = lo >> bit_shift;
                    if n_bytes == 9 {
                        word |= (src[b_pos + 8] as u64) << inv_shift;
                    }
                    dst[w] |= word;
                }
            }
        }

        let tail_bits = (plane_bits & 63) as u32;
        if tail_bits != 0 {
            dst[plane_words - 1] &= (1u64 << tail_bits) - 1;
        }

        slot.boundary.resize(plane_words, 0);
        if stride_x < 3 || stride_y < 3 {
            slot.boundary.copy_from_slice(dst);
            return f(&slot.bits, &slot.boundary);
        }

        scratch.resize(plane_words, 0);
        for w in 0..plane_words {
            let cur = dst[w];
            let left = (cur << 1) | if w > 0 { dst[w - 1] >> 63 } else { 0 };
            let right = (cur >> 1) | if w + 1 < plane_words { dst[w + 1] << 63 } else { 0 };
            scratch[w] = cur & left & right;
        }
        for y in 0..stride_y {
            let b0 = y * stride_x;
            scratch[b0 >> 6] &= !(1u64 << (b0 & 63));
            let b1 = b0 + stride_x - 1;
            scratch[b1 >> 6] &= !(1u64 << (b1 & 63));
        }

        let min_bit = stride_x;
        let max_bit = plane_bits - stride_x;
        let signed_stride_x = stride_x as i64;
        for w in 0..plane_words {
            let base = w << 6;
            let cur = scratch[w];
            if cur == 0 || base + 64 <= min_bit || base >= max_bit {
                slot.boundary[w] = dst[w];
                continue;
            }
            let mut valid_mask = !0u64;
            if base < min_bit {
                valid_mask &= (!0u64) << ((min_bit - base) as u32);
            }
            if base + 64 > max_bit {
                valid_mask &= (1u64 << ((max_bit - base) as u32)) - 1;
            }
            let s_base = base as i64;
            let up = read_word_at_signed_bit(scratch, plane_bits, s_base - signed_stride_x);
            let down = read_word_at_signed_bit(scratch, plane_bits, s_base + signed_stride_x);
            let interior = cur & up & down & valid_mask;
            slot.boundary[w] = dst[w] & !interior;
        }

        f(&slot.bits, &slot.boundary)
    }

    pub fn measured_cylinder_clearance(
        &self,
        bits: ScanBitmaps<'_>,
        center: [f64; 3],
        mut yaw: f64,
    ) -> f64 {
        if !self.valid
            || !self.check_obstacle
            || self.body.is_some()
            || self.cylinder_radius <= 0.0
            || !self.has_measured_storage(bits)
            || !finite_vec3(center)
            || !yaw.is_finite()
        {
            return -1.0;
        }
        if let Some(&last_yaw) = self.body_headings.last() {
            yaw = last_yaw;
        }

        let grid_center = self.to_grid_point(center);
        let grid_yaw = yaw + self.grid_from_planning_yaw;
        let ox = self.cylinder_offset * grid_yaw.cos();
        let oy = self.cylinder_offset * grid_yaw.sin();

        let res = self.resolution;
        let half_res = 0.5 * res;
        let search_r = self.cylinder_radius + res;
        let stride_x = self.size_x as usize;

        let mut min_dist_sq = f64::INFINITY;
        for sign in [1.0_f64, -1.0_f64] {
            let cyl = [
                grid_center[0] + sign * ox,
                grid_center[1] + sign * oy,
                grid_center[2],
            ];
            if self.occupied_grid_state(bits, cyl) < 0 {
                return -1.0;
            }

            let x0 = 0.max(self.axes[0].index(cyl[0] - search_r) as i32);
            let x1 = (self.size_x - 1).min(self.axes[0].index(cyl[0] + search_r) as i32);
            let y0 = 0.max(self.axes[1].index(cyl[1] - search_r) as i32);
            let y1 = (self.size_y - 1).min(self.axes[1].index(cyl[1] + search_r) as i32);
            let z0 = 0.max(self.axes[2].index(cyl[2] - self.clearance_below - half_res) as i32);
            let z1 = (self.size_z - 1)
                .min(self.axes[2].index(cyl[2] + self.clearance_above + half_res) as i32);

            if x0 <= x1 && y0 <= y1 && z0 <= z1 {
                let cyl_x = self.axes[0].index(cyl[0]) as i32;
                let cyl_y = self.axes[1].index(cyl[1]) as i32;
                let hit_zero = self.with_measured_band(bits.measured, z0, z1, |full_mask, bnd_mask| {
                    let cx0 = x0.max(cyl_x - 1);
                    let cx1 = x1.min(cyl_x + 1);
                    let cy0 = y0.max(cyl_y - 1);
                    let cy1 = y1.min(cyl_y + 1);
                    for y in cy0..=cy1 {
                        let vy = self.aabb_min[1] + ((y as f64) + 0.5) * res;
                        let dy = 0.0_f64.max((cyl[1] - vy).abs() - half_res);
                        let dy_sq = dy * dy;
                        if dy_sq >= min_dist_sq {
                            continue;
                        }
                        let row_base = (y as usize) * stride_x;
                        for x in cx0..=cx1 {
                            let bit_idx = row_base + (x as usize);
                            if (full_mask[bit_idx >> 6] & (1u64 << (bit_idx & 63))) == 0 {
                                continue;
                            }
                            let vx = self.aabb_min[0] + ((x as f64) + 0.5) * res;
                            let dx = 0.0_f64.max((cyl[0] - vx).abs() - half_res);
                            let dist_sq = dx * dx + dy_sq;
                            if dist_sq < min_dist_sq {
                                min_dist_sq = dist_sq;
                                if min_dist_sq <= 0.0 {
                                    return true;
                                }
                            }
                        }
                    }

                    let scan_row = |y: i32, min_sq: &mut f64| -> bool {
                        let vy = self.aabb_min[1] + ((y as f64) + 0.5) * res;
                        let dy = 0.0_f64.max((cyl[1] - vy).abs() - half_res);
                        let dy_sq = dy * dy;
                        if dy_sq >= *min_sq {
                            return false;
                        }
                        let row_base = (y as usize) * stride_x;
                        let bit_begin = row_base + (x0 as usize);
                        let bit_end = row_base + (x1 as usize) + 1;
                        let mut word_idx = bit_begin >> 6;
                        let last_word_idx = (bit_end - 1) >> 6;
                        while word_idx <= last_word_idx {
                            let mut word = bnd_mask[word_idx];
                            if word != 0 {
                                let word_bit_base = word_idx << 6;
                                if word_bit_base < bit_begin {
                                    word &= (!0u64) << ((bit_begin - word_bit_base) as u32);
                                }
                                if word_bit_base + 64 > bit_end {
                                    let keep = (bit_end - word_bit_base) as u32;
                                    word &= (1u64 << keep) - 1;
                                }
                                while word != 0 {
                                    let bit = word.trailing_zeros() as usize;
                                    word &= word - 1;
                                    let x = ((word_bit_base + bit) - row_base) as i32;
                                    let vx = self.aabb_min[0] + ((x as f64) + 0.5) * res;
                                    let dx = 0.0_f64.max((cyl[0] - vx).abs() - half_res);
                                    let dist_sq = dx * dx + dy_sq;
                                    if dist_sq < *min_sq {
                                        *min_sq = dist_sq;
                                        if *min_sq <= 0.0 {
                                            return true;
                                        }
                                    }
                                }
                            }
                            word_idx += 1;
                        }
                        true
                    };

                    let y_mid = cyl_y.clamp(y0, y1);
                    let _ = scan_row(y_mid, &mut min_dist_sq);
                    if min_dist_sq <= 0.0 {
                        return true;
                    }
                    let mut up_active = true;
                    let mut down_active = true;
                    let mut offset = 1i32;
                    while up_active || down_active {
                        if up_active {
                            let y_up = y_mid + offset;
                            if y_up > y1 || !scan_row(y_up, &mut min_dist_sq) {
                                up_active = false;
                            } else if min_dist_sq <= 0.0 {
                                return true;
                            }
                        }
                        if down_active {
                            let y_down = y_mid - offset;
                            if y_down < y0 || !scan_row(y_down, &mut min_dist_sq) {
                                down_active = false;
                            } else if min_dist_sq <= 0.0 {
                                return true;
                            }
                        }
                        offset += 1;
                    }
                    false
                });
                if hit_zero {
                    return 0.0;
                }
            }
            if self.cylinder_offset == 0.0 {
                break;
            }
        }
        min_dist_sq.sqrt()
    }

    pub fn measured_clearance_hits(
        &self,
        bits: ScanBitmaps<'_>,
        center: [f64; 3],
        mut yaw: f64,
        clearance_m: f64,
        hits: &mut [LtScanClearanceSample; 4],
    ) -> i32 {
        let has_measured = self.has_measured_storage(bits);
        let has_no_go = !self.no_go_boxes.is_empty();
        if !self.valid
            || (!self.check_obstacle && !has_no_go)
            || self.body.is_some()
            || self.cylinder_radius <= 0.0
            || !clearance_m.is_finite()
            || clearance_m <= 0.0
            || (!has_measured && !has_no_go)
            || !finite_vec3(center)
            || !yaw.is_finite()
        {
            return 0;
        }
        if let Some(&last_yaw) = self.body_headings.last() {
            yaw = last_yaw;
        }

        let c = self.grid_from_planning_cos;
        let s = self.grid_from_planning_sin;
        let grid_center = self.to_grid_point(center);
        let grid_yaw = yaw + self.grid_from_planning_yaw;
        let ox = self.cylinder_offset * grid_yaw.cos();
        let oy = self.cylinder_offset * grid_yaw.sin();

        let res = self.resolution;
        let half_res = 0.5 * res;
        let search_r = self.cylinder_radius + clearance_m;
        let search_r_sq = search_r * search_r;
        let stride_x = self.size_x as usize;

        #[derive(Clone, Copy)]
        struct OctantHit {
            dist_sq: f64,
            rx: f64,
            ry: f64,
        }
        impl Default for OctantHit {
            fn default() -> Self {
                Self {
                    dist_sq: f64::INFINITY,
                    rx: 0.0,
                    ry: 0.0,
                }
            }
        }

        let mut count = 0usize;
        for sign in [1.0_f64, -1.0_f64] {
            let cyl = [
                grid_center[0] + sign * ox,
                grid_center[1] + sign * oy,
                grid_center[2],
            ];
            let mut octants = [OctantHit::default(); 8];
            let mut inside_occupied = false;

            if has_measured && self.check_obstacle && self.occupied_grid_state(bits, cyl) >= 0 {
                let x0 = 0.max(self.axes[0].index(cyl[0] - search_r) as i32);
                let x1 = (self.size_x - 1).min(self.axes[0].index(cyl[0] + search_r) as i32);
                let y0 = 0.max(self.axes[1].index(cyl[1] - search_r) as i32);
                let y1 = (self.size_y - 1).min(self.axes[1].index(cyl[1] + search_r) as i32);
                let z0 = 0.max(self.axes[2].index(cyl[2] - self.clearance_below - half_res) as i32);
                let z1 = (self.size_z - 1)
                    .min(self.axes[2].index(cyl[2] + self.clearance_above + half_res) as i32);

                if x0 <= x1 && y0 <= y1 && z0 <= z1 {
                    let cyl_x = self.axes[0].index(cyl[0]) as i32;
                    let cyl_y = self.axes[1].index(cyl[1]) as i32;
                    self.with_measured_band(bits.measured, z0, z1, |full_mask, bnd_mask| {
                        let cx0 = x0.max(cyl_x - 1);
                        let cx1 = x1.min(cyl_x + 1);
                        let cy0 = y0.max(cyl_y - 1);
                        let cy1 = y1.min(cyl_y + 1);
                        for y in cy0..=cy1 {
                            if inside_occupied {
                                break;
                            }
                            let vy = self.aabb_min[1] + ((y as f64) + 0.5) * res;
                            let cy_clamped = cyl[1].clamp(vy - half_res, vy + half_res);
                            let ry = cyl[1] - cy_clamped;
                            let ry_sq = ry * ry;
                            if ry_sq >= search_r_sq {
                                continue;
                            }
                            let row_base = (y as usize) * stride_x;
                            for x in cx0..=cx1 {
                                let bit_idx = row_base + (x as usize);
                                if (full_mask[bit_idx >> 6] & (1u64 << (bit_idx & 63))) == 0 {
                                    continue;
                                }
                                let vx = self.aabb_min[0] + ((x as f64) + 0.5) * res;
                                let cx_clamped = cyl[0].clamp(vx - half_res, vx + half_res);
                                let rx = cyl[0] - cx_clamped;
                                let dist_sq = rx * rx + ry_sq;
                                if dist_sq <= 1e-12 {
                                    inside_occupied = true;
                                    break;
                                }
                                if dist_sq < search_r_sq {
                                    let oct = (if ry < 0.0 { 4 } else { 0 })
                                        | (if rx < 0.0 { 2 } else { 0 })
                                        | (if ry.abs() > rx.abs() { 1 } else { 0 });
                                    if dist_sq < octants[oct].dist_sq {
                                        octants[oct] = OctantHit { dist_sq, rx, ry };
                                    }
                                }
                            }
                        }

                        for y in y0..=y1 {
                            if inside_occupied {
                                break;
                            }
                            let vy = self.aabb_min[1] + ((y as f64) + 0.5) * res;
                            let cy_clamped = cyl[1].clamp(vy - half_res, vy + half_res);
                            let ry = cyl[1] - cy_clamped;
                            let ry_sq = ry * ry;
                            if ry_sq >= search_r_sq {
                                continue;
                            }
                            let row_base = (y as usize) * stride_x;
                            let bit_begin = row_base + (x0 as usize);
                            let bit_end = row_base + (x1 as usize) + 1;
                            let mut word_idx = bit_begin >> 6;
                            let last_word_idx = (bit_end - 1) >> 6;
                            while word_idx <= last_word_idx && !inside_occupied {
                                let mut word = bnd_mask[word_idx];
                                if word != 0 {
                                    let word_bit_base = word_idx << 6;
                                    if word_bit_base < bit_begin {
                                        word &= (!0u64) << ((bit_begin - word_bit_base) as u32);
                                    }
                                    if word_bit_base + 64 > bit_end {
                                        let keep = (bit_end - word_bit_base) as u32;
                                        word &= (1u64 << keep) - 1;
                                    }
                                    while word != 0 {
                                        let bit = word.trailing_zeros() as usize;
                                        word &= word - 1;
                                        let x = ((word_bit_base + bit) - row_base) as i32;
                                        let vx = self.aabb_min[0] + ((x as f64) + 0.5) * res;
                                        let cx_clamped = cyl[0].clamp(vx - half_res, vx + half_res);
                                        let rx = cyl[0] - cx_clamped;
                                        let dist_sq = rx * rx + ry_sq;
                                        if dist_sq <= 1e-12 {
                                            inside_occupied = true;
                                            break;
                                        }
                                        if dist_sq < search_r_sq {
                                            let oct = (if ry < 0.0 { 4 } else { 0 })
                                                | (if rx < 0.0 { 2 } else { 0 })
                                                | (if ry.abs() > rx.abs() { 1 } else { 0 });
                                            if dist_sq < octants[oct].dist_sq {
                                                octants[oct] = OctantHit { dist_sq, rx, ry };
                                            }
                                        }
                                    }
                                }
                                word_idx += 1;
                            }
                        }
                    });
                }
            }

            if has_no_go && !inside_occupied {
                for region in &self.no_go_boxes {
                    if cyl[2] + self.clearance_above < region.min[2]
                        || cyl[2] - self.clearance_below > region.max[2]
                    {
                        continue;
                    }
                    let cx_clamped = cyl[0].clamp(region.min[0], region.max[0]);
                    let cy_clamped = cyl[1].clamp(region.min[1], region.max[1]);
                    let rx = cyl[0] - cx_clamped;
                    let ry = cyl[1] - cy_clamped;
                    let dist_sq = rx * rx + ry * ry;
                    if dist_sq <= 1e-12 {
                        inside_occupied = true;
                        break;
                    }
                    if dist_sq < search_r_sq {
                        let oct = (if ry < 0.0 { 4 } else { 0 })
                            | (if rx < 0.0 { 2 } else { 0 })
                            | (if ry.abs() > rx.abs() { 1 } else { 0 });
                        if dist_sq < octants[oct].dist_sq {
                            octants[oct] = OctantHit { dist_sq, rx, ry };
                        }
                    }
                }
            }

            if inside_occupied {
                if self.cylinder_offset == 0.0 {
                    break;
                }
                continue;
            }

            let mut best1: Option<usize> = None;
            let mut best1_sq = f64::INFINITY;
            for (k, oct) in octants.iter().enumerate() {
                if oct.dist_sq < best1_sq {
                    best1_sq = oct.dist_sq;
                    best1 = Some(k);
                }
            }
            if let Some(b1) = best1 {
                let h1 = octants[b1];
                let d1 = h1.dist_sq.sqrt();
                let ngx1 = h1.rx / d1;
                let ngy1 = h1.ry / d1;
                hits[count] = LtScanClearanceSample {
                    distance_m: d1 - self.cylinder_radius,
                    normal_x: c * ngx1 + s * ngy1,
                    normal_y: -s * ngx1 + c * ngy1,
                };
                count += 1;

                let mut best2: Option<usize> = None;
                let mut best2_sq = f64::INFINITY;
                for (k, hk) in octants.iter().enumerate() {
                    if k == b1 || !hk.dist_sq.is_finite() || hk.dist_sq >= best2_sq {
                        continue;
                    }
                    if hk.rx * ngx1 + hk.ry * ngy1 <= 1e-6 {
                        best2_sq = hk.dist_sq;
                        best2 = Some(k);
                    }
                }
                if let Some(b2) = best2 {
                    let h2 = octants[b2];
                    let d2 = h2.dist_sq.sqrt();
                    let ngx2 = h2.rx / d2;
                    let ngy2 = h2.ry / d2;
                    hits[count] = LtScanClearanceSample {
                        distance_m: d2 - self.cylinder_radius,
                        normal_x: c * ngx2 + s * ngy2,
                        normal_y: -s * ngx2 + c * ngy2,
                    };
                    count += 1;
                }
            }

            if self.cylinder_offset == 0.0 {
                break;
            }
        }
        count as i32
    }

    pub fn begin_clearance_departure(
        &self,
        bits: ScanBitmaps<'_>,
        position: [f64; 3],
        mut yaw: f64,
        start_ahead_s: f64,
        check_predictions: bool,
        preview_yaw: Option<f64>,
    ) -> Option<LtScanClearanceDeparture> {
        if !self.allow_boundary_departure
            || self.body.is_some()
            || !self.valid
            || !self.check_obstacle
            || self.cylinder_radius <= 0.0
        {
            return None;
        }
        if let Some(&last_yaw) = self.body_headings.last() {
            yaw = last_yaw;
        }
        if self.no_go_pose(position, yaw, 0.0) {
            return None;
        }
        if check_predictions
            && self.timed_prediction_intersects(
                position,
                yaw,
                position,
                yaw,
                start_ahead_s,
                start_ahead_s,
                true,
            )
        {
            return None;
        }
        let d0 = self.measured_cylinder_clearance(bits, position, yaw);
        if !d0.is_finite() || d0 < 0.0 || d0 > self.cylinder_radius + self.resolution {
            return None;
        }
        let floor_m = (0.5 * self.cylinder_radius).max(self.resolution);
        if d0 < floor_m {
            return None;
        }

        let mut dep = LtScanClearanceDeparture {
            origin: position,
            current_yaw: yaw,
            min_clearance_m: floor_m.max(d0 - self.resolution),
            max_distance_m: 0.5_f64.max(1.5 * self.cylinder_radius + self.cylinder_offset),
            preview_yaw: preview_yaw.unwrap_or(0.0),
            has_preview_yaw: if preview_yaw.is_some() { 1 } else { 0 },
            can_start: 0,
            started: 1,
            active: 1,
        };

        if self.body_headings.is_empty() {
            if let Some(pyaw) = preview_yaw {
                if pyaw.is_finite() {
                    let yaw_error = normalize_angle(pyaw - yaw);
                    if yaw_error.abs() > self.heading_align_threshold_rad {
                        let release_yaw = normalize_angle(
                            pyaw - self.heading_align_threshold_rad.copysign(yaw_error),
                        );
                        if !self.clearance_departure_step(
                            bits,
                            &mut dep,
                            position,
                            yaw,
                            position,
                            release_yaw,
                            start_ahead_s,
                            start_ahead_s,
                            check_predictions,
                        ) {
                            return None;
                        }
                    }
                }
            }
        }
        Some(dep)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn clearance_departure_step(
        &self,
        bits: ScanBitmaps<'_>,
        dep: &mut LtScanClearanceDeparture,
        start: [f64; 3],
        _start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        start_ahead_s: f64,
        end_ahead_s: f64,
        check_predictions: bool,
    ) -> bool {
        if dep.active == 0 || !self.valid || self.body.is_some() {
            return false;
        }
        if distance_2d(dep.origin, end) > dep.max_distance_m {
            return false;
        }
        if (end[2] - dep.origin[2]).abs() > 0.15_f64.max(self.resolution) {
            return false;
        }

        let dt = 0.0_f64.max(end_ahead_s - start_ahead_s);
        let target_yaw = self.body_headings.last().copied().unwrap_or(end_yaw);
        let yaw_from = dep.current_yaw;
        let yaw_error = normalize_angle(target_yaw - yaw_from);
        let max_turn = self.max_departure_yaw_rate_rad_s * dt;
        let yaw_delta = if dt > 0.0 && yaw_error.abs() > max_turn {
            max_turn.copysign(yaw_error)
        } else {
            yaw_error
        };
        let yaw_to = normalize_angle(yaw_from + yaw_delta);

        if self.no_go_sweep(start, yaw_from, end, yaw_to) {
            return false;
        }
        if check_predictions
            && self.timed_prediction_intersects(
                start,
                yaw_from,
                end,
                yaw_to,
                start_ahead_s,
                end_ahead_s,
                true,
            )
        {
            return false;
        }
        let step_travel =
            (end[0] - start[0]).hypot(end[1] - start[1]) + self.cylinder_offset * yaw_delta.abs();
        let samples = 1.max((step_travel / (0.5 * self.resolution)).ceil() as i32);
        let half_step_pad = 0.5 * step_travel / (samples as f64);
        let required_clearance = dep.min_clearance_m + half_step_pad;
        for i in 0..samples {
            let t = ((i as f64) + 0.5) / (samples as f64);
            let sample_pos = [
                start[0] + t * (end[0] - start[0]),
                start[1] + t * (end[1] - start[1]),
                start[2] + t * (end[2] - start[2]),
            ];
            let sample_yaw = yaw_from + t * yaw_delta;
            if self.measured_cylinder_clearance(bits, sample_pos, sample_yaw) < required_clearance {
                return false;
            }
        }
        dep.current_yaw = yaw_to;
        true
    }

    #[allow(clippy::too_many_arguments)]
    pub fn apply_clearance_departure(
        &self,
        bits: ScanBitmaps<'_>,
        state: i32,
        dep: &mut LtScanClearanceDeparture,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        start_ahead_s: f64,
        end_ahead_s: f64,
        check_predictions: bool,
    ) -> i32 {
        let allow_start = dep.can_start != 0;
        dep.can_start = 0;
        if state == 0 {
            dep.active = 0;
            if dep.started != 0 {
                if self.cylinder_offset <= 0.0 || distance_2d(dep.origin, end) > dep.max_distance_m {
                    dep.started = 0;
                } else {
                    let dt = 0.0_f64.max(end_ahead_s - start_ahead_s);
                    let target_yaw = self.body_headings.last().copied().unwrap_or(end_yaw);
                    let yaw_error = normalize_angle(target_yaw - dep.current_yaw);
                    let max_turn = self.max_departure_yaw_rate_rad_s * dt;
                    let yaw_delta = if dt > 0.0 && yaw_error.abs() > max_turn {
                        max_turn.copysign(yaw_error)
                    } else {
                        yaw_error
                    };
                    dep.current_yaw = normalize_angle(dep.current_yaw + yaw_delta);
                }
            }
            return 0;
        }
        if state < 0 {
            return state;
        }
        if allow_start && dep.started == 0 {
            let preview = if dep.has_preview_yaw != 0 {
                Some(dep.preview_yaw)
            } else {
                None
            };
            if let Some(started) = self.begin_clearance_departure(
                bits,
                start,
                start_yaw,
                start_ahead_s,
                check_predictions,
                preview,
            ) {
                *dep = started;
            }
        } else if dep.active == 0
            && dep.started != 0
            && self.allow_boundary_departure
            && self.body.is_none()
            && self.valid
            && self.check_obstacle
            && (allow_start || self.cylinder_offset > 0.0)
        {
            dep.active = 1;
        }
        if dep.active != 0
            && self.clearance_departure_step(
                bits,
                dep,
                start,
                start_yaw,
                end,
                end_yaw,
                start_ahead_s,
                end_ahead_s,
                check_predictions,
            )
        {
            return 0;
        }
        dep.active = 0;
        state
    }

    #[allow(clippy::too_many_arguments)]
    pub fn trajectory_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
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
        let mut local_cache = match (self.body.as_ref(), self.terrain.as_ref()) {
            (Some(body), Some(_)) => Some(PartSurfaceCache::new(body.parts.len())),
            _ => None,
        };
        self.trajectory_occupancy_step(
            bits,
            start,
            velocity,
            end,
            end_velocity,
            start_ahead_s,
            end_ahead_s,
            check_predictions,
            previous_heading,
            departure,
            None,
            local_cache.as_mut().map(PartSurfaceCache::as_mut_slice),
        )
        .0
    }

    #[allow(clippy::too_many_arguments)]
    fn trajectory_occupancy_step(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        velocity: [f64; 3],
        end: [f64; 3],
        end_velocity: [f64; 3],
        start_ahead_s: f64,
        end_ahead_s: f64,
        check_predictions: bool,
        previous_heading: Option<&mut Option<f64>>,
        departure: Option<&mut LtScanClearanceDeparture>,
        prev_clear_end: Option<([f64; 3], f64)>,
        mut surface_cache: Option<&mut [Option<LtNavTerrainSurface>]>,
    ) -> (i32, Option<([f64; 3], f64)>) {
        if !self.valid
            || !start_ahead_s.is_finite()
            || !end_ahead_s.is_finite()
            || start_ahead_s < 0.0
            || end_ahead_s < start_ahead_s
        {
            return (-1, None);
        }
        let heading = |v: [f64; 3], prev_yaw: f64| -> f64 {
            if v[0].hypot(v[1]) <= 0.03 {
                prev_yaw
            } else {
                v[1].atan2(v[0])
            }
        };
        let known_yaw = match previous_heading.as_deref() {
            Some(Some(y)) => *y,
            _ => self.robot_yaw,
        };
        let mut start_yaw = if start_ahead_s <= 1e-9 && self.at_robot_position(start) {
            self.robot_yaw
        } else {
            heading(velocity, known_yaw)
        };
        let mut end_yaw = heading(end_velocity, start_yaw);
        if let Some(&target_yaw) = self.body_headings.last() {
            if start_ahead_s <= 1e-9 && self.at_robot_position(start) {
                let (alignment, _) = self.measured_segment_occupancy_step(
                    bits,
                    start,
                    self.robot_yaw,
                    start,
                    target_yaw,
                    true,
                    false,
                    surface_cache.as_deref_mut(),
                );
                if alignment != 0 {
                    return (alignment, None);
                }
            }
            start_yaw = target_yaw;
            end_yaw = target_yaw;
        }
        if let Some(prev) = previous_heading {
            *prev = Some(end_yaw);
        }
        if self.check_obstacle
            && check_predictions
            && self.timed_prediction_intersects(
                start,
                start_yaw,
                end,
                end_yaw,
                start_ahead_s,
                end_ahead_s,
                true,
            )
        {
            return (1, None);
        }
        let skip_start_pose = start_ahead_s > 1e-9
            && prev_clear_end.is_some_and(|(p, y)| p == start && y == start_yaw);
        let (state, end_clean) = self.measured_segment_occupancy_step(
            bits,
            start,
            start_yaw,
            end,
            end_yaw,
            false,
            skip_start_pose,
            surface_cache,
        );
        let next_clear_end = if state == 0 && end_clean {
            Some((end, end_yaw))
        } else {
            None
        };
        let final_state = match departure {
            None => state,
            Some(dep) => self.apply_clearance_departure(
                bits,
                state,
                dep,
                start,
                start_yaw,
                end,
                end_yaw,
                start_ahead_s,
                end_ahead_s,
                check_predictions,
            ),
        };
        (
            final_state,
            if final_state == 0 {
                next_clear_end
            } else {
                None
            },
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn check_bspline_trajectory(
        &self,
        bits: ScanBitmaps<'_>,
        pos_traj: ScanBspline3d<'_>,
        vel_traj: ScanBspline3d<'_>,
        start_time: f64,
        end_time: f64,
        dt: f64,
        two_thirds_time: f64,
        check_two_thirds_stop: bool,
        check_predictions: bool,
        dynamic_emergency_horizon_s: f64,
        mut departure: Option<&mut LtScanClearanceDeparture>,
    ) -> LtScanBsplineCheckResult {
        let invalid = LtScanBsplineCheckResult {
            hit_kind: LT_SCAN_TRAJ_HIT_INVALID,
            hit_time_s: 0.0,
            hit_static_checked: 0,
        };
        if !self.valid
            || !start_time.is_finite()
            || !end_time.is_finite()
            || !dt.is_finite()
            || dt <= 0.0
            || (check_two_thirds_stop && !two_thirds_time.is_finite())
            || (check_predictions && dynamic_emergency_horizon_s.is_nan())
        {
            return invalid;
        }
        if start_time >= end_time {
            return LtScanBsplineCheckResult {
                hit_kind: LT_SCAN_TRAJ_HIT_CLEAR,
                hit_time_s: 0.0,
                hit_static_checked: 0,
            };
        }

        let classify_dynamic = check_predictions && dynamic_emergency_horizon_s >= 0.0;
        let has_preds = !self.predictions.is_empty();
        let mut surface_cache = match (self.body.as_ref(), self.terrain.as_ref()) {
            (Some(body), Some(_)) => Some(PartSurfaceCache::new(body.parts.len())),
            _ => None,
        };
        let mut cache_slice = surface_cache.as_mut().map(PartSurfaceCache::as_mut_slice);

        let mut heading: Option<f64> = None;
        let mut prev_clear_end: Option<([f64; 3], f64)> = None;
        let mut position = pos_traj.eval_t(start_time);
        let mut velocity = vel_traj.eval_t(start_time);
        let mut time = start_time;

        while time < end_time {
            if check_two_thirds_stop
                && !departure.as_deref().is_some_and(|d| d.active != 0)
                && time >= two_thirds_time
            {
                break;
            }
            let next_time = (time + dt).min(end_time);
            let next_pos = pos_traj.eval_t(next_time);
            let next_vel = vel_traj.eval_t(next_time);
            let start_ahead_s = time - start_time;
            let end_ahead_s = next_time - start_time;

            let step_check_preds = if !check_predictions || !has_preds {
                false
            } else if classify_dynamic {
                start_ahead_s < dynamic_emergency_horizon_s
            } else {
                true
            };

            let prev_heading = heading;
            let prev_departure = departure.as_deref().copied();

            let (state, next_clear) = self.trajectory_occupancy_step(
                bits,
                position,
                velocity,
                next_pos,
                next_vel,
                start_ahead_s,
                end_ahead_s,
                step_check_preds,
                Some(&mut heading),
                departure.as_deref_mut(),
                prev_clear_end,
                cache_slice.as_deref_mut(),
            );

            if state == 0 {
                prev_clear_end = next_clear;
                position = next_pos;
                velocity = next_vel;
                let stepped = time + dt;
                if stepped <= time {
                    break;
                }
                time = stepped;
                continue;
            }

            if !step_check_preds {
                return LtScanBsplineCheckResult {
                    hit_kind: LT_SCAN_TRAJ_HIT_STATIC,
                    hit_time_s: time,
                    hit_static_checked: 1,
                };
            }

            if !classify_dynamic {
                return LtScanBsplineCheckResult {
                    hit_kind: LT_SCAN_TRAJ_HIT_STATIC,
                    hit_time_s: time,
                    hit_static_checked: 0,
                };
            }

            let mut static_heading = prev_heading;
            let mut static_departure = prev_departure;
            let (static_state, _) = self.trajectory_occupancy_step(
                bits,
                position,
                velocity,
                next_pos,
                next_vel,
                start_ahead_s,
                end_ahead_s,
                false,
                Some(&mut static_heading),
                static_departure.as_mut(),
                prev_clear_end,
                cache_slice.as_deref_mut(),
            );
            if static_state == 0 {
                return LtScanBsplineCheckResult {
                    hit_kind: LT_SCAN_TRAJ_HIT_DYNAMIC,
                    hit_time_s: time,
                    hit_static_checked: 1,
                };
            }
            if let (Some(dep_out), Some(s_dep)) = (departure.as_deref_mut(), static_departure) {
                *dep_out = s_dep;
            }
            return LtScanBsplineCheckResult {
                hit_kind: LT_SCAN_TRAJ_HIT_STATIC,
                hit_time_s: time,
                hit_static_checked: 1,
            };
        }

        LtScanBsplineCheckResult {
            hit_kind: LT_SCAN_TRAJ_HIT_CLEAR,
            hit_time_s: 0.0,
            hit_static_checked: 0,
        }
    }

    pub fn bspline_prediction_intersects(
        &self,
        pos_traj: ScanBspline3d<'_>,
        vel_traj: ScanBspline3d<'_>,
        start_time: f64,
        end_time: f64,
        dt: f64,
    ) -> bool {
        if !self.valid
            || !self.check_obstacle
            || self.predictions.is_empty()
            || !start_time.is_finite()
            || !end_time.is_finite()
            || !dt.is_finite()
            || dt <= 0.0
            || start_time >= end_time
        {
            return false;
        }
        let mut heading: Option<f64> = None;
        let mut position = pos_traj.eval_t(start_time);
        let mut velocity = vel_traj.eval_t(start_time);
        let mut time = start_time;
        while time < end_time {
            let next_time = (time + dt).min(end_time);
            let next_pos = pos_traj.eval_t(next_time);
            let next_vel = vel_traj.eval_t(next_time);
            if self.trajectory_prediction_intersects(
                position,
                velocity,
                next_pos,
                next_vel,
                time - start_time,
                next_time - start_time,
                Some(&mut heading),
            ) {
                return true;
            }
            position = next_pos;
            velocity = next_vel;
            let stepped = time + dt;
            if stepped <= time {
                break;
            }
            time = stepped;
        }
        false
    }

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
        if !self.valid
            || !self.check_obstacle
            || self.predictions.is_empty()
            || !start_ahead_s.is_finite()
            || !end_ahead_s.is_finite()
            || start_ahead_s < 0.0
            || end_ahead_s < start_ahead_s
        {
            return false;
        }
        let heading = |v: [f64; 3], prev_yaw: f64| -> f64 {
            if v[0].hypot(v[1]) <= 0.03 {
                prev_yaw
            } else {
                v[1].atan2(v[0])
            }
        };
        let known_yaw = match previous_heading.as_deref() {
            Some(Some(y)) => *y,
            _ => self.robot_yaw,
        };
        let start_yaw = if start_ahead_s <= 1e-9 && self.at_robot_position(start) {
            self.robot_yaw
        } else {
            heading(velocity, known_yaw)
        };
        let end_yaw = heading(end_velocity, start_yaw);
        if let Some(prev) = previous_heading {
            *prev = Some(self.body_headings.last().copied().unwrap_or(end_yaw));
        }
        self.timed_prediction_intersects(
            start,
            start_yaw,
            end,
            end_yaw,
            start_ahead_s,
            end_ahead_s,
            true,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn braking_occupancy_cached(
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
        mut part_surface_cache: Option<&mut [Option<LtNavTerrainSurface>]>,
    ) -> i32 {
        if !vx.is_finite()
            || !vy.is_finite()
            || !wz.is_finite()
            || !body_yaw.is_finite()
            || !reaction_s.is_finite()
            || reaction_s < 0.0
            || !linear_decel.is_finite()
            || linear_decel <= 0.0
            || !yaw_decel.is_finite()
            || yaw_decel <= 0.0
            || !self.valid
        {
            return -1;
        }
        let speed = vx.hypot(vy);
        if let Some(body) = self.body.as_ref() {
            if speed == 0.0 && wz == 0.0 && self.predictions.is_empty() {
                return self.body_pose_occupancy_impl(
                    bits,
                    body,
                    body_pos,
                    body_yaw,
                    body.margin_m,
                    body.horizontal_margin_m,
                    0.0,
                    &[],
                    None,
                    part_surface_cache,
                );
            }
        }
        let stop_time = (speed / linear_decel).max(wz.abs() / yaw_decel);
        let duration = reaction_s + stop_time;
        let effective_duration = reaction_s + 0.5 * stop_time;
        let swept_length = (speed + self.cylinder_offset * wz.abs()) * effective_duration;

        let res = self.effective_resolution();
        let mut braking_surface: Option<LtNavTerrainSurface> = None;
        let mut braking_origin_height = 0.0_f64;
        if let (Some(body), Some(terrain)) = (self.body.as_ref(), self.terrain.as_deref()) {
            let body_in_grid = self.to_grid_point(body_pos);
            let current = LtNavPose {
                position: LtNavVec3 {
                    x: body_in_grid[0],
                    y: body_in_grid[1],
                    z: body_in_grid[2],
                },
                yaw: body_yaw + self.grid_from_planning_yaw,
            };
            let nom_z = body::nominal_ground_height(&body.parts, &current);
            braking_surface = terrain.fit_surface(
                LtNavVec3 {
                    x: body_in_grid[0],
                    y: body_in_grid[1],
                    z: nom_z,
                },
                res + 0.03,
                2.0 * res,
                false,
            );
            if let Some(surf) = braking_surface.as_ref() {
                braking_origin_height =
                    body::terrain_surface_height_at(surf, body_in_grid[0], body_in_grid[1]);
            }
        }

        let body_point_speed = if let Some(body) = self.body.as_ref() {
            let slope = match braking_surface.as_ref() {
                Some(surf) => surf.normal.x.hypot(surf.normal.y) / surf.normal.z,
                None => 0.0,
            };
            speed * (1.0_f64).hypot(slope) + body.sweep_radius * wz.abs()
        } else {
            0.0
        };

        let spatial_sampling = self.body.is_some() && self.predictions.is_empty();
        let sampling_distance = if self.body.is_some() {
            body_point_speed * if spatial_sampling { effective_duration } else { duration }
        } else {
            swept_length
        };
        let sampling_spacing = if self.body.is_some() {
            BODY_SWEEP_SPACING_M.min(0.25 * res)
        } else {
            0.5 * res
        };
        let samples = 1.max(
            (sampling_distance / sampling_spacing)
                .max(wz.abs() * effective_duration / 0.05)
                .max(if spatial_sampling { 0.0 } else { duration / 0.01 })
                .ceil() as i32,
        );

        let body_cos = body_yaw.cos();
        let body_sin = body_yaw.sin();
        let pose_at = |time: f64| -> ([f64; 3], f64) {
            let angle = wz * time;
            let (mut x, mut y) = (vx * time, vy * time);
            if wz.abs() > 1e-6 {
                x = (vx * angle.sin() + vy * (angle.cos() - 1.0)) / wz;
                y = (vx * (1.0 - angle.cos()) + vy * angle.sin()) / wz;
            }
            let mut pred_pos = [
                body_pos[0] + body_cos * x - body_sin * y,
                body_pos[1] + body_sin * x + body_cos * y,
                body_pos[2],
            ];
            if let Some(surf) = braking_surface.as_ref() {
                let grid_x = self.grid_from_planning_translation[0]
                    + self.grid_from_planning_cos * pred_pos[0]
                    - self.grid_from_planning_sin * pred_pos[1];
                let grid_y = self.grid_from_planning_translation[1]
                    + self.grid_from_planning_sin * pred_pos[0]
                    + self.grid_from_planning_cos * pred_pos[1];
                pred_pos[2] +=
                    body::terrain_surface_height_at(surf, grid_x, grid_y) - braking_origin_height;
            }
            (pred_pos, body_yaw + angle)
        };

        if let Some(body) = self.body.as_ref() {
            let start_state = self.body_pose_occupancy_impl(
                bits,
                body,
                body_pos,
                body_yaw,
                body.margin_m,
                body.horizontal_margin_m,
                0.0,
                &[],
                None,
                part_surface_cache.as_deref_mut(),
            );
            if start_state != 0 {
                return start_state;
            }
            let (end_pos, end_yaw) = pose_at(effective_duration);
            let end_state = self.body_pose_occupancy_impl(
                bits,
                body,
                end_pos,
                end_yaw,
                body.margin_m,
                body.horizontal_margin_m,
                0.0,
                &[],
                None,
                part_surface_cache.as_deref_mut(),
            );
            if end_state != 0 {
                return end_state;
            }
        }

        let mut prev_pos = body_pos;
        let mut prev_yaw = body_yaw;
        let mut prev_time = 0.0_f64;
        let mut prev_effective_time = 0.0_f64;
        for i in 1..=samples {
            let elapsed = duration * (i as f64) / (samples as f64);
            let braking = 0.0_f64.max(elapsed - reaction_s);
            let time = if spatial_sampling {
                effective_duration * (i as f64) / (samples as f64)
            } else if stop_time > 0.0 {
                elapsed - 0.5 * braking * braking / stop_time
            } else {
                elapsed
            };
            let (next_pos, next_yaw) = pose_at(time);
            if self.timed_prediction_intersects(
                prev_pos, prev_yaw, next_pos, next_yaw, prev_time, elapsed, false,
            ) {
                return 1;
            }
            let occupied = if let Some(body) = self.body.as_ref() {
                let padding = if spatial_sampling {
                    0.5 * sampling_distance / (samples as f64)
                } else {
                    0.5 * body_point_speed * (time - prev_effective_time)
                };
                let (mid_pos, mid_yaw) = pose_at(0.5 * (time + prev_effective_time));
                self.body_pose_occupancy_impl(
                    bits,
                    body,
                    mid_pos,
                    mid_yaw,
                    body.margin_m,
                    body.horizontal_margin_m,
                    padding,
                    &[],
                    None,
                    part_surface_cache.as_deref_mut(),
                )
            } else {
                self.measured_segment_occupancy(bits, prev_pos, prev_yaw, next_pos, next_yaw, false)
            };
            if occupied != 0 {
                return occupied;
            }
            prev_pos = next_pos;
            prev_yaw = next_yaw;
            prev_time = elapsed;
            prev_effective_time = time;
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
        let mut cache_storage = match (self.body.as_ref(), self.terrain.as_ref()) {
            (Some(body), Some(_)) => Some(PartSurfaceCache::new(body.parts.len())),
            _ => None,
        };
        self.braking_occupancy_cached(
            bits,
            body_pos,
            body_yaw,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
            cache_storage.as_mut().map(PartSurfaceCache::as_mut_slice),
        )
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
        let mut cache_storage = match (self.body.as_ref(), self.terrain.as_ref()) {
            (Some(body), Some(_)) => Some(PartSurfaceCache::new(body.parts.len())),
            _ => None,
        };
        if self.braking_occupancy_cached(
            bits,
            body_pos,
            body_yaw,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
            cache_storage.as_mut().map(PartSurfaceCache::as_mut_slice),
        ) == 0
        {
            return 1.0;
        }
        if self.braking_occupancy_cached(
            bits,
            body_pos,
            body_yaw,
            0.0,
            0.0,
            0.0,
            reaction_s,
            linear_decel,
            yaw_decel,
            cache_storage.as_mut().map(PartSurfaceCache::as_mut_slice),
        ) != 0
        {
            return 0.0;
        }
        let mut safe = 0.0;
        let mut blocked = 1.0;
        for _ in 0..8 {
            let scale = 0.5 * (safe + blocked);
            if self.braking_occupancy_cached(
                bits,
                body_pos,
                body_yaw,
                vx * scale,
                vy * scale,
                wz * scale,
                reaction_s,
                linear_decel,
                yaw_decel,
                cache_storage.as_mut().map(PartSurfaceCache::as_mut_slice),
            ) == 0
            {
                safe = scale;
            } else {
                blocked = scale;
            }
        }
        safe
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
        if !vx.is_finite()
            || !vy.is_finite()
            || !wz.is_finite()
            || !body_yaw.is_finite()
            || !pitch.is_finite()
            || !finite_vec3(body_pos)
            || !reaction_s.is_finite()
            || reaction_s < 0.0
            || !linear_decel.is_finite()
            || linear_decel <= 0.0
            || !yaw_decel.is_finite()
            || yaw_decel <= 0.0
            || !self.valid
        {
            return -1;
        }
        if pitch.abs() <= 0.08 || self.body.is_some() {
            return self.braking_occupancy(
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

        let z_half_delta = self.cylinder_offset * pitch.sin();
        let follow_z = support_height_m.is_finite() && support_height_m > 0.05;
        let (body_sin, body_cos) = body_yaw.sin_cos();
        let start_occ = self.cylinder_occupancy_pitched(
            bits,
            body_pos,
            body_yaw,
            body_cos,
            body_sin,
            z_half_delta,
        );
        if start_occ != 0 {
            return start_occ;
        }

        let speed = vx.hypot(vy);
        let stop_time = (speed / linear_decel).max(wz.abs() / yaw_decel);
        let duration = reaction_s + stop_time;
        let effective_duration = reaction_s + 0.5 * stop_time;
        let swept_length = (speed + self.cylinder_offset * wz.abs()) * effective_duration;
        let res = self.effective_resolution();
        let sampling_spacing = (0.5 * res).max(1e-3);
        let samples = 1.max(
            (swept_length / sampling_spacing)
                .max(wz.abs() * effective_duration / 0.05)
                .max(duration / 0.01)
                .ceil() as i32,
        );

        let xy_yaw_at = |time: f64| -> (f64, f64, f64) {
            let angle = wz * time;
            let (mut x, mut y) = (vx * time, vy * time);
            if wz.abs() > 1e-6 {
                x = (vx * angle.sin() + vy * (angle.cos() - 1.0)) / wz;
                y = (vx * (1.0 - angle.cos()) + vy * angle.sin()) / wz;
            }
            (
                body_pos[0] + body_cos * x - body_sin * y,
                body_pos[1] + body_sin * x + body_cos * y,
                body_yaw + angle,
            )
        };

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
            let (nx, ny, next_yaw) = xy_yaw_at(time);
            let step_xy = (nx - prev_pos[0]).hypot(ny - prev_pos[1]);
            let nz = if follow_z && step_xy > 1e-6 {
                let max_dz = (step_xy * 0.78 + 0.08).min(0.28);
                self.follow_surface_z(bits, nx, ny, prev_pos[2], support_height_m, max_dz)
            } else {
                prev_pos[2]
            };
            let next_pos = [nx, ny, nz];
            if self.timed_prediction_intersects(
                prev_pos, prev_yaw, next_pos, next_yaw, prev_time, elapsed, false,
            ) {
                return 1;
            }
            let (ns, nc) = next_yaw.sin_cos();
            let occupied =
                self.cylinder_occupancy_pitched(bits, next_pos, next_yaw, nc, ns, z_half_delta);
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
        if !pitch.is_finite() {
            return 0.0;
        }
        if pitch.abs() <= 0.08 || self.body.is_some() {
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
        if self.braking_occupancy_pitched(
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
        ) == 0
        {
            return 1.0;
        }
        if self.braking_occupancy_pitched(
            bits,
            body_pos,
            body_yaw,
            pitch,
            support_height_m,
            0.0,
            0.0,
            0.0,
            reaction_s,
            linear_decel,
            yaw_decel,
        ) != 0
        {
            return 0.0;
        }
        let mut safe = 0.0;
        let mut blocked = 1.0;
        for _ in 0..8 {
            let scale = 0.5 * (safe + blocked);
            if self.braking_occupancy_pitched(
                bits,
                body_pos,
                body_yaw,
                pitch,
                support_height_m,
                vx * scale,
                vy * scale,
                wz * scale,
                reaction_s,
                linear_decel,
                yaw_decel,
            ) == 0
            {
                safe = scale;
            } else {
                blocked = scale;
            }
        }
        safe
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    fn set_bit(buf: &mut [u8], sx: usize, sy: usize, x: usize, y: usize, z: usize) {
        let idx = (z * sy + y) * sx + x;
        buf[idx >> 3] |= 1u8 << (idx & 7);
    }

    fn make_cfg(sx: i32, sy: i32, sz: i32, res: f64) -> LtScanGridConfig {
        LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 1,
            configured_resolution: res,
            cylinder_offset: 0.18,
            cylinder_radius: 0.40,
            clearance_below: 0.25,
            clearance_above: 0.35,
            heading_align_threshold_rad: 0.8,
            max_departure_yaw_rate_rad_s: 1.0,
            heading_sweep_padding: 0.0,
            robot_yaw: 0.0,
            robot_pos: [0.0, 0.0, 0.5],
            prediction_age_s: 0.0,
            prediction_horizon_s: 1.0,
            size_x: sx,
            size_y: sy,
            size_z: sz,
            resolution: res,
            aabb_min: [-2.0, -2.0, 0.0],
            aabb_max: [
                -2.0 + (sx as f64) * res,
                -2.0 + (sy as f64) * res,
                (sz as f64) * res,
            ],
            grid_from_planning_translation: [0.0, 0.0, 0.0],
            grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0,
            grid_from_planning_sin: 0.0,
            inflated_bits: std::ptr::null(),
            inflated_bytes: 0,
            measured_bits: std::ptr::null(),
            measured_bytes: 0,
            body_headings: std::ptr::null(),
            body_headings_count: 0,
            no_go_boxes: std::ptr::null(),
            no_go_count: 0,
            predictions: std::ptr::null(),
            prediction_count: 0,
        }
    }

    fn make_test_grid(
        sx: i32,
        sy: i32,
        sz: i32,
        res: f64,
        no_go: &[LtScanNoGoBox],
        preds: &[LtScanPrediction],
        body: Option<ScanBody>,
        terrain: Option<Arc<NavTerrain>>,
    ) -> ScanGrid {
        let cfg = make_cfg(sx, sy, sz, res);
        ScanGrid::from_parts(
            &cfg,
            Vec::new(),
            no_go.to_vec(),
            preds.to_vec(),
            body,
            terrain,
        )
    }

    // Twin-cylinder occupancy and DDA segment traversal.
    #[test]
    fn twin_cylinder() {
        let (sx, sy, sz) = (40usize, 40usize, 20usize);
        let bytes = (sx * sy * sz + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        set_bit(&mut inf, sx, sy, 30, 20, 5);

        let grid = make_test_grid(40, 40, 20, 0.1, &[], &[], None, None);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        assert_eq!(grid.cylinder_occupancy(bits, [0.0, 0.0, 0.55], 0.0), 0);
        assert_eq!(grid.cylinder_occupancy(bits, [0.87, 0.05, 0.55], 0.0), 1);
        assert_eq!(grid.cylinder_occupancy(bits, [10.0, 0.0, 0.55], 0.0), -1);
        assert_eq!(
            grid.trajectory_occupancy(
                bits,
                [0.2, 0.05, 0.55],
                [1.0, 0.0, 0.0],
                [1.4, 0.05, 0.55],
                [1.0, 0.0, 0.0],
                0.0,
                1.2,
                true,
                None,
                None,
            ),
            1
        );
    }

    // Measured clearance, hit lookup, and boundary departure.
    #[test]
    fn measured_clearance() {
        let (sx, sy, sz) = (40usize, 40usize, 20usize);
        let bytes = (sx * sy * sz + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        for x in 15..28 {
            set_bit(&mut meas, sx, sy, x, 15, 5);
            set_bit(&mut meas, sx, sy, x, 25, 5);
            set_bit(&mut inf, sx, sy, x, 20, 5);
        }
        let grid = make_test_grid(40, 40, 20, 0.1, &[], &[], None, None);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let mut hits = [LtScanClearanceSample::default(); 4];
        let n = grid.measured_clearance_hits(bits, [0.0, 0.05, 0.55], 0.0, 0.30, &mut hits);
        assert_eq!(n, 4);
        assert!(hits[0].normal_y.abs() > 0.9);
        assert!(hits[1].normal_y * hits[0].normal_y < 0.0);

        let mut dep = LtScanClearanceDeparture {
            can_start: 1,
            ..Default::default()
        };
        let state = grid.trajectory_occupancy(
            bits,
            [0.0, 0.05, 0.55],
            [0.5, 0.0, 0.0],
            [0.2, 0.05, 0.55],
            [0.5, 0.0, 0.0],
            0.0,
            0.4,
            false,
            None,
            Some(&mut dep),
        );
        assert_eq!(state, 0);
        assert_eq!(dep.started, 1);
    }

    // No-go regions, predictions, boundary departure, and braking scale.
    #[test]
    fn no_go_braking() {
        let (sx, sy, sz) = (40usize, 40usize, 20usize);
        let bytes = (sx * sy * sz + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        set_bit(&mut inf, sx, sy, 21, 20, 5);
        set_bit(&mut inf, sx, sy, 30, 20, 5);

        let no_go = [LtScanNoGoBox {
            min: [-1.5, 1.0, 0.0],
            max: [1.5, 1.8, 1.2],
        }];
        let preds = [LtScanPrediction {
            start_x: 0.5,
            start_y: -1.2,
            end_x: 0.5,
            end_y: 0.2,
            radius: 0.55,
            min_z: 0.1,
            max_z: 1.0,
        }];
        let grid = make_test_grid(40, 40, 20, 0.1, &no_go, &preds, None, None);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };

        assert_eq!(grid.cylinder_occupancy(bits, [0.0, 0.8, 0.55], 0.0), 1);
        let mut hits = [LtScanClearanceSample::default(); 4];
        let nh = grid.measured_clearance_hits(bits, [0.0, 0.5, 0.55], 0.0, 0.30, &mut hits);
        assert!(nh >= 1);
        assert!(hits[0].normal_y < -0.9);

        let mut prev_yaw = None;
        assert!(grid.trajectory_prediction_intersects(
            [0.0, -0.2, 0.55],
            [1.0, 0.0, 0.0],
            [1.0, -0.2, 0.55],
            [1.0, 0.0, 0.0],
            0.0,
            1.0,
            Some(&mut prev_yaw),
        ));
        assert_eq!(prev_yaw, Some(0.0));

        assert!(!grid.boundary_departure_free(
            bits,
            [0.0, 0.05, 0.55],
            std::f64::consts::PI,
            [-0.35, 0.05, 0.55]
        ));

        let grid_static = make_test_grid(40, 40, 20, 0.1, &[], &[], None, None);
        assert!(grid_static.boundary_departure_free(
            bits,
            [0.0, 0.05, 0.55],
            std::f64::consts::PI,
            [-0.35, 0.05, 0.55]
        ));

        let scale = grid_static.braking_scale(
            bits,
            [0.4, 0.05, 0.55],
            0.0,
            2.0,
            0.0,
            0.0,
            0.05,
            2.0,
            2.0,
        );
        assert!(scale > 0.0 && scale < 1.0);
    }

    // Body-mode pose, sweep, departure, braking, and terrain checks with timing.
    #[test]
    fn body_mode_sweep() {
        let (sx, sy, sz) = (80usize, 80usize, 40usize);
        let res = 0.05;
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        // Obstacle voxel at x=0.425 (ix=48), y=0.025 (iy=40), z=0.525 (iz=10)
        set_bit(&mut meas, sx, sy, 48, 40, 10);
        // Floor layer at z=0.025 (iz=0)
        for y in 20..60 {
            for x in 20..60 {
                set_bit(&mut meas, sx, sy, x, y, 0);
            }
        }
        let body_part = LtNavBodyPart {
            center: LtNavVec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            half_size: LtNavVec3 {
                x: 0.30,
                y: 0.15,
                z: 0.10,
            },
            radius_m: 0.0,
            half_length_m: 0.0,
            shape: body::LT_NAV_SHAPE_BOX,
            support_contact: 0,
        };
        let foot = LtNavBodyPart {
            center: LtNavVec3 {
                x: 0.20,
                y: 0.12,
                z: -0.40,
            },
            rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            half_size: LtNavVec3 {
                x: 0.05,
                y: 0.05,
                z: 0.05,
            },
            radius_m: 0.05,
            half_length_m: 0.0,
            shape: body::LT_NAV_SHAPE_SPHERE,
            support_contact: 1,
        };
        let scan_body = ScanBody::new(vec![body_part, foot], 0.02, 0.06).unwrap();
        let grid = make_test_grid(
            sx as i32,
            sy as i32,
            sz as i32,
            res,
            &[],
            &[],
            Some(scan_body),
            None,
        );
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };

        // Free pose with foot resting cleanly above floor voxel z in [0, 0.05] (foot bottom = 0.05)
        assert_eq!(grid.inflated_occupancy(bits, [0.0, 0.0, 0.50], 0.0), 0);
        // Moving into obstacle at x=0.425 collides with body (0.30 + 0.02 + 0.06 = 0.38)
        assert_eq!(grid.inflated_occupancy(bits, [0.05, 0.0, 0.50], 0.0), 1);
        // Boundary departure exiting away from obstacle buffer succeeds
        assert!(grid.boundary_departure_free(bits, [0.05, 0.0, 0.50], 0.0, [-0.25, 0.0, 0.50]));
        // Braking scale slows down instead of hitting x=0.425
        let scale =
            grid.braking_scale(bits, [-0.30, 0.0, 0.50], 0.0, 1.0, 0.0, 0.0, 0.05, 1.0, 1.0);
        assert!(scale > 0.0 && scale < 1.0);

        // Benchmark body-mode pose & braking queries
        let iters = 2_000usize;
        let t0 = Instant::now();
        let mut acc = 0i32;
        for _ in 0..iters {
            acc += grid.inflated_occupancy(bits, [0.0, 0.0, 0.50], 0.0);
        }
        let pose_us = t0.elapsed().as_secs_f64() * 1e6 / (iters as f64);
        assert_eq!(acc, 0);

        let t1 = Instant::now();
        let mut s_sum = 0.0;
        for _ in 0..200 {
            s_sum += grid.braking_scale(bits, [-0.30, 0.0, 0.50], 0.0, 1.0, 0.0, 0.0, 0.05, 1.0, 1.0);
        }
        let brake_us = t1.elapsed().as_secs_f64() * 1e6 / 200.0;
        assert!(s_sum > 0.0);
        println!(
            "[scan_grid body bench] body_pose_occ={pose_us:.2}us, body_braking_scale={brake_us:.2}us"
        );
    }

    struct OwnedBsplinePair {
        pos_ctrl: Vec<f64>,
        pos_cols: usize,
        pos_knots: Vec<f64>,
        vel_ctrl: Vec<f64>,
        vel_cols: usize,
        vel_knots: Vec<f64>,
        interval: f64,
        duration: f64,
    }

    impl OwnedBsplinePair {
        fn build(waypoints: &[[f64; 3]], derivs: &[[f64; 3]; 4], interval: f64) -> Self {
            let pos_cols = waypoints.len() + 2;
            let mut pos_ctrl = vec![0.0_f64; pos_cols * 3];
            assert!(crate::bspline::parameterize_to_bspline_3d(
                interval,
                waypoints,
                derivs,
                &mut pos_ctrl,
            ));
            let pos_deg = 3usize;
            let pos_last = pos_cols + pos_deg;
            let pos_knots: Vec<f64> = (0..=pos_last)
                .map(|i| ((i as isize) - (pos_deg as isize)) as f64 * interval)
                .collect();

            let vel_cols = pos_cols - 1;
            let mut vel_ctrl = vec![0.0_f64; vel_cols * 3];
            crate::bspline::derivative_control_points(
                &pos_ctrl,
                3,
                pos_cols,
                pos_deg,
                &pos_knots,
                &mut vel_ctrl,
            );
            let vel_knots = pos_knots[1..pos_knots.len() - 1].to_vec();
            let duration = pos_knots[pos_last - pos_deg] - pos_knots[pos_deg];
            Self {
                pos_ctrl,
                pos_cols,
                pos_knots,
                vel_ctrl,
                vel_cols,
                vel_knots,
                interval,
                duration,
            }
        }

        fn views(&self) -> (ScanBspline3d<'_>, ScanBspline3d<'_>) {
            let pos = ScanBspline3d {
                controls: &self.pos_ctrl,
                cols: self.pos_cols,
                degree: 3,
                last_knot: self.pos_knots.len() - 1,
                knots: &self.pos_knots,
                uniform_knots: true,
                uniform_step: self.interval,
            };
            let vel = ScanBspline3d {
                controls: &self.vel_ctrl,
                cols: self.vel_cols,
                degree: 2,
                last_knot: self.vel_knots.len() - 1,
                knots: &self.vel_knots,
                uniform_knots: true,
                uniform_step: self.interval,
            };
            (pos, vel)
        }
    }

    // Step-by-step reference mirroring backend.cpp::runFutureCollisionCheck / trajectoryClear.
    #[allow(clippy::too_many_arguments)]
    fn step_by_step_bspline_check(
        grid: &ScanGrid,
        bits: ScanBitmaps<'_>,
        pos: ScanBspline3d<'_>,
        vel: ScanBspline3d<'_>,
        start_time: f64,
        end_time: f64,
        dt: f64,
        two_thirds_time: f64,
        check_two_thirds_stop: bool,
        check_predictions: bool,
        dynamic_emergency_horizon_s: f64,
        mut dep: Option<&mut LtScanClearanceDeparture>,
    ) -> LtScanBsplineCheckResult {
        if start_time >= end_time {
            return LtScanBsplineCheckResult {
                hit_kind: LT_SCAN_TRAJ_HIT_CLEAR,
                hit_time_s: 0.0,
                hit_static_checked: 0,
            };
        }
        let classify = check_predictions && dynamic_emergency_horizon_s >= 0.0;
        let mut heading: Option<f64> = None;
        let mut p = pos.eval_t(start_time);
        let mut v = vel.eval_t(start_time);
        let mut time = start_time;
        while time < end_time {
            if check_two_thirds_stop
                && !dep.as_deref().is_some_and(|d| d.active != 0)
                && time >= two_thirds_time
            {
                break;
            }
            let next_time = (time + dt).min(end_time);
            let np = pos.eval_t(next_time);
            let nv = vel.eval_t(next_time);
            let prev_h = heading;
            let prev_d = dep.as_deref().copied();
            if grid.trajectory_occupancy(
                bits,
                p,
                v,
                np,
                nv,
                time - start_time,
                next_time - start_time,
                check_predictions,
                Some(&mut heading),
                dep.as_deref_mut(),
            ) == 0
            {
                p = np;
                v = nv;
                time += dt;
                continue;
            }
            if !check_predictions {
                return LtScanBsplineCheckResult {
                    hit_kind: LT_SCAN_TRAJ_HIT_STATIC,
                    hit_time_s: time,
                    hit_static_checked: 1,
                };
            }
            if !classify {
                return LtScanBsplineCheckResult {
                    hit_kind: LT_SCAN_TRAJ_HIT_STATIC,
                    hit_time_s: time,
                    hit_static_checked: if grid.predictions.is_empty() { 1 } else { 0 },
                };
            }
            let mut sh = prev_h;
            let mut sd = prev_d;
            let static_blocked = grid.trajectory_occupancy(
                bits,
                p,
                v,
                np,
                nv,
                time - start_time,
                next_time - start_time,
                false,
                Some(&mut sh),
                sd.as_mut(),
            ) != 0;
            if !static_blocked {
                if time - start_time < dynamic_emergency_horizon_s {
                    return LtScanBsplineCheckResult {
                        hit_kind: LT_SCAN_TRAJ_HIT_DYNAMIC,
                        hit_time_s: time,
                        hit_static_checked: 1,
                    };
                }
                heading = sh;
                if let (Some(d_out), Some(s_dep)) = (dep.as_deref_mut(), sd) {
                    *d_out = s_dep;
                }
                p = np;
                v = nv;
                time += dt;
                continue;
            }
            if let (Some(d_out), Some(s_dep)) = (dep.as_deref_mut(), sd) {
                *d_out = s_dep;
            }
            return LtScanBsplineCheckResult {
                hit_kind: LT_SCAN_TRAJ_HIT_STATIC,
                hit_time_s: time,
                hit_static_checked: 1,
            };
        }
        LtScanBsplineCheckResult {
            hit_kind: LT_SCAN_TRAJ_HIT_CLEAR,
            hit_time_s: 0.0,
            hit_static_checked: 0,
        }
    }

    fn assert_dep_eq(a: &LtScanClearanceDeparture, b: &LtScanClearanceDeparture) {
        assert_eq!(a.origin, b.origin);
        assert_eq!(a.current_yaw, b.current_yaw);
        assert_eq!(a.min_clearance_m, b.min_clearance_m);
        assert_eq!(a.max_distance_m, b.max_distance_m);
        assert_eq!(a.preview_yaw, b.preview_yaw);
        assert_eq!(a.has_preview_yaw, b.has_preview_yaw);
        assert_eq!(a.can_start, b.can_start);
        assert_eq!(a.started, b.started);
        assert_eq!(a.active, b.active);
    }

    // Batched B-spline checks match per-sample static, dynamic, and departure results.
    #[test]
    fn batch_bspline() {
        let (sx, sy, sz) = (60usize, 40usize, 20usize);
        let res = 0.1;
        let bytes = (sx * sy * sz + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -2.0, 0.0];
        cfg.aabb_max = [5.0, 2.0, 2.0];
        cfg.robot_pos = [0.0, 0.05, 0.55];

        // 3.0s straight spline from x=0.0 to x=3.0 at 1.0 m/s.
        let waypoints: Vec<[f64; 3]> = (0..=10)
            .map(|i| [0.3 * (i as f64), 0.05, 0.55])
            .collect();
        let derivs = [[1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0; 3], [0.0; 3]];
        let spline = OwnedBsplinePair::build(&waypoints, &derivs, 0.3);
        let (pos_v, vel_v) = spline.views();
        let two_thirds = spline.duration * 2.0 / 3.0;

        // 1. Clear path equivalence.
        let grid_clear = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), Vec::new(), None, None);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let r_batch = grid_clear.check_bspline_trajectory(
            bits, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true, true, 1.0, None,
        );
        let r_ref = step_by_step_bspline_check(
            &grid_clear, bits, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true, true,
            1.0, None,
        );
        assert_eq!(r_batch, r_ref);
        assert_eq!(r_batch.hit_kind, LT_SCAN_TRAJ_HIT_CLEAR);

        // 2. Static obstacle at x=1.55 (ix=25, iy=20, iz=5) -> hit before two_thirds (2.0s).
        set_bit(&mut inf, sx, sy, 25, 20, 5);
        let bits_stat = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let r_batch = grid_clear.check_bspline_trajectory(
            bits_stat, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true, true, 1.0, None,
        );
        let r_ref = step_by_step_bspline_check(
            &grid_clear, bits_stat, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true,
            true, 1.0, None,
        );
        assert_eq!(r_batch, r_ref);
        assert_eq!(r_batch.hit_kind, LT_SCAN_TRAJ_HIT_STATIC);
        assert_eq!(r_batch.hit_static_checked, 1);

        // 3. Dynamic-only hit within 1.0s emergency horizon (x=0.6 at t=0.5s).
        let near_pred = [LtScanPrediction {
            start_x: 0.6,
            start_y: -0.6,
            end_x: 0.6,
            end_y: 0.6,
            radius: 0.45,
            min_z: 0.1,
            max_z: 1.0,
        }];
        let grid_dyn = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), near_pred.to_vec(), None, None);
        let r_batch = grid_dyn.check_bspline_trajectory(
            bits_stat, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true, true, 1.0, None,
        );
        let r_ref = step_by_step_bspline_check(
            &grid_dyn, bits_stat, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true, true,
            1.0, None,
        );
        assert_eq!(r_batch, r_ref);
        assert_eq!(r_batch.hit_kind, LT_SCAN_TRAJ_HIT_DYNAMIC);
        assert_eq!(r_batch.hit_static_checked, 1);
        assert!(r_batch.hit_time_s < 1.0);
        assert!(grid_dyn.bspline_prediction_intersects(pos_v, vel_v, 0.0, 1.0, 0.01));

        // 4. Distant dynamic-only hit at x=1.45 (front cylinder hits at t=1.17s >= 1.0s)
        //    is ignored in future check so scan continues to static hit at x=1.55 (t~1.32s);
        //    trajectoryClear (-1.0) stops early on the dynamic hit.
        let far_pred = [LtScanPrediction {
            start_x: 1.45,
            start_y: 0.05,
            end_x: 1.45,
            end_y: 0.05,
            radius: 0.10,
            min_z: 0.1,
            max_z: 1.0,
        }];
        let grid_far = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), far_pred.to_vec(), None, None);
        let r_future_batch = grid_far.check_bspline_trajectory(
            bits_stat, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true, true, 1.0, None,
        );
        let r_future_ref = step_by_step_bspline_check(
            &grid_far, bits_stat, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true, true,
            1.0, None,
        );
        assert_eq!(r_future_batch, r_future_ref);
        assert_eq!(r_future_batch.hit_kind, LT_SCAN_TRAJ_HIT_STATIC);
        assert!(r_future_batch.hit_time_s > 1.25);

        let r_clear_batch = grid_far.check_bspline_trajectory(
            bits_stat, pos_v, vel_v, 0.0, spline.duration, 0.01, 0.0, false, true, -1.0, None,
        );
        let r_clear_ref = step_by_step_bspline_check(
            &grid_far, bits_stat, pos_v, vel_v, 0.0, spline.duration, 0.01, 0.0, false, true, -1.0,
            None,
        );
        assert_eq!(r_clear_batch, r_clear_ref);
        assert_eq!(r_clear_batch.hit_kind, LT_SCAN_TRAJ_HIT_STATIC);
        assert_eq!(r_clear_batch.hit_static_checked, 0);
        assert!(r_clear_batch.hit_time_s < r_future_batch.hit_time_s);

        // 5. Clearance departure equivalence (inflated buffer cleared by measured corridor;
        //    rear cylinder exits ix=12 (x=0.30) at x_center=0.48 < max_distance_m=0.78).
        inf.fill(0);
        meas.fill(0);
        for x in 8..16 {
            set_bit(&mut meas, sx, sy, x, 15, 5);
            set_bit(&mut meas, sx, sy, x, 25, 5);
        }
        for x in 8..13 {
            set_bit(&mut inf, sx, sy, x, 20, 5);
        }
        let bits_dep = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let mut dep_batch = LtScanClearanceDeparture {
            can_start: 1,
            ..Default::default()
        };
        let mut dep_ref = dep_batch;
        let r_dep_batch = grid_clear.check_bspline_trajectory(
            bits_dep,
            pos_v,
            vel_v,
            0.0,
            spline.duration,
            0.01,
            two_thirds,
            true,
            true,
            1.0,
            Some(&mut dep_batch),
        );
        let r_dep_ref = step_by_step_bspline_check(
            &grid_clear,
            bits_dep,
            pos_v,
            vel_v,
            0.0,
            spline.duration,
            0.01,
            two_thirds,
            true,
            true,
            1.0,
            Some(&mut dep_ref),
        );
        assert_eq!(r_dep_batch, r_dep_ref);
        assert_eq!(r_dep_batch.hit_kind, LT_SCAN_TRAJ_HIT_CLEAR);
        assert_eq!(dep_batch.started, 0);
        assert_eq!(dep_batch.active, 0);
        assert_dep_eq(&dep_batch, &dep_ref);

        // 5b. Short horizon where departure stays active past two_thirds_time.
        let mut dep_active_batch = LtScanClearanceDeparture {
            can_start: 1,
            ..Default::default()
        };
        let mut dep_active_ref = dep_active_batch;
        let short_end = 0.40;
        let short_two_thirds = short_end * 2.0 / 3.0;
        let r_act_batch = grid_clear.check_bspline_trajectory(
            bits_dep,
            pos_v,
            vel_v,
            0.0,
            short_end,
            0.01,
            short_two_thirds,
            true,
            true,
            1.0,
            Some(&mut dep_active_batch),
        );
        let r_act_ref = step_by_step_bspline_check(
            &grid_clear,
            bits_dep,
            pos_v,
            vel_v,
            0.0,
            short_end,
            0.01,
            short_two_thirds,
            true,
            true,
            1.0,
            Some(&mut dep_active_ref),
        );
        assert_eq!(r_act_batch, r_act_ref);
        assert_eq!(r_act_batch.hit_kind, LT_SCAN_TRAJ_HIT_CLEAR);
        assert_eq!(dep_active_batch.active, 1);
        assert_dep_eq(&dep_active_batch, &dep_active_ref);

        // 6. Fixed body_headings alignment check at start_ahead_s == 0 (blocked turn at robot pos).
        inf.fill(0);
        // Obstacle just to the robot's +Y side so rotating from 0 to pi/2 collides at robot_pos.
        set_bit(&mut inf, sx, sy, 10, 22, 5);
        let bits_align = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let headings = vec![0.0, 0.5, std::f64::consts::FRAC_PI_2];
        let grid_heading =
            ScanGrid::from_parts(&cfg, headings, Vec::new(), Vec::new(), None, None);
        let r_h_batch = grid_heading.check_bspline_trajectory(
            bits_align, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true, true, 1.0,
            None,
        );
        let r_h_ref = step_by_step_bspline_check(
            &grid_heading, bits_align, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true,
            true, 1.0, None,
        );
        assert_eq!(r_h_batch, r_h_ref);
        assert_eq!(r_h_batch.hit_kind, LT_SCAN_TRAJ_HIT_STATIC);
        assert_eq!(r_h_batch.hit_time_s, 0.0);
    }

    // Batched B-spline body checks on sloped terrain, with timing.
    #[test]
    fn batch_bspline_slope() {
        let (sx, sy, sz) = (100usize, 60usize, 40usize);
        let res = 0.05;
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.5, 0.0];
        cfg.aabb_max = [4.0, 1.5, 2.0];
        cfg.robot_pos = [0.0, 0.0, 0.55];

        // Build a 10-degree sloped ramp along +X: z_ground(x) = 0.15 + 0.175 * x.
        let slope = 0.175_f64;
        let z0_base = 0.15_f64;
        let mut terrain_boxes = Vec::new();
        for ix in 4..92 {
            let x = cfg.aabb_min[0] + ((ix as f64) + 0.5) * res;
            let gz = z0_base + slope * x;
            let iz = ((gz - cfg.aabb_min[2]) / res).floor() as usize;
            if iz >= sz {
                continue;
            }
            for iy in 12..48 {
                let y = cfg.aabb_min[1] + ((iy as f64) + 0.5) * res;
                set_bit(&mut meas, sx, sy, ix, iy, iz);
                terrain_boxes.push(LtNavAabb {
                    center: LtNavVec3 { x, y, z: gz },
                    half_size: LtNavVec3 {
                        x: 0.015,
                        y: 0.015,
                        z: 0.001,
                    },
                });
            }
        }
        let terrain = Arc::new(NavTerrain::from_hit_bounds(&terrain_boxes, res).unwrap());

        let torso = LtNavBodyPart {
            center: LtNavVec3 { x: 0.0, y: 0.0, z: 0.0 },
            rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            half_size: LtNavVec3 { x: 0.28, y: 0.14, z: 0.08 },
            radius_m: 0.0,
            half_length_m: 0.0,
            shape: body::LT_NAV_SHAPE_BOX,
            support_contact: 0,
        };
        let mut parts = vec![torso];
        for &(fx, fy) in &[(0.18, 0.11), (0.18, -0.11), (-0.18, 0.11), (-0.18, -0.11)] {
            parts.push(LtNavBodyPart {
                center: LtNavVec3 { x: fx, y: fy, z: -0.35 },
                rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                half_size: LtNavVec3 { x: 0.04, y: 0.04, z: 0.04 },
                radius_m: 0.04,
                half_length_m: 0.0,
                shape: body::LT_NAV_SHAPE_SPHERE,
                support_contact: 1,
            });
        }
        let scan_body = ScanBody::new(parts.clone(), 0.02, 0.04).unwrap();

        // Spline climbing the ramp cleanly: base at z_ground(x) + 0.44 puts front foot
        // bottom (fx=+0.18, r=0.04) ~1.8 cm above z_ground(x+0.18) while padded foot
        // overlaps the sloped ground voxels and relies on terrain plane refinement.
        let waypoints: Vec<[f64; 3]> = (0..=10)
            .map(|i| {
                let x = 0.25 * (i as f64);
                [x, 0.0, z0_base + slope * x + 0.44]
            })
            .collect();
        let derivs = [
            [1.0, 0.0, slope],
            [1.0, 0.0, slope],
            [0.0; 3],
            [0.0; 3],
        ];
        let spline = OwnedBsplinePair::build(&waypoints, &derivs, 0.25);
        let (pos_v, vel_v) = spline.views();

        let grid = ScanGrid::from_parts(
            &cfg,
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Some(scan_body),
            Some(Arc::clone(&terrain)),
        );
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let r_batch = grid.check_bspline_trajectory(
            bits, pos_v, vel_v, 0.0, spline.duration, 0.01, 0.0, false, true, 1.0, None,
        );
        let r_ref = step_by_step_bspline_check(
            &grid, bits, pos_v, vel_v, 0.0, spline.duration, 0.01, 0.0, false, true, 1.0, None,
        );
        assert_eq!(r_batch, r_ref);
        assert_eq!(r_batch.hit_kind, LT_SCAN_TRAJ_HIT_CLEAR);

        // Add a step obstacle protruding on the ramp at x=1.525 (ix=50, iy=30) -> both must detect identically.
        let mut meas_step = meas.clone();
        let step_z = z0_base + slope * 1.525 + 0.15;
        let step_iz = ((step_z - cfg.aabb_min[2]) / res).floor() as usize;
        set_bit(&mut meas_step, sx, sy, 50, 30, step_iz);
        let bits_step = ScanBitmaps {
            inflated: &inf,
            measured: &meas_step,
        };
        let r_step_batch = grid.check_bspline_trajectory(
            bits_step, pos_v, vel_v, 0.0, spline.duration, 0.01, 0.0, false, true, 1.0, None,
        );
        let r_step_ref = step_by_step_bspline_check(
            &grid, bits_step, pos_v, vel_v, 0.0, spline.duration, 0.01, 0.0, false, true, 1.0,
            None,
        );
        assert_eq!(r_step_batch, r_step_ref);
        assert_eq!(r_step_batch.hit_kind, LT_SCAN_TRAJ_HIT_STATIC);

        // Exercise >16 parts heap fallback path in PartSurfaceCache.
        let mut many_parts = parts;
        while many_parts.len() < 18 {
            many_parts.push(torso);
        }
        let big_body = ScanBody::new(many_parts, 0.02, 0.04).unwrap();
        let grid_big = ScanGrid::from_parts(
            &cfg,
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Some(big_body),
            Some(terrain),
        );
        assert_eq!(
            grid_big
                .check_bspline_trajectory(
                    bits, pos_v, vel_v, 0.0, spline.duration, 0.01, 0.0, false, true, 1.0, None
                )
                .hit_kind,
            LT_SCAN_TRAJ_HIT_CLEAR
        );
        assert_eq!(
            grid_big
                .check_bspline_trajectory(
                    bits_step, pos_v, vel_v, 0.0, spline.duration, 0.01, 0.0, false, true, 1.0,
                    None
                )
                .hit_kind,
            LT_SCAN_TRAJ_HIT_STATIC
        );

        // Release timing comparison (flat body+terrain trajectory, 250 steps).
        let mut meas_flat = vec![0u8; bytes];
        let mut flat_boxes = Vec::new();
        for ix in 4..92 {
            let x = cfg.aabb_min[0] + ((ix as f64) + 0.5) * res;
            for iy in 12..48 {
                let y = cfg.aabb_min[1] + ((iy as f64) + 0.5) * res;
                set_bit(&mut meas_flat, sx, sy, ix, iy, 2);
                flat_boxes.push(LtNavAabb {
                    center: LtNavVec3 { x, y, z: 0.125 },
                    half_size: LtNavVec3 {
                        x: 0.015,
                        y: 0.015,
                        z: 0.001,
                    },
                });
            }
        }
        let flat_terrain = Arc::new(NavTerrain::from_hit_bounds(&flat_boxes, res).unwrap());
        let flat_body = ScanBody::new(
            vec![
                torso,
                LtNavBodyPart {
                    center: LtNavVec3 { x: 0.18, y: 0.11, z: -0.35 },
                    rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                    half_size: LtNavVec3 { x: 0.04, y: 0.04, z: 0.04 },
                    radius_m: 0.04,
                    half_length_m: 0.0,
                    shape: body::LT_NAV_SHAPE_SPHERE,
                    support_contact: 1,
                },
            ],
            0.02,
            0.04,
        )
        .unwrap();
        let flat_grid = ScanGrid::from_parts(
            &cfg,
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Some(flat_body),
            Some(flat_terrain),
        );
        let flat_wp: Vec<[f64; 3]> = (0..=10).map(|i| [0.25 * (i as f64), 0.0, 0.55]).collect();
        let flat_derivs = [[1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0; 3], [0.0; 3]];
        let flat_spline = OwnedBsplinePair::build(&flat_wp, &flat_derivs, 0.25);
        let (fp, fv) = flat_spline.views();
        let bits_flat = ScanBitmaps {
            inflated: &inf,
            measured: &meas_flat,
        };
        // Interleaved median-of-5 release timing comparison (flat body+terrain, 250 steps).
        let iters = 40usize;
        let mut ref_samples = [0.0_f64; 5];
        let mut batch_samples = [0.0_f64; 5];
        for round in 0..5 {
            let t0 = Instant::now();
            for _ in 0..iters {
                assert_eq!(
                    step_by_step_bspline_check(
                        &flat_grid,
                        bits_flat,
                        fp,
                        fv,
                        0.0,
                        flat_spline.duration,
                        0.01,
                        0.0,
                        false,
                        true,
                        1.0,
                        None,
                    )
                    .hit_kind,
                    LT_SCAN_TRAJ_HIT_CLEAR
                );
            }
            ref_samples[round] = t0.elapsed().as_secs_f64() * 1e6 / (iters as f64);

            let t1 = Instant::now();
            for _ in 0..iters {
                assert_eq!(
                    flat_grid
                        .check_bspline_trajectory(
                            bits_flat,
                            fp,
                            fv,
                            0.0,
                            flat_spline.duration,
                            0.01,
                            0.0,
                            false,
                            true,
                            1.0,
                            None,
                        )
                        .hit_kind,
                    LT_SCAN_TRAJ_HIT_CLEAR
                );
            }
            batch_samples[round] = t1.elapsed().as_secs_f64() * 1e6 / (iters as f64);
        }
        ref_samples.sort_by(|a, b| a.partial_cmp(b).unwrap());
        batch_samples.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let ref_us = ref_samples[2];
        let batch_us = batch_samples[2];
        println!(
            "[scan_grid batch bench] step_by_step={ref_us:.1}us, batch={batch_us:.1}us, speedup={:.2}x",
            ref_us / batch_us.max(1e-6)
        );
    }

    // Updating dynamic state keeps the static band cache.
    #[test]
    fn band_cache() {
        let (sx, sy, sz) = (40usize, 40usize, 20usize);
        let bytes = (sx * sy * sz + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        for x in 15..28 {
            set_bit(&mut meas, sx, sy, x, 15, 5);
            set_bit(&mut meas, sx, sy, x, 25, 5);
            set_bit(&mut inf, sx, sy, x, 20, 5);
        }
        let mut grid = make_test_grid(40, 40, 20, 0.1, &[], &[], None, None);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        assert_eq!(grid.band_cache_valid_count(), 0);
        let mut hits = [LtScanClearanceSample::default(); 4];
        let n_before = grid.measured_clearance_hits(bits, [0.0, 0.05, 0.55], 0.0, 0.30, &mut hits);
        assert_eq!(n_before, 4);
        let cached_before = grid.band_cache_valid_count();
        assert!(cached_before >= 1);

        let waypoints: Vec<[f64; 3]> = (0..=5).map(|i| [0.2 * (i as f64), 0.05, 0.55]).collect();
        let derivs = [[1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0; 3], [0.0; 3]];
        let spline = OwnedBsplinePair::build(&waypoints, &derivs, 0.2);
        let (pos_v, vel_v) = spline.views();
        assert!(!grid.bspline_prediction_intersects(pos_v, vel_v, 0.0, spline.duration, 0.01));

        // Update robot pose, disable boundary departure, and inject a dynamic prediction in-place.
        let preds = [LtScanPrediction {
            start_x: 0.4,
            start_y: 0.05,
            end_x: 0.4,
            end_y: 0.05,
            radius: 0.35,
            min_z: 0.1,
            max_z: 1.0,
        }];
        grid.update_dynamic_state([0.25, -0.1, 0.55], 0.75, false, 0.05, 1.5, &preds);

        // Band cache must remain populated and clearance queries unchanged.
        assert_eq!(grid.band_cache_valid_count(), cached_before);
        let mut hits_after = [LtScanClearanceSample::default(); 4];
        assert_eq!(
            grid.measured_clearance_hits(bits, [0.0, 0.05, 0.55], 0.0, 0.30, &mut hits_after),
            n_before
        );
        assert_eq!(hits_after, hits);

        // Dynamic fields took effect immediately.
        assert!(grid.at_robot_position([0.25, -0.1, 0.55]));
        assert_eq!(grid.robot_yaw(), 0.75);
        assert!(!grid.allow_boundary_departure());
        assert!(grid.begin_clearance_departure(bits, [0.0, 0.05, 0.55], 0.0, 0.0, false, None).is_none());
        assert!(grid.bspline_prediction_intersects(pos_v, vel_v, 0.0, spline.duration, 0.01));

        // Clearing predictions restores clear prediction query without losing band_cache.
        grid.update_dynamic_state([0.0, 0.05, 0.55], 0.0, true, 0.0, 1.0, &[]);
        assert_eq!(grid.band_cache_valid_count(), cached_before);
        assert!(grid.allow_boundary_departure());
        assert!(!grid.bspline_prediction_intersects(pos_v, vel_v, 0.0, spline.duration, 0.01));
    }

    // Gentle ramp columns follow the measured slope floor, while columns with vertical
    // walls or barriers above ground stay anchored at ref_z.
    #[test]
    fn follow_surface_z_ramp_vs_wall() {
        let (sx, sy, sz, res) = (40usize, 40usize, 30usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        // Flat floor at iz = 2 (center z = 0.125) for x < 0.0, rising linearly to iz = 4 (0.225) at x = 0.40 m.
        set_bit(&mut meas, sx, sy, 36, 20, 2); // world x = -0.20.. -> idx = (-0.2 + 2.0)/0.05 = 36
        set_bit(&mut meas, sx, sy, 38, 20, 3);
        set_bit(&mut meas, sx, sy, 39, 20, 4);
        // Wall column at ix = 39, iy = 21 with floor at iz = 4 plus obstacle voxels up to iz = 14.
        set_bit(&mut meas, sx, sy, 39, 21, 4);
        for z in 9..=14 {
            set_bit(&mut meas, sx, sy, 39, 21, z);
        }
        let grid = make_test_grid(40, 40, 30, res, &[], &[], None, None);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let support_h = 0.40;
        let ref_z = 0.525; // ref_floor = 0.125 (iz = 2)
        // ix = 39 -> x = -0.025; iy = 20 -> y = -0.975; iy = 21 -> y = -0.925.
        let ramp_z = grid.follow_surface_z(bits, -0.025, -0.975, ref_z, support_h, 0.15);
        assert!(
            (ramp_z - 0.625).abs() < 1e-6,
            "expected ramp z=0.625 (iz=4), got {ramp_z}"
        );
        let wall_z = grid.follow_surface_z(bits, -0.025, -0.925, ref_z, support_h, 0.15);
        assert!(
            (wall_z - ref_z).abs() < 1e-6,
            "expected wall column to keep ref_z={ref_z}, got {wall_z}"
        );
    }

    // Zero prediction_horizon_s must not yield 0/0 = NaN that disables dynamic collision checks.
    #[test]
    fn prediction_horizon_zero_no_nan() {
        let mut cfg = make_cfg(40, 40, 20, 0.1);
        cfg.prediction_age_s = 0.0;
        cfg.prediction_horizon_s = 0.0;
        let pred = LtScanPrediction {
            start_x: 0.25,
            start_y: 0.0,
            end_x: 0.25,
            end_y: 0.0,
            radius: 0.30,
            min_z: 0.1,
            max_z: 1.0,
        };
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), vec![pred], None, None);
        assert!(grid.prediction_intersects([0.0, 0.0, 0.5], 0.0, [0.4, 0.0, 0.5], 0.0));
        assert!(grid.timed_prediction_intersects(
            [0.0, 0.0, 0.5],
            0.0,
            [0.4, 0.0, 0.5],
            0.0,
            0.0,
            0.5,
            true
        ));

        let torso = LtNavBodyPart {
            center: LtNavVec3 { x: 0.0, y: 0.0, z: 0.0 },
            rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            half_size: LtNavVec3 { x: 0.25, y: 0.15, z: 0.10 },
            radius_m: 0.0,
            half_length_m: 0.0,
            shape: body::LT_NAV_SHAPE_BOX,
            support_contact: 0,
        };
        let body = ScanBody::new(vec![torso], 0.02, 0.04).unwrap();
        let body_grid =
            ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), vec![pred], Some(body), None);
        assert!(body_grid.prediction_intersects([0.0, 0.0, 0.5], 0.0, [0.4, 0.0, 0.5], 0.0));
        assert!(body_grid.timed_prediction_intersects(
            [0.0, 0.0, 0.5],
            0.0,
            [0.4, 0.0, 0.5],
            0.0,
            0.0,
            0.5,
            true
        ));
    }

    // Pitched braking follows rising stair treads without false collision yet stops for obstacles.
    #[test]
    fn braking_pitched_follows_stairs() {
        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        // Rising 27 deg ramp (slope = 0.50) along +X starting at x = -0.5 m.
        // Floor voxel at z_floor(x) = 0.20 + 0.50 * (x + 0.50).
        // Inflated stair underside fills everything up to z_floor(x) + 0.20 m.
        let slope = 0.50_f64;
        let pitch = slope.atan();
        for ix in 20..76 {
            let x = -2.0 + (ix as f64 + 0.5) * res;
            let z_floor = (0.20 + slope * (x + 0.50)).max(0.05);
            let iz_floor = ((z_floor) / res).floor() as usize;
            let iz_inf_top = ((z_floor + 0.20) / res).floor() as usize;
            for iy in 12..28 {
                if iz_floor < sz {
                    set_bit(&mut meas, sx, sy, ix, iy, iz_floor);
                }
                for iz in 0..=iz_inf_top.min(sz - 1) {
                    set_bit(&mut inf, sx, sy, ix, iy, iz);
                }
            }
        }
        let grid = make_test_grid(sx as i32, sy as i32, sz as i32, res, &[], &[], None, None);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let view = grid.view(bits);
        // Robot at x = 0.0 -> z_floor = 0.45, support_h = 0.38 -> center z = 0.83.
        let pos = [0.0, -1.0, 0.83];
        // Flat unpitched braking runs horizontally into rising stair treads ahead.
        assert_eq!(
            view.braking_occupancy(pos, 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            1
        );
        // Pitched terrain-following braking follows the ramp cleanly.
        assert_eq!(
            view.braking_occupancy_pitched(pos, 0.0, pitch, 0.38, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            0
        );
        // Flat fast-path (|pitch| <= 0.08) matches braking_scale identically.
        assert_eq!(
            view.braking_scale_pitched(pos, 0.0, 0.02, 0.38, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            view.braking_scale(pos, 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0)
        );

        // Place a real vertical wall at x = 0.35 m on the ramp -> pitched braking must stop.
        let wall_ix = ((0.35 - (-2.0)) / res) as usize;
        for iy in 14..26 {
            for iz in 10..34 {
                set_bit(&mut meas, sx, sy, wall_ix, iy, iz);
                set_bit(&mut inf, sx, sy, wall_ix, iy, iz);
            }
        }
        let bits_wall = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let view_wall = grid.view(bits_wall);
        assert_eq!(
            view_wall.braking_occupancy_pitched(pos, 0.0, pitch, 0.38, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            1
        );
    }

    // Ground support vetoes unobserved ledge escapes, and turn_clear_horizon detects closing actors.
    #[test]
    fn ground_support_and_turn_horizon() {
        let (sx, sy, sz, res) = (60usize, 60usize, 20usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        // Floor exists ONLY for x >= -0.20 (cliff drop-off for x < -0.20).
        let x_cliff = ((-0.20 - (-2.0)) / res) as usize;
        for ix in x_cliff..sx {
            for iy in 0..sy {
                set_bit(&mut meas, sx, sy, ix, iy, 2); // z = 0.125
            }
        }
        let grid = make_test_grid(sx as i32, sy as i32, sz as i32, res, &[], &[], None, None);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let pos = [0.0, -0.5, 0.50]; // floor = 0.12 -> iz=2 observed
        assert!(view.has_ground_support(pos, 0.38));
        assert!(view.escape_clear_supported(pos, 0.0, [0.40, -0.5, 0.50], 0.38));
        // Backing into unobserved cliff drop (x = -0.50) is vetoed by ground support.
        assert!(!view.escape_clear_supported(pos, 0.0, [-0.50, -0.5, 0.50], 0.38));

        // Synthetic grid with no floor at all still permits escape_clear_supported.
        let empty_meas = vec![0u8; bytes];
        let syn_view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &empty_meas,
        });
        assert!(!syn_view.has_ground_support(pos, 0.38));
        assert!(syn_view.escape_clear_supported(pos, 0.0, [-0.50, -0.5, 0.50], 0.38));

        // Closing pedestrian starts clear at t = 0 (y = +1.10) and sweeps across robot at t = 1.0 s.
        let closing = [LtScanPrediction {
            start_x: 0.0,
            start_y: 1.10,
            end_x: 0.0,
            end_y: 0.0,
            radius: 0.30,
            min_z: 0.1,
            max_z: 1.0,
        }];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.prediction_horizon_s = 1.2;
        let dyn_grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), closing.to_vec(), None, None);
        let dyn_view = dyn_grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &empty_meas,
        });
        assert!(dyn_view.turn_clear([0.0, 0.0, 0.5], 0.0, 1.0));
        assert!(!dyn_view.turn_clear_horizon([0.0, 0.0, 0.5], 0.0, 1.0, 1.2));
    }

    // blocked_reference_span projects onto active polyline segment and ignores dynamic predictions.
    #[test]
    fn blocked_span_projection_and_static_only() {
        let (sx, sy, sz, res) = (80usize, 40usize, 20usize, 0.1);
        let bytes = (sx * sy * sz + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        // Static wall behind robot at x = -1.0 (ix = 10) and in front on final leg at x = 3.0 (ix = 50).
        set_bit(&mut inf, sx, sy, 10, 20, 5);
        set_bit(&mut inf, sx, sy, 50, 20, 5);

        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-2.0, -2.0, 0.0];
        cfg.aabb_max = [6.0, 2.0, 2.0];
        // Moving pedestrian at x = 1.5 directly on route ahead.
        let ped = [LtScanPrediction {
            start_x: 1.5,
            start_y: 0.05,
            end_x: 1.5,
            end_y: 0.05,
            radius: 0.45,
            min_z: 0.1,
            max_z: 1.0,
        }];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), ped.to_vec(), None, None);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        // Single-segment route from x = -1.5 to x = 4.0; robot at x = 2.0 (closer to vertex 1 than 0).
        let route = [-1.5, 0.05, 0.55, 4.0, 0.05, 0.55];
        let span = view
            .blocked_reference_span([2.0, 0.05, 0.55], &route, 0.1)
            .expect("must detect static blockage on final leg");
        assert!(
            (span.0[0] - 3.0).abs() <= 0.35,
            "expected span centered near x=3.0, got {:?}",
            span
        );

        // Clear static wall ahead while keeping pedestrian + behind-robot wall -> must return None.
        inf.fill(0);
        set_bit(&mut inf, sx, sy, 10, 20, 5);
        let view_dyn_only = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert!(
            view_dyn_only
                .blocked_reference_span([0.5, 0.05, 0.55], &route, 0.1)
                .is_none(),
            "dynamic pedestrian and behind-robot wall must not produce static blocked span"
        );
    }
}
