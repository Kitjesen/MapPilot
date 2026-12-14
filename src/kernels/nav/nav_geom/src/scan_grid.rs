//! Deterministic 3D twin-cylinder + yaw-rotated OBB voxel collision, braking,
//! terrain-following, and swept-trajectory queries for local navigation.
//!
//! Zero `unsafe` in pure logic: live bitmap slices (`ScanBitmaps`) are borrowed at call sites.

use std::sync::Arc;

use crate::body::{self, LtNavAabb, LtNavVec3, NavTerrain, ObbBox};

pub const BODY_SWEEP_SPACING_M: f64 = 0.01;
const BOUNDARY_EPSILON: f64 = 1e-4;
const CONTACT_EPSILON: f64 = 1e-12;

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

#[derive(Clone, Copy, Debug, PartialEq)]
enum SurfaceProbe {
    Hit(f64),
    Blocked,
    Empty,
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

#[derive(Clone, Copy, Debug)]
pub struct BodyProfile3d {
    pub support_height_m: f64,
    pub upper_half_length_m: f64,
    pub upper_half_width_m: f64,
    pub upper_clearance_below_m: f64,
    pub upper_clearance_above_m: f64,
    pub lower_half_length_m: f64,
    pub lower_half_width_m: f64,
    pub wheel_ground_margin_m: f64,
    pub wheelbase_half_m: f64,
    pub track_half_m: f64,
    pub max_step_height_m: f64,
    pub max_climb_pitch_rad: f64,
}

impl Default for BodyProfile3d {
    fn default() -> Self {
        Self {
            support_height_m: 0.437,
            upper_half_length_m: 0.48,
            upper_half_width_m: 0.31,
            upper_clearance_below_m: 0.05,
            upper_clearance_above_m: 0.35,
            lower_half_length_m: 0.52,
            lower_half_width_m: 0.30,
            wheel_ground_margin_m: 0.06,
            wheelbase_half_m: 0.40,
            track_half_m: 0.22,
            max_step_height_m: 0.25,
            max_climb_pitch_rad: 0.75,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SupportPose3d {
    pub base_z: f64,
    pub pitch: f64,
    pub roll: f64,
    pub wheels_observed: u8,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SupportQuery {
    Supported(SupportPose3d),
    Unobserved,
    Blocked,
}

#[derive(Clone, Copy)]
pub struct ScanGridView<'a> {
    pub grid: &'a ScanGrid,
    pub bits: ScanBitmaps<'a>,
    /// Optional online conformal prediction uncertainty radius [m] (arXiv:2601.02948)
    /// added to MPPI's soft/future dynamic safety envelopes without bloating `t = 0` hard cores.
    pub conformal_pad_m: f64,
    pub support_bits: &'a [u8],
    pub obstacle_bits: &'a [u8],
    pub known_free_bits: &'a [u8],
}

impl<'a> ScanGridView<'a> {
    #[inline]
    pub fn with_conformal_pad(mut self, pad_m: f64) -> Self {
        if pad_m.is_finite() && pad_m > 0.0 {
            self.conformal_pad_m = pad_m.min(0.35);
        }
        self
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
            self.bits, pos, yaw, None, self.grid.turn_box, vx, vy, wz, reaction_s, linear_decel,
            yaw_decel,
        )
    }

    /// Check the configured OBB footprint against measured 3D voxels and no-go regions.
    fn box_sweep_clear(&self, pos: [f64; 3], yaw: f64, end: [f64; 3], end_yaw: f64) -> bool {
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
            .obb_sweep_occupancy(self.bits, obb, pos, yaw, end, end_yaw)
            == 0
    }

    // Coarse AABB pre-check across all sampled orientations including half-step padding.
    fn empty_sweep_volume(&self, pos: [f64; 3], end: [f64; 3], obb: ObbBox) -> bool {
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

    /// 3D turn clearance check; subdivides twin-cylinder sweeps into `<= 0.25 rad`
    /// sub-steps so large turns trace the swept circular arc, then checks `turn_box` if set.
    pub fn turn_clear(&self, pos: [f64; 3], yaw: f64, target_yaw: f64) -> bool {
        if !self.grid.valid() || !finite_vec3(pos) || !yaw.is_finite() || !target_yaw.is_finite() {
            return false;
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
        self.box_sweep_clear(pos, yaw, pos, target_yaw)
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
                .measured_segment_occupancy(self.bits, pos, prev_yaw, pos, next_yaw)
                != 0
            {
                return false;
            }
            if self.grid.check_obstacle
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

    #[inline]
    pub fn pose_clear(&self, pos: [f64; 3], yaw: f64) -> bool {
        self.grid.valid()
            && finite_vec3(pos)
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

    #[inline]
    pub fn estimate_forward_pitch(
        &self,
        pos: [f64; 3],
        heading: f64,
        support_height_m: f64,
    ) -> f64 {
        self.grid
            .estimate_forward_pitch(self.bits, pos, heading, support_height_m)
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
        self.grid.follow_surface_z_pitched(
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

    pub fn query_4wheel_support(
        &self,
        xy: [f64; 2],
        yaw: f64,
        ref_base_z: f64,
    ) -> Option<SupportPose3d> {
        match self.query_4wheel_support_pitched(xy, yaw, ref_base_z, 0.0) {
            SupportQuery::Supported(sp) => Some(sp),
            _ => None,
        }
    }

    pub fn query_4wheel_support_pitched(
        &self,
        xy: [f64; 2],
        yaw: f64,
        ref_base_z: f64,
        ref_pitch: f64,
    ) -> SupportQuery {
        let Some(profile) = self.grid.body_profile else {
            return SupportQuery::Blocked;
        };
        if !self.has_surface_layers()
            || !self.grid.valid
            || !xy[0].is_finite()
            || !xy[1].is_finite()
            || !yaw.is_finite()
            || !ref_base_z.is_finite()
        {
            return SupportQuery::Blocked;
        }
        let g = self.grid;
        let res = g.resolution.max(0.02);
        let sx = g.size_x as isize;
        let sy = g.size_y as isize;
        let sz = g.size_z as isize;
        if sx <= 0 || sy <= 0 || sz <= 0 {
            return SupportQuery::Blocked;
        }
        let sx_u = sx as usize;
        let plane = sx_u * (sy as usize);
        let grid_pt = g.to_grid_point([xy[0], xy[1], ref_base_z]);
        let gyaw = yaw + g.grid_from_planning_yaw;
        let (syaw, cyaw) = gyaw.sin_cos();
        let wb = profile.wheelbase_half_m.max(0.15);
        let tr = profile.track_half_m.max(0.10);
        let max_roll_rad = 0.48_f64
            .max(((profile.max_step_height_m + res) / (2.0 * tr)).atan() + 0.04)
            .min(0.68);
        let pitch_hint = if ref_pitch.is_finite() {
            ref_pitch.clamp(-profile.max_climb_pitch_rad, profile.max_climb_pitch_rad)
        } else {
            0.0
        };
        let tan_hint = pitch_hint.tan();
        let wb_xy = wb * pitch_hint.cos().clamp(0.78, 1.0);
        let max_pitch_rad = (profile.max_climb_pitch_rad + 0.08)
            .max(
                ((2.0 * wb_xy * profile.max_climb_pitch_rad.tan()
                    + 0.5 * profile.max_step_height_m
                    + res)
                    / (2.0 * wb_xy))
                    .atan(),
            )
            .min(0.92);
        let ref_floor_z = grid_pt[2] - profile.support_height_m;
        let max_dz = (wb * profile.max_climb_pitch_rad.tan() + profile.max_step_height_m).max(0.45);
        let iz_lo = g.axes[2].index(ref_floor_z - max_dz).clamp(0, sz as i64 - 1) as usize;
        let iz_hi = g.axes[2].index(ref_floor_z + max_dz).clamp(0, sz as i64 - 1) as usize;
        let has_kf = self.known_free_bits.len() * 8 >= g.cell_count;

        let offsets = [(wb_xy, tr), (wb_xy, -tr), (-wb_xy, tr), (-wb_xy, -tr)];
        let mut wz_arr = [None::<f64>; 4];
        let mut observed = 0u8;

        let best_in_col = |ix: usize, iy: usize, target_z: f64| -> Option<f64> {
            let col = iy * sx_u + ix;
            let f_iz = (target_z - g.aabb_min[2]) / res - 0.5;
            let iz_c = (f_iz.round() as isize).clamp(iz_lo as isize, iz_hi as isize) as usize;
            let check_iz = |iz: usize| -> Option<f64> {
                let lin = iz * plane + col;
                if (self.support_bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                    Some(g.aabb_min[2] + (iz as f64 + 0.5) * res)
                } else {
                    None
                }
            };
            if let Some(z_w) = check_iz(iz_c) {
                return Some(z_w);
            }
            let prefer_up = f_iz >= iz_c as f64;
            let max_step = (iz_c - iz_lo).max(iz_hi - iz_c);
            for step in 1..=max_step {
                let (a_ok, a_iz, b_ok, b_iz) = if prefer_up {
                    (
                        iz_c + step <= iz_hi,
                        iz_c + step,
                        iz_c >= iz_lo + step,
                        iz_c.saturating_sub(step),
                    )
                } else {
                    (
                        iz_c >= iz_lo + step,
                        iz_c.saturating_sub(step),
                        iz_c + step <= iz_hi,
                        iz_c + step,
                    )
                };
                if a_ok {
                    if let Some(z_w) = check_iz(a_iz) {
                        return Some(z_w);
                    }
                }
                if b_ok {
                    if let Some(z_w) = check_iz(b_iz) {
                        return Some(z_w);
                    }
                }
            }
            None
        };

        for (wi, &(ox, oy)) in offsets.iter().enumerate() {
            let wx = grid_pt[0] + ox * cyaw - oy * syaw;
            let wy = grid_pt[1] + ox * syaw + oy * cyaw;
            let ix0 = g.axes[0].index(wx);
            let iy0 = g.axes[1].index(wy);
            if ix0 < 0 || ix0 >= sx as i64 || iy0 < 0 || iy0 >= sy as i64 {
                return SupportQuery::Blocked;
            }
            let (ix_u, iy_u) = (ix0 as usize, iy0 as usize);
            let wheel_ref_z = ref_floor_z + ox * tan_hint;
            let mut hit = best_in_col(ix_u, iy_u, wheel_ref_z);
            if hit.is_none() {
                for dy in -1_isize..=1 {
                    let ny = iy0 as isize + dy;
                    if ny < 0 || ny >= sy {
                        continue;
                    }
                    for dx in -1_isize..=1 {
                        if dx == 0 && dy == 0 {
                            continue;
                        }
                        let nx = ix0 as isize + dx;
                        if nx < 0 || nx >= sx {
                            continue;
                        }
                        if let Some(hz) = best_in_col(nx as usize, ny as usize, wheel_ref_z) {
                            let h_best = match hit {
                                Some(prev) if (prev - wheel_ref_z).abs() <= (hz - wheel_ref_z).abs() => prev,
                                _ => hz,
                            };
                            hit = Some(h_best);
                        }
                    }
                }
            }
            if let Some(z_w) = hit {
                wz_arr[wi] = Some(z_w);
                observed += 1;
            } else if has_kf {
                let raw_air_lo = g.axes[2].index(wheel_ref_z - max_dz - 0.15);
                let raw_air_hi = g.axes[2].index(wheel_ref_z - profile.max_step_height_m - 0.05);
                if raw_air_hi >= 0 && raw_air_lo < sz as i64 && raw_air_lo <= raw_air_hi {
                    let air_lo = raw_air_lo.clamp(0, sz as i64 - 1) as usize;
                    let air_hi = raw_air_hi.clamp(0, sz as i64 - 1) as usize;
                    let col = iy_u * sx_u + ix_u;
                    for iz in air_lo..=air_hi {
                        let lin = iz * plane + col;
                        if (self.known_free_bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                            return SupportQuery::Blocked;
                        }
                    }
                }
            }
        }

        let pair_avg = |a: Option<f64>, b: Option<f64>| match (a, b) {
            (Some(x), Some(y)) => Some(0.5 * (x + y)),
            (Some(x), None) | (None, Some(x)) => Some(x),
            (None, None) => None,
        };

        if observed < 3 {
            let dist_from_robot = (xy[0] - g.robot_pos[0]).hypot(xy[1] - g.robot_pos[1]);
            let near_startup =
                (observed >= 2 && dist_from_robot <= 0.85) || (observed >= 1 && dist_from_robot <= 0.18);
            if near_startup {
                let z_f = pair_avg(wz_arr[0], wz_arr[1]);
                let z_r = pair_avg(wz_arr[2], wz_arr[3]);
                let (mean_floor, pitch) = match (z_f, z_r) {
                    (Some(zf), Some(zr)) => (0.5 * (zf + zr), ((zf - zr) / (2.0 * wb_xy)).atan()),
                    (None, Some(zr)) => (zr + wb_xy * tan_hint, pitch_hint),
                    (Some(zf), None) => (zf - wb_xy * tan_hint, pitch_hint),
                    (None, None) => return SupportQuery::Unobserved,
                };
                let roll = match (pair_avg(wz_arr[0], wz_arr[2]), pair_avg(wz_arr[1], wz_arr[3])) {
                    (Some(zl), Some(zr)) => ((zl - zr) / (2.0 * tr)).atan(),
                    _ => 0.0,
                };
                if pitch.abs() > max_pitch_rad || roll.abs() > max_roll_rad {
                    return SupportQuery::Blocked;
                }
                return SupportQuery::Supported(SupportPose3d {
                    base_z: (mean_floor + profile.support_height_m) - g.grid_from_planning_translation[2],
                    pitch,
                    roll,
                    wheels_observed: observed,
                });
            }
            return SupportQuery::Unobserved;
        }

        let (lo3, hi3) = wz_arr
            .iter()
            .flatten()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &z| {
                (lo.min(z), hi.max(z))
            });
        let infer3 = |a: f64, b: f64, c: f64| (a + b - c).clamp(lo3, hi3);
        let z_fl = wz_arr[0].unwrap_or_else(|| infer3(wz_arr[1].unwrap(), wz_arr[2].unwrap(), wz_arr[3].unwrap()));
        let z_fr = wz_arr[1].unwrap_or_else(|| infer3(wz_arr[0].unwrap(), wz_arr[3].unwrap(), wz_arr[2].unwrap()));
        let z_rl = wz_arr[2].unwrap_or_else(|| infer3(wz_arr[0].unwrap(), wz_arr[3].unwrap(), wz_arr[1].unwrap()));
        let z_rr = wz_arr[3].unwrap_or_else(|| infer3(wz_arr[1].unwrap(), wz_arr[2].unwrap(), wz_arr[0].unwrap()));
        let lat_lim = (2.0 * profile.max_step_height_m).max(profile.max_step_height_m + 0.10);
        if (z_fl - z_fr).abs() > lat_lim || (z_rl - z_rr).abs() > lat_lim {
            return SupportQuery::Blocked;
        }

        let pitch = ((0.5 * (z_fl + z_fr) - 0.5 * (z_rl + z_rr)) / (2.0 * wb_xy)).atan();
        let roll = ((0.5 * (z_fl + z_rl) - 0.5 * (z_fr + z_rr)) / (2.0 * tr)).atan();
        if pitch.abs() > max_pitch_rad || roll.abs() > max_roll_rad {
            return SupportQuery::Blocked;
        }
        let mean_floor = 0.25 * (z_fl + z_fr + z_rl + z_rr);
        SupportQuery::Supported(SupportPose3d {
            base_z: mean_floor + profile.support_height_m - g.grid_from_planning_translation[2],
            pitch,
            roll,
            wheels_observed: observed,
        })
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
        let Some(profile) = g.body_profile else {
            let (sy, cy) = yaw.sin_cos();
            return self.cylinder_occupancy_pitched(base_pos, yaw, cy, sy, g.cylinder_offset * pitch.sin());
        };
        if !self.has_surface_layers() {
            let (sy, cy) = yaw.sin_cos();
            return self.cylinder_occupancy_pitched(base_pos, yaw, cy, sy, g.cylinder_offset * pitch.sin());
        }
        if !g.no_go_boxes.is_empty() {
            let gp = g.to_grid_point(base_pos);
            let gyaw = yaw + g.grid_from_planning_yaw;
            let (sy, cy) = gyaw.sin_cos();
            let rad_eff = profile.lower_half_width_m;
            for region in &g.no_go_boxes {
                if gp[2] + profile.upper_clearance_above_m < region.min[2]
                    || gp[2] - profile.support_height_m > region.max[2]
                {
                    continue;
                }
                let off_n = (profile.lower_half_length_m - rad_eff).max(0.0);
                for sign in [-1.0_f64, 0.0, 1.0] {
                    let px = gp[0] + sign * off_n * cy;
                    let py = gp[1] + sign * off_n * sy;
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

        let gyaw = yaw + g.grid_from_planning_yaw;
        let (sy, cy) = gyaw.sin_cos();
        let (sp, cp) = pitch.sin_cos();
        let (sr, cr) = roll.sin_cos();
        let ex = [cp * cy, cp * sy, sp];
        let ey = [-sp * sr * cy - cr * sy, -sp * sr * sy + cr * cy, cp * sr];
        let ez = [-sp * cr * cy + sr * sy, -sp * cr * sy - sr * cy, cp * cr];
        let pos_g = g.to_grid_point(base_pos);
        let res = g.resolution.max(0.01);
        let half_res = 0.5 * res;
        let sx = g.size_x as usize;
        let sy_u = g.size_y as usize;
        let sz_u = g.size_z as usize;
        let plane = sx * sy_u;

        let check_obb = |bits: &[u8], x_hl: f64, y_hw: f64, z_min: f64, z_max: f64| -> i32 {
            if bits.len() * 8 < plane * sz_u || z_min >= z_max {
                return 0;
            }
            let cz_b = 0.5 * (z_min + z_max);
            let hz_b = 0.5 * (z_max - z_min);
            let cg = [
                pos_g[0] + cz_b * ez[0],
                pos_g[1] + cz_b * ez[1],
                pos_g[2] + cz_b * ez[2],
            ];
            let ax = x_hl * ex[0].abs() + y_hw * ey[0].abs() + hz_b * ez[0].abs() + half_res;
            let ay = x_hl * ex[1].abs() + y_hw * ey[1].abs() + hz_b * ez[1].abs() + half_res;
            let az = x_hl * ex[2].abs() + y_hw * ey[2].abs() + hz_b * ez[2].abs() + half_res;
            if cg[0] - ax < g.aabb_min[0]
                || cg[0] + ax > g.aabb_max[0]
                || cg[1] - ay < g.aabb_min[1]
                || cg[1] + ay > g.aabb_max[1]
            {
                return -1;
            }
            let ix0 = g.axes[0].index(cg[0] - ax).clamp(0, g.size_x as i64 - 1) as usize;
            let ix1 = g.axes[0].index(cg[0] + ax).clamp(0, g.size_x as i64 - 1) as usize;
            let iy0 = g.axes[1].index(cg[1] - ay).clamp(0, g.size_y as i64 - 1) as usize;
            let iy1 = g.axes[1].index(cg[1] + ay).clamp(0, g.size_y as i64 - 1) as usize;
            let iz0 = g.axes[2].index(cg[2] - az).clamp(0, g.size_z as i64 - 1) as usize;
            let iz1 = g.axes[2].index(cg[2] + az).clamp(0, g.size_z as i64 - 1) as usize;
            let hx_lim = x_hl + half_res;
            let hy_lim = y_hw + half_res;
            let hz_lim = hz_b + half_res;
            let x_base_w = g.aabb_min[0] + 0.5 * res - cg[0];
            for iz in iz0..=iz1 {
                let vz = g.aabb_min[2] + (iz as f64 + 0.5) * res - cg[2];
                let (vzx, vzy, vzz) = (vz * ex[2], vz * ey[2], vz * ez[2]);
                let z_off = iz * plane;
                for iy in iy0..=iy1 {
                    let vy = g.aabb_min[1] + (iy as f64 + 0.5) * res - cg[1];
                    let (yz_x, yz_y, yz_z) = (vy * ex[1] + vzx, vy * ey[1] + vzy, vy * ez[1] + vzz);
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
                            let vx = x_base_w + (ix as f64) * res;
                            let bx = (vx * ex[0] + yz_x).abs();
                            let by = (vx * ey[0] + yz_y).abs();
                            let bz = (vx * ez[0] + yz_z).abs();
                            if bx <= hx_lim && by <= hy_lim && bz <= hz_lim {
                                return 1;
                            }
                        }
                    }
                }
            }
            0
        };

        let low_bot = -(profile.support_height_m - profile.wheel_ground_margin_m).max(0.08);
        let low_top = -profile.upper_clearance_below_m.min(low_bot.abs() - 0.01);
        let lower_hit = check_obb(
            self.obstacle_bits,
            profile.lower_half_length_m,
            profile.lower_half_width_m,
            low_bot,
            low_top,
        );
        if lower_hit != 0 {
            return lower_hit;
        }
        check_obb(
            self.obstacle_bits,
            profile.upper_half_length_m,
            profile.upper_half_width_m,
            -profile.upper_clearance_below_m,
            profile.upper_clearance_above_m,
        )
    }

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
        let g = self.grid;
        if !vx.is_finite()
            || !vy.is_finite()
            || !wz.is_finite()
            || !body_yaw.is_finite()
            || !pose_pitch.is_finite()
            || !finite_vec3(body_pos)
            || !reaction_s.is_finite()
            || reaction_s < 0.0
            || !linear_decel.is_finite()
            || linear_decel <= 0.0
            || !yaw_decel.is_finite()
            || yaw_decel <= 0.0
            || !g.valid
        {
            return -1;
        }
        let Some(profile) = g.body_profile else {
            return self.braking_occupancy_pitched(
                body_pos, body_yaw, pose_pitch, support_height_m, vx, vy, wz, reaction_s,
                linear_decel, yaw_decel,
            );
        };
        let init_pose =
            self.query_4wheel_support_pitched([body_pos[0], body_pos[1]], body_yaw, body_pos[2], pose_pitch);
        let (init_pitch, init_roll) = match init_pose {
            SupportQuery::Supported(sp) => (sp.pitch, sp.roll),
            _ => (pose_pitch, 0.0),
        };
        let start_occ = self.full_body_occupancy_3d(body_pos, body_yaw, init_pitch, init_roll);
        if start_occ != 0 {
            return start_occ;
        }

        let speed = vx.hypot(vy);
        let stop_time = (speed / linear_decel).max(wz.abs() / yaw_decel);
        let duration = reaction_s + stop_time;
        let effective_duration = reaction_s + 0.5 * stop_time;
        let r_outer = profile.lower_half_length_m.hypot(profile.lower_half_width_m);
        let swept_length = (speed + r_outer * wz.abs()) * effective_duration;
        let res = g.effective_resolution();
        let sampling_spacing = (0.5 * res).max(1e-3);
        let samples = 1.max(
            (swept_length / sampling_spacing)
                .max(wz.abs() * effective_duration / 0.04)
                .max(duration / 0.01)
                .ceil() as i32,
        );
        let (body_sin, body_cos) = body_yaw.sin_cos();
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
        let mut prev_pitch = init_pitch;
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
            let SupportQuery::Supported(sp) =
                self.query_4wheel_support_pitched([nx, ny], next_yaw, prev_pos[2], prev_pitch)
            else {
                return 1;
            };
            prev_pitch = sp.pitch;
            let next_pos = [nx, ny, sp.base_z];
            if g.timed_prediction_intersects(prev_pos, prev_yaw, next_pos, next_yaw, prev_time, elapsed) {
                return 1;
            }
            let occ = self.full_body_occupancy_3d(next_pos, next_yaw, sp.pitch, sp.roll);
            if occ != 0 {
                return occ;
            }
            prev_pos = next_pos;
            prev_yaw = next_yaw;
            prev_time = elapsed;
        }
        0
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
        if max_span > 0.0 && dz.abs() >= 0.09 {
            (dz / max_span).atan().clamp(-0.65, 0.65)
        } else {
            0.0
        }
    }

    fn escape_clear(&self, pos: [f64; 3], yaw: f64, target_pos: [f64; 3]) -> bool {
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

    /// 3D escape-translation clearance plus OBB corner sweep and ground-support verification.
    pub fn escape_clear_supported(
        &self,
        pos: [f64; 3],
        yaw: f64,
        target: [f64; 3],
        support_height_m: f64,
    ) -> bool {
        if !self.escape_clear(pos, yaw, target) || !self.box_sweep_clear(pos, yaw, target, yaw) {
            return false;
        }
        if self.has_surface_layers()
            && self.grid.body_profile().is_some()
            && support_height_m.is_finite()
            && support_height_m > 0.05
        {
            let dist = (target[0] - pos[0]).hypot(target[1] - pos[1]);
            let steps = ((dist / 0.15).ceil() as i32).max(1);
            for i in 1..=steps {
                let t = (i as f64) / (steps as f64);
                let sample = [
                    pos[0] + t * (target[0] - pos[0]),
                    pos[1] + t * (target[1] - pos[1]),
                    pos[2] + t * (target[2] - pos[2]),
                ];
                if matches!(
                    self.query_4wheel_support_pitched(
                        [sample[0], sample[1]],
                        yaw,
                        sample[2],
                        0.0,
                    ),
                    SupportQuery::Blocked
                ) {
                    return false;
                }
            }
            return true;
        }
        self.translation_supported(pos, target, support_height_m)
    }

    /// A buffer exit may clear the starting overlap, but must retain floor support.
    pub fn supported_departure(
        &self,
        pos: [f64; 3],
        yaw: f64,
        pitch: f64,
        target: [f64; 3],
        support_height_m: f64,
    ) -> bool {
        self.boundary_departure_free_pitched(pos, yaw, pitch, target)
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
            let (dx, dy, dz) = (b[0] - seg_start[0], b[1] - seg_start[1], b[2] - seg_start[2]);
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
                let state = self
                    .grid
                    .measured_segment_occupancy(self.bits, prev, yaw, next, yaw);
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
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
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
    let (ax, ay) = (b[0] - a[0], b[1] - a[1]);
    let (bx, by) = (d[0] - c[0], d[1] - c[1]);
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

#[inline]
pub fn bisect_braking_scale(mut check: impl FnMut(f64) -> i32) -> f64 {
    if check(1.0) == 0 {
        return 1.0;
    }
    if check(0.0) != 0 {
        return 0.0;
    }
    let (mut safe, mut blocked) = (0.0, 1.0);
    for _ in 0..8 {
        let scale = 0.5 * (safe + blocked);
        if check(scale) == 0 {
            safe = scale;
        } else {
            blocked = scale;
        }
    }
    safe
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
    no_go_boxes: Vec<LtScanNoGoBox>,
    predictions: Vec<LtScanPrediction>,
    turn_box: Option<ObbBox>,
    body_profile: Option<BodyProfile3d>,
    hit_bounds: Option<Arc<NavTerrain>>,
}

impl ScanGrid {
    #[inline]
    pub fn view<'a>(&'a self, bits: ScanBitmaps<'a>) -> ScanGridView<'a> {
        ScanGridView {
            grid: self,
            bits,
            conformal_pad_m: 0.0,
            support_bits: &[],
            obstacle_bits: &[],
            known_free_bits: &[],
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
            no_go_boxes,
            predictions,
            turn_box: None,
            body_profile: None,
            hit_bounds: None,
        }
    }

    pub fn with_body_profile(mut self, profile: BodyProfile3d) -> Self {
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

    /// Supplement twin-cylinder turns with a symmetric rectangular footprint in the height band.
    pub fn with_turn_box(mut self, half_extents: Option<[f64; 2]>) -> Self {
        self.turn_box = half_extents
            .and_then(|[hx, hy]| ObbBox::symmetric_turn(hx, hy, self.clearance_below, self.clearance_above));
        self
    }

    /// Attach an explicit body-frame OBB (e.g. asymmetric front-boom footprint) for turn/escape sweeps.
    pub fn with_obb_box(mut self, obb: Option<ObbBox>) -> Self {
        self.turn_box = obb.filter(ObbBox::is_valid);
        self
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
    pub fn has_offset_obb(&self) -> bool {
        self.turn_box.is_some_and(|b| b.is_offset_xy())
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
    fn effective_resolution(&self) -> f64 {
        if self.check_obstacle {
            self.resolution
        } else {
            self.configured_resolution
        }
    }

    #[inline(always)]
    fn at_robot_position(&self, p: [f64; 3]) -> bool {
        (p[0] - self.robot_pos[0]).abs() <= 1e-6
            && (p[1] - self.robot_pos[1]).abs() <= 1e-6
            && (p[2] - self.robot_pos[2]).abs() <= 1e-6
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
        byte_idx >= inflated.len() || (inflated[byte_idx] & (1u8 << (linear & 7))) != 0
    }

    #[inline(always)]
    fn measured_linear(measured: &[u8], linear: usize) -> bool {
        let byte_idx = linear >> 3;
        byte_idx < measured.len() && (measured[byte_idx] & (1u8 << (linear & 7))) != 0
    }

    #[inline(always)]
    fn has_measured_storage(&self, bits: ScanBitmaps<'_>) -> bool {
        !bits.measured.is_empty() && bits.measured.len() == self.cell_count.div_ceil(8)
    }

    #[inline]
    fn occupied_grid_state(&self, bits: ScanBitmaps<'_>, point: [f64; 3]) -> i32 {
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
    fn occupied_fast(&self, bits: ScanBitmaps<'_>, planning_point: [f64; 3]) -> i32 {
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

    fn probe_surface_z(
        &self,
        bits: ScanBitmaps<'_>,
        x: f64,
        y: f64,
        ref_z: f64,
        support_height_m: f64,
        max_dz: f64,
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
            return SurfaceProbe::Empty;
        }
        let gp = self.to_grid_point([x, y, ref_z]);
        let ix = self.axes[0].index(gp[0]);
        let iy = self.axes[1].index(gp[1]);
        if ix < 0 || ix >= self.size_x as i64 || iy < 0 || iy >= self.size_y as i64 {
            return SurfaceProbe::Empty;
        }
        let (sx, sy, sz) = (self.size_x as usize, self.size_y as usize, self.size_z as usize);
        let plane = sx * sy;
        let xy_lin = (iy as usize) * sx + (ix as usize);
        let ref_floor_z = gp[2] - support_height_m;
        let z_lo = self.axes[2].index(ref_floor_z - max_dz).clamp(0, sz as i64 - 1) as usize;
        let z_hi = self.axes[2].index(ref_floor_z + max_dz).clamp(0, sz as i64 - 1) as usize;
        let Some(floor_iz) = (z_lo..=z_hi)
            .rev()
            .find(|&iz| Self::measured_linear(bits.measured, iz * plane + xy_lin))
        else {
            return SurfaceProbe::Empty;
        };
        let floor_z = self.aabb_min[2] + (floor_iz as f64 + 0.5) * self.resolution;
        if floor_z > ref_floor_z + max_dz - self.resolution {
            let cap_hi = (floor_iz + 2).min(sz - 1);
            for iz in (floor_iz + 1)..=cap_hi {
                if Self::measured_linear(bits.measured, iz * plane + xy_lin) {
                    return SurfaceProbe::Blocked;
                }
            }
        }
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
                    return SurfaceProbe::Blocked;
                }
            }
        }
        SurfaceProbe::Hit(ref_z + (floor_z - ref_floor_z).clamp(-max_dz, max_dz))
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
            SurfaceProbe::Hit(z) => z,
            SurfaceProbe::Blocked | SurfaceProbe::Empty => ref_z,
        }
    }

    /// Follow terrain elevation using front/rear wheelbase support along confirmed
    /// stair `pitch` (`|pitch| > 0.08`) and extrapolate only across LiDAR-shadowed `Empty` treads.
    #[allow(clippy::too_many_arguments)]
    pub fn follow_surface_z_pitched(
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
    ) -> f64 {
        let center = self.probe_surface_z(bits, x, y, ref_z, support_height_m, max_dz);
        if matches!(center, SurfaceProbe::Blocked) {
            return ref_z;
        }
        if !pitch.is_finite() || pitch.abs() <= 0.08 || !yaw.is_finite() {
            return match center {
                SurfaceProbe::Hit(z) => z,
                SurfaceProbe::Empty | SurfaceProbe::Blocked => ref_z,
            };
        }
        let off = self.cylinder_offset;
        let (sy, cy) = yaw.sin_cos();
        let (fx, fy) = (x + off * cy, y + off * sy);
        let (rx, ry) = (x - off * cy, y - off * sy);
        match center {
            SurfaceProbe::Hit(zc) => {
                let zf = match self.probe_surface_z(bits, fx, fy, zc, support_height_m, max_dz) {
                    SurfaceProbe::Hit(z) => z,
                    SurfaceProbe::Empty => zc + (off * pitch.tan()).clamp(-max_dz, max_dz),
                    SurfaceProbe::Blocked => return ref_z,
                };
                let zr = match self.probe_surface_z(bits, rx, ry, zc, support_height_m, max_dz) {
                    SurfaceProbe::Hit(z) => z,
                    SurfaceProbe::Empty | SurfaceProbe::Blocked => {
                        zc - (off * pitch.tan()).clamp(-max_dz, max_dz)
                    }
                };
                let mid = 0.5 * (zf + zr);
                let support_z = if pitch > 0.0 { zc.max(mid) } else { zc.min(mid) };
                support_z.clamp(ref_z - max_dz, ref_z + max_dz)
            }
            SurfaceProbe::Empty => {
                if step_fwd_m.is_finite() && max_dz.is_finite() && max_dz > 0.0 {
                    ref_z + (step_fwd_m * pitch.tan()).clamp(-max_dz, max_dz)
                } else {
                    ref_z
                }
            }
            SurfaceProbe::Blocked => ref_z,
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
            SurfaceProbe::Hit(z) => z,
            SurfaceProbe::Blocked => return 0.0,
            SurfaceProbe::Empty => pos[2],
        };
        let (sh, ch) = heading.sin_cos();
        let step_d = self.resolution.clamp(0.04, 0.08);
        let max_steps = (1.60 / step_d).round() as usize;
        const LAT_OFFS: [f64; 3] = [0.0, -0.24, 0.24];
        const STEP_MAX_DZ: f64 = 0.22;

        let mut slopes = [0.0_f64; 3];
        let mut slope_count = 0usize;
        let mut side_blocked = 0usize;
        for &lat in &LAT_OFFS {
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
                    SurfaceProbe::Hit(nz) => {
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
                    SurfaceProbe::Empty => {
                        empty_run += 1;
                        if (empty_run as f64) * step_d >= 0.15 {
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
            pitch.clamp(-0.65, 0.65)
        }
    }

    fn occupied_grid_segment(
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
                let linear = ((cell[2] as usize) * sy + (cell[1] as usize)) * sx + (cell[0] as usize);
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

    fn no_go_sweep(&self, start: [f64; 3], start_yaw: f64, end: [f64; 3], end_yaw: f64) -> bool {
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

    fn obb_pose_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        obb: ObbBox,
        center: [f64; 3],
        yaw: f64,
        pad: f64,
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
        let hit_bounds = self.hit_bounds.as_deref();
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

    fn obb_sweep_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        obb: ObbBox,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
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
        let start_state = self.obb_pose_occupancy(bits, obb, start, start_yaw, 0.0);
        if start_state != 0 || distance <= 1e-12 {
            return start_state;
        }
        let end_state = self.obb_pose_occupancy(bits, obb, end, end_yaw, 0.0);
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
            let state = self.obb_pose_occupancy(bits, obb, pos, start_yaw + t * yaw_delta, pad);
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
        let age_fraction = self.prediction_fraction(0.0);
        let (s_from, c_from) = start_yaw.sin_cos();
        let (s_to, c_to) = end_yaw.sin_cos();
        for pred in &self.predictions {
            if start[2].max(end[2]) < pred.min_z || start[2].min(end[2]) > pred.max_z {
                continue;
            }
            let current = [
                pred.start_x + age_fraction * (pred.end_x - pred.start_x),
                pred.start_y + age_fraction * (pred.end_y - pred.start_y),
            ];
            let pred_end = [pred.end_x, pred.end_y];
            let r_sq = pred.radius * pred.radius;
            for sign in [-1.0_f64, 1.0_f64] {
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

    fn timed_prediction_intersects(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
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

        for pred in &self.predictions {
            if start[2].max(end[2]) < pred.min_z || start[2].min(end[2]) > pred.max_z {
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
            if self.obb_pose_occupancy(bits, strip, start_pos, start_yaw, 0.0) != 1 {
                return false;
            }
            // The leading half of the cylinder swept through the entire translation.
            let reach = half + 0.5 * along.abs();
            strip.center[0] = sign * (self.cylinder_offset - reach);
            strip.half_size[0] = reach;
            if self.obb_pose_occupancy(bits, strip, start_pos, start_yaw, 0.0) != 0 {
                return false;
            }
        }
        if let Some(obb) = self.turn_box {
            if self.obb_pose_occupancy(bits, obb, end, start_yaw, 0.0) != 0 {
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
                if self.obb_sweep_occupancy(bits, face, start_pos, start_yaw, end, start_yaw) != 0 {
                    return false;
                }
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
        if pitch.abs() <= 0.08 {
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
        if !pitch.is_finite() {
            return -1;
        }
        let pitched = (pitch.abs() > 0.08).then_some((pitch, support_height_m));
        self.braking_occupancy_impl(
            bits,
            body_pos,
            body_yaw,
            pitched,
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
    fn braking_occupancy_impl(
        &self,
        bits: ScanBitmaps<'_>,
        body_pos: [f64; 3],
        body_yaw: f64,
        pitched: Option<(f64, f64)>,
        braking_box: Option<ObbBox>,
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
        let (body_sin, body_cos) = body_yaw.sin_cos();
        let z_half_delta = pitched.map_or(0.0, |(p, _)| self.cylinder_offset * p.sin());
        if pitched.is_some() {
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
        }
        let speed = vx.hypot(vy);
        let stop_time = (speed / linear_decel).max(wz.abs() / yaw_decel);
        let duration = reaction_s + stop_time;
        let effective_duration = reaction_s + 0.5 * stop_time;
        let pose_at = |time: f64| {
            let angle = wz * time;
            let (x, y) = if wz.abs() > 1e-6 {
                (
                    (vx * angle.sin() + vy * (angle.cos() - 1.0)) / wz,
                    (vx * (1.0 - angle.cos()) + vy * angle.sin()) / wz,
                )
            } else {
                (vx * time, vy * time)
            };
            let nx = body_pos[0] + body_cos * x - body_sin * y;
            let ny = body_pos[1] + body_sin * x + body_cos * y;
            let next_yaw = body_yaw + angle;
            (nx, ny, next_yaw)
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
                let state = self.obb_pose_occupancy(bits, hull, [x, y, body_pos[2]], heading, 0.0);
                if state == 0 {
                    start += span;
                    if start >= effective_duration {
                        break;
                    }
                    span = (2.0 * span).min(effective_duration - start);
                } else if (wz == 0.0 && (vx == 0.0 || vy == 0.0))
                    || point_speed * span <= BOUNDARY_EPSILON
                    || self.obb_pose_occupancy(bits, obb, [x, y, body_pos[2]], heading, 0.0) != 0
                {
                    return state;
                } else {
                    span = half;
                }
            }
        }
        let swept_length = (speed + self.cylinder_offset * wz.abs()) * effective_duration;
        let spacing = (0.5 * self.effective_resolution()).max(1e-3);
        let samples = 1.max(
            (swept_length / spacing)
                .max(wz.abs() * effective_duration / 0.05)
                .max(duration / 0.01)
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
            let nz = if let Some((_, support_h)) = pitched {
                let step_xy = (nx - prev_pos[0]).hypot(ny - prev_pos[1]);
                if support_h.is_finite() && support_h > 0.05 && step_xy > 1e-6 {
                    let max_dz = (step_xy * 0.78 + 0.22).min(0.28);
                    self.follow_surface_z(bits, nx, ny, prev_pos[2], support_h, max_dz)
                } else {
                    prev_pos[2]
                }
            } else {
                body_pos[2]
            };
            let next_pos = [nx, ny, nz];
            if self.timed_prediction_intersects(
                prev_pos, prev_yaw, next_pos, next_yaw, prev_time, elapsed,
            ) {
                return 1;
            }
            let occupied = if pitched.is_some() {
                let (ns, nc) = next_yaw.sin_cos();
                self.cylinder_occupancy_pitched(bits, next_pos, next_yaw, nc, ns, z_half_delta)
            } else {
                self.measured_segment_occupancy(bits, prev_pos, prev_yaw, next_pos, next_yaw)
            };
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

#[cfg(test)]
mod tests {
    use super::*;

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
    ) -> ScanGrid {
        let cfg = make_cfg(sx, sy, sz, res);
        ScanGrid::from_parts(&cfg, no_go.to_vec(), preds.to_vec())
    }

    // The cloud writer and DDA use floor(world / resolution), even on cell faces.
    #[test]
    fn cylinder_cell_faces() {
        let grid = make_test_grid(80, 80, 24, 0.05, &[], &[]);
        for center in [[0.27, 0.01, 0.35], [0.27, -1e-18, 0.325]] {
            let off = grid.cylinder_offset;
            let front = [center[0] + off, center[1], center[2]];
            let [x, y, z] = std::array::from_fn(|i| grid.axes[i].index(front[i]) as usize);
            for occupied in [true, false] {
                let mut inflated = vec![0; grid.cell_count.div_ceil(8)];
                let (iy, iz) = match (occupied, center[1] < 0.0) {
                    (true, _) => (y, z),
                    (false, true) => (y + 1, z),
                    (false, false) => (y, z + 1),
                };
                set_bit(&mut inflated, 80, 80, x, iy, iz);
                let bits = ScanBitmaps {
                    inflated: &inflated,
                    measured: &[],
                };
                let expected = i32::from(occupied);
                assert_eq!(grid.occupied_grid_state(bits, front), expected);
                assert_eq!(
                    grid.measured_segment_occupancy(bits, center, 0.0, center, 0.0),
                    expected
                );
                assert_eq!(grid.cylinder_occupancy(bits, center, 0.0), expected);
                let plane = grid.flat_occ_z_plane(bits, center[2]).unwrap();
                assert_eq!(plane, z * 80 * 80);
                assert_eq!(
                    grid.cylinder_occupancy_flat(&inflated, center[0], center[1], off, 0.0, plane),
                    expected
                );
            }
        }
    }

    // Twin-cylinder occupancy and DDA segment traversal.
    #[test]
    fn twin_cylinder() {
        let (sx, sy, sz) = (40usize, 40usize, 20usize);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        set_bit(&mut inf, sx, sy, 30, 20, 5);

        let grid = make_test_grid(40, 40, 20, 0.1, &[], &[]);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        assert_eq!(grid.cylinder_occupancy(bits, [0.0, 0.0, 0.55], 0.0), 0);
        assert_eq!(grid.cylinder_occupancy(bits, [0.87, 0.05, 0.55], 0.0), 1);
        assert_eq!(grid.cylinder_occupancy(bits, [10.0, 0.0, 0.55], 0.0), -1);
        assert_eq!(
            grid.segment_inflated_occupancy(bits, [0.2, 0.05, 0.55], 0.0, [1.4, 0.05, 0.55], 0.0),
            1
        );
    }

    // No-go regions, predictions, boundary departure, and braking scale.
    #[test]
    fn no_go_braking() {
        let (sx, sy, sz) = (40usize, 40usize, 20usize);
        let bytes = (sx * sy * sz).div_ceil(8);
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
        let grid = make_test_grid(40, 40, 20, 0.1, &no_go, &preds);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };

        assert_eq!(grid.cylinder_occupancy(bits, [0.0, 0.8, 0.55], 0.0), 1);
        assert!(grid.timed_prediction_intersects(
            [0.0, -0.2, 0.55],
            0.0,
            [1.0, -0.2, 0.55],
            0.0,
            0.0,
            1.0
        ));
        assert!(!grid.boundary_departure_free(
            bits,
            [0.0, 0.05, 0.55],
            std::f64::consts::PI,
            [-0.35, 0.05, 0.55]
        ));

        let grid_static = make_test_grid(40, 40, 20, 0.1, &[], &[]);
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

    // Gentle ramp columns follow the measured slope floor, while wall columns stay anchored.
    #[test]
    fn follow_surface_z_ramp_vs_wall() {
        let (sx, sy, sz, res) = (40usize, 40usize, 30usize, 0.05);
        let bytes = (sx * sy * sz).div_ceil(8);
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        set_bit(&mut meas, sx, sy, 36, 20, 2);
        set_bit(&mut meas, sx, sy, 38, 20, 3);
        set_bit(&mut meas, sx, sy, 39, 20, 4);
        set_bit(&mut meas, sx, sy, 39, 21, 4);
        for z in 9..=14 {
            set_bit(&mut meas, sx, sy, 39, 21, z);
        }
        let grid = make_test_grid(40, 40, 30, res, &[], &[]);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let support_h = 0.40;
        let ref_z = 0.525;
        let ramp_z = grid.follow_surface_z(bits, -0.025, -0.975, ref_z, support_h, 0.15);
        assert!((ramp_z - 0.625).abs() < 1e-6);
        let wall_z = grid.follow_surface_z(bits, -0.025, -0.925, ref_z, support_h, 0.15);
        assert!((wall_z - ref_z).abs() < 1e-6);
    }

    // Zero prediction_horizon_s must not yield 0/0 = NaN.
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
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), vec![pred]);
        assert!(grid.prediction_intersects([0.0, 0.0, 0.5], 0.0, [0.4, 0.0, 0.5], 0.0));
        assert!(grid.timed_prediction_intersects(
            [0.0, 0.0, 0.5],
            0.0,
            [0.4, 0.0, 0.5],
            0.0,
            0.0,
            0.5
        ));
    }

    // Pitched braking follows rising stair treads without false collision yet stops for walls.
    #[test]
    fn braking_pitched_follows_stairs() {
        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let slope = 0.50_f64;
        let pitch = slope.atan();
        for ix in 20..76 {
            let x = -2.0 + (ix as f64 + 0.5) * res;
            let z_floor = (0.20 + slope * (x + 0.50)).max(0.05);
            let iz_floor = (z_floor / res).floor() as usize;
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
        let grid = make_test_grid(sx as i32, sy as i32, sz as i32, res, &[], &[]);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let view = grid.view(bits);
        let pos = [0.0, -1.0, 0.83];
        assert_eq!(view.braking_occupancy(pos, 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0), 1);
        assert_eq!(
            view.braking_occupancy_pitched(pos, 0.0, pitch, 0.38, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            0
        );
        assert_eq!(
            view.braking_scale_pitched(pos, 0.0, 0.02, 0.38, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            view.braking_scale(pos, 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0)
        );
        let wall_ix = ((0.35 - (-2.0)) / res) as usize;
        for iy in 14..26 {
            for iz in 10..34 {
                set_bit(&mut meas, sx, sy, wall_ix, iy, iz);
                set_bit(&mut inf, sx, sy, wall_ix, iy, iz);
            }
        }
        let view_wall = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert_eq!(
            view_wall.braking_occupancy_pitched(pos, 0.0, pitch, 0.38, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            1
        );
    }

    // The front cylinder is two inflated cells inside the buffer. The physical
    // wall is in front, and any new contact in the retreat corridor must veto it.
    #[test]
    fn deep_margin_departure() {
        let mut cfg = make_cfg(80, 80, 24, 0.05);
        cfg.cylinder_offset = 0.19;
        cfg.cylinder_radius = 0.25;
        let grid = ScanGrid::from_parts(&cfg, vec![], vec![]).with_turn_box(Some([0.43, 0.205]));
        let mut inflated = vec![0u8; (80usize * 80 * 24).div_ceil(8)];
        let mut measured = inflated.clone();
        for x in 42..=47 {
            set_bit(&mut inflated, 80, 80, x, 40, 10);
        }
        let from = [0.0, 0.0, 0.525];
        let to = [-0.20, 0.0, 0.525];
        let can_reverse = |measured: &[u8]| {
            grid.view(ScanBitmaps { inflated: &inflated, measured })
                .boundary_departure_free(from, 0.0, to)
        };
        assert!(!can_reverse(&measured));
        set_bit(&mut measured, 80, 80, 47, 40, 10);
        assert!(can_reverse(&measured));
        set_bit(&mut measured, 80, 80, 29, 43, 10);
        assert!(!can_reverse(&measured));
    }

    // The bumper sweeps a post outside the inflated cylinders' path.
    #[test]
    fn bumper_braking() {
        let mut cfg = make_cfg(80, 80, 24, 0.05);
        cfg.cylinder_radius = 0.31;
        cfg.cylinder_offset = 0.17;
        let grid = ScanGrid::from_parts(&cfg, vec![], vec![]).with_turn_box(Some([0.55, 0.35]));
        let pos = [0.0, 0.0, 0.5];
        let inflated = vec![0u8; (80usize * 80 * 24).div_ceil(8)];
        let mut measured = inflated.clone();
        set_bit(&mut measured, 80, 80, 52, 46, 10);
        let view = grid.view(ScanBitmaps { inflated: &inflated, measured: &measured });
        assert!(view.turn_clear(pos, 0.0, 0.0));
        let check = |p, vx| {
            view.direct_braking_occupancy(p, 0.0, 0.0, 0.39, vx, 0.0, 0.0, 0.35, 4.0, 4.0)
        };
        let scale = bisect_braking_scale(|s| check(pos, 0.5 * s));
        assert!(scale > 0.0 && scale < 1.0, "bumper scale={scale}");
        assert_eq!(check(pos, -0.5), 0);
        assert!(!view.boundary_departure_free(pos, 0.0, [0.2, 0.0, 0.5]));

        // A buffered initial overlap must allow moving away, never deeper into the post.
        let near = [0.06, 0.0, 0.5];
        assert_eq!(bisect_braking_scale(|s| check(near, 0.5 * s)), 0.0);
        assert!(view.boundary_departure_free(near, 0.0, [-0.14, 0.0, 0.5]));
        assert!(!view.boundary_departure_free(near, 0.0, [0.26, -0.2, 0.5]));
        assert!(!view.boundary_departure_free(near, 0.0, [0.26, 0.0, 0.5]));
    }

    // Both endpoint boxes are clear; only intermediate yaw sweeps the pillar.
    #[test]
    fn turn_box_sweep() {
        let (sx, sy, sz) = (81usize, 80usize, 24usize);
        let mut measured = vec![0u8; (sx * sy * sz).div_ceil(8)];
        let inflated = measured.clone();
        let pos = [0.0, 0.0, 0.5];
        let end = std::f64::consts::FRAC_PI_2;
        let far = LtScanPrediction {
            start_x: 1.6,
            start_y: 1.4,
            end_x: 1.6,
            end_y: 1.5,
            radius: 0.5,
            min_z: 0.0,
            max_z: 1.8,
        };
        let grid = make_test_grid(81, 80, 24, 0.05, &[], &[far]).with_turn_box(Some([0.55, 0.35]));
        let empty = grid.view(ScanBitmaps {
            inflated: &inflated,
            measured: &inflated,
        });
        assert!(empty.turn_clear_horizon(pos, 0.0, end, 1.0));
        assert!(!empty.turn_clear([1.65, 0.0, 0.5], 0.0, end));
        set_bit(&mut measured, sx, sy, 48, 48, 10);
        let v = grid.view(ScanBitmaps {
            inflated: &inflated,
            measured: &measured,
        });
        assert!(v.turn_clear(pos, 0.0, 0.0));
        assert!(v.turn_clear(pos, end, end));
        assert!(!v.turn_clear(pos, 0.0, end));
        assert!(!v.turn_clear_horizon(pos, 0.0, end, 1.0));
        // Both endpoint headings miss the post. The braking arc crosses it.
        let turn = |wz, delay| {
            v.direct_braking_occupancy(pos, 0.0, 0.0, 0.39, 0.0, 0.0, wz, delay, 4.0, 2.0)
        };
        assert_eq!(turn(1.0, end - 0.25), 1);
        assert_eq!(turn(0.1, 0.10), 0);
    }

    // Offset OBB and sub-voxel hit-bounds refinement on turn sweeps.
    #[test]
    fn offset_obb_and_hit_bounds() {
        let (sx, sy, sz) = (80usize, 80usize, 24usize);
        let mut measured = vec![0u8; (sx * sy * sz).div_ceil(8)];
        let inflated = measured.clone();
        // Voxel (48, 44, 10) -> [0.40..0.45, 0.20..0.25, 0.50..0.55].
        set_bit(&mut measured, sx, sy, 48, 44, 10);
        let obb = ObbBox {
            center: [0.18, 0.0, 0.0],
            half_size: [0.36, 0.10, 0.10],
        };
        let grid = make_test_grid(80, 80, 24, 0.05, &[], &[]).with_obb_box(Some(obb));
        assert!(grid.has_offset_obb());
        let bits = ScanBitmaps {
            inflated: &inflated,
            measured: &measured,
        };
        let view = grid.view(bits);
        assert!(!view.has_turn_box());
        assert!(view.turn_clear([0.0, 0.0, 0.52], 0.0, 0.0));
        assert!(!view.turn_clear([0.0, 0.0, 0.52], 0.0, 0.25));

        // Hit tucked at the far corner (0.445, 0.245) clears an OBB that only clips (0.41, 0.21).
        let tight = LtNavAabb {
            center: LtNavVec3 { x: 0.445, y: 0.245, z: 0.525 },
            half_size: LtNavVec3 { x: 0.003, y: 0.003, z: 0.005 },
        };
        let terrain = Arc::new(NavTerrain::from_hit_bounds(&[tight], 0.05).unwrap());
        let sym = make_test_grid(80, 80, 24, 0.05, &[], &[])
            .with_turn_box(Some([0.415, 0.215]))
            .with_hit_bounds(terrain);
        assert!(sym.view(bits).turn_clear([0.0, 0.0, 0.52], 0.0, 0.0));
    }

    // Diagonal escape clears cylinders while bumper clips a post.
    #[test]
    fn escape_corner_sweep() {
        let (sx, sy, sz) = (80usize, 80usize, 24usize);
        let mut measured = vec![0u8; (sx * sy * sz).div_ceil(8)];
        let inflated = measured.clone();
        set_bit(&mut measured, sx, sy, 51, 49, 10);
        let bits = ScanBitmaps {
            inflated: &inflated,
            measured: &measured,
        };
        let mut cfg = make_cfg(80, 80, 24, 0.05);
        cfg.cylinder_radius = 0.31;
        cfg.cylinder_offset = 0.17;
        let grid = ScanGrid::from_parts(&cfg, vec![], vec![]);
        let pos = [0.0, 0.0, 0.50];
        let toward = [0.10, 0.15, 0.50];
        assert!(grid.view(bits).escape_clear_supported(pos, 0.0, toward, 0.39));
        let boxed = grid.with_turn_box(Some([0.55, 0.35]));
        let view = boxed.view(bits);
        assert!(!view.escape_clear_supported(pos, 0.0, toward, 0.39));
        assert!(view.escape_clear_supported(pos, 0.0, [-0.10, -0.15, 0.50], 0.39));
    }

    // Ground support vetoes unobserved ledge escapes, and turn_clear_horizon detects closing actors.
    #[test]
    fn ground_support_and_turn_horizon() {
        let (sx, sy, sz, res) = (60usize, 60usize, 20usize, 0.05);
        let bytes = (sx * sy * sz).div_ceil(8);
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let x_cliff = ((-0.20 - (-2.0)) / res) as usize;
        for ix in x_cliff..sx {
            for iy in 0..sy {
                set_bit(&mut meas, sx, sy, ix, iy, 2);
            }
        }
        let grid = make_test_grid(sx as i32, sy as i32, sz as i32, res, &[], &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let pos = [0.0, -0.5, 0.50];
        assert!(view.has_ground_support(pos, 0.38));
        assert!(view.escape_clear_supported(pos, 0.0, [0.40, -0.5, 0.50], 0.38));
        assert!(!view.escape_clear_supported(pos, 0.0, [-0.50, -0.5, 0.50], 0.38));

        let empty_meas = vec![0u8; bytes];
        let syn_view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &empty_meas,
        });
        assert!(!syn_view.has_ground_support(pos, 0.38));
        assert!(syn_view.escape_clear_supported(pos, 0.0, [-0.50, -0.5, 0.50], 0.38));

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
        let dyn_grid = ScanGrid::from_parts(&cfg, Vec::new(), closing.to_vec());
        let dyn_view = dyn_grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &empty_meas,
        });
        assert!(dyn_view.turn_clear([0.0, 0.0, 0.5], 0.0, 1.0));
        assert!(!dyn_view.turn_clear_horizon([0.0, 0.0, 0.5], 0.0, 1.0, 1.2));
        let boxed = dyn_grid.with_turn_box(Some([0.55, 0.35]));
        let view = boxed.view(ScanBitmaps {
            inflated: &inf,
            measured: &empty_meas,
        });
        assert!(!view.turn_clear_horizon([0.0, 0.0, 0.5], 0.0, 1.0, 1.2));
    }

    // blocked_reference_span projects onto active polyline segment and ignores dynamic predictions.
    #[test]
    fn blocked_span_projection_and_static_only() {
        let (sx, sy, sz, res) = (80usize, 40usize, 20usize, 0.1);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        set_bit(&mut inf, sx, sy, 10, 20, 5);
        set_bit(&mut inf, sx, sy, 50, 20, 5);

        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-2.0, -2.0, 0.0];
        cfg.aabb_max = [6.0, 2.0, 2.0];
        let ped = [LtScanPrediction {
            start_x: 1.5,
            start_y: 0.05,
            end_x: 1.5,
            end_y: 0.05,
            radius: 0.45,
            min_z: 0.1,
            max_z: 1.0,
        }];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), ped.to_vec());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let route = [-1.5, 0.05, 0.55, 4.0, 0.05, 0.55];
        let span = view
            .blocked_reference_span([2.0, 0.05, 0.55], &route, 0.1)
            .expect("must detect static blockage on final leg");
        assert!((span.0[0] - 3.0).abs() <= 0.35);

        inf.fill(0);
        set_bit(&mut inf, sx, sy, 10, 20, 5);
        let view_dyn_only = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert!(view_dyn_only
            .blocked_reference_span([0.5, 0.05, 0.55], &route, 0.1)
            .is_none());
    }

    #[test]
    fn full_body_catches_s2_rear_wheel_box_collision() {
        let (sx, sy, sz, res) = (80usize, 60usize, 40usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-0.5, -1.5, 0.0];
        cfg.aabb_max = [3.5, 1.5, 2.0];
        cfg.cylinder_offset = 0.17;
        cfg.cylinder_radius = 0.31;
        cfg.clearance_below = 0.05;
        cfg.clearance_above = 0.35;

        let ix = ((1.60 - cfg.aabb_min[0]) / res) as usize;
        for iy in 26..=34 {
            for iz in 14..=19 {
                set_bit(&mut meas, sx, sy, ix, iy, iz);
                set_bit(&mut obs, sx, sy, ix, iy, iz);
            }
        }
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        let pitch = 23.0_f64.to_radians();
        let legacy = view.cylinder_occupancy_pitched(
            [1.95, 0.0, 1.25],
            0.0,
            1.0,
            0.0,
            cfg.cylinder_offset * pitch.sin(),
        );
        assert_eq!(legacy, 0, "legacy floating rear cylinder misses box top at 0.98 m");
        assert_eq!(
            view.full_body_occupancy_3d([1.95, 0.0, 1.25], 0.0, pitch, 0.0),
            1,
            "full 3D lower-body OBB must catch rear-wheel collision with box at 0.98 m"
        );
    }

    #[test]
    fn full_body_clears_24x28_stairs_and_blocks_box() {
        let (sx, sy, sz, res) = (90usize, 60usize, 50usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-0.5, -1.5, 0.0];
        cfg.aabb_max = [4.0, 1.5, 2.5];

        for ix in 0..sx {
            let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            let step_z = if x < 0.80 {
                0.0
            } else {
                (((x - 0.80) / 0.28).floor() + 1.0) * 0.24
            };
            let iz_top = (step_z / res).round().clamp(0.0, (sz - 1) as f64) as usize;
            for iy in 6..54 {
                set_bit(&mut meas, sx, sy, ix, iy, iz_top);
                set_bit(&mut sup, sx, sy, ix, iy, iz_top);
            }
        }
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        let sp = view
            .query_4wheel_support([1.50, 0.0], 0.0, 1.04)
            .expect("24x28 stairs must provide valid 4-wheel support pose");
        assert!(sp.pitch > 0.50, "expected steep stair pitch > 0.50, got {}", sp.pitch);
        assert_eq!(
            view.full_body_occupancy_3d([1.50, 0.0, sp.base_z], 0.0, sp.pitch, sp.roll),
            0,
            "clean 24x28 stairs must clear full-body 3D occupancy"
        );

        let box_ix = ((1.92 - cfg.aabb_min[0]) / res) as usize;
        let box_iz = (1.15 / res) as usize;
        for iy in 26..=34 {
            set_bit(&mut meas, sx, sy, box_ix, iy, box_iz);
            set_bit(&mut obs, sx, sy, box_ix, iy, box_iz);
        }
        let view2 = grid.view(ScanBitmaps { inflated: &inf, measured: &meas }).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view2.full_body_occupancy_3d([1.50, 0.0, sp.base_z], 0.0, sp.pitch, sp.roll),
            1,
            "obstacle ahead on stair tread must trigger full-body collision"
        );
    }

    #[test]
    fn full_body_braking_catches_rear_corner_yaw_sweep() {
        let (sx, sy, sz, res) = (60usize, 60usize, 24usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.5, -1.5, -0.10];
        cfg.aabb_max = [1.5, 1.5, 1.10];

        for ix in 0..sx {
            for iy in 0..sy {
                set_bit(&mut sup, sx, sy, ix, iy, 2);
                set_bit(&mut meas, sx, sy, ix, iy, 2);
            }
        }
        let px = ((-0.42 - cfg.aabb_min[0]) / res) as usize;
        let py = ((-0.37 - cfg.aabb_min[1]) / res) as usize;
        for iz in 4..12 {
            set_bit(&mut meas, sx, sy, px, py, iz);
            set_bit(&mut obs, sx, sy, px, py, iz);
        }
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(view.full_body_occupancy_3d([0.0, 0.0, 0.462], 0.0, 0.0, 0.0), 0);
        assert_eq!(
            view.braking_occupancy_full_body([0.0, 0.0, 0.462], 0.0, 0.0, 0.437, 0.0, 0.0, 1.2, 0.15, 1.5, 1.5),
            1,
            "yaw sweep must catch rear-corner obstacle collision"
        );
    }

    #[test]
    fn four_wheel_support_rejects_stair_side_dropoff() {
        let (sx, sy, sz, res) = (60usize, 60usize, 30usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.5, -1.5, -0.50];
        cfg.aabb_max = [1.5, 1.5, 1.00];

        let floor_iz = ((0.0 - cfg.aabb_min[2]) / res) as usize;
        let y_edge = ((0.0 - cfg.aabb_min[1]) / res) as usize;
        for ix in 0..sx {
            for iy in y_edge..sy {
                set_bit(&mut sup, sx, sy, ix, iy, floor_iz);
            }
            for iy in 0..y_edge {
                for iz in 2..=4 {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
            }
        }
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert!(
            view.query_4wheel_support([0.5, 0.05], 0.0, 0.46).is_none(),
            "right wheels over confirmed air drop-off must reject support"
        );

        kf.fill(0);
        let drop_iz = 1usize;
        for ix in 0..sx {
            for iy in 0..y_edge {
                set_bit(&mut sup, sx, sy, ix, iy, drop_iz);
            }
        }
        let view_lat = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert!(
            view_lat.query_4wheel_support([0.5, 0.0], 0.0, 0.46).is_none(),
            "excessive lateral wheel height step must reject support"
        );
    }

    #[test]
    fn four_wheel_support_preserves_pitch_on_occluded_front_tread() {
        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.0, 0.0];
        cfg.aabb_max = [3.0, 1.0, 2.0];
        cfg.robot_pos = [0.5, 0.0, 0.95];

        let rear_iz = (0.32 / res).floor() as usize;
        for ix in 16..=26 {
            for iy in 8..32 {
                set_bit(&mut sup, sx, sy, ix, iy, rear_iz);
            }
        }
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(profile);
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);

        let ref_pitch = 0.45;
        let res_occluded = view.query_4wheel_support_pitched([0.50, 0.0], 0.0, 0.95, ref_pitch);
        match res_occluded {
            SupportQuery::Supported(sp) => {
                assert!((sp.pitch - ref_pitch).abs() < 1e-6, "expected preserved pitch {ref_pitch}, got {}", sp.pitch);
                assert!(
                    sp.base_z > 0.325 + profile.support_height_m + 0.15,
                    "expected extrapolated base_z along ref_pitch, got {}",
                    sp.base_z
                );
            }
            other => panic!("expected Supported with preserved pitch, got {other:?}"),
        }

        let f_ix0 = grid.axes[0].index(0.80) as usize;
        let f_ix1 = grid.axes[0].index(0.95) as usize;
        let f_iy_l = grid.axes[1].index(0.22) as usize;
        let f_iy_r = grid.axes[1].index(-0.22) as usize;
        for ix in f_ix0..=f_ix1 {
            for &iy in &[f_iy_l, f_iy_r] {
                for iz in 2..=6 {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
            }
        }
        let view_kf = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view_kf.query_4wheel_support_pitched([0.50, 0.0], 0.0, 0.95, ref_pitch),
            SupportQuery::Blocked,
            "confirmed air beneath front wheels must return Blocked"
        );
        assert_eq!(
            view_kf.query_4wheel_support_pitched([2.0, 0.0], 0.0, 0.95, ref_pitch),
            SupportQuery::Unobserved,
            "far unobserved terrain without known_free drop-off must return Unobserved"
        );
    }

    #[test]
    fn four_wheel_support_allows_straddled_24cm_stair_riser() {
        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.0, 0.0];
        cfg.aabb_max = [3.0, 1.0, 2.0];
        cfg.robot_pos = [0.5, 0.0, 1.037];

        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(profile);

        let fx0 = grid.axes[0].index(0.80) as usize;
        let fx1 = grid.axes[0].index(0.95) as usize;
        let rx0 = grid.axes[0].index(0.05) as usize;
        let rx1 = grid.axes[0].index(0.20) as usize;
        let ly = grid.axes[1].index(0.22) as usize;
        let ry = grid.axes[1].index(-0.22) as usize;
        for fx in fx0..=fx1 {
            set_bit(&mut sup, sx, sy, fx, ly, grid.axes[2].index(0.96) as usize);
            set_bit(&mut sup, sx, sy, fx, ry, grid.axes[2].index(0.72) as usize);
        }
        for rx in rx0..=rx1 {
            set_bit(&mut sup, sx, sy, rx, ly, grid.axes[2].index(0.48) as usize);
            set_bit(&mut sup, sx, sy, rx, ry, grid.axes[2].index(0.24) as usize);
        }

        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        match view.query_4wheel_support_pitched([0.50, 0.0], 0.0, 1.037, 0.54) {
            SupportQuery::Supported(sp) => {
                assert_eq!(sp.wheels_observed, 4, "expected all 4 straddled wheels observed");
                assert!(
                    sp.roll.abs() > 0.48 && sp.roll.abs() < 0.64,
                    "expected straddled 24 cm stair roll around 29 deg, got {}",
                    sp.roll
                );
            }
            other => panic!("straddled 24 cm stair riser must be Supported, got {other:?}"),
        }

        sup.fill(0);
        for fx in fx0..=fx1 {
            set_bit(&mut sup, sx, sy, fx, ly, grid.axes[2].index(0.42) as usize);
            set_bit(&mut sup, sx, sy, fx, ry, grid.axes[2].index(0.02) as usize);
        }
        for rx in rx0..=rx1 {
            set_bit(&mut sup, sx, sy, rx, ly, grid.axes[2].index(0.42) as usize);
            set_bit(&mut sup, sx, sy, rx, ry, grid.axes[2].index(0.02) as usize);
        }
        let view_cliff = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view_cliff.query_4wheel_support_pitched([0.50, 0.0], 0.0, 0.65, 0.0),
            SupportQuery::Blocked,
            "40 cm lateral drop-off must still return Blocked"
        );
    }

    #[test]
    fn four_wheel_support_climbs_24x28_risers() {
        let (sx, sy, sz, res) = (90usize, 60usize, 60usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-0.5, -1.5, -0.20];
        cfg.aabb_max = [4.0, 1.5, 2.80];

        for ix in 0..sx {
            let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            let step_z = if x < 0.80 {
                0.0
            } else {
                (((x - 0.80) / 0.28).floor() + 1.0) * 0.24
            };
            let iz_top = ((step_z + 0.03 - cfg.aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
            for iy in 6..54 {
                set_bit(&mut sup, sx, sy, ix, iy, iz_top);
            }
        }
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(profile);
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        let ref_pitch = 34.0_f64.to_radians();
        for k in 0..=16 {
            let x = 1.96 + 0.02 * (k as f64);
            let ref_base_z = (x - 0.80) * (0.24 / 0.28) + profile.support_height_m + 0.03;
            match view.query_4wheel_support_pitched([x, 0.0], 0.0, ref_base_z, ref_pitch) {
                SupportQuery::Supported(sp) => {
                    assert_eq!(sp.wheels_observed, 4, "expected 4 wheels on 24x28 stair at x={x:.2}");
                    assert!(sp.pitch > 0.45 && sp.pitch <= 0.92, "unexpected pitch {} at x={x:.2}", sp.pitch);
                }
                other => panic!("24x28 stair stride at x={x:.2} must remain Supported, got {other:?}"),
            }
        }

        let drop_ix0 = grid.axes[0].index(2.20) as usize;
        let drop_ix1 = grid.axes[0].index(2.75) as usize;
        let air_iz0 = grid.axes[2].index(0.40) as usize;
        let air_iz1 = grid.axes[2].index(0.85) as usize;
        for ix in drop_ix0..=drop_ix1 {
            for iy in 6..54 {
                for iz in 0..sz {
                    let lin = (iz * sy + iy) * sx + ix;
                    sup[lin >> 3] &= !(1u8 << (lin & 7));
                }
                for iz in air_iz0..=air_iz1 {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
            }
        }
        let view_drop = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        let base_z = (2.04 - 0.80) * (0.24 / 0.28) + profile.support_height_m + 0.03;
        assert_eq!(
            view_drop.query_4wheel_support_pitched([2.04, 0.0], 0.0, base_z, ref_pitch),
            SupportQuery::Blocked,
            "sheer 0.90 m drop-off beneath front wheels must return Blocked"
        );
    }

    // Oblique stair entry with 3 observed wheels or 1 elevated front wheel stays supported while full-side cliffs block.
    #[test]
    fn support_3wheel_oblique_stair_entry() {
        let (sx, sy, sz, res) = (60usize, 40usize, 36usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.0, -0.60];
        cfg.aabb_max = [2.0, 1.0, 1.20];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(profile);
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };

        let paint = |buf: &mut [u8], cx: f64, cy: f64, cz: f64| {
            let ix0 = grid.axes[0].index(cx - 0.05) as usize;
            let ix1 = grid.axes[0].index(cx + 0.05) as usize;
            let iy0 = grid.axes[1].index(cy - 0.05) as usize;
            let iy1 = grid.axes[1].index(cy + 0.05) as usize;
            let iz = grid.axes[2].index(cz) as usize;
            for ix in ix0..=ix1 {
                for iy in iy0..=iy1 {
                    set_bit(buf, sx, sy, ix, iy, iz);
                }
            }
        };

        let mut sup1 = vec![0u8; bytes];
        paint(&mut sup1, 0.90, 0.22, 0.025);
        paint(&mut sup1, 0.90, -0.22, 0.425);
        paint(&mut sup1, 0.10, -0.22, 0.025);
        let view1 = grid.view(bits).with_surface_layers(&sup1, &obs, &kf);
        match view1.query_4wheel_support_pitched([0.50, 0.0], 0.0, 0.46, 0.0) {
            SupportQuery::Supported(sp) => {
                assert!(sp.roll.abs() < 0.55 && sp.base_z > 0.40, "unexpected 3-wheel pose: {sp:?}");
            }
            other => panic!("3-wheel oblique stair entry must stay Supported, got {other:?}"),
        }

        let mut sup2 = vec![0u8; bytes];
        paint(&mut sup2, 0.90, 0.22, 0.025);
        paint(&mut sup2, 0.90, -0.22, 0.475);
        paint(&mut sup2, 0.10, 0.22, 0.025);
        paint(&mut sup2, 0.10, -0.22, 0.025);
        let view2 = grid.view(bits).with_surface_layers(&sup2, &obs, &kf);
        match view2.query_4wheel_support_pitched([0.50, 0.0], 0.0, 0.46, 0.0) {
            SupportQuery::Supported(sp) => {
                assert!(sp.pitch > 0.15 && sp.roll.abs() < 0.55, "unexpected 4-wheel oblique pose: {sp:?}");
            }
            other => panic!("4-wheel oblique stair entry must stay Supported, got {other:?}"),
        }

        let mut sup3 = vec![0u8; bytes];
        paint(&mut sup3, 0.90, 0.22, 0.025);
        paint(&mut sup3, 0.10, 0.22, 0.025);
        paint(&mut sup3, 0.90, -0.22, -0.425);
        paint(&mut sup3, 0.10, -0.22, -0.425);
        let view3 = grid.view(bits).with_surface_layers(&sup3, &obs, &kf);
        assert_eq!(
            view3.query_4wheel_support_pitched([0.50, 0.0], 0.0, 0.46, 0.0),
            SupportQuery::Blocked,
            "full-side cliff drop-off must return Blocked"
        );
    }
}
