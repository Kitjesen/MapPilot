//! Deterministic 3D twin-cylinder + yaw-rotated OBB voxel collision, braking,
//! terrain-following, and swept-trajectory queries for local navigation.
//!
//! Zero `unsafe` in pure logic: live bitmap slices (`ScanBitmaps`) are borrowed at call sites.

use std::cell::RefCell;
use std::sync::Arc;

use crate::body::{self, LtNavAabb, LtNavVec3, NavTerrain, ObbBox};

pub const BODY_SWEEP_SPACING_M: f64 = 0.01;
const BOUNDARY_EPSILON: f64 = 1e-4;
const CONTACT_EPSILON: f64 = 1e-12;
pub const SURFACE_MAX_DZ_M: f64 = 0.23;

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
    Clear(f64),
    Blocked,
    Missing,
}

#[derive(Clone, Copy, Debug)]
struct SurfaceEndpoints {
    z_front: f64,
    z_rear: f64,
    floor_front: Option<f64>,
    floor_rear: Option<f64>,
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

    /// 4-wide SoA flat twin-cylinder occupancy query matching `twin_cylinder_local`.
    #[inline(always)]
    pub fn twin_cylinder_local_4(
        &self,
        rx: [f32; 4],
        ry: [f32; 4],
        ox: [f32; 4],
        oy: [f32; 4],
    ) -> [i32; 4] {
        [
            self.twin_cylinder_local(rx[0], ry[0], ox[0], oy[0]),
            self.twin_cylinder_local(rx[1], ry[1], ox[1], oy[1]),
            self.twin_cylinder_local(rx[2], ry[2], ox[2], oy[2]),
            self.twin_cylinder_local(rx[3], ry[3], ox[3], oy[3]),
        ]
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
    pub support_bits: &'a [u8],
    pub obstacle_bits: &'a [u8],
    pub known_free_bits: &'a [u8],
    pub support_z_cols: &'a [u128],
    pub obstacle_z_cols: &'a [u128],
}

impl<'a> ScanGridView<'a> {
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
    pub fn surface_cylinder_occupancy_with_z(
        &self,
        center: [f64; 3],
        yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
    ) -> (i32, [f64; 2]) {
        self.grid.surface_cylinder_occupancy_with_z(
            self.bits,
            center,
            yaw,
            pose_pitch,
            support_height_m,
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
    pub fn prediction_intersects_pitched(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        start_z_rear_front: [f64; 2],
        end: [f64; 3],
        end_yaw: f64,
        end_z_rear_front: [f64; 2],
    ) -> bool {
        self.grid.prediction_intersects_pitched(
            start,
            start_yaw,
            start_z_rear_front,
            end,
            end_yaw,
            end_z_rear_front,
        )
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
        use_body_heading: bool,
    ) -> bool {
        self.grid.timed_prediction_intersects_pitched(
            start,
            start_yaw,
            start_z_rear_front,
            end,
            end_yaw,
            end_z_rear_front,
            start_ahead_s,
            end_ahead_s,
            use_body_heading,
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
    pub fn braking_occupancy_pitched_static(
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
            return self
                .braking_occupancy_full_body_impl(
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
                    false,
                    false,
                )
                .0;
        }
        self.grid.braking_occupancy_pitched_static(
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

    /// 3D turn clearance check; uses classified 3D full-body obstacle layers when available so
    /// stair treads in `support_bits` never falsely block turns, falling back to raw twin-cylinder
    /// and box sweeps otherwise.
    pub fn turn_clear(&self, pos: [f64; 3], yaw: f64, target_yaw: f64) -> bool {
        if !self.grid.valid() || !finite_vec3(pos) || !yaw.is_finite() || !target_yaw.is_finite() {
            return false;
        }
        let delta = normalize_angle(target_yaw - yaw);
        const MAX_SUBSTEP_RAD: f64 = 0.25;
        let steps = ((delta.abs() / MAX_SUBSTEP_RAD).ceil() as i32).max(1);
        if self.has_surface_layers() && self.grid.body_profile().is_some() {
            let mut cur_z = pos[2];
            let mut cur_pitch = 0.0;
            let mut cur_roll = 0.0;
            for i in 0..=steps {
                let sample_yaw = if i == steps {
                    target_yaw
                } else {
                    yaw + delta * (i as f64) / (steps as f64)
                };
                match self.query_4wheel_support_pitched([pos[0], pos[1]], sample_yaw, cur_z, cur_pitch)
                {
                    SupportQuery::Supported(sp) => {
                        cur_z = sp.base_z;
                        cur_pitch = sp.pitch;
                        cur_roll = sp.roll;
                    }
                    SupportQuery::Unobserved => {}
                    SupportQuery::Blocked => return false,
                }
                if self.full_body_occupancy_3d(
                    [pos[0], pos[1], cur_z],
                    sample_yaw,
                    cur_pitch,
                    cur_roll,
                ) != 0
                {
                    return false;
                }
            }
            return true;
        }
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
        if self.grid.ensure_measured_cols(self.bits.measured) {
            let cols = self.grid.measured_cols.borrow();
            let band_mask = z_range_mask_u64(iz0 as usize, iz1 as usize);
            for iy in (iy0 as usize)..=(iy1 as usize) {
                let row_off = iy * sx;
                for ix in (ix0 as usize)..=(ix1 as usize) {
                    if (cols.cols[row_off + ix] & band_mask) != 0 {
                        return true;
                    }
                }
            }
            return false;
        }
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
        if self.grid.ensure_measured_cols(self.bits.measured) {
            let cols = self.grid.measured_cols.borrow();
            let band_mask = z_range_mask_u64(0, iz_hi as usize);
            for iy in (iy0 as usize)..=(iy1 as usize) {
                let row_off = iy * sx;
                for ix in (ix0 as usize)..=(ix1 as usize) {
                    if (cols.cols[row_off + ix] & band_mask) != 0 {
                        return true;
                    }
                }
            }
            return false;
        }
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
        let use_cols = self.grid.ensure_measured_cols(self.bits.measured);
        let cols_guard = use_cols.then(|| self.grid.measured_cols.borrow());
        let cols_slice = cols_guard.as_ref().map(|c| c.cols.as_slice());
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
            if let Some(cols) = cols_slice {
                if (cols[xy_off] & z_range_mask_u64(iz0 as usize, iz1 as usize)) != 0 {
                    return true;
                }
            } else {
                for iz in (iz0 as usize)..=(iz1 as usize) {
                    if ScanGrid::measured_linear(self.bits.measured, iz * plane + xy_off) {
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
        let raw = self
            .grid
            .estimate_forward_pitch(self.bits, pos, heading, support_height_m);
        if raw.abs() > 1e-6 || !self.has_surface_layers() {
            return raw;
        }
        // Raw measured probing aborts on >= 0.15 m riser shadows; fall back to classified
        // rising stair support so flat stair approach sees the true uphill pitch.
        self.rising_tread_ahead(pos, heading, 0.0, 1.15)
            .filter(|&p| p > 0.08)
            .unwrap_or(0.0)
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

        let use_sup_cols = (sz as usize) <= 128 && self.support_z_cols.len() >= plane;
        let range_mask = if use_sup_cols {
            z_range_mask_u128(iz_lo, iz_hi)
        } else {
            0
        };
        let best_in_col = |ix: usize, iy: usize, target_z: f64| -> Option<f64> {
            let col = iy * sx_u + ix;
            if use_sup_cols {
                let bits_in_range = self.support_z_cols[col] & range_mask;
                if bits_in_range == 0 {
                    return None;
                }
                // Keep exact IEEE-754 division parity with the raw Z-major bitmap path.
                let f_iz = (target_z - g.aabb_min[2]) / res - 0.5;
                let iz_c = (f_iz.round() as isize).clamp(iz_lo as isize, iz_hi as isize) as usize;
                if (bits_in_range & (1u128 << iz_c)) != 0 {
                    return Some(g.aabb_min[2] + (iz_c as f64 + 0.5) * res);
                }
                let up_mask = if iz_c < 127 {
                    bits_in_range & (u128::MAX << (iz_c + 1))
                } else {
                    0
                };
                let dn_mask = if iz_c > 0 {
                    bits_in_range & (u128::MAX >> (128 - iz_c))
                } else {
                    0
                };
                let up_iz = (up_mask != 0).then(|| up_mask.trailing_zeros() as usize);
                let dn_iz = (dn_mask != 0).then(|| 127 - dn_mask.leading_zeros() as usize);
                let chosen = match (up_iz, dn_iz) {
                    (Some(u), Some(d)) => {
                        let du = u - iz_c;
                        let dd = iz_c - d;
                        if du < dd {
                            u
                        } else if dd < du {
                            d
                        } else if f_iz >= iz_c as f64 {
                            u
                        } else {
                            d
                        }
                    }
                    (Some(u), None) => u,
                    (None, Some(d)) => d,
                    (None, None) => return None,
                };
                return Some(g.aabb_min[2] + (chosen as f64 + 0.5) * res);
            }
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
                let up = (iz_c + step <= iz_hi).then_some(iz_c + step);
                let down = (step <= iz_c - iz_lo).then(|| iz_c - step);
                let (a, b) = if prefer_up { (up, down) } else { (down, up) };
                if let Some(z_w) = a.and_then(check_iz).or_else(|| b.and_then(check_iz)) {
                    return Some(z_w);
                }
            }
            None
        };

        let mut obs_cols: [Option<(usize, f64)>; 4] = [None; 4];
        let mut drop_cols: [Option<(usize, f64)>; 4] = [None; 4];
        let mut drop_count = 0u8;
        let drop_tol = profile.max_step_height_m + 0.05;
        for (wi, &(ox, oy)) in offsets.iter().enumerate() {
            let wx = grid_pt[0] + ox * cyaw - oy * syaw;
            let wy = grid_pt[1] + ox * syaw + oy * cyaw;
            let ix0 = g.axes[0].index(wx);
            let iy0 = g.axes[1].index(wy);
            if ix0 < 0 || ix0 >= sx as i64 || iy0 < 0 || iy0 >= sy as i64 {
                return SupportQuery::Blocked;
            }
            let (ix_u, iy_u) = (ix0 as usize, iy0 as usize);
            let col = iy_u * sx_u + ix_u;
            let wheel_ref_z = ref_floor_z + ox * tan_hint;
            let center_hit = best_in_col(ix_u, iy_u, wheel_ref_z);
            let center_dropped = center_hit.is_none_or(|hz| hz < wheel_ref_z - drop_tol);
            let mut hit = center_hit;
            // If the wheel center cell misses or snaps >0.12 m away (e.g. down through a 1-cell
            // floating-stair ring gap onto a previously scanned lower floor), search the 3x3
            // tire patch so floating stairs over Floor 1 match stairs over open air.
            if hit.is_none_or(|hz| (hz - wheel_ref_z).abs() > 0.12) {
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
            if center_dropped {
                drop_cols[wi] = Some((col, wheel_ref_z));
                drop_count += 1;
            }
            if let Some(z_w) = hit {
                wz_arr[wi] = Some(z_w);
                if !center_dropped {
                    obs_cols[wi] = Some((col, z_w));
                }
                observed += 1;
            }
        }
        if has_kf && drop_count > 0 {
            let col_has_kf_band = |col: usize, z_lo: f64, z_hi: f64| -> bool {
                let raw_lo = g.axes[2].index(z_lo);
                let raw_hi = g.axes[2].index(z_hi);
                if raw_hi < 0 || raw_lo >= sz as i64 || raw_lo > raw_hi {
                    return false;
                }
                let lo = raw_lo.clamp(0, sz as i64 - 1) as usize;
                let hi = raw_hi.clamp(0, sz as i64 - 1) as usize;
                for iz in lo..=hi {
                    let lin = iz * plane + col;
                    if (self.known_free_bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                        return true;
                    }
                }
                false
            };
            // On open-underside floating stairs or thin elevated decks over a scanned lower floor,
            // observed wheels already sit above under-slab `known_free`; distinguish real deck
            // openings (e.g. Floor 2 stairwell) by rays piercing the deck plane itself.
            // Check every center-dropped wheel even when a 3x3 neighbor snap recovered `hit`
            // so a solid edge 1 cell away cannot override plane-piercing opening evidence.
            // Over floating slabs, plane-piercing `known_free` vetoes without requiring deep
            // same-column `known_free`, because oblique rays can exit the column above `drop_tol`.
            let obs_under_slab_air = obs_cols.iter().flatten().any(|&(col, z_w)| {
                col_has_kf_band(col, z_w - max_dz - 0.15, z_w - drop_tol)
            });
            for &(col, wheel_ref_z) in drop_cols.iter().flatten() {
                let pierced_drop = if obs_under_slab_air {
                    // Stay at or below the slab voxel itself so room-air known_free at iz + 1
                    // above the tread never triggers a false floating-deck block.
                    col_has_kf_band(col, wheel_ref_z - 0.06, wheel_ref_z)
                } else {
                    col_has_kf_band(col, wheel_ref_z - max_dz - 0.15, wheel_ref_z - drop_tol)
                };
                if pierced_drop {
                    return SupportQuery::Blocked;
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
            let z_l = pair_avg(wz_arr[0], wz_arr[2]);
            let z_r_side = pair_avg(wz_arr[1], wz_arr[3]);
            // Require both lateral sides for 2-wheel near-field support so a half-off side cliff
            // beyond 0.18 m stays Unobserved while occluded front/rear stair axles remain Supported.
            let near_startup = (observed >= 2
                && z_l.is_some()
                && z_r_side.is_some()
                && dist_from_robot <= 0.85)
                || (observed >= 1 && dist_from_robot <= 0.18);
            if near_startup {
                let z_f = pair_avg(wz_arr[0], wz_arr[1]);
                let z_r = pair_avg(wz_arr[2], wz_arr[3]);
                let (mean_floor, pitch) = match (z_f, z_r) {
                    (Some(zf), Some(zr)) => (0.5 * (zf + zr), ((zf - zr) / (2.0 * wb_xy)).atan()),
                    (None, Some(zr)) => (zr + wb_xy * tan_hint, pitch_hint),
                    (Some(zf), None) => (zf - wb_xy * tan_hint, pitch_hint),
                    (None, None) => return SupportQuery::Unobserved,
                };
                let roll = match (z_l, z_r_side) {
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

        let check_obb = |bits: &[u8], z_cols: &[u128], x_hl: f64, y_hw: f64, z_min: f64, z_max: f64| -> i32 {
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
            if sz_u <= 128 && z_cols.len() >= plane {
                let z_mask = z_range_mask_u128(iz0, iz1);
                for iy in iy0..=iy1 {
                    let vy = g.aabb_min[1] + (iy as f64 + 0.5) * res - cg[1];
                    let (yx, yy, yz) = (vy * ex[1], vy * ey[1], vy * ez[1]);
                    let row_col = iy * sx;
                    for ix in ix0..=ix1 {
                        let mut col_bits = z_cols[row_col + ix] & z_mask;
                        if col_bits == 0 {
                            continue;
                        }
                        let vx = x_base_w + (ix as f64) * res;
                        let (vx_x, vx_y, vx_z) = (vx * ex[0], vx * ey[0], vx * ez[0]);
                        while col_bits != 0 {
                            let iz = col_bits.trailing_zeros() as usize;
                            col_bits &= col_bits - 1;
                            // Match raw-bitmap coordinate arithmetic and summation order exactly.
                            let vz = g.aabb_min[2] + (iz as f64 + 0.5) * res - cg[2];
                            let bx = (vx_x + (yx + vz * ex[2])).abs();
                            let by = (vx_y + (yy + vz * ey[2])).abs();
                            let bz = (vx_z + (yz + vz * ez[2])).abs();
                            if bx <= hx_lim && by <= hy_lim && bz <= hz_lim {
                                return 1;
                            }
                        }
                    }
                }
                return 0;
            }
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
            self.obstacle_z_cols,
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
            self.obstacle_z_cols,
            profile.upper_half_length_m,
            profile.upper_half_width_m,
            -profile.upper_clearance_below_m,
            profile.upper_clearance_above_m,
        )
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
        if sx == 0 || sy == 0 || sz == 0 {
            return None;
        }
        let plane = sx * sy;
        let gp = g.to_grid_point(pos);
        let gyaw = heading + g.grid_from_planning_yaw;
        let (sh, ch) = gyaw.sin_cos();
        let floor_z = gp[2] - profile.support_height_m;
        let has_kf = self.known_free_bits.len() * 8 >= g.cell_count;
        let use_sup_cols = sz <= 128 && self.support_z_cols.len() >= plane;
        let col_has_kf = |ix: usize, iy: usize, z_lo: f64, z_hi: f64| -> bool {
            if !has_kf {
                return false;
            }
            let r_lo = g.axes[2].index(z_lo);
            let r_hi = g.axes[2].index(z_hi);
            if r_hi < 0 || r_lo >= sz as i64 || r_lo > r_hi {
                return false;
            }
            let lo = r_lo.clamp(0, sz as i64 - 1) as usize;
            let hi = r_hi.clamp(0, sz as i64 - 1) as usize;
            let col = iy * sx + ix;
            for iz in lo..=hi {
                let lin = iz * plane + col;
                if (self.known_free_bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                    return true;
                }
            }
            false
        };
        let min_rise = floor_z + 0.06;
        let max_rise = floor_z + (profile.max_step_height_m * 2.2).max(0.55);
        let rise_lo_r = g.axes[2].index(min_rise);
        let rise_hi_r = g.axes[2].index(max_rise);
        if rise_hi_r < 0 || rise_lo_r >= sz as i64 || rise_lo_r > rise_hi_r {
            return None;
        }
        let rise_lo = rise_lo_r.clamp(0, sz as i64 - 1) as usize;
        let rise_hi = rise_hi_r.clamp(0, sz as i64 - 1) as usize;
        let rise_mask = if use_sup_cols {
            z_range_mask_u128(rise_lo, rise_hi)
        } else {
            0
        };
        let sup_rise_z = |ix: usize, iy: usize| -> Option<f64> {
            let col = iy * sx + ix;
            if use_sup_cols {
                let bits = self.support_z_cols[col] & rise_mask;
                if bits == 0 {
                    return None;
                }
                let iz = bits.trailing_zeros() as usize;
                return Some(g.aabb_min[2] + (iz as f64 + 0.5) * res);
            }
            for iz in rise_lo..=rise_hi {
                let lin = iz * plane + col;
                if (self.support_bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                    return Some(g.aabb_min[2] + (iz as f64 + 0.5) * res);
                }
            }
            None
        };
        let c_ix = g.axes[0].index(gp[0]);
        let c_iy = g.axes[1].index(gp[1]);
        let on_floating_slab = c_ix >= 0
            && c_ix < sx as i64
            && c_iy >= 0
            && c_iy < sy as i64
            && col_has_kf(c_ix as usize, c_iy as usize, floor_z - 0.30, floor_z - 0.10);
        // Keep the drop-off known_free band strictly below room air (iz_floor + 1): on solid
        // ground check below floor_iz; on floating slabs check up to floor_iz itself.
        let (drop_lo, drop_hi) = if on_floating_slab {
            (floor_z - 0.06, floor_z)
        } else {
            (floor_z - 0.30, floor_z - res)
        };
        let lat_off = (0.5 * profile.track_half_m).max(0.08);
        let step_d = res.max(0.05);
        let dist_cap = max_dist_m.clamp(0.10, 1.15);
        let steps = (dist_cap / step_d).ceil() as usize;
        let pitch_hint = if ref_pitch.is_finite() {
            ref_pitch.clamp(0.0, 0.65)
        } else {
            0.0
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
            if col_has_kf(ix as usize, iy as usize, drop_lo, drop_hi) {
                return None;
            }
            let center_z = sup_rise_z(ix as usize, iy as usize);
            let side_z = |sgn: f64| -> Option<f64> {
                let sx_p = fx - sgn * lat_off * sh;
                let sy_p = fy + sgn * lat_off * ch;
                let six = g.axes[0].index(sx_p);
                let siy = g.axes[1].index(sy_p);
                if six < 0 || six >= sx as i64 || siy < 0 || siy >= sy as i64 {
                    return None;
                }
                sup_rise_z(six as usize, siy as usize)
            };
            let hit_z = match (center_z, side_z(1.0), side_z(-1.0)) {
                (Some(cz), _, _) => Some(cz),
                (None, Some(lz), Some(rz)) if (lz - rz).abs() <= profile.max_step_height_m => {
                    Some(0.5 * (lz + rz))
                }
                _ => None,
            };
            if let Some(hz) = hit_z {
                let pitch = (hz - floor_z).atan2(d.max(res)).max(pitch_hint).clamp(0.18, 0.65);
                return Some(pitch);
            }
        }
        None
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
            true,
            false,
        );
        if st != 0 { st } else { dn }
    }

    #[allow(clippy::too_many_arguments)]
    fn braking_occupancy_full_body_impl(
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
        check_predictions: bool,
        split_static_dyn: bool,
    ) -> (i32, i32) {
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
                check_predictions,
                split_static_dyn,
            );
        };
        let init_pose = self.query_4wheel_support_pitched(
            [body_pos[0], body_pos[1]],
            body_yaw,
            body_pos[2],
            pose_pitch,
        );
        let (init_pitch, init_roll) = match init_pose {
            SupportQuery::Supported(sp) => (sp.pitch, sp.roll),
            _ => (pose_pitch, 0.0),
        };
        let start_occ = self.full_body_occupancy_3d(body_pos, body_yaw, init_pitch, init_roll);
        if start_occ != 0 {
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
        let check_dyn = check_predictions && !g.predictions.is_empty();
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
        let bridge_m = profile.wheelbase_half_m.clamp(0.25, 0.42);
        let mut unobs_dist = 0.0_f64;
        let mut unobs_dz = 0.0_f64;
        let mut dyn_hit = false;
        for i in 1..=samples {
            let elapsed = duration * (i as f64) / (samples as f64);
            let braking = 0.0_f64.max(elapsed - reaction_s);
            let time = if stop_time > 0.0 {
                elapsed - 0.5 * braking * braking / stop_time
            } else {
                elapsed
            };
            let (nx, ny, next_yaw) = xy_yaw_at(time);
            let (next_pos, cur_pitch, cur_roll) = match self.query_4wheel_support_pitched(
                [nx, ny],
                next_yaw,
                prev_pos[2],
                prev_pitch,
            ) {
                SupportQuery::Supported(sp) => {
                    prev_pitch = sp.pitch;
                    unobs_dist = 0.0;
                    unobs_dz = 0.0;
                    ([nx, ny, sp.base_z], sp.pitch, sp.roll)
                }
                // Cap unobserved bridging so slopes never brake across unbounded cliff voids;
                // allow short occluded riser shadows only when a verified rising tread sits ahead.
                SupportQuery::Unobserved => {
                    let step_xy = (nx - prev_pos[0]).hypot(ny - prev_pos[1]);
                    let step_fwd = (nx - prev_pos[0]) * prev_yaw.cos()
                        + (ny - prev_pos[1]) * prev_yaw.sin();
                    let pitched_bridge = (prev_pitch.abs() > 0.16 || pose_pitch.abs() > 0.16)
                        && unobs_dist < bridge_m
                        && unobs_dist + step_xy <= bridge_m;
                    let flat_bridge_m = 0.45_f64;
                    // Bridge flat-ground LiDAR ring shadows only when real floor support resumes
                    // ahead; an unbounded flat cliff/ledge with no floor beyond stays blocked.
                    let flat_shadow_bridge = !pitched_bridge
                        && prev_pitch.abs() <= 0.16
                        && pose_pitch.abs() <= 0.16
                        && unobs_dist < flat_bridge_m
                        && unobs_dist + step_xy <= flat_bridge_m
                        && step_xy > 1e-6
                        && {
                            let inv = 1.0 / step_xy;
                            let ux = (nx - prev_pos[0]) * inv;
                            let uy = (ny - prev_pos[1]) * inv;
                            [0.30_f64, 0.55].iter().any(|&look| {
                                matches!(
                                    self.query_4wheel_support_pitched(
                                        [nx + ux * look, ny + uy * look],
                                        next_yaw,
                                        prev_pos[2],
                                        prev_pitch,
                                    ),
                                    SupportQuery::Supported(_)
                                )
                            })
                        };
                    let stair_bridge_m = (bridge_m + 0.20).min(0.60);
                    let rising_ahead = if !pitched_bridge
                        && step_fwd > 0.0
                        && unobs_dist < stair_bridge_m
                        && unobs_dist + step_xy <= stair_bridge_m
                    {
                        // Scan past the front axle (wheelbase_half_m) plus remaining bridge span.
                        let scan_dist = (profile.wheelbase_half_m
                            + (stair_bridge_m - unobs_dist).max(0.25))
                        .min(1.15);
                        self.rising_tread_ahead(prev_pos, next_yaw, prev_pitch, scan_dist)
                    } else {
                        None
                    };
                    if pitched_bridge || rising_ahead.is_some() {
                        let eff_pitch = rising_ahead
                            .filter(|_| prev_pitch <= 0.16)
                            .unwrap_or(prev_pitch);
                        if rising_ahead.is_some() && eff_pitch > prev_pitch {
                            prev_pitch = eff_pitch;
                        }
                        let raw_dz =
                            (step_fwd * eff_pitch.tan().clamp(-0.85, 0.85)).clamp(-0.10, 0.10);
                        let next_udz = (unobs_dz + raw_dz).clamp(-0.26, 0.26);
                        let nz = prev_pos[2] + (next_udz - unobs_dz);
                        unobs_dz = next_udz;
                        unobs_dist += step_xy;
                        ([nx, ny, nz], eff_pitch, 0.0)
                    } else if flat_shadow_bridge {
                        // Bridge short flat-ground LiDAR ring shadows (<= 0.35 m) without
                        // emergency-braking, while unbounded flat ledges still block past 0.35 m.
                        unobs_dist += step_xy;
                        ([nx, ny, prev_pos[2]], prev_pitch, 0.0)
                    } else {
                        return (1, i32::from(dyn_hit));
                    }
                }
                _ => return (1, i32::from(dyn_hit)),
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
            if occ != 0 {
                return (occ, i32::from(dyn_hit));
            }
            prev_pos = next_pos;
            prev_yaw = next_yaw;
            prev_time = elapsed;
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
        if max_span > 0.0 && dz.abs() >= 0.09 {
            (dz / max_span).atan().clamp(-0.65, 0.65)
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
            let mid = [
                0.5 * (pos[0] + terrain_target[0]),
                0.5 * (pos[1] + terrain_target[1]),
                0.5 * (pos[2] + terrain_target[2]),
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
        if !support_height_m.is_finite()
            || support_height_m <= 0.05
            || self.bits.measured.is_empty()
        {
            return self.escape_clear(pos, yaw, target)
                && self.box_sweep_clear(pos, yaw, target, yaw);
        }
        let terrain_target =
            self.follow_surface_endpoint(pos, [target[0], target[1]], support_height_m);
        if self.has_surface_layers() && self.grid.body_profile().is_some() {
            if self.prediction_intersects_surface(
                pos,
                yaw,
                terrain_target,
                yaw,
                0.0,
                support_height_m,
            ) || self.grid.no_go_sweep(pos, yaw, terrain_target, yaw)
            {
                return false;
            }
            let dist = (terrain_target[0] - pos[0]).hypot(terrain_target[1] - pos[1]);
            let steps = ((dist / 0.10).ceil() as i32).max(1);
            let mut cur_z = pos[2];
            let mut cur_pitch = 0.0;
            let mut cur_roll = 0.0;
            for i in 1..=steps {
                let t = (i as f64) / (steps as f64);
                let sx = pos[0] + t * (terrain_target[0] - pos[0]);
                let sy = pos[1] + t * (terrain_target[1] - pos[1]);
                match self.query_4wheel_support_pitched([sx, sy], yaw, cur_z, cur_pitch) {
                    SupportQuery::Supported(sp) => {
                        cur_z = sp.base_z;
                        cur_pitch = sp.pitch;
                        cur_roll = sp.roll;
                    }
                    SupportQuery::Unobserved => {}
                    SupportQuery::Blocked => return false,
                }
                if self.full_body_occupancy_3d([sx, sy, cur_z], yaw, cur_pitch, cur_roll) != 0 {
                    return false;
                }
            }
            return true;
        }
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
        if self.has_surface_layers() && self.grid.body_profile().is_some() {
            let dist = (terrain_target[0] - pos[0]).hypot(terrain_target[1] - pos[1]);
            let steps = ((dist / 0.15).ceil() as i32).max(1);
            for i in 1..=steps {
                let t = (i as f64) / (steps as f64);
                let sample = [
                    pos[0] + t * (terrain_target[0] - pos[0]),
                    pos[1] + t * (terrain_target[1] - pos[1]),
                    pos[2] + t * (terrain_target[2] - pos[2]),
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
        self.escape_ground_supported(pos, terrain_target, support_height_m)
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

#[inline(always)]
fn load_le_u64(src: &[u8], offset: usize) -> u64 {
    let mut bytes = [0u8; 8];
    bytes.copy_from_slice(&src[offset..offset + 8]);
    u64::from_le_bytes(bytes)
}

#[derive(Clone, Default)]
struct MeasuredColsCache {
    valid: bool,
    src_ptr: usize,
    src_len: usize,
    cols: Vec<u64>,
}

#[inline(always)]
fn z_range_mask_u64(lo: usize, hi: usize) -> u64 {
    debug_assert!(lo <= hi && hi < 64);
    (u64::MAX >> (63 - hi)) & (u64::MAX << lo)
}

#[inline(always)]
fn z_range_mask_u128(lo: usize, hi: usize) -> u128 {
    debug_assert!(lo <= hi && hi < 128);
    (u128::MAX >> (127 - hi)) & (u128::MAX << lo)
}

/// Transpose sparse Z-major surface bitmap (`sz <= 128`) into 1 `u128` per `(x, y)` column
/// via 64-bit word scanning so empty 64-voxel spans skip in 1 cycle.
pub fn build_z_cols_u128(bits: &[u8], sx: usize, sy: usize, sz: usize, cols: &mut Vec<u128>) {
    let plane = sx.saturating_mul(sy);
    if plane == 0 || sz == 0 || sz > 128 || bits.len().saturating_mul(8) < plane.saturating_mul(sz)
    {
        cols.clear();
        return;
    }
    cols.clear();
    cols.resize(plane, 0);
    let avail_bytes = bits.len();
    for iz in 0..sz {
        let z_bit = 1u128 << iz;
        let slice_bit_start = iz * plane;
        let byte_start = slice_bit_start >> 3;
        if byte_start >= avail_bytes {
            break;
        }
        let shift = (slice_bit_start & 7) as u32;
        if shift == 0 {
            let full_words = (plane >> 6).min((avail_bytes - byte_start) >> 3);
            for w_idx in 0..full_words {
                let mut w = load_le_u64(bits, byte_start + (w_idx << 3));
                if w != 0 {
                    let base_xy = w_idx << 6;
                    while w != 0 {
                        let b = w.trailing_zeros() as usize;
                        w &= w - 1;
                        cols[base_xy + b] |= z_bit;
                    }
                }
            }
            let mut xy = full_words << 6;
            while xy < plane {
                let lin = slice_bit_start + xy;
                let byte_idx = lin >> 3;
                if byte_idx >= avail_bytes {
                    break;
                }
                if (bits[byte_idx] & (1u8 << (lin & 7))) != 0 {
                    cols[xy] |= z_bit;
                }
                xy += 1;
            }
        } else {
            let inv_shift = 64 - shift;
            let safe_words = if avail_bytes >= byte_start + 9 {
                (plane >> 6).min((avail_bytes - byte_start - 9) / 8 + 1)
            } else {
                0
            };
            for w_idx in 0..safe_words {
                let bp = byte_start + (w_idx << 3);
                let mut w = (load_le_u64(bits, bp) >> shift)
                    | ((bits[bp + 8] as u64) << inv_shift);
                if w != 0 {
                    let base_xy = w_idx << 6;
                    while w != 0 {
                        let b = w.trailing_zeros() as usize;
                        w &= w - 1;
                        cols[base_xy + b] |= z_bit;
                    }
                }
            }
            let mut xy = safe_words << 6;
            while xy < plane {
                let lin = slice_bit_start + xy;
                let byte_idx = lin >> 3;
                if byte_idx >= avail_bytes {
                    break;
                }
                if (bits[byte_idx] & (1u8 << (lin & 7))) != 0 {
                    cols[xy] |= z_bit;
                }
                xy += 1;
            }
        }
    }
}

/// Transpose sparse Z-major measured bitmap (`sz <= 64`) into 1 `u64` per `(x, y)` column
/// via 64-bit word scanning so empty 64-voxel spans skip in 1 cycle.
fn build_measured_cols(measured: &[u8], sx: usize, sy: usize, sz: usize, cols: &mut Vec<u64>) {
    let plane = sx * sy;
    cols.clear();
    cols.resize(plane, 0);
    let avail_bytes = measured.len();
    for iz in 0..sz {
        let z_bit = 1u64 << iz;
        let slice_bit_start = iz * plane;
        let byte_start = slice_bit_start >> 3;
        if byte_start >= avail_bytes {
            break;
        }
        let shift = (slice_bit_start & 7) as u32;
        if shift == 0 {
            let full_words = (plane >> 6).min((avail_bytes - byte_start) >> 3);
            for w_idx in 0..full_words {
                let mut w = load_le_u64(measured, byte_start + (w_idx << 3));
                if w != 0 {
                    let base_xy = w_idx << 6;
                    while w != 0 {
                        let b = w.trailing_zeros() as usize;
                        w &= w - 1;
                        cols[base_xy + b] |= z_bit;
                    }
                }
            }
            let mut xy = full_words << 6;
            while xy < plane {
                let lin = slice_bit_start + xy;
                let byte_idx = lin >> 3;
                if byte_idx >= avail_bytes {
                    break;
                }
                if (measured[byte_idx] & (1u8 << (lin & 7))) != 0 {
                    cols[xy] |= z_bit;
                }
                xy += 1;
            }
        } else {
            let inv_shift = 64 - shift;
            let safe_words = if avail_bytes >= byte_start + 9 {
                (plane >> 6).min((avail_bytes - byte_start - 9) / 8 + 1)
            } else {
                0
            };
            for w_idx in 0..safe_words {
                let bp = byte_start + (w_idx << 3);
                let mut w = (load_le_u64(measured, bp) >> shift)
                    | ((measured[bp + 8] as u64) << inv_shift);
                if w != 0 {
                    let base_xy = w_idx << 6;
                    while w != 0 {
                        let b = w.trailing_zeros() as usize;
                        w &= w - 1;
                        cols[base_xy + b] |= z_bit;
                    }
                }
            }
            let mut xy = safe_words << 6;
            while xy < plane {
                let lin = slice_bit_start + xy;
                let byte_idx = lin >> 3;
                if byte_idx >= avail_bytes {
                    break;
                }
                if (measured[byte_idx] & (1u8 << (lin & 7))) != 0 {
                    cols[xy] |= z_bit;
                }
                xy += 1;
            }
        }
    }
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
    measured_cols: RefCell<MeasuredColsCache>,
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
            measured_cols: RefCell::new(MeasuredColsCache::default()),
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

    #[inline]
    fn ensure_measured_cols(&self, measured: &[u8]) -> bool {
        if self.size_x <= 0
            || self.size_y <= 0
            || self.size_z <= 0
            || self.size_z > 64
            || measured.is_empty()
        {
            return false;
        }
        let ptr = measured.as_ptr() as usize;
        let len = measured.len();
        {
            let c = self.measured_cols.borrow();
            if c.valid && c.src_ptr == ptr && c.src_len == len {
                return true;
            }
        }
        let mut c = self.measured_cols.borrow_mut();
        build_measured_cols(
            measured,
            self.size_x as usize,
            self.size_y as usize,
            self.size_z as usize,
            &mut c.cols,
        );
        c.src_ptr = ptr;
        c.src_len = len;
        c.valid = true;
        true
    }

    #[allow(clippy::too_many_arguments)]
    #[inline(always)]
    fn probe_surface_column_u64(
        &self,
        col: u64,
        ref_z: f64,
        ref_floor_z: f64,
        ref_floor_iz: i64,
        head_above_floor: f64,
        quant_max_dz: f64,
        z_hi: usize,
        search_mask: u64,
        above_mask: u64,
    ) -> SurfaceProbe {
        let search_bits = col & search_mask;
        if search_bits == 0 {
            if (col & above_mask) != 0 {
                return SurfaceProbe::Blocked;
            }
            return SurfaceProbe::Missing;
        }
        let sz = self.size_z as usize;
        let floor_iz = (63 - search_bits.leading_zeros()) as usize;
        let floor_z = self.aabb_min[2] + (floor_iz as f64 + 0.5) * self.resolution;
        if (floor_z - ref_floor_z).abs() > quant_max_dz + 1e-6 {
            return SurfaceProbe::Blocked;
        }
        if floor_iz == z_hi && floor_iz + 1 < sz && (col & (1u64 << (floor_iz + 1))) != 0 {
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
        if obs_lo <= obs_hi && (col & z_range_mask_u64(obs_lo as usize, obs_hi as usize)) != 0 {
            return SurfaceProbe::Blocked;
        }
        if floor_iz as i64 == ref_floor_iz
            || (floor_z - ref_floor_z).abs() <= 0.5 * self.resolution + 1e-6
        {
            return SurfaceProbe::Clear(ref_z);
        }
        SurfaceProbe::Clear(ref_z + (floor_z - ref_floor_z).clamp(-quant_max_dz, quant_max_dz))
    }

    #[allow(clippy::too_many_arguments)]
    fn probe_surface_column(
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
    fn probe_surface_z(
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
    fn probe_surface_z_ring(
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
        if self.ensure_measured_cols(bits.measured) {
            let cols = self.measured_cols.borrow();
            let cols = cols.cols.as_slice();
            let sx = self.size_x as usize;
            let head_above_floor = support_height_m + self.clearance_above.max(0.10);
            let search_mask = z_range_mask_u64(z_lo, z_hi);
            let obs_hi_ref = self.axes[2]
                .index(ref_floor_z + head_above_floor)
                .clamp(-1, sz as i64 - 1);
            let above_lo = (z_hi as i64 + 1).min(sz as i64);
            let above_mask = if above_lo <= obs_hi_ref {
                z_range_mask_u64(above_lo as usize, obs_hi_ref as usize)
            } else {
                0
            };
            let center = self.probe_surface_column_u64(
                cols[(iy as usize) * sx + (ix as usize)],
                ref_z,
                ref_floor_z,
                ref_floor_iz,
                head_above_floor,
                quant_max_dz,
                z_hi,
                search_mask,
                above_mask,
            );
            if center != SurfaceProbe::Missing {
                return center;
            }
            let mut saw_blocked = false;
            for r in 1..=max_ring {
                let mut sum_dz = 0.0_f64;
                let mut count = 0usize;
                for dy in -r..=r {
                    let ny = iy + dy;
                    if ny < 0 || ny >= self.size_y as i64 {
                        continue;
                    }
                    let row_off = (ny as usize) * sx;
                    let on_y_edge = dy.abs() == r;
                    for dx in -r..=r {
                        if !on_y_edge && dx.abs() != r {
                            continue;
                        }
                        let nx = ix + dx;
                        if nx < 0 || nx >= self.size_x as i64 {
                            continue;
                        }
                        match self.probe_surface_column_u64(
                            cols[row_off + (nx as usize)],
                            ref_z,
                            ref_floor_z,
                            ref_floor_iz,
                            head_above_floor,
                            quant_max_dz,
                            z_hi,
                            search_mask,
                            above_mask,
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
            return if saw_blocked {
                SurfaceProbe::Blocked
            } else {
                SurfaceProbe::Missing
            };
        }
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

    /// Follow terrain elevation using front/rear wheelbase support along confirmed
    /// stair `pitch` (`|pitch| > 0.08`) and extrapolate only across LiDAR-shadowed `Missing` treads.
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
        self.follow_surface_z_probed(
            bits,
            x,
            y,
            yaw,
            ref_z,
            support_height_m,
            max_dz,
            step_fwd_m,
            pitch,
        )
        .0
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

    fn surface_cylinder_z_endpoints(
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
    fn surface_cylinder_z_endpoints_anchored(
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
    fn shin_voxel_blocked(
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
        let use_cols = self.ensure_measured_cols(bits.measured);
        let cols_guard = use_cols.then(|| self.measured_cols.borrow());
        let cols_slice = cols_guard.as_ref().map(|c| c.cols.as_slice());
        let band_mask = if use_cols {
            z_range_mask_u64(iz_lo as usize, iz_hi as usize)
        } else {
            0
        };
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
                let col_hit = if let Some(cols) = cols_slice {
                    (cols[xy_lin] & band_mask) != 0
                } else {
                    let mut hit = false;
                    for iz in (iz_lo as usize)..=(iz_hi as usize) {
                        if Self::measured_linear(bits.measured, iz * plane + xy_lin) {
                            hit = true;
                            break;
                        }
                    }
                    hit
                };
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
    fn evaluate_surface_endpoints(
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

    /// Twin-cylinder occupancy aligned to local measured terrain slope (or `pose_pitch` on sparse scans),
    /// returning `(occupancy, [z_rear, z_front])` so callers can reuse lifted surface endpoints for
    /// pitched dynamic prediction checks without re-probing terrain.
    pub fn surface_cylinder_occupancy_with_z(
        &self,
        bits: ScanBitmaps<'_>,
        center: [f64; 3],
        yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
    ) -> (i32, [f64; 2]) {
        if !self.valid || !yaw.is_finite() || !pose_pitch.is_finite() || !finite_vec3(center) {
            return (-1, [center[2], center[2]]);
        }
        let z_half = if pose_pitch.abs() > 0.08 {
            self.cylinder_offset * pose_pitch.sin()
        } else {
            0.0
        };
        let fallback_z_rf = [center[2] - z_half, center[2] + z_half];
        let (sy, cy) = yaw.sin_cos();
        let terrain_aware = support_height_m.is_finite()
            && support_height_m > 0.05
            && self.cylinder_offset > 1e-6;
        if !terrain_aware || bits.measured.is_empty() {
            return (
                self.cylinder_occupancy_pitched(bits, center, yaw, cy, sy, z_half),
                fallback_z_rf,
            );
        }
        if !self.check_obstacle {
            let occ = if !self.no_go_boxes.is_empty() && self.no_go_pose(center, yaw, 0.0) {
                1
            } else {
                0
            };
            return (occ, fallback_z_rf);
        }
        let Some(ep) = self.surface_cylinder_z_endpoints(
            bits,
            center,
            cy,
            sy,
            pose_pitch,
            support_height_m,
        ) else {
            return (1, fallback_z_rf);
        };
        let (lifted_ep, occ) =
            self.evaluate_surface_endpoints(bits, center, yaw, cy, sy, ep, support_height_m);
        (occ, [lifted_ep.z_rear, lifted_ep.z_front])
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
        self.surface_cylinder_occupancy_with_z(bits, center, yaw, pose_pitch, support_height_m)
            .0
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
            false,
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
        _use_body_heading: bool,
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
        let max_dz = (distance_2d(start_pos, end) * 0.80 + 0.22).max(0.30);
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
    fn braking_occupancy_impl(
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

    #[inline]
    fn solve_braking_tau_scale(tau_clear: f64, reaction_s: f64, stop_time_1: f64) -> f64 {
        if tau_clear <= 0.0 {
            return 0.0;
        }
        let disc = (reaction_s * reaction_s + 2.0 * stop_time_1 * tau_clear).max(0.0);
        let denom = reaction_s + disc.sqrt();
        if denom <= 1e-12 {
            return 1.0;
        }
        (2.0 * tau_clear / denom).clamp(0.0, 1.0)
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
            return 0.0;
        }
        // Exact single-pass tau-prefix solver: for static obstacles, scaling `(vx, vy, wz)` by `s`
        // traces the identical spatial curve `(x(tau), y(tau), yaw(tau))` up to
        // `tau_max(s) = s * reaction_s + 0.5 * s^2 * stop_time_1`.
        if self.predictions.is_empty() {
            let speed = vx.hypot(vy);
            if speed <= 1e-12 && wz.abs() <= 1e-12 {
                let occ = self.braking_occupancy(
                    bits,
                    body_pos,
                    body_yaw,
                    0.0,
                    0.0,
                    0.0,
                    reaction_s,
                    linear_decel,
                    yaw_decel,
                );
                return if occ == 0 { 1.0 } else { 0.0 };
            }
            if self.cylinder_occupancy(bits, body_pos, body_yaw) != 0 {
                return 0.0;
            }
            let stop_time = (speed / linear_decel).max(wz.abs() / yaw_decel);
            let effective_duration = reaction_s + 0.5 * stop_time;
            let res = self.effective_resolution();
            let (body_sin, body_cos) = body_yaw.sin_cos();
            let swept_length = (speed + self.cylinder_offset * wz.abs()) * effective_duration;
            let sampling_spacing = (0.5 * res).max(1e-3);
            let samples = 1.max(
                (swept_length / sampling_spacing)
                    .max(wz.abs() * effective_duration / 0.05)
                    .ceil() as i32,
            );
            let pose_at = |tau: f64| -> ([f64; 3], f64) {
                let angle = wz * tau;
                let (mut x, mut y) = (vx * tau, vy * tau);
                if wz.abs() > 1e-6 {
                    x = (vx * angle.sin() + vy * (angle.cos() - 1.0)) / wz;
                    y = (vx * (1.0 - angle.cos()) + vy * angle.sin()) / wz;
                }
                (
                    [
                        body_pos[0] + body_cos * x - body_sin * y,
                        body_pos[1] + body_sin * x + body_cos * y,
                        body_pos[2],
                    ],
                    body_yaw + angle,
                )
            };
            let mut prev_tau = 0.0_f64;
            let mut prev_pos = body_pos;
            let mut prev_yaw = body_yaw;
            for i in 1..=samples {
                let tau = effective_duration * (i as f64) / (samples as f64);
                let (next_pos, next_yaw) = pose_at(tau);
                if self.measured_segment_occupancy(bits, prev_pos, prev_yaw, next_pos, next_yaw)
                    != 0
                {
                    let mut lo_tau = prev_tau;
                    let mut hi_tau = tau;
                    let mut lo_pos = prev_pos;
                    let mut lo_yaw = prev_yaw;
                    for _ in 0..3 {
                        let mid_tau = 0.5 * (lo_tau + hi_tau);
                        let (mp, my) = pose_at(mid_tau);
                        if self.measured_segment_occupancy(bits, lo_pos, lo_yaw, mp, my) == 0 {
                            lo_tau = mid_tau;
                            lo_pos = mp;
                            lo_yaw = my;
                        } else {
                            hi_tau = mid_tau;
                        }
                    }
                    return Self::solve_braking_tau_scale(lo_tau, reaction_s, stop_time);
                }
                prev_tau = tau;
                prev_pos = next_pos;
                prev_yaw = next_yaw;
            }
            return 1.0;
        }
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
            true,
            false,
        );
        if st != 0 { st } else { dn }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn braking_occupancy_pitched_static(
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
            false,
            false,
        )
        .0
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
            true,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn braking_occupancy_pitched_impl(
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
        check_predictions: bool,
        split_static_dyn: bool,
    ) -> (i32, i32) {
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
            return (-1, 0);
        }
        let follow_z = support_height_m.is_finite() && support_height_m > 0.05;
        if check_predictions && !split_static_dyn && !follow_z && pitch.abs() <= 0.08 {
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
        let check_dyn = check_predictions && !self.predictions.is_empty();
        let temporal_samples = if check_dyn { duration / 0.01 } else { 0.0 };
        let samples = 1.max(
            (swept_length / sampling_spacing)
                .max(wz.abs() * effective_duration / 0.05)
                .max(temporal_samples)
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
            let (nx, ny, next_yaw) = xy_yaw_at(time);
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
                    false,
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
            return 0.0;
        }
        let follow_z = support_height_m.is_finite() && support_height_m > 0.05;
        if !follow_z && pitch.abs() <= 0.08 {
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
                return 0.0;
            };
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
                return 0.0;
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
                return 0.0;
            }
            let z_half = if pitch.abs() > 0.08 {
                self.cylinder_offset * pitch.sin()
            } else {
                0.0
            };
            ([body_pos[2] - z_half, body_pos[2] + z_half], support_height_m)
        };

        let speed = vx.hypot(vy);
        if speed <= 1e-12 && wz.abs() <= 1e-12 {
            if self.predictions.is_empty() {
                return 1.0;
            }
            let dyn_samples = 1.max((reaction_s / 0.01).ceil() as i32);
            let mut prev_t = 0.0;
            for i in 1..=dyn_samples {
                let elapsed = reaction_s * (i as f64) / (dyn_samples as f64);
                if self.timed_prediction_intersects_pitched(
                    body_pos,
                    body_yaw,
                    start_z_rf,
                    body_pos,
                    body_yaw,
                    start_z_rf,
                    prev_t,
                    elapsed,
                    false,
                ) {
                    return 0.0;
                }
                prev_t = elapsed;
            }
            return 1.0;
        }

        let stop_time = (speed / linear_decel).max(wz.abs() / yaw_decel);
        let effective_duration = reaction_s + 0.5 * stop_time;
        let swept_length = (speed + self.cylinder_offset * wz.abs()) * effective_duration;
        let res = self.effective_resolution();
        let sampling_spacing = (0.5 * res).max(1e-3);
        let samples = 1.max(
            (swept_length / sampling_spacing)
                .max(wz.abs() * effective_duration / 0.05)
                .ceil() as i32,
        );
        let xy_yaw_at = |tau: f64| -> (f64, f64, f64) {
            let angle = wz * tau;
            let (mut x, mut y) = (vx * tau, vy * tau);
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
        let max_ring = ((0.10 / self.resolution).round() as i64).clamp(1, 2);

        let eval_static_pose = |nx: f64,
                                ny: f64,
                                next_yaw: f64,
                                prev_z: f64,
                                step_xy: f64,
                                cum_xy_cur: f64|
         -> Option<([f64; 3], [f64; 2])> {
            let (eff_n_sin, eff_n_cos) = next_yaw.sin_cos();
            let nz = if follow_z && step_xy > 1e-6 && !bits.measured.is_empty() {
                match self.probe_surface_z_ring(
                    bits,
                    nx,
                    ny,
                    prev_z,
                    eff_support_h,
                    SURFACE_MAX_DZ_M,
                    max_ring,
                ) {
                    SurfaceProbe::Blocked => return None,
                    SurfaceProbe::Clear(raw_nz) => {
                        let grade_bound = cum_xy_cur * 0.90 + 0.26;
                        raw_nz.clamp(body_pos[2] - grade_bound, body_pos[2] + grade_bound)
                    }
                    SurfaceProbe::Missing => prev_z,
                }
            } else {
                prev_z
            };
            let next_pos = [nx, ny, nz];
            if surface_probing {
                let ep = self.surface_cylinder_z_endpoints_anchored(
                    bits,
                    next_pos,
                    eff_n_cos,
                    eff_n_sin,
                    pitch,
                    eff_support_h,
                    Some(nz),
                    max_ring,
                )?;
                let (lifted_ep, occ) = self.evaluate_surface_endpoints(
                    bits,
                    next_pos,
                    next_yaw,
                    eff_n_cos,
                    eff_n_sin,
                    ep,
                    eff_support_h,
                );
                if occ != 0 {
                    return None;
                }
                Some((next_pos, [lifted_ep.z_rear, lifted_ep.z_front]))
            } else {
                let occ = self.surface_cylinder_occupancy_pitched(
                    bits,
                    next_pos,
                    next_yaw,
                    pitch,
                    eff_support_h,
                );
                if occ != 0 {
                    return None;
                }
                let z_half = if pitch.abs() > 0.08 {
                    self.cylinder_offset * pitch.sin()
                } else {
                    0.0
                };
                Some((next_pos, [next_pos[2] - z_half, next_pos[2] + z_half]))
            }
        };

        // Pass 1: single static march along `tau in [0, effective_duration]` caching poses when
        // dynamic predictions are active so prediction bisection needs zero extra terrain probes.
        let need_curve = !self.predictions.is_empty();
        let mut stack_curve = [(0.0_f64, [0.0_f64; 3], 0.0_f64, [0.0_f64; 2]); 128];
        let mut heap_curve: Vec<(f64, [f64; 3], f64, [f64; 2])> = Vec::new();
        let mut curve_len = 0usize;
        if need_curve {
            let cap = (samples as usize) + 3;
            if cap <= 128 {
                stack_curve[0] = (0.0, body_pos, body_yaw, start_z_rf);
                curve_len = 1;
            } else {
                heap_curve.reserve(cap);
                heap_curve.push((0.0, body_pos, body_yaw, start_z_rf));
            }
        }
        let mut push_curve = |entry: (f64, [f64; 3], f64, [f64; 2])| {
            if !need_curve {
                return;
            }
            if !heap_curve.is_empty() {
                heap_curve.push(entry);
            } else if curve_len < 128 {
                stack_curve[curve_len] = entry;
                curve_len += 1;
            } else {
                heap_curve.extend_from_slice(&stack_curve[..curve_len]);
                heap_curve.push(entry);
            }
        };

        let mut last_voxel_key = can_dedup_voxel
            .then(|| voxel_key(body_pos[0], body_pos[1], body_pos[2], body_cos, body_sin));
        let mut prev_tau = 0.0_f64;
        let mut prev_pos = body_pos;
        let mut prev_yaw = body_yaw;
        let mut prev_z_rf = start_z_rf;
        let mut cum_xy = 0.0_f64;
        let mut all_static_clear = true;
        let mut tau_static_clear = effective_duration;

        for i in 1..=samples {
            let tau = effective_duration * (i as f64) / (samples as f64);
            let (nx, ny, next_yaw) = xy_yaw_at(tau);
            let step_xy = (nx - prev_pos[0]).hypot(ny - prev_pos[1]);
            let next_cum_xy = cum_xy + step_xy;
            let (eff_n_sin, eff_n_cos) = next_yaw.sin_cos();
            let cur_key = can_dedup_voxel
                .then(|| voxel_key(nx, ny, prev_pos[2], eff_n_cos, eff_n_sin));
            let res_opt = if cur_key.is_some() && cur_key == last_voxel_key {
                if !self.no_go_boxes.is_empty()
                    && self.no_go_pose([nx, ny, prev_pos[2]], next_yaw, 0.0)
                {
                    None
                } else {
                    Some(([nx, ny, prev_pos[2]], prev_z_rf))
                }
            } else {
                let evaluated =
                    eval_static_pose(nx, ny, next_yaw, prev_pos[2], step_xy, next_cum_xy);
                if evaluated.is_some() {
                    last_voxel_key = cur_key;
                }
                evaluated
            };
            match res_opt {
                Some((next_pos, next_z_rf)) => {
                    push_curve((tau, next_pos, next_yaw, next_z_rf));
                    prev_tau = tau;
                    prev_pos = next_pos;
                    prev_yaw = next_yaw;
                    prev_z_rf = next_z_rf;
                    cum_xy = next_cum_xy;
                }
                None => {
                    all_static_clear = false;
                    // 3-step sub-voxel bracket refinement inside `[prev_tau, tau]` (~0.3 cm precision).
                    let mut lo_tau = prev_tau;
                    let mut hi_tau = tau;
                    let mut lo_pos = prev_pos;
                    let mut lo_yaw = prev_yaw;
                    let mut lo_z_rf = prev_z_rf;
                    let mut lo_cum = cum_xy;
                    for _ in 0..3 {
                        let mid_tau = 0.5 * (lo_tau + hi_tau);
                        let (mx, my, myaw) = xy_yaw_at(mid_tau);
                        let mstep = (mx - lo_pos[0]).hypot(my - lo_pos[1]);
                        let mcum = lo_cum + mstep;
                        if let Some((mp, mzrf)) =
                            eval_static_pose(mx, my, myaw, lo_pos[2], mstep, mcum)
                        {
                            lo_tau = mid_tau;
                            lo_pos = mp;
                            lo_yaw = myaw;
                            lo_z_rf = mzrf;
                            lo_cum = mcum;
                        } else {
                            hi_tau = mid_tau;
                        }
                    }
                    tau_static_clear = lo_tau;
                    if lo_tau > prev_tau + 1e-12 {
                        push_curve((lo_tau, lo_pos, lo_yaw, lo_z_rf));
                    }
                    break;
                }
            }
        }

        let s_static_max = if all_static_clear {
            1.0
        } else {
            Self::solve_braking_tau_scale(tau_static_clear, reaction_s, stop_time)
        };
        if !need_curve {
            return s_static_max;
        }
        if s_static_max <= 0.0 {
            return 0.0;
        }

        // Pass 2 (dynamic predictions only): check timed predictions along the cached static curve
        // with zero additional terrain/voxel probes.
        let curve: &[(f64, [f64; 3], f64, [f64; 2])] = if !heap_curve.is_empty() {
            &heap_curve
        } else {
            &stack_curve[..curve_len]
        };
        let dt_tau = effective_duration / (samples as f64);
        let sample_curve = |tau: f64| -> ([f64; 3], f64, [f64; 2]) {
            if curve.len() <= 1 || tau <= 0.0 {
                return (curve[0].1, curve[0].2, curve[0].3);
            }
            let last_idx = curve.len() - 1;
            if tau >= curve[last_idx].0 {
                return (curve[last_idx].1, curve[last_idx].2, curve[last_idx].3);
            }
            let mut idx = if dt_tau > 1e-12 {
                ((tau / dt_tau).floor() as usize).min(last_idx - 1)
            } else {
                0
            };
            while idx > 0 && curve[idx].0 > tau {
                idx -= 1;
            }
            while idx + 1 < last_idx && curve[idx + 1].0 < tau {
                idx += 1;
            }
            let a = curve[idx];
            let b = curve[idx + 1];
            let span = b.0 - a.0;
            let u = if span > 1e-12 {
                ((tau - a.0) / span).clamp(0.0, 1.0)
            } else {
                0.0
            };
            (
                [
                    a.1[0] + u * (b.1[0] - a.1[0]),
                    a.1[1] + u * (b.1[1] - a.1[1]),
                    a.1[2] + u * (b.1[2] - a.1[2]),
                ],
                a.2 + u * (b.2 - a.2),
                [a.3[0] + u * (b.3[0] - a.3[0]), a.3[1] + u * (b.3[1] - a.3[1])],
            )
        };
        let dyn_clear = |s: f64| -> bool {
            let st_s = s * stop_time;
            let dur_s = reaction_s + st_s;
            let eff_s = reaction_s + 0.5 * st_s;
            let swept_s = s * (speed + self.cylinder_offset * wz.abs()) * eff_s;
            let n_steps = 1.max(
                (swept_s / sampling_spacing)
                    .max((s * wz.abs()) * eff_s / 0.05)
                    .max(dur_s / 0.01)
                    .ceil() as i32,
            );
            let mut prev_t = 0.0_f64;
            let mut p_pos = body_pos;
            let mut p_yaw = body_yaw;
            let mut p_z_rf = start_z_rf;
            for j in 1..=n_steps {
                let elapsed = dur_s * (j as f64) / (n_steps as f64);
                let braking = 0.0_f64.max(elapsed - reaction_s);
                let eff_t = if st_s > 0.0 {
                    elapsed - 0.5 * braking * braking / st_s
                } else {
                    elapsed
                };
                let (c_pos, c_yaw, c_z_rf) = sample_curve(s * eff_t);
                if self.timed_prediction_intersects_pitched(
                    p_pos, p_yaw, p_z_rf, c_pos, c_yaw, c_z_rf, prev_t, elapsed, false,
                ) {
                    return false;
                }
                prev_t = elapsed;
                p_pos = c_pos;
                p_yaw = c_yaw;
                p_z_rf = c_z_rf;
            }
            true
        };

        if dyn_clear(s_static_max) {
            return s_static_max;
        }
        if !dyn_clear(0.0) {
            return 0.0;
        }
        let mut safe = 0.0;
        let mut blocked = s_static_max;
        for _ in 0..8 {
            let mid = 0.5 * (safe + blocked);
            if dyn_clear(mid) {
                safe = mid;
            } else {
                blocked = mid;
            }
        }
        safe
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
        // Strictly flat fast-path when support_height_m == 0.0 matches braking_scale identically.
        assert_eq!(
            view.braking_scale_pitched(pos, 0.0, 0.02, 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            view.braking_scale(pos, 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0)
        );
        // With support_height_m > 0.05, local terrain alignment climbs even at pitch = 0.0.
        assert_eq!(
            view.braking_occupancy_pitched(pos, 0.0, 0.0, 0.38, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            0
        );
        assert_eq!(
            view.braking_scale_pitched(pos, 0.0, 0.0, 0.38, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            1.0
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

    // Pitched stairs tolerate occluded treads when obstacle_bits are clear, while
    // air drop-offs and flat unobserved ledges remain blocked.
    #[test]
    fn braking_full_body_stair_unobserved() {
        let (sx, sy, sz, res) = (80usize, 60usize, 40usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.5, -0.50];
        cfg.aabb_max = [3.0, 1.5, 1.50];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };

        // Support under robot at x in [-0.60, +0.20], z = 0.0; unobserved beyond x = 0.25.
        let floor_iz = ((0.0 - cfg.aabb_min[2]) / res) as usize;
        for ix in 8..=24 {
            for iy in 10..50 {
                set_bit(&mut sup, sx, sy, ix, iy, floor_iz);
            }
        }
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view.braking_occupancy_full_body([0.0, 0.0, 0.46], 0.0, 0.45, 0.46, 1.0, 0.0, 0.0, 0.30, 1.0, 3.0),
            0,
            "pitched stair braking check must tolerate unobserved forward tread"
        );
        assert_eq!(
            view.braking_occupancy_full_body([0.0, 0.0, 0.46], 0.0, 0.0, 0.46, 1.0, 0.0, 0.0, 0.30, 1.0, 3.0),
            1,
            "flat unobserved ledge must remain blocked"
        );

        // Air drop-off ahead (known_free below step height) must still return 1 even when pitched.
        for ix in 25..=45 {
            for iy in 10..50 {
                for iz in 0..=4 {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
            }
        }
        let view_drop = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view_drop.braking_occupancy_full_body([0.0, 0.0, 0.46], 0.0, 0.45, 0.46, 1.0, 0.0, 0.0, 0.30, 1.0, 3.0),
            1,
            "air drop-off ahead must remain blocked even when pitched"
        );
    }

    // Half-off lateral side cliffs stay Unobserved beyond 0.18 m, and pitched braking blocks
    // once unobserved travel exceeds the single-tread bridge limit.
    #[test]
    fn unobs_side_cliff_cap() {
        let (sx, sy, sz, res) = (80usize, 60usize, 40usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.5, -0.50];
        cfg.aabb_max = [3.0, 1.5, 1.50];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let floor_iz = ((0.0 - cfg.aabb_min[2]) / res) as usize;

        // 1. Support only on y >= 0.0: robot centered on y = 0 has FL+RL observed, FR+RR over cliff.
        let y0 = ((0.0 - cfg.aabb_min[1]) / res) as usize;
        for ix in 0..sx {
            for iy in y0..sy {
                set_bit(&mut sup, sx, sy, ix, iy, floor_iz);
            }
        }
        let view_side = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view_side.query_4wheel_support_pitched([0.45, 0.0], 0.0, 0.46, 0.0),
            SupportQuery::Unobserved,
            "half-off lateral unobserved cliff beyond 0.18 m must not claim Supported"
        );

        // 2. Pitched slope with unobserved void beyond x = 0.25 blocks fast braking past bridge_m.
        sup.fill(0);
        for ix in 8..=24 {
            for iy in 10..50 {
                set_bit(&mut sup, sx, sy, ix, iy, floor_iz);
            }
        }
        let view_void = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view_void.braking_occupancy_full_body([0.0, 0.0, 0.46], 0.0, 0.35, 0.46, 1.6, 0.0, 0.0, 0.30, 1.0, 3.0),
            1,
            "pitched braking into deep unobserved void past bridge_m must block"
        );
    }

    // 1-cell wheel shadow on an elevated thin deck / floating stair over scanned lower-floor air
    // stays Supported, while a plane-piercing stairwell opening at that wheel still blocks.
    #[test]
    fn floating_deck_wheel_shadow() {
        let (sx, sy, sz, res) = (80usize, 60usize, 40usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.5, -0.10];
        cfg.aabb_max = [3.0, 1.5, 1.90];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let deck_iz = grid.axes[2].index(0.825) as usize;
        // Thin elevated deck at z=0.825 m with lower-floor known_free air underneath (z=0.10..0.60 m),
        // and a localized 3x3 shadow right under the FR wheel (+wheelbase_half, -track_half).
        let fr_ix = grid.axes[0].index(profile.wheelbase_half_m) as usize;
        let fr_iy = grid.axes[1].index(-profile.track_half_m) as usize;
        for ix in 0..sx {
            for iy in 0..sy {
                for iz in 4..=(deck_iz - 4) {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
                if (ix as isize - fr_ix as isize).abs() > 1 || (iy as isize - fr_iy as isize).abs() > 1 {
                    set_bit(&mut sup, sx, sy, ix, iy, deck_iz);
                }
            }
        }
        let view_shadow = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert!(
            matches!(
                view_shadow.query_4wheel_support_pitched([0.0, 0.0], 0.0, 0.80 + profile.support_height_m, 0.0),
                SupportQuery::Supported(sp) if sp.wheels_observed == 3
            ),
            "1-wheel shadow over under-slab air must stay Supported with 3 observed wheels"
        );
        // 1-cell floating-stair ring gap right over scanned Floor 1 support (0.40 m below)
        // must snap to the adjacent stair tread in the 3x3 tire patch instead of plunging to 1F.
        let mut sup_stair = vec![0u8; bytes];
        let mut kf_stair = vec![0u8; bytes];
        let f1_iz = grid.axes[2].index(0.025) as usize;
        let s4_iz = grid.axes[2].index(0.45) as usize;
        for ix in 0..sx {
            for iy in 0..sy {
                set_bit(&mut sup_stair, sx, sy, ix, iy, f1_iz);
                for iz in (f1_iz + 1)..=(s4_iz - 3) {
                    set_bit(&mut kf_stair, sx, sy, ix, iy, iz);
                }
                if ix != fr_ix || iy != fr_iy {
                    set_bit(&mut sup_stair, sx, sy, ix, iy, s4_iz);
                }
            }
        }
        let view_s4 = grid.view(bits).with_surface_layers(&sup_stair, &obs, &kf_stair);
        match view_s4.query_4wheel_support_pitched([0.0, 0.0], 0.0, 0.45 + profile.support_height_m, 0.0) {
            SupportQuery::Supported(sp) => {
                assert!(
                    sp.roll.abs() < 0.05 && (sp.base_z - (0.45 + profile.support_height_m)).abs() < 0.06,
                    "1-cell stair shadow over Floor 1 must stay on Step 4, got {sp:?}"
                );
            }
            other => panic!("expected Supported on Step 4 over Floor 1, got {other:?}"),
        }

        // Plane-piercing stairwell opening at FR (known_free at deck_iz) must still block.
        set_bit(&mut kf, sx, sy, fr_ix, fr_iy, deck_iz);
        let view_open = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view_open.query_4wheel_support_pitched([0.0, 0.0], 0.0, 0.80 + profile.support_height_m, 0.0),
            SupportQuery::Blocked,
            "plane-piercing stairwell void at FR must return Blocked"
        );
    }

    // 3x3 tire-patch neighbor snap must not override plane-piercing known_free at a wheel
    // center cell when a solid edge sits 1 cell (0.05 m) away over a real stairwell drop.
    #[test]
    fn wheel_snap_blocks_pierced_gap() {
        let (sx, sy, sz, res) = (80usize, 60usize, 40usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.5, -0.10];
        cfg.aabb_max = [3.0, 1.5, 1.90];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let fr_ix = grid.axes[0].index(profile.wheelbase_half_m) as usize;
        let fr_iy = grid.axes[1].index(-profile.track_half_m) as usize;

        // 1) Elevated stair tread at z=0.45 m over scanned Floor 1 (z=0.025 m, 0.425 m below)
        // with solid tread adjacent within 1 cell (0.05 m) of FR and plane-piercing known_free.
        let mut sup_stair = vec![0u8; bytes];
        let mut kf_stair = vec![0u8; bytes];
        let f1_iz = grid.axes[2].index(0.025) as usize;
        let s4_iz = grid.axes[2].index(0.45) as usize;
        for ix in 0..sx {
            for iy in 0..sy {
                set_bit(&mut sup_stair, sx, sy, ix, iy, f1_iz);
                for iz in (f1_iz + 1)..=(s4_iz - 3) {
                    set_bit(&mut kf_stair, sx, sy, ix, iy, iz);
                }
                if ix != fr_ix || iy != fr_iy {
                    set_bit(&mut sup_stair, sx, sy, ix, iy, s4_iz);
                }
            }
        }
        set_bit(&mut kf_stair, sx, sy, fr_ix, fr_iy, s4_iz);
        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&sup_stair, sx, sy, sz, &mut sup_cols);
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
        let view_raw = grid.view(bits).with_surface_layers(&sup_stair, &obs, &kf_stair);
        let view_fast = view_raw.with_surface_layer_cols(&sup_cols, &obs_cols);
        let ref_z = 0.45 + profile.support_height_m;
        assert_eq!(
            view_raw.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_z, 0.0),
            SupportQuery::Blocked,
            "1-cell pierced opening adjacent to solid tread must return Blocked"
        );
        assert_eq!(
            view_fast.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_z, 0.0),
            SupportQuery::Blocked,
            "u128 surface columns must match Blocked on 1-cell pierced opening"
        );

        // 2) Elevated deck over deep void (center column misses completely) with solid edge
        // 1 cell away and plane-piercing known_free at deck_iz must also return Blocked.
        let mut sup_deck = vec![0u8; bytes];
        let mut kf_deck = vec![0u8; bytes];
        let deck_iz = grid.axes[2].index(0.825) as usize;
        for ix in 0..sx {
            for iy in 0..sy {
                for iz in 4..=(deck_iz - 4) {
                    set_bit(&mut kf_deck, sx, sy, ix, iy, iz);
                }
                if ix != fr_ix || iy != fr_iy {
                    set_bit(&mut sup_deck, sx, sy, ix, iy, deck_iz);
                }
            }
        }
        set_bit(&mut kf_deck, sx, sy, fr_ix, fr_iy, deck_iz);
        let view_deck = grid.view(bits).with_surface_layers(&sup_deck, &obs, &kf_deck);
        assert_eq!(
            view_deck.query_4wheel_support_pitched([0.0, 0.0], 0.0, 0.80 + profile.support_height_m, 0.0),
            SupportQuery::Blocked,
            "1-cell pierced deck opening adjacent to solid edge must return Blocked"
        );
    }

    // Over floating slabs (`obs_under_slab_air`), tread-plane known_free alone must veto 3x3
    // neighbor snap even when an oblique ray exits the column before reaching `drop_tol`.
    #[test]
    fn wheel_snap_shallow_pierced_gap() {
        let (sx, sy, sz, res) = (80usize, 60usize, 40usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.5, -0.10];
        cfg.aabb_max = [3.0, 1.5, 1.90];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let fr_ix = grid.axes[0].index(profile.wheelbase_half_m) as usize;
        let fr_iy = grid.axes[1].index(-profile.track_half_m) as usize;

        // 1) Floating stair tread at z=0.45 m over Floor 1: under-slab known_free exists under
        // observed wheels, while FR column has ONLY tread-plane known_free at s4_iz (no deep kf).
        let mut sup_stair = vec![0u8; bytes];
        let mut kf_stair = vec![0u8; bytes];
        let f1_iz = grid.axes[2].index(0.025) as usize;
        let s4_iz = grid.axes[2].index(0.45) as usize;
        for ix in 0..sx {
            for iy in 0..sy {
                set_bit(&mut sup_stair, sx, sy, ix, iy, f1_iz);
                if ix != fr_ix || iy != fr_iy {
                    set_bit(&mut sup_stair, sx, sy, ix, iy, s4_iz);
                    for iz in (f1_iz + 1)..=(s4_iz - 3) {
                        set_bit(&mut kf_stair, sx, sy, ix, iy, iz);
                    }
                }
            }
        }
        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&sup_stair, sx, sy, sz, &mut sup_cols);
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
        let ref_z = 0.45 + profile.support_height_m;
        // Without tread-plane known_free at FR, grazing shadow still snaps to adjacent tread.
        let view_shadow = grid.view(bits).with_surface_layers(&sup_stair, &obs, &kf_stair);
        assert!(
            matches!(
                view_shadow.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_z, 0.0),
                SupportQuery::Supported(_)
            ),
            "unpierced 1-cell floating stair shadow must stay Supported"
        );
        // Adding ONLY tread-plane known_free at (fr_ix, fr_iy, s4_iz) must block both paths.
        set_bit(&mut kf_stair, sx, sy, fr_ix, fr_iy, s4_iz);
        let view_raw = grid.view(bits).with_surface_layers(&sup_stair, &obs, &kf_stair);
        let view_fast = view_raw.with_surface_layer_cols(&sup_cols, &obs_cols);
        assert_eq!(
            view_raw.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_z, 0.0),
            SupportQuery::Blocked,
            "shallow tread-plane known_free at FR must block (raw bitmap)"
        );
        assert_eq!(
            view_fast.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_z, 0.0),
            SupportQuery::Blocked,
            "shallow tread-plane known_free at FR must block (u128 cols)"
        );

        // 2) Floating deck over open void (FR column empty below deck): tread-plane known_free
        // alone at deck_iz with solid deck 1 cell away must block both raw and u128 paths.
        let mut sup_deck = vec![0u8; bytes];
        let mut kf_deck = vec![0u8; bytes];
        let deck_iz = grid.axes[2].index(0.825) as usize;
        for ix in 0..sx {
            for iy in 0..sy {
                if ix != fr_ix || iy != fr_iy {
                    set_bit(&mut sup_deck, sx, sy, ix, iy, deck_iz);
                    for iz in 4..=(deck_iz - 4) {
                        set_bit(&mut kf_deck, sx, sy, ix, iy, iz);
                    }
                }
            }
        }
        set_bit(&mut kf_deck, sx, sy, fr_ix, fr_iy, deck_iz);
        build_z_cols_u128(&sup_deck, sx, sy, sz, &mut sup_cols);
        let view_deck_raw = grid.view(bits).with_surface_layers(&sup_deck, &obs, &kf_deck);
        let view_deck_fast = view_deck_raw.with_surface_layer_cols(&sup_cols, &obs_cols);
        let deck_ref_z = 0.80 + profile.support_height_m;
        assert_eq!(
            view_deck_raw.query_4wheel_support_pitched([0.0, 0.0], 0.0, deck_ref_z, 0.0),
            SupportQuery::Blocked,
            "shallow deck-plane known_free at FR must block (raw bitmap)"
        );
        assert_eq!(
            view_deck_fast.query_4wheel_support_pitched([0.0, 0.0], 0.0, deck_ref_z, 0.0),
            SupportQuery::Blocked,
            "shallow deck-plane known_free at FR must block (u128 cols)"
        );
    }

    fn build_discrete_stair_grid(
        add_stairs: bool,
    ) -> (ScanGrid, Vec<u8>, Vec<u8>, usize, usize, usize, f64) {
        let (sx, sy, sz, res) = (100usize, 40usize, 40usize, 0.05);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let ox = -1.0_f64;
        let oy = -1.0_f64;
        let mut stamp = |x: f64, y: f64, z: f64| {
            let ix = ((x - ox) / res).floor() as isize;
            let iy = ((y - oy) / res).floor() as isize;
            let iz = (z / res).floor() as isize;
            if ix >= 0
                && ix < sx as isize
                && iy >= 0
                && iy < sy as isize
                && iz >= 0
                && iz < sz as isize
            {
                set_bit(&mut meas, sx, sy, ix as usize, iy as usize, iz as usize);
            }
            let r_cells = (0.25_f64 / res).ceil() as isize;
            let dz_dn = (0.24_f64 / res).ceil() as isize;
            let dz_up = (0.10_f64 / res).ceil() as isize;
            for dx in -r_cells..=r_cells {
                for dy in -r_cells..=r_cells {
                    if ((dx as f64 * res).hypot(dy as f64 * res)) > 0.25 + 1e-6 {
                        continue;
                    }
                    let nx = ix + dx;
                    let ny = iy + dy;
                    if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                        continue;
                    }
                    for dz in -dz_dn..=dz_up {
                        let nz = iz + dz;
                        if nz >= 0 && nz < sz as isize {
                            set_bit(&mut inf, sx, sy, nx as usize, ny as usize, nz as usize);
                        }
                    }
                }
            }
        };
        let stair_z = |x: f64| -> f64 {
            if !add_stairs || x < 0.0 {
                0.025
            } else if x >= 1.40 {
                0.025 + 6.0 * 0.16
            } else {
                let k = (x / 0.28).floor() as usize + 1;
                0.025 + (k as f64) * 0.16
            }
        };
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            let z = stair_z(x);
            let prev_z = if ix > 0 { stair_z(x - res) } else { z };
            for iy in 4..36 {
                let y = oy + (iy as f64 + 0.5) * res;
                stamp(x, y, z);
                if z > prev_z + 0.01 {
                    let mut rz = prev_z;
                    while rz < z {
                        stamp(x, y, rz);
                        rz += res;
                    }
                }
            }
        }
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.cylinder_offset = 0.19;
        cfg.cylinder_radius = 0.25;
        cfg.clearance_below = 0.10;
        cfg.clearance_above = 0.24;
        cfg.aabb_min = [ox, oy, 0.0];
        cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        (grid, inf, meas, sx, sy, sz, res)
    }

    // Discrete 0.16 m / 0.28 m staircase passes flat approach, mid-stair, cresting, and descent.
    #[test]
    fn discrete_stairs_positive_cases() {
        let (grid, inf, meas, _, _, _, _) = build_discrete_stair_grid(true);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let h = 0.35;

        // 1. Flat approach at pitch = 0.0: flat braking blocks on rising treads, terrain-aware passes.
        let approach = [-0.20, 0.0, 0.025 + h];
        assert_eq!(view.braking_occupancy(approach, 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0), 1);
        assert_eq!(
            view.braking_occupancy_pitched(approach, 0.0, 0.0, h, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            0
        );
        assert_eq!(
            view.braking_scale_pitched(approach, 0.0, 0.0, h, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            1.0
        );

        // 2. Mid-stair climb at pitch = 0.50 rad.
        let mid = [0.70, 0.0, 0.025 + 3.0 * 0.16 + h];
        assert_eq!(
            view.braking_occupancy_pitched(mid, 0.0, 0.50, h, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            0
        );

        // 3. Cresting from Step 5 (pitch = 0.50) onto the flat upper landing without dipping rear cylinder.
        let crest = [1.26, 0.0, 0.025 + 5.0 * 0.16 + h];
        assert_eq!(
            view.braking_occupancy_pitched(crest, 0.0, 0.50, h, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            0
        );

        // 4. Descending from the flat upper landing at pitch = 0.0 toward -X.
        let descent = [1.65, 0.0, 0.025 + 6.0 * 0.16 + h];
        assert_eq!(
            view.braking_occupancy_pitched(
                descent,
                std::f64::consts::PI,
                0.0,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            0
        );
    }

    // Walls, 0.28 m boxes/curbs, stair-tread obstacles, and +0.45 m low overhangs must still stop.
    #[test]
    fn discrete_stairs_negative_stops() {
        let h = 0.35;
        let ox = -1.0_f64;
        let oy = -1.0_f64;
        let stamp_box = |inf: &mut [u8],
                         meas: &mut [u8],
                         sx: usize,
                         sy: usize,
                         sz: usize,
                         res: f64,
                         x_range: (f64, f64),
                         y_range: (f64, f64),
                         z_range: (f64, f64)| {
            let ix0 = ((x_range.0 - ox) / res).floor().max(0.0) as isize;
            let ix1 = ((x_range.1 - ox) / res).floor().min(sx as f64 - 1.0) as isize;
            let iy0 = ((y_range.0 - oy) / res).floor().max(0.0) as isize;
            let iy1 = ((y_range.1 - oy) / res).floor().min(sy as f64 - 1.0) as isize;
            let iz0 = (z_range.0 / res).floor().max(0.0) as isize;
            let iz1 = (z_range.1 / res).floor().min(sz as f64 - 1.0) as isize;
            let r_cells = (0.25_f64 / res).ceil() as isize;
            let dz_dn = (0.24_f64 / res).ceil() as isize;
            let dz_up = (0.10_f64 / res).ceil() as isize;
            for ix in ix0..=ix1 {
                for iy in iy0..=iy1 {
                    for iz in iz0..=iz1 {
                        set_bit(meas, sx, sy, ix as usize, iy as usize, iz as usize);
                        for dx in -r_cells..=r_cells {
                            for dy in -r_cells..=r_cells {
                                if (dx as f64 * res).hypot(dy as f64 * res) > 0.25 + 1e-6 {
                                    continue;
                                }
                                let nx = ix + dx;
                                let ny = iy + dy;
                                if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                                    continue;
                                }
                                for dz in -dz_dn..=dz_up {
                                    let nz = iz + dz;
                                    if nz >= 0 && nz < sz as isize {
                                        set_bit(
                                            inf,
                                            sx,
                                            sy,
                                            nx as usize,
                                            ny as usize,
                                            nz as usize,
                                        );
                                    }
                                }
                            }
                        }
                    }
                }
            }
        };

        // 1. Vertical wall on flat ground.
        let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(false);
        stamp_box(&mut inf, &mut meas, sx, sy, sz, res, (0.30, 0.36), (-0.6, 0.6), (0.025, 1.40));
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let ref_z = 0.025 + h;
        assert!((view.follow_surface_z(0.32, 0.0, ref_z, h, 0.22) - ref_z).abs() < 1e-6);
        assert_eq!(
            view.braking_occupancy_pitched(
                [-0.15, 0.0, ref_z],
                0.0,
                0.0,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1
        );

        // 2. Solid 0.28 m curb/box on flat ground (exceeds climbable riser).
        let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(false);
        stamp_box(&mut inf, &mut meas, sx, sy, sz, res, (0.30, 0.70), (-0.6, 0.6), (0.025, 0.305));
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert!(
            (view.follow_surface_z(0.45, 0.0, ref_z, h, 0.22) - ref_z).abs() < 1e-6,
            "0.28 m box must not lift follow_surface_z"
        );
        assert_eq!(
            view.braking_occupancy_pitched(
                [-0.15, 0.0, ref_z],
                0.0,
                0.0,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1
        );

        // 3. Obstacle sitting on Step 2 tread must stop both flat approach and pitched mid-stair.
        let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(true);
        stamp_box(
            &mut inf,
            &mut meas,
            sx,
            sy,
            sz,
            res,
            (0.32, 0.52),
            (-0.4, 0.4),
            (0.025 + 2.0 * 0.16, 0.025 + 2.0 * 0.16 + 0.35),
        );
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let step1_z = 0.025 + 0.16 + h;
        assert!((view.follow_surface_z(0.42, 0.0, step1_z, h, 0.22) - step1_z).abs() < 1e-6);
        assert_eq!(
            view.braking_occupancy_pitched(
                [-0.10, 0.0, ref_z],
                0.0,
                0.0,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1
        );
        assert_eq!(
            view.braking_occupancy_pitched(
                [0.05, 0.0, step1_z],
                0.0,
                0.50,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1
        );

        // 4. Low overhang (+0.45 m above stairs) must stop both flat approach and pitched climb.
        let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(true);
        for ix in 25..38 {
            let x = ox + (ix as f64 + 0.5) * res;
            let k = (x / 0.28).floor().max(0.0) + 1.0;
            let z_over = 0.025 + k * 0.16 + 0.45;
            stamp_box(
                &mut inf,
                &mut meas,
                sx,
                sy,
                sz,
                res,
                (x, x),
                (-0.6, 0.6),
                (z_over, z_over + 0.10),
            );
        }
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert!((view.follow_surface_z(0.42, 0.0, step1_z, h, 0.22) - step1_z).abs() < 1e-6);
        assert_eq!(
            view.braking_occupancy_pitched(
                [0.05, 0.0, step1_z],
                0.0,
                0.0,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1
        );
        assert_eq!(
            view.braking_occupancy_pitched(
                [0.05, 0.0, step1_z],
                0.0,
                0.50,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1
        );

        // 5. Solid 0.28 m box on the flat upper landing must stop even when robot still holds pose_pitch = 0.50.
        let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(true);
        let landing_floor = 0.025 + 6.0 * 0.16;
        let landing_z = landing_floor + h;
        stamp_box(
            &mut inf,
            &mut meas,
            sx,
            sy,
            sz,
            res,
            (1.72, 2.12),
            (-0.6, 0.6),
            (landing_floor, landing_floor + 0.28),
        );
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert_eq!(
            view.surface_cylinder_occupancy_pitched([1.56, 0.0, landing_z], 0.0, 0.50, h),
            1,
            "pitched cresting pose must not vault a 0.28 m box on the upper landing"
        );
        assert_eq!(
            view.braking_occupancy_pitched(
                [1.45, 0.0, landing_z],
                0.0,
                0.50,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1,
            "pitched braking on upper landing must stop before a 0.28 m box"
        );
    }

    // blocked_reference_span stays clear on unobstructed discrete stairs yet flags stair-tread obstacles.
    #[test]
    fn blocked_span_pitched_stairs() {
        let h = 0.35;
        let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(true);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        // Route across lower flat landing -> 6 discrete 0.16/0.28 risers -> upper flat landing.
        let route = [
            -0.60,
            0.0,
            0.025 + h,
            -0.14,
            0.0,
            0.025 + h,
            1.54,
            0.0,
            0.025 + 6.0 * 0.16 + h,
            2.20,
            0.0,
            0.025 + 6.0 * 0.16 + h,
        ];
        let clear = view.blocked_reference_span([-0.50, 0.0, 0.025 + h], &route, 0.05);
        assert!(
            clear.is_none(),
            "unobstructed discrete stairs must not produce a static blocked span, got {clear:?}"
        );

        // Add a real 0.35 m obstacle on Step 2 tread (x in [0.32, 0.52]) -> must report blocked span.
        let r_cells = (0.25_f64 / res).ceil() as isize;
        let dz_dn = (0.24_f64 / res).ceil() as isize;
        let dz_up = (0.10_f64 / res).ceil() as isize;
        for ix in 26..=30 {
            for iy in 14..=26 {
                for iz in 7..=14 {
                    set_bit(&mut meas, sx, sy, ix, iy, iz);
                    for dx in -r_cells..=r_cells {
                        for dy in -r_cells..=r_cells {
                            if (dx as f64 * res).hypot(dy as f64 * res) > 0.25 + 1e-6 {
                                continue;
                            }
                            let nx = ix as isize + dx;
                            let ny = iy as isize + dy;
                            if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                                continue;
                            }
                            for dz in -dz_dn..=dz_up {
                                let nz = iz as isize + dz;
                                if nz >= 0 && nz < sz as isize {
                                    set_bit(
                                        &mut inf,
                                        sx,
                                        sy,
                                        nx as usize,
                                        ny as usize,
                                        nz as usize,
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
        let blocked_view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let span = blocked_view
            .blocked_reference_span([-0.50, 0.0, 0.025 + h], &route, 0.05)
            .expect("stair-tread obstacle must produce a static blocked span");
        assert!(
            (span.0[0] - 0.42).abs() <= 0.45,
            "expected blocked span centered near obstacle x=0.42, got {span:?}"
        );

        // Low +0.45 m overhang above stairs must also produce a static blocked span.
        let (grid2, mut inf2, mut meas2, sx, sy, sz, res) = build_discrete_stair_grid(true);
        for ix in 26..=36 {
            let x = -1.0 + (ix as f64 + 0.5) * res;
            let k = (x / 0.28).floor().max(0.0) + 1.0;
            let iz_over = ((0.025 + k * 0.16 + 0.45) / res).floor() as usize;
            for iy in 12..=28 {
                if iz_over < sz {
                    set_bit(&mut meas2, sx, sy, ix, iy, iz_over);
                    for dz in -dz_dn..=dz_up {
                        let nz = iz_over as isize + dz;
                        if nz >= 0 && nz < sz as isize {
                            set_bit(&mut inf2, sx, sy, ix, iy, nz as usize);
                        }
                    }
                }
            }
        }
        let over_view = grid2.view(ScanBitmaps {
            inflated: &inf2,
            measured: &meas2,
        });
        assert!(
            over_view
                .blocked_reference_span([-0.50, 0.0, 0.025 + h], &route, 0.05)
                .is_some(),
            "low +0.45 m overhang on stairs must produce a static blocked span"
        );
    }

    // Stair scan holes beside walls/handrails/next risers still bridge to clear tread neighbors;
    // a hole completely enclosed by obstacle columns still returns Blocked.
    #[test]
    fn stair_hole_beside_wall() {
        let h = 0.35;
        let assert_clear = |got: SurfaceProbe, expected: f64| match got {
            SurfaceProbe::Clear(z) => {
                assert!(
                    (z - expected).abs() < 1e-6,
                    "expected Clear({expected}), got Clear({z})"
                )
            }
            other => panic!("expected Clear({expected}), got {other:?}"),
        };
        let clear_col = |meas: &mut [u8], sx: usize, sy: usize, sz: usize, ix: usize, iy: usize| {
            for iz in 0..sz {
                let lin = (iz * sy + iy) * sx + ix;
                meas[lin >> 3] &= !(1u8 << (lin & 7));
            }
        };

        // 1. Scan hole at Step 1 (ix=22, iy=20) with solid wall columns 10 cm (iy=22) and 5 cm (iy=21) away.
        let (grid, inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(true);
        clear_col(&mut meas, sx, sy, sz, 22, 20);
        for iz in 3..25 {
            set_bit(&mut meas, sx, sy, 22, 22, iz);
        }
        let ref_z = 0.025 + h;
        let expected_step1 = 0.175 + h;
        let bits1 = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        assert_clear(
            grid.probe_surface_z(bits1, 0.125, 0.0, ref_z, h, 0.22),
            expected_step1,
        );
        assert!(
            (grid.follow_surface_z(bits1, 0.125, 0.0, ref_z, h, 0.22) - expected_step1).abs()
                < 1e-6
        );
        for iz in 3..25 {
            set_bit(&mut meas, sx, sy, 22, 21, iz);
        }
        let bits1_close = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        assert_clear(
            grid.probe_surface_z(bits1_close, 0.125, 0.0, ref_z, h, 0.22),
            expected_step1,
        );

        // 2. Scan-ring hole on Step 2 (ix=30, iy=20) directly before Step 3's riser (ix=31),
        // with a high handrail 10 cm laterally in measured bits and a side wall outside body radius (y >= 0.375 m).
        let (grid2, inf2, mut meas2, sx, sy, sz, _) = build_discrete_stair_grid(true);
        clear_col(&mut meas2, sx, sy, sz, 30, 20);
        let step1_z = 0.175 + h;
        let expected_step2 = 0.325 + h;
        let handrail_iz = ((0.325 + 0.50) / res).floor() as usize;
        set_bit(&mut meas2, sx, sy, 30, 22, handrail_iz);
        let bits2_rail = ScanBitmaps {
            inflated: &inf2,
            measured: &meas2,
        };
        assert_clear(
            grid2.probe_surface_z(bits2_rail, 0.525, 0.0, step1_z, h, 0.22),
            expected_step2,
        );

        let (grid3, mut inf3, mut meas3, sx, sy, sz, _) = build_discrete_stair_grid(true);
        clear_col(&mut meas3, sx, sy, sz, 30, 20);
        // Side wall at y = 0.375 m (iy = 27), inflated 0.25 m leaves robot centerline y = 0.0 clear.
        let r_cells = (0.25_f64 / res).ceil() as isize;
        let dz_dn = (0.24_f64 / res).ceil() as isize;
        let dz_up = (0.10_f64 / res).ceil() as isize;
        for ix in 20..42 {
            for iy in 27..=28 {
                for iz in 3..30 {
                    set_bit(&mut meas3, sx, sy, ix, iy, iz);
                    for dx in -r_cells..=r_cells {
                        for dy in -r_cells..=r_cells {
                            if (dx as f64 * res).hypot(dy as f64 * res) > 0.25 + 1e-6 {
                                continue;
                            }
                            let nx = ix as isize + dx;
                            let ny = iy as isize + dy;
                            if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                                continue;
                            }
                            for dz in -dz_dn..=dz_up {
                                let nz = iz as isize + dz;
                                if nz >= 0 && nz < sz as isize {
                                    set_bit(
                                        &mut inf3,
                                        sx,
                                        sy,
                                        nx as usize,
                                        ny as usize,
                                        nz as usize,
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
        let view3 = grid3.view(ScanBitmaps {
            inflated: &inf3,
            measured: &meas3,
        });
        let pose_at_hole = [0.335, 0.0, 0.325 + h];
        assert_eq!(
            view3.surface_cylinder_occupancy_pitched(pose_at_hole, 0.0, 0.50, h),
            0
        );
        assert_eq!(
            view3.braking_occupancy_pitched(
                pose_at_hole,
                0.0,
                0.50,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            0
        );

        // 3. Hole completely surrounded by a 5x5 block of 0.40 m obstacle columns must still return Blocked.
        let (flat_grid, mut flat_inf, mut flat_meas, sx, sy, sz, _) =
            build_discrete_stair_grid(false);
        for ix in 28..=32 {
            for iy in 18..=22 {
                if ix == 30 && iy == 20 {
                    continue;
                }
                for iz in 0..=8 {
                    set_bit(&mut flat_meas, sx, sy, ix, iy, iz);
                    set_bit(&mut flat_inf, sx, sy, ix, iy, iz);
                }
            }
        }
        clear_col(&mut flat_meas, sx, sy, sz, 30, 20);
        let flat_bits = ScanBitmaps {
            inflated: &flat_inf,
            measured: &flat_meas,
        };
        assert_eq!(
            flat_grid.probe_surface_z(flat_bits, 0.525, 0.025, ref_z, h, 0.22),
            SurfaceProbe::Blocked
        );
        assert!(
            (flat_grid.follow_surface_z(flat_bits, 0.525, 0.025, ref_z, h, 0.22) - ref_z).abs()
                < 1e-6
        );
    }

    // Flat upper landing must still brake for obstacles sitting on descending stair treads.
    #[test]
    fn landing_brakes_on_descent() {
        let h = 0.35;
        let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(false);
        // Build flat upper landing at x in [-1.0, 0.0] at z = 0.345, descending treads at x > 0.0.
        meas.fill(0);
        inf.fill(0);
        for ix in 0..sx {
            let x = -1.0 + (ix as f64 + 0.5) * res;
            let floor_z = if x <= 0.0 {
                0.345
            } else {
                let k = (x / 0.28).floor() + 1.0;
                (0.345 - k * 0.16).max(0.025)
            };
            let iz = ((floor_z / res).floor() as usize).min(sz - 1);
            for iy in 0..sy {
                set_bit(&mut meas, sx, sy, ix, iy, iz);
            }
        }
        // Place a box resting on Step 2 (x in [0.35, 0.55], y in [-0.20, 0.20], z in [0.025, 0.48]),
        // vertically inflated up to z = 0.60 (< flat landing body height 0.695).
        for ix in 27..=31 {
            for iy in 16..=24 {
                for iz in 1..=9 {
                    set_bit(&mut meas, sx, sy, ix, iy, iz);
                }
                for iz in 0..=11 {
                    set_bit(&mut inf, sx, sy, ix, iy, iz);
                }
            }
        }
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let flat_occ = view.braking_occupancy(
            [-0.15, 0.0, 0.345 + h],
            0.0,
            0.8,
            0.0,
            0.0,
            0.25,
            1.5,
            2.0,
        );
        assert_eq!(
            flat_occ, 0,
            "flat check at landing height should miss lower-tread obstacle"
        );
        let occ = view.braking_occupancy_pitched(
            [-0.15, 0.0, 0.345 + h],
            0.0,
            0.0,
            h,
            0.8,
            0.0,
            0.0,
            0.25,
            1.5,
            2.0,
        );
        assert_ne!(
            occ, 0,
            "descending stair obstacle below flat landing must trigger braking"
        );
    }

    // Preserve crouched stance Z offset and bridge 2-step 0.30 m wheelbases on discrete stairs.
    #[test]
    fn stance_z_and_long_wheelbase() {
        let (grid, mut inf, meas, sx, sy, sz, res) = build_discrete_stair_grid(false);
        // Crouched stance: floor at 0.025, actual body Z = 0.325 (center of iz=6), support_h = 0.43.
        // Stamp the front cylinder center for pose [0.05, 0.0, 0.325] (x = 0.24, y = 0.0, z = 0.325).
        let ix_front = ((0.05_f64 + grid.cylinder_offset + 1.0) / res).floor() as usize;
        let iy_front = ((0.0_f64 + 1.0) / res).floor() as usize;
        let iz_obs = (0.325_f64 / res).floor() as usize;
        if iz_obs < sz {
            set_bit(&mut inf, sx, sy, ix_front, iy_front, iz_obs);
        }
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert_ne!(
            view.surface_cylinder_occupancy_pitched([0.05, 0.0, 0.325], 0.0, 0.0, 0.43),
            0,
            "crouched stance must not teleport body Z upward past low obstacle"
        );
        assert_eq!(
            view.surface_cylinder_occupancy_pitched([0.05, 0.0, 0.455], 0.0, 0.0, 0.43),
            0,
            "standing height must clear voxel at crouched body Z"
        );

        // Long wheelbase (0.30 m) on clean discrete stairs must remain collision-free.
        let (mut st_grid, st_inf, st_meas, _, _, _, _) = build_discrete_stair_grid(true);
        st_grid.cylinder_offset = 0.30;
        let st_view = st_grid.view(ScanBitmaps {
            inflated: &st_inf,
            measured: &st_meas,
        });
        let h = 0.35;
        assert_eq!(
            st_view.surface_cylinder_occupancy_pitched([0.335, 0.0, 0.325 + h], 0.0, 0.50, h),
            0,
            "0.30 m wheelbase on clean discrete stairs must not falsely collide"
        );
    }

    // ray_occluded detects low-box floor shadows while ignoring overhead lintels.
    #[test]
    fn ray_occluded_sightline() {
        let h = 0.45;
        let (grid, inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(false);
        // Low box at x = 0.50..0.60, y = -0.10..0.10, z = 0.15..0.22 (below body height 0.45).
        let iz_low = (0.20_f64 / res).floor() as usize;
        for ix in 30..=32 {
            for iy in 18..=22 {
                set_bit(&mut meas, sx, sy, ix, iy, iz_low);
            }
        }
        let low_view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert!(
            low_view.ray_occluded([0.0, 0.0, h], [1.2, 0.0, h], h),
            "0.20 m low box must occlude the sensor-to-floor sightline"
        );

        // Overhead lintel at z = 0.58 (above sensor height 0.45) must NOT mask a drop-off.
        let (_, inf2, mut meas2, _, _, _, _) = build_discrete_stair_grid(false);
        let iz_hi = (0.58_f64 / res).floor() as usize;
        if iz_hi < sz {
            for ix in 30..=32 {
                for iy in 18..=22 {
                    set_bit(&mut meas2, sx, sy, ix, iy, iz_hi);
                }
            }
        }
        let hi_view = grid.view(ScanBitmaps {
            inflated: &inf2,
            measured: &meas2,
        });
        assert!(
            !hi_view.ray_occluded([0.0, 0.0, h], [1.2, 0.0, h], h),
            "overhead lintel above sensor height must not report floor occlusion"
        );
    }

    // Thunder V4 (h=0.39, clearance_below=0.05) approaching 0.28 m solid box and Go2 (h=0.35)
    // approaching 0.15 m step under 0.675 m low overhead beam must both stop.
    #[test]
    fn tv4_box_and_step_overhang() {
        let (sx, sy, sz, res) = (100usize, 40usize, 40usize, 0.05);
        let (ox, oy) = (-1.0_f64, -1.0_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let stamp_box = |inf: &mut [u8],
                         meas: &mut [u8],
                         r_m: f64,
                         dz_dn_m: f64,
                         dz_up_m: f64,
                         xr: (f64, f64),
                         yr: (f64, f64),
                         zr: (f64, f64)| {
            let ix0 = ((xr.0 - ox) / res).floor().max(0.0) as isize;
            let ix1 = ((xr.1 - ox) / res).floor().min(sx as f64 - 1.0) as isize;
            let iy0 = ((yr.0 - oy) / res).floor().max(0.0) as isize;
            let iy1 = ((yr.1 - oy) / res).floor().min(sy as f64 - 1.0) as isize;
            let iz0 = (zr.0 / res).floor().max(0.0) as isize;
            let iz1 = (zr.1 / res).floor().min(sz as f64 - 1.0) as isize;
            let r_cells = (r_m / res).ceil() as isize;
            let dz_dn = (dz_dn_m / res).ceil() as isize;
            let dz_up = (dz_up_m / res).ceil() as isize;
            for ix in ix0..=ix1 {
                for iy in iy0..=iy1 {
                    for iz in iz0..=iz1 {
                        set_bit(meas, sx, sy, ix as usize, iy as usize, iz as usize);
                        for dx in -r_cells..=r_cells {
                            for dy in -r_cells..=r_cells {
                                if (dx as f64 * res).hypot(dy as f64 * res) > r_m + 1e-6 {
                                    continue;
                                }
                                let (nx, ny) = (ix + dx, iy + dy);
                                if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                                    continue;
                                }
                                for dz in -dz_dn..=dz_up {
                                    let nz = iz + dz;
                                    if nz >= 0 && nz < sz as isize {
                                        set_bit(
                                            inf,
                                            sx,
                                            sy,
                                            nx as usize,
                                            ny as usize,
                                            nz as usize,
                                        );
                                    }
                                }
                            }
                        }
                    }
                }
            }
        };

        // (a) Thunder V4 (h=0.39, clearance_below=0.05) approaching 0.28 m solid box.
        let mut inf_tv4 = vec![0u8; bytes];
        let mut meas_tv4 = vec![0u8; bytes];
        stamp_box(
            &mut inf_tv4,
            &mut meas_tv4,
            0.31,
            0.35,
            0.05,
            (-1.0, 3.9),
            (-0.8, 0.8),
            (0.025, 0.025),
        );
        stamp_box(
            &mut inf_tv4,
            &mut meas_tv4,
            0.31,
            0.35,
            0.05,
            (0.30, 0.70),
            (-0.6, 0.6),
            (0.025, 0.305),
        );
        let mut cfg_tv4 = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg_tv4.cylinder_offset = 0.17;
        cfg_tv4.cylinder_radius = 0.31;
        cfg_tv4.clearance_below = 0.05;
        cfg_tv4.clearance_above = 0.35;
        cfg_tv4.aabb_min = [ox, oy, 0.0];
        cfg_tv4.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
        let grid_tv4 = ScanGrid::from_parts(&cfg_tv4, Vec::new(), Vec::new());
        let view_tv4 = grid_tv4.view(ScanBitmaps {
            inflated: &inf_tv4,
            measured: &meas_tv4,
        });
        let tv4_z = 0.025 + 0.39;
        // Flat torso slice misses the 0.28 m box (0.305 + 0.05 < 0.415), proving why terrain + shin veto is required.
        assert_eq!(
            view_tv4.braking_occupancy([-0.15, 0.0, tv4_z], 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            0
        );
        assert_eq!(
            view_tv4.surface_cylinder_occupancy_pitched([0.16, 0.0, tv4_z], 0.0, 0.0, 0.39),
            1,
            "SurfaceProbe::Blocked on 0.28 m box must veto surface occupancy"
        );
        assert_eq!(
            view_tv4.braking_occupancy_pitched(
                [-0.15, 0.0, tv4_z],
                0.0,
                0.0,
                0.39,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1,
            "Thunder V4 approaching 0.28 m solid box must stop"
        );
        assert!(
            view_tv4.braking_scale_pitched(
                [0.05, 0.0, tv4_z],
                0.0,
                0.0,
                0.39,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ) <= 1e-6,
            "Thunder V4 next to 0.28 m box must clamp braking scale to zero"
        );

        // (b) Go2 (h=0.35, floor 0.025 m) approaching 0.15 m step (0.175 m) under 0.675 m overhead beam.
        let mut inf_go2 = vec![0u8; bytes];
        let mut meas_go2 = vec![0u8; bytes];
        stamp_box(
            &mut inf_go2,
            &mut meas_go2,
            0.25,
            0.24,
            0.10,
            (-1.0, -0.01),
            (-0.8, 0.8),
            (0.025, 0.025),
        );
        stamp_box(
            &mut inf_go2,
            &mut meas_go2,
            0.25,
            0.24,
            0.10,
            (0.0, 2.0),
            (-0.8, 0.8),
            (0.025, 0.175),
        );
        stamp_box(
            &mut inf_go2,
            &mut meas_go2,
            0.25,
            0.24,
            0.10,
            (0.05, 0.65),
            (-0.8, 0.8),
            (0.675, 0.725),
        );
        let mut cfg_go2 = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg_go2.cylinder_offset = 0.19;
        cfg_go2.cylinder_radius = 0.25;
        cfg_go2.clearance_below = 0.10;
        cfg_go2.clearance_above = 0.24;
        cfg_go2.aabb_min = [ox, oy, 0.0];
        cfg_go2.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
        let grid_go2 = ScanGrid::from_parts(&cfg_go2, Vec::new(), Vec::new());
        let view_go2 = grid_go2.view(ScanBitmaps {
            inflated: &inf_go2,
            measured: &meas_go2,
        });
        let go2_z = 0.025 + 0.35;
        // Flat slice at z=0.375 sits between step inflation (<=0.30) and beam inflation (>=0.40).
        assert_eq!(
            view_go2.braking_occupancy([-0.20, 0.0, go2_z], 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            0
        );
        assert_eq!(
            view_go2.surface_cylinder_occupancy_pitched([0.0, 0.0, go2_z], 0.0, 0.0, 0.35),
            1,
            "stepping onto 0.15 m riser under 0.675 m beam must be blocked"
        );
        assert_eq!(
            view_go2.braking_occupancy_pitched(
                [-0.20, 0.0, go2_z],
                0.0,
                0.0,
                0.35,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1,
            "Go2 approaching 0.15 m step with 0.675 m low overhead beam must stop"
        );
    }

    // Moving obstacle (min_z=0.46) hitting pitched front cylinder (0.525) when body center is 0.45.
    #[test]
    fn pitched_front_pred_hit() {
        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
        let bytes = (sx * sy * sz).div_ceil(8);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let pred = LtScanPrediction {
            start_x: 0.38,
            start_y: 0.0,
            end_x: 0.20,
            end_y: 0.0,
            radius: 0.35,
            min_z: 0.46,
            max_z: 1.60,
        };
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.cylinder_offset = 0.19;
        cfg.cylinder_radius = 0.25;
        cfg.aabb_min = [-1.0, -1.0, 0.0];
        cfg.aabb_max = [3.0, 1.0, 2.0];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), vec![pred]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let start = [0.0, 0.0, 0.45];
        let end = [0.15, 0.0, 0.45];
        let pitch = (0.075_f64 / 0.19).asin(); // z_front = 0.525, z_rear = 0.375
        assert!(!grid.timed_prediction_intersects(start, 0.0, end, 0.0, 0.0, 0.4));
        assert!(view.timed_prediction_intersects_pitched(
            start,
            0.0,
            [0.375, 0.525],
            end,
            0.0,
            [0.375, 0.525],
            0.0,
            0.4,
            false
        ));
        assert!(view.prediction_intersects_pitched(
            start,
            0.0,
            [0.375, 0.525],
            end,
            0.0,
            [0.375, 0.525]
        ));
        assert_eq!(
            view.braking_occupancy_pitched(start, 0.0, pitch, 0.0, 0.5, 0.0, 0.0, 0.2, 1.5, 2.0),
            1,
            "pitched braking must detect moving obstacle intersecting front cylinder at z=0.525"
        );

        // Moving obstacle strictly above the pitched front cylinder (min_z=0.60 > 0.525) remains clear.
        let high_pred = LtScanPrediction { min_z: 0.60, ..pred };
        let hi_grid = ScanGrid::from_parts(&cfg, Vec::new(), vec![high_pred]);
        let hi_view = hi_grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert!(!hi_view.timed_prediction_intersects_pitched(
            start,
            0.0,
            [0.375, 0.525],
            end,
            0.0,
            [0.375, 0.525],
            0.0,
            0.4,
            false
        ));
        assert_eq!(
            hi_view.braking_occupancy_pitched(start, 0.0, pitch, 0.0, 0.5, 0.0, 0.0, 0.2, 1.5, 2.0),
            0
        );
    }

    // Real 0.23 m discrete risers (0.025 -> 0.255 m, layer 0 -> layer 5) pass on 5 cm grid
    // while 0.28 m solid boxes stop strictly across phases.
    #[test]
    fn riser_23cm_passes_box_28cm_stops() {
        let (sx, sy, sz, res) = (100usize, 40usize, 40usize, 0.05);
        let (ox, oy) = (-1.0_f64, -1.0_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let stamp_pt = |inf: &mut [u8],
                        meas: &mut [u8],
                        r_m: f64,
                        dz_dn_m: f64,
                        dz_up_m: f64,
                        x: f64,
                        y: f64,
                        z: f64| {
            let ix = ((x - ox) / res).floor() as isize;
            let iy = ((y - oy) / res).floor() as isize;
            let iz = (z / res).floor() as isize;
            if ix >= 0
                && ix < sx as isize
                && iy >= 0
                && iy < sy as isize
                && iz >= 0
                && iz < sz as isize
            {
                set_bit(meas, sx, sy, ix as usize, iy as usize, iz as usize);
            }
            let r_cells = (r_m / res).ceil() as isize;
            let dz_dn = (dz_dn_m / res).ceil() as isize;
            let dz_up = (dz_up_m / res).ceil() as isize;
            for dx in -r_cells..=r_cells {
                for dy in -r_cells..=r_cells {
                    if (dx as f64 * res).hypot(dy as f64 * res) > r_m + 1e-6 {
                        continue;
                    }
                    let (nx, ny) = (ix + dx, iy + dy);
                    if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                        continue;
                    }
                    for dz in -dz_dn..=dz_up {
                        let nz = iz + dz;
                        if nz >= 0 && nz < sz as isize {
                            set_bit(inf, sx, sy, nx as usize, ny as usize, nz as usize);
                        }
                    }
                }
            }
        };

        // 1. Multi-step 0.23 m / 0.28 m discrete stairs starting at 0.025 -> 0.255 (layer 0 -> layer 5).
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let stair_z = |x: f64| -> f64 {
            if x < 0.0 {
                0.025
            } else if x >= 0.84 {
                0.025 + 3.0 * 0.23
            } else {
                let k = (x / 0.28).floor() + 1.0;
                0.025 + k * 0.23
            }
        };
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            let z = stair_z(x);
            let prev_z = if ix > 0 { stair_z(x - res) } else { z };
            for iy in 4..36 {
                let y = oy + (iy as f64 + 0.5) * res;
                stamp_pt(&mut inf, &mut meas, 0.25, 0.24, 0.10, x, y, z);
                if z > prev_z + 0.01 {
                    let mut rz = prev_z;
                    while rz < z {
                        stamp_pt(&mut inf, &mut meas, 0.25, 0.24, 0.10, x, y, rz);
                        rz += res;
                    }
                }
            }
        }
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.cylinder_offset = 0.19;
        cfg.cylinder_radius = 0.25;
        cfg.clearance_below = 0.10;
        cfg.clearance_above = 0.24;
        cfg.aabb_min = [ox, oy, 0.0];
        cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let view = grid.view(bits);
        let h = 0.35;
        let ref_z = 0.025 + h;
        assert!(
            matches!(
                grid.probe_surface_z(bits, 0.10, 0.0, ref_z, h, SURFACE_MAX_DZ_M),
                SurfaceProbe::Clear(_)
            ),
            "0.025 -> 0.255 m (layer 0 -> layer 5) riser must resolve Clear"
        );
        assert_eq!(
            view.braking_occupancy_pitched(
                [-0.20, 0.0, ref_z],
                0.0,
                0.0,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            0,
            "flat approach onto 0.23 m discrete riser must pass"
        );

        // 2. Solid 0.28 m box on z = 0.00 m floor (0.00 -> 0.28, layer 0 -> layer 5 with pos[2] = 0.00 + h) must stop.
        let mut inf_b = vec![0u8; bytes];
        let mut meas_b = vec![0u8; bytes];
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            for iy in 4..36 {
                let y = oy + (iy as f64 + 0.5) * res;
                stamp_pt(&mut inf_b, &mut meas_b, 0.25, 0.24, 0.10, x, y, 0.00);
                if (0.15..=0.55).contains(&x) {
                    let mut rz = 0.05;
                    while rz <= 0.28 + 1e-6 {
                        stamp_pt(&mut inf_b, &mut meas_b, 0.25, 0.24, 0.10, x, y, rz);
                        rz += res;
                    }
                }
            }
        }
        let bits_b = ScanBitmaps {
            inflated: &inf_b,
            measured: &meas_b,
        };
        let view_b = grid.view(bits_b);
        assert_eq!(
            grid.probe_surface_z(bits_b, 0.35, 0.0, h, h, SURFACE_MAX_DZ_M),
            SurfaceProbe::Blocked,
            "0.28 m solid box on z=0.00 floor must return Blocked"
        );
        assert_eq!(
            view_b.braking_occupancy_pitched(
                [-0.15, 0.0, h],
                0.0,
                0.0,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1,
            "0.28 m solid box must stop braking"
        );
    }

    // Thunder V4 passes 0.16/0.28 stairs (ascent/descent/oblique) while 0.28 m side boxes
    // and narrow stepped curbs remain blocked.
    #[test]
    fn tv4_stairs_clear_and_box_blocked() {
        let (sx, sy, sz, res) = (100usize, 50usize, 40usize, 0.05);
        let (ox, oy) = (-1.0_f64, -1.25_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let stamp_pt = |inf: &mut [u8], meas: &mut [u8], x: f64, y: f64, z: f64| {
            let ix = ((x - ox) / res).floor() as isize;
            let iy = ((y - oy) / res).floor() as isize;
            let iz = (z / res).floor() as isize;
            if ix >= 0
                && ix < sx as isize
                && iy >= 0
                && iy < sy as isize
                && iz >= 0
                && iz < sz as isize
            {
                set_bit(meas, sx, sy, ix as usize, iy as usize, iz as usize);
            }
            let r_cells = (0.31_f64 / res).ceil() as isize;
            let dz_dn = (0.35_f64 / res).ceil() as isize;
            let dz_up = (0.05_f64 / res).ceil() as isize;
            for dx in -r_cells..=r_cells {
                for dy in -r_cells..=r_cells {
                    if (dx as f64 * res).hypot(dy as f64 * res) > 0.31 + 1e-6 {
                        continue;
                    }
                    let (nx, ny) = (ix + dx, iy + dy);
                    if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                        continue;
                    }
                    for dz in -dz_dn..=dz_up {
                        let nz = iz + dz;
                        if nz >= 0 && nz < sz as isize {
                            set_bit(inf, sx, sy, nx as usize, ny as usize, nz as usize);
                        }
                    }
                }
            }
        };
        let stair_z = |x: f64| -> f64 {
            if x < 0.0 {
                0.025
            } else if x >= 6.0 * 0.28 {
                0.025 + 6.0 * 0.16
            } else {
                0.025 + ((x / 0.28).floor() + 1.0) * 0.16
            }
        };
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            let z = stair_z(x);
            let prev_z = if ix > 0 { stair_z(x - res) } else { z };
            for iy in 2..(sy - 2) {
                let y = oy + (iy as f64 + 0.5) * res;
                stamp_pt(&mut inf, &mut meas, x, y, z);
                if z > prev_z + 0.01 {
                    let mut rz = prev_z;
                    while rz < z {
                        stamp_pt(&mut inf, &mut meas, x, y, rz);
                        rz += res;
                    }
                }
            }
        }
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.cylinder_offset = 0.17;
        cfg.cylinder_radius = 0.31;
        cfg.clearance_below = 0.05;
        cfg.clearance_above = 0.35;
        cfg.aabb_min = [ox, oy, 0.0];
        cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let h = 0.39;

        // Flat approach directly before Step 1 (front cylinder at x = -0.01 within 0.31 m of Step 2).
        assert_eq!(
            view.surface_cylinder_occupancy_pitched([-0.18, 0.0, 0.025 + h], 0.0, 0.0, h),
            0
        );
        assert_eq!(
            view.braking_occupancy_pitched(
                [-0.18, 0.0, 0.025 + h],
                0.0,
                0.0,
                h,
                0.5,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            0
        );
        // Mid-stair tread, oblique 30-deg approach, and descending approach all stay clear.
        assert_eq!(
            view.surface_cylinder_occupancy_pitched([0.38, 0.0, 0.345 + h], 0.0, 0.45, h),
            0
        );
        assert_eq!(
            view.surface_cylinder_occupancy_pitched([-0.18, 0.0, 0.025 + h], 0.52, 0.0, h),
            0
        );
        assert_eq!(
            view.surface_cylinder_occupancy_pitched(
                [-0.18, 0.0, 0.025 + h],
                std::f64::consts::PI,
                0.0,
                h
            ),
            0
        );

        // Place a 0.28 m solid box on the side of the approach (y in [0.225, 0.55]): must block.
        let mut inf_side = inf.clone();
        let mut meas_side = meas.clone();
        for ix in 16..24 {
            let x = ox + (ix as f64 + 0.5) * res;
            for iy in 29..36 {
                let y = oy + (iy as f64 + 0.5) * res;
                for rz in [0.025, 0.075, 0.125, 0.175, 0.225, 0.275, 0.305] {
                    stamp_pt(&mut inf_side, &mut meas_side, x, y, rz);
                }
            }
        }
        let side_view = grid.view(ScanBitmaps {
            inflated: &inf_side,
            measured: &meas_side,
        });
        assert_eq!(
            side_view.surface_cylinder_occupancy_pitched([-0.18, 0.0, 0.025 + h], 0.0, 0.0, h),
            1,
            "0.28 m box beside stairs must still block Thunder V4"
        );

        // Narrow 8 cm chamfered/stepped curb (< 0.20 m from cylinder) rising to 0.305 m must block.
        let mut inf_curb = vec![0u8; bytes];
        let mut meas_curb = vec![0u8; bytes];
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            for iy in 2..(sy - 2) {
                let y = oy + (iy as f64 + 0.5) * res;
                stamp_pt(&mut inf_curb, &mut meas_curb, x, y, 0.025);
                if (0.05..0.11).contains(&x) {
                    for rz in [0.075, 0.125, 0.175] {
                        stamp_pt(&mut inf_curb, &mut meas_curb, x, y, rz);
                    }
                } else if (0.11..0.35).contains(&x) {
                    for rz in [0.075, 0.125, 0.175, 0.225, 0.275, 0.305] {
                        stamp_pt(&mut inf_curb, &mut meas_curb, x, y, rz);
                    }
                }
            }
        }
        let curb_view = grid.view(ScanBitmaps {
            inflated: &inf_curb,
            measured: &meas_curb,
        });
        assert_eq!(
            curb_view.surface_cylinder_occupancy_pitched([-0.18, 0.0, 0.025 + h], 0.0, 0.0, h),
            1,
            "narrow chamfered 0.28 m curb within 0.20 m must remain blocked"
        );

        // Shifted Z frame (grid_from_planning_translation[2]=0.50, aabb_min[2]=0.40) must not
        // bypass shin-layer detection when planning z_shin (0.355) < grid aabb_min[2] (0.40).
        let oz_shift = 0.40_f64;
        let mut inf_sh = vec![0u8; bytes];
        let mut meas_sh = vec![0u8; bytes];
        let stamp_shifted = |inf_b: &mut [u8], meas_b: &mut [u8], x: f64, y: f64, gz: f64| {
            let ix = ((x - ox) / res).floor() as isize;
            let iy = ((y - oy) / res).floor() as isize;
            let iz = ((gz - oz_shift) / res).floor() as isize;
            if ix >= 0
                && ix < sx as isize
                && iy >= 0
                && iy < sy as isize
                && iz >= 0
                && iz < sz as isize
            {
                set_bit(meas_b, sx, sy, ix as usize, iy as usize, iz as usize);
            }
            let r_cells = (0.31_f64 / res).ceil() as isize;
            let dz_dn = (0.35_f64 / res).ceil() as isize;
            let dz_up = (0.05_f64 / res).ceil() as isize;
            for dx in -r_cells..=r_cells {
                for dy in -r_cells..=r_cells {
                    if (dx as f64 * res).hypot(dy as f64 * res) > 0.31 + 1e-6 {
                        continue;
                    }
                    let (nx, ny) = (ix + dx, iy + dy);
                    if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                        continue;
                    }
                    for dz in -dz_dn..=dz_up {
                        let nz = iz + dz;
                        if nz >= 0 && nz < sz as isize {
                            set_bit(inf_b, sx, sy, nx as usize, ny as usize, nz as usize);
                        }
                    }
                }
            }
        };
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            for iy in 2..(sy - 2) {
                let y = oy + (iy as f64 + 0.5) * res;
                stamp_shifted(&mut inf_sh, &mut meas_sh, x, y, 0.525); // planning floor 0.025 + 0.50
                if (0.20..=0.55).contains(&x) && (-0.5..=0.5).contains(&y) {
                    for gz in [0.575, 0.625, 0.675, 0.725, 0.775, 0.805] {
                        stamp_shifted(&mut inf_sh, &mut meas_sh, x, y, gz);
                    }
                }
            }
        }
        let mut cfg_sh = cfg;
        cfg_sh.aabb_min = [ox, oy, oz_shift];
        cfg_sh.aabb_max = [
            ox + sx as f64 * res,
            oy + sy as f64 * res,
            oz_shift + sz as f64 * res,
        ];
        cfg_sh.grid_from_planning_translation = [0.0, 0.0, 0.50];
        let g_sh = ScanGrid::from_parts(&cfg_sh, Vec::new(), Vec::new());
        let v_sh = g_sh.view(ScanBitmaps {
            inflated: &inf_sh,
            measured: &meas_sh,
        });
        assert_eq!(
            v_sh.surface_cylinder_occupancy_pitched([-0.18, 0.0, 0.025 + h], 0.0, 0.0, h),
            1,
            "shifted Z frame must still enforce Thunder V4 shin-layer box veto"
        );
    }

    // Non-zero grid_from_planning_translation[2] preserves overhead beam checks,
    // crouched braking stays crouched across i >= 1, and 10 cm scan-ring gaps bridge cleanly.
    #[test]
    fn crouch_braking_and_ring_gap() {
        let (grid_base, mut inf, meas, sx, sy, sz, res) = build_discrete_stair_grid(false);
        // Stamp low obstacle at x = 0.55 (front cylinder center for pos.x = 0.36), z = 0.325 (iz = 6).
        let ix_obs = ((0.55_f64 + 1.0) / res).floor() as usize;
        let iy_obs = ((0.0_f64 + 1.0) / res).floor() as usize;
        let iz_obs = (0.325_f64 / res).floor() as usize;
        set_bit(&mut inf, sx, sy, ix_obs, iy_obs, iz_obs);
        set_bit(&mut inf, sx, sy, ix_obs + 1, iy_obs, iz_obs);
        let view = grid_base.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert_eq!(
            view.braking_occupancy_pitched(
                [0.05, 0.0, 0.325],
                0.0,
                0.0,
                0.43,
                0.8,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1,
            "crouched braking must stay at crouched Z across i >= 1 and hit z=0.325 obstacle"
        );
        assert_eq!(
            view.braking_occupancy_pitched(
                [0.05, 0.0, 0.455],
                0.0,
                0.0,
                0.43,
                0.8,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            0,
            "standing braking must clear z=0.325 obstacle"
        );

        // Non-zero grid_from_planning_translation[2] = +0.20 m must still catch 0.675 m low beam.
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.cylinder_offset = 0.19;
        cfg.cylinder_radius = 0.25;
        cfg.clearance_below = 0.10;
        cfg.clearance_above = 0.24;
        cfg.aabb_min = [-1.0, -1.0, 0.0];
        cfg.aabb_max = [
            -1.0 + sx as f64 * res,
            -1.0 + sy as f64 * res,
            sz as f64 * res,
        ];
        cfg.grid_from_planning_translation = [0.0, 0.0, 0.20];
        let g_shift = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let mut meas_beam = vec![0u8; meas.len()];
        let inf_beam = vec![0u8; inf.len()];
        for ix in 0..sx {
            for iy in 4..(sy - 4) {
                // Grid floor at z_grid = 0.225 (planning floor = 0.025); step at x >= 0.0 to z_grid = 0.375.
                let x = -1.0 + (ix as f64 + 0.5) * res;
                let gz = if x < 0.0 { 0.225 } else { 0.375 };
                set_bit(&mut meas_beam, sx, sy, ix, iy, (gz / res).floor() as usize);
                if (0.05..=0.65).contains(&x) {
                    set_bit(&mut meas_beam, sx, sy, ix, iy, (0.875_f64 / res).floor() as usize);
                }
            }
        }
        let v_shift = g_shift.view(ScanBitmaps {
            inflated: &inf_beam,
            measured: &meas_beam,
        });
        assert_eq!(
            v_shift.braking_occupancy_pitched(
                [-0.20, 0.0, 0.025 + 0.35],
                0.0,
                0.0,
                0.35,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1,
            "positive grid_from_planning_translation[2] must not shrink overhead headroom check"
        );

        // 10 cm (2-voxel) scan-ring gap on Step 1 must bridge during braking (max_ring = 2).
        let (st_grid, st_inf, mut st_meas, ssx, ssy, ssz, _) = build_discrete_stair_grid(true);
        // Clear two consecutive X columns on Step 1 (ix=21..=22) in measured bits.
        for ix in 21..=22 {
            for iy in 0..ssy {
                for iz in 0..ssz {
                    let lin = (iz * ssy + iy) * ssx + ix;
                    st_meas[lin >> 3] &= !(1u8 << (lin & 7));
                }
            }
        }
        let st_view = st_grid.view(ScanBitmaps {
            inflated: &st_inf,
            measured: &st_meas,
        });
        assert_eq!(
            st_view.braking_occupancy_pitched(
                [-0.15, 0.0, 0.025 + 0.35],
                0.0,
                0.0,
                0.35,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            0,
            "10 cm scan-ring gap on discrete stairs must bridge cleanly during braking"
        );
    }

    // Symmetric rear-cylinder 0.23 m riser lift on descent and sloped initial-column departure.
    #[test]
    fn rear_riser_lift_and_slope_depart() {
        let (sx, sy, sz, res) = (100usize, 40usize, 40usize, 0.05);
        let (ox, oy) = (-1.0_f64, -1.0_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let stamp_pt = |inf: &mut [u8], meas: &mut [u8], x: f64, y: f64, z: f64| {
            let ix = ((x - ox) / res).floor() as isize;
            let iy = ((y - oy) / res).floor() as isize;
            let iz = (z / res).floor() as isize;
            if ix >= 0
                && ix < sx as isize
                && iy >= 0
                && iy < sy as isize
                && iz >= 0
                && iz < sz as isize
            {
                set_bit(meas, sx, sy, ix as usize, iy as usize, iz as usize);
            }
            for dx in -5isize..=5 {
                for dy in -5isize..=5 {
                    if (dx as f64 * res).hypot(dy as f64 * res) > 0.25 + 1e-6 {
                        continue;
                    }
                    let (nx, ny) = (ix + dx, iy + dy);
                    if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                        continue;
                    }
                    for dz in -5isize..=2 {
                        let nz = iz + dz;
                        if nz >= 0 && nz < sz as isize {
                            set_bit(inf, sx, sy, nx as usize, ny as usize, nz as usize);
                        }
                    }
                }
            }
        };
        // Step 1 at x < 0.0 (z = 0.255), lower floor at x >= 0.0 (z = 0.025).
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            let z = if x < 0.0 { 0.255 } else { 0.025 };
            for iy in 4..36 {
                let y = oy + (iy as f64 + 0.5) * res;
                stamp_pt(&mut inf, &mut meas, x, y, z);
                if (-0.05..0.0).contains(&x) {
                    let mut rz = 0.025;
                    while rz < 0.255 {
                        stamp_pt(&mut inf, &mut meas, x, y, rz);
                        rz += res;
                    }
                }
            }
        }
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.cylinder_offset = 0.19;
        cfg.cylinder_radius = 0.25;
        cfg.clearance_below = 0.10;
        cfg.clearance_above = 0.24;
        cfg.aabb_min = [ox, oy, 0.0];
        cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let h = 0.35;
        // Go2 facing +x just off the 0.23 m step: both cylinders on Floor 0, rear within 0.25 m of riser.
        assert_eq!(
            view.surface_cylinder_occupancy_pitched([0.20, 0.0, 0.025 + h], 0.0, 0.0, h),
            0,
            "symmetric rear-cylinder lift must clear Go2 descending 0.23 m step"
        );
        assert_eq!(
            view.braking_occupancy_pitched(
                [0.20, 0.0, 0.025 + h],
                0.0,
                0.0,
                h,
                0.5,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            0
        );

        // Sloped wall departure where Z steps into (init_ix, init_iy, iz0 + 1) before exiting
        // the outermost wall column laterally along +y.
        let mut inf_s = vec![0u8; bytes];
        let mut meas_s = vec![0u8; bytes];
        for iy in 0..sy {
            let y = oy + (iy as f64 + 0.5) * res;
            let fz = (0.10 + 0.30 * (y + 1.0)).clamp(0.05, 1.20);
            let fiz = (fz / res).floor() as usize;
            for ix in 0..sx {
                set_bit(&mut meas_s, sx, sy, ix, iy, fiz);
            }
        }
        // Outermost inflated wall face ends at iy = 20 (y < 0.05); both cylinders sit at y = 0.005
        // (iy = 20) while sidestepping +y up the ramp so DDA crosses Z before exiting iy = 20.
        for ix in 0..sx {
            for iy in 0..=20 {
                for iz in 0..sz {
                    set_bit(&mut inf_s, sx, sy, ix, iy, iz);
                }
            }
        }
        let view_s = grid.view(ScanBitmaps {
            inflated: &inf_s,
            measured: &meas_s,
        });
        let start = [0.0, 0.005, 0.398 + h];
        let end = [0.0, 0.30, 0.49 + h];
        assert!(
            view_s.boundary_departure_free_surface(start, 0.0, 0.0, h, end),
            "sloped departure exiting initial wall column after Z step must succeed"
        );
        assert!(
            !view_s.boundary_departure_free_surface(start, 0.0, 0.0, h, [0.0, 0.005, 0.49 + h]),
            "pure-vertical move inside an occupied wall column must stay blocked"
        );
    }

    // escape_clear_supported & escape_ground_supported pass 12-deg ramps, near-torso shadows
    // bridged by far floor, and 0.30 m occluded floor, while vetoing unobserved cliffs & drops.
    #[test]
    fn escape_supported_ramp_and_shadow() {
        let (sx, sy, sz, res) = (100usize, 40usize, 40usize, 0.05);
        let (ox, oy) = (-2.0_f64, -1.0_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.cylinder_offset = 0.19;
        cfg.cylinder_radius = 0.25;
        cfg.aabb_min = [ox, oy, 0.0];
        cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let h = 0.35;

        // 1. 12-deg ramp (tan ~ 0.213): flat target[2]=pos[2] follows ramp via escape_clear_supported.
        let inf = vec![0u8; bytes];
        let mut meas_ramp = vec![0u8; bytes];
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            let fz = (0.45 + 0.213 * x).clamp(0.025, 1.40);
            let fiz = (fz / res).floor() as usize;
            for iy in 4..36 {
                set_bit(&mut meas_ramp, sx, sy, ix, iy, fiz);
            }
        }
        let v_ramp = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas_ramp,
        });
        assert!(
            v_ramp.escape_clear_supported([0.0, 0.0, 0.45 + h], 0.0, [-0.60, 0.0, 0.45 + h], h),
            "12-deg ramp recovery escape with flat target[2] must succeed"
        );

        // 2. Near-torso rear shadow (gap x in (-0.38, -0.04)) bridged by observed floor at x <= -0.40.
        let mut meas_sh = vec![0u8; bytes];
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            if x >= -0.04 || x <= -0.40 {
                for iy in 4..36 {
                    set_bit(&mut meas_sh, sx, sy, ix, iy, 12); // z = 0.625
                }
            }
        }
        let v_sh = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas_sh,
        });
        let p0 = [0.0, 0.0, 0.625 + h];
        assert!(
            v_sh.escape_ground_supported(p0, [-0.22, 0.0, p0[2]], h),
            "near-torso shadow bridged by same-level floor must allow short reverse escape"
        );

        // 3. Unobserved open cliff (no floor for x < -0.02) must block 0.20 m & 0.25 m probes (no ratchet).
        let mut meas_cliff = vec![0u8; bytes];
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            if x >= -0.02 {
                for iy in 4..36 {
                    set_bit(&mut meas_cliff, sx, sy, ix, iy, 12);
                }
            }
        }
        let v_cliff = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas_cliff,
        });
        assert!(!v_cliff.escape_ground_supported(p0, [-0.20, 0.0, p0[2]], h));
        assert!(!v_cliff.escape_ground_supported(p0, [-0.25, 0.0, p0[2]], h));
        assert!(!v_cliff.escape_clear_supported(p0, 0.0, [-0.25, 0.0, p0[2]], h));

        // 4. Confirmed lower drop-off (z = 0.125 below x < -0.04) blocks even if far floor exists.
        let mut meas_drop = meas_sh.clone();
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            if (-0.38..-0.04).contains(&x) {
                for iy in 4..36 {
                    set_bit(&mut meas_drop, sx, sy, ix, iy, 2); // z = 0.125 (0.50 m drop)
                }
            }
        }
        let v_drop = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas_drop,
        });
        assert!(
            !v_drop.escape_ground_supported(p0, [-0.22, 0.0, p0[2]], h),
            "confirmed lower surface below must veto reverse escape"
        );

        // 5. Short-range 0.30 m low-obstacle sightline occlusion is detected by ray_occluded.
        let mut meas_occ = meas_cliff.clone();
        let ix_box = ((-0.15 - ox) / res).floor() as usize;
        let iy_mid = ((0.0 - oy) / res).floor() as usize;
        for iz in 14..=17 {
            set_bit(&mut meas_occ, sx, sy, ix_box, iy_mid, iz);
        }
        let v_occ = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas_occ,
        });
        assert!(v_occ.ray_occluded(p0, [-0.30, 0.0, p0[2]], h));
    }

    // blocked_reference_span clears flat approach onto stairs and descending crest while
    // keeping 90-deg landing turns from pitching into end walls.
    #[test]
    fn blocked_span_stair_corners() {
        let h = 0.35;
        let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(true);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });

        // Descending route from upper flat landing (x >= 1.40) down 6 discrete stairs to lower landing.
        let top_z = 0.025 + 6.0 * 0.16 + h;
        let desc_route = [
            2.20,
            0.0,
            top_z,
            1.54,
            0.0,
            top_z,
            -0.14,
            0.0,
            0.025 + h,
            -0.60,
            0.0,
            0.025 + h,
        ];
        assert!(
            view.blocked_reference_span([2.10, 0.0, top_z], &desc_route, 0.05)
                .is_none(),
            "unobstructed descending crest must not trigger a false blocked span"
        );

        // Flat approach onto ascending stairs with Thunder V4 radius (0.31 m) must clear via off+r lookahead.
        let mut tv4_cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        tv4_cfg.cylinder_offset = 0.17;
        tv4_cfg.cylinder_radius = 0.31;
        tv4_cfg.clearance_below = 0.05;
        tv4_cfg.clearance_above = 0.35;
        tv4_cfg.aabb_min = [-1.0, -1.0, 0.0];
        tv4_cfg.aabb_max = [
            -1.0 + sx as f64 * res,
            -1.0 + sy as f64 * res,
            sz as f64 * res,
        ];
        let tv4_grid = ScanGrid::from_parts(&tv4_cfg, Vec::new(), Vec::new());
        let tv4_view = tv4_grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let asc_route = [
            -0.60,
            0.0,
            0.025 + 0.39,
            -0.14,
            0.0,
            0.025 + 0.39,
            1.54,
            0.0,
            0.025 + 6.0 * 0.16 + 0.39,
            2.20,
            0.0,
            0.025 + 6.0 * 0.16 + 0.39,
        ];
        assert!(
            tv4_view
                .blocked_reference_span([-0.55, 0.0, 0.025 + 0.39], &asc_route, 0.05)
                .is_none(),
            "Thunder V4 flat approach onto ascending stairs must not trigger a false blocked span"
        );

        // 90-deg landing turn onto stairs with a real wall directly beyond the turn corner at x = 0.10.
        let ix_wall = ((0.10 - (-1.0)) / res).floor() as usize;
        for iy in 14..=26 {
            for iz in 4..20 {
                set_bit(&mut meas, sx, sy, ix_wall, iy, iz);
                set_bit(&mut inf, sx, sy, ix_wall, iy, iz);
            }
        }
        let turn_view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let turn_route = [
            -0.60,
            0.0,
            0.025 + h,
            -0.05,
            0.0,
            0.025 + h,
            -0.05,
            1.00,
            0.025 + 0.60 + h,
        ];
        assert!(
            turn_view
                .blocked_reference_span([-0.55, 0.0, 0.025 + h], &turn_route, 0.05)
                .is_some(),
            "90-deg landing turn must not project perpendicular stair slope past end wall"
        );
    }

    // has_lower_surface_below ignores out-of-Z-AABB goals; contains_point reports bounds;
    // ascending ray_occluded distinguishes occluded mezzanines from open mid-air.
    #[test]
    fn lower_surface_z_aabb_and_occluded() {
        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
        let (ox, oy) = (-1.0_f64, -1.0_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        for ix in 0..sx {
            for iy in 4..36 {
                set_bit(&mut meas, sx, sy, ix, iy, 0); // Floor 1 at z = 0.025
            }
        }
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [ox, oy, 0.0];
        cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res]; // z in [0.0, 2.0]
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let h = 0.35;

        // Open mid-air inside Z AABB: detected as lower surface below and unoccluded.
        assert!(view.contains_point([2.0, 0.0, 1.15]));
        assert!(view.has_lower_surface_below([2.0, 0.0, 1.15], h, 0.25));
        assert!(!view.ray_occluded([0.0, 0.0, 0.35], [2.0, 0.0, 1.15], h));

        // 2nd-floor goal above local Z AABB (expected_floor_z = 2.15 > 2.0): never false-clamps to Floor 1.
        assert!(!view.contains_point([2.0, 0.0, 2.50]));
        assert!(!view.has_lower_surface_below([2.0, 0.0, 2.50], h, 0.25));

        // Mezzanine slab/stair riser occluding upward sightline from [0,0,0.35] to [2.0,0,1.55] (floor 1.20).
        let mut meas_mez = meas.clone();
        let ix_slab = ((1.20 - ox) / res).floor() as usize;
        let iy_mid = ((0.0 - oy) / res).floor() as usize;
        let iz_slab = (0.85_f64 / res).floor() as usize;
        set_bit(&mut meas_mez, sx, sy, ix_slab, iy_mid, iz_slab);
        let v_mez = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas_mez,
        });
        assert!(
            v_mez.ray_occluded([0.0, 0.0, 0.35], [2.0, 0.0, 1.55], h),
            "ascending sightline hitting mezzanine/stair slab must report occluded"
        );
    }

    // Verify single-pass braking_scale[_pitched], split braking, and u64 column bitset match exact queries.
    #[test]
    fn fast_braking_matches_bisection() {
        let (sx, sy, sz, res) = (80usize, 80usize, 40usize, 0.05);
        let (ox, oy) = (-2.0_f64, -2.0_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        // Flat floor at iz = 0, plus solid 0.50 m wall at x = 0.85..0.95.
        for ix in 4..76 {
            for iy in 4..76 {
                set_bit(&mut meas, sx, sy, ix, iy, 0);
            }
        }
        let ix_wall = ((0.85 - ox) / res).floor() as usize;
        for ix in ix_wall..=(ix_wall + 1) {
            for iy in 30..50 {
                for iz in 1..16 {
                    set_bit(&mut meas, sx, sy, ix, iy, iz);
                }
            }
        }
        for ix in (ix_wall - 5)..=(ix_wall + 6) {
            for iy in 25..55 {
                for iz in 0..22 {
                    set_bit(&mut inf, sx, sy, ix, iy, iz);
                }
            }
        }
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [ox, oy, 0.0];
        cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
        cfg.cylinder_offset = 0.18;
        cfg.cylinder_radius = 0.25;
        cfg.clearance_below = 0.20;
        cfg.clearance_above = 0.35;
        let preds = vec![LtScanPrediction {
            start_x: 0.45,
            start_y: 0.90,
            end_x: 0.45,
            end_y: -0.10,
            radius: 0.35,
            min_z: 0.0,
            max_z: 1.5,
        }];
        cfg.prediction_horizon_s = 1.2;

        // 1. Static pitched braking scale must yield a verified-safe scale close to bisection.
        let grid_static = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let s_fast = grid_static.braking_scale_pitched(
            bits,
            [0.0, 0.0, 0.375],
            0.0,
            0.0,
            0.35,
            1.0,
            0.0,
            0.15,
            0.15,
            1.2,
            2.0,
        );
        assert!(
            s_fast > 0.1 && s_fast < 0.95,
            "expected partial scale before wall, got {s_fast}"
        );
        assert_eq!(
            grid_static.braking_occupancy_pitched_static(
                bits,
                [0.0, 0.0, 0.375],
                0.0,
                0.0,
                0.35,
                s_fast,
                0.0,
                0.15 * s_fast,
                0.15,
                1.2,
                2.0,
            ),
            0,
            "returned braking_scale_pitched={s_fast} must be collision-free"
        );
        // Slightly above s_fast must collide (tightness check).
        assert_ne!(
            grid_static.braking_occupancy_pitched_static(
                bits,
                [0.0, 0.0, 0.375],
                0.0,
                0.0,
                0.35,
                (s_fast + 0.08).min(1.0),
                0.0,
                0.15 * (s_fast + 0.08).min(1.0),
                0.15,
                1.2,
                2.0,
            ),
            0,
            "braking_scale_pitched={s_fast} must not be overly conservative"
        );

        // 2. Dynamic + fused split check: static clear on short crawl, dynamic blocked on faster run.
        let grid_dyn = ScanGrid::from_parts(&cfg, Vec::new(), preds);
        let (st_occ, dn_occ) = grid_dyn.braking_occupancy_pitched_split(
            bits,
            [-0.5, 0.0, 0.375],
            0.0,
            0.0,
            0.35,
            0.8,
            0.0,
            0.0,
            0.15,
            1.0,
            2.0,
        );
        let ref_st = grid_dyn.braking_occupancy_pitched_static(
            bits,
            [-0.5, 0.0, 0.375],
            0.0,
            0.0,
            0.35,
            0.8,
            0.0,
            0.0,
            0.15,
            1.0,
            2.0,
        );
        let ref_comb = grid_dyn.braking_occupancy_pitched(
            bits,
            [-0.5, 0.0, 0.375],
            0.0,
            0.0,
            0.35,
            0.8,
            0.0,
            0.0,
            0.15,
            1.0,
            2.0,
        );
        assert_eq!(st_occ, ref_st);
        assert_eq!(if st_occ != 0 { st_occ } else { dn_occ }, ref_comb);

        let s_dyn = grid_dyn.braking_scale_pitched(
            bits,
            [-0.5, 0.0, 0.375],
            0.0,
            0.0,
            0.35,
            1.0,
            0.0,
            0.0,
            0.15,
            1.0,
            2.0,
        );
        assert!(
            (0.0..1.0).contains(&s_dyn),
            "dynamic obstacle must reduce scale: {s_dyn}"
        );
        if s_dyn > 0.0 {
            assert_eq!(
                grid_dyn.braking_occupancy_pitched(
                    bits,
                    [-0.5, 0.0, 0.375],
                    0.0,
                    0.0,
                    0.35,
                    s_dyn,
                    0.0,
                    0.0,
                    0.15,
                    1.0,
                    2.0,
                ),
                0
            );
        }
    }

    // Column-indexed u128 bitmasks must match raw Z-major bitmap queries bit-for-bit across
    // multi-floor slabs, ramps, steps, sparse support, and pitched/rolled full-body OBBs.
    #[test]
    fn surface_layer_z_cols_exact_parity() {
        let (sx, sy, sz) = (64usize, 48usize, 80usize);
        let plane = sx * sy;
        let bytes = (plane * sz).div_ceil(8);
        let res = 0.05;
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.6, -1.2, -0.5];
        cfg.aabb_max = [
            -1.6 + sx as f64 * res,
            -1.2 + sy as f64 * res,
            -0.5 + sz as f64 * res,
        ];
        cfg.cylinder_offset = 0.17;
        cfg.cylinder_radius = 0.31;
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let set_bit = |buf: &mut [u8], ix: usize, iy: usize, iz: usize| {
            let lin = iz * plane + iy * sx + ix;
            buf[lin >> 3] |= 1u8 << (lin & 7);
        };
        // Ramp + multi-floor overhang + sparse gap + side obstacle boxes.
        for ix in 4usize..60 {
            let z_ramp = 10 + (ix.saturating_sub(14) / 3).min(24);
            for iy in 6..42 {
                if ix % 7 == 0 && iy % 5 == 0 {
                    continue; // sparse floor hole
                }
                set_bit(&mut sup, ix, iy, z_ramp);
                if ix >= 30 && iy >= 20 {
                    set_bit(&mut sup, ix, iy, (z_ramp + 36).min(sz - 1)); // upper floor
                }
            }
            for iz in (z_ramp + 2)..(z_ramp + 18).min(sz) {
                set_bit(&mut obs, ix, 6, iz);
                set_bit(&mut obs, ix, 41, iz);
            }
        }
        // Mid-ramp floating obstacle pillar.
        for ix in 34..38 {
            for iy in 22..27 {
                for iz in 20..36 {
                    set_bit(&mut obs, ix, iy, iz);
                }
            }
        }
        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let raw_view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        let fast_view = raw_view.with_surface_layer_cols(&sup_cols, &obs_cols);

        for ix in (8..56).step_by(3) {
            let x = -1.6 + (ix as f64 + 0.5) * res;
            for iy in (10..38).step_by(4) {
                let y = -1.2 + (iy as f64 + 0.5) * res;
                for &yaw in &[0.0_f64, 0.35, -0.62, 1.48] {
                    for &ref_z in &[0.45_f64, 0.72, 1.15, 2.25] {
                        for &pitch in &[0.0_f64, 0.28, -0.22] {
                            let q_raw = raw_view.query_4wheel_support_pitched([x, y], yaw, ref_z, pitch);
                            let q_fast = fast_view.query_4wheel_support_pitched([x, y], yaw, ref_z, pitch);
                            assert_eq!(
                                q_raw, q_fast,
                                "support mismatch at ({x:.2},{y:.2},{ref_z:.2}) yaw={yaw} pitch={pitch}"
                            );
                            let o_raw = raw_view.full_body_occupancy_3d([x, y, ref_z], yaw, pitch, 0.08);
                            let o_fast = fast_view.full_body_occupancy_3d([x, y, ref_z], yaw, pitch, 0.08);
                            assert_eq!(
                                o_raw, o_fast,
                                "obb mismatch at ({x:.2},{y:.2},{ref_z:.2}) yaw={yaw} pitch={pitch}"
                            );
                        }
                    }
                }
            }
        }

        // Non-64-aligned plane (53 x 37 = 1961), full 128 Z-layers including bit 127,
        // and exact IEEE-754 half-voxel boundaries (e.g. 0.15 / 0.05 vs 0.15 * 20.0).
        let (nsx, nsy, nsz) = (53usize, 37usize, 128usize);
        let nplane = nsx * nsy;
        let nbytes = (nplane * nsz).div_ceil(8);
        let mut ncfg = make_cfg(nsx as i32, nsy as i32, nsz as i32, res);
        ncfg.aabb_min = [-1.0, -0.9, 0.0];
        ncfg.aabb_max = [
            -1.0 + nsx as f64 * res,
            -0.9 + nsy as f64 * res,
            nsz as f64 * res,
        ];
        let ngrid = ScanGrid::from_parts(&ncfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let ninf = vec![0u8; nbytes];
        let nmeas = vec![0u8; nbytes];
        let mut nsup = vec![0u8; nbytes];
        let mut nobs = vec![0u8; nbytes];
        let nkf = vec![0u8; nbytes];
        let nset = |buf: &mut [u8], ix: usize, iy: usize, iz: usize| {
            let lin = iz * nplane + iy * nsx + ix;
            buf[lin >> 3] |= 1u8 << (lin & 7);
        };
        for ix in 2..50 {
            for iy in 2..35 {
                nset(&mut nsup, ix, iy, 2);
                nset(&mut nsup, ix, iy, 3); // adjacent layers for exact half-voxel tiebreak!
                if (ix + iy) % 3 == 0 {
                    nset(&mut nsup, ix, iy, 127); // top u128 bit
                }
                if ix == 26 && iy >= 10 && iy <= 26 {
                    nset(&mut nobs, ix, iy, 12);
                    nset(&mut nobs, ix, iy, 127);
                }
            }
        }
        let mut nsup_cols = Vec::new();
        let mut nobs_cols = Vec::new();
        build_z_cols_u128(&nsup, nsx, nsy, nsz, &mut nsup_cols);
        build_z_cols_u128(&nobs, nsx, nsy, nsz, &mut nobs_cols);
        assert_eq!(nsup_cols.len(), nplane);
        let nraw = ngrid
            .view(ScanBitmaps { inflated: &ninf, measured: &nmeas })
            .with_surface_layers(&nsup, &nobs, &nkf);
        let nfast = nraw.with_surface_layer_cols(&nsup_cols, &nobs_cols);
        let sh = BodyProfile3d::default().support_height_m;
        // Exact half-voxel targets (0.15 m -> 0.15/0.05 - 0.5 = 2.5) and top bit 127 (6.375 m).
        for &floor_z in &[0.15_f64, 0.175, 6.375] {
            let rz = floor_z + sh;
            for ix in (8..44).step_by(5) {
                let x = -1.0 + (ix as f64 + 0.5) * res;
                for iy in (8..30).step_by(5) {
                    let y = -0.9 + (iy as f64 + 0.5) * res;
                    for &yaw in &[0.0_f64, 0.42] {
                        assert_eq!(
                            nraw.query_4wheel_support_pitched([x, y], yaw, rz, 0.0),
                            nfast.query_4wheel_support_pitched([x, y], yaw, rz, 0.0),
                            "non-aligned half-voxel support mismatch at z={floor_z}"
                        );
                        assert_eq!(
                            nraw.full_body_occupancy_3d([x, y, rz], yaw, 0.12, -0.05),
                            nfast.full_body_occupancy_3d([x, y, rz], yaw, 0.12, -0.05),
                            "non-aligned obb mismatch at z={floor_z}"
                        );
                    }
                }
            }
        }

        // sz > 128 must clear column index and cleanly fall back to raw bitmap queries.
        let mut over_cols = vec![1u128; 16];
        build_z_cols_u128(&nsup, 16, 16, 136, &mut over_cols);
        assert!(over_cols.is_empty(), "sz > 128 must not populate truncated u128 columns");
    }

    // `blocked_reference_span` uses classified obstacle layers when attached (ignoring raw
    // inflated tread voxels) while still blocking real obstacles and raw fallback without layers.
    #[test]
    fn blocked_ref_span_uses_obs_layers() {
        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
        let plane = sx * sy;
        let bytes = (plane * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.0, -0.20];
        cfg.aabb_max = [3.0, 1.0, 1.80];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let mut inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let fz = grid.axes[2].index(0.025) as usize;
        for ix in 0..sx {
            for iy in 6..34 {
                set_bit(&mut sup, sx, sy, ix, iy, fz);
            }
        }
        // Raw inflated block at x=1.0 m representing stair tread smear (absent from obstacle_bits).
        let bx = grid.axes[0].index(1.0) as usize;
        for iy in 14..26 {
            for iz in fz..(fz + 10) {
                set_bit(&mut inf, sx, sy, bx, iy, iz);
            }
        }
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let route = [0.0, 0.0, 0.025 + profile.support_height_m, 1.8, 0.0, 0.025 + profile.support_height_m];
        let raw_view = grid.view(bits);
        assert!(
            raw_view.blocked_reference_span([0.0, 0.0, 0.025 + profile.support_height_m], &route, res).is_some(),
            "raw fallback without surface layers must still flag inflated voxels"
        );
        let layer_view = raw_view.with_surface_layers(&sup, &obs, &kf);
        assert!(
            layer_view.blocked_reference_span([0.0, 0.0, 0.025 + profile.support_height_m], &route, res).is_none(),
            "classified clean tread must not trigger blocked_reference_span"
        );
        set_bit(&mut obs, sx, sy, bx, 20, fz + 8);
        let obs_view = raw_view.with_surface_layers(&sup, &obs, &kf);
        assert!(
            obs_view.blocked_reference_span([0.0, 0.0, 0.025 + profile.support_height_m], &route, res).is_some(),
            "real obstacle in obstacle_bits must trigger blocked_reference_span"
        );
    }

    // Flat approach into a rising stair bridges a short occluded riser shadow when confirmed
    // rising support lies ahead, while drop-off air and obstacles strictly stop braking.
    #[test]
    fn braking_bridges_rising_stair_shadow() {
        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.0, -0.20];
        cfg.aabb_max = [3.0, 1.0, 1.80];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let f0 = grid.axes[2].index(0.025) as usize;
        let s1 = grid.axes[2].index(0.225) as usize;
        let s2 = grid.axes[2].index(0.425) as usize;
        for iy in 8..32 {
            for ix in 0..=26 {
                set_bit(&mut sup, sx, sy, ix, iy, f0);
                // Real LiDAR room air directly above the floor (iz = f0 + 1..) must not veto.
                for iz in (f0 + 1)..(f0 + 12) {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
            }
            // Short occluded riser shadow in x in (0.35, 0.55) before rising treads.
            for ix in 31..=38 {
                set_bit(&mut sup, sx, sy, ix, iy, s1);
                for iz in (s1 + 1)..(s1 + 12) {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
            }
            for ix in 39..60 {
                set_bit(&mut sup, sx, sy, ix, iy, s2);
            }
        }
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let start = [0.0, 0.0, 0.025 + profile.support_height_m];
        let v_ok = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert!(v_ok.rising_tread_ahead(start, 0.0, 0.0, 0.60).is_some());
        assert_eq!(
            v_ok.braking_occupancy_full_body(start, 0.0, 0.0, profile.support_height_m, 0.5, 0.0, 0.0, 0.15, 1.0, 2.0),
            0,
            "short occluded shadow ahead of verified rising stair must stay clear"
        );

        // Confirmed known_free drop-off inside the gap must block both helper and braking.
        for iy in 8..32 {
            for iz in (f0 - 4)..=f0 {
                set_bit(&mut kf, sx, sy, 29, iy, iz);
            }
        }
        let v_drop = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert!(v_drop.rising_tread_ahead(start, 0.0, 0.0, 0.60).is_none());
        assert_eq!(
            v_drop.braking_occupancy_full_body(start, 0.0, 0.0, profile.support_height_m, 0.5, 0.0, 0.0, 0.15, 1.0, 2.0),
            1,
            "drop-off known_free in riser gap must remain blocked"
        );

        // Real obstacle voxel on rising tread must also stop braking.
        kf.fill(0);
        let wx = grid.axes[0].index(0.70) as usize;
        for iy in 14..26 {
            for iz in s1..(s1 + 12) {
                set_bit(&mut obs, sx, sy, wx, iy, iz);
            }
        }
        let v_wall = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            v_wall.braking_occupancy_full_body(start, 0.0, 0.0, profile.support_height_m, 0.5, 0.0, 0.0, 0.15, 1.0, 2.0),
            1,
            "real obstacle on rising stair must still stop braking"
        );
    }
}
