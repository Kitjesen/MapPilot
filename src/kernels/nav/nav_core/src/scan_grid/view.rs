//! Borrowed `ScanGridView` and `FlatOccPlane` fast-query facade over live `ScanBitmaps`.

use super::*;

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
