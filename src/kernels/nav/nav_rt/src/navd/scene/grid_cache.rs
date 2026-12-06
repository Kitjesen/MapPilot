//! Shared `NavScene` trait and cached 3D `ScanGrid` / braking / detour evaluator.

use super::super::*;
use super::{ObstacleScene3D, ScanGridSnapshot};

// ============================================================================
// Shared Grid Query Cache, Scene Trait & Async Live Obstacle Worker
// ============================================================================

pub trait NavScene {
    fn map_generation(&self) -> u64;

    fn with_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R;

    fn with_predicted_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R;

    fn path_segment_blocked(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
    ) -> bool;

    #[allow(clippy::too_many_arguments)]
    fn path_segment_blocked_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> bool;

    fn plan_local_detour(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
    ) -> Option<Vec<[f64; 3]>>;

    fn plan_local_detour_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> Option<Vec<[f64; 3]>>;
}

impl NavScene for ObstacleScene3D {
    fn map_generation(&self) -> u64 {
        Self::generation(self)
    }

    fn with_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        Self::with_grid_view(self, robot_pos, robot_yaw, geofence, allow_boundary_departure, f)
    }

    fn with_predicted_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        Self::with_predicted_grid_view(
            self,
            robot_pos,
            robot_yaw,
            geofence,
            allow_boundary_departure,
            mono_s,
            f,
        )
    }

    fn path_segment_blocked(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
    ) -> bool {
        Self::path_segment_blocked(
            self,
            robot_pos,
            robot_yaw,
            waypoints,
            cursor,
            lookahead_m,
            geofence,
        )
    }

    fn path_segment_blocked_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> bool {
        Self::path_segment_blocked_at(
            self,
            robot_pos,
            robot_yaw,
            waypoints,
            cursor,
            lookahead_m,
            geofence,
            mono_s,
        )
    }

    fn plan_local_detour(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
    ) -> Option<Vec<[f64; 3]>> {
        Self::plan_local_detour(self, robot_pos, robot_yaw, target, geofence)
    }

    fn plan_local_detour_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> Option<Vec<[f64; 3]>> {
        Self::plan_local_detour_at(self, robot_pos, robot_yaw, target, geofence, mono_s)
    }
}

pub(crate) struct LocalMapPackSource<'a> {
    pub(crate) local_map: &'a mut LocalObstacleMap,
    pub(crate) cloud_count: u64,
    pub(crate) ground_z: f64,
    pub(crate) robot_xy: [f64; 2],
    pub(crate) mapped_path: &'a [[f64; 3]],
    pub(crate) support_height_m: f64,
    pub(crate) depth_points: &'a [[f64; 3]],
    pub(crate) depth_rev: u64,
}

#[allow(clippy::too_many_arguments)]
pub(super) fn pack_local_map_with_negatives(
    local_map: &mut LocalObstacleMap,
    cloud_count: u64,
    ground_z: f64,
    robot_xy: [f64; 2],
    mapped_path: &[[f64; 3]],
    support_height_m: f64,
    depth_points: &[[f64; 3]],
    inf: &mut [u8],
    meas: &mut [u8],
) {
    local_map.pack_inflated(inf);
    local_map.pack_measured(meas);
    // Stamp depth supplement before negative-obstacle detection so sub-ground pit/drop-off
    // returns from downward-tilted RGB-D cameras feed `hit_occ` without mutating LiDAR log-odds.
    if !depth_points.is_empty() {
        let _ = local_map.overlay_points(depth_points, inf, meas);
    }
    if cloud_count > 0 {
        let _ = local_map.overlay_negative_obstacles_with_path_internal(
            ground_z,
            robot_xy,
            mapped_path,
            support_height_m,
            inf,
            meas,
        );
    }
}

pub(crate) struct SceneGridCache {
    pub(crate) check_obstacle: bool,
    pub(crate) cylinder_radius_m: f64,
    pub(crate) cylinder_offset_m: f64,
    pub(crate) clearance_below_m: f64,
    pub(crate) clearance_above_m: f64,
    pub(crate) heading_align_rad: f64,
    pub(crate) max_yaw_rate_rad_s: f64,
    pub(crate) inflated_bits: Arc<Vec<u8>>,
    pub(crate) measured_bits: Arc<Vec<u8>>,
    pub(crate) predictions: Vec<LtScanPrediction>,
    pub(crate) last_motion_stamp_s: f64,
    pub(crate) last_prediction_mono_s: f64,
    pub(crate) cached_grid: Option<ScanGrid>,
    pub(crate) dyn_astar: DynAStar,
    pub(crate) last_map_gen: u64,
    pub(crate) last_geofence_rev: u64,
    pub(crate) last_depth_rev: u64,
}

impl SceneGridCache {
    pub(crate) fn new(cfg: &NavdConfig, init_bitmap_bytes: usize) -> Self {
        let res = cfg.obstacle_voxel_size_m.clamp(0.04, 0.20);
        let mut dyn_astar = DynAStar::new();
        dyn_astar.init_pool(search_pool_size(res));
        Self {
            check_obstacle: cfg.check_obstacle,
            cylinder_radius_m: cfg.collision_cylinder_radius_m,
            cylinder_offset_m: cfg.collision_cylinder_offset_m,
            clearance_below_m: cfg.collision_clearance_below_m,
            clearance_above_m: cfg.collision_clearance_above_m,
            heading_align_rad: cfg.heading_align_enter_rad,
            max_yaw_rate_rad_s: cfg.max_yaw_rate_rad_s,
            inflated_bits: Arc::new(vec![0u8; init_bitmap_bytes]),
            measured_bits: Arc::new(vec![0u8; init_bitmap_bytes]),
            predictions: Vec::new(),
            last_motion_stamp_s: -1.0,
            last_prediction_mono_s: -10.0,
            cached_grid: None,
            dyn_astar,
            last_map_gen: u64::MAX,
            last_geofence_rev: u64::MAX,
            last_depth_rev: u64::MAX,
        }
    }

    pub(crate) fn clear_buffers(&mut self, bitmap_bytes: usize) {
        self.predictions.clear();
        self.last_prediction_mono_s = -10.0;
        let inf = Arc::make_mut(&mut self.inflated_bits);
        inf.clear();
        inf.resize(bitmap_bytes, 0);
        let meas = Arc::make_mut(&mut self.measured_bits);
        meas.clear();
        meas.resize(bitmap_bytes, 0);
        self.cached_grid = None;
        self.last_map_gen = u64::MAX;
        self.last_geofence_rev = u64::MAX;
        self.last_depth_rev = u64::MAX;
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn refresh_grid(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        include_predictions: bool,
        mono_s: f64,
    ) {
        let gf_rev = geofence.revision();
        let depth_rev = pack_source.as_ref().map_or(self.last_depth_rev, |s| s.depth_rev);
        let pred_age = if include_predictions && !self.predictions.is_empty() {
            (mono_s - self.last_prediction_mono_s).max(0.0)
        } else {
            0.0
        };
        let pred_horizon = if include_predictions
            && !self.predictions.is_empty()
            && pred_age <= DYNAMIC_PREDICTION_HORIZON_S
        {
            DYNAMIC_PREDICTION_HORIZON_S
        } else {
            0.0
        };
        let active_preds: &[LtScanPrediction] = if pred_horizon > 0.0 {
            &self.predictions
        } else {
            &[]
        };

        if self.cached_grid.is_some()
            && self.last_map_gen == meta.generation
            && self.last_geofence_rev == gf_rev
            && self.last_depth_rev == depth_rev
        {
            if let Some(grid) = self.cached_grid.as_mut() {
                grid.update_dynamic_state(
                    robot_pos,
                    robot_yaw,
                    allow_boundary_departure,
                    pred_age,
                    pred_horizon,
                    active_preds,
                );
            }
            return;
        }

        if let Some(src) = pack_source {
            let inf = Arc::make_mut(&mut self.inflated_bits);
            let meas = Arc::make_mut(&mut self.measured_bits);
            inf.resize(meta.bitmap_bytes, 0);
            meas.resize(meta.bitmap_bytes, 0);
            pack_local_map_with_negatives(
                src.local_map,
                src.cloud_count,
                src.ground_z,
                src.robot_xy,
                src.mapped_path,
                src.support_height_m,
                src.depth_points,
                inf,
                meas,
            );
        }

        let scan_cfg = ScanGridSnapshot::make_grid_cfg(
            self.check_obstacle,
            allow_boundary_departure,
            meta.resolution_m,
            self.cylinder_offset_m,
            self.cylinder_radius_m,
            self.clearance_below_m,
            self.clearance_above_m,
            self.heading_align_rad,
            self.max_yaw_rate_rad_s,
            robot_pos,
            robot_yaw,
            pred_age,
            pred_horizon,
            meta.size_x,
            meta.size_y,
            meta.size_z,
            meta.min_xyz,
            meta.max_xyz,
        );
        let grid = ScanGrid::from_parts(
            &scan_cfg,
            Vec::new(),
            geofence.scan_no_go_boxes(),
            active_preds.to_vec(),
            None,
            None,
        );
        self.cached_grid = Some(grid);
        self.last_map_gen = meta.generation;
        self.last_geofence_rev = gf_rev;
        self.last_depth_rev = depth_rev;
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn with_grid_view<R>(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        include_predictions: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        self.refresh_grid(
            meta,
            pack_source,
            robot_pos,
            robot_yaw,
            geofence,
            allow_boundary_departure,
            include_predictions,
            mono_s,
        );
        let bits = ScanBitmaps {
            inflated: self.inflated_bits.as_slice(),
            measured: self.measured_bits.as_slice(),
        };
        let view = self.cached_grid.as_ref().map(|g| g.view(bits));
        f(view)
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn path_segment_blocked(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
        include_predictions: bool,
        mono_s: f64,
    ) -> bool {
        if !self.check_obstacle || waypoints.is_empty() || cursor >= waypoints.len() {
            return false;
        }
        self.with_grid_view(
            meta,
            pack_source,
            robot_pos,
            robot_yaw,
            geofence,
            false,
            include_predictions,
            mono_s,
            |view| {
                let Some(g) = view else {
                    return false;
                };
                let mut prev = robot_pos;
                let mut accum = 0.0;
                for &wp in &waypoints[cursor..] {
                    let seg = (wp[0] - prev[0]).hypot(wp[1] - prev[1]);
                    if seg > 1e-4 {
                        let yaw = (wp[1] - prev[1]).atan2(wp[0] - prev[0]);
                        let end = if accum + seg > lookahead_m {
                            let frac = ((lookahead_m - accum) / seg).clamp(0.0, 1.0);
                            [
                                prev[0] + frac * (wp[0] - prev[0]),
                                prev[1] + frac * (wp[1] - prev[1]),
                                prev[2] + frac * (wp[2] - prev[2]),
                            ]
                        } else {
                            wp
                        };
                        if g.inflate_occupancy_segment(prev, yaw, end, yaw) != 0
                            || (include_predictions
                                && g.prediction_intersects(prev, yaw, end, yaw))
                        {
                            return true;
                        }
                        accum += seg;
                        if accum >= lookahead_m {
                            break;
                        }
                    }
                    prev = wp;
                }
                false
            },
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn plan_local_detour(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
        include_predictions: bool,
        mono_s: f64,
    ) -> Option<Vec<[f64; 3]>> {
        let dist = (target[0] - robot_pos[0]).hypot(target[1] - robot_pos[1]);
        if !dist.is_finite() || dist < 0.25 {
            return None;
        }
        self.refresh_grid(
            meta,
            pack_source,
            robot_pos,
            robot_yaw,
            geofence,
            true,
            include_predictions,
            mono_s,
        );
        // Coarse 3D guide polyline for MPPI (downsampled to >= 0.25 m below); cap A*
        // expansions deterministically so dead-end teleop carrots never stall a 50 Hz tick.
        const DETOUR_MAX_EXPANSIONS: i32 = 600;
        const DETOUR_TIMEOUT_S: f64 = 0.020;
        let use_predictions = include_predictions
            && !self.predictions.is_empty()
            && (mono_s - self.last_prediction_mono_s).max(0.0) <= DYNAMIC_PREDICTION_HORIZON_S;
        let step_size = if use_predictions {
            (meta.resolution_m * 2.0).max(0.10)
        } else {
            (meta.resolution_m * 3.0).clamp(0.15, 0.20)
        };
        let bits = ScanBitmaps {
            inflated: self.inflated_bits.as_slice(),
            measured: self.measured_bits.as_slice(),
        };
        let grid_ref = self.cached_grid.as_ref()?;
        let view = grid_ref.view(bits);
        let status = if use_predictions {
            self.dyn_astar.search_fn_with_budget(
                step_size,
                robot_pos,
                target,
                DETOUR_MAX_EXPANSIONS,
                DETOUR_TIMEOUT_S,
                |p, yaw| {
                    let occ = view.cylinder_occupancy(p, yaw);
                    if occ != 0 {
                        occ
                    } else if view.prediction_intersects(p, yaw, p, yaw) {
                        1
                    } else {
                        0
                    }
                },
                None,
            )
        } else {
            self.dyn_astar.search_with_grid_budget(
                step_size,
                robot_pos,
                target,
                DETOUR_MAX_EXPANSIONS,
                DETOUR_TIMEOUT_S,
                view,
            )
        };
        if status != LT_SCAN_ASTAR_SUCCESS {
            return None;
        }
        let raw = self.dyn_astar.path();
        if raw.len() < 2 {
            return None;
        }
        let mut out = Vec::with_capacity(raw.len().min(64));
        out.push(robot_pos);
        let mut last = robot_pos;
        for &pt in raw.iter().skip(1) {
            if (pt[0] - last[0]).hypot(pt[1] - last[1]) >= 0.25 {
                out.push(pt);
                last = pt;
            }
        }
        if out
            .last()
            .is_none_or(|p| (p[0] - target[0]).hypot(p[1] - target[1]) > 0.08)
        {
            out.push(target);
        }
        Some(out)
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn plan_scan_spline(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        planner: &mut ScanLocalPlanner,
        pos: [f64; 3],
        yaw: f64,
        measured_body_vel: LtNavTwist,
        reference_path: &[[f64; 3]],
        goal_xyz: [f64; 3],
        goal_yaw: Option<f64>,
        align_terminal_yaw: bool,
        acceptance_radius_m: f64,
        height_tolerance_m: f64,
        max_vel: f64,
        max_acc: f64,
        now_s: f64,
        geofence: &GeofenceStore,
    ) -> ScanPlanOutcome {
        self.refresh_grid(meta, pack_source, pos, yaw, geofence, true, false, now_s);
        let bits = ScanBitmaps {
            inflated: self.inflated_bits.as_slice(),
            measured: self.measured_bits.as_slice(),
        };
        let Some(grid_ref) = self.cached_grid.as_ref() else {
            return ScanPlanOutcome::Blocked("grid_unavailable");
        };
        let view = grid_ref.view(bits);
        planner.plan_segment(
            pos,
            yaw,
            measured_body_vel,
            reference_path,
            goal_xyz,
            goal_yaw,
            align_terminal_yaw,
            acceptance_radius_m,
            height_tolerance_m,
            max_vel,
            max_acc,
            now_s,
            &view,
            &mut self.dyn_astar,
        )
    }

    pub(crate) fn snapshot_scan_grid(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        pos: [f64; 3],
        yaw: f64,
        geofence: &GeofenceStore,
        now_s: f64,
    ) -> ScanGridSnapshot {
        self.refresh_grid(meta, pack_source, pos, yaw, geofence, true, false, now_s);
        ScanGridSnapshot {
            check_obstacle: self.check_obstacle,
            resolution_m: meta.resolution_m,
            size_x: meta.size_x,
            size_y: meta.size_y,
            size_z: meta.size_z,
            min_xyz: meta.min_xyz,
            max_xyz: meta.max_xyz,
            cylinder_offset_m: self.cylinder_offset_m,
            cylinder_radius_m: self.cylinder_radius_m,
            clearance_below_m: self.clearance_below_m,
            clearance_above_m: self.clearance_above_m,
            heading_align_rad: self.heading_align_rad,
            max_yaw_rate_rad_s: self.max_yaw_rate_rad_s,
            robot_pos: pos,
            robot_yaw: yaw,
            no_go_boxes: geofence.scan_no_go_boxes(),
            inflated_bits: Arc::clone(&self.inflated_bits),
            measured_bits: Arc::clone(&self.measured_bits),
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn check_scan_spline_collision(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        planner: &mut ScanLocalPlanner,
        pos: [f64; 3],
        yaw: f64,
        now_s: f64,
        geofence: &GeofenceStore,
    ) -> Option<f64> {
        if !self.check_obstacle || !planner.has_trajectory() {
            return None;
        }
        self.refresh_grid(meta, pack_source, pos, yaw, geofence, true, false, now_s);
        let bits = ScanBitmaps {
            inflated: self.inflated_bits.as_slice(),
            measured: self.measured_bits.as_slice(),
        };
        let grid_ref = self.cached_grid.as_ref()?;
        planner.check_active_collision(&grid_ref.view(bits), pos, yaw, now_s)
    }

    pub(crate) fn evaluate_safety(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        input: &LtNavFinalEvalInput,
        geofence: &GeofenceStore,
        enforce_autonomy_braking: bool,
        mono_s: f64,
    ) -> LtNavCmdSafetyDecision {
        // Dynamic obstacle predictions belong to final braking/safety evaluation (scan/README.md).
        self.refresh_grid(
            meta,
            pack_source,
            input.pose_pos,
            input.pose_yaw,
            geofence,
            input.recovery_escaping != 0,
            true,
            mono_s,
        );
        let bits = ScanBitmaps {
            inflated: self.inflated_bits.as_slice(),
            measured: self.measured_bits.as_slice(),
        };
        let view = self.cached_grid.as_ref().map(|g| g.view(bits));
        let mut decision = evaluate_final_safety_with_grid(input, view.as_ref());

        // In autonomy mode, also apply 3D SCAN braking against live obstacles / geofences,
        // including measured-velocity braking momentum when moving toward an obstacle.
        if enforce_autonomy_braking
            && decision.stopped == 0
            && input.has_pose != 0
            && (self.check_obstacle || geofence.has_enabled_zones())
        {
            if let Some(g) = view.as_ref() {
                let tick_dt = if input.params.tick_hz > 0.0 {
                    1.0 / input.params.tick_hz
                } else {
                    0.05
                };
                let reaction = if !self.predictions.is_empty() {
                    input.params.teleop_cmd_max_age_s.max(tick_dt)
                } else {
                    (2.0 * tick_dt).max(0.20)
                };
                let decel = input
                    .params
                    .smoother_x_decel
                    .min(input.params.smoother_y_decel)
                    .max(0.5);
                let yaw_decel = input.yaw_decel.max(1.0);
                let measured_blocked = input.measured_velocity_valid != 0
                    && (linear_speed(input.measured) > 1e-3 || input.measured.wz.abs() > 1e-3)
                    && g.braking_occupancy(
                        input.pose_pos,
                        input.pose_yaw,
                        input.measured.vx,
                        input.measured.vy,
                        input.measured.wz,
                        reaction,
                        decel,
                        yaw_decel,
                    ) != 0;
                if measured_blocked {
                    apply_braking_scale(&mut decision, true, 0.0);
                } else if linear_speed(decision.cmd) > 1e-6 || decision.cmd.wz.abs() > 1e-6 {
                    let scale = g.braking_scale(
                        input.pose_pos,
                        input.pose_yaw,
                        decision.cmd.vx,
                        decision.cmd.vy,
                        decision.cmd.wz,
                        reaction,
                        decel,
                        yaw_decel,
                    );
                    if scale < 1.0 {
                        let cmd_linear = linear_speed(decision.cmd);
                        if cmd_linear <= 1e-6 {
                            apply_braking_scale(&mut decision, false, scale);
                        } else {
                            let min_lin = input.base_safety.min_motion_speed_mps.max(0.03);
                            let scaled_linear = cmd_linear * scale;
                            if scale <= 0.0 || scaled_linear < min_lin {
                                if decision.cmd.wz.abs() > 0.05 {
                                    let turn_scale = g.braking_scale(
                                        input.pose_pos,
                                        input.pose_yaw,
                                        0.0,
                                        0.0,
                                        decision.cmd.wz,
                                        reaction,
                                        decel,
                                        yaw_decel,
                                    );
                                    if turn_scale > 0.0 {
                                        decision.cmd.vx = 0.0;
                                        decision.cmd.vy = 0.0;
                                        decision.cmd.wz *= turn_scale;
                                        decision.stopped = 0;
                                        decision.slowed = 1;
                                        decision.limited = 1;
                                        decision.reason_code = LT_SAFETY_REASON_CMD_LIMITED;
                                    } else {
                                        apply_braking_scale(&mut decision, false, 0.0);
                                    }
                                } else {
                                    apply_braking_scale(&mut decision, false, 0.0);
                                }
                            } else {
                                apply_braking_scale(&mut decision, false, scale);
                            }
                        }
                    }
                }
            }
        }
        decision
    }
}
