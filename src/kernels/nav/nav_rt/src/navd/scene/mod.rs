//! 3D local obstacle scene, scan grid cache, and async global/scene workers.

mod async_worker;
mod grid_cache;
mod plan_worker;

use super::*;
use crate::depth_supplement::DepthSupplementFilter;

pub use self::async_worker::AsyncObstacleScene;
pub use self::grid_cache::NavScene;
pub(crate) use self::grid_cache::{LocalMapPackSource, SceneGridCache};
pub use self::plan_worker::{GlobalPlanWorker, PlanWorkerJob, PlanWorkerReply};

// ============================================================================
// 3D Local Obstacle Scene & SCAN Safety Gate
// ============================================================================

#[derive(Clone)]
pub struct ScanGridSnapshot {
    pub check_obstacle: bool,
    pub resolution_m: f64,
    pub size_x: usize,
    pub size_y: usize,
    pub size_z: usize,
    pub min_xyz: [f64; 3],
    pub max_xyz: [f64; 3],
    pub cylinder_offset_m: f64,
    pub cylinder_radius_m: f64,
    pub clearance_below_m: f64,
    pub clearance_above_m: f64,
    pub heading_align_rad: f64,
    pub max_yaw_rate_rad_s: f64,
    pub robot_pos: [f64; 3],
    pub robot_yaw: f64,
    pub no_go_boxes: Vec<LtScanNoGoBox>,
    pub inflated_bits: Arc<Vec<u8>>,
    pub measured_bits: Arc<Vec<u8>>,
}

impl ScanGridSnapshot {
    #[allow(clippy::too_many_arguments)]
    pub(super) fn make_grid_cfg(
        check_obstacle: bool,
        allow_boundary_departure: bool,
        resolution_m: f64,
        cylinder_offset_m: f64,
        cylinder_radius_m: f64,
        clearance_below_m: f64,
        clearance_above_m: f64,
        heading_align_rad: f64,
        max_yaw_rate_rad_s: f64,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        pred_age: f64,
        pred_horizon: f64,
        size_x: usize,
        size_y: usize,
        size_z: usize,
        min_xyz: [f64; 3],
        max_xyz: [f64; 3],
    ) -> LtScanGridConfig {
        LtScanGridConfig {
            valid: 1,
            check_obstacle: u8::from(check_obstacle),
            collision_valid: 1,
            allow_boundary_departure: u8::from(allow_boundary_departure),
            configured_resolution: resolution_m,
            cylinder_offset: cylinder_offset_m,
            cylinder_radius: cylinder_radius_m,
            clearance_below: clearance_below_m,
            clearance_above: clearance_above_m,
            heading_align_threshold_rad: heading_align_rad,
            max_departure_yaw_rate_rad_s: max_yaw_rate_rad_s,
            heading_sweep_padding: 0.0,
            robot_yaw,
            robot_pos,
            prediction_age_s: pred_age,
            prediction_horizon_s: pred_horizon,
            size_x: size_x as i32,
            size_y: size_y as i32,
            size_z: size_z as i32,
            resolution: resolution_m,
            aabb_min: min_xyz,
            aabb_max: max_xyz,
            grid_from_planning_translation: [0.0; 3],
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

    pub fn build_grid(&self) -> ScanGrid {
        let scan_cfg = Self::make_grid_cfg(
            self.check_obstacle,
            true,
            self.resolution_m,
            self.cylinder_offset_m,
            self.cylinder_radius_m,
            self.clearance_below_m,
            self.clearance_above_m,
            self.heading_align_rad,
            self.max_yaw_rate_rad_s,
            self.robot_pos,
            self.robot_yaw,
            0.0,
            0.0,
            self.size_x,
            self.size_y,
            self.size_z,
            self.min_xyz,
            self.max_xyz,
        );
        ScanGrid::from_parts(
            &scan_cfg,
            Vec::new(),
            self.no_go_boxes.clone(),
            Vec::new(),
            None,
            None,
        )
    }

    pub fn bitmaps(&self) -> ScanBitmaps<'_> {
        ScanBitmaps {
            inflated: self.inflated_bits.as_slice(),
            measured: self.measured_bits.as_slice(),
        }
    }
}

pub struct ObstacleScene3D {
    local_map: LocalObstacleMap,
    motion_layer: MotionLayer,
    depth_filter: DepthSupplementFilter,
    depth_rev: u64,
    dynamic_cluster_count: usize,
    pub(super) grid: SceneGridCache,
    initialized: bool,
    pub last_cloud_at_s: f64,
    pub last_cloud_mono_s: Option<f64>,
    pub cloud_count: u64,
    scratch_xyzh: Vec<f32>,
    scratch_static_xyzh: Vec<f32>,
    sensor_offset_x_m: f64,
    sensor_offset_y_m: f64,
    sensor_offset_z_m: f64,
    last_sensor_origin: [f64; 3],
    support_height_m: f64,
    max_ray_range_m: f64,
    prev_dynamic_boxes: Vec<Box3>,
    prev_dynamic_until_s: f64,
    last_ground_z: f64,
    last_robot_xy: [f64; 2],
    mapped_support_path: Vec<[f64; 3]>,
}

type Box3 = ([f64; 3], [f64; 3]);

// Build AABBs for confirmed dynamic clusters/predicted volumes so moving actors are kept
// in MotionLayer predictions instead of leaving static ghost voxels in LocalObstacleMap.
fn collect_dynamic_boxes(motion_layer: &MotionLayer, ground_z: f64) -> (Vec<Box3>, Vec<Box3>) {
    let mut filter_boxes = Vec::new();
    let mut clear_boxes = Vec::new();
    let floor_z = ground_z + 0.10;
    const PAD_M: f64 = 0.18;

    for c in motion_layer.dynamic_clusters() {
        let r = c.radius_xy.max(0.15) + PAD_M;
        let z_lo = (c.min_z - PAD_M).max(floor_z);
        let z_hi = c.max_z + PAD_M;
        if !(c.x.is_finite()
            && c.y.is_finite()
            && r.is_finite()
            && z_lo.is_finite()
            && z_hi.is_finite())
            || z_lo > z_hi
        {
            continue;
        }
        let b = ([c.x - r, c.y - r, z_lo], [c.x + r, c.y + r, z_hi]);
        filter_boxes.push(b);
        clear_boxes.push(b);

        if c.vx.is_finite() && c.vy.is_finite() {
            let speed = c.vx.hypot(c.vy);
            if speed > 0.10 {
                let dt_back = c.age_s.clamp(0.15, 0.60);
                let step = (speed * dt_back).min(0.80);
                let prev_x = c.x - c.vx * (step / speed);
                let prev_y = c.y - c.vy * (step / speed);
                clear_boxes.push((
                    [c.x.min(prev_x) - r, c.y.min(prev_y) - r, z_lo],
                    [c.x.max(prev_x) + r, c.y.max(prev_y) + r, z_hi],
                ));
            }
        }
    }

    for v in motion_layer.predicted_volumes() {
        let r = v.radius.max(0.15) + PAD_M;
        let z_lo = (v.min_z - PAD_M).max(floor_z);
        let z_hi = v.max_z + PAD_M;
        if !v.start.iter().all(|x| x.is_finite())
            || !r.is_finite()
            || !z_lo.is_finite()
            || !z_hi.is_finite()
            || z_lo > z_hi
        {
            continue;
        }
        let b = (
            [v.start[0] - r, v.start[1] - r, z_lo],
            [v.start[0] + r, v.start[1] + r, z_hi],
        );
        filter_boxes.push(b);
        clear_boxes.push(b);
    }

    (filter_boxes, clear_boxes)
}

fn filter_static_points(xyzh: &[f32], boxes: &[Box3], ground_z: f64, out: &mut Vec<f32>) {
    let floor_z = ground_z + 0.10;
    out.clear();
    out.reserve(xyzh.len());
    for pt in xyzh.chunks_exact(4) {
        let (x, y, z) = (pt[0] as f64, pt[1] as f64, pt[2] as f64);
        let inside = z >= floor_z
            && boxes.iter().any(|(mn, mx)| {
                x >= mn[0] && x <= mx[0] && y >= mn[1] && y <= mx[1] && z >= mn[2] && z <= mx[2]
            });
        if !inside {
            out.extend_from_slice(pt);
        }
    }
}

impl ObstacleScene3D {
    pub fn new(cfg: &NavdConfig) -> Self {
        let res = cfg.obstacle_voxel_size_m.clamp(0.04, 0.20);
        let span_xy = ((11.0 / res).round() as usize).clamp(64, 220);
        let span_z = ((3.0 / res).round() as usize).clamp(32, 60);
        let max_ray_range_m = cfg.live_obstacle_ray_clear_max_range_m.clamp(1.0, 10.0);
        let inflation_radius_m = if cfg.live_obstacle_inflation_radius_m > 0.0 {
            cfg.live_obstacle_inflation_radius_m
                .max(cfg.collision_cylinder_radius_m)
        } else {
            cfg.collision_cylinder_radius_m
        }
        .clamp(0.05, 1.5);
        let lm_cfg = LocalMapConfig {
            resolution_m: res,
            size_x: span_xy,
            size_y: span_xy,
            size_z: span_z,
            max_ray_range_m,
            min_range_m: 0.20,
            inflation_radius_m,
            inflate_z_min_m: -cfg.collision_clearance_above_m.max(0.25),
            inflate_z_max_m: cfg.collision_clearance_below_m.max(0.05),
            roll_slide_m: (res * 2.0).max(0.15),
        };
        let local_map = LocalObstacleMap::new(lm_cfg)
            .unwrap_or_else(|| LocalObstacleMap::new(LocalMapConfig::default()).unwrap());
        let mut motion_cfg = LtMotionLayerConfig::default();
        // Use >= 0.08 m voxels so 5x5x5 BFS (+/-16 cm reach) avoids fragmenting distant sparse
        // pedestrian torsos/legs, and triple ray-clearing budget for dense 20k-pt Mid-360 scans.
        motion_cfg.voxel_size_m = res.clamp(0.08, 0.15);
        motion_cfg.ray_clear_max_range_m = cfg.live_obstacle_ray_clear_max_range_m.clamp(1.0, 6.0);
        motion_cfg.max_clearing_rays = 1536;
        let motion_layer = MotionLayer::new(motion_cfg);
        let depth_filter = DepthSupplementFilter::new(cfg.depth_supplement.clone(), res);
        let grid = SceneGridCache::new(cfg, local_map.meta().bitmap_bytes);
        Self {
            local_map,
            motion_layer,
            depth_filter,
            depth_rev: 0,
            dynamic_cluster_count: 0,
            grid,
            initialized: false,
            last_cloud_at_s: 0.0,
            last_cloud_mono_s: None,
            cloud_count: 0,
            scratch_xyzh: Vec::new(),
            scratch_static_xyzh: Vec::new(),
            sensor_offset_x_m: cfg.sensor_offset_x_m,
            sensor_offset_y_m: cfg.sensor_offset_y_m,
            sensor_offset_z_m: cfg.sensor_offset_z_m,
            last_sensor_origin: [0.0, 0.0, cfg.sensor_offset_z_m],
            support_height_m: cfg
                .octo_options
                .support_height_m
                .max(cfg.collision_clearance_below_m + 0.18),
            max_ray_range_m,
            prev_dynamic_boxes: Vec::new(),
            prev_dynamic_until_s: -10.0,
            last_ground_z: 0.0,
            last_robot_xy: [0.0, 0.0],
            mapped_support_path: Vec::new(),
        }
    }

    pub fn set_mapped_support_path(&mut self, path: &[[f64; 3]]) {
        if self.mapped_support_path.as_slice() != path {
            self.mapped_support_path.clear();
            self.mapped_support_path.extend_from_slice(path);
            self.grid.last_map_gen = u64::MAX;
        }
    }

    pub fn ensure_initialized(&mut self, robot_pos: [f64; 3]) {
        if !self.initialized {
            self.local_map.update(robot_pos, &[]);
            self.initialized = true;
            self.grid.last_map_gen = u64::MAX;
        }
    }

    pub fn clear(&mut self) {
        self.local_map.clear();
        self.motion_layer.clear();
        self.depth_filter.clear();
        self.depth_rev = self.depth_rev.wrapping_add(1);
        self.dynamic_cluster_count = 0;
        self.grid.last_motion_stamp_s = -1.0;
        self.grid.clear_buffers(self.local_map.meta().bitmap_bytes);
        self.last_cloud_at_s = 0.0;
        self.last_cloud_mono_s = None;
        self.cloud_count = 0;
        self.initialized = false;
        self.prev_dynamic_boxes.clear();
        self.prev_dynamic_until_s = -10.0;
        self.last_ground_z = 0.0;
        self.last_robot_xy = [0.0, 0.0];
        self.mapped_support_path.clear();
    }

    pub fn ingest_cloud(
        &mut self,
        sensor_origin: [f64; 3],
        cloud: &msg::PointCloud2,
        now_s: f64,
        mono_s: f64,
    ) {
        self.ingest_cloud_transformed(sensor_origin, cloud, None, None, now_s, mono_s);
    }

    pub fn ingest_cloud_transformed(
        &mut self,
        sensor_origin: [f64; 3],
        cloud: &msg::PointCloud2,
        map_body: Option<&RigidTransform>,
        map_odom: Option<&RigidTransform>,
        now_s: f64,
        mono_s: f64,
    ) {
        let Some((ox, oy, oz)) = cloud_xyz_offsets(cloud) else {
            return;
        };
        let step = cloud.point_step as usize;
        if step < 12 || cloud.data.is_empty() {
            return;
        }
        let (tf, add_sensor_offset): (Option<&RigidTransform>, bool) =
            match cloud.header.frame_id.as_str() {
                "map" | "" => (None, false),
                "odom" => match map_odom {
                    Some(t) => (Some(t), false),
                    None => return,
                },
                "body" | "base_link" | "base" => match map_body {
                    Some(t) => (Some(t), false),
                    None => return,
                },
                "lidar_link" => match map_body {
                    Some(t) => (Some(t), true),
                    None => return,
                },
                _ => return,
            };
        let n_pts = cloud.data.len() / step;
        // Derive floor elevation from base Z minus support height when body pose is known;
        // fallback preserves unit tests passing sensor_origin directly above z = 0.
        let ground_z = map_body
            .map(|t| t.tz - self.support_height_m)
            .unwrap_or(sensor_origin[2] - self.sensor_offset_z_m) as f32;
        let body_from_map = map_body.map(RigidTransform::inverse);
        self.scratch_xyzh.clear();
        self.scratch_xyzh.reserve(n_pts * 4);
        for i in 0..n_pts {
            let base = i * step;
            let x = read_f32_le(&cloud.data, base + ox);
            let y = read_f32_le(&cloud.data, base + oy);
            let z = read_f32_le(&cloud.data, base + oz);
            if x.is_finite() && y.is_finite() && z.is_finite() {
                let (wx, wy, wz) = if let Some(t) = tf {
                    let pt = if add_sensor_offset {
                        [
                            x as f64 + self.sensor_offset_x_m,
                            y as f64 + self.sensor_offset_y_m,
                            z as f64 + self.sensor_offset_z_m,
                        ]
                    } else {
                        [x as f64, y as f64, z as f64]
                    };
                    let mp = t.transform_point(pt);
                    (mp[0] as f32, mp[1] as f32, mp[2] as f32)
                } else {
                    (x, y, z)
                };
                if let (Some(t), Some(inv)) = (map_body, body_from_map.as_ref()) {
                    let dx = (wx as f64) - t.tx;
                    let dy = (wy as f64) - t.ty;
                    if dx.abs() <= 0.40 && dy.abs() <= 0.40 {
                        let bp = inv.transform_point([wx as f64, wy as f64, wz as f64]);
                        // Nose-mounted LiDAR rays can graze swinging legs/wheels under the chassis core
                        // beyond min_range_m; keep bounds strictly inside external wall contact (>= 0.42 m).
                        if bp[0].abs() <= 0.28
                            && bp[1].abs() <= 0.20
                            && bp[2] >= -0.40
                            && bp[2] <= 0.12
                        {
                            continue;
                        }
                    }
                }
                self.scratch_xyzh.push(wx);
                self.scratch_xyzh.push(wy);
                self.scratch_xyzh.push(wz);
                self.scratch_xyzh.push((wz - ground_z).max(0.0));
            }
        }
        // Feed the full unfiltered 3D scan into MotionLayer first so confirmed moving
        // obstacles are separated into dynamic predictions before updating the static map
        // (matching the upstream SCAN separation contract in UPSTREAM.md).
        let hdr_stamp = (cloud.header.stamp.sec as f64) + (cloud.header.stamp.nanosec as f64) * 1e-9;
        let mut motion_stamp = if hdr_stamp.is_finite() && hdr_stamp > 0.0 {
            hdr_stamp
        } else {
            mono_s
        };
        if self.grid.last_motion_stamp_s >= 0.0 && motion_stamp <= self.grid.last_motion_stamp_s {
            motion_stamp = self.grid.last_motion_stamp_s + 1e-3;
        }
        self.grid.last_motion_stamp_s = motion_stamp;
        self.last_sensor_origin = sensor_origin;
        let origin = LtSensorOrigin {
            x: sensor_origin[0],
            y: sensor_origin[1],
            z: sensor_origin[2],
            valid: 1,
        };
        self.motion_layer
            .update_from_scan(origin, &self.scratch_xyzh, motion_stamp, None);
        let vol_count = self.motion_layer.prepare_predicted_volumes(motion_stamp);
        self.dynamic_cluster_count = self.motion_layer.dynamic_clusters().len();
        self.grid.predictions.clear();
        if vol_count > 0 {
            self.grid.predictions.reserve(vol_count);
            for v in self.motion_layer.predicted_volumes() {
                self.grid.predictions.push(LtScanPrediction {
                    start_x: v.start[0],
                    start_y: v.start[1],
                    end_x: v.end[0],
                    end_y: v.end[1],
                    radius: v.radius + self.grid.cylinder_radius_m,
                    min_z: v.min_z - self.grid.clearance_above_m,
                    max_z: v.max_z + self.grid.clearance_below_m,
                });
            }
        }
        self.grid.last_prediction_mono_s = mono_s;

        // Clear vacated and current dynamic footprints before updating static occupancy;
        // retain prior dynamic boxes briefly so stopping/exiting actors do not freeze
        // into static ghost trails (any live stationary points immediately re-occupy).
        self.last_ground_z = ground_z as f64;
        self.last_robot_xy = map_body
            .map(|t| [t.tx, t.ty])
            .unwrap_or([sensor_origin[0], sensor_origin[1]]);
        let (filter_boxes, clear_boxes) = collect_dynamic_boxes(&self.motion_layer, ground_z as f64);
        if mono_s <= self.prev_dynamic_until_s {
            for &(bmin, bmax) in &self.prev_dynamic_boxes {
                let _ = self.local_map.clear_occupied_box(bmin, bmax);
            }
        } else if !self.prev_dynamic_boxes.is_empty() {
            self.prev_dynamic_boxes.clear();
        }
        if clear_boxes.is_empty() {
            self.local_map.update(sensor_origin, &self.scratch_xyzh);
        } else {
            for &(bmin, bmax) in &clear_boxes {
                let _ = self.local_map.clear_occupied_box(bmin, bmax);
            }
            self.prev_dynamic_boxes = clear_boxes;
            self.prev_dynamic_until_s = mono_s + 0.60;
            filter_static_points(
                &self.scratch_xyzh,
                &filter_boxes,
                ground_z as f64,
                &mut self.scratch_static_xyzh,
            );
            self.local_map.update(sensor_origin, &self.scratch_static_xyzh);
        }
        if self.cloud_count.is_multiple_of(2) {
            let _ = self.local_map.prune_ray_adjacent_ghosts(
                10,
                ground_z as f64 + 0.14,
                self.max_ray_range_m,
                sensor_origin,
            );
        }
        let _ = self.prune_depth(mono_s);

        self.initialized = true;
        self.last_cloud_at_s = now_s;
        self.last_cloud_mono_s = Some(mono_s);
        self.cloud_count += 1;
    }

    pub fn ingest_depth_frame(
        &mut self,
        frame: &DepthFrame,
        intr: &DepthIntrinsics,
        map_body: &RigidTransform,
        mono_s: f64,
    ) -> bool {
        self.ensure_initialized([map_body.tx, map_body.ty, map_body.tz]);
        if self.cloud_count == 0 {
            self.last_ground_z = map_body.tz - self.support_height_m;
            self.last_robot_xy = [map_body.tx, map_body.ty];
        }
        let changed = self.depth_filter.ingest_frame(
            frame,
            intr,
            map_body,
            self.support_height_m,
            mono_s,
        );
        if changed {
            self.depth_rev = self.depth_rev.wrapping_add(1);
        }
        changed
    }

    pub fn prune_depth(&mut self, mono_s: f64) -> bool {
        let changed = self.depth_filter.prune(mono_s);
        if changed {
            self.depth_rev = self.depth_rev.wrapping_add(1);
        }
        changed
    }

    pub fn depth_stats(&self) -> DepthStats {
        self.depth_filter.stats().clone()
    }

    pub fn extract_observed_clear_columns(
        &self,
        sensor_origin: [f64; 3],
        ground_z: f64,
    ) -> Vec<ObservedClearColumn> {
        let body_height = (self.support_height_m + self.grid.clearance_above_m).max(0.55);
        self.local_map
            .extract_observed_clear_columns(
                0.20,
                sensor_origin,
                self.max_ray_range_m.min(5.0),
                ground_z,
                body_height,
            )
            .into_iter()
            .map(|c| ObservedClearColumn {
                x: c[0],
                y: c[1],
                floor_z: c[2],
                clear_min_z: c[3],
                clear_max_z: c[4],
            })
            .collect()
    }

    pub fn live_obstacle_columns(&self) -> Vec<[f64; 4]> {
        if !self.initialized {
            return Vec::new();
        }
        let body_height = (self.support_height_m + self.grid.clearance_above_m).max(0.55);
        let mut cols = if self.cloud_count > 0 {
            self.local_map.extract_live_obstacle_columns(
                0.20,
                self.last_sensor_origin,
                self.max_ray_range_m.min(5.0),
                self.last_ground_z,
                body_height,
            )
        } else {
            Vec::new()
        };
        let depth_cols = self
            .depth_filter
            .live_obstacle_columns(self.last_ground_z, body_height, 0.20);
        if !depth_cols.is_empty() {
            cols.extend(depth_cols);
        }
        cols
    }

    pub fn dynamic_cluster_count(&self) -> usize {
        self.dynamic_cluster_count
    }

    pub fn predicted_volume_count(&self) -> usize {
        self.grid.predictions.len()
    }

    #[allow(clippy::too_many_arguments)]
    pub fn plan_scan_spline(
        &mut self,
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
        self.ensure_initialized(pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
            mapped_path: &self.mapped_support_path,
            support_height_m: self.support_height_m,
            depth_points: self.depth_filter.confirmed_points(),
            depth_rev: self.depth_rev,
        };
        self.grid.plan_scan_spline(
            meta,
            Some(pack),
            planner,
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
            geofence,
        )
    }

    pub fn snapshot_scan_grid(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        geofence: &GeofenceStore,
        now_s: f64,
    ) -> ScanGridSnapshot {
        self.ensure_initialized(pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
            mapped_path: &self.mapped_support_path,
            support_height_m: self.support_height_m,
            depth_points: self.depth_filter.confirmed_points(),
            depth_rev: self.depth_rev,
        };
        self.grid
            .snapshot_scan_grid(meta, Some(pack), pos, yaw, geofence, now_s)
    }

    pub fn check_scan_spline_collision(
        &mut self,
        planner: &mut ScanLocalPlanner,
        pos: [f64; 3],
        yaw: f64,
        now_s: f64,
        geofence: &GeofenceStore,
    ) -> Option<f64> {
        self.ensure_initialized(pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
            mapped_path: &self.mapped_support_path,
            support_height_m: self.support_height_m,
            depth_points: self.depth_filter.confirmed_points(),
            depth_rev: self.depth_rev,
        };
        self.grid
            .check_scan_spline_collision(meta, Some(pack), planner, pos, yaw, now_s, geofence)
    }

    pub fn occupied_cells(&self) -> usize {
        self.local_map.meta().occupied_cells
    }

    /// Sample up to `max_points` occupied 3D voxel centers nearest `sensor_origin` for status/video debug.
    pub fn sample_debug_obstacle_points(
        &self,
        sensor_origin: [f64; 3],
        max_points: usize,
    ) -> Vec<[f32; 4]> {
        if max_points == 0 {
            return Vec::new();
        }
        let ground_z = (sensor_origin[2] - self.sensor_offset_z_m) as f32;
        let ox = sensor_origin[0] as f32;
        let oy = sensor_origin[1] as f32;
        let mut pts: Vec<([f32; 4], f32)> = Vec::with_capacity(
            self.local_map.hit_bounds_count() + self.depth_filter.confirmed_points().len(),
        );
        self.local_map.for_each_hit_bounds(|b| {
            let cx = 0.5 * (b[0] + b[3]);
            let cy = 0.5 * (b[1] + b[4]);
            let cz = 0.5 * (b[2] + b[5]);
            if cx.is_finite() && cy.is_finite() && cz.is_finite() {
                let dx = cx - ox;
                let dy = cy - oy;
                pts.push(([cx, cy, cz, (cz - ground_z).max(0.0)], dx * dx + dy * dy));
            }
        });
        for p in self.depth_filter.confirmed_points() {
            let cx = p[0] as f32;
            let cy = p[1] as f32;
            let cz = p[2] as f32;
            if cx.is_finite() && cy.is_finite() && cz.is_finite() {
                let dx = cx - ox;
                let dy = cy - oy;
                pts.push(([cx, cy, cz, (cz - ground_z).max(0.0)], dx * dx + dy * dy));
            }
        }
        if pts.len() > max_points {
            pts.select_nth_unstable_by(max_points, |a, b| a.1.total_cmp(&b.1));
            pts.truncate(max_points);
        }
        pts.into_iter().map(|(p, _)| p).collect()
    }

    pub fn generation(&self) -> u64 {
        self.local_map.meta().generation
    }

    pub fn voxel_resolution(&self) -> f64 {
        self.local_map.meta().resolution_m
    }

    pub fn with_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        self.ensure_initialized(robot_pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
            mapped_path: &self.mapped_support_path,
            support_height_m: self.support_height_m,
            depth_points: self.depth_filter.confirmed_points(),
            depth_rev: self.depth_rev,
        };
        self.grid.with_grid_view(
            meta,
            Some(pack),
            robot_pos,
            robot_yaw,
            geofence,
            allow_boundary_departure,
            false,
            0.0,
            f,
        )
    }

    pub fn with_predicted_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        self.ensure_initialized(robot_pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
            mapped_path: &self.mapped_support_path,
            support_height_m: self.support_height_m,
            depth_points: self.depth_filter.confirmed_points(),
            depth_rev: self.depth_rev,
        };
        self.grid.with_grid_view(
            meta,
            Some(pack),
            robot_pos,
            robot_yaw,
            geofence,
            allow_boundary_departure,
            true,
            mono_s,
            f,
        )
    }

    /// Return whether the upcoming polyline span (within `lookahead_m`) collides in live 3D voxels.
    pub fn path_segment_blocked(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
    ) -> bool {
        self.ensure_initialized(robot_pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
            mapped_path: &self.mapped_support_path,
            support_height_m: self.support_height_m,
            depth_points: self.depth_filter.confirmed_points(),
            depth_rev: self.depth_rev,
        };
        self.grid.path_segment_blocked(
            meta,
            Some(pack),
            robot_pos,
            robot_yaw,
            waypoints,
            cursor,
            lookahead_m,
            geofence,
            false,
            0.0,
        )
    }

    pub fn path_segment_blocked_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> bool {
        self.ensure_initialized(robot_pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
            mapped_path: &self.mapped_support_path,
            support_height_m: self.support_height_m,
            depth_points: self.depth_filter.confirmed_points(),
            depth_rev: self.depth_rev,
        };
        self.grid.path_segment_blocked(
            meta,
            Some(pack),
            robot_pos,
            robot_yaw,
            waypoints,
            cursor,
            lookahead_m,
            geofence,
            true,
            mono_s,
        )
    }

    /// Compute a 3D collision-free local detour via `DynAStar` over the live `ScanGridView`.
    pub fn plan_local_detour(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
    ) -> Option<Vec<[f64; 3]>> {
        self.ensure_initialized(robot_pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
            mapped_path: &self.mapped_support_path,
            support_height_m: self.support_height_m,
            depth_points: self.depth_filter.confirmed_points(),
            depth_rev: self.depth_rev,
        };
        self.grid.plan_local_detour(
            meta,
            Some(pack),
            robot_pos,
            robot_yaw,
            target,
            geofence,
            false,
            0.0,
        )
    }

    pub fn plan_local_detour_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> Option<Vec<[f64; 3]>> {
        self.ensure_initialized(robot_pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
            mapped_path: &self.mapped_support_path,
            support_height_m: self.support_height_m,
            depth_points: self.depth_filter.confirmed_points(),
            depth_rev: self.depth_rev,
        };
        self.grid.plan_local_detour(
            meta,
            Some(pack),
            robot_pos,
            robot_yaw,
            target,
            geofence,
            true,
            mono_s,
        )
    }

    pub fn evaluate_safety(
        &mut self,
        input: &LtNavFinalEvalInput,
        geofence: &GeofenceStore,
        enforce_autonomy_braking: bool,
        mono_s: f64,
    ) -> LtNavCmdSafetyDecision {
        self.ensure_initialized(input.pose_pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
            mapped_path: &self.mapped_support_path,
            support_height_m: self.support_height_m,
            depth_points: self.depth_filter.confirmed_points(),
            depth_rev: self.depth_rev,
        };
        self.grid.evaluate_safety(
            meta,
            Some(pack),
            input,
            geofence,
            enforce_autonomy_braking,
            mono_s,
        )
    }
}

fn cloud_xyz_offsets(cloud: &msg::PointCloud2) -> Option<(usize, usize, usize)> {
    let mut ox = None;
    let mut oy = None;
    let mut oz = None;
    for f in &cloud.fields {
        match f.name.as_str() {
            "x" => ox = Some(f.offset as usize),
            "y" => oy = Some(f.offset as usize),
            "z" => oz = Some(f.offset as usize),
            _ => {}
        }
    }
    Some((ox?, oy?, oz?))
}

#[inline]
fn read_f32_le(data: &[u8], off: usize) -> f32 {
    if off + 4 > data.len() {
        return f32::NAN;
    }
    f32::from_le_bytes([data[off], data[off + 1], data[off + 2], data[off + 3]])
}
