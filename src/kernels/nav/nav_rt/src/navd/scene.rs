//! 3D local obstacle scene, scan grid cache, and async global/scene workers.

use super::*;
use crate::depth_supplement::DepthSupplementFilter;
use crate::glass_barrier::GlassBarrierTracker;
use lingtu_nav_core::body::NavTerrain;
use lingtu_nav_core::scan_grid::{build_z_cols_u128, SupportQuery};

// ============================================================================
// 3D Local Obstacle Scene & Safety Gate
// ============================================================================

#[allow(clippy::too_many_arguments)]
fn make_scan_grid_cfg(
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

/// Prefer onboard IMU pitch when already pitched (> 0.08 rad), or blend in
/// scanned ahead stair slope when approaching from flat ground.
pub fn combine_stair_pitch(pose_pitch: f64, ahead_pitch: f64) -> f64 {
    let p = if pose_pitch.is_finite() { pose_pitch } else { 0.0 };
    let a = if ahead_pitch.is_finite() { ahead_pitch } else { 0.0 };
    if p.abs() <= 0.08 || (a.abs() > p.abs() && (a * p) > 0.0) {
        a
    } else {
        p
    }
}

fn estimate_cmd_stair_pitch(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    cmd: LtNavTwist,
    measured: LtNavTwist,
    pose_pitch: f64,
    support_height_m: f64,
) -> f64 {
    if !support_height_m.is_finite() || support_height_m <= 0.05 {
        return pose_pitch;
    }
    let vel = if linear_speed(cmd) > 0.05 {
        cmd
    } else if linear_speed(measured) > 0.05 {
        measured
    } else {
        return pose_pitch;
    };
    let reverse = vel.vx < -0.05 && vel.vx.abs() >= vel.vy.abs();
    let ahead = if reverse {
        -g.estimate_forward_pitch(pos, yaw + std::f64::consts::PI, support_height_m)
    } else {
        g.estimate_forward_pitch(pos, yaw, support_height_m)
    };
    combine_stair_pitch(pose_pitch, ahead)
}

pub struct ObstacleScene3D {
    local_map: LocalObstacleMap,
    motion_layer: MotionLayer,
    depth_filter: DepthSupplementFilter,
    depth_rev: u64,
    glass: GlassBarrierTracker,
    dynamic_cluster_count: usize,
    pub(super) grid: SceneGridCache,
    initialized: bool,
    pub last_cloud_at_s: f64,
    pub last_cloud_mono_s: Option<f64>,
    pub cloud_count: u64,
    scratch_xyzh: Vec<f32>,
    scratch_intensity: Vec<f32>,
    scratch_static_xyzh: Vec<f32>,
    sensor_offset_x_m: f64,
    sensor_offset_y_m: f64,
    sensor_offset_z_m: f64,
    body_from_lidar: Option<RigidTransform>,
    last_sensor_origin: [f64; 3],
    support_height_m: f64,
    max_ray_range_m: f64,
    prev_dynamic_boxes: Vec<(Box3, f64)>,
    last_motion_mono_s: Option<f64>,
    last_ground_z: f64,
    last_robot_xy: [f64; 2],
    last_robot_z: f64,
    surface_cfg: LocalSurfaceConfig,
    classifier: LocalSurfaceClassifier,
    scratch_raw_meas: Vec<u8>,
}

type Box3 = ([f64; 3], [f64; 3]);

// Build tight AABBs for currently observed confirmed dynamic clusters so moving actors stay
// in MotionLayer predictions without carving adjacent static walls out of LocalObstacleMap.
// Separate current boxes (`clear_current`) from swept wake boxes (`clear_wake`) so wake cleanup
// never erases saturated static wall cells.
fn collect_dynamic_boxes(
    motion_layer: &MotionLayer,
    ground_z: f64,
) -> (Vec<Box3>, Vec<Box3>, Vec<Box3>) {
    let mut filter_boxes = Vec::new();
    let mut clear_current = Vec::new();
    let mut clear_wake = Vec::new();
    let floor_z = ground_z + 0.10;
    const FILTER_PAD_M: f64 = 0.08;
    const CLEAR_PAD_M: f64 = 0.10;

    for c in motion_layer.observed_dynamic_clusters() {
        let base_r = c.radius_xy.max(0.15);
        let rf = base_r + FILTER_PAD_M;
        let rc = base_r + CLEAR_PAD_M;
        let z_lo_f = (c.min_z - FILTER_PAD_M).max(floor_z);
        let z_hi_f = c.max_z + FILTER_PAD_M;
        let z_lo_c = (c.min_z - CLEAR_PAD_M).max(floor_z);
        let z_hi_c = c.max_z + CLEAR_PAD_M;
        if !(c.x.is_finite()
            && c.y.is_finite()
            && rf.is_finite()
            && z_lo_c.is_finite()
            && z_hi_c.is_finite())
            || z_lo_c > z_hi_c
        {
            continue;
        }
        filter_boxes.push(([c.x - rf, c.y - rf, z_lo_f], [c.x + rf, c.y + rf, z_hi_f]));
        clear_current.push(([c.x - rc, c.y - rc, z_lo_c], [c.x + rc, c.y + rc, z_hi_c]));

        if c.vx.is_finite() && c.vy.is_finite() {
            let speed = c.vx.hypot(c.vy);
            if speed > 0.10 {
                let dt_back = c.age_s.clamp(0.15, 0.50);
                let step = (speed * dt_back).min(0.65);
                let ux = c.vx / speed;
                let uy = c.vy / speed;
                // Use two compact trail boxes along the motion vector instead of one huge diagonal
                // AABB so diagonally walking actors do not carve holes in adjacent corridor walls.
                for frac in [0.5, 1.0] {
                    let px = c.x - ux * (step * frac);
                    let py = c.y - uy * (step * frac);
                    clear_wake.push(([px - rc, py - rc, z_lo_c], [px + rc, py + rc, z_hi_c]));
                }
            }
        }
    }

    (filter_boxes, clear_current, clear_wake)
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
        // 4.4 m vertical window (+/-2.2 m around sensor -> ~1.6 m below feet) preserves
        // descending 30 deg stairs and 20 deg outdoor ramps within u128 slice limit.
        let span_z = ((4.4 / res).round() as usize).clamp(32, 88);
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
        let mut local_map = LocalObstacleMap::new(lm_cfg)
            .unwrap_or_else(|| LocalObstacleMap::new(LocalMapConfig::default()).unwrap());
        local_map.set_min_hits(cfg.live_obstacle_min_hits);
        let mut motion_cfg = LtMotionLayerConfig::default();
        // Use >= 0.08 m voxels so 5x5x5 BFS (+/-16 cm reach) avoids fragmenting distant sparse
        // pedestrian torsos/legs, and triple ray-clearing budget for dense 20k-pt Mid-360 scans.
        motion_cfg.voxel_size_m = res.clamp(0.08, 0.15);
        motion_cfg.ray_clear_max_range_m = cfg.live_obstacle_ray_clear_max_range_m.clamp(1.0, 6.0);
        motion_cfg.max_clearing_rays = 1536;
        let motion_layer = MotionLayer::new(motion_cfg);
        let depth_filter = DepthSupplementFilter::new(cfg.depth_supplement.clone(), res);
        let glass = GlassBarrierTracker::new(
            cfg.depth_supplement.camera_to_body,
            cfg.glass_spec_intensity_min,
        );
        let support_height_m = cfg.support_height_m();
        let surface_cfg = cfg.local_surface_config();
        let grid = SceneGridCache::new(cfg, local_map.meta().bitmap_bytes);
        Self {
            local_map,
            motion_layer,
            depth_filter,
            depth_rev: 0,
            glass,
            dynamic_cluster_count: 0,
            grid,
            initialized: false,
            last_cloud_at_s: 0.0,
            last_cloud_mono_s: None,
            cloud_count: 0,
            scratch_xyzh: Vec::new(),
            scratch_intensity: Vec::new(),
            scratch_static_xyzh: Vec::new(),
            sensor_offset_x_m: cfg.sensor_offset_x_m,
            sensor_offset_y_m: cfg.sensor_offset_y_m,
            sensor_offset_z_m: cfg.sensor_offset_z_m,
            body_from_lidar: {
                let (sr, cr) = (0.5 * cfg.sensor_roll_rad).sin_cos();
                let (sp, cp) = (0.5 * cfg.sensor_pitch_rad).sin_cos();
                let (sy, cy) = (0.5 * cfg.sensor_yaw_rad).sin_cos();
                let has_rot = cfg.sensor_roll_rad.abs() > 1e-6
                    || cfg.sensor_pitch_rad.abs() > 1e-6
                    || cfg.sensor_yaw_rad.abs() > 1e-6;
                has_rot.then_some(RigidTransform {
                    tx: cfg.sensor_offset_x_m,
                    ty: cfg.sensor_offset_y_m,
                    tz: cfg.sensor_offset_z_m,
                    qx: sr * cp * cy - cr * sp * sy,
                    qy: cr * sp * cy + sr * cp * sy,
                    qz: cr * cp * sy - sr * sp * cy,
                    qw: cr * cp * cy + sr * sp * sy,
                    stamp_s: 0.0,
                })
            },
            last_sensor_origin: [0.0, 0.0, cfg.sensor_offset_z_m],
            support_height_m,
            max_ray_range_m,
            prev_dynamic_boxes: Vec::new(),
            last_motion_mono_s: None,
            last_ground_z: 0.0,
            last_robot_xy: [0.0, 0.0],
            last_robot_z: support_height_m,
            surface_cfg,
            classifier: LocalSurfaceClassifier::default(),
            scratch_raw_meas: Vec::new(),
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
        self.glass.clear();
        self.dynamic_cluster_count = 0;
        self.grid.last_motion_stamp_s = -1.0;
        self.grid.clear_buffers(self.local_map.meta().bitmap_bytes);
        self.last_cloud_at_s = 0.0;
        self.last_cloud_mono_s = None;
        self.cloud_count = 0;
        self.initialized = false;
        self.prev_dynamic_boxes.clear();
        self.last_motion_mono_s = None;
        self.last_ground_z = 0.0;
        self.last_robot_xy = [0.0, 0.0];
        self.last_robot_z = self.support_height_m;
        self.scratch_xyzh.clear();
        self.scratch_raw_meas.clear();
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
        self.ingest_cloud_transformed_with_sensor_clock(
            sensor_origin,
            cloud,
            map_body,
            map_odom,
            now_s,
            None,
            mono_s,
        );
    }

    fn extract_cloud_points(
        &mut self,
        cloud: &msg::PointCloud2,
        map_body: Option<&RigidTransform>,
        map_odom: Option<&RigidTransform>,
        ground_z: f32,
    ) -> bool {
        let Some(layout) = cloud.xyz_layout(false, false) else {
            return false;
        };
        let (ox, oy, oz, oi, step) = (layout.ox, layout.oy, layout.oz, layout.oi, layout.step);
        let (tf, add_sensor_offset): (Option<&RigidTransform>, bool) =
            match cloud.header.frame_id.as_str() {
                "map" | "" => (None, false),
                "odom" => match map_odom {
                    Some(t) => (Some(t), false),
                    None => return false,
                },
                "body" | "base_link" | "base" => match map_body {
                    Some(t) => (Some(t), false),
                    None => return false,
                },
                "lidar_link" => match map_body {
                    Some(t) => (Some(t), true),
                    None => return false,
                },
                _ => return false,
            };
        let n_pts = cloud.data.len() / step;
        let body_from_map = map_body.map(RigidTransform::inverse);
        self.scratch_xyzh.clear();
        self.scratch_xyzh.reserve(n_pts * 4);
        self.scratch_intensity.clear();
        if oi.is_some() {
            self.scratch_intensity.reserve(n_pts);
        }
        for i in 0..n_pts {
            let base = i * step;
            let x = read_f32_le(&cloud.data, base + ox);
            let y = read_f32_le(&cloud.data, base + oy);
            let z = read_f32_le(&cloud.data, base + oz);
            if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                continue;
            }
            let (wx, wy, wz) = if let Some(t) = tf {
                let pt = if add_sensor_offset {
                    if let Some(ref bfl) = self.body_from_lidar {
                        bfl.transform_point([x as f64, y as f64, z as f64])
                    } else {
                        [
                            x as f64 + self.sensor_offset_x_m,
                            y as f64 + self.sensor_offset_y_m,
                            z as f64 + self.sensor_offset_z_m,
                        ]
                    }
                } else {
                    [x as f64, y as f64, z as f64]
                };
                let mp = t.transform_point(pt);
                (mp[0] as f32, mp[1] as f32, mp[2] as f32)
            } else {
                (x, y, z)
            };
            if let (Some(t), Some(inv)) = (map_body, body_from_map.as_ref()) {
                if ((wx as f64) - t.tx).abs() <= 0.40 && ((wy as f64) - t.ty).abs() <= 0.40 {
                    let bp = inv.transform_point([wx as f64, wy as f64, wz as f64]);
                    // Nose-mounted LiDAR rays can graze swinging legs/wheels under the chassis core
                    // beyond min_range_m; stay above the floor plane (support_height_m) so belly
                    // ground/tread returns are preserved while filtering chassis/thigh self-hits.
                    let self_z_min = -(self.support_height_m - 0.06).clamp(0.30, 0.36);
                    if bp[0].abs() <= 0.28
                        && bp[1].abs() <= 0.20
                        && bp[2] >= self_z_min
                        && bp[2] <= 0.12
                    {
                        continue;
                    }
                }
            }
            let h = (wz - ground_z).max(0.0);
            self.scratch_xyzh.extend_from_slice(&[wx, wy, wz, h]);
            if let Some(off_i) = oi {
                let inten = read_f32_le(&cloud.data, base + off_i);
                self.scratch_intensity
                    .push(if inten.is_finite() { inten } else { 0.0 });
            }
        }
        !self.scratch_xyzh.is_empty()
    }

    #[allow(clippy::too_many_arguments)]
    pub fn ingest_cloud_transformed_with_sensor_clock(
        &mut self,
        sensor_origin: [f64; 3],
        cloud: &msg::PointCloud2,
        map_body: Option<&RigidTransform>,
        map_odom: Option<&RigidTransform>,
        now_s: f64,
        sensor_now_s: Option<f64>,
        mono_s: f64,
    ) {
        // Derive floor elevation from base Z minus support height when body pose is known;
        // fallback preserves unit tests passing sensor_origin directly above z = 0.
        let ground_z = map_body
            .map(|t| t.tz - self.support_height_m)
            .unwrap_or(sensor_origin[2] - self.sensor_offset_z_m) as f32;
        if !self.extract_cloud_points(cloud, map_body, map_odom, ground_z) {
            return;
        }
        let hdr_stamp = (cloud.header.stamp.sec as f64) + (cloud.header.stamp.nanosec as f64) * 1e-9;
        // Feed the full unfiltered 3D scan into MotionLayer first so confirmed moving
        // obstacles are separated into dynamic predictions before updating the static map
        // (matching the upstream SCAN separation contract in UPSTREAM.md).
        let mut motion_stamp = if hdr_stamp.is_finite() && hdr_stamp > 0.0 {
            hdr_stamp
        } else {
            mono_s
        };
        if self.grid.last_motion_stamp_s >= 0.0 && motion_stamp <= self.grid.last_motion_stamp_s {
            // Duplicate or backward sensor stamp: advance by real monotonic elapsed dt instead of
            // +1 ms so finite-difference velocity does not spike past `dynamic_max_speed_mps`.
            let dt_mono = self
                .last_motion_mono_s
                .filter(|&prev| mono_s.is_finite() && mono_s > prev)
                .map_or(0.10, |prev| (mono_s - prev).clamp(0.02, 0.25));
            motion_stamp = self.grid.last_motion_stamp_s + dt_mono;
        }
        self.grid.last_motion_stamp_s = motion_stamp;
        self.last_motion_mono_s = mono_s.is_finite().then_some(mono_s);
        self.last_sensor_origin = sensor_origin;
        let origin = LtSensorOrigin {
            x: sensor_origin[0],
            y: sensor_origin[1],
            z: sensor_origin[2],
            valid: 1,
        };
        self.motion_layer
            .update_from_scan(origin, &self.scratch_xyzh, motion_stamp, None);
        let local_map = &self.local_map;
        let vol_count = self
            .motion_layer
            .prepare_predicted_volumes_with_static(motion_stamp, |x, y, z| {
                local_map.is_saturated_static_near(x, y, z)
            });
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
                    max_z: v.max_z
                        + (self.support_height_m - 0.06).max(self.grid.clearance_below_m),
                });
            }
        }
        // Measure pipeline latency within the sensor clock domain (avoid subtracting sensor
        // stamps from OS wall clock, which pins to 0.35 s in sim or after NTP steps).
        let pipeline_age = if hdr_stamp.is_finite() && hdr_stamp > 0.0 {
            if let Some(s_now) = sensor_now_s.filter(|v| v.is_finite() && *v > 0.0) {
                (s_now - hdr_stamp).clamp(0.0, 0.35)
            } else if now_s.is_finite() && now_s > hdr_stamp && (now_s - hdr_stamp) <= 1.0 {
                (now_s - hdr_stamp).clamp(0.0, 0.35)
            } else {
                0.0
            }
        } else {
            0.0
        };
        self.grid.last_prediction_mono_s = mono_s - pipeline_age;

        // Clear vacated and current dynamic footprints before updating static occupancy;
        // retain each actor's prior boxes with per-box expiry (never clobbering other actors) so
        // temporarily occluded/stopping actors do not freeze into static ghost trails while any
        // live stationary points immediately re-occupy on `local_map.update`.
        self.last_ground_z = ground_z as f64;
        self.last_robot_xy = map_body
            .map(|t| [t.tx, t.ty])
            .unwrap_or([sensor_origin[0], sensor_origin[1]]);
        self.last_robot_z = map_body
            .map(|t| t.tz)
            .unwrap_or(ground_z as f64 + self.support_height_m);
        let (filter_boxes, clear_current, clear_wake) =
            collect_dynamic_boxes(&self.motion_layer, ground_z as f64);
        self.prev_dynamic_boxes.retain(|&((bmin, bmax), exp_s)| {
            if mono_s <= exp_s {
                let _ = self.local_map.clear_transient_occupied_box_deferred(bmin, bmax);
                true
            } else {
                false
            }
        });
        if clear_current.is_empty() {
            self.local_map.update(sensor_origin, &self.scratch_xyzh);
        } else {
            for &(bmin, bmax) in &clear_current {
                let _ = self.local_map.clear_occupied_box_deferred(bmin, bmax);
            }
            for &(bmin, bmax) in &clear_wake {
                let _ = self.local_map.clear_transient_occupied_box_deferred(bmin, bmax);
            }
            let exp_s = mono_s + 0.50;
            for b in clear_current.into_iter().chain(clear_wake) {
                self.prev_dynamic_boxes.push((b, exp_s));
            }
            if self.prev_dynamic_boxes.len() > 64 {
                let drop_n = self.prev_dynamic_boxes.len() - 64;
                self.prev_dynamic_boxes.drain(..drop_n);
            }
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
        self.glass.ingest_lidar_scan(
            sensor_origin,
            ground_z as f64,
            &self.scratch_xyzh,
            &self.scratch_intensity,
            mono_s,
        );
        self.glass.prune_and_walk_clear(self.last_robot_xy, mono_s);

        self.initialized = true;
        self.last_cloud_at_s = now_s;
        self.last_cloud_mono_s = Some(mono_s);
        self.cloud_count += 1;
    }

    pub fn ingest_glass_observation_json(
        &mut self,
        payload: &[u8],
        fallback_intr: Option<DepthIntrinsics>,
        map_body: RigidTransform,
        mono_s: f64,
    ) -> bool {
        let before = self.glass.revision();
        self.glass
            .ingest_camera_observation_json(payload, fallback_intr, map_body, mono_s);
        self.glass.prune_and_walk_clear([map_body.tx, map_body.ty], mono_s);
        self.glass.revision() != before
    }

    pub fn glass_segment_count(&self) -> usize {
        self.glass.confirmed_count()
    }

    pub fn ingest_depth_frame(
        &mut self,
        frame: &DepthFrame,
        intr: &DepthIntrinsics,
        map_body: &RigidTransform,
        mono_s: f64,
    ) -> bool {
        self.ingest_depth_frame_ex(frame, Some(intr), Some(map_body), true, mono_s)
    }

    pub fn ingest_depth_frame_ex(
        &mut self,
        frame: &DepthFrame,
        intr: Option<&DepthIntrinsics>,
        map_body: Option<&RigidTransform>,
        feed_occupancy: bool,
        mono_s: f64,
    ) -> bool {
        if !feed_occupancy {
            return false;
        }
        let (Some(intr), Some(map_body)) = (intr, map_body) else {
            return false;
        };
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
        self.live_obstacle_columns_with_mask(None)
    }

    pub fn live_obstacle_columns_with_mask(&self, obstacle_bits: Option<&[u8]>) -> Vec<[f64; 4]> {
        if !self.initialized {
            return Vec::new();
        }
        let body_height = (self.support_height_m + self.grid.clearance_above_m).max(0.55);
        let mut cols = if self.cloud_count > 0 {
            self.local_map.extract_live_obstacle_columns_masked(
                0.20,
                self.last_sensor_origin,
                self.max_ray_range_m.min(5.0),
                self.last_ground_z,
                body_height,
                obstacle_bits,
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

    #[cfg(test)]
    pub(super) fn is_saturated_static_near(&self, x: f64, y: f64, z: f64) -> bool {
        self.local_map.is_saturated_static_near(x, y, z)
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

    fn grid_pack(
        &mut self,
        robot_pos: [f64; 3],
    ) -> (&mut SceneGridCache, LocalMapMeta, LocalMapPackSource<'_>) {
        self.ensure_initialized(robot_pos);
        let meta = self.local_map.meta();
        let overlay_rev = self
            .depth_rev
            .wrapping_add(self.glass.revision().rotate_left(17));
        let glass_points = self.glass.overlay_points(meta.resolution_m);
        let pack_robot_pos = if robot_pos.iter().all(|v| v.is_finite()) {
            robot_pos
        } else {
            [self.last_robot_xy[0], self.last_robot_xy[1], self.last_robot_z]
        };
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            robot_pos: pack_robot_pos,
            surface_cfg: self.surface_cfg,
            classifier: &mut self.classifier,
            scratch_raw_meas: &mut self.scratch_raw_meas,
            depth_points: self.depth_filter.confirmed_points(),
            glass_points,
            overlay_rev,
        };
        (&mut self.grid, meta, pack)
    }

    pub fn with_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        let (grid, meta, pack) = self.grid_pack(robot_pos);
        grid.with_grid_view(meta, Some(pack), robot_pos, robot_yaw, geofence, allow_boundary_departure, false, 0.0, f)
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
        let (grid, meta, pack) = self.grid_pack(robot_pos);
        grid.with_grid_view(meta, Some(pack), robot_pos, robot_yaw, geofence, allow_boundary_departure, true, mono_s, f)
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
        let (grid, meta, pack) = self.grid_pack(robot_pos);
        grid.path_segment_blocked(meta, Some(pack), robot_pos, robot_yaw, waypoints, cursor, lookahead_m, geofence, false, 0.0)
    }

    #[allow(clippy::too_many_arguments)]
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
        let (grid, meta, pack) = self.grid_pack(robot_pos);
        grid.path_segment_blocked(meta, Some(pack), robot_pos, robot_yaw, waypoints, cursor, lookahead_m, geofence, true, mono_s)
    }

    /// Compute a 3D collision-free local detour via `DynAStar` over the live `ScanGridView`.
    pub fn plan_local_detour(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
    ) -> Option<Vec<[f64; 3]>> {
        self.plan_local_detour_with_budget(robot_pos, robot_yaw, target, geofence, 600, 0.020)
    }

    pub fn plan_local_detour_with_budget(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
        max_expansions: i32,
        timeout_s: f64,
    ) -> Option<Vec<[f64; 3]>> {
        let (grid, meta, pack) = self.grid_pack(robot_pos);
        grid.plan_local_detour_with_budget(
            meta,
            Some(pack),
            robot_pos,
            robot_yaw,
            target,
            geofence,
            false,
            0.0,
            max_expansions,
            timeout_s,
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
        let (grid, meta, pack) = self.grid_pack(robot_pos);
        grid.plan_local_detour(meta, Some(pack), robot_pos, robot_yaw, target, geofence, true, mono_s)
    }

    pub fn evaluate_safety(
        &mut self,
        input: &LtNavFinalEvalInput,
        geofence: &GeofenceStore,
        enforce_autonomy_braking: bool,
        mono_s: f64,
    ) -> LtNavCmdSafetyDecision {
        self.evaluate_safety_pitched(input, geofence, enforce_autonomy_braking, mono_s, 0.0, 0.0)
    }

    pub fn evaluate_safety_pitched(
        &mut self,
        input: &LtNavFinalEvalInput,
        geofence: &GeofenceStore,
        enforce_autonomy_braking: bool,
        mono_s: f64,
        pose_pitch: f64,
        support_height_m: f64,
    ) -> LtNavCmdSafetyDecision {
        let pack_pos = if input.has_pose != 0 {
            input.pose_pos
        } else {
            [self.last_robot_xy[0], self.last_robot_xy[1], self.last_robot_z]
        };
        let (grid, meta, pack) = self.grid_pack(pack_pos);
        grid.evaluate_safety_pitched(
            meta,
            Some(pack),
            input,
            geofence,
            enforce_autonomy_braking,
            mono_s,
            pose_pitch,
            support_height_m,
        )
    }
}

#[inline]
fn read_f32_le(data: &[u8], off: usize) -> f32 {
    if off + 4 > data.len() {
        return f32::NAN;
    }
    f32::from_le_bytes([data[off], data[off + 1], data[off + 2], data[off + 3]])
}

// ============================================================================
// Async 3D MLS Global Planner Worker
// ============================================================================

use crate::waypoints::{optimize_waypoint_order, ChunkStep};

fn densify_leg_points(raw: &[[f64; 3]], max_step_m: f64) -> Vec<[f64; 3]> {
    if raw.len() < 2 || max_step_m <= 0.05 {
        return raw.to_vec();
    }
    let mut out = Vec::with_capacity(raw.len() * 2);
    out.push(raw[0]);
    for w in raw.windows(2) {
        let a = w[0];
        let b = w[1];
        let dist = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt();
        if dist > max_step_m {
            let steps = (dist / max_step_m).ceil() as usize;
            for k in 1..steps {
                let t = k as f64 / steps as f64;
                out.push([
                    a[0] + t * (b[0] - a[0]),
                    a[1] + t * (b[1] - a[1]),
                    a[2] + t * (b[2] - a[2]),
                ]);
            }
        }
        out.push(b);
    }
    out
}

#[derive(Clone, Debug)]
pub struct ChainMilestone {
    pub step: ChunkStep,
    pub path_index: usize,
    pub snapped_xyz: [f64; 3],
}

#[derive(Clone, Debug)]
pub struct ChainPlanOutcome {
    pub path: Vec<[f64; 3]>,
    pub milestones: Vec<ChainMilestone>,
    pub skipped: Vec<ChunkStep>,
    pub elapsed_ms: f64,
}

#[derive(Clone, Debug)]
pub struct MultiQueryOutcome {
    pub feasible: bool,
    pub start_valid: bool,
    pub reason: String,
    pub elapsed_ms: f64,
    pub total_distance_m: f64,
    pub ordered_indices: Vec<u32>,
    pub legs: Vec<msg::MultiPlanLeg>,
    pub path: Vec<[f64; 3]>,
}

pub enum PlanWorkerJob {
    Prewarm {
        request_id: String,
        map_path: PathBuf,
        identity: MlsMapIdentity,
        options: LtMlsPlannerConfig,
    },
    ClearObserved {
        map_id: String,
        content_epoch: i64,
        columns: Vec<ObservedClearColumn>,
    },
    PlanGoal {
        goal_epoch: u64,
        task_id: String,
        request_id: String,
        map_path: PathBuf,
        identity: MlsMapIdentity,
        start: LtMlsPose,
        goal: LtMlsPose,
        options: LtMlsPlannerConfig,
        no_go: Vec<LtMlsMetricRegion>,
        temporary_overlay: TemporaryOverlay,
        live_obstacles: Vec<[f64; 4]>,
        terrain_semantics: Option<(Arc<CombinedTerrainSemantics>, TerrainCostParams)>,
        cancel: Arc<AtomicBool>,
    },
    PlanWaypointChain {
        goal_epoch: u64,
        task_id: String,
        request_id: String,
        map_path: PathBuf,
        identity: MlsMapIdentity,
        start: LtMlsPose,
        chunk: Vec<ChunkStep>,
        failure_policy: i32,
        base_options: LtMlsPlannerConfig,
        no_go: Vec<LtMlsMetricRegion>,
        temporary_overlay: TemporaryOverlay,
        live_obstacles: Vec<[f64; 4]>,
        terrain_semantics: Option<(Arc<CombinedTerrainSemantics>, TerrainCostParams)>,
        cancel: Arc<AtomicBool>,
    },
    PlanQuery {
        request_id: String,
        map_path: PathBuf,
        identity: MlsMapIdentity,
        start: LtMlsPose,
        goal: LtMlsPose,
        options: LtMlsPlannerConfig,
        no_go: Vec<LtMlsMetricRegion>,
        live_obstacles: Vec<[f64; 4]>,
        terrain_semantics: Option<(Arc<CombinedTerrainSemantics>, TerrainCostParams)>,
    },
    PlanMultiQuery {
        request_id: String,
        map_path: PathBuf,
        identity: MlsMapIdentity,
        start: LtMlsPose,
        waypoints: Vec<[f64; 3]>,
        optimize_order: bool,
        closed_loop: bool,
        options: LtMlsPlannerConfig,
        no_go: Vec<LtMlsMetricRegion>,
        live_obstacles: Vec<[f64; 4]>,
        terrain_semantics: Option<(Arc<CombinedTerrainSemantics>, TerrainCostParams)>,
    },
    Shutdown,
}

pub enum PlanWorkerReply {
    Prewarmed {
        request_id: String,
        ok: bool,
        reason: String,
    },
    GoalPlanned {
        goal_epoch: u64,
        task_id: String,
        request_id: String,
        result: Result<MlsPlanResult, String>,
    },
    ChainPlanned {
        goal_epoch: u64,
        task_id: String,
        request_id: String,
        result: Result<ChainPlanOutcome, String>,
    },
    QueryPlanned {
        request_id: String,
        start: [f64; 3],
        goal: [f64; 3],
        result: Result<MlsPlanResult, String>,
    },
    MultiQueryPlanned {
        request_id: String,
        start: [f64; 3],
        result: Result<MultiQueryOutcome, String>,
    },
}

pub struct GlobalPlanWorker {
    tx: Sender<PlanWorkerJob>,
    rx: Receiver<PlanWorkerReply>,
    join: Option<JoinHandle<()>>,
}

impl GlobalPlanWorker {
    pub fn spawn(cache_dir: Option<PathBuf>) -> Self {
        let (job_tx, job_rx) = mpsc::channel::<PlanWorkerJob>();
        let (rep_tx, rep_rx) = mpsc::channel::<PlanWorkerReply>();
        let append_live_obstacles =
            |session: &PlannerSession,
             identity: &MlsMapIdentity,
             start: LtMlsPose,
             options: &LtMlsPlannerConfig,
             live_obstacles: &[[f64; 4]],
             blocked_aabbs: &mut Vec<LtMlsMetricRegion>| {
                if live_obstacles.is_empty() {
                    return;
                }
                let live_aabbs = session.filter_live_obstacles_to_aabbs(
                    &identity.map_id,
                    identity.content_epoch,
                    start.point,
                    options,
                    live_obstacles,
                    128,
                );
                blocked_aabbs.extend(live_aabbs);
            };
        let join = thread::spawn(move || {
            let fixed_cache_dir = cache_dir.clone();
            let session = PlannerSession::new(cache_dir);
            let sync_cache_dir = |map_path: &Path| {
                if fixed_cache_dir.is_none() {
                    session.set_cache_dir(map_path.parent().map(|p| p.join(".nav")));
                }
            };
            while let Ok(job) = job_rx.recv() {
                match job {
                    PlanWorkerJob::Prewarm {
                        request_id,
                        map_path,
                        identity,
                        options,
                    } => {
                        sync_cache_dir(&map_path);
                        let res = session.prepare(&map_path, &identity, &options, || false);
                        let (ok, reason) = match res {
                            Ok(true) => (true, "prewarmed".to_owned()),
                            Ok(false) => (false, "cancelled".to_owned()),
                            Err(e) => (false, e.0),
                        };
                        let _ = rep_tx.send(PlanWorkerReply::Prewarmed {
                            request_id,
                            ok,
                            reason,
                        });
                    }
                    PlanWorkerJob::ClearObserved {
                        map_id,
                        content_epoch,
                        columns,
                    } => {
                        let _ = session.clear_observed(&map_id, content_epoch, &columns);
                    }
                    PlanWorkerJob::PlanGoal {
                        goal_epoch,
                        task_id,
                        request_id,
                        map_path,
                        identity,
                        start,
                        goal,
                        options,
                        no_go,
                        temporary_overlay,
                        live_obstacles,
                        terrain_semantics,
                        cancel,
                    } => {
                        sync_cache_dir(&map_path);
                        let _ = session.prepare(&map_path, &identity, &options, || {
                            cancel.load(AtomicOrdering::Relaxed)
                        });
                        let mut blocked_aabbs = no_go;
                        append_live_obstacles(
                            &session,
                            &identity,
                            start,
                            &options,
                            &live_obstacles,
                            &mut blocked_aabbs,
                        );
                        let req = MlsPlanRequest {
                            start,
                            goal,
                            options,
                            temporary_overlay,
                        };
                        let result = match terrain_semantics {
                            Some((ref sem, ref params)) if !sem.is_empty() => {
                                let cost_scale = |xyz: [f64; 3]| {
                                    sem.hazard_footprint_cost_at_surface(xyz, params) as f32
                                };
                                session.run_with_cost_scale(
                                    &map_path,
                                    &identity,
                                    &req,
                                    &blocked_aabbs,
                                    Some(&cost_scale),
                                    || cancel.load(AtomicOrdering::Relaxed),
                                )
                            }
                            _ => session.run(&map_path, &identity, &req, &blocked_aabbs, || {
                                cancel.load(AtomicOrdering::Relaxed)
                            }),
                        }
                        .map_err(|e| e.0);
                        let _ = rep_tx.send(PlanWorkerReply::GoalPlanned {
                            goal_epoch,
                            task_id,
                            request_id,
                            result,
                        });
                    }
                    PlanWorkerJob::PlanQuery {
                        request_id,
                        map_path,
                        identity,
                        start,
                        goal,
                        options,
                        no_go,
                        live_obstacles,
                        terrain_semantics,
                    } => {
                        sync_cache_dir(&map_path);
                        let _ = session.prepare(&map_path, &identity, &options, || false);
                        let mut blocked_aabbs = no_go;
                        append_live_obstacles(
                            &session,
                            &identity,
                            start,
                            &options,
                            &live_obstacles,
                            &mut blocked_aabbs,
                        );
                        let req = MlsPlanRequest {
                            start,
                            goal,
                            options,
                            temporary_overlay: TemporaryOverlay::default(),
                        };
                        let result = match terrain_semantics {
                            Some((ref sem, ref params)) if !sem.is_empty() => {
                                let cost_scale = |xyz: [f64; 3]| {
                                    sem.hazard_footprint_cost_at_surface(xyz, params) as f32
                                };
                                session.run_with_cost_scale(
                                    &map_path,
                                    &identity,
                                    &req,
                                    &blocked_aabbs,
                                    Some(&cost_scale),
                                    || false,
                                )
                            }
                            _ => session.run(&map_path, &identity, &req, &blocked_aabbs, || false),
                        }
                        .map_err(|e| e.0);
                        let _ = rep_tx.send(PlanWorkerReply::QueryPlanned {
                            request_id,
                            start: [start.point.x, start.point.y, start.point.z],
                            goal: [goal.point.x, goal.point.y, goal.point.z],
                            result,
                        });
                    }
                    PlanWorkerJob::PlanWaypointChain {
                        goal_epoch,
                        task_id,
                        request_id,
                        map_path,
                        identity,
                        start,
                        chunk,
                        failure_policy,
                        base_options,
                        no_go,
                        temporary_overlay,
                        live_obstacles,
                        terrain_semantics,
                        cancel,
                    } => {
                        sync_cache_dir(&map_path);
                        let _ = session.prepare(&map_path, &identity, &base_options, || {
                            cancel.load(AtomicOrdering::Relaxed)
                        });
                        let mut blocked_aabbs = no_go;
                        append_live_obstacles(
                            &session,
                            &identity,
                            start,
                            &base_options,
                            &live_obstacles,
                            &mut blocked_aabbs,
                        );
                        let t0 = std::time::Instant::now();
                        let mut cur = start;
                        let mut stitched: Vec<[f64; 3]> = Vec::new();
                        let mut milestones: Vec<ChainMilestone> = Vec::new();
                        let mut skipped: Vec<ChunkStep> = Vec::new();
                        let mut fail_reason: Option<String> = None;
                        let can_skip = failure_policy == enums::WaypointFailurePolicy::SKIP;

                        for (idx, step) in chunk.iter().enumerate() {
                            if cancel.load(AtomicOrdering::Relaxed) {
                                fail_reason = Some("cancelled".to_owned());
                                break;
                            }
                            let mut opts = base_options;
                            let r = step.acceptance_radius_m.clamp(0.05, 5.0);
                            opts.terminal_goal_tolerance_m = r;
                            opts.terminal_goal_xy_tolerance_m = r;
                            let goal = LtMlsPose {
                                point: LtMlsPoint {
                                    x: step.xyz[0],
                                    y: step.xyz[1],
                                    z: step.xyz[2],
                                },
                                yaw: step.yaw.unwrap_or(0.0),
                                has_yaw: u8::from(step.yaw.is_some()),
                            };
                            let req = MlsPlanRequest {
                                start: cur,
                                goal,
                                options: opts,
                                temporary_overlay: temporary_overlay.clone(),
                            };
                            let leg_res = match terrain_semantics {
                                Some((ref sem, ref params)) if !sem.is_empty() => {
                                    let cost_scale = |xyz: [f64; 3]| {
                                        sem.hazard_footprint_cost_at_surface(xyz, params) as f32
                                    };
                                    session.run_with_cost_scale(
                                        &map_path,
                                        &identity,
                                        &req,
                                        &blocked_aabbs,
                                        Some(&cost_scale),
                                        || cancel.load(AtomicOrdering::Relaxed),
                                    )
                                }
                                _ => session.run(&map_path, &identity, &req, &blocked_aabbs, || {
                                    cancel.load(AtomicOrdering::Relaxed)
                                }),
                            };
                            match leg_res {
                                Ok(pr) if pr.ok && pr.reached_goal && !pr.path.is_empty() => {
                                    let raw_pts: Vec<[f64; 3]> = pr
                                        .path
                                        .iter()
                                        .map(|p| [p.point.x, p.point.y, p.point.z])
                                        .collect();
                                    let leg_pts = densify_leg_points(&raw_pts, 0.50);
                                    let skip_first = stitched.last().is_some_and(|prev| {
                                        let first = leg_pts[0];
                                        (prev[0] - first[0]).hypot(prev[1] - first[1]) < 0.03
                                            && (prev[2] - first[2]).abs() < 0.03
                                    });
                                    let slice = if skip_first && leg_pts.len() > 1 {
                                        &leg_pts[1..]
                                    } else {
                                        &leg_pts[..]
                                    };
                                    stitched.extend_from_slice(slice);
                                    let snapped = *stitched.last().unwrap_or(&step.xyz);
                                    milestones.push(ChainMilestone {
                                        step: step.clone(),
                                        path_index: stitched.len().saturating_sub(1),
                                        snapped_xyz: snapped,
                                    });
                                    cur = LtMlsPose {
                                        point: LtMlsPoint {
                                            x: snapped[0],
                                            y: snapped[1],
                                            z: snapped[2],
                                        },
                                        yaw: step.yaw.unwrap_or(cur.yaw),
                                        has_yaw: u8::from(step.yaw.is_some()),
                                    };
                                }
                                Ok(pr) => {
                                    let reason = if !pr.failure_reason.is_empty() {
                                        pr.failure_reason
                                    } else if pr.ok && !pr.reached_goal {
                                        "goal_unreachable".to_owned()
                                    } else {
                                        "plan_failed".to_owned()
                                    };
                                    if can_skip && !step.is_home && idx + 1 < chunk.len() {
                                        skipped.push(step.clone());
                                        continue;
                                    }
                                    if milestones.is_empty() {
                                        fail_reason = Some(reason);
                                    }
                                    break;
                                }
                                Err(e) => {
                                    if can_skip && !step.is_home && idx + 1 < chunk.len() {
                                        skipped.push(step.clone());
                                        continue;
                                    }
                                    if milestones.is_empty() {
                                        fail_reason = Some(e.0);
                                    }
                                    break;
                                }
                            }
                        }
                        let result = if let Some(err) = fail_reason {
                            Err(err)
                        } else if stitched.is_empty() || milestones.is_empty() {
                            Err("empty_chain_path".to_owned())
                        } else {
                            Ok(ChainPlanOutcome {
                                path: stitched,
                                milestones,
                                skipped,
                                elapsed_ms: t0.elapsed().as_secs_f64() * 1e3,
                            })
                        };
                        let _ = rep_tx.send(PlanWorkerReply::ChainPlanned {
                            goal_epoch,
                            task_id,
                            request_id,
                            result,
                        });
                    }
                    PlanWorkerJob::PlanMultiQuery {
                        request_id,
                        map_path,
                        identity,
                        start,
                        waypoints,
                        optimize_order,
                        closed_loop,
                        options,
                        no_go,
                        live_obstacles,
                        terrain_semantics,
                    } => {
                        sync_cache_dir(&map_path);
                        let _ = session.prepare(&map_path, &identity, &options, || false);
                        let mut blocked_aabbs = no_go;
                        append_live_obstacles(
                            &session,
                            &identity,
                            start,
                            &options,
                            &live_obstacles,
                            &mut blocked_aabbs,
                        );
                        let t0 = std::time::Instant::now();
                        let start_xyz = [start.point.x, start.point.y, start.point.z];
                        let order: Vec<usize> = if optimize_order && waypoints.len() >= 2 {
                            optimize_waypoint_order(start_xyz, &waypoints, closed_loop)
                        } else {
                            (0..waypoints.len()).collect()
                        };
                        let mut targets: Vec<[f64; 3]> =
                            order.iter().map(|&i| waypoints[i]).collect();
                        if closed_loop && !targets.is_empty() {
                            targets.push(start_xyz);
                        }
                        let mut cur = start;
                        let mut stitched: Vec<[f64; 3]> = Vec::new();
                        let mut legs: Vec<msg::MultiPlanLeg> = Vec::with_capacity(targets.len());
                        let mut all_feasible = !targets.is_empty();
                        let mut start_valid = true;
                        let mut first_fail_reason = String::new();
                        let mut total_distance_m = 0.0;

                        for (leg_idx, tgt) in targets.iter().enumerate() {
                            let goal = LtMlsPose {
                                point: LtMlsPoint {
                                    x: tgt[0],
                                    y: tgt[1],
                                    z: tgt[2],
                                },
                                yaw: 0.0,
                                has_yaw: 0,
                            };
                            let req = MlsPlanRequest {
                                start: cur,
                                goal,
                                options,
                                temporary_overlay: TemporaryOverlay::default(),
                            };
                            let leg_res = match terrain_semantics {
                                Some((ref sem, ref params)) if !sem.is_empty() => {
                                    let cost_scale = |xyz: [f64; 3]| {
                                        sem.hazard_footprint_cost_at_surface(xyz, params) as f32
                                    };
                                    session.run_with_cost_scale(
                                        &map_path,
                                        &identity,
                                        &req,
                                        &blocked_aabbs,
                                        Some(&cost_scale),
                                        || false,
                                    )
                                }
                                _ => session.run(&map_path, &identity, &req, &blocked_aabbs, || {
                                    false
                                }),
                            };
                            match leg_res {
                                Ok(pr) => {
                                    if leg_idx == 0 {
                                        start_valid = pr.meta.endpoint_failure
                                            != lingtu_mls_core::planner::LT_MLS_ENDPOINT_FAIL_START_SNAP
                                            && pr.meta.start_raw_outside_bounds == 0;
                                    }
                                    let ok = pr.ok && pr.reached_goal && !pr.path.is_empty();
                                    if ok {
                                        let raw_pts: Vec<[f64; 3]> = pr
                                            .path
                                            .iter()
                                            .map(|p| [p.point.x, p.point.y, p.point.z])
                                            .collect();
                                        let leg_pts = densify_leg_points(&raw_pts, 0.50);
                                        let leg_dist: f64 = leg_pts
                                            .windows(2)
                                            .map(|w| {
                                                let dx = w[1][0] - w[0][0];
                                                let dy = w[1][1] - w[0][1];
                                                let dz = w[1][2] - w[0][2];
                                                (dx * dx + dy * dy + dz * dz).sqrt()
                                            })
                                            .sum();
                                        let skip_first = stitched.last().is_some_and(|prev| {
                                            let first = leg_pts[0];
                                            (prev[0] - first[0]).hypot(prev[1] - first[1]) < 0.03
                                                && (prev[2] - first[2]).abs() < 0.03
                                        });
                                        let slice = if skip_first && leg_pts.len() > 1 {
                                            &leg_pts[1..]
                                        } else {
                                            &leg_pts[..]
                                        };
                                        let start_i = stitched.len() as u32;
                                        stitched.extend_from_slice(slice);
                                        total_distance_m += leg_dist;
                                        legs.push(msg::MultiPlanLeg {
                                            leg_index: leg_idx as u32,
                                            feasible: true,
                                            reason: "ok".to_owned(),
                                            distance_m: leg_dist,
                                            path_start_index: start_i,
                                            path_count: slice.len() as u32,
                                        });
                                        let snapped = *stitched.last().unwrap_or(tgt);
                                        cur = LtMlsPose {
                                            point: LtMlsPoint {
                                                x: snapped[0],
                                                y: snapped[1],
                                                z: snapped[2],
                                            },
                                            yaw: 0.0,
                                            has_yaw: 0,
                                        };
                                    } else {
                                        all_feasible = false;
                                        let reason = if !pr.failure_reason.is_empty() {
                                            pr.failure_reason
                                        } else if pr.ok && !pr.reached_goal {
                                            "goal_unreachable".to_owned()
                                        } else {
                                            "empty_path".to_owned()
                                        };
                                        if first_fail_reason.is_empty() {
                                            first_fail_reason = format!("leg_{leg_idx}:{reason}");
                                        }
                                        legs.push(msg::MultiPlanLeg {
                                            leg_index: leg_idx as u32,
                                            feasible: false,
                                            reason,
                                            distance_m: 0.0,
                                            path_start_index: stitched.len() as u32,
                                            path_count: 0,
                                        });
                                        cur = goal;
                                    }
                                }
                                Err(e) => {
                                    all_feasible = false;
                                    if leg_idx == 0 {
                                        start_valid = false;
                                    }
                                    if first_fail_reason.is_empty() {
                                        first_fail_reason = format!("leg_{leg_idx}:{}", e.0);
                                    }
                                    legs.push(msg::MultiPlanLeg {
                                        leg_index: leg_idx as u32,
                                        feasible: false,
                                        reason: e.0,
                                        distance_m: 0.0,
                                        path_start_index: stitched.len() as u32,
                                        path_count: 0,
                                    });
                                    cur = goal;
                                }
                            }
                        }

                        let outcome = MultiQueryOutcome {
                            feasible: all_feasible,
                            start_valid,
                            reason: if all_feasible {
                                "ok".to_owned()
                            } else if first_fail_reason.is_empty() {
                                "empty_waypoints".to_owned()
                            } else {
                                first_fail_reason
                            },
                            elapsed_ms: t0.elapsed().as_secs_f64() * 1e3,
                            total_distance_m,
                            ordered_indices: order.into_iter().map(|i| i as u32).collect(),
                            legs,
                            path: stitched,
                        };
                        let _ = rep_tx.send(PlanWorkerReply::MultiQueryPlanned {
                            request_id,
                            start: start_xyz,
                            result: Ok(outcome),
                        });
                    }
                    PlanWorkerJob::Shutdown => break,
                }
            }
        });
        Self {
            tx: job_tx,
            rx: rep_rx,
            join: Some(join),
        }
    }

    pub fn submit(&self, job: PlanWorkerJob) -> Result<(), String> {
        self.tx
            .send(job)
            .map_err(|_| "planner worker disconnected".to_owned())
    }

    pub fn try_recv(&self) -> Option<PlanWorkerReply> {
        self.rx.try_recv().ok()
    }
}

impl Drop for GlobalPlanWorker {
    fn drop(&mut self) {
        let _ = self.tx.send(PlanWorkerJob::Shutdown);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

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
        self.local_map
            .meta()
            .generation
            .wrapping_add(self.depth_rev)
            .wrapping_add(self.glass.revision().rotate_left(17))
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
    pub(crate) robot_pos: [f64; 3],
    pub(crate) surface_cfg: LocalSurfaceConfig,
    pub(crate) classifier: &'a mut LocalSurfaceClassifier,
    pub(crate) scratch_raw_meas: &'a mut Vec<u8>,
    pub(crate) depth_points: &'a [[f64; 3]],
    pub(crate) glass_points: &'a [[f64; 3]],
    pub(crate) overlay_rev: u64,
}

// Check whether any occupied voxel or known-free ray exists strictly below `drop_z_max`
// (sub-ground void/cliff evidence distinguishing real 3D terrain drops from wall-only clouds).
fn has_subground_void_evidence(
    meta: LocalMapMeta,
    meas: &[u8],
    kf: &[u8],
    drop_z_max: f64,
) -> bool {
    if !drop_z_max.is_finite() || meta.resolution_m <= 0.0 || meta.size_z == 0 {
        return false;
    }
    let iz_raw = ((drop_z_max - meta.min_xyz[2]) / meta.resolution_m - 0.5).floor() as isize;
    if iz_raw < 0 {
        return false;
    }
    let plane = meta.size_x.saturating_mul(meta.size_y);
    let max_iz = (iz_raw as usize).min(meta.size_z - 1);
    let end_bit = (max_iz + 1).saturating_mul(plane);
    let full_bytes = end_bit >> 3;
    let rem_bits = end_bit & 7;
    let tail_mask = if rem_bits > 0 { (1u8 << rem_bits) - 1 } else { 0 };
    let slice_any = |bits: &[u8]| {
        let fb = full_bytes.min(bits.len());
        if bits[..fb].iter().any(|&b| b != 0) {
            return true;
        }
        tail_mask != 0 && fb < bits.len() && (bits[fb] & tail_mask) != 0
    };
    slice_any(meas) || slice_any(kf)
}

// Return whether the bitmaps include virtual overlays absent from LiDAR hit bounds.
#[allow(clippy::too_many_arguments)]
fn pack_local_map_with_overlays(
    local_map: &mut LocalObstacleMap,
    classifier: &mut LocalSurfaceClassifier,
    scratch_raw_meas: &mut Vec<u8>,
    surface_cfg: LocalSurfaceConfig,
    robot_pos: [f64; 3],
    depth_points: &[[f64; 3]],
    glass_points: &[[f64; 3]],
    inf: &mut [u8],
    meas: &mut [u8],
    sup: &mut Vec<u8>,
    obs: &mut Vec<u8>,
    kf: &mut Vec<u8>,
) -> bool {
    let meta = local_map.meta();
    local_map.pack_inflated(inf);
    local_map.pack_measured(meas);
    let has_overlay = !depth_points.is_empty() || !glass_points.is_empty();
    let has_layers = if meta.occupied_cells == 0 && depth_points.is_empty() && glass_points.is_empty() {
        sup.clear();
        obs.clear();
        kf.clear();
        false
    } else {
        if !depth_points.is_empty() {
            let _ = local_map.overlay_points(depth_points, inf, meas);
        }
        let req_bytes = meta
            .size_x
            .saturating_mul(meta.size_y)
            .saturating_mul(meta.size_z)
            .div_ceil(8);
        let can_classify = meta.size_x > 0
            && meta.size_y > 0
            && meta.size_z > 0
            && meta.size_z <= 128
            && meta.resolution_m.is_finite()
            && meta.resolution_m > 0.0
            && req_bytes > 0
            && meta.bitmap_bytes >= req_bytes
            && meas.len() >= meta.bitmap_bytes;
        if !can_classify {
            sup.clear();
            obs.clear();
            kf.clear();
            false
        } else {
            sup.resize(meta.bitmap_bytes, 0);
            obs.resize(meta.bitmap_bytes, 0);
            kf.resize(meta.bitmap_bytes, 0);
            local_map.pack_known_free(kf);
            let ok = classifier.classify(
                meta.size_x,
                meta.size_y,
                meta.size_z,
                meta.resolution_m,
                meta.min_xyz,
                meas,
                kf,
                robot_pos,
                surface_cfg,
                sup,
                obs,
            );
            if ok {
                true
            } else if has_subground_void_evidence(
                meta,
                meas,
                kf,
                robot_pos[2] - surface_cfg.support_height_m - 0.15,
            ) {
                sup.fill(0);
                obs.copy_from_slice(&meas[..meta.bitmap_bytes]);
                true
            } else {
                sup.clear();
                obs.clear();
                kf.clear();
                false
            }
        }
    };
    if !glass_points.is_empty() {
        if has_layers {
            scratch_raw_meas.resize(meas.len(), 0);
            scratch_raw_meas.copy_from_slice(meas);
        }
        let _ = local_map.overlay_points(glass_points, inf, meas);
        if has_layers {
            for i in 0..meas.len().min(obs.len()).min(sup.len()) {
                let added = meas[i] & !scratch_raw_meas[i];
                obs[i] |= added;
                sup[i] &= !added;
            }
        }
    }
    has_overlay
}

fn make_grid_view<'a>(
    grid: &'a ScanGrid,
    inf: &'a [u8],
    meas: &'a [u8],
    sup: &'a [u8],
    obs: &'a [u8],
    kf: &'a [u8],
    sup_cols: &'a [u128],
    obs_cols: &'a [u128],
) -> ScanGridView<'a> {
    let view = grid.view(ScanBitmaps {
        inflated: inf,
        measured: meas,
    });
    if sup.is_empty() || obs.is_empty() {
        view
    } else {
        view.with_surface_layers(sup, obs, kf)
            .with_surface_layer_cols(sup_cols, obs_cols)
    }
}

pub(crate) struct SceneGridCache {
    pub(crate) check_obstacle: bool,
    pub(crate) cylinder_radius_m: f64,
    pub(crate) cylinder_offset_m: f64,
    turn_half_extents_m: Option<[f64; 2]>,
    body_profile: BodyProfile3d,
    pub(crate) clearance_below_m: f64,
    pub(crate) clearance_above_m: f64,
    pub(crate) heading_align_rad: f64,
    pub(crate) max_yaw_rate_rad_s: f64,
    pub(crate) inflated_bits: Arc<Vec<u8>>,
    pub(crate) measured_bits: Arc<Vec<u8>>,
    pub(crate) support_bits: Arc<Vec<u8>>,
    pub(crate) obstacle_bits: Arc<Vec<u8>>,
    pub(crate) known_free_bits: Arc<Vec<u8>>,
    pub(crate) support_z_cols: Arc<Vec<u128>>,
    pub(crate) obstacle_z_cols: Arc<Vec<u128>>,
    pub(crate) predictions: Vec<LtScanPrediction>,
    pub(crate) last_motion_stamp_s: f64,
    pub(crate) last_prediction_mono_s: f64,
    pub(crate) cached_grid: Option<ScanGrid>,
    pub(crate) dyn_astar: DynAStar,
    pub(crate) last_map_gen: u64,
    pub(crate) last_geofence_rev: u64,
    pub(crate) last_overlay_rev: u64,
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
            turn_half_extents_m: cfg.turn_half_extents_m,
            body_profile: cfg.body_profile_3d(),
            clearance_below_m: cfg.collision_clearance_below_m,
            clearance_above_m: cfg.collision_clearance_above_m,
            heading_align_rad: cfg.heading_align_enter_rad,
            max_yaw_rate_rad_s: cfg.max_yaw_rate_rad_s,
            inflated_bits: Arc::new(vec![0u8; init_bitmap_bytes]),
            measured_bits: Arc::new(vec![0u8; init_bitmap_bytes]),
            support_bits: Arc::new(Vec::new()),
            obstacle_bits: Arc::new(Vec::new()),
            known_free_bits: Arc::new(Vec::new()),
            support_z_cols: Arc::new(Vec::new()),
            obstacle_z_cols: Arc::new(Vec::new()),
            predictions: Vec::new(),
            last_motion_stamp_s: -1.0,
            last_prediction_mono_s: -10.0,
            cached_grid: None,
            dyn_astar,
            last_map_gen: u64::MAX,
            last_geofence_rev: u64::MAX,
            last_overlay_rev: u64::MAX,
        }
    }

    pub(crate) fn clear_buffers(&mut self, bitmap_bytes: usize) {
        self.predictions.clear();
        self.last_prediction_mono_s = -10.0;
        for bits in [&mut self.inflated_bits, &mut self.measured_bits] {
            let buf = Arc::make_mut(bits);
            buf.clear();
            buf.resize(bitmap_bytes, 0);
        }
        for bits in [
            &mut self.support_bits,
            &mut self.obstacle_bits,
            &mut self.known_free_bits,
        ] {
            Arc::make_mut(bits).clear();
        }
        Arc::make_mut(&mut self.support_z_cols).clear();
        Arc::make_mut(&mut self.obstacle_z_cols).clear();
        self.cached_grid = None;
        self.last_map_gen = u64::MAX;
        self.last_geofence_rev = u64::MAX;
        self.last_overlay_rev = u64::MAX;
    }

    pub(crate) fn view_grid<'a>(&'a self, grid: &'a ScanGrid) -> ScanGridView<'a> {
        make_grid_view(
            grid,
            self.inflated_bits.as_slice(),
            self.measured_bits.as_slice(),
            self.support_bits.as_slice(),
            self.obstacle_bits.as_slice(),
            self.known_free_bits.as_slice(),
            self.support_z_cols.as_slice(),
            self.obstacle_z_cols.as_slice(),
        )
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
        let gf_rev = geofence.no_go_revision();
        let overlay_rev = pack_source.as_ref().map_or(self.last_overlay_rev, |s| s.overlay_rev);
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
            && self.last_overlay_rev == overlay_rev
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
            let sup = Arc::make_mut(&mut self.support_bits);
            let obs = Arc::make_mut(&mut self.obstacle_bits);
            let kf = Arc::make_mut(&mut self.known_free_bits);
            inf.resize(meta.bitmap_bytes, 0);
            meas.resize(meta.bitmap_bytes, 0);
            let _ = pack_local_map_with_overlays(
                src.local_map,
                src.classifier,
                src.scratch_raw_meas,
                src.surface_cfg,
                src.robot_pos,
                src.depth_points,
                src.glass_points,
                inf,
                meas,
                sup,
                obs,
                kf,
            );
            let sup_cols = Arc::make_mut(&mut self.support_z_cols);
            let obs_cols = Arc::make_mut(&mut self.obstacle_z_cols);
            build_z_cols_u128(sup, meta.size_x, meta.size_y, meta.size_z, sup_cols);
            build_z_cols_u128(obs, meta.size_x, meta.size_y, meta.size_z, obs_cols);
        }

        let scan_cfg = make_scan_grid_cfg(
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
            geofence.scan_no_go_boxes(),
            active_preds.to_vec(),
        )
        .with_turn_box(self.turn_half_extents_m)
        .with_body_profile(self.body_profile);
        self.cached_grid = Some(grid);
        self.last_map_gen = meta.generation;
        self.last_geofence_rev = gf_rev;
        self.last_overlay_rev = overlay_rev;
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
        let view = self.cached_grid.as_ref().map(|g| self.view_grid(g));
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
        let support_height_m = self.body_profile.support_height_m;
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
                    let seg_xy = (wp[0] - prev[0]).hypot(wp[1] - prev[1]);
                    let seg_z = (wp[2] - prev[2]).abs();
                    if seg_z > seg_xy + 0.25 {
                        return true;
                    }
                    let seg_3d = seg_xy.hypot(seg_z);
                    if seg_3d > 1e-4 {
                        let yaw = if seg_xy > 1e-4 {
                            (wp[1] - prev[1]).atan2(wp[0] - prev[0])
                        } else {
                            robot_yaw
                        };
                        let end = if accum + seg_3d > lookahead_m {
                            let frac = ((lookahead_m - accum) / seg_3d).clamp(0.0, 1.0);
                            [
                                prev[0] + frac * (wp[0] - prev[0]),
                                prev[1] + frac * (wp[1] - prev[1]),
                                prev[2] + frac * (wp[2] - prev[2]),
                            ]
                        } else {
                            wp
                        };
                        let end_xy = (end[0] - prev[0]).hypot(end[1] - prev[1]);
                        let seg_pitch = if end_xy > 1e-4 {
                            (end[2] - prev[2]).atan2(end_xy)
                        } else {
                            0.0
                        };
                        let has_layers =
                            g.has_surface_layers() && g.grid.body_profile().is_some();
                        let mut seg_blocked = false;
                        let mut left_grid = false;
                        let is_sloped = end_xy > 1e-4 && (end[2] - prev[2]).abs() > 0.04;
                        if has_layers {
                            let samples = (end_xy / 0.10).ceil().max(1.0) as usize;
                            for i in 0..=samples {
                                let t = i as f64 / samples as f64;
                                let p = [
                                    prev[0] + t * (end[0] - prev[0]),
                                    prev[1] + t * (end[1] - prev[1]),
                                    prev[2] + t * (end[2] - prev[2]),
                                ];
                                let sup_q = g.query_4wheel_support_pitched(
                                    [p[0], p[1]],
                                    yaw,
                                    p[2],
                                    seg_pitch,
                                );
                                let (pz, pp, pr) = match sup_q {
                                    SupportQuery::Supported(sp) => (sp.base_z, sp.pitch, sp.roll),
                                    _ => (p[2], seg_pitch, 0.0),
                                };
                                let occ =
                                    g.full_body_occupancy_3d([p[0], p[1], pz], yaw, pp, pr);
                                if occ < 0 {
                                    left_grid = true;
                                    break;
                                }
                                // Synthetic sloped straight-line previews interpolate Z above flat
                                // approach floor; check classified obstacle_bits on sloped spans
                                // while keeping strict drop-off veto on flat spans.
                                if occ > 0 || (!is_sloped && matches!(sup_q, SupportQuery::Blocked))
                                {
                                    seg_blocked = true;
                                    break;
                                }
                            }
                        } else if end_xy > 1e-4
                            && (end[2] - prev[2]).abs() > 0.04
                            && support_height_m > 0.05
                        {
                            let samples = (end_xy / 0.10).ceil().max(1.0) as usize;
                            for i in 0..=samples {
                                let t = i as f64 / samples as f64;
                                let p = [
                                    prev[0] + t * (end[0] - prev[0]),
                                    prev[1] + t * (end[1] - prev[1]),
                                    prev[2] + t * (end[2] - prev[2]),
                                ];
                                let occ = g.surface_cylinder_occupancy_pitched(
                                    p,
                                    yaw,
                                    seg_pitch,
                                    support_height_m,
                                );
                                if occ > 0 {
                                    seg_blocked = true;
                                    break;
                                }
                                // Out-of-bounds (`-1`) means the path leaves the local rolling
                                // 3D box (e.g. a mapless uphill ramp goal); stop lookahead and
                                // let the robot advance and scan it as it climbs.
                                if occ < 0 {
                                    left_grid = true;
                                    break;
                                }
                            }
                        } else {
                            let occ = g.inflate_occupancy_segment(prev, yaw, end, yaw);
                            if occ > 0 {
                                seg_blocked = true;
                            } else if occ < 0 {
                                left_grid = true;
                            }
                        }
                        if seg_blocked
                            || (include_predictions
                                && g.prediction_intersects_surface(
                                    prev,
                                    yaw,
                                    end,
                                    yaw,
                                    seg_pitch,
                                    support_height_m,
                                ))
                        {
                            return true;
                        }
                        if left_grid {
                            break;
                        }
                        accum += seg_3d;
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
        // Cap 50 Hz teleop carrot A* deterministically so dead-ends never stall a tick.
        self.plan_local_detour_with_budget(
            meta,
            pack_source,
            robot_pos,
            robot_yaw,
            target,
            geofence,
            include_predictions,
            mono_s,
            280,
            0.005,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn plan_local_detour_with_budget(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
        include_predictions: bool,
        mono_s: f64,
        max_expansions: i32,
        timeout_s: f64,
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
        let use_predictions = include_predictions
            && !self.predictions.is_empty()
            && (mono_s - self.last_prediction_mono_s).max(0.0) <= DYNAMIC_PREDICTION_HORIZON_S;
        let step_size = if use_predictions {
            (meta.resolution_m * 2.0).max(0.10)
        } else {
            (meta.resolution_m * 3.0).clamp(0.15, 0.20)
        };
        let grid_ref = self.cached_grid.as_ref()?;
        let view = make_grid_view(
            grid_ref,
            self.inflated_bits.as_slice(),
            self.measured_bits.as_slice(),
            self.support_bits.as_slice(),
            self.obstacle_bits.as_slice(),
            self.known_free_bits.as_slice(),
            self.support_z_cols.as_slice(),
            self.obstacle_z_cols.as_slice(),
        );
        let support_h = self.body_profile.support_height_m;
        let stair_slope = (target[2] - robot_pos[2]).abs() > 0.10 && support_h > 0.05;
        let slope_pitch = if stair_slope {
            (target[2] - robot_pos[2]).atan2(dist.max(1e-4))
        } else {
            0.0
        };
        // Fast fine-step straight-through 3D sweep for narrow doorways: preserves the full
        // 70 cm body envelope while avoiding coarse A* grid quantization loops when a direct
        // aligned entry is collision-free.
        if !stair_slope && dist <= 3.50 {
            let line_yaw = (target[1] - robot_pos[1]).atan2(target[0] - robot_pos[0]);
            if normalize_angle(line_yaw - robot_yaw).abs() <= 0.65 {
                let fine_step = meta.resolution_m.clamp(0.05, 0.08);
                let n_steps = ((dist / fine_step).ceil() as usize).max(2);
                let has_layers = view.has_surface_layers() && view.grid.body_profile().is_some();
                let mut direct_ok = true;
                let mut cur_z = robot_pos[2];
                for i in 1..=n_steps {
                    let frac = i as f64 / n_steps as f64;
                    let p = [
                        robot_pos[0] + frac * (target[0] - robot_pos[0]),
                        robot_pos[1] + frac * (target[1] - robot_pos[1]),
                        cur_z,
                    ];
                    let blocked = if has_layers {
                        match view.query_4wheel_support_pitched([p[0], p[1]], line_yaw, cur_z, 0.0)
                        {
                            SupportQuery::Supported(sp) => {
                                cur_z = sp.base_z;
                                view.full_body_occupancy_3d(
                                    [p[0], p[1], sp.base_z],
                                    line_yaw,
                                    sp.pitch,
                                    sp.roll,
                                ) != 0
                            }
                            SupportQuery::Unobserved | SupportQuery::Blocked => true,
                        }
                    } else {
                        view.cylinder_occupancy(p, line_yaw) != 0
                    };
                    if blocked
                        || (use_predictions && view.prediction_intersects(p, line_yaw, p, line_yaw))
                    {
                        direct_ok = false;
                        break;
                    }
                }
                if direct_ok {
                    let n_wp = ((dist / 0.30).ceil() as usize).max(2);
                    let mut out = Vec::with_capacity(n_wp + 1);
                    for i in 0..=n_wp {
                        let frac = i as f64 / n_wp as f64;
                        out.push([
                            robot_pos[0] + frac * (target[0] - robot_pos[0]),
                            robot_pos[1] + frac * (target[1] - robot_pos[1]),
                            robot_pos[2] + frac * (target[2] - robot_pos[2]),
                        ]);
                    }
                    return Some(out);
                }
            }
        }
        let has_layers = view.has_surface_layers() && view.grid.body_profile().is_some();
        let status = if use_predictions || stair_slope || has_layers {
            self.dyn_astar.search_fn_with_budget(
                step_size,
                robot_pos,
                target,
                max_expansions,
                timeout_s,
                |p, yaw| {
                    let occ = if has_layers {
                        match view.query_4wheel_support_pitched([p[0], p[1]], yaw, p[2], slope_pitch)
                        {
                            SupportQuery::Supported(sp) => view.full_body_occupancy_3d(
                                [p[0], p[1], sp.base_z],
                                yaw,
                                sp.pitch,
                                sp.roll,
                            ),
                            SupportQuery::Unobserved | SupportQuery::Blocked if stair_slope => {
                                view.full_body_occupancy_3d(p, yaw, slope_pitch, 0.0)
                            }
                            SupportQuery::Unobserved | SupportQuery::Blocked => 1,
                        }
                    } else if stair_slope {
                        view.surface_cylinder_occupancy_pitched(p, yaw, slope_pitch, support_h)
                    } else {
                        view.cylinder_occupancy(p, yaw)
                    };
                    if occ != 0 {
                        occ
                    } else if use_predictions
                        && if stair_slope {
                            view.prediction_intersects_surface(
                                p,
                                yaw,
                                p,
                                yaw,
                                slope_pitch,
                                support_h,
                            )
                        } else {
                            view.prediction_intersects(p, yaw, p, yaw)
                        }
                    {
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
                max_expansions,
                timeout_s,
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
        let raw_end = *raw.last().unwrap();
        let target_occ = if has_layers {
            match view.query_4wheel_support_pitched(
                [target[0], target[1]],
                robot_yaw,
                target[2],
                slope_pitch,
            ) {
                SupportQuery::Supported(sp) => view.full_body_occupancy_3d(
                    [target[0], target[1], sp.base_z],
                    robot_yaw,
                    sp.pitch,
                    sp.roll,
                ),
                SupportQuery::Unobserved | SupportQuery::Blocked if stair_slope => {
                    view.full_body_occupancy_3d(target, robot_yaw, slope_pitch, 0.0)
                }
                SupportQuery::Unobserved | SupportQuery::Blocked => 1,
            }
        } else if stair_slope {
            view.surface_cylinder_occupancy_pitched(target, robot_yaw, slope_pitch, support_h)
        } else {
            view.cylinder_occupancy(target, robot_yaw)
        };
        let target_dyn = use_predictions
            && if stair_slope {
                view.prediction_intersects_surface(
                    target,
                    robot_yaw,
                    target,
                    robot_yaw,
                    slope_pitch,
                    support_h,
                )
            } else {
                view.prediction_intersects(target, robot_yaw, target, robot_yaw)
            };
        let target_clear = target_occ == 0 && !target_dyn;
        let final_pt = if target_clear { target } else { raw_end };
        if out
            .last()
            .is_none_or(|p| (p[0] - final_pt[0]).hypot(p[1] - final_pt[1]) > 0.08)
        {
            out.push(final_pt);
        }
        Some(out)
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn evaluate_safety_pitched(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        input: &LtNavFinalEvalInput,
        geofence: &GeofenceStore,
        enforce_autonomy_braking: bool,
        mono_s: f64,
        pose_pitch: f64,
        support_height_m: f64,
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
        let view = self.cached_grid.as_ref().map(|g| self.view_grid(g));
        let eff_pitch = if input.has_pose != 0 {
            view.as_ref().map_or(pose_pitch, |g| {
                estimate_cmd_stair_pitch(
                    g,
                    input.pose_pos,
                    input.pose_yaw,
                    input.command,
                    input.measured,
                    pose_pitch,
                    support_height_m,
                )
            })
        } else {
            pose_pitch
        };
        let mut decision = evaluate_final_safety_with_grid_pitched(
            input,
            view.as_ref(),
            eff_pitch,
            support_height_m,
        );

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
                // Use 0.15 s reaction for static autonomy braking (decoupled from RC deadman);
                // keep full prediction lookahead when dynamic actors are active, and ignore
                // sub-6 cm/s standing quadruped leg sway (matching control.rs:1012).
                let reaction = if !self.predictions.is_empty() {
                    input.params.teleop_cmd_max_age_s.max(tick_dt)
                } else {
                    (2.0 * tick_dt).max(0.15)
                };
                let decel = input
                    .params
                    .smoother_x_decel
                    .min(input.params.smoother_y_decel)
                    .max(0.5);
                let yaw_decel = input.yaw_decel.max(1.0);
                let measured_non_finite = !input.measured.vx.is_finite()
                    || !input.measured.vy.is_finite()
                    || !input.measured.wz.is_finite();
                let measured_blocked = input.measured_velocity_valid != 0
                    && (measured_non_finite
                        || ((linear_speed(input.measured) > 0.06 || input.measured.wz.abs() > 0.08)
                            && g.braking_occupancy_pitched(
                                input.pose_pos,
                                input.pose_yaw,
                                eff_pitch,
                                support_height_m,
                                input.measured.vx,
                                input.measured.vy,
                                input.measured.wz,
                                reaction,
                                decel,
                                yaw_decel,
                            ) != 0));
                if measured_blocked {
                    apply_braking_scale(&mut decision, true, 0.0);
                } else if linear_speed(decision.cmd) > 1e-6 || decision.cmd.wz.abs() > 1e-6 {
                    let scale = g.braking_scale_pitched(
                        input.pose_pos,
                        input.pose_yaw,
                        eff_pitch,
                        support_height_m,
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
                                let stair_blocked = eff_pitch.abs() > 0.08
                                    || (support_height_m > 0.05 && input.has_pose != 0 && {
                                        let move_heading = input.pose_yaw
                                            + decision.cmd.vy.atan2(decision.cmd.vx);
                                        if g.has_surface_layers() {
                                            g.rising_tread_ahead(
                                                input.pose_pos,
                                                move_heading,
                                                eff_pitch,
                                                0.80,
                                            )
                                            .is_some()
                                        } else {
                                            g.stair_entry_pitch(
                                                input.pose_pos,
                                                move_heading,
                                                support_height_m,
                                            )
                                            .abs()
                                                > 0.08
                                        }
                                    });
                                if !stair_blocked && decision.cmd.wz.abs() > 0.05 {
                                    let turn_scale = g.braking_scale_pitched(
                                        input.pose_pos,
                                        input.pose_yaw,
                                        eff_pitch,
                                        support_height_m,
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

struct CloudIngestJob {
    sensor_origin: [f64; 3],
    cloud: msg::PointCloud2,
    map_body: Option<RigidTransform>,
    map_odom: Option<RigidTransform>,
    now_s: f64,
    sensor_now_s: Option<f64>,
    mono_s: f64,
    refine_hits: bool,
}

struct GlassObsJob {
    payload: Vec<u8>,
    fallback_intr: Option<DepthIntrinsics>,
    map_body: RigidTransform,
    mono_s: f64,
}

struct SyncPlanColumnsRequest {
    sensor_origin: [f64; 3],
    ground_z: f64,
    want_clear: bool,
    want_live: bool,
    reply: SyncSender<(Vec<[f64; 4]>, Vec<ObservedClearColumn>)>,
}

struct DepthIngestJob {
    frame: DepthFrame,
    intr: Option<DepthIntrinsics>,
    map_body: Option<RigidTransform>,
    feed_occupancy: bool,
    mono_s: f64,
}

struct SceneWorkerInput {
    shutdown: bool,
    clear_epoch: u64,
    init_pos: Option<[f64; 3]>,
    latest_cloud: Option<CloudIngestJob>,
    latest_depth: Option<DepthIngestJob>,
    latest_glass: Option<GlassObsJob>,
    prune_depth_mono_s: Option<f64>,
    want_clear_columns: bool,
    clear_sensor_origin: [f64; 3],
    clear_ground_z: f64,
    sync_plan_req: Option<SyncPlanColumnsRequest>,
}

struct LiveSceneSnapshot {
    reset_epoch: u64,
    geom_gen: u64,
    hit_bounds: Option<Arc<NavTerrain>>,
    meta: LocalMapMeta,
    cloud_count: u64,
    last_cloud_mono_s: Option<f64>,
    dynamic_cluster_count: usize,
    glass_segments: usize,
    predictions: Vec<LtScanPrediction>,
    last_prediction_mono_s: f64,
    inflated_bits: Arc<Vec<u8>>,
    measured_bits: Arc<Vec<u8>>,
    support_bits: Arc<Vec<u8>>,
    obstacle_bits: Arc<Vec<u8>>,
    known_free_bits: Arc<Vec<u8>>,
    support_z_cols: Arc<Vec<u128>>,
    obstacle_z_cols: Arc<Vec<u128>>,
    debug_points: Option<Vec<[f32; 4]>>,
}

struct SceneWorkerOutput {
    latest_snap: Option<LiveSceneSnapshot>,
    latest_depth_stats: Option<(u64, DepthStats)>,
    pending_clear_cols: Option<(u64, Vec<ObservedClearColumn>)>,
    recycle_bins: Vec<Vec<u8>>,
    recycle_col_bins: Vec<Vec<u128>>,
}

/// Asynchronous wrapper around `ObstacleScene3D` that keeps 3D LiDAR ingestion,
/// `MotionLayer` clustering, and bitmap packing off the control loop.
pub struct AsyncObstacleScene {
    request_hit_bounds: bool,
    hit_bounds: Option<Arc<NavTerrain>>,
    input: Arc<(Mutex<SceneWorkerInput>, Condvar)>,
    output: Arc<Mutex<SceneWorkerOutput>>,
    join: Option<JoinHandle<()>>,
    reset_epoch: u64,
    snapshot_gen: u64,
    last_snap_geom_gen: u64,
    initialized: bool,
    meta: LocalMapMeta,
    cloud_count: u64,
    last_cloud_mono_s: Option<f64>,
    dynamic_cluster_count: usize,
    glass_segments: usize,
    live_obstacle_cols: Vec<[f64; 4]>,
    pending_clear_cols: Vec<ObservedClearColumn>,
    debug_points: Vec<[f32; 4]>,
    depth_stats: DepthStats,
    depth_ttl_s: f64,
    pub(super) grid: SceneGridCache,
}

fn run_scene_worker(
    mut worker_scene: ObstacleScene3D,
    input_bg: Arc<(Mutex<SceneWorkerInput>, Condvar)>,
    output_bg: Arc<Mutex<SceneWorkerOutput>>,
    debug_points_limit: usize,
) {
    let mut worker_clear_epoch = 0u64;
    let mut last_debug_sample_at: Option<std::time::Instant> = None;
    let mut last_obs_bits: Option<Arc<Vec<u8>>> = None;
    loop {
        let (
            clear_ep,
            init_pos,
            cloud_job,
            depth_job,
            glass_job,
            prune_depth_mono_s,
            want_clear,
            clear_origin,
            clear_ground_z,
            sync_req,
        ) = {
            let (lock, cvar) = &*input_bg;
            let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
            while !slot.shutdown
                && slot.clear_epoch == worker_clear_epoch
                && slot.init_pos.is_none()
                && slot.latest_cloud.is_none()
                && slot.latest_depth.is_none()
                && slot.latest_glass.is_none()
                && slot.prune_depth_mono_s.is_none()
                && !slot.want_clear_columns
                && slot.sync_plan_req.is_none()
            {
                slot = cvar.wait(slot).unwrap_or_else(|e| e.into_inner());
            }
            if slot.shutdown {
                break;
            }
            let wc = std::mem::replace(&mut slot.want_clear_columns, false);
            (
                slot.clear_epoch,
                slot.init_pos.take(),
                slot.latest_cloud.take(),
                slot.latest_depth.take(),
                slot.latest_glass.take(),
                slot.prune_depth_mono_s.take(),
                wc,
                slot.clear_sensor_origin,
                slot.clear_ground_z,
                slot.sync_plan_req.take(),
            )
        };

        if clear_ep > worker_clear_epoch {
            worker_scene.clear();
            worker_clear_epoch = clear_ep;
            last_debug_sample_at = None;
            last_obs_bits = None;
        }
        if let Some(pos) = init_pos {
            worker_scene.ensure_initialized(pos);
        }
        let cloud_updated = cloud_job.is_some();
        let refine_hits = cloud_job.as_ref().is_some_and(|job| job.refine_hits);
        if let Some(job) = cloud_job {
            worker_scene.ingest_cloud_transformed_with_sensor_clock(
                job.sensor_origin,
                &job.cloud,
                job.map_body.as_ref(),
                job.map_odom.as_ref(),
                job.now_s,
                job.sensor_now_s,
                job.mono_s,
            );
        }
        let mut glass_changed = false;
        if let Some(job) = glass_job {
            glass_changed = worker_scene.ingest_glass_observation_json(
                &job.payload,
                job.fallback_intr,
                job.map_body,
                job.mono_s,
            );
        }
        let mut depth_touched = false;
        let mut depth_changed = false;
        if let Some(job) = depth_job {
            depth_touched |= job.feed_occupancy;
            depth_changed |= worker_scene.ingest_depth_frame_ex(
                &job.frame,
                job.intr.as_ref(),
                job.map_body.as_ref(),
                job.feed_occupancy,
                job.mono_s,
            );
        }
        if let Some(p_mono) = prune_depth_mono_s {
            depth_touched = true;
            depth_changed |= worker_scene.prune_depth(p_mono);
        }

        let want_snap = (cloud_updated
            || depth_changed
            || glass_changed
            || init_pos.is_some())
            && worker_scene.initialized;
        let epoch_current = !want_snap
            || input_bg.0.lock().unwrap_or_else(|e| e.into_inner()).clear_epoch
                == worker_clear_epoch;
        let snap = if want_snap && epoch_current {
            let meta = worker_scene.local_map.meta();
            let (mut inf, mut meas, mut sup, mut obs, mut kf, mut sup_cols, mut obs_cols) = {
                let mut out = output_bg.lock().unwrap_or_else(|e| e.into_inner());
                let mut take_buf = || {
                    let mut v = out.recycle_bins.pop().unwrap_or_default();
                    v.resize(meta.bitmap_bytes, 0);
                    v
                };
                let inf = take_buf();
                let meas = take_buf();
                let sup = out.recycle_bins.pop().unwrap_or_default();
                let obs = out.recycle_bins.pop().unwrap_or_default();
                let kf = out.recycle_bins.pop().unwrap_or_default();
                let sup_cols = out.recycle_col_bins.pop().unwrap_or_default();
                let obs_cols = out.recycle_col_bins.pop().unwrap_or_default();
                (inf, meas, sup, obs, kf, sup_cols, obs_cols)
            };
            let robot_pos = [
                worker_scene.last_robot_xy[0],
                worker_scene.last_robot_xy[1],
                worker_scene.last_robot_z,
            ];
            let glass_pts = worker_scene.glass.overlay_points(meta.resolution_m);
            let has_overlay = pack_local_map_with_overlays(
                &mut worker_scene.local_map,
                &mut worker_scene.classifier,
                &mut worker_scene.scratch_raw_meas,
                worker_scene.surface_cfg,
                robot_pos,
                worker_scene.depth_filter.confirmed_points(),
                glass_pts,
                &mut inf,
                &mut meas,
                &mut sup,
                &mut obs,
                &mut kf,
            );
            build_z_cols_u128(&sup, meta.size_x, meta.size_y, meta.size_z, &mut sup_cols);
            build_z_cols_u128(&obs, meta.size_x, meta.size_y, meta.size_z, &mut obs_cols);
            let debug_points = if debug_points_limit > 0
                && last_debug_sample_at
                    .is_none_or(|t| t.elapsed() >= Duration::from_millis(500))
            {
                last_debug_sample_at = Some(std::time::Instant::now());
                Some(worker_scene.sample_debug_obstacle_points(
                    worker_scene.last_sensor_origin,
                    debug_points_limit,
                ))
            } else {
                None
            };
            let obs_arc = Arc::new(obs);
            last_obs_bits = (!obs_arc.is_empty()).then(|| Arc::clone(&obs_arc));
            Some(LiveSceneSnapshot {
                reset_epoch: worker_clear_epoch,
                geom_gen: worker_scene.map_generation(),
                // A virtual obstacle can share a cell with a more distant
                // LiDAR hit. Never let the latter clear the former.
                hit_bounds: if refine_hits && !has_overlay {
                    worker_scene.local_map.build_terrain().map(Arc::new)
                } else {
                    None
                },
                meta,
                cloud_count: worker_scene.cloud_count,
                last_cloud_mono_s: worker_scene.last_cloud_mono_s,
                dynamic_cluster_count: worker_scene.dynamic_cluster_count,
                glass_segments: worker_scene.glass.confirmed_count(),
                predictions: worker_scene.grid.predictions.clone(),
                last_prediction_mono_s: worker_scene.grid.last_prediction_mono_s,
                inflated_bits: Arc::new(inf),
                measured_bits: Arc::new(meas),
                support_bits: Arc::new(sup),
                obstacle_bits: obs_arc,
                known_free_bits: Arc::new(kf),
                support_z_cols: Arc::new(sup_cols),
                obstacle_z_cols: Arc::new(obs_cols),
                debug_points,
            })
        } else {
            None
        };

        if let Some(req) = sync_req {
            let live = if req.want_live && worker_scene.cloud_count > 0 {
                worker_scene
                    .live_obstacle_columns_with_mask(last_obs_bits.as_deref().map(Vec::as_slice))
            } else {
                Vec::new()
            };
            let clear = if req.want_clear && worker_scene.cloud_count > 0 {
                worker_scene.extract_observed_clear_columns(req.sensor_origin, req.ground_z)
            } else {
                Vec::new()
            };
            let _ = req.reply.try_send((live, clear));
        }

        let depth_stats_out = (depth_touched || cloud_updated).then(|| worker_scene.depth_stats());
        let clear_cols = if want_clear && worker_scene.cloud_count > 0 {
            let cols = worker_scene.extract_observed_clear_columns(clear_origin, clear_ground_z);
            (!cols.is_empty()).then_some(cols)
        } else {
            None
        };

        if snap.is_some() || depth_stats_out.is_some() || clear_cols.is_some() {
            let latest_clear_epoch =
                input_bg.0.lock().unwrap_or_else(|e| e.into_inner()).clear_epoch;
            if latest_clear_epoch == worker_clear_epoch {
                let mut out = output_bg.lock().unwrap_or_else(|e| e.into_inner());
                if let Some(s) = snap {
                    if let Some(old) = out.latest_snap.replace(s) {
                        for bits in [
                            old.inflated_bits,
                            old.measured_bits,
                            old.support_bits,
                            old.obstacle_bits,
                            old.known_free_bits,
                        ] {
                            if let Ok(v) = Arc::try_unwrap(bits) {
                                if out.recycle_bins.len() < 10 {
                                    out.recycle_bins.push(v);
                                }
                            }
                        }
                        for cols in [old.support_z_cols, old.obstacle_z_cols] {
                            if let Ok(v) = Arc::try_unwrap(cols) {
                                if out.recycle_col_bins.len() < 6 {
                                    out.recycle_col_bins.push(v);
                                }
                            }
                        }
                    }
                }
                if let Some(ds) = depth_stats_out {
                    out.latest_depth_stats = Some((worker_clear_epoch, ds));
                }
                if let Some(cols) = clear_cols {
                    out.pending_clear_cols = Some((worker_clear_epoch, cols));
                }
            }
        }
    }
}

fn take_for_epoch<T>(slot: &mut Option<(u64, T)>, epoch: u64) -> Option<T> {
    if slot.as_ref().is_some_and(|(ep, _)| *ep == epoch) {
        slot.take().map(|(_, v)| v)
    } else {
        *slot = None;
        None
    }
}

impl AsyncObstacleScene {
    pub fn new(cfg: &NavdConfig) -> Self {
        let worker_scene = ObstacleScene3D::new(cfg);
        let init_meta = worker_scene.local_map.meta();
        let init_depth_stats = worker_scene.depth_stats();
        let depth_ttl_s = cfg.depth_supplement.ttl_s;
        let debug_points_limit = cfg.local_map_debug_points;
        let input = Arc::new((
            Mutex::new(SceneWorkerInput {
                shutdown: false,
                clear_epoch: 0,
                init_pos: None,
                latest_cloud: None,
                latest_depth: None,
                latest_glass: None,
                prune_depth_mono_s: None,
                want_clear_columns: false,
                clear_sensor_origin: [0.0, 0.0, cfg.sensor_offset_z_m],
                clear_ground_z: 0.0,
                sync_plan_req: None,
            }),
            Condvar::new(),
        ));
        let output = Arc::new(Mutex::new(SceneWorkerOutput {
            latest_snap: None,
            latest_depth_stats: None,
            pending_clear_cols: None,
            recycle_bins: Vec::with_capacity(10),
            recycle_col_bins: Vec::with_capacity(6),
        }));
        let input_bg = Arc::clone(&input);
        let output_bg = Arc::clone(&output);
        let join = thread::spawn(move || {
            run_scene_worker(worker_scene, input_bg, output_bg, debug_points_limit);
        });

        let mut init_meta_gen = init_meta;
        init_meta_gen.generation = 1;
        Self {
            request_hit_bounds: false,
            hit_bounds: None,
            input,
            output,
            join: Some(join),
            reset_epoch: 0,
            snapshot_gen: 1,
            last_snap_geom_gen: u64::MAX,
            initialized: false,
            meta: init_meta_gen,
            cloud_count: 0,
            last_cloud_mono_s: None,
            dynamic_cluster_count: 0,
            glass_segments: 0,
            live_obstacle_cols: Vec::new(),
            pending_clear_cols: Vec::new(),
            debug_points: Vec::new(),
            depth_stats: init_depth_stats,
            depth_ttl_s,
            grid: SceneGridCache::new(cfg, init_meta.bitmap_bytes),
        }
    }

    fn notify_input(&self, f: impl FnOnce(&mut SceneWorkerInput)) {
        let (lock, cvar) = &*self.input;
        let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
        f(&mut slot);
        cvar.notify_one();
    }

    pub fn ensure_initialized(&mut self, robot_pos: [f64; 3]) {
        if self.initialized {
            return;
        }
        let res = self.meta.resolution_m.max(1e-3);
        let ox = (robot_pos[0] / res).floor() as i32 - (self.meta.size_x as i32 / 2);
        let oy = (robot_pos[1] / res).floor() as i32 - (self.meta.size_y as i32 / 2);
        let oz = (robot_pos[2] / res).floor() as i32 - (self.meta.size_z as i32 / 2);
        self.meta.min_xyz = [ox as f64 * res, oy as f64 * res, oz as f64 * res];
        self.meta.max_xyz = [
            (ox + self.meta.size_x as i32) as f64 * res,
            (oy + self.meta.size_y as i32) as f64 * res,
            (oz + self.meta.size_z as i32) as f64 * res,
        ];
        self.snapshot_gen = self.snapshot_gen.wrapping_add(1).max(1);
        self.last_snap_geom_gen = u64::MAX;
        self.meta.generation = self.snapshot_gen;
        self.initialized = true;
        self.grid.last_map_gen = u64::MAX;
        self.notify_input(|slot| slot.init_pos = Some(robot_pos));
    }

    pub fn clear(&mut self) {
        self.reset_epoch = self.reset_epoch.wrapping_add(1).max(1);
        self.request_hit_bounds = false;
        self.hit_bounds = None;
        self.initialized = false;
        self.cloud_count = 0;
        self.last_cloud_mono_s = None;
        self.dynamic_cluster_count = 0;
        self.glass_segments = 0;
        self.meta.occupied_cells = 0;
        self.snapshot_gen = self.snapshot_gen.wrapping_add(1).max(1);
        self.last_snap_geom_gen = u64::MAX;
        self.meta.generation = self.snapshot_gen;
        self.live_obstacle_cols.clear();
        self.pending_clear_cols.clear();
        self.debug_points.clear();
        self.depth_stats = DepthStats {
            enabled: self.depth_stats.enabled,
            ..DepthStats::default()
        };
        self.grid.clear_buffers(self.meta.bitmap_bytes);
        let reset_epoch = self.reset_epoch;
        self.notify_input(|slot| {
            slot.clear_epoch = reset_epoch;
            slot.init_pos = None;
            slot.latest_cloud = None;
            slot.latest_depth = None;
            slot.latest_glass = None;
            slot.prune_depth_mono_s = None;
            slot.want_clear_columns = false;
        });
        let mut out = self.output.lock().unwrap_or_else(|e| e.into_inner());
        out.latest_snap = None;
        out.latest_depth_stats = None;
        out.pending_clear_cols = None;
    }

    #[allow(clippy::too_many_arguments)]
    pub fn submit_cloud_transformed(
        &mut self,
        sensor_origin: [f64; 3],
        cloud: msg::PointCloud2,
        map_body: Option<RigidTransform>,
        map_odom: Option<RigidTransform>,
        now_s: f64,
        mono_s: f64,
    ) {
        self.submit_cloud_transformed_opts(
            sensor_origin,
            cloud,
            map_body,
            map_odom,
            now_s,
            None,
            mono_s,
        );
    }

    #[allow(clippy::too_many_arguments)]
    pub fn submit_cloud_transformed_opts(
        &mut self,
        sensor_origin: [f64; 3],
        cloud: msg::PointCloud2,
        map_body: Option<RigidTransform>,
        map_odom: Option<RigidTransform>,
        now_s: f64,
        sensor_now_s: Option<f64>,
        mono_s: f64,
    ) {
        let refine_hits = std::mem::take(&mut self.request_hit_bounds);
        self.notify_input(|slot| {
            slot.latest_cloud = Some(CloudIngestJob {
                sensor_origin,
                cloud,
                map_body,
                map_odom,
                now_s,
                sensor_now_s,
                mono_s,
                refine_hits,
            });
        });
    }

    pub fn submit_glass_observation(
        &mut self,
        payload: Vec<u8>,
        fallback_intr: Option<DepthIntrinsics>,
        map_body: RigidTransform,
        mono_s: f64,
    ) {
        self.notify_input(|slot| {
            slot.latest_glass = Some(GlassObsJob {
                payload,
                fallback_intr,
                map_body,
                mono_s,
            });
        });
    }

    pub fn glass_segment_count(&self) -> usize {
        self.glass_segments
    }

    pub fn submit_depth_frame_ex(
        &mut self,
        frame: DepthFrame,
        intr: Option<DepthIntrinsics>,
        map_body: Option<RigidTransform>,
        feed_occupancy: bool,
        mono_s: f64,
    ) {
        self.notify_input(|slot| {
            slot.latest_depth = Some(DepthIngestJob {
                frame,
                intr,
                map_body,
                feed_occupancy,
                mono_s,
            });
        });
    }

    pub fn maybe_prune_depth(&mut self, mono_s: f64) {
        if self.depth_stats.enabled
            && self.depth_stats.confirmed_voxels > 0
            && self
                .depth_stats
                .last_mono_s
                .is_some_and(|t| mono_s >= t && (mono_s - t) > self.depth_ttl_s)
        {
            self.notify_input(|slot| slot.prune_depth_mono_s = Some(mono_s));
        }
    }

    pub fn depth_stats(&self) -> &DepthStats {
        &self.depth_stats
    }

    pub fn request_clear_columns(&mut self, sensor_origin: [f64; 3], ground_z: f64) {
        self.notify_input(|slot| {
            slot.clear_sensor_origin = sensor_origin;
            slot.clear_ground_z = ground_z;
            slot.want_clear_columns = true;
        });
    }

    /// Synchronously extract fresh live obstacle columns and/or observed clear columns from the
    /// worker before enqueuing global planning jobs (bounded wait so control loop cannot stall).
    pub fn flush_plan_columns(
        &mut self,
        sensor_origin: [f64; 3],
        ground_z: f64,
        want_live: bool,
        want_clear: bool,
    ) -> (Vec<[f64; 4]>, Vec<ObservedClearColumn>) {
        if self.cloud_count == 0 || (!want_live && !want_clear) {
            return (Vec::new(), Vec::new());
        }
        let (tx, rx) = mpsc::sync_channel(1);
        self.notify_input(|slot| {
            slot.sync_plan_req = Some(SyncPlanColumnsRequest {
                sensor_origin,
                ground_z,
                want_clear,
                want_live,
                reply: tx,
            });
        });
        match rx.recv_timeout(Duration::from_millis(25)) {
            Ok((live, clear)) => {
                if want_live {
                    self.live_obstacle_cols = live.clone();
                }
                (live, clear)
            }
            Err(_) => (
                if want_live {
                    self.live_obstacle_cols.clone()
                } else {
                    Vec::new()
                },
                Vec::new(),
            ),
        }
    }

    pub fn poll_snapshot(&mut self) -> bool {
        let (snap, depth_stats, clear_cols) = {
            let mut out = self.output.lock().unwrap_or_else(|e| e.into_inner());
            let snap = out
                .latest_snap
                .take()
                .filter(|s| s.reset_epoch == self.reset_epoch);
            let ds = take_for_epoch(&mut out.latest_depth_stats, self.reset_epoch);
            let cols = take_for_epoch(&mut out.pending_clear_cols, self.reset_epoch);
            (snap, ds, cols)
        };
        if let Some(ds) = depth_stats {
            self.depth_stats = ds;
        }
        if let Some(cols) = clear_cols {
            self.pending_clear_cols = cols;
        }
        let Some(snap) = snap else {
            return false;
        };
        let geom_changed = snap.geom_gen != self.last_snap_geom_gen;
        if geom_changed {
            self.last_snap_geom_gen = snap.geom_gen;
            self.snapshot_gen = self.snapshot_gen.wrapping_add(1).max(1);
        }
        self.meta = snap.meta;
        self.hit_bounds = snap.hit_bounds;
        self.meta.generation = self.snapshot_gen;
        self.initialized = true;
        self.cloud_count = snap.cloud_count;
        self.last_cloud_mono_s = snap.last_cloud_mono_s;
        self.dynamic_cluster_count = snap.dynamic_cluster_count;
        let old_inf = std::mem::replace(&mut self.grid.inflated_bits, snap.inflated_bits);
        let old_meas = std::mem::replace(&mut self.grid.measured_bits, snap.measured_bits);
        let old_sup = std::mem::replace(&mut self.grid.support_bits, snap.support_bits);
        let old_obs = std::mem::replace(&mut self.grid.obstacle_bits, snap.obstacle_bits);
        let old_kf = std::mem::replace(&mut self.grid.known_free_bits, snap.known_free_bits);
        let old_sup_cols =
            std::mem::replace(&mut self.grid.support_z_cols, snap.support_z_cols);
        let old_obs_cols =
            std::mem::replace(&mut self.grid.obstacle_z_cols, snap.obstacle_z_cols);
        let recycled: [Option<Vec<u8>>; 5] = [
            Arc::try_unwrap(old_inf).ok(),
            Arc::try_unwrap(old_meas).ok(),
            Arc::try_unwrap(old_sup).ok(),
            Arc::try_unwrap(old_obs).ok(),
            Arc::try_unwrap(old_kf).ok(),
        ];
        let recycled_cols: [Option<Vec<u128>>; 2] = [
            Arc::try_unwrap(old_sup_cols).ok(),
            Arc::try_unwrap(old_obs_cols).ok(),
        ];
        if recycled.iter().any(Option::is_some) || recycled_cols.iter().any(Option::is_some) {
            let mut out = self.output.lock().unwrap_or_else(|e| e.into_inner());
            for v in recycled.into_iter().flatten() {
                if out.recycle_bins.len() < 10 {
                    out.recycle_bins.push(v);
                }
            }
            for v in recycled_cols.into_iter().flatten() {
                if out.recycle_col_bins.len() < 6 {
                    out.recycle_col_bins.push(v);
                }
            }
        }
        self.glass_segments = snap.glass_segments;
        self.grid.predictions = snap.predictions;
        self.grid.last_prediction_mono_s = snap.last_prediction_mono_s;
        self.live_obstacle_cols.clear();
        if let Some(pts) = snap.debug_points {
            self.debug_points = pts;
        }
        if geom_changed {
            self.grid.last_map_gen = u64::MAX;
        }
        true
    }

    pub fn take_observed_clear_columns(&mut self) -> Vec<ObservedClearColumn> {
        std::mem::take(&mut self.pending_clear_cols)
    }

    pub fn live_obstacle_columns(&self) -> Vec<[f64; 4]> {
        if self.cloud_count == 0 {
            return Vec::new();
        }
        if !self.live_obstacle_cols.is_empty() {
            return self.live_obstacle_cols.clone();
        }
        let (tx, rx) = mpsc::sync_channel(1);
        self.notify_input(|slot| {
            slot.sync_plan_req = Some(SyncPlanColumnsRequest {
                sensor_origin: [0.0; 3],
                ground_z: 0.0,
                want_clear: false,
                want_live: true,
                reply: tx,
            });
        });
        rx.recv_timeout(Duration::from_millis(25))
            .map(|(live, _)| live)
            .unwrap_or_default()
    }

    pub fn debug_obstacle_points(&self) -> Vec<[f32; 4]> {
        self.debug_points.clone()
    }

    pub fn cloud_count(&self) -> u64 {
        self.cloud_count
    }

    pub fn last_cloud_mono_s(&self) -> Option<f64> {
        self.last_cloud_mono_s
    }

    pub fn cloud_fresh(&self, mono_s: f64, max_age_s: f64) -> bool {
        self.cloud_count > 0 && self.last_cloud_mono_s.is_some_and(|t| (mono_s - t) <= max_age_s)
    }

    pub fn occupied_cells(&self) -> usize {
        self.meta.occupied_cells
    }

    pub fn generation(&self) -> u64 {
        self.meta.generation
    }

    pub fn voxel_resolution(&self) -> f64 {
        self.meta.resolution_m
    }

    pub fn dynamic_cluster_count(&self) -> usize {
        self.dynamic_cluster_count
    }

    pub fn predicted_volume_count(&self) -> usize {
        self.grid.predictions.len()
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
        self.grid.with_grid_view(
            self.meta,
            None,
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
        self.grid.with_grid_view(
            self.meta,
            None,
            robot_pos,
            robot_yaw,
            geofence,
            allow_boundary_departure,
            true,
            mono_s,
            f,
        )
    }

    pub fn with_recovery_view<R>(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        geofence: &GeofenceStore,
        refine: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        self.request_hit_bounds = refine;
        let bounds = self.hit_bounds.clone().filter(|_| refine);
        self.with_predicted_grid_view(pos, yaw, geofence, true, mono_s, |view| {
            if let (Some(v), Some(hits)) = (view, bounds) {
                let grid = v.grid.clone().with_hit_bounds(hits);
                let mut next = grid.view(v.bits);
                if v.has_surface_layers() {
                    next = next
                        .with_surface_layers(v.support_bits, v.obstacle_bits, v.known_free_bits)
                        .with_surface_layer_cols(v.support_z_cols, v.obstacle_z_cols);
                }
                f(Some(next))
            } else {
                f(view)
            }
        })
    }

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
        self.grid.path_segment_blocked(
            self.meta,
            None,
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

    #[allow(clippy::too_many_arguments)]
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
        self.grid.path_segment_blocked(
            self.meta,
            None,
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

    pub fn plan_local_detour(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
    ) -> Option<Vec<[f64; 3]>> {
        self.plan_local_detour_with_budget(robot_pos, robot_yaw, target, geofence, 600, 0.020)
    }

    pub fn plan_local_detour_with_budget(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
        max_expansions: i32,
        timeout_s: f64,
    ) -> Option<Vec<[f64; 3]>> {
        self.ensure_initialized(robot_pos);
        self.grid.plan_local_detour_with_budget(
            self.meta,
            None,
            robot_pos,
            robot_yaw,
            target,
            geofence,
            false,
            0.0,
            max_expansions,
            timeout_s,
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
        self.grid.plan_local_detour(
            self.meta,
            None,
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
        self.evaluate_safety_pitched(input, geofence, enforce_autonomy_braking, mono_s, 0.0, 0.0)
    }

    pub fn evaluate_safety_pitched(
        &mut self,
        input: &LtNavFinalEvalInput,
        geofence: &GeofenceStore,
        enforce_autonomy_braking: bool,
        mono_s: f64,
        pose_pitch: f64,
        support_height_m: f64,
    ) -> LtNavCmdSafetyDecision {
        self.ensure_initialized(input.pose_pos);
        self.grid.evaluate_safety_pitched(
            self.meta,
            None,
            input,
            geofence,
            enforce_autonomy_braking,
            mono_s,
            pose_pitch,
            support_height_m,
        )
    }
}

impl NavScene for AsyncObstacleScene {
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

impl Drop for AsyncObstacleScene {
    fn drop(&mut self) {
        self.notify_input(|slot| slot.shutdown = true);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Codex P1-1 witness: stair local-detour A* must check pitched front-cylinder Z
    // against dynamic predictions (body-center 0.45 m < pred.min_z 0.46 m, front ~0.524 m).
    #[test]
    fn detour_avoids_pitched_front_dyn() {
        let mut cfg = NavdConfig::default();
        cfg.obstacle_voxel_size_m = 0.05;
        cfg.collision_cylinder_radius_m = 0.25;
        cfg.collision_cylinder_offset_m = 0.19;
        cfg.collision_clearance_below_m = 0.10;
        cfg.collision_clearance_above_m = 0.24;
        cfg.octo_options.support_height_m = 0.35;

        let n_bits = 120 * 80 * 40;
        let bytes = (n_bits + 7) / 8;
        let meta = LocalMapMeta {
            size_x: 120,
            size_y: 80,
            size_z: 40,
            resolution_m: 0.05,
            min_xyz: [-1.0, -2.0, 0.0],
            max_xyz: [5.0, 2.0, 2.0],
            generation: 1,
            occupied_cells: 0,
            inflated_cells: 0,
            known_free_cells: 0,
            bitmap_bytes: bytes,
            hit_bounds_count: 0,
        };
        let mut cache = SceneGridCache::new(&cfg, bytes);
        cache.inflated_bits = Arc::new(vec![0u8; bytes]);
        cache.measured_bits = Arc::new(vec![0u8; bytes]);
        cache.last_prediction_mono_s = 1.0;
        cache.last_motion_stamp_s = 1.0;
        // Dynamic prediction blocking y=0 lane at z in [0.46, 0.90] (above body center 0.45 m,
        // overlapping pitched front cylinder ~0.524 m on a 23-deg stair slope).
        cache.predictions.push(LtScanPrediction {
            start_x: 0.95,
            start_y: -0.15,
            end_x: 1.05,
            end_y: 0.15,
            radius: 0.25,
            min_z: 0.46,
            max_z: 0.90,
        });

        let geofence = GeofenceStore::new(None);
        let start = [0.0, 0.0, 0.45];
        let target = [2.0, 0.0, 1.30];
        let path = cache
            .plan_local_detour_with_budget(
                meta,
                None,
                start,
                0.0,
                target,
                &geofence,
                true,
                1.0,
                4000,
                0.25,
            )
            .expect("detour should route laterally around pitched-front dynamic prediction");
        let max_abs_y = path.iter().map(|p| p[1].abs()).fold(0.0_f64, f64::max);
        assert!(
            max_abs_y > 0.30,
            "stair detour walked through pitched-front dynamic obstacle (max_abs_y={max_abs_y:.3}, path={path:?})"
        );
    }

    // `path_segment_blocked` checks classified obstacle layers when present so clean treads
    // do not replan on raw inflated bits, while real obstacles and raw fallback still block.
    #[test]
    fn path_segment_uses_obs_layers() {
        let mut cfg = NavdConfig::default();
        cfg.obstacle_voxel_size_m = 0.05;
        cfg.collision_cylinder_radius_m = 0.25;
        cfg.collision_cylinder_offset_m = 0.19;
        cfg.collision_clearance_below_m = 0.10;
        cfg.collision_clearance_above_m = 0.24;
        cfg.octo_options.support_height_m = 0.35;

        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05_f64);
        let plane = sx * sy;
        let bytes = (plane * sz).div_ceil(8);
        let meta = LocalMapMeta {
            size_x: sx,
            size_y: sy,
            size_z: sz,
            resolution_m: res,
            min_xyz: [-1.0, -1.0, -0.20],
            max_xyz: [3.0, 1.0, 1.80],
            generation: 1,
            occupied_cells: 0,
            inflated_cells: 0,
            known_free_cells: 0,
            bitmap_bytes: bytes,
            hit_bounds_count: 0,
        };
        let set_bit = |buf: &mut [u8], ix: usize, iy: usize, iz: usize| {
            let lin = iz * plane + iy * sx + ix;
            buf[lin >> 3] |= 1u8 << (lin & 7);
        };
        let mut inf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let fz = ((0.025 - meta.min_xyz[2]) / res).floor() as usize;
        let bx = ((0.90 - meta.min_xyz[0]) / res).floor() as usize;
        for ix in 0..sx {
            for iy in 6..34 {
                set_bit(&mut sup, ix, iy, fz);
            }
        }
        for iy in 14..26 {
            for iz in fz..(fz + 10) {
                set_bit(&mut inf, bx, iy, iz);
            }
        }
        let sh = cfg.body_profile_3d().support_height_m;
        let mut cache = SceneGridCache::new(&cfg, bytes);
        cache.inflated_bits = Arc::new(inf);
        cache.measured_bits = Arc::new(vec![0u8; bytes]);
        let geofence = GeofenceStore::new(None);
        let start = [0.0, 0.0, 0.025 + sh];
        let wps = [[0.0, 0.0, 0.025 + sh], [1.6, 0.0, 0.025 + sh]];

        assert!(
            cache.path_segment_blocked(meta, None, start, 0.0, &wps, 0, 2.0, &geofence, false, 1.0),
            "raw fallback without surface layers must flag inflated voxels"
        );

        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
        cache.support_bits = Arc::new(sup);
        cache.obstacle_bits = Arc::new(obs.clone());
        cache.known_free_bits = Arc::new(kf);
        cache.support_z_cols = Arc::new(sup_cols);
        cache.obstacle_z_cols = Arc::new(obs_cols);
        assert!(
            !cache.path_segment_blocked(meta, None, start, 0.0, &wps, 0, 2.0, &geofence, false, 1.0),
            "classified clean tread must not trigger path_segment_blocked"
        );

        set_bit(&mut obs, bx, 20, fz + 8);
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
        cache.obstacle_bits = Arc::new(obs);
        cache.obstacle_z_cols = Arc::new(obs_cols);
        assert!(
            cache.path_segment_blocked(meta, None, start, 0.0, &wps, 0, 2.0, &geofence, false, 1.0),
            "real obstacle in obstacle_bits must trigger path_segment_blocked"
        );
    }
}

