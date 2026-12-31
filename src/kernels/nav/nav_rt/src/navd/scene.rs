//! 3D local obstacle scene, scan grid cache, and async global/scene workers.

use super::*;
use crate::depth_supplement::DepthSupplementFilter;
use crate::glass_barrier::GlassBarrierTracker;
use lingtu_nav_core::body::NavTerrain;
use lingtu_nav_core::scan_grid::{SupportQuery, SupportSurfaceCache};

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
    glass_depth_enabled: bool,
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
    scratch_meas_cols: Vec<u128>,
    scratch_kf_cols: Vec<u128>,
    scratch_rf_cols: Vec<u128>,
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

// Compute per-point height above local floor/stair surface instead of a single flat robot
// `ground_z`, so oncoming pedestrians ascending below the robot on descending stairs are not
// clamped to h=0 while continuous ascending treads stay near h=0.
fn compute_local_point_heights(points_xyzh: &mut [f32], robot_ground_z: f32) {
    const CELL_INV: f32 = 2.0; // 0.50 m coarse XY cells
    const TABLE_LEN: usize = 4096;
    const TABLE_MASK: usize = TABLE_LEN - 1;
    const EMPTY_KEY: i64 = i64::MIN;

    let mut keys = [EMPTY_KEY; TABLE_LEN];
    let mut mins = [f32::INFINITY; TABLE_LEN];
    let mut maxs = [f32::NEG_INFINITY; TABLE_LEN];
    let z_lo = robot_ground_z - 2.4;
    let z_hi = robot_ground_z + 2.4;

    #[inline(always)]
    fn pack_cell(gx: i32, gy: i32) -> i64 {
        ((gx as i64) << 32) | (gy as u32 as i64)
    }
    #[inline(always)]
    fn slot_for(key: i64) -> usize {
        let h = (key as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15);
        ((h ^ (h >> 32)) as usize) & TABLE_MASK
    }

    for chunk in points_xyzh.chunks_exact(4) {
        let wz = chunk[2];
        if wz < z_lo || wz > z_hi {
            continue;
        }
        let gx = (chunk[0] * CELL_INV).floor() as i32;
        let gy = (chunk[1] * CELL_INV).floor() as i32;
        let key = pack_cell(gx, gy);
        let mut s = slot_for(key);
        for _ in 0..16 {
            let k = keys[s];
            if k == key {
                if wz < mins[s] {
                    mins[s] = wz;
                }
                if wz > maxs[s] {
                    maxs[s] = wz;
                }
                break;
            }
            if k == EMPTY_KEY {
                keys[s] = key;
                mins[s] = wz;
                maxs[s] = wz;
                break;
            }
            s = (s + 1) & TABLE_MASK;
        }
    }

    for chunk in points_xyzh.chunks_exact_mut(4) {
        let gx = (chunk[0] * CELL_INV).floor() as i32;
        let gy = (chunk[1] * CELL_INV).floor() as i32;
        let wz = chunk[2];
        let mut nb_min = f32::INFINITY;
        let mut nb_max = f32::NEG_INFINITY;
        let mut nb_cnt = 0u32;
        let mut flat_cnt = 0u32;
        for dx in -1..=1 {
            for dy in -1..=1 {
                let key = pack_cell(gx + dx, gy + dy);
                let mut s = slot_for(key);
                for _ in 0..16 {
                    let k = keys[s];
                    if k == key {
                        let mz = mins[s];
                        if mz < nb_min {
                            nb_min = mz;
                        }
                        if mz > nb_max {
                            nb_max = mz;
                        }
                        if maxs[s] - mz <= 0.35 {
                            flat_cnt += 1;
                        }
                        nb_cnt += 1;
                        break;
                    }
                    if k == EMPTY_KEY {
                        break;
                    }
                    s = (s + 1) & TABLE_MASK;
                }
            }
        }
        // Lower stairs/landings rescue points below `robot_ground_z` that scalar clamping
        // would zero out. Only lift `local_floor` above `robot_ground_z` on a genuine wide
        // elevated floor/landing slab (>= 5 cells, >= 3 low-thickness floor cells, z > +0.50 m)
        // so occluded-feet pedestrians or vertical walls never get misclassified as floor.
        let local_floor = if nb_cnt > 0 && nb_min < robot_ground_z - 0.10 {
            nb_min
        } else if nb_cnt >= 5
            && flat_cnt >= 3
            && nb_min > robot_ground_z + 0.50
            && (nb_max - nb_min) <= 0.65
        {
            nb_min
        } else {
            robot_ground_z
        };
        chunk[3] = (wz - local_floor).max(0.0);
    }
}

// Align column extraction with 0.10 m indoor MLS maps while still covering
// 0.20 m outdoor MLS via floor-quantized deduplication in `mls_core`.
const MLS_EXTRACT_RES_M: f64 = 0.10;

impl ObstacleScene3D {
    pub fn new(cfg: &NavdConfig) -> Self {
        let res = cfg.obstacle_voxel_size_m.clamp(0.04, 0.20);
        // Round span_xy to a multiple of 8 so LocalObstacleMap keeps SWAR and parallel fast paths active.
        let span_xy = ((((11.0 / res).round() as usize).clamp(64, 220) + 4) & !7).clamp(64, 216);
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
        motion_cfg.ray_clear_max_range_m = cfg.live_obstacle_ray_clear_max_range_m.clamp(1.0, 10.0);
        motion_cfg.max_clearing_rays = 1536;
        let motion_layer = MotionLayer::new(motion_cfg);
        let mut depth_cfg = cfg.depth_supplement.clone();
        depth_cfg.self_filter_half_length_m = cfg.effective_lower_half_length_m();
        depth_cfg.self_filter_half_width_m = cfg.effective_lower_half_width_m();
        let depth_filter = DepthSupplementFilter::new(depth_cfg, res);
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
            glass_depth_enabled: cfg.glass_depth_enabled,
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
            scratch_meas_cols: Vec::new(),
            scratch_kf_cols: Vec::new(),
            scratch_rf_cols: Vec::new(),
        }
    }

    pub fn set_stair_route(&mut self, _route: Option<&[[f64; 3]]>) {}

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
                let bp_cfg = self.grid.body_profile;
                // Keep self-filter inside the wheel axles so Step 1 directly ahead of the nose
                // is never erased during stair approach while lifted front knees remain filtered.
                let self_x = (bp_cfg.wheelbase_half_m * 0.95).clamp(0.24, 0.36);
                let self_y = (bp_cfg.lower_half_width_m + 0.02).clamp(0.20, 0.36);
                let pre_r = self_x.max(self_y) + 0.14;
                if ((wx as f64) - t.tx).abs() <= pre_r && ((wy as f64) - t.ty).abs() <= pre_r {
                    let bp = inv.transform_point([wx as f64, wy as f64, wz as f64]);
                    // Nose-mounted tilted LiDAR rays graze lifted front knees/wheels while climbing
                    // stairs (TGS-Planner self_filter.hpp); keep >= 6 cm above the floor plane so
                    // underfoot ground/tread returns stay intact while rejecting leg/chassis echoes.
                    let self_z_min = -(self.support_height_m - 0.06).clamp(0.22, 0.36);
                    let self_z_max = (bp_cfg.upper_clearance_above_m * 0.45).clamp(0.12, 0.20);
                    if bp[0].abs() <= self_x
                        && bp[1].abs() <= self_y
                        && bp[2] >= self_z_min
                        && bp[2] <= self_z_max
                    {
                        continue;
                    }
                }
            }
            self.scratch_xyzh.extend_from_slice(&[wx, wy, wz, 0.0]);
            if let Some(off_i) = oi {
                let inten = read_f32_le(&cloud.data, base + off_i);
                self.scratch_intensity
                    .push(if inten.is_finite() { inten } else { 0.0 });
            }
        }
        if self.scratch_xyzh.is_empty() {
            return false;
        }
        compute_local_point_heights(&mut self.scratch_xyzh, ground_z);
        true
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
            // Restore raw unfiltered angular occluders in the spherical FoV depth buffer so
            // confirmed moving actors still shield real static walls behind them.
            self.local_map
                .record_fov_scan(sensor_origin, &self.scratch_xyzh);
        }
        if self.cloud_count.is_multiple_of(2) {
            let _ = self.local_map.prune_ray_adjacent_ghosts(
                10,
                ground_z as f64 + 0.14,
                self.max_ray_range_m,
                sensor_origin,
            );
            let _ = self.local_map.prune_fov_open_sky_ghosts(
                14,
                ground_z as f64 + 0.16,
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
        let trail_xy = if self.cloud_count > 0 {
            self.last_robot_xy
        } else {
            [map_body.tx, map_body.ty]
        };
        self.glass.prune_and_walk_clear(trail_xy, mono_s);
        self.glass.revision() != before
    }

    pub fn set_map_glass_doors(&mut self, doors: &[([f64; 2], [f64; 2], f64, f64)]) {
        self.glass.set_map_doors(doors);
    }

    pub fn glass_segment_count(&self) -> usize {
        self.glass.confirmed_count()
    }

    pub fn glass_source_counts(&self) -> (usize, usize, usize) {
        self.glass.confirmed_source_counts()
    }

    pub fn glass_confirmed_segments(&self) -> Vec<([f64; 2], [f64; 2], f64)> {
        let body_height = (self.support_height_m + self.grid.clearance_above_m).max(0.55);
        self.glass.confirmed_blocking_spans(body_height)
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
        let mut glass_changed = false;
        if self.glass_depth_enabled {
            if let (Some(intr), Some(map_body)) = (intr, map_body) {
                let before = self.glass.revision();
                self.glass.ingest_depth_frame(frame, intr, map_body, mono_s);
                let trail_xy = if self.cloud_count > 0 {
                    self.last_robot_xy
                } else {
                    [map_body.tx, map_body.ty]
                };
                self.glass.prune_and_walk_clear(trail_xy, mono_s);
                glass_changed = self.glass.revision() != before;
            }
        }
        if !feed_occupancy {
            return glass_changed;
        }
        let (Some(intr), Some(map_body)) = (intr, map_body) else {
            return glass_changed;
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
        changed || glass_changed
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
                MLS_EXTRACT_RES_M,
                sensor_origin,
                self.max_ray_range_m.min(5.0),
                ground_z,
                body_height,
            )
            .into_iter()
            // Fall back to ground_z when floor_z is NaN so another floor's glass never
            // suppresses clearing on this floor.
            .filter(|c| {
                let z = if c[2].is_finite() { c[2] } else { ground_z };
                !self.glass.overlaps_active_xy(c[0], c[1], z, 0.30)
            })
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
                MLS_EXTRACT_RES_M,
                self.last_sensor_origin,
                self.max_ray_range_m.min(5.0),
                self.last_ground_z,
                body_height,
                obstacle_bits,
            )
        } else {
            Vec::new()
        };
        let depth_cols = if let Some(obs) = obstacle_bits {
            let meta = self.local_map.meta();
            let res = meta.resolution_m.max(1e-6);
            let plane = meta.size_x * meta.size_y;
            let req_bytes = (plane * meta.size_z).div_ceil(8);
            self.depth_filter
                .live_obstacle_columns_filtered(
                    self.last_ground_z,
                    body_height,
                    MLS_EXTRACT_RES_M,
                    |p| {
                        if obs.len() < req_bytes {
                            return true;
                        }
                        let ix = ((p[0] - meta.min_xyz[0]) / res).floor() as isize;
                        let iy = ((p[1] - meta.min_xyz[1]) / res).floor() as isize;
                        let iz = ((p[2] - meta.min_xyz[2]) / res).floor() as isize;
                        if ix < 0
                            || iy < 0
                            || iz < 0
                            || ix >= meta.size_x as isize
                            || iy >= meta.size_y as isize
                            || iz >= meta.size_z as isize
                        {
                            return false;
                        }
                        let lin = (iz as usize) * plane + (iy as usize) * meta.size_x + (ix as usize);
                        (obs[lin >> 3] & (1u8 << (lin & 7))) != 0
                    },
                )
        } else {
            self.depth_filter
                .live_obstacle_columns(self.last_ground_z, body_height, MLS_EXTRACT_RES_M)
        };
        if !depth_cols.is_empty() {
            cols.extend(depth_cols);
        }
        let glass_cols = self.glass.confirmed_columns_for_height(MLS_EXTRACT_RES_M, body_height);
        if !glass_cols.is_empty() {
            cols.extend(glass_cols);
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
        for c in self.glass.confirmed_columns(self.voxel_resolution().clamp(0.08, 0.15)) {
            let cx = c[0] as f32;
            let cy = c[1] as f32;
            let cz = 0.5 * (c[2] + c[3]) as f32;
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
        self.local_map.meta().generation ^ self.glass.revision().rotate_left(17)
    }

    pub fn voxel_resolution(&self) -> f64 {
        self.local_map.meta().resolution_m
    }

    fn grid_ctx(
        &mut self,
        robot_pos: [f64; 3],
    ) -> (&mut SceneGridCache, LocalMapMeta, Option<LocalMapPackSource<'_>>) {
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
            scratch_meas_cols: &mut self.scratch_meas_cols,
            scratch_kf_cols: &mut self.scratch_kf_cols,
            scratch_rf_cols: &mut self.scratch_rf_cols,
            depth_points: self.depth_filter.confirmed_points(),
            glass_points,
            overlay_rev,
        };
        (&mut self.grid, meta, Some(pack))
    }

    fn safety_pack_pos(&self, input: &LtNavFinalEvalInput) -> [f64; 3] {
        if input.has_pose != 0 {
            input.pose_pos
        } else {
            [self.last_robot_xy[0], self.last_robot_xy[1], self.last_robot_z]
        }
    }
}

macro_rules! impl_scene_grid_methods {
    ($ty:ty) => {
        impl $ty {
            pub fn with_grid_view<R>(
                &mut self,
                robot_pos: [f64; 3],
                robot_yaw: f64,
                geofence: &GeofenceStore,
                allow_boundary_departure: bool,
                f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
            ) -> R {
                let (grid, meta, pack) = self.grid_ctx(robot_pos);
                grid.with_grid_view(
                    meta,
                    pack,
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
                let (grid, meta, pack) = self.grid_ctx(robot_pos);
                grid.with_grid_view_opts(
                    meta,
                    pack,
                    robot_pos,
                    robot_yaw,
                    geofence,
                    allow_boundary_departure,
                    true,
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
                let (grid, meta, pack) = self.grid_ctx(robot_pos);
                grid.path_segment_blocked(
                    meta,
                    pack,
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

            /// Compute a 3D collision-free local detour via `DynAStar` over the live `ScanGridView`.
            pub fn plan_local_detour(
                &mut self,
                robot_pos: [f64; 3],
                robot_yaw: f64,
                target: [f64; 3],
                geofence: &GeofenceStore,
            ) -> Option<Vec<[f64; 3]>> {
                self.plan_local_detour_with_budget(
                    robot_pos, robot_yaw, target, geofence, 600, 0.020,
                )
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
                let (grid, meta, pack) = self.grid_ctx(robot_pos);
                grid.plan_local_detour_with_budget(
                    meta,
                    pack,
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

            pub fn evaluate_safety(
                &mut self,
                input: &LtNavFinalEvalInput,
                geofence: &GeofenceStore,
                enforce_autonomy_braking: bool,
                mono_s: f64,
            ) -> LtNavCmdSafetyDecision {
                self.evaluate_safety_pitched(
                    input,
                    geofence,
                    enforce_autonomy_braking,
                    mono_s,
                    0.0,
                    0.0,
                )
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
                let pack_pos = self.safety_pack_pos(input);
                let (grid, meta, pack) = self.grid_ctx(pack_pos);
                grid.evaluate_safety_pitched(
                    meta,
                    pack,
                    input,
                    geofence,
                    enforce_autonomy_braking,
                    mono_s,
                    pose_pitch,
                    support_height_m,
                )
            }
        }
    };
}

impl_scene_grid_methods!(ObstacleScene3D);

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

#[allow(clippy::too_many_arguments)]
fn run_mls_plan<F: Fn() -> bool>(
    session: &PlannerSession,
    map_path: &Path,
    identity: &MlsMapIdentity,
    req: &MlsPlanRequest,
    no_go: &[LtMlsMetricRegion],
    live_aabbs: &[LtMlsMetricRegion],
    terrain_semantics: Option<&(Arc<CombinedTerrainSemantics>, TerrainCostParams)>,
    is_cancelled: F,
) -> Result<MlsPlanResult, String> {
    let res = match terrain_semantics {
        Some((sem, params)) if !sem.is_empty() => {
            let cost_scale =
                |xyz: [f64; 3]| sem.hazard_footprint_cost_at_surface(xyz, params) as f32;
            session.run_with_live_and_cost_scale(
                map_path,
                identity,
                req,
                no_go,
                live_aabbs,
                Some(&cost_scale),
                is_cancelled,
            )
        }
        _ => session.run_with_live_and_cost_scale(
            map_path,
            identity,
            req,
            no_go,
            live_aabbs,
            None,
            is_cancelled,
        ),
    };
    res.map_err(|e| e.0)
}

pub fn append_stitched_leg(stitched: &mut Vec<[f64; 3]>, leg_pts: &[[f64; 3]]) -> (u32, u32) {
    if leg_pts.is_empty() {
        return (stitched.len() as u32, 0);
    }
    let skip_first = stitched.last().is_some_and(|prev| {
        let first = leg_pts[0];
        (prev[0] - first[0]).hypot(prev[1] - first[1]) < 0.03
            && (prev[2] - first[2]).abs() < 0.03
    });
    let slice = if skip_first && leg_pts.len() > 1 {
        &leg_pts[1..]
    } else {
        leg_pts
    };
    let start_i = stitched.len() as u32;
    stitched.extend_from_slice(slice);
    (start_i, slice.len() as u32)
}

fn append_stitched_mls_leg(stitched: &mut Vec<[f64; 3]>, raw_path: &[LtMlsPose]) -> (u32, u32, f64) {
    let raw_pts: Vec<[f64; 3]> = raw_path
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
    let (start_i, path_count) = append_stitched_leg(stitched, &leg_pts);
    (start_i, path_count, leg_dist)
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

const PLAN_QUERY_BUDGET: Duration = Duration::from_secs(10);
const PLAN_MULTI_QUERY_BUDGET: Duration = Duration::from_secs(20);
const MAX_COALESCED_CLEAR_COLUMNS: usize = 16_384;

#[derive(Default)]
struct PlanJobQueue {
    shutdown: bool,
    high: VecDeque<PlanWorkerJob>,
    normal: VecDeque<PlanWorkerJob>,
    clear: Option<(String, i64, Vec<ObservedClearColumn>)>,
}

impl PlanJobQueue {
    fn is_empty(&self) -> bool {
        !self.shutdown && self.high.is_empty() && self.normal.is_empty() && self.clear.is_none()
    }

    fn push(&mut self, job: PlanWorkerJob) {
        match job {
            PlanWorkerJob::Shutdown => self.shutdown = true,
            PlanWorkerJob::PlanGoal { .. } | PlanWorkerJob::PlanWaypointChain { .. } => {
                self.high.push_back(job);
            }
            PlanWorkerJob::Prewarm { .. }
            | PlanWorkerJob::PlanQuery { .. }
            | PlanWorkerJob::PlanMultiQuery { .. } => {
                self.normal.push_back(job);
            }
            PlanWorkerJob::ClearObserved {
                map_id,
                content_epoch,
                mut columns,
            } => {
                if columns.is_empty() {
                    return;
                }
                match &mut self.clear {
                    Some((cur_id, cur_epoch, cur_cols))
                        if *cur_id == map_id && *cur_epoch == content_epoch =>
                    {
                        let room = MAX_COALESCED_CLEAR_COLUMNS.saturating_sub(cur_cols.len());
                        if room > 0 {
                            let take = columns.len().min(room);
                            cur_cols.extend(columns.drain(..take));
                        }
                    }
                    slot => {
                        columns.truncate(MAX_COALESCED_CLEAR_COLUMNS);
                        *slot = Some((map_id, content_epoch, columns));
                    }
                }
            }
        }
    }

    fn pop_next(&mut self) -> Option<PlanWorkerJob> {
        if self.shutdown {
            self.shutdown = false;
            return Some(PlanWorkerJob::Shutdown);
        }
        // Prepare target map before applying ClearObserved so startup/map-switch
        // clears are not silently dropped before the session loads that map.
        if let Some(idx) = self
            .normal
            .iter()
            .position(|j| matches!(j, PlanWorkerJob::Prewarm { .. }))
        {
            return self.normal.remove(idx);
        }
        // Apply pending ray-cleared static columns before running any replan or query.
        if let Some((map_id, content_epoch, columns)) = self.clear.take() {
            return Some(PlanWorkerJob::ClearObserved {
                map_id,
                content_epoch,
                columns,
            });
        }
        if let Some(job) = self.high.pop_front() {
            return Some(job);
        }
        self.normal.pop_front()
    }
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
        let build_live_aabbs =
            |session: &PlannerSession,
             identity: &MlsMapIdentity,
             start: LtMlsPose,
             options: &LtMlsPlannerConfig,
             live_obstacles: &[[f64; 4]]|
             -> Vec<LtMlsMetricRegion> {
                if live_obstacles.is_empty() {
                    return Vec::new();
                }
                session.filter_live_obstacles_to_aabbs(
                    &identity.map_id,
                    identity.content_epoch,
                    start.point,
                    options,
                    live_obstacles,
                    128,
                )
            };
        let join = thread::spawn(move || {
            let fixed_cache_dir = cache_dir.clone();
            let session = PlannerSession::new(cache_dir);
            let sync_cache_dir = |map_path: &Path| {
                if fixed_cache_dir.is_none() {
                    session.set_cache_dir(map_path.parent().map(|p| p.join(".nav")));
                }
            };
            let mut pending = PlanJobQueue::default();
            loop {
                if pending.is_empty() {
                    match job_rx.recv() {
                        Ok(job) => pending.push(job),
                        Err(_) => break,
                    }
                }
                while let Ok(job) = job_rx.try_recv() {
                    pending.push(job);
                }
                let Some(job) = pending.pop_next() else {
                    continue;
                };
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
                        let live_aabbs = build_live_aabbs(
                            &session,
                            &identity,
                            start,
                            &options,
                            &live_obstacles,
                        );
                        let req = MlsPlanRequest {
                            start,
                            goal,
                            options,
                            temporary_overlay,
                        };
                        let result = run_mls_plan(
                            &session,
                            &map_path,
                            &identity,
                            &req,
                            &no_go,
                            &live_aabbs,
                            terrain_semantics.as_ref(),
                            || cancel.load(AtomicOrdering::Relaxed),
                        );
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
                        let deadline = std::time::Instant::now() + PLAN_QUERY_BUDGET;
                        let is_cancelled = || std::time::Instant::now() >= deadline;
                        sync_cache_dir(&map_path);
                        let _ = session.prepare(&map_path, &identity, &options, is_cancelled);
                        let result = if is_cancelled() {
                            Err("plan_query_timeout".to_owned())
                        } else {
                            let live_aabbs = build_live_aabbs(
                                &session,
                                &identity,
                                start,
                                &options,
                                &live_obstacles,
                            );
                            let req = MlsPlanRequest {
                                start,
                                goal,
                                options,
                                temporary_overlay: TemporaryOverlay::default(),
                            };
                            run_mls_plan(
                                &session,
                                &map_path,
                                &identity,
                                &req,
                                &no_go,
                                &live_aabbs,
                                terrain_semantics.as_ref(),
                                is_cancelled,
                            )
                        };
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
                        let live_aabbs = build_live_aabbs(
                            &session,
                            &identity,
                            start,
                            &base_options,
                            &live_obstacles,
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
                            let leg_res = run_mls_plan(
                                &session,
                                &map_path,
                                &identity,
                                &req,
                                &no_go,
                                &live_aabbs,
                                terrain_semantics.as_ref(),
                                || cancel.load(AtomicOrdering::Relaxed),
                            );
                            match leg_res {
                                Ok(pr) if pr.ok && pr.reached_goal && !pr.path.is_empty() => {
                                    let _ = append_stitched_mls_leg(&mut stitched, &pr.path);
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
                                        fail_reason = Some(e);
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
                        let t0 = std::time::Instant::now();
                        let deadline = t0 + PLAN_MULTI_QUERY_BUDGET;
                        let is_cancelled = || std::time::Instant::now() >= deadline;
                        sync_cache_dir(&map_path);
                        let _ = session.prepare(&map_path, &identity, &options, is_cancelled);
                        let live_aabbs = if is_cancelled() {
                            Vec::new()
                        } else {
                            build_live_aabbs(
                                &session,
                                &identity,
                                start,
                                &options,
                                &live_obstacles,
                            )
                        };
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
                            if is_cancelled() {
                                all_feasible = false;
                                if first_fail_reason.is_empty() {
                                    first_fail_reason = format!("leg_{leg_idx}:plan_query_timeout");
                                }
                                legs.push(msg::MultiPlanLeg {
                                    leg_index: leg_idx as u32,
                                    feasible: false,
                                    reason: "plan_query_timeout".to_owned(),
                                    distance_m: 0.0,
                                    path_start_index: stitched.len() as u32,
                                    path_count: 0,
                                });
                                break;
                            }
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
                            let leg_res = run_mls_plan(
                                &session,
                                &map_path,
                                &identity,
                                &req,
                                &no_go,
                                &live_aabbs,
                                terrain_semantics.as_ref(),
                                is_cancelled,
                            );
                            match leg_res {
                                Ok(pr) => {
                                    if leg_idx == 0 {
                                        start_valid = pr.meta.endpoint_failure
                                            != lingtu_mls_core::planner::LT_MLS_ENDPOINT_FAIL_START_SNAP
                                            && pr.meta.start_raw_outside_bounds == 0;
                                    }
                                    let ok = pr.ok && pr.reached_goal && !pr.path.is_empty();
                                    if ok {
                                        let (start_i, path_count, leg_dist) =
                                            append_stitched_mls_leg(&mut stitched, &pr.path);
                                        total_distance_m += leg_dist;
                                        legs.push(msg::MultiPlanLeg {
                                            leg_index: leg_idx as u32,
                                            feasible: true,
                                            reason: "ok".to_owned(),
                                            distance_m: leg_dist,
                                            path_start_index: start_i,
                                            path_count,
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
                                        first_fail_reason = format!("leg_{leg_idx}:{e}");
                                    }
                                    legs.push(msg::MultiPlanLeg {
                                        leg_index: leg_idx as u32,
                                        feasible: false,
                                        reason: e,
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

    fn with_predicted_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R;
}

macro_rules! impl_nav_scene_forwarding {
    ($ty:ty, |$s:ident| $gen_expr:expr) => {
        impl NavScene for $ty {
            fn map_generation(&self) -> u64 {
                let $s = self;
                $gen_expr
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
        }
    };
}

impl_nav_scene_forwarding!(ObstacleScene3D, |s| {
    s.local_map
        .meta()
        .generation
        .wrapping_add(s.depth_rev)
        .wrapping_add(s.glass.revision().rotate_left(17))
});

pub(crate) struct LocalMapPackSource<'a> {
    pub(crate) local_map: &'a mut LocalObstacleMap,
    pub(crate) robot_pos: [f64; 3],
    pub(crate) surface_cfg: LocalSurfaceConfig,
    pub(crate) classifier: &'a mut LocalSurfaceClassifier,
    pub(crate) scratch_raw_meas: &'a mut Vec<u8>,
    pub(crate) scratch_meas_cols: &'a mut Vec<u128>,
    pub(crate) scratch_kf_cols: &'a mut Vec<u128>,
    pub(crate) scratch_rf_cols: &'a mut Vec<u128>,
    pub(crate) depth_points: &'a [[f64; 3]],
    pub(crate) glass_points: &'a [[f64; 3]],
    pub(crate) overlay_rev: u64,
}

fn invalidate_support_cache(cache: &mut SupportSurfaceCache) {
    cache.sx = 0;
    cache.sy = 0;
    cache.sz = 0;
    cache.primary.clear();
    cache.extra_layers.clear();
    cache.extra_spans.clear();
    cache.kf_z_cols.clear();
    cache.obs_block4_z.clear();
    cache.has_kf = false;
}

// Check whether any occupied voxel or known-free ray exists strictly below `drop_z_max`
// (sub-ground void/cliff evidence distinguishing real 3D terrain drops from wall-only clouds).
fn has_subground_void_evidence_cols(
    meta: LocalMapMeta,
    meas_cols: &[u128],
    kf_cols: &[u128],
    drop_z_max: f64,
) -> bool {
    if !drop_z_max.is_finite() || meta.resolution_m <= 0.0 || meta.size_z == 0 {
        return false;
    }
    let iz_raw = ((drop_z_max - meta.min_xyz[2]) / meta.resolution_m - 0.5).floor() as isize;
    if iz_raw < 0 {
        return false;
    }
    let max_iz = (iz_raw as usize).min(meta.size_z - 1).min(127);
    let z_mask = u128::MAX >> (127 - max_iz);
    let plane = meta.size_x.saturating_mul(meta.size_y);
    meas_cols.iter().take(plane).any(|&c| (c & z_mask) != 0)
        || kf_cols.iter().take(plane).any(|&c| (c & z_mask) != 0)
}

// Return whether the bitmaps include virtual overlays absent from LiDAR hit bounds.
#[allow(clippy::too_many_arguments)]
fn pack_local_map_with_overlays(
    local_map: &mut LocalObstacleMap,
    classifier: &mut LocalSurfaceClassifier,
    scratch_raw_meas: &mut Vec<u8>,
    scratch_meas_cols: &mut Vec<u128>,
    scratch_kf_cols: &mut Vec<u128>,
    scratch_rf_cols: &mut Vec<u128>,
    surface_cfg: LocalSurfaceConfig,
    robot_pos: [f64; 3],
    depth_points: &[[f64; 3]],
    glass_points: &[[f64; 3]],
    inf: &mut [u8],
    meas: &mut [u8],
    sup: &mut Vec<u8>,
    obs: &mut Vec<u8>,
    kf: &mut Vec<u8>,
    sup_cols: &mut Vec<u128>,
    obs_cols: &mut Vec<u128>,
) -> bool {
    let meta = local_map.meta();
    // Retain inflated packing because ScanGridView::pose_clear still queries bits.inflated.
    local_map.pack_inflated(inf);
    local_map.pack_measured(meas);
    let has_overlay = !depth_points.is_empty() || !glass_points.is_empty();
    let plane = meta.size_x.saturating_mul(meta.size_y);
    let has_layers = if meta.occupied_cells == 0 && depth_points.is_empty() && glass_points.is_empty() {
        sup.clear();
        obs.clear();
        kf.clear();
        sup_cols.clear();
        obs_cols.clear();
        false
    } else {
        if !depth_points.is_empty() {
            let _ = local_map.overlay_points(depth_points, inf, meas);
        }
        let req_bytes = plane.saturating_mul(meta.size_z).div_ceil(8);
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
            sup_cols.clear();
            obs_cols.clear();
            false
        } else {
            sup.resize(meta.bitmap_bytes, 0);
            obs.resize(meta.bitmap_bytes, 0);
            let zero_depth = depth_points.is_empty();
            let ok = {
                local_map.pack_z_cols_u128(scratch_meas_cols, scratch_kf_cols);
                if !zero_depth {
                    lingtu_nav_core::scan_grid::build_z_cols_u128(
                        meas,
                        meta.size_x,
                        meta.size_y,
                        meta.size_z,
                        scratch_meas_cols,
                    );
                }
                local_map.pack_ray_free_z_cols_u128(scratch_rf_cols);
                classifier.classify_with_prior_cols_z_rf(
                    meta.size_x,
                    meta.size_y,
                    meta.size_z,
                    meta.resolution_m,
                    meta.min_xyz,
                    scratch_meas_cols,
                    scratch_kf_cols,
                    scratch_rf_cols,
                    robot_pos,
                    surface_cfg,
                    None,
                    |lx, ly, lz| local_map.hit_z_bounds_m(lx, ly, lz),
                    sup,
                    obs,
                )
            };
            if ok {
                kf.resize(meta.bitmap_bytes, 0);
                local_map.pack_known_free(kf);
                sup_cols.resize(plane, 0);
                sup_cols.copy_from_slice(&classifier.sup_cols()[..plane]);
                obs_cols.resize(plane, 0);
                obs_cols.copy_from_slice(&classifier.obs_cols()[..plane]);
                true
            } else if has_subground_void_evidence_cols(
                meta,
                classifier.meas_cols(),
                classifier.kf_cols(),
                robot_pos[2] - surface_cfg.support_height_m - 0.15,
            ) {
                kf.resize(meta.bitmap_bytes, 0);
                local_map.pack_known_free(kf);
                sup.fill(0);
                obs.copy_from_slice(&meas[..meta.bitmap_bytes]);
                sup_cols.resize(plane, 0);
                sup_cols.fill(0);
                obs_cols.resize(plane, 0);
                if classifier.meas_cols().len() >= plane {
                    obs_cols.copy_from_slice(&classifier.meas_cols()[..plane]);
                } else {
                    obs_cols.fill(0);
                }
                true
            } else {
                sup.clear();
                obs.clear();
                kf.clear();
                sup_cols.clear();
                obs_cols.clear();
                false
            }
        }
    };
    if !glass_points.is_empty() {
        if has_layers {
            scratch_raw_meas.resize(meas.len(), 0);
            scratch_raw_meas.fill(0);
            let _ = local_map.overlay_points(glass_points, inf, scratch_raw_meas);
            let n_bytes = meas.len().min(obs.len()).min(sup.len());
            for i in 0..n_bytes {
                let g = scratch_raw_meas[i];
                if g == 0 {
                    continue;
                }
                meas[i] |= g;
                obs[i] |= g;
                sup[i] &= !g;
                let mut bits = g;
                while bits != 0 {
                    let b = bits.trailing_zeros() as usize;
                    bits &= bits - 1;
                    let lin = (i << 3) + b;
                    let iz = lin / plane;
                    let col = lin - iz * plane;
                    if iz < meta.size_z && col < plane {
                        let zbit = 1u128 << iz;
                        obs_cols[col] |= zbit;
                        sup_cols[col] &= !zbit;
                    }
                }
            }
        } else {
            let _ = local_map.overlay_points(glass_points, inf, meas);
        }
    }
    has_overlay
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
    pub(crate) support_cache: Arc<SupportSurfaceCache>,
    pub(crate) hit_bounds: Option<Arc<NavTerrain>>,
    pub(crate) predictions: Vec<LtScanPrediction>,
    pub(crate) last_motion_stamp_s: f64,
    pub(crate) last_prediction_mono_s: f64,
    pub(crate) cached_grid: Option<ScanGrid>,
    pub(crate) dyn_astar: Option<DynAStar>,
    dyn_astar_pool_res: f64,
    pub(crate) last_map_gen: u64,
    pub(crate) last_geofence_rev: u64,
    pub(crate) last_overlay_rev: u64,
}

impl SceneGridCache {
    pub(crate) fn new(cfg: &NavdConfig, init_bitmap_bytes: usize) -> Self {
        let res = cfg.obstacle_voxel_size_m.clamp(0.04, 0.20);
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
            support_cache: Arc::new(SupportSurfaceCache::new()),
            hit_bounds: None,
            predictions: Vec::new(),
            last_motion_stamp_s: -1.0,
            last_prediction_mono_s: -10.0,
            cached_grid: None,
            dyn_astar: None,
            dyn_astar_pool_res: res,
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
        invalidate_support_cache(Arc::make_mut(&mut self.support_cache));
        self.hit_bounds = None;
        self.cached_grid = None;
        self.last_map_gen = u64::MAX;
        self.last_geofence_rev = u64::MAX;
        self.last_overlay_rev = u64::MAX;
    }

    pub(crate) fn view_grid<'a>(&'a self, grid: &'a ScanGrid) -> ScanGridView<'a> {
        let view = grid.view(ScanBitmaps {
            inflated: self.inflated_bits.as_slice(),
            measured: self.measured_bits.as_slice(),
        });
        if self.support_bits.is_empty() || self.obstacle_bits.is_empty() {
            view
        } else {
            let v = view
                .with_surface_layers(
                    self.support_bits.as_slice(),
                    self.obstacle_bits.as_slice(),
                    self.known_free_bits.as_slice(),
                )
                .with_surface_layer_cols(
                    self.support_z_cols.as_slice(),
                    self.obstacle_z_cols.as_slice(),
                );
            if self.support_cache.is_valid_for(grid)
                && (self.support_cache.aabb_min_z - grid.aabb_min()[2]).abs() <= 1e-9
            {
                v.with_support_cache(&self.support_cache)
            } else {
                v
            }
        }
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

        let mut pack_source = pack_source;
        let mut repacked = false;
        if let Some(src) = pack_source.as_mut() {
            let inf = Arc::make_mut(&mut self.inflated_bits);
            let meas = Arc::make_mut(&mut self.measured_bits);
            let sup = Arc::make_mut(&mut self.support_bits);
            let obs = Arc::make_mut(&mut self.obstacle_bits);
            let kf = Arc::make_mut(&mut self.known_free_bits);
            let sup_cols = Arc::make_mut(&mut self.support_z_cols);
            let obs_cols = Arc::make_mut(&mut self.obstacle_z_cols);
            inf.resize(meta.bitmap_bytes, 0);
            meas.resize(meta.bitmap_bytes, 0);
            let _ = pack_local_map_with_overlays(
                src.local_map,
                src.classifier,
                src.scratch_raw_meas,
                src.scratch_meas_cols,
                src.scratch_kf_cols,
                src.scratch_rf_cols,
                src.surface_cfg,
                src.robot_pos,
                src.depth_points,
                src.glass_points,
                inf,
                meas,
                sup,
                obs,
                kf,
                sup_cols,
                obs_cols,
            );
            self.hit_bounds = src
                .local_map
                .build_terrain_with_overlays(src.depth_points, src.glass_points)
                .map(Arc::new);
            repacked = true;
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
        if repacked {
            let sc = Arc::make_mut(&mut self.support_cache);
            if !self.support_bits.is_empty() && !self.obstacle_bits.is_empty() {
                let kf_cols = pack_source
                    .as_ref()
                    .map_or(&[][..], |src| src.classifier.kf_cols());
                sc.rebuild_into_with_kf_cols(
                    &grid,
                    self.support_z_cols.as_slice(),
                    self.obstacle_z_cols.as_slice(),
                    kf_cols,
                );
            } else {
                invalidate_support_cache(sc);
            }
        }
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
        self.with_grid_view_opts(
            meta,
            pack_source,
            robot_pos,
            robot_yaw,
            geofence,
            allow_boundary_departure,
            include_predictions,
            false,
            mono_s,
            f,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn with_grid_view_opts<R>(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        include_predictions: bool,
        use_hit_bounds: bool,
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
        if use_hit_bounds {
            if let (Some(base), Some(hb)) = (self.cached_grid.as_ref(), self.hit_bounds.clone()) {
                let refined = base.clone().with_hit_bounds(hb);
                let view = Some(self.view_grid(&refined));
                return f(view);
            }
        }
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
        let mut dyn_astar = self.dyn_astar.take();
        let pool_res = self.dyn_astar_pool_res;
        let out = self.cached_grid.as_ref().and_then(|grid_ref| {
            let view = self.view_grid(grid_ref);
            let support_h = self.body_profile.support_height_m;
            let line_yaw = (target[1] - robot_pos[1]).atan2(target[0] - robot_pos[0]);
            let detected_pitch = if support_h > 0.05 {
                view.estimate_forward_pitch(robot_pos, line_yaw, support_h)
            } else {
                0.0
            };
            let stair_slope = support_h > 0.05
                && ((target[2] - robot_pos[2]).abs() > 0.10 || detected_pitch.abs() > 0.08);
            let slope_pitch = if (target[2] - robot_pos[2]).abs() > 0.10 && support_h > 0.05 {
                (target[2] - robot_pos[2]).atan2(dist.max(1e-4))
            } else if detected_pitch.abs() > 0.08 {
                detected_pitch
            } else {
                0.0
            };
            let has_layers = view.has_surface_layers() && view.grid.body_profile().is_some();
            let pose_occ = |p: [f64; 3], yaw: f64| -> i32 {
                let occ = if has_layers {
                    match view.query_4wheel_support_pitched([p[0], p[1]], yaw, p[2], slope_pitch) {
                        SupportQuery::Supported(sp) => view.full_body_occupancy_3d(
                            [p[0], p[1], sp.base_z],
                            yaw,
                            sp.pitch,
                            sp.roll,
                        ),
                        SupportQuery::Unobserved => {
                            view.full_body_occupancy_3d(p, yaw, slope_pitch, 0.0)
                        }
                        SupportQuery::Blocked => 1,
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
                        view.prediction_intersects_surface(p, yaw, p, yaw, slope_pitch, support_h)
                    } else {
                        view.prediction_intersects(p, yaw, p, yaw)
                    }
                {
                    1
                } else {
                    0
                }
            };
            let soft_cost = |p: [f64; 3]| -> f64 {
                if !has_layers || stair_slope {
                    return 1.0;
                }
                match view.query_4wheel_support_pitched([p[0], p[1]], robot_yaw, p[2], slope_pitch)
                {
                    SupportQuery::Supported(sp) => {
                        if view.has_step_deviation([p[0], p[1]], robot_yaw, sp, p[2]) {
                            5.0
                        } else {
                            1.0
                        }
                    }
                    SupportQuery::Unobserved | SupportQuery::Blocked => 5.0,
                }
            };
            // Direct unobstructed corridor fast-path avoids allocating the ~1.6 MB DynAStar pool.
            let steps = (dist / step_size).ceil().max(1.0) as usize;
            let mut direct_clear = true;
            for k in 1..=steps {
                let t = (k as f64) / (steps as f64);
                let p = [
                    robot_pos[0] + t * (target[0] - robot_pos[0]),
                    robot_pos[1] + t * (target[1] - robot_pos[1]),
                    robot_pos[2] + t * (target[2] - robot_pos[2]),
                ];
                if pose_occ(p, line_yaw) != 0 || (has_layers && soft_cost(p) > 1.0) {
                    direct_clear = false;
                    break;
                }
            }
            if direct_clear {
                let n_wp = (dist / 0.35).ceil().max(1.0) as usize;
                let mut out = Vec::with_capacity(n_wp + 1);
                for k in 0..=n_wp {
                    let t = (k as f64) / (n_wp as f64);
                    out.push([
                        robot_pos[0] + t * (target[0] - robot_pos[0]),
                        robot_pos[1] + t * (target[1] - robot_pos[1]),
                        robot_pos[2] + t * (target[2] - robot_pos[2]),
                    ]);
                }
                return Some(out);
            }
            let astar = dyn_astar.get_or_insert_with(|| {
                let mut d = DynAStar::new();
                d.init_pool(search_pool_size(pool_res));
                d
            });
            let status = if use_predictions || stair_slope || has_layers {
                astar.search_fn_with_budget_and_cost(
                    step_size,
                    robot_pos,
                    target,
                    max_expansions,
                    timeout_s,
                    &pose_occ,
                    None,
                    has_layers.then_some(&soft_cost as &dyn Fn([f64; 3]) -> f64),
                )
            } else {
                astar.search_with_grid_budget(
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
            let raw = astar.path();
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
            let prev_pt = if (target[0] - raw_end[0]).hypot(target[1] - raw_end[1]) > 1e-3 {
                raw_end
            } else {
                raw[raw.len() - 2]
            };
            let (tdx, tdy) = (target[0] - prev_pt[0], target[1] - prev_pt[1]);
            let target_yaw = if tdx * tdx + tdy * tdy > 1e-6 {
                tdy.atan2(tdx)
            } else {
                robot_yaw
            };
            let final_pt = if pose_occ(target, target_yaw) == 0 {
                target
            } else {
                raw_end
            };
            if out
                .last()
                .is_none_or(|p| (p[0] - final_pt[0]).hypot(p[1] - final_pt[1]) > 0.08)
            {
                out.push(final_pt);
            }
            Some(out)
        });
        self.dyn_astar = dyn_astar;
        out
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
        let mut eval_in = *input;
        eval_in.params.enforce_autonomy_braking = u8::from(enforce_autonomy_braking);
        evaluate_final_safety_with_grid_pitched(
            &eval_in,
            view.as_ref(),
            eff_pitch,
            support_height_m,
        )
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
    pending_map_doors: Option<Vec<([f64; 2], [f64; 2], f64, f64)>>,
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
    recovery_hit_bounds_ready: bool,
    meta: LocalMapMeta,
    cloud_count: u64,
    last_cloud_mono_s: Option<f64>,
    dynamic_cluster_count: usize,
    glass_segments: usize,
    glass_sources: (usize, usize, usize),
    glass_rev: u64,
    glass_confirmed_segments: Vec<([f64; 2], [f64; 2], f64)>,
    glass_confirmed_planes: Vec<([f64; 2], [f64; 2], f64, f64, bool)>,
    glass_map_doors: (usize, usize),
    nearest_glass_door_m: Option<f64>,
    predictions: Vec<LtScanPrediction>,
    last_prediction_mono_s: f64,
    inflated_bits: Arc<Vec<u8>>,
    measured_bits: Arc<Vec<u8>>,
    support_bits: Arc<Vec<u8>>,
    obstacle_bits: Arc<Vec<u8>>,
    known_free_bits: Arc<Vec<u8>>,
    support_z_cols: Arc<Vec<u128>>,
    obstacle_z_cols: Arc<Vec<u128>>,
    support_cache: Arc<SupportSurfaceCache>,
    debug_points: Option<Vec<[f32; 4]>>,
}

struct SceneWorkerOutput {
    latest_snap: Option<LiveSceneSnapshot>,
    latest_depth_stats: Option<(u64, DepthStats)>,
    pending_clear_cols: Option<(u64, Vec<ObservedClearColumn>)>,
    recycle_bins: Vec<Vec<u8>>,
    recycle_col_bins: Vec<Vec<u128>>,
    recycle_support_caches: Vec<SupportSurfaceCache>,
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
    glass_sources: (usize, usize, usize),
    glass_rev: u64,
    glass_confirmed_segments: Vec<([f64; 2], [f64; 2], f64)>,
    glass_confirmed_planes: Vec<([f64; 2], [f64; 2], f64, f64, bool)>,
    glass_map_doors: (usize, usize),
    nearest_glass_door_m: Option<f64>,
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
            map_doors_update,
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
                && slot.pending_map_doors.is_none()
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
                slot.pending_map_doors.take(),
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
        if let Some(doors) = map_doors_update {
            worker_scene.set_map_glass_doors(&doors);
            glass_changed = true;
        }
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
            let (
                mut inf,
                mut meas,
                mut sup,
                mut obs,
                mut kf,
                mut sup_cols,
                mut obs_cols,
                mut support_cache,
            ) = {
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
                let support_cache = out.recycle_support_caches.pop().unwrap_or_default();
                (inf, meas, sup, obs, kf, sup_cols, obs_cols, support_cache)
            };
            let robot_pos = [
                worker_scene.last_robot_xy[0],
                worker_scene.last_robot_xy[1],
                worker_scene.last_robot_z,
            ];
            let glass_pts = worker_scene.glass.overlay_points(meta.resolution_m);
            let _has_overlay = pack_local_map_with_overlays(
                &mut worker_scene.local_map,
                &mut worker_scene.classifier,
                &mut worker_scene.scratch_raw_meas,
                &mut worker_scene.scratch_meas_cols,
                &mut worker_scene.scratch_kf_cols,
                &mut worker_scene.scratch_rf_cols,
                worker_scene.surface_cfg,
                robot_pos,
                worker_scene.depth_filter.confirmed_points(),
                glass_pts,
                &mut inf,
                &mut meas,
                &mut sup,
                &mut obs,
                &mut kf,
                &mut sup_cols,
                &mut obs_cols,
            );
            let hit_bounds = worker_scene
                .local_map
                .build_terrain_with_overlays(
                    worker_scene.depth_filter.confirmed_points(),
                    glass_pts,
                )
                .map(Arc::new);
            if !sup.is_empty() && !obs.is_empty() {
                let cache_cfg = make_scan_grid_cfg(
                    worker_scene.grid.check_obstacle,
                    false,
                    meta.resolution_m,
                    worker_scene.grid.cylinder_offset_m,
                    worker_scene.grid.cylinder_radius_m,
                    worker_scene.grid.clearance_below_m,
                    worker_scene.grid.clearance_above_m,
                    worker_scene.grid.heading_align_rad,
                    worker_scene.grid.max_yaw_rate_rad_s,
                    robot_pos,
                    0.0,
                    0.0,
                    0.0,
                    meta.size_x,
                    meta.size_y,
                    meta.size_z,
                    meta.min_xyz,
                    meta.max_xyz,
                );
                let cache_grid = ScanGrid::from_parts(&cache_cfg, Vec::new(), Vec::new())
                    .with_body_profile(worker_scene.grid.body_profile);
                support_cache.rebuild_into_with_kf_cols(
                    &cache_grid,
                    &sup_cols,
                    &obs_cols,
                    worker_scene.classifier.kf_cols(),
                );
            } else {
                invalidate_support_cache(&mut support_cache);
            }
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
                // Build sub-voxel hit bounds unconditionally for MPPI planning (with full-voxel
                // boxes for virtual overlays) while preserving on-demand recovery gating.
                hit_bounds,
                recovery_hit_bounds_ready: refine_hits,
                meta,
                cloud_count: worker_scene.cloud_count,
                last_cloud_mono_s: worker_scene.last_cloud_mono_s,
                dynamic_cluster_count: worker_scene.dynamic_cluster_count,
                glass_segments: worker_scene.glass.confirmed_count(),
                glass_sources: worker_scene.glass.confirmed_source_counts(),
                glass_rev: worker_scene.glass.revision(),
                glass_confirmed_segments: worker_scene.glass.confirmed_blocking_spans(
                    (worker_scene.support_height_m + worker_scene.grid.clearance_above_m).max(0.55),
                ),
                glass_confirmed_planes: worker_scene.glass.confirmed_plane_specs(),
                glass_map_doors: worker_scene.glass.map_door_stats(),
                nearest_glass_door_m: worker_scene
                    .glass
                    .nearest_map_door_dist(worker_scene.last_robot_xy),
                predictions: worker_scene.grid.predictions.clone(),
                last_prediction_mono_s: worker_scene.grid.last_prediction_mono_s,
                inflated_bits: Arc::new(inf),
                measured_bits: Arc::new(meas),
                support_bits: Arc::new(sup),
                obstacle_bits: obs_arc,
                known_free_bits: Arc::new(kf),
                support_z_cols: Arc::new(sup_cols),
                obstacle_z_cols: Arc::new(obs_cols),
                support_cache: Arc::new(support_cache),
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
                        if let Ok(sc) = Arc::try_unwrap(old.support_cache) {
                            if out.recycle_support_caches.len() < 3 {
                                out.recycle_support_caches.push(sc);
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
                pending_map_doors: None,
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
            recycle_support_caches: Vec::with_capacity(3),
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
            glass_sources: (0, 0, 0),
            glass_rev: 0,
            glass_confirmed_segments: Vec::new(),
            glass_confirmed_planes: Vec::new(),
            glass_map_doors: (0, 0),
            nearest_glass_door_m: None,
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
        self.glass_sources = (0, 0, 0);
        self.glass_rev = 0;
        self.glass_confirmed_segments.clear();
        self.glass_confirmed_planes.clear();
        self.glass_map_doors = (self.glass_map_doors.0, 0);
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

    pub fn set_map_glass_doors(&self, doors: Vec<([f64; 2], [f64; 2], f64, f64)>) {
        self.notify_input(|slot| {
            slot.pending_map_doors = Some(doors);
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
        self.hit_bounds = if snap.recovery_hit_bounds_ready {
            snap.hit_bounds.clone()
        } else {
            None
        };
        self.grid.hit_bounds = snap.hit_bounds;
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
        let old_support_cache =
            std::mem::replace(&mut self.grid.support_cache, snap.support_cache);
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
        let recycled_cache = Arc::try_unwrap(old_support_cache).ok();
        if recycled.iter().any(Option::is_some)
            || recycled_cols.iter().any(Option::is_some)
            || recycled_cache.is_some()
        {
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
            if let Some(sc) = recycled_cache {
                if out.recycle_support_caches.len() < 3 {
                    out.recycle_support_caches.push(sc);
                }
            }
        }
        self.glass_segments = snap.glass_segments;
        self.glass_sources = snap.glass_sources;
        self.glass_rev = snap.glass_rev;
        self.glass_confirmed_segments = snap.glass_confirmed_segments;
        self.glass_confirmed_planes = snap.glass_confirmed_planes;
        self.glass_map_doors = snap.glass_map_doors;
        self.nearest_glass_door_m = snap.nearest_glass_door_m;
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

    pub fn glass_rev(&self) -> u64 {
        self.glass_rev
    }

    pub fn glass_source_counts(&self) -> (usize, usize, usize) {
        self.glass_sources
    }

    pub fn glass_confirmed_segments(&self) -> &[([f64; 2], [f64; 2], f64)] {
        &self.glass_confirmed_segments
    }

    pub fn glass_confirmed_planes(&self) -> &[([f64; 2], [f64; 2], f64, f64, bool)] {
        &self.glass_confirmed_planes
    }

    pub fn glass_map_door_stats(&self) -> (usize, usize) {
        self.glass_map_doors
    }

    pub fn nearest_glass_door_m(&self) -> Option<f64> {
        self.nearest_glass_door_m
    }

    pub fn predicted_volume_count(&self) -> usize {
        self.grid.predictions.len()
    }

    fn grid_ctx(
        &mut self,
        robot_pos: [f64; 3],
    ) -> (&mut SceneGridCache, LocalMapMeta, Option<LocalMapPackSource<'_>>) {
        self.ensure_initialized(robot_pos);
        (&mut self.grid, self.meta, None)
    }

    fn safety_pack_pos(&self, input: &LtNavFinalEvalInput) -> [f64; 3] {
        input.pose_pos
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
        self.ensure_initialized(pos);
        let meta = self.meta;
        self.grid.with_grid_view_opts(
            meta,
            None,
            pos,
            yaw,
            geofence,
            true,
            true,
            false,
            mono_s,
            |view| {
                if let (Some(v), Some(hits)) = (view, bounds) {
                    let grid = v.grid.clone().with_hit_bounds(hits);
                    let mut next = grid.view(v.bits);
                    if v.has_surface_layers() {
                        next = next
                            .with_surface_layers(v.support_bits, v.obstacle_bits, v.known_free_bits)
                            .with_surface_layer_cols(v.support_z_cols, v.obstacle_z_cols);
                        if let Some(cache) = v.support_cache {
                            next = next.with_support_cache(cache);
                        }
                    }
                    f(Some(next))
                } else {
                    f(view)
                }
            },
        )
    }
}

impl_scene_grid_methods!(AsyncObstacleScene);
impl_nav_scene_forwarding!(AsyncObstacleScene, |s| Self::generation(s));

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
    use lingtu_nav_core::scan_grid::build_z_cols_u128;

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

    // Bug 2: confirmed drop-off (`SupportQuery::Blocked`) must remain blocked during
    // stair-slope local detours instead of being downgraded to free air, and target
    // clearance must check the path approach yaw rather than fixed initial robot_yaw.
    #[test]
    fn detour_blocks_stair_cliff() {
        let mut cfg = NavdConfig::default();
        cfg.obstacle_voxel_size_m = 0.05;
        cfg.collision_cylinder_radius_m = 0.25;
        cfg.collision_cylinder_offset_m = 0.19;
        cfg.collision_clearance_below_m = 0.10;
        cfg.collision_clearance_above_m = 0.24;
        cfg.octo_options.support_height_m = 0.35;

        let (sx, sy, sz, res) = (120usize, 80usize, 48usize, 0.05_f64);
        let plane = sx * sy;
        let bytes = (plane * sz).div_ceil(8);
        let meta = LocalMapMeta {
            size_x: sx,
            size_y: sy,
            size_z: sz,
            resolution_m: res,
            min_xyz: [-1.0, -2.0, -0.40],
            max_xyz: [5.0, 2.0, 2.00],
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
        let mut sup = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let slope = 0.425_f64; // rises +0.85 m over 2.0 m -> stair_slope = true
        for ix in 0..sx {
            let wx = meta.min_xyz[0] + (ix as f64 + 0.5) * res;
            let floor_z = (wx.max(0.0) * slope).min(1.40);
            let iz_f = ((floor_z - meta.min_xyz[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
            let in_cliff = (0.75..=1.25).contains(&wx);
            for iy in 0..sy {
                if in_cliff {
                    for iz in 0..iz_f.saturating_sub(6) {
                        set_bit(&mut kf, ix, iy, iz);
                    }
                } else {
                    set_bit(&mut sup, ix, iy, iz_f);
                }
            }
        }
        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);

        let sh = cfg.body_profile_3d().support_height_m;
        let mut cache = SceneGridCache::new(&cfg, bytes);
        cache.inflated_bits = Arc::new(vec![0u8; bytes]);
        cache.measured_bits = Arc::new(vec![0u8; bytes]);
        cache.support_bits = Arc::new(sup);
        cache.obstacle_bits = Arc::new(obs);
        cache.known_free_bits = Arc::new(kf);
        cache.support_z_cols = Arc::new(sup_cols);
        cache.obstacle_z_cols = Arc::new(obs_cols);

        let geofence = GeofenceStore::new(None);
        let start = [0.0, 0.0, sh];
        let target = [2.0, 0.0, 0.85 + sh];
        let res_blocked = cache.plan_local_detour_with_budget(
            meta, None, start, 0.0, target, &geofence, false, 1.0, 4000, 0.25,
        );
        assert!(
            res_blocked.is_none(),
            "wall-to-wall confirmed cliff on stair slope must not be downgraded to free air: {res_blocked:?}"
        );
    }

    // Bug 2b: target_occ checks the detour's approach heading instead of initial robot_yaw.
    #[test]
    fn detour_target_approach_yaw() {
        let mut cfg = NavdConfig::default();
        cfg.obstacle_voxel_size_m = 0.05;
        cfg.collision_cylinder_radius_m = 0.22;
        cfg.collision_cylinder_offset_m = 0.24;
        cfg.lower_body_half_length_m = 0.50;
        cfg.lower_body_half_width_m = 0.22;
        cfg.collision_clearance_below_m = 0.10;
        cfg.collision_clearance_above_m = 0.30;
        cfg.octo_options.support_height_m = 0.35;

        let (sx, sy, sz, res) = (100usize, 100usize, 32usize, 0.05_f64);
        let plane = sx * sy;
        let bytes = (plane * sz).div_ceil(8);
        let meta = LocalMapMeta {
            size_x: sx,
            size_y: sy,
            size_z: sz,
            resolution_m: res,
            min_xyz: [-1.5, -1.5, -0.20],
            max_xyz: [3.5, 3.5, 1.40],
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
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let fz = ((0.0 - meta.min_xyz[2]) / res).round() as usize;
        for ix in 0..sx {
            for iy in 0..sy {
                set_bit(&mut sup, ix, iy, fz);
            }
        }
        // Narrow +Y corridor (walls at x = +-0.38 for y in [1.10, 2.30]): fits width=0.22
        // along approach yaw +pi/2, but collides with length=0.50 at initial robot_yaw=0.0.
        let wx_l = ((-0.38 - meta.min_xyz[0]) / res).floor() as usize;
        let wx_r = ((0.38 - meta.min_xyz[0]) / res).floor() as usize;
        let wy0 = ((1.10 - meta.min_xyz[1]) / res).floor() as usize;
        let wy1 = ((2.30 - meta.min_xyz[1]) / res).floor() as usize;
        for iy in wy0..=wy1 {
            for iz in (fz + 2)..(fz + 12) {
                set_bit(&mut obs, wx_l, iy, iz);
                set_bit(&mut obs, wx_r, iy, iz);
            }
        }
        // Small obstacle at (0.0, 0.55) so straight shortcut does not fire and A* runs.
        let bx = ((0.0 - meta.min_xyz[0]) / res).floor() as usize;
        let by = ((0.55 - meta.min_xyz[1]) / res).floor() as usize;
        for iz in (fz + 2)..(fz + 12) {
            set_bit(&mut obs, bx, by, iz);
        }

        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
        let sh = cfg.body_profile_3d().support_height_m;
        let mut cache = SceneGridCache::new(&cfg, bytes);
        cache.inflated_bits = Arc::new(vec![0u8; bytes]);
        cache.measured_bits = Arc::new(vec![0u8; bytes]);
        cache.support_bits = Arc::new(sup);
        cache.obstacle_bits = Arc::new(obs.clone());
        cache.known_free_bits = Arc::new(kf);
        cache.support_z_cols = Arc::new(sup_cols);
        cache.obstacle_z_cols = Arc::new(obs_cols);

        let geofence = GeofenceStore::new(None);
        let start = [0.0, 0.0, sh];
        // Pick target = 1.92 m so it stays > 0.08 m past the last 0.25 m thinned waypoint.
        let target = [0.0, 1.92, sh];
        let path = cache
            .plan_local_detour_with_budget(
                meta, None, start, 0.0, target, &geofence, false, 1.0, 4000, 0.25,
            )
            .expect("detour into +Y corridor should succeed");
        let last = *path.last().unwrap();
        assert!(
            (last[0] - target[0]).hypot(last[1] - target[1]) < 1e-6,
            "target clear at +pi/2 approach yaw (blocked at robot_yaw=0) must append exact target, got {last:?}"
        );

        // Now add a back wall at y = 2.28 (0.36 m past target): clear at yaw=0.0 (width=0.22),
        // blocked at approach yaw +pi/2 (length=0.50). Target must NOT be appended.
        let back_y = ((2.28 - meta.min_xyz[1]) / res).floor() as usize;
        for ix in wx_l..=wx_r {
            for iz in (fz + 2)..(fz + 12) {
                set_bit(&mut obs, ix, back_y, iz);
            }
        }
        let mut obs_cols2 = Vec::new();
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols2);
        cache.obstacle_bits = Arc::new(obs);
        cache.obstacle_z_cols = Arc::new(obs_cols2);
        cache.last_map_gen = u64::MAX;
        if let Some(path2) = cache.plan_local_detour_with_budget(
            meta, None, start, 0.0, target, &geofence, false, 1.0, 4000, 0.25,
        ) {
            let last2 = *path2.last().unwrap();
            assert!(
                (last2[0] - target[0]).hypot(last2[1] - target[1]) > 0.02,
                "target blocked at +pi/2 approach yaw must not append exact target, got {last2:?}"
            );
        }
    }

    // ObstacleScene3D must keep span_xy a multiple of 8 so LocalObstacleMap fast paths stay enabled.
    #[test]
    fn span_xy_eight_aligned() {
        for res in [0.04, 0.05, 0.08, 0.10, 0.15, 0.20] {
            let mut cfg = NavdConfig::default();
            cfg.obstacle_voxel_size_m = res;
            let scene = ObstacleScene3D::new(&cfg);
            let meta = scene.local_map.meta();
            assert_eq!(meta.size_x % 8, 0, "size_x={} not 8-aligned at res={res}", meta.size_x);
            assert_eq!(meta.size_y % 8, 0, "size_y={} not 8-aligned at res={res}", meta.size_y);
            if (res - 0.08).abs() < 1e-9 {
                assert_eq!(meta.size_x, 136);
            }
        }
    }

    // PlanJobQueue must apply coalesced ClearObserved before PlanGoal/PlanWaypointChain and PlanQuery.
    #[test]
    fn plan_queue_priority_coalesce() {
        let mut q = PlanJobQueue::default();
        let col = |x: f64| ObservedClearColumn {
            x,
            y: 0.0,
            floor_z: 0.0,
            clear_min_z: 0.1,
            clear_max_z: 1.0,
        };
        let id = MlsMapIdentity::new("m1", 1, "map");
        let opts = default_planner_config();
        let zero_pose = mls_pose([0.0, 0.0, 0.35], 0.0);

        q.push(PlanWorkerJob::ClearObserved {
            map_id: "m1".into(),
            content_epoch: 1,
            columns: vec![col(1.0)],
        });
        q.push(PlanWorkerJob::PlanQuery {
            request_id: "q1".into(),
            map_path: PathBuf::from("m.pcd"),
            identity: id.clone(),
            start: zero_pose,
            goal: zero_pose,
            options: opts,
            no_go: Vec::new(),
            live_obstacles: Vec::new(),
            terrain_semantics: None,
        });
        q.push(PlanWorkerJob::ClearObserved {
            map_id: "m1".into(),
            content_epoch: 1,
            columns: vec![col(2.0), col(3.0)],
        });
        q.push(PlanWorkerJob::PlanGoal {
            goal_epoch: 7,
            task_id: "t1".into(),
            request_id: "g1".into(),
            map_path: PathBuf::from("m.pcd"),
            identity: id,
            start: zero_pose,
            goal: zero_pose,
            options: opts,
            no_go: Vec::new(),
            temporary_overlay: TemporaryOverlay::default(),
            live_obstacles: Vec::new(),
            terrain_semantics: None,
            cancel: Arc::new(AtomicBool::new(false)),
        });

        match q.pop_next() {
            Some(PlanWorkerJob::ClearObserved { columns, .. }) => assert_eq!(columns.len(), 3),
            _ => panic!("expected coalesced ClearObserved first"),
        }
        assert!(matches!(q.pop_next(), Some(PlanWorkerJob::PlanGoal { goal_epoch: 7, .. })));
        assert!(matches!(q.pop_next(), Some(PlanWorkerJob::PlanQuery { ref request_id, .. }) if request_id == "q1"));
        assert!(q.pop_next().is_none());
    }

    // Startup or map-switch Prewarm must run before queued ClearObserved so cleared columns
    // are applied onto the prepared target map instead of being discarded.
    #[test]
    fn prewarm_runs_before_clear_observed() {
        let mut q = PlanJobQueue::default();
        let col = |x: f64| ObservedClearColumn {
            x,
            y: 0.0,
            floor_z: 0.0,
            clear_min_z: 0.22,
            clear_max_z: 0.99,
        };
        let id = MlsMapIdentity::new("m2", 2, "map");
        let opts = default_planner_config();
        let zero_pose = mls_pose([0.0, 0.0, 0.35], 0.0);

        q.push(PlanWorkerJob::PlanQuery {
            request_id: "q1".into(),
            map_path: PathBuf::from("m2.pcd"),
            identity: id.clone(),
            start: zero_pose,
            goal: zero_pose,
            options: opts,
            no_go: Vec::new(),
            live_obstacles: Vec::new(),
            terrain_semantics: None,
        });
        q.push(PlanWorkerJob::ClearObserved {
            map_id: "m2".into(),
            content_epoch: 2,
            columns: vec![col(1.0)],
        });
        q.push(PlanWorkerJob::Prewarm {
            request_id: "pw1".into(),
            map_path: PathBuf::from("m2.pcd"),
            identity: id.clone(),
            options: opts,
        });
        q.push(PlanWorkerJob::PlanGoal {
            goal_epoch: 9,
            task_id: "t2".into(),
            request_id: "g2".into(),
            map_path: PathBuf::from("m2.pcd"),
            identity: id,
            start: zero_pose,
            goal: zero_pose,
            options: opts,
            no_go: Vec::new(),
            temporary_overlay: TemporaryOverlay::default(),
            live_obstacles: Vec::new(),
            terrain_semantics: None,
            cancel: Arc::new(AtomicBool::new(false)),
        });
        q.push(PlanWorkerJob::ClearObserved {
            map_id: "m2".into(),
            content_epoch: 2,
            columns: vec![col(2.0)],
        });

        assert!(matches!(q.pop_next(), Some(PlanWorkerJob::Prewarm { ref request_id, .. }) if request_id == "pw1"));
        match q.pop_next() {
            Some(PlanWorkerJob::ClearObserved { map_id, content_epoch, columns }) => {
                assert_eq!(map_id, "m2");
                assert_eq!(content_epoch, 2);
                assert_eq!(columns.len(), 2);
            }
            _ => panic!("expected coalesced ClearObserved immediately after Prewarm"),
        }
        assert!(matches!(q.pop_next(), Some(PlanWorkerJob::PlanGoal { goal_epoch: 9, .. })));
        assert!(matches!(q.pop_next(), Some(PlanWorkerJob::PlanQuery { ref request_id, .. }) if request_id == "q1"));
        assert!(q.pop_next().is_none());
    }

    // SceneGridCache keeps DynAStar unallocated on startup and on unobstructed corridors,
    // allocating its search pool lazily only when a corridor obstacle requires A*.
    #[test]
    fn lazy_dyn_astar_direct_corridor() {
        let cfg = NavdConfig::default();
        let (sx, sy, sz, res) = (80usize, 80usize, 24usize, 0.08_f64);
        let plane = sx * sy;
        let bytes = (plane * sz).div_ceil(8);
        let meta = LocalMapMeta {
            size_x: sx,
            size_y: sy,
            size_z: sz,
            resolution_m: res,
            min_xyz: [-1.0, -3.2, -0.20],
            max_xyz: [5.4, 3.2, 1.72],
            generation: 1,
            occupied_cells: 0,
            inflated_cells: 0,
            known_free_cells: 0,
            bitmap_bytes: bytes,
            hit_bounds_count: 0,
        };
        let mut cache = SceneGridCache::new(&cfg, bytes);
        assert!(cache.dyn_astar.is_none());

        let geofence = GeofenceStore::new(None);
        let start = [0.0, 0.0, 0.35];
        let target = [2.0, 0.0, 0.35];
        let direct = cache
            .plan_local_detour_with_budget(
                meta, None, start, 0.0, target, &geofence, false, 1.0, 600, 0.05,
            )
            .expect("open corridor succeeds via direct fast-path");
        assert!(cache.dyn_astar.is_none(), "open corridor must not allocate DynAStar");
        assert!((direct.last().unwrap()[0] - target[0]).abs() < 1e-6);

        // Place an inflated pillar blocking the straight chord around x = 1.0, y = 0.0.
        let mut inf = vec![0u8; bytes];
        let px = ((1.0 - meta.min_xyz[0]) / res).floor() as usize;
        let py = ((0.0 - meta.min_xyz[1]) / res).floor() as usize;
        for ix in (px - 2)..=(px + 2) {
            for iy in (py - 3)..=(py + 3) {
                for iz in 3..12 {
                    let lin = iz * plane + iy * sx + ix;
                    inf[lin >> 3] |= 1u8 << (lin & 7);
                }
            }
        }
        cache.inflated_bits = Arc::new(inf);
        cache.last_map_gen = u64::MAX;
        let detour = cache
            .plan_local_detour_with_budget(
                meta, None, start, 0.0, target, &geofence, false, 1.0, 1200, 0.10,
            )
            .expect("blocked corridor detours via lazy DynAStar");
        assert!(cache.dyn_astar.is_some(), "blocked corridor must lazily initialize DynAStar");
        assert!(detour.iter().map(|p| p[1].abs()).fold(0.0_f64, f64::max) > 0.15);
    }

    // Both ObstacleScene3D and AsyncObstacleScene must attach a valid SupportSurfaceCache
    // when surface layers are active, and glass overlay points must appear in obs_z_cols
    // and SupportSurfaceCache::obs_block4_z.
    #[test]
    fn support_cache_wired_scenes() {
        let mut cfg = NavdConfig::default();
        cfg.obstacle_voxel_size_m = 0.08;
        cfg.sensor_offset_z_m = 0.35;
        cfg.octo_options.support_height_m = 0.35;

        let mut pts = Vec::new();
        for ix in -12..=18 {
            for iy in -10..=10 {
                pts.push([ix as f32 * 0.08, iy as f32 * 0.08, 0.0]);
            }
        }
        let mut data = Vec::with_capacity(pts.len() * 12);
        for p in &pts {
            data.extend_from_slice(&p[0].to_le_bytes());
            data.extend_from_slice(&p[1].to_le_bytes());
            data.extend_from_slice(&p[2].to_le_bytes());
        }
        let cloud = msg::PointCloud2 {
            header: msg::Header {
                stamp: msg::Time { sec: 1, nanosec: 0 },
                frame_id: "map".into(),
            },
            height: 1,
            width: pts.len() as u32,
            fields: vec![
                msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
                msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
                msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
            ],
            is_bigendian: false,
            point_step: 12,
            row_step: (pts.len() * 12) as u32,
            data,
            is_dense: true,
        };

        let pos = [0.0, 0.0, 0.35];
        let geofence = GeofenceStore::new(None);

        // 1. Sync ObstacleScene3D attaches valid SupportSurfaceCache.
        let mut sync_scene = ObstacleScene3D::new(&cfg);
        sync_scene.ingest_cloud(pos, &cloud, 1.0, 1.0);
        sync_scene.with_grid_view(pos, 0.0, &geofence, false, |view| {
            let v = view.expect("sync view");
            assert!(v.has_surface_layers());
            let sc = v.support_cache.expect("sync scene must attach SupportSurfaceCache");
            assert!(sc.is_valid_for(v.grid));
            assert!(sc.obs_block4_z.iter().all(|&b| b == 0), "flat floor has no obstacles");
        });

        // 2. Glass overlay points stamp into obstacle_z_cols and SupportSurfaceCache::obs_block4_z.
        let meta = sync_scene.local_map.meta();
        let mut inf = vec![0u8; meta.bitmap_bytes];
        let mut meas = vec![0u8; meta.bitmap_bytes];
        let mut sup = Vec::new();
        let mut obs = Vec::new();
        let mut kf = Vec::new();
        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        let glass_pts = [[1.0, 0.0, 0.35], [1.0, 0.0, 0.45]];
        let has_ov = pack_local_map_with_overlays(
            &mut sync_scene.local_map,
            &mut sync_scene.classifier,
            &mut sync_scene.scratch_raw_meas,
            &mut sync_scene.scratch_meas_cols,
            &mut sync_scene.scratch_kf_cols,
            &mut sync_scene.scratch_rf_cols,
            sync_scene.surface_cfg,
            pos,
            &[],
            &glass_pts,
            &mut inf,
            &mut meas,
            &mut sup,
            &mut obs,
            &mut kf,
            &mut sup_cols,
            &mut obs_cols,
        );
        assert!(has_ov);
        let mut ref_obs_cols = Vec::new();
        let mut ref_sup_cols = Vec::new();
        build_z_cols_u128(&obs, meta.size_x, meta.size_y, meta.size_z, &mut ref_obs_cols);
        build_z_cols_u128(&sup, meta.size_x, meta.size_y, meta.size_z, &mut ref_sup_cols);
        assert_eq!(obs_cols, ref_obs_cols, "glass obs_z_cols must match obstacle_bits");
        assert_eq!(sup_cols, ref_sup_cols, "glass sup_z_cols must match support_bits");
        assert!(obs_cols.iter().any(|&c| c != 0), "glass barrier must populate obs_z_cols");
        let g_grid = sync_scene.grid.cached_grid.as_ref().expect("cached grid");
        let mut g_cache = SupportSurfaceCache::new();
        g_cache.rebuild_into(g_grid, &sup_cols, &obs_cols, &kf);
        assert!(
            g_cache.obs_block4_z.iter().any(|&b| b != 0),
            "glass barrier must appear in SupportSurfaceCache::obs_block4_z"
        );

        // 3. AsyncObstacleScene publishes and attaches valid SupportSurfaceCache.
        let mut async_scene = AsyncObstacleScene::new(&cfg);
        async_scene.submit_cloud_transformed(pos, cloud, None, None, 1.0, 1.0);
        let deadline = std::time::Instant::now() + Duration::from_secs(2);
        while std::time::Instant::now() < deadline && async_scene.last_cloud_mono_s() != Some(1.0) {
            async_scene.poll_snapshot();
            thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(async_scene.last_cloud_mono_s(), Some(1.0));
        async_scene.with_grid_view(pos, 0.0, &geofence, false, |view| {
            let v = view.expect("async view");
            assert!(v.has_surface_layers());
            let sc = v.support_cache.expect("async scene must attach SupportSurfaceCache");
            assert!(sc.is_valid_for(v.grid));
        });
    }

    // Column extractors must sample at 0.10 m resolution so adjacent 0.10 m indoor MLS cells
    // are both populated instead of leaving a 0.20 m checkerboard gap.
    #[test]
    fn extract_cols_use_ten_cm_res() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let origin = [0.0, 0.0, 0.35];

        let mut pts = Vec::new();
        // Flat floor along corridor + wall at x=2.0 spanning y in [-0.30, 0.30], z in [0.25, 0.75].
        for ix in 4..=40 {
            for iy in -8..=8 {
                pts.push([ix as f32 * 0.05, iy as f32 * 0.05, 0.0_f32]);
            }
        }
        for iy in -6..=6 {
            for iz in 5..=15 {
                pts.push([2.0_f32, iy as f32 * 0.05, iz as f32 * 0.05]);
            }
        }
        let mut data = Vec::with_capacity(pts.len() * 12);
        for p in &pts {
            data.extend_from_slice(&p[0].to_le_bytes());
            data.extend_from_slice(&p[1].to_le_bytes());
            data.extend_from_slice(&p[2].to_le_bytes());
        }
        let cloud = msg::PointCloud2 {
            header: msg::Header {
                stamp: msg::Time { sec: 1, nanosec: 0 },
                frame_id: "map".into(),
            },
            height: 1,
            width: pts.len() as u32,
            fields: vec![
                msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
                msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
                msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
            ],
            is_bigendian: false,
            point_step: 12,
            row_step: (pts.len() * 12) as u32,
            data,
            is_dense: true,
        };

        scene.ingest_cloud(origin, &cloud, 1.0, 1.0);

        let obs_cols = scene.live_obstacle_columns();
        let has_obs_y0 = obs_cols.iter().any(|c| (c[0] - 2.05).abs() < 0.06 && (c[1] - 0.05).abs() < 0.02);
        let has_obs_y1 = obs_cols.iter().any(|c| (c[0] - 2.05).abs() < 0.06 && (c[1] - 0.15).abs() < 0.02);
        assert!(
            has_obs_y0 && has_obs_y1,
            "live_obstacle_columns must populate adjacent 0.10 m cells (y=0.05, 0.15): {obs_cols:?}"
        );

        let clear_cols = scene.extract_observed_clear_columns(origin, 0.0);
        let has_clr_x0 = clear_cols.iter().any(|c| (c.x - 0.95).abs() < 0.02 && (c.y - 0.05).abs() < 0.02);
        let has_clr_x1 = clear_cols.iter().any(|c| (c.x - 1.05).abs() < 0.02 && (c.y - 0.05).abs() < 0.02);
        assert!(
            has_clr_x0 && has_clr_x1,
            "extract_observed_clear_columns must populate adjacent 0.10 m cells (x=0.95, 1.05): count={}",
            clear_cols.len()
        );
    }
}

