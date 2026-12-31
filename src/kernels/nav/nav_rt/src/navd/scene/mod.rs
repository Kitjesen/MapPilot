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


mod async_scene;
mod global_worker;
mod grid_cache;

pub use async_scene::AsyncObstacleScene;
pub use global_worker::{
    append_stitched_leg, ChainMilestone, ChainPlanOutcome, GlobalPlanWorker,
    MultiQueryOutcome, PlanWorkerJob, PlanWorkerReply,
};
use grid_cache::{invalidate_support_cache, pack_local_map_with_overlays};
pub(crate) use grid_cache::{LocalMapPackSource, SceneGridCache};

#[cfg(test)]
use global_worker::PlanJobQueue;
#[cfg(test)]
mod tests;
