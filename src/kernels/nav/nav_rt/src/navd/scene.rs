//! 3D local obstacle scene, scan grid cache, and async global/scene workers.

use super::*;
use crate::depth_supplement::DepthSupplementFilter;
use crate::glass_guard::{CameraModel2d, GlassGuardDetector, GlassMask2d};
use crate::specular_glass::SpecularGlassDetector;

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
    fn make_grid_cfg(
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

struct VirtualBarrierPatch {
    points: Vec<[f64; 3]>,
    center_xy: [f64; 2],
    expires_s: f64,
}

/// VP-Nav proprioceptive contact guard (arXiv:2112.02094):
/// Detects sustained translation-command vs odometry displacement mismatch when forward
/// perception reports clear (signature of transparent glass / thin unobserved barriers),
/// injecting a bounded TTL 3D virtual obstacle patch overlaid non-destructively onto the
/// inflated/measured grid without mutating LiDAR log-odds.
pub struct ProprioceptiveBarrierGuard {
    enabled: bool,
    window_start_s: Option<f64>,
    window_start_pos: [f64; 2],
    expected_disp_m: f64,
    cmd_dir_sum: [f64; 2],
    last_mono_s: Option<f64>,
    last_inject_s: f64,
    patches: Vec<VirtualBarrierPatch>,
    flat_points: Vec<[f64; 3]>,
    inject_count: u64,
    rev: u64,
}

impl Default for ProprioceptiveBarrierGuard {
    fn default() -> Self {
        Self {
            enabled: true,
            window_start_s: None,
            window_start_pos: [0.0, 0.0],
            expected_disp_m: 0.0,
            cmd_dir_sum: [0.0, 0.0],
            last_mono_s: None,
            last_inject_s: -100.0,
            patches: Vec::new(),
            flat_points: Vec::new(),
            inject_count: 0,
            rev: 0,
        }
    }
}

impl ProprioceptiveBarrierGuard {
    const WINDOW_S: f64 = 0.30;
    const MIN_CMD_SPEED: f64 = 0.24;
    const MIN_EXPECTED_DISP_M: f64 = 0.095;
    const MAX_ACTUAL_DISP_M: f64 = 0.025;
    const MAX_PROGRESS_RATIO: f64 = 0.20;
    const SAME_SPOT_COOLDOWN_S: f64 = 0.95;
    const ADJACENT_COOLDOWN_S: f64 = 0.35;
    const PATCH_TTL_S: f64 = 25.0;
    const MAX_PATCHES: usize = 8;

    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
        if !enabled {
            self.reset_window();
            if !self.patches.is_empty() {
                self.patches.clear();
                self.flat_points.clear();
                self.rev = self.rev.wrapping_add(1);
            }
        }
    }

    pub fn clear(&mut self) {
        self.reset_window();
        self.last_mono_s = None;
        self.last_inject_s = -100.0;
        self.patches.clear();
        self.flat_points.clear();
        self.rev = self.rev.wrapping_add(1);
    }

    #[inline]
    pub fn points(&self) -> &[[f64; 3]] {
        &self.flat_points
    }

    #[inline]
    pub fn rev(&self) -> u64 {
        self.rev
    }

    #[inline]
    pub fn inject_count(&self) -> u64 {
        self.inject_count
    }

    fn reset_window(&mut self) {
        self.window_start_s = None;
        self.expected_disp_m = 0.0;
        self.cmd_dir_sum = [0.0, 0.0];
    }

    pub fn prune(&mut self, mono_s: f64) -> bool {
        if !mono_s.is_finite() || self.patches.is_empty() {
            return false;
        }
        let before = self.patches.len();
        self.patches.retain(|p| mono_s <= p.expires_s);
        if self.patches.len() != before {
            self.rebuild_flat();
            self.rev = self.rev.wrapping_add(1);
            true
        } else {
            false
        }
    }

    fn rebuild_flat(&mut self) {
        self.flat_points.clear();
        for p in &self.patches {
            self.flat_points.extend_from_slice(&p.points);
        }
    }

    /// Update the proprioceptive stall monitor; returns `Some((dir_x, dir_y))` when a sustained
    /// unobserved physical contact is detected and ready for barrier injection.
    fn update_detector(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        cmd: LtNavTwist,
        safety_stopped: bool,
        mono_s: f64,
    ) -> Option<[f64; 2]> {
        if !self.enabled || !mono_s.is_finite() || !pos[0].is_finite() || !pos[1].is_finite() {
            return None;
        }
        let dt = match self.last_mono_s {
            Some(prev) if mono_s > prev && (mono_s - prev) <= 0.35 => mono_s - prev,
            Some(prev) if mono_s <= prev => return None,
            _ => {
                self.last_mono_s = Some(mono_s);
                self.reset_window();
                return None;
            }
        };
        self.last_mono_s = Some(mono_s);

        let cmd_spd = if cmd.vx.is_finite() && cmd.vy.is_finite() {
            cmd.vx.hypot(cmd.vy)
        } else {
            0.0
        };
        let cmd_w = if cmd.wz.is_finite() { cmd.wz.abs() } else { 0.0 };
        // Suppress barrier injection during sharp doorway-corner pivots (`cmd_w` dominant)
        // so grazing a glass jamb while turning into an open door never seals the doorway.
        if safety_stopped || cmd_spd < Self::MIN_CMD_SPEED || cmd_spd < 0.85 * cmd_w {
            self.reset_window();
            return None;
        }

        let (sy, cy) = yaw.sin_cos();
        let wx = cmd.vx * cy - cmd.vy * sy;
        let wy = cmd.vx * sy + cmd.vy * cy;
        let w_norm = wx.hypot(wy);
        if w_norm < 1e-6 {
            self.reset_window();
            return None;
        }
        let ux = wx / w_norm;
        let uy = wy / w_norm;

        let Some(t0) = self.window_start_s else {
            self.window_start_s = Some(mono_s);
            self.window_start_pos = [pos[0], pos[1]];
            self.expected_disp_m = cmd_spd * dt;
            self.cmd_dir_sum = [ux * cmd_spd * dt, uy * cmd_spd * dt];
            return None;
        };

        self.expected_disp_m += cmd_spd * dt;
        self.cmd_dir_sum[0] += ux * cmd_spd * dt;
        self.cmd_dir_sum[1] += uy * cmd_spd * dt;

        let dir_len = self.cmd_dir_sum[0].hypot(self.cmd_dir_sum[1]);
        if dir_len < 1e-6 {
            self.reset_window();
            return None;
        }
        let dir = [self.cmd_dir_sum[0] / dir_len, self.cmd_dir_sum[1] / dir_len];
        let actual_along = (pos[0] - self.window_start_pos[0]) * dir[0]
            + (pos[1] - self.window_start_pos[1]) * dir[1];

        // If the robot is genuinely advancing along its command, roll window forward cleanly.
        if actual_along >= Self::MAX_ACTUAL_DISP_M * 1.5 {
            self.window_start_s = Some(mono_s);
            self.window_start_pos = [pos[0], pos[1]];
            self.expected_disp_m = 0.0;
            self.cmd_dir_sum = [0.0, 0.0];
            return None;
        }

        if (mono_s - t0) < Self::WINDOW_S || self.expected_disp_m < Self::MIN_EXPECTED_DISP_M {
            return None;
        }

        let progress_ratio = actual_along.max(0.0) / self.expected_disp_m.max(1e-6);
        self.reset_window();
        if actual_along < Self::MAX_ACTUAL_DISP_M && progress_ratio < Self::MAX_PROGRESS_RATIO {
            Some(dir)
        } else {
            None
        }
    }

    fn inject_patch(
        &mut self,
        pos: [f64; 3],
        dir: [f64; 2],
        ground_z: f64,
        contact_reach_m: f64,
        mono_s: f64,
    ) -> bool {
        let center_xy = [
            pos[0] + contact_reach_m * dir[0],
            pos[1] + contact_reach_m * dir[1],
        ];
        let near_existing = self.patches.iter().any(|p| {
            (p.center_xy[0] - center_xy[0]).hypot(p.center_xy[1] - center_xy[1]) < 0.28
        });
        let cooldown = if near_existing {
            Self::SAME_SPOT_COOLDOWN_S
        } else {
            Self::ADJACENT_COOLDOWN_S
        };
        if mono_s - self.last_inject_s < cooldown {
            return false;
        }
        let px = -dir[1];
        let py = dir[0];
        let mut pts = Vec::with_capacity(15);
        let z0 = (ground_z + 0.20).max(pos[2] - 0.25);
        // Compact tactile patch (+-0.06 m raw -> ~0.68 m inflated): blocks the contacted glass
        // segment without sealing an adjacent 1.00 m doorway when a detour grazes the jamb.
        for lat_i in -1..=1 {
            let lat = (lat_i as f64) * 0.06;
            let x = center_xy[0] + lat * px;
            let y = center_xy[1] + lat * py;
            for zi in 0..5 {
                let z = z0 + (zi as f64) * 0.11;
                pts.push([x, y, z]);
            }
        }
        if self.patches.len() >= Self::MAX_PATCHES {
            self.patches.remove(0);
        }
        self.patches.push(VirtualBarrierPatch {
            points: pts,
            center_xy,
            expires_s: mono_s + Self::PATCH_TTL_S,
        });
        self.last_inject_s = mono_s;
        self.inject_count += 1;
        self.rebuild_flat();
        self.rev = self.rev.wrapping_add(1);
        true
    }
}

pub struct ObstacleScene3D {
    local_map: LocalObstacleMap,
    motion_layer: MotionLayer,
    depth_filter: DepthSupplementFilter,
    depth_rev: u64,
    proprio_guard: ProprioceptiveBarrierGuard,
    glass_detector: SpecularGlassDetector,
    glass_guard: GlassGuardDetector,
    dynamic_cluster_count: usize,
    pub(super) grid: SceneGridCache,
    initialized: bool,
    pub last_cloud_at_s: f64,
    pub last_cloud_mono_s: Option<f64>,
    pub cloud_count: u64,
    scratch_xyzh: Vec<f32>,
    scratch_static_xyzh: Vec<f32>,
    scratch_glass_xyzi: Vec<[f32; 4]>,
    sensor_offset_x_m: f64,
    sensor_offset_y_m: f64,
    sensor_offset_z_m: f64,
    body_from_lidar: Option<RigidTransform>,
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

// Build AABBs for currently observed confirmed dynamic clusters so moving actors are kept
// in MotionLayer predictions instead of leaving static ghost voxels in LocalObstacleMap.
// Never pass unmatched TTL-coasted tracks or predicted volumes here so stopped actors and
// adjacent static walls cannot be carved out of the static map.
fn collect_dynamic_boxes(motion_layer: &MotionLayer, ground_z: f64) -> (Vec<Box3>, Vec<Box3>) {
    let mut filter_boxes = Vec::new();
    let mut clear_boxes = Vec::new();
    let floor_z = ground_z + 0.10;
    const PAD_M: f64 = 0.18;

    for c in motion_layer.observed_dynamic_clusters() {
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
        let mut glass_guard = GlassGuardDetector::default();
        glass_guard.set_enabled(cfg.glass_guard_enabled);
        let grid = SceneGridCache::new(cfg, local_map.meta().bitmap_bytes);
        Self {
            local_map,
            motion_layer,
            depth_filter,
            depth_rev: 0,
            proprio_guard: ProprioceptiveBarrierGuard::default(),
            glass_detector: SpecularGlassDetector::default(),
            glass_guard,
            dynamic_cluster_count: 0,
            grid,
            initialized: false,
            last_cloud_at_s: 0.0,
            last_cloud_mono_s: None,
            cloud_count: 0,
            scratch_xyzh: Vec::new(),
            scratch_static_xyzh: Vec::new(),
            scratch_glass_xyzi: Vec::new(),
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
        self.proprio_guard.clear();
        self.glass_detector.clear();
        self.glass_guard.clear();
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
        self.scratch_xyzh.clear();
        self.scratch_glass_xyzi.clear();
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
        let Some(layout) = cloud.xyz_layout(false, false) else {
            return;
        };
        let (ox, oy, oz, oi, step) = (layout.ox, layout.oy, layout.oz, layout.oi, layout.step);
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
        self.scratch_glass_xyzi.clear();
        for i in 0..n_pts {
            let base = i * step;
            let x = read_f32_le(&cloud.data, base + ox);
            let y = read_f32_le(&cloud.data, base + oy);
            let z = read_f32_le(&cloud.data, base + oz);
            if x.is_finite() && y.is_finite() && z.is_finite() {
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
                let h = (wz - ground_z).max(0.0);
                self.scratch_xyzh.push(wx);
                self.scratch_xyzh.push(wy);
                self.scratch_xyzh.push(wz);
                self.scratch_xyzh.push(h);
                if (0.035..=2.55).contains(&h) {
                    let inten = oi
                        .map(|off| read_f32_le(&cloud.data, base + off))
                        .filter(|v| v.is_finite())
                        .unwrap_or(0.0);
                    self.scratch_glass_xyzi.push([wx, wy, wz, inten]);
                }
            }
        }
        if self.scratch_xyzh.is_empty() {
            return;
        }
        if !self.scratch_glass_xyzi.is_empty() {
            let _ = self.glass_detector.ingest_scan(
                sensor_origin,
                ground_z as f64,
                &self.scratch_glass_xyzi,
                mono_s,
            );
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
        self.grid.conformal_pad_m = self.motion_layer.conformal_quantile_m();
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
        let glass_robot_pos = map_body
            .map(|t| [t.tx, t.ty, t.tz])
            .unwrap_or([sensor_origin[0], sensor_origin[1], ground_z as f64 + self.support_height_m]);
        let _ = self.glass_guard.prune(glass_robot_pos, mono_s);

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

    pub fn set_proprioceptive_barrier_enabled(&mut self, enabled: bool) {
        self.proprio_guard.set_enabled(enabled);
    }

    pub fn virtual_barrier_inject_count(&self) -> u64 {
        self.proprio_guard.inject_count()
    }

    pub fn virtual_barrier_points(&self) -> &[[f64; 3]] {
        self.proprio_guard.points()
    }

    pub fn set_specular_glass_enabled(&mut self, enabled: bool) {
        self.glass_detector.set_enabled(enabled);
    }

    pub fn specular_glass_plane_count(&self) -> usize {
        self.glass_detector.active_plane_count()
    }

    pub fn specular_glass_confirmed_total(&self) -> u64 {
        self.glass_detector.confirmed_planes_total()
    }

    pub fn specular_glass_points(&self) -> &[[f64; 3]] {
        self.glass_detector.points()
    }

    pub fn set_glass_guard_enabled(&mut self, enabled: bool) {
        self.glass_guard.set_enabled(enabled);
    }

    pub fn glass_guard_plane_count(&self) -> usize {
        self.glass_guard.active_plane_count()
    }

    pub fn glass_guard_points(&self) -> &[[f64; 3]] {
        self.glass_guard.points()
    }

    /// Ingest 2D camera glass masks together with the live world-frame LiDAR cloud into the
    /// GlassGuard depth-free 3D plane verifier (`arXiv:2610.02110`).
    #[allow(clippy::too_many_arguments)]
    pub fn ingest_glass_masks(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        camera: &CameraModel2d,
        masks: &[GlassMask2d],
        scan_points: &[f32],
        point_stride: usize,
        mono_s: f64,
    ) -> bool {
        self.glass_guard.ingest_masks_and_scan(
            robot_pos,
            robot_yaw,
            self.last_ground_z,
            camera,
            masks,
            scan_points,
            point_stride,
            mono_s,
        )
    }

    /// Ingest 2D camera glass masks using the most recently ingested world-frame LiDAR scan.
    /// Rejects stale scans (> 0.50 s old or cleared) so post-jump/dropout masks never match old LiDAR.
    pub fn ingest_glass_masks_latest_scan(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        camera: &CameraModel2d,
        masks: &[GlassMask2d],
        mono_s: f64,
    ) -> bool {
        let fresh_scan: &[f32] = if self
            .last_cloud_mono_s
            .is_some_and(|t| (mono_s - t).abs() <= 0.50)
        {
            &self.scratch_xyzh
        } else {
            &[]
        };
        self.glass_guard.ingest_masks_and_scan(
            robot_pos,
            robot_yaw,
            self.last_ground_z,
            camera,
            masks,
            fresh_scan,
            4,
            mono_s,
        )
    }

    fn probe_pose_clear_local(&self, probe: [f64; 3], yaw: f64) -> bool {
        if !self.grid.check_obstacle {
            return true;
        }
        let (sy, cy) = yaw.sin_cos();
        let off = self.grid.cylinder_offset_m;
        let centers = [
            [probe[0] + off * cy, probe[1] + off * sy],
            [probe[0] - off * cy, probe[1] - off * sy],
        ];
        for [cx, cy_p] in centers {
            if self.local_map.is_inflated_at(cx, cy_p, probe[2]) {
                return false;
            }
        }
        let r_lim = self.grid.cylinder_radius_m + self.local_map.meta().resolution_m.max(0.05);
        let r_lim_sq = r_lim * r_lim;
        let z_lo = probe[2] - self.grid.clearance_below_m;
        let z_hi = probe[2] + self.grid.clearance_above_m;
        let overlays = [
            self.depth_filter.confirmed_points(),
            self.proprio_guard.points(),
            self.glass_detector.points(),
            self.glass_guard.points(),
        ];
        for pts in overlays {
            for &[px, py, pz] in pts {
                if pz < z_lo || pz > z_hi {
                    continue;
                }
                for [cx, cy_p] in centers {
                    let dx = px - cx;
                    let dy = py - cy_p;
                    if dx * dx + dy * dy <= r_lim_sq {
                        return false;
                    }
                }
            }
        }
        true
    }

    /// Feed proprioceptive control/odometry feedback into the VP-Nav virtual barrier guard.
    /// Injects a bounded TTL virtual wall patch only when sustained forward/lateral motion is
    /// physically blocked while forward 3D perception still reports clear (glass / thin barrier).
    pub fn record_proprioceptive_feedback(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        cmd: LtNavTwist,
        safety_stopped: bool,
        mono_s: f64,
    ) -> bool {
        let pruned = self.proprio_guard.prune(mono_s);
        let Some(dir) = self
            .proprio_guard
            .update_detector(pos, yaw, cmd, safety_stopped, mono_s)
        else {
            return pruned;
        };
        // Only inject if perception currently reports clear 12 cm ahead along the blocked
        // command direction (never double-inject against visible LiDAR walls).
        let probe = [pos[0] + 0.12 * dir[0], pos[1] + 0.12 * dir[1], pos[2]];
        let clear_ahead = match self.grid.cached_grid.as_ref() {
            Some(g) => {
                let bits = ScanBitmaps {
                    inflated: self.grid.inflated_bits.as_slice(),
                    measured: self.grid.measured_bits.as_slice(),
                };
                g.view(bits).pose_clear(probe, yaw)
            }
            None => self.probe_pose_clear_local(probe, yaw),
        };
        if !clear_ahead {
            return pruned;
        }
        // Place virtual barrier strictly outside the front cylinder's inflated + voxel-quantized
        // footprint (`cyl_off + cyl_rad + voxel_res + 0.04`) so injection NEVER traps the robot
        // in `start_in_collision` on any voxel resolution.
        let vox = self.local_map.meta().resolution_m.max(0.05);
        let reach = self.grid.cylinder_offset_m + self.grid.cylinder_radius_m + vox + 0.04;
        pruned
            | self
                .proprio_guard
                .inject_patch(pos, dir, self.last_ground_z, reach, mono_s)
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

    pub fn set_conformal_max_pad_m(&mut self, max_pad_m: f64) {
        self.motion_layer.set_conformal_max_pad_m(max_pad_m);
        self.grid.conformal_pad_m = self.motion_layer.conformal_quantile_m();
    }

    pub fn conformal_quantile_m(&self) -> f64 {
        self.motion_layer.conformal_quantile_m()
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
            virtual_barrier_points: self.proprio_guard.points(),
            glass_points: self.glass_detector.points(),
            glass_guard_points: self.glass_guard.points(),
            depth_rev: self
                .depth_rev
                .wrapping_add(self.proprio_guard.rev())
                .wrapping_add(self.glass_detector.rev())
                .wrapping_add(self.glass_guard.rev()),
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
            virtual_barrier_points: self.proprio_guard.points(),
            glass_points: self.glass_detector.points(),
            glass_guard_points: self.glass_guard.points(),
            depth_rev: self
                .depth_rev
                .wrapping_add(self.proprio_guard.rev())
                .wrapping_add(self.glass_detector.rev())
                .wrapping_add(self.glass_guard.rev()),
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
            virtual_barrier_points: self.proprio_guard.points(),
            glass_points: self.glass_detector.points(),
            glass_guard_points: self.glass_guard.points(),
            depth_rev: self
                .depth_rev
                .wrapping_add(self.proprio_guard.rev())
                .wrapping_add(self.glass_detector.rev())
                .wrapping_add(self.glass_guard.rev()),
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
            virtual_barrier_points: self.proprio_guard.points(),
            glass_points: self.glass_detector.points(),
            glass_guard_points: self.glass_guard.points(),
            depth_rev: self
                .depth_rev
                .wrapping_add(self.proprio_guard.rev())
                .wrapping_add(self.glass_detector.rev())
                .wrapping_add(self.glass_guard.rev()),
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
            virtual_barrier_points: self.proprio_guard.points(),
            glass_points: self.glass_detector.points(),
            glass_guard_points: self.glass_guard.points(),
            depth_rev: self
                .depth_rev
                .wrapping_add(self.proprio_guard.rev())
                .wrapping_add(self.glass_detector.rev())
                .wrapping_add(self.glass_guard.rev()),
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
            virtual_barrier_points: self.proprio_guard.points(),
            glass_points: self.glass_detector.points(),
            glass_guard_points: self.glass_guard.points(),
            depth_rev: self
                .depth_rev
                .wrapping_add(self.proprio_guard.rev())
                .wrapping_add(self.glass_detector.rev())
                .wrapping_add(self.glass_guard.rev()),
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
            virtual_barrier_points: self.proprio_guard.points(),
            glass_points: self.glass_detector.points(),
            glass_guard_points: self.glass_guard.points(),
            depth_rev: self
                .depth_rev
                .wrapping_add(self.proprio_guard.rev())
                .wrapping_add(self.glass_detector.rev())
                .wrapping_add(self.glass_guard.rev()),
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
            virtual_barrier_points: self.proprio_guard.points(),
            glass_points: self.glass_detector.points(),
            glass_guard_points: self.glass_guard.points(),
            depth_rev: self
                .depth_rev
                .wrapping_add(self.proprio_guard.rev())
                .wrapping_add(self.glass_detector.rev())
                .wrapping_add(self.glass_guard.rev()),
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
            virtual_barrier_points: self.proprio_guard.points(),
            glass_points: self.glass_detector.points(),
            glass_guard_points: self.glass_guard.points(),
            depth_rev: self
                .depth_rev
                .wrapping_add(self.proprio_guard.rev())
                .wrapping_add(self.glass_detector.rev())
                .wrapping_add(self.glass_guard.rev()),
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
            virtual_barrier_points: self.proprio_guard.points(),
            glass_points: self.glass_detector.points(),
            glass_guard_points: self.glass_guard.points(),
            depth_rev: self
                .depth_rev
                .wrapping_add(self.proprio_guard.rev())
                .wrapping_add(self.glass_detector.rev())
                .wrapping_add(self.glass_guard.rev()),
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
    QueryPlanned {
        request_id: String,
        start: [f64; 3],
        goal: [f64; 3],
        result: Result<MlsPlanResult, String>,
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
                        mut temporary_overlay,
                        live_obstacles,
                        cancel,
                    } => {
                        sync_cache_dir(&map_path);
                        let _ = session.prepare(&map_path, &identity, &options, || {
                            cancel.load(AtomicOrdering::Relaxed)
                        });
                        if !live_obstacles.is_empty() {
                            let room = MAX_TEMPORARY_BLOCKED_REGIONS
                                .saturating_sub(temporary_overlay.blocked_regions.len())
                                .min(48);
                            let live_regions = session.filter_live_obstacles_to_regions(
                                &identity.map_id,
                                identity.content_epoch,
                                start.point,
                                &options,
                                &live_obstacles,
                                room,
                            );
                            if !live_regions.is_empty() {
                                temporary_overlay.blocked_regions.extend(live_regions);
                                temporary_overlay.revision = temporary_overlay.revision.max(1);
                                temporary_overlay.frame_epoch =
                                    temporary_overlay.frame_epoch.max(1);
                                temporary_overlay.obstacle_generation =
                                    temporary_overlay.obstacle_generation.max(1);
                            }
                        }
                        let req = MlsPlanRequest {
                            start,
                            goal,
                            options,
                            temporary_overlay,
                        };
                        let result = session
                            .run(&map_path, &identity, &req, &no_go, || {
                                cancel.load(AtomicOrdering::Relaxed)
                            })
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
                    } => {
                        sync_cache_dir(&map_path);
                        let _ = session.prepare(&map_path, &identity, &options, || false);
                        let mut temporary_overlay = TemporaryOverlay::default();
                        if !live_obstacles.is_empty() {
                            let live_regions = session.filter_live_obstacles_to_regions(
                                &identity.map_id,
                                identity.content_epoch,
                                start.point,
                                &options,
                                &live_obstacles,
                                48,
                            );
                            if !live_regions.is_empty() {
                                temporary_overlay.blocked_regions = live_regions;
                                temporary_overlay.revision = 1;
                                temporary_overlay.frame_epoch = 1;
                                temporary_overlay.obstacle_generation = 1;
                            }
                        }
                        let req = MlsPlanRequest {
                            start,
                            goal,
                            options,
                            temporary_overlay,
                        };
                        let result = session
                            .run(&map_path, &identity, &req, &no_go, || false)
                            .map_err(|e| e.0);
                        let _ = rep_tx.send(PlanWorkerReply::QueryPlanned {
                            request_id,
                            start: [start.point.x, start.point.y, start.point.z],
                            goal: [goal.point.x, goal.point.y, goal.point.z],
                            result,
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
    pub(crate) virtual_barrier_points: &'a [[f64; 3]],
    pub(crate) glass_points: &'a [[f64; 3]],
    pub(crate) glass_guard_points: &'a [[f64; 3]],
    pub(crate) depth_rev: u64,
}

#[allow(clippy::too_many_arguments)]
fn pack_local_map_with_negatives(
    local_map: &mut LocalObstacleMap,
    cloud_count: u64,
    ground_z: f64,
    robot_xy: [f64; 2],
    mapped_path: &[[f64; 3]],
    support_height_m: f64,
    depth_points: &[[f64; 3]],
    virtual_barrier_points: &[[f64; 3]],
    glass_points: &[[f64; 3]],
    glass_guard_points: &[[f64; 3]],
    inf: &mut [u8],
    meas: &mut [u8],
) {
    local_map.pack_inflated(inf);
    local_map.pack_measured(meas);
    if cloud_count > 0 {
        let _ = local_map.overlay_negative_obstacles_live_with_path(
            ground_z,
            robot_xy,
            mapped_path,
            support_height_m,
            inf,
            meas,
        );
    }
    if !depth_points.is_empty() {
        let _ = local_map.overlay_points(depth_points, inf, meas);
    }
    if !virtual_barrier_points.is_empty() {
        let _ = local_map.overlay_points(virtual_barrier_points, inf, meas);
    }
    if !glass_points.is_empty() {
        let _ = local_map.overlay_points(glass_points, inf, meas);
    }
    if !glass_guard_points.is_empty() {
        let _ = local_map.overlay_points(glass_guard_points, inf, meas);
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
    pub(crate) conformal_pad_m: f64,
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
            conformal_pad_m: 0.0,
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
        self.conformal_pad_m = 0.0;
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
                src.virtual_barrier_points,
                src.glass_points,
                src.glass_guard_points,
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
        let cp = if include_predictions {
            self.conformal_pad_m
        } else {
            0.0
        };
        let view = self
            .cached_grid
            .as_ref()
            .map(|g| g.view(bits).with_conformal_pad(cp));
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

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn evaluate_safety(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        input: &LtNavFinalEvalInput,
        geofence: &GeofenceStore,
        enforce_autonomy_braking: bool,
        mono_s: f64,
    ) -> LtNavCmdSafetyDecision {
        self.evaluate_safety_pitched(
            meta,
            pack_source,
            input,
            geofence,
            enforce_autonomy_braking,
            mono_s,
            0.0,
            0.0,
        )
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
        let bits = ScanBitmaps {
            inflated: self.inflated_bits.as_slice(),
            measured: self.measured_bits.as_slice(),
        };
        let view = self.cached_grid.as_ref().map(|g| g.view(bits));
        let mut decision = evaluate_final_safety_with_grid_pitched(
            input,
            view.as_ref(),
            pose_pitch,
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
                let measured_non_finite = !input.measured.vx.is_finite()
                    || !input.measured.vy.is_finite()
                    || !input.measured.wz.is_finite();
                let measured_blocked = input.measured_velocity_valid != 0
                    && (measured_non_finite
                        || ((linear_speed(input.measured) > 1e-3 || input.measured.wz.abs() > 1e-3)
                            && g.braking_occupancy_pitched(
                                input.pose_pos,
                                input.pose_yaw,
                                pose_pitch,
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
                        pose_pitch,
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
                                if decision.cmd.wz.abs() > 0.05 {
                                    let turn_scale = g.braking_scale_pitched(
                                        input.pose_pos,
                                        input.pose_yaw,
                                        pose_pitch,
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
    skip_negative_obstacles: bool,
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
    intr: DepthIntrinsics,
    map_body: RigidTransform,
    mono_s: f64,
}

struct ProprioFeedbackJob {
    pos: [f64; 3],
    yaw: f64,
    cmd: LtNavTwist,
    safety_stopped: bool,
    mono_s: f64,
}

struct GlassMasksJob {
    robot_pos: [f64; 3],
    robot_yaw: f64,
    camera: CameraModel2d,
    masks: Vec<GlassMask2d>,
    mono_s: f64,
}

struct SceneWorkerInput {
    shutdown: bool,
    clear_epoch: u64,
    init_pos: Option<[f64; 3]>,
    latest_cloud: Option<CloudIngestJob>,
    latest_depth: Option<DepthIngestJob>,
    latest_proprio: Option<ProprioFeedbackJob>,
    latest_glass_masks: Option<GlassMasksJob>,
    prune_depth_mono_s: Option<f64>,
    mapped_support_path: Option<Arc<Vec<[f64; 3]>>>,
    want_clear_columns: bool,
    clear_sensor_origin: [f64; 3],
    clear_ground_z: f64,
    sync_plan_req: Option<SyncPlanColumnsRequest>,
}

struct LiveSceneSnapshot {
    reset_epoch: u64,
    meta: LocalMapMeta,
    cloud_count: u64,
    last_cloud_mono_s: Option<f64>,
    dynamic_cluster_count: usize,
    specular_glass_planes: usize,
    glass_guard_planes: usize,
    proprio_barrier_injects: u64,
    predictions: Vec<LtScanPrediction>,
    conformal_pad_m: f64,
    last_prediction_mono_s: f64,
    inflated_bits: Arc<Vec<u8>>,
    measured_bits: Arc<Vec<u8>>,
    debug_points: Vec<[f32; 4]>,
}

struct SceneWorkerOutput {
    latest_snap: Option<LiveSceneSnapshot>,
    latest_depth_stats: Option<(u64, DepthStats)>,
    pending_clear_cols: Option<(u64, Vec<ObservedClearColumn>)>,
    recycle_bins: Vec<Vec<u8>>,
}

/// Asynchronous wrapper around `ObstacleScene3D` that keeps 3D LiDAR ingestion,
/// `MotionLayer` clustering, and bitmap packing off the 100 Hz control loop.
pub struct AsyncObstacleScene {
    input: Arc<(Mutex<SceneWorkerInput>, Condvar)>,
    output: Arc<Mutex<SceneWorkerOutput>>,
    join: Option<JoinHandle<()>>,
    reset_epoch: u64,
    snapshot_gen: u64,
    initialized: bool,
    meta: LocalMapMeta,
    cloud_count: u64,
    last_cloud_mono_s: Option<f64>,
    dynamic_cluster_count: usize,
    specular_glass_planes: usize,
    glass_guard_planes: usize,
    proprio_barrier_injects: u64,
    live_obstacle_cols: Vec<[f64; 4]>,
    pending_clear_cols: Vec<ObservedClearColumn>,
    debug_points: Vec<[f32; 4]>,
    last_submitted_path: Vec<[f64; 3]>,
    depth_stats: DepthStats,
    depth_ttl_s: f64,
    pub(super) grid: SceneGridCache,
}

impl AsyncObstacleScene {
    pub fn new(cfg: &NavdConfig) -> Self {
        let mut worker_scene = ObstacleScene3D::new(cfg);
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
                latest_proprio: None,
                latest_glass_masks: None,
                prune_depth_mono_s: None,
                mapped_support_path: None,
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
            recycle_bins: Vec::with_capacity(4),
        }));
        let input_bg = Arc::clone(&input);
        let output_bg = Arc::clone(&output);

        let join = thread::spawn(move || {
            let mut worker_clear_epoch = 0u64;
            loop {
                let (
                    clear_ep,
                    init_pos,
                    cloud_job,
                    depth_job,
                    proprio_job,
                    glass_masks_job,
                    prune_depth_mono_s,
                    mapped_path,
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
                        && slot.latest_proprio.is_none()
                        && slot.latest_glass_masks.is_none()
                        && slot.prune_depth_mono_s.is_none()
                        && slot.mapped_support_path.is_none()
                        && !slot.want_clear_columns
                        && slot.sync_plan_req.is_none()
                    {
                        slot = cvar.wait(slot).unwrap_or_else(|e| e.into_inner());
                    }
                    if slot.shutdown {
                        break;
                    }
                    let ce = slot.clear_epoch;
                    let ip = slot.init_pos.take();
                    let cj = slot.latest_cloud.take();
                    let dj = slot.latest_depth.take();
                    let pj = slot.latest_proprio.take();
                    let gj = slot.latest_glass_masks.take();
                    let pd = slot.prune_depth_mono_s.take();
                    let mp = slot.mapped_support_path.take();
                    let wc = slot.want_clear_columns;
                    slot.want_clear_columns = false;
                    let co = slot.clear_sensor_origin;
                    let cg = slot.clear_ground_z;
                    let sr = slot.sync_plan_req.take();
                    (ce, ip, cj, dj, pj, gj, pd, mp, wc, co, cg, sr)
                };

                if clear_ep > worker_clear_epoch {
                    worker_scene.clear();
                    worker_clear_epoch = clear_ep;
                }
                if let Some(pos) = init_pos {
                    worker_scene.ensure_initialized(pos);
                }
                let mut path_updated = false;
                if let Some(mp) = mapped_path {
                    worker_scene.set_mapped_support_path(&mp);
                    path_updated = true;
                }
                let cloud_updated = cloud_job.is_some();
                let mut skip_neg = false;
                if let Some(job) = cloud_job {
                    skip_neg = job.skip_negative_obstacles;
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
                let mut depth_touched = false;
                let mut depth_changed = false;
                if let Some(job) = depth_job {
                    depth_touched = true;
                    depth_changed |= worker_scene.ingest_depth_frame(
                        &job.frame,
                        &job.intr,
                        &job.map_body,
                        job.mono_s,
                    );
                }
                if let Some(p_mono) = prune_depth_mono_s {
                    depth_touched = true;
                    depth_changed |= worker_scene.prune_depth(p_mono);
                }
                let mut proprio_changed = false;
                if let Some(job) = proprio_job {
                    proprio_changed = worker_scene.record_proprioceptive_feedback(
                        job.pos,
                        job.yaw,
                        job.cmd,
                        job.safety_stopped,
                        job.mono_s,
                    );
                }
                let mut glass_changed = false;
                if let Some(job) = glass_masks_job {
                    glass_changed = worker_scene.ingest_glass_masks_latest_scan(
                        job.robot_pos,
                        job.robot_yaw,
                        &job.camera,
                        &job.masks,
                        job.mono_s,
                    );
                }

                let snap = if (cloud_updated
                    || depth_changed
                    || proprio_changed
                    || glass_changed
                    || init_pos.is_some()
                    || path_updated)
                    && worker_scene.initialized
                {
                    let meta = worker_scene.local_map.meta();
                    let (mut inf, mut meas) = {
                        let mut out = output_bg.lock().unwrap_or_else(|e| e.into_inner());
                        let mut take_buf = || {
                            let mut v = out.recycle_bins.pop().unwrap_or_default();
                            v.resize(meta.bitmap_bytes, 0);
                            v
                        };
                        (take_buf(), take_buf())
                    };
                    pack_local_map_with_negatives(
                        &mut worker_scene.local_map,
                        if skip_neg { 0 } else { worker_scene.cloud_count },
                        worker_scene.last_ground_z,
                        worker_scene.last_robot_xy,
                        &worker_scene.mapped_support_path,
                        worker_scene.support_height_m,
                        worker_scene.depth_filter.confirmed_points(),
                        worker_scene.proprio_guard.points(),
                        worker_scene.glass_detector.points(),
                        worker_scene.glass_guard.points(),
                        &mut inf,
                        &mut meas,
                    );
                    let debug_points = if debug_points_limit > 0 {
                        worker_scene.sample_debug_obstacle_points(
                            worker_scene.last_sensor_origin,
                            debug_points_limit,
                        )
                    } else {
                        Vec::new()
                    };
                    Some(LiveSceneSnapshot {
                        reset_epoch: worker_clear_epoch,
                        meta,
                        cloud_count: worker_scene.cloud_count,
                        last_cloud_mono_s: worker_scene.last_cloud_mono_s,
                        dynamic_cluster_count: worker_scene.dynamic_cluster_count,
                        specular_glass_planes: worker_scene.glass_detector.active_plane_count(),
                        glass_guard_planes: worker_scene.glass_guard.active_plane_count(),
                        proprio_barrier_injects: worker_scene.proprio_guard.inject_count(),
                        predictions: worker_scene.grid.predictions.clone(),
                        conformal_pad_m: worker_scene.grid.conformal_pad_m,
                        last_prediction_mono_s: worker_scene.grid.last_prediction_mono_s,
                        inflated_bits: Arc::new(inf),
                        measured_bits: Arc::new(meas),
                        debug_points,
                    })
                } else {
                    None
                };

                if let Some(req) = sync_req {
                    let live = if req.want_live && worker_scene.cloud_count > 0 {
                        worker_scene.live_obstacle_columns()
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

                let depth_stats_out = (depth_touched || cloud_updated)
                    .then(|| worker_scene.depth_stats());

                let clear_cols = if want_clear && worker_scene.cloud_count > 0 {
                    let cols =
                        worker_scene.extract_observed_clear_columns(clear_origin, clear_ground_z);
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
                                if let Ok(v) = Arc::try_unwrap(old.inflated_bits) {
                                    if out.recycle_bins.len() < 4 {
                                        out.recycle_bins.push(v);
                                    }
                                }
                                if let Ok(v) = Arc::try_unwrap(old.measured_bits) {
                                    if out.recycle_bins.len() < 4 {
                                        out.recycle_bins.push(v);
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
        });

        let mut init_meta_gen = init_meta;
        init_meta_gen.generation = 1;
        Self {
            input,
            output,
            join: Some(join),
            reset_epoch: 0,
            snapshot_gen: 1,
            initialized: false,
            meta: init_meta_gen,
            cloud_count: 0,
            last_cloud_mono_s: None,
            dynamic_cluster_count: 0,
            specular_glass_planes: 0,
            glass_guard_planes: 0,
            proprio_barrier_injects: 0,
            live_obstacle_cols: Vec::new(),
            pending_clear_cols: Vec::new(),
            debug_points: Vec::new(),
            last_submitted_path: Vec::new(),
            depth_stats: init_depth_stats,
            depth_ttl_s,
            grid: SceneGridCache::new(cfg, init_meta.bitmap_bytes),
        }
    }

    pub fn set_mapped_support_path(&mut self, path: &[[f64; 3]]) {
        if self.last_submitted_path.as_slice() == path {
            return;
        }
        self.last_submitted_path.clear();
        self.last_submitted_path.extend_from_slice(path);
        let (lock, cvar) = &*self.input;
        let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
        slot.mapped_support_path = Some(Arc::new(path.to_vec()));
        if self.initialized {
            cvar.notify_one();
        }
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
        self.meta.generation = self.snapshot_gen;
        self.initialized = true;
        self.grid.last_map_gen = u64::MAX;
        let (lock, cvar) = &*self.input;
        let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
        slot.init_pos = Some(robot_pos);
        cvar.notify_one();
    }

    pub fn clear(&mut self) {
        self.reset_epoch = self.reset_epoch.wrapping_add(1).max(1);
        self.initialized = false;
        self.cloud_count = 0;
        self.last_cloud_mono_s = None;
        self.dynamic_cluster_count = 0;
        self.specular_glass_planes = 0;
        self.glass_guard_planes = 0;
        self.proprio_barrier_injects = 0;
        self.meta.occupied_cells = 0;
        self.snapshot_gen = self.snapshot_gen.wrapping_add(1).max(1);
        self.meta.generation = self.snapshot_gen;
        self.live_obstacle_cols.clear();
        self.pending_clear_cols.clear();
        self.debug_points.clear();
        self.last_submitted_path.clear();
        self.depth_stats = DepthStats {
            enabled: self.depth_stats.enabled,
            ..DepthStats::default()
        };
        self.grid.clear_buffers(self.meta.bitmap_bytes);
        {
            let (lock, cvar) = &*self.input;
            let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
            slot.clear_epoch = self.reset_epoch;
            slot.init_pos = None;
            slot.latest_cloud = None;
            slot.latest_depth = None;
            slot.latest_proprio = None;
            slot.latest_glass_masks = None;
            slot.prune_depth_mono_s = None;
            slot.mapped_support_path = None;
            slot.want_clear_columns = false;
            cvar.notify_one();
        }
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
            false,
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
        skip_negative_obstacles: bool,
    ) {
        let (lock, cvar) = &*self.input;
        let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
        slot.latest_cloud = Some(CloudIngestJob {
            sensor_origin,
            cloud,
            map_body,
            map_odom,
            now_s,
            sensor_now_s,
            mono_s,
            skip_negative_obstacles,
        });
        cvar.notify_one();
    }

    pub fn submit_depth_frame(
        &mut self,
        frame: DepthFrame,
        intr: DepthIntrinsics,
        map_body: RigidTransform,
        mono_s: f64,
    ) {
        let (lock, cvar) = &*self.input;
        let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
        slot.latest_depth = Some(DepthIngestJob {
            frame,
            intr,
            map_body,
            mono_s,
        });
        cvar.notify_one();
    }

    pub fn submit_proprioceptive_feedback(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        cmd: LtNavTwist,
        safety_stopped: bool,
        mono_s: f64,
    ) {
        let (lock, cvar) = &*self.input;
        let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
        slot.latest_proprio = Some(ProprioFeedbackJob {
            pos,
            yaw,
            cmd,
            safety_stopped,
            mono_s,
        });
        cvar.notify_one();
    }

    pub fn submit_glass_masks(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        camera: CameraModel2d,
        masks: Vec<GlassMask2d>,
        mono_s: f64,
    ) {
        let (lock, cvar) = &*self.input;
        let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
        slot.latest_glass_masks = Some(GlassMasksJob {
            robot_pos,
            robot_yaw,
            camera,
            masks,
            mono_s,
        });
        cvar.notify_one();
    }

    pub fn maybe_prune_depth(&mut self, mono_s: f64) {
        if self.depth_stats.enabled
            && self.depth_stats.confirmed_voxels > 0
            && self
                .depth_stats
                .last_mono_s
                .is_some_and(|t| mono_s >= t && (mono_s - t) > self.depth_ttl_s)
        {
            let (lock, cvar) = &*self.input;
            let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
            slot.prune_depth_mono_s = Some(mono_s);
            cvar.notify_one();
        }
    }

    pub fn depth_stats(&self) -> &DepthStats {
        &self.depth_stats
    }

    pub fn request_clear_columns(&mut self, sensor_origin: [f64; 3], ground_z: f64) {
        let (lock, cvar) = &*self.input;
        let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
        slot.clear_sensor_origin = sensor_origin;
        slot.clear_ground_z = ground_z;
        slot.want_clear_columns = true;
        cvar.notify_one();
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
        {
            let (lock, cvar) = &*self.input;
            let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
            slot.sync_plan_req = Some(SyncPlanColumnsRequest {
                sensor_origin,
                ground_z,
                want_clear,
                want_live,
                reply: tx,
            });
            cvar.notify_one();
        }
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
            let ds = if out
                .latest_depth_stats
                .as_ref()
                .is_some_and(|(ep, _)| *ep == self.reset_epoch)
            {
                out.latest_depth_stats.take().map(|(_, ds)| ds)
            } else {
                out.latest_depth_stats = None;
                None
            };
            let cols = if out
                .pending_clear_cols
                .as_ref()
                .is_some_and(|(ep, _)| *ep == self.reset_epoch)
            {
                out.pending_clear_cols.take().map(|(_, c)| c)
            } else {
                out.pending_clear_cols = None;
                None
            };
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
        self.snapshot_gen = self.snapshot_gen.wrapping_add(1).max(1);
        self.meta = snap.meta;
        self.meta.generation = self.snapshot_gen;
        self.initialized = true;
        self.cloud_count = snap.cloud_count;
        self.last_cloud_mono_s = snap.last_cloud_mono_s;
        self.dynamic_cluster_count = snap.dynamic_cluster_count;
        self.specular_glass_planes = snap.specular_glass_planes;
        self.glass_guard_planes = snap.glass_guard_planes;
        self.proprio_barrier_injects = snap.proprio_barrier_injects;
        let old_inf = std::mem::replace(&mut self.grid.inflated_bits, snap.inflated_bits);
        let old_meas = std::mem::replace(&mut self.grid.measured_bits, snap.measured_bits);
        let rec_inf = Arc::try_unwrap(old_inf).ok();
        let rec_meas = Arc::try_unwrap(old_meas).ok();
        if rec_inf.is_some() || rec_meas.is_some() {
            let mut out = self.output.lock().unwrap_or_else(|e| e.into_inner());
            for v in [rec_inf, rec_meas].into_iter().flatten() {
                if out.recycle_bins.len() < 4 {
                    out.recycle_bins.push(v);
                }
            }
        }
        self.grid.predictions = snap.predictions;
        self.grid.conformal_pad_m = snap.conformal_pad_m;
        self.grid.last_prediction_mono_s = snap.last_prediction_mono_s;
        self.live_obstacle_cols.clear();
        self.debug_points = snap.debug_points;
        self.grid.last_map_gen = u64::MAX;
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
        {
            let (lock, cvar) = &*self.input;
            let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
            slot.sync_plan_req = Some(SyncPlanColumnsRequest {
                sensor_origin: [0.0; 3],
                ground_z: 0.0,
                want_clear: false,
                want_live: true,
                reply: tx,
            });
            cvar.notify_one();
        }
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

    pub fn specular_glass_plane_count(&self) -> usize {
        self.specular_glass_planes
    }

    pub fn glass_guard_plane_count(&self) -> usize {
        self.glass_guard_planes
    }

    pub fn virtual_barrier_inject_count(&self) -> u64 {
        self.proprio_barrier_injects
    }

    pub fn conformal_quantile_m(&self) -> f64 {
        self.grid.conformal_pad_m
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
        self.ensure_initialized(robot_pos);
        self.grid.plan_local_detour(
            self.meta,
            None,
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
        self.grid.plan_scan_spline(
            self.meta,
            None,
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
        self.grid
            .snapshot_scan_grid(self.meta, None, pos, yaw, geofence, now_s)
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
        self.grid
            .check_scan_spline_collision(self.meta, None, planner, pos, yaw, now_s, geofence)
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
        {
            let (lock, cvar) = &*self.input;
            let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
            slot.shutdown = true;
            cvar.notify_one();
        }
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

