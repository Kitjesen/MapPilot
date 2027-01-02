//! Pure-Rust 3D LiDAR pixel raycaster and deterministic terminal-approach planner.
//!
//! Replaces Python `RollingLidarVoxelMap` / `LidarPixelRaycaster` so cloud VLMs
//! (e.g. Gemini / DOSO Gateway) only emit normalized image pixels `(u, v)` while
//! native Rust measures exact metric 3D distance against live LiDAR geometry and
//! enforces a safe 0.65-0.95 m close-approach gate before allowing task completion.

use std::collections::HashMap;

use serde::{Deserialize, Serialize};

pub const DEFAULT_VOXEL_SIZE_M: f64 = 0.12;
pub const DEFAULT_MIN_RAY_RANGE_M: f64 = 0.15;
pub const DEFAULT_MIN_RANGE_M: f64 = 0.45;
pub const DEFAULT_MAX_RANGE_M: f64 = 12.0;
pub const DEFAULT_WALL_STANDOFF_M: f64 = 0.70;
pub const DEFAULT_ARRIVAL_THRESHOLD_M: f64 = 0.95;
pub const DEFAULT_GROUND_BAND_M: f64 = 0.45;

/// Calibrated pinhole camera pose and intrinsics at frame capture time.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct CameraModel {
    pub width: u32,
    pub height: u32,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    /// SE(3) map/world-from-camera optical frame (`+Z` forward, `+X` right, `+Y` down).
    pub t_world_cam: [[f64; 4]; 4],
}

impl CameraModel {
    /// Build `t_world_cam` from robot body pose `(x, y, z, yaw)` and body-from-camera extrinsics.
    #[allow(clippy::too_many_arguments)]
    pub fn from_body_and_extrinsics(
        width: u32,
        height: u32,
        fx: f64,
        fy: f64,
        cx: f64,
        cy: f64,
        body_pose: [f64; 4],
        cam_body_xyz_rpy: [f64; 6],
    ) -> Self {
        let (sy, cy_b) = body_pose[3].sin_cos();
        let t_world_body = [
            [cy_b, -sy, 0.0, body_pose[0]],
            [sy, cy_b, 0.0, body_pose[1]],
            [0.0, 0.0, 1.0, body_pose[2]],
            [0.0, 0.0, 0.0, 1.0],
        ];
        let (sr, cr) = cam_body_xyz_rpy[3].sin_cos();
        let (sp, cp) = cam_body_xyz_rpy[4].sin_cos();
        let (sy_c, cy_c) = cam_body_xyz_rpy[5].sin_cos();
        let t_body_cam = [
            [
                cy_c * cp,
                cy_c * sp * sr - sy_c * cr,
                cy_c * sp * cr + sy_c * sr,
                cam_body_xyz_rpy[0],
            ],
            [
                sy_c * cp,
                sy_c * sp * sr + cy_c * cr,
                sy_c * sp * cr - cy_c * sr,
                cam_body_xyz_rpy[1],
            ],
            [-sp, cp * sr, cp * cr, cam_body_xyz_rpy[2]],
            [0.0, 0.0, 0.0, 1.0],
        ];
        Self {
            width,
            height,
            fx,
            fy,
            cx,
            cy,
            t_world_cam: mul_mat4(&t_world_body, &t_body_cam),
        }
    }

    pub fn pixel_ray_world(&self, u_norm: f64, v_norm: f64) -> Option<([f64; 3], [f64; 3])> {
        if !(u_norm.is_finite()
            && v_norm.is_finite()
            && (0.0..=1.0).contains(&u_norm)
            && (0.0..=1.0).contains(&v_norm)
            && self.width >= 2
            && self.height >= 2
            && self.fx.is_finite()
            && self.fy.is_finite()
            && self.fx > 0.0
            && self.fy > 0.0)
        {
            return None;
        }
        let px = (self.width - 1) as f64 * u_norm;
        let py = (self.height - 1) as f64 * v_norm;
        let rcx = (px - self.cx) / self.fx;
        let rcy = (py - self.cy) / self.fy;
        let rcz = 1.0;
        let rc_norm = (rcx * rcx + rcy * rcy + rcz * rcz).sqrt().max(1e-12);
        let rc = [rcx / rc_norm, rcy / rc_norm, rcz / rc_norm];

        let t = &self.t_world_cam;
        let origin = [t[0][3], t[1][3], t[2][3]];
        let wx = t[0][0] * rc[0] + t[0][1] * rc[1] + t[0][2] * rc[2];
        let wy = t[1][0] * rc[0] + t[1][1] * rc[1] + t[1][2] * rc[2];
        let wz = t[2][0] * rc[0] + t[2][1] * rc[1] + t[2][2] * rc[2];
        let w_norm = (wx * wx + wy * wy + wz * wz).sqrt().max(1e-12);
        Some((origin, [wx / w_norm, wy / w_norm, wz / w_norm]))
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RaycastConfig {
    pub voxel_size_m: f64,
    pub support_height_m: f64,
    pub min_goal_range_m: f64,
    pub max_goal_range_m: f64,
    pub wall_standoff_m: f64,
    pub ground_hit_band_m: f64,
}

impl Default for RaycastConfig {
    fn default() -> Self {
        Self {
            voxel_size_m: DEFAULT_VOXEL_SIZE_M,
            support_height_m: 0.35,
            min_goal_range_m: DEFAULT_MIN_RANGE_M,
            max_goal_range_m: DEFAULT_MAX_RANGE_M,
            wall_standoff_m: DEFAULT_WALL_STANDOFF_M,
            ground_hit_band_m: DEFAULT_GROUND_BAND_M,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RaycastGoal {
    pub ok: bool,
    pub hit_xyz: [f64; 3],
    pub goal_xyz: [f64; 3],
    pub goal_yaw_rad: f64,
    pub surface_distance_m: f64,
    pub travel_distance_m: f64,
    pub is_floor_hit: bool,
    /// `"lidar_voxel" | "rgbd_depth" | "ground_plane" | "none"`
    pub source: String,
    pub reason: String,
    pub u: f64,
    pub v: f64,
}

impl RaycastGoal {
    fn err(reason: &str, u: f64, v: f64) -> Self {
        Self {
            ok: false,
            hit_xyz: [0.0; 3],
            goal_xyz: [0.0; 3],
            goal_yaw_rad: 0.0,
            surface_distance_m: 0.0,
            travel_distance_m: 0.0,
            is_floor_hit: false,
            source: "none".to_owned(),
            reason: reason.to_owned(),
            u,
            v,
        }
    }
}

/// Deterministic terminal-approach decision produced from a 3D surface hit.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TerminalApproachPlan {
    pub ok: bool,
    pub arrived: bool,
    pub surface_distance_m: f64,
    pub arrival_threshold_m: f64,
    pub hit_xyz: [f64; 3],
    /// `[x, y, z, yaw_rad]` candidates ordered from preferred direct front approach to angled views.
    pub candidate_poses: Vec<[f64; 4]>,
    pub source: String,
    pub reason: String,
}

/// 3D Amanatides-Woo DDA voxel raycast against live world-frame LiDAR points.
pub fn raycast_points_dda(
    points_xyz: &[[f32; 3]],
    voxel_size_m: f64,
    origin: [f64; 3],
    dir_unit: [f64; 3],
    min_range_m: f64,
    max_range_m: f64,
) -> Option<[f64; 3]> {
    if points_xyz.is_empty() {
        return None;
    }
    let vs = voxel_size_m.max(0.05);
    let inv_vs = 1.0 / vs;
    let bound = max_range_m + 1.0;
    let bound2 = bound * bound;
    let min_r2 = (min_range_m * 0.75).powi(2);

    // Build a bounded spatial hash of points within range of the camera origin.
    let mut voxels: HashMap<(i32, i32, i32), f64> = HashMap::new();
    for pt in points_xyz {
        let (px, py, pz) = (pt[0] as f64, pt[1] as f64, pt[2] as f64);
        if !(px.is_finite() && py.is_finite() && pz.is_finite()) {
            continue;
        }
        let dx = px - origin[0];
        let dy = py - origin[1];
        let dz = pz - origin[2];
        let r2 = dx * dx + dy * dy + dz * dz;
        if r2 < min_r2 || r2 > bound2 {
            continue;
        }
        // Only hash points roughly in the forward half-space of the ray.
        let along = dx * dir_unit[0] + dy * dir_unit[1] + dz * dir_unit[2];
        if along < min_range_m - vs * 2.0 {
            continue;
        }
        let key = (
            (px * inv_vs).floor() as i32,
            (py * inv_vs).floor() as i32,
            (pz * inv_vs).floor() as i32,
        );
        voxels.entry(key).or_insert(pz);
    }
    if voxels.is_empty() {
        return None;
    }

    let (ox, oy, oz) = (origin[0], origin[1], origin[2]);
    let (dx, dy, dz) = (dir_unit[0], dir_unit[1], dir_unit[2]);
    let mut t = min_range_m;
    let px = ox + dx * t;
    let py = oy + dy * t;
    let pz = oz + dz * t;
    let mut ix = (px * inv_vs).floor() as i32;
    let mut iy = (py * inv_vs).floor() as i32;
    let mut iz = (pz * inv_vs).floor() as i32;

    let step_x: i32 = if dx > 0.0 {
        1
    } else if dx < 0.0 {
        -1
    } else {
        0
    };
    let step_y: i32 = if dy > 0.0 {
        1
    } else if dy < 0.0 {
        -1
    } else {
        0
    };
    let step_z: i32 = if dz > 0.0 {
        1
    } else if dz < 0.0 {
        -1
    } else {
        0
    };

    let t_max = |p: f64, i: i32, d: f64, step: i32| -> f64 {
        if step == 0 || d.abs() < 1e-12 {
            return f64::INFINITY;
        }
        let next_b = (i + if step > 0 { 1 } else { 0 }) as f64 * vs;
        t + (next_b - p) / d
    };
    let mut tx = t_max(px, ix, dx, step_x);
    let mut ty = t_max(py, iy, dy, step_y);
    let mut tz = t_max(pz, iz, dz, step_z);
    let tdx = if dx.abs() > 1e-12 {
        vs / dx.abs()
    } else {
        f64::INFINITY
    };
    let tdy = if dy.abs() > 1e-12 {
        vs / dy.abs()
    } else {
        f64::INFINITY
    };
    let tdz = if dz.abs() > 1e-12 {
        vs / dz.abs()
    } else {
        f64::INFINITY
    };

    let max_steps = (((max_range_m - min_range_m) / vs) * 3.0).ceil() as usize + 8;
    for _ in 0..max_steps {
        if t > max_range_m {
            break;
        }
        let t_next = tx.min(ty).min(tz);
        let nbr_xy = if t >= 6.0 { 1 } else { 0 };
        if let Some(z_actual) = find_occupied_near_xy(&voxels, ix, iy, iz, nbr_xy) {
            let mut t_hit = t;
            if dz < -0.02 {
                let t_z = (z_actual - oz) / dz;
                if t <= t_z && t_z <= t_next + 1e-6 {
                    t_hit = t_z;
                } else if t_z > t_next {
                    advance_dda(
                        &mut t, &mut ix, &mut iy, &mut iz, &mut tx, &mut ty, &mut tz, step_x,
                        step_y, step_z, tdx, tdy, tdz,
                    );
                    continue;
                }
            }
            return Some([ox + dx * t_hit, oy + dy * t_hit, oz + dz * t_hit]);
        }
        advance_dda(
            &mut t, &mut ix, &mut iy, &mut iz, &mut tx, &mut ty, &mut tz, step_x, step_y, step_z,
            tdx, tdy, tdz,
        );
    }
    None
}

/// Project normalized image pixel `(u, v)` into a world-frame 3D movement target.
///
/// Fallback priority:
/// 1. 3D LiDAR occupancy voxel DDA (`lidar_voxel`)
/// 2. Calibrated close-range RGB-D depth along camera ray (`rgbd_depth`)
/// 3. Local ground plane intersection (`ground_plane`)
pub fn project_pixel_to_3d(
    points_xyz: &[[f32; 3]],
    cam: &CameraModel,
    body_xyz: [f64; 3],
    u_norm: f64,
    v_norm: f64,
    cfg: &RaycastConfig,
    standoff_override_m: Option<f64>,
    rgbd_depth_m: Option<f64>,
) -> RaycastGoal {
    let Some((origin, ray_world)) = cam.pixel_ray_world(u_norm, v_norm) else {
        return RaycastGoal::err("invalid_pixel_or_camera", u_norm, v_norm);
    };

    // Camera sits ~0.35 m ahead of body center, so close terminal-approach targets (0.70 m from body)
    // can be only 0.30-0.40 m from the lens; start DDA at DEFAULT_MIN_RAY_RANGE_M (0.15 m).
    let ray_min = cfg.min_goal_range_m.min(DEFAULT_MIN_RAY_RANGE_M);
    let mut hit_xyz = raycast_points_dda(
        points_xyz,
        cfg.voxel_size_m,
        origin,
        ray_world,
        ray_min,
        cfg.max_goal_range_m + 4.0,
    );
    let mut source = "lidar_voxel";

    // Secondary: RGB-D depth fallback (useful for glass walls or sparse close indoor objects).
    if hit_xyz.is_none() {
        if let Some(d_cam_z) = rgbd_depth_m.filter(|d| d.is_finite() && (0.25..=6.0).contains(d)) {
            let px = (cam.width - 1) as f64 * u_norm;
            let py = (cam.height - 1) as f64 * v_norm;
            let pt_cam = [
                ((px - cam.cx) / cam.fx) * d_cam_z,
                ((py - cam.cy) / cam.fy) * d_cam_z,
                d_cam_z,
            ];
            let t = &cam.t_world_cam;
            let wx = t[0][0] * pt_cam[0] + t[0][1] * pt_cam[1] + t[0][2] * pt_cam[2] + t[0][3];
            let wy = t[1][0] * pt_cam[0] + t[1][1] * pt_cam[1] + t[1][2] * pt_cam[2] + t[1][3];
            let wz = t[2][0] * pt_cam[0] + t[2][1] * pt_cam[1] + t[2][2] * pt_cam[2] + t[2][3];
            if wx.is_finite() && wy.is_finite() && wz.is_finite() {
                hit_xyz = Some([wx, wy, wz]);
                source = "rgbd_depth";
            }
        }
    }

    // Tertiary: local ground plane intersection for smooth downward floor clicks.
    let ground_z = body_xyz[2] - cfg.support_height_m;
    if hit_xyz.is_none() && ray_world[2] < -0.025 {
        let lam = (ground_z - origin[2]) / ray_world[2];
        if (cfg.min_goal_range_m..=35.0).contains(&lam) {
            let eff_lam = lam.min(cfg.max_goal_range_m);
            hit_xyz = Some([
                origin[0] + eff_lam * ray_world[0],
                origin[1] + eff_lam * ray_world[1],
                ground_z,
            ]);
            source = "ground_plane";
        }
    }

    let Some(hit) = hit_xyz else {
        return RaycastGoal::err("ray_missed_geometry_and_ground", u_norm, v_norm);
    };

    let dx = hit[0] - body_xyz[0];
    let dy = hit[1] - body_xyz[1];
    let planar = dx.hypot(dy);
    if planar < 1e-4 {
        return RaycastGoal::err("degenerate_planar_ray", u_norm, v_norm);
    }

    let is_floor_hit = (hit[2] - ground_z).abs() <= cfg.ground_hit_band_m;
    let eff_standoff = match standoff_override_m {
        Some(v) => v.max(0.0),
        None => {
            if is_floor_hit {
                0.0
            } else {
                cfg.wall_standoff_m
            }
        }
    };
    let mut travel = (planar - eff_standoff)
        .max(cfg.min_goal_range_m)
        .min(cfg.max_goal_range_m);
    if planar < eff_standoff + cfg.min_goal_range_m && eff_standoff > 0.0 {
        travel = (planar * 0.5).max(0.35);
    }

    let (ux, uy) = (dx / planar, dy / planar);
    let gx = body_xyz[0] + ux * travel;
    let gy = body_xyz[1] + uy * travel;
    let gz = if is_floor_hit {
        hit[2] + cfg.support_height_m
    } else {
        body_xyz[2]
    };
    let goal_yaw = uy.atan2(ux);

    RaycastGoal {
        ok: true,
        hit_xyz: [round3(hit[0]), round3(hit[1]), round3(hit[2])],
        goal_xyz: [round3(gx), round3(gy), round3(gz)],
        goal_yaw_rad: goal_yaw,
        surface_distance_m: round3(planar),
        travel_distance_m: round3(travel),
        is_floor_hit,
        source: source.to_owned(),
        reason: String::new(),
        u: u_norm,
        v: v_norm,
    }
}

/// Plan a deterministic LiDAR-measured terminal approach toward a detected target surface.
///
/// Prevents premature VLM stops from 1.5-2.5 m away:
/// - If `surface_distance_m <= arrival_threshold_m` (default 0.95 m), marks `arrived = true`.
/// - Otherwise returns ranked collision-probe candidate poses (`0 deg`, `+-35 deg`, `+-70 deg`
///   at `standoff_m` and `standoff_m + 0.25 m`) facing the target so the gateway can verify
///   reachability via `navd`'s 3D `PlanPreview` and approach around desks/barriers cleanly.
pub fn plan_terminal_approach(
    hit: &RaycastGoal,
    body_xyz: [f64; 3],
    arrival_threshold_m: f64,
    standoff_m: f64,
) -> TerminalApproachPlan {
    if !hit.ok {
        return TerminalApproachPlan {
            ok: false,
            arrived: false,
            surface_distance_m: 0.0,
            arrival_threshold_m,
            hit_xyz: [0.0; 3],
            candidate_poses: Vec::new(),
            source: hit.source.clone(),
            reason: hit.reason.clone(),
        };
    }

    let threshold = arrival_threshold_m.clamp(0.45, 2.0);
    let standoff = standoff_m.clamp(0.45, 1.5);
    if hit.surface_distance_m <= threshold {
        return TerminalApproachPlan {
            ok: true,
            arrived: true,
            surface_distance_m: hit.surface_distance_m,
            arrival_threshold_m: threshold,
            hit_xyz: hit.hit_xyz,
            candidate_poses: Vec::new(),
            source: hit.source.clone(),
            reason: "within_arrival_threshold".to_owned(),
        };
    }

    // Unit vector from target surface back toward robot body in XY.
    let to_robot_x = body_xyz[0] - hit.hit_xyz[0];
    let to_robot_y = body_xyz[1] - hit.hit_xyz[1];
    let base_angle = to_robot_y.atan2(to_robot_x);

    let radii = [standoff, (standoff + 0.25).min(1.25)];
    let angle_offsets_deg: [f64; 5] = [0.0, 35.0, -35.0, 70.0, -70.0];
    let mut candidates = Vec::with_capacity(radii.len() * angle_offsets_deg.len());

    for &r in &radii {
        for &deg in &angle_offsets_deg {
            let theta = base_angle + deg.to_radians();
            let px = hit.hit_xyz[0] + r * theta.cos();
            let py = hit.hit_xyz[1] + r * theta.sin();
            // Face directly toward the target surface from the approach pose.
            let yaw = (hit.hit_xyz[1] - py).atan2(hit.hit_xyz[0] - px);
            candidates.push([round3(px), round3(py), round3(body_xyz[2]), round3(yaw)]);
        }
    }

    TerminalApproachPlan {
        ok: true,
        arrived: false,
        surface_distance_m: hit.surface_distance_m,
        arrival_threshold_m: threshold,
        hit_xyz: hit.hit_xyz,
        candidate_poses: candidates,
        source: hit.source.clone(),
        reason: "terminal_approach_required".to_owned(),
    }
}

fn find_occupied_near_xy(
    voxels: &HashMap<(i32, i32, i32), f64>,
    ix: i32,
    iy: i32,
    iz: i32,
    radius_xy: i32,
) -> Option<f64> {
    if let Some(&z) = voxels.get(&(ix, iy, iz)) {
        return Some(z);
    }
    if radius_xy <= 0 {
        return None;
    }
    for dy in -radius_xy..=radius_xy {
        for dx in -radius_xy..=radius_xy {
            if let Some(&z) = voxels.get(&(ix + dx, iy + dy, iz)) {
                return Some(z);
            }
        }
    }
    None
}

#[allow(clippy::too_many_arguments)]
fn advance_dda(
    t: &mut f64,
    ix: &mut i32,
    iy: &mut i32,
    iz: &mut i32,
    tx: &mut f64,
    ty: &mut f64,
    tz: &mut f64,
    step_x: i32,
    step_y: i32,
    step_z: i32,
    tdx: f64,
    tdy: f64,
    tdz: f64,
) {
    if *tx <= *ty && *tx <= *tz {
        *t = *tx;
        *ix += step_x;
        *tx += tdx;
    } else if *ty <= *tz {
        *t = *ty;
        *iy += step_y;
        *ty += tdy;
    } else {
        *t = *tz;
        *iz += step_z;
        *tz += tdz;
    }
}

fn mul_mat4(a: &[[f64; 4]; 4], b: &[[f64; 4]; 4]) -> [[f64; 4]; 4] {
    let mut out = [[0.0; 4]; 4];
    for r in 0..4 {
        for c in 0..4 {
            out[r][c] = (0..4).map(|k| a[r][k] * b[k][c]).sum();
        }
    }
    out
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn front_camera_at(body: [f64; 4]) -> CameraModel {
        // Default Go2 front D435i optical frame (+Z forward -> body +X).
        CameraModel::from_body_and_extrinsics(
            640,
            480,
            320.0,
            320.0,
            320.0,
            240.0,
            body,
            [
                0.35,
                0.0,
                0.10,
                -std::f64::consts::FRAC_PI_2,
                0.0,
                -std::f64::consts::FRAC_PI_2,
            ],
        )
    }

    #[test]
    fn lidar_dda_hits_elevated_object_and_blocks_premature_stop() {
        let body = [0.0, 0.0, 0.35, 0.0];
        let cam = front_camera_at(body);
        // Place a vertical target cluster at x = 2.6 m directly ahead.
        let mut pts = Vec::new();
        for iy in -2..=2 {
            for iz in 0..=4 {
                pts.push([2.60_f32, iy as f32 * 0.10, 0.20 + iz as f32 * 0.10]);
            }
        }

        let cfg = RaycastConfig::default();
        let hit = project_pixel_to_3d(&pts, &cam, [0.0, 0.0, 0.35], 0.5, 0.5, &cfg, None, None);
        assert!(hit.ok);
        assert_eq!(hit.source, "lidar_voxel");
        assert!((hit.hit_xyz[0] - 2.6).abs() < 0.2, "hit={:?}", hit.hit_xyz);
        assert!((hit.surface_distance_m - 2.6).abs() < 0.2);

        // At 2.6 m away, terminal approach must reject immediate stop and yield standoff poses.
        let plan = plan_terminal_approach(&hit, [0.0, 0.0, 0.35], 0.95, 0.70);
        assert!(plan.ok);
        assert!(!plan.arrived);
        assert_eq!(plan.candidate_poses.len(), 10);
        let primary = plan.candidate_poses[0];
        let dist_to_hit = (primary[0] - hit.hit_xyz[0]).hypot(primary[1] - hit.hit_xyz[1]);
        assert!((dist_to_hit - 0.70).abs() < 0.02);
        assert!(primary[3].abs() < 0.05, "should face +X toward target");
    }

    #[test]
    fn terminal_approach_allows_arrival_within_threshold() {
        // Robot at 1.90 m with nose-mounted camera at +0.35 m (2.25 m) -> 0.35 m from lens, 0.70 m from body.
        let body = [1.90, 0.0, 0.35, 0.0];
        let cam = front_camera_at(body);
        let pts = vec![[2.60_f32, 0.0, 0.45]];
        let hit = project_pixel_to_3d(
            &pts,
            &cam,
            [1.90, 0.0, 0.35],
            0.5,
            0.5,
            &RaycastConfig::default(),
            None,
            None,
        );
        assert!(hit.ok);
        assert_eq!(hit.source, "lidar_voxel");
        assert!(hit.surface_distance_m <= 0.95);
        let plan = plan_terminal_approach(&hit, [1.90, 0.0, 0.35], 0.95, 0.70);
        assert!(plan.ok && plan.arrived);
        assert!(plan.candidate_poses.is_empty());
    }

    #[test]
    fn falls_back_to_rgbd_depth_and_ground_plane() {
        let body = [0.0, 0.0, 0.35, 0.0];
        let cam = front_camera_at(body);
        let cfg = RaycastConfig::default();

        // Empty LiDAR cloud + calibrated RGB-D depth at 1.8 m.
        let hit_depth = project_pixel_to_3d(&[], &cam, [0.0, 0.0, 0.35], 0.5, 0.5, &cfg, None, Some(1.8));
        assert!(hit_depth.ok);
        assert_eq!(hit_depth.source, "rgbd_depth");
        assert!((hit_depth.hit_xyz[0] - 2.15).abs() < 0.05);

        // Downward floor click with no LiDAR and no depth hits ground plane.
        let hit_floor = project_pixel_to_3d(&[], &cam, [0.0, 0.0, 0.35], 0.5, 0.75, &cfg, None, None);
        assert!(hit_floor.ok);
        assert_eq!(hit_floor.source, "ground_plane");
        assert!(hit_floor.is_floor_hit);
        assert!(hit_floor.hit_xyz[0] > 0.5);
    }
}
