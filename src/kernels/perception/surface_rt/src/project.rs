use lingtu_map_core_rs::terrain_semantics::TerrainSample;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidTransform {
    pub rot: [[f64; 3]; 3],
    pub trans: [f64; 3],
}

impl Default for RigidTransform {
    fn default() -> Self {
        Self::identity()
    }
}

impl RigidTransform {
    pub fn identity() -> Self {
        Self {
            rot: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            trans: [0.0, 0.0, 0.0],
        }
    }

    pub fn from_quat_trans(q: [f64; 4], t: [f64; 3]) -> Result<Self, String> {
        if q.iter().any(|v| !v.is_finite()) || t.iter().any(|v| !v.is_finite()) {
            return Err("non-finite rigid transform".to_owned());
        }
        let norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
        if norm <= 1e-12 {
            return Err("zero quaternion norm".to_owned());
        }
        let [x, y, z, w] = [q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm];
        Ok(Self {
            rot: [
                [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
                [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
                [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
            ],
            trans: t,
        })
    }

    pub fn compose(&self, rhs: &Self) -> Self {
        let mut rot = [[0.0; 3]; 3];
        for (r, out_row) in rot.iter_mut().enumerate() {
            for (c, cell) in out_row.iter_mut().enumerate() {
                *cell = self.rot[r][0] * rhs.rot[0][c]
                    + self.rot[r][1] * rhs.rot[1][c]
                    + self.rot[r][2] * rhs.rot[2][c];
            }
        }
        let trans = self.apply_point(rhs.trans);
        Self { rot, trans }
    }

    pub fn inverse(&self) -> Self {
        let rt = [
            [self.rot[0][0], self.rot[1][0], self.rot[2][0]],
            [self.rot[0][1], self.rot[1][1], self.rot[2][1]],
            [self.rot[0][2], self.rot[1][2], self.rot[2][2]],
        ];
        let trans = [
            -(rt[0][0] * self.trans[0] + rt[0][1] * self.trans[1] + rt[0][2] * self.trans[2]),
            -(rt[1][0] * self.trans[0] + rt[1][1] * self.trans[1] + rt[1][2] * self.trans[2]),
            -(rt[2][0] * self.trans[0] + rt[2][1] * self.trans[1] + rt[2][2] * self.trans[2]),
        ];
        Self { rot: rt, trans }
    }

    #[inline]
    pub fn apply_point(&self, p: [f64; 3]) -> [f64; 3] {
        [
            self.rot[0][0] * p[0] + self.rot[0][1] * p[1] + self.rot[0][2] * p[2] + self.trans[0],
            self.rot[1][0] * p[0] + self.rot[1][1] * p[1] + self.rot[1][2] * p[2] + self.trans[1],
            self.rot[2][0] * p[0] + self.rot[2][1] * p[1] + self.rot[2][2] * p[2] + self.trans[2],
        ]
    }

    #[inline]
    pub fn apply_dir(&self, d: [f64; 3]) -> [f64; 3] {
        [
            self.rot[0][0] * d[0] + self.rot[0][1] * d[1] + self.rot[0][2] * d[2],
            self.rot[1][0] * d[0] + self.rot[1][1] * d[1] + self.rot[1][2] * d[2],
            self.rot[2][0] * d[0] + self.rot[2][1] * d[1] + self.rot[2][2] * d[2],
        ]
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraModel {
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub width: u32,
    pub height: u32,
}

impl CameraModel {
    pub fn validate(&self) -> Result<(), String> {
        if self.width == 0 || self.height == 0 {
            return Err("empty camera dimensions".to_owned());
        }
        if !self.fx.is_finite()
            || !self.fy.is_finite()
            || !self.cx.is_finite()
            || !self.cy.is_finite()
            || self.fx <= 1e-6
            || self.fy <= 1e-6
        {
            return Err("invalid camera focal length or principal point".to_owned());
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProjectionConfig {
    pub stride: u32,
    pub min_depth_m: f64,
    pub max_depth_m: f64,
    pub z_min_rel_m: f64,
    pub z_max_rel_m: f64,
    pub support_height_m: f64,
    pub ground_ray_max_depth_m: f64,
    pub max_lidar_range_m: f64,
    pub lidar_depth_tol_m: f64,
    pub rgbd_weight: u8,
    pub ground_fill_weight: u8,
    pub lidar_weight: u8,
}

impl Default for ProjectionConfig {
    fn default() -> Self {
        Self {
            stride: 4,
            min_depth_m: 0.30,
            max_depth_m: 8.0,
            z_min_rel_m: -0.60,
            z_max_rel_m: 0.45,
            support_height_m: 0.35,
            ground_ray_max_depth_m: 6.0,
            max_lidar_range_m: 10.0,
            lidar_depth_tol_m: 0.25,
            rgbd_weight: 220,
            ground_fill_weight: 160,
            lidar_weight: 190,
        }
    }
}

/// Projects RGB-D pixels to world terrain samples and recovers missing reflective-water depth holes
/// by intersecting downward hazard rays with the local ground plane.
#[allow(clippy::too_many_arguments)]
pub fn project_rgbd_with_ground_fill(
    risk: &[u8],
    steppable: &[u8],
    preferred: &[u8],
    depth_m: &[f32],
    camera: &CameraModel,
    map_from_camera: &RigidTransform,
    body_z: f64,
    cfg: &ProjectionConfig,
) -> Result<Vec<TerrainSample>, String> {
    camera.validate()?;
    let n = (camera.width as usize) * (camera.height as usize);
    if risk.len() != n || steppable.len() != n || preferred.len() != n || depth_m.len() != n {
        return Err("channel buffer length mismatch with camera dimensions".to_owned());
    }
    let step = cfg.stride.max(1) as usize;
    let w = camera.width as usize;
    let h = camera.height as usize;
    let z_lo = body_z + cfg.z_min_rel_m;
    let z_hi = body_z + cfg.z_max_rel_m;
    let z_plane = body_z - cfg.support_height_m;

    let mut samples = Vec::with_capacity(n / (step * step) + 1);
    for v in (0..h).step_by(step) {
        for u in (0..w).step_by(step) {
            let idx = v * w + u;
            let r = risk[idx];
            let s = steppable[idx];
            let p = preferred[idx];
            let d = depth_m[idx] as f64;
            let ray_x = (u as f64 - camera.cx) / camera.fx;
            let ray_y = (v as f64 - camera.cy) / camera.fy;

            if d.is_finite() && d >= cfg.min_depth_m && d <= cfg.max_depth_m {
                let pt = map_from_camera.apply_point([ray_x * d, ray_y * d, d]);
                if pt[2] >= z_lo && pt[2] <= z_hi {
                    samples.push(TerrainSample {
                        x: pt[0] as f32,
                        y: pt[1] as f32,
                        z: pt[2] as f32,
                        risk: r,
                        steppable: s,
                        preferred: p,
                        weight: cfg.rgbd_weight,
                    });
                }
            } else if r >= 160 || s <= 95 {
                // Depth dropout (typical on reflective puddles): cast ray to local ground plane.
                let dir = map_from_camera.apply_dir([ray_x, ray_y, 1.0]);
                if dir[2] < -0.05 {
                    let t = (z_plane - map_from_camera.trans[2]) / dir[2];
                    if t >= cfg.min_depth_m && t <= cfg.ground_ray_max_depth_m {
                        let gx = map_from_camera.trans[0] + t * dir[0];
                        let gy = map_from_camera.trans[1] + t * dir[1];
                        if gx.is_finite() && gy.is_finite() && z_plane.is_finite() {
                            samples.push(TerrainSample {
                                x: gx as f32,
                                y: gy as f32,
                                z: z_plane as f32,
                                risk: r,
                                steppable: s,
                                preferred: p,
                                weight: cfg.ground_fill_weight,
                            });
                        }
                    }
                }
            }
        }
    }
    Ok(samples)
}

/// Fuses ground-level LiDAR world points with camera segmentation masks, rejecting only
/// points occluded behind a shallower valid depth pixel.
#[allow(clippy::too_many_arguments)]
pub fn project_lidar_ground(
    lidar_world_xyz: &[[f32; 3]],
    risk: &[u8],
    steppable: &[u8],
    preferred: &[u8],
    depth_m: &[f32],
    camera: &CameraModel,
    map_from_camera: &RigidTransform,
    body_z: f64,
    cfg: &ProjectionConfig,
) -> Result<Vec<TerrainSample>, String> {
    if lidar_world_xyz.is_empty() {
        return Ok(Vec::new());
    }
    camera.validate()?;
    let n = (camera.width as usize) * (camera.height as usize);
    if risk.len() != n || steppable.len() != n || preferred.len() != n || depth_m.len() != n {
        return Err("channel buffer length mismatch with camera dimensions".to_owned());
    }
    let cam_from_map = map_from_camera.inverse();
    let w = camera.width as i64;
    let h = camera.height as i64;
    let z_lo = body_z + cfg.z_min_rel_m;
    let z_hi = body_z + cfg.z_max_rel_m;

    let mut samples = Vec::new();
    for &[px, py, pz] in lidar_world_xyz {
        let p64 = [px as f64, py as f64, pz as f64];
        if !p64[0].is_finite() || !p64[1].is_finite() || !p64[2].is_finite() {
            continue;
        }
        if p64[2] < z_lo || p64[2] > z_hi {
            continue;
        }
        let pc = cam_from_map.apply_point(p64);
        let z_cam = pc[2];
        if z_cam <= 0.15 || z_cam > cfg.max_lidar_range_m {
            continue;
        }
        let u = (camera.fx * (pc[0] / z_cam) + camera.cx).round() as i64;
        let v = (camera.fy * (pc[1] / z_cam) + camera.cy).round() as i64;
        if u < 0 || u >= w || v < 0 || v >= h {
            continue;
        }
        let idx = (v as usize) * (camera.width as usize) + (u as usize);
        let d_obs = depth_m[idx] as f64;
        if d_obs.is_finite()
            && d_obs >= cfg.min_depth_m
            && (z_cam - d_obs).abs() > cfg.lidar_depth_tol_m
        {
            continue;
        }
        samples.push(TerrainSample {
            x: px,
            y: py,
            z: pz,
            risk: risk[idx],
            steppable: steppable[idx],
            preferred: preferred[idx],
            weight: cfg.lidar_weight,
        });
    }
    Ok(samples)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tilted_down_cam() -> RigidTransform {
        // Camera looks forward (+X in world) and slightly down (-30 deg pitch around +Y after optical-to-world).
        // Start from optical (Z=forward, X=right, Y=down) -> world (X=forward, Y=left, Z=up):
        // Optical->body = [[0,0,1],[ -1,0,0],[0,-1,0]], pitched down so optical +Z has -0.45 world Z.
        let cos_p = 0.894427191_f64;
        let sin_p = 0.447213595_f64; // sin/cos ~ 0.5 pitch down
        RigidTransform {
            rot: [
                [0.0, sin_p, cos_p],
                [-1.0, 0.0, 0.0],
                [0.0, -cos_p, sin_p * -1.0],
            ],
            trans: [0.0, 0.0, 0.55],
        }
    }

    #[test]
    fn water_dropout_projects_onto_ground_plane_when_depth_is_zero() {
        let cam = CameraModel {
            fx: 100.0,
            fy: 100.0,
            cx: 4.0,
            cy: 4.0,
            width: 8,
            height: 8,
        };
        let n = 64;
        let risk = vec![245; n];
        let steppable = vec![0; n];
        let preferred = vec![0; n];
        let depth_m = vec![0.0_f32; n]; // Total specular water depth dropout!

        let cfg = ProjectionConfig {
            stride: 4,
            support_height_m: 0.35,
            ..Default::default()
        };
        let samples = project_rgbd_with_ground_fill(
            &risk,
            &steppable,
            &preferred,
            &depth_m,
            &cam,
            &tilted_down_cam(),
            0.35, // ground plane at z = 0.0
            &cfg,
        )
        .unwrap();
        assert!(!samples.is_empty(), "water dropout should be recovered via ground plane");
        assert!(samples.iter().all(|s| s.risk == 245 && s.z.abs() < 1e-4 && s.x > 0.3));
    }

    #[test]
    fn lidar_ground_projection_samples_camera_mask_through_depth_hole() {
        let cam = CameraModel {
            fx: 100.0,
            fy: 100.0,
            cx: 4.0,
            cy: 4.0,
            width: 8,
            height: 8,
        };
        let mut risk = vec![10; 64];
        let mut steppable = vec![255; 64];
        risk[4 * 8 + 4] = 250;
        steppable[4 * 8 + 4] = 0;
        let preferred = vec![0; 64];
        let depth_m = vec![0.0_f32; 64];

        let tf = RigidTransform {
            rot: [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]],
            trans: [0.0, 0.0, 0.25],
        };
        let lidar = [[2.0_f32, 0.0, 0.25]];
        let out = project_lidar_ground(
            &lidar,
            &risk,
            &steppable,
            &preferred,
            &depth_m,
            &cam,
            &tf,
            0.35,
            &ProjectionConfig::default(),
        )
        .unwrap();
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].risk, 250);
        assert_eq!(out[0].steppable, 0);
    }
}
