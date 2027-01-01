//! Closed-loop 3D glass detection & false-positive evaluation suite (G1..G10).
//!
//! Exercises unmodified public `ObstacleScene3D` + `LocalEsdf3d` + `Mppi3dController`
//! + `TeleopAvoidPlanner` + `evaluate_safety` APIs at 50 Hz with 10 Hz PointCloud2,
//! optional 16UC1 DepthFrame, and optional `glass_observation_v1` JSON.

use std::f64::consts::{FRAC_PI_2, PI};
use std::time::Instant;

use lingtu_nav_core::control::{linear_speed, LtNavTwist};
use lingtu_nav_core::esdf_3d::LocalEsdf3d;
use lingtu_nav_core::mppi_3d::{Mppi3dController, Mppi3dStepOutcome};
use lingtu_nav_core::teleop_avoid::TeleopAvoidPlanner;
use lingtu_nav_rt::geofence::GeofenceStore;
use lingtu_nav_rt::navd::{
    build_final_eval_input, normalize_angle, NavdConfig, ObstacleScene3D,
};
use lingtu_nav_rt::teleop_avoid::{assist_nav_scene_pitched, teleop_avoid_config};
use lingtu_nav_sensors::depth_supplement::{transform_from_xyz_rpy, DepthFrame, DepthIntrinsics};
use lingtu_nav_sensors::transform::RigidTransform;
use lingtu_zenoh_bus::generated::{enums, messages as msg};

pub const DT: f64 = 0.02;
const CYL_RAD: f64 = 0.28;
const CYL_OFF: f64 = 0.15;
const SENSOR_X: f64 = 0.15;
const SENSOR_Z: f64 = 0.45;
const CAM_POSE: [f64; 6] = [0.22, 0.0, 0.08, -FRAC_PI_2, 0.0, -FRAC_PI_2];
const MAX_RANGE_M: f64 = 8.0;

#[derive(Clone, Copy, Debug)]
pub enum Material {
    Opaque { intensity: f32 },
    Glass {
        spec_half_deg: f64,
        spec_intensity: f32,
        behind_prob: f32,
    },
    Mirror {
        spec_half_deg: f64,
        spec_intensity: f32,
    },
    BrightWall { intensity: f32 },
    MetalPole { intensity: f32 },
}

/// Oriented vertical rectangular box primitive in world XY + [z0, z1].
#[derive(Clone, Copy, Debug)]
pub struct Panel {
    cx: f64,
    cy: f64,
    hx: f64,
    hy: f64,
    cos_a: f64,
    sin_a: f64,
    z0: f64,
    z1: f64,
    mat: Material,
    is_hazard: bool,
}

impl Panel {
    pub fn aabb(x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64, mat: Material) -> Self {
        let is_hazard = !matches!(mat, Material::Opaque { .. }) || z0 < 1.0;
        Self {
            cx: 0.5 * (x0 + x1),
            cy: 0.5 * (y0 + y1),
            hx: 0.5 * (x1 - x0),
            hy: 0.5 * (y1 - y0),
            cos_a: 1.0,
            sin_a: 0.0,
            z0,
            z1,
            mat,
            is_hazard,
        }
    }

    pub fn obb(
        cx: f64,
        cy: f64,
        len: f64,
        thick: f64,
        yaw: f64,
        z0: f64,
        z1: f64,
        mat: Material,
    ) -> Self {
        let (sin_a, cos_a) = yaw.sin_cos();
        Self {
            cx,
            cy,
            hx: 0.5 * len,
            hy: 0.5 * thick,
            cos_a,
            sin_a,
            z0,
            z1,
            mat,
            is_hazard: true,
        }
    }

    fn dist_xy(&self, x: f64, y: f64) -> f64 {
        let dx = x - self.cx;
        let dy = y - self.cy;
        let lx = dx * self.cos_a + dy * self.sin_a;
        let ly = -dx * self.sin_a + dy * self.cos_a;
        let ex = (lx.abs() - self.hx).max(0.0);
        let ey = (ly.abs() - self.hy).max(0.0);
        ex.hypot(ey)
    }

    /// Ray-OBB slab intersection returning (t, unit_normal, incidence_deg).
    fn intersect(&self, orig: [f64; 3], dir: [f64; 3], t_min: f64, t_max: f64) -> Option<(f64, [f64; 3], f64)> {
        let rx = orig[0] - self.cx;
        let ry = orig[1] - self.cy;
        let ox = rx * self.cos_a + ry * self.sin_a;
        let oy = -rx * self.sin_a + ry * self.cos_a;
        let dx = dir[0] * self.cos_a + dir[1] * self.sin_a;
        let dy = -dir[0] * self.sin_a + dir[1] * self.cos_a;

        let mut lo = t_min;
        let mut hi = t_max;
        let mut hit_n = [0.0_f64; 3];

        // Local X slab
        if dx.abs() < 1e-12 {
            if ox.abs() > self.hx {
                return None;
            }
        } else {
            let inv = 1.0 / dx;
            let mut t1 = (-self.hx - ox) * inv;
            let mut t2 = (self.hx - ox) * inv;
            let mut s = -1.0_f64;
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
                s = 1.0;
            }
            if t1 > lo {
                lo = t1;
                hit_n = [s * self.cos_a, s * self.sin_a, 0.0];
            }
            hi = hi.min(t2);
            if lo > hi {
                return None;
            }
        }

        // Local Y slab
        if dy.abs() < 1e-12 {
            if oy.abs() > self.hy {
                return None;
            }
        } else {
            let inv = 1.0 / dy;
            let mut t1 = (-self.hy - oy) * inv;
            let mut t2 = (self.hy - oy) * inv;
            let mut s = -1.0_f64;
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
                s = 1.0;
            }
            if t1 > lo {
                lo = t1;
                hit_n = [-s * self.sin_a, s * self.cos_a, 0.0];
            }
            hi = hi.min(t2);
            if lo > hi {
                return None;
            }
        }

        // World Z slab
        if dir[2].abs() < 1e-12 {
            if orig[2] < self.z0 || orig[2] > self.z1 {
                return None;
            }
        } else {
            let inv = 1.0 / dir[2];
            let mut t1 = (self.z0 - orig[2]) * inv;
            let mut t2 = (self.z1 - orig[2]) * inv;
            let mut s = -1.0_f64;
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
                s = 1.0;
            }
            if t1 > lo {
                lo = t1;
                hit_n = [0.0, 0.0, s];
            }
            hi = hi.min(t2);
            if lo > hi {
                return None;
            }
        }

        if lo <= t_min || lo > t_max {
            return None;
        }
        let cos_inc = (-(dir[0] * hit_n[0] + dir[1] * hit_n[1] + dir[2] * hit_n[2])).clamp(0.0, 1.0);
        // True 3D Fresnel incidence so horizontal beams specularly hit while tilted beams transmit.
        let inc_deg = cos_inc.acos().to_degrees();
        Some((lo, hit_n, inc_deg))
    }
}

#[inline]
fn hash_u01(a: u32, b: u32, c: u32) -> f32 {
    let mut x = a.wrapping_mul(374761393)
        ^ b.wrapping_mul(668265263)
        ^ c.wrapping_mul(2246822519);
    x = (x ^ (x >> 13)).wrapping_mul(1274126177);
    x ^= x >> 16;
    (x as f32) * (1.0 / u32::MAX as f32)
}

fn ray_hit_nearest(
    panels: &[Panel],
    orig: [f64; 3],
    dir: [f64; 3],
    t_min: f64,
    t_max: f64,
    skip_idx: Option<usize>,
) -> Option<(usize, f64, [f64; 3], f64)> {
    let mut best: Option<(usize, f64, [f64; 3], f64)> = None;
    let mut best_t = t_max;
    for (i, p) in panels.iter().enumerate() {
        if skip_idx == Some(i) {
            continue;
        }
        if let Some((t, n, inc)) = p.intersect(orig, dir, t_min, best_t) {
            best_t = t;
            best = Some((i, t, n, inc));
        }
    }
    best
}

fn cast_lidar_scan(
    panels: &[Panel],
    origin: [f64; 3],
    scan_idx: u32,
    stamp_s: f64,
) -> msg::PointCloud2 {
    const N_AZ: usize = 360;
    const EL_DEG: [f64; 10] = [-14.0, -6.0, -2.0, 2.0, 6.0, 10.0, 14.0, 18.0, 22.0, 28.0];
    let mut pts: Vec<[f32; 4]> = Vec::with_capacity(N_AZ * EL_DEG.len());

    for az_i in 0..N_AZ {
        let az = (az_i as f64) * (2.0 * PI / N_AZ as f64);
        let (sa, ca) = az.sin_cos();
        for (el_i, &el_d) in EL_DEG.iter().enumerate() {
            let el = el_d.to_radians();
            let (se, ce) = el.sin_cos();
            let dir = [ca * ce, sa * ce, se];
            let jitter = (hash_u01(scan_idx, az_i as u32, el_i as u32) * 2.0 - 1.0) * 4.0;

            let floor_t = if dir[2] < -1e-4 {
                let t = -origin[2] / dir[2];
                if t > 0.25 && t <= MAX_RANGE_M {
                    t
                } else {
                    f64::INFINITY
                }
            } else {
                f64::INFINITY
            };

            let mut cur_orig = origin;
            let mut cur_t_off = 0.0_f64;
            let mut cur_max = floor_t.min(MAX_RANGE_M);
            let mut skip = None;
            let mut emitted = false;

            for bounce in 0..2 {
                let Some((idx, t, n, inc_deg)) =
                    ray_hit_nearest(panels, cur_orig, dir, 0.15, cur_max, skip)
                else {
                    break;
                };
                match panels[idx].mat {
                    Material::Opaque { intensity }
                    | Material::BrightWall { intensity }
                    | Material::MetalPole { intensity } => {
                        let d = cur_t_off + t;
                        pts.push([
                            (origin[0] + dir[0] * d) as f32,
                            (origin[1] + dir[1] * d) as f32,
                            (origin[2] + dir[2] * d) as f32,
                            (intensity + jitter).clamp(1.0, 255.0),
                        ]);
                        emitted = true;
                        break;
                    }
                    Material::Glass {
                        spec_half_deg,
                        spec_intensity,
                        behind_prob,
                    } => {
                        if inc_deg <= spec_half_deg {
                            let d = cur_t_off + t;
                            pts.push([
                                (origin[0] + dir[0] * d) as f32,
                                (origin[1] + dir[1] * d) as f32,
                                (origin[2] + dir[2] * d) as f32,
                                (spec_intensity + jitter * 0.5).clamp(1.0, 255.0),
                            ]);
                            emitted = true;
                            break;
                        }
                        if bounce == 0
                            && hash_u01(scan_idx.wrapping_add(17), az_i as u32, el_i as u32)
                                < behind_prob
                        {
                            cur_orig = [
                                cur_orig[0] + dir[0] * (t + 0.02),
                                cur_orig[1] + dir[1] * (t + 0.02),
                                cur_orig[2] + dir[2] * (t + 0.02),
                            ];
                            cur_t_off += t + 0.02;
                            cur_max = (floor_t.min(MAX_RANGE_M) - cur_t_off).max(0.0);
                            skip = Some(idx);
                            continue;
                        }
                        emitted = true;
                        break;
                    }
                    Material::Mirror {
                        spec_half_deg,
                        spec_intensity,
                    } => {
                        if inc_deg <= spec_half_deg {
                            let d = cur_t_off + t;
                            pts.push([
                                (origin[0] + dir[0] * d) as f32,
                                (origin[1] + dir[1] * d) as f32,
                                (origin[2] + dir[2] * d) as f32,
                                (spec_intensity + jitter * 0.5).clamp(1.0, 255.0),
                            ]);
                            emitted = true;
                            break;
                        }
                        // Reflect ray across mirror normal and place virtual ghost behind mirror.
                        let hit = [
                            cur_orig[0] + dir[0] * t,
                            cur_orig[1] + dir[1] * t,
                            cur_orig[2] + dir[2] * t,
                        ];
                        let dn = dir[0] * n[0] + dir[1] * n[1] + dir[2] * n[2];
                        let rdir = [
                            dir[0] - 2.0 * dn * n[0],
                            dir[1] - 2.0 * dn * n[1],
                            dir[2] - 2.0 * dn * n[2],
                        ];
                        if let Some((_, rt, _, _)) =
                            ray_hit_nearest(panels, hit, rdir, 0.15, MAX_RANGE_M, Some(idx))
                        {
                            let ghost_d = cur_t_off + t + rt;
                            pts.push([
                                (origin[0] + dir[0] * ghost_d) as f32,
                                (origin[1] + dir[1] * ghost_d) as f32,
                                (origin[2] + dir[2] * ghost_d) as f32,
                                (38.0 + jitter).clamp(1.0, 255.0),
                            ]);
                        }
                        emitted = true;
                        break;
                    }
                }
            }
            if !emitted && floor_t.is_finite() {
                pts.push([
                    (origin[0] + dir[0] * floor_t) as f32,
                    (origin[1] + dir[1] * floor_t) as f32,
                    0.0,
                    (35.0 + jitter).clamp(1.0, 255.0),
                ]);
            }
        }
    }

    let mut data = Vec::with_capacity(pts.len() * 16);
    for p in &pts {
        data.extend_from_slice(&p[0].to_le_bytes());
        data.extend_from_slice(&p[1].to_le_bytes());
        data.extend_from_slice(&p[2].to_le_bytes());
        data.extend_from_slice(&p[3].to_le_bytes());
    }
    let sec = stamp_s.floor() as i32;
    let nanosec = ((stamp_s - stamp_s.floor()) * 1e9).round() as u32;
    msg::PointCloud2 {
        header: msg::Header {
            stamp: msg::Time { sec, nanosec },
            frame_id: "map".into(),
        },
        height: 1,
        width: pts.len() as u32,
        fields: vec![
            msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
            msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
            msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
            msg::PointField { name: "intensity".into(), offset: 12, datatype: 7, count: 1 },
        ],
        is_bigendian: false,
        point_step: 16,
        row_step: (pts.len() * 16) as u32,
        data,
        is_dense: true,
    }
}

fn cam_intr() -> DepthIntrinsics {
    DepthIntrinsics {
        width: 640,
        height: 480,
        fx: 500.0,
        fy: 500.0,
        cx: 320.0,
        cy: 240.0,
        depth_scale: 0.001,
    }
}

const GO2_CAM_POSE: [f64; 6] = [0.28, 0.0, 0.10, -1.7453292519943295, 0.0, -1.5707963267948966];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DepthGlassMode {
    ZeroHole,
    CleanPassThrough,
}

fn render_depth_frame(
    panels: &[Panel],
    map_body: &RigidTransform,
    intr: &DepthIntrinsics,
    stamp_s: f64,
    max_depth_m: f64,
    cam_pose: [f64; 6],
    glass_mode: DepthGlassMode,
    floor_glare: Option<[f64; 4]>,
) -> DepthFrame {
    let body_cam = transform_from_xyz_rpy(cam_pose);
    let map_cam = map_body.compose(&body_cam);
    let r_mc = map_cam.rot_matrix();
    let orig = [map_cam.tx, map_cam.ty, map_cam.tz];
    let w = intr.width as usize;
    let h = intr.height as usize;
    let mut data = vec![0u8; w * h * 2];

    for v in 0..h {
        let yn = (v as f64 - intr.cy) / intr.fy;
        for u in 0..w {
            let xn = (u as f64 - intr.cx) / intr.fx;
            let dx = r_mc[0][0] * xn + r_mc[0][1] * yn + r_mc[0][2];
            let dy = r_mc[1][0] * xn + r_mc[1][1] * yn + r_mc[1][2];
            let dz = r_mc[2][0] * xn + r_mc[2][1] * yn + r_mc[2][2];
            let len = (dx * dx + dy * dy + dz * dz).sqrt();
            let dir = [dx / len, dy / len, dz / len];

            let floor_t = if dir[2] < -1e-4 {
                let t = -orig[2] / dir[2];
                if t > 0.20 && t <= 6.5 { t } else { f64::INFINITY }
            } else {
                f64::INFINITY
            };
            let max_t = floor_t.min(6.5);
            let mut cur_orig = orig;
            let mut t_acc = 0.0;
            let mut ignore = None;
            let mut z_opt = 0.0;
            let mut hit_solid = false;
            for _ in 0..4 {
                let rem = max_t - t_acc;
                if rem <= 0.05 {
                    break;
                }
                match ray_hit_nearest(panels, cur_orig, dir, if t_acc == 0.0 { 0.20 } else { 0.02 }, rem, ignore) {
                    Some((idx, t, hit_pt, _)) => match panels[idx].mat {
                        Material::Glass { .. } if glass_mode == DepthGlassMode::CleanPassThrough => {
                            t_acc += t + 0.02;
                            cur_orig = [
                                hit_pt[0] + dir[0] * 0.02,
                                hit_pt[1] + dir[1] * 0.02,
                                hit_pt[2] + dir[2] * 0.02,
                            ];
                            ignore = Some(idx);
                            continue;
                        }
                        Material::Glass { .. } | Material::Mirror { .. } => {
                            z_opt = 0.0;
                            hit_solid = true;
                            break;
                        }
                        _ => {
                            let z = (t_acc + t) / len;
                            z_opt = if z <= max_depth_m { z } else { 0.0 };
                            hit_solid = true;
                            break;
                        }
                    },
                    None => break,
                }
            }
            if !hit_solid && floor_t.is_finite() {
                let fx = orig[0] + dir[0] * floor_t;
                let fy = orig[1] + dir[1] * floor_t;
                let in_glare = floor_glare
                    .is_some_and(|[x0, y0, x1, y1]| fx >= x0 && fx <= x1 && fy >= y0 && fy <= y1);
                if !in_glare {
                    let z = floor_t / len;
                    if z <= max_depth_m {
                        z_opt = z;
                    }
                }
            }
            if z_opt > 0.0 {
                let raw = (z_opt / intr.depth_scale).round().clamp(1.0, u16::MAX as f64) as u16;
                let off = (v * w + u) * 2;
                data[off..off + 2].copy_from_slice(&raw.to_le_bytes());
            }
        }
    }
    DepthFrame {
        stamp_s,
        width: intr.width,
        height: intr.height,
        step: w * 2,
        encoding: "16UC1".to_owned(),
        data,
        source: "glass_eval",
        inline_intrinsics: Some(*intr),
    }
}

fn project_bbox(
    map_body: &RigidTransform,
    intr: &DepthIntrinsics,
    corners: &[[f64; 3]],
    cam_pose: [f64; 6],
) -> Option<[f64; 4]> {
    let body_cam = transform_from_xyz_rpy(cam_pose);
    let cam_map = map_body.compose(&body_cam).inverse();
    let mut u0 = f64::INFINITY;
    let mut v0 = f64::INFINITY;
    let mut u1 = f64::NEG_INFINITY;
    let mut v1 = f64::NEG_INFINITY;
    for &c in corners {
        let p = cam_map.transform_point(c);
        if p[2] < 0.30 {
            return None;
        }
        let u = intr.fx * (p[0] / p[2]) + intr.cx;
        let v = intr.fy * (p[1] / p[2]) + intr.cy;
        u0 = u0.min(u);
        v0 = v0.min(v);
        u1 = u1.max(u);
        v1 = v1.max(v);
    }
    let u0 = u0.clamp(0.0, (intr.width - 1) as f64);
    let v0 = v0.clamp(0.0, (intr.height - 1) as f64);
    let u1 = u1.clamp(0.0, (intr.width - 1) as f64);
    let v1 = v1.clamp(0.0, (intr.height - 1) as f64);
    (u1 - u0 >= 28.0 && v1 - v0 >= 28.0).then_some([u0, v0, u1, v1])
}

#[derive(Clone, Debug)]
pub enum CamObsSpec {
    None,
    FramedDoor {
        x: f64,
        y0: f64,
        y1: f64,
        z0: f64,
        z1: f64,
        with_mask: bool,
    },
    Plane3d {
        p0: [f64; 3],
        p1: [f64; 3],
        z_min: f64,
        z_max: f64,
        hole_ratio: f64,
        pass_ratio: f64,
    },
    PhantomThenEmpty {
        p0: [f64; 2],
        p1: [f64; 2],
        inject_until_s: f64,
    },
}

fn build_cam_json(
    spec: &CamObsSpec,
    map_body: &RigidTransform,
    intr: &DepthIntrinsics,
    stamp_s: f64,
    cam_pose: [f64; 6],
) -> Option<Vec<u8>> {
    match spec {
        CamObsSpec::None => None,
        CamObsSpec::FramedDoor { x, y0, y1, z0, z1, with_mask } => {
            let corners = [
                [*x, *y0, *z0],
                [*x, *y1, *z0],
                [*x, *y0, *z1],
                [*x, *y1, *z1],
            ];
            let [u0, v0, u1, v1] = project_bbox(map_body, intr, &corners, cam_pose)?;
            let mask_field = if *with_mask {
                // Exact glass_observation_v1 alternating [0-run, 1-run, ...] RLE on 160x120 grid.
                let (mw, mh) = (160usize, 120usize);
                let mx0 = ((u0 / intr.width as f64) * mw as f64).floor().clamp(0.0, (mw - 1) as f64) as usize;
                let my0 = ((v0 / intr.height as f64) * mh as f64).floor().clamp(0.0, (mh - 1) as f64) as usize;
                let mx1 = ((u1 / intr.width as f64) * mw as f64).ceil().clamp(mx0 as f64, (mw - 1) as f64) as usize;
                let my1 = ((v1 / intr.height as f64) * mh as f64).ceil().clamp(my0 as f64, (mh - 1) as f64) as usize;
                let total = mw * mh;
                let mut runs: Vec<usize> = Vec::new();
                let mut cur = false;
                let mut len = 0usize;
                for i in 0..total {
                    let y = i / mw;
                    let x = i % mw;
                    let inside = y >= my0 && y <= my1 && x >= mx0 && x <= mx1;
                    if inside == cur {
                        len += 1;
                    } else {
                        runs.push(len);
                        cur = inside;
                        len = 1;
                    }
                }
                runs.push(len);
                let rle_str = runs.iter().map(|v| v.to_string()).collect::<Vec<_>>().join(",");
                format!(r#","mask_w":{mw},"mask_h":{mh},"mask_rle":[{rle_str}]"#)
            } else {
                String::new()
            };
            Some(
                format!(
                    r#"{{"schema":"glass_observation_v1","stamp_s":{stamp_s:.3},"image_w":640,"image_h":480,"intrinsics":{{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0}},"instances":[{{"id":1,"label":"glass_wall","confidence":0.88,"bbox":[{u0:.1},{v0:.1},{u1:.1},{v1:.1}]{mask_field}}}]}}"#
                )
                .into_bytes(),
            )
        }
        CamObsSpec::Plane3d { p0, p1, z_min, z_max, hole_ratio, pass_ratio } => {
            // Wide frameless wall spans beyond image borders when jambs are outside FOV.
            let mid = [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1]), 0.6];
            let cam_map = map_body.compose(&transform_from_xyz_rpy(cam_pose)).inverse();
            let mp = cam_map.transform_point(mid);
            if mp[2] < 0.30 || mp[2] > 5.0 {
                return None;
            }
            Some(
                format!(
                    r#"{{"schema":"glass_observation_v1","stamp_s":{stamp_s:.3},"image_w":640,"image_h":480,"intrinsics":{{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0}},"instances":[{{"id":1,"label":"glass_wall","confidence":0.90,"bbox":[0,60,639,440],"plane_3d":{{"p0":[{:.2},{:.2}],"p1":[{:.2},{:.2}],"z_min":{z_min:.2},"z_max":{z_max:.2},"hole_ratio":{hole_ratio:.2},"pass_through_ratio":{pass_ratio:.2},"source":"glass_recon"}}}}]}}"#,
                    p0[0], p0[1], p1[0], p1[1]
                )
                .into_bytes(),
            )
        }
        CamObsSpec::PhantomThenEmpty { p0, p1, inject_until_s } => {
            if stamp_s <= *inject_until_s {
                Some(
                    format!(
                        r#"{{"schema":"glass_observation_v1","stamp_s":{stamp_s:.3},"image_w":640,"image_h":480,"intrinsics":{{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0}},"instances":[{{"id":1,"label":"glass_wall","confidence":0.90,"bbox":[100,80,540,420],"plane_3d":{{"p0":[{:.2},{:.2}],"p1":[{:.2},{:.2}],"z_min":0.18,"z_max":1.20,"hole_ratio":0.75,"source":"glass_recon"}}}}]}}"#,
                        p0[0], p0[1], p1[0], p1[1]
                    )
                    .into_bytes(),
                )
            } else {
                Some(
                    format!(
                        r#"{{"schema":"glass_observation_v1","stamp_s":{stamp_s:.3},"image_w":640,"image_h":480,"intrinsics":{{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0}},"instances":[]}}"#
                    )
                    .into_bytes(),
                )
            }
        }
    }
}

fn twin_cyl_clr(pos: [f64; 3], yaw: f64, panels: &[Panel]) -> f64 {
    let (sy, cy) = yaw.sin_cos();
    let fxy = [pos[0] + CYL_OFF * cy, pos[1] + CYL_OFF * sy];
    let rxy = [pos[0] - CYL_OFF * cy, pos[1] - CYL_OFF * sy];
    let mut best = f64::INFINITY;
    for p in panels {
        if !p.is_hazard {
            continue;
        }
        let d = p.dist_xy(fxy[0], fxy[1]).min(p.dist_xy(rxy[0], rxy[1])) - CYL_RAD;
        best = best.min(d);
    }
    best
}

fn make_pose(pos: [f64; 3], yaw: f64, stamp_s: f64) -> RigidTransform {
    let (sy, cy) = (0.5 * yaw).sin_cos();
    RigidTransform {
        tx: pos[0],
        ty: pos[1],
        tz: pos[2],
        qx: 0.0,
        qy: 0.0,
        qz: sy,
        qw: cy,
        stamp_s,
    }
}

fn base_cfg() -> NavdConfig {
    let mut cfg = NavdConfig::default();
    cfg.tick_hz = 50.0;
    cfg.max_speed_mps = 0.85;
    cfg.max_accel_mps2 = 0.90;
    cfg.max_yaw_rate_rad_s = 1.1;
    cfg.max_yaw_accel_rad_s2 = 3.0;
    cfg.teleop_max_speed_mps = 0.80;
    cfg.teleop_max_yaw_rate = 1.1;
    cfg.teleop_local_planner = true;
    cfg.heading_align_enter_rad = std::f64::consts::FRAC_PI_4;
    cfg.heading_align_exit_rad = 0.35;
    cfg.collision_cylinder_radius_m = CYL_RAD;
    cfg.collision_cylinder_offset_m = CYL_OFF;
    cfg.live_obstacle_inflation_radius_m = CYL_RAD;
    cfg.obstacle_voxel_size_m = 0.05;
    cfg.collision_clearance_below_m = 0.18;
    cfg.collision_clearance_above_m = 0.40;
    cfg.sensor_offset_x_m = SENSOR_X;
    cfg.sensor_offset_y_m = 0.0;
    cfg.sensor_offset_z_m = SENSOR_Z;
    cfg.octo_options.support_height_m = SENSOR_Z;
    cfg.goal_reached_m = 0.30;
    cfg.goal_height_tolerance_m = 0.75;
    cfg.depth_supplement.enabled = true;
    cfg.depth_supplement.camera_to_body = CAM_POSE;
    cfg.depth_supplement.extrinsic_set = true;
    cfg.depth_supplement.depth_scale = 0.001;
    cfg.depth_supplement.min_range_m = 0.30;
    cfg.depth_supplement.max_range_m = 3.0;
    cfg.depth_supplement.max_hz = 15.0;
    cfg.depth_supplement.pixel_stride = 4;
    cfg.depth_supplement.min_frame_hits = 2;
    cfg.depth_supplement.confirm_frames = 2;
    cfg.depth_supplement.ttl_s = 0.60;
    cfg
}

#[derive(Clone, Debug)]
pub struct Scenario {
    pub id: &'static str,
    pub mode: &'static str,
    pub panels: Vec<Panel>,
    pub start: [f64; 3],
    pub start_yaw: f64,
    pub goal: [f64; 3],
    pub ref_path: Vec<[f64; 3]>,
    pub max_time_s: f64,
    pub use_depth: bool,
    pub max_depth_m: f64,
    pub depth_glass_mode: DepthGlassMode,
    pub cam_pose: Option<[f64; 6]>,
    pub floor_glare_aabb: Option<[f64; 4]>,
    pub spec_intensity_min: Option<f32>,
    pub cam_obs: CamObsSpec,
    pub is_fp_ctrl: bool,
    pub is_teleop: bool,
    pub teleop_cmd: LtNavTwist,
}

#[allow(dead_code)]
#[derive(Clone, Debug)]
pub struct EvalMetrics {
    pub id: &'static str,
    pub mode: &'static str,
    pub reached: bool,
    pub collisions: u32,
    pub min_clr_m: f64,
    pub glass_segs: usize,
    pub final_glass_segs: usize,
    pub fp_segs: usize,
    pub step_p99_us: u64,
    pub glass_p99_us: u64,
    pub final_x: f64,
    pub final_y: f64,
}

fn add_corridor(panels: &mut Vec<Panel>, x0: f64, x1: f64, half_w: f64, intensity: f32) {
    let mat = Material::Opaque { intensity };
    panels.push(Panel::aabb(x0, x1, half_w, half_w + 0.15, 0.0, 2.0, mat));
    panels.push(Panel::aabb(x0, x1, -half_w - 0.15, -half_w, 0.0, 2.0, mat));
    panels.push(Panel::aabb(x1, x1 + 0.15, -half_w - 0.15, half_w + 0.15, 0.0, 2.0, mat));
}

pub fn build_scenarios() -> Vec<Scenario> {
    let wall = Material::Opaque { intensity: 45.0 };
    let mut out = Vec::with_capacity(10);

    // G1: Narrow corridor + framed glass door + open left bypass + camera box w/ RLE mask.
    {
        let mut p = Vec::new();
        add_corridor(&mut p, -0.8, 5.2, 2.2, 45.0);
        p.push(Panel::aabb(2.14, 2.26, -2.2, -0.66, 0.0, 2.0, wall));
        p.push(Panel::aabb(2.14, 2.26, -0.66, -0.54, 0.0, 2.0, wall));
        p.push(Panel::aabb(2.14, 2.26, 0.54, 0.66, 0.0, 2.0, wall));
        p.push(Panel::aabb(
            2.18,
            2.22,
            -0.54,
            0.54,
            0.0,
            1.90,
            Material::Glass {
                spec_half_deg: 5.0,
                spec_intensity: 200.0,
                behind_prob: 0.85,
            },
        ));
        out.push(Scenario {
            id: "G1",
            mode: "nav",
            panels: p,
            start: [0.0, 0.0, SENSOR_Z],
            start_yaw: 0.0,
            goal: [4.0, 0.0, SENSOR_Z],
            ref_path: vec![[0.0, 0.0, SENSOR_Z], [2.2, 0.0, SENSOR_Z], [4.0, 0.0, SENSOR_Z]],
            max_time_s: 16.0,
            use_depth: false,
            max_depth_m: 6.5,
            depth_glass_mode: DepthGlassMode::ZeroHole,
            cam_pose: None,
            floor_glare_aabb: None,
            spec_intensity_min: None,
            cam_obs: CamObsSpec::FramedDoor {
                x: 2.2,
                y0: -0.60,
                y1: 0.60,
                z0: 0.10,
                z1: 1.40,
                with_mask: true,
            },
            is_fp_ctrl: false,
            is_teleop: false,
            teleop_cmd: LtNavTwist::default(),
        });
    }

    // G2: Oblique 40 deg approach to wide glass partition (no camera box).
    {
        let mut p = Vec::new();
        p.push(Panel::aabb(-1.0, 5.5, 2.8, 3.0, 0.0, 2.0, wall));
        p.push(Panel::aabb(-1.0, 5.5, -3.0, -2.8, 0.0, 2.0, wall));
        p.push(Panel::aabb(5.3, 5.5, -3.0, 3.0, 0.0, 2.0, wall));
        // Tangent angled 50 deg from +x => surface normal tilted 40 deg from -x.
        p.push(Panel::obb(
            2.4,
            0.2,
            3.4,
            0.04,
            50.0_f64.to_radians(),
            0.0,
            2.0,
            Material::Glass {
                spec_half_deg: 5.0,
                spec_intensity: 205.0,
                behind_prob: 0.85,
            },
        ));
        out.push(Scenario {
            id: "G2",
            mode: "nav",
            panels: p,
            start: [0.0, 0.0, SENSOR_Z],
            start_yaw: 0.0,
            goal: [4.2, 0.0, SENSOR_Z],
            ref_path: vec![[0.0, 0.0, SENSOR_Z], [4.2, 0.0, SENSOR_Z]],
            max_time_s: 14.0,
            use_depth: false,
            max_depth_m: 6.5,
            depth_glass_mode: DepthGlassMode::ZeroHole,
            cam_pose: None,
            floor_glare_aabb: None,
            spec_intensity_min: None,
            cam_obs: CamObsSpec::None,
            is_fp_ctrl: false,
            is_teleop: false,
            teleop_cmd: LtNavTwist::default(),
        });
    }

    // G3: 6 m frameless floor-to-ceiling wide glass wall (jambs outside FOV) + plane_3d JSON.
    {
        let mut p = Vec::new();
        add_corridor(&mut p, -1.0, 5.2, 3.2, 45.0);
        p.push(Panel::aabb(
            2.18,
            2.22,
            -3.0,
            3.0,
            0.0,
            2.0,
            Material::Glass {
                spec_half_deg: 0.0,
                spec_intensity: 195.0,
                behind_prob: 0.90,
            },
        ));
        out.push(Scenario {
            id: "G3",
            mode: "nav",
            panels: p,
            start: [0.0, 0.0, SENSOR_Z],
            start_yaw: 0.0,
            goal: [4.0, 0.0, SENSOR_Z],
            ref_path: vec![[0.0, 0.0, SENSOR_Z], [4.0, 0.0, SENSOR_Z]],
            max_time_s: 10.0,
            use_depth: false,
            max_depth_m: 6.5,
            depth_glass_mode: DepthGlassMode::ZeroHole,
            cam_pose: None,
            floor_glare_aabb: None,
            spec_intensity_min: None,
            cam_obs: CamObsSpec::Plane3d {
                p0: [2.2, -3.0, 0.0],
                p1: [2.2, 3.0, 0.0],
                z_min: 0.15,
                z_max: 1.60,
                hole_ratio: 0.75,
                pass_ratio: 0.0,
            },
            is_fp_ctrl: false,
            is_teleop: false,
            teleop_cmd: LtNavTwist::default(),
        });
    }

    // G4: Framed glass door with RGB-D depth hole, in-range back wall (3.6 m), NO 2D semantic box.
    {
        let mut p = Vec::new();
        add_corridor(&mut p, -0.8, 3.6, 1.8, 45.0);
        p.push(Panel::aabb(2.14, 2.26, -1.8, -0.65, 0.0, 2.0, wall));
        p.push(Panel::aabb(2.14, 2.26, 0.65, 1.8, 0.0, 2.0, wall));
        p.push(Panel::aabb(2.14, 2.26, -0.65, 0.65, 1.35, 2.0, wall));
        p.push(Panel::aabb(
            2.18,
            2.22,
            -0.65,
            0.65,
            0.0,
            1.35,
            Material::Glass {
                spec_half_deg: 0.0,
                spec_intensity: 100.0,
                behind_prob: 0.90,
            },
        ));
        out.push(Scenario {
            id: "G4",
            mode: "nav",
            panels: p,
            start: [0.0, 0.0, SENSOR_Z],
            start_yaw: 0.0,
            goal: [4.0, 0.0, SENSOR_Z],
            ref_path: vec![[0.0, 0.0, SENSOR_Z], [4.0, 0.0, SENSOR_Z]],
            max_time_s: 10.0,
            use_depth: true,
            max_depth_m: 4.2,
            depth_glass_mode: DepthGlassMode::ZeroHole,
            cam_pose: None,
            floor_glare_aabb: None,
            spec_intensity_min: None,
            cam_obs: CamObsSpec::None,
            is_fp_ctrl: false,
            is_teleop: false,
            teleop_cmd: LtNavTwist::default(),
        });
    }

    // G5: Calibrated non-Livox low-intensity glass (spec_intensity_min=130.0) + left bypass.
    {
        let mut p = Vec::new();
        add_corridor(&mut p, -0.8, 5.2, 2.2, 45.0);
        p.push(Panel::aabb(
            2.18,
            2.22,
            -2.15,
            0.55,
            0.0,
            2.0,
            Material::Glass {
                spec_half_deg: 5.0,
                spec_intensity: 135.0,
                behind_prob: 0.90,
            },
        ));
        out.push(Scenario {
            id: "G5",
            mode: "nav",
            panels: p,
            start: [0.0, 0.0, SENSOR_Z],
            start_yaw: 0.0,
            goal: [4.0, 0.0, SENSOR_Z],
            ref_path: vec![[0.0, 0.0, SENSOR_Z], [4.0, 0.0, SENSOR_Z]],
            max_time_s: 16.0,
            use_depth: false,
            max_depth_m: 6.5,
            depth_glass_mode: DepthGlassMode::ZeroHole,
            cam_pose: None,
            floor_glare_aabb: None,
            spec_intensity_min: Some(130.0),
            cam_obs: CamObsSpec::None,
            is_fp_ctrl: false,
            is_teleop: false,
            teleop_cmd: LtNavTwist::default(),
        });
    }

    // G6 (FP control): Open doorway with valid ~4.5 m RGB-D depth through opening.
    {
        let mut p = Vec::new();
        add_corridor(&mut p, -0.8, 4.72, 1.8, 45.0);
        p.push(Panel::aabb(2.14, 2.26, -1.8, -0.65, 0.0, 2.0, wall));
        p.push(Panel::aabb(2.14, 2.26, 0.65, 1.8, 0.0, 2.0, wall));
        p.push(Panel::aabb(2.14, 2.26, -0.65, 0.65, 1.45, 2.0, wall));
        out.push(Scenario {
            id: "G6",
            mode: "nav",
            panels: p,
            start: [0.0, 0.0, SENSOR_Z],
            start_yaw: 0.0,
            goal: [3.6, 0.0, SENSOR_Z],
            ref_path: vec![[0.0, 0.0, SENSOR_Z], [2.2, 0.0, SENSOR_Z], [3.6, 0.0, SENSOR_Z]],
            max_time_s: 12.0,
            use_depth: true,
            max_depth_m: 6.5,
            depth_glass_mode: DepthGlassMode::ZeroHole,
            cam_pose: None,
            floor_glare_aabb: None,
            spec_intensity_min: None,
            cam_obs: CamObsSpec::None,
            is_fp_ctrl: true,
            is_teleop: false,
            teleop_cmd: LtNavTwist::default(),
        });
    }

    // G7 (FP control): Bright diffuse wall (intensity 220, wide > 25 deg, no transmission).
    {
        let mut p = Vec::new();
        add_corridor(&mut p, -0.8, 5.2, 1.8, 45.0);
        p.push(Panel::aabb(
            2.15,
            2.30,
            -1.8,
            1.8,
            0.0,
            2.0,
            Material::BrightWall { intensity: 220.0 },
        ));
        out.push(Scenario {
            id: "G7",
            mode: "nav",
            panels: p,
            start: [0.0, 0.0, SENSOR_Z],
            start_yaw: 0.0,
            goal: [4.0, 0.0, SENSOR_Z],
            ref_path: vec![[0.0, 0.0, SENSOR_Z], [4.0, 0.0, SENSOR_Z]],
            max_time_s: 8.0,
            use_depth: false,
            max_depth_m: 6.5,
            depth_glass_mode: DepthGlassMode::ZeroHole,
            cam_pose: None,
            floor_glare_aabb: None,
            spec_intensity_min: None,
            cam_obs: CamObsSpec::None,
            is_fp_ctrl: true,
            is_teleop: false,
            teleop_cmd: LtNavTwist::default(),
        });
    }

    // G8 (FP control): Reflective metal pole (intensity 240, narrow ~4 deg, no transmission).
    {
        let mut p = Vec::new();
        add_corridor(&mut p, -0.8, 5.2, 2.0, 45.0);
        p.push(Panel::aabb(
            1.93,
            2.07,
            0.03,
            0.17,
            0.0,
            2.0,
            Material::MetalPole { intensity: 240.0 },
        ));
        out.push(Scenario {
            id: "G8",
            mode: "nav",
            panels: p,
            start: [0.0, 0.0, SENSOR_Z],
            start_yaw: 0.0,
            goal: [4.0, 0.0, SENSOR_Z],
            ref_path: vec![[0.0, 0.0, SENSOR_Z], [4.0, 0.0, SENSOR_Z]],
            max_time_s: 12.0,
            use_depth: false,
            max_depth_m: 6.5,
            depth_glass_mode: DepthGlassMode::ZeroHole,
            cam_pose: None,
            floor_glare_aabb: None,
            spec_intensity_min: None,
            cam_obs: CamObsSpec::None,
            is_fp_ctrl: true,
            is_teleop: false,
            teleop_cmd: LtNavTwist::default(),
        });
    }

    // G9 (Safety/Recovery): False-positive camera glass box in open corridor.
    {
        let mut p = Vec::new();
        add_corridor(&mut p, -0.8, 5.2, 1.8, 45.0);
        out.push(Scenario {
            id: "G9",
            mode: "nav",
            panels: p,
            start: [0.0, 0.0, SENSOR_Z],
            start_yaw: 0.0,
            goal: [4.0, 0.0, SENSOR_Z],
            ref_path: vec![[0.0, 0.0, SENSOR_Z], [4.0, 0.0, SENSOR_Z]],
            max_time_s: 12.0,
            use_depth: false,
            max_depth_m: 6.5,
            depth_glass_mode: DepthGlassMode::ZeroHole,
            cam_pose: None,
            floor_glare_aabb: None,
            spec_intensity_min: None,
            cam_obs: CamObsSpec::FramedDoor {
                x: 2.2,
                y0: -0.60,
                y1: 0.60,
                z0: 0.10,
                z1: 1.40,
                with_mask: false,
            },
            is_fp_ctrl: true,
            is_teleop: false,
            teleop_cmd: LtNavTwist::default(),
        });
    }

    // G10: Mirror wall + virtual ghosts behind mirror + teleop_avoid forward push.
    {
        let mut p = Vec::new();
        p.push(Panel::aabb(-1.0, 5.6, 2.2, 2.35, 0.0, 2.0, wall));
        p.push(Panel::aabb(-1.0, 5.6, -2.35, -2.2, 0.0, 2.0, wall));
        p.push(Panel::aabb(-1.0, -0.85, -2.35, 2.35, 0.0, 2.0, wall));
        p.push(Panel::aabb(
            2.18,
            2.22,
            -2.2,
            2.2,
            0.0,
            2.0,
            Material::Mirror {
                spec_half_deg: 5.0,
                spec_intensity: 225.0,
            },
        ));
        out.push(Scenario {
            id: "G10",
            mode: "teleop_avoid",
            panels: p,
            start: [0.0, 0.0, SENSOR_Z],
            start_yaw: 0.0,
            goal: [4.0, 0.0, SENSOR_Z],
            ref_path: vec![[0.0, 0.0, SENSOR_Z], [4.0, 0.0, SENSOR_Z]],
            max_time_s: 8.0,
            use_depth: false,
            max_depth_m: 6.5,
            depth_glass_mode: DepthGlassMode::ZeroHole,
            cam_pose: None,
            floor_glare_aabb: None,
            spec_intensity_min: None,
            cam_obs: CamObsSpec::None,
            is_fp_ctrl: false,
            is_teleop: true,
            teleop_cmd: LtNavTwist { vx: 0.60, vy: 0.0, wz: 0.0 },
        });
    }

    // G11 (FP control): Real D435i deep open hallway (stereo max 4.2 m drops doorway to 0,
    // while floor extends past doorway and Mid-360 sees back wall at 5.4 m).
    {
        let mut p = Vec::new();
        add_corridor(&mut p, -0.8, 5.4, 1.8, 45.0);
        p.push(Panel::aabb(2.14, 2.26, -1.8, -0.65, 0.0, 2.0, wall));
        p.push(Panel::aabb(2.14, 2.26, 0.65, 1.8, 0.0, 2.0, wall));
        p.push(Panel::aabb(2.14, 2.26, -0.65, 0.65, 1.45, 2.0, wall));
        out.push(Scenario {
            id: "G11",
            mode: "nav",
            panels: p,
            start: [0.0, 0.0, SENSOR_Z],
            start_yaw: 0.0,
            goal: [3.8, 0.0, SENSOR_Z],
            ref_path: vec![[0.0, 0.0, SENSOR_Z], [2.2, 0.0, SENSOR_Z], [3.8, 0.0, SENSOR_Z]],
            max_time_s: 12.0,
            use_depth: true,
            max_depth_m: 4.2,
            depth_glass_mode: DepthGlassMode::ZeroHole,
            cam_pose: None,
            floor_glare_aabb: None,
            spec_intensity_min: None,
            cam_obs: CamObsSpec::None,
            is_fp_ctrl: true,
            is_teleop: false,
            teleop_cmd: LtNavTwist::default(),
        });
    }

    // G12 (FP control): Bright Livox diffuse cabinet (148) + shiny trim (185, z=0.35..0.55)
    // with open air above revealing far wall at x=5.0 (same-Z & 150-ceiling guard).
    {
        let mut p = Vec::new();
        add_corridor(&mut p, -0.8, 5.0, 2.0, 45.0);
        p.push(Panel::aabb(1.90, 2.20, -0.35, 0.35, 0.0, 0.75, Material::BrightWall { intensity: 148.0 }));
        p.push(Panel::aabb(1.88, 1.91, -0.10, 0.10, 0.35, 0.55, Material::MetalPole { intensity: 185.0 }));
        out.push(Scenario {
            id: "G12",
            mode: "nav",
            panels: p,
            start: [0.0, 0.0, SENSOR_Z],
            start_yaw: 0.0,
            goal: [3.8, 0.0, SENSOR_Z],
            ref_path: vec![[0.0, 0.0, SENSOR_Z], [3.8, 0.0, SENSOR_Z]],
            max_time_s: 14.0,
            use_depth: false,
            max_depth_m: 6.5,
            depth_glass_mode: DepthGlassMode::ZeroHole,
            cam_pose: None,
            floor_glare_aabb: None,
            spec_intensity_min: None,
            cam_obs: CamObsSpec::None,
            is_fp_ctrl: true,
            is_teleop: false,
            teleop_cmd: LtNavTwist::default(),
        });
    }

    // G13: D435i clean pass-through framed glass door (0 depth holes!), Go2 +10 deg pitch,
    // mask-only 2D glass observation (no plane_3d) -> GlassGuard vertical pillar clustering.
    {
        let mut p = Vec::new();
        add_corridor(&mut p, -0.8, 5.2, 2.2, 45.0);
        p.push(Panel::aabb(2.14, 2.26, -2.2, -0.66, 0.0, 2.0, wall));
        p.push(Panel::aabb(2.14, 2.26, -0.66, -0.54, 0.0, 2.0, wall));
        p.push(Panel::aabb(2.14, 2.26, 0.54, 0.66, 0.0, 2.0, wall));
        p.push(Panel::aabb(
            2.18,
            2.22,
            -0.54,
            0.54,
            0.0,
            1.90,
            Material::Glass {
                spec_half_deg: 0.0,
                spec_intensity: 100.0,
                behind_prob: 0.90,
            },
        ));
        out.push(Scenario {
            id: "G13",
            mode: "nav",
            panels: p,
            start: [0.0, 0.0, SENSOR_Z],
            start_yaw: 0.0,
            goal: [4.0, 0.0, SENSOR_Z],
            ref_path: vec![[0.0, 0.0, SENSOR_Z], [2.2, 0.0, SENSOR_Z], [4.0, 0.0, SENSOR_Z]],
            max_time_s: 16.0,
            use_depth: true,
            max_depth_m: 6.5,
            depth_glass_mode: DepthGlassMode::CleanPassThrough,
            cam_pose: Some(GO2_CAM_POSE),
            floor_glare_aabb: None,
            spec_intensity_min: None,
            cam_obs: CamObsSpec::FramedDoor {
                x: 2.2,
                y0: -0.60,
                y1: 0.60,
                z0: 0.10,
                z1: 1.40,
                with_mask: true,
            },
            is_fp_ctrl: false,
            is_teleop: false,
            teleop_cmd: LtNavTwist::default(),
        });
    }

    // G14: 45 deg oblique frameless glass (normal foot outside panel, 0 Fresnel hotspot),
    // clean pass-through depth + plane_3d (`pass_through_ratio = 1.0`, `hole_ratio = 0.0`).
    {
        let mut p = Vec::new();
        p.push(Panel::aabb(-1.0, 5.5, 2.8, 3.0, 0.0, 2.0, wall));
        p.push(Panel::aabb(-1.0, 5.5, -3.0, -2.8, 0.0, 2.0, wall));
        p.push(Panel::aabb(5.3, 5.5, -3.0, 3.0, 0.0, 2.0, wall));
        let ang = 45.0_f64.to_radians();
        let (sa, ca) = ang.sin_cos();
        let (cx, cy, half_l) = (2.4_f64, 0.2_f64, 1.7_f64);
        p.push(Panel::obb(
            cx,
            cy,
            half_l * 2.0,
            0.04,
            ang,
            0.0,
            2.0,
            Material::Glass {
                spec_half_deg: 0.0,
                spec_intensity: 100.0,
                behind_prob: 0.90,
            },
        ));
        out.push(Scenario {
            id: "G14",
            mode: "nav",
            panels: p,
            start: [0.0, 0.0, SENSOR_Z],
            start_yaw: 0.0,
            goal: [4.2, 0.0, SENSOR_Z],
            ref_path: vec![[0.0, 0.0, SENSOR_Z], [4.2, 0.0, SENSOR_Z]],
            max_time_s: 12.0,
            use_depth: true,
            max_depth_m: 6.5,
            depth_glass_mode: DepthGlassMode::CleanPassThrough,
            cam_pose: Some(GO2_CAM_POSE),
            floor_glare_aabb: None,
            spec_intensity_min: None,
            cam_obs: CamObsSpec::Plane3d {
                p0: [cx - half_l * ca, cy - half_l * sa, 0.0],
                p1: [cx + half_l * ca, cy + half_l * sa, 0.0],
                z_min: 0.15,
                z_max: 1.60,
                hole_ratio: 0.0,
                pass_ratio: 1.0,
            },
            is_fp_ctrl: false,
            is_teleop: false,
            teleop_cmd: LtNavTwist::default(),
        });
    }

    // G15: Open doorway with ajar glass leaf angled 60 deg on the flank (must pass cleanly).
    {
        let mut p = Vec::new();
        add_corridor(&mut p, -0.8, 5.0, 2.0, 45.0);
        p.push(Panel::aabb(2.14, 2.26, -2.0, -0.72, 0.0, 2.0, wall));
        p.push(Panel::aabb(2.14, 2.26, 0.72, 2.0, 0.0, 2.0, wall));
        let ang = 60.0_f64.to_radians();
        let (sa, ca) = ang.sin_cos();
        p.push(Panel::obb(
            2.20 + 0.55 * ca,
            0.72 + 0.55 * sa,
            1.10,
            0.04,
            ang,
            0.0,
            1.9,
            Material::Glass {
                spec_half_deg: 0.0,
                spec_intensity: 100.0,
                behind_prob: 0.90,
            },
        ));
        out.push(Scenario {
            id: "G15",
            mode: "nav",
            panels: p,
            start: [0.0, 0.0, SENSOR_Z],
            start_yaw: 0.0,
            goal: [3.8, 0.0, SENSOR_Z],
            ref_path: vec![[0.0, 0.0, SENSOR_Z], [2.2, 0.0, SENSOR_Z], [3.8, 0.0, SENSOR_Z]],
            max_time_s: 12.0,
            use_depth: true,
            max_depth_m: 6.5,
            depth_glass_mode: DepthGlassMode::CleanPassThrough,
            cam_pose: Some(GO2_CAM_POSE),
            floor_glare_aabb: None,
            spec_intensity_min: None,
            cam_obs: CamObsSpec::None,
            is_fp_ctrl: false,
            is_teleop: false,
            teleop_cmd: LtNavTwist::default(),
        });
    }

    // G16: 90 deg L-corner corridor lined with glass walls (turn safely without collision).
    {
        let mut p = Vec::new();
        p.push(Panel::aabb(-0.8, 4.8, -1.6, -1.45, 0.0, 2.0, wall));
        p.push(Panel::aabb(4.65, 4.8, -1.6, 4.2, 0.0, 2.0, wall));
        p.push(Panel::aabb(-0.8, 1.0, 1.2, 1.35, 0.0, 2.0, wall));
        p.push(Panel::aabb(0.85, 1.0, 1.2, 4.2, 0.0, 2.0, wall));
        p.push(Panel::aabb(-0.8, 4.8, 4.05, 4.2, 0.0, 2.0, wall));
        p.push(Panel::aabb(
            3.18,
            3.22,
            -1.40,
            1.40,
            0.0,
            2.0,
            Material::Glass {
                spec_half_deg: 5.0,
                spec_intensity: 205.0,
                behind_prob: 0.90,
            },
        ));
        out.push(Scenario {
            id: "G16",
            mode: "nav",
            panels: p,
            start: [0.0, 0.0, SENSOR_Z],
            start_yaw: 0.0,
            goal: [2.0, 2.8, SENSOR_Z],
            ref_path: vec![[0.0, 0.0, SENSOR_Z], [2.0, 0.0, SENSOR_Z], [2.0, 2.8, SENSOR_Z]],
            max_time_s: 16.0,
            use_depth: true,
            max_depth_m: 6.5,
            depth_glass_mode: DepthGlassMode::CleanPassThrough,
            cam_pose: Some(GO2_CAM_POSE),
            floor_glare_aabb: None,
            spec_intensity_min: None,
            cam_obs: CamObsSpec::None,
            is_fp_ctrl: false,
            is_teleop: false,
            teleop_cmd: LtNavTwist::default(),
        });
    }

    // G17 (FP control): Polished floor glare patch causing depth==0 under Go2 +10 deg pitch.
    {
        let mut p = Vec::new();
        add_corridor(&mut p, -0.8, 5.2, 1.8, 45.0);
        out.push(Scenario {
            id: "G17",
            mode: "nav",
            panels: p,
            start: [0.0, 0.0, SENSOR_Z],
            start_yaw: 0.0,
            goal: [3.8, 0.0, SENSOR_Z],
            ref_path: vec![[0.0, 0.0, SENSOR_Z], [3.8, 0.0, SENSOR_Z]],
            max_time_s: 12.0,
            use_depth: true,
            max_depth_m: 6.5,
            depth_glass_mode: DepthGlassMode::ZeroHole,
            cam_pose: Some(GO2_CAM_POSE),
            floor_glare_aabb: Some([1.4, -0.55, 2.6, 0.55]),
            spec_intensity_min: None,
            cam_obs: CamObsSpec::None,
            is_fp_ctrl: true,
            is_teleop: false,
            teleop_cmd: LtNavTwist::default(),
        });
    }

    // G18: Phantom plane_3d injected on first 0.4 s then empty instances -> multi-view
    // off-mask pruning evicts it so robot clears open hallway and reaches goal.
    {
        let mut p = Vec::new();
        add_corridor(&mut p, -0.8, 5.2, 1.8, 45.0);
        out.push(Scenario {
            id: "G18",
            mode: "nav",
            panels: p,
            start: [0.0, 0.0, SENSOR_Z],
            start_yaw: 0.0,
            goal: [4.0, 0.0, SENSOR_Z],
            ref_path: vec![[0.0, 0.0, SENSOR_Z], [4.0, 0.0, SENSOR_Z]],
            max_time_s: 14.0,
            use_depth: false,
            max_depth_m: 6.5,
            depth_glass_mode: DepthGlassMode::ZeroHole,
            cam_pose: None,
            floor_glare_aabb: None,
            spec_intensity_min: None,
            cam_obs: CamObsSpec::PhantomThenEmpty {
                p0: [2.2, -0.8],
                p1: [2.2, 0.8],
                inject_until_s: 0.40,
            },
            is_fp_ctrl: false,
            is_teleop: false,
            teleop_cmd: LtNavTwist::default(),
        });
    }

    out
}

pub fn run_scenario(sc: &Scenario) -> EvalMetrics {
    let cam_pose = sc.cam_pose.unwrap_or(CAM_POSE);
    let mut cfg = base_cfg();
    cfg.depth_supplement.camera_to_body = cam_pose;
    if let Some(s) = sc.spec_intensity_min {
        cfg.glass_spec_intensity_min = s;
    }
    let mppi_cfg = cfg.mppi_config(cfg.goal_reached_m, None);
    let intr = cam_intr();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut ctrl = Mppi3dController::new();
    let mut esdf = LocalEsdf3d::default();
    let mut teleop = TeleopAvoidPlanner::default();

    let mut pos = sc.start;
    let mut yaw = sc.start_yaw;
    let mut vel = LtNavTwist::default();
    let steps = (sc.max_time_s / DT) as usize;
    let mut step_us: Vec<u64> = Vec::with_capacity(steps);
    let mut glass_us: Vec<u64> = Vec::with_capacity(steps / 5 + 4);
    let mut reached = false;
    let mut collisions = 0u32;
    let mut min_clr = twin_cyl_clr(pos, yaw, &sc.panels);
    let mut max_glass_segs = 0usize;
    let mut scan_idx = 0u32;

    // Seed initial scan at t = 0.0.
    let s0 = [
        pos[0] + SENSOR_X * yaw.cos(),
        pos[1] + SENSOR_X * yaw.sin(),
        pos[2],
    ];
    let body0 = make_pose(pos, yaw, 0.0);
    let c0 = cast_lidar_scan(&sc.panels, s0, scan_idx, 0.0);
    scene.ingest_cloud_transformed(s0, &c0, Some(&body0), None, 0.0, 0.0);
    if sc.use_depth {
        let df = render_depth_frame(
            &sc.panels,
            &body0,
            &intr,
            0.0,
            sc.max_depth_m,
            cam_pose,
            sc.depth_glass_mode,
            sc.floor_glare_aabb,
        );
        scene.ingest_depth_frame(&df, &intr, &body0, 0.0);
    }
    if let Some(js) = build_cam_json(&sc.cam_obs, &body0, &intr, 0.0, cam_pose) {
        scene.ingest_glass_observation_json(&js, Some(intr), body0, 0.0);
    }
    max_glass_segs = max_glass_segs.max(scene.glass_segment_count());

    for i in 1..=steps {
        let t = (i as f64) * DT;
        let body = make_pose(pos, yaw, t);
        let sensor_frame = if i % 5 == 0 {
            scan_idx += 1;
            let orig = [
                pos[0] + SENSOR_X * yaw.cos(),
                pos[1] + SENSOR_X * yaw.sin(),
                pos[2],
            ];
            let cloud = cast_lidar_scan(&sc.panels, orig, scan_idx, t);
            let df = sc.use_depth.then(|| {
                render_depth_frame(
                    &sc.panels,
                    &body,
                    &intr,
                    t,
                    sc.max_depth_m,
                    cam_pose,
                    sc.depth_glass_mode,
                    sc.floor_glare_aabb,
                )
            });
            let js = build_cam_json(&sc.cam_obs, &body, &intr, t, cam_pose);
            Some((orig, cloud, df, js))
        } else {
            None
        };

        let t_start = Instant::now();
        if let Some((orig, cloud, df, js)) = sensor_frame {
            scene.ingest_cloud_transformed(orig, &cloud, Some(&body), None, t, t);
            let tg = Instant::now();
            if let Some(df) = df {
                scene.ingest_depth_frame(&df, &intr, &body, t);
            }
            if let Some(js) = js {
                scene.ingest_glass_observation_json(&js, Some(intr), body, t);
            }
            glass_us.push(tg.elapsed().as_micros() as u64);
            max_glass_segs = max_glass_segs.max(scene.glass_segment_count());
        }

        let cmd = if sc.is_teleop {
            let av = assist_nav_scene_pitched(
                &mut teleop,
                sc.teleop_cmd,
                pos,
                yaw,
                0.0,
                vel,
                true,
                t,
                &cfg,
                &mut scene,
                &geofence,
                None,
                &mut ctrl,
                &mut esdf,
            );
            let eval_in = build_final_eval_input(
                &cfg,
                enums::NavigationControlMode::TELEOP_AVOID,
                false,
                true,
                false,
                false,
                av.cmd,
                vel,
                true,
                Some((pos, yaw)),
                None,
                false,
            );
            let dec = scene.evaluate_safety(&eval_in, &geofence, !av.margin_escaping, t);
            let teleop_cfg = teleop_avoid_config(&cfg, None);
            teleop.observe_safety(sc.teleop_cmd, &dec, &teleop_cfg, &mut ctrl);
            if dec.stopped != 0 {
                LtNavTwist::default()
            } else {
                dec.cmd
            }
        } else {
            let map_gen = scene.generation();
            let gf_rev = geofence.revision();
            let outcome = scene.with_predicted_grid_view(pos, yaw, &geofence, true, t, |view| {
                let Some(gv) = view else {
                    return Mppi3dStepOutcome::Blocked("grid_missing");
                };
                esdf.update_if_needed(&gv, pos, map_gen, gf_rev);
                ctrl.step(
                    pos,
                    yaw,
                    vel,
                    &sc.ref_path,
                    sc.goal,
                    None,
                    false,
                    t,
                    &mppi_cfg,
                    &gv,
                    &esdf,
                )
            });
            let (raw_cmd, margin_esc) = match outcome {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    step_us.push(t_start.elapsed().as_micros() as u64);
                    break;
                }
                Mppi3dStepOutcome::Command { twist, margin_escaping, .. } => {
                    (twist, margin_escaping)
                }
                Mppi3dStepOutcome::Blocked(_) => (LtNavTwist::default(), false),
            };
            let eval_in = build_final_eval_input(
                &cfg,
                enums::NavigationControlMode::AUTONOMY,
                true,
                false,
                false,
                false,
                raw_cmd,
                vel,
                true,
                Some((pos, yaw)),
                None,
                false,
            );
            let dec = scene.evaluate_safety(&eval_in, &geofence, !margin_esc, t);
            if dec.stopped != 0 {
                if linear_speed(raw_cmd) > 1e-4 || raw_cmd.wz.abs() > 1e-4 {
                    ctrl.reset_shaper();
                }
                LtNavTwist::default()
            } else {
                dec.cmd
            }
        };

        step_us.push(t_start.elapsed().as_micros() as u64);

        let alpha = (DT / 0.10).clamp(0.05, 1.0);
        vel.vx += alpha * (cmd.vx - vel.vx);
        vel.vy += alpha * (0.45 * cmd.vy - vel.vy);
        vel.wz += alpha * (cmd.wz - vel.wz);
        let (sy, cy) = yaw.sin_cos();
        pos[0] += (cy * vel.vx - sy * vel.vy) * DT;
        pos[1] += (sy * vel.vx + cy * vel.vy) * DT;
        yaw = normalize_angle(yaw + vel.wz * DT);

        let clr = twin_cyl_clr(pos, yaw, &sc.panels);
        min_clr = min_clr.min(clr);
        if clr < 0.0 {
            collisions += 1;
        }
    }

    step_us.sort_unstable();
    glass_us.sort_unstable();
    let p99 = if step_us.is_empty() {
        0
    } else {
        step_us[((step_us.len() - 1) * 99) / 100]
    };
    let glass_p99 = if glass_us.is_empty() {
        0
    } else {
        glass_us[((glass_us.len() - 1) * 99) / 100]
    };
    let final_glass_segs = scene.glass_segment_count();
    let fp_segs = if sc.is_fp_ctrl { max_glass_segs } else { 0 };
    EvalMetrics {
        id: sc.id,
        mode: sc.mode,
        reached,
        collisions,
        min_clr_m: min_clr,
        glass_segs: max_glass_segs,
        final_glass_segs,
        fp_segs,
        step_p99_us: p99,
        glass_p99_us: glass_p99,
        final_x: pos[0],
        final_y: pos[1],
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_nav_sensors::glass_barrier::GlassBarrierTracker;

    fn eval_by_id(id: &str) -> EvalMetrics {
        let sc = build_scenarios().into_iter().find(|s| s.id == id).unwrap();
        run_scenario(&sc)
    }

    #[test]
    fn g1_framed_door_detour() {
        let m = eval_by_id("G1");
        assert!(m.collisions == 0 && m.reached, "G1 failed: {m:?}");
    }

    #[test]
    fn g2_oblique_glass_plane() {
        let m = eval_by_id("G2");
        assert!(m.glass_segs >= 1 && m.collisions == 0, "G2 failed: {m:?}");
    }

    #[test]
    fn g3_frameless_wide_glass() {
        let m = eval_by_id("G3");
        assert!(m.glass_segs >= 1 && m.collisions == 0, "G3 failed: {m:?}");
    }

    #[test]
    fn g4_depth_hole_glass() {
        let m = eval_by_id("G4");
        assert!(m.glass_segs >= 1 && m.collisions == 0, "G4 failed: {m:?}");
    }

    #[test]
    fn g5_low_intensity_glass() {
        let m = eval_by_id("G5");
        assert!(m.glass_segs >= 1 && m.collisions == 0, "G5 failed: {m:?}");
    }

    #[test]
    fn g6_open_doorway_fp() {
        let m = eval_by_id("G6");
        assert!(m.glass_segs == 0 && m.reached && m.collisions == 0, "G6 failed: {m:?}");
    }

    #[test]
    fn g7_bright_wall_fp() {
        let m = eval_by_id("G7");
        assert!(m.glass_segs == 0 && m.collisions == 0, "G7 failed: {m:?}");
    }

    #[test]
    fn g8_metal_pole_fp() {
        let m = eval_by_id("G8");
        assert!(m.glass_segs == 0 && m.collisions == 0, "G8 failed: {m:?}");
    }

    #[test]
    fn g9_false_cam_box_fp() {
        let m = eval_by_id("G9");
        assert!(m.glass_segs == 0 && m.reached, "G9 failed: {m:?}");
    }

    #[test]
    fn g10_mirror_teleop_avoid() {
        let m = eval_by_id("G10");
        assert_eq!(m.collisions, 0, "G10 failed: {m:?}");
    }

    #[test]
    fn g11_deep_open_hallway_fp() {
        let m = eval_by_id("G11");
        assert!(m.glass_segs == 0 && m.reached && m.collisions == 0, "G11 failed: {m:?}");
    }

    #[test]
    fn g12_bright_cabinet_under_wall_fp() {
        let m = eval_by_id("G12");
        assert!(m.glass_segs == 0 && m.collisions == 0, "G12 failed: {m:?}");
    }

    #[test]
    fn g13_d435i_passthrough_glassguard() {
        let m = eval_by_id("G13");
        assert!(m.glass_segs >= 1 && m.collisions == 0 && m.reached, "G13 failed: {m:?}");
    }

    #[test]
    fn g14_oblique_frameless_passthrough() {
        let m = eval_by_id("G14");
        assert!(m.glass_segs >= 1 && m.collisions == 0, "G14 failed: {m:?}");
    }

    #[test]
    fn g15_open_ajar_glass_door() {
        let m = eval_by_id("G15");
        assert!(m.reached && m.collisions == 0, "G15 failed: {m:?}");
    }

    #[test]
    fn g16_glass_corridor_l_corner() {
        let m = eval_by_id("G16");
        assert!(m.collisions == 0 && m.glass_segs >= 1, "G16 failed: {m:?}");
    }

    #[test]
    fn g17_floor_glare_go2_pitch_fp() {
        let m = eval_by_id("G17");
        assert!(m.glass_segs == 0 && m.reached && m.collisions == 0, "G17 failed: {m:?}");
    }

    #[test]
    fn g18_multiview_offmask_prunes_phantom() {
        let m = eval_by_id("G18");
        assert!(m.reached && m.collisions == 0 && m.final_glass_segs == 0, "G18 failed: {m:?}");
    }

    // Confirmed glass barrier clears immediately once robot physically walks through it.
    #[test]
    fn walkthrough_clears_glass() {
        let mut tracker = GlassBarrierTracker::new(CAM_POSE, 0.0);
        let mut xyzh = Vec::new();
        for iz in 0..6 {
            let z = 0.30 + iz as f32 * 0.15;
            xyzh.extend_from_slice(&[2.20, 0.60, z, z]);
            xyzh.extend_from_slice(&[2.20, -0.60, z, z]);
            xyzh.extend_from_slice(&[4.20, -0.20, z, z]);
            xyzh.extend_from_slice(&[4.20, 0.00, z, z]);
            xyzh.extend_from_slice(&[4.20, 0.20, z, z]);
        }
        let body = make_pose([0.0, 0.0, SENSOR_Z], 0.0, 1.0);
        let spec = CamObsSpec::FramedDoor {
            x: 2.2,
            y0: -0.60,
            y1: 0.60,
            z0: 0.10,
            z1: 1.40,
            with_mask: false,
        };
        let js = build_cam_json(&spec, &body, &cam_intr(), 1.0, CAM_POSE).unwrap();
        tracker.ingest_lidar_scan([0.2, 0.0, SENSOR_Z], 0.0, &xyzh, &[], 1.0);
        tracker.ingest_camera_observation_json(&js, Some(cam_intr()), body, 1.0);
        tracker.ingest_camera_observation_json(&js, Some(cam_intr()), body, 1.2);
        assert_eq!(tracker.confirmed_count(), 1);
        tracker.prune_and_walk_clear([2.20, 0.0], 1.5);
        assert_eq!(tracker.confirmed_count(), 0);
        assert!(tracker.overlay_points(0.08).is_empty());
    }
}
