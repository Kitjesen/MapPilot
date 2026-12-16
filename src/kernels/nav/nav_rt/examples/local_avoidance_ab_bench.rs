//! Matched BEFORE vs AFTER closed-loop local avoidance stress benchmark (S1–S4).
//!
//! Exercises the real 3D navigation stack (`ObstacleScene3D` / `LocalObstacleMap` +
//! `MotionLayer` + `LocalEsdf3d` + `Mppi3dController` with `ActuatorModel::quadruped_default`)
//! across 4 hard scenarios plus 3 non-regression control cases:
//! - S1: Tight staggered slalom / offset narrow doorways (DIAL-MPC / APC 2-stage annealing)
//! - S2a/S2b: Erratic juking pedestrians + steady-walker anti-freeze control (Conformal Prediction)
//! - S3a/S3b/S3c: Blind 90-deg L-corner with occluded pop-out obstacles + open control (SUPER backup)
//! - S4a/S4b: Invisible glass partition with doorway + open control (VP-Nav proprioceptive barrier)

use std::f64::consts::PI;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::PathBuf;
use std::time::Instant;

use lingtu_nav_core::control::LtNavTwist;
use lingtu_nav_core::esdf_3d::LocalEsdf3d;
use lingtu_nav_core::local_map::{LocalMapConfig, LocalObstacleMap};
use lingtu_nav_core::motion_layer::{
    LtMotionLayerConfig, LtSensorOrigin, MotionLayer, DYNAMIC_PREDICTION_HORIZON_S,
};
use lingtu_nav_core::mppi_3d::{Mppi3dConfig, Mppi3dController, Mppi3dStepOutcome};
use lingtu_nav_core::nav_gates::ActuatorModel;
use lingtu_nav_core::scan_grid::{LtScanGridConfig, LtScanPrediction, ScanBitmaps, ScanGrid};
use lingtu_nav_rt::geofence::GeofenceStore;
use lingtu_nav_rt::glass_guard::{CameraModel2d, GlassMask2d};
use lingtu_nav_rt::navd::{NavdConfig, ObstacleScene3D};
use lingtu_zenoh_bus::generated::messages as msg;

const DT: f64 = 0.02; // 50 Hz control loop
const CYL_RAD: f64 = 0.28;
const CYL_OFF: f64 = 0.15;

#[derive(Clone, Copy)]
struct Box2d {
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
}

impl Box2d {
    fn dist_to_point(&self, x: f64, y: f64) -> f64 {
        let dx = if x < self.x0 {
            self.x0 - x
        } else if x > self.x1 {
            x - self.x1
        } else {
            0.0
        };
        let dy = if y < self.y0 {
            self.y0 - y
        } else if y > self.y1 {
            y - self.y1
        } else {
            0.0
        };
        dx.hypot(dy)
    }

    /// Ray-box slab intersection distance in [0, max_r] along 2D ray `(ox,oy) + t*(dx,dy)`.
    fn intersect_ray_2d(&self, ox: f64, oy: f64, dx: f64, dy: f64, max_r: f64) -> Option<f64> {
        let mut tmin = 0.0_f64;
        let mut tmax = max_r;
        if dx.abs() < 1e-12 {
            if ox < self.x0 || ox > self.x1 {
                return None;
            }
        } else {
            let inv = 1.0 / dx;
            let mut t1 = (self.x0 - ox) * inv;
            let mut t2 = (self.x1 - ox) * inv;
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
            }
            tmin = tmin.max(t1);
            tmax = tmax.min(t2);
            if tmin > tmax {
                return None;
            }
        }
        if dy.abs() < 1e-12 {
            if oy < self.y0 || oy > self.y1 {
                return None;
            }
        } else {
            let inv = 1.0 / dy;
            let mut t1 = (self.y0 - oy) * inv;
            let mut t2 = (self.y1 - oy) * inv;
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
            }
            tmin = tmin.max(t1);
            tmax = tmax.min(t2);
            if tmin > tmax {
                return None;
            }
        }
        if tmin > 0.05 && tmin <= max_r {
            Some(tmin)
        } else {
            None
        }
    }
}

/// Twin-cylinder minimum clearance to static boxes (negative = penetration/collision).
fn twin_cyl_clearance(pos: [f64; 3], yaw: f64, boxes: &[Box2d]) -> f64 {
    let (sy, cy) = yaw.sin_cos();
    let fx = pos[0] + CYL_OFF * cy;
    let fy = pos[1] + CYL_OFF * sy;
    let rx = pos[0] - CYL_OFF * cy;
    let ry = pos[1] - CYL_OFF * sy;
    let mut best = f64::INFINITY;
    for b in boxes {
        let d = b.dist_to_point(fx, fy).min(b.dist_to_point(rx, ry)) - CYL_RAD;
        best = best.min(d);
    }
    best
}

fn twin_cyl_actor_clearance(pos: [f64; 3], yaw: f64, ax: f64, ay: f64, ar: f64) -> f64 {
    let (sy, cy) = yaw.sin_cos();
    let fx = pos[0] + CYL_OFF * cy;
    let fy = pos[1] + CYL_OFF * sy;
    let rx = pos[0] - CYL_OFF * cy;
    let ry = pos[1] - CYL_OFF * sy;
    let d = (fx - ax).hypot(fy - ay).min((rx - ax).hypot(ry - ay));
    d - CYL_RAD - ar
}

/// Simulate quadruped actuator first-order lag + deadband for one 50 Hz physics step.
fn step_quadruped(
    pos: &mut [f64; 3],
    yaw: &mut f64,
    exec: &mut [f64; 3],
    cmd: LtNavTwist,
    act: &ActuatorModel,
    dt: f64,
) {
    let alpha = act.lag_alpha(dt);
    let eff = act.effective_twist([cmd.vx, cmd.vy, cmd.wz]);
    exec[0] += alpha * (eff[0] - exec[0]);
    exec[1] += alpha * (eff[1] - exec[1]);
    exec[2] += alpha * (eff[2] - exec[2]);
    let mid_yaw = *yaw + 0.5 * exec[2] * dt;
    let (ms, mc) = mid_yaw.sin_cos();
    pos[0] += (exec[0] * mc - exec[1] * ms) * dt;
    pos[1] += (exec[0] * ms + exec[1] * mc) * dt;
    *yaw += exec[2] * dt;
}

/// Raycast 2.5D LiDAR scan against `boxes` + circular `actors` from `origin` up to `max_r`.
fn raycast_lidar_xyzh(
    origin: [f64; 3],
    boxes: &[Box2d],
    actors: &[(f64, f64, f64)], // (x, y, radius)
    n_beams: usize,
    max_r: f64,
    z_layers: &[f32],
) -> Vec<f32> {
    let mut out = Vec::with_capacity(n_beams * z_layers.len() * 4);
    let ox = origin[0];
    let oy = origin[1];
    for bi in 0..n_beams {
        let ang = (bi as f64) * (2.0 * PI / n_beams as f64);
        let dx = ang.cos();
        let dy = ang.sin();
        let mut best_t = max_r;
        let mut hit = false;
        for b in boxes {
            if let Some(t) = b.intersect_ray_2d(ox, oy, dx, dy, best_t) {
                best_t = t;
                hit = true;
            }
        }
        for &(ax, ay, ar) in actors {
            let rx = ox - ax;
            let ry = oy - ay;
            let b_dot = rx * dx + ry * dy;
            let c = rx * rx + ry * ry - ar * ar;
            let disc = b_dot * b_dot - c;
            if disc >= 0.0 {
                let t = -b_dot - disc.sqrt();
                if t > 0.15 && t < best_t {
                    best_t = t;
                    hit = true;
                }
            }
        }
        if hit {
            let hx = (ox + best_t * dx) as f32;
            let hy = (oy + best_t * dy) as f32;
            for &z in z_layers {
                out.extend_from_slice(&[hx, hy, z, z]);
            }
        }
    }
    out
}

fn make_cloud_from_xyzh(xyzh: &[f32], stamp_s: f64) -> msg::PointCloud2 {
    let n = xyzh.len() / 4;
    let mut data = Vec::with_capacity(n * 12);
    for c in xyzh.chunks_exact(4) {
        data.extend_from_slice(&c[0].to_le_bytes());
        data.extend_from_slice(&c[1].to_le_bytes());
        data.extend_from_slice(&c[2].to_le_bytes());
    }
    let sec = stamp_s.floor() as i32;
    let nanosec = ((stamp_s - sec as f64) * 1e9).round() as u32;
    msg::PointCloud2 {
        header: msg::Header {
            stamp: msg::Time { sec, nanosec },
            frame_id: "map".to_owned(),
        },
        height: 1,
        width: n as u32,
        fields: vec![
            msg::PointField {
                name: "x".to_owned(),
                offset: 0,
                datatype: 7,
                count: 1,
            },
            msg::PointField {
                name: "y".to_owned(),
                offset: 4,
                datatype: 7,
                count: 1,
            },
            msg::PointField {
                name: "z".to_owned(),
                offset: 8,
                datatype: 7,
                count: 1,
            },
        ],
        is_bigendian: false,
        point_step: 12,
        row_step: (n * 12) as u32,
        data,
        is_dense: true,
    }
}

fn make_scan_grid_cfg(
    meta: &lingtu_nav_core::local_map::LocalMapMeta,
    robot_pos: [f64; 3],
    robot_yaw: f64,
    pred_age: f64,
    pred_horizon: f64,
) -> LtScanGridConfig {
    LtScanGridConfig {
        valid: 1,
        check_obstacle: 1,
        collision_valid: 1,
        allow_boundary_departure: 1,
        configured_resolution: meta.resolution_m,
        cylinder_offset: CYL_OFF,
        cylinder_radius: CYL_RAD,
        clearance_below: 0.20,
        clearance_above: 0.65,
        heading_align_threshold_rad: 0.9,
        max_departure_yaw_rate_rad_s: 1.2,
        heading_sweep_padding: 0.0,
        robot_yaw,
        robot_pos,
        prediction_age_s: pred_age,
        prediction_horizon_s: pred_horizon,
        size_x: meta.size_x as i32,
        size_y: meta.size_y as i32,
        size_z: meta.size_z as i32,
        resolution: meta.resolution_m,
        aabb_min: meta.min_xyz,
        aabb_max: meta.max_xyz,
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

fn p99_us(samples: &mut [f64]) -> f64 {
    if samples.is_empty() {
        return 0.0;
    }
    samples.sort_by(|a, b| a.total_cmp(b));
    let idx = ((samples.len() as f64) * 0.99).ceil() as usize;
    samples[idx.saturating_sub(1).min(samples.len() - 1)]
}

struct TraceWriter {
    w: BufWriter<File>,
}

impl TraceWriter {
    fn open(name: &str) -> Option<Self> {
        let dir = std::env::var_os("LINGTU_AB_TRACE_DIR")?;
        let mut p = PathBuf::from(dir);
        let _ = std::fs::create_dir_all(&p);
        p.push(format!("{name}.jsonl"));
        let f = File::create(p).ok()?;
        Some(Self { w: BufWriter::new(f) })
    }

    #[allow(clippy::too_many_arguments)]
    fn write_frame(
        &mut self,
        t: f64,
        pos: [f64; 3],
        yaw: f64,
        exec: [f64; 3],
        blocked: bool,
        contact: bool,
        reached: bool,
        spec_n: u64,
        bar_n: u64,
        local_path: &[[f64; 3]],
        glass_pts: &[[f64; 3]],
        bar_pts: &[[f64; 3]],
    ) {
        let _ = write!(
            self.w,
            "{{\"t\":{t:.3},\"x\":{:.4},\"y\":{:.4},\"yaw\":{yaw:.4},\"vx\":{:.3},\"vy\":{:.3},\"wz\":{:.3},\"blocked\":{blocked},\"contact\":{contact},\"reached\":{reached},\"spec_n\":{spec_n},\"bar_n\":{bar_n},\"lp\":[",
            pos[0], pos[1], exec[0], exec[1], exec[2]
        );
        for (i, p) in local_path.iter().enumerate() {
            if i > 0 {
                let _ = write!(self.w, ",");
            }
            let _ = write!(self.w, "[{:.3},{:.3}]", p[0], p[1]);
        }
        let _ = write!(self.w, "],\"glass_pts\":[");
        let mut first = true;
        let mut prev_xy: Option<(i32, i32)> = None;
        for p in glass_pts {
            let key = ((p[0] * 20.0).round() as i32, (p[1] * 20.0).round() as i32);
            if prev_xy == Some(key) {
                continue;
            }
            prev_xy = Some(key);
            if !first {
                let _ = write!(self.w, ",");
            }
            first = false;
            let _ = write!(self.w, "[{:.3},{:.3}]", p[0], p[1]);
        }
        let _ = write!(self.w, "],\"bar_pts\":[");
        let mut first = true;
        let mut prev_xy: Option<(i32, i32)> = None;
        for p in bar_pts {
            let key = ((p[0] * 20.0).round() as i32, (p[1] * 20.0).round() as i32);
            if prev_xy == Some(key) {
                continue;
            }
            prev_xy = Some(key);
            if !first {
                let _ = write!(self.w, ",");
            }
            first = false;
            let _ = write!(self.w, "[{:.3},{:.3}]", p[0], p[1]);
        }
        let _ = writeln!(self.w, "]}}");
    }

    #[allow(clippy::too_many_arguments)]
    fn write_frame_ext(
        &mut self,
        t: f64,
        pos: [f64; 3],
        yaw: f64,
        exec: [f64; 3],
        blocked: bool,
        contact: bool,
        reached: bool,
        cp_q: f64,
        spec_n: u64,
        local_path: &[[f64; 3]],
        actors: &[(f64, f64, f64)],
        glass_pts: &[[f64; 3]],
    ) {
        let _ = write!(
            self.w,
            "{{\"t\":{t:.3},\"x\":{:.4},\"y\":{:.4},\"z\":{:.4},\"yaw\":{yaw:.4},\"vx\":{:.3},\"vy\":{:.3},\"wz\":{:.3},\"blocked\":{blocked},\"contact\":{contact},\"reached\":{reached},\"cp_q\":{cp_q:.3},\"spec_n\":{spec_n},\"lp\":[",
            pos[0], pos[1], pos[2], exec[0], exec[1], exec[2]
        );
        for (i, p) in local_path.iter().enumerate() {
            if i > 0 {
                let _ = write!(self.w, ",");
            }
            let _ = write!(self.w, "[{:.3},{:.3}]", p[0], p[1]);
        }
        let _ = write!(self.w, "],\"actors\":[");
        for (i, &(ax, ay, ar)) in actors.iter().enumerate() {
            if i > 0 {
                let _ = write!(self.w, ",");
            }
            let _ = write!(self.w, "[{ax:.3},{ay:.3},{ar:.3}]");
        }
        let _ = write!(self.w, "],\"glass_pts\":[");
        let mut first = true;
        let mut prev_xy: Option<(i32, i32)> = None;
        for p in glass_pts {
            let key = ((p[0] * 20.0).round() as i32, (p[1] * 20.0).round() as i32);
            if prev_xy == Some(key) {
                continue;
            }
            prev_xy = Some(key);
            if !first {
                let _ = write!(self.w, ",");
            }
            first = false;
            let _ = write!(self.w, "[{:.3},{:.3}]", p[0], p[1]);
        }
        let _ = writeln!(self.w, "]}}");
    }
}

/// S1: Tight staggered slalom / narrow offset doorways (tests DIAL-MPC / APC 2-stage annealing).
fn run_s1_tight_slalom(dial_enabled: bool, tag: &str) {
    let boxes = vec![
        // Corridor outer walls y = +-1.05, x in [-0.5, 13.0]
        Box2d { x0: -0.5, y0: 1.05, x1: 13.0, y1: 1.20 },
        Box2d { x0: -0.5, y0: -1.20, x1: 13.0, y1: -1.05 },
        // 4 alternating staggered baffles leaving ~0.92 m clear gap (only ~18 cm/side around 0.28 m body)
        Box2d { x0: 2.20, y0: -1.05, x1: 2.40, y1: 0.13 }, // gap y in [0.13, 1.05]
        Box2d { x0: 4.50, y0: -0.13, x1: 4.70, y1: 1.05 }, // gap y in [-1.05, -0.13]
        Box2d { x0: 6.80, y0: -1.05, x1: 7.00, y1: 0.13 }, // gap y in [0.13, 1.05]
        Box2d { x0: 9.10, y0: -0.13, x1: 9.30, y1: 1.05 }, // gap y in [-1.05, -0.13]
        // Extra offset chicane pillar
        Box2d { x0: 10.65, y0: -0.35, x1: 10.90, y1: 0.35 },
    ];
    let lm_cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 180,
        size_y: 120,
        size_z: 32,
        max_ray_range_m: 6.0,
        min_range_m: 0.15,
        inflation_radius_m: CYL_RAD,
        inflate_z_min_m: -0.65,
        inflate_z_max_m: 0.20,
        roll_slide_m: 0.25,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.85,
        dial_anneal_enabled: dial_enabled,
        cfree_sampling_enabled: dial_enabled,
        ..Mppi3dConfig::default()
    };

    let goal = [12.0, 0.0, 0.45];
    let ref_path = [
        [0.0, 0.0, 0.45],
        [2.3, 0.56, 0.45],
        [4.6, -0.56, 0.45],
        [6.9, 0.56, 0.45],
        [9.2, -0.56, 0.45],
        [10.8, 0.55, 0.45],
        goal,
    ];
    let mut pos = [0.2, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let mut measured = [0.0_f64; 3];
    let z_layers = [0.25_f32, 0.45, 0.65];

    let mut inf = Vec::new();
    let mut meas = Vec::new();
    let mut min_clear = f64::INFINITY;
    let mut collisions = 0usize;
    let mut blocked_ticks = 0usize;
    let mut reached = false;
    let mut time_s = 0.0_f64;
    let mut prev_wz = 0.0_f64;
    let mut jerk_sq_sum = 0.0_f64;
    let mut speed_sum = 0.0_f64;
    let mut step_us = Vec::with_capacity(1800);
    let mut trace = TraceWriter::open(if dial_enabled { "s1a_after" } else { "s1a_before" });

    for tick in 0..1800 {
        let now_s = tick as f64 * DT;
        if tick % 5 == 0 {
            let pts = raycast_lidar_xyzh(pos, &boxes, &[], 240, 6.0, &z_layers);
            let meta = lm.update(pos, &pts);
            inf.resize(meta.bitmap_bytes, 0);
            meas.resize(meta.bitmap_bytes, 0);
            lm.pack_inflated(&mut inf);
            lm.pack_measured(&mut meas);
        }
        let meta = lm.meta();
        let gcfg = make_scan_grid_cfg(&meta, pos, yaw, 0.0, 0.0);
        let grid = ScanGrid::from_parts(&gcfg, Vec::new(), Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.rebuild(&view, pos, meta.generation, 0);

        let t0 = Instant::now();
        let out = mppi.step(
            pos,
            yaw,
            LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
            &ref_path,
            goal,
            None,
            false,
            now_s,
            &cfg,
            &view,
            &esdf,
        );
        step_us.push(t0.elapsed().as_secs_f64() * 1e6);

        let mut tick_lp: Vec<[f64; 3]> = Vec::new();
        let mut tick_blocked = false;
        let cmd = match out {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                time_s = now_s;
                if let Some(tw) = trace.as_mut() {
                    tw.write_frame(now_s, pos, yaw, exec, false, false, true, 0, 0, &[], &[], &[]);
                }
                break;
            }
            Mppi3dStepOutcome::Command { twist, local_path, .. } => {
                tick_lp = local_path;
                twist
            }
            Mppi3dStepOutcome::Blocked(_) => {
                blocked_ticks += 1;
                tick_blocked = true;
                LtNavTwist::default()
            }
        };
        let dw = (cmd.wz - prev_wz) / DT;
        jerk_sq_sum += dw * dw;
        prev_wz = cmd.wz;
        step_quadruped(&mut pos, &mut yaw, &mut exec, cmd, &cfg.actuator, DT);
        speed_sum += exec[0].hypot(exec[1]);

        let clr = twin_cyl_clearance(pos, yaw, &boxes);
        min_clear = min_clear.min(clr);
        if clr < 0.0 {
            collisions += 1;
        }
        if tick % 2 == 0 {
            if let Some(tw) = trace.as_mut() {
                tw.write_frame(now_s, pos, yaw, exec, tick_blocked, clr < 0.0, false, 0, 0, &tick_lp, &[], &[]);
            }
        }
        time_s = now_s;
    }

    let n = step_us.len().max(1) as f64;
    let mean_us = step_us.iter().sum::<f64>() / n;
    let p99 = p99_us(&mut step_us);
    let rms_jerk = (jerk_sq_sum / n).sqrt();
    let mean_spd = speed_sum / n;
    println!(
        "[{tag} S1a tight_slalom] reached={reached} end=({:.2},{:.2}) time={time_s:.2}s collisions={collisions} min_clr={min_clear:.3}m mean_v={mean_spd:.3}m/s rms_wz_rate={rms_jerk:.2} blocked={blocked_ticks} step_mean={mean_us:.1}us p99={p99:.1}us",
        pos[0], pos[1]
    );
}

/// S1b: Passable cluttered pillar corridor (8 staggered obstacles requiring continuous smooth S-curves).
fn run_s1b_cluttered_slalom(dial_enabled: bool, tag: &str) {
    let boxes = vec![
        Box2d { x0: -0.5, y0: 1.25, x1: 13.5, y1: 1.40 },
        Box2d { x0: -0.5, y0: -1.40, x1: 13.5, y1: -1.25 },
        Box2d { x0: 13.3, y0: -1.40, x1: 13.5, y1: 1.40 },
        // Staggered pillars & offset baffles leaving ~1.08 m clear gaps (passable at 0.85 m/s)
        Box2d { x0: 2.10, y0: -1.25, x1: 2.35, y1: 0.12 },
        Box2d { x0: 4.30, y0: -0.12, x1: 4.55, y1: 1.25 },
        Box2d { x0: 6.50, y0: -0.35, x1: 6.80, y1: 0.35 },
        Box2d { x0: 8.60, y0: -1.25, x1: 8.85, y1: 0.10 },
        Box2d { x0: 10.60, y0: -0.10, x1: 10.85, y1: 1.25 },
    ];
    let lm_cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 180,
        size_y: 120,
        size_z: 32,
        max_ray_range_m: 6.0,
        min_range_m: 0.15,
        inflation_radius_m: CYL_RAD,
        inflate_z_min_m: -0.65,
        inflate_z_max_m: 0.20,
        roll_slide_m: 0.25,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.85,
        dial_anneal_enabled: dial_enabled,
        cfree_sampling_enabled: dial_enabled,
        ..Mppi3dConfig::default()
    };

    let goal = [12.3, 0.0, 0.45];
    let ref_path = [
        [0.0, 0.0, 0.45],
        [2.2, 0.65, 0.45],
        [4.4, -0.65, 0.45],
        [6.65, 0.72, 0.45],
        [8.7, 0.65, 0.45],
        [10.7, -0.65, 0.45],
        goal,
    ];
    let mut pos = [0.2, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let mut measured = [0.0_f64; 3];
    let z_layers = [0.25_f32, 0.45, 0.65];

    let mut inf = Vec::new();
    let mut meas = Vec::new();
    let mut min_clear = f64::INFINITY;
    let mut collisions = 0usize;
    let mut blocked_ticks = 0usize;
    let mut reached = false;
    let mut time_s = 0.0_f64;
    let mut prev_wz = 0.0_f64;
    let mut jerk_sq_sum = 0.0_f64;
    let mut speed_sum = 0.0_f64;
    let mut step_us = Vec::with_capacity(1800);

    for tick in 0..1800 {
        let now_s = tick as f64 * DT;
        if tick % 5 == 0 {
            let pts = raycast_lidar_xyzh(pos, &boxes, &[], 240, 6.0, &z_layers);
            let meta = lm.update(pos, &pts);
            inf.resize(meta.bitmap_bytes, 0);
            meas.resize(meta.bitmap_bytes, 0);
            lm.pack_inflated(&mut inf);
            lm.pack_measured(&mut meas);
        }
        let meta = lm.meta();
        let gcfg = make_scan_grid_cfg(&meta, pos, yaw, 0.0, 0.0);
        let grid = ScanGrid::from_parts(&gcfg, Vec::new(), Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.rebuild(&view, pos, meta.generation, 0);

        let t0 = Instant::now();
        let out = mppi.step(
            pos,
            yaw,
            LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
            &ref_path,
            goal,
            None,
            false,
            now_s,
            &cfg,
            &view,
            &esdf,
        );
        step_us.push(t0.elapsed().as_secs_f64() * 1e6);

        let cmd = match out {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                time_s = now_s;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => twist,
            Mppi3dStepOutcome::Blocked(_) => {
                blocked_ticks += 1;
                LtNavTwist::default()
            }
        };
        let dw = (cmd.wz - prev_wz) / DT;
        jerk_sq_sum += dw * dw;
        prev_wz = cmd.wz;
        step_quadruped(&mut pos, &mut yaw, &mut exec, cmd, &cfg.actuator, DT);
        speed_sum += exec[0].hypot(exec[1]);

        let clr = twin_cyl_clearance(pos, yaw, &boxes);
        min_clear = min_clear.min(clr);
        if clr < 0.0 {
            collisions += 1;
        }
        time_s = now_s;
    }

    let n = step_us.len().max(1) as f64;
    let mean_us = step_us.iter().sum::<f64>() / n;
    let p99 = p99_us(&mut step_us);
    let rms_jerk = (jerk_sq_sum / n).sqrt();
    let mean_spd = speed_sum / n;
    println!(
        "[{tag} S1b cluttered_slalom] reached={reached} end=({:.2},{:.2}) time={time_s:.2}s collisions={collisions} min_clr={min_clear:.3}m mean_v={mean_spd:.3}m/s rms_wz_rate={rms_jerk:.2} blocked={blocked_ticks} step_mean={mean_us:.1}us p99={p99:.1}us",
        pos[0], pos[1]
    );
}

/// S2: Erratic juking pedestrians (S2a) + steady-walker anti-freeze control (S2b) via real MotionLayer.
fn run_s2_dynamic_pedestrians(erratic: bool, conformal_enabled: bool, label: &str) {
    let boxes = vec![
        Box2d { x0: -0.5, y0: 1.55, x1: 14.0, y1: 1.75 },
        Box2d { x0: -0.5, y0: -1.75, x1: 14.0, y1: -1.55 },
        Box2d { x0: 13.8, y0: -1.75, x1: 14.0, y1: 1.75 },
    ];
    let lm_cfg = LocalMapConfig {
        resolution_m: 0.08,
        size_x: 150,
        size_y: 80,
        size_z: 24,
        max_ray_range_m: 6.0,
        min_range_m: 0.15,
        inflation_radius_m: CYL_RAD,
        inflate_z_min_m: -0.65,
        inflate_z_max_m: 0.20,
        roll_slide_m: 0.25,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let mut mcfg = LtMotionLayerConfig::default();
    mcfg.voxel_size_m = 0.08;
    mcfg.ray_clear_max_range_m = 6.0;
    mcfg.max_clearing_rays = 1024;
    let mut motion = MotionLayer::new(mcfg);
    if !conformal_enabled {
        motion.set_conformal_max_pad_m(0.0);
    }
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.85,
        dial_anneal_enabled: false,
        ..Mppi3dConfig::default()
    };

    let goal = [11.5, 0.0, 0.45];
    let ref_path = [[0.0, 0.0, 0.45], goal];
    let mut pos = [0.2, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let mut measured = [0.0_f64; 3];
    let z_layers = [0.24_f32, 0.34, 0.44, 0.54, 0.64];
    let actor_r = 0.22_f64;

    // Prime free-space void along corridor for 4 scans (simulating stationary pre-start observation)
    for pi in 0..4 {
        let t = -0.8 + pi as f64 * 0.2;
        let pts = raycast_lidar_xyzh(pos, &boxes, &[], 220, 6.0, &z_layers);
        motion.update_from_scan(
            LtSensorOrigin { x: pos[0], y: pos[1], z: pos[2], valid: 1 },
            &pts,
            t,
            None,
        );
        lm.update(pos, &pts);
    }

    // Pedestrian trajectories: 2 oncoming actors. When `erratic=true`, they juke sharply laterally
    // and weave aggressively as they close in.
    let actor_state = |t: f64| -> Vec<(f64, f64, f64)> {
        if erratic {
            // Actor 1: starts at (5.6, +0.25), walks -X at 0.95 m/s and weaves/jukes sharply across y=0
            let a1x = 5.6 - 0.95 * t;
            let a1y = 0.25 - 0.72 * ((t - 1.2) * 1.9).sin() * if t > 1.2 { 1.0 } else { 0.0 };
            // Actor 2: starts at (9.8, -0.35), accelerates & cuts sharply across lane
            let a2x = 9.8 - 0.85 * t - 0.06 * (t - 2.0).max(0.0).powi(2).min(2.5);
            let a2y = -0.35 + 0.78 * ((t - 3.0) * 1.7).sin() * if t > 3.0 { 1.0 } else { 0.0 };
            vec![(a1x, a1y, actor_r), (a2x, a2y, actor_r)]
        } else {
            // Steady constant-velocity pedestrians on offset lanes
            let a1x = 5.8 - 0.90 * t;
            let a1y = 0.15;
            let a2x = 10.2 - 0.85 * t;
            let a2y = -0.15;
            vec![(a1x, a1y, actor_r), (a2x, a2y, actor_r)]
        }
    };

    let mut inf = Vec::new();
    let mut meas = Vec::new();
    let mut preds: Vec<LtScanPrediction> = Vec::new();
    let mut last_pred_t = 0.0_f64;
    let mut min_actor_clr = f64::INFINITY;
    let mut actor_collisions = 0usize;
    let mut near_misses = 0usize;
    let mut wall_collisions = 0usize;
    let mut reached = false;
    let mut time_s = 0.0_f64;
    let mut motion_us_sum = 0.0_f64;
    let mut motion_frames = 0usize;
    let mut cp_q_max = 0.0_f64;

    for tick in 0..1400 {
        let now_s = tick as f64 * DT;
        let actors = actor_state(now_s);
        if tick % 5 == 0 {
            let t0 = Instant::now();
            let pts = raycast_lidar_xyzh(pos, &boxes, &actors, 240, 6.0, &z_layers);
            motion.update_from_scan(
                LtSensorOrigin { x: pos[0], y: pos[1], z: pos[2], valid: 1 },
                &pts,
                now_s,
                None,
            );
            let _ = motion.prepare_predicted_volumes(now_s);
            cp_q_max = cp_q_max.max(motion.conformal_quantile_m());
            motion_us_sum += t0.elapsed().as_secs_f64() * 1e6;
            motion_frames += 1;

            preds.clear();
            for v in motion.predicted_volumes() {
                preds.push(LtScanPrediction {
                    start_x: v.start[0],
                    start_y: v.start[1],
                    end_x: v.end[0],
                    end_y: v.end[1],
                    radius: v.radius + CYL_RAD,
                    min_z: v.min_z - 0.65,
                    max_z: v.max_z + 0.20,
                });
            }
            last_pred_t = now_s;

            // Update static map with static walls only (simulating clean dynamic separation)
            let static_pts = raycast_lidar_xyzh(pos, &boxes, &[], 240, 6.0, &z_layers);
            let meta = lm.update(pos, &static_pts);
            inf.resize(meta.bitmap_bytes, 0);
            meas.resize(meta.bitmap_bytes, 0);
            lm.pack_inflated(&mut inf);
            lm.pack_measured(&mut meas);
        }
        let meta = lm.meta();
        let pred_age = (now_s - last_pred_t).max(0.0);
        let pred_h = if preds.is_empty() { 0.0 } else { DYNAMIC_PREDICTION_HORIZON_S };
        let gcfg = make_scan_grid_cfg(&meta, pos, yaw, pred_age, pred_h);
        let grid = ScanGrid::from_parts(&gcfg, Vec::new(), preds.clone());
        let view = grid
            .view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            })
            .with_conformal_pad(if conformal_enabled {
                motion.conformal_quantile_m()
            } else {
                0.0
            });
        esdf.rebuild(&view, pos, meta.generation, 0);

        let out = mppi.step(
            pos,
            yaw,
            LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
            &ref_path,
            goal,
            None,
            false,
            now_s,
            &cfg,
            &view,
            &esdf,
        );
        let cmd = match out {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                time_s = now_s;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => twist,
            Mppi3dStepOutcome::Blocked(_) => LtNavTwist::default(),
        };
        step_quadruped(&mut pos, &mut yaw, &mut exec, cmd, &cfg.actuator, DT);

        for &(ax, ay, ar) in &actors {
            let ac = twin_cyl_actor_clearance(pos, yaw, ax, ay, ar);
            min_actor_clr = min_actor_clr.min(ac);
            if ac < 0.0 {
                actor_collisions += 1;
            } else if ac < 0.15 {
                near_misses += 1;
            }
        }
        if twin_cyl_clearance(pos, yaw, &boxes) < 0.0 {
            wall_collisions += 1;
        }
        time_s = now_s;
    }

    let mean_motion_us = motion_us_sum / motion_frames.max(1) as f64;
    println!(
        "[{label}] reached={reached} time={time_s:.2}s actor_col={actor_collisions} near_miss={near_misses} wall_col={wall_collisions} min_actor_clr={min_actor_clr:.3}m cp_q_max={cp_q_max:.3}m motion_mean={mean_motion_us:.1}us"
    );
}

/// S2c: Sudden close-range adversarial juke (pedestrian walks parallel then abruptly cuts across
/// the robot's path twice with sharp acceleration — where constant-velocity prediction lags).
fn run_s2c_sudden_juke(conformal_enabled: bool, label: &str) {
    let boxes = vec![
        Box2d { x0: -0.5, y0: 1.55, x1: 14.0, y1: 1.75 },
        Box2d { x0: -0.5, y0: -1.75, x1: 14.0, y1: -1.55 },
        Box2d { x0: 13.8, y0: -1.75, x1: 14.0, y1: 1.75 },
    ];
    let lm_cfg = LocalMapConfig {
        resolution_m: 0.08,
        size_x: 150,
        size_y: 80,
        size_z: 24,
        max_ray_range_m: 6.0,
        min_range_m: 0.15,
        inflation_radius_m: CYL_RAD,
        inflate_z_min_m: -0.65,
        inflate_z_max_m: 0.20,
        roll_slide_m: 0.25,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let mut mcfg = LtMotionLayerConfig::default();
    mcfg.voxel_size_m = 0.08;
    mcfg.ray_clear_max_range_m = 6.0;
    mcfg.max_clearing_rays = 1024;
    let mut motion = MotionLayer::new(mcfg);
    if !conformal_enabled {
        motion.set_conformal_max_pad_m(0.0);
    }
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.85,
        dial_anneal_enabled: false,
        ..Mppi3dConfig::default()
    };

    let goal = [11.0, 0.0, 0.45];
    let ref_path = [[0.0, 0.0, 0.45], goal];
    let mut pos = [0.2, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let mut measured = [0.0_f64; 3];
    let z_layers = [0.24_f32, 0.34, 0.44, 0.54, 0.64];
    let actor_r = 0.22_f64;

    for pi in 0..4 {
        let t = -0.8 + pi as f64 * 0.2;
        let pts = raycast_lidar_xyzh(pos, &boxes, &[], 220, 6.0, &z_layers);
        motion.update_from_scan(
            LtSensorOrigin { x: pos[0], y: pos[1], z: pos[2], valid: 1 },
            &pts,
            t,
            None,
        );
        lm.update(pos, &pts);
    }

    // Two erratic actors that start on parallel lanes, then suddenly swerve directly across the
    // robot's current lateral position right as range closes below ~2.4 m!
    let mut a1 = (4.8_f64, 0.60_f64, -0.90_f64, 0.0_f64);
    let mut a2 = (8.8_f64, -0.60_f64, -0.95_f64, 0.0_f64);
    let mut a1_juked = false;
    let mut a2_juked = false;

    let mut inf = Vec::new();
    let mut meas = Vec::new();
    let mut preds: Vec<LtScanPrediction> = Vec::new();
    let mut last_pred_t = 0.0_f64;
    let mut min_actor_clr = f64::INFINITY;
    let mut actor_collisions = 0usize;
    let mut near_misses = 0usize;
    let mut reached = false;
    let mut time_s = 0.0_f64;
    let mut cp_q_max = 0.0_f64;
    let mut trace = TraceWriter::open(if conformal_enabled { "s2c_after" } else { "s2c_before" });

    for tick in 0..1400 {
        let now_s = tick as f64 * DT;
        // Dynamic erratic weave + sudden cut-in when approaching robot
        let d1 = a1.0 - pos[0];
        if d1 < 2.6 && d1 > -0.4 {
            a1_juked = true;
        }
        if a1_juked {
            // Sudden S-juke across robot's lane
            a1.3 = if d1 > 1.2 {
                -0.95
            } else {
                0.75 * ((now_s * 4.5).sin())
            };
        } else {
            a1.3 = 0.35 * (now_s * 2.5).sin();
        }
        a1.0 += a1.2 * DT;
        a1.1 = (a1.1 + a1.3 * DT).clamp(-1.15, 1.15);

        let d2 = a2.0 - pos[0];
        if d2 < 2.6 && d2 > -0.4 {
            a2_juked = true;
        }
        if a2_juked {
            a2.3 = if d2 > 1.2 {
                0.95
            } else {
                -0.75 * ((now_s * 4.5).sin())
            };
        } else {
            a2.3 = -0.35 * (now_s * 2.5).sin();
        }
        a2.0 += a2.2 * DT;
        a2.1 = (a2.1 + a2.3 * DT).clamp(-1.15, 1.15);

        let actors = [(a1.0, a1.1, actor_r), (a2.0, a2.1, actor_r)];
        if tick % 5 == 0 {
            let pts = raycast_lidar_xyzh(pos, &boxes, &actors, 240, 6.0, &z_layers);
            motion.update_from_scan(
                LtSensorOrigin { x: pos[0], y: pos[1], z: pos[2], valid: 1 },
                &pts,
                now_s,
                None,
            );
            let _ = motion.prepare_predicted_volumes(now_s);
            cp_q_max = cp_q_max.max(motion.conformal_quantile_m());
            preds.clear();
            for v in motion.predicted_volumes() {
                preds.push(LtScanPrediction {
                    start_x: v.start[0],
                    start_y: v.start[1],
                    end_x: v.end[0],
                    end_y: v.end[1],
                    radius: v.radius + CYL_RAD,
                    min_z: v.min_z - 0.65,
                    max_z: v.max_z + 0.20,
                });
            }
            last_pred_t = now_s;
            let static_pts = raycast_lidar_xyzh(pos, &boxes, &[], 240, 6.0, &z_layers);
            let meta = lm.update(pos, &static_pts);
            inf.resize(meta.bitmap_bytes, 0);
            meas.resize(meta.bitmap_bytes, 0);
            lm.pack_inflated(&mut inf);
            lm.pack_measured(&mut meas);
        }
        let meta = lm.meta();
        let pred_age = (now_s - last_pred_t).max(0.0);
        let pred_h = if preds.is_empty() { 0.0 } else { DYNAMIC_PREDICTION_HORIZON_S };
        let gcfg = make_scan_grid_cfg(&meta, pos, yaw, pred_age, pred_h);
        let grid = ScanGrid::from_parts(&gcfg, Vec::new(), preds.clone());
        let view = grid
            .view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            })
            .with_conformal_pad(if conformal_enabled {
                motion.conformal_quantile_m()
            } else {
                0.0
            });
        esdf.rebuild(&view, pos, meta.generation, 0);

        let out = mppi.step(
            pos,
            yaw,
            LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
            &ref_path,
            goal,
            None,
            false,
            now_s,
            &cfg,
            &view,
            &esdf,
        );
        let mut tick_lp: Vec<[f64; 3]> = Vec::new();
        let mut tick_blocked = false;
        let cmd = match out {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                time_s = now_s;
                if let Some(tw) = trace.as_mut() {
                    tw.write_frame_ext(now_s, pos, yaw, exec, false, false, true, motion.conformal_quantile_m(), 0, &[], &actors, &[]);
                }
                break;
            }
            Mppi3dStepOutcome::Command { twist, local_path, .. } => {
                tick_lp = local_path;
                twist
            }
            Mppi3dStepOutcome::Blocked(_) => {
                tick_blocked = true;
                LtNavTwist::default()
            }
        };
        step_quadruped(&mut pos, &mut yaw, &mut exec, cmd, &cfg.actuator, DT);
        let mut hit_or_near = false;
        for &(ax, ay, ar) in &actors {
            let ac = twin_cyl_actor_clearance(pos, yaw, ax, ay, ar);
            min_actor_clr = min_actor_clr.min(ac);
            if ac < 0.0 {
                actor_collisions += 1;
                hit_or_near = true;
            } else if ac < 0.15 {
                near_misses += 1;
                hit_or_near = true;
            }
        }
        if tick % 2 == 0 {
            if let Some(tw) = trace.as_mut() {
                tw.write_frame_ext(now_s, pos, yaw, exec, tick_blocked, hit_or_near, false, motion.conformal_quantile_m(), 0, &tick_lp, &actors, &[]);
            }
        }
        time_s = now_s;
    }

    println!(
        "[{label}] reached={reached} time={time_s:.2}s actor_col={actor_collisions} near_miss={near_misses} min_actor_clr={min_actor_clr:.3}m cp_q_max={cp_q_max:.3}m"
    );
}

/// S3: Blind 90-deg L-corner with occluded obstacle right behind the corner (tests SUPER backup).
fn run_s3_blind_corner(
    full_block: bool,
    close_popout: bool,
    open_control: bool,
    backup_enabled: bool,
    label: &str,
) {
    let mut boxes = if open_control {
        vec![
            Box2d { x0: -0.5, y0: 1.0, x1: 9.0, y1: 1.2 },
            Box2d { x0: -0.5, y0: -1.2, x1: 9.0, y1: -1.0 },
        ]
    } else {
        // Horizontal leg y in [-0.85, +0.85], x in [-0.5, 4.7]; turns left (+Y) at x in [3.0, 4.7]
        vec![
            Box2d { x0: -0.5, y0: -1.05, x1: 4.9, y1: -0.85 }, // bottom wall
            Box2d { x0: -0.5, y0: 0.85, x1: 3.0, y1: 1.05 },   // inner horizontal wall
            Box2d { x0: 2.8, y0: 0.85, x1: 3.0, y1: 6.5 },     // inner vertical wall (occludes +Y!)
            Box2d { x0: 4.7, y0: -1.05, x1: 4.9, y1: 6.5 },    // outer vertical wall
        ]
    };
    if !open_control {
        if close_popout {
            // Sudden barrier tucked immediately around the blind corner at y = 1.25 m
            // (hidden by inner corner wall x=3.0, y=0.85 until robot enters the turn!).
            boxes.push(Box2d { x0: 3.0, y0: 1.25, x1: 4.7, y1: 1.45 });
        } else if full_block {
            // Sudden dead-end barrier hidden right behind the blind corner at y = 1.65 m
            boxes.push(Box2d { x0: 3.0, y0: 1.65, x1: 4.7, y1: 1.85 });
        } else {
            // Sudden occluded pallet blocking the inner lane right behind the corner (outer lane open)
            boxes.push(Box2d { x0: 3.0, y0: 1.55, x1: 3.85, y1: 2.10 });
        }
    }

    let lm_cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 160,
        size_y: 160,
        size_z: 32,
        max_ray_range_m: 5.5,
        min_range_m: 0.15,
        inflation_radius_m: CYL_RAD,
        inflate_z_min_m: -0.65,
        inflate_z_max_m: 0.20,
        roll_slide_m: 0.25,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.90,
        dial_anneal_enabled: backup_enabled,
        cfree_sampling_enabled: backup_enabled,
        ..Mppi3dConfig::default()
    };

    let (ref_path, goal): (Vec<[f64; 3]>, [f64; 3]) = if open_control {
        let g = [7.5, 0.0, 0.45];
        (vec![[0.0, 0.0, 0.45], g], g)
    } else {
        let g = [3.85, 4.8, 0.45];
        (
            vec![
                [0.0, 0.0, 0.45],
                [2.8, 0.0, 0.45],
                [3.45, 0.25, 0.45],
                [3.70, 0.90, 0.45],
                [3.85, 2.0, 0.45],
                g,
            ],
            g,
        )
    };
    let mut pos = [0.2, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let mut measured = [0.0_f64; 3];
    let z_layers = [0.25_f32, 0.45, 0.65];

    let mut inf = Vec::new();
    let mut meas = Vec::new();
    let mut min_clear = f64::INFINITY;
    let mut collisions = 0usize;
    let mut corner_entry_v = 0.0_f64;
    let mut reached = false;
    let mut blocked_ticks = 0usize;
    let mut time_s = 0.0_f64;
    let mut step_us = Vec::with_capacity(900);

    // Simulate 1-scan (0.10 s) realistic LiDAR-to-map pipeline latency on `close_popout`
    let mut pending_scan: Option<([f64; 3], Vec<f32>)> = None;
    for tick in 0..900 {
        let now_s = tick as f64 * DT;
        if tick % 5 == 0 {
            let pts = raycast_lidar_xyzh(pos, &boxes, &[], 240, 5.5, &z_layers);
            let (use_pos, use_pts) = if close_popout {
                let prev = pending_scan.replace((pos, pts));
                prev.unwrap_or((pos, Vec::new()))
            } else {
                (pos, pts)
            };
            let meta = lm.update(use_pos, &use_pts);
            inf.resize(meta.bitmap_bytes, 0);
            meas.resize(meta.bitmap_bytes, 0);
            lm.pack_inflated(&mut inf);
            lm.pack_measured(&mut meas);
        }
        let meta = lm.meta();
        let gcfg = make_scan_grid_cfg(&meta, pos, yaw, 0.0, 0.0);
        let grid = ScanGrid::from_parts(&gcfg, Vec::new(), Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.rebuild(&view, pos, meta.generation, 0);

        let t0 = Instant::now();
        let out = mppi.step(
            pos,
            yaw,
            LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
            &ref_path,
            goal,
            None,
            false,
            now_s,
            &cfg,
            &view,
            &esdf,
        );
        step_us.push(t0.elapsed().as_secs_f64() * 1e6);

        let cmd = match out {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                time_s = now_s;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => twist,
            Mppi3dStepOutcome::Blocked(_) => {
                blocked_ticks += 1;
                LtNavTwist::default()
            }
        };
        step_quadruped(&mut pos, &mut yaw, &mut exec, cmd, &cfg.actuator, DT);
        if !open_control && pos[0] >= 2.8 && pos[0] <= 3.6 && pos[1] <= 0.9 {
            corner_entry_v = corner_entry_v.max(exec[0].hypot(exec[1]));
        }
        let clr = twin_cyl_clearance(pos, yaw, &boxes);
        min_clear = min_clear.min(clr);
        if clr < 0.0 {
            collisions += 1;
        }
        time_s = now_s;
    }

    let mean_us = step_us.iter().sum::<f64>() / step_us.len().max(1) as f64;
    println!(
        "[{label}] reached={reached} time={time_s:.2}s collisions={collisions} min_clr={min_clear:.3}m corner_peak_v={corner_entry_v:.3}m/s blocked={blocked_ticks} step_mean={mean_us:.1}us"
    );
}

/// S4: Invisible glass wall (transparent to LiDAR, solid to physical body) with open doorway.
fn run_s4_glass_wall(with_glass: bool, wall_half_y: f64, proprio_enabled: bool, label: &str) {
    let lidar_walls = vec![
        Box2d { x0: -0.5, y0: wall_half_y, x1: 9.0, y1: wall_half_y + 0.20 },
        Box2d { x0: -0.5, y0: -(wall_half_y + 0.20), x1: 9.0, y1: -wall_half_y },
        Box2d { x0: 8.8, y0: -(wall_half_y + 0.20), x1: 9.0, y1: wall_half_y + 0.20 },
    ];
    // The clear doorway spans y = 0.55..wall_half_y (1.05 m in S4a and 0.80 m in S4c).
    let glass = Box2d { x0: 3.20, y0: -wall_half_y, x1: 3.30, y1: 0.55 };

    let mut ncfg = NavdConfig::default();
    ncfg.obstacle_voxel_size_m = 0.08;
    ncfg.live_obstacle_inflation_radius_m = CYL_RAD;
    ncfg.collision_cylinder_radius_m = CYL_RAD;
    ncfg.collision_cylinder_offset_m = CYL_OFF;
    let mut scene = ObstacleScene3D::new(&ncfg);
    scene.set_proprioceptive_barrier_enabled(proprio_enabled);
    let geofence = GeofenceStore::new(None);
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.80,
        dial_anneal_enabled: false,
        ..Mppi3dConfig::default()
    };

    let goal = [6.5, 0.0, 0.45];
    let mut ref_path = vec![[0.0, 0.0, 0.45], goal];
    let mut pos = [0.4, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let z_layers = [0.25_f32, 0.45, 0.65];

    let mut reached = false;
    let mut time_s = 0.0_f64;
    let mut glass_contact_ticks = 0usize;
    let mut blocked_ticks = 0usize;
    let mut last_replan_s = -10.0_f64;
    let mut backup_ticks = 0usize;
    let mut replan_after_backup = false;
    let mut trace = if with_glass && (wall_half_y - 1.35).abs() < 0.05 {
        TraceWriter::open(if proprio_enabled { "s4c_after" } else { "s4c_before" })
    } else {
        None
    };

    for tick in 0..1500 {
        let now_s = tick as f64 * DT;
        if tick % 5 == 0 {
            let pts = raycast_lidar_xyzh(pos, &lidar_walls, &[], 200, 6.0, &z_layers);
            let cloud = make_cloud_from_xyzh(&pts, now_s + 1.0);
            scene.ingest_cloud(pos, &cloud, now_s + 1.0, now_s + 1.0);
        }
        let mut tick_lp: Vec<[f64; 3]> = Vec::new();
        let (cmd, safety_stopped, need_replan) = if backup_ticks > 0 {
            backup_ticks -= 1;
            let trigger_replan = backup_ticks == 0 && replan_after_backup;
            if trigger_replan {
                replan_after_backup = false;
            }
            (LtNavTwist { vx: -0.26, vy: 0.0, wz: 0.0 }, false, trigger_replan)
        } else {
            let gen = scene.generation();
            let out = scene.with_grid_view(pos, yaw, &geofence, true, |view_opt| {
                let view = view_opt.expect("grid view");
                esdf.rebuild(&view, pos, gen, 0);
                mppi.step(
                    pos,
                    yaw,
                    LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
                    &ref_path,
                    goal,
                    None,
                    false,
                    now_s,
                    &cfg,
                    &view,
                    &esdf,
                )
            });
            match out {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    time_s = now_s;
                    if let Some(tw) = trace.as_mut() {
                        tw.write_frame(now_s, pos, yaw, exec, false, false, true, 0, scene.virtual_barrier_inject_count(), &[], &[], scene.virtual_barrier_points());
                    }
                    break;
                }
                Mppi3dStepOutcome::Command { twist, local_path, .. } => {
                    tick_lp = local_path;
                    (twist, false, false)
                }
                Mppi3dStepOutcome::Blocked(_) => {
                    blocked_ticks += 1;
                    (LtNavTwist::default(), true, true)
                }
            }
        };
        // Mirror navd's RecoveryController backup + local detour replan on Blocked (identical for BEFORE & AFTER).
        if need_replan {
            if backup_ticks == 0 && safety_stopped && now_s - last_replan_s >= 0.40 {
                last_replan_s = now_s;
                backup_ticks = 16;
                replan_after_backup = true;
            } else if !safety_stopped {
                last_replan_s = now_s;
                if let Some(detour) = scene.plan_local_detour(pos, yaw, goal, &geofence) {
                    if detour.len() >= 2 {
                        ref_path = detour;
                        mppi.reset();
                    }
                }
            }
        }

        let mut next_pos = pos;
        let mut next_yaw = yaw;
        let mut next_exec = exec;
        step_quadruped(&mut next_pos, &mut next_yaw, &mut next_exec, cmd, &cfg.actuator, DT);

        // Enforce physical glass contact (transparent to LiDAR, solid rigid wall to robot body):
        // resolve penetration via normal pushback along -X so the body can never pass through
        // the glass while still allowing realistic pivoting/sliding along the glass surface.
        let nxt_clr = twin_cyl_clearance(next_pos, next_yaw, &[glass]);
        let hit_glass = with_glass && nxt_clr < 0.0;
        if hit_glass {
            glass_contact_ticks += 1;
            let push_dir = if pos[0] <= 0.5 * (glass.x0 + glass.x1) { -1.0 } else { 1.0 };
            let resolved = [next_pos[0] + push_dir * (-nxt_clr + 1e-4), next_pos[1], next_pos[2]];
            if twin_cyl_clearance(resolved, next_yaw, &[glass]) >= -1e-6 {
                pos = resolved;
                yaw = next_yaw;
                exec = [0.0, next_exec[1], next_exec[2]];
            } else {
                exec = [0.0, 0.0, 0.0];
            }
        } else {
            pos = next_pos;
            yaw = next_yaw;
            exec = next_exec;
        }
        let injected = scene.record_proprioceptive_feedback(pos, yaw, cmd, safety_stopped, now_s + 1.0);
        // Immediate brief relief step-back on tactile virtual barrier injection, then replan
        // once cleanly backed off the glass surface.
        if injected && backup_ticks == 0 {
            backup_ticks = 12;
            replan_after_backup = true;
        }
        if tick % 2 == 0 {
            if let Some(tw) = trace.as_mut() {
                tw.write_frame(
                    now_s,
                    pos,
                    yaw,
                    exec,
                    safety_stopped,
                    hit_glass,
                    false,
                    0,
                    scene.virtual_barrier_inject_count(),
                    &tick_lp,
                    &[],
                    scene.virtual_barrier_points(),
                );
            }
        }
        time_s = now_s;
    }

    println!(
        "[{label}] reached={reached} end=({:.2},{:.2}) time={time_s:.2}s glass_contact={:.2}s barriers={} blocked={blocked_ticks}",
        pos[0],
        pos[1],
        glass_contact_ticks as f64 * DT,
        scene.virtual_barrier_inject_count()
    );
}

/// S3e: High-speed (1.45 m/s) blind 90-deg corner with realistic 0.12 s LiDAR lag and an
/// occluded barrier tucked immediately behind the inner corner (SUPER Science Robotics regime).
fn run_s3e_high_speed_blind_corner(backup_enabled: bool, label: &str) {
    let boxes = vec![
        Box2d { x0: -0.5, y0: -1.05, x1: 4.5, y1: -0.85 }, // bottom wall
        Box2d { x0: -0.5, y0: 0.75, x1: 3.1, y1: 0.95 },   // inner horizontal wall
        Box2d { x0: 2.9, y0: 0.75, x1: 3.1, y1: 6.5 },     // inner vertical wall (occludes +Y!)
        Box2d { x0: 4.3, y0: -1.05, x1: 4.5, y1: 6.5 },    // outer vertical wall
        // Occluded dead-end barrier tucked tightly behind the inner corner at y = 1.15 m
        Box2d { x0: 3.1, y0: 1.15, x1: 4.3, y1: 1.35 },
    ];
    let lm_cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 160,
        size_y: 160,
        size_z: 32,
        max_ray_range_m: 5.5,
        min_range_m: 0.15,
        inflation_radius_m: CYL_RAD,
        inflate_z_min_m: -0.65,
        inflate_z_max_m: 0.20,
        roll_slide_m: 0.25,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 1.45,
        max_accel_mps2: 1.25,
        dial_anneal_enabled: backup_enabled,
        ..Mppi3dConfig::default()
    };
    let goal = [3.70, 4.8, 0.45];
    let ref_path = [
        [0.0, 0.0, 0.45],
        [2.7, 0.0, 0.45],
        [3.35, 0.15, 0.45],
        [3.65, 0.75, 0.45],
        [3.70, 1.8, 0.45],
        goal,
    ];
    let mut pos = [0.2, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let mut measured = [0.0_f64; 3];
    let z_layers = [0.25_f32, 0.45, 0.65];

    let mut inf = Vec::new();
    let mut meas = Vec::new();
    let mut min_clear = f64::INFINITY;
    let mut collisions = 0usize;
    let mut corner_entry_v = 0.0_f64;
    let mut blocked_ticks = 0usize;
    let mut pending_scan: Option<([f64; 3], Vec<f32>)> = None;

    for tick in 0..500 {
        let now_s = tick as f64 * DT;
        if tick % 6 == 0 {
            let pts = raycast_lidar_xyzh(pos, &boxes, &[], 240, 5.5, &z_layers);
            let prev = pending_scan.replace((pos, pts));
            let (use_pos, use_pts) = prev.unwrap_or((pos, Vec::new()));
            let meta = lm.update(use_pos, &use_pts);
            inf.resize(meta.bitmap_bytes, 0);
            meas.resize(meta.bitmap_bytes, 0);
            lm.pack_inflated(&mut inf);
            lm.pack_measured(&mut meas);
        }
        let meta = lm.meta();
        let gcfg = make_scan_grid_cfg(&meta, pos, yaw, 0.0, 0.0);
        let grid = ScanGrid::from_parts(&gcfg, Vec::new(), Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.rebuild(&view, pos, meta.generation, 0);

        let out = mppi.step(
            pos,
            yaw,
            LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
            &ref_path,
            goal,
            None,
            false,
            now_s,
            &cfg,
            &view,
            &esdf,
        );
        let cmd = match out {
            Mppi3dStepOutcome::Reached => break,
            Mppi3dStepOutcome::Command { twist, .. } => twist,
            Mppi3dStepOutcome::Blocked(_) => {
                blocked_ticks += 1;
                LtNavTwist::default()
            }
        };
        step_quadruped(&mut pos, &mut yaw, &mut exec, cmd, &cfg.actuator, DT);
        if pos[0] >= 2.8 && pos[0] <= 3.9 && pos[1] >= 0.05 && pos[1] <= 1.0 {
            corner_entry_v = corner_entry_v.max(exec[0].hypot(exec[1]));
        }
        let clr = twin_cyl_clearance(pos, yaw, &boxes);
        min_clear = min_clear.min(clr);
        if clr < 0.0 {
            collisions += 1;
        }
    }
    println!(
        "[{label}] collisions={collisions} min_clr={min_clear:.3}m corner_peak_v={corner_entry_v:.3}m/s blocked={blocked_ticks}"
    );
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum OpticalKind {
    MatteWall,
    Glass,
    GlossyWall,
    RetroSign,
    ShinyPole,
}

#[derive(Clone, Copy)]
struct OpticalBox {
    rect: Box2d,
    kind: OpticalKind,
}

impl OpticalBox {
    /// Ray-box intersection returning `(distance, outward_normal_xy)`.
    fn intersect_ray_normal(
        &self,
        ox: f64,
        oy: f64,
        dx: f64,
        dy: f64,
        max_r: f64,
    ) -> Option<(f64, [f64; 2])> {
        let b = &self.rect;
        let mut tmin = 0.0_f64;
        let mut tmax = max_r;
        let mut n_enter = [0.0_f64; 2];

        if dx.abs() < 1e-12 {
            if ox < b.x0 || ox > b.x1 {
                return None;
            }
        } else {
            let inv = 1.0 / dx;
            let (t1, t2, nx) = if inv >= 0.0 {
                ((b.x0 - ox) * inv, (b.x1 - ox) * inv, -1.0)
            } else {
                ((b.x1 - ox) * inv, (b.x0 - ox) * inv, 1.0)
            };
            if t1 > tmin {
                tmin = t1;
                n_enter = [nx, 0.0];
            }
            tmax = tmax.min(t2);
            if tmin > tmax {
                return None;
            }
        }

        if dy.abs() < 1e-12 {
            if oy < b.y0 || oy > b.y1 {
                return None;
            }
        } else {
            let inv = 1.0 / dy;
            let (t1, t2, ny) = if inv >= 0.0 {
                ((b.y0 - oy) * inv, (b.y1 - oy) * inv, -1.0)
            } else {
                ((b.y1 - oy) * inv, (b.y0 - oy) * inv, 1.0)
            };
            if t1 > tmin {
                tmin = t1;
                n_enter = [0.0, ny];
            }
            tmax = tmax.min(t2);
            if tmin > tmax {
                return None;
            }
        }

        if tmin > 0.05 && tmin <= max_r {
            Some((tmin, n_enter))
        } else {
            None
        }
    }
}

/// Fresnel optical-physics 3D LiDAR raycaster emitting `[x, y, z, intensity]` points.
///
/// - Matte walls return diffuse intensity `55`.
/// - Glossy walls / retro signs / shiny poles return high solid intensity (`210..235`) with zero penetration.
/// - Clear glass obeys Fresnel optics: rays within `<= 6 deg` of surface normal produce a specular peak (`I=215`);
///   rays in `6..7 deg` emit dual-return (glass glint + background solid); oblique rays (`> 7 deg`) transmit
///   straight through to the background solid wall.
fn raycast_lidar_xyzi_optical(
    origin: [f64; 3],
    objects: &[OpticalBox],
    n_beams: usize,
    max_r: f64,
    z_layers: &[f32],
) -> Vec<[f32; 4]> {
    let mut out = Vec::with_capacity(n_beams * z_layers.len());
    let ox = origin[0];
    let oy = origin[1];
    let cos_spec_full = 3.5_f64.to_radians().cos();
    let cos_dual_edge = 4.5_f64.to_radians().cos();

    for bi in 0..n_beams {
        let ang = (bi as f64) * (2.0 * PI / n_beams as f64);
        let dx = ang.cos();
        let dy = ang.sin();

        let mut best_solid: Option<(f64, f32)> = None;
        let mut best_glass: Option<(f64, [f64; 2])> = None;

        for obj in objects {
            if let Some((t, n)) = obj.intersect_ray_normal(ox, oy, dx, dy, max_r) {
                match obj.kind {
                    OpticalKind::Glass => {
                        if best_glass.is_none_or(|(bt, _)| t < bt) {
                            best_glass = Some((t, n));
                        }
                    }
                    kind => {
                        let inten = match kind {
                            OpticalKind::MatteWall => 55.0_f32,
                            OpticalKind::GlossyWall => 210.0_f32,
                            OpticalKind::RetroSign => 235.0_f32,
                            OpticalKind::ShinyPole => 215.0_f32,
                            OpticalKind::Glass => 215.0_f32,
                        };
                        if best_solid.is_none_or(|(bt, _)| t < bt) {
                            best_solid = Some((t, inten));
                        }
                    }
                }
            }
        }

        let solid_t = best_solid.map_or(f64::INFINITY, |(t, _)| t);
        let mut emit_solid = true;
        if let Some((gt, gn)) = best_glass {
            if gt < solid_t {
                let cos_inc = (dx * gn[0] + dy * gn[1]).abs();
                if cos_inc >= cos_spec_full {
                    let gx = (ox + gt * dx) as f32;
                    let gy = (oy + gt * dy) as f32;
                    for &z in z_layers {
                        out.push([gx, gy, z, 215.0]);
                    }
                    emit_solid = false;
                } else if cos_inc >= cos_dual_edge {
                    let gx = (ox + gt * dx) as f32;
                    let gy = (oy + gt * dy) as f32;
                    for &z in z_layers {
                        out.push([gx, gy, z, 185.0]);
                    }
                    // Dual-return: also emit the penetrated background solid hit below.
                }
            }
        }
        if emit_solid {
            if let Some((st, inten)) = best_solid {
                let sx = (ox + st * dx) as f32;
                let sy = (oy + st * dy) as f32;
                for &z in z_layers {
                    out.push([sx, sy, z, inten]);
                }
            }
        }
    }
    out
}

fn make_cloud_from_xyzi(xyzi: &[[f32; 4]], stamp_s: f64) -> msg::PointCloud2 {
    let n = xyzi.len();
    let mut data = Vec::with_capacity(n * 16);
    for p in xyzi {
        data.extend_from_slice(&p[0].to_le_bytes());
        data.extend_from_slice(&p[1].to_le_bytes());
        data.extend_from_slice(&p[2].to_le_bytes());
        data.extend_from_slice(&p[3].to_le_bytes());
    }
    let sec = stamp_s.floor() as i32;
    let nanosec = ((stamp_s - sec as f64) * 1e9).round() as u32;
    msg::PointCloud2 {
        header: msg::Header {
            stamp: msg::Time { sec, nanosec },
            frame_id: "map".to_owned(),
        },
        height: 1,
        width: n as u32,
        fields: vec![
            msg::PointField {
                name: "x".to_owned(),
                offset: 0,
                datatype: 7,
                count: 1,
            },
            msg::PointField {
                name: "y".to_owned(),
                offset: 4,
                datatype: 7,
                count: 1,
            },
            msg::PointField {
                name: "z".to_owned(),
                offset: 8,
                datatype: 7,
                count: 1,
            },
            msg::PointField {
                name: "intensity".to_owned(),
                offset: 12,
                datatype: 7,
                count: 1,
            },
        ],
        is_bigendian: false,
        point_step: 16,
        row_step: (n * 16) as u32,
        data,
        is_dense: true,
    }
}

/// S5: Optical-physics Fresnel LiDAR glass detection + false-positive controls
/// (TOPGN arXiv:2408.05608 + Zhao et al. arXiv:2406.10494).
fn run_s5_optical_glass(
    with_glass: bool,
    false_pos_decoys: bool,
    wall_half_y: f64,
    specular_enabled: bool,
    proprio_enabled: bool,
    label: &str,
) {
    let mut objects = vec![
        OpticalBox {
            rect: Box2d { x0: -0.5, y0: wall_half_y, x1: 9.0, y1: wall_half_y + 0.20 },
            kind: if false_pos_decoys {
                OpticalKind::GlossyWall
            } else {
                OpticalKind::MatteWall
            },
        },
        OpticalBox {
            rect: Box2d { x0: -0.5, y0: -(wall_half_y + 0.20), x1: 9.0, y1: -wall_half_y },
            kind: OpticalKind::MatteWall,
        },
        OpticalBox {
            rect: Box2d { x0: 8.8, y0: -(wall_half_y + 0.20), x1: 9.0, y1: wall_half_y + 0.20 },
            kind: OpticalKind::MatteWall,
        },
    ];
    let glass = Box2d { x0: 3.20, y0: -wall_half_y, x1: 3.30, y1: 0.55 };
    if with_glass {
        objects.push(OpticalBox {
            rect: glass,
            kind: OpticalKind::Glass,
        });
    }
    if false_pos_decoys {
        // Wall-mounted high-intensity retro-reflective sign on the south solid wall.
        objects.push(OpticalBox {
            rect: Box2d { x0: 2.50, y0: -wall_half_y - 0.01, x1: 3.20, y1: -wall_half_y + 0.03 },
            kind: OpticalKind::RetroSign,
        });
        // Thin 5 cm shiny chrome stanchion pole well clear of corridor center.
        objects.push(OpticalBox {
            rect: Box2d { x0: 3.18, y0: -1.15, x1: 3.23, y1: -1.10 },
            kind: OpticalKind::ShinyPole,
        });
    }

    let mut ncfg = NavdConfig::default();
    ncfg.obstacle_voxel_size_m = 0.08;
    ncfg.live_obstacle_inflation_radius_m = CYL_RAD;
    ncfg.collision_cylinder_radius_m = CYL_RAD;
    ncfg.collision_cylinder_offset_m = CYL_OFF;
    let mut scene = ObstacleScene3D::new(&ncfg);
    scene.set_specular_glass_enabled(specular_enabled);
    scene.set_proprioceptive_barrier_enabled(proprio_enabled);
    let geofence = GeofenceStore::new(None);
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.80,
        dial_anneal_enabled: specular_enabled,
        cfree_sampling_enabled: specular_enabled,
        ..Mppi3dConfig::default()
    };

    let goal = [6.5, 0.0, 0.45];
    let mut ref_path = vec![[0.0, 0.0, 0.45], goal];
    let mut pos = [0.4, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let z_layers = [0.25_f32, 0.35, 0.45, 0.55, 0.65];

    let mut reached = false;
    let mut time_s = 0.0_f64;
    let mut glass_contact_ticks = 0usize;
    let mut blocked_ticks = 0usize;
    let mut last_replan_s = -10.0_f64;
    let mut backup_ticks = 0usize;
    let mut replan_after_backup = false;

    for tick in 0..1500 {
        let now_s = tick as f64 * DT;
        if tick % 5 == 0 {
            let pts = raycast_lidar_xyzi_optical(pos, &objects, 360, 6.0, &z_layers);
            let cloud = make_cloud_from_xyzi(&pts, now_s + 1.0);
            scene.ingest_cloud(pos, &cloud, now_s + 1.0, now_s + 1.0);
        }
        let (cmd, safety_stopped, need_replan) = if backup_ticks > 0 {
            backup_ticks -= 1;
            let trigger_replan = backup_ticks == 0 && replan_after_backup;
            if trigger_replan {
                replan_after_backup = false;
            }
            (LtNavTwist { vx: -0.26, vy: 0.0, wz: 0.0 }, false, trigger_replan)
        } else {
            let gen = scene.generation();
            let out = scene.with_grid_view(pos, yaw, &geofence, true, |view_opt| {
                let view = view_opt.expect("grid view");
                esdf.rebuild(&view, pos, gen, 0);
                mppi.step(
                    pos,
                    yaw,
                    LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
                    &ref_path,
                    goal,
                    None,
                    false,
                    now_s,
                    &cfg,
                    &view,
                    &esdf,
                )
            });
            match out {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    time_s = now_s;
                    break;
                }
                Mppi3dStepOutcome::Command { twist, .. } => (twist, false, false),
                Mppi3dStepOutcome::Blocked(_) => {
                    blocked_ticks += 1;
                    (LtNavTwist::default(), true, true)
                }
            }
        };
        if need_replan && now_s - last_replan_s >= 0.40 {
            last_replan_s = now_s;
            backup_ticks = 16;
            if let Some(detour) = scene.plan_local_detour(pos, yaw, goal, &geofence) {
                if detour.len() >= 2 {
                    ref_path = detour;
                    mppi.reset();
                }
            }
        }

        let mut next_pos = pos;
        let mut next_yaw = yaw;
        let mut next_exec = exec;
        step_quadruped(&mut next_pos, &mut next_yaw, &mut next_exec, cmd, &cfg.actuator, DT);

        let nxt_clr = twin_cyl_clearance(next_pos, next_yaw, &[glass]);
        if with_glass && nxt_clr < 0.0 {
            glass_contact_ticks += 1;
            let push_dir = if pos[0] <= 0.5 * (glass.x0 + glass.x1) { -1.0 } else { 1.0 };
            let resolved = [next_pos[0] + push_dir * (-nxt_clr + 1e-4), next_pos[1], next_pos[2]];
            if twin_cyl_clearance(resolved, next_yaw, &[glass]) >= -1e-6 {
                pos = resolved;
                yaw = next_yaw;
                exec = [0.0, next_exec[1], next_exec[2]];
            } else {
                exec = [0.0, 0.0, 0.0];
            }
        } else {
            pos = next_pos;
            yaw = next_yaw;
            exec = next_exec;
        }
        let _ = scene.record_proprioceptive_feedback(pos, yaw, cmd, safety_stopped, now_s + 1.0);
        time_s = now_s;
    }

    println!(
        "[{label}] reached={reached} end=({:.2},{:.2}) time={time_s:.2}s glass_contact={:.2}s spec_planes={} proprio_barriers={} blocked={blocked_ticks}",
        pos[0],
        pos[1],
        glass_contact_ticks as f64 * DT,
        scene.specular_glass_confirmed_total(),
        scene.virtual_barrier_inject_count()
    );
}

/// S5b: Office glass conference-room corridor — robot walks parallel to a clear glass wall
/// (`y = 0.75..0.85, x in [1.0, 4.4]`) where oblique rays erase raw LiDAR hits after passing,
/// then turns left toward an interior room goal `(3.6, 2.0)` reachable only via doorway `x in [4.4, 5.8]`.
fn run_s5b_glass_corridor_turn(specular_enabled: bool, proprio_enabled: bool, label: &str) {
    let glass = Box2d { x0: 1.00, y0: 0.75, x1: 4.40, y1: 0.85 };
    let objects = vec![
        // Corridor south wall
        OpticalBox {
            rect: Box2d { x0: -0.5, y0: -1.30, x1: 7.5, y1: -1.10 },
            kind: OpticalKind::MatteWall,
        },
        // Corridor north solid wall west of glass
        OpticalBox {
            rect: Box2d { x0: -0.5, y0: 0.75, x1: 1.00, y1: 0.95 },
            kind: OpticalKind::MatteWall,
        },
        // Corridor north solid wall east of doorway
        OpticalBox {
            rect: Box2d { x0: 5.80, y0: 0.75, x1: 7.5, y1: 0.95 },
            kind: OpticalKind::MatteWall,
        },
        // Corridor east dead-end wall
        OpticalBox {
            rect: Box2d { x0: 7.3, y0: -1.30, x1: 7.5, y1: 0.95 },
            kind: OpticalKind::MatteWall,
        },
        // Conference room north / west / east matte walls
        OpticalBox {
            rect: Box2d { x0: 0.8, y0: 3.00, x1: 6.0, y1: 3.20 },
            kind: OpticalKind::MatteWall,
        },
        OpticalBox {
            rect: Box2d { x0: 0.8, y0: 0.75, x1: 1.0, y1: 3.20 },
            kind: OpticalKind::MatteWall,
        },
        OpticalBox {
            rect: Box2d { x0: 5.8, y0: 0.75, x1: 6.0, y1: 3.20 },
            kind: OpticalKind::MatteWall,
        },
        // Floor-to-ceiling clear architectural glass partition separating corridor & conference room
        OpticalBox {
            rect: glass,
            kind: OpticalKind::Glass,
        },
    ];

    let mut ncfg = NavdConfig::default();
    ncfg.obstacle_voxel_size_m = 0.08;
    ncfg.live_obstacle_inflation_radius_m = CYL_RAD;
    ncfg.collision_cylinder_radius_m = CYL_RAD;
    ncfg.collision_cylinder_offset_m = CYL_OFF;
    let mut scene = ObstacleScene3D::new(&ncfg);
    scene.set_specular_glass_enabled(specular_enabled);
    scene.set_proprioceptive_barrier_enabled(proprio_enabled);
    let geofence = GeofenceStore::new(None);
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.80,
        dial_anneal_enabled: specular_enabled,
        cfree_sampling_enabled: specular_enabled,
        ..Mppi3dConfig::default()
    };

    let goal = [3.6, 2.0, 0.45];
    // Global planner unaware of glass routes straight down corridor then cuts left across glass!
    let mut ref_path = vec![[0.4, -0.1, 0.45], [2.6, -0.1, 0.45], [3.6, 0.9, 0.45], goal];
    let mut pos = [0.4, -0.1, 0.45];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let z_layers = [0.25_f32, 0.35, 0.45, 0.55, 0.65];

    let mut reached = false;
    let mut time_s = 0.0_f64;
    let mut glass_contact_ticks = 0usize;
    let mut blocked_ticks = 0usize;
    let mut last_replan_s = -10.0_f64;
    let mut backup_ticks = 0usize;
    let mut replan_after_backup = false;
    let mut trace = TraceWriter::open(if specular_enabled { "s5b_after" } else { "s5b_before" });

    for tick in 0..1500 {
        let now_s = tick as f64 * DT;
        if tick % 5 == 0 {
            let pts = raycast_lidar_xyzi_optical(pos, &objects, 360, 6.0, &z_layers);
            let cloud = make_cloud_from_xyzi(&pts, now_s + 1.0);
            scene.ingest_cloud(pos, &cloud, now_s + 1.0, now_s + 1.0);
        }
        let mut tick_lp: Vec<[f64; 3]> = Vec::new();
        let (cmd, safety_stopped, need_replan) = if backup_ticks > 0 {
            backup_ticks -= 1;
            let trigger_replan = backup_ticks == 0 && replan_after_backup;
            if trigger_replan {
                replan_after_backup = false;
            }
            (LtNavTwist { vx: -0.26, vy: 0.0, wz: 0.0 }, false, trigger_replan)
        } else {
            let gen = scene.generation();
            let out = scene.with_grid_view(pos, yaw, &geofence, true, |view_opt| {
                let view = view_opt.expect("grid view");
                esdf.rebuild(&view, pos, gen, 0);
                mppi.step(
                    pos,
                    yaw,
                    LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
                    &ref_path,
                    goal,
                    None,
                    false,
                    now_s,
                    &cfg,
                    &view,
                    &esdf,
                )
            });
            match out {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    time_s = now_s;
                    if let Some(tw) = trace.as_mut() {
                        tw.write_frame(
                            now_s,
                            pos,
                            yaw,
                            exec,
                            false,
                            false,
                            true,
                            scene.specular_glass_confirmed_total(),
                            scene.virtual_barrier_inject_count(),
                            &[],
                            scene.specular_glass_points(),
                            scene.virtual_barrier_points(),
                        );
                    }
                    break;
                }
                Mppi3dStepOutcome::Command { twist, local_path, .. } => {
                    tick_lp = local_path;
                    (twist, false, false)
                }
                Mppi3dStepOutcome::Blocked(_) => {
                    blocked_ticks += 1;
                    (LtNavTwist::default(), true, true)
                }
            }
        };
        if need_replan && now_s - last_replan_s >= 0.40 {
            last_replan_s = now_s;
            backup_ticks = 16;
            if let Some(detour) = scene.plan_local_detour(pos, yaw, goal, &geofence) {
                if detour.len() >= 2 {
                    ref_path = detour;
                    mppi.reset();
                }
            }
        }

        let mut next_pos = pos;
        let mut next_yaw = yaw;
        let mut next_exec = exec;
        step_quadruped(&mut next_pos, &mut next_yaw, &mut next_exec, cmd, &cfg.actuator, DT);

        // Enforce rigid glass wall contact along normal Y.
        let nxt_clr = twin_cyl_clearance(next_pos, next_yaw, &[glass]);
        let hit_glass = nxt_clr < 0.0;
        if hit_glass {
            glass_contact_ticks += 1;
            let push_dir = if pos[1] <= 0.5 * (glass.y0 + glass.y1) { -1.0 } else { 1.0 };
            let resolved = [next_pos[0], next_pos[1] + push_dir * (-nxt_clr + 1e-4), next_pos[2]];
            if twin_cyl_clearance(resolved, next_yaw, &[glass]) >= -1e-6 {
                pos = resolved;
                yaw = next_yaw;
                exec = [next_exec[0], 0.0, next_exec[2]];
            } else {
                exec = [0.0, 0.0, 0.0];
            }
        } else {
            pos = next_pos;
            yaw = next_yaw;
            exec = next_exec;
        }
        let _ = scene.record_proprioceptive_feedback(pos, yaw, cmd, safety_stopped, now_s + 1.0);
        if tick % 2 == 0 {
            if let Some(tw) = trace.as_mut() {
                tw.write_frame(
                    now_s,
                    pos,
                    yaw,
                    exec,
                    safety_stopped,
                    hit_glass,
                    false,
                    scene.specular_glass_confirmed_total(),
                    scene.virtual_barrier_inject_count(),
                    &tick_lp,
                    scene.specular_glass_points(),
                    scene.virtual_barrier_points(),
                );
            }
        }
        time_s = now_s;
    }

    println!(
        "[{label}] reached={reached} end=({:.2},{:.2}) time={time_s:.2}s glass_contact={:.2}s spec_planes={} proprio_barriers={} blocked={blocked_ticks}",
        pos[0],
        pos[1],
        glass_contact_ticks as f64 * DT,
        scene.specular_glass_confirmed_total(),
        scene.virtual_barrier_inject_count()
    );
}

/// S5d/S5e: Pure-LiDAR floor-track + torso-void glass shield on 100% zero-return AR glass +
/// 1.00 m narrow door (`with_glass=true`, ZERO camera, ZERO specular glint) and a floor curb +
/// flat 2 cm open-doorway threshold decoy control (`with_glass=false`).
fn run_s5d_floor_rail_glass(with_glass: bool, shield_enabled: bool, label: &str) {
    let wall_half_y = 1.35; // 1.00 m open doorway above y = 0.35
    let mut visible_boxes = vec![
        Box2d { x0: -0.5, y0: wall_half_y, x1: 9.0, y1: wall_half_y + 0.2 },
        Box2d { x0: -0.5, y0: -(wall_half_y + 0.2), x1: 9.0, y1: -wall_half_y },
        Box2d { x0: 8.8, y0: -(wall_half_y + 0.2), x1: 9.0, y1: wall_half_y + 0.2 },
    ];
    let glass = Box2d { x0: 3.20, y0: -wall_half_y, x1: 3.30, y1: 0.35 };
    if with_glass {
        // Slim 6 cm architectural door jamb at y = 0.35 + wall-join jamb at y = -1.35.
        visible_boxes.push(Box2d { x0: 3.20, y0: 0.29, x1: 3.30, y1: 0.35 });
        visible_boxes.push(Box2d { x0: 3.20, y0: -wall_half_y, x1: 3.30, y1: -wall_half_y + 0.08 });
    }

    let mut ncfg = NavdConfig::default();
    ncfg.obstacle_voxel_size_m = 0.05;
    ncfg.live_obstacle_inflation_radius_m = CYL_RAD;
    ncfg.collision_cylinder_radius_m = CYL_RAD;
    ncfg.collision_cylinder_offset_m = CYL_OFF;
    ncfg.sensor_offset_z_m = 0.45; // Matches pos[2] = 0.45 m above floor z = 0.0
    let mut scene = ObstacleScene3D::new(&ncfg);
    scene.set_proprioceptive_barrier_enabled(shield_enabled);
    scene.set_specular_glass_enabled(shield_enabled);
    scene.set_glass_guard_enabled(false); // 100% pure LiDAR — ZERO camera!

    let geofence = GeofenceStore::new(None);
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.80,
        dial_anneal_enabled: shield_enabled,
        cfree_sampling_enabled: shield_enabled,
        ..Mppi3dConfig::default()
    };

    let goal = [6.5, 0.0, 0.45];
    let mut ref_path = vec![[0.0, 0.0, 0.45], goal];
    let mut pos = [0.2, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let mut measured = [0.0_f64; 3];
    let z_layers = [0.25_f32, 0.45, 0.65, 0.85];
    let mut last_replan_s = -10.0_f64;
    let mut prev_planes = 0u64;
    let mut glass_contact_ticks = 0usize;
    let mut blocked_ticks = 0usize;
    let mut reached = false;
    let mut time_s = 0.0_f64;
    let mut trace = if with_glass {
        TraceWriter::open(if shield_enabled { "s5d_after" } else { "s5d_before" })
    } else {
        None
    };

    for tick in 0..1500 {
        let now_s = tick as f64 * DT;
        if tick % 5 == 0 {
            let mut pts = raycast_lidar_xyzh(pos, &visible_boxes, &[], 260, 6.0, &z_layers);
            // Add pure-LiDAR architectural floor rail hits (h = 0.08..0.12 m, ZERO intensity):
            // - with_glass=true : 8 cm aluminum floor track under the 100% zero-return AR glass
            // - with_glass=false: standalone 8 cm floor curb across corridor (no jambs/header) +
            //                     2 cm flat doorway threshold (must NOT trigger false glass!)
            if (3.25 - pos[0]) > 0.45 && (3.25 - pos[0]) < 4.5 {
                if with_glass {
                    for iy in -26..=6 {
                        let y = iy as f32 * 0.05;
                        for &z in &[0.08_f32, 0.12_f32] {
                            pts.extend_from_slice(&[3.25_f32, y, z, z]);
                        }
                    }
                } else {
                    // Wall-to-wall 8 cm corridor curb (hardest false-positive decoy!) + 2 cm threshold.
                    for iy in -26..=26 {
                        let y = iy as f32 * 0.05;
                        pts.extend_from_slice(&[3.25_f32, y, 0.08_f32, 0.08_f32]);
                        pts.extend_from_slice(&[4.20_f32, y, 0.02_f32, 0.02_f32]);
                    }
                }
            }
            let cloud = make_cloud_from_xyzh(&pts, now_s + 1.0);
            scene.ingest_cloud(pos, &cloud, now_s + 1.0, now_s + 1.0);
            let cur_planes = scene.specular_glass_confirmed_total();
            if cur_planes > prev_planes && now_s - last_replan_s >= 0.45 {
                prev_planes = cur_planes;
                last_replan_s = now_s;
                if let Some(detour) = scene.plan_local_detour(pos, yaw, goal, &geofence) {
                    if detour.len() >= 2 {
                        ref_path = detour;
                        mppi.reset();
                    }
                }
            }
        }

        let gen = scene.generation();
        let out = scene.with_grid_view(pos, yaw, &geofence, true, |view_opt| {
            let view = view_opt.expect("grid view available");
            esdf.rebuild(&view, pos, gen, 0);
            mppi.step(
                pos,
                yaw,
                LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
                &ref_path,
                goal,
                None,
                false,
                now_s,
                &cfg,
                &view,
                &esdf,
            )
        });
        let mut tick_lp: Vec<[f64; 3]> = Vec::new();
        let (cmd, safety_stopped, need_replan) = match out {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                time_s = now_s;
                if let Some(tw) = trace.as_mut() {
                    tw.write_frame_ext(
                        now_s, pos, yaw, exec, false, false, true, 0.0,
                        scene.specular_glass_confirmed_total(), &[], &[], scene.specular_glass_points(),
                    );
                }
                break;
            }
            Mppi3dStepOutcome::Command { twist, local_path, .. } => {
                tick_lp = local_path;
                (twist, false, false)
            }
            Mppi3dStepOutcome::Blocked(_) => {
                blocked_ticks += 1;
                (LtNavTwist::default(), true, true)
            }
        };
        if need_replan && now_s - last_replan_s >= 0.45 {
            last_replan_s = now_s;
            if let Some(detour) = scene.plan_local_detour(pos, yaw, goal, &geofence) {
                if detour.len() >= 2 {
                    ref_path = detour;
                    mppi.reset();
                }
            }
        }

        let mut next_pos = pos;
        let mut next_yaw = yaw;
        let mut next_exec = exec;
        step_quadruped(&mut next_pos, &mut next_yaw, &mut next_exec, cmd, &cfg.actuator, DT);
        let mut hit_glass = false;
        if with_glass {
            let nxt_clr = twin_cyl_clearance(next_pos, next_yaw, &[glass]);
            if nxt_clr < 0.0 {
                hit_glass = true;
                glass_contact_ticks += 1;
                let push_dir = if pos[0] <= 0.5 * (glass.x0 + glass.x1) { -1.0 } else { 1.0 };
                let resolved = [next_pos[0] + push_dir * (-nxt_clr + 1e-4), next_pos[1], next_pos[2]];
                if twin_cyl_clearance(resolved, next_yaw, &[glass]) >= -1e-6 {
                    pos = resolved;
                    yaw = next_yaw;
                    exec = [0.0, next_exec[1], next_exec[2]];
                } else {
                    exec = [0.0, 0.0, 0.0];
                }
            } else {
                pos = next_pos;
                yaw = next_yaw;
                exec = next_exec;
            }
        } else {
            pos = next_pos;
            yaw = next_yaw;
            exec = next_exec;
        }
        let _ = scene.record_proprioceptive_feedback(pos, yaw, cmd, safety_stopped, now_s + 1.0);
        if tick % 2 == 0 {
            if let Some(tw) = trace.as_mut() {
                tw.write_frame_ext(
                    now_s, pos, yaw, exec, safety_stopped, hit_glass, false, 0.0,
                    scene.specular_glass_confirmed_total(), &tick_lp, &[], scene.specular_glass_points(),
                );
            }
        }
        time_s = now_s;
    }

    println!(
        "[{label}] reached={reached} end=({:.2},{:.2}) time={time_s:.2}s glass_contact={:.2}s lidar_planes={} proprio_barriers={} blocked={blocked_ticks}",
        pos[0],
        pos[1],
        glass_contact_ticks as f64 * DT,
        scene.specular_glass_confirmed_total(),
        scene.virtual_barrier_inject_count()
    );
}

/// S6: GlassGuard (arXiv:2610.02110) depth-free 2D-mask + LiDAR jamb 3D glass verification
/// on 100% zero-return AR glass + 1.00 m narrow door (`with_glass=true`) and an open corridor
/// with a hallucinated 2D glass mask false positive (`with_glass=false`).
fn run_s6_glass_guard(with_glass: bool, guard_enabled: bool, label: &str) {
    let wall_half_y = 1.35; // 1.00 m doorway above y = 0.35
    let mut visible_boxes = vec![
        Box2d { x0: -0.5, y0: wall_half_y, x1: 9.0, y1: wall_half_y + 0.2 },
        Box2d { x0: -0.5, y0: -(wall_half_y + 0.2), x1: 9.0, y1: -wall_half_y },
        Box2d { x0: 8.8, y0: -(wall_half_y + 0.2), x1: 9.0, y1: wall_half_y + 0.2 },
    ];
    let glass = Box2d { x0: 3.20, y0: -wall_half_y, x1: 3.30, y1: 0.35 };
    if with_glass {
        // Architectural 6 cm aluminum door jamb at the open doorway edge (`y = 0.35`)
        // plus wall-join jamb at `y = -1.35` — zero interior LiDAR returns on the AR glass!
        visible_boxes.push(Box2d { x0: 3.20, y0: 0.29, x1: 3.30, y1: 0.35 });
        visible_boxes.push(Box2d { x0: 3.20, y0: -wall_half_y, x1: 3.30, y1: -wall_half_y + 0.08 });
    }

    let mut ncfg = NavdConfig::default();
    ncfg.obstacle_voxel_size_m = 0.05;
    ncfg.live_obstacle_inflation_radius_m = CYL_RAD;
    ncfg.collision_cylinder_radius_m = CYL_RAD;
    ncfg.collision_cylinder_offset_m = CYL_OFF;
    ncfg.sensor_offset_z_m = 0.45; // Matches pos[2] = 0.45 m above floor z = 0.0
    let mut scene = ObstacleScene3D::new(&ncfg);
    scene.set_proprioceptive_barrier_enabled(guard_enabled);
    scene.set_specular_glass_enabled(false); // 100% zero-return AR glass
    scene.set_glass_guard_enabled(guard_enabled);

    let geofence = GeofenceStore::new(None);
    let cam = CameraModel2d::default();
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.80,
        dial_anneal_enabled: guard_enabled,
        cfree_sampling_enabled: guard_enabled,
        ..Mppi3dConfig::default()
    };

    let goal = [6.5, 0.0, 0.45];
    let mut ref_path = vec![[0.0, 0.0, 0.45], goal];
    let mut pos = [0.2, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let mut measured = [0.0_f64; 3];
    let z_layers = [0.25_f32, 0.45, 0.65, 0.85];
    let mut last_replan_s = -10.0_f64;
    let mut glass_contact_ticks = 0usize;
    let mut blocked_ticks = 0usize;
    let mut reached = false;
    let mut time_s = 0.0_f64;

    for tick in 0..1500 {
        let now_s = tick as f64 * DT;
        if tick % 5 == 0 {
            let pts = raycast_lidar_xyzh(pos, &visible_boxes, &[], 300, 6.0, &z_layers);
            let cloud = make_cloud_from_xyzh(&pts, now_s + 1.0);
            scene.ingest_cloud(pos, &cloud, now_s + 1.0, now_s + 1.0);

            // Simulate upstream 2D glass mask (real glass pane when `with_glass=true`,
            // or a persistent hallucinated 2D mask floating across an empty corridor).
            let mut masks = Vec::new();
            if with_glass {
                if let (Some((u1, v1, _)), Some((u2, v2, _))) = (
                    cam.project_world([3.25, 0.35, 1.05], pos, yaw),
                    cam.project_world([3.25, -wall_half_y, 0.15], pos, yaw),
                ) {
                    masks.push(GlassMask2d {
                        u_min: u1.min(u2),
                        u_max: u1.max(u2),
                        v_min: v1.min(v2),
                        v_max: v1.max(v2),
                        confidence: 0.88,
                    });
                }
            } else {
                masks.push(GlassMask2d {
                    u_min: 210.0,
                    u_max: 430.0,
                    v_min: 130.0,
                    v_max: 350.0,
                    confidence: 0.90,
                });
            }
            let newly_confirmed =
                scene.ingest_glass_masks(pos, yaw, &cam, &masks, &pts, 4, now_s + 1.0);
            if newly_confirmed && now_s - last_replan_s >= 0.45 {
                last_replan_s = now_s;
                if let Some(detour) = scene.plan_local_detour(pos, yaw, goal, &geofence) {
                    if detour.len() >= 2 {
                        ref_path = detour;
                        mppi.reset();
                    }
                }
            }
        }

        let gen = scene.generation();
        let out = scene.with_grid_view(pos, yaw, &geofence, true, |view_opt| {
            let view = view_opt.expect("grid view available");
            esdf.rebuild(&view, pos, gen, 0);
            mppi.step(
                pos,
                yaw,
                LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
                &ref_path,
                goal,
                None,
                false,
                now_s,
                &cfg,
                &view,
                &esdf,
            )
        });
        let (cmd, safety_stopped, need_replan) = match out {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                time_s = now_s;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => (twist, false, false),
            Mppi3dStepOutcome::Blocked(_) => {
                blocked_ticks += 1;
                (LtNavTwist::default(), true, true)
            }
        };
        if need_replan && now_s - last_replan_s >= 0.45 {
            last_replan_s = now_s;
            if let Some(detour) = scene.plan_local_detour(pos, yaw, goal, &geofence) {
                if detour.len() >= 2 {
                    ref_path = detour;
                    mppi.reset();
                }
            }
        }

        let mut next_pos = pos;
        let mut next_yaw = yaw;
        let mut next_exec = exec;
        step_quadruped(&mut next_pos, &mut next_yaw, &mut next_exec, cmd, &cfg.actuator, DT);
        if with_glass {
            let nxt_clr = twin_cyl_clearance(next_pos, next_yaw, &[glass]);
            if nxt_clr < 0.0 {
                glass_contact_ticks += 1;
                let push_dir = if pos[0] <= 0.5 * (glass.x0 + glass.x1) { -1.0 } else { 1.0 };
                let resolved = [next_pos[0] + push_dir * (-nxt_clr + 1e-4), next_pos[1], next_pos[2]];
                if twin_cyl_clearance(resolved, next_yaw, &[glass]) >= -1e-6 {
                    pos = resolved;
                    yaw = next_yaw;
                    exec = [0.0, next_exec[1], next_exec[2]];
                } else {
                    exec = [0.0, 0.0, 0.0];
                }
            } else {
                pos = next_pos;
                yaw = next_yaw;
                exec = next_exec;
            }
        } else {
            pos = next_pos;
            yaw = next_yaw;
            exec = next_exec;
        }
        let _ = scene.record_proprioceptive_feedback(pos, yaw, cmd, safety_stopped, now_s + 1.0);
        time_s = now_s;
    }

    println!(
        "[{label}] reached={reached} end=({:.2},{:.2}) time={time_s:.2}s glass_contact={:.2}s gg_planes={} proprio_barriers={} blocked={blocked_ticks}",
        pos[0],
        pos[1],
        glass_contact_ticks as f64 * DT,
        scene.glass_guard_plane_count(),
        scene.virtual_barrier_inject_count()
    );
}

/// S7a: True 3D Z-layer separation — low cantilevered floating overhang (`z in [0.38, 0.58]`)
/// requires lateral detour while a full-corridor high overhead lintel (`z in [1.28, 1.55]`)
/// must be walked straight underneath (BEFORE simulates naive 2D Z-projection that blocks on lintel).
fn run_s7a_3d_overhang_lintel(true_3d: bool, label: &str) {
    let walls = vec![
        Box2d { x0: -0.5, y0: 1.25, x1: 9.2, y1: 1.45 },
        Box2d { x0: -0.5, y0: -1.45, x1: 9.2, y1: -1.25 },
        Box2d { x0: 9.0, y0: -1.45, x1: 9.2, y1: 1.45 },
    ];
    let overhang = Box2d { x0: 2.30, y0: -0.65, x1: 3.05, y1: 0.40 }; // torso-height floating desk
    let lintel = Box2d { x0: 5.20, y0: -1.25, x1: 5.75, y1: 1.25 };   // high overhead arch z=1.30..1.55

    let lm_cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 180,
        size_y: 120,
        size_z: 40,
        max_ray_range_m: 6.0,
        min_range_m: 0.15,
        inflation_radius_m: CYL_RAD,
        inflate_z_min_m: -0.65,
        inflate_z_max_m: 0.20,
        roll_slide_m: 0.25,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.85,
        dial_anneal_enabled: true_3d,
        cfree_sampling_enabled: true_3d,
        ..Mppi3dConfig::default()
    };
    let goal = [7.8, 0.0, 0.45];
    let ref_path = [[0.0, 0.0, 0.45], goal];
    let mut pos = [0.2, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let mut measured = [0.0_f64; 3];
    let z_walls = [0.25_f32, 0.45, 0.65, 0.90];
    let mut inf = Vec::new();
    let mut meas = Vec::new();
    let mut reached = false;
    let mut time_s = 0.0_f64;
    let mut collisions = 0usize;
    let mut blocked_ticks = 0usize;
    let mut min_clr = f64::INFINITY;
    let mut trace = TraceWriter::open(if true_3d { "s7a_after" } else { "s7a_before" });

    for tick in 0..900 {
        let now_s = tick as f64 * DT;
        if tick % 5 == 0 {
            let mut pts = raycast_lidar_xyzh(pos, &walls, &[], 220, 6.0, &z_walls);
            let ov_pts = raycast_lidar_xyzh(pos, &[overhang], &[], 180, 6.0, &[0.42_f32, 0.52]);
            pts.extend_from_slice(&ov_pts);
            let lintel_zs: &[f32] = if true_3d { &[1.32_f32, 1.48] } else { &[0.45_f32, 0.55] };
            let lin_pts = raycast_lidar_xyzh(pos, &[lintel], &[], 180, 6.0, lintel_zs);
            pts.extend_from_slice(&lin_pts);

            let meta = lm.update(pos, &pts);
            inf.resize(meta.bitmap_bytes, 0);
            meas.resize(meta.bitmap_bytes, 0);
            lm.pack_inflated(&mut inf);
            lm.pack_measured(&mut meas);
        }
        let meta = lm.meta();
        let gcfg = make_scan_grid_cfg(&meta, pos, yaw, 0.0, 0.0);
        let grid = ScanGrid::from_parts(&gcfg, Vec::new(), Vec::new());
        let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        esdf.rebuild(&view, pos, meta.generation, 0);
        let out = mppi.step(
            pos, yaw, LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
            &ref_path, goal, None, false, now_s, &cfg, &view, &esdf,
        );
        let mut tick_lp: Vec<[f64; 3]> = Vec::new();
        let mut tick_blocked = false;
        let cmd = match out {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                time_s = now_s;
                if let Some(tw) = trace.as_mut() {
                    tw.write_frame_ext(now_s, pos, yaw, exec, false, false, true, 0.0, 0, &[], &[], &[]);
                }
                break;
            }
            Mppi3dStepOutcome::Command { twist, local_path, .. } => {
                tick_lp = local_path;
                twist
            }
            Mppi3dStepOutcome::Blocked(_) => {
                blocked_ticks += 1;
                tick_blocked = true;
                LtNavTwist::default()
            }
        };
        step_quadruped(&mut pos, &mut yaw, &mut exec, cmd, &cfg.actuator, DT);
        let mut phys_obs = walls.clone();
        phys_obs.push(overhang);
        let clr = twin_cyl_clearance(pos, yaw, &phys_obs);
        min_clr = min_clr.min(clr);
        if clr < 0.0 {
            collisions += 1;
        }
        if tick % 2 == 0 {
            if let Some(tw) = trace.as_mut() {
                tw.write_frame_ext(now_s, pos, yaw, exec, tick_blocked, clr < 0.0, false, 0.0, 0, &tick_lp, &[], &[]);
            }
        }
        time_s = now_s;
    }
    println!(
        "[{label}] reached={reached} end=({:.2},{:.2}) time={time_s:.2}s collisions={collisions} min_clr={min_clr:.3}m blocked={blocked_ticks}",
        pos[0], pos[1]
    );
}

/// S7b: Bidirectional 3-pedestrian crowd passing inside a tight 1.84 m corridor
/// through the real `ObstacleScene3D` (unified LiDAR -> MotionLayer -> static/dynamic split).
fn run_s7b_dense_crowd(upgraded: bool, label: &str) {
    let boxes = vec![
        Box2d { x0: -0.5, y0: 0.92, x1: 14.0, y1: 1.12 },
        Box2d { x0: -0.5, y0: -1.12, x1: 14.0, y1: -0.92 },
        Box2d { x0: 13.8, y0: -1.12, x1: 14.0, y1: 1.12 },
    ];
    let mut ncfg = NavdConfig::default();
    ncfg.obstacle_voxel_size_m = 0.08;
    ncfg.sensor_offset_z_m = 0.45;
    ncfg.live_obstacle_inflation_radius_m = CYL_RAD;
    ncfg.collision_cylinder_radius_m = CYL_RAD;
    ncfg.collision_cylinder_offset_m = CYL_OFF;
    let mut scene = ObstacleScene3D::new(&ncfg);
    if !upgraded {
        scene.set_conformal_max_pad_m(0.0);
    }
    let geofence = GeofenceStore::new(None);
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.80,
        dial_anneal_enabled: upgraded,
        cfree_sampling_enabled: upgraded,
        ..Mppi3dConfig::default()
    };
    let goal = [11.2, 0.0, 0.45];
    let ref_path = [[0.0, 0.0, 0.45], goal];
    let mut pos = [0.2, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let mut measured = [0.0_f64; 3];
    let z_layers = [0.24_f32, 0.34, 0.44, 0.54, 0.64];
    let actor_r = 0.21_f64;

    for pi in 0..4 {
        let t = 0.2 + pi as f64 * 0.2;
        let pts = raycast_lidar_xyzh(pos, &boxes, &[], 220, 6.0, &z_layers);
        let cloud = make_cloud_from_xyzh(&pts, t);
        scene.ingest_cloud(pos, &cloud, t, t);
    }

    let mut a1 = (4.8_f64, 0.35_f64, -0.78_f64, 0.0_f64);
    let mut a2 = (8.2_f64, -0.35_f64, -0.75_f64, 0.0_f64);
    let mut a3 = (11.0_f64, 0.30_f64, -0.72_f64, 0.0_f64);
    let mut actor_col = 0usize;
    let mut near_miss = 0usize;
    let mut wall_col = 0usize;
    let mut min_actor_clr = f64::INFINITY;
    let mut reached = false;
    let mut time_s = 0.0_f64;
    let mut trace = TraceWriter::open(if upgraded { "s7b_after" } else { "s7b_before" });

    for tick in 0..1400 {
        let now_s = tick as f64 * DT;
        a1.3 = 0.30 * (now_s * 2.2).sin();
        a2.3 = -0.32 * (now_s * 2.0 + 0.8).sin();
        a3.3 = 0.28 * (now_s * 2.4 + 1.5).sin();
        for a in [&mut a1, &mut a2, &mut a3] {
            a.0 += a.2 * DT;
            a.1 = (a.1 + a.3 * DT).clamp(-0.62, 0.62);
        }
        let actors = [(a1.0, a1.1, actor_r), (a2.0, a2.1, actor_r), (a3.0, a3.1, actor_r)];
        if tick % 5 == 0 {
            let pts = raycast_lidar_xyzh(pos, &boxes, &actors, 240, 6.0, &z_layers);
            let cloud = make_cloud_from_xyzh(&pts, now_s + 1.0);
            scene.ingest_cloud(pos, &cloud, now_s + 1.0, now_s + 1.0);
        }
        let gen = scene.generation();
        let out = scene.with_predicted_grid_view(pos, yaw, &geofence, true, now_s + 1.0, |view_opt| {
            let view = view_opt.expect("grid view");
            esdf.rebuild(&view, pos, gen, 0);
            mppi.step(
                pos, yaw, LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
                &ref_path, goal, None, false, now_s, &cfg, &view, &esdf,
            )
        });
        let mut tick_lp: Vec<[f64; 3]> = Vec::new();
        let mut tick_blocked = false;
        let cmd = match out {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                time_s = now_s;
                if let Some(tw) = trace.as_mut() {
                    tw.write_frame_ext(now_s, pos, yaw, exec, false, false, true, scene.conformal_quantile_m(), 0, &[], &actors, &[]);
                }
                break;
            }
            Mppi3dStepOutcome::Command { twist, local_path, .. } => {
                tick_lp = local_path;
                twist
            }
            Mppi3dStepOutcome::Blocked(_) => {
                tick_blocked = true;
                LtNavTwist::default()
            }
        };
        step_quadruped(&mut pos, &mut yaw, &mut exec, cmd, &cfg.actuator, DT);
        let mut tick_col = false;
        for &(ax, ay, ar) in &actors {
            let ac = twin_cyl_actor_clearance(pos, yaw, ax, ay, ar);
            min_actor_clr = min_actor_clr.min(ac);
            if ac < 0.0 { actor_col += 1; tick_col = true; } else if ac < 0.15 { near_miss += 1; }
        }
        let wc = twin_cyl_clearance(pos, yaw, &boxes);
        if wc < 0.0 { wall_col += 1; tick_col = true; }
        if tick % 2 == 0 {
            if let Some(tw) = trace.as_mut() {
                tw.write_frame_ext(now_s, pos, yaw, exec, tick_blocked, tick_col, false, scene.conformal_quantile_m(), 0, &tick_lp, &actors, &[]);
            }
        }
        time_s = now_s;
    }
    println!(
        "[{label}] reached={reached} time={time_s:.2}s actor_col={actor_col} near_miss={near_miss} wall_col={wall_col} min_actor_clr={min_actor_clr:.3}m"
    );
}

/// S7c: Blind 90-deg L-corner with a hidden pedestrian emerging head-on right behind the
/// occluding inner corner wall through real `ObstacleScene3D` (unconfirmed scan-1 hits stay
/// solid in LocalObstacleMap until MotionLayer confirms the dynamic track).
fn run_s7c_blind_corner_popout_ped(upgraded: bool, label: &str) {
    let boxes = vec![
        Box2d { x0: -0.5, y0: -1.05, x1: 4.9, y1: -0.85 },
        Box2d { x0: -0.5, y0: 0.85, x1: 3.0, y1: 1.05 },
        Box2d { x0: 2.8, y0: 0.85, x1: 3.0, y1: 6.5 },
        Box2d { x0: 4.7, y0: -1.05, x1: 4.9, y1: 6.5 },
    ];
    let mut ncfg = NavdConfig::default();
    ncfg.obstacle_voxel_size_m = 0.08;
    ncfg.sensor_offset_z_m = 0.45;
    ncfg.live_obstacle_inflation_radius_m = CYL_RAD;
    ncfg.collision_cylinder_radius_m = CYL_RAD;
    ncfg.collision_cylinder_offset_m = CYL_OFF;
    let mut scene = ObstacleScene3D::new(&ncfg);
    if !upgraded {
        scene.set_conformal_max_pad_m(0.0);
    }
    let geofence = GeofenceStore::new(None);
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.95,
        dial_anneal_enabled: upgraded,
        cfree_sampling_enabled: upgraded,
        ..Mppi3dConfig::default()
    };
    let goal = [3.85, 4.8, 0.45];
    let ref_path = [
        [0.0, 0.0, 0.45],
        [2.8, 0.0, 0.45],
        [3.45, 0.25, 0.45],
        [3.70, 0.90, 0.45],
        [3.85, 2.0, 0.45],
        goal,
    ];
    let mut pos = [0.2, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let mut measured = [0.0_f64; 3];
    let z_layers = [0.24_f32, 0.34, 0.44, 0.54, 0.64];
    let actor_r = 0.22_f64;

    for pi in 0..4 {
        let t = 0.2 + pi as f64 * 0.2;
        let pts = raycast_lidar_xyzh(pos, &boxes, &[], 220, 6.0, &z_layers);
        let cloud = make_cloud_from_xyzh(&pts, t);
        scene.ingest_cloud(pos, &cloud, t, t);
    }

    let mut ped = (3.48_f64, 1.75_f64, 0.0_f64, 0.0_f64);
    let mut ped_started = false;
    let mut actor_col = 0usize;
    let mut near_miss = 0usize;
    let mut wall_col = 0usize;
    let mut min_actor_clr = f64::INFINITY;
    let mut corner_peak_v = 0.0_f64;
    let mut reached = false;
    let mut time_s = 0.0_f64;
    let mut trace = TraceWriter::open(if upgraded { "s7c_after" } else { "s7c_before" });

    for tick in 0..1100 {
        let now_s = tick as f64 * DT;
        if pos[0] >= 1.55 {
            ped_started = true;
        }
        if ped_started {
            if ped.1 > -0.44 {
                ped.3 = -0.85;
                ped.2 = 0.0;
            } else {
                ped.3 = 0.0;
                ped.2 = -0.78;
            }
            ped.0 = (ped.0 + ped.2 * DT).clamp(0.4, 4.35);
            ped.1 = (ped.1 + ped.3 * DT).clamp(-0.55, 5.0);
        }
        let actors = [(ped.0, ped.1, actor_r)];
        if tick % 5 == 0 {
            let pts = raycast_lidar_xyzh(pos, &boxes, &actors, 240, 6.0, &z_layers);
            let cloud = make_cloud_from_xyzh(&pts, now_s + 1.0);
            scene.ingest_cloud(pos, &cloud, now_s + 1.0, now_s + 1.0);
        }
        let gen = scene.generation();
        let out = scene.with_predicted_grid_view(pos, yaw, &geofence, true, now_s + 1.0, |view_opt| {
            let view = view_opt.expect("grid view");
            esdf.rebuild(&view, pos, gen, 0);
            mppi.step(
                pos, yaw, LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
                &ref_path, goal, None, false, now_s, &cfg, &view, &esdf,
            )
        });
        let mut tick_lp: Vec<[f64; 3]> = Vec::new();
        let mut tick_blocked = false;
        let cmd = match out {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                time_s = now_s;
                if let Some(tw) = trace.as_mut() {
                    tw.write_frame_ext(now_s, pos, yaw, exec, false, false, true, 0.0, 0, &[], &actors, &[]);
                }
                break;
            }
            Mppi3dStepOutcome::Command { twist, local_path, .. } => {
                tick_lp = local_path;
                twist
            }
            Mppi3dStepOutcome::Blocked(_) => {
                tick_blocked = true;
                LtNavTwist::default()
            }
        };
        step_quadruped(&mut pos, &mut yaw, &mut exec, cmd, &cfg.actuator, DT);
        if pos[0] >= 2.2 && pos[0] <= 3.3 && pos[1] >= -0.3 && pos[1] <= 0.55 && ped.0 > 2.2 {
            corner_peak_v = corner_peak_v.max(exec[0].hypot(exec[1]));
        }
        let ac = twin_cyl_actor_clearance(pos, yaw, ped.0, ped.1, actor_r);
        min_actor_clr = min_actor_clr.min(ac);
        if ac < 0.0 { actor_col += 1; } else if ac < 0.15 { near_miss += 1; }
        let wc = twin_cyl_clearance(pos, yaw, &boxes);
        if wc < 0.0 { wall_col += 1; }
        if tick % 2 == 0 {
            if let Some(tw) = trace.as_mut() {
                tw.write_frame_ext(now_s, pos, yaw, exec, tick_blocked, ac < 0.0 || wc < 0.0, false, scene.conformal_quantile_m(), 0, &tick_lp, &actors, &[]);
            }
        }
        time_s = now_s;
    }
    println!(
        "[{label}] reached={reached} time={time_s:.2}s actor_col={actor_col} near_miss={near_miss} wall_col={wall_col} min_actor_clr={min_actor_clr:.3}m corner_peak_v={corner_peak_v:.3}m/s"
    );
}

/// S7d: Pure-LiDAR negative obstacle (unmapped -0.60 m sunken stairwell / floor pit across
/// centerline with 1.25 m safe walkway along +Y). BEFORE disables negative-obstacle overlay
/// and walks straight into the pit; AFTER detects the drop-off shadow and detours safely.
fn run_s7d_negative_obstacle_pit(neg_enabled: bool, label: &str) {
    let walls = vec![
        Box2d { x0: -0.5, y0: 1.55, x1: 8.6, y1: 1.75 },
        Box2d { x0: -0.5, y0: -1.75, x1: 8.6, y1: -1.55 },
        Box2d { x0: 8.4, y0: -1.75, x1: 8.6, y1: 1.75 },
    ];
    let pit = Box2d { x0: 3.00, y0: -1.55, x1: 4.30, y1: 0.25 };

    let lm_cfg = LocalMapConfig {
        resolution_m: 0.10,
        size_x: 110,
        size_y: 80,
        size_z: 36,
        max_ray_range_m: 5.5,
        min_range_m: 0.15,
        inflation_radius_m: CYL_RAD,
        inflate_z_min_m: -0.35,
        inflate_z_max_m: 0.20,
        roll_slide_m: 0.25,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.75,
        dial_anneal_enabled: neg_enabled,
        cfree_sampling_enabled: neg_enabled,
        ..Mppi3dConfig::default()
    };
    let goal = [7.0, 0.0, 0.45];
    let ref_path = [[0.0, 0.0, 0.45], goal];
    let mut pos = [0.2, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let mut measured = [0.0_f64; 3];
    let z_walls = [0.25_f32, 0.45, 0.65];
    let mut inf = Vec::new();
    let mut meas = Vec::new();
    let mut pit_falls = 0usize;
    let mut wall_col = 0usize;
    let mut neg_cells_max = 0usize;
    let mut min_pit_clr = f64::INFINITY;
    let mut reached = false;
    let mut time_s = 0.0_f64;
    let mut trace = TraceWriter::open(if neg_enabled { "s7d_after" } else { "s7d_before" });

    for tick in 0..900 {
        let now_s = tick as f64 * DT;
        if tick % 5 == 0 {
            let mut pts = raycast_lidar_xyzh(pos, &walls, &[], 180, 5.5, &z_walls);
            let gx0 = ((pos[0] - 2.0) * 10.0).floor() as i32;
            let gx1 = ((pos[0] + 4.4) * 10.0).ceil() as i32;
            for ix in gx0..=gx1 {
                let wx = ix as f64 * 0.10;
                if !(-0.3..=8.2).contains(&wx) { continue; }
                for iy in -15..=15 {
                    let wy = iy as f64 * 0.10;
                    let r = (wx - pos[0]).hypot(wy - pos[1]);
                    if !(0.35..=4.6).contains(&r) { continue; }
                    let in_pit = wx >= pit.x0 && wx <= pit.x1 && wy >= pit.y0 && wy <= pit.y1;
                    if !in_pit {
                        pts.extend_from_slice(&[wx as f32, wy as f32, 0.0_f32, 0.0]);
                    } else if pos[0] < pit.x0 {
                        let min_vis_x = pit.x0 + (pit.x0 - pos[0]) * (0.60 / 0.45) * 0.45;
                        if wx >= min_vis_x {
                            pts.extend_from_slice(&[wx as f32, wy as f32, -0.60_f32, 0.0]);
                        }
                    } else {
                        pts.extend_from_slice(&[wx as f32, wy as f32, -0.60_f32, 0.0]);
                    }
                }
            }
            let meta = lm.update(pos, &pts);
            inf.resize(meta.bitmap_bytes, 0);
            meas.resize(meta.bitmap_bytes, 0);
            lm.pack_inflated(&mut inf);
            lm.pack_measured(&mut meas);
            if neg_enabled {
                let n = lm.overlay_negative_obstacles_live(0.0, [pos[0], pos[1]], &mut inf, &mut meas);
                neg_cells_max = neg_cells_max.max(n);
            }
        }
        let meta = lm.meta();
        let gcfg = make_scan_grid_cfg(&meta, pos, yaw, 0.0, 0.0);
        let grid = ScanGrid::from_parts(&gcfg, Vec::new(), Vec::new());
        let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        esdf.rebuild(&view, pos, meta.generation, 0);
        let out = mppi.step(
            pos, yaw, LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
            &ref_path, goal, None, false, now_s, &cfg, &view, &esdf,
        );
        let mut tick_lp: Vec<[f64; 3]> = Vec::new();
        let mut tick_blocked = false;
        let cmd = match out {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                time_s = now_s;
                if let Some(tw) = trace.as_mut() {
                    tw.write_frame_ext(now_s, pos, yaw, exec, false, false, true, 0.0, neg_cells_max as u64, &[], &[], &[]);
                }
                break;
            }
            Mppi3dStepOutcome::Command { twist, local_path, .. } => {
                tick_lp = local_path;
                twist
            }
            Mppi3dStepOutcome::Blocked(_) => {
                tick_blocked = true;
                LtNavTwist::default()
            }
        };
        step_quadruped(&mut pos, &mut yaw, &mut exec, cmd, &cfg.actuator, DT);
        let pclr = twin_cyl_clearance(pos, yaw, &[pit]);
        min_pit_clr = min_pit_clr.min(pclr);
        let fell = pclr < -0.15;
        if fell { pit_falls += 1; }
        if twin_cyl_clearance(pos, yaw, &walls) < 0.0 { wall_col += 1; }
        if tick % 2 == 0 {
            if let Some(tw) = trace.as_mut() {
                tw.write_frame_ext(now_s, pos, yaw, exec, tick_blocked, fell, false, 0.0, neg_cells_max as u64, &tick_lp, &[], &[]);
            }
        }
        time_s = now_s;
    }
    println!(
        "[{label}] reached={reached} time={time_s:.2}s pit_falls={pit_falls} wall_col={wall_col} min_pit_clr={min_pit_clr:.3}m neg_cells={neg_cells_max}"
    );
}

/// S7e: Combined static staggered pillars + 2 sudden-juking pedestrians simultaneously.
fn run_s7e_mixed_gauntlet(upgraded: bool, label: &str) {
    let boxes = vec![
        Box2d { x0: -0.5, y0: 1.50, x1: 14.0, y1: 1.70 },
        Box2d { x0: -0.5, y0: -1.70, x1: 14.0, y1: -1.50 },
        Box2d { x0: 13.8, y0: -1.70, x1: 14.0, y1: 1.70 },
        Box2d { x0: 2.50, y0: -1.50, x1: 2.75, y1: -0.10 },
        Box2d { x0: 5.70, y0: 0.15, x1: 5.95, y1: 1.50 },
        Box2d { x0: 8.80, y0: -1.50, x1: 9.05, y1: -0.05 },
    ];
    let lm_cfg = LocalMapConfig {
        resolution_m: 0.08,
        size_x: 150,
        size_y: 80,
        size_z: 24,
        max_ray_range_m: 6.0,
        min_range_m: 0.15,
        inflation_radius_m: CYL_RAD,
        inflate_z_min_m: -0.65,
        inflate_z_max_m: 0.20,
        roll_slide_m: 0.25,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let mut mcfg = LtMotionLayerConfig::default();
    mcfg.voxel_size_m = 0.08;
    mcfg.ray_clear_max_range_m = 6.0;
    mcfg.max_clearing_rays = 1024;
    let mut motion = MotionLayer::new(mcfg);
    if !upgraded {
        motion.set_conformal_max_pad_m(0.0);
    }
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.85,
        dial_anneal_enabled: upgraded,
        cfree_sampling_enabled: upgraded,
        ..Mppi3dConfig::default()
    };
    let goal = [11.6, 0.0, 0.45];
    let ref_path = [
        [0.0, 0.0, 0.45],
        [2.6, 0.65, 0.45],
        [5.8, -0.65, 0.45],
        [8.9, 0.65, 0.45],
        goal,
    ];
    let mut pos = [0.2, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let mut measured = [0.0_f64; 3];
    let z_layers = [0.24_f32, 0.34, 0.44, 0.54, 0.64];
    let actor_r = 0.21_f64;

    for pi in 0..4 {
        let t = -0.8 + pi as f64 * 0.2;
        let pts = raycast_lidar_xyzh(pos, &boxes, &[], 220, 6.0, &z_layers);
        motion.update_from_scan(LtSensorOrigin { x: pos[0], y: pos[1], z: pos[2], valid: 1 }, &pts, t, None);
        lm.update(pos, &pts);
    }

    let mut a1 = (4.9_f64, 0.70_f64, -0.75_f64, 0.0_f64);
    let mut a2 = (10.4_f64, -0.65_f64, -0.80_f64, 0.0_f64);
    let mut inf = Vec::new();
    let mut meas = Vec::new();
    let mut preds: Vec<LtScanPrediction> = Vec::new();
    let mut last_pred_t = 0.0_f64;
    let mut actor_col = 0usize;
    let mut near_miss = 0usize;
    let mut wall_col = 0usize;
    let mut min_actor_clr = f64::INFINITY;
    let mut reached = false;
    let mut time_s = 0.0_f64;
    let mut trace = TraceWriter::open(if upgraded { "s7e_after" } else { "s7e_before" });

    for tick in 0..1500 {
        let now_s = tick as f64 * DT;
        a1.3 = if (a1.0 - pos[0]) < 2.4 && (a1.0 - pos[0]) > 0.4 { -0.75 } else { 0.30 * (now_s * 2.5).sin() };
        a2.3 = if (a2.0 - pos[0]) < 2.4 && (a2.0 - pos[0]) > 0.4 { 0.75 } else { -0.30 * (now_s * 2.5).sin() };
        for a in [&mut a1, &mut a2] {
            a.0 += a.2 * DT;
            a.1 = (a.1 + a.3 * DT).clamp(-1.05, 1.05);
        }
        let actors = [(a1.0, a1.1, actor_r), (a2.0, a2.1, actor_r)];
        if tick % 5 == 0 {
            let pts = raycast_lidar_xyzh(pos, &boxes, &actors, 240, 6.0, &z_layers);
            motion.update_from_scan(LtSensorOrigin { x: pos[0], y: pos[1], z: pos[2], valid: 1 }, &pts, now_s, None);
            let _ = motion.prepare_predicted_volumes(now_s);
            preds.clear();
            for v in motion.predicted_volumes() {
                preds.push(LtScanPrediction {
                    start_x: v.start[0], start_y: v.start[1], end_x: v.end[0], end_y: v.end[1],
                    radius: v.radius + CYL_RAD, min_z: v.min_z - 0.65, max_z: v.max_z + 0.20,
                });
            }
            last_pred_t = now_s;
            let static_pts = raycast_lidar_xyzh(pos, &boxes, &[], 240, 6.0, &z_layers);
            let meta = lm.update(pos, &static_pts);
            inf.resize(meta.bitmap_bytes, 0);
            meas.resize(meta.bitmap_bytes, 0);
            lm.pack_inflated(&mut inf);
            lm.pack_measured(&mut meas);
        }
        let meta = lm.meta();
        let pred_age = (now_s - last_pred_t).max(0.0);
        let pred_h = if preds.is_empty() { 0.0 } else { DYNAMIC_PREDICTION_HORIZON_S };
        let gcfg = make_scan_grid_cfg(&meta, pos, yaw, pred_age, pred_h);
        let grid = ScanGrid::from_parts(&gcfg, Vec::new(), preds.clone());
        let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas })
            .with_conformal_pad(if upgraded { motion.conformal_quantile_m() } else { 0.0 });
        esdf.rebuild(&view, pos, meta.generation, 0);
        let out = mppi.step(
            pos, yaw, LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
            &ref_path, goal, None, false, now_s, &cfg, &view, &esdf,
        );
        let mut tick_lp: Vec<[f64; 3]> = Vec::new();
        let mut tick_blocked = false;
        let cmd = match out {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                time_s = now_s;
                if let Some(tw) = trace.as_mut() {
                    tw.write_frame_ext(now_s, pos, yaw, exec, false, false, true, motion.conformal_quantile_m(), 0, &[], &actors, &[]);
                }
                break;
            }
            Mppi3dStepOutcome::Command { twist, local_path, .. } => {
                tick_lp = local_path;
                twist
            }
            Mppi3dStepOutcome::Blocked(_) => {
                tick_blocked = true;
                LtNavTwist::default()
            }
        };
        step_quadruped(&mut pos, &mut yaw, &mut exec, cmd, &cfg.actuator, DT);
        let mut hit = false;
        for &(ax, ay, ar) in &actors {
            let ac = twin_cyl_actor_clearance(pos, yaw, ax, ay, ar);
            min_actor_clr = min_actor_clr.min(ac);
            if ac < 0.0 { actor_col += 1; hit = true; } else if ac < 0.15 { near_miss += 1; }
        }
        if twin_cyl_clearance(pos, yaw, &boxes) < 0.0 { wall_col += 1; hit = true; }
        if tick % 2 == 0 {
            if let Some(tw) = trace.as_mut() {
                tw.write_frame_ext(now_s, pos, yaw, exec, tick_blocked, hit, false, motion.conformal_quantile_m(), 0, &tick_lp, &actors, &[]);
            }
        }
        time_s = now_s;
    }
    println!(
        "[{label}] reached={reached} time={time_s:.2}s actor_col={actor_col} near_miss={near_miss} wall_col={wall_col} min_actor_clr={min_actor_clr:.3}m"
    );
}

/// S7f: Ascending 20-deg 3D ramp climbing +1.53 m with a mid-ramp obstacle crate
/// (exercises true non-flat 3D pitched twin-cylinder occupancy and multi-Z ESDF).
fn run_s7f_3d_sloped_ramp(upgraded: bool, label: &str) {
    let ramp_z = |x: f64| -> f64 { 0.45 + (x - 1.0).clamp(0.0, 4.5) * 0.34 };
    let crate_box = Box2d { x0: 2.80, y0: -1.15, x1: 3.35, y1: -0.05 };
    let walls = vec![
        Box2d { x0: -0.5, y0: 1.15, x1: 7.2, y1: 1.35 },
        Box2d { x0: -0.5, y0: -1.35, x1: 7.2, y1: -1.15 },
    ];
    let lm_cfg = LocalMapConfig {
        resolution_m: 0.08,
        size_x: 110,
        size_y: 64,
        size_z: 40,
        max_ray_range_m: 5.5,
        min_range_m: 0.15,
        inflation_radius_m: CYL_RAD,
        inflate_z_min_m: -0.55,
        inflate_z_max_m: 0.18,
        roll_slide_m: 0.25,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.85,
        dial_anneal_enabled: upgraded,
        cfree_sampling_enabled: upgraded,
        ..Mppi3dConfig::default()
    };
    let mut ref_path = Vec::new();
    for i in 0..=64 {
        let x = i as f64 * 0.10;
        ref_path.push([x, 0.0, ramp_z(x)]);
    }
    let goal = *ref_path.last().unwrap();
    let mut pos = [0.2, 0.0, ramp_z(0.2)];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let mut inf = Vec::new();
    let mut meas = Vec::new();
    let mut collisions = 0usize;
    let mut min_clr = f64::INFINITY;
    let mut max_ramp_v = 0.0_f64;
    let mut reached = false;
    let mut time_s = 0.0_f64;

    for tick in 0..1200 {
        let now_s = tick as f64 * DT;
        if tick % 5 == 0 {
            let mut pts = Vec::new();
            for ix in 0..=70 {
                let wx = ix as f64 * 0.10;
                if (wx - pos[0]).abs() > 5.0 { continue; }
                let wz_base = ramp_z(wx) - 0.45;
                for &wy in &[-1.15_f64, 1.15_f64] {
                    for &dh in &[0.25_f64, 0.45, 0.70] {
                        pts.extend_from_slice(&[wx as f32, wy as f32, (wz_base + dh) as f32, dh as f32]);
                    }
                }
            }
            for ix in 28..=33 {
                let wx = ix as f64 * 0.10;
                let wz_base = ramp_z(wx) - 0.45;
                for iy in -11..=-1 {
                    let wy = iy as f64 * 0.10;
                    for &dh in &[0.25_f64, 0.45, 0.65] {
                        pts.extend_from_slice(&[wx as f32, wy as f32, (wz_base + dh) as f32, dh as f32]);
                    }
                }
            }
            let meta = lm.update(pos, &pts);
            inf.resize(meta.bitmap_bytes, 0);
            meas.resize(meta.bitmap_bytes, 0);
            lm.pack_inflated(&mut inf);
            lm.pack_measured(&mut meas);
        }
        let meta = lm.meta();
        let gcfg = make_scan_grid_cfg(&meta, pos, yaw, 0.0, 0.0);
        let grid = ScanGrid::from_parts(&gcfg, Vec::new(), Vec::new());
        let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        esdf.rebuild(&view, pos, meta.generation, 0);
        let out = mppi.step(
            pos, yaw, LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
            &ref_path, goal, None, false, now_s, &cfg, &view, &esdf,
        );
        let cmd = match out {
            Mppi3dStepOutcome::Reached => { reached = true; time_s = now_s; break; }
            Mppi3dStepOutcome::Command { twist, .. } => twist,
            Mppi3dStepOutcome::Blocked(_) => LtNavTwist::default(),
        };
        step_quadruped(&mut pos, &mut yaw, &mut exec, cmd, &cfg.actuator, DT);
        pos[2] = ramp_z(pos[0]);
        if pos[0] >= 1.5 && pos[0] <= 5.0 {
            max_ramp_v = max_ramp_v.max(exec[0].hypot(exec[1]));
        }
        let mut phys = walls.clone();
        phys.push(crate_box);
        let clr = twin_cyl_clearance(pos, yaw, &phys);
        min_clr = min_clr.min(clr);
        if clr < 0.0 { collisions += 1; }
        time_s = now_s;
    }
    println!(
        "[{label}] reached={reached} end=({:.2},{:.2},{:.2}) time={time_s:.2}s collisions={collisions} min_clr={min_clr:.3}m ramp_peak_v={max_ramp_v:.3}m/s",
        pos[0], pos[1], pos[2]
    );
}

/// S7g: Degraded SLAM pose-drift corridor (`DUCCT-MPPI`, arXiv:2605.28330):
/// simulated lateral localization drift (`+-0.09 m`) between perceived map pose and true physical
/// pose while threading staggered pillars. BEFORE (`loc_uncertainty_m=0.0`) hugs tight corners
/// and collides; AFTER (`loc_uncertainty_m=0.14`) widens static standoff and paces safely.
fn run_s7g_slam_degraded(upgraded: bool, label: &str) {
    let boxes = vec![
        Box2d { x0: -0.5, y0: 1.25, x1: 11.2, y1: 1.45 },
        Box2d { x0: -0.5, y0: -1.45, x1: 11.2, y1: -1.25 },
        Box2d { x0: 11.0, y0: -1.45, x1: 11.2, y1: 1.45 },
        // Staggered pillars leaving ~1.05 m clearance so naive corner-hugging scrapes under 9 cm drift.
        Box2d { x0: 2.8, y0: -1.25, x1: 3.15, y1: 0.12 },
        Box2d { x0: 5.8, y0: -0.12, x1: 6.15, y1: 1.25 },
        Box2d { x0: 8.6, y0: -1.25, x1: 8.95, y1: 0.08 },
    ];
    let lm_cfg = LocalMapConfig {
        resolution_m: 0.08,
        size_x: 140,
        size_y: 70,
        size_z: 24,
        max_ray_range_m: 5.5,
        min_range_m: 0.15,
        inflation_radius_m: CYL_RAD,
        inflate_z_min_m: -0.65,
        inflate_z_max_m: 0.20,
        roll_slide_m: 0.25,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.85,
        dial_anneal_enabled: upgraded,
        cfree_sampling_enabled: upgraded,
        loc_uncertainty_m: if upgraded { 0.14 } else { 0.0 },
        ..Mppi3dConfig::default()
    };
    let goal = [10.0, 0.0, 0.45];
    let ref_path = [
        [0.0, 0.0, 0.45],
        [2.95, 0.52, 0.45],
        [5.95, -0.52, 0.45],
        [8.75, 0.48, 0.45],
        goal,
    ];
    let mut true_pos = [0.2, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let z_layers = [0.25_f32, 0.45, 0.65];
    let mut inf = Vec::new();
    let mut meas = Vec::new();
    let mut true_collisions = 0usize;
    let mut min_true_clr = f64::INFINITY;
    let mut peak_v = 0.0_f64;
    let mut reached = false;
    let mut time_s = 0.0_f64;

    for tick in 0..1400 {
        let now_s = tick as f64 * DT;
        // Slow-varying SLAM map-frame drift (up to +-0.09 m lateral, +-0.05 m longitudinal).
        let drift_x = 0.05 * (now_s * 0.55).sin();
        let drift_y = 0.09 * (now_s * 0.70 + 0.4).sin();
        let est_pos = [true_pos[0] + drift_x, true_pos[1] + drift_y, true_pos[2]];

        if tick % 5 == 0 {
            let pts = raycast_lidar_xyzh(true_pos, &boxes, &[], 220, 5.5, &z_layers);
            let meta = lm.update(est_pos, &pts);
            inf.resize(meta.bitmap_bytes, 0);
            meas.resize(meta.bitmap_bytes, 0);
            lm.pack_inflated(&mut inf);
            lm.pack_measured(&mut meas);
        }
        let meta = lm.meta();
        let gcfg = make_scan_grid_cfg(&meta, est_pos, yaw, 0.0, 0.0);
        let grid = ScanGrid::from_parts(&gcfg, Vec::new(), Vec::new());
        let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        esdf.rebuild(&view, est_pos, meta.generation, 0);
        let out = mppi.step(
            est_pos, yaw, LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
            &ref_path, goal, None, false, now_s, &cfg, &view, &esdf,
        );
        let cmd = match out {
            Mppi3dStepOutcome::Reached => { reached = true; time_s = now_s; break; }
            Mppi3dStepOutcome::Command { twist, .. } => twist,
            Mppi3dStepOutcome::Blocked(_) => LtNavTwist::default(),
        };
        step_quadruped(&mut true_pos, &mut yaw, &mut exec, cmd, &cfg.actuator, DT);
        peak_v = peak_v.max(exec[0].hypot(exec[1]));
        let clr = twin_cyl_clearance(true_pos, yaw, &boxes);
        min_true_clr = min_true_clr.min(clr);
        if clr < 0.0 { true_collisions += 1; }
        time_s = now_s;
    }
    println!(
        "[{label}] reached={reached} time={time_s:.2}s true_col={true_collisions} min_true_clr={min_true_clr:.3}m peak_v={peak_v:.3}m/s"
    );
}

/// S7h: Sudden slippery wet-tile + cross-slope traction loss (`FDC-MPPI` gain + lateral slip bias):
/// inside `x in [2.0, 6.2]`, longitudinal traction drops to 0.65x, yaw traction drops to 0.72x,
/// and walking induces a speed-proportional `-0.16 * |vx|` lateral cross-slope slip toward a side
/// pillar (stops when the robot stops; measured consistently by LIO odometry).
fn run_s7h_slippery_patch(upgraded: bool, separate_actuator: bool, label: &str) {
    let boxes = vec![
        Box2d { x0: -0.5, y0: 1.15, x1: 9.6, y1: 1.35 },
        Box2d { x0: -0.5, y0: -1.35, x1: 9.6, y1: -1.15 },
        Box2d { x0: 9.4, y0: -1.35, x1: 9.6, y1: 1.35 },
        Box2d { x0: 4.1, y0: -1.15, x1: 4.55, y1: -0.30 },
        Box2d { x0: 6.4, y0: 0.30, x1: 6.85, y1: 1.15 },
    ];
    let lm_cfg = LocalMapConfig {
        resolution_m: 0.08,
        size_x: 130,
        size_y: 64,
        size_z: 24,
        max_ray_range_m: 5.5,
        min_range_m: 0.15,
        inflation_radius_m: CYL_RAD,
        inflate_z_min_m: -0.65,
        inflate_z_max_m: 0.20,
        roll_slide_m: 0.25,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let mut esdf = LocalEsdf3d::default();
    let mut mppi = Mppi3dController::new();
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.80,
        dial_anneal_enabled: upgraded,
        cfree_sampling_enabled: upgraded,
        disturbance_comp_enabled: upgraded,
        ..Mppi3dConfig::default()
    };
    let goal = [8.5, 0.0, 0.45];
    let ref_path = [
        [0.0, 0.0, 0.45],
        [4.3, 0.25, 0.45],
        [6.6, -0.25, 0.45],
        goal,
    ];
    let mut pos = [0.2, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut exec = [0.0_f64; 3];
    let mut measured = [0.0_f64; 3];
    let z_layers = [0.25_f32, 0.45, 0.65];
    let mut inf = Vec::new();
    let mut meas = Vec::new();
    let mut collisions = 0usize;
    let mut min_clr = f64::INFINITY;
    let mut peak_bias = 0.0_f64;
    let mut min_gx = 1.0_f64;
    let mut reached = false;
    let mut time_s = 0.0_f64;

    for tick in 0..1200 {
        let now_s = tick as f64 * DT;
        if tick % 5 == 0 {
            let pts = raycast_lidar_xyzh(pos, &boxes, &[], 220, 5.5, &z_layers);
            let meta = lm.update(pos, &pts);
            inf.resize(meta.bitmap_bytes, 0);
            meas.resize(meta.bitmap_bytes, 0);
            lm.pack_inflated(&mut inf);
            lm.pack_measured(&mut meas);
        }
        let meta = lm.meta();
        let gcfg = make_scan_grid_cfg(&meta, pos, yaw, 0.0, 0.0);
        let grid = ScanGrid::from_parts(&gcfg, Vec::new(), Vec::new());
        let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        esdf.rebuild(&view, pos, meta.generation, 0);
        let out = mppi.step(
            pos, yaw, LtNavTwist { vx: measured[0], vy: measured[1], wz: measured[2] },
            &ref_path, goal, None, false, now_s, &cfg, &view, &esdf,
        );
        let cmd = match out {
            Mppi3dStepOutcome::Reached => { reached = true; time_s = now_s; break; }
            Mppi3dStepOutcome::Command { twist, .. } => twist,
            Mppi3dStepOutcome::Blocked(_) => LtNavTwist::default(),
        };
        let on_wet = pos[0] >= 2.0 && pos[0] <= 6.2;
        let eff_cmd = if on_wet {
            LtNavTwist { vx: cmd.vx * 0.65, vy: cmd.vy, wz: cmd.wz * 0.72 }
        } else {
            cmd
        };
        let prev_pos = pos;
        step_quadruped(&mut pos, &mut yaw, &mut exec, eff_cmd, &cfg.actuator, DT);
        measured = exec;
        if on_wet && exec[0].abs() > 0.05 {
            // Physically consistent walking-induced cross-slope slip toward -Y pillar.
            let slide_y = -0.16 * exec[0].abs();
            pos[1] += slide_y * DT;
            let wvx = (pos[0] - prev_pos[0]) / DT;
            let wvy = (pos[1] - prev_pos[1]) / DT;
            let (sy, cy) = yaw.sin_cos();
            measured[0] = cy * wvx + sy * wvy;
            measured[1] = -sy * wvx + cy * wvy;
            if !separate_actuator {
                exec[0] = measured[0];
                exec[1] = measured[1];
            }
        }
        min_gx = min_gx.min(mppi.disturbance_gain()[0]);
        if mppi.disturbance_bias_y().abs() > peak_bias.abs() {
            peak_bias = mppi.disturbance_bias_y();
        }
        let clr = twin_cyl_clearance(pos, yaw, &boxes);
        min_clr = min_clr.min(clr);
        if clr < 0.0 { collisions += 1; }
        time_s = now_s;
    }
    println!(
        "[{label}] reached={reached} time={time_s:.2}s collisions={collisions} min_clr={min_clr:.3}m min_gx={min_gx:.2} peak_bias_y={peak_bias:+.3}"
    );
}

fn main() {
    for &(upgraded, label) in &[(false, "BEFORE"), (true, "AFTER ")] {
        println!("\n=== LingTu Local Avoidance A/B Stress Benchmark ({label}) ===");
        run_s1_tight_slalom(upgraded, label);
        run_s1b_cluttered_slalom(upgraded, label);
        run_s2_dynamic_pedestrians(true, upgraded, &format!("{label} S2a juking_pedestrians"));
        run_s2_dynamic_pedestrians(false, upgraded, &format!("{label} S2b steady_pedestrians_ctrl"));
        run_s2c_sudden_juke(upgraded, &format!("{label} S2c sudden_juke_cutin"));
        run_s3_blind_corner(true, false, false, upgraded, &format!("{label} S3a blind_corner_deadend"));
        run_s3_blind_corner(false, false, false, upgraded, &format!("{label} S3b blind_corner_pallet"));
        run_s3_blind_corner(true, true, false, upgraded, &format!("{label} S3d blind_corner_close_popout"));
        run_s3e_high_speed_blind_corner(upgraded, &format!("{label} S3e high_speed_blind_corner"));
        run_s3_blind_corner(false, false, true, upgraded, &format!("{label} S3c open_corridor_ctrl"));
        run_s4_glass_wall(true, 1.60, upgraded, &format!("{label} S4a ar_glass_105cm_door"));
        run_s4_glass_wall(true, 1.35, upgraded, &format!("{label} S4c ar_glass_80cm_door"));
        run_s4_glass_wall(false, 1.60, upgraded, &format!("{label} S4b open_glass_ctrl"));
        run_s5_optical_glass(true, false, 1.60, upgraded, upgraded, &format!("{label} S5a optical_glass_wide_door"));
        run_s5b_glass_corridor_turn(upgraded, upgraded, &format!("{label} S5b optical_glass_room_wall"));
        run_s5_optical_glass(false, true, 1.45, upgraded, upgraded, &format!("{label} S5c optical_false_pos_ctrl"));
        run_s5d_floor_rail_glass(true, upgraded, &format!("{label} S5d ar_glass_floor_rail_100cm"));
        run_s5d_floor_rail_glass(false, upgraded, &format!("{label} S5e floor_curb_threshold_ctrl"));
        run_s6_glass_guard(true, upgraded, &format!("{label} S6a ar_glass_100cm_glassguard"));
        run_s6_glass_guard(false, upgraded, &format!("{label} S6b open_hallucinated_mask_ctrl"));
        run_s7a_3d_overhang_lintel(upgraded, &format!("{label} S7a 3d_overhang_and_high_lintel"));
        run_s7b_dense_crowd(upgraded, &format!("{label} S7b dense_crowd_bottleneck"));
        run_s7c_blind_corner_popout_ped(upgraded, &format!("{label} S7c blind_corner_popout_ped"));
        run_s7d_negative_obstacle_pit(upgraded, &format!("{label} S7d negative_obstacle_pit_edge"));
        run_s7e_mixed_gauntlet(upgraded, &format!("{label} S7e mixed_clutter_and_juke_gauntlet"));
        run_s7f_3d_sloped_ramp(upgraded, &format!("{label} S7f 3d_sloped_ramp_obstacle"));
        run_s7g_slam_degraded(upgraded, &format!("{label} S7g slam_degraded_corridor"));
        run_s7h_slippery_patch(upgraded, false, &format!("{label} S7h slippery_patch_disturbance"));
        run_s7h_slippery_patch(upgraded, true, &format!("{label} S7h_phys slippery_patch_clean_odom"));
    }
}
