//! Offline BARN route-selection A/B. The reference path is a suggestion only.
//! Both arms use the same 3D MPPI controller, sensor update, dynamics and scoring.
//! Run: cargo run --release -p lingtu_nav_ctrl --example barn_routes -- worlds.txt out [original|mirror|left|right|precise]
//! The input contains W <world> <reference time> <cylinder count>, then x y r in metres.

use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::f64::consts::PI;
use std::fs;
use std::io::Write;
use std::time::Instant;

use lingtu_nav_ctrl::control::LtNavTwist;
use lingtu_nav_ctrl::mppi_3d::{Mppi3dConfig, Mppi3dController, Mppi3dStepOutcome};
use lingtu_nav_ctrl::nav_gates::ActuatorModel;
use lingtu_nav_geom::scan_grid::{LtScanGridConfig, ScanBitmaps, ScanGrid};
use lingtu_nav_local::esdf_3d::{LocalEsdf3d, LocalEsdf3dConfig};
use lingtu_nav_local::local_map::{LocalMapConfig, LocalObstacleMap};

const HALF_L: f64 = 0.254;
const HALF_W: f64 = 0.215;
const CELL_M: f64 = 0.05;

fn turn_radius(half_length: f64, half_width: f64, resolution: f64) -> f64 {
    half_length.hypot(half_width) + resolution * std::f64::consts::FRAC_1_SQRT_2
}

#[inline]
fn wrap_angle(mut a: f64) -> f64 {
    while a > PI {
        a -= 2.0 * PI;
    }
    while a < -PI {
        a += 2.0 * PI;
    }
    a
}

// Accumulated laser endpoints only. This grid never supplies collision truth.
struct Costmap2d {
    min_x: f64,
    min_y: f64,
    res: f64,
    nx: usize,
    ny: usize,
    occ: Vec<u8>,
    dist_m: Vec<f32>,
    dirty: bool,
}

impl Costmap2d {
    fn new(min_x: f64, min_y: f64, max_x: f64, max_y: f64, res: f64) -> Self {
        let nx = ((max_x - min_x) / res).ceil() as usize + 2;
        let ny = ((max_y - min_y) / res).ceil() as usize + 2;
        let n = nx * ny;
        Self {
            min_x,
            min_y,
            res,
            nx,
            ny,
            occ: vec![0; n],
            dist_m: vec![10.0; n],
            dirty: false,
        }
    }

    #[inline]
    fn world_to_cell(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        let ix = ((x - self.min_x) / self.res).floor() as isize;
        let iy = ((y - self.min_y) / self.res).floor() as isize;
        if ix >= 0 && iy >= 0 && (ix as usize) < self.nx && (iy as usize) < self.ny {
            Some((ix as usize, iy as usize))
        } else {
            None
        }
    }

    fn mark_point(&mut self, x: f64, y: f64) {
        if let Some((ix, iy)) = self.world_to_cell(x, y) {
            let idx = iy * self.nx + ix;
            if self.occ[idx] == 0 {
                self.occ[idx] = 1;
                self.dirty = true;
            }
        }
    }

    /// Exact 2D Felzenszwalb-Huttenlocher squared EDT so distance/inflation queries are O(1).
    fn update_edt(&mut self) {
        if !self.dirty {
            return;
        }
        self.dirty = false;
        let nx = self.nx;
        let ny = self.ny;
        const INF: f32 = 1e12;
        let mut g = vec![INF; nx * ny];
        for y in 0..ny {
            let row = y * nx;
            for x in 0..nx {
                if self.occ[row + x] != 0 {
                    g[row + x] = 0.0;
                }
            }
        }
        let max_d = nx.max(ny);
        let mut v = vec![0usize; max_d];
        let mut z = vec![0.0_f32; max_d + 1];
        let mut f = vec![0.0_f32; max_d];

        let edt_1d = |f_in: &[f32], n: usize, out: &mut [f32], v: &mut [usize], z: &mut [f32]| {
            let mut first = None;
            for q in 0..n {
                if f_in[q] < INF * 0.5 {
                    first = Some(q);
                    break;
                }
            }
            let Some(q0) = first else {
                out[..n].fill(INF);
                return;
            };
            let mut k = 0usize;
            v[0] = q0;
            z[0] = f32::NEG_INFINITY;
            z[1] = f32::INFINITY;
            for q in (q0 + 1)..n {
                if f_in[q] >= INF * 0.5 {
                    continue;
                }
                loop {
                    let vk = v[k];
                    let s = ((f_in[q] + (q * q) as f32) - (f_in[vk] + (vk * vk) as f32))
                        / (2.0 * (q as f32 - vk as f32));
                    if s <= z[k] {
                        if k == 0 {
                            v[0] = q;
                            z[0] = f32::NEG_INFINITY;
                            z[1] = f32::INFINITY;
                            break;
                        }
                        k -= 1;
                    } else {
                        k += 1;
                        v[k] = q;
                        z[k] = s;
                        z[k + 1] = f32::INFINITY;
                        break;
                    }
                }
            }
            let mut kk = 0usize;
            for q in 0..n {
                while z[kk + 1] < q as f32 {
                    kk += 1;
                }
                let d = q as f32 - v[kk] as f32;
                out[q] = d * d + f_in[v[kk]];
            }
        };

        // Pass 1: along X
        let mut tmp = vec![0.0_f32; max_d];
        for y in 0..ny {
            let row = y * nx;
            f[..nx].copy_from_slice(&g[row..row + nx]);
            edt_1d(&f, nx, &mut tmp, &mut v, &mut z);
            g[row..row + nx].copy_from_slice(&tmp[..nx]);
        }
        // Pass 2: along Y
        let res_f = self.res as f32;
        for x in 0..nx {
            for y in 0..ny {
                f[y] = g[y * nx + x];
            }
            edt_1d(&f, ny, &mut tmp, &mut v, &mut z);
            for y in 0..ny {
                let d_sq = tmp[y];
                self.dist_m[y * nx + x] = if d_sq >= INF * 0.5 {
                    10.0
                } else {
                    d_sq.sqrt() * res_f
                };
            }
        }
    }

    #[inline]
    fn dist_at(&self, x: f64, y: f64) -> f64 {
        let Some((ix, iy)) = self.world_to_cell(x, y) else {
            return 0.0;
        };
        self.dist_m[iy * self.nx + ix] as f64
    }

    // Only the route proposal changes. Both passes share the measured map,
    // and neither replaces the controller's checks on the actual trajectory.
    fn reference(
        &self,
        start: [f64; 2],
        goal: [f64; 2],
        minimum: f64,
        preferred: Option<f64>,
    ) -> Option<(Vec<[f64; 3]>, f64)> {
        if let Some(r) = preferred {
            if let Some(path) = self.plan_astar(start, goal, r) {
                return Some((path, r));
            }
        }
        self.plan_astar(start, goal, minimum)
            .map(|path| (path, minimum))
    }

    fn plan_astar(&self, start: [f64; 2], goal: [f64; 2], inflate_r: f64) -> Option<Vec<[f64; 3]>> {
        let (sx, sy) = self.world_to_cell(start[0], start[1])?;
        let (gx, gy) = self.world_to_cell(goal[0], goal[1])?;
        let n = self.nx * self.ny;
        let mut g_score = vec![f32::INFINITY; n];
        let mut parent = vec![u32::MAX; n];
        #[derive(Copy, Clone)]
        struct Node {
            f: f32,
            idx: usize,
        }
        impl PartialEq for Node {
            fn eq(&self, other: &Self) -> bool {
                self.f == other.f
            }
        }
        impl Eq for Node {}
        impl Ord for Node {
            fn cmp(&self, other: &Self) -> Ordering {
                other.f.total_cmp(&self.f)
            }
        }
        impl PartialOrd for Node {
            fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
                Some(self.cmp(other))
            }
        }
        let s_idx = sy * self.nx + sx;
        let g_idx = gy * self.nx + gx;
        let mut heap = BinaryHeap::new();
        g_score[s_idx] = 0.0;
        heap.push(Node {
            f: ((gx as f32 - sx as f32).hypot(gy as f32 - sy as f32)),
            idx: s_idx,
        });
        // Keep the archived runner's diagonal price. A different rounding can
        // break ties in A* and change the reference path in both arms.
        #[expect(clippy::approx_constant)]
        const DIAGONAL: f32 = 1.4142;
        let dirs: [(isize, isize, f32); 8] = [
            (1, 0, 1.0),
            (-1, 0, 1.0),
            (0, 1, 1.0),
            (0, -1, 1.0),
            (1, 1, DIAGONAL),
            (1, -1, DIAGONAL),
            (-1, 1, DIAGONAL),
            (-1, -1, DIAGONAL),
        ];
        let hard_r = inflate_r as f32;
        let soft_r = (inflate_r + 0.30) as f32;
        let mut expanded = 0usize;
        while let Some(Node { f, idx }) = heap.pop() {
            if idx == g_idx {
                let mut rev = Vec::new();
                let mut cur = idx;
                while cur != u32::MAX as usize {
                    let cx = cur % self.nx;
                    let cy = cur / self.nx;
                    rev.push([
                        self.min_x + (cx as f64 + 0.5) * self.res,
                        self.min_y + (cy as f64 + 0.5) * self.res,
                        0.45,
                    ]);
                    if cur == s_idx {
                        break;
                    }
                    cur = parent[cur] as usize;
                }
                rev.reverse();
                // Subsample to ~0.15 m spacing cleanly
                let mut out = Vec::new();
                for (i, &p) in rev.iter().enumerate() {
                    if i == 0 || i + 1 == rev.len() || i % 3 == 0 {
                        out.push(p);
                    }
                }
                return Some(out);
            }
            expanded += 1;
            if expanded > 40_000 {
                break;
            }
            let x = idx % self.nx;
            let y = idx / self.nx;
            let h_cur = (gx as f32 - x as f32).hypot(gy as f32 - y as f32);
            if f > g_score[idx] + h_cur + 1e-3 {
                continue;
            }
            for &(dx, dy, step) in &dirs {
                let nx_i = x as isize + dx;
                let ny_i = y as isize + dy;
                if nx_i < 0 || ny_i < 0 || nx_i >= self.nx as isize || ny_i >= self.ny as isize {
                    continue;
                }
                let nidx = (ny_i as usize) * self.nx + (nx_i as usize);
                let d_obs = self.dist_m[nidx];
                if d_obs < hard_r && nidx != s_idx && nidx != g_idx {
                    // Allow stepping out of start margin if starting within inflation margin
                    if g_score[idx] > 4.0 {
                        continue;
                    }
                }
                let prox_pen = if d_obs < soft_r {
                    let u = ((soft_r - d_obs) / (soft_r - hard_r).max(0.05)).clamp(0.0, 2.0);
                    1.6 * u * u
                } else {
                    0.0
                };
                let ng = g_score[idx] + step + prox_pen;
                if ng < g_score[nidx] {
                    g_score[nidx] = ng;
                    parent[nidx] = idx as u32;
                    let h = (gx as f32 - nx_i as f32).hypot(gy as f32 - ny_i as f32);
                    heap.push(Node {
                        f: ng + h,
                        idx: nidx,
                    });
                }
            }
        }
        None
    }
}

struct BarnWorld {
    idx: usize,
    cyls: Vec<[f64; 3]>, // [x, y, r]
}

fn load_barn_worlds(path: &str) -> Vec<BarnWorld> {
    let text = fs::read_to_string(path).expect("failed to read barn_300_parsed.txt");
    let mut lines = text.lines();
    let mut worlds = Vec::with_capacity(300);
    while let Some(hdr) = lines.next() {
        let parts: Vec<&str> = hdr.split_whitespace().collect();
        if parts.len() != 4 || parts[0] != "W" {
            continue;
        }
        let idx: usize = parts[1].parse().unwrap();
        let n: usize = parts[3].parse().unwrap();
        let mut cyls = Vec::with_capacity(n);
        for _ in 0..n {
            let l = lines.next().unwrap();
            let p: Vec<f64> = l.split_whitespace().map(|s| s.parse().unwrap()).collect();
            cyls.push([p[0], p[1], p[2]]);
        }
        worlds.push(BarnWorld { idx, cyls });
    }
    worlds
}

/// Exact Clearpath Jackal physical oriented-rectangle (`0.508 x 0.430 m`) vs cylinder collision.
#[inline]
fn jackal_collides(pos: [f64; 2], yaw: f64, cyls: &[[f64; 3]]) -> bool {
    let (sy, cy) = yaw.sin_cos();
    for &[cx, cy_c, r] in cyls {
        let dx = cx - pos[0];
        let dy = cy_c - pos[1];
        if dx * dx + dy * dy > (0.34 + r) * (0.34 + r) {
            continue;
        }
        let lx = dx * cy + dy * sy;
        let ly = -dx * sy + dy * cy;
        let qx = (lx.abs() - HALF_L).max(0.0);
        let qy = (ly.abs() - HALF_W).max(0.0);
        if qx * qx + qy * qy < r * r {
            return true;
        }
    }
    false
}

/// Simulated Hokuyo UST-10LX 270-deg LiDAR (360 beams, 10 m max range, exact cylinder occlusion).
fn raycast_barn_lidar(pos: [f64; 2], yaw: f64, cyls: &[[f64; 3]], out_pts: &mut Vec<[f64; 2]>) {
    out_pts.clear();
    const N_BEAMS: usize = 360;
    const FOV: f64 = 1.5 * PI; // 270 deg
    const MAX_R: f64 = 10.0;
    // Pre-filter cylinders within 10.1 m
    let mut near: Vec<[f64; 3]> = Vec::with_capacity(96);
    for &c in cyls {
        let dx = c[0] - pos[0];
        let dy = c[1] - pos[1];
        if dx * dx + dy * dy <= (MAX_R + c[2]) * (MAX_R + c[2]) {
            near.push(c);
        }
    }
    for i in 0..N_BEAMS {
        let ang = yaw - 0.5 * FOV + FOV * (i as f64 / (N_BEAMS - 1) as f64);
        let (dy, dx) = ang.sin_cos();
        let mut best_t = MAX_R + 1.0;
        for &[cx, cy_c, r] in &near {
            let fx = pos[0] - cx;
            let fy = pos[1] - cy_c;
            let b = fx * dx + fy * dy;
            if b > 0.0 {
                continue;
            }
            let c_term = fx * fx + fy * fy - r * r;
            let disc = b * b - c_term;
            if disc >= 0.0 {
                let t = -b - disc.sqrt();
                if t > 0.05 && t < best_t {
                    best_t = t;
                }
            }
        }
        if best_t <= MAX_R {
            out_pts.push([pos[0] + best_t * dx, pos[1] + best_t * dy]);
        }
    }
}

struct Trial {
    idx: usize,
    result: char,
    time_s: f64,
    path_m: f64,
    blocked: u32,
    reason: &'static str,
    plans: u32,
    fallback: u32,
    plan_ms: f64,
    goal_m: f64,
    track: Vec<[f64; 4]>,
}

fn run_barn_world(
    world: &BarnWorld,
    holo: bool,
    prefer_turn: bool,
    shift_x: f64,
    arrival: f64,
) -> Trial {
    const DT: f64 = 0.05; // 20 Hz matching official BARN controller_frequency
    let start = [-2.25 + shift_x, 3.0];
    const GOAL: [f64; 2] = [-2.25, 13.0];
    const JACKAL_VMAX: f64 = 1.6;
    const JACKAL_WMAX: f64 = 2.0;
    const CYL_RAD: f64 = HALF_W;
    const CYL_OFF: f64 = 0.04;

    let mut pos = start;
    let mut yaw = 0.5 * PI;
    let mut vel = [0.0_f64, 0.0_f64, 0.0_f64]; // [vx, vy, wz]

    let mut map2d = Costmap2d::new(-4.8, -0.3, 0.3, 13.6, CELL_M);
    let mut scan_pts = Vec::with_capacity(360);

    // For LingTu production stack: real LocalObstacleMap + LocalEsdf3d + ScanGrid + Mppi3dController
    let lm_cfg = LocalMapConfig {
        resolution_m: CELL_M as _,
        size_x: 160,
        size_y: 160,
        size_z: 16,
        max_ray_range_m: 8.0,
        min_range_m: 0.12,
        inflation_radius_m: CYL_RAD,
        inflate_z_min_m: -0.50,
        inflate_z_max_m: 0.20,
        roll_slide_m: 0.25,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let mut esdf = LocalEsdf3d::new(LocalEsdf3dConfig {
        resolution_m: CELL_M as f32,
        size_x: 96,
        size_y: 96,
        size_z: 8,
        z_min_offset_m: -0.30,
    });
    let mut mppi = Mppi3dController::new();
    let lt_cfg = Mppi3dConfig {
        max_speed_mps: JACKAL_VMAX,
        min_speed_mps: 0.04,
        max_lateral_mps: if holo { 0.50 } else { 0.0 },
        max_accel_mps2: 3.5,
        max_yaw_rate_rad_s: JACKAL_WMAX,
        max_yaw_accel_rad_s2: 5.5,
        acceptance_radius_m: arrival.min(0.95),
        esdf_margin_m: 0.30,
        rect_half_extents: Some([HALF_L, HALF_W]),
        actuator: ActuatorModel {
            vx_deadband: 0.02,
            vy_deadband: if holo { 0.02 } else { 0.0 },
            vy_gain: if holo { 1.0 } else { 0.0 },
            wz_deadband: 0.04,
            tau_s: 0.05,
        },
        ..Mppi3dConfig::default()
    };
    let mut lt_inf = Vec::new();
    let mut lt_meas = Vec::new();
    let mut lt_xyzh = Vec::with_capacity(360 * 3 * 4);

    let mut ref_path: Vec<[f64; 3]> = vec![[start[0], start[1], 0.45], [GOAL[0], GOAL[1], 0.45]];
    let mut last_replan_s = -10.0_f64;
    const MIN_ROUTE_M: f64 = CYL_RAD + 0.03;
    let wide = turn_radius(HALF_L, HALF_W, map2d.res);
    let mut route_min = MIN_ROUTE_M;
    let (mut plans, mut fallback) = (0, 0);
    let mut planning_time = 0.0;
    let mut path_m = 0.0;
    let mut track = Vec::new();
    let mut t_s = 0.0_f64;
    let mut started = false;
    let mut start_s = 0.0_f64;
    let mut collided = false;
    let mut success = false;
    let mut blocked_n = 0u32;
    let mut blocked_last: &'static str = "";
    for step in 0..2100usize {
        t_s = step as f64 * DT;
        if step % 2 == 0 {
            track.push([t_s, pos[0], pos[1], yaw]);
        }
        if !started && (pos[0] - start[0]).hypot(pos[1] - start[1]) >= 0.10 {
            started = true;
            start_s = t_s;
        }
        let elapsed = if started { t_s - start_s } else { t_s };
        if (pos[0] - GOAL[0]).hypot(pos[1] - GOAL[1]) <= arrival {
            success = true;
            break;
        }
        if elapsed >= 100.0 {
            break;
        }

        // 1. Live raycasted Hokuyo UST-10LX LiDAR (20 Hz -> update map at 10 Hz like real scan)
        if step % 2 == 0 {
            raycast_barn_lidar(pos, yaw, &world.cyls, &mut scan_pts);
            for &[px, py] in &scan_pts {
                map2d.mark_point(px, py);
            }
            map2d.update_edt();

            {
                lt_xyzh.clear();
                for &[px, py] in &scan_pts {
                    for &z in &[0.25_f32, 0.45, 0.65] {
                        lt_xyzh.push(px as f32);
                        lt_xyzh.push(py as f32);
                        lt_xyzh.push(z);
                        lt_xyzh.push(z);
                    }
                }
                lm.update([pos[0], pos[1], 0.45], &lt_xyzh);
            }

            let path_blocked = ref_path.iter().any(|p| {
                let d_rob = (p[0] - pos[0]).hypot(p[1] - pos[1]);
                d_rob > 0.35 && map2d.dist_at(p[0], p[1]) < route_min
            });
            if step == 0 || (path_blocked && t_s - last_replan_s >= 0.25) {
                let clock = Instant::now();
                plans += 1;
                let plan = map2d.reference(pos, GOAL, MIN_ROUTE_M, prefer_turn.then_some(wide));
                planning_time += clock.elapsed().as_secs_f64();
                if let Some((p, used)) = plan {
                    route_min = used;
                    if prefer_turn && used < wide {
                        fallback += 1;
                    }
                    ref_path = p;
                    mppi.on_new_path();
                    last_replan_s = t_s;
                }
            }
        }
        let cmd = {
            let meta = lm.meta();
            lt_inf.resize(meta.bitmap_bytes, 0);
            lt_meas.resize(meta.bitmap_bytes, 0);
            lm.pack_inflated(&mut lt_inf);
            lm.pack_measured(&mut lt_meas);
            let grid_cfg = LtScanGridConfig {
                valid: 1,
                check_obstacle: 1,
                collision_valid: 1,
                allow_boundary_departure: 1,
                configured_resolution: meta.resolution_m,
                cylinder_offset: CYL_OFF,
                cylinder_radius: CYL_RAD,
                clearance_below: 0.20,
                clearance_above: 0.45,
                heading_align_threshold_rad: 0.90,
                max_departure_yaw_rate_rad_s: JACKAL_WMAX,
                heading_sweep_padding: 0.0,
                robot_yaw: yaw,
                robot_pos: [pos[0], pos[1], 0.45],
                prediction_age_s: 0.0,
                prediction_horizon_s: 0.0,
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
                no_go_boxes: std::ptr::null(),
                no_go_count: 0,
                predictions: std::ptr::null(),
                prediction_count: 0,
                body_headings: std::ptr::null(),
                body_headings_count: 0,
            };
            let grid = ScanGrid::from_parts(&grid_cfg, Vec::new(), Vec::new());
            let bits = ScanBitmaps {
                inflated: &lt_inf,
                measured: &lt_meas,
            };
            let view = grid.view(bits);
            esdf.update_if_needed_for_z_range(
                &view,
                [pos[0], pos[1], 0.45],
                0.45,
                0.45,
                meta.generation,
                0,
            );
            let measured = LtNavTwist {
                vx: vel[0],
                vy: vel[1],
                wz: vel[2],
            };
            match mppi.step(
                [pos[0], pos[1], 0.45],
                yaw,
                measured,
                &ref_path,
                [GOAL[0], GOAL[1], 0.45],
                None,
                false,
                t_s,
                &lt_cfg,
                &view,
                &esdf,
            ) {
                Mppi3dStepOutcome::Command { twist, .. } => twist,
                Mppi3dStepOutcome::Reached => {
                    success = true;
                    break;
                }
                Mppi3dStepOutcome::Blocked(reason) => {
                    blocked_n += 1;
                    blocked_last = reason;
                    // Respect controller safety stop; never blindly spin rectangular corners
                    // into obstacles when MPPI explicitly declares Blocked.
                    LtNavTwist::default()
                }
            }
        };

        // Acceleration-limited integration, with lateral motion disabled for diff drive.
        let cmd_v = cmd.vx.clamp(-0.5, JACKAL_VMAX);
        let cmd_vy = if holo { cmd.vy.clamp(-0.6, 0.6) } else { 0.0 };
        let cmd_w = cmd.wz.clamp(-JACKAL_WMAX, JACKAL_WMAX);
        let sub_dt = DT / 5.0;
        for _ in 0..5 {
            vel[0] += (cmd_v - vel[0]).clamp(-4.0 * sub_dt, 4.0 * sub_dt);
            vel[1] += (cmd_vy - vel[1]).clamp(-4.0 * sub_dt, 4.0 * sub_dt);
            vel[2] += (cmd_w - vel[2]).clamp(-6.0 * sub_dt, 6.0 * sub_dt);
            path_m += vel[0].hypot(vel[1]) * sub_dt;
            yaw = wrap_angle(yaw + vel[2] * sub_dt);
            let (sy, cy) = yaw.sin_cos();
            pos[0] += (vel[0] * cy - vel[1] * sy) * sub_dt;
            pos[1] += (vel[0] * sy + vel[1] * cy) * sub_dt;
            if jackal_collides(pos, yaw, &world.cyls) {
                collided = true;
                break;
            }
        }
        if collided {
            break;
        }
    }

    let time_s = if started { t_s - start_s } else { t_s };
    let goal_m = (pos[0] - GOAL[0]).hypot(pos[1] - GOAL[1]);
    assert!(!success || goal_m <= arrival);
    track.push([t_s, pos[0], pos[1], yaw]);
    Trial {
        idx: world.idx,
        result: if collided {
            'C'
        } else if success {
            'S'
        } else {
            'T'
        },
        time_s,
        path_m,
        blocked: blocked_n,
        reason: blocked_last,
        plans,
        fallback,
        plan_ms: planning_time * 1e3,
        goal_m,
        track,
    }
}

fn main() {
    let mut args = std::env::args().skip(1);
    let input = args.next().expect("worlds file");
    let output = args.next().expect("new results directory");
    let case = args.next().unwrap_or_else(|| "original".into());
    let mut worlds = load_barn_worlds(&input);
    assert_eq!(worlds.len(), 300);
    for (i, w) in worlds.iter().enumerate() {
        assert_eq!(w.idx, i);
    }
    // The extra precision run is separate from the historical one-metre comparison.
    let arrival = if case == "precise" { 0.20 } else { 1.0 };
    let shift = match case.as_str() {
        "original" | "precise" => 0.0,
        "left" => -CELL_M,
        "right" => CELL_M,
        "mirror" => {
            for w in &mut worlds {
                for c in &mut w.cyls {
                    c[0] = -4.5 - c[0];
                }
            }
            0.0
        }
        _ => panic!("unknown scenario {case}"),
    };
    fs::create_dir(&output).expect("use an unused output path");
    let mut rows =
        std::io::BufWriter::new(fs::File::create(format!("{output}/scores.csv")).unwrap());
    writeln!(rows,"case,mode,arm,world,result,elapsed_s,distance_m,goal_error_m,blocked_ticks,last_block,plans,fallbacks,planning_ms").unwrap();
    let mut tracks =
        std::io::BufWriter::new(fs::File::create(format!("{output}/tracks.csv")).unwrap());
    writeln!(tracks, "mode,arm,world,t,x,y,yaw").unwrap();
    let jobs = std::thread::available_parallelism().map_or(4, |n| n.get().min(6));
    for (mode, holo) in [("diff", false), ("holo", true)] {
        for (arm, prefer_turn) in [("baseline", false), ("turn", true)] {
            let mut results = Vec::new();
            std::thread::scope(|s| {
                let handles: Vec<_> = worlds
                    .chunks(worlds.len().div_ceil(jobs))
                    .map(|part| {
                        s.spawn(move || {
                            part.iter()
                                .map(|w| run_barn_world(w, holo, prefer_turn, shift, arrival))
                                .collect::<Vec<_>>()
                        })
                    })
                    .collect();
                for h in handles {
                    results.extend(h.join().unwrap());
                }
            });
            let mut totals = [0; 3];
            for r in results {
                totals[match r.result {
                    'S' => 0,
                    'C' => 1,
                    _ => 2,
                }] += 1;
                writeln!(
                    rows,
                    "{case},{mode},{arm},{},{},{:.2},{:.4},{:.4},{},{},{},{},{:.3}",
                    r.idx,
                    r.result,
                    r.time_s,
                    r.path_m,
                    r.goal_m,
                    r.blocked,
                    r.reason,
                    r.plans,
                    r.fallback,
                    r.plan_ms
                )
                .unwrap();
                for [t, x, y, yaw] in r.track {
                    writeln!(
                        tracks,
                        "{mode},{arm},{},{t:.2},{x:.5},{y:.5},{yaw:.5}",
                        r.idx
                    )
                    .unwrap();
                }
            }
            rows.flush().unwrap();
            println!(
                "{case} {mode} {arm}  ok={} collisions={} timeout={}",
                totals[0], totals[1], totals[2]
            );
        }
    }
}

#[test]
fn turn_cell_covers_corners() {
    let r = turn_radius(HALF_L, HALF_W, CELL_M);
    assert!((r - HALF_L.hypot(HALF_W) - CELL_M.hypot(CELL_M) / 2.0).abs() < 1e-12);
}

#[test]
fn narrow_door_fallback() {
    let mut map = Costmap2d::new(0., 0., 3., 2., CELL_M);
    let start = [0.35, 1.0];
    let goal = [2.65, 1.0];
    let wide = turn_radius(HALF_L, HALF_W, CELL_M);
    let minimum = HALF_W + 0.03;
    for i in 0..map.ny {
        let y = (i as f64 + 0.5) * CELL_M;
        if !(0.7..1.3).contains(&y) {
            map.mark_point(1.525, y);
        }
    }
    map.update_edt();
    let (route, used) = map.reference(start, goal, minimum, Some(wide)).unwrap();
    assert_eq!(used, minimum);
    assert!(route.len() > 2);
    for i in 14..26 {
        map.mark_point(1.525, (i as f64 + 0.5) * CELL_M);
    }
    map.update_edt();
    assert!(map.reference(start, goal, minimum, Some(wide)).is_none());
}
