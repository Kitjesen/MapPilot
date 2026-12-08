use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::f64::consts::PI;
use std::fs;
use std::path::Path;

use lingtu_mls_core::session::TemporaryOverlay;
use lingtu_mls_core::planner::LtMlsExternalBlockedRegion;
use lingtu_mls_core::{LtMlsPoint, LtMlsPose};
use lingtu_nav_core::control::{
    LtNavFinalEvalInput, LtNavFinalSafetyParams, LtNavTwist,
};
use lingtu_nav_core::nav_fsm::NavOverlay;
use lingtu_zenoh_bus::generated::{enums, messages as msg};

use crate::client::now_header;
use crate::traversability::RigidTransform;

use super::config::NavdConfig;

#[derive(Copy, Clone, Eq, PartialEq)]
struct GridNode {
    f_bits: u64,
    idx: usize,
}

impl Ord for GridNode {
    fn cmp(&self, other: &Self) -> Ordering {
        other.f_bits.cmp(&self.f_bits).then_with(|| self.idx.cmp(&other.idx))
    }
}

impl PartialOrd for GridNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

pub fn plan_execution_segment(
    grid: &msg::ExplorationExecutionGrid,
    start_xyz: [f64; 3],
    target_xy: [f64; 2],
    risk_stop: f64,
    max_distance_m: f64,
) -> Result<Vec<[f64; 3]>, String> {
    let w = grid.info.width as usize;
    let h = grid.info.height as usize;
    let res = grid.info.resolution as f64;
    if w == 0 || h == 0 || !res.is_finite() || res <= 0.0 || grid.occupancy.len() != w * h {
        return Err("invalid_execution_grid".to_owned());
    }
    let dist_direct = (target_xy[0] - start_xyz[0]).hypot(target_xy[1] - start_xyz[1]);
    if dist_direct > max_distance_m {
        return Err("segment_exceeds_max_distance".to_owned());
    }
    let ox = grid.info.origin.position.x;
    let oy = grid.info.origin.position.y;
    if !grid.terrain_risk_ready {
        return Err("terrain_risk_not_ready".to_owned());
    }
    // `terrain_cost` is encoded on the shared [0, 100] traversability risk scale.
    let risk_limit = (risk_stop.clamp(0.0, 1.0) * 100.0).round() as u8;
    let has_cost = grid.terrain_cost.len() == w * h;

    let world_to_cell = |wx: f64, wy: f64| -> Option<(usize, usize)> {
        let gx = ((wx - ox) / res).floor() as isize;
        let gy = ((wy - oy) / res).floor() as isize;
        if gx >= 0 && gy >= 0 && (gx as usize) < w && (gy as usize) < h {
            Some((gx as usize, gy as usize))
        } else {
            None
        }
    };
    let cell_to_world = |cx: usize, cy: usize| -> [f64; 3] {
        [
            ox + (cx as f64 + 0.5) * res,
            oy + (cy as f64 + 0.5) * res,
            start_xyz[2],
        ]
    };
    let is_traversable = |cx: usize, cy: usize| -> bool {
        let idx = cy * w + cx;
        let occ = grid.occupancy[idx];
        // ExplorationExecutionGrid: 0 = free, 100 = occupied, 255 = unknown.
        if occ != 0 {
            return false;
        }
        if has_cost && grid.terrain_cost[idx] >= risk_limit && risk_limit > 0 {
            return false;
        }
        true
    };
    let snap_free = |c: (usize, usize)| -> Option<(usize, usize)> {
        if is_traversable(c.0, c.1) {
            return Some(c);
        }
        for r in 1isize..=3 {
            for dy in -r..=r {
                for dx in -r..=r {
                    let nx = c.0 as isize + dx;
                    let ny = c.1 as isize + dy;
                    if nx >= 0 && ny >= 0 && (nx as usize) < w && (ny as usize) < h {
                        let nu = (nx as usize, ny as usize);
                        if is_traversable(nu.0, nu.1) {
                            return Some(nu);
                        }
                    }
                }
            }
        }
        None
    };

    let start_c = world_to_cell(start_xyz[0], start_xyz[1])
        .and_then(snap_free)
        .ok_or_else(|| "segment_start_not_traversable".to_owned())?;
    let goal_c = world_to_cell(target_xy[0], target_xy[1])
        .and_then(snap_free)
        .ok_or_else(|| "segment_target_not_traversable".to_owned())?;

    if start_c == goal_c {
        return Ok(vec![start_xyz, [target_xy[0], target_xy[1], start_xyz[2]]]);
    }

    let n = w * h;
    let start_idx = start_c.1 * w + start_c.0;
    let goal_idx = goal_c.1 * w + goal_c.0;
    let mut g_score = vec![f64::INFINITY; n];
    let mut came_from = vec![usize::MAX; n];
    let mut closed = vec![false; n];
    let mut open = BinaryHeap::new();

    g_score[start_idx] = 0.0;
    open.push(GridNode {
        f_bits: 0,
        idx: start_idx,
    });

    const DIRS: [(isize, isize, f64); 8] = [
        (1, 0, 1.0),
        (-1, 0, 1.0),
        (0, 1, 1.0),
        (0, -1, 1.0),
        (1, 1, std::f64::consts::SQRT_2),
        (1, -1, std::f64::consts::SQRT_2),
        (-1, 1, std::f64::consts::SQRT_2),
        (-1, -1, std::f64::consts::SQRT_2),
    ];

    let mut found = false;
    while let Some(GridNode { idx, .. }) = open.pop() {
        if idx == goal_idx {
            found = true;
            break;
        }
        if closed[idx] {
            continue;
        }
        closed[idx] = true;
        let cx = (idx % w) as isize;
        let cy = (idx / w) as isize;
        let g_cur = g_score[idx];

        for &(dx, dy, step_cost) in &DIRS {
            let nx = cx + dx;
            let ny = cy + dy;
            if nx < 0 || ny < 0 || (nx as usize) >= w || (ny as usize) >= h {
                continue;
            }
            let nux = nx as usize;
            let nuy = ny as usize;
            if !is_traversable(nux, nuy) {
                continue;
            }
            // Prevent diagonal corner-cutting across blocked orthogonal neighbors.
            if dx != 0 && dy != 0
                && (!is_traversable(cx as usize, nuy) || !is_traversable(nux, cy as usize))
            {
                continue;
            }
            let nidx = nuy * w + nux;
            if closed[nidx] {
                continue;
            }
            let risk_pen = if has_cost {
                (grid.terrain_cost[nidx].min(100) as f64 / 100.0) * 1.5
            } else {
                0.0
            };
            let cand = g_cur + step_cost * (1.0 + risk_pen);
            if cand < g_score[nidx] {
                g_score[nidx] = cand;
                came_from[nidx] = idx;
                let h_est =
                    (nux as f64 - goal_c.0 as f64).hypot(nuy as f64 - goal_c.1 as f64);
                open.push(GridNode {
                    f_bits: ((cand + h_est) * 1000.0) as u64,
                    idx: nidx,
                });
            }
        }
    }

    if !found {
        return Err("segment_no_path".to_owned());
    }

    let mut rev = Vec::new();
    let mut cur = goal_idx;
    while cur != usize::MAX {
        rev.push(cell_to_world(cur % w, cur / w));
        if cur == start_idx {
            break;
        }
        cur = came_from[cur];
    }
    rev.reverse();
    // Subsample densely spaced grid points to ~0.25 m waypoints while keeping start & exact target.
    let mut out = Vec::with_capacity(rev.len().min(64));
    out.push(start_xyz);
    let mut last = start_xyz;
    for pt in rev.iter().skip(1) {
        if (pt[0] - last[0]).hypot(pt[1] - last[1]) >= 0.25 {
            out.push(*pt);
            last = *pt;
        }
    }
    let exact_goal = [target_xy[0], target_xy[1], start_xyz[2]];
    if out
        .last()
        .is_none_or(|p| (p[0] - exact_goal[0]).hypot(p[1] - exact_goal[1]) > 0.05)
    {
        out.push(exact_goal);
    }
    Ok(out)
}

// ============================================================================
// Pure-Pursuit + Heading-Align Path Tracker
// ============================================================================

#[derive(Clone, Debug)]
pub enum TrackOutcome {
    Follow { twist: LtNavTwist, progress: f32 },
    Reached,
}

#[derive(Clone, Debug, Default)]
pub struct PathTracker {
    pub waypoints: Vec<[f64; 3]>,
    pub cursor: usize,
    pub acceptance_radius_m: f64,
    pub height_tolerance_m: f64,
    pub goal_yaw: Option<f64>,
    pub align_terminal_yaw: bool,
    pub yaw_tolerance_rad: f64,
    pub aligning_heading: bool,
    pub last_heading_error_rad: f64,
    pub total_length_m: f64,
}

impl PathTracker {
    pub fn set_path(
        &mut self,
        waypoints: Vec<[f64; 3]>,
        acceptance_radius_m: f64,
        height_tolerance_m: f64,
    ) {
        self.set_path_with_yaw(waypoints, acceptance_radius_m, height_tolerance_m, None, false);
    }

    pub fn set_path_with_yaw(
        &mut self,
        waypoints: Vec<[f64; 3]>,
        acceptance_radius_m: f64,
        height_tolerance_m: f64,
        goal_yaw: Option<f64>,
        align_terminal_yaw: bool,
    ) {
        let mut total = 0.0;
        for w in waypoints.windows(2) {
            total += (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
        }
        self.waypoints = waypoints;
        self.cursor = 0;
        self.acceptance_radius_m = acceptance_radius_m.max(0.05);
        self.height_tolerance_m = height_tolerance_m.max(0.2);
        self.goal_yaw = goal_yaw.filter(|y| y.is_finite());
        self.align_terminal_yaw = align_terminal_yaw && self.goal_yaw.is_some();
        self.yaw_tolerance_rad = 0.15;
        self.aligning_heading = false;
        self.last_heading_error_rad = 0.0;
        self.total_length_m = total;
    }

    pub fn clear(&mut self) {
        self.waypoints.clear();
        self.cursor = 0;
        self.goal_yaw = None;
        self.align_terminal_yaw = false;
        self.aligning_heading = false;
        self.last_heading_error_rad = 0.0;
        self.total_length_m = 0.0;
    }

    pub fn has_path(&self) -> bool {
        !self.waypoints.is_empty()
    }

    pub fn waypoints_flat_xyz(&self) -> Vec<f64> {
        let mut flat = Vec::with_capacity(self.waypoints.len() * 3);
        for p in &self.waypoints {
            flat.push(p[0]);
            flat.push(p[1]);
            flat.push(p[2]);
        }
        flat
    }

    /// Monotonically advance `cursor` to the closest upcoming polyline segment in XY.
    pub fn project_cursor(&mut self, pose_pos: [f64; 3], waypoint_reached_m: f64) -> [f64; 3] {
        if self.waypoints.len() <= 1 {
            return pose_pos;
        }
        let start_seg = self.cursor.saturating_sub(1);
        let mut best_seg = start_seg.min(self.waypoints.len() - 2);
        let mut best_proj = pose_pos;
        let mut best_d_sq = f64::INFINITY;
        for i in start_seg..(self.waypoints.len() - 1) {
            let a = self.waypoints[i];
            let b = self.waypoints[i + 1];
            let abx = b[0] - a[0];
            let aby = b[1] - a[1];
            let len_sq = abx * abx + aby * aby;
            let t = if len_sq > 1e-12 {
                (((pose_pos[0] - a[0]) * abx + (pose_pos[1] - a[1]) * aby) / len_sq)
                    .clamp(0.0, 1.0)
            } else {
                0.0
            };
            let cand = [
                a[0] + t * abx,
                a[1] + t * aby,
                a[2] + t * (b[2] - a[2]),
            ];
            let d_sq = (cand[0] - pose_pos[0]).powi(2) + (cand[1] - pose_pos[1]).powi(2);
            if d_sq < best_d_sq - 1e-9 {
                best_d_sq = d_sq;
                best_seg = i;
                best_proj = cand;
            }
        }
        self.cursor = self.cursor.max((best_seg + 1).min(self.waypoints.len() - 1));
        while self.cursor + 1 < self.waypoints.len() {
            let wp = self.waypoints[self.cursor];
            let d = (wp[0] - pose_pos[0]).hypot(wp[1] - pose_pos[1]);
            if d <= waypoint_reached_m.max(0.2) {
                self.cursor += 1;
            } else {
                break;
            }
        }
        best_proj
    }

    pub fn step(
        &mut self,
        pose_pos: [f64; 3],
        pose_yaw: f64,
        cfg: &NavdConfig,
        speed_limit: Option<f64>,
    ) -> TrackOutcome {
        let Some(&goal) = self.waypoints.last() else {
            return TrackOutcome::Reached;
        };
        let d_goal_xy = (goal[0] - pose_pos[0]).hypot(goal[1] - pose_pos[1]);
        let d_goal_z = (goal[2] - pose_pos[2]).abs();
        let wmax = cfg.max_yaw_rate_rad_s;
        if d_goal_xy <= self.acceptance_radius_m && d_goal_z <= self.height_tolerance_m {
            if self.align_terminal_yaw {
                if let Some(target_yaw) = self.goal_yaw {
                    let err = normalize_angle(target_yaw - pose_yaw);
                    self.last_heading_error_rad = err;
                    if err.abs() > self.yaw_tolerance_rad {
                        self.aligning_heading = true;
                        let floor = 0.25_f64.min(wmax);
                        let mag = (1.8 * err.abs()).clamp(floor, wmax);
                        let wz = mag.copysign(err);
                        return TrackOutcome::Follow {
                            twist: LtNavTwist {
                                vx: 0.0,
                                vy: 0.0,
                                wz,
                            },
                            progress: 0.99,
                        };
                    }
                }
            }
            self.aligning_heading = false;
            self.last_heading_error_rad = 0.0;
            return TrackOutcome::Reached;
        }

        let proj = self.project_cursor(pose_pos, cfg.waypoint_reached_m);

        // Select lookahead target along remaining polyline.
        let mut target = goal;
        let mut accum = 0.0;
        let mut prev = proj;
        for &wp in &self.waypoints[self.cursor..] {
            let seg = (wp[0] - prev[0]).hypot(wp[1] - prev[1]);
            if accum + seg >= cfg.lookahead_m && seg > 1e-6 {
                let frac = ((cfg.lookahead_m - accum) / seg).clamp(0.0, 1.0);
                target = [
                    prev[0] + frac * (wp[0] - prev[0]),
                    prev[1] + frac * (wp[1] - prev[1]),
                    prev[2] + frac * (wp[2] - prev[2]),
                ];
                break;
            }
            accum += seg;
            prev = wp;
            target = wp;
        }

        let dx = target[0] - pose_pos[0];
        let dy = target[1] - pose_pos[1];
        let desired_yaw = dy.atan2(dx);
        let err = normalize_angle(desired_yaw - pose_yaw);
        self.last_heading_error_rad = err;

        if err.abs() > cfg.heading_align_enter_rad {
            self.aligning_heading = true;
        } else if err.abs() < cfg.heading_align_exit_rad {
            self.aligning_heading = false;
        }

        let vmax = speed_limit
            .filter(|v| v.is_finite() && *v > 0.0)
            .map(|v| v.min(cfg.max_speed_mps))
            .unwrap_or(cfg.max_speed_mps);

        let twist = if self.aligning_heading {
            LtNavTwist {
                vx: 0.0,
                vy: 0.0,
                wz: (2.0 * err).clamp(-wmax, wmax),
            }
        } else {
            let decel_speed = (2.0 * cfg.max_accel_mps2 * d_goal_xy).sqrt();
            let heading_scale = err.cos().clamp(0.15, 1.0);
            let mut vx = (vmax * heading_scale).min(decel_speed);
            if d_goal_xy > self.acceptance_radius_m {
                vx = vx.max(cfg.min_speed_mps.min(vmax));
            }
            let wz = (1.8 * err).clamp(-wmax, wmax);
            LtNavTwist { vx, vy: 0.0, wz }
        };

        let progress = if self.total_length_m > 1e-3 {
            (1.0 - d_goal_xy / self.total_length_m).clamp(0.0, 1.0) as f32
        } else {
            0.0
        };
        TrackOutcome::Follow { twist, progress }
    }
}

// ============================================================================
// Shared Geometry & Latch Helpers
// ============================================================================

#[inline]
pub fn normalize_angle(mut a: f64) -> f64 {
    while a > PI {
        a -= 2.0 * PI;
    }
    while a < -PI {
        a += 2.0 * PI;
    }
    a
}

pub use lingtu_nav_client::client::{now_boottime_ns, read_host_boot_id, yaw_from_quat};

#[inline]
pub fn twist_to_msg(t: LtNavTwist) -> msg::Twist {
    msg::Twist {
        linear: msg::Vector3 {
            x: t.vx,
            y: t.vy,
            z: 0.0,
        },
        angular: msg::Vector3 {
            x: 0.0,
            y: 0.0,
            z: t.wz,
        },
    }
}

pub fn build_path_msg(points: &[[f64; 3]], frame_id: &str) -> msg::Path {
    let header = now_header(frame_id);
    let poses = points
        .iter()
        .map(|p| msg::PoseStamped {
            header: header.clone(),
            pose: msg::Pose {
                position: msg::Point {
                    x: p[0],
                    y: p[1],
                    z: p[2],
                },
                orientation: msg::Quaternion {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                    w: 1.0,
                },
            },
        })
        .collect();
    msg::Path { header, poses }
}

pub fn load_estop_latch(path: Option<&Path>) -> bool {
    let Some(p) = path else {
        return false;
    };
    p.exists()
}

pub fn save_estop_latch(path: Option<&Path>, active: bool) {
    let Some(p) = path else {
        return;
    };
    if active {
        if let Some(parent) = p.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let _ = fs::write(p, "estop=1\n");
    } else if p.exists() {
        let _ = fs::remove_file(p);
    }
}

pub fn build_final_eval_input(
    cfg: &NavdConfig,
    control_mode: i32,
    has_route: bool,
    operator_takeover: bool,
    manual_mode: bool,
    has_no_go: bool,
    cmd: LtNavTwist,
    measured: LtNavTwist,
    measured_valid: bool,
    pose: Option<([f64; 3], f64)>,
    task_speed_limit: Option<f64>,
    recovery_escaping: bool,
) -> LtNavFinalEvalInput {
    let is_autonomy = control_mode == enums::NavigationControlMode::AUTONOMY;
    let is_teleop = !is_autonomy || operator_takeover;
    let base_safety = cfg.base_safety_config(is_teleop, task_speed_limit);
    let sm = cfg.smoother_config();
    let (pose_pos, pose_yaw, has_pose) = match pose {
        Some((p, y)) => (p, y, 1),
        None => ([0.0; 3], 0.0, 0),
    };
    LtNavFinalEvalInput {
        params: LtNavFinalSafetyParams {
            active_max_speed_mps: base_safety.max_speed_mps,
            teleop_cmd_max_age_s: cfg.teleop_cmd_max_age_s,
            tick_hz: cfg.tick_hz,
            smoother_x_decel: sm.x.deceleration,
            smoother_y_decel: sm.y.deceleration,
            is_autonomy: u8::from(is_autonomy),
            has_route: u8::from(has_route),
            operator_takeover: u8::from(operator_takeover),
            is_scan_backend: 1,
            check_obstacle: u8::from(cfg.check_obstacle),
            has_no_go_regions: u8::from(has_no_go),
            manual_mode: u8::from(manual_mode),
            teleop_local_planner: u8::from(cfg.teleop_local_planner),
        },
        base_safety,
        command: cmd,
        measured,
        pose_pos,
        pose_yaw,
        yaw_decel: sm.yaw.deceleration,
        recovery_translation_speed_mps: cfg.recovery_translation_speed_mps,
        has_pose,
        measured_velocity_valid: u8::from(measured_valid),
        recovery_escaping: u8::from(recovery_escaping),
        _pad: [0; 5],
    }
}

pub fn fsm_overlay_to_mls(ov: &NavOverlay) -> TemporaryOverlay {
    TemporaryOverlay {
        revision: ov.revision,
        frame_epoch: ov.frame_epoch,
        obstacle_generation: ov.obstacle_generation,
        blocked_regions: ov
            .blocked_regions
            .iter()
            .map(|r| LtMlsExternalBlockedRegion {
                center: LtMlsPoint {
                    x: r.center_x,
                    y: r.center_y,
                    z: r.center_z,
                },
                radius_xy_m: r.radius_xy_m,
                min_z: r.min_z,
                max_z: r.max_z,
            })
            .collect(),
    }
}

pub fn mls_pose(pos: [f64; 3], yaw: f64) -> LtMlsPose {
    LtMlsPose {
        point: LtMlsPoint {
            x: pos[0],
            y: pos[1],
            z: pos[2],
        },
        yaw,
        has_yaw: 1,
    }
}

// ============================================================================
// Host Boot Identity, Monotonic Boottime, Stop Evidence, Localization Gate
// ============================================================================

/// Return true when a `map -> odom` transform update represents a relocalization
/// or rebase jump discontinuity large enough to invalidate cached local voxels/buffers.
pub fn is_tf_jump(prev: &RigidTransform, next: &RigidTransform) -> bool {
    let dx = next.tx - prev.tx;
    let dy = next.ty - prev.ty;
    let dz = next.tz - prev.tz;
    let trans = (dx * dx + dy * dy + dz * dz).sqrt();
    let dot = (prev.qx * next.qx + prev.qy * next.qy + prev.qz * next.qz + prev.qw * next.qw)
        .abs()
        .clamp(0.0, 1.0);
    let rot = 2.0 * dot.acos();
    !trans.is_finite() || !rot.is_finite() || trans >= 0.25 || rot >= 0.15
}

