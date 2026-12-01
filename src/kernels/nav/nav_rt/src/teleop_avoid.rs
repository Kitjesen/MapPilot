//! 3D SCAN-backed local obstacle-avoidance detour planner for `teleop_avoid`.
//!
//! Keeps open-space teleop 1:1 responsive and, when a 3D obstacle blocks the
//! operator's forward lookahead on `ScanGridView`, smoothly detours around it
//! using 3D `DynAStar` virtual-carrot planning with a 3D swept-arc fallback.
//! Every output velocity still passes through `evaluate_final_safety_with_grid`.

use lingtu_nav_core::control::{linear_speed, LtNavTwist};
use lingtu_nav_core::scan_grid::ScanGridView;

use crate::geofence::GeofenceStore;
use crate::navd::{normalize_angle, NavdConfig, ObstacleScene3D};

const MIN_ASSIST_SPEED_MPS: f64 = 0.05;
const MANUAL_YAW_OVERRIDE_RPS: f64 = 0.15;
const REPLAN_PERIOD_S: f64 = 0.35;
const SIDE_MEMORY_S: f64 = 1.5;
const LOOKAHEAD_STEP_M: f64 = 0.15;
const PATH_LOOKAHEAD_M: f64 = 0.75;
const PATH_GOAL_TOL_M: f64 = 0.55;
const CLEAR_ALIGN_TOL_RAD: f64 = 0.30;
const PIVOT_ERR_RAD: f64 = 1.15;
const MAX_DETOUR_HEADING_RAD: f64 = 1.75; // ~100 deg: never U-turn backward on forward stick
const MAX_DETOUR_BACKTRACK_M: f64 = 0.25;
const MIN_ARC_FREE_M: f64 = 0.70;
const MIN_PIVOT_OPEN_M: f64 = 0.90;

#[derive(Debug, Clone)]
pub struct TeleopAvoidOutcome {
    pub cmd: LtNavTwist,
    pub active: bool,
    pub replanned: bool,
    pub local_path: Option<Vec<[f64; 3]>>,
    pub reason: &'static str,
}

#[derive(Default)]
pub struct TeleopAvoidPlanner {
    /// Committed turn sign (+1.0 = CCW/left, -1.0 = CW/right) to prevent oscillation.
    preferred_side: f64,
    /// World travel heading locked while rounding an obstacle under steady forward stick.
    anchor_yaw: Option<f64>,
    /// Active 3D collision-free detour polyline in map frame.
    active_path: Vec<[f64; 3]>,
    last_plan_s: f64,
    last_avoid_s: f64,
}

impl TeleopAvoidPlanner {
    pub fn reset(&mut self) {
        self.preferred_side = 0.0;
        self.anchor_yaw = None;
        self.active_path.clear();
        self.last_plan_s = -10.0;
        self.last_avoid_s = -10.0;
    }

    pub fn is_active(&self) -> bool {
        !self.active_path.is_empty() || self.anchor_yaw.is_some()
    }

    #[allow(clippy::too_many_arguments)]
    pub fn assist(
        &mut self,
        op_cmd: LtNavTwist,
        pos: [f64; 3],
        yaw: f64,
        measured: LtNavTwist,
        measured_valid: bool,
        mono_s: f64,
        cfg: &NavdConfig,
        scene: &mut ObstacleScene3D,
        geofence: &GeofenceStore,
        task_speed_limit: Option<f64>,
    ) -> TeleopAvoidOutcome {
        let speed = linear_speed(op_cmd);
        if !cfg.teleop_local_planner
            || !cfg.check_obstacle
            || !speed.is_finite()
            || speed < MIN_ASSIST_SPEED_MPS
        {
            self.reset();
            return passthrough(op_cmd);
        }
        // Reverse stays brake-only so backing out never spins around unexpectedly.
        if op_cmd.vx < -MIN_ASSIST_SPEED_MPS && op_cmd.vx.abs() >= op_cmd.vy.abs() {
            self.reset();
            return passthrough(op_cmd);
        }

        let safety = cfg.base_safety_config(true, task_speed_limit);
        let max_vx = safety.max_vx_mps.min(safety.max_speed_mps).max(0.1);
        let max_vy = safety.max_vy_mps.min(safety.max_speed_mps).max(0.1);
        let max_wz = safety.max_yaw_rate.max(0.2);
        let cmd_speed = speed.min(safety.max_speed_mps);
        let sm = cfg.smoother_config();
        let linear_decel = sm.x.deceleration.min(sm.y.deceleration).max(0.5);
        let yaw_decel = sm.yaw.deceleration.max(1.0);
        let tick_dt = if cfg.tick_hz > 0.0 {
            1.0 / cfg.tick_hz
        } else {
            0.05
        };
        let reaction_s = cfg.teleop_cmd_max_age_s.max(tick_dt);

        if op_cmd.wz.abs() > MANUAL_YAW_OVERRIDE_RPS {
            self.preferred_side = op_cmd.wz.signum();
            self.anchor_yaw = None;
            self.active_path.clear();
        }

        let move_yaw = normalize_angle(yaw + op_cmd.vy.atan2(op_cmd.vx));
        let lookahead_m = (cmd_speed * 2.2).clamp(1.35, 2.20);

        let (measured_blocked, straight_blocked, anchor_clear) = scene.with_grid_view(
            pos,
            yaw,
            geofence,
            false,
            |view| {
                let Some(g) = view else {
                    return (false, false, true);
                };
                let m_blk = measured_valid
                    && linear_speed(measured) > 0.08
                    && g.braking_occupancy(
                        pos,
                        yaw,
                        measured.vx,
                        measured.vy,
                        measured.wz,
                        reaction_s,
                        linear_decel,
                        yaw_decel,
                    ) != 0;
                let cmd_braking_blk = g.braking_occupancy(
                    pos,
                    yaw,
                    op_cmd.vx,
                    op_cmd.vy,
                    op_cmd.wz,
                    reaction_s,
                    linear_decel,
                    yaw_decel,
                ) != 0;
                let fwd_blk = cmd_braking_blk
                    || !arc_is_clear(&g, pos, yaw, op_cmd, lookahead_m);
                let anc_clr = match self.anchor_yaw {
                    Some(anc) => ray_is_clear(&g, pos, anc, lookahead_m),
                    None => !fwd_blk,
                };
                (m_blk, fwd_blk, anc_clr)
            },
        );

        // If current momentum is heading into an imminent collision, let final safety brake first.
        if measured_blocked {
            return passthrough(op_cmd);
        }

        // Exit detour once past the obstacle and aligned with the original corridor.
        if !self.active_path.is_empty() {
            let near_end = self
                .active_path
                .last()
                .is_some_and(|e| (e[0] - pos[0]).hypot(e[1] - pos[1]) <= PATH_GOAL_TOL_M);
            let aligned_with_anchor = self
                .anchor_yaw
                .is_none_or(|anc| normalize_angle(anc - yaw).abs() <= CLEAR_ALIGN_TOL_RAD);
            if (near_end && !straight_blocked) || (anchor_clear && !straight_blocked && aligned_with_anchor) {
                self.active_path.clear();
                self.anchor_yaw = None;
            }
        }

        if !straight_blocked && self.active_path.is_empty() {
            self.anchor_yaw = None;
            if mono_s - self.last_avoid_s > SIDE_MEMORY_S {
                self.preferred_side = 0.0;
            }
            return passthrough(op_cmd);
        }

        self.last_avoid_s = mono_s;
        let anchor = *self.anchor_yaw.get_or_insert(move_yaw);

        // Tier 1: 3D DynAStar virtual-carrot detour around the obstacle.
        let mut replanned = false;
        let path_blocked = !self.active_path.is_empty()
            && scene.path_segment_blocked(pos, yaw, &self.active_path, 0, 1.4, geofence);
        let need_replan = self.active_path.len() < 2
            || path_blocked
            || (mono_s - self.last_plan_s) >= REPLAN_PERIOD_S;

        if need_replan {
            let carrot = select_virtual_carrot(scene, pos, yaw, anchor, self.preferred_side, geofence);
            self.last_plan_s = mono_s;
            if let Some(target) = carrot {
                if let Some(path) = scene.plan_local_detour(pos, yaw, target, geofence) {
                    if detour_is_forward_feasible(pos, anchor, &path) {
                        if self.preferred_side == 0.0 {
                            self.preferred_side = infer_path_side(pos, anchor, &path);
                        }
                        self.active_path = path;
                        replanned = true;
                    } else {
                        self.active_path.clear();
                    }
                } else {
                    self.active_path.clear();
                }
            } else {
                self.active_path.clear();
            }
        }

        if self.active_path.len() >= 2 {
            let track_cmd = track_detour_path(
                pos,
                yaw,
                &self.active_path,
                cmd_speed,
                max_vx,
                max_wz,
            );
            let track_ok = scene.with_grid_view(pos, yaw, geofence, false, |view| {
                let Some(g) = view else {
                    return false;
                };
                g.braking_occupancy(
                    pos,
                    yaw,
                    track_cmd.vx,
                    track_cmd.vy,
                    track_cmd.wz,
                    reaction_s,
                    linear_decel,
                    yaw_decel,
                ) == 0
            });
            if track_ok {
                if track_cmd.wz.abs() > 0.15 {
                    self.preferred_side = track_cmd.wz.signum();
                }
                return TeleopAvoidOutcome {
                    cmd: track_cmd,
                    active: true,
                    replanned,
                    local_path: Some(self.active_path.clone()),
                    reason: "teleop_3d_detour",
                };
            }
        }

        // Tier 2: 3D swept-arc & close-range turn/sidestep fallback on ScanGridView.
        let steer_choice = scene.with_grid_view(pos, yaw, geofence, false, |view| {
            let g = view?;
            select_3d_steer_arc(
                &g,
                pos,
                yaw,
                cmd_speed,
                op_cmd.wz,
                self.preferred_side,
                max_vx,
                max_vy,
                max_wz,
                reaction_s,
                linear_decel,
                yaw_decel,
            )
        });

        if let Some((cmd, preview, chosen_side)) = steer_choice {
            if chosen_side != 0.0 {
                self.preferred_side = chosen_side;
            }
            return TeleopAvoidOutcome {
                cmd,
                active: true,
                replanned: true,
                local_path: Some(preview),
                reason: "teleop_3d_steer",
            };
        }

        // No collision-free detour exists (dead-end / boxed in) -> let final safety brake to 0.
        self.active_path.clear();
        passthrough(op_cmd)
    }
}

fn passthrough(cmd: LtNavTwist) -> TeleopAvoidOutcome {
    TeleopAvoidOutcome {
        cmd,
        active: false,
        replanned: false,
        local_path: None,
        reason: "",
    }
}

fn ray_is_clear(g: &ScanGridView<'_>, pos: [f64; 3], heading: f64, dist_m: f64) -> bool {
    let steps = ((dist_m / LOOKAHEAD_STEP_M).ceil() as usize).max(1);
    let c = heading.cos();
    let s = heading.sin();
    for i in 1..=steps {
        let d = (i as f64) * LOOKAHEAD_STEP_M.min(dist_m / steps as f64);
        let p = [pos[0] + d * c, pos[1] + d * s, pos[2]];
        if g.cylinder_occupancy(p, heading) != 0 {
            return false;
        }
    }
    true
}

fn arc_is_clear(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    cmd: LtNavTwist,
    dist_m: f64,
) -> bool {
    let speed = linear_speed(cmd);
    if speed <= 1e-4 {
        return true;
    }
    let dt = (LOOKAHEAD_STEP_M / speed).clamp(0.05, 0.25);
    let total_t = (dist_m / speed).clamp(0.2, 3.0);
    let steps = ((total_t / dt).ceil() as usize).clamp(1, 24);
    let mut x = pos[0];
    let mut y = pos[1];
    let mut psi = yaw;
    for _ in 0..steps {
        let c = psi.cos();
        let s = psi.sin();
        x += (c * cmd.vx - s * cmd.vy) * dt;
        y += (s * cmd.vx + c * cmd.vy) * dt;
        psi = normalize_angle(psi + cmd.wz * dt);
        if g.cylinder_occupancy([x, y, pos[2]], psi) != 0 {
            return false;
        }
    }
    true
}

fn select_virtual_carrot(
    scene: &mut ObstacleScene3D,
    pos: [f64; 3],
    yaw: f64,
    anchor: f64,
    preferred_side: f64,
    geofence: &GeofenceStore,
) -> Option<[f64; 3]> {
    let c = anchor.cos();
    let s = anchor.sin();
    let sign = if preferred_side < 0.0 { -1.0 } else { 1.0 };
    let lateral_offsets = [
        0.0,
        0.5 * sign,
        -0.5 * sign,
        1.0 * sign,
        -1.0 * sign,
        1.5 * sign,
        -1.5 * sign,
    ];
    let forward_dists = [2.8, 2.2, 3.5, 1.8];

    scene.with_grid_view(pos, yaw, geofence, false, |view| {
        let g = view?;
        for &fwd in &forward_dists {
            for &lat in &lateral_offsets {
                let candidate = [pos[0] + fwd * c - lat * s, pos[1] + fwd * s + lat * c, pos[2]];
                if g.pose_clear(candidate, anchor) {
                    return Some(candidate);
                }
            }
        }
        None
    })
}

fn detour_is_forward_feasible(pos: [f64; 3], anchor: f64, path: &[[f64; 3]]) -> bool {
    if path.len() < 2 {
        return false;
    }
    let c = anchor.cos();
    let s = anchor.sin();
    let mut total_len = 0.0;
    let mut look = path[path.len() - 1];
    let mut found_look = false;
    for w in path.windows(2) {
        let seg = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
        total_len += seg;
        let dx = w[1][0] - pos[0];
        let dy = w[1][1] - pos[1];
        let fwd = c * dx + s * dy;
        if total_len <= 1.2 && fwd < -MAX_DETOUR_BACKTRACK_M {
            return false;
        }
        if !found_look && total_len >= PATH_LOOKAHEAD_M {
            look = w[1];
            found_look = true;
        }
    }
    let end = path[path.len() - 1];
    let direct = (end[0] - pos[0]).hypot(end[1] - pos[1]);
    if direct < 0.25 || total_len > (direct * 1.9).max(direct + 1.8) {
        return false;
    }
    let init_yaw = (look[1] - pos[1]).atan2(look[0] - pos[0]);
    normalize_angle(init_yaw - anchor).abs() <= MAX_DETOUR_HEADING_RAD
}

fn infer_path_side(pos: [f64; 3], anchor: f64, path: &[[f64; 3]]) -> f64 {
    let c = anchor.cos();
    let s = anchor.sin();
    let mut max_lat = 0.0_f64;
    for p in path {
        let dx = p[0] - pos[0];
        let dy = p[1] - pos[1];
        let lat = -s * dx + c * dy;
        if lat.abs() > max_lat.abs() {
            max_lat = lat;
        }
    }
    if max_lat.abs() > 0.10 {
        max_lat.signum()
    } else {
        0.0
    }
}

fn track_detour_path(
    pos: [f64; 3],
    yaw: f64,
    path: &[[f64; 3]],
    cmd_speed: f64,
    max_vx: f64,
    max_wz: f64,
) -> LtNavTwist {
    let mut closest = 0usize;
    let mut best_d = f64::INFINITY;
    for (i, p) in path.iter().enumerate() {
        let d = (p[0] - pos[0]).hypot(p[1] - pos[1]);
        if d < best_d {
            best_d = d;
            closest = i;
        }
    }

    let mut look = *path.last().unwrap_or(&pos);
    let mut accum = 0.0;
    let mut prev = path[closest];
    for &p in path.iter().skip(closest + 1) {
        accum += (p[0] - prev[0]).hypot(p[1] - prev[1]);
        look = p;
        if accum >= PATH_LOOKAHEAD_M {
            break;
        }
        prev = p;
    }

    let target_yaw = (look[1] - pos[1]).atan2(look[0] - pos[0]);
    let err = normalize_angle(target_yaw - yaw);
    if err.abs() > PIVOT_ERR_RAD {
        return LtNavTwist {
            vx: 0.0,
            vy: 0.0,
            wz: (max_wz.min(0.85)) * err.signum(),
        };
    }

    let vx = (cmd_speed * err.cos().clamp(0.22, 1.0)).min(max_vx);
    let wz = (1.9 * err).clamp(-max_wz, max_wz);
    LtNavTwist { vx, vy: 0.0, wz }
}

#[allow(clippy::too_many_arguments)]
fn select_3d_steer_arc(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    cmd_speed: f64,
    op_wz: f64,
    preferred_side: f64,
    max_vx: f64,
    max_vy: f64,
    max_wz: f64,
    reaction_s: f64,
    linear_decel: f64,
    yaw_decel: f64,
) -> Option<(LtNavTwist, Vec<[f64; 3]>, f64)> {
    let mut candidates: Vec<(LtNavTwist, f64, bool)> = Vec::with_capacity(20);
    for &wz_frac in &[0.30, -0.30, 0.55, -0.55, 0.80, -0.80, 1.0, -1.0] {
        let wz = (wz_frac * max_wz).clamp(-max_wz, max_wz);
        let side = wz_frac.signum();
        for &vx_scale in &[0.85, 0.45] {
            let vx = (cmd_speed * vx_scale).min(max_vx);
            candidates.push((LtNavTwist { vx, vy: 0.0, wz }, side, false));
        }
    }
    for &side in &[1.0_f64, -1.0_f64] {
        let vx = (cmd_speed * 0.20).min(max_vx);
        let vy = (cmd_speed * 0.45 * side).clamp(-max_vy, max_vy);
        let wz = (0.75 * max_wz * side).clamp(-max_wz, max_wz);
        candidates.push((LtNavTwist { vx, vy, wz }, side, false));
        candidates.push((
            LtNavTwist {
                vx: 0.0,
                vy: 0.0,
                wz: (0.80 * max_wz * side).clamp(-max_wz, max_wz),
            },
            side,
            true,
        ));
    }

    let mut best: Option<(f64, LtNavTwist, Vec<[f64; 3]>, f64)> = None;
    for (cand, side, is_pivot) in candidates {
        if g.braking_occupancy(
            pos,
            yaw,
            cand.vx,
            cand.vy,
            cand.wz,
            reaction_s,
            linear_decel,
            yaw_decel,
        ) != 0
        {
            continue;
        }

        let (free_dist, preview) = if is_pivot {
            let probe_yaw = normalize_angle(yaw + 0.78 * side);
            let mut open = 0.0;
            let mut pts = vec![pos];
            let c = probe_yaw.cos();
            let s = probe_yaw.sin();
            for step in 1..=10 {
                let d = step as f64 * 0.15;
                let p = [pos[0] + d * c, pos[1] + d * s, pos[2]];
                if g.cylinder_occupancy(p, probe_yaw) != 0 {
                    break;
                }
                open = d;
                pts.push(p);
            }
            if open < MIN_PIVOT_OPEN_M {
                continue;
            }
            // Pivot scores below forward-moving arcs unless close-range arcs are blocked.
            (open * 0.55, pts)
        } else {
            let (dist, pts) = rollout_arc(g, pos, yaw, cand, 1.6, 0.20);
            if dist < MIN_ARC_FREE_M {
                continue;
            }
            (dist, pts)
        };

        let fwd_bonus = 0.35 * (cand.vx / cmd_speed.max(0.1));
        let turn_penalty = 0.22 * (cand.wz.abs() / max_wz.max(0.2));
        let side_bonus = if preferred_side != 0.0 && (side * preferred_side) > 0.0 {
            0.30
        } else {
            0.0
        };
        let op_yaw_bonus = if op_wz.abs() > 0.08 && (side * op_wz) > 0.0 {
            0.35
        } else {
            0.0
        };
        let score = free_dist + fwd_bonus - turn_penalty + side_bonus + op_yaw_bonus;

        if best.as_ref().is_none_or(|b| score > b.0) {
            best = Some((score, cand, preview, side));
        }
    }

    best.map(|(_, cmd, preview, side)| (cmd, preview, side))
}

fn rollout_arc(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    cmd: LtNavTwist,
    horizon_s: f64,
    dt: f64,
) -> (f64, Vec<[f64; 3]>) {
    let steps = ((horizon_s / dt).round() as usize).clamp(1, 12);
    let mut x = pos[0];
    let mut y = pos[1];
    let mut psi = yaw;
    let mut dist = 0.0;
    let mut pts = Vec::with_capacity(steps + 1);
    pts.push(pos);
    for _ in 0..steps {
        let c = psi.cos();
        let s = psi.sin();
        let dx = (c * cmd.vx - s * cmd.vy) * dt;
        let dy = (s * cmd.vx + c * cmd.vy) * dt;
        x += dx;
        y += dy;
        psi = normalize_angle(psi + cmd.wz * dt);
        if g.cylinder_occupancy([x, y, pos[2]], psi) != 0 {
            break;
        }
        dist += dx.hypot(dy);
        pts.push([x, y, pos[2]]);
    }
    (dist, pts)
}

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_zenoh_bus::generated::messages as msg;

    fn make_cloud(points: &[[f32; 3]], stamp_s: f64) -> msg::PointCloud2 {
        let mut data = Vec::with_capacity(points.len() * 12);
        for p in points {
            data.extend_from_slice(&p[0].to_le_bytes());
            data.extend_from_slice(&p[1].to_le_bytes());
            data.extend_from_slice(&p[2].to_le_bytes());
        }
        let sec = stamp_s.floor() as i32;
        let nanosec = ((stamp_s - stamp_s.floor()) * 1e9).round() as u32;
        msg::PointCloud2 {
            header: msg::Header {
                stamp: msg::Time { sec, nanosec },
                frame_id: "map".into(),
            },
            height: 1,
            width: points.len() as u32,
            fields: vec![
                msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
                msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
                msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
            ],
            is_bigendian: false,
            point_step: 12,
            row_step: (points.len() * 12) as u32,
            data,
            is_dense: true,
        }
    }

    fn pillar_points(cx: f32, cy: f32, half_w: f32) -> Vec<[f32; 3]> {
        let mut pts = Vec::new();
        let mut x = cx - half_w;
        while x <= cx + half_w + 1e-4 {
            let mut y = cy - half_w;
            while y <= cy + half_w + 1e-4 {
                for iz in 2..=7 {
                    pts.push([x, y, (iz as f32) * 0.10]);
                }
                y += 0.08;
            }
            x += 0.08;
        }
        pts
    }

    // Open space leaves forward teleop velocity untouched.
    #[test]
    fn open_space_passthrough() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = TeleopAvoidPlanner::default();
        let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };
        let out = planner.assist(
            op,
            [0.0, 0.0, 0.0],
            0.0,
            LtNavTwist::default(),
            true,
            1.0,
            &cfg,
            &mut scene,
            &geofence,
            None,
        );
        assert!(!out.active);
        assert!((out.cmd.vx - 0.6).abs() < 1e-9);
        assert!(out.cmd.wz.abs() < 1e-9);
    }

    // Centered obstacle in front triggers 3D detour and passes around it while stick stays forward.
    #[test]
    fn detours_around_centered_obstacle_on_forward_stick() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = TeleopAvoidPlanner::default();

        let cloud = make_cloud(&pillar_points(1.4, 0.0, 0.16), 1.0);
        scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

        let mut pos = [0.0_f64, 0.0, 0.0];
        let mut yaw = 0.0_f64;
        let mut measured = LtNavTwist::default();
        let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };
        let mut max_abs_y = 0.0_f64;
        let mut steered = false;

        for step in 0..80 {
            let t = 1.0 + (step as f64) * 0.1;
            let out = planner.assist(
                op,
                pos,
                yaw,
                measured,
                true,
                t,
                &cfg,
                &mut scene,
                &geofence,
                None,
            );
            if out.active && out.cmd.wz.abs() > 0.05 {
                steered = true;
            }
            let c = yaw.cos();
            let s = yaw.sin();
            pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
            pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
            yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
            measured = out.cmd;
            max_abs_y = max_abs_y.max(pos[1].abs());
            assert!(
                (pos[0] - 1.4).hypot(pos[1]) > 0.30,
                "collided with pillar at pos={pos:?}"
            );
            if pos[0] > 2.3 {
                break;
            }
        }

        assert!(steered, "expected steering around obstacle");
        assert!(max_abs_y > 0.40, "expected lateral detour, max_abs_y={max_abs_y:.3}");
        assert!(pos[0] > 2.1, "expected robot to pass beyond pillar x=1.4, got x={:.3}", pos[0]);
    }

    // Closed dead-end box has no valid detour and falls back cleanly for safety braking.
    #[test]
    fn dead_end_falls_back_to_stop() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = TeleopAvoidPlanner::default();

        // Build a tight U-shaped enclosure blocking front, left, and right.
        let mut pts = Vec::new();
        for iy in -12..=12 {
            for iz in 2..=7 {
                pts.push([0.85, iy as f32 * 0.10, iz as f32 * 0.10]);
            }
        }
        for ix in -4..=9 {
            for iz in 2..=7 {
                pts.push([ix as f32 * 0.10, 0.55, iz as f32 * 0.10]);
                pts.push([ix as f32 * 0.10, -0.55, iz as f32 * 0.10]);
            }
        }
        let cloud = make_cloud(&pts, 1.0);
        scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

        let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };
        let out = planner.assist(
            op,
            [0.0, 0.0, 0.0],
            0.0,
            LtNavTwist::default(),
            true,
            1.0,
            &cfg,
            &mut scene,
            &geofence,
            None,
        );
        assert!(!out.active, "dead-end must not fabricate an unsafe detour: {out:?}");
    }

    // Close-range person standing 0.70 m straight ahead still steers smoothly around them.
    #[test]
    fn detours_around_close_person_ahead() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = TeleopAvoidPlanner::default();

        let cloud = make_cloud(&pillar_points(0.75, 0.0, 0.14), 1.0);
        scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

        let mut pos = [0.0_f64, 0.0, 0.0];
        let mut yaw = 0.0_f64;
        let mut measured = LtNavTwist::default();
        let op = LtNavTwist { vx: 0.5, vy: 0.0, wz: 0.0 };

        for step in 0..90 {
            let t = 1.0 + (step as f64) * 0.1;
            let out = planner.assist(
                op,
                pos,
                yaw,
                measured,
                true,
                t,
                &cfg,
                &mut scene,
                &geofence,
                None,
            );
            let c = yaw.cos();
            let s = yaw.sin();
            pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
            pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
            yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
            measured = out.cmd;
            assert!(
                (pos[0] - 0.75).hypot(pos[1]) > 0.28,
                "collided with close person at pos={pos:?}"
            );
            if pos[0] > 1.7 {
                break;
            }
        }
        assert!(pos[0] > 1.5, "expected robot to pass close person at x=0.75, got x={:.3}", pos[0]);
    }

    // Reverse stick command bypasses forward detour planner.
    #[test]
    fn reverse_passthrough() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = TeleopAvoidPlanner::default();
        let cloud = make_cloud(&pillar_points(1.0, 0.0, 0.15), 1.0);
        scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

        let op = LtNavTwist { vx: -0.4, vy: 0.0, wz: 0.0 };
        let out = planner.assist(
            op,
            [0.0, 0.0, 0.0],
            0.0,
            LtNavTwist::default(),
            true,
            1.0,
            &cfg,
            &mut scene,
            &geofence,
            None,
        );
        assert!(!out.active);
        assert!((out.cmd.vx + 0.4).abs() < 1e-9);
    }
}
