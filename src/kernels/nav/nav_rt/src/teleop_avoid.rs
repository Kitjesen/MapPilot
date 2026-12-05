//! 3D SCAN-backed local obstacle-avoidance detour planner for `teleop_avoid`.
//!
//! Keeps open-space teleop 1:1 responsive and, when a 3D obstacle blocks the
//! operator's forward lookahead on `ScanGridView`, smoothly detours around it
//! using 3D `DynAStar` virtual-carrot planning with a 3D swept-arc fallback.
//! Every output velocity still passes through `evaluate_final_safety_with_grid`.

use lingtu_nav_core::control::{linear_speed, LtNavTwist};
use lingtu_nav_core::scan_grid::ScanGridView;

use crate::geofence::GeofenceStore;
use crate::navd::{normalize_angle, NavScene, NavdConfig};

#[cfg(test)]
use crate::navd::ObstacleScene3D;

const MIN_ASSIST_SPEED_MPS: f64 = 0.05;
const MANUAL_YAW_OVERRIDE_RPS: f64 = 0.15;
const REPLAN_PERIOD_S: f64 = 0.35;
const SIDE_MEMORY_S: f64 = 1.5;
const LOOKAHEAD_STEP_M: f64 = 0.15;
const PATH_LOOKAHEAD_M: f64 = 0.75;
const PATH_GOAL_TOL_M: f64 = 0.55;
const CLEAR_ALIGN_TOL_RAD: f64 = 0.08;
const CORRIDOR_REJOIN_TOL_M: f64 = 0.18;
const MAX_CORRIDOR_REJOIN_LAT_M: f64 = 3.0;
const MAX_CARROT_PLANS_PER_TICK: usize = 6;
const MAX_CENTER_CARROTS: usize = 2;
const REJOIN_BLOCKED_HOLD_S: f64 = 1.5;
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
    pub margin_escaping: bool,
}

#[derive(Default)]
pub struct TeleopAvoidPlanner {
    /// Committed turn sign (+1.0 = CCW/left, -1.0 = CW/right) to prevent oscillation.
    preferred_side: f64,
    /// World travel heading locked while rounding an obstacle under steady forward stick.
    anchor_yaw: Option<f64>,
    /// World origin of the travel corridor line locked when a detour begins.
    anchor_pos: Option<[f64; 3]>,
    /// Active 3D collision-free detour polyline in map frame.
    active_path: Vec<[f64; 3]>,
    last_plan_s: f64,
    last_avoid_s: f64,
    rejoin_blocked_until_s: Option<f64>,
    rejoin_miss_count: u8,
}

impl TeleopAvoidPlanner {
    pub fn reset(&mut self) {
        self.preferred_side = 0.0;
        self.anchor_yaw = None;
        self.anchor_pos = None;
        self.active_path.clear();
        self.last_plan_s = -10.0;
        self.last_avoid_s = -10.0;
        self.rejoin_blocked_until_s = None;
        self.rejoin_miss_count = 0;
    }

    pub fn is_active(&self) -> bool {
        !self.active_path.is_empty() || self.anchor_yaw.is_some()
    }

    #[allow(clippy::too_many_arguments)]
    pub fn assist<S: NavScene>(
        &mut self,
        op_cmd: LtNavTwist,
        pos: [f64; 3],
        yaw: f64,
        measured: LtNavTwist,
        measured_valid: bool,
        mono_s: f64,
        cfg: &NavdConfig,
        scene: &mut S,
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
        let step_dt = tick_dt.max(0.10);

        if op_cmd.wz.abs() > MANUAL_YAW_OVERRIDE_RPS {
            self.preferred_side = op_cmd.wz.signum();
            self.anchor_yaw = None;
            self.anchor_pos = None;
            self.rejoin_blocked_until_s = None;
            self.rejoin_miss_count = 0;
            self.active_path.clear();
        }

        let move_yaw = normalize_angle(yaw + op_cmd.vy.atan2(op_cmd.vx));
        let support_h = cfg
            .octo_options
            .support_height_m
            .max(cfg.collision_clearance_below_m + 0.18);
        let lookahead_m = (cmd_speed * 1.4).clamp(0.95, 1.55);
        let (s_cur, lat_err) = match (self.anchor_pos, self.anchor_yaw) {
            (Some(anc_pos), Some(anc_yaw)) => corridor_frame(anc_pos, anc_yaw, pos),
            _ => (0.0, 0.0),
        };

        let anchor_realign_raw = self.anchor_yaw.and_then(|anc| {
            let yaw_err = normalize_angle(anc - yaw);
            (yaw_err.abs() > CLEAR_ALIGN_TOL_RAD).then_some(LtNavTwist {
                vx: (cmd_speed * yaw_err.cos().clamp(0.35, 1.0)).min(max_vx),
                vy: 0.0,
                wz: (1.9 * yaw_err).clamp(-max_wz, max_wz),
            })
        });
        let (measured_blocked, straight_blocked, anchor_clear, raw_rejoin_clear, in_margin, realign_cmd) =
            scene.with_predicted_grid_view(pos, yaw, geofence, false, mono_s, |view| {
                let Some(g) = view else {
                    return (false, false, true, false, false, None);
                };
                let m_occ = g.cylinder_occupancy(pos, yaw) != 0;
                let m_blk = measured_valid
                    && (linear_speed(measured) > 0.06 || measured.wz.abs() > 0.12)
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
                    || !arc_is_clear(&g, pos, yaw, op_cmd, lookahead_m, support_h);
                let anc_clr = match self.anchor_yaw {
                    Some(anc) => ray_is_clear(&g, pos, anc, lookahead_m, support_h),
                    None => !fwd_blk,
                };
                let rej_clr = match (self.anchor_pos, self.anchor_yaw) {
                    (Some(anc_pos), Some(anc_yaw))
                        if lat_err.abs() > CORRIDOR_REJOIN_TOL_M
                            && lat_err.abs() <= MAX_CORRIDOR_REJOIN_LAT_M =>
                    {
                        [2.0, 2.6, 1.5].into_iter().any(|fwd| {
                            let mut pt = corridor_point(anc_pos, anc_yaw, s_cur + fwd, 0.0, pos[2]);
                            pt[2] = surface_z_along(&g, pos, [pt[0], pt[1]], support_h);
                            g.pose_clear(pt, anc_yaw)
                                && !g.prediction_intersects(pt, anc_yaw, pt, anc_yaw)
                        })
                    }
                    _ => false,
                };
                let on_corridor = lat_err.abs() <= CORRIDOR_REJOIN_TOL_M;
                let eff_rejoin = rej_clr
                    && self
                        .rejoin_blocked_until_s
                        .is_none_or(|until| mono_s >= until);
                let realign = if !m_occ
                    && !m_blk
                    && anc_clr
                    && (on_corridor || !eff_rejoin)
                {
                    anchor_realign_raw.and_then(|raw_realign| {
                        let (cmd, _) = fit_braking_linear_speed(
                            &g,
                            pos,
                            yaw,
                            raw_realign,
                            reaction_s,
                            step_dt,
                            linear_decel,
                            yaw_decel,
                        )?;
                        (linear_speed(cmd) >= safety.min_motion_speed_mps
                            || cmd.wz.abs() >= 0.08)
                            .then_some(cmd)
                    })
                } else {
                    None
                };
                (m_blk, fwd_blk, anc_clr, rej_clr, m_occ, realign)
            });

        // Recover cleanly if current footprint grazes an obstacle margin instead of deadlocking in brake_blocked.
        if in_margin {
            self.last_avoid_s = mono_s;
            let anchor = *self.anchor_yaw.get_or_insert(move_yaw);
            self.anchor_pos.get_or_insert(pos);
            let escape_choice = scene.with_predicted_grid_view(pos, yaw, geofence, true, mono_s, |view| {
                let g = view?;
                select_margin_escape(
                    &g,
                    pos,
                    yaw,
                    anchor,
                    self.preferred_side,
                    measured,
                    measured_valid,
                    cfg.recovery_translation_speed_mps,
                    safety.min_motion_speed_mps,
                    max_vx,
                    max_vy,
                    reaction_s,
                    linear_decel,
                    support_h,
                )
            });
            if let Some((cmd, end_pos)) = escape_choice {
                self.active_path.clear();
                return TeleopAvoidOutcome {
                    cmd,
                    active: true,
                    replanned: true,
                    local_path: Some(vec![pos, end_pos]),
                    reason: "teleop_3d_escape",
                    margin_escaping: true,
                };
            }
        }

        // If current momentum is heading into an imminent collision, let final safety brake first.
        if measured_blocked {
            return passthrough(op_cmd);
        }

        let rejoin_clear =
            raw_rejoin_clear && self.rejoin_blocked_until_s.is_none_or(|until| mono_s >= until);

        if let Some(anc) = self.anchor_yaw {
            let yaw_err = normalize_angle(anc - yaw);
            let aligned_with_anchor = yaw_err.abs() <= CLEAR_ALIGN_TOL_RAD;
            let on_corridor = lat_err.abs() <= CORRIDOR_REJOIN_TOL_M;
            if !straight_blocked && anchor_clear && aligned_with_anchor && (on_corridor || !rejoin_clear) {
                self.active_path.clear();
                self.anchor_yaw = None;
                self.anchor_pos = None;
                self.rejoin_blocked_until_s = None;
                self.rejoin_miss_count = 0;
                if mono_s - self.last_avoid_s > SIDE_MEMORY_S {
                    self.preferred_side = 0.0;
                }
                return passthrough(op_cmd);
            }
            if anchor_clear && !aligned_with_anchor && (on_corridor || !rejoin_clear) {
                if let Some(realign_cmd) = realign_cmd {
                    self.active_path.clear();
                    self.last_avoid_s = mono_s;
                    return TeleopAvoidOutcome {
                        cmd: realign_cmd,
                        active: true,
                        replanned: false,
                        local_path: Some(vec![
                            pos,
                            [pos[0] + 1.2 * anc.cos(), pos[1] + 1.2 * anc.sin(), pos[2]],
                        ]),
                        reason: "teleop_3d_realign",
                        margin_escaping: false,
                    };
                }
            }
        } else if !straight_blocked {
            self.active_path.clear();
            self.anchor_pos = None;
            self.rejoin_blocked_until_s = None;
            self.rejoin_miss_count = 0;
            if mono_s - self.last_avoid_s > SIDE_MEMORY_S {
                self.preferred_side = 0.0;
            }
            return passthrough(op_cmd);
        }

        self.last_avoid_s = mono_s;
        let anchor = *self.anchor_yaw.get_or_insert(move_yaw);
        let anchor_pos = *self.anchor_pos.get_or_insert(pos);

        // Tier 1: 3D DynAStar virtual-carrot detour around the obstacle.
        let mut replanned = false;
        let path_blocked = !self.active_path.is_empty()
            && scene.path_segment_blocked_at(pos, yaw, &self.active_path, 0, 1.4, geofence, mono_s);
        let near_end = self
            .active_path
            .last()
            .is_some_and(|e| (e[0] - pos[0]).hypot(e[1] - pos[1]) <= PATH_GOAL_TOL_M);
        let need_replan = self.active_path.len() < 2
            || path_blocked
            || near_end
            || (mono_s - self.last_plan_s) >= REPLAN_PERIOD_S;

        if need_replan {
            let carrots = collect_virtual_carrots(
                scene,
                pos,
                yaw,
                anchor_pos,
                anchor,
                self.preferred_side,
                geofence,
                mono_s,
                support_h,
            );
            self.last_plan_s = mono_s;
            let mut found = None;
            let mut tried_center = false;
            let mut center_succeeded = false;
            for (target, is_center) in carrots {
                if is_center {
                    tried_center = true;
                }
                if let Some(path) = scene.plan_local_detour_at(pos, yaw, target, geofence, mono_s) {
                    if detour_is_forward_feasible(pos, anchor, &path) {
                        if is_center {
                            center_succeeded = true;
                            self.rejoin_blocked_until_s = None;
                            self.rejoin_miss_count = 0;
                        }
                        found = Some(path);
                        break;
                    }
                }
            }
            if !anchor_clear {
                self.rejoin_miss_count = 0;
            } else if lat_err.abs() > CORRIDOR_REJOIN_TOL_M && tried_center && !center_succeeded {
                self.rejoin_miss_count = self.rejoin_miss_count.saturating_add(1);
                if self.rejoin_miss_count >= 2 {
                    self.rejoin_blocked_until_s = Some(mono_s + REJOIN_BLOCKED_HOLD_S);
                }
            }
            if let Some(path) = found {
                if self.preferred_side == 0.0 {
                    self.preferred_side = infer_path_side(pos, anchor, &path);
                }
                self.active_path = path;
                replanned = true;
            } else if path_blocked || near_end {
                self.active_path.clear();
            }
        }

        // Evaluate Tier 1 detour tracking and Tier 2 swept-arc fallback in one grid view.
        let (safe_cmd, steer_choice) =
            scene.with_predicted_grid_view(pos, yaw, geofence, false, mono_s, |view| {
                let Some(g) = view else {
                    return (None, None);
                };
                if self.active_path.len() >= 2 {
                    let (track_cmd, err) = track_detour_path(
                        &g,
                        pos,
                        yaw,
                        &self.active_path,
                        cmd_speed,
                        max_vx,
                        max_wz,
                    );
                    if let Some((cmd, scaled)) = fit_braking_linear_speed(
                        &g,
                        pos,
                        yaw,
                        track_cmd,
                        reaction_s,
                        step_dt,
                        linear_decel,
                        yaw_decel,
                    ) {
                        let ok = if !scaled {
                            true
                        } else if linear_speed(cmd) < safety.min_motion_speed_mps {
                            cmd.wz.abs() >= 0.25
                        } else {
                            arc_is_clear(&g, pos, yaw, cmd, 0.55, support_h)
                        };
                        if ok {
                            return (Some(cmd), None);
                        }
                    }
                    if err.abs() > 0.25 {
                        let pivot = LtNavTwist {
                            vx: 0.0,
                            vy: 0.0,
                            wz: (max_wz.min(0.85)) * err.signum(),
                        };
                        if cmd_braking_safe(
                            &g,
                            pos,
                            yaw,
                            pivot,
                            reaction_s,
                            step_dt,
                            linear_decel,
                            yaw_decel,
                        ) {
                            return (Some(pivot), None);
                        }
                    }
                }
                let steer = select_3d_steer_arc(
                    &g,
                    pos,
                    yaw,
                    anchor,
                    anchor_pos,
                    anchor_clear,
                    cmd_speed,
                    op_cmd.wz,
                    self.preferred_side,
                    max_vx,
                    max_vy,
                    max_wz,
                    reaction_s,
                    step_dt,
                    linear_decel,
                    yaw_decel,
                    support_h,
                );
                (None, steer)
            });

        if let Some(cmd) = safe_cmd {
            return TeleopAvoidOutcome {
                cmd,
                active: true,
                replanned,
                local_path: Some(self.active_path.clone()),
                reason: "teleop_3d_detour",
                margin_escaping: false,
            };
        }

        if let Some((cmd, preview, chosen_side)) = steer_choice {
            if !anchor_clear && self.preferred_side == 0.0 && chosen_side != 0.0 {
                self.preferred_side = chosen_side;
            }
            return TeleopAvoidOutcome {
                cmd,
                active: true,
                replanned: true,
                local_path: Some(preview),
                reason: "teleop_3d_steer",
                margin_escaping: false,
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
        margin_escaping: false,
    }
}

fn surface_z_along(
    g: &ScanGridView<'_>,
    start: [f64; 3],
    target_xy: [f64; 2],
    support_height_m: f64,
) -> f64 {
    let dist = (target_xy[0] - start[0]).hypot(target_xy[1] - start[1]);
    if !dist.is_finite() || dist <= 1e-4 || support_height_m <= 0.05 {
        return start[2];
    }
    let steps = ((dist / 0.25).ceil() as usize).clamp(1, 20);
    let mut z = start[2];
    for i in 1..=steps {
        let t = (i as f64) / (steps as f64);
        let x = start[0] + t * (target_xy[0] - start[0]);
        let y = start[1] + t * (target_xy[1] - start[1]);
        z = g.follow_surface_z(x, y, z, support_height_m, 0.15);
    }
    z
}

fn ray_is_clear(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    heading: f64,
    dist_m: f64,
    support_height_m: f64,
) -> bool {
    let steps = ((dist_m / LOOKAHEAD_STEP_M).ceil() as usize).max(1);
    let step_m = LOOKAHEAD_STEP_M.min(dist_m / steps as f64);
    let max_dz = (step_m * 0.36 + 0.06).min(0.20);
    let c = heading.cos();
    let s = heading.sin();
    let mut prev = pos;
    let mut z = pos[2];
    for i in 1..=steps {
        let d = (i as f64) * step_m;
        let nx = pos[0] + d * c;
        let ny = pos[1] + d * s;
        z = g.follow_surface_z(nx, ny, z, support_height_m, max_dz);
        let p = [nx, ny, z];
        if g.cylinder_occupancy(p, heading) != 0
            || g.prediction_intersects(prev, heading, p, heading)
        {
            return false;
        }
        prev = p;
    }
    true
}

fn arc_is_clear(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    cmd: LtNavTwist,
    dist_m: f64,
    support_height_m: f64,
) -> bool {
    let speed = linear_speed(cmd);
    if speed <= 1e-4 {
        return true;
    }
    let dt = (LOOKAHEAD_STEP_M / speed).clamp(0.05, 0.25);
    let total_t = (dist_m / speed).clamp(0.2, 3.0);
    let steps = ((total_t / dt).ceil() as usize).clamp(1, 24);
    let step_xy = speed * dt;
    let max_dz = (step_xy * 0.36 + 0.06).min(0.20);
    let mut x = pos[0];
    let mut y = pos[1];
    let mut z = pos[2];
    let mut psi = yaw;
    for _ in 0..steps {
        let prev = [x, y, z];
        let prev_psi = psi;
        let c = psi.cos();
        let s = psi.sin();
        x += (c * cmd.vx - s * cmd.vy) * dt;
        y += (s * cmd.vx + c * cmd.vy) * dt;
        psi = normalize_angle(psi + cmd.wz * dt);
        z = g.follow_surface_z(x, y, z, support_height_m, max_dz);
        let next = [x, y, z];
        if g.cylinder_occupancy(next, psi) != 0 || g.prediction_intersects(prev, prev_psi, next, psi)
        {
            return false;
        }
    }
    true
}

/// Verifies braking clearance both now and one control step ahead so selected
/// commands do not graze an obstacle corner and trip `measured_blocked` next tick.
#[allow(clippy::too_many_arguments)]
fn cmd_braking_safe(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    cmd: LtNavTwist,
    reaction_s: f64,
    step_dt: f64,
    linear_decel: f64,
    yaw_decel: f64,
) -> bool {
    if g.braking_occupancy(
        pos, yaw, cmd.vx, cmd.vy, cmd.wz, reaction_s, linear_decel, yaw_decel,
    ) != 0
    {
        return false;
    }
    if linear_speed(cmd) <= 0.08 {
        return true;
    }
    let c = yaw.cos();
    let s = yaw.sin();
    let next_pos = [
        pos[0] + (c * cmd.vx - s * cmd.vy) * step_dt,
        pos[1] + (s * cmd.vx + c * cmd.vy) * step_dt,
        pos[2],
    ];
    let next_yaw = normalize_angle(yaw + cmd.wz * step_dt);
    g.braking_occupancy(
        next_pos, next_yaw, cmd.vx, cmd.vy, cmd.wz, reaction_s, linear_decel, yaw_decel,
    ) == 0
}

/// Keeps full steering `cmd.wz` while binary-searching the largest safe linear
/// speed scale so close-range turns tighten instead of creeping wide into obstacles.
#[allow(clippy::too_many_arguments)]
fn fit_braking_linear_speed(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    cmd: LtNavTwist,
    reaction_s: f64,
    step_dt: f64,
    linear_decel: f64,
    yaw_decel: f64,
) -> Option<(LtNavTwist, bool)> {
    if cmd_braking_safe(g, pos, yaw, cmd, reaction_s, step_dt, linear_decel, yaw_decel) {
        return Some((cmd, false));
    }
    let turn_only = LtNavTwist {
        vx: 0.0,
        vy: 0.0,
        wz: cmd.wz,
    };
    if !cmd_braking_safe(
        g,
        pos,
        yaw,
        turn_only,
        reaction_s,
        step_dt,
        linear_decel,
        yaw_decel,
    ) {
        return None;
    }
    let mut safe = 0.0_f64;
    let mut blocked = 1.0_f64;
    for _ in 0..6 {
        let mid = 0.5 * (safe + blocked);
        let scaled = LtNavTwist {
            vx: cmd.vx * mid,
            vy: cmd.vy * mid,
            wz: cmd.wz,
        };
        if cmd_braking_safe(
            g,
            pos,
            yaw,
            scaled,
            reaction_s,
            step_dt,
            linear_decel,
            yaw_decel,
        ) {
            safe = mid;
        } else {
            blocked = mid;
        }
    }
    Some((
        LtNavTwist {
            vx: cmd.vx * safe,
            vy: cmd.vy * safe,
            wz: cmd.wz,
        },
        true,
    ))
}

fn corridor_frame(anchor_pos: [f64; 3], anchor_yaw: f64, pos: [f64; 3]) -> (f64, f64) {
    let c = anchor_yaw.cos();
    let s = anchor_yaw.sin();
    let dx = pos[0] - anchor_pos[0];
    let dy = pos[1] - anchor_pos[1];
    (dx * c + dy * s, -dx * s + dy * c)
}

fn corridor_point(
    anchor_pos: [f64; 3],
    anchor_yaw: f64,
    s_along: f64,
    lat: f64,
    z: f64,
) -> [f64; 3] {
    let c = anchor_yaw.cos();
    let s = anchor_yaw.sin();
    [
        anchor_pos[0] + s_along * c - lat * s,
        anchor_pos[1] + s_along * s + lat * c,
        z,
    ]
}

#[allow(clippy::too_many_arguments)]
fn collect_virtual_carrots<S: NavScene>(
    scene: &mut S,
    pos: [f64; 3],
    yaw: f64,
    anchor_pos: [f64; 3],
    anchor: f64,
    preferred_side: f64,
    geofence: &GeofenceStore,
    mono_s: f64,
    support_height_m: f64,
) -> Vec<([f64; 3], bool)> {
    let (s_cur, lat_err) = corridor_frame(anchor_pos, anchor, pos);
    let side_sign = if lat_err.abs() > CORRIDOR_REJOIN_TOL_M {
        lat_err.signum()
    } else if preferred_side < 0.0 {
        -1.0
    } else {
        1.0
    };
    let center_dists = [2.6, 1.8, 3.4, 1.4];
    let lateral_dists = [2.4, 1.8, 3.0];
    // Interleave near and wide lateral bands so +-0.6 m behind wide obstacles cannot starve outer lanes.
    let corridor_offsets = [
        0.6 * side_sign,
        1.4 * side_sign,
        -0.6 * side_sign,
        -1.4 * side_sign,
        1.0 * side_sign,
        -1.0 * side_sign,
        2.0 * side_sign,
        -2.0 * side_sign,
    ];
    let local_offsets = [
        0.0,
        0.6 * side_sign,
        1.4 * side_sign,
        -0.6 * side_sign,
        -1.4 * side_sign,
        2.0 * side_sign,
        -2.0 * side_sign,
    ];

    let mut out = Vec::with_capacity(MAX_CARROT_PLANS_PER_TICK);
    let push_if_clear = |g: &ScanGridView<'_>,
                         mut cand: [f64; 3],
                         is_centerline: bool,
                         out: &mut Vec<([f64; 3], bool)>|
     -> bool {
        if out.len() >= MAX_CARROT_PLANS_PER_TICK {
            return false;
        }
        cand[2] = surface_z_along(g, pos, [cand[0], cand[1]], support_height_m);
        if out
            .iter()
            .any(|(p, _)| (p[0] - cand[0]).hypot(p[1] - cand[1]) < 0.20)
        {
            return false;
        }
        if g.pose_clear(cand, anchor) && !g.prediction_intersects(cand, anchor, cand, anchor) {
            out.push((cand, is_centerline));
            return true;
        }
        false
    };

    scene.with_predicted_grid_view(pos, yaw, geofence, false, mono_s, |view| {
        let Some(g) = view else {
            return;
        };
        if lat_err.abs() <= MAX_CORRIDOR_REJOIN_LAT_M {
            let mut center_count = 0usize;
            for &fwd in &center_dists {
                if center_count >= MAX_CENTER_CARROTS {
                    break;
                }
                if push_if_clear(
                    &g,
                    corridor_point(anchor_pos, anchor, s_cur + fwd, 0.0, pos[2]),
                    true,
                    &mut out,
                ) {
                    center_count += 1;
                }
            }
            for &lat in &corridor_offsets {
                if out.len() >= MAX_CARROT_PLANS_PER_TICK {
                    break;
                }
                for &fwd in &lateral_dists {
                    if push_if_clear(
                        &g,
                        corridor_point(anchor_pos, anchor, s_cur + fwd, lat, pos[2]),
                        false,
                        &mut out,
                    ) {
                        break;
                    }
                }
            }
        }
        if out.len() < MAX_CARROT_PLANS_PER_TICK {
            for &lat in &local_offsets {
                if out.len() >= MAX_CARROT_PLANS_PER_TICK {
                    break;
                }
                for &fwd in &lateral_dists {
                    if push_if_clear(
                        &g,
                        corridor_point(pos, anchor, fwd, lat, pos[2]),
                        false,
                        &mut out,
                    ) {
                        break;
                    }
                }
            }
        }
    });
    out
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
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    path: &[[f64; 3]],
    cmd_speed: f64,
    max_vx: f64,
    max_wz: f64,
) -> (LtNavTwist, f64) {
    let mut closest = 0usize;
    let mut best_d = f64::INFINITY;
    for (i, p) in path.iter().enumerate() {
        let d = (p[0] - pos[0]).hypot(p[1] - pos[1]);
        if d < best_d {
            best_d = d;
            closest = i;
        }
    }

    let mut look = path
        .get(closest + 1)
        .copied()
        .unwrap_or(*path.last().unwrap_or(&pos));
    let mut accum = 0.0;
    let mut prev = path[closest];
    for &p in path.iter().skip(closest + 1) {
        accum += (p[0] - prev[0]).hypot(p[1] - prev[1]);
        let seg_yaw = (p[1] - pos[1]).atan2(p[0] - pos[0]);
        // Sweep from current yaw so turning toward a lookahead waypoint cannot graze an inside corner.
        if g.inflate_occupancy_segment(pos, yaw, p, seg_yaw) == 0
            && !g.prediction_intersects(pos, yaw, p, seg_yaw)
        {
            look = p;
        } else {
            break;
        }
        if accum >= PATH_LOOKAHEAD_M {
            break;
        }
        prev = p;
    }

    let target_yaw = (look[1] - pos[1]).atan2(look[0] - pos[0]);
    let err = normalize_angle(target_yaw - yaw);
    if err.abs() > PIVOT_ERR_RAD {
        return (
            LtNavTwist {
                vx: 0.0,
                vy: 0.0,
                wz: (max_wz.min(0.85)) * err.signum(),
            },
            err,
        );
    }

    let vx = (cmd_speed * err.cos().clamp(0.22, 1.0)).min(max_vx);
    let wz = (1.9 * err).clamp(-max_wz, max_wz);
    (LtNavTwist { vx, vy: 0.0, wz }, err)
}

#[allow(clippy::too_many_arguments)]
fn select_3d_steer_arc(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    anchor_yaw: f64,
    anchor_pos: [f64; 3],
    anchor_clear: bool,
    cmd_speed: f64,
    op_wz: f64,
    preferred_side: f64,
    max_vx: f64,
    max_vy: f64,
    max_wz: f64,
    reaction_s: f64,
    step_dt: f64,
    linear_decel: f64,
    yaw_decel: f64,
    support_height_m: f64,
) -> Option<(LtNavTwist, Vec<[f64; 3]>, f64)> {
    let mut candidates: Vec<(LtNavTwist, f64, bool)> = Vec::with_capacity(28);
    for &wz_frac in &[0.15, -0.15, 0.30, -0.30, 0.55, -0.55, 0.80, -0.80, 1.0, -1.0] {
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
                vx: (cmd_speed * 0.30).min(max_vx),
                vy: (cmd_speed * 0.55 * side).clamp(-max_vy, max_vy),
                wz: 0.0,
            },
            side,
            false,
        ));
        candidates.push((
            LtNavTwist {
                vx: 0.0,
                vy: (cmd_speed * 0.60 * side).clamp(-max_vy, max_vy),
                wz: 0.0,
            },
            side,
            false,
        ));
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

    let cur_yaw_err = normalize_angle(anchor_yaw - yaw).abs();
    let (_, cur_lat) = corridor_frame(anchor_pos, anchor_yaw, pos);
    let anc_c = anchor_yaw.cos();
    let anc_s = anchor_yaw.sin();
    let mut best: Option<(f64, LtNavTwist, Vec<[f64; 3]>, f64)> = None;
    for (cand, side, is_pivot) in candidates {
        if !cmd_braking_safe(
            g,
            pos,
            yaw,
            cand,
            reaction_s,
            step_dt,
            linear_decel,
            yaw_decel,
        ) {
            continue;
        }

        let (free_dist, end_pos, end_yaw, anchor_fwd, preview) = if is_pivot {
            let probe_yaw = normalize_angle(yaw + 0.78 * side);
            if normalize_angle(probe_yaw - anchor_yaw).abs() > MAX_DETOUR_HEADING_RAD {
                continue;
            }
            let mut open = 0.0;
            let mut pts = vec![pos];
            let mut prev = pos;
            let mut z = pos[2];
            let c = probe_yaw.cos();
            let s = probe_yaw.sin();
            for step in 1..=10 {
                let d = step as f64 * 0.15;
                let nx = pos[0] + d * c;
                let ny = pos[1] + d * s;
                z = g.follow_surface_z(nx, ny, z, support_height_m, 0.11);
                let p = [nx, ny, z];
                if g.cylinder_occupancy(p, probe_yaw) != 0
                    || g.prediction_intersects(prev, probe_yaw, p, probe_yaw)
                {
                    break;
                }
                open = d;
                pts.push(p);
                prev = p;
            }
            if open < MIN_PIVOT_OPEN_M {
                continue;
            }
            // Pivot scores below forward-moving arcs unless close-range arcs are blocked.
            (open * 0.55, pos, probe_yaw, 0.0, pts)
        } else {
            let travel_yaw = normalize_angle(yaw + cand.vy.atan2(cand.vx));
            if normalize_angle(travel_yaw - anchor_yaw).abs() > MAX_DETOUR_HEADING_RAD {
                continue;
            }
            let is_pure_sidestep = cand.vx.abs() < 0.05 && cand.vy.abs() > 0.05;
            let min_dist = if is_pure_sidestep {
                (cmd_speed * 0.65).clamp(0.35, 0.55)
            } else {
                MIN_ARC_FREE_M
            };
            let (dist, end_pos, end_yaw, pts) =
                rollout_arc(g, pos, yaw, cand, 1.40, support_height_m);
            let fwd_prog = (end_pos[0] - pos[0]) * anc_c + (end_pos[1] - pos[1]) * anc_s;
            if fwd_prog < -MAX_DETOUR_BACKTRACK_M
                || dist < min_dist
                || (is_pure_sidestep
                    && !ray_is_clear(g, end_pos, yaw, MIN_ARC_FREE_M, support_height_m))
            {
                continue;
            }
            (dist, end_pos, end_yaw, fwd_prog, pts)
        };

        let fwd_bonus = if is_pivot {
            0.0
        } else {
            0.25 * (cand.vx / cmd_speed.max(0.1)) + 0.30 * (anchor_fwd / 1.40).clamp(-0.5, 1.0)
        };
        let turn_penalty = 0.22 * (cand.wz.abs() / max_wz.max(0.2));
        let side_bonus = if !anchor_clear && preferred_side != 0.0 && (side * preferred_side) > 0.0 {
            0.25
        } else {
            0.0
        };
        let op_yaw_bonus = if op_wz.abs() > 0.08 && (side * op_wz) > 0.0 {
            0.35
        } else {
            0.0
        };
        let anchor_align_bonus = if anchor_clear {
            let end_yaw_err = normalize_angle(anchor_yaw - end_yaw).abs();
            0.55 * (cur_yaw_err - end_yaw_err)
        } else {
            0.0
        };
        let corridor_bonus = if anchor_clear && cur_lat.abs() <= MAX_CORRIDOR_REJOIN_LAT_M {
            let (_, end_lat) = corridor_frame(anchor_pos, anchor_yaw, end_pos);
            0.25 * (cur_lat.abs() - end_lat.abs()).clamp(-0.6, 0.6)
        } else {
            0.0
        };
        let score = free_dist
            + fwd_bonus
            - turn_penalty
            + side_bonus
            + op_yaw_bonus
            + anchor_align_bonus
            + corridor_bonus;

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
    max_dist_m: f64,
    support_height_m: f64,
) -> (f64, [f64; 3], f64, Vec<[f64; 3]>) {
    let speed = linear_speed(cmd);
    if speed <= 1e-4 {
        return (0.0, pos, yaw, vec![pos]);
    }
    let dt_lin = LOOKAHEAD_STEP_M / speed;
    let dt_ang = if cmd.wz.abs() > 1e-3 {
        0.22 / cmd.wz.abs()
    } else {
        0.50
    };
    let dt = dt_lin.min(dt_ang).clamp(0.05, 0.45);
    let step_xy = speed * dt;
    let max_dz = (step_xy * 0.36 + 0.06).min(0.20);
    let mut x = pos[0];
    let mut y = pos[1];
    let mut z = pos[2];
    let mut psi = yaw;
    let mut dist = 0.0;
    let mut turned = 0.0;
    let mut pts = Vec::with_capacity(17);
    pts.push(pos);
    for _ in 0..16 {
        let prev = [x, y, z];
        let prev_psi = psi;
        let c = psi.cos();
        let s = psi.sin();
        let dx = (c * cmd.vx - s * cmd.vy) * dt;
        let dy = (s * cmd.vx + c * cmd.vy) * dt;
        x += dx;
        y += dy;
        let dpsi = cmd.wz * dt;
        psi = normalize_angle(psi + dpsi);
        z = g.follow_surface_z(x, y, z, support_height_m, max_dz);
        let next = [x, y, z];
        if g.cylinder_occupancy(next, psi) != 0 || g.prediction_intersects(prev, prev_psi, next, psi)
        {
            break;
        }
        dist += dx.hypot(dy);
        turned += dpsi.abs();
        pts.push(next);
        if dist >= max_dist_m || turned >= 1.65 {
            break;
        }
    }
    let end_pos = pts.last().copied().unwrap_or(pos);
    (dist, end_pos, psi, pts)
}

#[allow(clippy::too_many_arguments)]
fn select_margin_escape(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    anchor: f64,
    preferred_side: f64,
    measured: LtNavTwist,
    measured_valid: bool,
    recovery_speed_mps: f64,
    min_motion_speed_mps: f64,
    max_vx: f64,
    max_vy: f64,
    reaction_s: f64,
    linear_decel: f64,
    support_height_m: f64,
) -> Option<(LtNavTwist, [f64; 3])> {
    let base_speed = recovery_speed_mps
        .clamp(0.12, 0.30)
        .min(max_vx.max(max_vy));
    if !base_speed.is_finite() || base_speed < min_motion_speed_mps {
        return None;
    }
    let measured_speed = if measured_valid {
        linear_speed(measured)
    } else {
        0.0
    };
    let near_stationary = !measured_valid || (measured_speed <= 0.10 && measured.wz.abs() <= 0.15);
    let c = yaw.cos();
    let s = yaw.sin();
    let anc_c = anchor.cos();
    let anc_s = anchor.sin();

    let mut best: Option<(f64, LtNavTwist, [f64; 3])> = None;
    for k in 0..12 {
        let ang = (k as f64) * std::f64::consts::FRAC_PI_6;
        let mut vx = (base_speed * ang.cos()).clamp(-max_vx, max_vx);
        let mut vy = (base_speed * ang.sin()).clamp(-max_vy, max_vy);
        let mut spd = vx.hypot(vy);
        if spd < min_motion_speed_mps || spd <= 1e-6 {
            continue;
        }
        if spd > recovery_speed_mps && recovery_speed_mps > 0.0 {
            let scale = recovery_speed_mps / spd;
            vx *= scale;
            vy *= scale;
            spd = recovery_speed_mps;
        }
        let align_dot = if measured_speed > 1e-6 {
            (measured.vx * vx + measured.vy * vy) / (measured_speed * spd)
        } else {
            0.0
        };
        let aligned_escape = measured_valid
            && measured_speed <= recovery_speed_mps + 0.10
            && measured.wz.abs() <= 0.15
            && align_dot >= 0.85;
        if !near_stationary && !aligned_escape {
            continue;
        }
        let check_speed = spd.max(measured_speed);
        let stop_time = if linear_decel.is_finite() && linear_decel > 0.0 {
            check_speed / linear_decel
        } else {
            0.0
        };
        if check_speed * (reaction_s + 0.5 * stop_time) > 0.48 {
            continue;
        }
        let proj_dist = (check_speed * (reaction_s + stop_time)).clamp(0.20, 0.48);
        let wvx = c * vx - s * vy;
        let wvy = s * vx + c * vy;
        let end_pos = [
            pos[0] + wvx * (proj_dist / spd),
            pos[1] + wvy * (proj_dist / spd),
            pos[2],
        ];
        if !g.boundary_departure_free(pos, yaw, end_pos)
            || g.cylinder_occupancy(end_pos, yaw) != 0
            || g.prediction_intersects(pos, yaw, end_pos, yaw)
        {
            continue;
        }
        let dx = end_pos[0] - pos[0];
        let dy = end_pos[1] - pos[1];
        let fwd_prog = dx * anc_c + dy * anc_s;
        let lat_prog = if preferred_side != 0.0 {
            (-dx * anc_s + dy * anc_c) * preferred_side
        } else {
            0.0
        };
        let open_bonus = if ray_is_clear(g, end_pos, wvy.atan2(wvx), 0.50, support_height_m) {
            0.40
        } else {
            0.0
        };
        let align_bonus = if measured_speed > 0.05 {
            0.25 * align_dot
        } else {
            0.0
        };
        let score = fwd_prog + 0.55 * lat_prog + open_bonus + align_bonus;
        if best.as_ref().is_none_or(|b| score > b.0) {
            best = Some((score, LtNavTwist { vx, vy, wz: 0.0 }, end_pos));
        }
    }
    best.map(|(_, cmd, end_pos)| (cmd, end_pos))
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

    // After rounding a centered pillar, robot rejoins the original line and aligns heading.
    #[test]
    fn recovers_corridor_and_heading() {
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
        let mut last_active = true;

        for step in 0..130 {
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
            last_active = out.active;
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
            if pos[0] > 3.8 && !out.active {
                break;
            }
        }

        assert!(max_abs_y > 0.40, "expected lateral detour, max_abs_y={max_abs_y:.3}");
        assert!(pos[0] > 3.8, "expected forward recovery beyond x=3.8, got x={:.3}", pos[0]);
        assert!(pos[1].abs() < 0.25, "expected corridor rejoin |y|<0.25, got y={:.3}", pos[1]);
        assert!(yaw.abs() < 0.18, "expected heading alignment |yaw|<0.18, got yaw={yaw:.3}");
        assert!(!last_active, "expected assist to exit once recovered");
    }

    // Close-range obstacle detour still rejoins the original corridor line and heading.
    #[test]
    fn recovers_after_close_obstacle() {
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

        for step in 0..150 {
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
                "collided with close obstacle at pos={pos:?}"
            );
            if pos[0] > 3.2 && !out.active {
                break;
            }
        }

        assert!(pos[0] > 3.2, "expected recovery past x=3.2, got x={:.3}", pos[0]);
        assert!(pos[1].abs() < 0.25, "expected corridor rejoin |y|<0.25, got y={:.3}", pos[1]);
        assert!(yaw.abs() < 0.18, "expected heading alignment |yaw|<0.18, got yaw={yaw:.3}");
    }

    // Alongside a long parallel barrier, robot realigns heading instead of drifting diagonally.
    #[test]
    fn parallel_barrier_realigns_heading() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = TeleopAvoidPlanner::default();

        let mut pts = Vec::new();
        for ix in 14..=60 {
            for iy in -1..=1 {
                for iz in 2..=7 {
                    pts.push([ix as f32 * 0.10, iy as f32 * 0.10, iz as f32 * 0.10]);
                }
            }
        }
        let cloud = make_cloud(&pts, 1.0);
        scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

        let mut pos = [0.0_f64, 0.0, 0.0];
        let mut yaw = 0.0_f64;
        let mut measured = LtNavTwist::default();
        let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };

        for step in 0..100 {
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
            if pos[0] >= 1.4 {
                assert!(pos[1].abs() > 0.25, "collided with barrier at pos={pos:?}");
            }
            if pos[0] > 2.4 && !out.active {
                break;
            }
        }

        assert!(pos[0] > 2.2, "expected forward travel beside barrier, got x={:.3}", pos[0]);
        assert!(yaw.abs() < 0.18, "expected parallel heading |yaw|<0.18, got yaw={yaw:.3}");
    }

    // Manual operator yaw clears both anchor_yaw and anchor_pos immediately.
    #[test]
    fn manual_yaw_cancels_anchor() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = TeleopAvoidPlanner::default();

        let cloud = make_cloud(&pillar_points(1.4, 0.0, 0.16), 1.0);
        scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

        let out1 = planner.assist(
            LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 },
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
        assert!(out1.active);
        assert!(planner.anchor_yaw.is_some());
        assert!(planner.anchor_pos.is_some());

        let turn_cmd = LtNavTwist { vx: 0.4, vy: 0.0, wz: 0.5 };
        let out2 = planner.assist(
            turn_cmd,
            [0.1, 0.0, 0.0],
            0.0,
            LtNavTwist::default(),
            true,
            1.1,
            &cfg,
            &mut scene,
            &geofence,
            None,
        );
        assert!(planner.anchor_yaw.is_none());
        assert!(planner.anchor_pos.is_none());
        assert!(!out2.active);
        assert!((out2.cmd.wz - 0.5).abs() < 1e-9);
    }

    // Wide obstacle with clear floor behind must still retain lateral virtual carrots and bypass it.
    #[test]
    fn wide_desk_uses_lateral_carrot() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = TeleopAvoidPlanner::default();

        let mut pts = Vec::new();
        for ix in 13..=16 {
            for iy in -8..=8 {
                for iz in 2..=7 {
                    pts.push([ix as f32 * 0.10, iy as f32 * 0.10, iz as f32 * 0.10]);
                }
            }
        }
        let cloud = make_cloud(&pts, 1.0);
        scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

        let carrots = collect_virtual_carrots(
            &mut scene,
            [0.0, 0.0, 0.0],
            0.0,
            [0.0, 0.0, 0.0],
            0.0,
            0.0,
            &geofence,
            1.0,
            0.38,
        );
        assert!(
            carrots.iter().any(|&(c, is_c)| !is_c && c[1].abs() > 0.30),
            "expected lateral bypass carrots alongside centerline, got {carrots:?}"
        );

        let mut pos = [0.0_f64, 0.0, 0.0];
        let mut yaw = 0.0_f64;
        let mut measured = LtNavTwist::default();
        let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };

        for step in 0..160 {
            let t = 1.0 + (step as f64) * 0.1;
            let out = planner.assist(
                op, pos, yaw, measured, true, t, &cfg, &mut scene, &geofence, None,
            );
            let c = yaw.cos();
            let s = yaw.sin();
            pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
            pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
            yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
            measured = out.cmd;
            if pos[0] >= 1.25 && pos[0] <= 1.65 {
                assert!(pos[1].abs() > 0.80, "collided with wide desk at pos={pos:?}");
            }
            if pos[0] > 2.6 && !out.active {
                break;
            }
        }
        assert!(pos[0] > 2.5, "expected robot to bypass wide desk, got x={:.3}", pos[0]);
    }

    // Longitudinal partition separating parallel lane from centerline realigns heading and exits cleanly.
    #[test]
    fn partition_wall_realigns_and_exits() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = TeleopAvoidPlanner::default();

        let mut pts = Vec::new();
        // Front block at x=1.2, y in [-1.8, 0.4] plus thin partition y=0.40 for x in [1.2, 6.0].
        for iy in -18..=4 {
            for iz in 2..=7 {
                pts.push([1.2, iy as f32 * 0.10, iz as f32 * 0.10]);
            }
        }
        for ix in 12..=60 {
            for iz in 2..=7 {
                pts.push([ix as f32 * 0.10, 0.40, iz as f32 * 0.10]);
            }
        }
        let cloud = make_cloud(&pts, 1.0);
        scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

        let mut pos = [0.0_f64, 0.0, 0.0];
        let mut yaw = 0.0_f64;
        let mut measured = LtNavTwist::default();
        let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };
        let mut exited_parallel = false;

        for step in 0..140 {
            let t = 1.0 + (step as f64) * 0.1;
            let out = planner.assist(
                op, pos, yaw, measured, true, t, &cfg, &mut scene, &geofence, None,
            );
            let c = yaw.cos();
            let s = yaw.sin();
            pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
            pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
            yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
            measured = out.cmd;
            if pos[0] > 1.8 && pos[1] > 0.55 && !out.active {
                exited_parallel = true;
                break;
            }
        }

        assert!(exited_parallel, "expected parallel realign & exit alongside partition, pos={pos:?}, yaw={yaw:.3}");
        assert!(yaw.abs() < 0.10, "expected heading aligned |yaw|<0.10, got yaw={yaw:.3}");
    }

    // Full 1.0 m/s stick facing a close 0.95 m obstacle smoothly scales speed via braking_scale instead of stalling.
    #[test]
    fn close_full_stick_slows_and_detours() {
        let mut cfg = NavdConfig::default();
        cfg.teleop_max_speed_mps = 1.0;
        cfg.teleop_max_yaw_rate = 1.0;
        cfg.smoother_x_decel_mps2 = Some(4.0);
        cfg.smoother_y_decel_mps2 = Some(4.0);
        cfg.smoother_yaw_decel_rad_s2 = Some(4.0);
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = TeleopAvoidPlanner::default();

        let cloud = make_cloud(&pillar_points(0.95, 0.0, 0.15), 1.0);
        scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

        let mut pos = [0.0_f64, 0.0, 0.0];
        let mut yaw = 0.0_f64;
        let mut measured = LtNavTwist::default();
        let op = LtNavTwist { vx: 1.0, vy: 0.0, wz: 0.0 };

        for step in 0..120 {
            let t = 1.0 + (step as f64) * 0.1;
            let out = planner.assist(
                op, pos, yaw, measured, true, t, &cfg, &mut scene, &geofence, None,
            );
            assert!(out.active || pos[0] > 1.8, "unexpected stall near close obstacle at step={step} pos={pos:?}");
            let c = yaw.cos();
            let s = yaw.sin();
            pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
            pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
            yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
            measured = out.cmd;
            assert!(
                (pos[0] - 0.95).hypot(pos[1]) > 0.28,
                "collided with close pillar under 1.0 m/s stick at pos={pos:?}"
            );
            if pos[0] > 2.2 {
                break;
            }
        }
        assert!(pos[0] > 2.1, "expected smooth scaled bypass past x=2.1, got x={:.3}", pos[0]);
    }

    // 1.25 m narrow corridor with offset obstacle exits with |yaw|<0.10 and avoids wall-to-wall ping-pong.
    #[test]
    fn narrow_corridor_no_pingpong_and_sidestep() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = TeleopAvoidPlanner::default();

        let mut pts = Vec::new();
        // Corridor walls at y = +-0.63 (1.26 m clear width) over x in [-1.0, 6.0].
        for ix in -10..=60 {
            for iz in 2..=7 {
                pts.push([ix as f32 * 0.10, 0.63, iz as f32 * 0.10]);
                pts.push([ix as f32 * 0.10, -0.63, iz as f32 * 0.10]);
            }
        }
        pts.extend(pillar_points(1.4, -0.22, 0.12));
        let cloud = make_cloud(&pts, 1.0);
        scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

        let mut pos = [0.0_f64, 0.0, 0.0];
        let mut yaw = 0.0_f64;
        let mut measured = LtNavTwist::default();
        let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };
        let mut post_exit_clean = 0usize;

        for step in 0..160 {
            let t = 1.0 + (step as f64) * 0.1;
            let out = planner.assist(
                op, pos, yaw, measured, true, t, &cfg, &mut scene, &geofence, None,
            );
            let c = yaw.cos();
            let s = yaw.sin();
            pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
            pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
            yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
            measured = out.cmd;
            assert!(pos[1].abs() < 0.38, "hit corridor wall at pos={pos:?}");
            assert!((pos[0] - 1.4).hypot(pos[1] + 0.22) > 0.25, "hit offset obstacle at pos={pos:?}");
            if pos[0] > 2.4 && !out.active {
                post_exit_clean += 1;
                if post_exit_clean >= 8 {
                    break;
                }
            } else {
                post_exit_clean = 0;
            }
        }

        assert!(post_exit_clean >= 8, "expected ping-pong-free exit in narrow corridor, pos={pos:?}, yaw={yaw:.3}");
        assert!(yaw.abs() < 0.10, "expected |yaw|<0.10 in narrow corridor, got yaw={yaw:.3}");
    }

    // 1.80 m wide desk with lagged RL-like yaw response bypasses without stalling and rejoins centerline.
    #[test]
    fn wide_desk_laggy_yaw_no_stall() {
        let mut cfg = NavdConfig::default();
        cfg.collision_cylinder_radius_m = 0.31;
        cfg.collision_cylinder_offset_m = 0.17;
        cfg.smoother_x_decel_mps2 = Some(4.0);
        cfg.smoother_y_decel_mps2 = Some(4.0);
        cfg.smoother_yaw_decel_rad_s2 = Some(4.0);
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = TeleopAvoidPlanner::default();

        let mut pts = Vec::new();
        for ix in 18..=22 {
            for iy in -9..=9 {
                for iz in 2..=8 {
                    pts.push([ix as f32 * 0.10, iy as f32 * 0.10, iz as f32 * 0.10]);
                }
            }
        }
        scene.ingest_cloud([0.0, 0.0, 0.35], &make_cloud(&pts, 1.0), 1.0, 1.0);

        let mut pos = [0.0_f64, 0.0, 0.0];
        let mut yaw = 0.0_f64;
        let mut measured = LtNavTwist::default();
        let op = LtNavTwist { vx: 0.55, vy: 0.0, wz: 0.0 };

        for step in 0..240 {
            let t = 1.0 + (step as f64) * 0.1;
            if step % 5 == 0 {
                scene.ingest_cloud([pos[0], pos[1], pos[2] + 0.35], &make_cloud(&pts, t), t, t);
            }
            let out = planner.assist(
                op, pos, yaw, measured, true, t, &cfg, &mut scene, &geofence, None,
            );
            let actual_vx = 0.50 * measured.vx + 0.50 * out.cmd.vx;
            let actual_vy = 0.50 * measured.vy + 0.50 * out.cmd.vy;
            let actual_wz = 0.45 * measured.wz + 0.55 * out.cmd.wz;
            let c = yaw.cos();
            let s = yaw.sin();
            pos[0] += (c * actual_vx - s * actual_vy) * 0.1;
            pos[1] += (s * actual_vx + c * actual_vy) * 0.1;
            yaw = normalize_angle(yaw + actual_wz * 0.1);
            measured = LtNavTwist { vx: actual_vx, vy: actual_vy, wz: actual_wz };
            if pos[0] >= 1.78 && pos[0] <= 2.22 {
                assert!(pos[1].abs() > 1.15, "collided with 1.8 m desk at pos={pos:?}");
            }
            if pos[0] > 4.6 && !out.active {
                break;
            }
        }
        assert!(pos[0] > 4.5, "stalled before wide desk rejoin, pos={pos:?}");
        assert!(pos[1].abs() < 0.25, "expected centerline rejoin, pos={pos:?}");
        assert!(yaw.abs() < 0.12, "expected |yaw|<0.12 after exit, yaw={yaw:.3}");
    }

    // Tier 2 steer arc never picks a backward world sidestep near a desk corner.
    #[test]
    fn steer_arc_rejects_backward_sidestep() {
        let mut cfg = NavdConfig::default();
        cfg.collision_cylinder_radius_m = 0.31;
        cfg.collision_cylinder_offset_m = 0.17;
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut pts = Vec::new();
        for ix in 18..=22 {
            for iy in -9..=9 {
                for iz in 2..=8 {
                    pts.push([ix as f32 * 0.10, iy as f32 * 0.10, iz as f32 * 0.10]);
                }
            }
        }
        scene.ingest_cloud([1.18, -0.58, 0.35], &make_cloud(&pts, 1.0), 1.0, 1.0);

        let pos = [1.18, -0.58, 0.0];
        let yaw = -0.83;
        let chosen = scene.with_grid_view(pos, yaw, &geofence, false, |view| {
            let g = view.expect("grid view");
            select_3d_steer_arc(
                &g, pos, yaw, 0.0, [0.0, 0.0, 0.0], false, 0.55, 0.0, -1.0,
                0.8, 0.4, 1.0, 0.35, 0.10, 4.0, 4.0, 0.38,
            )
        });
        if let Some((cmd, preview, _)) = chosen {
            let end = *preview.last().unwrap();
            assert!(end[0] >= pos[0] - MAX_DETOUR_BACKTRACK_M, "backward arc picked: {end:?}");
            if linear_speed(cmd) > 1e-3 {
                let travel = normalize_angle(yaw + cmd.vy.atan2(cmd.vx));
                assert!(travel.abs() <= MAX_DETOUR_HEADING_RAD, "backward cmd travel={travel:.3}");
            }
        }
    }

    // Grazing the outer inflated margin halo escapes cleanly via boundary_departure_free instead of deadlocking.
    #[test]
    fn margin_graze_escapes_without_deadlock() {
        use crate::navd::build_final_eval_input;
        use lingtu_nav_core::control::evaluate_final_safety_with_grid;

        let mut cfg = NavdConfig::default();
        cfg.collision_cylinder_radius_m = 0.31;
        cfg.collision_cylinder_offset_m = 0.17;
        cfg.smoother_x_decel_mps2 = Some(4.0);
        cfg.smoother_y_decel_mps2 = Some(4.0);
        cfg.smoother_yaw_decel_rad_s2 = Some(4.0);
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut pts = Vec::new();
        for ix in 18..=22 {
            for iy in -9..=9 {
                for iz in 2..=8 {
                    pts.push([ix as f32 * 0.10, iy as f32 * 0.10, iz as f32 * 0.10]);
                }
            }
        }
        let pos = [1.60, -1.05, 0.0];
        let yaw = -1.00;
        scene.ingest_cloud([pos[0], pos[1], 0.35], &make_cloud(&pts, 1.0), 1.0, 1.0);

        let grazed = scene.with_grid_view(pos, yaw, &geofence, false, |v| {
            v.is_some_and(|g| g.cylinder_occupancy(pos, yaw) != 0)
        });
        assert!(grazed, "test setup expects rear cylinder inside inflated corner margin");

        let mut planner = TeleopAvoidPlanner::default();
        let op = LtNavTwist { vx: 0.55, vy: 0.0, wz: 0.0 };
        let measured = LtNavTwist::default();
        let out = planner.assist(op, pos, yaw, measured, true, 1.0, &cfg, &mut scene, &geofence, None);
        assert!(out.active);
        assert!(out.margin_escaping);
        assert_eq!(out.reason, "teleop_3d_escape");
        assert_eq!(out.cmd.wz, 0.0);

        let eval_in = build_final_eval_input(
            &cfg,
            lingtu_zenoh_bus::generated::enums::NavigationControlMode::TELEOP_AVOID,
            false,
            false,
            false,
            false,
            out.cmd,
            measured,
            true,
            Some((pos, yaw)),
            None,
            out.margin_escaping,
        );
        let dec = scene.with_grid_view(pos, yaw, &geofence, out.margin_escaping, |v| {
            evaluate_final_safety_with_grid(&eval_in, v.as_ref())
        });
        assert_eq!(dec.stopped, 0, "expected final safety margin escape to allow exit, reason={}", dec.reason_code);
        assert!(linear_speed(dec.cmd) > 0.05);
    }

    // Ultra-wide 2.8 m desk preserves wide lateral virtual carrots (+/-1.4 m) and bypasses without starving.
    #[test]
    fn ultra_wide_desk_detour() {
        let mut cfg = NavdConfig::default();
        cfg.collision_cylinder_radius_m = 0.31;
        cfg.collision_cylinder_offset_m = 0.17;
        cfg.smoother_x_decel_mps2 = Some(4.0);
        cfg.smoother_y_decel_mps2 = Some(4.0);
        cfg.smoother_yaw_decel_rad_s2 = Some(4.0);
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);

        let mut pts = Vec::new();
        for ix in 13..=19 {
            for iy in -14..=14 {
                for iz in 2..=8 {
                    pts.push([ix as f32 * 0.10, iy as f32 * 0.10, iz as f32 * 0.10]);
                }
            }
        }
        scene.ingest_cloud([0.0, 0.0, 0.35], &make_cloud(&pts, 1.0), 1.0, 1.0);

        let carrots = collect_virtual_carrots(
            &mut scene,
            [0.4, 0.0, 0.0],
            0.0,
            [0.4, 0.0, 0.0],
            0.0,
            1.0,
            &geofence,
            1.0,
            0.38,
        );
        assert!(
            carrots.iter().any(|(c, is_center)| !is_center && c[1].abs() >= 1.3),
            "expected wide lateral carrot |y|>=1.3 for 2.8 m desk, got {carrots:?}"
        );

        let mut planner = TeleopAvoidPlanner::default();
        let mut pos = [0.0_f64, 0.0, 0.0];
        let mut yaw = 0.0_f64;
        let mut measured = LtNavTwist::default();
        let op = LtNavTwist { vx: 0.55, vy: 0.0, wz: 0.0 };
        let mut saw_detour = false;
        for step in 0..280 {
            let t = 1.0 + (step as f64) * 0.1;
            let out = planner.assist(
                op, pos, yaw, measured, true, t, &cfg, &mut scene, &geofence, None,
            );
            if out.reason == "teleop_3d_detour" {
                saw_detour = true;
            }
            let c = yaw.cos();
            let s = yaw.sin();
            pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
            pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
            yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
            measured = out.cmd;
            if pos[0] > 4.6 && !out.active {
                break;
            }
        }
        assert!(saw_detour, "expected teleop_3d_detour on 2.8 m desk");
        assert!(pos[0] > 4.5, "stalled before clearing 2.8 m desk, pos={pos:?}");
    }

    // Confirmed MotionLayer predicted pedestrian volume triggers proactive detour in teleop_avoid.
    #[test]
    fn detours_around_predicted_pedestrian() {
        let mut cfg = NavdConfig::default();
        cfg.collision_cylinder_radius_m = 0.31;
        cfg.collision_cylinder_offset_m = 0.17;
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = TeleopAvoidPlanner::default();

        // Warm up free rays across the corridor before feeding the crossing actor
        // so MotionLayer marks vacated corridor cells Free and confirms the dynamic track.
        let origin = [0.0, 0.0, 0.35];
        let mut wall_pts = Vec::new();
        for iy in -25..=25 {
            for iz in 2..=12 {
                wall_pts.push([4.8_f32, iy as f32 * 0.10, iz as f32 * 0.10]);
            }
        }
        for warm in 0..3 {
            let t = 0.2 * (warm + 1) as f64;
            scene.ingest_cloud(origin, &make_cloud(&wall_pts, t), t, t);
        }
        for frame in 0..5 {
            let t = 1.0 + (frame as f64) * 0.2;
            let py = -1.0_f32 + (frame as f32) * 0.25;
            let mut pts = wall_pts.clone();
            for ix in -1..=1 {
                for iy in -1..=1 {
                    for iz in 2..=12 {
                        pts.push([1.5 + ix as f32 * 0.08, py + iy as f32 * 0.08, iz as f32 * 0.10]);
                    }
                }
            }
            scene.ingest_cloud(origin, &make_cloud(&pts, t), t, t);
        }
        assert!(
            scene.predicted_volume_count() > 0,
            "expected MotionLayer to produce predicted_volumes"
        );

        let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };
        let out = planner.assist(
            op,
            [0.0, 0.0, 0.0],
            0.0,
            LtNavTwist::default(),
            true,
            1.85,
            &cfg,
            &mut scene,
            &geofence,
            None,
        );
        assert!(out.active, "expected proactive teleop_avoid activation for predicted pedestrian: {out:?}");
        assert!(
            out.cmd.wz.abs() > 0.05 || out.cmd.vy.abs() > 0.05,
            "expected steering/sidestep around predicted pedestrian, got {out:?}"
        );
    }

    // Continuous 14-deg uphill ramp is followed smoothly in Z instead of false-blocking as an obstacle.
    #[test]
    fn uphill_ramp_stays_passthrough() {
        let mut cfg = NavdConfig::default();
        cfg.collision_cylinder_radius_m = 0.31;
        cfg.collision_cylinder_offset_m = 0.17;
        cfg.octo_options.support_height_m = 0.39;
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = TeleopAvoidPlanner::default();

        let slope = 14.0_f32.to_radians().tan();
        let mut pts = Vec::new();
        for ix in -6..=60 {
            let x = ix as f32 * 0.05;
            let z = if x <= 0.40 { 0.0 } else { (x - 0.40) * slope };
            for iy in -16..=16 {
                pts.push([x, iy as f32 * 0.05, z]);
            }
        }
        scene.ingest_cloud([0.0, 0.0, 0.35], &make_cloud(&pts, 1.0), 1.0, 1.0);

        let op = LtNavTwist { vx: 0.50, vy: 0.0, wz: 0.0 };
        let out = planner.assist(
            op,
            [0.0, 0.0, 0.39],
            0.0,
            LtNavTwist::default(),
            true,
            1.1,
            &cfg,
            &mut scene,
            &geofence,
            None,
        );
        assert!(
            !out.active,
            "14-deg continuous uphill ramp must stay passthrough, got {out:?}"
        );
        assert!((out.cmd.vx - 0.50).abs() < 1e-6);
    }

    // Confirmed sub-ground drop-off rays overlay a negative-obstacle barrier that blocks forward passthrough and final safety.
    #[test]
    fn dropoff_edge_blocks_forward_carrot() {
        use crate::navd::build_final_eval_input;
        use lingtu_nav_core::control::evaluate_final_safety_with_grid;

        let mut cfg = NavdConfig::default();
        cfg.collision_cylinder_radius_m = 0.31;
        cfg.collision_cylinder_offset_m = 0.17;
        cfg.octo_options.support_height_m = 0.39;
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = TeleopAvoidPlanner::default();

        let mut pts = Vec::new();
        for ix in -6..=20 {
            for iy in -12..=12 {
                pts.push([ix as f32 * 0.05, iy as f32 * 0.05, 0.0]);
            }
        }
        for ix in 28..=44 {
            for iy in -12..=12 {
                pts.push([ix as f32 * 0.05, iy as f32 * 0.05, -0.90]);
            }
        }
        scene.ingest_cloud([0.0, 0.0, 0.35], &make_cloud(&pts, 1.0), 1.0, 1.0);

        let op = LtNavTwist { vx: 0.60, vy: 0.0, wz: 0.0 };
        let pos = [0.65, 0.0, 0.39];
        let out = planner.assist(
            op,
            pos,
            0.0,
            LtNavTwist::default(),
            true,
            1.1,
            &cfg,
            &mut scene,
            &geofence,
            None,
        );
        assert!(
            out.active || out.cmd.vx < 0.59,
            "drop-off edge must prevent open passthrough over cliff: {out:?}"
        );

        let eval_in = build_final_eval_input(
            &cfg,
            lingtu_zenoh_bus::generated::enums::NavigationControlMode::TELEOP_AVOID,
            false,
            false,
            false,
            false,
            op,
            LtNavTwist { vx: 0.60, vy: 0.0, wz: 0.0 },
            true,
            Some((pos, 0.0)),
            None,
            false,
        );
        let dec = scene.with_predicted_grid_view(pos, 0.0, &geofence, false, 1.1, |v| {
            evaluate_final_safety_with_grid(&eval_in, v.as_ref())
        });
        assert!(
            dec.stopped != 0 || dec.cmd.vx < 0.60,
            "final safety must brake/limit forward drive toward cliff edge: {dec:?}"
        );
    }
}
