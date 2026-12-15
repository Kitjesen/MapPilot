//! Unified 3D ESDF + 3D MPPI local obstacle-avoidance assist for `teleop_avoid`.
//!
//! Keeps open-space teleop 1:1 responsive and, when a 3D obstacle or dynamic
//! prediction blocks the operator's forward lookahead on `ScanGridView`,
//! executes continuous 3D ESDF + 3D twin-cylinder MPPI (`Mppi3dController`)
//! guided by throttled lightweight virtual-carrot reference paths, with a
//! 3D swept-arc fallback. Every output passes `evaluate_final_safety_with_grid`.

use lingtu_nav_core::control::{linear_speed, LtNavCmdSafetyDecision, LtNavTwist};
use lingtu_nav_core::esdf_3d::LocalEsdf3d;
use lingtu_nav_core::mppi_3d::{Mppi3dConfig, Mppi3dController, Mppi3dStepOutcome};
use lingtu_nav_core::scan_grid::{ScanGridView, SupportQuery};

use crate::geofence::GeofenceStore;
use crate::navd::{combine_stair_pitch, normalize_angle, NavScene, NavdConfig};

#[cfg(test)]
use crate::navd::ObstacleScene3D;

const MIN_ASSIST_SPEED_MPS: f64 = 0.05;
const MANUAL_YAW_OVERRIDE_RPS: f64 = 0.15;
const MANUAL_DIR_CHANGE_RAD: f64 = 0.35;
const REJOIN_PROBE_PERIOD_S: f64 = 0.80;
const MIN_DETOUR_REPLAN_S: f64 = 0.70;
const SIDE_MEMORY_S: f64 = 1.5;
const LOOKAHEAD_STEP_M: f64 = 0.14;
const PATH_LOOKAHEAD_M: f64 = 0.75;
const CLEAR_ALIGN_TOL_RAD: f64 = 0.08;
const CORRIDOR_REJOIN_TOL_M: f64 = 0.18;
const MAX_CORRIDOR_REJOIN_LAT_M: f64 = 3.0;
const MAX_CARROT_PLANS_PER_TICK: usize = 4;
const MAX_CENTER_CARROTS: usize = 2;
const MAX_ASTAR_TRIES_PER_PLAN: usize = 2;
const REJOIN_BLOCKED_HOLD_S: f64 = 1.5;
const REJOIN_DWELL_S: f64 = 0.30;
const DEAD_END_RELEASE_S: f64 = 0.40;
const DEAD_END_CONFIRM_S: f64 = 0.20;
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
    pub using_spline: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct StoppedSearch {
    map_gen: u64,
    gf_rev: u64,
    pose_q: [i32; 4],
    op_cmd: LtNavTwist,
    astar_checked: bool,
}

#[derive(Default)]
pub struct TeleopAvoidPlanner {
    /// Committed turn sign (+1.0 = CCW/left, -1.0 = CW/right) to prevent oscillation.
    preferred_side: f64,
    /// World travel heading locked while rounding an obstacle under steady forward stick.
    anchor_yaw: Option<f64>,
    /// Operator body-frame stick angle locked at detour start so strafe/direction changes release old anchors.
    anchor_cmd_angle: Option<f64>,
    /// World origin of the travel corridor line locked when a detour begins.
    anchor_pos: Option<[f64; 3]>,
    /// Body-frame stick angle stopped by final safety or opposed by a margin escape.
    blocked_stick: Option<f64>,
    escape_sector: Option<u8>,
    /// Preserve a flat steering arc only in the same bypass or rejoin phase.
    steer_arc: Option<(bool, LtNavTwist)>,
    stopped_search: Option<StoppedSearch>,
    /// Unified 3D ESDF + 3D twin-cylinder MPPI local controller.
    mppi: Mppi3dController,
    esdf: LocalEsdf3d,
    /// Active 3D collision-free reference polyline in map frame.
    active_path: Vec<[f64; 3]>,
    active_target: [f64; 3],
    active_target_is_center: bool,
    last_detour_plan_s: f64,
    last_detour_failed: bool,
    detour_retry_count: usize,
    guide_attempts: u64,
    last_rejoin_probe_s: f64,
    last_avoid_s: f64,
    rejoin_blocked_until_s: Option<f64>,
    rejoin_miss_count: u8,
    dead_end_latched: bool,
    dead_end_since_s: Option<f64>,
    dead_end_clear_since_s: Option<f64>,
    rejoin_clear_since_s: Option<f64>,
    last_mode: &'static str,
    last_cmd: Option<LtNavTwist>,
    last_cmd_s: f64,
}

impl TeleopAvoidPlanner {
    pub fn reset(&mut self) {
        self.preferred_side = 0.0;
        self.steer_arc = None;
        self.stopped_search = None;
        self.blocked_stick = None;
        self.escape_sector = None;
        self.anchor_yaw = None;
        self.anchor_cmd_angle = None;
        self.anchor_pos = None;
        self.clear_detour();
        self.esdf.invalidate();
        self.last_detour_plan_s = -10.0;
        self.last_detour_failed = false;
        self.detour_retry_count = 0;
        self.last_rejoin_probe_s = -10.0;
        self.last_avoid_s = -10.0;
        self.rejoin_blocked_until_s = None;
        self.rejoin_miss_count = 0;
        self.dead_end_latched = false;
        self.dead_end_since_s = None;
        self.dead_end_clear_since_s = None;
        self.rejoin_clear_since_s = None;
        self.last_mode = "";
        self.last_cmd = None;
        self.last_cmd_s = 0.0;
    }

    pub fn reset_command_shaper(&mut self) {
        self.steer_arc = None;
        self.mppi.reset_shaper();
        self.last_cmd = Some(LtNavTwist::default());
    }

    fn shape_assist_cmd(
        &mut self,
        target: LtNavTwist,
        mono_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
        min_motion_speed_mps: f64,
    ) -> LtNavTwist {
        let Some(prev) = self.last_cmd else {
            self.last_cmd = Some(target);
            self.last_cmd_s = mono_s;
            return target;
        };
        let dt = mono_s - self.last_cmd_s;
        if !dt.is_finite() || dt <= 0.0 || dt > 0.25 {
            self.last_cmd = Some(target);
            self.last_cmd_s = mono_s;
            return target;
        }
        let acc_xy = 1.6_f64.min(linear_decel);
        let decel_xy = linear_decel.clamp(2.0, 3.0);
        let acc_wz = yaw_decel.clamp(2.2, 3.2);
        let step_axis = |cur: f64, des: f64| -> f64 {
            let decel = des.abs() < cur.abs() || (des * cur) < 0.0;
            let rate = if decel { decel_xy } else { acc_xy };
            let step = rate * dt;
            cur + (des - cur).clamp(-step, step)
        };
        let dw = (target.wz - prev.wz).clamp(-acc_wz * dt, acc_wz * dt);
        let mut out = LtNavTwist {
            vx: step_axis(prev.vx, target.vx),
            vy: step_axis(prev.vy, target.vy),
            wz: prev.wz + dw,
        };
        let min_lin = min_motion_speed_mps.max(0.03);
        let prev_lin = linear_speed(prev);
        let target_lin = linear_speed(target);
        let out_lin = linear_speed(out);
        if prev_lin < min_lin && target_lin >= min_lin && out_lin < min_lin + 0.015 {
            // Clear command-safety deadband on first ramp tick from rest at high tick rates.
            let start_lin = (min_lin + 0.015).min(target_lin);
            let scale = start_lin / target_lin;
            out.vx = target.vx * scale;
            out.vy = target.vy * scale;
        } else if target_lin < min_lin && out_lin < min_lin && out.wz.abs() < 1e-4 {
            out = LtNavTwist::default();
        }
        self.last_cmd = Some(out);
        self.last_cmd_s = mono_s;
        out
    }

    fn hold_dead_end_stop(&mut self, mono_s: f64) -> TeleopAvoidOutcome {
        self.clear_detour();
        self.last_mode = "dead_end_stop";
        let zero = LtNavTwist::default();
        self.last_cmd = Some(zero);
        self.last_cmd_s = mono_s;
        TeleopAvoidOutcome {
            cmd: zero,
            active: true,
            replanned: false,
            local_path: None,
            reason: "dead_end_stop",
            margin_escaping: false,
            using_spline: false,
        }
    }

    fn latch_dead_end(&mut self, mono_s: f64) -> TeleopAvoidOutcome {
        self.dead_end_latched = true;
        self.dead_end_since_s = None;
        self.dead_end_clear_since_s = None;
        self.rejoin_clear_since_s = None;
        self.hold_dead_end_stop(mono_s)
    }

    fn hold_escape_stop(&mut self, mono_s: f64) -> TeleopAvoidOutcome {
        self.last_mode = "teleop_3d_escape";
        let zero = LtNavTwist::default();
        self.last_cmd = Some(zero);
        self.last_cmd_s = mono_s;
        TeleopAvoidOutcome {
            cmd: zero,
            active: true,
            replanned: false,
            local_path: None,
            reason: "teleop_3d_escape",
            margin_escaping: false,
            using_spline: false,
        }
    }

    pub fn observe_safety(
        &mut self,
        stick: LtNavTwist,
        decision: &LtNavCmdSafetyDecision,
        cfg: &NavdConfig,
    ) {
        // A braking target inside the actuator deadband cannot make progress.
        // A small smoothed launch command, on the other hand, is transient.
        let cmd = decision.cmd;
        let limited_stop = decision.slowed != 0
            && cfg.mppi_config(cfg.goal_reached_m, None).actuator
                .effective_twist([cmd.vx, cmd.vy, cmd.wz]) == [0.0; 3];
        if decision.stopped == 0 && !limited_stop {
            self.last_cmd = Some(cmd);
            // The outer assist ramp already tracks its own output. Only a
            // safety cap on MPPI should feed back into the inner ramp.
            if self.last_mode == "teleop_3d_detour" && decision.slowed != 0 {
                self.mppi.record_applied(cmd);
            }
            return;
        }
        self.reset_command_shaper();
        // The robot may already have turned away from its original world-frame corridor.
        if self.is_active() {
            self.blocked_stick = Some(stick.vy.atan2(stick.vx));
        }
    }

    /// Lifetime calls to the reference planner and MPPI's local escape solver.
    pub fn search_counts(&self) -> (u64, u64) {
        (self.guide_attempts, self.mppi.escape_searches())
    }

    pub fn is_active(&self) -> bool {
        !self.active_path.is_empty() || self.anchor_yaw.is_some()
    }

    fn clear_detour(&mut self) {
        self.mppi.reset();
        self.active_path.clear();
        self.active_target = [0.0; 3];
        self.active_target_is_center = false;
    }

    #[allow(clippy::too_many_arguments)]
    fn refresh_carrot_reference<S: NavScene>(
        &mut self,
        scene: &mut S,
        pos: [f64; 3],
        yaw: f64,
        anchor: f64,
        carrots: &[([f64; 3], bool)],
        only_center: bool,
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> bool {
        if !only_center {
            self.last_detour_plan_s = mono_s;
        }
        let has_side_carrot = !only_center && carrots.iter().any(|&(_, is_c)| !is_c);
        let center_count = carrots.iter().filter(|&&(_, is_c)| is_c).count();
        // Rotate which center candidate gets the first A* slot across consecutive failed
        // retries so a reachable shorter center target is never starved by a blocked far one.
        let active_center_slot = if !only_center && has_side_carrot && center_count > 1 {
            self.detour_retry_count % center_count
        } else {
            0
        };
        let mut tries = 0usize;
        let mut center_seen = 0usize;
        let mut center_tries = 0usize;
        for &(target, is_center) in carrots {
            if only_center && !is_center {
                continue;
            }
            if is_center {
                let idx = center_seen;
                center_seen += 1;
                if !only_center && has_side_carrot && (idx != active_center_slot || center_tries >= 1)
                {
                    continue;
                }
            }
            if tries >= MAX_ASTAR_TRIES_PER_PLAN {
                break;
            }
            tries += 1;
            if is_center {
                center_tries += 1;
            }
            self.guide_attempts += 1;
            let Some(raw_path) = scene.plan_local_detour_at(pos, yaw, target, geofence, mono_s)
            else {
                continue;
            };
            if !detour_is_forward_feasible(pos, anchor, &raw_path) {
                continue;
            }
            if self.preferred_side == 0.0 {
                self.preferred_side = infer_path_side(pos, anchor, &raw_path);
            }
            self.active_path = raw_path;
            self.active_target = target;
            self.active_target_is_center = is_center;
            self.last_detour_failed = false;
            self.detour_retry_count = 0;
            self.mppi.on_new_path();
            return true;
        }
        if !only_center {
            self.last_detour_failed = true;
            self.detour_retry_count = self.detour_retry_count.wrapping_add(1);
        }
        false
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
        self.assist_pitched(
            op_cmd,
            pos,
            yaw,
            0.0,
            measured,
            measured_valid,
            mono_s,
            cfg,
            scene,
            geofence,
            task_speed_limit,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn assist_pitched<S: NavScene>(
        &mut self,
        op_cmd: LtNavTwist,
        pos: [f64; 3],
        yaw: f64,
        pose_pitch: f64,
        measured: LtNavTwist,
        measured_valid: bool,
        mono_s: f64,
        cfg: &NavdConfig,
        scene: &mut S,
        geofence: &GeofenceStore,
        task_speed_limit: Option<f64>,
    ) -> TeleopAvoidOutcome {
        let previous_arc = self.steer_arc.take();
        let stopped_search = self.stopped_search.take();
        let base_pitch = if pose_pitch.is_finite() { pose_pitch } else { 0.0 };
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
            let mut out = passthrough(op_cmd);
            // An explicit straight reverse may leave a buffer overlap. Final safety
            // still has to approve the entire departure, including the rear corners.
            out.margin_escaping = op_cmd.wz.abs() <= 1e-6
                && scene.with_predicted_grid_view(pos, yaw, geofence, true, mono_s, |view| {
                    view.is_some_and(|g| {
                        let support_h = cfg.effective_support_height_m();
                        let ahead_pitch = g.estimate_forward_pitch(pos, yaw, support_h);
                        let eff_pitch = combine_stair_pitch(base_pitch, ahead_pitch);
                        let has_layers = g.has_surface_layers() && g.grid.body_profile().is_some();
                        if has_layers {
                            match g.query_4wheel_support_pitched([pos[0], pos[1]], yaw, pos[2], eff_pitch) {
                                SupportQuery::Supported(sp) => {
                                    g.full_body_occupancy_3d(pos, yaw, sp.pitch, sp.roll) != 0
                                }
                                SupportQuery::Unobserved => {
                                    g.full_body_occupancy_3d(pos, yaw, eff_pitch, 0.0) != 0
                                }
                                SupportQuery::Blocked => true,
                            }
                        } else if eff_pitch.abs() > 0.08 {
                            pose_occ_pitched(&g, pos, yaw, eff_pitch) != 0
                        } else {
                            !g.turn_clear(pos, yaw, yaw)
                        }
                    })
                });
            return out;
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
        let measured_reaction_s = (2.0 * tick_dt).clamp(0.05, 0.10).min(reaction_s);
        let step_dt = tick_dt.max(0.10);

        let cmd_angle = op_cmd.vy.atan2(op_cmd.vx);
        let dir_changed = self.anchor_yaw.is_some()
            && self
                .anchor_cmd_angle
                .is_some_and(|prev| normalize_angle(cmd_angle - prev).abs() > MANUAL_DIR_CHANGE_RAD);
        if op_cmd.wz.abs() > MANUAL_YAW_OVERRIDE_RPS || dir_changed {
            self.preferred_side = if op_cmd.wz.abs() > MANUAL_YAW_OVERRIDE_RPS {
                op_cmd.wz.signum()
            } else {
                0.0
            };
            self.anchor_yaw = None;
            self.anchor_cmd_angle = None;
            self.anchor_pos = None;
            self.rejoin_blocked_until_s = None;
            self.rejoin_miss_count = 0;
            self.dead_end_latched = false;
            self.dead_end_since_s = None;
            self.dead_end_clear_since_s = None;
            self.rejoin_clear_since_s = None;
            self.last_mode = "";
            self.last_detour_failed = false;
            self.detour_retry_count = 0;
            self.clear_detour();
        }

        let stick_angle = op_cmd.vy.atan2(op_cmd.vx);
        let move_yaw = normalize_angle(yaw + stick_angle);
        let support_h = cfg.effective_support_height_m();
        let lookahead_m = (cmd_speed * 1.65).clamp(0.58, 1.55);
        let (s_cur, lat_err) = match (self.anchor_pos, self.anchor_yaw) {
            (Some(anc_pos), Some(anc_yaw)) => corridor_frame(anc_pos, anc_yaw, pos),
            _ => (0.0, 0.0),
        };

        let (
            measured_blocked,
            straight_blocked,
            anchor_clear,
            raw_rejoin_clear,
            in_margin,
            eff_pitch,
            detour_pitch,
            has_layers,
            bp_half_extents,
            brake_blocked,
            has_preds,
        ) = scene.with_predicted_grid_view(pos, yaw, geofence, false, mono_s, |view| {
            let Some(g) = view else {
                return (
                    false,
                    false,
                    true,
                    false,
                    false,
                    base_pitch,
                    base_pitch,
                    false,
                    None,
                    false,
                    false,
                );
            };
            let ahead_pitch = g.estimate_forward_pitch(pos, yaw, support_h);
            let eff_pitch = combine_stair_pitch(base_pitch, ahead_pitch);
            let bp = g.grid.body_profile();
            let has_layers = g.has_surface_layers() && bp.is_some();
            let bp_half_extents = if has_layers {
                bp.map(|b| [b.lower_half_length_m, b.lower_half_width_m])
            } else {
                None
            };
            let m_occ = if has_layers {
                match g.query_4wheel_support_pitched([pos[0], pos[1]], yaw, pos[2], eff_pitch) {
                    SupportQuery::Supported(sp) => {
                        g.full_body_occupancy_3d(pos, yaw, sp.pitch, sp.roll) != 0
                    }
                    SupportQuery::Unobserved => {
                        g.full_body_occupancy_3d(pos, yaw, eff_pitch, 0.0) != 0
                    }
                    SupportQuery::Blocked => true,
                }
            } else if eff_pitch.abs() > 0.08 {
                pose_occ_pitched(&g, pos, yaw, eff_pitch) != 0
            } else {
                !g.turn_clear(pos, yaw, yaw)
            };
            let measured_non_finite = measured_valid
                && (!measured.vx.is_finite() || !measured.vy.is_finite() || !measured.wz.is_finite());
            let m_blk = measured_non_finite
                || (measured_valid
                    && (linear_speed(measured) > 0.06 || measured.wz.abs() > 0.12)
                    && g.direct_braking_occupancy(
                        pos,
                        yaw,
                        eff_pitch,
                        support_h,
                        measured.vx,
                        measured.vy,
                        measured.wz,
                        measured_reaction_s,
                        linear_decel,
                        yaw_decel,
                    ) != 0);
            let cmd_braking_blk = g.direct_braking_occupancy(
                pos,
                yaw,
                eff_pitch,
                support_h,
                op_cmd.vx,
                op_cmd.vy,
                op_cmd.wz,
                reaction_s,
                linear_decel,
                yaw_decel,
            ) != 0;
            let fwd_blk = cmd_braking_blk
                || !arc_is_clear(&g, pos, yaw, eff_pitch, op_cmd, lookahead_m, support_h);
            let detour_pitch = if eff_pitch.abs() > 0.08 {
                eff_pitch
            } else if fwd_blk {
                let probe_yaw = self.anchor_yaw.unwrap_or(move_yaw);
                let (sy, cy) = probe_yaw.sin_cos();
                let mut flank = 0.0_f64;
                for &lat in &[0.85_f64, -0.85, 1.25, -1.25] {
                    let p_lat = [pos[0] - lat * sy, pos[1] + lat * cy, pos[2]];
                    let p_est = g.estimate_forward_pitch(p_lat, probe_yaw, support_h);
                    if p_est.abs() > flank.abs() {
                        flank = p_est;
                    }
                }
                flank
            } else {
                0.0
            };
            let anc_clr = match self.anchor_yaw {
                Some(anc) => ray_is_clear(&g, pos, anc, eff_pitch, lookahead_m, support_h),
                None => !fwd_blk,
            };
            let rej_clr = match (self.anchor_pos, self.anchor_yaw) {
                (Some(anc_pos), Some(anc_yaw))
                    if lat_err.abs() > CORRIDOR_REJOIN_TOL_M
                        && lat_err.abs() <= MAX_CORRIDOR_REJOIN_LAT_M =>
                {
                    [1.5, 2.0, 2.6, 1.0].into_iter().any(|fwd| {
                        let mut pt = corridor_point(anc_pos, anc_yaw, s_cur + fwd, 0.0, pos[2]);
                        pt[2] = surface_z_along_pitched(
                            &g,
                            pos,
                            anc_yaw,
                            [pt[0], pt[1]],
                            support_h,
                            eff_pitch,
                        );
                        let clear = if has_layers {
                            match g.query_4wheel_support_pitched(
                                [pt[0], pt[1]],
                                anc_yaw,
                                pt[2],
                                eff_pitch,
                            ) {
                                SupportQuery::Supported(sp) => {
                                    g.full_body_occupancy_3d(
                                        [pt[0], pt[1], sp.base_z],
                                        anc_yaw,
                                        sp.pitch,
                                        sp.roll,
                                    ) == 0
                                }
                                SupportQuery::Unobserved => {
                                    g.full_body_occupancy_3d(pt, anc_yaw, eff_pitch, 0.0) == 0
                                }
                                SupportQuery::Blocked => false,
                            }
                        } else {
                            pose_clear_pitched(&g, pt, anc_yaw, eff_pitch)
                        };
                        clear && !g.prediction_intersects(pt, anc_yaw, pt, anc_yaw)
                    })
                }
                _ => false,
            };
            (
                m_blk,
                fwd_blk,
                anc_clr,
                rej_clr,
                m_occ,
                eff_pitch,
                detour_pitch,
                has_layers,
                bp_half_extents,
                cmd_braking_blk,
                !g.grid.predictions().is_empty(),
            )
        });

        let near_stationary = !measured_valid
            || (linear_speed(measured) <= 0.14 && measured.wz.abs() <= 0.20);

        if self.dead_end_latched {
            if !straight_blocked && !in_margin {
                let since = *self.dead_end_clear_since_s.get_or_insert(mono_s);
                if mono_s - since >= DEAD_END_RELEASE_S {
                    self.dead_end_latched = false;
                    self.dead_end_since_s = None;
                    self.dead_end_clear_since_s = None;
                }
            } else {
                self.dead_end_clear_since_s = None;
            }
            if self.dead_end_latched {
                return self.hold_dead_end_stop(mono_s);
            }
        }

        if !brake_blocked
            || op_cmd.wz.abs() > MANUAL_YAW_OVERRIDE_RPS
            || self.blocked_stick
                .is_some_and(|h| normalize_angle(stick_angle - h).abs() > CLEAR_ALIGN_TOL_RAD)
        {
            self.blocked_stick = None;
            self.escape_sector = None;
        }

        let previous_sector = self.escape_sector.take();
        if in_margin && self.blocked_stick.is_some() && previous_sector.is_none() {
            // A changing scan can put the stationary footprint back inside the buffer.
            // Do not start a second automatic retreat for the same stopped stick.
            return passthrough(LtNavTwist::default());
        }
        if in_margin {
            self.last_avoid_s = mono_s;
            self.rejoin_clear_since_s = None;
            let anchor = *self.anchor_yaw.get_or_insert(move_yaw);
            self.anchor_cmd_angle.get_or_insert(cmd_angle);
            self.anchor_pos.get_or_insert(pos);
            let escape_choice =
                scene.with_predicted_grid_view(pos, yaw, geofence, true, mono_s, |view| {
                    let g = view?;
                    select_margin_escape(
                        &g,
                        pos,
                        yaw,
                        eff_pitch,
                        anchor,
                        self.preferred_side,
                        previous_sector,
                        measured,
                        measured_valid,
                        cfg.recovery_translation_speed_mps.min(0.30),
                        safety.min_motion_speed_mps,
                        max_vx,
                        max_vy,
                        reaction_s,
                        linear_decel,
                        support_h,
                    )
                });
            if let Some((sector, cmd, end_pos)) = escape_choice {
                let dx = end_pos[0] - pos[0];
                let dy = end_pos[1] - pos[1];
                let fwd = dx * anchor.cos() + dy * anchor.sin();
                let lat_mag = (-dx * anchor.sin() + dy * anchor.cos()).abs();
                if (has_layers || eff_pitch.abs() > 0.08)
                    && fwd < -0.05
                    && lat_mag < 0.08
                    && !anchor_clear
                {
                    if near_stationary {
                        let since = *self.dead_end_since_s.get_or_insert(mono_s);
                        if mono_s - since >= DEAD_END_CONFIRM_S {
                            return self.latch_dead_end(mono_s);
                        }
                    } else {
                        self.dead_end_since_s = None;
                    }
                    return self.hold_escape_stop(mono_s);
                }
                self.mppi.reset_shaper();
                self.escape_sector = Some(sector);
                if cmd.vx * op_cmd.vx + cmd.vy * op_cmd.vy < -1e-6 {
                    self.blocked_stick = Some(stick_angle);
                }
                self.dead_end_since_s = None;
                self.last_mode = "teleop_3d_escape";
                self.last_cmd = Some(cmd);
                self.last_cmd_s = mono_s;
                return TeleopAvoidOutcome {
                    cmd,
                    active: true,
                    replanned: previous_sector != Some(sector),
                    local_path: Some(vec![pos, end_pos]),
                    reason: "teleop_3d_escape",
                    margin_escaping: true,
                    using_spline: false,
                };
            } else if (has_layers || eff_pitch.abs() > 0.08) && !anchor_clear && near_stationary {
                let since = *self.dead_end_since_s.get_or_insert(mono_s);
                if mono_s - since >= DEAD_END_CONFIRM_S {
                    return self.latch_dead_end(mono_s);
                }
                return self.hold_escape_stop(mono_s);
            } else {
                self.dead_end_since_s = None;
            }
        }

        // A verified detour can still take over while the original stick is blocked.
        let fallback = if self.blocked_stick.is_some() {
            LtNavTwist::default()
        } else {
            op_cmd
        };
        if measured_blocked {
            self.mppi.reset_shaper();
            if anchor_clear {
                self.dead_end_since_s = None;
            }
            self.last_mode = "";
            self.rejoin_clear_since_s = None;
            return passthrough(fallback);
        }

        // A failed static search only authorizes waiting. Recheck the stick's
        // braking path above every tick, even while the same scan is current.
        let map_gen = scene.map_generation();
        let gf_rev = geofence.revision();
        let pose_q = [
            (pos[0] * 50.0).round() as i32,
            (pos[1] * 50.0).round() as i32,
            (pos[2] * 50.0).round() as i32,
            (yaw / 0.03).round() as i32,
        ];
        let stationary = self.blocked_stick.is_some()
            && measured_valid
            && !has_preds
            && linear_speed(measured) < 0.03
            && measured.wz.abs() < 0.08;
        if stationary
            && stopped_search.is_some_and(|s| {
                s.map_gen == map_gen
                    && s.gf_rev == gf_rev
                    && s.pose_q == pose_q
                    && s.op_cmd == op_cmd
                    && (s.astar_checked || mono_s - self.last_detour_plan_s < MIN_DETOUR_REPLAN_S)
            })
        {
            self.stopped_search = stopped_search;
            return passthrough(fallback);
        }

        let clear_ok = !straight_blocked && anchor_clear;
        if clear_ok {
            self.rejoin_clear_since_s.get_or_insert(mono_s);
        } else {
            self.rejoin_clear_since_s = None;
        }
        let clear_settled = self.last_mode == "teleop_3d_realign"
            || self.last_mode.is_empty()
            || self
                .rejoin_clear_since_s
                .is_some_and(|t0| mono_s - t0 >= REJOIN_DWELL_S);

        let rejoin_clear =
            raw_rejoin_clear && self.rejoin_blocked_until_s.is_none_or(|until| mono_s >= until);

        if let Some(anc) = self.anchor_yaw {
            let yaw_err = normalize_angle(anc - yaw);
            let aligned_with_anchor = yaw_err.abs() <= CLEAR_ALIGN_TOL_RAD;
            let on_corridor = lat_err.abs() <= CORRIDOR_REJOIN_TOL_M;
            let on_stairs = eff_pitch.abs() > 0.16 || detour_pitch.abs() > 0.16;
            let stair_hold_anchor = has_layers && on_stairs && !on_corridor;
            let stair_straight_hold = stair_hold_anchor && yaw_err.abs() <= 0.16;
            if clear_ok
                && clear_settled
                && aligned_with_anchor
                && (on_corridor || (!rejoin_clear && !stair_hold_anchor))
            {
                self.clear_detour();
                self.last_detour_failed = false;
                self.anchor_yaw = None;
                self.anchor_cmd_angle = None;
                self.anchor_pos = None;
                self.rejoin_blocked_until_s = None;
                self.rejoin_miss_count = 0;
                self.rejoin_clear_since_s = None;
                self.dead_end_since_s = None;
                self.last_mode = "";
                self.last_cmd = Some(op_cmd);
                self.last_cmd_s = mono_s;
                if mono_s - self.last_avoid_s > SIDE_MEMORY_S {
                    self.preferred_side = 0.0;
                }
                return passthrough_preview(
                    scene, pos, yaw, eff_pitch, op_cmd, lookahead_m, support_h, geofence, mono_s,
                );
            }
            if !(has_layers && on_stairs) && clear_ok && clear_settled && !on_corridor && rejoin_clear {
                // Predictive lateral-lead Stanley rejoin: lead lat_err by the yaw-unwind horizon
                // so steep detour headings straighten out before crossing centerline.
                let heading_off = normalize_angle(yaw - anc);
                let unwind_s = 0.25 + 0.50 * heading_off.abs() / (0.65 * max_wz);
                let lat_pred = lat_err + cmd_speed * heading_off.sin() * unwind_s;
                // Use brisker convergence on open 3D-verified surface landings while keeping
                // narrow-corridor settling gentle when surface layers are absent.
                let (stanley_denom, max_rejoin_rad, wz_cap) = if has_layers {
                    (0.70, 0.65, max_wz)
                } else {
                    let wide_blend = ((lat_err.abs() - 0.45) / 0.45).clamp(0.0, 1.0);
                    (1.65 - 0.55 * wide_blend, 0.38 + 0.14 * wide_blend, max_wz)
                };
                let rejoin_yaw = normalize_angle(
                    anc + (-lat_pred / stanley_denom)
                        .atan()
                        .clamp(-max_rejoin_rad, max_rejoin_rad),
                );
                let steer_err = normalize_angle(rejoin_yaw - yaw);
                // Firm gain when unwinding excess inward heading; gentle gain when initiating turn
                // so near-corner arcs clear the obstacle cleanly.
                let unwinding = (heading_off * steer_err) < 0.0;
                let wz_gain = if has_layers {
                    if unwinding { 3.2 } else { 2.6 }
                } else if unwinding {
                    2.6
                } else {
                    1.8
                };
                let align_slow = if unwinding && steer_err.abs() > 0.25 {
                    steer_err.cos().clamp(0.20, 1.0)
                } else {
                    steer_err.cos().clamp(0.35, 1.0)
                };
                let raw_rejoin = LtNavTwist {
                    vx: (cmd_speed * align_slow).min(max_vx),
                    vy: 0.0,
                    wz: (wz_gain * steer_err).clamp(-wz_cap, wz_cap),
                };
                let rejoin_cmd = scene.with_predicted_grid_view(pos, yaw, geofence, false, mono_s, |view| {
                    let g = view?;
                    let (cmd, _) = fit_braking_linear_speed_pitched(
                        &g,
                        pos,
                        yaw,
                        eff_pitch,
                        support_h,
                        raw_rejoin,
                        reaction_s,
                        step_dt,
                        linear_decel,
                        yaw_decel,
                    )?;
                    let ok = (linear_speed(cmd) >= safety.min_motion_speed_mps || cmd.wz.abs() >= 0.08)
                        && rejoin_arc_is_clear(
                            &g,
                            pos,
                            yaw,
                            eff_pitch,
                            cmd,
                            rejoin_yaw,
                            lookahead_m.min(1.1),
                            support_h,
                        );
                    ok.then(|| {
                        (
                            cmd,
                            build_motion_preview(
                                &g,
                                pos,
                                yaw,
                                eff_pitch,
                                cmd,
                                Some(rejoin_yaw),
                                lookahead_m.clamp(1.0, 1.35),
                                support_h,
                            ),
                        )
                    })
                });
                if let Some((rejoin_cmd, preview)) = rejoin_cmd {
                    self.clear_detour();
                    self.rejoin_miss_count = 0;
                    self.rejoin_blocked_until_s = None;
                    self.dead_end_since_s = None;
                    let cmd = self.shape_assist_cmd(
                        rejoin_cmd,
                        mono_s,
                        linear_decel,
                        yaw_decel,
                        safety.min_motion_speed_mps,
                    );
                    self.last_mode = "teleop_3d_realign";
                    return TeleopAvoidOutcome {
                        cmd,
                        active: true,
                        replanned: false,
                        local_path: preview,
                        reason: "teleop_3d_realign",
                        margin_escaping: false,
                        using_spline: false,
                    };
                }
            }
            if clear_ok
                && clear_settled
                && (!(aligned_with_anchor || (has_layers && on_stairs)) || stair_straight_hold)
                && (on_corridor || !rejoin_clear || stair_straight_hold)
            {
                let align_slow = if on_corridor && yaw_err.abs() > 0.25 {
                    (1.0 - 1.1 * yaw_err.abs()).clamp(0.15, 1.0)
                } else {
                    yaw_err.cos().clamp(0.35, 1.0)
                };
                let (wz_gain, wz_cap) = if stair_straight_hold {
                    (1.4, max_wz.min(0.25))
                } else if has_layers {
                    (3.6, max_wz)
                } else {
                    (2.4, max_wz)
                };
                let raw_realign = LtNavTwist {
                    vx: (cmd_speed * align_slow).min(max_vx),
                    vy: 0.0,
                    wz: (wz_gain * yaw_err).clamp(-wz_cap, wz_cap),
                };
                let realign_cmd = scene.with_predicted_grid_view(pos, yaw, geofence, false, mono_s, |view| {
                    let g = view?;
                    let (cmd, _) = fit_braking_linear_speed_pitched(
                        &g,
                        pos,
                        yaw,
                        eff_pitch,
                        support_h,
                        raw_realign,
                        reaction_s,
                        step_dt,
                        linear_decel,
                        yaw_decel,
                    )?;
                    (linear_speed(cmd) >= safety.min_motion_speed_mps || cmd.wz.abs() >= 0.08)
                        .then(|| {
                            (
                                cmd,
                                build_motion_preview(
                                    &g,
                                    pos,
                                    yaw,
                                    eff_pitch,
                                    cmd,
                                    Some(anc),
                                    lookahead_m.clamp(1.0, 1.35),
                                    support_h,
                                ),
                            )
                        })
                });
                if let Some((realign_cmd, preview)) = realign_cmd {
                    self.clear_detour();
                    self.dead_end_since_s = None;
                    let cmd = self.shape_assist_cmd(
                        realign_cmd,
                        mono_s,
                        linear_decel,
                        yaw_decel,
                        safety.min_motion_speed_mps,
                    );
                    self.last_mode = "teleop_3d_realign";
                    return TeleopAvoidOutcome {
                        cmd,
                        active: true,
                        replanned: false,
                        local_path: preview,
                        reason: "teleop_3d_realign",
                        margin_escaping: false,
                        using_spline: false,
                    };
                }
            }
        } else if !straight_blocked {
            self.clear_detour();
            self.last_detour_failed = false;
            self.anchor_cmd_angle = None;
            self.anchor_pos = None;
            self.rejoin_blocked_until_s = None;
            self.rejoin_miss_count = 0;
            self.rejoin_clear_since_s = None;
            self.dead_end_since_s = None;
            self.last_mode = "";
            self.last_cmd = Some(op_cmd);
            self.last_cmd_s = mono_s;
            if mono_s - self.last_avoid_s > SIDE_MEMORY_S {
                self.preferred_side = 0.0;
            }
            return passthrough_preview(
                scene, pos, yaw, eff_pitch, op_cmd, lookahead_m, support_h, geofence, mono_s,
            );
        }

        self.last_avoid_s = mono_s;
        let anchor = *self.anchor_yaw.get_or_insert(move_yaw);
        self.anchor_cmd_angle.get_or_insert(cmd_angle);
        let anchor_pos = *self.anchor_pos.get_or_insert(pos);

        // Tier 1: Unified 3D ESDF + 3D MPPI guided by throttled virtual-carrot reference paths.
        let target_dist = if self.active_path.len() >= 2 {
            (self.active_target[0] - pos[0]).hypot(self.active_target[1] - pos[1])
        } else {
            0.0
        };
        let path_blocked = self.active_path.len() >= 2
            && scene.path_segment_blocked_at(
                pos,
                yaw,
                &self.active_path,
                nearest_path_index(&self.active_path, pos),
                1.4,
                geofence,
                mono_s,
            );
        let need_refresh = self.active_path.len() < 2 || target_dist < 0.55 || path_blocked;
        let can_astar = (mono_s - self.last_detour_plan_s) >= MIN_DETOUR_REPLAN_S
            || (self.active_path.len() < 2 && !self.last_detour_failed);
        let rejoin_probe = !need_refresh
            && !self.active_target_is_center
            && rejoin_clear
            && (mono_s - self.last_rejoin_probe_s) >= REJOIN_PROBE_PERIOD_S;

        let mut replanned = false;
        if has_layers {
            self.active_path.clear();
            self.active_target_is_center = true;
        } else if need_refresh && can_astar {
            let carrots = collect_virtual_carrots(
                scene,
                pos,
                yaw,
                detour_pitch,
                anchor_pos,
                anchor,
                self.preferred_side,
                geofence,
                mono_s,
                support_h,
            );
            let center_tried = carrots.iter().any(|&(_, is_c)| is_c);
            let refreshed = self.refresh_carrot_reference(
                scene, pos, yaw, anchor, &carrots, false, geofence, mono_s,
            );
            if refreshed {
                replanned = true;
                if self.active_target_is_center {
                    self.rejoin_blocked_until_s = None;
                    self.rejoin_miss_count = 0;
                } else if anchor_clear && lat_err.abs() > CORRIDOR_REJOIN_TOL_M && center_tried {
                    self.rejoin_miss_count = self.rejoin_miss_count.saturating_add(1);
                    if self.rejoin_miss_count >= 2 {
                        self.rejoin_blocked_until_s = Some(mono_s + REJOIN_BLOCKED_HOLD_S);
                    }
                }
            } else {
                if path_blocked {
                    self.active_path.clear();
                }
                if anchor_clear && lat_err.abs() > CORRIDOR_REJOIN_TOL_M && center_tried {
                    self.rejoin_miss_count = self.rejoin_miss_count.saturating_add(1);
                    if self.rejoin_miss_count >= 2 {
                        self.rejoin_blocked_until_s = Some(mono_s + REJOIN_BLOCKED_HOLD_S);
                    }
                }
            }
            if !anchor_clear {
                self.rejoin_miss_count = 0;
            }
        } else if rejoin_probe {
            self.last_rejoin_probe_s = mono_s;
            let carrots = collect_virtual_carrots(
                scene,
                pos,
                yaw,
                detour_pitch,
                anchor_pos,
                anchor,
                self.preferred_side,
                geofence,
                mono_s,
                support_h,
            );
            if carrots.iter().any(|&(_, is_c)| is_c) {
                if self.refresh_carrot_reference(
                    scene, pos, yaw, anchor, &carrots, true, geofence, mono_s,
                ) {
                    replanned = true;
                    self.rejoin_blocked_until_s = None;
                    self.rejoin_miss_count = 0;
                } else {
                    self.rejoin_miss_count = self.rejoin_miss_count.saturating_add(1);
                    if self.rejoin_miss_count >= 2 {
                        self.rejoin_blocked_until_s = Some(mono_s + REJOIN_BLOCKED_HOLD_S);
                    }
                }
            }
        }

        // A still-valid steering arc owns the next step. Recheck its braking
        // sweep and current geometry before letting it keep control.
        let hold = !has_layers && !dir_changed && !replanned && op_cmd.wz == 0.0
            && eff_pitch.abs() <= 0.08 && !has_preds;
        let prior = previous_arc
            .filter(|(clear, _)| hold && *clear == anchor_clear)
            .map(|(_, cmd)| cmd);
        let choose = |scene: &mut S| {
            scene.with_predicted_grid_view(pos, yaw, geofence, false, mono_s, |view| {
                select_3d_steer_arc(
                    &view?,
                    pos,
                    yaw,
                    eff_pitch,
                    detour_pitch,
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
                    prior,
                    self.last_cmd,
                )
            })
        };
        let mut checked = prior.and_then(|_| choose(scene));
        if let Some((cmd, path, _)) = checked.take_if(|(cmd, ..)| Some(*cmd) == prior) {
            self.steer_arc = previous_arc;
            self.last_cmd = Some(cmd);
            self.last_cmd_s = mono_s;
            return steering(cmd, path, false);
        }

        let mppi_cfg = Mppi3dConfig {
            max_speed_mps: cmd_speed
                .min(max_vx.hypot(max_vy))
                .max(safety.min_motion_speed_mps),
            min_speed_mps: safety.min_motion_speed_mps,
            max_lateral_mps: if has_layers {
                max_vy.min(0.35)
            } else if max_vy >= 0.20 {
                max_vy.min(0.24)
            } else {
                0.0
            },
            max_accel_mps2: linear_decel.clamp(1.4, 2.2),
            max_yaw_rate_rad_s: max_wz,
            max_yaw_accel_rad_s2: yaw_decel.clamp(2.2, 3.2),
            heading_align_enter_rad: cfg.heading_align_enter_rad,
            heading_align_exit_rad: cfg.heading_align_exit_rad,
            acceptance_radius_m: 0.20,
            height_tolerance_m: cfg.goal_height_tolerance_m,
            rect_half_extents: bp_half_extents.or(cfg.turn_half_extents_m),
            support_height_m: support_h,
            esdf_margin_m: 0.34,
            temperature: 0.45,
            ..Mppi3dConfig::default()
        };
        let (mppi_outcome, safe_twist) = scene.with_predicted_grid_view(
            pos, yaw, geofence, true, mono_s, |view| {
                let Some(g) = view else {
                    return (Mppi3dStepOutcome::Blocked("grid_unavailable"), None);
                };
                let mut fb = [pos; 5];
                if self.active_path.len() < 2 {
                    let mut prev_pt = pos;
                    let mut fb_state = TerrainFollowState::init(&g, pos, anchor, detour_pitch);
                    for (slot, &ds) in fb.iter_mut().zip([0.0_f64, 0.8, 1.6, 2.4, 3.2].iter()) {
                        let mut pt = corridor_point(anchor_pos, anchor, s_cur + ds, 0.0, fb_state.z);
                        if ds > 0.0 {
                            let d = (pt[0] - prev_pt[0]).hypot(pt[1] - prev_pt[1]);
                            let n = (d / 0.25).ceil().max(1.0) as usize;
                            let step_d = d / n as f64;
                            for i in 1..=n {
                                let t = i as f64 / n as f64;
                                let sx = prev_pt[0] + t * (pt[0] - prev_pt[0]);
                                let sy = prev_pt[1] + t * (pt[1] - prev_pt[1]);
                                let _ = step_terrain_follow(
                                    &g,
                                    &mut fb_state,
                                    sx,
                                    sy,
                                    anchor,
                                    step_d,
                                    step_d,
                                    support_h,
                                    0.28,
                                );
                            }
                            pt[2] = fb_state.z;
                        }
                        *slot = pt;
                        prev_pt = pt;
                    }
                }
                let ref_slice: &[[f64; 3]] = if self.active_path.len() >= 2 {
                    &self.active_path
                } else {
                    &fb
                };
                let goal_pt = ref_slice[ref_slice.len() - 1];
                let (z_lo, z_hi) = Mppi3dController::local_z_bounds(
                    pos,
                    ref_slice,
                    g.grid.cylinder_offset(),
                );
                self.esdf.update_if_needed_for_z_range(&g, pos, z_lo, z_hi, map_gen, gf_rev);
                let out = self.mppi.step(
                    pos,
                    yaw,
                    measured,
                    ref_slice,
                    goal_pt,
                    None,
                    false,
                    mono_s,
                    &mppi_cfg,
                    &g,
                    &self.esdf,
                );
                let safe = match &out {
                    Mppi3dStepOutcome::Command { twist, margin_escaping, local_path, .. } => {
                        // A forward A* guide can still produce a reversing MPPI rollout.
                        // Keep the same stick constraint as the swept-arc fallback.
                        let yielding = !g.grid.predictions().is_empty()
                            && g.prediction_intersects(
                                pos, yaw, corridor_point(pos, move_yaw, lookahead_m, 0.0, pos[2]), yaw,
                            );
                        let opposing = linear_speed(*twist) > 1e-6
                            && normalize_angle(yaw + twist.vy.atan2(twist.vx) - anchor).abs()
                                > MAX_DETOUR_HEADING_RAD;
                        let reject_reverse =
                            !yielding && op_cmd.vx > MIN_ASSIST_SPEED_MPS && twist.vx < -0.02;
                        let reject_detour = !*margin_escaping
                            && !yielding
                            && eff_pitch.abs() <= 0.08
                            && (opposing || !detour_is_forward_feasible(pos, anchor, local_path));
                        if reject_reverse || reject_detour {
                            None
                        } else {
                            let mut fwd_twist = *twist;
                            if !yielding && op_cmd.vx > MIN_ASSIST_SPEED_MPS && fwd_twist.vx < 0.0 {
                                fwd_twist.vx = 0.0;
                            }
                            if *margin_escaping {
                                Some(fwd_twist)
                            } else if let Some((fitted, scaled)) = fit_braking_linear_speed_pitched(
                                &g,
                                pos,
                                yaw,
                                eff_pitch,
                                support_h,
                                fwd_twist,
                                reaction_s,
                                step_dt,
                                linear_decel,
                                yaw_decel,
                            ) {
                                let look = (linear_speed(fitted) * 0.45).clamp(0.16, 0.35);
                                let ok = if !scaled {
                                    true
                                } else if linear_speed(fitted) >= safety.min_motion_speed_mps {
                                    arc_is_clear(&g, pos, yaw, eff_pitch, fitted, look, support_h)
                                } else {
                                    fitted.wz.abs() >= 0.20
                                };
                                ok.then_some(fitted)
                            } else {
                                None
                            }
                        }
                    }
                    _ => None,
                };
                (out, safe)
            },
        );
        if let (
            Mppi3dStepOutcome::Command {
                local_path,
                margin_escaping,
                ..
            },
            Some(raw_cmd),
        ) = (mppi_outcome, safe_twist)
        {
            let lp_disp = local_path
                .last()
                .map(|end| (end[0] - pos[0]).hypot(end[1] - pos[1]))
                .unwrap_or(0.0);
            let min_disp = if has_layers && (eff_pitch.abs() > 0.15 || detour_pitch.abs() > 0.15) {
                0.45
            } else {
                MIN_ARC_FREE_M
            };
            // A speculative rollout can reach far while its actual first
            // command repeatedly cancels the stick's launch inside deadband.
            let idle_launch = !has_layers && measured_valid
                && linear_speed(measured) < 0.06
                && measured.wz.abs() < 0.12
                && self.blocked_stick.is_none()
                && !has_preds
                && !margin_escaping
                && mppi_cfg.actuator.effective_twist([raw_cmd.vx, raw_cmd.vy, raw_cmd.wz]) == [0.0; 3];
            if self.active_path.len() >= 2 || (lp_disp >= min_disp && !idle_launch) {
                if self.preferred_side == 0.0 && self.mppi.detour_side() != 0 {
                    self.preferred_side = self.mppi.detour_side() as f64;
                }
                let cmd = if margin_escaping {
                    self.last_cmd = Some(raw_cmd);
                    self.last_cmd_s = mono_s;
                    raw_cmd
                } else {
                    self.shape_assist_cmd(
                        raw_cmd,
                        mono_s,
                        linear_decel,
                        yaw_decel,
                        safety.min_motion_speed_mps,
                    )
                };
                self.dead_end_since_s = None;
                self.last_mode = "teleop_3d_detour";
                return TeleopAvoidOutcome {
                    cmd,
                    active: true,
                    replanned,
                    local_path: Some(local_path),
                    reason: "teleop_3d_detour",
                    margin_escaping,
                    using_spline: true,
                };
            }
        }

        if !has_layers {
            let steer = if prior.is_some() { checked } else { choose(scene) };
            if let Some((raw, path, side)) = steer {
                self.steer_arc = hold.then_some((anchor_clear, raw));
                let flipped = !anchor_clear && side != 0.0 && self.preferred_side * side < 0.0;
                if !anchor_clear && side != 0.0 {
                    self.preferred_side = side;
                }
                let replanned = hold || self.last_mode != "teleop_3d_steer" || flipped;
                let cmd = if hold {
                    self.last_cmd = Some(raw);
                    self.last_cmd_s = mono_s;
                    raw
                } else {
                    self.shape_assist_cmd(
                        raw, mono_s, linear_decel, yaw_decel, safety.min_motion_speed_mps,
                    )
                };
                self.dead_end_since_s = None;
                self.last_mode = "teleop_3d_steer";
                return steering(cmd, path, replanned);
            }

            // A guide without an executable first step must observe the same retry
            // interval as a failed search, even if A* itself reached the carrot.
            self.stopped_search = stationary.then_some(StoppedSearch {
                map_gen,
                gf_rev,
                pose_q,
                op_cmd,
                astar_checked: !need_refresh || can_astar,
            });
            self.last_detour_failed = true;
            self.clear_detour();
            self.last_mode = "";
            self.rejoin_clear_since_s = None;
            return passthrough(fallback);
        }

        // No collision-free detour exists (dead-end / boxed in): only count dead-end dwell
        // once near-stationary so a transient miss while moving cannot latch dead_end_stop.
        self.last_detour_failed = true;
        if !near_stationary {
            self.dead_end_since_s = None;
            return if !anchor_clear {
                self.hold_escape_stop(mono_s)
            } else {
                self.clear_detour();
                self.last_mode = "";
                self.rejoin_clear_since_s = None;
                passthrough(fallback)
            };
        }
        match self.dead_end_since_s {
            None => {
                let out = if !anchor_clear {
                    self.hold_escape_stop(mono_s)
                } else {
                    self.clear_detour();
                    self.last_mode = "";
                    self.rejoin_clear_since_s = None;
                    passthrough(fallback)
                };
                self.dead_end_since_s = Some(mono_s);
                out
            }
            Some(since) if mono_s - since >= DEAD_END_CONFIRM_S => self.latch_dead_end(mono_s),
            Some(_) => {
                self.clear_detour();
                self.rejoin_clear_since_s = None;
                let cmd = self.shape_assist_cmd(
                    LtNavTwist::default(),
                    mono_s,
                    linear_decel,
                    yaw_decel,
                    safety.min_motion_speed_mps,
                );
                self.last_mode = "dead_end_stop";
                TeleopAvoidOutcome {
                    cmd,
                    active: true,
                    replanned: false,
                    local_path: None,
                    reason: "dead_end_stop",
                    margin_escaping: false,
                    using_spline: false,
                }
            }
        }
    }
}


fn nearest_path_index(path: &[[f64; 3]], pos: [f64; 3]) -> usize {
    let mut best_idx = 0usize;
    let mut best_d2 = f64::INFINITY;
    for (i, p) in path.iter().enumerate() {
        let dx = p[0] - pos[0];
        let dy = p[1] - pos[1];
        let d2 = dx * dx + dy * dy;
        if d2 < best_d2 {
            best_d2 = d2;
            best_idx = i;
        }
    }
    best_idx
}

mod fallback;
use fallback::*;

#[cfg(test)]
mod tests;
