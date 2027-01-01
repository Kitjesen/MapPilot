//! Unified 3D ESDF + 3D MPPI local obstacle-avoidance assist for `teleop_avoid`.
//!
//! Keeps open-space teleop 1:1 responsive and, when a 3D obstacle, cliff, or dynamic
//! prediction blocks the operator's forward lookahead on `ScanGridView`, executes
//! continuous 3D ESDF + 3D twin-cylinder MPPI (`Mppi3dController`) guided by a
//! terrain-following corridor reference. Every output passes `evaluate_final_safety_with_grid`.

use crate::control::{
    finite3, finite_or, finite_twist, is_stair_yaw_blocked, linear_speed, positive_or,
    slew_twist_with_launch, validate_margin_escape_kinematics, LtNavCmdSafetyDecision, LtNavTwist,
};
use crate::mppi_3d::{Mppi3dConfig, Mppi3dController, Mppi3dStepOutcome};
use crate::nav_gates::ActuatorModel;
use lingtu_nav_geom::scan_grid::{bisect_braking_scale, normalize_angle, ScanGridView, SupportQuery};
use lingtu_nav_local::esdf_3d::LocalEsdf3d;

const MIN_ASSIST_SPEED_MPS: f64 = 0.05;
const MANUAL_YAW_OVERRIDE_RPS: f64 = 0.15;
const MANUAL_DIR_CHANGE_RAD: f64 = 0.35;
const SIDE_MEMORY_S: f64 = 1.5;
const LOOKAHEAD_STEP_M: f64 = 0.14;
const PATH_LOOKAHEAD_M: f64 = 0.75;
const CLEAR_ALIGN_TOL_RAD: f64 = 0.08;
const CORRIDOR_REJOIN_TOL_M: f64 = 0.18;
const MAX_CORRIDOR_REJOIN_LAT_M: f64 = 3.0;
const REJOIN_DWELL_S: f64 = 0.30;
const DEAD_END_CONFIRM_S: f64 = 0.20;
const DEAD_END_RELEASE_S: f64 = 0.15;
const DEAD_END_PROBE_PERIOD_S: f64 = 0.20;
const BLOCKED_STICK_KEEP_DOT: f64 = 0.70;
const MAX_DETOUR_HEADING_RAD: f64 = 1.75; // ~100 deg: never U-turn backward on forward stick
const MAX_DETOUR_BACKTRACK_M: f64 = 0.25;
const MAX_UNOBS_BRIDGE_M: f64 = 0.38;
const MAX_UNOBS_DZ_M: f64 = 0.26;

/// Prefer onboard IMU pitch when already pitched (> 0.08 rad), or blend in
/// scanned ahead stair slope when approaching from flat ground.
#[inline]
pub fn combine_stair_pitch(pose_pitch: f64, ahead_pitch: f64) -> f64 {
    let (p, a) = (finite_or(pose_pitch, 0.0), finite_or(ahead_pitch, 0.0));
    if p.abs() <= 0.08 || (a.abs() > p.abs() && (a * p) > 0.0) { a } else { p }
}

/// Scalar kinematic, clearance, and heading parameters consumed by [`TeleopAvoidPlanner`].
#[derive(Clone, Copy, Debug)]
pub struct TeleopAvoidConfig {
    pub enabled: bool,
    pub tick_hz: f64,
    pub max_speed_mps: f64,
    pub max_vx_mps: f64,
    pub max_vy_mps: f64,
    pub max_yaw_rate_rad_s: f64,
    pub min_motion_speed_mps: f64,
    pub recovery_translation_speed_mps: f64,
    pub max_accel_mps2: f64,
    pub max_yaw_accel_rad_s2: f64,
    pub linear_decel_mps2: f64,
    pub yaw_decel_rad_s2: f64,
    pub heading_align_enter_rad: f64,
    pub heading_align_exit_rad: f64,
    pub goal_height_tolerance_m: f64,
    pub support_height_m: f64,
    pub turn_half_extents_m: Option<[f64; 2]>,
    pub actuator: ActuatorModel,
}

impl Default for TeleopAvoidConfig {
    fn default() -> Self {
        Self {
            enabled: true, tick_hz: 20.0, max_speed_mps: 0.8, max_vx_mps: 0.8, max_vy_mps: 0.8,
            max_yaw_rate_rad_s: 1.2, min_motion_speed_mps: 0.03,
            recovery_translation_speed_mps: 0.42, max_accel_mps2: 1.2, max_yaw_accel_rad_s2: 2.0,
            linear_decel_mps2: 1.8, yaw_decel_rad_s2: 3.0, heading_align_enter_rad: 0.9,
            heading_align_exit_rad: 0.35, goal_height_tolerance_m: 0.75, support_height_m: 0.38,
            turn_half_extents_m: None, actuator: ActuatorModel::quadruped_default(),
        }
    }
}

/// Live 3D obstacle-map and no-go query boundary for [`TeleopAvoidPlanner`].
pub trait TeleopScene {
    fn map_generation(&self) -> u64;
    fn no_go_revision(&self) -> u64;
    fn with_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        allow_boundary_departure: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R;
}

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

#[doc(hidden)]
#[derive(Default, Clone, Copy, Debug, PartialEq, Eq)]
pub enum AssistMode {
    #[default]
    None,
    DeadEndStop,
    Escape,
    Realign,
    Detour,
}

#[derive(Default, Clone, Copy, Debug)]
struct GridProbe {
    measured_blocked: bool,
    straight_blocked: bool,
    anchor_clear: bool,
    rejoin_clear: bool,
    in_margin: bool,
    eff_pitch: f64,
    detour_pitch: f64,
    has_layers: bool,
    has_ground_or_void: bool,
    bp_half_extents: Option<[f64; 2]>,
    brake_blocked: bool,
    has_preds: bool,
}

#[doc(hidden)]
#[derive(Clone, Copy)]
pub struct TickCtx {
    pub pos: [f64; 3],
    pub yaw: f64,
    pub base_pitch: f64,
    pub op_cmd: LtNavTwist,
    pub measured: LtNavTwist,
    pub measured_valid: bool,
    pub stick_angle: f64,
    pub move_yaw: f64,
    pub cmd_speed: f64,
    pub min_motion_speed_mps: f64,
    pub recovery_speed_mps: f64,
    pub max_vx: f64,
    pub max_vy: f64,
    pub max_wz: f64,
    pub linear_decel: f64,
    pub yaw_decel: f64,
    pub reaction_s: f64,
    pub measured_reaction_s: f64,
    pub step_dt: f64,
    pub support_h: f64,
    pub lookahead_m: f64,
    pub near_stationary: bool,
    pub mono_s: f64,
}

#[derive(Default)]
pub struct TeleopAvoidPlanner {
    preferred_side: f64,
    #[doc(hidden)] pub anchor_yaw: Option<f64>,
    #[doc(hidden)] pub anchor_cmd_angle: Option<f64>,
    #[doc(hidden)] pub anchor_pos: Option<[f64; 3]>,
    #[doc(hidden)] pub blocked_stick: Option<f64>,
    escape_sector: Option<u8>,
    last_avoid_s: f64,
    #[doc(hidden)] pub dead_end_latched: bool,
    dead_end_since_s: Option<f64>,
    dead_end_clear_since_s: Option<f64>,
    #[doc(hidden)] pub dead_end_latch_map_gen: u64,
    #[doc(hidden)] pub dead_end_probe_s: f64,
    rejoin_clear_since_s: Option<f64>,
    #[doc(hidden)] pub last_mode: AssistMode,
    #[doc(hidden)] pub last_cmd: Option<LtNavTwist>,
    last_cmd_s: f64,
}

impl TeleopAvoidPlanner {
    fn set_last_cmd(&mut self, cmd: LtNavTwist, mono_s: f64) {
        self.last_cmd = Some(cmd);
        self.last_cmd_s = mono_s;
    }

    fn ensure_anchor(&mut self, tc: &TickCtx) -> (f64, [f64; 3]) {
        let anchor = *self.anchor_yaw.get_or_insert(tc.move_yaw);
        self.anchor_cmd_angle.get_or_insert(tc.stick_angle);
        (anchor, *self.anchor_pos.get_or_insert(tc.pos))
    }

    fn clear_anchor(&mut self) {
        (self.anchor_yaw, self.anchor_cmd_angle, self.anchor_pos) = (None, None, None);
        (self.rejoin_clear_since_s, self.dead_end_since_s, self.last_mode) = (None, None, AssistMode::None);
    }

    fn clear_dead_end(&mut self) {
        (self.dead_end_latched, self.dead_end_since_s, self.dead_end_clear_since_s) = (false, None, None);
        (self.dead_end_latch_map_gen, self.dead_end_probe_s) = (0, -10.0);
    }

    pub fn reset(&mut self) {
        (self.preferred_side, self.blocked_stick, self.escape_sector) = (0.0, None, None);
        self.clear_anchor();
        self.clear_dead_end();
        (self.last_avoid_s, self.last_cmd, self.last_cmd_s) = (-10.0, None, 0.0);
    }

    pub fn reset_with(&mut self, mppi: &mut Mppi3dController) {
        self.reset();
        mppi.reset();
    }

    pub fn reset_command_shaper(&mut self, mppi: &mut Mppi3dController) {
        mppi.reset_shaper();
        self.last_cmd = Some(LtNavTwist::default());
    }

    pub fn observe_safety(
        &mut self,
        stick: LtNavTwist,
        decision: &LtNavCmdSafetyDecision,
        cfg: &TeleopAvoidConfig,
        mppi: &mut Mppi3dController,
    ) {
        let cmd = decision.cmd;
        let limited_stop = decision.slowed != 0
            && cfg.actuator.effective_twist([cmd.vx, cmd.vy, cmd.wz]) == [0.0; 3];
        if decision.stopped == 0 && !limited_stop {
            self.last_cmd = Some(cmd);
            if self.last_mode == AssistMode::Detour && decision.slowed != 0 {
                mppi.record_applied(cmd);
            }
            return;
        }
        self.reset_command_shaper(mppi);
        if self.is_active() {
            self.blocked_stick = Some(stick.vy.atan2(stick.vx));
        }
    }

    pub fn search_counts(&self) -> (u64, u64) { (0, 0) }
    pub fn is_active(&self) -> bool { self.anchor_yaw.is_some() || self.dead_end_latched }

    #[doc(hidden)]
    pub fn shape_assist_cmd(
        &mut self,
        target: LtNavTwist,
        mono_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
        min_motion_speed_mps: f64,
    ) -> LtNavTwist {
        let dt = self.last_cmd.map_or(0.0, |_| mono_s - self.last_cmd_s);
        let mut out = if let Some(prev) = self.last_cmd.filter(|_| dt.is_finite() && dt > 0.0 && dt <= 0.25) {
            let (acc_xy, decel_xy) = (1.6_f64.min(linear_decel) * dt, linear_decel.clamp(2.0, 3.0) * dt);
            let step_wz = yaw_decel.clamp(2.2, 3.2) * dt;
            let min_lin = min_motion_speed_mps.max(0.03);
            let target_lin = linear_speed(target);
            slew_twist_with_launch(
                prev, target, acc_xy, decel_xy, step_wz, step_wz,
                min_lin, (min_lin + 0.015).min(target_lin), linear_speed(prev) < min_lin, target_lin, None,
            )
        } else {
            target
        };
        if !finite_twist(out) { out = LtNavTwist::default(); }
        self.set_last_cmd(out, mono_s);
        out
    }

    fn stop_hold(&mut self, tc: &TickCtx, mode: AssistMode, reason: &'static str) -> TeleopAvoidOutcome {
        self.last_mode = mode;
        let cmd = self.shape_assist_cmd(
            LtNavTwist::default(), tc.mono_s, tc.linear_decel, tc.yaw_decel, tc.min_motion_speed_mps,
        );
        stop_outcome(cmd, reason)
    }

    fn dead_end_stop(&mut self, mono_s: f64, latch_gen: Option<u64>, mppi: &mut Mppi3dController) -> TeleopAvoidOutcome {
        if let Some(map_gen) = latch_gen {
            (self.dead_end_latched, self.dead_end_since_s, self.dead_end_clear_since_s) = (true, None, None);
            (self.dead_end_latch_map_gen, self.dead_end_probe_s, self.rejoin_clear_since_s) = (map_gen, mono_s, None);
        }
        mppi.reset();
        self.last_mode = AssistMode::DeadEndStop;
        self.set_last_cmd(LtNavTwist::default(), mono_s);
        stop_outcome(LtNavTwist::default(), "dead_end_stop")
    }

    fn confirm_dead_end(
        &mut self, tc: &TickCtx, map_gen: u64, pre_latch_dead_end_mode: bool, mppi: &mut Mppi3dController,
    ) -> TeleopAvoidOutcome {
        if !tc.near_stationary {
            self.dead_end_since_s = None;
            return self.stop_hold(tc, AssistMode::Escape, "teleop_3d_escape");
        }
        match self.dead_end_since_s {
            None => { self.dead_end_since_s = Some(tc.mono_s); self.stop_hold(tc, AssistMode::Escape, "teleop_3d_escape") }
            Some(since) if tc.mono_s - since >= DEAD_END_CONFIRM_S => self.dead_end_stop(tc.mono_s, Some(map_gen), mppi),
            Some(_) if pre_latch_dead_end_mode => {
                mppi.reset();
                self.rejoin_clear_since_s = None;
                self.stop_hold(tc, AssistMode::DeadEndStop, "dead_end_stop")
            }
            Some(_) => self.stop_hold(tc, AssistMode::Escape, "teleop_3d_escape"),
        }
    }

    fn check_dead_end_latch(
        &mut self, probe: GridProbe, map_gen: u64, mono_s: f64, mppi: &mut Mppi3dController,
    ) -> (Option<TeleopAvoidOutcome>, bool) {
        if !self.dead_end_latched { return (None, false); }
        if !probe.straight_blocked && probe.anchor_clear && !probe.in_margin {
            let since = *self.dead_end_clear_since_s.get_or_insert(mono_s);
            if mono_s - since >= DEAD_END_RELEASE_S {
                (self.dead_end_latched, self.dead_end_since_s, self.dead_end_clear_since_s) = (false, None, None);
                self.last_mode = AssistMode::None;
                return (None, false);
            }
        } else {
            self.dead_end_clear_since_s = None;
        }
        let can_probe = !probe.anchor_clear && !probe.in_margin && !probe.measured_blocked
            && ((self.dead_end_latch_map_gen > 0 && map_gen != self.dead_end_latch_map_gen) || probe.has_preds)
            && (mono_s - self.dead_end_probe_s) >= DEAD_END_PROBE_PERIOD_S;
        if !can_probe { return (Some(self.dead_end_stop(mono_s, None, mppi)), false); }
        (self.dead_end_probe_s, self.dead_end_latch_map_gen) = (mono_s, map_gen);
        (None, true)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn assist_pitched_with_config<S: TeleopScene>(
        &mut self, op_cmd: LtNavTwist, pos: [f64; 3], yaw: f64, pose_pitch: f64,
        measured: LtNavTwist, measured_valid: bool, mono_s: f64, cfg: &TeleopAvoidConfig,
        scene: &mut S, mppi: &mut Mppi3dController, esdf: &mut LocalEsdf3d,
    ) -> TeleopAvoidOutcome {
        let base_pitch = finite_or(pose_pitch, 0.0);
        let speed = linear_speed(op_cmd);
        if !cfg.enabled || !speed.is_finite() || speed < MIN_ASSIST_SPEED_MPS {
            self.reset_with(mppi);
            return passthrough(op_cmd, None);
        }
        // Reverse stays brake-only so backing out never spins around unexpectedly.
        if op_cmd.vx < -MIN_ASSIST_SPEED_MPS && op_cmd.vx.abs() >= op_cmd.vy.abs() {
            self.reset_with(mppi);
            let mut out = passthrough(op_cmd, None);
            out.margin_escaping = op_cmd.wz.abs() <= 1e-6
                && scene.with_grid_view(pos, yaw, true, mono_s, |view| {
                    view.is_some_and(|g| {
                        let eff = combine_stair_pitch(base_pitch, g.estimate_forward_pitch(pos, yaw, cfg.support_height_m));
                        pose_occupied(&g, pos, yaw, eff, false, true)
                    })
                });
            return out;
        }

        let tick_dt = 1.0 / positive_or(cfg.tick_hz, 20.0);
        let reaction_s = (2.0 * tick_dt).clamp(0.08, 0.14);
        let cmd_speed = speed.min(cfg.max_speed_mps);
        let stick_angle = op_cmd.vy.atan2(op_cmd.vx);
        let tc = TickCtx {
            pos, yaw, base_pitch, op_cmd, measured, measured_valid, stick_angle,
            move_yaw: normalize_angle(yaw + stick_angle), cmd_speed,
            min_motion_speed_mps: cfg.min_motion_speed_mps,
            recovery_speed_mps: cfg.recovery_translation_speed_mps.min(0.30),
            max_vx: cfg.max_vx_mps.min(cfg.max_speed_mps).max(0.1),
            max_vy: cfg.max_vy_mps.min(cfg.max_speed_mps).max(0.1),
            max_wz: cfg.max_yaw_rate_rad_s.max(0.2),
            linear_decel: cfg.linear_decel_mps2.max(0.5),
            yaw_decel: cfg.yaw_decel_rad_s2.max(1.0),
            reaction_s,
            measured_reaction_s: (2.0 * tick_dt).clamp(0.05, 0.10).min(reaction_s),
            step_dt: tick_dt.max(0.10),
            support_h: cfg.support_height_m,
            lookahead_m: (cmd_speed * 1.65).clamp(0.58, 1.55),
            near_stationary: !measured_valid || (linear_speed(measured) <= 0.14 && measured.wz.abs() <= 0.20),
            mono_s,
        };

        let dir_changed = self.anchor_yaw.is_some()
            && self.anchor_cmd_angle.is_some_and(|p| normalize_angle(stick_angle - p).abs() > MANUAL_DIR_CHANGE_RAD)
            || self.blocked_stick.is_some_and(|h| (stick_angle - h).cos() < BLOCKED_STICK_KEEP_DOT);
        if op_cmd.wz.abs() > MANUAL_YAW_OVERRIDE_RPS || dir_changed {
            self.preferred_side = if op_cmd.wz.abs() > MANUAL_YAW_OVERRIDE_RPS { op_cmd.wz.signum() } else { 0.0 };
            mppi.reset();
            self.clear_anchor();
            self.clear_dead_end();
            (self.blocked_stick, self.escape_sector) = (None, None);
        }

        let (s_cur, lat_err) = match (self.anchor_pos, self.anchor_yaw) {
            (Some(ap), Some(ay)) => corridor_frame(ap, ay, pos),
            _ => (0.0, 0.0),
        };
        let probe = self.probe_grid_state(scene, &tc, s_cur, lat_err);
        let map_gen = scene.map_generation();

        let (latch_hold, dead_end_probing) = self.check_dead_end_latch(probe, map_gen, mono_s, mppi);
        if let Some(outcome) = latch_hold { return outcome; }
        if !probe.straight_blocked
            || op_cmd.wz.abs() > MANUAL_YAW_OVERRIDE_RPS
            || self.blocked_stick.is_some_and(|h| {
                let d = normalize_angle(stick_angle - h);
                d.cos() < BLOCKED_STICK_KEEP_DOT || d.abs() > CLEAR_ALIGN_TOL_RAD
            })
        {
            (self.blocked_stick, self.escape_sector) = (None, None);
        }

        let previous_sector = self.escape_sector.take();
        if probe.in_margin {
            if self.blocked_stick.is_some() && previous_sector.is_none() {
                return passthrough(LtNavTwist::default(), None);
            }
            if let Some(outcome) = self.try_margin_escape(scene, &tc, probe, previous_sector, map_gen, mppi) {
                return outcome;
            }
        }

        let fallback = if self.blocked_stick.is_some() { LtNavTwist::default() } else { op_cmd };
        if probe.measured_blocked {
            mppi.reset_shaper();
            if probe.anchor_clear { self.dead_end_since_s = None; }
            (self.last_mode, self.rejoin_clear_since_s) = (AssistMode::None, None);
            return passthrough(fallback, None);
        }

        let clear_ok = !probe.straight_blocked && probe.anchor_clear;
        if clear_ok { self.rejoin_clear_since_s.get_or_insert(mono_s); } else { self.rejoin_clear_since_s = None; }

        if !dead_end_probing {
            if let Some(outcome) = self.try_rejoin_or_realign(scene, &tc, probe, lat_err, clear_ok, mppi) {
                return outcome;
            }
        }

        self.last_avoid_s = mono_s;
        let (anchor, anchor_pos) = self.ensure_anchor(&tc);

        if let Some(outcome) = self.try_mppi_detour(
            scene, &tc, probe, anchor, anchor_pos, s_cur, map_gen, dead_end_probing, cfg, mppi, esdf,
        ) {
            return outcome;
        }
        if dead_end_probing { return self.dead_end_stop(mono_s, None, mppi); }
        let can_creep = !probe.has_ground_or_void && !probe.brake_blocked
            && self.blocked_stick.is_none() && self.last_mode != AssistMode::Detour;
        if probe.anchor_clear || can_creep {
            mppi.reset();
            (self.dead_end_since_s, self.last_mode, self.rejoin_clear_since_s) = (None, AssistMode::None, None);
            return passthrough(fallback, None);
        }
        self.confirm_dead_end(&tc, map_gen, true, mppi)
    }

    fn probe_grid_state<S: TeleopScene>(&self, scene: &mut S, tc: &TickCtx, s_cur: f64, lat_err: f64) -> GridProbe {
        scene.with_grid_view(tc.pos, tc.yaw, false, tc.mono_s, |view| {
            let Some(g) = view else {
                return GridProbe { anchor_clear: true, eff_pitch: tc.base_pitch, detour_pitch: tc.base_pitch, ..GridProbe::default() };
            };
            let eff_pitch = combine_stair_pitch(tc.base_pitch, g.estimate_forward_pitch(tc.pos, tc.yaw, tc.support_h));
            let has_layers = g.has_full_body();
            let has_ground_or_void = has_layers && g.has_ground_or_void(tc.pos[2], tc.support_h);
            let bp_half_extents = has_layers
                .then(|| g.grid.body_profile().map(|b| [b.lower_half_length_m, b.lower_half_width_m]))
                .flatten();
            let in_margin = pose_occupied(&g, tc.pos, tc.yaw, eff_pitch, false, true);
            let measured_blocked = (tc.measured_valid && !finite_twist(tc.measured))
                || (tc.measured_valid
                    && (linear_speed(tc.measured) > 0.06 || tc.measured.wz.abs() > 0.12)
                    && g.braking_occupancy(
                        tc.pos, tc.yaw, eff_pitch, tc.measured.vx, tc.measured.vy, tc.measured.wz,
                        tc.measured_reaction_s, tc.linear_decel, tc.yaw_decel,
                    ) != 0);
            let brake_blocked = g.braking_occupancy(
                tc.pos, tc.yaw, eff_pitch, tc.op_cmd.vx, tc.op_cmd.vy, tc.op_cmd.wz,
                tc.reaction_s, tc.linear_decel, tc.yaw_decel,
            ) != 0;
            let straight_blocked = brake_blocked
                || !trace_arc(&g, tc.pos, tc.yaw, eff_pitch, tc.op_cmd, None, tc.lookahead_m, false).0;
            let detour_pitch = if eff_pitch.abs() > 0.08 {
                eff_pitch
            } else if straight_blocked {
                let probe_yaw = self.anchor_yaw.unwrap_or(tc.move_yaw);
                let (sy, cy) = probe_yaw.sin_cos();
                [0.85_f64, -0.85, 1.25, -1.25].into_iter().fold(0.0_f64, |flank, lat| {
                    let p = g.estimate_forward_pitch([tc.pos[0] - lat * sy, tc.pos[1] + lat * cy, tc.pos[2]], probe_yaw, tc.support_h);
                    if p.abs() > flank.abs() { p } else { flank }
                })
            } else { 0.0 };
            let anchor_clear = match self.anchor_yaw {
                Some(anc) => ray_is_clear(&g, tc.pos, anc, eff_pitch, tc.lookahead_m),
                None => !straight_blocked,
            };
            let rejoin_clear = match (self.anchor_pos, self.anchor_yaw) {
                (Some(ap), Some(ay)) if lat_err.abs() > CORRIDOR_REJOIN_TOL_M && lat_err.abs() <= MAX_CORRIDOR_REJOIN_LAT_M => {
                    let side_cmd = LtNavTwist { vx: 0.0, vy: -lat_err.signum(), wz: 0.0 };
                    let fwd_cmd = LtNavTwist { vx: 1.0, vy: 0.0, wz: 0.0 };
                    [1.5, 2.0, 2.6, 1.0].into_iter().any(|fwd| {
                        let sample_pt = |ds: f64, lat: f64| {
                            let mut pt = corridor_point(ap, ay, s_cur + ds, lat, tc.pos[2]);
                            pt[2] = surface_z_along(&g, tc.pos, ay, [pt[0], pt[1]], tc.support_h, eff_pitch);
                            pt
                        };
                        let (pt, lane_pt, mid_pt) = (sample_pt(fwd, 0.0), sample_pt(fwd, lat_err), sample_pt(0.5 * fwd, 0.5 * lat_err));
                        !pose_occupied(&g, pt, ay, eff_pitch, true, false)
                            && !g.prediction_intersects(pt, ay, pt, ay)
                            && !pose_occupied(&g, mid_pt, ay, eff_pitch, true, false)
                            && !g.prediction_intersects(tc.pos, tc.yaw, mid_pt, ay)
                            && trace_arc(&g, tc.pos, ay, eff_pitch, fwd_cmd, None, fwd, false).0
                            && trace_arc(&g, lane_pt, ay, eff_pitch, side_cmd, None, lat_err.abs(), false).0
                    })
                }
                _ => false,
            };
            GridProbe {
                measured_blocked, straight_blocked, anchor_clear, rejoin_clear, in_margin,
                eff_pitch, detour_pitch, has_layers, has_ground_or_void, bp_half_extents, brake_blocked,
                has_preds: !g.grid.predictions().is_empty(),
            }
        })
    }

    #[allow(clippy::too_many_arguments)]
    fn try_margin_escape<S: TeleopScene>(
        &mut self, scene: &mut S, tc: &TickCtx, probe: GridProbe,
        previous_sector: Option<u8>, map_gen: u64, mppi: &mut Mppi3dController,
    ) -> Option<TeleopAvoidOutcome> {
        (self.last_avoid_s, self.rejoin_clear_since_s) = (tc.mono_s, None);
        let (anchor, _) = self.ensure_anchor(tc);
        let escape_choice = scene.with_grid_view(tc.pos, tc.yaw, true, tc.mono_s, |view| {
            select_margin_escape(&view?, tc, probe.eff_pitch, anchor, self.preferred_side, previous_sector)
        });
        if let Some((sector, cmd, end_pos)) = escape_choice {
            let (fwd, lat) = corridor_frame(tc.pos, anchor, end_pos);
            if (probe.has_ground_or_void || probe.eff_pitch.abs() > 0.08)
                && fwd < -0.05 && (lat.abs() < 0.08 || probe.eff_pitch.abs() > 0.08) && !probe.anchor_clear
            {
                return Some(self.confirm_dead_end(tc, map_gen, false, mppi));
            }
            mppi.reset_shaper();
            self.escape_sector = Some(sector);
            if cmd.vx * tc.op_cmd.vx + cmd.vy * tc.op_cmd.vy < -1e-6 { self.blocked_stick = Some(tc.stick_angle); }
            (self.dead_end_since_s, self.last_mode) = (None, AssistMode::Escape);
            self.set_last_cmd(cmd, tc.mono_s);
            return Some(TeleopAvoidOutcome {
                cmd, active: true, replanned: previous_sector != Some(sector),
                local_path: Some(vec![tc.pos, end_pos]), reason: "teleop_3d_escape",
                margin_escaping: true, using_spline: false,
            });
        }
        if (probe.has_layers || probe.eff_pitch.abs() > 0.08) && !probe.anchor_clear && tc.near_stationary {
            return Some(self.confirm_dead_end(tc, map_gen, false, mppi));
        }
        self.dead_end_since_s = None;
        None
    }

    fn release_to_passthrough<S: TeleopScene>(
        &mut self, scene: &mut S, tc: &TickCtx, eff_pitch: f64, mppi: &mut Mppi3dController,
    ) -> TeleopAvoidOutcome {
        mppi.reset();
        self.clear_anchor();
        self.set_last_cmd(tc.op_cmd, tc.mono_s);
        if tc.mono_s - self.last_avoid_s > SIDE_MEMORY_S { self.preferred_side = 0.0; }
        let preview = scene.with_grid_view(tc.pos, tc.yaw, false, tc.mono_s, |view| {
            let (_, pts) = trace_arc(&view?, tc.pos, tc.yaw, eff_pitch, tc.op_cmd, None, tc.lookahead_m.clamp(1.0, 1.8), true);
            (pts.len() >= 2).then_some(pts)
        });
        passthrough(tc.op_cmd, preview)
    }

    #[allow(clippy::too_many_arguments)]
    fn try_rejoin_or_realign<S: TeleopScene>(
        &mut self, scene: &mut S, tc: &TickCtx, probe: GridProbe,
        lat_err: f64, clear_ok: bool, mppi: &mut Mppi3dController,
    ) -> Option<TeleopAvoidOutcome> {
        let Some(anc) = self.anchor_yaw else {
            return (!probe.straight_blocked).then(|| self.release_to_passthrough(scene, tc, probe.eff_pitch, mppi));
        };
        let settled = matches!(self.last_mode, AssistMode::Realign | AssistMode::None)
            || self.rejoin_clear_since_s.is_some_and(|t0| tc.mono_s - t0 >= REJOIN_DWELL_S);
        if !(clear_ok && settled) { return None; }
        let aligned = normalize_angle(anc - tc.yaw).abs() <= CLEAR_ALIGN_TOL_RAD;
        let on_corridor = lat_err.abs() <= CORRIDOR_REJOIN_TOL_M;
        let on_stairs = probe.eff_pitch.abs() > 0.16 || probe.detour_pitch.abs() > 0.16;
        if on_stairs || (aligned && self.last_cmd.is_none_or(|c| c.wz.abs() <= 0.28) && (on_corridor || !probe.rejoin_clear)) {
            return Some(self.release_to_passthrough(scene, tc, probe.eff_pitch, mppi));
        }

        let rejoining = !on_corridor && probe.rejoin_clear;
        let target_yaw = if rejoining {
            let h_off = normalize_angle(tc.yaw - anc);
            let lat_pred = lat_err + tc.cmd_speed * h_off.sin() * (0.25 + 0.50 * h_off.abs() / (0.65 * tc.max_wz));
            let (denom, max_rad) = if probe.has_layers {
                (0.95, 0.52)
            } else {
                let wb = ((lat_err.abs() - 0.45) / 0.45).clamp(0.0, 1.0);
                (1.65 - 0.55 * wb, 0.38 + 0.14 * wb)
            };
            normalize_angle(anc + (-lat_pred / denom).atan().clamp(-max_rad, max_rad))
        } else { anc };
        let steer_err = normalize_angle(target_yaw - tc.yaw);
        let unwinding = rejoining && (normalize_angle(tc.yaw - anc) * steer_err) < 0.0;
        let wz_gain = if !rejoining { 2.4 } else if unwinding { 2.5 } else { 1.85 };
        let align_slow = if rejoining && (!unwinding || steer_err.abs() <= 0.25) {
            steer_err.cos().clamp(0.35, 1.0)
        } else if !rejoining && on_corridor && steer_err.abs() > 0.25 {
            (1.0 - 1.1 * steer_err.abs()).clamp(0.15, 1.0)
        } else {
            steer_err.cos().clamp(if rejoining { 0.20 } else { 0.35 }, 1.0)
        };
        let raw = LtNavTwist { vx: (tc.cmd_speed * align_slow).min(tc.max_vx), vy: 0.0, wz: (wz_gain * steer_err).clamp(-tc.max_wz, tc.max_wz) };
        let (realign_cmd, preview) = scene.with_grid_view(tc.pos, tc.yaw, false, tc.mono_s, |view| {
            let g = view?;
            let (cmd, _) = fit_braking_linear_speed(&g, tc, probe.eff_pitch, raw)?;
            let ok = if rejoining {
                (linear_speed(cmd) >= tc.min_motion_speed_mps || cmd.wz.abs() >= 0.08)
                    && trace_arc(&g, tc.pos, tc.yaw, probe.eff_pitch, cmd, Some(target_yaw), tc.lookahead_m.min(1.1), false).0
            } else {
                linear_speed(cmd) >= tc.min_motion_speed_mps || (probe.eff_pitch.abs() <= 0.08 && cmd.wz.abs() >= 0.08)
            };
            ok.then(|| {
                let (_, pts) = trace_arc(&g, tc.pos, tc.yaw, probe.eff_pitch, cmd, Some(target_yaw), tc.lookahead_m.clamp(1.0, 1.35), true);
                (cmd, (pts.len() >= 2).then_some(pts))
            })
        })?;

        mppi.reset();
        self.dead_end_since_s = None;
        let cmd = self.shape_assist_cmd(realign_cmd, tc.mono_s, tc.linear_decel, tc.yaw_decel.min(2.4), tc.min_motion_speed_mps);
        self.last_mode = AssistMode::Realign;
        Some(TeleopAvoidOutcome {
            cmd, active: true, replanned: false, local_path: preview,
            reason: "teleop_3d_realign", margin_escaping: false, using_spline: false,
        })
    }

    #[allow(clippy::too_many_arguments)]
    fn try_mppi_detour<S: TeleopScene>(
        &mut self, scene: &mut S, tc: &TickCtx, probe: GridProbe, anchor: f64, anchor_pos: [f64; 3],
        s_cur: f64, map_gen: u64, dead_end_probing: bool, cfg: &TeleopAvoidConfig,
        mppi: &mut Mppi3dController, esdf: &mut LocalEsdf3d,
    ) -> Option<TeleopAvoidOutcome> {
        let mppi_cfg = Mppi3dConfig {
            max_speed_mps: tc.cmd_speed.min(tc.max_vx.hypot(tc.max_vy)).max(tc.min_motion_speed_mps),
            min_speed_mps: tc.min_motion_speed_mps,
            max_lateral_mps: if tc.max_vy >= 0.20 { tc.max_vy.min(0.35) } else { 0.0 },
            max_accel_mps2: cfg.max_accel_mps2.clamp(1.4, tc.linear_decel.clamp(1.4, 2.2)),
            max_yaw_rate_rad_s: tc.max_wz,
            max_yaw_accel_rad_s2: cfg.max_yaw_accel_rad_s2.max(tc.yaw_decel).clamp(2.2, 3.2),
            heading_align_enter_rad: cfg.heading_align_enter_rad,
            heading_align_exit_rad: cfg.heading_align_exit_rad,
            acceptance_radius_m: 0.20,
            height_tolerance_m: cfg.goal_height_tolerance_m,
            rect_half_extents: probe.bp_half_extents.or(cfg.turn_half_extents_m),
            support_height_m: tc.support_h,
            cross_traffic_yield: false,
            esdf_margin_m: 0.34,
            temperature: 0.45,
            actuator: cfg.actuator,
            ..Mppi3dConfig::default()
        };
        if self.last_mode != AssistMode::Detour {
            if let Some(prev) = self.last_cmd.filter(|c| linear_speed(*c) >= tc.min_motion_speed_mps || c.wz.abs() >= 0.08) {
                mppi.sync_last_cmd(prev);
            }
        }
        let gf_rev = scene.no_go_revision();
        let (mppi_outcome, safe_twist) = scene.with_grid_view(tc.pos, tc.yaw, true, tc.mono_s, |view| {
            let Some(g) = view else { return (Mppi3dStepOutcome::Blocked("grid_unavailable"), None); };
            let fb = build_corridor_reference(&g, tc.pos, anchor_pos, anchor, s_cur, probe.detour_pitch, tc.support_h);
            let (z_lo, z_hi) = Mppi3dController::local_z_bounds(tc.pos, &fb, g.grid.cylinder_offset());
            esdf.update_if_needed_for_z_range(&g, tc.pos, z_lo, z_hi, map_gen, gf_rev);
            let out = mppi.step(tc.pos, tc.yaw, tc.measured, &fb, fb[4], None, false, tc.mono_s, &mppi_cfg, &g, esdf);
            let safe = match &out {
                Mppi3dStepOutcome::Command { twist, margin_escaping, local_path, .. } => {
                    validate_mppi_twist(&g, tc, probe, anchor, *twist, *margin_escaping, local_path)
                }
                _ => None,
            };
            (out, safe)
        });

        let (Mppi3dStepOutcome::Command { local_path, margin_escaping, .. }, Some(raw_cmd)) = (mppi_outcome, safe_twist) else {
            return None;
        };
        let lp_end = local_path.last().copied().unwrap_or(tc.pos);
        let (lp_fwd, lp_lat) = corridor_frame(tc.pos, anchor, lp_end);
        let lp_disp = lp_fwd.hypot(lp_lat);
        let active_cmd = linear_speed(raw_cmd) >= tc.min_motion_speed_mps || raw_cmd.wz.abs() >= 0.15;
        let min_disp = if dead_end_probing { 0.58 }
            else if probe.eff_pitch.abs() > 0.08 || probe.detour_pitch.abs() > 0.08 { 0.15 }
            else if raw_cmd.wz.abs() >= 0.20 && lp_lat.abs() >= 0.18 { 0.28 }
            else if self.last_mode == AssistMode::Detour && active_cmd { 0.38 }
            else { (tc.cmd_speed * 0.95).clamp(0.40, 0.50) };
        let probe_ok = !dead_end_probing
            || ((lp_fwd >= 0.54 || lp_lat.abs() >= 0.35 || (lp_fwd >= 0.35 && lp_disp >= 0.58)) && active_cmd);
        if !(probe_ok && lp_disp >= min_disp) { return None; }
        if dead_end_probing { (self.dead_end_latched, self.dead_end_clear_since_s) = (false, None); }
        if self.preferred_side == 0.0 && mppi.detour_side() != 0 { self.preferred_side = mppi.detour_side() as f64; }
        let replanned = self.last_mode != AssistMode::Detour;
        let cmd = if margin_escaping {
            self.set_last_cmd(raw_cmd, tc.mono_s);
            raw_cmd
        } else {
            let shaped = self.shape_assist_cmd(raw_cmd, tc.mono_s, tc.linear_decel, tc.yaw_decel, tc.min_motion_speed_mps);
            mppi.record_applied(shaped);
            shaped
        };
        (self.blocked_stick, self.dead_end_since_s, self.last_mode) = (None, None, AssistMode::Detour);
        Some(TeleopAvoidOutcome {
            cmd, active: true, replanned, local_path: Some(local_path),
            reason: "teleop_3d_detour", margin_escaping, using_spline: true,
        })
    }
}

// ============================================================================
// 3D Terrain-Following, Braking-Safe Kinematics, and Margin Escape Helpers
// ============================================================================

fn passthrough(cmd: LtNavTwist, local_path: Option<Vec<[f64; 3]>>) -> TeleopAvoidOutcome {
    TeleopAvoidOutcome { cmd, active: false, replanned: false, local_path, reason: "", margin_escaping: false, using_spline: false }
}

fn stop_outcome(cmd: LtNavTwist, reason: &'static str) -> TeleopAvoidOutcome {
    TeleopAvoidOutcome { cmd, active: true, replanned: false, local_path: None, reason, margin_escaping: false, using_spline: false }
}

fn validate_mppi_twist(
    g: &ScanGridView<'_>, tc: &TickCtx, probe: GridProbe, anchor: f64,
    twist: LtNavTwist, margin_escaping: bool, local_path: &[[f64; 3]],
) -> Option<LtNavTwist> {
    let yielding = !g.grid.predictions().is_empty()
        && g.prediction_intersects(tc.pos, tc.yaw, corridor_point(tc.pos, tc.move_yaw, tc.lookahead_m, 0.0, tc.pos[2]), tc.yaw);
    let opposing = linear_speed(twist) > 1e-6
        && normalize_angle(tc.yaw + twist.vy.atan2(twist.vx) - anchor).abs() > MAX_DETOUR_HEADING_RAD;
    let fwd_detour = detour_is_forward_feasible(tc.pos, anchor, local_path);
    let minor_noise_rev = twist.vx >= -0.08 && (twist.vy.abs() >= 0.10 || twist.wz.abs() >= 0.15) && fwd_detour;
    if !yielding && tc.op_cmd.vx > MIN_ASSIST_SPEED_MPS && twist.vx < -0.02 && !minor_noise_rev { return None; }
    if !margin_escaping && !yielding && probe.eff_pitch.abs() <= 0.08 && ((opposing && !minor_noise_rev) || !fwd_detour) {
        return None;
    }
    let mut fwd = twist;
    if !yielding && tc.op_cmd.vx > MIN_ASSIST_SPEED_MPS && fwd.vx < 0.0 { fwd.vx = 0.0; }
    if margin_escaping { return Some(fwd); }
    let (fitted, scaled) = fit_braking_linear_speed(g, tc, probe.eff_pitch, fwd)?;
    if !scaled { return Some(fitted); }
    if linear_speed(fitted) >= tc.min_motion_speed_mps {
        let look = (linear_speed(fitted) * 0.45).clamp(0.16, 0.35);
        trace_arc(g, tc.pos, tc.yaw, probe.eff_pitch, fitted, None, look, false).0.then_some(fitted)
    } else {
        (!is_stair_yaw_blocked(g, tc.pos, anchor, probe.eff_pitch, 0.0, true, 0.80) && fitted.wz.abs() >= 0.20).then_some(fitted)
    }
}

#[derive(Clone, Copy, Debug)]
struct TerrainFollowState {
    z: f64,
    pitch: f64,
    roll: f64,
    unobs_dist: f64,
    unobs_dz: f64,
}

impl TerrainFollowState {
    fn init(g: &ScanGridView<'_>, pos: [f64; 3], yaw: f64, pose_pitch: f64) -> Self {
        let (mut pitch, mut roll) = (finite_or(pose_pitch, 0.0), 0.0);
        if g.has_full_body() {
            if let SupportQuery::Supported(sp) = g.query_4wheel_support_pitched([pos[0], pos[1]], yaw, pos[2], pitch) {
                (pitch, roll) = (combine_stair_pitch(sp.pitch, pitch), sp.roll);
            }
        }
        Self { z: pos[2], pitch, roll, unobs_dist: 0.0, unobs_dz: 0.0 }
    }

    /// Advance one terrain-following step; returns `false` only on `SupportQuery::Blocked`.
    fn step(&mut self, g: &ScanGridView<'_>, x: f64, y: f64, yaw: f64, step_xy: f64, step_fwd: f64, max_dz: f64) -> bool {
        if g.has_full_body() {
            match g.query_4wheel_support_pitched([x, y], yaw, self.z, self.pitch) {
                SupportQuery::Supported(sp) => {
                    *self = Self { z: sp.base_z, pitch: sp.pitch, roll: sp.roll, unobs_dist: 0.0, unobs_dz: 0.0 };
                    return true;
                }
                SupportQuery::Blocked => return false,
                SupportQuery::Unobserved => {}
            }
        }
        let bridge_m = g.grid.body_profile().map_or(MAX_UNOBS_BRIDGE_M, |bp| bp.wheelbase_half_m.clamp(0.25, MAX_UNOBS_BRIDGE_M));
        let step_abs = step_xy.max(0.0);
        let rem = (bridge_m - self.unobs_dist).max(0.0);
        if rem > 0.0 {
            let d_eff = if step_abs > 1e-6 { step_fwd * (rem.min(step_abs) / step_abs) } else { step_fwd };
            let raw_dz = (d_eff * self.pitch.tan().clamp(-0.85, 0.85)).clamp(-max_dz, max_dz);
            let next_udz = (self.unobs_dz + raw_dz).clamp(-MAX_UNOBS_DZ_M, MAX_UNOBS_DZ_M);
            self.z += next_udz - self.unobs_dz;
            self.unobs_dz = next_udz;
        }
        self.unobs_dist += step_abs;
        if self.unobs_dist >= bridge_m { (self.pitch, self.roll) = (0.0, 0.0); }
        true
    }

    #[allow(clippy::too_many_arguments)]
    fn advance_segment(
        &mut self, g: &ScanGridView<'_>, from_xy: [f64; 2], to_xy: [f64; 2], heading: f64,
        step_len: f64, max_steps: usize, max_dz: f64, project_fwd: bool, blocked_pitch: Option<(f64, bool)>,
    ) {
        let (dx, dy) = (to_xy[0] - from_xy[0], to_xy[1] - from_xy[1]);
        let dist = dx.hypot(dy);
        if !dist.is_finite() || dist <= 1e-4 { return; }
        let n = ((dist / step_len).ceil() as usize).clamp(1, max_steps);
        let step_xy = dist / (n as f64);
        let step_fwd = if project_fwd { (dx * heading.cos() + dy * heading.sin()) / (n as f64) } else { step_xy };
        for i in 1..=n {
            let t = (i as f64) / (n as f64);
            if !self.step(g, from_xy[0] + t * dx, from_xy[1] + t * dy, heading, step_xy, step_fwd, max_dz) {
                if let Some((bp, use_when_flat)) = blocked_pitch {
                    let sp = if self.pitch.abs() > 0.08 {
                        combine_stair_pitch(self.pitch, bp)
                    } else if use_when_flat { bp } else { 0.0 };
                    if sp.abs() > 0.08 {
                        self.z += (step_xy * sp.tan().clamp(-0.85, 0.85)).clamp(-max_dz, max_dz);
                        self.pitch = sp;
                    }
                }
            }
        }
    }
}

/// Build the 5-point terrain-following corridor reference passed to `Mppi3dController`.
#[doc(hidden)]
pub fn build_corridor_reference(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    anchor_pos: [f64; 3],
    anchor: f64,
    s_cur: f64,
    detour_pitch: f64,
    _support_h: f64,
) -> [[f64; 3]; 5] {
    let (_, lat_cur) = corridor_frame(anchor_pos, anchor, pos);
    let (start_lat, end_lat) = if lat_cur.abs() > 1.2 {
        (lat_cur * ((lat_cur.abs() - 1.2) / 0.6).clamp(0.0, 1.0), lat_cur.signum() * (lat_cur.abs() - 1.8).max(0.0))
    } else { (0.0, 0.0) };
    let mut fb = [pos; 5];
    let mut prev = pos;
    let mut st = TerrainFollowState::init(g, pos, anchor, detour_pitch);
    for (slot, &ds) in fb.iter_mut().zip([0.0_f64, 0.8, 1.6, 2.4, 3.2].iter()) {
        let mut pt = corridor_point(anchor_pos, anchor, s_cur + ds, start_lat + (end_lat - start_lat) * (ds / 3.2), st.z);
        if ds > 0.0 {
            st.advance_segment(g, [prev[0], prev[1]], [pt[0], pt[1]], anchor, 0.25, usize::MAX, 0.28, false, Some((detour_pitch, ds <= 1.8)));
            pt[2] = st.z;
        }
        *slot = pt;
        prev = pt;
    }
    fb
}

fn surface_z_along(
    g: &ScanGridView<'_>, start: [f64; 3], heading: f64, target_xy: [f64; 2], support_height_m: f64, pose_pitch: f64,
) -> f64 {
    if support_height_m <= 0.05 { return start[2]; }
    let mut st = TerrainFollowState::init(g, start, heading, pose_pitch);
    st.advance_segment(g, [start[0], start[1]], target_xy, heading, 0.35, 12, if g.has_full_body() { 0.28 } else { 0.24 }, true, None);
    st.z
}

#[inline]
fn cyl_occ_pitched(g: &ScanGridView<'_>, pos: [f64; 3], yaw: f64, pitch: f64) -> i32 {
    if pitch.is_finite() && pitch.abs() > 0.08 {
        let (sy, cy) = yaw.sin_cos();
        g.cylinder_occupancy_pitched(pos, yaw, cy, sy, g.cylinder_offset() * pitch.sin())
    } else {
        g.cylinder_occupancy(pos, yaw)
    }
}

fn pose_occupied(
    g: &ScanGridView<'_>, pos: [f64; 3], yaw: f64, pitch: f64, snap_z: bool, fallback_turn_clear: bool,
) -> bool {
    if g.has_full_body() {
        if !yaw.is_finite() { return true; }
        let (sy, cy) = yaw.sin_cos();
        let p_sin = if pitch.is_finite() { pitch.sin() } else { 0.0 };
        return g.grounded_pose_occupancy_sc(pos, cy, sy, p_sin, snap_z, true).0 != 0;
    }
    if pitch.is_finite() && pitch.abs() > 0.08 {
        !g.grid.valid() || !finite3(pos) || !yaw.is_finite() || cyl_occ_pitched(g, pos, yaw, pitch) != 0
    } else if fallback_turn_clear {
        !g.turn_clear(pos, yaw, yaw)
    } else {
        !g.pose_clear(pos, yaw)
    }
}

fn ray_is_clear(g: &ScanGridView<'_>, pos: [f64; 3], heading: f64, pose_pitch: f64, dist_m: f64) -> bool {
    trace_arc(g, pos, heading, pose_pitch, LtNavTwist { vx: 1.0, vy: 0.0, wz: 0.0 }, None, dist_m, false).0
}

#[allow(clippy::too_many_arguments)]
fn trace_arc(
    g: &ScanGridView<'_>, pos: [f64; 3], yaw: f64, pose_pitch: f64,
    cmd: LtNavTwist, target_yaw: Option<f64>, dist_m: f64, collect_pts: bool,
) -> (bool, Vec<[f64; 3]>) {
    let speed = linear_speed(cmd);
    if speed <= 1e-4 || dist_m <= 1e-4 { return (true, Vec::new()); }
    let dt_base = (LOOKAHEAD_STEP_M / speed).clamp(0.04, 0.25);
    let total_t = (dist_m / speed).min(4.5);
    let steps = ((total_t / dt_base).ceil() as usize).clamp(1, 32);
    let dt = (total_t / steps as f64).min(dt_base);
    let step_xy = speed * dt;
    let max_dz = 0.22_f64.max((step_xy * 0.78 + 0.08).min(0.25));
    let has_layers = g.has_full_body();
    let (mut x, mut y, mut psi) = (pos[0], pos[1], yaw);
    let mut st = TerrainFollowState::init(g, pos, yaw, pose_pitch);
    let mut prev2 = pos;
    let mut pts = if collect_pts { let mut v = Vec::with_capacity(steps + 1); v.push(pos); v } else { Vec::new() };
    for _ in 0..steps {
        let (prev, prev_psi) = ([x, y, st.z], psi);
        let (s, c) = (psi + 0.5 * cmd.wz * dt).sin_cos();
        x += (c * cmd.vx - s * cmd.vy) * dt;
        y += (s * cmd.vx + c * cmd.vy) * dt;
        let dpsi = match target_yaw {
            Some(ty) => {
                let (rem, step) = (normalize_angle(ty - psi), cmd.wz * dt);
                if rem * step <= 0.0 { 0.0 } else if rem.abs() < step.abs() { rem } else { step }
            }
            None => cmd.wz * dt,
        };
        psi = normalize_angle(psi + dpsi);
        if !st.step(g, x, y, psi, step_xy, cmd.vx * dt, max_dz) { return (false, pts); }
        let next = [x, y, st.z];
        let occ = if has_layers {
            g.full_body_occupancy_3d(next, psi, st.pitch, st.roll)
        } else {
            let span_xy = (next[0] - prev2[0]).hypot(next[1] - prev2[1]);
            let dz = next[2] - prev2[2];
            let step_p = if span_xy >= 0.12 && dz.abs() >= 0.08 { dz.atan2(span_xy).clamp(-0.80, 0.80) } else { 0.0 };
            cyl_occ_pitched(g, next, psi, combine_stair_pitch(st.pitch, step_p))
        };
        if occ != 0 || g.prediction_intersects(prev, prev_psi, next, psi) { return (false, pts); }
        prev2 = prev;
        if collect_pts { pts.push(next); }
    }
    (true, pts)
}

/// Keep full steering `cmd.wz` while bisecting the largest safe linear speed scale
/// verified both now and one control step ahead.
fn fit_braking_linear_speed(g: &ScanGridView<'_>, tc: &TickCtx, pose_pitch: f64, cmd: LtNavTwist) -> Option<(LtNavTwist, bool)> {
    let eff_pitch = finite_or(pose_pitch, 0.0);
    let mut zero_blocked = false;
    let s = bisect_braking_scale(|scale| {
        let c = LtNavTwist { vx: cmd.vx * scale, vy: cmd.vy * scale, wz: cmd.wz };
        let mut occ = g.braking_occupancy(
            tc.pos, tc.yaw, eff_pitch, c.vx, c.vy, c.wz, tc.reaction_s, tc.linear_decel, tc.yaw_decel,
        );
        if occ == 0 && linear_speed(c) > 0.08 {
            let (s0, c0) = (tc.yaw + 0.5 * c.wz * tc.step_dt).sin_cos();
            let (nx, ny) = (tc.pos[0] + (c0 * c.vx - s0 * c.vy) * tc.step_dt, tc.pos[1] + (s0 * c.vx + c0 * c.vy) * tc.step_dt);
            let nyaw = normalize_angle(tc.yaw + c.wz * tc.step_dt);
            let nz = if eff_pitch.abs() > 0.08 && g.has_full_body() {
                match g.query_4wheel_support_pitched([nx, ny], nyaw, tc.pos[2], eff_pitch) {
                    SupportQuery::Supported(sp) => sp.base_z,
                    _ => tc.pos[2] + (c.vx * tc.step_dt * eff_pitch.tan()).clamp(-0.20, 0.20),
                }
            } else { tc.pos[2] };
            occ = g.braking_occupancy(
                [nx, ny, nz], nyaw, eff_pitch, c.vx, c.vy, c.wz, tc.reaction_s, tc.linear_decel, tc.yaw_decel,
            );
        }
        if scale == 0.0 && occ != 0 { zero_blocked = true; }
        occ
    });
    (!zero_blocked).then_some((LtNavTwist { vx: cmd.vx * s, vy: cmd.vy * s, wz: cmd.wz }, s < 1.0))
}

#[inline]
fn corridor_frame(anchor_pos: [f64; 3], anchor_yaw: f64, pos: [f64; 3]) -> (f64, f64) {
    let (s, c) = anchor_yaw.sin_cos();
    let (dx, dy) = (pos[0] - anchor_pos[0], pos[1] - anchor_pos[1]);
    (dx * c + dy * s, -dx * s + dy * c)
}

#[inline]
fn corridor_point(anchor_pos: [f64; 3], anchor_yaw: f64, s_along: f64, lat: f64, z: f64) -> [f64; 3] {
    let (s, c) = anchor_yaw.sin_cos();
    [anchor_pos[0] + s_along * c - lat * s, anchor_pos[1] + s_along * s + lat * c, z]
}

fn detour_is_forward_feasible(pos: [f64; 3], anchor: f64, path: &[[f64; 3]]) -> bool {
    if path.len() < 2 { return false; }
    let (s, c) = anchor.sin_cos();
    let (mut total_len, mut look, mut found_look) = (0.0, path[path.len() - 1], false);
    for w in path.windows(2) {
        total_len += (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
        if total_len <= 1.2 && c * (w[1][0] - pos[0]) + s * (w[1][1] - pos[1]) < -MAX_DETOUR_BACKTRACK_M {
            return false;
        }
        if !found_look && total_len >= PATH_LOOKAHEAD_M { (look, found_look) = (w[1], true); }
    }
    let end = path[path.len() - 1];
    let direct = (end[0] - pos[0]).hypot(end[1] - pos[1]);
    direct >= 0.25
        && total_len <= (direct * 1.9).max(direct + 1.8)
        && normalize_angle((look[1] - pos[1]).atan2(look[0] - pos[0]) - anchor).abs() <= MAX_DETOUR_HEADING_RAD
}

/// Pure-translation escape out of an inflated margin graze.
#[doc(hidden)]
pub fn select_margin_escape(
    g: &ScanGridView<'_>,
    tc: &TickCtx,
    pose_pitch: f64,
    anchor: f64,
    preferred_side: f64,
    previous: Option<u8>,
) -> Option<(u8, LtNavTwist, [f64; 3])> {
    let base_speed = tc.recovery_speed_mps.clamp(0.12, 0.30).min(tc.max_vx.max(tc.max_vy));
    if !base_speed.is_finite() || base_speed < tc.min_motion_speed_mps { return None; }
    let measured_speed = if tc.measured_valid { linear_speed(tc.measured) } else { 0.0 };
    let (anc_s, anc_c) = anchor.sin_cos();
    let has_layers = g.has_full_body();
    let pitched = pose_pitch.is_finite() && pose_pitch.abs() > 0.08;
    let start_occ = !has_layers && cyl_occ_pitched(g, tc.pos, tc.yaw, pose_pitch) != 0;

    let mut best: Option<(f64, u8, LtNavTwist, [f64; 3])> = None;
    for k in previous.into_iter().chain((0..12).filter(|&i| Some(i) != previous)) {
        let ang = (k as f64) * std::f64::consts::FRAC_PI_6;
        let (mut vx, mut vy) = ((base_speed * ang.cos()).clamp(-tc.max_vx, tc.max_vx), (base_speed * ang.sin()).clamp(-tc.max_vy, tc.max_vy));
        let mut spd = vx.hypot(vy);
        if spd < tc.min_motion_speed_mps || spd <= 1e-6 { continue; }
        if spd > tc.recovery_speed_mps && tc.recovery_speed_mps > 0.0 {
            let s = tc.recovery_speed_mps / spd;
            (vx, vy, spd) = (vx * s, vy * s, tc.recovery_speed_mps);
        }
        let Some((proj_dist, align_dot, [wvx, wvy])) = validate_margin_escape_kinematics(
            vx, vy, spd, tc.recovery_speed_mps, tc.measured, tc.measured_valid,
            tc.reaction_s, tc.linear_decel, tc.yaw,
        ) else { continue };
        let (ex, ey) = (tc.pos[0] + wvx * (proj_dist / spd), tc.pos[1] + wvy * (proj_dist / spd));
        let ez = if has_layers {
            match g.query_4wheel_support_pitched([ex, ey], tc.yaw, tc.pos[2], pose_pitch) {
                SupportQuery::Supported(sp) => sp.base_z,
                _ if pitched => tc.pos[2] + (proj_dist * (vx / spd) * pose_pitch.tan()).clamp(-0.24, 0.24),
                _ => tc.pos[2],
            }
        } else { tc.pos[2] };
        let end_pos = [ex, ey, ez];
        let path_ok = if has_layers {
            g.escape_clear_supported(tc.pos, tc.yaw, end_pos, tc.support_h)
        } else {
            let t_mid = if start_occ { 0.70 } else { 0.50 };
            let mid = [tc.pos[0] + t_mid * (ex - tc.pos[0]), tc.pos[1] + t_mid * (ey - tc.pos[1]), tc.pos[2] + t_mid * (ez - tc.pos[2])];
            cyl_occ_pitched(g, mid, tc.yaw, pose_pitch) == 0
                && cyl_occ_pitched(g, end_pos, tc.yaw, pose_pitch) == 0
                && !g.prediction_intersects(tc.pos, tc.yaw, end_pos, tc.yaw)
        };
        if !path_ok { continue; }
        let cmd = LtNavTwist { vx, vy, wz: 0.0 };
        if previous == Some(k) { return Some((k, cmd, end_pos)); }
        let (dx, dy) = (ex - tc.pos[0], ey - tc.pos[1]);
        let score = dx * anc_c + dy * anc_s
            + if preferred_side != 0.0 { 0.55 * (-dx * anc_s + dy * anc_c) * preferred_side } else { 0.0 }
            + if ray_is_clear(g, end_pos, wvy.atan2(wvx), pose_pitch, 0.50) { 0.40 } else { 0.0 }
            + if measured_speed > 0.05 { 0.25 * align_dot } else { 0.0 };
        if best.as_ref().is_none_or(|b| score > b.0) { best = Some((score, k, cmd, end_pos)); }
    }
    best.map(|(_, k, cmd, end_pos)| (k, cmd, end_pos))
}
