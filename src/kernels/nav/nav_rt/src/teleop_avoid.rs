//! Unified 3D ESDF + 3D MPPI local obstacle-avoidance assist for `teleop_avoid`.
//!
//! Keeps open-space teleop 1:1 responsive and, when a 3D obstacle, cliff, or dynamic
//! prediction blocks the operator's forward lookahead on `ScanGridView`, executes
//! continuous 3D ESDF + 3D twin-cylinder MPPI (`Mppi3dController`) guided by a
//! terrain-following corridor reference. Every output passes `evaluate_final_safety_with_grid`.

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

#[derive(Default, Clone, Copy, Debug, PartialEq, Eq)]
enum AssistMode {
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
    bp_half_extents: Option<[f64; 2]>,
    brake_blocked: bool,
    has_preds: bool,
}

#[derive(Clone, Copy)]
struct TickCtx {
    pos: [f64; 3],
    yaw: f64,
    base_pitch: f64,
    op_cmd: LtNavTwist,
    measured: LtNavTwist,
    measured_valid: bool,
    stick_angle: f64,
    move_yaw: f64,
    cmd_speed: f64,
    min_motion_speed_mps: f64,
    recovery_speed_mps: f64,
    max_vx: f64,
    max_vy: f64,
    max_wz: f64,
    linear_decel: f64,
    yaw_decel: f64,
    reaction_s: f64,
    measured_reaction_s: f64,
    step_dt: f64,
    support_h: f64,
    lookahead_m: f64,
    near_stationary: bool,
    mono_s: f64,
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
    /// Lifetime MPPI escape searches triggered while assisting teleop_avoid.
    escape_searches: u64,
    last_avoid_s: f64,
    dead_end_latched: bool,
    dead_end_since_s: Option<f64>,
    dead_end_clear_since_s: Option<f64>,
    dead_end_latch_map_gen: u64,
    dead_end_probe_s: f64,
    rejoin_clear_since_s: Option<f64>,
    last_mode: AssistMode,
    last_cmd: Option<LtNavTwist>,
    last_cmd_s: f64,
}

impl TeleopAvoidPlanner {
    fn clear_anchor_fields(&mut self) {
        self.anchor_yaw = None;
        self.anchor_cmd_angle = None;
        self.anchor_pos = None;
        self.rejoin_clear_since_s = None;
        self.dead_end_since_s = None;
        self.last_mode = AssistMode::None;
    }

    fn clear_anchor_state(&mut self, mppi: &mut Mppi3dController) {
        mppi.reset();
        self.clear_anchor_fields();
    }

    fn clear_dead_end(&mut self) {
        self.dead_end_latched = false;
        self.dead_end_since_s = None;
        self.dead_end_clear_since_s = None;
        self.dead_end_latch_map_gen = 0;
        self.dead_end_probe_s = -10.0;
    }

    /// Reset teleop-avoid state without disturbing a shared autonomy MPPI/ESDF instance.
    pub fn reset(&mut self) {
        self.preferred_side = 0.0;
        self.blocked_stick = None;
        self.escape_sector = None;
        self.clear_anchor_fields();
        self.clear_dead_end();
        self.last_avoid_s = -10.0;
        self.last_cmd = None;
        self.last_cmd_s = 0.0;
    }

    /// Reset both teleop-avoid state and the shared MPPI controller when leaving teleop assist.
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
        cfg: &NavdConfig,
        mppi: &mut Mppi3dController,
    ) {
        // A braking target inside the actuator deadband cannot make progress;
        // a small smoothed launch command, on the other hand, is transient.
        let cmd = decision.cmd;
        let limited_stop = decision.slowed != 0
            && cfg.mppi_config(cfg.goal_reached_m, None).actuator.effective_twist([cmd.vx, cmd.vy, cmd.wz])
                == [0.0; 3];
        if decision.stopped == 0 && !limited_stop {
            self.last_cmd = Some(cmd);
            // Only a safety cap on MPPI should feed back into the inner ramp.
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

    /// Lifetime counts `(external_guides, mppi_escape_searches)`.
    pub fn search_counts(&self) -> (u64, u64) {
        (0, self.escape_searches)
    }

    pub fn is_active(&self) -> bool {
        self.anchor_yaw.is_some() || self.dead_end_latched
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
            let step = if des.abs() < cur.abs() || (des * cur) < 0.0 { decel_xy } else { acc_xy } * dt;
            cur + (des - cur).clamp(-step, step)
        };
        let mut out = LtNavTwist {
            vx: step_axis(prev.vx, target.vx),
            vy: step_axis(prev.vy, target.vy),
            wz: prev.wz + (target.wz - prev.wz).clamp(-acc_wz * dt, acc_wz * dt),
        };
        let min_lin = min_motion_speed_mps.max(0.03);
        let (prev_lin, target_lin, out_lin) = (linear_speed(prev), linear_speed(target), linear_speed(out));
        if prev_lin < min_lin && target_lin >= min_lin && out_lin < min_lin + 0.015 {
            // Clear command-safety deadband on first ramp tick from rest at high tick rates.
            let scale = (min_lin + 0.015).min(target_lin) / target_lin;
            out.vx = target.vx * scale;
            out.vy = target.vy * scale;
        } else if target_lin < min_lin && out_lin < min_lin && out.wz.abs() < 1e-4 {
            out = LtNavTwist::default();
        }
        self.last_cmd = Some(out);
        self.last_cmd_s = mono_s;
        out
    }

    fn hold_dead_end_stop(&mut self, mono_s: f64, mppi: &mut Mppi3dController) -> TeleopAvoidOutcome {
        mppi.reset();
        self.last_mode = AssistMode::DeadEndStop;
        self.last_cmd = Some(LtNavTwist::default());
        self.last_cmd_s = mono_s;
        stop_outcome(LtNavTwist::default(), "dead_end_stop")
    }

    fn latch_dead_end(
        &mut self,
        mono_s: f64,
        map_gen: u64,
        mppi: &mut Mppi3dController,
    ) -> TeleopAvoidOutcome {
        self.dead_end_latched = true;
        self.dead_end_since_s = None;
        self.dead_end_clear_since_s = None;
        self.dead_end_latch_map_gen = map_gen;
        self.dead_end_probe_s = mono_s;
        self.rejoin_clear_since_s = None;
        self.hold_dead_end_stop(mono_s, mppi)
    }

    fn hold_escape_stop(&mut self, tc: &TickCtx) -> TeleopAvoidOutcome {
        self.last_mode = AssistMode::Escape;
        let cmd = self.shape_assist_cmd(
            LtNavTwist::default(), tc.mono_s, tc.linear_decel, tc.yaw_decel, tc.min_motion_speed_mps,
        );
        stop_outcome(cmd, "teleop_3d_escape")
    }

    fn confirm_dead_end_or_hold(
        &mut self,
        tc: &TickCtx,
        map_gen: u64,
        mppi: &mut Mppi3dController,
    ) -> TeleopAvoidOutcome {
        if tc.near_stationary {
            let since = *self.dead_end_since_s.get_or_insert(tc.mono_s);
            if tc.mono_s - since >= DEAD_END_CONFIRM_S {
                return self.latch_dead_end(tc.mono_s, map_gen, mppi);
            }
        } else {
            self.dead_end_since_s = None;
        }
        self.hold_escape_stop(tc)
    }

    /// Evaluate an active dead-end latch: auto-release after full-corridor clear dwell,
    /// or permit a bounded-cadence MPPI flank probe when the scene updates.
    fn check_dead_end_latch(
        &mut self,
        probe: GridProbe,
        map_gen: u64,
        mono_s: f64,
        mppi: &mut Mppi3dController,
    ) -> (Option<TeleopAvoidOutcome>, bool) {
        if !self.dead_end_latched {
            return (None, false);
        }
        if !probe.straight_blocked && probe.anchor_clear && !probe.in_margin {
            let since = *self.dead_end_clear_since_s.get_or_insert(mono_s);
            if mono_s - since >= DEAD_END_RELEASE_S {
                self.dead_end_latched = false;
                self.dead_end_since_s = None;
                self.dead_end_clear_since_s = None;
                self.last_mode = AssistMode::None;
                return (None, false);
            }
        } else {
            self.dead_end_clear_since_s = None;
        }
        let can_probe = !probe.anchor_clear
            && !probe.in_margin
            && !probe.measured_blocked
            && ((self.dead_end_latch_map_gen > 0 && map_gen != self.dead_end_latch_map_gen)
                || probe.has_preds)
            && (mono_s - self.dead_end_probe_s) >= DEAD_END_PROBE_PERIOD_S;
        if !can_probe {
            return (Some(self.hold_dead_end_stop(mono_s, mppi)), false);
        }
        self.dead_end_probe_s = mono_s;
        self.dead_end_latch_map_gen = map_gen;
        (None, true)
    }

    fn handle_no_detour(
        &mut self,
        tc: &TickCtx,
        fallback: LtNavTwist,
        probe: GridProbe,
        map_gen: u64,
        mppi: &mut Mppi3dController,
    ) -> TeleopAvoidOutcome {
        // On flat grids with remaining braking room and an unblocked stick, let final safety
        // govern the final creep toward the wall before latching a static dead-end stop.
        let can_creep = !probe.has_layers && !probe.brake_blocked && self.blocked_stick.is_none();
        if probe.anchor_clear || can_creep {
            self.dead_end_since_s = None;
            mppi.reset();
            self.last_mode = AssistMode::None;
            self.rejoin_clear_since_s = None;
            return passthrough(fallback, None);
        }
        if !tc.near_stationary {
            self.dead_end_since_s = None;
            return self.hold_escape_stop(tc);
        }
        match self.dead_end_since_s {
            None => {
                self.dead_end_since_s = Some(tc.mono_s);
                self.hold_escape_stop(tc)
            }
            Some(since) if tc.mono_s - since >= DEAD_END_CONFIRM_S => {
                self.latch_dead_end(tc.mono_s, map_gen, mppi)
            }
            Some(_) => {
                mppi.reset();
                self.rejoin_clear_since_s = None;
                let cmd = self.shape_assist_cmd(
                    LtNavTwist::default(), tc.mono_s, tc.linear_decel, tc.yaw_decel, tc.min_motion_speed_mps,
                );
                self.last_mode = AssistMode::DeadEndStop;
                stop_outcome(cmd, "dead_end_stop")
            }
        }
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
        mppi: &mut Mppi3dController,
        esdf: &mut LocalEsdf3d,
    ) -> TeleopAvoidOutcome {
        self.assist_pitched(
            op_cmd, pos, yaw, 0.0, measured, measured_valid, mono_s, cfg, scene, geofence,
            task_speed_limit, mppi, esdf,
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
        mppi: &mut Mppi3dController,
        esdf: &mut LocalEsdf3d,
    ) -> TeleopAvoidOutcome {
        let base_pitch = if pose_pitch.is_finite() { pose_pitch } else { 0.0 };
        let speed = linear_speed(op_cmd);
        if !cfg.teleop_local_planner || !cfg.check_obstacle || !speed.is_finite() || speed < MIN_ASSIST_SPEED_MPS {
            self.reset_with(mppi);
            return passthrough(op_cmd, None);
        }
        // Reverse stays brake-only so backing out never spins around unexpectedly.
        if op_cmd.vx < -MIN_ASSIST_SPEED_MPS && op_cmd.vx.abs() >= op_cmd.vy.abs() {
            self.reset_with(mppi);
            let mut out = passthrough(op_cmd, None);
            // Straight reverse may leave a buffer overlap; final safety still validates the rear sweep.
            out.margin_escaping = op_cmd.wz.abs() <= 1e-6
                && scene.with_predicted_grid_view(pos, yaw, geofence, true, mono_s, |view| {
                    view.is_some_and(|g| {
                        let sh = cfg.effective_support_height_m();
                        let eff = combine_stair_pitch(base_pitch, g.estimate_forward_pitch(pos, yaw, sh));
                        pose_occupied_3d(&g, pos, yaw, eff, has_surface_layers(&g), false, true)
                    })
                });
            return out;
        }

        let safety = cfg.base_safety_config(true, task_speed_limit);
        let sm = cfg.smoother_config();
        let tick_dt = if cfg.tick_hz.is_finite() && cfg.tick_hz > 0.0 {
            1.0 / cfg.tick_hz
        } else {
            0.05
        };
        // Decouple braking reaction time from Wi-Fi deadman timeout (`teleop_cmd_max_age_s`).
        let reaction_s = (2.0 * tick_dt).clamp(0.08, 0.14);
        let cmd_speed = speed.min(safety.max_speed_mps);
        let stick_angle = op_cmd.vy.atan2(op_cmd.vx);
        let tc = TickCtx {
            pos, yaw, base_pitch, op_cmd, measured, measured_valid, stick_angle,
            move_yaw: normalize_angle(yaw + stick_angle),
            cmd_speed,
            min_motion_speed_mps: safety.min_motion_speed_mps,
            recovery_speed_mps: cfg.recovery_translation_speed_mps.min(0.30),
            max_vx: safety.max_vx_mps.min(safety.max_speed_mps).max(0.1),
            max_vy: safety.max_vy_mps.min(safety.max_speed_mps).max(0.1),
            max_wz: safety.max_yaw_rate.max(0.2),
            linear_decel: sm.x.deceleration.min(sm.y.deceleration).max(0.5),
            yaw_decel: sm.yaw.deceleration.max(1.0),
            reaction_s,
            measured_reaction_s: (2.0 * tick_dt).clamp(0.05, 0.10).min(reaction_s),
            step_dt: tick_dt.max(0.10),
            support_h: cfg.effective_support_height_m(),
            lookahead_m: (cmd_speed * 1.65).clamp(0.58, 1.55),
            near_stationary: !measured_valid || (linear_speed(measured) <= 0.14 && measured.wz.abs() <= 0.20),
            mono_s,
        };

        let blocked_dir_changed = self
            .blocked_stick
            .is_some_and(|h| (stick_angle - h).cos() < BLOCKED_STICK_KEEP_DOT);
        let dir_changed = (self.anchor_yaw.is_some()
            && self.anchor_cmd_angle.is_some_and(|prev| {
                normalize_angle(stick_angle - prev).abs() > MANUAL_DIR_CHANGE_RAD
            }))
            || blocked_dir_changed;
        if op_cmd.wz.abs() > MANUAL_YAW_OVERRIDE_RPS || dir_changed {
            self.preferred_side = if op_cmd.wz.abs() > MANUAL_YAW_OVERRIDE_RPS { op_cmd.wz.signum() } else { 0.0 };
            self.clear_anchor_state(mppi);
            self.clear_dead_end();
            self.blocked_stick = None;
            self.escape_sector = None;
        }

        let (s_cur, lat_err) = match (self.anchor_pos, self.anchor_yaw) {
            (Some(anc_pos), Some(anc_yaw)) => corridor_frame(anc_pos, anc_yaw, pos),
            _ => (0.0, 0.0),
        };
        let probe = self.probe_grid_state(scene, &tc, s_cur, lat_err, geofence);
        let map_gen = scene.map_generation();

        let (latch_hold, dead_end_probing) = self.check_dead_end_latch(probe, map_gen, mono_s, mppi);
        if let Some(outcome) = latch_hold {
            return outcome;
        }

        // Release blocked_stick immediately when the forward arc clears or stick direction shifts,
        // while keeping it latched across single-voxel wall jitter when the arc stays blocked.
        if !probe.straight_blocked
            || op_cmd.wz.abs() > MANUAL_YAW_OVERRIDE_RPS
            || self.blocked_stick.is_some_and(|h| {
                let d = normalize_angle(stick_angle - h);
                d.cos() < BLOCKED_STICK_KEEP_DOT || d.abs() > CLEAR_ALIGN_TOL_RAD
            })
        {
            self.blocked_stick = None;
            self.escape_sector = None;
        }

        let previous_sector = self.escape_sector.take();
        if probe.in_margin && self.blocked_stick.is_some() && previous_sector.is_none() {
            return passthrough(LtNavTwist::default(), None);
        }
        if probe.in_margin {
            if let Some(outcome) = self.try_margin_escape(scene, &tc, probe, previous_sector, map_gen, geofence, mppi) {
                return outcome;
            }
        }

        let fallback = if self.blocked_stick.is_some() { LtNavTwist::default() } else { op_cmd };
        if probe.measured_blocked {
            mppi.reset_shaper();
            if probe.anchor_clear {
                self.dead_end_since_s = None;
            }
            self.last_mode = AssistMode::None;
            self.rejoin_clear_since_s = None;
            return passthrough(fallback, None);
        }

        let clear_ok = !probe.straight_blocked && probe.anchor_clear;
        if clear_ok {
            self.rejoin_clear_since_s.get_or_insert(mono_s);
        } else {
            self.rejoin_clear_since_s = None;
        }

        if !dead_end_probing {
            if let Some(outcome) = self.try_rejoin_or_realign(scene, &tc, probe, lat_err, clear_ok, geofence, mppi) {
                return outcome;
            }
        }

        self.last_avoid_s = mono_s;
        let anchor = *self.anchor_yaw.get_or_insert(tc.move_yaw);
        self.anchor_cmd_angle.get_or_insert(stick_angle);
        let anchor_pos = *self.anchor_pos.get_or_insert(pos);

        if let Some(outcome) = self.try_mppi_detour(
            scene, &tc, probe, anchor, anchor_pos, s_cur, map_gen, dead_end_probing, cfg, geofence,
            mppi, esdf,
        ) {
            return outcome;
        }
        if dead_end_probing {
            return self.hold_dead_end_stop(mono_s, mppi);
        }
        self.handle_no_detour(&tc, fallback, probe, map_gen, mppi)
    }

    fn probe_grid_state<S: NavScene>(
        &self,
        scene: &mut S,
        tc: &TickCtx,
        s_cur: f64,
        lat_err: f64,
        geofence: &GeofenceStore,
    ) -> GridProbe {
        scene.with_predicted_grid_view(tc.pos, tc.yaw, geofence, false, tc.mono_s, |view| {
            let Some(g) = view else {
                return GridProbe {
                    anchor_clear: true,
                    eff_pitch: tc.base_pitch,
                    detour_pitch: tc.base_pitch,
                    ..GridProbe::default()
                };
            };
            let eff_pitch = combine_stair_pitch(tc.base_pitch, g.estimate_forward_pitch(tc.pos, tc.yaw, tc.support_h));
            let has_layers = has_surface_layers(&g);
            let bp_half_extents = has_layers
                .then(|| g.grid.body_profile().map(|b| [b.lower_half_length_m, b.lower_half_width_m]))
                .flatten();
            let in_margin = pose_occupied_3d(&g, tc.pos, tc.yaw, eff_pitch, has_layers, false, true);
            let measured_non_finite = tc.measured_valid
                && (!tc.measured.vx.is_finite() || !tc.measured.vy.is_finite() || !tc.measured.wz.is_finite());
            let measured_blocked = measured_non_finite
                || (tc.measured_valid
                    && (linear_speed(tc.measured) > 0.06 || tc.measured.wz.abs() > 0.12)
                    && g.direct_braking_occupancy(
                        tc.pos, tc.yaw, eff_pitch, tc.support_h, tc.measured.vx, tc.measured.vy,
                        tc.measured.wz, tc.measured_reaction_s, tc.linear_decel, tc.yaw_decel,
                    ) != 0);
            let brake_blocked = g.direct_braking_occupancy(
                tc.pos, tc.yaw, eff_pitch, tc.support_h, tc.op_cmd.vx, tc.op_cmd.vy, tc.op_cmd.wz,
                tc.reaction_s, tc.linear_decel, tc.yaw_decel,
            ) != 0;
            let straight_blocked = brake_blocked
                || !trace_arc_impl(&g, tc.pos, tc.yaw, eff_pitch, tc.op_cmd, None, tc.lookahead_m, tc.support_h, false).0;
            let detour_pitch = if eff_pitch.abs() > 0.08 {
                eff_pitch
            } else if straight_blocked {
                let probe_yaw = self.anchor_yaw.unwrap_or(tc.move_yaw);
                let (sy, cy) = probe_yaw.sin_cos();
                [0.85_f64, -0.85, 1.25, -1.25].into_iter().fold(0.0_f64, |flank, lat| {
                    let p = g.estimate_forward_pitch(
                        [tc.pos[0] - lat * sy, tc.pos[1] + lat * cy, tc.pos[2]], probe_yaw, tc.support_h,
                    );
                    if p.abs() > flank.abs() { p } else { flank }
                })
            } else {
                0.0
            };
            let anchor_clear = match self.anchor_yaw {
                Some(anc) => ray_is_clear(&g, tc.pos, anc, eff_pitch, tc.lookahead_m, tc.support_h),
                None => !straight_blocked,
            };
            let rejoin_clear = match (self.anchor_pos, self.anchor_yaw) {
                (Some(anc_pos), Some(anc_yaw))
                    if lat_err.abs() > CORRIDOR_REJOIN_TOL_M && lat_err.abs() <= MAX_CORRIDOR_REJOIN_LAT_M =>
                {
                    let side_cmd = LtNavTwist { vx: 0.0, vy: -lat_err.signum(), wz: 0.0 };
                    [1.5, 2.0, 2.6, 1.0].into_iter().any(|fwd| {
                        let mut pt = corridor_point(anc_pos, anc_yaw, s_cur + fwd, 0.0, tc.pos[2]);
                        pt[2] = surface_z_along_pitched(&g, tc.pos, anc_yaw, [pt[0], pt[1]], tc.support_h, eff_pitch);
                        if pose_occupied_3d(&g, pt, anc_yaw, eff_pitch, has_layers, true, false)
                            || g.prediction_intersects(pt, anc_yaw, pt, anc_yaw)
                        {
                            return false;
                        }
                        // Verify forward lane, diagonal midpoint, and cross-lane access ahead
                        // so unpassed glass corners or walls never trigger premature inward rejoin.
                        let mut lane_pt = corridor_point(anc_pos, anc_yaw, s_cur + fwd, lat_err, tc.pos[2]);
                        lane_pt[2] = surface_z_along_pitched(&g, tc.pos, anc_yaw, [lane_pt[0], lane_pt[1]], tc.support_h, eff_pitch);
                        let mut mid_pt = corridor_point(anc_pos, anc_yaw, s_cur + 0.5 * fwd, 0.5 * lat_err, tc.pos[2]);
                        mid_pt[2] = surface_z_along_pitched(&g, tc.pos, anc_yaw, [mid_pt[0], mid_pt[1]], tc.support_h, eff_pitch);
                        if pose_occupied_3d(&g, mid_pt, anc_yaw, eff_pitch, has_layers, true, false)
                            || g.prediction_intersects(tc.pos, tc.yaw, mid_pt, anc_yaw)
                        {
                            return false;
                        }
                        let fwd_cmd = LtNavTwist { vx: 1.0, vy: 0.0, wz: 0.0 };
                        trace_arc_impl(&g, tc.pos, anc_yaw, eff_pitch, fwd_cmd, None, fwd, tc.support_h, false).0
                            && trace_arc_impl(&g, lane_pt, anc_yaw, eff_pitch, side_cmd, None, lat_err.abs(), tc.support_h, false).0
                    })
                }
                _ => false,
            };
            GridProbe {
                measured_blocked, straight_blocked, anchor_clear, rejoin_clear, in_margin,
                eff_pitch, detour_pitch, has_layers, bp_half_extents, brake_blocked,
                has_preds: !g.grid.predictions().is_empty(),
            }
        })
    }

    #[allow(clippy::too_many_arguments)]
    fn try_margin_escape<S: NavScene>(
        &mut self,
        scene: &mut S,
        tc: &TickCtx,
        probe: GridProbe,
        previous_sector: Option<u8>,
        map_gen: u64,
        geofence: &GeofenceStore,
        mppi: &mut Mppi3dController,
    ) -> Option<TeleopAvoidOutcome> {
        self.last_avoid_s = tc.mono_s;
        self.rejoin_clear_since_s = None;
        let anchor = *self.anchor_yaw.get_or_insert(tc.move_yaw);
        self.anchor_cmd_angle.get_or_insert(tc.stick_angle);
        self.anchor_pos.get_or_insert(tc.pos);
        let escape_choice = scene.with_predicted_grid_view(tc.pos, tc.yaw, geofence, true, tc.mono_s, |view| {
            select_margin_escape(&view?, tc, probe.eff_pitch, anchor, self.preferred_side, previous_sector)
        });
        if let Some((sector, cmd, end_pos)) = escape_choice {
            let (dx, dy) = (end_pos[0] - tc.pos[0], end_pos[1] - tc.pos[1]);
            let fwd = dx * anchor.cos() + dy * anchor.sin();
            let lat_mag = (-dx * anchor.sin() + dy * anchor.cos()).abs();
            // Never reverse straight back at a dead end, or reverse diagonally down stairs.
            if (probe.has_layers || probe.eff_pitch.abs() > 0.08)
                && fwd < -0.05
                && (lat_mag < 0.08 || probe.eff_pitch.abs() > 0.08)
                && !probe.anchor_clear
            {
                return Some(self.confirm_dead_end_or_hold(tc, map_gen, mppi));
            }
            mppi.reset_shaper();
            self.escape_sector = Some(sector);
            if cmd.vx * tc.op_cmd.vx + cmd.vy * tc.op_cmd.vy < -1e-6 {
                self.blocked_stick = Some(tc.stick_angle);
            }
            self.dead_end_since_s = None;
            self.last_mode = AssistMode::Escape;
            self.last_cmd = Some(cmd);
            self.last_cmd_s = tc.mono_s;
            return Some(TeleopAvoidOutcome {
                cmd, active: true, replanned: previous_sector != Some(sector),
                local_path: Some(vec![tc.pos, end_pos]), reason: "teleop_3d_escape",
                margin_escaping: true, using_spline: false,
            });
        }
        if (probe.has_layers || probe.eff_pitch.abs() > 0.08) && !probe.anchor_clear && tc.near_stationary {
            return Some(self.confirm_dead_end_or_hold(tc, map_gen, mppi));
        }
        self.dead_end_since_s = None;
        None
    }

    fn release_to_passthrough<S: NavScene>(
        &mut self,
        scene: &mut S,
        tc: &TickCtx,
        eff_pitch: f64,
        geofence: &GeofenceStore,
        mppi: &mut Mppi3dController,
    ) -> TeleopAvoidOutcome {
        self.clear_anchor_state(mppi);
        self.last_cmd = Some(tc.op_cmd);
        self.last_cmd_s = tc.mono_s;
        if tc.mono_s - self.last_avoid_s > SIDE_MEMORY_S {
            self.preferred_side = 0.0;
        }
        let preview = scene.with_predicted_grid_view(tc.pos, tc.yaw, geofence, false, tc.mono_s, |view| {
            let g = view?;
            let (_, pts) = trace_arc_impl(
                &g, tc.pos, tc.yaw, eff_pitch, tc.op_cmd, None, tc.lookahead_m.clamp(1.0, 1.8),
                tc.support_h, true,
            );
            (pts.len() >= 2).then_some(pts)
        });
        passthrough(tc.op_cmd, preview)
    }

    #[allow(clippy::too_many_arguments)]
    fn try_rejoin_or_realign<S: NavScene>(
        &mut self,
        scene: &mut S,
        tc: &TickCtx,
        probe: GridProbe,
        lat_err: f64,
        clear_ok: bool,
        geofence: &GeofenceStore,
        mppi: &mut Mppi3dController,
    ) -> Option<TeleopAvoidOutcome> {
        let Some(anc) = self.anchor_yaw else {
            return (!probe.straight_blocked)
                .then(|| self.release_to_passthrough(scene, tc, probe.eff_pitch, geofence, mppi));
        };
        let clear_settled = matches!(self.last_mode, AssistMode::Realign | AssistMode::None)
            || self.rejoin_clear_since_s.is_some_and(|t0| tc.mono_s - t0 >= REJOIN_DWELL_S);
        if !(clear_ok && clear_settled) {
            return None;
        }

        let aligned = normalize_angle(anc - tc.yaw).abs() <= CLEAR_ALIGN_TOL_RAD;
        let on_corridor = lat_err.abs() <= CORRIDOR_REJOIN_TOL_M;
        let on_stairs = probe.eff_pitch.abs() > 0.16 || probe.detour_pitch.abs() > 0.16;
        let wz_settled = self.last_cmd.is_none_or(|c| c.wz.abs() <= 0.28);
        // On stairs with clear forward path, or once aligned and yaw-settled on-corridor (or
        // centerline partitioned off), release anchor and pass operator input directly through.
        if on_stairs || (aligned && wz_settled && (on_corridor || !probe.rejoin_clear)) {
            return Some(self.release_to_passthrough(scene, tc, probe.eff_pitch, geofence, mppi));
        }

        let rejoining_center = !on_corridor && probe.rejoin_clear;
        let target_yaw = if rejoining_center {
            // Predictive lateral lead straightens heading before crossing centerline.
            let heading_off = normalize_angle(tc.yaw - anc);
            let unwind_s = 0.25 + 0.50 * heading_off.abs() / (0.65 * tc.max_wz);
            let lat_pred = lat_err + tc.cmd_speed * heading_off.sin() * unwind_s;
            let (denom, max_rad) = if probe.has_layers {
                (0.95, 0.52)
            } else {
                let wide_blend = ((lat_err.abs() - 0.45) / 0.45).clamp(0.0, 1.0);
                (1.65 - 0.55 * wide_blend, 0.38 + 0.14 * wide_blend)
            };
            normalize_angle(anc + (-lat_pred / denom).atan().clamp(-max_rad, max_rad))
        } else {
            anc
        };
        let steer_err = normalize_angle(target_yaw - tc.yaw);
        let unwinding = rejoining_center && (normalize_angle(tc.yaw - anc) * steer_err) < 0.0;
        let wz_gain = if rejoining_center {
            if unwinding { 2.5 } else { 1.85 }
        } else {
            2.4
        };
        let align_slow = if rejoining_center && (!unwinding || steer_err.abs() <= 0.25) {
            steer_err.cos().clamp(0.35, 1.0)
        } else if !rejoining_center && on_corridor && steer_err.abs() > 0.25 {
            (1.0 - 1.1 * steer_err.abs()).clamp(0.15, 1.0)
        } else {
            steer_err.cos().clamp(if rejoining_center { 0.20 } else { 0.35 }, 1.0)
        };
        let raw = LtNavTwist {
            vx: (tc.cmd_speed * align_slow).min(tc.max_vx),
            vy: 0.0,
            wz: (wz_gain * steer_err).clamp(-tc.max_wz, tc.max_wz),
        };
        let (realign_cmd, preview) =
            scene.with_predicted_grid_view(tc.pos, tc.yaw, geofence, false, tc.mono_s, |view| {
                let g = view?;
                let (cmd, _) = fit_braking_linear_speed_pitched(&g, tc, probe.eff_pitch, raw)?;
                let ok = if rejoining_center {
                    (linear_speed(cmd) >= tc.min_motion_speed_mps || cmd.wz.abs() >= 0.08)
                        && trace_arc_impl(
                            &g, tc.pos, tc.yaw, probe.eff_pitch, cmd, Some(target_yaw),
                            tc.lookahead_m.min(1.1), tc.support_h, false,
                        ).0
                } else {
                    linear_speed(cmd) >= tc.min_motion_speed_mps
                        || (probe.eff_pitch.abs() <= 0.08 && cmd.wz.abs() >= 0.08)
                };
                ok.then(|| {
                    let (_, pts) = trace_arc_impl(
                        &g, tc.pos, tc.yaw, probe.eff_pitch, cmd, Some(target_yaw),
                        tc.lookahead_m.clamp(1.0, 1.35), tc.support_h, true,
                    );
                    (cmd, (pts.len() >= 2).then_some(pts))
                })
            })?;

        mppi.reset();
        self.dead_end_since_s = None;
        let cmd = self.shape_assist_cmd(
            realign_cmd, tc.mono_s, tc.linear_decel, tc.yaw_decel.min(2.4), tc.min_motion_speed_mps,
        );
        self.last_mode = AssistMode::Realign;
        Some(TeleopAvoidOutcome {
            cmd, active: true, replanned: false, local_path: preview,
            reason: "teleop_3d_realign", margin_escaping: false, using_spline: false,
        })
    }

    #[allow(clippy::too_many_arguments)]
    fn try_mppi_detour<S: NavScene>(
        &mut self,
        scene: &mut S,
        tc: &TickCtx,
        probe: GridProbe,
        anchor: f64,
        anchor_pos: [f64; 3],
        s_cur: f64,
        map_gen: u64,
        dead_end_probing: bool,
        cfg: &NavdConfig,
        geofence: &GeofenceStore,
        mppi: &mut Mppi3dController,
        esdf: &mut LocalEsdf3d,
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
            esdf_margin_m: 0.34,
            temperature: 0.45,
            ..Mppi3dConfig::default()
        };
        if self.last_mode != AssistMode::Detour {
            if let Some(prev) = self.last_cmd.filter(|c| {
                linear_speed(*c) >= tc.min_motion_speed_mps || c.wz.abs() >= 0.08
            }) {
                mppi.sync_last_cmd(prev);
            }
        }
        let gf_rev = geofence.no_go_revision();
        let (mppi_outcome, safe_twist, added_searches) =
            scene.with_predicted_grid_view(tc.pos, tc.yaw, geofence, true, tc.mono_s, |view| {
                let Some(g) = view else {
                    return (Mppi3dStepOutcome::Blocked("grid_unavailable"), None, 0);
                };
                let fb = build_corridor_reference(&g, tc.pos, anchor_pos, anchor, s_cur, probe.detour_pitch, tc.support_h);
                let (z_lo, z_hi) = Mppi3dController::local_z_bounds(tc.pos, &fb, g.grid.cylinder_offset());
                esdf.update_if_needed_for_z_range(&g, tc.pos, z_lo, z_hi, map_gen, gf_rev);
                let before = mppi.escape_searches();
                let out = mppi.step(
                    tc.pos, tc.yaw, tc.measured, &fb, fb[fb.len() - 1], None, false, tc.mono_s,
                    &mppi_cfg, &g, esdf,
                );
                let added = mppi.escape_searches().saturating_sub(before);
                let safe = match &out {
                    Mppi3dStepOutcome::Command { twist, margin_escaping, local_path, .. } => {
                        validate_mppi_twist(&g, tc, probe, anchor, *twist, *margin_escaping, local_path)
                    }
                    _ => None,
                };
                (out, safe, added)
            });
        self.escape_searches += added_searches;

        let (Mppi3dStepOutcome::Command { local_path, margin_escaping, .. }, Some(raw_cmd)) =
            (mppi_outcome, safe_twist)
        else {
            return None;
        };

        let lp_end = local_path.last().copied().unwrap_or(tc.pos);
        let (dx, dy) = (lp_end[0] - tc.pos[0], lp_end[1] - tc.pos[1]);
        let lp_disp = dx.hypot(dy);
        let lp_fwd = dx * anchor.cos() + dy * anchor.sin();
        let lp_lat = -dx * anchor.sin() + dy * anchor.cos();
        let continuing = self.last_mode == AssistMode::Detour
            && !dead_end_probing
            && (linear_speed(raw_cmd) >= tc.min_motion_speed_mps || raw_cmd.wz.abs() >= 0.15);
        let on_stair_detour = !dead_end_probing
            && (probe.eff_pitch.abs() > 0.08 || probe.detour_pitch.abs() > 0.08);
        // Close-range turn-first detours spend the opening ~0.6 s of the 1.8 s horizon rotating
        // clear of the obstacle before stepping laterally, shortening total horizon displacement
        // below cruise `min_disp` while remaining distinct from straight dead-end pocket creeps.
        let turn_first_detour = !dead_end_probing
            && raw_cmd.wz.abs() >= 0.20
            && lp_lat.abs() >= 0.18;
        let min_disp = if dead_end_probing {
            0.58
        } else if on_stair_detour {
            0.20
        } else if turn_first_detour {
            0.28
        } else if continuing {
            0.38
        } else {
            (tc.cmd_speed * 0.95).clamp(0.40, 0.50)
        };
        let probe_ok = !dead_end_probing
            || ((lp_fwd >= 0.54 || lp_lat.abs() >= 0.35 || (lp_fwd >= 0.35 && lp_disp >= 0.58))
                && (linear_speed(raw_cmd) >= tc.min_motion_speed_mps || raw_cmd.wz.abs() >= 0.15));
        if !(probe_ok && lp_disp >= min_disp) {
            return None;
        }
        if dead_end_probing {
            self.dead_end_latched = false;
            self.dead_end_clear_since_s = None;
        }
        if self.preferred_side == 0.0 && mppi.detour_side() != 0 {
            self.preferred_side = mppi.detour_side() as f64;
        }
        let replanned = self.last_mode != AssistMode::Detour;
        let cmd = if margin_escaping {
            self.last_cmd = Some(raw_cmd);
            self.last_cmd_s = tc.mono_s;
            raw_cmd
        } else {
            let shaped = self.shape_assist_cmd(
                raw_cmd, tc.mono_s, tc.linear_decel, tc.yaw_decel, tc.min_motion_speed_mps,
            );
            mppi.record_applied(shaped);
            shaped
        };
        self.blocked_stick = None;
        self.dead_end_since_s = None;
        self.last_mode = AssistMode::Detour;
        Some(TeleopAvoidOutcome {
            cmd, active: true, replanned, local_path: Some(local_path),
            reason: "teleop_3d_detour", margin_escaping, using_spline: true,
        })
    }
}

// ============================================================================
// 3D Terrain-Following, Braking-Safe Kinematics, and Margin Escape Helpers
// ============================================================================

#[inline]
fn has_surface_layers(g: &ScanGridView<'_>) -> bool {
    g.has_surface_layers() && g.grid.body_profile().is_some()
}

fn passthrough(cmd: LtNavTwist, local_path: Option<Vec<[f64; 3]>>) -> TeleopAvoidOutcome {
    TeleopAvoidOutcome {
        cmd, active: false, replanned: false, local_path, reason: "",
        margin_escaping: false, using_spline: false,
    }
}

fn stop_outcome(cmd: LtNavTwist, reason: &'static str) -> TeleopAvoidOutcome {
    TeleopAvoidOutcome {
        cmd, active: true, replanned: false, local_path: None, reason,
        margin_escaping: false, using_spline: false,
    }
}

fn validate_mppi_twist(
    g: &ScanGridView<'_>,
    tc: &TickCtx,
    probe: GridProbe,
    anchor: f64,
    twist: LtNavTwist,
    margin_escaping: bool,
    local_path: &[[f64; 3]],
) -> Option<LtNavTwist> {
    let yielding = !g.grid.predictions().is_empty()
        && g.prediction_intersects(
            tc.pos, tc.yaw, corridor_point(tc.pos, tc.move_yaw, tc.lookahead_m, 0.0, tc.pos[2]), tc.yaw,
        );
    let opposing = linear_speed(twist) > 1e-6
        && normalize_angle(tc.yaw + twist.vy.atan2(twist.vx) - anchor).abs() > MAX_DETOUR_HEADING_RAD;
    let fwd_detour = detour_is_forward_feasible(tc.pos, anchor, local_path);
    let minor_noise_rev = twist.vx >= -0.08
        && (twist.vy.abs() >= 0.10 || twist.wz.abs() >= 0.15)
        && fwd_detour;
    if !yielding && tc.op_cmd.vx > MIN_ASSIST_SPEED_MPS && twist.vx < -0.02 && !minor_noise_rev {
        return None;
    }
    if !margin_escaping
        && !yielding
        && probe.eff_pitch.abs() <= 0.08
        && ((opposing && !minor_noise_rev) || !fwd_detour)
    {
        return None;
    }
    let mut fwd = twist;
    if !yielding && tc.op_cmd.vx > MIN_ASSIST_SPEED_MPS && fwd.vx < 0.0 {
        fwd.vx = 0.0;
    }
    if margin_escaping {
        return Some(fwd);
    }
    let (fitted, scaled) = fit_braking_linear_speed_pitched(g, tc, probe.eff_pitch, fwd)?;
    if !scaled {
        return Some(fitted);
    }
    if linear_speed(fitted) >= tc.min_motion_speed_mps {
        let look = (linear_speed(fitted) * 0.45).clamp(0.16, 0.35);
        trace_arc_impl(g, tc.pos, tc.yaw, probe.eff_pitch, fitted, None, look, tc.support_h, false)
            .0
            .then_some(fitted)
    } else {
        let stair_blocked = probe.eff_pitch.abs() > 0.08
            || (probe.has_layers && g.rising_tread_ahead(tc.pos, anchor, probe.eff_pitch, 0.80).is_some());
        (!stair_blocked && fitted.wz.abs() >= 0.20).then_some(fitted)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TerrainStepStatus {
    Supported,
    Unobserved,
    Blocked,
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
        let mut pitch = if pose_pitch.is_finite() { pose_pitch } else { 0.0 };
        let mut roll = 0.0;
        if has_surface_layers(g) {
            if let SupportQuery::Supported(sp) = g.query_4wheel_support_pitched([pos[0], pos[1]], yaw, pos[2], pitch) {
                pitch = combine_stair_pitch(sp.pitch, pitch);
                roll = sp.roll;
            }
        }
        Self { z: pos[2], pitch, roll, unobs_dist: 0.0, unobs_dz: 0.0 }
    }
}

#[allow(clippy::too_many_arguments)]
fn step_terrain_follow(
    g: &ScanGridView<'_>,
    state: &mut TerrainFollowState,
    x: f64,
    y: f64,
    yaw: f64,
    step_xy: f64,
    step_fwd: f64,
    support_height_m: f64,
    max_dz: f64,
) -> TerrainStepStatus {
    let apply_unobs = |st: &mut TerrainFollowState| {
        let bridge_m = g.grid.body_profile().map_or(MAX_UNOBS_BRIDGE_M, |bp| bp.wheelbase_half_m.clamp(0.25, MAX_UNOBS_BRIDGE_M));
        let step_abs = step_xy.max(0.0);
        let rem = (bridge_m - st.unobs_dist).max(0.0);
        if rem > 0.0 {
            let d_eff = if step_abs > 1e-6 { step_fwd * (rem.min(step_abs) / step_abs) } else { step_fwd };
            let raw_dz = (d_eff * st.pitch.tan().clamp(-0.85, 0.85)).clamp(-max_dz, max_dz);
            let next_udz = (st.unobs_dz + raw_dz).clamp(-MAX_UNOBS_DZ_M, MAX_UNOBS_DZ_M);
            st.z += next_udz - st.unobs_dz;
            st.unobs_dz = next_udz;
        }
        st.unobs_dist += step_abs;
        if st.unobs_dist >= bridge_m {
            st.pitch = 0.0;
            st.roll = 0.0;
        }
    };

    if has_surface_layers(g) {
        match g.query_4wheel_support_pitched([x, y], yaw, state.z, state.pitch) {
            SupportQuery::Supported(sp) => {
                state.z = sp.base_z;
                state.pitch = sp.pitch;
                state.roll = sp.roll;
                state.unobs_dist = 0.0;
                state.unobs_dz = 0.0;
                TerrainStepStatus::Supported
            }
            SupportQuery::Unobserved => {
                apply_unobs(state);
                TerrainStepStatus::Unobserved
            }
            SupportQuery::Blocked => TerrainStepStatus::Blocked,
        }
    } else {
        let (nz, probe) = g.follow_surface_z_probed(x, y, yaw, state.z, support_height_m, max_dz, step_fwd, state.pitch);
        if probe > 0 {
            state.z = nz;
            state.unobs_dist = 0.0;
            state.unobs_dz = 0.0;
            TerrainStepStatus::Supported
        } else {
            if probe == 0 {
                apply_unobs(state);
            }
            TerrainStepStatus::Unobserved
        }
    }
}

/// Build the 5-point terrain-following corridor reference passed to `Mppi3dController`.
/// Preserves flanking stair slope when stepping through a centered obstacle on stairs,
/// and blends lateral offset back from wide detours (`|lat| > 1.2 m`) so every reference
/// sample stays within 1.8 m laterally of `pos` (inside the 5 m escape grid).
fn build_corridor_reference(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    anchor_pos: [f64; 3],
    anchor: f64,
    s_cur: f64,
    detour_pitch: f64,
    support_h: f64,
) -> [[f64; 3]; 5] {
    let (_, lat_cur) = corridor_frame(anchor_pos, anchor, pos);
    let (start_lat, end_lat) = if lat_cur.abs() > 1.2 {
        let excess_w = ((lat_cur.abs() - 1.2) / 0.6).clamp(0.0, 1.0);
        let floor_mag = (lat_cur.abs() - 1.8).max(0.0);
        (lat_cur * excess_w, lat_cur.signum() * floor_mag)
    } else {
        (0.0, 0.0)
    };
    let mut fb = [pos; 5];
    let mut prev_pt = pos;
    let mut fb_state = TerrainFollowState::init(g, pos, anchor, detour_pitch);
    for (slot, &ds) in fb.iter_mut().zip([0.0_f64, 0.8, 1.6, 2.4, 3.2].iter()) {
        let lat = start_lat + (end_lat - start_lat) * (ds / 3.2);
        let mut pt = corridor_point(anchor_pos, anchor, s_cur + ds, lat, fb_state.z);
        if ds > 0.0 {
            let d = (pt[0] - prev_pt[0]).hypot(pt[1] - prev_pt[1]);
            let n = (d / 0.25).ceil().max(1.0) as usize;
            let step_d = d / n as f64;
            for i in 1..=n {
                let t = i as f64 / n as f64;
                let sx = prev_pt[0] + t * (pt[0] - prev_pt[0]);
                let sy = prev_pt[1] + t * (pt[1] - prev_pt[1]);
                if step_terrain_follow(g, &mut fb_state, sx, sy, anchor, step_d, step_d, support_h, 0.28)
                    == TerrainStepStatus::Blocked
                {
                    let slope_p = if fb_state.pitch.abs() > 0.08 {
                        combine_stair_pitch(fb_state.pitch, detour_pitch)
                    } else if ds <= 1.8 {
                        detour_pitch
                    } else {
                        0.0
                    };
                    if slope_p.abs() > 0.08 {
                        fb_state.z += (step_d * slope_p.tan().clamp(-0.85, 0.85)).clamp(-0.28, 0.28);
                        fb_state.pitch = slope_p;
                    }
                }
            }
            pt[2] = fb_state.z;
        }
        *slot = pt;
        prev_pt = pt;
    }
    fb
}

fn surface_z_along_pitched(
    g: &ScanGridView<'_>,
    start: [f64; 3],
    heading: f64,
    target_xy: [f64; 2],
    support_height_m: f64,
    pose_pitch: f64,
) -> f64 {
    let (dx, dy) = (target_xy[0] - start[0], target_xy[1] - start[1]);
    let dist = dx.hypot(dy);
    if !dist.is_finite() || dist <= 1e-4 || support_height_m <= 0.05 {
        return start[2];
    }
    let steps = ((dist / 0.35).ceil() as usize).clamp(1, 12);
    let step_xy = dist / (steps as f64);
    let step_fwd = (dx * heading.cos() + dy * heading.sin()) / (steps as f64);
    let max_dz = if has_surface_layers(g) { 0.28 } else { 0.24 };
    let mut state = TerrainFollowState::init(g, start, heading, pose_pitch);
    for i in 1..=steps {
        let t = (i as f64) / (steps as f64);
        let _ = step_terrain_follow(
            g, &mut state, start[0] + t * dx, start[1] + t * dy, heading, step_xy, step_fwd,
            support_height_m, max_dz,
        );
    }
    state.z
}

fn pose_occ_pitched(g: &ScanGridView<'_>, pos: [f64; 3], yaw: f64, pitch: f64) -> i32 {
    if has_surface_layers(g) {
        return match g.query_4wheel_support_pitched([pos[0], pos[1]], yaw, pos[2], pitch) {
            SupportQuery::Supported(sp) => g.full_body_occupancy_3d([pos[0], pos[1], sp.base_z], yaw, sp.pitch, sp.roll),
            SupportQuery::Unobserved if pitch.abs() > 0.08 => g.full_body_occupancy_3d(pos, yaw, pitch, 0.0),
            _ => 1,
        };
    }
    if pitch.is_finite() && pitch.abs() > 0.08 {
        let (sy, cy) = yaw.sin_cos();
        g.cylinder_occupancy_pitched(pos, yaw, cy, sy, g.cylinder_offset() * pitch.sin())
    } else {
        g.cylinder_occupancy(pos, yaw)
    }
}

fn pose_occupied_3d(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    eff_pitch: f64,
    has_layers: bool,
    snap_z: bool,
    fallback_turn_clear: bool,
) -> bool {
    if has_layers {
        match g.query_4wheel_support_pitched([pos[0], pos[1]], yaw, pos[2], eff_pitch) {
            SupportQuery::Supported(sp) => {
                let p = if snap_z { [pos[0], pos[1], sp.base_z] } else { pos };
                g.full_body_occupancy_3d(p, yaw, sp.pitch, sp.roll) != 0
            }
            SupportQuery::Unobserved => g.full_body_occupancy_3d(pos, yaw, eff_pitch, 0.0) != 0,
            SupportQuery::Blocked => true,
        }
    } else if !fallback_turn_clear {
        if eff_pitch.is_finite() && eff_pitch.abs() > 0.08 {
            !(g.grid.valid() && pos.iter().all(|v| v.is_finite()) && yaw.is_finite() && pose_occ_pitched(g, pos, yaw, eff_pitch) == 0)
        } else {
            !g.pose_clear(pos, yaw)
        }
    } else if eff_pitch.abs() > 0.08 {
        pose_occ_pitched(g, pos, yaw, eff_pitch) != 0
    } else {
        !g.turn_clear(pos, yaw, yaw)
    }
}

#[inline]
fn step_dz_limit(step_m: f64) -> f64 {
    0.22_f64.max((step_m * 0.78 + 0.08).min(0.25))
}

fn step_local_pitch(anchor: [f64; 3], next: [f64; 3], base_pitch: f64) -> f64 {
    let span_xy = (next[0] - anchor[0]).hypot(next[1] - anchor[1]);
    let dz = next[2] - anchor[2];
    let step_pitch = if span_xy >= 0.12 && dz.abs() >= 0.08 { dz.atan2(span_xy).clamp(-0.80, 0.80) } else { 0.0 };
    combine_stair_pitch(base_pitch, step_pitch)
}

fn ray_is_clear(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    heading: f64,
    pose_pitch: f64,
    dist_m: f64,
    support_height_m: f64,
) -> bool {
    trace_arc_impl(
        g, pos, heading, pose_pitch, LtNavTwist { vx: 1.0, vy: 0.0, wz: 0.0 }, None, dist_m,
        support_height_m, false,
    ).0
}

#[allow(clippy::too_many_arguments)]
fn trace_arc_impl(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    pose_pitch: f64,
    cmd: LtNavTwist,
    target_yaw: Option<f64>,
    dist_m: f64,
    support_height_m: f64,
    collect_pts: bool,
) -> (bool, Vec<[f64; 3]>) {
    let speed = linear_speed(cmd);
    if speed <= 1e-4 || dist_m <= 1e-4 {
        return (true, Vec::new());
    }
    let dt_base = (LOOKAHEAD_STEP_M / speed).clamp(0.04, 0.25);
    let total_t = (dist_m / speed).min(4.5);
    let steps = ((total_t / dt_base).ceil() as usize).clamp(1, 32);
    let dt = (total_t / steps as f64).min(dt_base);
    let step_xy = speed * dt;
    let max_dz = step_dz_limit(step_xy);
    let has_layers = has_surface_layers(g);
    let (mut x, mut y, mut psi) = (pos[0], pos[1], yaw);
    let mut state = TerrainFollowState::init(g, pos, yaw, pose_pitch);
    let mut prev2 = pos;
    let mut pts = if collect_pts {
        let mut v = Vec::with_capacity(steps + 1);
        v.push(pos);
        v
    } else {
        Vec::new()
    };
    for _ in 0..steps {
        let (prev, prev_psi) = ([x, y, state.z], psi);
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
        if step_terrain_follow(g, &mut state, x, y, psi, step_xy, cmd.vx * dt, support_height_m, max_dz)
            == TerrainStepStatus::Blocked
        {
            return (false, pts);
        }
        let next = [x, y, state.z];
        let occ = if has_layers {
            g.full_body_occupancy_3d(next, psi, state.pitch, state.roll)
        } else {
            pose_occ_pitched(g, next, psi, step_local_pitch(prev2, next, state.pitch))
        };
        if occ != 0 || g.prediction_intersects(prev, prev_psi, next, psi) {
            return (false, pts);
        }
        prev2 = prev;
        if collect_pts {
            pts.push(next);
        }
    }
    (true, pts)
}

/// Verify braking clearance both now and one control step ahead so selected
/// commands do not graze an obstacle corner and trip `measured_blocked` next tick.
fn cmd_braking_safe_pitched(g: &ScanGridView<'_>, tc: &TickCtx, pose_pitch: f64, cmd: LtNavTwist) -> bool {
    let eff_pitch = if pose_pitch.is_finite() { pose_pitch } else { 0.0 };
    if g.direct_braking_occupancy(
        tc.pos, tc.yaw, eff_pitch, tc.support_h, cmd.vx, cmd.vy, cmd.wz, tc.reaction_s,
        tc.linear_decel, tc.yaw_decel,
    ) != 0
    {
        return false;
    }
    if linear_speed(cmd) <= 0.08 {
        return true;
    }
    let (s, c) = (tc.yaw + 0.5 * cmd.wz * tc.step_dt).sin_cos();
    let nx = tc.pos[0] + (c * cmd.vx - s * cmd.vy) * tc.step_dt;
    let ny = tc.pos[1] + (s * cmd.vx + c * cmd.vy) * tc.step_dt;
    let next_yaw = normalize_angle(tc.yaw + cmd.wz * tc.step_dt);
    let nz = if eff_pitch.abs() > 0.08 {
        let max_dz = step_dz_limit((nx - tc.pos[0]).hypot(ny - tc.pos[1]));
        g.follow_surface_z_pitched(nx, ny, next_yaw, tc.pos[2], tc.support_h, max_dz, cmd.vx * tc.step_dt, eff_pitch)
    } else {
        tc.pos[2]
    };
    g.direct_braking_occupancy(
        [nx, ny, nz], next_yaw, eff_pitch, tc.support_h, cmd.vx, cmd.vy, cmd.wz, tc.reaction_s,
        tc.linear_decel, tc.yaw_decel,
    ) == 0
}

/// Keep full steering `cmd.wz` while binary-searching the largest safe linear speed scale.
fn fit_braking_linear_speed_pitched(
    g: &ScanGridView<'_>,
    tc: &TickCtx,
    pose_pitch: f64,
    cmd: LtNavTwist,
) -> Option<(LtNavTwist, bool)> {
    if cmd_braking_safe_pitched(g, tc, pose_pitch, cmd) {
        return Some((cmd, false));
    }
    if !cmd_braking_safe_pitched(g, tc, pose_pitch, LtNavTwist { vx: 0.0, vy: 0.0, wz: cmd.wz }) {
        return None;
    }
    let (mut safe, mut blocked) = (0.0_f64, 1.0_f64);
    for _ in 0..6 {
        let mid = 0.5 * (safe + blocked);
        let scaled = LtNavTwist { vx: cmd.vx * mid, vy: cmd.vy * mid, wz: cmd.wz };
        if cmd_braking_safe_pitched(g, tc, pose_pitch, scaled) { safe = mid; } else { blocked = mid; }
    }
    Some((LtNavTwist { vx: cmd.vx * safe, vy: cmd.vy * safe, wz: cmd.wz }, true))
}

fn corridor_frame(anchor_pos: [f64; 3], anchor_yaw: f64, pos: [f64; 3]) -> (f64, f64) {
    let (s, c) = anchor_yaw.sin_cos();
    let (dx, dy) = (pos[0] - anchor_pos[0], pos[1] - anchor_pos[1]);
    (dx * c + dy * s, -dx * s + dy * c)
}

fn corridor_point(anchor_pos: [f64; 3], anchor_yaw: f64, s_along: f64, lat: f64, z: f64) -> [f64; 3] {
    let (s, c) = anchor_yaw.sin_cos();
    [anchor_pos[0] + s_along * c - lat * s, anchor_pos[1] + s_along * s + lat * c, z]
}

fn detour_is_forward_feasible(pos: [f64; 3], anchor: f64, path: &[[f64; 3]]) -> bool {
    if path.len() < 2 {
        return false;
    }
    let (s, c) = anchor.sin_cos();
    let (mut total_len, mut look, mut found_look) = (0.0, path[path.len() - 1], false);
    for w in path.windows(2) {
        total_len += (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
        if total_len <= 1.2 && c * (w[1][0] - pos[0]) + s * (w[1][1] - pos[1]) < -MAX_DETOUR_BACKTRACK_M {
            return false;
        }
        if !found_look && total_len >= PATH_LOOKAHEAD_M {
            look = w[1];
            found_look = true;
        }
    }
    let end = path[path.len() - 1];
    let direct = (end[0] - pos[0]).hypot(end[1] - pos[1]);
    direct >= 0.25
        && total_len <= (direct * 1.9).max(direct + 1.8)
        && normalize_angle((look[1] - pos[1]).atan2(look[0] - pos[0]) - anchor).abs() <= MAX_DETOUR_HEADING_RAD
}

/// Pure-translation escape out of an inflated margin graze (required by `evaluate_final_safety`
/// boundary-departure rules, which forbid yaw rotation while overlapping the inflated halo).
fn select_margin_escape(
    g: &ScanGridView<'_>,
    tc: &TickCtx,
    pose_pitch: f64,
    anchor: f64,
    preferred_side: f64,
    previous: Option<u8>,
) -> Option<(u8, LtNavTwist, [f64; 3])> {
    let base_speed = tc.recovery_speed_mps.clamp(0.12, 0.30).min(tc.max_vx.max(tc.max_vy));
    if !base_speed.is_finite() || base_speed < tc.min_motion_speed_mps {
        return None;
    }
    let measured_speed = if tc.measured_valid { linear_speed(tc.measured) } else { 0.0 };
    let near_stationary = !tc.measured_valid || (measured_speed <= 0.10 && tc.measured.wz.abs() <= 0.15);
    let ((s, c), (anc_s, anc_c)) = (tc.yaw.sin_cos(), anchor.sin_cos());
    let has_layers = has_surface_layers(g);
    let pitched = pose_pitch.is_finite() && pose_pitch.abs() > 0.08;

    let mut best: Option<(f64, u8, LtNavTwist, [f64; 3])> = None;
    for k in previous.into_iter().chain((0..12).filter(|&i| Some(i) != previous)) {
        let ang = (k as f64) * std::f64::consts::FRAC_PI_6;
        let mut vx = (base_speed * ang.cos()).clamp(-tc.max_vx, tc.max_vx);
        let mut vy = (base_speed * ang.sin()).clamp(-tc.max_vy, tc.max_vy);
        let mut spd = vx.hypot(vy);
        if spd < tc.min_motion_speed_mps || spd <= 1e-6 {
            continue;
        }
        if spd > tc.recovery_speed_mps && tc.recovery_speed_mps > 0.0 {
            let scale = tc.recovery_speed_mps / spd;
            vx *= scale;
            vy *= scale;
            spd = tc.recovery_speed_mps;
        }
        let align_dot = if measured_speed > 1e-6 {
            (tc.measured.vx * vx + tc.measured.vy * vy) / (measured_speed * spd)
        } else {
            0.0
        };
        let aligned_escape = tc.measured_valid
            && measured_speed <= tc.recovery_speed_mps + 0.10
            && tc.measured.wz.abs() <= 0.15
            && align_dot >= 0.85;
        if !near_stationary && !aligned_escape {
            continue;
        }
        let check_speed = spd.max(measured_speed);
        let stop_time = if tc.linear_decel.is_finite() && tc.linear_decel > 0.0 { check_speed / tc.linear_decel } else { 0.0 };
        if check_speed * (tc.reaction_s + 0.5 * stop_time) > 0.48 {
            continue;
        }
        let proj_dist = (check_speed * (tc.reaction_s + stop_time)).clamp(0.20, 0.48);
        let (wvx, wvy) = (c * vx - s * vy, s * vx + c * vy);
        let (ex, ey) = (tc.pos[0] + wvx * (proj_dist / spd), tc.pos[1] + wvy * (proj_dist / spd));
        let follow_z = || g.follow_surface_z_pitched(ex, ey, tc.yaw, tc.pos[2], tc.support_h, 0.24, proj_dist * (vx / spd), pose_pitch);
        let ez = if has_layers {
            match g.query_4wheel_support_pitched([ex, ey], tc.yaw, tc.pos[2], pose_pitch) {
                SupportQuery::Supported(sp) => sp.base_z,
                _ if pitched => follow_z(),
                _ => tc.pos[2],
            }
        } else if pitched {
            follow_z()
        } else {
            surface_z_along_pitched(g, tc.pos, tc.yaw, [ex, ey], tc.support_h, 0.0)
        };
        let end_pos = [ex, ey, ez];
        let path_ok = if has_layers || pitched {
            let t_mid = if pose_occ_pitched(g, tc.pos, tc.yaw, pose_pitch) != 0 { 0.70 } else { 0.50 };
            let mid = [tc.pos[0] + t_mid * (ex - tc.pos[0]), tc.pos[1] + t_mid * (ey - tc.pos[1]), tc.pos[2] + t_mid * (ez - tc.pos[2])];
            pose_occ_pitched(g, mid, tc.yaw, pose_pitch) == 0 && pose_occ_pitched(g, end_pos, tc.yaw, pose_pitch) == 0
        } else if g.has_turn_box() || (ez - tc.pos[2]).abs() <= 0.04 {
            g.supported_departure(tc.pos, tc.yaw, 0.0, end_pos, tc.support_h)
        } else {
            g.escape_ground_supported(tc.pos, end_pos, tc.support_h)
                && g.boundary_departure_free_surface(tc.pos, tc.yaw, 0.0, tc.support_h, end_pos)
                && g.surface_cylinder_occupancy_pitched(end_pos, tc.yaw, 0.0, tc.support_h) == 0
        };
        if !path_ok || g.prediction_intersects_surface(tc.pos, tc.yaw, end_pos, tc.yaw, pose_pitch, tc.support_h) {
            continue;
        }
        let cmd = LtNavTwist { vx, vy, wz: 0.0 };
        if previous == Some(k) {
            return Some((k, cmd, end_pos));
        }
        let (dx, dy) = (ex - tc.pos[0], ey - tc.pos[1]);
        let fwd_prog = dx * anc_c + dy * anc_s;
        let lat_prog = if preferred_side != 0.0 { (-dx * anc_s + dy * anc_c) * preferred_side } else { 0.0 };
        let open_bonus = if ray_is_clear(g, end_pos, wvy.atan2(wvx), pose_pitch, 0.50, tc.support_h) { 0.40 } else { 0.0 };
        let align_bonus = if measured_speed > 0.05 { 0.25 * align_dot } else { 0.0 };
        let score = fwd_prog + 0.55 * lat_prog + open_bonus + align_bonus;
        if best.as_ref().is_none_or(|b| score > b.0) {
            best = Some((score, k, cmd, end_pos));
        }
    }
    best.map(|(_, k, cmd, end_pos)| (k, cmd, end_pos))
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod wide_detour_tests {
    use super::*;

    // Wide outdoor detours (> 2.2 m laterally) blend back toward centerline while staying
    // within 1.8 m laterally of the robot so escape_grid keeps a valid local goal.
    #[test]
    fn wide_detour_stays_in_escape_grid() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let fence = GeofenceStore::new(None);
        let anchor_pos = [0.0, 0.0, 0.0];
        let anchor = 0.0;
        let check = |scene: &mut ObstacleScene3D, pos: [f64; 3], s_cur: f64| -> [[f64; 3]; 5] {
            scene
                .with_predicted_grid_view(pos, anchor, &fence, false, 1.0, |v| {
                    let g = v?;
                    Some(build_corridor_reference(&g, pos, anchor_pos, anchor, s_cur, 0.0, 0.35))
                })
                .unwrap()
        };
        // Seed an open scene so ScanGridView is valid.
        let pts = [10.0_f32, 10.0, 0.5];
        let mut data = Vec::with_capacity(12);
        for v in pts {
            data.extend_from_slice(&v.to_le_bytes());
        }
        let cloud = lingtu_zenoh_bus::generated::messages::PointCloud2 {
            header: lingtu_zenoh_bus::generated::messages::Header {
                stamp: lingtu_zenoh_bus::generated::messages::Time { sec: 1, nanosec: 0 },
                frame_id: "map".into(),
            },
            height: 1,
            width: 1,
            fields: vec![
                lingtu_zenoh_bus::generated::messages::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
                lingtu_zenoh_bus::generated::messages::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
                lingtu_zenoh_bus::generated::messages::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
            ],
            is_bigendian: false,
            point_step: 12,
            row_step: 12,
            data,
            is_dense: true,
        };
        scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

        // Normal <= 1.2 m detour stays anchored on centerline y = 0.0.
        let near = check(&mut scene, [1.0, 0.9, 0.0], 1.0);
        assert!(near.iter().all(|p| p[1].abs() < 1e-6));

        // Wide +2.6 m detour (e.g. parked car) blends smoothly toward 0.0 within 1.8 m of pos.
        let wide = check(&mut scene, [2.0, 2.6, 0.0], 2.0);
        assert!((wide[0][1] - 2.6).abs() < 1e-6);
        assert!((wide[4][1] - 0.8).abs() < 1e-6);
        for p in &wide {
            assert!((p[1] - 2.6).abs() <= 1.8 + 1e-6, "ref drifted outside 1.8 m band: {p:?}");
        }

        // Negative side -3.0 m is symmetric.
        let neg = check(&mut scene, [2.0, -3.0, 0.0], 2.0);
        assert!((neg[0][1] + 3.0).abs() < 1e-6);
        assert!((neg[4][1] + 1.2).abs() < 1e-6);
        for p in &neg {
            assert!((p[1] + 3.0).abs() <= 1.8 + 1e-6, "neg ref drifted outside 1.8 m band: {p:?}");
        }
    }

    // TeleopAvoidPlanner borrows navd's shared Mppi3dController + LocalEsdf3d without owning
    // a duplicate copy, and `reset()` leaves the shared autonomy controller untouched.
    #[test]
    fn shared_mppi_esdf_roundtrip() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let fence = GeofenceStore::new(None);
        let mut mppi = Mppi3dController::new();
        let mut esdf = LocalEsdf3d::default();
        let mut teleop = TeleopAvoidPlanner::default();
        assert!(std::mem::size_of::<TeleopAvoidPlanner>() < 512);

        let mut data = Vec::new();
        for ix in 0..=4 {
            for iy in -2..=2 {
                for iz in 2..=7 {
                    data.extend_from_slice(&(1.2 + ix as f32 * 0.08).to_le_bytes());
                    data.extend_from_slice(&(iy as f32 * 0.08).to_le_bytes());
                    data.extend_from_slice(&(iz as f32 * 0.10).to_le_bytes());
                }
            }
        }
        let n = (data.len() / 12) as u32;
        let cloud = lingtu_zenoh_bus::generated::messages::PointCloud2 {
            header: lingtu_zenoh_bus::generated::messages::Header {
                stamp: lingtu_zenoh_bus::generated::messages::Time { sec: 1, nanosec: 0 },
                frame_id: "map".into(),
            },
            height: 1,
            width: n,
            fields: vec![
                lingtu_zenoh_bus::generated::messages::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
                lingtu_zenoh_bus::generated::messages::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
                lingtu_zenoh_bus::generated::messages::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
            ],
            is_bigendian: false,
            point_step: 12,
            row_step: n * 12,
            data,
            is_dense: true,
        };
        scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

        let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };
        let out = teleop.assist(
            op, [0.0, 0.0, 0.0], 0.0, LtNavTwist::default(), true, 1.0,
            &cfg, &mut scene, &fence, None, &mut mppi, &mut esdf,
        );
        assert!(out.active && esdf.valid());
        let esdf_rev = esdf.revision();

        // Autonomy ticks call `teleop.reset()`, which must not wipe the shared ESDF cache.
        teleop.reset();
        assert!(!teleop.is_active());
        assert!(esdf.valid() && esdf.revision() == esdf_rev);
    }
}
