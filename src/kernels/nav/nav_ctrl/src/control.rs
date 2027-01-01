//! Deterministic navigation control-stack kernels:
//! - `VelocitySmoother` (open-loop axis validation, zero-crossing deceleration guarantee, timeouts)
//! - `CommandSafety` & `FinalSafety` decision math (limits, 3D full-body braking scale)

use lingtu_nav_geom::scan_grid::{ScanGridView, SupportQueryFast};

const SMOOTHER_EPSILON: f64 = 1e-9;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtNavTwist {
    pub vx: f64,
    pub vy: f64,
    pub wz: f64,
}

#[inline(always)]
pub(crate) fn finite3(p: [f64; 3]) -> bool {
    p[0].is_finite() && p[1].is_finite() && p[2].is_finite()
}
#[inline(always)]
pub(crate) fn finite_or(v: f64, fb: f64) -> f64 {
    if v.is_finite() { v } else { fb }
}
#[inline(always)]
pub(crate) fn finite_clamp(v: f64, lo: f64, hi: f64, fallback: f64) -> f64 {
    if v.is_finite() { v.clamp(lo, hi) } else { fallback.clamp(lo, hi) }
}
#[inline(always)]
pub(crate) fn positive_or(v: f64, fb: f64) -> f64 {
    if v.is_finite() && v > 0.0 { v } else { fb }
}
#[inline(always)]
pub(crate) fn nonneg_or(v: f64, fb: f64) -> f64 {
    if v.is_finite() && v >= 0.0 { v } else { fb }
}

#[inline(always)]
pub(crate) fn finite_twist(t: LtNavTwist) -> bool {
    finite3([t.vx, t.vy, t.wz])
}

#[inline(always)]
pub fn linear_speed(cmd: LtNavTwist) -> f64 {
    cmd.vx.hypot(cmd.vy)
}

#[inline(always)]
pub(crate) fn slew_asym(prev: f64, target: f64, accel_step: f64, brake_step: f64) -> f64 {
    let braking = target.abs() < prev.abs() || (prev.abs() > 1e-6 && target * prev < 0.0);
    let max_step = if braking { brake_step } else { accel_step };
    prev + (target - prev).clamp(-max_step, max_step)
}

/// Asymmetric per-axis twist slew with launch-deadband boost and sub-threshold zero snap.
#[inline]
#[allow(clippy::too_many_arguments)]
pub(crate) fn slew_twist_with_launch(
    prev: LtNavTwist,
    target: LtNavTwist,
    acc_xy: f64,
    brake_xy: f64,
    acc_wz: f64,
    brake_wz: f64,
    min_lin: f64,
    launch_lin: f64,
    allow_launch: bool,
    ref_lin: f64,
    launch_bounds: Option<((f64, f64), f64)>,
) -> LtNavTwist {
    let mut out = LtNavTwist {
        vx: slew_asym(prev.vx, target.vx, acc_xy, brake_xy),
        vy: slew_asym(prev.vy, target.vy, acc_xy, brake_xy),
        wz: slew_asym(prev.wz, target.wz, acc_wz, brake_wz),
    };
    let out_lin = linear_speed(out);
    if allow_launch && ref_lin >= min_lin && out_lin < launch_lin {
        if let Some(((v_lo, v_max), vy_max)) = launch_bounds {
            if out_lin > 1e-6 {
                let s = launch_lin / out_lin;
                out.vx = (out.vx * s).clamp(v_lo, v_max);
                out.vy = (out.vy * s).clamp(-vy_max, vy_max);
            }
        } else if ref_lin > 1e-6 {
            let s = launch_lin / ref_lin;
            (out.vx, out.vy) = (target.vx * s, target.vy * s);
        }
    } else if out_lin > 1e-6 && ref_lin < min_lin && out_lin < min_lin {
        if launch_bounds.is_none() {
            if out.wz.abs() < 1e-4 { out = LtNavTwist::default(); }
        } else {
            (out.vx, out.vy) = (0.0, 0.0);
        }
    }
    out
}

/// True when pitched terrain or an upcoming rising stair tread vetoes in-place pure-yaw fallback.
#[inline]
pub(crate) fn is_stair_yaw_blocked(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    heading: f64,
    eff_pitch: f64,
    support_pitch: f64,
    check_tread: bool,
    lookahead_m: f64,
) -> bool {
    eff_pitch.abs() > 0.08
        || support_pitch.abs() > 0.08
        || (check_tread
            && g.has_full_body()
            && g.rising_tread_ahead(pos, heading, eff_pitch, lookahead_m).is_some())
}

// ============================================================================
// Velocity Smoother
// ============================================================================

pub const LT_SMOOTHER_ERR_OK: i32 = 0;
const LT_SMOOTHER_ERR_INVALID: i32 = 1;

#[derive(Clone, Copy, Debug)]
pub struct LtNavAxisLimits {
    pub minimum: f64,
    pub maximum: f64,
    pub acceleration: f64,
    pub deceleration: f64,
}

impl Default for LtNavAxisLimits {
    fn default() -> Self {
        Self { minimum: -1.0, maximum: 1.0, acceleration: 2.0, deceleration: 2.0 }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LtNavSmootherConfig {
    pub x: LtNavAxisLimits,
    pub y: LtNavAxisLimits,
    pub yaw: LtNavAxisLimits,
    pub target_timeout_s: f64,
    pub max_step_s: f64,
    pub future_tolerance_s: f64,
}

impl Default for LtNavSmootherConfig {
    fn default() -> Self {
        Self {
            x: LtNavAxisLimits::default(),
            y: LtNavAxisLimits::default(),
            yaw: LtNavAxisLimits::default(),
            target_timeout_s: 0.5,
            max_step_s: 0.2,
            future_tolerance_s: 0.05,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct LtNavSmootherState {
    pub config: LtNavSmootherConfig,
    pub target: LtNavTwist,
    pub target_stamp_s: f64,
    pub last_output: LtNavTwist,
    pub last_step_s: f64,
    pub configured: u8,
    pub has_target: u8,
    pub has_last_step: u8,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct LtNavSmootherOutput {
    pub command: LtNavTwist,
    pub valid: u8,
}

#[inline]
fn valid_axis(l: &LtNavAxisLimits) -> bool {
    l.minimum.is_finite() && l.maximum.is_finite()
        && l.acceleration.is_finite() && l.deceleration.is_finite()
        && l.minimum <= 0.0 && l.maximum >= 0.0 && l.minimum <= l.maximum
        && l.acceleration > 0.0 && l.deceleration > 0.0
}

#[inline]
fn limit_axis(current: f64, target: f64, l: &LtNavAxisLimits, dt: f64) -> f64 {
    let same_dir = current.abs() <= SMOOTHER_EPSILON
        || target.abs() <= SMOOTHER_EPSILON
        || current.is_sign_negative() == target.is_sign_negative();
    let rate = if same_dir && target.abs() > current.abs() { l.acceleration } else { l.deceleration };
    let mut next = current + (target - current).clamp(-rate * dt, rate * dt);
    // A reversal first decelerates to zero; never cross zero in a single control step.
    if !same_dir && current.abs() > SMOOTHER_EPSILON && next.is_sign_negative() != current.is_sign_negative() {
        next = 0.0;
    }
    next.clamp(l.minimum, l.maximum)
}

impl LtNavSmootherState {
    pub fn reset(&mut self) {
        self.target = LtNavTwist::default();
        self.target_stamp_s = 0.0;
        self.has_target = 0;
        self.last_output = LtNavTwist::default();
        self.last_step_s = 0.0;
        self.has_last_step = 0;
    }

    fn clamp_twist(&self, t: LtNavTwist) -> LtNavTwist {
        LtNavTwist {
            vx: t.vx.clamp(self.config.x.minimum, self.config.x.maximum),
            vy: t.vy.clamp(self.config.y.minimum, self.config.y.maximum),
            wz: t.wz.clamp(self.config.yaw.minimum, self.config.yaw.maximum),
        }
    }

    pub fn configure(&mut self, c: &LtNavSmootherConfig) -> i32 {
        if !valid_axis(&c.x) || !valid_axis(&c.y) || !valid_axis(&c.yaw)
            || !(c.target_timeout_s.is_finite() && c.target_timeout_s > 0.0)
            || !(c.max_step_s.is_finite() && c.max_step_s > 0.0)
            || !(c.future_tolerance_s.is_finite() && c.future_tolerance_s >= 0.0)
        {
            return LT_SMOOTHER_ERR_INVALID;
        }
        self.config = *c;
        self.configured = 1;
        self.reset();
        LT_SMOOTHER_ERR_OK
    }

    pub fn set_target(&mut self, target: LtNavTwist, timestamp_s: f64) -> i32 {
        if self.configured == 0 || !finite_twist(target) || !(timestamp_s.is_finite() && timestamp_s >= 0.0)
            || (self.has_target != 0 && timestamp_s < self.target_stamp_s)
        {
            return LT_SMOOTHER_ERR_INVALID;
        }
        self.target = target;
        self.target_stamp_s = timestamp_s;
        self.has_target = 1;
        LT_SMOOTHER_ERR_OK
    }

    pub fn commit_applied(&mut self, applied: LtNavTwist, timestamp_s: f64) -> i32 {
        if self.configured == 0 || !finite_twist(applied) || !(timestamp_s.is_finite() && timestamp_s >= 0.0)
            || (self.has_last_step != 0 && timestamp_s < self.last_step_s)
            || applied != self.clamp_twist(applied)
        {
            return LT_SMOOTHER_ERR_INVALID;
        }
        self.last_output = applied;
        self.last_step_s = timestamp_s;
        self.has_last_step = 1;
        LT_SMOOTHER_ERR_OK
    }

    fn emit(&mut self, cmd: LtNavTwist, now_s: f64) -> LtNavSmootherOutput {
        self.last_output = cmd;
        self.last_step_s = now_s;
        self.has_last_step = 1;
        LtNavSmootherOutput { command: cmd, valid: 1 }
    }

    pub fn step(&mut self, now_s: f64) -> LtNavSmootherOutput {
        if self.configured == 0 {
            return LtNavSmootherOutput::default();
        }
        if !now_s.is_finite() || now_s < 0.0 {
            self.reset();
            return LtNavSmootherOutput::default();
        }
        if self.has_target == 0 {
            return self.emit(LtNavTwist::default(), now_s);
        }
        let age_s = now_s - self.target_stamp_s;
        if age_s < -self.config.future_tolerance_s {
            self.reset();
            return LtNavSmootherOutput::default();
        }
        if age_s >= self.config.target_timeout_s {
            return self.emit(LtNavTwist::default(), now_s);
        }
        let base = self.clamp_twist(self.last_output);
        if self.has_last_step == 0 {
            return self.emit(base, now_s);
        }
        if now_s < self.last_step_s {
            self.reset();
            return LtNavSmootherOutput::default();
        }
        if now_s == self.last_step_s {
            return LtNavSmootherOutput { command: self.last_output, valid: 1 };
        }
        let dt = (now_s - self.last_step_s).min(self.config.max_step_s);
        let target = self.clamp_twist(self.target);
        self.emit(
            LtNavTwist {
                vx: limit_axis(base.vx, target.vx, &self.config.x, dt),
                vy: limit_axis(base.vy, target.vy, &self.config.y, dt),
                wz: limit_axis(base.wz, target.wz, &self.config.yaw, dt),
            },
            now_s,
        )
    }
}

// ============================================================================
// Command Safety & Final Braking-Scale Decision Math
// ============================================================================

pub const LT_SAFETY_REASON_IDLE: i32 = 0;
pub const LT_SAFETY_REASON_ACCEPTED: i32 = 1;
pub const LT_SAFETY_REASON_LIMITED: i32 = 2;
pub const LT_SAFETY_REASON_BELOW_MIN_MOTION: i32 = 3;
pub const LT_SAFETY_REASON_BRAKE_BLOCKED: i32 = 4;
pub const LT_SAFETY_REASON_CMD_BLOCKED: i32 = 5;
pub const LT_SAFETY_REASON_CMD_LIMITED: i32 = 6;
pub const LT_SAFETY_REASON_RECOVERY_MARGIN_ESCAPE: i32 = 8;

pub fn cmd_safety_reason_cstr(code: i32) -> &'static [u8] {
    match code {
        LT_SAFETY_REASON_IDLE => b"idle\0",
        LT_SAFETY_REASON_ACCEPTED => b"accepted\0",
        LT_SAFETY_REASON_LIMITED => b"limited\0",
        LT_SAFETY_REASON_BELOW_MIN_MOTION => b"below_min_motion\0",
        LT_SAFETY_REASON_BRAKE_BLOCKED => b"brake_blocked\0",
        LT_SAFETY_REASON_CMD_BLOCKED => b"cmd_blocked\0",
        LT_SAFETY_REASON_CMD_LIMITED => b"cmd_limited\0",
        LT_SAFETY_REASON_RECOVERY_MARGIN_ESCAPE => b"recovery_margin_escape\0",
        _ => b"unknown\0",
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LtNavCmdSafetyConfig {
    pub max_speed_mps: f64,
    pub max_yaw_rate: f64,
    pub min_motion_speed_mps: f64,
    pub max_vx_mps: f64,
    pub max_vy_mps: f64,
}

impl Default for LtNavCmdSafetyConfig {
    fn default() -> Self {
        Self {
            max_speed_mps: 1.0,
            max_yaw_rate: 1.0,
            min_motion_speed_mps: 0.03,
            max_vx_mps: f64::INFINITY,
            max_vy_mps: f64::INFINITY,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LtNavCmdSafetyDecision {
    pub cmd: LtNavTwist,
    pub reason_code: i32,
    pub stopped: u8,
    pub slowed: u8,
    pub limited: u8,
}

impl Default for LtNavCmdSafetyDecision {
    fn default() -> Self {
        Self {
            cmd: LtNavTwist::default(),
            reason_code: LT_SAFETY_REASON_IDLE,
            stopped: 0,
            slowed: 0,
            limited: 0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct LtNavFinalSafetyParams {
    pub active_max_speed_mps: f64,
    pub teleop_cmd_max_age_s: f64,
    pub tick_hz: f64,
    pub smoother_x_decel: f64,
    pub smoother_y_decel: f64,
    pub is_autonomy: u8,
    pub has_route: u8,
    pub operator_takeover: u8,
    pub is_scan_backend: u8,
    pub check_obstacle: u8,
    pub has_no_go_regions: u8,
    pub manual_mode: u8,
    pub teleop_local_planner: u8,
    pub enforce_autonomy_braking: u8,
}

#[inline(always)]
fn clamp_symmetric(val: f64, limit: f64) -> f64 {
    if limit.is_finite() {
        if limit >= 0.0 { val.clamp(-limit, limit) } else { 0.0 }
    } else if limit.is_sign_positive() {
        val
    } else {
        0.0
    }
}

pub fn evaluate_command_safety(
    cfg: &LtNavCmdSafetyConfig,
    raw: LtNavTwist,
) -> LtNavCmdSafetyDecision {
    if !finite_twist(raw) {
        return LtNavCmdSafetyDecision {
            limited: 1, stopped: 1, reason_code: LT_SAFETY_REASON_CMD_BLOCKED,
            ..LtNavCmdSafetyDecision::default()
        };
    }
    let mut cmd = LtNavTwist {
        vx: clamp_symmetric(raw.vx, cfg.max_vx_mps),
        vy: clamp_symmetric(raw.vy, cfg.max_vy_mps),
        wz: clamp_symmetric(raw.wz, cfg.max_yaw_rate),
    };
    let mut limited = cmd != raw;
    let speed = linear_speed(cmd);
    if speed > cfg.max_speed_mps && speed > 1e-6 {
        let s = cfg.max_speed_mps / speed;
        cmd.vx *= s;
        cmd.vy *= s;
        limited = true;
    }
    let limited_speed = linear_speed(cmd);
    let single_axis_budget = cfg.max_speed_mps.min(cfg.max_vx_mps).min(cfg.max_vy_mps);
    if cfg.min_motion_speed_mps <= single_axis_budget
        && limited_speed > 1e-9
        && limited_speed < cfg.min_motion_speed_mps
    {
        cmd.vx = 0.0;
        cmd.vy = 0.0;
        let stopped = cmd.wz.abs() < 1e-4;
        return LtNavCmdSafetyDecision {
            cmd,
            stopped: u8::from(stopped),
            slowed: 0,
            limited: 1,
            reason_code: if stopped { LT_SAFETY_REASON_BELOW_MIN_MOTION } else { LT_SAFETY_REASON_LIMITED },
        };
    }
    LtNavCmdSafetyDecision {
        cmd,
        stopped: 0,
        slowed: 0,
        limited: u8::from(limited),
        reason_code: if limited { LT_SAFETY_REASON_LIMITED } else { LT_SAFETY_REASON_ACCEPTED },
    }
}

fn apply_braking_scale(
    decision: &mut LtNavCmdSafetyDecision,
    measured_blocked: bool,
    braking_scale: f64,
) {
    let scale = if measured_blocked { 0.0 } else { braking_scale };
    if scale <= 0.0 {
        decision.cmd = LtNavTwist::default();
        decision.stopped = 1;
        decision.limited = 1;
        decision.reason_code = if measured_blocked {
            LT_SAFETY_REASON_BRAKE_BLOCKED
        } else {
            LT_SAFETY_REASON_CMD_BLOCKED
        };
    } else if scale < 1.0 {
        decision.cmd.vx *= scale;
        decision.cmd.vy *= scale;
        decision.cmd.wz *= scale;
        decision.slowed = 1;
        decision.limited = 1;
        decision.reason_code = LT_SAFETY_REASON_CMD_LIMITED;
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct LtNavFinalEvalInput {
    pub params: LtNavFinalSafetyParams,
    pub base_safety: LtNavCmdSafetyConfig,
    pub command: LtNavTwist,
    pub measured: LtNavTwist,
    pub pose_pos: [f64; 3],
    pub pose_yaw: f64,
    pub yaw_decel: f64,
    pub recovery_translation_speed_mps: f64,
    pub has_pose: u8,
    pub measured_velocity_valid: u8,
    pub recovery_escaping: u8,
    pub _pad: [u8; 5],
}

/// Shared 3D margin-escape kinematic gating (stationary/aligned momentum + 0.48 m stopping budget)
/// returning `(proj_dist, align_dot, [world_vx, world_vy])` for both `control` and `teleop_avoid`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn validate_margin_escape_kinematics(
    escape_vx: f64,
    escape_vy: f64,
    escape_speed: f64,
    max_escape_speed: f64,
    measured: LtNavTwist,
    measured_valid: bool,
    reaction_s: f64,
    deceleration: f64,
    yaw: f64,
) -> Option<(f64, f64, [f64; 2])> {
    let measured_speed = if measured_valid { linear_speed(measured) } else { 0.0 };
    let near_stationary = !measured_valid || (measured_speed <= 0.10 && measured.wz.abs() <= 0.15);
    let align_dot = if measured_speed > 1e-6 && escape_speed > 1e-6 {
        (measured.vx * escape_vx + measured.vy * escape_vy) / (measured_speed * escape_speed)
    } else {
        0.0
    };
    let aligned_escape = measured_valid
        && measured_speed <= max_escape_speed + 0.10
        && measured.wz.abs() <= 0.15
        && align_dot >= 0.85;
    if !near_stationary && !aligned_escape {
        return None;
    }
    let check_speed = escape_speed.max(measured_speed);
    let stop_time = if deceleration.is_finite() && deceleration > 0.0 {
        check_speed / deceleration
    } else {
        0.0
    };
    if check_speed * (reaction_s + 0.5 * stop_time) > 0.48 {
        return None;
    }
    let proj_dist = (check_speed * (reaction_s + stop_time)).clamp(0.20, 0.48);
    let (s, c) = yaw.sin_cos();
    Some((proj_dist, align_dot, [c * escape_vx - s * escape_vy, s * escape_vx + c * escape_vy]))
}

#[allow(clippy::too_many_arguments)]
fn try_recovery_margin_escape(
    input: &LtNavFinalEvalInput,
    grid: &ScanGridView<'_>,
    raw_decision: &LtNavCmdSafetyDecision,
    reaction: f64,
    deceleration: f64,
    support_height_m: f64,
) -> Option<LtNavCmdSafetyDecision> {
    if input.has_pose == 0 || !grid.grid.valid() {
        return None;
    }
    let mut escape_cmd = raw_decision.cmd;
    let raw_speed = linear_speed(escape_cmd);
    let max_spd = input.recovery_translation_speed_mps;
    if raw_speed <= 1e-6 || escape_cmd.wz.abs() > 1e-6 || !max_spd.is_finite() || max_spd <= 0.0 {
        return None;
    }
    let escape_slowed = raw_speed > max_spd;
    let escape_speed = if escape_slowed {
        let s = max_spd / raw_speed;
        escape_cmd.vx *= s;
        escape_cmd.vy *= s;
        max_spd
    } else {
        raw_speed
    };
    let (proj_dist, _, [wvx, wvy]) = validate_margin_escape_kinematics(
        escape_cmd.vx, escape_cmd.vy, escape_speed, max_spd,
        input.measured, input.measured_velocity_valid != 0, reaction, deceleration, input.pose_yaw,
    )?;
    let check_exit = |dist_m: f64| -> bool {
        let s = dist_m / escape_speed;
        let end = [input.pose_pos[0] + wvx * s, input.pose_pos[1] + wvy * s, input.pose_pos[2]];
        grid.escape_clear_supported(input.pose_pos, input.pose_yaw, end, support_height_m)
    };
    if !(check_exit(proj_dist) || (proj_dist < 0.47 && check_exit(0.48))) {
        return None;
    }
    Some(LtNavCmdSafetyDecision {
        cmd: escape_cmd,
        stopped: 0,
        slowed: u8::from(raw_decision.slowed != 0 || escape_slowed),
        limited: u8::from(raw_decision.limited != 0 || escape_slowed),
        reason_code: LT_SAFETY_REASON_RECOVERY_MARGIN_ESCAPE,
    })
}

/// Complete final-control safety evaluation including recovery translation
/// 3D braking and strict margin-departure escape validation.
pub fn evaluate_final_safety_with_grid(
    input: &LtNavFinalEvalInput,
    grid: Option<&ScanGridView<'_>>,
) -> LtNavCmdSafetyDecision {
    evaluate_final_safety_with_grid_pitched(input, grid, 0.0, 0.0)
}

/// Pitch- and terrain-aware final-control safety evaluation; stays strictly flat when
/// `support_height_m <= 0.05 && |pose_pitch| <= 0.08` and fast-paths flat open ground otherwise.
pub fn evaluate_final_safety_with_grid_pitched(
    input: &LtNavFinalEvalInput,
    grid: Option<&ScanGridView<'_>>,
    pose_pitch: f64,
    support_height_m: f64,
) -> LtNavCmdSafetyDecision {
    let p = &input.params;
    let mut safety = input.base_safety;
    if p.is_autonomy != 0 && p.has_route != 0 && p.operator_takeover == 0 {
        safety.max_speed_mps = safety.max_speed_mps.min(p.active_max_speed_mps);
    }
    let mut decision = evaluate_command_safety(&safety, input.command);
    let check_world = p.manual_mode == 0 && (p.check_obstacle != 0 || p.has_no_go_regions != 0);
    let mut needs_braking = decision.stopped == 0
        && check_world
        && !(p.is_autonomy != 0 && p.operator_takeover == 0 && p.enforce_autonomy_braking == 0)
        && !(p.is_autonomy == 0 && p.teleop_local_planner == 0);
    if input.recovery_escaping != 0
        && decision.stopped == 0
        && check_world
        && (linear_speed(decision.cmd) > 1e-6 || decision.cmd.wz.abs() > 1e-6)
    {
        needs_braking = true;
    }
    if !needs_braking {
        return decision;
    }
    let Some(g) = grid else {
        apply_braking_scale(&mut decision, true, 0.0);
        return decision;
    };
    let deceleration = p.smoother_x_decel.min(p.smoother_y_decel);
    let raw_tick_dt = if p.tick_hz > 0.0 { 1.0 / p.tick_hz } else { 0.0 };
    let tick_dt = 1.0 / positive_or(p.tick_hz, 20.0);
    let base_reaction = p.teleop_cmd_max_age_s.max(raw_tick_dt);
    // Static autonomy braking uses 0.15 s reaction (decoupled from RC deadman timeout);
    // keep full lookahead for teleop or when dynamic predictions are active.
    let reaction = if p.is_autonomy != 0
        && p.operator_takeover == 0
        && p.enforce_autonomy_braking != 0
        && g.grid.predictions().is_empty()
    {
        (2.0 * tick_dt).max(0.15)
    } else {
        base_reaction
    };
    let measured_reaction = if p.enforce_autonomy_braking != 0 {
        reaction
    } else {
        tick_dt.clamp(0.02, 0.08).min(reaction)
    };
    let eff_pitch = finite_or(pose_pitch, 0.0);
    let measured_non_finite = input.measured_velocity_valid != 0 && !finite_twist(input.measured);
    let measured_moving = linear_speed(input.measured) > 0.06 || input.measured.wz.abs() > 0.12;
    let mut init_support_pitch = 0.0_f64;
    let pose_occ = if input.has_pose == 0 {
        1
    } else if g.has_full_body() {
        if !input.pose_yaw.is_finite() {
            1
        } else {
            let (sy, cy) = input.pose_yaw.sin_cos();
            let (occ, sq) = g.grounded_pose_occupancy_sc(
                input.pose_pos, cy, sy, eff_pitch.sin(), true, false,
            );
            if let SupportQueryFast::Supported(sf) = sq {
                init_support_pitch = sf.pose.pitch;
            }
            occ
        }
    } else {
        g.cylinder_occupancy(input.pose_pos, input.pose_yaw)
    };
    let cmd_scale_eval = |cmd: LtNavTwist| -> f64 {
        g.braking_scale(
            input.pose_pos, input.pose_yaw, eff_pitch,
            cmd.vx, cmd.vy, cmd.wz, reaction, deceleration, input.yaw_decel,
        )
    };
    let mut cached_cmd_scale: Option<f64> = None;
    let measured_braking_blocked = if input.measured_velocity_valid != 0 && measured_moving {
        let (static_occ, dyn_occ) = g.braking_occupancy_split(
            input.pose_pos, input.pose_yaw, eff_pitch,
            input.measured.vx, input.measured.vy, input.measured.wz,
            measured_reaction, deceleration, input.yaw_decel,
        );
        if static_occ != 0 {
            true
        } else if dyn_occ == 0 {
            false
        } else {
            // Allow a verified collision-free evasive dodge instead of freezing on stale momentum.
            let cs = cmd_scale_eval(decision.cmd);
            cached_cmd_scale = Some(cs);
            let same_dir_yaw = linear_speed(decision.cmd) <= 0.05
                && linear_speed(input.measured) <= 0.05
                && decision.cmd.wz * input.measured.wz > 0.0;
            !(!same_dir_yaw && (linear_speed(decision.cmd) > 0.05 || decision.cmd.wz.abs() > 0.10) && cs >= 0.999)
        }
    } else {
        false
    };
    let measured_blocked =
        input.has_pose == 0 || pose_occ != 0 || measured_non_finite || measured_braking_blocked;
    let braking_scale = if measured_blocked {
        0.0
    } else {
        cached_cmd_scale.unwrap_or_else(|| cmd_scale_eval(decision.cmd))
    };
    if input.recovery_escaping != 0 && (measured_blocked || braking_scale <= 0.0) {
        if let Some(escaped) = try_recovery_margin_escape(
            input, g, &decision, reaction, deceleration, support_height_m,
        ) {
            return escaped;
        }
    }
    let cmd_linear = linear_speed(decision.cmd);
    let min_lin = input.base_safety.min_motion_speed_mps.max(0.03);
    if !measured_blocked
        && cmd_linear > 1e-6
        && braking_scale < 1.0
        && (braking_scale <= 0.0 || cmd_linear * braking_scale < min_lin)
    {
        let move_heading = input.pose_yaw + decision.cmd.vy.atan2(decision.cmd.vx);
        let stair_blocked = is_stair_yaw_blocked(
            g, input.pose_pos, move_heading, eff_pitch, init_support_pitch, input.has_pose != 0, 0.85,
        );
        if !stair_blocked && decision.cmd.wz.abs() > 0.05 {
            let turn_scale = cmd_scale_eval(LtNavTwist { wz: decision.cmd.wz, ..Default::default() });
            if turn_scale > 0.0 {
                decision.cmd = LtNavTwist { vx: 0.0, vy: 0.0, wz: decision.cmd.wz * turn_scale };
                decision.stopped = 0;
                decision.slowed = 1;
                decision.limited = 1;
                decision.reason_code = LT_SAFETY_REASON_CMD_LIMITED;
                return decision;
            }
        }
        apply_braking_scale(&mut decision, false, 0.0);
        return decision;
    }
    apply_braking_scale(&mut decision, measured_blocked, braking_scale);
    decision
}

#[cfg(test)]
mod tests {
    use super::*;

    fn smoother_cfg() -> LtNavSmootherConfig {
        LtNavSmootherConfig {
            x: LtNavAxisLimits {
                minimum: -1.0,
                maximum: 1.0,
                acceleration: 1.0,
                deceleration: 2.0,
            },
            y: LtNavAxisLimits {
                minimum: -0.5,
                maximum: 0.5,
                acceleration: 2.0,
                deceleration: 2.0,
            },
            yaw: LtNavAxisLimits {
                minimum: -1.5,
                maximum: 1.5,
                acceleration: 2.0,
                deceleration: 3.0,
            },
            target_timeout_s: 0.5,
            max_step_s: 0.2,
            future_tolerance_s: 0.05,
        }
    }

    // Decelerates to zero before reversing direction.
    #[test]
    fn smoother_zero_cross() {
        let mut s = LtNavSmootherState::default();
        assert_eq!(s.configure(&smoother_cfg()), LT_SMOOTHER_ERR_OK);
        assert_eq!(
            s.set_target(
                LtNavTwist {
                    vx: 1.0,
                    vy: 0.0,
                    wz: 0.0
                },
                0.0
            ),
            LT_SMOOTHER_ERR_OK
        );
        assert!((s.step(0.0).command.vx - 0.0).abs() < 1e-12);
        assert!((s.step(0.1).command.vx - 0.1).abs() < 1e-12);
        assert!((s.step(0.2).command.vx - 0.2).abs() < 1e-12);

        // Reverse with high decel: must clamp at 0.0 first, never cross in one step.
        assert_eq!(
            s.set_target(
                LtNavTwist {
                    vx: -1.0,
                    vy: 0.0,
                    wz: 0.0
                },
                0.2
            ),
            LT_SMOOTHER_ERR_OK
        );
        assert!((s.step(0.3).command.vx - 0.0).abs() < 1e-12);
        assert!((s.step(0.4).command.vx + 0.1).abs() < 1e-12);
    }

    // Stop, slow, and braking-scale decisions of the command safety gate.
    #[test]
    fn command_safety() {
        let cfg = LtNavCmdSafetyConfig {
            max_speed_mps: 0.6,
            max_yaw_rate: 1.0,
            min_motion_speed_mps: 0.03,
            max_vx_mps: 1.0,
            max_vy_mps: 1.0,
        };
        let d = evaluate_command_safety(
            &cfg,
            LtNavTwist {
                vx: 1.0,
                vy: 1.0,
                wz: 1.5,
            },
        );
        assert_eq!(d.limited, 1);
        assert_eq!(d.stopped, 0);
        assert!((linear_speed(d.cmd) - 0.6).abs() < 1e-12);
        assert!((d.cmd.wz - 1.0).abs() < 1e-12);

        let mut d2 = d;
        apply_braking_scale(&mut d2, false, 0.5);
        assert_eq!(d2.slowed, 1);
        assert_eq!(d2.reason_code, LT_SAFETY_REASON_CMD_LIMITED);
        assert!((linear_speed(d2.cmd) - 0.3).abs() < 1e-12);

        let mut d3 = d;
        apply_braking_scale(&mut d3, true, 0.8);
        assert_eq!(d3.stopped, 1);
        assert_eq!(d3.reason_code, LT_SAFETY_REASON_BRAKE_BLOCKED);
        assert_eq!(d3.cmd.vx, 0.0);

        // Non-finite velocity inputs must fail closed to a full zero stop.
        let d_nan = evaluate_command_safety(
            &cfg,
            LtNavTwist {
                vx: f64::NAN,
                vy: 0.2,
                wz: 0.0,
            },
        );
        assert_eq!(d_nan.stopped, 1);
        assert_eq!(d_nan.limited, 1);
        assert_eq!(d_nan.reason_code, LT_SAFETY_REASON_CMD_BLOCKED);
        assert_eq!(d_nan.cmd.vx, 0.0);
        assert_eq!(d_nan.cmd.vy, 0.0);
        assert_eq!(d_nan.cmd.wz, 0.0);
    }

    use lingtu_nav_geom::scan_grid::{
        BodyProfile3d, LtScanGridConfig, LtScanPrediction, ScanBitmaps, ScanGrid,
    };

    struct TestGrid {
        sx: usize,
        sy: usize,
        sz: usize,
        res: f64,
        origin: [f64; 3],
        inf: Vec<u8>,
        meas: Vec<u8>,
    }

    impl TestGrid {
        fn new(sx: usize, sy: usize, sz: usize, res: f64, origin: [f64; 3]) -> Self {
            let bytes = (sx * sy * sz).div_ceil(8);
            Self {
                sx,
                sy,
                sz,
                res,
                origin,
                inf: vec![0u8; bytes],
                meas: vec![0u8; bytes],
            }
        }

        fn set_buf(&self, buf: &mut [u8], ix: usize, iy: usize, iz: usize) {
            let lin = (iz * self.sy + iy) * self.sx + ix;
            buf[lin >> 3] |= 1u8 << (lin & 7);
        }

        fn set_inf(&mut self, ix: usize, iy: usize, iz: usize) {
            let lin = (iz * self.sy + iy) * self.sx + ix;
            self.inf[lin >> 3] |= 1u8 << (lin & 7);
        }

        fn set_meas(&mut self, ix: usize, iy: usize, iz: usize) {
            let lin = (iz * self.sy + iy) * self.sx + ix;
            self.meas[lin >> 3] |= 1u8 << (lin & 7);
        }

        fn bits(&self) -> ScanBitmaps<'_> {
            ScanBitmaps {
                inflated: &self.inf,
                measured: &self.meas,
            }
        }

        fn cfg(&self, _pos: [f64; 3]) -> LtScanGridConfig {
            LtScanGridConfig {
                valid: 1,
                check_obstacle: 1,
                collision_valid: 1,
                allow_boundary_departure: 0,
                cylinder_offset: 0.17,
                cylinder_radius: 0.31,
                clearance_below: 0.25,
                clearance_above: 0.35,
                prediction_age_s: 0.0,
                prediction_horizon_s: 0.0,
                size_x: self.sx as i32,
                size_y: self.sy as i32,
                size_z: self.sz as i32,
                resolution: self.res,
                aabb_min: self.origin,
                aabb_max: [
                    self.origin[0] + self.sx as f64 * self.res,
                    self.origin[1] + self.sy as f64 * self.res,
                    self.origin[2] + self.sz as f64 * self.res,
                ],
            }
        }
    }

    fn base_eval(pos: [f64; 3], command: LtNavTwist) -> LtNavFinalEvalInput {
        LtNavFinalEvalInput {
            params: LtNavFinalSafetyParams {
                active_max_speed_mps: 0.8,
                teleop_cmd_max_age_s: 0.20,
                tick_hz: 20.0,
                smoother_x_decel: 1.5,
                smoother_y_decel: 1.5,
                is_scan_backend: 1,
                check_obstacle: 1,
                teleop_local_planner: 1,
                ..LtNavFinalSafetyParams::default()
            },
            base_safety: LtNavCmdSafetyConfig {
                max_speed_mps: 0.8,
                max_yaw_rate: 1.0,
                min_motion_speed_mps: 0.03,
                max_vx_mps: 0.8,
                max_vy_mps: 0.4,
            },
            command,
            pose_pos: pos,
            pose_yaw: 0.0,
            yaw_decel: 2.0,
            has_pose: 1,
            ..LtNavFinalEvalInput::default()
        }
    }

    // Pure-yaw recovery commands brake against dynamic obstacle predictions.
    #[test]
    fn recovery_yaw_brakes_prediction() {
        let tg = TestGrid::new(40, 40, 20, 0.05, [-1.0, -1.0, 0.0]);
        let pred = LtScanPrediction {
            start_x: 0.05,
            start_y: 0.55,
            end_x: 0.05,
            end_y: 0.45,
            radius: 0.45,
            min_z: 0.1,
            max_z: 1.0,
        };
        let mut cfg = tg.cfg([0.0, 0.0, 0.5]);
        cfg.cylinder_offset = 0.23;
        cfg.cylinder_radius = 0.32;
        cfg.prediction_horizon_s = 1.0;
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), vec![pred]);
        let view = grid.view(tg.bits());

        let mut inp = base_eval([0.0, 0.0, 0.5], LtNavTwist { vx: 0.0, vy: 0.0, wz: 0.8 });
        inp.params.teleop_cmd_max_age_s = 0.25;
        inp.params.smoother_x_decel = 2.0;
        inp.params.smoother_y_decel = 2.0;
        inp.params.is_autonomy = 1;
        inp.params.has_route = 1;
        inp.base_safety.max_yaw_rate = 0.8;
        inp.recovery_escaping = 1;
        let dec = evaluate_final_safety_with_grid(&inp, Some(&view));
        assert!(
            dec.stopped != 0 || dec.cmd.wz.abs() < 0.8,
            "pure-yaw recovery must brake for dynamic prediction: {dec:?}"
        );
    }

    // Tiny quadruped gait sway does not block turning away, while real forward momentum
    // stops and blocked linear+yaw commands safely fall back to pure in-place rotation.
    #[test]
    fn sway_deadband_and_turn_fallback() {
        let mut tg = TestGrid::new(40, 40, 20, 0.05, [-1.0, -1.0, 0.0]);
        for iz in 2..16 {
            for iy in 12..28 {
                for ix in 25..34 {
                    tg.set_inf(ix, iy, iz);
                }
                for ix in 31..34 {
                    // Measured wall starts at x = 0.55 m; robot at x = 0.075 has 0.005 m front clearance to x = 0.25 m inflated boundary.
                    tg.set_meas(ix, iy, iz);
                }
            }
        }
        let cfg = tg.cfg([0.075, 0.0, 0.5]);
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let view = grid.view(tg.bits());

        let mk_input = |command: LtNavTwist, measured: LtNavTwist| {
            let mut inp = base_eval([0.075, 0.0, 0.5], command);
            inp.params.teleop_cmd_max_age_s = 0.25;
            inp.params.smoother_x_decel = 2.0;
            inp.params.smoother_y_decel = 2.0;
            inp.measured = measured;
            inp.measured_velocity_valid = 1;
            inp
        };

        // 0.04 m/s sway near obstacle allows pure turn-away instead of locking in brake_blocked.
        let turn_sway = evaluate_final_safety_with_grid(
            &mk_input(
                LtNavTwist { vx: 0.0, vy: 0.0, wz: 0.6 },
                LtNavTwist { vx: 0.04, vy: 0.0, wz: 0.0 },
            ),
            Some(&view),
        );
        assert_eq!(turn_sway.stopped, 0, "sway must not block pure turn: {turn_sway:?}");
        assert!(turn_sway.cmd.wz > 0.2);

        // Same tiny sway still blocks linear drive straight into the obstacle.
        let fwd_sway = evaluate_final_safety_with_grid(
            &mk_input(
                LtNavTwist { vx: 0.4, vy: 0.0, wz: 0.0 },
                LtNavTwist { vx: 0.04, vy: 0.0, wz: 0.0 },
            ),
            Some(&view),
        );
        assert_eq!(fwd_sway.stopped, 1, "forward into obstacle must still stop");

        // Real 0.25 m/s forward momentum toward obstacle triggers measured brake stop even with wz.
        let real_momentum = evaluate_final_safety_with_grid(
            &mk_input(
                LtNavTwist { vx: 0.0, vy: 0.0, wz: 0.6 },
                LtNavTwist { vx: 0.25, vy: 0.0, wz: 0.0 },
            ),
            Some(&view),
        );
        assert_eq!(real_momentum.stopped, 1, "real momentum into wall must brake");

        // Stationary robot commanding forward+turn falls back cleanly to pure in-place turn.
        let arc_fallback = evaluate_final_safety_with_grid(
            &mk_input(
                LtNavTwist { vx: 0.4, vy: 0.0, wz: 0.6 },
                LtNavTwist::default(),
            ),
            Some(&view),
        );
        assert_eq!(arc_fallback.stopped, 0, "expected pure-turn fallback: {arc_fallback:?}");
        assert_eq!(arc_fallback.cmd.vx, 0.0);
        assert_eq!(arc_fallback.cmd.vy, 0.0);
        assert!(arc_fallback.cmd.wz > 0.2);
    }

    // Approaching a wall smoothly uses proportional braking_scale rather than hard-cutting to
    // zero via measured_blocked under a 0.35 s teleop reaction window.
    #[test]
    fn wall_approach_tapers_without_sawtooth() {
        let mut tg = TestGrid::new(80, 40, 20, 0.05, [-2.0, -1.0, 0.0]);
        // Inflated wall starts at x = 0.65 m (front cylinder at x = 0.17 m -> 0.48 m gap).
        for iz in 2..16 {
            for iy in 10..30 {
                for ix in 53..62 {
                    tg.set_inf(ix, iy, iz);
                }
                for ix in 59..62 {
                    tg.set_meas(ix, iy, iz);
                }
            }
        }
        let cfg = tg.cfg([0.0, 0.0, 0.5]);
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let view = grid.view(tg.bits());

        let mut inp = base_eval([0.0, 0.0, 0.5], LtNavTwist { vx: 1.0, vy: 0.0, wz: 0.0 });
        inp.params.active_max_speed_mps = 1.0;
        inp.params.teleop_cmd_max_age_s = 0.35;
        inp.base_safety.max_speed_mps = 1.0;
        inp.base_safety.max_vx_mps = 1.0;
        // Robot cruising at 0.85 m/s with 0.48 m gap: stopping dist = 0.24 m < 0.48 m (safe),
        // whereas old 0.35 s reaction on measured predicted 0.54 m > 0.48 m and slammed 0.00!
        inp.measured = LtNavTwist { vx: 0.85, vy: 0.0, wz: 0.0 };
        inp.measured_velocity_valid = 1;
        let dec = evaluate_final_safety_with_grid(&inp, Some(&view));
        assert_eq!(dec.stopped, 0, "must smoothly throttle instead of hard-zero sawtooth: {dec:?}");
        assert!(dec.cmd.vx > 0.30 && dec.cmd.vx < 1.0, "expected tapered speed, got {:.3}", dec.cmd.vx);
    }

    // Deceleration lag scales smoothly when outside emergency measured horizon, and hard-stops inside it.
    #[test]
    fn measured_lag_scales_without_sawtooth() {
        let res = 0.05;
        let mut tg = TestGrid::new(40, 40, 20, res, [-1.0, -1.0, 0.0]);
        let wall_ix = ((0.62 - (-1.0)) / res) as usize; // x = 0.60..0.65 -> ~0.43 m front-center clearance
        for iy in 10..30 {
            for iz in 2..=12 {
                tg.set_inf(wall_ix, iy, iz);
                tg.set_meas(wall_ix, iy, iz);
            }
        }
        let mut cfg = tg.cfg([0.0, 0.0, 0.42]);
        cfg.clearance_below = 0.05;
        cfg.prediction_horizon_s = 1.0;
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());

        let mut base_inp = base_eval([0.0, 0.0, 0.42], LtNavTwist { vx: 1.0, vy: 0.0, wz: 0.0 });
        base_inp.params.active_max_speed_mps = 1.0;
        base_inp.params.teleop_cmd_max_age_s = 0.35;
        base_inp.params.tick_hz = 100.0;
        base_inp.params.smoother_x_decel = 2.5;
        base_inp.params.smoother_y_decel = 2.5;
        base_inp.base_safety.max_speed_mps = 1.0;
        base_inp.base_safety.max_vx_mps = 1.0;
        base_inp.base_safety.max_vy_mps = 0.5;
        base_inp.measured = LtNavTwist { vx: 0.90, vy: 0.0, wz: 0.0 };
        base_inp.measured_velocity_valid = 1;
        base_inp.yaw_decel = 3.0;

        let scaled = evaluate_final_safety_with_grid(&base_inp, Some(&grid.view(tg.bits())));
        assert_eq!(scaled.stopped, 0, "lag outside emergency horizon should scale smoothly: {scaled:?}");
        assert_eq!(scaled.slowed, 1);
        assert!(scaled.cmd.vx > 0.0 && scaled.cmd.vx < 1.0);

        // Inside emergency measured horizon (~0.13 m clearance at x=0.30) must hard-stop.
        tg.inf.fill(0);
        tg.meas.fill(0);
        let near_ix = ((0.30 - (-1.0)) / res) as usize;
        for iy in 10..30 {
            for iz in 2..=12 {
                tg.set_inf(near_ix, iy, iz);
                tg.set_meas(near_ix, iy, iz);
            }
        }
        let stopped = evaluate_final_safety_with_grid(&base_inp, Some(&grid.view(tg.bits())));
        assert_eq!(stopped.stopped, 1);
        assert_eq!(stopped.reason_code, LT_SAFETY_REASON_BRAKE_BLOCKED);
    }

    #[test]
    fn recovery_margin_escape_uses_surface_layers_on_stairs() {
        let res = 0.05;
        let mut tg = TestGrid::new(80, 40, 50, res, [-1.5, -1.0, 0.0]);
        let bytes = tg.inf.len();
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];

        let profile = BodyProfile3d::default();
        let mut cfg = tg.cfg([0.0, 0.0, 0.92]);
        cfg.allow_boundary_departure = 1;
        cfg.clearance_below = 0.05;
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);

        // Build 24x32 stair support surface rising at tan(24/32)=0.75 while filling legacy `inf` ahead.
        for ix in 0..tg.sx {
            let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            let z_floor = if x < -0.50 {
                0.0
            } else {
                (((x + 0.50) / 0.32).floor() + 1.0) * 0.24
            };
            let iz_sup = ((z_floor / res + 1e-6).floor() as i64).clamp(0, tg.sz as i64 - 1) as usize;
            for iy in 6..34 {
                tg.set_buf(&mut sup, ix, iy, iz_sup);
                tg.set_meas(ix, iy, iz_sup);
                if x > -0.20 {
                    for iz in 0..=(iz_sup + 6).min(tg.sz - 1) {
                        tg.set_inf(ix, iy, iz);
                    }
                }
            }
        }
        // Place a single grazing obstacle voxel behind the rear bumper so `pose_occ != 0`.
        let rear_obs_ix = ((-0.50 - cfg.aabb_min[0]) / res + 1e-6).floor() as usize;
        let center_iy = ((0.0 - cfg.aabb_min[1]) / res + 1e-6).floor() as usize;
        let rear_obs_iz = ((0.95 - cfg.aabb_min[2]) / res + 1e-6).floor() as usize;
        tg.set_buf(&mut obs, rear_obs_ix, center_iy, rear_obs_iz);

        let pitch = 0.64_f64;
        let pose_z = 0.48 + profile.support_height_m;
        let mut inp = base_eval([0.0, 0.0, pose_z], LtNavTwist { vx: 0.25, vy: 0.0, wz: 0.0 });
        inp.params.teleop_cmd_max_age_s = 0.35;
        inp.params.tick_hz = 100.0;
        inp.params.smoother_x_decel = 2.5;
        inp.params.smoother_y_decel = 2.5;
        inp.yaw_decel = 3.0;
        inp.recovery_escaping = 1;
        inp.recovery_translation_speed_mps = 0.30;

        let view = grid.view(tg.bits()).with_surface_layers(&sup, &obs, &kf);
        let escaped = evaluate_final_safety_with_grid_pitched(
            &inp,
            Some(&view),
            pitch,
            profile.support_height_m,
        );
        assert_eq!(escaped.stopped, 0, "surface-layer forward stair escape must succeed: {escaped:?}");
        assert_eq!(escaped.reason_code, LT_SAFETY_REASON_RECOVERY_MARGIN_ESCAPE);

        // Placing an obstacle voxel at projected_end (~0.25 m ahead) must block the escape.
        let end_obs_ix = ((0.55 - cfg.aabb_min[0]) / res + 1e-6).floor() as usize;
        let end_obs_iz = ((1.15 - cfg.aabb_min[2]) / res + 1e-6).floor() as usize;
        tg.set_buf(&mut obs, end_obs_ix, center_iy, end_obs_iz);
        let view_blocked = grid.view(tg.bits()).with_surface_layers(&sup, &obs, &kf);
        let blocked = evaluate_final_safety_with_grid_pitched(
            &inp,
            Some(&view_blocked),
            pitch,
            profile.support_height_m,
        );
        assert_eq!(blocked.stopped, 1);
        assert_eq!(blocked.reason_code, LT_SAFETY_REASON_BRAKE_BLOCKED);
    }

    // Slow diagonal recovery out of a grazing obstacle (`start_in_collision`) must succeed
    // when clear by 0.48 m even if the 0.20 m stopping projection still touches the graze,
    // while moving toward the obstacle stays blocked.
    #[test]
    fn recovery_margin_escape_slow_exit() {
        let res = 0.05;
        let mut tg = TestGrid::new(60, 60, 24, res, [-1.5, -1.5, 0.0]);
        let bytes = tg.inf.len();
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let profile = BodyProfile3d::default();
        let pos = [0.0, 0.0, 0.20 + profile.support_height_m];
        let mut cfg = tg.cfg(pos);
        cfg.allow_boundary_departure = 1;
        cfg.clearance_below = 0.05;
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);

        let floor_iz = (0.20 / res) as usize;
        for ix in 0..tg.sx {
            for iy in 0..tg.sy {
                tg.set_buf(&mut sup, ix, iy, floor_iz);
                tg.set_meas(ix, iy, floor_iz);
            }
        }
        // Obstacle overlapping front-left of lower OBB at (+0.18, +0.20).
        let oix = ((0.18 - cfg.aabb_min[0]) / res) as usize;
        let oiy = ((0.20 - cfg.aabb_min[1]) / res) as usize;
        for iz in (floor_iz + 2)..(floor_iz + 12) {
            tg.set_buf(&mut obs, oix, oiy, iz);
        }
        let view = grid.view(tg.bits()).with_surface_layers(&sup, &obs, &kf);

        // Diagonal escape away (-0.15, -0.20) clears by 0.48 m -> approved.
        let mut inp = base_eval(pos, LtNavTwist { vx: -0.15, vy: -0.20, wz: 0.0 });
        inp.params.tick_hz = 50.0;
        inp.params.smoother_x_decel = 4.0;
        inp.params.smoother_y_decel = 4.0;
        inp.recovery_escaping = 1;
        inp.recovery_translation_speed_mps = 0.50;
        let away = evaluate_final_safety_with_grid_pitched(
            &inp,
            Some(&view),
            0.0,
            profile.support_height_m,
        );
        assert_eq!(away.stopped, 0, "slow escape away from graze must pass: {away:?}");
        assert_eq!(away.reason_code, LT_SAFETY_REASON_RECOVERY_MARGIN_ESCAPE);

        // Moving toward the obstacle (+0.15, +0.20) must stay blocked.
        inp.command = LtNavTwist { vx: 0.15, vy: 0.20, wz: 0.0 };
        let toward = evaluate_final_safety_with_grid_pitched(
            &inp,
            Some(&view),
            0.0,
            profile.support_height_m,
        );
        assert_eq!(toward.stopped, 1, "moving into graze obstacle must stay blocked: {toward:?}");
    }

    // Verified lateral dodge passes final safety when only dynamic prediction blocks straight-line momentum.
    #[test]
    fn dodge_passes_dynamic_brake() {
        let tg = TestGrid::new(60, 60, 24, 0.05, [-1.5, -1.5, 0.0]);
        let mut cfg = tg.cfg([0.0, 0.0, 0.45]);
        cfg.allow_boundary_departure = 1;
        cfg.cylinder_offset = 0.15;
        cfg.cylinder_radius = 0.25;
        cfg.clearance_below = 0.20;
        cfg.clearance_above = 0.60;
        cfg.prediction_horizon_s = 1.0;
        let pred = LtScanPrediction {
            start_x: 1.05,
            start_y: -0.15,
            end_x: 0.60,
            end_y: -0.15,
            radius: 0.60,
            min_z: 0.0,
            max_z: 1.2,
        };
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), vec![pred]);
        let view = grid.view(tg.bits());

        let mut base = base_eval([0.0, 0.0, 0.45], LtNavTwist::default());
        base.params.active_max_speed_mps = 1.0;
        base.params.smoother_x_decel = 1.8;
        base.params.smoother_y_decel = 1.8;
        base.base_safety = LtNavCmdSafetyConfig {
            max_speed_mps: 1.0,
            max_yaw_rate: 1.2,
            min_motion_speed_mps: 0.05,
            max_vx_mps: 1.0,
            max_vy_mps: 0.6,
        };
        base.measured = LtNavTwist { vx: 0.70, vy: 0.0, wz: 0.0 };
        base.yaw_decel = 3.0;
        base.measured_velocity_valid = 1;

        // Straight-ahead command into prediction must still stop.
        base.command = LtNavTwist { vx: 0.50, vy: 0.0, wz: 0.0 };
        let straight = evaluate_final_safety_with_grid_pitched(&base, Some(&view), 0.0, 0.0);
        assert_eq!(straight.stopped, 1, "straight command into prediction must brake");

        // Verified lateral dodge clear of the prediction must be allowed through.
        base.command = LtNavTwist { vx: 0.0, vy: 0.50, wz: 0.0 };
        let dodge = evaluate_final_safety_with_grid_pitched(&base, Some(&view), 0.0, 0.0);
        assert_eq!(dodge.stopped, 0, "clear lateral dodge must not freeze on stale momentum: {dodge:?}");
    }

    // Blocked forward+yaw command on or approaching stairs stops cleanly instead of spinning in place.
    #[test]
    fn stair_block_stops_without_spin() {
        let res = 0.05_f64;
        let (ox, oy, oz) = (-1.0_f64, -1.0_f64, -0.20_f64);
        let tg = TestGrid::new(80, 40, 40, res, [ox, oy, oz]);
        let bytes = tg.inf.len();
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let f0 = ((0.025 - oz) / res).floor() as usize;
        let s1 = ((0.225 - oz) / res).floor() as usize;
        let wx = ((0.50 - ox) / res).floor() as usize;
        for iy in 8..32 {
            for ix in 0..=26 {
                tg.set_buf(&mut sup, ix, iy, f0);
            }
            for ix in 27..60 {
                tg.set_buf(&mut sup, ix, iy, s1);
            }
            for iz in s1..(s1 + 14) {
                tg.set_buf(&mut obs, wx, iy, iz);
            }
        }
        let pos = [-0.02, 0.0, 0.025 + 0.437];
        let mut cfg = tg.cfg(pos);
        cfg.clearance_below = 0.05;
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let view = grid.view(tg.bits()).with_surface_layers(&sup, &obs, &kf);

        let mut inp = base_eval(pos, LtNavTwist { vx: 0.4, vy: 0.0, wz: 0.6 });
        inp.params.teleop_cmd_max_age_s = 0.50;
        inp.params.smoother_x_decel = 1.0;
        inp.params.smoother_y_decel = 1.0;
        let dec = evaluate_final_safety_with_grid_pitched(&inp, Some(&view), 0.0, 0.437);
        assert_eq!(dec.stopped, 1, "stair block must stop cleanly: {dec:?}");
        assert_eq!(dec.cmd, LtNavTwist::default(), "stair block must not spin in place");

        // Unified autonomy braking honors enforce_autonomy_braking through the same 3D kernel.
        let mut auto_inp = inp;
        auto_inp.params.is_autonomy = 1;
        auto_inp.params.teleop_local_planner = 0;
        let auto_skip = evaluate_final_safety_with_grid_pitched(&auto_inp, Some(&view), 0.0, 0.437);
        assert_eq!(auto_skip.stopped, 0);
        auto_inp.params.enforce_autonomy_braking = 1;
        let auto_stop = evaluate_final_safety_with_grid_pitched(&auto_inp, Some(&view), 0.0, 0.437);
        assert_eq!(auto_stop.stopped, 1, "enforced autonomy braking must stop cleanly: {auto_stop:?}");
        assert_eq!(auto_stop.cmd, LtNavTwist::default());
    }

    // Surface-layered margin escape matches RotateRecovery over Mid-360 rear shadows while
    // rejecting an open rear cliff on both RotateRecovery and FinalSafety.
    #[test]
    fn layers_rear_shadow_escape() {
        let res = 0.05;
        let profile = BodyProfile3d {
            support_height_m: 0.35,
            upper_half_length_m: 0.38,
            upper_half_width_m: 0.25,
            lower_half_length_m: 0.38,
            lower_half_width_m: 0.25,
            wheelbase_half_m: 0.25,
            track_half_m: 0.14,
            ..BodyProfile3d::default()
        };
        let pos = [0.0, 0.0, 0.025 + profile.support_height_m];
        let build = |floor_strips: &[(f64, f64)]| {
            let mut tg = TestGrid::new(80, 60, 30, res, [-2.0, -1.5, 0.0]);
            let bytes = tg.inf.len();
            let mut sup = vec![0u8; bytes];
            let mut obs = vec![0u8; bytes];
            let kf = vec![0u8; bytes];
            for &(x0, x1) in floor_strips {
                let ix0 = ((x0 + 2.0) / res).floor().max(0.0) as usize;
                let ix1 = ((x1 + 2.0) / res).ceil().min((tg.sx - 1) as f64) as usize;
                for ix in ix0..=ix1 {
                    for iy in 12..48 {
                        tg.set_buf(&mut sup, ix, iy, 0);
                        tg.set_meas(ix, iy, 0);
                    }
                }
            }
            // Front wall grazing the nose at x = +0.35 m (inside upper/lower half-length 0.38 m).
            let wx0 = ((0.35 + 2.0) / res).floor() as usize;
            let wx1 = ((0.55 + 2.0) / res).ceil() as usize;
            for ix in wx0..=wx1 {
                for iy in 12..48 {
                    for iz in 2..16 {
                        tg.set_buf(&mut obs, ix, iy, iz);
                    }
                }
            }
            let mut cfg = tg.cfg(pos);
            cfg.allow_boundary_departure = 1;
            cfg.clearance_below = 0.05;
            let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
            (grid, tg, sup, obs, kf)
        };

        let mut inp = base_eval(pos, LtNavTwist { vx: -0.35, vy: 0.0, wz: 0.0 });
        inp.params.teleop_cmd_max_age_s = 0.35;
        inp.params.tick_hz = 50.0;
        inp.params.smoother_x_decel = 4.0;
        inp.params.smoother_y_decel = 4.0;
        inp.yaw_decel = 4.0;
        inp.recovery_translation_speed_mps = 0.35;
        inp.recovery_escaping = 1;

        // Case 1: Mid-360 rear body shadow ([-0.38, -0.05] missing, floor present at [-0.95, -0.45]).
        let (g_sh, tg_sh, sup_sh, obs_sh, kf_sh) = build(&[(-0.04, 0.35), (-0.95, -0.45)]);
        let v_sh = g_sh.view(tg_sh.bits()).with_surface_layers(&sup_sh, &obs_sh, &kf_sh);
        assert!(
            v_sh.escape_clear_supported(pos, 0.0, [-0.25, 0.0, pos[2]], profile.support_height_m),
            "RotateRecovery must approve backing over short rear shadow with far floor"
        );
        let dec_sh = evaluate_final_safety_with_grid_pitched(
            &inp,
            Some(&v_sh),
            0.0,
            profile.support_height_m,
        );
        assert_eq!(dec_sh.stopped, 0, "FinalSafety must allow rear-shadow margin escape: {dec_sh:?}");
        assert_eq!(dec_sh.reason_code, LT_SAFETY_REASON_RECOVERY_MARGIN_ESCAPE);

        // Case 2: Open unobserved rear cliff (no floor anywhere behind x < -0.02).
        let (g_cl, tg_cl, sup_cl, obs_cl, kf_cl) = build(&[(-0.02, 0.35)]);
        let v_cl = g_cl.view(tg_cl.bits()).with_surface_layers(&sup_cl, &obs_cl, &kf_cl);
        assert!(
            !v_cl.escape_clear_supported(pos, 0.0, [-0.25, 0.0, pos[2]], profile.support_height_m),
            "RotateRecovery must reject backing over an open unobserved rear cliff"
        );
        let dec_cl = evaluate_final_safety_with_grid_pitched(
            &inp,
            Some(&v_cl),
            0.0,
            profile.support_height_m,
        );
        assert_eq!(dec_cl.stopped, 1, "FinalSafety must block backing over open rear cliff: {dec_cl:?}");
    }
}
