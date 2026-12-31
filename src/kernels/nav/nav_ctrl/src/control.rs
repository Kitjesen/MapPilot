//! Deterministic navigation control-stack kernels:
//! - `VelocitySmoother` (open-loop axis validation, zero-crossing deceleration guarantee, timeouts)
//! - `CommandSafety` & `FinalSafety` decision math (limits, 3D full-body braking scale)

use lingtu_nav_geom::scan_grid::{bisect_braking_scale, ScanGridView, SupportQuery};

const SMOOTHER_EPSILON: f64 = 1e-9;
const SURFACE_MAX_DZ_M: f64 = 0.25;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtNavTwist {
    pub vx: f64,
    pub vy: f64,
    pub wz: f64,
}

#[inline(always)]
fn finite_twist(t: LtNavTwist) -> bool {
    t.vx.is_finite() && t.vy.is_finite() && t.wz.is_finite()
}

#[inline(always)]
pub fn linear_speed(cmd: LtNavTwist) -> f64 {
    cmd.vx.hypot(cmd.vy)
}

// ============================================================================
// Velocity Smoother
// ============================================================================

pub const LT_SMOOTHER_ERR_OK: i32 = 0;
const LT_SMOOTHER_ERR_INVALID: i32 = 1;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtNavAxisLimits {
    pub minimum: f64,
    pub maximum: f64,
    pub acceleration: f64,
    pub deceleration: f64,
}

impl Default for LtNavAxisLimits {
    fn default() -> Self {
        Self {
            minimum: -1.0,
            maximum: 1.0,
            acceleration: 2.0,
            deceleration: 2.0,
        }
    }
}

#[repr(C)]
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

#[repr(C)]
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

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtNavSmootherOutput {
    pub command: LtNavTwist,
    pub valid: u8,
}

#[inline]
fn valid_axis(limits: &LtNavAxisLimits) -> bool {
    limits.minimum.is_finite()
        && limits.maximum.is_finite()
        && limits.acceleration.is_finite()
        && limits.deceleration.is_finite()
        && limits.minimum <= 0.0
        && limits.maximum >= 0.0
        && limits.minimum <= limits.maximum
        && limits.acceleration > 0.0
        && limits.deceleration > 0.0
}

#[inline(always)]
fn clamp_axis(value: f64, limits: &LtNavAxisLimits) -> f64 {
    value.clamp(limits.minimum, limits.maximum)
}

#[inline]
fn limit_axis(current: f64, target: f64, limits: &LtNavAxisLimits, dt: f64) -> f64 {
    let same_direction = current.abs() <= SMOOTHER_EPSILON
        || target.abs() <= SMOOTHER_EPSILON
        || current.is_sign_negative() == target.is_sign_negative();
    let speeding_up = same_direction && target.abs() > current.abs();
    let rate = if speeding_up {
        limits.acceleration
    } else {
        limits.deceleration
    };
    let max_delta = rate * dt;
    let delta = (target - current).clamp(-max_delta, max_delta);
    let mut next = current + delta;

    // A reversal first decelerates to zero; never cross zero in a single control step.
    if !same_direction
        && current.abs() > SMOOTHER_EPSILON
        && next.is_sign_negative() != current.is_sign_negative()
    {
        next = 0.0;
    }
    clamp_axis(next, limits)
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

    pub fn configure(&mut self, config: &LtNavSmootherConfig) -> i32 {
        if !valid_axis(&config.x)
            || !valid_axis(&config.y)
            || !valid_axis(&config.yaw)
            || !config.target_timeout_s.is_finite()
            || config.target_timeout_s <= 0.0
            || !config.max_step_s.is_finite()
            || config.max_step_s <= 0.0
            || !config.future_tolerance_s.is_finite()
            || config.future_tolerance_s < 0.0
        {
            return LT_SMOOTHER_ERR_INVALID;
        }
        self.config = *config;
        self.configured = 1;
        self.reset();
        LT_SMOOTHER_ERR_OK
    }

    pub fn set_target(&mut self, target: LtNavTwist, timestamp_s: f64) -> i32 {
        if self.configured == 0
            || !finite_twist(target)
            || !timestamp_s.is_finite()
            || timestamp_s < 0.0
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
        if self.configured == 0
            || !finite_twist(applied)
            || !timestamp_s.is_finite()
            || timestamp_s < 0.0
            || (self.has_last_step != 0 && timestamp_s < self.last_step_s)
            || applied.vx < self.config.x.minimum
            || applied.vx > self.config.x.maximum
            || applied.vy < self.config.y.minimum
            || applied.vy > self.config.y.maximum
            || applied.wz < self.config.yaw.minimum
            || applied.wz > self.config.yaw.maximum
        {
            return LT_SMOOTHER_ERR_INVALID;
        }
        self.last_output = applied;
        self.last_step_s = timestamp_s;
        self.has_last_step = 1;
        LT_SMOOTHER_ERR_OK
    }

    pub fn step(&mut self, now_s: f64) -> LtNavSmootherOutput {
        let mut out = LtNavSmootherOutput::default();
        if self.configured == 0 {
            return out;
        }
        if !now_s.is_finite() || now_s < 0.0 {
            self.reset();
            return out;
        }
        if self.has_target == 0 {
            self.last_output = LtNavTwist::default();
            self.last_step_s = now_s;
            self.has_last_step = 1;
            out.valid = 1;
            return out;
        }

        let target_age_s = now_s - self.target_stamp_s;
        if target_age_s < -self.config.future_tolerance_s {
            self.reset();
            return out;
        }
        if target_age_s >= self.config.target_timeout_s {
            self.last_output = LtNavTwist::default();
            self.last_step_s = now_s;
            self.has_last_step = 1;
            out.valid = 1;
            return out;
        }

        let base = LtNavTwist {
            vx: clamp_axis(self.last_output.vx, &self.config.x),
            vy: clamp_axis(self.last_output.vy, &self.config.y),
            wz: clamp_axis(self.last_output.wz, &self.config.yaw),
        };

        if self.has_last_step == 0 {
            self.last_output = base;
            self.last_step_s = now_s;
            self.has_last_step = 1;
            out.command = base;
            out.valid = 1;
            return out;
        }
        if now_s < self.last_step_s {
            self.reset();
            return out;
        }
        if now_s == self.last_step_s {
            out.command = self.last_output;
            out.valid = 1;
            return out;
        }

        let dt = (now_s - self.last_step_s).min(self.config.max_step_s);
        let bounded_target = LtNavTwist {
            vx: clamp_axis(self.target.vx, &self.config.x),
            vy: clamp_axis(self.target.vy, &self.config.y),
            wz: clamp_axis(self.target.wz, &self.config.yaw),
        };
        let candidate = LtNavTwist {
            vx: limit_axis(base.vx, bounded_target.vx, &self.config.x, dt),
            vy: limit_axis(base.vy, bounded_target.vy, &self.config.y, dt),
            wz: limit_axis(base.wz, bounded_target.wz, &self.config.yaw, dt),
        };

        out.command = candidate;
        out.valid = 1;
        self.last_output = candidate;
        self.last_step_s = now_s;
        out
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

#[repr(C)]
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

#[repr(C)]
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

#[repr(C)]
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
        if limit >= 0.0 {
            val.clamp(-limit, limit)
        } else {
            0.0
        }
    } else if limit.is_sign_positive() {
        val
    } else {
        0.0
    }
}

pub fn evaluate_command_safety(
    cfg: &LtNavCmdSafetyConfig,
    raw_request: LtNavTwist,
) -> LtNavCmdSafetyDecision {
    if !finite_twist(raw_request) {
        return LtNavCmdSafetyDecision {
            limited: 1,
            stopped: 1,
            reason_code: LT_SAFETY_REASON_CMD_BLOCKED,
            cmd: LtNavTwist::default(),
            ..LtNavCmdSafetyDecision::default()
        };
    }
    let mut decision = LtNavCmdSafetyDecision {
        cmd: raw_request,
        ..LtNavCmdSafetyDecision::default()
    };
    decision.cmd.vx = clamp_symmetric(decision.cmd.vx, cfg.max_vx_mps);
    decision.cmd.vy = clamp_symmetric(decision.cmd.vy, cfg.max_vy_mps);
    let mut limited = decision.cmd.vx != raw_request.vx || decision.cmd.vy != raw_request.vy;

    let speed = linear_speed(decision.cmd);
    if speed > cfg.max_speed_mps && speed > 1e-6 {
        let s = cfg.max_speed_mps / speed;
        decision.cmd.vx *= s;
        decision.cmd.vy *= s;
        limited = true;
    }
    let clamped_wz = clamp_symmetric(decision.cmd.wz, cfg.max_yaw_rate);
    if clamped_wz != decision.cmd.wz {
        decision.cmd.wz = clamped_wz;
        limited = true;
    }

    let limited_speed = linear_speed(decision.cmd);
    let single_axis_budget = cfg.max_speed_mps.min(cfg.max_vx_mps).min(cfg.max_vy_mps);
    if cfg.min_motion_speed_mps <= single_axis_budget
        && limited_speed > 1e-9
        && limited_speed < cfg.min_motion_speed_mps
    {
        decision.cmd.vx = 0.0;
        decision.cmd.vy = 0.0;
        let stopped = decision.cmd.wz.abs() < 1e-4;
        decision.stopped = u8::from(stopped);
        decision.limited = 1;
        decision.reason_code = if stopped {
            LT_SAFETY_REASON_BELOW_MIN_MOTION
        } else {
            LT_SAFETY_REASON_LIMITED
        };
        return decision;
    }

    decision.limited = u8::from(limited);
    decision.reason_code = if limited {
        LT_SAFETY_REASON_LIMITED
    } else {
        LT_SAFETY_REASON_ACCEPTED
    };
    decision
}

pub fn prepare_final_safety(
    params: &LtNavFinalSafetyParams,
    base_safety: &LtNavCmdSafetyConfig,
    command: LtNavTwist,
) -> (LtNavCmdSafetyDecision, bool, f64, f64) {
    let mut safety = *base_safety;
    if params.is_autonomy != 0 && params.has_route != 0 && params.operator_takeover == 0 {
        safety.max_speed_mps = safety.max_speed_mps.min(params.active_max_speed_mps);
    }
    let decision = evaluate_command_safety(&safety, command);
    let skip_braking = decision.stopped != 0
        || (params.is_autonomy != 0
            && params.operator_takeover == 0
            && params.enforce_autonomy_braking == 0)
        || params.is_scan_backend == 0
        || (params.check_obstacle == 0 && params.has_no_go_regions == 0)
        || params.manual_mode != 0
        || (params.is_autonomy == 0 && params.teleop_local_planner == 0);
    let linear_decel = params.smoother_x_decel.min(params.smoother_y_decel);
    let tick_dt = if params.tick_hz > 0.0 {
        1.0 / params.tick_hz
    } else {
        0.0
    };
    let reaction_s = params.teleop_cmd_max_age_s.max(tick_dt);
    (decision, !skip_braking, reaction_s, linear_decel)
}

pub fn apply_braking_scale(
    decision: &mut LtNavCmdSafetyDecision,
    measured_blocked: bool,
    braking_scale: f64,
) {
    let effective_scale = if measured_blocked { 0.0 } else { braking_scale };
    if effective_scale <= 0.0 {
        decision.cmd = LtNavTwist::default();
        decision.stopped = 1;
        decision.limited = 1;
        decision.reason_code = if measured_blocked {
            LT_SAFETY_REASON_BRAKE_BLOCKED
        } else {
            LT_SAFETY_REASON_CMD_BLOCKED
        };
    } else if effective_scale < 1.0 {
        decision.cmd.vx *= effective_scale;
        decision.cmd.vy *= effective_scale;
        decision.cmd.wz *= effective_scale;
        decision.slowed = 1;
        decision.limited = 1;
        decision.reason_code = LT_SAFETY_REASON_CMD_LIMITED;
    }
}

#[repr(C)]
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

#[allow(clippy::too_many_arguments)]
fn try_recovery_margin_escape(
    input: &LtNavFinalEvalInput,
    grid: &ScanGridView<'_>,
    raw_decision: &LtNavCmdSafetyDecision,
    reaction: f64,
    deceleration: f64,
    pose_pitch: f64,
    support_height_m: f64,
) -> Option<LtNavCmdSafetyDecision> {
    if input.has_pose == 0 || !grid.grid.valid() {
        return None;
    }
    let mut escape_cmd = raw_decision.cmd;
    let raw_speed = linear_speed(escape_cmd);
    if raw_speed <= 1e-6 || escape_cmd.wz.abs() > 1e-6 {
        return None;
    }
    let max_escape_speed = input.recovery_translation_speed_mps;
    if !max_escape_speed.is_finite() || max_escape_speed <= 0.0 {
        return None;
    }
    let mut escape_slowed = false;
    let mut escape_speed = raw_speed;
    if raw_speed > max_escape_speed {
        let scale = max_escape_speed / raw_speed;
        escape_cmd.vx *= scale;
        escape_cmd.vy *= scale;
        escape_speed = max_escape_speed;
        escape_slowed = true;
    }
    let measured_speed = if input.measured_velocity_valid != 0 {
        linear_speed(input.measured)
    } else {
        0.0
    };
    let near_stationary = input.measured_velocity_valid == 0
        || (measured_speed <= 0.10 && input.measured.wz.abs() <= 0.15);
    let aligned_dot = if measured_speed > 1e-6 && escape_speed > 1e-6 {
        (input.measured.vx * escape_cmd.vx + input.measured.vy * escape_cmd.vy)
            / (measured_speed * escape_speed)
    } else {
        0.0
    };
    let aligned_escape = input.measured_velocity_valid != 0
        && measured_speed <= max_escape_speed + 0.10
        && input.measured.wz.abs() <= 0.15
        && aligned_dot >= 0.85;
    if !near_stationary && !aligned_escape {
        return None;
    }
    let check_speed = escape_speed.max(measured_speed);
    let stop_time = if deceleration.is_finite() && deceleration > 0.0 {
        check_speed / deceleration
    } else {
        0.0
    };
    if check_speed * (reaction + 0.5 * stop_time) > 0.48 {
        return None;
    }
    let proj_dist = (check_speed * (reaction + stop_time)).clamp(0.20, 0.48);
    let c = input.pose_yaw.cos();
    let s = input.pose_yaw.sin();
    let world_vx = c * escape_cmd.vx - s * escape_cmd.vy;
    let world_vy = s * escape_cmd.vx + c * escape_cmd.vy;
    let has_layers = grid.has_surface_layers() && grid.grid.body_profile().is_some();
    let departure_ok = if has_layers {
        let safe_pitch = if pose_pitch.is_finite() { pose_pitch } else { 0.0 };
        let pitch_tan = safe_pitch.clamp(-0.92, 0.92).tan();
        let check_layers_exit = |dist_m: f64| -> bool {
            let scale = dist_m / escape_speed;
            let end_x = input.pose_pos[0] + world_vx * scale;
            let end_y = input.pose_pos[1] + world_vy * scale;
            let fwd_dist = escape_cmd.vx * scale;
            let end_ref_z = input.pose_pos[2] + (fwd_dist * pitch_tan).clamp(-0.35, 0.35);
            let (end_z, end_pitch, end_roll) = match grid.query_4wheel_support_pitched(
                [end_x, end_y],
                input.pose_yaw,
                end_ref_z,
                safe_pitch,
            ) {
                SupportQuery::Supported(sp) => (sp.base_z, sp.pitch, sp.roll),
                SupportQuery::Unobserved => (end_ref_z, safe_pitch, 0.0),
                SupportQuery::Blocked => return false,
            };
            let projected_end = [end_x, end_y, end_z];
            let mid_x = input.pose_pos[0] + 0.70 * (end_x - input.pose_pos[0]);
            let mid_y = input.pose_pos[1] + 0.70 * (end_y - input.pose_pos[1]);
            let mid_ref_z = input.pose_pos[2] + 0.70 * (end_z - input.pose_pos[2]);
            let (mid_z, mid_pitch, mid_roll) = match grid.query_4wheel_support_pitched(
                [mid_x, mid_y],
                input.pose_yaw,
                mid_ref_z,
                safe_pitch,
            ) {
                SupportQuery::Supported(sp) => (sp.base_z, sp.pitch, sp.roll),
                SupportQuery::Unobserved => (mid_ref_z, safe_pitch, 0.0),
                SupportQuery::Blocked => return false,
            };
            grid.full_body_occupancy_3d(
                [mid_x, mid_y, mid_z],
                input.pose_yaw,
                mid_pitch,
                mid_roll,
            ) == 0
                && grid.full_body_occupancy_3d(
                    projected_end,
                    input.pose_yaw,
                    end_pitch,
                    end_roll,
                ) == 0
                && !grid.prediction_intersects(
                    input.pose_pos,
                    input.pose_yaw,
                    projected_end,
                    input.pose_yaw,
                )
                && (grid.translation_supported(input.pose_pos, projected_end, support_height_m)
                    || grid.escape_ground_supported(input.pose_pos, projected_end, support_height_m))
        };
        // Slow recovery speeds yield a short stopping projection (`0.20 m`) that can still
        // overlap an initial graze (`start_in_collision`); mirror `escape_clear_supported`
        // by also checking clearance out to `0.48 m` along the same supported escape ray.
        check_layers_exit(proj_dist) || (proj_dist < 0.47 && check_layers_exit(0.48))
    } else {
        let step_scale = proj_dist / escape_speed;
        let end_x = input.pose_pos[0] + world_vx * step_scale;
        let end_y = input.pose_pos[1] + world_vy * step_scale;
        let terrain_aware = support_height_m.is_finite() && support_height_m > 0.05;
        let use_pitched = terrain_aware || pose_pitch.abs() > 0.08;
        let end_z = if terrain_aware {
            let steps = ((proj_dist / 0.25).ceil() as usize).clamp(1, 4);
            let mut z = input.pose_pos[2];
            for s_idx in 1..=steps {
                let t = s_idx as f64 / steps as f64;
                let sx = input.pose_pos[0] + (end_x - input.pose_pos[0]) * t;
                let sy = input.pose_pos[1] + (end_y - input.pose_pos[1]) * t;
                let raw_z = grid.follow_surface_z(sx, sy, z, support_height_m, SURFACE_MAX_DZ_M);
                let grade_bound = proj_dist * t * 0.90 + 0.26;
                z = raw_z.clamp(
                    input.pose_pos[2] - grade_bound,
                    input.pose_pos[2] + grade_bound,
                );
            }
            z
        } else {
            input.pose_pos[2]
        };
        let projected_end = [end_x, end_y, end_z];
        if use_pitched {
            let ground_ok = !terrain_aware
                || grid.escape_ground_supported(input.pose_pos, projected_end, support_height_m);
            ground_ok
                && grid.boundary_departure_free_surface(
                    input.pose_pos,
                    input.pose_yaw,
                    pose_pitch,
                    support_height_m,
                    projected_end,
                )
                && grid.surface_cylinder_occupancy_pitched(
                    projected_end,
                    input.pose_yaw,
                    pose_pitch,
                    support_height_m,
                ) == 0
        } else {
            grid.boundary_departure_free(input.pose_pos, input.pose_yaw, projected_end)
                && grid.cylinder_occupancy(projected_end, input.pose_yaw) == 0
        }
    };
    if !departure_ok {
        return None;
    }
    let mut allowed = *raw_decision;
    allowed.cmd = escape_cmd;
    allowed.stopped = 0;
    allowed.slowed = u8::from(allowed.slowed != 0 || escape_slowed);
    allowed.limited = u8::from(allowed.limited != 0 || escape_slowed);
    allowed.reason_code = LT_SAFETY_REASON_RECOVERY_MARGIN_ESCAPE;
    Some(allowed)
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
    let (mut decision, mut needs_braking, reaction, deceleration) =
        prepare_final_safety(&input.params, &input.base_safety, input.command);
    if input.recovery_escaping != 0
        && decision.stopped == 0
        && input.params.manual_mode == 0
        && input.params.is_scan_backend != 0
        && (input.params.check_obstacle != 0 || input.params.has_no_go_regions != 0)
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
    let has_layers = g.has_surface_layers() && g.grid.body_profile().is_some();
    let has_direct_obb = !has_layers
        && (input.params.is_autonomy == 0 || input.params.operator_takeover != 0)
        && g.has_turn_box();
    let mut eff_pitch = if pose_pitch.is_finite() {
        pose_pitch
    } else {
        0.0
    };
    if has_direct_obb
        && eff_pitch.abs() <= 0.08
        && input.has_pose != 0
        && support_height_m.is_finite()
        && support_height_m > 0.05
        && linear_speed(decision.cmd) > 0.05
    {
        let move_heading = input.pose_yaw + decision.cmd.vy.atan2(decision.cmd.vx);
        let sign = if decision.cmd.vx < -0.05 && decision.cmd.vx.abs() >= decision.cmd.vy.abs() {
            -1.0
        } else {
            1.0
        };
        let entry = sign * g.stair_entry_pitch(input.pose_pos, move_heading, support_height_m);
        if entry.abs() > 0.08 {
            eff_pitch = entry;
        }
    }
    let terrain_aware = support_height_m.is_finite() && support_height_m > 0.05;
    let use_pitched = terrain_aware || eff_pitch.abs() > 0.08;
    let use_direct_obb = has_direct_obb && eff_pitch.abs() <= 0.08;
    const MEASURED_SWAY_LINEAR_MPS: f64 = 0.06;
    const MEASURED_SWAY_YAW_RPS: f64 = 0.12;
    let tick_dt = if input.params.tick_hz.is_finite() && input.params.tick_hz > 0.0 {
        1.0 / input.params.tick_hz
    } else {
        0.05
    };
    // Static autonomy braking uses 0.15 s reaction (decoupled from RC deadman timeout);
    // keep full lookahead for teleop or when dynamic predictions are active.
    let reaction = if input.params.is_autonomy != 0
        && input.params.operator_takeover == 0
        && input.params.enforce_autonomy_braking != 0
        && g.grid.predictions().is_empty()
    {
        (2.0 * tick_dt).max(0.15)
    } else {
        reaction
    };
    // Enforced braking (autonomy / depth / explicit safety gate) applies full reaction horizon
    // to measured momentum; open-loop teleop uses one step to avoid sawtooth stops.
    let measured_reaction = if input.params.enforce_autonomy_braking != 0 {
        reaction
    } else {
        tick_dt.clamp(0.02, 0.08).min(reaction)
    };
    let measured_non_finite =
        input.measured_velocity_valid != 0 && !finite_twist(input.measured);
    let measured_moving = linear_speed(input.measured) > MEASURED_SWAY_LINEAR_MPS
        || input.measured.wz.abs() > MEASURED_SWAY_YAW_RPS;
    let mut init_support_pitch = 0.0_f64;
    let pose_occ = if input.has_pose == 0 {
        1
    } else if has_layers {
        let (z, p, r) = match g.query_4wheel_support_pitched(
            [input.pose_pos[0], input.pose_pos[1]],
            input.pose_yaw,
            input.pose_pos[2],
            eff_pitch,
        ) {
            SupportQuery::Supported(sp) => {
                init_support_pitch = sp.pitch;
                (sp.base_z, sp.pitch, sp.roll)
            }
            _ => (input.pose_pos[2], eff_pitch, 0.0),
        };
        g.full_body_occupancy_3d([input.pose_pos[0], input.pose_pos[1], z], input.pose_yaw, p, r)
    } else if use_pitched {
        g.surface_cylinder_occupancy_pitched(
            input.pose_pos,
            input.pose_yaw,
            eff_pitch,
            support_height_m,
        )
    } else {
        g.cylinder_occupancy(input.pose_pos, input.pose_yaw)
    };
    let cmd_scale_eval = |cmd: LtNavTwist| -> f64 {
        if has_layers {
            g.braking_scale_full_body(
                input.pose_pos,
                input.pose_yaw,
                eff_pitch,
                support_height_m,
                cmd.vx,
                cmd.vy,
                cmd.wz,
                reaction,
                deceleration,
                input.yaw_decel,
            )
        } else if use_direct_obb {
            bisect_braking_scale(|s| {
                g.direct_braking_occupancy(
                    input.pose_pos,
                    input.pose_yaw,
                    eff_pitch,
                    support_height_m,
                    cmd.vx * s,
                    cmd.vy * s,
                    cmd.wz * s,
                    reaction,
                    deceleration,
                    input.yaw_decel,
                )
            })
        } else if use_pitched {
            g.braking_scale_pitched(
                input.pose_pos,
                input.pose_yaw,
                eff_pitch,
                support_height_m,
                cmd.vx,
                cmd.vy,
                cmd.wz,
                reaction,
                deceleration,
                input.yaw_decel,
            )
        } else {
            g.braking_scale(
                input.pose_pos,
                input.pose_yaw,
                cmd.vx,
                cmd.vy,
                cmd.wz,
                reaction,
                deceleration,
                input.yaw_decel,
            )
        }
    };
    let mut cached_cmd_scale: Option<f64> = None;
    let measured_braking_blocked = if input.measured_velocity_valid != 0 && measured_moving {
        if has_layers {
            g.braking_occupancy_full_body(
                input.pose_pos,
                input.pose_yaw,
                eff_pitch,
                support_height_m,
                input.measured.vx,
                input.measured.vy,
                input.measured.wz,
                measured_reaction,
                deceleration,
                input.yaw_decel,
            ) != 0
        } else if use_direct_obb {
            g.direct_braking_occupancy(
                input.pose_pos,
                input.pose_yaw,
                eff_pitch,
                support_height_m,
                input.measured.vx,
                input.measured.vy,
                input.measured.wz,
                measured_reaction,
                deceleration,
                input.yaw_decel,
            ) != 0
        } else {
            let (static_occ, dyn_occ) = if g.grid.predictions().is_empty() {
                let s_occ = if use_pitched {
                    g.braking_occupancy_pitched(
                        input.pose_pos,
                        input.pose_yaw,
                        eff_pitch,
                        support_height_m,
                        input.measured.vx,
                        input.measured.vy,
                        input.measured.wz,
                        measured_reaction,
                        deceleration,
                        input.yaw_decel,
                    )
                } else {
                    g.braking_occupancy(
                        input.pose_pos,
                        input.pose_yaw,
                        input.measured.vx,
                        input.measured.vy,
                        input.measured.wz,
                        measured_reaction,
                        deceleration,
                        input.yaw_decel,
                    )
                };
                (s_occ, 0)
            } else {
                // Single fused pass separates static vs dynamic braking collisions without re-probing terrain.
                let (p_eff, h_eff) = if use_pitched {
                    (eff_pitch, support_height_m)
                } else {
                    (0.0, 0.0)
                };
                g.braking_occupancy_pitched_split(
                    input.pose_pos,
                    input.pose_yaw,
                    p_eff,
                    h_eff,
                    input.measured.vx,
                    input.measured.vy,
                    input.measured.wz,
                    measured_reaction,
                    deceleration,
                    input.yaw_decel,
                )
            };
            if static_occ != 0 {
                true
            } else if dyn_occ == 0 {
                false
            } else {
                // Allow a verified collision-free evasive dodge instead of freezing on stale straight-line momentum;
                // slowing a pure-yaw spin in the same direction into a prediction is braking, not a dodge.
                let cs = cmd_scale_eval(decision.cmd);
                cached_cmd_scale = Some(cs);
                let same_dir_yaw = linear_speed(decision.cmd) <= 0.05
                    && linear_speed(input.measured) <= 0.05
                    && decision.cmd.wz * input.measured.wz > 0.0;
                let cmd_is_dodge = !same_dir_yaw
                    && (linear_speed(decision.cmd) > 0.05 || decision.cmd.wz.abs() > 0.10)
                    && cs >= 0.999;
                !cmd_is_dodge
            }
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
            input,
            g,
            &decision,
            reaction,
            deceleration,
            eff_pitch,
            support_height_m,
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
        // Avoid in-place yaw spin fallback when blocked on or approaching stairs.
        let stair_blocked = eff_pitch.abs() > 0.08
            || init_support_pitch.abs() > 0.08
            || (terrain_aware && input.has_pose != 0 && {
                let move_heading = input.pose_yaw + decision.cmd.vy.atan2(decision.cmd.vx);
                if has_layers {
                    g.rising_tread_ahead(input.pose_pos, move_heading, eff_pitch, 0.85)
                        .is_some()
                } else {
                    g.stair_entry_pitch(input.pose_pos, move_heading, support_height_m)
                        .abs()
                        > 0.08
                }
            });
        if !stair_blocked && decision.cmd.wz.abs() > 0.05 {
            let turn = LtNavTwist {
                wz: decision.cmd.wz,
                ..Default::default()
            };
            let turn_scale = cmd_scale_eval(turn);
            if turn_scale > 0.0 {
                decision.cmd.vx = 0.0;
                decision.cmd.vy = 0.0;
                decision.cmd.wz *= turn_scale;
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

        fn inflate_cell(
            &mut self,
            ix: isize,
            iy: isize,
            iz: isize,
            r_m: f64,
            dz_dn: isize,
            dz_up: isize,
        ) {
            let r_cells = (r_m / self.res).ceil() as isize;
            for dx in -r_cells..=r_cells {
                for dy in -r_cells..=r_cells {
                    if (dx as f64 * self.res).hypot(dy as f64 * self.res) > r_m + 1e-6 {
                        continue;
                    }
                    let (nx, ny) = (ix + dx, iy + dy);
                    if nx < 0 || nx >= self.sx as isize || ny < 0 || ny >= self.sy as isize {
                        continue;
                    }
                    for dz in -dz_dn..=dz_up {
                        let nz = iz + dz;
                        if nz >= 0 && nz < self.sz as isize {
                            self.set_inf(nx as usize, ny as usize, nz as usize);
                        }
                    }
                }
            }
        }

        fn stamp_pt(&mut self, x: f64, y: f64, z: f64, r_m: f64, dz_dn_m: f64, dz_up_m: f64) {
            let ix = ((x - self.origin[0]) / self.res).floor() as isize;
            let iy = ((y - self.origin[1]) / self.res).floor() as isize;
            let iz = ((z - self.origin[2]) / self.res).floor() as isize;
            if (0..self.sx as isize).contains(&ix)
                && (0..self.sy as isize).contains(&iy)
                && (0..self.sz as isize).contains(&iz)
            {
                self.set_meas(ix as usize, iy as usize, iz as usize);
            }
            let dz_dn = (dz_dn_m / self.res).ceil() as isize;
            let dz_up = (dz_up_m / self.res).ceil() as isize;
            self.inflate_cell(ix, iy, iz, r_m, dz_dn, dz_up);
        }

        #[allow(clippy::too_many_arguments)]
        fn stamp_box(
            &mut self,
            xr: (f64, f64),
            yr: (f64, f64),
            zr: (f64, f64),
            inflate: Option<(f64, isize, isize)>,
        ) {
            let ix0 = ((xr.0 - self.origin[0]) / self.res).floor().max(0.0) as isize;
            let ix1 = ((xr.1 - self.origin[0]) / self.res)
                .floor()
                .min(self.sx as f64 - 1.0) as isize;
            let iy0 = ((yr.0 - self.origin[1]) / self.res).floor().max(0.0) as isize;
            let iy1 = ((yr.1 - self.origin[1]) / self.res)
                .floor()
                .min(self.sy as f64 - 1.0) as isize;
            let iz0 = ((zr.0 - self.origin[2]) / self.res).floor().max(0.0) as isize;
            let iz1 = ((zr.1 - self.origin[2]) / self.res)
                .floor()
                .min(self.sz as f64 - 1.0) as isize;
            for ix in ix0..=ix1 {
                for iy in iy0..=iy1 {
                    for iz in iz0..=iz1 {
                        self.set_meas(ix as usize, iy as usize, iz as usize);
                        if let Some((r_m, dz_dn, dz_up)) = inflate {
                            self.inflate_cell(ix, iy, iz, r_m, dz_dn, dz_up);
                        }
                    }
                }
            }
        }

        fn bits(&self) -> ScanBitmaps<'_> {
            ScanBitmaps {
                inflated: &self.inf,
                measured: &self.meas,
            }
        }

        fn cfg(&self, pos: [f64; 3]) -> LtScanGridConfig {
            LtScanGridConfig {
                valid: 1,
                check_obstacle: 1,
                collision_valid: 1,
                allow_boundary_departure: 0,
                configured_resolution: self.res,
                cylinder_offset: 0.17,
                cylinder_radius: 0.31,
                clearance_below: 0.25,
                clearance_above: 0.35,
                heading_align_threshold_rad: 0.8,
                max_departure_yaw_rate_rad_s: 1.0,
                heading_sweep_padding: 0.0,
                robot_yaw: 0.0,
                robot_pos: pos,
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
                grid_from_planning_translation: [0.0; 3],
                grid_from_planning_yaw: 0.0,
                grid_from_planning_cos: 1.0,
                grid_from_planning_sin: 0.0,
                inflated_bits: self.inf.as_ptr(),
                inflated_bytes: self.inf.len(),
                measured_bits: self.meas.as_ptr(),
                measured_bytes: self.meas.len(),
                body_headings: std::ptr::null(),
                body_headings_count: 0,
                no_go_boxes: std::ptr::null(),
                no_go_count: 0,
                predictions: std::ptr::null(),
                prediction_count: 0,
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

    // Pitched final safety climbs rising stair treads without false braking yet stops for walls.
    #[test]
    fn pitched_stair_final_safety() {
        let res = 0.05;
        let mut tg = TestGrid::new(80, 40, 40, res, [-2.0, -2.0, 0.0]);
        let slope = 0.50_f64;
        let pitch = slope.atan();
        for ix in 20..76 {
            let x = -2.0 + (ix as f64 + 0.5) * res;
            let z_floor = (0.20 + slope * (x + 0.50)).max(0.05);
            let iz_floor = (z_floor / res).floor() as usize;
            let iz_inf_top = ((z_floor + 0.20) / res).floor() as usize;
            for iy in 12..28 {
                if iz_floor < tg.sz {
                    tg.set_meas(ix, iy, iz_floor);
                }
                for iz in 0..=iz_inf_top.min(tg.sz - 1) {
                    tg.set_inf(ix, iy, iz);
                }
            }
        }
        let cfg = tg.cfg([0.0, -1.0, 0.83]);
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let view = grid.view(tg.bits());
        let inp = base_eval([0.0, -1.0, 0.83], LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 });

        let flat = evaluate_final_safety_with_grid(&inp, Some(&view));
        assert!(flat.cmd.vx < 0.6 || flat.stopped != 0);
        // With support_height_m = 0.0 and |pitch| <= 0.08, safety stays strictly flat.
        let small_pitch_flat = evaluate_final_safety_with_grid_pitched(&inp, Some(&view), 0.02, 0.0);
        assert_eq!(small_pitch_flat.cmd, flat.cmd);
        // With support_height_m = 0.38, terrain alignment climbs even at pitch = 0.0 / 0.02.
        let flat_approach = evaluate_final_safety_with_grid_pitched(&inp, Some(&view), 0.0, 0.38);
        assert_eq!(flat_approach.stopped, 0);
        assert!((flat_approach.cmd.vx - 0.6).abs() < 1e-9);
        let level_entry = evaluate_final_safety_with_grid_pitched(&inp, Some(&view), 0.02, 0.38);
        assert_eq!(level_entry.stopped, 0);
        assert!((level_entry.cmd.vx - 0.6).abs() < 1e-9);

        let pitched = evaluate_final_safety_with_grid_pitched(&inp, Some(&view), pitch, 0.38);
        assert_eq!(pitched.stopped, 0);
        assert!((pitched.cmd.vx - 0.6).abs() < 1e-9);

        // Add vertical barrier on the stair at x = 0.35 m -> both pitched and level entry stop.
        let wall_ix = ((0.35 - (-2.0)) / res) as usize;
        for iy in 14..26 {
            for iz in 10..34 {
                tg.set_meas(wall_ix, iy, iz);
                tg.set_inf(wall_ix, iy, iz);
            }
        }
        let view_wall = grid.view(tg.bits());
        let blocked = evaluate_final_safety_with_grid_pitched(&inp, Some(&view_wall), pitch, 0.38);
        assert!(blocked.stopped != 0 || blocked.cmd.vx < 0.6);
        let blocked_level =
            evaluate_final_safety_with_grid_pitched(&inp, Some(&view_wall), 0.0, 0.38);
        assert!(blocked_level.stopped != 0 || blocked_level.cmd.vx < 0.6);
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
        cfg.heading_align_threshold_rad = 0.9;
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
        cfg.heading_align_threshold_rad = 0.9;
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

    // Final safety passes flat approach to discrete 0.16/0.28 stairs and stops on walls, 0.28 m boxes,
    // stair-tread obstacles, and +0.45 m overhangs.
    #[test]
    fn final_safety_discrete_stair_gates() {
        let (sx, sy, sz, res) = (100usize, 40usize, 40usize, 0.05);
        let (ox, oy) = (-1.0_f64, -1.0_f64);
        let h = 0.35_f64;
        let build_world = |with_stairs: bool| -> (ScanGrid, TestGrid) {
            let mut tg = TestGrid::new(sx, sy, sz, res, [ox, oy, 0.0]);
            let floor_z = |x: f64| {
                if !with_stairs || x < 0.0 {
                    0.025
                } else if x >= 1.40 {
                    0.025 + 6.0 * 0.16
                } else {
                    0.025 + ((x / 0.28).floor() + 1.0) * 0.16
                }
            };
            for ix in 0..sx {
                let x = ox + (ix as f64 + 0.5) * res;
                let z = floor_z(x);
                let prev_z = if ix > 0 { floor_z(x - res) } else { z };
                for iy in 4..36 {
                    let y = oy + (iy as f64 + 0.5) * res;
                    tg.stamp_pt(x, y, z, 0.25, 0.24, 0.10);
                    if z > prev_z + 0.01 {
                        let mut rz = prev_z;
                        while rz < z {
                            tg.stamp_pt(x, y, rz, 0.25, 0.24, 0.10);
                            rz += res;
                        }
                    }
                }
            }
            let mut cfg = tg.cfg([-0.20, 0.0, 0.025 + h]);
            cfg.allow_boundary_departure = 1;
            cfg.cylinder_offset = 0.19;
            cfg.cylinder_radius = 0.25;
            cfg.clearance_below = 0.10;
            cfg.clearance_above = 0.24;
            cfg.prediction_horizon_s = 1.0;
            (ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()), tg)
        };
        let make_input = |pos: [f64; 3]| base_eval(pos, LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 });

        // Positive: flat approach to discrete 0.16 / 0.28 staircase passes at full command.
        let (grid, tg) = build_world(true);
        let pass = evaluate_final_safety_with_grid_pitched(
            &make_input([-0.20, 0.0, 0.025 + h]),
            Some(&grid.view(tg.bits())),
            0.0,
            h,
        );
        assert_eq!(pass.stopped, 0);
        assert!((pass.cmd.vx - 0.6).abs() < 1e-9);

        // Negative 1: vertical wall on flat floor must brake/stop.
        let (grid, mut tg) = build_world(false);
        for iy in 8..32 {
            let y = oy + (iy as f64 + 0.5) * res;
            for iz in 0..28 {
                tg.stamp_pt(0.25, y, iz as f64 * res + 0.025, 0.25, 0.24, 0.10);
            }
        }
        let wall_stop = evaluate_final_safety_with_grid_pitched(
            &make_input([-0.15, 0.0, 0.025 + h]),
            Some(&grid.view(tg.bits())),
            0.0,
            h,
        );
        assert!(wall_stop.stopped != 0, "vertical wall must stop: {wall_stop:?}");

        // Negative 2: 0.28 m solid curb/box on flat floor must stop.
        let (grid, mut tg) = build_world(false);
        for ix in 25..34 {
            let x = ox + (ix as f64 + 0.5) * res;
            for iy in 8..32 {
                let y = oy + (iy as f64 + 0.5) * res;
                for iz in 0..=6 {
                    tg.stamp_pt(x, y, iz as f64 * res + 0.025, 0.25, 0.24, 0.10);
                }
            }
        }
        let box_stop = evaluate_final_safety_with_grid_pitched(
            &make_input([-0.15, 0.0, 0.025 + h]),
            Some(&grid.view(tg.bits())),
            0.0,
            h,
        );
        assert!(box_stop.stopped != 0, "0.28 m curb/box must stop: {box_stop:?}");

        // Negative 3: obstacle on Step 2 tread must stop.
        let (grid, mut tg) = build_world(true);
        for ix in 26..31 {
            let x = ox + (ix as f64 + 0.5) * res;
            for iy in 12..28 {
                let y = oy + (iy as f64 + 0.5) * res;
                for iz in 0..8 {
                    tg.stamp_pt(x, y, 0.025 + 2.0 * 0.16 + iz as f64 * res, 0.25, 0.24, 0.10);
                }
            }
        }
        let stair_obs = evaluate_final_safety_with_grid_pitched(
            &make_input([0.05, 0.0, 0.025 + 0.16 + h]),
            Some(&grid.view(tg.bits())),
            0.50,
            h,
        );
        assert!(stair_obs.stopped != 0, "stair-tread obstacle must stop: {stair_obs:?}");

        // Negative 4: +0.45 m low overhang above stairs must stop.
        let (grid, mut tg) = build_world(true);
        for ix in 25..38 {
            let x = ox + (ix as f64 + 0.5) * res;
            let k = (x / 0.28).floor().max(0.0) + 1.0;
            let z_over = 0.025 + k * 0.16 + 0.45;
            for iy in 8..32 {
                let y = oy + (iy as f64 + 0.5) * res;
                tg.stamp_pt(x, y, z_over, 0.25, 0.24, 0.10);
                tg.stamp_pt(x, y, z_over + 0.05, 0.25, 0.24, 0.10);
            }
        }
        let over_stop = evaluate_final_safety_with_grid_pitched(
            &make_input([0.05, 0.0, 0.025 + 0.16 + h]),
            Some(&grid.view(tg.bits())),
            0.50,
            h,
        );
        assert!(over_stop.stopped != 0, "+0.45 m low overhang must stop: {over_stop:?}");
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
        cfg.heading_align_threshold_rad = 1.0;
        cfg.max_departure_yaw_rate_rad_s = 0.8;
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

    // Thunder V4 + 0.28 m box and Go2 + 0.15 m step under 0.675 m overhead beam must both stop cleanly.
    #[test]
    fn final_safety_tv4_box_and_beam() {
        let mk_grid = |tg: &TestGrid, cyl: (f64, f64), cb: f64, ca: f64, pos: [f64; 3]| {
            let mut cfg = tg.cfg(pos);
            cfg.allow_boundary_departure = 1;
            cfg.cylinder_offset = cyl.0;
            cfg.cylinder_radius = cyl.1;
            cfg.clearance_below = cb;
            cfg.clearance_above = ca;
            cfg.prediction_horizon_s = 1.0;
            ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
        };
        let mk_eval = |pos: [f64; 3]| base_eval(pos, LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 });

        // (a) Thunder V4 (h=0.39, clearance_below=0.05) approaching 0.28 m solid box -> STOP.
        let mut tv4 = TestGrid::new(100, 40, 40, 0.05, [-1.0, -1.0, 0.0]);
        let tv4_inf = Some((0.31, 7, 1));
        tv4.stamp_box((-1.0, 3.9), (-0.8, 0.8), (0.025, 0.025), tv4_inf);
        tv4.stamp_box((0.30, 0.70), (-0.6, 0.6), (0.025, 0.305), tv4_inf);
        let tv4_pos = [-0.15, 0.0, 0.025 + 0.39];
        let tv4_grid = mk_grid(&tv4, (0.17, 0.31), 0.05, 0.35, tv4_pos);
        let tv4_dec = evaluate_final_safety_with_grid_pitched(
            &mk_eval(tv4_pos),
            Some(&tv4_grid.view(tv4.bits())),
            0.0,
            0.39,
        );
        assert!(tv4_dec.stopped != 0, "Thunder V4 final safety must stop before 0.28 m box: {tv4_dec:?}");

        // (b) Go2 (h=0.35, floor 0.025 m) approaching 0.15 m step (0.175 m) under 0.675 m beam -> brake/STOP.
        let mut go2 = TestGrid::new(100, 40, 40, 0.05, [-1.0, -1.0, 0.0]);
        let go2_inf = Some((0.25, 5, 2));
        go2.stamp_box((-1.0, -0.01), (-0.8, 0.8), (0.025, 0.025), go2_inf);
        go2.stamp_box((0.0, 2.0), (-0.8, 0.8), (0.025, 0.175), go2_inf);
        go2.stamp_box((0.05, 0.65), (-0.8, 0.8), (0.675, 0.725), go2_inf);
        let go2_pos = [-0.20, 0.0, 0.025 + 0.35];
        let go2_grid = mk_grid(&go2, (0.19, 0.25), 0.10, 0.24, go2_pos);
        let go2_view = go2_grid.view(go2.bits());
        let go2_brake =
            evaluate_final_safety_with_grid_pitched(&mk_eval(go2_pos), Some(&go2_view), 0.0, 0.35);
        assert!(
            go2_brake.stopped != 0 || (go2_brake.slowed != 0 && go2_brake.cmd.vx < 0.10),
            "Go2 final safety must brake sharply before 0.15 m step + 0.675 m beam: {go2_brake:?}"
        );
        let go2_stop = evaluate_final_safety_with_grid_pitched(
            &mk_eval([-0.15, 0.0, 0.025 + 0.35]),
            Some(&go2_view),
            0.0,
            0.35,
        );
        assert!(
            go2_stop.stopped != 0,
            "Go2 final safety must fully stop at 0.15 m step + 0.675 m beam: {go2_stop:?}"
        );
    }

    fn make_rear_escape_grid(
        pos: [f64; 3],
        floor_strips: &[(f64, f64)],
    ) -> (ScanGrid, TestGrid) {
        let mut tg = TestGrid::new(80, 60, 30, 0.05, [-2.0, -1.5, 0.0]);
        for &xr in floor_strips {
            tg.stamp_box(xr, (-0.6, 0.6), (0.0, 0.04), None);
        }
        tg.stamp_box((0.425, 0.625), (-0.6, 0.6), (0.0, 0.80), Some((0.25, 4, 2)));
        let mut cfg = tg.cfg(pos);
        cfg.allow_boundary_departure = 1;
        cfg.cylinder_offset = 0.19;
        cfg.cylinder_radius = 0.25;
        cfg.clearance_below = 0.10;
        cfg.clearance_above = 0.24;
        cfg.prediction_horizon_s = 1.0;
        (ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()), tg)
    }

    // Allows backing out when `projected_end` lands in a single rear LiDAR ring gap (mid-point
    // supported), while still blocking an unoccluded open drop-off behind the robot.
    #[test]
    fn margin_escape_allows_rear_ring_gap() {
        let pos = [0.0, 0.0, 0.35];
        let mut input = base_eval(pos, LtNavTwist { vx: -0.35, vy: 0.0, wz: 0.0 });
        input.params.teleop_cmd_max_age_s = 0.50;
        input.params.smoother_x_decel = 0.50;
        input.params.smoother_y_decel = 0.50;
        input.recovery_translation_speed_mps = 0.35;
        input.recovery_escaping = 1;

        // Case 1: Front cylinder touches outermost inflated wall voxel; projected_end (-0.42)
        // falls in a rear ring gap while mid_pos (-0.21) is supported.
        let (g_gap, tg_gap) = make_rear_escape_grid(pos, &[(-0.20, 0.35)]);
        let v_gap = g_gap.view(tg_gap.bits());
        assert!(v_gap.has_ground_support([-0.21, 0.0, 0.35], 0.35));
        assert!(!v_gap.has_ground_support([-0.42, 0.0, 0.35], 0.35));
        let dec_gap = evaluate_final_safety_with_grid_pitched(&input, Some(&v_gap), 0.0, 0.35);
        assert_eq!(
            dec_gap.stopped, 0,
            "rear ring gap with supported mid-point must allow margin escape: {dec_gap:?}"
        );
        assert!(dec_gap.cmd.vx < -0.10, "expected backward escape cmd: {dec_gap:?}");

        // Case 2: Open drop-off directly behind robot (no floor for x < -0.02) -> must remain stopped.
        let (g_drop, tg_drop) = make_rear_escape_grid(pos, &[(-0.02, 0.35)]);
        let v_drop = g_drop.view(tg_drop.bits());
        assert!(!v_drop.has_ground_support([-0.21, 0.0, 0.35], 0.35));
        let dec_drop = evaluate_final_safety_with_grid_pitched(&input, Some(&v_drop), 0.0, 0.35);
        assert_ne!(
            dec_drop.stopped, 0,
            "unoccluded open drop-off behind robot must block reverse escape: {dec_drop:?}"
        );
    }

    // Under Go2/TV4 decel (proj_dist=0.24 < 0.30), margin escape bridges a short rear torso
    // shadow backed by floor while still blocking an unobserved open rear cliff.
    #[test]
    fn margin_escape_short_shadow() {
        let pos = [0.0, 0.0, 0.35];
        let mut input = base_eval(pos, LtNavTwist { vx: -0.35, vy: 0.0, wz: 0.0 });
        input.params.teleop_cmd_max_age_s = 0.35;
        input.params.tick_hz = 50.0;
        input.params.smoother_x_decel = 4.0;
        input.params.smoother_y_decel = 4.0;
        input.yaw_decel = 4.0;
        input.recovery_translation_speed_mps = 0.35;
        input.recovery_escaping = 1;

        // Case 1: Mid-360 rear body shadow ([-0.38, -0.05] missing, floor present at [-0.90, -0.45]).
        let (g_sh, tg_sh) = make_rear_escape_grid(pos, &[(-0.04, 0.35), (-0.90, -0.45)]);
        let dec_sh =
            evaluate_final_safety_with_grid_pitched(&input, Some(&g_sh.view(tg_sh.bits())), 0.0, 0.35);
        assert_eq!(dec_sh.stopped, 0, "short rear shadow with far floor must allow escape: {dec_sh:?}");
        assert!(dec_sh.cmd.vx < -0.10);

        // Case 2: Open unobserved cliff behind robot (no floor anywhere in x < -0.02).
        let (g_cl, tg_cl) = make_rear_escape_grid(pos, &[(-0.02, 0.35)]);
        let dec_cl =
            evaluate_final_safety_with_grid_pitched(&input, Some(&g_cl.view(tg_cl.bits())), 0.0, 0.35);
        assert_ne!(
            dec_cl.stopped, 0,
            "open cliff at short proj_dist must stay blocked: {dec_cl:?}"
        );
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
