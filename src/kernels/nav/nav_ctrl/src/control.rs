//! Deterministic navigation control-stack kernels:
//! - `VelocitySmoother` (axis validation, zero-crossing deceleration guarantee, deadband, timeouts)
//! - `SplineFollower` (SCAN closed-loop B-spline path follower built on `lingtu_nav_geom::bspline`)
//! - `CommandSafety` & `FinalSafety` decision math (limits, deadband, braking scale, direct yaw clamp)
//!
//! Matches C++ `tracking/smoother.cpp`, `tracking/follower.cpp` (+ `closed_loop_controller.cpp`),
//! `endpoint/nav/safety/command.cpp`, and `endpoint/nav/control/final.cpp` 100%.

use std::f64::consts::PI;

use lingtu_nav_geom::bspline::{derivative_control_points, evaluate_de_boor_3d, heading_direction_3d};
use lingtu_nav_geom::scan_grid::ScanGridView;

const SMOOTHER_EPSILON: f64 = 1e-9;
const FOLLOWER_MAX_YAW_RATE_LIMIT: f64 = 1.0;
const FOLLOWER_SPEED_EPSILON: f64 = 1e-4;
const DIRECT_YAW_MAX_GAP_S: f64 = 0.2;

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

pub const LT_NAV_FEEDBACK_OPEN_LOOP: i32 = 0;
pub const LT_NAV_FEEDBACK_CLOSED_LOOP: i32 = 1;

pub const LT_SMOOTHER_ERR_OK: i32 = 0;
pub const LT_SMOOTHER_ERR_NOT_CONFIGURED: i32 = 1;
pub const LT_SMOOTHER_ERR_X_LIMITS_NONFINITE: i32 = 2;
pub const LT_SMOOTHER_ERR_X_LIMITS_MUST_CONTAIN_ZERO: i32 = 3;
pub const LT_SMOOTHER_ERR_X_RATE_LIMIT_NONPOSITIVE: i32 = 4;
pub const LT_SMOOTHER_ERR_X_DEADBAND_INVALID: i32 = 5;
pub const LT_SMOOTHER_ERR_Y_LIMITS_NONFINITE: i32 = 6;
pub const LT_SMOOTHER_ERR_Y_LIMITS_MUST_CONTAIN_ZERO: i32 = 7;
pub const LT_SMOOTHER_ERR_Y_RATE_LIMIT_NONPOSITIVE: i32 = 8;
pub const LT_SMOOTHER_ERR_Y_DEADBAND_INVALID: i32 = 9;
pub const LT_SMOOTHER_ERR_YAW_LIMITS_NONFINITE: i32 = 10;
pub const LT_SMOOTHER_ERR_YAW_LIMITS_MUST_CONTAIN_ZERO: i32 = 11;
pub const LT_SMOOTHER_ERR_YAW_RATE_LIMIT_NONPOSITIVE: i32 = 12;
pub const LT_SMOOTHER_ERR_YAW_DEADBAND_INVALID: i32 = 13;
pub const LT_SMOOTHER_ERR_TARGET_TIMEOUT_INVALID: i32 = 14;
pub const LT_SMOOTHER_ERR_FEEDBACK_TIMEOUT_INVALID: i32 = 15;
pub const LT_SMOOTHER_ERR_MAX_STEP_INVALID: i32 = 16;
pub const LT_SMOOTHER_ERR_FUTURE_TOLERANCE_INVALID: i32 = 17;
pub const LT_SMOOTHER_ERR_TARGET_INVALID: i32 = 18;
pub const LT_SMOOTHER_ERR_TARGET_OUT_OF_ORDER: i32 = 19;
pub const LT_SMOOTHER_ERR_FEEDBACK_INVALID: i32 = 20;
pub const LT_SMOOTHER_ERR_FEEDBACK_OUT_OF_ORDER: i32 = 21;
pub const LT_SMOOTHER_ERR_APPLIED_INVALID: i32 = 22;
pub const LT_SMOOTHER_ERR_APPLIED_OUT_OF_ORDER: i32 = 23;
pub const LT_SMOOTHER_ERR_APPLIED_OUT_OF_BOUNDS: i32 = 24;

pub const LT_SMOOTHER_REASON_NOT_STARTED: i32 = 0;
pub const LT_SMOOTHER_REASON_NOT_CONFIGURED: i32 = 1;
pub const LT_SMOOTHER_REASON_TIME_INVALID: i32 = 2;
pub const LT_SMOOTHER_REASON_TARGET_MISSING: i32 = 3;
pub const LT_SMOOTHER_REASON_TARGET_TIMESTAMP_FUTURE: i32 = 4;
pub const LT_SMOOTHER_REASON_TARGET_TIMEOUT: i32 = 5;
pub const LT_SMOOTHER_REASON_FEEDBACK_MISSING: i32 = 6;
pub const LT_SMOOTHER_REASON_FEEDBACK_TIMESTAMP_FUTURE: i32 = 7;
pub const LT_SMOOTHER_REASON_FEEDBACK_TIMEOUT: i32 = 8;
pub const LT_SMOOTHER_REASON_INITIALIZED: i32 = 9;
pub const LT_SMOOTHER_REASON_TIME_REVERSED: i32 = 10;
pub const LT_SMOOTHER_REASON_NO_TIME_ADVANCE: i32 = 11;
pub const LT_SMOOTHER_REASON_LIMITED: i32 = 12;
pub const LT_SMOOTHER_REASON_TARGET_REACHED: i32 = 13;
pub const LT_SMOOTHER_REASON_STOPPED: i32 = 14;

pub fn smoother_error_cstr(code: i32) -> &'static [u8] {
    match code {
        LT_SMOOTHER_ERR_OK => b"\0",
        LT_SMOOTHER_ERR_NOT_CONFIGURED => b"not_configured\0",
        LT_SMOOTHER_ERR_X_LIMITS_NONFINITE => b"x_limits_nonfinite\0",
        LT_SMOOTHER_ERR_X_LIMITS_MUST_CONTAIN_ZERO => b"x_limits_must_contain_zero\0",
        LT_SMOOTHER_ERR_X_RATE_LIMIT_NONPOSITIVE => b"x_rate_limit_nonpositive\0",
        LT_SMOOTHER_ERR_X_DEADBAND_INVALID => b"x_deadband_invalid\0",
        LT_SMOOTHER_ERR_Y_LIMITS_NONFINITE => b"y_limits_nonfinite\0",
        LT_SMOOTHER_ERR_Y_LIMITS_MUST_CONTAIN_ZERO => b"y_limits_must_contain_zero\0",
        LT_SMOOTHER_ERR_Y_RATE_LIMIT_NONPOSITIVE => b"y_rate_limit_nonpositive\0",
        LT_SMOOTHER_ERR_Y_DEADBAND_INVALID => b"y_deadband_invalid\0",
        LT_SMOOTHER_ERR_YAW_LIMITS_NONFINITE => b"yaw_limits_nonfinite\0",
        LT_SMOOTHER_ERR_YAW_LIMITS_MUST_CONTAIN_ZERO => b"yaw_limits_must_contain_zero\0",
        LT_SMOOTHER_ERR_YAW_RATE_LIMIT_NONPOSITIVE => b"yaw_rate_limit_nonpositive\0",
        LT_SMOOTHER_ERR_YAW_DEADBAND_INVALID => b"yaw_deadband_invalid\0",
        LT_SMOOTHER_ERR_TARGET_TIMEOUT_INVALID => b"target_timeout_invalid\0",
        LT_SMOOTHER_ERR_FEEDBACK_TIMEOUT_INVALID => b"feedback_timeout_invalid\0",
        LT_SMOOTHER_ERR_MAX_STEP_INVALID => b"max_step_invalid\0",
        LT_SMOOTHER_ERR_FUTURE_TOLERANCE_INVALID => b"future_tolerance_invalid\0",
        LT_SMOOTHER_ERR_TARGET_INVALID => b"target_invalid\0",
        LT_SMOOTHER_ERR_TARGET_OUT_OF_ORDER => b"target_out_of_order\0",
        LT_SMOOTHER_ERR_FEEDBACK_INVALID => b"feedback_invalid\0",
        LT_SMOOTHER_ERR_FEEDBACK_OUT_OF_ORDER => b"feedback_out_of_order\0",
        LT_SMOOTHER_ERR_APPLIED_INVALID => b"applied_invalid\0",
        LT_SMOOTHER_ERR_APPLIED_OUT_OF_ORDER => b"applied_out_of_order\0",
        LT_SMOOTHER_ERR_APPLIED_OUT_OF_BOUNDS => b"applied_out_of_bounds\0",
        _ => b"unknown_error\0",
    }
}

pub fn smoother_reason_cstr(code: i32) -> &'static [u8] {
    match code {
        LT_SMOOTHER_REASON_NOT_STARTED => b"not_started\0",
        LT_SMOOTHER_REASON_NOT_CONFIGURED => b"not_configured\0",
        LT_SMOOTHER_REASON_TIME_INVALID => b"time_invalid\0",
        LT_SMOOTHER_REASON_TARGET_MISSING => b"target_missing\0",
        LT_SMOOTHER_REASON_TARGET_TIMESTAMP_FUTURE => b"target_timestamp_future\0",
        LT_SMOOTHER_REASON_TARGET_TIMEOUT => b"target_timeout\0",
        LT_SMOOTHER_REASON_FEEDBACK_MISSING => b"feedback_missing\0",
        LT_SMOOTHER_REASON_FEEDBACK_TIMESTAMP_FUTURE => b"feedback_timestamp_future\0",
        LT_SMOOTHER_REASON_FEEDBACK_TIMEOUT => b"feedback_timeout\0",
        LT_SMOOTHER_REASON_INITIALIZED => b"initialized\0",
        LT_SMOOTHER_REASON_TIME_REVERSED => b"time_reversed\0",
        LT_SMOOTHER_REASON_NO_TIME_ADVANCE => b"no_time_advance\0",
        LT_SMOOTHER_REASON_LIMITED => b"limited\0",
        LT_SMOOTHER_REASON_TARGET_REACHED => b"target_reached\0",
        LT_SMOOTHER_REASON_STOPPED => b"stopped\0",
        _ => b"unknown_reason\0",
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtNavAxisLimits {
    pub minimum: f64,
    pub maximum: f64,
    pub acceleration: f64,
    pub deceleration: f64,
    pub deadband: f64,
}

impl Default for LtNavAxisLimits {
    fn default() -> Self {
        Self {
            minimum: -1.0,
            maximum: 1.0,
            acceleration: 2.0,
            deceleration: 2.0,
            deadband: 0.0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtNavSmootherConfig {
    pub x: LtNavAxisLimits,
    pub y: LtNavAxisLimits,
    pub yaw: LtNavAxisLimits,
    pub feedback_mode: i32,
    pub scale_velocities: u8,
    pub target_timeout_s: f64,
    pub feedback_timeout_s: f64,
    pub max_step_s: f64,
    pub future_tolerance_s: f64,
}

impl Default for LtNavSmootherConfig {
    fn default() -> Self {
        Self {
            x: LtNavAxisLimits::default(),
            y: LtNavAxisLimits::default(),
            yaw: LtNavAxisLimits::default(),
            feedback_mode: LT_NAV_FEEDBACK_OPEN_LOOP,
            scale_velocities: 0,
            target_timeout_s: 0.5,
            feedback_timeout_s: 0.2,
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
    pub feedback: LtNavTwist,
    pub feedback_stamp_s: f64,
    pub last_output: LtNavTwist,
    pub last_step_s: f64,
    pub configured: u8,
    pub has_target: u8,
    pub has_feedback: u8,
    pub has_last_step: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtNavSmootherOutput {
    pub command: LtNavTwist,
    pub reason_code: i32,
    pub valid: u8,
    pub limited: u8,
    pub timed_out: u8,
    pub feedback_used: u8,
    pub dt_clamped: u8,
}

#[inline]
fn validate_axis(limits: &LtNavAxisLimits, base_err: i32) -> i32 {
    if !limits.minimum.is_finite()
        || !limits.maximum.is_finite()
        || !limits.acceleration.is_finite()
        || !limits.deceleration.is_finite()
        || !limits.deadband.is_finite()
    {
        return base_err;
    }
    if limits.minimum > 0.0 || limits.maximum < 0.0 || limits.minimum > limits.maximum {
        return base_err + 1;
    }
    if limits.acceleration <= 0.0 || limits.deceleration <= 0.0 {
        return base_err + 2;
    }
    let magnitude = limits.minimum.abs().max(limits.maximum.abs());
    if limits.deadband < 0.0 || limits.deadband > magnitude {
        return base_err + 3;
    }
    LT_SMOOTHER_ERR_OK
}

#[inline(always)]
fn clamp_axis(value: f64, limits: &LtNavAxisLimits) -> f64 {
    value.clamp(limits.minimum, limits.maximum)
}

#[inline(always)]
fn apply_deadband(value: f64, limits: &LtNavAxisLimits) -> f64 {
    if value.abs() < limits.deadband {
        0.0
    } else {
        value
    }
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

#[inline(always)]
fn different(a: f64, b: f64) -> bool {
    (a - b).abs() > SMOOTHER_EPSILON
}

impl LtNavSmootherState {
    pub fn reset(&mut self) {
        self.target = LtNavTwist::default();
        self.target_stamp_s = 0.0;
        self.has_target = 0;
        self.feedback = LtNavTwist::default();
        self.feedback_stamp_s = 0.0;
        self.has_feedback = 0;
        self.last_output = LtNavTwist::default();
        self.last_step_s = 0.0;
        self.has_last_step = 0;
    }

    pub fn configure(&mut self, config: &LtNavSmootherConfig) -> i32 {
        let rc = validate_axis(&config.x, LT_SMOOTHER_ERR_X_LIMITS_NONFINITE);
        if rc != LT_SMOOTHER_ERR_OK {
            return rc;
        }
        let rc = validate_axis(&config.y, LT_SMOOTHER_ERR_Y_LIMITS_NONFINITE);
        if rc != LT_SMOOTHER_ERR_OK {
            return rc;
        }
        let rc = validate_axis(&config.yaw, LT_SMOOTHER_ERR_YAW_LIMITS_NONFINITE);
        if rc != LT_SMOOTHER_ERR_OK {
            return rc;
        }
        if !config.target_timeout_s.is_finite() || config.target_timeout_s <= 0.0 {
            return LT_SMOOTHER_ERR_TARGET_TIMEOUT_INVALID;
        }
        if !config.feedback_timeout_s.is_finite() || config.feedback_timeout_s <= 0.0 {
            return LT_SMOOTHER_ERR_FEEDBACK_TIMEOUT_INVALID;
        }
        if !config.max_step_s.is_finite() || config.max_step_s <= 0.0 {
            return LT_SMOOTHER_ERR_MAX_STEP_INVALID;
        }
        if !config.future_tolerance_s.is_finite() || config.future_tolerance_s < 0.0 {
            return LT_SMOOTHER_ERR_FUTURE_TOLERANCE_INVALID;
        }
        self.config = *config;
        self.configured = 1;
        self.reset();
        LT_SMOOTHER_ERR_OK
    }

    pub fn set_target(&mut self, target: LtNavTwist, timestamp_s: f64) -> i32 {
        if self.configured == 0 {
            return LT_SMOOTHER_ERR_NOT_CONFIGURED;
        }
        if !finite_twist(target) || !timestamp_s.is_finite() || timestamp_s < 0.0 {
            return LT_SMOOTHER_ERR_TARGET_INVALID;
        }
        if self.has_target != 0 && timestamp_s < self.target_stamp_s {
            return LT_SMOOTHER_ERR_TARGET_OUT_OF_ORDER;
        }
        self.target = target;
        self.target_stamp_s = timestamp_s;
        self.has_target = 1;
        LT_SMOOTHER_ERR_OK
    }

    pub fn set_feedback(&mut self, velocity: LtNavTwist, timestamp_s: f64) -> i32 {
        if self.configured == 0 {
            return LT_SMOOTHER_ERR_NOT_CONFIGURED;
        }
        if !finite_twist(velocity) || !timestamp_s.is_finite() || timestamp_s < 0.0 {
            return LT_SMOOTHER_ERR_FEEDBACK_INVALID;
        }
        if self.has_feedback != 0 && timestamp_s < self.feedback_stamp_s {
            return LT_SMOOTHER_ERR_FEEDBACK_OUT_OF_ORDER;
        }
        self.feedback = velocity;
        self.feedback_stamp_s = timestamp_s;
        self.has_feedback = 1;
        LT_SMOOTHER_ERR_OK
    }

    pub fn commit_applied(&mut self, applied: LtNavTwist, timestamp_s: f64) -> i32 {
        if self.configured == 0 {
            return LT_SMOOTHER_ERR_NOT_CONFIGURED;
        }
        if !finite_twist(applied) || !timestamp_s.is_finite() || timestamp_s < 0.0 {
            return LT_SMOOTHER_ERR_APPLIED_INVALID;
        }
        if self.has_last_step != 0 && timestamp_s < self.last_step_s {
            return LT_SMOOTHER_ERR_APPLIED_OUT_OF_ORDER;
        }
        if applied.vx < self.config.x.minimum
            || applied.vx > self.config.x.maximum
            || applied.vy < self.config.y.minimum
            || applied.vy > self.config.y.maximum
            || applied.wz < self.config.yaw.minimum
            || applied.wz > self.config.yaw.maximum
        {
            return LT_SMOOTHER_ERR_APPLIED_OUT_OF_BOUNDS;
        }
        self.last_output = applied;
        self.last_step_s = timestamp_s;
        self.has_last_step = 1;
        LT_SMOOTHER_ERR_OK
    }

    pub fn step(&mut self, now_s: f64) -> LtNavSmootherOutput {
        let mut out = LtNavSmootherOutput::default();
        if self.configured == 0 {
            out.reason_code = LT_SMOOTHER_REASON_NOT_CONFIGURED;
            return out;
        }
        if !now_s.is_finite() || now_s < 0.0 {
            self.reset();
            out.reason_code = LT_SMOOTHER_REASON_TIME_INVALID;
            return out;
        }
        if self.has_target == 0 {
            self.last_output = LtNavTwist::default();
            self.last_step_s = now_s;
            self.has_last_step = 1;
            out.valid = 1;
            out.timed_out = 1;
            out.reason_code = LT_SMOOTHER_REASON_TARGET_MISSING;
            return out;
        }

        let target_age_s = now_s - self.target_stamp_s;
        if target_age_s < -self.config.future_tolerance_s {
            self.reset();
            out.reason_code = LT_SMOOTHER_REASON_TARGET_TIMESTAMP_FUTURE;
            return out;
        }
        if target_age_s >= self.config.target_timeout_s {
            self.last_output = LtNavTwist::default();
            self.last_step_s = now_s;
            self.has_last_step = 1;
            out.valid = 1;
            out.timed_out = 1;
            out.reason_code = LT_SMOOTHER_REASON_TARGET_TIMEOUT;
            return out;
        }

        let mut base = self.last_output;
        if self.config.feedback_mode == LT_NAV_FEEDBACK_CLOSED_LOOP {
            if self.has_feedback == 0 {
                self.last_output = LtNavTwist::default();
                self.last_step_s = now_s;
                self.has_last_step = 1;
                out.timed_out = 1;
                out.reason_code = LT_SMOOTHER_REASON_FEEDBACK_MISSING;
                return out;
            }
            let feedback_age_s = now_s - self.feedback_stamp_s;
            if feedback_age_s < -self.config.future_tolerance_s {
                self.last_output = LtNavTwist::default();
                self.last_step_s = now_s;
                self.has_last_step = 1;
                out.timed_out = 1;
                out.reason_code = LT_SMOOTHER_REASON_FEEDBACK_TIMESTAMP_FUTURE;
                return out;
            }
            if feedback_age_s >= self.config.feedback_timeout_s {
                self.last_output = LtNavTwist::default();
                self.last_step_s = now_s;
                self.has_last_step = 1;
                out.timed_out = 1;
                out.reason_code = LT_SMOOTHER_REASON_FEEDBACK_TIMEOUT;
                return out;
            }
            base = self.feedback;
            out.feedback_used = 1;
        }

        base.vx = clamp_axis(base.vx, &self.config.x);
        base.vy = clamp_axis(base.vy, &self.config.y);
        base.wz = clamp_axis(base.wz, &self.config.yaw);

        if self.has_last_step == 0 {
            self.last_output = base;
            self.last_step_s = now_s;
            self.has_last_step = 1;
            out.command = LtNavTwist {
                vx: apply_deadband(base.vx, &self.config.x),
                vy: apply_deadband(base.vy, &self.config.y),
                wz: apply_deadband(base.wz, &self.config.yaw),
            };
            out.valid = 1;
            out.reason_code = LT_SMOOTHER_REASON_INITIALIZED;
            return out;
        }
        if now_s < self.last_step_s {
            self.reset();
            out.reason_code = LT_SMOOTHER_REASON_TIME_REVERSED;
            return out;
        }
        if now_s == self.last_step_s {
            out.command = LtNavTwist {
                vx: apply_deadband(self.last_output.vx, &self.config.x),
                vy: apply_deadband(self.last_output.vy, &self.config.y),
                wz: apply_deadband(self.last_output.wz, &self.config.yaw),
            };
            out.valid = 1;
            out.feedback_used = 0;
            out.reason_code = LT_SMOOTHER_REASON_NO_TIME_ADVANCE;
            return out;
        }

        let elapsed_s = now_s - self.last_step_s;
        out.dt_clamped = u8::from(elapsed_s > self.config.max_step_s);
        let dt = elapsed_s.min(self.config.max_step_s);
        let bounded_target = LtNavTwist {
            vx: clamp_axis(self.target.vx, &self.config.x),
            vy: clamp_axis(self.target.vy, &self.config.y),
            wz: clamp_axis(self.target.wz, &self.config.yaw),
        };
        let mut candidate = LtNavTwist {
            vx: limit_axis(base.vx, bounded_target.vx, &self.config.x, dt),
            vy: limit_axis(base.vy, bounded_target.vy, &self.config.y, dt),
            wz: limit_axis(base.wz, bounded_target.wz, &self.config.yaw, dt),
        };

        if self.config.scale_velocities != 0 {
            let current = [base.vx, base.vy, base.wz];
            let desired = [bounded_target.vx, bounded_target.vy, bounded_target.wz];
            let limited = [candidate.vx, candidate.vy, candidate.wz];
            let mut common_fraction = 1.0_f64;
            let mut has_motion = false;
            for i in 0..3 {
                let req_delta = desired[i] - current[i];
                if req_delta.abs() <= SMOOTHER_EPSILON {
                    continue;
                }
                has_motion = true;
                let frac = ((limited[i] - current[i]) / req_delta).abs();
                common_fraction = common_fraction.min(frac.clamp(0.0, 1.0));
            }
            if has_motion {
                candidate.vx = base.vx + common_fraction * (bounded_target.vx - base.vx);
                candidate.vy = base.vy + common_fraction * (bounded_target.vy - base.vy);
                candidate.wz = base.wz + common_fraction * (bounded_target.wz - base.wz);
            }
        }

        candidate.vx = clamp_axis(candidate.vx, &self.config.x);
        candidate.vy = clamp_axis(candidate.vy, &self.config.y);
        candidate.wz = clamp_axis(candidate.wz, &self.config.yaw);

        out.command = LtNavTwist {
            vx: apply_deadband(candidate.vx, &self.config.x),
            vy: apply_deadband(candidate.vy, &self.config.y),
            wz: apply_deadband(candidate.wz, &self.config.yaw),
        };
        out.valid = 1;
        let is_limited = different(out.command.vx, self.target.vx)
            || different(out.command.vy, self.target.vy)
            || different(out.command.wz, self.target.wz);
        out.limited = u8::from(is_limited);
        out.reason_code = if is_limited {
            LT_SMOOTHER_REASON_LIMITED
        } else {
            LT_SMOOTHER_REASON_TARGET_REACHED
        };

        self.last_output = candidate;
        self.last_step_s = now_s;
        out
    }

    pub fn stop(&mut self, now_s: f64) -> LtNavSmootherOutput {
        self.reset();
        let valid_time = now_s.is_finite() && now_s >= 0.0;
        if valid_time {
            self.last_step_s = now_s;
            self.has_last_step = 1;
        }
        LtNavSmootherOutput {
            command: LtNavTwist::default(),
            reason_code: LT_SMOOTHER_REASON_STOPPED,
            valid: u8::from(valid_time),
            limited: 0,
            timed_out: 0,
            feedback_used: 0,
            dt_clamped: 0,
        }
    }
}

// ============================================================================
// SCAN Closed-Loop B-Spline Path Follower
// ============================================================================

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtNavFollowerParams {
    pub time_forward: f64,
    pub heading_error_threshold: f64,
    pub position_gain: f64,
    pub yaw_gain: f64,
    pub max_linear_speed: f64,
    pub max_vx: f64,
    pub max_vy: f64,
    pub max_yaw_rate: f64,
    pub finish_distance: f64,
}

impl Default for LtNavFollowerParams {
    fn default() -> Self {
        Self {
            time_forward: 0.8,
            heading_error_threshold: 0.8,
            position_gain: 0.8,
            yaw_gain: 1.5,
            max_linear_speed: 1.0,
            max_vx: 1.0,
            max_vy: 1.0,
            max_yaw_rate: 0.8,
            finish_distance: 0.15,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtNavFollowerState {
    pub pos_x: f64,
    pub pos_y: f64,
    pub pos_z: f64,
    pub yaw: f64,
    pub now_s: f64,
    pub desired_heading: f64,
    pub desired_yaw_rate: f64,
    pub has_desired_heading: u8,
    pub has_desired_yaw_rate: u8,
    pub safety_stop: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtNavFollowerTracking {
    pub trajectory_id: i64,
    pub execution_time_s: f64,
    pub duration_s: f64,
    pub position_error_m: f64,
    pub heading_error_rad: f64,
    pub end_distance_m: f64,
    pub speed_limit_mps: f64,
    pub sample_time_s: f64,
    pub active: u8,
    pub execution_frozen: u8,
    pub finished: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtNavFollowerOutput {
    pub cmd: LtNavTwist,
    pub direction_error: f64,
    pub end_distance: f64,
    pub tracking: LtNavFollowerTracking,
    pub can_accelerate: u8,
    pub execution_frozen: u8,
    pub finished: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtNavFollowerDiagnostics {
    pub linear_speed: f64,
    pub tracking: LtNavFollowerTracking,
    pub active: u8,
    pub forward: u8,
}

#[derive(Clone, Debug, Default)]
struct OwnedBspline3D {
    controls: Vec<f64>,
    cols: usize,
    degree: usize,
    last_knot: usize,
    knots: Vec<f64>,
    uniform_step: f64,
    uniform_knots: bool,
}

impl OwnedBspline3D {
    fn new(controls: Vec<f64>, cols: usize, degree: usize, knots: Vec<f64>) -> Self {
        let last_knot = cols + degree;
        let mut uniform_knots = false;
        let mut uniform_step = 0.0;
        if knots.len() >= 2 && last_knot >= 2 * degree && knots.len() > last_knot {
            let step = knots[1] - knots[0];
            if step.is_finite() && step > 0.0 {
                let tol = 1e-12 * step.max(1.0);
                let mut is_uniform = true;
                for w in knots.windows(2).skip(1) {
                    if ((w[1] - w[0]) - step).abs() > tol {
                        is_uniform = false;
                        break;
                    }
                }
                if is_uniform {
                    uniform_step = step;
                    uniform_knots = true;
                }
            }
        }
        Self {
            controls,
            cols,
            degree,
            last_knot,
            knots,
            uniform_step,
            uniform_knots,
        }
    }

    #[inline]
    fn eval_t(&self, time: f64) -> [f64; 3] {
        evaluate_de_boor_3d(
            &self.controls,
            self.cols,
            self.degree,
            self.last_knot,
            &self.knots,
            self.uniform_knots,
            self.uniform_step,
            time + self.knots[self.degree],
        )
    }

    fn derivative(&self) -> Self {
        let out_cols = self.cols - 1;
        let mut deriv_ctrl = vec![0.0_f64; 3 * out_cols];
        derivative_control_points(
            &self.controls,
            3,
            self.cols,
            self.degree,
            &self.knots,
            &mut deriv_ctrl,
        );
        let deriv_knots = self.knots[1..self.knots.len() - 1].to_vec();
        Self::new(deriv_ctrl, out_cols, self.degree - 1, deriv_knots)
    }
}

#[inline]
fn normalize_angle_loop(mut angle: f64) -> f64 {
    while angle > PI {
        angle -= 2.0 * PI;
    }
    while angle < -PI {
        angle += 2.0 * PI;
    }
    angle
}

#[inline]
fn clamp_norm_2d(vx: f64, vy: f64, max_norm: f64) -> (f64, f64) {
    let norm = vx.hypot(vy);
    if norm <= max_norm || norm < 1e-6 {
        (vx, vy)
    } else {
        (vx / norm * max_norm, vy / norm * max_norm)
    }
}

#[derive(Default)]
pub struct SplineFollower {
    has_trajectory: bool,
    trajectory_id: i64,
    pos_spline: OwnedBspline3D,
    vel_spline: OwnedBspline3D,
    acc_spline: OwnedBspline3D,
    has_acceleration: bool,
    endpoint: [f64; 3],
    duration_s: f64,
    execution_time_s: f64,
    last_update_time_s: f64,
    last_command: LtNavTwist,
    tracking: LtNavFollowerTracking,
}

impl SplineFollower {
    pub fn reset(&mut self) {
        self.has_trajectory = false;
        self.trajectory_id = 0;
        self.pos_spline = OwnedBspline3D::default();
        self.vel_spline = OwnedBspline3D::default();
        self.acc_spline = OwnedBspline3D::default();
        self.has_acceleration = false;
        self.endpoint = [0.0; 3];
        self.duration_s = 0.0;
        self.execution_time_s = 0.0;
        self.last_update_time_s = 0.0;
        self.last_command = LtNavTwist::default();
        self.tracking = LtNavFollowerTracking::default();
    }

    pub fn stop_linear(&mut self) {
        self.last_command = LtNavTwist::default();
        self.tracking.execution_frozen = 1;
    }

    #[inline]
    pub fn has_trajectory(&self) -> bool {
        self.has_trajectory
    }

    #[inline]
    pub fn trajectory_id(&self) -> i64 {
        self.trajectory_id
    }

    pub fn set_trajectory(
        &mut self,
        controls_xyz: &[f64],
        cols: usize,
        knots: &[f64],
        order: i32,
        trajectory_id: i64,
        start_time_s: f64,
        now_s: f64,
    ) -> bool {
        if order < 1 {
            self.reset_controller_only();
            return false;
        }
        let degree = order as usize;
        if cols <= degree
            || controls_xyz.len() != 3 * cols
            || knots.len() != cols + degree + 1
            || !controls_xyz.iter().all(|v| v.is_finite())
            || !knots.iter().all(|v| v.is_finite())
            || !now_s.is_finite()
            || !start_time_s.is_finite()
        {
            self.reset_controller_only();
            return false;
        }

        let pos = OwnedBspline3D::new(controls_xyz.to_vec(), cols, degree, knots.to_vec());
        let duration = pos.knots[pos.last_knot - pos.degree] - pos.knots[pos.degree];
        if !duration.is_finite() || duration <= 0.0 {
            self.reset_controller_only();
            return false;
        }
        let vel = pos.derivative();
        let has_acc = degree >= 2;
        let acc = if has_acc {
            vel.derivative()
        } else {
            OwnedBspline3D::default()
        };
        let endpoint = pos.eval_t(duration);

        self.pos_spline = pos;
        self.vel_spline = vel;
        self.acc_spline = acc;
        self.has_acceleration = has_acc;
        self.endpoint = endpoint;
        self.duration_s = duration;
        self.trajectory_id = trajectory_id;
        self.execution_time_s = (now_s - start_time_s).clamp(0.0, duration);
        self.last_update_time_s = now_s;
        self.has_trajectory = true;
        true
    }

    fn reset_controller_only(&mut self) {
        self.has_trajectory = false;
        self.trajectory_id = 0;
        self.pos_spline = OwnedBspline3D::default();
        self.vel_spline = OwnedBspline3D::default();
        self.acc_spline = OwnedBspline3D::default();
        self.has_acceleration = false;
        self.endpoint = [0.0; 3];
        self.duration_s = 0.0;
        self.execution_time_s = 0.0;
        self.last_update_time_s = 0.0;
    }

    fn desired_yaw(&self, time: f64, current_yaw: f64, time_forward: f64) -> f64 {
        let dir = heading_direction_3d(
            &self.pos_spline.controls,
            self.pos_spline.cols,
            self.pos_spline.degree,
            self.pos_spline.last_knot,
            &self.pos_spline.knots,
            self.pos_spline.uniform_knots,
            self.pos_spline.uniform_step,
            &self.vel_spline.controls,
            self.vel_spline.cols,
            self.vel_spline.degree,
            self.vel_spline.last_knot,
            &self.vel_spline.knots,
            self.vel_spline.uniform_knots,
            self.vel_spline.uniform_step,
            time,
            time_forward,
        );
        if dir[0] * dir[0] + dir[1] * dir[1] == 0.0 {
            current_yaw
        } else {
            dir[1].atan2(dir[0])
        }
    }

    pub fn step(
        &mut self,
        state: &LtNavFollowerState,
        params: &LtNavFollowerParams,
    ) -> LtNavFollowerOutput {
        let mut out = LtNavFollowerOutput::default();
        if !self.has_trajectory
            || !state.pos_x.is_finite()
            || !state.pos_y.is_finite()
            || !state.pos_z.is_finite()
            || !state.yaw.is_finite()
            || !state.now_s.is_finite()
            || (state.has_desired_heading != 0 && !state.desired_heading.is_finite())
            || (state.has_desired_yaw_rate != 0 && !state.desired_yaw_rate.is_finite())
        {
            return out;
        }

        let dt = (state.now_s - self.last_update_time_s).max(0.0);
        let eval_t = self.execution_time_s.min(self.duration_s);
        let mut desired_pos = self.pos_spline.eval_t(eval_t);
        let mut desired_vel = self.vel_spline.eval_t(eval_t);

        let desired_heading = if state.has_desired_heading != 0 {
            state.desired_heading
        } else if state.has_desired_yaw_rate != 0 {
            state.yaw
        } else {
            self.desired_yaw(eval_t, state.yaw, params.time_forward.max(0.0))
        };
        let yaw_error = if state.has_desired_yaw_rate != 0 {
            0.0
        } else {
            normalize_angle_loop(desired_heading - state.yaw)
        };
        let yaw_limit = FOLLOWER_MAX_YAW_RATE_LIMIT.min(params.max_yaw_rate.max(0.0));
        let aligning = state.has_desired_yaw_rate == 0
            && yaw_error.abs() > params.heading_error_threshold.max(0.0);
        let mut yaw_ff = 0.0_f64;
        if self.has_acceleration
            && params.time_forward <= 0.0
            && state.has_desired_heading == 0
            && state.has_desired_yaw_rate == 0
            && !aligning
            && desired_vel[0].hypot(desired_vel[1]) > 0.03
        {
            let acc = self.acc_spline.eval_t(eval_t);
            let v_sq = desired_vel[0] * desired_vel[0] + desired_vel[1] * desired_vel[1];
            yaw_ff = (desired_vel[0] * acc[1] - desired_vel[1] * acc[0]) / v_sq;
        }
        let raw_wz = if state.has_desired_yaw_rate != 0 {
            state.desired_yaw_rate
        } else {
            params.yaw_gain.max(0.0) * yaw_error + yaw_ff
        };
        let yaw_cmd = raw_wz.clamp(-yaw_limit, yaw_limit);

        let mut pos_err_m = (desired_pos[0] - state.pos_x).hypot(desired_pos[1] - state.pos_y);
        let end_dist = (self.endpoint[0] - state.pos_x).hypot(self.endpoint[1] - state.pos_y);

        let mut cmd = LtNavTwist::default();
        let mut execution_frozen = false;
        let mut finished = false;
        if aligning {
            cmd.wz = yaw_cmd;
            execution_frozen = true;
            self.last_update_time_s = state.now_s;
        } else {
            self.execution_time_s = self.duration_s.min(self.execution_time_s + dt);
            self.last_update_time_s = state.now_s;

            desired_pos = self.pos_spline.eval_t(self.execution_time_s);
            desired_vel = self.vel_spline.eval_t(self.execution_time_s);

            let err_x = desired_pos[0] - state.pos_x;
            let err_y = desired_pos[1] - state.pos_y;
            pos_err_m = err_x.hypot(err_y);
            let pg = params.position_gain.max(0.0);
            let (wx, wy) = clamp_norm_2d(
                desired_vel[0] + pg * err_x,
                desired_vel[1] + pg * err_y,
                params.max_linear_speed.max(0.0),
            );
            let c = state.yaw.cos();
            let s = state.yaw.sin();
            let body_vx = c * wx + s * wy;
            let body_vy = -s * wx + c * wy;
            let max_vx = params.max_vx.max(0.0);
            let max_vy = params.max_vy.max(0.0);
            cmd.vx = body_vx.clamp(-max_vx, max_vx);
            cmd.vy = body_vy.clamp(-max_vy, max_vy);
            cmd.wz = yaw_cmd;

            if self.execution_time_s >= self.duration_s
                && pos_err_m < params.finish_distance.max(0.0)
            {
                cmd = LtNavTwist::default();
                finished = true;
            }
        }

        if state.safety_stop >= 1 {
            cmd.vx = 0.0;
            cmd.vy = 0.0;
            execution_frozen = true;
            if state.safety_stop >= 2 {
                cmd.wz = 0.0;
            }
        }

        let tracking = LtNavFollowerTracking {
            trajectory_id: self.trajectory_id,
            execution_time_s: self.execution_time_s,
            duration_s: self.duration_s,
            position_error_m: pos_err_m,
            heading_error_rad: yaw_error,
            end_distance_m: end_dist,
            speed_limit_mps: params.max_linear_speed,
            sample_time_s: state.now_s,
            active: u8::from(self.has_trajectory),
            execution_frozen: u8::from(execution_frozen),
            finished: u8::from(finished),
        };
        self.last_command = cmd;
        self.tracking = tracking;

        out.cmd = cmd;
        out.direction_error = yaw_error;
        out.end_distance = end_dist;
        out.tracking = tracking;
        out.execution_frozen = u8::from(execution_frozen);
        out.finished = u8::from(finished);
        out.can_accelerate = u8::from(linear_speed(cmd) > FOLLOWER_SPEED_EPSILON);
        out
    }

    pub fn diagnostics(&self) -> LtNavFollowerDiagnostics {
        LtNavFollowerDiagnostics {
            linear_speed: linear_speed(self.last_command),
            tracking: self.tracking,
            active: u8::from(self.has_trajectory),
            forward: u8::from(self.last_command.vx >= 0.0),
        }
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
pub const LT_SAFETY_REASON_ZERO: i32 = 7;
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
        LT_SAFETY_REASON_ZERO => b"zero\0",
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
    pub obstacle_distance_m: f64,
    pub traversability_cost: f64,
    pub reason_code: i32,
    pub should_publish: u8,
    pub stopped: u8,
    pub slowed: u8,
    pub limited: u8,
}

impl Default for LtNavCmdSafetyDecision {
    fn default() -> Self {
        Self {
            cmd: LtNavTwist::default(),
            obstacle_distance_m: -1.0,
            traversability_cost: -1.0,
            reason_code: LT_SAFETY_REASON_IDLE,
            should_publish: 0,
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
    if !raw_request.vx.is_finite()
        || !raw_request.vy.is_finite()
        || !raw_request.wz.is_finite()
    {
        return LtNavCmdSafetyDecision {
            should_publish: 1,
            limited: 1,
            stopped: 1,
            reason_code: LT_SAFETY_REASON_CMD_BLOCKED,
            cmd: LtNavTwist::default(),
            ..LtNavCmdSafetyDecision::default()
        };
    }
    let mut decision = LtNavCmdSafetyDecision {
        should_publish: 1,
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
        || (params.is_autonomy != 0 && params.operator_takeover == 0)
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
    let step_scale = proj_dist / escape_speed;
    let end_x = input.pose_pos[0] + world_vx * step_scale;
    let end_y = input.pose_pos[1] + world_vy * step_scale;
    let pitched = pose_pitch.abs() > 0.08;
    let end_z = if pitched && support_height_m.is_finite() && support_height_m > 0.05 {
        let max_dz = (proj_dist * 0.78 + 0.08).min(0.28);
        grid.follow_surface_z(end_x, end_y, input.pose_pos[2], support_height_m, max_dz)
    } else {
        input.pose_pos[2]
    };
    let projected_end = [end_x, end_y, end_z];
    let departure_ok = if pitched {
        let z_half_delta = grid.cylinder_offset() * pose_pitch.sin();
        grid.boundary_departure_free_pitched(input.pose_pos, input.pose_yaw, pose_pitch, projected_end)
            && grid.cylinder_occupancy_pitched(projected_end, input.pose_yaw, c, s, z_half_delta)
                == 0
    } else {
        grid.boundary_departure_free(input.pose_pos, input.pose_yaw, projected_end)
            && grid.cylinder_occupancy(projected_end, input.pose_yaw) == 0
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

/// Pitch-aware final-control safety evaluation; when `|pose_pitch| <= 0.08` rad,
/// executes the identical zero-overhead flat path.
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
    let eff_pitch = if pose_pitch.is_finite() {
        pose_pitch
    } else {
        0.0
    };
    let pitched = eff_pitch.abs() > 0.08;
    const MEASURED_SWAY_LINEAR_MPS: f64 = 0.06;
    const MEASURED_SWAY_YAW_RPS: f64 = 0.12;
    let measured_non_finite = input.measured_velocity_valid != 0
        && (!input.measured.vx.is_finite()
            || !input.measured.vy.is_finite()
            || !input.measured.wz.is_finite());
    let measured_moving = linear_speed(input.measured) > MEASURED_SWAY_LINEAR_MPS
        || input.measured.wz.abs() > MEASURED_SWAY_YAW_RPS;
    let pose_occ = if input.has_pose == 0 {
        1
    } else if pitched {
        let (sy, cy) = input.pose_yaw.sin_cos();
        g.cylinder_occupancy_pitched(
            input.pose_pos,
            input.pose_yaw,
            cy,
            sy,
            g.cylinder_offset() * eff_pitch.sin(),
        )
    } else {
        g.cylinder_occupancy(input.pose_pos, input.pose_yaw)
    };
    let measured_blocked = input.has_pose == 0
        || pose_occ != 0
        || measured_non_finite
        || (input.measured_velocity_valid != 0
            && measured_moving
            && (if pitched {
                g.braking_occupancy_pitched(
                    input.pose_pos,
                    input.pose_yaw,
                    eff_pitch,
                    support_height_m,
                    input.measured.vx,
                    input.measured.vy,
                    input.measured.wz,
                    reaction,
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
                    reaction,
                    deceleration,
                    input.yaw_decel,
                )
            }) != 0);
    let braking_scale = if measured_blocked {
        0.0
    } else if pitched {
        g.braking_scale_pitched(
            input.pose_pos,
            input.pose_yaw,
            eff_pitch,
            support_height_m,
            decision.cmd.vx,
            decision.cmd.vy,
            decision.cmd.wz,
            reaction,
            deceleration,
            input.yaw_decel,
        )
    } else {
        g.braking_scale(
            input.pose_pos,
            input.pose_yaw,
            decision.cmd.vx,
            decision.cmd.vy,
            decision.cmd.wz,
            reaction,
            deceleration,
            input.yaw_decel,
        )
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
        if decision.cmd.wz.abs() > 0.05 {
            let turn_scale = if pitched {
                g.braking_scale_pitched(
                    input.pose_pos,
                    input.pose_yaw,
                    eff_pitch,
                    support_height_m,
                    0.0,
                    0.0,
                    decision.cmd.wz,
                    reaction,
                    deceleration,
                    input.yaw_decel,
                )
            } else {
                g.braking_scale(
                    input.pose_pos,
                    input.pose_yaw,
                    0.0,
                    0.0,
                    decision.cmd.wz,
                    reaction,
                    deceleration,
                    input.yaw_decel,
                )
            };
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

pub fn clamp_direct_yaw(
    shaped_wz: f64,
    candidate_raw: LtNavTwist,
    direct_yaw_accel_rad_s2: f64,
    applied_yaw_rate: f64,
    has_applied_stamp: bool,
    applied_yaw_stamp_s: f64,
    now_s: f64,
    nominal_dt_s: f64,
) -> (f64, bool) {
    if direct_yaw_accel_rad_s2 <= 0.0
        || linear_speed(candidate_raw) > 1e-6
        || candidate_raw.wz.abs() <= 1e-6
    {
        return (shaped_wz, false);
    }
    let mut dt = if has_applied_stamp {
        now_s - applied_yaw_stamp_s
    } else {
        nominal_dt_s
    };
    if !dt.is_finite() || !(0.0..=DIRECT_YAW_MAX_GAP_S).contains(&dt) {
        dt = 0.0;
    }
    let step = direct_yaw_accel_rad_s2 * dt;
    let clamped = shaped_wz.clamp(applied_yaw_rate - step, applied_yaw_rate + step);
    (clamped, clamped != shaped_wz)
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
                deadband: 0.0,
            },
            y: LtNavAxisLimits {
                minimum: -0.5,
                maximum: 0.5,
                acceleration: 2.0,
                deceleration: 2.0,
                deadband: 0.0,
            },
            yaw: LtNavAxisLimits {
                minimum: -1.5,
                maximum: 1.5,
                acceleration: 2.0,
                deceleration: 3.0,
                deadband: 0.0,
            },
            feedback_mode: LT_NAV_FEEDBACK_OPEN_LOOP,
            scale_velocities: 0,
            target_timeout_s: 0.5,
            feedback_timeout_s: 0.2,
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

    // Tracks a straight spline and reports completion at its end.
    #[test]
    fn follower_spline() {
        let mut f = SplineFollower::default();
        // Degree 1 spline from (0,0,0) to (1,0,0) over interval 1.0: knots [-1, 0, 1, 2].
        let ctrl = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0];
        let knots = [-1.0, 0.0, 1.0, 2.0];
        assert!(f.set_trajectory(&ctrl, 2, &knots, 1, 42, 1.0, 1.0));
        let params = LtNavFollowerParams {
            heading_error_threshold: 2.0,
            position_gain: 0.8,
            ..LtNavFollowerParams::default()
        };
        let st0 = LtNavFollowerState {
            now_s: 1.0,
            ..LtNavFollowerState::default()
        };
        let o0 = f.step(&st0, &params);
        assert_eq!(o0.finished, 0);
        assert!((o0.cmd.vx - 1.0).abs() < 1e-9);
        assert_eq!(o0.tracking.trajectory_id, 42);

        let st_end = LtNavFollowerState {
            pos_x: 1.0,
            now_s: 2.1,
            ..LtNavFollowerState::default()
        };
        let o1 = f.step(&st_end, &params);
        assert_eq!(o1.finished, 1);
        assert_eq!(o1.cmd.vx, 0.0);
        assert_eq!(o1.cmd.wz, 0.0);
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
        assert_eq!(d_nan.should_publish, 1);
        assert_eq!(d_nan.reason_code, LT_SAFETY_REASON_CMD_BLOCKED);
        assert_eq!(d_nan.cmd.vx, 0.0);
        assert_eq!(d_nan.cmd.vy, 0.0);
        assert_eq!(d_nan.cmd.wz, 0.0);
    }

    // Pure-yaw recovery commands brake against dynamic obstacle predictions.
    #[test]
    fn recovery_yaw_brakes_prediction() {
        use lingtu_nav_geom::scan_grid::{LtScanGridConfig, LtScanPrediction, ScanBitmaps, ScanGrid};

        let (sx, sy, sz, res) = (40, 40, 20, 0.05);
        let bytes = ((sx * sy * sz) as usize + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let pred = LtScanPrediction {
            start_x: 0.05,
            start_y: 0.55,
            end_x: 0.05,
            end_y: 0.45,
            radius: 0.45,
            min_z: 0.1,
            max_z: 1.0,
        };
        let cfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 0,
            configured_resolution: res,
            cylinder_offset: 0.23,
            cylinder_radius: 0.32,
            clearance_below: 0.25,
            clearance_above: 0.35,
            heading_align_threshold_rad: 0.8,
            max_departure_yaw_rate_rad_s: 1.0,
            heading_sweep_padding: 0.0,
            robot_yaw: 0.0,
            robot_pos: [0.0, 0.0, 0.5],
            prediction_age_s: 0.0,
            prediction_horizon_s: 1.0,
            size_x: sx,
            size_y: sy,
            size_z: sz,
            resolution: res,
            aabb_min: [-1.0, -1.0, 0.0],
            aabb_max: [1.0, 1.0, 1.0],
            grid_from_planning_translation: [0.0; 3],
            grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0,
            grid_from_planning_sin: 0.0,
            inflated_bits: inf.as_ptr(),
            inflated_bytes: inf.len(),
            measured_bits: meas.as_ptr(),
            measured_bytes: meas.len(),
            body_headings: std::ptr::null(),
            body_headings_count: 0,
            no_go_boxes: std::ptr::null(),
            no_go_count: 0,
            predictions: std::ptr::null(),
            prediction_count: 0,
        };
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), vec![pred], None, None);
        let view = grid.view(bits);

        let inp = LtNavFinalEvalInput {
            params: LtNavFinalSafetyParams {
                active_max_speed_mps: 0.8,
                teleop_cmd_max_age_s: 0.25,
                tick_hz: 20.0,
                smoother_x_decel: 2.0,
                smoother_y_decel: 2.0,
                is_autonomy: 1,
                has_route: 1,
                is_scan_backend: 1,
                check_obstacle: 1,
                teleop_local_planner: 1,
                ..LtNavFinalSafetyParams::default()
            },
            base_safety: LtNavCmdSafetyConfig {
                max_speed_mps: 0.8,
                max_yaw_rate: 0.8,
                min_motion_speed_mps: 0.03,
                max_vx_mps: 0.8,
                max_vy_mps: 0.4,
            },
            command: LtNavTwist {
                vx: 0.0,
                vy: 0.0,
                wz: 0.8,
            },
            pose_pos: [0.0, 0.0, 0.5],
            pose_yaw: 0.0,
            yaw_decel: 2.0,
            has_pose: 1,
            recovery_escaping: 1,
            ..LtNavFinalEvalInput::default()
        };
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
        use lingtu_nav_geom::scan_grid::{LtScanGridConfig, ScanBitmaps, ScanGrid};

        let (sx, sy, sz, res) = (40, 40, 20, 0.05);
        let bytes = ((sx * sy * sz) as usize + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        for iz in 2..16 {
            for iy in 12..28 {
                for ix in 25..34 {
                    let lin = ((iz * sy + iy) * sx + ix) as usize;
                    inf[lin >> 3] |= 1u8 << (lin & 7);
                }
                for ix in 31..34 {
                    // Measured wall starts at x = 0.55 m; robot at x = 0.075 has 0.005 m front clearance to x = 0.25 m inflated boundary.
                    let lin = ((iz * sy + iy) * sx + ix) as usize;
                    meas[lin >> 3] |= 1u8 << (lin & 7);
                }
            }
        }
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let cfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 0,
            configured_resolution: res,
            cylinder_offset: 0.17,
            cylinder_radius: 0.31,
            clearance_below: 0.25,
            clearance_above: 0.35,
            heading_align_threshold_rad: 0.8,
            max_departure_yaw_rate_rad_s: 1.0,
            heading_sweep_padding: 0.0,
            robot_yaw: 0.0,
            robot_pos: [0.075, 0.0, 0.5],
            prediction_age_s: 0.0,
            prediction_horizon_s: 0.0,
            size_x: sx,
            size_y: sy,
            size_z: sz,
            resolution: res,
            aabb_min: [-1.0, -1.0, 0.0],
            aabb_max: [1.0, 1.0, 1.0],
            grid_from_planning_translation: [0.0; 3],
            grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0,
            grid_from_planning_sin: 0.0,
            inflated_bits: inf.as_ptr(),
            inflated_bytes: inf.len(),
            measured_bits: meas.as_ptr(),
            measured_bytes: meas.len(),
            body_headings: std::ptr::null(),
            body_headings_count: 0,
            no_go_boxes: std::ptr::null(),
            no_go_count: 0,
            predictions: std::ptr::null(),
            prediction_count: 0,
        };
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), Vec::new(), None, None);
        let view = grid.view(bits);

        let mk_input = |command: LtNavTwist, measured: LtNavTwist| LtNavFinalEvalInput {
            params: LtNavFinalSafetyParams {
                active_max_speed_mps: 0.8,
                teleop_cmd_max_age_s: 0.25,
                tick_hz: 20.0,
                smoother_x_decel: 2.0,
                smoother_y_decel: 2.0,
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
            measured,
            measured_velocity_valid: 1,
            pose_pos: [0.075, 0.0, 0.5],
            pose_yaw: 0.0,
            yaw_decel: 2.0,
            has_pose: 1,
            ..LtNavFinalEvalInput::default()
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
        use lingtu_nav_geom::scan_grid::{LtScanGridConfig, ScanBitmaps, ScanGrid};

        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let slope = 0.50_f64;
        let pitch = slope.atan();
        for ix in 20..76 {
            let x = -2.0 + (ix as f64 + 0.5) * res;
            let z_floor = (0.20 + slope * (x + 0.50)).max(0.05);
            let iz_floor = (z_floor / res).floor() as usize;
            let iz_inf_top = ((z_floor + 0.20) / res).floor() as usize;
            for iy in 12..28 {
                if iz_floor < sz {
                    let lin = (iz_floor * sy + iy) * sx + ix;
                    meas[lin >> 3] |= 1u8 << (lin & 7);
                }
                for iz in 0..=iz_inf_top.min(sz - 1) {
                    let lin = (iz * sy + iy) * sx + ix;
                    inf[lin >> 3] |= 1u8 << (lin & 7);
                }
            }
        }
        let cfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 0,
            configured_resolution: res,
            cylinder_offset: 0.17,
            cylinder_radius: 0.31,
            clearance_below: 0.25,
            clearance_above: 0.35,
            heading_align_threshold_rad: 0.8,
            max_departure_yaw_rate_rad_s: 1.0,
            heading_sweep_padding: 0.0,
            robot_yaw: 0.0,
            robot_pos: [0.0, -1.0, 0.83],
            prediction_age_s: 0.0,
            prediction_horizon_s: 0.0,
            size_x: sx as i32,
            size_y: sy as i32,
            size_z: sz as i32,
            resolution: res,
            aabb_min: [-2.0, -2.0, 0.0],
            aabb_max: [2.0, 0.0, 2.0],
            grid_from_planning_translation: [0.0; 3],
            grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0,
            grid_from_planning_sin: 0.0,
            inflated_bits: inf.as_ptr(),
            inflated_bytes: inf.len(),
            measured_bits: meas.as_ptr(),
            measured_bytes: meas.len(),
            body_headings: std::ptr::null(),
            body_headings_count: 0,
            no_go_boxes: std::ptr::null(),
            no_go_count: 0,
            predictions: std::ptr::null(),
            prediction_count: 0,
        };
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), Vec::new(), None, None);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let inp = LtNavFinalEvalInput {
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
            command: LtNavTwist {
                vx: 0.6,
                vy: 0.0,
                wz: 0.0,
            },
            pose_pos: [0.0, -1.0, 0.83],
            pose_yaw: 0.0,
            yaw_decel: 2.0,
            has_pose: 1,
            ..LtNavFinalEvalInput::default()
        };

        let flat = evaluate_final_safety_with_grid(&inp, Some(&view));
        assert!(flat.cmd.vx < 0.6 || flat.stopped != 0);
        let small_pitch = evaluate_final_safety_with_grid_pitched(&inp, Some(&view), 0.02, 0.38);
        assert_eq!(small_pitch.cmd, flat.cmd);

        let pitched = evaluate_final_safety_with_grid_pitched(&inp, Some(&view), pitch, 0.38);
        assert_eq!(pitched.stopped, 0);
        assert!((pitched.cmd.vx - 0.6).abs() < 1e-9);

        // Add vertical barrier on the stair at x = 0.35 m -> pitched braking must slow/stop.
        let wall_ix = ((0.35 - (-2.0)) / res) as usize;
        for iy in 14..26 {
            for iz in 10..34 {
                let lin = (iz * sy + iy) * sx + wall_ix;
                meas[lin >> 3] |= 1u8 << (lin & 7);
                inf[lin >> 3] |= 1u8 << (lin & 7);
            }
        }
        let view_wall = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let blocked = evaluate_final_safety_with_grid_pitched(&inp, Some(&view_wall), pitch, 0.38);
        assert!(blocked.stopped != 0 || blocked.cmd.vx < 0.6);
    }
}
