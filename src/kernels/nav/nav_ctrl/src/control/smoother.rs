use super::{finite_twist, LtNavTwist, SMOOTHER_EPSILON};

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

