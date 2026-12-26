#![forbid(unsafe_code)]

//! Physical velocity safety core, frame validation, clamping, and watchdog expiry.

use crate::common::{MotionError, Velocity};

/// Coarse upper bound on producer-stamped sample age before dropping stale packets.
pub const STALE_SAMPLE_MAX_AGE_NS: u64 = 2_000_000_000;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limits {
    pub max_linear_mps: f64,
    pub max_angular_rps: f64,
    pub command_timeout_ns: i64,
}

impl Default for Limits {
    fn default() -> Self {
        Self {
            max_linear_mps: 1.0,
            max_angular_rps: 1.0,
            command_timeout_ns: 450_000_000,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum ActionReason {
    Command = 0,
    Watchdog = 1,
    InvalidFrame = 2,
    NonFinite = 3,
    ConnectProbe = 4,
    Fault = 5,
    Shutdown = 6,
}

impl ActionReason {
    pub fn from_u32(v: u32) -> Option<Self> {
        match v {
            0 => Some(Self::Command),
            1 => Some(Self::Watchdog),
            2 => Some(Self::InvalidFrame),
            3 => Some(Self::NonFinite),
            4 => Some(Self::ConnectProbe),
            5 => Some(Self::Fault),
            6 => Some(Self::Shutdown),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Command => "command",
            Self::Watchdog => "watchdog",
            Self::InvalidFrame => "invalid_frame",
            Self::NonFinite => "nonfinite",
            Self::ConnectProbe => "connect_probe",
            Self::Fault => "fault",
            Self::Shutdown => "shutdown",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Action {
    pub velocity: Velocity,
    pub reason: ActionReason,
}

impl Default for Action {
    fn default() -> Self {
        Self {
            velocity: Velocity::default(),
            reason: ActionReason::Command,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counters {
    pub received: u64,
    pub accepted: u64,
    pub rejected_frame: u64,
    pub rejected_nonfinite: u64,
    pub watchdog_stops: u64,
    pub invalid_stops: u64,
}

pub fn supported_body_frame(frame: &str) -> bool {
    frame == "body" || frame == "base_link"
}

pub fn valid_limits(limits: &Limits) -> bool {
    limits.max_linear_mps.is_finite()
        && limits.max_linear_mps > 0.0
        && limits.max_angular_rps.is_finite()
        && limits.max_angular_rps > 0.0
        && limits.command_timeout_ns > 0
}

pub fn validate_limits(limits: &Limits) -> Result<(), MotionError> {
    if !valid_limits(limits) {
        return Err(MotionError::invalid_arg(
            "driver limits must be finite and positive",
        ));
    }
    Ok(())
}

fn clamp_magnitude(value: f64, maximum: f64) -> f64 {
    value.clamp(-maximum, maximum)
}

/// Mutable core velocity state and monotonic deadman watchdog.
#[derive(Clone, Copy, Debug)]
pub struct CoreState {
    pub limits: Limits,
    pub counters: Counters,
    pub last_velocity: Velocity,
    pub last_command_ns: i64,
    pub active: bool,
    pub pending: Option<Action>,
}

impl CoreState {
    pub fn new(limits: Limits) -> Result<Self, MotionError> {
        validate_limits(&limits)?;
        Ok(Self {
            limits,
            counters: Counters::default(),
            last_velocity: Velocity::default(),
            last_command_ns: 0,
            active: false,
            pending: None,
        })
    }

    pub fn accept_payload(
        &mut self,
        frame: &str,
        vx: f64,
        vy: f64,
        wz: f64,
        now_ns: i64,
    ) -> Option<Action> {
        if !supported_body_frame(frame) {
            self.counters.rejected_frame += 1;
            return self.reject(ActionReason::InvalidFrame);
        }
        if !vx.is_finite() || !vy.is_finite() || !wz.is_finite() {
            self.counters.rejected_nonfinite += 1;
            return self.reject(ActionReason::NonFinite);
        }

        // Physical m/s and rad/s clamping only; never normalized.
        self.last_velocity = Velocity {
            vx_mps: clamp_magnitude(vx, self.limits.max_linear_mps),
            vy_mps: clamp_magnitude(vy, self.limits.max_linear_mps),
            yaw_rps: clamp_magnitude(wz, self.limits.max_angular_rps),
        };
        self.last_command_ns = now_ns;
        self.active = true;
        self.counters.accepted += 1;
        let action = Action {
            velocity: self.last_velocity,
            reason: ActionReason::Command,
        };
        self.pending = Some(action);
        self.pending
    }

    pub fn poll(&mut self, now_ns: i64) -> Option<Action> {
        if !self.active || now_ns < self.last_command_ns {
            return None;
        }
        let elapsed = (now_ns as i128) - (self.last_command_ns as i128);
        if elapsed < (self.limits.command_timeout_ns as i128) {
            return None;
        }
        self.counters.watchdog_stops += 1;
        Some(self.force_stop(ActionReason::Watchdog))
    }

    pub fn take(&mut self, now_ns: i64) -> Option<Action> {
        if let Some(expired) = self.poll(now_ns) {
            return Some(expired);
        }
        self.pending.take()
    }

    pub fn force_stop(&mut self, reason: ActionReason) -> Action {
        self.last_velocity = Velocity::default();
        self.active = false;
        self.pending = None;
        Action {
            velocity: self.last_velocity,
            reason,
        }
    }

    pub fn reset(&mut self) {
        self.last_velocity = Velocity::default();
        self.active = false;
        self.pending = None;
    }

    fn reject(&mut self, reason: ActionReason) -> Option<Action> {
        if !self.active {
            return None;
        }
        self.counters.invalid_stops += 1;
        let stop = self.force_stop(reason);
        self.pending = Some(stop);
        self.pending
    }
}

#[derive(Clone, Debug)]
pub struct MotionCore {
    state: CoreState,
}

impl MotionCore {
    pub fn new(limits: Limits) -> Result<Self, MotionError> {
        let state = CoreState::new(limits)?;
        Ok(Self { state })
    }

    pub fn accept(
        &mut self,
        frame: &str,
        vx: f64,
        vy: f64,
        wz: f64,
        now_ns: i64,
    ) -> Option<Action> {
        self.state.counters.received += 1;
        self.state.accept_payload(frame, vx, vy, wz, now_ns)
    }

    pub fn poll(&mut self, now_ns: i64) -> Option<Action> {
        self.state.poll(now_ns)
    }

    pub fn take(&mut self, now_ns: i64) -> Option<Action> {
        self.state.take(now_ns)
    }

    pub fn force_stop(&mut self, reason: ActionReason) -> Action {
        self.state.force_stop(reason)
    }

    pub fn reset(&mut self) {
        self.state.reset();
    }

    pub fn active(&self) -> bool {
        self.state.active
    }

    pub fn last_velocity(&self) -> Velocity {
        self.state.last_velocity
    }

    pub fn counters(&self) -> Counters {
        self.state.counters
    }

    pub fn limits(&self) -> Limits {
        self.state.limits
    }
}
