#![forbid(unsafe_code)]

//! Shared motion driver domain types and constants.

pub const LT_MOTION_OK: i32 = 0;
pub const LT_MOTION_ERR_NULL_PTR: i32 = -1;
pub const LT_MOTION_ERR_INVALID_ARG: i32 = -2;
pub const LT_MOTION_ERR_RUNTIME: i32 = -3;
pub const LT_MOTION_ERR_IO: i32 = -4;
pub const LT_MOTION_ERR_CALLBACK_ABORT: i32 = -5;
pub const LT_MOTION_ERR_PANIC: i32 = -255;

pub const K_DRIVER_MOTION_PRINCIPAL: &str = "lingtu-driver@robot";
pub const K_LEASE_REFRESH_PERIOD_MS: i64 = 100;
pub const K_MINIMUM_POLL_HZ: f64 = 1000.0 / (K_LEASE_REFRESH_PERIOD_MS as f64);

/* Matches NavigationCommandKind in src/kernels/transport/zenoh_bus/src/generated/enums.rs. */
pub const CMD_STAND: i32 = 11;
pub const CMD_SIT: i32 = 12;
pub const CMD_ENABLE_MOTORS: i32 = 13;
pub const CMD_DISABLE_MOTORS: i32 = 14;
pub const CMD_SWITCH_PROFILE: i32 = 15;
pub const CMD_ENTER_EXTERNAL: i32 = 16;
pub const CMD_EXIT_EXTERNAL: i32 = 17;
pub const CMD_ENABLE_EXTERNAL: i32 = 18;
pub const CMD_DAMP: i32 = 22;

/// Physical velocity in the robot body frame (never normalized).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Velocity {
    pub vx_mps: f64,
    pub vy_mps: f64,
    pub yaw_rps: f64,
}

impl Velocity {
    pub fn planar_speed(&self) -> f64 {
        self.vx_mps.hypot(self.vy_mps)
    }

    pub fn is_zero(&self) -> bool {
        self.vx_mps.abs() <= 1e-9 && self.vy_mps.abs() <= 1e-9 && self.yaw_rps.abs() <= 1e-9
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum BodyAction {
    Stand = 0,
    Sit = 1,
    Recover = 2,
    Damp = 3,
}

impl BodyAction {
    pub fn from_u32(v: u32) -> Option<Self> {
        match v {
            0 => Some(Self::Stand),
            1 => Some(Self::Sit),
            2 => Some(Self::Recover),
            3 => Some(Self::Damp),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Stand => "stand",
            Self::Sit => "sit",
            Self::Recover => "recover",
            Self::Damp => "damp",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u32)]
pub enum Posture {
    #[default]
    Unknown = 0,
    Standing = 1,
    Sitting = 2,
    Lying = 3,
    Damping = 4,
    Recovering = 5,
    Transitioning = 6,
}

impl Posture {
    pub fn from_u32(v: u32) -> Self {
        match v {
            1 => Self::Standing,
            2 => Self::Sitting,
            3 => Self::Lying,
            4 => Self::Damping,
            5 => Self::Recovering,
            6 => Self::Transitioning,
            _ => Self::Unknown,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Standing => "standing",
            Self::Sitting => "sitting",
            Self::Lying => "lying",
            Self::Damping => "damping",
            Self::Recovering => "recovering",
            Self::Transitioning => "transitioning",
            Self::Unknown => "unknown",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Capabilities {
    pub stand: bool,
    pub sit: bool,
    pub recover: bool,
    pub damp: bool,
    pub motor_power: bool,
    pub external_control: bool,
    pub control_lease: bool,
}

impl Capabilities {
    pub fn supports(&self, action: BodyAction) -> bool {
        match action {
            BodyAction::Stand => self.stand,
            BodyAction::Sit => self.sit,
            BodyAction::Recover => self.recover,
            BodyAction::Damp => self.damp,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HardwareTelemetry {
    pub roll_deg: Option<f64>,
    pub pitch_deg: Option<f64>,
    pub battery_soc_pct: Option<f64>,
    pub battery_voltage_v: Option<f64>,
    pub battery_current_a: Option<f64>,
    pub max_motor_temp_c: Option<f64>,
    pub hw_estop_active: Option<bool>,
    pub fault_recoverable: Option<bool>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BodyState {
    pub fresh: bool,
    pub observed_at_ns: i64,
    pub posture: Posture,
    pub velocity: Velocity,
    pub velocity_available: bool,
    pub odometry_position_m: [f64; 3],
    pub odometry_position_available: bool,
    pub height_m: f64,
    pub height_available: bool,
    pub telemetry: HardwareTelemetry,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HealthState {
    pub fresh: bool,
    pub healthy: bool,
    pub fault_code: u32,
    pub reason: String,
}

impl Default for HealthState {
    fn default() -> Self {
        Self {
            fresh: false,
            healthy: false,
            fault_code: 0,
            reason: "unknown".to_string(),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct ControlState {
    pub connected: bool,
    pub ready: bool,
    pub motors_enabled: bool,
    pub critical_fault: bool,
    pub control_assured: bool,
    pub lease_valid: bool,
    pub lease_remaining_ms: u32,
    pub accepted_sequence: u64,
    pub initial_zero_acknowledged: bool,
    pub fsm: String,
    pub reason: String,
    pub owner: String,
    pub owner_id: String,
    pub telemetry: HardwareTelemetry,
    pub body_height_m: Option<f64>,
    pub body_height_active: bool,
    pub active_profile: String,
}

impl Default for ControlState {
    fn default() -> Self {
        Self {
            connected: false,
            ready: false,
            motors_enabled: false,
            critical_fault: false,
            control_assured: false,
            lease_valid: false,
            lease_remaining_ms: 0,
            accepted_sequence: 0,
            initial_zero_acknowledged: false,
            fsm: "unknown".to_string(),
            reason: "not_connected".to_string(),
            owner: "none".to_string(),
            owner_id: String::new(),
            telemetry: HardwareTelemetry::default(),
            body_height_m: None,
            body_height_active: false,
            active_profile: String::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct BodyResult {
    pub ok: bool,
    pub transport_ok: bool,
    pub accepted: bool,
    pub state: ControlState,
    pub error: String,
    pub calls: u32,
    pub stop_confirmed: bool,
}

impl Default for BodyResult {
    fn default() -> Self {
        Self {
            ok: false,
            transport_ok: false,
            accepted: false,
            state: ControlState::default(),
            error: String::new(),
            calls: 1,
            stop_confirmed: false,
        }
    }
}

impl BodyResult {
    pub fn confirms_stop(&self) -> bool {
        self.ok
            && self.transport_ok
            && self.accepted
            && self.stop_confirmed
            && !self.state.ready
            && !self.state.control_assured
            && !self.state.lease_valid
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ProfileState {
    pub supported: bool,
    pub fresh: bool,
    pub grounded: bool,
    pub requires_grounded: bool,
    pub current: String,
    pub active_mode_id: String,
    pub available: Vec<String>,
    pub reason: String,
    pub requires_disabled: bool,
    pub motors_enabled: Option<bool>,
    pub control_free: bool,
    pub critical_fault: bool,
}

impl ProfileState {
    pub fn matches_profile(&self, target: &str) -> bool {
        !target.is_empty()
            && (self.current == target
                || (!self.active_mode_id.is_empty() && self.active_mode_id == target))
    }
}

impl Default for ProfileState {
    fn default() -> Self {
        Self {
            supported: false,
            fresh: false,
            grounded: false,
            requires_grounded: false,
            current: String::new(),
            active_mode_id: String::new(),
            available: Vec::new(),
            reason: "profile_unsupported".to_string(),
            requires_disabled: false,
            motors_enabled: None,
            control_free: false,
            critical_fault: false,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ExternalState {
    pub session_id: String,
    pub selected: bool,
    pub active: bool,
    pub motors_enabled: bool,
    pub last_sequence: u64,
    pub reason: String,
    pub input_window: u64,
    pub fresh: bool,
    pub joint_count: u32,
    pub motor_disable_confirmed: bool,
}

impl Default for ExternalState {
    fn default() -> Self {
        Self {
            session_id: String::new(),
            selected: false,
            active: false,
            motors_enabled: false,
            last_sequence: 0,
            reason: "external_unavailable".to_string(),
            input_window: 0,
            fresh: false,
            joint_count: 0,
            motor_disable_confirmed: false,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AdapterDiagnostics {
    pub name: String,
    pub protocol: String,
    pub target: String,
    pub control_owner: String,
    pub control_owner_id: String,
    pub state_code_available: bool,
    pub state_code: u32,
}

impl Default for AdapterDiagnostics {
    fn default() -> Self {
        Self {
            name: String::new(),
            protocol: String::new(),
            target: String::new(),
            control_owner: "none".to_string(),
            control_owner_id: String::new(),
            state_code_available: false,
            state_code: 0,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MotionError {
    pub code: i32,
    pub message: String,
}

impl MotionError {
    pub fn invalid_arg(msg: impl Into<String>) -> Self {
        Self {
            code: LT_MOTION_ERR_INVALID_ARG,
            message: msg.into(),
        }
    }

    pub fn runtime(msg: impl Into<String>) -> Self {
        Self {
            code: LT_MOTION_ERR_RUNTIME,
            message: msg.into(),
        }
    }

    pub fn io(msg: impl Into<String>) -> Self {
        Self {
            code: LT_MOTION_ERR_IO,
            message: msg.into(),
        }
    }
}
