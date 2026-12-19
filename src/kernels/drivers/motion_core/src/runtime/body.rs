#![forbid(unsafe_code)]

//! Vendor-neutral robot body interface and adapters to `PostureBody` / `ProfileBody`.

use std::sync::OnceLock;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use crate::common::{
    AdapterDiagnostics, BodyAction, BodyResult, BodyState, Capabilities, ExternalState,
    HealthState, Posture, ProfileState, Velocity,
};
use crate::posture::PostureBody;
use crate::profile_switch::ProfileBody;

pub const EXTERNAL_JOINT_COUNT: usize = 16;

/// Process-local monotonic clock anchored with a +1 s offset so 0 always means unset.
pub fn steady_now_ns() -> i64 {
    static EPOCH: OnceLock<Instant> = OnceLock::new();
    let base = *EPOCH.get_or_init(Instant::now);
    let elapsed = base.elapsed().as_nanos().min((i64::MAX / 2) as u128) as i64;
    1_000_000_000 + elapsed
}

pub fn wall_epoch_s() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct JointState {
    pub stamp_s: f64,
    pub robot_model: String,
    pub names: Vec<String>,
    pub position: Vec<f64>,
    pub velocity: Vec<f64>,
    pub effort: Vec<f64>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ExternalJointTarget {
    pub q: f64,
    pub dq: f64,
    pub kp: f64,
    pub kd: f64,
    pub tau: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ExternalFrame {
    pub session_id: String,
    pub sequence: u64,
    pub input_window: u64,
    pub joints: [ExternalJointTarget; EXTERNAL_JOINT_COUNT],
}

impl Default for ExternalFrame {
    fn default() -> Self {
        Self {
            session_id: String::new(),
            sequence: 0,
            input_window: 0,
            joints: [ExternalJointTarget::default(); EXTERNAL_JOINT_COUNT],
        }
    }
}

fn unsupported_result(reason: &str) -> BodyResult {
    let mut res = BodyResult {
        calls: 0,
        error: reason.to_string(),
        ..BodyResult::default()
    };
    res.state.reason = reason.to_string();
    res
}

/// Abstract hardware body driven by the pure-Rust motion driver loop.
pub trait Body {
    fn refresh(&mut self) -> BodyResult;

    fn inspect_control(&mut self) -> BodyResult {
        unsupported_result("control_inspection_unsupported")
    }

    fn move_vel(&mut self, vel: Velocity) -> BodyResult;

    fn stop(&mut self) -> BodyResult;

    fn act(&mut self, action: BodyAction) -> BodyResult;

    fn motor_power(&mut self, _enabled: bool) -> BodyResult {
        unsupported_result("motor_power_unsupported")
    }

    fn capabilities(&self) -> Capabilities;

    fn state(&self) -> BodyState;

    fn health(&self) -> HealthState;

    fn joint_state(&self) -> Option<JointState> {
        None
    }

    fn read_profile(&mut self) -> ProfileState {
        ProfileState::default()
    }

    fn switch_profile(&mut self, _name: &str) -> BodyResult {
        unsupported_result("profile_unsupported")
    }

    fn external_selected(&self) -> bool {
        false
    }

    fn external_state(&self) -> ExternalState {
        ExternalState::default()
    }

    fn enter_external(&mut self, _session_id: &str) -> BodyResult {
        unsupported_result("external_control_unsupported")
    }

    fn enable_external(&mut self) -> BodyResult {
        unsupported_result("external_control_unsupported")
    }

    fn exit_external(&mut self) -> BodyResult {
        unsupported_result("external_control_unsupported")
    }

    fn external_heartbeat(&mut self) -> BodyResult {
        unsupported_result("external_control_unsupported")
    }

    fn external_frame(&mut self, _frame: &ExternalFrame) -> BodyResult {
        unsupported_result("external_control_unsupported")
    }

    fn diagnostics(&self) -> AdapterDiagnostics;
}

/// Zero-allocation bridge exposing any `&mut dyn Body` as both `PostureBody` and `ProfileBody`.
pub struct BodyBridge<'a> {
    body: &'a mut dyn Body,
}

impl<'a> BodyBridge<'a> {
    pub fn new(body: &'a mut dyn Body) -> Self {
        Self { body }
    }
}

impl PostureBody for BodyBridge<'_> {
    fn capabilities(&self) -> Capabilities {
        self.body.capabilities()
    }

    fn external_state(&self) -> ExternalState {
        self.body.external_state()
    }

    fn external_selected(&self) -> bool {
        self.body.external_selected()
    }

    fn inspect_control(&mut self) -> BodyResult {
        self.body.inspect_control()
    }

    fn stop(&mut self) -> BodyResult {
        self.body.stop()
    }

    fn act(&mut self, action: BodyAction) -> BodyResult {
        self.body.act(action)
    }

    fn motor_power(&mut self, enabled: bool) -> BodyResult {
        self.body.motor_power(enabled)
    }

    fn read_profile(&mut self) -> ProfileState {
        self.body.read_profile()
    }

    fn switch_profile(&mut self, profile: &str) -> BodyResult {
        self.body.switch_profile(profile)
    }

    fn enter_external(&mut self, session: &str) -> BodyResult {
        self.body.enter_external(session)
    }

    fn enable_external(&mut self) -> BodyResult {
        self.body.enable_external()
    }

    fn exit_external(&mut self) -> BodyResult {
        self.body.exit_external()
    }

    fn now_ns(&self) -> i64 {
        steady_now_ns()
    }
}

impl ProfileBody for BodyBridge<'_> {
    fn read_profile(&mut self) -> ProfileState {
        self.body.read_profile()
    }

    fn body_posture(&self) -> Posture {
        self.body.state().posture
    }

    fn body_tilt_deg(&self) -> Option<f64> {
        let state = self.body.state();
        if !state.fresh {
            return None;
        }
        let roll_deg = state.telemetry.roll_deg?;
        let pitch_deg = state.telemetry.pitch_deg?;
        if !roll_deg.is_finite() || !pitch_deg.is_finite() {
            return None;
        }
        let cos_tilt =
            (roll_deg.to_radians().cos() * pitch_deg.to_radians().cos()).clamp(-1.0, 1.0);
        Some(cos_tilt.acos().to_degrees())
    }

    fn stop(&mut self) -> BodyResult {
        self.body.stop()
    }

    fn act(&mut self, action: BodyAction) -> BodyResult {
        self.body.act(action)
    }

    fn motor_power(&mut self, enabled: bool) -> BodyResult {
        self.body.motor_power(enabled)
    }

    fn switch_profile(&mut self, profile: &str) -> BodyResult {
        self.body.switch_profile(profile)
    }

    fn refresh(&mut self) -> BodyResult {
        self.body.refresh()
    }
}
