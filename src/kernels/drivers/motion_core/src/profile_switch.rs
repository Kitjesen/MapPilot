#![forbid(unsafe_code)]

//! Stair/controller profile switching state machine.

use crate::common::{BodyAction, BodyResult, Posture, ProfileState};

const ONE_SECOND_NS: i64 = 1_000_000_000;
const POLL_STEP_NS: i64 = 100_000_000;
const READY_STEP_NS: i64 = 500_000_000;
const WAIT_TIMEOUT_NS: i64 = 15 * ONE_SECOND_NS;
const STAGE_TIMEOUT_NS: i64 = 20 * ONE_SECOND_NS;
const PROFILE_SWITCH_MAX_TILT_DEG: f64 = 12.0;

fn check_tilt_gate(body: &dyn ProfileBody) -> Result<(), &'static str> {
    match body.body_tilt_deg() {
        Some(deg) if deg.is_finite() => {
            if deg > PROFILE_SWITCH_MAX_TILT_DEG {
                Err("profile_switch_slope_exceeded")
            } else {
                Ok(())
            }
        }
        _ => Err("profile_switch_tilt_unknown"),
    }
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ProfileRequest {
    pub task_id: String,
    pub requirement: String,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ProfileStatus {
    pub task_id: String,
    pub requirement: String,
    pub phase: String,
    pub requested_profile: String,
    pub active_profile: String,
    pub reason: String,
}

impl Default for ProfileStatus {
    fn default() -> Self {
        Self {
            task_id: String::new(),
            requirement: String::new(),
            phase: "idle".to_string(),
            requested_profile: String::new(),
            active_profile: String::new(),
            reason: String::new(),
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u32)]
pub enum ProfileStage {
    #[default]
    Idle = 0,
    Inspect = 1,
    Stop = 2,
    Ground = 3,
    Disable = 4,
    ConfirmDisabled = 5,
    Switch = 6,
    Confirm = 7,
    Enable = 8,
    ConfirmEnabled = 9,
    Stand = 10,
    Ready = 11,
    Unsupported = 12,
    Failed = 13,
    AwaitEnable = 14,
}

impl ProfileStage {
    pub fn from_u32(v: u32) -> Option<Self> {
        match v {
            0 => Some(Self::Idle),
            1 => Some(Self::Inspect),
            2 => Some(Self::Stop),
            3 => Some(Self::Ground),
            4 => Some(Self::Disable),
            5 => Some(Self::ConfirmDisabled),
            6 => Some(Self::Switch),
            7 => Some(Self::Confirm),
            8 => Some(Self::Enable),
            9 => Some(Self::ConfirmEnabled),
            10 => Some(Self::Stand),
            11 => Some(Self::Ready),
            12 => Some(Self::Unsupported),
            13 => Some(Self::Failed),
            14 => Some(Self::AwaitEnable),
            _ => None,
        }
    }
}

/// Abstract hardware body operations invoked by `ProfileSwitch::step`.
pub trait ProfileBody {
    fn read_profile(&mut self) -> ProfileState;
    fn body_posture(&self) -> Posture;
    fn stop(&mut self) -> BodyResult;
    fn act(&mut self, action: BodyAction) -> BodyResult;
    fn motor_power(&mut self, enabled: bool) -> BodyResult;
    fn switch_profile(&mut self, profile: &str) -> BodyResult;
    fn refresh(&mut self) -> BodyResult;
    fn body_tilt_deg(&self) -> Option<f64> {
        None
    }
    fn aborted(&self) -> bool {
        false
    }
}

#[derive(Clone, Debug)]
pub struct ProfileSwitch {
    pub up: String,
    pub down: String,
    pub previous_profile: String,
    pub status: ProfileStatus,
    pub stage: ProfileStage,
    pub last_request_ns: i64,
    pub next_step_ns: i64,
    pub wait_started_ns: i64,
    pub stage_started_ns: i64,
    pub posture_requested: bool,
    pub stopped: bool,
    pub motion_changed: bool,
    pub paused: bool,
    pub initial_motors_enabled: Option<bool>,
}

impl ProfileSwitch {
    pub fn new(up: impl Into<String>, down: impl Into<String>) -> Self {
        Self {
            up: up.into(),
            down: down.into(),
            previous_profile: String::new(),
            status: ProfileStatus::default(),
            stage: ProfileStage::Idle,
            last_request_ns: 0,
            next_step_ns: 0,
            wait_started_ns: 0,
            stage_started_ns: 0,
            posture_requested: false,
            stopped: false,
            motion_changed: false,
            paused: false,
            initial_motors_enabled: None,
        }
    }

    pub fn needs_command(&self) -> bool {
        matches!(self.stage, ProfileStage::Failed | ProfileStage::AwaitEnable)
    }

    pub fn holds_motion(&self) -> bool {
        if self.stage == ProfileStage::Failed && !self.motion_changed {
            return false;
        }
        !matches!(
            self.stage,
            ProfileStage::Idle | ProfileStage::Ready | ProfileStage::Unsupported
        )
    }

    pub fn status(&self) -> &ProfileStatus {
        &self.status
    }

    pub fn request(&mut self, request: &ProfileRequest, now_ns: i64) {
        if self.needs_command() && self.motion_changed {
            return;
        }
        if request.requirement == "hold" {
            if request.task_id.is_empty() || request.task_id != self.status.task_id {
                return;
            }
            self.paused = true;
            self.last_request_ns = now_ns;
            self.status.phase = "waiting".to_string();
            self.status.reason = "profile_paused".to_string();
            return;
        }
        if request.task_id.is_empty()
            || !matches!(
                request.requirement.as_str(),
                "stairs_up" | "stairs_down" | "restore"
            )
        {
            return;
        }
        if self.status.task_id == request.task_id && self.status.requirement == request.requirement
        {
            self.last_request_ns = now_ns;
            if self.paused {
                self.next_step_ns = now_ns;
            }
            self.paused = false;
            return;
        }
        // Reject mid-switch replacement once motion state has been mutated so `motion_changed`
        // cannot be cleared while the robot is grounding, disabling, or switching profiles.
        if self.motion_changed && self.holds_motion() {
            return;
        }
        self.last_request_ns = now_ns;
        if self.paused {
            self.next_step_ns = now_ns;
        }
        self.paused = false;
        self.status.task_id = request.task_id.clone();
        self.status.requirement = request.requirement.clone();
        self.status.phase = "switching".to_string();
        self.status.reason.clear();
        self.status.requested_profile = if request.requirement == "restore" {
            self.previous_profile.clone()
        } else if request.requirement == "stairs_up" {
            self.up.clone()
        } else {
            self.down.clone()
        };
        self.stage = ProfileStage::Inspect;
        self.next_step_ns = now_ns;
        self.wait_started_ns = 0;
        self.stage_started_ns = now_ns;
        self.posture_requested = false;
        self.stopped = false;
        self.motion_changed = false;
        self.initial_motors_enabled = None;
    }

    pub fn cancel(&mut self, reason: impl Into<String>) {
        if !matches!(self.stage, ProfileStage::Idle | ProfileStage::Unsupported) {
            self.fail(reason.into());
        }
    }

    pub fn reset_blocked(&mut self) {
        if !self.needs_command() {
            return;
        }
        self.stage = ProfileStage::Idle;
        self.status.phase = "idle".to_string();
        self.status.reason = "explicit_body_command".to_string();
        self.paused = false;
    }

    fn wait(&mut self, reason: &str, now_ns: i64) {
        if self.wait_started_ns == 0 {
            self.wait_started_ns = now_ns;
        } else if (now_ns as i128) - (self.wait_started_ns as i128) >= (WAIT_TIMEOUT_NS as i128) {
            self.wait_started_ns = 0;
            self.fail(format!("{reason}_timeout"));
            return;
        }
        self.status.phase = "waiting".to_string();
        self.status.reason = reason.to_string();
        self.next_step_ns = now_ns.saturating_add(ONE_SECOND_NS);
    }

    fn enter_stage(&mut self, next: ProfileStage, now_ns: i64) {
        if self.stage != next {
            self.stage = next;
            self.stage_started_ns = now_ns;
        }
    }

    fn fail(&mut self, reason: String) {
        self.stage = ProfileStage::Failed;
        self.status.phase = "failed".to_string();
        self.status.reason = reason;
    }

    pub fn step(&mut self, body: &mut dyn ProfileBody, now_ns: i64, zero_command: bool) {
        if self.paused {
            return;
        }
        if matches!(self.stage, ProfileStage::Idle | ProfileStage::Unsupported)
            || self.needs_command()
            || now_ns < self.next_step_ns
        {
            return;
        }
        if (now_ns as i128) - (self.last_request_ns as i128) > (ONE_SECOND_NS as i128) {
            self.wait("profile_request_missing", now_ns);
            return;
        }
        self.next_step_ns = now_ns.saturating_add(POLL_STEP_NS);
        if self.stage_started_ns == 0 {
            self.stage_started_ns = now_ns;
        }
        if matches!(self.stage, ProfileStage::Ground | ProfileStage::Stand)
            && (now_ns as i128) - (self.stage_started_ns as i128) >= (STAGE_TIMEOUT_NS as i128)
        {
            self.fail("profile_stage_timeout".to_string());
            return;
        }

        let observed = body.read_profile();
        if body.aborted() {
            return;
        }
        if !observed.supported {
            if self.stage != ProfileStage::Inspect {
                self.fail(observed.reason);
                return;
            }
            self.stage = ProfileStage::Unsupported;
            self.status.phase = "unsupported".to_string();
            self.status.reason = observed.reason;
            return;
        }
        if !observed.fresh || observed.current.is_empty() {
            let reason = if observed.reason.is_empty() {
                "profile_readback_missing".to_string()
            } else {
                observed.reason
            };
            self.fail(reason);
            return;
        }
        if observed.critical_fault {
            self.fail("critical_motor_fault".to_string());
            return;
        }
        self.status.active_profile = observed.current.clone();
        self.status.reason.clear();

        if self.stage == ProfileStage::Inspect {
            if observed.requires_disabled && observed.motors_enabled.is_none() {
                self.fail("motor_output_unknown".to_string());
                return;
            }
            self.initial_motors_enabled = observed.motors_enabled;
            if self.status.requirement == "restore" && self.previous_profile.is_empty() {
                self.stage = ProfileStage::Unsupported;
                self.status.phase = "unsupported".to_string();
                self.status.reason = "previous_profile_unknown".to_string();
                return;
            }
            if self.status.requested_profile.is_empty()
                || (!observed.matches_profile(&self.status.requested_profile)
                    && !observed
                        .available
                        .iter()
                        .any(|p| p == &self.status.requested_profile))
            {
                self.stage = ProfileStage::Unsupported;
                self.status.phase = "unsupported".to_string();
                self.status.reason = if self.status.requested_profile.is_empty() {
                    "stair_profile_not_configured".to_string()
                } else {
                    "stair_profile_not_installed".to_string()
                };
                return;
            }
            if self.previous_profile.is_empty() && self.status.requirement != "restore" {
                self.previous_profile = observed.current.clone();
            }
            let next_inspect = if observed.matches_profile(&self.status.requested_profile) {
                if observed.requires_disabled && !self.initial_motors_enabled.unwrap_or(false) {
                    ProfileStage::Enable
                } else {
                    ProfileStage::Stand
                }
            } else {
                ProfileStage::Stop
            };
            self.enter_stage(next_inspect, now_ns);
        }

        // Refuse grounding or motor-disable profile switches when attitude is unknown or too steep
        // before mutating motion state so holds_motion() releases immediately and motors stay powered.
        if self.stage == ProfileStage::Stop
            && (observed.requires_grounded || observed.requires_disabled)
        {
            if let Err(reason) = check_tilt_gate(body) {
                self.fail(reason.to_string());
                return;
            }
        }

        if self.holds_motion() && !zero_command {
            if !self.stopped {
                self.motion_changed = true;
                let stopped = body.stop();
                if body.aborted() {
                    return;
                }
                self.stopped = stopped.confirms_stop();
                if !self.stopped {
                    let reason = if stopped.error.is_empty() {
                        "profile_stop_unconfirmed".to_string()
                    } else {
                        stopped.error
                    };
                    self.fail(reason);
                    return;
                }
            }
            self.wait("waiting_for_zero_command", now_ns);
            return;
        }
        self.wait_started_ns = 0;

        if self.stage == ProfileStage::Stop {
            if !self.stopped && !(observed.grounded && observed.control_free) {
                self.motion_changed = true;
                let stopped = body.stop();
                if body.aborted() {
                    return;
                }
                if !stopped.confirms_stop() {
                    let reason = if stopped.error.is_empty() {
                        "profile_stop_unconfirmed".to_string()
                    } else {
                        stopped.error
                    };
                    self.fail(reason);
                    return;
                }
                self.stopped = true;
            }
            let next_stop = if observed.requires_grounded {
                ProfileStage::Ground
            } else if observed.requires_disabled {
                ProfileStage::Disable
            } else {
                ProfileStage::Switch
            };
            self.enter_stage(next_stop, now_ns);
        }

        if self.stage == ProfileStage::Ground {
            self.status.phase = "grounding".to_string();
            if observed.grounded {
                let next_ground = if observed.requires_disabled {
                    ProfileStage::Disable
                } else {
                    ProfileStage::Switch
                };
                self.enter_stage(next_ground, now_ns);
                self.posture_requested = false;
            } else {
                if !self.posture_requested && body.body_posture() != Posture::Transitioning {
                    if body.aborted() {
                        return;
                    }
                    if let Err(reason) = check_tilt_gate(body) {
                        self.fail(reason.to_string());
                        return;
                    }
                    self.motion_changed = true;
                    let result = body.act(BodyAction::Sit);
                    if body.aborted() {
                        return;
                    }
                    if !result.ok || !result.transport_ok || !result.accepted {
                        let reason = if result.error.is_empty() {
                            result.state.reason
                        } else {
                            result.error
                        };
                        self.fail(reason);
                        return;
                    }
                    self.posture_requested = true;
                }
                return;
            }
        }

        if self.stage == ProfileStage::Disable {
            self.status.phase = "disabling".to_string();
            let Some(motors_enabled) = observed.motors_enabled else {
                self.fail("motor_output_unknown".to_string());
                return;
            };
            if motors_enabled {
                if let Err(reason) = check_tilt_gate(body) {
                    self.fail(reason.to_string());
                    return;
                }
                self.motion_changed = true;
                let result = body.motor_power(false);
                if body.aborted() {
                    return;
                }
                if !result.ok || !result.transport_ok || !result.accepted {
                    let reason = if result.error.is_empty() {
                        "profile_disable_unconfirmed".to_string()
                    } else {
                        result.error
                    };
                    self.fail(reason);
                    return;
                }
                self.enter_stage(ProfileStage::ConfirmDisabled, now_ns);
                return;
            }
            self.enter_stage(ProfileStage::ConfirmDisabled, now_ns);
        }

        if self.stage == ProfileStage::ConfirmDisabled {
            if observed.motors_enabled != Some(false) || !observed.control_free {
                self.fail("profile_disable_readback_unconfirmed".to_string());
                return;
            }
            self.enter_stage(ProfileStage::Switch, now_ns);
        }

        if self.stage == ProfileStage::Switch {
            self.status.phase = "switching".to_string();
            if observed.matches_profile(&self.status.requested_profile) {
                let next_sw = if observed.requires_disabled {
                    ProfileStage::Enable
                } else {
                    ProfileStage::Stand
                };
                self.enter_stage(next_sw, now_ns);
                self.posture_requested = false;
            } else {
                if observed.requires_grounded && !observed.grounded {
                    self.fail("profile_body_changed".to_string());
                    return;
                }
                if observed.requires_disabled
                    && (observed.motors_enabled != Some(false) || !observed.control_free)
                {
                    self.fail("profile_disable_readback_unconfirmed".to_string());
                    return;
                }
                self.motion_changed = true;
                let result = body.switch_profile(&self.status.requested_profile);
                if body.aborted() {
                    return;
                }
                if !result.ok || !result.transport_ok || !result.accepted {
                    let reason = if result.error.is_empty() {
                        result.state.reason
                    } else {
                        result.error
                    };
                    self.fail(reason);
                    return;
                }
                // Confirmation always comes from a subsequent independent read.
                self.enter_stage(ProfileStage::Confirm, now_ns);
                return;
            }
        }

        if self.stage == ProfileStage::Confirm {
            self.status.phase = "switching".to_string();
            if !observed.matches_profile(&self.status.requested_profile) {
                self.fail("profile_readback_mismatch".to_string());
                return;
            }
            let next_conf = if observed.requires_disabled {
                ProfileStage::Enable
            } else {
                ProfileStage::Stand
            };
            self.enter_stage(next_conf, now_ns);
            self.posture_requested = false;
        }

        if self.stage == ProfileStage::Enable {
            if self.initial_motors_enabled != Some(true) {
                self.wait("motors_initially_disabled", now_ns);
                self.enter_stage(ProfileStage::AwaitEnable, now_ns);
                return;
            }
            if !observed.matches_profile(&self.status.requested_profile)
                || !observed.control_free
                || (observed.requires_grounded && !observed.grounded)
                || observed.motors_enabled != Some(false)
            {
                self.fail("profile_enable_precondition_changed".to_string());
                return;
            }
            self.motion_changed = true;
            let result = body.motor_power(true);
            if body.aborted() {
                return;
            }
            if !result.ok || !result.transport_ok || !result.accepted {
                let reason = if result.error.is_empty() {
                    "profile_enable_unconfirmed".to_string()
                } else {
                    result.error
                };
                self.fail(reason);
                return;
            }
            self.status.phase = "enabling".to_string();
            self.enter_stage(ProfileStage::ConfirmEnabled, now_ns);
            return;
        }

        if self.stage == ProfileStage::ConfirmEnabled {
            if !observed.matches_profile(&self.status.requested_profile)
                || observed.motors_enabled != Some(true)
                || !observed.control_free
            {
                self.fail("profile_enable_readback_unconfirmed".to_string());
                return;
            }
            self.enter_stage(ProfileStage::Stand, now_ns);
        }

        if self.stage == ProfileStage::Stand {
            self.status.phase = "standing".to_string();
            if !observed.matches_profile(&self.status.requested_profile) {
                self.fail("profile_readback_mismatch".to_string());
                return;
            }
            let posture = body.body_posture();
            if body.aborted() {
                return;
            }
            if posture != Posture::Standing {
                if !self.posture_requested && posture != Posture::Transitioning {
                    self.motion_changed = true;
                    let result = body.act(BodyAction::Stand);
                    if body.aborted() {
                        return;
                    }
                    if !result.ok || !result.transport_ok || !result.accepted {
                        let reason = if result.error.is_empty() {
                            result.state.reason
                        } else {
                            result.error
                        };
                        self.fail(reason);
                        return;
                    }
                    self.posture_requested = true;
                }
                return;
            }
            let ready = body.refresh();
            if body.aborted() {
                return;
            }
            if !ready.ok || !ready.state.ready {
                let reason = if ready.error.is_empty() {
                    ready.state.reason
                } else {
                    ready.error
                };
                self.fail(reason);
                return;
            }
            self.enter_stage(ProfileStage::Ready, now_ns);
            if self.status.requirement == "restore" {
                self.previous_profile.clear();
            }
        }

        if self.stage == ProfileStage::Ready {
            if !observed.matches_profile(&self.status.requested_profile) {
                self.fail("profile_changed".to_string());
                return;
            }
            self.status.phase = "ready".to_string();
            self.next_step_ns = now_ns.saturating_add(READY_STEP_NS);
        }
    }
}
