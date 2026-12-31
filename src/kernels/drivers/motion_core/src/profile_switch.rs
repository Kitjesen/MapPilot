#![forbid(unsafe_code)]

//! Online and legacy stair/controller gait profile switching state machine
//! with entry/restore debounce, minimum stair dwell hysteresis, and safe fallback.

use crate::common::{BodyAction, BodyResult, Posture, ProfileState};

const MS_NS: i64 = 1_000_000;
const SEC_NS: i64 = 1_000_000_000;
const LEGACY_SWITCH_MAX_TILT_DEG: f64 = 12.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ProfileTiming {
    pub enter_debounce_ns: i64,
    pub restore_debounce_ns: i64,
    pub min_dwell_ns: i64,
    pub request_timeout_ns: i64,
    pub stage_timeout_ns: i64,
    pub poll_step_ns: i64,
    pub ready_poll_ns: i64,
}

impl Default for ProfileTiming {
    fn default() -> Self {
        Self {
            enter_debounce_ns: 200 * MS_NS,
            restore_debounce_ns: 1000 * MS_NS,
            min_dwell_ns: 2000 * MS_NS,
            request_timeout_ns: 1500 * MS_NS,
            stage_timeout_ns: 15 * SEC_NS,
            poll_step_ns: 50 * MS_NS,
            ready_poll_ns: 500 * MS_NS,
        }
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
    Debouncing = 1,
    Inspect = 2,
    Stop = 3,
    Ground = 4,
    Disable = 5,
    ConfirmDisabled = 6,
    Switch = 7,
    Confirm = 8,
    Enable = 9,
    ConfirmEnabled = 10,
    Stand = 11,
    Ready = 12,
    Unsupported = 13,
    Failed = 14,
    AwaitEnable = 15,
}

/// Abstract hardware body operations invoked by `ProfileSwitch::step`.
pub trait ProfileBody {
    fn read_profile(&mut self) -> ProfileState;
    fn body_posture(&self) -> Posture;
    fn body_tilt_deg(&self) -> Option<f64> {
        None
    }
    fn stop(&mut self) -> BodyResult;
    fn act(&mut self, action: BodyAction) -> BodyResult;
    fn motor_power(&mut self, enabled: bool) -> BodyResult;
    fn switch_profile(&mut self, profile: &str) -> BodyResult;
    fn refresh(&mut self) -> BodyResult;
}

fn check_legacy_tilt_gate(body: &dyn ProfileBody) -> Result<(), &'static str> {
    match body.body_tilt_deg() {
        Some(deg) if deg.is_finite() => {
            if deg > LEGACY_SWITCH_MAX_TILT_DEG {
                Err("profile_switch_slope_exceeded")
            } else {
                Ok(())
            }
        }
        _ => Err("profile_switch_tilt_unknown"),
    }
}

fn is_unavailable_reason(reason: &str) -> bool {
    matches!(
        reason,
        "not_found" | "protocol_incompatible" | "invalid_argument" | "profile_unsupported"
    )
}

#[derive(Clone, Debug)]
pub struct ProfileSwitch {
    pub up: String,
    pub down: String,
    pub timing: ProfileTiming,
    pub previous_profile: String,
    pub active_target: String,
    pub stairs_active: bool,
    pub status: ProfileStatus,
    pub stage: ProfileStage,
    last_request_ns: i64,
    debounce_started_ns: i64,
    last_switch_ns: i64,
    next_step_ns: i64,
    stage_started_ns: i64,
    posture_requested: bool,
    stopped: bool,
    posture_changed: bool,
    paused: bool,
    initial_motors_enabled: Option<bool>,
}

impl ProfileSwitch {
    pub fn new(up: impl Into<String>, down: impl Into<String>) -> Self {
        Self::with_timing(up, down, ProfileTiming::default())
    }

    pub fn with_timing(
        up: impl Into<String>,
        down: impl Into<String>,
        timing: ProfileTiming,
    ) -> Self {
        Self {
            up: up.into(),
            down: down.into(),
            timing,
            previous_profile: String::new(),
            active_target: String::new(),
            stairs_active: false,
            status: ProfileStatus::default(),
            stage: ProfileStage::Idle,
            last_request_ns: 0,
            debounce_started_ns: 0,
            last_switch_ns: 0,
            next_step_ns: 0,
            stage_started_ns: 0,
            posture_requested: false,
            stopped: false,
            posture_changed: false,
            paused: false,
            initial_motors_enabled: None,
        }
    }

    pub fn needs_command(&self) -> bool {
        matches!(self.stage, ProfileStage::Failed | ProfileStage::AwaitEnable)
            && self.posture_changed
    }

    /// True only while an actual stop/switch/posture transition is in flight
    /// (or a legacy grounded/disabled failure awaits explicit operator recovery).
    /// Debouncing, Ready, Unsupported, and online-switch fallbacks never block motion.
    pub fn holds_motion(&self) -> bool {
        if matches!(self.stage, ProfileStage::Failed | ProfileStage::AwaitEnable) {
            return self.posture_changed;
        }
        !matches!(
            self.stage,
            ProfileStage::Idle
                | ProfileStage::Debouncing
                | ProfileStage::Ready
                | ProfileStage::Unsupported
        )
    }

    pub fn status(&self) -> &ProfileStatus {
        &self.status
    }

    fn target_for(&self, requirement: &str) -> String {
        match requirement {
            "stairs_up" => self.up.clone(),
            "stairs_down" => self.down.clone(),
            "restore" => self.previous_profile.clone(),
            _ => String::new(),
        }
    }

    pub fn request(&mut self, request: &ProfileRequest, now_ns: i64) {
        if self.needs_command() {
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

        // Keepalive for an active request of the same task and requirement.
        if !matches!(self.stage, ProfileStage::Idle | ProfileStage::Failed)
            && self.status.task_id == request.task_id
            && self.status.requirement == request.requirement
        {
            self.last_request_ns = now_ns;
            if self.paused {
                self.paused = false;
                self.next_step_ns = now_ns;
            }
            return;
        }

        // Never interrupt an active hardware stop/switch sequence mid-flight.
        if self.holds_motion() {
            return;
        }

        let target = self.target_for(&request.requirement);

        // Switchback mid-landing hysteresis: returning to stairs during a pending restore
        // cancels the restore debounce immediately with zero Brainstem RPCs.
        if request.requirement != "restore"
            && self.stairs_active
            && !target.is_empty()
            && self.active_target == target
            && matches!(self.stage, ProfileStage::Debouncing | ProfileStage::Ready)
        {
            self.paused = false;
            self.last_request_ns = now_ns;
            self.stage = ProfileStage::Ready;
            self.status.task_id = request.task_id.clone();
            self.status.requirement = request.requirement.clone();
            self.status.requested_profile = target;
            self.status.phase = "ready".to_string();
            self.status.reason.clear();
            self.next_step_ns = now_ns.saturating_add(self.timing.ready_poll_ns);
            return;
        }

        // Unconfigured stair profiles or restore without a saved pre-stair profile
        // fall back cleanly to unsupported without stopping the robot.
        if target.is_empty() {
            self.paused = false;
            self.last_request_ns = now_ns;
            self.stage = ProfileStage::Unsupported;
            self.status.task_id = request.task_id.clone();
            self.status.requirement = request.requirement.clone();
            self.status.requested_profile.clear();
            self.status.phase = "unsupported".to_string();
            self.status.reason = if request.requirement == "restore" {
                "previous_profile_unknown"
            } else {
                "stair_profile_not_configured"
            }
            .to_string();
            return;
        }

        // Already steady on the exact requested target (e.g. new task_id while on stairs).
        if self.stage == ProfileStage::Ready && self.active_target == target {
            self.paused = false;
            self.last_request_ns = now_ns;
            self.status.task_id = request.task_id.clone();
            self.status.requirement = request.requirement.clone();
            self.status.phase = "ready".to_string();
            self.status.reason.clear();
            return;
        }

        self.paused = false;
        self.last_request_ns = now_ns;
        self.debounce_started_ns = now_ns;
        self.stage_started_ns = now_ns;
        self.next_step_ns = now_ns;
        self.posture_requested = false;
        self.stopped = false;
        self.posture_changed = false;
        self.initial_motors_enabled = None;
        self.stage = ProfileStage::Debouncing;
        self.status.task_id = request.task_id.clone();
        self.status.requirement = request.requirement.clone();
        self.status.requested_profile = target;
        self.status.phase = "waiting".to_string();
        self.status.reason = if request.requirement == "restore" {
            "restore_debounce"
        } else {
            "enter_debounce"
        }
        .to_string();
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
        self.posture_changed = false;
        self.status.phase = "idle".to_string();
        self.status.reason = "explicit_body_command".to_string();
        self.paused = false;
    }

    fn enter_stage(&mut self, next: ProfileStage, now_ns: i64) {
        if self.stage != next {
            self.stage = next;
            self.stage_started_ns = now_ns;
        }
    }

    fn unsupported(&mut self, reason: impl Into<String>) {
        self.stage = ProfileStage::Unsupported;
        self.status.phase = "unsupported".to_string();
        self.status.reason = reason.into();
    }

    fn fail(&mut self, reason: String) {
        self.stage = ProfileStage::Failed;
        self.status.phase = "failed".to_string();
        self.status.reason = reason;
    }

    fn mark_ready(&mut self, now_ns: i64) {
        self.last_switch_ns = now_ns;
        self.active_target = self.status.requested_profile.clone();
        if self.status.requirement == "restore" {
            self.previous_profile.clear();
            self.stairs_active = false;
        } else {
            self.stairs_active = true;
        }
        self.posture_changed = false;
        self.stage = ProfileStage::Ready;
        self.status.phase = "ready".to_string();
        self.status.reason.clear();
        self.next_step_ns = now_ns.saturating_add(self.timing.ready_poll_ns);
    }

    pub fn step(&mut self, body: &mut dyn ProfileBody, now_ns: i64, zero_command: bool) {
        if self.paused
            || matches!(
                self.stage,
                ProfileStage::Idle
                    | ProfileStage::Unsupported
                    | ProfileStage::Failed
                    | ProfileStage::AwaitEnable
            )
        {
            return;
        }

        if self.stage == ProfileStage::Debouncing {
            let since_req = now_ns.saturating_sub(self.last_request_ns);
            if since_req > self.timing.request_timeout_ns {
                if self.stairs_active && self.status.requirement == "restore" {
                    self.stage = ProfileStage::Ready;
                    self.status.requirement = "stairs_up".to_string();
                    self.status.requested_profile = self.active_target.clone();
                    self.status.phase = "ready".to_string();
                    self.status.reason.clear();
                    self.next_step_ns = now_ns.saturating_add(self.timing.ready_poll_ns);
                } else {
                    self.stage = ProfileStage::Idle;
                    self.status.task_id.clear();
                    self.status.requirement.clear();
                    self.status.requested_profile.clear();
                    self.status.phase = "idle".to_string();
                    self.status.reason = "debounce_cancelled".to_string();
                }
                return;
            }
            let debounced_ns = now_ns.saturating_sub(self.debounce_started_ns);
            let ready = if self.status.requirement == "restore" {
                let dwelled = self.last_switch_ns == 0
                    || now_ns.saturating_sub(self.last_switch_ns) >= self.timing.min_dwell_ns;
                debounced_ns >= self.timing.restore_debounce_ns && dwelled
            } else {
                debounced_ns >= self.timing.enter_debounce_ns
            };
            if !ready {
                return;
            }
            self.enter_stage(ProfileStage::Inspect, now_ns);
            self.next_step_ns = now_ns;
        }

        if now_ns < self.next_step_ns {
            return;
        }

        if self.stage == ProfileStage::Ready {
            self.next_step_ns = now_ns.saturating_add(self.timing.ready_poll_ns);
            let observed = body.read_profile();
            if observed.supported && observed.fresh && !observed.current.is_empty() {
                self.status.active_profile = observed.current.clone();
                if !self.status.requested_profile.is_empty()
                    && !observed.matches_profile(&self.status.requested_profile)
                {
                    self.stairs_active = false;
                    self.active_target.clear();
                    self.previous_profile.clear();
                    self.fail("profile_changed".to_string());
                }
            }
            return;
        }

        // Before SwitchProfile commits on Brainstem, drop stale requests instead of switching blind.
        if matches!(
            self.stage,
            ProfileStage::Stop | ProfileStage::Ground | ProfileStage::Disable | ProfileStage::ConfirmDisabled
        ) && now_ns.saturating_sub(self.last_request_ns) > self.timing.request_timeout_ns
        {
            self.status.phase = "waiting".to_string();
            self.status.reason = "profile_request_missing".to_string();
            if now_ns.saturating_sub(self.stage_started_ns) >= self.timing.stage_timeout_ns {
                self.fail("profile_request_missing_timeout".to_string());
            } else {
                self.next_step_ns = now_ns.saturating_add(self.timing.poll_step_ns);
            }
            return;
        }

        if self.stage != ProfileStage::Inspect
            && now_ns.saturating_sub(self.stage_started_ns) >= self.timing.stage_timeout_ns
        {
            self.fail("profile_stage_timeout".to_string());
            return;
        }

        self.next_step_ns = now_ns.saturating_add(self.timing.poll_step_ns);

        let observed = body.read_profile();
        if !observed.supported {
            if self.stage == ProfileStage::Inspect {
                self.unsupported(observed.reason);
            } else {
                self.fail(observed.reason);
            }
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
            let target = self.status.requested_profile.clone();
            if target.is_empty() {
                self.unsupported("stair_profile_not_configured");
                return;
            }
            if !observed.matches_profile(&target)
                && !observed.available.iter().any(|p| p == &target)
            {
                self.unsupported("stair_profile_not_installed");
                return;
            }
            if self.previous_profile.is_empty()
                && self.status.requirement != "restore"
                && !observed.matches_profile(&target)
            {
                self.previous_profile = observed.active_label().to_string();
            }
            if observed.matches_profile(&target) {
                if (!observed.requires_disabled || self.initial_motors_enabled.unwrap_or(false))
                    && body.body_posture() == Posture::Standing
                {
                    self.mark_ready(now_ns);
                    return;
                }
                let next = if observed.requires_disabled
                    && !self.initial_motors_enabled.unwrap_or(false)
                {
                    ProfileStage::Enable
                } else {
                    ProfileStage::Stand
                };
                self.enter_stage(next, now_ns);
                self.status.phase = "switching".to_string();
                return;
            }
            if observed.requires_grounded || observed.requires_disabled {
                if let Err(reason) = check_legacy_tilt_gate(body) {
                    self.fail(reason.to_string());
                    return;
                }
            }
            // Enter Stop and return so the driver loop performs a single stop_and_release.
            self.enter_stage(ProfileStage::Stop, now_ns);
            self.status.phase = "switching".to_string();
            return;
        }

        if self.stage == ProfileStage::Stop {
            let fsm_settled = observed.fsm.is_empty()
                || matches!(observed.fsm.as_str(), "standing" | "grounded");
            if !self.stopped {
                if observed.control_free && fsm_settled {
                    self.stopped = true;
                } else {
                    let stopped = body.stop();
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
                    return;
                }
            }
            if !zero_command {
                self.status.phase = "waiting".to_string();
                self.status.reason = "waiting_for_zero_command".to_string();
                return;
            }
            if !fsm_settled {
                self.status.phase = "waiting".to_string();
                self.status.reason = "waiting_for_standing".to_string();
                return;
            }
            let next = if observed.requires_grounded {
                ProfileStage::Ground
            } else if observed.requires_disabled {
                ProfileStage::Disable
            } else {
                ProfileStage::Switch
            };
            self.enter_stage(next, now_ns);
        }

        if self.stage == ProfileStage::Ground {
            self.status.phase = "grounding".to_string();
            if observed.grounded {
                let next = if observed.requires_disabled {
                    ProfileStage::Disable
                } else {
                    ProfileStage::Switch
                };
                self.enter_stage(next, now_ns);
                self.posture_requested = false;
            } else {
                if !self.posture_requested && body.body_posture() != Posture::Transitioning {
                    if let Err(reason) = check_legacy_tilt_gate(body) {
                        self.fail(reason.to_string());
                        return;
                    }
                    self.posture_changed = true;
                    let result = body.act(BodyAction::Sit);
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
                if let Err(reason) = check_legacy_tilt_gate(body) {
                    self.fail(reason.to_string());
                    return;
                }
                self.posture_changed = true;
                let result = body.motor_power(false);
                if !result.ok || !result.transport_ok || !result.accepted {
                    let reason = if result.error.is_empty() {
                        "profile_disable_unconfirmed".to_string()
                    } else {
                        result.error
                    };
                    self.fail(reason);
                    return;
                }
            }
            self.enter_stage(ProfileStage::ConfirmDisabled, now_ns);
            return;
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
            let target = self.status.requested_profile.clone();
            if observed.matches_profile(&target) {
                let next = if observed.requires_disabled {
                    ProfileStage::Enable
                } else {
                    ProfileStage::Stand
                };
                self.enter_stage(next, now_ns);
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
                let result = body.switch_profile(&target);
                if !result.ok || !result.transport_ok || !result.accepted {
                    if !self.posture_changed && is_unavailable_reason(&result.state.reason) {
                        self.unsupported("stair_profile_unavailable");
                    } else {
                        let reason = if !result.state.reason.is_empty() {
                            result.state.reason
                        } else if !result.error.is_empty() {
                            result.error
                        } else {
                            "profile_switch_rejected".to_string()
                        };
                        self.fail(reason);
                    }
                    return;
                }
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
            let next = if observed.requires_disabled {
                ProfileStage::Enable
            } else {
                ProfileStage::Stand
            };
            self.enter_stage(next, now_ns);
            self.posture_requested = false;
        }

        if self.stage == ProfileStage::Enable {
            if self.initial_motors_enabled != Some(true) {
                self.status.phase = "waiting".to_string();
                self.status.reason = "motors_initially_disabled".to_string();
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
            self.posture_changed = true;
            let result = body.motor_power(true);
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
            if posture != Posture::Standing {
                if !self.posture_requested && posture != Posture::Transitioning {
                    self.posture_changed = true;
                    let result = body.act(BodyAction::Stand);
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
            if !ready.ok || !ready.state.ready {
                let reason = if !ready.error.is_empty() {
                    ready.error
                } else {
                    ready.state.reason
                };
                self.fail(reason);
                return;
            }
            self.mark_ready(now_ns);
        }
    }
}
