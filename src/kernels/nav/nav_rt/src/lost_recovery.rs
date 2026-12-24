//! Stationary localization-lost recovery state machine (`LostRecovery`) for `navd`.
//!
//! Sequence on localization loss/degradation during active autonomy:
//! 1. `Settling`: command zero velocity and verify the body has physically settled.
//! 2. `Relocalizing`: hold stationary and emit a global relocalization request to `slamd`
//!    (never autonomously spinning the quadruped chassis in place).
//! 3. `Verifying`: require consecutive healthy `TRACKING` frames meeting the confidence
//!    threshold before returning `LostRecoveryAction::Recovered` to seamlessly resume.
//!
//! Any timeout immediately commands zero velocity and transitions to
//! `LostRecoveryPhase::Suspended` with an explicit operator-facing reason.

use serde_json::{json, Value};

#[derive(Clone, Debug)]
pub struct LostRecoveryConfig {
    pub enabled: bool,
    pub settle_linear_mps: f64,
    pub settle_angular_rad_s: f64,
    pub settle_hold_s: f64,
    pub settle_timeout_s: f64,
    pub relocalize_timeout_s: f64,
    pub total_timeout_s: f64,
    pub verify_min_quality: f32,
    pub verify_required_frames: u32,
}

impl Default for LostRecoveryConfig {
    fn default() -> Self {
        Self {
            // Opt-in only: momentary localization/TF hiccups hold zero and auto-resume
            // without automatically pausing missions.
            enabled: false,
            settle_linear_mps: 0.02,
            settle_angular_rad_s: 0.03,
            settle_hold_s: 0.40,
            settle_timeout_s: 3.0,
            relocalize_timeout_s: 20.0,
            total_timeout_s: 45.0,
            verify_min_quality: 0.55,
            verify_required_frames: 5,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LostRecoveryPhase {
    #[default]
    Idle,
    Settling,
    Relocalizing,
    Verifying,
    Suspended,
}

impl LostRecoveryPhase {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Idle => "IDLE",
            Self::Settling => "SETTLING",
            Self::Relocalizing => "RELOCALIZING",
            Self::Verifying => "VERIFYING",
            Self::Suspended => "SUSPENDED",
        }
    }
}

#[derive(Clone, Debug)]
pub struct LostRecoveryInput {
    pub mono_s: f64,
    pub task_active: bool,
    pub localization_lost_or_degraded: bool,
    pub localization_tracking: bool,
    pub localization_quality: Option<f32>,
    pub measured_linear_mps: f64,
    pub measured_angular_rad_s: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub enum LostRecoveryAction {
    Idle,
    HoldZero {
        phase: LostRecoveryPhase,
        reason: &'static str,
    },
    RequestGlobalRelocalize {
        request_id: String,
    },
    Recovered,
    Suspended {
        reason: String,
    },
}

#[derive(Clone, Debug)]
pub struct LostRecovery {
    cfg: LostRecoveryConfig,
    phase: LostRecoveryPhase,
    started_at_s: f64,
    phase_started_at_s: f64,
    quiet_since_s: Option<f64>,
    relocalize_requested: bool,
    relocalize_request_id: String,
    healthy_frames: u32,
    suspend_reason: String,
    attempt_seq: u64,
    map_frame_jump_seen: bool,
}

impl Default for LostRecovery {
    fn default() -> Self {
        Self::new(LostRecoveryConfig::default())
    }
}

impl LostRecovery {
    pub fn new(cfg: LostRecoveryConfig) -> Self {
        Self {
            cfg,
            phase: LostRecoveryPhase::Idle,
            started_at_s: 0.0,
            phase_started_at_s: 0.0,
            quiet_since_s: None,
            relocalize_requested: false,
            relocalize_request_id: String::new(),
            healthy_frames: 0,
            suspend_reason: String::new(),
            attempt_seq: 0,
            map_frame_jump_seen: false,
        }
    }

    pub fn config(&self) -> &LostRecoveryConfig {
        &self.cfg
    }

    pub fn phase(&self) -> LostRecoveryPhase {
        self.phase
    }

    pub fn is_active(&self) -> bool {
        matches!(
            self.phase,
            LostRecoveryPhase::Settling
                | LostRecoveryPhase::Relocalizing
                | LostRecoveryPhase::Verifying
        )
    }

    pub fn is_suspended(&self) -> bool {
        self.phase == LostRecoveryPhase::Suspended
    }

    /// True while global relocalization is in flight and a `map->odom` TF jump is expected
    /// rather than an unexpected fault that should cancel the suspended task.
    pub fn expects_map_frame_jump(&self) -> bool {
        matches!(
            self.phase,
            LostRecoveryPhase::Relocalizing | LostRecoveryPhase::Verifying
        )
    }

    pub fn suspend_reason(&self) -> &str {
        &self.suspend_reason
    }

    pub fn healthy_frames(&self) -> u32 {
        self.healthy_frames
    }

    pub fn on_map_frame_jump(&mut self) {
        if self.expects_map_frame_jump() {
            self.map_frame_jump_seen = true;
            self.healthy_frames = 0;
        }
    }

    pub fn reset(&mut self) {
        self.phase = LostRecoveryPhase::Idle;
        self.started_at_s = 0.0;
        self.phase_started_at_s = 0.0;
        self.quiet_since_s = None;
        self.relocalize_requested = false;
        self.relocalize_request_id.clear();
        self.healthy_frames = 0;
        self.suspend_reason.clear();
        self.map_frame_jump_seen = false;
    }

    fn enter_suspended(&mut self, reason: &str, mono_s: f64) -> LostRecoveryAction {
        self.phase = LostRecoveryPhase::Suspended;
        self.phase_started_at_s = mono_s;
        self.suspend_reason = reason.to_owned();
        self.healthy_frames = 0;
        LostRecoveryAction::Suspended {
            reason: self.suspend_reason.clone(),
        }
    }

    fn is_frame_healthy(&self, input: &LostRecoveryInput) -> bool {
        if !input.localization_tracking || input.localization_lost_or_degraded {
            return false;
        }
        match input.localization_quality {
            Some(q) => q.is_finite() && q >= self.cfg.verify_min_quality,
            None => false,
        }
    }

    pub fn step(&mut self, input: &LostRecoveryInput) -> LostRecoveryAction {
        if !self.cfg.enabled {
            if self.phase != LostRecoveryPhase::Idle {
                self.reset();
            }
            return LostRecoveryAction::Idle;
        }
        if !input.task_active {
            if self.phase != LostRecoveryPhase::Idle {
                self.reset();
            }
            return LostRecoveryAction::Idle;
        }

        let mono_s = input.mono_s;

        // Overall recovery timeout guard across all active phases.
        if self.is_active() && (mono_s - self.started_at_s) > self.cfg.total_timeout_s {
            return self.enter_suspended("lost_recovery_timeout", mono_s);
        }

        match self.phase {
            LostRecoveryPhase::Idle => {
                if !input.localization_lost_or_degraded {
                    return LostRecoveryAction::Idle;
                }
                self.attempt_seq = self.attempt_seq.saturating_add(1);
                self.phase = LostRecoveryPhase::Settling;
                self.started_at_s = mono_s;
                self.phase_started_at_s = mono_s;
                self.quiet_since_s = None;
                self.relocalize_requested = false;
                self.relocalize_request_id.clear();
                self.healthy_frames = 0;
                self.suspend_reason.clear();
                self.map_frame_jump_seen = false;
                self.step_settling(input)
            }
            LostRecoveryPhase::Settling => self.step_settling(input),
            LostRecoveryPhase::Relocalizing => self.step_relocalizing(input),
            LostRecoveryPhase::Verifying => self.step_verifying(input),
            LostRecoveryPhase::Suspended => LostRecoveryAction::Suspended {
                reason: self.suspend_reason.clone(),
            },
        }
    }

    fn step_settling(&mut self, input: &LostRecoveryInput) -> LostRecoveryAction {
        let mono_s = input.mono_s;
        if (mono_s - self.phase_started_at_s) > self.cfg.settle_timeout_s {
            return self.enter_suspended("lost_recovery_settle_timeout", mono_s);
        }
        let lin_quiet = input.measured_linear_mps.is_finite()
            && input.measured_linear_mps.abs() <= self.cfg.settle_linear_mps;
        let ang_quiet = input.measured_angular_rad_s.is_finite()
            && input.measured_angular_rad_s.abs() <= self.cfg.settle_angular_rad_s;
        if lin_quiet && ang_quiet {
            let since = *self.quiet_since_s.get_or_insert(mono_s);
            if (mono_s - since) >= self.cfg.settle_hold_s {
                self.phase = LostRecoveryPhase::Relocalizing;
                self.phase_started_at_s = mono_s;
                self.relocalize_requested = true;
                self.relocalize_request_id = format!("navd-lost-reloc-{}", self.attempt_seq);
                self.healthy_frames = 0;
                return LostRecoveryAction::RequestGlobalRelocalize {
                    request_id: self.relocalize_request_id.clone(),
                };
            }
        } else {
            self.quiet_since_s = None;
        }
        LostRecoveryAction::HoldZero {
            phase: LostRecoveryPhase::Settling,
            reason: "lost_recovery_settling",
        }
    }

    fn step_relocalizing(&mut self, input: &LostRecoveryInput) -> LostRecoveryAction {
        let mono_s = input.mono_s;
        if (mono_s - self.phase_started_at_s) > self.cfg.relocalize_timeout_s {
            return self.enter_suspended("lost_recovery_relocalize_timeout", mono_s);
        }
        if self.is_frame_healthy(input) {
            self.healthy_frames = 1;
            if self.healthy_frames >= self.cfg.verify_required_frames.max(1) {
                self.reset();
                return LostRecoveryAction::Recovered;
            }
            self.phase = LostRecoveryPhase::Verifying;
            return LostRecoveryAction::HoldZero {
                phase: LostRecoveryPhase::Verifying,
                reason: "lost_recovery_verifying",
            };
        }
        LostRecoveryAction::HoldZero {
            phase: LostRecoveryPhase::Relocalizing,
            reason: "lost_recovery_relocalizing",
        }
    }

    fn step_verifying(&mut self, input: &LostRecoveryInput) -> LostRecoveryAction {
        let mono_s = input.mono_s;
        if (mono_s - self.phase_started_at_s) > self.cfg.relocalize_timeout_s {
            return self.enter_suspended("lost_recovery_relocalize_timeout", mono_s);
        }
        if self.is_frame_healthy(input) {
            self.healthy_frames = self.healthy_frames.saturating_add(1);
            if self.healthy_frames >= self.cfg.verify_required_frames.max(1) {
                self.reset();
                return LostRecoveryAction::Recovered;
            }
            LostRecoveryAction::HoldZero {
                phase: LostRecoveryPhase::Verifying,
                reason: "lost_recovery_verifying",
            }
        } else {
            self.healthy_frames = 0;
            self.phase = LostRecoveryPhase::Relocalizing;
            LostRecoveryAction::HoldZero {
                phase: LostRecoveryPhase::Relocalizing,
                reason: "lost_recovery_relocalizing",
            }
        }
    }

    pub fn status_json(&self, mono_s: f64) -> Value {
        let elapsed_s = if self.is_active() {
            (mono_s - self.started_at_s).max(0.0)
        } else {
            0.0
        };
        json!({
            "enabled": self.cfg.enabled,
            "phase": self.phase.as_str(),
            "active": self.is_active(),
            "suspended": self.is_suspended(),
            "reason": self.suspend_reason,
            "relocalize_requested": self.relocalize_requested,
            "relocalize_request_id": self.relocalize_request_id,
            "healthy_frames": self.healthy_frames,
            "required_frames": self.cfg.verify_required_frames,
            "attempts": self.attempt_seq,
            "elapsed_s": elapsed_s,
            "map_frame_jump_seen": self.map_frame_jump_seen,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base_input(mono_s: f64) -> LostRecoveryInput {
        LostRecoveryInput {
            mono_s,
            task_active: true,
            localization_lost_or_degraded: true,
            localization_tracking: false,
            localization_quality: Some(0.10),
            measured_linear_mps: 0.0,
            measured_angular_rad_s: 0.0,
        }
    }

    #[test]
    fn lost_recovery_succeeds_stationary_settle_relocalize_and_verify() {
        let mut sm = LostRecovery::new(LostRecoveryConfig {
            enabled: true,
            verify_required_frames: 4,
            verify_min_quality: 0.60,
            ..Default::default()
        });

        let mut inp = base_input(10.0);
        inp.measured_linear_mps = 0.35;
        assert_eq!(
            sm.step(&inp),
            LostRecoveryAction::HoldZero {
                phase: LostRecoveryPhase::Settling,
                reason: "lost_recovery_settling",
            }
        );

        inp.mono_s = 10.2;
        inp.measured_linear_mps = 0.0;
        assert_eq!(
            sm.step(&inp),
            LostRecoveryAction::HoldZero {
                phase: LostRecoveryPhase::Settling,
                reason: "lost_recovery_settling",
            }
        );

        // Settled -> directly requests global relocalization while holding stationary.
        inp.mono_s = 10.65;
        assert!(matches!(
            sm.step(&inp),
            LostRecoveryAction::RequestGlobalRelocalize { .. }
        ));
        assert_eq!(sm.phase(), LostRecoveryPhase::Relocalizing);
        assert!(sm.expects_map_frame_jump());

        sm.on_map_frame_jump();
        let mut t = 11.15;
        inp.mono_s = t;
        inp.localization_lost_or_degraded = false;
        inp.localization_tracking = true;
        inp.localization_quality = Some(0.40);
        assert_eq!(
            sm.step(&inp),
            LostRecoveryAction::HoldZero {
                phase: LostRecoveryPhase::Relocalizing,
                reason: "lost_recovery_relocalizing",
            }
        );

        for _ in 0..2 {
            t += 0.1;
            inp.mono_s = t;
            inp.localization_quality = Some(0.82);
            assert_eq!(
                sm.step(&inp),
                LostRecoveryAction::HoldZero {
                    phase: LostRecoveryPhase::Verifying,
                    reason: "lost_recovery_verifying",
                }
            );
        }
        assert_eq!(sm.healthy_frames(), 2);

        t += 0.1;
        inp.mono_s = t;
        inp.localization_quality = Some(0.30);
        assert_eq!(
            sm.step(&inp),
            LostRecoveryAction::HoldZero {
                phase: LostRecoveryPhase::Relocalizing,
                reason: "lost_recovery_relocalizing",
            }
        );
        assert_eq!(sm.healthy_frames(), 0);

        for k in 1..=3 {
            t += 0.1;
            inp.mono_s = t;
            inp.localization_quality = Some(0.88);
            assert_eq!(
                sm.step(&inp),
                LostRecoveryAction::HoldZero {
                    phase: LostRecoveryPhase::Verifying,
                    reason: "lost_recovery_verifying",
                }
            );
            assert_eq!(sm.healthy_frames(), k);
        }
        t += 0.1;
        inp.mono_s = t;
        inp.localization_quality = Some(0.90);
        assert_eq!(sm.step(&inp), LostRecoveryAction::Recovered);
        assert_eq!(sm.phase(), LostRecoveryPhase::Idle);
    }

    #[test]
    fn lost_recovery_suspends_on_settle_and_relocalize_timeouts() {
        let mut sm_settle = LostRecovery::new(LostRecoveryConfig {
            enabled: true,
            settle_timeout_s: 2.0,
            ..Default::default()
        });
        let mut inp = base_input(0.0);
        inp.measured_linear_mps = 0.5;
        let _ = sm_settle.step(&inp);
        inp.mono_s = 2.5;
        assert_eq!(
            sm_settle.step(&inp),
            LostRecoveryAction::Suspended {
                reason: "lost_recovery_settle_timeout".to_owned(),
            }
        );
        assert!(sm_settle.is_suspended());

        let mut sm_reloc = LostRecovery::new(LostRecoveryConfig {
            enabled: true,
            relocalize_timeout_s: 4.0,
            total_timeout_s: 30.0,
            ..Default::default()
        });
        let mut inp2 = base_input(100.0);
        let _ = sm_reloc.step(&inp2);
        inp2.mono_s = 100.5;
        assert!(matches!(
            sm_reloc.step(&inp2),
            LostRecoveryAction::RequestGlobalRelocalize { .. }
        ));
        inp2.mono_s = 103.0;
        assert_eq!(
            sm_reloc.step(&inp2),
            LostRecoveryAction::HoldZero {
                phase: LostRecoveryPhase::Relocalizing,
                reason: "lost_recovery_relocalizing",
            }
        );
        inp2.mono_s = 105.0;
        assert_eq!(
            sm_reloc.step(&inp2),
            LostRecoveryAction::Suspended {
                reason: "lost_recovery_relocalize_timeout".to_owned(),
            }
        );
        assert!(sm_reloc.is_suspended());
    }
}
