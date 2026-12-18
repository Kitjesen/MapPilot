//! Autonomous localization-lost recovery state machine (`LostRecovery`) for `navd`.
//!
//! Sequence on localization loss/degradation during active autonomy:
//! 1. `Settling`: command zero velocity and verify the body has physically settled.
//! 2. `CheckingClearance`: verify near-field 360-degree clearance (and not on stairs).
//! 3. `Scanning360`: rotate slowly in place (`<= 0.50 rad/s`) up to 360 degrees with
//!    continuous near-field clearance monitoring and timeout protection.
//! 4. `Relocalizing`: hold stationary and emit a global relocalization request to `slamd`.
//! 5. `Verifying`: require consecutive healthy `TRACKING` frames meeting the confidence
//!    threshold before returning `LostRecoveryAction::Recovered` to seamlessly resume.
//!
//! Any near-field obstruction, stair hazard, or timeout immediately commands zero velocity
//! and transitions to `LostRecoveryPhase::Suspended` with an explicit operator-facing reason.

use std::f64::consts::PI;

use serde_json::{json, Value};

#[derive(Clone, Debug)]
pub struct LostRecoveryConfig {
    pub enabled: bool,
    pub settle_linear_mps: f64,
    pub settle_angular_rad_s: f64,
    pub settle_hold_s: f64,
    pub settle_timeout_s: f64,
    pub min_clearance_m: f64,
    pub scan_yaw_rate_rad_s: f64,
    pub scan_target_rad: f64,
    pub scan_timeout_s: f64,
    pub relocalize_timeout_s: f64,
    pub total_timeout_s: f64,
    pub verify_min_quality: f32,
    pub verify_required_frames: u32,
}

impl Default for LostRecoveryConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            settle_linear_mps: 0.02,
            settle_angular_rad_s: 0.03,
            settle_hold_s: 0.40,
            settle_timeout_s: 3.0,
            min_clearance_m: 0.45,
            scan_yaw_rate_rad_s: 0.35,
            scan_target_rad: 2.0 * PI,
            scan_timeout_s: 25.0,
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
    CheckingClearance,
    Scanning360,
    Relocalizing,
    Verifying,
    Suspended,
}

impl LostRecoveryPhase {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Idle => "IDLE",
            Self::Settling => "SETTLING",
            Self::CheckingClearance => "CHECKING_CLEARANCE",
            Self::Scanning360 => "SCANNING_360",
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
    pub yaw_rad: Option<f64>,
    pub near_field_clear: bool,
    pub near_field_min_clearance_m: Option<f64>,
    pub on_stair: bool,
    pub max_yaw_rate_rad_s: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub enum LostRecoveryAction {
    Idle,
    HoldZero {
        phase: LostRecoveryPhase,
        reason: &'static str,
    },
    RotateScan {
        wz_rad_s: f64,
        scanned_rad: f64,
        target_rad: f64,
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
    last_step_s: Option<f64>,
    last_yaw_rad: Option<f64>,
    scanned_rad: f64,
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
            last_step_s: None,
            last_yaw_rad: None,
            scanned_rad: 0.0,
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
                | LostRecoveryPhase::CheckingClearance
                | LostRecoveryPhase::Scanning360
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

    pub fn scanned_rad(&self) -> f64 {
        self.scanned_rad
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
        self.last_step_s = None;
        self.last_yaw_rad = None;
        self.scanned_rad = 0.0;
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

    fn is_near_field_safe(&self, input: &LostRecoveryInput) -> Result<(), &'static str> {
        if input.on_stair {
            return Err("lost_recovery_on_stair");
        }
        if !input.near_field_clear {
            return Err("lost_recovery_near_field_blocked");
        }
        if let Some(d) = input.near_field_min_clearance_m {
            if !d.is_finite() || d < self.cfg.min_clearance_m {
                return Err("lost_recovery_near_field_blocked");
            }
        }
        Ok(())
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

    fn safe_scan_wz(&self, max_yaw_rate_rad_s: f64) -> f64 {
        let cap = if max_yaw_rate_rad_s.is_finite() && max_yaw_rate_rad_s > 0.0 {
            max_yaw_rate_rad_s.min(0.50)
        } else {
            0.50
        };
        self.cfg.scan_yaw_rate_rad_s.clamp(0.15, cap.max(0.15))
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
        let dt_s = self
            .last_step_s
            .map(|prev| (mono_s - prev).clamp(0.0, 0.5))
            .unwrap_or(0.0);
        self.last_step_s = Some(mono_s);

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
                self.last_yaw_rad = input.yaw_rad;
                self.scanned_rad = 0.0;
                self.relocalize_requested = false;
                self.relocalize_request_id.clear();
                self.healthy_frames = 0;
                self.suspend_reason.clear();
                self.map_frame_jump_seen = false;
                // Evaluate settling immediately on this tick in case robot is already stopped.
                self.step_settling(input)
            }
            LostRecoveryPhase::Settling => self.step_settling(input),
            LostRecoveryPhase::CheckingClearance => self.step_checking_clearance(input),
            LostRecoveryPhase::Scanning360 => self.step_scanning(input, dt_s),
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
                self.phase = LostRecoveryPhase::CheckingClearance;
                self.phase_started_at_s = mono_s;
                return self.step_checking_clearance(input);
            }
        } else {
            self.quiet_since_s = None;
        }
        LostRecoveryAction::HoldZero {
            phase: LostRecoveryPhase::Settling,
            reason: "lost_recovery_settling",
        }
    }

    fn step_checking_clearance(&mut self, input: &LostRecoveryInput) -> LostRecoveryAction {
        let mono_s = input.mono_s;
        if let Err(reason) = self.is_near_field_safe(input) {
            return self.enter_suspended(reason, mono_s);
        }
        self.phase = LostRecoveryPhase::Scanning360;
        self.phase_started_at_s = mono_s;
        self.scanned_rad = 0.0;
        self.last_yaw_rad = input.yaw_rad;
        let wz = self.safe_scan_wz(input.max_yaw_rate_rad_s);
        LostRecoveryAction::RotateScan {
            wz_rad_s: wz,
            scanned_rad: 0.0,
            target_rad: self.cfg.scan_target_rad,
        }
    }

    fn step_scanning(&mut self, input: &LostRecoveryInput, dt_s: f64) -> LostRecoveryAction {
        let mono_s = input.mono_s;
        if let Err(reason) = self.is_near_field_safe(input) {
            return self.enter_suspended(reason, mono_s);
        }
        if (mono_s - self.phase_started_at_s) > self.cfg.scan_timeout_s {
            return self.enter_suspended("lost_recovery_scan_timeout", mono_s);
        }

        // Integrate yaw progress via odom/map yaw delta (handles +/-pi wrap), falling back
        // to measured angular rate when yaw is temporarily absent.
        let delta_rad = match (self.last_yaw_rad, input.yaw_rad) {
            (Some(prev), Some(curr)) if prev.is_finite() && curr.is_finite() => {
                wrap_angle(curr - prev).abs()
            }
            _ if input.measured_angular_rad_s.is_finite() => {
                input.measured_angular_rad_s.abs() * dt_s
            }
            _ => 0.0,
        };
        if input.yaw_rad.is_some_and(f64::is_finite) {
            self.last_yaw_rad = input.yaw_rad;
        }
        self.scanned_rad += delta_rad;

        if self.scanned_rad >= self.cfg.scan_target_rad {
            self.phase = LostRecoveryPhase::Relocalizing;
            self.phase_started_at_s = mono_s;
            self.relocalize_requested = true;
            self.relocalize_request_id = format!("navd-lost-reloc-{}", self.attempt_seq);
            self.healthy_frames = 0;
            return LostRecoveryAction::RequestGlobalRelocalize {
                request_id: self.relocalize_request_id.clone(),
            };
        }

        let wz = self.safe_scan_wz(input.max_yaw_rate_rad_s);
        LostRecoveryAction::RotateScan {
            wz_rad_s: wz,
            scanned_rad: self.scanned_rad,
            target_rad: self.cfg.scan_target_rad,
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
            "scanned_rad": self.scanned_rad,
            "target_rad": self.cfg.scan_target_rad,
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

fn wrap_angle(mut a: f64) -> f64 {
    while a > PI {
        a -= 2.0 * PI;
    }
    while a < -PI {
        a += 2.0 * PI;
    }
    a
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
            yaw_rad: Some(0.0),
            near_field_clear: true,
            near_field_min_clearance_m: Some(1.2),
            on_stair: false,
            max_yaw_rate_rad_s: 1.0,
        }
    }

    #[test]
    fn lost_recovery_succeeds_after_settle_scan_relocalize_and_consecutive_verify() {
        let mut sm = LostRecovery::new(LostRecoveryConfig {
            verify_required_frames: 4,
            verify_min_quality: 0.60,
            ..Default::default()
        });

        // 1. Robot is initially moving when localization drops -> must settle at zero velocity.
        let mut inp = base_input(10.0);
        inp.measured_linear_mps = 0.35;
        assert_eq!(
            sm.step(&inp),
            LostRecoveryAction::HoldZero {
                phase: LostRecoveryPhase::Settling,
                reason: "lost_recovery_settling",
            }
        );
        assert_eq!(sm.phase(), LostRecoveryPhase::Settling);

        // Decelerates to zero and holds for settle_hold_s (0.40s).
        inp.mono_s = 10.2;
        inp.measured_linear_mps = 0.0;
        assert_eq!(
            sm.step(&inp),
            LostRecoveryAction::HoldZero {
                phase: LostRecoveryPhase::Settling,
                reason: "lost_recovery_settling",
            }
        );

        // Settled -> clearance OK -> begins slow 360-deg in-place scan.
        inp.mono_s = 10.65;
        match sm.step(&inp) {
            LostRecoveryAction::RotateScan { wz_rad_s, .. } => {
                assert!(wz_rad_s > 0.0 && wz_rad_s <= 0.50, "wz={wz_rad_s}");
            }
            other => panic!("expected RotateScan, got {other:?}"),
        }
        assert_eq!(sm.phase(), LostRecoveryPhase::Scanning360);

        // 2. Rotate through full 360 degrees across +/-pi wrap.
        let mut t = 10.65;
        let mut yaw = 0.0_f64;
        let mut reloc_req_id = None;
        for _ in 0..80 {
            t += 0.25;
            yaw = wrap_angle(yaw + 0.35 * 0.25);
            inp.mono_s = t;
            inp.yaw_rad = Some(yaw);
            inp.measured_angular_rad_s = 0.35;
            match sm.step(&inp) {
                LostRecoveryAction::RotateScan { wz_rad_s, .. } => {
                    assert!((wz_rad_s - 0.35).abs() < 1e-6);
                }
                LostRecoveryAction::RequestGlobalRelocalize { request_id } => {
                    reloc_req_id = Some(request_id);
                    break;
                }
                other => panic!("unexpected action during scan: {other:?}"),
            }
        }
        assert!(
            reloc_req_id.is_some(),
            "expected global relocalization trigger after 360-deg scan"
        );
        assert_eq!(sm.phase(), LostRecoveryPhase::Relocalizing);
        assert!(sm.expects_map_frame_jump());

        // 3. Relocalization causes map_frame_jump, then 1 low-quality frame (must not count),
        //    then 2 good frames, then 1 dip (resets streak), then 4 consecutive good frames -> Recovered!
        sm.on_map_frame_jump();
        t += 0.5;
        inp.mono_s = t;
        inp.measured_angular_rad_s = 0.0;
        inp.localization_lost_or_degraded = false;
        inp.localization_tracking = true;
        inp.localization_quality = Some(0.40); // below 0.60 threshold
        assert_eq!(
            sm.step(&inp),
            LostRecoveryAction::HoldZero {
                phase: LostRecoveryPhase::Relocalizing,
                reason: "lost_recovery_relocalizing",
            }
        );

        // Two healthy frames, then a quality drop resets counter.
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

        // Now 4 consecutive healthy frames complete verification -> Recovered!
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
    fn lost_recovery_aborts_and_suspends_when_near_field_blocked() {
        // Case A: blocked immediately at clearance check before rotating.
        let mut sm = LostRecovery::default();
        let mut inp = base_input(1.0);
        inp.near_field_clear = false;
        inp.near_field_min_clearance_m = Some(0.20);
        let _ = sm.step(&inp); // starts Settling
        inp.mono_s = 1.5;
        assert_eq!(
            sm.step(&inp),
            LostRecoveryAction::Suspended {
                reason: "lost_recovery_near_field_blocked".to_owned(),
            }
        );
        assert!(sm.is_suspended());
        assert_eq!(sm.suspend_reason(), "lost_recovery_near_field_blocked");

        // Case B: obstacle enters near-field mid-scan -> aborts scan immediately.
        let mut sm2 = LostRecovery::default();
        let mut inp2 = base_input(10.0);
        let _ = sm2.step(&inp2);
        inp2.mono_s = 10.5;
        assert!(matches!(sm2.step(&inp2), LostRecoveryAction::RotateScan { .. }));

        inp2.mono_s = 11.0;
        inp2.yaw_rad = Some(0.2);
        inp2.near_field_min_clearance_m = Some(0.30); // below 0.45m min clearance
        assert_eq!(
            sm2.step(&inp2),
            LostRecoveryAction::Suspended {
                reason: "lost_recovery_near_field_blocked".to_owned(),
            }
        );
        assert!(sm2.is_suspended());

        // Case C: on stairs -> refuses in-place spin safely.
        let mut sm3 = LostRecovery::default();
        let mut inp3 = base_input(20.0);
        inp3.on_stair = true;
        let _ = sm3.step(&inp3);
        inp3.mono_s = 20.5;
        assert_eq!(
            sm3.step(&inp3),
            LostRecoveryAction::Suspended {
                reason: "lost_recovery_on_stair".to_owned(),
            }
        );
    }

    #[test]
    fn lost_recovery_suspends_on_scan_and_relocalize_timeouts() {
        // Case A: scan timeout (yaw never progresses enough within scan_timeout_s).
        let mut sm_scan = LostRecovery::new(LostRecoveryConfig {
            scan_timeout_s: 5.0,
            ..Default::default()
        });
        let mut inp = base_input(0.0);
        let _ = sm_scan.step(&inp);
        inp.mono_s = 0.5;
        assert!(matches!(
            sm_scan.step(&inp),
            LostRecoveryAction::RotateScan { .. }
        ));
        inp.mono_s = 6.0;
        assert_eq!(
            sm_scan.step(&inp),
            LostRecoveryAction::Suspended {
                reason: "lost_recovery_scan_timeout".to_owned(),
            }
        );
        assert!(sm_scan.is_suspended());

        // Case B: relocalization timeout (confidence never recovers after 360-deg scan).
        let mut sm_reloc = LostRecovery::new(LostRecoveryConfig {
            scan_target_rad: 1.0,
            relocalize_timeout_s: 4.0,
            total_timeout_s: 30.0,
            ..Default::default()
        });
        let mut inp2 = base_input(100.0);
        let _ = sm_reloc.step(&inp2);
        inp2.mono_s = 100.5;
        assert!(matches!(
            sm_reloc.step(&inp2),
            LostRecoveryAction::RotateScan { .. }
        ));
        inp2.mono_s = 101.0;
        inp2.yaw_rad = Some(1.2);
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
        inp2.mono_s = 105.5;
        assert_eq!(
            sm_reloc.step(&inp2),
            LostRecoveryAction::Suspended {
                reason: "lost_recovery_relocalize_timeout".to_owned(),
            }
        );
        assert!(sm_reloc.is_suspended());
    }
}
