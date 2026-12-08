
use lingtu_nav_core::control::LtNavTwist;
use lingtu_zenoh_bus::generated::{enums, messages as msg};

use crate::client::now_header;

use super::tracker::twist_to_msg;

/// Returns operator authority tier: physical RC (`yunzhuo:*`) unconditionally
/// outranks software teleop clients (`web:*`, API, etc.).
pub fn operator_source_priority(source_id: &str) -> u8 {
    let lower = source_id.trim().to_ascii_lowercase();
    if lower.starts_with("yunzhuo:") || lower == "yunzhuo" {
        2
    } else {
        1
    }
}

#[derive(Default)]
pub struct OperatorAuthority {
    pub active_source_id: String,
    pub active_source_epoch: u64,
    pub has_authority: bool,
    pub holding: bool,
    pub lease_deadline_s: f64,
    pub last_sample_seq: u64,
    pub admitted_seq: u64,
    pub last_sample_at_s: f64,
    pub sample_budget_s: f64,
    pub has_sample: bool,
    pub sample_deadman: bool,
    pub sample_manual_mode: bool,
    pub sample_twist: LtNavTwist,
    pub authority_reason: String,
    pub input_gate_reason: String,
}

impl OperatorAuthority {
    pub fn handle_control(
        &mut self,
        req: &msg::OperatorMotionControl,
        now_s: f64,
        control_mode: i32,
        allow_autonomy_takeover: bool,
        estop: bool,
        final_output_seq: u64,
    ) -> msg::OperatorMotionAck {
        let mut accepted = false;
        let reason;

        if req.source_id.trim().is_empty() {
            reason = "empty_source_id".to_owned();
        } else {
            match req.action {
                enums::OperatorMotionAction::CLAIM => {
                    if estop {
                        reason = "estop_active".to_owned();
                    } else if control_mode == enums::NavigationControlMode::AUTONOMY
                        && !allow_autonomy_takeover
                    {
                        reason = "autonomy_takeover_disabled".to_owned();
                    } else {
                        let active_lease = self.has_authority && now_s < self.lease_deadline_s;
                        let same_source = self.active_source_id == req.source_id;
                        let req_prio = operator_source_priority(&req.source_id);
                        let active_prio = operator_source_priority(&self.active_source_id);
                        // Allow same-tier software handoff when current owner is stationary or
                        // explicitly taken over; physical RC (priority 2) is never preemptable.
                        let explicit_takeover =
                            req.reason == "takeover" || req.request_id.contains(":takeover:");
                        let peer_handoff = !same_source
                            && req_prio == active_prio
                            && (self.is_stationary(now_s) || explicit_takeover);
                        let higher_prio = !same_source && req_prio > active_prio;
                        let blocked = active_lease
                            && ((same_source && req.source_epoch < self.active_source_epoch)
                                || (!same_source && !higher_prio && !peer_handoff));
                        if blocked {
                            reason = format!("authority_held_by:{}", self.active_source_id);
                        } else {
                            let preempted = active_lease && higher_prio;
                            let ttl_ms = if req.lease_ttl_ms == 0 {
                                1500
                            } else {
                                req.lease_ttl_ms.clamp(100, 60_000)
                            };
                            let session_changed = !self.has_authority
                                || !same_source
                                || self.active_source_epoch != req.source_epoch;
                            if session_changed {
                                self.has_sample = false;
                                self.last_sample_seq = 0;
                                self.last_sample_at_s = 0.0;
                                self.sample_deadman = false;
                                self.sample_manual_mode = false;
                                self.sample_twist = LtNavTwist::default();
                            }
                            self.active_source_id = req.source_id.clone();
                            self.active_source_epoch = req.source_epoch;
                            self.has_authority = true;
                            self.holding = false;
                            self.lease_deadline_s = now_s + (ttl_ms as f64) * 1e-3;
                            self.admitted_seq = req.source_sequence;
                            let claim_reason = if preempted {
                                "preempted_by_higher_priority"
                            } else {
                                "claimed"
                            };
                            self.authority_reason = claim_reason.to_owned();
                            accepted = true;
                            reason = claim_reason.to_owned();
                        }
                    }
                }
                enums::OperatorMotionAction::HOLD => {
                    if self.matches_active(&req.source_id, req.source_epoch) {
                        self.holding = true;
                        self.sample_twist = LtNavTwist::default();
                        self.admitted_seq = req.source_sequence;
                        self.authority_reason = "holding".to_owned();
                        accepted = true;
                        reason = "holding".to_owned();
                    } else if !self.has_authority {
                        // Lease already expired and output is zero; acknowledge idempotently.
                        self.admitted_seq = req.source_sequence;
                        accepted = true;
                        reason = "hold_no_motion".to_owned();
                    } else {
                        reason = "not_authority_owner".to_owned();
                    }
                }
                enums::OperatorMotionAction::RELEASE => {
                    if !self.has_authority
                        || self.matches_active(&req.source_id, req.source_epoch)
                    {
                        self.clear("released");
                        self.admitted_seq = req.source_sequence;
                        accepted = true;
                        reason = "released".to_owned();
                    } else {
                        reason = "not_authority_owner".to_owned();
                    }
                }
                _ => {
                    reason = "unknown_operator_action".to_owned();
                }
            }
        }

        msg::OperatorMotionAck {
            header: now_header("map"),
            source_id: req.source_id.clone(),
            source_epoch: req.source_epoch,
            source_sequence: req.source_sequence,
            request_id: req.request_id.clone(),
            action: req.action,
            accepted,
            reason,
            accepted_sequence: self.admitted_seq,
            final_output_sequence: final_output_seq,
        }
    }

    pub fn handle_sample(
        &mut self,
        sample: &msg::OperatorMotionSample,
        now_s: f64,
        default_budget_s: f64,
        estop: bool,
    ) {
        if estop || !self.has_authority || !self.matches_active(&sample.source_id, sample.source_epoch) {
            return;
        }
        if sample.source_sequence < self.last_sample_seq && self.has_sample {
            return;
        }
        let vx = sample.velocity.linear.x;
        let vy = sample.velocity.linear.y;
        let wz = sample.velocity.angular.z;
        if !vx.is_finite() || !vy.is_finite() || !wz.is_finite() {
            return;
        }
        self.last_sample_seq = sample.source_sequence;
        self.last_sample_at_s = now_s;
        self.sample_budget_s = if sample.freshness_budget_ms > 0 {
            (sample.freshness_budget_ms as f64 * 1e-3).clamp(0.05, 5.0)
        } else {
            default_budget_s.max(0.1)
        };
        self.has_sample = true;
        self.sample_deadman = sample.deadman;
        self.sample_manual_mode = sample.manual_mode;
        self.sample_twist = LtNavTwist { vx, vy, wz };
        // Refresh lease gently while deadman samples flow within existing lease window.
        if now_s < self.lease_deadline_s {
            self.lease_deadline_s = self.lease_deadline_s.max(now_s + self.sample_budget_s + 0.5);
        }
    }

    pub fn clear(&mut self, reason: &str) {
        self.has_authority = false;
        self.holding = false;
        self.has_sample = false;
        self.last_sample_seq = 0;
        self.last_sample_at_s = 0.0;
        self.sample_deadman = false;
        self.sample_manual_mode = false;
        self.sample_twist = LtNavTwist::default();
        self.authority_reason = reason.to_owned();
        self.input_gate_reason = reason.to_owned();
    }

    pub fn evaluate(&mut self, now_s: f64) -> Option<(LtNavTwist, bool)> {
        if !self.has_authority {
            self.input_gate_reason = "no_authority".to_owned();
            return None;
        }
        if now_s > self.lease_deadline_s {
            self.clear("lease_expired");
            return None;
        }
        if self.holding {
            self.input_gate_reason = "holding".to_owned();
            return Some((LtNavTwist::default(), false));
        }
        if !self.has_sample {
            self.input_gate_reason = "waiting_sample".to_owned();
            return Some((LtNavTwist::default(), false));
        }
        if now_s - self.last_sample_at_s > self.sample_budget_s {
            self.input_gate_reason = "sample_stale".to_owned();
            return Some((LtNavTwist::default(), false));
        }
        if !self.sample_deadman {
            self.input_gate_reason = "deadman_released".to_owned();
            return Some((LtNavTwist::default(), false));
        }
        self.input_gate_reason = "active".to_owned();
        Some((self.sample_twist, self.sample_manual_mode))
    }

    pub fn status_msg(
        &self,
        teleop_out: LtNavTwist,
        final_out: LtNavTwist,
        final_output_seq: u64,
    ) -> msg::OperatorMotionStatus {
        msg::OperatorMotionStatus {
            header: now_header("map"),
            active_source_id: self.active_source_id.clone(),
            active_source_epoch: self.active_source_epoch,
            has_active_authority: self.has_authority,
            holding: self.holding,
            has_active_sample: self.has_sample,
            last_sample_sequence: self.last_sample_seq,
            admitted_sequence: self.admitted_seq,
            final_output_sequence: final_output_seq,
            authority_reason: self.authority_reason.clone(),
            input_gate_reason: self.input_gate_reason.clone(),
            teleop_output: twist_to_msg(teleop_out),
            final_cmd_vel: twist_to_msg(final_out),
        }
    }

    fn is_stationary(&self, now_s: f64) -> bool {
        self.holding
            || !self.has_sample
            || !self.sample_deadman
            || (now_s - self.last_sample_at_s > self.sample_budget_s)
            || (self.sample_twist.vx.abs() <= 1e-6
                && self.sample_twist.vy.abs() <= 1e-6
                && self.sample_twist.wz.abs() <= 1e-6)
    }

    fn matches_active(&self, source_id: &str, source_epoch: u64) -> bool {
        self.has_authority
            && self.active_source_id == source_id
            && self.active_source_epoch == source_epoch
    }
}

// ============================================================================
// Live Rolling Segment A* Planner (over ExplorationExecutionGrid)
// ============================================================================

