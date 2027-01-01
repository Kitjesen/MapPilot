//! Runtime stop confirmation, request idempotency cache, and localization gate.

use super::*;

pub const SETTLED_LINEAR_SPEED_MPS: f64 = 0.02;
pub const SETTLED_ANGULAR_SPEED_RAD_S: f64 = 0.03;
pub const SETTLED_HOLD_DURATION_S: f64 = 0.40;
// Maximum allowed gap between consecutive quiet odometry samples before
// resetting the settling timer; must stay below `SETTLED_HOLD_DURATION_S`.
pub const SETTLED_ODOM_MAX_GAP_S: f64 = 0.35;
// Transient non-map-ICP DEGRADED grace window after prior TRACKING before failing closed.
const TRANSIENT_DEGRADED_GRACE_S: f64 = 10.0;

/// Freshness- and sequence-correlated motion stop confirmation evidence.
/// Defaults fail-closed (`driver_zero_output = false`) until a fresh driver
/// confirmation arrives after a zero-velocity command is published.
/// Also tracks measured body velocity for Level-2 physical-settling proof.
#[derive(Clone, Debug, Default)]
pub struct StopEvidence {
    pub request_id: String,
    pub driver_seen: bool,
    pub driver_zero_output: bool,
    pub driver_ready: bool,
    pub driver_connected: bool,
    pub driver_motors_enabled: bool,
    pub driver_lease_valid: bool,
    pub driver_state_at_s: f64,
    pub driver_accepted_seq: u64,
    pub driver_sample_count: u64,
    pub zero_cmd_published: bool,
    pub zero_cmd_driver_count: u64,
    pub last_nonzero_driver_seq: Option<u64>,
    pub odom_seen: bool,
    pub odom_at_s: f64,
    pub measured_linear_mps: f64,
    pub measured_angular_rad_s: f64,
    pub quiet_since_s: Option<f64>,
}

impl StopEvidence {
    pub fn on_driver_state(&mut self, ds: &msg::DriverControlState, mono_s: f64) {
        self.driver_seen = true;
        self.driver_state_at_s = mono_s;
        self.driver_connected = ds.connected;
        self.driver_motors_enabled = ds.motors_enabled;
        if !ds.connected {
            (self.driver_zero_output, self.driver_ready, self.driver_lease_valid) = (false, false, false);
            return;
        }
        self.driver_sample_count = self.driver_sample_count.saturating_add(1);
        self.driver_zero_output = ds.zero_output;
        self.driver_ready = ds.ready;
        self.driver_lease_valid = ds.lease_valid;
        self.driver_accepted_seq = ds.accepted_sequence;
        if !ds.zero_output && ds.accepted_sequence > 0 {
            self.last_nonzero_driver_seq = Some(ds.accepted_sequence);
        } else if ds.zero_output
            && self.zero_cmd_published
            && self.driver_sample_count > self.zero_cmd_driver_count
            && self.last_nonzero_driver_seq.is_none_or(|nz| ds.accepted_sequence > nz)
        {
            self.last_nonzero_driver_seq = None;
        }
    }

    pub fn on_stop_requested(&mut self, request_id: &str) {
        self.request_id.clear();
        self.request_id.push_str(request_id);
        self.zero_cmd_published = false;
        self.zero_cmd_driver_count = self.driver_sample_count;
    }

    pub fn on_cmd_published(&mut self, zero: bool) {
        if !zero {
            self.request_id.clear();
            self.zero_cmd_published = false;
            self.zero_cmd_driver_count = self.driver_sample_count;
            self.quiet_since_s = None;
        } else if !self.zero_cmd_published {
            self.zero_cmd_published = true;
            self.zero_cmd_driver_count = self.driver_sample_count;
        }
    }

    pub fn on_odometry_twist(&mut self, linear: [f64; 3], angular: [f64; 3], mono_s: f64) {
        if !linear.iter().all(|v| v.is_finite()) || !angular.iter().all(|v| v.is_finite()) {
            self.quiet_since_s = None;
            return;
        }
        let prev_odom_at = self.odom_seen.then_some(self.odom_at_s);
        let lin = (linear[0] * linear[0] + linear[1] * linear[1] + linear[2] * linear[2]).sqrt();
        let ang = (angular[0] * angular[0] + angular[1] * angular[1] + angular[2] * angular[2]).sqrt();
        self.odom_seen = true;
        self.odom_at_s = mono_s;
        self.measured_linear_mps = lin;
        self.measured_angular_rad_s = ang;
        if lin < SETTLED_LINEAR_SPEED_MPS && ang < SETTLED_ANGULAR_SPEED_RAD_S {
            if prev_odom_at.is_some_and(|prev| (0.0..=SETTLED_ODOM_MAX_GAP_S).contains(&(mono_s - prev))) {
                self.quiet_since_s.get_or_insert(mono_s);
            } else {
                self.quiet_since_s = Some(mono_s);
            }
        } else {
            self.quiet_since_s = None;
        }
    }

    pub fn driver_fresh(&self, mono_s: f64, max_age_s: f64) -> bool {
        self.driver_seen && (mono_s - self.driver_state_at_s) <= max_age_s.max(0.05)
    }

    pub fn physical_settled(
        &self,
        zero_output: bool,
        publish_cmd_vel: bool,
        mono_s: f64,
        driver_max_age_s: f64,
        odom_max_age_s: f64,
    ) -> (bool, &'static str, f64) {
        let (_, stop_reason, cmd_zero_confirmed) =
            self.evaluate(zero_output, publish_cmd_vel, mono_s, driver_max_age_s);
        if !cmd_zero_confirmed { return (false, stop_reason, 0.0); }
        if self.driver_lease_valid { return (false, "driver_lease_active", 0.0); }
        if !self.odom_seen { return (false, "odometry_missing", 0.0); }
        if (mono_s - self.odom_at_s) > odom_max_age_s.max(0.1) { return (false, "odometry_stale", 0.0); }
        let Some(since) = self.quiet_since_s else { return (false, "body_still_moving", 0.0); };
        let dur = (self.odom_at_s - since).max(0.0);
        if dur < SETTLED_HOLD_DURATION_S { (false, "settling_hold_pending", dur) } else { (true, "physical_settled", dur) }
    }

    pub fn evaluate(
        &self,
        zero_output: bool,
        publish_cmd_vel: bool,
        mono_s: f64,
        max_age_s: f64,
    ) -> (&'static str, &'static str, bool) {
        if !zero_output { return ("NOT_REQUESTED", "nonzero_output_published", false); }
        if !self.driver_seen { return ("PENDING", "driver_control_missing", false); }
        if !self.driver_fresh(mono_s, max_age_s) { return ("UNCONFIRMED", "driver_control_stale", false); }
        if !self.driver_connected { return ("UNCONFIRMED", "driver_disconnected", false); }
        if !self.driver_zero_output { return ("PENDING", "driver_nonzero_output", false); }
        if publish_cmd_vel {
            if !self.zero_cmd_published { return ("PENDING", "awaiting_zero_output_publish", false); }
            if self.last_nonzero_driver_seq.is_some_and(|nz| self.driver_accepted_seq <= nz) {
                return ("PENDING", "awaiting_driver_sequence_advance", false);
            }
        }
        if (publish_cmd_vel || !self.request_id.is_empty()) && self.driver_sample_count <= self.zero_cmd_driver_count {
            return ("PENDING", "awaiting_driver_zero_confirmation", false);
        }
        ("CONFIRMED", "stop_confirmed", true)
    }
}

/// Bounded TTL cache for idempotent `request_id` deduplication in `navd`.
pub struct RequestIdCache<T> {
    max_entries: usize,
    ttl_s: f64,
    order: VecDeque<String>,
    entries: HashMap<String, (f64, T)>,
}

impl<T> RequestIdCache<T> {
    pub fn new(max_entries: usize, ttl_s: f64) -> Self {
        let cap = max_entries.max(1);
        Self { max_entries: cap, ttl_s: ttl_s.max(1.0), order: VecDeque::with_capacity(cap), entries: HashMap::with_capacity(cap) }
    }

    fn prune(&mut self, mono_s: f64) {
        while self.order.front().is_some_and(|f| self.entries.get(f).is_none_or(|(ts, _)| mono_s - *ts > self.ttl_s)) {
            if let Some(k) = self.order.pop_front() { self.entries.remove(&k); }
        }
    }

    pub fn get(&mut self, request_id: &str, mono_s: f64) -> Option<&T> {
        if request_id.is_empty() { return None; }
        self.prune(mono_s);
        self.entries.get(request_id).filter(|(ts, _)| mono_s - *ts <= self.ttl_s).map(|(_, v)| v)
    }

    pub fn insert(&mut self, request_id: String, value: T, mono_s: f64) {
        if request_id.is_empty() { return; }
        self.prune(mono_s);
        if let Some(entry) = self.entries.get_mut(&request_id) {
            *entry = (mono_s, value);
            return;
        }
        while self.entries.len() >= self.max_entries {
            let Some(old) = self.order.pop_front() else { break };
            self.entries.remove(&old);
        }
        self.order.push_back(request_id.clone());
        self.entries.insert(request_id, (mono_s, value));
    }
}

#[derive(Clone, Debug, Default)]
pub struct LocalizationGate {
    pub seen: bool,
    pub state: String,
    pub reason: String,
    pub mode: Option<String>,
    pub map_loaded: Option<bool>,
    pub map_id: Option<String>,
    pub expected_map_id: Option<String>,
    pub received_at_s: f64,
    pub source_epoch: u64,
    pub jump_seq: u64,
    pub quality: Option<f32>,
    pub quality_at_s: f64,
    pub map_track_present: bool,
    pub map_track_age_s: Option<f64>,
    pub map_track_stale_after_s: Option<f64>,
    pub last_tracking_at_s: Option<f64>,
}

impl LocalizationGate {
    pub fn set_expected_map_id(&mut self, map_id: &str) {
        let trimmed = map_id.trim();
        self.expected_map_id = (!trimmed.is_empty()).then(|| trimmed.to_owned());
    }

    /// Parse one `/slam/localization_health` JSON payload. Returns `true` on epoch/jump bump.
    pub fn on_health_json(&mut self, raw: &str, mono_s: f64) -> bool {
        let Ok(val) = serde_json::from_str::<serde_json::Value>(raw) else { return false };
        let str_field = |k: &str| val.get(k).and_then(|v| v.as_str()).map(str::trim);
        let state = str_field("state").unwrap_or("").to_ascii_uppercase();
        let reason = str_field("reason").unwrap_or("").to_owned();
        let mode = str_field("mode").filter(|s| !s.is_empty()).map(str::to_ascii_lowercase);
        let map_loaded = val.get("map_loaded").and_then(|v| v.as_bool());
        let map_id = str_field("map_id").filter(|s| !s.is_empty()).map(str::to_owned);
        let epoch = val.get("source_epoch").and_then(|v| v.as_u64()).unwrap_or(self.source_epoch);
        let jump_seq = val.get("map_frame_jump_sequence").and_then(|v| v.as_u64()).unwrap_or(self.jump_seq);
        let track = val.get("track_against_map");
        let map_track_age_s = track.and_then(|t| t.get("last_success_age_s")).and_then(|v| v.as_f64()).filter(|v| v.is_finite() && *v >= 0.0);
        let map_track_stale_after_s = track.and_then(|t| t.get("stale_after_s")).and_then(|v| v.as_f64()).filter(|v| v.is_finite() && *v > 0.0);

        let jumped = self.received_at_s > 0.0
            && ((epoch != 0 && self.source_epoch != 0 && epoch != self.source_epoch) || jump_seq > self.jump_seq);
        if state == "TRACKING" {
            self.last_tracking_at_s = Some(mono_s);
        } else if jumped || matches!(state.as_str(), "LOCALIZING" | "LOST" | "FAILED") {
            self.last_tracking_at_s = None;
        }
        self.seen = true;
        self.state = state;
        self.reason = reason;
        self.mode = mode;
        self.map_loaded = map_loaded;
        self.map_id = map_id;
        self.received_at_s = mono_s;
        self.source_epoch = epoch;
        self.jump_seq = jump_seq;
        self.map_track_present = track.is_some();
        self.map_track_age_s = map_track_age_s;
        self.map_track_stale_after_s = map_track_stale_after_s;
        jumped
    }

    pub fn on_quality(&mut self, quality: f32, mono_s: f64) {
        if quality.is_finite() {
            self.quality = Some(quality);
            self.quality_at_s = mono_s;
        }
    }

    pub fn on_mode_switch(&mut self) {
        *self = Self {
            seen: self.seen,
            expected_map_id: self.expected_map_id.clone(),
            source_epoch: self.source_epoch,
            jump_seq: self.jump_seq,
            ..Self::default()
        };
    }

    pub fn health_fresh(&self, mono_s: f64, max_age_s: f64) -> bool {
        self.seen && self.received_at_s > 0.0 && (mono_s - self.received_at_s) <= max_age_s.max(0.1)
    }

    pub fn allow_static_map_mutation(&self) -> bool { !self.seen || self.state == "TRACKING" }

    pub fn pose_uncertainty_m(&self, mono_s: f64) -> f64 {
        if !self.seen { return 0.0; }
        if self.state == "DEGRADED" {
            let age = self.map_track_age_s.unwrap_or(0.0).clamp(0.0, 35.0);
            return (0.05 + 0.004 * age).clamp(0.05, 0.20);
        }
        let mut u: f64 = if self.reason == "tracking_imu_bridge" { 0.08 } else { 0.0 };
        if let Some(q) = self.quality.filter(|q| q.is_finite() && (mono_s - self.quality_at_s) <= 3.0 && *q < 0.35) {
            u = u.max(((0.35 - q as f64) * 0.35).clamp(0.0, 0.12));
        }
        u.clamp(0.0, 0.20)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn evaluate(
        &self,
        control_mode: i32,
        _check_obstacle: bool,
        has_static_map: bool,
        map_tf_required: bool,
        map_tf_present: bool,
        map_tf_fresh: bool,
        odom_fresh: bool,
        has_health_pub: bool,
        explicit_require_health: Option<bool>,
        mono_s: f64,
        health_max_age_s: f64,
    ) -> (bool, &'static str, bool) {
        if control_mode == enums::NavigationControlMode::TELEOP {
            return (true, "ready", false);
        }
        let require_health = explicit_require_health.unwrap_or(self.seen || has_health_pub);
        if map_tf_required {
            if !map_tf_present { return (false, "tf_missing", require_health); }
            if !map_tf_fresh { return (false, "tf_stale", require_health); }
        }
        if !odom_fresh {
            return (false, "waiting_for_odometry", require_health);
        }
        if require_health {
            if !self.seen || self.received_at_s <= 0.0 { return (false, "localization_health_missing", true); }
            if !self.health_fresh(mono_s, health_max_age_s) { return (false, "localization_health_stale", true); }
            if has_static_map && (self.mode.as_deref().is_some_and(|m| m != "localization") || self.map_loaded == Some(false)) {
                return (false, "localization_not_tracking", true);
            }
            if let (Some(expected), Some(actual)) = (
                self.expected_map_id.as_deref().filter(|s| !s.is_empty()),
                self.map_id.as_deref().filter(|s| !s.is_empty()),
            ) {
                if expected != actual { return (false, "map_id_mismatch", true); }
            }
            let hard_stale_s = self.map_track_stale_after_s.map_or(30.0, |s| (s * 2.0).min(60.0));
            match self.state.as_str() {
                "TRACKING" => {}
                "MAPPING" if !has_static_map => {}
                "DEGRADED" if self.reason == "map_tracking_initial_alignment_failed" => {
                    return (false, "localization_not_tracking", true);
                }
                "DEGRADED" if matches!(self.reason.as_str(), "map_tracking_stale" | "map_tracking_repeated_failures") => {
                    let effective_age_s = if self.map_track_present {
                        self.map_track_age_s
                    } else {
                        self.last_tracking_at_s.map(|t| (mono_s - t).max(0.0))
                    };
                    if effective_age_s.is_none_or(|age| age > hard_stale_s) {
                        return (false, "localization_unhealthy", true);
                    }
                }
                "DEGRADED" => {
                    let map_track_ok = !self.map_track_present || self.map_track_age_s.is_some_and(|age| age <= hard_stale_s);
                    let tracking_recent = self.last_tracking_at_s.is_some_and(|t| (mono_s - t).max(0.0) <= TRANSIENT_DEGRADED_GRACE_S);
                    if !tracking_recent || !map_track_ok {
                        return (false, "localization_unhealthy", true);
                    }
                }
                "LOCALIZING" | "INITIALIZING" | "UNCONFIGURED" | "MAPPING" => {
                    return (false, "localization_not_tracking", true);
                }
                _ => return (false, "localization_unhealthy", true),
            }
        }
        (true, "ready", require_health)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn eval_autonomy(gate: &LocalizationGate, mono_s: f64) -> (bool, &'static str, bool) {
        gate.evaluate(
            enums::NavigationControlMode::AUTONOMY,
            true,
            true,
            true,
            true,
            true,
            true,
            true,
            None,
            mono_s,
            2.0,
        )
    }

    // DEGRADED with negative/missing track age must fail closed, and hard_stale_s caps at 60 s.
    #[test]
    fn degraded_age_fail_closed() {
        let mut gate = LocalizationGate::default();
        // Never tracked + DEGRADED without track_against_map fails closed.
        gate.on_health_json(
            r#"{"state":"DEGRADED","reason":"map_tracking_stale","mode":"localization","map_loaded":true,"source_epoch":1}"#,
            5.0,
        );
        assert_eq!(eval_autonomy(&gate, 5.1), (false, "localization_unhealthy", true));

        // After TRACKING, explicit track_against_map with negative age (-1.0) still fails closed.
        gate.on_health_json(
            r#"{"state":"TRACKING","reason":"tracking","mode":"localization","map_loaded":true,"source_epoch":1}"#,
            6.0,
        );
        gate.on_health_json(
            r#"{"state":"DEGRADED","reason":"map_tracking_stale","mode":"localization","map_loaded":true,"source_epoch":1,"track_against_map":{"last_success_age_s":-1.0,"stale_after_s":30.0}}"#,
            6.5,
        );
        assert_eq!(eval_autonomy(&gate, 6.6), (false, "localization_unhealthy", true));

        // stale_after_s=30.0 -> hard_stale_s=(30*2).min(60)=60.0 (not 120.0).
        gate.on_health_json(
            r#"{"state":"DEGRADED","reason":"map_tracking_stale","mode":"localization","map_loaded":true,"source_epoch":1,"track_against_map":{"last_success_age_s":55.0,"stale_after_s":30.0}}"#,
            7.0,
        );
        assert_eq!(eval_autonomy(&gate, 7.1), (true, "ready", true));
        gate.on_health_json(
            r#"{"state":"DEGRADED","reason":"map_tracking_stale","mode":"localization","map_loaded":true,"source_epoch":1,"track_against_map":{"last_success_age_s":65.0,"stale_after_s":30.0}}"#,
            7.5,
        );
        assert_eq!(eval_autonomy(&gate, 7.6), (false, "localization_unhealthy", true));
    }

    // Mismatched expected_map_id vs health map_id rejects with map_id_mismatch; omitted map_id stays compatible.
    #[test]
    fn map_id_mismatch_blocks() {
        let mut gate = LocalizationGate::default();
        gate.set_expected_map_id("building_a");
        gate.on_health_json(
            r#"{"state":"TRACKING","reason":"tracking","mode":"localization","map_loaded":true,"map_id":"building_b","source_epoch":1}"#,
            5.0,
        );
        assert_eq!(eval_autonomy(&gate, 5.1), (false, "map_id_mismatch", true));

        gate.on_health_json(
            r#"{"state":"TRACKING","reason":"tracking","mode":"localization","map_loaded":true,"map_id":"building_a","source_epoch":1}"#,
            5.5,
        );
        assert_eq!(eval_autonomy(&gate, 5.6), (true, "ready", true));

        gate.on_health_json(
            r#"{"state":"TRACKING","reason":"tracking","mode":"localization","map_loaded":true,"source_epoch":1}"#,
            6.0,
        );
        assert_eq!(eval_autonomy(&gate, 6.1), (true, "ready", true));
    }

    // Transient DEGRADED after TRACKING stays ready within grace; LOCALIZING/LOST/FAILED and
    // untracked DEGRADED remain strictly fail-closed.
    #[test]
    fn transient_degraded_after_tracking() {
        let mut gate = LocalizationGate::default();
        gate.on_health_json(
            r#"{"state":"DEGRADED","reason":"low_effective_ratio","mode":"localization","map_loaded":true,"source_epoch":1}"#,
            1.0,
        );
        assert_eq!(eval_autonomy(&gate, 1.1), (false, "localization_unhealthy", true));

        gate.on_health_json(
            r#"{"state":"TRACKING","reason":"tracking","mode":"localization","map_loaded":true,"source_epoch":1}"#,
            2.0,
        );
        assert_eq!(eval_autonomy(&gate, 2.1), (true, "ready", true));

        gate.on_health_json(
            r#"{"state":"DEGRADED","reason":"translation_jump_rejected","mode":"localization","map_loaded":true,"source_epoch":1}"#,
            4.0,
        );
        assert_eq!(eval_autonomy(&gate, 4.1), (true, "ready", true));

        // Sustained DEGRADED past TRANSIENT_DEGRADED_GRACE_S fails closed.
        gate.on_health_json(
            r#"{"state":"DEGRADED","reason":"translation_jump_rejected","mode":"localization","map_loaded":true,"source_epoch":1}"#,
            12.5,
        );
        assert_eq!(eval_autonomy(&gate, 12.6), (false, "localization_unhealthy", true));

        // LOST clears prior TRACKING so subsequent DEGRADED fails closed until re-locked.
        gate.on_health_json(
            r#"{"state":"TRACKING","reason":"tracking","mode":"localization","map_loaded":true,"source_epoch":1}"#,
            13.0,
        );
        gate.on_health_json(
            r#"{"state":"LOST","reason":"lio_lost","mode":"localization","map_loaded":true,"source_epoch":1}"#,
            13.5,
        );
        assert_eq!(eval_autonomy(&gate, 13.6), (false, "localization_unhealthy", true));
        gate.on_health_json(
            r#"{"state":"DEGRADED","reason":"low_effective_ratio","mode":"localization","map_loaded":true,"source_epoch":1}"#,
            14.0,
        );
        assert_eq!(eval_autonomy(&gate, 14.1), (false, "localization_unhealthy", true));

        // LOCALIZING and FAILED remain fail-closed even after TRACKING.
        gate.on_health_json(
            r#"{"state":"TRACKING","reason":"tracking","mode":"localization","map_loaded":true,"source_epoch":1}"#,
            15.0,
        );
        gate.on_health_json(
            r#"{"state":"LOCALIZING","reason":"aligning","mode":"localization","map_loaded":true,"source_epoch":1}"#,
            15.2,
        );
        assert_eq!(eval_autonomy(&gate, 15.3), (false, "localization_not_tracking", true));
        gate.on_health_json(
            r#"{"state":"FAILED","reason":"backend_failed","mode":"localization","map_loaded":true,"source_epoch":1}"#,
            15.4,
        );
        assert_eq!(eval_autonomy(&gate, 15.5), (false, "localization_unhealthy", true));
    }
}

