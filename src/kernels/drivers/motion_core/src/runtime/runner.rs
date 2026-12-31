#![forbid(unsafe_code)]

//! Pure-Rust main motion driver loop preserving all safety gates, on-demand
//! control lease management, posture/profile handoffs, and atomic status publication.

use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use lingtu_zenoh_bus::generated::topics;

use crate::common::{
    BodyResult, BodyState, HardwareTelemetry, MotionError, Velocity, CMD_DAMP, CMD_DISABLE_MOTORS,
    K_DRIVER_MOTION_PRINCIPAL, K_LEASE_REFRESH_PERIOD_MS,
};
use crate::config::DriverConfig;
use crate::core::{Action, ActionReason, MotionCore, STALE_SAMPLE_MAX_AGE_NS};
use crate::posture::PostureControl;
use crate::profile_switch::ProfileSwitch;
use crate::runtime::body::{steady_now_ns, wall_epoch_s, Body, BodyBridge};
use crate::runtime::bus::DriverBus;
use crate::status::{record_motion_output, write_status_file, RuntimeStats, StatusSnapshot};

const MS_NS: i64 = 1_000_000;
const SEC_NS: i64 = 1_000_000_000;
const CONTROL_STATE_PERIOD_NS: i64 = 50 * MS_NS;
const JOINT_STATE_PERIOD_NS: i64 = 34 * MS_NS;
const CONTROL_INSPECT_PERIOD_NS: i64 = 200 * MS_NS;
const IDLE_LEASE_RELEASE_DELAY_NS: i64 = 5000 * MS_NS;
const EXTERNAL_STATE_PERIOD_NS: i64 = 20 * MS_NS;
const LEASE_REFRESH_PERIOD_NS: i64 = K_LEASE_REFRESH_PERIOD_MS * MS_NS;
const POSTURE_INSPECT_PERIOD_NS: i64 = 100 * MS_NS;
const STOP_LOG_REPEAT_PERIOD_NS: i64 = 5 * SEC_NS;
const TRANSIENT_RPC_RETRY_NS: i64 = 100 * MS_NS;
const LEASE_ACQUIRE_RETRY_NS: i64 = 200 * MS_NS;

fn output_kind(action: &Action) -> &'static str {
    match action.reason {
        ActionReason::Command if action.velocity.is_zero() => "commanded_zero",
        ActionReason::Command => "motion_command",
        ActionReason::Watchdog => "watchdog_zero",
        ActionReason::InvalidFrame => "invalid_frame_zero",
        ActionReason::NonFinite => "nonfinite_zero",
        ActionReason::ConnectProbe => "probe_zero",
        ActionReason::Fault => "fault_stop",
        ActionReason::Shutdown => "shutdown_stop",
    }
}

struct LoopState<'a> {
    cfg: &'a DriverConfig,
    reconnect_delay_ns: i64,
    core: MotionCore,
    profile_switch: ProfileSwitch,
    posture_control: PostureControl,
    stats: RuntimeStats,
    last_zero_cmd_ns: i64,
    zero_producer: String,
    next_probe_ns: i64,
    next_acquire_ns: i64,
    next_control_state_ns: i64,
    idle_lease_since_ns: i64,
    last_multi_writer_warn_ns: i64,
    last_stop_log_key: String,
    last_stop_log_ns: i64,
    suppressed_stop_logs: u64,
    last_nonzero_accepted_seq: u64,
    zero_confirm_seq: u64,
}

impl<'a> LoopState<'a> {
    fn new(cfg: &'a DriverConfig, body: &dyn Body, now_ns: i64) -> Result<Self, MotionError> {
        let core = MotionCore::new(cfg.limits)?;
        let stats = RuntimeStats {
            capabilities: body.capabilities(),
            ..RuntimeStats::default()
        };
        Ok(Self {
            cfg,
            reconnect_delay_ns: cfg.reconnect_delay_ms.saturating_mul(MS_NS),
            core,
            profile_switch: ProfileSwitch::new(&cfg.stairs_up_profile, &cfg.stairs_down_profile),
            posture_control: PostureControl::new(),
            stats,
            last_zero_cmd_ns: 0,
            zero_producer: String::new(),
            next_probe_ns: now_ns,
            next_acquire_ns: now_ns,
            next_control_state_ns: now_ns,
            idle_lease_since_ns: 0,
            last_multi_writer_warn_ns: 0,
            last_stop_log_key: String::new(),
            last_stop_log_ns: 0,
            suppressed_stop_logs: 0,
            last_nonzero_accepted_seq: 0,
            zero_confirm_seq: 0,
        })
    }

    /// Advance the published stop-confirmation sequence when the driver enforces zero output
    /// without a Brainstem `WalkChecked` RPC (lease lost, RC preemption, or motors disabled).
    fn note_zero_without_walk(&mut self) {
        let floor = self
            .stats
            .control
            .accepted_sequence
            .max(self.last_nonzero_accepted_seq);
        if floor > 0 && self.zero_confirm_seq <= floor {
            self.zero_confirm_seq = floor.saturating_add(1);
        }
    }

    fn record_output(&mut self, vel: Velocity, body_snap: &BodyState, stamp_s: f64) {
        let output = self.stats.last_output_kind.clone();
        record_motion_output(&mut self.stats, vel, body_snap, &output, stamp_s);
    }

    fn publish_control_state(&self, bus: &mut dyn DriverBus) -> bool {
        let mut ctrl = self.stats.control.clone();
        ctrl.accepted_sequence = ctrl.accepted_sequence.max(self.zero_confirm_seq);
        bus.write_control_state(&ctrl, self.stats.zero_output, wall_epoch_s())
    }

    fn write_status(&self, body: &dyn Body) {
        let adapter = body.diagnostics();
        let snap = StatusSnapshot {
            dds_topic: topics::CMD_VEL.topic,
            dds_wire_topic: topics::CMD_VEL.wire_key,
            domain_id: self.cfg.domain_id,
            rpc_timeout_ms: self.cfg.rpc_timeout_ms,
            limits: self.cfg.limits,
            core_active: self.core.active(),
            core_counters: self.core.counters(),
            core_last_velocity: self.core.last_velocity(),
            stats: &self.stats,
            adapter: &adapter,
            stamp_s: wall_epoch_s(),
            boottime_ns: crate::runtime::bus::boottime_ns(),
        };
        let _ = write_status_file(&self.cfg.status_file, &snap);
    }

    fn sync_body_telemetry(&mut self, body: &dyn Body) {
        self.stats.body = body.state();
        self.stats.health = body.health();
        // Backfill hardware telemetry from BodyState when the backend only reports it there (e.g. Go2).
        let bt = &self.stats.body.telemetry;
        let ct = &mut self.stats.control.telemetry;
        ct.battery_soc_pct = ct.battery_soc_pct.or(bt.battery_soc_pct);
        ct.battery_voltage_v = ct.battery_voltage_v.or(bt.battery_voltage_v);
        ct.battery_current_a = ct.battery_current_a.or(bt.battery_current_a);
        ct.max_motor_temp_c = ct.max_motor_temp_c.or(bt.max_motor_temp_c);
        ct.roll_deg = ct.roll_deg.or(bt.roll_deg);
        ct.pitch_deg = ct.pitch_deg.or(bt.pitch_deg);
        ct.fault_recoverable = ct.fault_recoverable.or(bt.fault_recoverable);
        if self.stats.control.body_height_m.is_none() && self.stats.body.height_available {
            self.stats.control.body_height_m = Some(self.stats.body.height_m);
        }
    }

    fn apply_result(&mut self, body: &dyn Body, result: &BodyResult) {
        let transient_timeout = !result.transport_ok
            && result.state.reason == "rpc_timeout"
            && result.state.control_assured;
        self.stats.connected = if transient_timeout {
            result.state.connected
        } else {
            result.transport_ok && result.state.connected
        };
        self.stats.control = result.state.clone();
        self.sync_body_telemetry(body);
        self.stats.control.connected = self.stats.connected;
        self.stats.ready = result.state.ready;
        if !result.transport_ok && !transient_timeout {
            self.stats.control.ready = false;
            self.stats.control.control_assured = false;
            if self.stats.control.reason.is_empty() {
                self.stats.control.reason = "transport_error".to_string();
            }
        }
        self.stats.last_error = result.error.clone();
    }

    fn transport_retry_ns(&self) -> i64 {
        if self.stats.control.reason.starts_with("rpc_timeout") {
            self.reconnect_delay_ns.min(TRANSIENT_RPC_RETRY_NS)
        } else {
            self.reconnect_delay_ns
        }
    }

    fn handle_lease_preempt(&mut self, bus: &mut dyn DriverBus, now_ns: i64, mark_preempted: bool) {
        self.stats.zero_output = true;
        self.idle_lease_since_ns = 0;
        if mark_preempted {
            self.note_zero_without_walk();
            self.stats.last_send_s = wall_epoch_s();
            self.stats.last_output_kind = "preempted_zero".to_string();
        }
        let _ = self.publish_control_state(bus);
        self.next_control_state_ns = now_ns + CONTROL_STATE_PERIOD_NS;
        self.next_probe_ns = now_ns + CONTROL_INSPECT_PERIOD_NS;
        self.next_acquire_ns = now_ns + self.reconnect_delay_ns.min(LEASE_ACQUIRE_RETRY_NS);
    }

    fn stop_and_release(
        &mut self,
        body: &mut dyn Body,
        success_reason: &str,
        failure_prefix: &str,
    ) -> bool {
        self.idle_lease_since_ns = 0;
        if self.stats.capabilities.control_lease && !self.stats.control.lease_valid {
            let inspected = body.inspect_control();
            self.stats.backend_calls += u64::from(inspected.calls);
            if inspected.transport_ok && !inspected.state.lease_valid {
                self.apply_result(body, &inspected);
                self.stats.ready = false;
                self.stats.control.ready = false;
                self.stats.control.control_assured = false;
                self.stats.control.lease_valid = false;
                self.stats.control.reason = success_reason.to_string();
                self.stats.zero_output = true;
                self.note_zero_without_walk();
                self.stats.last_error.clear();
                return true;
            }
        }

        self.stats.zero_output = false;
        let result = body.stop();
        self.stats.backend_calls += u64::from(result.calls);
        self.stats.ready = false;
        self.stats.connected = result.transport_ok;
        self.stats.control = result.state.clone();
        self.sync_body_telemetry(body);
        self.stats.control.connected = result.transport_ok;
        self.stats.control.ready = false;

        if result.confirms_stop() {
            self.stats.zero_output = true;
            self.stats.zeros_sent += 1;
            let body_snap = self.stats.body;
            self.record_output(Velocity::default(), &body_snap, wall_epoch_s());
            self.stats.control.control_assured = false;
            self.stats.control.lease_valid = false;
            self.stats.control.reason = success_reason.to_string();
            self.stats.last_error.clear();
            return true;
        }

        if !result.transport_ok {
            self.stats.backend_errors += 1;
        } else {
            self.stats.command_rejections += 1;
        }
        let detail = if !result.state.reason.is_empty() {
            result.state.reason.as_str()
        } else if !result.error.is_empty() {
            result.error.as_str()
        } else {
            "unknown"
        };
        self.stats.control.reason = format!("{failure_prefix}:{detail}");
        self.stats.last_error = if !result.error.is_empty() {
            result.error
        } else {
            detail.to_string()
        };
        false
    }

    fn stop_output(
        &mut self,
        body: &mut dyn Body,
        bus: &mut dyn DriverBus,
        reason: &str,
        operation: &str,
        call_ms: f64,
        already_stopped: bool,
    ) {
        let log_now = steady_now_ns();
        let log_key = format!(
            "{operation}|{reason}|{}|{}",
            self.stats.control.reason, self.stats.last_error
        );
        if self.last_stop_log_key != log_key
            || self.last_stop_log_ns == 0
            || (log_now - self.last_stop_log_ns) >= STOP_LOG_REPEAT_PERIOD_NS
        {
            let body_age_ms = if self.stats.body.observed_at_ns == 0 {
                -1.0
            } else {
                (log_now - self.stats.body.observed_at_ns) as f64 / 1e6
            };
            eprintln!(
                "lingtu_driver: stop_output operation={operation} call_ms={call_ms:.1} reason={reason} \
                 backend_reason={} backend_error={} body_age_ms={body_age_ms:.1} ready={} connected={} \
                 last_output={} suppressed={}",
                self.stats.control.reason,
                self.stats.last_error,
                u8::from(self.stats.ready),
                u8::from(self.stats.connected),
                self.stats.last_output_kind,
                self.suppressed_stop_logs,
            );
            self.last_stop_log_key = log_key;
            self.last_stop_log_ns = log_now;
            self.suppressed_stop_logs = 0;
        } else {
            self.suppressed_stop_logs += 1;
        }

        self.stats.last_output_kind = "control_loss_stop".to_string();
        if already_stopped {
            self.stats.zero_output = true;
        } else if reason.starts_with("rpc_timeout") {
            // Do not stack a second blocking stop RPC onto an already timed-out socket.
            self.stats.zero_output = false;
        } else {
            // Zero output without releasing the adapter or discarding newer commands.
            let stopped = body.move_vel(Velocity::default());
            self.stats.backend_calls += u64::from(stopped.calls);
            self.stats.zero_output = stopped.transport_ok && stopped.accepted;
        }
        if self.stats.zero_output {
            self.stats.zeros_sent += 1;
            self.stats.last_send_s = wall_epoch_s();
            let body_snap = body.state();
            self.record_output(Velocity::default(), &body_snap, self.stats.last_send_s);
        }
        self.stats.last_error = reason.to_string();
        let _ = self.publish_control_state(bus);
        self.next_control_state_ns = steady_now_ns() + CONTROL_STATE_PERIOD_NS;
    }

    fn tilt_exceeded(&self, body: &dyn Body) -> bool {
        let roll_limit = self.cfg.tilt_limit_deg;
        if !roll_limit.is_finite() || roll_limit <= 0.0 {
            return false;
        }
        // Climbing real 34-39 deg stairs pitches the chassis past the 30 deg flat-ground
        // cap; allow up to 45 deg pitch while a stair gait profile is active while keeping
        // the strict roll ceiling intact against lateral rollover.
        let active = self.stats.control.active_profile.as_str();
        let on_stairs_profile = self.profile_switch.stairs_active
            || (!active.is_empty()
                && (active == self.cfg.stairs_up_profile
                    || active == self.cfg.stairs_down_profile));
        let pitch_limit = if on_stairs_profile {
            roll_limit.max(45.0)
        } else {
            roll_limit
        };
        let tel = body.state().telemetry;
        let over =
            |deg: Option<f64>, limit: f64| deg.is_some_and(|v| v.is_finite() && v.abs() > limit);
        over(tel.roll_deg, roll_limit) || over(tel.pitch_deg, pitch_limit)
    }

    fn send(&mut self, body: &mut dyn Body, bus: &mut dyn DriverBus, action: &Action, now_ns: i64) {
        let tilt_clamped = !action.velocity.is_zero() && self.tilt_exceeded(body);
        let effective_vel = if tilt_clamped {
            Velocity::default()
        } else {
            action.velocity
        };
        let started = steady_now_ns();
        self.stats.zero_output = false;
        let result = body.move_vel(effective_vel);
        let call_ms = (steady_now_ns() - started) as f64 / 1e6;
        self.stats.backend_calls += u64::from(result.calls);
        self.stats.last_reason = if tilt_clamped {
            "tilt_limit_exceeded".to_string()
        } else {
            action.reason.name().to_string()
        };
        self.apply_result(body, &result);

        let op = if effective_vel.is_zero() { "zero" } else { "move" };
        if !result.transport_ok {
            self.stats.backend_errors += 1;
            let retry_ns = self.transport_retry_ns();
            let reason = self.stats.control.reason.clone();
            if reason == "rpc_timeout" && self.stats.control.control_assured {
                self.stats.last_error = reason;
                let _ = self.publish_control_state(bus);
                let after_ns = steady_now_ns();
                self.next_control_state_ns = after_ns + CONTROL_STATE_PERIOD_NS;
                self.next_probe_ns = after_ns + retry_ns;
                return;
            }
            self.stop_output(body, bus, &reason, op, call_ms, false);
            self.next_probe_ns = steady_now_ns() + retry_ns;
            return;
        }
        if !result.accepted {
            self.stats.command_rejections += 1;
            if self.stats.capabilities.control_lease && !result.state.lease_valid {
                self.handle_lease_preempt(bus, now_ns, true);
                return;
            }
            let reason = result.state.reason.clone();
            self.stop_output(body, bus, &reason, op, call_ms, result.stop_confirmed);
            self.next_probe_ns = now_ns + self.reconnect_delay_ns.min(LEASE_ACQUIRE_RETRY_NS);
            self.next_acquire_ns = self.next_probe_ns;
            return;
        }

        if tilt_clamped {
            self.stats.control.reason = "tilt_limit_exceeded".to_string();
        }
        self.stats.last_error.clear();
        self.stats.zero_output = effective_vel.is_zero();
        self.zero_confirm_seq = self
            .zero_confirm_seq
            .max(self.stats.control.accepted_sequence);
        if !self.stats.zero_output {
            self.last_nonzero_accepted_seq = self.zero_confirm_seq;
        }
        self.stats.last_send_s = wall_epoch_s();
        self.stats.last_output_kind = if tilt_clamped {
            "tilt_limit_zero".to_string()
        } else {
            output_kind(action).to_string()
        };
        let body_snap = self.stats.body;
        self.record_output(effective_vel, &body_snap, self.stats.last_send_s);
        if !tilt_clamped && action.reason == ActionReason::Command {
            self.stats.commands_sent += 1;
        } else {
            self.stats.zeros_sent += 1;
        }
        self.next_control_state_ns = now_ns;
    }

    fn inspect_control(&mut self, body: &mut dyn Body, now_ns: i64) {
        let result = body.inspect_control();
        self.stats.backend_calls += u64::from(result.calls);
        self.apply_result(body, &result);
        if !result.transport_ok {
            self.stats.backend_errors += 1;
            self.stats.zero_output = false;
            self.idle_lease_since_ns = 0;
            self.next_probe_ns = now_ns + self.reconnect_delay_ns;
            return;
        }
        self.stats.last_error.clear();
        if !self.stats.control.lease_valid {
            self.stats.zero_output = true;
            self.idle_lease_since_ns = 0;
        } else if !self.stats.control.control_assured {
            self.stats.zero_output = false;
            self.idle_lease_since_ns = 0;
        }
        self.next_probe_ns = now_ns + CONTROL_INSPECT_PERIOD_NS;
    }

    fn refresh_control(
        &mut self,
        body: &mut dyn Body,
        bus: &mut dyn DriverBus,
        now_ns: i64,
        acquiring: bool,
    ) {
        self.stats.lease_refreshes += 1;
        let started = steady_now_ns();
        let result = body.refresh();
        let call_ms = (steady_now_ns() - started) as f64 / 1e6;
        self.stats.backend_calls += u64::from(result.calls);
        self.apply_result(body, &result);

        if !result.transport_ok {
            self.stats.backend_errors += 1;
            let retry_ns = self.transport_retry_ns();
            if self.stats.control.reason == "rpc_timeout" && self.stats.control.control_assured {
                self.stats.last_error = self.stats.control.reason.clone();
                let _ = self.publish_control_state(bus);
                self.next_control_state_ns = steady_now_ns() + CONTROL_STATE_PERIOD_NS;
            } else if !acquiring {
                let reason = self.stats.control.reason.clone();
                self.stop_output(body, bus, &reason, "refresh", call_ms, false);
            } else {
                self.stats.zero_output = false;
            }
            self.next_probe_ns = steady_now_ns() + retry_ns;
            self.next_acquire_ns = self.next_probe_ns;
            return;
        }

        if !result.accepted {
            self.stats.lease_rejections += 1;
            if self.stats.capabilities.control_lease && !result.state.lease_valid {
                self.handle_lease_preempt(bus, now_ns, !acquiring);
                return;
            }
            let reason = result.state.reason.clone();
            let op = if acquiring { "acquire" } else { "refresh" };
            self.stop_output(body, bus, &reason, op, call_ms, false);
            self.next_probe_ns = now_ns + self.reconnect_delay_ns.min(LEASE_ACQUIRE_RETRY_NS);
            self.next_acquire_ns = self.next_probe_ns;
            return;
        }

        self.stats.last_error.clear();
        self.next_probe_ns = now_ns + LEASE_REFRESH_PERIOD_NS;
    }

    fn observe_cmd_writers(&mut self, bus: &dyn DriverBus, now_ns: i64) {
        let matched = bus.matched_cmd_writers();
        self.stats.matched_cmd_vel_writers = matched;
        self.stats.cmd_vel_writer_ready = true;
        self.stats.cmd_vel_writer_reason = match matched {
            1 => "single_cmd_vel_writer",
            0 => "missing_cmd_vel_writer",
            _ => "ambiguous_cmd_vel_writers",
        }
        .to_string();
        if matched > 1
            && (self.last_multi_writer_warn_ns == 0
                || now_ns.saturating_sub(self.last_multi_writer_warn_ns) >= STOP_LOG_REPEAT_PERIOD_NS)
        {
            eprintln!("lingtu_driver: warning: multiple /nav/cmd_vel publishers matched ({matched})");
            self.last_multi_writer_warn_ns = now_ns;
        }
    }

    fn receive_command(&mut self, bus: &mut dyn DriverBus) {
        let read = bus.take_latest();
        self.stats.dds_samples += read.valid_samples;
        let Some(sample) = read.latest else {
            return;
        };
        self.stats.last_receive_s = wall_epoch_s();
        if sample.source_boottime_ns > 0
            && sample.receive_boottime_ns.saturating_sub(sample.source_boottime_ns)
                > STALE_SAMPLE_MAX_AGE_NS
        {
            self.stats.freshness_rejected += 1;
            self.stats.freshness_expired += 1;
            self.stats.last_freshness_reason = "expired".to_string();
            return;
        }
        self.stats.freshness_accepted += 1;
        self.stats.last_freshness_reason = "accepted".to_string();
        let action = self
            .core
            .accept("body", sample.vx, sample.vy, sample.wz, sample.received_at_ns);
        if action.is_some_and(|a| a.reason == ActionReason::Command && a.velocity.is_zero()) {
            self.last_zero_cmd_ns = sample.received_at_ns;
            self.zero_producer = sample.producer_boot_id;
        } else {
            self.last_zero_cmd_ns = 0;
        }
    }

    fn fresh_zero(&self, now_ns: i64) -> bool {
        self.last_zero_cmd_ns != 0
            && now_ns >= self.last_zero_cmd_ns
            && (now_ns - self.last_zero_cmd_ns) <= self.cfg.limits.command_timeout_ns
    }

    fn best_effort_stop(
        &mut self,
        body: &mut dyn Body,
        bus: &mut dyn DriverBus,
        reason: ActionReason,
    ) {
        self.stats.last_reason = reason.name().to_string();
        self.stats.last_output_kind = if reason == ActionReason::Shutdown {
            "shutdown_stop"
        } else {
            "fault_stop"
        }
        .to_string();
        let _ = self.core.force_stop(reason);
        let _ = self.stop_and_release(body, "stop_confirmed", "stop_unconfirmed");
        let _ = self.publish_control_state(bus);
        self.next_control_state_ns = steady_now_ns() + CONTROL_STATE_PERIOD_NS;
        self.write_status(body);
    }
}

/// Runs the real-time motion driver control loop until `running` becomes `false`.
pub fn run_driver_loop(
    cfg: &DriverConfig,
    body: &mut dyn Body,
    bus: &mut dyn DriverBus,
    running: &AtomicBool,
) -> Result<(), MotionError> {
    let start_ns = steady_now_ns();
    let mut state = LoopState::new(cfg, body, start_ns)?;

    let period_ns = ((SEC_NS as f64) / cfg.poll_hz).round().max(1.0) as i64;
    let mut next_tick_ns = start_ns;
    let mut next_status_ns = start_ns;
    let mut next_joint_state_ns = start_ns;
    let mut next_external_state_ns = start_ns;
    let mut last_joint_stamp_s = 0.0f64;

    let adapter = body.diagnostics();
    eprintln!(
        "lingtu_driver: domain={} topic={} robot={} target={} poll={:.1}Hz watchdog={}ms lease_refresh={}ms",
        cfg.domain_id,
        topics::CMD_VEL.wire_key,
        adapter.name,
        adapter.target,
        cfg.poll_hz,
        cfg.limits.command_timeout_ns / MS_NS,
        K_LEASE_REFRESH_PERIOD_MS,
    );

    while running.load(Ordering::Relaxed) {
        let now_ns = steady_now_ns();

        if now_ns >= next_joint_state_ns {
            next_joint_state_ns = now_ns + JOINT_STATE_PERIOD_NS;
            if let Some(joints) = body.joint_state() {
                if joints.stamp_s != last_joint_stamp_s && bus.write_joint_state(&joints) {
                    last_joint_stamp_s = joints.stamp_s;
                }
            }
        }

        state.observe_cmd_writers(bus, now_ns);
        state.receive_command(bus);

        if let Some(req) = bus.take_profile_request(wall_epoch_s()) {
            if !state.posture_control.holds_motion() {
                state.profile_switch.request(&req, now_ns);
            }
        }

        if let Some(req) = bus.take_posture_request() {
            let fresh_zero = state.fresh_zero(now_ns);
            let reply = {
                let mut bridge = BodyBridge::new(body);
                state
                    .posture_control
                    .request(&req, &mut bridge, &state.zero_producer, fresh_zero)
            };
            let disable = req.action == CMD_DISABLE_MOTORS;
            let damp_cmd = req.action == CMD_DAMP;
            if (disable || damp_cmd) && reply.result.as_ref().is_some_and(|r| r.calls > 0) {
                state.profile_switch.cancel(if damp_cmd {
                    "emergency_damp"
                } else {
                    "operator_motor_disable"
                });
            } else if reply.new_request
                && !disable
                && !damp_cmd
                && (!reply.ack.final_result || reply.ack.accepted)
            {
                state.profile_switch.reset_blocked();
            }
            if let Some(ref res) = reply.result {
                if res.calls > 0 {
                    state.stats.backend_calls += u64::from(res.calls);
                    state.apply_result(body, res);
                    if res.stop_confirmed {
                        state.stats.zero_output = state.stats.connected;
                        state.note_zero_without_walk();
                    }
                }
            }
            let _ = bus.write_posture_ack(&reply.ack, wall_epoch_s());
            state.next_control_state_ns = now_ns;
        }

        let profile_held_before = state.profile_switch.holds_motion();
        let posture_held_before = state.posture_control.holds_motion();
        if !body.external_selected() && !posture_held_before {
            let fresh_zero =
                state.fresh_zero(now_ns) || !state.core.active() || state.stats.zero_output;
            let mut bridge = BodyBridge::new(body);
            state.profile_switch.step(&mut bridge, now_ns, fresh_zero);
        }
        let profile_hold = state.profile_switch.holds_motion();
        if !state.profile_switch.status().active_profile.is_empty() {
            state.stats.control.active_profile =
                state.profile_switch.status().active_profile.clone();
        }
        let external = bus.take_external();

        if body.external_selected() {
            let selected_session = body.external_state().session_id;
            if !selected_session.is_empty() && external.heartbeat_session == selected_session {
                let res = body.external_heartbeat();
                state.stats.backend_calls += u64::from(res.calls);
                state.apply_result(body, &res);
            }
            if let Some(ref frame) = external.frame {
                if frame.session_id == selected_session {
                    let res = body.external_frame(frame);
                    state.stats.backend_calls += u64::from(res.calls);
                }
            }
            let ext_state = body.external_state();
            state.stats.ready = false;
            state.stats.control.ready = false;
            state.stats.control.control_assured = false;
            state.stats.control.lease_valid = false;
            state.stats.control.motors_enabled = ext_state.motors_enabled;
            state.stats.control.owner = "external".to_string();
            state.stats.control.reason = ext_state.reason;
            state.stats.zero_output =
                ext_state.fresh && !ext_state.motors_enabled && ext_state.motor_disable_confirmed;
            state.core.reset();
        } else if state.posture_control.holds_motion() {
            if now_ns >= state.next_probe_ns {
                let inspection = body.inspect_control();
                state.stats.backend_calls += u64::from(inspection.calls);
                if inspection.calls > 0 || inspection.transport_ok {
                    state.apply_result(body, &inspection);
                } else {
                    state.stats.body = body.state();
                    state.stats.health = body.health();
                }
                state.next_probe_ns = now_ns + POSTURE_INSPECT_PERIOD_NS;
            }
            state.stats.ready = false;
            state.stats.control.ready = false;
            if let Some(action) = state.core.take(steady_now_ns()) {
                if action.velocity.is_zero()
                    && ((state.stats.capabilities.control_lease && state.stats.control.lease_valid)
                        || !state.stats.zero_output)
                {
                    let _ = state.stop_and_release(
                        body,
                        "posture_hold_stop",
                        "posture_hold_stop_unconfirmed",
                    );
                }
            }
            state.posture_control.observe_control(&body.state(), &state.stats.control);
            state.core.reset();
        } else if profile_hold {
            if !profile_held_before {
                if state.stats.capabilities.control_lease {
                    let _ = state.stop_and_release(
                        body,
                        "profile_transition",
                        "profile_transition_stop_unconfirmed",
                    );
                } else {
                    state.stats.zero_output = body.stop().confirms_stop();
                }
            }
            state.stats.ready = false;
            state.stats.control.ready = false;
            state.stats.control.control_assured = false;
            state.stats.control.reason = "profile_transition".to_string();
            state.stats.body = body.state();
            state.core.reset();
        } else if state.stats.capabilities.control_lease {
            if profile_held_before {
                state.next_probe_ns = now_ns;
                state.next_acquire_ns = now_ns;
                state.next_control_state_ns = now_ns;
                state.idle_lease_since_ns = now_ns;
            }
            if now_ns >= state.next_probe_ns {
                if state.stats.control.control_assured {
                    state.refresh_control(body, bus, now_ns, false);
                } else {
                    state.inspect_control(body, now_ns);
                }
            }
            state.receive_command(bus);
            let send_time_ns = steady_now_ns();
            if let Some(action) = state.core.take(send_time_ns) {
                let want_motion =
                    action.reason == ActionReason::Command && !action.velocity.is_zero();
                if !state.stats.control.control_assured {
                    let was_zero = state.stats.zero_output;
                    if !want_motion || state.tilt_exceeded(body) {
                        let tilt_blocked = want_motion && state.tilt_exceeded(body);
                        state.idle_lease_since_ns = 0;
                        state.stats.last_reason = if tilt_blocked {
                            "tilt_limit_exceeded"
                        } else {
                            action.reason.name()
                        }
                        .to_string();
                        if tilt_blocked {
                            state.stats.control.reason = "tilt_limit_exceeded".to_string();
                        }
                        let lease_clear =
                            state.stats.connected && !state.stats.control.lease_valid;
                        state.stats.zero_output = lease_clear;
                        if lease_clear {
                            state.note_zero_without_walk();
                            state.stats.last_send_s = wall_epoch_s();
                            state.stats.last_output_kind = if tilt_blocked {
                                "tilt_limit_zero"
                            } else {
                                "idle_no_lease"
                            }
                            .to_string();
                            let body_snap = state.stats.body;
                            state.record_output(
                                Velocity::default(),
                                &body_snap,
                                state.stats.last_send_s,
                            );
                        }
                        if tilt_blocked || state.stats.zero_output != was_zero {
                            state.next_control_state_ns = send_time_ns;
                        }
                    } else {
                        let owner_blocked = state.stats.control.owner == "yunzhuo"
                            || (state.stats.control.owner == "grpc"
                                && !state.stats.control.owner_id.is_empty()
                                && state.stats.control.owner_id != K_DRIVER_MOTION_PRINCIPAL);
                        if !owner_blocked && send_time_ns >= state.next_acquire_ns {
                            state.refresh_control(body, bus, send_time_ns, true);
                        }
                        if state.stats.control.control_assured {
                            // Re-read after blocking acquire so an expired or superseded pre-lease command cannot move the robot.
                            state.receive_command(bus);
                            let post_ns = steady_now_ns();
                            let effective = match state.core.take(post_ns) {
                                Some(newer) => newer,
                                None if state.core.active() => action,
                                None => Action {
                                    velocity: Velocity::default(),
                                    reason: ActionReason::Watchdog,
                                },
                            };
                            let still_wants_motion = effective.reason == ActionReason::Command
                                && !effective.velocity.is_zero();
                            state.idle_lease_since_ns = if still_wants_motion { 0 } else { post_ns };
                            state.send(body, bus, &effective, post_ns);
                        } else {
                            state.stats.last_reason = action.reason.name().to_string();
                            state.stats.zero_output =
                                state.stats.connected && !state.stats.control.lease_valid;
                            if owner_blocked {
                                state.stats.control.reason =
                                    if state.stats.control.owner == "yunzhuo" {
                                        "preempted_by_yunzhuo"
                                    } else {
                                        "preempted"
                                    }
                                    .to_string();
                            }
                            state.next_control_state_ns = send_time_ns;
                        }
                    }
                } else {
                    state.send(body, bus, &action, send_time_ns);
                    let moving = want_motion && !state.stats.zero_output;
                    if !state.stats.control.control_assured || moving {
                        state.idle_lease_since_ns = 0;
                    } else if state.idle_lease_since_ns == 0 {
                        state.idle_lease_since_ns = send_time_ns;
                    }
                }
            } else if state.stats.control.control_assured
                && !state.stats.zero_output
                && state.tilt_exceeded(body)
            {
                let stop_action = Action {
                    velocity: Velocity { vx_mps: 1e-3, vy_mps: 0.0, yaw_rps: 0.0 },
                    reason: ActionReason::Fault,
                };
                state.send(body, bus, &stop_action, send_time_ns);
                if state.idle_lease_since_ns == 0 {
                    state.idle_lease_since_ns = send_time_ns;
                }
            }
            if state.stats.control.control_assured
                && state.idle_lease_since_ns != 0
                && send_time_ns.saturating_sub(state.idle_lease_since_ns)
                    >= IDLE_LEASE_RELEASE_DELAY_NS
            {
                let _ = state.stop_and_release(body, "idle_released", "idle_stop_unconfirmed");
                state.next_control_state_ns = send_time_ns;
                state.next_probe_ns = send_time_ns + CONTROL_INSPECT_PERIOD_NS;
            }
        } else {
            if profile_held_before || posture_held_before {
                state.next_probe_ns = now_ns;
                state.next_control_state_ns = now_ns;
            }
            if now_ns >= state.next_probe_ns {
                if !state.stats.control.control_assured {
                    state.refresh_control(body, bus, now_ns, false);
                } else {
                    // No control lease to renew at 10 Hz; refresh telemetry and control truth at
                    // 5 Hz so idle battery/temp/IMU drain, RC damping, and disconnects propagate.
                    let prev_flags = (
                        state.stats.control.connected,
                        state.stats.control.ready,
                        state.stats.control.control_assured,
                        state.stats.control.motors_enabled,
                    );
                    let prev_fsm = state.stats.control.fsm.clone();
                    let inspection = body.inspect_control();
                    state.stats.backend_calls += u64::from(inspection.calls);
                    if inspection.calls > 0 || inspection.transport_ok {
                        state.apply_result(body, &inspection);
                    } else {
                        state.stats.control.telemetry = HardwareTelemetry::default();
                        state.stats.control.body_height_m = None;
                        state.sync_body_telemetry(body);
                        if !state.stats.body.fresh {
                            state.stats.connected = false;
                            state.stats.ready = false;
                            state.stats.control.connected = false;
                            state.stats.control.ready = false;
                            state.stats.control.control_assured = false;
                            state.stats.control.motors_enabled = false;
                        }
                    }
                    if !state.stats.connected {
                        state.stats.zero_output = false;
                    }
                    let control_changed = (
                        state.stats.control.connected,
                        state.stats.control.ready,
                        state.stats.control.control_assured,
                        state.stats.control.motors_enabled,
                    ) != prev_flags
                        || state.stats.control.fsm != prev_fsm;
                    if !state.stats.body.fresh || control_changed {
                        state.next_control_state_ns = now_ns;
                    }
                    state.next_probe_ns = now_ns + CONTROL_INSPECT_PERIOD_NS;
                }
            }
            // Vendor maintenance may block; re-read newest command and check expiry afterward.
            state.receive_command(bus);
            let send_time_ns = steady_now_ns();
            if let Some(action) = state.core.take(send_time_ns) {
                state.send(body, bus, &action, send_time_ns);
            } else if state.stats.control.control_assured
                && !state.stats.zero_output
                && state.tilt_exceeded(body)
            {
                let stop_action = Action {
                    velocity: Velocity { vx_mps: 1e-3, vy_mps: 0.0, yaw_rps: 0.0 },
                    reason: ActionReason::Fault,
                };
                state.send(body, bus, &stop_action, send_time_ns);
            }
        }

        // Re-sample after blocking RPCs so deadlines set from send_time_ns/post_ns
        // fire on this tick instead of starving behind loop-start now_ns.
        let post_step_ns = steady_now_ns();
        if post_step_ns >= next_external_state_ns {
            let _ = bus.write_external_state(&body.external_state(), wall_epoch_s());
            next_external_state_ns = post_step_ns + EXTERNAL_STATE_PERIOD_NS;
        }
        if post_step_ns >= state.next_control_state_ns {
            let now_wall = wall_epoch_s();
            let _ = state.publish_control_state(bus);
            let _ = bus.write_profile_state(state.profile_switch.status(), now_wall);
            state.next_control_state_ns = post_step_ns + CONTROL_STATE_PERIOD_NS;
        }
        if post_step_ns >= next_status_ns {
            state.write_status(body);
            next_status_ns = post_step_ns + SEC_NS;
        }

        next_tick_ns = sleep_until_next_tick(next_tick_ns, period_ns);
    }

    state.best_effort_stop(body, bus, ActionReason::Shutdown);
    Ok(())
}

fn sleep_until_next_tick(prev_tick_ns: i64, period_ns: i64) -> i64 {
    let target_ns = prev_tick_ns.saturating_add(period_ns);
    let now_ns = steady_now_ns();
    if target_ns <= now_ns {
        return now_ns;
    }
    std::thread::sleep(Duration::from_nanos((target_ns - now_ns) as u64));
    target_ns
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{Arc, Mutex};
    use std::time::Instant;

    use crate::common::{ControlState, ExternalState};
    use crate::core::Limits;
    use crate::posture::{PostureAck, PostureRequest};
    use crate::runtime::body::JointState;
    use crate::runtime::bus::{ExternalRead, ReadResult};
    use crate::runtime::go2::{
        Go2Body, Go2LowSample, Go2SportSample, Go2Telemetry, Go2Transport,
    };

    struct IdleTransport {
        calls: Arc<Mutex<Vec<&'static str>>>,
    }

    impl Go2Transport for IdleTransport {
        fn stop_move(&mut self) -> i32 {
            self.calls.lock().unwrap().push("stop");
            0
        }
        fn move_vel(&mut self, _: f32, _: f32, _: f32) -> i32 {
            self.calls.lock().unwrap().push("move");
            0
        }
        fn stand_up(&mut self) -> i32 { 0 }
        fn sit(&mut self) -> i32 { 0 }
        fn recovery_stand(&mut self) -> i32 { 0 }
        fn damp(&mut self) -> i32 { 0 }
        fn avoid_switch_get(&mut self) -> (i32, bool) {
            self.calls.lock().unwrap().push("avoid_get");
            (0, false)
        }
        fn avoid_switch_set(&mut self, _: bool) -> i32 { 0 }
    }

    // Idle Go2 (control_lease=false, control_assured=true) must refresh battery/temp/IMU,
    // propagate RC damping, and report stale disconnect without sending idle motion RPCs.
    #[test]
    fn go2_idle_telemetry_sync() {
        struct IdleBus {
            host: String,
            running: Arc<AtomicBool>,
            telemetry: Arc<Go2Telemetry>,
            started: Instant,
            phase: u8,
            last_state: Option<(ControlState, bool)>,
        }

        impl DriverBus for IdleBus {
            fn host_boot_id(&self) -> &str { &self.host }
            fn matched_cmd_writers(&self) -> u32 { 1 }
            fn take_latest(&mut self) -> ReadResult { ReadResult::default() }
            fn take_posture_request(&mut self) -> Option<PostureRequest> { None }
            fn take_external(&mut self) -> ExternalRead { ExternalRead::default() }
            fn write_control_state(
                &mut self,
                state: &ControlState,
                zero_output: bool,
                _stamp_s: f64,
            ) -> bool {
                self.last_state = Some((state.clone(), zero_output));
                match self.phase {
                    0 if state.control_assured && state.telemetry.battery_soc_pct == Some(82.0) => {
                        self.telemetry.on_sport(Go2SportSample {
                            mode: 1,
                            body_height: 0.30,
                            roll: 0.25,
                            pitch: 0.10,
                            ..Go2SportSample::default()
                        });
                        self.telemetry.on_low(Go2LowSample {
                            tick: 2,
                            battery_soc_pct: 61.0,
                            battery_voltage_v: 28.1,
                            battery_current_a: -4.5,
                            max_motor_temp_c: 54.0,
                            bms_valid: 1,
                            ..Go2LowSample::default()
                        });
                        self.phase = 1;
                    }
                    1 if state.telemetry.battery_soc_pct == Some(61.0)
                        && state.telemetry.max_motor_temp_c == Some(54.0)
                        && state.telemetry.roll_deg.is_some_and(|r| (r - 0.25_f64.to_degrees()).abs() < 1e-2)
                        && state.body_height_m.is_some_and(|h| (h - 0.30).abs() < 1e-3) =>
                    {
                        // Simulate RC damping while idling.
                        self.telemetry.on_sport(Go2SportSample {
                            mode: 7,
                            body_height: 0.12,
                            ..Go2SportSample::default()
                        });
                        self.phase = 2;
                    }
                    2 if state.connected
                        && !state.ready
                        && !state.control_assured
                        && !state.motors_enabled
                        && state.fsm == "damping" =>
                    {
                        // Return to standing so disconnect is tested directly from control_assured=true.
                        self.telemetry.on_sport(Go2SportSample {
                            mode: 1,
                            body_height: 0.32,
                            ..Go2SportSample::default()
                        });
                        self.phase = 3;
                    }
                    3 if state.control_assured && state.ready && state.fsm == "standing" => {
                        // Stop feeding telemetry so Go2 sport/low samples expire (>500 ms).
                        self.phase = 4;
                    }
                    4 if !state.connected
                        && !state.ready
                        && !state.control_assured
                        && !state.motors_enabled
                        && state.fsm == "unknown"
                        && state.reason == "sport_state_stale"
                        && state.telemetry.battery_soc_pct.is_none()
                        && !zero_output =>
                    {
                        self.phase = 5;
                        self.running.store(false, Ordering::SeqCst);
                    }
                    _ => {}
                }
                if self.started.elapsed() > Duration::from_secs(3) {
                    self.running.store(false, Ordering::SeqCst);
                }
                true
            }
            fn write_posture_ack(&mut self, _: &PostureAck, _: f64) -> bool { true }
            fn write_external_state(&mut self, _: &ExternalState, _: f64) -> bool { true }
            fn write_joint_state(&mut self, _: &JointState) -> bool { true }
        }

        let telemetry = Arc::new(Go2Telemetry::new());
        telemetry.on_sport(Go2SportSample {
            mode: 1,
            body_height: 0.33,
            roll: 0.05,
            pitch: 0.02,
            ..Go2SportSample::default()
        });
        telemetry.on_low(Go2LowSample {
            tick: 1,
            battery_soc_pct: 82.0,
            battery_voltage_v: 29.8,
            battery_current_a: -2.0,
            max_motor_temp_c: 38.0,
            bms_valid: 1,
            ..Go2LowSample::default()
        });

        let calls = Arc::new(Mutex::new(Vec::new()));
        let status_file = std::env::temp_dir()
            .join(format!("lt_go2_idle_{}.json", steady_now_ns()))
            .to_string_lossy()
            .into_owned();
        let cfg = DriverConfig {
            robot: "go2".to_string(),
            network_interface: "eth0".to_string(),
            poll_hz: 50.0,
            limits: Limits {
                max_linear_mps: 1.0,
                max_angular_rps: 1.0,
                command_timeout_ns: 200_000_000,
            },
            reconnect_delay_ms: 1000,
            status_file: status_file.clone(),
            ..DriverConfig::default()
        };
        let mut body = Go2Body::with_transport(
            &cfg,
            IdleTransport { calls: Arc::clone(&calls) },
            Arc::clone(&telemetry),
        );
        let running = Arc::new(AtomicBool::new(true));
        let mut bus = IdleBus {
            host: "test-host".to_string(),
            running: Arc::clone(&running),
            telemetry: Arc::clone(&telemetry),
            started: Instant::now(),
            phase: 0,
            last_state: None,
        };

        let res = run_driver_loop(&cfg, &mut body, &mut bus, &running);
        let _ = std::fs::remove_file(&status_file);
        assert!(res.is_ok(), "idle loop failed: {res:?}");
        assert_eq!(bus.phase, 5, "stuck at phase={} last={:?}", bus.phase, bus.last_state);
        assert_eq!(*calls.lock().unwrap(), vec!["avoid_get", "stop"]);
    }

    // Fresh IMU tilt above cfg.tilt_limit_deg zeroes outgoing velocity with reason
    // "tilt_limit_exceeded" and resumes normal velocity once attitude recovers.
    #[test]
    fn tilt_limit_zeroes_outgoing_velocity() {
        use crate::runtime::bus::TwistSample;

        struct TiltBody {
            roll_deg: Arc<Mutex<Option<f64>>>,
            sent: Arc<Mutex<Vec<Velocity>>>,
        }
        impl Body for TiltBody {
            fn refresh(&mut self) -> BodyResult {
                let mut r = BodyResult {
                    ok: true,
                    transport_ok: true,
                    accepted: true,
                    ..BodyResult::default()
                };
                r.state.connected = true;
                r.state.ready = true;
                r.state.control_assured = true;
                r.state.motors_enabled = true;
                r.state.fsm = "standing".to_string();
                r
            }
            fn move_vel(&mut self, vel: Velocity) -> BodyResult {
                self.sent.lock().unwrap().push(vel);
                let mut r = self.refresh();
                r.state.reason = "accepted".to_string();
                r
            }
            fn stop(&mut self) -> BodyResult {
                BodyResult {
                    ok: true,
                    transport_ok: true,
                    accepted: true,
                    stop_confirmed: true,
                    ..BodyResult::default()
                }
            }
            fn act(&mut self, _: crate::common::BodyAction) -> BodyResult { BodyResult::default() }
            fn capabilities(&self) -> crate::common::Capabilities { crate::common::Capabilities::default() }
            fn state(&self) -> BodyState {
                BodyState {
                    fresh: true,
                    telemetry: HardwareTelemetry {
                        roll_deg: *self.roll_deg.lock().unwrap(),
                        pitch_deg: Some(2.0),
                        ..HardwareTelemetry::default()
                    },
                    ..BodyState::default()
                }
            }
            fn health(&self) -> crate::common::HealthState { crate::common::HealthState::default() }
            fn diagnostics(&self) -> crate::common::AdapterDiagnostics { crate::common::AdapterDiagnostics::default() }
        }

        struct TiltBus {
            host: String,
            running: Arc<AtomicBool>,
            roll_deg: Arc<Mutex<Option<f64>>>,
            sent: Arc<Mutex<Vec<Velocity>>>,
            reasons: Arc<Mutex<Vec<String>>>,
            started: Instant,
            phase: u8,
        }
        impl DriverBus for TiltBus {
            fn host_boot_id(&self) -> &str { &self.host }
            fn matched_cmd_writers(&self) -> u32 { 1 }
            fn take_latest(&mut self) -> ReadResult {
                let now = steady_now_ns();
                ReadResult {
                    valid_samples: 1,
                    latest: Some(TwistSample {
                        host_boot_id: self.host.clone(),
                        producer_boot_id: "nav".to_string(),
                        source_boottime_ns: now as u64,
                        receive_boottime_ns: now as u64,
                        received_at_ns: now,
                        vx: 0.4,
                        vy: 0.0,
                        wz: 0.0,
                    }),
                }
            }
            fn take_posture_request(&mut self) -> Option<PostureRequest> { None }
            fn take_external(&mut self) -> ExternalRead { ExternalRead::default() }
            fn write_control_state(&mut self, state: &ControlState, zero_output: bool, _: f64) -> bool {
                self.reasons.lock().unwrap().push(state.reason.clone());
                if self.phase == 0 && state.reason == "tilt_limit_exceeded" && zero_output {
                    *self.roll_deg.lock().unwrap() = Some(5.0);
                    self.phase = 1;
                } else if self.phase == 1 && !zero_output {
                    self.phase = 2;
                    self.running.store(false, Ordering::SeqCst);
                }
                if self.started.elapsed() > Duration::from_secs(2) {
                    self.running.store(false, Ordering::SeqCst);
                }
                let _ = &self.sent;
                true
            }
            fn write_posture_ack(&mut self, _: &PostureAck, _: f64) -> bool { true }
            fn write_external_state(&mut self, _: &ExternalState, _: f64) -> bool { true }
            fn write_joint_state(&mut self, _: &JointState) -> bool { true }
        }

        let roll_deg = Arc::new(Mutex::new(Some(35.0)));
        let sent = Arc::new(Mutex::new(Vec::new()));
        let reasons = Arc::new(Mutex::new(Vec::new()));
        let status_file = std::env::temp_dir()
            .join(format!("lt_tilt_{}.json", steady_now_ns()))
            .to_string_lossy()
            .into_owned();
        let cfg = DriverConfig {
            robot: "doso".to_string(),
            poll_hz: 100.0,
            tilt_limit_deg: 30.0,
            status_file: status_file.clone(),
            ..DriverConfig::default()
        };
        let mut body = TiltBody { roll_deg: Arc::clone(&roll_deg), sent: Arc::clone(&sent) };
        let running = Arc::new(AtomicBool::new(true));
        let mut bus = TiltBus {
            host: "test".to_string(),
            running: Arc::clone(&running),
            roll_deg,
            sent: Arc::clone(&sent),
            reasons: Arc::clone(&reasons),
            started: Instant::now(),
            phase: 0,
        };
        assert!(run_driver_loop(&cfg, &mut body, &mut bus, &running).is_ok());
        let _ = std::fs::remove_file(&status_file);
        assert_eq!(bus.phase, 2, "reasons={:?} sent={:?}", reasons.lock().unwrap(), sent.lock().unwrap());
        let recorded = sent.lock().unwrap();
        assert!(recorded.iter().any(|v| v.is_zero()), "expected zeroed command while tilted");
        assert!(recorded.iter().any(|v| (v.vx_mps - 0.4).abs() < 1e-9), "expected motion after recovery");
    }

    // Active stair gait allows up to 45 deg pitch for real 34-39 deg stairs while keeping
    // the 30 deg lateral roll ceiling and 30 deg flat-ground pitch limit enforced.
    #[test]
    fn stairs_pitch_clamp_guards_roll() {
        struct StubBody {
            roll_deg: f64,
            pitch_deg: f64,
        }
        impl Body for StubBody {
            fn refresh(&mut self) -> BodyResult { BodyResult::default() }
            fn move_vel(&mut self, _: Velocity) -> BodyResult { BodyResult::default() }
            fn stop(&mut self) -> BodyResult { BodyResult::default() }
            fn act(&mut self, _: crate::common::BodyAction) -> BodyResult { BodyResult::default() }
            fn capabilities(&self) -> crate::common::Capabilities { crate::common::Capabilities::default() }
            fn state(&self) -> BodyState {
                BodyState {
                    fresh: true,
                    telemetry: HardwareTelemetry {
                        roll_deg: Some(self.roll_deg),
                        pitch_deg: Some(self.pitch_deg),
                        ..HardwareTelemetry::default()
                    },
                    ..BodyState::default()
                }
            }
            fn health(&self) -> crate::common::HealthState { crate::common::HealthState::default() }
            fn diagnostics(&self) -> crate::common::AdapterDiagnostics { crate::common::AdapterDiagnostics::default() }
        }

        let cfg = DriverConfig {
            tilt_limit_deg: 30.0,
            stairs_up_profile: "stairs".to_string(),
            stairs_down_profile: "stairs".to_string(),
            ..DriverConfig::default()
        };
        let flat_body = StubBody { roll_deg: 2.0, pitch_deg: 38.0 };
        let mut loop_state = LoopState::new(&cfg, &flat_body, 0).unwrap();

        // Flat ground clamps 38 deg pitch.
        assert!(loop_state.tilt_exceeded(&flat_body));
        // Active stairs gait allows 38 deg pitch, still clamps >45 deg pitch and >30 deg roll.
        loop_state.profile_switch.stairs_active = true;
        assert!(!loop_state.tilt_exceeded(&StubBody { roll_deg: 5.0, pitch_deg: 38.0 }));
        assert!(loop_state.tilt_exceeded(&StubBody { roll_deg: 31.0, pitch_deg: 38.0 }));
        assert!(loop_state.tilt_exceeded(&StubBody { roll_deg: 5.0, pitch_deg: 46.0 }));
    }
}
