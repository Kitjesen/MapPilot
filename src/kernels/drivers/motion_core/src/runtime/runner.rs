#![forbid(unsafe_code)]

//! Pure-Rust main motion driver loop preserving all safety gates, on-demand
//! control lease management, posture/profile handoffs, and atomic status publication.

use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use lingtu_zenoh_bus::generated::topics;

use crate::common::{
    BodyResult, MotionError, Velocity, CMD_DAMP, CMD_DISABLE_MOTORS, K_DRIVER_MOTION_PRINCIPAL,
    K_LEASE_REFRESH_PERIOD_MS,
};
use crate::config::DriverConfig;
use crate::core::{Action, ActionReason, MotionCore};
use crate::posture::PostureControl;
use crate::profile_switch::ProfileSwitch;
use crate::runtime::body::{steady_now_ns, wall_epoch_s, Body, BodyBridge};
use crate::runtime::bus::DriverBus;
use crate::status::{
    record_freshness_decision, record_motion_output, write_status_file, RuntimeStats,
    StatusSnapshot,
};
use crate::writer_gate::{CmdVelWriterDecision, CmdVelWriterGate};

const MS_NS: i64 = 1_000_000;
const SEC_NS: i64 = 1_000_000_000;
const CONTROL_STATE_PERIOD_NS: i64 = 50 * MS_NS;
const JOINT_STATE_PERIOD_NS: i64 = 34 * MS_NS;
const CONTROL_INSPECT_PERIOD_NS: i64 = 200 * MS_NS;
// Shorter than navd's 400 ms settled hold so DOSO releases its walking lease into
// active standing before physical_settled completes.
const IDLE_LEASE_RELEASE_DELAY_NS: i64 = 300 * MS_NS;
const EXTERNAL_STATE_PERIOD_NS: i64 = 20 * MS_NS;
const LEASE_REFRESH_PERIOD_NS: i64 = K_LEASE_REFRESH_PERIOD_MS * MS_NS;
const POSTURE_INSPECT_PERIOD_NS: i64 = 100 * MS_NS;
const STOP_LOG_REPEAT_PERIOD_NS: i64 = 5 * SEC_NS;

fn output_kind(action: &Action) -> &'static str {
    match action.reason {
        ActionReason::Command => {
            if action.velocity.is_zero() {
                "commanded_zero"
            } else {
                "motion_command"
            }
        }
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
    writer_gate: CmdVelWriterGate,
    profile_switch: ProfileSwitch,
    posture_control: PostureControl,
    stats: RuntimeStats,
    last_zero_cmd_ns: i64,
    zero_producer: String,
    next_probe_ns: i64,
    next_acquire_ns: i64,
    next_control_state_ns: i64,
    idle_lease_since_ns: i64,
    writer_fault_active: bool,
    last_stop_log_key: String,
    last_stop_log_ns: i64,
    suppressed_stop_logs: u64,
    last_nonzero_accepted_seq: u64,
    zero_confirm_seq: u64,
}

impl<'a> LoopState<'a> {
    fn new(cfg: &'a DriverConfig, body: &dyn Body, host_boot_id: &str, now_ns: i64) -> Result<Self, MotionError> {
        let core = MotionCore::new(cfg.limits, host_boot_id)?;
        let mut stats = RuntimeStats::default();
        stats.capabilities = body.capabilities();
        Ok(Self {
            cfg,
            reconnect_delay_ns: cfg.reconnect_delay_ms.saturating_mul(MS_NS),
            core,
            writer_gate: CmdVelWriterGate::new(),
            profile_switch: ProfileSwitch::new(&cfg.stairs_up_profile, &cfg.stairs_down_profile),
            posture_control: PostureControl::new(),
            stats,
            last_zero_cmd_ns: 0,
            zero_producer: String::new(),
            next_probe_ns: now_ns,
            next_acquire_ns: now_ns,
            next_control_state_ns: now_ns,
            idle_lease_since_ns: 0,
            writer_fault_active: false,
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

    fn apply_result(&mut self, body: &dyn Body, result: &BodyResult) {
        self.stats.connected = result.transport_ok && result.state.connected;
        self.stats.control = result.state.clone();
        self.stats.body = body.state();
        self.stats.health = body.health();
        self.stats.control.connected = self.stats.connected;
        self.stats.ready = result.state.ready;
        if !result.transport_ok {
            self.stats.control.ready = false;
            self.stats.control.control_assured = false;
            if self.stats.control.reason.is_empty() {
                self.stats.control.reason = "transport_error".to_string();
            }
        }
        self.stats.last_error = result.error.clone();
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
        self.stats.body = body.state();
        self.stats.health = body.health();
        self.stats.control.connected = result.transport_ok;
        self.stats.control.ready = false;

        if result.confirms_stop() {
            self.stats.zero_output = true;
            self.stats.zeros_sent += 1;
            let body_snap = self.stats.body;
            let output = self.stats.last_output_kind.clone();
            record_motion_output(
                &mut self.stats,
                Velocity::default(),
                &body_snap,
                &output,
                wall_epoch_s(),
            );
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
        let should_log = self.last_stop_log_key != log_key
            || self.last_stop_log_ns == 0
            || (log_now - self.last_stop_log_ns) >= STOP_LOG_REPEAT_PERIOD_NS;
        if should_log {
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
            let output = self.stats.last_output_kind.clone();
            let stamp = self.stats.last_send_s;
            record_motion_output(&mut self.stats, Velocity::default(), &body_snap, &output, stamp);
        }
        self.stats.last_error = reason.to_string();
        let _ = self.publish_control_state(bus);
        self.next_control_state_ns = steady_now_ns() + CONTROL_STATE_PERIOD_NS;
    }

    fn send(&mut self, body: &mut dyn Body, bus: &mut dyn DriverBus, action: &Action, now_ns: i64) {
        let started = steady_now_ns();
        self.stats.zero_output = false;
        let result = body.move_vel(action.velocity);
        let call_ms = (steady_now_ns() - started) as f64 / 1e6;
        self.stats.backend_calls += u64::from(result.calls);
        self.stats.last_reason = action.reason.name().to_string();
        self.apply_result(body, &result);

        let op = if action.velocity.is_zero() {
            "zero"
        } else {
            "move"
        };
        if !result.transport_ok {
            self.stats.backend_errors += 1;
            let reason = self.stats.control.reason.clone();
            self.stop_output(body, bus, &reason, op, call_ms, false);
            self.next_probe_ns = now_ns + self.reconnect_delay_ns;
            return;
        }
        if !result.accepted {
            self.stats.command_rejections += 1;
            if self.stats.capabilities.control_lease
                && result.transport_ok
                && !result.state.lease_valid
            {
                self.stats.zero_output = true;
                self.note_zero_without_walk();
                self.stats.last_send_s = wall_epoch_s();
                self.stats.last_output_kind = "preempted_zero".to_string();
                self.idle_lease_since_ns = 0;
                let _ = self.publish_control_state(bus);
                self.next_control_state_ns = now_ns + CONTROL_STATE_PERIOD_NS;
                self.next_probe_ns = now_ns + CONTROL_INSPECT_PERIOD_NS;
                self.next_acquire_ns = now_ns + self.reconnect_delay_ns;
                return;
            }
            let reason = result.state.reason.clone();
            self.stop_output(body, bus, &reason, op, call_ms, result.stop_confirmed);
            self.next_probe_ns = now_ns + self.reconnect_delay_ns;
            self.next_acquire_ns = self.next_probe_ns;
            return;
        }

        self.stats.last_error.clear();
        self.stats.zero_output = action.velocity.is_zero();
        self.zero_confirm_seq = self
            .zero_confirm_seq
            .max(self.stats.control.accepted_sequence);
        if !self.stats.zero_output {
            self.last_nonzero_accepted_seq = self.zero_confirm_seq;
        }
        self.stats.last_send_s = wall_epoch_s();
        self.stats.last_output_kind = output_kind(action).to_string();
        let body_snap = self.stats.body;
        let output = self.stats.last_output_kind.clone();
        let stamp = self.stats.last_send_s;
        record_motion_output(&mut self.stats, action.velocity, &body_snap, &output, stamp);
        if action.reason == ActionReason::Command {
            self.stats.commands_sent += 1;
        } else {
            self.stats.zeros_sent += 1;
        }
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
            if !acquiring {
                let reason = self.stats.control.reason.clone();
                self.stop_output(body, bus, &reason, "refresh", call_ms, false);
            } else {
                self.stats.zero_output = false;
            }
            self.next_probe_ns = now_ns + self.reconnect_delay_ns;
            self.next_acquire_ns = self.next_probe_ns;
            return;
        }

        if !result.accepted {
            self.stats.lease_rejections += 1;
            if self.stats.capabilities.control_lease && !result.state.lease_valid {
                self.stats.zero_output = true;
                self.idle_lease_since_ns = 0;
                if !acquiring {
                    self.stats.last_output_kind = "preempted_zero".to_string();
                }
                let _ = self.publish_control_state(bus);
                self.next_control_state_ns = now_ns + CONTROL_STATE_PERIOD_NS;
                self.next_probe_ns = now_ns + CONTROL_INSPECT_PERIOD_NS;
                self.next_acquire_ns = now_ns + self.reconnect_delay_ns;
                return;
            }
            let reason = result.state.reason.clone();
            self.stop_output(
                body,
                bus,
                &reason,
                if acquiring { "acquire" } else { "refresh" },
                call_ms,
                false,
            );
            self.next_probe_ns = now_ns + self.reconnect_delay_ns;
            self.next_acquire_ns = self.next_probe_ns;
            return;
        }

        self.stats.last_error.clear();
        self.next_probe_ns = now_ns + LEASE_REFRESH_PERIOD_NS;
    }

    fn update_writer_gate(&mut self, bus: &dyn DriverBus) -> CmdVelWriterDecision {
        let decision = self.writer_gate.update(bus.matched_cmd_writers());
        self.stats.matched_cmd_vel_writers = decision.matched_writers;
        self.stats.cmd_vel_writer_ready = decision.ready;
        self.stats.cmd_vel_writer_reason = decision.reason.name().to_string();
        decision
    }

    fn fail_writer_gate(
        &mut self,
        body: &mut dyn Body,
        bus: &mut dyn DriverBus,
        decision: CmdVelWriterDecision,
    ) {
        self.stats.cmd_vel_writer_faults += 1;
        self.stats.last_output_kind = "writer_gate_stop".to_string();
        let reason = decision.reason.name();
        let fail_prefix = format!("{reason}:stop_unconfirmed");
        let _ = self.stop_and_release(body, reason, &fail_prefix);
        self.core.reset();
        self.writer_fault_active = true;
        let _ = self.publish_control_state(bus);
        let now = steady_now_ns();
        self.next_control_state_ns = now + CONTROL_STATE_PERIOD_NS;
        self.next_probe_ns = now + self.reconnect_delay_ns;
    }

    fn receive_command(&mut self, bus: &mut dyn DriverBus) {
        let read = bus.take_latest();
        self.stats.dds_samples += read.valid_samples;
        let Some(sample) = read.latest else {
            return;
        };
        self.stats.last_receive_s = wall_epoch_s();
        let freshness = sample.freshness_input();
        let cmd = self.core.accept_fresh(
            &freshness,
            "body",
            sample.vx,
            sample.vy,
            sample.wz,
            sample.received_at_ns,
        );
        record_freshness_decision(&mut self.stats, cmd.freshness);
        if !cmd.freshness.accepted {
            return;
        }
        if let Some(action) = cmd.action {
            if action.reason == ActionReason::Command && action.velocity.is_zero() {
                self.last_zero_cmd_ns = sample.received_at_ns;
                self.zero_producer = sample.producer_boot_id;
                return;
            }
        }
        self.last_zero_cmd_ns = 0;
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
            "shutdown_stop".to_string()
        } else {
            "fault_stop".to_string()
        };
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
    let host_boot_id = bus.host_boot_id().to_string();
    let mut state = LoopState::new(cfg, body, &host_boot_id, start_ns)?;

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

        let writer_decision = state.update_writer_gate(bus);
        if !writer_decision.ready {
            if !state.writer_fault_active || writer_decision.requires_stop {
                state.fail_writer_gate(body, bus, writer_decision);
            } else if state.stats.capabilities.control_lease && now_ns >= state.next_probe_ns {
                state.inspect_control(body, now_ns);
                let _ = state.publish_control_state(bus);
            }
            if now_ns >= next_status_ns {
                state.write_status(body);
                next_status_ns = now_ns + SEC_NS;
            }
            next_tick_ns = sleep_until_next_tick(next_tick_ns, period_ns);
            continue;
        }
        state.writer_fault_active = false;

        state.receive_command(bus);

        if let Some(req) = bus.take_profile_request(wall_epoch_s()) {
            if !state.posture_control.holds_motion() {
                state.profile_switch.request(&req, now_ns);
            }
        }

        if let Some(req) = bus.take_posture_request() {
            let fresh_zero = state.fresh_zero(now_ns);
            let profile_busy =
                state.profile_switch.holds_motion() && !state.profile_switch.needs_command();
            let reply = {
                let mut bridge = BodyBridge::new(body);
                state.posture_control.request(
                    &req,
                    &mut bridge,
                    &state.zero_producer,
                    fresh_zero,
                    profile_busy,
                )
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
                    state.stats.ready = res.state.ready;
                    if res.stop_confirmed {
                        state.stats.zero_output = state.stats.connected;
                        state.note_zero_without_walk();
                    }
                }
            }
            let _ = bus.write_posture_ack(&reply.ack, wall_epoch_s());
            state.next_control_state_ns = now_ns;
        }

        let held_before = state.profile_switch.holds_motion();
        let posture_held_before = state.posture_control.holds_motion();
        if !body.external_selected() {
            let fresh_zero = state.fresh_zero(now_ns);
            let mut bridge = BodyBridge::new(body);
            state.profile_switch.step(&mut bridge, now_ns, fresh_zero);
        }
        let profile_hold = state.profile_switch.holds_motion();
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
                state.posture_control.observe_body(&body.state());
                state.next_probe_ns = now_ns + POSTURE_INSPECT_PERIOD_NS;
            }
            state.stats.ready = false;
            state.stats.control.ready = false;
            if let Some(action) = state.core.take(steady_now_ns()) {
                if action.velocity.is_zero()
                    && ((state.stats.capabilities.control_lease
                        && state.stats.control.lease_valid)
                        || !state.stats.zero_output)
                {
                    let _ = state.stop_and_release(
                        body,
                        "posture_hold_stop",
                        "posture_hold_stop_unconfirmed",
                    );
                }
            }
            state.posture_control.observe_body(&body.state());
            state.core.reset();
        } else if profile_hold {
            if !held_before {
                if state.stats.capabilities.control_lease {
                    let _ = state.stop_and_release(
                        body,
                        "profile_transition",
                        "profile_transition_stop_unconfirmed",
                    );
                } else {
                    state.stats.zero_output = false;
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
            if held_before {
                state.next_probe_ns = now_ns;
                state.next_acquire_ns = now_ns;
            }
            if state.stats.control.control_assured {
                if now_ns >= state.next_probe_ns {
                    state.refresh_control(body, bus, now_ns, false);
                }
            } else if now_ns >= state.next_probe_ns {
                state.inspect_control(body, now_ns);
            }
            state.receive_command(bus);
            let send_time_ns = steady_now_ns();
            if let Some(action) = state.core.take(send_time_ns) {
                let want_motion =
                    action.reason == ActionReason::Command && !action.velocity.is_zero();
                if !state.stats.control.control_assured {
                    let was_zero = state.stats.zero_output;
                    if !want_motion {
                        state.idle_lease_since_ns = 0;
                        state.stats.last_reason = action.reason.name().to_string();
                        let lease_clear =
                            state.stats.connected && !state.stats.control.lease_valid;
                        state.stats.zero_output = lease_clear;
                        if lease_clear {
                            state.note_zero_without_walk();
                            state.stats.last_send_s = wall_epoch_s();
                            state.stats.last_output_kind = "idle_no_lease".to_string();
                            let body_snap = state.stats.body;
                            let output = state.stats.last_output_kind.clone();
                            let stamp = state.stats.last_send_s;
                            record_motion_output(
                                &mut state.stats,
                                Velocity::default(),
                                &body_snap,
                                &output,
                                stamp,
                            );
                        }
                        if state.stats.zero_output != was_zero {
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
                            state.idle_lease_since_ns =
                                if still_wants_motion { 0 } else { post_ns };
                            state.send(body, bus, &effective, post_ns);
                            state.next_control_state_ns = post_ns;
                        } else {
                            state.stats.last_reason = action.reason.name().to_string();
                            state.stats.zero_output =
                                state.stats.connected && !state.stats.control.lease_valid;
                            if owner_blocked {
                                state.stats.control.reason =
                                    if state.stats.control.owner == "yunzhuo" {
                                        "preempted_by_yunzhuo".to_string()
                                    } else {
                                        "preempted".to_string()
                                    };
                            }
                            state.next_control_state_ns = send_time_ns;
                        }
                    }
                } else {
                    state.send(body, bus, &action, send_time_ns);
                    state.next_control_state_ns = send_time_ns;
                    if !state.stats.control.control_assured || want_motion {
                        state.idle_lease_since_ns = 0;
                    } else {
                        let release_now = action.reason != ActionReason::Command;
                        if state.idle_lease_since_ns == 0 {
                            state.idle_lease_since_ns = send_time_ns;
                        }
                        if release_now
                            || (send_time_ns - state.idle_lease_since_ns)
                                >= IDLE_LEASE_RELEASE_DELAY_NS
                        {
                            let _ = state.stop_and_release(
                                body,
                                "idle_released",
                                "idle_stop_unconfirmed",
                            );
                            state.next_control_state_ns = send_time_ns;
                            state.next_probe_ns = send_time_ns + CONTROL_INSPECT_PERIOD_NS;
                        }
                    }
                }
            } else if state.stats.control.control_assured
                && state.idle_lease_since_ns != 0
                && (send_time_ns - state.idle_lease_since_ns) >= IDLE_LEASE_RELEASE_DELAY_NS
            {
                let _ = state.stop_and_release(body, "idle_released", "idle_stop_unconfirmed");
                state.next_control_state_ns = send_time_ns;
                state.next_probe_ns = send_time_ns + CONTROL_INSPECT_PERIOD_NS;
            }
        } else {
            if held_before || posture_held_before {
                state.next_probe_ns = now_ns;
            }
            if now_ns >= state.next_probe_ns {
                state.refresh_control(body, bus, now_ns, false);
            }
            // Vendor maintenance may block; re-read newest command and check expiry afterward.
            state.receive_command(bus);
            let send_time_ns = steady_now_ns();
            if let Some(action) = state.core.take(send_time_ns) {
                state.send(body, bus, &action, send_time_ns);
                state.next_control_state_ns = send_time_ns;
            }
        }

        if now_ns >= next_external_state_ns {
            let _ = bus.write_external_state(&body.external_state(), wall_epoch_s());
            next_external_state_ns = now_ns + EXTERNAL_STATE_PERIOD_NS;
        }
        if now_ns >= state.next_control_state_ns {
            let _ = state.publish_control_state(bus);
            let _ = bus.write_profile_state(state.profile_switch.status(), wall_epoch_s());
            state.next_control_state_ns = now_ns + CONTROL_STATE_PERIOD_NS;
        }
        if now_ns >= next_status_ns {
            state.write_status(body);
            next_status_ns = now_ns + SEC_NS;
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
