#![forbid(unsafe_code)]

//! MuJoCo driver bridge state machine reusing `lingtu_motion_core_rs`.

use lingtu_motion_core_rs::common::Velocity;
use lingtu_motion_core_rs::core::{ActionReason, Limits, MotionCore};
use lingtu_motion_core_rs::freshness::CommandFreshnessInput;
use lingtu_motion_core_rs::writer_gate::CmdVelWriterGate;

use crate::mujoco_driver_bridge_protocol::{
    valid_boot_id, valid_producer_token, ActivateMessage, AppliedMessage, BridgeCommand,
    BridgeCommandKind, BridgeFaultCode, BridgeWalk, DeactivateMessage, HeartbeatMessage,
    StopMessage,
};

// Matches DOSO `IDLE_LEASE_RELEASE_DELAY_NS` so stationary sim settles below navd's 400 ms hold.
const IDLE_LEASE_RELEASE_DELAY_NS: i64 = 300_000_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BridgeLifecycle {
    AwaitWriter,
    AwaitController,
    ActivatingZero,
    Ready,
    DeactivatingZero,
    Stopped,
    FaultClosed,
}

impl BridgeLifecycle {
    pub fn name(self) -> &'static str {
        match self {
            Self::AwaitWriter => "await_writer",
            Self::AwaitController => "await_controller",
            Self::ActivatingZero => "activating_zero",
            Self::Ready => "ready",
            Self::DeactivatingZero => "deactivating_zero",
            Self::Stopped => "stopped",
            Self::FaultClosed => "fault_closed",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BridgeStopCause {
    None,
    Planned,
    InvalidCommand,
    RejectedCommand,
    QueuedCommandExpired,
    RequestedSafety,
    CommandTimeout,
    HeartbeatTimeout,
    WriterMissing,
    WriterAmbiguous,
}

impl BridgeStopCause {
    pub fn name(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::Planned => "planned_shutdown",
            Self::InvalidCommand => "invalid_command",
            Self::RejectedCommand => "rejected_command",
            Self::QueuedCommandExpired => "queued_command_expired",
            Self::RequestedSafety => "requested_safety_stop",
            Self::CommandTimeout => "command_timeout",
            Self::HeartbeatTimeout => "heartbeat_timeout",
            Self::WriterMissing => "writer_missing",
            Self::WriterAmbiguous => "writer_ambiguous",
        }
    }

    fn is_recoverable_safety_stop(self) -> bool {
        matches!(
            self,
            Self::InvalidCommand
                | Self::RejectedCommand
                | Self::QueuedCommandExpired
                | Self::RequestedSafety
                | Self::CommandTimeout
        )
    }
}

#[derive(Debug, Clone)]
pub struct BridgeConfig {
    pub bridge_boot_id: String,
    pub expected_product_session_id: String,
    pub limits: Limits,
    pub heartbeat_timeout_ns: i64,
    pub apply_timeout_ns: i64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct NavCommand {
    pub host_boot_id: String,
    pub producer_boot_id: String,
    pub output_sequence: u64,
    pub source_time_ns: i64,
    pub arrival_time_ns: i64,
    pub frame: String,
    pub vx: f64,
    pub vy: f64,
    pub wz: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BridgeStatus {
    pub lifecycle: BridgeLifecycle,
    pub ready: bool,
    pub lease_valid: bool,
    pub has_pending: bool,
    pub has_latest: bool,
    pub accepted_sequence: u64,
    pub lease_remaining_ms: u32,
    pub applied_walk: BridgeWalk,
    pub zero_output: bool,
    pub stop_cause: BridgeStopCause,
    pub fault: BridgeFaultCode,
    pub controller_boot_id: String,
}

#[derive(Debug, Clone)]
struct QueuedNav {
    producer_boot_id: String,
    output_sequence: u64,
    walk: BridgeWalk,
    source_time_ns: i64,
    queued_at_ns: i64,
}

fn same_double(left: f64, right: f64) -> bool {
    if left != right {
        return false;
    }
    left != 0.0 || left.is_sign_negative() == right.is_sign_negative()
}

fn to_bridge_walk(velocity: Velocity, limits: &Limits) -> BridgeWalk {
    BridgeWalk {
        x: if velocity.vx_mps == 0.0 {
            0.0
        } else {
            velocity.vx_mps / limits.max_linear_mps
        },
        y: if velocity.vy_mps == 0.0 {
            0.0
        } else {
            velocity.vy_mps / limits.max_linear_mps
        },
        z: if velocity.yaw_rps == 0.0 {
            0.0
        } else {
            velocity.yaw_rps / limits.max_angular_rps
        },
    }
}

fn is_zero_walk(walk: BridgeWalk) -> bool {
    walk.x == 0.0 && walk.y == 0.0 && walk.z == 0.0
}

fn is_stop_zero(kind: BridgeCommandKind) -> bool {
    matches!(
        kind,
        BridgeCommandKind::DeactivateZero
            | BridgeCommandKind::WriterFaultZero
            | BridgeCommandKind::SafetyZero
    )
}

#[derive(Debug, Clone)]
pub struct MujocoDriverBridgeCore {
    config: BridgeConfig,
    motion_core: MotionCore,
    writer_gate: CmdVelWriterGate,
    lifecycle: BridgeLifecycle,
    fault: BridgeFaultCode,
    stop_cause: BridgeStopCause,
    controller_boot_id: String,
    last_control_seq: u64,
    last_heartbeat_step_seq: u64,
    last_applied_step_seq: u64,
    activation_applied_step_seq: u64,
    last_bridge_command_seq: u64,
    accepted_sequence: u64,
    last_applied_walk: BridgeWalk,
    last_controller_arrival_ns: i64,
    has_controller_arrival: bool,
    idle_zero_since_ns: Option<i64>,
    pending_issued_at_ns: i64,
    pending: Option<BridgeCommand>,
    latest: Option<QueuedNav>,
    stopped_evidence: Option<StopMessage>,
}

impl MujocoDriverBridgeCore {
    pub fn new(config: BridgeConfig) -> Result<Self, String> {
        if !valid_boot_id(&config.bridge_boot_id) {
            return Err(
                "bridge_boot_id must be lowercase 32 hexadecimal characters".to_owned(),
            );
        }
        if !valid_producer_token(&config.expected_product_session_id) {
            return Err("expected_product_session_id is not a safe token".to_owned());
        }
        if config.heartbeat_timeout_ns <= 0 {
            return Err("heartbeat_timeout must be positive".to_owned());
        }
        if config.apply_timeout_ns <= 0 {
            return Err("apply_timeout must be positive".to_owned());
        }
        let motion_core = MotionCore::new(
            config.limits,
            config.expected_product_session_id.clone(),
        )
        .map_err(|e| e.message)?;
        Ok(Self {
            config,
            motion_core,
            writer_gate: CmdVelWriterGate::new(),
            lifecycle: BridgeLifecycle::AwaitWriter,
            fault: BridgeFaultCode::None,
            stop_cause: BridgeStopCause::None,
            controller_boot_id: String::new(),
            last_control_seq: 0,
            last_heartbeat_step_seq: 0,
            last_applied_step_seq: 0,
            activation_applied_step_seq: 0,
            last_bridge_command_seq: 0,
            accepted_sequence: 0,
            last_applied_walk: BridgeWalk::default(),
            last_controller_arrival_ns: 0,
            has_controller_arrival: false,
            idle_zero_since_ns: None,
            pending_issued_at_ns: 0,
            pending: None,
            latest: None,
            stopped_evidence: None,
        })
    }

    fn terminal(&self) -> bool {
        matches!(
            self.lifecycle,
            BridgeLifecycle::Stopped | BridgeLifecycle::FaultClosed
        )
    }

    fn controller_identity_matches(
        &self,
        bridge_boot_id: &str,
        controller_boot_id: &str,
    ) -> bool {
        bridge_boot_id == self.config.bridge_boot_id
            && !self.controller_boot_id.is_empty()
            && controller_boot_id == self.controller_boot_id
    }

    fn heartbeat_fresh(&self, now_ns: i64) -> bool {
        self.has_controller_arrival
            && now_ns >= self.last_controller_arrival_ns
            && (now_ns as i128 - self.last_controller_arrival_ns as i128)
                < self.config.heartbeat_timeout_ns as i128
    }

    fn heartbeat_expired(&self, now_ns: i64) -> bool {
        self.has_controller_arrival
            && now_ns >= self.last_controller_arrival_ns
            && (now_ns as i128 - self.last_controller_arrival_ns as i128)
                >= self.config.heartbeat_timeout_ns as i128
    }

    fn lease_remaining_ms(&self, now_ns: i64) -> u32 {
        if !self.heartbeat_fresh(now_ns) {
            return 0;
        }
        let elapsed_ms = (now_ns as i128 - self.last_controller_arrival_ns as i128) / 1_000_000;
        let timeout_ms = (self.config.heartbeat_timeout_ns as i128) / 1_000_000;
        let remaining = timeout_ms - elapsed_ms;
        if remaining <= 0 {
            return 0;
        }
        remaining.min(u32::MAX as i128) as u32
    }

    fn check_deadlines(&mut self, now_ns: i64) -> bool {
        if self.terminal() {
            return false;
        }
        if (self.pending.is_some() && now_ns < self.pending_issued_at_ns)
            || (self.has_controller_arrival && now_ns < self.last_controller_arrival_ns)
        {
            self.fail(BridgeFaultCode::ProtocolViolation);
            return false;
        }
        if self.pending.is_some()
            && (now_ns as i128)
                >= (self.pending_issued_at_ns as i128) + (self.config.apply_timeout_ns as i128)
        {
            self.fail(BridgeFaultCode::ApplyTimeout);
            return false;
        }
        true
    }

    pub fn on_writer_count(&mut self, matched_writers: u32, now_ns: i64) -> Option<BridgeCommand> {
        if self.terminal() {
            return None;
        }
        if !self.controller_boot_id.is_empty() && !self.check_deadlines(now_ns) {
            return None;
        }
        let decision = self.writer_gate.update(matched_writers);
        if self.lifecycle == BridgeLifecycle::AwaitWriter {
            if decision.ready {
                self.lifecycle = BridgeLifecycle::AwaitController;
            } else if matched_writers > 1 {
                self.fail(BridgeFaultCode::WriterAmbiguous);
            }
            return None;
        }
        if decision.ready {
            if self.heartbeat_expired(now_ns) && self.stop_cause == BridgeStopCause::None {
                return self.request_stop(BridgeStopCause::HeartbeatTimeout, now_ns);
            }
            return None;
        }
        if self.controller_boot_id.is_empty() {
            return None;
        }
        let cause = if matched_writers == 0 {
            BridgeStopCause::WriterMissing
        } else {
            BridgeStopCause::WriterAmbiguous
        };
        self.request_stop(cause, now_ns)
    }

    pub fn on_activate(
        &mut self,
        message: &ActivateMessage,
        now_ns: i64,
    ) -> Option<BridgeCommand> {
        if self.terminal() {
            return None;
        }
        if self.lifecycle != BridgeLifecycle::AwaitController
            || !self.writer_gate.ready()
            || message.bridge_boot_id != self.config.bridge_boot_id
            || !valid_boot_id(&message.controller_boot_id)
            || message.control_seq == 0
            || message.control_seq <= self.last_control_seq
        {
            self.fail(BridgeFaultCode::ProtocolViolation);
            return None;
        }
        self.controller_boot_id = message.controller_boot_id.clone();
        self.last_control_seq = message.control_seq;
        self.last_controller_arrival_ns = now_ns;
        self.has_controller_arrival = true;
        self.lifecycle = BridgeLifecycle::ActivatingZero;
        let action = self.motion_core.force_stop(ActionReason::ConnectProbe);
        let walk = to_bridge_walk(action.velocity, &self.config.limits);
        self.issue(
            BridgeCommandKind::ActivationZero,
            String::new(),
            0,
            walk,
            now_ns,
        )
    }

    fn applied_matches(&self, message: &AppliedMessage, command: &BridgeCommand) -> bool {
        message.bridge_boot_id == command.bridge_boot_id
            && message.controller_boot_id == command.controller_boot_id
            && message.bridge_command_seq == command.bridge_command_seq
            && message.kind == command.kind
            && message.producer_boot_id == command.producer_boot_id
            && message.output_sequence == command.output_sequence
            && same_double(message.walk_x, command.walk.x)
            && same_double(message.walk_y, command.walk.y)
            && same_double(message.walk_z, command.walk.z)
            && message.applied_step_seq > 0
            && message.applied_step_seq > self.last_applied_step_seq
            && message.applied_step_seq > self.last_heartbeat_step_seq
    }

    pub fn on_applied(&mut self, message: &AppliedMessage, now_ns: i64) -> Option<BridgeCommand> {
        if self.lifecycle == BridgeLifecycle::FaultClosed {
            return None;
        }
        if self.lifecycle == BridgeLifecycle::Stopped {
            self.fail(BridgeFaultCode::ProtocolViolation);
            return None;
        }
        if !self.check_deadlines(now_ns) {
            return None;
        }
        if self.heartbeat_expired(now_ns) && self.stop_cause == BridgeStopCause::None {
            let _ = self.request_stop(BridgeStopCause::HeartbeatTimeout, now_ns);
        }
        let matches = match &self.pending {
            Some(pending) => {
                self.controller_identity_matches(
                    &message.bridge_boot_id,
                    &message.controller_boot_id,
                ) && self.applied_matches(message, pending)
            }
            None => false,
        };
        if !matches {
            self.fail(BridgeFaultCode::ProtocolViolation);
            return None;
        }

        let applied = self.pending.take().unwrap();
        self.accepted_sequence = applied.bridge_command_seq;
        self.last_applied_walk = applied.walk;
        self.last_applied_step_seq = message.applied_step_seq;

        if self.stop_cause != BridgeStopCause::None {
            if self.stop_cause == BridgeStopCause::Planned
                && applied.kind != BridgeCommandKind::DeactivateZero
            {
                let out = self.issue_stop_zero(now_ns);
                self.update_idle_zero_timer(now_ns);
                return out;
            }
            if is_stop_zero(applied.kind) {
                self.complete_stop(message, now_ns);
                self.update_idle_zero_timer(now_ns);
                return None;
            }
            let out = self.issue_stop_zero(now_ns);
            self.update_idle_zero_timer(now_ns);
            return out;
        }

        if applied.kind == BridgeCommandKind::ActivationZero {
            self.activation_applied_step_seq = message.applied_step_seq;
            self.lifecycle = BridgeLifecycle::ActivatingZero;
            self.update_idle_zero_timer(now_ns);
            return None;
        }
        if applied.kind != BridgeCommandKind::Nav {
            self.fail(BridgeFaultCode::ProtocolViolation);
            return None;
        }

        if let Some(latest) = self.latest.take() {
            let timeout = self.config.limits.command_timeout_ns as i128;
            if now_ns < latest.source_time_ns
                || (now_ns as i128 - latest.source_time_ns as i128) >= timeout
                || now_ns < latest.queued_at_ns
                || (now_ns as i128 - latest.queued_at_ns as i128) >= timeout
            {
                return self.request_stop(BridgeStopCause::QueuedCommandExpired, now_ns);
            }
            let out = self.issue_queued_nav(latest, now_ns);
            self.update_idle_zero_timer(now_ns);
            return out;
        }
        self.update_idle_zero_timer(now_ns);
        None
    }

    pub fn on_heartbeat(
        &mut self,
        message: &HeartbeatMessage,
        now_ns: i64,
    ) -> Option<BridgeCommand> {
        if self.terminal() {
            return None;
        }
        if !self.check_deadlines(now_ns) {
            return None;
        }
        if self.heartbeat_expired(now_ns) && self.stop_cause == BridgeStopCause::None {
            return self.request_stop(BridgeStopCause::HeartbeatTimeout, now_ns);
        }
        if !self.controller_identity_matches(&message.bridge_boot_id, &message.controller_boot_id)
            || message.control_seq == 0
            || message.control_seq <= self.last_control_seq
            || message.step_seq == 0
            || message.step_seq < self.last_heartbeat_step_seq
        {
            self.fail(BridgeFaultCode::ProtocolViolation);
            return None;
        }
        self.last_control_seq = message.control_seq;
        self.last_heartbeat_step_seq = message.step_seq;
        self.last_controller_arrival_ns = now_ns;
        self.has_controller_arrival = true;
        if self.lifecycle == BridgeLifecycle::ActivatingZero
            && self.pending.is_none()
            && self.activation_applied_step_seq > 0
            && message.step_seq >= self.activation_applied_step_seq
        {
            self.lifecycle = BridgeLifecycle::Ready;
        }
        None
    }

    pub fn on_deactivate(
        &mut self,
        message: &DeactivateMessage,
        now_ns: i64,
    ) -> Option<BridgeCommand> {
        if self.terminal() {
            return None;
        }
        if !self.check_deadlines(now_ns) {
            return None;
        }
        if self.heartbeat_expired(now_ns) && self.stop_cause == BridgeStopCause::None {
            return self.request_stop(BridgeStopCause::HeartbeatTimeout, now_ns);
        }
        if !self.controller_identity_matches(&message.bridge_boot_id, &message.controller_boot_id)
            || message.control_seq == 0
            || message.control_seq <= self.last_control_seq
        {
            self.fail(BridgeFaultCode::ProtocolViolation);
            return None;
        }
        self.last_control_seq = message.control_seq;
        if self
            .pending
            .as_ref()
            .is_some_and(|p| p.kind == BridgeCommandKind::Nav)
        {
            self.pending = None;
        }
        self.request_stop(BridgeStopCause::Planned, now_ns)
    }

    pub fn submit_nav(&mut self, command: &NavCommand) -> Option<BridgeCommand> {
        if self.terminal()
            || self.lifecycle != BridgeLifecycle::Ready
            || self.stop_cause != BridgeStopCause::None
        {
            return None;
        }
        if !self.check_deadlines(command.arrival_time_ns) {
            return None;
        }
        if self.heartbeat_expired(command.arrival_time_ns) {
            return self.request_stop(BridgeStopCause::HeartbeatTimeout, command.arrival_time_ns);
        }
        let producer_valid = valid_producer_token(&command.producer_boot_id);
        let sequence_valid = command.output_sequence != 0;
        let source_valid = command.source_time_ns > 0;
        let arrival_valid = command.arrival_time_ns > 0;
        let source_future =
            arrival_valid && source_valid && command.arrival_time_ns < command.source_time_ns;
        if !producer_valid || !sequence_valid || !source_valid || !arrival_valid || source_future {
            eprintln!(
                "mujoco_driver_bridge: invalid command producer={} sequence={} \
                 source_ns={} arrival_ns={} source_minus_arrival_ns={}",
                if producer_valid { 1 } else { 0 },
                command.output_sequence,
                command.source_time_ns,
                command.arrival_time_ns,
                command.source_time_ns.saturating_sub(command.arrival_time_ns),
            );
            return self.request_stop(BridgeStopCause::InvalidCommand, command.arrival_time_ns);
        }

        let freshness = CommandFreshnessInput {
            host_boot_id: &command.host_boot_id,
            producer_boot_id: &command.producer_boot_id,
            source_boottime_ns: command.source_time_ns,
            receive_boottime_ns: command.arrival_time_ns,
        };
        let result = self.motion_core.accept_fresh(
            &freshness,
            &command.frame,
            command.vx,
            command.vy,
            command.wz,
            command.arrival_time_ns,
        );
        let Some(action) = result.action else {
            return self.request_stop(BridgeStopCause::RejectedCommand, command.arrival_time_ns);
        };
        if !result.freshness.accepted || action.reason != ActionReason::Command {
            return self.request_stop(BridgeStopCause::RejectedCommand, command.arrival_time_ns);
        }

        let queued = QueuedNav {
            producer_boot_id: command.producer_boot_id.clone(),
            output_sequence: command.output_sequence,
            walk: to_bridge_walk(action.velocity, &self.config.limits),
            source_time_ns: command.source_time_ns,
            queued_at_ns: command.arrival_time_ns,
        };
        if self.pending.is_some() {
            self.latest = Some(queued);
            self.update_idle_zero_timer(command.arrival_time_ns);
            return None;
        }
        let out = self.issue_queued_nav(queued, command.arrival_time_ns);
        self.update_idle_zero_timer(command.arrival_time_ns);
        out
    }

    pub fn request_safety_stop(&mut self, now_ns: i64) -> Option<BridgeCommand> {
        if self.terminal() || self.controller_boot_id.is_empty() {
            return None;
        }
        if !self.check_deadlines(now_ns) {
            return None;
        }
        if self.heartbeat_expired(now_ns) && self.stop_cause == BridgeStopCause::None {
            return self.request_stop(BridgeStopCause::HeartbeatTimeout, now_ns);
        }
        self.request_stop(BridgeStopCause::RequestedSafety, now_ns)
    }

    pub fn poll(&mut self, now_ns: i64) -> Option<BridgeCommand> {
        if self.terminal() {
            return None;
        }
        if !self.check_deadlines(now_ns) {
            return None;
        }
        if self.heartbeat_expired(now_ns) && self.stop_cause == BridgeStopCause::None {
            return self.request_stop(BridgeStopCause::HeartbeatTimeout, now_ns);
        }
        if self.lifecycle == BridgeLifecycle::Ready
            && self.stop_cause == BridgeStopCause::None
            && self.motion_core.poll(now_ns).is_some()
        {
            return self.request_stop(BridgeStopCause::CommandTimeout, now_ns);
        }
        None
    }

    pub fn controller_eof(&mut self) {
        if !self.terminal() {
            self.fail(BridgeFaultCode::ControllerEof);
        }
    }

    pub fn protocol_fault(&mut self) {
        if !self.terminal() {
            self.fail(BridgeFaultCode::ProtocolViolation);
        }
    }

    fn walk_all_zero(&self) -> bool {
        is_zero_walk(self.last_applied_walk)
            && self.pending.as_ref().is_none_or(|c| is_zero_walk(c.walk))
            && self.latest.as_ref().is_none_or(|c| is_zero_walk(c.walk))
    }

    fn update_idle_zero_timer(&mut self, now_ns: i64) {
        if self.accepted_sequence != 0 && self.walk_all_zero() {
            self.idle_zero_since_ns.get_or_insert(now_ns);
        } else {
            self.idle_zero_since_ns = None;
        }
    }

    pub fn status(&self, now_ns: i64) -> BridgeStatus {
        let ready = self.lifecycle == BridgeLifecycle::Ready
            && self.stop_cause == BridgeStopCause::None
            && self.writer_gate.ready()
            && self.heartbeat_fresh(now_ns);
        // Continuous zero-velocity streaming faster than the sim step rate keeps
        // pending/latest populated with zero commands; only nonzero commands in flight
        // or still applied invalidate zero_output.
        let zero_output = self.accepted_sequence != 0
            && self.fault == BridgeFaultCode::None
            && (self.heartbeat_fresh(now_ns) || self.lifecycle == BridgeLifecycle::Stopped)
            && self.walk_all_zero();
        let idle_lease_released = zero_output
            && self.idle_zero_since_ns.is_some_and(|since| {
                now_ns >= since
                    && (now_ns as i128 - since as i128) >= IDLE_LEASE_RELEASE_DELAY_NS as i128
            });
        let lease_valid = !self.terminal()
            && self.writer_gate.ready()
            && self.heartbeat_fresh(now_ns)
            && !idle_lease_released;
        BridgeStatus {
            lifecycle: self.lifecycle,
            ready,
            lease_valid,
            has_pending: self.pending.is_some(),
            has_latest: self.latest.is_some(),
            accepted_sequence: self.accepted_sequence,
            lease_remaining_ms: self.lease_remaining_ms(now_ns),
            applied_walk: self.last_applied_walk,
            zero_output,
            stop_cause: self.stop_cause,
            fault: self.fault,
            controller_boot_id: self.controller_boot_id.clone(),
        }
    }

    pub fn stopped_evidence(&self) -> Option<&StopMessage> {
        self.stopped_evidence.as_ref()
    }

    fn issue(
        &mut self,
        kind: BridgeCommandKind,
        producer_boot_id: String,
        output_sequence: u64,
        walk: BridgeWalk,
        now_ns: i64,
    ) -> Option<BridgeCommand> {
        if self.pending.is_some() {
            self.fail(BridgeFaultCode::ProtocolViolation);
            return None;
        }
        if self.last_bridge_command_seq == u64::MAX {
            self.fail(BridgeFaultCode::CommandSequenceOverflow);
            return None;
        }
        self.last_bridge_command_seq += 1;
        let command = BridgeCommand {
            bridge_boot_id: self.config.bridge_boot_id.clone(),
            controller_boot_id: self.controller_boot_id.clone(),
            bridge_command_seq: self.last_bridge_command_seq,
            kind,
            producer_boot_id,
            output_sequence,
            walk,
        };
        self.pending = Some(command.clone());
        self.pending_issued_at_ns = now_ns;
        Some(command)
    }

    fn issue_queued_nav(&mut self, command: QueuedNav, now_ns: i64) -> Option<BridgeCommand> {
        self.issue(
            BridgeCommandKind::Nav,
            command.producer_boot_id,
            command.output_sequence,
            command.walk,
            now_ns,
        )
    }

    fn request_stop(&mut self, cause: BridgeStopCause, now_ns: i64) -> Option<BridgeCommand> {
        if self.terminal() {
            return None;
        }
        if self.stop_cause == BridgeStopCause::None
            || cause == BridgeStopCause::WriterMissing
            || cause == BridgeStopCause::WriterAmbiguous
            || (cause == BridgeStopCause::Planned
                && self.stop_cause.is_recoverable_safety_stop())
        {
            self.stop_cause = cause;
        }

        self.latest = None;
        self.lifecycle = BridgeLifecycle::DeactivatingZero;
        let _ = self.motion_core.force_stop(if cause == BridgeStopCause::Planned {
            ActionReason::Shutdown
        } else {
            ActionReason::Fault
        });
        if self.pending.is_some() {
            self.update_idle_zero_timer(now_ns);
            return None;
        }
        let out = self.issue_stop_zero(now_ns);
        self.update_idle_zero_timer(now_ns);
        out
    }

    fn issue_stop_zero(&mut self, now_ns: i64) -> Option<BridgeCommand> {
        let kind = if self.stop_cause == BridgeStopCause::Planned {
            BridgeCommandKind::DeactivateZero
        } else if matches!(
            self.stop_cause,
            BridgeStopCause::WriterMissing | BridgeStopCause::WriterAmbiguous
        ) {
            BridgeCommandKind::WriterFaultZero
        } else {
            BridgeCommandKind::SafetyZero
        };
        self.issue(kind, String::new(), 0, BridgeWalk::default(), now_ns)
    }

    fn complete_stop(&mut self, message: &AppliedMessage, now_ns: i64) {
        let cause = self.stop_cause;
        self.stop_cause = BridgeStopCause::None;
        self.latest = None;

        if cause == BridgeStopCause::Planned {
            self.lifecycle = BridgeLifecycle::Stopped;
            self.stopped_evidence = Some(StopMessage {
                bridge_boot_id: self.config.bridge_boot_id.clone(),
                controller_boot_id: self.controller_boot_id.clone(),
                bridge_command_seq: self.accepted_sequence,
                applied_step_seq: message.applied_step_seq,
                kind: message.kind,
            });
            return;
        }
        if cause == BridgeStopCause::WriterMissing {
            self.fail(BridgeFaultCode::WriterMissing);
            return;
        }
        if cause == BridgeStopCause::WriterAmbiguous {
            self.fail(BridgeFaultCode::WriterAmbiguous);
            return;
        }
        if cause == BridgeStopCause::HeartbeatTimeout {
            self.fail(BridgeFaultCode::HeartbeatTimeout);
            return;
        }
        if cause.is_recoverable_safety_stop()
            && self.writer_gate.ready()
            && self.heartbeat_fresh(now_ns)
        {
            self.lifecycle = BridgeLifecycle::Ready;
            return;
        }
        self.fail(BridgeFaultCode::HeartbeatTimeout);
    }

    fn fail(&mut self, fault: BridgeFaultCode) {
        self.lifecycle = BridgeLifecycle::FaultClosed;
        self.fault = fault;
        self.stop_cause = BridgeStopCause::None;
        self.pending = None;
        self.latest = None;
        self.idle_zero_since_ns = None;
        self.stopped_evidence = None;
        self.motion_core.reset();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: i64 = 1_000_000;
    const SEC: i64 = 1_000_000_000;
    const BRIDGE_BOOT: &str = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
    const CTRL_BOOT: &str = "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb";
    const PRODUCT_SID: &str = "host-boot-a";

    fn test_config() -> BridgeConfig {
        BridgeConfig {
            bridge_boot_id: BRIDGE_BOOT.to_owned(),
            expected_product_session_id: PRODUCT_SID.to_owned(),
            limits: Limits {
                max_linear_mps: 1.0,
                max_angular_rps: 2.0,
                command_timeout_ns: 200 * MS,
            },
            heartbeat_timeout_ns: 500 * MS,
            apply_timeout_ns: 500 * MS,
        }
    }

    fn applied(cmd: &BridgeCommand, step: u64) -> AppliedMessage {
        AppliedMessage {
            bridge_boot_id: cmd.bridge_boot_id.clone(),
            controller_boot_id: cmd.controller_boot_id.clone(),
            bridge_command_seq: cmd.bridge_command_seq,
            kind: cmd.kind,
            producer_boot_id: cmd.producer_boot_id.clone(),
            output_sequence: cmd.output_sequence,
            walk_x: cmd.walk.x,
            walk_y: cmd.walk.y,
            walk_z: cmd.walk.z,
            applied_step_seq: step,
        }
    }

    fn heartbeat(control_seq: u64, step_seq: u64) -> HeartbeatMessage {
        HeartbeatMessage {
            bridge_boot_id: BRIDGE_BOOT.to_owned(),
            controller_boot_id: CTRL_BOOT.to_owned(),
            control_seq,
            step_seq,
        }
    }

    fn nav(arrival_ns: i64, output_sequence: u64, vx: f64) -> NavCommand {
        NavCommand {
            host_boot_id: PRODUCT_SID.to_owned(),
            producer_boot_id: "navd".to_owned(),
            output_sequence,
            source_time_ns: arrival_ns - MS,
            arrival_time_ns: arrival_ns,
            frame: "body".to_owned(),
            vx,
            vy: 0.0,
            wz: 0.0,
        }
    }

    // Stationary zero-output releases lease_valid after 300 ms while keeping ready=true and
    // zero_output=true; active non-zero motion re-asserts lease_valid immediately.
    #[test]
    fn idle_zero_releases_lease() {
        let t0 = 10 * SEC;
        let mut core = MujocoDriverBridgeCore::new(test_config()).unwrap();
        assert!(core.on_writer_count(1, t0).is_none());
        let act = core
            .on_activate(
                &ActivateMessage {
                    bridge_boot_id: BRIDGE_BOOT.to_owned(),
                    controller_boot_id: CTRL_BOOT.to_owned(),
                    control_seq: 1,
                },
                t0 + MS,
            )
            .unwrap();
        // ActivationZero applied at t0 + 2 ms starts the 300 ms idle-zero timer.
        assert!(core.on_applied(&applied(&act, 1), t0 + 2 * MS).is_none());
        assert!(core.on_heartbeat(&heartbeat(2, 2), t0 + 3 * MS).is_none());

        let initial = core.status(t0 + 3 * MS);
        assert!(initial.ready && initial.zero_output && initial.lease_valid);

        // Streaming zero commands with fresh heartbeats must not reset the idle timer.
        let z1 = core.submit_nav(&nav(t0 + 100 * MS, 1, 0.0)).unwrap();
        assert!(core.on_applied(&applied(&z1, 3), t0 + 101 * MS).is_none());
        assert!(core.on_heartbeat(&heartbeat(3, 4), t0 + 200 * MS).is_none());
        let before_release = core.status(t0 + 301 * MS);
        assert!(before_release.ready && before_release.zero_output && before_release.lease_valid);

        let released = core.status(t0 + 302 * MS);
        assert!(released.ready && released.zero_output && !released.lease_valid);
        assert_eq!(released.lifecycle, BridgeLifecycle::Ready);

        // Active non-zero motion re-asserts lease_valid immediately.
        assert!(core.on_heartbeat(&heartbeat(4, 5), t0 + 350 * MS).is_none());
        let mv = core.submit_nav(&nav(t0 + 351 * MS, 2, 0.4)).unwrap();
        let moving = core.status(t0 + 351 * MS);
        assert!(moving.ready && !moving.zero_output && moving.lease_valid);
        assert!(core.on_applied(&applied(&mv, 6), t0 + 355 * MS).is_none());
        assert!(core.status(t0 + 355 * MS).lease_valid);

        // Returning to zero holds lease_valid until 300 ms after zero is applied, then releases.
        let z2 = core.submit_nav(&nav(t0 + 400 * MS, 3, 0.0)).unwrap();
        assert!(!core.status(t0 + 400 * MS).zero_output);
        assert!(core.status(t0 + 400 * MS).lease_valid);
        assert!(core.on_applied(&applied(&z2, 7), t0 + 410 * MS).is_none());
        let just_stopped = core.status(t0 + 410 * MS);
        assert!(just_stopped.ready && just_stopped.zero_output && just_stopped.lease_valid);

        assert!(core.on_heartbeat(&heartbeat(5, 8), t0 + 600 * MS).is_none());
        assert!(core.status(t0 + 709 * MS).lease_valid);
        let settled = core.status(t0 + 710 * MS);
        assert!(settled.ready && settled.zero_output && !settled.lease_valid);
    }
}
