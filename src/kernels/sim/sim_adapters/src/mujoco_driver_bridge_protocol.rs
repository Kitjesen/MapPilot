#![forbid(unsafe_code)]

//! Tab-delimited ASCII line protocol v2 for `lingtu_mujoco_driver_bridge`.

use std::fmt;

pub const MAX_PROTOCOL_LINE_BYTES: usize = 512;
pub const MAX_PRODUCER_TOKEN_BYTES: usize = 128;

const INTERNAL_PRODUCER_SENTINEL: &str = "-";
const ACTIVATE_NAME: &str = "LT_DRIVER_ACTIVATE_V2";
const APPLIED_NAME: &str = "LT_DRIVER_APPLIED_V2";
const HEARTBEAT_NAME: &str = "LT_DRIVER_HEARTBEAT_V2";
const DEACTIVATE_NAME: &str = "LT_DRIVER_DEACTIVATE_V2";
const COMMAND_NAME: &str = "LT_DRIVER_COMMAND_V2";
const HELLO_NAME: &str = "LT_DRIVER_HELLO_V2";
const READY_NAME: &str = "LT_DRIVER_READY_V2";
const FAULT_NAME: &str = "LT_DRIVER_FAULT_V2";
const STOPPED_NAME: &str = "LT_DRIVER_STOPPED_V2";
const PROFILE_STATE_NAME: &str = "LT_DRIVER_PROFILE_STATE_V1";
const PROFILE_REQUEST_NAME: &str = "LT_DRIVER_PROFILE_REQUEST_V1";

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProtocolError(pub String);

impl fmt::Display for ProtocolError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for ProtocolError {}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BridgeCommandKind {
    ActivationZero,
    Nav,
    DeactivateZero,
    WriterFaultZero,
    SafetyZero,
}

impl BridgeCommandKind {
    pub fn name(self) -> &'static str {
        match self {
            Self::ActivationZero => "activation_zero",
            Self::Nav => "nav",
            Self::DeactivateZero => "deactivate_zero",
            Self::WriterFaultZero => "writer_fault_zero",
            Self::SafetyZero => "safety_zero",
        }
    }

    pub fn parse(value: &str) -> Result<Self, ProtocolError> {
        match value {
            "activation_zero" => Ok(Self::ActivationZero),
            "nav" => Ok(Self::Nav),
            "deactivate_zero" => Ok(Self::DeactivateZero),
            "writer_fault_zero" => Ok(Self::WriterFaultZero),
            "safety_zero" => Ok(Self::SafetyZero),
            _ => Err(ProtocolError("unknown bridge command kind".to_owned())),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BridgeFaultCode {
    None,
    ProtocolViolation,
    ControllerEof,
    HeartbeatTimeout,
    ApplyTimeout,
    WriterMissing,
    WriterAmbiguous,
    CommandSequenceOverflow,
}

impl BridgeFaultCode {
    pub fn name(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::ProtocolViolation => "protocol_violation",
            Self::ControllerEof => "controller_eof",
            Self::HeartbeatTimeout => "heartbeat_timeout",
            Self::ApplyTimeout => "apply_timeout",
            Self::WriterMissing => "writer_missing",
            Self::WriterAmbiguous => "writer_ambiguous",
            Self::CommandSequenceOverflow => "command_sequence_overflow",
        }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BridgeWalk {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BridgeCommand {
    pub bridge_boot_id: String,
    pub controller_boot_id: String,
    pub bridge_command_seq: u64,
    pub kind: BridgeCommandKind,
    pub producer_boot_id: String,
    pub output_sequence: u64,
    pub walk: BridgeWalk,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ActivateMessage {
    pub bridge_boot_id: String,
    pub controller_boot_id: String,
    pub control_seq: u64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct AppliedMessage {
    pub bridge_boot_id: String,
    pub controller_boot_id: String,
    pub bridge_command_seq: u64,
    pub kind: BridgeCommandKind,
    pub producer_boot_id: String,
    pub output_sequence: u64,
    pub walk_x: f64,
    pub walk_y: f64,
    pub walk_z: f64,
    pub applied_step_seq: u64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HeartbeatMessage {
    pub bridge_boot_id: String,
    pub controller_boot_id: String,
    pub control_seq: u64,
    pub step_seq: u64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DeactivateMessage {
    pub bridge_boot_id: String,
    pub controller_boot_id: String,
    pub control_seq: u64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReadyMessage {
    pub bridge_boot_id: String,
    pub controller_boot_id: String,
    pub accepted_sequence: u64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HelloMessage {
    pub bridge_boot_id: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FaultMessage {
    pub bridge_boot_id: String,
    pub controller_boot_id: String,
    pub fault: BridgeFaultCode,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StopMessage {
    pub bridge_boot_id: String,
    pub controller_boot_id: String,
    pub bridge_command_seq: u64,
    pub applied_step_seq: u64,
    pub kind: BridgeCommandKind,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProfileRequest {
    pub task_id: String,
    pub requirement: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProfileState {
    pub bridge_boot_id: String,
    pub controller_boot_id: String,
    pub task_id: String,
    pub requirement: String,
    pub phase: String,
    pub requested_profile: String,
    pub active_profile: String,
    pub reason: String,
}

#[derive(Debug, Clone, PartialEq)]
pub enum ControllerMessage {
    Activate(ActivateMessage),
    Applied(AppliedMessage),
    Heartbeat(HeartbeatMessage),
    Deactivate(DeactivateMessage),
    ProfileState(ProfileState),
}

pub fn valid_boot_id(value: &str) -> bool {
    value.len() == 32
        && value
            .bytes()
            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
}

pub fn valid_producer_token(value: &str) -> bool {
    let bytes = value.as_bytes();
    if bytes.is_empty() || bytes.len() > MAX_PRODUCER_TOKEN_BYTES || !bytes[0].is_ascii_alphanumeric()
    {
        return false;
    }
    bytes.iter().all(|&b| {
        b.is_ascii_alphanumeric() || matches!(b, b'.' | b'_' | b':' | b'@' | b'-')
    })
}

fn require_boot_id(value: &str, field: &str) -> Result<(), ProtocolError> {
    if !valid_boot_id(value) {
        return Err(ProtocolError(format!("{field} must be lowercase 32 hex")));
    }
    Ok(())
}

fn split_fields(line: &str) -> Result<Vec<&str>, ProtocolError> {
    if line.is_empty() {
        return Err(ProtocolError("protocol line must not be empty".to_owned()));
    }
    if line.len() > MAX_PROTOCOL_LINE_BYTES {
        return Err(ProtocolError(
            "protocol line exceeds fixed byte limit".to_owned(),
        ));
    }
    Ok(line.split('\t').collect())
}

fn require_field_count(
    fields: &[&str],
    expected: usize,
    message_name: &str,
) -> Result<(), ProtocolError> {
    if fields.len() != expected {
        return Err(ProtocolError(format!(
            "{message_name} has missing or extra fields"
        )));
    }
    Ok(())
}

fn parse_uint64(value: &str, require_positive: bool, field: &str) -> Result<u64, ProtocolError> {
    if value.is_empty() {
        return Err(ProtocolError(format!("{field} must not be empty")));
    }
    if !value.bytes().all(|b| b.is_ascii_digit()) {
        return Err(ProtocolError(format!("{field} must be decimal uint64")));
    }
    let parsed: u64 = value
        .parse()
        .map_err(|_| ProtocolError(format!("{field} overflows uint64")))?;
    if require_positive && parsed == 0 {
        return Err(ProtocolError(format!("{field} must be greater than zero")));
    }
    Ok(parsed)
}

fn valid_double_grammar(value: &str) -> bool {
    let bytes = value.as_bytes();
    if bytes.is_empty() {
        return false;
    }
    let mut index = 0usize;
    if bytes[index] == b'-' {
        index += 1;
    }
    let consume_digits = |idx: &mut usize| -> bool {
        let begin = *idx;
        while *idx < bytes.len() && bytes[*idx].is_ascii_digit() {
            *idx += 1;
        }
        *idx > begin
    };
    if !consume_digits(&mut index) {
        return false;
    }
    if index < bytes.len() && bytes[index] == b'.' {
        index += 1;
        if !consume_digits(&mut index) {
            return false;
        }
    }
    if index < bytes.len() && matches!(bytes[index], b'e' | b'E') {
        index += 1;
        if index < bytes.len() && matches!(bytes[index], b'+' | b'-') {
            index += 1;
        }
        if !consume_digits(&mut index) {
            return false;
        }
    }
    index == bytes.len()
}

fn parse_finite_double(value: &str, field: &str) -> Result<f64, ProtocolError> {
    if !valid_double_grammar(value) {
        return Err(ProtocolError(format!("{field} has invalid double grammar")));
    }
    let parsed: f64 = value
        .parse()
        .map_err(|_| ProtocolError(format!("{field} must be finite")))?;
    if !parsed.is_finite() {
        return Err(ProtocolError(format!("{field} must be finite")));
    }
    Ok(parsed)
}

fn exact_zero(value: f64) -> bool {
    value == 0.0 && !value.is_sign_negative()
}

fn validate_command_payload(
    kind: BridgeCommandKind,
    producer_boot_id: &str,
    output_sequence: u64,
    walk_x: f64,
    walk_y: f64,
    walk_z: f64,
) -> Result<(), ProtocolError> {
    if !walk_x.is_finite() || !walk_y.is_finite() || !walk_z.is_finite() {
        return Err(ProtocolError("command walk must be finite".to_owned()));
    }
    if kind == BridgeCommandKind::Nav {
        if !valid_producer_token(producer_boot_id) || producer_boot_id == INTERNAL_PRODUCER_SENTINEL
        {
            return Err(ProtocolError("Nav producer token is invalid".to_owned()));
        }
        if output_sequence == 0 {
            return Err(ProtocolError(
                "Nav output sequence must be greater than zero".to_owned(),
            ));
        }
        return Ok(());
    }
    if !producer_boot_id.is_empty()
        || output_sequence != 0
        || !exact_zero(walk_x)
        || !exact_zero(walk_y)
        || !exact_zero(walk_z)
    {
        return Err(ProtocolError(
            "internal zero must have empty identity and exact zero walk".to_owned(),
        ));
    }
    Ok(())
}

fn format_double(value: f64) -> Result<String, ProtocolError> {
    if !value.is_finite() {
        return Err(ProtocolError(
            "cannot serialize non-finite double".to_owned(),
        ));
    }
    Ok(format!("{value}"))
}

fn checked_serialized_line(line: String) -> Result<String, ProtocolError> {
    if line.len() > MAX_PROTOCOL_LINE_BYTES {
        return Err(ProtocolError(
            "serialized protocol line exceeds fixed byte limit".to_owned(),
        ));
    }
    Ok(line)
}

pub fn parse_controller_line(line: &str) -> Result<ControllerMessage, ProtocolError> {
    let fields = split_fields(line)?;
    let message_name = fields[0];
    if message_name == PROFILE_STATE_NAME {
        require_field_count(&fields, 9, message_name)?;
        require_boot_id(fields[1], "bridge_boot_id")?;
        require_boot_id(fields[2], "controller_boot_id")?;
        if !valid_producer_token(fields[3]) {
            return Err(ProtocolError("invalid profile task_id".to_owned()));
        }
        let field_or_empty = |i: usize| {
            if fields[i] == "-" {
                String::new()
            } else {
                fields[i].to_owned()
            }
        };
        return Ok(ControllerMessage::ProfileState(ProfileState {
            bridge_boot_id: field_or_empty(1),
            controller_boot_id: field_or_empty(2),
            task_id: field_or_empty(3),
            requirement: field_or_empty(4),
            phase: field_or_empty(5),
            requested_profile: field_or_empty(6),
            active_profile: field_or_empty(7),
            reason: field_or_empty(8),
        }));
    }
    if message_name == ACTIVATE_NAME {
        require_field_count(&fields, 4, message_name)?;
        require_boot_id(fields[1], "bridge_boot_id")?;
        require_boot_id(fields[2], "controller_boot_id")?;
        return Ok(ControllerMessage::Activate(ActivateMessage {
            bridge_boot_id: fields[1].to_owned(),
            controller_boot_id: fields[2].to_owned(),
            control_seq: parse_uint64(fields[3], true, "control_seq")?,
        }));
    }
    if message_name == HEARTBEAT_NAME {
        require_field_count(&fields, 5, message_name)?;
        require_boot_id(fields[1], "bridge_boot_id")?;
        require_boot_id(fields[2], "controller_boot_id")?;
        return Ok(ControllerMessage::Heartbeat(HeartbeatMessage {
            bridge_boot_id: fields[1].to_owned(),
            controller_boot_id: fields[2].to_owned(),
            control_seq: parse_uint64(fields[3], true, "control_seq")?,
            step_seq: parse_uint64(fields[4], true, "step_seq")?,
        }));
    }
    if message_name == DEACTIVATE_NAME {
        require_field_count(&fields, 4, message_name)?;
        require_boot_id(fields[1], "bridge_boot_id")?;
        require_boot_id(fields[2], "controller_boot_id")?;
        return Ok(ControllerMessage::Deactivate(DeactivateMessage {
            bridge_boot_id: fields[1].to_owned(),
            controller_boot_id: fields[2].to_owned(),
            control_seq: parse_uint64(fields[3], true, "control_seq")?,
        }));
    }
    if message_name == APPLIED_NAME {
        require_field_count(&fields, 11, message_name)?;
        require_boot_id(fields[1], "bridge_boot_id")?;
        require_boot_id(fields[2], "controller_boot_id")?;
        let kind = BridgeCommandKind::parse(fields[4])?;
        if kind != BridgeCommandKind::Nav && fields[5] != INTERNAL_PRODUCER_SENTINEL {
            return Err(ProtocolError(
                "internal zero producer field must be exactly '-'".to_owned(),
            ));
        }
        let producer = if fields[5] == INTERNAL_PRODUCER_SENTINEL {
            String::new()
        } else {
            fields[5].to_owned()
        };
        let output_sequence = parse_uint64(fields[6], false, "output_sequence")?;
        let walk_x = parse_finite_double(fields[7], "walk_x")?;
        let walk_y = parse_finite_double(fields[8], "walk_y")?;
        let walk_z = parse_finite_double(fields[9], "walk_z")?;
        validate_command_payload(kind, &producer, output_sequence, walk_x, walk_y, walk_z)?;
        return Ok(ControllerMessage::Applied(AppliedMessage {
            bridge_boot_id: fields[1].to_owned(),
            controller_boot_id: fields[2].to_owned(),
            bridge_command_seq: parse_uint64(fields[3], true, "bridge_command_seq")?,
            kind,
            producer_boot_id: producer,
            output_sequence,
            walk_x,
            walk_y,
            walk_z,
            applied_step_seq: parse_uint64(fields[10], true, "applied_step_seq")?,
        }));
    }
    Err(ProtocolError("unknown controller message name".to_owned()))
}

pub fn serialize_command(command: &BridgeCommand) -> Result<String, ProtocolError> {
    require_boot_id(&command.bridge_boot_id, "bridge_boot_id")?;
    require_boot_id(&command.controller_boot_id, "controller_boot_id")?;
    if command.bridge_command_seq == 0 {
        return Err(ProtocolError(
            "bridge_command_seq must be greater than zero".to_owned(),
        ));
    }
    validate_command_payload(
        command.kind,
        &command.producer_boot_id,
        command.output_sequence,
        command.walk.x,
        command.walk.y,
        command.walk.z,
    )?;
    let producer = if command.producer_boot_id.is_empty() {
        INTERNAL_PRODUCER_SENTINEL
    } else {
        &command.producer_boot_id
    };
    checked_serialized_line(format!(
        "{COMMAND_NAME}\t{}\t{}\t{}\t{}\t{producer}\t{}\t{}\t{}\t{}",
        command.bridge_boot_id,
        command.controller_boot_id,
        command.bridge_command_seq,
        command.kind.name(),
        command.output_sequence,
        format_double(command.walk.x)?,
        format_double(command.walk.y)?,
        format_double(command.walk.z)?,
    ))
}

pub fn serialize_hello(hello: &HelloMessage) -> Result<String, ProtocolError> {
    require_boot_id(&hello.bridge_boot_id, "bridge_boot_id")?;
    checked_serialized_line(format!("{HELLO_NAME}\t{}", hello.bridge_boot_id))
}

pub fn serialize_profile_request(
    request: &ProfileRequest,
    bridge_boot_id: &str,
    controller_boot_id: &str,
) -> Result<String, ProtocolError> {
    require_boot_id(bridge_boot_id, "bridge_boot_id")?;
    require_boot_id(controller_boot_id, "controller_boot_id")?;
    if !valid_producer_token(&request.task_id)
        || !matches!(
            request.requirement.as_str(),
            "stairs_up" | "stairs_down" | "restore" | "hold"
        )
    {
        return Err(ProtocolError("invalid profile request".to_owned()));
    }
    checked_serialized_line(format!(
        "{PROFILE_REQUEST_NAME}\t{bridge_boot_id}\t{controller_boot_id}\t{}\t{}",
        request.task_id, request.requirement
    ))
}

pub fn serialize_ready(ready: &ReadyMessage) -> Result<String, ProtocolError> {
    require_boot_id(&ready.bridge_boot_id, "bridge_boot_id")?;
    require_boot_id(&ready.controller_boot_id, "controller_boot_id")?;
    if ready.accepted_sequence == 0 {
        return Err(ProtocolError(
            "accepted_sequence must be greater than zero".to_owned(),
        ));
    }
    checked_serialized_line(format!(
        "{READY_NAME}\t{}\t{}\t{}",
        ready.bridge_boot_id, ready.controller_boot_id, ready.accepted_sequence
    ))
}

pub fn serialize_fault(fault: &FaultMessage) -> Result<String, ProtocolError> {
    require_boot_id(&fault.bridge_boot_id, "bridge_boot_id")?;
    if !fault.controller_boot_id.is_empty() {
        require_boot_id(&fault.controller_boot_id, "controller_boot_id")?;
    }
    if fault.fault == BridgeFaultCode::None {
        return Err(ProtocolError(
            "FAULT requires a non-empty typed fault code".to_owned(),
        ));
    }
    let controller = if fault.controller_boot_id.is_empty() {
        INTERNAL_PRODUCER_SENTINEL
    } else {
        &fault.controller_boot_id
    };
    checked_serialized_line(format!(
        "{FAULT_NAME}\t{}\t{controller}\t{}",
        fault.bridge_boot_id,
        fault.fault.name()
    ))
}

pub fn serialize_stopped(stopped: &StopMessage) -> Result<String, ProtocolError> {
    require_boot_id(&stopped.bridge_boot_id, "bridge_boot_id")?;
    require_boot_id(&stopped.controller_boot_id, "controller_boot_id")?;
    if stopped.bridge_command_seq == 0 {
        return Err(ProtocolError(
            "STOPPED bridge_command_seq must be greater than zero".to_owned(),
        ));
    }
    if stopped.applied_step_seq == 0 {
        return Err(ProtocolError(
            "STOPPED applied_step_seq must be greater than zero".to_owned(),
        ));
    }
    if stopped.kind != BridgeCommandKind::DeactivateZero {
        return Err(ProtocolError(
            "STOPPED kind must be deactivate_zero".to_owned(),
        ));
    }
    checked_serialized_line(format!(
        "{STOPPED_NAME}\t{}\t{}\t{}\t{}\tdeactivate_zero",
        stopped.bridge_boot_id,
        stopped.controller_boot_id,
        stopped.bridge_command_seq,
        stopped.applied_step_seq
    ))
}
