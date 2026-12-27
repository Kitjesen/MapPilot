#![forbid(unsafe_code)]

//! Pure-Rust `lingtu_mujoco_driver_bridge` binary (`sim/adapters/dds/mujoco_driver_bridge.cpp`).

use std::env;
use std::fs::{self, File};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::process::{self, ExitCode};
use std::thread;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use lingtu_motion_core_rs::core::Limits;
use lingtu_sim_adapters::dds_domain::parse_supported_dds_domain_id;
use lingtu_sim_adapters::local_endpoint_os;
use lingtu_sim_adapters::local_endpoint_server::{
    to_hex, ClientStream, EndpointError, LocalEndpointServer, ServerConfig,
};
use lingtu_sim_adapters::mujoco_driver_bridge_core::{
    BridgeConfig, BridgeLifecycle, BridgeStatus, BridgeStopCause, MujocoDriverBridgeCore,
    NavCommand,
};
use lingtu_sim_adapters::mujoco_driver_bridge_protocol::{
    parse_controller_line, serialize_command, serialize_fault, serialize_hello,
    serialize_profile_request, serialize_ready, serialize_stopped, valid_boot_id,
    valid_producer_token, BridgeCommand, BridgeCommandKind, BridgeFaultCode, ControllerMessage,
    FaultMessage, HelloMessage, ProfileRequest, ProfileState, ProtocolError, ReadyMessage,
};
use lingtu_sim_adapters::run_plan_process_environment::{
    load_run_plan_process_environment, EndpointFiles, RunPlanProcessEnvironment,
};
use lingtu_sim_adapters::runtime_os::{
    bridge_now_ns, install_stop_signal_handlers, stop_requested, StdinPipePoller,
};
use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, TypedPublisher, TypedSubscriber};

const CONTROL_STATE_PERIOD_NS: i64 = 50_000_000;
const ENDPOINT_ACCEPT_POLL: Duration = Duration::from_millis(250);
const ENDPOINT_IO_TIMEOUT: Duration = Duration::from_secs(2);
const ENDPOINT_POLL_TIMEOUT: Duration = Duration::from_millis(1);
const ENDPOINT_ROLE: &str = "driver_bridge";
const ENDPOINT_PROTOCOL: &str = "driver-v2";

const USAGE: &str = "usage: lingtu_mujoco_driver_bridge --domain-id N --ready-file PATH \
--bridge-boot-id 32_HEX --expected-host-boot-id TOKEN \
or: lingtu_mujoco_driver_bridge --domain-id N --local-endpoint \
[--max-linear-mps N] [--max-angular-rps N] \
[--command-timeout-ms N] [--heartbeat-timeout-ms N] \
[--apply-timeout-ms N] [--poll-ms N]";

struct Config {
    domain_id: i32,
    ready_file: PathBuf,
    bridge_boot_id: String,
    expected_product_session_id: String,
    limits: Limits,
    heartbeat_timeout_ms: u64,
    apply_timeout_ms: u64,
    poll_period: Duration,
    local_endpoint: bool,
    endpoint_environment: Option<RunPlanProcessEnvironment>,
    help: bool,
}

fn random_boot_id() -> Result<String, String> {
    let bytes = local_endpoint_os::secure_random(16)
        .map_err(|_| "failed to generate random bridge boot id".to_owned())?;
    Ok(to_hex(&bytes))
}

fn parse_positive_integer(value: &str, option: &str, maximum: u64) -> Result<u64, String> {
    if value.is_empty() || !value.bytes().all(|b| b.is_ascii_digit()) {
        return Err(format!("{option} must be a positive bounded integer"));
    }
    let parsed: u64 = value
        .parse()
        .map_err(|_| format!("{option} must be a positive bounded integer"))?;
    if parsed == 0 || parsed > maximum {
        return Err(format!("{option} must be a positive bounded integer"));
    }
    Ok(parsed)
}

fn parse_positive_double(value: &str, option: &str) -> Result<f64, String> {
    let parsed: f64 = value
        .parse()
        .map_err(|_| format!("{option} must be finite and positive"))?;
    if !parsed.is_finite() || parsed <= 0.0 {
        return Err(format!("{option} must be finite and positive"));
    }
    Ok(parsed)
}

fn parse_args(args: &[String]) -> Result<Config, String> {
    let mut cfg = Config {
        domain_id: 0,
        ready_file: PathBuf::new(),
        bridge_boot_id: String::new(),
        expected_product_session_id: String::new(),
        limits: Limits::default(),
        heartbeat_timeout_ms: 500,
        apply_timeout_ms: 500,
        poll_period: Duration::from_millis(5),
        local_endpoint: false,
        endpoint_environment: None,
        help: false,
    };
    let mut ready_file_set = false;
    let mut bridge_boot_id_set = false;
    let mut expected_product_session_id_set = false;

    let mut i = 0usize;
    while i < args.len() {
        let arg = args[i].as_str();
        let next = |idx: &mut usize| -> Result<String, String> {
            *idx += 1;
            args.get(*idx)
                .cloned()
                .ok_or_else(|| format!("missing value for {arg}"))
        };
        match arg {
            "--domain-id" => cfg.domain_id = parse_supported_dds_domain_id(&next(&mut i)?)?,
            "--ready-file" => {
                cfg.ready_file = PathBuf::from(next(&mut i)?);
                ready_file_set = true;
            }
            "--bridge-boot-id" => {
                cfg.bridge_boot_id = next(&mut i)?;
                bridge_boot_id_set = true;
            }
            "--expected-host-boot-id" => {
                cfg.expected_product_session_id = next(&mut i)?;
                expected_product_session_id_set = true;
            }
            "--local-endpoint" => cfg.local_endpoint = true,
            "--max-linear-mps" => cfg.limits.max_linear_mps = parse_positive_double(&next(&mut i)?, arg)?,
            "--max-angular-rps" => {
                cfg.limits.max_angular_rps = parse_positive_double(&next(&mut i)?, arg)?;
            }
            "--command-timeout-ms" => {
                let ms = parse_positive_integer(&next(&mut i)?, arg, 60_000)?;
                cfg.limits.command_timeout_ns = (ms as i64) * 1_000_000;
            }
            "--heartbeat-timeout-ms" => {
                cfg.heartbeat_timeout_ms = parse_positive_integer(&next(&mut i)?, arg, 60_000)?;
            }
            "--apply-timeout-ms" => {
                cfg.apply_timeout_ms = parse_positive_integer(&next(&mut i)?, arg, 60_000)?;
            }
            "--poll-ms" => {
                let ms = parse_positive_integer(&next(&mut i)?, arg, 1_000)?;
                cfg.poll_period = Duration::from_millis(ms);
            }
            "--help" | "-h" => cfg.help = true,
            _ => return Err(format!("unknown argument: {arg}")),
        }
        i += 1;
    }

    if cfg.help {
        return Ok(cfg);
    }
    if cfg.local_endpoint {
        if ready_file_set || bridge_boot_id_set || expected_product_session_id_set {
            return Err(
                "--local-endpoint rejects legacy ready-file and boot-id arguments".to_owned(),
            );
        }
        let env_cfg = load_run_plan_process_environment(&EndpointFiles {
            readiness_basename: "driver.ready.json".to_owned(),
            auth_basename: "driver.auth".to_owned(),
        })
        .map_err(|e| e.0)?;
        cfg.bridge_boot_id = random_boot_id()?;
        cfg.expected_product_session_id = env_cfg.product_session_id.clone();
        cfg.endpoint_environment = Some(env_cfg);
        return Ok(cfg);
    }
    if cfg.ready_file.as_os_str().is_empty() {
        return Err("--ready-file is required".to_owned());
    }
    if !valid_boot_id(&cfg.bridge_boot_id) {
        return Err("--bridge-boot-id must be lowercase 32 hex".to_owned());
    }
    if !valid_producer_token(&cfg.expected_product_session_id) {
        return Err("--expected-host-boot-id must be a safe non-empty token".to_owned());
    }
    Ok(cfg)
}

struct ReadyFile {
    path: PathBuf,
    published: bool,
}

impl ReadyFile {
    fn new(path: PathBuf) -> Self {
        let _ = fs::remove_file(&path);
        let _ = fs::remove_file(Self::tmp_path(&path));
        Self {
            path,
            published: false,
        }
    }

    fn tmp_path(path: &Path) -> PathBuf {
        let mut s = path.as_os_str().to_os_string();
        s.push(".tmp");
        PathBuf::from(s)
    }

    fn publish(&mut self) -> Result<(), String> {
        if self.published {
            return Ok(());
        }
        if let Some(parent) = self.path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent)
                    .map_err(|e| format!("failed to create bridge ready directory: {e}"))?;
            }
        }
        let tmp = Self::tmp_path(&self.path);
        {
            let mut out = File::create(&tmp)
                .map_err(|_| "failed to open bridge ready marker".to_owned())?;
            out.write_all(b"ready\n")
                .and_then(|_| out.flush())
                .map_err(|_| "failed to write bridge ready marker".to_owned())?;
        }
        fs::rename(&tmp, &self.path)
            .map_err(|e| format!("failed to publish bridge ready marker: {e}"))?;
        self.published = true;
        Ok(())
    }
}

impl Drop for ReadyFile {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.path);
        let _ = fs::remove_file(Self::tmp_path(&self.path));
    }
}

#[derive(Default)]
struct InputBatch {
    lines: Vec<String>,
    eof: bool,
}

enum TransportInputError {
    Protocol,
    Endpoint,
    Fatal(String),
}

fn append_protocol_bytes(
    pending: &mut String,
    bytes: &[u8],
    lines: &mut Vec<String>,
) -> Result<(), ProtocolError> {
    for &value in bytes {
        if value == b'\n' {
            if pending.ends_with('\r') {
                pending.pop();
            }
            lines.push(std::mem::take(pending));
            continue;
        }
        if (value < 0x20 && value != b'\t' && value != b'\r') || value > 0x7e {
            return Err(ProtocolError(
                "controller protocol must be printable ASCII".to_owned(),
            ));
        }
        pending.push(value as char);
        if pending.len() > lingtu_sim_adapters::mujoco_driver_bridge_protocol::MAX_PROTOCOL_LINE_BYTES
        {
            return Err(ProtocolError(
                "controller protocol line exceeds fixed byte limit".to_owned(),
            ));
        }
    }
    Ok(())
}

fn validate_protocol_eof(pending: &str) -> Result<(), ProtocolError> {
    if !pending.is_empty() {
        return Err(ProtocolError(
            "controller EOF split a protocol line".to_owned(),
        ));
    }
    Ok(())
}

struct StdinLines {
    poller: StdinPipePoller,
    pending: String,
}

impl StdinLines {
    fn new() -> Result<Self, String> {
        Ok(Self {
            poller: StdinPipePoller::new()?,
            pending: String::new(),
        })
    }

    fn read_available(&mut self) -> Result<InputBatch, TransportInputError> {
        let (bytes, eof) = self
            .poller
            .read_available()
            .map_err(TransportInputError::Fatal)?;
        let mut batch = InputBatch {
            lines: Vec::new(),
            eof,
        };
        if !bytes.is_empty() {
            append_protocol_bytes(&mut self.pending, &bytes, &mut batch.lines)
                .map_err(|_| TransportInputError::Protocol)?;
        }
        if batch.eof {
            validate_protocol_eof(&self.pending).map_err(|_| TransportInputError::Protocol)?;
        }
        Ok(batch)
    }
}

struct EndpointLines {
    stream: ClientStream,
    pending: String,
}

impl EndpointLines {
    fn new(stream: ClientStream) -> Self {
        Self {
            stream,
            pending: String::new(),
        }
    }

    fn read_available(&mut self) -> Result<InputBatch, TransportInputError> {
        let mut batch = InputBatch::default();
        let chunk = match self.stream.read_some(1024, ENDPOINT_POLL_TIMEOUT) {
            Ok(c) => c,
            Err(EndpointError::Timeout(_)) => return Ok(batch),
            Err(_) => return Err(TransportInputError::Endpoint),
        };
        let Some(bytes) = chunk else {
            batch.eof = true;
            validate_protocol_eof(&self.pending).map_err(|_| TransportInputError::Protocol)?;
            return Ok(batch);
        };
        append_protocol_bytes(&mut self.pending, &bytes, &mut batch.lines)
            .map_err(|_| TransportInputError::Protocol)?;
        Ok(batch)
    }

    fn write_line(&mut self, line: &str) -> Result<(), String> {
        if line.len()
            > lingtu_sim_adapters::mujoco_driver_bridge_protocol::MAX_PROTOCOL_LINE_BYTES
        {
            return Err("controller protocol line exceeds fixed byte limit".to_owned());
        }
        let mut payload = Vec::with_capacity(line.len() + 1);
        payload.extend_from_slice(line.as_bytes());
        payload.push(b'\n');
        self.stream
            .write_all(&payload, ENDPOINT_IO_TIMEOUT)
            .map_err(|e| e.to_string())
    }
}

struct ControllerTransport {
    local: bool,
    prepared: bool,
    endpoint_started: bool,
    stdin_lines: Option<StdinLines>,
    ready_file: Option<ReadyFile>,
    endpoint_server: Option<LocalEndpointServer>,
    endpoint_lines: Option<EndpointLines>,
}

impl ControllerTransport {
    fn new(config: &Config) -> Result<Self, String> {
        if config.local_endpoint {
            let identity = config
                .endpoint_environment
                .as_ref()
                .ok_or_else(|| "local endpoint environment is missing".to_owned())?;
            let server = LocalEndpointServer::new(ServerConfig {
                role: ENDPOINT_ROLE.to_owned(),
                protocol: ENDPOINT_PROTOCOL.to_owned(),
                product_session_id: identity.product_session_id.clone(),
                readiness_path: identity.readiness_path.clone(),
                auth_file_name: identity.auth_file_name.clone(),
            })
            .map_err(|e| e.to_string())?;
            return Ok(Self {
                local: true,
                prepared: false,
                endpoint_started: false,
                stdin_lines: None,
                ready_file: None,
                endpoint_server: Some(server),
                endpoint_lines: None,
            });
        }
        Ok(Self {
            local: false,
            prepared: false,
            endpoint_started: false,
            stdin_lines: Some(StdinLines::new()?),
            ready_file: Some(ReadyFile::new(config.ready_file.clone())),
            endpoint_server: None,
            endpoint_lines: None,
        })
    }

    fn start_transport(&mut self) -> Result<(), String> {
        if !self.local || self.endpoint_started {
            return Ok(());
        }
        self.endpoint_server
            .as_mut()
            .unwrap()
            .start()
            .map_err(|e| e.to_string())?;
        self.endpoint_started = true;
        Ok(())
    }

    fn prepare(&mut self, bridge_boot_id: &str) -> Result<bool, String> {
        if self.prepared {
            return Ok(true);
        }
        if !self.local {
            self.ready_file.as_mut().unwrap().publish()?;
            self.prepared = true;
            return Ok(true);
        }
        self.start_transport()?;
        match self
            .endpoint_server
            .as_mut()
            .unwrap()
            .accept_authenticated(ENDPOINT_ACCEPT_POLL)
        {
            Ok(stream) => {
                self.endpoint_lines = Some(EndpointLines::new(stream));
                self.prepared = true;
                let hello = serialize_hello(&HelloMessage {
                    bridge_boot_id: bridge_boot_id.to_owned(),
                })
                .map_err(|e| e.0)?;
                self.write_line(&hello)?;
                Ok(true)
            }
            Err(EndpointError::Timeout(_)) => Ok(false),
            Err(err) => Err(err.to_string()),
        }
    }

    fn read_available(&mut self) -> Result<InputBatch, TransportInputError> {
        if !self.prepared {
            return Ok(InputBatch::default());
        }
        if self.local {
            self.endpoint_lines.as_mut().unwrap().read_available()
        } else {
            self.stdin_lines.as_mut().unwrap().read_available()
        }
    }

    fn write_line(&mut self, line: &str) -> Result<(), String> {
        if self.local {
            let Some(lines) = self.endpoint_lines.as_mut() else {
                return Err("driver endpoint has no authenticated controller".to_owned());
            };
            return lines.write_line(line);
        }
        if line.len()
            > lingtu_sim_adapters::mujoco_driver_bridge_protocol::MAX_PROTOCOL_LINE_BYTES
        {
            return Err("failed to write controller protocol stdout".to_owned());
        }
        let stdout = io::stdout();
        let mut out = stdout.lock();
        out.write_all(line.as_bytes())
            .and_then(|_| out.write_all(b"\n"))
            .and_then(|_| out.flush())
            .map_err(|_| "failed to write controller protocol stdout".to_owned())
    }
}

struct DdsEndpoint {
    _session: BusSession,
    command_reader: TypedSubscriber<msg::FinalVelocityCommand>,
    state_writer: TypedPublisher<msg::DriverControlState>,
    profile_reader: TypedSubscriber<msg::MotionProfileRequest>,
    profile_writer: TypedPublisher<msg::MotionProfileState>,
}

impl DdsEndpoint {
    fn new(domain_id: i32) -> Result<Self, String> {
        let session = BusSession::open(domain_id, None)?;
        let command_reader = session.declare_typed_subscriber::<msg::FinalVelocityCommand>(
            topics::CMD_VEL.wire_key,
            topics::CMD_VEL.qos,
        )?;
        let state_writer = session.declare_typed_publisher::<msg::DriverControlState>(
            topics::DRIVER_CONTROL_STATE.wire_key,
            topics::DRIVER_CONTROL_STATE.qos,
        )?;
        let profile_reader = session.declare_typed_subscriber::<msg::MotionProfileRequest>(
            topics::MOTION_PROFILE_REQUEST.wire_key,
            topics::MOTION_PROFILE_REQUEST.qos,
        )?;
        let profile_writer = session.declare_typed_publisher::<msg::MotionProfileState>(
            topics::MOTION_PROFILE_STATE.wire_key,
            topics::MOTION_PROFILE_STATE.qos,
        )?;
        Ok(Self {
            _session: session,
            command_reader,
            state_writer,
            profile_reader,
            profile_writer,
        })
    }

    fn matched_command_writers(&self) -> u32 {
        self.command_reader.matched_publishers()
    }

    fn build_nav_command(m: msg::FinalVelocityCommand, arrival_time_ns: i64) -> NavCommand {
        let source_time_ns = if m.source_boottime_ns <= i64::MAX as u64 {
            m.source_boottime_ns as i64
        } else {
            0
        };
        NavCommand {
            host_boot_id: m.host_boot_id,
            producer_boot_id: m.producer_boot_id,
            output_sequence: m.output_seq,
            source_time_ns,
            arrival_time_ns,
            frame: "body".to_owned(),
            vx: m.twist.linear.x,
            vy: m.twist.linear.y,
            wz: m.twist.angular.z,
        }
    }

    fn take_latest_with(
        mut take_one: impl FnMut() -> Result<Option<msg::FinalVelocityCommand>, String>,
        now_ns: impl FnOnce() -> Result<i64, String>,
    ) -> Result<Option<NavCommand>, String> {
        let mut latest = None;
        for _ in 0..32 {
            let Some(m) = take_one()? else {
                break;
            };
            latest = Some(m);
        }
        let Some(m) = latest else {
            return Ok(None);
        };
        // Sample arrival after draining so commands published during take never look future-stamped.
        Ok(Some(Self::build_nav_command(m, now_ns()?)))
    }

    fn take_latest(&self) -> Result<Option<NavCommand>, String> {
        Self::take_latest_with(
            || Ok(self.command_reader.take()?.map(|(m, _)| m)),
            bridge_now_ns,
        )
    }

    fn take_profile_request(&self) -> Result<Option<ProfileRequest>, String> {
        let mut latest = None;
        let now_s = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs_f64())
            .unwrap_or(0.0);
        for _ in 0..16 {
            let Some((m, _)) = self.profile_reader.take()? else {
                break;
            };
            let stamp_s = (m.header.stamp.sec as f64) + (m.header.stamp.nanosec as f64) * 1e-9;
            let age = now_s - stamp_s;
            if !(-0.1..=1.0).contains(&age) || !valid_producer_token(&m.task_id) {
                continue;
            }
            if matches!(
                m.requirement.as_str(),
                "stairs_up" | "stairs_down" | "restore" | "hold"
            ) {
                latest = Some(ProfileRequest {
                    task_id: m.task_id,
                    requirement: m.requirement,
                });
            }
        }
        Ok(latest)
    }

    fn publish_profile_state(&self, state: &ProfileState) -> Result<(), String> {
        let wall_ns = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos() as u64)
            .unwrap_or(0);
        let m = msg::MotionProfileState {
            header: msg::Header {
                stamp: msg::Time {
                    sec: (wall_ns / 1_000_000_000) as i32,
                    nanosec: (wall_ns % 1_000_000_000) as u32,
                },
                frame_id: "base_link".to_owned(),
            },
            task_id: state.task_id.clone(),
            requirement: state.requirement.clone(),
            phase: state.phase.clone(),
            requested_profile: state.requested_profile.clone(),
            active_profile: state.active_profile.clone(),
            reason: state.reason.clone(),
        };
        self.profile_writer
            .publish(&m)
            .map_err(|e| format!("zenoh publish(profile state): {e}"))
    }

    fn publish_control_state(
        &self,
        status: &BridgeStatus,
        mut profile_transition: bool,
    ) -> Result<(), String> {
        let wall_ns = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos() as u64)
            .unwrap_or(0);
        if wall_ns == 0 {
            return Err("system wall clock is not positive".to_owned());
        }
        let seconds = wall_ns / 1_000_000_000;
        if seconds > i32::MAX as u64 {
            return Err("DDS Header seconds exceed int32 range".to_owned());
        }
        let terminal = matches!(
            status.lifecycle,
            BridgeLifecycle::Stopped | BridgeLifecycle::FaultClosed
        );
        profile_transition = profile_transition && !terminal;
        let connected = !status.controller_boot_id.is_empty() && !terminal;
        let walking = status.applied_walk.x != 0.0
            || status.applied_walk.y != 0.0
            || status.applied_walk.z != 0.0;
        let fsm = if status.ready {
            if walking { "walking" } else { "standing" }
        } else {
            status.lifecycle.name()
        };
        let owner = if status.lease_valid { "grpc" } else { "none" };
        let owner_id = if status.lease_valid {
            "lingtu-driver@robot"
        } else {
            ""
        };
        let reason = if status.fault != BridgeFaultCode::None {
            status.fault.name()
        } else if profile_transition {
            "profile_transition"
        } else if status.stop_cause != BridgeStopCause::None {
            status.stop_cause.name()
        } else if status.ready {
            ""
        } else {
            status.lifecycle.name()
        };

        let m = msg::DriverControlState {
            header: msg::Header {
                stamp: msg::Time {
                    sec: seconds as i32,
                    nanosec: (wall_ns % 1_000_000_000) as u32,
                },
                frame_id: "base_link".to_owned(),
            },
            connected,
            ready: status.ready && !profile_transition,
            motors_enabled: status.ready,
            critical_fault: status.fault != BridgeFaultCode::None,
            control_assured: status.lease_valid && !profile_transition,
            lease_valid: status.lease_valid && !profile_transition,
            lease_remaining_ms: status.lease_remaining_ms,
            accepted_sequence: status.accepted_sequence,
            zero_output: status.zero_output,
            fsm: fsm.to_owned(),
            owner: owner.to_owned(),
            owner_id: owner_id.to_owned(),
            reason: reason.to_owned(),
            ..Default::default()
        };
        self.state_writer
            .publish(&m)
            .map_err(|e| format!("zenoh publish(driver_control_state): {e}"))
    }
}

fn dispatch(
    core: &mut MujocoDriverBridgeCore,
    message: &ControllerMessage,
    now_ns: i64,
) -> Option<BridgeCommand> {
    match message {
        ControllerMessage::Activate(m) => core.on_activate(m, now_ns),
        ControllerMessage::Applied(m) => core.on_applied(m, now_ns),
        ControllerMessage::Heartbeat(m) => core.on_heartbeat(m, now_ns),
        ControllerMessage::Deactivate(m) => core.on_deactivate(m, now_ns),
        ControllerMessage::ProfileState(_) => None,
    }
}

fn emit_runtime_command(
    controller: &mut ControllerTransport,
    command: Option<BridgeCommand>,
    signal_stop_started: bool,
    signal_zero_sequence: &mut u64,
) -> Result<(), String> {
    if let Some(cmd) = command {
        if signal_stop_started && cmd.kind == BridgeCommandKind::SafetyZero {
            *signal_zero_sequence = cmd.bridge_command_seq;
        }
        let line = serialize_command(&cmd).map_err(|e| e.0)?;
        controller.write_line(&line)?;
    }
    Ok(())
}

fn emit_ready(
    core: &MujocoDriverBridgeCore,
    controller: &mut ControllerTransport,
    bridge_boot_id: &str,
    last_ready_sequence: &mut u64,
) -> Result<bool, String> {
    let status = core.status(bridge_now_ns()?);
    if !status.ready || status.accepted_sequence == *last_ready_sequence {
        return Ok(false);
    }
    let line = serialize_ready(&ReadyMessage {
        bridge_boot_id: bridge_boot_id.to_owned(),
        controller_boot_id: status.controller_boot_id,
        accepted_sequence: status.accepted_sequence,
    })
    .map_err(|e| e.0)?;
    controller.write_line(&line)?;
    *last_ready_sequence = status.accepted_sequence;
    Ok(true)
}

fn run(config: &Config) -> Result<u8, String> {
    let dds = DdsEndpoint::new(config.domain_id)?;
    let mut controller = ControllerTransport::new(config)?;
    controller.start_transport()?;
    let mut core = MujocoDriverBridgeCore::new(BridgeConfig {
        bridge_boot_id: config.bridge_boot_id.clone(),
        expected_product_session_id: config.expected_product_session_id.clone(),
        limits: config.limits,
        heartbeat_timeout_ns: (config.heartbeat_timeout_ms as i64) * 1_000_000,
        apply_timeout_ns: (config.apply_timeout_ms as i64) * 1_000_000,
    })?;

    if !controller.local {
        let stdout = io::stdout();
        let mut out = stdout.lock();
        writeln!(out, "LT_PID_V1\t{}", process::id())
            .and_then(|_| out.flush())
            .map_err(|e| format!("stdout write failed: {e}"))?;
    }
    eprintln!(
        "lingtu_mujoco_driver_bridge: domain={} cmd_topic={} state_topic={} \
         command_timeout={}ms heartbeat_timeout={}ms apply_timeout={}ms",
        config.domain_id,
        topics::CMD_VEL.wire_key,
        topics::DRIVER_CONTROL_STATE.wire_key,
        config.limits.command_timeout_ns / 1_000_000,
        config.heartbeat_timeout_ms,
        config.apply_timeout_ms
    );

    let mut next_control_state = bridge_now_ns()?;
    let mut last_ready_sequence = 0u64;
    let mut signal_stop_started = false;
    let mut profile_transition = false;
    let auto_profile_readback = env::var("LINGTU_MUJOCO_AUTO_PROFILE_READBACK")
        .map(|v| v == "1")
        .unwrap_or(false);
    let mut profile_request: Option<ProfileRequest> = None;
    let mut signal_zero_sequence = 0u64;

    loop {
        let now = bridge_now_ns()?;
        let mut publish_now = false;

        let writer_action = core.on_writer_count(dds.matched_command_writers(), now);
        let has_writer_action = writer_action.is_some();
        emit_runtime_command(
            &mut controller,
            writer_action,
            signal_stop_started,
            &mut signal_zero_sequence,
        )?;
        publish_now = publish_now || has_writer_action;

        let before_input = core.status(now);
        if before_input.lifecycle == BridgeLifecycle::AwaitController {
            let _ = controller.prepare(&config.bridge_boot_id)?;
        }

        match controller.read_available() {
            Ok(input) => {
                for line in input.lines {
                    let message = match parse_controller_line(&line) {
                        Ok(m) => m,
                        Err(_) => {
                            core.protocol_fault();
                            publish_now = true;
                            break;
                        }
                    };
                    if let ControllerMessage::ProfileState(profile) = message {
                        let cur_controller = core.status(bridge_now_ns()?).controller_boot_id;
                        if profile.bridge_boot_id != config.bridge_boot_id
                            || profile.controller_boot_id != cur_controller
                        {
                            core.protocol_fault();
                            publish_now = true;
                            break;
                        }
                        let Some(ref req) = profile_request else {
                            continue;
                        };
                        if profile.task_id != req.task_id || profile.requirement != req.requirement {
                            continue;
                        }
                        let mut observed = profile;
                        if observed.phase == "ready"
                            && (observed.requested_profile.is_empty()
                                || observed.requested_profile != observed.active_profile)
                        {
                            observed.phase = "waiting".to_owned();
                            observed.reason = "profile_not_confirmed".to_owned();
                        }
                        let transitioning = if observed.requirement == "hold" {
                            profile_transition
                        } else {
                            observed.phase != "ready" && observed.phase != "unsupported"
                        };
                        if transitioning && !profile_transition {
                            let stop = core.request_safety_stop(bridge_now_ns()?);
                            emit_runtime_command(
                                &mut controller,
                                stop,
                                signal_stop_started,
                                &mut signal_zero_sequence,
                            )?;
                        }
                        profile_transition = transitioning;
                        dds.publish_profile_state(&observed)?;
                        publish_now = true;
                        continue;
                    }
                    let action = dispatch(&mut core, &message, bridge_now_ns()?);
                    emit_runtime_command(
                        &mut controller,
                        action,
                        signal_stop_started,
                        &mut signal_zero_sequence,
                    )?;
                    let _ = emit_ready(
                        &core,
                        &mut controller,
                        &config.bridge_boot_id,
                        &mut last_ready_sequence,
                    )?;
                    publish_now = true;
                }
                if input.eof {
                    core.controller_eof();
                    publish_now = true;
                }
            }
            Err(TransportInputError::Protocol) => {
                core.protocol_fault();
                publish_now = true;
            }
            Err(TransportInputError::Endpoint) => {
                core.controller_eof();
                publish_now = true;
            }
            Err(TransportInputError::Fatal(err)) => return Err(err),
        }

        if let Some(request) = dds.take_profile_request()? {
            if !before_input.controller_boot_id.is_empty() {
                let req_line = serialize_profile_request(
                    &request,
                    &config.bridge_boot_id,
                    &before_input.controller_boot_id,
                )
                .map_err(|e| e.0)?;
                controller.write_line(&req_line)?;
                if auto_profile_readback {
                    let active_profile = if request.requirement == "restore" {
                        "ordinary".to_owned()
                    } else {
                        request.requirement.clone()
                    };
                    dds.publish_profile_state(&ProfileState {
                        bridge_boot_id: config.bridge_boot_id.clone(),
                        controller_boot_id: before_input.controller_boot_id.clone(),
                        task_id: request.task_id.clone(),
                        requirement: request.requirement.clone(),
                        phase: "ready".to_owned(),
                        requested_profile: active_profile.clone(),
                        active_profile,
                        reason: "mujoco_profile_readback".to_owned(),
                    })?;
                }
                let changed = profile_request.as_ref().is_none_or(|prev| {
                    prev.task_id != request.task_id || prev.requirement != request.requirement
                });
                if changed && !auto_profile_readback {
                    if request.requirement != "hold" {
                        profile_transition = true;
                    }
                    let stop = core.request_safety_stop(bridge_now_ns()?);
                    emit_runtime_command(
                        &mut controller,
                        stop,
                        signal_stop_started,
                        &mut signal_zero_sequence,
                    )?;
                    publish_now = true;
                } else if auto_profile_readback {
                    profile_transition = false;
                }
                profile_request = Some(request);
            }
        }

        if let Some(nav) = dds.take_latest()? {
            let action = if profile_transition && (nav.vx != 0.0 || nav.vy != 0.0 || nav.wz != 0.0)
            {
                core.request_safety_stop(bridge_now_ns()?)
            } else {
                core.submit_nav(&nav)
            };
            emit_runtime_command(
                &mut controller,
                action,
                signal_stop_started,
                &mut signal_zero_sequence,
            )?;
            publish_now = true;
        }

        let poll_action = core.poll(bridge_now_ns()?);
        let has_poll_action = poll_action.is_some();
        emit_runtime_command(
            &mut controller,
            poll_action,
            signal_stop_started,
            &mut signal_zero_sequence,
        )?;
        publish_now = publish_now || has_poll_action;

        if stop_requested() && !signal_stop_started {
            signal_stop_started = true;
            let stop_action = core.request_safety_stop(bridge_now_ns()?);
            emit_runtime_command(
                &mut controller,
                stop_action,
                signal_stop_started,
                &mut signal_zero_sequence,
            )?;
            publish_now = true;
        }

        let status_now = bridge_now_ns()?;
        let status = core.status(status_now);
        let emitted_ready = emit_ready(
            &core,
            &mut controller,
            &config.bridge_boot_id,
            &mut last_ready_sequence,
        )?;
        publish_now = emitted_ready || publish_now;

        if publish_now || status_now >= next_control_state {
            dds.publish_control_state(&status, profile_transition)?;
            next_control_state = status_now + CONTROL_STATE_PERIOD_NS;
        }

        if status.lifecycle == BridgeLifecycle::FaultClosed {
            let line = serialize_fault(&FaultMessage {
                bridge_boot_id: config.bridge_boot_id.clone(),
                controller_boot_id: status.controller_boot_id,
                fault: status.fault,
            })
            .map_err(|e| e.0)?;
            let _ = controller.write_line(&line);
            return Ok(1);
        }
        if status.lifecycle == BridgeLifecycle::Stopped {
            let stopped = core
                .stopped_evidence()
                .ok_or_else(|| "Stopped lifecycle is missing physical deactivate evidence".to_owned())?;
            let line = serialize_stopped(stopped).map_err(|e| e.0)?;
            controller.write_line(&line)?;
            return Ok(0);
        }
        if signal_stop_started
            && (status.controller_boot_id.is_empty()
                || (signal_zero_sequence != 0 && status.accepted_sequence == signal_zero_sequence))
        {
            return Ok(0);
        }

        thread::sleep(config.poll_period);
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    let config = match parse_args(&args) {
        Ok(c) => c,
        Err(err) => {
            eprintln!("lingtu_mujoco_driver_bridge: fatal: {err}");
            return ExitCode::FAILURE;
        }
    };
    if config.help {
        println!("{USAGE}");
        return ExitCode::SUCCESS;
    }
    install_stop_signal_handlers();
    match run(&config) {
        Ok(code) => ExitCode::from(code),
        Err(err) => {
            eprintln!("lingtu_mujoco_driver_bridge: fatal: {err}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_sim_adapters::mujoco_driver_bridge_protocol::{
        ActivateMessage, AppliedMessage, HeartbeatMessage,
    };

    fn make_ready_core() -> MujocoDriverBridgeCore {
        let bridge_id = "0123456789abcdef0123456789abcdef".to_owned();
        let ctrl_id = "fedcba9876543210fedcba9876543210".to_owned();
        let mut core = MujocoDriverBridgeCore::new(BridgeConfig {
            bridge_boot_id: bridge_id.clone(),
            expected_product_session_id: "sess_1".to_owned(),
            limits: Limits::default(),
            heartbeat_timeout_ns: 500_000_000,
            apply_timeout_ns: 500_000_000,
        })
        .expect("bridge core");
        assert!(core.on_writer_count(1, 1_000).is_none());
        let act = core
            .on_activate(
                &ActivateMessage {
                    bridge_boot_id: bridge_id.clone(),
                    controller_boot_id: ctrl_id.clone(),
                    control_seq: 1,
                },
                2_000,
            )
            .expect("activation zero");
        assert!(core
            .on_applied(
                &AppliedMessage {
                    bridge_boot_id: bridge_id.clone(),
                    controller_boot_id: ctrl_id.clone(),
                    bridge_command_seq: act.bridge_command_seq,
                    kind: act.kind,
                    producer_boot_id: act.producer_boot_id,
                    output_sequence: act.output_sequence,
                    walk_x: act.walk.x,
                    walk_y: act.walk.y,
                    walk_z: act.walk.z,
                    applied_step_seq: 1,
                },
                3_000,
            )
            .is_none());
        assert!(core
            .on_heartbeat(
                &HeartbeatMessage {
                    bridge_boot_id: bridge_id,
                    controller_boot_id: ctrl_id,
                    control_seq: 2,
                    step_seq: 1,
                },
                4_000,
            )
            .is_none());
        assert_eq!(core.status(4_000).lifecycle, BridgeLifecycle::Ready);
        core
    }

    #[test]
    fn take_latest_avoids_false_source_future() {
        let clock = std::cell::Cell::new(10_000_i64);
        let mut drained = false;
        let fresh = DdsEndpoint::take_latest_with(
            || {
                if drained {
                    return Ok(None);
                }
                drained = true;
                // Simulate a command stamped just after the drain loop started.
                let ts = clock.get() + 5_000;
                clock.set(ts);
                Ok(Some(msg::FinalVelocityCommand {
                    host_boot_id: "sess_1".to_owned(),
                    producer_boot_id: "navd:1:1".to_owned(),
                    output_seq: 1,
                    source_boottime_ns: ts as u64,
                    ..Default::default()
                }))
            },
            || Ok(clock.get() + 1_000),
        )
        .unwrap()
        .expect("fresh command");
        assert!(fresh.arrival_time_ns >= fresh.source_time_ns);

        let mut core = make_ready_core();
        let accepted = core.submit_nav(&fresh);
        assert!(accepted.is_some());
        assert_eq!(core.status(fresh.arrival_time_ns).stop_cause, BridgeStopCause::None);

        let mut core_future = make_ready_core();
        let future_cmd = NavCommand {
            host_boot_id: "sess_1".to_owned(),
            producer_boot_id: "navd:1:1".to_owned(),
            output_sequence: 1,
            source_time_ns: 25_000,
            arrival_time_ns: 20_000,
            frame: "body".to_owned(),
            vx: 0.2,
            vy: 0.0,
            wz: 0.0,
        };
        let _ = core_future.submit_nav(&future_cmd);
        assert_eq!(core_future.status(20_000).stop_cause, BridgeStopCause::InvalidCommand);
    }
}
