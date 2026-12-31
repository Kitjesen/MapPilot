//! Low-latency native Rust WASD keyboard teleop over direct Zenoh bus.
//!
//! Replaces the Python + SSH stdin pipe (`src/lingtu/operator_keyboard.py`) by
//! publishing typed `OperatorMotionControl` / `OperatorMotionSample` messages
//! directly to `navd` over Zenoh (UDP by default, eliminating TCP head-of-line
//! blocking and SSH re-handshake stalls while preserving all motion-safety
//! contracts: focus-gated classic conhost, release-first arming, fixed assisted
//! mode `manual_mode=false`, 350 ms freshness watchdog, downlink status watchdog,
//! and confirmed HOLD/RELEASE shutdown).

use std::env;
use std::io::{self, Write};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use lingtu_nav_rt::client::{make_request_id, now_header, now_unix_ns};
use lingtu_zenoh_bus::generated::{enums, messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, TypedPublisher, TypedSubscriber};

const DEFAULT_UDP_PORT: u16 = 17447;
const DEFAULT_SPEED_MPS: f64 = 0.2;
const DEFAULT_TURN_RATE_RPS: f64 = 0.35;
const DEFAULT_RATE_HZ: f64 = 50.0;
const DEFAULT_POLL_HZ: f64 = 100.0;
const DEFAULT_INPUT_TIMEOUT_MS: u32 = 350;
const DEFAULT_LEASE_TTL_MS: u32 = 1500;
const DEFAULT_ACK_TIMEOUT_MS: u64 = 3000;
const DEFAULT_STATUS_TIMEOUT_MS: u64 = 1000;
const DEFAULT_SOURCE_ID: &str = "operator-keyboard";

// Slightly below one 100 Hz poll period so the redundant stop packet fires
// reliably on the very next poll tick (~10 ms) despite sub-ms timer jitter.
const STOP_BURST_DELAY: Duration = Duration::from_millis(8);
const RECLAIM_BACKOFF: Duration = Duration::from_millis(500);
const RECLAIM_ACK_TIMEOUT: Duration = Duration::from_millis(400);
const HUD_REFRESH_PERIOD: Duration = Duration::from_millis(100);

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);
static SHUTDOWN_DONE: AtomicBool = AtomicBool::new(false);

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct TwistCmd {
    vx: f64,
    vy: f64,
    wz: f64,
}

impl TwistCmd {
    const ZERO: Self = Self {
        vx: 0.0,
        vy: 0.0,
        wz: 0.0,
    };

    #[inline]
    fn is_zero(self) -> bool {
        self.vx == 0.0 && self.vy == 0.0 && self.wz == 0.0
    }
}

/// Allocation-free bitmask for keyboard teleop controls and runtime speed gears.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct KeyBits(u16);

impl KeyBits {
    const W: u16 = 1 << 0;
    const S: u16 = 1 << 1;
    const A: u16 = 1 << 2;
    const D: u16 = 1 << 3;
    const Q: u16 = 1 << 4;
    const E: u16 = 1 << 5;
    const SPACE: u16 = 1 << 6;
    const ESC: u16 = 1 << 7;
    const SHIFT: u16 = 1 << 8;
    const GEAR1: u16 = 1 << 9;
    const GEAR2: u16 = 1 << 10;
    const GEAR3: u16 = 1 << 11;
    const MOTION_MASK: u16 = Self::W | Self::S | Self::A | Self::D | Self::Q | Self::E;

    #[inline]
    const fn has(self, bit: u16) -> bool {
        (self.0 & bit) != 0
    }

    #[inline]
    const fn has_motion(self) -> bool {
        (self.0 & Self::MOTION_MASK) != 0
    }

    #[inline]
    const fn has_stop(self) -> bool {
        (self.0 & (Self::SPACE | Self::ESC)) != 0
    }
}

/// Requires all movement keys released after startup, focus loss, stop, or stall.
/// Runtime gears (1/2/3 + Shift slow) always stay within the configured speed cap.
#[derive(Clone, Debug)]
struct KeyboardState {
    speed: f64,
    turn_rate: f64,
    armed: bool,
    gear: u8,
}

impl KeyboardState {
    fn new(speed: f64, turn_rate: f64) -> Self {
        Self {
            speed,
            turn_rate,
            armed: false,
            gear: 3,
        }
    }

    fn disarm(&mut self) {
        self.armed = false;
    }

    fn gear_scale(&self, shift: bool) -> f64 {
        let base = match self.gear {
            1 => 0.4,
            2 => 0.7,
            _ => 1.0,
        };
        if shift { base * 0.5 } else { base }
    }

    fn effective_speed(&self, shift: bool) -> f64 {
        self.speed * self.gear_scale(shift)
    }

    fn command(&mut self, focused: bool, keys: KeyBits) -> TwistCmd {
        if focused {
            if keys.has(KeyBits::GEAR1) {
                self.gear = 1;
            } else if keys.has(KeyBits::GEAR2) {
                self.gear = 2;
            } else if keys.has(KeyBits::GEAR3) {
                self.gear = 3;
            }
        }
        if !focused || keys.has_stop() {
            self.armed = false;
            return TwistCmd::ZERO;
        }
        if !self.armed {
            if !keys.has_motion() {
                self.armed = true;
            }
            return TwistCmd::ZERO;
        }
        let x = i32::from(keys.has(KeyBits::W)) - i32::from(keys.has(KeyBits::S));
        let y = i32::from(keys.has(KeyBits::A)) - i32::from(keys.has(KeyBits::D));
        let yaw = i32::from(keys.has(KeyBits::Q)) - i32::from(keys.has(KeyBits::E));
        let gain = self.gear_scale(keys.has(KeyBits::SHIFT));
        let scale = (self.speed * gain) / (f64::from(x).hypot(f64::from(y))).max(1.0);
        TwistCmd {
            vx: f64::from(x) * scale,
            vy: f64::from(y) * scale,
            wz: f64::from(yaw) * self.turn_rate * gain,
        }
    }
}

trait KeySource {
    fn snapshot(&mut self) -> (bool, KeyBits);
}

#[derive(Clone, Debug, Default)]
struct KeyboardTiming {
    poll_ticks: u64,
    send_calls: u64,
    samples_published: u64,
    max_send_gap_ms: f64,
    max_publish_ms: f64,
    gaps_ge_timeout: u64,
    max_snapshot_ms: f64,
    max_wake_lateness_ms: f64,
}

#[derive(Clone, Debug, Default)]
struct StatusSnapshot {
    final_cmd: TwistCmd,
    gate_reason: String,
    last_rx: Option<Instant>,
}

#[derive(Clone, Debug, PartialEq)]
struct CliConfig {
    domain_id: i32,
    connect: Vec<String>,
    speed: f64,
    turn_rate: f64,
    rate_hz: f64,
    poll_hz: f64,
    input_timeout_ms: u32,
    lease_ttl_ms: u32,
    ack_timeout_ms: u64,
    status_timeout_ms: u64,
    source_id: String,
}

fn print_usage() {
    println!(
        "\
usage: lingtu_operator_keyboard --domain-id N [options]

Low-latency native Rust WASD teleop directly over Zenoh (no SSH pipe).

options:
  --domain-id N            Active RunPlan DDS/Zenoh domain id (0..232, required)
  --robot HOST_OR_IP       Robot IP/host shorthand (builds <transport>/<host>:<port>)
  --transport udp|tcp      Transport for --robot (default: udp)
  --port PORT              Port for --robot (default: {DEFAULT_UDP_PORT})
  --connect LOCATOR[,...]  Explicit Zenoh connect endpoint(s), e.g. udp/192.168.66.13:{DEFAULT_UDP_PORT}
                           (omit both --robot and --connect to use local Zenoh bus)
  --speed MPS              Max translation speed in m/s (default: {DEFAULT_SPEED_MPS})
  --turn-rate RADPS        Max yaw rate in rad/s (default: {DEFAULT_TURN_RATE_RPS})
  --rate-hz HZ             Keepalive publish rate in Hz (default: {DEFAULT_RATE_HZ})
  --poll-hz HZ             Local key poll rate in Hz (default: {DEFAULT_POLL_HZ})
  --input-timeout-ms MS    Freshness watchdog budget in ms (default: {DEFAULT_INPUT_TIMEOUT_MS})
  --lease-ttl-ms MS        Operator authority lease TTL in ms (default: {DEFAULT_LEASE_TTL_MS})
  --timeout-ms MS          CLAIM/HOLD/RELEASE ACK timeout in ms (default: {DEFAULT_ACK_TIMEOUT_MS})
  --status-timeout-ms MS   Downlink status watchdog in ms (default: {DEFAULT_STATUS_TIMEOUT_MS})
  --source-id ID           Operator source id (default: {DEFAULT_SOURCE_ID})"
    );
}

fn parse_positive_f64(raw: &str, flag: &str) -> Result<f64, String> {
    let v: f64 = raw.parse().map_err(|_| format!("{flag} must be a number"))?;
    if !v.is_finite() || v <= 0.0 {
        return Err(format!("{flag} must be finite and positive"));
    }
    Ok(v)
}

fn parse_cli(args: &[String]) -> Result<Option<CliConfig>, String> {
    if args.iter().any(|a| a == "-h" || a == "--help") {
        return Ok(None);
    }
    let mut domain_id: Option<i32> = None;
    let mut robot: Option<String> = None;
    let mut transport = "udp".to_owned();
    let mut port: u16 = DEFAULT_UDP_PORT;
    let mut connect: Vec<String> = Vec::new();
    let mut speed = DEFAULT_SPEED_MPS;
    let mut turn_rate = DEFAULT_TURN_RATE_RPS;
    let mut rate_hz = DEFAULT_RATE_HZ;
    let mut poll_hz = DEFAULT_POLL_HZ;
    let mut input_timeout_ms = DEFAULT_INPUT_TIMEOUT_MS;
    let mut lease_ttl_ms = DEFAULT_LEASE_TTL_MS;
    let mut ack_timeout_ms = DEFAULT_ACK_TIMEOUT_MS;
    let mut status_timeout_ms = DEFAULT_STATUS_TIMEOUT_MS;
    let mut source_id = DEFAULT_SOURCE_ID.to_owned();

    let mut i = 0usize;
    while i < args.len() {
        let flag = args[i].as_str();
        let next = |idx: &mut usize| -> Result<String, String> {
            *idx += 1;
            args.get(*idx)
                .cloned()
                .ok_or_else(|| format!("{flag} requires a value"))
        };
        match flag {
            "--domain-id" | "--domain" => {
                let raw = next(&mut i)?;
                let v: i32 = raw
                    .parse()
                    .map_err(|_| "--domain-id must be an integer within 0..232".to_owned())?;
                if !(0..=232).contains(&v) {
                    return Err("--domain-id must be within 0..232".to_owned());
                }
                domain_id = Some(v);
            }
            "--robot" => {
                let raw = next(&mut i)?.trim().to_owned();
                if raw.is_empty() || raw.chars().any(char::is_whitespace) {
                    return Err("--robot must be a non-empty host or IP without spaces".to_owned());
                }
                robot = Some(raw);
            }
            "--transport" => {
                let raw = next(&mut i)?.trim().to_ascii_lowercase();
                if raw != "udp" && raw != "tcp" {
                    return Err("--transport must be udp or tcp".to_owned());
                }
                transport = raw;
            }
            "--port" => {
                let raw = next(&mut i)?;
                port = raw
                    .parse::<u16>()
                    .map_err(|_| "--port must be a valid TCP/UDP port (1..65535)".to_owned())?;
                if port == 0 {
                    return Err("--port must be non-zero".to_owned());
                }
            }
            "--connect" => {
                let raw = next(&mut i)?;
                for item in raw.split(',').map(str::trim).filter(|s| !s.is_empty()) {
                    connect.push(item.to_owned());
                }
            }
            "--speed" => speed = parse_positive_f64(&next(&mut i)?, "--speed")?,
            "--turn-rate" => turn_rate = parse_positive_f64(&next(&mut i)?, "--turn-rate")?,
            "--rate-hz" => {
                rate_hz = parse_positive_f64(&next(&mut i)?, "--rate-hz")?.clamp(5.0, 100.0);
            }
            "--poll-hz" => {
                poll_hz = parse_positive_f64(&next(&mut i)?, "--poll-hz")?.clamp(20.0, 250.0);
            }
            "--input-timeout-ms" => {
                let raw = next(&mut i)?;
                let v: u32 = raw
                    .parse()
                    .map_err(|_| "--input-timeout-ms must be an integer".to_owned())?;
                if !(100..=2000).contains(&v) {
                    return Err("--input-timeout-ms must be within 100..2000".to_owned());
                }
                input_timeout_ms = v;
            }
            "--lease-ttl-ms" => {
                let raw = next(&mut i)?;
                let v: u32 = raw
                    .parse()
                    .map_err(|_| "--lease-ttl-ms must be an integer".to_owned())?;
                if !(300..=30_000).contains(&v) {
                    return Err("--lease-ttl-ms must be within 300..30000".to_owned());
                }
                lease_ttl_ms = v;
            }
            "--timeout-ms" => {
                let raw = next(&mut i)?;
                let v: u64 = raw
                    .parse()
                    .map_err(|_| "--timeout-ms must be an integer".to_owned())?;
                ack_timeout_ms = v.clamp(200, 30_000);
            }
            "--status-timeout-ms" => {
                let raw = next(&mut i)?;
                let v: u64 = raw
                    .parse()
                    .map_err(|_| "--status-timeout-ms must be an integer".to_owned())?;
                status_timeout_ms = v.clamp(300, 10_000);
            }
            "--source-id" => {
                let raw = next(&mut i)?.trim().to_owned();
                if raw.is_empty() {
                    return Err("--source-id must not be empty".to_owned());
                }
                source_id = raw;
            }
            other => return Err(format!("unknown argument: {other}")),
        }
        i += 1;
    }

    let Some(domain_id) = domain_id else {
        return Err("--domain-id is required (pass the active RunPlan DDS domain)".to_owned());
    };
    if let Some(host) = robot {
        let locator = if host.contains('/') {
            host
        } else if host.contains(':') && !host.starts_with('[') {
            format!("{transport}/{host}")
        } else {
            format!("{transport}/{host}:{port}")
        };
        if !connect.contains(&locator) {
            connect.push(locator);
        }
    }

    Ok(Some(CliConfig {
        domain_id,
        connect,
        speed,
        turn_rate,
        rate_hz,
        poll_hz,
        input_timeout_ms,
        lease_ttl_ms,
        ack_timeout_ms,
        status_timeout_ms,
        source_id,
    }))
}

#[derive(Debug)]
struct LatestSampleSlot {
    cmd: TwistCmd,
    deadman: bool,
    generation: u64,
    shutdown: bool,
}

#[derive(Debug)]
struct WorkerStats {
    samples_published: AtomicU64,
    max_publish_us: AtomicU64,
}

impl WorkerStats {
    fn new() -> Self {
        Self {
            samples_published: AtomicU64::new(0),
            max_publish_us: AtomicU64::new(0),
        }
    }

    fn record_publish(&self, elapsed: Duration) {
        self.samples_published.fetch_add(1, Ordering::Relaxed);
        let us = elapsed.as_micros().min(u128::from(u64::MAX)) as u64;
        self.max_publish_us.fetch_max(us, Ordering::Relaxed);
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum AuthorityEvent {
    Ok,
    Stale,
    Preempted(String),
    Lost(String),
}

fn is_physical_rc_source(source_id: &str) -> bool {
    let lower = source_id.trim().to_ascii_lowercase();
    lower.starts_with("yunzhuo:") || lower == "yunzhuo"
}

struct NativeOperatorStream {
    _session: BusSession,
    ctrl_pub: TypedPublisher<msg::OperatorMotionControl>,
    ack_sub: TypedSubscriber<msg::OperatorMotionAck>,
    status_sub: TypedSubscriber<msg::OperatorMotionStatus>,
    source_id: String,
    source_epoch: Arc<AtomicU64>,
    ctrl_seq: Arc<AtomicU64>,
    lease_ttl_ms: u32,
    ack_timeout: Duration,
    status_timeout: Duration,
    claim_output_seq: u64,
    saw_own_status: bool,
    last_status_rx: Instant,
    status_snapshot: StatusSnapshot,
    slot: Arc<(Mutex<LatestSampleSlot>, Condvar)>,
    worker_stats: Arc<WorkerStats>,
    worker: Option<JoinHandle<()>>,
    claimed: bool,
    closed: bool,
}

impl NativeOperatorStream {
    fn open(cfg: &CliConfig) -> Result<Self, String> {
        let session = if cfg.connect.is_empty() {
            BusSession::open(cfg.domain_id, None)?
        } else {
            BusSession::open_remote(cfg.domain_id, &cfg.connect)?
        };
        let ctrl_pub = session.declare_typed_publisher::<msg::OperatorMotionControl>(
            topics::OPERATOR_MOTION_CONTROL.wire_key,
            topics::OPERATOR_MOTION_CONTROL.qos,
        )?;
        let sample_pub = session.declare_typed_publisher::<msg::OperatorMotionSample>(
            topics::OPERATOR_MOTION_SAMPLE.wire_key,
            topics::OPERATOR_MOTION_SAMPLE.qos,
        )?;
        let ack_sub = session.declare_typed_subscriber::<msg::OperatorMotionAck>(
            topics::OPERATOR_MOTION_ACK.wire_key,
            topics::OPERATOR_MOTION_ACK.qos,
        )?;
        let status_sub = session.declare_typed_subscriber::<msg::OperatorMotionStatus>(
            topics::OPERATOR_MOTION_STATUS.wire_key,
            topics::OPERATOR_MOTION_STATUS.qos,
        )?;

        let source_epoch = Arc::new(AtomicU64::new(now_unix_ns().max(1)));
        let ctrl_seq = Arc::new(AtomicU64::new(1));
        let slot = Arc::new((
            Mutex::new(LatestSampleSlot {
                cmd: TwistCmd::ZERO,
                deadman: true,
                generation: 0,
                shutdown: false,
            }),
            Condvar::new(),
        ));
        let worker_stats = Arc::new(WorkerStats::new());

        // Dedicated non-blocking publisher worker: the keyboard poll loop never
        // blocks on Zenoh serialization or socket I/O.
        let w_slot = Arc::clone(&slot);
        let w_stats = Arc::clone(&worker_stats);
        let w_seq = Arc::clone(&ctrl_seq);
        let w_epoch = Arc::clone(&source_epoch);
        let w_source_id = cfg.source_id.clone();
        let w_budget_ms = cfg.input_timeout_ms;
        let worker = thread::Builder::new()
            .name("keyboard-zenoh-tx".into())
            .spawn(move || {
                let mut last_gen = 0u64;
                loop {
                    let (cmd, deadman) = {
                        let (lock, cvar) = &*w_slot;
                        let mut guard = match lock.lock() {
                            Ok(g) => g,
                            Err(_) => return,
                        };
                        while !guard.shutdown && guard.generation == last_gen {
                            guard = match cvar.wait(guard) {
                                Ok(g) => g,
                                Err(_) => return,
                            };
                        }
                        if guard.shutdown {
                            return;
                        }
                        last_gen = guard.generation;
                        (guard.cmd, guard.deadman)
                    };
                    let seq = w_seq.fetch_add(1, Ordering::Relaxed) + 1;
                    let epoch = w_epoch.load(Ordering::Acquire);
                    let sample = msg::OperatorMotionSample {
                        header: now_header("base_link"),
                        source_id: w_source_id.clone(),
                        source_epoch: epoch,
                        source_sequence: seq,
                        request_id: format!("kb-sample-{seq}"),
                        deadman,
                        // Fixed assisted mode: keyboard never bypasses navd obstacle avoidance.
                        manual_mode: false,
                        velocity: msg::Twist {
                            linear: msg::Vector3 {
                                x: cmd.vx,
                                y: cmd.vy,
                                z: 0.0,
                            },
                            angular: msg::Vector3 {
                                x: 0.0,
                                y: 0.0,
                                z: cmd.wz,
                            },
                        },
                        freshness_budget_ms: w_budget_ms,
                        source_stamp_ns: now_unix_ns(),
                    };
                    let t0 = Instant::now();
                    let _ = sample_pub.publish(&sample);
                    w_stats.record_publish(t0.elapsed());
                }
            })
            .map_err(|e| format!("failed to spawn publisher thread: {e}"))?;

        let mut stream = Self {
            _session: session,
            ctrl_pub,
            ack_sub,
            status_sub,
            source_id: cfg.source_id.clone(),
            source_epoch,
            ctrl_seq,
            lease_ttl_ms: cfg.lease_ttl_ms,
            ack_timeout: Duration::from_millis(cfg.ack_timeout_ms),
            status_timeout: Duration::from_millis(cfg.status_timeout_ms),
            claim_output_seq: 0,
            saw_own_status: false,
            last_status_rx: Instant::now(),
            status_snapshot: StatusSnapshot::default(),
            slot,
            worker_stats,
            worker: Some(worker),
            claimed: false,
            closed: false,
        };
        stream.claim_with_timeout("keyboard_connect", stream.ack_timeout, false)?;
        Ok(stream)
    }

    fn send_control_and_wait(
        &self,
        action: i32,
        reason: &str,
        timeout: Duration,
        abort_on_stop: bool,
    ) -> Result<msg::OperatorMotionAck, String> {
        let seq = self.ctrl_seq.fetch_add(1, Ordering::Relaxed) + 1;
        let epoch = self.source_epoch.load(Ordering::Acquire);
        let req_id = make_request_id("kb-ctrl");
        let req = msg::OperatorMotionControl {
            header: now_header("base_link"),
            source_id: self.source_id.clone(),
            source_epoch: epoch,
            source_sequence: seq,
            request_id: req_id.clone(),
            action,
            lease_ttl_ms: if action == enums::OperatorMotionAction::CLAIM {
                self.lease_ttl_ms
            } else {
                0
            },
            reason: reason.to_owned(),
        };
        let deadline = Instant::now() + timeout;
        let mut next_pub = Instant::now();
        while Instant::now() < deadline {
            if abort_on_stop && STOP_REQUESTED.load(Ordering::Relaxed) {
                return Err("stop_requested".to_owned());
            }
            if Instant::now() >= next_pub {
                self.ctrl_pub.publish(&req)?;
                next_pub = Instant::now() + Duration::from_millis(80);
            }
            if let Some((ack, _)) = self.ack_sub.wait_take(Duration::from_millis(20))? {
                if ack.request_id == req_id {
                    if !ack.accepted {
                        return Err(format!(
                            "operator control action={action} rejected: {}",
                            ack.reason
                        ));
                    }
                    return Ok(ack);
                }
            }
        }
        Err(format!("operator control action={action} ACK timed out"))
    }

    fn claim_with_timeout(
        &mut self,
        reason: &str,
        timeout: Duration,
        bump_epoch: bool,
    ) -> Result<(), String> {
        if bump_epoch {
            // Advancing epoch ensures navd treats reclaim as a clean session and
            // discards any delayed pre-disconnect UDP samples.
            let prev = self.source_epoch.load(Ordering::Acquire);
            let next = prev.saturating_add(1).max(now_unix_ns().max(1));
            self.source_epoch.store(next, Ordering::Release);
        }
        while let Ok(Some(_)) = self.status_sub.take() {}
        let ack = self.send_control_and_wait(
            enums::OperatorMotionAction::CLAIM,
            reason,
            timeout,
            true,
        )?;
        self.claimed = true;
        self.claim_output_seq = ack.final_output_sequence;
        self.saw_own_status = false;
        self.last_status_rx = Instant::now();
        Ok(())
    }

    fn submit(&self, cmd: TwistCmd, deadman: bool) {
        let (lock, cvar) = &*self.slot;
        if let Ok(mut guard) = lock.lock() {
            guard.cmd = cmd;
            guard.deadman = deadman;
            guard.generation = guard.generation.wrapping_add(1);
            cvar.notify_one();
        }
    }

    fn check_link_timeout(&mut self) -> AuthorityEvent {
        if self.claimed && self.last_status_rx.elapsed() >= self.status_timeout {
            self.claimed = false;
            self.status_snapshot.gate_reason = "link_timeout".to_owned();
            return AuthorityEvent::Lost("link_timeout".to_owned());
        }
        AuthorityEvent::Ok
    }

    fn poll_authority(&mut self) -> AuthorityEvent {
        let Ok(Some((status, _, _))) = self.status_sub.take_latest() else {
            return self.check_link_timeout();
        };
        let epoch = self.source_epoch.load(Ordering::Acquire);
        let is_ours = status.has_active_authority
            && status.active_source_id == self.source_id
            && status.active_source_epoch == epoch;

        // OperatorMotionStatus is TRANSIENT_LOCAL and navd publishes ACK before
        // updating status at tick end; ignore cached pre-CLAIM frames.
        if !self.saw_own_status {
            if is_ours {
                self.saw_own_status = true;
            } else if status.final_output_sequence <= self.claim_output_seq {
                return self.check_link_timeout();
            }
        }

        let now = Instant::now();
        self.last_status_rx = now;
        self.status_snapshot = StatusSnapshot {
            final_cmd: TwistCmd {
                vx: status.final_cmd_vel.linear.x,
                vy: status.final_cmd_vel.linear.y,
                wz: status.final_cmd_vel.angular.z,
            },
            gate_reason: if status.input_gate_reason.is_empty() {
                status.authority_reason.clone()
            } else {
                status.input_gate_reason.clone()
            },
            last_rx: Some(now),
        };

        if status.has_active_authority && status.active_source_id != self.source_id {
            self.claimed = false;
            return AuthorityEvent::Preempted(status.active_source_id);
        }
        if !is_ours {
            self.claimed = false;
            return AuthorityEvent::Lost(status.authority_reason);
        }
        if status.input_gate_reason == "sample_stale" {
            return AuthorityEvent::Stale;
        }
        AuthorityEvent::Ok
    }

    fn worker_metrics(&self) -> (u64, f64) {
        let count = self.worker_stats.samples_published.load(Ordering::Relaxed);
        let max_ms = self.worker_stats.max_publish_us.load(Ordering::Relaxed) as f64 / 1000.0;
        (count, max_ms)
    }

    fn mark_preempted(&mut self) {
        self.claimed = false;
    }

    fn close_confirmed(&mut self, reason: &str) -> Result<(), String> {
        if self.closed {
            return Ok(());
        }
        self.closed = true;

        if self.claimed {
            // Double-tap zero/deadman-off before shutting down TX so a single UDP
            // drop cannot delay the stop ahead of the reliable HOLD/RELEASE handshake.
            self.submit(TwistCmd::ZERO, false);
            thread::sleep(STOP_BURST_DELAY);
            self.submit(TwistCmd::ZERO, false);
            thread::sleep(STOP_BURST_DELAY);
        }
        {
            let (lock, cvar) = &*self.slot;
            if let Ok(mut guard) = lock.lock() {
                guard.shutdown = true;
                cvar.notify_one();
            }
        }
        if let Some(handle) = self.worker.take() {
            let _ = handle.join();
        }

        if !self.claimed {
            return Ok(());
        }
        let hold_res = self.send_control_and_wait(
            enums::OperatorMotionAction::HOLD,
            reason,
            self.ack_timeout,
            false,
        );
        let rel_res = self.send_control_and_wait(
            enums::OperatorMotionAction::RELEASE,
            reason,
            self.ack_timeout,
            false,
        );
        self.claimed = false;
        hold_res?;
        rel_res?;
        Ok(())
    }
}

impl Drop for NativeOperatorStream {
    fn drop(&mut self) {
        if !self.closed {
            let _ = self.close_confirmed("keyboard_drop");
        }
    }
}

trait MotionSink {
    fn submit(&mut self, cmd: TwistCmd, deadman: bool);
    fn poll_authority(&mut self) -> AuthorityEvent;
    fn reclaim(&mut self, reason: &str) -> Result<(), String>;
    fn status_snapshot(&self) -> StatusSnapshot {
        StatusSnapshot::default()
    }
}

impl MotionSink for NativeOperatorStream {
    fn submit(&mut self, cmd: TwistCmd, deadman: bool) {
        NativeOperatorStream::submit(self, cmd, deadman);
    }

    fn poll_authority(&mut self) -> AuthorityEvent {
        NativeOperatorStream::poll_authority(self)
    }

    fn reclaim(&mut self, reason: &str) -> Result<(), String> {
        self.claim_with_timeout(reason, RECLAIM_ACK_TIMEOUT, true)
    }

    fn status_snapshot(&self) -> StatusSnapshot {
        self.status_snapshot.clone()
    }
}

#[derive(Debug, PartialEq, Eq)]
enum LoopOutcome {
    UserExit,
    Preempted(String),
}

fn short_gate_label(raw: &str) -> String {
    match raw {
        "" => "wait".to_owned(),
        "active" => "ok".to_owned(),
        "sample_stale" => "stale".to_owned(),
        "link_timeout" => "offline".to_owned(),
        "lease_expired" => "expired".to_owned(),
        "waiting_sample" => "wait".to_owned(),
        "deadman_released" => "deadman".to_owned(),
        "estop_active" => "ESTOP".to_owned(),
        other => other.chars().take(7).collect(),
    }
}

fn format_hud_line(
    focused: bool,
    armed: bool,
    needs_reclaim: bool,
    shift: bool,
    state: &KeyboardState,
    cmd: TwistCmd,
    status: &StatusSnapshot,
    lost_reason: &str,
    now: Instant,
) -> String {
    let tag = if needs_reclaim {
        if lost_reason.starts_with("yield:") {
            "YIELDED"
        } else {
            "RECONN"
        }
    } else if !focused {
        "NO-FOC"
    } else if armed {
        "ARMED"
    } else {
        "REL-KEY"
    };
    let shift_mark = if shift { "*" } else { "" };
    let cap = state.effective_speed(shift);
    let gate = if needs_reclaim && !lost_reason.is_empty() {
        short_gate_label(lost_reason.strip_prefix("yield:").unwrap_or(lost_reason))
    } else {
        short_gate_label(&status.gate_reason)
    };
    let rx_str = match status.last_rx {
        Some(t) => {
            let ms = now.saturating_duration_since(t).as_millis().min(9999);
            format!("{ms}ms")
        }
        None => "--".to_owned(),
    };
    format!(
        "[{tag:<7}] G{}{shift_mark}({cap:.2}) in({:+.2},{:+.2},{:+.2}) out({:+.2},{:+.2},{:+.2}) {gate} {rx_str}",
        state.gear,
        cmd.vx,
        cmd.vy,
        cmd.wz,
        status.final_cmd.vx,
        status.final_cmd.vy,
        status.final_cmd.wz,
    )
}

fn parse_authority_owner_from_err(err: &str) -> Option<String> {
    let (_, rest) = err.split_once("authority_held_by:")?;
    let owner = rest.trim();
    if owner.is_empty() {
        None
    } else {
        Some(owner.to_owned())
    }
}

fn parse_preempted_rc_from_err(err: &str) -> Option<String> {
    let owner = parse_authority_owner_from_err(err)?;
    if is_physical_rc_source(&owner) {
        Some(owner)
    } else {
        None
    }
}

fn run_keyboard_loop<K: KeySource, S: MotionSink>(
    keys: &mut K,
    sink: &mut S,
    state: &mut KeyboardState,
    cfg: &CliConfig,
    stop_flag: &AtomicBool,
    timing: &mut KeyboardTiming,
    hud_enabled: bool,
) -> Result<LoopOutcome, String> {
    let poll_period = Duration::from_secs_f64(1.0 / cfg.poll_hz.max(20.0));
    let keepalive_period = Duration::from_secs_f64(1.0 / cfg.rate_hz.max(5.0));
    let timeout_budget = Duration::from_millis(u64::from(cfg.input_timeout_ms));

    // Always start with an explicit zero sample before reading keys.
    sink.submit(TwistCmd::ZERO, true);
    let mut last_send_at = Instant::now();
    let mut last_cmd = TwistCmd::ZERO;
    timing.send_calls += 1;

    let mut next_poll = Instant::now();
    let mut needs_reclaim = false;
    let mut yielded = false;
    let mut was_focused = false;
    let mut lost_reason = String::new();
    let mut next_reclaim_at = Instant::now();
    let mut stop_burst_due: Option<Instant> = None;
    let mut last_hud_at = Instant::now() - HUD_REFRESH_PERIOD;
    let mut last_hud_line = String::new();

    loop {
        if stop_flag.load(Ordering::Relaxed) {
            sink.submit(TwistCmd::ZERO, false);
            return Ok(LoopOutcome::UserExit);
        }

        match sink.poll_authority() {
            AuthorityEvent::Ok => {}
            AuthorityEvent::Stale => {
                // Keep authority alive by continuing zero samples while requiring
                // the operator to release movement keys before resuming.
                state.disarm();
                sink.submit(TwistCmd::ZERO, true);
                last_cmd = TwistCmd::ZERO;
                last_send_at = Instant::now();
                stop_burst_due = None;
                timing.send_calls += 1;
            }
            AuthorityEvent::Preempted(owner) => {
                state.disarm();
                if is_physical_rc_source(&owner) {
                    return Ok(LoopOutcome::Preempted(owner));
                }
                // Peer software controller (Web/App) took over: stop transmitting and wait
                // quietly until the operator returns focus or presses a key here.
                last_cmd = TwistCmd::ZERO;
                stop_burst_due = None;
                needs_reclaim = true;
                yielded = true;
                lost_reason = format!("yield:{owner}");
                next_reclaim_at = Instant::now();
            }
            AuthorityEvent::Lost(reason) => {
                state.disarm();
                sink.submit(TwistCmd::ZERO, true);
                last_cmd = TwistCmd::ZERO;
                last_send_at = Instant::now();
                stop_burst_due = None;
                lost_reason = reason;
                if !needs_reclaim {
                    needs_reclaim = true;
                    yielded = false;
                    next_reclaim_at = Instant::now();
                }
            }
        }

        let snap_start = Instant::now();
        let (focused, pressed) = keys.snapshot();
        let prev_focused = was_focused;
        was_focused = focused;
        let snap_end = Instant::now();
        timing.poll_ticks += 1;
        let snap_ms = snap_end.duration_since(snap_start).as_secs_f64() * 1000.0;
        if snap_ms > timing.max_snapshot_ms {
            timing.max_snapshot_ms = snap_ms;
        }

        if focused && pressed.has(KeyBits::ESC) {
            state.disarm();
            if !yielded {
                sink.submit(TwistCmd::ZERO, false);
                timing.send_calls += 1;
            }
            return Ok(LoopOutcome::UserExit);
        }

        if needs_reclaim {
            let should_reclaim = if yielded {
                let focus_regained = focused && !prev_focused && !pressed.has_motion();
                let intent_pressed = focused && (pressed.has(KeyBits::SPACE) || pressed.has_motion());
                (focus_regained || intent_pressed) && snap_end >= next_reclaim_at
            } else {
                // Re-claim only after all movement keys are observed released.
                !pressed.has_motion() && snap_end >= next_reclaim_at
            };
            if should_reclaim {
                match sink.reclaim("keyboard_reclaim") {
                    Ok(()) => {
                        needs_reclaim = false;
                        yielded = false;
                        lost_reason.clear();
                        state.disarm();
                        sink.submit(TwistCmd::ZERO, true);
                        last_cmd = TwistCmd::ZERO;
                        last_send_at = Instant::now();
                        stop_burst_due = None;
                        timing.send_calls += 1;
                    }
                    Err(e) => {
                        if stop_flag.load(Ordering::Relaxed) {
                            return Ok(LoopOutcome::UserExit);
                        }
                        if let Some(owner) = parse_preempted_rc_from_err(&e) {
                            state.disarm();
                            return Ok(LoopOutcome::Preempted(owner));
                        }
                        if let Some(owner) = parse_authority_owner_from_err(&e) {
                            yielded = true;
                            lost_reason = format!("yield:{owner}");
                        } else {
                            lost_reason = if e.contains("estop") {
                                "estop_active".to_owned()
                            } else {
                                "offline".to_owned()
                            };
                        }
                        next_reclaim_at = Instant::now() + RECLAIM_BACKOFF;
                    }
                }
            }
        } else {
            let since_last_send = snap_end.saturating_duration_since(last_send_at);
            let cmd = if since_last_send >= timeout_budget {
                // Delayed local tick must not resume previously held motion.
                state.disarm();
                TwistCmd::ZERO
            } else {
                state.command(focused, pressed)
            };

            let changed = cmd != last_cmd;
            let stop_edge = !last_cmd.is_zero() && cmd.is_zero();
            let burst_due = cmd.is_zero() && stop_burst_due.is_some_and(|t| snap_end >= t);
            let keepalive_due = since_last_send >= keepalive_period;

            if changed || burst_due || keepalive_due {
                let gap_ms = since_last_send.as_secs_f64() * 1000.0;
                if gap_ms > timing.max_send_gap_ms {
                    timing.max_send_gap_ms = gap_ms;
                }
                if since_last_send >= timeout_budget {
                    timing.gaps_ge_timeout += 1;
                }
                sink.submit(cmd, true);
                if stop_edge {
                    stop_burst_due = Some(snap_end + STOP_BURST_DELAY);
                } else if burst_due || !cmd.is_zero() {
                    stop_burst_due = None;
                }
                last_cmd = cmd;
                last_send_at = snap_end;
                timing.send_calls += 1;
            }
        }

        if hud_enabled && snap_end.saturating_duration_since(last_hud_at) >= HUD_REFRESH_PERIOD {
            let status = sink.status_snapshot();
            let line = format_hud_line(
                focused,
                state.armed,
                needs_reclaim,
                focused && pressed.has(KeyBits::SHIFT),
                state,
                last_cmd,
                &status,
                &lost_reason,
                snap_end,
            );
            if line != last_hud_line {
                let _ = write!(io::stdout(), "\r{line:<78}");
                let _ = io::stdout().flush();
                last_hud_line = line;
            }
            last_hud_at = snap_end;
        }

        next_poll += poll_period;
        let now = Instant::now();
        if next_poll <= now {
            let lateness_ms = now.duration_since(next_poll).as_secs_f64() * 1000.0;
            if lateness_ms > timing.max_wake_lateness_ms {
                timing.max_wake_lateness_ms = lateness_ms;
            }
            next_poll = now + poll_period;
        } else {
            thread::sleep(next_poll - now);
            let woke = Instant::now();
            if woke > next_poll {
                let lateness_ms = woke.duration_since(next_poll).as_secs_f64() * 1000.0;
                if lateness_ms > timing.max_wake_lateness_ms {
                    timing.max_wake_lateness_ms = lateness_ms;
                }
            }
        }
    }
}

#[cfg(windows)]
mod platform {
    use super::{KeyBits, KeySource, SHUTDOWN_DONE, STOP_REQUESTED};
    use std::ffi::c_void;
    use std::sync::atomic::Ordering;
    use std::thread;
    use std::time::{Duration, Instant};

    type Hwnd = *mut c_void;
    type Handle = *mut c_void;
    type Bool = i32;
    type Dword = u32;
    type CtrlHandler = extern "system" fn(Dword) -> Bool;

    const STD_INPUT_HANDLE: i32 = -10;
    const ENABLE_QUICK_EDIT_MODE: Dword = 0x0040;
    const ENABLE_EXTENDED_FLAGS: Dword = 0x0080;
    const CTRL_CLOSE_EVENT: Dword = 2;
    const CTRL_LOGOFF_EVENT: Dword = 5;
    const CTRL_SHUTDOWN_EVENT: Dword = 6;
    const VK_SHIFT: i32 = 0x10;

    #[link(name = "kernel32")]
    extern "system" {
        fn GetConsoleWindow() -> Hwnd;
        fn GetStdHandle(std_handle: i32) -> Handle;
        fn GetConsoleMode(handle: Handle, mode: *mut Dword) -> Bool;
        fn SetConsoleMode(handle: Handle, mode: Dword) -> Bool;
        fn SetConsoleTitleW(title: *const u16) -> Bool;
        fn SetConsoleCtrlHandler(handler: Option<CtrlHandler>, add: Bool) -> Bool;
    }

    #[link(name = "user32")]
    extern "system" {
        fn IsWindowVisible(hwnd: Hwnd) -> Bool;
        fn GetForegroundWindow() -> Hwnd;
        fn GetAsyncKeyState(vkey: i32) -> i16;
    }

    #[link(name = "winmm")]
    extern "system" {
        fn timeBeginPeriod(period_ms: u32) -> u32;
        fn timeEndPeriod(period_ms: u32) -> u32;
    }

    extern "system" fn ctrl_handler(ctrl_type: Dword) -> Bool {
        STOP_REQUESTED.store(true, Ordering::SeqCst);
        // On CTRL_CLOSE_EVENT, Windows kills the process immediately once this
        // handler returns; wait briefly so main() can complete HOLD+RELEASE.
        if matches!(
            ctrl_type,
            CTRL_CLOSE_EVENT | CTRL_LOGOFF_EVENT | CTRL_SHUTDOWN_EVENT
        ) {
            let deadline = Instant::now() + Duration::from_millis(1500);
            while !SHUTDOWN_DONE.load(Ordering::Acquire) && Instant::now() < deadline {
                thread::sleep(Duration::from_millis(10));
            }
        }
        1
    }

    pub struct HighResTimerGuard {
        active: bool,
    }

    impl HighResTimerGuard {
        pub fn enable_1ms() -> Self {
            let ok = unsafe { timeBeginPeriod(1) == 0 };
            Self { active: ok }
        }
    }

    impl Drop for HighResTimerGuard {
        fn drop(&mut self) {
            if self.active {
                unsafe {
                    let _ = timeEndPeriod(1);
                }
            }
        }
    }

    pub struct ConsoleKeys {
        hwnd: Hwnd,
        input_handle: Handle,
        original_mode: Option<Dword>,
    }

    impl ConsoleKeys {
        pub fn open() -> Result<Self, String> {
            let hwnd = unsafe { GetConsoleWindow() };
            if hwnd.is_null() || unsafe { IsWindowVisible(hwnd) == 0 } {
                return Err(
                    "A dedicated classic conhost window is required; Windows Terminal's hidden \
                     pseudoconsole is not accepted. Launch via scripts/operator-wasd.ps1 or conhost.exe."
                        .to_owned(),
                );
            }
            let input_handle = unsafe { GetStdHandle(STD_INPUT_HANDLE) };
            let mut mode: Dword = 0;
            if unsafe { GetConsoleMode(input_handle, &mut mode) == 0 } {
                return Err("GetConsoleMode failed on console input handle".to_owned());
            }
            let updated = (mode | ENABLE_EXTENDED_FLAGS) & !ENABLE_QUICK_EDIT_MODE;
            if unsafe { SetConsoleMode(input_handle, updated) == 0 } {
                return Err("SetConsoleMode failed while disabling QuickEdit".to_owned());
            }
            let title: Vec<u16> = "LingTu - Native Zenoh WASD Teleop\0"
                .encode_utf16()
                .collect();
            unsafe {
                let _ = SetConsoleTitleW(title.as_ptr());
                let _ = SetConsoleCtrlHandler(Some(ctrl_handler), 1);
            }
            Ok(Self {
                hwnd,
                input_handle,
                original_mode: Some(mode),
            })
        }
    }

    impl Drop for ConsoleKeys {
        fn drop(&mut self) {
            if let Some(orig) = self.original_mode.take() {
                unsafe {
                    let _ = SetConsoleMode(self.input_handle, orig | ENABLE_EXTENDED_FLAGS);
                }
            }
        }
    }

    impl KeySource for ConsoleKeys {
        fn snapshot(&mut self) -> (bool, KeyBits) {
            let focused = unsafe { GetForegroundWindow() == self.hwnd };
            if !focused {
                return (false, KeyBits::default());
            }
            let down = |vk: i32| -> bool { (unsafe { GetAsyncKeyState(vk) } as u16 & 0x8000) != 0 };
            let mut bits = 0u16;
            if down(b'W' as i32) {
                bits |= KeyBits::W;
            }
            if down(b'S' as i32) {
                bits |= KeyBits::S;
            }
            if down(b'A' as i32) {
                bits |= KeyBits::A;
            }
            if down(b'D' as i32) {
                bits |= KeyBits::D;
            }
            if down(b'Q' as i32) {
                bits |= KeyBits::Q;
            }
            if down(b'E' as i32) {
                bits |= KeyBits::E;
            }
            if down(0x20) {
                bits |= KeyBits::SPACE;
            }
            if down(0x1B) {
                bits |= KeyBits::ESC;
            }
            if down(VK_SHIFT) {
                bits |= KeyBits::SHIFT;
            }
            if down(b'1' as i32) {
                bits |= KeyBits::GEAR1;
            }
            if down(b'2' as i32) {
                bits |= KeyBits::GEAR2;
            }
            if down(b'3' as i32) {
                bits |= KeyBits::GEAR3;
            }
            (true, KeyBits(bits))
        }
    }
}

#[cfg(not(windows))]
mod platform {
    use super::{KeyBits, KeySource};

    pub struct HighResTimerGuard;
    impl HighResTimerGuard {
        pub fn enable_1ms() -> Self {
            Self
        }
    }

    pub struct ConsoleKeys;
    impl ConsoleKeys {
        pub fn open() -> Result<Self, String> {
            Err("lingtu_operator_keyboard requires Windows and a classic conhost window".to_owned())
        }
    }

    impl KeySource for ConsoleKeys {
        fn snapshot(&mut self) -> (bool, KeyBits) {
            (false, KeyBits::default())
        }
    }
}

fn main() -> ExitCode {
    let raw: Vec<String> = env::args().skip(1).collect();
    let cfg = match parse_cli(&raw) {
        Ok(Some(c)) => c,
        Ok(None) => {
            print_usage();
            return ExitCode::SUCCESS;
        }
        Err(e) => {
            eprintln!("lingtu_operator_keyboard: {e}");
            return ExitCode::from(2);
        }
    };

    let _timer_guard = platform::HighResTimerGuard::enable_1ms();
    let mut keys = match platform::ConsoleKeys::open() {
        Ok(k) => k,
        Err(e) => {
            eprintln!("Keyboard stopped: {e}");
            SHUTDOWN_DONE.store(true, Ordering::Release);
            return ExitCode::from(1);
        }
    };

    let target_label = if cfg.connect.is_empty() {
        format!("local zenoh domain {}", cfg.domain_id)
    } else {
        format!("{} (domain {})", cfg.connect.join(", "), cfg.domain_id)
    };
    println!("Connecting directly over Zenoh to {target_label} with zero input...");
    println!(
        "Release all movement keys first. Focus THIS window to drive.\n\
         Speed cap: {:.2} m/s | Turn rate: {:.2} rad/s | Poll: {:.0} Hz | Keepalive: {:.0} Hz | Watchdog: {} ms\n\
         W/S: forward/back | A/D: sideways | Q/E: turn | 1/2/3: 40/70/100% gear | Shift: 50% slow\n\
         Release keys / lose focus: zero | Space: stop | Esc: stop and exit\n\
         Manual bypass is disabled (manual_mode=false); navd obstacle avoidance remains active.",
        cfg.speed, cfg.turn_rate, cfg.poll_hz, cfg.rate_hz, cfg.input_timeout_ms
    );

    let mut stream = match NativeOperatorStream::open(&cfg) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("Keyboard connect failed: {e}");
            SHUTDOWN_DONE.store(true, Ordering::Release);
            return ExitCode::from(1);
        }
    };
    println!("Authority claimed (source_id={}). Ready.", cfg.source_id);

    let mut state = KeyboardState::new(cfg.speed, cfg.turn_rate);
    let mut timing = KeyboardTiming::default();
    let loop_res = run_keyboard_loop(
        &mut keys,
        &mut stream,
        &mut state,
        &cfg,
        &STOP_REQUESTED,
        &mut timing,
        true,
    );
    println!();

    let (published, max_pub_ms) = stream.worker_metrics();
    timing.samples_published = published;
    timing.max_publish_ms = max_pub_ms;

    let mut exit_code = ExitCode::SUCCESS;
    let mut preempted_by: Option<String> = None;
    let close_reason = match &loop_res {
        Ok(LoopOutcome::UserExit) => "keyboard_exit",
        Ok(LoopOutcome::Preempted(owner)) => {
            stream.mark_preempted();
            preempted_by = Some(owner.clone());
            "keyboard_preempted"
        }
        Err(e) => {
            eprintln!("Keyboard loop error: {e}");
            exit_code = ExitCode::from(1);
            "keyboard_error"
        }
    };

    match stream.close_confirmed(close_reason) {
        Ok(()) => {
            if let Some(owner) = preempted_by {
                println!("Control preempted by {owner}; local keyboard TX stopped cleanly.");
            } else {
                println!("Native hold/release/stop confirmed.");
            }
        }
        Err(e) => {
            eprintln!("STOP UNCONFIRMED: {e}");
            exit_code = ExitCode::from(1);
        }
    }
    SHUTDOWN_DONE.store(true, Ordering::Release);

    println!(
        "Keyboard timing: poll_ticks={} send_calls={} samples_published={} \
         max_send_gap_ms={:.1} max_publish_ms={:.2} gaps_ge_{}ms={} \
         max_snapshot_ms={:.2} max_wake_lateness_ms={:.2}",
        timing.poll_ticks,
        timing.send_calls,
        timing.samples_published,
        timing.max_send_gap_ms,
        timing.max_publish_ms,
        cfg.input_timeout_ms,
        timing.gaps_ge_timeout,
        timing.max_snapshot_ms,
        timing.max_wake_lateness_ms,
    );

    exit_code
}
