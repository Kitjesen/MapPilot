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
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};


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


#[path = "lingtu_operator_keyboard/platform.rs"]
mod platform;
#[cfg(test)]
#[path = "lingtu_operator_keyboard/tests.rs"]
mod tests;
#[path = "lingtu_operator_keyboard/worker.rs"]
mod worker;

use worker::*;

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

