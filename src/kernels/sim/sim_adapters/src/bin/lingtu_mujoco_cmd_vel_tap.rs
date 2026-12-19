#![forbid(unsafe_code)]

//! Pure-Rust `lingtu_mujoco_cmd_vel_tap` diagnostic binary (`sim/adapters/dds/cmd_vel_tap.cpp`).

use std::env;
use std::fs::{self, File};
use std::io::{self, Write};
use std::path::Path;
use std::process::{self, ExitCode};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_sim_adapters::dds_domain::parse_supported_dds_domain_id;
use lingtu_sim_adapters::runtime_os::{install_stop_signal_handlers, stop_requested};
use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, TypedPublisher};

struct Config {
    show_help: bool,
    domain_id: i32,
    ready_file: String,
}

fn parse_args(args: &[String]) -> Result<Config, String> {
    let mut cfg = Config {
        show_help: false,
        domain_id: 0,
        ready_file: String::new(),
    };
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
            "--ready-file" => cfg.ready_file = next(&mut i)?,
            "--help" | "-h" => {
                cfg.show_help = true;
                return Ok(cfg);
            }
            _ => return Err(format!("unknown argument: {arg}")),
        }
        i += 1;
    }
    Ok(cfg)
}

fn now_seconds() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

fn write_control_state(
    writer: &TypedPublisher<msg::DriverControlState>,
    accepted_sequence: u64,
    zero_output: bool,
) -> Result<(), String> {
    let stamp_s = now_seconds();
    let sec = stamp_s as i32;
    let nanosec = ((stamp_s - sec as f64) * 1e9) as u32;
    let state = msg::DriverControlState {
        header: msg::Header {
            stamp: msg::Time { sec, nanosec },
            frame_id: "body".to_owned(),
        },
        connected: true,
        ready: true,
        motors_enabled: true,
        critical_fault: false,
        control_assured: true,
        lease_valid: true,
        lease_remaining_ms: 1000,
        accepted_sequence,
        zero_output,
        fsm: if accepted_sequence == 0 {
            "standing".to_owned()
        } else {
            "walking".to_owned()
        },
        owner: "grpc".to_owned(),
        owner_id: "lingtu-driver@robot".to_owned(),
        reason: String::new(),
        ..Default::default()
    };
    writer
        .publish(&state)
        .map_err(|e| format!("publish(driver_control_state): {e}"))
}

fn write_ready_file(path: &str) -> Result<(), String> {
    if path.is_empty() {
        return Ok(());
    }
    let target = Path::new(path);
    if let Some(parent) = target.parent() {
        if !parent.as_os_str().is_empty() {
            let _ = fs::create_dir_all(parent);
        }
    }
    let mut out = File::create(target).map_err(|_| format!("failed to write ready file: {path}"))?;
    out.write_all(b"ready\n")
        .and_then(|_| out.flush())
        .map_err(|_| format!("failed to write ready file: {path}"))
}

fn run(cfg: &Config) -> Result<(), String> {
    let session = BusSession::open(cfg.domain_id, None)?;
    let reader = session.declare_typed_subscriber::<msg::FinalVelocityCommand>(
        topics::CMD_VEL.wire_key,
        topics::CMD_VEL.qos,
    )?;
    let control_state_writer = session.declare_typed_publisher::<msg::DriverControlState>(
        topics::DRIVER_CONTROL_STATE.wire_key,
        topics::DRIVER_CONTROL_STATE.qos,
    )?;

    write_ready_file(&cfg.ready_file)?;
    {
        let stdout = io::stdout();
        let mut out = stdout.lock();
        writeln!(out, "LT_PID_V1\t{}", process::id())
            .and_then(|_| out.flush())
            .map_err(|e| format!("stdout write failed: {e}"))?;
    }
    eprintln!(
        "lingtu_mujoco_cmd_vel_tap: domain={} cmd_topic={} control_state_topic={}",
        cfg.domain_id,
        topics::CMD_VEL.wire_key,
        topics::DRIVER_CONTROL_STATE.wire_key
    );

    let mut sequence: u64 = 0;
    let mut zero_output = false;
    let mut next_control_state = Instant::now();
    let stdout = io::stdout();

    while !stop_requested() {
        let mut drained = 0usize;
        for _ in 0..32 {
            let Some((cmd, _recv_ns)) = reader.take()? else {
                break;
            };
            drained += 1;
            sequence += 1;
            zero_output = cmd.twist.linear.x == 0.0
                && cmd.twist.linear.y == 0.0
                && cmd.twist.angular.z == 0.0;
            let wall_s = (cmd.source_wall_ns as f64) * 1e-9;
            let mut out = stdout.lock();
            writeln!(
                out,
                "LT_CMD_V1\t{sequence}\t{wall_s:.9}\t{:.9}\t{:.9}\t{:.9}",
                cmd.twist.linear.x, cmd.twist.linear.y, cmd.twist.angular.z
            )
            .map_err(|e| format!("stdout write failed: {e}"))?;
        }
        if drained > 0 {
            let mut out = stdout.lock();
            let _ = out.flush();
        }
        let now = Instant::now();
        if now >= next_control_state {
            write_control_state(&control_state_writer, sequence, zero_output)?;
            next_control_state = now + Duration::from_millis(50);
        }
        if drained == 0 {
            thread::sleep(Duration::from_millis(2));
        }
    }
    Ok(())
}

fn main() -> ExitCode {
    install_stop_signal_handlers();
    let args: Vec<String> = env::args().skip(1).collect();
    match parse_args(&args) {
        Ok(cfg) if cfg.show_help => {
            println!("usage: lingtu_mujoco_cmd_vel_tap [--domain-id N] [--ready-file PATH]");
            ExitCode::SUCCESS
        }
        Ok(cfg) => match run(&cfg) {
            Ok(()) => ExitCode::SUCCESS,
            Err(err) => {
                eprintln!("lingtu_mujoco_cmd_vel_tap failed: {err}");
                ExitCode::FAILURE
            }
        },
        Err(err) => {
            eprintln!("lingtu_mujoco_cmd_vel_tap failed: {err}");
            ExitCode::FAILURE
        }
    }
}
