//! Pure-Rust `lingtu_motion_mock_dds` binary replacing `src/nav/cpp/endpoint/tools/mock.cpp`.
//!
//! Subscribes to `/nav/cmd_vel` (`FinalVelocityCommand`), integrates 2D pose `(x, y, z, yaw)`,
//! and publishes `/slam/odometry`, `/tf` (`map -> odom`), `/driver/control_state`, and an
//! optional atomic status JSON file.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::BusSession;
use serde_json::json;

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);

#[cfg(unix)]
extern "C" fn handle_signal(_sig: libc::c_int) {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
}

#[cfg(unix)]
fn install_signal_handlers() {
    unsafe {
        libc::signal(libc::SIGINT, handle_signal as usize);
        libc::signal(libc::SIGTERM, handle_signal as usize);
    }
}

#[cfg(not(unix))]
fn install_signal_handlers() {}

struct CliConfig {
    domain_id: i32,
    publish_hz: f64,
    command_timeout_s: f64,
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    max_linear: f64,
    max_angular: f64,
    status_file: Option<PathBuf>,
    stop_file: Option<PathBuf>,
}

fn env_opt(name: &str) -> Option<String> {
    env::var(name).ok().filter(|s| !s.is_empty())
}

fn parse_args(args: &[String]) -> Result<Option<CliConfig>, String> {
    let mut cfg = CliConfig {
        domain_id: env_opt("LINGTU_DDS_DOMAIN_ID")
            .and_then(|s| s.parse::<i32>().ok())
            .unwrap_or(0),
        publish_hz: 50.0,
        command_timeout_s: 0.5,
        x: 0.0,
        y: 0.0,
        z: 0.0,
        yaw: 0.0,
        max_linear: 1.0,
        max_angular: 1.5,
        status_file: env_opt("LINGTU_MOTION_MOCK_STATUS_FILE").map(PathBuf::from),
        stop_file: env_opt("LINGTU_MOTION_MOCK_STOP_FILE").map(PathBuf::from),
    };

    let mut i = 0usize;
    while i < args.len() {
        let a = args[i].as_str();
        let next = |idx: &mut usize| -> Result<String, String> {
            *idx += 1;
            args.get(*idx)
                .cloned()
                .ok_or_else(|| format!("missing value for {a}"))
        };
        match a {
            "-h" | "--help" => {
                println!(
                    "usage: lingtu_motion_mock_dds [--domain-id N] [--publish-hz HZ] \
                     [--command-timeout-s S] [--x X] [--y Y] [--z Z] [--yaw RAD] \
                     [--max-linear MPS] [--max-angular RADPS] [--status-file PATH] [--stop-file PATH]"
                );
                return Ok(None);
            }
            "--domain-id" => cfg.domain_id = next(&mut i)?.parse().map_err(|_| "invalid --domain-id")?,
            "--publish-hz" => cfg.publish_hz = next(&mut i)?.parse().map_err(|_| "invalid --publish-hz")?,
            "--command-timeout-s" => {
                cfg.command_timeout_s = next(&mut i)?
                    .parse()
                    .map_err(|_| "invalid --command-timeout-s")?;
            }
            "--x" => cfg.x = next(&mut i)?.parse().map_err(|_| "invalid --x")?,
            "--y" => cfg.y = next(&mut i)?.parse().map_err(|_| "invalid --y")?,
            "--z" => cfg.z = next(&mut i)?.parse().map_err(|_| "invalid --z")?,
            "--yaw" => cfg.yaw = next(&mut i)?.parse().map_err(|_| "invalid --yaw")?,
            "--max-linear" => {
                cfg.max_linear = next(&mut i)?.parse().map_err(|_| "invalid --max-linear")?;
            }
            "--max-angular" => {
                cfg.max_angular = next(&mut i)?.parse().map_err(|_| "invalid --max-angular")?;
            }
            "--status-file" => cfg.status_file = Some(PathBuf::from(next(&mut i)?)),
            "--stop-file" => cfg.stop_file = Some(PathBuf::from(next(&mut i)?)),
            other => return Err(format!("unknown argument: {other}")),
        }
        i += 1;
    }

    cfg.publish_hz = cfg.publish_hz.max(1.0);
    cfg.command_timeout_s = cfg.command_timeout_s.max(0.0);
    cfg.max_linear = cfg.max_linear.max(0.0);
    cfg.max_angular = cfg.max_angular.max(0.0);
    Ok(Some(cfg))
}

fn now_seconds() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

fn make_header(stamp_s: f64, frame_id: &str) -> msg::Header {
    let s = if stamp_s.is_finite() && stamp_s > 0.0 {
        stamp_s
    } else {
        now_seconds()
    };
    let sec = s.floor() as i32;
    let nanosec = ((s - sec as f64) * 1e9).clamp(0.0, 999_999_999.0) as u32;
    msg::Header {
        stamp: msg::Time { sec, nanosec },
        frame_id: frame_id.to_owned(),
    }
}

fn quat_from_yaw(yaw: f64) -> msg::Quaternion {
    let half = yaw * 0.5;
    msg::Quaternion {
        x: 0.0,
        y: 0.0,
        z: half.sin(),
        w: half.cos(),
    }
}

#[allow(clippy::too_many_arguments)]
fn write_status_atomic(
    path: &Path,
    cfg: &CliConfig,
    pose: [f64; 4],
    cmd: [f64; 3],
    cmd_count: u64,
    odom_count: u64,
    active_cmd: bool,
    nonzero_commands: u64,
) {
    if let Some(parent) = path.parent() {
        let _ = fs::create_dir_all(parent);
    }
    let tmp = path.with_extension("json.tmp");
    let body = json!({
        "schema_version": "lingtu.motion_mock.status.v1",
        "endpoint": "lingtu_motion_mock_dds",
        "runtime": "rust",
        "stamp_s": now_seconds(),
        "domain_id": cfg.domain_id,
        "publish_hz": cfg.publish_hz,
        "active_cmd": active_cmd,
        "pose": { "x": pose[0], "y": pose[1], "z": pose[2], "yaw": pose[3] },
        "cmd_vel": { "vx": cmd[0], "vy": cmd[1], "wz": cmd[2] },
        "counters": {
            "cmd_vel": cmd_count,
            "odometry": odom_count,
            "nonzero_commands": nonzero_commands,
        }
    });
    if fs::write(&tmp, format!("{body}\n")).is_ok() {
        let _ = fs::rename(&tmp, path);
    }
}

fn run(cfg: CliConfig) -> Result<(), String> {
    let session = BusSession::open(cfg.domain_id, None)?;
    let cmd_sub = session.declare_typed_subscriber::<msg::FinalVelocityCommand>(
        topics::CMD_VEL.wire_key,
        topics::CMD_VEL.qos,
    )?;
    let odom_pub = session.declare_typed_publisher::<msg::Odometry>(
        topics::ODOMETRY.wire_key,
        topics::ODOMETRY.qos,
    )?;
    let tf_pub =
        session.declare_typed_publisher::<msg::TFMessage>(topics::TF.wire_key, topics::TF.qos)?;
    let driver_pub = session.declare_typed_publisher::<msg::DriverControlState>(
        topics::DRIVER_CONTROL_STATE.wire_key,
        topics::DRIVER_CONTROL_STATE.qos,
    )?;

    let mut pose = [cfg.x, cfg.y, cfg.z, cfg.yaw];
    let mut cmd = [0.0_f64; 3];
    let mut cmd_rx_at: Option<Instant> = None;
    let mut cmd_count = 0u64;
    let mut odom_count = 0u64;
    let mut nonzero_commands = 0u64;

    let mut driver = msg::DriverControlState {
        connected: true,
        ready: true,
        motors_enabled: true,
        control_assured: true,
        zero_output: true,
        fsm: "standing".into(),
        reason: "motion_mock".into(),
        ..Default::default()
    };

    let mut last_tick = Instant::now();
    let mut next_status_at = last_tick;
    let status_period = Duration::from_millis(500);
    let sleep_dur = Duration::from_secs_f64((1.0 / cfg.publish_hz).max(0.001));

    while !STOP_REQUESTED.load(Ordering::Relaxed) {
        if let Some(ref stop_path) = cfg.stop_file {
            if stop_path.exists() {
                break;
            }
        }

        while let Ok(Some((vel, _))) = cmd_sub.take() {
            let vx = vel.twist.linear.x;
            let vy = vel.twist.linear.y;
            let wz = vel.twist.angular.z;
            driver.zero_output = vx == 0.0 && vy == 0.0 && wz == 0.0;
            if !driver.zero_output {
                nonzero_commands += 1;
            }
            cmd[0] = vx.clamp(-cfg.max_linear, cfg.max_linear);
            cmd[1] = vy.clamp(-cfg.max_linear, cfg.max_linear);
            cmd[2] = wz.clamp(-cfg.max_angular, cfg.max_angular);
            cmd_rx_at = Some(Instant::now());
            cmd_count += 1;
        }

        let tick_now = Instant::now();
        let dt = tick_now.duration_since(last_tick).as_secs_f64().clamp(0.0, 0.1);
        last_tick = tick_now;
        let active_cmd = cmd_rx_at.is_some_and(|at| {
            cfg.command_timeout_s <= 0.0
                || tick_now.saturating_duration_since(at).as_secs_f64() <= cfg.command_timeout_s
        });
        let now = now_seconds();
        if active_cmd {
            let (s, c) = pose[3].sin_cos();
            pose[0] += (cmd[0] * c - cmd[1] * s) * dt;
            pose[1] += (cmd[0] * s + cmd[1] * c) * dt;
            pose[3] += cmd[2] * dt;
        }
        let pub_cmd = if active_cmd { cmd } else { [0.0; 3] };

        driver.header = make_header(now, "body");
        let _ = driver_pub.publish(&driver);

        let odom = msg::Odometry {
            header: make_header(now, "odom"),
            child_frame_id: "body".into(),
            pose: msg::PoseWithCovariance {
                pose: msg::Pose {
                    position: msg::Point {
                        x: pose[0],
                        y: pose[1],
                        z: pose[2],
                    },
                    orientation: quat_from_yaw(pose[3]),
                },
                covariance: [0.0; 36],
            },
            twist: msg::TwistWithCovariance {
                twist: msg::Twist {
                    linear: msg::Vector3 {
                        x: pub_cmd[0],
                        y: pub_cmd[1],
                        z: 0.0,
                    },
                    angular: msg::Vector3 {
                        x: 0.0,
                        y: 0.0,
                        z: pub_cmd[2],
                    },
                },
                covariance: [0.0; 36],
            },
        };
        let _ = odom_pub.publish(&odom);

        let tf = msg::TFMessage {
            transforms: vec![msg::TransformStamped {
                header: make_header(now, "map"),
                child_frame_id: "odom".into(),
                transform: msg::Transform {
                    translation: msg::Vector3::default(),
                    rotation: msg::Quaternion {
                        x: 0.0,
                        y: 0.0,
                        z: 0.0,
                        w: 1.0,
                    },
                },
            }],
        };
        let _ = tf_pub.publish(&tf);
        odom_count += 1;

        if tick_now >= next_status_at {
            next_status_at = tick_now + status_period;
            if let Some(ref status_path) = cfg.status_file {
                write_status_atomic(
                    status_path,
                    &cfg,
                    pose,
                    cmd,
                    cmd_count,
                    odom_count,
                    active_cmd,
                    nonzero_commands,
                );
            }
        }

        thread::sleep(sleep_dur);
    }

    if let Some(ref status_path) = cfg.status_file {
        write_status_atomic(
            status_path,
            &cfg,
            pose,
            cmd,
            cmd_count,
            odom_count,
            false,
            nonzero_commands,
        );
    }
    Ok(())
}

pub fn run_cli() -> ExitCode {
    install_signal_handlers();
    let args: Vec<String> = env::args().skip(1).collect();
    let cfg = match parse_args(&args) {
        Ok(Some(c)) => c,
        Ok(None) => return ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("lingtu_motion_mock_dds: {e}");
            return ExitCode::from(1);
        }
    };
    if let Err(e) = run(cfg) {
        eprintln!("lingtu_motion_mock_dds: {e}");
        return ExitCode::from(1);
    }
    ExitCode::SUCCESS
}

#[allow(dead_code)]
fn main() -> ExitCode {
    run_cli()
}
