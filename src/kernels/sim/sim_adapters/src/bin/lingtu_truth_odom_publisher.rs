#![forbid(unsafe_code)]

//! Pure-Rust `lingtu_truth_odom_publisher` binary (`sim/adapters/dds/truth_odom_publisher.cpp`).

use std::env;
use std::fs::{self, File};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use lingtu_sim_adapters::dds_domain::parse_supported_dds_domain_id;
use lingtu_sim_adapters::truth_odom_protocol::{
    read_truth_odometry_record, valid_truth_session_id, TruthOdometryReadStatus,
    TruthOdometryRecord, TruthOdometryStreamValidator,
};
use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, QosProfile, TypedPublisher};

const READY_SCHEMA: &str = "lingtu.sim.truth-odom-publisher.ready.v1";
const USAGE: &str = "usage: lingtu_truth_odom_publisher --dds-domain N \
--session-id ID --parent-frame FRAME --child-frame FRAME \
--ready-file PATH";

struct CliConfig {
    show_help: bool,
    dds_domain: i32,
    session_id: String,
    parent_frame: String,
    child_frame: String,
    ready_file: PathBuf,
}

fn validate_frame(value: &str, option: &str) -> Result<(), String> {
    if value.is_empty() || value.bytes().any(|b| b.is_ascii_whitespace()) {
        return Err(format!("{option} must be one non-empty frame token"));
    }
    Ok(())
}

fn parse_arguments(args: &[String]) -> Result<CliConfig, String> {
    let mut cfg = CliConfig {
        show_help: false,
        dds_domain: -1,
        session_id: String::new(),
        parent_frame: String::new(),
        child_frame: String::new(),
        ready_file: PathBuf::new(),
    };
    let mut saw_domain = false;
    let mut saw_session = false;
    let mut saw_parent = false;
    let mut saw_child = false;
    let mut saw_ready = false;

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
            "--help" | "-h" => cfg.show_help = true,
            "--dds-domain" if !saw_domain => {
                cfg.dds_domain = parse_supported_dds_domain_id(&next(&mut i)?)?;
                saw_domain = true;
            }
            "--session-id" if !saw_session => {
                cfg.session_id = next(&mut i)?;
                saw_session = true;
            }
            "--parent-frame" if !saw_parent => {
                cfg.parent_frame = next(&mut i)?;
                saw_parent = true;
            }
            "--child-frame" if !saw_child => {
                cfg.child_frame = next(&mut i)?;
                saw_child = true;
            }
            "--ready-file" if !saw_ready => {
                cfg.ready_file = PathBuf::from(next(&mut i)?);
                saw_ready = true;
            }
            _ => return Err(format!("unexpected or duplicate argument: {arg}")),
        }
        i += 1;
    }

    if cfg.show_help {
        if args.len() != 1 {
            return Err("--help cannot be combined with runtime arguments".to_owned());
        }
        return Ok(cfg);
    }
    if !saw_domain || !saw_session || !saw_parent || !saw_child || !saw_ready {
        return Err("all truth odometry publisher arguments are required".to_owned());
    }
    if !valid_truth_session_id(&cfg.session_id) {
        return Err("--session-id must be a 1-63 character ASCII slug".to_owned());
    }
    validate_frame(&cfg.parent_frame, "--parent-frame")?;
    validate_frame(&cfg.child_frame, "--child-frame")?;
    if cfg.parent_frame == cfg.child_frame {
        return Err("parent and child frames must differ".to_owned());
    }
    if cfg.ready_file.as_os_str().is_empty() {
        return Err("--ready-file must not be empty".to_owned());
    }
    Ok(cfg)
}

fn publish_ready_file(path: &Path, dds_domain: i32, session_id: &str) -> Result<(), String> {
    let mut tmp_os = path.as_os_str().to_os_string();
    tmp_os.push(".tmp");
    let tmp = PathBuf::from(tmp_os);
    let _ = fs::remove_file(path);
    let _ = fs::remove_file(&tmp);
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("cannot create readiness parent directory: {e}"))?;
        }
    }
    {
        let mut out = File::create(&tmp)
            .map_err(|_| "cannot create truth odometry readiness file".to_owned())?;
        let line = format!(
            "{{\"schema\":\"{READY_SCHEMA}\",\"ready\":true,\"dds_domain\":{dds_domain},\
\"session_id\":\"{session_id}\",\"topic\":\"{}\"}}\n",
            topics::SIM_TRUTH_ODOMETRY.wire_key
        );
        out.write_all(line.as_bytes())
            .map_err(|_| "cannot write truth odometry readiness file".to_owned())?;
        out.flush()
            .map_err(|_| "cannot write truth odometry readiness file".to_owned())?;
    }
    if fs::rename(&tmp, path).is_err() {
        let _ = fs::remove_file(path);
        fs::rename(&tmp, path)
            .map_err(|e| format!("cannot publish truth odometry readiness file: {e}"))?;
    }
    Ok(())
}

fn publish_record(
    writer: &TypedPublisher<msg::Odometry>,
    parent_frame: &str,
    child_frame: &str,
    record: &TruthOdometryRecord,
) -> Result<(), String> {
    let message = msg::Odometry {
        header: msg::Header {
            stamp: msg::Time {
                sec: (record.timestamp_ns / 1_000_000_000) as i32,
                nanosec: (record.timestamp_ns % 1_000_000_000) as u32,
            },
            frame_id: parent_frame.to_owned(),
        },
        child_frame_id: child_frame.to_owned(),
        pose: msg::PoseWithCovariance {
            pose: msg::Pose {
                position: msg::Point {
                    x: record.position_m[0],
                    y: record.position_m[1],
                    z: record.position_m[2],
                },
                orientation: msg::Quaternion {
                    x: record.orientation_wxyz[1],
                    y: record.orientation_wxyz[2],
                    z: record.orientation_wxyz[3],
                    w: record.orientation_wxyz[0],
                },
            },
            covariance: record.pose_covariance,
        },
        twist: msg::TwistWithCovariance {
            twist: msg::Twist {
                linear: msg::Vector3 {
                    x: record.linear_velocity_mps[0],
                    y: record.linear_velocity_mps[1],
                    z: record.linear_velocity_mps[2],
                },
                angular: msg::Vector3 {
                    x: record.angular_velocity_rps[0],
                    y: record.angular_velocity_rps[1],
                    z: record.angular_velocity_rps[2],
                },
            },
            covariance: record.twist_covariance,
        },
    };
    writer
        .publish(&message)
        .map_err(|e| format!("publish(truth_odometry): {e}"))
}

fn run(cfg: &CliConfig) -> Result<(), String> {
    let session = BusSession::open(cfg.dds_domain, None)?;
    let writer = session.declare_typed_publisher::<msg::Odometry>(
        topics::SIM_TRUTH_ODOMETRY.wire_key,
        QosProfile::SensorStream,
    )?;
    publish_ready_file(&cfg.ready_file, cfg.dds_domain, &cfg.session_id)?;

    let mut validator = TruthOdometryStreamValidator::new(&cfg.session_id);
    let stdin = io::stdin();
    let mut reader = stdin.lock();
    loop {
        match read_truth_odometry_record(&mut reader) {
            TruthOdometryReadStatus::Eof => return Ok(()),
            TruthOdometryReadStatus::Error(err) => {
                return Err(format!("truth odometry input rejected: {err}"));
            }
            TruthOdometryReadStatus::Ok(record) => {
                validator
                    .accept(&record)
                    .map_err(|err| format!("truth odometry input rejected: {err}"))?;
                publish_record(&writer, &cfg.parent_frame, &cfg.child_frame, &record)?;
            }
        }
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    let cfg = match parse_arguments(&args) {
        Ok(c) => c,
        Err(err) => {
            eprintln!("{err}");
            return ExitCode::from(2);
        }
    };
    if cfg.show_help {
        println!("{USAGE}");
        return ExitCode::SUCCESS;
    }
    match run(&cfg) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("truth_odom_publisher failed: {err}");
            ExitCode::FAILURE
        }
    }
}
