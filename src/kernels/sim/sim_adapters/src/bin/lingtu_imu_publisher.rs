#![forbid(unsafe_code)]

//! Pure-Rust `lingtu_imu_publisher` binary (`sim/adapters/dds/imu_publisher.cpp`).

use std::env;
use std::fs::{self, File};
use std::io::{self, Write};
use std::path::PathBuf;
use std::process::ExitCode;

use lingtu_sim_adapters::dds_domain::parse_supported_dds_domain_id;
use lingtu_sim_adapters::imu_protocol::{
    read_imu_record, valid_imu_session_id, ImuReadStatus, ImuRecord, ImuStreamValidator,
};
use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, QosProfile, TypedPublisher};

const READY_SCHEMA: &str = "lingtu.sim.imu-publisher.ready.v1";

struct Config {
    show_help: bool,
    dds_domain: i32,
    session_id: String,
    ready_file: PathBuf,
}

fn parse_args(args: &[String]) -> Result<Config, String> {
    let mut cfg = Config {
        show_help: false,
        dds_domain: -1,
        session_id: String::new(),
        ready_file: PathBuf::new(),
    };
    let mut saw_domain = false;
    let mut saw_session = false;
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
            "--dds-domain" if !saw_domain => {
                cfg.dds_domain = parse_supported_dds_domain_id(&next(&mut i)?)?;
                saw_domain = true;
            }
            "--session-id" if !saw_session => {
                cfg.session_id = next(&mut i)?;
                saw_session = true;
            }
            "--ready-file" if !saw_ready => {
                cfg.ready_file = PathBuf::from(next(&mut i)?);
                saw_ready = true;
            }
            "--help" if args.len() == 1 => {
                cfg.show_help = true;
                return Ok(cfg);
            }
            _ => return Err(format!("unexpected or duplicate argument: {arg}")),
        }
        i += 1;
    }

    if !saw_domain
        || !saw_session
        || !saw_ready
        || !valid_imu_session_id(&cfg.session_id)
        || cfg.ready_file.as_os_str().is_empty()
    {
        return Err("all IMU publisher arguments are required and valid".to_owned());
    }
    Ok(cfg)
}

fn publish_ready(cfg: &Config) -> Result<(), String> {
    if let Some(parent) = cfg.ready_file.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent).map_err(|e| format!("cannot create IMU readiness dir: {e}"))?;
        }
    }
    let mut out = File::create(&cfg.ready_file)
        .map_err(|_| "cannot create IMU readiness file".to_owned())?;
    let line = format!(
        "{{\"schema\":\"{READY_SCHEMA}\",\"ready\":true,\"dds_domain\":{},\
\"session_id\":\"{}\",\"topic\":\"{}\"}}\n",
        cfg.dds_domain,
        cfg.session_id,
        topics::SIM_IMU.wire_key
    );
    out.write_all(line.as_bytes())
        .map_err(|_| "cannot write IMU readiness file".to_owned())?;
    out.flush()
        .map_err(|_| "cannot write IMU readiness file".to_owned())
}

fn write_record(writer: &TypedPublisher<msg::Imu>, record: &ImuRecord) -> Result<(), String> {
    let message = msg::Imu {
        header: msg::Header {
            stamp: msg::Time {
                sec: (record.timestamp_ns / 1_000_000_000) as i32,
                nanosec: (record.timestamp_ns % 1_000_000_000) as u32,
            },
            frame_id: record.frame_id.clone(),
        },
        orientation: msg::Quaternion {
            x: record.orientation_wxyz[1],
            y: record.orientation_wxyz[2],
            z: record.orientation_wxyz[3],
            w: record.orientation_wxyz[0],
        },
        angular_velocity: msg::Vector3 {
            x: record.angular_velocity_rps[0],
            y: record.angular_velocity_rps[1],
            z: record.angular_velocity_rps[2],
        },
        linear_acceleration: msg::Vector3 {
            x: record.linear_acceleration_mps2[0],
            y: record.linear_acceleration_mps2[1],
            z: record.linear_acceleration_mps2[2],
        },
        ..msg::Imu::default()
    };
    writer
        .publish(&message)
        .map_err(|e| format!("publish(imu): {e}"))
}

fn run(cfg: &Config) -> Result<(), String> {
    let session = BusSession::open(cfg.dds_domain, None)?;
    let writer = session.declare_typed_publisher::<msg::Imu>(
        topics::SIM_IMU.wire_key,
        QosProfile::SensorStream,
    )?;
    publish_ready(cfg)?;
    let mut validator = ImuStreamValidator::new(&cfg.session_id);
    let stdin = io::stdin();
    let mut reader = stdin.lock();
    loop {
        match read_imu_record(&mut reader) {
            ImuReadStatus::Eof => return Ok(()),
            ImuReadStatus::Error(err) => return Err(format!("IMU input rejected: {err}")),
            ImuReadStatus::Ok(record) => {
                validator
                    .accept(&record)
                    .map_err(|err| format!("IMU input rejected: {err}"))?;
                write_record(&writer, &record)?;
            }
        }
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    match parse_args(&args) {
        Ok(cfg) if cfg.show_help => {
            println!("usage: lingtu_imu_publisher --dds-domain N --session-id ID --ready-file PATH");
            ExitCode::SUCCESS
        }
        Ok(cfg) => match run(&cfg) {
            Ok(()) => ExitCode::SUCCESS,
            Err(err) => {
                eprintln!("lingtu_imu_publisher failed: {err}");
                ExitCode::FAILURE
            }
        },
        Err(err) => {
            eprintln!("lingtu_imu_publisher failed: {err}");
            ExitCode::FAILURE
        }
    }
}
