#![forbid(unsafe_code)]

//! Pure-Rust `lingtu_gnss_publisher` binary (`sim/adapters/dds/gnss_publisher.cpp`).

use std::env;
use std::fs::{self, File};
use std::io::{self, Write};
use std::path::PathBuf;
use std::process::ExitCode;

use lingtu_sim_adapters::dds_domain::parse_supported_dds_domain_id;
use lingtu_sim_adapters::gnss_dds_writer::GnssDdsWriter;
use lingtu_sim_adapters::gnss_protocol::{
    read_gnss_record, valid_gnss_session_id, GnssReadStatus, GnssStreamValidator,
};
use lingtu_zenoh_bus::generated::topics;

struct Config {
    show_help: bool,
    domain: i32,
    session: String,
    ready: PathBuf,
}

fn parse_args(args: &[String]) -> Result<Config, String> {
    let mut cfg = Config {
        show_help: false,
        domain: -1,
        session: String::new(),
        ready: PathBuf::new(),
    };
    let mut i = 0usize;
    while i < args.len() {
        let arg = args[i].as_str();
        if arg == "--help" && args.len() == 1 {
            cfg.show_help = true;
            return Ok(cfg);
        }
        let Some(value) = args.get(i + 1) else {
            return Err(format!("missing value for {arg}"));
        };
        i += 2;
        match arg {
            "--dds-domain" if cfg.domain == -1 => {
                cfg.domain = parse_supported_dds_domain_id(value)?;
            }
            "--session-id" if cfg.session.is_empty() => {
                cfg.session = value.clone();
            }
            "--ready-file" if cfg.ready.as_os_str().is_empty() => {
                cfg.ready = PathBuf::from(value);
            }
            _ => return Err(format!("unexpected or duplicate argument: {arg}")),
        }
    }
    if cfg.domain < 0 || !valid_gnss_session_id(&cfg.session) || cfg.ready.as_os_str().is_empty() {
        return Err("all GNSS publisher arguments are required and valid".to_owned());
    }
    Ok(cfg)
}

struct ReadinessGuard {
    path: PathBuf,
}

impl ReadinessGuard {
    fn create(cfg: &Config) -> Result<Self, String> {
        if let Some(parent) = cfg.ready.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent)
                    .map_err(|e| format!("cannot create GNSS readiness directory: {e}"))?;
            }
        }
        let guard = Self {
            path: cfg.ready.clone(),
        };
        let mut out = File::create(&guard.path)
            .map_err(|_| "cannot write GNSS readiness file".to_owned())?;
        let line = format!(
            "{{\"schema\":\"lingtu.sim.gnss-publisher.ready.v1\",\"ready\":true,\
\"dds_domain\":{},\"session_id\":\"{}\",\"topic\":\"{}\",\"status_topic\":\"{}\"}}\n",
            cfg.domain,
            cfg.session,
            topics::GNSS_FIX.wire_key,
            topics::GNSS_STATUS.wire_key,
        );
        out.write_all(line.as_bytes())
            .and_then(|_| out.flush())
            .map_err(|_| "cannot write GNSS readiness file".to_owned())?;
        Ok(guard)
    }
}

impl Drop for ReadinessGuard {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.path);
    }
}

fn run(cfg: &Config) -> Result<(), String> {
    let writer = GnssDdsWriter::new(cfg.domain)?;
    let _ready = ReadinessGuard::create(cfg)?;
    let mut validator = GnssStreamValidator::new(&cfg.session);
    let stdin = io::stdin();
    let mut reader = stdin.lock();
    loop {
        match read_gnss_record(&mut reader) {
            GnssReadStatus::Eof => return Ok(()),
            GnssReadStatus::Error(err) => return Err(format!("GNSS input rejected: {err}")),
            GnssReadStatus::Ok(record) => {
                validator
                    .accept(&record)
                    .map_err(|err| format!("GNSS input rejected: {err}"))?;
                writer.write(&record)?;
            }
        }
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    match parse_args(&args) {
        Ok(cfg) if cfg.show_help => {
            println!("usage: lingtu_gnss_publisher --dds-domain N --session-id ID --ready-file PATH");
            ExitCode::SUCCESS
        }
        Ok(cfg) => match run(&cfg) {
            Ok(()) => ExitCode::SUCCESS,
            Err(err) => {
                eprintln!("lingtu_gnss_publisher failed: {err}");
                ExitCode::FAILURE
            }
        },
        Err(err) => {
            eprintln!("lingtu_gnss_publisher failed: {err}");
            ExitCode::FAILURE
        }
    }
}
