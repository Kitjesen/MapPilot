#![forbid(unsafe_code)]

//! Pure-Rust drop-in `slamctl` binary replacing `src/localization/slam/cpp/slam_control.cpp`.

use std::env;
use std::process::ExitCode;

use lingtu_slam_rt::slamctl_cli::{
    make_request_id, parse_args, run_typed_relocalization_service, RunOutcome,
};

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    let cfg = match parse_args(&args) {
        Ok(cfg) => cfg,
        Err(err) => {
            eprintln!("{err}");
            return ExitCode::from(2);
        }
    };
    let request_id = make_request_id();
    match run_typed_relocalization_service(&cfg, &request_id) {
        Ok(outcome) => {
            let code = outcome.exit_code();
            match outcome {
                RunOutcome::Responded { json, .. } => println!("{json}"),
                RunOutcome::TimedOut => {
                    eprintln!("timeout waiting for SLAM relocalization response");
                }
            }
            ExitCode::from(code)
        }
        Err(err) => {
            eprintln!("{err}");
            ExitCode::from(2)
        }
    }
}
