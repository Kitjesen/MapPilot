//! Pure-Rust drop-in `slamd` Zenoh SLAM runtime daemon replacing
//! `src/localization/slam/cpp/cyclone_runtime.cpp`.

use std::env;
use std::path::Path;
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, OnceLock};

use lingtu_slam_rt::slamctl_cli::{
    make_request_id, parse_args as parse_slamctl_args, run_typed_relocalization_service, RunOutcome,
};
use lingtu_slam_rt::slamd_runtime::{parse_args, run_slamd};

static STOP_FLAG: OnceLock<Arc<AtomicBool>> = OnceLock::new();

fn stop_flag() -> &'static Arc<AtomicBool> {
    STOP_FLAG.get_or_init(|| Arc::new(AtomicBool::new(false)))
}

#[cfg(unix)]
extern "C" fn handle_signal(_sig: libc::c_int) {
    if let Some(flag) = STOP_FLAG.get() {
        flag.store(true, Ordering::SeqCst);
    }
}

#[cfg(unix)]
fn install_signal_handlers() {
    let _ = stop_flag();
    unsafe {
        libc::signal(libc::SIGINT, handle_signal as *const () as usize);
        libc::signal(libc::SIGTERM, handle_signal as *const () as usize);
    }
}

#[cfg(windows)]
extern "system" {
    fn SetConsoleCtrlHandler(
        handler: Option<extern "system" fn(u32) -> i32>,
        add: i32,
    ) -> i32;
}

#[cfg(windows)]
extern "system" fn handle_console_ctrl(_ctrl_type: u32) -> i32 {
    if let Some(flag) = STOP_FLAG.get() {
        flag.store(true, Ordering::SeqCst);
    }
    1
}

#[cfg(windows)]
fn install_signal_handlers() {
    let _ = stop_flag();
    unsafe {
        let _ = SetConsoleCtrlHandler(Some(handle_console_ctrl), 1);
    }
}

#[cfg(not(any(unix, windows)))]
fn install_signal_handlers() {
    let _ = stop_flag();
}

fn is_slamctl_argv0(arg0: &std::ffi::OsStr) -> bool {
    Path::new(arg0)
        .file_stem()
        .and_then(|s| s.to_str())
        .is_some_and(|stem| stem.eq_ignore_ascii_case("slamctl"))
}

fn run_slamctl_entry(args: &[String]) -> ExitCode {
    let cfg = match parse_slamctl_args(args) {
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

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    if env::args_os().next().as_deref().is_some_and(is_slamctl_argv0) {
        return run_slamctl_entry(&args);
    }
    install_signal_handlers();
    let cli = match parse_args(&args) {
        Ok(cfg) => cfg,
        Err(err) => {
            eprintln!("{err}");
            return ExitCode::from(2);
        }
    };
    if let Err(err) = run_slamd(&cli, stop_flag()) {
        eprintln!("{err}");
        return ExitCode::from(2);
    }
    ExitCode::SUCCESS
}

#[cfg(test)]
mod tests {
    use super::is_slamctl_argv0;
    use std::ffi::OsStr;

    #[test]
    fn multicall_argv0_dispatches_slamctl() {
        assert!(is_slamctl_argv0(OsStr::new("slamctl")));
        assert!(is_slamctl_argv0(OsStr::new("/opt/lingtu/current/bin/slamctl")));
        assert!(is_slamctl_argv0(OsStr::new("slamctl.exe")));
        assert!(!is_slamctl_argv0(OsStr::new("/opt/lingtu/current/bin/slamd")));
    }
}
