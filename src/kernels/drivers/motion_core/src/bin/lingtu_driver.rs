//! Unified pure-Rust `lingtu_driver` entrypoint supporting DOSO (Brainstem gRPC)
//! and Unitree Go2 (`--features go2`).

use std::process::ExitCode;
use std::sync::atomic::AtomicBool;

use lingtu_motion_core_rs::config::{load_config, DriverConfig, USAGE_TEXT};
use lingtu_motion_core_rs::runtime::body::Body;
use lingtu_motion_core_rs::runtime::bus::ZenohDriverBus;
use lingtu_motion_core_rs::runtime::doso::DosoBody;
use lingtu_motion_core_rs::runtime::runner::run_driver_loop;

static RUNNING: AtomicBool = AtomicBool::new(true);

#[cfg(unix)]
fn install_signal_handlers() {
    use std::ffi::c_int;
    use std::sync::atomic::Ordering;

    const SIGINT: c_int = 2;
    const SIGTERM: c_int = 15;

    extern "C" fn handle_stop(_sig: c_int) {
        RUNNING.store(false, Ordering::SeqCst);
    }

    extern "C" {
        fn signal(sig: c_int, handler: extern "C" fn(c_int)) -> usize;
    }

    // SAFETY: `handle_stop` only stores to an AtomicBool (async-signal-safe).
    unsafe {
        signal(SIGINT, handle_stop);
        signal(SIGTERM, handle_stop);
    }
}

#[cfg(not(unix))]
fn install_signal_handlers() {}

fn make_body(cfg: &DriverConfig) -> Result<Box<dyn Body>, String> {
    match cfg.robot.as_str() {
        "doso" => Ok(Box::new(DosoBody::new(cfg).map_err(|e| e.message)?)),
        "go2" => make_go2_body(cfg),
        other => Err(format!("unsupported driver robot backend: {other}")),
    }
}

#[cfg(feature = "go2")]
fn make_go2_body(cfg: &DriverConfig) -> Result<Box<dyn Body>, String> {
    use lingtu_motion_core_rs::runtime::go2::open_go2_body;
    Ok(Box::new(open_go2_body(cfg).map_err(|e| e.message)?))
}

#[cfg(not(feature = "go2"))]
fn make_go2_body(_cfg: &DriverConfig) -> Result<Box<dyn Body>, String> {
    Err(
        "lingtu_driver was built without the Unitree Go2 SDK2 bridge; \
         rebuild with LINGTU_DRIVER_BACKEND=go2 (cargo --features go2)"
            .to_string(),
    )
}

fn run() -> Result<(), String> {
    let raw_args: Vec<String> = std::env::args().skip(1).collect();
    let arg_refs: Vec<&str> = raw_args.iter().map(String::as_str).collect();
    let cfg = load_config(|name| std::env::var(name).ok(), &arg_refs).map_err(|e| e.message)?;
    if cfg.help {
        print!("{USAGE_TEXT}");
        return Ok(());
    }

    install_signal_handlers();

    // Go2's ChannelFactory must select the robot-facing NIC before Zenoh opens.
    let mut body = make_body(&cfg)?;
    let mut bus = ZenohDriverBus::open(cfg.domain_id).map_err(|e| e.message)?;
    run_driver_loop(&cfg, body.as_mut(), &mut bus, &RUNNING).map_err(|e| e.message)
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("lingtu_driver: fatal: {err}");
            ExitCode::FAILURE
        }
    }
}
