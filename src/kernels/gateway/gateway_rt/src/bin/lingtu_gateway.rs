//! Standalone binary entry point for the pure-Rust LingTu Gateway Server (`lingtu_gateway`).

use std::env;
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, OnceLock};
use std::time::Duration;

use tokio::net::TcpListener;
use tracing_subscriber::EnvFilter;

use lingtu_gateway::{build_state, parse_cli_args, serve_listener, CliParseError};

static STOP_FLAG: OnceLock<Arc<AtomicBool>> = OnceLock::new();

fn stop_flag() -> &'static Arc<AtomicBool> {
    STOP_FLAG.get_or_init(|| Arc::new(AtomicBool::new(false)))
}

#[cfg(unix)]
extern "C" fn handle_unix_signal(_sig: libc::c_int) {
    if let Some(flag) = STOP_FLAG.get() {
        flag.store(true, Ordering::SeqCst);
    }
}

#[cfg(unix)]
fn install_signal_handlers() {
    let _ = stop_flag();
    unsafe {
        libc::signal(libc::SIGINT, handle_unix_signal as *const () as usize);
        libc::signal(libc::SIGTERM, handle_unix_signal as *const () as usize);
    }
}

#[cfg(windows)]
extern "system" fn handle_windows_ctrl(_ctrl_type: u32) -> i32 {
    if let Some(flag) = STOP_FLAG.get() {
        flag.store(true, Ordering::SeqCst);
    }
    1
}

#[cfg(windows)]
fn install_signal_handlers() {
    extern "system" {
        fn SetConsoleCtrlHandler(
            handler: Option<extern "system" fn(u32) -> i32>,
            add: i32,
        ) -> i32;
    }
    let _ = stop_flag();
    unsafe {
        let _ = SetConsoleCtrlHandler(Some(handle_windows_ctrl), 1);
    }
}

#[cfg(not(any(unix, windows)))]
fn install_signal_handlers() {
    let _ = stop_flag();
}

fn main() -> ExitCode {
    install_signal_handlers();

    let args: Vec<String> = env::args().skip(1).collect();
    let cfg = match parse_cli_args(&args) {
        Ok(c) => c,
        Err(CliParseError::Help(text)) => {
            println!("{text}");
            return ExitCode::SUCCESS;
        }
        Err(CliParseError::Invalid(msg)) => {
            eprintln!("lingtu_gateway: {msg}");
            return ExitCode::from(2);
        }
    };

    let filter = EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new("info"));
    let _ = tracing_subscriber::fmt()
        .with_env_filter(filter)
        .with_target(false)
        .try_init();

    let bind_addr = format!("{}:{}", cfg.host, cfg.port);
    let rt = match tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()
    {
        Ok(r) => r,
        Err(err) => {
            eprintln!("lingtu_gateway: failed to create tokio runtime: {err}");
            return ExitCode::from(2);
        }
    };

    rt.block_on(async move {
        let listener = match TcpListener::bind(&bind_addr).await {
            Ok(l) => l,
            Err(err) => {
                tracing::error!(addr = %bind_addr, error = %err, "failed to bind gateway socket");
                return ExitCode::from(2);
            }
        };

        let state = match build_state(cfg) {
            Ok(s) => s,
            Err(err) => {
                tracing::error!(error = %err, "failed to initialize gateway backend");
                return ExitCode::from(2);
            }
        };

        tracing::info!(
            addr = %bind_addr,
            zenoh_live = state.backend.is_live_zenoh(),
            auth_enabled = state.auth.enabled(),
            "lingtu_gateway listening"
        );

        let flag = Arc::clone(stop_flag());
        let shutdown = async move {
            while !flag.load(Ordering::Relaxed) {
                tokio::time::sleep(Duration::from_millis(100)).await;
            }
            tracing::info!("lingtu_gateway shutting down gracefully");
        };

        if let Err(err) = serve_listener(listener, state, shutdown).await {
            tracing::error!(error = %err, "gateway server terminated with error");
            return ExitCode::from(1);
        }
        ExitCode::SUCCESS
    })
}
