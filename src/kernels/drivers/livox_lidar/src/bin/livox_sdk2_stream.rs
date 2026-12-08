//! Pure-Rust `livox_sdk2_stream` executable (drop-in replacement for the
//! retired C++ Livox-SDK2 stream binary).

use std::env;
use std::io;
use std::process::ExitCode;
use std::sync::{Arc, OnceLock};

use lingtu_livox_lidar::clock::StreamExitState;
use lingtu_livox_lidar::config::LivoxConfig;
use lingtu_livox_lidar::dds::{DdsOutput, LidarDdsModule};
use lingtu_livox_lidar::driver::{
    DdsStreamSink, DriverNetworkOptions, LivoxUdpDriver, Ltu1WriterSink, StreamPipeline, StreamSink,
};
use lingtu_livox_lidar::replay::{run_stdin_records, ReplayOptions};

// Matches config/system/settings/lidar.yaml defaults (scan_hz: 10.0, imu_hz: 0.0).
const DEFAULT_SCAN_HZ: f64 = 10.0;
const DEFAULT_IMU_HZ: f64 = 0.0;

const USAGE: &str = "usage: livox_sdk2_stream [--dds] [--stdin-records|--validate-records] \
[--restamp-stdin-records] [--navigation-fixture] \
[--replay-rate RATE] [--domain-id N] \
[--publish-freq HZ|--scan-window SEC] \
[--imu-publish-freq HZ] \
[--lidar-frame FRAME] [--imu-frame FRAME] [<MID360_config.json>]";

static SIGNAL_EXIT_STATE: OnceLock<Arc<StreamExitState>> = OnceLock::new();

#[cfg(unix)]
extern "C" fn handle_signal(_sig: libc::c_int) {
    if let Some(state) = SIGNAL_EXIT_STATE.get() {
        state.request_signal_stop();
    }
}

#[cfg(unix)]
fn install_signal_handlers(exit_state: &Arc<StreamExitState>) {
    let _ = SIGNAL_EXIT_STATE.set(Arc::clone(exit_state));
    unsafe {
        libc::signal(libc::SIGINT, handle_signal as *const () as libc::sighandler_t);
        libc::signal(libc::SIGTERM, handle_signal as *const () as libc::sighandler_t);
    }
}

#[cfg(not(unix))]
fn install_signal_handlers(exit_state: &Arc<StreamExitState>) {
    let _ = SIGNAL_EXIT_STATE.set(Arc::clone(exit_state));
}

#[derive(Debug, Clone)]
struct CliConfig {
    dds: bool,
    stdin_records: bool,
    validate_records: bool,
    restamp_stdin_records: bool,
    navigation_fixture: bool,
    domain_id: i32,
    replay_rate: f64,
    scan_window_s: f64,
    imu_publish_hz: f64,
    lidar_frame: String,
    imu_frame: String,
    config_path: String,
    help: bool,
}

impl Default for CliConfig {
    fn default() -> Self {
        Self {
            dds: false,
            stdin_records: false,
            validate_records: false,
            restamp_stdin_records: false,
            navigation_fixture: false,
            domain_id: 0,
            replay_rate: 1.0,
            scan_window_s: 1.0 / DEFAULT_SCAN_HZ,
            imu_publish_hz: DEFAULT_IMU_HZ,
            lidar_frame: "lidar_link".to_owned(),
            imu_frame: "imu_link".to_owned(),
            config_path: String::new(),
            help: false,
        }
    }
}

fn parse_args<I: IntoIterator<Item = String>>(args: I) -> Result<CliConfig, String> {
    let mut cfg = CliConfig::default();
    let mut iter = args.into_iter().skip(1);
    while let Some(arg) = iter.next() {
        let mut next_val = |flag: &str| -> Result<String, String> {
            iter.next()
                .ok_or_else(|| format!("missing value for {flag}"))
        };
        match arg.as_str() {
            "--dds" => cfg.dds = true,
            "--stdin-records" => cfg.stdin_records = true,
            "--validate-records" => {
                cfg.stdin_records = true;
                cfg.validate_records = true;
            }
            "--restamp-stdin-records" => cfg.restamp_stdin_records = true,
            "--navigation-fixture" => cfg.navigation_fixture = true,
            "--replay-rate" => {
                let raw = next_val("--replay-rate")?;
                cfg.replay_rate = raw
                    .parse::<f64>()
                    .map_err(|_| format!("invalid --replay-rate: {raw}"))?;
            }
            "--domain-id" => {
                let raw = next_val("--domain-id")?;
                cfg.domain_id = raw
                    .parse::<i32>()
                    .map_err(|_| format!("invalid --domain-id: {raw}"))?;
            }
            "--scan-window" => {
                let raw = next_val("--scan-window")?;
                let val = raw
                    .parse::<f64>()
                    .map_err(|_| format!("invalid --scan-window: {raw}"))?;
                cfg.scan_window_s = val.max(0.0);
            }
            "--publish-freq" => {
                let raw = next_val("--publish-freq")?;
                let hz = raw
                    .parse::<f64>()
                    .map_err(|_| format!("invalid --publish-freq: {raw}"))?;
                if !hz.is_finite() || hz <= 0.0 {
                    return Err("--publish-freq must be positive".to_owned());
                }
                cfg.scan_window_s = 1.0 / hz;
            }
            "--imu-publish-freq" => {
                let raw = next_val("--imu-publish-freq")?;
                let hz = raw
                    .parse::<f64>()
                    .map_err(|_| format!("invalid --imu-publish-freq: {raw}"))?;
                if !hz.is_finite() || hz < 0.0 {
                    return Err("--imu-publish-freq must be non-negative".to_owned());
                }
                cfg.imu_publish_hz = hz;
            }
            "--lidar-frame" => cfg.lidar_frame = next_val("--lidar-frame")?,
            "--imu-frame" => cfg.imu_frame = next_val("--imu-frame")?,
            "--help" | "-h" => {
                cfg.help = true;
                return Ok(cfg);
            }
            other if cfg.config_path.is_empty() && !other.starts_with('-') => {
                cfg.config_path = other.to_owned();
            }
            other => return Err(format!("unexpected argument: {other}")),
        }
    }

    if !cfg.replay_rate.is_finite() || cfg.replay_rate < 0.0 {
        return Err("--replay-rate must be finite and non-negative".to_owned());
    }
    if cfg.stdin_records && !cfg.dds && !cfg.validate_records {
        return Err("--stdin-records requires --dds".to_owned());
    }
    if cfg.navigation_fixture && !cfg.stdin_records {
        return Err("--navigation-fixture requires --stdin-records".to_owned());
    }
    if !cfg.stdin_records && cfg.config_path.is_empty() {
        return Err(USAGE.to_owned());
    }
    Ok(cfg)
}

fn main() -> ExitCode {
    let cli = match parse_args(env::args()) {
        Ok(c) if c.help => {
            println!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        Ok(c) => c,
        Err(msg) => {
            eprintln!("{msg}");
            return ExitCode::from(2);
        }
    };

    let exit_state = Arc::new(StreamExitState::new());
    install_signal_handlers(&exit_state);

    let sink: Option<Arc<dyn StreamSink>> = if cli.dds {
        match LidarDdsModule::new(
            cli.domain_id,
            cli.lidar_frame.clone(),
            cli.imu_frame.clone(),
            cli.navigation_fixture,
            DdsOutput::All,
            true,
            None,
        ) {
            Ok(module) => Some(Arc::new(DdsStreamSink::new(module))),
            Err(err) => {
                eprintln!("livox_sdk2_stream DDS init failed: {err}");
                return ExitCode::from(1);
            }
        }
    } else if !cli.validate_records {
        Some(Arc::new(Ltu1WriterSink::new(io::stdout())))
    } else {
        None
    };

    if cli.stdin_records {
        let mut stdin = io::stdin().lock();
        let summary = run_stdin_records(
            &mut stdin,
            sink.as_deref(),
            &exit_state,
            ReplayOptions {
                replay_rate: if cli.validate_records {
                    0.0
                } else {
                    cli.replay_rate
                },
                validate_only: cli.validate_records,
                restamp_records: cli.restamp_stdin_records,
                navigation_fixture: cli.navigation_fixture,
            },
        );
        return ExitCode::from(summary.exit_code as u8);
    }

    let livox_cfg = match LivoxConfig::from_file(&cli.config_path) {
        Ok(c) => c,
        Err(err) => {
            eprintln!(
                "livox_sdk2_stream sdk init failed: {} ({err})",
                cli.config_path
            );
            return ExitCode::from(1);
        }
    };
    let net_opts = DriverNetworkOptions::for_config(&livox_cfg);
    let pipeline = Arc::new(StreamPipeline::new(
        cli.scan_window_s,
        cli.imu_publish_hz,
        Arc::clone(&exit_state),
        sink.expect("live mode always creates a sink"),
    ));

    let driver = match LivoxUdpDriver::start(
        livox_cfg,
        net_opts,
        Arc::clone(&pipeline),
        Arc::clone(&exit_state),
    ) {
        Ok(d) => d,
        Err(err) => {
            eprintln!("livox_sdk2_stream sdk start failed: {err}");
            return ExitCode::from(1);
        }
    };

    eprintln!("livox_sdk2_stream started");
    exit_state.wait_for_stop();
    driver.stop();
    let decision = exit_state.snapshot_exit_decision();
    if decision.flush_final_batch {
        pipeline.flush_final_batch();
    }
    eprintln!("livox_sdk2_stream stopped");
    ExitCode::from(decision.return_code as u8)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cli_parses_production_and_replay_flags() {
        let args = [
            "livox_sdk2_stream",
            "--dds",
            "--domain-id",
            "3",
            "--publish-freq",
            "20",
            "--imu-publish-freq",
            "200",
            "--lidar-frame",
            "livox_frame",
            "--imu-frame",
            "livox_imu",
            "/opt/lingtu/config/livox/MID360_config.json",
        ]
        .into_iter()
        .map(str::to_owned);
        let cfg = parse_args(args).unwrap();
        assert!(cfg.dds);
        assert_eq!(cfg.domain_id, 3);
        assert!((cfg.scan_window_s - 0.05).abs() < 1e-9);
        assert!((cfg.imu_publish_hz - 200.0).abs() < 1e-9);
        assert_eq!(cfg.lidar_frame, "livox_frame");
        assert_eq!(cfg.imu_frame, "livox_imu");

        let help = parse_args(["livox_sdk2_stream", "--help"].into_iter().map(str::to_owned))
            .unwrap();
        assert!(help.help);

        // --stdin-records without --dds or --validate-records is rejected.
        assert!(parse_args(
            ["livox_sdk2_stream", "--stdin-records"]
                .into_iter()
                .map(str::to_owned)
        )
        .is_err());

        // --navigation-fixture without --stdin-records is rejected.
        assert!(parse_args(
            ["livox_sdk2_stream", "--navigation-fixture", "cfg.json"]
                .into_iter()
                .map(str::to_owned)
        )
        .is_err());
    }
}
