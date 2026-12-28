//! Entrypoint for `lingtu_gnss_dds` — UM982 / WTRTK-980 NMEA/UNIHEADINGA + NTRIP to Zenoh publisher.

use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use lingtu_gnss_dds::bus::GnssBus;
use lingtu_gnss_dds::config::{parse_args, CliOutcome, USAGE};
use lingtu_gnss_dds::nmea::{FixSample, NmeaParser, ParseEvent};
use lingtu_gnss_dds::ntrip::NtripClient;
use lingtu_gnss_dds::serial::{SerialReader, UM982_INIT_COMMANDS};
use lingtu_gnss_dds::state::{now_seconds, write_status_file, Status};

static RUNNING: AtomicBool = AtomicBool::new(true);

#[cfg(unix)]
fn install_signal_handlers() {
    use std::ffi::c_int;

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

fn run() -> Result<(), String> {
    let outcome = parse_args(std::env::args().skip(1))?;
    let cfg = match outcome {
        CliOutcome::Help => {
            eprintln!("{USAGE}");
            return Ok(());
        }
        CliOutcome::Run(cfg) => cfg,
    };

    let mut status = Status {
        device: cfg.device.clone(),
        ..Default::default()
    };
    write_status_file(&cfg.status_file, &status);

    let run_result = (|| -> Result<(), String> {
        let bus = GnssBus::open(cfg.clone())?;
        let mut reader = SerialReader::new(cfg.device.clone(), cfg.baud, cfg.timeout_ms);
        let mut parser = NmeaParser::new();
        reader.open()?;

        if cfg.init_um982 {
            for cmd in UM982_INIT_COMMANDS {
                reader.write_all_bytes(cmd.as_bytes())?;
            }
        }

        let ntrip_running = Arc::new(AtomicBool::new(true));
        let latest_gga: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
        let ntrip_bytes = Arc::new(AtomicU64::new(0));
        let ntrip_client = if cfg.ntrip.is_enabled() {
            let mut serial_writer = reader.try_clone_writer()?;
            Some(NtripClient::spawn(
                cfg.ntrip.clone(),
                Arc::clone(&ntrip_running),
                Arc::clone(&latest_gga),
                Box::new(move |chunk| serial_writer.write_all_bytes(chunk)),
                Arc::clone(&ntrip_bytes),
            ))
        } else {
            None
        };

        status.device = reader.device().to_owned();
        let mut next_status_at: Option<Instant> = None;

        eprintln!(
            "lingtu_gnss_dds: domain={} device={} fix={} heading={} status={} odom={} ntrip={}",
            cfg.domain_id,
            reader.device(),
            cfg.fix_topic,
            cfg.heading_topic,
            cfg.status_topic,
            cfg.odom_topic,
            cfg.ntrip.is_enabled()
        );

        while RUNNING.load(Ordering::Relaxed) {
            let line = reader.read_line()?;
            let stamp_s = (now_seconds() - cfg.time_offset_s).max(0.0);
            let mono_now = Instant::now();
            let status_due = next_status_at.is_none_or(|t| mono_now >= t);
            status.ntrip_bytes = ntrip_bytes.load(Ordering::Relaxed);
            let Some(raw_line) = line else {
                let had_location = status.location.is_some();
                if had_location || status_due {
                    bus.publish_status(
                        &FixSample::default(),
                        reader.device(),
                        "nmea_timeout",
                        stamp_s,
                        &mut status,
                    );
                    write_status_file(&cfg.status_file, &status);
                    next_status_at = Some(mono_now + Duration::from_secs(1));
                } else {
                    status.update(&FixSample::default(), "nmea_timeout", stamp_s);
                }
                continue;
            };

            status.nmea_lines += 1;
            let event = parser.parse_line_event(&raw_line);
            if event == ParseEvent::None {
                continue;
            }

            let had_location = status.location.is_some();
            let fix = parser.state().clone();
            if let Some(gga) = fix.last_gga.as_ref() {
                if let Ok(mut guard) = latest_gga.lock() {
                    *guard = Some(gga.clone());
                }
            }

            if matches!(event, ParseEvent::Fix | ParseEvent::FixAndHeading) {
                let error = if fix.has_fix { "" } else { "no_fix" };
                bus.publish_status(&fix, reader.device(), error, stamp_s, &mut status);
                if fix.has_fix {
                    let covariance = bus.publish_fix(&fix, stamp_s, &mut status);
                    if cfg.publish_odom && cfg.origin.is_some() {
                        bus.publish_odom(&fix, &covariance, stamp_s, &mut status);
                    }
                }
            }

            if matches!(event, ParseEvent::Heading | ParseEvent::FixAndHeading) {
                let heading = parser.heading().clone();
                bus.publish_heading(&heading, &fix, stamp_s, &mut status);
            }

            if (had_location && status.location.is_none()) || status_due {
                write_status_file(&cfg.status_file, &status);
                next_status_at = Some(mono_now + Duration::from_secs(1));
            }
            if cfg.max_samples > 0 && status.nmea_lines >= cfg.max_samples {
                break;
            }
        }

        ntrip_running.store(false, Ordering::SeqCst);
        if let Some(client) = ntrip_client {
            client.join();
        }
        status.ntrip_bytes = ntrip_bytes.load(Ordering::Relaxed);
        write_status_file(&cfg.status_file, &status);
        Ok(())
    })();

    if let Err(err) = run_result {
        status.update(&FixSample::default(), &err, now_seconds());
        write_status_file(&cfg.status_file, &status);
        return Err(err);
    }
    Ok(())
}

fn main() -> ExitCode {
    install_signal_handlers();
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("lingtu_gnss_dds failed: {err}");
            ExitCode::FAILURE
        }
    }
}
