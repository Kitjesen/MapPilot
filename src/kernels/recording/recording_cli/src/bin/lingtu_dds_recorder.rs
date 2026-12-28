//! Pure-Rust Zenoh MCAP recorder CLI (`lingtu_dds_recorder`).

use std::env;
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::Duration;

use lingtu_recording_cli::{record_session, RecordOptions};

static SIGNAL_STOP: AtomicBool = AtomicBool::new(false);

#[cfg(unix)]
extern "C" fn handle_signal(_sig: libc::c_int) {
    SIGNAL_STOP.store(true, Ordering::SeqCst);
}

#[cfg(unix)]
fn install_signal_handlers() {
    unsafe {
        libc::signal(libc::SIGINT, handle_signal as *const () as usize);
        libc::signal(libc::SIGTERM, handle_signal as *const () as usize);
    }
}

#[cfg(not(unix))]
fn install_signal_handlers() {}

fn print_help() {
    println!(
        "\
usage: lingtu_dds_recorder --output FILE [options] [TOPIC ...]

Pure-Rust Zenoh MCAP v0 recorder. Default topics are /lidar/raw_frame, /imu/raw,
/slam/odometry, /slam/registered_cloud, /gnss/fix, /gnss/odom, /gnss/heading, and /gnss/status.

  --domain N            Zenoh/DDS domain to record (default: 0)
  --seconds N           Stop after N seconds (default: 0 = until Ctrl-C / stop trigger)
  --queue-mib N         Bounded CDR queue size in MiB (default: 256)
  --chunk-mib N         Uncompressed MCAP chunk target in MiB (default: 4)
  --require-topic T     Fail unless topic T contributes at least one sample
  --inspection-task-id  Optional inspection task id binding
  --all                 Record all known LingTu topics via Zenoh wildcard lt/<domain>/rt/**
  --segment-seconds N   Treat --output as a directory of rotating N-second segments
  --retain-mib N        Delete oldest segments beyond N MiB (default: 0 = keep all)
  --events FILE         Append detected navigation/driver events as JSON lines
  --idl FILE            Self-contained LingTu OMG IDL schema"
    );
}

fn parse_mib(val: &str, opt: &str) -> Result<u64, String> {
    let n: u64 = val
        .parse()
        .map_err(|_| format!("{opt} requires an integer MiB count"))?;
    if n == 0 || n > 16384 {
        return Err(format!("{opt} must be between 1 and 16384"));
    }
    Ok(n * 1024 * 1024)
}

pub fn run_cli() -> ExitCode {
    install_signal_handlers();
    let args: Vec<String> = env::args().skip(1).collect();
    let mut opts = RecordOptions::default();
    let mut i = 0usize;
    while i < args.len() {
        let a = args[i].as_str();
        let next = |idx: &mut usize| -> Result<String, String> {
            if *idx + 1 >= args.len() {
                return Err(format!("missing value for {a}"));
            }
            *idx += 1;
            Ok(args[*idx].clone())
        };
        let step: Result<(), String> = match a {
            "-h" | "--help" => {
                print_help();
                return ExitCode::SUCCESS;
            }
            "--output" => next(&mut i).map(|v| opts.output = PathBuf::from(v)),
            "--domain" => next(&mut i).and_then(|v| {
                opts.domain_id = v.parse().map_err(|_| "invalid --domain".to_owned())?;
                Ok(())
            }),
            "--seconds" => next(&mut i).and_then(|v| {
                opts.seconds = v.parse().map_err(|_| "invalid --seconds".to_owned())?;
                Ok(())
            }),
            "--queue-mib" => next(&mut i).and_then(|v| {
                opts.queue_bytes = parse_mib(&v, "--queue-mib")? as usize;
                Ok(())
            }),
            "--chunk-mib" => next(&mut i).and_then(|v| {
                opts.chunk_bytes = parse_mib(&v, "--chunk-mib")?;
                Ok(())
            }),
            "--idl" => next(&mut i).map(|v| opts.idl_path = Some(PathBuf::from(v))),
            "--require-topic" => next(&mut i).map(|v| opts.required_topics.push(v)),
            "--inspection-task-id" => next(&mut i).map(|_| ()),
            "--segment-seconds" => next(&mut i).and_then(|v| {
                opts.segment_seconds = v
                    .parse::<f64>()
                    .ok()
                    .filter(|s| s.is_finite() && *s >= 1.0)
                    .ok_or("--segment-seconds must be at least 1")?;
                Ok(())
            }),
            "--retain-mib" => next(&mut i).and_then(|v| {
                let mib: u64 = v.parse().map_err(|_| "invalid --retain-mib".to_owned())?;
                opts.retain_bytes = mib * 1024 * 1024;
                Ok(())
            }),
            "--events" => next(&mut i).map(|v| opts.events_path = Some(PathBuf::from(v))),
            "--all" => {
                opts.wildcard_all = true;
                Ok(())
            }
            other if other.starts_with('-') => Err(format!("unknown option: {other}")),
            topic => {
                opts.topics.push(topic.to_owned());
                Ok(())
            }
        };
        if let Err(e) = step {
            eprintln!("lingtu_dds_recorder: {e}");
            return ExitCode::from(2);
        }
        i += 1;
    }

    opts.rotate_file = env::var("LINGTU_RECORDER_ROTATE_FILE")
        .ok()
        .filter(|s| !s.is_empty())
        .map(PathBuf::from);
    let stop = Arc::new(AtomicBool::new(false));
    let stop_watch = Arc::clone(&stop);
    let stop_file = env::var("LINGTU_RECORDER_STOP_FILE")
        .ok()
        .filter(|s| !s.is_empty())
        .map(PathBuf::from);
    let _watcher = thread::spawn(move || {
        while !stop_watch.load(Ordering::Relaxed) {
            if SIGNAL_STOP.load(Ordering::Relaxed) {
                stop_watch.store(true, Ordering::SeqCst);
                break;
            }
            if let Some(ref p) = stop_file {
                if p.exists() {
                    stop_watch.store(true, Ordering::SeqCst);
                    break;
                }
            }
            thread::sleep(Duration::from_millis(25));
        }
    });

    let res = record_session(&opts, Arc::clone(&stop));
    stop.store(true, Ordering::SeqCst);
    match res {
        Ok(summary) => {
            for (topic, count) in &summary.per_topic_counts {
                if *count > 0 || !opts.wildcard_all {
                    println!("{topic} samples={count}");
                }
            }
            println!(
                "output={} dropped={} queue_high_watermark_bytes={}",
                summary.output_path.display(),
                summary.dropped_messages,
                summary.queue_high_watermark_bytes
            );
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("lingtu_dds_recorder: {e}");
            ExitCode::from(2)
        }
    }
}

#[allow(dead_code)]
fn main() -> ExitCode {
    run_cli()
}
