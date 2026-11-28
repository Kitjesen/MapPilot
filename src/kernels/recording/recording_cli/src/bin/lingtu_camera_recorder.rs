//! Pure-Rust color-camera POSIX SHM recorder CLI (`lingtu_camera_recorder`).
//!
//! Replaces `src/native/recording/src/camera_recorder_main.cpp`.

use std::env;
use std::path::PathBuf;
use std::process::ExitCode;

#[cfg(unix)]
use std::sync::atomic::{AtomicBool, Ordering};
#[cfg(unix)]
use std::time::Duration;

#[cfg(unix)]
use lingtu_recording_cli::camera_linux::{
    FfmpegSegmentEncoder, FfmpegSegmentEncoderOptions, PosixShmCameraFrameSource,
    PosixShmCameraSourceOptions,
};
#[cfg(unix)]
use lingtu_recording_core_rs::camera_recording::{
    camera_index_path, record_camera_segments, CameraRecordingOptions,
};

#[cfg(unix)]
static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);

#[cfg(unix)]
extern "C" fn request_stop(_sig: libc::c_int) {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
}

#[cfg(unix)]
fn install_signal_handlers() -> Result<(), String> {
    unsafe {
        let mut action: libc::sigaction = std::mem::zeroed();
        action.sa_sigaction = request_stop as *const () as usize;
        libc::sigemptyset(&mut action.sa_mask);
        action.sa_flags = 0;
        if libc::sigaction(libc::SIGINT, &action, std::ptr::null_mut()) != 0
            || libc::sigaction(libc::SIGTERM, &action, std::ptr::null_mut()) != 0
        {
            return Err("failed to install signal handlers".to_owned());
        }
    }
    Ok(())
}

struct Options {
    output_directory: PathBuf,
    color_shm: String,
    segment_seconds: f64,
    fps: f64,
    ffmpeg: String,
    codec: String,
    max_frames: u64,
}

fn print_usage(program: &str) {
    println!(
        "\
Usage: {program} --output-dir DIR [options]

Record the native color-camera POSIX SHM ring as durable MKV segments
with an MCAP timeline index. No middleware graph is involved.

Options:
  --output-dir DIR       New or existing session directory (required)
  --color-shm NAME       POSIX SHM name (default: /lingtu_camera_color)
  --segment-seconds SEC  Segment duration (default: 5)
  --fps FPS              Raw input frame rate (default: 30)
  --ffmpeg PATH          FFmpeg executable (default: ffmpeg)
  --codec NAME           FFmpeg video codec (default: libx264, generic software)
  --max-frames N         Stop after N frames; 0 means unlimited
  -h, --help             Show this help

The default codec is the supported generic software path. Select another
FFmpeg codec only after validating it on the target image."
    );
}

fn parse_positive_f64(input: &str, option: &str) -> Result<f64, String> {
    let value: f64 = input
        .parse()
        .map_err(|_| format!("{option} requires a positive number"))?;
    if !value.is_finite() || value <= 0.0 {
        return Err(format!("{option} requires a positive number"));
    }
    Ok(value)
}

fn parse_u64(input: &str, option: &str) -> Result<u64, String> {
    input
        .parse::<u64>()
        .map_err(|_| format!("{option} requires an unsigned integer"))
}

fn parse_options(program: &str, args: &[String]) -> Result<Option<Options>, String> {
    let mut options = Options {
        output_directory: PathBuf::new(),
        color_shm: "/lingtu_camera_color".to_owned(),
        segment_seconds: 5.0,
        fps: 30.0,
        ffmpeg: "ffmpeg".to_owned(),
        codec: "libx264".to_owned(),
        max_frames: 0,
    };

    let mut index = 0usize;
    while index < args.len() {
        let argument = args[index].as_str();
        let require_value = |idx: &mut usize| -> Result<String, String> {
            *idx += 1;
            args.get(*idx)
                .cloned()
                .ok_or_else(|| format!("{argument} requires a value"))
        };
        match argument {
            "-h" | "--help" => {
                print_usage(program);
                return Ok(None);
            }
            "--output-dir" => options.output_directory = PathBuf::from(require_value(&mut index)?),
            "--color-shm" => options.color_shm = require_value(&mut index)?,
            "--segment-seconds" => {
                let raw = require_value(&mut index)?;
                options.segment_seconds = parse_positive_f64(&raw, argument)?;
            }
            "--fps" => {
                let raw = require_value(&mut index)?;
                options.fps = parse_positive_f64(&raw, argument)?;
            }
            "--ffmpeg" => options.ffmpeg = require_value(&mut index)?,
            "--codec" => options.codec = require_value(&mut index)?,
            "--max-frames" => {
                let raw = require_value(&mut index)?;
                options.max_frames = parse_u64(&raw, argument)?;
            }
            other => return Err(format!("unknown option: {other}")),
        }
        index += 1;
    }

    if options.output_directory.as_os_str().is_empty() {
        return Err("--output-dir is required".to_owned());
    }
    const NANOS_PER_SEC: f64 = 1_000_000_000.0;
    if options.segment_seconds > (u64::MAX as f64) / NANOS_PER_SEC {
        return Err("--segment-seconds is too large".to_owned());
    }
    Ok(Some(options))
}

#[cfg(unix)]
fn run(program: &str, args: &[String]) -> Result<ExitCode, String> {
    let Some(options) = parse_options(program, args)? else {
        return Ok(ExitCode::SUCCESS);
    };
    install_signal_handlers()?;

    let stop_file = env::var("LINGTU_RECORDER_STOP_FILE")
        .ok()
        .filter(|s| !s.is_empty())
        .map(PathBuf::from);
    let source_options = PosixShmCameraSourceOptions {
        name: options.color_shm,
        poll_interval: Duration::from_millis(2),
        max_frames: options.max_frames,
        stop_requested: Some(Box::new(move || {
            STOP_REQUESTED.load(Ordering::Relaxed)
                || stop_file.as_ref().map_or(false, |p| p.exists())
        })),
    };

    let mut encoder = FfmpegSegmentEncoder::new(FfmpegSegmentEncoderOptions {
        executable: options.ffmpeg,
        codec: options.codec,
    })
    .map_err(|e| e.message().to_owned())?;
    // Preflight the configured FFmpeg executable/codec before opening camera SHM.
    encoder.verify().map_err(|e| e.message().to_owned())?;

    let mut source =
        PosixShmCameraFrameSource::open(source_options).map_err(|e| e.message().to_owned())?;
    let recording_options = CameraRecordingOptions {
        session_directory: options.output_directory.clone(),
        camera_id: "color".to_owned(),
        segment_duration_ns: (options.segment_seconds * 1_000_000_000.0) as u64,
        nominal_fps: options.fps,
    };
    let segments = record_camera_segments(&recording_options, &mut source, &mut encoder)
        .map_err(|e| e.message().to_owned())?;

    let mut frames = 0u64;
    let mut dropped_frames = 0u64;
    for segment in &segments {
        frames += segment.frame_count;
        dropped_frames += segment.dropped_frames;
    }
    let index =
        camera_index_path(&options.output_directory, "color").map_err(|e| e.message().to_owned())?;
    println!(
        "Recorded {frames} color frames in {} MKV segment(s); index: \"{}\"",
        segments.len(),
        index.display()
    );
    if dropped_frames != 0 {
        eprintln!(
            "lingtu_camera_recorder: recorded {dropped_frames} dropped source frame(s); refusing a clean session result"
        );
        return Ok(ExitCode::from(4));
    }
    Ok(ExitCode::SUCCESS)
}

#[cfg(not(unix))]
fn run(program: &str, args: &[String]) -> Result<ExitCode, String> {
    let Some(options) = parse_options(program, args)? else {
        return Ok(ExitCode::SUCCESS);
    };
    let _ = (
        options.output_directory,
        options.color_shm,
        options.segment_seconds,
        options.fps,
        options.ffmpeg,
        options.codec,
        options.max_frames,
    );
    Err("native camera recorder requires Linux POSIX shared memory".to_owned())
}

pub fn run_cli() -> ExitCode {
    let mut raw_args = env::args();
    let program = raw_args
        .next()
        .unwrap_or_else(|| "lingtu_camera_recorder".to_owned());
    let args: Vec<String> = raw_args.collect();
    match run(&program, &args) {
        Ok(code) => code,
        Err(error) => {
            eprintln!("lingtu_camera_recorder: {error}");
            ExitCode::from(1)
        }
    }
}

#[allow(dead_code)]
fn main() -> ExitCode {
    run_cli()
}
