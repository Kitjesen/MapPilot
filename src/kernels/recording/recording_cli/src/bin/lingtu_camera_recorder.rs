//! Pure-Rust color and 16-bit depth camera POSIX SHM recorder CLI (`lingtu_camera_recorder`).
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
    PosixShmCameraSourceOptions, STREAM_KIND_COLOR, STREAM_KIND_DEPTH,
};
use lingtu_recording_core_rs::camera_recording::{
    camera_index_path, validate_depth_codec, DEFAULT_COLOR_CODEC, DEFAULT_COLOR_SHM,
    DEFAULT_DEPTH_CODEC, DEFAULT_DEPTH_SHM,
};
#[cfg(unix)]
use lingtu_recording_core_rs::camera_recording::{
    record_camera_segments, CameraRecordingOptions,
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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum StreamMode {
    Color,
    Depth,
}

#[derive(Clone, Debug, PartialEq)]
struct Options {
    output_directory: PathBuf,
    stream: StreamMode,
    shm: String,
    camera_id: String,
    index_path: PathBuf,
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

Record a native color or 16-bit depth camera POSIX SHM ring as durable MKV
segments with an MCAP timeline index. No middleware graph is involved.

Options:
  --output-dir DIR       New or existing session directory (required)
  --stream color|depth   Stream type to record (default: color)
  --color-shm NAME       Color POSIX SHM name (default: /lingtu_camera_color)
  --depth-shm NAME       Depth POSIX SHM name (default: /lingtu_camera_depth)
  --shm NAME             Override POSIX SHM name for the selected stream
  --segment-seconds SEC  Segment duration (default: 5)
  --fps FPS              Raw input frame rate (default: 30)
  --ffmpeg PATH          FFmpeg executable (default: ffmpeg)
  --codec NAME           FFmpeg video codec (default: libx264 for color, generic software; ffv1 for depth)
  --max-frames N         Stop after N frames; 0 means unlimited
  -h, --help             Show this help

The default color codec is the supported generic software path. Depth streams
require a lossless 16-bit codec (ffv1, png, rawvideo) so 16UC1/mono16 depth
values are never quantized."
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

fn parse_stream(input: &str) -> Result<StreamMode, String> {
    match input {
        "color" => Ok(StreamMode::Color),
        "depth" => Ok(StreamMode::Depth),
        _ => Err("--stream requires color or depth".to_owned()),
    }
}

fn parse_options(program: &str, args: &[String]) -> Result<Option<Options>, String> {
    let mut output_directory = PathBuf::new();
    let mut stream = StreamMode::Color;
    let mut color_shm: Option<String> = None;
    let mut depth_shm: Option<String> = None;
    let mut shm_override: Option<String> = None;
    let mut segment_seconds = 5.0;
    let mut fps = 30.0;
    let mut ffmpeg = "ffmpeg".to_owned();
    let mut explicit_codec: Option<String> = None;
    let mut max_frames = 0u64;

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
            "--output-dir" => output_directory = PathBuf::from(require_value(&mut index)?),
            "--stream" => stream = parse_stream(&require_value(&mut index)?)?,
            "--color-shm" => color_shm = Some(require_value(&mut index)?),
            "--depth-shm" => depth_shm = Some(require_value(&mut index)?),
            "--shm" => shm_override = Some(require_value(&mut index)?),
            "--segment-seconds" => {
                let raw = require_value(&mut index)?;
                segment_seconds = parse_positive_f64(&raw, argument)?;
            }
            "--fps" => {
                let raw = require_value(&mut index)?;
                fps = parse_positive_f64(&raw, argument)?;
            }
            "--ffmpeg" => ffmpeg = require_value(&mut index)?,
            "--codec" => explicit_codec = Some(require_value(&mut index)?),
            "--max-frames" => {
                let raw = require_value(&mut index)?;
                max_frames = parse_u64(&raw, argument)?;
            }
            other => return Err(format!("unknown option: {other}")),
        }
        index += 1;
    }

    if output_directory.as_os_str().is_empty() {
        return Err("--output-dir is required".to_owned());
    }
    const NANOS_PER_SEC: f64 = 1_000_000_000.0;
    if segment_seconds > (u64::MAX as f64) / NANOS_PER_SEC {
        return Err("--segment-seconds is too large".to_owned());
    }

    let (shm, codec, camera_id) = match stream {
        StreamMode::Color => {
            if depth_shm.is_some() {
                return Err("--depth-shm requires --stream depth".to_owned());
            }
            let shm = shm_override
                .or(color_shm)
                .unwrap_or_else(|| DEFAULT_COLOR_SHM.to_owned());
            let codec = explicit_codec.unwrap_or_else(|| DEFAULT_COLOR_CODEC.to_owned());
            (shm, codec, "color".to_owned())
        }
        StreamMode::Depth => {
            if color_shm.is_some() {
                return Err(
                    "--color-shm cannot be used with --stream depth; use --depth-shm or --shm"
                        .to_owned(),
                );
            }
            let shm = shm_override
                .or(depth_shm)
                .unwrap_or_else(|| DEFAULT_DEPTH_SHM.to_owned());
            let codec = explicit_codec.unwrap_or_else(|| DEFAULT_DEPTH_CODEC.to_owned());
            validate_depth_codec(&codec).map_err(|e| e.message().to_owned())?;
            (shm, codec, "camera_depth".to_owned())
        }
    };

    let index_path =
        camera_index_path(&output_directory, &camera_id).map_err(|e| e.message().to_owned())?;

    Ok(Some(Options {
        output_directory,
        stream,
        shm,
        camera_id,
        index_path,
        segment_seconds,
        fps,
        ffmpeg,
        codec,
        max_frames,
    }))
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
    let expected_stream_kind = match options.stream {
        StreamMode::Color => STREAM_KIND_COLOR,
        StreamMode::Depth => STREAM_KIND_DEPTH,
    };
    let source_options = PosixShmCameraSourceOptions {
        name: options.shm,
        expected_stream_kind,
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
    match options.stream {
        StreamMode::Color => encoder.verify(),
        StreamMode::Depth => encoder.verify_depth(),
    }
    .map_err(|e| e.message().to_owned())?;

    let mut source =
        PosixShmCameraFrameSource::open(source_options).map_err(|e| e.message().to_owned())?;
    let recording_options = CameraRecordingOptions {
        session_directory: options.output_directory.clone(),
        camera_id: options.camera_id.clone(),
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
    let stream_label = match options.stream {
        StreamMode::Color => "color",
        StreamMode::Depth => "depth",
    };
    println!(
        "Recorded {frames} {stream_label} frames in {} MKV segment(s); index: \"{}\"",
        segments.len(),
        options.index_path.display()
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
        options.stream,
        options.shm,
        options.camera_id,
        options.index_path,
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

#[cfg(test)]
mod tests {
    use super::*;

    fn to_args(slice: &[&str]) -> Vec<String> {
        slice.iter().map(|s| (*s).to_owned()).collect()
    }

    // Default color CLI invocation preserves existing SHM, codec, camera_id, and index naming.
    #[test]
    fn color_defaults_compatible() {
        let args = to_args(&["--output-dir", "/tmp/session"]);
        let opts = parse_options("lingtu_camera_recorder", &args)
            .unwrap()
            .expect("options");
        assert_eq!(opts.stream, StreamMode::Color);
        assert_eq!(opts.shm, "/lingtu_camera_color");
        assert_eq!(opts.codec, "libx264");
        assert_eq!(opts.camera_id, "color");
        assert_eq!(opts.index_path, PathBuf::from("/tmp/session/camera_color.mcap"));
    }

    // Depth stream defaults to lossless ffv1, /lingtu_camera_depth, and camera_depth.mcap,
    // and rejects lossy codecs like libx264 regardless of argument order.
    #[test]
    fn depth_defaults_and_codec_guard() {
        let args = to_args(&["--output-dir", "/tmp/session", "--stream", "depth"]);
        let opts = parse_options("lingtu_camera_recorder", &args)
            .unwrap()
            .expect("options");
        assert_eq!(opts.stream, StreamMode::Depth);
        assert_eq!(opts.shm, "/lingtu_camera_depth");
        assert_eq!(opts.codec, "ffv1");
        assert_eq!(opts.camera_id, "camera_depth");
        assert_eq!(opts.index_path, PathBuf::from("/tmp/session/camera_depth.mcap"));

        let custom = to_args(&[
            "--output-dir",
            "/tmp/session",
            "--stream",
            "depth",
            "--depth-shm",
            "/lingtu_cam_depth_v1",
            "--codec",
            "png",
        ]);
        let opts = parse_options("lingtu_camera_recorder", &custom)
            .unwrap()
            .expect("custom depth options");
        assert_eq!(opts.shm, "/lingtu_cam_depth_v1");
        assert_eq!(opts.codec, "png");

        let via_shm = to_args(&[
            "--output-dir",
            "/tmp/session",
            "--stream",
            "depth",
            "--shm",
            "/custom_depth",
        ]);
        let opts = parse_options("lingtu_camera_recorder", &via_shm)
            .unwrap()
            .expect("shm alias");
        assert_eq!(opts.shm, "/custom_depth");

        let lossy = to_args(&[
            "--output-dir",
            "/tmp/session",
            "--stream",
            "depth",
            "--codec",
            "libx264",
        ]);
        let err = parse_options("lingtu_camera_recorder", &lossy).unwrap_err();
        assert!(err.contains("lossless 16-bit codec"), "err={err}");
        assert!(err.contains("libx264"), "err={err}");

        let lossy_reordered = to_args(&[
            "--output-dir",
            "/tmp/session",
            "--codec",
            "libx264",
            "--stream",
            "depth",
        ]);
        assert!(parse_options("lingtu_camera_recorder", &lossy_reordered).is_err());

        let mismatched = to_args(&["--output-dir", "/tmp/session", "--depth-shm", "/d"]);
        assert!(parse_options("lingtu_camera_recorder", &mismatched).is_err());
    }
}
