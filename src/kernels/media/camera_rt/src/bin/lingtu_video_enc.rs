//! Pure-Rust SHM -> NV12 -> H.264 -> Zenoh encoder daemon (`lingtu_video_enc`).

use std::env;
use std::fs::OpenOptions;
use std::io::{self, Write};
use std::process::ExitCode;
use std::thread;
use std::time::{Duration, Instant};

use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::BusSession;

use lingtu_camera_rt::encoder::{
    annexb_contains_idr, prepare_nv12_frame, H264AccessUnit, VideoEncoder,
};
use lingtu_camera_rt::shm::{unix_time_ns, ColorFrame, ColorReader};
use lingtu_camera_rt::signals::{install_stop_handlers, stop_requested};
use lingtu_camera_rt::video_enc::{
    metrics_event_json, parse_enc_args, stream_event_json, EncCliConfig, ENC_USAGE_TEXT,
};

struct MetricsSink {
    file: Option<std::fs::File>,
}

impl MetricsSink {
    fn open(path: &str) -> Result<Self, String> {
        if path.is_empty() {
            return Ok(Self { file: None });
        }
        let file = OpenOptions::new()
            .create(true)
            .append(true)
            .open(path)
            .map_err(|e| format!("cannot open metrics file: {path}: {e}"))?;
        Ok(Self { file: Some(file) })
    }

    fn emit(&mut self, line: &str) {
        if let Some(ref mut f) = self.file {
            let _ = writeln!(f, "{line}");
            let _ = f.flush();
        } else {
            let mut err = io::stderr().lock();
            let _ = writeln!(err, "{line}");
            let _ = err.flush();
        }
    }
}

fn run(opt: EncCliConfig) -> Result<(), String> {
    let mut metrics = MetricsSink::open(&opt.metrics_path)?;
    let mut reader = ColorReader::new(&opt.color_shm)?;
    let session = BusSession::open(opt.domain_id, None)?;
    let h264_pub = session.declare_typed_publisher::<msg::EncodedVideoFrame>(
        topics::CAMERA_H264.wire_key,
        topics::CAMERA_H264.qos,
    )?;
    let ctrl_sub = session.declare_typed_subscriber::<msg::VideoControlCommand>(
        topics::CAMERA_VIDEO_CONTROL.wire_key,
        topics::CAMERA_VIDEO_CONTROL.qos,
    )?;

    let mut backend: Option<VideoEncoder> = None;
    let mut generation: u64 = 0;
    let mut enc_w: u32 = 0;
    let mut enc_h: u32 = 0;
    let mut current_bitrate_kbps = opt.start_bitrate_kbps;
    let mut pending_idr = true;
    let mut had_subscriber = false;

    let mut encoded_frames: u64 = 0;
    let mut encoded_sequence: u64 = 0;
    let mut encoded_keyframes: u64 = 0;
    let mut encoded_bytes: u64 = 0;
    let mut dropped_stale: u64 = 0;
    let mut encode_failures: u32 = 0;

    let interval = Duration::from_nanos(1_000_000_000u64 / opt.fps as u64);
    // Poll at 85% of target period so capture-to-encoder jitter does not miss a shutter edge.
    let poll_pacing = Duration::from_nanos((interval.as_nanos() as u64 * 85) / 100);
    let max_age_ns = opt.max_age_ms as u64 * 1_000_000u64;
    let mut next_tick = Instant::now();
    let mut last_fresh = Instant::now();
    let mut next_metrics = Instant::now() + Duration::from_millis(opt.metrics_interval_ms as u64);

    let mut frame = ColorFrame::default();
    let mut packed_scratch = Vec::<u8>::new();
    let mut nv12_scratch = Vec::<u8>::new();
    let mut au = H264AccessUnit::default();

    eprintln!(
        "lingtu_video_enc: color_shm={} encoder={} fps={} bitrate_kbps={} domain={}",
        opt.color_shm, opt.encoder, opt.fps, current_bitrate_kbps, opt.domain_id
    );

    while !stop_requested() {
        while let Ok(Some((cmd, _recv_ns))) = ctrl_sub.take() {
            if cmd.force_keyframe {
                pending_idr = true;
            }
            if cmd.target_bitrate_kbps > 0 {
                let clamped = cmd
                    .target_bitrate_kbps
                    .clamp(opt.min_bitrate_kbps, opt.max_bitrate_kbps);
                if clamped != current_bitrate_kbps {
                    current_bitrate_kbps = clamped;
                    if let Some(ref mut enc) = backend {
                        enc.set_bitrate_kbps(current_bitrate_kbps);
                    }
                }
            }
        }

        let has_sub = opt.always_encode || h264_pub.has_matching_subscribers();
        if !has_sub {
            had_subscriber = false;
            thread::sleep(Duration::from_millis(20));
            last_fresh = Instant::now();
            continue;
        }
        if !had_subscriber {
            had_subscriber = true;
            pending_idr = true;
        }

        let now = Instant::now();
        if opt.idle_timeout_ms > 0
            && now.duration_since(last_fresh) >= Duration::from_millis(opt.idle_timeout_ms as u64)
        {
            return Err("lingtu_video_enc timed out waiting for fresh SHM frames".to_owned());
        }

        if now < next_tick {
            thread::sleep(Duration::from_millis(2));
            continue;
        }

        let read_start = Instant::now();
        let wall_ns = unix_time_ns();
        if !reader.read_latest(&mut frame, wall_ns, max_age_ns)? {
            thread::sleep(Duration::from_millis(2));
            continue;
        }
        last_fresh = Instant::now();

        let (nv12_slice, out_w, out_h, applied_rotate) =
            prepare_nv12_frame(&frame, opt.rotate_deg, &mut packed_scratch, &mut nv12_scratch)?;

        let need_reopen = backend.is_none()
            || frame.source_generation != generation
            || out_w != enc_w
            || out_h != enc_h;
        if need_reopen {
            if let Some(mut old) = backend.take() {
                old.close();
            }
            let enc = VideoEncoder::open_with_fallback(
                &opt.encoder,
                out_w,
                out_h,
                opt.fps,
                current_bitrate_kbps,
            )?;
            generation = frame.source_generation;
            enc_w = out_w;
            enc_h = out_h;
            encoded_sequence = 0;
            pending_idr = true;
            metrics.emit(&stream_event_json(
                generation,
                enc_w,
                enc_h,
                &frame.encoding,
                frame.upright() || applied_rotate != 0,
                enc.name(),
            ));
            backend = Some(enc);
        }

        let encode_wall_ns = unix_time_ns();
        if encode_wall_ns > frame.timestamp_ns && encode_wall_ns - frame.timestamp_ns > max_age_ns {
            dropped_stale += 1;
            next_tick = read_start + poll_pacing;
            continue;
        }

        let pts_us = frame.timestamp_ns / 1_000;
        let enc = backend.as_mut().expect("encoder opened above");
        au.annexb.clear();
        au.is_keyframe = false;
        if !enc.encode_nv12(nv12_slice, enc_w, enc_h, pts_us, pending_idr, &mut au)
            || au.annexb.is_empty()
        {
            encode_failures = encode_failures.saturating_add(1);
            if encode_failures >= 5 {
                eprintln!(
                    "lingtu_video_enc: reopening encoder after {} consecutive failures",
                    encode_failures
                );
                if let Some(mut old) = backend.take() {
                    old.close();
                }
                encode_failures = 0;
                pending_idr = true;
            }
            next_tick = read_start + poll_pacing;
            continue;
        }
        encode_failures = 0;
        if au.is_keyframe {
            pending_idr = false;
            encoded_keyframes += 1;
        } else if pending_idr && annexb_contains_idr(&au.annexb) {
            au.is_keyframe = true;
            pending_idr = false;
            encoded_keyframes += 1;
        }

        let payload_bytes = au.annexb.len() as u64;
        let encoder_name = enc.name().to_owned();
        encoded_sequence = encoded_sequence.saturating_add(1);
        let out_msg = msg::EncodedVideoFrame {
            header: msg::Header {
                stamp: msg::Time {
                    sec: (frame.timestamp_ns / 1_000_000_000) as i32,
                    nanosec: (frame.timestamp_ns % 1_000_000_000) as u32,
                },
                frame_id: if frame.frame_id.is_empty() {
                    "camera_color".to_owned()
                } else {
                    frame.frame_id.clone()
                },
            },
            codec: "h264".to_owned(),
            width: enc_w,
            height: enc_h,
            sequence: encoded_sequence,
            generation: frame.source_generation,
            pts_us,
            is_keyframe: au.is_keyframe,
            upright: frame.upright() || applied_rotate != 0,
            bitrate_kbps: current_bitrate_kbps,
            encoder: encoder_name.clone(),
            data: std::mem::take(&mut au.annexb),
        };
        encoded_bytes += payload_bytes;
        let _ = h264_pub.publish_with_timestamp(&out_msg, frame.timestamp_ns);
        encoded_frames += 1;

        if now >= next_metrics {
            metrics.emit(&metrics_event_json(
                generation,
                encoded_frames,
                encoded_keyframes,
                encoded_bytes,
                dropped_stale,
                current_bitrate_kbps,
                &encoder_name,
            ));
            next_metrics = now + Duration::from_millis(opt.metrics_interval_ms as u64);
        }

        next_tick = read_start + poll_pacing;
    }

    if let Some(mut enc) = backend.take() {
        enc.close();
    }
    metrics.emit("{\"event\":\"stopped\"}");
    Ok(())
}

fn main() -> ExitCode {
    install_stop_handlers();
    let args: Vec<String> = env::args().skip(1).collect();
    let opt = match parse_enc_args(&args, |name| env::var(name).ok()) {
        Ok(Some(opt)) => opt,
        Ok(None) => {
            print!("{ENC_USAGE_TEXT}");
            return ExitCode::SUCCESS;
        }
        Err(err) => {
            eprintln!("lingtu_video_enc stopped: {err}");
            return ExitCode::from(1);
        }
    };
    if let Err(err) = run(opt) {
        eprintln!("lingtu_video_enc stopped: {err}");
        return ExitCode::from(1);
    }
    ExitCode::SUCCESS
}
