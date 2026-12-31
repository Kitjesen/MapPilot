//! Unit and integration tests for pure-Rust `lingtu_camera_recorder`, `lingtu_camera_player`,
//! Linux POSIX SHM frame ring, and external FFmpeg segment encoder.

use std::fs::{self, File, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

use lingtu_recording_core_rs::camera_recording::{
    camera_index_path, camera_segment_index_json, read_camera_segment_index,
    record_camera_segments, resolve_camera_segment_path, verify_camera_segments, CameraFrame,
    CameraFrameSource, CameraRecordingOptions, CameraSegmentEncoder, CameraStreamDescription,
    CAMERA_MCAP_PROFILE,
};
use lingtu_recording_core_rs::mcap::{
    read_mcap_file, DurableFileSink, McapWriter, McapWriterOptions,
};
use lingtu_recording_core_rs::path_util::{RecError, RecResult};

static NONCE: AtomicU64 = AtomicU64::new(1);

struct TempDir {
    path: PathBuf,
}

impl TempDir {
    fn new(tag: &str) -> Self {
        let id = NONCE.fetch_add(1, Ordering::Relaxed);
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        let path = std::env::temp_dir().join(format!(
            "lingtu_cam_e2e_{tag}_{}_{id}_{nanos}",
            std::process::id()
        ));
        fs::create_dir_all(&path).expect("create temp dir");
        Self { path }
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

fn player_bin() -> PathBuf {
    PathBuf::from(env!("CARGO_BIN_EXE_lingtu_camera_player"))
}

fn recorder_bin() -> PathBuf {
    PathBuf::from(env!("CARGO_BIN_EXE_lingtu_camera_recorder"))
}

fn run_bin(bin: &Path, args: &[&str]) -> (i32, String, String) {
    let out = Command::new(bin)
        .args(args)
        .output()
        .unwrap_or_else(|e| panic!("spawn {}: {e}", bin.display()));
    (
        out.status.code().unwrap_or(-1),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

struct VecSource {
    frames: Vec<CameraFrame>,
    next: usize,
}

impl CameraFrameSource for VecSource {
    fn next_frame(&mut self) -> RecResult<Option<CameraFrame>> {
        if self.next >= self.frames.len() {
            return Ok(None);
        }
        let frame = self.frames[self.next].clone();
        self.next += 1;
        Ok(Some(frame))
    }
}

struct FileEncoder {
    codec: String,
    file: Option<File>,
}

impl FileEncoder {
    fn new(codec: &str) -> Self {
        Self {
            codec: codec.to_owned(),
            file: None,
        }
    }
}

impl CameraSegmentEncoder for FileEncoder {
    fn codec(&self) -> String {
        self.codec.clone()
    }
    fn container_extension(&self) -> String {
        ".mkv".to_owned()
    }
    fn begin(&mut self, temporary_path: &Path, _stream: &CameraStreamDescription) -> RecResult<()> {
        assert_eq!(
            temporary_path.extension().and_then(|e| e.to_str()),
            Some("tmp"),
            "encoder must receive a .tmp output path"
        );
        let file = File::create(temporary_path).map_err(|e| RecError::runtime(e.to_string()))?;
        self.file = Some(file);
        Ok(())
    }
    fn write(&mut self, frame: &CameraFrame) -> RecResult<()> {
        self.file
            .as_mut()
            .expect("encoder open")
            .write_all(&frame.payload)
            .map_err(|e| RecError::runtime(e.to_string()))
    }
    fn finish(&mut self) -> RecResult<()> {
        if let Some(mut f) = self.file.take() {
            f.flush().map_err(|e| RecError::runtime(e.to_string()))?;
        }
        Ok(())
    }
    fn abort(&mut self) {
        self.file = None;
    }
}

fn sample_frame(sequence: u64, timestamp_ns: u64, value: u8) -> CameraFrame {
    CameraFrame {
        sequence,
        timestamp_ns,
        width: 2,
        height: 1,
        stride: 6,
        encoding: "rgb8".to_owned(),
        frame_id: "camera_color_optical_frame".to_owned(),
        fx: 401.5,
        fy: 402.5,
        cx: 320.5,
        cy: 240.5,
        depth_scale: 0.001,
        dist_k1: 0.1,
        dist_k2: -0.2,
        dist_p1: 0.003,
        dist_p2: -0.004,
        dist_k3: 0.05,
        payload: vec![value; 6],
    }
}

#[test]
fn camera_player_help_succeeds() {
    let (code, stdout, stderr) = run_bin(&player_bin(), &["--help"]);
    assert_eq!(code, 0, "stderr={stderr}");
    assert!(stdout.contains("usage: lingtu_camera_player"));
    assert!(stdout.contains("--list"));
    assert!(stdout.contains("--verify"));
    assert!(stdout.contains("--extract-window"));
    assert!(stdout.contains("--json"));
    assert!(stdout.contains("--segment"));
}

#[test]
fn camera_recorder_help_succeeds() {
    let (code, stdout, stderr) = run_bin(&recorder_bin(), &["--help"]);
    assert_eq!(code, 0, "stderr={stderr}");
    assert!(stdout.contains("--output-dir"));
    assert!(stdout.contains("--stream"));
    assert!(stdout.contains("--color-shm"));
    assert!(stdout.contains("--depth-shm"));
    assert!(stdout.contains("--shm"));
    assert!(stdout.contains("--segment-seconds"));
    assert!(stdout.contains("--fps"));
    assert!(stdout.contains("--ffmpeg"));
    assert!(stdout.contains("--codec"));
    assert!(stdout.contains("--max-frames"));
    assert!(stdout.contains("ffv1"));
    assert!(stdout.to_ascii_lowercase().contains("generic software"));
}

#[test]
fn camera_segment_rotation_legacy_compat_and_player_cli() {
    let tmp = TempDir::new("player");
    let session = tmp.path.join("session");
    let mut source = VecSource {
        frames: vec![
            sample_frame(1, 100, 1),
            sample_frame(2, 150, 2),
            sample_frame(4, 300, 3),
        ],
        next: 0,
    };
    let mut encoder = FileEncoder::new("fake-h264");
    let options = CameraRecordingOptions {
        session_directory: session.clone(),
        camera_id: "color".to_owned(),
        segment_duration_ns: 100,
        nominal_fps: 30.0,
    };

    let written = record_camera_segments(&options, &mut source, &mut encoder).unwrap();
    assert_eq!(written.len(), 2);
    assert_eq!(written[0].frame_count, 2);
    assert_eq!(written[0].dropped_frames, 0);
    assert_eq!(written[0].frame_timestamps_ns, vec![100, 150]);
    assert_eq!(written[1].frame_count, 1);
    assert_eq!(written[1].dropped_frames, 1);
    assert!(!session.join("camera_color/000000.mkv.tmp").exists());

    let index = camera_index_path(&session, "color").unwrap();
    let index_str = index.to_str().unwrap();

    // Verify MCAP schema/channel structure directly.
    let parsed = read_mcap_file(&index).unwrap();
    assert_eq!(parsed.header.profile, CAMERA_MCAP_PROFILE);
    assert_eq!(parsed.messages.len(), 2);
    for msg in &parsed.messages {
        let ch = &parsed.channels[&msg.channel_id];
        let schema = &parsed.schemas[&ch.schema_id];
        assert_eq!(ch.topic, "/camera/color/segments");
        assert_eq!(ch.message_encoding, "json");
        assert_eq!(schema.encoding, "jsonschema");
    }

    // lingtu_camera_player --list
    let (code, stdout, stderr) = run_bin(&player_bin(), &[index_str, "--list"]);
    assert_eq!(code, 0, "stderr={stderr}");
    assert!(stdout.contains("segment=0 camera=color file=camera_color/000000.mkv"));
    assert!(stdout.contains("segment=1 camera=color file=camera_color/000001.mkv"));
    assert!(stdout.contains("frames=2 dropped=0"));
    assert!(stdout.contains("frames=1 dropped=1"));

    // lingtu_camera_player --json (compact) and --json --segment 0 (exact timestamps)
    let (code, stdout, stderr) = run_bin(&player_bin(), &[index_str, "--json"]);
    assert_eq!(code, 0, "stderr={stderr}");
    assert!(!stdout.contains("frame_timestamps_ns"));
    assert!(stdout.contains("frame_timestamp_index"));

    let (code, stdout, stderr) = run_bin(&player_bin(), &[index_str, "--json", "--segment", "0"]);
    assert_eq!(code, 0, "stderr={stderr}");
    assert!(stdout.contains("\"frame_timestamps_ns\":[\"100\",\"150\"]"));

    // lingtu_camera_player --verify
    let (code, stdout, stderr) = run_bin(&player_bin(), &[index_str, "--verify"]);
    assert_eq!(code, 0, "stderr={stderr}");
    assert_eq!(stdout.trim(), "verified=2");

    // lingtu_camera_player --extract-window
    let extract_dir = tmp.path.join("extract");
    let (code, stdout, stderr) = run_bin(
        &player_bin(),
        &[
            index_str,
            "--extract-window",
            "250",
            "350",
            "--output",
            extract_dir.to_str().unwrap(),
        ],
    );
    assert_eq!(code, 0, "stderr={stderr}");
    assert!(stdout.contains("extracted=1"));
    assert!(extract_dir.join("000001.mkv").is_file());
    assert!(!extract_dir.join("000000.mkv").exists());

    // Legacy camera MCAP index without nominal_fps / frame_timestamps_ns remains readable.
    let legacy_path = session.join("legacy_camera.mcap");
    {
        let sink = DurableFileSink::create(&legacy_path).unwrap();
        let mut writer = McapWriter::open(
            sink,
            McapWriterOptions::new(CAMERA_MCAP_PROFILE, "legacy-test", 64 * 1024),
        )
        .unwrap();
        let first_ch = parsed.channels.values().next().unwrap();
        let first_schema = &parsed.schemas[&first_ch.schema_id];
        let sid = writer.add_schema(
            &first_schema.name,
            &first_schema.encoding,
            first_schema.data.clone(),
        );
        let cid = writer.add_channel(
            sid,
            &first_ch.topic,
            &first_ch.message_encoding,
            first_ch.metadata.clone(),
        );
        for msg in &parsed.messages {
            let text = std::str::from_utf8(&msg.data).unwrap();
            let opt_idx = text
                .find(",\"nominal_fps\":")
                .expect("nominal_fps in current index");
            let legacy_json = format!("{}}}", &text[..opt_idx]);
            writer
                .write_message(
                    cid,
                    msg.sequence,
                    msg.log_time,
                    msg.publish_time,
                    legacy_json.as_bytes(),
                )
                .unwrap();
        }
        writer.close().unwrap();
    }
    let legacy_loaded = read_camera_segment_index(&legacy_path).unwrap();
    assert_eq!(legacy_loaded.len(), 2);
    assert_eq!(legacy_loaded[0].nominal_fps, 0.0);
    assert!(legacy_loaded[0].frame_timestamps_ns.is_empty());
    let legacy_json = camera_segment_index_json(&legacy_path, None).unwrap();
    assert!(legacy_json.contains("segment_cfr_estimate"));

    // Corrupted segment causes --verify to fail with exit code 3.
    let mut corrupt = OpenOptions::new()
        .append(true)
        .open(session.join(&written[1].relative_path))
        .unwrap();
    corrupt.write_all(b"x").unwrap();
    drop(corrupt);
    assert!(!verify_camera_segments(&index).unwrap().is_empty());
    let (code, _stdout, stderr) = run_bin(&player_bin(), &[index_str, "--verify"]);
    assert_eq!(code, 3);
    assert!(!stderr.is_empty());

    // Missing index with --json returns structured error JSON and exit code 2.
    let missing = tmp.path.join("does_not_exist.mcap");
    let (code, stdout, _stderr) =
        run_bin(&player_bin(), &[missing.to_str().unwrap(), "--json"]);
    assert_eq!(code, 2);
    assert!(stdout.contains("\"recording_camera_unreadable\""));
}

// NV12 camera segments record cleanly and pass lingtu_camera_player verification.
#[test]
fn nv12_recording_and_player_verify() {
    let tmp = TempDir::new("nv12_player");
    let session = tmp.path.join("session");
    let mk_nv12 = |seq: u64, ts: u64, val: u8| CameraFrame {
        sequence: seq,
        timestamp_ns: ts,
        width: 4,
        height: 2,
        stride: 4,
        encoding: "nv12".to_owned(),
        frame_id: "camera_link".to_owned(),
        fx: 401.5,
        fy: 402.5,
        cx: 320.5,
        cy: 240.5,
        depth_scale: 0.001,
        payload: vec![val; 12],
        ..CameraFrame::default()
    };
    let mut source = VecSource {
        frames: vec![mk_nv12(1, 100, 10), mk_nv12(2, 150, 20)],
        next: 0,
    };
    let mut encoder = FileEncoder::new("fake-h264");
    let options = CameraRecordingOptions {
        session_directory: session.clone(),
        camera_id: "color".to_owned(),
        segment_duration_ns: 1_000,
        nominal_fps: 30.0,
    };
    let written = record_camera_segments(&options, &mut source, &mut encoder).unwrap();
    assert_eq!(written.len(), 1);
    assert_eq!(written[0].source_encoding, "nv12");

    let index = camera_index_path(&session, "color").unwrap();
    let (code, stdout, stderr) = run_bin(&player_bin(), &[index.to_str().unwrap(), "--verify"]);
    assert_eq!(code, 0, "stderr={stderr}");
    assert_eq!(stdout.trim(), "verified=1");
}

// Lossless 16UC1 depth and color segments coexist in one session and pass player verification;
// recorder CLI rejects lossy codecs for --stream depth.
#[test]
fn depth_recording_and_player_verify() {
    let tmp = TempDir::new("depth_player");
    let session = tmp.path.join("session");
    let mk_depth = |seq: u64, ts: u64, mm: u16| {
        let [lo, hi] = mm.to_le_bytes();
        CameraFrame {
            sequence: seq,
            timestamp_ns: ts,
            width: 4,
            height: 2,
            stride: 8,
            encoding: "16UC1".to_owned(),
            frame_id: "camera_depth_optical_frame".to_owned(),
            fx: 382.5,
            fy: 382.5,
            cx: 320.0,
            cy: 240.0,
            depth_scale: 0.001,
            payload: vec![lo, hi, lo, hi, lo, hi, lo, hi, lo, hi, lo, hi, lo, hi, lo, hi],
            ..CameraFrame::default()
        }
    };

    record_camera_segments(
        &CameraRecordingOptions {
            session_directory: session.clone(),
            camera_id: "color".to_owned(),
            segment_duration_ns: 1_000,
            nominal_fps: 30.0,
        },
        &mut VecSource {
            frames: vec![sample_frame(1, 100, 7)],
            next: 0,
        },
        &mut FileEncoder::new("libx264"),
    )
    .unwrap();
    let depth_written = record_camera_segments(
        &CameraRecordingOptions {
            session_directory: session.clone(),
            camera_id: "camera_depth".to_owned(),
            segment_duration_ns: 1_000,
            nominal_fps: 30.0,
        },
        &mut VecSource {
            frames: vec![mk_depth(1, 100, 1000), mk_depth(2, 150, 1500)],
            next: 0,
        },
        &mut FileEncoder::new("ffv1"),
    )
    .unwrap();
    assert_eq!(depth_written[0].relative_path, "camera_depth/depth_000000.mkv");

    let color_idx = camera_index_path(&session, "color").unwrap();
    let depth_idx = camera_index_path(&session, "camera_depth").unwrap();
    for idx in [&color_idx, &depth_idx] {
        let (code, stdout, stderr) = run_bin(&player_bin(), &[idx.to_str().unwrap(), "--verify"]);
        assert_eq!(code, 0, "stderr={stderr}");
        assert_eq!(stdout.trim(), "verified=1");
    }

    let (code, stdout, stderr) = run_bin(&player_bin(), &[depth_idx.to_str().unwrap(), "--list"]);
    assert_eq!(code, 0, "stderr={stderr}");
    assert!(stdout.contains("camera=camera_depth file=camera_depth/depth_000000.mkv codec=ffv1"));

    // CLI rejects lossy libx264 for --stream depth with a clear validation error.
    let (code, _stdout, stderr) = run_bin(
        &recorder_bin(),
        &[
            "--output-dir",
            session.to_str().unwrap(),
            "--stream",
            "depth",
            "--codec",
            "libx264",
        ],
    );
    assert_eq!(code, 1);
    assert!(stderr.contains("lossless 16-bit codec"), "stderr={stderr}");
}

#[test]
fn camera_timestamp_regression_and_path_escape_rejected() {
    let tmp = TempDir::new("safety");
    let session = tmp.path.join("regression");
    let mut source = VecSource {
        frames: vec![sample_frame(1, 200, 1), sample_frame(2, 100, 2)],
        next: 0,
    };
    let mut encoder = FileEncoder::new("fake-h264");
    let options = CameraRecordingOptions {
        session_directory: session.clone(),
        camera_id: "color".to_owned(),
        segment_duration_ns: 1000,
        nominal_fps: 30.0,
    };
    assert!(record_camera_segments(&options, &mut source, &mut encoder).is_err());
    assert!(!camera_index_path(&session, "color").unwrap().exists());

    // Parent traversal must be rejected.
    let safe_dir = tmp.path.join("safe");
    fs::create_dir_all(&safe_dir).unwrap();
    let idx = safe_dir.join("camera_color.mcap");
    assert!(resolve_camera_segment_path(&idx, "../outside.mkv").is_err());

    #[cfg(unix)]
    {
        use std::os::unix::fs::symlink;
        let outside = tmp.path.join("outside");
        fs::create_dir_all(&outside).unwrap();
        symlink(&outside, safe_dir.join("linked-outside")).unwrap();
        assert!(resolve_camera_segment_path(&idx, "linked-outside/video.mkv").is_err());

        // Symlinked camera_color directory must be rejected before any write outside session.
        let sym_session = tmp.path.join("sym-session");
        let sym_outside = tmp.path.join("sym-outside");
        fs::create_dir_all(&sym_session).unwrap();
        fs::create_dir_all(&sym_outside).unwrap();
        symlink(&sym_outside, sym_session.join("camera_color")).unwrap();
        let mut sym_source = VecSource {
            frames: vec![sample_frame(1, 100, 1)],
            next: 0,
        };
        let mut sym_encoder = FileEncoder::new("fake-h264");
        let sym_options = CameraRecordingOptions {
            session_directory: sym_session,
            camera_id: "color".to_owned(),
            segment_duration_ns: 5_000_000_000,
            nominal_fps: 30.0,
        };
        assert!(record_camera_segments(&sym_options, &mut sym_source, &mut sym_encoder).is_err());
        assert_eq!(fs::read_dir(&sym_outside).unwrap().count(), 0);
    }
}

#[cfg(unix)]
mod unix_camera_tests {
    use super::*;
    use std::os::unix::fs::PermissionsExt;
    use std::thread;
    use std::time::Duration;

    use lingtu_recording_cli::camera_linux::{
        FfmpegSegmentEncoder, FfmpegSegmentEncoderOptions, PosixShmCameraFrameSource,
        PosixShmCameraSourceOptions, PosixShmFrameMetadata, PosixShmFrameWriter,
        PosixShmWriterConfig, STREAM_KIND_COLOR, STREAM_KIND_DEPTH,
    };

    fn unique_shm_name(suffix: &str) -> String {
        let id = NONCE.fetch_add(1, Ordering::Relaxed);
        format!("/lingtu_cam_rs_{}_{id}_{suffix}", std::process::id())
    }

    fn color_metadata() -> PosixShmFrameMetadata {
        PosixShmFrameMetadata {
            stream_kind: STREAM_KIND_COLOR,
            timestamp_ns: 123_456_789,
            width: 2,
            height: 2,
            stride: 6,
            encoding: "rgb8".to_owned(),
            frame_id: "camera_color_optical_frame".to_owned(),
            fx: 100.0,
            fy: 101.0,
            cx: 1.0,
            cy: 1.5,
            ..PosixShmFrameMetadata::default()
        }
    }

    fn write_fake_ffmpeg(dir: &Path) -> PathBuf {
        let script = dir.join("fake-ffmpeg.sh");
        let body = r#"#!/bin/sh
codec=""
framerate=""
pixfmt=""
has_ultrafast=0
has_zerolatency=0
last=""
prev=""
for arg in "$@"; do
  if [ "$prev" = "-c:v" ]; then codec="$arg"; fi
  if [ "$prev" = "-framerate" ]; then framerate="$arg"; fi
  if [ "$prev" = "-pixel_format" ]; then pixfmt="$arg"; fi
  if [ "$prev" = "-preset" ] && [ "$arg" = "ultrafast" ]; then has_ultrafast=1; fi
  if [ "$prev" = "-tune" ] && [ "$arg" = "zerolatency" ]; then has_zerolatency=1; fi
  prev="$arg"
  last="$arg"
done
if [ "$codec" = "intentional-failure" ]; then exit 17; fi
if [ "$codec" = "expect-dot-decimal" ] && [ "$framerate" != "29.5" ]; then exit 21; fi
if [ "$codec" = "expect-nv12" ] && [ "$pixfmt" != "nv12" ]; then exit 24; fi
if [ "$codec" = "ffv1" ] && [ "$pixfmt" != "gray16le" ]; then exit 25; fi
if [ "$codec" = "libx264" ] && { [ "$has_ultrafast" -ne 1 ] || [ "$has_zerolatency" -ne 1 ]; }; then exit 23; fi
if [ -z "$last" ]; then exit 18; fi
exec cat > "$last"
"#;
        fs::write(&script, body).expect("write fake ffmpeg");
        let mut perms = fs::metadata(&script).unwrap().permissions();
        perms.set_mode(0o755);
        fs::set_permissions(&script, perms).unwrap();
        script
    }

    // NV12 SHM frames read stride*(h+h/2) bytes and FFmpeg strips row padding with -pixel_format nv12.
    #[test]
    fn nv12_shm_and_ffmpeg_encoder() {
        let name = unique_shm_name("nv12");
        let mut writer = PosixShmFrameWriter::open(PosixShmWriterConfig {
            name: name.clone(),
            slot_count: 2,
            slot_capacity: 1024,
            unlink_on_destroy: true,
            ..PosixShmWriterConfig::default()
        })
        .unwrap();
        let meta = PosixShmFrameMetadata {
            stream_kind: STREAM_KIND_COLOR,
            timestamp_ns: 123_456_789,
            width: 4,
            height: 2,
            stride: 6,
            encoding: "nv12".to_owned(),
            frame_id: "camera_link".to_owned(),
            fx: 100.0,
            fy: 101.0,
            cx: 2.0,
            cy: 1.0,
            ..PosixShmFrameMetadata::default()
        };
        // 2 Y rows + 1 UV row, each 4 visible bytes + 2 padding bytes.
        let payload = vec![
            1, 2, 3, 4, 99, 99,
            5, 6, 7, 8, 99, 99,
            10, 20, 30, 40, 99, 99,
        ];
        writer.publish(&meta, &payload).unwrap();

        let mut source = PosixShmCameraFrameSource::open(PosixShmCameraSourceOptions {
            name,
            max_frames: 1,
            ..PosixShmCameraSourceOptions::default()
        })
        .unwrap();
        let frame = source.next_frame().unwrap().expect("NV12 SHM frame");
        assert_eq!(frame.encoding, "nv12");
        assert_eq!(frame.payload, payload);

        let tmp = TempDir::new("nv12_ffmpeg");
        let fake = write_fake_ffmpeg(&tmp.path);
        let out = tmp.path.join("nv12.mkv.tmp");
        let mut enc = FfmpegSegmentEncoder::new(FfmpegSegmentEncoderOptions {
            executable: fake.to_string_lossy().into_owned(),
            codec: "expect-nv12".to_owned(),
        })
        .unwrap();
        let stream = CameraStreamDescription {
            width: 4,
            height: 2,
            stride: 6,
            encoding: "nv12".to_owned(),
            frame_id: "camera_link".to_owned(),
            fx: 100.0,
            fy: 101.0,
            cx: 2.0,
            cy: 1.0,
            depth_scale: 0.001,
            dist_k1: 0.0,
            dist_k2: 0.0,
            dist_p1: 0.0,
            dist_p2: 0.0,
            dist_k3: 0.0,
            nominal_fps: 30.0,
        };
        enc.begin(&out, &stream).unwrap();
        enc.write(&frame).unwrap();
        enc.finish().unwrap();
        assert_eq!(
            fs::read(&out).unwrap(),
            vec![1, 2, 3, 4, 5, 6, 7, 8, 10, 20, 30, 40]
        );
    }

    // 16UC1 depth SHM frames strip even row padding and pass -pixel_format gray16le with ffv1.
    #[test]
    fn depth_shm_and_ffv1_encoder() {
        let name = unique_shm_name("depth16");
        let mut writer = PosixShmFrameWriter::open(PosixShmWriterConfig {
            name: name.clone(),
            slot_count: 2,
            slot_capacity: 1024,
            unlink_on_destroy: true,
            ..PosixShmWriterConfig::default()
        })
        .unwrap();
        let meta = PosixShmFrameMetadata {
            stream_kind: STREAM_KIND_DEPTH,
            timestamp_ns: 223_456_789,
            width: 3,
            height: 2,
            stride: 8,
            encoding: "16UC1".to_owned(),
            frame_id: "camera_depth_optical_frame".to_owned(),
            fx: 382.5,
            fy: 382.5,
            cx: 320.0,
            cy: 240.0,
            depth_scale: 0.001,
            ..PosixShmFrameMetadata::default()
        };
        // Two rows of 3 u16 pixels (6 visible bytes) + 2 bytes of padding per row.
        let payload = vec![
            1, 2, 3, 4, 5, 6, 99, 99,
            7, 8, 9, 10, 11, 12, 99, 99,
        ];
        writer.publish(&meta, &payload).unwrap();

        let mut source = PosixShmCameraFrameSource::open(PosixShmCameraSourceOptions {
            name,
            expected_stream_kind: STREAM_KIND_DEPTH,
            max_frames: 1,
            ..PosixShmCameraSourceOptions::default()
        })
        .unwrap();
        let frame = source.next_frame().unwrap().expect("16UC1 SHM frame");
        assert_eq!(frame.encoding, "16UC1");
        assert_eq!(frame.payload, payload);

        let tmp = TempDir::new("depth_ffmpeg");
        let fake = write_fake_ffmpeg(&tmp.path);
        let out = tmp.path.join("depth.mkv.tmp");
        let mut enc = FfmpegSegmentEncoder::new(FfmpegSegmentEncoderOptions {
            executable: fake.to_string_lossy().into_owned(),
            codec: "ffv1".to_owned(),
        })
        .unwrap();
        enc.verify_depth().unwrap();
        let stream = CameraStreamDescription {
            width: 3,
            height: 2,
            stride: 8,
            encoding: "16UC1".to_owned(),
            frame_id: "camera_depth_optical_frame".to_owned(),
            fx: 382.5,
            fy: 382.5,
            cx: 320.0,
            cy: 240.0,
            depth_scale: 0.001,
            dist_k1: 0.0,
            dist_k2: 0.0,
            dist_p1: 0.0,
            dist_p2: 0.0,
            dist_k3: 0.0,
            nominal_fps: 30.0,
        };
        enc.begin(&out, &stream).unwrap();
        enc.write(&frame).unwrap();
        enc.finish().unwrap();
        assert_eq!(
            fs::read(&out).unwrap(),
            vec![1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]
        );
    }

    #[test]
    fn shm_source_reads_and_deduplicates() {
        let name = unique_shm_name("valid");
        let mut writer = PosixShmFrameWriter::open(PosixShmWriterConfig {
            name: name.clone(),
            slot_count: 2,
            slot_capacity: 1024,
            unlink_on_destroy: true,
            ..PosixShmWriterConfig::default()
        })
        .unwrap();
        let payload: Vec<u8> = (1..=12).collect();
        writer.publish(&color_metadata(), &payload).unwrap();

        let mut source = PosixShmCameraFrameSource::open(PosixShmCameraSourceOptions {
            name,
            max_frames: 1,
            ..PosixShmCameraSourceOptions::default()
        })
        .unwrap();
        let frame = source
            .next_frame()
            .unwrap()
            .expect("SHM source must return first frame");
        assert_eq!(frame.sequence, 1);
        assert_eq!(frame.timestamp_ns, 123_456_789);
        assert_eq!((frame.width, frame.height, frame.stride), (2, 2, 6));
        assert_eq!(frame.encoding, "rgb8");
        assert_eq!(frame.frame_id, "camera_color_optical_frame");
        assert_eq!((frame.fx, frame.fy), (100.0, 101.0));
        assert_eq!(frame.payload, payload);
        assert!(
            source.next_frame().unwrap().is_none(),
            "max-frames limit must stop source"
        );
    }

    #[test]
    fn shm_source_drains_available_backlog_in_sequence_order() {
        let name = unique_shm_name("backlog");
        let mut writer = PosixShmFrameWriter::open(PosixShmWriterConfig {
            name: name.clone(),
            slot_count: 8,
            slot_capacity: 1024,
            unlink_on_destroy: true,
            ..PosixShmWriterConfig::default()
        })
        .unwrap();
        let payload = vec![0x2a; 12];
        let mut meta = color_metadata();
        writer.publish(&meta, &payload).unwrap();

        let mut source = PosixShmCameraFrameSource::open(PosixShmCameraSourceOptions {
            name,
            max_frames: 8,
            ..PosixShmCameraSourceOptions::default()
        })
        .unwrap();
        let first = source.next_frame().unwrap().unwrap();
        assert_eq!(first.sequence, 1);

        for _ in 2..=8 {
            meta.timestamp_ns += 1;
            writer.publish(&meta, &payload).unwrap();
        }
        for expected in 2..=8 {
            let frame = source
                .next_frame()
                .unwrap()
                .expect("backlog frame must be drained");
            assert_eq!(frame.sequence, expected);
        }
        assert!(source.next_frame().unwrap().is_none());
    }

    #[test]
    fn ffmpeg_encoder_argv_pipe_padding_errors_preflight_and_x264_preset() {
        let tmp = TempDir::new("ffmpeg");
        let fake = write_fake_ffmpeg(&tmp.path);
        let fake_str = fake.to_string_lossy().into_owned();

        // 1. Row padding stripping
        let padded_out = tmp.path.join("padded.mkv.tmp");
        let mut enc = FfmpegSegmentEncoder::new(FfmpegSegmentEncoderOptions {
            executable: fake_str.clone(),
            codec: "fake-codec".to_owned(),
        })
        .unwrap();
        let stream = CameraStreamDescription {
            width: 2,
            height: 2,
            stride: 8,
            encoding: "bgr8".to_owned(),
            frame_id: String::new(),
            fx: 0.0,
            fy: 0.0,
            cx: 0.0,
            cy: 0.0,
            depth_scale: 0.001,
            dist_k1: 0.0,
            dist_k2: 0.0,
            dist_p1: 0.0,
            dist_p2: 0.0,
            dist_k3: 0.0,
            nominal_fps: 30.0,
        };
        enc.begin(&padded_out, &stream).unwrap();
        let frame = CameraFrame {
            sequence: 1,
            timestamp_ns: 1,
            width: 2,
            height: 2,
            stride: 8,
            encoding: "bgr8".to_owned(),
            payload: vec![1, 2, 3, 4, 5, 6, 99, 99, 7, 8, 9, 10, 11, 12, 99, 99],
            ..CameraFrame::default()
        };
        enc.write(&frame).unwrap();
        enc.finish().unwrap();
        assert_eq!(
            fs::read(&padded_out).unwrap(),
            vec![1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]
        );

        // 2. Missing executable reports executing FFmpeg
        let mut missing_enc = FfmpegSegmentEncoder::new(FfmpegSegmentEncoderOptions {
            executable: "/definitely/missing/lingtu-ffmpeg".to_owned(),
            codec: "libx264".to_owned(),
        })
        .unwrap();
        let err = missing_enc
            .begin(&tmp.path.join("never.mkv.tmp"), &stream)
            .unwrap_err();
        assert!(
            err.message().contains("executing FFmpeg"),
            "unexpected error: {}",
            err.message()
        );

        // 3. Runtime failure reports exit code 17
        let mut fail_enc = FfmpegSegmentEncoder::new(FfmpegSegmentEncoderOptions {
            executable: fake_str.clone(),
            codec: "intentional-failure".to_owned(),
        })
        .unwrap();
        fail_enc
            .begin(&tmp.path.join("fail.mkv.tmp"), &stream)
            .unwrap();
        let err = fail_enc.finish().unwrap_err();
        assert!(
            err.message().contains("exit code 17"),
            "unexpected error: {}",
            err.message()
        );

        // 4. Odd yuv420p dimensions rejected
        let mut odd_stream = stream.clone();
        odd_stream.width = 3;
        odd_stream.stride = 9;
        let err = missing_enc
            .begin(&tmp.path.join("odd.mkv.tmp"), &odd_stream)
            .unwrap_err();
        assert!(err.message().contains("even frame dimensions"));

        // 5. Dot-decimal framerate (29.5)
        let mut dot_enc = FfmpegSegmentEncoder::new(FfmpegSegmentEncoderOptions {
            executable: fake_str.clone(),
            codec: "expect-dot-decimal".to_owned(),
        })
        .unwrap();
        let mut dot_stream = stream.clone();
        dot_stream.stride = 6;
        dot_stream.nominal_fps = 29.5;
        dot_enc
            .begin(&tmp.path.join("dot.mkv.tmp"), &dot_stream)
            .unwrap();
        dot_enc.finish().unwrap();

        // 6. Preflight verify() passes and fails closed
        let mut ok_preflight = FfmpegSegmentEncoder::new(FfmpegSegmentEncoderOptions {
            executable: fake_str.clone(),
            codec: "fake-codec".to_owned(),
        })
        .unwrap();
        ok_preflight.verify().unwrap();

        let mut bad_preflight = FfmpegSegmentEncoder::new(FfmpegSegmentEncoderOptions {
            executable: fake_str.clone(),
            codec: "intentional-failure".to_owned(),
        })
        .unwrap();
        let err = bad_preflight.verify().unwrap_err();
        assert!(err.message().contains("preflight failed"));

        // 7. libx264 passes -preset ultrafast -tune zerolatency
        let mut x264_enc = FfmpegSegmentEncoder::new(FfmpegSegmentEncoderOptions {
            executable: fake_str,
            codec: "libx264".to_owned(),
        })
        .unwrap();
        let x264_out = tmp.path.join("x264.mkv.tmp");
        let mut x264_stream = stream;
        x264_stream.stride = 6;
        x264_enc.begin(&x264_out, &x264_stream).unwrap();
        let x264_frame = CameraFrame {
            sequence: 1,
            timestamp_ns: 1,
            width: 2,
            height: 2,
            stride: 6,
            encoding: "bgr8".to_owned(),
            payload: vec![1u8; 12],
            ..CameraFrame::default()
        };
        x264_enc.write(&x264_frame).unwrap();
        x264_enc.finish().unwrap();
    }

    #[test]
    fn ffmpeg_segment_survives_recorder_process_group_stop() {
        let tmp = TempDir::new("pgroup");
        let fake = write_fake_ffmpeg(&tmp.path);
        let output_path = tmp.path.join("segment.mkv.tmp");

        let pid = unsafe { libc::fork() };
        assert!(pid >= 0, "fork failed");
        if pid == 0 {
            let ok = (|| -> bool {
                if unsafe { libc::setpgid(0, 0) } != 0 {
                    return false;
                }
                let mut encoder = match FfmpegSegmentEncoder::new(FfmpegSegmentEncoderOptions {
                    executable: fake.to_string_lossy().into_owned(),
                    codec: "fake-codec".to_owned(),
                }) {
                    Ok(e) => e,
                    Err(_) => return false,
                };
                let stream = CameraStreamDescription {
                    width: 2,
                    height: 2,
                    stride: 6,
                    encoding: "rgb8".to_owned(),
                    frame_id: String::new(),
                    fx: 0.0,
                    fy: 0.0,
                    cx: 0.0,
                    cy: 0.0,
                    depth_scale: 0.001,
                    dist_k1: 0.0,
                    dist_k2: 0.0,
                    dist_p1: 0.0,
                    dist_p2: 0.0,
                    dist_k3: 0.0,
                    nominal_fps: 30.0,
                };
                if encoder.begin(&output_path, &stream).is_err() {
                    return false;
                }
                unsafe {
                    let mut action: libc::sigaction = std::mem::zeroed();
                    action.sa_sigaction = libc::SIG_IGN;
                    libc::sigemptyset(&mut action.sa_mask);
                    if libc::sigaction(libc::SIGTERM, &action, std::ptr::null_mut()) != 0 {
                        return false;
                    }
                }
                let frame = CameraFrame {
                    sequence: 1,
                    timestamp_ns: 1,
                    width: 2,
                    height: 2,
                    stride: 6,
                    encoding: "rgb8".to_owned(),
                    payload: vec![7u8; 12],
                    ..CameraFrame::default()
                };
                if encoder.write(&frame).is_err() {
                    return false;
                }
                if unsafe { libc::kill(0, libc::SIGTERM) } != 0 {
                    return false;
                }
                thread::sleep(Duration::from_millis(50));
                if encoder.finish().is_err() {
                    return false;
                }
                fs::metadata(&output_path)
                    .map(|m| m.is_file() && m.len() == 12)
                    .unwrap_or(false)
            })();
            unsafe { libc::_exit(if ok { 0 } else { 1 }) };
        }

        let mut status: libc::c_int = 0;
        loop {
            let res = unsafe { libc::waitpid(pid, &mut status, 0) };
            if res >= 0 {
                break;
            }
            if std::io::Error::last_os_error().raw_os_error() != Some(libc::EINTR) {
                panic!("waitpid failed");
            }
        }
        assert!(
            libc::WIFEXITED(status) && libc::WEXITSTATUS(status) == 0,
            "FFmpeg segment did not survive recorder process-group SIGTERM"
        );
    }

    #[test]
    fn camera_recorder_cli_e2e_shm_rotation_and_drop_exit_code() {
        let tmp = TempDir::new("cli_e2e");
        let fake = write_fake_ffmpeg(&tmp.path);
        let shm_name = unique_shm_name("cli_clean");
        let mut writer = PosixShmFrameWriter::open(PosixShmWriterConfig {
            name: shm_name.clone(),
            slot_count: 8,
            slot_capacity: 1024,
            unlink_on_destroy: true,
            ..PosixShmWriterConfig::default()
        })
        .unwrap();

        let session_dir = tmp.path.join("clean_session");
        let rec_bin = recorder_bin();
        let fake_arg = fake.to_string_lossy().into_owned();
        let session_arg = session_dir.to_string_lossy().into_owned();
        let shm_arg = shm_name.clone();

        // Publish initial frame before starting recorder so it reads seq 1 immediately.
        let mut meta = color_metadata();
        meta.timestamp_ns = 1_000_000_000;
        let payload = vec![0x55u8; 12];
        writer.publish(&meta, &payload).unwrap();

        let rec_thread = thread::spawn(move || {
            run_bin(
                &rec_bin,
                &[
                    "--output-dir",
                    &session_arg,
                    "--color-shm",
                    &shm_arg,
                    "--segment-seconds",
                    "0.05",
                    "--fps",
                    "30",
                    "--ffmpeg",
                    &fake_arg,
                    "--codec",
                    "libx264",
                    "--max-frames",
                    "3",
                ],
            )
        });

        // Wait until recorder finishes preflight and reads frame 1 (creating 000000.mkv.tmp).
        let first_tmp = session_dir.join("camera_color").join("000000.mkv.tmp");
        let start = std::time::Instant::now();
        while !first_tmp.exists() {
            assert!(
                start.elapsed() < Duration::from_secs(10),
                "recorder did not open first segment tmp file in time"
            );
            thread::sleep(Duration::from_millis(10));
        }
        meta.timestamp_ns = 1_020_000_000;
        writer.publish(&meta, &payload).unwrap();
        meta.timestamp_ns = 1_100_000_000;
        writer.publish(&meta, &payload).unwrap();

        let (code, stdout, stderr) = rec_thread.join().expect("recorder thread");
        assert_eq!(code, 0, "stdout={stdout} stderr={stderr}");
        assert!(stdout.contains("Recorded 3 color frames in 2 MKV segment(s)"));

        let index = camera_index_path(&session_dir, "color").unwrap();
        let (pcode, pstdout, pstderr) =
            run_bin(&player_bin(), &[index.to_str().unwrap(), "--verify"]);
        assert_eq!(pcode, 0, "pstderr={pstderr}");
        assert_eq!(pstdout.trim(), "verified=2");

        // Dropped source frame scenario must return exit code 4.
        let drop_shm = unique_shm_name("cli_drop");
        let mut drop_writer = PosixShmFrameWriter::open(PosixShmWriterConfig {
            name: drop_shm.clone(),
            slot_count: 2,
            slot_capacity: 1024,
            unlink_on_destroy: true,
            ..PosixShmWriterConfig::default()
        })
        .unwrap();
        let mut dmeta = color_metadata();
        dmeta.timestamp_ns = 2_000_000_000;
        drop_writer.publish(&dmeta, &payload).unwrap();

        let drop_session = tmp.path.join("drop_session");
        let rec_bin2 = recorder_bin();
        let fake_arg2 = fake.to_string_lossy().into_owned();
        let drop_session_arg = drop_session.to_string_lossy().into_owned();
        let drop_shm_arg = drop_shm.clone();

        let rec_thread2 = thread::spawn(move || {
            run_bin(
                &rec_bin2,
                &[
                    "--output-dir",
                    &drop_session_arg,
                    "--color-shm",
                    &drop_shm_arg,
                    "--segment-seconds",
                    "5",
                    "--fps",
                    "30",
                    "--ffmpeg",
                    &fake_arg2,
                    "--codec",
                    "fake-codec",
                    "--max-frames",
                    "2",
                ],
            )
        });

        // Wait until recorder has consumed frame 1, then overwrite 2-slot ring in a tight burst.
        let drop_first_tmp = drop_session.join("camera_color").join("000000.mkv.tmp");
        let drop_start = std::time::Instant::now();
        while !drop_first_tmp.exists() {
            assert!(
                drop_start.elapsed() < Duration::from_secs(10),
                "drop recorder did not open first segment tmp file in time"
            );
            thread::sleep(Duration::from_millis(10));
        }
        for step in 1..=20u64 {
            dmeta.timestamp_ns = 2_000_000_000 + step * 1_000_000;
            drop_writer.publish(&dmeta, &payload).unwrap();
        }
        let (code, _stdout, stderr) = rec_thread2.join().expect("drop recorder thread");
        assert_eq!(code, 4, "expected drop exit code 4; stderr={stderr}");
        assert!(stderr.contains("dropped source frame(s); refusing a clean session result"));
    }

    #[test]
    fn software_ffmpeg_writes_a_decodable_mkv_if_available() {
        let probe = Command::new("ffmpeg").arg("-version").output();
        let Ok(out) = probe else {
            return;
        };
        if !out.status.success() {
            return;
        }
        let mut enc = FfmpegSegmentEncoder::new(FfmpegSegmentEncoderOptions::default()).unwrap();
        if enc.verify().is_err() {
            // System ffmpeg exists without libx264; do not fail on missing optional codec.
            return;
        }

        let tmp = TempDir::new("sw_ffmpeg");
        let output = tmp.path.join("software.mkv.tmp");
        let stream = CameraStreamDescription {
            width: 16,
            height: 16,
            stride: 16 * 3,
            encoding: "bgr8".to_owned(),
            frame_id: String::new(),
            fx: 0.0,
            fy: 0.0,
            cx: 0.0,
            cy: 0.0,
            depth_scale: 0.001,
            dist_k1: 0.0,
            dist_k2: 0.0,
            dist_p1: 0.0,
            dist_p2: 0.0,
            dist_k3: 0.0,
            nominal_fps: 30.0,
        };
        let payload: Vec<u8> = (0..(16 * 16 * 3)).map(|i| (i % 251) as u8).collect();
        let mk_frame = |seq: u64, ts: u64| CameraFrame {
            sequence: seq,
            timestamp_ns: ts,
            width: 16,
            height: 16,
            stride: 16 * 3,
            encoding: "bgr8".to_owned(),
            payload: payload.clone(),
            ..CameraFrame::default()
        };

        enc.begin(&output, &stream).unwrap();
        enc.write(&mk_frame(1, 1_000_000_000)).unwrap();
        enc.write(&mk_frame(2, 1_033_333_333)).unwrap();
        enc.finish().unwrap();

        let meta = fs::metadata(&output).unwrap();
        assert!(meta.is_file() && meta.len() > 0);

        let decode = Command::new("ffmpeg")
            .args([
                "-hide_banner",
                "-loglevel",
                "error",
                "-nostdin",
                "-i",
                output.to_str().unwrap(),
                "-frames:v",
                "1",
                "-f",
                "null",
                "-",
            ])
            .status()
            .expect("spawn ffmpeg decode");
        assert!(decode.success(), "software FFmpeg could not decode its MKV");
    }
}
