//! Comprehensive pure-Rust unit tests including MCAP v0 binary framing/CRC/summary parity.

use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use crate::camera_recording::{
    camera_index_path, camera_segment_index_json, depth_frame_layout, extract_camera_window,
    ffmpeg_segment_args, frame_layout, parse_segment_json, read_camera_segment_index,
    record_camera_segments, resolve_camera_segment_path, segment_json, validate_depth_codec,
    verify_camera_segments, CameraFrame, CameraFrameSource, CameraRecordingOptions,
    CameraSegmentEncoder, CameraStreamDescription, CAMERA_MCAP_PROFILE,
};
use crate::crc32::{crc32_bytes, Crc32};
use crate::inspection_timeline::{
    verify_inspection_task_timeline, DriverControlFact, FinalOutputFact, InspectionTaskEventFact,
};
use crate::mcap::{
    read_mcap_bytes, read_mcap_file, McapMetadata, McapWriter, McapWriterOptions, VecSink,
    MCAP_MAGIC,
};
use crate::mcap_session::{read_text_file, ChannelDefinition, McapSessionWriter, MCAP_PROFILE};
use crate::path_util::{generic_string, lexically_normal, RecError, RecResult};
use crate::recording_catalog::{
    inspect_recording_catalog, read_recording_manifest, recording_state_is_active,
    recording_state_is_terminal,
};
use crate::recording_core::{
    dds_recording_plan, is_sensor_replay_topic, replay_offset_ns, validate_replay_domain,
    BoundedMessageQueue, RecordedMessage,
};
use crate::recording_manager::{
    format_manifest_json, recording_state_name, RecordingChildSpec, RecordingContext,
    RecordingManager, RecordingProcess, RecordingProcessFactory, RecordingProcessSnapshot,
    RecordingProcessSpec, RecordingSpec, RecordingState, RecordingStorageProbe,
};

static NONCE: AtomicU64 = AtomicU64::new(1);

struct TempDir {
    path: PathBuf,
}

impl TempDir {
    fn new(label: &str) -> Self {
        let id = NONCE.fetch_add(1, Ordering::Relaxed);
        let ts = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        let path = std::env::temp_dir().join(format!(
            "lingtu-rs-rec-{label}-{}-{id}-{ts}",
            std::process::id()
        ));
        fs::create_dir_all(&path).unwrap();
        Self { path }
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

#[test]
fn crc32_matches_ieee_test_vector() {
    assert_eq!(crc32_bytes(b"123456789"), 0xCBF4_3926);
    let mut streaming = Crc32::new();
    streaming.update(b"1234");
    streaming.update(b"56789");
    assert_eq!(streaming.finalize(), 0xCBF4_3926);
}

#[test]
fn mcap_binary_framing_chunks_crc_and_summary_parity() {
    let sink = VecSink::default();
    let opts = McapWriterOptions::new("lingtu.dds.v1", "lingtu-native-recorder/0.1", 128);
    let mut writer = McapWriter::open(sink, opts).unwrap();

    let s1 = writer.add_schema("lingtu.dds.Imu", "omgidl", b"struct Imu {};".to_vec());
    assert_eq!(s1, 1);

    let mut ch_meta = BTreeMap::new();
    ch_meta.insert("lingtu.canonical_topic".into(), "/imu/raw".into());
    ch_meta.insert("lingtu.format_version".into(), "1".into());
    let c1 = writer.add_channel(s1, "rt/imu/raw", "cdr", ch_meta.clone());
    assert_eq!(c1, 1);

    let mut sess_meta = BTreeMap::new();
    sess_meta.insert("format".into(), "native-dds-cdr".into());
    sess_meta.insert("profile".into(), "lingtu.dds.v1".into());
    writer
        .write_metadata(&McapMetadata {
            name: "lingtu.session".into(),
            metadata: sess_meta,
        })
        .unwrap();

    // Write enough messages to span multiple chunks.
    for seq in 1u32..=6 {
        let payload = vec![seq as u8; 48];
        writer
            .write_message(c1, seq, (seq as u64) * 1000, (seq as u64) * 900, &payload)
            .unwrap();
    }
    writer.close().unwrap();

    let bytes = writer.into_sink().bytes;
    assert_eq!(&bytes[..8], &MCAP_MAGIC);
    assert_eq!(&bytes[bytes.len() - 8..], &MCAP_MAGIC);

    let parsed = read_mcap_bytes(&bytes).unwrap();
    assert_eq!(parsed.header.profile, "lingtu.dds.v1");
    assert_eq!(parsed.header.library, "lingtu-native-recorder/0.1");
    assert_eq!(parsed.messages.len(), 6);
    assert_eq!(parsed.metadata.len(), 1);
    assert_eq!(parsed.metadata[0].name, "lingtu.session");
    assert_eq!(parsed.channels[&1].topic, "rt/imu/raw");
    assert_eq!(parsed.channels[&1].metadata, ch_meta);
    assert_eq!(parsed.schemas[&1].name, "lingtu.dds.Imu");
    assert!(parsed.chunk_indexes.len() >= 2);
    let stats = parsed.statistics.as_ref().unwrap();
    assert_eq!(stats.message_count, 6);
    assert_eq!(stats.schema_count, 1);
    assert_eq!(stats.channel_count, 1);
    assert_eq!(stats.metadata_count, 1);
    assert_eq!(stats.chunk_count as usize, parsed.chunk_indexes.len());
    assert_eq!(stats.message_start_time, 1000);
    assert_eq!(stats.message_end_time, 6000);
    assert_eq!(stats.channel_message_counts.get(&1), Some(&6));

    // Flipping a byte inside chunk payload must fail CRC verification.
    let mut corrupted = bytes.clone();
    let chunk_off = parsed.chunk_indexes[0].chunk_start_offset as usize;
    corrupted[chunk_off + 60] ^= 0xFF;
    assert!(read_mcap_bytes(&corrupted).is_err());

    // Flipping a byte in summary must fail footer summary CRC verification.
    let mut bad_summary = bytes.clone();
    let summary_start = parsed.footer.as_ref().unwrap().summary_start as usize;
    bad_summary[summary_start + 12] ^= 0x01;
    assert!(read_mcap_bytes(&bad_summary).is_err());
}

#[test]
fn bounded_queue_accounting_and_close() {
    assert!(BoundedMessageQueue::new(0).is_err());
    let q = BoundedMessageQueue::new(5).unwrap();
    let msg = |len: usize| RecordedMessage {
        wire_topic: "rt/imu/raw".into(),
        payload: vec![0x2a; len],
        ..RecordedMessage::default()
    };
    assert!(q.try_push(msg(4)));
    assert!(!q.try_push(msg(2)));
    assert_eq!(q.dropped_messages(), 1);
    assert_eq!(q.high_watermark_bytes(), 4);
    assert_eq!(q.queued_bytes(), 4);

    let first = q.pop().unwrap();
    assert_eq!(first.payload.len(), 4);
    assert!(q.try_push(msg(5)));
    assert_eq!(q.high_watermark_bytes(), 5);
    q.close();
    assert!(!q.try_push(msg(1)));
    assert_eq!(q.pop().unwrap().payload.len(), 5);
    assert!(q.pop().is_none());
    assert_eq!(q.dropped_messages(), 2);
}

#[test]
fn dds_plans_and_replay_safety() {
    let generic = dds_recording_plan("generic-sensors-v1", &[]).unwrap();
    assert!(generic.selected_topics.iter().any(|t| t == "/lidar/raw_frame"));
    for gnss_topic in ["/gnss/fix", "/gnss/odom", "/gnss/heading", "/gnss/status"] {
        assert!(generic.selected_topics.iter().any(|t| t == gnss_topic), "{gnss_topic}");
        assert!(!generic.required_topics.iter().any(|t| t == gnss_topic), "{gnss_topic}");
        assert!(is_sensor_replay_topic(gnss_topic), "{gnss_topic}");
    }
    assert_eq!(generic.required_topics, vec!["/imu/raw", "/lidar/raw_frame"]);

    let nav_debug = dds_recording_plan("nav-debug-v1", &[]).unwrap();
    for gnss_topic in ["/gnss/fix", "/gnss/odom", "/gnss/heading", "/gnss/status"] {
        assert!(nav_debug.selected_topics.iter().any(|t| t == gnss_topic), "{gnss_topic}");
    }

    let custom = dds_recording_plan(
        "generic-sensors-v1",
        &["/imu/raw".into(), "/robot/joint_states".into()],
    )
    .unwrap();
    assert_eq!(custom.required_topics, vec!["/imu/raw"]);

    let evidence =
        dds_recording_plan("inspection-evidence-v1", &["/nav/inspection/task/event".into()])
            .unwrap();
    assert!(evidence.required_topics.iter().any(|t| t == "/slam/odometry"));

    assert!(dds_recording_plan("unknown-preset", &[]).is_err());

    assert!(is_sensor_replay_topic("/imu/raw"));
    assert!(is_sensor_replay_topic("rt/slam/registered_cloud"));
    assert!(is_sensor_replay_topic("/camera/depth/image_raw"));
    assert!(is_sensor_replay_topic("rt/camera/depth"));
    assert!(is_sensor_replay_topic("/camera/color/camera_info"));
    assert!(is_sensor_replay_topic("rt/camera/info"));
    assert!(!is_sensor_replay_topic("/nav/cmd_vel"));
    assert!(!is_sensor_replay_topic("rt/driver/control_state"));
    assert!(!is_sensor_replay_topic("rt/camera/color"));
    assert!(validate_replay_domain(84, false).is_empty());
    assert!(!validate_replay_domain(0, false).is_empty());
    assert!(validate_replay_domain(0, true).is_empty());
    assert!(!validate_replay_domain(233, true).is_empty());
    assert_eq!(replay_offset_ns(100, 350, 2.0).unwrap(), 125);
    assert!(replay_offset_ns(100, 350, 0.0).is_err());
}

#[test]
fn mcap_session_commit_and_uncommitted_retention() {
    let tmp = TempDir::new("mcap-session");
    let final_path = tmp.path.join("sensors.mcap");
    let ch = ChannelDefinition {
        canonical_topic: "/imu/raw".into(),
        wire_topic: "rt/imu/raw".into(),
        idl_type: "lingtu.dds.Imu".into(),
        qos_profile: "sensor_stream".into(),
    };
    let idl = "module lingtu { module dds { struct Imu {}; }; };".to_string();

    {
        let mut writer =
            McapSessionWriter::open(final_path.clone(), idl.clone(), vec![ch.clone()], 1024)
                .unwrap();
        writer
            .write(&RecordedMessage {
                wire_topic: "rt/imu/raw".into(),
                log_time_ns: 1000,
                publish_time_ns: 900,
                sequence: 7,
                payload: vec![1, 2, 3, 4],
            })
            .unwrap();
        writer.commit().unwrap();
    }

    assert!(final_path.exists());
    assert!(!tmp.path.join("sensors.mcap.tmp").exists());
    let parsed = read_mcap_file(&final_path).unwrap();
    assert_eq!(parsed.header.profile, MCAP_PROFILE);
    assert_eq!(parsed.messages.len(), 1);
    assert_eq!(parsed.messages[0].sequence, 7);

    // Uncommitted writer retains valid `.tmp` MCAP.
    let uncomm = tmp.path.join("uncommitted.mcap");
    {
        let mut writer = McapSessionWriter::open(uncomm.clone(), idl, vec![ch], 1024).unwrap();
        writer
            .write(&RecordedMessage {
                wire_topic: "rt/imu/raw".into(),
                log_time_ns: 500,
                publish_time_ns: 0,
                sequence: 1,
                payload: vec![9, 9, 9, 9],
            })
            .unwrap();
    }
    assert!(!uncomm.exists());
    let uncomm_tmp = tmp.path.join("uncommitted.mcap.tmp");
    assert!(uncomm_tmp.exists());
    let retained = read_mcap_file(&uncomm_tmp).unwrap();
    assert_eq!(retained.messages.len(), 1);
    assert_eq!(retained.messages[0].publish_time, 500);

    let text_file = tmp.path.join("sample.txt");
    fs::write(&text_file, "hello").unwrap();
    assert_eq!(read_text_file(&text_file).unwrap(), "hello");
}

#[test]
fn inspection_timeline_verification_and_checkpoint_restart() {
    let make_event = |time: u64, seq: u64, kind: i32, state: i32, boot: &str, reason: &str, req: &str| {
        InspectionTaskEventFact {
            observed_time_ns: time,
            boot_id: boot.into(),
            event_sequence: seq,
            kind,
            task_id: "task-a".into(),
            request_id: req.into(),
            map_id: "map-a".into(),
            map_content_epoch: 5,
            route_id: "route-a".into(),
            route_revision: 4,
            state,
            point_count: 2,
            reason: reason.into(),
            ..InspectionTaskEventFact::default()
        }
    };

    let events = vec![
        make_event(100, 41, 1, 1, "nav-a", "", "start-req"),
        make_event(200, 42, 2, 3, "nav-a", "", "start-req"),
        make_event(300, 43, 2, 5, "nav-b", "restart_resume_required", "start-req"),
        make_event(400, 44, 2, 2, "nav-b", "resumed_replan_current_leg", "resume-req"),
        make_event(700, 45, 2, 7, "nav-b", "route_complete", "resume-req"),
    ];
    let outputs = vec![FinalOutputFact {
        observed_time_ns: 600,
        output_sequence: 7,
        producer_boot_id: "nav-b".into(),
        ..FinalOutputFact::default()
    }];
    let drivers = vec![DriverControlFact {
        observed_time_ns: 650,
        zero_output: true,
    }];

    let report = verify_inspection_task_timeline("task-a", &events, &outputs, &drivers);
    assert!(report.ok, "unexpected errors: {:?}", report.errors);
    assert_eq!(report.terminal_state, 7);
    assert_eq!(report.final_output_sequence, 7);
    assert_eq!(report.summary(), "inspection task timeline verified");

    // Reject missing driver confirmation.
    let bad = verify_inspection_task_timeline("task-a", &events, &outputs, &[]);
    assert!(!bad.ok);
    assert!(bad.summary().contains("driver"));
}

#[test]
fn recording_catalog_reads_selects_and_bounds() {
    assert!(recording_state_is_active("recording"));
    assert!(recording_state_is_terminal("completed"));
    assert!(!recording_state_is_active("completed"));

    let tmp = TempDir::new("catalog");
    let write_manifest = |dir: &Path, state: &str, pid: i64| {
        fs::create_dir_all(dir).unwrap();
        let json = format!(
            "{{\"version\":1,\"session_id\":\"{}\",\"state\":\"{}\",\"session_directory\":\"{}\",\"context\":{{}},\"manager_pid\":{},\"created_at_unix_ns\":1,\"started_at_unix_ns\":2,\"ended_at_unix_ns\":3,\"children\":[]}}\n",
            dir.file_name().unwrap().to_string_lossy(),
            state,
            generic_string(dir),
            pid
        );
        fs::write(dir.join("session.json"), json).unwrap();
    };

    let empty = inspect_recording_catalog(&tmp.path, 16, 100).unwrap();
    assert!(empty.selected.is_none());
    assert!(empty.disk_total_bytes > 0);

    let s1 = tmp.path.join("active-session");
    let s2 = tmp.path.join("done-session");
    write_manifest(&s1, "recording", 1001);
    write_manifest(&s2, "completed", 1002);
    let snap = read_recording_manifest(&s1).unwrap();
    assert_eq!(snap.session_id, "active-session");

    let catalog = inspect_recording_catalog(&tmp.path, 16, 100).unwrap();
    assert_eq!(catalog.sessions.len(), 2);
    assert_eq!(catalog.selected.as_ref().unwrap().session_id, "active-session");

    // Multiple active sessions fail closed.
    write_manifest(&tmp.path.join("active-two"), "stopping", 1003);
    let err = inspect_recording_catalog(&tmp.path, 16, 100).unwrap_err();
    assert_eq!(err.catalog_code(), Some("multiple_recordings_active"));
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
        let f = self.frames[self.next].clone();
        self.next += 1;
        Ok(Some(f))
    }
}

struct DummyEncoder {
    codec: String,
    file: Option<File>,
}

impl DummyEncoder {
    fn new(codec: &str) -> Self {
        Self {
            codec: codec.to_owned(),
            file: None,
        }
    }
}

impl CameraSegmentEncoder for DummyEncoder {
    fn codec(&self) -> String {
        self.codec.clone()
    }
    fn container_extension(&self) -> String {
        ".mkv".into()
    }
    fn begin(&mut self, temporary_path: &Path, _stream: &CameraStreamDescription) -> RecResult<()> {
        let f = File::create(temporary_path).map_err(|e| RecError::runtime(e.to_string()))?;
        self.file = Some(f);
        Ok(())
    }
    fn write(&mut self, frame: &CameraFrame) -> RecResult<()> {
        self.file
            .as_mut()
            .unwrap()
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

#[test]
fn camera_recording_round_trip_verify_and_extract() {
    let tmp = TempDir::new("camera");
    let make_frame = |seq: u64, ts: u64, val: u8| CameraFrame {
        sequence: seq,
        timestamp_ns: ts,
        width: 2,
        height: 1,
        stride: 6,
        encoding: "rgb8".into(),
        frame_id: "camera_color_optical_frame".into(),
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
        payload: vec![val; 6],
    };

    let mut source = VecSource {
        frames: vec![
            make_frame(1, 100, 1),
            make_frame(2, 150, 2),
            make_frame(4, 300, 3),
        ],
        next: 0,
    };
    let mut encoder = DummyEncoder::new("fake-h264");
    let options = CameraRecordingOptions {
        session_directory: tmp.path.clone(),
        camera_id: "color".into(),
        segment_duration_ns: 100,
        nominal_fps: 30.0,
    };

    let written = record_camera_segments(&options, &mut source, &mut encoder).unwrap();
    assert_eq!(written.len(), 2);
    assert_eq!(written[0].frame_timestamps_ns, vec![100, 150]);
    assert_eq!(written[1].dropped_frames, 1);

    let index = camera_index_path(&tmp.path, "color").unwrap();
    let parsed_mcap = read_mcap_file(&index).unwrap();
    assert_eq!(parsed_mcap.header.profile, CAMERA_MCAP_PROFILE);

    let loaded = read_camera_segment_index(&index).unwrap();
    assert_eq!(loaded, written);

    let round_trip_json = segment_json(&written[0], false).unwrap();
    assert_eq!(parse_segment_json(&round_trip_json).unwrap(), written[0]);

    let compact = camera_segment_index_json(&index, None).unwrap();
    assert!(!compact.contains("frame_timestamps_ns"));
    assert!(compact.contains("frame_timestamp_index"));

    let detailed = camera_segment_index_json(&index, Some(0)).unwrap();
    assert!(detailed.contains("\"frame_timestamps_ns\":[\"100\",\"150\"]"));

    assert!(verify_camera_segments(&index).unwrap().is_empty());

    let extract_dir = tmp.path.join("extracted");
    let extracted = extract_camera_window(&index, &extract_dir, 250, 350).unwrap();
    assert_eq!(extracted.len(), 1);
    assert!(resolve_camera_segment_path(&index, "../escape.mkv").is_err());
}

// NV12 camera frames validate stride*(h+h/2) geometry and round-trip through MCAP segment indexes.
#[test]
fn nv12_recording_round_trip() {
    let tmp = TempDir::new("camera_nv12");
    // 4x2 NV12 with stride=6 -> 6 * (2 + 1) = 18 bytes.
    let make_nv12 = |seq: u64, ts: u64, val: u8| CameraFrame {
        sequence: seq,
        timestamp_ns: ts,
        width: 4,
        height: 2,
        stride: 6,
        encoding: "nv12".into(),
        frame_id: "camera_link".into(),
        fx: 401.5,
        fy: 402.5,
        cx: 320.5,
        cy: 240.5,
        depth_scale: 0.001,
        payload: vec![val; 18],
        ..CameraFrame::default()
    };

    let mut source = VecSource {
        frames: vec![make_nv12(1, 100, 1), make_nv12(2, 150, 2)],
        next: 0,
    };
    let mut encoder = DummyEncoder::new("fake-h264");
    let options = CameraRecordingOptions {
        session_directory: tmp.path.clone(),
        camera_id: "color".into(),
        segment_duration_ns: 1_000,
        nominal_fps: 30.0,
    };

    let written = record_camera_segments(&options, &mut source, &mut encoder).unwrap();
    assert_eq!(written.len(), 1);
    assert_eq!(written[0].source_encoding, "nv12");

    let index = camera_index_path(&tmp.path, "color").unwrap();
    let loaded = read_camera_segment_index(&index).unwrap();
    assert_eq!(loaded, written);
    assert!(verify_camera_segments(&index).unwrap().is_empty());

    // Wrong NV12 payload size (missing UV plane) and odd dimensions must fail.
    let mut bad_payload = make_nv12(1, 100, 1);
    bad_payload.payload.truncate(12);
    let mut bad_src = VecSource {
        frames: vec![bad_payload],
        next: 0,
    };
    let bad_dir = TempDir::new("camera_nv12_bad");
    let bad_opts = CameraRecordingOptions {
        session_directory: bad_dir.path.clone(),
        ..options.clone()
    };
    assert!(record_camera_segments(&bad_opts, &mut bad_src, &mut DummyEncoder::new("fake-h264")).is_err());

    let mut odd_nv12 = make_nv12(1, 100, 1);
    odd_nv12.height = 3;
    odd_nv12.payload = vec![1; 6 * 4];
    let mut odd_src = VecSource {
        frames: vec![odd_nv12],
        next: 0,
    };
    let odd_dir = TempDir::new("camera_nv12_odd");
    let odd_opts = CameraRecordingOptions {
        session_directory: odd_dir.path.clone(),
        ..options
    };
    assert!(record_camera_segments(&odd_opts, &mut odd_src, &mut DummyEncoder::new("fake-h264")).is_err());
}

// 16UC1 and mono16 depth layouts enforce width*2 bytes/row, even stride padding, and odd-byte rejection.
#[test]
fn depth_layout_and_odd_stride() {
    for enc in ["16UC1", "mono16"] {
        let packed = depth_frame_layout(enc, 640, 480, 1280).unwrap();
        assert_eq!(packed.pixel_format, "gray16le");
        assert_eq!(packed.visible_row_bytes, 1280);
        assert_eq!(packed.row_count, 480);
        assert_eq!(packed.expected_payload_bytes, 640 * 2 * 480);
        assert!(packed.is_depth);
        assert_eq!(frame_layout(enc, 640, 480, 1280), Some(packed));

        // Padded even stride is accepted and preserves visible width*2 bytes/row.
        let padded = depth_frame_layout(enc, 4, 3, 12).unwrap();
        assert_eq!(padded.visible_row_bytes, 8);
        assert_eq!(padded.row_count, 3);
        assert_eq!(padded.expected_payload_bytes, 36);

        // Odd pixel dimensions are valid in gray16le when byte stride is even and >= width*2.
        let odd_dims = depth_frame_layout(enc, 3, 3, 6).unwrap();
        assert_eq!(odd_dims.expected_payload_bytes, 18);

        // Odd byte stride, undersized stride, and zero dimensions are rejected.
        assert!(depth_frame_layout(enc, 4, 2, 9).is_none());
        assert!(depth_frame_layout(enc, 4, 2, 7).is_none());
        assert!(depth_frame_layout(enc, 4, 2, 6).is_none());
        assert!(depth_frame_layout(enc, 0, 2, 8).is_none());
        assert!(depth_frame_layout(enc, 4, 0, 8).is_none());
    }

    // Existing color encodings remain unchanged and are rejected by depth_frame_layout.
    assert!(depth_frame_layout("bgr8", 4, 2, 12).is_none());
    let bgr = frame_layout("bgr8", 4, 2, 12).unwrap();
    assert_eq!((bgr.pixel_format, bgr.expected_payload_bytes, bgr.is_depth), ("bgr24", 24, false));
    let nv12 = frame_layout("nv12", 4, 2, 4).unwrap();
    assert_eq!((nv12.pixel_format, nv12.expected_payload_bytes, nv12.is_depth), ("nv12", 12, false));
}

// FFmpeg args use lossless ffv1 + gray16le for 16-bit depth and reject lossy codecs like libx264.
#[test]
fn depth_ffmpeg_args_and_lossy_guard() {
    assert!(validate_depth_codec("ffv1").is_ok());
    assert!(validate_depth_codec("png").is_ok());
    assert!(validate_depth_codec("rawvideo").is_ok());
    assert!(validate_depth_codec("libx264").is_err());
    assert!(validate_depth_codec("libx265").is_err());

    let depth_stream = CameraStreamDescription {
        width: 640,
        height: 480,
        stride: 1280,
        encoding: "16UC1".into(),
        frame_id: "camera_depth_optical_frame".into(),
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
    let args = ffmpeg_segment_args("ffv1", &depth_stream, Path::new("depth.mkv.tmp")).unwrap();
    let has_pair = |k: &str, v: &str| args.windows(2).any(|w| w[0] == k && w[1] == v);
    assert!(has_pair("-pixel_format", "gray16le"), "args={args:?}");
    assert!(has_pair("-c:v", "ffv1"), "args={args:?}");
    assert!(has_pair("-level", "3"), "args={args:?}");
    assert!(has_pair("-g", "1"), "args={args:?}");
    assert!(has_pair("-pix_fmt", "gray16le"), "args={args:?}");
    assert!(has_pair("-f", "matroska"), "args={args:?}");
    assert!(!args.iter().any(|a| a == "yuv420p"));

    assert!(ffmpeg_segment_args("libx264", &depth_stream, Path::new("depth.mkv.tmp")).is_err());

    let mut color_stream = depth_stream;
    color_stream.encoding = "bgr8".into();
    color_stream.stride = 640 * 3;
    let cargs = ffmpeg_segment_args("libx264", &color_stream, Path::new("color.mkv.tmp")).unwrap();
    let chas = |k: &str, v: &str| cargs.windows(2).any(|w| w[0] == k && w[1] == v);
    assert!(chas("-pixel_format", "bgr24"));
    assert!(chas("-c:v", "libx264"));
    assert!(chas("-preset", "ultrafast"));
    assert!(chas("-tune", "zerolatency"));
    assert!(chas("-pix_fmt", "yuv420p"));
}

// Color and depth streams coexist in one session without colliding filenames and preserve intrinsics.
#[test]
fn coexisting_color_and_depth_segments() {
    let tmp = TempDir::new("color_and_depth");
    let color_frame = CameraFrame {
        sequence: 1,
        timestamp_ns: 1_000,
        width: 4,
        height: 2,
        stride: 12,
        encoding: "bgr8".into(),
        frame_id: "camera_color_optical_frame".into(),
        fx: 601.5,
        fy: 602.5,
        cx: 320.0,
        cy: 240.0,
        depth_scale: 0.001,
        dist_k1: 0.01,
        dist_k2: -0.02,
        dist_p1: 0.001,
        dist_p2: -0.001,
        dist_k3: 0.005,
        payload: vec![42u8; 24],
    };
    // 4x2 16UC1 with 2 bytes of row padding (stride = 10 -> 20 bytes total).
    let depth_frame = CameraFrame {
        sequence: 1,
        timestamp_ns: 1_000,
        width: 4,
        height: 2,
        stride: 10,
        encoding: "16UC1".into(),
        frame_id: "camera_depth_optical_frame".into(),
        fx: 382.25,
        fy: 382.75,
        cx: 319.5,
        cy: 239.5,
        depth_scale: 0.001,
        dist_k1: -0.05,
        dist_k2: 0.03,
        dist_p1: 0.002,
        dist_p2: -0.003,
        dist_k3: 0.007,
        payload: vec![0xE8, 0x03, 0xD0, 0x07, 0xB8, 0x0B, 0xA0, 0x0F, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 0, 0],
    };

    let color_opts = CameraRecordingOptions {
        session_directory: tmp.path.clone(),
        camera_id: "color".into(),
        segment_duration_ns: 5_000_000_000,
        nominal_fps: 30.0,
    };
    let depth_opts = CameraRecordingOptions {
        session_directory: tmp.path.clone(),
        camera_id: "camera_depth".into(),
        segment_duration_ns: 5_000_000_000,
        nominal_fps: 30.0,
    };

    let color_segs = record_camera_segments(
        &color_opts,
        &mut VecSource { frames: vec![color_frame], next: 0 },
        &mut DummyEncoder::new("libx264"),
    )
    .unwrap();
    let depth_segs = record_camera_segments(
        &depth_opts,
        &mut VecSource { frames: vec![depth_frame.clone()], next: 0 },
        &mut DummyEncoder::new("ffv1"),
    )
    .unwrap();

    assert_eq!(color_segs[0].relative_path, "camera_color/000000.mkv");
    assert_eq!(depth_segs[0].relative_path, "camera_depth/depth_000000.mkv");
    assert_eq!(depth_segs[0].camera_id, "camera_depth");
    assert_eq!(depth_segs[0].source_encoding, "16UC1");
    assert_eq!(depth_segs[0].codec, "ffv1");
    assert_eq!(depth_segs[0].depth_scale, 0.001);
    assert_eq!((depth_segs[0].fx, depth_segs[0].fy, depth_segs[0].cx, depth_segs[0].cy), (382.25, 382.75, 319.5, 239.5));
    assert_eq!((depth_segs[0].dist_k1, depth_segs[0].dist_k2, depth_segs[0].dist_p1, depth_segs[0].dist_p2, depth_segs[0].dist_k3), (-0.05, 0.03, 0.002, -0.003, 0.007));

    let color_idx = camera_index_path(&tmp.path, "color").unwrap();
    let depth_idx = camera_index_path(&tmp.path, "camera_depth").unwrap();
    assert_eq!(color_idx, tmp.path.join("camera_color.mcap"));
    assert_eq!(depth_idx, tmp.path.join("camera_depth.mcap"));
    assert_eq!(camera_index_path(&tmp.path, "depth").unwrap(), depth_idx);

    assert_eq!(read_camera_segment_index(&color_idx).unwrap(), color_segs);
    assert_eq!(read_camera_segment_index(&depth_idx).unwrap(), depth_segs);
    assert!(verify_camera_segments(&color_idx).unwrap().is_empty());
    assert!(verify_camera_segments(&depth_idx).unwrap().is_empty());

    // Extracting both color and depth into one directory must not collide on filenames.
    let extract_dir = tmp.path.join("extracted");
    let c_ext = extract_camera_window(&color_idx, &extract_dir, 500, 1_500).unwrap();
    let d_ext = extract_camera_window(&depth_idx, &extract_dir, 500, 1_500).unwrap();
    assert_eq!(c_ext, vec![extract_dir.join("000000.mkv")]);
    assert_eq!(d_ext, vec![extract_dir.join("depth_000000.mkv")]);

    // Lossy codec must be refused for 16UC1 depth frames.
    let lossy_dir = TempDir::new("depth_lossy_reject");
    let lossy_opts = CameraRecordingOptions {
        session_directory: lossy_dir.path.clone(),
        camera_id: "camera_depth".into(),
        segment_duration_ns: 5_000_000_000,
        nominal_fps: 30.0,
    };
    assert!(record_camera_segments(
        &lossy_opts,
        &mut VecSource { frames: vec![depth_frame.clone()], next: 0 },
        &mut DummyEncoder::new("libx264"),
    )
    .is_err());

    // Odd-byte depth payload length must be rejected.
    let odd_dir = TempDir::new("depth_odd_payload");
    let mut odd_frame = depth_frame;
    odd_frame.payload.pop();
    let odd_opts = CameraRecordingOptions {
        session_directory: odd_dir.path.clone(),
        ..lossy_opts
    };
    assert!(record_camera_segments(
        &odd_opts,
        &mut VecSource { frames: vec![odd_frame], next: 0 },
        &mut DummyEncoder::new("ffv1"),
    )
    .is_err());
}

struct FakeProc {
    pid: i64,
    running: bool,
    exit_code: Option<i32>,
}

impl RecordingProcess for FakeProc {
    fn snapshot(&mut self) -> RecResult<RecordingProcessSnapshot> {
        Ok(RecordingProcessSnapshot {
            process_id: self.pid,
            running: self.running,
            exit_code: self.exit_code,
        })
    }
    fn request_stop(&mut self) -> RecResult<()> {
        Ok(())
    }
    fn wait(&mut self, _timeout: Duration) -> RecResult<i32> {
        self.running = false;
        self.exit_code = Some(0);
        Ok(0)
    }
}

struct FakeFactory {
    next_pid: i64,
}

impl RecordingProcessFactory for FakeFactory {
    fn start(&mut self, _spec: &RecordingProcessSpec) -> RecResult<Box<dyn RecordingProcess>> {
        let pid = self.next_pid;
        self.next_pid += 1;
        Ok(Box::new(FakeProc {
            pid,
            running: true,
            exit_code: None,
        }))
    }
}

struct ConstProbe(u64);

impl RecordingStorageProbe for ConstProbe {
    fn available_bytes(&mut self, _directory: &Path) -> RecResult<u64> {
        Ok(self.0)
    }
}

#[test]
fn recording_manager_lifecycle_and_manifest_roundtrip() {
    let tmp = TempDir::new("manager");
    let session_dir = tmp.path.join("session-001");
    let mut mgr = RecordingManager::new(FakeFactory { next_pid: 2000 }, ConstProbe(10_000), 0).unwrap();

    let spec = RecordingSpec {
        session_directory: session_dir.clone(),
        session_id: "field-001".into(),
        context: RecordingContext {
            product: "nav".into(),
            product_session_id: "prod-1".into(),
            robot_id: "go2-01".into(),
            task_id: "task-1".into(),
        },
        minimum_free_bytes: 100,
        children: vec![RecordingChildSpec {
            name: "dds".into(),
            argv: vec!["lingtu_dds_recorder".into()],
            required: true,
            artifacts: vec![PathBuf::from("dds/sensors.mcap")],
            selected_topics: vec!["/imu/raw".into()],
            required_topics: vec!["/imu/raw".into()],
        }],
    };

    let started = mgr.start(&spec).unwrap();
    assert_eq!(started.state, RecordingState::Recording);
    assert_eq!(recording_state_name(started.state), "recording");
    assert!(format_manifest_json(&started).contains("\"session_id\":\"field-001\""));

    // Write required artifact so stop completes cleanly.
    fs::create_dir_all(session_dir.join("dds")).unwrap();
    fs::write(session_dir.join("dds/sensors.mcap"), b"mcap-data").unwrap();

    let completed = mgr.stop(100).unwrap();
    assert_eq!(completed.state, RecordingState::Completed);

    // Manifest produced by manager must be readable by catalog!
    let manifest = read_recording_manifest(&session_dir).unwrap();
    assert_eq!(manifest.session_id, "field-001");
    assert_eq!(manifest.state, "completed");

    assert_eq!(
        lexically_normal(Path::new("a/b/../c/./d")),
        PathBuf::from("a/c/d")
    );
}

// Verify every prefix truncation and corrupt summary_offset fails cleanly without panicking.
#[test]
fn mcap_truncation_and_fuzz() {
    let sink = VecSink::default();
    let opts = McapWriterOptions::new("lingtu.dds.v1", "test/0.1", 64);
    let mut writer = McapWriter::open(sink, opts).unwrap();
    let s1 = writer.add_schema("Imu", "omgidl", b"struct Imu {};".to_vec());
    let c1 = writer.add_channel(s1, "rt/imu/raw", "cdr", BTreeMap::new());
    for seq in 1u32..=4 {
        writer.write_message(c1, seq, seq as u64 * 100, seq as u64 * 100, &[seq as u8; 40]).unwrap();
    }
    writer.close().unwrap();
    let bytes = writer.into_sink().bytes;
    assert!(read_mcap_bytes(&bytes).is_ok());

    for cut in 0..bytes.len() {
        if let Ok(partial) = read_mcap_bytes(&bytes[..cut]) {
            // Only complete-record prefixes before footer may parse, never claiming a valid footer.
            assert!(partial.footer.is_none(), "cut={cut} must not claim footer");
            assert!(partial.messages.len() <= 4);
        }
    }

    // Corrupt summary_offset_start < summary_start with summary_crc=0 must be rejected.
    let mut bad_off = bytes.clone();
    let footer_off = bad_off.len() - (1 + 8 + 20 + 8);
    bad_off[footer_off + 17..footer_off + 25].copy_from_slice(&1u64.to_le_bytes());
    bad_off[footer_off + 25..footer_off + 29].copy_from_slice(&0u32.to_le_bytes());
    assert!(read_mcap_bytes(&bad_off).is_err());

    // Corrupt data-section record length bleeding across data_limit into Footer must be rejected.
    let mut bleed = bytes.clone();
    let hdr_len = u64::from_le_bytes(bleed[9..17].try_into().unwrap()) as usize;
    let first_data_rec = 8 + 1 + 8 + hdr_len;
    let huge_len = (bleed.len() - first_data_rec - 9) as u64;
    bleed[first_data_rec + 1..first_data_rec + 9].copy_from_slice(&huge_len.to_le_bytes());
    assert!(read_mcap_bytes(&bleed).is_err());
}

struct ExitedProc {
    pid: i64,
    code: i32,
}

impl RecordingProcess for ExitedProc {
    fn snapshot(&mut self) -> RecResult<RecordingProcessSnapshot> {
        Ok(RecordingProcessSnapshot {
            process_id: self.pid,
            running: false,
            exit_code: Some(self.code),
        })
    }
    fn request_stop(&mut self) -> RecResult<()> {
        Ok(())
    }
    fn wait(&mut self, _timeout: Duration) -> RecResult<i32> {
        Ok(self.code)
    }
}

struct MixedDepthFactory {
    next_pid: i64,
    fail_depth: bool,
}

impl RecordingProcessFactory for MixedDepthFactory {
    fn start(&mut self, spec: &RecordingProcessSpec) -> RecResult<Box<dyn RecordingProcess>> {
        let pid = self.next_pid;
        self.next_pid += 1;
        if self.fail_depth && spec.name == "camera_depth" {
            return Ok(Box::new(ExitedProc { pid, code: 1 }));
        }
        Ok(Box::new(FakeProc {
            pid,
            running: true,
            exit_code: None,
        }))
    }
}

// Optional camera_depth exits cleanly when depth SHM is absent, and expands its segments when present.
#[test]
fn manager_optional_depth_child() {
    let tmp = TempDir::new("manager_depth");

    // 1. Absent depth SHM: optional camera_depth exits early without aborting color/DDS.
    let s1 = tmp.path.join("no-depth");
    let mut mgr1 = RecordingManager::new(
        MixedDepthFactory { next_pid: 3000, fail_depth: true },
        ConstProbe(10_000),
        0,
    )
    .unwrap();
    let spec1 = RecordingSpec {
        session_directory: s1.clone(),
        session_id: "no-depth".into(),
        context: RecordingContext::default(),
        minimum_free_bytes: 100,
        children: vec![
            RecordingChildSpec {
                name: "dds".into(),
                argv: vec!["lingtu_dds_recorder".into()],
                required: true,
                artifacts: vec![PathBuf::from("dds/sensors.mcap")],
                selected_topics: vec!["/imu/raw".into()],
                required_topics: vec!["/imu/raw".into()],
            },
            RecordingChildSpec {
                name: "camera_depth".into(),
                argv: vec!["lingtu_camera_recorder".into(), "--stream".into(), "depth".into()],
                required: false,
                artifacts: vec![PathBuf::from("camera_depth.mcap")],
                selected_topics: Vec::new(),
                required_topics: Vec::new(),
            },
        ],
    };
    let started1 = mgr1.start(&spec1).unwrap();
    assert_eq!(started1.state, RecordingState::Recording);
    fs::create_dir_all(s1.join("dds")).unwrap();
    fs::write(s1.join("dds/sensors.mcap"), b"mcap-data").unwrap();
    let done1 = mgr1.stop(100).unwrap();
    assert_eq!(done1.state, RecordingState::Completed);
    let depth_child = done1.children.iter().find(|c| c.name == "camera_depth").unwrap();
    assert!(!depth_child.artifacts.iter().any(|a| a == Path::new("camera_depth.mcap")));

    // 2. Active depth SHM: camera_depth.mcap expands its depth segment files into the manifest.
    let s2 = tmp.path.join("with-depth");
    let mut mgr2 = RecordingManager::new(
        MixedDepthFactory { next_pid: 4000, fail_depth: false },
        ConstProbe(10_000),
        0,
    )
    .unwrap();
    let spec2 = RecordingSpec {
        session_directory: s2.clone(),
        session_id: "with-depth".into(),
        ..spec1
    };
    mgr2.start(&spec2).unwrap();
    fs::create_dir_all(s2.join("dds")).unwrap();
    fs::write(s2.join("dds/sensors.mcap"), b"mcap-data").unwrap();
    let depth_frame = CameraFrame {
        sequence: 1,
        timestamp_ns: 500,
        width: 2,
        height: 2,
        stride: 4,
        encoding: "16UC1".into(),
        frame_id: "camera_depth_optical_frame".into(),
        depth_scale: 0.001,
        payload: vec![1u8; 8],
        ..CameraFrame::default()
    };
    record_camera_segments(
        &CameraRecordingOptions {
            session_directory: s2.clone(),
            camera_id: "camera_depth".into(),
            segment_duration_ns: 1_000_000,
            nominal_fps: 30.0,
        },
        &mut VecSource { frames: vec![depth_frame], next: 0 },
        &mut DummyEncoder::new("ffv1"),
    )
    .unwrap();
    let done2 = mgr2.stop(100).unwrap();
    assert_eq!(done2.state, RecordingState::Completed);
    let depth_child = done2.children.iter().find(|c| c.name == "camera_depth").unwrap();
    assert!(depth_child.artifacts.iter().any(|a| a == Path::new("camera_depth.mcap")));
    assert!(depth_child
        .artifacts
        .iter()
        .any(|a| a == Path::new("camera_depth/depth_000000.mkv")));
}
