//! Unit tests for `lingtu_camera_rt` covering LTOB framing, transforms,
//! `LTCSHM01` ring seqlock parity, CDR encoding, CLI/env config, and supervisor backoff.

use std::collections::HashMap;
use std::mem::{offset_of, size_of};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use lingtu_zenoh_bus::generated::messages as msg;
use lingtu_zenoh_bus::{CdrDecode, CdrEncode, CdrWriter};

use crate::camera_dds::{
    attach_calibration, encode_image_cdr, format_status_json, parse_dds_args, to_camera_info_msg,
    transform_color_frame, CameraDdsStatus, RecordSource,
};
use crate::encoder::{
    annexb_contains_idr, normalize_backend_name, prepare_nv12_frame, H264AccessUnit, VideoEncoder,
};
use crate::record::{
    checked_image_bytes, is_valid_timeout_ms, make_deadline, read_exact_until, read_header_until,
    remaining_timeout_ms, validate_header, validate_sequence, ReadResult, RecordHeader,
    RecordValidation, WaitResult, FORMAT_BGR8, FORMAT_DEPTH_U16, FORMAT_NV12, FORMAT_RGB8,
    FORMAT_UNKNOWN, KIND_COLOR, KIND_DEPTH, KIND_INTRINSICS, MAX_DIMENSION, MAX_PAYLOAD_BYTES,
    MAX_TIMEOUT_MS, MAX_TIMESTAMP_S, MIN_TIMEOUT_MS, RECORD_HEADER_SIZE, RECORD_MAGIC,
    RECORD_VERSION,
};
use crate::shm::{
    ring_byte_size, validate_frame, validate_shm_name, ColorFrame, FrameMetadata,
    RingColorReaderCore, RingWriterCore, SharedHeader, SlotHeader, StreamKind, FLAG_UPRIGHT,
    SHM_MAGIC, SHM_SCHEMA_VERSION,
};
use crate::supervisor::{
    build_enc_args, build_whep_args, parse_supervisor_args, resolve_executable,
    start_bitrate_to_kbps, RestartPolicy,
};
use crate::transform::{
    normalize_rotation, packed_color_to_nv12, rotate_depth_u16, rotate_intrinsics, rotate_nv12,
    rotate_rgb_or_bgr,
};
use crate::video_enc::{bps_or_kbps_to_kbps, metrics_event_json, parse_enc_args, stream_event_json};

#[repr(C, align(64))]
struct AlignedChunk([u8; 64]);

struct AlignedRing {
    chunks: Vec<AlignedChunk>,
    byte_len: usize,
}

impl AlignedRing {
    fn new(byte_len: usize) -> Self {
        let count = byte_len.div_ceil(64);
        let mut chunks = Vec::with_capacity(count);
        for _ in 0..count {
            chunks.push(AlignedChunk([0u8; 64]));
        }
        Self { chunks, byte_len }
    }

    fn as_ptr(&self) -> *const u8 {
        self.chunks.as_ptr() as *const u8
    }

    fn as_mut_ptr(&mut self) -> *mut u8 {
        self.chunks.as_mut_ptr() as *mut u8
    }

    fn as_bytes(&self) -> &[u8] {
        unsafe { std::slice::from_raw_parts(self.as_ptr(), self.byte_len) }
    }

    fn len(&self) -> usize {
        self.byte_len
    }
}

fn valid_intrinsics() -> RecordHeader {
    let mut h = RecordHeader::new(KIND_INTRINSICS);
    h.width = 640;
    h.height = 480;
    h.channels = 0;
    h.format = FORMAT_UNKNOWN;
    h.timestamp_s = 100.25;
    h.fx = 615.0;
    h.fy = 616.0;
    h.cx = 320.0;
    h.cy = 240.0;
    h.dist_k1 = 0.1;
    h.dist_k2 = -0.2;
    h.dist_p1 = 0.01;
    h.dist_p2 = -0.02;
    h.dist_k3 = 0.03;
    h
}

fn valid_color() -> RecordHeader {
    let mut h = RecordHeader::new(KIND_COLOR);
    h.width = 2;
    h.height = 2;
    h.channels = 3;
    h.format = FORMAT_RGB8;
    h.timestamp_s = 100.5;
    h.payload_size = 12;
    h
}

fn valid_depth() -> RecordHeader {
    let mut h = RecordHeader::new(KIND_DEPTH);
    h.width = 2;
    h.height = 2;
    h.channels = 1;
    h.format = FORMAT_DEPTH_U16;
    h.timestamp_s = 100.5;
    h.payload_size = 8;
    h
}

// Verify 116-byte little-endian LTOB wire layout matches C++ capture binaries.
#[test]
fn ltob_header_wire_layout() {
    let mut golden = valid_color();
    golden.width = 0x0102_0304;
    golden.height = 1;
    golden.payload_size = 3;
    golden.dist_k3 = 0.75;

    let bytes = golden.to_le_bytes();
    assert_eq!(bytes.len(), RECORD_HEADER_SIZE);
    assert_eq!(&bytes[0..4], &RECORD_MAGIC);
    assert_eq!(&bytes[4..6], &RECORD_VERSION.to_le_bytes());
    assert_eq!(&bytes[6..8], &KIND_COLOR.to_le_bytes());
    assert_eq!(&bytes[8..12], &[0x04, 0x03, 0x02, 0x01]);
    assert_eq!(&bytes[72..76], &[0x03, 0x00, 0x00, 0x00]);
    assert_eq!(&bytes[108..116], &0.75f64.to_le_bytes());

    let decoded = RecordHeader::from_le_bytes(&bytes);
    assert_eq!(decoded, golden);
}

// Verify LTOB header and sequence validation catches malformed frames before allocation.
#[test]
fn ltob_validation_rules() {
    let info = valid_intrinsics();
    assert_eq!(validate_header(&info), RecordValidation::Valid);
    assert_eq!(validate_sequence(&info, false), RecordValidation::Valid);

    let mut color = valid_color();
    assert_eq!(validate_header(&color), RecordValidation::Valid);
    assert_eq!(
        validate_sequence(&color, false),
        RecordValidation::IntrinsicsRequired
    );
    assert_eq!(validate_sequence(&color, true), RecordValidation::Valid);

    color.format = FORMAT_DEPTH_U16;
    assert_eq!(validate_header(&color), RecordValidation::InvalidColorFormat);
    color = valid_color();
    color.channels = 4;
    assert_eq!(
        validate_header(&color),
        RecordValidation::InvalidColorChannels
    );
    color = valid_color();
    color.payload_size -= 1;
    assert_eq!(
        validate_header(&color),
        RecordValidation::PayloadSizeMismatch
    );
    color = valid_color();
    color.payload_size = MAX_PAYLOAD_BYTES + 1;
    assert_eq!(validate_header(&color), RecordValidation::PayloadTooLarge);

    let mut nv12 = RecordHeader::new(KIND_COLOR);
    nv12.width = 4;
    nv12.height = 2;
    nv12.channels = 1;
    nv12.format = FORMAT_NV12;
    nv12.timestamp_s = 1.0;
    nv12.payload_size = 12;
    assert_eq!(validate_header(&nv12), RecordValidation::Valid);
    nv12.width = 3;
    nv12.payload_size = 9;
    assert_eq!(validate_header(&nv12), RecordValidation::InvalidDimensions);

    let mut depth = valid_depth();
    assert_eq!(validate_header(&depth), RecordValidation::Valid);
    depth.depth_scale_m = 0.002;
    assert_eq!(validate_header(&depth), RecordValidation::InvalidDepthScale);
    depth = valid_depth();
    depth.timestamp_s = MAX_TIMESTAMP_S + 1.0;
    assert_eq!(validate_header(&depth), RecordValidation::InvalidTimestamp);

    let mut bad_magic = info;
    bad_magic.magic[0] = b'X';
    assert_eq!(validate_header(&bad_magic), RecordValidation::InvalidMagic);
    let mut bad_ver = info;
    bad_ver.version += 1;
    assert_eq!(
        validate_header(&bad_ver),
        RecordValidation::UnsupportedVersion
    );
    let mut bad_k = info;
    bad_k.cx = bad_k.width as f64;
    assert_eq!(validate_header(&bad_k), RecordValidation::InvalidIntrinsics);

    let mut overflow = valid_depth();
    overflow.width = u32::MAX;
    overflow.height = u32::MAX;
    assert_eq!(checked_image_bytes(&overflow, 2), None);
    let mut big = valid_depth();
    big.width = MAX_DIMENSION;
    big.height = MAX_DIMENSION;
    big.payload_size = MAX_PAYLOAD_BYTES;
    assert_eq!(validate_header(&big), RecordValidation::PayloadTooLarge);
}

// Verify LTOB magic scanner skips leading noise bytes and parses the following header.
#[test]
fn ltob_magic_resync() {
    let hdr = valid_intrinsics();
    let mut stream = b"junk-LT-noise".to_vec();
    stream.extend_from_slice(&hdr.to_le_bytes());
    let mut cursor = 0usize;

    let deadline = make_deadline(500);
    let parsed = read_header_until(
        deadline,
        || true,
        |_| Ok(WaitResult::Ready),
        |dst| {
            if cursor >= stream.len() {
                return Ok(0);
            }
            let n = dst.len().min(stream.len() - cursor);
            dst[..n].copy_from_slice(&stream[cursor..cursor + n]);
            cursor += n;
            Ok(n as isize)
        },
    )
    .expect("read_header_until ok")
    .expect("header parsed");

    assert_eq!(parsed.0, hdr);
    assert_eq!(parsed.1, b"junk-LT-noise".len() as u64);
}

// Verify absolute deadline prevents trickling bytes from extending a record read.
#[test]
fn record_deadline_bounds() {
    let start = Instant::now();
    let dl = start + Duration::from_millis(100);
    assert_eq!(remaining_timeout_ms(dl, start), 100);
    assert_eq!(
        remaining_timeout_ms(dl, start + Duration::from_micros(99_500)),
        1
    );
    assert_eq!(remaining_timeout_ms(dl, dl), 0);
    assert!(!is_valid_timeout_ms(0));
    assert!(is_valid_timeout_ms(MIN_TIMEOUT_MS));
    assert!(is_valid_timeout_ms(MAX_TIMEOUT_MS));
    assert!(!is_valid_timeout_ms(MAX_TIMEOUT_MS + 1));

    let mut out = [0u8; 32];
    let deadline = make_deadline(55);
    let res = read_exact_until(
        &mut out,
        deadline,
        |ms| {
            std::thread::sleep(Duration::from_millis(15.min(ms as u64)));
            Ok(WaitResult::Ready)
        },
        |dst| {
            dst[0] = 0x42;
            Ok(1)
        },
    )
    .expect("read_exact_until");
    assert_eq!(res, ReadResult::Timeout);
}

// Verify image rotation (RGB/BGR, depth U16, NV12, packed->NV12) and intrinsics rotation.
#[test]
fn image_and_intrinsics_transforms() {
    assert_eq!(normalize_rotation(-90).unwrap(), 270);
    assert_eq!(normalize_rotation(540).unwrap(), 180);
    assert!(normalize_rotation(45).is_err());

    let mut intr = valid_intrinsics();
    rotate_intrinsics(&mut intr, 180).unwrap();
    assert_eq!(intr.cx, 639.0 - 320.0);
    assert_eq!(intr.cy, 479.0 - 240.0);
    assert_eq!(intr.dist_p1, -0.01);
    assert_eq!(intr.dist_p2, 0.02);

    let mut intr90 = valid_intrinsics();
    rotate_intrinsics(&mut intr90, 90).unwrap();
    assert_eq!((intr90.width, intr90.height), (480, 640));
    assert_eq!((intr90.fx, intr90.fy), (616.0, 615.0));
    assert_eq!((intr90.cx, intr90.cy), (479.0 - 240.0, 320.0));

    // 4x2 NV12 rotated 180 reverses Y while keeping each [U, V] byte pair intact.
    let src_nv12 = vec![1, 2, 3, 4, 5, 6, 7, 8, 10, 20, 30, 40];
    let mut rot_nv12 = Vec::new();
    let (w, h) = rotate_nv12(&src_nv12, 4, 2, 180, &mut rot_nv12).unwrap();
    assert_eq!((w, h), (4, 2));
    assert_eq!(rot_nv12, vec![8, 7, 6, 5, 4, 3, 2, 1, 30, 40, 10, 20]);

    // 2x2 RGB -> 180 upright NV12 puts bottom-right white pixel at top-left (Y = 235).
    let rgb = vec![255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 255];
    let mut nv12 = Vec::new();
    let (w, h) = packed_color_to_nv12(&rgb, 2, 2, false, 180, &mut nv12).unwrap();
    assert_eq!((w, h), (2, 2));
    assert_eq!(nv12.len(), 6);
    assert_eq!(nv12[0], 235);

    // RGB -> BGR swap with 90 degree rotation on 2x1 image becomes 1x2.
    let mut bgr = Vec::new();
    let rgb2x1 = vec![10, 20, 30, 40, 50, 60];
    let (w, h) = rotate_rgb_or_bgr(&rgb2x1, 2, 1, 90, &mut bgr, true).unwrap();
    assert_eq!((w, h), (1, 2));
    assert_eq!(bgr, vec![30, 20, 10, 60, 50, 40]);

    // Depth U16 180 degree rotation reverses 16-bit samples without swapping bytes within a sample.
    let depth_src: Vec<u8> = [1000u16, 2000, 3000, 4000]
        .iter()
        .flat_map(|v| v.to_le_bytes())
        .collect();
    let mut depth_rot = Vec::new();
    let (w, h) = rotate_depth_u16(&depth_src, 2, 2, 180, &mut depth_rot).unwrap();
    assert_eq!((w, h), (2, 2));
    let expected: Vec<u8> = [4000u16, 3000, 2000, 1000]
        .iter()
        .flat_map(|v| v.to_le_bytes())
        .collect();
    assert_eq!(depth_rot, expected);
}

// Verify LTCSHM01 binary header/slot layout, seqlock round-trip, dirty-guard, and generation reset.
#[test]
fn shm_ring_layout_and_seqlock() {
    assert_eq!(size_of::<SharedHeader>(), 64);
    assert_eq!(size_of::<SlotHeader>(), 256);
    assert_eq!(offset_of!(SharedHeader, published_sequence), 32);
    assert_eq!(offset_of!(SharedHeader, source_generation), 56);
    assert_eq!(offset_of!(SlotHeader, encoding), 64);
    assert_eq!(offset_of!(SlotHeader, frame_id), 80);
    assert_eq!(offset_of!(SlotHeader, guard_end), 248);

    assert!(validate_shm_name("/lingtu_camera_color").is_ok());
    assert!(validate_shm_name("no_slash").is_err());
    assert!(validate_shm_name("/a/b").is_err());

    let slot_count = 4u32;
    let slot_cap = 256u32;
    let total = ring_byte_size(slot_count, slot_cap).unwrap();
    let mut ring = AlignedRing::new(total);

    let mut writer =
        unsafe { RingWriterCore::init(ring.as_mut_ptr(), ring.len(), slot_count, slot_cap, 1001) }
            .expect("init ring");
    assert_eq!(&ring.as_bytes()[0..8], &SHM_MAGIC);
    assert_eq!(
        u16::from_le_bytes([ring.as_bytes()[8], ring.as_bytes()[9]]),
        SHM_SCHEMA_VERSION
    );

    let nv12_payload: Vec<u8> = (0..24u8).collect();
    let meta = FrameMetadata {
        stream_kind: StreamKind::Color,
        timestamp_ns: 1_000_000_000,
        width: 4,
        height: 4,
        stride: 4,
        encoding: "nv12",
        frame_id: "camera_link",
        fx: 600.0,
        fy: 601.0,
        cx: 2.0,
        cy: 2.0,
        depth_scale: 0.001,
        flags: FLAG_UPRIGHT,
        ..FrameMetadata::default()
    };
    let seq = unsafe { writer.publish(ring.as_mut_ptr(), &meta, &nv12_payload) }.unwrap();
    assert_eq!(seq, 1);

    let mut reader = RingColorReaderCore::new();
    let mut frame = ColorFrame::default();
    // Stale frame is rejected when age exceeds max_age_ns.
    assert!(unsafe {
        !reader.read_latest(ring.as_ptr(), ring.len(), &mut frame, 1_500_000_000, 100_000_000)
    });
    // Fresh frame succeeds once and is deduplicated on repeat read.
    assert!(unsafe {
        reader.read_latest(ring.as_ptr(), ring.len(), &mut frame, 1_050_000_000, 100_000_000)
    });
    assert_eq!(frame.source_generation, 1001);
    assert_eq!(frame.sequence, 1);
    assert_eq!(frame.encoding, "nv12");
    assert_eq!(frame.frame_id, "camera_link");
    assert!(frame.upright());
    assert_eq!(frame.payload, nv12_payload);
    assert!(unsafe {
        !reader.read_latest(ring.as_ptr(), ring.len(), &mut frame, 1_060_000_000, 100_000_000)
    });

    // Odd guard_begin simulates an in-progress write and must be rejected.
    let mut writer2 =
        unsafe { RingWriterCore::init(ring.as_mut_ptr(), ring.len(), slot_count, slot_cap, 2002) }
            .expect("reinit new gen");
    let seq2 = unsafe { writer2.publish(ring.as_mut_ptr(), &meta, &nv12_payload) }.unwrap();
    assert_eq!(seq2, 1);
    let slot0_ptr = unsafe { ring.as_mut_ptr().add(size_of::<SharedHeader>()) as *mut SlotHeader };
    unsafe { (*slot0_ptr).guard_begin = 3 };
    assert!(unsafe {
        !reader.read_latest(ring.as_ptr(), ring.len(), &mut frame, 1_050_000_000, 100_000_000)
    });
    unsafe { (*slot0_ptr).guard_begin = 2 };
    // New writer generation allows accepting sequence 1 again.
    assert!(unsafe {
        reader.read_latest(ring.as_ptr(), ring.len(), &mut frame, 1_050_000_000, 100_000_000)
    });
    assert_eq!(frame.source_generation, 2002);
    assert_eq!(frame.sequence, 1);

    // Invalid odd NV12 width must be rejected at publish validation.
    let bad_meta = FrameMetadata {
        width: 3,
        stride: 3,
        ..meta
    };
    assert!(validate_frame(&bad_meta, 18, slot_cap).is_err());
}

// Verify synthetic encoder, Annex-B IDR scanning, and strided NV12/RGB frame prep.
#[test]
fn encoder_and_nv12_prep() {
    assert_eq!(normalize_backend_name("X264ENC"), "x264");
    assert_eq!(normalize_backend_name("nvv4l2h264enc"), "v4l2");
    assert_eq!(normalize_backend_name("hb_mm_mc"), "hobot");
    assert_eq!(normalize_backend_name(""), "auto");

    assert!(annexb_contains_idr(&[0, 0, 0, 1, 0x65, 0x88]));
    assert!(annexb_contains_idr(&[0, 0, 1, 0x67, 0x42, 0, 0, 1, 0x25, 0x01]));
    assert!(!annexb_contains_idr(&[0, 0, 0, 1, 0x41, 0x9a]));
    assert!(!annexb_contains_idr(&[0, 0]));

    let mut enc = VideoEncoder::create("synthetic").expect("synthetic backend");
    assert_eq!(enc.name(), "synthetic");
    assert!(!enc.open(63, 48, 30, 1000));
    assert!(enc.open(64, 48, 30, 1500));
    let nv12 = vec![0x80u8; 64 * 48 * 3 / 2];
    let mut au = H264AccessUnit::default();
    assert!(enc.encode_nv12(&nv12, 64, 48, 0, false, &mut au));
    assert!(au.is_keyframe && annexb_contains_idr(&au.annexb));
    assert!(enc.encode_nv12(&nv12, 64, 48, 33_333, false, &mut au));
    assert!(!au.is_keyframe && !annexb_contains_idr(&au.annexb));
    assert!(enc.set_bitrate_kbps(900));
    assert!(enc.encode_nv12(&nv12, 64, 48, 66_666, true, &mut au));
    assert!(au.is_keyframe && annexb_contains_idr(&au.annexb));
    enc.close();
    assert!(VideoEncoder::create("unknown_backend_xyz").is_err());

    // Strided 4x2 RGB8 with fallback 180 rotation -> packed 4x2 NV12.
    let mut payload = vec![0u8; 16 * 2];
    payload[0..12].fill(200);
    payload[16..28].fill(100);
    let frame = ColorFrame {
        width: 4,
        height: 2,
        stride: 16,
        flags: 0,
        encoding: "rgb8".to_owned(),
        payload,
        ..ColorFrame::default()
    };
    let mut packed = Vec::new();
    let mut nv12_buf = Vec::new();
    let (out, w, h, rot) = prepare_nv12_frame(&frame, 180, &mut packed, &mut nv12_buf).unwrap();
    assert_eq!((w, h, rot, out.len()), (4, 2, 180, 12));

    // Already-upright frame ignores fallback rotation.
    let upright_frame = ColorFrame {
        flags: FLAG_UPRIGHT,
        ..frame
    };
    let (_, _, _, rot2) =
        prepare_nv12_frame(&upright_frame, 180, &mut packed, &mut nv12_buf).unwrap();
    assert_eq!(rot2, 0);
}

// Verify camera_dds CLI parsing, zero-copy Image CDR round-trip, and calibration merge.
#[test]
fn dds_cli_and_cdr_roundtrip() {
    let args: Vec<String> = [
        "--domain-id", "7",
        "--capture-bin", "/opt/bin/orbbec_capture",
        "--output-format", "nv12",
        "--rotate", "180",
        "--publish-image-dds",
        "--capture-stale-timeout-ms", "5000",
        "--", "--color-width", "640",
    ]
    .iter()
    .map(|s| (*s).to_owned())
    .collect();
    let cfg = parse_dds_args(&args).unwrap().unwrap();
    assert_eq!(cfg.domain_id, 7);
    assert_eq!(cfg.record_source, RecordSource::Child);
    assert_eq!(cfg.output_format, "nv12");
    assert_eq!(cfg.rotate_deg, 180);
    assert!(cfg.upright);
    assert!(cfg.publish_image_dds);
    assert_eq!(cfg.capture_args, vec!["--color-width", "640"]);

    let stdin_bad: Vec<String> = ["--record-source", "stdin", "--capture-bin", "/bin/true"]
        .iter()
        .map(|s| (*s).to_owned())
        .collect();
    assert!(parse_dds_args(&stdin_bad).is_err());

    // Zero-copy CDR image encoding matches generated `msg::Image` decoder byte-for-byte.
    let color = valid_color();
    let payload: Vec<u8> = (0..12u8).collect();
    let mut counter = CdrWriter::new_counter();
    encode_image_cdr(&mut counter, &color, "rgb8", "camera_link", &payload).unwrap();
    let mut buf = vec![0u8; counter.len()];
    {
        let mut writer = CdrWriter::from_slice(&mut buf);
        encode_image_cdr(&mut writer, &color, "rgb8", "camera_link", &payload).unwrap();
    }
    let decoded = msg::Image::decode_cdr(&buf).expect("decode Image CDR");
    assert_eq!(decoded.width, 2);
    assert_eq!(decoded.height, 2);
    assert_eq!(decoded.step, 6);
    assert_eq!(decoded.encoding, "rgb8");
    assert_eq!(decoded.header.frame_id, "camera_link");
    assert_eq!(decoded.data, payload);

    // CameraInfo CDR round-trip preserves 5 distortion coeffs and intrinsics matrix.
    let info = valid_intrinsics();
    let info_msg = to_camera_info_msg(&info, "camera_link").unwrap();
    let info_decoded = msg::CameraInfo::decode_cdr(&info_msg.encode_cdr()).unwrap();
    assert_eq!(info_decoded.d, vec![0.1, -0.2, 0.01, -0.02, 0.03]);
    assert_eq!(info_decoded.k[0], 615.0);
    assert_eq!(info_decoded.depth_scale, 0.001);

    // Color transform + calibration attachment inherits rotated intrinsics.
    let mut transformed = Vec::new();
    let (out_h, enc, used) =
        transform_color_frame(&color, &payload, "nv12", 180, &mut transformed).unwrap();
    assert!(used && enc == "nv12" && out_h.format == FORMAT_NV12);
    let merged = attach_calibration(&out_h, Some(&info), 180).unwrap();
    assert_eq!(merged.cx, 639.0 - 320.0);

    // Status JSON conforms to `lingtu.camera_dds_status.v1`.
    let json = format_status_json(&CameraDdsStatus {
        color_frames: 5,
        image_dds_enabled: false,
        ..CameraDdsStatus::default()
    });
    let val: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(val["schema"], "lingtu.camera_dds_status.v1");
    assert_eq!(val["status"], "running");
    assert_eq!(val["color_frames"], 5);

    // Color BGR8 conversion swaps channels cleanly.
    let (bgr_h, bgr_enc, bgr_used) =
        transform_color_frame(&color, &payload, "bgr8", 0, &mut transformed).unwrap();
    assert!(bgr_used && bgr_enc == "bgr8" && bgr_h.format == FORMAT_BGR8);
    assert_eq!(&transformed[0..3], &[2, 1, 0]);
}

// Verify video_enc CLI/env parsing and JSONL metrics formatters.
#[test]
fn video_enc_cli_and_metrics() {
    assert_eq!(bps_or_kbps_to_kbps(2_500_000), 2500);
    assert_eq!(bps_or_kbps_to_kbps(1200), 1200);
    assert_eq!(bps_or_kbps_to_kbps(50), 100);

    let env_map: HashMap<&str, &str> = [
        ("LINGTU_VIDEO_ENCODER", "x264"),
        ("LINGTU_DDS_DOMAIN_ID", "4"),
        ("LINGTU_VIDEO_ROTATE", "180"),
    ]
    .into_iter()
    .collect();
    let args: Vec<String> = [
        "--fps", "25",
        "--min-bitrate", "3000000",
        "--start-bitrate", "2000000",
        "--max-bitrate", "1000000",
        "--metrics", "-",
        "--always-encode", "1",
    ]
    .iter()
    .map(|s| (*s).to_owned())
    .collect();
    let opt = parse_enc_args(&args, |k| env_map.get(k).map(|v| (*v).to_owned()))
        .unwrap()
        .unwrap();
    assert_eq!(opt.encoder, "x264");
    assert_eq!(opt.domain_id, 4);
    assert_eq!(opt.rotate_deg, 180);
    assert_eq!(opt.fps, 25);
    assert_eq!(opt.min_bitrate_kbps, 2000);
    assert_eq!(opt.start_bitrate_kbps, 2000);
    assert_eq!(opt.max_bitrate_kbps, 2000);
    assert!(opt.metrics_path.is_empty());
    assert!(opt.always_encode);

    let bad_fps: Vec<String> = ["--fps", "240"].iter().map(|s| (*s).to_owned()).collect();
    assert!(parse_enc_args(&bad_fps, |_| None).is_err());

    let ev: serde_json::Value =
        serde_json::from_str(&stream_event_json(7, 640, 480, "nv12", true, "x264")).unwrap();
    assert_eq!(ev["event"], "stream");
    assert_eq!(ev["encoder"], "x264");
    let mv: serde_json::Value =
        serde_json::from_str(&metrics_event_json(7, 10, 2, 4096, 1, 2000, "x264")).unwrap();
    assert_eq!(mv["event"], "metrics");
    assert_eq!(mv["encoded_frames"], 10);
}

// Verify WebRTC supervisor CLI/env, child arg forwarding, exe lookup, and restart backoff.
#[test]
fn supervisor_cli_and_backoff() {
    let env_map: HashMap<&str, &str> = [
        ("LINGTU_VIDEO_ENCODER", "hobot"),
        ("LINGTU_DDS_DOMAIN_ID", "3"),
        ("LINGTU_WEBRTC_UDP_IPS", "10.0.0.1"),
    ]
    .into_iter()
    .collect();
    let args: Vec<String> = [
        "--listen", "http://0.0.0.0:8443",
        "--encoder", "",
        "--start-bitrate", "1800000",
        "--public-ip", "1.2.3.4",
        "--udp-port", "50000",
    ]
    .iter()
    .map(|s| (*s).to_owned())
    .collect();
    let opt = parse_supervisor_args(&args, |k| env_map.get(k).map(|v| (*v).to_owned()))
        .unwrap()
        .unwrap();
    // Empty `--encoder ""` preserves env default ("hobot").
    assert_eq!(opt.encoder, "hobot");
    assert_eq!(start_bitrate_to_kbps(&opt.start_bitrate), 1800);
    assert_eq!(start_bitrate_to_kbps("bad"), 2000);

    let whep_args = build_whep_args(&opt);
    assert!(whep_args.contains(&"1800".to_owned()));
    assert!(whep_args.contains(&"--domain-id".to_owned()));
    assert!(whep_args.contains(&"--udp-ips".to_owned()));
    assert!(whep_args.contains(&"--public-ip".to_owned()));
    assert!(whep_args.contains(&"--udp-port".to_owned()));

    let enc_args = build_enc_args(&opt);
    assert!(enc_args.contains(&"--color-shm".to_owned()));
    assert!(enc_args.contains(&"hobot".to_owned()));
    assert!(enc_args.contains(&"--domain-id".to_owned()));

    let dir = Path::new("/opt/lingtu/bin");
    let found = resolve_executable("", dir, "lingtu_whep", |p| {
        p == Path::new("/opt/lingtu/bin/lingtu_whep")
    });
    assert_eq!(found, PathBuf::from("/opt/lingtu/bin/lingtu_whep"));
    let explicit = resolve_executable("/custom/whep", dir, "lingtu_whep", |_| false);
    assert_eq!(explicit, PathBuf::from("/custom/whep"));
    let fallback = resolve_executable("", dir, "lingtu_whep", |_| false);
    assert_eq!(fallback, PathBuf::from("lingtu_whep"));

    // Default max_restarts=0 fails fast so systemd owns restart.
    let t0 = Instant::now();
    let mut fail_fast = RestartPolicy::new(
        0,
        Duration::from_millis(500),
        Duration::from_secs(10),
        Duration::from_secs(30),
        t0,
    );
    assert_eq!(fail_fast.on_failure(t0 + Duration::from_secs(1)), None);

    // Bounded backoff grows exponentially, caps at max_backoff, and resets after healthy window.
    let mut bounded = RestartPolicy::new(
        3,
        Duration::from_millis(500),
        Duration::from_millis(1500),
        Duration::from_secs(10),
        t0,
    );
    assert_eq!(
        bounded.on_failure(t0 + Duration::from_secs(1)),
        Some(Duration::from_millis(500))
    );
    assert_eq!(
        bounded.on_failure(t0 + Duration::from_secs(2)),
        Some(Duration::from_millis(1000))
    );
    assert_eq!(
        bounded.on_failure(t0 + Duration::from_secs(3)),
        Some(Duration::from_millis(1500))
    );
    assert_eq!(bounded.on_failure(t0 + Duration::from_secs(4)), None);
    // Healthy run resets failure counter.
    bounded.mark_started(t0 + Duration::from_secs(5));
    assert_eq!(
        bounded.on_failure(t0 + Duration::from_secs(20)),
        Some(Duration::from_millis(500))
    );
    assert_eq!(bounded.failures(), 1);
}
