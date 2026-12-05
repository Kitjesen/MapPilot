//! Shared configuration, status reporting, CDR message conversion, and frame processing
//! helpers for `lingtu_camera_dds`.

use std::fs;
use std::path::Path;

use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{CdrEncode, CdrWriter};
use serde::Serialize;

use crate::record::{
    encoding_for, is_valid_timeout_ms, is_valid_timestamp_s, step_for, timestamp_ns,
    with_calibration_from, RecordHeader, FORMAT_BGR8, FORMAT_NV12, FORMAT_RGB8, MAX_TIMEOUT_MS,
    MIN_TIMEOUT_MS,
};
use crate::settings;
use crate::shm::{FrameMetadata, StreamKind};
use crate::transform::{
    normalize_rotation, packed_color_to_nv12, rotate_depth_u16, rotate_intrinsics, rotate_nv12,
    rotate_rgb_or_bgr,
};

pub const DDS_USAGE_TEXT: &str = "\
usage: lingtu_camera_dds [--domain-id N] [--record-source child|stdin]
                         [--capture-bin PATH]
                         [--frame-id FRAME] [--color-topic TOPIC]
                         [--depth-topic TOPIC] [--info-topic TOPIC]
                         [--status-file PATH] [--max-frames N]
                         [--color-shm NAME] [--depth-shm NAME]
                         [--info-shm NAME] [--shm-slot-count N]
                         [--shm-slot-capacity-bytes N]
                         [--publish-image-dds|--no-publish-image-dds]
                         [--output-format native|nv12|rgb8|bgr8] [--rotate DEG] [--upright]
                         [--capture-stale-timeout-ms N]
                         [-- CAPTURE_ARGS...]
";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RecordSource {
    Child,
    Stdin,
}

impl RecordSource {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Child => "child",
            Self::Stdin => "stdin",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DdsCliConfig {
    pub capture_bin: String,
    pub frame_id: String,
    pub color_topic: String,
    pub depth_topic: String,
    pub info_topic: String,
    pub status_file: String,
    pub color_shm: String,
    pub depth_shm: String,
    pub info_shm: String,
    pub capture_args: Vec<String>,
    pub record_source: RecordSource,
    pub capture_bin_explicit: bool,
    pub domain_id: i32,
    pub capture_stale_timeout_ms: i32,
    pub shm_slot_count: u32,
    pub shm_slot_capacity: u32,
    pub publish_image_dds: bool,
    pub max_frames: u64,
    pub output_format: String,
    pub rotate_deg: i32,
    pub upright: bool,
}

impl Default for DdsCliConfig {
    fn default() -> Self {
        Self {
            capture_bin: "orbbec_capture".to_owned(),
            frame_id: "camera_link".to_owned(),
            color_topic: topics::CAMERA_COLOR.wire_key.to_owned(),
            depth_topic: topics::CAMERA_DEPTH.wire_key.to_owned(),
            info_topic: topics::CAMERA_INFO.wire_key.to_owned(),
            status_file: settings::CAMERA_STATUS_FILE.to_owned(),
            color_shm: settings::SHM_COLOR.to_owned(),
            depth_shm: settings::SHM_DEPTH.to_owned(),
            info_shm: settings::SHM_INFO.to_owned(),
            capture_args: Vec::new(),
            record_source: RecordSource::Child,
            capture_bin_explicit: false,
            domain_id: 0,
            capture_stale_timeout_ms: settings::CAPTURE_STALE_TIMEOUT_MS,
            shm_slot_count: settings::SHM_SLOTS,
            shm_slot_capacity: settings::default_shm_slot_capacity(),
            publish_image_dds: settings::SHM_PUBLISH_IMAGE_DDS,
            max_frames: 0,
            output_format: "native".to_owned(),
            rotate_deg: 0,
            upright: false,
        }
    }
}

/// Parse `lingtu_camera_dds` CLI arguments. Returns `Ok(None)` when `--help`/`-h` is passed.
pub fn parse_dds_args(args: &[String]) -> Result<Option<DdsCliConfig>, String> {
    let mut cfg = DdsCliConfig::default();
    let mut i = 0usize;
    while i < args.len() {
        let arg = &args[i];
        let next = |idx: usize| -> Result<&str, String> {
            args.get(idx + 1)
                .map(String::as_str)
                .ok_or_else(|| format!("missing value for {arg}"))
        };
        match arg.as_str() {
            "--domain-id" | "--domain" => {
                let raw = next(i)?;
                cfg.domain_id = raw
                    .parse::<i32>()
                    .map_err(|_| format!("invalid value for {arg}: {raw}"))?;
                i += 2;
            }
            "--record-source" => {
                let source = next(i)?;
                cfg.record_source = match source {
                    "child" => RecordSource::Child,
                    "stdin" => RecordSource::Stdin,
                    _ => {
                        return Err(format!(
                            "unsupported camera record source '{source}'; expected child or stdin"
                        ));
                    }
                };
                i += 2;
            }
            "--capture-bin" => {
                cfg.capture_bin = next(i)?.to_owned();
                cfg.capture_bin_explicit = true;
                i += 2;
            }
            "--frame-id" => {
                cfg.frame_id = next(i)?.to_owned();
                i += 2;
            }
            "--color-topic" => {
                cfg.color_topic = next(i)?.to_owned();
                i += 2;
            }
            "--depth-topic" => {
                cfg.depth_topic = next(i)?.to_owned();
                i += 2;
            }
            "--info-topic" => {
                cfg.info_topic = next(i)?.to_owned();
                i += 2;
            }
            "--status-file" => {
                cfg.status_file = next(i)?.to_owned();
                i += 2;
            }
            "--color-shm" => {
                cfg.color_shm = next(i)?.to_owned();
                i += 2;
            }
            "--depth-shm" => {
                cfg.depth_shm = next(i)?.to_owned();
                i += 2;
            }
            "--info-shm" => {
                cfg.info_shm = next(i)?.to_owned();
                i += 2;
            }
            "--shm-slot-count" => {
                let raw = next(i)?;
                cfg.shm_slot_count = raw
                    .parse::<u32>()
                    .map_err(|_| format!("invalid value for {arg}: {raw}"))?;
                i += 2;
            }
            "--shm-slot-capacity-bytes" => {
                let raw = next(i)?;
                cfg.shm_slot_capacity = raw
                    .parse::<u32>()
                    .map_err(|_| format!("invalid value for {arg}: {raw}"))?;
                i += 2;
            }
            "--publish-image-dds" => {
                cfg.publish_image_dds = true;
                i += 1;
            }
            "--no-publish-image-dds" => {
                cfg.publish_image_dds = false;
                i += 1;
            }
            "--max-frames" => {
                let raw = next(i)?;
                cfg.max_frames = raw
                    .parse::<u64>()
                    .map_err(|_| format!("invalid value for {arg}: {raw}"))?;
                i += 2;
            }
            "--capture-stale-timeout-ms" => {
                let raw = next(i)?;
                cfg.capture_stale_timeout_ms = raw
                    .parse::<i32>()
                    .map_err(|_| format!("invalid value for {arg}: {raw}"))?;
                i += 2;
            }
            "--output-format" => {
                let fmt = next(i)?;
                if !matches!(fmt, "native" | "nv12" | "rgb8" | "bgr8") {
                    return Err(format!(
                        "unsupported --output-format '{fmt}'; expected native, nv12, rgb8, or bgr8"
                    ));
                }
                cfg.output_format = fmt.to_owned();
                i += 2;
            }
            "--rotate" => {
                let raw = next(i)?;
                let deg = raw
                    .parse::<i32>()
                    .map_err(|_| format!("invalid value for {arg}: {raw}"))?;
                cfg.rotate_deg = normalize_rotation(deg)?;
                cfg.upright = true;
                i += 2;
            }
            "--upright" => {
                cfg.upright = true;
                i += 1;
            }
            "--" => {
                cfg.capture_args.extend(args[i + 1..].iter().cloned());
                break;
            }
            "--help" | "-h" => return Ok(None),
            _ => {
                cfg.capture_args.push(arg.clone());
                i += 1;
            }
        }
    }

    if !is_valid_timeout_ms(cfg.capture_stale_timeout_ms) {
        return Err(format!(
            "--capture-stale-timeout-ms must be between {MIN_TIMEOUT_MS} and {MAX_TIMEOUT_MS}"
        ));
    }
    if cfg.record_source == RecordSource::Stdin
        && (cfg.capture_bin_explicit || !cfg.capture_args.is_empty())
    {
        return Err("stdin camera record source rejects capture command and arguments".to_owned());
    }
    Ok(Some(cfg))
}

#[derive(Debug, Default, Clone)]
pub struct CameraDdsStatus {
    pub color_frames: u64,
    pub depth_frames: u64,
    pub info_frames: u64,
    pub last_ts: f64,
    pub color_shm_sequence: u64,
    pub depth_shm_sequence: u64,
    pub info_shm_sequence: u64,
    pub image_dds_enabled: bool,
    pub last_error: String,
}

#[derive(Serialize)]
struct StatusPayload<'a> {
    schema: &'static str,
    status: &'static str,
    color_frames: u64,
    depth_frames: u64,
    info_frames: u64,
    last_ts: f64,
    data_plane: &'static str,
    image_dds_enabled: bool,
    color_shm_sequence: u64,
    depth_shm_sequence: u64,
    info_shm_sequence: u64,
    last_error: &'a str,
}

pub fn format_status_json(status: &CameraDdsStatus) -> String {
    let payload = StatusPayload {
        schema: "lingtu.camera_dds_status.v1",
        status: if status.last_error.is_empty() {
            "running"
        } else {
            "error"
        },
        color_frames: status.color_frames,
        depth_frames: status.depth_frames,
        info_frames: status.info_frames,
        last_ts: status.last_ts,
        data_plane: "posix_shm",
        image_dds_enabled: status.image_dds_enabled,
        color_shm_sequence: status.color_shm_sequence,
        depth_shm_sequence: status.depth_shm_sequence,
        info_shm_sequence: status.info_shm_sequence,
        last_error: &status.last_error,
    };
    let mut line = serde_json::to_string(&payload).unwrap_or_else(|_| "{}".to_owned());
    line.push('\n');
    line
}

pub fn write_status_file(path: &str, status: &CameraDdsStatus) {
    if path.is_empty() {
        return;
    }
    let target = Path::new(path);
    if let Some(parent) = target.parent().filter(|p| !p.as_os_str().is_empty()) {
        let _ = fs::create_dir_all(parent);
    }
    let body = format_status_json(status);
    let tmp = target.with_extension("json.tmp");
    if fs::write(&tmp, &body).is_ok() && fs::rename(&tmp, target).is_ok() {
        return;
    }
    let _ = fs::remove_file(&tmp);
    let _ = fs::write(target, &body);
}

pub fn to_shm_metadata<'a>(
    header: &RecordHeader,
    stream_kind: StreamKind,
    encoding: &'a str,
    frame_id: &'a str,
    flags: u32,
) -> Result<FrameMetadata<'a>, String> {
    Ok(FrameMetadata {
        stream_kind,
        timestamp_ns: timestamp_ns(header.timestamp_s)?,
        width: header.width,
        height: header.height,
        stride: if stream_kind == StreamKind::Info {
            0
        } else {
            step_for(header)
        },
        encoding,
        frame_id,
        fx: header.fx,
        fy: header.fy,
        cx: header.cx,
        cy: header.cy,
        depth_scale: header.depth_scale_m,
        dist_k1: header.dist_k1,
        dist_k2: header.dist_k2,
        dist_p1: header.dist_p1,
        dist_p2: header.dist_p2,
        dist_k3: header.dist_k3,
        flags,
    })
}

pub fn stamp_from_seconds(stamp_s: f64) -> Result<msg::Time, String> {
    if !is_valid_timestamp_s(stamp_s) {
        return Err("camera_record_timestamp_invalid".to_owned());
    }
    let sec = stamp_s as i32;
    let nanosec = ((stamp_s - sec as f64) * 1e9) as u32;
    Ok(msg::Time { sec, nanosec })
}

pub fn to_camera_info_msg(header: &RecordHeader, frame_id: &str) -> Result<msg::CameraInfo, String> {
    let stamp = stamp_from_seconds(header.timestamp_s)?;
    Ok(msg::CameraInfo {
        header: msg::Header {
            stamp,
            frame_id: frame_id.to_owned(),
        },
        height: header.height,
        width: header.width,
        depth_scale: header.depth_scale_m,
        distortion_model: "plumb_bob".to_owned(),
        d: vec![
            header.dist_k1,
            header.dist_k2,
            header.dist_p1,
            header.dist_p2,
            header.dist_k3,
        ],
        k: [
            header.fx, 0.0, header.cx,
            0.0, header.fy, header.cy,
            0.0, 0.0, 1.0,
        ],
        r: [
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0,
        ],
        p: [
            header.fx, 0.0, header.cx, 0.0,
            0.0, header.fy, header.cy, 0.0,
            0.0, 0.0, 1.0, 0.0,
        ],
    })
}

/// Encode `lingtu::dds::Image` directly into `CdrWriter` without cloning `payload`.
pub fn encode_image_cdr(
    w: &mut CdrWriter<'_>,
    header: &RecordHeader,
    encoding: &str,
    frame_id: &str,
    payload: &[u8],
) -> Result<(), String> {
    let stamp = stamp_from_seconds(header.timestamp_s)?;
    stamp.encode_cdr_into(w);
    w.write_str(frame_id);
    w.write_u32(header.height);
    w.write_u32(header.width);
    w.write_str(encoding);
    w.write_bool(false);
    w.write_u32(step_for(header));
    w.write_bytes(payload);
    Ok(())
}

/// Apply configured `--output-format` and `--rotate` to one color frame.
/// Returns `(out_header, encoding, use_transformed)` where `use_transformed == true`
/// means bytes are in `transformed`.
pub fn transform_color_frame(
    header: &RecordHeader,
    payload: &[u8],
    output_format: &str,
    rotate_deg: i32,
    transformed: &mut Vec<u8>,
) -> Result<(RecordHeader, &'static str, bool), String> {
    let mut out_header = *header;
    let mut use_transformed = false;

    if output_format == "nv12" {
        let (out_w, out_h) = if header.format == FORMAT_NV12 {
            if rotate_deg != 0 {
                use_transformed = true;
                rotate_nv12(payload, header.width, header.height, rotate_deg, transformed)?
            } else {
                (header.width, header.height)
            }
        } else {
            use_transformed = true;
            packed_color_to_nv12(
                payload,
                header.width,
                header.height,
                header.format == FORMAT_BGR8,
                rotate_deg,
                transformed,
            )?
        };
        out_header.format = FORMAT_NV12;
        out_header.channels = 1;
        out_header.width = out_w;
        out_header.height = out_h;
        out_header.payload_size = if use_transformed {
            transformed.len() as u32
        } else {
            payload.len() as u32
        };
    } else if output_format == "rgb8" || output_format == "bgr8" {
        if header.format == FORMAT_NV12 {
            return Err(format!(
                "cannot convert nv12 capture stream to {output_format}"
            ));
        }
        let target_fmt = if output_format == "rgb8" {
            FORMAT_RGB8
        } else {
            FORMAT_BGR8
        };
        let swap_rb = header.format != target_fmt;
        if rotate_deg != 0 || swap_rb {
            let (out_w, out_h) = rotate_rgb_or_bgr(
                payload,
                header.width,
                header.height,
                rotate_deg,
                transformed,
                swap_rb,
            )?;
            out_header.format = target_fmt;
            out_header.channels = 3;
            out_header.width = out_w;
            out_header.height = out_h;
            out_header.payload_size = transformed.len() as u32;
            use_transformed = true;
        }
    } else if rotate_deg != 0 {
        let (out_w, out_h) = if header.format == FORMAT_NV12 {
            rotate_nv12(payload, header.width, header.height, rotate_deg, transformed)?
        } else {
            rotate_rgb_or_bgr(
                payload,
                header.width,
                header.height,
                rotate_deg,
                transformed,
                false,
            )?
        };
        out_header.width = out_w;
        out_header.height = out_h;
        out_header.payload_size = transformed.len() as u32;
        use_transformed = true;
    }

    let encoding = encoding_for(out_header.format);
    Ok((out_header, encoding, use_transformed))
}

/// Apply configured `--rotate` to one depth U16 frame.
pub fn transform_depth_frame(
    header: &RecordHeader,
    payload: &[u8],
    rotate_deg: i32,
    transformed: &mut Vec<u8>,
) -> Result<(RecordHeader, &'static str, bool), String> {
    let mut out_header = *header;
    let mut use_transformed = false;
    if rotate_deg != 0 {
        let (out_w, out_h) =
            rotate_depth_u16(payload, header.width, header.height, rotate_deg, transformed)?;
        out_header.width = out_w;
        out_header.height = out_h;
        out_header.payload_size = transformed.len() as u32;
        use_transformed = true;
    }
    let encoding = encoding_for(out_header.format);
    Ok((out_header, encoding, use_transformed))
}

/// Merge latest camera intrinsics (rotated when `rotate_deg != 0`) into a frame header for SHM metadata.
pub fn attach_calibration(
    out_header: &RecordHeader,
    last_info: Option<&RecordHeader>,
    rotate_deg: i32,
) -> Result<RecordHeader, String> {
    let Some(info) = last_info else {
        return Ok(*out_header);
    };
    if rotate_deg == 0 {
        return Ok(with_calibration_from(out_header, info));
    }
    let mut rotated = *info;
    rotate_intrinsics(&mut rotated, rotate_deg)?;
    Ok(with_calibration_from(out_header, &rotated))
}
