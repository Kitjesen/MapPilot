//! Segmented camera recording, pure-Rust MCAP index read/write, CRC32 verification, and extraction.

use std::collections::{BTreeMap, HashSet};
use std::fs;
use std::path::{Component, Path, PathBuf};

use crate::crc32::crc32_file;
use crate::mcap::{read_mcap_file, DurableFileSink, McapMetadata, McapWriter, McapWriterOptions};
use crate::path_util::{
    durable_sync_directory, durable_sync_file, generic_string, lexically_normal,
    replace_file_durable, weakly_canonical, RecError, RecResult,
};

pub const CAMERA_MCAP_PROFILE: &str = "lingtu.camera.v1";
pub const DEFAULT_COLOR_SHM: &str = "/lingtu_camera_color";
pub const DEFAULT_DEPTH_SHM: &str = "/lingtu_camera_depth";
pub const DEFAULT_COLOR_CODEC: &str = "libx264";
pub const DEFAULT_DEPTH_CODEC: &str = "ffv1";
pub const LOSSLESS_DEPTH_CODECS: &[&str] = &["ffv1", "png", "rawvideo"];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CameraFrameLayout {
    pub pixel_format: &'static str,
    pub visible_row_bytes: usize,
    pub row_count: usize,
    pub expected_payload_bytes: usize,
    pub is_depth: bool,
}
const CAMERA_SCHEMA_NAME: &str = "lingtu.recording.CameraSegment";
const CAMERA_SCHEMA: &str = r#"{
  "$schema": "https://json-schema.org/draft/2020-12/schema",
  "title": "LingTu Camera Segment",
  "type": "object",
  "required": ["version", "index", "camera_id", "relative_path", "codec", "source_encoding", "width", "height", "start_time_ns", "end_time_ns", "first_sequence", "last_sequence", "frame_count", "dropped_frames", "byte_size", "crc32", "frame_id", "fx", "fy", "cx", "cy", "depth_scale", "dist_k1", "dist_k2", "dist_p1", "dist_p2", "dist_k3"],
  "properties": {
    "version": {"const": 1},
    "index": {"type": "integer", "minimum": 0},
    "camera_id": {"type": "string"},
    "relative_path": {"type": "string"},
    "codec": {"type": "string"},
    "source_encoding": {"type": "string"},
    "width": {"type": "integer", "minimum": 1},
    "height": {"type": "integer", "minimum": 1},
    "start_time_ns": {"type": "integer", "minimum": 1},
    "end_time_ns": {"type": "integer", "minimum": 1},
    "first_sequence": {"type": "integer", "minimum": 1},
    "last_sequence": {"type": "integer", "minimum": 1},
    "frame_count": {"type": "integer", "minimum": 1},
    "dropped_frames": {"type": "integer", "minimum": 0},
    "byte_size": {"type": "integer", "minimum": 1},
    "crc32": {"type": "integer", "minimum": 0, "maximum": 4294967295},
    "frame_id": {"type": "string"},
    "fx": {"type": "number"},
    "fy": {"type": "number"},
    "cx": {"type": "number"},
    "cy": {"type": "number"},
    "depth_scale": {"type": "number", "exclusiveMinimum": 0},
    "dist_k1": {"type": "number"},
    "dist_k2": {"type": "number"},
    "dist_p1": {"type": "number"},
    "dist_p2": {"type": "number"},
    "dist_k3": {"type": "number"},
    "nominal_fps": {"type": "number", "minimum": 0},
    "frame_timestamps_ns": {"type": "array", "items": {"type": "integer", "minimum": 1}}
  },
  "additionalProperties": false
}"#;

#[derive(Clone, Debug, PartialEq)]
pub struct CameraFrame {
    pub sequence: u64,
    pub timestamp_ns: u64,
    pub width: u32,
    pub height: u32,
    pub stride: u32,
    pub encoding: String,
    pub frame_id: String,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub depth_scale: f64,
    pub dist_k1: f64,
    pub dist_k2: f64,
    pub dist_p1: f64,
    pub dist_p2: f64,
    pub dist_k3: f64,
    pub payload: Vec<u8>,
}

impl Default for CameraFrame {
    fn default() -> Self {
        Self {
            sequence: 0,
            timestamp_ns: 0,
            width: 0,
            height: 0,
            stride: 0,
            encoding: String::new(),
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
            payload: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct CameraStreamDescription {
    pub width: u32,
    pub height: u32,
    pub stride: u32,
    pub encoding: String,
    pub frame_id: String,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub depth_scale: f64,
    pub dist_k1: f64,
    pub dist_k2: f64,
    pub dist_p1: f64,
    pub dist_p2: f64,
    pub dist_k3: f64,
    pub nominal_fps: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct CameraSegment {
    pub index: u32,
    pub camera_id: String,
    pub relative_path: String,
    pub codec: String,
    pub source_encoding: String,
    pub width: u32,
    pub height: u32,
    pub start_time_ns: u64,
    pub end_time_ns: u64,
    pub first_sequence: u64,
    pub last_sequence: u64,
    pub frame_count: u64,
    pub dropped_frames: u64,
    pub byte_size: u64,
    pub crc32: u32,
    pub frame_id: String,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub depth_scale: f64,
    pub dist_k1: f64,
    pub dist_k2: f64,
    pub dist_p1: f64,
    pub dist_p2: f64,
    pub dist_k3: f64,
    pub nominal_fps: f64,
    pub frame_timestamps_ns: Vec<u64>,
}

impl Default for CameraSegment {
    fn default() -> Self {
        Self {
            index: 0,
            camera_id: String::new(),
            relative_path: String::new(),
            codec: String::new(),
            source_encoding: String::new(),
            width: 0,
            height: 0,
            start_time_ns: 0,
            end_time_ns: 0,
            first_sequence: 0,
            last_sequence: 0,
            frame_count: 0,
            dropped_frames: 0,
            byte_size: 0,
            crc32: 0,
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
            nominal_fps: 0.0,
            frame_timestamps_ns: Vec::new(),
        }
    }
}

#[derive(Clone, Debug)]
pub struct CameraRecordingOptions {
    pub session_directory: PathBuf,
    pub camera_id: String,
    pub segment_duration_ns: u64,
    pub nominal_fps: f64,
}

impl Default for CameraRecordingOptions {
    fn default() -> Self {
        Self {
            session_directory: PathBuf::new(),
            camera_id: "color".to_string(),
            segment_duration_ns: 5_000_000_000,
            nominal_fps: 30.0,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CameraVerificationIssue {
    pub path: PathBuf,
    pub message: String,
}

pub trait CameraFrameSource {
    fn next_frame(&mut self) -> RecResult<Option<CameraFrame>>;
}

pub trait CameraSegmentEncoder {
    fn codec(&self) -> String;
    fn container_extension(&self) -> String;
    fn begin(&mut self, temporary_path: &Path, stream: &CameraStreamDescription) -> RecResult<()>;
    fn write(&mut self, frame: &CameraFrame) -> RecResult<()>;
    fn finish(&mut self) -> RecResult<()>;
    fn abort(&mut self);
}

fn validate_camera_id(camera_id: &str) -> RecResult<()> {
    if camera_id.is_empty() {
        return Err(RecError::invalid_arg("camera id must not be empty"));
    }
    if !camera_id
        .bytes()
        .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
    {
        return Err(RecError::invalid_arg(
            "camera id may contain only letters, digits, '_' and '-'",
        ));
    }
    Ok(())
}

fn validate_relative_segment_path(value: &str) -> RecResult<()> {
    let path = Path::new(value);
    if value.is_empty()
        || path.is_absolute()
        || path.has_root()
        || generic_string(&lexically_normal(path)) != value
    {
        return Err(RecError::runtime(format!(
            "camera index contains an unsafe segment path: {value}"
        )));
    }
    for comp in path.components() {
        if matches!(comp, Component::ParentDir | Component::CurDir | Component::Prefix(_) | Component::RootDir) {
            return Err(RecError::runtime(format!(
                "camera index contains an unsafe segment path: {value}"
            )));
        }
    }
    Ok(())
}

pub fn is_color_encoding(encoding: &str) -> bool {
    matches!(encoding, "rgb8" | "bgr8" | "nv12")
}

pub fn is_depth_encoding(encoding: &str) -> bool {
    matches!(encoding, "16UC1" | "mono16")
}

pub fn is_supported_encoding(encoding: &str) -> bool {
    is_color_encoding(encoding) || is_depth_encoding(encoding)
}

pub fn is_lossless_depth_codec(codec: &str) -> bool {
    LOSSLESS_DEPTH_CODECS.contains(&codec)
}

pub fn validate_depth_codec(codec: &str) -> RecResult<()> {
    if is_lossless_depth_codec(codec) {
        Ok(())
    } else {
        Err(RecError::invalid_arg(format!(
            "depth stream requires a lossless 16-bit codec (ffv1, png, rawvideo); refusing '{codec}'"
        )))
    }
}

pub fn depth_frame_layout(
    encoding: &str,
    width: u32,
    height: u32,
    stride: u32,
) -> Option<CameraFrameLayout> {
    if !is_depth_encoding(encoding) || width == 0 || height == 0 {
        return None;
    }
    let visible_row_bytes = (width as usize).checked_mul(2)?;
    // 16-bit depth rows must start on 2-byte sample boundaries.
    if (stride as usize) < visible_row_bytes || stride % 2 != 0 {
        return None;
    }
    let row_count = height as usize;
    let expected_payload_bytes = (stride as usize).checked_mul(row_count)?;
    Some(CameraFrameLayout {
        pixel_format: "gray16le",
        visible_row_bytes,
        row_count,
        expected_payload_bytes,
        is_depth: true,
    })
}

pub fn frame_layout(
    encoding: &str,
    width: u32,
    height: u32,
    stride: u32,
) -> Option<CameraFrameLayout> {
    if is_depth_encoding(encoding) {
        return depth_frame_layout(encoding, width, height, stride);
    }
    if width == 0 || height == 0 {
        return None;
    }
    let (pixel_format, visible_row_bytes, row_count) = match encoding {
        "rgb8" => ("rgb24", (width as usize).checked_mul(3)?, height as usize),
        "bgr8" => ("bgr24", (width as usize).checked_mul(3)?, height as usize),
        "nv12" => {
            if width % 2 != 0 || height % 2 != 0 {
                return None;
            }
            let h = height as usize;
            ("nv12", width as usize, h.checked_add(h / 2)?)
        }
        _ => return None,
    };
    if (stride as usize) < visible_row_bytes {
        return None;
    }
    let expected_payload_bytes = (stride as usize).checked_mul(row_count)?;
    Some(CameraFrameLayout {
        pixel_format,
        visible_row_bytes,
        row_count,
        expected_payload_bytes,
        is_depth: false,
    })
}

pub fn ffmpeg_segment_args(
    codec: &str,
    input_stream: &CameraStreamDescription,
    output_path: &Path,
) -> RecResult<Vec<String>> {
    if output_path.as_os_str().is_empty()
        || codec.is_empty()
        || codec.contains('\0')
        || input_stream.width == 0
        || input_stream.height == 0
        || !is_supported_encoding(&input_stream.encoding)
        || !input_stream.nominal_fps.is_finite()
        || input_stream.nominal_fps <= 0.0
    {
        return Err(RecError::invalid_arg(
            "FFmpeg camera stream description is invalid",
        ));
    }
    let Some(layout) = frame_layout(
        &input_stream.encoding,
        input_stream.width,
        input_stream.height,
        input_stream.stride,
    ) else {
        return Err(RecError::invalid_arg(
            "FFmpeg camera stream description is invalid",
        ));
    };
    if layout.is_depth {
        validate_depth_codec(codec)?;
    } else if input_stream.width % 2 != 0 || input_stream.height % 2 != 0 {
        return Err(RecError::invalid_arg(
            "FFmpeg camera encoder uses yuv420p and requires even frame dimensions",
        ));
    }

    let video_size = format!("{}x{}", input_stream.width, input_stream.height);
    // Rust f64 formatting is always C-locale dot-decimal invariant.
    let fps = format!("{}", input_stream.nominal_fps);
    let mut args: Vec<String> = vec![
        "-hide_banner".into(),
        "-loglevel".into(),
        "error".into(),
        "-nostdin".into(),
        "-n".into(),
        "-f".into(),
        "rawvideo".into(),
        "-pixel_format".into(),
        layout.pixel_format.into(),
        "-video_size".into(),
        video_size,
        "-framerate".into(),
        fps,
        "-i".into(),
        "pipe:0".into(),
        "-an".into(),
        "-c:v".into(),
        codec.to_owned(),
    ];
    if layout.is_depth {
        if codec == "ffv1" {
            args.push("-level".into());
            args.push("3".into());
            args.push("-g".into());
            args.push("1".into());
        }
        args.push("-pix_fmt".into());
        args.push("gray16le".into());
    } else {
        if codec == "libx264" {
            args.push("-preset".into());
            args.push("ultrafast".into());
            args.push("-tune".into());
            args.push("zerolatency".into());
        }
        args.push("-pix_fmt".into());
        args.push("yuv420p".into());
    }
    args.push("-f".into());
    args.push("matroska".into());
    args.push(output_path.to_string_lossy().into_owned());
    Ok(args)
}

fn validate_frame(frame: &CameraFrame) -> RecResult<()> {
    let expected_len = frame_layout(&frame.encoding, frame.width, frame.height, frame.stride)
        .map(|l| l.expected_payload_bytes);
    let valid = frame.sequence != 0
        && frame.timestamp_ns != 0
        && expected_len == Some(frame.payload.len())
        && frame.fx.is_finite()
        && frame.fy.is_finite()
        && frame.cx.is_finite()
        && frame.cy.is_finite()
        && frame.depth_scale.is_finite()
        && frame.depth_scale > 0.0
        && frame.dist_k1.is_finite()
        && frame.dist_k2.is_finite()
        && frame.dist_p1.is_finite()
        && frame.dist_p2.is_finite()
        && frame.dist_k3.is_finite();
    if !valid {
        return Err(RecError::runtime(
            "camera frame is not a valid rgb8/bgr8/nv12/16UC1/mono16 image",
        ));
    }
    Ok(())
}

fn same_stream(stream: &CameraStreamDescription, frame: &CameraFrame) -> bool {
    stream.width == frame.width
        && stream.height == frame.height
        && stream.stride == frame.stride
        && stream.encoding == frame.encoding
        && stream.frame_id == frame.frame_id
        && stream.fx == frame.fx
        && stream.fy == frame.fy
        && stream.cx == frame.cx
        && stream.cy == frame.cy
        && stream.depth_scale == frame.depth_scale
        && stream.dist_k1 == frame.dist_k1
        && stream.dist_k2 == frame.dist_k2
        && stream.dist_p1 == frame.dist_p1
        && stream.dist_p2 == frame.dist_p2
        && stream.dist_k3 == frame.dist_k3
}

fn describe_stream(frame: &CameraFrame, nominal_fps: f64) -> CameraStreamDescription {
    CameraStreamDescription {
        width: frame.width,
        height: frame.height,
        stride: frame.stride,
        encoding: frame.encoding.clone(),
        frame_id: frame.frame_id.clone(),
        fx: frame.fx,
        fy: frame.fy,
        cx: frame.cx,
        cy: frame.cy,
        depth_scale: frame.depth_scale,
        dist_k1: frame.dist_k1,
        dist_k2: frame.dist_k2,
        dist_p1: frame.dist_p1,
        dist_p2: frame.dist_p2,
        dist_k3: frame.dist_k3,
        nominal_fps,
    }
}

fn json_escape_strict(value: &str) -> RecResult<String> {
    let mut output = String::with_capacity(value.len() + 8);
    for ch in value.chars() {
        match ch {
            '"' => output.push_str("\\\""),
            '\\' => output.push_str("\\\\"),
            '\u{0008}' => output.push_str("\\b"),
            '\u{000C}' => output.push_str("\\f"),
            '\n' => output.push_str("\\n"),
            '\r' => output.push_str("\\r"),
            '\t' => output.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                return Err(RecError::runtime(
                    "camera index string contains a control character",
                ));
            }
            c => output.push(c),
        }
    }
    Ok(output)
}

fn format_time(value: u64, string_times: bool) -> String {
    if string_times {
        format!("\"{value}\"")
    } else {
        value.to_string()
    }
}

pub(crate) fn segment_json(segment: &CameraSegment, string_times: bool) -> RecResult<String> {
    let mut timestamps = String::from("[");
    for (i, &ts) in segment.frame_timestamps_ns.iter().enumerate() {
        if i > 0 {
            timestamps.push(',');
        }
        timestamps.push_str(&format_time(ts, string_times));
    }
    timestamps.push(']');

    let timing_suffix = if string_times {
        let mode = if segment.frame_timestamps_ns.is_empty() {
            "segment_cfr_estimate"
        } else {
            "frame_timestamp_index"
        };
        format!(",\"timing\":\"{mode}\"")
    } else {
        String::new()
    };

    Ok(format!(
        "{{\"version\":1,\"index\":{},\"camera_id\":\"{}\",\"relative_path\":\"{}\",\"codec\":\"{}\",\"source_encoding\":\"{}\",\"width\":{},\"height\":{},\"start_time_ns\":{},\"end_time_ns\":{},\"first_sequence\":{},\"last_sequence\":{},\"frame_count\":{},\"dropped_frames\":{},\"byte_size\":{},\"crc32\":{},\"frame_id\":\"{}\",\"fx\":{},\"fy\":{},\"cx\":{},\"cy\":{},\"depth_scale\":{},\"dist_k1\":{},\"dist_k2\":{},\"dist_p1\":{},\"dist_p2\":{},\"dist_k3\":{},\"nominal_fps\":{},\"frame_timestamps_ns\":{}{}}}",
        segment.index,
        json_escape_strict(&segment.camera_id)?,
        json_escape_strict(&segment.relative_path)?,
        json_escape_strict(&segment.codec)?,
        json_escape_strict(&segment.source_encoding)?,
        segment.width,
        segment.height,
        format_time(segment.start_time_ns, string_times),
        format_time(segment.end_time_ns, string_times),
        segment.first_sequence,
        segment.last_sequence,
        segment.frame_count,
        segment.dropped_frames,
        segment.byte_size,
        segment.crc32,
        json_escape_strict(&segment.frame_id)?,
        segment.fx,
        segment.fy,
        segment.cx,
        segment.cy,
        segment.depth_scale,
        segment.dist_k1,
        segment.dist_k2,
        segment.dist_p1,
        segment.dist_p2,
        segment.dist_k3,
        segment.nominal_fps,
        timestamps,
        timing_suffix
    ))
}

struct JsonCursor<'a> {
    input: &'a [u8],
    pos: usize,
}

impl<'a> JsonCursor<'a> {
    fn new(input: &'a str) -> Self {
        Self {
            input: input.as_bytes(),
            pos: 0,
        }
    }

    fn literal(&mut self, expected: &str) -> RecResult<()> {
        let exp = expected.as_bytes();
        if self.input.len().saturating_sub(self.pos) < exp.len()
            || &self.input[self.pos..self.pos + exp.len()] != exp
        {
            return Err(RecError::runtime("camera index JSON is malformed"));
        }
        self.pos += exp.len();
        Ok(())
    }

    fn consume(&mut self, token: &str) -> bool {
        let exp = token.as_bytes();
        if self.input.len().saturating_sub(self.pos) < exp.len()
            || &self.input[self.pos..self.pos + exp.len()] != exp
        {
            return false;
        }
        self.pos += exp.len();
        true
    }

    fn string_value(&mut self) -> RecResult<String> {
        self.literal("\"")?;
        let mut out = Vec::new();
        while self.pos < self.input.len() {
            let ch = self.input[self.pos];
            self.pos += 1;
            if ch == b'"' {
                return String::from_utf8(out)
                    .map_err(|_| RecError::runtime("camera index JSON string is invalid UTF-8"));
            }
            if ch != b'\\' {
                if ch < 0x20 {
                    return Err(RecError::runtime(
                        "camera index JSON string contains a control character",
                    ));
                }
                out.push(ch);
                continue;
            }
            if self.pos == self.input.len() {
                return Err(RecError::runtime(
                    "camera index JSON has a truncated escape",
                ));
            }
            let esc = self.input[self.pos];
            self.pos += 1;
            match esc {
                b'"' => out.push(b'"'),
                b'\\' => out.push(b'\\'),
                b'b' => out.push(0x08),
                b'f' => out.push(0x0C),
                b'n' => out.push(b'\n'),
                b'r' => out.push(b'\r'),
                b't' => out.push(b'\t'),
                _ => {
                    return Err(RecError::runtime(
                        "camera index JSON uses an unsupported escape",
                    ));
                }
            }
        }
        Err(RecError::runtime(
            "camera index JSON has an unterminated string",
        ))
    }

    fn unsigned_value(&mut self) -> RecResult<u64> {
        let start = self.pos;
        while self.pos < self.input.len() && self.input[self.pos].is_ascii_digit() {
            self.pos += 1;
        }
        if start == self.pos {
            return Err(RecError::runtime("camera index JSON integer is missing"));
        }
        let s = std::str::from_utf8(&self.input[start..self.pos])
            .map_err(|_| RecError::runtime("camera index JSON integer is invalid"))?;
        s.parse::<u64>()
            .map_err(|_| RecError::runtime("camera index JSON integer overflows uint64"))
    }

    fn double_value(&mut self) -> RecResult<f64> {
        let start = self.pos;
        if self.pos < self.input.len()
            && (self.input[self.pos] == b'-' || self.input[self.pos] == b'+')
        {
            self.pos += 1;
        }
        while self.pos < self.input.len() && self.input[self.pos].is_ascii_digit() {
            self.pos += 1;
        }
        if self.pos < self.input.len() && self.input[self.pos] == b'.' {
            self.pos += 1;
            while self.pos < self.input.len() && self.input[self.pos].is_ascii_digit() {
                self.pos += 1;
            }
        }
        if self.pos < self.input.len()
            && (self.input[self.pos] == b'e' || self.input[self.pos] == b'E')
        {
            self.pos += 1;
            if self.pos < self.input.len()
                && (self.input[self.pos] == b'-' || self.input[self.pos] == b'+')
            {
                self.pos += 1;
            }
            while self.pos < self.input.len() && self.input[self.pos].is_ascii_digit() {
                self.pos += 1;
            }
        }
        if start == self.pos {
            return Err(RecError::runtime("camera index JSON number is missing"));
        }
        let s = std::str::from_utf8(&self.input[start..self.pos])
            .map_err(|_| RecError::runtime("camera index JSON number is invalid"))?;
        let val = s
            .parse::<f64>()
            .map_err(|_| RecError::runtime("camera index JSON number is invalid"))?;
        if !val.is_finite() {
            return Err(RecError::runtime("camera index JSON number is invalid"));
        }
        Ok(val)
    }

    fn at_end(&self) -> bool {
        self.pos == self.input.len()
    }
}

fn narrow_u32(value: u64, field: &str) -> RecResult<u32> {
    u32::try_from(value)
        .map_err(|_| RecError::runtime(format!("camera index {field} is out of range")))
}

pub(crate) fn parse_segment_json(json: &str) -> RecResult<CameraSegment> {
    let mut cursor = JsonCursor::new(json);
    let mut segment = CameraSegment::default();

    cursor.literal("{\"version\":")?;
    if cursor.unsigned_value()? != 1 {
        return Err(RecError::runtime("unsupported camera index version"));
    }
    cursor.literal(",\"index\":")?;
    segment.index = narrow_u32(cursor.unsigned_value()?, "index")?;
    cursor.literal(",\"camera_id\":")?;
    segment.camera_id = cursor.string_value()?;
    cursor.literal(",\"relative_path\":")?;
    segment.relative_path = cursor.string_value()?;
    cursor.literal(",\"codec\":")?;
    segment.codec = cursor.string_value()?;
    cursor.literal(",\"source_encoding\":")?;
    segment.source_encoding = cursor.string_value()?;
    cursor.literal(",\"width\":")?;
    segment.width = narrow_u32(cursor.unsigned_value()?, "width")?;
    cursor.literal(",\"height\":")?;
    segment.height = narrow_u32(cursor.unsigned_value()?, "height")?;
    cursor.literal(",\"start_time_ns\":")?;
    segment.start_time_ns = cursor.unsigned_value()?;
    cursor.literal(",\"end_time_ns\":")?;
    segment.end_time_ns = cursor.unsigned_value()?;
    cursor.literal(",\"first_sequence\":")?;
    segment.first_sequence = cursor.unsigned_value()?;
    cursor.literal(",\"last_sequence\":")?;
    segment.last_sequence = cursor.unsigned_value()?;
    cursor.literal(",\"frame_count\":")?;
    segment.frame_count = cursor.unsigned_value()?;
    cursor.literal(",\"dropped_frames\":")?;
    segment.dropped_frames = cursor.unsigned_value()?;
    cursor.literal(",\"byte_size\":")?;
    segment.byte_size = cursor.unsigned_value()?;
    cursor.literal(",\"crc32\":")?;
    segment.crc32 = narrow_u32(cursor.unsigned_value()?, "crc32")?;
    cursor.literal(",\"frame_id\":")?;
    segment.frame_id = cursor.string_value()?;
    cursor.literal(",\"fx\":")?;
    segment.fx = cursor.double_value()?;
    cursor.literal(",\"fy\":")?;
    segment.fy = cursor.double_value()?;
    cursor.literal(",\"cx\":")?;
    segment.cx = cursor.double_value()?;
    cursor.literal(",\"cy\":")?;
    segment.cy = cursor.double_value()?;
    cursor.literal(",\"depth_scale\":")?;
    segment.depth_scale = cursor.double_value()?;
    cursor.literal(",\"dist_k1\":")?;
    segment.dist_k1 = cursor.double_value()?;
    cursor.literal(",\"dist_k2\":")?;
    segment.dist_k2 = cursor.double_value()?;
    cursor.literal(",\"dist_p1\":")?;
    segment.dist_p1 = cursor.double_value()?;
    cursor.literal(",\"dist_p2\":")?;
    segment.dist_p2 = cursor.double_value()?;
    cursor.literal(",\"dist_k3\":")?;
    segment.dist_k3 = cursor.double_value()?;
    if cursor.consume(",\"nominal_fps\":") {
        segment.nominal_fps = cursor.double_value()?;
        cursor.literal(",\"frame_timestamps_ns\":[")?;
        if !cursor.consume("]") {
            loop {
                segment.frame_timestamps_ns.push(cursor.unsigned_value()?);
                if !cursor.consume(",") {
                    break;
                }
            }
            cursor.literal("]")?;
        }
    }
    cursor.literal("}")?;
    if !cursor.at_end() {
        return Err(RecError::runtime("camera index JSON has trailing data"));
    }

    validate_camera_id(&segment.camera_id)
        .map_err(|e| RecError::runtime(e.message().to_string()))?;
    validate_relative_segment_path(&segment.relative_path)?;
    if segment.codec.is_empty()
        || !is_supported_encoding(&segment.source_encoding)
        || segment.width == 0
        || segment.height == 0
        || segment.start_time_ns == 0
        || segment.end_time_ns < segment.start_time_ns
        || segment.frame_count == 0
        || segment.byte_size == 0
        || segment.first_sequence == 0
        || segment.last_sequence < segment.first_sequence
        || segment.frame_id.is_empty()
        || segment.depth_scale <= 0.0
    {
        return Err(RecError::runtime(
            "camera index segment metadata is invalid",
        ));
    }
    if !segment.frame_timestamps_ns.is_empty() {
        let sorted = segment
            .frame_timestamps_ns
            .windows(2)
            .all(|w| w[0] <= w[1]);
        if segment.nominal_fps <= 0.0
            || segment.frame_timestamps_ns.len() as u64 != segment.frame_count
            || segment.frame_timestamps_ns.first().copied() != Some(segment.start_time_ns)
            || segment.frame_timestamps_ns.last().copied() != Some(segment.end_time_ns)
            || !sorted
        {
            return Err(RecError::runtime(
                "camera frame timestamp index is inconsistent",
            ));
        }
    }
    Ok(segment)
}

fn write_camera_segment_index(index_path: &Path, segments: &[CameraSegment]) -> RecResult<()> {
    if segments.is_empty() {
        return Err(RecError::runtime(
            "cannot write an empty camera segment index",
        ));
    }
    let mut temp_os = index_path.as_os_str().to_os_string();
    temp_os.push(".tmp");
    let temporary_path = PathBuf::from(temp_os);
    if index_path.exists() || temporary_path.exists() {
        return Err(RecError::runtime(format!(
            "camera MCAP index or temporary file already exists: {}",
            index_path.display()
        )));
    }

    let sink = DurableFileSink::create(&temporary_path).map_err(|e| {
        RecError::runtime(format!(
            "failed to open camera MCAP temporary file: {}: {e}",
            temporary_path.display()
        ))
    })?;
    let options = McapWriterOptions::new(
        CAMERA_MCAP_PROFILE,
        "lingtu-camera-recorder/0.1",
        64 * 1024,
    );
    let mut writer = McapWriter::open(sink, options).map_err(|e| {
        RecError::runtime(format!("failed to initialize camera MCAP writer: {e}"))
    })?;

    let schema_id = writer.add_schema(
        CAMERA_SCHEMA_NAME,
        "jsonschema",
        CAMERA_SCHEMA.as_bytes().to_vec(),
    );
    let camera_id = &segments[0].camera_id;
    let topic = format!("/camera/{camera_id}/segments");
    let mut chan_meta = BTreeMap::new();
    chan_meta.insert("lingtu.camera_id".to_string(), camera_id.clone());
    chan_meta.insert("lingtu.format_version".to_string(), "1".to_string());
    chan_meta.insert(
        "lingtu.payload_location".to_string(),
        "external-segment".to_string(),
    );
    let channel_id = writer.add_channel(schema_id, topic, "json", chan_meta);

    let mut session_meta = BTreeMap::new();
    session_meta.insert("format".to_string(), "segmented-video-index".to_string());
    session_meta.insert("profile".to_string(), CAMERA_MCAP_PROFILE.to_string());
    writer
        .write_metadata(&McapMetadata {
            name: "lingtu.camera.session".to_string(),
            metadata: session_meta,
        })
        .map_err(|e| RecError::runtime(format!("failed to write camera MCAP metadata: {e}")))?;

    for (idx, segment) in segments.iter().enumerate() {
        let json = segment_json(segment, false)?;
        writer
            .write_message(
                channel_id,
                (idx + 1) as u32,
                segment.end_time_ns,
                segment.start_time_ns,
                json.as_bytes(),
            )
            .map_err(|e| RecError::runtime(format!("failed to write camera MCAP message: {e}")))?;
    }

    writer
        .close()
        .map_err(|e| RecError::runtime(format!("failed to close camera MCAP index: {e}")))?;
    replace_file_durable(&temporary_path, index_path)
        .map_err(|e| RecError::runtime(format!("failed to promote camera MCAP index: {e}")))?;
    Ok(())
}

fn camera_prefix(camera_id: &str) -> String {
    if camera_id.starts_with("camera_") {
        camera_id.to_owned()
    } else {
        format!("camera_{camera_id}")
    }
}

fn segment_stem(camera_id: &str, index: u32) -> String {
    if camera_id == "color" {
        return format!("{index:06}");
    }
    let short_id = camera_id.strip_prefix("camera_").unwrap_or(camera_id);
    if short_id.is_empty() {
        format!("{index:06}")
    } else {
        format!("{short_id}_{index:06}")
    }
}

pub fn camera_index_path(session_directory: &Path, camera_id: &str) -> RecResult<PathBuf> {
    validate_camera_id(camera_id)?;
    if session_directory.as_os_str().is_empty() {
        return Err(RecError::invalid_arg(
            "camera session directory must not be empty",
        ));
    }
    Ok(session_directory.join(format!("{}.mcap", camera_prefix(camera_id))))
}

pub fn resolve_camera_segment_path(index_path: &Path, relative_path: &str) -> RecResult<PathBuf> {
    validate_relative_segment_path(relative_path)?;
    let parent = match index_path.parent() {
        Some(p) if !p.as_os_str().is_empty() => p.to_path_buf(),
        _ => std::env::current_dir()
            .map_err(|e| RecError::runtime(format!("failed to read current directory: {e}")))?,
    };
    let root = weakly_canonical(&parent)
        .map_err(|e| RecError::runtime(format!("failed to canonicalize session root: {e}")))?;
    let candidate = weakly_canonical(&parent.join(relative_path)).map_err(|e| {
        RecError::runtime(format!("failed to canonicalize camera segment path: {e}"))
    })?;

    let root_comps: Vec<Component<'_>> = root.components().collect();
    let cand_comps: Vec<Component<'_>> = candidate.components().collect();
    if cand_comps.len() <= root_comps.len() {
        if cand_comps == root_comps {
            return Err(RecError::runtime(
                "camera segment path resolves to the session directory",
            ));
        }
        return Err(RecError::runtime(format!(
            "camera segment path escapes the session directory: {relative_path}"
        )));
    }
    for (r, c) in root_comps.iter().zip(cand_comps.iter()) {
        if r != c {
            return Err(RecError::runtime(format!(
                "camera segment path escapes the session directory: {relative_path}"
            )));
        }
    }
    Ok(candidate)
}

pub fn validate_camera_recorder_config(
    options: &CameraRecordingOptions,
    codec: &str,
    container_extension: &str,
) -> RecResult<()> {
    validate_camera_id(&options.camera_id)?;
    if options.session_directory.as_os_str().is_empty()
        || options.segment_duration_ns == 0
        || !options.nominal_fps.is_finite()
        || options.nominal_fps <= 0.0
    {
        return Err(RecError::invalid_arg(
            "camera recording options are invalid",
        ));
    }
    if codec.is_empty()
        || container_extension.len() < 2
        || !container_extension.starts_with('.')
        || container_extension[1..].contains('/')
        || container_extension[1..].contains('\\')
    {
        return Err(RecError::invalid_arg(
            "camera encoder codec or container extension is invalid",
        ));
    }
    Ok(())
}

pub fn record_camera_segments<S: CameraFrameSource, E: CameraSegmentEncoder>(
    options: &CameraRecordingOptions,
    source: &mut S,
    encoder: &mut E,
) -> RecResult<Vec<CameraSegment>> {
    let codec = encoder.codec();
    let extension = encoder.container_extension();
    validate_camera_recorder_config(options, &codec, &extension)?;

    let index_path = camera_index_path(&options.session_directory, &options.camera_id)?;
    let mut index_tmp_os = index_path.as_os_str().to_os_string();
    index_tmp_os.push(".tmp");
    if index_path.exists() || Path::new(&index_tmp_os).exists() {
        return Err(RecError::runtime(format!(
            "camera recording index already exists: {}",
            index_path.display()
        )));
    }
    let prefix = camera_prefix(&options.camera_id);
    let segment_directory = options.session_directory.join(&prefix);
    fs::create_dir_all(&segment_directory).map_err(|e| {
        RecError::runtime(format!(
            "failed to create camera segment directory {}: {e}",
            segment_directory.display()
        ))
    })?;

    let mut segments: Vec<CameraSegment> = Vec::new();
    let mut active = CameraSegment::default();
    let mut active_stream: Option<CameraStreamDescription> = None;
    let mut active_final_path = PathBuf::new();
    let mut active_temporary_path = PathBuf::new();
    let mut encoder_open = false;
    let mut previous_timestamp: u64 = 0;
    let mut previous_sequence: u64 = 0;

    let run = (|| -> RecResult<()> {
        let finish_segment = |encoder: &mut E,
                              encoder_open: &mut bool,
                              active: &mut CameraSegment,
                              active_temporary_path: &Path,
                              active_final_path: &Path,
                              segments: &mut Vec<CameraSegment>|
         -> RecResult<()> {
            if !*encoder_open {
                return Ok(());
            }
            encoder.finish()?;
            *encoder_open = false;
            if !active_temporary_path.exists() {
                return Err(RecError::runtime(
                    "camera encoder did not create its temporary segment",
                ));
            }
            active.byte_size = fs::metadata(active_temporary_path)
                .map_err(|e| {
                    RecError::runtime(format!("failed to stat temporary camera segment: {e}"))
                })?
                .len();
            if active.byte_size == 0 {
                return Err(RecError::runtime(
                    "camera encoder produced an empty segment",
                ));
            }
            active.crc32 = crc32_file(active_temporary_path).map_err(|e| {
                RecError::runtime(format!(
                    "failed to open camera segment for checksum: {}: {e}",
                    active_temporary_path.display()
                ))
            })?;
            durable_sync_file(active_temporary_path).map_err(|e| {
                RecError::runtime(format!(
                    "failed to durably sync camera segment: {}: {e}",
                    active_temporary_path.display()
                ))
            })?;
            fs::rename(active_temporary_path, active_final_path).map_err(|e| {
                RecError::runtime(format!("failed to promote camera segment: {e}"))
            })?;
            if let Some(parent) = active_final_path.parent() {
                durable_sync_directory(parent).map_err(|e| {
                    RecError::runtime(format!(
                        "failed to durably sync camera directory: {}: {e}",
                        parent.display()
                    ))
                })?;
            }
            segments.push(active.clone());
            Ok(())
        };

        while let Some(frame) = source.next_frame()? {
            validate_frame(&frame)?;
            if previous_timestamp != 0 && frame.timestamp_ns < previous_timestamp {
                return Err(RecError::runtime("camera frame timestamp regressed"));
            }
            if previous_sequence != 0 && frame.sequence <= previous_sequence {
                return Err(RecError::runtime(
                    "camera frame sequence did not increase",
                ));
            }

            let elapsed = encoder_open
                && frame.timestamp_ns - active.start_time_ns >= options.segment_duration_ns;
            let changed = encoder_open
                && active_stream
                    .as_ref()
                    .map(|s| !same_stream(s, &frame))
                    .unwrap_or(false);
            if elapsed || changed {
                finish_segment(
                    encoder,
                    &mut encoder_open,
                    &mut active,
                    &active_temporary_path,
                    &active_final_path,
                    &mut segments,
                )?;
            }

            if !encoder_open {
                if is_depth_encoding(&frame.encoding) {
                    validate_depth_codec(&codec)?;
                }
                active = CameraSegment::default();
                active.index = segments.len() as u32;
                active.camera_id = options.camera_id.clone();
                active.codec = encoder.codec();
                active.source_encoding = frame.encoding.clone();
                active.width = frame.width;
                active.height = frame.height;
                active.start_time_ns = frame.timestamp_ns;
                active.end_time_ns = frame.timestamp_ns;
                active.first_sequence = frame.sequence;
                active.last_sequence = frame.sequence;
                active.frame_id = frame.frame_id.clone();
                active.fx = frame.fx;
                active.fy = frame.fy;
                active.cx = frame.cx;
                active.cy = frame.cy;
                active.depth_scale = frame.depth_scale;
                active.dist_k1 = frame.dist_k1;
                active.dist_k2 = frame.dist_k2;
                active.dist_p1 = frame.dist_p1;
                active.dist_p2 = frame.dist_p2;
                active.dist_k3 = frame.dist_k3;
                active.nominal_fps = options.nominal_fps;
                let stem = segment_stem(&options.camera_id, active.index);
                active.relative_path = format!(
                    "{}/{}{}",
                    prefix,
                    stem,
                    encoder.container_extension()
                );
                active_final_path = resolve_camera_segment_path(&index_path, &active.relative_path)?;
                let mut seg_tmp_os = active_final_path.as_os_str().to_os_string();
                seg_tmp_os.push(".tmp");
                active_temporary_path = PathBuf::from(seg_tmp_os);
                if active_final_path.exists() || active_temporary_path.exists() {
                    return Err(RecError::runtime(format!(
                        "camera segment output already exists: {}",
                        active_final_path.display()
                    )));
                }
                let stream = describe_stream(&frame, options.nominal_fps);
                encoder.begin(&active_temporary_path, &stream)?;
                active_stream = Some(stream);
                encoder_open = true;
            }

            if previous_sequence != 0 && frame.sequence > previous_sequence + 1 {
                active.dropped_frames += frame.sequence - previous_sequence - 1;
            }
            encoder.write(&frame)?;
            active.frame_count += 1;
            active.frame_timestamps_ns.push(frame.timestamp_ns);
            active.end_time_ns = frame.timestamp_ns;
            active.last_sequence = frame.sequence;
            previous_timestamp = frame.timestamp_ns;
            previous_sequence = frame.sequence;
        }

        finish_segment(
            encoder,
            &mut encoder_open,
            &mut active,
            &active_temporary_path,
            &active_final_path,
            &mut segments,
        )
    })();

    if let Err(err) = run {
        if encoder_open {
            encoder.abort();
        }
        return Err(err);
    }

    if segments.is_empty() {
        return Err(RecError::runtime("camera source produced no frames"));
    }
    write_camera_segment_index(&index_path, &segments)?;
    Ok(segments)
}

pub fn read_camera_segment_index(index_path: &Path) -> RecResult<Vec<CameraSegment>> {
    let parsed = read_mcap_file(index_path)
        .map_err(|e| RecError::runtime(format!("failed to open camera MCAP index: {e}")))?;
    if parsed.header.profile != CAMERA_MCAP_PROFILE {
        return Err(RecError::runtime("MCAP profile is not lingtu.camera.v1"));
    }

    let mut segments: Vec<CameraSegment> = Vec::new();
    let mut paths: HashSet<String> = HashSet::new();
    let mut camera_id = String::new();

    for msg in &parsed.messages {
        let Some(channel) = parsed.channels.get(&msg.channel_id) else {
            return Err(RecError::runtime(
                "camera MCAP index has an unexpected channel or schema",
            ));
        };
        let Some(schema) = parsed.schemas.get(&channel.schema_id) else {
            return Err(RecError::runtime(
                "camera MCAP index has an unexpected channel or schema",
            ));
        };
        if channel.message_encoding != "json"
            || schema.name != CAMERA_SCHEMA_NAME
            || schema.encoding != "jsonschema"
        {
            return Err(RecError::runtime(
                "camera MCAP index has an unexpected channel or schema",
            ));
        }
        let Some(chan_camera_id) = channel.metadata.get("lingtu.camera_id") else {
            return Err(RecError::runtime(
                "camera MCAP channel is missing camera id metadata",
            ));
        };
        if camera_id.is_empty() {
            camera_id = chan_camera_id.clone();
            validate_camera_id(&camera_id)
                .map_err(|e| RecError::runtime(e.message().to_string()))?;
        } else if &camera_id != chan_camera_id {
            return Err(RecError::runtime(
                "camera MCAP index contains multiple camera ids",
            ));
        }
        let expected_topic = format!("/camera/{camera_id}/segments");
        if channel.topic != expected_topic {
            return Err(RecError::runtime(
                "camera MCAP topic does not match camera id",
            ));
        }

        let json = std::str::from_utf8(&msg.data)
            .map_err(|_| RecError::runtime("camera index JSON is not valid UTF-8"))?;
        let segment = parse_segment_json(json)?;
        if segment.camera_id != camera_id
            || (segment.index as usize) != segments.len()
            || !paths.insert(segment.relative_path.clone())
            || segments
                .last()
                .map(|prev| segment.start_time_ns < prev.start_time_ns)
                .unwrap_or(false)
        {
            return Err(RecError::runtime(
                "camera MCAP segment ordering or identity is invalid",
            ));
        }
        segments.push(segment);
    }

    if segments.is_empty() {
        return Err(RecError::runtime("camera MCAP index contains no segments"));
    }
    Ok(segments)
}

pub fn verify_camera_segments(index_path: &Path) -> RecResult<Vec<CameraVerificationIssue>> {
    let mut issues = Vec::new();
    for segment in read_camera_segment_index(index_path)? {
        let path = resolve_camera_segment_path(index_path, &segment.relative_path)?;
        let meta = match fs::metadata(&path) {
            Ok(m) if m.is_file() => m,
            Ok(_) | Err(_) => {
                issues.push(CameraVerificationIssue {
                    path,
                    message: "segment file is missing or is not a regular file".to_string(),
                });
                continue;
            }
        };
        if meta.len() != segment.byte_size {
            issues.push(CameraVerificationIssue {
                path,
                message: "segment byte size differs from the MCAP index".to_string(),
            });
            continue;
        }
        match crc32_file(&path) {
            Ok(actual) if actual == segment.crc32 => {}
            Ok(_) => {
                issues.push(CameraVerificationIssue {
                    path,
                    message: "segment CRC32 differs from the MCAP index".to_string(),
                });
            }
            Err(err) => {
                issues.push(CameraVerificationIssue {
                    path,
                    message: err.to_string(),
                });
            }
        }
    }
    Ok(issues)
}

pub fn extract_camera_window(
    index_path: &Path,
    output_directory: &Path,
    start_time_ns: u64,
    end_time_ns: u64,
) -> RecResult<Vec<PathBuf>> {
    if output_directory.as_os_str().is_empty() || start_time_ns > end_time_ns {
        return Err(RecError::invalid_arg(
            "camera extraction window or output directory is invalid",
        ));
    }
    fs::create_dir_all(output_directory).map_err(|e| {
        RecError::runtime(format!(
            "failed to create camera extraction directory {}: {e}",
            output_directory.display()
        ))
    })?;

    let mut extracted = Vec::new();
    for segment in read_camera_segment_index(index_path)? {
        if segment.end_time_ns < start_time_ns || segment.start_time_ns > end_time_ns {
            continue;
        }
        let source = resolve_camera_segment_path(index_path, &segment.relative_path)?;
        let valid = fs::metadata(&source)
            .map(|m| m.is_file() && m.len() == segment.byte_size)
            .unwrap_or(false)
            && crc32_file(&source).map(|c| c == segment.crc32).unwrap_or(false);
        if !valid {
            return Err(RecError::runtime(format!(
                "camera segment failed verification before extraction: {}",
                source.display()
            )));
        }
        let filename = source.file_name().ok_or_else(|| {
            RecError::runtime(format!("camera segment has no filename: {}", source.display()))
        })?;
        let destination = output_directory.join(filename);
        if destination.exists() {
            return Err(RecError::runtime(format!(
                "camera extraction output already exists: {}",
                destination.display()
            )));
        }
        fs::copy(&source, &destination).map_err(|e| {
            RecError::runtime(format!(
                "failed to copy camera segment {}: {e}",
                source.display()
            ))
        })?;
        extracted.push(destination);
    }
    Ok(extracted)
}

pub fn camera_segment_index_json(
    index_path: &Path,
    selected: Option<usize>,
) -> RecResult<String> {
    let segments = read_camera_segment_index(index_path)?;
    if let Some(sel) = selected {
        if sel >= segments.len() {
            return Err(RecError::runtime("camera segment index is out of range"));
        }
    }
    let mut output = format!(
        "{{\"version\":1,\"ok\":true,\"mode\":\"camera-info\",\"camera_id\":\"{}\",\"segments\":[",
        json_escape_strict(&segments[0].camera_id)?
    );
    let mut first = true;
    for segment in &segments {
        if let Some(sel) = selected {
            if sel != (segment.index as usize) {
                continue;
            }
        }
        if !first {
            output.push(',');
        }
        first = false;
        if selected.is_some() {
            output.push_str(&segment_json(segment, true)?);
        } else {
            let timing = if segment.frame_timestamps_ns.is_empty() {
                "segment_cfr_estimate"
            } else {
                "frame_timestamp_index"
            };
            output.push_str(&format!(
                "{{\"index\":{},\"relative_path\":\"{}\",\"start_time_ns\":\"{}\",\"end_time_ns\":\"{}\",\"frame_count\":{},\"dropped_frames\":{},\"nominal_fps\":{},\"timing\":\"{}\"}}",
                segment.index,
                json_escape_strict(&segment.relative_path)?,
                segment.start_time_ns,
                segment.end_time_ns,
                segment.frame_count,
                segment.dropped_frames,
                segment.nominal_fps,
                timing
            ));
        }
    }
    output.push_str("]}");
    Ok(output)
}
