//! LTOB v2 camera capture wire protocol framing, validation, and absolute-deadline reads.

use std::time::{Duration, Instant};

pub const RECORD_MAGIC: [u8; 4] = *b"LTOB";
pub const WIRE_BYTE_ORDER: &str = "little-endian";
pub const RECORD_VERSION: u16 = 2;
pub const RECORD_HEADER_SIZE: usize = 116;

pub const KIND_INTRINSICS: u16 = 1;
pub const KIND_COLOR: u16 = 2;
pub const KIND_DEPTH: u16 = 3;

pub const FORMAT_UNKNOWN: u32 = 0;
pub const FORMAT_RGB8: u32 = 1;
pub const FORMAT_BGR8: u32 = 2;
pub const FORMAT_DEPTH_U16: u32 = 3;
pub const FORMAT_NV12: u32 = 4;

pub const DEPTH_SCALE_M: f64 = 0.001;
pub const MAX_DIMENSION: u32 = 16_384;
pub const MAX_PAYLOAD_BYTES: u32 = 128 * 1024 * 1024;
pub const MAX_TIMESTAMP_S: f64 = i32::MAX as f64;
pub const MIN_TIMEOUT_MS: i32 = 1;
pub const MAX_TIMEOUT_MS: i32 = 60_000;

/// Packed 116-byte little-endian header emitted by `orbbec_capture` and `realsense_capture`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RecordHeader {
    pub magic: [u8; 4],
    pub version: u16,
    pub kind: u16,
    pub width: u32,
    pub height: u32,
    pub channels: u32,
    pub format: u32,
    pub timestamp_s: f64,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub depth_scale_m: f64,
    pub payload_size: u32,
    pub dist_k1: f64,
    pub dist_k2: f64,
    pub dist_p1: f64,
    pub dist_p2: f64,
    pub dist_k3: f64,
}

impl Default for RecordHeader {
    fn default() -> Self {
        Self::new(0)
    }
}

impl RecordHeader {
    pub fn new(kind: u16) -> Self {
        Self {
            magic: RECORD_MAGIC,
            version: RECORD_VERSION,
            kind,
            width: 0,
            height: 0,
            channels: 0,
            format: FORMAT_UNKNOWN,
            timestamp_s: 0.0,
            fx: 0.0,
            fy: 0.0,
            cx: 0.0,
            cy: 0.0,
            depth_scale_m: DEPTH_SCALE_M,
            payload_size: 0,
            dist_k1: 0.0,
            dist_k2: 0.0,
            dist_p1: 0.0,
            dist_p2: 0.0,
            dist_k3: 0.0,
        }
    }

    pub fn from_le_bytes(b: &[u8; RECORD_HEADER_SIZE]) -> Self {
        let u16_at = |o: usize| u16::from_le_bytes([b[o], b[o + 1]]);
        let u32_at = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
        let f64_at = |o: usize| {
            f64::from_le_bytes([
                b[o],
                b[o + 1],
                b[o + 2],
                b[o + 3],
                b[o + 4],
                b[o + 5],
                b[o + 6],
                b[o + 7],
            ])
        };
        Self {
            magic: [b[0], b[1], b[2], b[3]],
            version: u16_at(4),
            kind: u16_at(6),
            width: u32_at(8),
            height: u32_at(12),
            channels: u32_at(16),
            format: u32_at(20),
            timestamp_s: f64_at(24),
            fx: f64_at(32),
            fy: f64_at(40),
            cx: f64_at(48),
            cy: f64_at(56),
            depth_scale_m: f64_at(64),
            payload_size: u32_at(72),
            dist_k1: f64_at(76),
            dist_k2: f64_at(84),
            dist_p1: f64_at(92),
            dist_p2: f64_at(100),
            dist_k3: f64_at(108),
        }
    }

    pub fn to_le_bytes(&self) -> [u8; RECORD_HEADER_SIZE] {
        let mut b = [0u8; RECORD_HEADER_SIZE];
        b[0..4].copy_from_slice(&self.magic);
        b[4..6].copy_from_slice(&self.version.to_le_bytes());
        b[6..8].copy_from_slice(&self.kind.to_le_bytes());
        b[8..12].copy_from_slice(&self.width.to_le_bytes());
        b[12..16].copy_from_slice(&self.height.to_le_bytes());
        b[16..20].copy_from_slice(&self.channels.to_le_bytes());
        b[20..24].copy_from_slice(&self.format.to_le_bytes());
        b[24..32].copy_from_slice(&self.timestamp_s.to_le_bytes());
        b[32..40].copy_from_slice(&self.fx.to_le_bytes());
        b[40..48].copy_from_slice(&self.fy.to_le_bytes());
        b[48..56].copy_from_slice(&self.cx.to_le_bytes());
        b[56..64].copy_from_slice(&self.cy.to_le_bytes());
        b[64..72].copy_from_slice(&self.depth_scale_m.to_le_bytes());
        b[72..76].copy_from_slice(&self.payload_size.to_le_bytes());
        b[76..84].copy_from_slice(&self.dist_k1.to_le_bytes());
        b[84..92].copy_from_slice(&self.dist_k2.to_le_bytes());
        b[92..100].copy_from_slice(&self.dist_p1.to_le_bytes());
        b[100..108].copy_from_slice(&self.dist_p2.to_le_bytes());
        b[108..116].copy_from_slice(&self.dist_k3.to_le_bytes());
        b
    }

    pub fn has_magic(&self) -> bool {
        self.magic == RECORD_MAGIC
    }

    pub fn has_valid_preamble(&self) -> bool {
        self.has_magic() && self.version == RECORD_VERSION
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RecordValidation {
    Valid,
    InvalidMagic,
    UnsupportedVersion,
    UnsupportedKind,
    InvalidDimensions,
    InvalidTimestamp,
    InvalidDepthScale,
    PayloadTooLarge,
    IntrinsicsRequired,
    InvalidIntrinsicsFormat,
    InvalidIntrinsicsChannels,
    InvalidIntrinsicsPayload,
    InvalidIntrinsics,
    InvalidColorFormat,
    InvalidColorChannels,
    InvalidDepthFormat,
    InvalidDepthChannels,
    PayloadSizeMismatch,
}

impl RecordValidation {
    pub fn reason(self) -> &'static str {
        match self {
            Self::Valid => "",
            Self::InvalidMagic => "invalid_camera_record_magic",
            Self::UnsupportedVersion => "unsupported_camera_record_version",
            Self::UnsupportedKind => "unsupported_camera_record_kind",
            Self::InvalidDimensions => "camera_record_dimensions_invalid",
            Self::InvalidTimestamp => "camera_record_timestamp_invalid",
            Self::InvalidDepthScale => "camera_record_depth_scale_must_be_0.001",
            Self::PayloadTooLarge => "camera_record_payload_too_large",
            Self::IntrinsicsRequired => "camera_intrinsics_required_before_image",
            Self::InvalidIntrinsicsFormat => "camera_intrinsics_format_invalid",
            Self::InvalidIntrinsicsChannels => "camera_intrinsics_channels_invalid",
            Self::InvalidIntrinsicsPayload => "camera_intrinsics_payload_invalid",
            Self::InvalidIntrinsics => "camera_intrinsics_values_invalid",
            Self::InvalidColorFormat => "camera_color_format_invalid",
            Self::InvalidColorChannels => "camera_color_channels_invalid",
            Self::InvalidDepthFormat => "camera_depth_format_invalid",
            Self::InvalidDepthChannels => "camera_depth_channels_invalid",
            Self::PayloadSizeMismatch => "camera_record_payload_size_mismatch",
        }
    }
}

pub fn checked_image_bytes(header: &RecordHeader, bpp: u32) -> Option<u64> {
    if bpp == 0 {
        return None;
    }
    let pixels = (header.width as u64).checked_mul(header.height as u64)?;
    pixels.checked_mul(bpp as u64)
}

pub fn checked_nv12_bytes(header: &RecordHeader) -> Option<u64> {
    if (header.width & 1) != 0 || (header.height & 1) != 0 {
        return None;
    }
    let total_rows = (header.height as u64).checked_add((header.height / 2) as u64)?;
    (header.width as u64).checked_mul(total_rows)
}

pub fn is_valid_timeout_ms(timeout_ms: i32) -> bool {
    (MIN_TIMEOUT_MS..=MAX_TIMEOUT_MS).contains(&timeout_ms)
}

pub fn is_valid_timestamp_s(timestamp_s: f64) -> bool {
    timestamp_s.is_finite() && timestamp_s > 0.0 && timestamp_s <= MAX_TIMESTAMP_S
}

pub fn validate_sequence(header: &RecordHeader, has_intrinsics: bool) -> RecordValidation {
    if header.kind != KIND_INTRINSICS && !has_intrinsics {
        RecordValidation::IntrinsicsRequired
    } else {
        RecordValidation::Valid
    }
}

pub fn validate_header(header: &RecordHeader) -> RecordValidation {
    if !header.has_magic() {
        return RecordValidation::InvalidMagic;
    }
    if header.version != RECORD_VERSION {
        return RecordValidation::UnsupportedVersion;
    }
    if header.kind != KIND_INTRINSICS && header.kind != KIND_COLOR && header.kind != KIND_DEPTH {
        return RecordValidation::UnsupportedKind;
    }
    if header.width == 0
        || header.height == 0
        || header.width > MAX_DIMENSION
        || header.height > MAX_DIMENSION
    {
        return RecordValidation::InvalidDimensions;
    }
    if !is_valid_timestamp_s(header.timestamp_s) {
        return RecordValidation::InvalidTimestamp;
    }
    if (header.kind == KIND_INTRINSICS || header.kind == KIND_DEPTH)
        && header.depth_scale_m != DEPTH_SCALE_M
    {
        return RecordValidation::InvalidDepthScale;
    }
    if header.payload_size > MAX_PAYLOAD_BYTES {
        return RecordValidation::PayloadTooLarge;
    }

    if header.kind == KIND_INTRINSICS {
        if header.format != FORMAT_UNKNOWN {
            return RecordValidation::InvalidIntrinsicsFormat;
        }
        if header.channels != 0 {
            return RecordValidation::InvalidIntrinsicsChannels;
        }
        if header.payload_size != 0 {
            return RecordValidation::InvalidIntrinsicsPayload;
        }
        let valid_k = header.fx.is_finite()
            && header.fx > 0.0
            && header.fy.is_finite()
            && header.fy > 0.0
            && header.cx.is_finite()
            && header.cx >= 0.0
            && header.cx < header.width as f64
            && header.cy.is_finite()
            && header.cy >= 0.0
            && header.cy < header.height as f64
            && header.dist_k1.is_finite()
            && header.dist_k2.is_finite()
            && header.dist_p1.is_finite()
            && header.dist_p2.is_finite()
            && header.dist_k3.is_finite();
        return if valid_k {
            RecordValidation::Valid
        } else {
            RecordValidation::InvalidIntrinsics
        };
    }

    if header.kind == KIND_COLOR {
        if header.format == FORMAT_NV12 {
            if (header.width & 1) != 0 || (header.height & 1) != 0 {
                return RecordValidation::InvalidDimensions;
            }
            if header.channels != 1 {
                return RecordValidation::InvalidColorChannels;
            }
            let Some(expected) = checked_nv12_bytes(header) else {
                return RecordValidation::PayloadTooLarge;
            };
            if expected > MAX_PAYLOAD_BYTES as u64 {
                return RecordValidation::PayloadTooLarge;
            }
            return if header.payload_size as u64 == expected {
                RecordValidation::Valid
            } else {
                RecordValidation::PayloadSizeMismatch
            };
        }
        if header.format != FORMAT_RGB8 && header.format != FORMAT_BGR8 {
            return RecordValidation::InvalidColorFormat;
        }
        if header.channels != 3 {
            return RecordValidation::InvalidColorChannels;
        }
        let Some(expected) = checked_image_bytes(header, 3) else {
            return RecordValidation::PayloadTooLarge;
        };
        if expected > MAX_PAYLOAD_BYTES as u64 {
            return RecordValidation::PayloadTooLarge;
        }
        return if header.payload_size as u64 == expected {
            RecordValidation::Valid
        } else {
            RecordValidation::PayloadSizeMismatch
        };
    }

    if header.format != FORMAT_DEPTH_U16 {
        return RecordValidation::InvalidDepthFormat;
    }
    if header.channels != 1 {
        return RecordValidation::InvalidDepthChannels;
    }
    let Some(expected) = checked_image_bytes(header, 2) else {
        return RecordValidation::PayloadTooLarge;
    };
    if expected > MAX_PAYLOAD_BYTES as u64 {
        return RecordValidation::PayloadTooLarge;
    }
    if header.payload_size as u64 == expected {
        RecordValidation::Valid
    } else {
        RecordValidation::PayloadSizeMismatch
    }
}

pub fn with_calibration_from(frame: &RecordHeader, calibration: &RecordHeader) -> RecordHeader {
    let mut merged = *frame;
    merged.fx = calibration.fx;
    merged.fy = calibration.fy;
    merged.cx = calibration.cx;
    merged.cy = calibration.cy;
    merged.depth_scale_m = calibration.depth_scale_m;
    merged.dist_k1 = calibration.dist_k1;
    merged.dist_k2 = calibration.dist_k2;
    merged.dist_p1 = calibration.dist_p1;
    merged.dist_p2 = calibration.dist_p2;
    merged.dist_k3 = calibration.dist_k3;
    merged
}

pub fn encoding_for(format: u32) -> &'static str {
    match format {
        FORMAT_RGB8 => "rgb8",
        FORMAT_BGR8 => "bgr8",
        FORMAT_DEPTH_U16 => "16UC1",
        FORMAT_NV12 => "nv12",
        _ => "",
    }
}

pub fn step_for(header: &RecordHeader) -> u32 {
    if header.format == FORMAT_NV12 {
        header.width
    } else if header.format == FORMAT_DEPTH_U16 {
        header.width * 2
    } else {
        header.width * header.channels.max(1)
    }
}

pub fn timestamp_ns(timestamp_s: f64) -> Result<u64, String> {
    if !is_valid_timestamp_s(timestamp_s) {
        return Err("camera_record_timestamp_invalid".to_owned());
    }
    Ok((timestamp_s * 1e9) as u64)
}

pub fn make_deadline(timeout_ms: i32) -> Instant {
    Instant::now() + Duration::from_millis(timeout_ms.max(0) as u64)
}

pub fn remaining_timeout_ms(deadline: Instant, now: Instant) -> i32 {
    if now >= deadline {
        return 0;
    }
    let rem_ns = deadline.saturating_duration_since(now).as_nanos();
    let rounded_ms = rem_ns.div_ceil(1_000_000);
    rounded_ms.clamp(1, i32::MAX as u128) as i32
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WaitResult {
    Ready,
    Retry,
    Timeout,
    EndOfStream,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReadResult {
    Complete,
    Timeout,
    EndOfStream,
}

/// Read exactly `output.len()` bytes before one absolute `deadline` so trickling bytes
/// cannot extend a stalled record beyond the configured stale timeout.
pub fn read_exact_until<W, R>(
    output: &mut [u8],
    deadline: Instant,
    mut wait_readable: W,
    mut read_some: R,
) -> Result<ReadResult, String>
where
    W: FnMut(i32) -> Result<WaitResult, String>,
    R: FnMut(&mut [u8]) -> Result<isize, String>,
{
    let mut received = 0usize;
    while received < output.len() {
        let timeout_ms = remaining_timeout_ms(deadline, Instant::now());
        if timeout_ms <= 0 {
            return Ok(ReadResult::Timeout);
        }
        match wait_readable(timeout_ms)? {
            WaitResult::Retry => continue,
            WaitResult::Timeout => return Ok(ReadResult::Timeout),
            WaitResult::EndOfStream => return Ok(ReadResult::EndOfStream),
            WaitResult::Ready => {}
        }
        let count = read_some(&mut output[received..])?;
        if count < 0 {
            continue;
        }
        if count == 0 {
            return Ok(ReadResult::EndOfStream);
        }
        let n = count as usize;
        if n > output.len() - received {
            return Ok(ReadResult::EndOfStream);
        }
        received += n;
    }
    Ok(ReadResult::Complete)
}

/// Scan stream for `LTOB` magic and parse one 116-byte `RecordHeader` under `deadline`.
/// Returns `Ok(Some((header, skipped_bytes)))`, `Ok(None)` on EOF/stop, or `Err` on timeout/IO.
pub fn read_header_until<F, W, R>(
    deadline: Instant,
    mut running: F,
    mut wait_readable: W,
    mut read_some: R,
) -> Result<Option<(RecordHeader, u64)>, String>
where
    F: FnMut() -> bool,
    W: FnMut(i32) -> Result<WaitResult, String>,
    R: FnMut(&mut [u8]) -> Result<isize, String>,
{
    let mut matched = 0usize;
    let mut skipped = 0u64;
    while running() {
        let mut ch = [0u8; 1];
        match read_exact_until(&mut ch, deadline, &mut wait_readable, &mut read_some)? {
            ReadResult::Complete => {}
            ReadResult::Timeout => {
                return Err("camera record exceeded absolute read deadline".to_owned());
            }
            ReadResult::EndOfStream => return Ok(None),
        }
        if ch[0] == RECORD_MAGIC[matched] {
            matched += 1;
            if matched == RECORD_MAGIC.len() {
                break;
            }
            continue;
        }
        if matched > 0 {
            skipped += matched as u64;
        }
        if ch[0] == RECORD_MAGIC[0] {
            matched = 1;
            continue;
        }
        matched = 0;
        skipped += 1;
    }
    if matched != RECORD_MAGIC.len() {
        return Ok(None);
    }
    let mut raw = [0u8; RECORD_HEADER_SIZE];
    raw[..4].copy_from_slice(&RECORD_MAGIC);
    match read_exact_until(&mut raw[4..], deadline, &mut wait_readable, &mut read_some)? {
        ReadResult::Complete => Ok(Some((RecordHeader::from_le_bytes(&raw), skipped))),
        ReadResult::Timeout => Err("camera record exceeded absolute read deadline".to_owned()),
        ReadResult::EndOfStream => Ok(None),
    }
}
