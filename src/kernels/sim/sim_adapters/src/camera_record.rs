#![forbid(unsafe_code)]

//! LTOB v2 binary camera record header codec and validator (116-byte wire format).

pub const MAGIC: [u8; 4] = *b"LTOB";
pub const VERSION: u16 = 2;
pub const KIND_INTRINSICS: u16 = 1;
pub const KIND_COLOR: u16 = 2;
pub const KIND_DEPTH: u16 = 3;
pub const FORMAT_UNKNOWN: u32 = 0;
pub const FORMAT_RGB8: u32 = 1;
pub const FORMAT_BGR8: u32 = 2;
pub const FORMAT_DEPTH_U16: u32 = 3;
pub const DEPTH_SCALE_METERS_PER_MM: f64 = 0.001;
pub const MAX_DIMENSION: u32 = 16_384;
pub const MAX_PAYLOAD_BYTES: u32 = 128 * 1024 * 1024;
pub const MAX_TIMESTAMP_SECONDS: f64 = i32::MAX as f64;
pub const RECORD_HEADER_BYTES: usize = 116;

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

impl RecordHeader {
    pub fn new(kind: u16) -> Self {
        Self {
            magic: MAGIC,
            version: VERSION,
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
            depth_scale_m: DEPTH_SCALE_METERS_PER_MM,
            payload_size: 0,
            dist_k1: 0.0,
            dist_k2: 0.0,
            dist_p1: 0.0,
            dist_p2: 0.0,
            dist_k3: 0.0,
        }
    }

    pub fn decode_le(bytes: &[u8]) -> Option<Self> {
        if bytes.len() < RECORD_HEADER_BYTES {
            return None;
        }
        let u16_at = |o: usize| u16::from_le_bytes([bytes[o], bytes[o + 1]]);
        let u32_at = |o: usize| {
            u32::from_le_bytes([bytes[o], bytes[o + 1], bytes[o + 2], bytes[o + 3]])
        };
        let f64_at = |o: usize| {
            f64::from_le_bytes([
                bytes[o],
                bytes[o + 1],
                bytes[o + 2],
                bytes[o + 3],
                bytes[o + 4],
                bytes[o + 5],
                bytes[o + 6],
                bytes[o + 7],
            ])
        };
        Some(Self {
            magic: [bytes[0], bytes[1], bytes[2], bytes[3]],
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
        })
    }

    pub fn encode_le(&self) -> [u8; RECORD_HEADER_BYTES] {
        let mut out = [0u8; RECORD_HEADER_BYTES];
        out[0..4].copy_from_slice(&self.magic);
        out[4..6].copy_from_slice(&self.version.to_le_bytes());
        out[6..8].copy_from_slice(&self.kind.to_le_bytes());
        out[8..12].copy_from_slice(&self.width.to_le_bytes());
        out[12..16].copy_from_slice(&self.height.to_le_bytes());
        out[16..20].copy_from_slice(&self.channels.to_le_bytes());
        out[20..24].copy_from_slice(&self.format.to_le_bytes());
        out[24..32].copy_from_slice(&self.timestamp_s.to_le_bytes());
        out[32..40].copy_from_slice(&self.fx.to_le_bytes());
        out[40..48].copy_from_slice(&self.fy.to_le_bytes());
        out[48..56].copy_from_slice(&self.cx.to_le_bytes());
        out[56..64].copy_from_slice(&self.cy.to_le_bytes());
        out[64..72].copy_from_slice(&self.depth_scale_m.to_le_bytes());
        out[72..76].copy_from_slice(&self.payload_size.to_le_bytes());
        out[76..84].copy_from_slice(&self.dist_k1.to_le_bytes());
        out[84..92].copy_from_slice(&self.dist_k2.to_le_bytes());
        out[92..100].copy_from_slice(&self.dist_p1.to_le_bytes());
        out[100..108].copy_from_slice(&self.dist_p2.to_le_bytes());
        out[108..116].copy_from_slice(&self.dist_k3.to_le_bytes());
        out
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

fn checked_image_payload_bytes(header: &RecordHeader, bytes_per_pixel: u32) -> Option<u64> {
    if bytes_per_pixel == 0 {
        return None;
    }
    let pixels = (header.width as u64).checked_mul(header.height as u64)?;
    pixels.checked_mul(bytes_per_pixel as u64)
}

pub fn validate_record_sequence(header: &RecordHeader, has_intrinsics: bool) -> RecordValidation {
    if header.kind != KIND_INTRINSICS && !has_intrinsics {
        RecordValidation::IntrinsicsRequired
    } else {
        RecordValidation::Valid
    }
}

pub fn validate_record_header(header: &RecordHeader) -> RecordValidation {
    if header.magic != MAGIC {
        return RecordValidation::InvalidMagic;
    }
    if header.version != VERSION {
        return RecordValidation::UnsupportedVersion;
    }
    if !matches!(header.kind, KIND_INTRINSICS | KIND_COLOR | KIND_DEPTH) {
        return RecordValidation::UnsupportedKind;
    }
    if header.width == 0
        || header.height == 0
        || header.width > MAX_DIMENSION
        || header.height > MAX_DIMENSION
    {
        return RecordValidation::InvalidDimensions;
    }
    if !header.timestamp_s.is_finite()
        || header.timestamp_s <= 0.0
        || header.timestamp_s > MAX_TIMESTAMP_SECONDS
    {
        return RecordValidation::InvalidTimestamp;
    }
    if (header.kind == KIND_INTRINSICS || header.kind == KIND_DEPTH)
        && header.depth_scale_m != DEPTH_SCALE_METERS_PER_MM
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
        if !header.fx.is_finite()
            || header.fx <= 0.0
            || !header.fy.is_finite()
            || header.fy <= 0.0
            || !header.cx.is_finite()
            || header.cx < 0.0
            || header.cx >= header.width as f64
            || !header.cy.is_finite()
            || header.cy < 0.0
            || header.cy >= header.height as f64
            || !header.dist_k1.is_finite()
            || !header.dist_k2.is_finite()
            || !header.dist_p1.is_finite()
            || !header.dist_p2.is_finite()
            || !header.dist_k3.is_finite()
        {
            return RecordValidation::InvalidIntrinsics;
        }
        return RecordValidation::Valid;
    }

    if header.kind == KIND_COLOR {
        if header.format != FORMAT_RGB8 && header.format != FORMAT_BGR8 {
            return RecordValidation::InvalidColorFormat;
        }
        if header.channels != 3 {
            return RecordValidation::InvalidColorChannels;
        }
        let Some(expected) = checked_image_payload_bytes(header, 3) else {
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
    let Some(expected) = checked_image_payload_bytes(header, 2) else {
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
