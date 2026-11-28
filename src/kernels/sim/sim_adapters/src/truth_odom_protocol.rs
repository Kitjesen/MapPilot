#![forbid(unsafe_code)]

//! LTOD v1 binary truth-odometry protocol decoder and stream validator.

use std::io::Read;

pub const TRUTH_ODOMETRY_PROTOCOL_VERSION: u16 = 1;
pub const TRUTH_ODOMETRY_HAS_LINEAR_VELOCITY: u16 = 1 << 0;
pub const TRUTH_ODOMETRY_HAS_ANGULAR_VELOCITY: u16 = 1 << 1;
pub const TRUTH_ODOMETRY_HAS_POSE_COVARIANCE: u16 = 1 << 2;
pub const TRUTH_ODOMETRY_HAS_TWIST_COVARIANCE: u16 = 1 << 3;
pub const TRUTH_ODOMETRY_ALL_FLAGS: u16 = TRUTH_ODOMETRY_HAS_LINEAR_VELOCITY
    | TRUTH_ODOMETRY_HAS_ANGULAR_VELOCITY
    | TRUTH_ODOMETRY_HAS_POSE_COVARIANCE
    | TRUTH_ODOMETRY_HAS_TWIST_COVARIANCE;
pub const TRUTH_ODOMETRY_HEADER_BYTES: u32 = 112;
pub const TRUTH_ODOMETRY_PAYLOAD_DOUBLE_COUNT: usize = 85;
pub const TRUTH_ODOMETRY_PAYLOAD_BYTES: u32 = (TRUTH_ODOMETRY_PAYLOAD_DOUBLE_COUNT * 8) as u32;

const MAGIC: [u8; 4] = *b"LTOD";
const MAX_IDL_TIME_NS: u64 = (i32::MAX as u64) * 1_000_000_000 + 999_999_999;

#[derive(Debug, Clone, PartialEq)]
pub struct TruthOdometryRecord {
    pub session_id: String,
    pub model_generation: u64,
    pub reset_generation: u64,
    pub sequence: u64,
    pub timestamp_ns: u64,
    pub position_m: [f64; 3],
    pub orientation_wxyz: [f64; 4],
    pub linear_velocity_mps: [f64; 3],
    pub angular_velocity_rps: [f64; 3],
    pub pose_covariance: [f64; 36],
    pub twist_covariance: [f64; 36],
    pub has_linear_velocity: bool,
    pub has_angular_velocity: bool,
    pub has_pose_covariance: bool,
    pub has_twist_covariance: bool,
}

impl Default for TruthOdometryRecord {
    fn default() -> Self {
        Self {
            session_id: String::new(),
            model_generation: 0,
            reset_generation: 0,
            sequence: 0,
            timestamp_ns: 0,
            position_m: [0.0; 3],
            orientation_wxyz: [0.0; 4],
            linear_velocity_mps: [0.0; 3],
            angular_velocity_rps: [0.0; 3],
            pose_covariance: [0.0; 36],
            twist_covariance: [0.0; 36],
            has_linear_velocity: false,
            has_angular_velocity: false,
            has_pose_covariance: false,
            has_twist_covariance: false,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum TruthOdometryReadStatus {
    Ok(TruthOdometryRecord),
    Eof,
    Error(String),
}

pub fn valid_truth_session_id(value: &str) -> bool {
    let bytes = value.as_bytes();
    if bytes.is_empty() || bytes.len() > 63 || !bytes[0].is_ascii_alphanumeric() {
        return false;
    }
    bytes
        .iter()
        .all(|&b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'.' | b'-'))
}

fn read_buf_eof_aware<R: Read>(input: &mut R, buf: &mut [u8]) -> Result<usize, std::io::Error> {
    let mut offset = 0;
    while offset < buf.len() {
        match input.read(&mut buf[offset..]) {
            Ok(0) => break,
            Ok(n) => offset += n,
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        }
    }
    Ok(offset)
}

pub fn read_truth_odometry_record<R: Read>(input: &mut R) -> TruthOdometryReadStatus {
    let mut header = [0u8; TRUTH_ODOMETRY_HEADER_BYTES as usize];
    let header_read = match read_buf_eof_aware(input, &mut header) {
        Ok(n) => n,
        Err(e) => return TruthOdometryReadStatus::Error(format!("LTOD header read failed: {e}")),
    };
    if header_read == 0 {
        return TruthOdometryReadStatus::Eof;
    }
    if header_read != header.len() {
        return TruthOdometryReadStatus::Error("truncated LTOD header".to_owned());
    }
    if header[0..4] != MAGIC {
        return TruthOdometryReadStatus::Error("bad LTOD magic".to_owned());
    }
    let version = u16::from_le_bytes([header[4], header[5]]);
    if version != TRUTH_ODOMETRY_PROTOCOL_VERSION {
        return TruthOdometryReadStatus::Error("unsupported LTOD protocol version".to_owned());
    }
    let flags = u16::from_le_bytes([header[6], header[7]]);
    if (flags & !TRUTH_ODOMETRY_ALL_FLAGS) != 0 {
        return TruthOdometryReadStatus::Error("LTOD flags contain unknown bits".to_owned());
    }
    let header_bytes = u32::from_le_bytes([header[8], header[9], header[10], header[11]]);
    let payload_bytes = u32::from_le_bytes([header[12], header[13], header[14], header[15]]);
    if header_bytes != TRUTH_ODOMETRY_HEADER_BYTES || payload_bytes != TRUTH_ODOMETRY_PAYLOAD_BYTES
    {
        return TruthOdometryReadStatus::Error("LTOD record size mismatch".to_owned());
    }

    let session_slice = &header[16..80];
    let session_len = session_slice.iter().position(|&b| b == 0).unwrap_or(64);
    let session_id = match std::str::from_utf8(&session_slice[..session_len]) {
        Ok(s) if valid_truth_session_id(s) => s.to_owned(),
        _ => return TruthOdometryReadStatus::Error("LTOD session_id is invalid".to_owned()),
    };
    if session_slice[session_len..].iter().any(|&b| b != 0) {
        return TruthOdometryReadStatus::Error("LTOD session_id is not zero padded".to_owned());
    }

    let u64_at = |o: usize| {
        u64::from_le_bytes([
            header[o],
            header[o + 1],
            header[o + 2],
            header[o + 3],
            header[o + 4],
            header[o + 5],
            header[o + 6],
            header[o + 7],
        ])
    };
    let model_generation = u64_at(80);
    let reset_generation = u64_at(88);
    let sequence = u64_at(96);
    let timestamp_ns = u64_at(104);
    if timestamp_ns > MAX_IDL_TIME_NS {
        return TruthOdometryReadStatus::Error(
            "LTOD timestamp is outside the canonical IDL Time range".to_owned(),
        );
    }

    let mut payload = [0u8; TRUTH_ODOMETRY_PAYLOAD_BYTES as usize];
    let payload_read = match read_buf_eof_aware(input, &mut payload) {
        Ok(n) => n,
        Err(e) => return TruthOdometryReadStatus::Error(format!("LTOD payload read failed: {e}")),
    };
    if payload_read != payload.len() {
        return TruthOdometryReadStatus::Error("truncated LTOD payload".to_owned());
    }

    let mut values = [0.0f64; TRUTH_ODOMETRY_PAYLOAD_DOUBLE_COUNT];
    for (idx, slot) in values.iter_mut().enumerate() {
        let base = idx * 8;
        *slot = f64::from_le_bytes([
            payload[base],
            payload[base + 1],
            payload[base + 2],
            payload[base + 3],
            payload[base + 4],
            payload[base + 5],
            payload[base + 6],
            payload[base + 7],
        ]);
    }

    let mut record = TruthOdometryRecord {
        session_id,
        model_generation,
        reset_generation,
        sequence,
        timestamp_ns,
        has_linear_velocity: (flags & TRUTH_ODOMETRY_HAS_LINEAR_VELOCITY) != 0,
        has_angular_velocity: (flags & TRUTH_ODOMETRY_HAS_ANGULAR_VELOCITY) != 0,
        has_pose_covariance: (flags & TRUTH_ODOMETRY_HAS_POSE_COVARIANCE) != 0,
        has_twist_covariance: (flags & TRUTH_ODOMETRY_HAS_TWIST_COVARIANCE) != 0,
        ..TruthOdometryRecord::default()
    };
    record.position_m.copy_from_slice(&values[0..3]);
    record.orientation_wxyz.copy_from_slice(&values[3..7]);
    record.linear_velocity_mps.copy_from_slice(&values[7..10]);
    record.angular_velocity_rps.copy_from_slice(&values[10..13]);
    record.pose_covariance.copy_from_slice(&values[13..49]);
    record.twist_covariance.copy_from_slice(&values[49..85]);

    if !values.iter().all(|v| v.is_finite()) {
        return TruthOdometryReadStatus::Error("LTOD payload values must be finite".to_owned());
    }
    if record.orientation_wxyz.iter().all(|&v| v == 0.0) {
        return TruthOdometryReadStatus::Error(
            "LTOD orientation quaternion must be non-zero".to_owned(),
        );
    }
    if !record.has_linear_velocity && !record.linear_velocity_mps.iter().all(|&v| v == 0.0) {
        return TruthOdometryReadStatus::Error(
            "LTOD absent linear velocity must be encoded as zeros".to_owned(),
        );
    }
    if !record.has_angular_velocity && !record.angular_velocity_rps.iter().all(|&v| v == 0.0) {
        return TruthOdometryReadStatus::Error(
            "LTOD absent angular velocity must be encoded as zeros".to_owned(),
        );
    }
    if !record.has_pose_covariance && !record.pose_covariance.iter().all(|&v| v == 0.0) {
        return TruthOdometryReadStatus::Error(
            "LTOD absent pose covariance must be encoded as zeros".to_owned(),
        );
    }
    if !record.has_twist_covariance && !record.twist_covariance.iter().all(|&v| v == 0.0) {
        return TruthOdometryReadStatus::Error(
            "LTOD absent twist covariance must be encoded as zeros".to_owned(),
        );
    }

    TruthOdometryReadStatus::Ok(record)
}

#[derive(Debug, Clone)]
pub struct TruthOdometryStreamValidator {
    expected_session_id: String,
    initialized: bool,
    model_generation: u64,
    reset_generation: u64,
    sequence: u64,
    timestamp_ns: u64,
}

impl TruthOdometryStreamValidator {
    pub fn new(expected_session_id: impl Into<String>) -> Self {
        Self {
            expected_session_id: expected_session_id.into(),
            initialized: false,
            model_generation: 0,
            reset_generation: 0,
            sequence: 0,
            timestamp_ns: 0,
        }
    }

    pub fn accept(&mut self, record: &TruthOdometryRecord) -> Result<(), String> {
        if record.session_id != self.expected_session_id {
            return Err("truth odometry session id mismatch".to_owned());
        }
        if !self.initialized && record.sequence != 0 {
            return Err("truth odometry generation must start at sequence zero".to_owned());
        }
        if self.initialized {
            if record.model_generation < self.model_generation {
                return Err("truth odometry model generation must not move backward".to_owned());
            }
            let model_changed = record.model_generation > self.model_generation;
            if !model_changed && record.reset_generation < self.reset_generation {
                return Err("truth odometry reset generation must not move backward".to_owned());
            }
            let generation_changed = model_changed || record.reset_generation != self.reset_generation;
            if generation_changed {
                if record.sequence != 0 {
                    return Err("truth odometry generation must start at sequence zero".to_owned());
                }
            } else {
                if record.sequence <= self.sequence {
                    return Err(
                        "truth odometry sequence must increase within one generation".to_owned(),
                    );
                }
                if record.timestamp_ns <= self.timestamp_ns {
                    return Err(
                        "truth odometry timestamp must increase within one generation".to_owned(),
                    );
                }
            }
        }
        self.initialized = true;
        self.model_generation = record.model_generation;
        self.reset_generation = record.reset_generation;
        self.sequence = record.sequence;
        self.timestamp_ns = record.timestamp_ns;
        Ok(())
    }
}
