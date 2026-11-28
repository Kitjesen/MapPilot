#![forbid(unsafe_code)]

//! LTIM v1 binary IMU protocol decoder and stream validator.

use std::io::Read;

pub const IMU_PROTOCOL_VERSION: u16 = 1;
pub const IMU_HAS_ORIENTATION: u16 = 1 << 0;
pub const IMU_HAS_GYRO: u16 = 1 << 1;
pub const IMU_HAS_ACCELERATION: u16 = 1 << 2;
pub const IMU_UNITS_SI: u16 = 1 << 3;
pub const IMU_ORIENTATION_WXYZ: u16 = 1 << 4;
pub const IMU_ALL_FLAGS: u16 = IMU_HAS_ORIENTATION
    | IMU_HAS_GYRO
    | IMU_HAS_ACCELERATION
    | IMU_UNITS_SI
    | IMU_ORIENTATION_WXYZ;
pub const IMU_HEADER_BYTES: u32 = 176;
pub const IMU_PAYLOAD_BYTES: u32 = 10 * 8;
pub const IMU_FRAME_BYTES: usize = 64;

const MAGIC: [u8; 4] = *b"LTIM";
const MAX_IDL_TIME_NS: u64 = (i32::MAX as u64) * 1_000_000_000 + 999_999_999;

#[derive(Debug, Clone, Default, PartialEq)]
pub struct ImuRecord {
    pub session_id: String,
    pub model_generation: u64,
    pub reset_generation: u64,
    pub sequence: u64,
    pub timestamp_ns: u64,
    pub frame_id: String,
    pub orientation_wxyz: [f64; 4],
    pub angular_velocity_rps: [f64; 3],
    pub linear_acceleration_mps2: [f64; 3],
}

#[derive(Debug, Clone, PartialEq)]
pub enum ImuReadStatus {
    Ok(ImuRecord),
    Eof,
    Error(String),
}

pub fn valid_imu_session_id(value: &str) -> bool {
    let bytes = value.as_bytes();
    if bytes.is_empty() || bytes.len() > 63 || !bytes[0].is_ascii_alphanumeric() {
        return false;
    }
    bytes
        .iter()
        .all(|&b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'.' | b'-'))
}

fn valid_frame(value: &str) -> bool {
    !value.is_empty()
        && !value
            .bytes()
            .any(|b| matches!(b, b'\0' | b'\r' | b'\n' | b'\t' | b' '))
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

pub fn read_imu_record<R: Read>(input: &mut R) -> ImuReadStatus {
    let mut header = [0u8; IMU_HEADER_BYTES as usize];
    let header_read = match read_buf_eof_aware(input, &mut header) {
        Ok(n) => n,
        Err(e) => return ImuReadStatus::Error(format!("LTIM header read failed: {e}")),
    };
    if header_read == 0 {
        return ImuReadStatus::Eof;
    }
    if header_read != header.len() {
        return ImuReadStatus::Error("truncated LTIM header".to_owned());
    }
    if header[0..4] != MAGIC {
        return ImuReadStatus::Error("bad LTIM magic".to_owned());
    }
    if u16::from_le_bytes([header[4], header[5]]) != IMU_PROTOCOL_VERSION {
        return ImuReadStatus::Error("unsupported LTIM protocol version".to_owned());
    }
    if u16::from_le_bytes([header[6], header[7]]) != IMU_ALL_FLAGS {
        return ImuReadStatus::Error("LTIM flags reject missing or non-SI units".to_owned());
    }
    let header_bytes = u32::from_le_bytes([header[8], header[9], header[10], header[11]]);
    let payload_bytes = u32::from_le_bytes([header[12], header[13], header[14], header[15]]);
    if header_bytes != IMU_HEADER_BYTES || payload_bytes != IMU_PAYLOAD_BYTES {
        return ImuReadStatus::Error("LTIM record size mismatch".to_owned());
    }

    let session_slice = &header[16..80];
    let session_len = session_slice.iter().position(|&b| b == 0).unwrap_or(64);
    let session_id = match std::str::from_utf8(&session_slice[..session_len]) {
        Ok(s) if valid_imu_session_id(s) => s.to_owned(),
        _ => return ImuReadStatus::Error("LTIM session_id is invalid".to_owned()),
    };
    if session_slice[session_len..].iter().any(|&b| b != 0) {
        return ImuReadStatus::Error("LTIM session_id is not zero padded".to_owned());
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
        return ImuReadStatus::Error(
            "LTIM timestamp is outside the canonical IDL Time range".to_owned(),
        );
    }

    let frame_slice = &header[112..112 + IMU_FRAME_BYTES];
    let frame_len = frame_slice
        .iter()
        .position(|&b| b == 0)
        .unwrap_or(IMU_FRAME_BYTES);
    if frame_slice[frame_len..].iter().any(|&b| b != 0) {
        return ImuReadStatus::Error("LTIM frame field is not zero padded".to_owned());
    }
    let frame_id = match std::str::from_utf8(&frame_slice[..frame_len]) {
        Ok(s) if valid_frame(s) => s.to_owned(),
        _ => return ImuReadStatus::Error("LTIM frame_id is invalid".to_owned()),
    };

    let mut payload = [0u8; IMU_PAYLOAD_BYTES as usize];
    let payload_read = match read_buf_eof_aware(input, &mut payload) {
        Ok(n) => n,
        Err(e) => return ImuReadStatus::Error(format!("LTIM payload read failed: {e}")),
    };
    if payload_read != payload.len() {
        return ImuReadStatus::Error("truncated LTIM payload".to_owned());
    }

    let mut values = [0.0f64; 10];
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
    if !values.iter().all(|v| v.is_finite()) {
        return ImuReadStatus::Error("LTIM values must be finite".to_owned());
    }
    let mut orientation_wxyz = [0.0; 4];
    let mut angular_velocity_rps = [0.0; 3];
    let mut linear_acceleration_mps2 = [0.0; 3];
    orientation_wxyz.copy_from_slice(&values[0..4]);
    angular_velocity_rps.copy_from_slice(&values[4..7]);
    linear_acceleration_mps2.copy_from_slice(&values[7..10]);

    if orientation_wxyz.iter().all(|&v| v == 0.0) {
        return ImuReadStatus::Error("LTIM orientation quaternion must be non-zero".to_owned());
    }

    ImuReadStatus::Ok(ImuRecord {
        session_id,
        model_generation,
        reset_generation,
        sequence,
        timestamp_ns,
        frame_id,
        orientation_wxyz,
        angular_velocity_rps,
        linear_acceleration_mps2,
    })
}

#[derive(Debug, Clone)]
pub struct ImuStreamValidator {
    expected_session_id: String,
    initialized: bool,
    model_generation: u64,
    reset_generation: u64,
    sequence: u64,
    timestamp_ns: u64,
}

impl ImuStreamValidator {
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

    pub fn accept(&mut self, record: &ImuRecord) -> Result<(), String> {
        if record.session_id != self.expected_session_id {
            return Err("IMU session id mismatch".to_owned());
        }
        if !self.initialized && record.sequence != 0 {
            return Err("IMU generation must start at sequence zero".to_owned());
        }
        if self.initialized {
            if record.model_generation < self.model_generation
                || (record.model_generation == self.model_generation
                    && record.reset_generation < self.reset_generation)
            {
                return Err("IMU generation moved backward".to_owned());
            }
            let changed = record.model_generation != self.model_generation
                || record.reset_generation != self.reset_generation;
            if changed {
                if record.sequence != 0 {
                    return Err("IMU generation must restart at sequence zero".to_owned());
                }
            } else if record.sequence <= self.sequence || record.timestamp_ns <= self.timestamp_ns {
                return Err(
                    "IMU sequence and timestamp must increase within one generation".to_owned(),
                );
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
