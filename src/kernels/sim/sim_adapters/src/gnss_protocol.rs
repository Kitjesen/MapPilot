#![forbid(unsafe_code)]

//! LTGN v1 binary GNSS protocol decoder and stream validator.

use std::io::Read;

pub const GNSS_PROTOCOL_VERSION: u16 = 1;
/// WGS84 degrees/metres, ENU covariance, simulation clock.
pub const GNSS_ALL_FLAGS: u16 = 7;
pub const GNSS_HEADER_BYTES: u32 = 176;
pub const GNSS_PAYLOAD_BYTES: u32 = 124;

const MAX_IDL_TIME_NS: u64 = (i32::MAX as u64) * 1_000_000_000 + 999_999_999;

#[derive(Debug, Clone, Default, PartialEq)]
pub struct GnssRecord {
    pub session_id: String,
    pub model_generation: u64,
    pub reset_generation: u64,
    pub sequence: u64,
    pub timestamp_ns: u64,
    pub frame_id: String,
    pub fix_type: i32,
    pub num_sat: u32,
    pub num_sat_used: u32,
    pub latitude: f64,
    pub longitude: f64,
    pub altitude: f64,
    pub position_covariance: [f64; 9],
    pub hdop: f64,
    pub rtcm_age_s: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub enum GnssReadStatus {
    Ok(GnssRecord),
    Eof,
    Error(String),
}

pub fn valid_gnss_session_id(value: &str) -> bool {
    let bytes = value.as_bytes();
    if bytes.is_empty() || bytes.len() > 63 || !bytes[0].is_ascii_alphanumeric() {
        return false;
    }
    bytes
        .iter()
        .all(|&b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'.' | b'-'))
}

fn decode_text64(slice: &[u8]) -> Option<String> {
    let size = slice.iter().position(|&b| b == 0).unwrap_or(64);
    if size == 0 || size == 64 {
        return None;
    }
    if slice[..size].iter().any(|&b| !(33..=126).contains(&b)) {
        return None;
    }
    if slice[size..64].iter().any(|&b| b != 0) {
        return None;
    }
    std::str::from_utf8(&slice[..size]).ok().map(str::to_owned)
}

fn valid_covariance(c: &[f64; 9]) -> bool {
    let mut scale = 0.0f64;
    for &v in c {
        if !v.is_finite() {
            return false;
        }
        scale = scale.max(v.abs());
    }
    if c[0] < 0.0 || c[4] < 0.0 || c[8] < 0.0 {
        return false;
    }
    if scale == 0.0 {
        return true;
    }
    let mut a = [0.0f64; 9];
    for i in 0..9 {
        a[i] = c[i] / scale;
    }
    const TOL: f64 = 1e-10;
    if (a[1] - a[3]).abs() > TOL || (a[2] - a[6]).abs() > TOL || (a[5] - a[7]).abs() > TOL {
        return false;
    }
    if a[0] * a[4] - a[1] * a[3] < -TOL
        || a[0] * a[8] - a[2] * a[6] < -TOL
        || a[4] * a[8] - a[5] * a[7] < -TOL
    {
        return false;
    }
    let det = a[0] * (a[4] * a[8] - a[5] * a[7])
        - a[1] * (a[3] * a[8] - a[5] * a[6])
        + a[2] * (a[3] * a[7] - a[4] * a[6]);
    det >= -TOL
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

pub fn read_gnss_record<R: Read>(input: &mut R) -> GnssReadStatus {
    let mut header = [0u8; GNSS_HEADER_BYTES as usize];
    let header_read = match read_buf_eof_aware(input, &mut header) {
        Ok(n) => n,
        Err(e) => return GnssReadStatus::Error(format!("LTGN header read failed: {e}")),
    };
    if header_read == 0 {
        return GnssReadStatus::Eof;
    }
    if header_read != header.len() {
        return GnssReadStatus::Error("truncated LTGN header".to_owned());
    }
    if &header[0..4] != b"LTGN" {
        return GnssReadStatus::Error("bad LTGN magic".to_owned());
    }
    if u16::from_le_bytes([header[4], header[5]]) != GNSS_PROTOCOL_VERSION {
        return GnssReadStatus::Error("unsupported LTGN version".to_owned());
    }
    if u16::from_le_bytes([header[6], header[7]]) != GNSS_ALL_FLAGS {
        return GnssReadStatus::Error(
            "LTGN flags must declare WGS84/ENU/simulation clock".to_owned(),
        );
    }
    let header_bytes = u32::from_le_bytes([header[8], header[9], header[10], header[11]]);
    let payload_bytes = u32::from_le_bytes([header[12], header[13], header[14], header[15]]);
    if header_bytes != GNSS_HEADER_BYTES || payload_bytes != GNSS_PAYLOAD_BYTES {
        return GnssReadStatus::Error("LTGN record size mismatch".to_owned());
    }
    let Some(session_id) = decode_text64(&header[16..80]).filter(|s| valid_gnss_session_id(s))
    else {
        return GnssReadStatus::Error("invalid LTGN session_id".to_owned());
    };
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
        return GnssReadStatus::Error("LTGN time outside canonical IDL Time range".to_owned());
    }
    let Some(frame_id) = decode_text64(&header[112..176]) else {
        return GnssReadStatus::Error("invalid LTGN frame_id".to_owned());
    };

    let mut payload = [0u8; GNSS_PAYLOAD_BYTES as usize];
    let payload_read = match read_buf_eof_aware(input, &mut payload) {
        Ok(n) => n,
        Err(e) => return GnssReadStatus::Error(format!("LTGN payload read failed: {e}")),
    };
    if payload_read != payload.len() {
        return GnssReadStatus::Error("truncated LTGN payload".to_owned());
    }

    let u32_at = |o: usize| {
        u32::from_le_bytes([payload[o], payload[o + 1], payload[o + 2], payload[o + 3]])
    };
    let f64_at = |o: usize| {
        f64::from_le_bytes([
            payload[o],
            payload[o + 1],
            payload[o + 2],
            payload[o + 3],
            payload[o + 4],
            payload[o + 5],
            payload[o + 6],
            payload[o + 7],
        ])
    };
    let fix_type = u32_at(0);
    if fix_type != 0 && fix_type != 8 {
        return GnssReadStatus::Error("LTGN permits only NO_FIX or SIMULATION".to_owned());
    }
    let num_sat = u32_at(4);
    let num_sat_used = u32_at(8);
    let latitude = f64_at(12);
    let longitude = f64_at(20);
    let altitude = f64_at(28);
    let mut position_covariance = [0.0f64; 9];
    for (i, slot) in position_covariance.iter_mut().enumerate() {
        *slot = f64_at(36 + i * 8);
    }
    let hdop = f64_at(108);
    let rtcm_age_s = f64_at(116);

    if num_sat != 0 || num_sat_used != 0 || !hdop.is_nan() || !rtcm_age_s.is_nan() {
        return GnssReadStatus::Error(
            "LTGN simulation must not invent satellites, HDOP or RTCM age".to_owned(),
        );
    }
    if fix_type == 0 {
        if !latitude.is_nan()
            || !longitude.is_nan()
            || !altitude.is_nan()
            || !position_covariance.iter().all(|v| v.is_nan())
        {
            return GnssReadStatus::Error(
                "LTGN NO_FIX requires NaN coordinates/covariance".to_owned(),
            );
        }
    } else if !latitude.is_finite()
        || !(-90.0..=90.0).contains(&latitude)
        || !longitude.is_finite()
        || !(-180.0..=180.0).contains(&longitude)
        || !altitude.is_finite()
        || !valid_covariance(&position_covariance)
    {
        return GnssReadStatus::Error(
            "LTGN SIMULATION requires valid WGS84 coordinates and ENU covariance".to_owned(),
        );
    }

    GnssReadStatus::Ok(GnssRecord {
        session_id,
        model_generation,
        reset_generation,
        sequence,
        timestamp_ns,
        frame_id,
        fix_type: fix_type as i32,
        num_sat,
        num_sat_used,
        latitude,
        longitude,
        altitude,
        position_covariance,
        hdop,
        rtcm_age_s,
    })
}

#[derive(Debug, Clone)]
pub struct GnssStreamValidator {
    expected_session_id: String,
    previous: Option<GnssRecord>,
}

impl GnssStreamValidator {
    pub fn new(expected_session_id: impl Into<String>) -> Self {
        Self {
            expected_session_id: expected_session_id.into(),
            previous: None,
        }
    }

    pub fn accept(&mut self, record: &GnssRecord) -> Result<(), String> {
        if record.session_id != self.expected_session_id {
            return Err("GNSS session id mismatch".to_owned());
        }
        if let Some(prev) = &self.previous {
            if record.model_generation < prev.model_generation
                || (record.model_generation == prev.model_generation
                    && record.reset_generation < prev.reset_generation)
            {
                return Err("GNSS generation moved backward".to_owned());
            }
            let changed = record.model_generation != prev.model_generation
                || record.reset_generation != prev.reset_generation;
            if changed {
                if record.sequence != 0 {
                    return Err("GNSS generation must start at sequence zero".to_owned());
                }
            } else if record.sequence <= prev.sequence
                || record.timestamp_ns <= prev.timestamp_ns
                || record.frame_id != prev.frame_id
            {
                return Err(
                    "GNSS sequence/time must increase and frame must match within a generation"
                        .to_owned(),
                );
            }
        } else if record.sequence != 0 {
            return Err("GNSS generation must start at sequence zero".to_owned());
        }
        self.previous = Some(record.clone());
        Ok(())
    }
}
