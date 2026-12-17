#![forbid(unsafe_code)]

//! LTU1 binary sensor record protocol decoder and payload codecs.

use std::io::{Cursor, Read};

use crate::camera_record::{
    self, RecordHeader as CameraRecordHeader, RecordValidation as CameraRecordValidation,
};
use crate::gnss_protocol::{
    read_gnss_record, GnssReadStatus, GnssRecord, GNSS_HEADER_BYTES, GNSS_PAYLOAD_BYTES,
};
use crate::lidar_types::{
    ImuSample, LidarPoint, OdomPrior, IMU_SAMPLE_BYTES, LEGACY_ODOM_PRIOR_BYTES, ODOM_PRIOR_BYTES,
    POINT_BYTES,
};
use crate::measurement_protocol::{
    decode_measurement_payload as decode_ltm1_payload, MeasurementRecord,
    MAX_MEASUREMENT_PAYLOAD_BYTES, MEASUREMENT_HEADER_BYTES,
};

pub const SENSOR_RECORD_HEADER_BYTES: usize = 28;
pub const MAX_SENSOR_RECORD_PAYLOAD_BYTES: u32 = 256 * 1024 * 1024;
const MAGIC: [u8; 4] = *b"LTU1";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum SensorRecordType {
    Cloud = 1,
    Imu = 2,
    OdomPrior = 3,
    RegisteredCloud = 4,
    Camera = 5,
    SimulationClock = 6,
    RegisteredCloudWithOrigin = 7,
    Gnss = 8,
    Measurement = 9,
    JointState = 10,
}

impl SensorRecordType {
    pub fn from_u8(raw: u8) -> Option<Self> {
        match raw {
            1 => Some(Self::Cloud),
            2 => Some(Self::Imu),
            3 => Some(Self::OdomPrior),
            4 => Some(Self::RegisteredCloud),
            5 => Some(Self::Camera),
            6 => Some(Self::SimulationClock),
            7 => Some(Self::RegisteredCloudWithOrigin),
            8 => Some(Self::Gnss),
            9 => Some(Self::Measurement),
            10 => Some(Self::JointState),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Cloud => "cloud",
            Self::Imu => "imu",
            Self::OdomPrior => "odom_prior",
            Self::RegisteredCloud => "registered_cloud",
            Self::RegisteredCloudWithOrigin => "registered_cloud_with_origin",
            Self::Camera => "camera",
            Self::SimulationClock => "simulation_clock",
            Self::Gnss => "gnss",
            Self::Measurement => "measurement",
            Self::JointState => "joint_state",
        }
    }

    pub fn is_point_record(self) -> bool {
        matches!(
            self,
            Self::Cloud | Self::RegisteredCloud | Self::RegisteredCloudWithOrigin
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SensorRecordHeader {
    pub record_type: SensorRecordType,
    pub timestamp_ns: u64,
    pub sequence: u32,
    pub count: u32,
    pub payload_bytes: u32,
}

impl Default for SensorRecordHeader {
    fn default() -> Self {
        Self {
            record_type: SensorRecordType::Cloud,
            timestamp_ns: 0,
            sequence: 0,
            count: 0,
            payload_bytes: 0,
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct SensorRecord {
    pub header: SensorRecordHeader,
    pub payload: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CameraRecord {
    pub header: CameraRecordHeader,
    pub payload: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct JointStateRecord {
    pub robot_model: String,
    pub names: Vec<String>,
    pub position: Vec<f64>,
    pub velocity: Vec<f64>,
    pub effort: Vec<f64>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SensorRecordStats {
    pub clouds: u64,
    pub imu: u64,
    pub odom_priors: u64,
    pub registered_clouds: u64,
    pub camera: u64,
    pub simulation_clocks: u64,
    pub gnss: u64,
    pub measurements: u64,
    pub joint_states: u64,
    pub bytes: u64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SensorRecordReadStatus {
    Ok(SensorRecord),
    Eof,
    Error(String),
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

pub fn validate_sensor_record_header(header: &SensorRecordHeader) -> Result<(), String> {
    if header.payload_bytes > MAX_SENSOR_RECORD_PAYLOAD_BYTES {
        return Err("LTU1 payload exceeds 256 MiB safety limit".to_owned());
    }
    if header.record_type.is_point_record() {
        let point_size = POINT_BYTES as u32;
        if header.count > u32::MAX / point_size {
            return Err("LTU1 point count overflows payload byte calculation".to_owned());
        }
        let origin_bytes: u64 =
            if header.record_type == SensorRecordType::RegisteredCloudWithOrigin {
                24
            } else {
                0
            };
        if header.payload_bytes as u64 != (header.count as u64) * (point_size as u64) + origin_bytes
        {
            return Err(format!(
                "LTU1 {} payload size mismatch",
                header.record_type.name()
            ));
        }
        return Ok(());
    }
    match header.record_type {
        SensorRecordType::Imu => {
            if header.count != 1 || header.payload_bytes != IMU_SAMPLE_BYTES as u32 {
                return Err("LTU1 imu payload must contain exactly one ImuSample".to_owned());
            }
            Ok(())
        }
        SensorRecordType::Gnss => {
            if header.count != 1 || header.payload_bytes != GNSS_HEADER_BYTES + GNSS_PAYLOAD_BYTES {
                return Err(
                    "LTU1 gnss payload must contain exactly one 300-byte LTGN record".to_owned(),
                );
            }
            Ok(())
        }
        SensorRecordType::Measurement => {
            if header.count == 0
                || header.payload_bytes < MEASUREMENT_HEADER_BYTES as u32
                || header.payload_bytes > MAX_MEASUREMENT_PAYLOAD_BYTES
            {
                return Err(
                    "LTU1 measurement requires positive count and 76-byte..32 MiB payload"
                        .to_owned(),
                );
            }
            Ok(())
        }
        SensorRecordType::OdomPrior => {
            if header.count != 1
                || (header.payload_bytes != ODOM_PRIOR_BYTES as u32
                    && header.payload_bytes != LEGACY_ODOM_PRIOR_BYTES as u32)
            {
                return Err("LTU1 odom prior payload must contain exactly one OdomPrior".to_owned());
            }
            Ok(())
        }
        SensorRecordType::Camera => {
            let camera_header_bytes = camera_record::RECORD_HEADER_BYTES as u32;
            if header.count != 1 {
                return Err("LTU1 camera payload must contain exactly one LTOB record".to_owned());
            }
            if header.payload_bytes < camera_header_bytes
                || header.payload_bytes > camera_header_bytes + camera_record::MAX_PAYLOAD_BYTES
            {
                return Err(
                    "LTU1 camera payload size is outside the LTOB safety limit".to_owned()
                );
            }
            Ok(())
        }
        SensorRecordType::SimulationClock => {
            if header.count != 1 || header.payload_bytes != 0 {
                return Err(
                    "LTU1 simulation clock payload must contain exactly one empty record".to_owned(),
                );
            }
            if header.timestamp_ns / 1_000_000_000 > i32::MAX as u64 {
                return Err(
                    "LTU1 simulation clock timestamp exceeds int32 seconds range".to_owned()
                );
            }
            Ok(())
        }
        SensorRecordType::JointState => {
            if header.count == 0 || header.count > 256 || header.payload_bytes < 2 {
                return Err("LTU1 joint_state requires 1..=256 joints".to_owned());
            }
            Ok(())
        }
        SensorRecordType::Cloud
        | SensorRecordType::RegisteredCloud
        | SensorRecordType::RegisteredCloudWithOrigin => unreachable!(),
    }
}

pub fn read_sensor_record<R: Read>(input: &mut R) -> SensorRecordReadStatus {
    let mut header_bytes = [0u8; SENSOR_RECORD_HEADER_BYTES];
    let header_read = match read_buf_eof_aware(input, &mut header_bytes) {
        Ok(n) => n,
        Err(e) => return SensorRecordReadStatus::Error(format!("LTU1 header read failed: {e}")),
    };
    if header_read == 0 {
        return SensorRecordReadStatus::Eof;
    }
    if header_read != SENSOR_RECORD_HEADER_BYTES {
        return SensorRecordReadStatus::Error(format!(
            "truncated LTU1 header: expected 28 bytes, got {header_read}"
        ));
    }
    if header_bytes[0..4] != MAGIC {
        return SensorRecordReadStatus::Error("bad LTU1 magic".to_owned());
    }
    if header_bytes[5] != 0 || header_bytes[6] != 0 || header_bytes[7] != 0 {
        return SensorRecordReadStatus::Error(
            "LTU1 reserved header bytes must be zero".to_owned(),
        );
    }
    let raw_type = header_bytes[4];
    let Some(record_type) = SensorRecordType::from_u8(raw_type) else {
        return SensorRecordReadStatus::Error(format!("unknown LTU1 record type: {raw_type}"));
    };

    let header = SensorRecordHeader {
        record_type,
        timestamp_ns: u64::from_le_bytes([
            header_bytes[8],
            header_bytes[9],
            header_bytes[10],
            header_bytes[11],
            header_bytes[12],
            header_bytes[13],
            header_bytes[14],
            header_bytes[15],
        ]),
        sequence: u32::from_le_bytes([
            header_bytes[16],
            header_bytes[17],
            header_bytes[18],
            header_bytes[19],
        ]),
        count: u32::from_le_bytes([
            header_bytes[20],
            header_bytes[21],
            header_bytes[22],
            header_bytes[23],
        ]),
        payload_bytes: u32::from_le_bytes([
            header_bytes[24],
            header_bytes[25],
            header_bytes[26],
            header_bytes[27],
        ]),
    };

    if let Err(err) = validate_sensor_record_header(&header) {
        return SensorRecordReadStatus::Error(err);
    }

    let mut payload = vec![0u8; header.payload_bytes as usize];
    if !payload.is_empty() {
        let payload_read = match read_buf_eof_aware(input, &mut payload) {
            Ok(n) => n,
            Err(e) => {
                return SensorRecordReadStatus::Error(format!("LTU1 payload read failed: {e}"))
            }
        };
        if payload_read != payload.len() {
            return SensorRecordReadStatus::Error(format!(
                "truncated LTU1 {} payload: expected {} bytes, got {payload_read}",
                header.record_type.name(),
                payload.len()
            ));
        }
    }

    let record = SensorRecord { header, payload };
    match record.header.record_type {
        SensorRecordType::Camera => {
            if let Err(err) = decode_camera_payload(&record) {
                return SensorRecordReadStatus::Error(err);
            }
        }
        SensorRecordType::Gnss => {
            if let Err(err) = decode_gnss_payload(&record) {
                return SensorRecordReadStatus::Error(err);
            }
        }
        SensorRecordType::Measurement => {
            if let Err(err) = decode_measurement_record(&record) {
                return SensorRecordReadStatus::Error(err);
            }
        }
        _ => {}
    }

    SensorRecordReadStatus::Ok(record)
}

fn require_record_type(record: &SensorRecord, expected: SensorRecordType) -> Result<(), String> {
    if record.header.record_type != expected {
        return Err(format!(
            "record type mismatch: expected {}, got {}",
            expected.name(),
            record.header.record_type.name()
        ));
    }
    Ok(())
}

pub fn decode_point_payload(record: &SensorRecord) -> Result<Vec<LidarPoint>, String> {
    if !record.header.record_type.is_point_record() {
        return Err("record does not contain points".to_owned());
    }
    let offset = if record.header.record_type == SensorRecordType::RegisteredCloudWithOrigin {
        24
    } else {
        0
    };
    let count = record.header.count as usize;
    let needed = offset + count * POINT_BYTES;
    if record.payload.len() < needed {
        return Err("point payload truncated".to_owned());
    }
    let mut points = Vec::with_capacity(count);
    for i in 0..count {
        let base = offset + i * POINT_BYTES;
        let pt = LidarPoint::decode_le(&record.payload[base..base + POINT_BYTES])
            .ok_or_else(|| "point decode failed".to_owned())?;
        points.push(pt);
    }
    Ok(points)
}

pub fn decode_sensor_origin(record: &SensorRecord) -> Result<Option<[f64; 3]>, String> {
    if record.header.record_type != SensorRecordType::RegisteredCloudWithOrigin {
        return Ok(None);
    }
    if record.payload.len() < 24 {
        return Err("registered cloud origin truncated".to_owned());
    }
    let f64_at = |o: usize| {
        f64::from_le_bytes([
            record.payload[o],
            record.payload[o + 1],
            record.payload[o + 2],
            record.payload[o + 3],
            record.payload[o + 4],
            record.payload[o + 5],
            record.payload[o + 6],
            record.payload[o + 7],
        ])
    };
    let origin = [f64_at(0), f64_at(8), f64_at(16)];
    if !origin.iter().all(|v| v.is_finite()) {
        return Err("registered cloud origin is not finite".to_owned());
    }
    Ok(Some(origin))
}

pub fn decode_imu_payload(record: &SensorRecord) -> Result<ImuSample, String> {
    require_record_type(record, SensorRecordType::Imu)?;
    ImuSample::decode_le(&record.payload).ok_or_else(|| "LTU1 imu payload truncated".to_owned())
}

pub fn decode_odom_prior_payload(record: &SensorRecord) -> Result<OdomPrior, String> {
    require_record_type(record, SensorRecordType::OdomPrior)?;
    let prior = OdomPrior::decode_le(&record.payload)
        .ok_or_else(|| "LTU1 odom prior payload invalid size".to_owned())?;
    if prior.has_angular_velocity > 1
        || (prior.has_angular_velocity != 0
            && (!prior.wx.is_finite() || !prior.wy.is_finite() || !prior.wz.is_finite()))
    {
        return Err("LTU1 odom prior angular velocity is invalid".to_owned());
    }
    Ok(prior)
}

pub fn decode_camera_payload(record: &SensorRecord) -> Result<CameraRecord, String> {
    require_record_type(record, SensorRecordType::Camera)?;
    if record.payload.len() < camera_record::RECORD_HEADER_BYTES {
        return Err("LTU1 camera payload is missing the LTOB header".to_owned());
    }
    let header = CameraRecordHeader::decode_le(&record.payload)
        .ok_or_else(|| "LTU1 camera payload is missing the LTOB header".to_owned())?;
    let validation = camera_record::validate_record_header(&header);
    if validation != CameraRecordValidation::Valid {
        return Err(validation.reason().to_owned());
    }
    let payload_bytes = record.payload.len() - camera_record::RECORD_HEADER_BYTES;
    if payload_bytes != header.payload_size as usize {
        return Err("LTU1 camera payload does not match the LTOB payload size".to_owned());
    }
    Ok(CameraRecord {
        header,
        payload: record.payload[camera_record::RECORD_HEADER_BYTES..].to_vec(),
    })
}

pub fn decode_gnss_payload(record: &SensorRecord) -> Result<GnssRecord, String> {
    require_record_type(record, SensorRecordType::Gnss)?;
    let expected = (GNSS_HEADER_BYTES + GNSS_PAYLOAD_BYTES) as usize;
    if record.header.count != 1
        || record.header.payload_bytes as usize != expected
        || record.payload.len() != expected
    {
        return Err("LTU1 gnss requires one complete 300-byte LTGN record".to_owned());
    }
    let mut cursor = Cursor::new(&record.payload);
    let gnss = match read_gnss_record(&mut cursor) {
        GnssReadStatus::Ok(g) => g,
        GnssReadStatus::Eof => return Err("LTU1 gnss: unexpected EOF".to_owned()),
        GnssReadStatus::Error(err) => return Err(format!("LTU1 gnss: {err}")),
    };
    if gnss.timestamp_ns != record.header.timestamp_ns
        || gnss.sequence != record.header.sequence as u64
    {
        return Err("LTU1 gnss outer/inner timestamp or sequence mismatch".to_owned());
    }
    Ok(gnss)
}

pub fn decode_measurement_record(record: &SensorRecord) -> Result<MeasurementRecord, String> {
    require_record_type(record, SensorRecordType::Measurement)?;
    if record.header.payload_bytes as usize != record.payload.len() {
        return Err("LTU1 measurement payload byte count mismatch".to_owned());
    }
    let measurement = decode_ltm1_payload(&record.payload)?;
    if measurement.sim_time_ns != record.header.timestamp_ns
        || measurement.sequence != record.header.sequence as u64
        || (measurement.rows as u64) * (measurement.columns as u64) != record.header.count as u64
    {
        return Err("LTU1 measurement outer/inner time, sequence or count mismatch".to_owned());
    }
    Ok(measurement)
}

pub fn decode_joint_state_payload(record: &SensorRecord) -> Result<JointStateRecord, String> {
    require_record_type(record, SensorRecordType::JointState)?;
    let buf = &record.payload;
    let mut off = 0usize;
    let read_str = |off: &mut usize| -> Result<String, String> {
        if *off + 2 > buf.len() {
            return Err("LTU1 joint_state truncated string length".to_owned());
        }
        let len = u16::from_le_bytes([buf[*off], buf[*off + 1]]) as usize;
        *off += 2;
        if *off + len > buf.len() {
            return Err("LTU1 joint_state truncated string bytes".to_owned());
        }
        let s = std::str::from_utf8(&buf[*off..*off + len])
            .map_err(|_| "LTU1 joint_state invalid UTF-8".to_owned())?
            .to_owned();
        *off += len;
        Ok(s)
    };
    let read_f64 = |off: &mut usize| -> Result<f64, String> {
        if *off + 8 > buf.len() {
            return Err("LTU1 joint_state truncated float64".to_owned());
        }
        let v = f64::from_le_bytes([
            buf[*off],
            buf[*off + 1],
            buf[*off + 2],
            buf[*off + 3],
            buf[*off + 4],
            buf[*off + 5],
            buf[*off + 6],
            buf[*off + 7],
        ]);
        *off += 8;
        if !v.is_finite() {
            return Err("LTU1 joint_state contains non-finite float".to_owned());
        }
        Ok(v)
    };
    let robot_model = read_str(&mut off)?;
    let count = record.header.count as usize;
    let mut names = Vec::with_capacity(count);
    let mut position = Vec::with_capacity(count);
    let mut velocity = Vec::with_capacity(count);
    let mut effort = Vec::with_capacity(count);
    for _ in 0..count {
        names.push(read_str(&mut off)?);
        position.push(read_f64(&mut off)?);
        velocity.push(read_f64(&mut off)?);
        effort.push(read_f64(&mut off)?);
    }
    if off != buf.len() {
        return Err("LTU1 joint_state has trailing payload bytes".to_owned());
    }
    Ok(JointStateRecord {
        robot_model,
        names,
        position,
        velocity,
        effort,
    })
}

pub fn accumulate_sensor_record_stats(record: &SensorRecord, stats: &mut SensorRecordStats) {
    stats.bytes += (SENSOR_RECORD_HEADER_BYTES + record.payload.len()) as u64;
    match record.header.record_type {
        SensorRecordType::Cloud => stats.clouds += 1,
        SensorRecordType::Imu => stats.imu += 1,
        SensorRecordType::OdomPrior => stats.odom_priors += 1,
        SensorRecordType::RegisteredCloud | SensorRecordType::RegisteredCloudWithOrigin => {
            stats.registered_clouds += 1;
        }
        SensorRecordType::Camera => stats.camera += 1,
        SensorRecordType::SimulationClock => stats.simulation_clocks += 1,
        SensorRecordType::Gnss => stats.gnss += 1,
        SensorRecordType::Measurement => stats.measurements += 1,
        SensorRecordType::JointState => stats.joint_states += 1,
    }
}

pub fn encode_sensor_record(
    record_type: SensorRecordType,
    timestamp_ns: u64,
    sequence: u32,
    count: u32,
    payload: &[u8],
) -> Vec<u8> {
    let mut out = Vec::with_capacity(SENSOR_RECORD_HEADER_BYTES + payload.len());
    out.extend_from_slice(&MAGIC);
    out.push(record_type as u8);
    out.extend_from_slice(&[0u8; 3]);
    out.extend_from_slice(&timestamp_ns.to_le_bytes());
    out.extend_from_slice(&sequence.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&(payload.len() as u32).to_le_bytes());
    out.extend_from_slice(payload);
    out
}
