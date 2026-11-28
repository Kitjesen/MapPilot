#![forbid(unsafe_code)]

//! Binary wire types matching `src/drivers/real/lidar/native/module.hpp`.

pub const POINT_BYTES: usize = 24;
pub const IMU_SAMPLE_BYTES: usize = 24;
pub const LEGACY_ODOM_PRIOR_BYTES: usize = 88;
pub const ODOM_PRIOR_BYTES: usize = 112;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LidarPoint {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub intensity: f32,
    pub offset_time_ns: u32,
    pub tag: u8,
    pub line: u8,
    pub flags: u16,
}

impl LidarPoint {
    pub fn decode_le(bytes: &[u8]) -> Option<Self> {
        if bytes.len() < POINT_BYTES {
            return None;
        }
        let f32_at = |o: usize| {
            f32::from_le_bytes([bytes[o], bytes[o + 1], bytes[o + 2], bytes[o + 3]])
        };
        Some(Self {
            x: f32_at(0),
            y: f32_at(4),
            z: f32_at(8),
            intensity: f32_at(12),
            offset_time_ns: u32::from_le_bytes([bytes[16], bytes[17], bytes[18], bytes[19]]),
            tag: bytes[20],
            line: bytes[21],
            flags: u16::from_le_bytes([bytes[22], bytes[23]]),
        })
    }

    pub fn encode_le(&self) -> [u8; POINT_BYTES] {
        let mut out = [0u8; POINT_BYTES];
        out[0..4].copy_from_slice(&self.x.to_le_bytes());
        out[4..8].copy_from_slice(&self.y.to_le_bytes());
        out[8..12].copy_from_slice(&self.z.to_le_bytes());
        out[12..16].copy_from_slice(&self.intensity.to_le_bytes());
        out[16..20].copy_from_slice(&self.offset_time_ns.to_le_bytes());
        out[20] = self.tag;
        out[21] = self.line;
        out[22..24].copy_from_slice(&self.flags.to_le_bytes());
        out
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ImuSample {
    pub gyro_x: f32,
    pub gyro_y: f32,
    pub gyro_z: f32,
    pub acc_x: f32,
    pub acc_y: f32,
    pub acc_z: f32,
}

impl ImuSample {
    pub fn decode_le(bytes: &[u8]) -> Option<Self> {
        if bytes.len() < IMU_SAMPLE_BYTES {
            return None;
        }
        let f32_at = |o: usize| {
            f32::from_le_bytes([bytes[o], bytes[o + 1], bytes[o + 2], bytes[o + 3]])
        };
        Some(Self {
            gyro_x: f32_at(0),
            gyro_y: f32_at(4),
            gyro_z: f32_at(8),
            acc_x: f32_at(12),
            acc_y: f32_at(16),
            acc_z: f32_at(20),
        })
    }

    pub fn encode_le(&self) -> [u8; IMU_SAMPLE_BYTES] {
        let mut out = [0u8; IMU_SAMPLE_BYTES];
        out[0..4].copy_from_slice(&self.gyro_x.to_le_bytes());
        out[4..8].copy_from_slice(&self.gyro_y.to_le_bytes());
        out[8..12].copy_from_slice(&self.gyro_z.to_le_bytes());
        out[12..16].copy_from_slice(&self.acc_x.to_le_bytes());
        out[16..20].copy_from_slice(&self.acc_y.to_le_bytes());
        out[20..24].copy_from_slice(&self.acc_z.to_le_bytes());
        out
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct OdomPrior {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub qx: f64,
    pub qy: f64,
    pub qz: f64,
    pub qw: f64,
    pub vx: f64,
    pub vy: f64,
    pub vz: f64,
    pub has_velocity: u8,
    pub has_angular_velocity: u8,
    pub reserved: [u8; 6],
    pub wx: f64,
    pub wy: f64,
    pub wz: f64,
}

impl OdomPrior {
    pub fn decode_le(bytes: &[u8]) -> Option<Self> {
        if bytes.len() != ODOM_PRIOR_BYTES && bytes.len() != LEGACY_ODOM_PRIOR_BYTES {
            return None;
        }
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
        let mut prior = Self {
            x: f64_at(0),
            y: f64_at(8),
            z: f64_at(16),
            qx: f64_at(24),
            qy: f64_at(32),
            qz: f64_at(40),
            qw: f64_at(48),
            vx: f64_at(56),
            vy: f64_at(64),
            vz: f64_at(72),
            has_velocity: bytes[80],
            has_angular_velocity: 0,
            reserved: [0u8; 6],
            wx: 0.0,
            wy: 0.0,
            wz: 0.0,
        };
        if bytes.len() == ODOM_PRIOR_BYTES {
            prior.has_angular_velocity = bytes[81];
            prior.reserved.copy_from_slice(&bytes[82..88]);
            prior.wx = f64_at(88);
            prior.wy = f64_at(96);
            prior.wz = f64_at(104);
        }
        Some(prior)
    }

    pub fn encode_le(&self) -> [u8; ODOM_PRIOR_BYTES] {
        let mut out = [0u8; ODOM_PRIOR_BYTES];
        out[0..8].copy_from_slice(&self.x.to_le_bytes());
        out[8..16].copy_from_slice(&self.y.to_le_bytes());
        out[16..24].copy_from_slice(&self.z.to_le_bytes());
        out[24..32].copy_from_slice(&self.qx.to_le_bytes());
        out[32..40].copy_from_slice(&self.qy.to_le_bytes());
        out[40..48].copy_from_slice(&self.qz.to_le_bytes());
        out[48..56].copy_from_slice(&self.qw.to_le_bytes());
        out[56..64].copy_from_slice(&self.vx.to_le_bytes());
        out[64..72].copy_from_slice(&self.vy.to_le_bytes());
        out[72..80].copy_from_slice(&self.vz.to_le_bytes());
        out[80] = self.has_velocity;
        out[81] = self.has_angular_velocity;
        out[82..88].copy_from_slice(&self.reserved);
        out[88..96].copy_from_slice(&self.wx.to_le_bytes());
        out[96..104].copy_from_slice(&self.wy.to_le_bytes());
        out[104..112].copy_from_slice(&self.wz.to_le_bytes());
        out
    }
}
