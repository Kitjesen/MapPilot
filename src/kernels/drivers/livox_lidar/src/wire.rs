#![forbid(unsafe_code)]

//! `LTU1` binary wire records (28-byte header + packed little-endian payloads)
//! and navigation fixture pose/scan pairing state.

pub const LTU1_MAGIC: [u8; 4] = *b"LTU1";
pub const RECORD_HEADER_BYTES: usize = 28;
pub const RECORD_CLOUD: u8 = 1;
pub const RECORD_IMU: u8 = 2;
pub const RECORD_ODOM_PRIOR: u8 = 3;
pub const RECORD_REGISTERED_CLOUD: u8 = 4;

pub const MAX_REPLAY_PAYLOAD_BYTES: u32 = 256 * 1024 * 1024;

pub const POINT_BYTES: usize = 24;
pub const IMU_SAMPLE_BYTES: usize = 24;
pub const LEGACY_ODOM_PRIOR_BYTES: usize = 88;
pub const ODOM_PRIOR_BYTES: usize = 112;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RecordHeader {
    pub record_type: u8,
    pub reserved: [u8; 3],
    pub timestamp_ns: u64,
    pub sequence: u32,
    pub count: u32,
    pub payload_bytes: u32,
}

impl RecordHeader {
    pub fn encode_le(&self) -> [u8; RECORD_HEADER_BYTES] {
        let mut out = [0u8; RECORD_HEADER_BYTES];
        out[0..4].copy_from_slice(&LTU1_MAGIC);
        out[4] = self.record_type;
        out[5..8].copy_from_slice(&self.reserved);
        out[8..16].copy_from_slice(&self.timestamp_ns.to_le_bytes());
        out[16..20].copy_from_slice(&self.sequence.to_le_bytes());
        out[20..24].copy_from_slice(&self.count.to_le_bytes());
        out[24..28].copy_from_slice(&self.payload_bytes.to_le_bytes());
        out
    }

    pub fn decode_le(bytes: &[u8; RECORD_HEADER_BYTES]) -> Result<Self, &'static str> {
        if bytes[0..4] != LTU1_MAGIC {
            return Err("stdin record has bad magic");
        }
        Ok(Self {
            record_type: bytes[4],
            reserved: [bytes[5], bytes[6], bytes[7]],
            timestamp_ns: u64::from_le_bytes(bytes[8..16].try_into().unwrap()),
            sequence: u32::from_le_bytes(bytes[16..20].try_into().unwrap()),
            count: u32::from_le_bytes(bytes[20..24].try_into().unwrap()),
            payload_bytes: u32::from_le_bytes(bytes[24..28].try_into().unwrap()),
        })
    }
}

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
        let f32_at = |o: usize| f32::from_le_bytes(bytes[o..o + 4].try_into().unwrap());
        Some(Self {
            x: f32_at(0),
            y: f32_at(4),
            z: f32_at(8),
            intensity: f32_at(12),
            offset_time_ns: u32::from_le_bytes(bytes[16..20].try_into().unwrap()),
            tag: bytes[20],
            line: bytes[21],
            flags: u16::from_le_bytes(bytes[22..24].try_into().unwrap()),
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
        let f32_at = |o: usize| f32::from_le_bytes(bytes[o..o + 4].try_into().unwrap());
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
        let f64_at = |o: usize| f64::from_le_bytes(bytes[o..o + 8].try_into().unwrap());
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

    pub fn angular_velocity_valid(&self) -> bool {
        self.has_angular_velocity <= 1
            && (self.has_angular_velocity == 0
                || (self.wx.is_finite() && self.wy.is_finite() && self.wz.is_finite()))
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct NavigationFixtureObservation {
    pub sequence: u64,
    pub reset_epoch: u64,
    pub timestamp_ns: u64,
    pub pose: OdomPrior,
}

#[derive(Debug, Clone, Default)]
pub struct NavigationFixtureObservationState {
    has_pose: bool,
    pose_timestamp_ns: u64,
    latest_pose_timestamp_ns: u64,
    reset_epoch: u64,
    sequence: u64,
    pose: OdomPrior,
}

impl NavigationFixtureObservationState {
    pub fn new() -> Self {
        Self::default()
    }

    /// Rotates world-frame free-joint linear velocity into the body frame.
    pub fn body_velocity(pose: &OdomPrior) -> [f64; 3] {
        let (x, y, z, w) = (pose.qx, pose.qy, pose.qz, pose.qw);
        let s = 2.0 / (x * x + y * y + z * z + w * w);
        [
            (1.0 - s * (y * y + z * z)) * pose.vx
                + s * (x * y + w * z) * pose.vy
                + s * (x * z - w * y) * pose.vz,
            s * (x * y - w * z) * pose.vx
                + (1.0 - s * (x * x + z * z)) * pose.vy
                + s * (y * z + w * x) * pose.vz,
            s * (x * z + w * y) * pose.vx
                + s * (y * z - w * x) * pose.vy
                + (1.0 - s * (x * x + y * y)) * pose.vz,
        ]
    }

    pub fn record_pose(&mut self, timestamp_ns: u64, pose: OdomPrior) -> Result<bool, String> {
        if timestamp_ns == 0 || !Self::valid_pose(&pose) {
            self.invalidate();
            return Err("navigation fixture pose is invalid".to_owned());
        }
        self.pose_timestamp_ns = timestamp_ns;
        self.pose = pose;
        self.has_pose = true;
        let publish_live = timestamp_ns > self.latest_pose_timestamp_ns;
        if publish_live {
            self.latest_pose_timestamp_ns = timestamp_ns;
        }
        Ok(publish_live)
    }

    pub fn match_scan(&mut self, timestamp_ns: u64) -> Result<NavigationFixtureObservation, String> {
        if !self.has_pose {
            return Err("navigation fixture scan has no matching pose".to_owned());
        }
        if timestamp_ns == 0 || timestamp_ns != self.pose_timestamp_ns {
            return Err("navigation fixture scan timestamp does not match pose".to_owned());
        }
        if self.sequence == u64::MAX {
            return Err("navigation fixture observation sequence exhausted".to_owned());
        }
        if self.reset_epoch == 0 {
            self.reset_epoch = timestamp_ns;
        }
        self.sequence += 1;
        Ok(NavigationFixtureObservation {
            sequence: self.sequence,
            reset_epoch: self.reset_epoch,
            timestamp_ns,
            pose: self.pose,
        })
    }

    pub fn invalidate(&mut self) {
        self.has_pose = false;
        self.pose_timestamp_ns = 0;
        self.pose = OdomPrior::default();
    }

    fn valid_pose(pose: &OdomPrior) -> bool {
        let vals = [pose.x, pose.y, pose.z, pose.qx, pose.qy, pose.qz, pose.qw];
        if !vals.iter().all(|v| v.is_finite()) {
            return false;
        }
        let norm = pose.qx * pose.qx + pose.qy * pose.qy + pose.qz * pose.qz + pose.qw * pose.qw;
        norm.is_finite() && norm > 1e-12
    }
}
