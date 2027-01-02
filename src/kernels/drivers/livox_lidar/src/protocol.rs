#![forbid(unsafe_code)]

//! Wire-compatible Livox SDK2 command framing, TLV parameter codecs, and
//! 36-byte Ethernet point-cloud / IMU packet parsers (MID-360, MID-360S, HAP).

use std::f32::consts::PI;
use std::net::Ipv4Addr;
use std::sync::OnceLock;

use crate::crc::{crc16_ccitt_false, crc32_ieee};
use crate::wire::{ImuSample, LidarPoint};

fn spherical_sin_cos_lut() -> &'static [(f32, f32); 36_000] {
    static LUT: OnceLock<Box<[(f32, f32); 36_000]>> = OnceLock::new();
    LUT.get_or_init(|| {
        const CENTIDEG_TO_RAD: f32 = PI / 18_000.0;
        let mut table = Vec::with_capacity(36_000);
        for i in 0..36_000u32 {
            table.push((i as f32 * CENTIDEG_TO_RAD).sin_cos());
        }
        table.into_boxed_slice().try_into().unwrap()
    })
}

#[inline(always)]
fn spherical_sin_cos(centideg: u16, lut: &[(f32, f32); 36_000]) -> (f32, f32) {
    const CENTIDEG_TO_RAD: f32 = PI / 18_000.0;
    let idx = centideg as usize;
    if idx < 36_000 {
        lut[idx]
    } else {
        (centideg as f32 * CENTIDEG_TO_RAD).sin_cos()
    }
}

pub const SDK_SOF: u8 = 0xAA;
pub const SDK_VERSION: u8 = 0;
pub const CMD_HEADER_LEN: usize = 24;
pub const ETH_HEADER_LEN: usize = 36;
pub const MAX_CMD_BUFFER_LEN: usize = 1400;

pub const DETECTION_PORT: u16 = 56000;

pub const MID360_LIDAR_CMD_PORT: u16 = 56100;
pub const MID360_LIDAR_PUSH_PORT: u16 = 56200;
pub const MID360_LIDAR_POINT_PORT: u16 = 56300;
pub const MID360_LIDAR_IMU_PORT: u16 = 56400;
pub const MID360_LIDAR_LOG_PORT: u16 = 56500;

pub const MID360_HOST_CMD_PORT: u16 = 56101;
pub const MID360_HOST_PUSH_PORT: u16 = 56201;
pub const MID360_HOST_POINT_PORT: u16 = 56301;
pub const MID360_HOST_IMU_PORT: u16 = 56401;
pub const MID360_HOST_LOG_PORT: u16 = 56501;

pub const HAP_LIDAR_CMD_PORT: u16 = 56000;
pub const HAP_LIDAR_POINT_PORT: u16 = 57000;
pub const HAP_LIDAR_IMU_PORT: u16 = 58000;

pub const DEV_TYPE_MID360: u8 = 9;
pub const DEV_TYPE_INDUSTRIAL_HAP: u8 = 10;
pub const DEV_TYPE_HAP: u8 = 15;
pub const DEV_TYPE_MID360S: u8 = 35;

pub const CMD_ID_LIDAR_SEARCH: u16 = 0x0000;
pub const CMD_ID_WORK_MODE_CONTROL: u16 = 0x0100;
pub const CMD_ID_GET_INTERNAL_INFO: u16 = 0x0101;
pub const CMD_ID_PUSH_MSG: u16 = 0x0102;

pub const CMD_TYPE_CMD: u8 = 0;
pub const CMD_TYPE_ACK: u8 = 1;

pub const SENDER_HOST: u8 = 0;
pub const SENDER_LIDAR: u8 = 1;

pub const KEY_PCL_DATA_TYPE: u16 = 0x0000;
pub const KEY_PATTERN_MODE: u16 = 0x0001;
pub const KEY_DUAL_EMIT_EN: u16 = 0x0002;
pub const KEY_POINT_SEND_EN: u16 = 0x0003;
pub const KEY_LIDAR_IP_CFG: u16 = 0x0004;
pub const KEY_STATE_INFO_HOST_IP_CFG: u16 = 0x0005;
pub const KEY_POINT_DATA_HOST_IP_CFG: u16 = 0x0006;
pub const KEY_IMU_HOST_IP_CFG: u16 = 0x0007;
pub const KEY_INSTALL_ATTITUDE: u16 = 0x0012;
pub const KEY_WORK_MODE: u16 = 0x001A;
pub const KEY_IMU_DATA_EN: u16 = 0x001C;
pub const KEY_FW_TYPE: u16 = 0x8010;

pub const WORK_MODE_NORMAL: u8 = 0x01;
pub const WORK_MODE_WAKE_UP: u8 = 0x02;
pub const WORK_MODE_SLEEP: u8 = 0x03;

pub const DATA_TYPE_IMU: u8 = 0x00;
pub const DATA_TYPE_CARTESIAN_HIGH: u8 = 0x01;
pub const DATA_TYPE_CARTESIAN_LOW: u8 = 0x02;
pub const DATA_TYPE_SPHERICAL: u8 = 0x03;

pub const TIME_TYPE_NO_SYNC: u8 = 0;
pub const TIME_TYPE_PTP: u8 = 1;
pub const TIME_TYPE_GPS: u8 = 2;

pub const LINE_COUNT_DEFAULT: u8 = 1;
pub const LINE_COUNT_MID360: u8 = 4;
pub const LINE_COUNT_HAP: u8 = 6;

pub const CARTESIAN_HIGH_POINT_BYTES: usize = 14;
pub const CARTESIAN_LOW_POINT_BYTES: usize = 8;
pub const SPHERICAL_POINT_BYTES: usize = 10;
pub const IMU_RAW_POINT_BYTES: usize = 24;

pub fn is_mid360_family(dev_type: u8) -> bool {
    matches!(dev_type, DEV_TYPE_MID360 | DEV_TYPE_MID360S)
}

pub fn is_hap_family(dev_type: u8) -> bool {
    matches!(dev_type, DEV_TYPE_INDUSTRIAL_HAP | DEV_TYPE_HAP)
}

pub fn line_count_for_device(dev_type: u8) -> u8 {
    if is_hap_family(dev_type) {
        LINE_COUNT_HAP
    } else if is_mid360_family(dev_type) {
        LINE_COUNT_MID360
    } else {
        LINE_COUNT_DEFAULT
    }
}

/// Computes the SDK2 `uint32_t` device handle matching `inet_addr` / `sin_addr.s_addr`.
pub fn handle_from_ipv4(ip: Ipv4Addr) -> u32 {
    u32::from_ne_bytes(ip.octets())
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CmdFrame {
    pub version: u8,
    pub seq_num: u32,
    pub cmd_id: u16,
    pub cmd_type: u8,
    pub sender_type: u8,
    pub data: Vec<u8>,
}

/// Packs a Livox SDK2 command frame with the 24-byte header, CRC16-H (bytes 0..18),
/// and CRC32-D (payload bytes, 0 when empty).
pub fn encode_cmd_frame(frame: &CmdFrame) -> Vec<u8> {
    let total_len = CMD_HEADER_LEN + frame.data.len();
    let mut buf = vec![0u8; total_len];
    buf[0] = SDK_SOF;
    buf[1] = frame.version;
    buf[2..4].copy_from_slice(&(total_len as u16).to_le_bytes());
    buf[4..8].copy_from_slice(&(frame.seq_num & 0xFFFF).to_le_bytes());
    buf[8..10].copy_from_slice(&frame.cmd_id.to_le_bytes());
    buf[10] = frame.cmd_type;
    buf[11] = frame.sender_type;
    // bytes 12..18 are zeroed rsvd[6]
    let crc16_h = crc16_ccitt_false(&buf[0..18]);
    buf[18..20].copy_from_slice(&crc16_h.to_le_bytes());
    let crc32_d = if frame.data.is_empty() {
        0
    } else {
        crc32_ieee(&frame.data)
    };
    buf[20..24].copy_from_slice(&crc32_d.to_le_bytes());
    buf[24..].copy_from_slice(&frame.data);
    buf
}

/// Validates and decodes a Livox SDK2 command frame.
pub fn decode_cmd_frame(buf: &[u8]) -> Option<CmdFrame> {
    if buf.len() < CMD_HEADER_LEN {
        return None;
    }
    if buf[0] != SDK_SOF || buf[1] != SDK_VERSION {
        return None;
    }
    let length = u16::from_le_bytes([buf[2], buf[3]]) as usize;
    if length < CMD_HEADER_LEN || length > buf.len() {
        return None;
    }
    let crc16_h = u16::from_le_bytes([buf[18], buf[19]]);
    if crc16_ccitt_false(&buf[0..18]) != crc16_h {
        return None;
    }
    let payload = &buf[CMD_HEADER_LEN..length];
    let crc32_d = u32::from_le_bytes(buf[20..24].try_into().unwrap());
    let expected_crc32 = if payload.is_empty() {
        0
    } else {
        crc32_ieee(payload)
    };
    if crc32_d != expected_crc32 {
        return None;
    }
    Some(CmdFrame {
        version: buf[1],
        seq_num: u32::from_le_bytes(buf[4..8].try_into().unwrap()),
        cmd_id: u16::from_le_bytes([buf[8], buf[9]]),
        cmd_type: buf[10],
        sender_type: buf[11],
        data: payload.to_vec(),
    })
}

/// 24-byte `DetectionData` ACK payload for `CMD_ID_LIDAR_SEARCH (0x0000)`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DetectionAck {
    pub ret_code: u8,
    pub dev_type: u8,
    pub sn: [u8; 16],
    pub lidar_ip: Ipv4Addr,
    pub cmd_port: u16,
}

impl DetectionAck {
    pub const LEN: usize = 24;

    pub fn decode(data: &[u8]) -> Option<Self> {
        if data.len() < Self::LEN {
            return None;
        }
        let mut sn = [0u8; 16];
        sn.copy_from_slice(&data[2..18]);
        let lidar_ip = Ipv4Addr::new(data[18], data[19], data[20], data[21]);
        let cmd_port = u16::from_le_bytes([data[22], data[23]]);
        Some(Self {
            ret_code: data[0],
            dev_type: data[1],
            sn,
            lidar_ip,
            cmd_port,
        })
    }

    pub fn encode(&self) -> [u8; Self::LEN] {
        let mut out = [0u8; Self::LEN];
        out[0] = self.ret_code;
        out[1] = self.dev_type;
        out[2..18].copy_from_slice(&self.sn);
        out[18..22].copy_from_slice(&self.lidar_ip.octets());
        out[22..24].copy_from_slice(&self.cmd_port.to_le_bytes());
        out
    }

    pub fn sn_str(&self) -> String {
        let end = self.sn.iter().position(|&b| b == 0).unwrap_or(self.sn.len());
        String::from_utf8_lossy(&self.sn[..end]).into_owned()
    }
}

/// 3-byte `LivoxLidarAsyncControlResponse` payload for `0x0100` ACKs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AsyncControlAck {
    pub ret_code: u8,
    pub error_key: u16,
}

impl AsyncControlAck {
    pub const LEN: usize = 3;

    pub fn decode(data: &[u8]) -> Option<Self> {
        if data.len() < Self::LEN {
            return None;
        }
        Some(Self {
            ret_code: data[0],
            error_key: u16::from_le_bytes([data[1], data[2]]),
        })
    }

    pub fn encode(&self) -> [u8; Self::LEN] {
        let mut out = [0u8; Self::LEN];
        out[0] = self.ret_code;
        out[1..3].copy_from_slice(&self.error_key.to_le_bytes());
        out
    }
}

/// `LivoxLidarDiagInternalInfoResponse` payload for `0x0101` ACKs.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DiagInternalInfoAck {
    pub ret_code: u8,
    pub param_num: u16,
    pub params: Vec<(u16, Vec<u8>)>,
}

impl DiagInternalInfoAck {
    pub fn decode(data: &[u8]) -> Option<Self> {
        if data.len() < 3 {
            return None;
        }
        let ret_code = data[0];
        let param_num = u16::from_le_bytes([data[1], data[2]]);
        let mut off = 3usize;
        let mut params = Vec::with_capacity(param_num as usize);
        while off + 4 <= data.len() {
            let key = u16::from_le_bytes([data[off], data[off + 1]]);
            let len = u16::from_le_bytes([data[off + 2], data[off + 3]]) as usize;
            off += 4;
            if off + len > data.len() {
                return None;
            }
            params.push((key, data[off..off + len].to_vec()));
            off += len;
        }
        Some(Self {
            ret_code,
            param_num,
            params,
        })
    }

    pub fn encode(&self) -> Vec<u8> {
        let mut out = Vec::new();
        out.push(self.ret_code);
        out.extend_from_slice(&(self.params.len() as u16).to_le_bytes());
        for (key, val) in &self.params {
            out.extend_from_slice(&key.to_le_bytes());
            out.extend_from_slice(&(val.len() as u16).to_le_bytes());
            out.extend_from_slice(val);
        }
        out
    }
}

/// Encodes `0x0100` parameter set request payload: `key_num(u16) + rsvd(u16=0) + TLVs`.
pub fn encode_param_set(params: &[(u16, &[u8])]) -> Vec<u8> {
    let body_len: usize = params.iter().map(|(_, v)| 4 + v.len()).sum();
    let mut out = Vec::with_capacity(4 + body_len);
    out.extend_from_slice(&(params.len() as u16).to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    for &(key, val) in params {
        out.extend_from_slice(&key.to_le_bytes());
        out.extend_from_slice(&(val.len() as u16).to_le_bytes());
        out.extend_from_slice(val);
    }
    out
}

/// Decodes `0x0100` parameter set payload into `(key, value)` TLV slices.
pub fn decode_param_set(data: &[u8]) -> Option<Vec<(u16, &[u8])>> {
    if data.len() < 4 {
        return None;
    }
    let key_num = u16::from_le_bytes([data[0], data[1]]) as usize;
    let mut off = 4usize;
    let mut out = Vec::with_capacity(key_num);
    for _ in 0..key_num {
        if off + 4 > data.len() {
            return None;
        }
        let key = u16::from_le_bytes([data[off], data[off + 1]]);
        let len = u16::from_le_bytes([data[off + 2], data[off + 3]]) as usize;
        off += 4;
        if off + len > data.len() {
            return None;
        }
        out.push((key, &data[off..off + len]));
        off += len;
    }
    Some(out)
}

/// Encodes `0x0101` internal-info query payload: `key_num(u16) + rsvd(u16=0) + keys(u16...)`.
pub fn encode_query_keys(keys: &[u16]) -> Vec<u8> {
    let mut out = Vec::with_capacity(4 + keys.len() * 2);
    out.extend_from_slice(&(keys.len() as u16).to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    for &key in keys {
        out.extend_from_slice(&key.to_le_bytes());
    }
    out
}

/// Decodes `0x0101` query keys payload.
pub fn decode_query_keys(data: &[u8]) -> Option<Vec<u16>> {
    if data.len() < 4 {
        return None;
    }
    let key_num = u16::from_le_bytes([data[0], data[1]]) as usize;
    if data.len() < 4 + key_num * 2 {
        return None;
    }
    let mut out = Vec::with_capacity(key_num);
    for i in 0..key_num {
        let off = 4 + i * 2;
        out.push(u16::from_le_bytes([data[off], data[off + 1]]));
    }
    Some(out)
}

/// Encodes 8-byte `HostIpInfoValue`: `ip[4] + host_port(u16 LE) + lidar_port(u16 LE)`.
pub fn encode_host_ip_value(ip: Ipv4Addr, host_port: u16, lidar_port: u16) -> [u8; 8] {
    let mut out = [0u8; 8];
    out[0..4].copy_from_slice(&ip.octets());
    out[4..6].copy_from_slice(&host_port.to_le_bytes());
    out[6..8].copy_from_slice(&lidar_port.to_le_bytes());
    out
}

/// Decodes 8-byte `HostIpInfoValue`.
pub fn decode_host_ip_value(bytes: &[u8]) -> Option<(Ipv4Addr, u16, u16)> {
    if bytes.len() != 8 {
        return None;
    }
    let ip = Ipv4Addr::new(bytes[0], bytes[1], bytes[2], bytes[3]);
    let host_port = u16::from_le_bytes([bytes[4], bytes[5]]);
    let lidar_port = u16::from_le_bytes([bytes[6], bytes[7]]);
    Some((ip, host_port, lidar_port))
}

/// `LivoxLidarInstallAttitude` (24 bytes LE).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct InstallAttitude {
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
    pub x_mm: i32,
    pub y_mm: i32,
    pub z_mm: i32,
}

impl InstallAttitude {
    pub fn is_zero(&self) -> bool {
        self.roll_deg == 0.0
            && self.pitch_deg == 0.0
            && self.yaw_deg == 0.0
            && self.x_mm == 0
            && self.y_mm == 0
            && self.z_mm == 0
    }

    pub fn encode_le(&self) -> [u8; 24] {
        let mut out = [0u8; 24];
        out[0..4].copy_from_slice(&self.roll_deg.to_le_bytes());
        out[4..8].copy_from_slice(&self.pitch_deg.to_le_bytes());
        out[8..12].copy_from_slice(&self.yaw_deg.to_le_bytes());
        out[12..16].copy_from_slice(&self.x_mm.to_le_bytes());
        out[16..20].copy_from_slice(&self.y_mm.to_le_bytes());
        out[20..24].copy_from_slice(&self.z_mm.to_le_bytes());
        out
    }

    pub fn decode_le(bytes: &[u8]) -> Option<Self> {
        if bytes.len() != 24 {
            return None;
        }
        Some(Self {
            roll_deg: f32::from_le_bytes(bytes[0..4].try_into().unwrap()),
            pitch_deg: f32::from_le_bytes(bytes[4..8].try_into().unwrap()),
            yaw_deg: f32::from_le_bytes(bytes[8..12].try_into().unwrap()),
            x_mm: i32::from_le_bytes(bytes[12..16].try_into().unwrap()),
            y_mm: i32::from_le_bytes(bytes[16..20].try_into().unwrap()),
            z_mm: i32::from_le_bytes(bytes[20..24].try_into().unwrap()),
        })
    }
}

/// Builds the 3-key MID-360 / MID-360S host routing update (`0x0005`, `0x0006`, `0x0007`)
/// matching `BuildRequest::BuildUpdateMid360LidarCfgRequest`.
pub fn build_mid360_host_cfg_payload(
    dest_ip: Ipv4Addr,
    host_push_port: u16,
    lidar_push_port: u16,
    host_point_port: u16,
    lidar_point_port: u16,
    host_imu_port: u16,
    lidar_imu_port: u16,
) -> Vec<u8> {
    let state = encode_host_ip_value(dest_ip, host_push_port, lidar_push_port);
    let point = encode_host_ip_value(dest_ip, host_point_port, lidar_point_port);
    let imu = encode_host_ip_value(dest_ip, host_imu_port, lidar_imu_port);
    encode_param_set(&[
        (KEY_STATE_INFO_HOST_IP_CFG, &state),
        (KEY_POINT_DATA_HOST_IP_CFG, &point),
        (KEY_IMU_HOST_IP_CFG, &imu),
    ])
}

/// Builds the 2-key HAP host routing update (`0x0006`, `0x0007`).
pub fn build_hap_host_cfg_payload(
    dest_ip: Ipv4Addr,
    host_point_port: u16,
    lidar_point_port: u16,
    host_imu_port: u16,
    lidar_imu_port: u16,
) -> Vec<u8> {
    let point = encode_host_ip_value(dest_ip, host_point_port, lidar_point_port);
    let imu = encode_host_ip_value(dest_ip, host_imu_port, lidar_imu_port);
    encode_param_set(&[
        (KEY_POINT_DATA_HOST_IP_CFG, &point),
        (KEY_IMU_HOST_IP_CFG, &imu),
    ])
}

pub fn build_work_mode_payload(mode: u8) -> Vec<u8> {
    encode_param_set(&[(KEY_WORK_MODE, &[mode])])
}

pub fn build_imu_enable_payload(enable: bool) -> Vec<u8> {
    encode_param_set(&[(KEY_IMU_DATA_EN, &[u8::from(enable)])])
}

pub fn build_pcl_data_type_payload(data_type: u8) -> Vec<u8> {
    encode_param_set(&[(KEY_PCL_DATA_TYPE, &[data_type])])
}

pub fn build_pattern_mode_payload(pattern_mode: u8) -> Vec<u8> {
    encode_param_set(&[(KEY_PATTERN_MODE, &[pattern_mode])])
}

pub fn build_install_attitude_payload(attitude: &InstallAttitude) -> Vec<u8> {
    let encoded = attitude.encode_le();
    encode_param_set(&[(KEY_INSTALL_ATTITUDE, &encoded)])
}

/// Parsed 36-byte `LivoxLidarEthernetPacket` header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EthernetPacketHeader {
    pub version: u8,
    pub length: u16,
    pub time_interval: u16,
    pub dot_num: u16,
    pub udp_cnt: u16,
    pub frame_cnt: u8,
    pub data_type: u8,
    pub time_type: u8,
    pub crc32: u32,
    pub timestamp_ns: u64,
}

impl EthernetPacketHeader {
    pub fn decode(buf: &[u8]) -> Option<Self> {
        if buf.len() < ETH_HEADER_LEN {
            return None;
        }
        Some(Self {
            version: buf[0],
            length: u16::from_le_bytes([buf[1], buf[2]]),
            time_interval: u16::from_le_bytes([buf[3], buf[4]]),
            dot_num: u16::from_le_bytes([buf[5], buf[6]]),
            udp_cnt: u16::from_le_bytes([buf[7], buf[8]]),
            frame_cnt: buf[9],
            data_type: buf[10],
            time_type: buf[11],
            crc32: u32::from_le_bytes(buf[24..28].try_into().unwrap()),
            timestamp_ns: u64::from_le_bytes(buf[28..36].try_into().unwrap()),
        })
    }

    pub fn encode(&self) -> [u8; ETH_HEADER_LEN] {
        let mut out = [0u8; ETH_HEADER_LEN];
        out[0] = self.version;
        out[1..3].copy_from_slice(&self.length.to_le_bytes());
        out[3..5].copy_from_slice(&self.time_interval.to_le_bytes());
        out[5..7].copy_from_slice(&self.dot_num.to_le_bytes());
        out[7..9].copy_from_slice(&self.udp_cnt.to_le_bytes());
        out[9] = self.frame_cnt;
        out[10] = self.data_type;
        out[11] = self.time_type;
        out[24..28].copy_from_slice(&self.crc32.to_le_bytes());
        out[28..36].copy_from_slice(&self.timestamp_ns.to_le_bytes());
        out
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum ParsedDataPacket {
    Imu {
        header: EthernetPacketHeader,
        sample: ImuSample,
    },
    Points {
        header: EthernetPacketHeader,
        points: Vec<LidarPoint>,
    },
}

/// Zero-allocation borrowed view returned by [`parse_ethernet_packet_into`].
#[derive(Debug, PartialEq)]
pub enum ParsedDataRef<'a> {
    Imu {
        header: EthernetPacketHeader,
        sample: ImuSample,
    },
    Points {
        header: EthernetPacketHeader,
        points: &'a [LidarPoint],
    },
}

/// Decodes a Livox SDK2 Ethernet data packet reusing `scratch` (zero heap allocations per UDP packet).
pub fn parse_ethernet_packet_into<'a>(
    dev_type: u8,
    buf: &[u8],
    scratch: &'a mut Vec<LidarPoint>,
) -> Option<ParsedDataRef<'a>> {
    let header = EthernetPacketHeader::decode(buf)?;
    let payload = &buf[ETH_HEADER_LEN..];
    match header.data_type {
        DATA_TYPE_IMU => {
            if payload.len() < IMU_RAW_POINT_BYTES {
                return None;
            }
            let sample = ImuSample::decode_le(payload)?;
            Some(ParsedDataRef::Imu { header, sample })
        }
        DATA_TYPE_CARTESIAN_HIGH => {
            scratch.clear();
            let count = header.dot_num as usize;
            if count == 0 {
                return Some(ParsedDataRef::Points {
                    header,
                    points: scratch.as_slice(),
                });
            }
            let needed = count.checked_mul(CARTESIAN_HIGH_POINT_BYTES)?;
            if payload.len() < needed {
                return None;
            }
            let line_count = line_count_for_device(dev_type);
            // `header.time_interval` is `u16`, so `(count - 1) * interval_ns <= 6_553_500 << u32::MAX`.
            let interval_ns = ((header.time_interval as u32) * 100) / (count as u32);
            scratch.reserve(count);
            let slice = &payload[..needed];
            match line_count {
                LINE_COUNT_MID360 => {
                    let n4 = count / 4;
                    let mut off_ns = 0u32;
                    let step4 = interval_ns.wrapping_mul(4);
                    // Unroll 4 points (56B) so `x/y/z * 0.001` vectorizes cleanly and `line` is constant 0..3.
                    for blk in slice[..n4 * 56].chunks_exact(56) {
                        let p0 = LidarPoint {
                            x: i32::from_le_bytes([blk[0], blk[1], blk[2], blk[3]]) as f32 * 0.001,
                            y: i32::from_le_bytes([blk[4], blk[5], blk[6], blk[7]]) as f32 * 0.001,
                            z: i32::from_le_bytes([blk[8], blk[9], blk[10], blk[11]]) as f32 * 0.001,
                            intensity: blk[12] as f32,
                            offset_time_ns: off_ns,
                            tag: blk[13],
                            line: 0,
                            flags: 0,
                        };
                        let p1 = LidarPoint {
                            x: i32::from_le_bytes([blk[14], blk[15], blk[16], blk[17]]) as f32 * 0.001,
                            y: i32::from_le_bytes([blk[18], blk[19], blk[20], blk[21]]) as f32 * 0.001,
                            z: i32::from_le_bytes([blk[22], blk[23], blk[24], blk[25]]) as f32 * 0.001,
                            intensity: blk[26] as f32,
                            offset_time_ns: off_ns.wrapping_add(interval_ns),
                            tag: blk[27],
                            line: 1,
                            flags: 0,
                        };
                        let p2 = LidarPoint {
                            x: i32::from_le_bytes([blk[28], blk[29], blk[30], blk[31]]) as f32 * 0.001,
                            y: i32::from_le_bytes([blk[32], blk[33], blk[34], blk[35]]) as f32 * 0.001,
                            z: i32::from_le_bytes([blk[36], blk[37], blk[38], blk[39]]) as f32 * 0.001,
                            intensity: blk[40] as f32,
                            offset_time_ns: off_ns.wrapping_add(interval_ns.wrapping_mul(2)),
                            tag: blk[41],
                            line: 2,
                            flags: 0,
                        };
                        let p3 = LidarPoint {
                            x: i32::from_le_bytes([blk[42], blk[43], blk[44], blk[45]]) as f32 * 0.001,
                            y: i32::from_le_bytes([blk[46], blk[47], blk[48], blk[49]]) as f32 * 0.001,
                            z: i32::from_le_bytes([blk[50], blk[51], blk[52], blk[53]]) as f32 * 0.001,
                            intensity: blk[54] as f32,
                            offset_time_ns: off_ns.wrapping_add(interval_ns.wrapping_mul(3)),
                            tag: blk[55],
                            line: 3,
                            flags: 0,
                        };
                        scratch.extend_from_slice(&[p0, p1, p2, p3]);
                        off_ns = off_ns.wrapping_add(step4);
                    }
                    let mut line = 0u8;
                    for chunk in slice[n4 * 56..].chunks_exact(CARTESIAN_HIGH_POINT_BYTES) {
                        scratch.push(LidarPoint {
                            x: i32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]) as f32 * 0.001,
                            y: i32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]]) as f32 * 0.001,
                            z: i32::from_le_bytes([chunk[8], chunk[9], chunk[10], chunk[11]]) as f32 * 0.001,
                            intensity: chunk[12] as f32,
                            offset_time_ns: off_ns,
                            tag: chunk[13],
                            line,
                            flags: 0,
                        });
                        off_ns = off_ns.wrapping_add(interval_ns);
                        line += 1;
                    }
                }
                _ => {
                    let mut off_ns = 0u32;
                    let mut line = 0u8;
                    scratch.extend(slice.chunks_exact(CARTESIAN_HIGH_POINT_BYTES).map(|chunk| {
                        let pt = LidarPoint {
                            x: i32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]) as f32 * 0.001,
                            y: i32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]]) as f32 * 0.001,
                            z: i32::from_le_bytes([chunk[8], chunk[9], chunk[10], chunk[11]]) as f32 * 0.001,
                            intensity: chunk[12] as f32,
                            offset_time_ns: off_ns,
                            tag: chunk[13],
                            line,
                            flags: 0,
                        };
                        off_ns = off_ns.wrapping_add(interval_ns);
                        line += 1;
                        if line == line_count {
                            line = 0;
                        }
                        pt
                    }));
                }
            }
            Some(ParsedDataRef::Points {
                header,
                points: scratch.as_slice(),
            })
        }
        DATA_TYPE_CARTESIAN_LOW => {
            scratch.clear();
            let count = header.dot_num as usize;
            if count == 0 {
                return Some(ParsedDataRef::Points {
                    header,
                    points: scratch.as_slice(),
                });
            }
            let needed = count.checked_mul(CARTESIAN_LOW_POINT_BYTES)?;
            if payload.len() < needed {
                return None;
            }
            let line_count = line_count_for_device(dev_type);
            let interval_ns = ((header.time_interval as u32) * 100) / (count as u32);
            let mut off_ns = 0u32;
            let mut line = 0u8;
            scratch.reserve(count);
            scratch.extend(payload[..needed].chunks_exact(CARTESIAN_LOW_POINT_BYTES).map(|chunk| {
                let x = i16::from_le_bytes([chunk[0], chunk[1]]);
                let y = i16::from_le_bytes([chunk[2], chunk[3]]);
                let z = i16::from_le_bytes([chunk[4], chunk[5]]);
                let pt = LidarPoint {
                    x: x as f32 * 0.01,
                    y: y as f32 * 0.01,
                    z: z as f32 * 0.01,
                    intensity: chunk[6] as f32,
                    offset_time_ns: off_ns,
                    tag: chunk[7],
                    line,
                    flags: 0,
                };
                off_ns = off_ns.wrapping_add(interval_ns);
                line += 1;
                if line == line_count {
                    line = 0;
                }
                pt
            }));
            Some(ParsedDataRef::Points {
                header,
                points: scratch.as_slice(),
            })
        }
        DATA_TYPE_SPHERICAL => {
            scratch.clear();
            let count = header.dot_num as usize;
            if count == 0 {
                return Some(ParsedDataRef::Points {
                    header,
                    points: scratch.as_slice(),
                });
            }
            let needed = count.checked_mul(SPHERICAL_POINT_BYTES)?;
            if payload.len() < needed {
                return None;
            }
            let line_count = line_count_for_device(dev_type);
            let interval_ns = ((header.time_interval as u32) * 100) / (count as u32);
            let lut = spherical_sin_cos_lut();
            let mut off_ns = 0u32;
            let mut line = 0u8;
            scratch.reserve(count);
            scratch.extend(payload[..needed].chunks_exact(SPHERICAL_POINT_BYTES).map(|chunk| {
                let depth = u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
                let theta_centideg = u16::from_le_bytes([chunk[4], chunk[5]]);
                let phi_centideg = u16::from_le_bytes([chunk[6], chunk[7]]);
                let radius = depth as f32 * 0.001;
                let (sin_theta, cos_theta) = spherical_sin_cos(theta_centideg, lut);
                let (sin_phi, cos_phi) = spherical_sin_cos(phi_centideg, lut);
                let r_sin = radius * sin_theta;
                let pt = LidarPoint {
                    x: r_sin * cos_phi,
                    y: r_sin * sin_phi,
                    z: radius * cos_theta,
                    intensity: chunk[8] as f32,
                    offset_time_ns: off_ns,
                    tag: chunk[9],
                    line,
                    flags: 0,
                };
                off_ns = off_ns.wrapping_add(interval_ns);
                line += 1;
                if line == line_count {
                    line = 0;
                }
                pt
            }));
            Some(ParsedDataRef::Points {
                header,
                points: scratch.as_slice(),
            })
        }
        _ => None,
    }
}

/// Decodes a Livox SDK2 Ethernet data packet (IMU or CartesianHigh/Low/Spherical points).
pub fn parse_ethernet_packet(dev_type: u8, buf: &[u8]) -> Option<ParsedDataPacket> {
    let mut points = Vec::new();
    match parse_ethernet_packet_into(dev_type, buf, &mut points)? {
        ParsedDataRef::Imu { header, sample } => Some(ParsedDataPacket::Imu { header, sample }),
        ParsedDataRef::Points { header, .. } => Some(ParsedDataPacket::Points { header, points }),
    }
}

/// Encodes a Livox SDK2 Ethernet packet (36-byte header + raw payload).
pub fn encode_ethernet_packet(mut header: EthernetPacketHeader, payload: &[u8]) -> Vec<u8> {
    header.length = (ETH_HEADER_LEN + payload.len()) as u16;
    let mut out = Vec::with_capacity(ETH_HEADER_LEN + payload.len());
    out.extend_from_slice(&header.encode());
    out.extend_from_slice(payload);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cmd_frame_encode_decode_roundtrip_and_crc_checks() {
        let payload = build_mid360_host_cfg_payload(
            Ipv4Addr::new(192, 168, 1, 5),
            56201,
            56200,
            56301,
            56300,
            56401,
            56400,
        );
        let frame = CmdFrame {
            version: SDK_VERSION,
            seq_num: 0x1_0042, // masked to 0x0042 like SdkProtocol::Pack
            cmd_id: CMD_ID_WORK_MODE_CONTROL,
            cmd_type: CMD_TYPE_CMD,
            sender_type: SENDER_HOST,
            data: payload.clone(),
        };
        let wire = encode_cmd_frame(&frame);
        assert_eq!(wire.len(), CMD_HEADER_LEN + payload.len());
        assert_eq!(wire[0], SDK_SOF);
        assert_eq!(u16::from_le_bytes([wire[2], wire[3]]) as usize, wire.len());

        let decoded = decode_cmd_frame(&wire).expect("valid frame must decode");
        assert_eq!(decoded.seq_num, 0x0042);
        assert_eq!(decoded.cmd_id, CMD_ID_WORK_MODE_CONTROL);
        assert_eq!(decoded.data, payload);

        let tlvs = decode_param_set(&decoded.data).expect("valid TLV set");
        assert_eq!(tlvs.len(), 3);
        assert_eq!(tlvs[0].0, KEY_STATE_INFO_HOST_IP_CFG);
        assert_eq!(
            decode_host_ip_value(tlvs[0].1),
            Some((Ipv4Addr::new(192, 168, 1, 5), 56201, 56200))
        );
        assert_eq!(tlvs[1].0, KEY_POINT_DATA_HOST_IP_CFG);
        assert_eq!(
            decode_host_ip_value(tlvs[1].1),
            Some((Ipv4Addr::new(192, 168, 1, 5), 56301, 56300))
        );
        assert_eq!(tlvs[2].0, KEY_IMU_HOST_IP_CFG);
        assert_eq!(
            decode_host_ip_value(tlvs[2].1),
            Some((Ipv4Addr::new(192, 168, 1, 5), 56401, 56400))
        );

        // Corrupt header byte -> CRC16 mismatch rejected.
        let mut bad_hdr = wire.clone();
        bad_hdr[8] ^= 0xFF;
        assert!(decode_cmd_frame(&bad_hdr).is_none());

        // Corrupt payload byte -> CRC32 mismatch rejected.
        let mut bad_body = wire.clone();
        bad_body[CMD_HEADER_LEN] ^= 0x01;
        assert!(decode_cmd_frame(&bad_body).is_none());
    }

    #[test]
    fn empty_search_frame_has_zero_crc32() {
        let frame = CmdFrame {
            version: SDK_VERSION,
            seq_num: 7,
            cmd_id: CMD_ID_LIDAR_SEARCH,
            cmd_type: CMD_TYPE_CMD,
            sender_type: SENDER_HOST,
            data: Vec::new(),
        };
        let wire = encode_cmd_frame(&frame);
        assert_eq!(wire.len(), CMD_HEADER_LEN);
        assert_eq!(&wire[20..24], &[0, 0, 0, 0]);
        assert_eq!(decode_cmd_frame(&wire).unwrap(), frame);
    }

    #[test]
    fn tlv_builders_match_sdk2_wire_layout() {
        let wm_buf = build_work_mode_payload(WORK_MODE_NORMAL);
        assert_eq!(decode_param_set(&wm_buf).unwrap(), vec![(KEY_WORK_MODE, &[0x01u8][..])]);

        let imu_buf = build_imu_enable_payload(true);
        assert_eq!(decode_param_set(&imu_buf).unwrap(), vec![(KEY_IMU_DATA_EN, &[0x01u8][..])]);

        let pcl_buf = build_pcl_data_type_payload(DATA_TYPE_CARTESIAN_HIGH);
        assert_eq!(
            decode_param_set(&pcl_buf).unwrap(),
            vec![(KEY_PCL_DATA_TYPE, &[0x01u8][..])]
        );

        let pat_buf = build_pattern_mode_payload(0);
        assert_eq!(decode_param_set(&pat_buf).unwrap(), vec![(KEY_PATTERN_MODE, &[0x00u8][..])]);

        let att = InstallAttitude {
            roll_deg: 1.5,
            pitch_deg: -35.0,
            yaw_deg: 180.0,
            x_mm: 240,
            y_mm: 0,
            z_mm: 203,
        };
        let att_buf = build_install_attitude_payload(&att);
        let att_tlvs = decode_param_set(&att_buf).unwrap();
        assert_eq!(att_tlvs.len(), 1);
        assert_eq!(att_tlvs[0].0, KEY_INSTALL_ATTITUDE);
        assert_eq!(InstallAttitude::decode_le(att_tlvs[0].1), Some(att));
    }

    #[test]
    fn ethernet_packet_parsers_cover_all_four_data_types_and_line_counts() {
        // 1. CartesianHigh (Mid360s -> 4 lines)
        let mut high_payload = Vec::new();
        for i in 0..5i32 {
            high_payload.extend_from_slice(&(1000 * (i + 1)).to_le_bytes());
            high_payload.extend_from_slice(&(-500 * i).to_le_bytes());
            high_payload.extend_from_slice(&(250 * i).to_le_bytes());
            high_payload.push(40 + i as u8);
            high_payload.push(0x10);
        }
        let high_pkt = encode_ethernet_packet(
            EthernetPacketHeader {
                version: 0,
                length: 0,
                time_interval: 50, // 50 * 100ns = 5000ns -> 1000ns per point
                dot_num: 5,
                udp_cnt: 1,
                frame_cnt: 0,
                data_type: DATA_TYPE_CARTESIAN_HIGH,
                time_type: TIME_TYPE_PTP,
                crc32: 0,
                timestamp_ns: 1_720_000_000_000_000_000,
            },
            &high_payload,
        );
        match parse_ethernet_packet(DEV_TYPE_MID360S, &high_pkt).unwrap() {
            ParsedDataPacket::Points { header, points } => {
                assert_eq!(header.time_type, TIME_TYPE_PTP);
                assert_eq!(points.len(), 5);
                assert!((points[0].x - 1.0).abs() < 1e-6);
                assert!((points[1].y - (-0.5)).abs() < 1e-6);
                assert!((points[2].z - 0.5).abs() < 1e-6);
                assert_eq!(points[2].offset_time_ns, 2000);
                assert_eq!(points[0].line, 0);
                assert_eq!(points[3].line, 3);
                assert_eq!(points[4].line, 0); // 4-line wrap for Mid360s
            }
            _ => panic!("expected Points"),
        }

        // 2. CartesianLow (HAP -> 6 lines)
        let mut low_payload = Vec::new();
        for i in 0..7i16 {
            low_payload.extend_from_slice(&(150i16 + i).to_le_bytes());
            low_payload.extend_from_slice(&(-200i16).to_le_bytes());
            low_payload.extend_from_slice(&(50i16).to_le_bytes());
            low_payload.push(88);
            low_payload.push(2);
        }
        let low_pkt = encode_ethernet_packet(
            EthernetPacketHeader {
                version: 0,
                length: 0,
                time_interval: 70,
                dot_num: 7,
                udp_cnt: 2,
                frame_cnt: 0,
                data_type: DATA_TYPE_CARTESIAN_LOW,
                time_type: TIME_TYPE_NO_SYNC,
                crc32: 0,
                timestamp_ns: 42,
            },
            &low_payload,
        );
        match parse_ethernet_packet(DEV_TYPE_HAP, &low_pkt).unwrap() {
            ParsedDataPacket::Points { points, .. } => {
                assert_eq!(points.len(), 7);
                assert!((points[0].x - 1.5).abs() < 1e-6);
                assert!((points[0].y - (-2.0)).abs() < 1e-6);
                assert!((points[0].z - 0.5).abs() < 1e-6);
                assert_eq!(points[5].line, 5);
                assert_eq!(points[6].line, 0); // 6-line wrap for HAP
            }
            _ => panic!("expected Points"),
        }

        // 3. Spherical (depth=2000mm, theta=90.00deg, phi=90.00deg -> x~0, y=2.0, z~0)
        let mut sph_payload = Vec::new();
        sph_payload.extend_from_slice(&2000u32.to_le_bytes());
        sph_payload.extend_from_slice(&9000u16.to_le_bytes());
        sph_payload.extend_from_slice(&9000u16.to_le_bytes());
        sph_payload.push(99);
        sph_payload.push(4);
        let sph_pkt = encode_ethernet_packet(
            EthernetPacketHeader {
                version: 0,
                length: 0,
                time_interval: 10,
                dot_num: 1,
                udp_cnt: 3,
                frame_cnt: 0,
                data_type: DATA_TYPE_SPHERICAL,
                time_type: TIME_TYPE_GPS,
                crc32: 0,
                timestamp_ns: 999,
            },
            &sph_payload,
        );
        match parse_ethernet_packet(DEV_TYPE_MID360, &sph_pkt).unwrap() {
            ParsedDataPacket::Points { points, .. } => {
                assert_eq!(points.len(), 1);
                assert!(points[0].x.abs() < 1e-5);
                assert!((points[0].y - 2.0).abs() < 1e-5);
                assert!(points[0].z.abs() < 1e-5);
                assert_eq!(points[0].intensity, 99.0);
                assert_eq!(points[0].tag, 4);
            }
            _ => panic!("expected Points"),
        }

        // 4. IMU
        let imu_in = ImuSample {
            gyro_x: 0.1,
            gyro_y: -0.2,
            gyro_z: 0.3,
            acc_x: 0.01,
            acc_y: -0.02,
            acc_z: 1.0,
        };
        let imu_pkt = encode_ethernet_packet(
            EthernetPacketHeader {
                version: 0,
                length: 0,
                time_interval: 0,
                dot_num: 1,
                udp_cnt: 4,
                frame_cnt: 0,
                data_type: DATA_TYPE_IMU,
                time_type: TIME_TYPE_PTP,
                crc32: 0,
                timestamp_ns: 123456,
            },
            &imu_in.encode_le(),
        );
        match parse_ethernet_packet(DEV_TYPE_MID360, &imu_pkt).unwrap() {
            ParsedDataPacket::Imu { header, sample } => {
                assert_eq!(header.timestamp_ns, 123456);
                assert_eq!(sample, imu_in);
            }
            _ => panic!("expected Imu"),
        }

        // Truncated packet is rejected safely.
        assert!(parse_ethernet_packet(DEV_TYPE_MID360, &high_pkt[..40]).is_none());
    }

    #[test]
    #[ignore]
    fn bench_lane2_livox() {
        use std::hint::black_box;
        use std::time::Instant;

        let dot_num = 96usize;
        let mut payload = Vec::with_capacity(dot_num * CARTESIAN_HIGH_POINT_BYTES);
        for i in 0..dot_num {
            payload.extend_from_slice(&((i as i32 * 50 + 1000).to_le_bytes()));
            payload.extend_from_slice(&((i as i32 * -30).to_le_bytes()));
            payload.extend_from_slice(&((i as i32 * 10 + 500).to_le_bytes()));
            payload.push((i & 0xff) as u8);
            payload.push(0);
        }
        let pkt = encode_ethernet_packet(
            EthernetPacketHeader {
                version: 0,
                length: 0,
                time_interval: 5000,
                dot_num: dot_num as u16,
                udp_cnt: 1,
                frame_cnt: 0,
                data_type: DATA_TYPE_CARTESIAN_HIGH,
                time_type: TIME_TYPE_PTP,
                crc32: 0,
                timestamp_ns: 1_000_000_000,
            },
            &payload,
        );
        // 2,000 packets = 192,000 points (~1 s of MID-360 traffic) via zero-alloc scratch reuse.
        let mut scratch = Vec::with_capacity(dot_num);
        let t0 = Instant::now();
        for _ in 0..20 {
            let mut total_pts = 0usize;
            for _ in 0..2_000 {
                if let Some(ParsedDataRef::Points { points, .. }) =
                    parse_ethernet_packet_into(DEV_TYPE_MID360, &pkt, &mut scratch)
                {
                    total_pts += points.len();
                }
            }
            black_box(total_pts);
        }
        let batch_ms = t0.elapsed().as_secs_f64() * 1e3 / 20.0;
        println!("[LANE2_BENCH livox_lidar] parse_2000pkt_192k_pts={batch_ms:.3}ms");
    }
}
