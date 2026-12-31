#![forbid(unsafe_code)]

//! Standard fusion-ready map capture artifacts for SaveMap:
//! - `calibration.json` (`lingtu.map.calibration.v1`)
//! - `trajectory_tum.txt` (standard TUM `# timestamp tx ty tz qx qy qz qw`)
//! - `gnss.csv` + RFC 7946 `trajectory.geojson` (WGS-84 outdoor GPS)
//! - `depth/{kf_id:06}.png` (lossless 16-bit grayscale PNG) + `depth/index.csv`
//!   with motion/rate keyframe gating and post-PGO timestamp SLERP re-alignment.

use std::collections::{BTreeSet, HashMap, VecDeque};
use std::fs::{self, File, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use lingtu_map_core_rs::map_audit::SceneType;
use lingtu_map_opt_core::cloud_io::{read_poses, Keyframe};
use lingtu_zenoh_bus::generated::messages as msg;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use crate::store::{hard_link_or_copy_file, write_text_atomic};

pub const CALIBRATION_FILENAME: &str = "calibration.json";
pub const CALIBRATION_SCHEMA_VERSION: &str = "lingtu.map.calibration.v1";
pub const TRAJECTORY_TUM_FILENAME: &str = "trajectory_tum.txt";
pub const GNSS_CSV_FILENAME: &str = "gnss.csv";
pub const TRAJECTORY_GEOJSON_FILENAME: &str = "trajectory.geojson";
pub const GEOREF_FILENAME: &str = "georef.json";
pub const GNSS_PRIORS_FILENAME: &str = "gnss_priors.txt";
pub const DEPTH_DIRNAME: &str = "depth";
pub const DEPTH_INDEX_FILENAME: &str = "index.csv";
pub const DEPTH_INDEX_HEADER: &str =
    "kf_id,timestamp_s,depth_file,tx,ty,tz,qx,qy,qz,qw,valid_ratio";
pub const GNSS_CSV_HEADER_BASE: &str =
    "timestamp_s,lat_deg,lon_deg,alt_m,fix_type,num_sat,num_sat_used,hdop,rtcm_age_s,cov_xx,cov_yy,cov_zz";
pub const GNSS_CSV_HEADER_WITH_HEADING: &str =
    "timestamp_s,lat_deg,lon_deg,alt_m,fix_type,num_sat,num_sat_used,hdop,rtcm_age_s,cov_xx,cov_yy,cov_zz,yaw_enu_rad,yaw_std_rad";

pub const MAX_GNSS_SAMPLES: usize = 36_000;
pub const MAX_DEPTH_KEYFRAMES: usize = 2_000;
pub const DEPTH_KF_MIN_DIST_M: f64 = 0.40;
pub const DEPTH_KF_MIN_ROT_RAD: f64 = 15.0 * std::f64::consts::PI / 180.0;
pub const DEPTH_KF_MIN_INTERVAL_S: f64 = 0.50;
const POSE_RING_CAPACITY: usize = 256;
const MAX_POSE_MATCH_DT_S: f64 = 0.50;
const MAX_PGO_EXTRAPOLATION_S: f64 = 2.0;

// ============================================================================
// Pure-Rust Lossless 16-bit Grayscale PNG Encoder (Zero Dependencies)
// ============================================================================

const PNG_SIGNATURE: [u8; 8] = [137, 80, 78, 71, 13, 10, 26, 10];
const ZLIB_MAX_STORED_BLOCK: usize = 65_535;

const fn make_crc32_table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut i = 0usize;
    while i < 256 {
        let mut c = i as u32;
        let mut k = 0usize;
        while k < 8 {
            if (c & 1) != 0 {
                c = 0xEDB8_8320 ^ (c >> 1);
            } else {
                c >>= 1;
            }
            k += 1;
        }
        table[i] = c;
        i += 1;
    }
    table
}

const CRC32_TABLE: [u32; 256] = make_crc32_table();

fn crc32_chunk(chunk_type: &[u8; 4], data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &b in chunk_type.iter().chain(data.iter()) {
        let idx = ((crc ^ u32::from(b)) & 0xFF) as usize;
        crc = CRC32_TABLE[idx] ^ (crc >> 8);
    }
    !crc
}

fn adler32(data: &[u8]) -> u32 {
    const MOD_ADLER: u32 = 65_521;
    let mut s1: u32 = 1;
    let mut s2: u32 = 0;
    for chunk in data.chunks(5552) {
        for &b in chunk {
            s1 += u32::from(b);
            s2 += s1;
        }
        s1 %= MOD_ADLER;
        s2 %= MOD_ADLER;
    }
    (s2 << 16) | s1
}

fn append_png_chunk(out: &mut Vec<u8>, chunk_type: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(chunk_type);
    out.extend_from_slice(data);
    out.extend_from_slice(&crc32_chunk(chunk_type, data).to_be_bytes());
}

/// Encodes a 16-bit single-channel depth image into a valid lossless PNG
/// (color type 0 grayscale, bit depth 16, big-endian samples, RFC 1950/1951 stored-zlib).
pub fn try_encode_gray16_png(
    width: u32,
    height: u32,
    pixels_u16: &[u16],
) -> Result<Vec<u8>, String> {
    if width == 0 || height == 0 {
        return Err("PNG dimensions must be positive".into());
    }
    let expected = (width as usize)
        .checked_mul(height as usize)
        .ok_or_else(|| "PNG pixel count overflow".to_owned())?;
    if pixels_u16.len() != expected {
        return Err(format!(
            "PNG pixel buffer length mismatch: expected {expected}, got {}",
            pixels_u16.len()
        ));
    }

    let row_bytes = (width as usize)
        .checked_mul(2)
        .and_then(|v| v.checked_add(1))
        .ok_or_else(|| "PNG scanline length overflow".to_owned())?;
    let raw_len = row_bytes
        .checked_mul(height as usize)
        .ok_or_else(|| "PNG raw image size overflow".to_owned())?;

    let mut raw = Vec::with_capacity(raw_len);
    for row in pixels_u16.chunks_exact(width as usize) {
        raw.push(0u8); // PNG filter type 0 (None)
        for &px in row {
            raw.extend_from_slice(&px.to_be_bytes());
        }
    }

    // Wrap raw scanlines in a valid RFC 1950 zlib stream using RFC 1951 stored blocks.
    let block_count = raw.len().div_ceil(ZLIB_MAX_STORED_BLOCK).max(1);
    let mut zlib = Vec::with_capacity(2 + raw.len() + block_count * 5 + 4);
    zlib.push(0x78); // CM=8 (deflate), CINFO=7 (32K window)
    zlib.push(0x01); // FCHECK makes (0x7801 % 31 == 0), FDICT=0, FLEVEL=0

    let mut offset = 0usize;
    loop {
        let remaining = raw.len() - offset;
        let take = remaining.min(ZLIB_MAX_STORED_BLOCK);
        let is_final = offset + take == raw.len();
        zlib.push(if is_final { 0x01 } else { 0x00 });
        let len_u16 = take as u16;
        zlib.extend_from_slice(&len_u16.to_le_bytes());
        zlib.extend_from_slice(&(!len_u16).to_le_bytes());
        zlib.extend_from_slice(&raw[offset..offset + take]);
        offset += take;
        if is_final {
            break;
        }
    }
    zlib.extend_from_slice(&adler32(&raw).to_be_bytes());

    let mut png = Vec::with_capacity(8 + 25 + 12 + zlib.len() + 12);
    png.extend_from_slice(&PNG_SIGNATURE);

    let mut ihdr = [0u8; 13];
    ihdr[0..4].copy_from_slice(&width.to_be_bytes());
    ihdr[4..8].copy_from_slice(&height.to_be_bytes());
    ihdr[8] = 16; // bit depth 16
    ihdr[9] = 0; // color type 0: grayscale
    ihdr[10] = 0; // compression method: deflate
    ihdr[11] = 0; // filter method: adaptive
    ihdr[12] = 0; // interlace method: none
    append_png_chunk(&mut png, b"IHDR", &ihdr);
    append_png_chunk(&mut png, b"IDAT", &zlib);
    append_png_chunk(&mut png, b"IEND", &[]);
    Ok(png)
}

/// Convenience wrapper for encoding validated 16-bit depth pixels into a lossless PNG buffer.
pub fn encode_gray16_png(width: u32, height: u32, pixels_u16: &[u16]) -> Vec<u8> {
    try_encode_gray16_png(width, height, pixels_u16)
        .expect("encode_gray16_png requires positive dimensions matching pixels_u16 length")
}

/// Decodes a `16UC1`/`mono16` (or `32FC1` meter) depth `msg::Image` into `u16` millimeters
/// and returns `(width, height, pixels_u16, valid_ratio)`.
pub fn decode_depth_image_u16(img: &msg::Image) -> Option<(u32, u32, Vec<u16>, f64)> {
    if img.width == 0 || img.height == 0 {
        return None;
    }
    let w = img.width as usize;
    let h = img.height as usize;
    let total = w.checked_mul(h)?;
    if total == 0 || total > 16_777_216 {
        return None;
    }
    let enc = img.encoding.trim().to_ascii_lowercase();
    let mut pixels = Vec::with_capacity(total);
    let mut valid = 0usize;

    if enc.is_empty() || enc == "16uc1" || enc == "mono16" || enc == "type_16uc1" {
        let min_row = w.checked_mul(2)?;
        let step = if img.step == 0 {
            min_row
        } else {
            img.step as usize
        };
        if step < min_row || img.data.len() < step.checked_mul(h)? {
            return None;
        }
        for row in 0..h {
            let row_slice = &img.data[row * step..row * step + min_row];
            for px in row_slice.chunks_exact(2) {
                let val = if img.is_bigendian {
                    u16::from_be_bytes([px[0], px[1]])
                } else {
                    u16::from_le_bytes([px[0], px[1]])
                };
                if val > 0 {
                    valid += 1;
                }
                pixels.push(val);
            }
        }
    } else if enc == "32fc1" || enc == "type_32fc1" {
        let min_row = w.checked_mul(4)?;
        let step = if img.step == 0 {
            min_row
        } else {
            img.step as usize
        };
        if step < min_row || img.data.len() < step.checked_mul(h)? {
            return None;
        }
        for row in 0..h {
            let row_slice = &img.data[row * step..row * step + min_row];
            for px in row_slice.chunks_exact(4) {
                let raw = if img.is_bigendian {
                    f32::from_be_bytes([px[0], px[1], px[2], px[3]])
                } else {
                    f32::from_le_bytes([px[0], px[1], px[2], px[3]])
                };
                let val = if raw.is_finite() && raw > 0.0 {
                    (raw * 1000.0).round().clamp(1.0, f32::from(u16::MAX)) as u16
                } else {
                    0u16
                };
                if val > 0 {
                    valid += 1;
                }
                pixels.push(val);
            }
        }
    } else {
        return None;
    }

    let valid_ratio = valid as f64 / total as f64;
    Some((img.width, img.height, pixels, valid_ratio))
}

// ============================================================================
// Sensor Calibration Snapshot (`calibration.json`)
// ============================================================================

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PoseExtrinsic {
    pub xyz_m: [f64; 3],
    pub rpy_rad: [f64; 3],
}

impl Default for PoseExtrinsic {
    fn default() -> Self {
        Self {
            xyz_m: [0.0, 0.0, 0.0],
            rpy_rad: [0.0, 0.0, 0.0],
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CameraIntrinsics {
    pub width: u32,
    pub height: u32,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub depth_scale_m: f64,
    pub distortion_model: String,
    pub distortion: [f64; 5],
    pub source: String,
}

impl Default for CameraIntrinsics {
    fn default() -> Self {
        Self {
            width: 640,
            height: 480,
            fx: 615.0,
            fy: 615.0,
            cx: 320.0,
            cy: 240.0,
            depth_scale_m: 0.001,
            distortion_model: "plumb_bob".into(),
            distortion: [0.0; 5],
            source: "default".into(),
        }
    }
}

impl CameraIntrinsics {
    pub fn from_camera_info(info: &msg::CameraInfo) -> Option<Self> {
        let fx = info.k[0];
        let fy = info.k[4];
        let cx = info.k[2];
        let cy = info.k[5];
        if info.width == 0
            || info.height == 0
            || !fx.is_finite()
            || !fy.is_finite()
            || fx <= 0.0
            || fy <= 0.0
            || !cx.is_finite()
            || !cy.is_finite()
        {
            return None;
        }
        let depth_scale_m = if info.depth_scale.is_finite() && info.depth_scale > 0.0 {
            info.depth_scale
        } else {
            0.001
        };
        let mut distortion = [0.0_f64; 5];
        for (slot, &v) in distortion.iter_mut().zip(info.d.iter()) {
            if v.is_finite() {
                *slot = v;
            }
        }
        let distortion_model = if info.distortion_model.trim().is_empty() {
            "plumb_bob".into()
        } else {
            info.distortion_model.trim().to_owned()
        };
        Some(Self {
            width: info.width,
            height: info.height,
            fx,
            fy,
            cx,
            cy,
            depth_scale_m,
            distortion_model,
            distortion,
            source: "camera_info".into(),
        })
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CalibrationSnapshot {
    pub schema_version: String,
    pub scene_type: String,
    pub robot_id: String,
    pub lidar_extrinsic_body: PoseExtrinsic,
    pub camera_extrinsic_body: PoseExtrinsic,
    pub camera_intrinsics: CameraIntrinsics,
    pub gnss_antenna_offset_body_m: [f64; 3],
}

fn env_str_first(get_env: &impl Fn(&str) -> Option<String>, keys: &[&str]) -> Option<String> {
    for &key in keys {
        if let Some(val) = get_env(key) {
            let trimmed = val.trim();
            if !trimmed.is_empty() {
                return Some(trimmed.to_owned());
            }
        }
    }
    None
}

fn env_f64_first(get_env: &impl Fn(&str) -> Option<String>, keys: &[&str], default: f64) -> f64 {
    for &key in keys {
        if let Some(val) = get_env(key) {
            if let Ok(parsed) = val.trim().parse::<f64>() {
                if parsed.is_finite() {
                    return parsed;
                }
            }
        }
    }
    default
}

fn env_u32_first(get_env: &impl Fn(&str) -> Option<String>, keys: &[&str], default: u32) -> u32 {
    for &key in keys {
        if let Some(val) = get_env(key) {
            if let Ok(parsed) = val.trim().parse::<u32>() {
                if parsed > 0 {
                    return parsed;
                }
            }
        }
    }
    default
}

impl CalibrationSnapshot {
    pub fn from_env(scene_type: SceneType, live_camera: Option<&CameraIntrinsics>) -> Self {
        Self::from_env_with_lookup(scene_type, live_camera, |k| std::env::var(k).ok())
    }

    pub fn from_env_with_lookup(
        scene_type: SceneType,
        live_camera: Option<&CameraIntrinsics>,
        get_env: impl Fn(&str) -> Option<String>,
    ) -> Self {
        let robot_id = env_str_first(&get_env, &["LINGTU_ROBOT_ID", "LINGTU_ROBOT_MODEL"])
            .unwrap_or_else(|| "unknown".into());

        let lidar_extrinsic_body = PoseExtrinsic {
            xyz_m: [
                env_f64_first(
                    &get_env,
                    &["LINGTU_NAV_SENSOR_OFFSET_X_M", "LINGTU_LIDAR_OFFSET_X_M"],
                    0.0,
                ),
                env_f64_first(
                    &get_env,
                    &["LINGTU_NAV_SENSOR_OFFSET_Y_M", "LINGTU_LIDAR_OFFSET_Y_M"],
                    0.0,
                ),
                env_f64_first(
                    &get_env,
                    &["LINGTU_NAV_SENSOR_OFFSET_Z_M", "LINGTU_LIDAR_OFFSET_Z_M"],
                    0.0,
                ),
            ],
            rpy_rad: [
                env_f64_first(
                    &get_env,
                    &["LINGTU_NAV_SENSOR_ROLL_RAD", "LINGTU_LIDAR_ROLL_RAD"],
                    0.0,
                ),
                env_f64_first(
                    &get_env,
                    &["LINGTU_NAV_SENSOR_PITCH_RAD", "LINGTU_LIDAR_PITCH_RAD"],
                    0.0,
                ),
                env_f64_first(
                    &get_env,
                    &["LINGTU_NAV_SENSOR_YAW_RAD", "LINGTU_LIDAR_YAW_RAD"],
                    0.0,
                ),
            ],
        };

        let camera_extrinsic_body = PoseExtrinsic {
            xyz_m: [
                env_f64_first(
                    &get_env,
                    &["LINGTU_CAMERA_OFFSET_X_M", "LINGTU_CAMERA_POSITION_X"],
                    0.0,
                ),
                env_f64_first(
                    &get_env,
                    &["LINGTU_CAMERA_OFFSET_Y_M", "LINGTU_CAMERA_POSITION_Y"],
                    0.0,
                ),
                env_f64_first(
                    &get_env,
                    &["LINGTU_CAMERA_OFFSET_Z_M", "LINGTU_CAMERA_POSITION_Z"],
                    0.0,
                ),
            ],
            rpy_rad: [
                env_f64_first(&get_env, &["LINGTU_CAMERA_ROLL_RAD", "LINGTU_CAMERA_ROLL"], 0.0),
                env_f64_first(
                    &get_env,
                    &["LINGTU_CAMERA_PITCH_RAD", "LINGTU_CAMERA_PITCH"],
                    0.0,
                ),
                env_f64_first(&get_env, &["LINGTU_CAMERA_YAW_RAD", "LINGTU_CAMERA_YAW"], 0.0),
            ],
        };

        let camera_intrinsics = if let Some(cam) = live_camera {
            cam.clone()
        } else {
            let def = CameraIntrinsics::default();
            CameraIntrinsics {
                width: env_u32_first(&get_env, &["LINGTU_CAMERA_WIDTH"], def.width),
                height: env_u32_first(&get_env, &["LINGTU_CAMERA_HEIGHT"], def.height),
                fx: env_f64_first(&get_env, &["LINGTU_CAMERA_FX"], def.fx),
                fy: env_f64_first(&get_env, &["LINGTU_CAMERA_FY"], def.fy),
                cx: env_f64_first(&get_env, &["LINGTU_CAMERA_CX"], def.cx),
                cy: env_f64_first(&get_env, &["LINGTU_CAMERA_CY"], def.cy),
                depth_scale_m: env_f64_first(
                    &get_env,
                    &["LINGTU_CAMERA_DEPTH_SCALE_M", "LINGTU_CAMERA_DEPTH_SCALE"],
                    def.depth_scale_m,
                ),
                distortion_model: def.distortion_model,
                distortion: def.distortion,
                source: def.source,
            }
        };

        let gnss_antenna_offset_body_m = [
            env_f64_first(
                &get_env,
                &["LINGTU_GNSS_OFFSET_X_M", "LINGTU_GNSS_ANTENNA_OFFSET_X_M"],
                0.0,
            ),
            env_f64_first(
                &get_env,
                &["LINGTU_GNSS_OFFSET_Y_M", "LINGTU_GNSS_ANTENNA_OFFSET_Y_M"],
                0.0,
            ),
            env_f64_first(
                &get_env,
                &["LINGTU_GNSS_OFFSET_Z_M", "LINGTU_GNSS_ANTENNA_OFFSET_Z_M"],
                0.0,
            ),
        ];

        Self {
            schema_version: CALIBRATION_SCHEMA_VERSION.into(),
            scene_type: scene_type.as_str().into(),
            robot_id,
            lidar_extrinsic_body,
            camera_extrinsic_body,
            camera_intrinsics,
            gnss_antenna_offset_body_m,
        }
    }

    pub fn write_atomic(&self, path: &Path) -> Result<(), String> {
        let mut text = serde_json::to_string_pretty(self)
            .map_err(|e| format!("failed to serialize calibration.json: {e}"))?;
        text.push('\n');
        write_text_atomic(path, &text)
    }
}

fn read_calibration_camera_intrinsics(path: &Path) -> Option<CameraIntrinsics> {
    let raw = fs::read_to_string(path).ok()?;
    let snap: CalibrationSnapshot = serde_json::from_str(&raw).ok()?;
    (snap.camera_intrinsics.source == "camera_info").then_some(snap.camera_intrinsics)
}

// ============================================================================
// Timed Pose, Quaternion SLERP, and Standard TUM Trajectory (`trajectory_tum.txt`)
// ============================================================================

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TimedPose {
    pub timestamp_s: f64,
    pub tx: f64,
    pub ty: f64,
    pub tz: f64,
    pub qx: f64,
    pub qy: f64,
    pub qz: f64,
    pub qw: f64,
}

impl TimedPose {
    pub fn quat_xyzw(&self) -> [f64; 4] {
        normalize_quat_xyzw([self.qx, self.qy, self.qz, self.qw])
    }

    pub fn distance_to(&self, other: &Self) -> f64 {
        let dx = self.tx - other.tx;
        let dy = self.ty - other.ty;
        let dz = self.tz - other.tz;
        (dx * dx + dy * dy + dz * dz).sqrt()
    }
}

pub fn normalize_quat_xyzw(q: [f64; 4]) -> [f64; 4] {
    if !q.iter().all(|v| v.is_finite()) {
        return [0.0, 0.0, 0.0, 1.0];
    }
    let norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if !norm.is_finite() || norm <= 1e-12 {
        [0.0, 0.0, 0.0, 1.0]
    } else {
        [q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm]
    }
}

/// Geodesic rotation angle in radians between two unit quaternions (`[qx, qy, qz, qw]`).
pub fn quat_angle_rad(q0: [f64; 4], q1: [f64; 4]) -> f64 {
    let a = normalize_quat_xyzw(q0);
    let b = normalize_quat_xyzw(q1);
    let dot = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3])
        .abs()
        .clamp(0.0, 1.0);
    2.0 * dot.acos()
}

/// Shortest-arc spherical linear interpolation (SLERP) for `[qx, qy, qz, qw]` quaternions.
pub fn slerp_xyzw(q0: [f64; 4], q1: [f64; 4], alpha: f64) -> [f64; 4] {
    let t = alpha.clamp(0.0, 1.0);
    let a = normalize_quat_xyzw(q0);
    let mut b = normalize_quat_xyzw(q1);
    let mut dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    if dot < 0.0 {
        b = [-b[0], -b[1], -b[2], -b[3]];
        dot = -dot;
    }
    dot = dot.min(1.0);
    if dot > 0.9995 {
        return normalize_quat_xyzw([
            a[0] + t * (b[0] - a[0]),
            a[1] + t * (b[1] - a[1]),
            a[2] + t * (b[2] - a[2]),
            a[3] + t * (b[3] - a[3]),
        ]);
    }
    let theta_0 = dot.acos();
    let sin_theta_0 = theta_0.sin();
    let s0 = ((1.0 - t) * theta_0).sin() / sin_theta_0;
    let s1 = (t * theta_0).sin() / sin_theta_0;
    normalize_quat_xyzw([
        s0 * a[0] + s1 * b[0],
        s0 * a[1] + s1 * b[1],
        s0 * a[2] + s1 * b[2],
        s0 * a[3] + s1 * b[3],
    ])
}

/// Interpolates translation linearly and rotation via SLERP along a timestamp-sorted trajectory.
pub fn interpolate_pose_at(
    sorted_poses: &[TimedPose],
    timestamp_s: f64,
    max_extrapolation_s: f64,
) -> Option<TimedPose> {
    if sorted_poses.is_empty() || !timestamp_s.is_finite() {
        return None;
    }
    let first = sorted_poses[0];
    if timestamp_s <= first.timestamp_s {
        return ((first.timestamp_s - timestamp_s) <= max_extrapolation_s).then_some(TimedPose {
            timestamp_s,
            ..first
        });
    }
    let last = *sorted_poses.last()?;
    if timestamp_s >= last.timestamp_s {
        return ((timestamp_s - last.timestamp_s) <= max_extrapolation_s).then_some(TimedPose {
            timestamp_s,
            ..last
        });
    }
    let hi = sorted_poses.partition_point(|p| p.timestamp_s < timestamp_s);
    if hi == 0 || hi >= sorted_poses.len() {
        return None;
    }
    let p0 = sorted_poses[hi - 1];
    let p1 = sorted_poses[hi];
    let dt = p1.timestamp_s - p0.timestamp_s;
    let alpha = if dt > 1e-12 {
        ((timestamp_s - p0.timestamp_s) / dt).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let q = slerp_xyzw(p0.quat_xyzw(), p1.quat_xyzw(), alpha);
    Some(TimedPose {
        timestamp_s,
        tx: p0.tx + alpha * (p1.tx - p0.tx),
        ty: p0.ty + alpha * (p1.ty - p0.ty),
        tz: p0.tz + alpha * (p1.tz - p0.tz),
        qx: q[0],
        qy: q[1],
        qz: q[2],
        qw: q[3],
    })
}

fn read_keyframe_timestamps(path: &Path) -> Result<HashMap<String, f64>, String> {
    let raw = fs::read_to_string(path)
        .map_err(|e| format!("failed to read keyframes.timestamps.txt: {e}"))?;
    let mut stamps = HashMap::new();
    for line in raw.lines() {
        let mut parts = line.split_whitespace();
        if let (Some(name), Some(tok)) = (parts.next(), parts.next()) {
            if let Ok(ts) = tok.parse::<f64>() {
                if ts.is_finite() {
                    stamps.insert(name.to_owned(), ts);
                }
            }
        }
    }
    Ok(stamps)
}

fn read_trajectory_txt_rows(path: &Path) -> Vec<TimedPose> {
    let Ok(raw) = fs::read_to_string(path) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for line in raw.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let cols: Vec<&str> = trimmed.split_whitespace().collect();
        if cols.len() < 8 {
            continue;
        }
        let vals: Option<Vec<f64>> = cols[..8]
            .iter()
            .map(|s| s.parse::<f64>().ok().filter(|v| v.is_finite()))
            .collect();
        let Some(v) = vals else {
            continue;
        };
        let q = normalize_quat_xyzw([v[4], v[5], v[6], v[7]]);
        out.push(TimedPose {
            timestamp_s: v[0],
            tx: v[1],
            ty: v[2],
            tz: v[3],
            qx: q[0],
            qy: q[1],
            qz: q[2],
            qw: q[3],
        });
    }
    out
}

/// Converts legacy LingTu `poses.txt` (`wxyz`) + timestamps into TUM-ordered `TimedPose` (`xyzw`).
pub fn keyframes_to_tum_poses(
    keyframes: &[Keyframe],
    stamps: Option<&HashMap<String, f64>>,
    fallback_timestamps: Option<&[f64]>,
) -> Vec<TimedPose> {
    let mut out = Vec::with_capacity(keyframes.len());
    for (idx, kf) in keyframes.iter().enumerate() {
        let ts = if let Some(map) = stamps {
            match map.get(&kf.patch_name).copied() {
                Some(t) if t.is_finite() => t,
                _ => continue,
            }
        } else if let Some(ts_list) = fallback_timestamps {
            ts_list.get(idx).copied().unwrap_or(idx as f64)
        } else {
            idx as f64
        };
        let p = kf.pose;
        let q = normalize_quat_xyzw([p.qx, p.qy, p.qz, p.qw]);
        out.push(TimedPose {
            timestamp_s: ts,
            tx: p.x,
            ty: p.y,
            tz: p.z,
            qx: q[0],
            qy: q[1],
            qz: q[2],
            qw: q[3],
        });
    }
    out
}

/// Loads timed poses from `poses.txt` + `keyframes.timestamps.txt` (converting `wxyz -> xyzw`),
/// falling back to `trajectory.txt` if `poses.txt` is absent.
/// Returns `(poses, has_real_timestamps)`.
pub fn load_timed_poses_from_dir(dir: &Path) -> Result<(Vec<TimedPose>, bool), String> {
    let poses_path = dir.join("poses.txt");
    let ts_path = dir.join("keyframes.timestamps.txt");
    let traj_path = dir.join("trajectory.txt");

    if poses_path.is_file() {
        let keyframes = read_poses(&poses_path)?;
        if ts_path.is_file() {
            let stamps = read_keyframe_timestamps(&ts_path)?;
            let mut timed = keyframes_to_tum_poses(&keyframes, Some(&stamps), None);
            if !timed.is_empty() {
                timed.sort_by(|a, b| a.timestamp_s.total_cmp(&b.timestamp_s));
                return Ok((timed, true));
            }
        }
        let traj_rows = read_trajectory_txt_rows(&traj_path);
        if traj_rows.len() == keyframes.len() {
            let ts_list: Vec<f64> = traj_rows.iter().map(|r| r.timestamp_s).collect();
            let mut timed = keyframes_to_tum_poses(&keyframes, None, Some(&ts_list));
            timed.sort_by(|a, b| a.timestamp_s.total_cmp(&b.timestamp_s));
            return Ok((timed, true));
        }
        return Ok((keyframes_to_tum_poses(&keyframes, None, None), false));
    }

    if traj_path.is_file() {
        let mut traj_rows = read_trajectory_txt_rows(&traj_path);
        if !traj_rows.is_empty() {
            traj_rows.sort_by(|a, b| a.timestamp_s.total_cmp(&b.timestamp_s));
            return Ok((traj_rows, true));
        }
    }

    Ok((Vec::new(), false))
}

/// Atomically writes standard TUM trajectory (`# timestamp tx ty tz qx qy qz qw`).
pub fn write_trajectory_tum_atomic(path: &Path, poses: &[TimedPose]) -> Result<bool, String> {
    if poses.is_empty() {
        return Ok(false);
    }
    let mut out = String::with_capacity(64 + poses.len() * 96);
    out.push_str("# timestamp tx ty tz qx qy qz qw\n");
    for p in poses {
        let q = p.quat_xyzw();
        out.push_str(&format!(
            "{:.9} {:.9} {:.9} {:.9} {:.9} {:.9} {:.9} {:.9}\n",
            p.timestamp_s, p.tx, p.ty, p.tz, q[0], q[1], q[2], q[3]
        ));
    }
    write_text_atomic(path, &out)?;
    Ok(true)
}

// ============================================================================
// Standard Outdoor GPS (`gnss.csv` + RFC 7946 `trajectory.geojson`)
// ============================================================================

#[derive(Clone, Debug, PartialEq)]
pub struct GnssSample {
    pub timestamp_s: f64,
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_m: f64,
    pub fix_type: i32,
    pub num_sat: u32,
    pub num_sat_used: u32,
    pub hdop: f64,
    pub rtcm_age_s: f64,
    pub cov_xx: f64,
    pub cov_yy: f64,
    pub cov_zz: f64,
    pub yaw_enu_rad: Option<f64>,
    pub yaw_std_rad: Option<f64>,
}

fn stamp_to_seconds(stamp: &msg::Time) -> f64 {
    let s = (stamp.sec as f64) + (stamp.nanosec as f64) * 1e-9;
    if s.is_finite() && s > 0.0 {
        s
    } else {
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs_f64())
            .unwrap_or(0.0)
    }
}

pub fn is_valid_gnss_coords(lat_deg: f64, lon_deg: f64, alt_m: f64, fix_type: i32) -> bool {
    fix_type > 0
        && lat_deg.is_finite()
        && lon_deg.is_finite()
        && alt_m.is_finite()
        && (-90.0..=90.0).contains(&lat_deg)
        && (-180.0..=180.0).contains(&lon_deg)
        && !(lat_deg == 0.0 && lon_deg == 0.0)
}

pub fn is_valid_gnss_fix(fix: &msg::GnssFix) -> bool {
    is_valid_gnss_coords(fix.latitude, fix.longitude, fix.altitude, fix.fix_type)
}

pub fn gnss_sample_from_fix(fix: &msg::GnssFix) -> Option<GnssSample> {
    if !is_valid_gnss_fix(fix) {
        return None;
    }
    let clean_f64 = |v: f64| if v.is_finite() { v } else { 0.0 };
    Some(GnssSample {
        timestamp_s: stamp_to_seconds(&fix.header.stamp),
        lat_deg: fix.latitude,
        lon_deg: fix.longitude,
        alt_m: fix.altitude,
        fix_type: fix.fix_type,
        num_sat: fix.num_sat,
        num_sat_used: fix.num_sat_used,
        hdop: clean_f64(fix.hdop),
        rtcm_age_s: clean_f64(fix.rtcm_age_s),
        cov_xx: clean_f64(fix.position_covariance[0]),
        cov_yy: clean_f64(fix.position_covariance[4]),
        cov_zz: clean_f64(fix.position_covariance[8]),
        yaw_enu_rad: None,
        yaw_std_rad: None,
    })
}

pub fn write_gnss_csv_atomic(path: &Path, samples: &[GnssSample]) -> Result<(), String> {
    let has_heading = samples
        .iter()
        .any(|s| s.yaw_enu_rad.is_some() || s.yaw_std_rad.is_some());
    let mut out = String::with_capacity(128 + samples.len() * 112);
    out.push_str(if has_heading {
        GNSS_CSV_HEADER_WITH_HEADING
    } else {
        GNSS_CSV_HEADER_BASE
    });
    out.push('\n');

    for s in samples {
        out.push_str(&format!(
            "{:.9},{:.9},{:.9},{:.4},{},{},{},{:.3},{:.3},{:.6},{:.6},{:.6}",
            s.timestamp_s,
            s.lat_deg,
            s.lon_deg,
            s.alt_m,
            s.fix_type,
            s.num_sat,
            s.num_sat_used,
            s.hdop,
            s.rtcm_age_s,
            s.cov_xx,
            s.cov_yy,
            s.cov_zz
        ));
        if has_heading {
            let yaw = s
                .yaw_enu_rad
                .filter(|v| v.is_finite())
                .map(|v| format!("{v:.6}"))
                .unwrap_or_else(|| "NaN".into());
            let yaw_std = s
                .yaw_std_rad
                .filter(|v| v.is_finite())
                .map(|v| format!("{v:.6}"))
                .unwrap_or_else(|| "NaN".into());
            out.push_str(&format!(",{yaw},{yaw_std}"));
        }
        out.push('\n');
    }
    write_text_atomic(path, &out)
}

pub fn read_gnss_csv(path: &Path) -> Result<Vec<GnssSample>, String> {
    let raw = fs::read_to_string(path).map_err(|e| format!("failed to read gnss.csv: {e}"))?;
    let mut out = Vec::new();
    for (idx, line) in raw.lines().enumerate() {
        let trimmed = line.trim();
        if trimmed.is_empty() || (idx == 0 && trimmed.starts_with("timestamp_s,")) {
            continue;
        }
        let cols: Vec<&str> = trimmed.split(',').collect();
        if cols.len() < 12 {
            continue;
        }
        let (Ok(ts), Ok(lat), Ok(lon), Ok(alt), Ok(fix_type)) = (
            cols[0].trim().parse::<f64>(),
            cols[1].trim().parse::<f64>(),
            cols[2].trim().parse::<f64>(),
            cols[3].trim().parse::<f64>(),
            cols[4].trim().parse::<i32>(),
        ) else {
            continue;
        };
        if !ts.is_finite() || !is_valid_gnss_coords(lat, lon, alt, fix_type) {
            continue;
        }
        let parse_opt = |i: usize| -> Option<f64> {
            cols.get(i)
                .and_then(|s| s.trim().parse::<f64>().ok())
                .filter(|v| v.is_finite())
        };
        out.push(GnssSample {
            timestamp_s: ts,
            lat_deg: lat,
            lon_deg: lon,
            alt_m: alt,
            fix_type,
            num_sat: cols[5].trim().parse::<u32>().unwrap_or(0),
            num_sat_used: cols[6].trim().parse::<u32>().unwrap_or(0),
            hdop: parse_opt(7).unwrap_or(0.0),
            rtcm_age_s: parse_opt(8).unwrap_or(0.0),
            cov_xx: parse_opt(9).unwrap_or(0.0),
            cov_yy: parse_opt(10).unwrap_or(0.0),
            cov_zz: parse_opt(11).unwrap_or(0.0),
            yaw_enu_rad: parse_opt(12),
            yaw_std_rad: parse_opt(13),
        });
    }
    Ok(out)
}

/// Atomically writes RFC 7946 `trajectory.geojson` (`FeatureCollection`) using WGS-84
/// `[lon_deg, lat_deg, alt_m]` coordinate order.
pub fn write_trajectory_geojson_atomic(
    path: &Path,
    scene_type: SceneType,
    samples: &[GnssSample],
) -> Result<bool, String> {
    let valid: Vec<&GnssSample> = samples
        .iter()
        .filter(|s| is_valid_gnss_coords(s.lat_deg, s.lon_deg, s.alt_m, s.fix_type))
        .collect();
    if valid.is_empty() {
        return Ok(false);
    }

    let fix_types: Vec<i32> = valid
        .iter()
        .map(|s| s.fix_type)
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect();

    let geometry = if valid.len() >= 2 {
        let coords: Vec<[f64; 3]> = valid
            .iter()
            .map(|s| [s.lon_deg, s.lat_deg, s.alt_m])
            .collect();
        json!({
            "type": "LineString",
            "coordinates": coords,
        })
    } else {
        let s = valid[0];
        json!({
            "type": "Point",
            "coordinates": [s.lon_deg, s.lat_deg, s.alt_m],
        })
    };

    let geojson = json!({
        "type": "FeatureCollection",
        "features": [{
            "type": "Feature",
            "geometry": geometry,
            "properties": {
                "scene_type": scene_type.as_str(),
                "sample_count": valid.len(),
                "fix_types": fix_types,
            },
        }],
    });
    let mut text = serde_json::to_string_pretty(&geojson)
        .map_err(|e| format!("failed to serialize trajectory.geojson: {e}"))?;
    text.push('\n');
    write_text_atomic(path, &text)?;
    Ok(true)
}

/// Validates whether `georef.json` exists and represents a valid non-empty georeference object.
pub fn is_valid_georef_file(path: &Path) -> bool {
    let Ok(meta) = fs::metadata(path) else {
        return false;
    };
    if !meta.is_file() || meta.len() == 0 || meta.len() > 2 * 1024 * 1024 {
        return false;
    }
    let Ok(raw) = fs::read_to_string(path) else {
        return false;
    };
    let Ok(val) = serde_json::from_str::<Value>(&raw) else {
        return false;
    };
    let Some(obj) = val.as_object() else {
        return false;
    };
    if obj.is_empty() {
        return false;
    }
    if obj.get("valid").and_then(Value::as_bool) == Some(false) {
        return false;
    }
    // Check common latitude/longitude keys if present to reject NaN/out-of-range coordinates.
    let lat = obj
        .get("origin_lat_deg")
        .or_else(|| obj.get("origin_lat"))
        .or_else(|| obj.get("lat"))
        .or_else(|| obj.get("latitude"))
        .or_else(|| obj.get("latitude_deg"))
        .or_else(|| obj.get("origin").and_then(|o| o.get("lat").or_else(|| o.get("latitude")).or_else(|| o.get("latitude_deg"))))
        .and_then(Value::as_f64);
    let lon = obj
        .get("origin_lon_deg")
        .or_else(|| obj.get("origin_lon"))
        .or_else(|| obj.get("lon"))
        .or_else(|| obj.get("longitude"))
        .or_else(|| obj.get("longitude_deg"))
        .or_else(|| obj.get("origin").and_then(|o| o.get("lon").or_else(|| o.get("longitude")).or_else(|| o.get("longitude_deg"))))
        .and_then(Value::as_f64);
    if let (Some(la), Some(lo)) = (lat, lon) {
        return la.is_finite()
            && lo.is_finite()
            && (-90.0..=90.0).contains(&la)
            && (-180.0..=180.0).contains(&lo)
            && !(la == 0.0 && lo == 0.0);
    }
    true
}

// ============================================================================
// Depth Keyframe Index (`depth/index.csv`) & Post-PGO SLERP Re-alignment
// ============================================================================

#[derive(Clone, Debug, PartialEq)]
pub struct DepthKeyframeEntry {
    pub kf_id: u64,
    pub timestamp_s: f64,
    pub depth_file: String,
    pub tx: f64,
    pub ty: f64,
    pub tz: f64,
    pub qx: f64,
    pub qy: f64,
    pub qz: f64,
    pub qw: f64,
    pub valid_ratio: f64,
}

impl DepthKeyframeEntry {
    fn format_csv_row(&self) -> String {
        let q = normalize_quat_xyzw([self.qx, self.qy, self.qz, self.qw]);
        format!(
            "{},{:.9},{},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.4}\n",
            self.kf_id,
            self.timestamp_s,
            self.depth_file,
            self.tx,
            self.ty,
            self.tz,
            q[0],
            q[1],
            q[2],
            q[3],
            self.valid_ratio.clamp(0.0, 1.0),
        )
    }
}

pub fn read_depth_index_csv(path: &Path) -> Result<Vec<DepthKeyframeEntry>, String> {
    let raw = fs::read_to_string(path)
        .map_err(|e| format!("failed to read {}: {e}", path.display()))?;
    let mut entries = Vec::new();
    for (idx, line) in raw.lines().enumerate() {
        let trimmed = line.trim();
        if trimmed.is_empty() || (idx == 0 && trimmed.starts_with("kf_id,")) {
            continue;
        }
        let cols: Vec<&str> = trimmed.split(',').collect();
        if cols.len() < 11 {
            continue;
        }
        let (
            Ok(kf_id),
            Ok(timestamp_s),
            Ok(tx),
            Ok(ty),
            Ok(tz),
            Ok(qx),
            Ok(qy),
            Ok(qz),
            Ok(qw),
            Ok(valid_ratio),
        ) = (
            cols[0].trim().parse::<u64>(),
            cols[1].trim().parse::<f64>(),
            cols[3].trim().parse::<f64>(),
            cols[4].trim().parse::<f64>(),
            cols[5].trim().parse::<f64>(),
            cols[6].trim().parse::<f64>(),
            cols[7].trim().parse::<f64>(),
            cols[8].trim().parse::<f64>(),
            cols[9].trim().parse::<f64>(),
            cols[10].trim().parse::<f64>(),
        )
        else {
            continue;
        };
        let depth_file = cols[2].trim();
        if depth_file.is_empty()
            || depth_file.contains('/')
            || depth_file.contains('\\')
            || depth_file.contains("..")
        {
            continue;
        }
        if ![timestamp_s, tx, ty, tz, qx, qy, qz, qw, valid_ratio]
            .iter()
            .all(|v| v.is_finite())
        {
            continue;
        }
        let q = normalize_quat_xyzw([qx, qy, qz, qw]);
        entries.push(DepthKeyframeEntry {
            kf_id,
            timestamp_s,
            depth_file: depth_file.to_owned(),
            tx,
            ty,
            tz,
            qx: q[0],
            qy: q[1],
            qz: q[2],
            qw: q[3],
            valid_ratio: valid_ratio.clamp(0.0, 1.0),
        });
    }
    Ok(entries)
}

pub fn write_depth_index_csv_atomic(
    path: &Path,
    entries: &[DepthKeyframeEntry],
) -> Result<(), String> {
    let mut out = String::with_capacity(DEPTH_INDEX_HEADER.len() + 1 + entries.len() * 128);
    out.push_str(DEPTH_INDEX_HEADER);
    out.push('\n');
    for entry in entries {
        out.push_str(&entry.format_csv_row());
    }
    write_text_atomic(path, &out)
}

/// Re-interpolates depth keyframe poses onto the post-PGO trajectory by timestamp
/// using linear position interpolation and SLERP quaternion interpolation.
pub fn realign_depth_entries_to_trajectory(
    entries: &mut [DepthKeyframeEntry],
    sorted_trajectory: &[TimedPose],
) -> usize {
    if sorted_trajectory.len() < 2 {
        return 0;
    }
    let mut updated = 0usize;
    for entry in entries.iter_mut() {
        if let Some(aligned) =
            interpolate_pose_at(sorted_trajectory, entry.timestamp_s, MAX_PGO_EXTRAPOLATION_S)
        {
            entry.tx = aligned.tx;
            entry.ty = aligned.ty;
            entry.tz = aligned.tz;
            entry.qx = aligned.qx;
            entry.qy = aligned.qy;
            entry.qz = aligned.qz;
            entry.qw = aligned.qw;
            updated += 1;
        }
    }
    updated
}

// ============================================================================
// Live Session Capture Buffer (GNSS + CameraInfo + Keyframe Depth PNGs)
// ============================================================================

#[derive(Clone, Debug, Default)]
pub struct CaptureBundleSnapshot {
    pub gnss_samples: Vec<GnssSample>,
    pub camera_intrinsics: Option<CameraIntrinsics>,
    pub depth_source_dir: Option<PathBuf>,
}

pub struct SessionCaptureBuffer {
    session_dir: PathBuf,
    pose_ring: VecDeque<TimedPose>,
    last_depth_pose: Option<TimedPose>,
    next_kf_id: u64,
    depth_entries: Vec<DepthKeyframeEntry>,
    camera_intrinsics: Option<CameraIntrinsics>,
    gnss_samples: Vec<GnssSample>,
}

impl SessionCaptureBuffer {
    pub fn new(session_dir: PathBuf) -> Self {
        Self {
            session_dir,
            pose_ring: VecDeque::with_capacity(POSE_RING_CAPACITY),
            last_depth_pose: None,
            next_kf_id: 0,
            depth_entries: Vec::new(),
            camera_intrinsics: None,
            gnss_samples: Vec::new(),
        }
    }

    pub fn depth_dir(&self) -> PathBuf {
        self.session_dir.join(DEPTH_DIRNAME)
    }

    pub fn depth_frame_count(&self) -> usize {
        self.depth_entries.len()
    }

    pub fn gnss_sample_count(&self) -> usize {
        self.gnss_samples.len()
    }

    pub fn camera_intrinsics(&self) -> Option<&CameraIntrinsics> {
        self.camera_intrinsics.as_ref()
    }

    pub fn reset(&mut self) {
        self.pose_ring.clear();
        self.last_depth_pose = None;
        self.next_kf_id = 0;
        self.depth_entries.clear();
        self.gnss_samples.clear();
        let _ = fs::remove_dir_all(self.depth_dir());
    }

    pub fn cleanup_session_dir(&self) {
        let _ = fs::remove_dir_all(&self.session_dir);
    }

    pub fn ingest_pose(&mut self, pose: TimedPose) {
        if ![
            pose.timestamp_s,
            pose.tx,
            pose.ty,
            pose.tz,
            pose.qx,
            pose.qy,
            pose.qz,
            pose.qw,
        ]
        .iter()
        .all(|v| v.is_finite())
        {
            return;
        }
        let q = pose.quat_xyzw();
        let clean = TimedPose {
            qx: q[0],
            qy: q[1],
            qz: q[2],
            qw: q[3],
            ..pose
        };
        if let Some(back) = self.pose_ring.back_mut() {
            if (clean.timestamp_s - back.timestamp_s).abs() < 1e-9 {
                *back = clean;
                return;
            }
            if clean.timestamp_s < back.timestamp_s {
                // Keep pose ring monotonic by timestamp.
                return;
            }
        }
        if self.pose_ring.len() >= POSE_RING_CAPACITY {
            self.pose_ring.pop_front();
        }
        self.pose_ring.push_back(clean);
    }

    pub fn ingest_odom(&mut self, odom: &msg::Odometry) {
        let ts = stamp_to_seconds(&odom.header.stamp);
        let p = &odom.pose.pose;
        self.ingest_pose(TimedPose {
            timestamp_s: ts,
            tx: p.position.x,
            ty: p.position.y,
            tz: p.position.z,
            qx: p.orientation.x,
            qy: p.orientation.y,
            qz: p.orientation.z,
            qw: p.orientation.w,
        });
    }

    pub fn ingest_map_observation(&mut self, obs: &msg::MapObservation) {
        let ts = stamp_to_seconds(&obs.header.stamp);
        let tf = &obs.map_sensor;
        self.ingest_pose(TimedPose {
            timestamp_s: ts,
            tx: tf.translation.x,
            ty: tf.translation.y,
            tz: tf.translation.z,
            qx: tf.rotation.x,
            qy: tf.rotation.y,
            qz: tf.rotation.z,
            qw: tf.rotation.w,
        });
    }

    pub fn ingest_camera_info(&mut self, info: &msg::CameraInfo) -> bool {
        if let Some(parsed) = CameraIntrinsics::from_camera_info(info) {
            self.camera_intrinsics = Some(parsed);
            true
        } else {
            false
        }
    }

    pub fn ingest_gnss_fix(&mut self, fix: &msg::GnssFix) -> bool {
        if self.gnss_samples.len() >= MAX_GNSS_SAMPLES {
            return false;
        }
        let Some(sample) = gnss_sample_from_fix(fix) else {
            return false;
        };
        self.gnss_samples.push(sample);
        true
    }

    fn resolve_pose_for_depth(&self, depth_ts: f64) -> Option<TimedPose> {
        if self.pose_ring.is_empty() {
            return None;
        }
        let (s1, s2) = self.pose_ring.as_slices();
        let combined: Vec<TimedPose> = s1.iter().chain(s2.iter()).copied().collect();
        interpolate_pose_at(&combined, depth_ts, MAX_POSE_MATCH_DT_S)
            .or_else(|| combined.last().copied().map(|p| TimedPose { timestamp_s: depth_ts, ..p }))
    }

    /// Evaluates keyframe gating (`>= 0.40 m` OR `>= 15°`, `<= 2 Hz`, `< 2000` frames)
    /// and writes `depth/{kf_id:06}.png` + appends `depth/index.csv`.
    pub fn ingest_depth_image(&mut self, img: &msg::Image) -> Result<bool, String> {
        if self.depth_entries.len() >= MAX_DEPTH_KEYFRAMES {
            return Ok(false);
        }
        let ts = stamp_to_seconds(&img.header.stamp);
        let Some(pose) = self.resolve_pose_for_depth(ts) else {
            return Ok(false);
        };

        if let Some(last) = self.last_depth_pose {
            let dt = pose.timestamp_s - last.timestamp_s;
            if dt >= 0.0 && dt < DEPTH_KF_MIN_INTERVAL_S {
                return Ok(false);
            }
            let dist_m = pose.distance_to(&last);
            let rot_rad = quat_angle_rad(pose.quat_xyzw(), last.quat_xyzw());
            if dist_m < DEPTH_KF_MIN_DIST_M && rot_rad < DEPTH_KF_MIN_ROT_RAD {
                return Ok(false);
            }
        }

        let Some((width, height, pixels_u16, valid_ratio)) = decode_depth_image_u16(img) else {
            return Ok(false);
        };
        let png_bytes = try_encode_gray16_png(width, height, &pixels_u16)?;

        let depth_dir = self.depth_dir();
        fs::create_dir_all(&depth_dir)
            .map_err(|e| format!("failed to create depth capture dir: {e}"))?;

        let kf_id = self.next_kf_id;
        let depth_file = format!("{kf_id:06}.png");
        let png_path = depth_dir.join(&depth_file);
        {
            let mut f = File::create(&png_path)
                .map_err(|e| format!("failed to create {}: {e}", png_path.display()))?;
            f.write_all(&png_bytes)
                .map_err(|e| format!("failed to write {}: {e}", png_path.display()))?;
        }

        let q = pose.quat_xyzw();
        let entry = DepthKeyframeEntry {
            kf_id,
            timestamp_s: pose.timestamp_s,
            depth_file,
            tx: pose.tx,
            ty: pose.ty,
            tz: pose.tz,
            qx: q[0],
            qy: q[1],
            qz: q[2],
            qw: q[3],
            valid_ratio,
        };

        let index_path = depth_dir.join(DEPTH_INDEX_FILENAME);
        let need_header = !index_path.is_file()
            || fs::metadata(&index_path).map(|m| m.len() == 0).unwrap_or(true);
        let mut idx_file = OpenOptions::new()
            .create(true)
            .append(true)
            .open(&index_path)
            .map_err(|e| format!("failed to open {}: {e}", index_path.display()))?;
        if need_header {
            idx_file
                .write_all(format!("{DEPTH_INDEX_HEADER}\n").as_bytes())
                .map_err(|e| format!("failed to write depth index header: {e}"))?;
        }
        idx_file
            .write_all(entry.format_csv_row().as_bytes())
            .map_err(|e| format!("failed to append depth index row: {e}"))?;

        self.last_depth_pose = Some(pose);
        self.next_kf_id += 1;
        self.depth_entries.push(entry);
        Ok(true)
    }

    /// Snapshots live session depth keyframes, GNSS fixes, and camera intrinsics into
    /// `capture_dir` so background SaveMap commit and future reoptimize/retry jobs see
    /// an immutable copy isolated from ongoing live mapping or SLAM resets.
    pub fn snapshot_into_capture_dir(
        &self,
        capture_dir: &Path,
    ) -> Result<CaptureBundleSnapshot, String> {
        let mut depth_source_dir = None;
        if !self.depth_entries.is_empty() {
            let src_depth = self.depth_dir();
            let dst_depth = capture_dir.join(DEPTH_DIRNAME);
            fs::create_dir_all(&dst_depth)
                .map_err(|e| format!("failed to create capture depth dir: {e}"))?;
            let mut copied = Vec::with_capacity(self.depth_entries.len());
            for entry in &self.depth_entries {
                let src_png = src_depth.join(&entry.depth_file);
                if src_png.is_file() {
                    hard_link_or_copy_file(&src_png, &dst_depth.join(&entry.depth_file))?;
                    copied.push(entry.clone());
                }
            }
            if !copied.is_empty() {
                write_depth_index_csv_atomic(&dst_depth.join(DEPTH_INDEX_FILENAME), &copied)?;
                depth_source_dir = Some(dst_depth);
            }
        }
        if !self.gnss_samples.is_empty() {
            write_gnss_csv_atomic(&capture_dir.join(GNSS_CSV_FILENAME), &self.gnss_samples)?;
        }
        Ok(CaptureBundleSnapshot {
            gnss_samples: self.gnss_samples.clone(),
            camera_intrinsics: self.camera_intrinsics.clone(),
            depth_source_dir,
        })
    }
}

// ============================================================================
// SaveMap Commit Staging Helper
// ============================================================================

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct CaptureStageSummary {
    pub depth_frames: u64,
    pub gnss_samples: u64,
    pub has_calibration: bool,
    pub has_trajectory_tum: bool,
    pub has_geojson: bool,
    pub has_georef: bool,
}

impl CaptureStageSummary {
    pub fn to_metadata_json(&self, scene_type: SceneType) -> Value {
        json!({
            "scene_type": scene_type.as_str(),
            "depth_frames": self.depth_frames,
            "gnss_samples": self.gnss_samples,
            "has_calibration": self.has_calibration,
            "has_trajectory_tum": self.has_trajectory_tum,
            "has_geojson": self.has_geojson,
            "has_georef": self.has_georef,
        })
    }
}

/// Stages standard capture artifacts (`trajectory_tum.txt`, `depth/`, `gnss.csv`,
/// `trajectory.geojson`, `calibration.json`) into `staging_dir` and re-aligns
/// `depth/index.csv` onto post-PGO `poses.txt` + `keyframes.timestamps.txt` via SLERP.
pub fn stage_capture_bundle_artifacts(
    staging_dir: &Path,
    source_work: &Path,
    scene_type: SceneType,
    snapshot: Option<&CaptureBundleSnapshot>,
) -> Result<CaptureStageSummary, String> {
    let mut summary = CaptureStageSummary::default();

    // 1. Standard TUM trajectory (`trajectory_tum.txt`, xyzw quaternion order).
    let (timed_poses, has_real_stamps) = load_timed_poses_from_dir(staging_dir)?;
    if !timed_poses.is_empty() {
        summary.has_trajectory_tum =
            write_trajectory_tum_atomic(&staging_dir.join(TRAJECTORY_TUM_FILENAME), &timed_poses)?;
    }

    // 2. Depth keyframes (`depth/*.png` + `depth/index.csv`) + post-PGO SLERP re-alignment.
    let depth_src = snapshot
        .and_then(|s| s.depth_source_dir.as_deref())
        .filter(|p| p.is_dir())
        .map(Path::to_path_buf)
        .or_else(|| {
            let candidate = source_work.join(DEPTH_DIRNAME);
            candidate.is_dir().then_some(candidate)
        });
    if let Some(src_depth) = depth_src {
        let src_index = src_depth.join(DEPTH_INDEX_FILENAME);
        if src_index.is_file() {
            let mut entries = read_depth_index_csv(&src_index)?;
            let mut valid_entries = Vec::with_capacity(entries.len());
            let dst_depth = staging_dir.join(DEPTH_DIRNAME);
            for entry in entries.drain(..) {
                let src_png = src_depth.join(&entry.depth_file);
                if src_png.is_file() {
                    if valid_entries.is_empty() {
                        fs::create_dir_all(&dst_depth)
                            .map_err(|e| format!("failed to create staged depth dir: {e}"))?;
                    }
                    hard_link_or_copy_file(&src_png, &dst_depth.join(&entry.depth_file))?;
                    valid_entries.push(entry);
                }
            }
            if !valid_entries.is_empty() {
                if has_real_stamps && timed_poses.len() >= 2 {
                    realign_depth_entries_to_trajectory(&mut valid_entries, &timed_poses);
                }
                write_depth_index_csv_atomic(
                    &dst_depth.join(DEPTH_INDEX_FILENAME),
                    &valid_entries,
                )?;
                summary.depth_frames = valid_entries.len() as u64;
            }
        }
    }

    // 3. Outdoor / GNSS artifacts (`gnss.csv` + RFC 7946 `trajectory.geojson`).
    let gnss_samples: Vec<GnssSample> = match snapshot {
        Some(s) if !s.gnss_samples.is_empty() => s.gnss_samples.clone(),
        _ => {
            let archived_csv = source_work.join(GNSS_CSV_FILENAME);
            if archived_csv.is_file() {
                read_gnss_csv(&archived_csv)?
            } else {
                Vec::new()
            }
        }
    };
    let valid_gnss: Vec<GnssSample> = gnss_samples
        .into_iter()
        .filter(|s| is_valid_gnss_coords(s.lat_deg, s.lon_deg, s.alt_m, s.fix_type))
        .collect();
    summary.gnss_samples = valid_gnss.len() as u64;
    if scene_type == SceneType::Outdoor || !valid_gnss.is_empty() {
        write_gnss_csv_atomic(&staging_dir.join(GNSS_CSV_FILENAME), &valid_gnss)?;
        summary.has_geojson = write_trajectory_geojson_atomic(
            &staging_dir.join(TRAJECTORY_GEOJSON_FILENAME),
            scene_type,
            &valid_gnss,
        )?;
    }
    summary.has_georef = is_valid_georef_file(&staging_dir.join(GEOREF_FILENAME));

    // 4. Sensor calibration snapshot (`calibration.json`).
    let live_cam = snapshot
        .and_then(|s| s.camera_intrinsics.clone())
        .or_else(|| read_calibration_camera_intrinsics(&source_work.join(CALIBRATION_FILENAME)));
    let cal = CalibrationSnapshot::from_env(scene_type, live_cam.as_ref());
    cal.write_atomic(&staging_dir.join(CALIBRATION_FILENAME))?;
    summary.has_calibration = true;

    Ok(summary)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEST_SEQ: AtomicU64 = AtomicU64::new(1);

    fn temp_dir(tag: &str) -> PathBuf {
        let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!(
            "lingtu_capture_bundle_{tag}_{}_{seq}_{nanos}",
            std::process::id()
        ));
        fs::create_dir_all(&dir).expect("mkdir temp_dir");
        dir
    }

    // Minimal pure-Rust verifier for our stored-zlib 16-bit PNG output.
    fn verify_and_decode_gray16_png(png: &[u8]) -> (u32, u32, Vec<u16>) {
        assert!(png.len() >= 8 + 25 + 12 + 12);
        assert_eq!(&png[0..8], &PNG_SIGNATURE, "bad PNG signature");

        let mut pos = 8usize;
        let mut width = 0u32;
        let mut height = 0u32;
        let mut idat = Vec::new();
        let mut saw_ihdr = false;
        let mut saw_iend = false;

        while pos + 12 <= png.len() {
            let len = u32::from_be_bytes(png[pos..pos + 4].try_into().unwrap()) as usize;
            let ctype: [u8; 4] = png[pos + 4..pos + 8].try_into().unwrap();
            let data = &png[pos + 8..pos + 8 + len];
            let crc_got =
                u32::from_be_bytes(png[pos + 8 + len..pos + 12 + len].try_into().unwrap());
            assert_eq!(crc_got, crc32_chunk(&ctype, data), "CRC mismatch on {ctype:?}");
            pos += 12 + len;

            match &ctype {
                b"IHDR" => {
                    assert_eq!(len, 13);
                    width = u32::from_be_bytes(data[0..4].try_into().unwrap());
                    height = u32::from_be_bytes(data[4..8].try_into().unwrap());
                    assert_eq!(data[8], 16, "bit depth must be 16");
                    assert_eq!(data[9], 0, "color type must be 0 (grayscale)");
                    assert_eq!(data[10], 0);
                    assert_eq!(data[11], 0);
                    assert_eq!(data[12], 0);
                    saw_ihdr = true;
                }
                b"IDAT" => idat.extend_from_slice(data),
                b"IEND" => {
                    assert_eq!(len, 0);
                    saw_iend = true;
                    break;
                }
                _ => {}
            }
        }
        assert!(saw_ihdr && saw_iend);
        assert_eq!(pos, png.len());

        // Verify RFC 1950 zlib header + stored deflate blocks + Adler-32.
        assert!(idat.len() >= 6);
        let cmf = idat[0];
        let flg = idat[1];
        assert_eq!(cmf & 0x0F, 8);
        assert_eq!((u16::from(cmf) * 256 + u16::from(flg)) % 31, 0);

        let mut zpos = 2usize;
        let mut raw = Vec::new();
        loop {
            let hdr = idat[zpos];
            zpos += 1;
            let bfinal = hdr & 1;
            let btype = (hdr >> 1) & 0x03;
            assert_eq!(btype, 0, "expected stored deflate block");
            let blen = u16::from_le_bytes(idat[zpos..zpos + 2].try_into().unwrap()) as usize;
            let bnlen = u16::from_le_bytes(idat[zpos + 2..zpos + 4].try_into().unwrap());
            assert_eq!(blen as u16, !bnlen, "NLEN mismatch");
            zpos += 4;
            raw.extend_from_slice(&idat[zpos..zpos + blen]);
            zpos += blen;
            if bfinal == 1 {
                break;
            }
        }
        let adler_got = u32::from_be_bytes(idat[zpos..zpos + 4].try_into().unwrap());
        assert_eq!(adler_got, adler32(&raw), "Adler-32 mismatch");
        assert_eq!(zpos + 4, idat.len());

        let row_stride = 1 + (width as usize) * 2;
        assert_eq!(raw.len(), row_stride * (height as usize));
        let mut pixels = Vec::with_capacity((width as usize) * (height as usize));
        for row in raw.chunks_exact(row_stride) {
            assert_eq!(row[0], 0);
            for px in row[1..].chunks_exact(2) {
                pixels.push(u16::from_be_bytes([px[0], px[1]]));
            }
        }
        (width, height, pixels)
    }

    // Verifies lossless 16-bit PNG encoding across multi-block (>64 KiB) depth images.
    #[test]
    fn gray16_png_roundtrip_multi_block() {
        let w = 320u32;
        let h = 240u32;
        let mut pixels = Vec::with_capacity((w * h) as usize);
        for y in 0..h {
            for x in 0..w {
                let v = if (x + y) % 17 == 0 {
                    0u16
                } else {
                    ((x * 131 + y * 257) % 65_535) as u16
                };
                pixels.push(v);
            }
        }
        let png = encode_gray16_png(w, h, &pixels);
        let (dw, dh, decoded) = verify_and_decode_gray16_png(&png);
        assert_eq!((dw, dh), (w, h));
        assert_eq!(decoded, pixels);

        assert!(try_encode_gray16_png(0, 10, &[]).is_err());
        assert!(try_encode_gray16_png(2, 2, &[1, 2, 3]).is_err());
    }

    // Verifies legacy poses.txt (wxyz) -> standard TUM trajectory_tum.txt (xyzw) conversion.
    #[test]
    fn trajectory_tum_converts_wxyz_to_xyzw() {
        let dir = temp_dir("tum_conv");
        let ang = std::f64::consts::FRAC_PI_2;
        let qw = (ang * 0.5).cos();
        let qz = (ang * 0.5).sin();
        // poses.txt format: patch_name x y z qw qx qy qz
        fs::write(
            dir.join("poses.txt"),
            format!(
                "0.pcd 1.0 2.0 0.5 1.0 0.0 0.0 0.0\n\
                 1.pcd 3.5 -1.2 0.8 {qw:.12} 0.0 0.0 {qz:.12}\n"
            ),
        )
        .unwrap();
        fs::write(
            dir.join("keyframes.timestamps.txt"),
            "0.pcd 1700000000.100000000\n1.pcd 1700000001.600000000\n",
        )
        .unwrap();

        let (poses, has_stamps) = load_timed_poses_from_dir(&dir).expect("load poses");
        assert!(has_stamps);
        assert_eq!(poses.len(), 2);
        let tum_path = dir.join(TRAJECTORY_TUM_FILENAME);
        assert!(write_trajectory_tum_atomic(&tum_path, &poses).unwrap());

        let text = fs::read_to_string(&tum_path).unwrap();
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines[0], "# timestamp tx ty tz qx qy qz qw");
        let row1: Vec<f64> = lines[2]
            .split_whitespace()
            .map(|s| s.parse::<f64>().unwrap())
            .collect();
        assert_eq!(row1.len(), 8);
        assert!((row1[0] - 1_700_000_001.6).abs() < 1e-6);
        assert!((row1[1] - 3.5).abs() < 1e-6);
        assert!((row1[2] - (-1.2)).abs() < 1e-6);
        assert!((row1[3] - 0.8).abs() < 1e-6);
        // Verify xyzw order: qx=0, qy=0, qz=sin(45 deg), qw=cos(45 deg)
        assert!(row1[4].abs() < 1e-6);
        assert!(row1[5].abs() < 1e-6);
        assert!((row1[6] - qz).abs() < 1e-6);
        assert!((row1[7] - qw).abs() < 1e-6);

        let _ = fs::remove_dir_all(&dir);
    }

    // Verifies 0.40 m / 15 deg / <=2 Hz depth keyframe gating and post-PGO SLERP re-alignment.
    #[test]
    fn depth_keyframe_gating_and_pgo_slerp_realign() {
        let dir = temp_dir("depth_kf");
        let mut buf = SessionCaptureBuffer::new(dir.join("session"));

        let make_depth = |sec: i32, nanosec: u32, mm: u16| -> msg::Image {
            let mut data = Vec::with_capacity(8 * 6 * 2);
            for i in 0..(8 * 6) {
                let v = if i % 4 == 0 { 0u16 } else { mm };
                data.extend_from_slice(&v.to_le_bytes());
            }
            msg::Image {
                header: msg::Header {
                    stamp: msg::Time { sec, nanosec },
                    frame_id: "camera_depth_optical_frame".into(),
                },
                height: 6,
                width: 8,
                encoding: "16UC1".into(),
                is_bigendian: false,
                step: 16,
                data,
            }
        };

        // Frame 0 at t=100.0s, x=0.0 -> accepted as kf 0.
        buf.ingest_pose(TimedPose {
            timestamp_s: 100.0,
            tx: 0.0,
            ty: 0.0,
            tz: 0.35,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
        });
        assert!(buf.ingest_depth_image(&make_depth(100, 0, 1500)).unwrap());
        assert_eq!(buf.depth_frame_count(), 1);

        // Rate-limited (dt=0.20s < 0.50s) even with large move -> rejected.
        buf.ingest_pose(TimedPose {
            timestamp_s: 100.2,
            tx: 1.0,
            ty: 0.0,
            tz: 0.35,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
        });
        assert!(!buf.ingest_depth_image(&make_depth(100, 200_000_000, 1500)).unwrap());

        // Below translation (0.20 m < 0.40 m) and rotation (5 deg < 15 deg) -> rejected.
        let r5 = (5.0_f64.to_radians() * 0.5).sin();
        let w5 = (5.0_f64.to_radians() * 0.5).cos();
        buf.ingest_pose(TimedPose {
            timestamp_s: 100.6,
            tx: 0.20,
            ty: 0.0,
            tz: 0.35,
            qx: 0.0,
            qy: 0.0,
            qz: r5,
            qw: w5,
        });
        assert!(!buf.ingest_depth_image(&make_depth(100, 600_000_000, 1500)).unwrap());

        // Translation >= 0.40 m at t=101.0s -> accepted as kf 1.
        buf.ingest_pose(TimedPose {
            timestamp_s: 101.0,
            tx: 0.50,
            ty: 0.0,
            tz: 0.35,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
        });
        assert!(buf.ingest_depth_image(&make_depth(101, 0, 2000)).unwrap());
        assert_eq!(buf.depth_frame_count(), 2);

        // Pure rotation >= 15 deg (20 deg) at t=101.6s -> accepted as kf 2.
        let r20 = (20.0_f64.to_radians() * 0.5).sin();
        let w20 = (20.0_f64.to_radians() * 0.5).cos();
        buf.ingest_pose(TimedPose {
            timestamp_s: 101.6,
            tx: 0.50,
            ty: 0.0,
            tz: 0.35,
            qx: 0.0,
            qy: 0.0,
            qz: r20,
            qw: w20,
        });
        assert!(buf.ingest_depth_image(&make_depth(101, 600_000_000, 2500)).unwrap());
        assert_eq!(buf.depth_frame_count(), 3);

        // Verify PNG decode + index.csv read.
        let png1 = fs::read(buf.depth_dir().join("000001.png")).unwrap();
        let (dw, dh, px1) = verify_and_decode_gray16_png(&png1);
        assert_eq!((dw, dh), (8, 6));
        assert_eq!(px1[0], 0);
        assert_eq!(px1[1], 2000);

        let mut entries =
            read_depth_index_csv(&buf.depth_dir().join(DEPTH_INDEX_FILENAME)).unwrap();
        assert_eq!(entries.len(), 3);
        assert!((entries[0].valid_ratio - 0.75).abs() < 1e-4);

        // Post-PGO trajectory shifts x by +10 m and rotates 0 -> 90 deg yaw over [100.0, 102.0].
        // Negate q1 to also verify shortest-arc SLERP hemisphere continuity!
        let ang90 = std::f64::consts::FRAC_PI_2;
        let pgo_traj = vec![
            TimedPose {
                timestamp_s: 100.0,
                tx: 10.0,
                ty: 0.0,
                tz: 0.40,
                qx: 0.0,
                qy: 0.0,
                qz: 0.0,
                qw: 1.0,
            },
            TimedPose {
                timestamp_s: 102.0,
                tx: 14.0,
                ty: 2.0,
                tz: 0.60,
                qx: 0.0,
                qy: 0.0,
                qz: -(ang90 * 0.5).sin(),
                qw: -(ang90 * 0.5).cos(),
            },
        ];
        let updated = realign_depth_entries_to_trajectory(&mut entries, &pgo_traj);
        assert_eq!(updated, 3);
        // At t=101.0 (midpoint alpha=0.5): tx=12.0, ty=1.0, tz=0.50, yaw=45 deg!
        let mid = &entries[1];
        assert!((mid.tx - 12.0).abs() < 1e-6);
        assert!((mid.ty - 1.0).abs() < 1e-6);
        assert!((mid.tz - 0.50).abs() < 1e-6);
        let expected_q = [
            0.0,
            0.0,
            (std::f64::consts::FRAC_PI_4 * 0.5).sin(),
            (std::f64::consts::FRAC_PI_4 * 0.5).cos(),
        ];
        assert!(
            quat_angle_rad([mid.qx, mid.qy, mid.qz, mid.qw], expected_q) < 1e-6,
            "mid quat = ({}, {}, {}, {})",
            mid.qx,
            mid.qy,
            mid.qz,
            mid.qw
        );

        let _ = fs::remove_dir_all(&dir);
    }

    // Verifies outdoor gnss.csv + RFC 7946 trajectory.geojson + calibration.json snapshot.
    #[test]
    fn gnss_geojson_and_calibration_snapshot() {
        let dir = temp_dir("gnss_cal");
        let env_map: HashMap<&str, &str> = HashMap::from([
            ("LINGTU_ROBOT_ID", "thunder_v4_007"),
            ("LINGTU_NAV_SENSOR_OFFSET_X_M", "0.40"),
            ("LINGTU_NAV_SENSOR_OFFSET_Z_M", "0.06"),
            ("LINGTU_NAV_SENSOR_PITCH_RAD", "-0.785"),
            ("LINGTU_CAMERA_OFFSET_X_M", "0.42"),
            ("LINGTU_CAMERA_OFFSET_Z_M", "0.11"),
            ("LINGTU_GNSS_OFFSET_Z_M", "0.25"),
        ]);
        let cam_info = msg::CameraInfo {
            width: 848,
            height: 480,
            depth_scale: 0.001,
            distortion_model: "plumb_bob".into(),
            d: vec![0.01, -0.02, 0.0, 0.0, 0.003],
            k: [425.0, 0.0, 424.0, 0.0, 425.5, 240.0, 0.0, 0.0, 1.0],
            ..Default::default()
        };
        let intr = CameraIntrinsics::from_camera_info(&cam_info).expect("parse camera_info");
        let cal = CalibrationSnapshot::from_env_with_lookup(
            SceneType::Outdoor,
            Some(&intr),
            |k| env_map.get(k).map(|v| (*v).to_owned()),
        );
        let cal_path = dir.join(CALIBRATION_FILENAME);
        cal.write_atomic(&cal_path).unwrap();
        let parsed: Value = serde_json::from_str(&fs::read_to_string(&cal_path).unwrap()).unwrap();
        assert_eq!(parsed["schema_version"], CALIBRATION_SCHEMA_VERSION);
        assert_eq!(parsed["scene_type"], "outdoor");
        assert_eq!(parsed["robot_id"], "thunder_v4_007");
        assert_eq!(parsed["lidar_extrinsic_body"]["xyz_m"][0], 0.40);
        assert_eq!(parsed["camera_extrinsic_body"]["xyz_m"][0], 0.42);
        assert_eq!(parsed["camera_intrinsics"]["width"], 848);
        assert_eq!(parsed["camera_intrinsics"]["fx"], 425.0);
        assert_eq!(parsed["camera_intrinsics"]["source"], "camera_info");
        assert_eq!(parsed["gnss_antenna_offset_body_m"][2], 0.25);

        let fixes = vec![
            msg::GnssFix {
                header: msg::Header {
                    stamp: msg::Time { sec: 1_700_000_010, nanosec: 0 },
                    frame_id: "gnss_antenna".into(),
                },
                latitude: 31.2304,
                longitude: 121.4737,
                altitude: 12.5,
                fix_type: 4,
                position_covariance: [0.02, 0.0, 0.0, 0.0, 0.02, 0.0, 0.0, 0.0, 0.05],
                num_sat: 24,
                num_sat_used: 18,
                hdop: 0.7,
                rtcm_age_s: 0.5,
            },
            msg::GnssFix {
                header: msg::Header {
                    stamp: msg::Time { sec: 1_700_000_011, nanosec: 0 },
                    frame_id: "gnss_antenna".into(),
                },
                latitude: 31.2305,
                longitude: 121.4739,
                altitude: 12.7,
                fix_type: 5,
                position_covariance: [0.15, 0.0, 0.0, 0.0, 0.15, 0.0, 0.0, 0.0, 0.30],
                num_sat: 22,
                num_sat_used: 15,
                hdop: 0.9,
                rtcm_age_s: 1.2,
            },
        ];
        let samples: Vec<GnssSample> = fixes.iter().filter_map(gnss_sample_from_fix).collect();
        assert_eq!(samples.len(), 2);

        let csv_path = dir.join(GNSS_CSV_FILENAME);
        write_gnss_csv_atomic(&csv_path, &samples).unwrap();
        let csv_text = fs::read_to_string(&csv_path).unwrap();
        assert_eq!(csv_text.lines().next().unwrap(), GNSS_CSV_HEADER_BASE);
        let reloaded = read_gnss_csv(&csv_path).unwrap();
        assert_eq!(reloaded.len(), 2);
        assert!((reloaded[0].lat_deg - 31.2304).abs() < 1e-6);

        let geo_path = dir.join(TRAJECTORY_GEOJSON_FILENAME);
        assert!(write_trajectory_geojson_atomic(&geo_path, SceneType::Outdoor, &samples).unwrap());
        let geo: Value = serde_json::from_str(&fs::read_to_string(&geo_path).unwrap()).unwrap();
        assert_eq!(geo["type"], "FeatureCollection");
        let feat = &geo["features"][0];
        assert_eq!(feat["type"], "Feature");
        assert_eq!(feat["geometry"]["type"], "LineString");
        // RFC 7946 requires [lon, lat, alt] order!
        assert_eq!(feat["geometry"]["coordinates"][0][0], 121.4737);
        assert_eq!(feat["geometry"]["coordinates"][0][1], 31.2304);
        assert_eq!(feat["geometry"]["coordinates"][0][2], 12.5);
        assert_eq!(feat["properties"]["scene_type"], "outdoor");
        assert_eq!(feat["properties"]["sample_count"], 2);
        assert_eq!(feat["properties"]["fix_types"], json!([4, 5]));

        let _ = fs::remove_dir_all(&dir);
    }
}
