//! Configuration, result payloads, fast u64 hashing, and SE(3) angle/quaternion helpers for 3D-BBS.

use std::f64::consts::PI;
use std::hash::{BuildHasher, Hasher};

use crate::reloc_core::LtSlamPose3d;

pub(super) const MIN_FILTERED_SCAN_POINTS: usize = 20;
pub(super) const MAX_ALLOWED_LEVEL: usize = 16;
pub(super) const PACK_BIAS: i64 = 1 << 20;
pub(super) const PACK_LIMIT: i64 = 1 << 21;
pub(super) const PACK_MASK21: u64 = (1u64 << 21) - 1;
pub(super) const MAX_ROT_CACHE_ENTRIES_PER_LEVEL: usize = 4096;
pub(super) const POLL_MASK: u32 = 63;
pub(super) const MAX_DENSE_AXIS: i64 = 4096;
pub(super) const MAX_DENSE_WORDS: usize = 1_048_576; // 8 MiB upper cap per dense pyramid level.

#[derive(Default, Clone, Copy)]
pub(super) struct FastU64Hasher(u64);

impl Hasher for FastU64Hasher {
    #[inline]
    fn finish(&self) -> u64 {
        self.0
    }
    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 = self.0.wrapping_mul(0x517c_c1b7_2722_0a95) ^ u64::from(b);
        }
    }
    #[inline]
    fn write_u64(&mut self, i: u64) {
        let mut h = i.wrapping_mul(0x9E37_79B9_7F4A_7C15);
        h ^= h >> 30;
        self.0 = h.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    }
}

#[derive(Default, Clone, Copy)]
pub(super) struct FastU64BuildHasher;

impl BuildHasher for FastU64BuildHasher {
    type Hasher = FastU64Hasher;
    #[inline]
    fn build_hasher(&self) -> Self::Hasher {
        FastU64Hasher(0)
    }
}

/// Configuration for [`Bbs3dLocalizer`], mirroring `BBS3DGlobalLocalizer::Config`.
#[derive(Clone, Debug, PartialEq)]
pub struct Bbs3dConfig {
    /// Finest translation resolution in meters (level 0). Coarser levels scale by `2^level`.
    pub min_level_res: f64,
    /// Number of pyramid coarsening steps (`0..=max_level` inclusive).
    pub max_level: usize,
    /// Margin added to each side of the target map bounding box for translation search (meters).
    pub trans_search_margin: f64,
    /// Symmetric roll and pitch search half-range after gravity leveling (radians).
    pub roll_pitch_margin: f64,
    /// Minimum yaw angle searched (radians).
    pub yaw_search_min: f64,
    /// Maximum yaw angle searched (radians).
    pub yaw_search_max: f64,
    /// Minimum fraction of filtered source points that must match (`0.0..=1.0`).
    pub score_threshold: f64,
    /// Source scan voxel downsampling leaf size in meters (`<= 0.0` disables voxelization).
    pub source_voxel_size: f64,
    /// Maximum source scan point range in meters (`<= 0.0` disables range filtering).
    pub source_max_range: f64,
    /// Search timeout in milliseconds (`0` disables timeout).
    pub timeout_ms: u64,
    /// Worker thread count for root scoring and branch-and-bound (`<= 1` runs single-threaded).
    pub num_threads: usize,
}

impl Default for Bbs3dConfig {
    fn default() -> Self {
        Self {
            min_level_res: 1.0,
            max_level: 6,
            trans_search_margin: 2.0,
            roll_pitch_margin: 0.10,
            yaw_search_min: -PI,
            yaw_search_max: PI,
            score_threshold: 0.70,
            source_voxel_size: 0.5,
            source_max_range: 25.0,
            timeout_ms: 30_000,
            num_threads: 4,
        }
    }
}

impl Bbs3dConfig {
    /// Field indoor preset tuned for real-world indoor relocalization.
    /// Downstream GICP refinement (`global_max_fitness` + `global_min_overlap`)
    /// still gates acceptance, so 0.75 avoids 30s single-threaded BnB timeouts
    /// when furniture shifts or forward-mounted LiDAR views partial geometry.
    pub fn indoor_field() -> Self {
        Self {
            min_level_res: 0.2,
            max_level: 5,
            trans_search_margin: 1.0,
            roll_pitch_margin: 0.02,
            yaw_search_min: -PI,
            yaw_search_max: PI,
            score_threshold: 0.75,
            source_voxel_size: 0.5,
            source_max_range: 8.0,
            timeout_ms: 30_000,
            num_threads: 2,
        }
    }
}

/// Output of [`Bbs3dLocalizer::localize`].
#[derive(Clone, Debug, PartialEq)]
pub struct Bbs3dResult {
    /// True when a pose meeting `score_threshold` was found before timeout or cancellation.
    pub success: bool,
    /// True when search terminated because `timeout_ms` elapsed.
    pub timed_out: bool,
    /// True when search terminated via the external `cancel` flag.
    pub cancelled: bool,
    /// Row-major 4x4 SE(3) homogeneous transform `T_map_body` (`pose[row][col]`,
    /// with translation in column 3: `[pose[0][3], pose[1][3], pose[2][3]]`).
    pub pose: [[f64; 4]; 4],
    /// Best matched fraction of filtered source points in `[0.0, 1.0]`.
    pub score_percentage: f64,
    /// Wall-clock search duration in milliseconds.
    pub elapsed_ms: f64,
    /// Human-readable status or failure reason matching `BBS3DGlobalLocalizer`.
    pub message: String,
}

impl Default for Bbs3dResult {
    fn default() -> Self {
        Self {
            success: false,
            timed_out: false,
            cancelled: false,
            pose: identity_mat4(),
            score_percentage: 0.0,
            elapsed_ms: 0.0,
            message: String::new(),
        }
    }
}

impl Bbs3dResult {
    pub(super) fn failure(message: impl Into<String>, elapsed_ms: f64) -> Self {
        Self {
            elapsed_ms,
            message: message.into(),
            ..Self::default()
        }
    }

    pub(super) fn cancelled_result(elapsed_ms: f64) -> Self {
        Self {
            cancelled: true,
            elapsed_ms,
            message: "bbs3d_cancelled".to_string(),
            ..Self::default()
        }
    }

    pub(super) fn timed_out_result(elapsed_ms: f64) -> Self {
        Self {
            timed_out: true,
            elapsed_ms,
            message: "bbs3d_timed_out".to_string(),
            ..Self::default()
        }
    }

    /// Convert `self.pose` (`T_map_body`) to `([x, y, z], [qx, qy, qz, qw])`.
    pub fn pose_to_xyz_quat(&self) -> ([f64; 3], [f64; 4]) {
        let r = [
            [self.pose[0][0], self.pose[0][1], self.pose[0][2]],
            [self.pose[1][0], self.pose[1][1], self.pose[1][2]],
            [self.pose[2][0], self.pose[2][1], self.pose[2][2]],
        ];
        let [qw, qx, qy, qz] = rot_to_quat_wxyz(&r);
        (
            [self.pose[0][3], self.pose[1][3], self.pose[2][3]],
            [qx, qy, qz, qw],
        )
    }

    /// Convert `self.pose` to column-major `[f32; 16]` for `MapIcp` / `reloc_core`.
    pub fn pose_to_col_major_f32(&self) -> [f32; 16] {
        let p = &self.pose;
        [
            p[0][0] as f32,
            p[1][0] as f32,
            p[2][0] as f32,
            p[3][0] as f32,
            p[0][1] as f32,
            p[1][1] as f32,
            p[2][1] as f32,
            p[3][1] as f32,
            p[0][2] as f32,
            p[1][2] as f32,
            p[2][2] as f32,
            p[3][2] as f32,
            p[0][3] as f32,
            p[1][3] as f32,
            p[2][3] as f32,
            p[3][3] as f32,
        ]
    }

    /// Convert `self.pose` to [`LtSlamPose3d`].
    pub fn pose_to_slam_pose(&self) -> LtSlamPose3d {
        let ([x, y, z], [qx, qy, qz, qw]) = self.pose_to_xyz_quat();
        LtSlamPose3d {
            x,
            y,
            z,
            qx,
            qy,
            qz,
            qw,
        }
    }
}

#[inline]
pub(super) fn identity_mat4() -> [[f64; 4]; 4] {
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

#[inline]
pub(super) fn rpy_to_rot(roll: f64, pitch: f64, yaw: f64) -> [[f64; 3]; 3] {
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
}

pub(super) fn rot_to_quat_wxyz(r: &[[f64; 3]; 3]) -> [f64; 4] {
    let trace = r[0][0] + r[1][1] + r[2][2];
    let (w, x, y, z) = if trace > 0.0 {
        let s = (trace + 1.0).max(0.0).sqrt() * 2.0;
        (
            0.25 * s,
            (r[2][1] - r[1][2]) / s,
            (r[0][2] - r[2][0]) / s,
            (r[1][0] - r[0][1]) / s,
        )
    } else if r[0][0] > r[1][1] && r[0][0] > r[2][2] {
        let s = (1.0 + r[0][0] - r[1][1] - r[2][2]).max(0.0).sqrt() * 2.0;
        (
            (r[2][1] - r[1][2]) / s,
            0.25 * s,
            (r[0][1] + r[1][0]) / s,
            (r[0][2] + r[2][0]) / s,
        )
    } else if r[1][1] > r[2][2] {
        let s = (1.0 + r[1][1] - r[0][0] - r[2][2]).max(0.0).sqrt() * 2.0;
        (
            (r[0][2] - r[2][0]) / s,
            (r[0][1] + r[1][0]) / s,
            0.25 * s,
            (r[1][2] + r[2][1]) / s,
        )
    } else {
        let s = (1.0 + r[2][2] - r[0][0] - r[1][1]).max(0.0).sqrt() * 2.0;
        (
            (r[1][0] - r[0][1]) / s,
            (r[0][2] + r[2][0]) / s,
            (r[1][2] + r[2][1]) / s,
            0.25 * s,
        )
    };
    let n = (w * w + x * x + y * y + z * z).sqrt();
    if !n.is_finite() || n <= 0.0 {
        return [1.0, 0.0, 0.0, 0.0];
    }
    let sign = if w < 0.0 { -1.0 } else { 1.0 };
    [sign * w / n, sign * x / n, sign * y / n, sign * z / n]
}
