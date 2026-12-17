#![forbid(unsafe_code)]

//! Pure-Rust, zero-dependency 3D Branch-and-Bound Scan Matching (3D-BBS) global localizer.
//!
//! Reference: Aoki et al., *"3D-BBS: Global Localization for 3D Point Cloud Scan Matching
//! Using Branch-and-Bound Algorithm"*, ICRA 2024 (pinned locally at
//! `third_party/research_localization/3d_bbs`), and LingTu's wrapper
//! `src/localization/relocalization/src/localizers/bbs3d_global_localizer.{h,cpp}`.
//!
//! Key design notes vs. upstream `cpu_bbs3d`:
//! - Uses cell-center translation evaluation `(tx + 0.5) * res_l` and angular-bin midpoint
//!   evaluation with symmetric 1-cell (`{-1, 0, +1}^3`) dilation on `raw_l` (`l = 1..=max_level`,
//!   built bottom-up via `div_euclid(2)`) and on `raw_half` (`0.5 * min_level_res`, `round`-binned)
//!   at level `0`. This guarantees strict upper-bound admissibility under combined translation +
//!   rotation discretization (preventing coarse-level false pruning) while keeping level 0 sharper
//!   (`1.5 * min_level_res` symmetric width) than upstream's `2.0 * min_level_res` backward kernel.
//! - Uses Hess/Aoki's smooth `res_l` angular step across every level `0..=max_level` (no bottom-level
//!   branching spike) and lazily caches weight-collapsed rotated voxel clouds for integer-only
//!   inner scoring with descending-weight early-abort over flat packed `u64` hash sets (load `<= 0.5`).
//! - Performs a sub-millisecond local polish around the optimal leaf cell center `(tx + 0.5) * res_0`
//!   against the undilated `raw_half` grid to center the returned pose well below `min_level_res`.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, HashSet};
use std::f64::consts::PI;
use std::fs::{self, File};
use std::hash::{BuildHasher, Hasher};
use std::io::{BufReader, BufWriter, Read, Write};
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize, Ordering as AtomicOrdering};
use std::thread;
use std::time::{Duration, Instant};

use crate::math::{is_finite3, is_finite_mat3, mat3_mul, mat3_vec};
use crate::reloc_core::LtSlamPose3d;

const BBS3D_CACHE_MAGIC: &[u8; 8] = b"LTBBS3D1";
const BBS3D_CACHE_END_MAGIC: &[u8; 8] = b"LTBBS3DE";
const BBS3D_CACHE_VERSION: u32 = 1;
const MIN_FILTERED_SCAN_POINTS: usize = 20;
const MAX_ALLOWED_LEVEL: usize = 16;
const PACK_BIAS: i64 = 1 << 20;
const PACK_LIMIT: i64 = 1 << 21;
const PACK_MASK21: u64 = (1u64 << 21) - 1;
const MAX_ROT_CACHE_ENTRIES_PER_LEVEL: usize = 4096;
const POLL_MASK: u32 = 63;
const MAX_DENSE_AXIS: i64 = 4096;
const MAX_DENSE_WORDS: usize = 1_048_576; // 8 MiB upper cap per dense pyramid level.

#[derive(Default, Clone, Copy)]
struct FastU64Hasher(u64);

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
struct FastU64BuildHasher;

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
    fn failure(message: impl Into<String>, elapsed_ms: f64) -> Self {
        Self {
            elapsed_ms,
            message: message.into(),
            ..Self::default()
        }
    }

    fn cancelled_result(elapsed_ms: f64) -> Self {
        Self {
            cancelled: true,
            elapsed_ms,
            message: "bbs3d_cancelled".to_string(),
            ..Self::default()
        }
    }

    fn timed_out_result(elapsed_ms: f64) -> Self {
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
fn identity_mat4() -> [[f64; 4]; 4] {
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

#[inline]
fn rpy_to_rot(roll: f64, pitch: f64, yaw: f64) -> [[f64; 3]; 3] {
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
}

fn rot_to_quat_wxyz(r: &[[f64; 3]; 3]) -> [f64; 4] {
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

// ============================================================================
// Flat Open-Addressed Packed Voxel Set (Load Factor <= 0.5)
// ============================================================================

#[inline]
fn pack_voxel_key(ix: i64, iy: i64, iz: i64) -> Option<u64> {
    let bx = ix.wrapping_add(PACK_BIAS);
    let by = iy.wrapping_add(PACK_BIAS);
    let bz = iz.wrapping_add(PACK_BIAS);
    if (bx | by | bz) >= 0 && bx < PACK_LIMIT && by < PACK_LIMIT && bz < PACK_LIMIT {
        Some((1u64 << 63) | ((bx as u64) << 42) | ((by as u64) << 21) | (bz as u64))
    } else {
        None
    }
}

#[inline]
fn unpack_voxel_key(key: u64) -> [i64; 3] {
    let bx = ((key >> 42) & PACK_MASK21) as i64;
    let by = ((key >> 21) & PACK_MASK21) as i64;
    let bz = (key & PACK_MASK21) as i64;
    [bx - PACK_BIAS, by - PACK_BIAS, bz - PACK_BIAS]
}

#[inline]
fn hash_packed(k: u64) -> usize {
    let mut h = k.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    h ^= h >> 30;
    h = h.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    (h ^ (h >> 31)) as usize
}

/// Cache-friendly open-addressed 3D integer voxel set using non-zero packed `u64` keys
/// (21 signed bits per axis) with a `HashSet` overflow fallback for extreme extents.
#[derive(Clone, Debug)]
struct FlatVoxelSet {
    slots: Vec<u64>,
    mask: usize,
    len: usize,
    overflow: HashSet<[i64; 3]>,
}

impl FlatVoxelSet {
    fn with_capacity(expected_items: usize) -> Self {
        let cap = expected_items
            .saturating_mul(2)
            .max(64)
            .next_power_of_two();
        Self {
            slots: vec![0u64; cap],
            mask: cap - 1,
            len: 0,
            overflow: HashSet::new(),
        }
    }

    #[inline]
    fn len(&self) -> usize {
        self.len + self.overflow.len()
    }

    fn grow(&mut self) {
        let new_cap = (self.slots.len() * 2).max(64);
        let new_mask = new_cap - 1;
        let mut new_slots = vec![0u64; new_cap];
        for &key in &self.slots {
            if key == 0 {
                continue;
            }
            let mut idx = hash_packed(key) & new_mask;
            while new_slots[idx] != 0 {
                idx = (idx + 1) & new_mask;
            }
            new_slots[idx] = key;
        }
        self.slots = new_slots;
        self.mask = new_mask;
    }

    #[inline]
    fn insert(&mut self, ix: i64, iy: i64, iz: i64) -> bool {
        if let Some(key) = pack_voxel_key(ix, iy, iz) {
            if (self.len + 1) * 2 > self.slots.len() {
                self.grow();
            }
            let mut idx = hash_packed(key) & self.mask;
            loop {
                let cur = self.slots[idx];
                if cur == key {
                    return false;
                }
                if cur == 0 {
                    self.slots[idx] = key;
                    self.len += 1;
                    return true;
                }
                idx = (idx + 1) & self.mask;
            }
        } else {
            self.overflow.insert([ix, iy, iz])
        }
    }

    #[inline]
    fn contains(&self, ix: i64, iy: i64, iz: i64) -> bool {
        if let Some(key) = pack_voxel_key(ix, iy, iz) {
            let mut idx = hash_packed(key) & self.mask;
            loop {
                let cur = self.slots[idx];
                if cur == key {
                    return true;
                }
                if cur == 0 {
                    return false;
                }
                idx = (idx + 1) & self.mask;
            }
        } else {
            !self.overflow.is_empty() && self.overflow.contains(&[ix, iy, iz])
        }
    }

    fn for_each_coord<F: FnMut([i64; 3])>(&self, mut f: F) {
        for &key in &self.slots {
            if key != 0 {
                f(unpack_voxel_key(key));
            }
        }
        for &coord in &self.overflow {
            f(coord);
        }
    }
}

/// Word-aligned dense 3D bitset for fast L1/L2-resident occupancy checks and
/// separable bit-parallel `3x3x3` dilation.
#[derive(Clone, Debug)]
struct DenseBitGrid {
    min_x: i64,
    min_y: i64,
    min_z: i64,
    sx: u64,
    sy: u64,
    sz: u64,
    words_per_z: usize,
    bits: Vec<u64>,
}

impl DenseBitGrid {
    fn try_new(
        min_x: i64,
        max_x: i64,
        min_y: i64,
        max_y: i64,
        min_z: i64,
        max_z: i64,
    ) -> Option<Self> {
        if min_x > max_x || min_y > max_y || min_z > max_z {
            return None;
        }
        let sx = max_x.checked_sub(min_x)?.checked_add(1)?;
        let sy = max_y.checked_sub(min_y)?.checked_add(1)?;
        let sz = max_z.checked_sub(min_z)?.checked_add(1)?;
        if sx > MAX_DENSE_AXIS || sy > MAX_DENSE_AXIS || sz > MAX_DENSE_AXIS {
            return None;
        }
        let words_per_z = (sz as usize).div_ceil(64);
        let total_words = (sx as usize)
            .checked_mul(sy as usize)?
            .checked_mul(words_per_z)?;
        if total_words > MAX_DENSE_WORDS {
            return None;
        }
        Some(Self {
            min_x,
            min_y,
            min_z,
            sx: sx as u64,
            sy: sy as u64,
            sz: sz as u64,
            words_per_z,
            bits: vec![0u64; total_words],
        })
    }

    #[inline(always)]
    fn insert(&mut self, ix: i64, iy: i64, iz: i64) {
        let rx = (ix - self.min_x) as u64;
        let ry = (iy - self.min_y) as u64;
        let rz = (iz - self.min_z) as u64;
        if rx < self.sx && ry < self.sy && rz < self.sz {
            let col = (rx * self.sy + ry) as usize;
            self.bits[col * self.words_per_z + (rz as usize >> 6)] |= 1u64 << (rz & 63);
        }
    }

    #[inline(always)]
    fn contains(&self, ix: i64, iy: i64, iz: i64) -> bool {
        let rx = (ix - self.min_x) as u64;
        let ry = (iy - self.min_y) as u64;
        let rz = (iz - self.min_z) as u64;
        if rx >= self.sx || ry >= self.sy || rz >= self.sz {
            return false;
        }
        let col = (rx * self.sy + ry) as usize;
        let word = self.bits[col * self.words_per_z + (rz as usize >> 6)];
        ((word >> (rz & 63)) & 1) != 0
    }

    /// Separable bit-parallel symmetric `{-1, 0, +1}^3` dilation (9 bitwise ops per 64 Z-cells).
    fn dilate_3x3x3(&self) -> Option<Self> {
        let out_sx = self.sx + 2;
        let out_sy = self.sy + 2;
        let out_sz = self.sz + 2;
        let out_wpz = (out_sz as usize).div_ceil(64);
        let total = (out_sx as usize)
            .checked_mul(out_sy as usize)?
            .checked_mul(out_wpz)?;
        if total > MAX_DENSE_WORDS {
            return None;
        }

        let in_sx = self.sx as usize;
        let in_sy = self.sy as usize;
        let in_wpz = self.words_per_z;
        let o_sy = out_sy as usize;
        let o_sx = out_sx as usize;

        // Pass 1 (Z): shift raw bit `rz` into `rz_out = rz + 1` and spread to `{rz, rz+1, rz+2}`.
        let mut z_dil = vec![0u64; in_sx * in_sy * out_wpz];
        for col in 0..(in_sx * in_sy) {
            let src_base = col * in_wpz;
            let dst_base = col * out_wpz;
            for wi in 0..in_wpz {
                let w = self.bits[src_base + wi];
                if w == 0 {
                    continue;
                }
                z_dil[dst_base + wi] |= w | (w << 1) | (w << 2);
                let carry = (w >> 63) | (w >> 62);
                if carry != 0 {
                    z_dil[dst_base + wi + 1] |= carry;
                }
            }
        }

        // Pass 2 (Y): spread each input `(x, y)` into `(x, y..=y+2)` in `zy_dil`.
        let mut zy_dil = vec![0u64; in_sx * o_sy * out_wpz];
        for x in 0..in_sx {
            let src_row = x * in_sy * out_wpz;
            let dst_row = x * o_sy * out_wpz;
            for y in 0..in_sy {
                let sb = src_row + y * out_wpz;
                for wi in 0..out_wpz {
                    let v = z_dil[sb + wi];
                    if v == 0 {
                        continue;
                    }
                    zy_dil[dst_row + y * out_wpz + wi] |= v;
                    zy_dil[dst_row + (y + 1) * out_wpz + wi] |= v;
                    zy_dil[dst_row + (y + 2) * out_wpz + wi] |= v;
                }
            }
        }
        drop(z_dil);

        // Pass 3 (X): spread each `zy_dil` row `x` into `out` rows `x..=x+2`.
        let mut out_bits = vec![0u64; o_sx * o_sy * out_wpz];
        let row_words = o_sy * out_wpz;
        for x in 0..in_sx {
            let sb = x * row_words;
            for k in 0..row_words {
                let v = zy_dil[sb + k];
                if v == 0 {
                    continue;
                }
                out_bits[sb + k] |= v;
                out_bits[sb + row_words + k] |= v;
                out_bits[sb + 2 * row_words + k] |= v;
            }
        }

        Some(Self {
            min_x: self.min_x - 1,
            min_y: self.min_y - 1,
            min_z: self.min_z - 1,
            sx: out_sx,
            sy: out_sy,
            sz: out_sz,
            words_per_z: out_wpz,
            bits: out_bits,
        })
    }

    fn coarsen_div2(&self) -> Self {
        let next_min_x = self.min_x.div_euclid(2);
        let next_max_x = (self.min_x + self.sx as i64 - 1).div_euclid(2);
        let next_min_y = self.min_y.div_euclid(2);
        let next_max_y = (self.min_y + self.sy as i64 - 1).div_euclid(2);
        let next_min_z = self.min_z.div_euclid(2);
        let next_max_z = (self.min_z + self.sz as i64 - 1).div_euclid(2);
        let mut out = DenseBitGrid::try_new(
            next_min_x, next_max_x, next_min_y, next_max_y, next_min_z, next_max_z,
        )
        .expect("coarsened dense grid cannot exceed parent size");

        let in_sx = self.sx as usize;
        let in_sy = self.sy as usize;
        let wpz = self.words_per_z;
        for rx in 0..in_sx {
            let nx = (self.min_x + rx as i64).div_euclid(2);
            for ry in 0..in_sy {
                let ny = (self.min_y + ry as i64).div_euclid(2);
                let base = (rx * in_sy + ry) * wpz;
                for wi in 0..wpz {
                    let mut w = self.bits[base + wi];
                    if w == 0 {
                        continue;
                    }
                    let z_base = self.min_z + (wi as i64) * 64;
                    while w != 0 {
                        let bit = w.trailing_zeros() as i64;
                        w &= w - 1;
                        out.insert(nx, ny, (z_base + bit).div_euclid(2));
                    }
                }
            }
        }
        out
    }

    fn to_sparse(&self) -> FlatVoxelSet {
        let mut set = FlatVoxelSet::with_capacity(1024);
        let in_sx = self.sx as usize;
        let in_sy = self.sy as usize;
        let wpz = self.words_per_z;
        for rx in 0..in_sx {
            let ix = self.min_x + rx as i64;
            for ry in 0..in_sy {
                let iy = self.min_y + ry as i64;
                let base = (rx * in_sy + ry) * wpz;
                for wi in 0..wpz {
                    let mut w = self.bits[base + wi];
                    let z_base = self.min_z + (wi as i64) * 64;
                    while w != 0 {
                        let bit = w.trailing_zeros() as i64;
                        w &= w - 1;
                        set.insert(ix, iy, z_base + bit);
                    }
                }
            }
        }
        set
    }
}

#[derive(Clone, Debug)]
enum VoxelGrid {
    Dense(DenseBitGrid),
    Sparse(FlatVoxelSet),
}

impl VoxelGrid {
    #[inline(always)]
    fn contains(&self, ix: i64, iy: i64, iz: i64) -> bool {
        match self {
            Self::Dense(d) => d.contains(ix, iy, iz),
            Self::Sparse(s) => s.contains(ix, iy, iz),
        }
    }

    fn dilate_3x3x3(&self) -> Self {
        match self {
            Self::Dense(d) => match d.dilate_3x3x3() {
                Some(dil) => Self::Dense(dil),
                None => Self::Sparse(dilate_symmetric_3x3x3(&d.to_sparse())),
            },
            Self::Sparse(s) => Self::Sparse(dilate_symmetric_3x3x3(s)),
        }
    }

    fn coarsen_div2(&self) -> Self {
        match self {
            Self::Dense(d) => Self::Dense(d.coarsen_div2()),
            Self::Sparse(s) => {
                let mut raw_next = FlatVoxelSet::with_capacity((s.len() / 2).max(64));
                s.for_each_coord(|[ix, iy, iz]| {
                    raw_next.insert(ix.div_euclid(2), iy.div_euclid(2), iz.div_euclid(2));
                });
                Self::Sparse(raw_next)
            }
        }
    }
}

/// Symmetric 1-cell (`{-1, 0, +1}^3`) dilation providing strict upper-bound admissibility
/// under combined cell-center translation and midpoint rotation discretization.
fn dilate_symmetric_3x3x3(raw: &FlatVoxelSet) -> FlatVoxelSet {
    let mut out = FlatVoxelSet::with_capacity(raw.len().saturating_mul(4));
    raw.for_each_coord(|[x, y, z]| {
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    out.insert(x + dx, y + dy, z + dz);
                }
            }
        }
    });
    out
}

// ============================================================================
// Pyramid & Branch-and-Bound Internal Data Structures
// ============================================================================

#[derive(Clone, Debug)]
struct PyramidData {
    /// Grid origin aligned to an integer multiple of `res[max_level]`, keeping shifted
    /// integer voxel indices centered near zero even for large UTM/global coordinates.
    origin_xyz: [f64; 3],
    /// Target map bounding box in map coordinates.
    map_min: [f64; 3],
    map_max: [f64; 3],
    /// Translation search range in map coordinates (defaults to map bbox +- margin).
    search_min: [f64; 3],
    search_max: [f64; 3],
    /// Resolution per level: `res[l] = min_level_res * 2^l`.
    resolutions: Vec<f64>,
    /// Occupancy lookup grids for levels `0..=max_level`:
    /// - `levels[0]` is `dilate_3x3x3(raw_half)` at `0.5 * min_level_res` (`round` binning).
    /// - `levels[l]` (`l >= 1`) is `dilate_3x3x3(raw_l)` at `res[l]` (`floor` binning).
    levels: Vec<VoxelGrid>,
    /// Undilated half-resolution (`0.5 * min_level_res`, `round`-binned) grid for final local polish.
    raw_half: VoxelGrid,
}

#[derive(Clone, Copy, Debug)]
struct LevelAngularInfo {
    /// Subdivision factor relative to parent level (`[roll, pitch, yaw]`).
    num_div: [u32; 3],
    /// Angular bin width at this level (`[roll, pitch, yaw]`, radians).
    step: [f64; 3],
    /// Lower bound of each angular range (`[roll_min, pitch_min, yaw_min]`).
    min_rpy: [f64; 3],
}

impl LevelAngularInfo {
    #[inline]
    fn angles(&self, roll_idx: u32, pitch_idx: u32, yaw_idx: u32) -> [f64; 3] {
        [
            self.min_rpy[0] + (roll_idx as f64 + 0.5) * self.step[0],
            self.min_rpy[1] + (pitch_idx as f64 + 0.5) * self.step[1],
            self.min_rpy[2] + (yaw_idx as f64 + 0.5) * self.step[2],
        ]
    }
}

#[inline(always)]
fn fast_floor_i64(v: f64) -> i64 {
    let i = v as i64;
    i - i64::from(v < i as f64)
}

#[derive(Clone, Copy, Debug)]
struct WeightedVoxel {
    x: i32,
    y: i32,
    z: i32,
    weight: u32,
}

/// Compact 16-byte vertical Z-column bitmask for bit-parallel `count_ones` scoring when
/// `DenseBitGrid::words_per_z == 1` and scan Z-span `< 64`. Preserves `(x, y)` spatial
/// order within multi-point (`count >= 2`) and single-point (`count == 1`) buckets so
/// `bits[rx * sy + ry]` streams sequentially through L1/L2 cache lines.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
struct ZColumn {
    z_mask: u64,
    x: i16,
    y: i16,
    count: u32,
}

#[derive(Clone, Debug)]
struct RotatedCloud {
    voxels: Vec<WeightedVoxel>,
    z_cols: Vec<ZColumn>,
    min_z: i64,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct SearchNode {
    score: u32,
    level: u8,
    tx: i32,
    ty: i32,
    tz: i32,
    roll: u32,
    pitch: u32,
    yaw: u32,
}

impl Ord for SearchNode {
    fn cmp(&self, other: &Self) -> Ordering {
        // Best-first max-heap by upper-bound score; break ties by preferring LOWER level
        // to plunge quickly to leaves and raise the pruning threshold early.
        self.score
            .cmp(&other.score)
            .then_with(|| other.level.cmp(&self.level))
            .then_with(|| other.tx.cmp(&self.tx))
            .then_with(|| other.ty.cmp(&self.ty))
            .then_with(|| other.tz.cmp(&self.tz))
            .then_with(|| other.yaw.cmp(&self.yaw))
            .then_with(|| other.pitch.cmp(&self.pitch))
            .then_with(|| other.roll.cmp(&self.roll))
    }
}

impl PartialOrd for SearchNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

struct SearchContext<'a> {
    pyramid: &'a PyramidData,
    src_pts: &'a [[f64; 3]],
    total_weight: u32,
    ang_info: &'a [LevelAngularInfo],
    valid_min: &'a [[i32; 3]],
    valid_max: &'a [[i32; 3]],
    deadline: Option<Instant>,
    cancel: Option<&'a AtomicBool>,
    shared_best: &'a AtomicU32,
    timed_out: &'a AtomicBool,
    cancelled: &'a AtomicBool,
}

impl<'a> SearchContext<'a> {
    #[inline]
    fn check_stop(&self) -> bool {
        if self.cancelled.load(AtomicOrdering::Relaxed)
            || self.timed_out.load(AtomicOrdering::Relaxed)
        {
            return true;
        }
        if let Some(flag) = self.cancel {
            if flag.load(AtomicOrdering::Acquire) {
                self.cancelled.store(true, AtomicOrdering::Release);
                return true;
            }
        }
        if let Some(dl) = self.deadline {
            if Instant::now() >= dl {
                self.timed_out.store(true, AtomicOrdering::Release);
                return true;
            }
        }
        false
    }
}

#[inline]
fn pack_rot_key(r: u32, p: u32, y: u32) -> u64 {
    ((r as u64) << 42) | ((p as u64) << 21) | (y as u64)
}

struct RotationCache {
    per_level: Vec<HashMap<u64, RotatedCloud, FastU64BuildHasher>>,
    use_z_cols: Vec<bool>,
    scratch_packed: Vec<u64>,
    scratch_fallback: Vec<[i64; 3]>,
}

impl RotationCache {
    fn new(pyramid: &PyramidData, scan_len: usize) -> Self {
        let num_levels = pyramid.levels.len();
        let use_z_cols = pyramid
            .levels
            .iter()
            .map(|g| matches!(g, VoxelGrid::Dense(d) if d.words_per_z == 1))
            .collect();
        Self {
            per_level: (0..num_levels)
                .map(|_| HashMap::with_hasher(FastU64BuildHasher))
                .collect(),
            use_z_cols,
            scratch_packed: Vec::with_capacity(scan_len),
            scratch_fallback: Vec::new(),
        }
    }

    fn get_or_build(
        &mut self,
        level: usize,
        key: (u32, u32, u32),
        ang_info: &LevelAngularInfo,
        res_level: f64,
        src_pts: &[[f64; 3]],
    ) -> &RotatedCloud {
        let packed_key = pack_rot_key(key.0, key.1, key.2);
        let map = &mut self.per_level[level];
        if map.len() >= MAX_ROT_CACHE_ENTRIES_PER_LEVEL && !map.contains_key(&packed_key) {
            map.clear();
        }
        let build_z_cols = self.use_z_cols[level];
        let scratch_packed = &mut self.scratch_packed;
        let scratch_fallback = &mut self.scratch_fallback;
        map.entry(packed_key).or_insert_with(|| {
            quantize_rotated_scan(
                level,
                ang_info.angles(key.0, key.1, key.2),
                res_level,
                src_pts,
                build_z_cols,
                scratch_packed,
                scratch_fallback,
            )
        })
    }
}

fn quantize_rotated_scan(
    level: usize,
    rpy: [f64; 3],
    res_level: f64,
    src_pts: &[[f64; 3]],
    build_z_cols: bool,
    scratch_packed: &mut Vec<u64>,
    scratch_fallback: &mut Vec<[i64; 3]>,
) -> RotatedCloud {
    let rot = rpy_to_rot(rpy[0], rpy[1], rpy[2]);
    // Level 0 indexes `levels[0]` at `half_res = 0.5 * res_0` (`round` binning):
    //   floor((r + (tx + 0.5) * res_0) / (0.5 * res_0) + 0.5)
    //     = floor(r / (0.5 * res_0) + 1.5) + 2 * tx
    // Levels >= 1 index `levels[l]` at `res_l` (`floor` binning):
    //   floor((r + (tx + 0.5) * res_l) / res_l) = floor(r / res_l + 0.5) + tx
    let (inv_res, bias) = if level == 0 {
        (2.0 / res_level, 1.5)
    } else {
        (1.0 / res_level, 0.5)
    };
    let srot = [
        [rot[0][0] * inv_res, rot[0][1] * inv_res, rot[0][2] * inv_res],
        [rot[1][0] * inv_res, rot[1][1] * inv_res, rot[1][2] * inv_res],
        [rot[2][0] * inv_res, rot[2][1] * inv_res, rot[2][2] * inv_res],
    ];

    scratch_packed.clear();
    scratch_fallback.clear();
    scratch_packed.reserve(src_pts.len());
    let mut all_packed = true;
    let mut min_x = i64::MAX;
    let mut max_x = i64::MIN;
    let mut min_y = i64::MAX;
    let mut max_y = i64::MIN;
    let mut min_z = i64::MAX;
    let mut max_z = i64::MIN;

    for &p in src_pts {
        let ix = fast_floor_i64(srot[0][0] * p[0] + srot[0][1] * p[1] + srot[0][2] * p[2] + bias);
        let iy = fast_floor_i64(srot[1][0] * p[0] + srot[1][1] * p[1] + srot[1][2] * p[2] + bias);
        let iz = fast_floor_i64(srot[2][0] * p[0] + srot[2][1] * p[1] + srot[2][2] * p[2] + bias);
        min_x = min_x.min(ix);
        max_x = max_x.max(ix);
        min_y = min_y.min(iy);
        max_y = max_y.max(iy);
        min_z = min_z.min(iz);
        max_z = max_z.max(iz);
        if all_packed {
            if let Some(k) = pack_voxel_key(ix, iy, iz) {
                scratch_packed.push(k);
                continue;
            }
            all_packed = false;
            scratch_fallback.reserve(src_pts.len());
            for &pk in scratch_packed.iter() {
                scratch_fallback.push(unpack_voxel_key(pk));
            }
            scratch_packed.clear();
        }
        scratch_fallback.push([ix, iy, iz]);
    }

    let can_z_cols = build_z_cols
        && !src_pts.is_empty()
        && (max_z - min_z) < 64
        && min_x >= i16::MIN as i64
        && max_x <= i16::MAX as i64
        && min_y >= i16::MIN as i64
        && max_y <= i16::MAX as i64;

    let init_cap = if level == 0 { src_pts.len() } else { 64 };
    let mut max_weight = 1u32;

    if all_packed {
        scratch_packed.sort_unstable();
        if can_z_cols {
            // Single-pass collapse into vertical `(x, y)` ZColumns with zero secondary Vecs.
            // Only keep `z_cols` when vertical compression >= 20% (avoids popcnt overhead on
            // flat single-point clouds while accelerating vertical wall/pillar levels).
            let mut z_overflow = false;
            let mut unique_voxels = 0usize;
            let mut z_cols = Vec::with_capacity(init_cap / 2 + 1);
            let mut cur_xy_key = u64::MAX;
            let mut cur_x = 0i16;
            let mut cur_y = 0i16;
            let mut masks = [0u64; 4];
            let mut iter = scratch_packed.iter();
            if let Some(&first) = iter.next() {
                let mut cur = first;
                let mut weight = 1u32;
                let flush_col = |x: i16, y: i16, masks: &mut [u64; 4], out: &mut Vec<ZColumn>| {
                    for m in masks.iter_mut() {
                        let mask = *m;
                        if mask != 0 {
                            out.push(ZColumn {
                                z_mask: mask,
                                x,
                                y,
                                count: mask.count_ones(),
                            });
                            *m = 0;
                        }
                    }
                };
                let mut push_voxel = |key: u64, w: u32| {
                    unique_voxels += 1;
                    if w > 4 {
                        z_overflow = true;
                        return;
                    }
                    let xy_key = key >> 21;
                    let [x, y, z] = unpack_voxel_key(key);
                    if xy_key != cur_xy_key {
                        if cur_xy_key != u64::MAX {
                            flush_col(cur_x, cur_y, &mut masks, &mut z_cols);
                        }
                        cur_xy_key = xy_key;
                        cur_x = x as i16;
                        cur_y = y as i16;
                    }
                    let bit = 1u64 << ((z - min_z) as u32);
                    for layer in 0..(w as usize) {
                        masks[layer] |= bit;
                    }
                };
                for &next in iter {
                    if next == cur {
                        weight += 1;
                    } else {
                        push_voxel(cur, weight);
                        cur = next;
                        weight = 1;
                    }
                }
                push_voxel(cur, weight);
                if cur_xy_key != u64::MAX && !z_overflow {
                    flush_col(cur_x, cur_y, &mut masks, &mut z_cols);
                }
            }
            if !z_overflow && z_cols.len() * 5 <= unique_voxels * 4 {
                // In-place partition `count >= 2` walls to front (zero allocations) and sort
                // only that short prefix descending by column point count.
                let mut split = 0usize;
                for i in 0..z_cols.len() {
                    if z_cols[i].count >= 2 {
                        z_cols.swap(split, i);
                        split += 1;
                    }
                }
                if split > 1 {
                    z_cols[..split].sort_unstable_by(|a, b| b.count.cmp(&a.count));
                }
                return RotatedCloud {
                    voxels: Vec::new(),
                    z_cols,
                    min_z,
                };
            }
        }

        let mut collapsed = Vec::with_capacity(init_cap);
        let mut iter = scratch_packed.iter();
        if let Some(&first) = iter.next() {
            let mut cur = first;
            let mut weight = 1u32;
            for &next in iter {
                if next == cur {
                    weight += 1;
                } else {
                    max_weight = max_weight.max(weight);
                    let [x, y, z] = unpack_voxel_key(cur);
                    collapsed.push(WeightedVoxel {
                        x: x as i32,
                        y: y as i32,
                        z: z as i32,
                        weight,
                    });
                    cur = next;
                    weight = 1;
                }
            }
            max_weight = max_weight.max(weight);
            let [x, y, z] = unpack_voxel_key(cur);
            collapsed.push(WeightedVoxel {
                x: x as i32,
                y: y as i32,
                z: z as i32,
                weight,
            });
        }
        if max_weight > 1 {
            collapsed.sort_unstable_by(|a, b| b.weight.cmp(&a.weight));
        }
        return RotatedCloud {
            voxels: collapsed,
            z_cols: Vec::new(),
            min_z,
        };
    }

    let mut collapsed = Vec::with_capacity(init_cap);
    scratch_fallback.sort_unstable();
    let mut iter = scratch_fallback.iter();
    if let Some(&first) = iter.next() {
        let mut cur = first;
        let mut weight = 1u32;
        for &next in iter {
            if next == cur {
                weight += 1;
            } else {
                max_weight = max_weight.max(weight);
                collapsed.push(WeightedVoxel {
                    x: cur[0].clamp(i32::MIN as i64, i32::MAX as i64) as i32,
                    y: cur[1].clamp(i32::MIN as i64, i32::MAX as i64) as i32,
                    z: cur[2].clamp(i32::MIN as i64, i32::MAX as i64) as i32,
                    weight,
                });
                cur = next;
                weight = 1;
            }
        }
        max_weight = max_weight.max(weight);
        collapsed.push(WeightedVoxel {
            x: cur[0].clamp(i32::MIN as i64, i32::MAX as i64) as i32,
            y: cur[1].clamp(i32::MIN as i64, i32::MAX as i64) as i32,
            z: cur[2].clamp(i32::MIN as i64, i32::MAX as i64) as i32,
            weight,
        });
    }
    if max_weight > 1 {
        collapsed.sort_unstable_by(|a, b| b.weight.cmp(&a.weight));
    }
    RotatedCloud {
        voxels: collapsed,
        z_cols: Vec::new(),
        min_z,
    }
}

#[inline(always)]
fn score_z_cols_single_dir<const NEG: bool>(
    bits: &[u64],
    sx: u64,
    sy: u64,
    cols: &[ZColumn],
    rox: i64,
    roy: i64,
    sh: u32,
    mut misses: u32,
    max_misses: u32,
    total_weight: u32,
) -> u32 {
    for col in cols {
        let rx = (col.x as i64 + rox) as u64;
        let ry = (col.y as i64 + roy) as u64;
        if rx < sx && ry < sy {
            let mw = bits[(rx * sy + ry) as usize];
            let shifted = if NEG { mw << sh } else { mw >> sh };
            misses += col.count - (col.z_mask & shifted).count_ones();
        } else {
            misses += col.count;
        }
        if misses > max_misses {
            return 0;
        }
    }
    total_weight - misses
}

#[inline(always)]
fn score_z_cols_single(
    bits: &[u64],
    sx: u64,
    sy: u64,
    cols: &[ZColumn],
    rox: i64,
    roy: i64,
    dz: i64,
    misses: u32,
    max_misses: u32,
    total_weight: u32,
) -> u32 {
    if dz >= 64 || dz <= -64 {
        return 0;
    }
    if dz >= 0 {
        score_z_cols_single_dir::<false>(
            bits, sx, sy, cols, rox, roy, dz as u32, misses, max_misses, total_weight,
        )
    } else {
        score_z_cols_single_dir::<true>(
            bits, sx, sy, cols, rox, roy, (-dz) as u32, misses, max_misses, total_weight,
        )
    }
}

#[inline(always)]
fn score_z_cols_pair_dir<const NEG0: bool, const NEG1: bool>(
    bits: &[u64],
    sx: u64,
    sy: u64,
    cols: &[ZColumn],
    rox: i64,
    roy: i64,
    sh0: u32,
    sh1: u32,
    mut m0: u32,
    mut m1: u32,
    max_misses: u32,
    total_weight: u32,
) -> (u32, u32) {
    if m0 > max_misses {
        if m1 > max_misses {
            return (0, 0);
        }
        return (
            0,
            score_z_cols_single_dir::<NEG1>(
                bits, sx, sy, cols, rox, roy, sh1, m1, max_misses, total_weight,
            ),
        );
    }
    if m1 > max_misses {
        return (
            score_z_cols_single_dir::<NEG0>(
                bits, sx, sy, cols, rox, roy, sh0, m0, max_misses, total_weight,
            ),
            0,
        );
    }
    for (idx, col) in cols.iter().enumerate() {
        let rx = (col.x as i64 + rox) as u64;
        let ry = (col.y as i64 + roy) as u64;
        if rx < sx && ry < sy {
            let mw = bits[(rx * sy + ry) as usize];
            let w0 = if NEG0 { mw << sh0 } else { mw >> sh0 };
            let w1 = if NEG1 { mw << sh1 } else { mw >> sh1 };
            m0 += col.count - (col.z_mask & w0).count_ones();
            m1 += col.count - (col.z_mask & w1).count_ones();
        } else {
            m0 += col.count;
            m1 += col.count;
        }
        if m0 > max_misses {
            if m1 > max_misses {
                return (0, 0);
            }
            return (
                0,
                score_z_cols_single_dir::<NEG1>(
                    bits,
                    sx,
                    sy,
                    &cols[idx + 1..],
                    rox,
                    roy,
                    sh1,
                    m1,
                    max_misses,
                    total_weight,
                ),
            );
        }
        if m1 > max_misses {
            return (
                score_z_cols_single_dir::<NEG0>(
                    bits,
                    sx,
                    sy,
                    &cols[idx + 1..],
                    rox,
                    roy,
                    sh0,
                    m0,
                    max_misses,
                    total_weight,
                ),
                0,
            );
        }
    }
    (total_weight - m0, total_weight - m1)
}

#[inline]
fn score_weighted_voxels(
    grid: &VoxelGrid,
    cloud: &RotatedCloud,
    total_weight: u32,
    tx: i32,
    ty: i32,
    tz: i32,
    shift_scale: i64,
    min_needed: u32,
) -> u32 {
    if total_weight < min_needed {
        return 0;
    }
    let max_misses = total_weight - min_needed;
    let ox = (tx as i64) * shift_scale;
    let oy = (ty as i64) * shift_scale;
    let oz = (tz as i64) * shift_scale;
    let mut misses = 0u32;
    match grid {
        VoxelGrid::Dense(d) => {
            let rox = ox - d.min_x;
            let roy = oy - d.min_y;
            let roz = oz - d.min_z;
            let sx = d.sx;
            let sy = d.sy;
            let sz = d.sz;
            let bits = &d.bits;
            if d.words_per_z == 1 {
                if !cloud.z_cols.is_empty() {
                    return score_z_cols_single(
                        bits,
                        sx,
                        sy,
                        &cloud.z_cols,
                        rox,
                        roy,
                        roz + cloud.min_z,
                        0,
                        max_misses,
                        total_weight,
                    );
                }
                for v in &cloud.voxels {
                    let rx = (v.x as i64 + rox) as u64;
                    let ry = (v.y as i64 + roy) as u64;
                    let rz = (v.z as i64 + roz) as u64;
                    let hit = rx < sx
                        && ry < sy
                        && rz < sz
                        && (((bits[(rx * sy + ry) as usize] >> rz) & 1) != 0);
                    if !hit {
                        misses += v.weight;
                        if misses > max_misses {
                            return 0;
                        }
                    }
                }
            } else {
                let wpz = d.words_per_z;
                for v in &cloud.voxels {
                    let rx = (v.x as i64 + rox) as u64;
                    let ry = (v.y as i64 + roy) as u64;
                    let rz = (v.z as i64 + roz) as u64;
                    let hit = rx < sx
                        && ry < sy
                        && rz < sz
                        && (((bits[(rx * sy + ry) as usize * wpz + (rz as usize >> 6)]
                            >> (rz & 63))
                            & 1)
                            != 0);
                    if !hit {
                        misses += v.weight;
                        if misses > max_misses {
                            return 0;
                        }
                    }
                }
            }
        }
        VoxelGrid::Sparse(s) => {
            for v in &cloud.voxels {
                if !s.contains(v.x as i64 + ox, v.y as i64 + oy, v.z as i64 + oz) {
                    misses += v.weight;
                    if misses > max_misses {
                        return 0;
                    }
                }
            }
        }
    }
    total_weight - misses
}

/// Score two Z-adjacent children (`base_t[2]` and `base_t[2] + 1`) sharing `(base_t[0], base_t[1])`
/// with a single `u64` Z-column word load per voxel when `words_per_z == 1`.
#[inline]
fn score_z_pair_dense_w1(
    d: &DenseBitGrid,
    cloud: &RotatedCloud,
    total_weight: u32,
    base_t: [i32; 3],
    shift_scale: i64,
    min_needed: u32,
) -> (u32, u32) {
    if total_weight < min_needed {
        return (0, 0);
    }
    let max_misses = total_weight - min_needed;
    let rox = (base_t[0] as i64) * shift_scale - d.min_x;
    let roy = (base_t[1] as i64) * shift_scale - d.min_y;
    let roz0 = (base_t[2] as i64) * shift_scale - d.min_z;
    let roz1 = roz0 + shift_scale;
    let sx = d.sx;
    let sy = d.sy;
    let sz = d.sz;
    let bits = &d.bits;

    if !cloud.z_cols.is_empty() {
        let dz0 = roz0 + cloud.min_z;
        let dz1 = roz1 + cloud.min_z;
        let ok0 = dz0 > -64 && dz0 < 64;
        let ok1 = dz1 > -64 && dz1 < 64;
        return match (ok0, ok1) {
            (false, false) => (0, 0),
            (true, false) => (
                score_z_cols_single(bits, sx, sy, &cloud.z_cols, rox, roy, dz0, 0, max_misses, total_weight),
                0,
            ),
            (false, true) => (
                0,
                score_z_cols_single(bits, sx, sy, &cloud.z_cols, rox, roy, dz1, 0, max_misses, total_weight),
            ),
            (true, true) => match (dz0 < 0, dz1 < 0) {
                (false, false) => score_z_cols_pair_dir::<false, false>(
                    bits, sx, sy, &cloud.z_cols, rox, roy, dz0 as u32, dz1 as u32, 0, 0, max_misses, total_weight,
                ),
                (true, false) => score_z_cols_pair_dir::<true, false>(
                    bits, sx, sy, &cloud.z_cols, rox, roy, (-dz0) as u32, dz1 as u32, 0, 0, max_misses, total_weight,
                ),
                (true, true) => score_z_cols_pair_dir::<true, true>(
                    bits, sx, sy, &cloud.z_cols, rox, roy, (-dz0) as u32, (-dz1) as u32, 0, 0, max_misses, total_weight,
                ),
                (false, true) => score_z_cols_pair_dir::<false, true>(
                    bits, sx, sy, &cloud.z_cols, rox, roy, dz0 as u32, (-dz1) as u32, 0, 0, max_misses, total_weight,
                ),
            },
        };
    }

    let voxels = &cloud.voxels;
    let mut m0 = 0u32;
    let mut m1 = 0u32;
    for (idx, v) in voxels.iter().enumerate() {
        let rx = (v.x as i64 + rox) as u64;
        let ry = (v.y as i64 + roy) as u64;
        if rx < sx && ry < sy {
            let word = bits[(rx * sy + ry) as usize];
            let rz0 = (v.z as i64 + roz0) as u64;
            let rz1 = (v.z as i64 + roz1) as u64;
            if rz0 >= sz || ((word >> rz0) & 1) == 0 {
                m0 += v.weight;
            }
            if rz1 >= sz || ((word >> rz1) & 1) == 0 {
                m1 += v.weight;
            }
        } else {
            m0 += v.weight;
            m1 += v.weight;
        }
        if m0 > max_misses {
            if m1 > max_misses {
                return (0, 0);
            }
            for v2 in &voxels[idx + 1..] {
                let rx = (v2.x as i64 + rox) as u64;
                let ry = (v2.y as i64 + roy) as u64;
                let rz = (v2.z as i64 + roz1) as u64;
                let hit = rx < sx
                    && ry < sy
                    && rz < sz
                    && (((bits[(rx * sy + ry) as usize] >> rz) & 1) != 0);
                if !hit {
                    m1 += v2.weight;
                    if m1 > max_misses {
                        return (0, 0);
                    }
                }
            }
            return (0, total_weight - m1);
        }
        if m1 > max_misses {
            for v2 in &voxels[idx + 1..] {
                let rx = (v2.x as i64 + rox) as u64;
                let ry = (v2.y as i64 + roy) as u64;
                let rz = (v2.z as i64 + roz0) as u64;
                let hit = rx < sx
                    && ry < sy
                    && rz < sz
                    && (((bits[(rx * sy + ry) as usize] >> rz) & 1) != 0);
                if !hit {
                    m0 += v2.weight;
                    if m0 > max_misses {
                        return (0, 0);
                    }
                }
            }
            return (total_weight - m0, 0);
        }
    }
    (total_weight - m0, total_weight - m1)
}

fn expand_node(
    node: SearchNode,
    ctx: &SearchContext<'_>,
    cache: &mut RotationCache,
    queue: &mut BinaryHeap<SearchNode>,
    local_best: &mut Option<SearchNode>,
) {
    let child_level = (node.level as usize) - 1;
    let ang = &ctx.ang_info[child_level];
    let grid = &ctx.pyramid.levels[child_level];
    let res = ctx.pyramid.resolutions[child_level];
    let shift_scale = if child_level == 0 { 2 } else { 1 };

    let vmin = ctx.valid_min[child_level];
    let vmax = ctx.valid_max[child_level];
    let base_tx = node.tx.saturating_mul(2);
    let base_ty = node.ty.saturating_mul(2);
    let base_tz = node.tz.saturating_mul(2);

    // Collect valid XY columns and Z-pair mask overlapping the search bounding box.
    let z0_valid = base_tz >= vmin[2] && base_tz <= vmax[2];
    let z1_valid = (base_tz + 1) >= vmin[2] && (base_tz + 1) <= vmax[2];
    if !z0_valid && !z1_valid {
        return;
    }
    let mut xy_cols = [[0i32; 2]; 4];
    let mut n_xy = 0usize;
    for dx in 0..=1 {
        let cx = base_tx + dx;
        if cx < vmin[0] || cx > vmax[0] {
            continue;
        }
        for dy in 0..=1 {
            let cy_t = base_ty + dy;
            if cy_t < vmin[1] || cy_t > vmax[1] {
                continue;
            }
            xy_cols[n_xy] = [cx, cy_t];
            n_xy += 1;
        }
    }
    if n_xy == 0 {
        return;
    }

    let base_r = node.roll * ang.num_div[0];
    let base_p = node.pitch * ang.num_div[1];
    let base_y = node.yaw * ang.num_div[2];
    let dense_w1 = match grid {
        VoxelGrid::Dense(d) if d.words_per_z == 1 && z0_valid && z1_valid => Some(d),
        _ => None,
    };

    let mut record_child = |score: u32,
                            cx: i32,
                            cy_t: i32,
                            cz: i32,
                            cr: u32,
                            cp: u32,
                            cy: u32,
                            min_needed: &mut u32|
     -> bool {
        if score < *min_needed {
            return false;
        }
        let child = SearchNode {
            score,
            level: child_level as u8,
            tx: cx,
            ty: cy_t,
            tz: cz,
            roll: cr,
            pitch: cp,
            yaw: cy,
        };
        if child_level == 0 {
            // Raise the global pruning bound immediately upon hitting a better leaf.
            let prev = ctx.shared_best.fetch_max(score, AtomicOrdering::AcqRel);
            if score > prev {
                *local_best = Some(child);
            }
            *min_needed = ctx
                .shared_best
                .load(AtomicOrdering::Relaxed)
                .saturating_add(1);
            return node.score < *min_needed;
        }
        queue.push(child);
        false
    };

    for dr in 0..ang.num_div[0] {
        let cr = base_r + dr;
        for dp in 0..ang.num_div[1] {
            let cp = base_p + dp;
            for dy in 0..ang.num_div[2] {
                let cy = base_y + dy;
                let mut min_needed = ctx
                    .shared_best
                    .load(AtomicOrdering::Relaxed)
                    .saturating_add(1);
                if node.score < min_needed {
                    return;
                }
                let voxels = cache.get_or_build(child_level, (cr, cp, cy), ang, res, ctx.src_pts);
                if let Some(d) = dense_w1 {
                    for &[cx, cy_t] in &xy_cols[..n_xy] {
                        let (s0, s1) = score_z_pair_dense_w1(
                            d,
                            voxels,
                            ctx.total_weight,
                            [cx, cy_t, base_tz],
                            shift_scale,
                            min_needed,
                        );
                        if record_child(s0, cx, cy_t, base_tz, cr, cp, cy, &mut min_needed) {
                            return;
                        }
                        if record_child(s1, cx, cy_t, base_tz + 1, cr, cp, cy, &mut min_needed) {
                            return;
                        }
                    }
                } else {
                    for &[cx, cy_t] in &xy_cols[..n_xy] {
                        if z0_valid {
                            let s0 = score_weighted_voxels(
                                grid,
                                voxels,
                                ctx.total_weight,
                                cx,
                                cy_t,
                                base_tz,
                                shift_scale,
                                min_needed,
                            );
                            if record_child(s0, cx, cy_t, base_tz, cr, cp, cy, &mut min_needed) {
                                return;
                            }
                        }
                        if z1_valid {
                            let s1 = score_weighted_voxels(
                                grid,
                                voxels,
                                ctx.total_weight,
                                cx,
                                cy_t,
                                base_tz + 1,
                                shift_scale,
                                min_needed,
                            );
                            if record_child(
                                s1,
                                cx,
                                cy_t,
                                base_tz + 1,
                                cr,
                                cp,
                                cy,
                                &mut min_needed,
                            ) {
                                return;
                            }
                        }
                    }
                }
            }
        }
    }
}

#[inline]
fn bump_progress(progress: Option<&AtomicU32>, permille: u32) {
    if let Some(p) = progress {
        p.fetch_max(permille.min(1000), AtomicOrdering::Relaxed);
    }
}

struct BnbProgress<'a> {
    progress: &'a AtomicU32,
    worker_top: &'a [AtomicU32],
    initial_gap: u32,
    start: Instant,
    timeout_ms: u64,
}

impl<'a> BnbProgress<'a> {
    #[inline]
    fn update(&self, worker_idx: usize, top_score: u32, shared_best: u32) {
        self.worker_top[worker_idx].store(top_score, AtomicOrdering::Relaxed);
        let global_upper = self
            .worker_top
            .iter()
            .map(|slot| slot.load(AtomicOrdering::Relaxed))
            .max()
            .unwrap_or(0);
        let rem_gap = global_upper.saturating_sub(shared_best);
        let gap_frac = (1.0 - rem_gap as f64 / self.initial_gap as f64).clamp(0.0, 1.0);
        let time_frac = if self.timeout_ms > 0 {
            (self.start.elapsed().as_secs_f64() * 1e3 / self.timeout_ms as f64).clamp(0.0, 0.95)
        } else {
            0.0
        };
        let permille = 350 + (590.0 * gap_frac.max(time_frac)) as u32;
        self.progress
            .fetch_max(permille.min(940), AtomicOrdering::Relaxed);
    }

    #[inline]
    fn finish_worker(&self, worker_idx: usize, shared_best: u32) {
        self.update(worker_idx, 0, shared_best);
    }
}

fn run_bnb_worker(
    mut queue: BinaryHeap<SearchNode>,
    ctx: &SearchContext<'_>,
    cache: &mut RotationCache,
    bnb_progress: Option<(&BnbProgress<'_>, usize)>,
) -> Option<SearchNode> {
    let mut local_best: Option<SearchNode> = None;
    let mut pops = 0u32;

    while let Some(node) = queue.pop() {
        pops = pops.wrapping_add(1);
        let current_best = ctx.shared_best.load(AtomicOrdering::Relaxed);
        if (pops & POLL_MASK) == 0 {
            if let Some((bp, worker_idx)) = bnb_progress {
                bp.update(worker_idx, node.score, current_best);
            }
            if ctx.check_stop() {
                break;
            }
        }

        if node.score <= current_best {
            // Queue is a max-heap on `score`; no remaining node can beat `current_best`.
            break;
        }

        if node.level == 0 {
            let prev = ctx.shared_best.fetch_max(node.score, AtomicOrdering::AcqRel);
            if node.score > prev {
                local_best = Some(node);
            }
            if node.score >= ctx.total_weight {
                break;
            }
        } else {
            expand_node(node, ctx, cache, &mut queue, &mut local_best);
            if ctx.shared_best.load(AtomicOrdering::Relaxed) >= ctx.total_weight {
                break;
            }
        }
    }

    if let Some((bp, worker_idx)) = bnb_progress {
        bp.finish_worker(worker_idx, ctx.shared_best.load(AtomicOrdering::Relaxed));
    }

    local_best
}

fn compute_angular_info(
    resolutions: &[f64],
    max_radius: f64,
    roll_pitch_margin: f64,
    yaw_min: f64,
    yaw_max: f64,
) -> Vec<LevelAngularInfo> {
    let num_levels = resolutions.len();
    let max_level = num_levels - 1;
    let safe_r_sq = (max_radius.max(1e-3)).powi(2);
    let mins = [-roll_pitch_margin, -roll_pitch_margin, yaw_min];
    let spans = [
        2.0 * roll_pitch_margin,
        2.0 * roll_pitch_margin,
        yaw_max - yaw_min,
    ];

    let mut info = vec![
        LevelAngularInfo {
            num_div: [1; 3],
            step: [0.0; 3],
            min_rpy: mins,
        };
        num_levels
    ];

    for level in (0..=max_level).rev() {
        // Hess/Aoki 3D-BBS level-dependent angular step: chord length `res_l` at `max_radius`.
        let res_l = resolutions[level];
        let ratio = ((res_l * res_l) / (2.0 * safe_r_sq)).min(1.99);
        let ori_res = (1.0 - ratio).clamp(-1.0, 1.0).acos().max(1e-3);

        let mut num_div = [1u32; 3];
        let mut step = [0.0f64; 3];
        for axis in 0..3 {
            let parent_span = if level == max_level {
                spans[axis]
            } else {
                info[level + 1].step[axis]
            };
            if parent_span <= 1e-12 || ori_res >= parent_span {
                num_div[axis] = 1;
                step[axis] = parent_span;
            } else {
                let d = (parent_span / ori_res).ceil().clamp(1.0, 100_000.0) as u32;
                num_div[axis] = d;
                step[axis] = parent_span / (d as f64);
            }
        }
        info[level] = LevelAngularInfo {
            num_div,
            step,
            min_rpy: mins,
        };
    }

    info
}

fn filter_and_level_scan(
    scan_points: &[[f64; 3]],
    config: &Bbs3dConfig,
    body_to_level: &[[f64; 3]; 3],
) -> Vec<[f64; 3]> {
    let use_range = config.source_max_range.is_finite() && config.source_max_range > 0.0;
    let max_range_sq = config.source_max_range * config.source_max_range;
    let use_voxel = config.source_voxel_size.is_finite() && config.source_voxel_size > 0.0;
    let inv_voxel = if use_voxel {
        1.0 / config.source_voxel_size
    } else {
        0.0
    };

    let mut out = Vec::with_capacity(scan_points.len().min(4096));
    let mut seen = if use_voxel {
        Some(FlatVoxelSet::with_capacity(scan_points.len().min(4096)))
    } else {
        None
    };

    for &p in scan_points {
        if !is_finite3(p) {
            continue;
        }
        if use_range {
            let r2 = p[0] * p[0] + p[1] * p[1] + p[2] * p[2];
            if r2 > max_range_sq {
                continue;
            }
        }
        let leveled = mat3_vec(body_to_level, p);
        if !is_finite3(leveled) {
            continue;
        }
        if let Some(ref mut set) = seen {
            let ix = fast_floor_i64(leveled[0] * inv_voxel);
            let iy = fast_floor_i64(leveled[1] * inv_voxel);
            let iz = fast_floor_i64(leveled[2] * inv_voxel);
            if set.insert(ix, iy, iz) {
                out.push(leveled);
            }
        } else {
            out.push(leveled);
        }
    }
    out
}

/// Local sub-voxel polish around the winning level-0 leaf using `V_0` (primary) and
/// undilated `raw_half` (tie-breaker). Never lowers `V_0` score and averages tied optima
/// to eliminate grid quantization bias.
fn polish_leaf_pose(
    pyramid: &PyramidData,
    src_pts: &[[f64; 3]],
    leaf: SearchNode,
    ang0: &LevelAngularInfo,
) -> ([f64; 3], [f64; 3], u32) {
    let res0 = pyramid.resolutions[0];
    let inv_half = 2.0 / res0;
    let v0 = &pyramid.levels[0];
    let raw_half = &pyramid.raw_half;

    let mut best_rpy = ang0.angles(leaf.roll, leaf.pitch, leaf.yaw);
    let base_t = [
        (leaf.tx as f64 + 0.5) * res0,
        (leaf.ty as f64 + 0.5) * res0,
        (leaf.tz as f64 + 0.5) * res0,
    ];

    let score_rot_t = |rot_pts: &[[f64; 3]], t: [f64; 3]| -> (u32, u32) {
        let mut s_v0 = 0u32;
        let mut s_raw = 0u32;
        for &rp in rot_pts {
            let ix = fast_floor_i64((rp[0] + t[0]) * inv_half + 0.5);
            let iy = fast_floor_i64((rp[1] + t[1]) * inv_half + 0.5);
            let iz = fast_floor_i64((rp[2] + t[2]) * inv_half + 0.5);
            if v0.contains(ix, iy, iz) {
                s_v0 += 1;
                if raw_half.contains(ix, iy, iz) {
                    s_raw += 1;
                }
            }
        }
        (s_v0, s_raw)
    };

    let rotate_pts = |rpy: [f64; 3]| -> Vec<[f64; 3]> {
        let r = rpy_to_rot(rpy[0], rpy[1], rpy[2]);
        src_pts.iter().map(|&p| mat3_vec(&r, p)).collect()
    };

    let mut rot_pts = rotate_pts(best_rpy);
    let mut best_key = score_rot_t(&rot_pts, base_t);
    let mut best_t = base_t;

    // Stage 1: 5x5x5 coarse translation sweep spanning +-0.70 * res_0.
    let stage1_step = 0.35 * res0;
    let mut tie_sum = best_t;
    let mut tie_count = 1u32;
    for dx in -2..=2 {
        for dy in -2..=2 {
            for dz in -2..=2 {
                if dx == 0 && dy == 0 && dz == 0 {
                    continue;
                }
                let cand = [
                    base_t[0] + dx as f64 * stage1_step,
                    base_t[1] + dy as f64 * stage1_step,
                    base_t[2] + dz as f64 * stage1_step,
                ];
                let sc = score_rot_t(&rot_pts, cand);
                match sc.cmp(&best_key) {
                    Ordering::Greater => {
                        best_key = sc;
                        tie_sum = cand;
                        tie_count = 1;
                    }
                    Ordering::Equal => {
                        tie_sum[0] += cand[0];
                        tie_sum[1] += cand[1];
                        tie_sum[2] += cand[2];
                        tie_count += 1;
                    }
                    Ordering::Less => {}
                }
            }
        }
    }
    let stage1_t = [
        tie_sum[0] / tie_count as f64,
        tie_sum[1] / tie_count as f64,
        tie_sum[2] / tie_count as f64,
    ];
    let stage1_sc = score_rot_t(&rot_pts, stage1_t);
    if stage1_sc >= best_key {
        best_key = stage1_sc;
        best_t = stage1_t;
    } else if tie_count == 1 {
        best_t = stage1_t;
    }

    // Stage 2: small yaw polish (+-0.5 * step_yaw) around refined translation.
    if ang0.step[2] > 1e-6 {
        let base_yaw = best_rpy[2];
        for &k in &[-0.5, -0.25, 0.25, 0.5] {
            let cand_rpy = [best_rpy[0], best_rpy[1], base_yaw + k * ang0.step[2]];
            let cand_pts = rotate_pts(cand_rpy);
            let sc = score_rot_t(&cand_pts, best_t);
            if sc > best_key {
                best_key = sc;
                best_rpy = cand_rpy;
                rot_pts = cand_pts;
            }
        }
    }

    // Stage 3: 3x3x3 fine translation sweep (+-0.15 * res_0), averaging exact ties.
    let stage3_step = 0.15 * res0;
    let center_t = best_t;
    let mut fine_sum = center_t;
    let mut fine_count = 1u32;
    for dx in -1..=1 {
        for dy in -1..=1 {
            for dz in -1..=1 {
                if dx == 0 && dy == 0 && dz == 0 {
                    continue;
                }
                let cand = [
                    center_t[0] + dx as f64 * stage3_step,
                    center_t[1] + dy as f64 * stage3_step,
                    center_t[2] + dz as f64 * stage3_step,
                ];
                let sc = score_rot_t(&rot_pts, cand);
                match sc.cmp(&best_key) {
                    Ordering::Greater => {
                        best_key = sc;
                        fine_sum = cand;
                        fine_count = 1;
                    }
                    Ordering::Equal => {
                        fine_sum[0] += cand[0];
                        fine_sum[1] += cand[1];
                        fine_sum[2] += cand[2];
                        fine_count += 1;
                    }
                    Ordering::Less => {}
                }
            }
        }
    }
    let avg_fine = [
        fine_sum[0] / fine_count as f64,
        fine_sum[1] / fine_count as f64,
        fine_sum[2] / fine_count as f64,
    ];
    let avg_sc = score_rot_t(&rot_pts, avg_fine);
    if avg_sc.0 >= best_key.0 {
        best_t = avg_fine;
        best_key.0 = avg_sc.0;
    } else if fine_count == 1 {
        best_t = avg_fine;
    }

    (best_t, best_rpy, best_key.0.max(leaf.score))
}

// ============================================================================
// Public Bbs3dLocalizer API
// ============================================================================

/// Pure-Rust 3D Branch-and-Bound Scan Matching global localizer.
#[derive(Clone, Debug)]
pub struct Bbs3dLocalizer {
    config: Bbs3dConfig,
    pyramid: Option<PyramidData>,
}

impl Bbs3dLocalizer {
    /// Construct a new localizer with the given configuration.
    pub fn new(config: Bbs3dConfig) -> Self {
        Self {
            config,
            pyramid: None,
        }
    }

    /// Borrow the active configuration.
    pub fn config(&self) -> &Bbs3dConfig {
        &self.config
    }

    /// True once [`Self::set_map`] has succeeded.
    pub fn has_map(&self) -> bool {
        self.pyramid.is_some()
    }

    /// Clear any loaded target map pyramid.
    pub fn clear_map(&mut self) {
        self.pyramid = None;
    }

    /// Return the loaded target map bounding box `(min_xyz, max_xyz)` in map coordinates.
    pub fn map_bounds(&self) -> Option<([f64; 3], [f64; 3])> {
        self.pyramid.as_ref().map(|p| (p.map_min, p.map_max))
    }

    /// Override the translation search bounding box in map coordinates.
    pub fn set_trans_search_range(&mut self, min_xyz: [f64; 3], max_xyz: [f64; 3]) -> bool {
        if !is_finite3(min_xyz)
            || !is_finite3(max_xyz)
            || min_xyz[0] > max_xyz[0]
            || min_xyz[1] > max_xyz[1]
            || min_xyz[2] > max_xyz[2]
        {
            return false;
        }
        let Some(ref mut pyramid) = self.pyramid else {
            return false;
        };
        pyramid.search_min = min_xyz;
        pyramid.search_max = max_xyz;
        true
    }

    /// Build the multi-resolution admissible 3D occupancy pyramid from target map points.
    ///
    /// Non-finite points are skipped. Returns `false` if configuration parameters are invalid
    /// or no finite map points are provided.
    pub fn set_map(&mut self, points: &[[f64; 3]]) -> bool {
        self.set_map_from_slice(points, |p| *p)
    }

    /// Zero-copy generic builder avoiding intermediate `Vec<[f64; 3]>` conversions.
    pub fn set_map_from_slice<T: Sync>(
        &mut self,
        points: &[T],
        extract: impl Fn(&T) -> [f64; 3] + Sync,
    ) -> bool {
        self.pyramid = None;
        if points.is_empty()
            || !self.config.min_level_res.is_finite()
            || self.config.min_level_res <= 0.0
            || self.config.max_level > MAX_ALLOWED_LEVEL
            || !self.config.trans_search_margin.is_finite()
            || self.config.trans_search_margin < 0.0
        {
            return false;
        }

        let extract_ref = &extract;
        let (map_min, map_max, finite_count) = if points.len() >= 262_144 {
            let workers = thread::available_parallelism()
                .map(|n| n.get())
                .unwrap_or(2)
                .clamp(2, 6);
            let chunk_len = points.len().div_ceil(workers);
            thread::scope(|s| {
                let handles: Vec<_> = points
                    .chunks(chunk_len)
                    .map(|chunk| {
                        s.spawn(move || {
                            let mut lmin = [f64::INFINITY; 3];
                            let mut lmax = [f64::NEG_INFINITY; 3];
                            let mut cnt = 0usize;
                            for item in chunk {
                                let p = extract_ref(item);
                                if !is_finite3(p) {
                                    continue;
                                }
                                cnt += 1;
                                for axis in 0..3 {
                                    lmin[axis] = lmin[axis].min(p[axis]);
                                    lmax[axis] = lmax[axis].max(p[axis]);
                                }
                            }
                            (lmin, lmax, cnt)
                        })
                    })
                    .collect();
                let mut gmin = [f64::INFINITY; 3];
                let mut gmax = [f64::NEG_INFINITY; 3];
                let mut total = 0usize;
                for h in handles {
                    let (lmin, lmax, cnt) = h.join().unwrap();
                    total += cnt;
                    for axis in 0..3 {
                        gmin[axis] = gmin[axis].min(lmin[axis]);
                        gmax[axis] = gmax[axis].max(lmax[axis]);
                    }
                }
                (gmin, gmax, total)
            })
        } else {
            let mut lmin = [f64::INFINITY; 3];
            let mut lmax = [f64::NEG_INFINITY; 3];
            let mut cnt = 0usize;
            for item in points {
                let p = extract_ref(item);
                if !is_finite3(p) {
                    continue;
                }
                cnt += 1;
                for axis in 0..3 {
                    lmin[axis] = lmin[axis].min(p[axis]);
                    lmax[axis] = lmax[axis].max(p[axis]);
                }
            }
            (lmin, lmax, cnt)
        };
        if finite_count == 0 {
            return false;
        }

        let num_levels = self.config.max_level + 1;
        let mut resolutions = Vec::with_capacity(num_levels);
        let mut r = self.config.min_level_res;
        for _ in 0..num_levels {
            if !r.is_finite() || r <= 0.0 {
                return false;
            }
            resolutions.push(r);
            r *= 2.0;
        }
        let top_res = resolutions[self.config.max_level];

        // Snap the internal grid origin to an exact multiple of `top_res` so every level's
        // integer coordinates stay small and strictly aligned with `div_euclid(2)`.
        let origin_xyz = [
            (0.5 * (map_min[0] + map_max[0]) / top_res).floor() * top_res,
            (0.5 * (map_min[1] + map_max[1]) / top_res).floor() * top_res,
            (0.5 * (map_min[2] + map_max[2]) / top_res).floor() * top_res,
        ];

        let res0 = resolutions[0];
        let inv_res0 = 1.0 / res0;
        let inv_half = 2.0 / res0;
        let est_voxels = finite_count.min(262_144);

        let half_min = [
            ((map_min[0] - origin_xyz[0]) * inv_half + 0.5).floor() as i64,
            ((map_min[1] - origin_xyz[1]) * inv_half + 0.5).floor() as i64,
            ((map_min[2] - origin_xyz[2]) * inv_half + 0.5).floor() as i64,
        ];
        let half_max = [
            ((map_max[0] - origin_xyz[0]) * inv_half + 0.5).floor() as i64,
            ((map_max[1] - origin_xyz[1]) * inv_half + 0.5).floor() as i64,
            ((map_max[2] - origin_xyz[2]) * inv_half + 0.5).floor() as i64,
        ];
        let cur_min = [
            ((map_min[0] - origin_xyz[0]) * inv_res0).floor() as i64,
            ((map_min[1] - origin_xyz[1]) * inv_res0).floor() as i64,
            ((map_min[2] - origin_xyz[2]) * inv_res0).floor() as i64,
        ];
        let cur_max = [
            ((map_max[0] - origin_xyz[0]) * inv_res0).floor() as i64,
            ((map_max[1] - origin_xyz[1]) * inv_res0).floor() as i64,
            ((map_max[2] - origin_xyz[2]) * inv_res0).floor() as i64,
        ];

        let mut raw_half = match DenseBitGrid::try_new(
            half_min[0],
            half_max[0],
            half_min[1],
            half_max[1],
            half_min[2],
            half_max[2],
        ) {
            Some(d) => VoxelGrid::Dense(d),
            None => VoxelGrid::Sparse(FlatVoxelSet::with_capacity(est_voxels)),
        };
        let mut raw_cur = match DenseBitGrid::try_new(
            cur_min[0],
            cur_max[0],
            cur_min[1],
            cur_max[1],
            cur_min[2],
            cur_max[2],
        ) {
            Some(d) => VoxelGrid::Dense(d),
            None => VoxelGrid::Sparse(FlatVoxelSet::with_capacity(est_voxels)),
        };

        match (&mut raw_half, &mut raw_cur) {
            (VoxelGrid::Dense(dh), VoxelGrid::Dense(dc)) if points.len() >= 262_144 => {
                let dh_atoms: Vec<AtomicU64> =
                    (0..dh.bits.len()).map(|_| AtomicU64::new(0)).collect();
                let dc_atoms: Vec<AtomicU64> =
                    (0..dc.bits.len()).map(|_| AtomicU64::new(0)).collect();
                let (h_min_x, h_min_y, h_min_z, h_sx, h_sy, h_sz, h_wpz) = (
                    dh.min_x,
                    dh.min_y,
                    dh.min_z,
                    dh.sx,
                    dh.sy,
                    dh.sz,
                    dh.words_per_z,
                );
                let (c_min_x, c_min_y, c_min_z, c_sx, c_sy, c_sz, c_wpz) = (
                    dc.min_x,
                    dc.min_y,
                    dc.min_z,
                    dc.sx,
                    dc.sy,
                    dc.sz,
                    dc.words_per_z,
                );
                let dh_ref = &dh_atoms;
                let dc_ref = &dc_atoms;
                let workers = thread::available_parallelism()
                    .map(|n| n.get())
                    .unwrap_or(2)
                    .clamp(2, 6);
                let chunk_len = points.len().div_ceil(workers);
                thread::scope(|s| {
                    for chunk in points.chunks(chunk_len) {
                        s.spawn(move || {
                            for item in chunk {
                                let p = extract_ref(item);
                                if !is_finite3(p) {
                                    continue;
                                }
                                let sx = p[0] - origin_xyz[0];
                                let sy = p[1] - origin_xyz[1];
                                let sz = p[2] - origin_xyz[2];
                                let rx = (fast_floor_i64(sx * inv_half + 0.5) - h_min_x) as u64;
                                let ry = (fast_floor_i64(sy * inv_half + 0.5) - h_min_y) as u64;
                                let rz = (fast_floor_i64(sz * inv_half + 0.5) - h_min_z) as u64;
                                if rx < h_sx && ry < h_sy && rz < h_sz {
                                    let idx = (rx * h_sy + ry) as usize * h_wpz + (rz as usize >> 6);
                                    let mask = 1u64 << (rz & 63);
                                    let atom = &dh_ref[idx];
                                    if (atom.load(AtomicOrdering::Relaxed) & mask) == 0 {
                                        atom.fetch_or(mask, AtomicOrdering::Relaxed);
                                    }
                                }
                                let crx = (fast_floor_i64(sx * inv_res0) - c_min_x) as u64;
                                let cry = (fast_floor_i64(sy * inv_res0) - c_min_y) as u64;
                                let crz = (fast_floor_i64(sz * inv_res0) - c_min_z) as u64;
                                if crx < c_sx && cry < c_sy && crz < c_sz {
                                    let idx =
                                        (crx * c_sy + cry) as usize * c_wpz + (crz as usize >> 6);
                                    let mask = 1u64 << (crz & 63);
                                    let atom = &dc_ref[idx];
                                    if (atom.load(AtomicOrdering::Relaxed) & mask) == 0 {
                                        atom.fetch_or(mask, AtomicOrdering::Relaxed);
                                    }
                                }
                            }
                        });
                    }
                });
                dh.bits = dh_atoms.into_iter().map(AtomicU64::into_inner).collect();
                dc.bits = dc_atoms.into_iter().map(AtomicU64::into_inner).collect();
            }
            (VoxelGrid::Dense(dh), VoxelGrid::Dense(dc)) => {
                for item in points {
                    let p = extract_ref(item);
                    if !is_finite3(p) {
                        continue;
                    }
                    let sx = p[0] - origin_xyz[0];
                    let sy = p[1] - origin_xyz[1];
                    let sz = p[2] - origin_xyz[2];
                    dh.insert(
                        fast_floor_i64(sx * inv_half + 0.5),
                        fast_floor_i64(sy * inv_half + 0.5),
                        fast_floor_i64(sz * inv_half + 0.5),
                    );
                    dc.insert(
                        fast_floor_i64(sx * inv_res0),
                        fast_floor_i64(sy * inv_res0),
                        fast_floor_i64(sz * inv_res0),
                    );
                }
            }
            _ => {
                for item in points {
                    let p = extract_ref(item);
                    if !is_finite3(p) {
                        continue;
                    }
                    let sx = p[0] - origin_xyz[0];
                    let sy = p[1] - origin_xyz[1];
                    let sz = p[2] - origin_xyz[2];
                    let hx = (sx * inv_half + 0.5).floor() as i64;
                    let hy = (sy * inv_half + 0.5).floor() as i64;
                    let hz = (sz * inv_half + 0.5).floor() as i64;
                    match &mut raw_half {
                        VoxelGrid::Dense(d) => d.insert(hx, hy, hz),
                        VoxelGrid::Sparse(s) => {
                            s.insert(hx, hy, hz);
                        }
                    }
                    let cx = (sx * inv_res0).floor() as i64;
                    let cy = (sy * inv_res0).floor() as i64;
                    let cz = (sz * inv_res0).floor() as i64;
                    match &mut raw_cur {
                        VoxelGrid::Dense(d) => d.insert(cx, cy, cz),
                        VoxelGrid::Sparse(s) => {
                            s.insert(cx, cy, cz);
                        }
                    }
                }
            }
        }

        let mut levels = Vec::with_capacity(num_levels);
        levels.push(raw_half.dilate_3x3x3());

        for _level in 1..num_levels {
            let raw_next = raw_cur.coarsen_div2();
            levels.push(raw_next.dilate_3x3x3());
            raw_cur = raw_next;
        }

        let m = self.config.trans_search_margin;
        let search_min = [map_min[0] - m, map_min[1] - m, map_min[2] - m];
        let search_max = [map_max[0] + m, map_max[1] + m, map_max[2] + m];

        self.pyramid = Some(PyramidData {
            origin_xyz,
            map_min,
            map_max,
            search_min,
            search_max,
            resolutions,
            levels,
            raw_half,
        });
        true
    }

    /// Zero-copy wrapper around [`Self::set_map_from_slice`] accepting `f32` points.
    pub fn set_map_f32(&mut self, points: &[[f32; 3]]) -> bool {
        self.set_map_from_slice(points, |p| [p[0] as f64, p[1] as f64, p[2] as f64])
    }

    /// Exact resident heap byte footprint of the loaded voxel pyramid.
    pub fn pyramid_memory_bytes(&self) -> usize {
        let Some(ref p) = self.pyramid else {
            return 0;
        };
        let grid_bytes = |g: &VoxelGrid| match g {
            VoxelGrid::Dense(d) => d.bits.len() * std::mem::size_of::<u64>(),
            VoxelGrid::Sparse(s) => {
                s.slots.len() * std::mem::size_of::<u64>()
                    + s.overflow.len() * std::mem::size_of::<[i64; 3]>()
            }
        };
        p.resolutions.len() * std::mem::size_of::<f64>()
            + grid_bytes(&p.raw_half)
            + p.levels.iter().map(grid_bytes).sum::<usize>()
    }

    /// Persists the built multi-resolution voxel pyramid atomically to `path`.
    pub fn save_pyramid_cache(
        &self,
        path: &Path,
        pcd_size_bytes: u64,
        pcd_mtime_ns: i64,
    ) -> Result<(), String> {
        let Some(ref pyr) = self.pyramid else {
            return Err("no pyramid loaded".to_owned());
        };
        let tmp = path.with_extension("cache.tmp");
        let write_all = || -> Result<(), String> {
            let file = File::create(&tmp).map_err(|e| format!("create bbs3d cache: {e}"))?;
            let mut w = BufWriter::with_capacity(256 * 1024, file);
            let io_err = |e: std::io::Error| format!("write bbs3d cache: {e}");
            w.write_all(BBS3D_CACHE_MAGIC).map_err(io_err)?;
            w.write_all(&BBS3D_CACHE_VERSION.to_le_bytes()).map_err(io_err)?;
            w.write_all(&pcd_size_bytes.to_le_bytes()).map_err(io_err)?;
            w.write_all(&pcd_mtime_ns.to_le_bytes()).map_err(io_err)?;
            w.write_all(&self.config.min_level_res.to_le_bytes()).map_err(io_err)?;
            w.write_all(&(self.config.max_level as u64).to_le_bytes()).map_err(io_err)?;
            w.write_all(&self.config.trans_search_margin.to_le_bytes()).map_err(io_err)?;
            for arr in [
                pyr.origin_xyz,
                pyr.map_min,
                pyr.map_max,
                pyr.search_min,
                pyr.search_max,
            ] {
                for v in arr {
                    w.write_all(&v.to_le_bytes()).map_err(io_err)?;
                }
            }
            w.write_all(&(pyr.resolutions.len() as u64).to_le_bytes()).map_err(io_err)?;
            for &res in &pyr.resolutions {
                w.write_all(&res.to_le_bytes()).map_err(io_err)?;
            }
            w.write_all(&(pyr.levels.len() as u64).to_le_bytes()).map_err(io_err)?;
            let mut buf = Vec::with_capacity(64 * 1024);
            let write_grid = |w: &mut BufWriter<File>, g: &VoxelGrid, buf: &mut Vec<u8>| -> Result<(), String> {
                match g {
                    VoxelGrid::Dense(d) => {
                        w.write_all(&[0u8]).map_err(io_err)?;
                        w.write_all(&d.min_x.to_le_bytes()).map_err(io_err)?;
                        w.write_all(&d.min_y.to_le_bytes()).map_err(io_err)?;
                        w.write_all(&d.min_z.to_le_bytes()).map_err(io_err)?;
                        w.write_all(&d.sx.to_le_bytes()).map_err(io_err)?;
                        w.write_all(&d.sy.to_le_bytes()).map_err(io_err)?;
                        w.write_all(&d.sz.to_le_bytes()).map_err(io_err)?;
                        w.write_all(&(d.words_per_z as u64).to_le_bytes()).map_err(io_err)?;
                        w.write_all(&(d.bits.len() as u64).to_le_bytes()).map_err(io_err)?;
                        for chunk in d.bits.chunks(8192) {
                            buf.clear();
                            for &word in chunk {
                                buf.extend_from_slice(&word.to_le_bytes());
                            }
                            w.write_all(buf).map_err(io_err)?;
                        }
                    }
                    VoxelGrid::Sparse(s) => {
                        w.write_all(&[1u8]).map_err(io_err)?;
                        let nz_keys: Vec<u64> = s.slots.iter().copied().filter(|&k| k != 0).collect();
                        w.write_all(&(nz_keys.len() as u64).to_le_bytes()).map_err(io_err)?;
                        for chunk in nz_keys.chunks(8192) {
                            buf.clear();
                            for &key in chunk {
                                buf.extend_from_slice(&key.to_le_bytes());
                            }
                            w.write_all(buf).map_err(io_err)?;
                        }
                        w.write_all(&(s.overflow.len() as u64).to_le_bytes()).map_err(io_err)?;
                        buf.clear();
                        for coord in &s.overflow {
                            for &c in coord {
                                buf.extend_from_slice(&c.to_le_bytes());
                            }
                            if buf.len() >= 64 * 1024 {
                                w.write_all(buf).map_err(io_err)?;
                                buf.clear();
                            }
                        }
                        if !buf.is_empty() {
                            w.write_all(buf).map_err(io_err)?;
                        }
                    }
                }
                Ok(())
            };
            write_grid(&mut w, &pyr.raw_half, &mut buf)?;
            for g in &pyr.levels {
                write_grid(&mut w, g, &mut buf)?;
            }
            w.write_all(BBS3D_CACHE_END_MAGIC).map_err(io_err)?;
            w.flush().map_err(io_err)?;
            Ok(())
        };
        if let Err(e) = write_all() {
            let _ = fs::remove_file(&tmp);
            return Err(e);
        }
        if fs::rename(&tmp, path).is_err() {
            #[cfg(windows)]
            {
                let _ = fs::remove_file(path);
                if fs::rename(&tmp, path).is_ok() {
                    return Ok(());
                }
            }
            let _ = fs::remove_file(&tmp);
            return Err(format!("rename bbs3d cache -> {}", path.display()));
        }
        Ok(())
    }

    /// Loads a persisted voxel pyramid if header, config, and PCD file stamp match exactly.
    pub fn load_pyramid_cache(
        &mut self,
        path: &Path,
        pcd_size_bytes: u64,
        pcd_mtime_ns: i64,
    ) -> bool {
        let Ok(file) = File::open(path) else {
            return false;
        };
        let mut r = BufReader::with_capacity(256 * 1024, file);
        let read_u8 = |r: &mut BufReader<File>| -> Option<u8> {
            let mut b = [0u8; 1];
            r.read_exact(&mut b).ok()?;
            Some(b[0])
        };
        let read_u32 = |r: &mut BufReader<File>| -> Option<u32> {
            let mut b = [0u8; 4];
            r.read_exact(&mut b).ok()?;
            Some(u32::from_le_bytes(b))
        };
        let read_u64 = |r: &mut BufReader<File>| -> Option<u64> {
            let mut b = [0u8; 8];
            r.read_exact(&mut b).ok()?;
            Some(u64::from_le_bytes(b))
        };
        let read_i64 = |r: &mut BufReader<File>| -> Option<i64> {
            let mut b = [0u8; 8];
            r.read_exact(&mut b).ok()?;
            Some(i64::from_le_bytes(b))
        };
        let read_f64 = |r: &mut BufReader<File>| -> Option<f64> {
            Some(f64::from_bits(read_u64(r)?))
        };
        let read_arr3 = |r: &mut BufReader<File>| -> Option<[f64; 3]> {
            Some([read_f64(r)?, read_f64(r)?, read_f64(r)?])
        };
        let read_grid = |r: &mut BufReader<File>| -> Option<VoxelGrid> {
            match read_u8(r)? {
                0 => {
                    let min_x = read_i64(r)?;
                    let min_y = read_i64(r)?;
                    let min_z = read_i64(r)?;
                    let sx = read_u64(r)?;
                    let sy = read_u64(r)?;
                    let sz = read_u64(r)?;
                    let words_per_z = usize::try_from(read_u64(r)?).ok()?;
                    let bits_len = usize::try_from(read_u64(r)?).ok()?;
                    let expected = (sx as usize).checked_mul(sy as usize)?.checked_mul(words_per_z)?;
                    if bits_len != expected || bits_len > MAX_DENSE_WORDS {
                        return None;
                    }
                    let mut bits = vec![0u64; bits_len];
                    let mut raw = vec![0u8; bits_len.min(8192) * 8];
                    let mut off = 0usize;
                    while off < bits_len {
                        let n = (bits_len - off).min(8192);
                        r.read_exact(&mut raw[..n * 8]).ok()?;
                        for (i, c) in raw[..n * 8].chunks_exact(8).enumerate() {
                            bits[off + i] = u64::from_le_bytes(c.try_into().ok()?);
                        }
                        off += n;
                    }
                    Some(VoxelGrid::Dense(DenseBitGrid {
                        min_x,
                        min_y,
                        min_z,
                        sx,
                        sy,
                        sz,
                        words_per_z,
                        bits,
                    }))
                }
                1 => {
                    let nz_len = usize::try_from(read_u64(r)?).ok()?;
                    let mut set = FlatVoxelSet::with_capacity(nz_len.max(64));
                    let mut raw = vec![0u8; nz_len.min(8192) * 8];
                    let mut rem = nz_len;
                    while rem > 0 {
                        let n = rem.min(8192);
                        r.read_exact(&mut raw[..n * 8]).ok()?;
                        for c in raw[..n * 8].chunks_exact(8) {
                            let key = u64::from_le_bytes(c.try_into().ok()?);
                            if key == 0 {
                                return None;
                            }
                            let [ix, iy, iz] = unpack_voxel_key(key);
                            set.insert(ix, iy, iz);
                        }
                        rem -= n;
                    }
                    let ov_len = usize::try_from(read_u64(r)?).ok()?;
                    for _ in 0..ov_len {
                        set.overflow.insert([read_i64(r)?, read_i64(r)?, read_i64(r)?]);
                    }
                    Some(VoxelGrid::Sparse(set))
                }
                _ => None,
            }
        };

        let parsed = (|| -> Option<PyramidData> {
            let mut magic = [0u8; 8];
            r.read_exact(&mut magic).ok()?;
            if &magic != BBS3D_CACHE_MAGIC {
                return None;
            }
            if read_u32(&mut r)? != BBS3D_CACHE_VERSION {
                return None;
            }
            if read_u64(&mut r)? != pcd_size_bytes || read_i64(&mut r)? != pcd_mtime_ns {
                return None;
            }
            let min_res = read_f64(&mut r)?;
            let max_level = usize::try_from(read_u64(&mut r)?).ok()?;
            let margin = read_f64(&mut r)?;
            if min_res.to_bits() != self.config.min_level_res.to_bits()
                || max_level != self.config.max_level
                || margin.to_bits() != self.config.trans_search_margin.to_bits()
            {
                return None;
            }
            let origin_xyz = read_arr3(&mut r)?;
            let map_min = read_arr3(&mut r)?;
            let map_max = read_arr3(&mut r)?;
            let search_min = read_arr3(&mut r)?;
            let search_max = read_arr3(&mut r)?;
            let res_len = usize::try_from(read_u64(&mut r)?).ok()?;
            if res_len != max_level + 1 {
                return None;
            }
            let mut resolutions = Vec::with_capacity(res_len);
            for _ in 0..res_len {
                resolutions.push(read_f64(&mut r)?);
            }
            let levels_len = usize::try_from(read_u64(&mut r)?).ok()?;
            if levels_len != res_len {
                return None;
            }
            let raw_half = read_grid(&mut r)?;
            let mut levels = Vec::with_capacity(levels_len);
            for _ in 0..levels_len {
                levels.push(read_grid(&mut r)?);
            }
            let mut end = [0u8; 8];
            r.read_exact(&mut end).ok()?;
            if &end != BBS3D_CACHE_END_MAGIC {
                return None;
            }
            // Reject trailing garbage bytes.
            let mut extra = [0u8; 1];
            if r.read(&mut extra).ok()? != 0 {
                return None;
            }
            Some(PyramidData {
                origin_xyz,
                map_min,
                map_max,
                search_min,
                search_max,
                resolutions,
                levels,
                raw_half,
            })
        })();

        if let Some(pyr) = parsed {
            self.pyramid = Some(pyr);
            true
        } else {
            false
        }
    }

    /// Globally localize `scan_points` (in body frame) against the loaded target map.
    ///
    /// `body_to_level` is the row-major 3x3 rotation removing yaw so the scan is gravity-aligned
    /// while preserving the body origin (matching `BBS3DGlobalLocalizer::localize`). The returned
    /// `pose` is `T_map_body = T_map_level * diag(body_to_level, 1)`.
    pub fn localize(
        &self,
        scan_points: &[[f64; 3]],
        body_to_level: [[f64; 3]; 3],
        cancel: Option<&AtomicBool>,
    ) -> Bbs3dResult {
        self.localize_with_progress(scan_points, body_to_level, cancel, None)
    }

    /// Globally localize `scan_points` while publishing monotonic 0..=1000 progress.
    pub fn localize_with_progress(
        &self,
        scan_points: &[[f64; 3]],
        body_to_level: [[f64; 3]; 3],
        cancel: Option<&AtomicBool>,
        progress: Option<&AtomicU32>,
    ) -> Bbs3dResult {
        if let Some(p) = progress {
            p.store(0, AtomicOrdering::Relaxed);
        }
        let Some(ref pyramid) = self.pyramid else {
            return Bbs3dResult::failure("map not set", 0.0);
        };
        if let Some(flag) = cancel {
            if flag.load(AtomicOrdering::Acquire) {
                return Bbs3dResult::cancelled_result(0.0);
            }
        }
        if scan_points.is_empty() {
            return Bbs3dResult::failure("scan empty", 0.0);
        }
        if !is_finite_mat3(&body_to_level) {
            return Bbs3dResult::failure("scan orientation invalid", 0.0);
        }
        if !self.config.roll_pitch_margin.is_finite()
            || self.config.roll_pitch_margin < 0.0
            || !self.config.yaw_search_min.is_finite()
            || !self.config.yaw_search_max.is_finite()
            || self.config.yaw_search_min > self.config.yaw_search_max
            || !self.config.score_threshold.is_finite()
        {
            return Bbs3dResult::failure("invalid bbs3d search config", 0.0);
        }

        let src_pts = filter_and_level_scan(scan_points, &self.config, &body_to_level);
        if src_pts.len() < MIN_FILTERED_SCAN_POINTS {
            return Bbs3dResult::failure("scan too small after BBS filtering", 0.0);
        }

        let start = Instant::now();
        let deadline = if self.config.timeout_ms > 0 {
            Some(start + Duration::from_millis(self.config.timeout_ms))
        } else {
            None
        };

        let mut max_radius_sq = 0.0_f64;
        for &p in &src_pts {
            let r2 = p[0] * p[0] + p[1] * p[1] + p[2] * p[2];
            if r2 > max_radius_sq {
                max_radius_sq = r2;
            }
        }
        let max_radius = max_radius_sq.sqrt();

        let num_levels = pyramid.resolutions.len();
        let max_level = num_levels - 1;
        let ang_info = compute_angular_info(
            &pyramid.resolutions,
            max_radius,
            self.config.roll_pitch_margin,
            self.config.yaw_search_min,
            self.config.yaw_search_max,
        );

        let shifted_min = [
            pyramid.search_min[0] - pyramid.origin_xyz[0],
            pyramid.search_min[1] - pyramid.origin_xyz[1],
            pyramid.search_min[2] - pyramid.origin_xyz[2],
        ];
        let shifted_max = [
            pyramid.search_max[0] - pyramid.origin_xyz[0],
            pyramid.search_max[1] - pyramid.origin_xyz[1],
            pyramid.search_max[2] - pyramid.origin_xyz[2],
        ];

        let mut valid_min = Vec::with_capacity(num_levels);
        let mut valid_max = Vec::with_capacity(num_levels);
        for &res in &pyramid.resolutions {
            valid_min.push([
                (shifted_min[0] / res).floor() as i32,
                (shifted_min[1] / res).floor() as i32,
                (shifted_min[2] / res).floor() as i32,
            ]);
            valid_max.push([
                (shifted_max[0] / res).floor() as i32,
                (shifted_max[1] / res).floor() as i32,
                (shifted_max[2] / res).floor() as i32,
            ]);
        }

        let total_weight = src_pts.len() as u32;
        let clamped_thresh = self.config.score_threshold.clamp(0.0, 1.0);
        let threshold_count = ((total_weight as f64) * clamped_thresh)
            .ceil()
            .clamp(1.0, total_weight as f64) as u32;

        // `shared_best` starts at `threshold_count - 1` so `min_needed = shared_best + 1`
        // enforces `>= threshold_count` before the first leaf and strictly `> best_score` after.
        let shared_best = AtomicU32::new(threshold_count.saturating_sub(1));
        let timed_out = AtomicBool::new(false);
        let cancelled = AtomicBool::new(false);

        let ctx = SearchContext {
            pyramid,
            src_pts: &src_pts,
            total_weight,
            ang_info: &ang_info,
            valid_min: &valid_min,
            valid_max: &valid_max,
            deadline,
            cancel,
            shared_best: &shared_best,
            timed_out: &timed_out,
            cancelled: &cancelled,
        };

        // Precompute root-level rotated voxel clouds once and score all root translations.
        let top_ang = &ang_info[max_level];
        let top_res = pyramid.resolutions[max_level];
        let top_grid = &pyramid.levels[max_level];
        let top_shift_scale = if max_level == 0 { 2 } else { 1 };
        let mut root_rots = Vec::new();
        let total_root_rots = (top_ang.num_div[0] as u64)
            .saturating_mul(top_ang.num_div[1] as u64)
            .saturating_mul(top_ang.num_div[2] as u64)
            .max(1);
        let top_use_z_cols = matches!(top_grid, VoxelGrid::Dense(d) if d.words_per_z == 1);
        let mut scratch_packed = Vec::with_capacity(src_pts.len());
        let mut scratch_fallback = Vec::new();
        for r_idx in 0..top_ang.num_div[0] {
            for p_idx in 0..top_ang.num_div[1] {
                for y_idx in 0..top_ang.num_div[2] {
                    if ctx.check_stop() {
                        break;
                    }
                    let vox = quantize_rotated_scan(
                        max_level,
                        top_ang.angles(r_idx, p_idx, y_idx),
                        top_res,
                        &src_pts,
                        top_use_z_cols,
                        &mut scratch_packed,
                        &mut scratch_fallback,
                    );
                    root_rots.push(((r_idx, p_idx, y_idx), vox));
                    bump_progress(
                        progress,
                        ((root_rots.len() as u64 * 80) / total_root_rots) as u32,
                    );
                }
            }
        }
        if cancelled.load(AtomicOrdering::Acquire) {
            return Bbs3dResult::cancelled_result(start.elapsed().as_secs_f64() * 1e3);
        }
        if timed_out.load(AtomicOrdering::Acquire) {
            return Bbs3dResult::timed_out_result(start.elapsed().as_secs_f64() * 1e3);
        }

        let vmin_top = valid_min[max_level];
        let vmax_top = valid_max[max_level];
        let tx_len = (vmax_top[0] as i64 - vmin_top[0] as i64 + 1).max(0) as usize;
        let ty_len = (vmax_top[1] as i64 - vmin_top[1] as i64 + 1).max(0) as usize;
        let tz_len = (vmax_top[2] as i64 - vmin_top[2] as i64 + 1).max(0) as usize;
        let Some(num_root_trans) = tx_len
            .checked_mul(ty_len)
            .and_then(|v| v.checked_mul(tz_len))
        else {
            return Bbs3dResult::failure(
                "translation search range overflow",
                start.elapsed().as_secs_f64() * 1e3,
            );
        };

        let mut root_trans = Vec::with_capacity(num_root_trans.min(1_048_576));
        for tx in vmin_top[0]..=vmax_top[0] {
            for ty in vmin_top[1]..=vmax_top[1] {
                for tz in vmin_top[2]..=vmax_top[2] {
                    root_trans.push([tx, ty, tz]);
                }
            }
        }

        let num_threads = self.config.num_threads.clamp(1, 64);
        let scored_roots = score_root_grid(
            &root_trans,
            &root_rots,
            top_grid,
            max_level as u8,
            top_shift_scale,
            &ctx,
            num_threads,
            progress,
        );

        if cancelled.load(AtomicOrdering::Acquire) {
            return Bbs3dResult::cancelled_result(start.elapsed().as_secs_f64() * 1e3);
        }
        if timed_out.load(AtomicOrdering::Acquire) {
            return Bbs3dResult::timed_out_result(start.elapsed().as_secs_f64() * 1e3);
        }

        bump_progress(progress, 350);
        let mut queue = BinaryHeap::from(scored_roots);
        let initial_upper = queue.peek().map_or(threshold_count, |n| n.score);
        let initial_gap = initial_upper
            .saturating_sub(threshold_count.saturating_sub(1))
            .max(1);
        let mut best_leaf: Option<SearchNode> = None;

        if num_threads <= 1 {
            let mut cache = RotationCache::new(pyramid, src_pts.len());
            let worker_top = [AtomicU32::new(initial_upper)];
            let bnb_progress = progress.map(|p| BnbProgress {
                progress: p,
                worker_top: &worker_top,
                initial_gap,
                start,
                timeout_ms: self.config.timeout_ms,
            });
            best_leaf = run_bnb_worker(
                queue,
                &ctx,
                &mut cache,
                bnb_progress.as_ref().map(|bp| (bp, 0)),
            );
        } else {
            // Warm up sequentially until the frontier has enough nodes for balanced worker spread.
            let target_frontier = num_threads * 16;
            let mut warmup_cache = RotationCache::new(pyramid, src_pts.len());
            while queue.len() < target_frontier {
                if ctx.check_stop() {
                    break;
                }
                let Some(node) = queue.pop() else {
                    break;
                };
                let cur_best = shared_best.load(AtomicOrdering::Relaxed);
                if node.score <= cur_best {
                    queue.clear();
                    break;
                }
                if node.level == 0 {
                    let prev = shared_best.fetch_max(node.score, AtomicOrdering::AcqRel);
                    if node.score > prev {
                        best_leaf = Some(node);
                    }
                    if node.score >= total_weight {
                        queue.clear();
                        break;
                    }
                } else {
                    expand_node(node, &ctx, &mut warmup_cache, &mut queue, &mut best_leaf);
                    if shared_best.load(AtomicOrdering::Relaxed) >= total_weight {
                        queue.clear();
                        break;
                    }
                }
            }

            if !queue.is_empty() && !ctx.check_stop() {
                let active_workers = num_threads.min(queue.len());
                let mut worker_queues: Vec<BinaryHeap<SearchNode>> =
                    (0..active_workers).map(|_| BinaryHeap::new()).collect();
                // Deal highest-scoring frontier nodes round-robin for even load balancing.
                let mut idx = 0usize;
                while let Some(node) = queue.pop() {
                    worker_queues[idx % active_workers].push(node);
                    idx += 1;
                }
                let worker_top: Vec<AtomicU32> = worker_queues
                    .iter()
                    .map(|wq| AtomicU32::new(wq.peek().map_or(0, |n| n.score)))
                    .collect();
                let bnb_progress = progress.map(|p| BnbProgress {
                    progress: p,
                    worker_top: &worker_top,
                    initial_gap,
                    start,
                    timeout_ms: self.config.timeout_ms,
                });

                let mut warmup_cache_opt = Some(warmup_cache);
                let worker_results: Vec<Option<SearchNode>> = thread::scope(|scope| {
                    let handles: Vec<_> = worker_queues
                        .into_iter()
                        .enumerate()
                        .map(|(worker_idx, wq)| {
                            let ctx_ref = &ctx;
                            let bp_ref = bnb_progress.as_ref();
                            let scan_len = src_pts.len();
                            let reused_cache = if worker_idx == 0 {
                                warmup_cache_opt.take()
                            } else {
                                None
                            };
                            scope.spawn(move || {
                                let mut cache = reused_cache
                                    .unwrap_or_else(|| RotationCache::new(pyramid, scan_len));
                                run_bnb_worker(
                                    wq,
                                    ctx_ref,
                                    &mut cache,
                                    bp_ref.map(|bp| (bp, worker_idx)),
                                )
                            })
                        })
                        .collect();
                    handles
                        .into_iter()
                        .map(|h| h.join().unwrap_or(None))
                        .collect()
                });

                for cand in worker_results.into_iter().flatten() {
                    if best_leaf.map_or(true, |b| cand > b) {
                        best_leaf = Some(cand);
                    }
                }
            }
        }

        let elapsed_ms = start.elapsed().as_secs_f64() * 1e3;
        if cancelled.load(AtomicOrdering::Acquire) {
            return Bbs3dResult::cancelled_result(elapsed_ms);
        }
        let Some(leaf) = best_leaf else {
            if timed_out.load(AtomicOrdering::Acquire) {
                return Bbs3dResult::timed_out_result(elapsed_ms);
            }
            return Bbs3dResult::failure("bbs3d_no_match", elapsed_ms);
        };

        bump_progress(progress, 940);
        let (polished_t_shifted, polished_rpy, final_score) =
            polish_leaf_pose(pyramid, &src_pts, leaf, &ang_info[0]);
        bump_progress(progress, 1000);
        let t_map = [
            pyramid.origin_xyz[0] + polished_t_shifted[0],
            pyramid.origin_xyz[1] + polished_t_shifted[1],
            pyramid.origin_xyz[2] + polished_t_shifted[2],
        ];
        let r_map_level = rpy_to_rot(polished_rpy[0], polished_rpy[1], polished_rpy[2]);
        let r_map_body = mat3_mul(&r_map_level, &body_to_level);

        let pose = [
            [r_map_body[0][0], r_map_body[0][1], r_map_body[0][2], t_map[0]],
            [r_map_body[1][0], r_map_body[1][1], r_map_body[1][2], t_map[1]],
            [r_map_body[2][0], r_map_body[2][1], r_map_body[2][2], t_map[2]],
            [0.0, 0.0, 0.0, 1.0],
        ];

        Bbs3dResult {
            success: true,
            timed_out: false,
            cancelled: false,
            pose,
            score_percentage: (final_score as f64 / total_weight as f64).min(1.0),
            elapsed_ms: start.elapsed().as_secs_f64() * 1e3,
            message: "ok".to_string(),
        }
    }

    /// Convenience wrapper around [`Self::localize`] accepting `f32` scan points.
    pub fn localize_f32(
        &self,
        scan_points: &[[f32; 3]],
        body_to_level: [[f64; 3]; 3],
        cancel: Option<&AtomicBool>,
    ) -> Bbs3dResult {
        self.localize_f32_with_progress(scan_points, body_to_level, cancel, None)
    }

    /// Convenience wrapper around [`Self::localize_with_progress`] accepting `f32` scan points.
    pub fn localize_f32_with_progress(
        &self,
        scan_points: &[[f32; 3]],
        body_to_level: [[f64; 3]; 3],
        cancel: Option<&AtomicBool>,
        progress: Option<&AtomicU32>,
    ) -> Bbs3dResult {
        let pts: Vec<[f64; 3]> = scan_points
            .iter()
            .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
            .collect();
        self.localize_with_progress(&pts, body_to_level, cancel, progress)
    }
}

fn score_root_grid(
    root_trans: &[[i32; 3]],
    root_rots: &[((u32, u32, u32), RotatedCloud)],
    top_grid: &VoxelGrid,
    top_level: u8,
    shift_scale: i64,
    ctx: &SearchContext<'_>,
    num_threads: usize,
    progress: Option<&AtomicU32>,
) -> Vec<SearchNode> {
    if root_trans.is_empty() || root_rots.is_empty() {
        return Vec::new();
    }

    let roots_done = AtomicUsize::new(0);
    let total_roots = root_trans.len().max(1);
    let score_chunk = |chunk: &[[i32; 3]]| -> Vec<SearchNode> {
        let mut out = Vec::new();
        let mut batch = 0usize;
        for (i, &[tx, ty, tz]) in chunk.iter().enumerate() {
            if (i as u32 & POLL_MASK) == 0 && ctx.check_stop() {
                break;
            }
            let min_needed = ctx.shared_best.load(AtomicOrdering::Relaxed).saturating_add(1);
            for &((r_idx, p_idx, y_idx), ref vox) in root_rots {
                let score = score_weighted_voxels(
                    top_grid,
                    vox,
                    ctx.total_weight,
                    tx,
                    ty,
                    tz,
                    shift_scale,
                    min_needed,
                );
                if score >= min_needed {
                    out.push(SearchNode {
                        score,
                        level: top_level,
                        tx,
                        ty,
                        tz,
                        roll: r_idx,
                        pitch: p_idx,
                        yaw: y_idx,
                    });
                }
            }
            batch += 1;
            if batch >= 16 {
                let done = roots_done.fetch_add(batch, AtomicOrdering::Relaxed) + batch;
                batch = 0;
                bump_progress(progress, 80 + ((done as u64 * 270) / total_roots as u64) as u32);
            }
        }
        if batch > 0 {
            let done = roots_done.fetch_add(batch, AtomicOrdering::Relaxed) + batch;
            bump_progress(progress, 80 + ((done as u64 * 270) / total_roots as u64) as u32);
        }
        out
    };

    if num_threads <= 1 || root_trans.len().saturating_mul(root_rots.len()) < 4096 {
        return score_chunk(root_trans);
    }

    let score_chunk_ref = &score_chunk;
    let chunk_size = root_trans.len().div_ceil(num_threads);
    thread::scope(|scope| {
        let handles: Vec<_> = root_trans
            .chunks(chunk_size)
            .map(|chunk| scope.spawn(move || score_chunk_ref(chunk)))
            .collect();
        let mut merged = Vec::new();
        for h in handles {
            if let Ok(mut part) = h.join() {
                merged.append(&mut part);
            }
        }
        merged
    })
}

// ============================================================================
// Unit Tests & Release-Mode Benchmark
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::{sub3, transpose3};

    fn identity_rot() -> [[f64; 3]; 3] {
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    }

    /// Deterministic PRNG (xorshift64*) for reproducible synthetic clouds & noise.
    struct Rng64(u64);
    impl Rng64 {
        fn next_u64(&mut self) -> u64 {
            let mut x = self.0;
            x ^= x >> 12;
            x ^= x << 25;
            x ^= x >> 27;
            self.0 = x;
            x.wrapping_mul(0x2545_F491_4F6C_DD1D)
        }
        fn uniform(&mut self, lo: f64, hi: f64) -> f64 {
            let u = (self.next_u64() >> 11) as f64 / ((1u64 << 53) as f64);
            lo + (hi - lo) * u
        }
    }

    fn add_rect_xy(pts: &mut Vec<[f64; 3]>, x0: f64, x1: f64, y0: f64, y1: f64, z: f64, step: f64) {
        let nx = ((x1 - x0) / step).round().max(1.0) as usize;
        let ny = ((y1 - y0) / step).round().max(1.0) as usize;
        for ix in 0..=nx {
            let x = x0 + (x1 - x0) * (ix as f64 / nx as f64);
            for iy in 0..=ny {
                let y = y0 + (y1 - y0) * (iy as f64 / ny as f64);
                pts.push([x, y, z]);
            }
        }
    }

    fn add_wall_segment(
        pts: &mut Vec<[f64; 3]>,
        a: [f64; 2],
        b: [f64; 2],
        z0: f64,
        z1: f64,
        step: f64,
    ) {
        let len = (b[0] - a[0]).hypot(b[1] - a[1]);
        let ns = (len / step).round().max(1.0) as usize;
        let nz = ((z1 - z0) / step).round().max(1.0) as usize;
        for is in 0..=ns {
            let t = is as f64 / ns as f64;
            let x = a[0] + (b[0] - a[0]) * t;
            let y = a[1] + (b[1] - a[1]) * t;
            for iz in 0..=nz {
                let z = z0 + (z1 - z0) * (iz as f64 / nz as f64);
                pts.push([x, y, z]);
            }
        }
    }

    fn add_box(
        pts: &mut Vec<[f64; 3]>,
        x0: f64,
        x1: f64,
        y0: f64,
        y1: f64,
        z0: f64,
        z1: f64,
        step: f64,
    ) {
        add_wall_segment(pts, [x0, y0], [x1, y0], z0, z1, step);
        add_wall_segment(pts, [x1, y0], [x1, y1], z0, z1, step);
        add_wall_segment(pts, [x1, y1], [x0, y1], z0, z1, step);
        add_wall_segment(pts, [x0, y1], [x0, y0], z0, z1, step);
        add_rect_xy(pts, x0, x1, y0, y1, z1, step);
    }

    /// Build a rich asymmetric L-corridor + main hall 3D indoor environment.
    fn build_asymmetric_indoor_map(step: f64) -> Vec<[f64; 3]> {
        let mut pts = Vec::new();
        // Floor (z = 0) & stepped ceiling (z = 3.6 in hall, z = 2.8 in corridor).
        add_rect_xy(&mut pts, 0.0, 16.0, 0.0, 10.0, 0.0, step);
        add_rect_xy(&mut pts, 10.0, 16.0, 10.0, 20.0, 0.0, step);
        add_rect_xy(&mut pts, 0.0, 16.0, 0.0, 10.0, 3.6, step);
        add_rect_xy(&mut pts, 10.0, 16.0, 10.0, 20.0, 2.8, step);

        // Outer L-shaped perimeter walls.
        add_wall_segment(&mut pts, [0.0, 0.0], [16.0, 0.0], 0.0, 3.6, step);
        add_wall_segment(&mut pts, [16.0, 0.0], [16.0, 20.0], 0.0, 3.6, step);
        add_wall_segment(&mut pts, [16.0, 20.0], [10.0, 20.0], 0.0, 2.8, step);
        add_wall_segment(&mut pts, [10.0, 20.0], [10.0, 10.0], 0.0, 2.8, step);
        add_wall_segment(&mut pts, [10.0, 10.0], [0.0, 10.0], 0.0, 3.6, step);
        add_wall_segment(&mut pts, [0.0, 10.0], [0.0, 0.0], 0.0, 3.6, step);

        // Asymmetric diagonal partition, pillars, and raised blocks.
        add_wall_segment(&mut pts, [2.5, 2.0], [6.5, 4.8], 0.0, 2.4, step);
        add_box(&mut pts, 11.2, 12.6, 2.2, 3.4, 0.0, 3.6, step);
        add_box(&mut pts, 7.0, 8.8, 6.2, 7.6, 0.0, 1.5, step);
        add_box(&mut pts, 12.0, 14.5, 13.0, 15.2, 0.0, 1.2, step);
        add_box(&mut pts, 10.2, 11.4, 16.8, 18.2, 0.0, 2.8, step);
        add_wall_segment(&mut pts, [1.5, 7.5], [4.5, 8.5], 0.0, 2.0, step);
        pts
    }

    /// Extract a synthetic LiDAR scan in body frame around `T_map_body = (r_true, t_true)`.
    fn sample_body_scan(
        map: &[[f64; 3]],
        r_map_body: &[[f64; 3]; 3],
        t_map_body: [f64; 3],
        max_range: f64,
        stride: usize,
        noise_m: f64,
        seed: u64,
    ) -> Vec<[f64; 3]> {
        let r_inv = transpose3(r_map_body);
        let r2_max = max_range * max_range;
        let mut rng = Rng64(seed);
        let mut scan = Vec::new();
        for (i, &mp) in map.iter().enumerate() {
            if i % stride != 0 {
                continue;
            }
            let diff = sub3(mp, t_map_body);
            let r2 = diff[0] * diff[0] + diff[1] * diff[1] + diff[2] * diff[2];
            if r2 > r2_max || r2 < 0.25 {
                continue;
            }
            let mut bp = mat3_vec(&r_inv, diff);
            if noise_m > 0.0 {
                bp[0] += rng.uniform(-noise_m, noise_m);
                bp[1] += rng.uniform(-noise_m, noise_m);
                bp[2] += rng.uniform(-noise_m, noise_m);
            }
            scan.push(bp);
        }
        scan
    }

    fn rotation_error_deg(r_est: &[[f64; 3]; 3], r_true: &[[f64; 3]; 3]) -> f64 {
        let rel = mat3_mul(&transpose3(r_true), r_est);
        let trace = rel[0][0] + rel[1][1] + rel[2][2];
        let cos_ang = ((trace - 1.0) * 0.5).clamp(-1.0, 1.0);
        cos_ang.acos().to_degrees()
    }

    fn yaw_from_rot(r: &[[f64; 3]; 3]) -> f64 {
        r[1][0].atan2(r[0][0])
    }

    fn angle_diff_deg(a: f64, b: f64) -> f64 {
        let mut d = (a - b) % (2.0 * PI);
        if d > PI {
            d -= 2.0 * PI;
        }
        if d < -PI {
            d += 2.0 * PI;
        }
        d.abs().to_degrees()
    }

    #[test]
    fn synthetic_indoor_360_yaw_and_tilt_recovery() {
        let map = build_asymmetric_indoor_map(0.25);

        for &num_threads in &[1usize, 4usize] {
            let cfg = Bbs3dConfig {
                min_level_res: 1.0,
                max_level: 5,
                trans_search_margin: 2.0,
                roll_pitch_margin: 0.10,
                yaw_search_min: -PI,
                yaw_search_max: PI,
                score_threshold: 0.80,
                source_voxel_size: 0.5,
                source_max_range: 14.0,
                timeout_ms: 15_000,
                num_threads,
            };
            let mut loc = Bbs3dLocalizer::new(cfg.clone());
            assert!(loc.set_map(&map));
            assert!(loc.has_map());

            // Test poses across hall & L-corridor, full 360° yaw, and non-zero roll/pitch.
            let cases: [([f64; 3], [f64; 3], [f64; 2]); 5] = [
                ([4.73, 5.28, 0.82], [0.06, -0.05, 0.0], [0.06, -0.05]),
                ([12.37, 6.41, 0.91], [-0.08, 0.07, 1.29], [-0.08, 0.07]),
                ([13.15, 14.62, 0.68], [0.05, 0.04, 2.84], [0.05, 0.04]),
                ([8.42, 3.17, 1.15], [-0.04, -0.07, -2.35], [-0.04, -0.07]),
                // Residual roll/pitch tilt (0.06 rad) left inside roll_pitch_margin (0.10 rad).
                ([5.60, 7.35, 0.77], [0.06, -0.05, -0.78], [0.0, 0.0]),
            ];

            for (idx, &(t_true, rpy_true, body_level_rp)) in cases.iter().enumerate() {
                let r_true = rpy_to_rot(rpy_true[0], rpy_true[1], rpy_true[2]);
                let body_to_level = rpy_to_rot(body_level_rp[0], body_level_rp[1], 0.0);
                let scan = sample_body_scan(&map, &r_true, t_true, 14.0, 3, 0.02, 100 + idx as u64);

                let res = loc.localize(&scan, body_to_level, None);
                assert!(
                    res.success,
                    "case {idx} (threads={num_threads}) failed: {}",
                    res.message
                );
                assert!(!res.timed_out && !res.cancelled);

                let (t_est, quat) = res.pose_to_xyz_quat();
                let qnorm = (quat[0] * quat[0]
                    + quat[1] * quat[1]
                    + quat[2] * quat[2]
                    + quat[3] * quat[3])
                    .sqrt();
                assert!((qnorm - 1.0).abs() < 1e-6);

                let pos_err = ((t_est[0] - t_true[0]).powi(2)
                    + (t_est[1] - t_true[1]).powi(2)
                    + (t_est[2] - t_true[2]).powi(2))
                .sqrt();
                let r_est = [
                    [res.pose[0][0], res.pose[0][1], res.pose[0][2]],
                    [res.pose[1][0], res.pose[1][1], res.pose[1][2]],
                    [res.pose[2][0], res.pose[2][1], res.pose[2][2]],
                ];
                let yaw_err = angle_diff_deg(yaw_from_rot(&r_est), yaw_from_rot(&r_true));
                let rot_err = rotation_error_deg(&r_est, &r_true);

                assert!(
                    pos_err < cfg.min_level_res,
                    "case {idx} (threads={num_threads}) pos_err={pos_err:.3}m >= {:.3}m (est={t_est:?}, true={t_true:?})",
                    cfg.min_level_res
                );
                assert!(
                    yaw_err < 10.0,
                    "case {idx} (threads={num_threads}) yaw_err={yaw_err:.2} deg >= 10 deg"
                );
                assert!(
                    rot_err < 10.0,
                    "case {idx} (threads={num_threads}) rot_err={rot_err:.2} deg >= 10 deg"
                );
                assert!(res.score_percentage >= cfg.score_threshold);
            }
        }
    }

    #[test]
    fn large_body_tilt_composed_via_body_to_level() {
        let map = build_asymmetric_indoor_map(0.25);
        let cfg = Bbs3dConfig {
            min_level_res: 1.0,
            max_level: 5,
            roll_pitch_margin: 0.05,
            score_threshold: 0.85,
            source_voxel_size: 0.5,
            source_max_range: 14.0,
            num_threads: 2,
            ..Bbs3dConfig::default()
        };
        let mut loc = Bbs3dLocalizer::new(cfg.clone());
        assert!(loc.set_map(&map));

        // Large body tilt (0.35 rad roll, -0.28 rad pitch — well outside roll_pitch_margin=0.05)
        // removed by `body_to_level` and re-composed into returned `T_map_body`.
        let t_true = [6.35, 4.82, 0.95];
        let body_to_level = rpy_to_rot(0.35, -0.28, 0.0);
        let r_map_level_true = rpy_to_rot(0.0, 0.0, -1.92);
        let r_map_body_true = mat3_mul(&r_map_level_true, &body_to_level);

        let scan = sample_body_scan(&map, &r_map_body_true, t_true, 14.0, 3, 0.0, 777);
        let res = loc.localize(&scan, body_to_level, None);
        assert!(res.success, "localize failed: {}", res.message);

        let (t_est, _) = res.pose_to_xyz_quat();
        let pos_err = ((t_est[0] - t_true[0]).powi(2)
            + (t_est[1] - t_true[1]).powi(2)
            + (t_est[2] - t_true[2]).powi(2))
        .sqrt();
        let r_est = [
            [res.pose[0][0], res.pose[0][1], res.pose[0][2]],
            [res.pose[1][0], res.pose[1][1], res.pose[1][2]],
            [res.pose[2][0], res.pose[2][1], res.pose[2][2]],
        ];
        let rot_err = rotation_error_deg(&r_est, &r_map_body_true);
        assert!(pos_err < cfg.min_level_res, "pos_err={pos_err:.3}m");
        assert!(rot_err < 10.0, "rot_err={rot_err:.2} deg");
    }

    #[test]
    fn multifloor_vertical_z_discrimination() {
        let step = 0.25;
        let mut map = Vec::new();
        // Floor 1: z in [0.0, 3.0], Floor 2: z in [4.2, 7.2] with distinct interior features.
        for &(z0, z1) in &[(0.0, 3.0), (4.2, 7.2)] {
            add_rect_xy(&mut map, 0.0, 12.0, 0.0, 10.0, z0, step);
            add_rect_xy(&mut map, 0.0, 12.0, 0.0, 10.0, z1, step);
            add_wall_segment(&mut map, [0.0, 0.0], [12.0, 0.0], z0, z1, step);
            add_wall_segment(&mut map, [12.0, 0.0], [12.0, 10.0], z0, z1, step);
            add_wall_segment(&mut map, [12.0, 10.0], [0.0, 10.0], z0, z1, step);
            add_wall_segment(&mut map, [0.0, 10.0], [0.0, 0.0], z0, z1, step);
        }
        // Floor 1 unique asymmetric structures.
        add_box(&mut map, 2.0, 4.0, 2.0, 4.0, 0.0, 3.0, step);
        add_wall_segment(&mut map, [7.0, 1.0], [10.5, 4.5], 0.0, 2.2, step);
        // Floor 2 unique asymmetric structures (different quadrants + heights).
        add_box(&mut map, 7.5, 9.5, 6.0, 8.5, 4.2, 7.2, step);
        add_wall_segment(&mut map, [1.5, 6.5], [5.5, 8.5], 4.2, 6.5, step);
        add_box(&mut map, 4.5, 6.0, 1.5, 3.0, 4.2, 5.8, step);

        // Capture scans strictly from Floor 1 and strictly from Floor 2 (same XY, different Z).
        let floor1_pts: Vec<[f64; 3]> = map.iter().copied().filter(|p| p[2] <= 3.1).collect();
        let floor2_pts: Vec<[f64; 3]> = map.iter().copied().filter(|p| p[2] >= 4.1).collect();

        // Verify Z discrimination deterministically under both single- and multi-threaded search.
        for &threads in &[1usize, 4usize] {
            let cfg = Bbs3dConfig {
                min_level_res: 1.0,
                max_level: 5,
                trans_search_margin: 1.5,
                roll_pitch_margin: 0.05,
                score_threshold: 0.85,
                source_voxel_size: 0.5,
                source_max_range: 12.0,
                num_threads: threads,
                ..Bbs3dConfig::default()
            };
            let mut loc = Bbs3dLocalizer::new(cfg.clone());
            assert!(loc.set_map(&map));

            let t1 = [6.15, 5.25, 0.85];
            let r1 = rpy_to_rot(0.0, 0.0, 0.92);
            let scan1 = sample_body_scan(&floor1_pts, &r1, t1, 12.0, 2, 0.0, 11);
            let res1 = loc.localize(&scan1, identity_rot(), None);
            assert!(res1.success, "floor 1 (threads={threads}) failed: {}", res1.message);
            let (est1, _) = res1.pose_to_xyz_quat();
            assert!(
                (est1[2] - t1[2]).abs() < cfg.min_level_res,
                "floor 1 (threads={threads}) Z mismatch: est={est1:?} true={t1:?}"
            );

            let t2 = [6.15, 5.25, 5.05];
            let r2 = rpy_to_rot(0.0, 0.0, -2.14);
            let scan2 = sample_body_scan(&floor2_pts, &r2, t2, 12.0, 2, 0.0, 22);
            let res2 = loc.localize(&scan2, identity_rot(), None);
            assert!(res2.success, "floor 2 (threads={threads}) failed: {}", res2.message);
            let (est2, _) = res2.pose_to_xyz_quat();
            assert!(
                (est2[2] - t2[2]).abs() < cfg.min_level_res,
                "floor 2 (threads={threads}) Z mismatch: est={est2:?} true={t2:?}"
            );
            assert!(
                (est2[2] - est1[2]).abs() > 3.0,
                "floors not separated in Z (threads={threads}): est1={est1:?}, est2={est2:?}"
            );
        }
    }

    #[test]
    fn edge_cases_and_cancel_and_timeout() {
        let mut loc = Bbs3dLocalizer::new(Bbs3dConfig::default());

        // 1. Empty & non-finite maps rejected.
        assert!(!loc.set_map(&[]));
        assert!(!loc.set_map(&[[f64::NAN, 0.0, 0.0], [0.0, f64::INFINITY, 0.0]]));
        assert!(!loc.has_map());
        let no_map = loc.localize(&[[1.0, 0.0, 0.0]; 30], identity_rot(), None);
        assert!(!no_map.success && no_map.message == "map not set");

        let map = build_asymmetric_indoor_map(0.35);
        assert!(loc.set_map(&map));

        // 2. Empty scan rejected.
        let empty_scan = loc.localize(&[], identity_rot(), None);
        assert!(!empty_scan.success && empty_scan.message == "scan empty");

        // 3. Too small scan (<20 points after filtering) rejected.
        let tiny_scan: Vec<[f64; 3]> = (0..15).map(|i| [i as f64 * 0.6, 1.0, 0.5]).collect();
        let small_res = loc.localize(&tiny_scan, identity_rot(), None);
        assert!(
            !small_res.success && small_res.message == "scan too small after BBS filtering",
            "unexpected message: {}",
            small_res.message
        );

        // 4. NaN in body_to_level rejected.
        let mut bad_rot = identity_rot();
        bad_rot[1][2] = f64::NAN;
        let nan_rot_res = loc.localize(&map[..200], bad_rot, None);
        assert!(
            !nan_rot_res.success && nan_rot_res.message == "scan orientation invalid",
            "unexpected message: {}",
            nan_rot_res.message
        );

        // 5. Unmatchable scan rejected cleanly by score_threshold.
        let mut alien_scan = Vec::new();
        for i in 0..80 {
            let a = (i as f64) * 0.15;
            // Tight vertical helix spanning 18m in Z (cannot fit inside a 3.6m tall room).
            alien_scan.push([1.5 * a.cos(), 1.5 * a.sin(), (i as f64) * 0.25 - 9.0]);
        }
        let no_match = loc.localize(&alien_scan, identity_rot(), None);
        assert!(
            !no_match.success && !no_match.timed_out && !no_match.cancelled,
            "expected no-match, got {no_match:?}"
        );
        assert_eq!(no_match.message, "bbs3d_no_match");

        // 6. External AtomicBool pre-cancel returns cancelled immediately.
        let cancel_flag = AtomicBool::new(true);
        let cancelled = loc.localize(&map[..200], identity_rot(), Some(&cancel_flag));
        assert!(!cancelled.success && cancelled.cancelled && !cancelled.timed_out);
        assert_eq!(cancelled.message, "bbs3d_cancelled");

        // 7. Timeout triggers deterministically on huge unmatchable search volume with 1ms cap.
        let mut slow_loc = Bbs3dLocalizer::new(Bbs3dConfig {
            min_level_res: 0.2,
            max_level: 4,
            trans_search_margin: 80.0,
            roll_pitch_margin: 0.20,
            score_threshold: 0.05,
            source_voxel_size: 0.5,
            source_max_range: 25.0,
            timeout_ms: 1,
            num_threads: 1,
            ..Bbs3dConfig::default()
        });
        assert!(slow_loc.set_map(&map));
        let timed = slow_loc.localize(&alien_scan, identity_rot(), None);
        assert!(
            !timed.success && timed.timed_out && !timed.cancelled,
            "expected timeout, got {timed:?}"
        );
        assert_eq!(timed.message, "bbs3d_timed_out");
    }

    #[test]
    fn large_utm_coordinate_offset_exact_recovery() {
        let base_map = build_asymmetric_indoor_map(0.3);
        let utm = [512_345.0, 4_123_456.0, 128.5];
        let utm_map: Vec<[f64; 3]> = base_map
            .iter()
            .map(|p| [p[0] + utm[0], p[1] + utm[1], p[2] + utm[2]])
            .collect();

        let cfg = Bbs3dConfig {
            min_level_res: 1.0,
            max_level: 5,
            roll_pitch_margin: 0.05,
            score_threshold: 0.85,
            source_voxel_size: 0.5,
            source_max_range: 14.0,
            num_threads: 2,
            ..Bbs3dConfig::default()
        };
        let mut loc = Bbs3dLocalizer::new(cfg.clone());
        assert!(loc.set_map(&utm_map));

        let t_true = [utm[0] + 6.4, utm[1] + 4.3, utm[2] + 0.8];
        let r_true = rpy_to_rot(0.0, 0.0, 1.73);
        let scan = sample_body_scan(&utm_map, &r_true, t_true, 14.0, 3, 0.0, 99);
        let res = loc.localize(&scan, identity_rot(), None);
        assert!(res.success, "UTM localize failed: {}", res.message);

        let (t_est, _) = res.pose_to_xyz_quat();
        let pos_err = ((t_est[0] - t_true[0]).powi(2)
            + (t_est[1] - t_true[1]).powi(2)
            + (t_est[2] - t_true[2]).powi(2))
        .sqrt();
        assert!(pos_err < cfg.min_level_res, "UTM pos_err={pos_err:.3}m");
    }

    #[test]
    fn bench_50k_room_map_and_500_point_scan() {
        // Build 50,000-point room map (~0.125m spacing) + 500-point noisy scan.
        let mut map = build_asymmetric_indoor_map(0.125);
        if map.len() > 50_000 {
            let step_pick = map.len() as f64 / 50_000.0;
            let mut sampled = Vec::with_capacity(50_000);
            for i in 0..50_000 {
                sampled.push(map[(i as f64 * step_pick) as usize]);
            }
            map = sampled;
        }

        let t_true = [11.65, 7.82, 0.94];
        let rpy_true = [0.05, -0.04, 2.18];
        let r_true = rpy_to_rot(rpy_true[0], rpy_true[1], rpy_true[2]);
        let body_to_level = rpy_to_rot(rpy_true[0], rpy_true[1], 0.0);

        let raw_scan = sample_body_scan(&map, &r_true, t_true, 15.0, 1, 0.03, 2026);
        let stride = (raw_scan.len() / 500).max(1);
        let scan: Vec<[f64; 3]> = raw_scan.into_iter().step_by(stride).take(500).collect();

        for &threads in &[1usize, 4usize] {
            let cfg = Bbs3dConfig {
                min_level_res: 1.0,
                max_level: 6,
                trans_search_margin: 2.0,
                roll_pitch_margin: 0.10,
                yaw_search_min: -PI,
                yaw_search_max: PI,
                score_threshold: 0.75,
                source_voxel_size: 0.5,
                source_max_range: 25.0,
                timeout_ms: 15_000,
                num_threads: threads,
            };
            let mut loc = Bbs3dLocalizer::new(cfg.clone());
            let t_map0 = Instant::now();
            assert!(loc.set_map(&map));
            let set_map_ms = t_map0.elapsed().as_secs_f64() * 1e3;

            let res = loc.localize(&scan, body_to_level, None);
            assert!(res.success, "bench failed: {}", res.message);

            let (t_est, _) = res.pose_to_xyz_quat();
            let pos_err = ((t_est[0] - t_true[0]).powi(2)
                + (t_est[1] - t_true[1]).powi(2)
                + (t_est[2] - t_true[2]).powi(2))
            .sqrt();
            let r_est = [
                [res.pose[0][0], res.pose[0][1], res.pose[0][2]],
                [res.pose[1][0], res.pose[1][1], res.pose[1][2]],
                [res.pose[2][0], res.pose[2][1], res.pose[2][2]],
            ];
            let yaw_err = angle_diff_deg(yaw_from_rot(&r_est), yaw_from_rot(&r_true));

            println!(
                "[BBS3D bench] map_pts={} scan_pts={} threads={} set_map={:.2}ms localize={:.2}ms score={:.3} pos_err={:.3}m yaw_err={:.2}deg",
                map.len(),
                scan.len(),
                threads,
                set_map_ms,
                res.elapsed_ms,
                res.score_percentage,
                pos_err,
                yaw_err
            );
            assert!(pos_err < cfg.min_level_res);
            assert!(yaw_err < 10.0);
        }
    }

    #[test]
    fn localize_reports_progress() {
        let map = build_asymmetric_indoor_map(0.25);
        let cfg = Bbs3dConfig {
            min_level_res: 1.0,
            max_level: 5,
            roll_pitch_margin: 0.05,
            score_threshold: 0.80,
            source_voxel_size: 0.5,
            source_max_range: 14.0,
            num_threads: 2,
            ..Bbs3dConfig::default()
        };
        let mut loc = Bbs3dLocalizer::new(cfg);
        assert!(loc.set_map(&map));
        let t_true = [6.4, 4.3, 0.8];
        let r_true = rpy_to_rot(0.0, 0.0, 1.2);
        let scan = sample_body_scan(&map, &r_true, t_true, 14.0, 3, 0.0, 77);
        let progress = AtomicU32::new(0);
        let res = loc.localize_with_progress(&scan, identity_rot(), None, Some(&progress));
        assert!(res.success, "localize_with_progress failed: {}", res.message);
        assert_eq!(progress.load(AtomicOrdering::Relaxed), 1000);
    }

    #[test]
    fn bench_indoor_field_preset() {
        let map = build_asymmetric_indoor_map(0.125);
        let t_true = [11.65, 7.82, 0.94];
        let rpy_true = [0.01, -0.01, 2.18];
        let r_true = rpy_to_rot(rpy_true[0], rpy_true[1], rpy_true[2]);
        let body_to_level = rpy_to_rot(rpy_true[0], rpy_true[1], 0.0);

        let raw_scan = sample_body_scan(&map, &r_true, t_true, 8.0, 2, 0.02, 2027);
        let stride = (raw_scan.len() / 600).max(1);
        let mut scan: Vec<[f64; 3]> = raw_scan.into_iter().step_by(stride).take(600).collect();
        // Inject 10% moved-furniture outliers so BnB must branch deeply (realistic field load).
        let mut rng = Rng64(9999);
        for i in 0..(scan.len() / 10) {
            scan[i * 10] = [
                rng.uniform(-5.0, 5.0),
                rng.uniform(-5.0, 5.0),
                rng.uniform(0.2, 2.5),
            ];
        }

        let cfg = Bbs3dConfig::indoor_field();
        let mut loc = Bbs3dLocalizer::new(cfg.clone());
        let t_map0 = Instant::now();
        assert!(loc.set_map(&map));
        let set_map_ms = t_map0.elapsed().as_secs_f64() * 1e3;

        let res = loc.localize(&scan, body_to_level, None);
        assert!(res.success, "indoor_field bench failed: {}", res.message);
        let (t_est, _) = res.pose_to_xyz_quat();
        let pos_err = ((t_est[0] - t_true[0]).powi(2)
            + (t_est[1] - t_true[1]).powi(2)
            + (t_est[2] - t_true[2]).powi(2))
        .sqrt();
        println!(
            "[BBS3D indoor_field] map_pts={} scan_pts={} threads={} set_map={:.2}ms localize={:.2}ms score={:.3} pos_err={:.3}m",
            map.len(),
            scan.len(),
            cfg.num_threads,
            set_map_ms,
            res.elapsed_ms,
            res.score_percentage,
            pos_err
        );
        assert!(pos_err < cfg.min_level_res * 2.0, "pos_err={pos_err:.3}m");
    }

    #[test]
    fn dense_grid_matches_sparse_across_word_boundary() {
        // Exercise negative coordinates and Z indices straddling the 64-bit word boundary.
        let pts = [
            [-5i64, -3, -2],
            [0, 0, 0],
            [2, 4, 62],
            [2, 4, 63],
            [2, 4, 64],
            [5, 7, 127],
            [5, 7, 128],
        ];
        let mut dense = DenseBitGrid::try_new(-5, 5, -3, 7, -2, 128).expect("dense fits");
        let mut sparse = FlatVoxelSet::with_capacity(16);
        for [x, y, z] in pts {
            dense.insert(x, y, z);
            sparse.insert(x, y, z);
        }

        let d_dil = dense.dilate_3x3x3().expect("dilated dense fits");
        let s_dil = dilate_symmetric_3x3x3(&sparse);
        for x in -7..=7 {
            for y in -5..=9 {
                for z in -4..=130 {
                    assert_eq!(
                        d_dil.contains(x, y, z),
                        s_dil.contains(x, y, z),
                        "dilation mismatch at ({x}, {y}, {z})"
                    );
                }
            }
        }

        let d_coarse = dense.coarsen_div2();
        let mut s_coarse = FlatVoxelSet::with_capacity(16);
        sparse.for_each_coord(|[x, y, z]| {
            s_coarse.insert(x.div_euclid(2), y.div_euclid(2), z.div_euclid(2));
        });
        for x in -4..=4 {
            for y in -3..=5 {
                for z in -2..=66 {
        assert!(d_coarse.contains(x, y, z) == s_coarse.contains(x, y, z), "coarsen mismatch at ({x}, {y}, {z})");
                }
            }
        }
    }

    // Verify parallel f32 set_map and LTBBS3D1 cache roundtrip match serial f64 pyramid exactly.
    #[test]
    fn f32_parallel_and_cache_roundtrip() {
        let mut pts_f32 = Vec::with_capacity(300_000);
        let mut pts_f64 = Vec::with_capacity(300_000);
        for i in 0..300_000usize {
            let p = [
                (i % 100) as f32 * 0.2 - 10.0,
                ((i / 100) % 60) as f32 * 0.2 - 6.0,
                ((i / 6000) % 10) as f32 * 0.3,
            ];
            pts_f32.push(p);
            pts_f64.push([p[0] as f64, p[1] as f64, p[2] as f64]);
        }
        let cfg = Bbs3dConfig::indoor_field();
        let mut ref_loc = Bbs3dLocalizer::new(cfg.clone());
        let mut par_loc = Bbs3dLocalizer::new(cfg.clone());
        assert!(ref_loc.set_map(&pts_f64));
        assert!(par_loc.set_map_f32(&pts_f32));
        assert_eq!(ref_loc.map_bounds(), par_loc.map_bounds());
        let rp = ref_loc.pyramid.as_ref().unwrap();
        let pp = par_loc.pyramid.as_ref().unwrap();
        assert_eq!(rp.levels.len(), pp.levels.len());
        let assert_grid_eq = |a: &VoxelGrid, b: &VoxelGrid| match (a, b) {
            (VoxelGrid::Dense(da), VoxelGrid::Dense(db)) => {
                assert_eq!((da.min_x, da.min_y, da.min_z, da.sx, da.sy, da.sz), (db.min_x, db.min_y, db.min_z, db.sx, db.sy, db.sz));
                assert_eq!(da.bits, db.bits);
            }
            _ => panic!("expected dense grids"),
        };
        assert_grid_eq(&rp.raw_half, &pp.raw_half);
        for (a, b) in rp.levels.iter().zip(pp.levels.iter()) {
            assert_grid_eq(a, b);
        }

        let cache_path = std::env::temp_dir().join(format!(
            "lt_bbs3d_cache_{}_{}.bin",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        par_loc.save_pyramid_cache(&cache_path, 4242, 999).unwrap();

        let mut loaded = Bbs3dLocalizer::new(cfg.clone());
        assert!(!loaded.load_pyramid_cache(&cache_path, 4243, 999));
        assert!(!loaded.load_pyramid_cache(&cache_path, 4242, 1000));
        assert!(loaded.load_pyramid_cache(&cache_path, 4242, 999));
        let lp = loaded.pyramid.as_ref().unwrap();
        assert_grid_eq(&rp.raw_half, &lp.raw_half);
        for (a, b) in rp.levels.iter().zip(lp.levels.iter()) {
            assert_grid_eq(a, b);
        }

        let mut bad_cfg = cfg;
        bad_cfg.min_level_res = 0.4;
        let mut wrong_cfg = Bbs3dLocalizer::new(bad_cfg);
        assert!(!wrong_cfg.load_pyramid_cache(&cache_path, 4242, 999));

        let mut bytes = fs::read(&cache_path).unwrap();
        bytes.push(0);
        fs::write(&cache_path, &bytes).unwrap();
        assert!(!loaded.load_pyramid_cache(&cache_path, 4242, 999));
        let _ = fs::remove_file(&cache_path);
    }
}
