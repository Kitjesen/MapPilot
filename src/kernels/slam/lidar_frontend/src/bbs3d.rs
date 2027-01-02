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
use std::sync::{Mutex, OnceLock};
use std::thread;
use std::time::{Duration, Instant};

use crate::math::{is_finite3, is_finite_mat3, mat3_mul, mat3_vec};

const BBS3D_CACHE_MAGIC: &[u8; 8] = b"LTBBS3D1";
const BBS3D_CACHE_END_MAGIC: &[u8; 8] = b"LTBBS3DE";
const BBS3D_CACHE_VERSION: u32 = 1;
const MIN_FILTERED_SCAN_POINTS: usize = 20;
const MAX_ALLOWED_LEVEL: usize = 16;
const PACK_BIAS: i64 = 1 << 20;
const PACK_LIMIT: i64 = 1 << 21;
const PACK_MASK21: u64 = (1u64 << 21) - 1;
const MAX_ROT_CACHE_ENTRIES_PER_LEVEL: usize = 4096;
const MAX_BNB_QUEUE_SIZE: usize = 256_000;
const TOP_K_HYPOTHESES: usize = 3;
const HYPOTHESIS_SEP_XY_M: f64 = 1.5;
const HYPOTHESIS_SEP_Z_M: f64 = 1.0;
const HYPOTHESIS_SEP_YAW_RAD: f64 = PI / 6.0;
const GROUND_POINT_WEIGHT: u32 = 1;
const STRUCTURE_POINT_WEIGHT: u32 = 3;
const POLL_MASK: u32 = 63;
const MAX_DENSE_AXIS: i64 = 8192;
const MAX_DENSE_WORDS: usize = 8_388_608; // 64 MiB cap (8x smaller & 20x faster than Sparse hash sets).
const MASK_NOT_Z7: u64 = 0x7F7F_7F7F_7F7F_7F7F;
const MASK_NOT_Z0: u64 = 0xFEFE_FEFE_FEFE_FEFE;
const MASK_Z0_BITS: u64 = 0x0101_0101_0101_0101;
const MASK_Z7_BITS: u64 = 0x8080_8080_8080_8080;

/// Default local-tile crop half-extents `[x, y, z]` in meters (`+-28 m XY, +-12 m Z`)
/// for compact on-demand coarse recovery pyramids (~3-5 MB, < 25 ms build).
pub const DEFAULT_LOCAL_TILE_HALF_EXTENTS_M: [f64; 3] = [28.0, 28.0, 12.0];

static CACHE_TMP_SEQ: AtomicU64 = AtomicU64::new(0);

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

/// A separated pose hypothesis returned alongside the primary match by 3D-BBS.
#[derive(Clone, Debug, PartialEq)]
pub struct Bbs3dCandidate {
    /// Row-major 4x4 SE(3) homogeneous transform `T_map_body`.
    pub pose: [[f64; 4]; 4],
    /// Matched weighted fraction of filtered source points in `[0.0, 1.0]`.
    pub score_percentage: f64,
}

impl Bbs3dCandidate {
    /// Convert `self.pose` (`T_map_body`) to `([x, y, z], [qx, qy, qz, qw])`.
    pub fn pose_to_xyz_quat(&self) -> ([f64; 3], [f64; 4]) {
        mat4_to_xyz_quat(&self.pose)
    }

    /// Convert `self.pose` to column-major `[f32; 16]` for `MapIcp` / `reloc_core`.
    pub fn pose_to_col_major_f32(&self) -> [f32; 16] {
        mat4_to_col_major_f32(&self.pose)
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
    /// Separated runner-up hypotheses (`> 1.5 m XY`, `> 1.0 m Z`, or `> 30 deg` yaw)
    /// retained for downstream ambiguity verification (e.g. identical floors / 180-deg corridors).
    pub runner_ups: Vec<Bbs3dCandidate>,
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
            runner_ups: Vec::new(),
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

    /// Borrow separated runner-up hypotheses discovered during search.
    pub fn runner_ups(&self) -> &[Bbs3dCandidate] {
        &self.runner_ups
    }

    /// Convert `self.pose` (`T_map_body`) to `([x, y, z], [qx, qy, qz, qw])`.
    pub fn pose_to_xyz_quat(&self) -> ([f64; 3], [f64; 4]) {
        mat4_to_xyz_quat(&self.pose)
    }

    /// Convert `self.pose` to column-major `[f32; 16]` for `MapIcp` / `reloc_core`.
    pub fn pose_to_col_major_f32(&self) -> [f32; 16] {
        mat4_to_col_major_f32(&self.pose)
    }
}

fn mat4_to_xyz_quat(pose: &[[f64; 4]; 4]) -> ([f64; 3], [f64; 4]) {
    let r = [
        [pose[0][0], pose[0][1], pose[0][2]],
        [pose[1][0], pose[1][1], pose[1][2]],
        [pose[2][0], pose[2][1], pose[2][2]],
    ];
    let [qw, qx, qy, qz] = rot_to_quat_wxyz(&r);
    ([pose[0][3], pose[1][3], pose[2][3]], [qx, qy, qz, qw])
}

fn mat4_to_col_major_f32(p: &[[f64; 4]; 4]) -> [f32; 16] {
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
    /// Fuses Z+Y into one parallel pass per X-slice and gathers X in parallel (zero `z_dil` buffer).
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
        let row_words = o_sy * out_wpz;

        // Pass 1+2 fused (Z then Y per X-slice): independent per `x`, zero `z_dil` allocation.
        let mut zy_dil = vec![0u64; in_sx * row_words];
        let src_bits = &self.bits;
        let dilate_zy_chunk = |x_start: usize, dst_chunk: &mut [u64]| {
            let x_cnt = dst_chunk.len() / row_words.max(1);
            for dx in 0..x_cnt {
                let x = x_start + dx;
                let src_row = x * in_sy * in_wpz;
                let dst_row = dx * row_words;
                for y in 0..in_sy {
                    let sb = src_row + y * in_wpz;
                    for wi in 0..in_wpz {
                        let w = src_bits[sb + wi];
                        if w == 0 {
                            continue;
                        }
                        let v0 = w | (w << 1) | (w << 2);
                        dst_chunk[dst_row + y * out_wpz + wi] |= v0;
                        dst_chunk[dst_row + (y + 1) * out_wpz + wi] |= v0;
                        dst_chunk[dst_row + (y + 2) * out_wpz + wi] |= v0;
                        let carry = (w >> 63) | (w >> 62);
                        if carry != 0 {
                            let wi1 = wi + 1;
                            dst_chunk[dst_row + y * out_wpz + wi1] |= carry;
                            dst_chunk[dst_row + (y + 1) * out_wpz + wi1] |= carry;
                            dst_chunk[dst_row + (y + 2) * out_wpz + wi1] |= carry;
                        }
                    }
                }
            }
        };

        let workers = thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(2)
            .clamp(2, 8);
        if total >= 131_072 && in_sx >= workers {
            let x_per = in_sx.div_ceil(workers);
            let elem_per = x_per * row_words;
            thread::scope(|s| {
                for (ci, dst_chunk) in zy_dil.chunks_mut(elem_per).enumerate() {
                    let x_start = ci * x_per;
                    s.spawn(move || dilate_zy_chunk(x_start, dst_chunk));
                }
            });
        } else {
            dilate_zy_chunk(0, &mut zy_dil);
        }

        // Pass 3 (X gather): each output slice `ox` reads `zy_dil[ox-2..=ox]`, 100% data-parallel.
        let mut out_bits = vec![0u64; o_sx * row_words];
        let zy_ref = &zy_dil;
        let gather_x_chunk = |ox_start: usize, dst_chunk: &mut [u64]| {
            let ox_cnt = dst_chunk.len() / row_words.max(1);
            for dox in 0..ox_cnt {
                let ox = ox_start + dox;
                let dst = &mut dst_chunk[dox * row_words..(dox + 1) * row_words];
                let x_lo = ox.saturating_sub(2);
                let x_hi = ox.min(in_sx - 1);
                if x_lo <= x_hi {
                    let s0 = &zy_ref[x_lo * row_words..(x_lo + 1) * row_words];
                    dst.copy_from_slice(s0);
                    for ix in (x_lo + 1)..=x_hi {
                        let si = &zy_ref[ix * row_words..(ix + 1) * row_words];
                        for k in 0..row_words {
                            dst[k] |= si[k];
                        }
                    }
                }
            }
        };
        if total >= 131_072 && o_sx >= workers {
            let ox_per = o_sx.div_ceil(workers);
            let elem_per = ox_per * row_words;
            thread::scope(|s| {
                for (ci, dst_chunk) in out_bits.chunks_mut(elem_per).enumerate() {
                    let ox_start = ci * ox_per;
                    s.spawn(move || gather_x_chunk(ox_start, dst_chunk));
                }
            });
        } else {
            gather_x_chunk(0, &mut out_bits);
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
        #[inline(always)]
        fn fold64_to_32(w: u64) -> u32 {
            let mut x = (w | (w >> 1)) & 0x5555_5555_5555_5555;
            x = (x | (x >> 1)) & 0x3333_3333_3333_3333;
            x = (x | (x >> 2)) & 0x0F0F_0F0F_0F0F_0F0F;
            x = (x | (x >> 4)) & 0x00FF_00FF_00FF_00FF;
            x = (x | (x >> 8)) & 0x0000_FFFF_0000_FFFF;
            (x | (x >> 16)) as u32
        }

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
        let out_sy = out.sy as usize;
        let out_wpz = out.words_per_z;
        let min_z_odd = (self.min_z & 1) != 0;

        for rx in 0..in_sx {
            let orx = ((self.min_x + rx as i64).div_euclid(2) - next_min_x) as usize;
            let out_row = orx * out_sy;
            let in_row = rx * in_sy;
            for ry in 0..in_sy {
                let ory = ((self.min_y + ry as i64).div_euclid(2) - next_min_y) as usize;
                let in_base = (in_row + ry) * wpz;
                let out_base = (out_row + ory) * out_wpz;
                for wi in 0..wpz {
                    let w = self.bits[in_base + wi];
                    if w == 0 {
                        continue;
                    }
                    let ow = wi >> 1;
                    if !min_z_odd {
                        let f32_bits = fold64_to_32(w) as u64;
                        if (wi & 1) == 0 {
                            out.bits[out_base + ow] |= f32_bits;
                        } else {
                            out.bits[out_base + ow] |= f32_bits << 32;
                        }
                    } else {
                        let v = (w & 1) | ((fold64_to_32(w >> 1) as u64) << 1);
                        if (wi & 1) == 0 {
                            out.bits[out_base + ow] |= v;
                        } else {
                            out.bits[out_base + ow] |= v << 32;
                            let carry = v >> 32;
                            if carry != 0 {
                                out.bits[out_base + ow + 1] |= carry;
                            }
                        }
                    }
                }
            }
        }
        out
    }
}

/// Compact tiled 8x8x8 bit-block occupancy grid (1 bit/voxel, 64 B per occupied block)
/// with separable bit-parallel `3x3x3` dilation and `div_euclid(2)` coarsening.
/// Used for large-scale 150-500 m maps where a flat dense grid exceeds `MAX_DENSE_WORDS`.
#[derive(Clone, Debug)]
struct TiledBitGrid {
    blocks: HashMap<u64, [u64; 8], FastU64BuildHasher>,
    overflow: HashMap<[i64; 3], [u64; 8]>,
}

#[inline]
fn fold4_byte(c: u8) -> u64 {
    let m = (c | (c >> 1)) & 0x55;
    let m2 = (m | (m >> 1)) & 0x33;
    ((m2 | (m2 >> 2)) & 0x0F) as u64
}

#[inline]
fn fold_yz_plane(p: u64, oy: usize, oz: usize) -> u64 {
    let b0 = fold4_byte((p as u8) | ((p >> 8) as u8)) << oz;
    let b1 = fold4_byte(((p >> 16) as u8) | ((p >> 24) as u8)) << oz;
    let b2 = fold4_byte(((p >> 32) as u8) | ((p >> 40) as u8)) << oz;
    let b3 = fold4_byte(((p >> 48) as u8) | ((p >> 56) as u8)) << oz;
    (b0 | (b1 << 8) | (b2 << 16) | (b3 << 24)) << (oy * 8)
}

impl TiledBitGrid {
    fn with_capacity(expected_blocks: usize) -> Self {
        Self {
            blocks: HashMap::with_capacity_and_hasher(expected_blocks, FastU64BuildHasher),
            overflow: HashMap::new(),
        }
    }

    #[inline(always)]
    fn insert(&mut self, ix: i64, iy: i64, iz: i64) {
        let bx = ix >> 3;
        let by = iy >> 3;
        let bz = iz >> 3;
        let lx = (ix & 7) as usize;
        let bit = 1u64 << (((iy & 7) << 3) | (iz & 7));
        if let Some(key) = pack_voxel_key(bx, by, bz) {
            self.blocks.entry(key).or_insert([0u64; 8])[lx] |= bit;
        } else {
            self.overflow.entry([bx, by, bz]).or_insert([0u64; 8])[lx] |= bit;
        }
    }

    #[inline(always)]
    fn contains(&self, ix: i64, iy: i64, iz: i64) -> bool {
        let bx = ix >> 3;
        let by = iy >> 3;
        let bz = iz >> 3;
        let lx = (ix & 7) as usize;
        let bit = 1u64 << (((iy & 7) << 3) | (iz & 7));
        if let Some(key) = pack_voxel_key(bx, by, bz) {
            self.blocks.get(&key).is_some_and(|b| (b[lx] & bit) != 0)
        } else {
            !self.overflow.is_empty()
                && self
                    .overflow
                    .get(&[bx, by, bz])
                    .is_some_and(|b| (b[lx] & bit) != 0)
        }
    }

    #[inline]
    fn or_block(&mut self, bx: i64, by: i64, bz: i64, val: [u64; 8]) {
        if let Some(key) = pack_voxel_key(bx, by, bz) {
            let dst = self.blocks.entry(key).or_insert([0u64; 8]);
            for lx in 0..8 {
                dst[lx] |= val[lx];
            }
        } else {
            let dst = self.overflow.entry([bx, by, bz]).or_insert([0u64; 8]);
            for lx in 0..8 {
                dst[lx] |= val[lx];
            }
        }
    }

    #[inline]
    fn or_slice(&mut self, bx: i64, by: i64, bz: i64, lx: usize, word: u64) {
        if let Some(key) = pack_voxel_key(bx, by, bz) {
            self.blocks.entry(key).or_insert([0u64; 8])[lx] |= word;
        } else {
            self.overflow.entry([bx, by, bz]).or_insert([0u64; 8])[lx] |= word;
        }
    }

    fn merge_from(&mut self, other: Self) {
        self.blocks.reserve(other.blocks.len());
        for (k, val) in other.blocks {
            let dst = self.blocks.entry(k).or_insert([0u64; 8]);
            for lx in 0..8 {
                dst[lx] |= val[lx];
            }
        }
        for (coord, val) in other.overflow {
            let dst = self.overflow.entry(coord).or_insert([0u64; 8]);
            for lx in 0..8 {
                dst[lx] |= val[lx];
            }
        }
    }

    fn dilate_block_into(bx: i64, by: i64, bz: i64, src: &[u64; 8], out: &mut TiledBitGrid) {
        let mut z_same = [0u64; 8];
        let mut z_neg = [0u64; 8];
        let mut z_pos = [0u64; 8];
        let (mut any_zn, mut any_zp) = (0u64, 0u64);
        for lx in 0..8 {
            let w = src[lx];
            if w == 0 {
                continue;
            }
            z_same[lx] = w | ((w & MASK_NOT_Z7) << 1) | ((w & MASK_NOT_Z0) >> 1);
            let zn = (w & MASK_Z0_BITS) << 7;
            let zp = (w & MASK_Z7_BITS) >> 7;
            z_neg[lx] = zn;
            z_pos[lx] = zp;
            any_zn |= zn;
            any_zp |= zp;
        }

        let mut emit_xy = |dz: i64, z_arr: &[u64; 8]| {
            let mut y_same = [0u64; 8];
            let mut y_neg = [0u64; 8];
            let mut y_pos = [0u64; 8];
            let (mut any_yn, mut any_yp) = (0u64, 0u64);
            for lx in 0..8 {
                let v = z_arr[lx];
                if v == 0 {
                    continue;
                }
                y_same[lx] = v | (v << 8) | (v >> 8);
                let yn = (v & 0xFF) << 56;
                let yp = v >> 56;
                y_neg[lx] = yn;
                y_pos[lx] = yp;
                any_yn |= yn;
                any_yp |= yp;
            }

            let mut emit_x = |dy: i64, y_arr: &[u64; 8]| {
                let mut x_same = [0u64; 8];
                x_same[0] = y_arr[0] | y_arr[1];
                for lx in 1..7 {
                    x_same[lx] = y_arr[lx - 1] | y_arr[lx] | y_arr[lx + 1];
                }
                x_same[7] = y_arr[6] | y_arr[7];
                out.or_block(bx, by + dy, bz + dz, x_same);
                if y_arr[0] != 0 {
                    out.or_slice(bx - 1, by + dy, bz + dz, 7, y_arr[0]);
                }
                if y_arr[7] != 0 {
                    out.or_slice(bx + 1, by + dy, bz + dz, 0, y_arr[7]);
                }
            };
            emit_x(0, &y_same);
            if any_yn != 0 {
                emit_x(-1, &y_neg);
            }
            if any_yp != 0 {
                emit_x(1, &y_pos);
            }
        };

        emit_xy(0, &z_same);
        if any_zn != 0 {
            emit_xy(-1, &z_neg);
        }
        if any_zp != 0 {
            emit_xy(1, &z_pos);
        }
    }

    fn dilate_3x3x3(&self) -> Self {
        if self.blocks.len() >= 2048 && self.overflow.is_empty() {
            let entries: Vec<(u64, [u64; 8])> = self.blocks.iter().map(|(&k, &v)| (k, v)).collect();
            let workers = thread::available_parallelism()
                .map(|n| n.get())
                .unwrap_or(2)
                .clamp(2, 8);
            let chunk_len = entries.len().div_ceil(workers);
            let parts: Vec<TiledBitGrid> = thread::scope(|s| {
                let handles: Vec<_> = entries
                    .chunks(chunk_len)
                    .map(|slice| {
                        s.spawn(move || {
                            let mut local = TiledBitGrid::with_capacity(slice.len().saturating_mul(2));
                            for &(k, blk) in slice {
                                let [bx, by, bz] = unpack_voxel_key(k);
                                Self::dilate_block_into(bx, by, bz, &blk, &mut local);
                            }
                            local
                        })
                    })
                    .collect();
                handles.into_iter().map(|h| h.join().unwrap()).collect()
            });
            let mut merged = TiledBitGrid::with_capacity(self.blocks.len().saturating_mul(2));
            for part in parts {
                merged.merge_from(part);
            }
            return merged;
        }

        let mut out = TiledBitGrid::with_capacity(self.blocks.len().saturating_mul(2));
        for (&k, blk) in &self.blocks {
            let [bx, by, bz] = unpack_voxel_key(k);
            Self::dilate_block_into(bx, by, bz, blk, &mut out);
        }
        for (&[bx, by, bz], blk) in &self.overflow {
            Self::dilate_block_into(bx, by, bz, blk, &mut out);
        }
        out
    }

    fn coarsen_div2(&self) -> VoxelGrid {
        // Compute tight coarsened voxel bounds first to promote back to DenseBitGrid whenever it fits.
        let (mut mn, mut mx) = ([i64::MAX; 3], [i64::MIN; 3]);
        let mut any = false;
        let mut visit_bounds = |bx: i64, by: i64, bz: i64| {
            any = true;
            let cx0 = bx * 4;
            let cy0 = by * 4;
            let cz0 = bz * 4;
            mn[0] = mn[0].min(cx0);
            mx[0] = mx[0].max(cx0 + 3);
            mn[1] = mn[1].min(cy0);
            mx[1] = mx[1].max(cy0 + 3);
            mn[2] = mn[2].min(cz0);
            mx[2] = mx[2].max(cz0 + 3);
        };
        for &k in self.blocks.keys() {
            let [bx, by, bz] = unpack_voxel_key(k);
            visit_bounds(bx, by, bz);
        }
        for &[bx, by, bz] in self.overflow.keys() {
            visit_bounds(bx, by, bz);
        }

        if any {
            if let Some(mut dense) = DenseBitGrid::try_new(mn[0], mx[0], mn[1], mx[1], mn[2], mx[2])
            {
                let mut fill_block = |bx: i64, by: i64, bz: i64, blk: &[u64; 8]| {
                    let cx0 = bx * 4;
                    let cy0 = by * 4;
                    let cz0 = bz * 4;
                    for kx in 0..4 {
                        let p = blk[kx * 2] | blk[kx * 2 + 1];
                        if p == 0 {
                            continue;
                        }
                        let nx = cx0 + kx as i64;
                        for ky in 0..4 {
                            let shift = ky * 16;
                            let byte = ((p >> shift) as u8) | ((p >> (shift + 8)) as u8);
                            if byte == 0 {
                                continue;
                            }
                            let ny = cy0 + ky as i64;
                            let mut f4 = fold4_byte(byte);
                            while f4 != 0 {
                                let kz = f4.trailing_zeros() as i64;
                                f4 &= f4 - 1;
                                dense.insert(nx, ny, cz0 + kz);
                            }
                        }
                    }
                };
                for (&k, blk) in &self.blocks {
                    let [bx, by, bz] = unpack_voxel_key(k);
                    fill_block(bx, by, bz, blk);
                }
                for (&[bx, by, bz], blk) in &self.overflow {
                    fill_block(bx, by, bz, blk);
                }
                return VoxelGrid::Dense(dense);
            }
        }

        let mut out = TiledBitGrid::with_capacity((self.blocks.len() / 2).max(64));
        let mut coarsen_block = |bx: i64, by: i64, bz: i64, blk: &[u64; 8]| {
            let nbx = bx >> 1;
            let nby = by >> 1;
            let nbz = bz >> 1;
            let ox = ((bx & 1) as usize) * 4;
            let oy = ((by & 1) as usize) * 4;
            let oz = ((bz & 1) as usize) * 4;
            let mut val = [0u64; 8];
            let mut any_nz = 0u64;
            for kx in 0..4 {
                let p = blk[kx * 2] | blk[kx * 2 + 1];
                if p != 0 {
                    let folded = fold_yz_plane(p, oy, oz);
                    val[ox + kx] = folded;
                    any_nz |= folded;
                }
            }
            if any_nz != 0 {
                out.or_block(nbx, nby, nbz, val);
            }
        };
        for (&k, blk) in &self.blocks {
            let [bx, by, bz] = unpack_voxel_key(k);
            coarsen_block(bx, by, bz, blk);
        }
        for (&[bx, by, bz], blk) in &self.overflow {
            coarsen_block(bx, by, bz, blk);
        }
        VoxelGrid::Tiled(out)
    }

    fn from_dense(d: &DenseBitGrid) -> Self {
        let mut out = Self::with_capacity((d.bits.len() / 8).max(64));
        let in_sx = d.sx as usize;
        let in_sy = d.sy as usize;
        let wpz = d.words_per_z;
        for rx in 0..in_sx {
            let ix = d.min_x + rx as i64;
            for ry in 0..in_sy {
                let iy = d.min_y + ry as i64;
                let base = (rx * in_sy + ry) * wpz;
                for wi in 0..wpz {
                    let mut w = d.bits[base + wi];
                    let z_base = d.min_z + (wi as i64) * 64;
                    while w != 0 {
                        let bit = w.trailing_zeros() as i64;
                        w &= w - 1;
                        out.insert(ix, iy, z_base + bit);
                    }
                }
            }
        }
        out
    }
}

#[derive(Clone, Debug)]
enum VoxelGrid {
    Dense(DenseBitGrid),
    Sparse(FlatVoxelSet),
    Tiled(TiledBitGrid),
}

impl VoxelGrid {
    #[inline(always)]
    fn insert(&mut self, ix: i64, iy: i64, iz: i64) {
        match self {
            Self::Dense(d) => d.insert(ix, iy, iz),
            Self::Sparse(s) => {
                s.insert(ix, iy, iz);
            }
            Self::Tiled(t) => t.insert(ix, iy, iz),
        }
    }

    #[inline(always)]
    fn contains(&self, ix: i64, iy: i64, iz: i64) -> bool {
        match self {
            Self::Dense(d) => d.contains(ix, iy, iz),
            Self::Sparse(s) => s.contains(ix, iy, iz),
            Self::Tiled(t) => t.contains(ix, iy, iz),
        }
    }

    fn dilate_3x3x3(&self) -> Self {
        match self {
            Self::Dense(d) => match d.dilate_3x3x3() {
                Some(dil) => Self::Dense(dil),
                None => Self::Tiled(TiledBitGrid::from_dense(d).dilate_3x3x3()),
            },
            Self::Sparse(s) => Self::Sparse(dilate_symmetric_3x3x3(s)),
            Self::Tiled(t) => Self::Tiled(t.dilate_3x3x3()),
        }
    }

    fn coarsen_div2(&self) -> Self {
        match self {
            Self::Dense(d) => Self::Dense(d.coarsen_div2()),
            Self::Tiled(t) => t.coarsen_div2(),
            Self::Sparse(s) => {
                // Avoid sticky sparsity: promote back to DenseBitGrid as soon as the coarsened
                // bounding box fits, restoring ZColumn bit-parallel scoring on all coarse levels.
                let (mut mn, mut mx) = ([i64::MAX; 3], [i64::MIN; 3]);
                let mut any = false;
                s.for_each_coord(|[ix, iy, iz]| {
                    any = true;
                    let (nx, ny, nz) = (ix.div_euclid(2), iy.div_euclid(2), iz.div_euclid(2));
                    mn[0] = mn[0].min(nx); mx[0] = mx[0].max(nx);
                    mn[1] = mn[1].min(ny); mx[1] = mx[1].max(ny);
                    mn[2] = mn[2].min(nz); mx[2] = mx[2].max(nz);
                });
                if any {
                    if let Some(mut d) = DenseBitGrid::try_new(mn[0], mx[0], mn[1], mx[1], mn[2], mx[2]) {
                        s.for_each_coord(|[ix, iy, iz]| {
                            d.insert(ix.div_euclid(2), iy.div_euclid(2), iz.div_euclid(2));
                        });
                        return Self::Dense(d);
                    }
                }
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
/// `DenseBitGrid::words_per_z == 1` and scan Z-span `< 64`. Identical contiguous weight
/// layers are merged into `weight`, keeping 3x-weighted wall columns in a single entry.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
struct ZColumn {
    z_mask: u64,
    x: i16,
    y: i16,
    count: u16,
    weight: u16,
}

impl ZColumn {
    #[inline(always)]
    fn total_weight(self) -> u32 {
        (self.count as u32) * (self.weight as u32)
    }
}

#[derive(Clone, Debug)]
struct RotatedCloud {
    voxels: Vec<WeightedVoxel>,
    z_cols: Vec<ZColumn>,
    min_x: i64,
    max_x: i64,
    min_y: i64,
    max_y: i64,
    min_z: i64,
    max_z: i64,
    x_prefix: Vec<u32>,
    y_prefix: Vec<u32>,
    z_prefix: Vec<u32>,
}

#[inline(always)]
fn oob_weight_axis(
    prefix: &[u32],
    min_c: i64,
    max_c: i64,
    ro: i64,
    s: u64,
    total_weight: u32,
) -> u32 {
    if prefix.is_empty() {
        return 0;
    }
    let s_i = s as i64;
    if s_i <= 0 {
        return total_weight;
    }
    let lo = if min_c + ro >= 0 {
        0
    } else if max_c + ro < 0 {
        return total_weight;
    } else {
        prefix[(-ro - 1 - min_c) as usize]
    };
    let hi = if max_c + ro < s_i {
        0
    } else if min_c + ro >= s_i {
        return total_weight;
    } else {
        total_weight - prefix[(s_i - ro - 1 - min_c) as usize]
    };
    lo + hi
}

impl RotatedCloud {
    #[inline(always)]
    fn oob_x(&self, rox: i64, sx: u64, total_weight: u32) -> u32 {
        oob_weight_axis(&self.x_prefix, self.min_x, self.max_x, rox, sx, total_weight)
    }

    #[inline(always)]
    fn oob_y(&self, roy: i64, sy: u64, total_weight: u32) -> u32 {
        oob_weight_axis(&self.y_prefix, self.min_y, self.max_y, roy, sy, total_weight)
    }

    #[inline(always)]
    fn oob_z(&self, roz: i64, sz: u64, total_weight: u32) -> u32 {
        oob_weight_axis(&self.z_prefix, self.min_z, self.max_z, roz, sz, total_weight)
    }
}

fn build_axis_prefixes_zcols(
    z_cols: &[ZColumn],
    min_x: i64,
    max_x: i64,
    min_y: i64,
    max_y: i64,
    min_z: i64,
    max_z: i64,
) -> (Vec<u32>, Vec<u32>, Vec<u32>) {
    if z_cols.is_empty() || min_x > max_x || min_y > max_y || min_z > max_z {
        return (Vec::new(), Vec::new(), Vec::new());
    }
    let sx = (max_x - min_x + 1) as usize;
    let sy = (max_y - min_y + 1) as usize;
    let sz = (max_z - min_z + 1) as usize;
    if sx > 512 || sy > 512 || sz > 512 {
        return (Vec::new(), Vec::new(), Vec::new());
    }
    let mut xp = vec![0u32; sx];
    let mut yp = vec![0u32; sy];
    let mut zp = vec![0u32; sz];
    for c in z_cols {
        let tw = c.total_weight();
        xp[(c.x as i64 - min_x) as usize] += tw;
        yp[(c.y as i64 - min_y) as usize] += tw;
        let cw = c.weight as u32;
        let mut m = c.z_mask;
        while m != 0 {
            let b = m.trailing_zeros() as usize;
            m &= m - 1;
            zp[b] += cw;
        }
    }
    for i in 1..sx {
        xp[i] += xp[i - 1];
    }
    for i in 1..sy {
        yp[i] += yp[i - 1];
    }
    for i in 1..sz {
        zp[i] += zp[i - 1];
    }
    (xp, yp, zp)
}

fn build_axis_prefixes_voxels(
    voxels: &[WeightedVoxel],
    min_x: i64,
    max_x: i64,
    min_y: i64,
    max_y: i64,
    min_z: i64,
    max_z: i64,
) -> (Vec<u32>, Vec<u32>, Vec<u32>) {
    if voxels.is_empty() || min_x > max_x || min_y > max_y || min_z > max_z {
        return (Vec::new(), Vec::new(), Vec::new());
    }
    let sx = (max_x - min_x + 1) as usize;
    let sy = (max_y - min_y + 1) as usize;
    let sz = (max_z - min_z + 1) as usize;
    if sx > 512 || sy > 512 || sz > 512 {
        return (Vec::new(), Vec::new(), Vec::new());
    }
    let mut xp = vec![0u32; sx];
    let mut yp = vec![0u32; sy];
    let mut zp = vec![0u32; sz];
    for v in voxels {
        xp[(v.x as i64 - min_x) as usize] += v.weight;
        yp[(v.y as i64 - min_y) as usize] += v.weight;
        zp[(v.z as i64 - min_z) as usize] += v.weight;
    }
    for i in 1..sx {
        xp[i] += xp[i - 1];
    }
    for i in 1..sy {
        yp[i] += yp[i - 1];
    }
    for i in 1..sz {
        zp[i] += zp[i - 1];
    }
    (xp, yp, zp)
}

#[inline(always)]
fn angle_diff_rad(a: f64, b: f64) -> f64 {
    let mut d = (a - b).abs();
    if d > PI {
        d = (d - 2.0 * PI).abs();
        if d > PI {
            d %= 2.0 * PI;
            if d > PI {
                d = 2.0 * PI - d;
            }
        }
    }
    d
}

#[inline(always)]
fn poses_within_cluster(t_a: [f64; 3], yaw_a: f64, t_b: [f64; 3], yaw_b: f64) -> bool {
    let dx = t_a[0] - t_b[0];
    let dy = t_a[1] - t_b[1];
    let dz = (t_a[2] - t_b[2]).abs();
    dx * dx + dy * dy <= HYPOTHESIS_SEP_XY_M * HYPOTHESIS_SEP_XY_M
        && dz <= HYPOTHESIS_SEP_Z_M
        && angle_diff_rad(yaw_a, yaw_b) <= HYPOTHESIS_SEP_YAW_RAD
}

#[inline(always)]
fn node_inside_cluster(
    t_center: [f64; 3],
    yaw_center: f64,
    res_l: f64,
    step_yaw_l: f64,
    h_t: [f64; 3],
    h_yaw: f64,
) -> bool {
    let xy_lim = HYPOTHESIS_SEP_XY_M - 0.75 * res_l;
    if xy_lim < 0.0 {
        return false;
    }
    let dx = t_center[0] - h_t[0];
    let dy = t_center[1] - h_t[1];
    if dx * dx + dy * dy > xy_lim * xy_lim {
        return false;
    }
    let dz = (t_center[2] - h_t[2]).abs();
    if dz + 0.5 * res_l > HYPOTHESIS_SEP_Z_M {
        return false;
    }
    angle_diff_rad(yaw_center, h_yaw) + 0.5 * step_yaw_l <= HYPOTHESIS_SEP_YAW_RAD
}

#[inline]
fn trim_bounded_vec(vec: &mut Vec<SearchNode>, max_len: usize) {
    if vec.len() > max_len && max_len > 0 {
        vec.select_nth_unstable_by(max_len, |a, b| b.cmp(a));
        vec.truncate(max_len);
    }
}

/// Push into a bounded max-heap, discarding the lowest-scoring quarter in O(N)
/// when capacity reaches `max_size` so BnB memory stays strictly capped.
#[inline]
fn push_bounded(heap: &mut BinaryHeap<SearchNode>, node: SearchNode, max_size: usize) {
    if heap.len() >= max_size && max_size > 0 {
        let keep = (max_size * 3 / 4).max(1);
        let mut vec = std::mem::take(heap).into_vec();
        vec.push(node);
        vec.select_nth_unstable_by(keep, |a, b| b.cmp(a));
        vec.truncate(keep);
        *heap = BinaryHeap::from(vec);
    } else {
        heap.push(node);
    }
}

/// Down-weight points in the lowest dense horizontal ground band (`weight = 1`) relative
/// to non-ground 3D structure (`weight = 3`) so flat outdoor plazas cannot dominate scoring.
fn compute_scan_point_weights(src_pts: &[[f64; 3]]) -> Vec<u32> {
    if src_pts.is_empty() {
        return Vec::new();
    }
    let mut min_z = f64::INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    for p in src_pts {
        min_z = min_z.min(p[2]);
        max_z = max_z.max(p[2]);
    }
    let span_z = max_z - min_z;
    if !span_z.is_finite() || span_z < 0.40 {
        return vec![GROUND_POINT_WEIGHT; src_pts.len()];
    }
    let bin_h = 0.25_f64;
    let n_bins = ((span_z / bin_h).ceil() as usize).clamp(1, 64);
    let lower_limit = ((n_bins as f64 * 0.45).ceil() as usize).clamp(1, n_bins);
    let mut hist = [0u32; 64];
    for p in src_pts {
        let b = (((p[2] - min_z) / bin_h).floor() as usize).min(n_bins - 1);
        hist[b] += 1;
    }
    let mut mode_bin = 0usize;
    let mut mode_cnt = 0u32;
    for (b, &cnt) in hist[..lower_limit].iter().enumerate() {
        if cnt > mode_cnt {
            mode_cnt = cnt;
            mode_bin = b;
        }
    }
    let ground_z = min_z + (mode_bin as f64 + 0.5) * bin_h;
    let band_half = 0.30_f64;
    let mut ground_count = 0usize;
    for p in src_pts {
        if (p[2] - ground_z).abs() <= band_half {
            ground_count += 1;
        }
    }
    if ground_count == 0 || ground_count == src_pts.len() || ground_count * 20 < src_pts.len() * 3 {
        return vec![GROUND_POINT_WEIGHT; src_pts.len()];
    }
    src_pts
        .iter()
        .map(|p| {
            if (p[2] - ground_z).abs() <= band_half {
                GROUND_POINT_WEIGHT
            } else {
                STRUCTURE_POINT_WEIGHT
            }
        })
        .collect()
}

#[derive(Clone, Copy, Debug)]
struct TopKEntry {
    leaf: SearchNode,
    t_shifted: [f64; 3],
    yaw: f64,
    /// Discrete level-0 cell-center score (admissible bound for cluster pruning).
    score: u32,
    polished: Option<([f64; 3], [f64; 3], u32)>,
}

impl TopKEntry {
    #[inline]
    fn rank_score(&self) -> u32 {
        self.polished.map_or(self.score, |p| p.2)
    }
}

#[derive(Clone, Debug, Default)]
struct TopKTracker {
    entries: Vec<TopKEntry>,
}

impl TopKTracker {
    fn record(
        &mut self,
        leaf: SearchNode,
        polished: Option<([f64; 3], [f64; 3], u32)>,
        res0: f64,
        ang0: &LevelAngularInfo,
    ) {
        let (t_shifted, yaw) = if let Some((pt, prpy, _)) = polished {
            (pt, prpy[2])
        } else {
            let rpy = ang0.angles(leaf.roll, leaf.pitch, leaf.yaw);
            (
                [
                    (leaf.tx as f64 + 0.5) * res0,
                    (leaf.ty as f64 + 0.5) * res0,
                    (leaf.tz as f64 + 0.5) * res0,
                ],
                rpy[2],
            )
        };
        let cand = TopKEntry {
            leaf,
            t_shifted,
            yaw,
            score: leaf.score,
            polished,
        };
        // Find the closest matching cluster if this leaf belongs to an existing hypothesis.
        let mut match_idx: Option<usize> = None;
        let mut best_dist = f64::INFINITY;
        for (i, e) in self.entries.iter().enumerate() {
            if poses_within_cluster(t_shifted, yaw, e.t_shifted, e.yaw) {
                let d = (t_shifted[0] - e.t_shifted[0]).hypot(t_shifted[1] - e.t_shifted[1])
                    + (t_shifted[2] - e.t_shifted[2]).abs();
                if d < best_dist {
                    best_dist = d;
                    match_idx = Some(i);
                }
            }
        }

        if let Some(idx) = match_idx {
            let cur = &mut self.entries[idx];
            let new_key = (cand.rank_score(), cand.score, cand.leaf);
            let cur_key = (cur.rank_score(), cur.score, cur.leaf);
            let max_discrete = cur.score.max(cand.score);
            if new_key > cur_key {
                *cur = cand;
            }
            cur.score = max_discrete;
        } else if self.entries.len() < TOP_K_HYPOTHESES {
            self.entries.push(cand);
        } else if let Some((min_i, _)) = self
            .entries
            .iter()
            .enumerate()
            .min_by_key(|(_, e)| (e.rank_score(), e.score, e.leaf))
        {
            let cur = &self.entries[min_i];
            if (cand.rank_score(), cand.score, cand.leaf)
                > (cur.rank_score(), cur.score, cur.leaf)
            {
                self.entries[min_i] = cand;
            }
        }

        self.entries
            .sort_unstable_by(|a, b| (b.rank_score(), b.score, b.leaf).cmp(&(a.rank_score(), a.score, a.leaf)));
    }

    // Remove dead_code methods on TopKTracker (replaced by lock-free LocalTopK).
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
    src_weights: &'a [u32],
    total_weight: u32,
    threshold_count: u32,
    ambiguity_margin: u32,
    allow_bnb_margin: bool,
    ang_info: &'a [LevelAngularInfo],
    valid_min: &'a [[i32; 3]],
    valid_max: &'a [[i32; 3]],
    shifted_min: [f64; 3],
    shifted_max: [f64; 3],
    deadline: Option<Instant>,
    cancel: Option<&'a AtomicBool>,
    shared_best: &'a AtomicU32,
    prune_floor: &'a AtomicU32,
    perfect_polished: &'a AtomicBool,
    top_k_saturated: &'a AtomicBool,
    top_k_count: &'a AtomicUsize,
    top_k: &'a Mutex<TopKTracker>,
    timed_out: &'a AtomicBool,
    cancelled: &'a AtomicBool,
}

impl<'a> SearchContext<'a> {
    #[inline]
    fn has_saturated_top_k(&self) -> bool {
        self.top_k_saturated.load(AtomicOrdering::Acquire)
    }

    #[inline]
    fn current_prune_floor(&self) -> u32 {
        self.prune_floor.load(AtomicOrdering::Relaxed)
    }

    #[inline]
    fn incumbent_prune_floor(&self) -> u32 {
        let best = self.shared_best.load(AtomicOrdering::Relaxed);
        let floor = best
            .saturating_sub(self.ambiguity_margin)
            .max(self.threshold_count);
        // Once K separated hypotheses exist, require beating the K-th discrete score.
        let guard_floor = self.prune_floor.load(AtomicOrdering::Relaxed);
        if guard_floor > best {
            guard_floor
        } else {
            floor
        }
    }

    // Lock-free cluster threshold queries live on `LocalTopK`.

    fn record_leaf(
        &self,
        leaf: SearchNode,
        polished: Option<([f64; 3], [f64; 3], u32)>,
    ) {
        if leaf.score < self.threshold_count && polished.map_or(true, |p| p.2 < self.threshold_count)
        {
            return;
        }
        // Keep `shared_best` strictly on discrete level-0 cell-center scores (`leaf.score`)
        // so BnB never prunes a better tilted or sub-voxel-offset pose.
        self.shared_best
            .fetch_max(leaf.score, AtomicOrdering::AcqRel);
        if let Some((pt, _, psc)) = polished {
            if psc >= self.total_weight && in_t_bounds(pt, (self.shifted_min, self.shifted_max)) {
                self.perfect_polished.store(true, AtomicOrdering::Release);
            }
        }
        let mut guard = self.top_k.lock().unwrap();
        guard.record(leaf, polished, self.pyramid.resolutions[0], &self.ang_info[0]);
        self.top_k_count.fetch_add(1, AtomicOrdering::Release);
        let best_discrete = self.shared_best.load(AtomicOrdering::Relaxed);
        let floor_base = if self.allow_bnb_margin {
            best_discrete
                .saturating_sub(self.ambiguity_margin)
                .max(self.threshold_count)
        } else {
            best_discrete.max(self.threshold_count)
        };
        // In gravity-leveled 4-DoF mode, keep `best_discrete - ambiguity_margin` open so
        // near-tied separated floors survive into Top-K; in full 6-DoF tilt search, keep
        // `best_discrete` to prevent BnB explosion (`find_zero_tilt_incumbent` already
        // sweeps all floors with `ambiguity_margin`).
        let new_floor = if guard.entries.len() >= TOP_K_HYPOTHESES {
            let kth_discrete = guard.entries[TOP_K_HYPOTHESES - 1].score;
            kth_discrete.saturating_add(1).max(floor_base)
        } else {
            floor_base
        };
        self.prune_floor
            .fetch_max(new_floor, AtomicOrdering::AcqRel);
        if guard.entries.len() >= TOP_K_HYPOTHESES
            && guard
                .entries
                .iter()
                .take(TOP_K_HYPOTHESES)
                .all(|e| e.score >= self.total_weight)
        {
            self.top_k_saturated.store(true, AtomicOrdering::Release);
        }
    }

    #[inline]
    fn is_stopped(&self) -> bool {
        self.cancelled.load(AtomicOrdering::Relaxed)
            || self.timed_out.load(AtomicOrdering::Relaxed)
    }

    #[inline]
    fn check_stop(&self) -> bool {
        if self.is_stopped() {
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

#[derive(Clone, Copy, Default)]
struct CachedCluster {
    t_shifted: [f64; 3],
    yaw: f64,
    score: u32,
    has_polished: bool,
}

/// Lock-free worker-local snapshot of the `<= TOP_K_HYPOTHESES` clusters,
/// synced from `ctx.top_k` only when `ctx.top_k_count` version advances.
#[derive(Clone, Default)]
struct LocalTopK {
    ver: usize,
    len: usize,
    entries: [CachedCluster; TOP_K_HYPOTHESES],
}

impl LocalTopK {
    #[inline(always)]
    fn sync(&mut self, ctx: &SearchContext<'_>) {
        let v = ctx.top_k_count.load(AtomicOrdering::Acquire);
        if v != self.ver {
            self.sync_slow(ctx);
        }
    }

    #[cold]
    fn sync_slow(&mut self, ctx: &SearchContext<'_>) {
        let guard = ctx.top_k.lock().unwrap();
        let exact_v = ctx.top_k_count.load(AtomicOrdering::Acquire);
        self.len = guard.entries.len().min(TOP_K_HYPOTHESES);
        for (i, e) in guard.entries.iter().take(self.len).enumerate() {
            self.entries[i] = CachedCluster {
                t_shifted: e.t_shifted,
                yaw: e.yaw,
                score: e.score,
                has_polished: e.polished.is_some(),
            };
        }
        self.ver = exact_v;
    }

    #[inline(always)]
    fn node_min_needed(&mut self, ctx: &SearchContext<'_>, node: SearchNode) -> u32 {
        self.node_min_needed_with_base(ctx, node, ctx.current_prune_floor())
    }

    #[inline(always)]
    fn incumbent_min_needed(&mut self, ctx: &SearchContext<'_>, node: SearchNode) -> u32 {
        self.node_min_needed_with_base(ctx, node, ctx.incumbent_prune_floor())
    }

    #[inline(always)]
    fn node_min_needed_with_base(
        &mut self,
        ctx: &SearchContext<'_>,
        node: SearchNode,
        base: u32,
    ) -> u32 {
        self.sync(ctx);
        if self.len == 0 {
            return base;
        }
        let l = node.level as usize;
        let res_l = ctx.pyramid.resolutions[l];
        let step_yaw = ctx.ang_info[l].step[2];
        if l > 0 && (0.75 * res_l > HYPOTHESIS_SEP_XY_M || 0.5 * step_yaw > HYPOTHESIS_SEP_YAW_RAD)
        {
            return base;
        }
        let t_center = [
            (node.tx as f64 + 0.5) * res_l,
            (node.ty as f64 + 0.5) * res_l,
            (node.tz as f64 + 0.5) * res_l,
        ];
        let yaw_center = ctx.ang_info[l].min_rpy[2] + (node.yaw as f64 + 0.5) * step_yaw;
        if l == 0 {
            for e in &self.entries[..self.len] {
                if poses_within_cluster(t_center, yaw_center, e.t_shifted, e.yaw) {
                    return base.max(e.score.saturating_add(1));
                }
            }
            base
        } else {
            for e in &self.entries[..self.len] {
                if node_inside_cluster(t_center, yaw_center, res_l, step_yaw, e.t_shifted, e.yaw) {
                    return base.max(e.score.saturating_add(1));
                }
            }
            base
        }
    }

    /// Tightens `min_needed` when all 4 level-0 children `(cx, base_ty..=base_ty+1,
    /// base_tz..=base_tz+1, yaw=cy)` lie strictly inside an existing Top-K cluster.
    #[inline(always)]
    fn quad_min_needed_l0(
        &self,
        ctx: &SearchContext<'_>,
        cx: i32,
        base_ty: i32,
        base_tz: i32,
        cy: u32,
        base: u32,
    ) -> u32 {
        if self.len == 0 {
            return base;
        }
        let res0 = ctx.pyramid.resolutions[0];
        let xy_lim = HYPOTHESIS_SEP_XY_M - 0.5 * res0;
        if xy_lim < 0.0 {
            return base;
        }
        let xy_lim_sq = xy_lim * xy_lim;
        let z_lim = HYPOTHESIS_SEP_Z_M - 0.5 * res0;
        let mx = (cx as f64 + 0.5) * res0;
        let my = (base_ty as f64 + 1.0) * res0;
        let mz = (base_tz as f64 + 1.0) * res0;
        let ang0 = &ctx.ang_info[0];
        let yaw = ang0.min_rpy[2] + (cy as f64 + 0.5) * ang0.step[2];
        for e in &self.entries[..self.len] {
            let dx = mx - e.t_shifted[0];
            let dy = my - e.t_shifted[1];
            if dx * dx + dy * dy <= xy_lim_sq
                && (mz - e.t_shifted[2]).abs() <= z_lim
                && angle_diff_rad(yaw, e.yaw) <= HYPOTHESIS_SEP_YAW_RAD
            {
                return base.max(e.score.saturating_add(1));
            }
        }
        base
    }

    /// Returns `true` when an unpolished level-0 leaf is strictly dominated inside an
    /// existing cluster and cannot change `shared_best`, `prune_floor`, or `TopKTracker`.
    #[inline(always)]
    fn leaf_is_dominated(&mut self, ctx: &SearchContext<'_>, leaf: SearchNode) -> bool {
        self.sync(ctx);
        if self.len == 0 {
            return false;
        }
        let res0 = ctx.pyramid.resolutions[0];
        let ang0 = &ctx.ang_info[0];
        let t_shifted = [
            (leaf.tx as f64 + 0.5) * res0,
            (leaf.ty as f64 + 0.5) * res0,
            (leaf.tz as f64 + 0.5) * res0,
        ];
        let yaw = ang0.min_rpy[2] + (leaf.yaw as f64 + 0.5) * ang0.step[2];
        let mut matched_any = false;
        for e in &self.entries[..self.len] {
            if poses_within_cluster(t_shifted, yaw, e.t_shifted, e.yaw) {
                matched_any = true;
                if leaf.score > e.score || (leaf.score == e.score && !e.has_polished) {
                    return false;
                }
            }
        }
        matched_any
    }

    #[inline(always)]
    fn has_saturated_cluster_at(
        &mut self,
        ctx: &SearchContext<'_>,
        t_center: [f64; 3],
        yaw_center: f64,
        res_l: f64,
        step_yaw_l: f64,
    ) -> bool {
        self.sync(ctx);
        for e in &self.entries[..self.len] {
            if e.score >= ctx.total_weight
                && node_inside_cluster(t_center, yaw_center, res_l, step_yaw_l, e.t_shifted, e.yaw)
            {
                return true;
            }
        }
        false
    }
}

enum SharedLevelStore {
    Flat {
        entries: Vec<OnceLock<RotatedCloud>>,
        tot_p: usize,
        tot_y: usize,
    },
    Dynamic,
}

/// Lock-free `OnceLock`-backed rotation cache shared across all phases and worker threads
/// for levels with `<= MAX_ROT_CACHE_ENTRIES_PER_LEVEL` distinct angular bins.
struct SharedRotationCache {
    per_level: Vec<SharedLevelStore>,
    use_z_cols: Vec<bool>,
}

impl SharedRotationCache {
    fn new(pyramid: &PyramidData, ang_info: &[LevelAngularInfo]) -> Self {
        let num_levels = pyramid.levels.len();
        let use_z_cols = pyramid
            .levels
            .iter()
            .map(|g| matches!(g, VoxelGrid::Dense(d) if d.words_per_z == 1))
            .collect();
        let mut tot_r = vec![1usize; num_levels];
        let mut tot_p = vec![1usize; num_levels];
        let mut tot_y = vec![1usize; num_levels];
        for l in (0..num_levels).rev() {
            let (pr, pp, py) = if l + 1 == num_levels {
                (1usize, 1usize, 1usize)
            } else {
                (tot_r[l + 1], tot_p[l + 1], tot_y[l + 1])
            };
            tot_r[l] = pr.saturating_mul(ang_info[l].num_div[0] as usize);
            tot_p[l] = pp.saturating_mul(ang_info[l].num_div[1] as usize);
            tot_y[l] = py.saturating_mul(ang_info[l].num_div[2] as usize);
        }
        let per_level = (0..num_levels)
            .map(|l| {
                let total = tot_r[l].saturating_mul(tot_p[l]).saturating_mul(tot_y[l]);
                if total > 0 && total <= MAX_ROT_CACHE_ENTRIES_PER_LEVEL {
                    let mut entries = Vec::with_capacity(total);
                    for _ in 0..total {
                        entries.push(OnceLock::new());
                    }
                    SharedLevelStore::Flat {
                        entries,
                        tot_p: tot_p[l],
                        tot_y: tot_y[l],
                    }
                } else {
                    SharedLevelStore::Dynamic
                }
            })
            .collect();
        Self {
            per_level,
            use_z_cols,
        }
    }
}

enum LevelRotStore {
    Shared,
    Map(HashMap<u64, RotatedCloud, FastU64BuildHasher>),
}

struct RotationCache<'s> {
    shared: &'s SharedRotationCache,
    per_level: Vec<LevelRotStore>,
    scratch_packed: Vec<(u64, u32)>,
    scratch_fallback: Vec<([i64; 3], u32)>,
    local_top_k: LocalTopK,
}

impl<'s> RotationCache<'s> {
    fn new(shared: &'s SharedRotationCache, scan_len: usize) -> Self {
        let per_level = shared
            .per_level
            .iter()
            .map(|s| match s {
                SharedLevelStore::Flat { .. } => LevelRotStore::Shared,
                SharedLevelStore::Dynamic => {
                    LevelRotStore::Map(HashMap::with_hasher(FastU64BuildHasher))
                }
            })
            .collect();
        Self {
            shared,
            per_level,
            scratch_packed: Vec::with_capacity(scan_len),
            scratch_fallback: Vec::new(),
            local_top_k: LocalTopK::default(),
        }
    }

    fn get_or_build_with_topk(
        &mut self,
        level: usize,
        key: (u32, u32, u32),
        ang_info: &LevelAngularInfo,
        res_level: f64,
        src_pts: &[[f64; 3]],
        src_weights: &[u32],
    ) -> (&RotatedCloud, &mut LocalTopK) {
        let build_z_cols = self.shared.use_z_cols[level];
        if let SharedLevelStore::Flat {
            entries,
            tot_p,
            tot_y,
        } = &self.shared.per_level[level]
        {
            let flat_idx =
                ((key.0 as usize) * (*tot_p) + (key.1 as usize)) * (*tot_y) + (key.2 as usize);
            let scratch_packed = &mut self.scratch_packed;
            let scratch_fallback = &mut self.scratch_fallback;
            let cloud = entries[flat_idx].get_or_init(|| {
                quantize_rotated_scan(
                    level,
                    ang_info.angles(key.0, key.1, key.2),
                    res_level,
                    src_pts,
                    src_weights,
                    build_z_cols,
                    false,
                    scratch_packed,
                    scratch_fallback,
                )
            });
            return (cloud, &mut self.local_top_k);
        }
        let scratch_packed = &mut self.scratch_packed;
        let scratch_fallback = &mut self.scratch_fallback;
        let LevelRotStore::Map(map) = &mut self.per_level[level] else {
            unreachable!()
        };
        let packed_key = pack_rot_key(key.0, key.1, key.2);
        if map.len() >= MAX_ROT_CACHE_ENTRIES_PER_LEVEL && !map.contains_key(&packed_key) {
            map.clear();
        }
        let cloud = map.entry(packed_key).or_insert_with(|| {
            quantize_rotated_scan(
                level,
                ang_info.angles(key.0, key.1, key.2),
                res_level,
                src_pts,
                src_weights,
                build_z_cols,
                false,
                scratch_packed,
                scratch_fallback,
            )
        });
        (cloud, &mut self.local_top_k)
    }

    fn get_or_build(
        &mut self,
        level: usize,
        key: (u32, u32, u32),
        ang_info: &LevelAngularInfo,
        res_level: f64,
        src_pts: &[[f64; 3]],
        src_weights: &[u32],
    ) -> &RotatedCloud {
        self.get_or_build_with_topk(level, key, ang_info, res_level, src_pts, src_weights)
            .0
    }
}

/// Interleave equal-weight runs across opposite XY quadrants (`++`, `--`, `+-`, `-+`)
/// ordered by descending radius-squared so early-abort probes span all four scan corners first.
fn interleave_by_weight_and_quadrant<T: Copy>(
    slice: &mut [T],
    key_fn: impl Fn(&T) -> (u32, i64, usize),
) {
    let n = slice.len();
    if n <= 4 {
        if n > 1 {
            slice.sort_unstable_by(|a, b| {
                let (wa, ra, _) = key_fn(a);
                let (wb, rb, _) = key_fn(b);
                wb.cmp(&wa).then_with(|| rb.cmp(&ra))
            });
        }
        return;
    }
    slice.sort_unstable_by(|a, b| {
        let (wa, ra, _) = key_fn(a);
        let (wb, rb, _) = key_fn(b);
        wb.cmp(&wa).then_with(|| rb.cmp(&ra))
    });
    let mut tmp = Vec::with_capacity(n);
    let mut q_bufs: [Vec<T>; 4] = [Vec::new(), Vec::new(), Vec::new(), Vec::new()];
    let mut start = 0usize;
    while start < n {
        let w0 = key_fn(&slice[start]).0;
        let mut end = start + 1;
        while end < n && key_fn(&slice[end]).0 == w0 {
            end += 1;
        }
        if end - start >= 4 {
            for qb in &mut q_bufs {
                qb.clear();
            }
            for item in &slice[start..end] {
                let q = key_fn(item).2;
                q_bufs[q].push(*item);
            }
            let mut curs = [0usize; 4];
            let order = [0usize, 3, 1, 2]; // ++, --, +-, -+
            let mut placed = 0usize;
            let run_len = end - start;
            while placed < run_len {
                for &q in &order {
                    if curs[q] < q_bufs[q].len() {
                        tmp.push(q_bufs[q][curs[q]]);
                        curs[q] += 1;
                        placed += 1;
                    }
                }
            }
            slice[start..end].copy_from_slice(&tmp[..run_len]);
            tmp.clear();
        }
        start = end;
    }
}

/// Partition non-dominant-Z (wall/pillar) voxels before dominant-Z (flat floor) voxels,
/// sorting descending by weight and interleaving opposite XY quadrants to accelerate early-abort.
fn order_voxels_wall_first(
    collapsed: &mut [WeightedVoxel],
    min_z: i64,
    max_z: i64,
    _max_weight: u32,
) {
    let vox_key = |v: &WeightedVoxel| -> (u32, i64, usize) {
        let x = v.x as i64;
        let y = v.y as i64;
        let q = (usize::from(x < 0) << 1) | usize::from(y < 0);
        (v.weight, x * x + y * y, q)
    };
    let span = max_z.saturating_sub(min_z);
    if collapsed.len() > 8
        && span > 0
        && span < 256
        && min_z >= i32::MIN as i64
        && max_z <= i32::MAX as i64
    {
        let n_bins = (span + 1) as usize;
        let mut z_hist = [0u32; 256];
        let mut total_w = 0u64;
        for v in collapsed.iter() {
            let b = (v.z as i64 - min_z) as usize;
            if b < n_bins {
                z_hist[b] = z_hist[b].saturating_add(v.weight);
                total_w += v.weight as u64;
            }
        }
        let mut mode_bin = 0usize;
        let mut mode_w = 0u32;
        for (b, &w) in z_hist[..n_bins].iter().enumerate() {
            if w > mode_w {
                mode_w = w;
                mode_bin = b;
            }
        }
        if (mode_w as u64) * 3 > total_w {
            let mode_z = (min_z + mode_bin as i64) as i32;
            let mut non_floor = 0usize;
            for i in 0..collapsed.len() {
                if collapsed[i].z != mode_z {
                    collapsed.swap(non_floor, i);
                    non_floor += 1;
                }
            }
            interleave_by_weight_and_quadrant(&mut collapsed[..non_floor], vox_key);
            interleave_by_weight_and_quadrant(&mut collapsed[non_floor..], vox_key);
            return;
        }
    }
    interleave_by_weight_and_quadrant(collapsed, vox_key);
}

fn quantize_rotated_scan(
    level: usize,
    rpy: [f64; 3],
    res_level: f64,
    src_pts: &[[f64; 3]],
    src_weights: &[u32],
    build_z_cols: bool,
    force_z_cols: bool,
    scratch_packed: &mut Vec<(u64, u32)>,
    scratch_fallback: &mut Vec<([i64; 3], u32)>,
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
    let mut max_pt_w = 1u32;

    for (idx, &p) in src_pts.iter().enumerate() {
        let pw = src_weights.get(idx).copied().unwrap_or(1).max(1);
        max_pt_w = max_pt_w.max(pw);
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
                scratch_packed.push((k, pw));
                continue;
            }
            all_packed = false;
            scratch_fallback.reserve(src_pts.len());
            for &(pk, w0) in scratch_packed.iter() {
                scratch_fallback.push((unpack_voxel_key(pk), w0));
            }
            scratch_packed.clear();
        }
        scratch_fallback.push(([ix, iy, iz], pw));
    }

    let can_z_cols = build_z_cols
        && !src_pts.is_empty()
        && (max_z - min_z) < 64
        && min_x >= i16::MIN as i64
        && max_x <= i16::MAX as i64
        && min_y >= i16::MIN as i64
        && max_y <= i16::MAX as i64;

    let init_cap = if level == 0 { src_pts.len() } else { 64 };
    let collapse_sorted = |keys: &[(u64, u32)], fallback: &[([i64; 3], u32)]| -> RotatedCloud {
        let mut collapsed = Vec::with_capacity(init_cap);
        let mut max_w = 1u32;
        if !keys.is_empty() {
            let mut cur = keys[0].0;
            let mut weight = keys[0].1;
            let mut push = |k: u64, w: u32| {
                max_w = max_w.max(w);
                let [x, y, z] = unpack_voxel_key(k);
                collapsed.push(WeightedVoxel {
                    x: x as i32,
                    y: y as i32,
                    z: z as i32,
                    weight: w,
                });
            };
            for &(next_k, next_w) in &keys[1..] {
                if next_k == cur {
                    weight = weight.saturating_add(next_w);
                } else {
                    push(cur, weight);
                    cur = next_k;
                    weight = next_w;
                }
            }
            push(cur, weight);
        } else if !fallback.is_empty() {
            let mut cur = fallback[0].0;
            let mut weight = fallback[0].1;
            let mut push = |c: [i64; 3], w: u32| {
                max_w = max_w.max(w);
                collapsed.push(WeightedVoxel {
                    x: c[0].clamp(i32::MIN as i64, i32::MAX as i64) as i32,
                    y: c[1].clamp(i32::MIN as i64, i32::MAX as i64) as i32,
                    z: c[2].clamp(i32::MIN as i64, i32::MAX as i64) as i32,
                    weight: w,
                });
            };
            for &(next_c, next_w) in &fallback[1..] {
                if next_c == cur {
                    weight = weight.saturating_add(next_w);
                } else {
                    push(cur, weight);
                    cur = next_c;
                    weight = next_w;
                }
            }
            push(cur, weight);
        }
        order_voxels_wall_first(&mut collapsed, min_z, max_z, max_w);
        let (x_prefix, y_prefix, z_prefix) =
            build_axis_prefixes_voxels(&collapsed, min_x, max_x, min_y, max_y, min_z, max_z);
        RotatedCloud {
            voxels: collapsed,
            z_cols: Vec::new(),
            min_x,
            max_x,
            min_y,
            max_y,
            min_z,
            max_z,
            x_prefix,
            y_prefix,
            z_prefix,
        }
    };

    if all_packed {
        scratch_packed.sort_unstable_by_key(|&(k, _)| k);
        if can_z_cols {
            // Single-pass collapse into vertical `(x, y)` ZColumns with identical layer merging.
            let base_layers = if force_z_cols { 8usize } else { 4usize };
            let max_layers = base_layers.saturating_mul(max_pt_w.min(3) as usize).min(16);
            let mut z_overflow = false;
            let mut unique_voxels = 0usize;
            let mut z_cols = Vec::with_capacity(init_cap / 2 + 1);
            let mut cur_xy_key = u64::MAX;
            let mut cur_x = 0i16;
            let mut cur_y = 0i16;
            let mut cur_max_w = 0usize;
            let mut masks = [0u64; 16];
            let mut iter = scratch_packed.iter();
            if let Some(&(first_k, first_w)) = iter.next() {
                let mut cur = first_k;
                let mut weight = first_w;
                let flush_col = |x: i16,
                                 y: i16,
                                 max_w: usize,
                                 masks: &mut [u64; 16],
                                 out: &mut Vec<ZColumn>| {
                    let mut layer = 0usize;
                    while layer < max_w {
                        let mask = masks[layer];
                        masks[layer] = 0;
                        if mask == 0 {
                            layer += 1;
                            continue;
                        }
                        let mut w = 1u16;
                        while layer + 1 < max_w && masks[layer + 1] == mask {
                            layer += 1;
                            masks[layer] = 0;
                            w += 1;
                        }
                        out.push(ZColumn {
                            z_mask: mask,
                            x,
                            y,
                            count: mask.count_ones() as u16,
                            weight: w,
                        });
                        layer += 1;
                    }
                };
                let mut push_voxel = |key: u64, w: u32| -> bool {
                    unique_voxels += 1;
                    if (w as usize) > max_layers {
                        return false;
                    }
                    let xy_key = key >> 21;
                    let [x, y, z] = unpack_voxel_key(key);
                    if xy_key != cur_xy_key {
                        if cur_xy_key != u64::MAX {
                            flush_col(cur_x, cur_y, cur_max_w, &mut masks, &mut z_cols);
                            cur_max_w = 0;
                        }
                        cur_xy_key = xy_key;
                        cur_x = x as i16;
                        cur_y = y as i16;
                    }
                    let bit = 1u64 << ((z - min_z) as u32);
                    for layer in 0..(w as usize) {
                        masks[layer] |= bit;
                    }
                    cur_max_w = cur_max_w.max(w as usize);
                    true
                };
                for &(next_k, next_w) in iter {
                    if next_k == cur {
                        weight = weight.saturating_add(next_w);
                    } else {
                        if !push_voxel(cur, weight) {
                            z_overflow = true;
                            break;
                        }
                        cur = next_k;
                        weight = next_w;
                    }
                }
                if !z_overflow {
                    if !push_voxel(cur, weight) {
                        z_overflow = true;
                    } else if cur_xy_key != u64::MAX {
                        flush_col(cur_x, cur_y, cur_max_w, &mut masks, &mut z_cols);
                    }
                }
            }
            if !z_overflow && (force_z_cols || z_cols.len() <= unique_voxels) {
                // Partition high-weight / multi-bit vertical walls first, then non-dominant-Z
                // columns before flat-floor Z bits for maximum early-abort rejection speed.
                let mut split = 0usize;
                for i in 0..z_cols.len() {
                    if z_cols[i].count >= 2 || z_cols[i].weight >= 2 {
                        z_cols.swap(split, i);
                        split += 1;
                    }
                }
                if split > 1 {
                    interleave_by_weight_and_quadrant(&mut z_cols[..split], |c| {
                        let x = c.x as i64;
                        let y = c.y as i64;
                        let q = (usize::from(x < 0) << 1) | usize::from(y < 0);
                        (c.total_weight(), x * x + y * y, q)
                    });
                }
                if z_cols.len() > split + 8 {
                    let mut z_hist = [0u32; 64];
                    for c in &z_cols[split..] {
                        let b = c.z_mask.trailing_zeros() as usize;
                        if b < 64 {
                            z_hist[b] += 1;
                        }
                    }
                    let mut mode_bit = 0usize;
                    let mut mode_cnt = 0u32;
                    for (b, &cnt) in z_hist.iter().enumerate() {
                        if cnt > mode_cnt {
                            mode_cnt = cnt;
                            mode_bit = b;
                        }
                    }
                    let mode_mask = 1u64 << mode_bit;
                    if (mode_cnt as usize) * 3 > (z_cols.len() - split) {
                        let mut non_floor = split;
                        for i in split..z_cols.len() {
                            if z_cols[i].z_mask != mode_mask {
                                z_cols.swap(non_floor, i);
                                non_floor += 1;
                            }
                        }
                    }
                }
                let (x_prefix, y_prefix, z_prefix) =
                    build_axis_prefixes_zcols(&z_cols, min_x, max_x, min_y, max_y, min_z, max_z);
                return RotatedCloud {
                    voxels: Vec::new(),
                    z_cols,
                    min_x,
                    max_x,
                    min_y,
                    max_y,
                    min_z,
                    max_z,
                    x_prefix,
                    y_prefix,
                    z_prefix,
                };
            }
        }
        return collapse_sorted(scratch_packed, &[]);
    }

    scratch_fallback.sort_unstable_by_key(|&(c, _)| c);
    collapse_sorted(&[], scratch_fallback)
}

#[inline(always)]
fn score_z_cols_single_dir<const NEG: bool>(
    bits: &[u64],
    sx: u64,
    sy: u64,
    cloud: &RotatedCloud,
    cols: &[ZColumn],
    rox: i64,
    roy: i64,
    sh: u32,
    mut misses: u32,
    max_misses: u32,
    total_weight: u32,
) -> u32 {
    if cloud.min_x + rox >= 0
        && cloud.max_x + rox < sx as i64
        && cloud.min_y + roy >= 0
        && cloud.max_y + roy < sy as i64
    {
        let sy_i = sy as i64;
        let base_idx = rox * sy_i + roy;
        for col in cols {
            let mw = bits[(base_idx + (col.x as i64) * sy_i + (col.y as i64)) as usize];
            let shifted = if NEG { mw << sh } else { mw >> sh };
            misses += ((col.count as u32) - (col.z_mask & shifted).count_ones())
                * (col.weight as u32);
            if misses > max_misses {
                return 0;
            }
        }
        return total_weight - misses;
    }
    for col in cols {
        let rx = (col.x as i64 + rox) as u64;
        let ry = (col.y as i64 + roy) as u64;
        if rx < sx && ry < sy {
            let mw = bits[(rx * sy + ry) as usize];
            let shifted = if NEG { mw << sh } else { mw >> sh };
            misses += ((col.count as u32) - (col.z_mask & shifted).count_ones())
                * (col.weight as u32);
        } else {
            misses += col.total_weight();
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
    cloud: &RotatedCloud,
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
            bits, sx, sy, cloud, &cloud.z_cols, rox, roy, dz as u32, misses, max_misses, total_weight,
        )
    } else {
        score_z_cols_single_dir::<true>(
            bits, sx, sy, cloud, &cloud.z_cols, rox, roy, (-dz) as u32, misses, max_misses, total_weight,
        )
    }
}

#[inline(always)]
fn score_z_cols_pair_dir<const NEG0: bool, const NEG1: bool>(
    bits: &[u64],
    sx: u64,
    sy: u64,
    cloud: &RotatedCloud,
    rox: i64,
    roy: i64,
    sh0: u32,
    sh1: u32,
    mut m0: u32,
    mut m1: u32,
    max_misses: u32,
    total_weight: u32,
) -> (u32, u32) {
    let cols = &cloud.z_cols;
    if m0 > max_misses {
        if m1 > max_misses {
            return (0, 0);
        }
        return (
            0,
            score_z_cols_single_dir::<NEG1>(
                bits, sx, sy, cloud, cols, rox, roy, sh1, m1, max_misses, total_weight,
            ),
        );
    }
    if m1 > max_misses {
        return (
            score_z_cols_single_dir::<NEG0>(
                bits, sx, sy, cloud, cols, rox, roy, sh0, m0, max_misses, total_weight,
            ),
            0,
        );
    }
    if cloud.min_x + rox >= 0
        && cloud.max_x + rox < sx as i64
        && cloud.min_y + roy >= 0
        && cloud.max_y + roy < sy as i64
    {
        let sy_i = sy as i64;
        let base_idx = rox * sy_i + roy;
        for (idx, col) in cols.iter().enumerate() {
            let mw = bits[(base_idx + (col.x as i64) * sy_i + (col.y as i64)) as usize];
            let w0 = if NEG0 { mw << sh0 } else { mw >> sh0 };
            let w1 = if NEG1 { mw << sh1 } else { mw >> sh1 };
            let cw = col.weight as u32;
            let cc = col.count as u32;
            m0 += (cc - (col.z_mask & w0).count_ones()) * cw;
            m1 += (cc - (col.z_mask & w1).count_ones()) * cw;
            if m0 > max_misses {
                if m1 > max_misses {
                    return (0, 0);
                }
                return (
                    0,
                    score_z_cols_single_dir::<NEG1>(
                        bits, sx, sy, cloud, &cols[idx + 1..], rox, roy, sh1, m1, max_misses, total_weight,
                    ),
                );
            }
            if m1 > max_misses {
                return (
                    score_z_cols_single_dir::<NEG0>(
                        bits, sx, sy, cloud, &cols[idx + 1..], rox, roy, sh0, m0, max_misses, total_weight,
                    ),
                    0,
                );
            }
        }
        return (total_weight - m0, total_weight - m1);
    }
    for (idx, col) in cols.iter().enumerate() {
        let rx = (col.x as i64 + rox) as u64;
        let ry = (col.y as i64 + roy) as u64;
        if rx < sx && ry < sy {
            let mw = bits[(rx * sy + ry) as usize];
            let w0 = if NEG0 { mw << sh0 } else { mw >> sh0 };
            let w1 = if NEG1 { mw << sh1 } else { mw >> sh1 };
            let cw = col.weight as u32;
            let cc = col.count as u32;
            m0 += (cc - (col.z_mask & w0).count_ones()) * cw;
            m1 += (cc - (col.z_mask & w1).count_ones()) * cw;
        } else {
            let tw = col.total_weight();
            m0 += tw;
            m1 += tw;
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
                    cloud,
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
                    cloud,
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

/// Score 2 Z-adjacent children strictly in bounds (`0 <= rx < sx`, `0 <= ry < sy`).
#[inline(always)]
fn score_z_cols_pair_in_bounds<const NEG0: bool, const NEG1: bool>(
    bits: &[u64],
    sy_i: i64,
    cols: &[ZColumn],
    base_idx: i64,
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
        for col in cols {
            let mw = bits[(base_idx + (col.x as i64) * sy_i + (col.y as i64)) as usize];
            let w1 = if NEG1 { mw << sh1 } else { mw >> sh1 };
            m1 += ((col.count as u32) - (col.z_mask & w1).count_ones()) * (col.weight as u32);
            if m1 > max_misses {
                return (0, 0);
            }
        }
        return (0, total_weight - m1);
    }
    if m1 > max_misses {
        for col in cols {
            let mw = bits[(base_idx + (col.x as i64) * sy_i + (col.y as i64)) as usize];
            let w0 = if NEG0 { mw << sh0 } else { mw >> sh0 };
            m0 += ((col.count as u32) - (col.z_mask & w0).count_ones()) * (col.weight as u32);
            if m0 > max_misses {
                return (0, 0);
            }
        }
        return (total_weight - m0, 0);
    }
    for (idx, col) in cols.iter().enumerate() {
        let mw = bits[(base_idx + (col.x as i64) * sy_i + (col.y as i64)) as usize];
        let w0 = if NEG0 { mw << sh0 } else { mw >> sh0 };
        let w1 = if NEG1 { mw << sh1 } else { mw >> sh1 };
        let cw = col.weight as u32;
        let cc = col.count as u32;
        m0 += (cc - (col.z_mask & w0).count_ones()) * cw;
        m1 += (cc - (col.z_mask & w1).count_ones()) * cw;
        if m0 > max_misses {
            if m1 > max_misses {
                return (0, 0);
            }
            for c2 in &cols[idx + 1..] {
                let mw2 = bits[(base_idx + (c2.x as i64) * sy_i + (c2.y as i64)) as usize];
                let w1_2 = if NEG1 { mw2 << sh1 } else { mw2 >> sh1 };
                m1 += ((c2.count as u32) - (c2.z_mask & w1_2).count_ones()) * (c2.weight as u32);
                if m1 > max_misses {
                    return (0, 0);
                }
            }
            return (0, total_weight - m1);
        }
        if m1 > max_misses {
            for c2 in &cols[idx + 1..] {
                let mw2 = bits[(base_idx + (c2.x as i64) * sy_i + (c2.y as i64)) as usize];
                let w0_2 = if NEG0 { mw2 << sh0 } else { mw2 >> sh0 };
                m0 += ((c2.count as u32) - (c2.z_mask & w0_2).count_ones()) * (c2.weight as u32);
                if m0 > max_misses {
                    return (0, 0);
                }
            }
            return (total_weight - m0, 0);
        }
    }
    (total_weight - m0, total_weight - m1)
}

/// Score 4 `(dy in 0..2, dz in 0..2)` children in one pass over `z_cols`, reading two
/// Y-adjacent `u64` words from the same cache line with zero per-column bounds checks
/// and immediate fallback to single-Y pair scoring as soon as either Y-pair dies.
#[inline(always)]
fn score_z_cols_quad_in_bounds<const NEG0: bool, const NEG1: bool>(
    bits: &[u64],
    sy_i: i64,
    cols: &[ZColumn],
    base_idx: i64,
    dy_off: usize,
    sh0: u32,
    sh1: u32,
    max_misses: u32,
    total_weight: u32,
) -> [u32; 4] {
    let (mut m00, mut m01, mut m10, mut m11) = (0u32, 0u32, 0u32, 0u32);
    for (i, col) in cols.iter().enumerate() {
        let idx = (base_idx + (col.x as i64) * sy_i + (col.y as i64)) as usize;
        let mw0 = bits[idx];
        let mw1 = bits[idx + dy_off];
        let w00 = if NEG0 { mw0 << sh0 } else { mw0 >> sh0 };
        let w01 = if NEG1 { mw0 << sh1 } else { mw0 >> sh1 };
        let w10 = if NEG0 { mw1 << sh0 } else { mw1 >> sh0 };
        let w11 = if NEG1 { mw1 << sh1 } else { mw1 >> sh1 };
        let zm = col.z_mask;
        let cc = col.count as u32;
        let cw = col.weight as u32;
        m00 += (cc - (zm & w00).count_ones()) * cw;
        m01 += (cc - (zm & w01).count_ones()) * cw;
        m10 += (cc - (zm & w10).count_ones()) * cw;
        m11 += (cc - (zm & w11).count_ones()) * cw;
        let best0 = m00.min(m01);
        let best1 = m10.min(m11);
        if best0 > max_misses {
            if best1 > max_misses {
                return [0; 4];
            }
            let (s10, s11) = score_z_cols_pair_in_bounds::<NEG0, NEG1>(
                bits,
                sy_i,
                &cols[i + 1..],
                base_idx + dy_off as i64,
                sh0,
                sh1,
                m10,
                m11,
                max_misses,
                total_weight,
            );
            return [0, 0, s10, s11];
        }
        if best1 > max_misses {
            let (s00, s01) = score_z_cols_pair_in_bounds::<NEG0, NEG1>(
                bits,
                sy_i,
                &cols[i + 1..],
                base_idx,
                sh0,
                sh1,
                m00,
                m01,
                max_misses,
                total_weight,
            );
            return [s00, s01, 0, 0];
        }
    }
    [
        if m00 <= max_misses { total_weight - m00 } else { 0 },
        if m01 <= max_misses { total_weight - m01 } else { 0 },
        if m10 <= max_misses { total_weight - m10 } else { 0 },
        if m11 <= max_misses { total_weight - m11 } else { 0 },
    ]
}

/// Boundary-safe 1-pass quad scorer for 4 `(dy in 0..2, dz in 0..2)` children when
/// `cloud` straddles the map bounding box: shares `rx` and cache line across Y siblings.
#[inline(always)]
fn score_z_cols_quad_boundary<const NEG0: bool, const NEG1: bool>(
    bits: &[u64],
    sx: u64,
    sy: u64,
    cloud: &RotatedCloud,
    rox: i64,
    roy0: i64,
    dy_u64: u64,
    sh0: u32,
    sh1: u32,
    max_misses: u32,
    total_weight: u32,
) -> [u32; 4] {
    let cols = &cloud.z_cols;
    let (mut m00, mut m01, mut m10, mut m11) = (0u32, 0u32, 0u32, 0u32);
    for (i, col) in cols.iter().enumerate() {
        let rx = (col.x as i64 + rox) as u64;
        if rx < sx {
            let row = (rx * sy) as usize;
            let ry0 = (col.y as i64 + roy0) as u64;
            let ry1 = ry0.wrapping_add(dy_u64);
            let mw0 = if ry0 < sy { bits[row + ry0 as usize] } else { 0 };
            let mw1 = if ry1 < sy { bits[row + ry1 as usize] } else { 0 };
            let w00 = if NEG0 { mw0 << sh0 } else { mw0 >> sh0 };
            let w01 = if NEG1 { mw0 << sh1 } else { mw0 >> sh1 };
            let w10 = if NEG0 { mw1 << sh0 } else { mw1 >> sh0 };
            let w11 = if NEG1 { mw1 << sh1 } else { mw1 >> sh1 };
            let zm = col.z_mask;
            let cc = col.count as u32;
            let cw = col.weight as u32;
            m00 += (cc - (zm & w00).count_ones()) * cw;
            m01 += (cc - (zm & w01).count_ones()) * cw;
            m10 += (cc - (zm & w10).count_ones()) * cw;
            m11 += (cc - (zm & w11).count_ones()) * cw;
        } else {
            let tw = col.total_weight();
            m00 += tw;
            m01 += tw;
            m10 += tw;
            m11 += tw;
        }
        let best0 = m00.min(m01);
        let best1 = m10.min(m11);
        if best0 > max_misses {
            if best1 > max_misses {
                return [0; 4];
            }
            let roy1 = roy0 + dy_u64 as i64;
            let (s10, s11) = score_z_cols_pair_slice::<NEG0, NEG1>(
                bits, sx, sy, &cols[i + 1..], rox, roy1, sh0, sh1, m10, m11, max_misses, total_weight,
            );
            return [0, 0, s10, s11];
        }
        if best1 > max_misses {
            let (s00, s01) = score_z_cols_pair_slice::<NEG0, NEG1>(
                bits, sx, sy, &cols[i + 1..], rox, roy0, sh0, sh1, m00, m01, max_misses, total_weight,
            );
            return [s00, s01, 0, 0];
        }
    }
    [
        if m00 <= max_misses { total_weight - m00 } else { 0 },
        if m01 <= max_misses { total_weight - m01 } else { 0 },
        if m10 <= max_misses { total_weight - m10 } else { 0 },
        if m11 <= max_misses { total_weight - m11 } else { 0 },
    ]
}

#[inline(always)]
fn score_z_cols_pair_slice<const NEG0: bool, const NEG1: bool>(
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
        for col in cols {
            let rx = (col.x as i64 + rox) as u64;
            let ry = (col.y as i64 + roy) as u64;
            if rx < sx && ry < sy {
                let mw = bits[(rx * sy + ry) as usize];
                let w1 = if NEG1 { mw << sh1 } else { mw >> sh1 };
                m1 += ((col.count as u32) - (col.z_mask & w1).count_ones()) * (col.weight as u32);
            } else {
                m1 += col.total_weight();
            }
            if m1 > max_misses {
                return (0, 0);
            }
        }
        return (0, total_weight - m1);
    }
    if m1 > max_misses {
        for col in cols {
            let rx = (col.x as i64 + rox) as u64;
            let ry = (col.y as i64 + roy) as u64;
            if rx < sx && ry < sy {
                let mw = bits[(rx * sy + ry) as usize];
                let w0 = if NEG0 { mw << sh0 } else { mw >> sh0 };
                m0 += ((col.count as u32) - (col.z_mask & w0).count_ones()) * (col.weight as u32);
            } else {
                m0 += col.total_weight();
            }
            if m0 > max_misses {
                return (0, 0);
            }
        }
        return (total_weight - m0, 0);
    }
    for (idx, col) in cols.iter().enumerate() {
        let rx = (col.x as i64 + rox) as u64;
        let ry = (col.y as i64 + roy) as u64;
        if rx < sx && ry < sy {
            let mw = bits[(rx * sy + ry) as usize];
            let w0 = if NEG0 { mw << sh0 } else { mw >> sh0 };
            let w1 = if NEG1 { mw << sh1 } else { mw >> sh1 };
            let cw = col.weight as u32;
            let cc = col.count as u32;
            m0 += (cc - (col.z_mask & w0).count_ones()) * cw;
            m1 += (cc - (col.z_mask & w1).count_ones()) * cw;
        } else {
            let tw = col.total_weight();
            m0 += tw;
            m1 += tw;
        }
        if m0 > max_misses {
            if m1 > max_misses {
                return (0, 0);
            }
            return score_z_cols_pair_slice::<NEG0, NEG1>(
                bits, sx, sy, &cols[idx + 1..], rox, roy, sh0, sh1, m0, m1, max_misses, total_weight,
            );
        }
        if m1 > max_misses {
            return score_z_cols_pair_slice::<NEG0, NEG1>(
                bits, sx, sy, &cols[idx + 1..], rox, roy, sh0, sh1, m0, m1, max_misses, total_weight,
            );
        }
    }
    (total_weight - m0, total_weight - m1)
}

#[inline]
fn score_voxels_quad_dense_w1(
    d: &DenseBitGrid,
    cloud: &RotatedCloud,
    total_weight: u32,
    rox: i64,
    roy0: i64,
    roz0: i64,
    shift_scale: i64,
    max_misses: u32,
) -> [u32; 4] {
    let sx = d.sx;
    let sy = d.sy;
    let sz = d.sz;
    let bits = &d.bits;
    let dy_u64 = shift_scale as u64;
    let dz_u64 = shift_scale as u64;
    let (mut m00, mut m01, mut m10, mut m11) = (0u32, 0u32, 0u32, 0u32);
    if cloud.min_x + rox >= 0
        && cloud.max_x + rox < sx as i64
        && cloud.min_y + roy0 >= 0
        && cloud.max_y + roy0 + shift_scale < sy as i64
        && cloud.min_z + roz0 >= 0
        && cloud.max_z + roz0 + shift_scale < sz as i64
    {
        let sy_i = sy as i64;
        let base_idx = rox * sy_i + roy0;
        let dy_off = shift_scale as usize;
        for v in &cloud.voxels {
            let idx = (base_idx + (v.x as i64) * sy_i + (v.y as i64)) as usize;
            let mw0 = bits[idx];
            let mw1 = bits[idx + dy_off];
            let rz0 = (v.z as i64 + roz0) as u32;
            let rz1 = rz0 + shift_scale as u32;
            let w = v.weight;
            m00 += w * ((((mw0 >> rz0) & 1) as u32) ^ 1);
            m01 += w * ((((mw0 >> rz1) & 1) as u32) ^ 1);
            m10 += w * ((((mw1 >> rz0) & 1) as u32) ^ 1);
            m11 += w * ((((mw1 >> rz1) & 1) as u32) ^ 1);
            if m00.min(m01).min(m10).min(m11) > max_misses {
                return [0; 4];
            }
        }
    } else {
        for v in &cloud.voxels {
            let rx = (v.x as i64 + rox) as u64;
            let w = v.weight;
            if rx < sx {
                let row = (rx * sy) as usize;
                let ry0 = (v.y as i64 + roy0) as u64;
                let ry1 = ry0.wrapping_add(dy_u64);
                let mw0 = if ry0 < sy { bits[row + ry0 as usize] } else { 0 };
                let mw1 = if ry1 < sy { bits[row + ry1 as usize] } else { 0 };
                let rz0 = (v.z as i64 + roz0) as u64;
                let rz1 = rz0.wrapping_add(dz_u64);
                if rz0 >= sz {
                    m00 += w;
                    m10 += w;
                } else {
                    m00 += w * ((((mw0 >> rz0) & 1) as u32) ^ 1);
                    m10 += w * ((((mw1 >> rz0) & 1) as u32) ^ 1);
                }
                if rz1 >= sz {
                    m01 += w;
                    m11 += w;
                } else {
                    m01 += w * ((((mw0 >> rz1) & 1) as u32) ^ 1);
                    m11 += w * ((((mw1 >> rz1) & 1) as u32) ^ 1);
                }
            } else {
                m00 += w;
                m01 += w;
                m10 += w;
                m11 += w;
            }
            if m00.min(m01).min(m10).min(m11) > max_misses {
                return [0; 4];
            }
        }
    }
    [
        if m00 <= max_misses { total_weight - m00 } else { 0 },
        if m01 <= max_misses { total_weight - m01 } else { 0 },
        if m10 <= max_misses { total_weight - m10 } else { 0 },
        if m11 <= max_misses { total_weight - m11 } else { 0 },
    ]
}

#[inline]
fn score_quad_dense_w1(
    d: &DenseBitGrid,
    cloud: &RotatedCloud,
    total_weight: u32,
    cx: i32,
    base_ty: i32,
    base_tz: i32,
    shift_scale: i64,
    min_needed: u32,
) -> [u32; 4] {
    if total_weight < min_needed {
        return [0; 4];
    }
    let max_misses = total_weight - min_needed;
    let rox = (cx as i64) * shift_scale - d.min_x;
    let oob_x = cloud.oob_x(rox, d.sx, total_weight);
    if oob_x > max_misses {
        return [0; 4];
    }
    let roy0 = (base_ty as i64) * shift_scale - d.min_y;
    let roy1 = roy0 + shift_scale;
    let oob_y0 = cloud.oob_y(roy0, d.sy, total_weight);
    let oob_y1 = cloud.oob_y(roy1, d.sy, total_weight);
    let y0_alive = oob_y0 <= max_misses;
    let y1_alive = oob_y1 <= max_misses;
    if !y0_alive && !y1_alive {
        return [0; 4];
    }
    let roz0 = (base_tz as i64) * shift_scale - d.min_z;
    let roz1 = roz0 + shift_scale;
    let oob_z0 = cloud.oob_z(roz0, d.sz, total_weight);
    let oob_z1 = cloud.oob_z(roz1, d.sz, total_weight);
    if oob_z0 > max_misses && oob_z1 > max_misses {
        return [0; 4];
    }
    if y0_alive && y1_alive {
        if !cloud.z_cols.is_empty() {
            let dz0 = roz0 + cloud.min_z;
            let dz1 = roz1 + cloud.min_z;
            if dz0 > -64 && dz1 < 64 {
                if cloud.min_x + rox >= 0
                    && cloud.max_x + rox < d.sx as i64
                    && cloud.min_y + roy0 >= 0
                    && cloud.max_y + roy1 < d.sy as i64
                {
                    let sy_i = d.sy as i64;
                    let base_idx = rox * sy_i + roy0;
                    let dy_off = shift_scale as usize;
                    return match (dz0 < 0, dz1 < 0) {
                        (false, false) => score_z_cols_quad_in_bounds::<false, false>(
                            &d.bits, sy_i, &cloud.z_cols, base_idx, dy_off, dz0 as u32, dz1 as u32, max_misses, total_weight,
                        ),
                        (true, false) => score_z_cols_quad_in_bounds::<true, false>(
                            &d.bits, sy_i, &cloud.z_cols, base_idx, dy_off, (-dz0) as u32, dz1 as u32, max_misses, total_weight,
                        ),
                        (true, true) => score_z_cols_quad_in_bounds::<true, true>(
                            &d.bits, sy_i, &cloud.z_cols, base_idx, dy_off, (-dz0) as u32, (-dz1) as u32, max_misses, total_weight,
                        ),
                        (false, true) => score_z_cols_quad_in_bounds::<false, true>(
                            &d.bits, sy_i, &cloud.z_cols, base_idx, dy_off, dz0 as u32, (-dz1) as u32, max_misses, total_weight,
                        ),
                    };
                }
                let dy_u64 = shift_scale as u64;
                return match (dz0 < 0, dz1 < 0) {
                    (false, false) => score_z_cols_quad_boundary::<false, false>(
                        &d.bits, d.sx, d.sy, cloud, rox, roy0, dy_u64, dz0 as u32, dz1 as u32, max_misses, total_weight,
                    ),
                    (true, false) => score_z_cols_quad_boundary::<true, false>(
                        &d.bits, d.sx, d.sy, cloud, rox, roy0, dy_u64, (-dz0) as u32, dz1 as u32, max_misses, total_weight,
                    ),
                    (true, true) => score_z_cols_quad_boundary::<true, true>(
                        &d.bits, d.sx, d.sy, cloud, rox, roy0, dy_u64, (-dz0) as u32, (-dz1) as u32, max_misses, total_weight,
                    ),
                    (false, true) => score_z_cols_quad_boundary::<false, true>(
                        &d.bits, d.sx, d.sy, cloud, rox, roy0, dy_u64, dz0 as u32, (-dz1) as u32, max_misses, total_weight,
                    ),
                };
            }
        } else {
            return score_voxels_quad_dense_w1(
                d, cloud, total_weight, rox, roy0, roz0, shift_scale, max_misses,
            );
        }
    }
    let (s00, s01) = if y0_alive {
        score_z_pair_dense_w1(
            d,
            cloud,
            total_weight,
            [cx, base_ty, base_tz],
            shift_scale,
            min_needed,
        )
    } else {
        (0, 0)
    };
    let (s10, s11) = if y1_alive {
        score_z_pair_dense_w1(
            d,
            cloud,
            total_weight,
            [cx, base_ty + 1, base_tz],
            shift_scale,
            min_needed,
        )
    } else {
        (0, 0)
    };
    [s00, s01, s10, s11]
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
            if cloud.oob_x(rox, sx, total_weight) > max_misses
                || cloud.oob_y(roy, sy, total_weight) > max_misses
                || cloud.oob_z(roz, sz, total_weight) > max_misses
            {
                return 0;
            }
            let bits = &d.bits;
            if d.words_per_z == 1 {
                if !cloud.z_cols.is_empty() {
                    return score_z_cols_single(
                        bits,
                        sx,
                        sy,
                        cloud,
                        rox,
                        roy,
                        roz + cloud.min_z,
                        0,
                        max_misses,
                        total_weight,
                    );
                }
                if cloud.min_x + rox >= 0
                    && cloud.max_x + rox < sx as i64
                    && cloud.min_y + roy >= 0
                    && cloud.max_y + roy < sy as i64
                    && cloud.min_z + roz >= 0
                    && cloud.max_z + roz < sz as i64
                {
                    let sy_i = sy as i64;
                    let base_idx = rox * sy_i + roy;
                    for v in &cloud.voxels {
                        let word = bits[(base_idx + (v.x as i64) * sy_i + (v.y as i64)) as usize];
                        if ((word >> ((v.z as i64 + roz) as u32)) & 1) == 0 {
                            misses += v.weight;
                            if misses > max_misses {
                                return 0;
                            }
                        }
                    }
                    return total_weight - misses;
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
        VoxelGrid::Tiled(t) => {
            for v in &cloud.voxels {
                if !t.contains(v.x as i64 + ox, v.y as i64 + oy, v.z as i64 + oz) {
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

/// Score up to 16 consecutive Z-offsets (`tz0 .. tz0 + n_tz`) for one `(tx, ty)` column
/// in a single pass over `cloud.z_cols`, loading each `bits[rx * sy + ry]` word ONCE
/// instead of `ceil(n_tz / 2)` times and aborting as soon as every Z-slot exceeds `max_misses`.
#[inline]
fn score_z_cols_all_z_dense_w1(
    d: &DenseBitGrid,
    cloud: &RotatedCloud,
    total_weight: u32,
    tx: i32,
    ty: i32,
    tz0: i32,
    n_tz: usize,
    shift_scale: i64,
    min_needed: u32,
    out_scores: &mut [u32; 16],
) -> u32 {
    if total_weight < min_needed || n_tz == 0 || cloud.z_cols.is_empty() {
        return 0;
    }
    let max_misses = total_weight - min_needed;
    let rox = (tx as i64) * shift_scale - d.min_x;
    let roy = (ty as i64) * shift_scale - d.min_y;
    let sx = d.sx;
    let sy = d.sy;
    if cloud.oob_x(rox, sx, total_weight) > max_misses
        || cloud.oob_y(roy, sy, total_weight) > max_misses
    {
        return 0;
    }
    let base_dz = (tz0 as i64) * shift_scale - d.min_z + cloud.min_z;
    let bits = &d.bits;

    let mut active_mask: u32 = 0;
    let mut shifts = [0u32; 16];
    let mut misses = [0u32; 16];
    let base_roz = (tz0 as i64) * shift_scale - d.min_z;
    for k in 0..n_tz {
        let dz = base_dz + (k as i64) * shift_scale;
        let roz = base_roz + (k as i64) * shift_scale;
        if dz > -64 && dz < 64 && cloud.oob_z(roz, d.sz, total_weight) <= max_misses {
            active_mask |= 1u32 << k;
            shifts[k] = (64 + dz) as u32;
        }
    }
    if active_mask == 0 {
        return 0;
    }

    if cloud.min_x + rox >= 0
        && cloud.max_x + rox < sx as i64
        && cloud.min_y + roy >= 0
        && cloud.max_y + roy < sy as i64
    {
        let sy_i = sy as i64;
        let base_idx = rox * sy_i + roy;
        for col in &cloud.z_cols {
            let wide = (bits[(base_idx + (col.x as i64) * sy_i + (col.y as i64)) as usize] as u128)
                << 64;
            let cc = col.count as u32;
            let cw = col.weight as u32;
            let zm = col.z_mask;
            let mut m = active_mask;
            while m != 0 {
                let k = m.trailing_zeros() as usize;
                m &= m - 1;
                let shifted = (wide >> shifts[k]) as u64;
                let nm = misses[k] + (cc - (zm & shifted).count_ones()) * cw;
                misses[k] = nm;
                if nm > max_misses {
                    active_mask &= !(1u32 << k);
                }
            }
            if active_mask == 0 {
                return 0;
            }
        }
    } else {
        for col in &cloud.z_cols {
            let rx = (col.x as i64 + rox) as u64;
            let ry = (col.y as i64 + roy) as u64;
            if rx < sx && ry < sy {
                let wide = (bits[(rx * sy + ry) as usize] as u128) << 64;
                let cc = col.count as u32;
                let cw = col.weight as u32;
                let zm = col.z_mask;
                let mut m = active_mask;
                while m != 0 {
                    let k = m.trailing_zeros() as usize;
                    m &= m - 1;
                    let shifted = (wide >> shifts[k]) as u64;
                    let nm = misses[k] + (cc - (zm & shifted).count_ones()) * cw;
                    misses[k] = nm;
                    if nm > max_misses {
                        active_mask &= !(1u32 << k);
                    }
                }
            } else {
                let tw = col.total_weight();
                let mut m = active_mask;
                while m != 0 {
                    let k = m.trailing_zeros() as usize;
                    m &= m - 1;
                    let nm = misses[k] + tw;
                    misses[k] = nm;
                    if nm > max_misses {
                        active_mask &= !(1u32 << k);
                    }
                }
            }
            if active_mask == 0 {
                return 0;
            }
        }
    }

    let mut m = active_mask;
    while m != 0 {
        let k = m.trailing_zeros() as usize;
        m &= m - 1;
        out_scores[k] = total_weight - misses[k];
    }
    active_mask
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
    if cloud.oob_x(rox, sx, total_weight) > max_misses
        || cloud.oob_y(roy, sy, total_weight) > max_misses
    {
        return (0, 0);
    }
    let z0_ok = cloud.oob_z(roz0, sz, total_weight) <= max_misses;
    let z1_ok = cloud.oob_z(roz1, sz, total_weight) <= max_misses;
    if !z0_ok && !z1_ok {
        return (0, 0);
    }
    let bits = &d.bits;

    if !cloud.z_cols.is_empty() {
        let dz0 = roz0 + cloud.min_z;
        let dz1 = roz1 + cloud.min_z;
        let ok0 = z0_ok && dz0 > -64 && dz0 < 64;
        let ok1 = z1_ok && dz1 > -64 && dz1 < 64;
        return match (ok0, ok1) {
            (false, false) => (0, 0),
            (true, false) => (
                score_z_cols_single(bits, sx, sy, cloud, rox, roy, dz0, 0, max_misses, total_weight),
                0,
            ),
            (false, true) => (
                0,
                score_z_cols_single(bits, sx, sy, cloud, rox, roy, dz1, 0, max_misses, total_weight),
            ),
            (true, true) => match (dz0 < 0, dz1 < 0) {
                (false, false) => score_z_cols_pair_dir::<false, false>(
                    bits, sx, sy, cloud, rox, roy, dz0 as u32, dz1 as u32, 0, 0, max_misses, total_weight,
                ),
                (true, false) => score_z_cols_pair_dir::<true, false>(
                    bits, sx, sy, cloud, rox, roy, (-dz0) as u32, dz1 as u32, 0, 0, max_misses, total_weight,
                ),
                (true, true) => score_z_cols_pair_dir::<true, true>(
                    bits, sx, sy, cloud, rox, roy, (-dz0) as u32, (-dz1) as u32, 0, 0, max_misses, total_weight,
                ),
                (false, true) => score_z_cols_pair_dir::<false, true>(
                    bits, sx, sy, cloud, rox, roy, dz0 as u32, (-dz1) as u32, 0, 0, max_misses, total_weight,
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
    cache: &mut RotationCache<'_>,
    queue: &mut BinaryHeap<SearchNode>,
    max_queue_size: usize,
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
    let y0_valid = base_ty >= vmin[1] && base_ty <= vmax[1];
    let y1_valid = (base_ty + 1) >= vmin[1] && (base_ty + 1) <= vmax[1];
    if !y0_valid && !y1_valid {
        return;
    }
    let mut xs = [0i32; 2];
    let mut n_x = 0usize;
    for dx in 0..=1 {
        let cx = base_tx + dx;
        if cx >= vmin[0] && cx <= vmax[0] {
            xs[n_x] = cx;
            n_x += 1;
        }
    }
    if n_x == 0 {
        return;
    }
    let mut xy_cols = [[0i32; 2]; 4];
    let mut n_xy = 0usize;
    for &cx in &xs[..n_x] {
        if y0_valid {
            xy_cols[n_xy] = [cx, base_ty];
            n_xy += 1;
        }
        if y1_valid {
            xy_cols[n_xy] = [cx, base_ty + 1];
            n_xy += 1;
        }
    }

    let base_r = node.roll * ang.num_div[0];
    let base_p = node.pitch * ang.num_div[1];
    let base_y = node.yaw * ang.num_div[2];
    let dense_w1 = match grid {
        VoxelGrid::Dense(d) if d.words_per_z == 1 && z0_valid && z1_valid => Some(d),
        _ => None,
    };
    let use_quad = dense_w1.is_some() && y0_valid && y1_valid;

    let mut min_needed = cache.local_top_k.node_min_needed(ctx, node);
    if ctx.has_saturated_top_k() || node.score < min_needed {
        return;
    }

    let mut record_child = |score: u32,
                            cx: i32,
                            cy_t: i32,
                            cz: i32,
                            cr: u32,
                            cp: u32,
                            cy: u32,
                            min_needed: &mut u32,
                            ltk: &mut LocalTopK|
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
            if !ltk.leaf_is_dominated(ctx, child) {
                ctx.record_leaf(child, None);
            }
            if local_best.map_or(true, |b| child > b) {
                *local_best = Some(child);
            }
            *min_needed = ltk.node_min_needed(ctx, node);
            return ctx.has_saturated_top_k() || node.score < *min_needed;
        }
        push_bounded(queue, child, max_queue_size);
        false
    };

    for dr in 0..ang.num_div[0] {
        if ctx.is_stopped() || (dr > 0 && ctx.check_stop()) {
            return;
        }
        let cr = base_r + dr;
        for dp in 0..ang.num_div[1] {
            let cp = base_p + dp;
            for dy in 0..ang.num_div[2] {
                let cy = base_y + dy;
                min_needed = cache.local_top_k.node_min_needed(ctx, node);
                if ctx.has_saturated_top_k() || node.score < min_needed {
                    return;
                }
                let (voxels, ltk) = cache.get_or_build_with_topk(
                    child_level,
                    (cr, cp, cy),
                    ang,
                    res,
                    ctx.src_pts,
                    ctx.src_weights,
                );
                if use_quad {
                    let d = dense_w1.unwrap();
                    for &cx in &xs[..n_x] {
                        let quad_need = if child_level == 0 {
                            ltk.quad_min_needed_l0(ctx, cx, base_ty, base_tz, cy, min_needed)
                        } else {
                            min_needed
                        };
                        if node.score < quad_need {
                            continue;
                        }
                        let sc = score_quad_dense_w1(
                            d,
                            voxels,
                            ctx.total_weight,
                            cx,
                            base_ty,
                            base_tz,
                            shift_scale,
                            quad_need,
                        );
                        if record_child(sc[0], cx, base_ty, base_tz, cr, cp, cy, &mut min_needed, ltk)
                            || record_child(sc[1], cx, base_ty, base_tz + 1, cr, cp, cy, &mut min_needed, ltk)
                            || record_child(sc[2], cx, base_ty + 1, base_tz, cr, cp, cy, &mut min_needed, ltk)
                            || record_child(sc[3], cx, base_ty + 1, base_tz + 1, cr, cp, cy, &mut min_needed, ltk)
                        {
                            return;
                        }
                    }
                } else if let Some(d) = dense_w1 {
                    for &[cx, cy_t] in &xy_cols[..n_xy] {
                        let (s0, s1) = score_z_pair_dense_w1(
                            d,
                            voxels,
                            ctx.total_weight,
                            [cx, cy_t, base_tz],
                            shift_scale,
                            min_needed,
                        );
                        if record_child(s0, cx, cy_t, base_tz, cr, cp, cy, &mut min_needed, ltk) {
                            return;
                        }
                        if record_child(s1, cx, cy_t, base_tz + 1, cr, cp, cy, &mut min_needed, ltk) {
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
                            if record_child(s0, cx, cy_t, base_tz, cr, cp, cy, &mut min_needed, ltk) {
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
                                ltk,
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

/// Zero-tilt (`roll = r_mid[l], pitch = p_mid[l]`) best-first BnB from a seed node
/// down to level 0 with a tight pop budget. Unlike a 1-wide greedy plunge, this explores
/// tied sibling cells cleanly while keeping only 16 children/node (vs 64 in 6-DoF BnB),
/// returning a 100% admissible level-0 leaf bound for exact 6-DoF BnB.
fn zero_tilt_bnb_from_seeds(
    seeds: &[SearchNode],
    r_mid: &[u32],
    p_mid: &[u32],
    ctx: &SearchContext<'_>,
    cache: &mut RotationCache<'_>,
    max_pops: u32,
) -> Option<SearchNode> {
    if ctx.check_stop() || ctx.has_saturated_top_k() {
        return None;
    }
    let mut heap = BinaryHeap::with_capacity(seeds.len().saturating_mul(8).max(64));
    let mut best_leaf: Option<SearchNode> = None;
    for &s in seeds {
        if s.score >= cache.local_top_k.incumbent_min_needed(ctx, s) {
            heap.push(s);
        }
    }
    let mut pops = 0u32;
    while let Some(node) = heap.pop() {
        pops += 1;
        if pops > max_pops {
            break;
        }
        if (pops & 7) == 0 && ctx.check_stop() {
            break;
        }
        if ctx.has_saturated_top_k() {
            break;
        }
        let mut min_needed = cache.local_top_k.incumbent_min_needed(ctx, node);
        if node.score < min_needed {
            continue;
        }
        if node.level == 0 {
            if !cache.local_top_k.leaf_is_dominated(ctx, node) {
                ctx.record_leaf(node, None);
            }
            if best_leaf.map_or(true, |b| node > b) {
                best_leaf = Some(node);
            }
            if ctx.has_saturated_top_k() {
                break;
            }
            continue;
        }
        let cl = (node.level as usize) - 1;
        let ang = &ctx.ang_info[cl];
        let grid = &ctx.pyramid.levels[cl];
        let res = ctx.pyramid.resolutions[cl];
        let shift_scale = if cl == 0 { 2 } else { 1 };
        let vmin = ctx.valid_min[cl];
        let vmax = ctx.valid_max[cl];
        let base_tx = node.tx.saturating_mul(2);
        let base_ty = node.ty.saturating_mul(2);
        let base_tz = node.tz.saturating_mul(2);
        let z0_ok = base_tz >= vmin[2] && base_tz <= vmax[2];
        let z1_ok = (base_tz + 1) >= vmin[2] && (base_tz + 1) <= vmax[2];
        if !z0_ok && !z1_ok {
            continue;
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
            continue;
        }

        let cr = r_mid[cl];
        let cp = p_mid[cl];
        // At level 0, test the 1-2 roll/pitch bins straddling 0.0 so even-count angular
        // splits never miss an exact zero-tilt leaf due to +-0.5*step quantization.
        let mut r_cands = [cr, cr];
        let mut nr = 1usize;
        let mut p_cands = [cp, cp];
        let mut np = 1usize;
        if cl == 0 {
            let r_ang = ang.min_rpy[0] + (cr as f64 + 0.5) * ang.step[0];
            if r_ang < -1e-12 {
                r_cands[1] = cr + 1;
                nr = 2;
            } else if r_ang > 1e-12 && cr > 0 {
                r_cands[1] = cr - 1;
                nr = 2;
            }
            let p_ang = ang.min_rpy[1] + (cp as f64 + 0.5) * ang.step[1];
            if p_ang < -1e-12 {
                p_cands[1] = cp + 1;
                np = 2;
            } else if p_ang > 1e-12 && cp > 0 {
                p_cands[1] = cp - 1;
                np = 2;
            }
        }
        let base_y = node.yaw * ang.num_div[2];
        let dense_w1 = match grid {
            VoxelGrid::Dense(d) if d.words_per_z == 1 && z0_ok && z1_ok => Some(d),
            _ => None,
        };

        let mut push_child = |sc: u32,
                              cx: i32,
                              cy_t: i32,
                              cz: i32,
                              rc: u32,
                              pc: u32,
                              cy: u32,
                              min_n: &mut u32,
                              ltk: &mut LocalTopK| {
            if sc < *min_n {
                return;
            }
            let cand = SearchNode {
                score: sc,
                level: cl as u8,
                tx: cx,
                ty: cy_t,
                tz: cz,
                roll: rc,
                pitch: pc,
                yaw: cy,
            };
            if cl == 0 {
                if !ltk.leaf_is_dominated(ctx, cand) {
                    ctx.record_leaf(cand, None);
                }
                if best_leaf.map_or(true, |b| cand > b) {
                    best_leaf = Some(cand);
                }
                *min_n = ltk.incumbent_min_needed(ctx, node);
            } else {
                push_bounded(&mut heap, cand, MAX_BNB_QUEUE_SIZE);
            }
        };

        for &rc in &r_cands[..nr] {
            for &pc in &p_cands[..np] {
                for dy in 0..ang.num_div[2] {
                    let cy = base_y + dy;
                    if node.score < min_needed {
                        break;
                    }
                    let (voxels, ltk) = cache.get_or_build_with_topk(
                        cl,
                        (rc, pc, cy),
                        ang,
                        res,
                        ctx.src_pts,
                        ctx.src_weights,
                    );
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
                            push_child(s0, cx, cy_t, base_tz, rc, pc, cy, &mut min_needed, ltk);
                            push_child(s1, cx, cy_t, base_tz + 1, rc, pc, cy, &mut min_needed, ltk);
                        }
                    } else {
                        for &[cx, cy_t] in &xy_cols[..n_xy] {
                            if z0_ok {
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
                                push_child(s0, cx, cy_t, base_tz, rc, pc, cy, &mut min_needed, ltk);
                            }
                            if z1_ok {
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
                                push_child(s1, cx, cy_t, base_tz + 1, rc, pc, cy, &mut min_needed, ltk);
                            }
                        }
                    }
                    if ctx.has_saturated_top_k() {
                        return best_leaf;
                    }
                }
            }
        }
    }
    best_leaf
}

/// Select a compact, spatially-spread, wall-prioritized probe subset (up to 48 points)
/// paired with `1` (ground) vs `3` (non-ground structure) weights.
fn select_structure_probe_points(src_pts: &[[f64; 3]], seed_res: f64) -> (Vec<[f64; 3]>, Vec<u32>) {
    const MAX_PROBE: usize = 48;
    const WALL_TARGET: usize = 36;
    if src_pts.len() <= MAX_PROBE {
        let w = compute_scan_point_weights(src_pts);
        return (src_pts.to_vec(), w);
    }
    let mut min_z = f64::INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    for p in src_pts {
        min_z = min_z.min(p[2]);
        max_z = max_z.max(p[2]);
    }
    let span_z = (max_z - min_z).max(1e-3);
    let n_bins = ((span_z / 0.25).ceil() as usize).clamp(1, 64);
    let lower_limit = ((n_bins as f64 * 0.45).ceil() as usize).clamp(1, n_bins);
    let mut hist = [0u32; 64];
    for p in src_pts {
        let b = (((p[2] - min_z) / 0.25).floor() as usize).min(n_bins - 1);
        hist[b] += 1;
    }
    let mut mode_bin = 0usize;
    let mut mode_cnt = 0u32;
    for (b, &cnt) in hist[..lower_limit].iter().enumerate() {
        if cnt > mode_cnt {
            mode_cnt = cnt;
            mode_bin = b;
        }
    }
    let mode_z_lo = min_z + (mode_bin as f64 - 0.5) * 0.25;
    let mode_z_hi = min_z + (mode_bin as f64 + 1.5) * 0.25;

    let inv_sep = 1.0 / (seed_res * 0.55).max(0.5);
    let mut seen_wall = FlatVoxelSet::with_capacity(256);
    let mut seen_floor = FlatVoxelSet::with_capacity(256);
    let mut wall_pts = Vec::with_capacity(256);
    let mut floor_pts = Vec::with_capacity(256);
    for &p in src_pts {
        let vx = fast_floor_i64(p[0] * inv_sep);
        let vy = fast_floor_i64(p[1] * inv_sep);
        let vz = fast_floor_i64(p[2] * inv_sep);
        if p[2] < mode_z_lo || p[2] > mode_z_hi {
            if seen_wall.insert(vx, vy, vz) {
                wall_pts.push(p);
            }
        } else if seen_floor.insert(vx, vy, vz) {
            floor_pts.push(p);
        }
    }

    let mut out = Vec::with_capacity(MAX_PROBE);
    let mut out_w = Vec::with_capacity(MAX_PROBE);
    let take_wall = wall_pts.len().min(WALL_TARGET);
    if take_wall > 0 {
        for k in 0..take_wall {
            out.push(wall_pts[(k * wall_pts.len()) / take_wall]);
            out_w.push(STRUCTURE_POINT_WEIGHT);
        }
    }
    let rem = MAX_PROBE - out.len();
    let take_floor = floor_pts.len().min(rem);
    if take_floor > 0 {
        let fw = if take_wall > 0 {
            GROUND_POINT_WEIGHT
        } else {
            GROUND_POINT_WEIGHT
        };
        for k in 0..take_floor {
            out.push(floor_pts[(k * floor_pts.len()) / take_floor]);
            out_w.push(fw);
        }
    }
    if out.len() < 16 {
        let take = src_pts.len().min(MAX_PROBE);
        out.clear();
        for k in 0..take {
            out.push(src_pts[(k * src_pts.len()) / take]);
        }
        out_w = compute_scan_point_weights(&out);
    }
    (out, out_w)
}

struct IncumbentHit {
    leaf: SearchNode,
    polished: Option<([f64; 3], [f64; 3], u32)>,
}

/// Exact admissible zero-tilt (`roll ≈ 0, pitch ≈ 0`) coarse-to-fine incumbent discovery.
/// Phase 1 scans the map uniformly at `seed_l` using a compact 48-point wall-prioritized
/// probe and promotes passing hits to `seed_l - 1` (eliminating coarse-level vertical/wall
/// dilation ties). High-scoring `seed_l - 1` hits immediately trigger 4-DoF full-scan
/// refinement + `V_0` sub-voxel polish. `shared_best` is raised strictly by discrete
/// level-0 `leaf.score` so 6-DoF BnB remains admissible; early-stop triggers only when
/// an in-bounds polished pose achieves `total_weight` (100% `V_0` match).
/// Compute the zero-tilt `(r_mid[l], p_mid[l])` chain and cumulative yaw counts per level.
fn compute_zero_tilt_chain(ang_info: &[LevelAngularInfo]) -> (Vec<u32>, Vec<u32>, Vec<u32>) {
    let num_levels = ang_info.len();
    let max_level = num_levels - 1;
    let mut r_mid = vec![0u32; num_levels];
    let mut p_mid = vec![0u32; num_levels];
    let mut yaw_counts = vec![1u32; num_levels];
    for l in (0..=max_level).rev() {
        let ang = &ang_info[l];
        let base_r = if l == max_level { 0 } else { r_mid[l + 1] * ang.num_div[0] };
        let base_p = if l == max_level { 0 } else { p_mid[l + 1] * ang.num_div[1] };
        let mut best_r = base_r;
        let mut best_r_abs = f64::INFINITY;
        for dr in 0..ang.num_div[0] {
            let a = (ang.min_rpy[0] + ((base_r + dr) as f64 + 0.5) * ang.step[0]).abs();
            if a < best_r_abs {
                best_r_abs = a;
                best_r = base_r + dr;
            }
        }
        let mut best_p = base_p;
        let mut best_p_abs = f64::INFINITY;
        for dp in 0..ang.num_div[1] {
            let a = (ang.min_rpy[1] + ((base_p + dp) as f64 + 0.5) * ang.step[1]).abs();
            if a < best_p_abs {
                best_p_abs = a;
                best_p = base_p + dp;
            }
        }
        r_mid[l] = best_r;
        p_mid[l] = best_p;
        yaw_counts[l] = if l == max_level {
            ang.num_div[2]
        } else {
            yaw_counts[l + 1].saturating_mul(ang.num_div[2])
        };
    }
    (r_mid, p_mid, yaw_counts)
}

#[cfg(test)]
fn find_zero_tilt_incumbent(
    ctx: &SearchContext<'_>,
    num_threads: usize,
) -> Option<IncumbentHit> {
    let shared_rot = SharedRotationCache::new(ctx.pyramid, ctx.ang_info);
    find_zero_tilt_incumbent_with_cache(ctx, num_threads, &shared_rot)
}

fn find_zero_tilt_incumbent_with_cache(
    ctx: &SearchContext<'_>,
    num_threads: usize,
    shared_rot: &SharedRotationCache,
) -> Option<IncumbentHit> {
    let num_levels = ctx.pyramid.resolutions.len();
    let max_level = num_levels - 1;
    if max_level < 2 {
        return None;
    }

    let (r_mid, p_mid, yaw_counts) = compute_zero_tilt_chain(ctx.ang_info);

    // Pick the finest discriminative seed level whose `(trans * yaws)` fits in <= 12M probes.
    let mut seed_l = max_level;
    for l in (2..=max_level).rev() {
        let vmin = ctx.valid_min[l];
        let vmax = ctx.valid_max[l];
        let nx = (vmax[0] as i64 - vmin[0] as i64 + 1).max(0) as u64;
        let ny = (vmax[1] as i64 - vmin[1] as i64 + 1).max(0) as u64;
        let nz = (vmax[2] as i64 - vmin[2] as i64 + 1).max(0) as u64;
        let probes = nx
            .saturating_mul(ny)
            .saturating_mul(nz)
            .saturating_mul(yaw_counts[l] as u64);
        if probes > 0 && probes <= 12_000_000 {
            seed_l = l;
        } else {
            break;
        }
    }

    let vmin = ctx.valid_min[seed_l];
    let vmax = ctx.valid_max[seed_l];
    let n_yaws = yaw_counts[seed_l] as usize;
    if n_yaws == 0 || vmin[0] > vmax[0] || vmin[1] > vmax[1] || vmin[2] > vmax[2] {
        return None;
    }

    let seed_res = ctx.pyramid.resolutions[seed_l];
    let (probe_pts, probe_weights) = select_structure_probe_points(ctx.src_pts, seed_res);
    let probe_weight: u32 = probe_weights.iter().copied().sum();
    if probe_weight == 0 {
        return None;
    }
    let thresh_frac = (ctx.threshold_count as f64 / ctx.total_weight.max(1) as f64).clamp(0.0, 1.0);
    let probe_floor = ((probe_weight as f64) * thresh_frac.clamp(0.75, 0.84))
        .floor()
        .max(1.0) as u32;
    let probe_tie_margin = ((probe_weight as u64) * 8 / 100).max(2) as u32;
    let inline_dive_thresh = ((probe_weight as f64) * (thresh_frac + 0.15).clamp(0.88, 0.94))
        .floor()
        .max(probe_floor as f64) as u32;
    let sub_gate_thresh = ((probe_weight as f64) * (thresh_frac + 0.10).clamp(0.82, 0.90))
        .floor()
        .max(probe_floor as f64) as u32;

    struct LevelView<'a> {
        level: usize,
        grid: &'a VoxelGrid,
        dense_w1: Option<&'a DenseBitGrid>,
        res: f64,
        ang: &'a LevelAngularInfo,
        r: u32,
        p: u32,
        shift: i64,
        vmin: [i32; 3],
        vmax: [i32; 3],
    }
    let level_view = |l: usize| -> LevelView<'_> {
        let grid = &ctx.pyramid.levels[l];
        LevelView {
            level: l,
            grid,
            dense_w1: match grid {
                VoxelGrid::Dense(d) if d.words_per_z == 1 => Some(d),
                _ => None,
            },
            res: ctx.pyramid.resolutions[l],
            ang: &ctx.ang_info[l],
            r: r_mid[l],
            p: p_mid[l],
            shift: if l == 0 { 2 } else { 1 },
            vmin: ctx.valid_min[l],
            vmax: ctx.valid_max[l],
        }
    };

    let seed = level_view(seed_l);
    let use_gate = seed_l < max_level;
    let sweep = level_view(if use_gate { seed_l + 1 } else { seed_l });
    let n_sweep_yaws = yaw_counts[sweep.level] as usize;
    if n_sweep_yaws == 0
        || sweep.vmin[0] > sweep.vmax[0]
        || sweep.vmin[1] > sweep.vmax[1]
        || sweep.vmin[2] > sweep.vmax[2]
    {
        return None;
    }

    // Child level `fine_l = seed_l - 1` breaks coarse-level dilation ties; when `fine_l >= 1`,
    // `sub_l = fine_l - 1` (e.g. level 1 = 0.4 m or level 0 = 0.2 m) gates inline full-scan
    // refinement in <1 us so wrong poses that only pass at coarse levels never trigger BnB.
    let fine = level_view(seed_l - 1);
    let has_sub_gate = fine.level >= 1;
    let sub = level_view(fine.level.saturating_sub(1));

    let r_mid_ref = r_mid.as_slice();
    let p_mid_ref = p_mid.as_slice();
    let probe_ref = probe_pts.as_slice();
    let probe_w_ref = probe_weights.as_slice();
    let workers = num_threads.min(n_sweep_yaws).max(1);
    let shared_fine_min = AtomicU32::new(probe_floor);
    let shared_fine_min = &shared_fine_min;
    let (seed_ref, sweep_ref, fine_ref, sub_ref) = (&seed, &sweep, &fine, &sub);

    let t_bounds = (ctx.shifted_min, ctx.shifted_max);
    let polish_and_record = |leaf: SearchNode, best_hit: &mut Option<IncumbentHit>| {
        if ctx.cancelled.load(AtomicOrdering::Acquire) {
            return;
        }
        let pol = polish_leaf_pose(
            ctx.pyramid,
            ctx.src_pts,
            ctx.src_weights,
            leaf,
            &ctx.ang_info[0],
            t_bounds,
            ctx.cancel,
            ctx.deadline,
        );
        if ctx.cancelled.load(AtomicOrdering::Acquire) {
            return;
        }
        ctx.record_leaf(leaf, Some(pol));
        let improved = best_hit.as_ref().map_or(true, |b| {
            let prev_sc = b.polished.map_or(b.leaf.score, |p| p.2);
            pol.2 > prev_sc || (pol.2 == prev_sc && leaf > b.leaf)
        });
        if improved {
            *best_hit = Some(IncumbentHit {
                leaf,
                polished: Some(pol),
            });
        }
    };

    // Phase 1: ultra-fast wall-prioritized 48-point sweep at `sweep_l` (with `gate_l -> seed_l`
    // expansion when `seed_l < max_level`), immediate `fine_l = seed_l - 1` promotion,
    // microsecond `sub_l` verification gate, and inline full-scan polish retaining Top-K separated hits.
    let worker_out: Vec<(Option<IncumbentHit>, Vec<SearchNode>)> = thread::scope(|scope| {
        let mut handles = Vec::with_capacity(workers);
        for tid in 0..workers {
            handles.push(scope.spawn(move || {
                let mut scratch_packed: Vec<(u64, u32)> = Vec::with_capacity(probe_ref.len());
                let mut scratch_fallback: Vec<([i64; 3], u32)> = Vec::new();
                let mut full_cache: Option<RotationCache<'_>> = None;
                let mut phase1_top_k = LocalTopK::default();
                let mut best_hit: Option<IncumbentHit> = None;
                let mut top_k: Vec<SearchNode> = Vec::with_capacity(32);
                let mut min_top_score = probe_floor;
                let mut tie_seen = 0u64;
                let mut inline_dives = 16u32;
                let seed_div_y = if use_gate {
                    seed_ref.ang.num_div[2] as usize
                } else {
                    1usize
                };
                let mut seed_clouds: Vec<RotatedCloud> = Vec::with_capacity(seed_div_y);
                let mut fine_clouds_by_s: Vec<Vec<RotatedCloud>> = (0..seed_div_y)
                    .map(|_| Vec::with_capacity(fine_ref.ang.num_div[2] as usize))
                    .collect();
                let mut sub_clouds_by_s: Vec<Vec<RotatedCloud>> = (0..seed_div_y)
                    .map(|_| {
                        Vec::with_capacity((fine_ref.ang.num_div[2] * sub_ref.ang.num_div[2]) as usize)
                    })
                    .collect();
                let mut z_scores = [0u32; 16];
                let n_tz_sweep =
                    (sweep_ref.vmax[2] as i64 - sweep_ref.vmin[2] as i64 + 1).max(0) as usize;
                let force_sweep_z_cols = sweep_ref.dense_w1.is_some() && n_tz_sweep <= 16;

                let push_cand = |node: SearchNode,
                                 top_k: &mut Vec<SearchNode>,
                                 min_top: &mut u32,
                                 ties: &mut u64| {
                    if top_k.len() < 32 {
                        top_k.push(node);
                        if top_k.len() == 32 {
                            *min_top = top_k.iter().map(|n| n.score).min().unwrap_or(probe_floor);
                            shared_fine_min.fetch_max(*min_top, AtomicOrdering::Relaxed);
                        }
                    } else if node.score > *min_top {
                        if let Some((min_i, _)) =
                            top_k.iter().enumerate().min_by_key(|(_, n)| n.score)
                        {
                            top_k[min_i] = node;
                            *min_top = top_k.iter().map(|n| n.score).min().unwrap_or(probe_floor);
                            shared_fine_min.fetch_max(*min_top, AtomicOrdering::Relaxed);
                        }
                    } else if node.score == *min_top {
                        *ties = ties.wrapping_add(1);
                        if (*ties & 3) == 0 {
                            let slot = ((*ties >> 2) as usize) % top_k.len();
                            if top_k[slot].score == *min_top {
                                top_k[slot] = node;
                            }
                        }
                    }
                };

                let mut promote_hit = |tx: i32,
                                       ty: i32,
                                       tz: i32,
                                       yaw_u32: u32,
                                       fine_clouds: &[RotatedCloud],
                                       sub_clouds: &[RotatedCloud],
                                       top_k: &mut Vec<SearchNode>,
                                       min_top: &mut u32,
                                       ties: &mut u64| {
                    let btx = tx.saturating_mul(2);
                    let bty = ty.saturating_mul(2);
                    let btz = tz.saturating_mul(2);
                    let z0_ok = btz >= fine_ref.vmin[2] && btz <= fine_ref.vmax[2];
                    let z1_ok = (btz + 1) >= fine_ref.vmin[2] && (btz + 1) <= fine_ref.vmax[2];
                    if !z0_ok && !z1_ok {
                        return;
                    }
                    let mut best_fine_score = 0u32;
                    let mut best_fine_node: Option<(usize, i32, i32, i32)> = None;
                    let mut need = (*min_top).max(shared_fine_min.load(AtomicOrdering::Relaxed));
                    let fine_base_y = yaw_u32 * fine_ref.ang.num_div[2];
                    'fine_search: for (dy_f, fc) in fine_clouds.iter().enumerate() {
                        for dx in 0..=1 {
                            let cx = btx + dx;
                            if cx < fine_ref.vmin[0] || cx > fine_ref.vmax[0] {
                                continue;
                            }
                            for ddy in 0..=1 {
                                let cy_t = bty + ddy;
                                if cy_t < fine_ref.vmin[1] || cy_t > fine_ref.vmax[1] {
                                    continue;
                                }
                                let (s0, s1) = if let (Some(fd), true, true) =
                                    (fine_ref.dense_w1, z0_ok, z1_ok)
                                {
                                    score_z_pair_dense_w1(fd, fc, probe_weight, [cx, cy_t, btz], fine_ref.shift, need)
                                } else {
                                    let a = if z0_ok {
                                        score_weighted_voxels(fine_ref.grid, fc, probe_weight, cx, cy_t, btz, fine_ref.shift, need)
                                    } else {
                                        0
                                    };
                                    let b = if z1_ok {
                                        score_weighted_voxels(fine_ref.grid, fc, probe_weight, cx, cy_t, btz + 1, fine_ref.shift, need.max(a))
                                    } else {
                                        0
                                    };
                                    (a, b)
                                };
                                for (sc, cz) in [(s0, btz), (s1, btz + 1)] {
                                    if sc > best_fine_score {
                                        best_fine_score = sc;
                                        best_fine_node = Some((dy_f, cx, cy_t, cz));
                                        need = need.max(sc);
                                        if best_fine_score >= probe_weight {
                                            break 'fine_search;
                                        }
                                    }
                                }
                            }
                        }
                    }
                    let floor_now = (*min_top).max(shared_fine_min.load(AtomicOrdering::Relaxed));
                    if best_fine_score >= floor_now {
                        let lift = best_fine_score.saturating_sub(probe_tie_margin);
                        if lift > probe_floor {
                            shared_fine_min.fetch_max(lift, AtomicOrdering::Relaxed);
                        }
                    } else {
                        return;
                    }
                    let parent = SearchNode {
                        score: best_fine_score,
                        level: seed_l as u8,
                        tx,
                        ty,
                        tz,
                        roll: seed_ref.r,
                        pitch: seed_ref.p,
                        yaw: yaw_u32,
                    };
                    // Microsecond `sub_l` (e.g. 0.4 m) probe verification before invoking any
                    // full-scan refinement: rejects 99.9% of coarse false positives in <1 us.
                    if best_fine_score >= inline_dive_thresh && inline_dives > 0 {
                        let mut dive_target: Option<SearchNode> = None;
                        if has_sub_gate {
                            if let Some((dy_f, fx, fy, fz)) = best_fine_node {
                                let sub_div_y = sub_ref.ang.num_div[2] as usize;
                                let sub_slice_start = dy_f * sub_div_y;
                                let sub_slice_end =
                                    (sub_slice_start + sub_div_y).min(sub_clouds.len());
                                let stx = fx.saturating_mul(2);
                                let sty = fy.saturating_mul(2);
                                let stz = fz.saturating_mul(2);
                                let sz0 = stz >= sub_ref.vmin[2] && stz <= sub_ref.vmax[2];
                                let sz1 = (stz + 1) >= sub_ref.vmin[2] && (stz + 1) <= sub_ref.vmax[2];
                                let sub_thresh = sub_gate_thresh;
                                let mut best_sub_sc = 0u32;
                                if sz0 || sz1 {
                                    'sub_check: for sc_cloud in &sub_clouds[sub_slice_start..sub_slice_end] {
                                        for dx in 0..=1 {
                                            let sx = stx + dx;
                                            if sx < sub_ref.vmin[0] || sx > sub_ref.vmax[0] {
                                                continue;
                                            }
                                            for dy in 0..=1 {
                                                let sy = sty + dy;
                                                if sy < sub_ref.vmin[1] || sy > sub_ref.vmax[1] {
                                                    continue;
                                                }
                                                let cur_need = sub_thresh.max(best_sub_sc);
                                                if let (Some(sd), true, true) =
                                                    (sub_ref.dense_w1, sz0, sz1)
                                                {
                                                    let (a, b) = score_z_pair_dense_w1(
                                                        sd, sc_cloud, probe_weight, [sx, sy, stz], sub_ref.shift, cur_need,
                                                    );
                                                    best_sub_sc = best_sub_sc.max(a.max(b));
                                                } else {
                                                    for (ok, sz) in [(sz0, stz), (sz1, stz + 1)] {
                                                        if ok {
                                                            let v = score_weighted_voxels(
                                                                sub_ref.grid, sc_cloud, probe_weight, sx, sy, sz, sub_ref.shift, sub_thresh.max(best_sub_sc),
                                                            );
                                                            best_sub_sc = best_sub_sc.max(v);
                                                        }
                                                    }
                                                }
                                                if best_sub_sc >= sub_thresh {
                                                    break 'sub_check;
                                                }
                                            }
                                        }
                                    }
                                }
                                if best_sub_sc >= sub_thresh {
                                    // Refine the winning `fine_l` parent (only 2 levels above level 0!).
                                    dive_target = Some(SearchNode {
                                        score: best_fine_score,
                                        level: fine_ref.level as u8,
                                        tx: fx,
                                        ty: fy,
                                        tz: fz,
                                        roll: fine_ref.r,
                                        pitch: fine_ref.p,
                                        yaw: fine_base_y + dy_f as u32,
                                    });
                                }
                            }
                        } else if let Some((dy_f, fx, fy, fz)) = best_fine_node {
                            dive_target = Some(SearchNode {
                                score: best_fine_score,
                                level: fine_ref.level as u8,
                                tx: fx,
                                ty: fy,
                                tz: fz,
                                roll: fine_ref.r,
                                pitch: fine_ref.p,
                                yaw: fine_base_y + dy_f as u32,
                            });
                        }

                        if let Some(target) = dive_target {
                            let tl = target.level as usize;
                            let t_res = ctx.pyramid.resolutions[tl];
                            let t_step_yaw = ctx.ang_info[tl].step[2];
                            let t_center = [
                                (target.tx as f64 + 0.5) * t_res,
                                (target.ty as f64 + 0.5) * t_res,
                                (target.tz as f64 + 0.5) * t_res,
                            ];
                            let t_yaw = ctx.ang_info[tl].min_rpy[2]
                                + (target.yaw as f64 + 0.5) * t_step_yaw;
                            let already_saturated = phase1_top_k.has_saturated_cluster_at(
                                ctx,
                                t_center,
                                t_yaw,
                                t_res,
                                t_step_yaw,
                            );
                            if !already_saturated {
                                inline_dives -= 1;
                                let cache = full_cache.get_or_insert_with(|| {
                                    RotationCache::new(shared_rot, ctx.src_pts.len())
                                });
                                let min_full = cache.local_top_k.incumbent_min_needed(ctx, target);
                                let fcloud = cache.get_or_build(
                                    tl,
                                    (target.roll, target.pitch, target.yaw),
                                    &ctx.ang_info[tl],
                                    ctx.pyramid.resolutions[tl],
                                    ctx.src_pts,
                                    ctx.src_weights,
                                );
                                let full_sc = score_weighted_voxels(
                                    &ctx.pyramid.levels[tl],
                                    fcloud,
                                    ctx.total_weight,
                                    target.tx,
                                    target.ty,
                                    target.tz,
                                    if tl == 0 { 2 } else { 1 },
                                    min_full,
                                );
                                if full_sc >= min_full {
                                    let seed_full = SearchNode {
                                        score: full_sc,
                                        ..target
                                    };
                                    if let Some(leaf) = zero_tilt_bnb_from_seeds(
                                        &[seed_full],
                                        r_mid_ref,
                                        p_mid_ref,
                                        ctx,
                                        cache,
                                        128,
                                    ) {
                                        polish_and_record(leaf, &mut best_hit);
                                    }
                                }
                            }
                        }
                    }
                    push_cand(parent, top_k, min_top, ties);
                };

                let ensure_fine_sub = |seed_yaw: u32,
                                       fine_clouds: &mut Vec<RotatedCloud>,
                                       sub_clouds: &mut Vec<RotatedCloud>,
                                       scratch_p: &mut Vec<(u64, u32)>,
                                       scratch_f: &mut Vec<([i64; 3], u32)>| {
                    if !fine_clouds.is_empty() {
                        return;
                    }
                    let base_y = seed_yaw * fine_ref.ang.num_div[2];
                    for dy in 0..fine_ref.ang.num_div[2] {
                        let fy = base_y + dy;
                        fine_clouds.push(quantize_rotated_scan(
                            fine_ref.level,
                            fine_ref.ang.angles(fine_ref.r, fine_ref.p, fy),
                            fine_ref.res,
                            probe_ref,
                            probe_w_ref,
                            fine_ref.dense_w1.is_some(),
                            false,
                            scratch_p,
                            scratch_f,
                        ));
                        if has_sub_gate {
                            let sub_base_y = fy * sub_ref.ang.num_div[2];
                            for sdy in 0..sub_ref.ang.num_div[2] {
                                sub_clouds.push(quantize_rotated_scan(
                                    sub_ref.level,
                                    sub_ref.ang.angles(sub_ref.r, sub_ref.p, sub_base_y + sdy),
                                    sub_ref.res,
                                    probe_ref,
                                    probe_w_ref,
                                    sub_ref.dense_w1.is_some(),
                                    false,
                                    scratch_p,
                                    scratch_f,
                                ));
                            }
                        }
                    }
                };

                let mut handle_sweep_hit = |tx: i32,
                                            ty: i32,
                                            tz: i32,
                                            sweep_yaw: u32,
                                            seed_clouds: &mut Vec<RotatedCloud>,
                                            fine_by_s: &mut [Vec<RotatedCloud>],
                                            sub_by_s: &mut [Vec<RotatedCloud>],
                                            scratch_p: &mut Vec<(u64, u32)>,
                                            scratch_f: &mut Vec<([i64; 3], u32)>,
                                            top_k: &mut Vec<SearchNode>,
                                            min_top: &mut u32,
                                            ties: &mut u64| {
                    if ctx.has_saturated_top_k() || ctx.check_stop() {
                        return;
                    }
                    if !use_gate {
                        ensure_fine_sub(sweep_yaw, &mut fine_by_s[0], &mut sub_by_s[0], scratch_p, scratch_f);
                        promote_hit(tx, ty, tz, sweep_yaw, &fine_by_s[0], &sub_by_s[0], top_k, min_top, ties);
                        return;
                    }
                    let (btx, bty, btz) = (tx.saturating_mul(2), ty.saturating_mul(2), tz.saturating_mul(2));
                    let z0_ok = btz >= seed_ref.vmin[2] && btz <= seed_ref.vmax[2];
                    let z1_ok = (btz + 1) >= seed_ref.vmin[2] && (btz + 1) <= seed_ref.vmax[2];
                    if !z0_ok && !z1_ok {
                        return;
                    }
                    let mut xy_cols = [[0i32; 2]; 4];
                    let mut n_xy = 0usize;
                    for dx in 0..=1 {
                        let cx = btx + dx;
                        if cx < seed_ref.vmin[0] || cx > seed_ref.vmax[0] {
                            continue;
                        }
                        for ddy in 0..=1 {
                            let cy_t = bty + ddy;
                            if cy_t >= seed_ref.vmin[1] && cy_t <= seed_ref.vmax[1] {
                                xy_cols[n_xy] = [cx, cy_t];
                                n_xy += 1;
                            }
                        }
                    }
                    if n_xy == 0 {
                        return;
                    }
                    let seed_base_y = sweep_yaw * seed_ref.ang.num_div[2];
                    if seed_clouds.is_empty() {
                        for dy_s in 0..seed_ref.ang.num_div[2] {
                            seed_clouds.push(quantize_rotated_scan(
                                seed_l,
                                seed_ref.ang.angles(seed_ref.r, seed_ref.p, seed_base_y + dy_s),
                                seed_ref.res,
                                probe_ref,
                                probe_w_ref,
                                seed_ref.dense_w1.is_some(),
                                false,
                                scratch_p,
                                scratch_f,
                            ));
                        }
                    }
                    for (dy_s, scloud) in seed_clouds.iter().enumerate() {
                        if ctx.has_saturated_top_k() || ctx.check_stop() {
                            return;
                        }
                        let seed_yaw = seed_base_y + dy_s as u32;
                        let mut s_gate =
                            (*min_top).max(shared_fine_min.load(AtomicOrdering::Relaxed));
                        for &[cx, cy_t] in &xy_cols[..n_xy] {
                            if ctx.has_saturated_top_k() || ctx.is_stopped() {
                                return;
                            }
                            let (s0, s1) = if let (Some(sd), true, true) =
                                (seed_ref.dense_w1, z0_ok, z1_ok)
                            {
                                score_z_pair_dense_w1(sd, scloud, probe_weight, [cx, cy_t, btz], seed_ref.shift, s_gate)
                            } else {
                                let a = if z0_ok {
                                    score_weighted_voxels(seed_ref.grid, scloud, probe_weight, cx, cy_t, btz, seed_ref.shift, s_gate)
                                } else {
                                    0
                                };
                                let b = if z1_ok {
                                    score_weighted_voxels(seed_ref.grid, scloud, probe_weight, cx, cy_t, btz + 1, seed_ref.shift, s_gate)
                                } else {
                                    0
                                };
                                (a, b)
                            };
                            for (sc, cz) in [(s0, btz), (s1, btz + 1)] {
                                if sc >= s_gate {
                                    ensure_fine_sub(seed_yaw, &mut fine_by_s[dy_s], &mut sub_by_s[dy_s], scratch_p, scratch_f);
                                    promote_hit(cx, cy_t, cz, seed_yaw, &fine_by_s[dy_s], &sub_by_s[dy_s], top_k, min_top, ties);
                                    if ctx.has_saturated_top_k() || ctx.check_stop() {
                                        return;
                                    }
                                    s_gate = (*min_top).max(shared_fine_min.load(AtomicOrdering::Relaxed));
                                }
                            }
                        }
                    }
                };

                // Coprime-strided yaw order probes -pi..+pi uniformly from the start.
                let yaw_stride = {
                    let mut s = (((n_sweep_yaws as f64) * 0.618_033_988_75).round() as usize).max(1);
                    let gcd = |mut a: usize, mut b: usize| {
                        while b != 0 {
                            (a, b) = (b, a % b);
                        }
                        a
                    };
                    while gcd(s, n_sweep_yaws) != 1 {
                        s = ((s + 1) % n_sweep_yaws).max(1);
                    }
                    s
                };
                let mut seq = tid;
                while seq < n_sweep_yaws {
                    let yaw_u32 = ((seq * yaw_stride) % n_sweep_yaws) as u32;
                    if ctx.has_saturated_top_k() || ctx.check_stop() {
                        break;
                    }
                    let cloud = quantize_rotated_scan(
                        sweep_ref.level,
                        sweep_ref.ang.angles(sweep_ref.r, sweep_ref.p, yaw_u32),
                        sweep_ref.res,
                        probe_ref,
                        probe_w_ref,
                        sweep_ref.dense_w1.is_some(),
                        force_sweep_z_cols,
                        &mut scratch_packed,
                        &mut scratch_fallback,
                    );
                    seed_clouds.clear();
                    for v in &mut fine_clouds_by_s {
                        v.clear();
                    }
                    for v in &mut sub_clouds_by_s {
                        v.clear();
                    }

                    let use_all_z = sweep_ref.dense_w1.is_some()
                        && !cloud.z_cols.is_empty()
                        && n_tz_sweep <= 16;
                    for tx in sweep_ref.vmin[0]..=sweep_ref.vmax[0] {
                        if ctx.has_saturated_top_k() || ctx.check_stop() {
                            break;
                        }
                        let mut gate =
                            min_top_score.max(shared_fine_min.load(AtomicOrdering::Relaxed));
                        if use_all_z {
                            let d = sweep_ref.dense_w1.unwrap();
                            for ty in sweep_ref.vmin[1]..=sweep_ref.vmax[1] {
                                let mut hit_mask = score_z_cols_all_z_dense_w1(
                                    d,
                                    &cloud,
                                    probe_weight,
                                    tx,
                                    ty,
                                    sweep_ref.vmin[2],
                                    n_tz_sweep,
                                    sweep_ref.shift,
                                    gate,
                                    &mut z_scores,
                                );
                                while hit_mask != 0 {
                                    let k = hit_mask.trailing_zeros() as usize;
                                    hit_mask &= hit_mask - 1;
                                    if z_scores[k] < gate {
                                        continue;
                                    }
                                    handle_sweep_hit(
                                        tx, ty, sweep_ref.vmin[2] + k as i32, yaw_u32,
                                        &mut seed_clouds, &mut fine_clouds_by_s, &mut sub_clouds_by_s,
                                        &mut scratch_packed, &mut scratch_fallback,
                                        &mut top_k, &mut min_top_score, &mut tie_seen,
                                    );
                                    if ctx.has_saturated_top_k() || ctx.is_stopped() {
                                        break;
                                    }
                                    gate = min_top_score
                                        .max(shared_fine_min.load(AtomicOrdering::Relaxed));
                                }
                                if ctx.has_saturated_top_k() || ctx.is_stopped() {
                                    break;
                                }
                            }
                        } else {
                            for ty in sweep_ref.vmin[1]..=sweep_ref.vmax[1] {
                                if ctx.has_saturated_top_k() || ctx.is_stopped() {
                                    break;
                                }
                                let mut tz = sweep_ref.vmin[2];
                                if let Some(d) = sweep_ref.dense_w1 {
                                    while tz + 1 <= sweep_ref.vmax[2] {
                                        let (s0, s1) = score_z_pair_dense_w1(
                                            d, &cloud, probe_weight, [tx, ty, tz], sweep_ref.shift, gate,
                                        );
                                        for (sc, cz) in [(s0, tz), (s1, tz + 1)] {
                                            if sc >= gate {
                                                handle_sweep_hit(
                                                    tx, ty, cz, yaw_u32,
                                                    &mut seed_clouds, &mut fine_clouds_by_s, &mut sub_clouds_by_s,
                                                    &mut scratch_packed, &mut scratch_fallback,
                                                    &mut top_k, &mut min_top_score, &mut tie_seen,
                                                );
                                                if ctx.has_saturated_top_k() || ctx.is_stopped() {
                                                    break;
                                                }
                                                gate = min_top_score.max(shared_fine_min.load(AtomicOrdering::Relaxed));
                                            }
                                        }
                                        if ctx.has_saturated_top_k() || ctx.is_stopped() {
                                            break;
                                        }
                                        tz += 2;
                                    }
                                }
                                while tz <= sweep_ref.vmax[2]
                                    && !ctx.has_saturated_top_k()
                                    && !ctx.is_stopped()
                                {
                                    let score = score_weighted_voxels(
                                        sweep_ref.grid, &cloud, probe_weight, tx, ty, tz, sweep_ref.shift, gate,
                                    );
                                    if score >= gate {
                                        handle_sweep_hit(
                                            tx, ty, tz, yaw_u32,
                                            &mut seed_clouds, &mut fine_clouds_by_s, &mut sub_clouds_by_s,
                                            &mut scratch_packed, &mut scratch_fallback,
                                            &mut top_k, &mut min_top_score, &mut tie_seen,
                                        );
                                        gate = min_top_score
                                            .max(shared_fine_min.load(AtomicOrdering::Relaxed));
                                    }
                                    tz += 1;
                                }
                            }
                        }
                    }
                    seq += workers;
                }
                (best_hit, top_k)
            }));
        }
        handles
            .into_iter()
            .map(|h| h.join().unwrap_or((None, Vec::new())))
            .collect()
    });

    let mut best_hit: Option<IncumbentHit> = None;
    let mut update_best = |hit: IncumbentHit| {
        let hit_sc = hit.polished.map_or(hit.leaf.score, |p| p.2);
        let cur_sc = best_hit
            .as_ref()
            .map_or(0, |b| b.polished.map_or(b.leaf.score, |p| p.2));
        if best_hit.is_none() || hit_sc > cur_sc {
            best_hit = Some(hit);
        }
    };
    let mut raw_cands: Vec<SearchNode> = Vec::with_capacity(workers * 32);
    for (hit_opt, local_top) in worker_out {
        if let Some(hit) = hit_opt {
            update_best(hit);
        }
        raw_cands.extend(local_top);
    }
    if ctx.has_saturated_top_k() || raw_cands.is_empty() || ctx.check_stop() {
        return best_hit;
    }

    // Phase 2: spatially/angularly diversify top-32 `seed_l` parents so a single symmetric
    // peak cannot crowd out runner-up floors/corridors, then refine on FULL `src_pts`.
    raw_cands.sort_unstable_by(|a, b| b.cmp(a));
    let mut cands: Vec<SearchNode> = Vec::with_capacity(32);
    let mut cluster_counts: Vec<([f64; 3], f64, usize)> = Vec::new();
    for c in raw_cands {
        if cands.len() >= 32 {
            break;
        }
        let ct = [
            (c.tx as f64 + 0.5) * seed_ref.res,
            (c.ty as f64 + 0.5) * seed_ref.res,
            (c.tz as f64 + 0.5) * seed_ref.res,
        ];
        let cyaw = seed_ref.ang.min_rpy[2] + (c.yaw as f64 + 0.5) * seed_ref.ang.step[2];
        let mut assigned = false;
        let mut keep = true;
        for (rep_t, rep_yaw, cnt) in &mut cluster_counts {
            if poses_within_cluster(ct, cyaw, *rep_t, *rep_yaw) {
                assigned = true;
                if *cnt >= 4 {
                    keep = false;
                } else {
                    *cnt += 1;
                }
                break;
            }
        }
        if !assigned {
            cluster_counts.push((ct, cyaw, 1));
        }
        if keep {
            cands.push(c);
        }
    }
    if cands.is_empty() {
        return best_hit;
    }

    let refine_threads = num_threads.min(cands.len()).max(1);
    let chunk = cands.len().div_ceil(refine_threads);
    let refined: Vec<Option<IncumbentHit>> = thread::scope(|scope| {
        let handles: Vec<_> = cands
            .chunks(chunk)
            .map(|slice| {
                scope.spawn(move || {
                    let mut cache = RotationCache::new(shared_rot, ctx.src_pts.len());
                    let mut full_seeds = Vec::with_capacity(slice.len());
                    for &c in slice {
                        if ctx.check_stop() || ctx.has_saturated_top_k() {
                            return None;
                        }
                        let min_full = cache.local_top_k.incumbent_min_needed(ctx, c);
                        let cloud = cache.get_or_build(
                            seed_l,
                            (c.roll, c.pitch, c.yaw),
                            seed_ref.ang,
                            seed_ref.res,
                            ctx.src_pts,
                            ctx.src_weights,
                        );
                        let sc = score_weighted_voxels(
                            seed_ref.grid,
                            cloud,
                            ctx.total_weight,
                            c.tx,
                            c.ty,
                            c.tz,
                            seed_ref.shift,
                            min_full,
                        );
                        if sc >= min_full {
                            full_seeds.push(SearchNode { score: sc, ..c });
                        }
                    }
                    if full_seeds.is_empty() || ctx.check_stop() {
                        return None;
                    }
                    let mut local_best: Option<IncumbentHit> = None;
                    if let Some(leaf) = zero_tilt_bnb_from_seeds(
                        &full_seeds,
                        r_mid_ref,
                        p_mid_ref,
                        ctx,
                        &mut cache,
                        512,
                    ) {
                        polish_and_record(leaf, &mut local_best);
                    }
                    local_best
                })
            })
            .collect();
        handles.into_iter().map(|h| h.join().unwrap_or(None)).collect()
    });
    for hit in refined.into_iter().flatten() {
        update_best(hit);
    }
    best_hit
}

/// Exact admissible greedy plunge from a root candidate straight down to level 0
/// (picking only the top-scoring child at each level) to rapidly raise `prune_floor`
/// and prune flat-floor / multi-floor plateaus before full BnB expansion.
fn greedy_dive_root(
    mut node: SearchNode,
    ctx: &SearchContext<'_>,
    cache: &mut RotationCache<'_>,
) -> Option<SearchNode> {
    let mut best_leaf: Option<SearchNode> = None;
    let mut scratch = BinaryHeap::with_capacity(64);
    while node.level > 0 {
        if ctx.check_stop() || ctx.has_saturated_top_k() {
            return best_leaf;
        }
        if node.score < cache.local_top_k.node_min_needed(ctx, node) {
            return best_leaf;
        }
        scratch.clear();
        expand_node(node, ctx, cache, &mut scratch, 2048, &mut best_leaf);
        if ctx.has_saturated_top_k() {
            return best_leaf;
        }
        let Some(top) = scratch.pop() else {
            return best_leaf;
        };
        if top.level == 0 {
            ctx.record_leaf(top, None);
            if best_leaf.map_or(true, |b| top > b) {
                best_leaf = Some(top);
            }
            return best_leaf;
        }
        node = top;
    }
    best_leaf
}

struct SharedBnbPool {
    heap: Mutex<BinaryHeap<SearchNode>>,
    idle_workers: AtomicUsize,
    total_workers: usize,
}

impl SharedBnbPool {
    fn new(heap: BinaryHeap<SearchNode>, total_workers: usize) -> Self {
        Self {
            heap: Mutex::new(heap),
            idle_workers: AtomicUsize::new(0),
            total_workers,
        }
    }
}

fn run_bnb_worker(
    mut queue: BinaryHeap<SearchNode>,
    pool: Option<&SharedBnbPool>,
    ctx: &SearchContext<'_>,
    cache: &mut RotationCache<'_>,
    bnb_progress: Option<(&BnbProgress<'_>, usize)>,
) -> Option<SearchNode> {
    let mut local_best: Option<SearchNode> = None;
    let mut pops = 0u32;
    let worker_queue_cap = match pool {
        Some(p) => (MAX_BNB_QUEUE_SIZE / p.total_workers.max(1)).max(32_768),
        None => MAX_BNB_QUEUE_SIZE,
    };

    loop {
        if queue.is_empty() {
            let Some(pool) = pool else {
                break;
            };
            if ctx.has_saturated_top_k() || ctx.check_stop() {
                break;
            }
            let cur_floor = ctx.current_prune_floor();
            let mut stolen = 0usize;
            {
                let mut g = pool.heap.lock().unwrap();
                while stolen < 16 {
                    let Some(n) = g.pop() else { break; };
                    if n.score < cur_floor {
                        g.clear();
                        break;
                    }
                    push_bounded(&mut queue, n, worker_queue_cap);
                    stolen += 1;
                }
            }
            if stolen == 0 {
                let now_idle = pool.idle_workers.fetch_add(1, AtomicOrdering::AcqRel) + 1;
                if now_idle >= pool.total_workers {
                    break;
                }
                thread::yield_now();
                let still_empty = pool.heap.lock().unwrap().is_empty();
                if still_empty && pool.idle_workers.load(AtomicOrdering::Acquire) >= pool.total_workers {
                    break;
                }
                pool.idle_workers.fetch_sub(1, AtomicOrdering::AcqRel);
                continue;
            }
        }

        let Some(node) = queue.pop() else { continue; };
        pops = pops.wrapping_add(1);
        if ctx.has_saturated_top_k() || ctx.is_stopped() {
            break;
        }
        let cur_floor = ctx.current_prune_floor();
        if node.score < cur_floor {
            queue.clear();
            if pool.is_none() {
                break;
            }
            continue;
        }
        if node.score < cache.local_top_k.node_min_needed(ctx, node) {
            continue;
        }
        if (pops & 15) == 0 {
            if let Some((bp, worker_idx)) = bnb_progress {
                bp.update(worker_idx, node.score, ctx.shared_best.load(AtomicOrdering::Relaxed));
            }
            if ctx.check_stop() {
                break;
            }
        }
        if node.level == 0 {
            if !cache.local_top_k.leaf_is_dominated(ctx, node) {
                ctx.record_leaf(node, None);
            }
            if local_best.map_or(true, |b| node > b) {
                local_best = Some(node);
            }
            if ctx.has_saturated_top_k() {
                break;
            }
        } else {
            expand_node(node, ctx, cache, &mut queue, worker_queue_cap, &mut local_best);
            if ctx.has_saturated_top_k() {
                break;
            }
            // Donate surplus frontier nodes whenever sibling workers are waiting.
            if let Some(pool) = pool {
                if (pops & 3) == 0 && queue.len() >= 32 && pool.idle_workers.load(AtomicOrdering::Relaxed) > 0 {
                    let mut g = pool.heap.lock().unwrap();
                    let donate = (queue.len() / 2).min(64);
                    for _ in 0..donate {
                        if let Some(n) = queue.pop() {
                            push_bounded(&mut g, n, MAX_BNB_QUEUE_SIZE);
                        }
                    }
                }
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

#[inline]
fn clamp_t(t: [f64; 3], bounds: ([f64; 3], [f64; 3])) -> [f64; 3] {
    [
        t[0].clamp(bounds.0[0], bounds.1[0]),
        t[1].clamp(bounds.0[1], bounds.1[1]),
        t[2].clamp(bounds.0[2], bounds.1[2]),
    ]
}

#[inline]
fn in_t_bounds(t: [f64; 3], bounds: ([f64; 3], [f64; 3])) -> bool {
    t[0] >= bounds.0[0]
        && t[0] <= bounds.1[0]
        && t[1] >= bounds.0[1]
        && t[1] <= bounds.1[1]
        && t[2] >= bounds.0[2]
        && t[2] <= bounds.1[2]
}

#[inline]
fn polish_stopped(cancel: Option<&AtomicBool>, deadline: Option<Instant>) -> bool {
    if cancel.is_some_and(|c| c.load(AtomicOrdering::Acquire)) {
        return true;
    }
    if deadline.is_some_and(|dl| Instant::now() >= dl) {
        return true;
    }
    false
}

/// Local sub-voxel polish around a winning level-0 leaf using `V_0` (primary) and
/// undilated `raw_half` (tie-breaker). Never lowers `V_0` score, averages tied optima
/// to eliminate grid quantization bias, and polls `cancel`/`deadline`.
#[allow(clippy::too_many_arguments)]
fn polish_leaf_pose(
    pyramid: &PyramidData,
    src_pts: &[[f64; 3]],
    src_weights: &[u32],
    leaf: SearchNode,
    ang0: &LevelAngularInfo,
    t_bounds: ([f64; 3], [f64; 3]),
    cancel: Option<&AtomicBool>,
    deadline: Option<Instant>,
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

    // Suffix weight table enables exact early abort in `score_rot_t` without ever skipping ties.
    let mut rem_weights = vec![0u32; src_pts.len()];
    let mut acc_w = 0u32;
    for i in (0..src_pts.len()).rev() {
        rem_weights[i] = acc_w;
        acc_w += src_weights.get(i).copied().unwrap_or(1);
    }

    let score_rot_t = |rot_pts: &[[f64; 3]], t: [f64; 3], min_key: (u32, u32)| -> (u32, u32) {
        let mut s_v0 = 0u32;
        let mut s_raw = 0u32;
        let (min_v0, min_raw) = min_key;
        if let (VoxelGrid::Dense(dv0), VoxelGrid::Dense(draw)) = (v0, raw_half) {
            if dv0.words_per_z == 1 && draw.words_per_z == 1 {
                let (v_mx, v_my, v_mz) = (dv0.min_x, dv0.min_y, dv0.min_z);
                let (v_sx, v_sy, v_sz) = (dv0.sx, dv0.sy, dv0.sz);
                let v_bits = &dv0.bits;
                let (r_mx, r_my, r_mz) = (draw.min_x, draw.min_y, draw.min_z);
                let (r_sx, r_sy, r_sz) = (draw.sx, draw.sy, draw.sz);
                let r_bits = &draw.bits;
                for (idx, &rp) in rot_pts.iter().enumerate() {
                    let w = src_weights.get(idx).copied().unwrap_or(1);
                    let ix = fast_floor_i64((rp[0] + t[0]) * inv_half + 0.5);
                    let iy = fast_floor_i64((rp[1] + t[1]) * inv_half + 0.5);
                    let iz = fast_floor_i64((rp[2] + t[2]) * inv_half + 0.5);
                    let vx = (ix - v_mx) as u64;
                    let vy = (iy - v_my) as u64;
                    let vz = (iz - v_mz) as u64;
                    if vx < v_sx
                        && vy < v_sy
                        && vz < v_sz
                        && (((v_bits[(vx * v_sy + vy) as usize] >> vz) & 1) != 0)
                    {
                        s_v0 += w;
                        let rx = (ix - r_mx) as u64;
                        let ry = (iy - r_my) as u64;
                        let rz = (iz - r_mz) as u64;
                        if rx < r_sx
                            && ry < r_sy
                            && rz < r_sz
                            && (((r_bits[(rx * r_sy + ry) as usize] >> rz) & 1) != 0)
                        {
                            s_raw += w;
                        }
                    } else {
                        let rem = rem_weights[idx];
                        let max_v0 = s_v0 + rem;
                        if max_v0 < min_v0 || (max_v0 == min_v0 && s_raw + rem < min_raw) {
                            return (0, 0);
                        }
                    }
                }
                return (s_v0, s_raw);
            }
        }
        for (idx, &rp) in rot_pts.iter().enumerate() {
            let w = src_weights.get(idx).copied().unwrap_or(1);
            let ix = fast_floor_i64((rp[0] + t[0]) * inv_half + 0.5);
            let iy = fast_floor_i64((rp[1] + t[1]) * inv_half + 0.5);
            let iz = fast_floor_i64((rp[2] + t[2]) * inv_half + 0.5);
            if v0.contains(ix, iy, iz) {
                s_v0 += w;
                if raw_half.contains(ix, iy, iz) {
                    s_raw += w;
                }
            } else {
                let rem = rem_weights[idx];
                let max_v0 = s_v0 + rem;
                if max_v0 < min_v0 || (max_v0 == min_v0 && s_raw + rem < min_raw) {
                    return (0, 0);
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
    let start_t = clamp_t(base_t, t_bounds);
    let mut best_key = score_rot_t(&rot_pts, start_t, (0, 0));
    if polish_stopped(cancel, deadline) {
        return (start_t, best_rpy, best_key.0);
    }

    // Stage 1: 5x5x5 coarse translation sweep spanning +-0.70 * res_0 within search bounds.
    let stage1_step = 0.35 * res0;
    let mut best_cand_t = start_t;
    let mut tie_sum = start_t;
    let mut tie_count = 1u32;
    'stage1: for dx in -2..=2 {
        if polish_stopped(cancel, deadline) {
            return (best_cand_t, best_rpy, best_key.0);
        }
        for dy in -2..=2 {
            for dz in -2..=2 {
                if dx == 0 && dy == 0 && dz == 0 {
                    continue;
                }
                let cand = clamp_t(
                    [
                        base_t[0] + dx as f64 * stage1_step,
                        base_t[1] + dy as f64 * stage1_step,
                        base_t[2] + dz as f64 * stage1_step,
                    ],
                    t_bounds,
                );
                let sc = score_rot_t(&rot_pts, cand, best_key);
                match sc.cmp(&best_key) {
                    Ordering::Greater => {
                        best_key = sc;
                        best_cand_t = cand;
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
            if polish_stopped(cancel, deadline) {
                break 'stage1;
            }
        }
    }
    let stage1_t = clamp_t(
        [
            tie_sum[0] / tie_count as f64,
            tie_sum[1] / tie_count as f64,
            tie_sum[2] / tie_count as f64,
        ],
        t_bounds,
    );
    let stage1_sc = score_rot_t(&rot_pts, stage1_t, best_key);
    let mut best_t = if stage1_sc >= best_key {
        best_key = stage1_sc;
        stage1_t
    } else {
        best_cand_t
    };
    if polish_stopped(cancel, deadline) {
        return (best_t, best_rpy, best_key.0);
    }

    // Stage 2: zero-tilt snap (when 0 lies within one roll/pitch bin) and small yaw polish.
    let zero_tilt_near = (best_rpy[0] != 0.0 || best_rpy[1] != 0.0)
        && best_rpy[0].abs() <= ang0.step[0] + 1e-12
        && best_rpy[1].abs() <= ang0.step[1] + 1e-12;
    if zero_tilt_near {
        let cand_rpy = [0.0, 0.0, best_rpy[2]];
        let cand_pts = rotate_pts(cand_rpy);
        let sc = score_rot_t(&cand_pts, best_t, best_key);
        if sc > best_key {
            best_key = sc;
            best_rpy = cand_rpy;
            rot_pts = cand_pts;
        }
    }
    if ang0.step[2] > 1e-6 {
        let base_yaw = best_rpy[2];
        for &k in &[-0.5, -0.25, 0.25, 0.5] {
            if polish_stopped(cancel, deadline) {
                return (best_t, best_rpy, best_key.0);
            }
            let cand_rpy = [best_rpy[0], best_rpy[1], base_yaw + k * ang0.step[2]];
            let cand_pts = rotate_pts(cand_rpy);
            let sc = score_rot_t(&cand_pts, best_t, best_key);
            if sc > best_key {
                best_key = sc;
                best_rpy = cand_rpy;
                rot_pts = cand_pts;
            }
        }
        if zero_tilt_near
            && (best_rpy[0] != 0.0 || best_rpy[1] != 0.0)
            && best_rpy[2] != base_yaw
        {
            let cand_rpy = [0.0, 0.0, best_rpy[2]];
            let cand_pts = rotate_pts(cand_rpy);
            let sc = score_rot_t(&cand_pts, best_t, best_key);
            if sc > best_key {
                best_key = sc;
                best_rpy = cand_rpy;
                rot_pts = cand_pts;
            }
        }
    }

    // Stage 3: 3x3x3 fine translation sweep (+-0.15 * res_0), averaging exact ties.
    let stage3_step = 0.15 * res0;
    let center_t = clamp_t(best_t, t_bounds);
    let mut best_fine_t = center_t;
    let mut fine_sum = center_t;
    let mut fine_count = 1u32;
    for dx in -1..=1 {
        if polish_stopped(cancel, deadline) {
            return (best_fine_t, best_rpy, best_key.0);
        }
        for dy in -1..=1 {
            for dz in -1..=1 {
                if dx == 0 && dy == 0 && dz == 0 {
                    continue;
                }
                let cand = clamp_t(
                    [
                        center_t[0] + dx as f64 * stage3_step,
                        center_t[1] + dy as f64 * stage3_step,
                        center_t[2] + dz as f64 * stage3_step,
                    ],
                    t_bounds,
                );
                let sc = score_rot_t(&rot_pts, cand, best_key);
                match sc.cmp(&best_key) {
                    Ordering::Greater => {
                        best_key = sc;
                        best_fine_t = cand;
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
    let avg_fine = clamp_t(
        [
            fine_sum[0] / fine_count as f64,
            fine_sum[1] / fine_count as f64,
            fine_sum[2] / fine_count as f64,
        ],
        t_bounds,
    );
    let avg_sc = score_rot_t(&rot_pts, avg_fine, best_key);
    if avg_sc >= best_key {
        best_key = avg_sc;
        best_t = avg_fine;
    } else {
        best_t = best_fine_t;
    }

    (best_t, best_rpy, best_key.0)
}

// ============================================================================
// Public Bbs3dLocalizer API
// ============================================================================

/// Minimum level-0 resolution floor when running 4-DoF (`roll_pitch_margin == 0.0`)
/// over outdoor long-range scans (`source_max_range >= 15.0 m`), where residual IMU
/// tilt (~1-2 deg) shifts distant returns by `R * sin(tilt)` even inside a cropped
/// local tile where the `> 150 m` map-extent auto-scale does not fire.
fn tilt_aware_min_level_res(cfg: &Bbs3dConfig) -> f64 {
    if cfg.roll_pitch_margin == 0.0
        && cfg.source_max_range.is_finite()
        && cfg.source_max_range >= 15.0
    {
        let tilt_floor = (cfg.source_max_range * 1.0_f64.to_radians().sin()).clamp(0.30, 0.35);
        tilt_floor.max(cfg.min_level_res)
    } else {
        cfg.min_level_res
    }
}

fn effective_min_level_res(cfg: &Bbs3dConfig, map_min: [f64; 3], map_max: [f64; 3]) -> f64 {
    // Softly auto-scale finest pyramid resolution for large-scale (> 150 m) maps when
    // configured below 0.30 m, keeping small indoor maps untouched and cache headers stable.
    let max_extent = (map_max[0] - map_min[0])
        .max(map_max[1] - map_min[1])
        .max(map_max[2] - map_min[2]);
    let extent_res = if max_extent > 150.0 && cfg.min_level_res < 0.30 {
        let t = ((max_extent - 150.0) / 200.0).clamp(0.0, 1.0);
        (0.30 + 0.10 * t).max(cfg.min_level_res)
    } else {
        cfg.min_level_res
    };
    extent_res.max(tilt_aware_min_level_res(cfg))
}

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

    /// Return the active level-0 pyramid resolution in meters if a map is loaded.
    pub fn level0_resolution(&self) -> Option<f64> {
        self.pyramid.as_ref().and_then(|p| p.resolutions.first().copied())
    }

    /// Update configuration in place, preserving the built pyramid when only search-time
    /// parameters changed. Returns `true` iff pyramid-affecting fields (`min_level_res`,
    /// `max_level`, `trans_search_margin`, or tilt-aware resolution floor) changed and
    /// the map must be reloaded.
    pub fn update_config(&mut self, cfg: Bbs3dConfig) -> bool {
        let pyramid_changed =
            self.config.min_level_res.to_bits() != cfg.min_level_res.to_bits()
                || tilt_aware_min_level_res(&self.config).to_bits()
                    != tilt_aware_min_level_res(&cfg).to_bits()
                || self.config.max_level != cfg.max_level
                || self.config.trans_search_margin.to_bits() != cfg.trans_search_margin.to_bits();
        self.config = cfg;
        if pyramid_changed {
            self.pyramid = None;
        }
        pyramid_changed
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

    /// Return the current translation search range `(search_min, search_max)` if a map is loaded.
    pub fn trans_search_range(&self) -> Option<([f64; 3], [f64; 3])> {
        self.pyramid.as_ref().map(|p| (p.search_min, p.search_max))
    }

    /// Fast (< 1 ms) single-pose weighted occupancy score in `[0.0, 1.0]` against the
    /// pyramid level matching typical seed capture tolerance (~0.75 m), used to pre-screen
    /// `poses.txt` endpoints before triggering local chunk ICP rebuilds.
    pub fn score_pose(&self, scan_points: &[[f32; 3]], pose_col_major: &[f32; 16]) -> Option<f64> {
        let pyramid = self.pyramid.as_ref()?;
        if scan_points.is_empty() || !pose_col_major.iter().all(|v| v.is_finite()) {
            return None;
        }
        // Pick the finest dilated level >= 0.50 m (3x3x3 dilation covers +-0.50..0.75 m)
        // so valid seeds within +-0.75 m XY and +-15 deg yaw hit without 2 m ground bloat.
        let level = (1..pyramid.resolutions.len())
            .find(|&l| pyramid.resolutions[l] >= 0.50)
            .unwrap_or(pyramid.resolutions.len().saturating_sub(1));
        let res = pyramid.resolutions[level];
        let grid = &pyramid.levels[level];

        let max_range = if self.config.source_max_range.is_finite() && self.config.source_max_range > 0.0 {
            self.config.source_max_range.min(10.0)
        } else {
            10.0
        };
        let max_r2 = max_range * max_range;
        let voxel = self.config.source_voxel_size.clamp(0.35, 0.75);
        let inv_vox = 1.0 / voxel;
        let mut seen = FlatVoxelSet::with_capacity(512);
        let mut body_pts = Vec::with_capacity(512);
        let stride = (scan_points.len() / 4096).max(1);
        for p in scan_points.iter().step_by(stride) {
            let x = p[0] as f64;
            let y = p[1] as f64;
            let z = p[2] as f64;
            if !is_finite3([x, y, z]) || (x * x + y * y + z * z) > max_r2 {
                continue;
            }
            if seen.insert(
                fast_floor_i64(x * inv_vox),
                fast_floor_i64(y * inv_vox),
                fast_floor_i64(z * inv_vox),
            ) {
                body_pts.push([x, y, z]);
            }
        }
        if body_pts.len() > 512 {
            let mut sub = Vec::with_capacity(512);
            for k in 0..512 {
                sub.push(body_pts[(k * body_pts.len()) / 512]);
            }
            body_pts = sub;
        }
        if body_pts.len() < MIN_FILTERED_SCAN_POINTS {
            return None;
        }
        let r = [
            [pose_col_major[0] as f64, pose_col_major[4] as f64, pose_col_major[8] as f64],
            [pose_col_major[1] as f64, pose_col_major[5] as f64, pose_col_major[9] as f64],
            [pose_col_major[2] as f64, pose_col_major[6] as f64, pose_col_major[10] as f64],
        ];
        let t = [
            pose_col_major[12] as f64 - pyramid.origin_xyz[0],
            pose_col_major[13] as f64 - pyramid.origin_xyz[1],
            pose_col_major[14] as f64 - pyramid.origin_xyz[2],
        ];
        // Rotate into gravity-aligned map frame before estimating ground band weights.
        let mut rot_pts = Vec::with_capacity(body_pts.len());
        for &bp in &body_pts {
            rot_pts.push(mat3_vec(&r, bp));
        }
        let weights = compute_scan_point_weights(&rot_pts);
        let (inv_cell, bias) = if level == 0 {
            (2.0 / res, 0.5)
        } else {
            (1.0 / res, 0.0)
        };
        let mut matched_w = 0u64;
        let mut total_w = 0u64;
        for (rp, &w) in rot_pts.iter().zip(weights.iter()) {
            let w64 = w as u64;
            total_w += w64;
            let ix = fast_floor_i64((rp[0] + t[0]) * inv_cell + bias);
            let iy = fast_floor_i64((rp[1] + t[1]) * inv_cell + bias);
            let iz = fast_floor_i64((rp[2] + t[2]) * inv_cell + bias);
            if grid.contains(ix, iy, iz) {
                matched_w += w64;
            }
        }
        if total_w == 0 {
            return None;
        }
        Some((matched_w as f64) / (total_w as f64))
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
        let bbox_chunk = |chunk: &[T]| {
            let (mut lmin, mut lmax, mut cnt) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3], 0usize);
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
        };
        let (map_min, map_max, finite_count) = if points.len() >= 262_144 {
            let workers = thread::available_parallelism()
                .map(|n| n.get())
                .unwrap_or(2)
                .clamp(2, 6);
            let chunk_len = points.len().div_ceil(workers);
            thread::scope(|s| {
                let handles: Vec<_> = points
                    .chunks(chunk_len)
                    .map(|chunk| s.spawn(move || bbox_chunk(chunk)))
                    .collect();
                let (mut gmin, mut gmax, mut total) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3], 0usize);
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
            bbox_chunk(points)
        };
        if finite_count == 0 {
            return false;
        }

        let eff_min_res = effective_min_level_res(&self.config, map_min, map_max);

        let num_levels = self.config.max_level + 1;
        let mut resolutions = Vec::with_capacity(num_levels);
        let mut r = eff_min_res;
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
        let est_blocks = (finite_count / 32).clamp(256, 262_144);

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

        #[derive(Clone, Copy)]
        struct DenseSpec {
            min_x: i64,
            min_y: i64,
            min_z: i64,
            sx: u64,
            sy: u64,
            sz: u64,
            words_per_z: usize,
            total_words: usize,
        }
        let dense_spec = |mn: [i64; 3], mx: [i64; 3]| -> Option<DenseSpec> {
            if mn[0] > mx[0] || mn[1] > mx[1] || mn[2] > mx[2] {
                return None;
            }
            let sx = mx[0].checked_sub(mn[0])?.checked_add(1)?;
            let sy = mx[1].checked_sub(mn[1])?.checked_add(1)?;
            let sz = mx[2].checked_sub(mn[2])?.checked_add(1)?;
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
            Some(DenseSpec {
                min_x: mn[0],
                min_y: mn[1],
                min_z: mn[2],
                sx: sx as u64,
                sy: sy as u64,
                sz: sz as u64,
                words_per_z,
                total_words,
            })
        };

        let half_spec = dense_spec(half_min, half_max);
        let cur_spec = dense_spec(cur_min, cur_max);

        // Decouple `raw_half` from `raw_cur`: populate whichever fits Dense via lock-free
        // atomics and whichever overflows MAX_DENSE_WORDS via thread-local 8x8x8 TiledBitGrids
        // in one parallel pass over `points`.
        let (raw_half, mut raw_cur) = if points.len() >= 262_144 {
            let dh_atoms: Option<Vec<AtomicU64>> = half_spec
                .map(|sp| (0..sp.total_words).map(|_| AtomicU64::new(0)).collect());
            let dc_atoms: Option<Vec<AtomicU64>> = cur_spec
                .map(|sp| (0..sp.total_words).map(|_| AtomicU64::new(0)).collect());
            let dh_ref = dh_atoms.as_deref();
            let dc_ref = dc_atoms.as_deref();
            let workers = thread::available_parallelism()
                .map(|n| n.get())
                .unwrap_or(2)
                .clamp(2, 6);
            let chunk_len = points.len().div_ceil(workers);
            let per_worker_blocks = (est_blocks / workers).max(256);
            let tiled_parts: Vec<(Option<TiledBitGrid>, Option<TiledBitGrid>)> =
                thread::scope(|s| {
                    let handles: Vec<_> = points
                        .chunks(chunk_len)
                        .map(|chunk| {
                            s.spawn(move || {
                                let mut local_half = half_spec
                                    .is_none()
                                    .then(|| TiledBitGrid::with_capacity(per_worker_blocks));
                                let mut local_cur = cur_spec
                                    .is_none()
                                    .then(|| TiledBitGrid::with_capacity(per_worker_blocks));
                                for item in chunk {
                                    let p = extract_ref(item);
                                    if !is_finite3(p) {
                                        continue;
                                    }
                                    let sx = p[0] - origin_xyz[0];
                                    let sy = p[1] - origin_xyz[1];
                                    let sz = p[2] - origin_xyz[2];
                                    let hx = fast_floor_i64(sx * inv_half + 0.5);
                                    let hy = fast_floor_i64(sy * inv_half + 0.5);
                                    let hz = fast_floor_i64(sz * inv_half + 0.5);
                                    if let (Some(sp), Some(atoms)) = (half_spec, dh_ref) {
                                        let rx = (hx - sp.min_x) as u64;
                                        let ry = (hy - sp.min_y) as u64;
                                        let rz = (hz - sp.min_z) as u64;
                                        if rx < sp.sx && ry < sp.sy && rz < sp.sz {
                                            let idx = (rx * sp.sy + ry) as usize * sp.words_per_z
                                                + (rz as usize >> 6);
                                            let mask = 1u64 << (rz & 63);
                                            let atom = &atoms[idx];
                                            if (atom.load(AtomicOrdering::Relaxed) & mask) == 0 {
                                                atom.fetch_or(mask, AtomicOrdering::Relaxed);
                                            }
                                        }
                                    } else if let Some(ref mut th) = local_half {
                                        th.insert(hx, hy, hz);
                                    }
                                    let cx = fast_floor_i64(sx * inv_res0);
                                    let cy = fast_floor_i64(sy * inv_res0);
                                    let cz = fast_floor_i64(sz * inv_res0);
                                    if let (Some(sp), Some(atoms)) = (cur_spec, dc_ref) {
                                        let crx = (cx - sp.min_x) as u64;
                                        let cry = (cy - sp.min_y) as u64;
                                        let crz = (cz - sp.min_z) as u64;
                                        if crx < sp.sx && cry < sp.sy && crz < sp.sz {
                                            let idx = (crx * sp.sy + cry) as usize * sp.words_per_z
                                                + (crz as usize >> 6);
                                            let mask = 1u64 << (crz & 63);
                                            let atom = &atoms[idx];
                                            if (atom.load(AtomicOrdering::Relaxed) & mask) == 0 {
                                                atom.fetch_or(mask, AtomicOrdering::Relaxed);
                                            }
                                        }
                                    } else if let Some(ref mut tc) = local_cur {
                                        tc.insert(cx, cy, cz);
                                    }
                                }
                                (local_half, local_cur)
                            })
                        })
                        .collect();
                    handles.into_iter().map(|h| h.join().unwrap()).collect()
                });

            let mut half_merged = half_spec
                .is_none()
                .then(|| TiledBitGrid::with_capacity(est_blocks));
            let mut cur_merged = cur_spec
                .is_none()
                .then(|| TiledBitGrid::with_capacity(est_blocks));
            for (lh, lc) in tiled_parts {
                if let (Some(ref mut dst), Some(src)) = (&mut half_merged, lh) {
                    dst.merge_from(src);
                }
                if let (Some(ref mut dst), Some(src)) = (&mut cur_merged, lc) {
                    dst.merge_from(src);
                }
            }
            let raw_half = match (half_spec, dh_atoms) {
                (Some(sp), Some(atoms)) => VoxelGrid::Dense(DenseBitGrid {
                    min_x: sp.min_x,
                    min_y: sp.min_y,
                    min_z: sp.min_z,
                    sx: sp.sx,
                    sy: sp.sy,
                    sz: sp.sz,
                    words_per_z: sp.words_per_z,
                    bits: atoms.into_iter().map(AtomicU64::into_inner).collect(),
                }),
                _ => VoxelGrid::Tiled(half_merged.unwrap()),
            };
            let raw_cur = match (cur_spec, dc_atoms) {
                (Some(sp), Some(atoms)) => VoxelGrid::Dense(DenseBitGrid {
                    min_x: sp.min_x,
                    min_y: sp.min_y,
                    min_z: sp.min_z,
                    sx: sp.sx,
                    sy: sp.sy,
                    sz: sp.sz,
                    words_per_z: sp.words_per_z,
                    bits: atoms.into_iter().map(AtomicU64::into_inner).collect(),
                }),
                _ => VoxelGrid::Tiled(cur_merged.unwrap()),
            };
            (raw_half, raw_cur)
        } else {
            let mut raw_half = match half_spec {
                Some(sp) => VoxelGrid::Dense(DenseBitGrid {
                    min_x: sp.min_x,
                    min_y: sp.min_y,
                    min_z: sp.min_z,
                    sx: sp.sx,
                    sy: sp.sy,
                    sz: sp.sz,
                    words_per_z: sp.words_per_z,
                    bits: vec![0u64; sp.total_words],
                }),
                None => VoxelGrid::Tiled(TiledBitGrid::with_capacity(est_blocks)),
            };
            let mut raw_cur = match cur_spec {
                Some(sp) => VoxelGrid::Dense(DenseBitGrid {
                    min_x: sp.min_x,
                    min_y: sp.min_y,
                    min_z: sp.min_z,
                    sx: sp.sx,
                    sy: sp.sy,
                    sz: sp.sz,
                    words_per_z: sp.words_per_z,
                    bits: vec![0u64; sp.total_words],
                }),
                None => VoxelGrid::Tiled(TiledBitGrid::with_capacity(est_blocks)),
            };
            for item in points {
                let p = extract_ref(item);
                if !is_finite3(p) {
                    continue;
                }
                let sx = p[0] - origin_xyz[0];
                let sy = p[1] - origin_xyz[1];
                let sz = p[2] - origin_xyz[2];
                raw_half.insert(
                    fast_floor_i64(sx * inv_half + 0.5),
                    fast_floor_i64(sy * inv_half + 0.5),
                    fast_floor_i64(sz * inv_half + 0.5),
                );
                raw_cur.insert(
                    fast_floor_i64(sx * inv_res0),
                    fast_floor_i64(sy * inv_res0),
                    fast_floor_i64(sz * inv_res0),
                );
            }
            (raw_half, raw_cur)
        };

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

    /// Crop `points` to `center +- half_extents` and build a compact local-tile pyramid
    /// (~3-5 MB for default `+- [28, 28, 12] m`) without allocating a full-map pyramid.
    pub fn build_local_tile_pyramid<T: Sync>(
        &mut self,
        points: &[T],
        extract: impl Fn(&T) -> [f64; 3] + Sync,
        center: [f64; 3],
        half_extents: [f64; 3],
    ) -> bool {
        self.pyramid = None;
        if points.is_empty()
            || !is_finite3(center)
            || !is_finite3(half_extents)
            || half_extents[0] <= 0.0
            || half_extents[1] <= 0.0
            || half_extents[2] <= 0.0
        {
            return false;
        }
        let crop_min = [
            center[0] - half_extents[0],
            center[1] - half_extents[1],
            center[2] - half_extents[2],
        ];
        let crop_max = [
            center[0] + half_extents[0],
            center[1] + half_extents[1],
            center[2] + half_extents[2],
        ];
        let mut cropped = Vec::with_capacity(points.len().min(65_536));
        for item in points {
            let p = extract(item);
            if is_finite3(p)
                && p[0] >= crop_min[0]
                && p[0] <= crop_max[0]
                && p[1] >= crop_min[1]
                && p[1] <= crop_max[1]
                && p[2] >= crop_min[2]
                && p[2] <= crop_max[2]
            {
                cropped.push(p);
            }
        }
        if cropped.is_empty() {
            return false;
        }
        self.set_map(&cropped)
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
            VoxelGrid::Tiled(t) => {
                t.blocks.len() * (std::mem::size_of::<u64>() + std::mem::size_of::<[u64; 8]>())
                    + t.overflow.len()
                        * (std::mem::size_of::<[i64; 3]>() + std::mem::size_of::<[u64; 8]>())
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
        let seq = CACHE_TMP_SEQ.fetch_add(1, AtomicOrdering::Relaxed);
        let mut tmp_os = path.as_os_str().to_os_string();
        tmp_os.push(format!(".{}.{}.tmp", std::process::id(), seq));
        let tmp = std::path::PathBuf::from(tmp_os);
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
                    VoxelGrid::Tiled(t) => {
                        w.write_all(&[2u8]).map_err(io_err)?;
                        w.write_all(&(t.blocks.len() as u64).to_le_bytes()).map_err(io_err)?;
                        buf.clear();
                        for (&key, words) in &t.blocks {
                            buf.extend_from_slice(&key.to_le_bytes());
                            for &word in words {
                                buf.extend_from_slice(&word.to_le_bytes());
                            }
                            if buf.len() >= 64 * 1024 {
                                w.write_all(buf).map_err(io_err)?;
                                buf.clear();
                            }
                        }
                        if !buf.is_empty() {
                            w.write_all(buf).map_err(io_err)?;
                            buf.clear();
                        }
                        w.write_all(&(t.overflow.len() as u64).to_le_bytes()).map_err(io_err)?;
                        for (coord, words) in &t.overflow {
                            for &c in coord {
                                buf.extend_from_slice(&c.to_le_bytes());
                            }
                            for &word in words {
                                buf.extend_from_slice(&word.to_le_bytes());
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
                2 => {
                    let blk_len = usize::try_from(read_u64(r)?).ok()?;
                    let mut tiled = TiledBitGrid::with_capacity(blk_len.max(64));
                    let mut raw = vec![0u8; blk_len.min(1024) * 72];
                    let mut rem = blk_len;
                    while rem > 0 {
                        let n = rem.min(1024);
                        r.read_exact(&mut raw[..n * 72]).ok()?;
                        for rec in raw[..n * 72].chunks_exact(72) {
                            let key = u64::from_le_bytes(rec[0..8].try_into().ok()?);
                            if key == 0 {
                                return None;
                            }
                            let mut words = [0u64; 8];
                            for (wi, chunk) in rec[8..72].chunks_exact(8).enumerate() {
                                words[wi] = u64::from_le_bytes(chunk.try_into().ok()?);
                            }
                            tiled.blocks.insert(key, words);
                        }
                        rem -= n;
                    }
                    let ov_len = usize::try_from(read_u64(r)?).ok()?;
                    for _ in 0..ov_len {
                        let coord = [read_i64(r)?, read_i64(r)?, read_i64(r)?];
                        let mut words = [0u64; 8];
                        for slot in &mut words {
                            *slot = read_u64(r)?;
                        }
                        tiled.overflow.insert(coord, words);
                    }
                    Some(VoxelGrid::Tiled(tiled))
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
            let expected_eff = effective_min_level_res(&self.config, map_min, map_max);
            if (resolutions[0] - expected_eff).abs() > 1e-9 {
                return None;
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

        let src_weights = compute_scan_point_weights(&src_pts);
        let total_weight: u32 = src_weights.iter().copied().sum();
        if total_weight == 0 {
            return Bbs3dResult::failure("scan too small after BBS filtering", 0.0);
        }
        let clamped_thresh = self.config.score_threshold.clamp(0.0, 1.0);
        let threshold_count = ((total_weight as f64) * clamped_thresh)
            .ceil()
            .clamp(1.0, total_weight as f64) as u32;
        let ambiguity_margin = ((total_weight as u64) * 8 / 100).max(1) as u32;

        // `shared_best` tracks discrete level-0 peak score while `prune_floor` stays low
        // enough to retain up to `TOP_K_HYPOTHESES` separated runner-up candidates.
        let shared_best = AtomicU32::new(threshold_count.saturating_sub(1));
        let prune_floor = AtomicU32::new(threshold_count);
        let perfect_polished = AtomicBool::new(false);
        let top_k_saturated = AtomicBool::new(false);
        let top_k_count = AtomicUsize::new(0);
        let top_k = Mutex::new(TopKTracker::default());
        let timed_out = AtomicBool::new(false);
        let cancelled = AtomicBool::new(false);

        let ctx = SearchContext {
            pyramid,
            src_pts: &src_pts,
            src_weights: &src_weights,
            total_weight,
            threshold_count,
            ambiguity_margin,
            allow_bnb_margin: self.config.roll_pitch_margin <= 0.05,
            ang_info: &ang_info,
            valid_min: &valid_min,
            valid_max: &valid_max,
            shifted_min,
            shifted_max,
            deadline,
            cancel,
            shared_best: &shared_best,
            prune_floor: &prune_floor,
            perfect_polished: &perfect_polished,
            top_k_saturated: &top_k_saturated,
            top_k_count: &top_k_count,
            top_k: &top_k,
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
                        &src_weights,
                        top_use_z_cols,
                        false,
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
        let mut scored_roots = score_root_grid(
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
        trim_bounded_vec(&mut scored_roots, MAX_BNB_QUEUE_SIZE);
        let mut queue = BinaryHeap::from(scored_roots);
        let initial_upper = queue.peek().map_or(threshold_count, |n| n.score);
        let initial_gap = initial_upper
            .saturating_sub(threshold_count.saturating_sub(1))
            .max(1);
        let mut best_leaf: Option<SearchNode> = None;
        let shared_rot = SharedRotationCache::new(pyramid, &ang_info);
        let shared_rot_ref = &shared_rot;

        // On compact search windows (e.g. bounded local recovery), run a tight 4-DoF
        // zero-tilt BnB over upright roots first so an admissible level-0 incumbent is
        // secured in a few milliseconds even under heavy outlier ratios.
        if max_level > 0 && num_root_trans <= 64 && !queue.is_empty() && !ctx.check_stop() {
            let (r_mid, p_mid, _) = compute_zero_tilt_chain(&ang_info);
            let rm = r_mid[max_level];
            let pm = p_mid[max_level];
            let mut zt_roots: Vec<SearchNode> = queue
                .iter()
                .copied()
                .filter(|n| n.roll == rm && n.pitch == pm)
                .collect();
            if !zt_roots.is_empty() {
                zt_roots.sort_unstable_by(|a, b| b.cmp(a));
                zt_roots.truncate(64);
                let mut cache = RotationCache::new(shared_rot_ref, src_pts.len());
                if let Some(leaf) =
                    zero_tilt_bnb_from_seeds(&zt_roots, &r_mid, &p_mid, &ctx, &mut cache, 256)
                {
                    if best_leaf.map_or(true, |b| leaf > b) {
                        best_leaf = Some(leaf);
                    }
                }
            }
        }

        // Exact admissible zero-tilt coarse-to-fine incumbent discovery: sweeps the entire
        // map uniformly at an intermediate pyramid level without aborting on the first 100%
        // hit, populating `top_k` with separated hypotheses across floors/corridors.
        let mut full_4dof_swept = false;
        if max_level >= 2 && queue.len() >= 128 && !ctx.check_stop() && !ctx.has_saturated_top_k() {
            if let Some(hit) = find_zero_tilt_incumbent_with_cache(&ctx, num_threads, shared_rot_ref) {
                best_leaf = Some(hit.leaf);
            }
            full_4dof_swept = !ctx.is_stopped();
        }

        // Skip 6-DoF BnB once all Top-K separated slots hit 100%, or when a full gravity-leveled
        // 4-DoF sweep already achieved 100% and explored all separated 4-DoF peaks with margin.
        if ctx.has_saturated_top_k()
            || (full_4dof_swept
                && perfect_polished.load(AtomicOrdering::Acquire)
                && self.config.roll_pitch_margin <= 0.05)
        {
            queue.clear();
        }

        // Exact admissible greedy top-K plunge: descend the highest-scoring roots directly
        // to level 0 without removing them from `queue`, pruning plateaus before full BnB.
        // Skip redundant plunge when gravity-leveled 4-DoF sweep already secured an incumbent.
        let skip_greedy_dive =
            full_4dof_swept && best_leaf.is_some() && self.config.roll_pitch_margin <= 0.05;
        if max_level > 0
            && !skip_greedy_dive
            && queue.len() >= 16
            && !ctx.check_stop()
            && !ctx.has_saturated_top_k()
        {
            let dive_k = queue.len().min(32);
            let mut probe_roots = Vec::with_capacity(dive_k);
            for _ in 0..dive_k {
                if let Some(n) = queue.pop() {
                    probe_roots.push(n);
                }
            }
            for &n in &probe_roots {
                queue.push(n);
            }
            let dive_threads = num_threads.min(probe_roots.len()).max(1);
            let dive_results: Vec<Option<SearchNode>> = if dive_threads > 1 {
                let chunk = probe_roots.len().div_ceil(dive_threads);
                thread::scope(|scope| {
                    let handles: Vec<_> = probe_roots
                        .chunks(chunk)
                        .map(|slice| {
                            let ctx_ref = &ctx;
                            let scan_len = src_pts.len();
                            scope.spawn(move || {
                                let mut cache = RotationCache::new(shared_rot_ref, scan_len);
                                let mut best: Option<SearchNode> = None;
                                for &root in slice {
                                    if let Some(leaf) = greedy_dive_root(root, ctx_ref, &mut cache) {
                                        if best.map_or(true, |b| leaf > b) {
                                            best = Some(leaf);
                                        }
                                    }
                                }
                                best
                            })
                        })
                        .collect();
                    handles.into_iter().map(|h| h.join().unwrap_or(None)).collect()
                })
            } else {
                let mut cache = RotationCache::new(shared_rot_ref, src_pts.len());
                let mut best: Option<SearchNode> = None;
                for &root in &probe_roots {
                    if let Some(leaf) = greedy_dive_root(root, &ctx, &mut cache) {
                        if best.map_or(true, |b| leaf > b) {
                            best = Some(leaf);
                        }
                    }
                }
                vec![best]
            };
            for cand in dive_results.into_iter().flatten() {
                if best_leaf.map_or(true, |b| cand > b) {
                    best_leaf = Some(cand);
                }
            }
        }

        if !queue.is_empty() && !ctx.has_saturated_top_k() && !ctx.is_stopped() {
            if num_threads <= 1 {
                let mut cache = RotationCache::new(shared_rot_ref, src_pts.len());
                let worker_top = [AtomicU32::new(initial_upper)];
                let bnb_progress = progress.map(|p| BnbProgress {
                    progress: p,
                    worker_top: &worker_top,
                    initial_gap,
                    start,
                    timeout_ms: self.config.timeout_ms,
                });
                let bnb_best = run_bnb_worker(
                    queue,
                    None,
                    &ctx,
                    &mut cache,
                    bnb_progress.as_ref().map(|bp| (bp, 0)),
                );
                if let Some(cand) = bnb_best {
                    if best_leaf.map_or(true, |b| cand > b) {
                        best_leaf = Some(cand);
                    }
                }
            } else {
                // Warm up sequentially until the frontier has enough nodes for balanced worker spread.
                let target_frontier = num_threads * 16;
                let mut warmup_cache = RotationCache::new(shared_rot_ref, src_pts.len());
                while queue.len() < target_frontier {
                    let Some(node) = queue.pop() else {
                        break;
                    };
                    if ctx.has_saturated_top_k() || ctx.check_stop() {
                        break;
                    }
                    if node.score < ctx.current_prune_floor() {
                        queue.clear();
                        break;
                    }
                    if node.score < warmup_cache.local_top_k.node_min_needed(&ctx, node) {
                        continue;
                    }
                    if node.level == 0 {
                        ctx.record_leaf(node, None);
                        if best_leaf.map_or(true, |b| node > b) {
                            best_leaf = Some(node);
                        }
                        if ctx.has_saturated_top_k() {
                            queue.clear();
                            break;
                        }
                    } else {
                        expand_node(
                            node,
                            &ctx,
                            &mut warmup_cache,
                            &mut queue,
                            MAX_BNB_QUEUE_SIZE,
                            &mut best_leaf,
                        );
                        if ctx.has_saturated_top_k() {
                            queue.clear();
                            break;
                        }
                    }
                }

                if !queue.is_empty() && !ctx.check_stop() && !ctx.has_saturated_top_k() {
                    let active_workers = num_threads.min(queue.len());
                    let mut worker_queues: Vec<BinaryHeap<SearchNode>> =
                        (0..active_workers).map(|_| BinaryHeap::new()).collect();
                    // Seed each worker with a balanced initial slice and place remaining roots in the
                    // shared work-stealing pool so idle threads help finish hot subtrees.
                    let seed_total = (active_workers * 16).min(queue.len());
                    for idx in 0..seed_total {
                        if let Some(node) = queue.pop() {
                            worker_queues[idx % active_workers].push(node);
                        }
                    }
                    let pool = SharedBnbPool::new(queue, active_workers);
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
                                let pool_ref = &pool;
                                let bp_ref = bnb_progress.as_ref();
                                let scan_len = src_pts.len();
                                let reused_cache = if worker_idx == 0 {
                                    warmup_cache_opt.take()
                                } else {
                                    None
                                };
                                scope.spawn(move || {
                                    let mut cache = reused_cache
                                        .unwrap_or_else(|| RotationCache::new(shared_rot_ref, scan_len));
                                    run_bnb_worker(
                                        wq,
                                        Some(pool_ref),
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
        }

        let elapsed_ms = start.elapsed().as_secs_f64() * 1e3;
        if cancelled.load(AtomicOrdering::Acquire) {
            return Bbs3dResult::cancelled_result(elapsed_ms);
        }

        let mut raw_entries = top_k.lock().unwrap().entries.clone();
        if raw_entries.is_empty() {
            if let Some(leaf) = best_leaf {
                let rpy = ang_info[0].angles(leaf.roll, leaf.pitch, leaf.yaw);
                let res0 = pyramid.resolutions[0];
                raw_entries.push(TopKEntry {
                    leaf,
                    t_shifted: [
                        (leaf.tx as f64 + 0.5) * res0,
                        (leaf.ty as f64 + 0.5) * res0,
                        (leaf.tz as f64 + 0.5) * res0,
                    ],
                    yaw: rpy[2],
                    score: leaf.score,
                    polished: None,
                });
            }
        }
        if raw_entries.is_empty() {
            if timed_out.load(AtomicOrdering::Acquire) {
                return Bbs3dResult::timed_out_result(elapsed_ms);
            }
            return Bbs3dResult::failure("bbs3d_no_match", elapsed_ms);
        }

        bump_progress(progress, 940);
        let t_bounds = (shifted_min, shifted_max);
        let mut polished_cands: Vec<(SearchNode, [f64; 3], [f64; 3], u32)> =
            Vec::with_capacity(raw_entries.len());
        for entry in raw_entries {
            if cancel.is_some_and(|c| c.load(AtomicOrdering::Acquire)) {
                return Bbs3dResult::cancelled_result(start.elapsed().as_secs_f64() * 1e3);
            }
            let (pt, prpy, psc) = match entry.polished {
                Some(pol) => pol,
                None => polish_leaf_pose(
                    pyramid,
                    &src_pts,
                    &src_weights,
                    entry.leaf,
                    &ang_info[0],
                    t_bounds,
                    cancel,
                    None,
                ),
            };
            polished_cands.push((entry.leaf, pt, prpy, psc));
        }
        if cancel.is_some_and(|c| c.load(AtomicOrdering::Acquire)) {
            return Bbs3dResult::cancelled_result(start.elapsed().as_secs_f64() * 1e3);
        }
        polished_cands.sort_unstable_by(|a, b| (b.3, b.0).cmp(&(a.3, a.0)));

        // Deduplicate polished candidates that converged into the same spatial/angular cluster.
        let mut unique: Vec<(SearchNode, [f64; 3], [f64; 3], u32)> =
            Vec::with_capacity(TOP_K_HYPOTHESES);
        for cand in polished_cands {
            if unique
                .iter()
                .all(|u| !poses_within_cluster(cand.1, cand.2[2], u.1, u.2[2]))
            {
                unique.push(cand);
                if unique.len() >= TOP_K_HYPOTHESES {
                    break;
                }
            }
        }

        let build_mat4 = |t_shifted: [f64; 3], rpy: [f64; 3]| -> [[f64; 4]; 4] {
            let t_map = [
                pyramid.origin_xyz[0] + t_shifted[0],
                pyramid.origin_xyz[1] + t_shifted[1],
                pyramid.origin_xyz[2] + t_shifted[2],
            ];
            let r_map_level = rpy_to_rot(rpy[0], rpy[1], rpy[2]);
            let r_map_body = mat3_mul(&r_map_level, &body_to_level);
            [
                [r_map_body[0][0], r_map_body[0][1], r_map_body[0][2], t_map[0]],
                [r_map_body[1][0], r_map_body[1][1], r_map_body[1][2], t_map[1]],
                [r_map_body[2][0], r_map_body[2][1], r_map_body[2][2], t_map[2]],
                [0.0, 0.0, 0.0, 1.0],
            ]
        };

        bump_progress(progress, 1000);
        let (_, best_t_shifted, best_rpy, final_score) = unique[0];
        let pose = build_mat4(best_t_shifted, best_rpy);
        let runner_ups: Vec<Bbs3dCandidate> = unique[1..]
            .iter()
            .filter(|c| c.3 >= threshold_count)
            .map(|&(_, t_s, rpy, sc)| Bbs3dCandidate {
                pose: build_mat4(t_s, rpy),
                score_percentage: (sc as f64 / total_weight as f64).min(1.0),
            })
            .collect();

        let was_timed_out = timed_out.load(AtomicOrdering::Acquire);
        Bbs3dResult {
            success: true,
            timed_out: was_timed_out,
            cancelled: false,
            pose,
            score_percentage: (final_score as f64 / total_weight as f64).min(1.0),
            elapsed_ms: start.elapsed().as_secs_f64() * 1e3,
            message: if was_timed_out {
                "bbs3d_timeout_best_effort".to_string()
            } else {
                "ok".to_string()
            },
            runner_ups,
        }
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
            let min_needed = ctx.current_prune_floor();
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

    // Continuous polished score (< total_weight) must never inflate discrete shared_best
    // or prune a higher-scoring tilted pose during 6-DoF BnB.
    #[test]
    fn incumbent_keeps_discrete_bound() {
        let mut map = build_asymmetric_indoor_map(0.25);
        // Add a second partial room shifted in X where a zero-tilt pose matches ~85% discrete
        // and polishes higher (~90%, <100%), while the true tilted pose in the main room hits ~100%.
        let offset = [24.0, 0.0, 0.0];
        let base_len = map.len();
        for i in 0..base_len {
            let p = map[i];
            if p[0] < 13.0 {
                map.push([p[0] + offset[0] + 0.35, p[1] + offset[1], p[2] + offset[2]]);
            }
        }

        let cfg = Bbs3dConfig {
            min_level_res: 1.0,
            max_level: 3,
            trans_search_margin: 1.0,
            roll_pitch_margin: 0.14,
            yaw_search_min: -PI,
            yaw_search_max: PI,
            score_threshold: 0.70,
            source_voxel_size: 0.5,
            source_max_range: 14.0,
            timeout_ms: 15_000,
            num_threads: 2,
        };
        let mut loc = Bbs3dLocalizer::new(cfg.clone());
        assert!(loc.set_map(&map));
        let pyr = loc.pyramid.as_ref().unwrap();

        // Direct unit check on `find_zero_tilt_incumbent`: scan shifted +0.35m with 10% outliers
        // so polish strictly beats discrete `leaf.score` while staying < `total_weight`.
        let t_sub = [6.85, 5.15, 0.85];
        let mut scan_sub = sample_body_scan(&map[..base_len], &identity_rot(), t_sub, 12.0, 3, 0.0, 41);
        let scan_len = scan_sub.len();
        let outlier_n = (scan_len / 8).max(4);
        for k in 0..outlier_n {
            scan_sub[(k * 7) % scan_len] = [0.0, 0.0, 9.5 + (k as f64) * 0.6];
        }
        let src_pts = filter_and_level_scan(&scan_sub, &cfg, &identity_rot());
        let src_weights = vec![1u32; src_pts.len()];
        let total_weight = src_pts.len() as u32;
        let max_r = src_pts
            .iter()
            .map(|p| (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt())
            .fold(0.0_f64, f64::max);
        let ang_info = compute_angular_info(
            &pyr.resolutions,
            max_r,
            cfg.roll_pitch_margin,
            cfg.yaw_search_min,
            cfg.yaw_search_max,
        );
        let shifted_min = [
            pyr.search_min[0] - pyr.origin_xyz[0],
            pyr.search_min[1] - pyr.origin_xyz[1],
            pyr.search_min[2] - pyr.origin_xyz[2],
        ];
        let shifted_max = [
            pyr.search_max[0] - pyr.origin_xyz[0],
            pyr.search_max[1] - pyr.origin_xyz[1],
            pyr.search_max[2] - pyr.origin_xyz[2],
        ];
        let valid_min: Vec<[i32; 3]> = pyr
            .resolutions
            .iter()
            .map(|&r| [
                (shifted_min[0] / r).floor() as i32,
                (shifted_min[1] / r).floor() as i32,
                (shifted_min[2] / r).floor() as i32,
            ])
            .collect();
        let valid_max: Vec<[i32; 3]> = pyr
            .resolutions
            .iter()
            .map(|&r| [
                (shifted_max[0] / r).floor() as i32,
                (shifted_max[1] / r).floor() as i32,
                (shifted_max[2] / r).floor() as i32,
            ])
            .collect();
        let thresh = ((total_weight as f64) * 0.60).ceil() as u32;
        let shared_best = AtomicU32::new(thresh.saturating_sub(1));
        let prune_floor = AtomicU32::new(thresh);
        let perfect_polished = AtomicBool::new(false);
        let top_k_saturated = AtomicBool::new(false);
        let top_k_count = AtomicUsize::new(0);
        let top_k = Mutex::new(TopKTracker::default());
        let timed_out = AtomicBool::new(false);
        let cancelled = AtomicBool::new(false);
        let ctx = SearchContext {
            pyramid: pyr,
            src_pts: &src_pts,
            src_weights: &src_weights,
            total_weight,
            threshold_count: thresh,
            ambiguity_margin: ((total_weight as u64) * 8 / 100).max(1) as u32,
            allow_bnb_margin: false,
            ang_info: &ang_info,
            valid_min: &valid_min,
            valid_max: &valid_max,
            shifted_min,
            shifted_max,
            deadline: None,
            cancel: None,
            shared_best: &shared_best,
            prune_floor: &prune_floor,
            perfect_polished: &perfect_polished,
            top_k_saturated: &top_k_saturated,
            top_k_count: &top_k_count,
            top_k: &top_k,
            timed_out: &timed_out,
            cancelled: &cancelled,
        };
        let hit = find_zero_tilt_incumbent(&ctx, 2).expect("expected zero-tilt incumbent");
        let pol = hit.polished.expect("expected polished hit");
        assert!(pol.2 < total_weight, "outliers must keep pol.2 < total_weight");
        assert!(
            pol.2 > hit.leaf.score,
            "test setup requires polish ({}) to strictly beat discrete leaf ({})",
            pol.2,
            hit.leaf.score
        );
        assert!(!perfect_polished.load(AtomicOrdering::Acquire));
        assert!(
            shared_best.load(AtomicOrdering::Acquire) < pol.2,
            "shared_best ({}) was inflated by polished score ({}) above discrete leaf ({})",
            shared_best.load(AtomicOrdering::Acquire),
            pol.2,
            hit.leaf.score
        );

        // End-to-end check: true pose has roll=0.11 rad, pitch=-0.09 rad inside roll_pitch_margin.
        let t_tilted = [7.35, 5.62, 0.90];
        let r_tilted = rpy_to_rot(0.11, -0.09, 0.84);
        let tilted_scan = sample_body_scan(&map[..base_len], &r_tilted, t_tilted, 14.0, 3, 0.0, 73);
        let res = loc.localize(&tilted_scan, identity_rot(), None);
        assert!(res.success && !res.timed_out, "tilted localize failed: {res:?}");
        let (t_est, _) = res.pose_to_xyz_quat();
        let err = ((t_est[0] - t_tilted[0]).powi(2)
            + (t_est[1] - t_tilted[1]).powi(2)
            + (t_est[2] - t_tilted[2]).powi(2))
        .sqrt();
        assert!(err < cfg.min_level_res, "tilted pose pruned or lost: est={t_est:?} true={t_tilted:?}");
    }

    // Non-convex tied optima in polish Stage 1 & Stage 3 must fall back to a candidate
    // that actually achieved `best_key`, never stale `base_t` / `center_t`.
    #[test]
    fn polish_nonconvex_tie_fallback() {
        let cfg = Bbs3dConfig {
            min_level_res: 1.0,
            max_level: 1,
            trans_search_margin: 4.0,
            roll_pitch_margin: 0.0,
            yaw_search_min: 0.0,
            yaw_search_max: 0.0,
            ..Bbs3dConfig::default()
        };
        let mut loc = Bbs3dLocalizer::new(cfg);
        // Place two symmetric walls in shifted X so at base_t = (0.5, 0.5, 0.5),
        // dx = -2/-1 (ix=0) and dx = +1/+2 (ix=2) both hit V_0 while midpoint x = 0.5 (ix=1) misses!
        let mut map = Vec::new();
        for k in 0..24 {
            let y = (k as f64) * 0.5;
            map.push([-0.5, y, 0.5]);
            map.push([1.5, y, 0.5]);
        }
        assert!(loc.set_map(&map));
        let pyr = loc.pyramid.as_ref().unwrap();
        let ox = pyr.origin_xyz[0];
        let oy = pyr.origin_xyz[1];
        let oz = pyr.origin_xyz[2];
        // Build scan points aligned with map Y/Z and X such that shifted `base_t` lands at x=0.5.
        let src_pts: Vec<[f64; 3]> = (0..24)
            .map(|k| [-ox, (k as f64) * 0.5 - oy - 0.5, 0.5 - oz - 0.5])
            .collect();
        let ang0 = LevelAngularInfo {
            num_div: [1, 1, 1],
            step: [0.0, 0.0, 0.0],
            min_rpy: [0.0, 0.0, 0.0],
        };
        let leaf = SearchNode {
            score: 0,
            level: 0,
            tx: 0,
            ty: 0,
            tz: 0,
            roll: 0,
            pitch: 0,
            yaw: 0,
        };
        let bounds = ([-10.0; 3], [10.0; 3]);
        let unit_w = vec![1u32; src_pts.len()];
        let (pol_t, pol_rpy, pol_score) =
            polish_leaf_pose(pyr, &src_pts, &unit_w, leaf, &ang0, bounds, None, None);
        assert_eq!(pol_score, src_pts.len() as u32);
        // Independently re-score V_0 at returned `(pol_t, pol_rpy)`: must equal `pol_score` (no phantom!).
        let inv_half = 2.0 / pyr.resolutions[0];
        let rot = rpy_to_rot(pol_rpy[0], pol_rpy[1], pol_rpy[2]);
        let mut verified = 0u32;
        for &p in &src_pts {
            let rp = mat3_vec(&rot, p);
            let ix = fast_floor_i64((rp[0] + pol_t[0]) * inv_half + 0.5);
            let iy = fast_floor_i64((rp[1] + pol_t[1]) * inv_half + 0.5);
            let iz = fast_floor_i64((rp[2] + pol_t[2]) * inv_half + 0.5);
            if pyr.levels[0].contains(ix, iy, iz) {
                verified += 1;
            }
        }
        assert_eq!(
            verified, pol_score,
            "polish returned phantom score {pol_score} at {pol_t:?} (actual V_0={verified})"
        );

        // Stage 3 non-convex tie: Stage 1 stays at center_t=0.50 (20 anchor pts drop V_0 at +-0.35),
        // while Stage 3 +-0.15 ties at a higher raw_half score whose midpoint 0.50 drops raw_half.
        let mut map3 = Vec::new();
        for k in 0..10 {
            let y = (k as f64) * 1.0;
            map3.push([-0.5, y, 0.5]); // ix=-1 -> V_0={-2,-1,0}
            map3.push([1.5, y + 20.0, 0.5]); // ix=3 -> V_0={2,3,4}
        }
        map3.push([0.0, 40.0, 0.5]); // raw_half ix=0
        map3.push([1.0, 50.0, 0.5]); // raw_half ix=2
        let mut loc3 = Bbs3dLocalizer::new(Bbs3dConfig {
            min_level_res: 1.0,
            max_level: 1,
            trans_search_margin: 4.0,
            roll_pitch_margin: 0.0,
            yaw_search_min: 0.0,
            yaw_search_max: 0.0,
            ..Bbs3dConfig::default()
        });
        assert!(loc3.set_map(&map3));
        let pyr3 = loc3.pyramid.as_ref().unwrap();
        let o3 = pyr3.origin_xyz;
        let mut src3 = Vec::new();
        for k in 0..10 {
            let y = (k as f64) * 1.0;
            src3.push([-0.45 - o3[0], y - o3[1] - 0.5, 0.5 - o3[2] - 0.5]);
            src3.push([0.45 - o3[0], y + 20.0 - o3[1] - 0.5, 0.5 - o3[2] - 0.5]);
        }
        src3.push([-0.20 - o3[0], 40.0 - o3[1] - 0.5, 0.5 - o3[2] - 0.5]);
        src3.push([0.20 - o3[0], 50.0 - o3[1] - 0.5, 0.5 - o3[2] - 0.5]);
        let unit_w3 = vec![1u32; src3.len()];
        let (pol3_t, pol3_rpy, pol3_sc) =
            polish_leaf_pose(pyr3, &src3, &unit_w3, leaf, &ang0, bounds, None, None);
        assert_eq!(pol3_sc, src3.len() as u32);
        let rot3 = rpy_to_rot(pol3_rpy[0], pol3_rpy[1], pol3_rpy[2]);
        let mut raw3 = 0u32;
        for &p in &src3 {
            let rp = mat3_vec(&rot3, p);
            let ix = fast_floor_i64((rp[0] + pol3_t[0]) * inv_half + 0.5);
            let iy = fast_floor_i64((rp[1] + pol3_t[1]) * inv_half + 0.5);
            let iz = fast_floor_i64((rp[2] + pol3_t[2]) * inv_half + 0.5);
            if pyr3.raw_half.contains(ix, iy, iz) {
                raw3 += 1;
            }
        }
        assert!(
            raw3 >= 1,
            "stage 3 fell back to midpoint {pol3_t:?} (raw_half={raw3}) instead of tied optimum"
        );
    }

    // Timeout with an above-threshold incumbent must honestly report timed_out=true.
    #[test]
    fn timeout_reports_best_effort() {
        let map = build_asymmetric_indoor_map(0.25);
        let t_true = [6.4, 4.3, 0.8];
        let r_true = rpy_to_rot(0.0, 0.0, 1.1);
        let mut scan = sample_body_scan(&map, &r_true, t_true, 10.0, 6, 0.0, 314);
        // Inject outliers inside source_max_range (above the 3.6m room ceiling) so
        // incumbent stays < 100% (no early-stop) while beating score_threshold.
        for i in (0..scan.len()).step_by(5) {
            let k = (i / 5) as f64;
            scan[i] = [(k % 5.0) - 2.0, ((k / 5.0).floor() % 5.0) - 2.0, 6.2 + (k % 3.0) * 0.9];
        }
        let cfg = Bbs3dConfig {
            min_level_res: 0.10,
            max_level: 4,
            trans_search_margin: 0.5,
            roll_pitch_margin: 0.30,
            yaw_search_min: 0.9,
            yaw_search_max: 1.3,
            score_threshold: 0.55,
            source_voxel_size: 0.9,
            source_max_range: 10.0,
            timeout_ms: 120,
            num_threads: 1,
        };
        let mut loc = Bbs3dLocalizer::new(cfg.clone());
        assert!(loc.set_map(&map));
        assert!(loc.set_trans_search_range([5.6, 3.6, 0.2], [7.2, 5.2, 1.6]));
        let res = loc.localize(&scan, identity_rot(), None);
        assert!(res.timed_out, "expected timed_out=true, got {res:?}");
        assert!(!res.cancelled);
        assert!(res.success, "expected best-effort incumbent before timeout, got {res:?}");
        assert_eq!(res.message, "bbs3d_timeout_best_effort");
        assert!(res.score_percentage >= cfg.score_threshold);
    }

    // Forced ZColumn all-Z sweep and wall-first WeightedVoxel ordering must match exact scores.
    #[test]
    fn all_z_sweep_exact() {
        let mut raw = DenseBitGrid::try_new(-8, 12, -8, 12, -4, 12).expect("dense fits");
        for x in -4..=6 {
            for y in -4..=6 {
                raw.insert(x, y, 0);
            }
        }
        for z in 0..=4 {
            for y in -2..=4 {
                raw.insert(3, y, z);
            }
        }
        let dil = raw.dilate_3x3x3().expect("dilated dense fits");
        assert_eq!(dil.words_per_z, 1);
        let grid = VoxelGrid::Dense(dil.clone());

        // 18 flat-floor points + 6 co-located wall points (w=6: fits force_z_cols<=8,
        // overflows default<=4) + 8 spread wall points.
        let mut pts = Vec::new();
        for ix in 0..6 {
            for iy in 0..3 {
                pts.push([ix as f64 - 2.0, iy as f64 - 1.0, 0.0]);
            }
        }
        for _ in 0..6 {
            pts.push([3.0, 1.0, 2.0]);
        }
        for k in 0..8 {
            pts.push([3.0, (k % 4) as f64 - 1.0, 1.0 + (k / 4) as f64 * 2.0]);
        }

        let mut sp = Vec::new();
        let mut sf = Vec::new();
        let unit_w = vec![1u32; pts.len()];
        let z_cloud =
            quantize_rotated_scan(2, [0.0; 3], 1.0, &pts, &unit_w, true, true, &mut sp, &mut sf);
        assert!(!z_cloud.z_cols.is_empty(), "force_z_cols should emit ZColumns for w<=8");
        assert_eq!(
            z_cloud.z_cols.iter().map(|c| c.total_weight()).sum::<u32>(),
            pts.len() as u32
        );

        let v_cloud =
            quantize_rotated_scan(2, [0.0; 3], 1.0, &pts, &unit_w, true, false, &mut sp, &mut sf);
        assert!(v_cloud.z_cols.is_empty(), "w=6 must fall back to WeightedVoxel without force");
        assert_eq!(
            v_cloud.voxels.iter().map(|v| v.weight).sum::<u32>(),
            pts.len() as u32
        );
        // Wall-first ordering places non-floor voxels (z != 0) strictly ahead of floor voxels (z == 0).
        let first_floor = v_cloud
            .voxels
            .iter()
            .position(|v| v.z == 0)
            .expect("floor voxels present");
        assert!(first_floor > 0);
        assert!(v_cloud.voxels[..first_floor].iter().all(|v| v.z != 0));
        assert!(v_cloud.voxels[first_floor..].iter().all(|v| v.z == 0));

        // Even with force_z_cols=true, w=9 (>8 layers) must fall back cleanly to WeightedVoxel.
        let mut ov_pts = pts.clone();
        for _ in 0..3 {
            ov_pts.push([3.0, 1.0, 2.0]);
        }
        let ov_w = vec![1u32; ov_pts.len()];
        let ov_cloud =
            quantize_rotated_scan(2, [0.0; 3], 1.0, &ov_pts, &ov_w, true, true, &mut sp, &mut sf);
        assert!(ov_cloud.z_cols.is_empty());
        assert_eq!(
            ov_cloud.voxels.iter().map(|v| v.weight).sum::<u32>(),
            ov_pts.len() as u32
        );

        let total = pts.len() as u32;
        for min_needed in [1u32, total / 2, total - 2] {
            for tx in -3..=3 {
                for ty in -3..=3 {
                    let mut out = [0u32; 16];
                    let mask = score_z_cols_all_z_dense_w1(
                        &dil, &z_cloud, total, tx, ty, -4, 10, 1, min_needed, &mut out,
                    );
                    for k in 0..10 {
                        let tz = -4 + k as i32;
                        let ref_sc = score_weighted_voxels(
                            &grid, &v_cloud, total, tx, ty, tz, 1, min_needed,
                        );
                        let bit_set = ((mask >> k) & 1) != 0;
                        assert_eq!(
                            bit_set,
                            ref_sc >= min_needed,
                            "mask mismatch at ({tx},{ty},{tz}) min={min_needed}"
                        );
                        if bit_set {
                            assert_eq!(out[k], ref_sc);
                        }
                    }
                }
            }
        }
    }

    // Coarse gate (sweep_l = seed_l + 1, including level-4 gate + sub_l verification)
    // must recover the true pose while preserving discrete shared_best admissibility.
    #[test]
    fn coarse_gate_incumbent() {
        let map = build_asymmetric_indoor_map(0.20);
        let cfg = Bbs3dConfig::indoor_field();
        let mut loc = Bbs3dLocalizer::new(cfg.clone());
        assert!(loc.set_map(&map));
        // Wide search range pushes seed_l=3 (1.6m), sweep_l=4 (3.2m), fine_l=2 (0.8m), sub_l=1.
        assert!(loc.set_trans_search_range([-12.0, -12.0, -2.0], [28.0, 32.0, 6.0]));

        let t_true = [11.65, 7.82, 0.94];
        let r_true = rpy_to_rot(0.0, 0.0, 2.18);
        let mut scan = sample_body_scan(&map, &r_true, t_true, 8.0, 2, 0.01, 515);
        for i in (0..scan.len()).step_by(12) {
            scan[i] = [0.0, 0.0, 6.5 + (i % 4) as f64 * 0.4];
        }

        let pyr = loc.pyramid.as_ref().unwrap();
        let src_pts = filter_and_level_scan(&scan, &cfg, &identity_rot());
        let total_weight = src_pts.len() as u32;
        let max_r = src_pts
            .iter()
            .map(|p| (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt())
            .fold(0.0_f64, f64::max);
        let ang_info = compute_angular_info(
            &pyr.resolutions,
            max_r,
            cfg.roll_pitch_margin,
            cfg.yaw_search_min,
            cfg.yaw_search_max,
        );
        let shifted_min = [
            pyr.search_min[0] - pyr.origin_xyz[0],
            pyr.search_min[1] - pyr.origin_xyz[1],
            pyr.search_min[2] - pyr.origin_xyz[2],
        ];
        let shifted_max = [
            pyr.search_max[0] - pyr.origin_xyz[0],
            pyr.search_max[1] - pyr.origin_xyz[1],
            pyr.search_max[2] - pyr.origin_xyz[2],
        ];
        let valid_min: Vec<[i32; 3]> = pyr
            .resolutions
            .iter()
            .map(|&r| [
                (shifted_min[0] / r).floor() as i32,
                (shifted_min[1] / r).floor() as i32,
                (shifted_min[2] / r).floor() as i32,
            ])
            .collect();
        let valid_max: Vec<[i32; 3]> = pyr
            .resolutions
            .iter()
            .map(|&r| [
                (shifted_max[0] / r).floor() as i32,
                (shifted_max[1] / r).floor() as i32,
                (shifted_max[2] / r).floor() as i32,
            ])
            .collect();

        let thresh = ((total_weight as f64) * cfg.score_threshold).ceil() as u32;
        let src_weights = vec![1u32; src_pts.len()];
        let shared_best = AtomicU32::new(thresh.saturating_sub(1));
        let prune_floor = AtomicU32::new(thresh);
        let perfect_polished = AtomicBool::new(false);
        let top_k_saturated = AtomicBool::new(false);
        let top_k_count = AtomicUsize::new(0);
        let top_k = Mutex::new(TopKTracker::default());
        let timed_out = AtomicBool::new(false);
        let cancelled = AtomicBool::new(false);
        let ctx = SearchContext {
            pyramid: pyr,
            src_pts: &src_pts,
            src_weights: &src_weights,
            total_weight,
            threshold_count: thresh,
            ambiguity_margin: ((total_weight as u64) * 8 / 100).max(1) as u32,
            allow_bnb_margin: false,
            ang_info: &ang_info,
            valid_min: &valid_min,
            valid_max: &valid_max,
            shifted_min,
            shifted_max,
            deadline: None,
            cancel: None,
            shared_best: &shared_best,
            prune_floor: &prune_floor,
            perfect_polished: &perfect_polished,
            top_k_saturated: &top_k_saturated,
            top_k_count: &top_k_count,
            top_k: &top_k,
            timed_out: &timed_out,
            cancelled: &cancelled,
        };

        let hit = find_zero_tilt_incumbent(&ctx, 2).expect("level-4 gate should find incumbent");
        let pol = hit.polished.expect("incumbent should be polished");
        assert!(pol.2 < total_weight);
        assert!(!perfect_polished.load(AtomicOrdering::Acquire));
        assert!(
            shared_best.load(AtomicOrdering::Acquire) <= pol.2,
            "shared_best must never exceed best polished score"
        );
        let t_est = [
            pyr.origin_xyz[0] + pol.0[0],
            pyr.origin_xyz[1] + pol.0[1],
            pyr.origin_xyz[2] + pol.0[2],
        ];
        let pos_err = ((t_est[0] - t_true[0]).powi(2)
            + (t_est[1] - t_true[1]).powi(2)
            + (t_est[2] - t_true[2]).powi(2))
        .sqrt();
        assert!(pos_err < cfg.min_level_res * 2.0, "pos_err={pos_err:.3}m");
    }

    // Stage 2 zero-tilt snap recovers exact [0, 0] tilt on even-binned level scans
    // without snapping genuinely tilted scans.
    #[test]
    fn polish_zero_tilt_snap() {
        let map = build_asymmetric_indoor_map(0.20);
        let cfg = Bbs3dConfig {
            min_level_res: 0.2,
            max_level: 2,
            trans_search_margin: 1.0,
            roll_pitch_margin: 0.04,
            yaw_search_min: -PI,
            yaw_search_max: PI,
            source_voxel_size: 0.3,
            source_max_range: 14.0,
            ..Bbs3dConfig::default()
        };
        let mut loc = Bbs3dLocalizer::new(cfg.clone());
        assert!(loc.set_map(&map));
        let pyr = loc.pyramid.as_ref().unwrap();
        let res0 = pyr.resolutions[0];

        // Even roll/pitch split: bin (0, 0) has center (-0.02, -0.02), within 1 step of 0.0.
        let t_true = [6.5, 4.5, 0.9];
        let yaw_true = 0.75;
        let ang0 = LevelAngularInfo {
            num_div: [2, 2, 1],
            step: [0.04, 0.04, 0.02],
            min_rpy: [-0.04, -0.04, yaw_true - 0.01],
        };
        let tx = ((t_true[0] - pyr.origin_xyz[0]) / res0).floor() as i32;
        let ty = ((t_true[1] - pyr.origin_xyz[1]) / res0).floor() as i32;
        let tz = ((t_true[2] - pyr.origin_xyz[2]) / res0).floor() as i32;
        let leaf = SearchNode {
            score: 0,
            level: 0,
            tx,
            ty,
            tz,
            roll: 0,
            pitch: 0,
            yaw: 0,
        };
        let bounds = ([-30.0; 3], [30.0; 3]);

        // Level scan: quantized leaf at (-0.02, -0.02) snaps cleanly to (0.0, 0.0).
        let level_scan = sample_body_scan(
            &map,
            &rpy_to_rot(0.0, 0.0, yaw_true),
            t_true,
            14.0,
            2,
            0.0,
            61,
        );
        let level_src = filter_and_level_scan(&level_scan, &cfg, &identity_rot());
        let level_w = vec![1u32; level_src.len()];
        let (_, pol_rpy_level, pol_sc_level) =
            polish_leaf_pose(pyr, &level_src, &level_w, leaf, &ang0, bounds, None, None);
        assert_eq!(pol_rpy_level[0], 0.0);
        assert_eq!(pol_rpy_level[1], 0.0);
        assert_eq!(pol_sc_level, level_src.len() as u32);

        // Tilted scan matching bin center (-0.02, -0.02): must keep its true tilt.
        let tilted_scan = sample_body_scan(
            &map,
            &rpy_to_rot(-0.02, -0.02, yaw_true),
            t_true,
            14.0,
            2,
            0.0,
            62,
        );
        let tilted_src = filter_and_level_scan(&tilted_scan, &cfg, &identity_rot());
        let tilted_w = vec![1u32; tilted_src.len()];
        let (_, pol_rpy_tilted, pol_sc_tilted) =
            polish_leaf_pose(pyr, &tilted_src, &tilted_w, leaf, &ang0, bounds, None, None);
        assert!((pol_rpy_tilted[0] + 0.02).abs() < 1e-9);
        assert!((pol_rpy_tilted[1] + 0.02).abs() < 1e-9);
        assert_eq!(pol_sc_tilted, tilted_src.len() as u32);
    }

    // Out-of-bounds leaf base_t must never leak out of t_bounds on boundary ties or
    // report an out-of-bounds leaf.score as a phantom in-bounds score.
    #[test]
    fn polish_oob_base_boundary_tie() {
        let cfg = Bbs3dConfig {
            min_level_res: 1.0,
            max_level: 1,
            trans_search_margin: 4.0,
            roll_pitch_margin: 0.0,
            yaw_search_min: 0.0,
            yaw_search_max: 0.0,
            ..Bbs3dConfig::default()
        };
        let ang0 = LevelAngularInfo {
            num_div: [1, 1, 1],
            step: [0.0, 0.0, 0.0],
            min_rpy: [0.0, 0.0, 0.0],
        };
        let verify_v0 = |pyr: &PyramidData, src: &[[f64; 3]], t: [f64; 3], rpy: [f64; 3]| -> u32 {
            let inv_half = 2.0 / pyr.resolutions[0];
            let rot = rpy_to_rot(rpy[0], rpy[1], rpy[2]);
            let mut hits = 0u32;
            for &p in src {
                let rp = mat3_vec(&rot, p);
                let ix = fast_floor_i64((rp[0] + t[0]) * inv_half + 0.5);
                let iy = fast_floor_i64((rp[1] + t[1]) * inv_half + 0.5);
                let iz = fast_floor_i64((rp[2] + t[2]) * inv_half + 0.5);
                if pyr.levels[0].contains(ix, iy, iz) {
                    hits += 1;
                }
            }
            hits
        };

        // Case 1: equal-scoring tie between out-of-bounds base_t (x=0.5) and boundary (x=0.85).
        let mut map = Vec::new();
        for k in 0..16 {
            let y = k as f64 * 0.5;
            for x in [0.0, 0.5, 1.0] {
                map.push([x, y, 0.5]);
            }
        }
        let mut loc = Bbs3dLocalizer::new(cfg.clone());
        assert!(loc.set_map(&map));
        let pyr = loc.pyramid.as_ref().unwrap();
        let o = pyr.origin_xyz;
        let src_pts: Vec<[f64; 3]> = (0..16)
            .map(|k| [-o[0], k as f64 * 0.5 - o[1] - 0.5, 0.5 - o[2] - 0.5])
            .collect();
        let leaf = SearchNode {
            score: src_pts.len() as u32,
            level: 0,
            tx: 0,
            ty: 0,
            tz: 0,
            roll: 0,
            pitch: 0,
            yaw: 0,
        };
        let bounds = ([0.85, -10.0, -10.0], [10.0, 10.0, 10.0]);
        let unit_w = vec![1u32; src_pts.len()];
        let (pol_t, pol_rpy, pol_score) =
            polish_leaf_pose(pyr, &src_pts, &unit_w, leaf, &ang0, bounds, None, None);
        assert!(
            in_t_bounds(pol_t, bounds),
            "polished translation {pol_t:?} escaped t_bounds {bounds:?}"
        );
        let verified = verify_v0(pyr, &src_pts, pol_t, pol_rpy);
        assert_eq!(pol_score, verified);
        assert_eq!(pol_score, src_pts.len() as u32);

        // Case 2: out-of-bounds base_t scores higher than every in-bounds pose;
        // must clamp in-bounds and report exact in-bounds V_0 score (never phantom leaf.score).
        let strict_bounds = ([2.5, -10.0, -10.0], [10.0, 10.0, 10.0]);
        let (pol2_t, pol2_rpy, pol2_score) =
            polish_leaf_pose(pyr, &src_pts, &unit_w, leaf, &ang0, strict_bounds, None, None);
        assert!(
            in_t_bounds(pol2_t, strict_bounds),
            "polished translation {pol2_t:?} escaped strict_bounds {strict_bounds:?}"
        );
        let verified2 = verify_v0(pyr, &src_pts, pol2_t, pol2_rpy);
        assert_eq!(pol2_score, verified2);
        assert_eq!(pol2_score, 0, "phantom out-of-bounds leaf.score leaked");
    }

    // Multi-thread 100%-match skips BnB cleanly without false timeout, and Phase-1 responds
    // promptly to mid-sweep cancellation inside the tx/hit loops.
    #[test]
    fn perfect_match_and_phase1_cancel() {
        let map = build_asymmetric_indoor_map(0.25);
        let t_true = [6.4, 4.3, 0.8];
        let r_true = rpy_to_rot(0.0, 0.0, 1.35);
        let scan = sample_body_scan(&map, &r_true, t_true, 12.0, 3, 0.0, 404);

        // 1. Clean 100%-match with num_threads=2 and finite timeout must not report timed_out.
        let cfg = Bbs3dConfig {
            min_level_res: 0.5,
            max_level: 4,
            trans_search_margin: 1.0,
            roll_pitch_margin: 0.05,
            yaw_search_min: -PI,
            yaw_search_max: PI,
            score_threshold: 0.70,
            source_voxel_size: 0.5,
            source_max_range: 12.0,
            timeout_ms: 5_000,
            num_threads: 2,
        };
        let mut loc = Bbs3dLocalizer::new(cfg.clone());
        assert!(loc.set_map(&map));
        let res = loc.localize(&scan, identity_rot(), None);
        assert!(res.success && !res.timed_out && !res.cancelled, "unexpected: {res:?}");
        assert_eq!(res.message, "ok");
        assert!((res.score_percentage - 1.0).abs() < 1e-9);

        // 2. Single-yaw Phase-1 sweep cancels mid-sweep via `for tx` stop check.
        let mut wide_loc = Bbs3dLocalizer::new(Bbs3dConfig {
            min_level_res: 0.25,
            max_level: 2,
            trans_search_margin: 1.0,
            roll_pitch_margin: 0.0,
            yaw_search_min: 0.0,
            yaw_search_max: 0.0,
            score_threshold: 0.75,
            source_voxel_size: 0.5,
            source_max_range: 12.0,
            timeout_ms: 30_000,
            num_threads: 2,
        });
        assert!(wide_loc.set_map(&map));
        assert!(wide_loc.set_trans_search_range([-2000.0, -2000.0, -4.0], [2000.0, 2000.0, 8.0]));
        let pyr = wide_loc.pyramid.as_ref().unwrap();
        // Unmatchable cloud prevents 100%-match early stop while single-yaw tx sweep runs.
        let alien_src: Vec<[f64; 3]> = (0..64)
            .map(|i| {
                let a = i as f64 * 0.2;
                [1.5 * a.cos(), 1.5 * a.sin(), i as f64 * 0.3 - 9.0]
            })
            .collect();
        let alien_w = alien_src.len() as u32;
        let max_r = alien_src
            .iter()
            .map(|p| (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt())
            .fold(0.0_f64, f64::max);
        let ang_info = compute_angular_info(&pyr.resolutions, max_r, 0.0, 0.0, 0.0);
        let shifted_min = [
            pyr.search_min[0] - pyr.origin_xyz[0],
            pyr.search_min[1] - pyr.origin_xyz[1],
            pyr.search_min[2] - pyr.origin_xyz[2],
        ];
        let shifted_max = [
            pyr.search_max[0] - pyr.origin_xyz[0],
            pyr.search_max[1] - pyr.origin_xyz[1],
            pyr.search_max[2] - pyr.origin_xyz[2],
        ];
        let valid_min: Vec<[i32; 3]> = pyr
            .resolutions
            .iter()
            .map(|&r| [
                (shifted_min[0] / r).floor() as i32,
                (shifted_min[1] / r).floor() as i32,
                (shifted_min[2] / r).floor() as i32,
            ])
            .collect();
        let valid_max: Vec<[i32; 3]> = pyr
            .resolutions
            .iter()
            .map(|&r| [
                (shifted_max[0] / r).floor() as i32,
                (shifted_max[1] / r).floor() as i32,
                (shifted_max[2] / r).floor() as i32,
            ])
            .collect();

        let cancel_ext = AtomicBool::new(false);
        let alien_weights = vec![1u32; alien_src.len()];
        let shared_best = AtomicU32::new(1);
        let prune_floor = AtomicU32::new(2);
        let perfect_polished = AtomicBool::new(false);
        let top_k_saturated = AtomicBool::new(false);
        let top_k_count = AtomicUsize::new(0);
        let top_k = Mutex::new(TopKTracker::default());
        let timed_out = AtomicBool::new(false);
        let cancelled = AtomicBool::new(false);
        let ctx = SearchContext {
            pyramid: pyr,
            src_pts: &alien_src,
            src_weights: &alien_weights,
            total_weight: alien_w,
            threshold_count: 2,
            ambiguity_margin: 1,
            allow_bnb_margin: false,
            ang_info: &ang_info,
            valid_min: &valid_min,
            valid_max: &valid_max,
            shifted_min,
            shifted_max,
            deadline: None,
            cancel: Some(&cancel_ext),
            shared_best: &shared_best,
            prune_floor: &prune_floor,
            perfect_polished: &perfect_polished,
            top_k_saturated: &top_k_saturated,
            top_k_count: &top_k_count,
            top_k: &top_k,
            timed_out: &timed_out,
            cancelled: &cancelled,
        };
        let t0 = Instant::now();
        thread::scope(|s| {
            let flag = &cancel_ext;
            s.spawn(move || {
                thread::sleep(std::time::Duration::from_millis(2));
                flag.store(true, AtomicOrdering::Release);
            });
            let _ = find_zero_tilt_incumbent(&ctx, 2);
        });
        assert!(cancelled.load(AtomicOrdering::Acquire), "Phase-1 ignored cancel flag");
        assert!(
            t0.elapsed() < std::time::Duration::from_secs(2),
            "Phase-1 cancel took too long: {:?}",
            t0.elapsed()
        );
    }

    // Compact 8x8x8 TiledBitGrid dilation and div2 coarsening match FlatVoxelSet bit-for-bit
    // across positive and negative block boundaries.
    #[test]
    fn tiled_grid_matches_sparse() {
        let pts = [
            [-9i64, -8, -1],
            [-8, -1, 0],
            [-1, 0, 7],
            [0, 7, 8],
            [7, 8, 15],
            [8, 15, 16],
            [15, -16, -9],
        ];
        let mut tiled = TiledBitGrid::with_capacity(8);
        let mut sparse = FlatVoxelSet::with_capacity(16);
        for [x, y, z] in pts {
            tiled.insert(x, y, z);
            sparse.insert(x, y, z);
        }

        let t_dil = tiled.dilate_3x3x3();
        let s_dil = dilate_symmetric_3x3x3(&sparse);
        for x in -11..=17 {
            for y in -18..=17 {
                for z in -11..=18 {
                    assert_eq!(
                        t_dil.contains(x, y, z),
                        s_dil.contains(x, y, z),
                        "tiled dilation mismatch at ({x},{y},{z})"
                    );
                }
            }
        }

        let t_coarse = tiled.coarsen_div2();
        let mut s_coarse = FlatVoxelSet::with_capacity(16);
        sparse.for_each_coord(|[x, y, z]| {
            s_coarse.insert(x.div_euclid(2), y.div_euclid(2), z.div_euclid(2));
        });
        for x in -7..=10 {
            for y in -10..=10 {
                for z in -7..=10 {
                    assert_eq!(
                        t_coarse.contains(x, y, z),
                        s_coarse.contains(x, y, z),
                        "tiled coarsen mismatch at ({x},{y},{z})"
                    );
                }
            }
        }
    }

    // Large (>150 m) map softly scales min_level_res >= 0.30 m and keeps cache roundtrip exact.
    #[test]
    fn large_map_autoscale_tiled() {
        let mut pts = Vec::new();
        // Two 220 m-separated buildings -> extent > 150 m triggers soft autoscale.
        for x in [0.0_f64, 220.0] {
            for iy in 0..20 {
                for iz in 0..8 {
                    pts.push([x, iy as f64 * 0.5, iz as f64 * 0.4]);
                }
            }
        }
        let cfg = Bbs3dConfig::indoor_field(); // min_level_res = 0.20
        let mut loc = Bbs3dLocalizer::new(cfg.clone());
        assert!(loc.set_map(&pts));
        let pyr = loc.pyramid.as_ref().unwrap();
        assert!(
            pyr.resolutions[0] >= 0.30 && pyr.resolutions[0] <= 0.40,
            "expected autoscaled res0 in [0.30, 0.40], got {}",
            pyr.resolutions[0]
        );
        assert!(loc.pyramid_memory_bytes() < 64 * 1024 * 1024);

        let cache_path = std::env::temp_dir().join(format!(
            "lt_bbs3d_large_{}.bin",
            std::process::id()
        ));
        loc.save_pyramid_cache(&cache_path, 77, 88).unwrap();
        let mut loaded = Bbs3dLocalizer::new(cfg);
        assert!(loaded.load_pyramid_cache(&cache_path, 77, 88));
        assert_eq!(
            loaded.pyramid.as_ref().unwrap().resolutions,
            pyr.resolutions
        );
        let _ = fs::remove_file(&cache_path);
    }

    // Ground band down-weighting prevents flat outdoor plazas from falsely passing threshold.
    #[test]
    fn outdoor_ground_downweighted() {
        let mut map = Vec::new();
        // Flat plaza ground at z = 0 spanning [-30, 30] x [-15, 15], plus a tall building corner at x = 20.
        add_rect_xy(&mut map, -30.0, 30.0, -15.0, 15.0, 0.0, 0.5);
        add_wall_segment(&mut map, [20.0, -4.0], [20.0, 4.0], 0.0, 5.5, 0.35);
        add_wall_segment(&mut map, [20.0, 4.0], [24.0, 4.0], 0.0, 5.5, 0.35);

        let cfg = Bbs3dConfig {
            min_level_res: 0.35,
            max_level: 4,
            trans_search_margin: 1.0,
            roll_pitch_margin: 0.02,
            score_threshold: 0.75,
            source_voxel_size: 0.5,
            source_max_range: 12.0,
            timeout_ms: 15_000,
            num_threads: 2,
            ..Bbs3dConfig::default()
        };
        let mut loc = Bbs3dLocalizer::new(cfg.clone());
        assert!(loc.set_map(&map));

        // Scan captured near the building: dominant flat ground + ~15-20% building wall.
        let t_true = [16.0, 0.0, 0.8];
        let scan_f64 = sample_body_scan(&map, &identity_rot(), t_true, 10.0, 1, 0.0, 123);
        let src_pts = filter_and_level_scan(&scan_f64, &cfg, &identity_rot());
        let weights = compute_scan_point_weights(&src_pts);
        let ground_cnt = weights.iter().filter(|&&w| w == GROUND_POINT_WEIGHT).count();
        let unweighted_ground_frac = (ground_cnt as f64) / (weights.len() as f64);
        assert!(
            unweighted_ground_frac > 0.78,
            "test scan must be ground-dominated (> 0.78 unweighted), got {unweighted_ground_frac:.3}"
        );
        let ground_w: u32 = weights.iter().copied().filter(|&w| w == GROUND_POINT_WEIGHT).sum();
        let total_w: u32 = weights.iter().copied().sum();
        let ground_only_frac = (ground_w as f64) / (total_w as f64);
        assert!(
            ground_only_frac < 0.65,
            "ground-only fraction must drop below 0.65 after 1:3 weighting, got {ground_only_frac:.3}"
        );

        let scan_f32: Vec<[f32; 3]> = scan_f64
            .iter()
            .map(|p| [p[0] as f32, p[1] as f32, p[2] as f32])
            .collect();
        let wrong_pose: [f32; 16] = [
            1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, -15.0, 0.0, 0.8, 1.0,
        ];
        let true_pose: [f32; 16] = [
            1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 16.0, 0.0, 0.8, 1.0,
        ];
        let wrong_sc = loc.score_pose(&scan_f32, &wrong_pose).unwrap();
        let true_sc = loc.score_pose(&scan_f32, &true_pose).unwrap();
        assert!(
            wrong_sc < cfg.score_threshold,
            "flat outdoor ground alone must stay below score_threshold ({:.2}), got {wrong_sc:.3}",
            cfg.score_threshold
        );
        assert!(
            true_sc > 0.90,
            "true pose with building wall should score > 0.90, got {true_sc:.3}"
        );

        // Full localize() must lock onto the building at x=16 instead of drifting on the flat plaza.
        let res = loc.localize(&scan_f64, identity_rot(), None);
        assert!(res.success, "localize failed: {}", res.message);
        let (t_est, _) = res.pose_to_xyz_quat();
        let err = ((t_est[0] - t_true[0]).powi(2)
            + (t_est[1] - t_true[1]).powi(2)
            + (t_est[2] - t_true[2]).powi(2))
        .sqrt();
        assert!(err < 0.6, "outdoor localize drifted onto plaza: est={t_est:?} err={err:.3}m");
    }

    // Identical stacked floors must retain a separated runner-up hypothesis instead of
    // pruning ties on the first 100% hit.
    #[test]
    fn identical_floors_keep_runner_up() {
        let mut map = Vec::new();
        let step = 0.25;
        for &z0 in &[0.0_f64, 4.0] {
            let z1 = z0 + 2.8;
            add_rect_xy(&mut map, 0.0, 10.0, 0.0, 8.0, z0, step);
            add_wall_segment(&mut map, [0.0, 0.0], [10.0, 0.0], z0, z1, step);
            add_wall_segment(&mut map, [10.0, 0.0], [10.0, 8.0], z0, z1, step);
            add_wall_segment(&mut map, [10.0, 8.0], [0.0, 8.0], z0, z1, step);
            add_wall_segment(&mut map, [0.0, 8.0], [0.0, 0.0], z0, z1, step);
            add_box(&mut map, 2.0, 3.5, 2.0, 3.5, z0, z1, step);
        }
        let cfg = Bbs3dConfig {
            min_level_res: 0.5,
            max_level: 4,
            trans_search_margin: 1.0,
            roll_pitch_margin: 0.02,
            score_threshold: 0.80,
            source_voxel_size: 0.5,
            source_max_range: 10.0,
            timeout_ms: 15_000,
            num_threads: 2,
            ..Bbs3dConfig::default()
        };
        let mut loc = Bbs3dLocalizer::new(cfg);
        assert!(loc.set_map(&map));

        let floor0_pts: Vec<[f64; 3]> = map.iter().copied().filter(|p| p[2] < 3.0).collect();
        let scan = sample_body_scan(&floor0_pts, &identity_rot(), [5.0, 4.0, 0.8], 10.0, 2, 0.0, 7);
        let res = loc.localize(&scan, identity_rot(), None);
        assert!(res.success, "localize failed: {}", res.message);
        assert!(
            !res.runner_ups.is_empty(),
            "identical Floor 1 / Floor 2 must retain separated runner-up hypothesis"
        );
        let (t0, _) = res.pose_to_xyz_quat();
        let (t1, _) = res.runner_ups[0].pose_to_xyz_quat();
        assert!(
            (t0[2] - t1[2]).abs() > 2.5,
            "runner-up must be on the other floor: t0={t0:?}, t1={t1:?}"
        );
    }

    // Two floors differing by ~2% in discrete voxel hits must keep BOTH floors in Top-K
    // (ambiguity_margin) instead of pruning the near-tied runner-up floor.
    #[test]
    fn near_tied_floors_keep_runner_up() {
        let mut map = Vec::new();
        let step = 0.25;
        for &z0 in &[0.0_f64, 4.0] {
            let z1 = z0 + 2.8;
            add_rect_xy(&mut map, 0.0, 10.0, 0.0, 8.0, z0, step);
            add_wall_segment(&mut map, [0.0, 0.0], [10.0, 0.0], z0, z1, step);
            add_wall_segment(&mut map, [10.0, 0.0], [10.0, 8.0], z0, z1, step);
            add_wall_segment(&mut map, [10.0, 8.0], [0.0, 8.0], z0, z1, step);
            add_wall_segment(&mut map, [0.0, 8.0], [0.0, 0.0], z0, z1, step);
            add_box(&mut map, 2.0, 3.5, 2.0, 3.5, z0, z1, step);
        }
        // Small Floor-1-only feature (~2-4% extra voxel hits) so Floor 1 strictly beats Floor 2
        // without exceeding the 8% ambiguity margin.
        add_box(&mut map, 7.6, 8.0, 5.6, 6.0, 0.0, 1.2, step);

        let cfg = Bbs3dConfig {
            min_level_res: 0.5,
            max_level: 4,
            trans_search_margin: 1.0,
            roll_pitch_margin: 0.02,
            score_threshold: 0.80,
            source_voxel_size: 0.5,
            source_max_range: 10.0,
            timeout_ms: 15_000,
            num_threads: 2,
            ..Bbs3dConfig::default()
        };
        let mut loc = Bbs3dLocalizer::new(cfg);
        assert!(loc.set_map(&map));

        let floor0_pts: Vec<[f64; 3]> = map.iter().copied().filter(|p| p[2] < 3.0).collect();
        let scan = sample_body_scan(&floor0_pts, &identity_rot(), [5.0, 4.0, 0.8], 10.0, 2, 0.0, 11);
        let res = loc.localize(&scan, identity_rot(), None);
        assert!(res.success, "localize failed: {}", res.message);
        let (t0, _) = res.pose_to_xyz_quat();
        let other_floor = res
            .runner_ups
            .iter()
            .find(|c| (c.pose_to_xyz_quat().0[2] - t0[2]).abs() > 2.5)
            .expect("near-tied Floor 2 runner-up must survive into Top-K");
        let gap = res.score_percentage - other_floor.score_percentage;
        assert!(
            gap > 0.0 && gap < 0.08,
            "expected ~1-7% discrete score gap between floors, got top={:.4} runner={:.4}",
            res.score_percentage,
            other_floor.score_percentage
        );
    }

    // Bounded BnB queue drops lowest-scoring nodes cleanly when reaching max capacity.
    #[test]
    fn bounded_queue_drops_worst() {
        let mut heap = BinaryHeap::new();
        for s in 0..500u32 {
            push_bounded(
                &mut heap,
                SearchNode {
                    score: s,
                    level: 2,
                    tx: s as i32,
                    ty: 0,
                    tz: 0,
                    roll: 0,
                    pitch: 0,
                    yaw: 0,
                },
                100,
            );
            assert!(heap.len() <= 100);
        }
        assert_eq!(heap.peek().unwrap().score, 499);
    }

    // Cropped 56 m outdoor local tile with roll_pitch_margin=0.0 and 20 m scan range must
    // apply the tilt-aware min_level_res floor (~0.35 m) and survive +-2 deg residual tilt,
    // while keeping indoor <= 10 m short-range resolution strictly untouched.
    #[test]
    fn local_tile_tilt_res_floor() {
        let mut map = Vec::new();
        // Outdoor 80x80 m courtyard + asymmetric building facades + pillars.
        add_rect_xy(&mut map, -40.0, 40.0, -40.0, 40.0, 0.0, 0.8);
        add_wall_segment(&mut map, [-18.0, 12.0], [16.0, 12.0], 0.0, 6.0, 0.45);
        add_wall_segment(&mut map, [16.0, 12.0], [16.0, -14.0], 0.0, 6.0, 0.45);
        add_wall_segment(&mut map, [-16.0, -16.0], [4.0, -16.0], 0.0, 5.0, 0.45);
        add_box(&mut map, -10.0, -6.0, -4.0, 2.0, 0.0, 4.5, 0.45);
        add_box(&mut map, 6.0, 9.0, -8.0, -5.0, 0.0, 5.0, 0.45);
        add_wall_segment(&mut map, [-22.0, -10.0], [-22.0, 8.0], 0.0, 5.5, 0.45);

        let outdoor_cfg = Bbs3dConfig {
            min_level_res: 0.20,
            max_level: 5,
            trans_search_margin: 1.0,
            roll_pitch_margin: 0.0,
            yaw_search_min: -PI,
            yaw_search_max: PI,
            score_threshold: 0.65,
            source_voxel_size: 0.5,
            source_max_range: 20.0,
            timeout_ms: 15_000,
            num_threads: 2,
        };
        let guess = [3.5, -2.5, 0.8];
        let mut loc = Bbs3dLocalizer::new(outdoor_cfg);
        assert!(loc.build_local_tile_pyramid(
            &map,
            |p| *p,
            guess,
            DEFAULT_LOCAL_TILE_HALF_EXTENTS_M,
        ));
        let res0 = loc.level0_resolution().expect("level0 resolution");
        assert!(
            res0 >= 0.30 && res0 <= 0.35 + 1e-9,
            "expected tilt-aware res0 in [0.30, 0.35], got {res0:.4}"
        );
        assert!(
            loc.pyramid_memory_bytes() < 10 * 1024 * 1024,
            "local tile pyramid too large: {} bytes",
            loc.pyramid_memory_bytes()
        );
        assert!(loc.set_trans_search_range(
            [guess[0] - 8.0, guess[1] - 8.0, guess[2] - 2.0],
            [guess[0] + 8.0, guess[1] + 8.0, guess[2] + 2.0],
        ));

        // 20 m scan with uncompensated +-2 deg roll/pitch tilt noise (20 * sin(2 deg) = 0.70 m).
        let t_true = [0.5, -0.5, 0.8];
        let tilt_rad = 2.0_f64.to_radians();
        for &(roll, pitch, yaw) in &[
            (tilt_rad, -tilt_rad, 0.85),
            (-tilt_rad, tilt_rad, -2.10),
        ] {
            let r_true = rpy_to_rot(roll, pitch, yaw);
            let scan = sample_body_scan(&map, &r_true, t_true, 20.0, 2, 0.02, 42);
            let res = loc.localize(&scan, identity_rot(), None);
            assert!(
                res.success,
                "local tile failed under +-2 deg tilt (roll={roll:.3}, pitch={pitch:.3}): {}",
                res.message
            );
            let (t_est, _) = res.pose_to_xyz_quat();
            let xy_err = (t_est[0] - t_true[0]).hypot(t_est[1] - t_true[1]);
            let r_est = [
                [res.pose[0][0], res.pose[0][1], res.pose[0][2]],
                [res.pose[1][0], res.pose[1][1], res.pose[1][2]],
                [res.pose[2][0], res.pose[2][1], res.pose[2][2]],
            ];
            let yaw_err = angle_diff_deg(yaw_from_rot(&r_est), yaw);
            assert!(xy_err < 1.0, "xy_err={xy_err:.3}m too high (est={t_est:?})");
            assert!(yaw_err < 8.0, "yaw_err={yaw_err:.2}deg too high");
        }

        // Indoor short-range (<= 10 m) with roll_pitch_margin=0.0 must keep min_level_res=0.20.
        let indoor_cfg = Bbs3dConfig {
            min_level_res: 0.20,
            max_level: 4,
            roll_pitch_margin: 0.0,
            source_max_range: 10.0,
            ..Bbs3dConfig::indoor_field()
        };
        let mut indoor_loc = Bbs3dLocalizer::new(indoor_cfg);
        let indoor_map = build_asymmetric_indoor_map(0.5);
        assert!(indoor_loc.set_map(&indoor_map));
        assert!(
            (indoor_loc.level0_resolution().unwrap() - 0.20).abs() < 1e-12,
            "indoor short-range min_level_res must stay 0.20 m"
        );
    }
}
