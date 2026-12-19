#![forbid(unsafe_code)]

//! Pure-Rust DUFOMap dynamic-point cleaning kernel (`prune`).
//!
//! Ported from pinned DUFOMap (`9e239ddd`) / UFOMap (`fcb20f44`) seen-free
//! integration and classification semantics:
//! - Depth-20 voxel indexing (`half_max_value = 2^18`), center downsampling,
//!   hit inflation (`0.2 m`), Amanatides-Woo 3D DDA ray casting with hit
//!   occlusion and unknown-inflation compensation, and 3x3x3 binary erosion.
//! - Lock-free parallel scan integration and parallel `remove_mask` via
//!   `std::thread::scope` (zero external crates).
//! - Field-preserving PCD I/O supporting `ascii`, `binary`, and LZF
//!   `binary_compressed` (reusing `lingtu_map_io::pcd::lzf_decompress`).

use std::collections::HashMap;
use std::fs::{self, File};
use std::io::{BufRead, BufReader, BufWriter, Cursor, Read, Seek, SeekFrom, Write};
use std::path::{Component, Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::Mutex;

use lingtu_map_io::common::{
    fast_map_with_capacity, json_escape_into, FastHashMap, LtMapPointXyz, MapError, MapResult,
};
use lingtu_map_io::pcd::{is_finite_point, lzf_decompress};
use crate::under_floor::{mark_under_floor_threads, UnderFloorStats};

pub const DUFO_DEPTH_LEVELS: u8 = 20;
pub const DUFO_HALF_MAX_VALUE: u32 = 1u32 << (DUFO_DEPTH_LEVELS - 2);
pub const DUFO_MAX_KEY_VALUE: u32 = DUFO_HALF_MAX_VALUE * 2;
pub const DUFO_DEFAULT_MIN_RANGE_M: f32 = 0.2;
pub const DUFO_DEFAULT_INFLATE_HITS_DIST_M: f32 = 0.2;
pub const DUFO_DEFAULT_INFLATE_UNKNOWN: u32 = 1;
pub const DUFO_CACHE_FILENAME: &str = "dufo_cache.bin";

const WIDE_WORDS: usize = 256; // 64(X) x 16(Y) x 16(Z) voxels = 16x16 words of 64 X-bits (2 KB)
const LOCAL_X: usize = 16; // 16 * 64 * 0.05 = 51.2 m (±25.6 m X)
const LOCAL_Y: usize = 64; // 64 * 16 * 0.05 = 51.2 m (±25.6 m Y)
const LOCAL_Z: usize = 16; // 16 * 16 * 0.05 = 12.8 m (±6.4 m Z)
const LOCAL_SLOTS: usize = LOCAL_X * LOCAL_Y * LOCAL_Z; // 16384 slots = 32 KB
const DUFO_CACHE_MAGIC: &[u8; 8] = b"LTDUFO03";
const DUFO_CACHE_END_MAGIC: &[u8; 8] = b"ENDDUFO3";
const SMALL_PCD_READ_BYTES: u64 = 4 * 1024 * 1024;
const BULK_READ_CHUNK_BYTES: usize = 4 * 1024 * 1024;
const PARTITION_OUT_BUF_BYTES: usize = 1024 * 1024;

// ============================================================================
// C-Compatible Types
// ============================================================================

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapDufoPointXyzi {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub intensity: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMapDufoPose {
    pub tx: f64,
    pub ty: f64,
    pub tz: f64,
    pub qw: f64,
    pub qx: f64,
    pub qy: f64,
    pub qz: f64,
}

impl Default for LtMapDufoPose {
    fn default() -> Self {
        Self {
            tx: 0.0,
            ty: 0.0,
            tz: 0.0,
            qw: 1.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMapDufoConfig {
    pub resolution_m: f64,
    pub max_range_m: f32,
    pub min_range_m: f32,
    pub inflate_hits_dist_m: f32,
    pub inflate_unknown: u32,
    pub num_threads: u32,
    pub inflate_unknown_compensation: u8,
    pub ray_passthrough_hits: u8,
    pub _pad: [u8; 2],
}

impl Default for LtMapDufoConfig {
    fn default() -> Self {
        Self {
            resolution_m: 0.05,
            max_range_m: -1.0,
            min_range_m: DUFO_DEFAULT_MIN_RANGE_M,
            inflate_hits_dist_m: DUFO_DEFAULT_INFLATE_HITS_DIST_M,
            inflate_unknown: DUFO_DEFAULT_INFLATE_UNKNOWN,
            num_threads: 0,
            inflate_unknown_compensation: 1,
            ray_passthrough_hits: 0,
            _pad: [0; 2],
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LtMapDufoCleanStats {
    pub success: u8,
    pub dry_run: u8,
    pub applied: u8,
    pub _pad: [u8; 5],
    pub unmatched_patch_count: u64,
    pub patch_count: u64,
    pub pose_count: u64,
    pub source_points: u64,
    pub kept_points: u64,
    pub removed_points: u64,
}

#[derive(Clone, Debug)]
pub struct CleanStaticOptions {
    pub map_dir: PathBuf,
    pub output_clean_pcd: Option<PathBuf>,
    pub output_removed_pcd: Option<PathBuf>,
    pub sensor_origin: Option<[f32; 3]>,
    pub voxel_size_m: f64,
    pub max_range_m: f64,
    pub keyframe_step_m: f64,
    pub overwrite: bool,
    pub apply_to_map: bool,
    pub dry_run: bool,
    pub num_threads: usize,
    /// Also remove below-floor returns that pass through an observed floor
    /// slab (`under_floor`); DUFOMap's free-space test cannot reach them.
    pub remove_under_floor: bool,
    /// Return surviving finite XYZ points in memory so callers avoid re-reading `map.pcd`.
    pub collect_kept_xyz: bool,
    /// Skip writing `map.clean.pcd` and replacing `map.pcd` when the caller
    /// consumes `kept_points_xyz` in memory (still writes `map.removed.pcd` and
    /// hardlinks `map.before_clean.pcd` when `apply_to_map` is true).
    pub skip_clean_pcd_write: bool,
}

impl Default for CleanStaticOptions {
    fn default() -> Self {
        Self {
            map_dir: PathBuf::new(),
            output_clean_pcd: None,
            output_removed_pcd: None,
            sensor_origin: None,
            voxel_size_m: 0.05,
            max_range_m: -1.0,
            keyframe_step_m: 0.0,
            overwrite: false,
            apply_to_map: false,
            dry_run: false,
            num_threads: 0,
            remove_under_floor: true,
            collect_kept_xyz: false,
            skip_clean_pcd_write: false,
        }
    }
}

#[derive(Clone, Debug)]
pub struct SaveMapOptions {
    pub map_pcd: PathBuf,
    pub clean_pcd: PathBuf,
    pub removed_pcd: PathBuf,
    pub backup_pcd: PathBuf,
    pub tmp_map_pcd: PathBuf,
    pub overwrite: bool,
    pub apply_to_map: bool,
}

#[derive(Clone, Debug, Default)]
pub struct CleanStaticResult {
    pub stats: LtMapDufoCleanStats,
    pub reason_code: String,
    pub message: String,
    pub clean_pcd: String,
    pub removed_pcd: String,
    pub backup_pcd: String,
    pub under_floor: UnderFloorStats,
    pub kept_points_xyz: Option<Vec<LtMapPointXyz>>,
}

impl CleanStaticResult {
    fn fail(reason: impl Into<String>, message: impl Into<String>) -> Self {
        Self {
            stats: LtMapDufoCleanStats::default(),
            reason_code: reason.into(),
            message: message.into(),
            clean_pcd: String::new(),
            removed_pcd: String::new(),
            backup_pcd: String::new(),
            under_floor: UnderFloorStats::default(),
            kept_points_xyz: None,
        }
    }

    pub fn to_json(&self) -> String {
        let mut out = String::with_capacity(512);
        let removed_fraction = if self.stats.source_points > 0 {
            self.stats.removed_points as f64 / self.stats.source_points as f64
        } else {
            0.0
        };
        out.push_str("{\n");
        out.push_str("  \"success\": ");
        out.push_str(if self.stats.success != 0 { "true" } else { "false" });
        out.push_str(",\n  \"dry_run\": ");
        out.push_str(if self.stats.dry_run != 0 { "true" } else { "false" });
        out.push_str(",\n  \"applied\": ");
        out.push_str(if self.stats.applied != 0 { "true" } else { "false" });
        out.push_str(",\n  \"reason_code\": ");
        json_escape_into(&self.reason_code, &mut out);
        out.push_str(",\n  \"message\": ");
        json_escape_into(&self.message, &mut out);
        out.push_str(",\n  \"clean_pcd\": ");
        json_escape_into(&self.clean_pcd, &mut out);
        out.push_str(",\n  \"removed_pcd\": ");
        json_escape_into(&self.removed_pcd, &mut out);
        out.push_str(",\n  \"backup_pcd\": ");
        json_escape_into(&self.backup_pcd, &mut out);
        out.push_str(&format!(
            ",\n  \"patch_count\": {},\n  \"unmatched_patch_count\": {},\n  \"pose_count\": {},\n  \"source_points\": {},\n  \"kept_points\": {},\n  \"removed_points\": {},\n  \"removed_fraction\": {},\n",
            self.stats.patch_count,
            self.stats.unmatched_patch_count,
            self.stats.pose_count,
            self.stats.source_points,
            self.stats.kept_points,
            self.stats.removed_points,
            removed_fraction,
        ));
        out.push_str("  \"removal_semantics\": \"dufomap_seen_free_not_semantic_motion\",\n");
        let uf = &self.under_floor;
        out.push_str(&format!(
            "  \"under_floor\": {{\"evaluated\": {}, \"skip_reason\": ",
            uf.evaluated
        ));
        json_escape_into(&uf.skip_reason, &mut out);
        let uf_sensor_h = if uf.sensor_height_m.is_finite() {
            uf.sensor_height_m
        } else {
            0.0
        };
        out.push_str(&format!(
            ", \"frames\": {}, \"floor_frames\": {}, \"sensor_height_m\": {:.4}, \"candidates\": {}, \"removed_points\": {}, \"semantics\": \"ray_through_observed_floor_slab\"}},\n",
            uf.frames, uf.floor_frames, uf_sensor_h, uf.candidates, uf.removed,
        ));
        out.push_str("  \"algorithm\": \"dufomap.9e239ddd_ufomap.fcb20f44\",\n");
        out.push_str(
            "  \"license_boundary\": \"DUFOMap and UFOMap BSD-3-Clause notices accompany the binary\"\n",
        );
        out.push_str("}\n");
        out
    }
}

// ============================================================================
// Rigid Transform & Coordinate Conversion
// ============================================================================

#[derive(Clone, Copy, Debug)]
pub struct PoseTransform {
    pub r00: f64,
    pub r01: f64,
    pub r02: f64,
    pub tx: f64,
    pub r10: f64,
    pub r11: f64,
    pub r12: f64,
    pub ty: f64,
    pub r20: f64,
    pub r21: f64,
    pub r22: f64,
    pub tz: f64,
}

impl PoseTransform {
    pub fn from_pose(pose: &LtMapDufoPose) -> Self {
        let norm = (pose.qw * pose.qw + pose.qx * pose.qx + pose.qy * pose.qy + pose.qz * pose.qz)
            .sqrt();
        let (qw, qx, qy, qz) = if norm > 1e-12 {
            (
                pose.qw / norm,
                pose.qx / norm,
                pose.qy / norm,
                pose.qz / norm,
            )
        } else {
            (1.0, 0.0, 0.0, 0.0)
        };

        let xx = qx * qx;
        let yy = qy * qy;
        let zz = qz * qz;
        let xy = qx * qy;
        let xz = qx * qz;
        let yz = qy * qz;
        let wx = qw * qx;
        let wy = qw * qy;
        let wz = qw * qz;

        Self {
            r00: 1.0 - 2.0 * (yy + zz),
            r01: 2.0 * (xy - wz),
            r02: 2.0 * (xz + wy),
            tx: pose.tx,
            r10: 2.0 * (xy + wz),
            r11: 1.0 - 2.0 * (xx + zz),
            r12: 2.0 * (yz - wx),
            ty: pose.ty,
            r20: 2.0 * (xz - wy),
            r21: 2.0 * (yz + wx),
            r22: 1.0 - 2.0 * (xx + yy),
            tz: pose.tz,
        }
    }

    #[inline(always)]
    pub fn apply_xyz(&self, x: f32, y: f32, z: f32) -> [f32; 3] {
        let xd = x as f64;
        let yd = y as f64;
        let zd = z as f64;
        [
            (self.r00 * xd + self.r01 * yd + self.r02 * zd + self.tx) as f32,
            (self.r10 * xd + self.r11 * yd + self.r12 * zd + self.ty) as f32,
            (self.r20 * xd + self.r21 * yd + self.r22 * zd + self.tz) as f32,
        ]
    }
}

#[inline(always)]
fn fast_floor_i64(x: f64) -> i64 {
    let i = x as i64;
    i - i64::from(x < (i as f64))
}

#[inline(always)]
fn fast_ceil_f32(x: f32) -> f32 {
    if x.abs() < 8_388_608.0_f32 {
        let i = x as i32;
        let fi = i as f32;
        (i + i32::from(x > fi)) as f32
    } else {
        x.ceil()
    }
}

#[inline(always)]
pub fn to_key_axis(coord: f32, resolution_m: f64) -> MapResult<u32> {
    if !coord.is_finite() {
        return Err(MapError::invalid_arg("coordinate is non-finite"));
    }
    let q = (coord as f64) / resolution_m;
    let half = DUFO_HALF_MAX_VALUE as f64;
    if !(q >= -half && q < half) {
        return Err(MapError::out_of_range(
            "coordinate exceeds depth-20 DUFOMap range",
        ));
    }
    Ok((fast_floor_i64(q) + DUFO_HALF_MAX_VALUE as i64) as u32)
}

#[inline(always)]
fn to_key_axis_unchecked(coord: f32, resolution_m: f64) -> u32 {
    let q = (coord as f64) / resolution_m;
    let half = DUFO_HALF_MAX_VALUE as f64;
    if q >= -half && q < half {
        (fast_floor_i64(q) + DUFO_HALF_MAX_VALUE as i64) as u32
    } else if q < -half {
        0
    } else if q >= half {
        DUFO_MAX_KEY_VALUE - 1
    } else {
        0
    }
}

#[inline(always)]
pub fn to_key(resolution_m: f64, x: f32, y: f32, z: f32) -> MapResult<[u32; 3]> {
    if !resolution_m.is_finite() || resolution_m <= 0.0 {
        return Err(MapError::invalid_arg("resolution_m must be finite and positive"));
    }
    Ok([
        to_key_axis(x, resolution_m)?,
        to_key_axis(y, resolution_m)?,
        to_key_axis(z, resolution_m)?,
    ])
}

#[inline(always)]
pub fn to_coord_axis(key: u32, resolution_m: f64) -> f32 {
    let rel = (key as i64 - DUFO_HALF_MAX_VALUE as i64) as f32;
    (rel + 0.5_f32) * (resolution_m as f32)
}

#[inline(always)]
pub fn to_coord(resolution_m: f64, kx: u32, ky: u32, kz: u32) -> MapResult<[f32; 3]> {
    if !resolution_m.is_finite() || resolution_m <= 0.0 {
        return Err(MapError::invalid_arg("resolution_m must be finite and positive"));
    }
    if kx > DUFO_MAX_KEY_VALUE || ky > DUFO_MAX_KEY_VALUE || kz > DUFO_MAX_KEY_VALUE {
        return Err(MapError::out_of_range("voxel key exceeds depth-20 range"));
    }
    Ok([
        to_coord_axis(kx, resolution_m),
        to_coord_axis(ky, resolution_m),
        to_coord_axis(kz, resolution_m),
    ])
}

// ============================================================================
// Sparse 64x16x16 Wide-Grid, Local Direct-Indexed Scratch & 3D Bitwise Erosion
// ============================================================================

#[inline(always)]
fn pack_block_key(bx: u32, by: u32, bz: u32) -> u64 {
    ((bz as u64) << 42) | ((by as u64) << 21) | (bx as u64)
}

#[inline(always)]
fn unpack_block_key(key: u64) -> (u32, u32, u32) {
    const MASK: u64 = (1u64 << 21) - 1;
    (
        (key & MASK) as u32,
        ((key >> 21) & MASK) as u32,
        ((key >> 42) & MASK) as u32,
    )
}

/// 64(X) x 16(Y) x 16(Z) voxel bitset stored as 16x16 linear X-words (2 KB).
/// `word = ((kz & 15) << 4) | (ky & 15)`, `bit = kx & 63`.
#[derive(Clone)]
struct WideBlock {
    words: [u64; WIDE_WORDS],
    non_zero_z: u16,
}

impl WideBlock {
    #[inline(always)]
    fn new_zeroed() -> Self {
        Self {
            words: [0u64; WIDE_WORDS],
            non_zero_z: 0,
        }
    }

    #[inline(always)]
    fn clear_fast(&mut self) {
        let mut nz = self.non_zero_z;
        if nz == 0 {
            return;
        }
        if nz == u16::MAX {
            self.words.fill(0);
        } else {
            while nz != 0 {
                let sz = nz.trailing_zeros() as usize;
                self.words[sz * 16..sz * 16 + 16].fill(0);
                nz &= nz - 1;
            }
        }
        self.non_zero_z = 0;
    }

    #[inline(always)]
    fn word_and_bit(kx: u32, ky: u32, kz: u32) -> (usize, u32) {
        ((((kz & 15) << 4) | (ky & 15)) as usize, kx & 63)
    }

    #[inline(always)]
    fn set(&mut self, kx: u32, ky: u32, kz: u32) {
        let (w, b) = Self::word_and_bit(kx, ky, kz);
        self.words[w] |= 1u64 << b;
        self.non_zero_z |= 1u16 << (kz & 15);
    }

    #[inline(always)]
    fn test_and_set(&mut self, kx: u32, ky: u32, kz: u32) -> bool {
        let (w, b) = Self::word_and_bit(kx, ky, kz);
        let mask = 1u64 << b;
        let prev = self.words[w];
        if (prev & mask) != 0 {
            return false;
        }
        self.words[w] = prev | mask;
        self.non_zero_z |= 1u16 << (kz & 15);
        true
    }

    #[inline(always)]
    fn test(&self, kx: u32, ky: u32, kz: u32) -> bool {
        let (w, b) = Self::word_and_bit(kx, ky, kz);
        (self.words[w] & (1u64 << b)) != 0
    }

    #[inline(always)]
    fn or_from(&mut self, other: &WideBlock) {
        let mut nz = other.non_zero_z;
        self.non_zero_z |= nz;
        while nz != 0 {
            let sz = nz.trailing_zeros() as usize;
            let base = sz * 16;
            let dst = &mut self.words[base..base + 16];
            let src = &other.words[base..base + 16];
            for i in 0..16 {
                dst[i] |= src[i];
            }
            nz &= nz - 1;
        }
    }
}

/// Reusable per-scan sparse grid with a 16x64x16 direct-indexed window
/// (`±25.6 m XY × ±6.4 m Z` at `0.05 m`) and hash-map overflow outside it.
struct LocalGrid {
    ox: u32,
    oy: u32,
    oz: u32,
    local_slots: Box<[u16; LOCAL_SLOTS]>,
    local_arena: Vec<WideBlock>,
    local_used: usize,
    dirty_slots: Vec<u16>,
    far: FastHashMap<u64, usize>,
    far_arena: Vec<WideBlock>,
    far_used: usize,
}

impl LocalGrid {
    fn new() -> Self {
        Self {
            ox: 0,
            oy: 0,
            oz: 0,
            local_slots: vec![u16::MAX; LOCAL_SLOTS].into_boxed_slice().try_into().unwrap(),
            local_arena: Vec::with_capacity(128),
            local_used: 0,
            dirty_slots: Vec::with_capacity(128),
            far: fast_map_with_capacity(64),
            far_arena: Vec::new(),
            far_used: 0,
        }
    }

    #[inline]
    fn reset(&mut self, origin_key: [u32; 3]) {
        for &slot in &self.dirty_slots {
            self.local_slots[slot as usize] = u16::MAX;
        }
        self.dirty_slots.clear();
        for blk in &mut self.local_arena[..self.local_used] {
            blk.clear_fast();
        }
        self.local_used = 0;
        if !self.far.is_empty() {
            self.far.clear();
            for blk in &mut self.far_arena[..self.far_used] {
                blk.clear_fast();
            }
            self.far_used = 0;
        }
        self.ox = (origin_key[0] >> 6).wrapping_sub((LOCAL_X / 2) as u32);
        self.oy = (origin_key[1] >> 4).wrapping_sub((LOCAL_Y / 2) as u32);
        self.oz = (origin_key[2] >> 4).wrapping_sub((LOCAL_Z / 2) as u32);
    }

    #[inline(always)]
    fn slot_to_block(&self, slot: u16) -> (u32, u32, u32) {
        let s = slot as u32;
        let dx = s & 15;
        let dy = (s >> 4) & 63;
        let dz = s >> 10;
        (
            self.ox.wrapping_add(dx),
            self.oy.wrapping_add(dy),
            self.oz.wrapping_add(dz),
        )
    }

    #[inline(always)]
    fn is_in_local_margin(&self, kx: u32, ky: u32, kz: u32, margin: u32) -> bool {
        let dx = (kx >> 6).wrapping_sub(self.ox);
        let dy = (ky >> 4).wrapping_sub(self.oy);
        let dz = (kz >> 4).wrapping_sub(self.oz);
        dx >= margin
            && dx < (LOCAL_X as u32 - margin)
            && dy >= margin
            && dy < (LOCAL_Y as u32 - margin)
            && dz >= margin
            && dz < (LOCAL_Z as u32 - margin)
    }

    #[inline(always)]
    fn slot_unchecked(&self, bx: u32, by: u32, bz: u32) -> usize {
        let dx = bx.wrapping_sub(self.ox);
        let dy = by.wrapping_sub(self.oy);
        let dz = bz.wrapping_sub(self.oz);
        ((dz << 10) | (dy << 4) | dx) as usize
    }

    #[inline(always)]
    fn get_block_by_slot(&self, slot: usize) -> Option<&WideBlock> {
        let idx = self.local_slots[slot];
        if idx != u16::MAX {
            Some(&self.local_arena[idx as usize])
        } else {
            None
        }
    }

    #[inline(always)]
    fn get_or_insert_by_slot(&mut self, slot: usize) -> &mut WideBlock {
        let idx = self.local_slots[slot];
        if idx != u16::MAX {
            return &mut self.local_arena[idx as usize];
        }
        let new_idx = self.local_used;
        if new_idx == self.local_arena.len() {
            self.local_arena.push(WideBlock::new_zeroed());
        }
        self.local_used = new_idx + 1;
        self.local_slots[slot] = new_idx as u16;
        self.dirty_slots.push(slot as u16);
        &mut self.local_arena[new_idx]
    }

    #[inline(always)]
    fn get_block(&self, bx: u32, by: u32, bz: u32) -> Option<&WideBlock> {
        let dx = bx.wrapping_sub(self.ox);
        let dy = by.wrapping_sub(self.oy);
        let dz = bz.wrapping_sub(self.oz);
        if ((dx | dz) < LOCAL_X as u32) && (dy < LOCAL_Y as u32) {
            let idx = self.local_slots[((dz << 10) | (dy << 4) | dx) as usize];
            if idx != u16::MAX {
                Some(&self.local_arena[idx as usize])
            } else {
                None
            }
        } else {
            self.far
                .get(&pack_block_key(bx, by, bz))
                .map(|&idx| &self.far_arena[idx])
        }
    }

    #[inline(always)]
    fn get_or_insert_block(&mut self, bx: u32, by: u32, bz: u32) -> &mut WideBlock {
        let dx = bx.wrapping_sub(self.ox);
        let dy = by.wrapping_sub(self.oy);
        let dz = bz.wrapping_sub(self.oz);
        if ((dx | dz) < LOCAL_X as u32) && (dy < LOCAL_Y as u32) {
            let slot = ((dz << 10) | (dy << 4) | dx) as usize;
            let idx = self.local_slots[slot];
            if idx != u16::MAX {
                return &mut self.local_arena[idx as usize];
            }
            let new_idx = self.local_used;
            if new_idx == self.local_arena.len() {
                self.local_arena.push(WideBlock::new_zeroed());
            }
            self.local_used = new_idx + 1;
            self.local_slots[slot] = new_idx as u16;
            self.dirty_slots.push(slot as u16);
            &mut self.local_arena[new_idx]
        } else {
            let bkey = pack_block_key(bx, by, bz);
            if let Some(&idx) = self.far.get(&bkey) {
                return &mut self.far_arena[idx];
            }
            let new_idx = self.far_used;
            if new_idx == self.far_arena.len() {
                self.far_arena.push(WideBlock::new_zeroed());
            }
            self.far_used = new_idx + 1;
            self.far.insert(bkey, new_idx);
            &mut self.far_arena[new_idx]
        }
    }

    #[inline(always)]
    fn test_and_set(&mut self, kx: u32, ky: u32, kz: u32) -> bool {
        self.get_or_insert_block(kx >> 6, ky >> 4, kz >> 4)
            .test_and_set(kx, ky, kz)
    }

    fn merge_into(&self, dst: &mut FastHashMap<u64, WideBlock>) {
        for (i, &slot) in self.dirty_slots.iter().enumerate() {
            let blk = &self.local_arena[i];
            if blk.non_zero_z == 0 {
                continue;
            }
            let (bx, by, bz) = self.slot_to_block(slot);
            let bkey = pack_block_key(bx, by, bz);
            if let Some(existing) = dst.get_mut(&bkey) {
                existing.or_from(blk);
            } else {
                dst.insert(bkey, blk.clone());
            }
        }
        for (&bkey, &idx) in &self.far {
            let blk = &self.far_arena[idx];
            if blk.non_zero_z == 0 {
                continue;
            }
            if let Some(existing) = dst.get_mut(&bkey) {
                existing.or_from(blk);
            } else {
                dst.insert(bkey, blk.clone());
            }
        }
    }

    #[inline]
    fn for_each_block<F: FnMut(u32, u32, u32, &WideBlock)>(&self, mut f: F) {
        for (i, &slot) in self.dirty_slots.iter().enumerate() {
            let blk = &self.local_arena[i];
            if blk.non_zero_z != 0 {
                let (bx, by, bz) = self.slot_to_block(slot);
                f(bx, by, bz, blk);
            }
        }
        for (&bkey, &idx) in &self.far {
            let blk = &self.far_arena[idx];
            if blk.non_zero_z != 0 {
                let (bx, by, bz) = unpack_block_key(bkey);
                f(bx, by, bz, blk);
            }
        }
    }
}

/// Branchless 1D radius-1 erosion across a linear 64-bit X word.
#[inline(always)]
fn erode_x64(xm: u64, c: u64, xp: u64) -> u64 {
    let neg = (c << 1) | (xm >> 63);
    let pos = (c >> 1) | (xp << 63);
    c & neg & pos
}

#[inline(always)]
fn erode_z_slice_to_ey(
    nb_blocks: &[Option<&WideBlock>; 27],
    zi: usize,
    out_ey: &mut [u64; 16],
) -> bool {
    let (bz_off, wz) = if zi == 0 {
        (0usize, 15usize)
    } else if zi == 17 {
        (2usize, 0usize)
    } else {
        (1usize, zi - 1)
    };
    let mid_base = bz_off * 9 + 3;
    let Some(mid) = nb_blocks[mid_base + 1] else {
        return false;
    };
    let z_bit = 1u16 << wz;
    if (mid.non_zero_z & z_bit) == 0 {
        return false;
    }
    let xm_blk = nb_blocks[mid_base].filter(|b| (b.non_zero_z & z_bit) != 0);
    let xp_blk = nb_blocks[mid_base + 2].filter(|b| (b.non_zero_z & z_bit) != 0);
    let z_shift = wz << 4;
    let mut ex = [0u64; 18];
    let mut ex_nz = 0u32;
    for wy in 0usize..16 {
        let w = z_shift | wy;
        let c = mid.words[w];
        if c != 0 {
            let xm = xm_blk.map_or(0, |b| b.words[w]);
            let xp = xp_blk.map_or(0, |b| b.words[w]);
            let d = erode_x64(xm, c, xp);
            if d != 0 {
                ex[wy + 1] = d;
                ex_nz |= 1u32 << (wy + 1);
            }
        }
    }
    if ex_nz == 0 {
        return false;
    }
    if (ex_nz & (1u32 << 1)) != 0 {
        let nb_base = bz_off * 9;
        if let Some(b) = nb_blocks[nb_base + 1].filter(|b| (b.non_zero_z & z_bit) != 0) {
            let w = z_shift | 15;
            let c = b.words[w];
            if c != 0 {
                let xm = nb_blocks[nb_base].map_or(0, |x| x.words[w]);
                let xp = nb_blocks[nb_base + 2].map_or(0, |x| x.words[w]);
                ex[0] = erode_x64(xm, c, xp);
            }
        }
    }
    if (ex_nz & (1u32 << 16)) != 0 {
        let nb_base = bz_off * 9 + 6;
        if let Some(b) = nb_blocks[nb_base + 1].filter(|b| (b.non_zero_z & z_bit) != 0) {
            let w = z_shift;
            let c = b.words[w];
            if c != 0 {
                let xm = nb_blocks[nb_base].map_or(0, |x| x.words[w]);
                let xp = nb_blocks[nb_base + 2].map_or(0, |x| x.words[w]);
                ex[17] = erode_x64(xm, c, xp);
            }
        }
    }
    let mut any = false;
    for sy in 0usize..16 {
        let y = ex[sy] & ex[sy + 1] & ex[sy + 2];
        out_ey[sy] = y;
        any |= y != 0;
    }
    any
}

/// Separable X -> Y -> Z radius-1 erosion on a 64x16x16 `WideBlock`.
fn erode_wide_block_sep(
    bx: u32,
    by: u32,
    bz: u32,
    free_blk: &WideBlock,
    hit_blk: Option<&WideBlock>,
    nb_blocks: &[Option<&WideBlock>; 27],
    out_grids: &mut FastHashMap<u64, WideBlock>,
) {
    let mut need_z = 0u32;
    let mut fz = free_blk.non_zero_z;
    while fz != 0 {
        let sz = fz.trailing_zeros() as usize;
        need_z |= 0b111u32 << sz;
        fz &= fz - 1;
    }
    let mut ey = [[0u64; 16]; 18];
    let mut ey_z_nz = 0u32;
    for zi in 0usize..18 {
        if (need_z & (1u32 << zi)) != 0 && erode_z_slice_to_ey(nb_blocks, zi, &mut ey[zi]) {
            ey_z_nz |= 1u32 << zi;
        }
    }
    if ey_z_nz == 0 {
        return;
    }

    let bkey = pack_block_key(bx, by, bz);
    let mut out_blk: Option<&mut WideBlock> = out_grids.get_mut(&bkey);
    for sz in 0usize..16 {
        let z_tri = 0b111u32 << sz;
        if (ey_z_nz & z_tri) != z_tri {
            continue;
        }
        let z_base = sz << 4;
        for sy in 0usize..16 {
            let w = z_base | sy;
            let hw = hit_blk.map_or(0, |hb| hb.words[w]);
            let eroded = ey[sz][sy] & ey[sz + 1][sy] & ey[sz + 2][sy] & !hw;
            if eroded != 0 {
                if out_blk.is_none() {
                    out_grids.insert(bkey, WideBlock::new_zeroed());
                    out_blk = out_grids.get_mut(&bkey);
                }
                if let Some(ref mut dst) = out_blk {
                    dst.words[w] |= eroded;
                    dst.non_zero_z |= 1u16 << sz;
                }
            }
        }
    }
}

fn erode_pass_radius1_local(
    free_grid: &LocalGrid,
    hit_grid: &LocalGrid,
    out_grids: &mut FastHashMap<u64, WideBlock>,
) {
    free_grid.for_each_block(|bx, by, bz, free_blk| {
        let mut nb_blocks: [Option<&WideBlock>; 27] = [None; 27];
        for dz in -1i32..=1 {
            let nbz = bz.wrapping_add(dz as u32);
            for dy in -1i32..=1 {
                let nby = by.wrapping_add(dy as u32);
                for dx in -1i32..=1 {
                    let idx = ((dz + 1) * 9 + (dy + 1) * 3 + (dx + 1)) as usize;
                    nb_blocks[idx] = if dx == 0 && dy == 0 && dz == 0 {
                        Some(free_blk)
                    } else {
                        free_grid.get_block(bx.wrapping_add(dx as u32), nby, nbz)
                    };
                }
            }
        }
        let hit_blk = hit_grid.get_block(bx, by, bz);
        erode_wide_block_sep(bx, by, bz, free_blk, hit_blk, &nb_blocks, out_grids);
    });
}

fn erode_pass_radius1_map(
    free_grids: &FastHashMap<u64, WideBlock>,
    hit_grids: Option<&FastHashMap<u64, WideBlock>>,
    out_grids: &mut FastHashMap<u64, WideBlock>,
) {
    for (&bkey, free_blk) in free_grids.iter() {
        if free_blk.non_zero_z == 0 {
            continue;
        }
        let (bx, by, bz) = unpack_block_key(bkey);
        let mut nb_blocks: [Option<&WideBlock>; 27] = [None; 27];
        for dz in -1i32..=1 {
            let nbz = bz.wrapping_add(dz as u32);
            for dy in -1i32..=1 {
                let nby = by.wrapping_add(dy as u32);
                for dx in -1i32..=1 {
                    let idx = ((dz + 1) * 9 + (dy + 1) * 3 + (dx + 1)) as usize;
                    nb_blocks[idx] = if dx == 0 && dy == 0 && dz == 0 {
                        Some(free_blk)
                    } else {
                        free_grids.get(&pack_block_key(bx.wrapping_add(dx as u32), nby, nbz))
                    };
                }
            }
        }
        let hit_blk = hit_grids.and_then(|h| h.get(&bkey));
        erode_wide_block_sep(bx, by, bz, free_blk, hit_blk, &nb_blocks, out_grids);
    }
}

fn accumulate_eroded_local(
    inflate_unknown: u32,
    free_grid: &LocalGrid,
    hit_grid: &LocalGrid,
    seen_free: &mut FastHashMap<u64, WideBlock>,
) {
    match inflate_unknown {
        0 => {
            free_grid.for_each_block(|bx, by, bz, free_blk| {
                let hit_blk = hit_grid.get_block(bx, by, bz);
                let bkey = pack_block_key(bx, by, bz);
                let mut out_blk = seen_free.get_mut(&bkey);
                let mut nz = free_blk.non_zero_z;
                while nz != 0 {
                    let sz = nz.trailing_zeros() as usize;
                    nz &= nz - 1;
                    let base = sz << 4;
                    for sy in 0usize..16 {
                        let w = base | sy;
                        let res = match hit_blk {
                            Some(hb) => free_blk.words[w] & !hb.words[w],
                            None => free_blk.words[w],
                        };
                        if res != 0 {
                            if out_blk.is_none() {
                                seen_free.insert(bkey, WideBlock::new_zeroed());
                                out_blk = seen_free.get_mut(&bkey);
                            }
                            if let Some(ref mut dst) = out_blk {
                                dst.words[w] |= res;
                                dst.non_zero_z |= 1u16 << sz;
                            }
                        }
                    }
                }
            });
        }
        1 => erode_pass_radius1_local(free_grid, hit_grid, seen_free),
        r => {
            let mut free_map = fast_map_with_capacity(free_grid.dirty_slots.len() + free_grid.far.len());
            free_grid.merge_into(&mut free_map);
            let mut hit_map = fast_map_with_capacity(hit_grid.dirty_slots.len() + hit_grid.far.len());
            hit_grid.merge_into(&mut hit_map);
            accumulate_eroded_map(r, &free_map, &hit_map, seen_free);
        }
    }
}

fn accumulate_eroded_map(
    inflate_unknown: u32,
    free_grids: &FastHashMap<u64, WideBlock>,
    hit_grids: &FastHashMap<u64, WideBlock>,
    seen_free: &mut FastHashMap<u64, WideBlock>,
) {
    match inflate_unknown {
        0 => {
            for (&bkey, free_blk) in free_grids.iter() {
                let hit_blk = hit_grids.get(&bkey);
                let mut out_blk = seen_free.get_mut(&bkey);
                let mut nz = free_blk.non_zero_z;
                while nz != 0 {
                    let sz = nz.trailing_zeros() as usize;
                    nz &= nz - 1;
                    let base = sz << 4;
                    for sy in 0usize..16 {
                        let w = base | sy;
                        let res = match hit_blk {
                            Some(hb) => free_blk.words[w] & !hb.words[w],
                            None => free_blk.words[w],
                        };
                        if res != 0 {
                            if out_blk.is_none() {
                                seen_free.insert(bkey, WideBlock::new_zeroed());
                                out_blk = seen_free.get_mut(&bkey);
                            }
                            if let Some(ref mut dst) = out_blk {
                                dst.words[w] |= res;
                                dst.non_zero_z |= 1u16 << sz;
                            }
                        }
                    }
                }
            }
        }
        1 => erode_pass_radius1_map(free_grids, Some(hit_grids), seen_free),
        r => {
            let mut cur = fast_map_with_capacity::<u64, WideBlock>(free_grids.len());
            erode_pass_radius1_map(free_grids, None, &mut cur);
            for step in 1..r {
                if step + 1 == r {
                    erode_pass_radius1_map(&cur, Some(hit_grids), seen_free);
                } else {
                    let mut next = fast_map_with_capacity::<u64, WideBlock>(cur.len());
                    erode_pass_radius1_map(&cur, None, &mut next);
                    cur = next;
                }
            }
        }
    }
}

fn merge_block_maps(dst: &mut FastHashMap<u64, WideBlock>, src: FastHashMap<u64, WideBlock>) {
    for (bkey, blk) in src {
        if let Some(existing) = dst.get_mut(&bkey) {
            existing.or_from(&blk);
        } else {
            dst.insert(bkey, blk);
        }
    }
}

/// Lock-free sharded target occupancy + atomic `seen_free` bitset for `clean_static_map`.
const TARGET_SHARDS: usize = 16;

#[inline(always)]
fn target_shard_idx(bkey: u64) -> usize {
    ((bkey.wrapping_mul(0x9e37_79b9_7f4a_7c15)) >> 60) as usize
}

struct TargetBlock {
    occ: [u64; WIDE_WORDS],
    occ_z: u16,
}

struct TargetShard {
    block_map: FastHashMap<u64, u32>,
    blocks: Vec<TargetBlock>,
    seen_free: Vec<[AtomicU64; WIDE_WORDS]>,
}

impl TargetShard {
    fn from_buckets(buckets: Vec<(FastHashMap<u64, usize>, Vec<WideBlock>)>) -> Self {
        let cap = buckets.iter().map(|(m, _)| m.len()).max().unwrap_or(64);
        let mut block_map = fast_map_with_capacity::<u64, u32>(cap);
        let mut blocks: Vec<TargetBlock> = Vec::with_capacity(cap);
        for (m, v) in buckets {
            for (bkey, idx) in m {
                let blk = &v[idx];
                if let Some(&dst_idx) = block_map.get(&bkey) {
                    let dst = &mut blocks[dst_idx as usize];
                    let mut nz = blk.non_zero_z;
                    dst.occ_z |= nz;
                    while nz != 0 {
                        let sz = nz.trailing_zeros() as usize;
                        let base = sz << 4;
                        for sy in 0usize..16 {
                            dst.occ[base | sy] |= blk.words[base | sy];
                        }
                        nz &= nz - 1;
                    }
                } else {
                    block_map.insert(bkey, blocks.len() as u32);
                    blocks.push(TargetBlock {
                        occ: blk.words,
                        occ_z: blk.non_zero_z,
                    });
                }
            }
        }
        let mut seen_free = Vec::with_capacity(blocks.len());
        for _ in 0..blocks.len() {
            seen_free.push(std::array::from_fn(|_| AtomicU64::new(0)));
        }
        Self {
            block_map,
            blocks,
            seen_free,
        }
    }
}

struct TargetGrid {
    shards: [TargetShard; TARGET_SHARDS],
}

fn erode_target_wide_sep(
    nb_blocks: &[Option<&WideBlock>; 27],
    active_z: u16,
    active_rows: &[u16; 16],
    cands: &[u64; WIDE_WORDS],
    sf: &[AtomicU64; WIDE_WORDS],
) {
    let mut need_z = 0u32;
    let mut az = active_z;
    while az != 0 {
        let sz = az.trailing_zeros() as usize;
        need_z |= 0b111u32 << sz;
        az &= az - 1;
    }
    let mut ey = [[0u64; 16]; 18];
    let mut ey_z_nz = 0u32;
    for zi in 0usize..18 {
        if (need_z & (1u32 << zi)) != 0 && erode_z_slice_to_ey(nb_blocks, zi, &mut ey[zi]) {
            ey_z_nz |= 1u32 << zi;
        }
    }
    if ey_z_nz == 0 {
        return;
    }

    let mut rem_z = active_z;
    while rem_z != 0 {
        let sz = rem_z.trailing_zeros() as usize;
        rem_z &= rem_z - 1;
        let z_tri = 0b111u32 << sz;
        if (ey_z_nz & z_tri) != z_tri {
            continue;
        }
        let z_base = sz << 4;
        let mut rows = active_rows[sz];
        while rows != 0 {
            let sy = rows.trailing_zeros() as usize;
            rows &= rows - 1;
            let w = z_base | sy;
            let eroded = ey[sz][sy] & ey[sz + 1][sy] & ey[sz + 2][sy] & cands[w];
            if eroded != 0 {
                sf[w].fetch_or(eroded, Ordering::Relaxed);
            }
        }
    }
}

type ShardedSlice = (
    [FastHashMap<u64, usize>; TARGET_SHARDS],
    [Vec<WideBlock>; TARGET_SHARDS],
);

impl TargetGrid {
    fn from_points(
        source: &[LtMapDufoPointXyzi],
        resolution_m: f64,
        num_threads: usize,
    ) -> MapResult<Self> {
        let worker_parts: Vec<ShardedSlice> = if num_threads <= 1 || source.len() < 32_768 {
            let mut maps = std::array::from_fn(|_| fast_map_with_capacity::<u64, usize>(64));
            let mut blks = std::array::from_fn(|_| Vec::with_capacity(64));
            insert_target_sharded(source, resolution_m, &mut maps, &mut blks)?;
            vec![(maps, blks)]
        } else {
            let chunk_sz = source.len().div_ceil(num_threads);
            let parts: Vec<MapResult<ShardedSlice>> = std::thread::scope(|scope| {
                let handles: Vec<_> = source
                    .chunks(chunk_sz)
                    .map(|chunk| {
                        scope.spawn(move || {
                            let mut maps =
                                std::array::from_fn(|_| fast_map_with_capacity::<u64, usize>(64));
                            let mut blks = std::array::from_fn(|_| Vec::with_capacity(64));
                            insert_target_sharded(chunk, resolution_m, &mut maps, &mut blks)?;
                            Ok((maps, blks))
                        })
                    })
                    .collect();
                handles.into_iter().map(|h| h.join().unwrap()).collect()
            });
            let mut ok = Vec::with_capacity(parts.len());
            for p in parts {
                ok.push(p?);
            }
            ok
        };

        let mut per_shard: [Vec<(FastHashMap<u64, usize>, Vec<WideBlock>)>; TARGET_SHARDS] =
            std::array::from_fn(|_| Vec::with_capacity(worker_parts.len()));
        for (maps, blks) in worker_parts {
            for (s, (m, v)) in maps.into_iter().zip(blks.into_iter()).enumerate() {
                per_shard[s].push((m, v));
            }
        }

        let shard_vec: Vec<TargetShard> = if num_threads <= 1 || source.len() < 32_768 {
            per_shard.into_iter().map(TargetShard::from_buckets).collect()
        } else {
            let slots: Vec<Option<Vec<(FastHashMap<u64, usize>, Vec<WideBlock>)>>> =
                per_shard.into_iter().map(Some).collect();
            let next_shard = AtomicUsize::new(0);
            let out: Vec<Option<TargetShard>> = std::array::from_fn::<_, TARGET_SHARDS, _>(|_| None).into();
            let out_mutex = Mutex::new(out);
            let slots_mutex = Mutex::new(slots);
            let merge_threads = num_threads.min(TARGET_SHARDS);
            std::thread::scope(|scope| {
                for _ in 0..merge_threads {
                    let next_ref = &next_shard;
                    let slots_ref = &slots_mutex;
                    let out_ref = &out_mutex;
                    scope.spawn(move || loop {
                        let s = next_ref.fetch_add(1, Ordering::Relaxed);
                        if s >= TARGET_SHARDS {
                            break;
                        }
                        let buckets = slots_ref.lock().unwrap()[s].take().unwrap();
                        let built = TargetShard::from_buckets(buckets);
                        out_ref.lock().unwrap()[s] = Some(built);
                    });
                }
            });
            out_mutex
                .into_inner()
                .unwrap()
                .into_iter()
                .map(Option::unwrap)
                .collect()
        };

        let mut iter = shard_vec.into_iter();
        let shards: [TargetShard; TARGET_SHARDS] =
            std::array::from_fn(|_| iter.next().unwrap());
        Ok(Self { shards })
    }

    fn accumulate_eroded(&self, inflate_unknown: u32, free_grid: &LocalGrid, hit_grid: &LocalGrid) {
        free_grid.for_each_block(|bx, by, bz, free_blk| {
            let bkey = pack_block_key(bx, by, bz);
            let shard = &self.shards[target_shard_idx(bkey)];
            let Some(&tidx_u32) = shard.block_map.get(&bkey) else {
                return;
            };
            let tidx = tidx_u32 as usize;
            let tblk = &shard.blocks[tidx];
            let mut cand_z = free_blk.non_zero_z & tblk.occ_z;
            if cand_z == 0 {
                return;
            }
            let hit_blk = hit_grid.get_block(bx, by, bz);
            let sf = &shard.seen_free[tidx];
            if inflate_unknown == 0 {
                while cand_z != 0 {
                    let sz = cand_z.trailing_zeros() as usize;
                    cand_z &= cand_z - 1;
                    let base = sz << 4;
                    for sy in 0usize..16 {
                        let w = base | sy;
                        let occ = tblk.occ[w];
                        if occ == 0 {
                            continue;
                        }
                        let rem = occ & !sf[w].load(Ordering::Relaxed);
                        if rem == 0 {
                            continue;
                        }
                        let hw = hit_blk.map_or(0, |hb| hb.words[w]);
                        let cand = free_blk.words[w] & !hw & rem;
                        if cand != 0 {
                            sf[w].fetch_or(cand, Ordering::Relaxed);
                        }
                    }
                }
                return;
            }

            let mut active_z = 0u16;
            let mut active_rows = [0u16; 16];
            let mut cands = [0u64; WIDE_WORDS];
            while cand_z != 0 {
                let sz = cand_z.trailing_zeros() as usize;
                cand_z &= cand_z - 1;
                let base = sz << 4;
                let mut rows = 0u16;
                for sy in 0usize..16 {
                    let w = base | sy;
                    let fw = free_blk.words[w];
                    let occ = tblk.occ[w];
                    if (fw & occ) == 0 {
                        continue;
                    }
                    let rem = occ & !sf[w].load(Ordering::Relaxed);
                    if rem == 0 {
                        continue;
                    }
                    let hw = hit_blk.map_or(0, |hb| hb.words[w]);
                    let cand = fw & !hw & rem;
                    if cand != 0 {
                        cands[w] = cand;
                        rows |= 1u16 << sy;
                    }
                }
                if rows != 0 {
                    active_rows[sz] = rows;
                    active_z |= 1u16 << sz;
                }
            }
            if active_z == 0 {
                return;
            }

            let mut nb_blocks: [Option<&WideBlock>; 27] = [None; 27];
            for dz in -1i32..=1 {
                let nbz = bz.wrapping_add(dz as u32);
                for dy in -1i32..=1 {
                    let nby = by.wrapping_add(dy as u32);
                    for dx in -1i32..=1 {
                        let idx = ((dz + 1) * 9 + (dy + 1) * 3 + (dx + 1)) as usize;
                        nb_blocks[idx] = if dx == 0 && dy == 0 && dz == 0 {
                            Some(free_blk)
                        } else {
                            free_grid.get_block(bx.wrapping_add(dx as u32), nby, nbz)
                        };
                    }
                }
            }
            erode_target_wide_sep(&nb_blocks, active_z, &active_rows, &cands, sf);
        });
    }
}

fn insert_target_sharded(
    points: &[LtMapDufoPointXyzi],
    resolution_m: f64,
    maps: &mut [FastHashMap<u64, usize>; TARGET_SHARDS],
    blocks: &mut [Vec<WideBlock>; TARGET_SHARDS],
) -> MapResult<()> {
    let mut cached_bkey = u64::MAX;
    let mut cached_shard = 0usize;
    let mut cached_idx = 0usize;
    let inv_res = 1.0_f64 / resolution_m;
    let half = DUFO_HALF_MAX_VALUE as f64;
    for pt in points {
        let qx = (pt.x as f64) * inv_res;
        let qy = (pt.y as f64) * inv_res;
        let qz = (pt.z as f64) * inv_res;
        if !(qx >= -half && qx < half && qy >= -half && qy < half && qz >= -half && qz < half) {
            return Err(MapError::out_of_range(
                "coordinate exceeds depth-20 DUFOMap range",
            ));
        }
        let kx = (fast_floor_i64(qx) + DUFO_HALF_MAX_VALUE as i64) as u32;
        let ky = (fast_floor_i64(qy) + DUFO_HALF_MAX_VALUE as i64) as u32;
        let kz = (fast_floor_i64(qz) + DUFO_HALF_MAX_VALUE as i64) as u32;
        let bkey = pack_block_key(kx >> 6, ky >> 4, kz >> 4);
        let (shard, idx) = if bkey == cached_bkey {
            (cached_shard, cached_idx)
        } else {
            let s = target_shard_idx(bkey);
            let blks = &mut blocks[s];
            let next_idx = *maps[s].entry(bkey).or_insert_with(|| {
                let i = blks.len();
                blks.push(WideBlock::new_zeroed());
                i
            });
            cached_bkey = bkey;
            cached_shard = s;
            cached_idx = next_idx;
            (s, next_idx)
        };
        blocks[shard][idx].set(kx, ky, kz);
    }
    Ok(())
}

// ============================================================================
// Exact UFOMap Ray Caster (Branchless WideBlock DDA)
// ============================================================================

#[inline(always)]
fn sgn_f32(val: f32) -> i32 {
    (if 0.0_f32 < val { 1 } else { 0 }) - (if val < 0.0_f32 { 1 } else { 0 })
}

#[inline(always)]
fn min_element_index(v: [f32; 3]) -> usize {
    if v[0] <= v[1] {
        if v[0] <= v[2] {
            0
        } else {
            2
        }
    } else if v[1] <= v[2] {
        1
    } else {
        2
    }
}

#[derive(Clone, Copy)]
struct GoalRay {
    goal: [f32; 3],
    goal_key: [u32; 3],
    dir: [f32; 3],
    inv_dir: [f32; 3],
    t_delta: [f32; 3],
    abs_dir_inv_grid: [f32; 3],
    distance: f32,
    step: [i8; 3],
}

/// UFOMap `computeRay` overload 1: marks inflated hit segment `[origin, goal]`.
#[allow(clippy::too_many_arguments)]
fn cast_hit_ray(
    hits: &mut LocalGrid,
    ray: &GoalRay,
    origin: [f32; 3],
    k: [u32; 3],
    voxel_border: [f32; 3],
    half: f32,
) {
    let ddx = ray.goal[0] - origin[0];
    let ddy = ray.goal[1] - origin[1];
    let ddz = ray.goal[2] - origin[2];
    let distance = (ddx * ddx + ddy * ddy + ddz * ddz).sqrt();

    let (mut tmx, tdx, s0) = if ray.step[0] != 0 {
        let tm = (voxel_border[0] + (ray.step[0] as f32) * half) * ray.inv_dir[0];
        let sc = fast_ceil_f32((distance - tm) * ray.abs_dir_inv_grid[0]).max(0.0_f32);
        (tm, ray.t_delta[0], sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let (mut tmy, tdy, s1) = if ray.step[1] != 0 {
        let tm = (voxel_border[1] + (ray.step[1] as f32) * half) * ray.inv_dir[1];
        let sc = fast_ceil_f32((distance - tm) * ray.abs_dir_inv_grid[1]).max(0.0_f32);
        (tm, ray.t_delta[1], sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let (mut tmz, tdz, s2) = if ray.step[2] != 0 {
        let tm = (voxel_border[2] + (ray.step[2] as f32) * half) * ray.inv_dir[2];
        let sc = fast_ceil_f32((distance - tm) * ray.abs_dir_inv_grid[2]).max(0.0_f32);
        (tm, ray.t_delta[2], sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let mut steps = (s0 + s1 + s2) as usize;
    let (mut kx, mut ky, mut kz) = (k[0], k[1], k[2]);
    let (sx, sy, sz) = (
        ray.step[0] as i32 as u32,
        ray.step[1] as i32 as u32,
        ray.step[2] as i32 as u32,
    );

    'blk: loop {
        let blk = hits.get_or_insert_block(kx >> 6, ky >> 4, kz >> 4);
        let mut nz = blk.non_zero_z;
        let (w0, b0) = WideBlock::word_and_bit(kx, ky, kz);
        blk.words[w0] |= 1u64 << b0;
        nz |= 1u16 << (kz & 15);
        while steps > 0 {
            steps -= 1;
            let cx = tmx <= tmy && tmx <= tmz;
            let cy = !cx && (tmy <= tmz);
            let cz = !(cx | cy);
            let px = kx;
            let py = ky;
            let pz = kz;
            kx = px.wrapping_add(0u32.wrapping_sub(u32::from(cx)) & sx);
            ky = py.wrapping_add(0u32.wrapping_sub(u32::from(cy)) & sy);
            kz = pz.wrapping_add(0u32.wrapping_sub(u32::from(cz)) & sz);
            tmx += if cx { tdx } else { 0.0 };
            tmy += if cy { tdy } else { 0.0 };
            tmz += if cz { tdz } else { 0.0 };
            if (((px ^ kx) & !63u32) | (((py ^ ky) | (pz ^ kz)) & !15u32)) != 0 {
                blk.non_zero_z = nz;
                continue 'blk;
            }
            let (w, b) = WideBlock::word_and_bit(kx, ky, kz);
            blk.words[w] |= 1u64 << b;
            nz |= 1u16 << (kz & 15);
        }
        blk.non_zero_z = nz;
        break;
    }
}

#[inline(always)]
fn init_miss_dda(
    ray: &GoalRay,
    voxel_border: [f32; 3],
    half: f32,
    max_distance: f32,
) -> ([f32; 3], [f32; 3], usize) {
    let distance = ray.distance.min(max_distance);
    let step = ray.step;
    let (tmx, tdx, s0) = if step[0] != 0 {
        let tm = (voxel_border[0] + (step[0] as f32) * half) * ray.inv_dir[0];
        let sc = fast_ceil_f32((distance - tm) * ray.abs_dir_inv_grid[0]);
        (tm, ray.t_delta[0], sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let (tmy, tdy, s1) = if step[1] != 0 {
        let tm = (voxel_border[1] + (step[1] as f32) * half) * ray.inv_dir[1];
        let sc = fast_ceil_f32((distance - tm) * ray.abs_dir_inv_grid[1]);
        (tm, ray.t_delta[1], sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let (tmz, tdz, s2) = if step[2] != 0 {
        let tm = (voxel_border[2] + (step[2] as f32) * half) * ray.inv_dir[2];
        let sc = fast_ceil_f32((distance - tm) * ray.abs_dir_inv_grid[2]);
        (tm, ray.t_delta[2], sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    ([tmx, tmy, tmz], [tdx, tdy, tdz], (s0 + s1 + s2).max(0.0_f32) as usize)
}

#[inline(always)]
fn ray_end_in_local(
    misses: &LocalGrid,
    ray: &GoalRay,
    origin: [f32; 3],
    resolution_m: f64,
    max_distance: f32,
    compensate_inflate_unknown: u32,
) -> bool {
    if compensate_inflate_unknown > 1 || ray.distance <= 0.0_f32 || !ray.distance.is_finite() {
        return false;
    }
    if ray.step[0] == 0 && ray.step[1] == 0 && ray.step[2] == 0 {
        return false;
    }
    if max_distance >= ray.distance {
        return misses.is_in_local_margin(ray.goal_key[0], ray.goal_key[1], ray.goal_key[2], 1);
    }
    let ek = [
        to_key_axis_unchecked(origin[0] + ray.dir[0] * max_distance, resolution_m),
        to_key_axis_unchecked(origin[1] + ray.dir[1] * max_distance, resolution_m),
        to_key_axis_unchecked(origin[2] + ray.dir[2] * max_distance, resolution_m),
    ];
    misses.is_in_local_margin(ek[0], ek[1], ek[2], 1)
}

/// Fast in-window scalar DDA: no bounds checks, no overflow map branch, shared slot
/// index for `hits` and `misses` (both reset to the same `origin_key`).
#[allow(clippy::too_many_arguments)]
fn cast_miss_ray_local(
    misses: &mut LocalGrid,
    hits: &LocalGrid,
    ray: &GoalRay,
    origin_key: [u32; 3],
    origin_border: [f32; 3],
    half: f32,
    max_distance: f32,
    compensate_inflate_unknown: u32,
    ray_passthrough_hits: bool,
) {
    let (t_init, td, mut steps) = init_miss_dda(ray, origin_border, half, max_distance);
    let (mut tmx, mut tmy, mut tmz) = (t_init[0], t_init[1], t_init[2]);
    let (tdx, tdy, tdz) = (td[0], td[1], td[2]);
    let (mut kx, mut ky, mut kz) = (origin_key[0], origin_key[1], origin_key[2]);
    let (sx, sy, sz) = (
        ray.step[0] as i32 as u32,
        ray.step[1] as i32 as u32,
        ray.step[2] as i32 as u32,
    );

    let has_x = ray.step[0] != 0;
    let sx_pos = ray.step[0] > 0;

    if ray_passthrough_hits {
        'pass: loop {
            let slot = misses.slot_unchecked(kx >> 6, ky >> 4, kz >> 4);
            let blk = misses.get_or_insert_by_slot(slot);
            let mut nz = blk.non_zero_z;
            let mut w = (((kz & 15) << 4) | (ky & 15)) as usize;
            let mut bit = 1u64 << (kx & 63);
            let mut acc = bit;
            nz |= 1u16 << (kz & 15);
            let mut t_yz = if tmy <= tmz { tmy } else { tmz };
            while steps > 0 {
                if has_x && tmx <= t_yz {
                    while steps > 0 && tmx <= t_yz {
                        steps -= 1;
                        tmx += tdx;
                        kx = kx.wrapping_add(sx);
                        bit = if sx_pos { bit << 1 } else { bit >> 1 };
                        if bit == 0 {
                            blk.words[w] |= acc;
                            blk.non_zero_z = nz;
                            continue 'pass;
                        }
                        acc |= bit;
                    }
                    if steps == 0 {
                        break;
                    }
                }
                blk.words[w] |= acc;
                steps -= 1;
                if tmy <= tmz {
                    let py = ky;
                    ky = py.wrapping_add(sy);
                    tmy += tdy;
                    if ((py ^ ky) & !15u32) != 0 {
                        blk.non_zero_z = nz;
                        continue 'pass;
                    }
                    w = (((kz & 15) << 4) | (ky & 15)) as usize;
                } else {
                    let pz = kz;
                    kz = pz.wrapping_add(sz);
                    tmz += tdz;
                    if ((pz ^ kz) & !15u32) != 0 {
                        blk.non_zero_z = nz;
                        continue 'pass;
                    }
                    w = (((kz & 15) << 4) | (ky & 15)) as usize;
                    nz |= 1u16 << (kz & 15);
                }
                acc = bit;
                t_yz = if tmy <= tmz { tmy } else { tmz };
            }
            blk.words[w] |= acc;
            blk.non_zero_z = nz;
            break;
        }
    } else {
        'ray: loop {
            let slot = misses.slot_unchecked(kx >> 6, ky >> 4, kz >> 4);
            let hit_blk = hits.get_block_by_slot(slot);
            let blk = misses.get_or_insert_by_slot(slot);
            let mut nz = blk.non_zero_z;
            let mut w = (((kz & 15) << 4) | (ky & 15)) as usize;
            let mut bit = 1u64 << (kx & 63);
            let mut acc = bit;
            nz |= 1u16 << (kz & 15);
            let mut t_yz = if tmy <= tmz { tmy } else { tmz };
            if let Some(hb) = hit_blk {
                let mut hw = hb.words[w];
                while steps > 0 {
                    if has_x && tmx <= t_yz {
                        while steps > 0 && tmx <= t_yz {
                            if (hw & bit) != 0 {
                                blk.words[w] |= acc;
                                blk.non_zero_z = nz;
                                break 'ray;
                            }
                            steps -= 1;
                            tmx += tdx;
                            kx = kx.wrapping_add(sx);
                            bit = if sx_pos { bit << 1 } else { bit >> 1 };
                            if bit == 0 {
                                blk.words[w] |= acc;
                                blk.non_zero_z = nz;
                                continue 'ray;
                            }
                            acc |= bit;
                        }
                        if steps == 0 {
                            break;
                        }
                    }
                    if (hw & bit) != 0 {
                        blk.words[w] |= acc;
                        blk.non_zero_z = nz;
                        break 'ray;
                    }
                    blk.words[w] |= acc;
                    steps -= 1;
                    if tmy <= tmz {
                        let py = ky;
                        ky = py.wrapping_add(sy);
                        tmy += tdy;
                        if ((py ^ ky) & !15u32) != 0 {
                            blk.non_zero_z = nz;
                            continue 'ray;
                        }
                        w = (((kz & 15) << 4) | (ky & 15)) as usize;
                    } else {
                        let pz = kz;
                        kz = pz.wrapping_add(sz);
                        tmz += tdz;
                        if ((pz ^ kz) & !15u32) != 0 {
                            blk.non_zero_z = nz;
                            continue 'ray;
                        }
                        w = (((kz & 15) << 4) | (ky & 15)) as usize;
                        nz |= 1u16 << (kz & 15);
                    }
                    acc = bit;
                    hw = hb.words[w];
                    t_yz = if tmy <= tmz { tmy } else { tmz };
                }
            } else {
                while steps > 0 {
                    if has_x && tmx <= t_yz {
                        while steps > 0 && tmx <= t_yz {
                            steps -= 1;
                            tmx += tdx;
                            kx = kx.wrapping_add(sx);
                            bit = if sx_pos { bit << 1 } else { bit >> 1 };
                            if bit == 0 {
                                blk.words[w] |= acc;
                                blk.non_zero_z = nz;
                                continue 'ray;
                            }
                            acc |= bit;
                        }
                        if steps == 0 {
                            break;
                        }
                    }
                    blk.words[w] |= acc;
                    steps -= 1;
                    if tmy <= tmz {
                        let py = ky;
                        ky = py.wrapping_add(sy);
                        tmy += tdy;
                        if ((py ^ ky) & !15u32) != 0 {
                            blk.non_zero_z = nz;
                            continue 'ray;
                        }
                        w = (((kz & 15) << 4) | (ky & 15)) as usize;
                    } else {
                        let pz = kz;
                        kz = pz.wrapping_add(sz);
                        tmz += tdz;
                        if ((pz ^ kz) & !15u32) != 0 {
                            blk.non_zero_z = nz;
                            continue 'ray;
                        }
                        w = (((kz & 15) << 4) | (ky & 15)) as usize;
                        nz |= 1u16 << (kz & 15);
                    }
                    acc = bit;
                    t_yz = if tmy <= tmz { tmy } else { tmz };
                }
            }
            blk.words[w] |= acc;
            blk.non_zero_z = nz;
            break;
        }
    }

    if compensate_inflate_unknown > 0 {
        let mut k = [kx, ky, kz];
        let mut t_max = [tmx, tmy, tmz];
        let t_delta = [tdx, tdy, tdz];
        let last = k;
        let mut advance_dim = 0usize;
        let mut slot = misses.slot_unchecked(k[0] >> 6, k[1] >> 4, k[2] >> 4);
        while last[advance_dim].abs_diff(k[advance_dim]) != compensate_inflate_unknown {
            advance_dim = min_element_index(t_max);
            if ray.step[advance_dim] == 0 {
                break;
            }
            let prev = k[advance_dim];
            let next = prev.wrapping_add(ray.step[advance_dim] as i32 as u32);
            k[advance_dim] = next;
            t_max[advance_dim] += t_delta[advance_dim];
            let mask = if advance_dim == 0 { !63u32 } else { !15u32 };
            if ((prev ^ next) & mask) != 0 {
                slot = misses.slot_unchecked(k[0] >> 6, k[1] >> 4, k[2] >> 4);
            }
            misses.get_or_insert_by_slot(slot).set(k[0], k[1], k[2]);
        }
    }
}

/// UFOMap `computeRay` overload 2: marks free-space ray from `origin` toward `goal`
/// using branchless `WideBlock` 3D DDA and direct L1-resident bit writes.
#[allow(clippy::too_many_arguments)]
fn cast_miss_ray(
    misses: &mut LocalGrid,
    hits: &LocalGrid,
    ray: &GoalRay,
    mut k: [u32; 3],
    voxel_border: [f32; 3],
    half: f32,
    max_distance: f32,
    compensate_inflate_unknown: u32,
    ray_passthrough_hits: bool,
) {
    if ray.distance <= 0.0_f32 || !ray.distance.is_finite() {
        return;
    }
    let distance = ray.distance.min(max_distance);
    let step = ray.step;
    if step[0] == 0 && step[1] == 0 && step[2] == 0 {
        return;
    }

    let (mut tmx, tdx, s0) = if step[0] != 0 {
        let tm = (voxel_border[0] + (step[0] as f32) * half) * ray.inv_dir[0];
        let sc = fast_ceil_f32((distance - tm) * ray.abs_dir_inv_grid[0]);
        (tm, ray.t_delta[0], sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let (mut tmy, tdy, s1) = if step[1] != 0 {
        let tm = (voxel_border[1] + (step[1] as f32) * half) * ray.inv_dir[1];
        let sc = fast_ceil_f32((distance - tm) * ray.abs_dir_inv_grid[1]);
        (tm, ray.t_delta[1], sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let (mut tmz, tdz, s2) = if step[2] != 0 {
        let tm = (voxel_border[2] + (step[2] as f32) * half) * ray.inv_dir[2];
        let sc = fast_ceil_f32((distance - tm) * ray.abs_dir_inv_grid[2]);
        (tm, ray.t_delta[2], sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let mut steps = (s0 + s1 + s2).max(0.0_f32) as usize;
    let (mut kx, mut ky, mut kz) = (k[0], k[1], k[2]);
    let (sx, sy, sz) = (
        step[0] as i32 as u32,
        step[1] as i32 as u32,
        step[2] as i32 as u32,
    );

    if ray_passthrough_hits {
        'pass: loop {
            let blk = misses.get_or_insert_block(kx >> 6, ky >> 4, kz >> 4);
            let mut nz = blk.non_zero_z;
            let (w0, b0) = WideBlock::word_and_bit(kx, ky, kz);
            blk.words[w0] |= 1u64 << b0;
            nz |= 1u16 << (kz & 15);
            while steps > 0 {
                steps -= 1;
                let cx = tmx <= tmy && tmx <= tmz;
                let cy = !cx && (tmy <= tmz);
                let cz = !(cx | cy);
                let px = kx;
                let py = ky;
                let pz = kz;
                kx = px.wrapping_add(0u32.wrapping_sub(u32::from(cx)) & sx);
                ky = py.wrapping_add(0u32.wrapping_sub(u32::from(cy)) & sy);
                kz = pz.wrapping_add(0u32.wrapping_sub(u32::from(cz)) & sz);
                tmx += if cx { tdx } else { 0.0 };
                tmy += if cy { tdy } else { 0.0 };
                tmz += if cz { tdz } else { 0.0 };
                if (((px ^ kx) & !63u32) | (((py ^ ky) | (pz ^ kz)) & !15u32)) != 0 {
                    blk.non_zero_z = nz;
                    continue 'pass;
                }
                let (w, b) = WideBlock::word_and_bit(kx, ky, kz);
                blk.words[w] |= 1u64 << b;
                nz |= 1u16 << (kz & 15);
            }
            blk.non_zero_z = nz;
            break;
        }
    } else {
        'ray: loop {
            let (bx, by, bz) = (kx >> 6, ky >> 4, kz >> 4);
            let hit_blk = hits.get_block(bx, by, bz);
            let blk = misses.get_or_insert_block(bx, by, bz);
            let mut nz = blk.non_zero_z;
            let (mut w, mut b) = WideBlock::word_and_bit(kx, ky, kz);
            let mut bit = 1u64 << b;
            blk.words[w] |= bit;
            nz |= 1u16 << (kz & 15);
            if let Some(hb) = hit_blk {
                while steps > 0 {
                    if (hb.words[w] & bit) != 0 {
                        blk.non_zero_z = nz;
                        break 'ray;
                    }
                    steps -= 1;
                    let cx = tmx <= tmy && tmx <= tmz;
                    let cy = !cx && (tmy <= tmz);
                    let cz = !(cx | cy);
                    let px = kx;
                    let py = ky;
                    let pz = kz;
                    kx = px.wrapping_add(0u32.wrapping_sub(u32::from(cx)) & sx);
                    ky = py.wrapping_add(0u32.wrapping_sub(u32::from(cy)) & sy);
                    kz = pz.wrapping_add(0u32.wrapping_sub(u32::from(cz)) & sz);
                    tmx += if cx { tdx } else { 0.0 };
                    tmy += if cy { tdy } else { 0.0 };
                    tmz += if cz { tdz } else { 0.0 };
                    if (((px ^ kx) & !63u32) | (((py ^ ky) | (pz ^ kz)) & !15u32)) != 0 {
                        blk.non_zero_z = nz;
                        continue 'ray;
                    }
                    let nb = WideBlock::word_and_bit(kx, ky, kz);
                    w = nb.0;
                    b = nb.1;
                    bit = 1u64 << b;
                    blk.words[w] |= bit;
                    nz |= 1u16 << (kz & 15);
                }
            } else {
                while steps > 0 {
                    steps -= 1;
                    let cx = tmx <= tmy && tmx <= tmz;
                    let cy = !cx && (tmy <= tmz);
                    let cz = !(cx | cy);
                    let px = kx;
                    let py = ky;
                    let pz = kz;
                    kx = px.wrapping_add(0u32.wrapping_sub(u32::from(cx)) & sx);
                    ky = py.wrapping_add(0u32.wrapping_sub(u32::from(cy)) & sy);
                    kz = pz.wrapping_add(0u32.wrapping_sub(u32::from(cz)) & sz);
                    tmx += if cx { tdx } else { 0.0 };
                    tmy += if cy { tdy } else { 0.0 };
                    tmz += if cz { tdz } else { 0.0 };
                    if (((px ^ kx) & !63u32) | (((py ^ ky) | (pz ^ kz)) & !15u32)) != 0 {
                        blk.non_zero_z = nz;
                        continue 'ray;
                    }
                    let (nw, nb) = WideBlock::word_and_bit(kx, ky, kz);
                    blk.words[nw] |= 1u64 << nb;
                    nz |= 1u16 << (kz & 15);
                }
            }
            blk.non_zero_z = nz;
            break;
        }
    }

    if compensate_inflate_unknown > 0 {
        k = [kx, ky, kz];
        let mut t_max = [tmx, tmy, tmz];
        let t_delta = [tdx, tdy, tdz];
        let last = k;
        let mut advance_dim = 0usize;
        'comp: loop {
            let blk = misses.get_or_insert_block(k[0] >> 6, k[1] >> 4, k[2] >> 4);
            while last[advance_dim].abs_diff(k[advance_dim]) != compensate_inflate_unknown {
                advance_dim = min_element_index(t_max);
                if step[advance_dim] == 0 {
                    break 'comp;
                }
                let prev = k[advance_dim];
                let next = prev.wrapping_add(step[advance_dim] as i32 as u32);
                k[advance_dim] = next;
                t_max[advance_dim] += t_delta[advance_dim];
                let mask = if advance_dim == 0 { !63u32 } else { !15u32 };
                if ((prev ^ next) & mask) != 0 {
                    misses
                        .get_or_insert_block(k[0] >> 6, k[1] >> 4, k[2] >> 4)
                        .set(k[0], k[1], k[2]);
                    continue 'comp;
                }
                blk.set(k[0], k[1], k[2]);
            }
            break;
        }
    }
}

// ============================================================================
// Per-Scan Scratch & DUFOMap Accumulator
// ============================================================================

struct ScanScratch {
    goal_seen: LocalGrid,
    goal_rays: Vec<GoalRay>,
    hits: LocalGrid,
    misses: LocalGrid,
}

impl ScanScratch {
    fn new() -> Self {
        Self {
            goal_seen: LocalGrid::new(),
            goal_rays: Vec::new(),
            hits: LocalGrid::new(),
            misses: LocalGrid::new(),
        }
    }

    fn build_goal_rays(
        &mut self,
        cfg: &ValidatedConfig,
        scan: &[LtMapDufoPointXyzi],
        xform: &PoseTransform,
        origin: [f32; 3],
        origin_key: [u32; 3],
    ) -> MapResult<()> {
        let min_range_sq = cfg.min_range_m * cfg.min_range_m;
        let res = cfg.resolution_m;
        let inv_res = 1.0_f64 / res;
        let half_max = DUFO_HALF_MAX_VALUE as f64;
        let grid_size = res as f32;
        let inv_grid = 1.0_f32 / grid_size;
        self.goal_seen.reset(origin_key);
        self.goal_rays.clear();
        self.goal_rays.reserve(scan.len());
        for pt in scan {
            let world = xform.apply_xyz(pt.x, pt.y, pt.z);
            if !world[0].is_finite() || !world[1].is_finite() || !world[2].is_finite() {
                return Err(MapError::invalid_arg("transformed scan point is non-finite"));
            }
            let dx = world[0] - origin[0];
            let dy = world[1] - origin[1];
            let dz = world[2] - origin[2];
            if dx * dx + dy * dy + dz * dz >= min_range_sq {
                let qx = (world[0] as f64) * inv_res;
                let qy = (world[1] as f64) * inv_res;
                let qz = (world[2] as f64) * inv_res;
                if !(qx >= -half_max
                    && qx < half_max
                    && qy >= -half_max
                    && qy < half_max
                    && qz >= -half_max
                    && qz < half_max)
                {
                    return Err(MapError::out_of_range(
                        "coordinate exceeds depth-20 DUFOMap range",
                    ));
                }
                let kx = (fast_floor_i64(qx) + DUFO_HALF_MAX_VALUE as i64) as u32;
                let ky = (fast_floor_i64(qy) + DUFO_HALF_MAX_VALUE as i64) as u32;
                let kz = (fast_floor_i64(qz) + DUFO_HALF_MAX_VALUE as i64) as u32;
                if self.goal_seen.test_and_set(kx, ky, kz) {
                    let goal = [
                        to_coord_axis(kx, res),
                        to_coord_axis(ky, res),
                        to_coord_axis(kz, res),
                    ];
                    let gdx = goal[0] - origin[0];
                    let gdy = goal[1] - origin[1];
                    let gdz = goal[2] - origin[2];
                    let distance = (gdx * gdx + gdy * gdy + gdz * gdz).sqrt();
                    if distance > 0.0_f32 && distance.is_finite() {
                        let inv_d = 1.0_f32 / distance;
                        let dir = [gdx * inv_d, gdy * inv_d, gdz * inv_d];
                        let step = [
                            sgn_f32(dir[0]) as i8,
                            sgn_f32(dir[1]) as i8,
                            sgn_f32(dir[2]) as i8,
                        ];
                        let mut inv_dir = [0.0_f32; 3];
                        let mut t_delta = [f32::MAX; 3];
                        let mut abs_dir_inv_grid = [0.0_f32; 3];
                        for a in 0..3 {
                            if step[a] != 0 {
                                let id = 1.0_f32 / dir[a];
                                inv_dir[a] = id;
                                t_delta[a] = grid_size * id.abs();
                                abs_dir_inv_grid[a] = dir[a].abs() * inv_grid;
                            }
                        }
                        self.goal_rays.push(GoalRay {
                            goal,
                            goal_key: [kx, ky, kz],
                            dir,
                            inv_dir,
                            t_delta,
                            abs_dir_inv_grid,
                            distance,
                            step,
                        });
                    }
                }
            }
        }
        Ok(())
    }

    fn prepare_scan_grids(
        &mut self,
        cfg: &ValidatedConfig,
        scan: &[LtMapDufoPointXyzi],
        pose: &LtMapDufoPose,
        sensor_origin: [f32; 3],
    ) -> MapResult<Option<([f32; 3], [u32; 3], [f32; 3])>> {
        let xform = PoseTransform::from_pose(pose);
        let origin = xform.apply_xyz(sensor_origin[0], sensor_origin[1], sensor_origin[2]);
        if !origin[0].is_finite() || !origin[1].is_finite() || !origin[2].is_finite() {
            return Err(MapError::invalid_arg(
                "transformed sensor origin is non-finite",
            ));
        }
        if scan.is_empty() {
            return Ok(None);
        }

        let origin_key = to_key(cfg.resolution_m, origin[0], origin[1], origin[2])?;
        let origin_border = [
            to_coord_axis(origin_key[0], cfg.resolution_m) - origin[0],
            to_coord_axis(origin_key[1], cfg.resolution_m) - origin[1],
            to_coord_axis(origin_key[2], cfg.resolution_m) - origin[2],
        ];
        self.build_goal_rays(cfg, scan, &xform, origin, origin_key)?;
        if self.goal_rays.is_empty() {
            return Ok(None);
        }

        self.hits.reset(origin_key);
        self.misses.reset(origin_key);
        let half = (cfg.resolution_m as f32) * 0.5_f32;

        // Pass 1: Inflate hits along `[goal - dir * inflate_hits_dist, goal]`.
        for ray in &self.goal_rays {
            if cfg.min_range_m > ray.distance {
                continue;
            }
            let hit_origin = [
                ray.goal[0] - ray.dir[0] * cfg.inflate_hits_dist_m,
                ray.goal[1] - ray.dir[1] * cfg.inflate_hits_dist_m,
                ray.goal[2] - ray.dir[2] * cfg.inflate_hits_dist_m,
            ];
            let hk = [
                to_key_axis_unchecked(hit_origin[0], cfg.resolution_m),
                to_key_axis_unchecked(hit_origin[1], cfg.resolution_m),
                to_key_axis_unchecked(hit_origin[2], cfg.resolution_m),
            ];
            let hborder = [
                to_coord_axis(hk[0], cfg.resolution_m) - hit_origin[0],
                to_coord_axis(hk[1], cfg.resolution_m) - hit_origin[1],
                to_coord_axis(hk[2], cfg.resolution_m) - hit_origin[2],
            ];
            cast_hit_ray(&mut self.hits, ray, hit_origin, hk, hborder, half);
        }

        Ok(Some((origin, origin_key, origin_border)))
    }

    fn cast_all_miss_rays(
        &mut self,
        cfg: &ValidatedConfig,
        origin: [f32; 3],
        origin_key: [u32; 3],
        origin_border: [f32; 3],
    ) {
        let half = (cfg.resolution_m as f32) * 0.5_f32;
        for ray in &self.goal_rays {
            if ray_end_in_local(
                &self.misses,
                ray,
                origin,
                cfg.resolution_m,
                cfg.max_distance,
                cfg.compensate_inflate_unknown,
            ) {
                cast_miss_ray_local(
                    &mut self.misses,
                    &self.hits,
                    ray,
                    origin_key,
                    origin_border,
                    half,
                    cfg.max_distance,
                    cfg.compensate_inflate_unknown,
                    cfg.ray_passthrough_hits,
                );
            } else {
                cast_miss_ray(
                    &mut self.misses,
                    &self.hits,
                    ray,
                    origin_key,
                    origin_border,
                    half,
                    cfg.max_distance,
                    cfg.compensate_inflate_unknown,
                    cfg.ray_passthrough_hits,
                );
            }
        }
    }

    fn integrate_single_scan(
        &mut self,
        cfg: &ValidatedConfig,
        scan: &[LtMapDufoPointXyzi],
        pose: &LtMapDufoPose,
        sensor_origin: [f32; 3],
        seen_free: &mut FastHashMap<u64, WideBlock>,
    ) -> MapResult<()> {
        let Some((origin, origin_key, origin_border)) =
            self.prepare_scan_grids(cfg, scan, pose, sensor_origin)?
        else {
            return Ok(());
        };
        self.cast_all_miss_rays(cfg, origin, origin_key, origin_border);
        accumulate_eroded_local(cfg.inflate_unknown, &self.misses, &self.hits, seen_free);
        Ok(())
    }

    fn integrate_into_target(
        &mut self,
        cfg: &ValidatedConfig,
        scan: &[LtMapDufoPointXyzi],
        pose: &LtMapDufoPose,
        sensor_origin: [f32; 3],
        target: &TargetGrid,
    ) -> MapResult<()> {
        let Some((origin, origin_key, origin_border)) =
            self.prepare_scan_grids(cfg, scan, pose, sensor_origin)?
        else {
            return Ok(());
        };
        self.cast_all_miss_rays(cfg, origin, origin_key, origin_border);
        target.accumulate_eroded(cfg.inflate_unknown, &self.misses, &self.hits);
        Ok(())
    }
}

#[derive(Clone, Copy, Debug)]
struct ValidatedConfig {
    resolution_m: f64,
    max_distance: f32,
    min_range_m: f32,
    inflate_hits_dist_m: f32,
    inflate_unknown: u32,
    compensate_inflate_unknown: u32,
    ray_passthrough_hits: bool,
    num_threads: usize,
}

impl ValidatedConfig {
    fn from_raw(cfg: &LtMapDufoConfig) -> MapResult<Self> {
        if !cfg.resolution_m.is_finite() || cfg.resolution_m <= 0.0 {
            return Err(MapError::invalid_arg(
                "voxel resolution must be finite and positive",
            ));
        }
        if !cfg.max_range_m.is_finite()
            || (cfg.max_range_m <= 0.0_f32 && cfg.max_range_m != -1.0_f32)
        {
            return Err(MapError::invalid_arg(
                "max_range_m must be positive or -1",
            ));
        }
        if !cfg.min_range_m.is_finite() || cfg.min_range_m < 0.0_f32 {
            return Err(MapError::invalid_arg(
                "min_range_m must be finite and non-negative",
            ));
        }
        if !cfg.inflate_hits_dist_m.is_finite() || cfg.inflate_hits_dist_m < 0.0_f32 {
            return Err(MapError::invalid_arg(
                "inflate_hits_dist_m must be finite and non-negative",
            ));
        }
        let max_distance = if cfg.max_range_m > 0.0_f32 {
            cfg.max_range_m
        } else {
            f32::MAX
        };
        let compensate_inflate_unknown = if cfg.inflate_unknown_compensation != 0 {
            cfg.inflate_unknown
        } else {
            0
        };
        Ok(Self {
            resolution_m: cfg.resolution_m,
            max_distance,
            min_range_m: cfg.min_range_m,
            inflate_hits_dist_m: cfg.inflate_hits_dist_m,
            inflate_unknown: cfg.inflate_unknown,
            compensate_inflate_unknown,
            ray_passthrough_hits: cfg.ray_passthrough_hits != 0,
            num_threads: resolve_thread_count(cfg.num_threads as usize),
        })
    }

    fn matches_cache(&self, other: &ValidatedConfig) -> bool {
        self.resolution_m == other.resolution_m
            && self.max_distance == other.max_distance
            && self.min_range_m == other.min_range_m
            && self.inflate_hits_dist_m == other.inflate_hits_dist_m
            && self.inflate_unknown == other.inflate_unknown
            && self.compensate_inflate_unknown == other.compensate_inflate_unknown
            && self.ray_passthrough_hits == other.ray_passthrough_hits
    }
}

fn resolve_thread_count(requested: usize) -> usize {
    if requested > 0 {
        return requested.clamp(1, 32);
    }
    let avail = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(4);
    avail.clamp(2, 12)
}

// ============================================================================
// Verified Sparse Seen-Free Cache (`dufo_cache.bin`, magic `LTDUFO03`)
// ============================================================================

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DufoPatchSpan {
    pub len: u32,
    pub first_world: [f32; 3],
    pub last_world: [f32; 3],
}

#[derive(Clone)]
pub struct DufoGridSnapshot {
    cfg: ValidatedConfig,
    seen_free: FastHashMap<u64, WideBlock>,
}

#[inline(always)]
fn mix64(mut x: u64) -> u64 {
    x ^= x >> 30;
    x = x.wrapping_mul(0xbf58_476d_1ce4_e5b9);
    x ^= x >> 27;
    x = x.wrapping_mul(0x94d0_49bb_1331_11eb);
    x ^ (x >> 31)
}

/// Computes a format-stable digest over ordered `(patch_name, pose)` entries
/// quantized to 1e-6 (immune to ASCII float formatting, sensitive to >= 1 um/urad).
pub fn compute_poses_digest(poses: &[(&str, LtMapDufoPose)]) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325_u64;
    let feed = |state: &mut u64, v: u64| {
        *state = mix64(*state ^ v);
    };
    let feed_f64 = |state: &mut u64, v: f64| {
        if v.is_finite() {
            feed(state, (v * 1e6).round() as i64 as u64);
        } else {
            feed(state, u64::MAX);
            feed(state, v.to_bits());
        }
    };
    feed(&mut h, poses.len() as u64);
    for &(name, p) in poses {
        feed(&mut h, name.len() as u64);
        for chunk in name.as_bytes().chunks(8) {
            let mut buf = [0u8; 8];
            buf[..chunk.len()].copy_from_slice(chunk);
            feed(&mut h, u64::from_le_bytes(buf));
        }
        feed_f64(&mut h, p.tx);
        feed_f64(&mut h, p.ty);
        feed_f64(&mut h, p.tz);
        feed_f64(&mut h, p.qw);
        feed_f64(&mut h, p.qx);
        feed_f64(&mut h, p.qy);
        feed_f64(&mut h, p.qz);
    }
    h
}

/// Computes a fast digest over `len` and up to 64 evenly strided XYZ samples.
pub fn compute_sample_digest_fn<F: Fn(usize) -> [f32; 3]>(len: usize, get: F) -> u64 {
    let mut h = mix64(0xcbf2_9ce4_8422_2325_u64 ^ (len as u64));
    if len == 0 {
        return h;
    }
    let samples = len.min(64);
    for k in 0..samples {
        let idx = (k * len) / samples;
        let p = get(idx);
        let packed = (p[0].to_bits() as u64) | ((p[1].to_bits() as u64) << 32);
        h = mix64(h ^ packed);
        h = mix64(h ^ (p[2].to_bits() as u64));
    }
    h
}

pub fn compute_sample_digest(points: &[LtMapDufoPointXyzi]) -> u64 {
    compute_sample_digest_fn(points.len(), |i| [points[i].x, points[i].y, points[i].z])
}

/// Reusable block-cached cursor over a `DufoGridSnapshot` for fast sequential point queries.
pub struct DufoGridCursor<'a> {
    seen_free: &'a FastHashMap<u64, WideBlock>,
    inv_res: f64,
    cached_bkey: u64,
    cached_blk: Option<&'a WideBlock>,
}

impl<'a> DufoGridCursor<'a> {
    #[inline(always)]
    pub fn eval(&mut self, x: f32, y: f32, z: f32) -> bool {
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return false;
        }
        let half = DUFO_HALF_MAX_VALUE as f64;
        let qx = (x as f64) * self.inv_res;
        let qy = (y as f64) * self.inv_res;
        let qz = (z as f64) * self.inv_res;
        if !(qx >= -half && qx < half && qy >= -half && qy < half && qz >= -half && qz < half) {
            return false;
        }
        let kx = (fast_floor_i64(qx) + DUFO_HALF_MAX_VALUE as i64) as u32;
        let ky = (fast_floor_i64(qy) + DUFO_HALF_MAX_VALUE as i64) as u32;
        let kz = (fast_floor_i64(qz) + DUFO_HALF_MAX_VALUE as i64) as u32;
        let bkey = pack_block_key(kx >> 6, ky >> 4, kz >> 4);
        if bkey != self.cached_bkey {
            self.cached_bkey = bkey;
            self.cached_blk = self.seen_free.get(&bkey);
        }
        self.cached_blk.is_some_and(|blk| blk.test(kx, ky, kz))
    }
}

impl DufoGridSnapshot {
    pub fn block_count(&self) -> usize {
        self.seen_free.len()
    }

    #[inline(always)]
    pub fn cursor(&self) -> DufoGridCursor<'_> {
        DufoGridCursor {
            seen_free: &self.seen_free,
            inv_res: 1.0_f64 / self.cfg.resolution_m,
            cached_bkey: u64::MAX,
            cached_blk: None,
        }
    }

    #[inline(always)]
    pub fn eval_point_free(&self, x: f32, y: f32, z: f32) -> bool {
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return false;
        }
        let inv_res = 1.0_f64 / self.cfg.resolution_m;
        let half = DUFO_HALF_MAX_VALUE as f64;
        let qx = (x as f64) * inv_res;
        let qy = (y as f64) * inv_res;
        let qz = (z as f64) * inv_res;
        if !(qx >= -half && qx < half && qy >= -half && qy < half && qz >= -half && qz < half) {
            return false;
        }
        let kx = (fast_floor_i64(qx) + DUFO_HALF_MAX_VALUE as i64) as u32;
        let ky = (fast_floor_i64(qy) + DUFO_HALF_MAX_VALUE as i64) as u32;
        let kz = (fast_floor_i64(qz) + DUFO_HALF_MAX_VALUE as i64) as u32;
        self.seen_free
            .get(&pack_block_key(kx >> 6, ky >> 4, kz >> 4))
            .is_some_and(|blk| blk.test(kx, ky, kz))
    }

    pub fn write_mask_cache(
        &self,
        path: &Path,
        sensor_origin: [f32; 3],
        poses_digest: u64,
        spans: &[DufoPatchSpan],
        sample_digest: u64,
        mask_bytes: &[u8],
    ) -> MapResult<()> {
        self.write_mask_cache_full(
            path,
            sensor_origin,
            poses_digest,
            spans,
            sample_digest,
            mask_bytes,
            None,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn write_mask_cache_full(
        &self,
        path: &Path,
        sensor_origin: [f32; 3],
        poses_digest: u64,
        spans: &[DufoPatchSpan],
        sample_digest: u64,
        mask_bytes: &[u8],
        under_floor: Option<(&UnderFloorStats, &[u32])>,
    ) -> MapResult<()> {
        let total_points: u64 = spans.iter().map(|s| s.len as u64).sum();
        let expected_bytes = ((total_points as usize) + 7) / 8;
        if mask_bytes.len() != expected_bytes {
            return Err(MapError::invalid_arg(
                "dufo mask cache byte length does not match total_points",
            ));
        }
        let file = File::create(path)
            .map_err(|e| MapError::io(format!("failed to create dufo cache: {e}")))?;
        let mut w = BufWriter::with_capacity(256 * 1024, file);
        let io_err = |e: std::io::Error| MapError::io(format!("failed to write dufo cache: {e}"));

        w.write_all(DUFO_CACHE_MAGIC).map_err(io_err)?;
        w.write_all(&self.cfg.resolution_m.to_le_bytes()).map_err(io_err)?;
        w.write_all(&self.cfg.max_distance.to_le_bytes()).map_err(io_err)?;
        w.write_all(&self.cfg.min_range_m.to_le_bytes()).map_err(io_err)?;
        w.write_all(&self.cfg.inflate_hits_dist_m.to_le_bytes()).map_err(io_err)?;
        w.write_all(&self.cfg.inflate_unknown.to_le_bytes()).map_err(io_err)?;
        w.write_all(&self.cfg.compensate_inflate_unknown.to_le_bytes()).map_err(io_err)?;
        w.write_all(&[
            u8::from(self.cfg.ray_passthrough_hits),
            u8::from(under_floor.is_some()),
            0,
            0,
        ])
        .map_err(io_err)?;
        for &c in &sensor_origin {
            w.write_all(&c.to_le_bytes()).map_err(io_err)?;
        }
        w.write_all(&(spans.len() as u64).to_le_bytes()).map_err(io_err)?;
        w.write_all(&total_points.to_le_bytes()).map_err(io_err)?;
        w.write_all(&poses_digest.to_le_bytes()).map_err(io_err)?;
        w.write_all(&sample_digest.to_le_bytes()).map_err(io_err)?;
        if let Some((uf, uf_indices)) = under_floor {
            let reason_bytes = uf.skip_reason.as_bytes();
            let reason_len = reason_bytes.len().min(u16::MAX as usize);
            w.write_all(&[u8::from(uf.evaluated)]).map_err(io_err)?;
            w.write_all(&(reason_len as u16).to_le_bytes()).map_err(io_err)?;
            w.write_all(&reason_bytes[..reason_len]).map_err(io_err)?;
            w.write_all(&(uf.frames as u64).to_le_bytes()).map_err(io_err)?;
            w.write_all(&(uf.floor_frames as u64).to_le_bytes()).map_err(io_err)?;
            w.write_all(&uf.sensor_height_m.to_le_bytes()).map_err(io_err)?;
            w.write_all(&uf.candidates.to_le_bytes()).map_err(io_err)?;
            w.write_all(&uf.removed.to_le_bytes()).map_err(io_err)?;
            w.write_all(&(uf_indices.len() as u64).to_le_bytes()).map_err(io_err)?;
            let mut idx_buf = Vec::with_capacity(uf_indices.len().min(4096) * 4);
            for chunk in uf_indices.chunks(4096) {
                idx_buf.clear();
                for &idx in chunk {
                    idx_buf.extend_from_slice(&idx.to_le_bytes());
                }
                w.write_all(&idx_buf).map_err(io_err)?;
            }
        }
        for s in spans {
            w.write_all(&s.len.to_le_bytes()).map_err(io_err)?;
            for &c in &s.first_world {
                w.write_all(&c.to_le_bytes()).map_err(io_err)?;
            }
            for &c in &s.last_world {
                w.write_all(&c.to_le_bytes()).map_err(io_err)?;
            }
        }
        w.write_all(mask_bytes).map_err(io_err)?;
        w.write_all(DUFO_CACHE_END_MAGIC).map_err(io_err)?;
        w.flush().map_err(io_err)?;
        Ok(())
    }

    pub fn eval_and_write_cache(
        &self,
        path: &Path,
        sensor_origin: [f32; 3],
        poses_digest: u64,
        spans: &[DufoPatchSpan],
        world_points: &[LtMapDufoPointXyzi],
        num_threads: usize,
    ) -> MapResult<()> {
        let mut mask = vec![0u8; world_points.len()];
        fill_remove_mask_from_grid(
            &self.seen_free,
            self.cfg.resolution_m,
            resolve_thread_count(num_threads),
            world_points,
            &mut mask,
        );
        let mask_bytes = pack_mask_bits(&mask);
        let sample_digest = compute_sample_digest(world_points);
        self.write_mask_cache_full(
            path,
            sensor_origin,
            poses_digest,
            spans,
            sample_digest,
            &mask_bytes,
            None,
        )
    }

    /// Evaluates both DUFOMap seen-free and `under_floor` masks and writes `LTDUFO03` cache.
    #[allow(clippy::too_many_arguments)]
    pub fn eval_and_write_cache_with_poses(
        &self,
        path: &Path,
        sensor_origin: [f32; 3],
        poses: &[LtMapDufoPose],
        poses_digest: u64,
        spans: &[DufoPatchSpan],
        world_points: &[LtMapDufoPointXyzi],
        num_threads: usize,
    ) -> MapResult<()> {
        let threads = resolve_thread_count(num_threads);
        let mut mask = vec![0u8; world_points.len()];
        fill_remove_mask_from_grid(
            &self.seen_free,
            self.cfg.resolution_m,
            threads,
            world_points,
            &mut mask,
        );
        let dufo_bits = pack_mask_bits(&mask);
        let mut frame_spans = Vec::with_capacity(spans.len());
        let mut cursor = 0usize;
        for s in spans {
            let end = cursor.saturating_add(s.len as usize);
            frame_spans.push((cursor, end));
            cursor = end;
        }
        let uf_stats = mark_under_floor_threads(
            poses,
            sensor_origin,
            &frame_spans,
            world_points,
            &mut mask,
            threads,
        );
        let mut uf_indices = Vec::new();
        for (i, &m) in mask.iter().enumerate() {
            if m != 0 && (dufo_bits[i >> 3] & (1u8 << (i & 7))) == 0 {
                if let Ok(idx) = u32::try_from(i) {
                    uf_indices.push(idx);
                } else {
                    return Err(MapError::overflow("point index exceeds u32 cache limit"));
                }
            }
        }
        let sample_digest = compute_sample_digest(world_points);
        self.write_mask_cache_full(
            path,
            sensor_origin,
            poses_digest,
            spans,
            sample_digest,
            &dufo_bits,
            Some((&uf_stats, &uf_indices)),
        )
    }
}

pub fn pack_mask_bits(mask: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8; (mask.len() + 7) / 8];
    let pack_chunk = |src: &[u8], dst: &mut [u8]| {
        for (byte_idx, chunk) in src.chunks(8).enumerate() {
            let mut b = 0u8;
            for (bit, &v) in chunk.iter().enumerate() {
                if v != 0 {
                    b |= 1u8 << bit;
                }
            }
            dst[byte_idx] = b;
        }
    };
    if mask.len() < 262_144 {
        pack_chunk(mask, &mut out);
    } else {
        let threads = resolve_thread_count(0).min(6).max(1);
        let chunk_bytes = out.len().div_ceil(threads).max(1);
        let chunk_pts = chunk_bytes * 8;
        std::thread::scope(|scope| {
            for (src, dst) in mask.chunks(chunk_pts).zip(out.chunks_mut(chunk_bytes)) {
                scope.spawn(move || pack_chunk(src, dst));
            }
        });
    }
    out
}

fn unpack_mask_bits(packed: &[u8], total_points: usize, num_threads: usize) -> Vec<u8> {
    let mut mask = vec![0u8; total_points];
    let unpack_chunk = |bytes: &[u8], dst: &mut [u8]| {
        for (bi, &byte) in bytes.iter().enumerate() {
            if byte == 0 {
                continue;
            }
            let base = bi * 8;
            let rem = (dst.len() - base).min(8);
            for bit in 0..rem {
                if (byte & (1u8 << bit)) != 0 {
                    dst[base + bit] = 1;
                }
            }
        }
    };
    if num_threads <= 1 || total_points < 262_144 {
        unpack_chunk(packed, &mut mask);
    } else {
        let chunk_bytes = packed.len().div_ceil(num_threads).max(1);
        let chunk_pts = chunk_bytes * 8;
        std::thread::scope(|scope| {
            for (src, dst) in packed.chunks(chunk_bytes).zip(mask.chunks_mut(chunk_pts)) {
                scope.spawn(move || unpack_chunk(src, dst));
            }
        });
    }
    mask
}

struct ParsedCacheV3 {
    sample_digest: u64,
    spans: Vec<(usize, usize, [f32; 3], [f32; 3])>,
    packed_mask: Vec<u8>,
    under_floor: UnderFloorStats,
    has_under_floor: bool,
}

#[allow(clippy::too_many_arguments)]
fn try_parse_cache_v3(
    path: &Path,
    expected_cfg: &ValidatedConfig,
    expected_origin: [f32; 3],
    expected_pose_count: usize,
    expected_digest: u64,
    expected_points: usize,
    want_under_floor: bool,
    require_under_floor: bool,
) -> Option<ParsedCacheV3> {
    let mut bytes = fs::read(path).ok()?;
    let min_header = 8 + 8 + 4 + 4 + 4 + 4 + 4 + 4 + 12 + 8 + 8 + 8 + 8 + 8;
    if bytes.len() < min_header || &bytes[..8] != DUFO_CACHE_MAGIC {
        return None;
    }
    let end_body = bytes.len() - 8;
    if &bytes[end_body..] != DUFO_CACHE_END_MAGIC {
        return None;
    }
    let body = &bytes[..end_body];
    let mut off = 8usize;
    let take_u8 = |off: &mut usize| -> Option<u8> {
        let b = *body.get(*off)?;
        *off += 1;
        Some(b)
    };
    let take_u16 = |off: &mut usize| -> Option<u16> {
        let s = body.get(*off..off.checked_add(2)?)?;
        *off += 2;
        Some(u16::from_le_bytes(s.try_into().ok()?))
    };
    let take_u32 = |off: &mut usize| -> Option<u32> {
        let s = body.get(*off..off.checked_add(4)?)?;
        *off += 4;
        Some(u32::from_le_bytes(s.try_into().ok()?))
    };
    let take_u64 = |off: &mut usize| -> Option<u64> {
        let s = body.get(*off..off.checked_add(8)?)?;
        *off += 8;
        Some(u64::from_le_bytes(s.try_into().ok()?))
    };
    let take_f32 = |off: &mut usize| -> Option<f32> { Some(f32::from_bits(take_u32(off)?)) };
    let take_f64 = |off: &mut usize| -> Option<f64> { Some(f64::from_bits(take_u64(off)?)) };

    let cfg = ValidatedConfig {
        resolution_m: take_f64(&mut off)?,
        max_distance: take_f32(&mut off)?,
        min_range_m: take_f32(&mut off)?,
        inflate_hits_dist_m: take_f32(&mut off)?,
        inflate_unknown: take_u32(&mut off)?,
        compensate_inflate_unknown: take_u32(&mut off)?,
        ray_passthrough_hits: take_u8(&mut off)? != 0,
        num_threads: expected_cfg.num_threads,
    };
    let has_under_floor = take_u8(&mut off)? != 0;
    off = off.checked_add(2)?;
    if !cfg.matches_cache(expected_cfg) {
        return None;
    }
    let origin = [take_f32(&mut off)?, take_f32(&mut off)?, take_f32(&mut off)?];
    if (origin[0] - expected_origin[0]).abs() > 1e-6
        || (origin[1] - expected_origin[1]).abs() > 1e-6
        || (origin[2] - expected_origin[2]).abs() > 1e-6
    {
        return None;
    }
    let pose_count = usize::try_from(take_u64(&mut off)?).ok()?;
    let total_points = usize::try_from(take_u64(&mut off)?).ok()?;
    let digest = take_u64(&mut off)?;
    let sample_digest = take_u64(&mut off)?;
    if pose_count != expected_pose_count || total_points != expected_points || digest != expected_digest {
        return None;
    }
    if require_under_floor && !has_under_floor {
        return None;
    }

    let mut under_floor = UnderFloorStats::default();
    let mut uf_indices = Vec::new();
    if has_under_floor {
        let evaluated = take_u8(&mut off)? != 0;
        let reason_len = take_u16(&mut off)? as usize;
        let reason_slice = body.get(off..off.checked_add(reason_len)?)?;
        off += reason_len;
        let skip_reason = String::from_utf8(reason_slice.to_vec()).ok()?;
        let frames = usize::try_from(take_u64(&mut off)?).ok()?;
        let floor_frames = usize::try_from(take_u64(&mut off)?).ok()?;
        let sensor_height_m = take_f64(&mut off)?;
        let candidates = take_u64(&mut off)?;
        let removed = take_u64(&mut off)?;
        let uf_count = usize::try_from(take_u64(&mut off)?).ok()?;
        let uf_bytes = uf_count.checked_mul(4)?;
        let raw_uf = body.get(off..off.checked_add(uf_bytes)?)?;
        off += uf_bytes;
        if want_under_floor {
            uf_indices.reserve(uf_count);
            for c in raw_uf.chunks_exact(4) {
                let idx = u32::from_le_bytes([c[0], c[1], c[2], c[3]]) as usize;
                if idx >= total_points {
                    return None;
                }
                uf_indices.push(idx);
            }
            under_floor = UnderFloorStats {
                evaluated,
                skip_reason,
                frames,
                floor_frames,
                sensor_height_m,
                candidates,
                removed,
            };
        } else {
            under_floor.skip_reason = "disabled".into();
        }
    } else if !want_under_floor {
        under_floor.skip_reason = "disabled".into();
    }

    let mut spans = Vec::with_capacity(pose_count);
    let mut pt_cursor = 0usize;
    for _ in 0..pose_count {
        let len = take_u32(&mut off)? as usize;
        let fw = [take_f32(&mut off)?, take_f32(&mut off)?, take_f32(&mut off)?];
        let lw = [take_f32(&mut off)?, take_f32(&mut off)?, take_f32(&mut off)?];
        let end = pt_cursor.checked_add(len)?;
        if end > total_points {
            return None;
        }
        spans.push((pt_cursor, end, fw, lw));
        pt_cursor = end;
    }
    if pt_cursor != total_points {
        return None;
    }

    let expected_bytes = (total_points + 7) / 8;
    if end_body.checked_sub(off)? != expected_bytes {
        return None;
    }
    bytes.copy_within(off..end_body, 0);
    bytes.truncate(expected_bytes);
    let mut packed_mask = bytes;
    if let Some(last) = packed_mask.last() {
        let rem = total_points & 7;
        if rem != 0 && (*last & !((1u8 << rem) - 1)) != 0 {
            return None;
        }
    }
    if want_under_floor {
        for idx in uf_indices {
            packed_mask[idx >> 3] |= 1u8 << (idx & 7);
        }
    }
    Some(ParsedCacheV3 {
        sample_digest,
        spans,
        packed_mask,
        under_floor,
        has_under_floor,
    })
}

fn count_mask_bits(packed: &[u8]) -> u64 {
    let mut total = 0u64;
    let mut chunks = packed.chunks_exact(8);
    for c in &mut chunks {
        total += u64::from_le_bytes([c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7]]).count_ones() as u64;
    }
    for &b in chunks.remainder() {
        total += b.count_ones() as u64;
    }
    total
}

#[allow(clippy::too_many_arguments)]
fn verify_binary_sample_digest(
    file: &mut File,
    payload_off: u64,
    stride: usize,
    x_off: usize,
    y_off: usize,
    z_off: usize,
    count: usize,
    expected_digest: u64,
) -> MapResult<bool> {
    let min_off = x_off.min(y_off).min(z_off);
    let max_off = x_off.max(y_off).max(z_off);
    let span = max_off - min_off + 4;
    let mut buf = vec![0u8; span];
    let mut h = mix64(0xcbf2_9ce4_8422_2325_u64 ^ (count as u64));
    let samples = count.min(64);
    for k in 0..samples {
        let idx = (k * count) / samples;
        let pos = payload_off + (idx as u64) * (stride as u64) + (min_off as u64);
        file.seek(SeekFrom::Start(pos))
            .map_err(|e| MapError::io(format!("failed to seek PCD sample: {e}")))?;
        file.read_exact(&mut buf)
            .map_err(|_| MapError::format("truncated PCD point data"))?;
        let x = read_le_f32(&buf, x_off - min_off);
        let y = read_le_f32(&buf, y_off - min_off);
        let z = read_le_f32(&buf, z_off - min_off);
        let packed = (x.to_bits() as u64) | ((y.to_bits() as u64) << 32);
        h = mix64(h ^ packed);
        h = mix64(h ^ (z.to_bits() as u64));
    }
    Ok(h == expected_digest)
}

struct StreamFilterOutcome {
    all_finite: bool,
    spans_ok: bool,
    kept_points: Option<Vec<LtMapPointXyz>>,
    removed_chunks: Vec<Vec<LtMapDufoPointXyzi>>,
    removed_count: u64,
}

#[allow(clippy::too_many_arguments)]
fn stream_filter_cached_binary(
    path: &Path,
    header: &RawPcdHeader,
    x_off: usize,
    y_off: usize,
    z_off: usize,
    i_off: Option<usize>,
    cache: &ParsedCacheV3,
    collect_kept: bool,
    collect_removed: bool,
    num_threads: usize,
) -> MapResult<StreamFilterOutcome> {
    let count = usize::try_from(header.points)
        .map_err(|_| MapError::overflow("PCD point count exceeds addressable memory"))?;
    let stride = header.stride();
    let payload_off = header.payload_offset;
    let total_removed = count_mask_bits(&cache.packed_mask);
    let total_kept = count - (total_removed as usize);
    let packed_len = cache.packed_mask.len();
    let workers = if count < 131_072 {
        1
    } else {
        num_threads.min(8).min(packed_len).max(1)
    };
    let bytes_per_worker = packed_len.div_ceil(workers).max(1);

    let mut ranges = Vec::with_capacity(workers);
    let mut byte_start = 0usize;
    while byte_start < packed_len {
        let byte_end = (byte_start + bytes_per_worker).min(packed_len);
        let pt_start = byte_start * 8;
        let pt_end = (byte_end * 8).min(count);
        let rem_w = count_mask_bits(&cache.packed_mask[byte_start..byte_end]) as usize;
        let kept_w = (pt_end - pt_start) - rem_w;
        ranges.push((byte_start, byte_end, pt_start, pt_end, kept_w));
        byte_start = byte_end;
    }

    let mut kept_buf = if collect_kept {
        vec![LtMapPointXyz::default(); total_kept]
    } else {
        Vec::new()
    };
    let mut worker_slices: Vec<(usize, usize, usize, usize, &mut [LtMapPointXyz])> =
        Vec::with_capacity(ranges.len());
    let mut rest = kept_buf.as_mut_slice();
    for (bs, be, ps, pe, kw) in ranges {
        let slice = if collect_kept {
            let (head, tail) = rest.split_at_mut(kw);
            rest = tail;
            head
        } else {
            &mut []
        };
        worker_slices.push((bs, be, ps, pe, slice));
    }

    let mask_ref = cache.packed_mask.as_slice();
    let spans_ref = cache.spans.as_slice();
    let close = |x: f32, y: f32, z: f32, p: [f32; 3]| {
        (x - p[0]).abs() < 1e-3 && (y - p[1]).abs() < 1e-3 && (z - p[2]).abs() < 1e-3
    };

    let parts: Vec<MapResult<(bool, bool, bool, Vec<Vec<LtMapDufoPointXyzi>>)>> =
        std::thread::scope(|scope| {
            let handles: Vec<_> = worker_slices
                .into_iter()
                .map(|(byte_start, _byte_end, pt_start, pt_end, dst)| {
                    scope.spawn(move || {
                        let mut file = File::open(path).map_err(|_| {
                            MapError::io(format!("failed to open PCD: {}", path.display()))
                        })?;
                        file.seek(SeekFrom::Start(
                            payload_off + (pt_start as u64) * (stride as u64),
                        ))
                        .map_err(|_| {
                            MapError::format(format!("truncated PCD point data: {}", path.display()))
                        })?;
                        let batch_pts = (((512 * 1024) / (stride * 8)).max(1)) * 8;
                        let mut buf = vec![0u8; (pt_end - pt_start).min(batch_pts) * stride];
                        let mut local_removed = Vec::new();
                        let mut all_finite = true;
                        let mut spans_ok = true;
                        let mut had_oob = false;
                        let mut k_pos = 0usize;
                        let mut s_idx = spans_ref.partition_point(|s| s.1 <= pt_start);
                        let mut cur_pt = pt_start;
                        let mut cur_byte = byte_start;

                        while cur_pt < pt_end {
                            let batch = (pt_end - cur_pt).min(batch_pts);
                            let bytes = batch * stride;
                            file.read_exact(&mut buf[..bytes]).map_err(|_| {
                                MapError::format(format!(
                                    "truncated PCD point data: {}",
                                    path.display()
                                ))
                            })?;
                            let batch_end = cur_pt + batch;

                            // Verify any patch span start/end endpoints falling inside this batch.
                            while spans_ok && s_idx < spans_ref.len() {
                                let (ss, se, fw, lw) = spans_ref[s_idx];
                                if ss >= batch_end {
                                    break;
                                }
                                if se > ss {
                                    if ss >= cur_pt && ss < batch_end {
                                        let off = (ss - cur_pt) * stride;
                                        if !close(
                                            read_le_f32(&buf, off + x_off),
                                            read_le_f32(&buf, off + y_off),
                                            read_le_f32(&buf, off + z_off),
                                            fw,
                                        ) {
                                            spans_ok = false;
                                            break;
                                        }
                                    }
                                    let last_idx = se - 1;
                                    if last_idx >= cur_pt && last_idx < batch_end {
                                        let off = (last_idx - cur_pt) * stride;
                                        if !close(
                                            read_le_f32(&buf, off + x_off),
                                            read_le_f32(&buf, off + y_off),
                                            read_le_f32(&buf, off + z_off),
                                            lw,
                                        ) {
                                            spans_ok = false;
                                            break;
                                        }
                                    }
                                }
                                if se <= batch_end {
                                    s_idx += 1;
                                } else {
                                    break;
                                }
                            }
                            if !spans_ok {
                                break;
                            }

                            let full_bytes = batch / 8;
                            let mut row_off = 0usize;
                            for bi in 0..full_bytes {
                                let mbyte = mask_ref[cur_byte + bi];
                                if mbyte == 0 {
                                    // Hot path (~98% of bytes): all 8 points kept, zero mask branch.
                                    for _ in 0..8 {
                                        let x = read_le_f32(&buf, row_off + x_off);
                                        let y = read_le_f32(&buf, row_off + y_off);
                                        let z = read_le_f32(&buf, row_off + z_off);
                                        row_off += stride;
                                        if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                                            all_finite = false;
                                        }
                                        if collect_kept {
                                            if !(x.abs() < 2000.0
                                                && y.abs() < 2000.0
                                                && z.abs() < 2000.0)
                                            {
                                                had_oob = true;
                                            }
                                            dst[k_pos] = LtMapPointXyz { x, y, z };
                                            k_pos += 1;
                                        }
                                    }
                                } else {
                                    for bit in 0..8 {
                                        let x = read_le_f32(&buf, row_off + x_off);
                                        let y = read_le_f32(&buf, row_off + y_off);
                                        let z = read_le_f32(&buf, row_off + z_off);
                                        let intensity =
                                            i_off.map_or(1.0_f32, |io| read_le_f32(&buf, row_off + io));
                                        row_off += stride;
                                        if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                                            all_finite = false;
                                        }
                                        if (mbyte & (1u8 << bit)) == 0 {
                                            if collect_kept {
                                                if !(x.abs() < 2000.0
                                                    && y.abs() < 2000.0
                                                    && z.abs() < 2000.0)
                                                {
                                                    had_oob = true;
                                                }
                                                dst[k_pos] = LtMapPointXyz { x, y, z };
                                                k_pos += 1;
                                            }
                                        } else if collect_removed {
                                            local_removed.push(LtMapDufoPointXyzi {
                                                x,
                                                y,
                                                z,
                                                intensity,
                                            });
                                        }
                                    }
                                }
                            }

                            let rem = batch & 7;
                            if rem != 0 {
                                let mbyte = mask_ref[cur_byte + full_bytes];
                                for bit in 0..rem {
                                    let x = read_le_f32(&buf, row_off + x_off);
                                    let y = read_le_f32(&buf, row_off + y_off);
                                    let z = read_le_f32(&buf, row_off + z_off);
                                    let intensity =
                                        i_off.map_or(1.0_f32, |io| read_le_f32(&buf, row_off + io));
                                    row_off += stride;
                                    if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                                        all_finite = false;
                                    }
                                    if (mbyte & (1u8 << bit)) == 0 {
                                        if collect_kept {
                                            if !(x.abs() < 2000.0
                                                && y.abs() < 2000.0
                                                && z.abs() < 2000.0)
                                            {
                                                had_oob = true;
                                            }
                                            dst[k_pos] = LtMapPointXyz { x, y, z };
                                            k_pos += 1;
                                        }
                                    } else if collect_removed {
                                        local_removed.push(LtMapDufoPointXyzi {
                                            x,
                                            y,
                                            z,
                                            intensity,
                                        });
                                    }
                                }
                            }

                            cur_pt = batch_end;
                            cur_byte += full_bytes + usize::from(rem != 0);
                        }

                        Ok((
                            all_finite,
                            spans_ok,
                            had_oob,
                            if local_removed.is_empty() {
                                Vec::new()
                            } else {
                                vec![local_removed]
                            },
                        ))
                    })
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        });

    let mut all_finite = true;
    let mut spans_ok = true;
    let mut any_oob = false;
    let mut removed_chunks = Vec::new();
    for p in parts {
        let (fin, sok, oob, rc) = p?;
        all_finite &= fin;
        spans_ok &= sok;
        any_oob |= oob;
        removed_chunks.extend(rc);
    }
    let kept_points = if collect_kept && spans_ok && all_finite {
        if any_oob {
            kept_buf.retain(|&p| is_finite_point(p));
        }
        Some(kept_buf)
    } else {
        None
    };
    Ok(StreamFilterOutcome {
        all_finite,
        spans_ok,
        kept_points,
        removed_chunks,
        removed_count: total_removed,
    })
}

fn write_removed_chunks(
    path: &Path,
    chunks: &[Vec<LtMapDufoPointXyzi>],
    removed_count: u64,
    with_intensity: bool,
) -> MapResult<()> {
    let file = File::create(path)
        .map_err(|_| MapError::io(format!("failed to write PCD: {}", path.display())))?;
    let mut out = BufWriter::with_capacity(PARTITION_OUT_BUF_BYTES, file);
    let header = if with_intensity {
        format!(
            "# .PCD v0.7 - Point Cloud Data file format\n\
             VERSION 0.7\n\
             FIELDS x y z intensity\n\
             SIZE 4 4 4 4\n\
             TYPE F F F F\n\
             COUNT 1 1 1 1\n\
             WIDTH {removed_count}\n\
             HEIGHT 1\n\
             VIEWPOINT 0 0 0 1 0 0 0\n\
             POINTS {removed_count}\n\
             DATA binary\n"
        )
    } else {
        format!(
            "# .PCD v0.7 - Point Cloud Data file format\n\
             VERSION 0.7\n\
             FIELDS x y z\n\
             SIZE 4 4 4\n\
             TYPE F F F\n\
             COUNT 1 1 1\n\
             WIDTH {removed_count}\n\
             HEIGHT 1\n\
             VIEWPOINT 0 0 0 1 0 0 0\n\
             POINTS {removed_count}\n\
             DATA binary\n"
        )
    };
    out.write_all(header.as_bytes())
        .map_err(|_| MapError::io(format!("failed to write PCD: {}", path.display())))?;
    let stride = if with_intensity { 16 } else { 12 };
    let mut buf = Vec::with_capacity(removed_count.min(65_536) as usize * stride);
    for chunk in chunks {
        for p in chunk {
            buf.extend_from_slice(&p.x.to_le_bytes());
            buf.extend_from_slice(&p.y.to_le_bytes());
            buf.extend_from_slice(&p.z.to_le_bytes());
            if with_intensity {
                buf.extend_from_slice(&p.intensity.to_le_bytes());
            }
            if buf.len() >= 65_536 * stride {
                out.write_all(&buf)
                    .map_err(|_| MapError::io("failed to finish PCD partition outputs"))?;
                buf.clear();
            }
        }
    }
    if !buf.is_empty() {
        out.write_all(&buf)
            .map_err(|_| MapError::io("failed to finish PCD partition outputs"))?;
    }
    out.flush()
        .map_err(|_| MapError::io("failed to finish PCD partition outputs"))
}

#[allow(clippy::too_many_arguments)]
fn try_load_verified_cache(
    path: &Path,
    expected_cfg: &ValidatedConfig,
    expected_origin: [f32; 3],
    expected_pose_count: usize,
    expected_digest: u64,
    source_map: &[LtMapDufoPointXyzi],
    want_under_floor: bool,
) -> Option<(Vec<u8>, Vec<(usize, usize)>, UnderFloorStats, bool)> {
    let parsed = try_parse_cache_v3(
        path,
        expected_cfg,
        expected_origin,
        expected_pose_count,
        expected_digest,
        source_map.len(),
        want_under_floor,
        false,
    )?;
    if parsed.sample_digest != compute_sample_digest(source_map) {
        return None;
    }
    let close = |q: &LtMapDufoPointXyzi, p: [f32; 3]| {
        (q.x - p[0]).abs() < 1e-3 && (q.y - p[1]).abs() < 1e-3 && (q.z - p[2]).abs() < 1e-3
    };
    let mut spans = Vec::with_capacity(parsed.spans.len());
    for &(start, end, fw, lw) in &parsed.spans {
        if end > start && (!close(&source_map[start], fw) || !close(&source_map[end - 1], lw)) {
            return None;
        }
        spans.push((start, end));
    }
    let mask = unpack_mask_bits(&parsed.packed_mask, source_map.len(), expected_cfg.num_threads);
    Some((mask, spans, parsed.under_floor, parsed.has_under_floor))
}

pub struct DufoMap {
    cfg: ValidatedConfig,
    seen_free: FastHashMap<u64, WideBlock>,
    scratch: ScanScratch,
}

impl DufoMap {
    pub fn new(config: LtMapDufoConfig) -> MapResult<Self> {
        let cfg = ValidatedConfig::from_raw(&config)?;
        Ok(Self {
            cfg,
            seen_free: fast_map_with_capacity(256),
            scratch: ScanScratch::new(),
        })
    }

    pub fn with_resolution(resolution_m: f64, max_range_m: f32) -> MapResult<Self> {
        let cfg = LtMapDufoConfig {
            resolution_m,
            max_range_m: if max_range_m > 0.0_f32 {
                max_range_m
            } else {
                -1.0_f32
            },
            ..LtMapDufoConfig::default()
        };
        Self::new(cfg)
    }

    pub fn reset(&mut self) {
        self.seen_free.clear();
    }

    pub fn set_num_threads(&mut self, num_threads: usize) {
        self.cfg.num_threads = resolve_thread_count(num_threads);
    }

    pub fn snapshot_grid(&self) -> DufoGridSnapshot {
        DufoGridSnapshot {
            cfg: self.cfg,
            seen_free: self.seen_free.clone(),
        }
    }

    pub fn eval_and_write_cache(
        &self,
        path: &Path,
        sensor_origin: [f32; 3],
        poses_digest: u64,
        spans: &[DufoPatchSpan],
        world_points: &[LtMapDufoPointXyzi],
    ) -> MapResult<()> {
        DufoGridSnapshot {
            cfg: self.cfg,
            seen_free: self.seen_free.clone(),
        }
        .eval_and_write_cache(
            path,
            sensor_origin,
            poses_digest,
            spans,
            world_points,
            self.cfg.num_threads,
        )
    }

    pub fn observe(
        &mut self,
        scan: &[LtMapDufoPointXyzi],
        pose: &LtMapDufoPose,
        sensor_origin: [f32; 3],
    ) -> MapResult<()> {
        if self.cfg.num_threads <= 1 || scan.len() < 8192 {
            return self.scratch.integrate_single_scan(
                &self.cfg,
                scan,
                pose,
                sensor_origin,
                &mut self.seen_free,
            );
        }
        self.observe_parallel_single_scan(scan, pose, sensor_origin)
    }

    /// Resets and integrates a batch of scans in parallel across configured threads.
    pub fn integrate_batch(
        &mut self,
        scans: &[(&[LtMapDufoPointXyzi], LtMapDufoPose)],
        sensor_origin: [f32; 3],
    ) -> MapResult<()> {
        self.seen_free.clear();
        if scans.is_empty() {
            return Ok(());
        }
        let workers = self.cfg.num_threads.min(scans.len()).max(1);
        if workers <= 1 {
            for &(pts, ref pose) in scans {
                self.scratch.integrate_single_scan(
                    &self.cfg,
                    pts,
                    pose,
                    sensor_origin,
                    &mut self.seen_free,
                )?;
            }
            return Ok(());
        }
        let next = AtomicUsize::new(0);
        let cfg = self.cfg;
        let parts: Vec<MapResult<FastHashMap<u64, WideBlock>>> = std::thread::scope(|scope| {
            let handles: Vec<_> = (0..workers)
                .map(|_| {
                    let next_ref = &next;
                    scope.spawn(move || {
                        let mut scratch = ScanScratch::new();
                        let mut local = fast_map_with_capacity::<u64, WideBlock>(256);
                        loop {
                            let idx = next_ref.fetch_add(1, Ordering::Relaxed);
                            if idx >= scans.len() {
                                break;
                            }
                            let (pts, ref pose) = scans[idx];
                            scratch.integrate_single_scan(
                                &cfg,
                                pts,
                                pose,
                                sensor_origin,
                                &mut local,
                            )?;
                        }
                        Ok(local)
                    })
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        });
        for part in parts {
            merge_block_maps(&mut self.seen_free, part?);
        }
        Ok(())
    }

    fn observe_parallel_single_scan(
        &mut self,
        scan: &[LtMapDufoPointXyzi],
        pose: &LtMapDufoPose,
        sensor_origin: [f32; 3],
    ) -> MapResult<()> {
        let cfg = self.cfg;
        let xform = PoseTransform::from_pose(pose);
        let origin = xform.apply_xyz(sensor_origin[0], sensor_origin[1], sensor_origin[2]);
        if !origin[0].is_finite() || !origin[1].is_finite() || !origin[2].is_finite() {
            return Err(MapError::invalid_arg(
                "transformed sensor origin is non-finite",
            ));
        }
        let origin_key = to_key(cfg.resolution_m, origin[0], origin[1], origin[2])?;
        let origin_border = [
            to_coord_axis(origin_key[0], cfg.resolution_m) - origin[0],
            to_coord_axis(origin_key[1], cfg.resolution_m) - origin[1],
            to_coord_axis(origin_key[2], cfg.resolution_m) - origin[2],
        ];

        self.scratch
            .build_goal_rays(&cfg, scan, &xform, origin, origin_key)?;
        if self.scratch.goal_rays.is_empty() {
            return Ok(());
        }

        self.scratch.hits.reset(origin_key);
        let half = (cfg.resolution_m as f32) * 0.5_f32;
        for ray in &self.scratch.goal_rays {
            if cfg.min_range_m > ray.distance {
                continue;
            }
            let hit_origin = [
                ray.goal[0] - ray.dir[0] * cfg.inflate_hits_dist_m,
                ray.goal[1] - ray.dir[1] * cfg.inflate_hits_dist_m,
                ray.goal[2] - ray.dir[2] * cfg.inflate_hits_dist_m,
            ];
            let hk = [
                to_key_axis_unchecked(hit_origin[0], cfg.resolution_m),
                to_key_axis_unchecked(hit_origin[1], cfg.resolution_m),
                to_key_axis_unchecked(hit_origin[2], cfg.resolution_m),
            ];
            let hborder = [
                to_coord_axis(hk[0], cfg.resolution_m) - hit_origin[0],
                to_coord_axis(hk[1], cfg.resolution_m) - hit_origin[1],
                to_coord_axis(hk[2], cfg.resolution_m) - hit_origin[2],
            ];
            cast_hit_ray(&mut self.scratch.hits, ray, hit_origin, hk, hborder, half);
        }

        let hits_ref = &self.scratch.hits;
        let goal_rays = &self.scratch.goal_rays;
        let threads = cfg
            .num_threads
            .min(goal_rays.len().div_ceil(1024))
            .max(1);
        let chunk_size = goal_rays.len().div_ceil(threads);
        let partial_misses: Vec<FastHashMap<u64, WideBlock>> = std::thread::scope(|scope| {
            let handles: Vec<_> = goal_rays
                .chunks(chunk_size)
                .map(|chunk| {
                    scope.spawn(move || {
                        let mut local_misses = LocalGrid::new();
                        local_misses.reset(origin_key);
                        for ray in chunk {
                            if ray_end_in_local(
                                &local_misses,
                                ray,
                                origin,
                                cfg.resolution_m,
                                cfg.max_distance,
                                cfg.compensate_inflate_unknown,
                            ) {
                                cast_miss_ray_local(
                                    &mut local_misses,
                                    hits_ref,
                                    ray,
                                    origin_key,
                                    origin_border,
                                    half,
                                    cfg.max_distance,
                                    cfg.compensate_inflate_unknown,
                                    cfg.ray_passthrough_hits,
                                );
                            } else {
                                cast_miss_ray(
                                    &mut local_misses,
                                    hits_ref,
                                    ray,
                                    origin_key,
                                    origin_border,
                                    half,
                                    cfg.max_distance,
                                    cfg.compensate_inflate_unknown,
                                    cfg.ray_passthrough_hits,
                                );
                            }
                        }
                        let mut out = fast_map_with_capacity(
                            local_misses.dirty_slots.len() + local_misses.far.len(),
                        );
                        local_misses.merge_into(&mut out);
                        out
                    })
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        });

        let mut merged_misses = fast_map_with_capacity::<u64, WideBlock>(
            partial_misses.iter().map(HashMap::len).max().unwrap_or(64),
        );
        for part in partial_misses {
            merge_block_maps(&mut merged_misses, part);
        }
        let mut merged_hits = fast_map_with_capacity::<u64, WideBlock>(
            self.scratch.hits.dirty_slots.len() + self.scratch.hits.far.len(),
        );
        self.scratch.hits.merge_into(&mut merged_hits);
        accumulate_eroded_map(
            cfg.inflate_unknown,
            &merged_misses,
            &merged_hits,
            &mut self.seen_free,
        );
        Ok(())
    }

    #[inline]
    pub fn seen_free(&self, x: f32, y: f32, z: f32) -> bool {
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return false;
        }
        let Ok(kx) = to_key_axis(x, self.cfg.resolution_m) else {
            return false;
        };
        let Ok(ky) = to_key_axis(y, self.cfg.resolution_m) else {
            return false;
        };
        let Ok(kz) = to_key_axis(z, self.cfg.resolution_m) else {
            return false;
        };
        let bkey = pack_block_key(kx >> 6, ky >> 4, kz >> 4);
        self.seen_free
            .get(&bkey)
            .is_some_and(|blk| blk.test(kx, ky, kz))
    }

    pub fn fill_remove_mask(
        &self,
        source: &[LtMapDufoPointXyzi],
        mask_out: &mut [u8],
    ) -> MapResult<()> {
        if source.len() != mask_out.len() {
            return Err(MapError::invalid_arg(
                "remove_mask buffer length must match source point count",
            ));
        }
        fill_remove_mask_from_grid(
            &self.seen_free,
            self.cfg.resolution_m,
            self.cfg.num_threads,
            source,
            mask_out,
        );
        Ok(())
    }

    pub fn remove_mask(&self, source: &[LtMapDufoPointXyzi]) -> Vec<u8> {
        let mut mask = vec![0u8; source.len()];
        fill_remove_mask_from_grid(
            &self.seen_free,
            self.cfg.resolution_m,
            self.cfg.num_threads,
            source,
            &mut mask,
        );
        mask
    }
}

fn fill_remove_mask_slice(
    seen_free: &FastHashMap<u64, WideBlock>,
    resolution_m: f64,
    source: &[LtMapDufoPointXyzi],
    mask_out: &mut [u8],
) {
    let mut cached_bkey = u64::MAX;
    let mut cached_blk: Option<&WideBlock> = None;
    let inv_res = 1.0_f64 / resolution_m;
    let half = DUFO_HALF_MAX_VALUE as f64;

    for (pt, out) in source.iter().zip(mask_out.iter_mut()) {
        let qx = (pt.x as f64) * inv_res;
        let qy = (pt.y as f64) * inv_res;
        let qz = (pt.z as f64) * inv_res;
        if !(qx >= -half && qx < half && qy >= -half && qy < half && qz >= -half && qz < half) {
            *out = 0;
            continue;
        }
        let kx = (fast_floor_i64(qx) + DUFO_HALF_MAX_VALUE as i64) as u32;
        let ky = (fast_floor_i64(qy) + DUFO_HALF_MAX_VALUE as i64) as u32;
        let kz = (fast_floor_i64(qz) + DUFO_HALF_MAX_VALUE as i64) as u32;
        let bkey = pack_block_key(kx >> 6, ky >> 4, kz >> 4);
        if bkey != cached_bkey {
            cached_bkey = bkey;
            cached_blk = seen_free.get(&bkey);
        }
        *out = match cached_blk {
            Some(blk) if blk.test(kx, ky, kz) => 1,
            _ => 0,
        };
    }
}

fn fill_remove_mask_from_grid(
    seen_free: &FastHashMap<u64, WideBlock>,
    resolution_m: f64,
    num_threads: usize,
    source: &[LtMapDufoPointXyzi],
    mask_out: &mut [u8],
) {
    if source.is_empty() {
        return;
    }
    if seen_free.is_empty() {
        mask_out.fill(0);
        return;
    }
    if num_threads <= 1 || source.len() < 16_384 {
        fill_remove_mask_slice(seen_free, resolution_m, source, mask_out);
        return;
    }
    let threads = num_threads.min(source.len().div_ceil(16_384)).max(1);
    let chunk_size = source.len().div_ceil(threads);
    std::thread::scope(|scope| {
        for (src_chunk, dst_chunk) in source
            .chunks(chunk_size)
            .zip(mask_out.chunks_mut(chunk_size))
        {
            scope.spawn(move || {
                fill_remove_mask_slice(seen_free, resolution_m, src_chunk, dst_chunk);
            });
        }
    });
}

fn fill_mask_from_target(
    target: &TargetGrid,
    resolution_m: f64,
    num_threads: usize,
    source: &[LtMapDufoPointXyzi],
    mask_out: &mut [u8],
) {
    if source.is_empty() {
        return;
    }
    let chunk_fn = |src_chunk: &[LtMapDufoPointXyzi], dst_chunk: &mut [u8]| {
        let mut cached_bkey = u64::MAX;
        let mut cached_shard = 0usize;
        let mut cached_idx: Option<usize> = None;
        let inv_res = 1.0_f64 / resolution_m;
        let half = DUFO_HALF_MAX_VALUE as f64;
        for (pt, out) in src_chunk.iter().zip(dst_chunk.iter_mut()) {
            let qx = (pt.x as f64) * inv_res;
            let qy = (pt.y as f64) * inv_res;
            let qz = (pt.z as f64) * inv_res;
            if !(qx >= -half && qx < half && qy >= -half && qy < half && qz >= -half && qz < half) {
                *out = 0;
                continue;
            }
            let kx = (fast_floor_i64(qx) + DUFO_HALF_MAX_VALUE as i64) as u32;
            let ky = (fast_floor_i64(qy) + DUFO_HALF_MAX_VALUE as i64) as u32;
            let kz = (fast_floor_i64(qz) + DUFO_HALF_MAX_VALUE as i64) as u32;
            let bkey = pack_block_key(kx >> 6, ky >> 4, kz >> 4);
            if bkey != cached_bkey {
                cached_bkey = bkey;
                cached_shard = target_shard_idx(bkey);
                cached_idx = target.shards[cached_shard]
                    .block_map
                    .get(&bkey)
                    .map(|&i| i as usize);
            }
            *out = if let Some(idx) = cached_idx {
                let (w, b) = WideBlock::word_and_bit(kx, ky, kz);
                u8::from(
                    (target.shards[cached_shard].seen_free[idx][w].load(Ordering::Relaxed)
                        & (1u64 << b))
                        != 0,
                )
            } else {
                0
            };
        }
    };
    if num_threads <= 1 || source.len() < 16_384 {
        chunk_fn(source, mask_out);
        return;
    }
    let threads = num_threads.min(source.len().div_ceil(16_384)).max(1);
    let chunk_size = source.len().div_ceil(threads);
    std::thread::scope(|scope| {
        for (src_chunk, dst_chunk) in source
            .chunks(chunk_size)
            .zip(mask_out.chunks_mut(chunk_size))
        {
            scope.spawn(move || chunk_fn(src_chunk, dst_chunk));
        }
    });
}

// ============================================================================
// Field-Preserving PCD I/O (ASCII, Binary, LZF Binary_Compressed)
// ============================================================================

struct RawPcdHeader {
    lines: Vec<String>,
    fields: Vec<String>,
    sizes: Vec<usize>,
    types: Vec<u8>,
    counts: Vec<usize>,
    points: u64,
    data: String,
    payload_offset: u64,
}

impl RawPcdHeader {
    fn field_index(&self, name: &str) -> Option<usize> {
        self.fields.iter().position(|f| f == name)
    }

    fn stride(&self) -> usize {
        self.counts
            .iter()
            .zip(self.sizes.iter())
            .map(|(&c, &s)| c * s)
            .sum()
    }

    fn field_offsets(&self, binary: bool) -> Vec<usize> {
        let mut offsets = Vec::with_capacity(self.fields.len());
        let mut off = 0usize;
        for i in 0..self.fields.len() {
            offsets.push(off);
            off += self.counts[i] * if binary { self.sizes[i] } else { 1 };
        }
        offsets
    }

    fn total_ascii_scalars(&self) -> usize {
        self.counts.iter().sum()
    }
}

fn read_pcd_header_from_buf<R: BufRead>(
    reader: &mut R,
    path: &Path,
    file_len: Option<u64>,
) -> MapResult<RawPcdHeader> {
    let mut lines = Vec::new();
    let mut fields = Vec::new();
    let mut sizes = Vec::new();
    let mut types = Vec::new();
    let mut counts = Vec::new();
    let mut points = 0u64;
    let mut has_points = false;
    let mut data = String::new();
    let mut payload_offset = 0u64;

    let mut raw_line = Vec::new();
    loop {
        raw_line.clear();
        let n = reader
            .read_until(b'\n', &mut raw_line)
            .map_err(|e| MapError::io(format!("failed to read PCD header {}: {e}", path.display())))?;
        if n == 0 {
            break;
        }
        payload_offset += n as u64;
        if raw_line.last() == Some(&b'\n') {
            raw_line.pop();
        }
        if raw_line.last() == Some(&b'\r') {
            raw_line.pop();
        }
        let line = String::from_utf8_lossy(&raw_line).into_owned();
        lines.push(line.clone());
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let parts: Vec<&str> = trimmed.split_whitespace().collect();
        if parts.is_empty() {
            continue;
        }
        match parts[0] {
            "FIELDS" => {
                fields = parts[1..].iter().map(|s| (*s).to_string()).collect();
            }
            "SIZE" => {
                sizes.clear();
                for &p in &parts[1..] {
                    let v: i64 = p.parse().map_err(|_| {
                        MapError::format(format!("unsupported PCD field metadata: {}", path.display()))
                    })?;
                    if v <= 0 {
                        return Err(MapError::format(format!(
                            "unsupported PCD field metadata: {}",
                            path.display()
                        )));
                    }
                    sizes.push(v as usize);
                }
            }
            "TYPE" => {
                types.clear();
                for &p in &parts[1..] {
                    types.push(p.as_bytes().first().copied().unwrap_or(b'F'));
                }
            }
            "COUNT" => {
                counts.clear();
                for &p in &parts[1..] {
                    let v: i64 = p.parse().map_err(|_| {
                        MapError::format(format!("unsupported PCD field metadata: {}", path.display()))
                    })?;
                    if v <= 0 {
                        return Err(MapError::format(format!(
                            "unsupported PCD field metadata: {}",
                            path.display()
                        )));
                    }
                    counts.push(v as usize);
                }
            }
            "POINTS" if parts.len() >= 2 => {
                points = parts[1].parse::<u64>().map_err(|_| {
                    MapError::format(format!("invalid PCD header: {}", path.display()))
                })?;
                has_points = true;
            }
            "DATA" if parts.len() >= 2 => {
                data = parts[1].to_string();
                break;
            }
            _ => {}
        }
    }

    if fields.is_empty() || data.is_empty() || !has_points {
        return Err(MapError::format(format!(
            "invalid PCD header: {}",
            path.display()
        )));
    }
    if sizes.is_empty() {
        sizes = vec![4; fields.len()];
    }
    if types.is_empty() {
        types = vec![b'F'; fields.len()];
    }
    if counts.is_empty() {
        counts = vec![1; fields.len()];
    }
    if sizes.len() != fields.len() || types.len() != fields.len() || counts.len() != fields.len() {
        return Err(MapError::format(format!(
            "unsupported PCD field metadata: {}",
            path.display()
        )));
    }

    let header = RawPcdHeader {
        lines,
        fields,
        sizes,
        types,
        counts,
        points,
        data,
        payload_offset,
    };

    if header.field_index("x").is_none()
        || header.field_index("y").is_none()
        || header.field_index("z").is_none()
    {
        return Err(MapError::format(format!(
            "PCD is missing x/y/z fields: {}",
            path.display()
        )));
    }
    for i in 0..header.fields.len() {
        let sz = header.sizes[i];
        let ty = header.types[i];
        let valid = (ty == b'F' && (sz == 4 || sz == 8))
            || ((ty == b'I' || ty == b'U') && matches!(sz, 1 | 2 | 4 | 8));
        if header.counts[i] == 0 || !valid {
            return Err(MapError::format(format!(
                "unsupported PCD field metadata: {}",
                path.display()
            )));
        }
    }
    for name in ["x", "y", "z", "intensity"] {
        if let Some(idx) = header.field_index(name) {
            if header.counts[idx] != 1 {
                return Err(MapError::format(format!(
                    "PCD geometry and intensity fields require COUNT 1: {}",
                    path.display()
                )));
            }
        }
    }
    if header.data != "ascii" && header.data != "binary" && header.data != "binary_compressed" {
        return Err(MapError::format(format!(
            "unsupported PCD DATA mode: {}",
            header.data
        )));
    }
    if header.data == "binary" {
        if let Some(file_len) = file_len {
            let stride = header.stride() as u64;
            let expected = header.points.checked_mul(stride).ok_or_else(|| {
                MapError::format(format!(
                    "truncated or inconsistent binary PCD point data: {}",
                    path.display()
                ))
            })?;
            let remaining = file_len.saturating_sub(header.payload_offset);
            if file_len < header.payload_offset || remaining != expected {
                return Err(MapError::format(format!(
                    "truncated or inconsistent binary PCD point data: {}",
                    path.display()
                )));
            }
        }
    }
    Ok(header)
}

fn read_pcd_header(reader: &mut BufReader<File>, path: &Path) -> MapResult<RawPcdHeader> {
    let file_len = reader
        .get_ref()
        .metadata()
        .map_err(|e| MapError::io(format!("failed to stat PCD {}: {e}", path.display())))?
        .len();
    read_pcd_header_from_buf(reader, path, Some(file_len))
}

#[inline(always)]
fn read_le_f32(buf: &[u8], off: usize) -> f32 {
    f32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]])
}

#[inline]
fn read_scalar_f32(row: &[u8], header: &RawPcdHeader, offsets: &[usize], idx: usize) -> MapResult<f32> {
    let off = offsets[idx];
    let sz = header.sizes[idx];
    let ty = header.types[idx];
    let v = match (ty, sz) {
        (b'F', 4) => f32::from_le_bytes([row[off], row[off + 1], row[off + 2], row[off + 3]]),
        (b'F', 8) => f64::from_le_bytes([
            row[off],
            row[off + 1],
            row[off + 2],
            row[off + 3],
            row[off + 4],
            row[off + 5],
            row[off + 6],
            row[off + 7],
        ]) as f32,
        (b'U', 1) => row[off] as f32,
        (b'U', 2) => u16::from_le_bytes([row[off], row[off + 1]]) as f32,
        (b'U', 4) => u32::from_le_bytes([row[off], row[off + 1], row[off + 2], row[off + 3]]) as f32,
        (b'U', 8) => u64::from_le_bytes([
            row[off],
            row[off + 1],
            row[off + 2],
            row[off + 3],
            row[off + 4],
            row[off + 5],
            row[off + 6],
            row[off + 7],
        ]) as f32,
        (b'I', 1) => (row[off] as i8) as f32,
        (b'I', 2) => i16::from_le_bytes([row[off], row[off + 1]]) as f32,
        (b'I', 4) => i32::from_le_bytes([row[off], row[off + 1], row[off + 2], row[off + 3]]) as f32,
        (b'I', 8) => i64::from_le_bytes([
            row[off],
            row[off + 1],
            row[off + 2],
            row[off + 3],
            row[off + 4],
            row[off + 5],
            row[off + 6],
            row[off + 7],
        ]) as f32,
        _ => {
            return Err(MapError::format(format!(
                "unsupported PCD scalar field: {}",
                header.fields[idx]
            )));
        }
    };
    Ok(v)
}

fn read_ascii_row<R: BufRead>(
    reader: &mut R,
    expected_scalars: usize,
    path: &Path,
    line_buf: &mut String,
) -> MapResult<bool> {
    loop {
        line_buf.clear();
        let n = reader
            .read_line(line_buf)
            .map_err(|e| MapError::io(format!("failed to read ASCII PCD {}: {e}", path.display())))?;
        if n == 0 {
            return Ok(false);
        }
        if line_buf.ends_with('\n') {
            line_buf.pop();
        }
        if line_buf.ends_with('\r') {
            line_buf.pop();
        }
        let cleaned = line_buf.trim();
        if cleaned.is_empty() || cleaned.starts_with('#') {
            continue;
        }
        let count = line_buf.split_whitespace().count();
        if count != expected_scalars {
            return Err(MapError::format(format!(
                "inconsistent ASCII PCD point data: {}",
                path.display()
            )));
        }
        return Ok(true);
    }
}

fn decompress_pcd_payload<R: Read>(
    reader: &mut R,
    header: &RawPcdHeader,
    path: &Path,
) -> MapResult<Vec<u8>> {
    let mut size_buf = [0u8; 8];
    reader.read_exact(&mut size_buf).map_err(|_| {
        MapError::format(format!(
            "truncated binary_compressed PCD header: {}",
            path.display()
        ))
    })?;
    let comp_size = u32::from_le_bytes([size_buf[0], size_buf[1], size_buf[2], size_buf[3]]) as usize;
    let uncomp_size =
        u32::from_le_bytes([size_buf[4], size_buf[5], size_buf[6], size_buf[7]]) as u64;
    let expected = header
        .points
        .checked_mul(header.stride() as u64)
        .ok_or_else(|| {
            MapError::format(format!(
                "truncated or inconsistent binary_compressed PCD point data: {}",
                path.display()
            ))
        })?;
    if uncomp_size != expected {
        return Err(MapError::format(format!(
            "truncated or inconsistent binary_compressed PCD point data: {}",
            path.display()
        )));
    }
    let mut compressed = vec![0u8; comp_size];
    reader.read_exact(&mut compressed).map_err(|_| {
        MapError::format(format!(
            "truncated binary_compressed PCD payload: {}",
            path.display()
        ))
    })?;
    lzf_decompress(&compressed, uncomp_size as usize).ok_or_else(|| {
        MapError::format(format!(
            "corrupt LZF binary_compressed PCD payload: {}",
            path.display()
        ))
    })
}

fn decode_binary_f32_slice(
    payload: &[u8],
    stride: usize,
    x_off: usize,
    y_off: usize,
    z_off: usize,
    i_off: Option<usize>,
) -> (Vec<LtMapDufoPointXyzi>, bool) {
    let mut points = Vec::with_capacity(payload.len() / stride);
    let mut all_finite = true;
    if let Some(ioff) = i_off {
        for row in payload.chunks_exact(stride) {
            let x = read_le_f32(row, x_off);
            let y = read_le_f32(row, y_off);
            let z = read_le_f32(row, z_off);
            if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                all_finite = false;
            }
            points.push(LtMapDufoPointXyzi {
                x,
                y,
                z,
                intensity: read_le_f32(row, ioff),
            });
        }
    } else {
        for row in payload.chunks_exact(stride) {
            let x = read_le_f32(row, x_off);
            let y = read_le_f32(row, y_off);
            let z = read_le_f32(row, z_off);
            if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                all_finite = false;
            }
            points.push(LtMapDufoPointXyzi {
                x,
                y,
                z,
                intensity: 1.0_f32,
            });
        }
    }
    (points, all_finite)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BinaryPcdKind {
    Other,
    XyzF32,
    XyziF32,
}

fn classify_binary_pcd(header: &RawPcdHeader) -> BinaryPcdKind {
    if header.data != "binary" {
        return BinaryPcdKind::Other;
    }
    let is_f32 = |i: usize| header.types[i] == b'F' && header.sizes[i] == 4 && header.counts[i] == 1;
    match header.fields.len() {
        4 if header.fields[0] == "x"
            && header.fields[1] == "y"
            && header.fields[2] == "z"
            && header.fields[3] == "intensity"
            && is_f32(0)
            && is_f32(1)
            && is_f32(2)
            && is_f32(3) =>
        {
            BinaryPcdKind::XyziF32
        }
        3 if header.fields[0] == "x"
            && header.fields[1] == "y"
            && header.fields[2] == "z"
            && is_f32(0)
            && is_f32(1)
            && is_f32(2) =>
        {
            BinaryPcdKind::XyzF32
        }
        _ => BinaryPcdKind::Other,
    }
}

#[allow(clippy::too_many_arguments)]
fn read_binary_f32_parallel(
    path: &Path,
    header: &RawPcdHeader,
    x_off: usize,
    y_off: usize,
    z_off: usize,
    i_off: Option<usize>,
    num_threads: usize,
) -> MapResult<(Vec<LtMapDufoPointXyzi>, bool)> {
    let count = usize::try_from(header.points)
        .map_err(|_| MapError::overflow("PCD point count exceeds addressable memory"))?;
    let stride = header.stride();
    let workers = num_threads.min(8).min(count / 32_768).max(1);
    let chunk_pts = count.div_ceil(workers);
    let payload_off = header.payload_offset;
    let mut points = vec![LtMapDufoPointXyzi::default(); count];

    let results: Vec<MapResult<bool>> = std::thread::scope(|scope| {
        let handles: Vec<_> = points
            .chunks_mut(chunk_pts)
            .enumerate()
            .map(|(chunk_idx, dst)| {
                let start_pt = chunk_idx * chunk_pts;
                scope.spawn(move || -> MapResult<bool> {
                    let mut file = File::open(path).map_err(|_| {
                        MapError::io(format!("failed to open PCD: {}", path.display()))
                    })?;
                    let seek_pos = payload_off + (start_pt as u64) * (stride as u64);
                    file.seek(SeekFrom::Start(seek_pos)).map_err(|_| {
                        MapError::format(format!("truncated PCD point data: {}", path.display()))
                    })?;
                    let batch_pts = ((512 * 1024) / stride).max(1);
                    let mut buf = vec![0u8; dst.len().min(batch_pts) * stride];
                    let mut written = 0usize;
                    let mut all_finite = true;
                    while written < dst.len() {
                        let batch = (dst.len() - written).min(batch_pts);
                        let bytes = batch * stride;
                        file.read_exact(&mut buf[..bytes]).map_err(|_| {
                            MapError::format(format!("truncated PCD point data: {}", path.display()))
                        })?;
                        if let Some(ioff) = i_off {
                            for (row, out) in buf[..bytes]
                                .chunks_exact(stride)
                                .zip(dst[written..written + batch].iter_mut())
                            {
                                let x = read_le_f32(row, x_off);
                                let y = read_le_f32(row, y_off);
                                let z = read_le_f32(row, z_off);
                                if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                                    all_finite = false;
                                }
                                *out = LtMapDufoPointXyzi {
                                    x,
                                    y,
                                    z,
                                    intensity: read_le_f32(row, ioff),
                                };
                            }
                        } else {
                            for (row, out) in buf[..bytes]
                                .chunks_exact(stride)
                                .zip(dst[written..written + batch].iter_mut())
                            {
                                let x = read_le_f32(row, x_off);
                                let y = read_le_f32(row, y_off);
                                let z = read_le_f32(row, z_off);
                                if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                                    all_finite = false;
                                }
                                *out = LtMapDufoPointXyzi {
                                    x,
                                    y,
                                    z,
                                    intensity: 1.0_f32,
                                };
                            }
                        }
                        written += batch;
                    }
                    Ok(all_finite)
                })
            })
            .collect();
        handles.into_iter().map(|h| h.join().unwrap()).collect()
    });

    let mut all_finite = true;
    for res in results {
        all_finite &= res?;
    }
    Ok((points, all_finite))
}

fn read_pcd_xyzi_checked(
    path: &Path,
    num_threads: usize,
) -> MapResult<(Vec<LtMapDufoPointXyzi>, Option<bool>, BinaryPcdKind)> {
    let file_len = fs::metadata(path)
        .map_err(|_| MapError::io(format!("failed to open PCD: {}", path.display())))?
        .len();
    if file_len <= SMALL_PCD_READ_BYTES {
        let raw = fs::read(path)
            .map_err(|_| MapError::io(format!("failed to open PCD: {}", path.display())))?;
        let mut cursor = Cursor::new(raw.as_slice());
        let header = read_pcd_header_from_buf(&mut cursor, path, Some(raw.len() as u64))?;
        let kind = classify_binary_pcd(&header);
        let x_idx = header.field_index("x").unwrap();
        let y_idx = header.field_index("y").unwrap();
        let z_idx = header.field_index("z").unwrap();
        let i_idx = header.field_index("intensity");
        let count = usize::try_from(header.points)
            .map_err(|_| MapError::overflow("PCD point count exceeds addressable memory"))?;
        if header.data == "binary" && count > 0 {
            let stride = header.stride();
            let offsets = header.field_offsets(true);
            let is_f32 = |idx: usize| {
                header.types[idx] == b'F' && header.sizes[idx] == 4 && header.counts[idx] == 1
            };
            if is_f32(x_idx) && is_f32(y_idx) && is_f32(z_idx) && i_idx.map_or(true, is_f32) {
                let start = header.payload_offset as usize;
                let payload = &raw[start..start + count * stride];
                let (points, all_finite) = decode_binary_f32_slice(
                    payload,
                    stride,
                    offsets[x_idx],
                    offsets[y_idx],
                    offsets[z_idx],
                    i_idx.map(|idx| offsets[idx]),
                );
                return Ok((points, Some(all_finite), kind));
            }
        }
        let (points, finite) = decode_pcd_from_reader(&mut cursor, &header, path)?;
        return Ok((points, finite, kind));
    }

    let file = File::open(path)
        .map_err(|_| MapError::io(format!("failed to open PCD: {}", path.display())))?;
    let mut reader = BufReader::with_capacity(256 * 1024, file);
    let header = read_pcd_header_from_buf(&mut reader, path, Some(file_len))?;
    let kind = classify_binary_pcd(&header);
    if num_threads > 1 && header.data == "binary" {
        let x_idx = header.field_index("x").unwrap();
        let y_idx = header.field_index("y").unwrap();
        let z_idx = header.field_index("z").unwrap();
        let i_idx = header.field_index("intensity");
        let is_f32 = |idx: usize| {
            header.types[idx] == b'F' && header.sizes[idx] == 4 && header.counts[idx] == 1
        };
        let count = usize::try_from(header.points)
            .map_err(|_| MapError::overflow("PCD point count exceeds addressable memory"))?;
        if count >= 131_072
            && is_f32(x_idx)
            && is_f32(y_idx)
            && is_f32(z_idx)
            && i_idx.map_or(true, is_f32)
        {
            drop(reader);
            let offsets = header.field_offsets(true);
            let (points, all_finite) = read_binary_f32_parallel(
                path,
                &header,
                offsets[x_idx],
                offsets[y_idx],
                offsets[z_idx],
                i_idx.map(|idx| offsets[idx]),
                num_threads,
            )?;
            return Ok((points, Some(all_finite), kind));
        }
    }
    let (points, finite) = decode_pcd_from_reader(&mut reader, &header, path)?;
    Ok((points, finite, kind))
}

fn decode_pcd_from_reader<R: BufRead>(
    reader: &mut R,
    header: &RawPcdHeader,
    path: &Path,
) -> MapResult<(Vec<LtMapDufoPointXyzi>, Option<bool>)> {
    let x_idx = header.field_index("x").unwrap();
    let y_idx = header.field_index("y").unwrap();
    let z_idx = header.field_index("z").unwrap();
    let i_idx = header.field_index("intensity");
    let count = usize::try_from(header.points)
        .map_err(|_| MapError::overflow("PCD point count exceeds addressable memory"))?;
    let mut points = Vec::with_capacity(count);

    if header.data == "ascii" {
        let offsets = header.field_offsets(false);
        let expected_scalars = header.total_ascii_scalars();
        let x_col = offsets[x_idx];
        let y_col = offsets[y_idx];
        let z_col = offsets[z_idx];
        let i_col = i_idx.map(|idx| offsets[idx]);
        let mut line = String::new();
        while read_ascii_row(reader, expected_scalars, path, &mut line)? {
            let mut vals = line.split_whitespace();
            let mut x = 0.0_f32;
            let mut y = 0.0_f32;
            let mut z = 0.0_f32;
            let mut intensity = 1.0_f32;
            for col in 0..expected_scalars {
                let tok = vals.next().unwrap();
                if col == x_col {
                    x = tok.parse::<f32>().map_err(|_| {
                        MapError::format(format!("invalid ASCII float in {}", path.display()))
                    })?;
                } else if col == y_col {
                    y = tok.parse::<f32>().map_err(|_| {
                        MapError::format(format!("invalid ASCII float in {}", path.display()))
                    })?;
                } else if col == z_col {
                    z = tok.parse::<f32>().map_err(|_| {
                        MapError::format(format!("invalid ASCII float in {}", path.display()))
                    })?;
                } else if i_col == Some(col) {
                    intensity = tok.parse::<f32>().map_err(|_| {
                        MapError::format(format!("invalid ASCII float in {}", path.display()))
                    })?;
                }
            }
            points.push(LtMapDufoPointXyzi { x, y, z, intensity });
        }
        if points.len() as u64 != header.points {
            return Err(MapError::format(format!(
                "truncated or inconsistent ASCII PCD point data: {}",
                path.display()
            )));
        }
        return Ok((points, None));
    }

    if count == 0 {
        return Ok((points, Some(true)));
    }

    let stride = header.stride();
    let offsets = header.field_offsets(true);
    let is_f32 =
        |idx: usize| header.types[idx] == b'F' && header.sizes[idx] == 4 && header.counts[idx] == 1;
    let f32_geom = is_f32(x_idx) && is_f32(y_idx) && is_f32(z_idx) && i_idx.map_or(true, is_f32);

    if header.data == "binary_compressed" {
        let data = decompress_pcd_payload(reader, header, path)?;
        let mut field_bases = Vec::with_capacity(header.fields.len());
        let mut base = 0usize;
        for idx in 0..header.fields.len() {
            field_bases.push(base);
            base += count * header.counts[idx] * header.sizes[idx];
        }
        if f32_geom {
            let xb = field_bases[x_idx];
            let yb = field_bases[y_idx];
            let zb = field_bases[z_idx];
            let ib = i_idx.map(|idx| field_bases[idx]);
            for i in 0..count {
                let off = i * 4;
                points.push(LtMapDufoPointXyzi {
                    x: read_le_f32(&data, xb + off),
                    y: read_le_f32(&data, yb + off),
                    z: read_le_f32(&data, zb + off),
                    intensity: ib.map_or(1.0_f32, |b| read_le_f32(&data, b + off)),
                });
            }
        } else {
            let mut row_tmp = vec![0u8; stride];
            for i in 0..count {
                for f in 0..header.fields.len() {
                    let fsz = header.counts[f] * header.sizes[f];
                    let src_off = field_bases[f] + i * fsz;
                    row_tmp[offsets[f]..offsets[f] + fsz]
                        .copy_from_slice(&data[src_off..src_off + fsz]);
                }
                points.push(LtMapDufoPointXyzi {
                    x: read_scalar_f32(&row_tmp, header, &offsets, x_idx)?,
                    y: read_scalar_f32(&row_tmp, header, &offsets, y_idx)?,
                    z: read_scalar_f32(&row_tmp, header, &offsets, z_idx)?,
                    intensity: match i_idx {
                        Some(idx) => read_scalar_f32(&row_tmp, header, &offsets, idx)?,
                        None => 1.0_f32,
                    },
                });
            }
        }
        return Ok((points, None));
    }

    let x_off = offsets[x_idx];
    let y_off = offsets[y_idx];
    let z_off = offsets[z_idx];
    let i_off = i_idx.map(|idx| offsets[idx]);
    let chunk_points = (BULK_READ_CHUNK_BYTES / stride).max(1);
    let mut chunk_buf = vec![0u8; count.min(chunk_points) * stride];
    let mut remaining = count;
    let mut all_finite = true;

    while remaining > 0 {
        let batch = remaining.min(chunk_points);
        let bytes = batch * stride;
        reader.read_exact(&mut chunk_buf[..bytes]).map_err(|_| {
            MapError::format(format!("truncated PCD point data: {}", path.display()))
        })?;
        if f32_geom {
            if let Some(ioff) = i_off {
                for row in chunk_buf[..bytes].chunks_exact(stride) {
                    let x = read_le_f32(row, x_off);
                    let y = read_le_f32(row, y_off);
                    let z = read_le_f32(row, z_off);
                    if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                        all_finite = false;
                    }
                    points.push(LtMapDufoPointXyzi {
                        x,
                        y,
                        z,
                        intensity: read_le_f32(row, ioff),
                    });
                }
            } else {
                for row in chunk_buf[..bytes].chunks_exact(stride) {
                    let x = read_le_f32(row, x_off);
                    let y = read_le_f32(row, y_off);
                    let z = read_le_f32(row, z_off);
                    if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                        all_finite = false;
                    }
                    points.push(LtMapDufoPointXyzi {
                        x,
                        y,
                        z,
                        intensity: 1.0_f32,
                    });
                }
            }
        } else {
            for row in chunk_buf[..bytes].chunks_exact(stride) {
                let x = read_scalar_f32(row, header, &offsets, x_idx)?;
                let y = read_scalar_f32(row, header, &offsets, y_idx)?;
                let z = read_scalar_f32(row, header, &offsets, z_idx)?;
                if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                    all_finite = false;
                }
                points.push(LtMapDufoPointXyzi {
                    x,
                    y,
                    z,
                    intensity: match i_idx {
                        Some(idx) => read_scalar_f32(row, header, &offsets, idx)?,
                        None => 1.0_f32,
                    },
                });
            }
        }
        remaining -= batch;
    }

    Ok((points, Some(all_finite)))
}

pub fn read_pcd_xyzi(path: &Path) -> MapResult<Vec<LtMapDufoPointXyzi>> {
    let (points, _, _) = read_pcd_xyzi_checked(path, 1)?;
    Ok(points)
}

pub fn write_pcd_xyzi(path: &Path, points: &[LtMapDufoPointXyzi]) -> MapResult<()> {
    let file = File::create(path)
        .map_err(|_| MapError::io(format!("failed to write PCD: {}", path.display())))?;
    let mut out = BufWriter::with_capacity(PARTITION_OUT_BUF_BYTES, file);
    let header = format!(
        "# .PCD v0.7 - Point Cloud Data file format\n\
         VERSION 0.7\n\
         FIELDS x y z intensity\n\
         SIZE 4 4 4 4\n\
         TYPE F F F F\n\
         COUNT 1 1 1 1\n\
         WIDTH {}\n\
         HEIGHT 1\n\
         VIEWPOINT 0 0 0 1 0 0 0\n\
         POINTS {}\n\
         DATA binary\n",
        points.len(),
        points.len()
    );
    out.write_all(header.as_bytes())
        .map_err(|_| MapError::io(format!("failed to write PCD: {}", path.display())))?;
    let mut buf = Vec::with_capacity(points.len().min(65_536) * 16);
    for chunk in points.chunks(65_536) {
        buf.clear();
        for p in chunk {
            buf.extend_from_slice(&p.x.to_le_bytes());
            buf.extend_from_slice(&p.y.to_le_bytes());
            buf.extend_from_slice(&p.z.to_le_bytes());
            buf.extend_from_slice(&p.intensity.to_le_bytes());
        }
        out.write_all(&buf)
            .map_err(|_| MapError::io(format!("failed to finish PCD output: {}", path.display())))?;
    }
    out.flush()
        .map_err(|_| MapError::io(format!("failed to finish PCD output: {}", path.display())))?;
    Ok(())
}

fn write_partition_header<W: Write>(
    out: &mut W,
    header: &RawPcdHeader,
    points: u64,
    force_binary: bool,
) -> MapResult<()> {
    let mut has_width = false;
    let mut has_height = false;
    for line in &header.lines {
        let key = line.split_whitespace().next().unwrap_or("");
        match key {
            "WIDTH" => {
                writeln!(out, "WIDTH {points}")
                    .map_err(|_| MapError::io("failed to write PCD partition header"))?;
                has_width = true;
            }
            "HEIGHT" => {
                writeln!(out, "HEIGHT 1")
                    .map_err(|_| MapError::io("failed to write PCD partition header"))?;
                has_height = true;
            }
            "POINTS" => {
                writeln!(out, "POINTS {points}")
                    .map_err(|_| MapError::io("failed to write PCD partition header"))?;
            }
            "DATA" => {
                if !has_width {
                    writeln!(out, "WIDTH {points}")
                        .map_err(|_| MapError::io("failed to write PCD partition header"))?;
                }
                if !has_height {
                    writeln!(out, "HEIGHT 1")
                        .map_err(|_| MapError::io("failed to write PCD partition header"))?;
                }
                if force_binary {
                    writeln!(out, "DATA binary")
                        .map_err(|_| MapError::io("failed to write PCD partition header"))?;
                } else {
                    writeln!(out, "{line}")
                        .map_err(|_| MapError::io("failed to write PCD partition header"))?;
                }
            }
            _ => {
                writeln!(out, "{line}")
                    .map_err(|_| MapError::io("failed to write PCD partition header"))?;
            }
        }
    }
    Ok(())
}

fn write_removed_from_mem(
    path: &Path,
    source: &[LtMapDufoPointXyzi],
    remove_mask: &[u8],
    removed_count: u64,
    with_intensity: bool,
) -> MapResult<()> {
    let file = File::create(path)
        .map_err(|_| MapError::io(format!("failed to write PCD: {}", path.display())))?;
    let mut out = BufWriter::with_capacity(PARTITION_OUT_BUF_BYTES, file);
    let header = if with_intensity {
        format!(
            "# .PCD v0.7 - Point Cloud Data file format\n\
             VERSION 0.7\n\
             FIELDS x y z intensity\n\
             SIZE 4 4 4 4\n\
             TYPE F F F F\n\
             COUNT 1 1 1 1\n\
             WIDTH {removed_count}\n\
             HEIGHT 1\n\
             VIEWPOINT 0 0 0 1 0 0 0\n\
             POINTS {removed_count}\n\
             DATA binary\n"
        )
    } else {
        format!(
            "# .PCD v0.7 - Point Cloud Data file format\n\
             VERSION 0.7\n\
             FIELDS x y z\n\
             SIZE 4 4 4\n\
             TYPE F F F\n\
             COUNT 1 1 1\n\
             WIDTH {removed_count}\n\
             HEIGHT 1\n\
             VIEWPOINT 0 0 0 1 0 0 0\n\
             POINTS {removed_count}\n\
             DATA binary\n"
        )
    };
    out.write_all(header.as_bytes())
        .map_err(|_| MapError::io(format!("failed to write PCD: {}", path.display())))?;
    let stride = if with_intensity { 16 } else { 12 };
    let mut buf = Vec::with_capacity(removed_count.min(65_536) as usize * stride);
    for (p, &flag) in source.iter().zip(remove_mask.iter()) {
        if flag == 0 {
            continue;
        }
        buf.extend_from_slice(&p.x.to_le_bytes());
        buf.extend_from_slice(&p.y.to_le_bytes());
        buf.extend_from_slice(&p.z.to_le_bytes());
        if with_intensity {
            buf.extend_from_slice(&p.intensity.to_le_bytes());
        }
        if buf.len() >= 65_536 * stride {
            out.write_all(&buf)
                .map_err(|_| MapError::io("failed to finish PCD partition outputs"))?;
            buf.clear();
        }
    }
    if !buf.is_empty() {
        out.write_all(&buf)
            .map_err(|_| MapError::io("failed to finish PCD partition outputs"))?;
    }
    out.flush()
        .map_err(|_| MapError::io("failed to finish PCD partition outputs"))
}

fn write_removed_from_source(
    source: &Path,
    removed: &Path,
    remove_mask: &[u8],
) -> MapResult<()> {
    let file = File::open(source)
        .map_err(|_| MapError::io(format!("failed to open PCD: {}", source.display())))?;
    let mut reader = BufReader::with_capacity(256 * 1024, file);
    let header = read_pcd_header(&mut reader, source)?;
    if remove_mask.len() as u64 != header.points || !remove_mask.iter().all(|&v| v <= 1) {
        return Err(MapError::invalid_arg(
            "PCD partition mask must contain one 0/1 entry per source point",
        ));
    }
    let removed_count = remove_mask.iter().filter(|&&v| v == 1).count() as u64;
    let removed_file = File::create(removed)
        .map_err(|_| MapError::io("failed to open PCD partition outputs"))?;
    let mut removed_out = BufWriter::with_capacity(PARTITION_OUT_BUF_BYTES, removed_file);
    let force_binary = header.data == "binary_compressed";
    write_partition_header(&mut removed_out, &header, removed_count, force_binary)?;

    if header.data == "binary" {
        let stride = header.stride();
        let total = remove_mask.len();
        if total > 0 {
            let chunk_points = (BULK_READ_CHUNK_BYTES / stride).max(1);
            let mut in_buf = vec![0u8; total.min(chunk_points) * stride];
            let mut offset = 0usize;
            while offset < total {
                let batch = (total - offset).min(chunk_points);
                let bytes = batch * stride;
                reader.read_exact(&mut in_buf[..bytes]).map_err(|_| {
                    MapError::format(format!("truncated PCD point data: {}", source.display()))
                })?;
                let mut j = 0usize;
                while j < batch {
                    if remove_mask[offset + j] == 0 {
                        j += 1;
                        continue;
                    }
                    let mut run_end = j + 1;
                    while run_end < batch && remove_mask[offset + run_end] != 0 {
                        run_end += 1;
                    }
                    removed_out
                        .write_all(&in_buf[j * stride..run_end * stride])
                        .map_err(|_| MapError::io("failed to finish PCD partition outputs"))?;
                    j = run_end;
                }
                offset += batch;
            }
        }
    } else if header.data == "binary_compressed" {
        let data = decompress_pcd_payload(&mut reader, &header, source)?;
        let count = remove_mask.len();
        let stride = header.stride();
        let offsets = header.field_offsets(true);
        let mut field_bases = Vec::with_capacity(header.fields.len());
        let mut base = 0usize;
        for f in 0..header.fields.len() {
            field_bases.push(base);
            base += count * header.counts[f] * header.sizes[f];
        }
        let mut row = vec![0u8; stride];
        for (i, &flag) in remove_mask.iter().enumerate() {
            if flag == 0 {
                continue;
            }
            for f in 0..header.fields.len() {
                let fsz = header.counts[f] * header.sizes[f];
                let src_off = field_bases[f] + i * fsz;
                row[offsets[f]..offsets[f] + fsz].copy_from_slice(&data[src_off..src_off + fsz]);
            }
            removed_out
                .write_all(&row)
                .map_err(|_| MapError::io("failed to finish PCD partition outputs"))?;
        }
    } else {
        let expected_scalars = header.total_ascii_scalars();
        let mut line = String::new();
        for &flag in remove_mask {
            if !read_ascii_row(&mut reader, expected_scalars, source, &mut line)? {
                return Err(MapError::format(format!(
                    "truncated ASCII PCD point data: {}",
                    source.display()
                )));
            }
            if flag != 0 {
                writeln!(removed_out, "{line}")
                    .map_err(|_| MapError::io("failed to finish PCD partition outputs"))?;
            }
        }
        if read_ascii_row(&mut reader, expected_scalars, source, &mut line)? {
            return Err(MapError::format(format!(
                "inconsistent ASCII PCD point count: {}",
                source.display()
            )));
        }
    }
    removed_out
        .flush()
        .map_err(|_| MapError::io("failed to finish PCD partition outputs"))
}

fn backup_map_pcd(map_pcd: &Path, backup_pcd: &Path) -> Result<(), String> {
    if backup_pcd.exists() {
        return Ok(());
    }
    if fs::hard_link(map_pcd, backup_pcd).is_err() {
        fs::copy(map_pcd, backup_pcd).map_err(|e| {
            format!(
                "failed to backup map.pcd to {}: {e}",
                backup_pcd.display()
            )
        })?;
    }
    Ok(())
}

pub fn partition_pcd(
    source: &Path,
    clean: &Path,
    removed: &Path,
    remove_mask: &[u8],
) -> MapResult<()> {
    let file = File::open(source)
        .map_err(|_| MapError::io(format!("failed to open PCD: {}", source.display())))?;
    let mut reader = BufReader::with_capacity(256 * 1024, file);
    let header = read_pcd_header(&mut reader, source)?;

    if remove_mask.len() as u64 != header.points || !remove_mask.iter().all(|&v| v <= 1) {
        return Err(MapError::invalid_arg(
            "PCD partition mask must contain one 0/1 entry per source point",
        ));
    }

    let removed_count = remove_mask.iter().filter(|&&v| v == 1).count() as u64;
    let clean_file = File::create(clean)
        .map_err(|_| MapError::io("failed to open PCD partition outputs"))?;
    let removed_file = File::create(removed)
        .map_err(|_| MapError::io("failed to open PCD partition outputs"))?;
    let mut clean_out = BufWriter::with_capacity(PARTITION_OUT_BUF_BYTES, clean_file);
    let mut removed_out = BufWriter::with_capacity(PARTITION_OUT_BUF_BYTES, removed_file);

    let force_binary = header.data == "binary_compressed";
    write_partition_header(
        &mut clean_out,
        &header,
        header.points - removed_count,
        force_binary,
    )?;
    write_partition_header(&mut removed_out, &header, removed_count, force_binary)?;

    if header.data == "binary" {
        let stride = header.stride();
        let total = remove_mask.len();
        if total > 0 {
            let chunk_points = (BULK_READ_CHUNK_BYTES / stride).max(1);
            let mut in_buf = vec![0u8; total.min(chunk_points) * stride];
            let mut offset = 0usize;
            while offset < total {
                let batch = (total - offset).min(chunk_points);
                let bytes = batch * stride;
                reader.read_exact(&mut in_buf[..bytes]).map_err(|_| {
                    MapError::format(format!("truncated PCD point data: {}", source.display()))
                })?;
                let mut j = 0usize;
                while j < batch {
                    let flag = remove_mask[offset + j];
                    let mut run_end = j + 1;
                    while run_end < batch && remove_mask[offset + run_end] == flag {
                        run_end += 1;
                    }
                    let slice = &in_buf[j * stride..run_end * stride];
                    if flag != 0 {
                        removed_out.write_all(slice).map_err(|_| {
                            MapError::io("failed to finish PCD partition outputs")
                        })?;
                    } else {
                        clean_out.write_all(slice).map_err(|_| {
                            MapError::io("failed to finish PCD partition outputs")
                        })?;
                    }
                    j = run_end;
                }
                offset += batch;
            }
        }
    } else if header.data == "binary_compressed" {
        let data = decompress_pcd_payload(&mut reader, &header, source)?;
        let count = remove_mask.len();
        let stride = header.stride();
        let offsets = header.field_offsets(true);
        let mut field_bases = Vec::with_capacity(header.fields.len());
        let mut base = 0usize;
        for f in 0..header.fields.len() {
            field_bases.push(base);
            base += count * header.counts[f] * header.sizes[f];
        }
        let mut row = vec![0u8; stride];
        for (i, &flag) in remove_mask.iter().enumerate() {
            for f in 0..header.fields.len() {
                let fsz = header.counts[f] * header.sizes[f];
                let src_off = field_bases[f] + i * fsz;
                row[offsets[f]..offsets[f] + fsz].copy_from_slice(&data[src_off..src_off + fsz]);
            }
            if flag != 0 {
                removed_out
                    .write_all(&row)
                    .map_err(|_| MapError::io("failed to finish PCD partition outputs"))?;
            } else {
                clean_out
                    .write_all(&row)
                    .map_err(|_| MapError::io("failed to finish PCD partition outputs"))?;
            }
        }
    } else {
        let expected_scalars = header.total_ascii_scalars();
        let mut line = String::new();
        for &flag in remove_mask {
            if !read_ascii_row(&mut reader, expected_scalars, source, &mut line)? {
                return Err(MapError::format(format!(
                    "truncated ASCII PCD point data: {}",
                    source.display()
                )));
            }
            let target = if flag != 0 {
                &mut removed_out
            } else {
                &mut clean_out
            };
            writeln!(target, "{line}")
                .map_err(|_| MapError::io("failed to finish PCD partition outputs"))?;
        }
        if read_ascii_row(&mut reader, expected_scalars, source, &mut line)? {
            return Err(MapError::format(format!(
                "inconsistent ASCII PCD point count: {}",
                source.display()
            )));
        }
    }

    clean_out
        .flush()
        .map_err(|_| MapError::io("failed to finish PCD partition outputs"))?;
    removed_out
        .flush()
        .map_err(|_| MapError::io("failed to finish PCD partition outputs"))?;
    Ok(())
}

// ============================================================================
// Poses, Sensor Origin, Transactional Save & Full Cleaning Pipeline
// ============================================================================

fn read_lingtu_poses(path: &Path) -> MapResult<(HashMap<String, LtMapDufoPose>, Vec<String>)> {
    let file = File::open(path)
        .map_err(|_| MapError::io(format!("failed to open poses.txt: {}", path.display())))?;
    let reader = BufReader::new(file);
    let mut poses = HashMap::new();
    let mut order = Vec::new();
    for line_res in reader.lines() {
        let line = line_res
            .map_err(|e| MapError::io(format!("failed to read poses.txt: {e}")))?;
        let parts: Vec<&str> = line.split_whitespace().collect();
        if parts.len() < 8 {
            continue;
        }
        let parse_f64 = |s: &str| {
            s.parse::<f64>()
                .map_err(|_| MapError::format(format!("invalid numeric pose field: {s}")))
        };
        let pose = LtMapDufoPose {
            tx: parse_f64(parts[1])?,
            ty: parse_f64(parts[2])?,
            tz: parse_f64(parts[3])?,
            qw: parse_f64(parts[4])?,
            qx: parse_f64(parts[5])?,
            qy: parse_f64(parts[6])?,
            qz: parse_f64(parts[7])?,
        };
        let name = parts[0].to_string();
        if poses.contains_key(&name) {
            return Err(MapError::format(format!(
                "duplicate scan in poses.txt: {name}"
            )));
        }
        poses.insert(name.clone(), pose);
        order.push(name);
    }
    Ok((poses, order))
}

fn read_sensor_origin(path: &Path) -> MapResult<Option<[f32; 3]>> {
    let Ok(file) = File::open(path) else {
        return Ok(None);
    };
    let reader = BufReader::new(file);
    for line_res in reader.lines() {
        let line = line_res
            .map_err(|e| MapError::io(format!("failed to read scan_origin.txt: {e}")))?;
        let parts: Vec<&str> = line.split_whitespace().collect();
        if parts.is_empty() || parts[0] != "lidar_origin_in_patch" {
            continue;
        }
        if parts.len() != 4 {
            return Err(MapError::format(format!(
                "invalid lidar_origin_in_patch in {}",
                path.display()
            )));
        }
        let parse_f32 = |s: &str| {
            s.parse::<f32>().map_err(|_| {
                MapError::format(format!(
                    "invalid lidar_origin_in_patch in {}",
                    path.display()
                ))
            })
        };
        return Ok(Some([
            parse_f32(parts[1])?,
            parse_f32(parts[2])?,
            parse_f32(parts[3])?,
        ]));
    }
    Ok(None)
}

fn generic_path_string(path: &Path) -> String {
    if path.as_os_str().is_empty() {
        return String::new();
    }
    let s = path.to_string_lossy();
    if cfg!(windows) {
        s.replace('\\', "/")
    } else {
        s.into_owned()
    }
}

fn normalize_absolute_path(path: &Path) -> MapResult<PathBuf> {
    let abs = if path.is_absolute() {
        path.to_path_buf()
    } else {
        std::env::current_dir()
            .map_err(|e| MapError::io(format!("failed to resolve current directory: {e}")))?
            .join(path)
    };
    let mut out = PathBuf::new();
    for comp in abs.components() {
        match comp {
            Component::CurDir => {}
            Component::ParentDir => {
                if !out.pop() {
                    out.push(comp.as_os_str());
                }
            }
            other => out.push(other.as_os_str()),
        }
    }
    Ok(out)
}

pub fn write_cleaned_map(options: &SaveMapOptions, remove_mask: &[u8]) -> CleanStaticResult {
    if options.apply_to_map && remove_mask.iter().all(|&v| v == 1) {
        return CleanStaticResult::fail(
            "empty_clean_map",
            "refusing to replace map.pcd with an empty result; use --dry-run to inspect",
        );
    }

    if let Some(parent) = options.clean_pcd.parent() {
        if !parent.as_os_str().is_empty() {
            if let Err(e) = fs::create_dir_all(parent) {
                return CleanStaticResult::fail("exception", format!("failed to create directory: {e}"));
            }
        }
    }
    if let Some(parent) = options.removed_pcd.parent() {
        if !parent.as_os_str().is_empty() {
            if let Err(e) = fs::create_dir_all(parent) {
                return CleanStaticResult::fail("exception", format!("failed to create directory: {e}"));
            }
        }
    }

    if let Err(e) = partition_pcd(
        &options.map_pcd,
        &options.clean_pcd,
        &options.removed_pcd,
        remove_mask,
    ) {
        return CleanStaticResult::fail("exception", e.message);
    }

    if options.apply_to_map {
        // Hardlink first on the same filesystem so atomic rename of map.pcd
        // preserves the original inode without copying hundreds of megabytes.
        if let Err(msg) = backup_map_pcd(&options.map_pcd, &options.backup_pcd) {
            return CleanStaticResult::fail("backup_failed", msg);
        }

        if options.overwrite && options.tmp_map_pcd.exists() {
            if let Err(e) = fs::remove_file(&options.tmp_map_pcd) {
                return CleanStaticResult::fail(
                    "tmp_remove_failed",
                    format!(
                        "failed to remove stale temp map: {}: {e}",
                        options.tmp_map_pcd.display()
                    ),
                );
            }
        }

        if fs::hard_link(&options.clean_pcd, &options.tmp_map_pcd).is_err() {
            if let Err(e) = fs::copy(&options.clean_pcd, &options.tmp_map_pcd) {
                return CleanStaticResult::fail(
                    "tmp_write_failed",
                    format!(
                        "failed to stage cleaned map: {}: {e}",
                        options.tmp_map_pcd.display()
                    ),
                );
            }
        }

        let mut rename_err = fs::rename(&options.tmp_map_pcd, &options.map_pcd).err();
        if rename_err.is_some() && options.map_pcd.exists() {
            if fs::remove_file(&options.map_pcd).is_ok() {
                rename_err = fs::rename(&options.tmp_map_pcd, &options.map_pcd).err();
            }
        }
        if let Some(e) = rename_err {
            if !options.map_pcd.exists() {
                let _ = fs::copy(&options.backup_pcd, &options.map_pcd);
            }
            let _ = fs::remove_file(&options.tmp_map_pcd);
            return CleanStaticResult::fail(
                "replace_failed",
                format!(
                    "failed to replace map.pcd with cleaned map; backup is {}: {e}",
                    options.backup_pcd.display()
                ),
            );
        }
    }

    let mut res = CleanStaticResult {
        stats: LtMapDufoCleanStats {
            success: 1,
            applied: u8::from(options.apply_to_map),
            ..LtMapDufoCleanStats::default()
        },
        reason_code: "saved".to_string(),
        message: "cleaned map outputs written".to_string(),
        clean_pcd: generic_path_string(&options.clean_pcd),
        removed_pcd: generic_path_string(&options.removed_pcd),
        backup_pcd: if options.apply_to_map {
            generic_path_string(&options.backup_pcd)
        } else {
            String::new()
        },
        under_floor: UnderFloorStats::default(),
        kept_points_xyz: None,
    };
    res.stats.dry_run = 0;
    res
}

struct ScanSpanMeta {
    len: usize,
    first_world: Option<[f32; 3]>,
    last_world: Option<[f32; 3]>,
}

struct MatchedScan {
    path: PathBuf,
    name: String,
    pose: LtMapDufoPose,
}

fn select_keyframes(matched: Vec<MatchedScan>, keyframe_step_m: f64) -> Vec<MatchedScan> {
    if keyframe_step_m <= 0.0 || matched.len() <= 2 {
        return matched;
    }
    // Keep first/last scans and any scan moving >= step or rotating >= 14.3 deg.
    const COS_HALF_ROT_THRESH: f64 = 0.992197667229329; // cos(0.25 / 2)
    let step_sq = keyframe_step_m * keyframe_step_m;
    let quat_norm = |p: &LtMapDufoPose| -> [f64; 4] {
        let inv = 1.0 / (p.qw * p.qw + p.qx * p.qx + p.qy * p.qy + p.qz * p.qz).sqrt();
        [p.qw * inv, p.qx * inv, p.qy * inv, p.qz * inv]
    };

    let mut selected = Vec::with_capacity(matched.len());
    let mut iter = matched.into_iter();
    let first = iter.next().unwrap();
    let mut last_q = quat_norm(&first.pose);
    selected.push(first);

    let rest: Vec<MatchedScan> = iter.collect();
    let last_idx = rest.len() - 1;
    for (idx, scan) in rest.into_iter().enumerate() {
        if idx == last_idx {
            selected.push(scan);
            break;
        }
        let prev = &selected.last().unwrap().pose;
        let cur = &scan.pose;
        let dx = cur.tx - prev.tx;
        let dy = cur.ty - prev.ty;
        let dz = cur.tz - prev.tz;
        let cur_q = quat_norm(cur);
        let dot = (last_q[0] * cur_q[0]
            + last_q[1] * cur_q[1]
            + last_q[2] * cur_q[2]
            + last_q[3] * cur_q[3])
            .abs();
        if dx * dx + dy * dy + dz * dz >= step_sq || dot < COS_HALF_ROT_THRESH {
            last_q = cur_q;
            selected.push(scan);
        }
    }
    selected
}

#[inline(always)]
fn all_points_finite(points: &[LtMapDufoPointXyzi]) -> bool {
    points
        .iter()
        .all(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
}

pub fn clean_static_map(options: &CleanStaticOptions) -> CleanStaticResult {
    if options.map_dir.as_os_str().is_empty() {
        return CleanStaticResult::fail("missing_map_dir", "missing --map-dir");
    }
    if !options.voxel_size_m.is_finite() || options.voxel_size_m <= 0.0 {
        return CleanStaticResult::fail("bad_voxel_size", "voxel size must be positive");
    }
    if !options.max_range_m.is_finite()
        || (options.max_range_m <= 0.0 && options.max_range_m != -1.0)
    {
        return CleanStaticResult::fail("bad_max_range", "max range must be positive or -1");
    }
    if !options.keyframe_step_m.is_finite() || options.keyframe_step_m < 0.0 {
        return CleanStaticResult::fail(
            "bad_keyframe_step",
            "keyframe step must be non-negative",
        );
    }
    if options.dry_run && options.apply_to_map {
        return CleanStaticResult::fail(
            "conflicting_mode",
            "--dry-run cannot be combined with --apply",
        );
    }

    let map_dir = match normalize_absolute_path(&options.map_dir) {
        Ok(p) => p,
        Err(e) => return CleanStaticResult::fail("exception", e.message),
    };
    let map_pcd = map_dir.join("map.pcd");
    let patches_dir = map_dir.join("patches");
    let poses_path = map_dir.join("poses.txt");
    let clean_raw = options
        .output_clean_pcd
        .clone()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| map_dir.join("map.clean.pcd"));
    let removed_raw = options
        .output_removed_pcd
        .clone()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| map_dir.join("map.removed.pcd"));
    let clean_path = match normalize_absolute_path(&clean_raw) {
        Ok(p) => p,
        Err(e) => return CleanStaticResult::fail("exception", e.message),
    };
    let removed_path = match normalize_absolute_path(&removed_raw) {
        Ok(p) => p,
        Err(e) => return CleanStaticResult::fail("exception", e.message),
    };
    let canonical_backup = map_dir.join("map.before_clean.pcd");
    let legacy_backup = map_dir.join("map.pcd.preclean");
    let backup_path = if canonical_backup.exists() || !legacy_backup.exists() {
        canonical_backup.clone()
    } else {
        legacy_backup.clone()
    };
    let tmp_map_path = map_dir.join("map.pcd.tmpclean");
    let scan_origin_path = map_dir.join("scan_origin.txt");

    if !map_pcd.is_file() {
        return CleanStaticResult::fail(
            "missing_map_pcd",
            format!("map.pcd not found: {}", map_pcd.display()),
        );
    }
    if !patches_dir.is_dir() {
        return CleanStaticResult::fail(
            "missing_patches",
            format!("patches directory not found: {}", patches_dir.display()),
        );
    }
    if !poses_path.is_file() {
        return CleanStaticResult::fail(
            "missing_poses",
            format!("poses.txt not found: {}", poses_path.display()),
        );
    }

    let sensor_origin = match options.sensor_origin {
        Some(origin) => origin,
        None => match read_sensor_origin(&scan_origin_path) {
            Ok(Some(origin)) => origin,
            Ok(None) => {
                return CleanStaticResult::fail(
                    "missing_sensor_origin",
                    "provide calibrated --sensor-origin X Y Z or scan_origin.txt",
                );
            }
            Err(e) => return CleanStaticResult::fail("exception", e.message),
        },
    };
    if !sensor_origin.iter().all(|v| v.is_finite()) {
        return CleanStaticResult::fail("bad_sensor_origin", "sensor origin must be finite");
    }

    // Canonicalize output targets and patches_dir at most once instead of per patch.
    let clean_canon = clean_path.exists().then(|| fs::canonicalize(&clean_path).ok()).flatten();
    let removed_canon = removed_path.exists().then(|| fs::canonicalize(&removed_path).ok()).flatten();
    let same_canon = |a: &Path, ac: Option<&PathBuf>, b: &Path| -> bool {
        if a == b {
            return true;
        }
        if let (Some(ca), true) = (ac, b.exists()) {
            if let Ok(cb) = fs::canonicalize(b) {
                return ca == &cb;
            }
        }
        false
    };
    if clean_path == removed_path
        || clean_canon.as_ref().zip(removed_canon.as_ref()).is_some_and(|(a, b)| a == b)
    {
        return CleanStaticResult::fail("bad_output_path", "clean and removed outputs must differ");
    }
    for protected in [
        &map_pcd,
        &poses_path,
        &canonical_backup,
        &legacy_backup,
        &tmp_map_path,
        &scan_origin_path,
    ] {
        if same_canon(&clean_path, clean_canon.as_ref(), protected)
            || same_canon(&removed_path, removed_canon.as_ref(), protected)
        {
            return CleanStaticResult::fail(
                "bad_output_path",
                "outputs cannot overwrite source, poses, backup or staging files",
            );
        }
    }
    if !options.dry_run
        && !options.overwrite
        && ((!options.skip_clean_pcd_write && clean_canon.is_some())
            || removed_canon.is_some()
            || (options.apply_to_map && (backup_path.exists() || tmp_map_path.exists())))
    {
        return CleanStaticResult::fail("output_exists", "output exists; pass --overwrite");
    }

    let mut patches = Vec::new();
    let dir_entries = match fs::read_dir(&patches_dir) {
        Ok(it) => it,
        Err(e) => {
            return CleanStaticResult::fail(
                "exception",
                format!("failed to read patches directory: {e}"),
            );
        }
    };
    for entry_res in dir_entries {
        let entry = match entry_res {
            Ok(e) => e,
            Err(e) => return CleanStaticResult::fail("exception", e.to_string()),
        };
        let path = entry.path();
        if path.is_file() && path.extension().and_then(|s| s.to_str()) == Some("pcd") {
            patches.push(path);
        }
    }
    patches.sort();
    if patches.is_empty() {
        return CleanStaticResult::fail(
            "no_patches",
            format!("no patch PCD files found in {}", patches_dir.display()),
        );
    }
    let patches_dir_canon = if clean_canon.is_some() || removed_canon.is_some() {
        fs::canonicalize(&patches_dir).ok()
    } else {
        None
    };
    let clean_in_patches = clean_canon
        .as_ref()
        .zip(patches_dir_canon.as_ref())
        .filter(|(c, pd)| c.parent() == Some(pd.as_path()))
        .and_then(|(c, _)| c.file_name().map(std::ffi::OsStr::to_os_string));
    let removed_in_patches = removed_canon
        .as_ref()
        .zip(patches_dir_canon.as_ref())
        .filter(|(r, pd)| r.parent() == Some(pd.as_path()))
        .and_then(|(r, _)| r.file_name().map(std::ffi::OsStr::to_os_string));
    for patch in &patches {
        let name = patch.file_name();
        let hit_clean = clean_path == *patch
            || (clean_in_patches.is_some() && name == clean_in_patches.as_deref());
        let hit_removed = removed_path == *patch
            || (removed_in_patches.is_some() && name == removed_in_patches.as_deref());
        if hit_clean || hit_removed {
            return CleanStaticResult::fail(
                "bad_output_path",
                "outputs cannot overwrite scan patches",
            );
        }
    }

    let (poses, patch_order) = match read_lingtu_poses(&poses_path) {
        Ok(v) => v,
        Err(e) => return CleanStaticResult::fail("exception", e.message),
    };
    if poses.is_empty() {
        return CleanStaticResult::fail(
            "no_poses",
            format!("no usable LingTu poses found in {}", poses_path.display()),
        );
    }

    let mut order_map = HashMap::with_capacity(patch_order.len());
    for (idx, name) in patch_order.iter().enumerate() {
        order_map.entry(name.as_str()).or_insert(idx);
    }
    let fallback_rank = patch_order.len();
    patches.sort_by_key(|p| {
        p.file_name()
            .and_then(|s| s.to_str())
            .and_then(|name| order_map.get(name).copied())
            .unwrap_or(fallback_rank)
    });

    let dufo_cfg = match ValidatedConfig::from_raw(&LtMapDufoConfig {
        resolution_m: options.voxel_size_m,
        max_range_m: options.max_range_m as f32,
        num_threads: options.num_threads as u32,
        ..LtMapDufoConfig::default()
    }) {
        Ok(c) => c,
        Err(e) => return CleanStaticResult::fail("exception", e.message),
    };

    let mut matched_scans = Vec::with_capacity(patches.len());
    for patch in &patches {
        let Some(patch_name) = patch.file_name().and_then(|s| s.to_str()) else {
            continue;
        };
        let Some(&pose) = poses.get(patch_name) else {
            continue;
        };
        let norm2 = pose.qw * pose.qw + pose.qx * pose.qx + pose.qy * pose.qy + pose.qz * pose.qz;
        if !pose.tx.is_finite()
            || !pose.ty.is_finite()
            || !pose.tz.is_finite()
            || !norm2.is_finite()
            || norm2 < 1e-12
        {
            return CleanStaticResult::fail(
                "invalid_scan_pose",
                format!("scan pose is not a finite rigid transform: {patch_name}"),
            );
        }
        matched_scans.push(MatchedScan {
            path: patch.clone(),
            name: patch_name.to_string(),
            pose,
        });
    }

    let matched_patches = matched_scans.len() as u64;
    if matched_patches == 0 {
        return CleanStaticResult::fail(
            "no_matched_patch_evidence",
            "no patch PCD files matched poses.txt",
        );
    }

    // Ultra-fast path: `LTDUFO03` cache + single-pass parallel stream-filter avoids
    // materializing `source_map` (187 MB), `remove_mask` (11.7 MB), and `under_floor`.
    let cache_path = map_dir.join(DUFO_CACHE_FILENAME);
    let can_stream_cache = options.keyframe_step_m == 0.0
        && cache_path.is_file()
        && (options.dry_run || (options.skip_clean_pcd_write && options.collect_kept_xyz));
    let expected_digest = if options.keyframe_step_m == 0.0 && cache_path.is_file() {
        let digest_input: Vec<(&str, LtMapDufoPose)> = matched_scans
            .iter()
            .map(|s| (s.name.as_str(), s.pose))
            .collect();
        compute_poses_digest(&digest_input)
    } else {
        0
    };

    if can_stream_cache {
        if let Ok(mut file) = File::open(&map_pcd) {
            if let Ok(meta) = file.metadata() {
                let mut reader = BufReader::with_capacity(64 * 1024, file);
                if let Ok(header) = read_pcd_header_from_buf(&mut reader, &map_pcd, Some(meta.len()))
                {
                    let is_f32 = |idx: usize| {
                        header.types[idx] == b'F' && header.sizes[idx] == 4 && header.counts[idx] == 1
                    };
                    if header.data == "binary" && header.points > 0 {
                        let x_idx = header.field_index("x").unwrap();
                        let y_idx = header.field_index("y").unwrap();
                        let z_idx = header.field_index("z").unwrap();
                        let i_idx = header.field_index("intensity");
                        if is_f32(x_idx)
                            && is_f32(y_idx)
                            && is_f32(z_idx)
                            && i_idx.map_or(true, is_f32)
                        {
                            let count = header.points as usize;
                            if let Some(parsed) = try_parse_cache_v3(
                                &cache_path,
                                &dufo_cfg,
                                sensor_origin,
                                matched_scans.len(),
                                expected_digest,
                                count,
                                options.remove_under_floor,
                                options.remove_under_floor,
                            ) {
                                let pcd_kind = classify_binary_pcd(&header);
                                let offsets = header.field_offsets(true);
                                let stride = header.stride();
                                file = reader.into_inner();
                                if verify_binary_sample_digest(
                                    &mut file,
                                    header.payload_offset,
                                    stride,
                                    offsets[x_idx],
                                    offsets[y_idx],
                                    offsets[z_idx],
                                    count,
                                    parsed.sample_digest,
                                )
                                .unwrap_or(false)
                                {
                                    drop(file);
                                    let collect_removed = !options.dry_run
                                        && matches!(
                                            pcd_kind,
                                            BinaryPcdKind::XyziF32 | BinaryPcdKind::XyzF32
                                        );
                                    let pre_removed = count_mask_bits(&parsed.packed_mask);
                                    let collect_kept = options.collect_kept_xyz
                                        && !(!options.dry_run
                                            && options.apply_to_map
                                            && pre_removed == header.points);
                                    if let Ok(outcome) = stream_filter_cached_binary(
                                        &map_pcd,
                                        &header,
                                        offsets[x_idx],
                                        offsets[y_idx],
                                        offsets[z_idx],
                                        i_idx.map(|i| offsets[i]),
                                        &parsed,
                                        collect_kept,
                                        collect_removed,
                                        dufo_cfg.num_threads,
                                    ) {
                                        if outcome.spans_ok {
                                            if !outcome.all_finite {
                                                return CleanStaticResult::fail(
                                                    "invalid_map_point",
                                                    "map.pcd contains non-finite coordinates",
                                                );
                                            }
                                            if !options.dry_run
                                                && options.apply_to_map
                                                && outcome.removed_count == header.points
                                            {
                                                return CleanStaticResult::fail(
                                                    "empty_clean_map",
                                                    "refusing to replace map.pcd with an empty result; use --dry-run to inspect",
                                                );
                                            }
                                            let source_points = header.points;
                                            let removed_points = outcome.removed_count;
                                            let kept_points = source_points - removed_points;
                                            let mut res = CleanStaticResult {
                                                stats: LtMapDufoCleanStats {
                                                    success: 1,
                                                    dry_run: u8::from(options.dry_run),
                                                    applied: 0,
                                                    _pad: [0; 5],
                                                    unmatched_patch_count: patches.len() as u64
                                                        - matched_patches,
                                                    patch_count: matched_patches,
                                                    pose_count: poses.len() as u64,
                                                    source_points,
                                                    kept_points,
                                                    removed_points,
                                                },
                                                reason_code: if options.dry_run {
                                                    "analyzed".to_string()
                                                } else {
                                                    "cleaned".to_string()
                                                },
                                                message: if options.dry_run {
                                                    "analysis completed; no files written"
                                                        .to_string()
                                                } else {
                                                    "DUFOMap saved-map cleanup completed"
                                                        .to_string()
                                                },
                                                clean_pcd: String::new(),
                                                removed_pcd: String::new(),
                                                backup_pcd: String::new(),
                                                under_floor: parsed.under_floor,
                                                kept_points_xyz: outcome.kept_points,
                                            };
                                            if !options.dry_run {
                                                if let Some(parent) = removed_path.parent() {
                                                    if !parent.as_os_str().is_empty() {
                                                        if let Err(e) = fs::create_dir_all(parent) {
                                                            return CleanStaticResult::fail(
                                                                "exception",
                                                                format!(
                                                                    "failed to create directory: {e}"
                                                                ),
                                                            );
                                                        }
                                                    }
                                                }
                                                let write_res = match pcd_kind {
                                                    BinaryPcdKind::XyziF32 => write_removed_chunks(
                                                        &removed_path,
                                                        &outcome.removed_chunks,
                                                        removed_points,
                                                        true,
                                                    ),
                                                    BinaryPcdKind::XyzF32 => write_removed_chunks(
                                                        &removed_path,
                                                        &outcome.removed_chunks,
                                                        removed_points,
                                                        false,
                                                    ),
                                                    BinaryPcdKind::Other => {
                                                        let full_mask = unpack_mask_bits(
                                                            &parsed.packed_mask,
                                                            count,
                                                            dufo_cfg.num_threads,
                                                        );
                                                        write_removed_from_source(
                                                            &map_pcd,
                                                            &removed_path,
                                                            &full_mask,
                                                        )
                                                    }
                                                };
                                                if let Err(e) = write_res {
                                                    return CleanStaticResult::fail(
                                                        "exception",
                                                        e.message,
                                                    );
                                                }
                                                if options.apply_to_map {
                                                    if let Err(msg) =
                                                        backup_map_pcd(&map_pcd, &backup_path)
                                                    {
                                                        return CleanStaticResult::fail(
                                                            "backup_failed",
                                                            msg,
                                                        );
                                                    }
                                                    res.backup_pcd =
                                                        generic_path_string(&backup_path);
                                                    res.stats.applied = 1;
                                                }
                                                res.removed_pcd =
                                                    generic_path_string(&removed_path);
                                            }
                                            return res;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    let (source_map, finite_checked, pcd_kind) =
        match read_pcd_xyzi_checked(&map_pcd, dufo_cfg.num_threads) {
            Ok(v) => v,
            Err(e) => return CleanStaticResult::fail("exception", e.message),
        };
    if source_map.is_empty() {
        return CleanStaticResult::fail("empty_source_map", "map.pcd contains no points");
    }
    let all_finite = finite_checked.unwrap_or_else(|| all_points_finite(&source_map));
    if !all_finite {
        return CleanStaticResult::fail(
            "invalid_map_point",
            "map.pcd contains non-finite coordinates",
        );
    }

    let mut remove_mask = vec![0u8; source_map.len()];
    let mut under_floor = UnderFloorStats::default();

    // Fallback cache check (for non-streaming CLI `--apply` or non-binary PCDs).
    let cache_hit = if options.keyframe_step_m == 0.0 && cache_path.is_file() {
        try_load_verified_cache(
            &cache_path,
            &dufo_cfg,
            sensor_origin,
            matched_scans.len(),
            expected_digest,
            &source_map,
            options.remove_under_floor,
        )
    } else {
        None
    };

    if let Some((cached_mask, cached_spans, cached_uf, has_uf)) = cache_hit {
        remove_mask = cached_mask;
        if !options.remove_under_floor {
            under_floor.skip_reason = "disabled".into();
        } else if has_uf {
            under_floor = cached_uf;
        } else {
            let frame_poses: Vec<LtMapDufoPose> = matched_scans.iter().map(|s| s.pose).collect();
            under_floor = mark_under_floor_threads(
                &frame_poses,
                sensor_origin,
                &cached_spans,
                &source_map,
                &mut remove_mask,
                dufo_cfg.num_threads,
            );
        }
    } else {
        let all_frames: Vec<(String, PathBuf, LtMapDufoPose)> = if options.remove_under_floor {
            matched_scans
                .iter()
                .map(|s| (s.name.clone(), s.path.clone(), s.pose))
                .collect()
        } else {
            Vec::new()
        };
        let selected_scans = select_keyframes(matched_scans, options.keyframe_step_m);

        let shared_scan_meta: Mutex<HashMap<String, ScanSpanMeta>> =
            Mutex::new(HashMap::with_capacity(if options.remove_under_floor {
                selected_scans.len()
            } else {
                0
            }));
        let collect_meta = options.remove_under_floor;
        let has_scan_points = AtomicBool::new(false);
        let next_scan = AtomicUsize::new(0);
        let first_error: Mutex<Option<(usize, String, String)>> = Mutex::new(None);
        let failed_flag = AtomicBool::new(false);
        let worker_count = dufo_cfg.num_threads.min(selected_scans.len().max(1));

        if dufo_cfg.inflate_unknown <= 1 {
            let target_grid = match TargetGrid::from_points(
                &source_map,
                dufo_cfg.resolution_m,
                dufo_cfg.num_threads,
            ) {
                Ok(g) => g,
                Err(e) => return CleanStaticResult::fail("exception", e.message),
            };
            std::thread::scope(|scope| {
                for _ in 0..worker_count {
                    let target_ref = &target_grid;
                    scope.spawn(|| {
                        let mut scratch = ScanScratch::new();
                        let mut local_meta = Vec::new();
                        loop {
                            if failed_flag.load(Ordering::Relaxed) {
                                break;
                            }
                            let idx = next_scan.fetch_add(1, Ordering::Relaxed);
                            if idx >= selected_scans.len() {
                                break;
                            }
                            let scan = &selected_scans[idx];
                            let points = match read_pcd_xyzi(&scan.path) {
                                Ok(pts) => pts,
                                Err(e) => {
                                    record_scan_error(
                                        &first_error,
                                        &failed_flag,
                                        idx,
                                        "exception",
                                        e.message,
                                    );
                                    break;
                                }
                            };
                            if !all_points_finite(&points) {
                                record_scan_error(
                                    &first_error,
                                    &failed_flag,
                                    idx,
                                    "invalid_scan_point",
                                    format!("scan contains non-finite coordinates: {}", scan.name),
                                );
                                break;
                            }
                            if !points.is_empty() {
                                has_scan_points.store(true, Ordering::Relaxed);
                            }
                            if collect_meta {
                                let xf = PoseTransform::from_pose(&scan.pose);
                                let first_world =
                                    points.first().map(|p| xf.apply_xyz(p.x, p.y, p.z));
                                let last_world =
                                    points.last().map(|p| xf.apply_xyz(p.x, p.y, p.z));
                                local_meta.push((
                                    scan.name.clone(),
                                    ScanSpanMeta {
                                        len: points.len(),
                                        first_world,
                                        last_world,
                                    },
                                ));
                            }
                            if let Err(e) = scratch.integrate_into_target(
                                &dufo_cfg,
                                &points,
                                &scan.pose,
                                sensor_origin,
                                target_ref,
                            ) {
                                record_scan_error(
                                    &first_error,
                                    &failed_flag,
                                    idx,
                                    "exception",
                                    e.message,
                                );
                                break;
                            }
                        }
                        if !local_meta.is_empty() {
                            let mut guard =
                                shared_scan_meta.lock().unwrap_or_else(|e| e.into_inner());
                            for (name, meta) in local_meta {
                                guard.insert(name, meta);
                            }
                        }
                    });
                }
            });
            if let Some((_, reason, message)) =
                first_error.into_inner().unwrap_or_else(|e| e.into_inner())
            {
                return CleanStaticResult::fail(reason, message);
            }
            if !has_scan_points.load(Ordering::Relaxed) {
                return CleanStaticResult::fail(
                    "no_matched_patch_evidence",
                    "no patch PCD files matched poses.txt",
                );
            }
            fill_mask_from_target(
                &target_grid,
                dufo_cfg.resolution_m,
                dufo_cfg.num_threads,
                &source_map,
                &mut remove_mask,
            );
        } else {
            let shared_seen_free: Mutex<FastHashMap<u64, WideBlock>> =
                Mutex::new(fast_map_with_capacity(256));
            std::thread::scope(|scope| {
                for _ in 0..worker_count {
                    scope.spawn(|| {
                        let mut scratch = ScanScratch::new();
                        let mut local_seen = fast_map_with_capacity::<u64, WideBlock>(256);
                        let mut local_meta = Vec::new();
                        loop {
                            if failed_flag.load(Ordering::Relaxed) {
                                break;
                            }
                            let idx = next_scan.fetch_add(1, Ordering::Relaxed);
                            if idx >= selected_scans.len() {
                                break;
                            }
                            let scan = &selected_scans[idx];
                            let points = match read_pcd_xyzi(&scan.path) {
                                Ok(pts) => pts,
                                Err(e) => {
                                    record_scan_error(
                                        &first_error,
                                        &failed_flag,
                                        idx,
                                        "exception",
                                        e.message,
                                    );
                                    break;
                                }
                            };
                            if !all_points_finite(&points) {
                                record_scan_error(
                                    &first_error,
                                    &failed_flag,
                                    idx,
                                    "invalid_scan_point",
                                    format!("scan contains non-finite coordinates: {}", scan.name),
                                );
                                break;
                            }
                            if !points.is_empty() {
                                has_scan_points.store(true, Ordering::Relaxed);
                            }
                            if collect_meta {
                                let xf = PoseTransform::from_pose(&scan.pose);
                                let first_world =
                                    points.first().map(|p| xf.apply_xyz(p.x, p.y, p.z));
                                let last_world =
                                    points.last().map(|p| xf.apply_xyz(p.x, p.y, p.z));
                                local_meta.push((
                                    scan.name.clone(),
                                    ScanSpanMeta {
                                        len: points.len(),
                                        first_world,
                                        last_world,
                                    },
                                ));
                            }
                            if let Err(e) = scratch.integrate_single_scan(
                                &dufo_cfg,
                                &points,
                                &scan.pose,
                                sensor_origin,
                                &mut local_seen,
                            ) {
                                record_scan_error(
                                    &first_error,
                                    &failed_flag,
                                    idx,
                                    "exception",
                                    e.message,
                                );
                                break;
                            }
                        }
                        if !local_seen.is_empty() {
                            let mut guard =
                                shared_seen_free.lock().unwrap_or_else(|e| e.into_inner());
                            merge_block_maps(&mut guard, local_seen);
                        }
                        if !local_meta.is_empty() {
                            let mut guard =
                                shared_scan_meta.lock().unwrap_or_else(|e| e.into_inner());
                            for (name, meta) in local_meta {
                                guard.insert(name, meta);
                            }
                        }
                    });
                }
            });
            if let Some((_, reason, message)) =
                first_error.into_inner().unwrap_or_else(|e| e.into_inner())
            {
                return CleanStaticResult::fail(reason, message);
            }
            if !has_scan_points.load(Ordering::Relaxed) {
                return CleanStaticResult::fail(
                    "no_matched_patch_evidence",
                    "no patch PCD files matched poses.txt",
                );
            }
            let seen_free = shared_seen_free
                .into_inner()
                .unwrap_or_else(|e| e.into_inner());
            fill_remove_mask_from_grid(
                &seen_free,
                dufo_cfg.resolution_m,
                dufo_cfg.num_threads,
                &source_map,
                &mut remove_mask,
            );
        }

        if !options.remove_under_floor {
            under_floor.skip_reason = "disabled".into();
        } else {
            let mut scan_meta = shared_scan_meta
                .into_inner()
                .unwrap_or_else(|e| e.into_inner());
            let mut frame_poses = Vec::with_capacity(all_frames.len());
            let mut frame_spans = Vec::with_capacity(all_frames.len());
            let mut offset = 0usize;
            let mut matched = true;
            let close = |q: &LtMapDufoPointXyzi, p: [f32; 3]| {
                (q.x - p[0]).abs() < 1e-3 && (q.y - p[1]).abs() < 1e-3 && (q.z - p[2]).abs() < 1e-3
            };
            for (name, path, pose) in &all_frames {
                let meta = if let Some(m) = scan_meta.remove(name) {
                    m
                } else {
                    // Only reached when --keyframe-step skipped this patch in the DUFOMap pass.
                    let pts = match read_pcd_xyzi(path) {
                        Ok(pts) => pts,
                        Err(e) => return CleanStaticResult::fail("exception", e.message),
                    };
                    let xf = PoseTransform::from_pose(pose);
                    ScanSpanMeta {
                        len: pts.len(),
                        first_world: pts.first().map(|p| xf.apply_xyz(p.x, p.y, p.z)),
                        last_world: pts.last().map(|p| xf.apply_xyz(p.x, p.y, p.z)),
                    }
                };
                let end = offset.saturating_add(meta.len);
                if end > source_map.len() {
                    matched = false;
                    break;
                }
                if let Some(fw) = meta.first_world {
                    if !close(&source_map[offset], fw) {
                        matched = false;
                        break;
                    }
                }
                if let Some(lw) = meta.last_world {
                    if !close(&source_map[end - 1], lw) {
                        matched = false;
                        break;
                    }
                }
                frame_poses.push(*pose);
                frame_spans.push((offset, end));
                offset = end;
            }
            if matched && offset == source_map.len() {
                under_floor = mark_under_floor_threads(
                    &frame_poses,
                    sensor_origin,
                    &frame_spans,
                    &source_map,
                    &mut remove_mask,
                    dufo_cfg.num_threads,
                );
            } else {
                under_floor.frames = all_frames.len();
                under_floor.skip_reason = "map_patch_mismatch".into();
            }
        }
    }

    let removed_points = remove_mask.iter().filter(|&&v| v == 1).count() as u64;
    let source_points = source_map.len() as u64;
    let kept_points = source_points - removed_points;

    let kept_points_xyz = if options.collect_kept_xyz {
        let mut pts = Vec::with_capacity(kept_points as usize);
        for (p, &m) in source_map.iter().zip(remove_mask.iter()) {
            if m == 0 {
                let xyz = LtMapPointXyz {
                    x: p.x,
                    y: p.y,
                    z: p.z,
                };
                if is_finite_point(xyz) {
                    pts.push(xyz);
                }
            }
        }
        Some(pts)
    } else {
        None
    };

    let mut result = CleanStaticResult {
        stats: LtMapDufoCleanStats {
            success: 1,
            dry_run: u8::from(options.dry_run),
            applied: 0,
            _pad: [0; 5],
            unmatched_patch_count: patches.len() as u64 - matched_patches,
            patch_count: matched_patches,
            pose_count: poses.len() as u64,
            source_points,
            kept_points,
            removed_points,
        },
        reason_code: if options.dry_run {
            "analyzed".to_string()
        } else {
            "cleaned".to_string()
        },
        message: if options.dry_run {
            "analysis completed; no files written".to_string()
        } else {
            "DUFOMap saved-map cleanup completed".to_string()
        },
        clean_pcd: String::new(),
        removed_pcd: String::new(),
        backup_pcd: String::new(),
        under_floor,
        kept_points_xyz,
    };

    if !options.dry_run {
        if options.skip_clean_pcd_write {
            if options.apply_to_map && removed_points == source_points {
                result.stats.success = 0;
                result.reason_code = "empty_clean_map".to_string();
                result.message =
                    "refusing to replace map.pcd with an empty result; use --dry-run to inspect"
                        .to_string();
                result.kept_points_xyz = None;
                return result;
            }
            if let Some(parent) = removed_path.parent() {
                if !parent.as_os_str().is_empty() {
                    if let Err(e) = fs::create_dir_all(parent) {
                        result.stats.success = 0;
                        result.reason_code = "exception".to_string();
                        result.message = format!("failed to create directory: {e}");
                        result.kept_points_xyz = None;
                        return result;
                    }
                }
            }
            let write_res = match pcd_kind {
                BinaryPcdKind::XyziF32 => {
                    write_removed_from_mem(&removed_path, &source_map, &remove_mask, removed_points, true)
                }
                BinaryPcdKind::XyzF32 => {
                    write_removed_from_mem(&removed_path, &source_map, &remove_mask, removed_points, false)
                }
                BinaryPcdKind::Other => {
                    write_removed_from_source(&map_pcd, &removed_path, &remove_mask)
                }
            };
            if let Err(e) = write_res {
                result.stats.success = 0;
                result.reason_code = "exception".to_string();
                result.message = e.message;
                result.kept_points_xyz = None;
                return result;
            }
            if options.apply_to_map {
                if let Err(msg) = backup_map_pcd(&map_pcd, &backup_path) {
                    result.stats.success = 0;
                    result.reason_code = "backup_failed".to_string();
                    result.message = msg;
                    result.kept_points_xyz = None;
                    return result;
                }
                result.backup_pcd = generic_path_string(&backup_path);
                result.stats.applied = 1;
            }
            result.removed_pcd = generic_path_string(&removed_path);
        } else {
            let save_opts = SaveMapOptions {
                map_pcd,
                clean_pcd: clean_path.clone(),
                removed_pcd: removed_path.clone(),
                backup_pcd: backup_path,
                tmp_map_pcd: tmp_map_path,
                overwrite: options.overwrite,
                apply_to_map: options.apply_to_map,
            };
            let saved = write_cleaned_map(&save_opts, &remove_mask);
            if saved.stats.success == 0 {
                result.stats.success = 0;
                result.reason_code = saved.reason_code;
                result.message = saved.message;
                result.kept_points_xyz = None;
                return result;
            }
            result.clean_pcd = generic_path_string(&clean_path);
            result.removed_pcd = generic_path_string(&removed_path);
            result.backup_pcd = saved.backup_pcd;
            result.stats.applied = u8::from(options.apply_to_map);
        }
    }

    result
}

fn record_scan_error(
    slot: &Mutex<Option<(usize, String, String)>>,
    failed_flag: &AtomicBool,
    idx: usize,
    reason: &str,
    message: String,
) {
    failed_flag.store(true, Ordering::Relaxed);
    let mut guard = slot.lock().unwrap_or_else(|e| e.into_inner());
    let replace = match &*guard {
        Some((prev_idx, _, _)) => idx < *prev_idx,
        None => true,
    };
    if replace {
        *guard = Some((idx, reason.to_string(), message));
    }
}

// ============================================================================
// Pure-Rust Unit Tests
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;

    fn pt(x: f32, y: f32, z: f32) -> LtMapDufoPointXyzi {
        LtMapDufoPointXyzi {
            x,
            y,
            z,
            intensity: 1.0,
        }
    }

    fn make_wall_plane(x: f32) -> Vec<LtMapDufoPointXyzi> {
        let mut plane = Vec::new();
        for iy in -20..=20 {
            for iz in -20..=20 {
                plane.push(pt(x, 0.05 * iy as f32, 0.05 * iz as f32));
            }
        }
        plane
    }

    #[test]
    fn test_coordinate_roundtrip_signed_cells() {
        let res = 0.05;
        let origin = to_key(res, 0.0, 0.0, 0.0).unwrap();
        assert_eq!(origin, [DUFO_HALF_MAX_VALUE; 3]);
        for axis in 0..3 {
            for cell in [-81i32, -21, -2, -1, 0, 1, 20, 80] {
                let mut p = [0.025_f32; 3];
                p[axis] = (cell as f32 + 0.5_f32) * 0.05_f32;
                let key = to_key(res, p[0], p[1], p[2]).unwrap();
                let expected = (origin[axis] as i64 + cell as i64) as u32;
                assert_eq!(key[axis], expected);
                let back = to_coord(res, key[0], key[1], key[2]).unwrap();
                assert_eq!(to_key(res, back[0], back[1], back[2]).unwrap(), key);
                assert!((back[axis] - p[axis]).abs() <= 1e-5_f32);
            }
        }
    }

    #[test]
    fn test_bitwise_erode_3x3x3_matches_naive() {
        // Deterministic pseudo-random test verifying WideBlock separable erosion
        // across all 27 neighboring 64x16x16 blocks including faces, edges, corners.
        let mut seed = 0x9E37_79B9_7F4A_7C15_u64;
        let mut next_u64 = || {
            let mut step = || {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                seed
            };
            // Bias towards high density (~90% 1s) so erosion produces mixed 0/1 outputs.
            step() | step() | step()
        };

        let mut free_map: FastHashMap<u64, WideBlock> = fast_map_with_capacity(32);
        let mut hit_map: FastHashMap<u64, WideBlock> = fast_map_with_capacity(4);
        for dz in 0u32..3 {
            for dy in 0u32..3 {
                for dx in 0u32..3 {
                    let mut blk = WideBlock::new_zeroed();
                    for z in 0..16 {
                        for y in 0..16 {
                            blk.words[(z << 4) | y] = next_u64();
                        }
                    }
                    blk.non_zero_z = u16::MAX;
                    free_map.insert(pack_block_key(10 + dx, 10 + dy, 10 + dz), blk);
                }
            }
        }
        let mut out_map: FastHashMap<u64, WideBlock> = fast_map_with_capacity(32);
        let center_key = pack_block_key(11, 11, 11);
        let mut nb_blocks: [Option<&WideBlock>; 27] = [None; 27];
        for dz in 0u32..3 {
            for dy in 0u32..3 {
                for dx in 0u32..3 {
                    nb_blocks[(dz * 9 + dy * 3 + dx) as usize] =
                        free_map.get(&pack_block_key(10 + dx, 10 + dy, 10 + dz));
                }
            }
        }
        erode_wide_block_sep(
            11,
            11,
            11,
            &free_map[&center_key],
            hit_map.get(&center_key),
            &nb_blocks,
            &mut out_map,
        );
        let fast = out_map.get(&center_key);
        let is_set = |x: i32, y: i32, z: i32| -> bool {
            let (bx, lx) = (11 + x.div_euclid(64), x.rem_euclid(64) as u32);
            let (by, ly) = (11 + y.div_euclid(16), y.rem_euclid(16) as u32);
            let (bz, lz) = (11 + z.div_euclid(16), z.rem_euclid(16) as u32);
            free_map[&pack_block_key(bx as u32, by as u32, bz as u32)].test(lx, ly, lz)
        };
        let mut tested = 0usize;
        let mut set_count = 0usize;
        for z in [0i32, 1, 7, 14, 15] {
            for y in [0i32, 1, 7, 14, 15] {
                for x in [0i32, 1, 31, 62, 63] {
                    let mut all_set = true;
                    'nbr: for dz in -1..=1 {
                        for dy in -1..=1 {
                            for dx in -1..=1 {
                                if !is_set(x + dx, y + dy, z + dz) {
                                    all_set = false;
                                    break 'nbr;
                                }
                            }
                        }
                    }
                    let got = fast.is_some_and(|b| b.test(x as u32, y as u32, z as u32));
                    assert_eq!(got, all_set, "mismatch at ({x},{y},{z})");
                    tested += 1;
                    set_count += usize::from(all_set);
                }
            }
        }
        assert!(set_count > 0 && set_count < tested, "expected mixed erosion output");
        // Keep hit_map used with a single masked voxel check.
        let mut hblk = WideBlock::new_zeroed();
        hblk.set(31, 7, 7);
        hit_map.insert(center_key, hblk);
        out_map.clear();
        erode_wide_block_sep(
            11,
            11,
            11,
            &free_map[&center_key],
            hit_map.get(&center_key),
            &nb_blocks,
            &mut out_map,
        );
        assert!(!out_map.get(&center_key).is_some_and(|b| b.test(31, 7, 7)));
    }

    #[test]
    fn test_static_vs_dynamic_classification() {
        let mut map = DufoMap::with_resolution(0.05, -1.0).unwrap();
        let ghost = pt(2.025, 0.025, 0.025);
        let wall = pt(4.0, 0.0, 0.0);
        let unseen = pt(10.0, 10.0, 10.0);
        let id_pose = LtMapDufoPose::default();

        map.observe(&[ghost, wall], &id_pose, [0.0, 0.0, 0.0]).unwrap();
        let plane = make_wall_plane(4.0);
        for _ in 0..4 {
            map.observe(&plane, &id_pose, [0.0, 0.0, 0.0]).unwrap();
        }

        let mask = map.remove_mask(&[ghost, wall, unseen]);
        assert_eq!(mask, vec![1, 0, 0]);
        assert!(map.seen_free(ghost.x, ghost.y, ghost.z));
        assert!(!map.seen_free(wall.x, wall.y, wall.z));
        assert!(!map.seen_free(unseen.x, unseen.y, unseen.z));
    }

    #[test]
    fn test_max_range_limits_clearing() {
        let ghost = pt(2.025, 0.025, 0.025);
        let wall = pt(4.0, 0.0, 0.0);
        let plane = make_wall_plane(4.0);
        let id_pose = LtMapDufoPose::default();

        // max_range = 1.5 m stops rays before reaching the ghost at x = 2.025 m.
        let mut short_map = DufoMap::with_resolution(0.05, 1.5).unwrap();
        short_map.observe(&plane, &id_pose, [0.0, 0.0, 0.0]).unwrap();
        assert_eq!(short_map.remove_mask(&[ghost, wall]), vec![0, 0]);

        // max_range = 3.0 m clears the ghost at 2.025 m while keeping the wall at 4.0 m.
        let mut mid_map = DufoMap::with_resolution(0.05, 3.0).unwrap();
        mid_map.observe(&plane, &id_pose, [0.0, 0.0, 0.0]).unwrap();
        assert_eq!(mid_map.remove_mask(&[ghost, wall]), vec![1, 0]);
    }

    #[test]
    fn test_keyframe_step_selection() {
        let make_scan = |i: usize, tx: f64, yaw: f64| MatchedScan {
            path: PathBuf::from(format!("s{i}.pcd")),
            name: format!("s{i}.pcd"),
            pose: LtMapDufoPose {
                tx,
                ty: 0.0,
                tz: 0.0,
                qw: (yaw * 0.5).cos(),
                qx: 0.0,
                qy: 0.0,
                qz: (yaw * 0.5).sin(),
            },
        };
        let scans = vec![
            make_scan(0, 0.0, 0.0),
            make_scan(1, 0.1, 0.0),  // skipped: < 0.5m and < 0.25 rad
            make_scan(2, 0.6, 0.0),  // kept: translation >= 0.5m
            make_scan(3, 0.65, 0.4), // kept: rotation >= 0.25 rad
            make_scan(4, 0.7, 0.4),  // kept: always keep last scan
        ];
        let kept = select_keyframes(scans, 0.5);
        let names: Vec<&str> = kept.iter().map(|s| s.name.as_str()).collect();
        assert_eq!(names, vec!["s0.pcd", "s2.pcd", "s3.pcd", "s4.pcd"]);
    }

    #[test]
    fn test_invalid_parameters_and_empty_clouds() {
        assert!(DufoMap::with_resolution(0.0, -1.0).is_err());
        assert!(DufoMap::with_resolution(f64::NAN, -1.0).is_err());
        assert!(DufoMap::new(LtMapDufoConfig {
            resolution_m: 0.05,
            max_range_m: 0.0,
            ..LtMapDufoConfig::default()
        })
        .is_err());

        let mut map = DufoMap::with_resolution(0.05, -1.0).unwrap();
        let id = LtMapDufoPose::default();
        assert!(map.observe(&[], &id, [0.0, 0.0, 0.0]).is_ok());
        assert!(map.remove_mask(&[]).is_empty());
        assert_eq!(map.remove_mask(&[pt(1.0, 0.0, 0.0)]), vec![0]);

        // Non-finite scan point is rejected.
        assert!(map
            .observe(&[pt(f32::NAN, 0.0, 0.0)], &id, [0.0, 0.0, 0.0])
            .is_err());

        // Invalid clean_static_map options fail with exact reason codes.
        let r_nan = clean_static_map(&CleanStaticOptions {
            map_dir: PathBuf::from("nonexistent"),
            voxel_size_m: f64::NAN,
            ..CleanStaticOptions::default()
        });
        assert_eq!(r_nan.stats.success, 0);
        assert_eq!(r_nan.reason_code, "bad_voxel_size");

        let r_conflict = clean_static_map(&CleanStaticOptions {
            map_dir: PathBuf::from("nonexistent"),
            dry_run: true,
            apply_to_map: true,
            ..CleanStaticOptions::default()
        });
        assert_eq!(r_conflict.reason_code, "conflicting_mode");
    }

    #[test]
    fn test_clean_static_map_end_to_end_and_lzf_pcd() {
        let root = std::env::temp_dir().join(format!(
            "lt_dufo_rs_test_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let patches = root.join("patches");
        fs::create_dir_all(&patches).unwrap();

        let ghost = pt(2.025, 0.025, 0.025);
        let wall = pt(4.0, 0.0, 0.0);
        let unseen = pt(10.0, 10.0, 10.0);
        write_pcd_xyzi(&root.join("map.pcd"), &[ghost, wall, unseen]).unwrap();
        write_pcd_xyzi(&patches.join("a.pcd"), &[ghost, wall]).unwrap();
        let plane = make_wall_plane(4.0);
        for name in ["b.pcd", "c.pcd", "d.pcd", "e.pcd"] {
            write_pcd_xyzi(&patches.join(name), &plane).unwrap();
        }
        write_pcd_xyzi(&patches.join("unmatched.pcd"), &[unseen]).unwrap();
        fs::write(
            root.join("poses.txt"),
            "a.pcd 0 0 0 1 0 0 0\nb.pcd 0 0 0 1 0 0 0\nc.pcd 0 0 0 1 0 0 0\nd.pcd 0 0 0 1 0 0 0\ne.pcd 0 0 0 1 0 0 0\n",
        )
        .unwrap();
        fs::write(root.join("scan_origin.txt"), "lidar_origin_in_patch 0 0 0\n").unwrap();

        let res = clean_static_map(&CleanStaticOptions {
            map_dir: root.clone(),
            apply_to_map: true,
            overwrite: true,
            ..CleanStaticOptions::default()
        });
        assert_eq!(res.stats.success, 1, "{}", res.message);
        assert_eq!(res.stats.applied, 1);
        assert_eq!(res.stats.source_points, 3);
        assert_eq!(res.stats.kept_points, 2);
        assert_eq!(res.stats.removed_points, 1);
        assert_eq!(res.stats.patch_count, 5);
        assert_eq!(res.stats.unmatched_patch_count, 1);
        assert!(root.join("map.before_clean.pcd").exists());
        assert_eq!(read_pcd_xyzi(&root.join("map.pcd")).unwrap().len(), 2);
        assert!(res.to_json().contains("dufomap."));

        // Verify LZF binary_compressed PCD reading via lingtu_map_io::pcd::lzf_decompress.
        // Construct a 1-point planar binary_compressed PCD using a single LZF literal run.
        let mut raw_planar = Vec::with_capacity(16);
        raw_planar.extend_from_slice(&1.5_f32.to_le_bytes());
        raw_planar.extend_from_slice(&(-2.25_f32).to_le_bytes());
        raw_planar.extend_from_slice(&3.75_f32.to_le_bytes());
        raw_planar.extend_from_slice(&42.0_f32.to_le_bytes());
        let mut lzf_blob = vec![(raw_planar.len() - 1) as u8];
        lzf_blob.extend_from_slice(&raw_planar);
        let lzf_path = root.join("lzf_sample.pcd");
        {
            let mut f = File::create(&lzf_path).unwrap();
            write!(
                f,
                "VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary_compressed\n"
            )
            .unwrap();
            f.write_all(&(lzf_blob.len() as u32).to_le_bytes()).unwrap();
            f.write_all(&(raw_planar.len() as u32).to_le_bytes()).unwrap();
            f.write_all(&lzf_blob).unwrap();
        }
        let decoded = read_pcd_xyzi(&lzf_path).unwrap();
        assert_eq!(
            decoded,
            vec![LtMapDufoPointXyzi {
                x: 1.5,
                y: -2.25,
                z: 3.75,
                intensity: 42.0,
            }]
        );

        let _ = fs::remove_dir_all(&root);
    }

    // --keyframe-step > 0 skips intermediate patches in DUFOMap, exercising the
    // fallback span-loading path so under_floor still evaluates all frames.
    #[test]
    fn keyframe_step_under_floor_spans() {
        let root = std::env::temp_dir().join(format!(
            "lt_dufo_kf_uf_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let patches = root.join("patches");
        fs::create_dir_all(&patches).unwrap();

        let sensor_z = 0.55_f32;
        let mut poses_txt = String::new();
        let mut map_pts = Vec::new();
        // 8 frames spaced by 0.15 m: keyframe_step=0.5 skips frames 1,2,3,5,6 in DUFOMap.
        for k in 0..8usize {
            let tx = k as f64 * 0.15;
            let pose = LtMapDufoPose {
                tx,
                ..LtMapDufoPose::default()
            };
            let xf = PoseTransform::from_pose(&pose);
            let mut local = Vec::new();
            // Dense local floor ring (0.7..3.8 m, 8 cm spacing) at z = 0 in body/world frame.
            for ix in -48..=48 {
                for iy in -48..=48 {
                    let x = ix as f32 * 0.08;
                    let y = iy as f32 * 0.08;
                    let d = x.hypot(y);
                    if d > 0.7 && d < 3.8 {
                        local.push(pt(x, y, 0.0));
                    }
                }
            }
            // Inject mirror ghost on skipped frame k=2 (ray crosses solid floor at x~2.6 m).
            if k == 2 {
                let e = -12.0_f64.to_radians();
                let len = (sensor_z as f64) / (-e.sin()) + 2.5;
                local.push(pt(
                    (len * e.cos()) as f32,
                    0.0,
                    (sensor_z as f64 + len * e.sin()) as f32,
                ));
            }
            let name = format!("f{k:02}.pcd");
            write_pcd_xyzi(&patches.join(&name), &local).unwrap();
            for p in &local {
                let w = xf.apply_xyz(p.x, p.y, p.z);
                map_pts.push(pt(w[0], w[1], w[2]));
            }
            poses_txt.push_str(&format!("{name} {tx:.4} 0 0 1 0 0 0\n"));
        }
        write_pcd_xyzi(&root.join("map.pcd"), &map_pts).unwrap();
        fs::write(root.join("poses.txt"), poses_txt).unwrap();
        fs::write(
            root.join("scan_origin.txt"),
            format!("lidar_origin_in_patch 0 0 {sensor_z}\n"),
        )
        .unwrap();

        let res_step = clean_static_map(&CleanStaticOptions {
            map_dir: root.clone(),
            keyframe_step_m: 0.5,
            dry_run: true,
            remove_under_floor: true,
            ..CleanStaticOptions::default()
        });
        assert_eq!(res_step.stats.success, 1, "{}", res_step.message);
        assert!(res_step.under_floor.evaluated, "{}", res_step.under_floor.skip_reason);
        assert_eq!(res_step.under_floor.frames, 8);
        assert_eq!(res_step.under_floor.floor_frames, 8);
        assert_eq!(res_step.under_floor.removed, 1);

        // Guard: non-finite sensor_height_m serializes to valid JSON (0.0000, not NaN).
        let mut res_nan = res_step.clone();
        res_nan.under_floor.sensor_height_m = f64::NAN;
        let json = res_nan.to_json();
        assert!(json.contains("\"sensor_height_m\": 0.0000"), "{json}");

        let _ = fs::remove_dir_all(&root);
    }

    // Verify LocalGrid overflow beyond ±25.6 m XY and ±6.4 m Z produces identical results.
    #[test]
    fn local_grid_overflow_far_rays() {
        let mut map = DufoMap::with_resolution(0.05, -1.0).unwrap();
        let id = LtMapDufoPose::default();
        let ghost = pt(28.025, 0.025, 0.025);
        let wall_pts: Vec<LtMapDufoPointXyzi> = (-12..=12)
            .flat_map(|iy| {
                (-12..=12).map(move |iz| pt(30.025, iy as f32 * 0.05 + 0.025, iz as f32 * 0.05 + 0.025))
            })
            .collect();
        map.observe(&[ghost], &id, [0.0; 3]).unwrap();
        for _ in 0..3 {
            map.observe(&wall_pts, &id, [0.0; 3]).unwrap();
        }
        let mask = map.remove_mask(&[ghost, pt(30.0, 0.0, 0.0)]);
        assert_eq!(mask, vec![1, 0], "ghost free={} wall free={}", map.seen_free(ghost.x, ghost.y, ghost.z), map.seen_free(30.0, 0.0, 0.0));
        assert!(map.seen_free(ghost.x, ghost.y, ghost.z));
    }

    // Verify empty-block skipping matches unskipped raycasting bit-for-bit.
    #[test]
    fn empty_skip_matches_unskipped() {
        let cfg = ValidatedConfig::from_raw(&LtMapDufoConfig::default()).unwrap();
        let id = LtMapDufoPose::default();
        // Put ghost only in `source` so the wall scan rays pass through it cleanly.
        let scan = make_wall_plane(10.0);
        let source = vec![pt(4.525, 0.025, 0.025), pt(10.0, 0.0, 0.0), pt(1.525, 0.025, 0.025)];
        let target = TargetGrid::from_points(&source, cfg.resolution_m, 1).unwrap();
        let mut scratch = ScanScratch::new();
        scratch
            .integrate_into_target(&cfg, &scan, &id, [0.0; 3], &target)
            .unwrap();
        let mut mask_skip = vec![0u8; source.len()];
        fill_mask_from_target(&target, cfg.resolution_m, 1, &source, &mut mask_skip);

        let mut map = DufoMap::new(LtMapDufoConfig {
            num_threads: 1,
            ..LtMapDufoConfig::default()
        })
        .unwrap();
        map.observe(&scan, &id, [0.0; 3]).unwrap();
        let mask_full = map.remove_mask(&source);
        assert_eq!(mask_skip, mask_full);
        assert_eq!(mask_skip, vec![1, 0, 1]);
    }

    // Verify dufo_cache.bin roundtrip, cache hit, and tamper invalidation.
    #[test]
    fn dufo_cache_roundtrip_and_tamper() {
        let root = std::env::temp_dir().join(format!(
            "lt_dufo_cache_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let patches = root.join("patches");
        fs::create_dir_all(&patches).unwrap();

        let ghost = pt(2.025, 0.025, 0.025);
        let wall = pt(4.0, 0.0, 0.0);
        let plane = make_wall_plane(4.0);
        let scans_pts = [vec![ghost, wall], plane.clone(), plane.clone()];
        let poses = [
            ("p0.pcd", LtMapDufoPose::default()),
            ("p1.pcd", LtMapDufoPose::default()),
            ("p2.pcd", LtMapDufoPose::default()),
        ];

        let mut map_pts = Vec::new();
        let mut spans = Vec::new();
        let mut poses_txt = String::new();
        for ((name, pose), pts) in poses.iter().zip(scans_pts.iter()) {
            write_pcd_xyzi(&patches.join(name), pts).unwrap();
            let xf = PoseTransform::from_pose(pose);
            spans.push(DufoPatchSpan {
                len: pts.len() as u32,
                first_world: xf.apply_xyz(pts[0].x, pts[0].y, pts[0].z),
                last_world: xf.apply_xyz(pts.last().unwrap().x, pts.last().unwrap().y, pts.last().unwrap().z),
            });
            for p in pts {
                let w = xf.apply_xyz(p.x, p.y, p.z);
                map_pts.push(pt(w[0], w[1], w[2]));
            }
            poses_txt.push_str(&format!("{name} 0 0 0 1 0 0 0\n"));
        }
        write_pcd_xyzi(&root.join("map.pcd"), &map_pts).unwrap();
        fs::write(root.join("poses.txt"), &poses_txt).unwrap();
        fs::write(root.join("scan_origin.txt"), "lidar_origin_in_patch 0 0 0\n").unwrap();

        let mut map = DufoMap::with_resolution(0.05, -1.0).unwrap();
        let batch: Vec<(&[LtMapDufoPointXyzi], LtMapDufoPose)> = scans_pts
            .iter()
            .zip(poses.iter())
            .map(|(pts, (_, pose))| (pts.as_slice(), *pose))
            .collect();
        map.integrate_batch(&batch, [0.0; 3]).unwrap();
        let digest = compute_poses_digest(&poses);
        let dufo_poses: Vec<LtMapDufoPose> = poses.iter().map(|(_, p)| *p).collect();
        map.snapshot_grid()
            .eval_and_write_cache_with_poses(
                &root.join(DUFO_CACHE_FILENAME),
                [0.0; 3],
                &dufo_poses,
                digest,
                &spans,
                &map_pts,
                4,
            )
            .unwrap();

        let opts = CleanStaticOptions {
            map_dir: root.clone(),
            dry_run: true,
            remove_under_floor: true,
            ..CleanStaticOptions::default()
        };
        let baseline = {
            let mut o = opts.clone();
            o.keyframe_step_m = 0.0;
            let cache_bak = root.join("cache.bak");
            fs::rename(root.join(DUFO_CACHE_FILENAME), &cache_bak).unwrap();
            let r = clean_static_map(&o);
            fs::rename(&cache_bak, root.join(DUFO_CACHE_FILENAME)).unwrap();
            r
        };
        // Corrupt patch payloads to prove cache-hit skips reading patch files entirely.
        for (name, _) in &poses {
            fs::write(patches.join(name), b"corrupt").unwrap();
        }
        let hit = clean_static_map(&opts);
        assert_eq!(hit.stats.success, 1, "{}", hit.message);
        assert_eq!(hit.stats.removed_points, baseline.stats.removed_points);
        assert_eq!(hit.under_floor.skip_reason, baseline.under_floor.skip_reason);

        // Verify streaming SaveMap fast path (skip_clean_pcd_write + collect_kept_xyz).
        let save_hit = clean_static_map(&CleanStaticOptions {
            map_dir: root.clone(),
            apply_to_map: true,
            overwrite: true,
            collect_kept_xyz: true,
            skip_clean_pcd_write: true,
            remove_under_floor: true,
            ..CleanStaticOptions::default()
        });
        assert_eq!(save_hit.stats.success, 1, "{}", save_hit.message);
        assert_eq!(save_hit.stats.applied, 1);
        assert_eq!(save_hit.stats.removed_points, baseline.stats.removed_points);
        assert_eq!(
            save_hit.kept_points_xyz.as_ref().map(Vec::len),
            Some(map_pts.len() - baseline.stats.removed_points as usize)
        );
        assert!(root.join("map.removed.pcd").is_file());
        assert!(root.join("map.before_clean.pcd").is_file());
        assert!(!root.join("map.clean.pcd").exists());

        // Changing a mid-file point invalidates cache via sample_digest.
        let mut tampered_pts = map_pts.clone();
        let mid_idx = tampered_pts.len() / 2;
        tampered_pts[mid_idx].x += 1.0;
        write_pcd_xyzi(&root.join("map.pcd"), &tampered_pts).unwrap();
        let miss_mid = clean_static_map(&opts);
        assert_eq!(miss_mid.stats.success, 0);
        write_pcd_xyzi(&root.join("map.pcd"), &map_pts).unwrap();

        // Changing pose invalidates cache and falls back to reading patches (fails on corrupt patch).
        fs::write(
            root.join("poses.txt"),
            "p0.pcd 0.01 0 0 1 0 0 0\np1.pcd 0 0 0 1 0 0 0\np2.pcd 0 0 0 1 0 0 0\n",
        )
        .unwrap();
        let miss = clean_static_map(&opts);
        assert_eq!(miss.stats.success, 0);

        // Restoring poses + changing sensor origin invalidates cache.
        fs::write(root.join("poses.txt"), &poses_txt).unwrap();
        fs::write(root.join("scan_origin.txt"), "lidar_origin_in_patch 0 0 0.2\n").unwrap();
        let miss_origin = clean_static_map(&opts);
        assert_eq!(miss_origin.stats.success, 0);

        // Restoring origin + changing voxel size invalidates cache.
        fs::write(root.join("scan_origin.txt"), "lidar_origin_in_patch 0 0 0\n").unwrap();
        let mut opts_res = opts.clone();
        opts_res.voxel_size_m = 0.10;
        let miss_res = clean_static_map(&opts_res);
        assert_eq!(miss_res.stats.success, 0);

        // Truncated cache falls back to reading patches.
        fs::write(root.join(DUFO_CACHE_FILENAME), b"LTDUFO03short").unwrap();
        let miss_trunc = clean_static_map(&opts);
        assert_eq!(miss_trunc.stats.success, 0);

        let _ = fs::remove_dir_all(&root);
    }

    // Verify skip_clean_pcd_write preserves map.removed.pcd, backup, and empty_clean_map guard.
    #[test]
    fn skip_clean_write_keeps_backup_and_removed() {
        let root = std::env::temp_dir().join(format!(
            "lt_dufo_skip_clean_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let patches = root.join("patches");
        fs::create_dir_all(&patches).unwrap();

        let ghost = pt(2.025, 0.025, 0.025);
        let wall = pt(4.0, 0.0, 0.0);
        let plane = make_wall_plane(4.0);
        let scans = [vec![ghost, wall], plane.clone(), plane];
        let mut map_pts = Vec::new();
        let mut poses_txt = String::new();
        for (idx, pts) in scans.iter().enumerate() {
            let name = format!("p{idx}.pcd");
            write_pcd_xyzi(&patches.join(&name), pts).unwrap();
            map_pts.extend_from_slice(pts);
            poses_txt.push_str(&format!("{name} 0 0 0 1 0 0 0\n"));
        }
        write_pcd_xyzi(&root.join("map.pcd"), &map_pts).unwrap();
        fs::write(root.join("poses.txt"), &poses_txt).unwrap();
        fs::write(root.join("scan_origin.txt"), "lidar_origin_in_patch 0 0 0\n").unwrap();

        let res = clean_static_map(&CleanStaticOptions {
            map_dir: root.clone(),
            apply_to_map: true,
            overwrite: true,
            collect_kept_xyz: true,
            skip_clean_pcd_write: true,
            remove_under_floor: false,
            ..CleanStaticOptions::default()
        });
        assert_eq!(res.stats.success, 1, "{}", res.message);
        assert_eq!(res.stats.applied, 1);
        assert_eq!(res.stats.removed_points, 1);
        assert!(res.clean_pcd.is_empty());
        assert!(!root.join("map.clean.pcd").exists());
        assert!(root.join("map.before_clean.pcd").is_file());
        let backup = read_pcd_xyzi(&root.join("map.before_clean.pcd")).unwrap();
        assert_eq!(backup.len(), map_pts.len());
        let removed = read_pcd_xyzi(&root.join("map.removed.pcd")).unwrap();
        assert_eq!(removed.len(), 1);
        assert!((removed[0].x - ghost.x).abs() < 1e-6);
        let kept = res.kept_points_xyz.unwrap();
        assert_eq!(kept.len(), map_pts.len() - 1);

        // Guard: if every point is removed under apply_to_map, fail with empty_clean_map.
        let empty_root = root.join("empty_case");
        fs::create_dir_all(empty_root.join("patches")).unwrap();
        write_pcd_xyzi(&empty_root.join("map.pcd"), &[ghost]).unwrap();
        write_pcd_xyzi(&empty_root.join("patches").join("p0.pcd"), &[ghost]).unwrap();
        write_pcd_xyzi(&empty_root.join("patches").join("p1.pcd"), &make_wall_plane(4.0)).unwrap();
        fs::write(
            empty_root.join("poses.txt"),
            "p0.pcd 0 0 0 1 0 0 0\np1.pcd 0 0 0 1 0 0 0\n",
        )
        .unwrap();
        fs::write(empty_root.join("scan_origin.txt"), "lidar_origin_in_patch 0 0 0\n").unwrap();
        let res_empty = clean_static_map(&CleanStaticOptions {
            map_dir: empty_root.clone(),
            apply_to_map: true,
            overwrite: true,
            collect_kept_xyz: true,
            skip_clean_pcd_write: true,
            remove_under_floor: false,
            ..CleanStaticOptions::default()
        });
        assert_eq!(res_empty.stats.success, 0);
        assert_eq!(res_empty.reason_code, "empty_clean_map");
        assert!(res_empty.kept_points_xyz.is_none());

        let _ = fs::remove_dir_all(&root);
    }

    // Verify in-window scalar DDA matches general cast_miss_ray bit-for-bit.
    #[test]
    fn cast_miss_local_matches_scalar_exact() {
        let cfg = ValidatedConfig::from_raw(&LtMapDufoConfig::default()).unwrap();
        let id = LtMapDufoPose::default();
        let mut scan = make_wall_plane(5.0);
        // Include axis-aligned, diagonal, near-origin, and occluded rays.
        scan.extend([
            pt(0.025, 0.025, 0.025),
            pt(0.525, 0.025, 0.025),
            pt(-3.025, 2.025, 0.525),
            pt(2.025, -4.025, -1.025),
            pt(0.025, 3.025, 0.025),
            pt(0.025, 0.025, 2.525),
            pt(7.025, 0.025, 0.025), // occluded behind wall at x=5.0
            pt(1.025, 1.025, 1.025),
            pt(2.525, 0.525, -0.525),
        ]);
        for comp in [0u32, 1u32] {
            let mut c = cfg;
            c.compensate_inflate_unknown = comp;
            let mut s_ref = ScanScratch::new();
            let (origin, origin_key, origin_border) = s_ref
                .prepare_scan_grids(&c, &scan, &id, [0.0; 3])
                .unwrap()
                .unwrap();
            let mut s_x4 = ScanScratch::new();
            s_x4.prepare_scan_grids(&c, &scan, &id, [0.0; 3]).unwrap().unwrap();
            let half = (c.resolution_m as f32) * 0.5_f32;
            for ray in &s_ref.goal_rays {
                cast_miss_ray(
                    &mut s_ref.misses,
                    &s_ref.hits,
                    ray,
                    origin_key,
                    origin_border,
                    half,
                    c.max_distance,
                    c.compensate_inflate_unknown,
                    false,
                );
            }
            s_x4.cast_all_miss_rays(&c, origin, origin_key, origin_border);

            let mut ref_map = fast_map_with_capacity::<u64, WideBlock>(128);
            s_ref.misses.merge_into(&mut ref_map);
            let mut x4_map = fast_map_with_capacity::<u64, WideBlock>(128);
            s_x4.misses.merge_into(&mut x4_map);
            assert_eq!(ref_map.len(), x4_map.len(), "comp={comp} block count mismatch");
            for (k, rb) in &ref_map {
                let xb = x4_map.get(k).expect("missing block in x4");
                assert_eq!(rb.words, xb.words, "comp={comp} block {k} words differ");
                assert_eq!(rb.non_zero_z, xb.non_zero_z, "comp={comp} block {k} nz differs");
            }
        }
    }

    // Verify DUFO-only cache hits via fallback and computes under_floor when requested.
    #[test]
    fn dufo_only_cache_hits_with_uf() {
        let root = std::env::temp_dir().join(format!(
            "lt_dufo_only_cache_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let patches = root.join("patches");
        fs::create_dir_all(&patches).unwrap();

        let ghost = pt(2.025, 0.025, 0.025);
        let wall = pt(4.0, 0.0, 0.0);
        let plane = make_wall_plane(4.0);
        let scans_pts = [vec![ghost, wall], plane.clone(), plane.clone()];
        let poses = [
            ("p0.pcd", LtMapDufoPose::default()),
            ("p1.pcd", LtMapDufoPose::default()),
            ("p2.pcd", LtMapDufoPose::default()),
        ];

        let mut map_pts = Vec::new();
        let mut spans = Vec::new();
        let mut poses_txt = String::new();
        for ((name, pose), pts) in poses.iter().zip(scans_pts.iter()) {
            write_pcd_xyzi(&patches.join(name), pts).unwrap();
            let xf = PoseTransform::from_pose(pose);
            spans.push(DufoPatchSpan {
                len: pts.len() as u32,
                first_world: xf.apply_xyz(pts[0].x, pts[0].y, pts[0].z),
                last_world: xf.apply_xyz(pts.last().unwrap().x, pts.last().unwrap().y, pts.last().unwrap().z),
            });
            for p in pts {
                let w = xf.apply_xyz(p.x, p.y, p.z);
                map_pts.push(pt(w[0], w[1], w[2]));
            }
            poses_txt.push_str(&format!("{name} 0 0 0 1 0 0 0\n"));
        }
        write_pcd_xyzi(&root.join("map.pcd"), &map_pts).unwrap();
        fs::write(root.join("poses.txt"), &poses_txt).unwrap();
        fs::write(root.join("scan_origin.txt"), "lidar_origin_in_patch 0 0 0\n").unwrap();

        let mut map = DufoMap::with_resolution(0.05, -1.0).unwrap();
        let batch: Vec<(&[LtMapDufoPointXyzi], LtMapDufoPose)> = scans_pts
            .iter()
            .zip(poses.iter())
            .map(|(pts, (_, pose))| (pts.as_slice(), *pose))
            .collect();
        map.integrate_batch(&batch, [0.0; 3]).unwrap();
        let digest = compute_poses_digest(&poses);
        map.snapshot_grid()
            .eval_and_write_cache(
                &root.join(DUFO_CACHE_FILENAME),
                [0.0; 3],
                digest,
                &spans,
                &map_pts,
                2,
            )
            .unwrap();

        let baseline = {
            let bak = root.join("cache.bak");
            fs::rename(root.join(DUFO_CACHE_FILENAME), &bak).unwrap();
            let r = clean_static_map(&CleanStaticOptions {
                map_dir: root.clone(),
                dry_run: true,
                remove_under_floor: true,
                ..CleanStaticOptions::default()
            });
            fs::rename(&bak, root.join(DUFO_CACHE_FILENAME)).unwrap();
            r
        };
        assert_eq!(baseline.stats.success, 1, "{}", baseline.message);

        // Corrupt patches so success proves try_load_verified_cache reused the DUFO-only cache.
        for (name, _) in &poses {
            fs::write(patches.join(name), b"corrupt").unwrap();
        }
        let hit = clean_static_map(&CleanStaticOptions {
            map_dir: root.clone(),
            dry_run: true,
            remove_under_floor: true,
            ..CleanStaticOptions::default()
        });
        assert_eq!(hit.stats.success, 1, "{}", hit.message);
        assert_eq!(hit.stats.removed_points, baseline.stats.removed_points);
        assert_eq!(hit.under_floor.skip_reason, baseline.under_floor.skip_reason);
        let _ = fs::remove_dir_all(&root);
    }

    // Verify invalid_map_point and span fallback take precedence over empty_clean_map.
    #[test]
    fn stream_cache_nan_precedes_empty() {
        let root = std::env::temp_dir().join(format!(
            "lt_dufo_stream_order_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let patches = root.join("patches");
        fs::create_dir_all(&patches).unwrap();

        let nan_pts = [pt(f32::NAN, 0.0, 0.0), pt(1.0, 0.0, 0.0)];
        let poses = [("p0.pcd", LtMapDufoPose::default())];
        write_pcd_xyzi(&patches.join("p0.pcd"), &nan_pts).unwrap();
        write_pcd_xyzi(&root.join("map.pcd"), &nan_pts).unwrap();
        fs::write(root.join("poses.txt"), "p0.pcd 0 0 0 1 0 0 0\n").unwrap();
        fs::write(root.join("scan_origin.txt"), "lidar_origin_in_patch 0 0 0\n").unwrap();

        let spans = [DufoPatchSpan {
            len: nan_pts.len() as u32,
            first_world: [0.0, 0.0, 0.0],
            last_world: [1.0, 0.0, 0.0],
        }];
        let all_removed_mask = [0b0000_0011_u8];
        let snap = DufoMap::with_resolution(0.05, -1.0).unwrap().snapshot_grid();
        let digest = compute_poses_digest(&poses);
        let uf = UnderFloorStats::default();
        snap.write_mask_cache_full(
            &root.join(DUFO_CACHE_FILENAME),
            [0.0; 3],
            digest,
            &spans,
            compute_sample_digest(&nan_pts),
            &all_removed_mask,
            Some((&uf, &[])),
        )
        .unwrap();

        // Span 0's first_world is NaN in map.pcd, so span check fails and fallback catches NaN.
        let opts = CleanStaticOptions {
            map_dir: root.clone(),
            apply_to_map: true,
            overwrite: true,
            collect_kept_xyz: true,
            skip_clean_pcd_write: true,
            remove_under_floor: true,
            ..CleanStaticOptions::default()
        };
        let res_stale_span = clean_static_map(&opts);
        assert_eq!(res_stale_span.reason_code, "invalid_map_point");

        // Now place NaN in the middle so sample_digest and span endpoints match the stream path.
        let mid_nan = [pt(0.0, 0.0, 0.0), pt(f32::NAN, 0.0, 0.0), pt(1.0, 0.0, 0.0)];
        let mid_spans = [DufoPatchSpan {
            len: mid_nan.len() as u32,
            first_world: [0.0, 0.0, 0.0],
            last_world: [1.0, 0.0, 0.0],
        }];
        write_pcd_xyzi(&root.join("map.pcd"), &mid_nan).unwrap();
        fs::write(patches.join("p0.pcd"), b"corrupt").unwrap();
        snap.write_mask_cache_full(
            &root.join(DUFO_CACHE_FILENAME),
            [0.0; 3],
            digest,
            &mid_spans,
            compute_sample_digest(&mid_nan),
            &[0b0000_0111_u8],
            Some((&uf, &[])),
        )
        .unwrap();
        let res_mid_nan = clean_static_map(&opts);
        assert_eq!(res_mid_nan.reason_code, "invalid_map_point");

        // Without NaN, all-removed streaming path reports empty_clean_map.
        let finite_all_rem = [pt(0.0, 0.0, 0.0), pt(0.5, 0.0, 0.0), pt(1.0, 0.0, 0.0)];
        write_pcd_xyzi(&root.join("map.pcd"), &finite_all_rem).unwrap();
        snap.write_mask_cache_full(
            &root.join(DUFO_CACHE_FILENAME),
            [0.0; 3],
            digest,
            &mid_spans,
            compute_sample_digest(&finite_all_rem),
            &[0b0000_0111_u8],
            Some((&uf, &[])),
        )
        .unwrap();
        let res_empty = clean_static_map(&opts);
        assert_eq!(res_empty.reason_code, "empty_clean_map");

        let _ = fs::remove_dir_all(&root);
    }

    // Real-data SaveMap cache-hit benchmark on hardlinked copy of wall_681p.
    #[test]
    #[ignore]
    fn bench_dufo_cache_wall() {
        use std::time::Instant;
        let src_dir = PathBuf::from(r"D:\inovxio\brain\lingtu\artifacts\maps\wall-repair-20261107\native-auto");
        if !src_dir.join("map.pcd").is_file() {
            return;
        }
        let tmp = std::env::temp_dir().join(format!("lt_dufo_bench_wall_{}", std::process::id()));
        let _ = fs::remove_dir_all(&tmp);
        fs::create_dir_all(tmp.join("patches")).unwrap();
        for name in ["map.pcd", "poses.txt", "scan_origin.txt"] {
            let s = src_dir.join(name);
            let d = tmp.join(name);
            if fs::hard_link(&s, &d).is_err() {
                fs::copy(&s, &d).unwrap();
            }
        }
        for e in fs::read_dir(src_dir.join("patches")).unwrap() {
            let p = e.unwrap().path();
            if p.extension().and_then(|s| s.to_str()) == Some("pcd") {
                let d = tmp.join("patches").join(p.file_name().unwrap());
                if fs::hard_link(&p, &d).is_err() {
                    fs::copy(&p, &d).unwrap();
                }
            }
        }

        let origin = read_sensor_origin(&tmp.join("scan_origin.txt")).unwrap().unwrap();
        let (poses, order) = read_lingtu_poses(&tmp.join("poses.txt")).unwrap();
        let mut loaded = Vec::with_capacity(order.len());
        let mut spans = Vec::with_capacity(order.len());
        let mut digest_in = Vec::with_capacity(order.len());
        for name in &order {
            let pose = poses[name];
            let pts = read_pcd_xyzi(&tmp.join("patches").join(name)).unwrap();
            let xf = PoseTransform::from_pose(&pose);
            spans.push(DufoPatchSpan {
                len: pts.len() as u32,
                first_world: xf.apply_xyz(pts[0].x, pts[0].y, pts[0].z),
                last_world: xf.apply_xyz(pts.last().unwrap().x, pts.last().unwrap().y, pts.last().unwrap().z),
            });
            digest_in.push((name.as_str(), pose));
            loaded.push((pts, pose));
        }
        let batch: Vec<(&[LtMapDufoPointXyzi], LtMapDufoPose)> =
            loaded.iter().map(|(pts, p)| (pts.as_slice(), *p)).collect();
        let mut dufo = DufoMap::with_resolution(0.05, -1.0).unwrap();
        let t_build = Instant::now();
        dufo.integrate_batch(&batch, origin).unwrap();
        let build_ms = t_build.elapsed().as_secs_f64() * 1e3;
        let digest = compute_poses_digest(&digest_in);
        let dufo_poses: Vec<LtMapDufoPose> = order.iter().map(|n| poses[n]).collect();
        let cache_path = tmp.join(DUFO_CACHE_FILENAME);
        let t_read_map = Instant::now();
        let (source_map, _, _) = read_pcd_xyzi_checked(&tmp.join("map.pcd"), 12).unwrap();
        let read_map_ms = t_read_map.elapsed().as_secs_f64() * 1e3;
        let t_write = Instant::now();
        dufo.snapshot_grid()
            .eval_and_write_cache_with_poses(
                &cache_path,
                origin,
                &dufo_poses,
                digest,
                &spans,
                &source_map,
                12,
            )
            .unwrap();
        let write_ms = t_write.elapsed().as_secs_f64() * 1e3;
        let cache_bytes = fs::metadata(&cache_path).unwrap().len();

        // Warm cache-parse-only latency (DUFO + under_floor bits) + streaming SaveMap timings.
        let cfg = ValidatedConfig::from_raw(&LtMapDufoConfig::default()).unwrap();
        let t_cache_parse = Instant::now();
        let parsed = try_parse_cache_v3(&cache_path, &cfg, origin, order.len(), digest, source_map.len(), true, true).expect("cache hit");
        let cache_parse_ms = t_cache_parse.elapsed().as_secs_f64() * 1e3;
        let cache_total_removed = count_mask_bits(&parsed.packed_mask);

        let t_dry_dufo = Instant::now();
        let r_dufo = clean_static_map(&CleanStaticOptions {
            map_dir: tmp.clone(),
            dry_run: true,
            remove_under_floor: false,
            ..CleanStaticOptions::default()
        });
        let dry_dufo_ms = t_dry_dufo.elapsed().as_secs_f64() * 1e3;

        let t_dry_full = Instant::now();
        let r_full = clean_static_map(&CleanStaticOptions {
            map_dir: tmp.clone(),
            dry_run: true,
            remove_under_floor: true,
            ..CleanStaticOptions::default()
        });
        let dry_full_ms = t_dry_full.elapsed().as_secs_f64() * 1e3;

        let t_savemap = Instant::now();
        let r_save = clean_static_map(&CleanStaticOptions {
            map_dir: tmp.clone(),
            apply_to_map: true,
            overwrite: true,
            collect_kept_xyz: true,
            skip_clean_pcd_write: true,
            remove_under_floor: true,
            ..CleanStaticOptions::default()
        });
        let savemap_ms = t_savemap.elapsed().as_secs_f64() * 1e3;

        println!(
            "[DUFO_CACHE_WALL] cache_mb={:.2} | read_map_ms={read_map_ms:.1} | build_batch_ms={build_ms:.1} | eval+write_ms={write_ms:.1} | cache_parse_ms={cache_parse_ms:.2} (rem={cache_total_removed}) | clean_cache_hit_dufo_ms={dry_dufo_ms:.1} (rem={}) | clean_cache_hit_full_ms={dry_full_ms:.1} (rem={}, uf={}) | clean_cache_hit_savemap_ms={savemap_ms:.1} (kept={})",
            cache_bytes as f64 / (1024.0 * 1024.0),
            r_dufo.stats.removed_points,
            r_full.stats.removed_points,
            r_full.under_floor.removed,
            r_save.kept_points_xyz.as_ref().map_or(0, Vec::len),
        );
        assert_eq!(cache_total_removed, 253_030);
        assert_eq!(r_dufo.stats.removed_points, 250_674);
        assert_eq!(r_full.stats.removed_points, 253_030);
        assert_eq!(r_full.under_floor.removed, 2_356);
        assert_eq!(r_save.stats.success, 1, "{}", r_save.message);
        assert_eq!(r_save.stats.applied, 1);
        assert_eq!(r_save.stats.removed_points, 253_030);
        assert_eq!(r_save.under_floor.removed, 2_356);
        assert_eq!(
            r_save.kept_points_xyz.as_ref().map(Vec::len),
            Some(source_map.len() - 253_030)
        );
        assert!(tmp.join("map.removed.pcd").is_file());
        assert!(tmp.join("map.before_clean.pcd").is_file());
        assert!(!tmp.join("map.clean.pcd").exists());
        let _ = fs::remove_dir_all(&tmp);
    }
}
