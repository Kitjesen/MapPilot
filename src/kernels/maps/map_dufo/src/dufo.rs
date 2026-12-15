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
use std::io::{BufRead, BufReader, BufWriter, Read, Seek, Write};
use std::path::{Component, Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Mutex;

use lingtu_map_io::common::{
    fast_map_with_capacity, json_escape_into, FastHashMap, MapError, MapResult,
};
use lingtu_map_io::pcd::lzf_decompress;
use crate::under_floor::{mark_under_floor_threads, UnderFloorStats};

pub const DUFO_DEPTH_LEVELS: u8 = 20;
pub const DUFO_HALF_MAX_VALUE: u32 = 1u32 << (DUFO_DEPTH_LEVELS - 2);
pub const DUFO_MAX_KEY_VALUE: u32 = DUFO_HALF_MAX_VALUE * 2;
pub const DUFO_DEFAULT_MIN_RANGE_M: f32 = 0.2;
pub const DUFO_DEFAULT_INFLATE_HITS_DIST_M: f32 = 0.2;
pub const DUFO_DEFAULT_INFLATE_UNKNOWN: u32 = 1;

const BLOCK_WORDS: usize = 4096; // 64x64x64 voxels = 16x16x16 words of 4x4x4 bits
const BULK_READ_CHUNK_BYTES: usize = 4 * 1024 * 1024;
const PARTITION_OUT_BUF_BYTES: usize = 1024 * 1024;
const LOCAL_SEEN_FREE_FLUSH_BLOCKS: usize = 2048;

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
// Sparse 64^3 Bit-Grid & 3D Bitwise Erosion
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

#[inline(always)]
fn pack_voxel_key(kx: u32, ky: u32, kz: u32) -> u64 {
    ((kz as u64) << 42) | ((ky as u64) << 21) | (kx as u64)
}

/// 64x64x64 voxel bitset organized as 16x16x16 words of 4x4x4 linear bits:
/// `word_idx = (sz << 8) | (sy << 4) | sx`, `bit = (lz << 4) | (ly << 2) | lx`.
#[derive(Clone)]
struct BitBlock {
    words: Box<[u64; BLOCK_WORDS]>,
}

impl BitBlock {
    fn new_zeroed() -> Self {
        Self {
            words: vec![0u64; BLOCK_WORDS].into_boxed_slice().try_into().unwrap(),
        }
    }

    #[inline(always)]
    fn clear(&mut self) {
        self.words.fill(0);
    }

    #[inline(always)]
    fn word_and_bit(kx: u32, ky: u32, kz: u32) -> (usize, u32) {
        let lx = kx & 63;
        let ly = ky & 63;
        let lz = kz & 63;
        let word = (((lz >> 2) << 8) | ((ly >> 2) << 4) | (lx >> 2)) as usize;
        let bit = ((lz & 3) << 4) | ((ly & 3) << 2) | (lx & 3);
        (word, bit)
    }

    #[inline(always)]
    fn set(&mut self, kx: u32, ky: u32, kz: u32) {
        let (w, b) = Self::word_and_bit(kx, ky, kz);
        self.words[w] |= 1u64 << b;
    }

    #[inline(always)]
    fn test(&self, kx: u32, ky: u32, kz: u32) -> bool {
        let (w, b) = Self::word_and_bit(kx, ky, kz);
        (self.words[w] & (1u64 << b)) != 0
    }

    fn or_from(&mut self, other: &BitBlock) {
        for (dst, &src) in self.words.iter_mut().zip(other.words.iter()) {
            *dst |= src;
        }
    }
}

struct BlockPool {
    free_list: Vec<BitBlock>,
}

impl BlockPool {
    fn new() -> Self {
        Self {
            free_list: Vec::new(),
        }
    }

    fn acquire(&mut self) -> BitBlock {
        if let Some(mut blk) = self.free_list.pop() {
            blk.clear();
            blk
        } else {
            BitBlock::new_zeroed()
        }
    }

    fn recycle_map(&mut self, map: &mut FastHashMap<u64, BitBlock>) {
        for (_, blk) in map.drain() {
            if self.free_list.len() < 1024 {
                self.free_list.push(blk);
            }
        }
    }
}

/// Bitwise 1D erosion on a 4x4x4 linear bitboard along X, Y, and Z.
#[inline(always)]
fn erode_x(xm: u64, c: u64, xp: u64) -> u64 {
    const X_MIN: u64 = 0x1111_1111_1111_1111;
    const X_MAX: u64 = 0x8888_8888_8888_8888;
    let neg = ((c & !X_MAX) << 1) | ((xm & X_MAX) >> 3);
    let pos = ((c & !X_MIN) >> 1) | ((xp & X_MIN) << 3);
    c & neg & pos
}

#[inline(always)]
fn erode_y(ym: u64, c: u64, yp: u64) -> u64 {
    const Y_MIN: u64 = 0x000F_000F_000F_000F;
    const Y_MAX: u64 = 0xF000_F000_F000_F000;
    let neg = ((c & !Y_MAX) << 4) | ((ym & Y_MAX) >> 12);
    let pos = ((c & !Y_MIN) >> 4) | ((yp & Y_MIN) << 12);
    c & neg & pos
}

#[inline(always)]
fn erode_z(zm: u64, c: u64, zp: u64) -> u64 {
    let neg = (c << 16) | (zm >> 48);
    let pos = (c >> 16) | (zp << 48);
    c & neg & pos
}

#[cfg(test)]
#[inline(always)]
fn erode_3x3x3_word(g: &[u64; 27]) -> u64 {
    // g is indexed by (dz+1)*9 + (dy+1)*3 + (dx+1)
    let mut ey = [0u64; 3];
    for dz in 0..3 {
        let base = dz * 9;
        let ex0 = erode_x(g[base], g[base + 1], g[base + 2]);
        let ex1 = erode_x(g[base + 3], g[base + 4], g[base + 5]);
        let ex2 = erode_x(g[base + 6], g[base + 7], g[base + 8]);
        ey[dz] = erode_y(ex0, ex1, ex2);
    }
    erode_z(ey[0], ey[1], ey[2])
}

/// Computes the separable X-then-Y eroded 16x16 word slice at `z_idx in -1..=16`.
fn erode_xy_slice(nb_blocks: &[Option<&BitBlock>; 27], z_idx: i32, out_ey: &mut [u64; 256]) {
    let (bz_off, lz) = if z_idx < 0 {
        (0usize, 15usize)
    } else if z_idx >= 16 {
        (2usize, 0usize)
    } else {
        (1usize, z_idx as usize)
    };
    let mut ex = [0u64; 18 * 16];
    let mut row_nonzero = 0u32;
    let z_shift = lz << 8;
    for ey_idx in 0usize..18 {
        let (by_off, ly) = if ey_idx == 0 {
            (0usize, 15usize)
        } else if ey_idx == 17 {
            (2usize, 0usize)
        } else {
            (1usize, ey_idx - 1)
        };
        let nb_base = bz_off * 9 + by_off * 3;
        let Some(mid) = nb_blocks[nb_base + 1] else {
            continue;
        };
        let row_base = z_shift | (ly << 4);
        let mw = &mid.words[row_base..row_base + 16];
        let mut any = 0u64;
        for &w in mw {
            any |= w;
        }
        if any == 0 {
            continue;
        }
        let dst = &mut ex[ey_idx * 16..ey_idx * 16 + 16];
        let xm0 = nb_blocks[nb_base].map_or(0, |b| b.words[row_base | 15]);
        let xp15 = nb_blocks[nb_base + 2].map_or(0, |b| b.words[row_base]);
        let d0 = erode_x(xm0, mw[0], mw[1]);
        dst[0] = d0;
        let mut out_any = d0;
        for sx in 1..15 {
            let v = erode_x(mw[sx - 1], mw[sx], mw[sx + 1]);
            dst[sx] = v;
            out_any |= v;
        }
        let d15 = erode_x(mw[14], mw[15], xp15);
        dst[15] = d15;
        out_any |= d15;
        if out_any != 0 {
            row_nonzero |= 1u32 << ey_idx;
        }
    }
    for sy in 0usize..16 {
        let out_row = &mut out_ey[sy * 16..sy * 16 + 16];
        if (row_nonzero & (1u32 << (sy + 1))) == 0 {
            out_row.fill(0);
            continue;
        }
        let r0 = &ex[sy * 16..sy * 16 + 16];
        let r1 = &ex[(sy + 1) * 16..(sy + 1) * 16 + 16];
        let r2 = &ex[(sy + 2) * 16..(sy + 2) * 16 + 16];
        for sx in 0..16 {
            out_row[sx] = erode_y(r0[sx], r1[sx], r2[sx]);
        }
    }
}

/// Erodes a single pass of `free_grids` by radius 1 into `out_grids`,
/// optionally masking out `hit_grids` (`apply_hits`).
/// Uses separable X -> Y -> Z 1D erosion over an L1-resident rolling 3-slice window.
fn erode_pass_radius1(
    free_grids: &FastHashMap<u64, BitBlock>,
    hit_grids: Option<&FastHashMap<u64, BitBlock>>,
    out_grids: &mut FastHashMap<u64, BitBlock>,
    mut pool: Option<&mut BlockPool>,
) {
    for (&bkey, free_blk) in free_grids.iter() {
        let fw = &*free_blk.words;
        let mut z_mask = 0u16;
        for sz in 0usize..16 {
            let z_base = sz << 8;
            if fw[z_base..z_base + 256].iter().any(|&w| w != 0) {
                z_mask |= 1u16 << sz;
            }
        }
        if z_mask == 0 {
            continue;
        }

        let hit_blk = hit_grids.and_then(|h| h.get(&bkey));
        let (bx, by, bz) = unpack_block_key(bkey);

        // Pre-fetch the 27 neighbor BitBlocks once per 64^3 block.
        let mut nb_blocks: [Option<&BitBlock>; 27] = [None; 27];
        for dz in -1i32..=1 {
            let nbz = bz.wrapping_add(dz as u32);
            for dy in -1i32..=1 {
                let nby = by.wrapping_add(dy as u32);
                for dx in -1i32..=1 {
                    let idx = ((dz + 1) * 9 + (dy + 1) * 3 + (dx + 1)) as usize;
                    if dx == 0 && dy == 0 && dz == 0 {
                        nb_blocks[idx] = Some(free_blk);
                    } else {
                        let nbx = bx.wrapping_add(dx as u32);
                        nb_blocks[idx] = free_grids.get(&pack_block_key(nbx, nby, nbz));
                    }
                }
            }
        }

        let mut out_blk: Option<&mut BitBlock> = out_grids.get_mut(&bkey);
        let mut ey_ring = [[0u64; 256]; 3];
        let mut ey_z = [i32::MIN; 3];

        for sz in 0usize..16 {
            if (z_mask & (1u16 << sz)) == 0 {
                continue;
            }
            let sz_i = sz as i32;
            for zi in (sz_i - 1)..=(sz_i + 1) {
                let slot = (zi + 1) as usize % 3;
                if ey_z[slot] != zi {
                    erode_xy_slice(&nb_blocks, zi, &mut ey_ring[slot]);
                    ey_z[slot] = zi;
                }
            }
            let prev = &ey_ring[sz % 3];
            let cur = &ey_ring[(sz + 1) % 3];
            let next = &ey_ring[(sz + 2) % 3];
            let z_base = sz << 8;

            if let Some(hb) = hit_blk {
                let hw = &hb.words[z_base..z_base + 256];
                for i in 0..256 {
                    let c = cur[i];
                    if c == 0 {
                        continue;
                    }
                    let eroded = erode_z(prev[i], c, next[i]) & !hw[i];
                    if eroded != 0 {
                        if out_blk.is_none() {
                            let new_blk = match pool.as_deref_mut() {
                                Some(p) => p.acquire(),
                                None => BitBlock::new_zeroed(),
                            };
                            out_grids.insert(bkey, new_blk);
                            out_blk = out_grids.get_mut(&bkey);
                        }
                        if let Some(ref mut dst) = out_blk {
                            dst.words[z_base | i] |= eroded;
                        }
                    }
                }
            } else {
                for i in 0..256 {
                    let c = cur[i];
                    if c == 0 {
                        continue;
                    }
                    let eroded = erode_z(prev[i], c, next[i]);
                    if eroded != 0 {
                        if out_blk.is_none() {
                            let new_blk = match pool.as_deref_mut() {
                                Some(p) => p.acquire(),
                                None => BitBlock::new_zeroed(),
                            };
                            out_grids.insert(bkey, new_blk);
                            out_blk = out_grids.get_mut(&bkey);
                        }
                        if let Some(ref mut dst) = out_blk {
                            dst.words[z_base | i] |= eroded;
                        }
                    }
                }
            }
        }
    }
}

fn accumulate_eroded_misses(
    inflate_unknown: u32,
    free_grids: &FastHashMap<u64, BitBlock>,
    hit_grids: &FastHashMap<u64, BitBlock>,
    seen_free: &mut FastHashMap<u64, BitBlock>,
    pool: &mut BlockPool,
) {
    match inflate_unknown {
        0 => {
            for (&bkey, free_blk) in free_grids.iter() {
                let hit_blk = hit_grids.get(&bkey);
                let mut out_blk = seen_free.get_mut(&bkey);
                for w in 0..BLOCK_WORDS {
                    let m = free_blk.words[w];
                    if m == 0 {
                        continue;
                    }
                    let res = match hit_blk {
                        Some(hb) => m & !hb.words[w],
                        None => m,
                    };
                    if res != 0 {
                        if out_blk.is_none() {
                            seen_free.insert(bkey, BitBlock::new_zeroed());
                            out_blk = seen_free.get_mut(&bkey);
                        }
                        if let Some(ref mut dst) = out_blk {
                            dst.words[w] |= res;
                        }
                    }
                }
            }
        }
        1 => {
            erode_pass_radius1(free_grids, Some(hit_grids), seen_free, None);
        }
        r => {
            // Iterating radius-1 box erosion `r` times equals Chebyshev radius-r erosion.
            let mut cur = fast_map_with_capacity::<u64, BitBlock>(free_grids.len());
            erode_pass_radius1(free_grids, None, &mut cur, Some(pool));
            for step in 1..r {
                if step + 1 == r {
                    erode_pass_radius1(&cur, Some(hit_grids), seen_free, None);
                } else {
                    let mut next = fast_map_with_capacity::<u64, BitBlock>(cur.len());
                    erode_pass_radius1(&cur, None, &mut next, Some(pool));
                    pool.recycle_map(&mut cur);
                    cur = next;
                }
            }
            pool.recycle_map(&mut cur);
        }
    }
}

fn merge_block_maps(dst: &mut FastHashMap<u64, BitBlock>, src: FastHashMap<u64, BitBlock>) {
    for (bkey, blk) in src {
        if let Some(existing) = dst.get_mut(&bkey) {
            existing.or_from(&blk);
        } else {
            dst.insert(bkey, blk);
        }
    }
}

// ============================================================================
// Exact UFOMap Ray Caster (Overloads 1 & 2)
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

#[inline(always)]
fn get_or_insert_block<'a>(
    grids: &'a mut FastHashMap<u64, BitBlock>,
    pool: &mut BlockPool,
    bkey: u64,
) -> &'a mut BitBlock {
    grids.entry(bkey).or_insert_with(|| pool.acquire())
}

/// 2x2x2 direct-indexed block cache covering `±64` voxels (`±6.4 m` at `0.1 m` resolution)
/// around the sensor origin, eliminating hash lookups during hit inflation and free-ray casting.
struct NearBlocks {
    ox: u32,
    oy: u32,
    oz: u32,
    slots: [Option<BitBlock>; 8],
}

impl NearBlocks {
    #[inline]
    fn new(origin_key: [u32; 3]) -> Self {
        Self {
            ox: origin_key[0].wrapping_sub(32) >> 6,
            oy: origin_key[1].wrapping_sub(32) >> 6,
            oz: origin_key[2].wrapping_sub(32) >> 6,
            slots: [None, None, None, None, None, None, None, None],
        }
    }

    #[inline(always)]
    fn slot_index(&self, bx: u32, by: u32, bz: u32) -> Option<usize> {
        let dx = bx.wrapping_sub(self.ox);
        let dy = by.wrapping_sub(self.oy);
        let dz = bz.wrapping_sub(self.oz);
        if (dx | dy | dz) < 2 {
            Some(((dz << 2) | (dy << 1) | dx) as usize)
        } else {
            None
        }
    }

    fn flush_into(self, dst: &mut FastHashMap<u64, BitBlock>) {
        for (slot, blk_opt) in self.slots.into_iter().enumerate() {
            if let Some(blk) = blk_opt {
                let bx = self.ox.wrapping_add((slot & 1) as u32);
                let by = self.oy.wrapping_add(((slot >> 1) & 1) as u32);
                let bz = self.oz.wrapping_add(((slot >> 2) & 1) as u32);
                let bkey = pack_block_key(bx, by, bz);
                if let Some(existing) = dst.get_mut(&bkey) {
                    existing.or_from(&blk);
                } else {
                    dst.insert(bkey, blk);
                }
            }
        }
    }
}

struct NearHitRefs<'a> {
    ox: u32,
    oy: u32,
    oz: u32,
    slots: [Option<&'a BitBlock>; 8],
}

impl<'a> NearHitRefs<'a> {
    fn from_map(origin_key: [u32; 3], hits: &'a FastHashMap<u64, BitBlock>) -> Self {
        let ox = origin_key[0].wrapping_sub(32) >> 6;
        let oy = origin_key[1].wrapping_sub(32) >> 6;
        let oz = origin_key[2].wrapping_sub(32) >> 6;
        let mut slots = [None; 8];
        for (slot, dst) in slots.iter_mut().enumerate() {
            let bx = ox.wrapping_add((slot & 1) as u32);
            let by = oy.wrapping_add(((slot >> 1) & 1) as u32);
            let bz = oz.wrapping_add(((slot >> 2) & 1) as u32);
            *dst = hits.get(&pack_block_key(bx, by, bz));
        }
        Self { ox, oy, oz, slots }
    }

    #[inline(always)]
    fn get(
        &self,
        far: &'a FastHashMap<u64, BitBlock>,
        bx: u32,
        by: u32,
        bz: u32,
    ) -> Option<&'a BitBlock> {
        let dx = bx.wrapping_sub(self.ox);
        let dy = by.wrapping_sub(self.oy);
        let dz = bz.wrapping_sub(self.oz);
        if (dx | dy | dz) < 2 {
            self.slots[((dz << 2) | (dy << 1) | dx) as usize]
        } else {
            far.get(&pack_block_key(bx, by, bz))
        }
    }
}

/// UFOMap `computeRay` overload 1: marks inflated hit segment `[origin, goal]`.
#[allow(clippy::too_many_arguments)]
fn cast_hit_ray(
    near_hits: &mut NearBlocks,
    hits: &mut FastHashMap<u64, BitBlock>,
    pool: &mut BlockPool,
    origin: [f32; 3],
    goal: [f32; 3],
    k: [u32; 3],
    voxel_border: [f32; 3],
    dir: [f32; 3],
    grid_size: f32,
    half: f32,
    inv_grid: f32,
) {
    let ddx = goal[0] - origin[0];
    let ddy = goal[1] - origin[1];
    let ddz = goal[2] - origin[2];
    let distance = (ddx * ddx + ddy * ddy + ddz * ddz).sqrt();

    let step = [sgn_f32(dir[0]), sgn_f32(dir[1]), sgn_f32(dir[2])];
    let (mut tmx, tdx, s0) = if step[0] != 0 {
        let inv_d = 1.0_f32 / dir[0];
        let tm = (voxel_border[0] + (step[0] as f32) * half) * inv_d;
        let td = grid_size * inv_d.abs();
        let sc = fast_ceil_f32((distance - tm) * (dir[0].abs() * inv_grid)).max(0.0_f32);
        (tm, td, sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let (mut tmy, tdy, s1) = if step[1] != 0 {
        let inv_d = 1.0_f32 / dir[1];
        let tm = (voxel_border[1] + (step[1] as f32) * half) * inv_d;
        let td = grid_size * inv_d.abs();
        let sc = fast_ceil_f32((distance - tm) * (dir[1].abs() * inv_grid)).max(0.0_f32);
        (tm, td, sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let (mut tmz, tdz, s2) = if step[2] != 0 {
        let inv_d = 1.0_f32 / dir[2];
        let tm = (voxel_border[2] + (step[2] as f32) * half) * inv_d;
        let td = grid_size * inv_d.abs();
        let sc = fast_ceil_f32((distance - tm) * (dir[2].abs() * inv_grid)).max(0.0_f32);
        (tm, td, sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let mut steps = (s0 + s1 + s2) as usize;
    let (mut kx, mut ky, mut kz) = (k[0], k[1], k[2]);
    let (sx, sy, sz) = (step[0] as u32, step[1] as u32, step[2] as u32);

    'blk: loop {
        let (bx, by, bz) = (kx >> 6, ky >> 6, kz >> 6);
        let blk = match near_hits.slot_index(bx, by, bz) {
            Some(s) => near_hits.slots[s].get_or_insert_with(|| pool.acquire()),
            None => get_or_insert_block(hits, pool, pack_block_key(bx, by, bz)),
        };
        blk.set(kx, ky, kz);
        while steps > 0 {
            steps -= 1;
            let crossed = if tmx <= tmy && tmx <= tmz {
                let prev = kx;
                kx = prev.wrapping_add(sx);
                tmx += tdx;
                ((prev ^ kx) & !63u32) != 0
            } else if tmy <= tmz {
                let prev = ky;
                ky = prev.wrapping_add(sy);
                tmy += tdy;
                ((prev ^ ky) & !63u32) != 0
            } else {
                let prev = kz;
                kz = prev.wrapping_add(sz);
                tmz += tdz;
                ((prev ^ kz) & !63u32) != 0
            };
            if crossed {
                continue 'blk;
            }
            blk.set(kx, ky, kz);
        }
        break;
    }
}

/// UFOMap `computeRay` overload 2: marks free-space ray from `origin` toward `goal`.
/// Uses 2x2x2 direct-indexed `near_misses` / `near_hits` caches and 4x4x4 register word
/// coalescing (cutting `BitBlock` memory reads/writes by ~3-4x along each ray).
#[allow(clippy::too_many_arguments)]
fn cast_miss_ray(
    near_misses: &mut NearBlocks,
    near_hits: &NearHitRefs<'_>,
    misses: &mut FastHashMap<u64, BitBlock>,
    pool: &mut BlockPool,
    hits: &FastHashMap<u64, BitBlock>,
    dir: [f32; 3],
    raw_distance: f32,
    mut k: [u32; 3],
    voxel_border: [f32; 3],
    grid_size: f32,
    half: f32,
    inv_grid: f32,
    max_distance: f32,
    compensate_inflate_unknown: u32,
    ray_passthrough_hits: bool,
) {
    if raw_distance <= 0.0_f32 || !raw_distance.is_finite() {
        return;
    }
    let distance = raw_distance.min(max_distance);

    let step = [sgn_f32(dir[0]), sgn_f32(dir[1]), sgn_f32(dir[2])];
    if step[0] == 0 && step[1] == 0 && step[2] == 0 {
        return;
    }

    let (mut tmx, tdx, s0) = if step[0] != 0 {
        let inv_d = 1.0_f32 / dir[0];
        let tm = (voxel_border[0] + (step[0] as f32) * half) * inv_d;
        let td = grid_size * inv_d.abs();
        let sc = fast_ceil_f32((distance - tm) * (dir[0].abs() * inv_grid));
        (tm, td, sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let (mut tmy, tdy, s1) = if step[1] != 0 {
        let inv_d = 1.0_f32 / dir[1];
        let tm = (voxel_border[1] + (step[1] as f32) * half) * inv_d;
        let td = grid_size * inv_d.abs();
        let sc = fast_ceil_f32((distance - tm) * (dir[1].abs() * inv_grid));
        (tm, td, sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let (mut tmz, tdz, s2) = if step[2] != 0 {
        let inv_d = 1.0_f32 / dir[2];
        let tm = (voxel_border[2] + (step[2] as f32) * half) * inv_d;
        let td = grid_size * inv_d.abs();
        let sc = fast_ceil_f32((distance - tm) * (dir[2].abs() * inv_grid));
        (tm, td, sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let mut steps = (s0 + s1 + s2).max(0.0_f32) as usize;
    let (mut kx, mut ky, mut kz) = (k[0], k[1], k[2]);
    let (sx, sy, sz) = (step[0] as u32, step[1] as u32, step[2] as u32);
    let (by_delta, bz_delta) = (sy.wrapping_shl(2), sz.wrapping_shl(4));

    let (mut cur_w, mut cur_b) = BitBlock::word_and_bit(kx, ky, kz);

    if ray_passthrough_hits {
        'pass: loop {
            let (bx, by, bz) = (kx >> 6, ky >> 6, kz >> 6);
            let blk = match near_misses.slot_index(bx, by, bz) {
                Some(s) => near_misses.slots[s].get_or_insert_with(|| pool.acquire()),
                None => get_or_insert_block(misses, pool, pack_block_key(bx, by, bz)),
            };
            let mut miss_acc = 1u64 << cur_b;
            while steps > 0 {
                steps -= 1;
                let diff = if tmx <= tmy && tmx <= tmz {
                    let prev = kx;
                    kx = prev.wrapping_add(sx);
                    tmx += tdx;
                    cur_b = cur_b.wrapping_add(sx);
                    prev ^ kx
                } else if tmy <= tmz {
                    let prev = ky;
                    ky = prev.wrapping_add(sy);
                    tmy += tdy;
                    cur_b = cur_b.wrapping_add(by_delta);
                    prev ^ ky
                } else {
                    let prev = kz;
                    kz = prev.wrapping_add(sz);
                    tmz += tdz;
                    cur_b = cur_b.wrapping_add(bz_delta);
                    prev ^ kz
                };
                if (diff & !3u32) == 0 {
                    miss_acc |= 1u64 << cur_b;
                } else {
                    blk.words[cur_w] |= miss_acc;
                    let (w, b) = BitBlock::word_and_bit(kx, ky, kz);
                    cur_w = w;
                    cur_b = b;
                    if (diff & !63u32) != 0 {
                        continue 'pass;
                    }
                    miss_acc = 1u64 << b;
                }
            }
            blk.words[cur_w] |= miss_acc;
            break;
        }
    } else {
        'ray: loop {
            let (bx, by, bz) = (kx >> 6, ky >> 6, kz >> 6);
            let blk = match near_misses.slot_index(bx, by, bz) {
                Some(s) => near_misses.slots[s].get_or_insert_with(|| pool.acquire()),
                None => get_or_insert_block(misses, pool, pack_block_key(bx, by, bz)),
            };
            let mut miss_acc = 1u64 << cur_b;
            if let Some(hb) = near_hits.get(hits, bx, by, bz) {
                let mut hb_word = hb.words[cur_w];
                while steps > 0 {
                    if (hb_word & (1u64 << cur_b)) != 0 {
                        blk.words[cur_w] |= miss_acc;
                        break 'ray;
                    }
                    steps -= 1;
                    let diff = if tmx <= tmy && tmx <= tmz {
                        let prev = kx;
                        kx = prev.wrapping_add(sx);
                        tmx += tdx;
                        cur_b = cur_b.wrapping_add(sx);
                        prev ^ kx
                    } else if tmy <= tmz {
                        let prev = ky;
                        ky = prev.wrapping_add(sy);
                        tmy += tdy;
                        cur_b = cur_b.wrapping_add(by_delta);
                        prev ^ ky
                    } else {
                        let prev = kz;
                        kz = prev.wrapping_add(sz);
                        tmz += tdz;
                        cur_b = cur_b.wrapping_add(bz_delta);
                        prev ^ kz
                    };
                    if (diff & !3u32) == 0 {
                        miss_acc |= 1u64 << cur_b;
                    } else {
                        blk.words[cur_w] |= miss_acc;
                        let (w, b) = BitBlock::word_and_bit(kx, ky, kz);
                        cur_w = w;
                        cur_b = b;
                        if (diff & !63u32) != 0 {
                            continue 'ray;
                        }
                        miss_acc = 1u64 << b;
                        hb_word = hb.words[w];
                    }
                }
            } else {
                while steps > 0 {
                    steps -= 1;
                    let diff = if tmx <= tmy && tmx <= tmz {
                        let prev = kx;
                        kx = prev.wrapping_add(sx);
                        tmx += tdx;
                        cur_b = cur_b.wrapping_add(sx);
                        prev ^ kx
                    } else if tmy <= tmz {
                        let prev = ky;
                        ky = prev.wrapping_add(sy);
                        tmy += tdy;
                        cur_b = cur_b.wrapping_add(by_delta);
                        prev ^ ky
                    } else {
                        let prev = kz;
                        kz = prev.wrapping_add(sz);
                        tmz += tdz;
                        cur_b = cur_b.wrapping_add(bz_delta);
                        prev ^ kz
                    };
                    if (diff & !3u32) == 0 {
                        miss_acc |= 1u64 << cur_b;
                    } else {
                        blk.words[cur_w] |= miss_acc;
                        let (w, b) = BitBlock::word_and_bit(kx, ky, kz);
                        cur_w = w;
                        cur_b = b;
                        if (diff & !63u32) != 0 {
                            continue 'ray;
                        }
                        miss_acc = 1u64 << b;
                    }
                }
            }
            blk.words[cur_w] |= miss_acc;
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
            let (bx, by, bz) = (k[0] >> 6, k[1] >> 6, k[2] >> 6);
            let blk = match near_misses.slot_index(bx, by, bz) {
                Some(s) => near_misses.slots[s].get_or_insert_with(|| pool.acquire()),
                None => get_or_insert_block(misses, pool, pack_block_key(bx, by, bz)),
            };
            while last[advance_dim].abs_diff(k[advance_dim]) != compensate_inflate_unknown {
                advance_dim = min_element_index(t_max);
                if step[advance_dim] == 0 {
                    break 'comp;
                }
                let prev = k[advance_dim];
                let next = prev.wrapping_add(step[advance_dim] as u32);
                k[advance_dim] = next;
                t_max[advance_dim] += t_delta[advance_dim];
                if ((prev ^ next) & !63u32) != 0 {
                    let (nbx, nby, nbz) = (k[0] >> 6, k[1] >> 6, k[2] >> 6);
                    let nblk = match near_misses.slot_index(nbx, nby, nbz) {
                        Some(s) => near_misses.slots[s].get_or_insert_with(|| pool.acquire()),
                        None => get_or_insert_block(misses, pool, pack_block_key(nbx, nby, nbz)),
                    };
                    nblk.set(k[0], k[1], k[2]);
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

/// Reusable O(N) open-addressing deduplicator for depth-20 packed voxel keys
/// (bit 63 always set so `0` marks an empty slot).
struct FlatCodeSet {
    slots: Vec<u64>,
    mask: usize,
}

impl FlatCodeSet {
    fn new() -> Self {
        Self {
            slots: Vec::new(),
            mask: 0,
        }
    }

    fn prepare(&mut self, max_entries: usize) {
        let needed = (max_entries.saturating_mul(2)).max(64).next_power_of_two();
        if self.slots.len() < needed {
            self.slots.clear();
            self.slots.resize(needed, 0);
        } else {
            self.slots[..needed].fill(0);
        }
        self.mask = needed - 1;
    }

    #[inline(always)]
    fn insert(&mut self, code: u64) -> bool {
        let key = code | (1u64 << 63);
        let h = key.wrapping_mul(0x517cc1b727220a95);
        let mut slot = ((h ^ (h >> 32)) as usize) & self.mask;
        loop {
            let cur = self.slots[slot];
            if cur == 0 {
                self.slots[slot] = key;
                return true;
            }
            if cur == key {
                return false;
            }
            slot = (slot + 1) & self.mask;
        }
    }
}

struct ScanScratch {
    code_set: FlatCodeSet,
    goal_rays: Vec<([f32; 3], [f32; 3], f32)>,
    hits: FastHashMap<u64, BitBlock>,
    misses: FastHashMap<u64, BitBlock>,
    pool: BlockPool,
}

impl ScanScratch {
    fn new() -> Self {
        Self {
            code_set: FlatCodeSet::new(),
            goal_rays: Vec::new(),
            hits: fast_map_with_capacity(128),
            misses: fast_map_with_capacity(128),
            pool: BlockPool::new(),
        }
    }

    fn build_goal_rays(
        &mut self,
        cfg: &ValidatedConfig,
        scan: &[LtMapDufoPointXyzi],
        xform: &PoseTransform,
        origin: [f32; 3],
    ) -> MapResult<()> {
        let min_range_sq = cfg.min_range_m * cfg.min_range_m;
        self.code_set.prepare(scan.len());
        self.goal_rays.clear();
        self.goal_rays.reserve(scan.len());
        let res = cfg.resolution_m;
        for pt in scan {
            let world = xform.apply_xyz(pt.x, pt.y, pt.z);
            if !world[0].is_finite() || !world[1].is_finite() || !world[2].is_finite() {
                return Err(MapError::invalid_arg("transformed scan point is non-finite"));
            }
            let dx = world[0] - origin[0];
            let dy = world[1] - origin[1];
            let dz = world[2] - origin[2];
            if dx * dx + dy * dy + dz * dz >= min_range_sq {
                let kx = to_key_axis(world[0], res)?;
                let ky = to_key_axis(world[1], res)?;
                let kz = to_key_axis(world[2], res)?;
                let code = pack_voxel_key(kx, ky, kz);
                if self.code_set.insert(code) {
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
                        self.goal_rays
                            .push((goal, [gdx * inv_d, gdy * inv_d, gdz * inv_d], distance));
                    }
                }
            }
        }
        Ok(())
    }

    fn integrate_single_scan(
        &mut self,
        cfg: &ValidatedConfig,
        scan: &[LtMapDufoPointXyzi],
        pose: &LtMapDufoPose,
        sensor_origin: [f32; 3],
        seen_free: &mut FastHashMap<u64, BitBlock>,
    ) -> MapResult<()> {
        let xform = PoseTransform::from_pose(pose);
        let origin = xform.apply_xyz(sensor_origin[0], sensor_origin[1], sensor_origin[2]);
        if !origin[0].is_finite() || !origin[1].is_finite() || !origin[2].is_finite() {
            return Err(MapError::invalid_arg(
                "transformed sensor origin is non-finite",
            ));
        }
        if scan.is_empty() {
            return Ok(());
        }

        let origin_key = to_key(cfg.resolution_m, origin[0], origin[1], origin[2])?;
        let origin_coord = [
            to_coord_axis(origin_key[0], cfg.resolution_m),
            to_coord_axis(origin_key[1], cfg.resolution_m),
            to_coord_axis(origin_key[2], cfg.resolution_m),
        ];
        let origin_border = [
            origin_coord[0] - origin[0],
            origin_coord[1] - origin[1],
            origin_coord[2] - origin[2],
        ];

        self.build_goal_rays(cfg, scan, &xform, origin)?;
        if self.goal_rays.is_empty() {
            return Ok(());
        }

        self.pool.recycle_map(&mut self.hits);
        self.pool.recycle_map(&mut self.misses);

        let grid_size = cfg.resolution_m as f32;
        let half = grid_size * 0.5_f32;
        let inv_grid = 1.0_f32 / grid_size;

        // Pass 1: Inflate hits along `[goal - dir * inflate_hits_dist, goal]`.
        let mut near_hits = NearBlocks::new(origin_key);
        for &(goal, dir, distance) in &self.goal_rays {
            if cfg.min_range_m > distance {
                continue;
            }
            let hit_origin = [
                goal[0] - dir[0] * cfg.inflate_hits_dist_m,
                goal[1] - dir[1] * cfg.inflate_hits_dist_m,
                goal[2] - dir[2] * cfg.inflate_hits_dist_m,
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
            cast_hit_ray(
                &mut near_hits,
                &mut self.hits,
                &mut self.pool,
                hit_origin,
                goal,
                hk,
                hborder,
                dir,
                grid_size,
                half,
                inv_grid,
            );
        }
        near_hits.flush_into(&mut self.hits);

        // Pass 2: Cast free-space rays from sensor origin toward each voxel goal.
        let near_hit_refs = NearHitRefs::from_map(origin_key, &self.hits);
        let mut near_misses = NearBlocks::new(origin_key);
        for &(_, dir, distance) in &self.goal_rays {
            cast_miss_ray(
                &mut near_misses,
                &near_hit_refs,
                &mut self.misses,
                &mut self.pool,
                &self.hits,
                dir,
                distance,
                origin_key,
                origin_border,
                grid_size,
                half,
                inv_grid,
                cfg.max_distance,
                cfg.compensate_inflate_unknown,
                cfg.ray_passthrough_hits,
            );
        }
        near_misses.flush_into(&mut self.misses);

        // Pass 3: Erode free-space grids and accumulate into persistent `seen_free`.
        accumulate_eroded_misses(
            cfg.inflate_unknown,
            &self.misses,
            &self.hits,
            seen_free,
            &mut self.pool,
        );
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

pub struct DufoMap {
    cfg: ValidatedConfig,
    seen_free: FastHashMap<u64, BitBlock>,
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
        self.scratch.pool.recycle_map(&mut self.scratch.hits);
        self.scratch.pool.recycle_map(&mut self.scratch.misses);
    }

    pub fn observe(
        &mut self,
        scan: &[LtMapDufoPointXyzi],
        pose: &LtMapDufoPose,
        sensor_origin: [f32; 3],
    ) -> MapResult<()> {
        if self.cfg.num_threads <= 1 || scan.len() < 4096 {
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
        let origin_coord = [
            to_coord_axis(origin_key[0], cfg.resolution_m),
            to_coord_axis(origin_key[1], cfg.resolution_m),
            to_coord_axis(origin_key[2], cfg.resolution_m),
        ];
        let origin_border = [
            origin_coord[0] - origin[0],
            origin_coord[1] - origin[1],
            origin_coord[2] - origin[2],
        ];

        self.scratch.build_goal_rays(&cfg, scan, &xform, origin)?;
        if self.scratch.goal_rays.is_empty() {
            return Ok(());
        }

        self.scratch.pool.recycle_map(&mut self.scratch.hits);
        self.scratch.pool.recycle_map(&mut self.scratch.misses);

        let grid_size = cfg.resolution_m as f32;
        let half = grid_size * 0.5_f32;
        let inv_grid = 1.0_f32 / grid_size;
        let threads = cfg
            .num_threads
            .min(self.scratch.goal_rays.len().div_ceil(1024))
            .max(1);
        let chunk_size = self.scratch.goal_rays.len().div_ceil(threads);

        // Pass 1: hit segments are only ~2-4 voxels long, so trace directly into recycled
        // `scratch.hits` on moderate scans to avoid thread spawn + N-way BitBlock merge overhead.
        if self.scratch.goal_rays.len() < 32_768 {
            let mut near_hits = NearBlocks::new(origin_key);
            for &(goal, dir, distance) in &self.scratch.goal_rays {
                if cfg.min_range_m > distance {
                    continue;
                }
                let hit_origin = [
                    goal[0] - dir[0] * cfg.inflate_hits_dist_m,
                    goal[1] - dir[1] * cfg.inflate_hits_dist_m,
                    goal[2] - dir[2] * cfg.inflate_hits_dist_m,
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
                cast_hit_ray(
                    &mut near_hits,
                    &mut self.scratch.hits,
                    &mut self.scratch.pool,
                    hit_origin,
                    goal,
                    hk,
                    hborder,
                    dir,
                    grid_size,
                    half,
                    inv_grid,
                );
            }
            near_hits.flush_into(&mut self.scratch.hits);
        } else {
            let goal_rays = &self.scratch.goal_rays;
            let partial_hits: Vec<FastHashMap<u64, BitBlock>> = std::thread::scope(|scope| {
                let handles: Vec<_> = goal_rays
                    .chunks(chunk_size)
                    .map(|chunk| {
                        scope.spawn(move || {
                            let mut local_hits = fast_map_with_capacity::<u64, BitBlock>(64);
                            let mut local_pool = BlockPool::new();
                            let mut near_hits = NearBlocks::new(origin_key);
                            for &(goal, dir, distance) in chunk {
                                if cfg.min_range_m > distance {
                                    continue;
                                }
                                let hit_origin = [
                                    goal[0] - dir[0] * cfg.inflate_hits_dist_m,
                                    goal[1] - dir[1] * cfg.inflate_hits_dist_m,
                                    goal[2] - dir[2] * cfg.inflate_hits_dist_m,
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
                                cast_hit_ray(
                                    &mut near_hits,
                                    &mut local_hits,
                                    &mut local_pool,
                                    hit_origin,
                                    goal,
                                    hk,
                                    hborder,
                                    dir,
                                    grid_size,
                                    half,
                                    inv_grid,
                                );
                            }
                            near_hits.flush_into(&mut local_hits);
                            local_hits
                        })
                    })
                    .collect();
                handles.into_iter().map(|h| h.join().unwrap()).collect()
            });
            for part in partial_hits {
                merge_block_maps(&mut self.scratch.hits, part);
            }
        }

        // Parallel Pass 2: cast miss rays against immutable `hits` with 2x2x2 near-block cache.
        let hits_ref = &self.scratch.hits;
        let near_hit_refs = &NearHitRefs::from_map(origin_key, hits_ref);
        let goal_rays = &self.scratch.goal_rays;
        let partial_misses: Vec<FastHashMap<u64, BitBlock>> = std::thread::scope(|scope| {
            let handles: Vec<_> = goal_rays
                .chunks(chunk_size)
                .map(|chunk| {
                    scope.spawn(move || {
                        let mut local_misses = fast_map_with_capacity::<u64, BitBlock>(64);
                        let mut local_pool = BlockPool::new();
                        let mut near_misses = NearBlocks::new(origin_key);
                        for &(_, dir, distance) in chunk {
                            cast_miss_ray(
                                &mut near_misses,
                                near_hit_refs,
                                &mut local_misses,
                                &mut local_pool,
                                hits_ref,
                                dir,
                                distance,
                                origin_key,
                                origin_border,
                                grid_size,
                                half,
                                inv_grid,
                                cfg.max_distance,
                                cfg.compensate_inflate_unknown,
                                cfg.ray_passthrough_hits,
                            );
                        }
                        near_misses.flush_into(&mut local_misses);
                        local_misses
                    })
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        });
        for part in partial_misses {
            merge_block_maps(&mut self.scratch.misses, part);
        }

        accumulate_eroded_misses(
            cfg.inflate_unknown,
            &self.scratch.misses,
            &self.scratch.hits,
            &mut self.seen_free,
            &mut self.scratch.pool,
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
        let bkey = pack_block_key(kx >> 6, ky >> 6, kz >> 6);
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
    seen_free: &FastHashMap<u64, BitBlock>,
    resolution_m: f64,
    source: &[LtMapDufoPointXyzi],
    mask_out: &mut [u8],
) {
    let mut cached_bkey = u64::MAX;
    let mut cached_blk: Option<&BitBlock> = None;

    for (pt, out) in source.iter().zip(mask_out.iter_mut()) {
        if !pt.x.is_finite() || !pt.y.is_finite() || !pt.z.is_finite() {
            *out = 0;
            continue;
        }
        let Ok(kx) = to_key_axis(pt.x, resolution_m) else {
            *out = 0;
            continue;
        };
        let Ok(ky) = to_key_axis(pt.y, resolution_m) else {
            *out = 0;
            continue;
        };
        let Ok(kz) = to_key_axis(pt.z, resolution_m) else {
            *out = 0;
            continue;
        };
        let bkey = pack_block_key(kx >> 6, ky >> 6, kz >> 6);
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
    seen_free: &FastHashMap<u64, BitBlock>,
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

fn read_pcd_header(reader: &mut BufReader<File>, path: &Path) -> MapResult<RawPcdHeader> {
    let mut lines = Vec::new();
    let mut fields = Vec::new();
    let mut sizes = Vec::new();
    let mut types = Vec::new();
    let mut counts = Vec::new();
    let mut points = 0u64;
    let mut has_points = false;
    let mut data = String::new();

    let mut raw_line = Vec::new();
    loop {
        raw_line.clear();
        let n = reader
            .read_until(b'\n', &mut raw_line)
            .map_err(|e| MapError::io(format!("failed to read PCD header {}: {e}", path.display())))?;
        if n == 0 {
            break;
        }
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

    let payload_offset = reader
        .stream_position()
        .map_err(|e| MapError::io(format!("failed to read PCD stream position: {e}")))?;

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
        let file_len = reader
            .get_ref()
            .metadata()
            .map_err(|e| MapError::io(format!("failed to stat PCD {}: {e}", path.display())))?
            .len();
        let stride = header.stride() as u64;
        let expected = header
            .points
            .checked_mul(stride)
            .ok_or_else(|| {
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
    Ok(header)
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

pub fn read_pcd_xyzi(path: &Path) -> MapResult<Vec<LtMapDufoPointXyzi>> {
    let file =
        File::open(path).map_err(|_| MapError::io(format!("failed to open PCD: {}", path.display())))?;
    let mut reader = BufReader::with_capacity(256 * 1024, file);
    let header = read_pcd_header(&mut reader, path)?;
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
        while read_ascii_row(&mut reader, expected_scalars, path, &mut line)? {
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
        return Ok(points);
    }

    if count == 0 {
        return Ok(points);
    }

    let stride = header.stride();
    let offsets = header.field_offsets(true);
    let is_f32 = |idx: usize| header.types[idx] == b'F' && header.sizes[idx] == 4 && header.counts[idx] == 1;

    if header.data == "binary_compressed" {
        let data = decompress_pcd_payload(&mut reader, &header, path)?;
        // PCL binary_compressed stores fields in planar (column-major) order.
        let mut field_bases = Vec::with_capacity(header.fields.len());
        let mut base = 0usize;
        for idx in 0..header.fields.len() {
            field_bases.push(base);
            base += count * header.counts[idx] * header.sizes[idx];
        }
        let mut row_tmp = vec![0u8; stride];
        let f32_geom =
            is_f32(x_idx) && is_f32(y_idx) && is_f32(z_idx) && i_idx.map_or(true, is_f32);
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
            for i in 0..count {
                for f in 0..header.fields.len() {
                    let fsz = header.counts[f] * header.sizes[f];
                    let src_off = field_bases[f] + i * fsz;
                    row_tmp[offsets[f]..offsets[f] + fsz]
                        .copy_from_slice(&data[src_off..src_off + fsz]);
                }
                points.push(LtMapDufoPointXyzi {
                    x: read_scalar_f32(&row_tmp, &header, &offsets, x_idx)?,
                    y: read_scalar_f32(&row_tmp, &header, &offsets, y_idx)?,
                    z: read_scalar_f32(&row_tmp, &header, &offsets, z_idx)?,
                    intensity: match i_idx {
                        Some(idx) => read_scalar_f32(&row_tmp, &header, &offsets, idx)?,
                        None => 1.0_f32,
                    },
                });
            }
        }
        return Ok(points);
    }

    // `DATA binary` bulk-buffered reader.
    let f32_geom = is_f32(x_idx) && is_f32(y_idx) && is_f32(z_idx) && i_idx.map_or(true, is_f32);
    let x_off = offsets[x_idx];
    let y_off = offsets[y_idx];
    let z_off = offsets[z_idx];
    let i_off = i_idx.map(|idx| offsets[idx]);

    let chunk_points = (BULK_READ_CHUNK_BYTES / stride).max(1);
    let mut chunk_buf = vec![0u8; count.min(chunk_points) * stride];
    let mut remaining = count;

    while remaining > 0 {
        let batch = remaining.min(chunk_points);
        let bytes = batch * stride;
        reader.read_exact(&mut chunk_buf[..bytes]).map_err(|_| {
            MapError::format(format!("truncated PCD point data: {}", path.display()))
        })?;
        if f32_geom {
            if let Some(ioff) = i_off {
                for row in chunk_buf[..bytes].chunks_exact(stride) {
                    points.push(LtMapDufoPointXyzi {
                        x: read_le_f32(row, x_off),
                        y: read_le_f32(row, y_off),
                        z: read_le_f32(row, z_off),
                        intensity: read_le_f32(row, ioff),
                    });
                }
            } else {
                for row in chunk_buf[..bytes].chunks_exact(stride) {
                    points.push(LtMapDufoPointXyzi {
                        x: read_le_f32(row, x_off),
                        y: read_le_f32(row, y_off),
                        z: read_le_f32(row, z_off),
                        intensity: 1.0_f32,
                    });
                }
            }
        } else {
            for row in chunk_buf[..bytes].chunks_exact(stride) {
                points.push(LtMapDufoPointXyzi {
                    x: read_scalar_f32(row, &header, &offsets, x_idx)?,
                    y: read_scalar_f32(row, &header, &offsets, y_idx)?,
                    z: read_scalar_f32(row, &header, &offsets, z_idx)?,
                    intensity: match i_idx {
                        Some(idx) => read_scalar_f32(row, &header, &offsets, idx)?,
                        None => 1.0_f32,
                    },
                });
            }
        }
        remaining -= batch;
    }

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

fn same_file(left: &Path, right: &Path) -> bool {
    if left == right {
        return true;
    }
    if left.exists() && right.exists() {
        if let (Ok(cl), Ok(cr)) = (fs::canonicalize(left), fs::canonicalize(right)) {
            return cl == cr;
        }
    }
    false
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
        if !options.backup_pcd.exists() {
            if fs::hard_link(&options.map_pcd, &options.backup_pcd).is_err() {
                if let Err(e) = fs::copy(&options.map_pcd, &options.backup_pcd) {
                    return CleanStaticResult::fail(
                        "backup_failed",
                        format!(
                            "failed to backup map.pcd to {}: {e}",
                            options.backup_pcd.display()
                        ),
                    );
                }
            }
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

    if same_file(&clean_path, &removed_path) {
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
        if same_file(&clean_path, protected) || same_file(&removed_path, protected) {
            return CleanStaticResult::fail(
                "bad_output_path",
                "outputs cannot overwrite source, poses, backup or staging files",
            );
        }
    }
    if !options.dry_run
        && !options.overwrite
        && (clean_path.exists()
            || removed_path.exists()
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
    for patch in &patches {
        if same_file(&clean_path, patch) || same_file(&removed_path, patch) {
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

    let source_map = match read_pcd_xyzi(&map_pcd) {
        Ok(pts) => pts,
        Err(e) => return CleanStaticResult::fail("exception", e.message),
    };
    if source_map.is_empty() {
        return CleanStaticResult::fail("empty_source_map", "map.pcd contains no points");
    }
    if !all_points_finite(&source_map) {
        return CleanStaticResult::fail(
            "invalid_map_point",
            "map.pcd contains non-finite coordinates",
        );
    }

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
    let all_frames: Vec<(String, PathBuf, LtMapDufoPose)> = if options.remove_under_floor {
        matched_scans
            .iter()
            .map(|s| (s.name.clone(), s.path.clone(), s.pose))
            .collect()
    } else {
        Vec::new()
    };
    let selected_scans = select_keyframes(matched_scans, options.keyframe_step_m);

    let dufo_cfg = match ValidatedConfig::from_raw(&LtMapDufoConfig {
        resolution_m: options.voxel_size_m,
        max_range_m: options.max_range_m as f32,
        num_threads: options.num_threads as u32,
        ..LtMapDufoConfig::default()
    }) {
        Ok(c) => c,
        Err(e) => return CleanStaticResult::fail("exception", e.message),
    };

    // Each scan's `seen_free` contribution is independent and combined via bitwise OR,
    // enabling lock-free parallel scan reading + ray casting + erosion across threads.
    let shared_seen_free: Mutex<FastHashMap<u64, BitBlock>> =
        Mutex::new(fast_map_with_capacity(256));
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

    std::thread::scope(|scope| {
        for _ in 0..worker_count {
            scope.spawn(|| {
                let mut scratch = ScanScratch::new();
                let mut local_seen = fast_map_with_capacity::<u64, BitBlock>(128);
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
                            record_scan_error(&first_error, &failed_flag, idx, "exception", e.message);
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
                        let first_world = points.first().map(|p| xf.apply_xyz(p.x, p.y, p.z));
                        let last_world = points.last().map(|p| xf.apply_xyz(p.x, p.y, p.z));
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
                        record_scan_error(&first_error, &failed_flag, idx, "exception", e.message);
                        break;
                    }
                    if local_seen.len() >= LOCAL_SEEN_FREE_FLUSH_BLOCKS {
                        let flushed =
                            std::mem::replace(&mut local_seen, fast_map_with_capacity(128));
                        let mut guard = shared_seen_free.lock().unwrap_or_else(|e| e.into_inner());
                        merge_block_maps(&mut guard, flushed);
                    }
                }
                if !local_seen.is_empty() {
                    let mut guard = shared_seen_free.lock().unwrap_or_else(|e| e.into_inner());
                    merge_block_maps(&mut guard, local_seen);
                }
                if !local_meta.is_empty() {
                    let mut guard = shared_scan_meta.lock().unwrap_or_else(|e| e.into_inner());
                    for (name, meta) in local_meta {
                        guard.insert(name, meta);
                    }
                }
            });
        }
    });

    if let Some((_, reason, message)) = first_error.into_inner().unwrap_or_else(|e| e.into_inner())
    {
        return CleanStaticResult::fail(reason, message);
    }

    if matched_patches == 0 || !has_scan_points.load(Ordering::Relaxed) {
        return CleanStaticResult::fail(
            "no_matched_patch_evidence",
            "no patch PCD files matched poses.txt",
        );
    }

    let seen_free = shared_seen_free
        .into_inner()
        .unwrap_or_else(|e| e.into_inner());
    let mut remove_mask = vec![0u8; source_map.len()];
    fill_remove_mask_from_grid(
        &seen_free,
        dufo_cfg.resolution_m,
        dufo_cfg.num_threads,
        &source_map,
        &mut remove_mask,
    );

    let mut under_floor = UnderFloorStats::default();
    if !options.remove_under_floor {
        under_floor.skip_reason = "disabled".into();
    } else {
        // Verify that `source_map` is the patches transformed and concatenated in
        // `poses.txt` order using the metadata already collected in the scan pass.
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

    let removed_points = remove_mask.iter().filter(|&&v| v == 1).count() as u64;
    let source_points = source_map.len() as u64;
    let kept_points = source_points - removed_points;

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
    };

    if !options.dry_run {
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
            return result;
        }
        result.clean_pcd = generic_path_string(&clean_path);
        result.removed_pcd = generic_path_string(&removed_path);
        result.backup_pcd = saved.backup_pcd;
        result.stats.applied = u8::from(options.apply_to_map);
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
        // Deterministic pseudo-random test across 27 4x4x4 bitboards.
        let mut seed = 0x9E37_79B9_7F4A_7C15_u64;
        let mut next_u64 = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            // Bias towards high density (~90% 1s) so erosion produces mixed 0/1 outputs.
            let a = seed;
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            let b = seed;
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            a | b | seed
        };

        for _ in 0..64 {
            let mut g = [0u64; 27];
            for item in &mut g {
                *item = next_u64();
            }
            let fast = erode_3x3x3_word(&g);
            let mut naive = 0u64;
            for lz in 0i32..4 {
                for ly in 0i32..4 {
                    for lx in 0i32..4 {
                        let mut all_set = true;
                        'nbr: for dz in -1..=1 {
                            for dy in -1..=1 {
                                for dx in -1..=1 {
                                    let nx = lx + dx;
                                    let ny = ly + dy;
                                    let nz = lz + dz;
                                    let (bx, cx) = if nx < 0 {
                                        (0, 3)
                                    } else if nx >= 4 {
                                        (2, 0)
                                    } else {
                                        (1, nx)
                                    };
                                    let (by, cy) = if ny < 0 {
                                        (0, 3)
                                    } else if ny >= 4 {
                                        (2, 0)
                                    } else {
                                        (1, ny)
                                    };
                                    let (bz, cz) = if nz < 0 {
                                        (0, 3)
                                    } else if nz >= 4 {
                                        (2, 0)
                                    } else {
                                        (1, nz)
                                    };
                                    let word = g[(bz * 9 + by * 3 + bx) as usize];
                                    let bit = ((cz << 4) | (cy << 2) | cx) as u32;
                                    if (word & (1u64 << bit)) == 0 {
                                        all_set = false;
                                        break 'nbr;
                                    }
                                }
                            }
                        }
                        if all_set {
                            let bit = ((lz << 4) | (ly << 2) | lx) as u32;
                            naive |= 1u64 << bit;
                        }
                    }
                }
            }
            assert_eq!(fast, naive);
        }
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
}
