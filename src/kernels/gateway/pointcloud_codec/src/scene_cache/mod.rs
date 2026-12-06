#![forbid(unsafe_code)]
//! Pure-Rust stateful voxel scene cache and O(N) stateless voxel key / downsampling helpers.

mod cache;
mod downsample;
mod hash_tables;
#[cfg(test)]
mod tests;

pub use cache::LtCloudSceneCache;
pub use downsample::{voxel_downsample_f32, voxel_downsample_f64};

pub const VOXEL_KEY_BIAS: i64 = 1 << 20;
const VOXEL_MIN_F32: f32 = -(VOXEL_KEY_BIAS as f32);
const VOXEL_MAX_F32: f32 = (VOXEL_KEY_BIAS - 1) as f32;
const VOXEL_MIN_F64: f64 = -(VOXEL_KEY_BIAS as f64);
const VOXEL_MAX_F64: f64 = (VOXEL_KEY_BIAS - 1) as f64;
const HIT_MAP_GC_LIMIT: usize = 200_000;

pub const LT_SCENE_INGEST_REPLACE: u32 = 0;
pub const LT_SCENE_INGEST_MERGE: u32 = 1;
pub const LT_SCENE_INGEST_MERGE_REPLACE_XY: u32 = 2;
pub const LT_SCENE_INGEST_UPDATE_CLEAN: u32 = 3;
pub const LT_SCENE_INGEST_RECORD_HITS: u32 = 4;
pub const LT_SCENE_INGEST_PROMOTE_HITS: u32 = 5;
pub const LT_SCENE_INGEST_PROMOTE_HITS_REPLACE_XY: u32 = 6;

/// Configuration snapshot for `LtCloudSceneCache` size/offset ABI probes.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSceneCacheConfig {
    pub voxel_size: f64,
    pub max_points: u32,
    pub min_hits: i32,
    pub stale_grace: i32,
    pub max_stale_drops: u32,
}

#[inline]
fn fib_hash_u64(k: u64, shift: u32) -> usize {
    (k.wrapping_mul(0x517cc1b727220a95) >> shift) as usize
}

#[inline]
fn fib_hash_u128(k: u128, shift: u32) -> usize {
    let lo = k as u64;
    let hi = (k >> 64) as u64;
    let mixed = lo.wrapping_mul(0x517cc1b727220a95) ^ hi.wrapping_mul(0x9e3779b97f4a7c15);
    (mixed.wrapping_mul(0x517cc1b727220a95) >> shift) as usize
}

#[inline]
pub fn quantize_axis_f32(coord: f32, inv_voxel: f32) -> i64 {
    let s = coord * inv_voxel;
    if s.is_nan() {
        VOXEL_KEY_BIAS
    } else if s <= VOXEL_MIN_F32 {
        0
    } else if s >= VOXEL_MAX_F32 {
        2 * VOXEL_KEY_BIAS - 1
    } else {
        (s as i64) + VOXEL_KEY_BIAS
    }
}

#[inline]
pub fn quantize_axis_f64(coord: f64, inv_voxel: f64) -> i64 {
    let s = coord * inv_voxel;
    if s.is_nan() {
        VOXEL_KEY_BIAS
    } else if s <= VOXEL_MIN_F64 {
        0
    } else if s >= VOXEL_MAX_F64 {
        2 * VOXEL_KEY_BIAS - 1
    } else {
        (s as i64) + VOXEL_KEY_BIAS
    }
}

#[inline]
pub fn pack_voxel_key_f32(pt: [f32; 3], inv_voxel_f32: f32) -> i64 {
    let kx = quantize_axis_f32(pt[0], inv_voxel_f32);
    let ky = quantize_axis_f32(pt[1], inv_voxel_f32);
    let kz = quantize_axis_f32(pt[2], inv_voxel_f32);
    (kx << 42) | (ky << 21) | kz
}

#[inline]
pub fn pack_voxel_key_f64(pt: [f64; 3], inv_voxel_f64: f64) -> i64 {
    let kx = quantize_axis_f64(pt[0], inv_voxel_f64);
    let ky = quantize_axis_f64(pt[1], inv_voxel_f64);
    let kz = quantize_axis_f64(pt[2], inv_voxel_f64);
    (kx << 42) | (ky << 21) | kz
}
