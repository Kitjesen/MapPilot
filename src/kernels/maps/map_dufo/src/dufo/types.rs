//! C-ABI types, coordinate quantization, and rigid pose transforms for DUFOMap.

use std::path::PathBuf;

use lingtu_map_io::common::{json_escape_into, MapError, MapResult};
use crate::under_floor::UnderFloorStats;

pub const DUFO_DEPTH_LEVELS: u8 = 20;
pub const DUFO_HALF_MAX_VALUE: u32 = 1u32 << (DUFO_DEPTH_LEVELS - 2);
pub const DUFO_MAX_KEY_VALUE: u32 = DUFO_HALF_MAX_VALUE * 2;
pub const DUFO_DEFAULT_MIN_RANGE_M: f32 = 0.2;
pub const DUFO_DEFAULT_INFLATE_HITS_DIST_M: f32 = 0.2;
pub const DUFO_DEFAULT_INFLATE_UNKNOWN: u32 = 1;

pub(super) const BLOCK_WORDS: usize = 4096; // 64x64x64 voxels = 16x16x16 words of 4x4x4 bits
pub(super) const BULK_READ_CHUNK_BYTES: usize = 4 * 1024 * 1024;
pub(super) const PARTITION_OUT_BUF_BYTES: usize = 1024 * 1024;
pub(super) const LOCAL_SEEN_FREE_FLUSH_BLOCKS: usize = 2048;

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
    pub(super) fn fail(reason: impl Into<String>, message: impl Into<String>) -> Self {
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
pub fn to_key_axis(coord: f32, resolution_m: f64) -> MapResult<u32> {
    if !coord.is_finite() {
        return Err(MapError::invalid_arg("coordinate is non-finite"));
    }
    let shifted = ((coord as f64) / resolution_m).floor() + (DUFO_HALF_MAX_VALUE as f64);
    if !(0.0..DUFO_MAX_KEY_VALUE as f64).contains(&shifted) {
        return Err(MapError::out_of_range(
            "coordinate exceeds depth-20 DUFOMap range",
        ));
    }
    Ok(shifted as u32)
}

#[inline(always)]
pub(super) fn to_key_axis_unchecked(coord: f32, resolution_m: f64) -> u32 {
    let shifted = ((coord as f64) / resolution_m).floor() + (DUFO_HALF_MAX_VALUE as f64);
    shifted.clamp(0.0, (DUFO_MAX_KEY_VALUE - 1) as f64) as u32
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
