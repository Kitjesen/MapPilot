#![forbid(unsafe_code)]

use std::collections::hash_map::Entry;

use crate::common::{fast_map_with_capacity, CloudSlice, FastHashMap, MapError, MapResult};

pub const K_ANY_SEMANTIC_MAP_GENERATION: u64 = u64::MAX;
const SEMANTIC_BIN_COUNT: usize = 4;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMapSemOccConfig {
    pub voxel_size_m: f32,
    pub max_range_m: f32,
    pub min_z_m: f32,
    pub max_z_m: f32,
    pub hit_log_odds: f32,
    pub miss_log_odds: f32,
    pub min_log_odds: f32,
    pub max_log_odds: f32,
    pub occupied_probability: f32,
    pub raycast_free_space: u8,
    pub _pad0: u8,
    pub unknown_label: u16,
    pub max_rays_per_update: usize,
    pub max_ray_voxels_per_ray: usize,
    pub max_voxels: usize,
    pub max_query_voxel_checks: usize,
    pub max_query_results: usize,
}

impl Default for LtMapSemOccConfig {
    fn default() -> Self {
        Self {
            voxel_size_m: 0.20,
            max_range_m: 50.0,
            min_z_m: -3.0,
            max_z_m: 5.0,
            hit_log_odds: 0.85,
            miss_log_odds: -0.40,
            min_log_odds: -2.0,
            max_log_odds: 3.5,
            occupied_probability: 0.50,
            raycast_free_space: 1,
            _pad0: 0,
            unknown_label: 0,
            max_rays_per_update: 4000,
            max_ray_voxels_per_ray: 1024,
            max_voxels: 2_000_000,
            max_query_voxel_checks: 1_500_000,
            max_query_results: 200_000,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMapSemOccVoxel {
    pub index_x: i32,
    pub index_y: i32,
    pub index_z: i32,
    pub center_x_m: f32,
    pub center_y_m: f32,
    pub center_z_m: f32,
    pub occupancy_probability: f32,
    pub hit_count: u32,
    pub miss_count: u32,
    pub point_count: u32,
    pub mean_x_m: f32,
    pub mean_y_m: f32,
    pub mean_z_m: f32,
    pub covariance_xx: f32,
    pub covariance_xy: f32,
    pub covariance_xz: f32,
    pub covariance_yy: f32,
    pub covariance_yz: f32,
    pub covariance_zz: f32,
    pub semantic_confidence: f32,
    pub dominant_label: u16,
    pub occupied: u8,
    pub _pad: u8,
}

impl Default for LtMapSemOccVoxel {
    fn default() -> Self {
        Self {
            index_x: 0,
            index_y: 0,
            index_z: 0,
            center_x_m: 0.0,
            center_y_m: 0.0,
            center_z_m: 0.0,
            occupancy_probability: 0.5,
            hit_count: 0,
            miss_count: 0,
            point_count: 0,
            mean_x_m: 0.0,
            mean_y_m: 0.0,
            mean_z_m: 0.0,
            covariance_xx: 0.0,
            covariance_xy: 0.0,
            covariance_xz: 0.0,
            covariance_yy: 0.0,
            covariance_yz: 0.0,
            covariance_zz: 0.0,
            semantic_confidence: 0.0,
            dominant_label: 0,
            occupied: 0,
            _pad: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LtMapSemOccUpdateStats {
    pub input_points: usize,
    pub accepted_points: usize,
    pub hit_voxels: usize,
    pub rays_traced: usize,
    pub truncated_rays: usize,
    pub free_voxel_updates: usize,
    pub pruned_voxels: usize,
    pub total_voxels: usize,
    pub generation_before: u64,
    pub generation_after: u64,
    pub replaced_full_map: u8,
    pub applied: u8,
    pub duplicate_sequence: u8,
    pub stale_sequence: u8,
    pub _pad: [u8; 4],
}

#[derive(Clone, Debug)]
pub struct SemanticMapMetadata {
    pub generation: u64,
    pub voxel_count: usize,
    pub voxel_size_m: f32,
    pub frame_id: String,
    pub taxonomy: String,
    pub taxonomy_version: u32,
}

#[derive(Clone, Debug)]
pub struct SemanticMapChunk {
    pub generation: u64,
    pub offset: usize,
    pub total_voxels: usize,
    pub complete: bool,
    pub voxel_size_m: f32,
    pub frame_id: String,
    pub taxonomy: String,
    pub taxonomy_version: u32,
    pub index_x: Vec<i32>,
    pub index_y: Vec<i32>,
    pub index_z: Vec<i32>,
    pub center_x_m: Vec<f32>,
    pub center_y_m: Vec<f32>,
    pub center_z_m: Vec<f32>,
    pub occupancy_probability: Vec<f32>,
    pub hit_count: Vec<u32>,
    pub miss_count: Vec<u32>,
    pub point_count: Vec<u32>,
    pub mean_x_m: Vec<f32>,
    pub mean_y_m: Vec<f32>,
    pub mean_z_m: Vec<f32>,
    pub covariance_xx: Vec<f32>,
    pub covariance_xy: Vec<f32>,
    pub covariance_xz: Vec<f32>,
    pub covariance_yy: Vec<f32>,
    pub covariance_yz: Vec<f32>,
    pub covariance_zz: Vec<f32>,
    pub dominant_label: Vec<u16>,
    pub semantic_confidence: Vec<f32>,
}

impl SemanticMapChunk {
    pub fn len(&self) -> usize {
        self.center_x_m.len()
    }

    pub fn is_empty(&self) -> bool {
        self.center_x_m.is_empty()
    }
}

pub struct SemanticObservationInput<'a> {
    pub cloud: &'a CloudSlice<'a>,
    pub cloud_frame_id: &'a str,
    pub cloud_stamp_ns: i64,
    pub sensor_origin_x_m: f64,
    pub sensor_origin_y_m: f64,
    pub sensor_origin_z_m: f64,
    pub full_map: bool,
    pub labels: &'a [u16],
    pub label_stamp_ns: i64,
    pub label_frame_id: &'a str,
    pub taxonomy: &'a str,
    pub taxonomy_version: u32,
    pub sequence: u64,
    pub expected_generation: u64,
}

pub struct SemanticChunkInput<'a> {
    pub generation: u64,
    pub offset: usize,
    pub total_voxels: usize,
    pub complete: bool,
    pub voxel_size_m: f32,
    pub frame_id: &'a str,
    pub taxonomy: &'a str,
    pub taxonomy_version: u32,
    pub index_x: &'a [i32],
    pub index_y: &'a [i32],
    pub index_z: &'a [i32],
    pub center_x_m: &'a [f32],
    pub center_y_m: &'a [f32],
    pub center_z_m: &'a [f32],
    pub occupancy_probability: &'a [f32],
    pub hit_count: &'a [u32],
    pub miss_count: &'a [u32],
    pub point_count: &'a [u32],
    pub mean_x_m: &'a [f32],
    pub mean_y_m: &'a [f32],
    pub mean_z_m: &'a [f32],
    pub covariance_xx: &'a [f32],
    pub covariance_xy: &'a [f32],
    pub covariance_xz: &'a [f32],
    pub covariance_yy: &'a [f32],
    pub covariance_yz: &'a [f32],
    pub covariance_zz: &'a [f32],
    pub dominant_label: &'a [u16],
    pub semantic_confidence: &'a [f32],
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SemOccWriteError {
    GenerationMismatch { expected: u64, actual: u64 },
    Map(MapError),
}

impl From<MapError> for SemOccWriteError {
    fn from(err: MapError) -> Self {
        Self::Map(err)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
struct VoxelKey {
    x: i32,
    y: i32,
    z: i32,
}

#[derive(Clone, Copy, Debug)]
struct ObservedPoint {
    x_m: f32,
    y_m: f32,
    z_m: f32,
    label: u16,
    key: VoxelKey,
}

#[derive(Clone, Copy, Debug, Default)]
struct SemanticBin {
    label: u16,
    count: u32,
}

#[derive(Clone, Copy, Debug, Default)]
struct VoxelCell {
    log_odds: f32,
    hit_count: u32,
    miss_count: u32,
    point_count: u32,
    mean: [f32; 3],
    m2: [f32; 6],
    semantic_bins: [SemanticBin; SEMANTIC_BIN_COUNT],
    semantic_observations: u32,
    last_update_sequence: u64,
}

pub struct PreparedUpdate<'a> {
    incoming_frame: &'a str,
    has_labels: bool,
    taxonomy: &'a str,
    taxonomy_version: u32,
    full_map: bool,
    sequence: u64,
    expected_generation: u64,
    input_points: usize,
    origin_f32: [f32; 3],
    origin_key: Option<VoxelKey>,
    points: Vec<ObservedPoint>,
}

pub struct PreparedReplace<'a> {
    generation: u64,
    frame_id: &'a str,
    taxonomy: &'a str,
    taxonomy_version: u32,
    staged: FastHashMap<VoxelKey, VoxelCell>,
}

pub struct QueryRadiusParams {
    center_x_m: f32,
    center_y_m: f32,
    center_z_m: f32,
    radius_sq: f32,
    min_key: VoxelKey,
    max_key: VoxelKey,
    min_occupancy_probability: f32,
    safe_min_log_odds: f32,
}

pub struct ChunkHeader {
    generation: u64,
    voxel_size_m: f32,
    frame_id: String,
    taxonomy: String,
    taxonomy_version: u32,
}

pub struct SemanticOccupancyLayer {
    config: LtMapSemOccConfig,
    occupied_log_odds_low: f32,
    occupied_log_odds_high: f32,
    voxels: FastHashMap<VoxelKey, VoxelCell>,
    last_stats: LtMapSemOccUpdateStats,
    frame_id: String,
    taxonomy: String,
    taxonomy_version: u32,
    update_sequence: u64,
    last_observation_sequence: u64,
    generation: u64,
}

#[inline]
fn probability_from_log_odds(log_odds: f32) -> f32 {
    1.0_f32 / (1.0_f32 + (-log_odds).exp())
}

// Conservative lower bound guaranteeing probability_from_log_odds(L) < min_probability
// for all L < bound, avoiding exp() calls on voxels clearly below threshold.
#[inline]
fn safe_min_log_odds_lower_bound(min_probability: f32) -> f32 {
    if min_probability <= 0.0 {
        return f32::NEG_INFINITY;
    }
    if min_probability >= 1.0 {
        return 15.0;
    }
    let p = min_probability as f64;
    let threshold = (p / (1.0 - p)).ln() as f32;
    let margin = 1e-4_f32 * threshold.abs().max(1.0);
    threshold - margin
}

#[inline]
fn quantize_coord(value: f32, voxel_size_m: f32) -> MapResult<i32> {
    let scaled = ((value as f64) / (voxel_size_m as f64)).floor();
    let min_index = i32::MIN as f64;
    let max_index = i32::MAX as f64;
    if !scaled.is_finite() || scaled < min_index || scaled > max_index {
        return Err(MapError::out_of_range(
            "semantic occupancy coordinate exceeds voxel index range",
        ));
    }
    Ok(scaled as i32)
}

#[inline]
fn to_key(x_m: f32, y_m: f32, z_m: f32, voxel_size_m: f32) -> MapResult<VoxelKey> {
    Ok(VoxelKey {
        x: quantize_coord(x_m, voxel_size_m)?,
        y: quantize_coord(y_m, voxel_size_m)?,
        z: quantize_coord(z_m, voxel_size_m)?,
    })
}

#[inline]
fn index_distance(lhs: i32, rhs: i32) -> usize {
    (lhs as i64 - rhs as i64).unsigned_abs() as usize
}

#[inline]
fn reset_geometry(cell: &mut VoxelCell) {
    cell.point_count = 0;
    cell.mean = [0.0; 3];
    cell.m2 = [0.0; 6];
    cell.semantic_bins = [SemanticBin::default(); SEMANTIC_BIN_COUNT];
    cell.semantic_observations = 0;
}

#[inline]
fn update_geometry(cell: &mut VoxelCell, point: &ObservedPoint) {
    cell.point_count = cell.point_count.wrapping_add(1);
    let count = cell.point_count as f32;
    let dx = point.x_m - cell.mean[0];
    let dy = point.y_m - cell.mean[1];
    let dz = point.z_m - cell.mean[2];
    cell.mean[0] += dx / count;
    cell.mean[1] += dy / count;
    cell.mean[2] += dz / count;
    let dx2 = point.x_m - cell.mean[0];
    let dy2 = point.y_m - cell.mean[1];
    let dz2 = point.z_m - cell.mean[2];
    cell.m2[0] += dx * dx2;
    cell.m2[1] += dx * dy2;
    cell.m2[2] += dx * dz2;
    cell.m2[3] += dy * dy2;
    cell.m2[4] += dy * dz2;
    cell.m2[5] += dz * dz2;
}

#[inline]
fn update_semantic(cell: &mut VoxelCell, label: u16, unknown_label: u16) {
    if label == unknown_label {
        return;
    }
    cell.semantic_observations = cell.semantic_observations.wrapping_add(1);
    for bin in &mut cell.semantic_bins {
        if bin.count > 0 && bin.label == label {
            bin.count = bin.count.wrapping_add(1);
            return;
        }
    }
    for bin in &mut cell.semantic_bins {
        if bin.count == 0 {
            bin.label = label;
            bin.count = 1;
            return;
        }
    }
    for bin in &mut cell.semantic_bins {
        bin.count -= 1;
        if bin.count == 0 {
            bin.label = unknown_label;
        }
    }
}

struct AxisState {
    step: i32,
    t_max: f64,
    t_delta: f64,
}

#[inline]
fn init_axis(origin: f64, delta: f64, index: i32, voxel_size: f64) -> AxisState {
    if delta > 0.0 {
        let boundary = (index as f64 + 1.0) * voxel_size;
        AxisState {
            step: 1,
            t_max: (boundary - origin) / delta,
            t_delta: voxel_size / delta,
        }
    } else if delta < 0.0 {
        let boundary = (index as f64) * voxel_size;
        AxisState {
            step: -1,
            t_max: (boundary - origin) / delta,
            t_delta: -voxel_size / delta,
        }
    } else {
        AxisState {
            step: 0,
            t_max: f64::INFINITY,
            t_delta: f64::INFINITY,
        }
    }
}

fn trace_free_voxels<F: FnMut(VoxelKey)>(
    origin_x_m: f32,
    origin_y_m: f32,
    origin_z_m: f32,
    origin_key: VoxelKey,
    endpoint: &ObservedPoint,
    voxel_size_m: f32,
    max_voxels: usize,
    mut visit: F,
) {
    let mut current = origin_key;
    let target = endpoint.key;
    if current == target {
        return;
    }

    let voxel_size = voxel_size_m as f64;
    let ox = origin_x_m as f64;
    let oy = origin_y_m as f64;
    let oz = origin_z_m as f64;
    let dx = (endpoint.x_m as f64) - ox;
    let dy = (endpoint.y_m as f64) - oy;
    let dz = (endpoint.z_m as f64) - oz;

    let mut x = init_axis(ox, dx, current.x, voxel_size);
    let mut y = init_axis(oy, dy, current.y, voxel_size);
    let mut z = init_axis(oz, dz, current.z, voxel_size);

    let required_steps = index_distance(target.x, current.x)
        .saturating_add(index_distance(target.y, current.y))
        .saturating_add(index_distance(target.z, current.z))
        .saturating_add(3);
    let max_steps = required_steps.min(max_voxels);

    for _ in 0..max_steps {
        if current == target {
            break;
        }
        visit(current);
        // An axis already at the target voxel must not step past a boundary endpoint.
        if current.x == target.x {
            x.t_max = f64::INFINITY;
        }
        if current.y == target.y {
            y.t_max = f64::INFINITY;
        }
        if current.z == target.z {
            z.t_max = f64::INFINITY;
        }
        let next_t = x.t_max.min(y.t_max).min(z.t_max);
        if !next_t.is_finite() || next_t >= 1.0 {
            break;
        }
        // Edge/corner contact alone is not evidence that a neighboring voxel is free.
        let tolerance = 4.0 * f64::EPSILON * next_t.abs().max(1.0);
        if x.t_max - next_t <= tolerance {
            match current.x.checked_add(x.step) {
                Some(nx) => current.x = nx,
                None => break,
            }
            x.t_max += x.t_delta;
        }
        if y.t_max - next_t <= tolerance {
            match current.y.checked_add(y.step) {
                Some(ny) => current.y = ny,
                None => break,
            }
            y.t_max += y.t_delta;
        }
        if z.t_max - next_t <= tolerance {
            match current.z.checked_add(z.step) {
                Some(nz) => current.z = nz,
                None => break,
            }
            z.t_max += z.t_delta;
        }
    }
}

fn build_chunk_from_voxels(
    header: ChunkHeader,
    offset: usize,
    total_voxels: usize,
    complete: bool,
    voxels: &[LtMapSemOccVoxel],
) -> SemanticMapChunk {
    let n = voxels.len();
    let mut index_x = Vec::with_capacity(n);
    let mut index_y = Vec::with_capacity(n);
    let mut index_z = Vec::with_capacity(n);
    let mut center_x_m = Vec::with_capacity(n);
    let mut center_y_m = Vec::with_capacity(n);
    let mut center_z_m = Vec::with_capacity(n);
    let mut occupancy_probability = Vec::with_capacity(n);
    let mut hit_count = Vec::with_capacity(n);
    let mut miss_count = Vec::with_capacity(n);
    let mut point_count = Vec::with_capacity(n);
    let mut mean_x_m = Vec::with_capacity(n);
    let mut mean_y_m = Vec::with_capacity(n);
    let mut mean_z_m = Vec::with_capacity(n);
    let mut covariance_xx = Vec::with_capacity(n);
    let mut covariance_xy = Vec::with_capacity(n);
    let mut covariance_xz = Vec::with_capacity(n);
    let mut covariance_yy = Vec::with_capacity(n);
    let mut covariance_yz = Vec::with_capacity(n);
    let mut covariance_zz = Vec::with_capacity(n);
    let mut dominant_label = Vec::with_capacity(n);
    let mut semantic_confidence = Vec::with_capacity(n);

    for v in voxels {
        index_x.push(v.index_x);
        index_y.push(v.index_y);
        index_z.push(v.index_z);
        center_x_m.push(v.center_x_m);
        center_y_m.push(v.center_y_m);
        center_z_m.push(v.center_z_m);
        occupancy_probability.push(v.occupancy_probability);
        hit_count.push(v.hit_count);
        miss_count.push(v.miss_count);
        point_count.push(v.point_count);
        mean_x_m.push(v.mean_x_m);
        mean_y_m.push(v.mean_y_m);
        mean_z_m.push(v.mean_z_m);
        covariance_xx.push(v.covariance_xx);
        covariance_xy.push(v.covariance_xy);
        covariance_xz.push(v.covariance_xz);
        covariance_yy.push(v.covariance_yy);
        covariance_yz.push(v.covariance_yz);
        covariance_zz.push(v.covariance_zz);
        dominant_label.push(v.dominant_label);
        semantic_confidence.push(v.semantic_confidence);
    }

    SemanticMapChunk {
        generation: header.generation,
        offset,
        total_voxels,
        complete,
        voxel_size_m: header.voxel_size_m,
        frame_id: header.frame_id,
        taxonomy: header.taxonomy,
        taxonomy_version: header.taxonomy_version,
        index_x,
        index_y,
        index_z,
        center_x_m,
        center_y_m,
        center_z_m,
        occupancy_probability,
        hit_count,
        miss_count,
        point_count,
        mean_x_m,
        mean_y_m,
        mean_z_m,
        covariance_xx,
        covariance_xy,
        covariance_xz,
        covariance_yy,
        covariance_yz,
        covariance_zz,
        dominant_label,
        semantic_confidence,
    }
}

impl SemanticOccupancyLayer {
    pub fn validate_config(config: &LtMapSemOccConfig) -> MapResult<()> {
        if !(config.voxel_size_m > 0.0) || !config.voxel_size_m.is_finite() {
            return Err(MapError::invalid_arg(
                "SemanticOccupancyConfig.voxel_size_m must be finite and > 0",
            ));
        }
        if config.max_range_m < 0.0 || !config.max_range_m.is_finite() {
            return Err(MapError::invalid_arg(
                "SemanticOccupancyConfig.max_range_m must be finite and >= 0",
            ));
        }
        if !config.min_z_m.is_finite()
            || !config.max_z_m.is_finite()
            || config.min_z_m > config.max_z_m
        {
            return Err(MapError::invalid_arg(
                "SemanticOccupancyConfig z range is invalid",
            ));
        }
        if !(config.hit_log_odds > 0.0)
            || !(config.miss_log_odds < 0.0)
            || !config.hit_log_odds.is_finite()
            || !config.miss_log_odds.is_finite()
        {
            return Err(MapError::invalid_arg(
                "SemanticOccupancyConfig hit/miss log odds are invalid",
            ));
        }
        if !config.min_log_odds.is_finite()
            || !config.max_log_odds.is_finite()
            || !(config.min_log_odds < 0.0)
            || !(config.max_log_odds > 0.0)
            || config.min_log_odds >= config.max_log_odds
        {
            return Err(MapError::invalid_arg(
                "SemanticOccupancyConfig log odds bounds are invalid",
            ));
        }
        if !(config.occupied_probability > 0.0 && config.occupied_probability < 1.0)
            || !config.occupied_probability.is_finite()
        {
            return Err(MapError::invalid_arg(
                "SemanticOccupancyConfig.occupied_probability must be in (0, 1)",
            ));
        }
        if config.max_rays_per_update == 0
            || config.max_ray_voxels_per_ray == 0
            || config.max_voxels == 0
            || config.max_query_voxel_checks == 0
            || config.max_query_results == 0
        {
            return Err(MapError::invalid_arg(
                "SemanticOccupancyConfig limits must be positive",
            ));
        }
        Ok(())
    }

    pub fn new(config: LtMapSemOccConfig) -> MapResult<Self> {
        Self::validate_config(&config)?;
        let p = config.occupied_probability as f64;
        let threshold = (p / (1.0 - p)).ln() as f32;
        let margin = 1e-4_f32 * threshold.abs().max(1.0);
        Ok(Self {
            config,
            occupied_log_odds_low: threshold - margin,
            occupied_log_odds_high: threshold + margin,
            voxels: fast_map_with_capacity(0),
            last_stats: LtMapSemOccUpdateStats::default(),
            frame_id: String::new(),
            taxonomy: String::new(),
            taxonomy_version: 0,
            update_sequence: 0,
            last_observation_sequence: 0,
            generation: 0,
        })
    }

    pub fn config(&self) -> LtMapSemOccConfig {
        self.config
    }

    #[inline]
    fn is_occupied(&self, log_odds: f32) -> bool {
        if log_odds > self.occupied_log_odds_high {
            return true;
        }
        if log_odds < self.occupied_log_odds_low {
            return false;
        }
        probability_from_log_odds(log_odds) > self.config.occupied_probability
    }

    fn export_voxel(&self, key: VoxelKey, cell: &VoxelCell) -> LtMapSemOccVoxel {
        let vs = self.config.voxel_size_m;
        let occupancy_probability = probability_from_log_odds(cell.log_odds);
        let mut out = LtMapSemOccVoxel {
            index_x: key.x,
            index_y: key.y,
            index_z: key.z,
            center_x_m: (key.x as f32 + 0.5) * vs,
            center_y_m: (key.y as f32 + 0.5) * vs,
            center_z_m: (key.z as f32 + 0.5) * vs,
            occupancy_probability,
            hit_count: cell.hit_count,
            miss_count: cell.miss_count,
            point_count: cell.point_count,
            mean_x_m: cell.mean[0],
            mean_y_m: cell.mean[1],
            mean_z_m: cell.mean[2],
            occupied: u8::from(occupancy_probability > self.config.occupied_probability),
            ..Default::default()
        };
        if cell.point_count > 1 {
            let denom = (cell.point_count - 1) as f32;
            out.covariance_xx = cell.m2[0] / denom;
            out.covariance_xy = cell.m2[1] / denom;
            out.covariance_xz = cell.m2[2] / denom;
            out.covariance_yy = cell.m2[3] / denom;
            out.covariance_yz = cell.m2[4] / denom;
            out.covariance_zz = cell.m2[5] / denom;
        }
        let mut dominant: Option<SemanticBin> = None;
        for &bin in &cell.semantic_bins {
            if bin.count > 0 && dominant.map_or(true, |d| bin.count > d.count) {
                dominant = Some(bin);
            }
        }
        if let Some(dom) = dominant {
            if cell.semantic_observations > 0 {
                out.dominant_label = dom.label;
                out.semantic_confidence =
                    (dom.count as f32) / (cell.semantic_observations as f32);
            }
        }
        out
    }

    fn enforce_limit(&mut self) -> usize {
        if self.voxels.len() <= self.config.max_voxels {
            return 0;
        }
        struct EvictionEntry {
            key: VoxelKey,
            last_update_sequence: u64,
            strength: f32,
            occupied: bool,
        }
        let mut entries = Vec::with_capacity(self.voxels.len());
        for (&key, cell) in &self.voxels {
            entries.push(EvictionEntry {
                key,
                last_update_sequence: cell.last_update_sequence,
                strength: cell.log_odds.abs(),
                occupied: self.is_occupied(cell.log_odds),
            });
        }
        let keep = self.config.max_voxels;
        // Strict total order over unique voxel keys makes partition identical to full sort.
        entries.select_nth_unstable_by(keep, |lhs, rhs| {
            rhs.occupied
                .cmp(&lhs.occupied)
                .then_with(|| rhs.last_update_sequence.cmp(&lhs.last_update_sequence))
                .then_with(|| rhs.strength.total_cmp(&lhs.strength))
                .then_with(|| lhs.key.x.cmp(&rhs.key.x))
                .then_with(|| lhs.key.y.cmp(&rhs.key.y))
                .then_with(|| lhs.key.z.cmp(&rhs.key.z))
        });
        let remove_count = entries.len() - keep;
        for entry in &entries[keep..] {
            self.voxels.remove(&entry.key);
        }
        remove_count
    }

    pub fn reset(&mut self) -> MapResult<()> {
        if self.generation == u64::MAX {
            return Err(MapError::overflow("semantic map generation exhausted"));
        }
        self.voxels.clear();
        self.last_stats = LtMapSemOccUpdateStats::default();
        self.frame_id.clear();
        self.taxonomy.clear();
        self.taxonomy_version = 0;
        self.last_observation_sequence = 0;
        self.update_sequence = 0;
        let before = self.generation;
        self.generation = before + 1;
        self.last_stats.generation_before = before;
        self.last_stats.generation_after = self.generation;
        self.last_stats.applied = 1;
        Ok(())
    }

    pub fn prepare_update<'a>(
        config: &LtMapSemOccConfig,
        obs: &SemanticObservationInput<'a>,
    ) -> MapResult<PreparedUpdate<'a>> {
        let incoming_frame = if obs.cloud_frame_id.is_empty() {
            "map"
        } else {
            obs.cloud_frame_id
        };
        let has_labels = !obs.labels.is_empty();
        if has_labels && obs.labels.len() != obs.cloud.point_count {
            return Err(MapError::invalid_arg(
                "semantic label count must equal point count or be empty",
            ));
        }
        if has_labels
            && (obs.label_stamp_ns != obs.cloud_stamp_ns
                || obs.label_frame_id != incoming_frame
                || obs.taxonomy.is_empty()
                || obs.taxonomy_version == 0)
        {
            return Err(MapError::invalid_arg(
                "semantic labels require matching stamp/frame and a versioned taxonomy",
            ));
        }

        let max_range_sq = config.max_range_m * config.max_range_m;
        let check_range = config.max_range_m > 0.0 && !obs.full_map;
        let raycast_enabled = config.raycast_free_space != 0;
        let needs_sensor_origin = check_range || (raycast_enabled && !obs.full_map);
        let ox_f32 = obs.sensor_origin_x_m as f32;
        let oy_f32 = obs.sensor_origin_y_m as f32;
        let oz_f32 = obs.sensor_origin_z_m as f32;
        if needs_sensor_origin
            && (!ox_f32.is_finite() || !oy_f32.is_finite() || !oz_f32.is_finite())
        {
            return Err(MapError::invalid_arg(
                "semantic occupancy sensor origin must be finite",
            ));
        }

        let mut points = Vec::with_capacity(obs.cloud.point_count);
        for i in 0..obs.cloud.point_count {
            let Some((x_m, y_m, z_m)) = obs.cloud.read_f32(i) else {
                continue;
            };
            if !x_m.is_finite() || !y_m.is_finite() || !z_m.is_finite() {
                continue;
            }
            if z_m < config.min_z_m || z_m > config.max_z_m {
                continue;
            }
            if check_range {
                let dx = (x_m as f64 - obs.sensor_origin_x_m) as f32;
                let dy = (y_m as f64 - obs.sensor_origin_y_m) as f32;
                let dz = (z_m as f64 - obs.sensor_origin_z_m) as f32;
                if dx * dx + dy * dy + dz * dz > max_range_sq {
                    continue;
                }
            }
            let label = if has_labels {
                obs.labels[i]
            } else {
                config.unknown_label
            };
            let key = to_key(x_m, y_m, z_m, config.voxel_size_m)?;
            points.push(ObservedPoint {
                x_m,
                y_m,
                z_m,
                label,
                key,
            });
        }

        let do_raycast = raycast_enabled && !obs.full_map && !points.is_empty();
        let origin_key = if do_raycast {
            Some(to_key(ox_f32, oy_f32, oz_f32, config.voxel_size_m)?)
        } else {
            None
        };

        Ok(PreparedUpdate {
            incoming_frame,
            has_labels,
            taxonomy: obs.taxonomy,
            taxonomy_version: obs.taxonomy_version,
            full_map: obs.full_map,
            sequence: obs.sequence,
            expected_generation: obs.expected_generation,
            input_points: obs.cloud.point_count,
            origin_f32: [ox_f32, oy_f32, oz_f32],
            origin_key,
            points,
        })
    }

    pub fn apply_prepared_update(
        &mut self,
        prepared: PreparedUpdate<'_>,
    ) -> Result<LtMapSemOccUpdateStats, SemOccWriteError> {
        let mut stats = LtMapSemOccUpdateStats {
            input_points: prepared.input_points,
            accepted_points: prepared.points.len(),
            replaced_full_map: u8::from(prepared.full_map),
            generation_before: self.generation,
            generation_after: self.generation,
            ..Default::default()
        };

        if prepared.expected_generation != K_ANY_SEMANTIC_MAP_GENERATION
            && prepared.expected_generation != self.generation
        {
            return Err(SemOccWriteError::GenerationMismatch {
                expected: prepared.expected_generation,
                actual: self.generation,
            });
        }
        if prepared.sequence != 0
            && self.last_observation_sequence != 0
            && prepared.sequence <= self.last_observation_sequence
        {
            stats.duplicate_sequence = u8::from(prepared.sequence == self.last_observation_sequence);
            stats.stale_sequence = u8::from(prepared.sequence < self.last_observation_sequence);
            stats.total_voxels = self.voxels.len();
            self.last_stats = stats;
            return Ok(stats);
        }
        if self.generation == u64::MAX {
            return Err(MapError::overflow("semantic map generation exhausted").into());
        }
        if !prepared.full_map
            && !self.frame_id.is_empty()
            && self.frame_id != prepared.incoming_frame
        {
            return Err(MapError::invalid_arg(format!(
                "semantic occupancy frame mismatch: expected {}, got {}",
                self.frame_id, prepared.incoming_frame
            ))
            .into());
        }
        if !prepared.full_map
            && prepared.has_labels
            && !self.taxonomy.is_empty()
            && (self.taxonomy != prepared.taxonomy
                || self.taxonomy_version != prepared.taxonomy_version)
        {
            return Err(MapError::invalid_arg(
                "semantic occupancy taxonomy changed during incremental update",
            )
            .into());
        }

        if prepared.full_map {
            self.voxels.clear();
            self.frame_id.clear();
            self.taxonomy.clear();
            self.taxonomy_version = 0;
        }
        if self.frame_id != prepared.incoming_frame {
            self.frame_id.clear();
            self.frame_id.push_str(prepared.incoming_frame);
        }
        if prepared.has_labels && self.taxonomy.is_empty() {
            self.taxonomy.push_str(prepared.taxonomy);
            self.taxonomy_version = prepared.taxonomy_version;
        }

        self.update_sequence = self.update_sequence.wrapping_add(1);
        let sequence = self.update_sequence;

        if self.voxels.is_empty() && !prepared.points.is_empty() {
            self.voxels
                .reserve(prepared.points.len().min(self.config.max_voxels));
        }

        // Apply hits first so current-frame hit cells carry `sequence` and are skipped
        // by free-space raycasting without per-frame hash sets.
        let hit_log_odds = self.config.hit_log_odds;
        let max_log_odds = self.config.max_log_odds;
        let unknown_label = self.config.unknown_label;
        for point in &prepared.points {
            let cell = self.voxels.entry(point.key).or_default();
            if cell.last_update_sequence != sequence {
                cell.last_update_sequence = sequence;
                cell.log_odds = (cell.log_odds + hit_log_odds).min(max_log_odds);
                cell.hit_count = cell.hit_count.wrapping_add(1);
                stats.hit_voxels += 1;
            }
            update_geometry(cell, point);
            update_semantic(cell, point.label, unknown_label);
        }

        if let Some(origin_key) = prepared.origin_key {
            let max_rays = self.config.max_rays_per_update;
            let stride = 1usize.max(
                prepared
                    .points
                    .len()
                    .saturating_add(max_rays - 1)
                    / max_rays,
            );
            let max_ray_voxels = self.config.max_ray_voxels_per_ray;
            let max_voxels = self.config.max_voxels;
            let miss_log_odds = self.config.miss_log_odds;
            let min_log_odds = self.config.min_log_odds;
            let voxel_size_m = self.config.voxel_size_m;
            let [ox, oy, oz] = prepared.origin_f32;
            let mut free_updates = 0usize;
            let mut i = 0usize;
            while i < prepared.points.len() {
                let pt = &prepared.points[i];
                stats.rays_traced += 1;
                let required_steps = index_distance(pt.key.x, origin_key.x)
                    .saturating_add(index_distance(pt.key.y, origin_key.y))
                    .saturating_add(index_distance(pt.key.z, origin_key.z))
                    .saturating_add(3);
                if required_steps > max_ray_voxels {
                    stats.truncated_rays += 1;
                }
                if free_updates < max_voxels {
                    trace_free_voxels(
                        ox,
                        oy,
                        oz,
                        origin_key,
                        pt,
                        voxel_size_m,
                        max_ray_voxels,
                        |key| {
                            if free_updates >= max_voxels {
                                return;
                            }
                            match self.voxels.entry(key) {
                                Entry::Occupied(mut occ) => {
                                    let cell = occ.get_mut();
                                    if cell.last_update_sequence == sequence {
                                        return;
                                    }
                                    let prev_log_odds = cell.log_odds;
                                    cell.log_odds = (cell.log_odds + miss_log_odds).max(min_log_odds);
                                    cell.miss_count = cell.miss_count.wrapping_add(1);
                                    cell.last_update_sequence = sequence;
                                    if prev_log_odds > 0.0 && cell.log_odds <= 0.0 {
                                        reset_geometry(cell);
                                    }
                                    free_updates += 1;
                                }
                                Entry::Vacant(vac) => {
                                    let cell = VoxelCell {
                                        log_odds: miss_log_odds.max(min_log_odds),
                                        miss_count: 1,
                                        last_update_sequence: sequence,
                                        ..Default::default()
                                    };
                                    vac.insert(cell);
                                    free_updates += 1;
                                }
                            }
                        },
                    );
                }
                i += stride;
            }
            stats.free_voxel_updates = free_updates;
        }

        stats.pruned_voxels = self.enforce_limit();
        stats.total_voxels = self.voxels.len();
        if prepared.sequence != 0 {
            self.last_observation_sequence = prepared.sequence;
        }
        self.generation += 1;
        stats.applied = 1;
        stats.generation_after = self.generation;
        self.last_stats = stats;
        Ok(stats)
    }

    pub fn update(
        &mut self,
        obs: &SemanticObservationInput<'_>,
    ) -> Result<LtMapSemOccUpdateStats, SemOccWriteError> {
        let prepared = Self::prepare_update(&self.config, obs)?;
        self.apply_prepared_update(prepared)
    }

    pub fn prepare_replace<'a>(
        config: &LtMapSemOccConfig,
        chunk: &SemanticChunkInput<'a>,
    ) -> MapResult<PreparedReplace<'a>> {
        let count = chunk.center_x_m.len();
        if !chunk.complete
            || chunk.offset != 0
            || chunk.total_voxels != count
            || chunk.generation == 0
            || chunk.frame_id.is_empty()
            || !(chunk.voxel_size_m > 0.0)
            || !chunk.voxel_size_m.is_finite()
        {
            return Err(MapError::invalid_arg(
                "semantic map replacement chunk is incomplete or invalid",
            ));
        }
        if (chunk.voxel_size_m - config.voxel_size_m).abs() > 1e-6_f32 {
            return Err(MapError::invalid_arg(
                "semantic map replacement voxel size does not match core config",
            ));
        }
        if chunk.taxonomy.is_empty() != (chunk.taxonomy_version == 0) {
            return Err(MapError::invalid_arg(
                "semantic map replacement taxonomy is inconsistent",
            ));
        }
        let lengths_match = chunk.index_x.len() == count
            && chunk.index_y.len() == count
            && chunk.index_z.len() == count
            && chunk.center_y_m.len() == count
            && chunk.center_z_m.len() == count
            && chunk.occupancy_probability.len() == count
            && chunk.hit_count.len() == count
            && chunk.miss_count.len() == count
            && chunk.point_count.len() == count
            && chunk.mean_x_m.len() == count
            && chunk.mean_y_m.len() == count
            && chunk.mean_z_m.len() == count
            && chunk.covariance_xx.len() == count
            && chunk.covariance_xy.len() == count
            && chunk.covariance_xz.len() == count
            && chunk.covariance_yy.len() == count
            && chunk.covariance_yz.len() == count
            && chunk.covariance_zz.len() == count
            && chunk.dominant_label.len() == count
            && chunk.semantic_confidence.len() == count;
        if !lengths_match {
            return Err(MapError::invalid_arg(
                "semantic map replacement field length mismatch",
            ));
        }

        let mut staged = fast_map_with_capacity(count);
        for i in 0..count {
            let probability = chunk.occupancy_probability[i];
            let confidence = chunk.semantic_confidence[i];
            let mx = chunk.mean_x_m[i];
            let my = chunk.mean_y_m[i];
            let mz = chunk.mean_z_m[i];
            let cxx = chunk.covariance_xx[i];
            let cxy = chunk.covariance_xy[i];
            let cxz = chunk.covariance_xz[i];
            let cyy = chunk.covariance_yy[i];
            let cyz = chunk.covariance_yz[i];
            let czz = chunk.covariance_zz[i];
            if !probability.is_finite()
                || probability <= 0.0
                || probability >= 1.0
                || !confidence.is_finite()
                || !(0.0..=1.0).contains(&confidence)
                || !mx.is_finite()
                || !my.is_finite()
                || !mz.is_finite()
                || !cxx.is_finite()
                || !cxy.is_finite()
                || !cxz.is_finite()
                || !cyy.is_finite()
                || !cyz.is_finite()
                || !czz.is_finite()
                || cxx < 0.0
                || cyy < 0.0
                || czz < 0.0
            {
                return Err(MapError::invalid_arg(
                    "semantic map replacement contains invalid voxel values",
                ));
            }
            let dom_label = chunk.dominant_label[i];
            if dom_label != config.unknown_label && chunk.taxonomy.is_empty() {
                return Err(MapError::invalid_arg(
                    "semantic map labels require a versioned taxonomy",
                ));
            }
            let point_count = chunk.point_count[i];
            let cov_scale = if point_count > 1 {
                (point_count - 1) as f32
            } else {
                0.0
            };
            let mut cell = VoxelCell {
                log_odds: (probability / (1.0_f32 - probability))
                    .ln()
                    .clamp(config.min_log_odds, config.max_log_odds),
                hit_count: chunk.hit_count[i],
                miss_count: chunk.miss_count[i],
                point_count,
                mean: [mx, my, mz],
                m2: [
                    cxx * cov_scale,
                    cxy * cov_scale,
                    cxz * cov_scale,
                    cyy * cov_scale,
                    cyz * cov_scale,
                    czz * cov_scale,
                ],
                semantic_bins: [SemanticBin::default(); SEMANTIC_BIN_COUNT],
                semantic_observations: 0,
                last_update_sequence: 0,
            };
            if dom_label != config.unknown_label && confidence > 0.0 {
                let obs_count = 1u32.max(point_count);
                cell.semantic_observations = obs_count;
                cell.semantic_bins[0] = SemanticBin {
                    label: dom_label,
                    count: 1u32.max((confidence * (obs_count as f32)).round() as u32),
                };
            }
            let key = VoxelKey {
                x: chunk.index_x[i],
                y: chunk.index_y[i],
                z: chunk.index_z[i],
            };
            if staged.insert(key, cell).is_some() {
                return Err(MapError::invalid_arg(
                    "semantic map replacement contains duplicate voxel keys",
                ));
            }
        }

        Ok(PreparedReplace {
            generation: chunk.generation,
            frame_id: chunk.frame_id,
            taxonomy: chunk.taxonomy,
            taxonomy_version: chunk.taxonomy_version,
            staged,
        })
    }

    pub fn apply_prepared_replace(
        &mut self,
        prepared: PreparedReplace<'_>,
        expected_generation: u64,
    ) -> Result<LtMapSemOccUpdateStats, SemOccWriteError> {
        if expected_generation != K_ANY_SEMANTIC_MAP_GENERATION
            && expected_generation != self.generation
        {
            return Err(SemOccWriteError::GenerationMismatch {
                expected: expected_generation,
                actual: self.generation,
            });
        }
        if self.generation == u64::MAX {
            return Err(MapError::overflow("semantic map generation exhausted").into());
        }
        let before = self.generation;
        self.voxels = prepared.staged;
        self.frame_id.clear();
        self.frame_id.push_str(prepared.frame_id);
        self.taxonomy.clear();
        self.taxonomy.push_str(prepared.taxonomy);
        self.taxonomy_version = prepared.taxonomy_version;
        self.last_observation_sequence = 0;
        self.update_sequence = 0;
        self.generation = prepared.generation.max(before + 1);
        let stats = LtMapSemOccUpdateStats {
            generation_before: before,
            generation_after: self.generation,
            total_voxels: self.voxels.len(),
            replaced_full_map: 1,
            applied: 1,
            ..Default::default()
        };
        self.last_stats = stats;
        Ok(stats)
    }

    pub fn replace(
        &mut self,
        chunk: &SemanticChunkInput<'_>,
        expected_generation: u64,
    ) -> Result<LtMapSemOccUpdateStats, SemOccWriteError> {
        let prepared = Self::prepare_replace(&self.config, chunk)?;
        self.apply_prepared_replace(prepared, expected_generation)
    }

    pub fn lookup(&self, x_m: f32, y_m: f32, z_m: f32) -> MapResult<Option<LtMapSemOccVoxel>> {
        if !x_m.is_finite() || !y_m.is_finite() || !z_m.is_finite() {
            return Ok(None);
        }
        let key = to_key(x_m, y_m, z_m, self.config.voxel_size_m)?;
        Ok(self.voxels.get(&key).map(|cell| self.export_voxel(key, cell)))
    }

    pub fn prepare_query_radius(
        config: &LtMapSemOccConfig,
        center_x_m: f32,
        center_y_m: f32,
        center_z_m: f32,
        radius_m: f32,
        min_occupancy_probability: f32,
    ) -> MapResult<QueryRadiusParams> {
        if !center_x_m.is_finite()
            || !center_y_m.is_finite()
            || !center_z_m.is_finite()
            || !radius_m.is_finite()
            || radius_m < 0.0
            || !min_occupancy_probability.is_finite()
            || !(0.0..=1.0).contains(&min_occupancy_probability)
        {
            return Err(MapError::invalid_arg(
                "semantic occupancy query parameters are invalid",
            ));
        }
        let vs = config.voxel_size_m;
        let min_key = to_key(center_x_m - radius_m, center_y_m - radius_m, center_z_m - radius_m, vs)?;
        let max_key = to_key(center_x_m + radius_m, center_y_m + radius_m, center_z_m + radius_m, vs)?;
        let span_x = (max_key.x as i64 - min_key.x as i64 + 1) as u64;
        let span_y = (max_key.y as i64 - min_key.y as i64 + 1) as u64;
        let span_z = (max_key.z as i64 - min_key.z as i64 + 1) as u64;
        let query_limit = config.max_query_voxel_checks as u64;
        if span_x > query_limit
            || span_y > query_limit / span_x
            || span_z > query_limit / (span_x * span_y)
        {
            return Err(MapError::capacity(
                "semantic occupancy query exceeds configured voxel-check limit",
            ));
        }
        Ok(QueryRadiusParams {
            center_x_m,
            center_y_m,
            center_z_m,
            radius_sq: radius_m * radius_m,
            min_key,
            max_key,
            min_occupancy_probability,
            safe_min_log_odds: safe_min_log_odds_lower_bound(min_occupancy_probability),
        })
    }

    pub fn collect_query_radius(
        &self,
        params: &QueryRadiusParams,
    ) -> MapResult<(ChunkHeader, Vec<(f32, LtMapSemOccVoxel)>)> {
        let header = ChunkHeader {
            generation: self.generation,
            voxel_size_m: self.config.voxel_size_m,
            frame_id: self.frame_id.clone(),
            taxonomy: self.taxonomy.clone(),
            taxonomy_version: self.taxonomy_version,
        };
        let vs = self.config.voxel_size_m;
        let mut matches =
            Vec::with_capacity(self.config.max_query_results.min(self.voxels.len()));
        for x in (params.min_key.x as i64)..=(params.max_key.x as i64) {
            let dx = (x as i32 as f32 + 0.5) * vs - params.center_x_m;
            let dx_sq = dx * dx;
            if dx_sq > params.radius_sq {
                continue;
            }
            for y in (params.min_key.y as i64)..=(params.max_key.y as i64) {
                let dy = (y as i32 as f32 + 0.5) * vs - params.center_y_m;
                let dxy_sq = dx_sq + dy * dy;
                if dxy_sq > params.radius_sq {
                    continue;
                }
                for z in (params.min_key.z as i64)..=(params.max_key.z as i64) {
                    let dz = (z as i32 as f32 + 0.5) * vs - params.center_z_m;
                    let dist_sq = dxy_sq + dz * dz;
                    if dist_sq > params.radius_sq {
                        continue;
                    }
                    let key = VoxelKey {
                        x: x as i32,
                        y: y as i32,
                        z: z as i32,
                    };
                    let Some(cell) = self.voxels.get(&key) else {
                        continue;
                    };
                    if cell.log_odds < params.safe_min_log_odds {
                        continue;
                    }
                    let voxel = self.export_voxel(key, cell);
                    if voxel.occupancy_probability < params.min_occupancy_probability {
                        continue;
                    }
                    if matches.len() >= self.config.max_query_results {
                        return Err(MapError::capacity(
                            "semantic occupancy query exceeds configured result limit",
                        ));
                    }
                    matches.push((dist_sq, voxel));
                }
            }
        }
        Ok((header, matches))
    }

    pub fn finalize_query_radius(
        header: ChunkHeader,
        mut matches: Vec<(f32, LtMapSemOccVoxel)>,
    ) -> SemanticMapChunk {
        matches.sort_unstable_by(|lhs, rhs| {
            lhs.0
                .total_cmp(&rhs.0)
                .then_with(|| lhs.1.index_x.cmp(&rhs.1.index_x))
                .then_with(|| lhs.1.index_y.cmp(&rhs.1.index_y))
                .then_with(|| lhs.1.index_z.cmp(&rhs.1.index_z))
        });
        let voxels: Vec<LtMapSemOccVoxel> = matches.into_iter().map(|(_, v)| v).collect();
        let total = voxels.len();
        build_chunk_from_voxels(header, 0, total, true, &voxels)
    }

    pub fn query_radius_chunk(
        &self,
        center_x_m: f32,
        center_y_m: f32,
        center_z_m: f32,
        radius_m: f32,
        min_occupancy_probability: f32,
    ) -> MapResult<SemanticMapChunk> {
        let params = Self::prepare_query_radius(
            &self.config,
            center_x_m,
            center_y_m,
            center_z_m,
            radius_m,
            min_occupancy_probability,
        )?;
        let (header, matches) = self.collect_query_radius(&params)?;
        Ok(Self::finalize_query_radius(header, matches))
    }

    pub fn validate_snapshot_params(
        limit: usize,
        min_occupancy_probability: f32,
    ) -> MapResult<f32> {
        if limit == 0
            || !min_occupancy_probability.is_finite()
            || !(0.0..=1.0).contains(&min_occupancy_probability)
        {
            return Err(MapError::invalid_arg(
                "semantic occupancy snapshot parameters are invalid",
            ));
        }
        Ok(safe_min_log_odds_lower_bound(min_occupancy_probability))
    }

    pub fn collect_snapshot(
        &self,
        min_occupancy_probability: f32,
        safe_min_log_odds: f32,
    ) -> (ChunkHeader, Vec<LtMapSemOccVoxel>) {
        let header = ChunkHeader {
            generation: self.generation,
            voxel_size_m: self.config.voxel_size_m,
            frame_id: self.frame_id.clone(),
            taxonomy: self.taxonomy.clone(),
            taxonomy_version: self.taxonomy_version,
        };
        let mut voxels = Vec::with_capacity(self.voxels.len());
        for (&key, cell) in &self.voxels {
            if cell.log_odds < safe_min_log_odds {
                continue;
            }
            let voxel = self.export_voxel(key, cell);
            if voxel.occupancy_probability >= min_occupancy_probability {
                voxels.push(voxel);
            }
        }
        (header, voxels)
    }

    pub fn finalize_snapshot(
        header: ChunkHeader,
        mut voxels: Vec<LtMapSemOccVoxel>,
        offset: usize,
        limit: usize,
    ) -> SemanticMapChunk {
        voxels.sort_unstable_by(|lhs, rhs| {
            lhs.index_x
                .cmp(&rhs.index_x)
                .then_with(|| lhs.index_y.cmp(&rhs.index_y))
                .then_with(|| lhs.index_z.cmp(&rhs.index_z))
        });
        let total_voxels = voxels.len();
        let actual_offset = offset.min(total_voxels);
        let page_size = limit.min(total_voxels - actual_offset);
        let end = actual_offset + page_size;
        let complete = end >= total_voxels;
        build_chunk_from_voxels(
            header,
            actual_offset,
            total_voxels,
            complete,
            &voxels[actual_offset..end],
        )
    }

    pub fn snapshot_chunk(
        &self,
        offset: usize,
        limit: usize,
        min_occupancy_probability: f32,
    ) -> MapResult<SemanticMapChunk> {
        let safe_min = Self::validate_snapshot_params(limit, min_occupancy_probability)?;
        let (header, voxels) = self.collect_snapshot(min_occupancy_probability, safe_min);
        Ok(Self::finalize_snapshot(header, voxels, offset, limit))
    }

    pub fn metadata(&self) -> SemanticMapMetadata {
        SemanticMapMetadata {
            generation: self.generation,
            voxel_count: self.voxels.len(),
            voxel_size_m: self.config.voxel_size_m,
            frame_id: self.frame_id.clone(),
            taxonomy: self.taxonomy.clone(),
            taxonomy_version: self.taxonomy_version,
        }
    }

    #[inline]
    pub fn generation(&self) -> u64 {
        self.generation
    }

    #[inline]
    pub fn voxel_count(&self) -> usize {
        self.voxels.len()
    }

    #[inline]
    pub fn last_stats(&self) -> LtMapSemOccUpdateStats {
        self.last_stats
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::{
        LT_MAP_CLOUD_XYZ_F32_INTERLEAVED, LT_MAP_ERR_CAPACITY, LT_MAP_ERR_INVALID_ARG,
        LT_MAP_ERR_OUT_OF_RANGE, LT_MAP_ERR_OVERFLOW,
    };

    fn make_cloud(xyz: &[f32]) -> CloudSlice<'_> {
        CloudSlice {
            point_count: xyz.len() / 3,
            layout: LT_MAP_CLOUD_XYZ_F32_INTERLEAVED,
            interleaved: xyz,
            x: &[],
            y: &[],
            z: &[],
            precise_xyz: None,
        }
    }

    fn make_obs<'a>(
        cloud: &'a CloudSlice<'a>,
        labels: &'a [u16],
        origin: [f64; 3],
        sequence: u64,
    ) -> SemanticObservationInput<'a> {
        let has_labels = !labels.is_empty();
        SemanticObservationInput {
            cloud,
            cloud_frame_id: "map",
            cloud_stamp_ns: 123_456_789,
            sensor_origin_x_m: origin[0],
            sensor_origin_y_m: origin[1],
            sensor_origin_z_m: origin[2],
            full_map: false,
            labels,
            label_stamp_ns: if has_labels { 123_456_789 } else { 0 },
            label_frame_id: if has_labels { "map" } else { "" },
            taxonomy: if has_labels { "lingtu.semantic" } else { "" },
            taxonomy_version: if has_labels { 1 } else { 0 },
            sequence,
            expected_generation: K_ANY_SEMANTIC_MAP_GENERATION,
        }
    }

    fn chunk_as_input(c: &SemanticMapChunk) -> SemanticChunkInput<'_> {
        SemanticChunkInput {
            generation: c.generation,
            offset: c.offset,
            total_voxels: c.total_voxels,
            complete: c.complete,
            voxel_size_m: c.voxel_size_m,
            frame_id: &c.frame_id,
            taxonomy: &c.taxonomy,
            taxonomy_version: c.taxonomy_version,
            index_x: &c.index_x,
            index_y: &c.index_y,
            index_z: &c.index_z,
            center_x_m: &c.center_x_m,
            center_y_m: &c.center_y_m,
            center_z_m: &c.center_z_m,
            occupancy_probability: &c.occupancy_probability,
            hit_count: &c.hit_count,
            miss_count: &c.miss_count,
            point_count: &c.point_count,
            mean_x_m: &c.mean_x_m,
            mean_y_m: &c.mean_y_m,
            mean_z_m: &c.mean_z_m,
            covariance_xx: &c.covariance_xx,
            covariance_xy: &c.covariance_xy,
            covariance_xz: &c.covariance_xz,
            covariance_yy: &c.covariance_yy,
            covariance_yz: &c.covariance_yz,
            covariance_zz: &c.covariance_zz,
            dominant_label: &c.dominant_label,
            semantic_confidence: &c.semantic_confidence,
        }
    }

    #[test]
    fn config_validation_rejects_invalid_args() {
        let valid = LtMapSemOccConfig::default();
        assert!(SemanticOccupancyLayer::new(valid).is_ok());

        let cases = [
            LtMapSemOccConfig { voxel_size_m: 0.0, ..valid },
            LtMapSemOccConfig { voxel_size_m: f32::NAN, ..valid },
            LtMapSemOccConfig { max_range_m: -1.0, ..valid },
            LtMapSemOccConfig { min_z_m: 2.0, max_z_m: 1.0, ..valid },
            LtMapSemOccConfig { hit_log_odds: 0.0, ..valid },
            LtMapSemOccConfig { miss_log_odds: 0.1, ..valid },
            LtMapSemOccConfig { min_log_odds: 0.0, ..valid },
            LtMapSemOccConfig { max_log_odds: 0.0, ..valid },
            LtMapSemOccConfig { occupied_probability: 0.0, ..valid },
            LtMapSemOccConfig { occupied_probability: 1.0, ..valid },
            LtMapSemOccConfig { max_rays_per_update: 0, ..valid },
            LtMapSemOccConfig { max_ray_voxels_per_ray: 0, ..valid },
            LtMapSemOccConfig { max_voxels: 0, ..valid },
            LtMapSemOccConfig { max_query_voxel_checks: 0, ..valid },
            LtMapSemOccConfig { max_query_results: 0, ..valid },
        ];
        for cfg in cases {
            let err = SemanticOccupancyLayer::new(cfg).err().unwrap();
            assert_eq!(err.code, LT_MAP_ERR_INVALID_ARG);
        }
    }

    #[test]
    fn multiclass_voting_and_geometry_stats() {
        let cfg = LtMapSemOccConfig {
            voxel_size_m: 1.0,
            max_range_m: 0.0,
            raycast_free_space: 0,
            ..Default::default()
        };
        let mut layer = SemanticOccupancyLayer::new(cfg).unwrap();

        // 3 points in voxel (0,0,0): labels 7, 7, 3, plus unknown label 0 (ignored by voting).
        let pts = [
            0.10, 0.10, 0.10, // label 7
            0.30, 0.10, 0.10, // label 7
            0.20, 0.30, 0.10, // label 3
            0.20, 0.10, 0.10, // unknown 0
        ];
        let labels = [7u16, 7, 3, 0];
        let cloud = make_cloud(&pts);
        let obs = make_obs(&cloud, &labels, [0.0; 3], 1);
        let stats = layer.update(&obs).unwrap();
        assert_eq!(stats.hit_voxels, 1);
        assert_eq!(stats.accepted_points, 4);

        let v = layer.lookup(0.2, 0.2, 0.1).unwrap().unwrap();
        assert_eq!(v.occupied, 1);
        assert_eq!(v.hit_count, 1);
        assert_eq!(v.point_count, 4);
        assert!((v.mean_x_m - 0.20).abs() < 1e-5);
        assert!((v.mean_y_m - 0.15).abs() < 1e-5);
        assert!(v.covariance_xx > 0.0);
        assert_eq!(v.dominant_label, 7);
        assert!((v.semantic_confidence - (2.0 / 3.0)).abs() < 1e-5);

        // Exercise 5th distinct class triggering Misra-Gries decrement across all 4 bins.
        let pts2 = [
            0.2, 0.2, 0.2, // class 10
            0.2, 0.2, 0.2, // class 11
            0.2, 0.2, 0.2, // class 12 (all 4 bins full -> decrements each bin by 1)
        ];
        let labels2 = [10u16, 11, 12];
        let cloud2 = make_cloud(&pts2);
        let obs2 = make_obs(&cloud2, &labels2, [0.0; 3], 2);
        layer.update(&obs2).unwrap();
        let v2 = layer.lookup(0.2, 0.2, 0.1).unwrap().unwrap();
        // Bin 7 went 2 -> 1, bins 3/10/11 went 1 -> 0; total semantic_observations = 6.
        assert_eq!(v2.dominant_label, 7);
        assert!((v2.semantic_confidence - (1.0 / 6.0)).abs() < 1e-5);
    }

    #[test]
    fn raycast_clears_obstacle_and_resets_geometry() {
        let cfg = LtMapSemOccConfig {
            voxel_size_m: 1.0,
            max_range_m: 0.0,
            raycast_free_space: 1,
            hit_log_odds: 0.85,
            miss_log_odds: -0.50,
            ..Default::default()
        };
        let mut layer = SemanticOccupancyLayer::new(cfg).unwrap();

        let obs_pts = [2.2, 0.1, 0.1];
        let obs_labels = [4u16];
        let cloud = make_cloud(&obs_pts);
        layer.update(&make_obs(&cloud, &obs_labels, [0.1, 0.1, 0.1], 1)).unwrap();
        let occupied = layer.lookup(2.2, 0.1, 0.1).unwrap().unwrap();
        assert_eq!(occupied.occupied, 1);
        assert_eq!(occupied.dominant_label, 4);

        let clear_pts = [4.2, 0.1, 0.1];
        let clear_labels = [1u16];
        let clear_cloud = make_cloud(&clear_pts);
        for seq in 2..=4 {
            layer.update(&make_obs(&clear_cloud, &clear_labels, [0.1, 0.1, 0.1], seq)).unwrap();
        }
        let cleared = layer.lookup(2.2, 0.1, 0.1).unwrap().unwrap();
        assert_eq!(cleared.occupied, 0);
        assert!(cleared.miss_count >= 2);
        assert_eq!(cleared.point_count, 0);
        assert_eq!(cleared.dominant_label, 0);
        assert_eq!(cleared.semantic_confidence, 0.0);
    }

    #[test]
    fn near_diagonal_and_exact_diagonal_raycast() {
        let cfg = LtMapSemOccConfig {
            voxel_size_m: 0.25,
            max_range_m: 0.0,
            raycast_free_space: 1,
            max_ray_voxels_per_ray: 1024,
            ..Default::default()
        };
        let mut layer = SemanticOccupancyLayer::new(cfg).unwrap();
        let pts = [2.625, 2.625, 0.125];
        let cloud = make_cloud(&pts);
        let stats = layer.update(&make_obs(&cloud, &[], [0.125, 0.125, 0.125], 1)).unwrap();
        assert_eq!(stats.free_voxel_updates, 10);
        assert_eq!(stats.total_voxels, 11);
        assert!(layer.lookup(0.375, 0.125, 0.125).unwrap().is_none());
        assert!(layer.lookup(0.125, 0.375, 0.125).unwrap().is_none());
        assert!(layer.lookup(2.875, 2.875, 0.125).unwrap().is_none());

        // Positive near-diagonal ray must not clear voxel behind corner.
        let cfg2 = LtMapSemOccConfig {
            voxel_size_m: 0.2,
            max_range_m: 0.0,
            raycast_free_space: 1,
            max_ray_voxels_per_ray: 1024,
            ..Default::default()
        };
        let mut layer2 = SemanticOccupancyLayer::new(cfg2).unwrap();
        let wall = [6.1, 6.1, 0.1, 6.3, 6.3, 0.1];
        let wall_cloud = make_cloud(&wall);
        let mut wall_obs = make_obs(&wall_cloud, &[], [0.1, 0.1, 0.1], 1);
        wall_obs.full_map = true;
        layer2.update(&wall_obs).unwrap();

        let ray = [6.000002, 5.999998, 0.1];
        let ray_cloud = make_cloud(&ray);
        layer2.update(&make_obs(&ray_cloud, &[], [0.1, 0.1, 0.1], 2)).unwrap();
        let behind = layer2.lookup(6.1, 6.1, 0.1).unwrap().unwrap();
        assert_eq!(behind.occupied, 1);
        assert_eq!(behind.miss_count, 0);
    }

    #[test]
    fn eviction_priority_order_and_generation_guards() {
        let cfg = LtMapSemOccConfig {
            voxel_size_m: 1.0,
            max_range_m: 0.0,
            raycast_free_space: 1,
            max_voxels: 3,
            ..Default::default()
        };
        let mut layer = SemanticOccupancyLayer::new(cfg).unwrap();

        let f1_pts = [1.1, 0.1, 0.1];
        let f1_cloud = make_cloud(&f1_pts);
        layer.update(&make_obs(&f1_cloud, &[], [0.1, 0.1, 0.1], 1)).unwrap();

        let f2_pts = [2.1, 0.1, 0.1, 3.1, 0.1, 0.1];
        let f2_cloud = make_cloud(&f2_pts);
        let s2 = layer.update(&make_obs(&f2_cloud, &[], [2.1, 2.1, 0.1], 2)).unwrap();
        assert_eq!(layer.voxel_count(), 3);
        assert!(s2.pruned_voxels >= 1);
        assert!(layer.lookup(1.1, 0.1, 0.1).unwrap().is_some());
        assert!(layer.lookup(2.1, 0.1, 0.1).unwrap().is_some());
        assert!(layer.lookup(3.1, 0.1, 0.1).unwrap().is_some());

        // Tie-break equal-recency occupied voxels by lexicographic key (4,5,6 survive; 7 evicted).
        let f3_pts = [5.1, 0.1, 0.1, 4.1, 0.1, 0.1, 6.1, 0.1, 0.1, 7.1, 0.1, 0.1];
        let f3_cloud = make_cloud(&f3_pts);
        layer.update(&make_obs(&f3_cloud, &[], [5.1, 5.1, 0.1], 3)).unwrap();
        assert!(layer.lookup(4.1, 0.1, 0.1).unwrap().is_some());
        assert!(layer.lookup(5.1, 0.1, 0.1).unwrap().is_some());
        assert!(layer.lookup(6.1, 0.1, 0.1).unwrap().is_some());
        assert!(layer.lookup(7.1, 0.1, 0.1).unwrap().is_none());

        // Generation mismatch fails without mutating state.
        let mut bad = make_obs(&f1_cloud, &[], [0.1, 0.1, 0.1], 4);
        bad.expected_generation = 0;
        assert_eq!(
            layer.update(&bad).unwrap_err(),
            SemOccWriteError::GenerationMismatch {
                expected: 0,
                actual: 3,
            }
        );
        assert_eq!(layer.generation(), 3);

        // Duplicate and stale sequences are ignored cleanly.
        let dup = layer.update(&make_obs(&f1_cloud, &[], [0.1, 0.1, 0.1], 3)).unwrap();
        assert_eq!(dup.applied, 0);
        assert_eq!(dup.duplicate_sequence, 1);
        assert_eq!(dup.stale_sequence, 0);
        let stale = layer.update(&make_obs(&f1_cloud, &[], [0.1, 0.1, 0.1], 2)).unwrap();
        assert_eq!(stale.applied, 0);
        assert_eq!(stale.duplicate_sequence, 0);
        assert_eq!(stale.stale_sequence, 1);
    }

    #[test]
    fn snapshots_radius_queries_and_replace_roundtrip() {
        let cfg = LtMapSemOccConfig {
            voxel_size_m: 1.0,
            max_range_m: 0.0,
            raycast_free_space: 0,
            max_query_voxel_checks: 200,
            max_query_results: 2,
            ..Default::default()
        };
        let mut src = SemanticOccupancyLayer::new(cfg).unwrap();
        let pts = [1.1, 0.1, 0.1, 0.1, 0.1, 0.1];
        let labels = [7u16, 5];
        let cloud = make_cloud(&pts);
        src.update(&make_obs(&cloud, &labels, [0.0; 3], 1)).unwrap();

        // Snapshot pagination is lexicographically sorted by (x, y, z).
        let p0 = src.snapshot_chunk(0, 1, 0.0).unwrap();
        assert_eq!(p0.len(), 1);
        assert!(!p0.complete);
        assert_eq!(p0.index_x[0], 0);
        assert_eq!(p0.dominant_label[0], 5);

        let p1 = src.snapshot_chunk(1, 1, 0.0).unwrap();
        assert_eq!(p1.len(), 1);
        assert!(p1.complete);
        assert_eq!(p1.index_x[0], 1);
        assert_eq!(p1.dominant_label[0], 7);

        // Radius query bounds checks.
        let q = src.query_radius_chunk(0.5, 0.5, 0.5, 2.0, 0.5).unwrap();
        assert_eq!(q.len(), 2);
        let err = src.query_radius_chunk(0.0, 0.0, 0.0, 10.0, 0.5).unwrap_err();
        assert_eq!(err.code, LT_MAP_ERR_CAPACITY);

        // Replace full chunk into fresh target with generation guard.
        let full = src.snapshot_chunk(0, 10, 0.0).unwrap();
        let mut dst = SemanticOccupancyLayer::new(cfg).unwrap();
        let rep = dst.replace(&chunk_as_input(&full), 0).unwrap();
        assert_eq!(rep.applied, 1);
        assert_eq!(rep.replaced_full_map, 1);
        assert_eq!(dst.generation(), full.generation);
        assert_eq!(dst.lookup(0.1, 0.1, 0.1).unwrap().unwrap().dominant_label, 5);
        assert_eq!(dst.lookup(1.1, 0.1, 0.1).unwrap().unwrap().dominant_label, 7);

        let meta = dst.metadata();
        assert_eq!(meta.frame_id, "map");
        assert_eq!(meta.taxonomy, "lingtu.semantic");
        assert_eq!(meta.taxonomy_version, 1);
        assert_eq!(meta.voxel_count, 2);

        // Reset bumps generation and clears map.
        dst.reset().unwrap();
        assert_eq!(dst.voxel_count(), 0);
        assert_eq!(dst.generation(), full.generation + 1);
    }

    #[test]
    fn invalid_inputs_and_overflow_guards() {
        let cfg = LtMapSemOccConfig {
            voxel_size_m: 0.01,
            max_range_m: 0.0,
            raycast_free_space: 0,
            ..Default::default()
        };
        let mut layer = SemanticOccupancyLayer::new(cfg).unwrap();

        // Out-of-range coordinate fails closed.
        let huge = [f32::MAX, 0.1, 0.1];
        let huge_cloud = make_cloud(&huge);
        let err = layer.update(&make_obs(&huge_cloud, &[], [0.0; 3], 1)).unwrap_err();
        assert!(matches!(err, SemOccWriteError::Map(e) if e.code == LT_MAP_ERR_OUT_OF_RANGE));

        // Non-finite lookup returns Ok(None), out-of-range lookup returns Err(OutOfRange).
        assert!(layer.lookup(f32::NAN, 0.0, 0.0).unwrap().is_none());
        assert_eq!(
            layer.lookup(f32::MAX, 0.0, 0.0).unwrap_err().code,
            LT_MAP_ERR_OUT_OF_RANGE
        );

        // Invalid snapshot & query params.
        assert_eq!(layer.snapshot_chunk(0, 0, 0.0).unwrap_err().code, LT_MAP_ERR_INVALID_ARG);
        assert_eq!(
            layer.query_radius_chunk(0.0, 0.0, 0.0, -1.0, 0.5).unwrap_err().code,
            LT_MAP_ERR_INVALID_ARG
        );

        // Generation overflow guard on reset.
        layer.generation = u64::MAX;
        assert_eq!(layer.reset().unwrap_err().code, LT_MAP_ERR_OVERFLOW);
    }
}
