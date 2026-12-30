#![forbid(unsafe_code)]

use lingtu_map_io::common::{
    fast_map_with_capacity, fast_set_with_capacity, CloudSlice, FastHashMap, FastHashSet, MapError,
    MapResult,
};
use crate::rolling_occupancy::RollingOccupancyGrid;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMapVoxelConfig {
    pub voxel_size_m: f32,
    pub max_range_m: f32,
    pub min_z_m: f32,
    pub max_z_m: f32,
    pub decay_rate: f32,
    pub prune_below_count: f32,
    pub max_voxels: usize,
    pub column_carving: u8,
    pub _pad: [u8; 7],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapVoxelUpdateStats {
    pub input_points: usize,
    pub accepted_points: usize,
    pub input_voxels: usize,
    pub input_columns: usize,
    pub carved_columns: usize,
    pub carved_voxels: usize,
    pub capacity_rejected_voxels: usize,
    pub total_voxels: usize,
    pub column_carving: u8,
    pub _pad: [u8; 7],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMapVoxelSnapshotRequest {
    pub center_x_m: f32,
    pub center_y_m: f32,
    pub radius_m: f32,
    pub min_z_m: f32,
    pub max_z_m: f32,
    pub _pad: u32,
    pub max_points: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapVoxelSnapshotStats {
    pub total_voxels: usize,
    pub eligible_voxels: usize,
    pub published_points: usize,
    pub omitted_voxels: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapVoxelFrameParams {
    pub stamp_ns: i64,
    pub sensor_origin_x_m: f64,
    pub sensor_origin_y_m: f64,
    pub sensor_origin_z_m: f64,
    pub column_carving_min_z_m: f32,
    pub column_carving_max_z_m: f32,
    pub column_carving_z_range_enabled: u8,
    pub _pad: [u8; 7],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct VoxelKey {
    x: i32,
    y: i32,
    z: i32,
}

#[inline(always)]
fn pack_col_key(x: i32, y: i32) -> u64 {
    ((x as u32 as u64) << 32) | (y as u32 as u64)
}

#[derive(Clone, Debug)]
pub struct VoxelCloudSnapshot {
    pub frame_id: String,
    pub stamp_ns: i64,
    pub x: Vec<f32>,
    pub y: Vec<f32>,
    pub z: Vec<f32>,
    pub stats: LtMapVoxelSnapshotStats,
}

pub struct VoxelLayer {
    config: LtMapVoxelConfig,
    voxels: FastHashMap<VoxelKey, f32>,
    scratch_frame_counts: FastHashMap<VoxelKey, f32>,
    scratch_observed_columns: FastHashSet<u64>,
    last_stats: LtMapVoxelUpdateStats,
    last_stats_frame_id: String,
    last_frame_id: String,
    last_stamp_ns: i64,
}

impl VoxelLayer {
    pub fn validate_config(config: &LtMapVoxelConfig) -> MapResult<()> {
        if !(config.voxel_size_m > 0.0) || !config.voxel_size_m.is_finite() {
            return Err(MapError::invalid_arg(
                "VoxelLayerConfig.voxel_size_m must be finite and > 0",
            ));
        }
        if config.max_range_m < 0.0 || !config.max_range_m.is_finite() {
            return Err(MapError::invalid_arg(
                "VoxelLayerConfig.max_range_m must be finite and >= 0",
            ));
        }
        if !config.min_z_m.is_finite()
            || !config.max_z_m.is_finite()
            || config.min_z_m > config.max_z_m
        {
            return Err(MapError::invalid_arg("VoxelLayerConfig z range is invalid"));
        }
        if config.decay_rate < 0.0 || config.decay_rate >= 1.0 || !config.decay_rate.is_finite() {
            return Err(MapError::invalid_arg(
                "VoxelLayerConfig.decay_rate must be in [0, 1)",
            ));
        }
        if config.prune_below_count < 0.0 || !config.prune_below_count.is_finite() {
            return Err(MapError::invalid_arg(
                "VoxelLayerConfig.prune_below_count must be finite and >= 0",
            ));
        }
        if config.max_voxels == 0 {
            return Err(MapError::invalid_arg(
                "VoxelLayerConfig.max_voxels must be non-zero",
            ));
        }
        Ok(())
    }

    pub fn new(config: LtMapVoxelConfig) -> MapResult<Self> {
        Self::validate_config(&config)?;
        let last_stats = LtMapVoxelUpdateStats {
            column_carving: config.column_carving,
            ..Default::default()
        };
        Ok(Self {
            config,
            voxels: fast_map_with_capacity(0),
            scratch_frame_counts: fast_map_with_capacity(0),
            scratch_observed_columns: fast_set_with_capacity(0),
            last_stats,
            last_stats_frame_id: "map".to_string(),
            last_frame_id: "map".to_string(),
            last_stamp_ns: 0,
        })
    }

    pub fn reset(&mut self) {
        self.voxels.clear();
        self.scratch_frame_counts.clear();
        self.scratch_observed_columns.clear();
        self.last_stats = LtMapVoxelUpdateStats {
            column_carving: self.config.column_carving,
            ..Default::default()
        };
        self.last_stats_frame_id = self.last_frame_id.clone();
    }

    #[inline]
    fn to_key(x_m: f32, y_m: f32, z_m: f32, voxel_size_m: f32) -> VoxelKey {
        VoxelKey {
            x: (x_m / voxel_size_m).floor() as i32,
            y: (y_m / voxel_size_m).floor() as i32,
            z: (z_m / voxel_size_m).floor() as i32,
        }
    }

    #[inline]
    fn inside_window(key: VoxelKey, voxel_size_m: f32, window: &LtMapVoxelSnapshotRequest) -> bool {
        let x = (key.x as f32 + 0.5) * voxel_size_m;
        let y = (key.y as f32 + 0.5) * voxel_size_m;
        let z = (key.z as f32 + 0.5) * voxel_size_m;
        let dx = x - window.center_x_m;
        let dy = y - window.center_y_m;
        dx * dx + dy * dy <= window.radius_m * window.radius_m
            && z >= window.min_z_m
            && z <= window.max_z_m
    }

    pub fn update(
        &mut self,
        cloud: &CloudSlice<'_>,
        frame_id: &str,
        params: &LtMapVoxelFrameParams,
        window: Option<&LtMapVoxelSnapshotRequest>,
    ) -> MapResult<LtMapVoxelUpdateStats> {
        if let Some(w) = window {
            if !w.center_x_m.is_finite()
                || !w.center_y_m.is_finite()
                || !w.radius_m.is_finite()
                || w.radius_m <= 0.0
                || !w.min_z_m.is_finite()
                || !w.max_z_m.is_finite()
                || w.min_z_m > w.max_z_m
            {
                return Err(MapError::invalid_arg("voxel retention window is invalid"));
            }
        }
        if params.column_carving_z_range_enabled != 0
            && (!params.column_carving_min_z_m.is_finite()
                || !params.column_carving_max_z_m.is_finite()
                || params.column_carving_min_z_m > params.column_carving_max_z_m)
        {
            return Err(MapError::invalid_arg(
                "MapCloudFrame column carving z range is invalid",
            ));
        }

        let voxel_size = self.config.voxel_size_m;
        self.scratch_frame_counts.clear();
        self.scratch_observed_columns.clear();
        let reserve_hint = cloud.point_count.min(65_536);
        if self.scratch_frame_counts.capacity() < reserve_hint {
            self.scratch_frame_counts.reserve(reserve_hint);
        }

        let mut stats = LtMapVoxelUpdateStats {
            input_points: cloud.point_count,
            column_carving: self.config.column_carving,
            ..Default::default()
        };
        let resolved_frame_id = if frame_id.is_empty() {
            self.last_frame_id.clone()
        } else {
            frame_id.to_string()
        };

        let max_range_sq = self.config.max_range_m * self.config.max_range_m;
        let check_range = self.config.max_range_m > 0.0;
        let min_z = self.config.min_z_m;
        let max_z = self.config.max_z_m;
        let ox = params.sensor_origin_x_m;
        let oy = params.sensor_origin_y_m;
        let oz = params.sensor_origin_z_m;

        {
            use std::collections::hash_map::Entry;
            let frame_counts = &mut self.scratch_frame_counts;
            let observed_columns = &mut self.scratch_observed_columns;
            for i in 0..cloud.point_count {
                let Some((x_m, y_m, z_m)) = cloud.read_f32(i) else {
                    continue;
                };
                if !x_m.is_finite() || !y_m.is_finite() || !z_m.is_finite() {
                    continue;
                }
                if z_m < min_z || z_m > max_z {
                    continue;
                }
                if check_range {
                    let dx = (x_m as f64 - ox) as f32;
                    let dy = (y_m as f64 - oy) as f32;
                    let dz = (z_m as f64 - oz) as f32;
                    if dx * dx + dy * dy + dz * dz > max_range_sq {
                        continue;
                    }
                }
                let key = Self::to_key(x_m, y_m, z_m, voxel_size);
                if let Some(w) = window {
                    if !Self::inside_window(key, voxel_size, w) {
                        continue;
                    }
                }
                match frame_counts.entry(key) {
                    Entry::Occupied(mut e) => {
                        *e.get_mut() += 1.0;
                    }
                    Entry::Vacant(v) => {
                        v.insert(1.0);
                        observed_columns.insert(pack_col_key(key.x, key.y));
                    }
                }
                stats.accepted_points += 1;
            }
        }

        stats.input_voxels = self.scratch_frame_counts.len();
        stats.input_columns = self.scratch_observed_columns.len();
        if self.scratch_frame_counts.is_empty() && window.is_none() {
            self.last_stats = stats;
            self.last_stats_frame_id = resolved_frame_id;
            return Ok(stats);
        }

        if let Some(w) = window {
            self.voxels
                .retain(|&key, _| Self::inside_window(key, voxel_size, w));
        }

        self.last_frame_id = resolved_frame_id.clone();
        self.last_stamp_ns = params.stamp_ns;

        if self.config.column_carving != 0 && !self.scratch_observed_columns.is_empty() {
            stats.carved_columns = self.scratch_observed_columns.len();
            let (min_z, max_z) = if params.column_carving_z_range_enabled != 0 {
                (
                    (params.column_carving_min_z_m / voxel_size).floor() as i32,
                    (params.column_carving_max_z_m / voxel_size).floor() as i32,
                )
            } else {
                (i32::MIN, i32::MAX)
            };
            let observed_columns = &self.scratch_observed_columns;
            let before = self.voxels.len();
            self.voxels.retain(|key, _| {
                !(key.z >= min_z
                    && key.z <= max_z
                    && observed_columns.contains(&pack_col_key(key.x, key.y)))
            });
            stats.carved_voxels = before - self.voxels.len();
        }

        let max_voxels = self.config.max_voxels;
        for (key, count) in self.scratch_frame_counts.drain() {
            if let Some(existing) = self.voxels.get_mut(&key) {
                *existing += count;
                continue;
            }
            if self.voxels.len() >= max_voxels {
                stats.capacity_rejected_voxels += 1;
                continue;
            }
            self.voxels.insert(key, count);
        }

        stats.total_voxels = self.voxels.len();
        self.last_stats = stats;
        self.last_stats_frame_id = resolved_frame_id;
        Ok(stats)
    }

    pub fn snapshot_cloud_all(&self) -> VoxelCloudSnapshot {
        let n = self.voxels.len();
        let vs = self.config.voxel_size_m;
        let mut x = Vec::with_capacity(n);
        let mut y = Vec::with_capacity(n);
        let mut z = Vec::with_capacity(n);
        for &key in self.voxels.keys() {
            x.push((key.x as f32 + 0.5) * vs);
            y.push((key.y as f32 + 0.5) * vs);
            z.push((key.z as f32 + 0.5) * vs);
        }
        VoxelCloudSnapshot {
            frame_id: self.last_frame_id.clone(),
            stamp_ns: self.last_stamp_ns,
            x,
            y,
            z,
            stats: LtMapVoxelSnapshotStats {
                total_voxels: n,
                eligible_voxels: n,
                published_points: n,
                omitted_voxels: 0,
            },
        }
    }

    pub fn snapshot_cloud_roi(
        &self,
        request: &LtMapVoxelSnapshotRequest,
    ) -> MapResult<VoxelCloudSnapshot> {
        if !request.center_x_m.is_finite()
            || !request.center_y_m.is_finite()
            || !request.radius_m.is_finite()
            || request.radius_m <= 0.0
            || !request.min_z_m.is_finite()
            || !request.max_z_m.is_finite()
            || request.min_z_m > request.max_z_m
            || request.max_points == 0
        {
            return Err(MapError::invalid_arg("voxel snapshot request is invalid"));
        }

        let vs = self.config.voxel_size_m;
        let radius_sq = request.radius_m * request.radius_m;
        let mut candidates: Vec<(f32, VoxelKey)> =
            Vec::with_capacity(self.voxels.len().min(request.max_points));

        for &key in self.voxels.keys() {
            let z = (key.z as f32 + 0.5) * vs;
            if z < request.min_z_m || z > request.max_z_m {
                continue;
            }
            let x = (key.x as f32 + 0.5) * vs;
            let y = (key.y as f32 + 0.5) * vs;
            let dx = x - request.center_x_m;
            let dy = y - request.center_y_m;
            let dist_sq = dx * dx + dy * dy;
            if dist_sq > radius_sq {
                continue;
            }
            candidates.push((dist_sq, key));
        }

        let eligible = candidates.len();
        if candidates.len() > request.max_points {
            let k = request.max_points;
            candidates.select_nth_unstable_by(k, |a, b| {
                a.0.total_cmp(&b.0)
                    .then_with(|| a.1.x.cmp(&b.1.x))
                    .then_with(|| a.1.y.cmp(&b.1.y))
                    .then_with(|| a.1.z.cmp(&b.1.z))
            });
            candidates.truncate(k);
        }

        let count = candidates.len();
        let mut x = Vec::with_capacity(count);
        let mut y = Vec::with_capacity(count);
        let mut z = Vec::with_capacity(count);
        for (_, key) in candidates {
            x.push((key.x as f32 + 0.5) * vs);
            y.push((key.y as f32 + 0.5) * vs);
            z.push((key.z as f32 + 0.5) * vs);
        }
        let total = self.voxels.len();
        Ok(VoxelCloudSnapshot {
            frame_id: self.last_frame_id.clone(),
            stamp_ns: self.last_stamp_ns,
            x,
            y,
            z,
            stats: LtMapVoxelSnapshotStats {
                total_voxels: total,
                eligible_voxels: eligible,
                published_points: count,
                omitted_voxels: total - count,
            },
        })
    }

    pub fn snapshot_xyz_window(
        &self,
        origin_x: f64,
        origin_y: f64,
        resolution: f64,
        rows: i32,
        cols: i32,
    ) -> MapResult<Vec<f32>> {
        if rows < 0 || cols < 0 {
            return Err(MapError::invalid_arg(
                "voxel modeling window: rows/cols must be non-negative",
            ));
        }
        if rows == 0 || cols == 0 {
            return Ok(Vec::new());
        }
        if !(resolution > 0.0) || !resolution.is_finite() {
            return Err(MapError::invalid_arg(
                "voxel modeling window: resolution must be finite and positive",
            ));
        }
        let max_x = origin_x + (cols as f64) * resolution;
        let max_y = origin_y + (rows as f64) * resolution;
        let vs = self.config.voxel_size_m;
        let mut xyz = Vec::with_capacity(self.voxels.len() * 3);
        for &key in self.voxels.keys() {
            let x = (key.x as f32 + 0.5) * vs;
            let y = (key.y as f32 + 0.5) * vs;
            if (x as f64) < origin_x
                || (x as f64) >= max_x
                || (y as f64) < origin_y
                || (y as f64) >= max_y
            {
                continue;
            }
            xyz.push(x);
            xyz.push(y);
            xyz.push((key.z as f32 + 0.5) * vs);
        }
        Ok(xyz)
    }

    pub fn clear_observed_free(&mut self, occupancy: &RollingOccupancyGrid) -> MapResult<usize> {
        if self.voxels.is_empty() {
            return Ok(0);
        }
        let vs = self.config.voxel_size_m;
        let query = occupancy.observed_free_params(vs)?;
        let before = self.voxels.len();
        self.voxels.retain(|&key, _| {
            if query.contains_key(key.x, key.y, key.z) {
                let cx = ((key.x as f32 + 0.5) * vs) as f64;
                let cy = ((key.y as f32 + 0.5) * vs) as f64;
                let cz = ((key.z as f32 + 0.5) * vs) as f64;
                !occupancy.is_center_free_with_params(&query, cx, cy, cz)
            } else {
                true
            }
        });
        self.last_stats.total_voxels = self.voxels.len();
        Ok(before - self.voxels.len())
    }

    pub fn decay(&mut self) {
        if self.voxels.is_empty() || self.config.decay_rate == 0.0 {
            return;
        }
        let factor = 1.0_f32 - self.config.decay_rate;
        let prune_below = self.config.prune_below_count;
        self.voxels.retain(|_, count| {
            *count *= factor;
            *count >= prune_below
        });
        self.last_stats.total_voxels = self.voxels.len();
    }

    #[inline]
    pub fn count_at(&self, x_m: f32, y_m: f32, z_m: f32) -> f32 {
        let key = Self::to_key(x_m, y_m, z_m, self.config.voxel_size_m);
        self.voxels.get(&key).copied().unwrap_or(0.0)
    }

    #[inline]
    pub fn contains(&self, x_m: f32, y_m: f32, z_m: f32) -> bool {
        self.count_at(x_m, y_m, z_m) >= 1.0
    }

    #[inline]
    pub fn voxel_count(&self) -> usize {
        self.voxels.len()
    }

    #[inline]
    pub fn last_stats(&self) -> (LtMapVoxelUpdateStats, &str) {
        (self.last_stats, &self.last_stats_frame_id)
    }
}
